function r = simulate_catch(ctx, s, tFull, posFull, observe)
%SIMULATE_CATCH Run the catching decision chain for one throw (no graphics).
%   r = simulate_catch(ctx, s, tFull, posFull, observe)
%
%   ctx     - from load_catch_robot
%   s       - from catch_settings (method switches and parameters)
%   tFull   - Nx1 simulator sample times (s), starting at 0, 20 ms apart
%   posFull - Nx3 TRUE ball positions at those times (m)
%   observe - function handle, observe(n) returns the n x 3 noisy
%             observations of samples 1..n. The caller decides how noise
%             is drawn, which is how evaluate_catch_rate reproduces the
%             original study's random draws exactly.
%
%   This one function is used by the catch-rate study, the animation, the
%   GUI and the video export, so they all make the same decisions and
%   execute the same arm trajectory (r.traj).
%
%   THE CHAIN
%   1. First look: fit the first s.nObs observations.
%   2. Decide where and when to catch:
%        'plane'       - where the prediction crosses x = s.catchPlaneX
%        'timeOptimal' - the point on the predicted path with the most
%                        spare time (select_intercept)
%      then move there with a rest-to-rest quintic, starting at the last
%      observation.
%   3. Correction at s.corrFrac of the way to the catch: refit with every
%      sample seen so far. If the target moved by more than s.corrThresh,
%      replan from the arm's state at that instant:
%        'restToRest'      - pretends the arm is standing still (original)
%        'stateContinuous' - uses its actual velocity and acceleration
%      With 'timeOptimal' the catch TIME is kept and only the place is
%      re-predicted (the arm is already on its way there). The search is
%      re-run only if that point has become infeasible.
%   4. Score: a catch needs every move to finish in time AND the final
%      aim to be within s.catchRadius of the ball's TRUE position:
%        'plane'       - at its true crossing of the plane (original)
%        'timeOptimal' - at the chosen catch time (true_position_at)
%
%   r fields (main ones):
%     caught, failReason (0 caught, 1 unreachable, 2 IK failed, 3 too
%     slow, 4 aim error), aimErr, feasible, tReact, tCatch1, pos1, tCatch,
%     target, truthPos, tCorr, corrApplied, research, shift, model1,
%     model2, cands1, cands2, obs1, obs2, traj, contact, log

    tFull = tFull(:);
    g     = s.g;
    nObs  = s.nObs;
    home  = ctx.homeVals;
    N     = numel(home);
    z6    = zeros(1, N);

    isPlane = strcmp(s.intercept, 'plane');
    restRe  = strcmp(s.replan, 'restToRest');

    r = struct('caught', false, 'failReason', 0, 'aimErr', NaN, 'feasible', false, ...
               'tReact', NaN, 'tCatch1', NaN, 'pos1', NaN(1, 3), 'tCatch', NaN, ...
               'target', NaN(1, 3), 'truthPos', NaN(1, 3), 'tCorr', NaN, 'nObsCorr', 0, ...
               'corrApplied', false, 'research', false, 'shift', NaN, ...
               'model1', [], 'model2', [], 'cands1', [], 'cands2', [], ...
               'obs1', [], 'obs2', [], 'slack1', NaN, 'Treq1', NaN, 'T2', NaN, 'Treq2', NaN, ...
               'condJ', NaN, ...
               'traj', [], 'contact', [], 'log', {{}});
    traj.qHome = home;
    traj.segs  = struct('tStart', {}, 'T', {}, 'C', {});
    r.traj = traj;

    % Original scoring needs the true plane crossing up front; a throw that
    % never reaches the plane is "unreachable" before any noise is drawn.
    if isPlane
        [~, posTrue] = true_plane_crossing(tFull, posFull, s.catchPlaneX);
        if any(isnan(posTrue))
            r = finish(r, 1, ctx, s, tFull, posFull);
            return;
        end
    end

    %% 1. First look ---------------------------------------------------------
    tObs   = tFull(1:nObs);
    obs1   = observe(nObs);
    tReact = tFull(nObs);
    r.obs1   = obs1;
    r.tReact = tReact;

    %% 2. Decide where and when, then plan segment 1 -------------------------
    if isPlane
        [tC1, posC1, model1] = plane_prediction(tObs, obs1, s);
        r.model1 = model1;
        addlog('First look (%d samples): plane crossing at t=%.3f s, [%.3f %.3f %.3f] m', ...
               nObs, tC1, posC1);
        if ~(tC1 > tReact)
            r = finish(r, 3, ctx, s, tFull, posFull);
            return;
        end
        if norm(posC1(:) - ctx.ws.shoulderOffset) > ctx.ws.maxReach
            addlog('  outside the reachable workspace');
            r = finish(r, 1, ctx, s, tFull, posFull);
            return;
        end
        [cfg1, info1] = ctx.ik(ctx.eeBody, trvec2tform(posC1), s.ikWeights, ctx.homeConfig);
        if info1.ExitFlag <= 0
            r = finish(r, 2, ctx, s, tFull, posFull);
            return;
        end
        q1 = [cfg1.JointPosition];
        [Tused1, feas1, Treq1] = plan_joint_motion(home, q1, ctx.vLim, ctx.aLim, tC1 - tReact);
        r.slack1 = (tC1 - tReact) - Treq1;
    else
        model1 = fit_ball_model(tObs, obs1, g, s.predictor, s.drag);
        r.model1 = model1;
        sel1 = select_intercept(model1, tReact, home, z6, z6, home, ctx, s, s.cand.slackMargin);
        r.cands1 = sel1.cands;
        if ~sel1.found
            addlog('First look: no reachable candidate on the predicted path (code %d)', sel1.failCode);
            r = finish(r, sel1.failCode, ctx, s, tFull, posFull);
            return;
        end
        tC1 = sel1.t;  posC1 = sel1.pos;  q1 = sel1.q;  Treq1 = sel1.Treq;
        feas1  = sel1.feasible;
        Tused1 = max(tC1 - tReact, Treq1);     % on time if possible, else as fast as allowed
        r.slack1 = sel1.slack;
        addlog(['First look (%d samples): %d candidates, best catch at t=%.3f s, ' ...
                '[%.3f %.3f %.3f] m, slack %+.0f ms'], nObs, numel(sel1.cands.t), tC1, posC1, ...
               1000 * sel1.slack);
    end
    r.Treq1 = Treq1;
    addlog('  segment 1: window %.3f s, minimum move time %.3f s, feasible %d', ...
           tC1 - tReact, Treq1, feas1);

    traj.segs(1) = struct('tStart', tReact, 'T', Tused1, ...
                          'C', quintic_coeffs(home, z6, z6, q1, Tused1));
    r.tCatch1 = tC1;  r.pos1 = posC1;
    target = posC1;   tCatch = tC1;   feas = feas1;

    %% 3. Mid-flight correction ----------------------------------------------
    if s.useCorrect
        tCorr = tReact + s.corrFrac * (tC1 - tReact);
        idx   = find(tFull >= tCorr, 1, 'first');
        if ~isempty(idx) && idx > nObs
            tCorr = tFull(idx);
            obs2  = observe(idx);
            r.tCorr = tCorr;  r.nObsCorr = idx;  r.obs2 = obs2;

            if isPlane
                [tC2, posC2, model2] = plane_prediction(tFull(1:idx), obs2, s);
                apply = norm(posC2 - posC1) > s.corrThresh && tC2 > tCorr;
            else
                model2 = fit_ball_model(tFull(1:idx), obs2, g, s.predictor, s.drag);
                tC2    = tC1;                       % keep the committed catch time
                posC2  = ball_model_position(model2, tC1, g);
                apply  = norm(posC2 - posC1) > s.corrThresh && tC1 > tCorr;
            end
            r.model2 = model2;
            r.shift  = norm(posC2 - posC1);
            addlog('Correction at t=%.3f s (%d samples): target moved %.1f mm, replan %d', ...
                   tCorr, idx, 1000 * r.shift, apply);

            if apply
                r.corrApplied = true;
                [qA, qdA, qddA] = joint_traj_eval(traj, tCorr);
                if restRe
                    qdP = z6;  qddP = z6;           % original: assume the arm is at rest
                else
                    qdP = qdA; qddP = qddA;         % actual state
                end

                if isPlane
                    if norm(posC2(:) - ctx.ws.shoulderOffset) > ctx.ws.maxReach
                        r.traj = traj;
                        r = finish(r, 1, ctx, s, tFull, posFull);
                        return;
                    end
                    [cfg2, info2] = ctx.ik(ctx.eeBody, trvec2tform(posC2), s.ikWeights, cfg_from(ctx, qA));
                    if info2.ExitFlag <= 0
                        r.traj = traj;
                        r = finish(r, 2, ctx, s, tFull, posFull);
                        return;
                    end
                    q2 = [cfg2.JointPosition];
                    [T2, feas2, C2, Treq2] = plan_segment(qA, qdP, qddP, q2, tC2 - tCorr, ctx, s, restRe);
                    traj.segs(end + 1) = struct('tStart', tCorr, 'T', T2, 'C', C2);
                    target = posC2;  tCatch = tC2;
                else
                    % Keep the committed catch time if that is still possible.
                    keep = false;
                    if in_catch_region(posC2, ctx.ws, s.cand)
                        [cfg2, info2] = ctx.ik(ctx.eeBody, trvec2tform(posC2), s.ikWeights, cfg_from(ctx, q1));
                        q2 = [cfg2.JointPosition];
                        if ik_reached(ctx, info2, q2, posC2, s.ikTol)
                            [T2, feas2, C2, Treq2] = plan_segment(qA, qdP, qddP, q2, tC1 - tCorr, ctx, s, restRe);
                            keep = feas2;
                        end
                    end

                    if keep
                        target = posC2;
                    else
                        % Old point no longer feasible: search again from
                        % the arm's current state along the refined path.
                        r.research = true;
                        sel2 = select_intercept(model2, tCorr, qA, qdP, qddP, q1, ctx, s, 0);
                        r.cands2 = sel2.cands;
                        if ~sel2.found
                            addlog('  re-search: no reachable candidate (code %d)', sel2.failCode);
                            r.traj = traj;
                            r = finish(r, sel2.failCode, ctx, s, tFull, posFull);
                            return;
                        end
                        q2 = sel2.q;
                        [T2, feas2, C2, Treq2] = plan_segment(qA, qdP, qddP, q2, sel2.t - tCorr, ctx, s, restRe);
                        target = sel2.pos;  tCatch = sel2.t;
                        addlog('  re-search: new catch at t=%.3f s, [%.3f %.3f %.3f] m, slack %+.0f ms', ...
                               tCatch, target, 1000 * sel2.slack);
                    end
                    traj.segs(end + 1) = struct('tStart', tCorr, 'T', T2, 'C', C2);
                end
                r.T2 = T2;  r.Treq2 = Treq2;
                addlog('  segment 2: window %.3f s, minimum move time %.3f s, feasible %d', ...
                       tCatch - tCorr, Treq2, feas2);
                feas = feas1 && feas2;
            end
        end
    end

    %% 4. Score ----------------------------------------------------------------
    % How well-conditioned is the arm at the pose it ends in? A large
    % condition number means the catch pose is close to a singularity.
    qEnd    = joint_traj_eval(traj, traj.segs(end).tStart + traj.segs(end).T);
    r.condJ = cond(geometricJacobian(ctx.robotRow, qEnd, ctx.eeBody));

    r.traj     = traj;
    r.tCatch   = tCatch;
    r.target   = target;
    r.feasible = feas;
    if isPlane
        r.truthPos = posTrue;
    else
        r.truthPos = true_position_at(tFull, posFull, tCatch);
    end
    r.aimErr = norm(target - r.truthPos);

    if ~feas
        code = 3;
    elseif r.aimErr > s.catchRadius
        code = 4;
    else
        code = 0;
    end
    r = finish(r, code, ctx, s, tFull, posFull);

    % --------------------------------------------------------------------
    function addlog(varargin)
        r.log{end + 1} = sprintf(varargin{:});
    end
end

% ========================================================================
function [tC, posC, model] = plane_prediction(tObs, obs, s)
    if strcmp(s.predictor, 'drag')
        [tC, posC, model] = predict_intercept_drag(tObs, obs, s.g, s.catchPlaneX, s.drag);
    else
        [tC, posC, model] = predict_intercept(tObs, obs, s.g, s.catchPlaneX);
    end
end

% ------------------------------------------------------------------------
function [Tused, feasible, C, Treq] = plan_segment(q0, qd0, qdd0, q1, Tavail, ctx, s, restRe)
% The correction move. Rest-to-rest uses the original closed-form planner
% (and ignores qd0/qdd0, which the caller has zeroed); the state-continuous
% planner starts from the actual state.
    if restRe
        [Tused, feasible, Treq] = plan_joint_motion(q0, q1, ctx.vLim, ctx.aLim, Tavail);
        C = quintic_coeffs(q0, zeros(size(q0)), zeros(size(q0)), q1, Tused);
    else
        [Tused, feasible, Treq, C] = plan_joint_motion_state(q0, qd0, qdd0, q1, ctx.vLim, ctx.aLim, ...
                                                             Tavail, s.plan.nSamples);
    end
end

% ------------------------------------------------------------------------
function cfg = cfg_from(ctx, q)
    cfg = ctx.homeConfig;
    for j = 1:numel(cfg), cfg(j).JointPosition = q(j); end
end

% ------------------------------------------------------------------------
function r = finish(r, code, ctx, s, tFull, posFull)
    r.failReason = code;
    r.caught     = (code == 0);
    r.contact    = contact_check(r.traj, ctx, s, tFull, posFull);

    names = {'unreachable', 'IK failed', 'too slow', 'aim error'};
    if code == 0
        r.log{end + 1} = sprintf('Decision: CATCH (aim error %.1f mm)', 1000 * r.aimErr);
    else
        r.log{end + 1} = sprintf('Decision: MISS, %s', names{code});
    end
end
