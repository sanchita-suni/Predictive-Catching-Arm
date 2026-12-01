function sel = select_intercept(model, tNow, q0, qd0, qdd0, seedQ, ctx, s, margin)
%SELECT_INTERCEPT Time-optimal choice of where and when to catch the ball.
%   sel = select_intercept(model, tNow, q0, qd0, qdd0, seedQ, ctx, s, margin)
%
%   Instead of forcing the catch onto a fixed plane, walk along the
%   PREDICTED ball path p(t) and, for each candidate catch time, ask how
%   much time the arm would have to spare:
%
%       slack(t) = (t - tNow) - Treq(t)
%
%   where Treq is the minimum duration of a limit-respecting joint move
%   from the arm's current state to the IK solution for p(t). The best
%   candidate is the one with the LARGEST slack: the easiest catch, not
%   the one at a predetermined place.
%
%   model      - fitted ball model (ball_model_position)
%   tNow       - time the move would start (s)
%   q0,qd0,qdd0- arm state at tNow (1x6). With zero velocity and
%                acceleration the closed-form rest-to-rest planner is used,
%                otherwise the sampled state planner (plan_joint_motion_state).
%   seedQ      - 1x6 IK seed for the first candidate
%   ctx        - from load_catch_robot
%   s          - from catch_settings (uses s.cand, s.g, s.ikWeights, s.plan)
%   margin     - slack (s) required to call the best candidate feasible
%
%   Candidates: every s.cand.dt from tNow, kept only if the predicted
%   point is within s.cand.reach of the shoulder, at least s.cand.xMin in
%   front of the base and at least s.cand.zMin above the floor. The exact
%   moment the path ENTERS that region is added as an extra candidate,
%   because when the ball comes in from above that first reachable point
%   is usually the cheapest one. At most s.cand.maxN candidates are kept
%   (evenly spaced). IK for each candidate is warm-started from the
%   previous candidate's solution, which is fast and keeps neighbouring
%   solutions on the same branch.
%
%   sel fields:
%     found    - at least one candidate had an IK solution
%     feasible - best slack >= margin
%     failCode - 0 ok, 1 no reachable candidate, 2 IK failed everywhere,
%                3 best candidate too slow
%     t, pos, q, Treq, slack - the chosen candidate
%     cands    - struct with every candidate's t, pos, ikOK, slack

    c  = s.cand;
    g  = s.g;
    ws = ctx.ws;
    N  = numel(q0);

    sel = struct('found', false, 'feasible', false, 'failCode', 1, ...
                 't', NaN, 'pos', NaN(1, 3), 'q', [], 'Treq', NaN, 'slack', -Inf, ...
                 'cands', struct('t', [], 'pos', zeros(0, 3), 'ikOK', false(0, 1), 'slack', []));

    % --- Candidate times along the predicted path -------------------------
    nGrid = round(c.horizon / c.dt);
    tGrid = tNow + c.dt * (1:nGrid)';
    P     = ball_model_position(model, tGrid, g);
    ok    = in_catch_region(P, ws, c);
    if ~any(ok)
        return;                                  % failCode 1: nothing reachable
    end

    tC = tGrid(ok);
    PC = P(ok, :);

    % Exact entry into the reachable region (to 1 ms), between the last
    % grid point outside it and the first one inside.
    i1 = find(ok, 1, 'first');
    if i1 > 1
        tf = linspace(tGrid(i1 - 1), tGrid(i1), 21)';
        Pf = ball_model_position(model, tf, g);
        j  = find(in_catch_region(Pf, ws, c), 1, 'first');
        if ~isempty(j) && tf(j) < tGrid(i1) - 1e-9
            tC = [tf(j); tC];
            PC = [Pf(j, :); PC];
        end
    end

    % Cap the number of candidates (keeps the entry point, spreads the rest)
    if numel(tC) > c.maxN
        keep = unique(round(linspace(1, numel(tC), c.maxN)));
        tC = tC(keep);
        PC = PC(keep, :);
    end

    % --- IK + minimum move time for each candidate ------------------------
    nC    = numel(tC);
    ikOK  = false(nC, 1);
    slack = -Inf(nC, 1);
    Treq  = Inf(nC, 1);
    Q     = zeros(nC, N);
    atRest = ~any(qd0) && ~any(qdd0);

    seed = ctx.homeConfig;
    for j = 1:N, seed(j).JointPosition = seedQ(j); end

    for i = 1:nC
        [cfg, info] = ctx.ik(ctx.eeBody, trvec2tform(PC(i, :)), s.ikWeights, seed);
        q = [cfg.JointPosition];
        if ~ik_reached(ctx, info, q, PC(i, :), s.ikTol)
            continue;                            % keep the previous seed
        end
        seed = cfg;                              % warm start the next candidate
        ikOK(i) = true;
        Q(i, :) = q;

        Tavail = tC(i) - tNow;
        if atRest
            [~, ~, Treq(i)] = plan_joint_motion(q0, q, ctx.vLim, ctx.aLim, Tavail);
        else
            [~, ~, Treq(i)] = plan_joint_motion_state(q0, qd0, qdd0, q, ctx.vLim, ctx.aLim, ...
                                                      Tavail, s.plan.nSamples);
        end
        slack(i) = Tavail - Treq(i);
    end

    sel.cands = struct('t', tC, 'pos', PC, 'ikOK', ikOK, 'slack', slack);

    if ~any(ikOK)
        sel.failCode = 2;
        return;
    end

    slack(~ikOK) = -Inf;
    [best, ib] = max(slack);
    sel.found    = true;
    sel.t        = tC(ib);
    sel.pos      = PC(ib, :);
    sel.q        = Q(ib, :);
    sel.Treq     = Treq(ib);
    sel.slack    = best;
    sel.feasible = best >= margin;
    sel.failCode = 3 * ~sel.feasible;
end
