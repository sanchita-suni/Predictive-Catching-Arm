function sc = catch_scene_update(sc, t)
%CATCH_SCENE_UPDATE Advance a catch scene to time t (s).
%   sc = catch_scene_update(sc, t)
%
%   Moves the arm along the executed trajectory (the same one the
%   evaluation scored), moves the ball along its true path, reveals the
%   predictions as they are made, and updates the caption:
%     "Tracking the throw" -> "First look" -> "Correction" ->
%     "Caught" or "Miss: <reason>".
%   Does not call drawnow; the caller decides when to render.

    if ~isgraphics(sc.ax, 'axes')
        error('catch_scene:axesGone', ['The animation axes was deleted while the run was ' ...
              'still drawing (was the figure closed?).']);
    end

    run = sc.run;  r = run.r;  s = run.s;  ev = sc.ev;  h = sc.h;

    % --- Arm -----------------------------------------------------------------
    q = joint_traj_eval(r.traj, t);
    show(sc.robot, q, 'Parent', sc.ax, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');

    % --- Ball ----------------------------------------------------------------
    if ev.caught && t >= ev.tCaught
        T = getTransform(sc.robot, q, run.ctx.eeBody);
        rest = T(1:3, 4)' + 0.05 * T(1:3, 3)';     % just in front of the tool
        if isempty(sc.caughtFrom)
            sc.caughtFrom = true_position_at(run.tFull, run.posFull, ev.tCaught);
        end
        a = min((t - ev.tCaught) / 0.08, 1);
        a = 3 * a^2 - 2 * a^3;                      % smoothstep settle
        ball = (1 - a) * sc.caughtFrom + a * rest;
        tTrailEnd = ev.tCaught;
    elseif t >= sc.tGround
        ball = [sc.pGround(1:2), 0];
        tTrailEnd = sc.tGround;
    else
        ball = true_position_at(run.tFull, run.posFull, t);
        tTrailEnd = t;
    end
    set(h.ball, 'XData', ball(1), 'YData', ball(2), 'ZData', ball(3));
    k = sc.tTrail <= tTrailEnd;
    set(h.trail, 'XData', [sc.trailP(k, 1); ball(1)], 'YData', [sc.trailP(k, 2); ball(2)], ...
                 'ZData', [sc.trailP(k, 3); ball(3)]);

    % --- Stage ---------------------------------------------------------------
    if t >= ev.tEnd
        stage = 'end';
    elseif ev.corr && t >= ev.tCorr
        stage = 'corr';
    elseif ~isnan(ev.tCorr) && t >= ev.tCorr
        stage = 'nocorr';
    elseif t >= ev.tReact
        stage = 'first';
    else
        stage = 'track';
    end

    showFirst = t >= ev.tReact;
    showCorr  = ev.corr && t >= ev.tCorr;
    set([h.obs1, h.pred1, h.pt1], 'Visible', onoff(showFirst));
    set([h.obs2, h.pred2, h.pt2], 'Visible', onoff(showCorr));
    if showCorr
        set(h.pred1, 'LineStyle', ':', 'Color', [0.95 0.80 0.60]);   % fade the old guess
    end

    if ~strcmp(stage, sc.stage)
        switch stage
            case 'track'
                lab = 'Tracking the throw';
                sub = sprintf('collecting %d noisy position samples (%.0f mm noise)', ...
                              s.nObs, 1000 * s.noiseStd);
                col = [0.15 0.15 0.15];
            case 'first'
                lab = sprintf('First look: %d samples', s.nObs);
                sub = sprintf('aim for t = %.2f s, %.0f ms to spare', r.tCatch1, ...
                              1000 * (r.tCatch1 - r.tReact - r.Treq1));
                col = [0.75 0.42 0.05];
            case 'corr'
                lab = sprintf('Correction: %d samples', r.nObsCorr);
                if r.research
                    sub = sprintf('target moved %.0f mm, new catch at t = %.2f s', 1000 * r.shift, r.tCatch);
                else
                    sub = sprintf('target moved %.0f mm, replanned from the arm''s current motion', ...
                                  1000 * r.shift);
                end
                col = [0.05 0.45 0.28];
            case 'nocorr'
                lab = sprintf('Correction check: %d samples', r.nObsCorr);
                sub = 'target moved < 1 cm, plan kept';
                col = [0.05 0.45 0.28];
            case 'end'
                lab = ev.endText;
                sub = ev.endSub;
                if ev.caught
                    col = [0.05 0.50 0.20];
                else
                    col = [0.75 0.15 0.10];
                end
        end
        set(h.label, 'String', lab, 'Color', col);
        set(h.sub, 'String', sub);
        sc.stage = stage;
    end
    set(h.time, 'String', sprintf('t = %.2f s', t));
end

% ------------------------------------------------------------------------
function v = onoff(tf)
    if tf, v = 'on'; else, v = 'off'; end
end
