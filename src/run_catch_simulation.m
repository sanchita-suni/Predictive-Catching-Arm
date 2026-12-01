function [logLines, run] = run_catch_simulation(params, ax)
%RUN_CATCH_SIMULATION One full catch run with animation (GUI, run_all, demo).
%   logLines = run_catch_simulation(params, ax)
%   [logLines, run] = run_catch_simulation(params, ax)
%
%   params - struct; see prepare_catch_run for the pipeline fields
%            (method, p0, v0, dragK, readyVals, noiseStd, catchRadius,
%            nObs, catchPlaneX, corrFrac, noiseSeed, ...). Also:
%              playbackSpeed - multiplier on playback (higher = shorter
%                              pause per frame; rendering cost is separate)
%              frameTimes    - times to draw (default: every 20 ms sample
%                              until the outcome is clear)
%              onFrame       - optional function handle called after each
%                              frame is drawn: onFrame(t, scene)
%              sceneOpts     - options for catch_scene_init
%   ax     - axes to draw into. Pass [] to run the pipeline without drawing.
%
%   logLines - cell array of strings for the console or the GUI log box
%   run      - everything computed (see prepare_catch_run), plus .scene
%
%   The decisions and the arm motion come from simulate_catch, the same
%   code the catch-rate study scores, so what is drawn is exactly what is
%   counted.

    logLines = {};
    function addLog(varargin)
        logLines{end+1} = sprintf(varargin{:});
    end

    if ~isfield(params, 'playbackSpeed') || isempty(params.playbackSpeed)
        params.playbackSpeed = 1;
    end

    run = prepare_catch_run(params);
    s = run.s;
    addLog('Method: %s (intercept %s, replan %s, predictor %s, correction at %.0f%%)', ...
           s.method, s.intercept, s.replan, s.predictor, 100 * s.corrFrac);
    addLog('Throw: p0=[%.2f %.2f %.2f] m, v0=[%.2f %.2f %.2f] m/s, drag k=%.4f 1/m', ...
           params.p0, params.v0, run.dragK);
    addLog('noise=%.3f m, catch radius=%.2f m, first look=%d samples', s.noiseStd, s.catchRadius, s.nObs);
    if ~run.ok
        addLog('ERROR: %s', run.msg);
        return;
    end

    % DH chain vs toolbox forward kinematics at the start pose
    ctx  = run.ctx;
    Tbase = [-1 0 0 0; 0 -1 0 0; 0 0 1 0; 0 0 0 1];   % URDF base_link <-> DH frame {0}
    T_dh  = Tbase * forward_kinematics_dh(ctx.homeVals, ur5e_dh_parameters());
    T_tbx = getTransform(ctx.robotRow, ctx.homeVals, ctx.eeBody);
    addLog('DH-chain vs toolbox FK difference at start pose: %.1f mm', 1000 * norm(T_dh(1:3,4) - T_tbx(1:3,4)));

    r = run.r;
    for i = 1:numel(r.log)
        addLog('%s', r.log{i});
    end
    if ~isnan(r.aimErr)     % NaN when the chain stopped before choosing a final aim
        addLog('Final aim vs the ball''s true position at the catch time: %.1f mm', 1000 * r.aimErr);
    end
    if r.contact.caught
        addLog('Contact check: ball within the catch radius at t=%.3f s', r.contact.t);
    else
        addLog('Contact check: closest approach %.1f mm at t=%.3f s', 1000 * r.contact.minDist, r.contact.tMin);
    end
    if r.caught && r.contact.caught
        addLog('RESULT: CAUGHT at t=%.3f s', r.contact.t);
    else
        addLog('RESULT: MISS');
    end

    if isempty(ax)
        return;
    end

    % --- Animate ------------------------------------------------------------
    sceneOpts = struct();
    if isfield(params, 'sceneOpts'), sceneOpts = params.sceneOpts; end
    sc = catch_scene_init(ax, run, sceneOpts);

    if isfield(params, 'frameTimes') && ~isempty(params.frameTimes)
        frameTimes = params.frameTimes;
    else
        tStop = min(run.tFull(end), sc.ev.tEnd + 0.6);
        frameTimes = run.tFull(run.tFull <= tStop);
    end
    onFrame = [];
    if isfield(params, 'onFrame'), onFrame = params.onFrame; end
    basePause = 0.02 / max(params.playbackSpeed, 0.01);

    for i = 1:numel(frameTimes)
        sc = catch_scene_update(sc, frameTimes(i));
        drawnow;
        if ~isempty(onFrame)
            onFrame(frameTimes(i), sc);
        end
        if basePause > 0 && isfinite(basePause)
            pause(basePause);
        end
    end
    run.scene = sc;
end
