function run = prepare_catch_run(params)
%PREPARE_CATCH_RUN Simulate one throw and run the catch pipeline (no drawing).
%   run = prepare_catch_run(params)
%
%   params - struct (all optional except p0, v0):
%     method        'new' (default) or 'baseline', see catch_settings
%     intercept, replan, predictor, corrFrac, useCorrect
%                   override single switches of that method
%     readyVals     1x6 start pose (rad), default upright ready pose
%     p0, v0        1x3 ball start position (m) and velocity (m/s)
%     dragK         air drag on the ball (1/m), default 0
%     noiseStd, catchRadius, nObs, catchPlaneX
%                   problem parameters (defaults from catch_settings)
%     noiseSeed     seed for the observation noise; if absent the global
%                   random stream is used
%     ctx           a robot context from load_catch_robot, to reuse
%
%   run fields: ok, msg, s, ctx, tFull, posFull, r (from simulate_catch),
%               dragK, log (cell of strings)
%
%   Shared by run_catch_simulation (GUI / run_all) and export_animation,
%   so every picture comes from exactly the computation that is scored.

    run = struct('ok', false, 'msg', '', 's', [], 'ctx', [], 'tFull', [], ...
                 'posFull', [], 'r', [], 'dragK', 0, 'log', {{}});

    method = get_field(params, 'method', 'new');
    s = catch_settings(method);
    for f = {'intercept', 'replan', 'predictor', 'corrFrac', 'useCorrect', ...
             'noiseStd', 'catchRadius', 'nObs', 'catchPlaneX'}
        v = get_field(params, f{1}, []);
        if ~isempty(v) && ~(isnumeric(v) && any(isnan(v)))
            s.(f{1}) = v;
        end
    end
    s.nObs = max(3, round(s.nObs));
    s.drag.sigmaObs = s.noiseStd;
    run.s = s;

    dragK = get_field(params, 'dragK', 0);
    if isempty(dragK) || isnan(dragK), dragK = 0; end
    run.dragK = dragK;

    readyVals = get_field(params, 'readyVals', [0, -pi/2, 0, -pi/2, 0, 0]);
    ctx = get_field(params, 'ctx', []);
    if isempty(ctx)
        ctx = load_catch_robot(readyVals);
    end
    run.ctx = ctx;

    % --- True ball trajectory --------------------------------------------
    g  = s.g;
    p0 = params.p0(:)';
    v0 = params.v0(:)';
    % Long enough for the ball to reach the floor (drag slows it down, so
    % give the drag case extra headroom).
    disc = v0(3)^2 + 4 * 4.905 * p0(3);
    if disc >= 0 && p0(3) > 0
        tFloor = (v0(3) + sqrt(disc)) / (2 * 4.905);
    else
        tFloor = 2;
    end
    simEnd = min(max((1 + 0.35 * (dragK > 0)) * tFloor + 0.3, 0.5), 8);
    tFull = (0:0.02:simEnd)';
    [~, posFull] = generate_ball_trajectory(p0, v0, g, tFull, dragK);
    run.tFull = tFull;
    run.posFull = posFull;

    if s.nObs >= numel(tFull)
        run.msg = 'nObs is too large for the simulated time span.';
        return;
    end

    % --- Observation noise: each sample observed once --------------------
    seed = get_field(params, 'noiseSeed', []);
    if isempty(seed)
        nz = s.noiseStd * randn(numel(tFull), 3);
    else
        rs = RandStream('mt19937ar', 'Seed', seed);
        nz = s.noiseStd * randn(rs, numel(tFull), 3);
    end

    run.r  = simulate_catch(ctx, s, tFull, posFull, @(n) posFull(1:n, :) + nz(1:n, :));
    run.ok = true;
end

% ------------------------------------------------------------------------
function v = get_field(s, name, default)
    if isfield(s, name)
        v = s.(name);
    else
        v = default;
    end
end
