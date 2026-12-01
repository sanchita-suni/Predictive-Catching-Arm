function sc = catch_scene_init(ax, run, opts)
%CATCH_SCENE_INIT Draw the static scene for one catch run.
%   sc = catch_scene_init(ax, run)
%   sc = catch_scene_init(ax, run, opts)
%
%   ax   - axes to draw into (a fresh one per run is safest)
%   run  - from prepare_catch_run
%   opts - struct, all optional:
%            .title      axes title (default: method summary)
%            .fontScale  multiply all font sizes (default 1)
%            .legend     show a legend (default true)
%            .view       [az el] (default [135 20])
%            .zoom       camera zoom factor (default 1)
%
%   sc - scene state; advance it with sc = catch_scene_update(sc, t).
%
%   WHY THE ROBOT IS DRAWN THIS WAY
%   The robot is drawn ONCE, with an explicit 'Parent', and then moved
%   with show(..., 'FastUpdate', true), which only updates its transforms.
%   The previous animation called show() with PreservePlot = true on every
%   frame and deleted the previous frame's robot graphics by hand. Each of
%   those show() calls re-runs the toolbox's figure set-up, which attaches
%   figure-level managers, listeners and an axes DeleteFcn. On the second
%   run in one MATLAB session that churn deleted the axes part-way through
%   the animation (MATLAB:hg:axes:BadAxesHandle in the drag-on stage of
%   run_all). The failure was timing-dependent (instrumenting the axes made
%   it disappear), which is why the fix removes the per-frame show() churn
%   rather than patching around it. Each robot copy owns one axes, so two
%   scenes can share a figure (the before/after video).

    if nargin < 3, opts = struct(); end
    fs = get_opt(opts, 'fontScale', 1);
    s  = run.s;
    r  = run.r;
    ctx = run.ctx;
    tFull = run.tFull;
    posFull = run.posFull;

    if ~isgraphics(ax, 'axes')
        error('catch_scene:badAxes', 'catch_scene_init needs a valid axes handle.');
    end
    cla(ax, 'reset');

    % --- Robot: drawn once, then moved with FastUpdate --------------------
    sc.robot = copy(ctx.robotRow);
    q0 = joint_traj_eval(r.traj, 0);
    show(sc.robot, q0, 'Parent', ax, 'PreservePlot', false, 'FastUpdate', true, 'Frames', 'off');
    hold(ax, 'on');

    % show() sets its own camera; put the project's view back.
    xMax = max(3.1, max(posFull(:, 1)) + 0.1);
    zMax = max(2.0, max(posFull(:, 3)) + 0.3);
    ax.Projection = 'orthographic';
    ax.CameraViewAngleMode = 'auto';
    axis(ax, 'equal');
    xlim(ax, [-0.4 xMax]);  ylim(ax, [-0.9 0.9]);  zlim(ax, [0 zMax]);
    v = get_opt(opts, 'view', [135 20]);
    view(ax, v(1), v(2));
    zoomF = get_opt(opts, 'zoom', 1);
    if zoomF ~= 1
        camzoom(ax, zoomF);
    end
    grid(ax, 'on');
    ax.Color = 'w';
    ax.GridColor = [0.80 0.80 0.80];
    ax.FontSize = 9 * fs;
    xlabel(ax, 'X (m)');  ylabel(ax, 'Y (m)');  zlabel(ax, 'Z (m)');

    % show() also adds a small orientation triad in the figure corner;
    % hide it to keep the picture clean.
    cf = findall(ancestor(ax, 'figure'), 'Type', 'axes', 'Tag', 'CornerCoordinateFrame');
    set(cf, 'Visible', 'off');
    set(findall(cf), 'Visible', 'off');

    % --- Static reference geometry ----------------------------------------
    hFloor = patch(ax, [-0.4 xMax xMax -0.4], [-0.9 -0.9 0.9 0.9], [0 0 0 0], [0.94 0.94 0.94], ...
                   'EdgeColor', 'none', 'FaceLighting', 'none', 'HandleVisibility', 'off');
    uistack(hFloor, 'bottom');
    [sx, sy, sz] = sphere(24);
    ws = ctx.ws;
    if strcmp(s.intercept, 'plane')
        reachDraw = ws.maxReach;
    else
        reachDraw = s.cand.reach;
    end
    mesh(ax, reachDraw * sx + ws.shoulderOffset(1), reachDraw * sy + ws.shoulderOffset(2), ...
         max(reachDraw * sz + ws.shoulderOffset(3), 0), ...
         'FaceColor', 'none', 'EdgeColor', [0.45 0.45 0.85], 'EdgeAlpha', 0.15, 'HandleVisibility', 'off');
    if strcmp(s.intercept, 'plane')
        [pY, pZ] = meshgrid([-0.9 0.9], [0 zMax]);
        mesh(ax, s.catchPlaneX * ones(size(pY)), pY, pZ, 'FaceColor', 'none', ...
             'EdgeColor', [0.2 0.7 0.8], 'EdgeAlpha', 0.5, 'HandleVisibility', 'off');
    end

    above = posFull(:, 3) >= 0;
    hPath = plot3(ax, posFull(above, 1), posFull(above, 2), posFull(above, 3), '--', ...
                  'Color', [0.65 0.65 0.65], 'LineWidth', 1.2);

    % --- Dynamic elements (hidden until their stage) ----------------------
    cFirst = [0.90 0.55 0.10];
    cCorr  = [0.10 0.55 0.35];
    o1 = r.obs1;
    if isempty(o1), o1 = NaN(1, 3); end
    hObs1 = plot3(ax, o1(:, 1), o1(:, 2), o1(:, 3), 'o', 'MarkerSize', 5, ...
                  'MarkerFaceColor', [0.15 0.35 0.75], 'MarkerEdgeColor', 'none', 'Visible', 'off');
    if ~isempty(r.obs2)
        o2 = r.obs2(s.nObs + 1:end, :);
    else
        o2 = NaN(1, 3);
    end
    hObs2 = plot3(ax, o2(:, 1), o2(:, 2), o2(:, 3), 'o', 'MarkerSize', 3, ...
                  'MarkerFaceColor', [0.45 0.65 0.95], 'MarkerEdgeColor', 'none', 'Visible', 'off');

    [pred1X, pred1P] = predicted_path(r.model1, r.tReact, r.tCatch1, s.g);
    hPred1 = plot3(ax, pred1P(:, 1), pred1P(:, 2), pred1P(:, 3), ':', 'Color', cFirst, ...
                   'LineWidth', 2, 'Visible', 'off');
    hPt1 = plot3(ax, r.pos1(1), r.pos1(2), r.pos1(3), 'o', 'MarkerSize', 14, 'LineWidth', 2.5, ...
                 'Color', cFirst, 'Visible', 'off');
    [~, pred2P] = predicted_path(r.model2, r.tCorr, r.tCatch, s.g);
    hPred2 = plot3(ax, pred2P(:, 1), pred2P(:, 2), pred2P(:, 3), ':', 'Color', cCorr, ...
                   'LineWidth', 2, 'Visible', 'off');
    hPt2 = plot3(ax, r.target(1), r.target(2), r.target(3), 'd', 'MarkerSize', 13, 'LineWidth', 2.5, ...
                 'Color', cCorr, 'Visible', 'off');

    tTrail = (0:0.01:tFull(end))';
    trailP = true_position_at(tFull, posFull, tTrail);
    hTrail = plot3(ax, NaN, NaN, NaN, '-', 'Color', [0.85 0.20 0.20], 'LineWidth', 2);
    hBall  = plot3(ax, posFull(1, 1), posFull(1, 2), posFull(1, 3), 'o', 'MarkerSize', 11, ...
                   'MarkerFaceColor', [0.85 0.15 0.15], 'MarkerEdgeColor', [0.5 0 0]);

    if get_opt(opts, 'legend', true)
        legend(ax, [hPath, hObs1, hPt1, hPt2, hBall], ...
               {'True ball path', 'Observations', 'First predicted catch', ...
                'Corrected catch point', 'Ball'}, ...
               'Location', 'southwest', 'AutoUpdate', 'off', 'FontSize', 8 * fs);
    end

    ttl = get_opt(opts, 'title', default_title(s));
    title(ax, ttl, 'FontSize', 12 * fs, 'FontWeight', 'bold');

    hLabel = text(ax, 0.02, 0.97, '', 'Units', 'normalized', 'FontSize', 15 * fs, ...
                  'FontWeight', 'bold', 'VerticalAlignment', 'top', 'Color', [0.15 0.15 0.15]);
    hSub   = text(ax, 0.02, 0.89, '', 'Units', 'normalized', 'FontSize', 10.5 * fs, ...
                  'VerticalAlignment', 'top', 'Color', [0.30 0.30 0.30]);
    hTime  = text(ax, 0.98, 0.03, '', 'Units', 'normalized', 'FontSize', 10 * fs, ...
                  'HorizontalAlignment', 'right', 'Color', [0.35 0.35 0.35]);

    % --- Events -------------------------------------------------------------
    % The ball attaches to the cup only if the evaluation counts a catch AND
    % the ball physically comes within the catch radius. Otherwise the
    % caption names the reason the evaluation gives.
    ev.tReact  = r.tReact;
    ev.tCorr   = r.tCorr;
    ev.corr    = r.corrApplied;
    ev.caught  = r.caught && r.contact.caught;
    ev.tCaught = r.contact.t;
    if ev.caught
        ev.tEnd = ev.tCaught;
    else
        tPass = max([r.tCatch, r.contact.tMin, r.tReact + 0.5], [], 'omitnan');
        ev.tEnd = tPass + 0.12;
    end
    reasons = {'unreachable', 'IK failed', 'too slow', 'aim error'};
    if ev.caught
        ev.endText = 'Caught';
        ev.endSub  = sprintf('ball within %.0f mm of the cup, aim error %.0f mm', ...
                             1000 * s.catchRadius, 1000 * r.aimErr);
    elseif r.failReason > 0
        ev.endText = ['Miss: ' reasons{r.failReason}];
        ev.endSub  = miss_detail(r, s);
    else
        ev.endText = 'Miss: ball passed outside the cup';
        ev.endSub  = sprintf('closest approach %.0f mm (radius %.0f mm)', ...
                             1000 * r.contact.minDist, 1000 * s.catchRadius);
    end

    iGround = find(posFull(:, 3) <= 0, 1, 'first');
    if isempty(iGround), iGround = numel(tFull); end

    sc.ax = ax;  sc.run = run;  sc.ev = ev;
    sc.h = struct('obs1', hObs1, 'obs2', hObs2, 'pred1', hPred1, 'pt1', hPt1, ...
                  'pred2', hPred2, 'pt2', hPt2, 'trail', hTrail, 'ball', hBall, ...
                  'label', hLabel, 'sub', hSub, 'time', hTime);
    sc.tTrail = tTrail;  sc.trailP = trailP;
    sc.tGround = tFull(iGround);  sc.pGround = posFull(iGround, :);
    sc.pred1X = pred1X;
    sc.caughtFrom = [];
    sc.stage = '';
end

% ------------------------------------------------------------------------
function [t, P] = predicted_path(model, tStart, tStop, g)
    if isempty(model) || isnan(tStart) || isnan(tStop)
        t = NaN;  P = NaN(1, 3);
        return;
    end
    t = linspace(tStart, tStop + 0.08, 60)';
    P = ball_model_position(model, t, g);
end

% ------------------------------------------------------------------------
function txt = miss_detail(r, s)
    switch r.failReason
        case 1
            txt = 'no catch point inside the reachable workspace';
        case 2
            txt = 'inverse kinematics did not converge';
        case 3
            if ~isnan(r.Treq2) && r.corrApplied
                txt = sprintf('correction move needs %.2f s, only %.2f s left', r.Treq2, r.tCatch - r.tCorr);
            else
                txt = sprintf('move needs %.2f s, only %.2f s available', r.Treq1, r.tCatch1 - r.tReact);
            end
        case 4
            txt = sprintf('arrived on time but aimed %.0f mm off (radius %.0f mm)', ...
                          1000 * r.aimErr, 1000 * s.catchRadius);
        otherwise
            txt = '';
    end
end

% ------------------------------------------------------------------------
function t = default_title(s)
    if strcmp(s.method, 'baseline')
        t = 'Original method';
    else
        t = 'With the fixes';
    end
end

% ------------------------------------------------------------------------
function v = get_opt(s, name, default)
    if isfield(s, name) && ~isempty(s.(name))
        v = s.(name);
    else
        v = default;
    end
end
