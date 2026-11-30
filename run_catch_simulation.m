function logLines = run_catch_simulation(params, ax)
%RUN_CATCH_SIMULATION Full catching pipeline, parameterized for the GUI.
%   logLines = run_catch_simulation(params, ax)
%
%   params - struct with fields:
%     playbackSpeed - multiplier on playback (higher = shorter per-frame
%                     pause; does NOT eliminate per-frame rendering cost)
%     readyVals     - 1x6 starting joint configuration (rad)
%     p0, v0        - 1x3 ball starting position (m) / velocity (m/s)
%     catchPlaneX   - target plane for prediction (m)
%     noiseStd      - observation noise (m)
%     catchRadius   - contact radius counted as "caught" (m)
%     nObs          - number of early samples used for the first prediction
%   ax - axes handle to draw the animation into
%
%   logLines - cell array of strings (one per log line), for display in
%              the GUI's output box. Same information main_catching_sim.m
%              prints to the console, just captured instead of printed.
%
%   This is the same pipeline as main_catching_sim.m — perception,
%   prediction, DH-based FK cross-check, motion planning with joint
%   limits, a mid-flight reactive correction, and contact-based catch
%   detection — refactored to take parameters instead of hardcoded
%   values and to draw into a caller-supplied axes instead of creating
%   its own figure.

    logLines = {};
    function addLog(varargin)
        logLines{end+1} = sprintf(varargin{:}); %#ok<AGROW>
    end

    addLog('Parameters used: playbackSpeed=%.2f, p0=[%.2f %.2f %.2f], v0=[%.2f %.2f %.2f]', ...
           params.playbackSpeed, params.p0, params.v0);
    % Air drag on the ball. Optional so that older callers that don't set
    % it keep the original drag-free behaviour.
    if isfield(params, 'dragK') && ~isempty(params.dragK) && ~isnan(params.dragK)
        dragK = params.dragK;
    else
        dragK = 0;
    end

    addLog('  catchPlaneX=%.2f, noiseStd=%.3f, catchRadius=%.2f, nObs=%d, dragK=%.4f', ...
           params.catchPlaneX, params.noiseStd, params.catchRadius, params.nObs, dragK);
    if dragK > 0
        addLog('  NOTE: ball has air drag, but the predictor still assumes drag-free');
        addLog('        flight — expect a systematic aim bias the correction must absorb.');
    end

    %% 1. Load UR5e robot model
    try
        robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
    catch
        addLog('universalUR5e not found — falling back to universalUR5.');
        robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
    end

    eeBody = "tool0";
    homeConfig = homeConfiguration(robot);
    for k = 1:numel(homeConfig)
        homeConfig(k).JointPosition = params.readyVals(k);
    end
    [vLim, aLim] = ur5e_joint_limits();

    %% 1b. DH-based forward kinematics cross-check
    dhTable = ur5e_dh_parameters();
    homeValsCheck = [homeConfig.JointPosition];

    Tbase = [-1 0 0 0; 0 -1 0 0; 0 0 1 0; 0 0 0 1]; % URDF base_link<->DH frame{0} 180-deg offset
    T_dh  = Tbase * forward_kinematics_dh(homeValsCheck, dhTable);
    T_tbx = getTransform(robot, homeConfig, eeBody);
    posErr_mm = 1000 * norm(T_dh(1:3,4) - T_tbx(1:3,4));
    addLog('DH-chain vs toolbox FK difference at start pose: %.1f mm', posErr_mm);

    %% 2. Ball trajectory
    g  = [0 0 -9.81];
    p0 = params.p0(:)';
    v0 = params.v0(:)';
    catchPlaneX = params.catchPlaneX;
    catchRadius = params.catchRadius;
    groundZ = 0.0;

    if v0(1) == 0 || sign(catchPlaneX - p0(1)) ~= sign(v0(1))
        addLog('ERROR: with this p0/v0, the ball never crosses catchPlaneX. Adjust parameters.');
        return;
    end
    trueCatchTime = (catchPlaneX - p0(1)) / v0(1);

    % Floor-impact time (for an adequate simulation time span), from the
    % positive root of z0 + vz0*t - 4.905*t^2 = 0
    disc = v0(3)^2 + 4 * 4.905 * p0(3);
    if disc >= 0 && p0(3) > 0
        floorImpactTime = (v0(3) + sqrt(disc)) / (2 * 4.905);
    else
        floorImpactTime = trueCatchTime; % fallback
    end

    % Drag slows the ball, so the flight lasts longer than the drag-free
    % estimate used above — give the time span extra headroom when it's on.
    dragMargin = 1 + 0.35 * (dragK > 0);
    simEnd = dragMargin * max([trueCatchTime, floorImpactTime]) + 0.3;
    simEnd = min(max(simEnd, 0.5), 8); % sane bounds
    tSpan = 0:0.02:simEnd;
    [tFull, posFull, ~] = generate_ball_trajectory(p0, v0, g, tSpan, dragK);

    % Ground truth straight from the simulated trajectory. With drag there
    % is no closed form for the crossing, so the analytic formula above is
    % only used for sizing the time span, never as the scoring target.
    [trueCatchTime, trueCatchPos] = true_plane_crossing(tFull, posFull, catchPlaneX);
    if isnan(trueCatchTime)
        addLog('ERROR: ball never reaches the catch plane within the simulated time span.');
        return;
    end

    %% 3. PERCEPTION + PREDICTION
    nObs = max(3, round(params.nObs));
    if nObs >= numel(tFull)
        addLog('ERROR: nObs is too large for the simulated time span.');
        return;
    end
    tObs = tFull(1:nObs);
    noiseStd = params.noiseStd;
    posObs = posFull(1:nObs, :) + noiseStd * randn(nObs, 3);

    tReactionStart = tObs(end);
    [tCatch1, posCatch1] = predict_intercept(tObs, posObs, g, catchPlaneX);

    if tCatch1 <= tReactionStart
        addLog('ERROR: predicted catch time is before the arm finishes sensing. Reduce nObs or slow the throw.');
        return;
    end

    %% 3b. Workspace check
    ws = ur5e_workspace();
    distFromShoulder1 = norm(posCatch1(:) - ws.shoulderOffset);
    addLog('Distance from shoulder to predicted catch point: %.3f m (reach limit: %.3f m)', ...
           distFromShoulder1, ws.maxReach);
    if distFromShoulder1 > ws.maxReach
        addLog('WARNING: predicted catch point is outside the reachable workspace.');
    end

    %% 4. MOTION PLANNING — segment 1
    ik = inverseKinematics('RigidBodyTree', robot);
    weights = [0.1 0.1 0.1 1 1 1];
    targetPose1 = trvec2tform(posCatch1);
    [catchConfig1, solInfo1] = ik(eeBody, targetPose1, weights, homeConfig);
    addLog('Initial plan (from %d samples): catch at %.3fs, [%.3f %.3f %.3f] m', ...
           nObs, tCatch1, posCatch1);
    addLog('IK exit flag: %d (%s)', solInfo1.ExitFlag, solInfo1.Status);

    % Jacobian check at the catch pose: per the slides, the manipulator
    % Jacobian maps joint velocities to end-effector velocity, and a
    % poorly-conditioned (near-singular) Jacobian means the arm would
    % need very large joint velocities to track the ball smoothly right
    % at the catch point, even though the pose itself is reachable.
    J1 = geometricJacobian(robot, catchConfig1, eeBody);
    manipulability1 = sqrt(det(J1 * J1'));
    condNum1 = cond(J1);
    addLog('Jacobian at catch pose: manipulability %.4f, condition number %.1f', manipulability1, condNum1);
    if condNum1 > 50
        addLog('WARNING: catch pose is near a kinematic singularity (poorly conditioned Jacobian).');
    end

    homeVals = [homeConfig.JointPosition];
    q1Vals   = [catchConfig1.JointPosition];

    Tavail1 = tCatch1 - tReactionStart;
    [Tused1, feasible1, Treq1] = plan_joint_motion(homeVals, q1Vals, vLim, aLim, Tavail1);
    addLog('Window available: %.3fs | min time needed: %.3fs | feasible: %d', Tavail1, Treq1, feasible1);

    %% 5. Reactive correction
    % Fire the correction at 15% of the way to the predicted catch. This is
    % the measured optimum for CATCH RATE, not for aim error — see
    % run_sweep.m. Later firing gives a better estimate but leaves too
    % little flight time to execute the resulting move.
    corrFrac = 0.15;
    if isfield(params, 'corrFrac') && ~isempty(params.corrFrac) && ~isnan(params.corrFrac)
        corrFrac = params.corrFrac;
    end
    tCorrect = tReactionStart + corrFrac * (tCatch1 - tReactionStart);
    idxCorrect = find(tFull >= tCorrect, 1, 'first');
    tCorrect = tFull(idxCorrect);

    tObs2 = tFull(1:idxCorrect);
    posObs2 = posFull(1:idxCorrect, :) + noiseStd * randn(idxCorrect, 3);
    [tCatch2, posCatch2] = predict_intercept(tObs2, posObs2, g, catchPlaneX);

    correctionDistance = norm(posCatch2 - posCatch1);
    applyCorrection = correctionDistance > 0.01 && tCatch2 > tCorrect;
    addLog('Correction check at t=%.3fs: shift = %.1f mm, applied = %d', ...
           tCorrect, 1000 * correctionDistance, applyCorrection);

    q2Vals = []; Tused2 = [];
    if applyCorrection
        qAtCorrect = quintic_eval(homeVals, q1Vals, Tused1, tCorrect - tReactionStart);
        targetPose2 = trvec2tform(posCatch2);
        cfgSeed = homeConfig;
        for j = 1:numel(cfgSeed)
            cfgSeed(j).JointPosition = qAtCorrect(j);
        end
        [catchConfig2, solInfo2] = ik(eeBody, targetPose2, weights, cfgSeed);
        addLog('IK exit flag (segment 2): %d (%s)', solInfo2.ExitFlag, solInfo2.Status);

        q2Vals = [catchConfig2.JointPosition];
        Tavail2 = tCatch2 - tCorrect;
        [Tused2, feasible2, Treq2] = plan_joint_motion(qAtCorrect, q2Vals, vLim, aLim, Tavail2);
        addLog('Window available: %.3fs | min time needed: %.3fs | feasible: %d', Tavail2, Treq2, feasible2);
    end

    addLog('True catch-plane crossing: %.3fs, [%.3f %.3f %.3f] m', trueCatchTime, trueCatchPos);
    finalTargetPos = posCatch1;
    if applyCorrection
        finalTargetPos = posCatch2;
    end
    addLog('Final prediction error: %.1f mm', 1000 * norm(finalTargetPos - trueCatchPos));

    %% 6. Figure setup
    axes(ax); %#ok<LAXES> make this axes current so show() targets it (not all
                          % toolbox versions accept a 'Parent' name-value on show())
    cla(ax);
    show(robot, homeConfig, 'PreservePlot', false, 'Frames', 'off');
    lastRobotObjs = findobj(ax, '-not', 'Type', 'axes'); % everything this first show() created
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    view(ax, 135, 20);
    xMax = max(3.0, p0(1) + 0.3);
    zMax = max(2.0, p0(3) + 1.0);
    xlim(ax, [-0.3 xMax]); ylim(ax, [-1.2 1.2]); zlim(ax, [0 zMax]);
    title(ax, 'UR5e Catching Arm — Interactive Simulation');

    [pY, pZ] = meshgrid([-1.2 1.2], [0 zMax]);
    pX = catchPlaneX * ones(size(pY));
    [sx, sy, sz] = sphere(24);

    % Static reference geometry — drawn ONCE, not every frame
    % Wireframe, not filled/translucent: a filled alpha-blended surf()
    % here caused the opaque ball marker to depth-sort incorrectly and
    % flicker invisible whenever it passed through or behind it.
    mesh(ax, pX, pY, pZ, 'FaceColor', 'none', 'EdgeColor', 'c', 'EdgeAlpha', 0.35);
    mesh(ax, ws.maxReach * sx + ws.shoulderOffset(1), ...
             ws.maxReach * sy + ws.shoulderOffset(2), ...
             ws.maxReach * sz + ws.shoulderOffset(3), ...
             'FaceColor', 'none', 'EdgeColor', [0.4 0.4 0.9], 'EdgeAlpha', 0.25);
    plot3(ax, posFull(:,1), posFull(:,2), posFull(:,3), '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);
    plot3(ax, posObs(:,1), posObs(:,2), posObs(:,3), 'bo', 'MarkerFaceColor', 'b');
    legend(ax, {'Prediction plane (reference only)', 'Reachable workspace (approx.)', ...
                'Uncaught path (if not intercepted)', 'Initial observations'}, 'Location', 'best');
    ballPlot = plot3(ax, p0(1), p0(2), p0(3), 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r');

    % Try to find each body's hgtransform so the robot can be MOVED each
    % frame (updating an existing transform matrix) instead of redrawn.
    % This relies on show() tagging each body's transform with its name —
    % an internal behavior, not guaranteed across every toolbox version —
    % so it's verified here with a fallback to the always-works redraw
    % approach if any lookup fails.
    bodyNames = robot.BodyNames;
    transformHandles = cell(1, numel(bodyNames));
    useFastMove = true;
    for b = 1:numel(bodyNames)
        h = findobj(ax, 'Type', 'hgtransform', 'Tag', bodyNames{b});
        if isempty(h)
            useFastMove = false;
            break;
        end
        transformHandles{b} = h(1);
    end
    if useFastMove
        addLog('Using fast transform-based animation (robot moved via hgtransform).');
    else
        addLog(['Using PreservePlot=true animation (per-body transforms unavailable on this ' ...
                'MATLAB version); only the robot redraws each frame, the rest of the scene is untouched.']);
    end

    %% 7. Animate
    caught = false;
    catchActualTime = NaN;
    minDist = Inf;
    basePause = 0.02 / max(params.playbackSpeed, 0.01);
    CATCH_SMOOTH_FRAMES = 5; % settle onto the end-effector over this many frames, not instantly
    catchStartPos = [];
    framesSinceCatch = 0;

    for i = 1:numel(tFull)
        t = tFull(i);
        axes(ax); %#ok<LAXES> re-assert current axes each frame, in case focus shifted

        if t <= tReactionStart
            q = homeVals;
        elseif ~applyCorrection || t < tCorrect
            q = quintic_eval(homeVals, q1Vals, Tused1, t - tReactionStart);
        else
            qStart2 = quintic_eval(homeVals, q1Vals, Tused1, tCorrect - tReactionStart);
            q = quintic_eval(qStart2, q2Vals, Tused2, t - tCorrect);
        end

        cfg = homeConfig;
        for j = 1:numel(cfg)
            cfg(j).JointPosition = q(j);
        end

        eeTform = getTransform(robot, cfg, eeBody);
        eePos = tform2trvec(eeTform);
        % Point the ball should visually rest at: offset outward along the
        % tool's approach axis (its local Z), so it doesn't sit exactly at
        % tool0's frame origin, which can be inside/at the surface of the
        % robot's own opaque mesh and visually hide the marker. Contact
        % detection below still uses the true eePos, not this offset point.
        eeRestPos = eePos + 0.05 * eeTform(1:3, 3)';

        freeBallPos = posFull(i, :);
        if ~caught
            d = norm(freeBallPos - eePos);
            minDist = min(minDist, d);
            if d <= catchRadius
                caught = true;
                catchStartPos = freeBallPos;
                catchActualTime = t;
                addLog('*** CAUGHT at t=%.3fs — distance %.1f mm ***', t, 1000 * d);
            end
        end

        % Ball follows the TRUE trajectory right up to the moment of
        % contact — it never deviates/snaps toward the arm before then.
        % Once caught, it settles onto the end-effector smoothly over a
        % few frames (eased, not an instant jump) representing contact.
        if caught
            framesSinceCatch = framesSinceCatch + 1;
            alpha = min(framesSinceCatch / CATCH_SMOOTH_FRAMES, 1);
            alpha = 3 * alpha^2 - 2 * alpha^3; % smoothstep
            ballPos = (1 - alpha) * catchStartPos + alpha * eeRestPos;
        elseif freeBallPos(3) <= groundZ
            ballPos = [freeBallPos(1), freeBallPos(2), groundZ];
        else
            ballPos = freeBallPos;
        end

        if useFastMove
            for b = 1:numel(bodyNames)
                Tb = getTransform(robot, cfg, bodyNames{b});
                set(transformHandles{b}, 'Matrix', Tb);
            end
            set(ballPlot, 'XData', ballPos(1), 'YData', ballPos(2), 'ZData', ballPos(3));
        else
            % PreservePlot=true (no FastUpdate) so the static scene — catch
            % plane, workspace sphere, trajectory, observed points, legend,
            % ball — is never touched. Only the robot's own graphics from
            % the PREVIOUS frame are deleted right before drawing the new
            % one, so nothing stacks up and nothing else gets cleared.
            beforeObjs = findobj(ax, '-not', 'Type', 'axes');
            show(robot, cfg, 'PreservePlot', true, 'Frames', 'off');
            afterObjs = findobj(ax, '-not', 'Type', 'axes');
            newRobotObjs = setdiff(afterObjs, beforeObjs);

            if ~isempty(lastRobotObjs)
                delete(lastRobotObjs(isvalid(lastRobotObjs)));
            end
            lastRobotObjs = newRobotObjs;

            set(ballPlot, 'XData', ballPos(1), 'YData', ballPos(2), 'ZData', ballPos(3));
        end

        drawnow;
        if basePause > 0
            pause(basePause);
        end
    end

    if caught
        addLog('RESULT: CAUGHT at t=%.3fs', catchActualTime);
    else
        addLog('RESULT: MISS — closest approach %.1f mm', 1000 * minDist);
    end
end
