%% Robotic Catching Arm — Deliverable 1 Simulation (MATLAB)
% UR5e arm catching a thrown ball using camera-style trajectory
% prediction + inverse kinematics + limit-aware motion planning, with a
% mid-flight reactive correction if the initial prediction drifts.
%
% Physics modeled:
%   - Ball: constant-gravity projectile motion (no air drag — standard
%     simplification at this fidelity).
%   - Catching: the ball stops the instant it comes within catchRadius
%     of the end-effector's ACTUAL position (computed via forward
%     kinematics each frame) — not when it crosses an arbitrary plane.
%     Once caught, the ball rides along with the end-effector, as if
%     held, rather than freezing in empty space.
%   - If the arm misses, the ball keeps falling under gravity and stops
%     at the ground (z = 0) instead of passing through the floor.
%
% Coordinate convention:
%   x = horizontal distance from the robot base (ball flies toward -x)
%   y = lateral offset
%   z = vertical height (up)
% catchPlaneX is only used as a convenient target plane for the
% PREDICTION step (i.e. "aim for where it crosses roughly here") — the
% actual stop condition in the animation is real contact, per above.
%
% Pipeline:
%   1. Perception     — observe the first few points of the throw (noisy)
%   2. Prediction      — fit a projectile model, predict catch point/time
%   3. Motion planning — IK for the target pose, then a quintic
%                        (minimum-jerk) joint trajectory time-scaled so
%                        no joint exceeds the UR5e's velocity/
%                        acceleration limits.
%   4. Execution       — feedforward move while the ball is still in
%                        flight, with a mid-flight reactive correction,
%                        and a genuine contact check against the
%                        end-effector's real position every frame.
%
% Requires: Robotics System Toolbox (R2020b or later recommended)

clear; clc; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), 'src'));
rng(1); % reproducible noise

%% 1. Load UR5e robot model
try
    robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
catch
    warning('universalUR5e not found in this MATLAB version — falling back to universalUR5.');
    robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
end

eeBody = "tool0";
homeConfig = homeConfiguration(robot);

% The toolbox's raw zero configuration has the UR5e fully extended flat
% — not a pose any real catching robot would idle in. Start instead
% standing upright (shoulder lifts the upper arm vertical, elbow stays
% straight continuing that line) with the wrist bent 90 degrees so the
% tool points forward at a working height — an intermediate "ready"
% stance from which nearby catch points are reachable with modest joint
% travel in any direction, rather than an extreme/fully-stretched pose.
% PRE-POSITIONED READY POSE. The arm idles in a pose already aimed at the
% centre of the expected intercept region, which is what a real catching
% system would do. Measured effect: travelling from the old upright pose
% [0,-90,0,-90,0,0] to a typical catch pose needs 2.04 rad on the slowest
% joint = 1.216 s under the UR5e's limits, but the ball's entire flight is
% only ~1.0 s, so the arm could never arrive in time. From here the same
% move needs 0.40 rad = 0.323 s. See diagnose_feasibility.m.
readyVals = [0.0167, -1.5653, 2.2642, -2.2697, 1.5708, -1.5875];
for k = 1:numel(homeConfig)
    homeConfig(k).JointPosition = readyVals(k);
end

[vLim, aLim] = ur5e_joint_limits();

%% 1b. Forward kinematics via the Denavit-Hartenberg convention
% Per the course slides: assign link frames, build each link's DH
% transform A_i = Rot_z(theta_i)*Trans_z(d_i)*Trans_x(a_i)*Rot_x(alpha_i),
% and chain them: T = A_1 * A_2 * ... * A_6. This is independent of the
% Robotics System Toolbox's own kinematics — it's included to show the
% DH derivation explicitly, and as a sanity check against the toolbox
% model's forward kinematics at the same joint configuration.
dhTable = ur5e_dh_parameters();
fprintf('--- UR5e Denavit-Hartenberg parameters [a, alpha, d, theta0] ---\n');
disp(dhTable);

homeValsCheck = [homeConfig.JointPosition];

% The UR5e's own URDF documents a deliberate 180-degree rotation about z
% between the (REP-103, X-forward) base_link frame the toolbox reports
% positions in, and the raw DH frame {0} (X-backward) this chain uses —
% see the "base_link-base_link_inertia" fixed joint in ur_description.
% Apply that same rotation here so the two kinematics chains line up.
Tbase = [-1 0 0 0; 0 -1 0 0; 0 0 1 0; 0 0 0 1];

T_dh  = Tbase * forward_kinematics_dh(homeValsCheck, dhTable);
T_tbx = getTransform(robot, homeConfig, eeBody);

posErr_mm = 1000 * norm(T_dh(1:3,4) - T_tbx(1:3,4));
fprintf('DH-chain tool0 position at home:      [%.3f, %.3f, %.3f] m\n', T_dh(1:3,4));
fprintf('Toolbox  tool0 position at home:      [%.3f, %.3f, %.3f] m\n', T_tbx(1:3,4));
fprintf('Position difference:                  %.1f mm\n', posErr_mm);
if posErr_mm > 5
    fprintf(['(Nonzero difference is expected unless this URDF''s zero pose matches the ' ...
             'textbook DH theta offsets exactly — a known convention nuance, not an error ' ...
             'in the DH derivation itself. The rest of the pipeline uses the toolbox''s own ' ...
             'kinematics for IK, so this mismatch does not affect the catch.)\n']);
end
fprintf('\n');

%% 2. Define the throw and generate the true ball trajectory
g  = [0 0 -9.81];
p0 = [3.0, 0.4, 1.4];      % ball starting position (m) — far from the arm
v0 = [-2.5, -0.25, 4.3];   % initial velocity (m/s) — a proper arcing lob toward the arm

% Air drag on the BALL. The estimator in predict_intercept.m always
% assumes drag-free flight, so a non-zero value here deliberately makes
% the simulated physics differ from the physics the predictor believes —
% which is the realistic case. 0 = drag-free (the original behaviour);
% 0.0194 = a tennis-ball-sized sphere (see ball_dynamics.m).
dragK = 0.0;

tSpan = 0:0.02:1.8;
[tFull, posFull, ~] = generate_ball_trajectory(p0, v0, g, tSpan, dragK);

catchPlaneX = 0.4; % target plane used only for the PREDICTION step
catchRadius = 0.13; % m — how close counts as contact. Once within catchRadius the
                     % ball smoothly settles onto the end-effector over a few frames
                     % (see CATCH_SMOOTH_FRAMES below) rather than snapping instantly,
                     % so this can be moderate without looking jarring. Too small and
                     % genuine positioning error will register as MISS too often; too
                     % large and the settle motion becomes visually obvious.
groundZ     = 0.0;  % floor height — ball stops here if not caught

% Ground truth: where the ball ACTUALLY crosses the catch plane. Found
% from the simulated trajectory rather than from the closed-form
% ballistic formula, because with drag enabled there is no closed form —
% (catchPlaneX - x0)/vx would be the wrong answer and would silently
% score the predictor against the wrong target.
[trueCatchTime, trueCatchPos] = true_plane_crossing(tFull, posFull, catchPlaneX);
if isnan(trueCatchTime)
    error('Ball never reaches the catch plane — check p0, v0 and catchPlaneX.');
end

%% 3. PERCEPTION + PREDICTION — initial estimate from the first few points
nObs     = 5;
tObs     = tFull(1:nObs);
noiseStd = 0.006; % meters
posObs   = posFull(1:nObs, :) + noiseStd * randn(nObs, 3);

tReactionStart = tObs(end); % arm starts reacting right after sensing

[tCatch1, posCatch1] = predict_intercept(tObs, posObs, g, catchPlaneX);

if tCatch1 <= tReactionStart
    error(['Predicted catch time is before the arm finishes sensing the throw — ' ...
           'reduce nObs, move catchPlaneX further out, or slow the throw (v0).']);
end

%% 3b. Workspace check — is the predicted catch point even plausible?
% Per the slides' Reachable Workspace (RWS) definition: a point outside
% this sphere cannot be reached for ANY orientation, so there is no
% point even attempting IK.
ws = ur5e_workspace();
distFromShoulder1 = norm(posCatch1(:) - ws.shoulderOffset);
fprintf('Distance from shoulder to predicted catch point: %.3f m (reach limit: %.3f m)\n', ...
        distFromShoulder1, ws.maxReach);
if distFromShoulder1 > ws.maxReach
    warning('Predicted catch point is OUTSIDE the UR5e''s reachable workspace — IK will likely fail.');
end

%% 4. MOTION PLANNING — IK + limit-checked quintic trajectory (segment 1)
% This is the "general inverse kinematics problem" from the slides: given
% a desired 4x4 homogeneous transform H (here, the predicted catch
% position), solve for the joint variables q_1 ... q_6 such that the
% forward kinematics T(q) = H. Because the UR5e's wrist axes do not
% intersect at a single point (no spherical wrist), the classic
% position/orientation decoupling trick does not apply here, so — as the
% slides note for the general case — this is solved numerically rather
% than in closed form, via the toolbox's damped-least-squares IK solver.
ik = inverseKinematics('RigidBodyTree', robot);
weights = [0.1 0.1 0.1 1 1 1];

targetPose1 = trvec2tform(posCatch1);
[catchConfig1, solInfo1] = ik(eeBody, targetPose1, weights, homeConfig);
fprintf('--- Initial plan (from %d samples) ---\n', nObs);
fprintf('Predicted catch time/pos: %.3f s, [%.3f, %.3f, %.3f] m\n', tCatch1, posCatch1);
fprintf('IK exit flag: %d (%s)\n', solInfo1.ExitFlag, solInfo1.Status);

% Jacobian check at the catch pose: per the slides, the manipulator
% Jacobian maps joint velocities to end-effector velocity, and a poorly
% conditioned (near-singular) Jacobian means the arm would need very
% large joint velocities to track the ball smoothly right at the catch
% point, even though the pose itself is reachable.
J1 = geometricJacobian(robot, catchConfig1, eeBody);
manipulability1 = sqrt(det(J1 * J1'));
condNum1 = cond(J1);
fprintf('Jacobian at catch pose: manipulability %.4f, condition number %.1f\n', manipulability1, condNum1);
if condNum1 > 50
    fprintf('WARNING: catch pose is near a kinematic singularity (poorly conditioned Jacobian).\n');
end

homeVals = [homeConfig.JointPosition];
q1Vals   = [catchConfig1.JointPosition];

Tavail1 = tCatch1 - tReactionStart;
[Tused1, feasible1, Treq1] = plan_joint_motion(homeVals, q1Vals, vLim, aLim, Tavail1);

fprintf('Window available: %.3f s | min time needed under joint limits: %.3f s\n', Tavail1, Treq1);
if feasible1
    fprintf('Segment 1 feasible within joint limits.\n');
else
    fprintf(['Segment 1 NOT feasible in time — the arm needs %.3f s but only has %.3f s. ' ...
             'It will move as fast as its limits allow and arrive %.3f s late.\n'], ...
             Treq1, Tavail1, Treq1 - Tavail1);
end

%% 5. EXECUTION setup — reactive correction partway through flight
% WHEN THE CORRECTION FIRES — the single most important parameter here.
% Correcting later gives a better estimate (more samples, less remaining
% extrapolation) but leaves less flight time to actually execute the move.
% Optimising aim error alone picks "as late as possible"; optimising the
% thing that matters — catch rate — does not. Measured over 60 randomised
% throws (run_sweep.m):
%     fire at 0.10 -> 51.7% caught (estimate still too rough)
%     fire at 0.15 -> 61.7% caught  <-- optimum
%     fire at 0.30 -> 45.0% caught
%     fire at 0.80 -> 2.0% caught  (vs 11.7% for never moving at all)
% 0.15 is where the estimate first becomes good enough; past that, every
% extra millimetre of accuracy costs more execution time than it is worth.
CORRECTION_FRACTION = 0.15;
tCorrect  = tReactionStart + CORRECTION_FRACTION * (tCatch1 - tReactionStart);
idxCorrect = find(tFull >= tCorrect, 1, 'first');
tCorrect  = tFull(idxCorrect); % snap to an actual sample time

tObs2   = tFull(1:idxCorrect);
posObs2 = posFull(1:idxCorrect, :) + noiseStd * randn(idxCorrect, 3);

[tCatch2, posCatch2] = predict_intercept(tObs2, posObs2, g, catchPlaneX);

correctionDistance = norm(posCatch2 - posCatch1);
correctionThreshold = 0.01; % meters
applyCorrection = correctionDistance > correctionThreshold && tCatch2 > tCorrect;

fprintf('\n--- Reactive correction check at t = %.3f s (using %d samples) ---\n', tCorrect, idxCorrect);
fprintf('Updated catch time/pos:   %.3f s, [%.3f, %.3f, %.3f] m\n', tCatch2, posCatch2);
fprintf('Shift from initial estimate: %.1f mm\n', 1000 * correctionDistance);

q2Vals = []; Tused2 = []; %#ok<NASGU>
if applyCorrection
    fprintf('Correction APPLIED — re-planning segment 2.\n');

    distFromShoulder2 = norm(posCatch2(:) - ws.shoulderOffset);
    fprintf('Distance from shoulder to corrected catch point: %.3f m (reach limit: %.3f m)\n', ...
            distFromShoulder2, ws.maxReach);
    if distFromShoulder2 > ws.maxReach
        warning('Corrected catch point is OUTSIDE the UR5e''s reachable workspace — IK will likely fail.');
    end

    qAtCorrect = quintic_eval(homeVals, q1Vals, Tused1, tCorrect - tReactionStart);

    targetPose2 = trvec2tform(posCatch2);
    cfgSeed = homeConfig;
    for j = 1:numel(cfgSeed)
        cfgSeed(j).JointPosition = qAtCorrect(j);
    end
    [catchConfig2, solInfo2] = ik(eeBody, targetPose2, weights, cfgSeed);
    fprintf('IK exit flag (segment 2): %d (%s)\n', solInfo2.ExitFlag, solInfo2.Status);

    q2Vals = [catchConfig2.JointPosition];
    Tavail2 = tCatch2 - tCorrect;
    [Tused2, feasible2, Treq2] = plan_joint_motion(qAtCorrect, q2Vals, vLim, aLim, Tavail2);

    fprintf('Window available: %.3f s | min time needed under joint limits: %.3f s\n', Tavail2, Treq2);
    if feasible2
        fprintf('Segment 2 feasible within joint limits.\n');
    else
        fprintf(['Segment 2 NOT feasible in time — needs %.3f s but only has %.3f s. ' ...
                 'Arrives %.3f s late.\n'], Treq2, Tavail2, Treq2 - Tavail2);
    end
else
    fprintf('Correction skipped (estimate did not move enough to justify re-planning).\n');
end

fprintf('\nTrue catch-plane crossing: %.3f s, [%.3f, %.3f, %.3f] m\n', trueCatchTime, trueCatchPos);
finalTargetPos = posCatch1;
if applyCorrection
    finalTargetPos = posCatch2;
end
fprintf('Final prediction error:    %.1f mm\n', 1000 * norm(finalTargetPos - trueCatchPos));

%% 6. Set up the figure
% Axis labels/title/limits/view are set once here and survive each
% frame's redraw (they're axes properties, not plotted data). Everything
% actually PLOTTED (robot, ball, trajectory, workspace sphere, catch
% plane) must be redrawn every frame inside the loop below: 'FastUpdate'
% requires 'PreservePlot' false, which clears the axes' plotted content
% on every show() call, so nothing plotted before the loop would survive
% past its first iteration.
figure('Name', 'Robotic Catching Arm Simulation', 'Color', 'w');
show(robot, homeConfig, 'PreservePlot', false, 'Frames', 'off');
hold on; grid on; axis equal;
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
view(135, 20);
xlim([-0.3 3.2]); ylim([-1.2 1.2]); zlim([0 2.6]);
title('UR5e Catching Arm — Contact-Based Catch Detection');

[pY, pZ] = meshgrid([-1.2 1.2], [0 2.0]);
pX = catchPlaneX * ones(size(pY));

[sx, sy, sz] = sphere(24); % reachable-workspace sphere geometry, reused each frame

%% 7. Animate — perception, planning, correction, and real contact detection
caught = false;
catchActualPos = [];
catchActualTime = NaN;
minDist = Inf;
CATCH_SMOOTH_FRAMES = 5; % settle onto the end-effector over this many frames, not instantly
catchStartPos = [];
framesSinceCatch = 0;

animTimer = tic; % measure actual wall-clock playback time, for comparison below
for i = 1:numel(tFull)
    t = tFull(i);

    % --- Arm joint config for this instant ---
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

    % --- Actual end-effector position (forward kinematics) ---
    eeTform = getTransform(robot, cfg, eeBody);
    eePos = tform2trvec(eeTform);
    % Point the ball should visually rest at: offset outward along the
    % tool's approach axis (local Z), so it doesn't sit exactly at tool0's
    % frame origin, which can be inside/at the surface of the robot's own
    % opaque mesh and hide the marker. Contact detection still uses eePos.
    eeRestPos = eePos + 0.05 * eeTform(1:3, 3)';

    % --- Ball: free flight until real contact with the end-effector ---
    freeBallPos = posFull(i, :);

    if ~caught
        d = norm(freeBallPos - eePos);
        minDist = min(minDist, d);
        if d <= catchRadius
            caught = true;
            catchStartPos = freeBallPos; % where it was at the instant of contact
            catchActualPos = freeBallPos;
            catchActualTime = t;
            fprintf('\n*** CAUGHT at t = %.3f s — distance to end-effector was %.1f mm ***\n', t, 1000 * d);
        end
    end

    if caught
        framesSinceCatch = framesSinceCatch + 1;
        alpha = min(framesSinceCatch / CATCH_SMOOTH_FRAMES, 1);
        alpha = 3 * alpha^2 - 2 * alpha^3; % smoothstep — eases in, no jarring jump
        ballPos = (1 - alpha) * catchStartPos + alpha * eeRestPos; % settles just outside the mesh
    elseif freeBallPos(3) <= groundZ
        ballPos = [freeBallPos(1), freeBallPos(2), groundZ]; % hit the floor
    else
        ballPos = freeBallPos; % still falling
    end

    % --- Robot: FastUpdate clears the axes, so draw it first each frame ---
    show(robot, cfg, 'PreservePlot', false, 'Frames', 'off', 'FastUpdate', true);

    % --- Redraw everything else fresh, since the clear above wiped it ---
    % Wireframe, not filled/translucent: a filled alpha-blended surf()
    % caused the opaque ball marker to depth-sort incorrectly and
    % flicker invisible whenever it passed through or behind it.
    mesh(pX, pY, pZ, 'FaceColor', 'none', 'EdgeColor', 'c', 'EdgeAlpha', 0.35);
    mesh(ws.maxReach * sx + ws.shoulderOffset(1), ...
         ws.maxReach * sy + ws.shoulderOffset(2), ...
         ws.maxReach * sz + ws.shoulderOffset(3), ...
         'FaceColor', 'none', 'EdgeColor', [0.4 0.4 0.9], 'EdgeAlpha', 0.25);
    % "Ghost" path: where the ball would go if never intercepted (always the
    % full true physics trajectory) — distinct dashed gray, vs. the solid
    % red ball marker below, which diverges from this line once caught.
    plot3(posFull(:,1), posFull(:,2), posFull(:,3), '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);
    plot3(posObs(:,1), posObs(:,2), posObs(:,3), 'bo', 'MarkerFaceColor', 'b');
    plot3(ballPos(1), ballPos(2), ballPos(3), 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r');

    legend({'Prediction plane (reference only)', 'Reachable workspace (approx.)', ...
            'Uncaught path (if not intercepted)', 'Initial observations', 'Ball'}, 'Location', 'best');

    drawnow;
    pause(0.02);
end

if caught
    fprintf('Result: SUCCESSFUL CATCH at t = %.3f s, position [%.3f, %.3f, %.3f] m\n', ...
            catchActualTime, catchActualPos);
else
    fprintf('Result: MISS — closest approach to the end-effector was %.1f mm\n', 1000 * minDist);
end

wallSeconds = toc(animTimer);
simSeconds  = tFull(end);
fprintf('\n--- Timing ---\n');
fprintf('Simulated flight duration: %.2f s\n', simSeconds);
fprintf('Actual wall-clock playback: %.2f s\n', wallSeconds);
fprintf('Slowdown factor: %.1fx real time\n', wallSeconds / simSeconds);
fprintf(['(Each frame redraws the robot mesh plus two surfaces, the trajectory line, ' ...
         'observed points, and the legend — required because FastUpdate clears the axes ' ...
         'every call — on top of a fixed 0.02 s pause per frame. That per-frame rendering ' ...
         'cost is what makes this run slower than real time, not the underlying physics.)\n']);

fprintf('\nSimulation complete.\n');
