%% DIAGNOSE_FEASIBILITY — why the arm misses, and what actually fixes it
% The catch-rate study showed that aim is excellent (~5 mm after the
% correction) while the catch rate is near zero, with most misses
% recorded as "too slow". That points at motion feasibility, not
% prediction. This script tests that directly and measures three
% candidate fixes against the current baseline.
%
% THE TWO CANDIDATE FIXES
%
%  1. PRE-POSITIONED READY POSE
%     The arm currently idles at [0, -90, 0, -90, 0, 0] deg, which is far
%     from where the ball will be. A real catching system would wait in a
%     pose already aimed at the middle of the expected intercept region,
%     so that only a small correction is needed once the ball is seen.
%     This computes that pose by solving IK at the nominal catch point.
%
%  2. WORKSPACE FALLBACK
%     The first estimate, built from 5 samples over 80 ms, is wild
%     (p90 ~ 420 mm). When it lands outside the reachable workspace the
%     current code gives up on the trial. Instead: if the first estimate
%     is implausible, start moving toward the NOMINAL catch point and let
%     the mid-flight correction refine it. Throwing away a trial because
%     the first noisy guess was bad is a self-inflicted failure.
%
% Prints a comparison table. Run time is roughly 2-4 minutes.

clear; clc; close all;

rng(3);

%% Scenario
g           = [0 0 -9.81];
dt          = 0.02;
tSpan       = 0:dt:2.0;
catchPlaneX = 0.4;
catchRadius = 0.13;
nObs        = 5;
corrFrac    = 0.8;
corrThresh  = 0.01;
noiseStd    = 0.006;
dragTennis  = 0.0194;
nTrials     = 60;

p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];

%% Robot
fprintf('Loading UR5e...\n');
try
    robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
catch
    robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
end
eeBody = "tool0";
cfg0   = homeConfiguration(robot);
[vLim, aLim] = ur5e_joint_limits();
ws = ur5e_workspace();
ik = inverseKinematics('RigidBodyTree', robot);
ikW = [0.1 0.1 0.1 1 1 1];

oldReady = [0, -pi/2, 0, -pi/2, 0, 0];

%% Where does the ball nominally cross?
[tN, pN] = ball_dynamics(p0Nom, v0Nom, g, tSpan, 0);
[~, nominalCatch] = true_plane_crossing(tN, pN, catchPlaneX);
fprintf('Nominal catch point (no drag): [%.3f %.3f %.3f] m\n', nominalCatch);

[tD, pD] = ball_dynamics(p0Nom, v0Nom, g, tSpan, dragTennis);
[~, nominalCatchDrag] = true_plane_crossing(tD, pD, catchPlaneX);
fprintf('Nominal catch point (drag)   : [%.3f %.3f %.3f] m\n\n', nominalCatchDrag);

% Pre-position between the two so one pose serves both cases.
prePoint = 0.5 * (nominalCatch + nominalCatchDrag);
fprintf('Pre-positioning the ready pose at [%.3f %.3f %.3f] m\n', prePoint);

seed = cfg0;
for j = 1:numel(seed), seed(j).JointPosition = oldReady(j); end
[preCfg, preInfo] = ik(eeBody, trvec2tform(prePoint), ikW, seed);
newReady = [preCfg.JointPosition];
fprintf('IK for ready pose: %s\n', preInfo.Status);
fprintf('NEW READY POSE (rad): [%.4f %.4f %.4f %.4f %.4f %.4f]\n', newReady);
fprintf('NEW READY POSE (deg): [%.1f %.1f %.1f %.1f %.1f %.1f]\n\n', rad2deg(newReady));

%% How much travel does each ready pose require?
fprintf('--- Travel required from each ready pose to the nominal catch ---\n');
[catchCfg, ~] = ik(eeBody, trvec2tform(nominalCatch), ikW, seed);
qCatch = [catchCfg.JointPosition];
for variant = 1:2
    if variant == 1
        qStart = oldReady;  nm = 'current  ';
    else
        qStart = newReady;  nm = 'prepos.  ';
    end
    [~, feas, Treq] = plan_joint_motion(qStart, qCatch, vLim, aLim, 0.995);
    fprintf('  %s max joint travel %.2f rad | min time %.3f s | feasible in 0.995 s: %d\n', ...
            nm, max(abs(qCatch - qStart)), Treq, feas);
end
fprintf('\n');

%% Four variants, drag off and on
variants = struct( ...
    'name',     {'baseline', 'prepositioned', 'fallback', 'both'}, ...
    'prepos',   {false, true, false, true}, ...
    'fallback', {false, false, true, true});

fprintf('--- Catch rate by variant (%d throws each) ---\n', nTrials);
fprintf('%-16s %-8s %9s %10s %8s %8s %8s %8s\n', ...
        'variant', 'drag', 'catch', 'medAim', 'unreach', 'IK', 'slow', 'aim');

for dragOn = [false true]
    if dragOn, dragK = dragTennis; dl = 'on'; else, dragK = 0; dl = 'off'; end

    for vi = 1:numel(variants)
        usePre = variants(vi).prepos;
        useFb  = variants(vi).fallback;
        if usePre, readyVals = newReady; else, readyVals = oldReady; end

        nomTarget = prePoint;

        caught = false(nTrials,1); aimE = nan(nTrials,1); fr = zeros(nTrials,1);

        for k = 1:nTrials
            pp = p0Nom + p0Spread .* (2*rand(1,3)-1);
            vv = v0Nom + v0Spread .* (2*rand(1,3)-1);

            [tF, pF] = ball_dynamics(pp, vv, g, tSpan, dragK);
            [tT, pT] = true_plane_crossing(tF, pF, catchPlaneX);
            if isnan(tT), fr(k) = 1; continue; end

            tObs = tF(1:nObs);
            obs  = pF(1:nObs,:) + noiseStd*randn(nObs,3);
            [tC1, pC1] = predict_intercept(tObs, obs, g, catchPlaneX);
            tReact = tF(nObs);
            if tC1 <= tReact, fr(k) = 3; continue; end

            % Workspace check, with optional fallback to the nominal point
            if norm(pC1(:) - ws.shoulderOffset) > ws.maxReach
                if useFb
                    pC1 = nomTarget;
                    tC1 = tT;          % aim for the expected arrival time
                else
                    fr(k) = 1; continue;
                end
            end

            sd = cfg0;
            for j = 1:numel(sd), sd(j).JointPosition = readyVals(j); end
            [c1, i1] = ik(eeBody, trvec2tform(pC1), ikW, sd);
            if i1.ExitFlag <= 0, fr(k) = 2; continue; end
            q1 = [c1.JointPosition];
            [Tu1, f1] = plan_joint_motion(readyVals, q1, vLim, aLim, tC1 - tReact);

            tgt = pC1; feasAll = f1;

            tCo = tReact + corrFrac*(tC1 - tReact);
            ic  = find(tF >= tCo, 1, 'first');
            if ~isempty(ic) && ic > nObs
                tCo = tF(ic);
                obs2 = pF(1:ic,:) + noiseStd*randn(ic,3);
                [tC2, pC2] = predict_intercept(tF(1:ic), obs2, g, catchPlaneX);
                if norm(pC2 - pC1) > corrThresh && tC2 > tCo
                    if norm(pC2(:) - ws.shoulderOffset) > ws.maxReach
                        if ~useFb, fr(k) = 1; continue; end
                    else
                        qAt = quintic_eval(readyVals, q1, Tu1, tCo - tReact);
                        sd2 = cfg0;
                        for j = 1:numel(sd2), sd2(j).JointPosition = qAt(j); end
                        [c2, i2] = ik(eeBody, trvec2tform(pC2), ikW, sd2);
                        if i2.ExitFlag <= 0, fr(k) = 2; continue; end
                        q2 = [c2.JointPosition];
                        [~, f2] = plan_joint_motion(qAt, q2, vLim, aLim, tC2 - tCo);
                        tgt = pC2; feasAll = f1 && f2;
                    end
                end
            end

            aimE(k) = norm(tgt - pT);
            if ~feasAll
                fr(k) = 3;
            elseif aimE(k) > catchRadius
                fr(k) = 4;
            else
                caught(k) = true;
            end
        end

        fprintf('%-16s %-8s %8.1f%% %9.1fmm %8d %8d %8d %8d\n', ...
                variants(vi).name, dl, 100*mean(caught), ...
                1000*median(aimE(~isnan(aimE))), ...
                sum(fr==1), sum(fr==2), sum(fr==3), sum(fr==4));
    end
end

fprintf('\nIf "prepositioned" and "both" are far better, the project''s bottleneck is\n');
fprintf('the IDLE POSE, not the predictor — the arm was simply starting too far away\n');
fprintf('to reach the ball inside one second of flight.\n');
