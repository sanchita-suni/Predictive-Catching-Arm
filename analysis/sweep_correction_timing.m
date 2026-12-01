%% SWEEP_CORRECTION_TIMING — find when the correction should actually fire
% The accuracy study and the catch-rate study disagree, and the reason is
% a trade-off neither of them measures on its own:
%
%   correct LATE  -> more samples, less extrapolation -> better estimate
%                    ...but almost no flight time left to move the arm
%   correct EARLY -> worse estimate
%                    ...but enough time to actually execute the move
%
% Aim quality alone picks "as late as possible" (which is how the project
% arrived at 0.8). End-to-end success does not, because an estimate the
% arm cannot act on is worth nothing. This sweeps the correction time and
% measures the catch rate, which is the quantity that actually matters.
%
% It also compares two strategies for the FIRST move:
%   chase    - aim segment 1 at the raw 5-sample estimate (current code)
%   hold     - keep segment 1 aimed at the nominal intercept point, and
%              let the correction do the real aiming. Rationale: the first
%              estimate has a median error of ~200 mm and p90 ~420 mm, so
%              moving precisely toward it is mostly wasted travel.
%
% And a control:
%   static   - pre-position and never move at all. If this is competitive,
%              the pipeline is not earning its keep, which would be worth
%              knowing before claiming it works.
%
% Run time roughly 4-6 minutes.

clear; clc; close all;
rng(5);

%% Scenario
g           = [0 0 -9.81];
dt          = 0.02;
tSpan       = 0:dt:2.0;
catchPlaneX = 0.4;
catchRadius = 0.13;
nObs        = 5;
corrThresh  = 0.01;
noiseStd    = 0.006;
nTrials     = 50;

p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];

corrFracs = [0.30 0.40 0.50 0.60 0.70 0.80];

%% Robot
fprintf('Loading UR5e...\n');
try
    robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
catch
    robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
end
eeBody = "tool0";
cfg0 = homeConfiguration(robot);
[vLim, aLim] = ur5e_joint_limits();
ws = ur5e_workspace();
ik = inverseKinematics('RigidBodyTree', robot);
ikW = [0.1 0.1 0.1 1 1 1];

% Pre-positioned ready pose, from diagnose_feasibility
readyVals = [0.0167 -1.5653 2.2642 -2.2697 1.5708 -1.5875];

[tN, pN] = ball_dynamics(p0Nom, v0Nom, g, tSpan, 0);
[~, nominalCatch] = true_plane_crossing(tN, pN, catchPlaneX);
fprintf('Nominal intercept: [%.3f %.3f %.3f] m\n', nominalCatch);

sdNom = cfg0;
for j = 1:numel(sdNom), sdNom(j).JointPosition = readyVals(j); end
[cNom, ~] = ik(eeBody, trvec2tform(nominalCatch), ikW, sdNom);
qNom = [cNom.JointPosition];

%% Control: never move
cs = 0;
spreadRec = nan(nTrials,1);
for k = 1:nTrials
    pp = p0Nom + p0Spread .* (2*rand(1,3)-1);
    vv = v0Nom + v0Spread .* (2*rand(1,3)-1);
    [tF, pF] = ball_dynamics(pp, vv, g, tSpan, 0);
    [tT, pT] = true_plane_crossing(tF, pF, catchPlaneX);
    if isnan(tT), continue; end
    spreadRec(k) = norm(pT - nominalCatch);
    if spreadRec(k) <= catchRadius, cs = cs + 1; end
end
fprintf('\nCONTROL (pre-position, never move): %.1f%% caught\n', 100*cs/nTrials);
fprintf('  spread of true intercepts about nominal: median %.0f mm, p90 %.0f mm\n\n', ...
        1000*median(spreadRec,'omitnan'), 1000*prctile90(spreadRec));

%% Sweep
fprintf('%-8s %-10s %8s %10s %8s %8s %8s\n', 'strategy', 'corrFrac', 'catch', 'medAim', 'unreach', 'slow', 'aim');
rateChase = zeros(size(corrFracs));
rateHold  = zeros(size(corrFracs));

for si = 1:2
    if si == 1, strat = 'chase'; else, strat = 'hold'; end

    for ci = 1:numel(corrFracs)
        cf = corrFracs(ci);
        caught = false(nTrials,1); aimE = nan(nTrials,1); fr = zeros(nTrials,1);

        for k = 1:nTrials
            pp = p0Nom + p0Spread .* (2*rand(1,3)-1);
            vv = v0Nom + v0Spread .* (2*rand(1,3)-1);
            [tF, pF] = ball_dynamics(pp, vv, g, tSpan, 0);
            [tT, pT] = true_plane_crossing(tF, pF, catchPlaneX);
            if isnan(tT), fr(k) = 1; continue; end

            obs = pF(1:nObs,:) + noiseStd*randn(nObs,3);
            [tC1, pC1] = predict_intercept(tF(1:nObs), obs, g, catchPlaneX);
            tReact = tF(nObs);
            if tC1 <= tReact, fr(k) = 3; continue; end

            % --- segment 1 target ---
            if strcmp(strat, 'chase')
                if norm(pC1(:) - ws.shoulderOffset) > ws.maxReach
                    fr(k) = 1; continue;
                end
                sd = cfg0;
                for j = 1:numel(sd), sd(j).JointPosition = readyVals(j); end
                [c1, i1] = ik(eeBody, trvec2tform(pC1), ikW, sd);
                if i1.ExitFlag <= 0, fr(k) = 2; continue; end
                q1 = [c1.JointPosition];
            else
                q1 = qNom;   % hold the nominal aim, ignore the noisy first guess
            end
            [Tu1, f1] = plan_joint_motion(readyVals, q1, vLim, aLim, tC1 - tReact);

            tgt = pC1; if strcmp(strat,'hold'), tgt = nominalCatch; end
            feasAll = f1;

            % --- correction ---
            tCo = tReact + cf*(tC1 - tReact);
            ic = find(tF >= tCo, 1, 'first');
            if ~isempty(ic) && ic > nObs
                tCo = tF(ic);
                obs2 = pF(1:ic,:) + noiseStd*randn(ic,3);
                [tC2, pC2] = predict_intercept(tF(1:ic), obs2, g, catchPlaneX);
                if norm(pC2 - tgt) > corrThresh && tC2 > tCo
                    if norm(pC2(:) - ws.shoulderOffset) > ws.maxReach
                        fr(k) = 1; continue;
                    end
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

            aimE(k) = norm(tgt - pT);
            if ~feasAll
                fr(k) = 3;
            elseif aimE(k) > catchRadius
                fr(k) = 4;
            else
                caught(k) = true;
            end
        end

        r = mean(caught);
        if si == 1, rateChase(ci) = 100*r; else, rateHold(ci) = 100*r; end
        fprintf('%-8s %-10.2f %7.1f%% %9.1fmm %8d %8d %8d\n', strat, cf, 100*r, ...
                1000*median(aimE(~isnan(aimE))), sum(fr==1), sum(fr==3), sum(fr==4));
    end
end

%% Plot
figure('Name','Catch rate vs correction timing','Color','w','Position',[100 100 760 420]);
plot(corrFracs, rateChase, '-o', 'LineWidth', 2, 'MarkerFaceColor', 'w'); hold on;
plot(corrFracs, rateHold,  '-s', 'LineWidth', 2, 'MarkerFaceColor', 'w');
yline(100*cs/nTrials, '--', 'never move (control)', 'LineWidth', 1.2);
xlabel('Correction fired at this fraction of the available flight time');
ylabel('Catch rate (%)');
title('When should the correction fire?');
legend({'chase first estimate','hold nominal aim','control'}, 'Location','best');
grid on; ylim([0 100]);
saveas(gcf, fullfile(project_root('figures'), 'fig_correction_timing.png'));
fprintf('\nFigure saved: fig_correction_timing.png\n');

function p = prctile90(x)
    x = sort(x(~isnan(x)));
    if isempty(x), p = NaN; return; end
    p = x(max(1,min(numel(x),ceil(0.90*numel(x)))));
end
