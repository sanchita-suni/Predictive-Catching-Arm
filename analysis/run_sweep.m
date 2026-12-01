function run_sweep()
%RUN_SWEEP Locate the peak, and test multi-stage correction.
%
% The first sweep showed catch rate rising monotonically as the
% correction moves earlier (62% at 0.30, 2% at 0.80) while aim error
% moves the opposite way. The peak was therefore at or below the edge of
% what was tested, so this sweeps lower.
%
% It also tests the obvious engineering answer to that trade-off: instead
% of ONE correction that must be either timely or accurate, use TWO — a
% large early move while there is still time to execute it, then a small
% late refinement, which needs little time precisely because it is small.
%
% Strategy throughout is "hold": segment 1 aims at the nominal intercept
% rather than chasing the noisy 5-sample estimate, which the previous
% sweep showed is worth about 14 points of catch rate.
%
% NOTE ON FILE STRUCTURE: this is a FUNCTION file, not a script, because
% runVariant needs to see the scenario variables. Local functions in a
% script get their own workspace and cannot see the script's variables;
% nested functions inside a parent function can. That distinction is why
% the first version of this file failed with "Unrecognized variable".
%
% Run time roughly 5-7 minutes.

    close all;

    %% Scenario
    g           = [0 0 -9.81];
    dt          = 0.02;
    tSpan       = 0:dt:2.0;
    catchPlaneX = 0.4;
    catchRadius = 0.13;
    nObs        = 5;
    corrThresh  = 0.01;
    noiseStd    = 0.006;
    nTrials     = 60;

    p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
    v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];

    singleFracs = [0.10 0.15 0.20 0.25 0.30 0.35 0.45];
    doublePairs = [0.20 0.50; 0.25 0.55; 0.30 0.60; 0.20 0.60; 0.15 0.45; 0.30 0.70];
    triples     = [0.20 0.45 0.70; 0.15 0.40 0.65; 0.25 0.50 0.75];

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

    readyVals = [0.0167 -1.5653 2.2642 -2.2697 1.5708 -1.5875];

    [tN, pN] = ball_dynamics(p0Nom, v0Nom, g, tSpan, 0);
    [~, nominalCatch] = true_plane_crossing(tN, pN, catchPlaneX);
    sdNom = cfg0;
    for j = 1:numel(sdNom), sdNom(j).JointPosition = readyVals(j); end
    [cNom, ~] = ik(eeBody, trvec2tform(nominalCatch), ikW, sdNom);
    qNom = [cNom.JointPosition];

    % Fixed set of throws so every variant is scored on identical data.
    rng(99);
    throws = cell(nTrials, 1);
    for k = 1:nTrials
        throws{k}.p0 = p0Nom + p0Spread .* (2*rand(1,3)-1);
        throws{k}.v0 = v0Nom + v0Spread .* (2*rand(1,3)-1);
    end

    %% Control: pre-position and never move
    rng(7);
    cs = 0; spreadRec = nan(nTrials,1);
    for k = 1:nTrials
        [tF, pF] = ball_dynamics(throws{k}.p0, throws{k}.v0, g, tSpan, 0);
        [tT, pT] = true_plane_crossing(tF, pF, catchPlaneX);
        if isnan(tT), continue; end
        spreadRec(k) = norm(pT - nominalCatch);
        if spreadRec(k) <= catchRadius, cs = cs + 1; end
    end
    fprintf('\nCONTROL (never move): %.1f%% | intercept spread about nominal: median %.0f mm\n', ...
            100*cs/nTrials, 1000*median(spreadRec,'omitnan'));

    %% One correction
    fprintf('\n--- ONE correction ---\n');
    fprintf('%-18s %8s %10s %8s %8s %8s\n','fire at','catch','medAim','unreach','slow','aim');
    rS = zeros(size(singleFracs));
    for i = 1:numel(singleFracs)
        [r, ma, nu, ns, na] = runVariant(singleFracs(i));
        rS(i) = r;
        fprintf('%-18.2f %7.1f%% %9.1fmm %8d %8d %8d\n', singleFracs(i), r, ma, nu, ns, na);
    end

    %% Two corrections
    fprintf('\n--- TWO corrections ---\n');
    fprintf('%-18s %8s %10s %8s %8s %8s\n','fire at','catch','medAim','unreach','slow','aim');
    rD = zeros(size(doublePairs,1),1);
    for i = 1:size(doublePairs,1)
        [r, ma, nu, ns, na] = runVariant(doublePairs(i,:));
        rD(i) = r;
        fprintf('%-18s %7.1f%% %9.1fmm %8d %8d %8d\n', ...
                sprintf('%.2f + %.2f', doublePairs(i,1), doublePairs(i,2)), r, ma, nu, ns, na);
    end

    %% Three corrections
    fprintf('\n--- THREE corrections ---\n');
    fprintf('%-18s %8s %10s %8s %8s %8s\n','fire at','catch','medAim','unreach','slow','aim');
    for i = 1:size(triples,1)
        [r, ma, nu, ns, na] = runVariant(triples(i,:));
        fprintf('%-18s %7.1f%% %9.1fmm %8d %8d %8d\n', ...
                sprintf('%.2f+%.2f+%.2f', triples(i,1), triples(i,2), triples(i,3)), r, ma, nu, ns, na);
    end

    %% Plot
    figure('Name','Correction schedule','Color','w','Position',[100 100 820 430]);
    plot(singleFracs, rS, '-o', 'LineWidth', 2, 'MarkerFaceColor','w'); hold on;
    for i = 1:size(doublePairs,1)
        plot(mean(doublePairs(i,:)), rD(i), 'd', 'MarkerSize', 10, ...
             'MarkerFaceColor', [0.85 0.4 0.2], 'MarkerEdgeColor','k');
    end
    yline(100*cs/nTrials, '--', 'never move (control)', 'LineWidth', 1.2);
    xlabel('Correction time (fraction of available flight)');
    ylabel('Catch rate (%)'); grid on; ylim([0 100]);
    title('One correction (line) vs two corrections (markers)');
    legend({'single correction','two corrections'},'Location','best');
    saveas(gcf, fullfile(project_root('figures'), 'fig_correction_schedule.png'));
    fprintf('\nFigure saved: fig_correction_schedule.png\n');

    %% ------------------------------------------------------------------
    % Nested: shares the scenario variables above.
    function [rate, medAim, nUn, nSlow, nAim] = runVariant(fracs)
        rng(42); % same noise draws for every variant
        caught = false(nTrials,1); aimE = nan(nTrials,1); fr = zeros(nTrials,1);

        for kk = 1:nTrials
            [tF, pF] = ball_dynamics(throws{kk}.p0, throws{kk}.v0, g, tSpan, 0);
            [tT, pT] = true_plane_crossing(tF, pF, catchPlaneX);
            if isnan(tT), fr(kk) = 1; continue; end

            obs = pF(1:nObs,:) + noiseStd*randn(nObs,3);
            [tC1, ~] = predict_intercept(tF(1:nObs), obs, g, catchPlaneX);
            tReact = tF(nObs);
            if tC1 <= tReact, fr(kk) = 3; continue; end

            % Segment 1: hold the nominal aim
            qCur = readyVals;
            qSeg = qNom;
            [Tseg, feasAll] = plan_joint_motion(qCur, qSeg, vLim, aLim, tC1 - tReact);
            tSegStart = tReact;
            tgt = nominalCatch;
            bad = false;

            for ff = 1:numel(fracs)
                tCo = tReact + fracs(ff)*(tC1 - tReact);
                ic = find(tF >= tCo, 1, 'first');
                if isempty(ic) || ic <= nObs, continue; end
                tCo = tF(ic);

                obs2 = pF(1:ic,:) + noiseStd*randn(ic,3);
                [tC2, pC2] = predict_intercept(tF(1:ic), obs2, g, catchPlaneX);
                if ~(norm(pC2 - tgt) > corrThresh && tC2 > tCo), continue; end
                if norm(pC2(:) - ws.shoulderOffset) > ws.maxReach
                    fr(kk) = 1; bad = true; break;
                end

                qAt = quintic_eval(qCur, qSeg, Tseg, tCo - tSegStart);
                sd2 = cfg0;
                for j2 = 1:numel(sd2), sd2(j2).JointPosition = qAt(j2); end
                [c2, i2] = ik(eeBody, trvec2tform(pC2), ikW, sd2);
                if i2.ExitFlag <= 0, fr(kk) = 2; bad = true; break; end

                qCur = qAt; qSeg = [c2.JointPosition]; tSegStart = tCo;
                [Tseg, fOK] = plan_joint_motion(qCur, qSeg, vLim, aLim, tC2 - tCo);
                feasAll = feasAll && fOK;
                tgt = pC2;
            end
            if bad, continue; end

            aimE(kk) = norm(tgt - pT);
            if ~feasAll
                fr(kk) = 3;
            elseif aimE(kk) > catchRadius
                fr(kk) = 4;
            else
                caught(kk) = true;
            end
        end

        rate   = 100*mean(caught);
        medAim = 1000*median(aimE(~isnan(aimE)));
        nUn = sum(fr==1); nSlow = sum(fr==3); nAim = sum(fr==4);
    end
end
