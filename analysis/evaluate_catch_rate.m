function results = evaluate_catch_rate(nTrials, makePlot)
%EVALUATE_CATCH_RATE End-to-end catch success rate over randomised throws.
%   results = evaluate_catch_rate()
%   results = evaluate_catch_rate(nTrials)
%   results = evaluate_catch_rate(nTrials, makePlot)
%
%   nTrials  - throws per condition (default 60). IK dominates the
%              runtime; 60 takes roughly a minute on a typical laptop.
%   makePlot - true/false, draw the summary figure (default true)
%
%   Where monte_carlo_accuracy.m measures only how good the AIM is, this
%   runs the whole decision chain for each throw and asks the question
%   the project actually cares about: did it catch the ball?
%
%   A trial counts as a CATCH only if all four of these hold:
%     1. the predicted catch point lies inside the reachable workspace
%     2. inverse kinematics converges on that point
%     3. the required joint move fits inside the available time, under
%        the UR5e's velocity and acceleration limits
%     4. the final aim lands within catchRadius of the ball's TRUE
%        crossing of the catch plane
%
%   Anything else is a miss, and the reason is recorded — so the output
%   separates PREDICTION failures (4) from MOTION-PLANNING failures
%   (1-3), which are different problems with different fixes.
%
%   Each throw is randomised (launch position and velocity drawn from a
%   spread around the nominal throw), so this measures generality rather
%   than performance on one hand-tuned scenario.
%
%   Requires: Robotics System Toolbox.

    if nargin < 1 || isempty(nTrials),  nTrials  = 60;   end
    if nargin < 2 || isempty(makePlot), makePlot = true; end

    rng(2); % reproducible

    % --- Fixed scenario settings ----------------------------------------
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

    % Nominal throw, and how much each trial is allowed to vary from it
    p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
    v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];

    % --- Robot ----------------------------------------------------------
    fprintf('Loading UR5e model...\n');
    try
        robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
    catch
        warning('universalUR5e unavailable — falling back to universalUR5.');
        robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
    end
    eeBody    = "tool0";
    homeConfig = homeConfiguration(robot);
    readyVals  = [0, -pi/2, 0, -pi/2, 0, 0];
    for k = 1:numel(homeConfig)
        homeConfig(k).JointPosition = readyVals(k);
    end
    homeVals = [homeConfig.JointPosition];

    [vLim, aLim] = ur5e_joint_limits();
    ws  = ur5e_workspace();
    ik  = inverseKinematics('RigidBodyTree', robot);
    ikWeights = [0.1 0.1 0.1 1 1 1];

    % --- Conditions ------------------------------------------------------
    conditions = struct( ...
        'name',       {'No drag, no corr.', 'No drag, corrected', ...
                       'Drag, no corr.',    'Drag, corrected'}, ...
        'dragK',      {0, 0, dragTennis, dragTennis}, ...
        'useCorrect', {false, true, false, true});

    results = struct('name', {}, 'dragK', {}, 'useCorrect', {}, ...
                     'catchRate', {}, 'aimErr', {}, 'failReason', {});

    fprintf('\n=== End-to-end catch rate (%d randomised throws per condition) ===\n', nTrials);
    fprintf('Catch radius %.0f mm | noise sigma %.0f mm | %d initial samples\n\n', ...
            1000*catchRadius, 1000*noiseStd, nObs);

    for c = 1:numel(conditions)
        dragK      = conditions(c).dragK;
        useCorrect = conditions(c).useCorrect;

        caught     = false(nTrials, 1);
        aimErr     = nan(nTrials, 1);
        failReason = zeros(nTrials, 1); % 0=caught 1=unreachable 2=IK 3=timing 4=aim

        for k = 1:nTrials
            p0 = p0Nom + p0Spread .* (2*rand(1,3) - 1);
            v0 = v0Nom + v0Spread .* (2*rand(1,3) - 1);

            [tFull, posFull] = ball_dynamics(p0, v0, g, tSpan, dragK);
            [tTrue, posTrue] = true_plane_crossing(tFull, posFull, catchPlaneX);
            if isnan(tTrue), failReason(k) = 1; continue; end

            % --- Initial prediction ---
            tObs   = tFull(1:nObs);
            posObs = posFull(1:nObs, :) + noiseStd * randn(nObs, 3);
            [tC1, posC1] = predict_intercept(tObs, posObs, g, catchPlaneX);

            tReact = tFull(nObs);
            if tC1 <= tReact, failReason(k) = 3; continue; end

            if norm(posC1(:) - ws.shoulderOffset) > ws.maxReach
                failReason(k) = 1; continue;
            end

            [cfg1, info1] = ik(eeBody, trvec2tform(posC1), ikWeights, homeConfig);
            if info1.ExitFlag <= 0, failReason(k) = 2; continue; end
            q1 = [cfg1.JointPosition];

            [Tused1, feas1] = plan_joint_motion(homeVals, q1, vLim, aLim, tC1 - tReact);

            finalTarget = posC1;
            finalFeas   = feas1;

            % --- Mid-flight correction ---
            if useCorrect
                tCorr   = tReact + corrFrac * (tC1 - tReact);
                idxCorr = find(tFull >= tCorr, 1, 'first');
                if ~isempty(idxCorr) && idxCorr > nObs
                    tCorr   = tFull(idxCorr);
                    posObs2 = posFull(1:idxCorr, :) + noiseStd * randn(idxCorr, 3);
                    [tC2, posC2] = predict_intercept(tFull(1:idxCorr), posObs2, g, catchPlaneX);

                    if norm(posC2 - posC1) > corrThresh && tC2 > tCorr
                        if norm(posC2(:) - ws.shoulderOffset) > ws.maxReach
                            failReason(k) = 1; continue;
                        end
                        qAt = quintic_eval(homeVals, q1, Tused1, tCorr - tReact);
                        seed = homeConfig;
                        for j = 1:numel(seed), seed(j).JointPosition = qAt(j); end
                        [cfg2, info2] = ik(eeBody, trvec2tform(posC2), ikWeights, seed);
                        if info2.ExitFlag <= 0, failReason(k) = 2; continue; end
                        q2 = [cfg2.JointPosition];
                        [~, feas2] = plan_joint_motion(qAt, q2, vLim, aLim, tC2 - tCorr);
                        finalTarget = posC2;
                        finalFeas   = feas1 && feas2;
                    end
                end
            end

            aimErr(k) = norm(finalTarget - posTrue);

            if ~finalFeas
                failReason(k) = 3;                 % arm arrives late
            elseif aimErr(k) > catchRadius
                failReason(k) = 4;                 % aimed in the wrong place
            else
                caught(k) = true;
            end
        end

        results(c).name       = conditions(c).name;
        results(c).dragK      = dragK;
        results(c).useCorrect = useCorrect;
        results(c).catchRate  = mean(caught);
        results(c).aimErr     = aimErr;
        results(c).failReason = failReason;

        fprintf('%-20s catch rate %5.1f %%  | median aim err %6.1f mm | ', ...
                conditions(c).name, 100*mean(caught), 1000*median(aimErr(~isnan(aimErr))));
        fprintf('misses: unreachable %d, IK %d, timing %d, aim %d\n', ...
                sum(failReason==1), sum(failReason==2), sum(failReason==3), sum(failReason==4));
    end

    fprintf('\nFailure codes: 1 = catch point outside reachable workspace; 2 = IK did not\n');
    fprintf('converge; 3 = move could not finish inside the time budget under joint limits;\n');
    fprintf('4 = arm arrived on time but aimed further than the catch radius from the ball.\n');
    fprintf('Codes 1-3 are motion-planning failures; code 4 is a prediction failure.\n\n');

    if makePlot
        plot_catch_rate(results, catchRadius);
    end
end

% ------------------------------------------------------------------------
function plot_catch_rate(results, catchRadius)
    figure('Name', 'End-to-end catch rate', 'Color', 'w', 'Position', [100 100 1000 400]);

    % --- Left: catch rate per condition ---------------------------------
    subplot(1, 2, 1);
    rates = 100 * [results.catchRate];
    b = bar(rates);
    b.FaceColor = 'flat';
    for c = 1:numel(results)
        if results(c).useCorrect
            b.CData(c, :) = [0.15 0.45 0.30];
        else
            b.CData(c, :) = [0.75 0.40 0.25];
        end
    end
    set(gca, 'XTickLabel', {results.name}, 'XTickLabelRotation', 20);
    ylabel('Catch rate (%)');
    ylim([0 105]);
    title('Catch rate over randomised throws');
    grid on;
    for c = 1:numel(rates)
        text(c, rates(c), sprintf('%.0f%%', rates(c)), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');
    end

    % --- Right: stacked failure breakdown -------------------------------
    subplot(1, 2, 2);
    breakdown = zeros(numel(results), 5);
    for c = 1:numel(results)
        fr = results(c).failReason;
        breakdown(c, :) = [sum(fr==0), sum(fr==1), sum(fr==2), sum(fr==3), sum(fr==4)];
    end
    breakdown = 100 * breakdown ./ sum(breakdown, 2);
    bh = bar(breakdown, 'stacked');
    cols = [0.15 0.45 0.30; 0.45 0.45 0.70; 0.60 0.60 0.60; 0.85 0.60 0.20; 0.80 0.30 0.25];
    for i = 1:numel(bh), bh(i).FaceColor = cols(i, :); end
    set(gca, 'XTickLabel', {results.name}, 'XTickLabelRotation', 20);
    ylabel('Share of trials (%)');
    ylim([0 100]);
    title('Why the misses happened');
    legend({'Caught', 'Unreachable', 'IK failed', 'Too slow', 'Aim error'}, ...
           'Location', 'eastoutside');
    grid on;
end
