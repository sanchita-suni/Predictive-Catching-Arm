function results = monte_carlo_accuracy(nTrials, makePlot)
%MONTE_CARLO_ACCURACY Prediction-accuracy study for the catching pipeline.
%   results = monte_carlo_accuracy()
%   results = monte_carlo_accuracy(nTrials)
%   results = monte_carlo_accuracy(nTrials, makePlot)
%
%   Repeats the project's own prediction math (predict_intercept.m) over
%   many independent noise draws and reports how far the predicted catch
%   point lands from the ball's TRUE crossing of the catch plane, both
%   for the initial 5-sample estimate and after the mid-flight reactive
%   correction.
%
%   nTrials  - number of Monte Carlo trials per condition (default 3000)
%   makePlot - true/false, draw the summary figure (default true)
%
%   results - struct array, one entry per condition, with fields:
%               .name, .dragK, .truePos, .firstErr, .corrErr,
%               .firstErrDrag, .corrErrDrag, .kFirst, .kCorr
%             (errors are nTrials x 1 vectors, in metres; the *Drag
%             fields are the drag-aware fit on the SAME noisy samples,
%             kFirst/kCorr the drag coefficients it estimated)
%
%   WHAT THIS ISOLATES
%   This measures the PREDICTION stage only: "how good is the aim". It
%   does not run inverse kinematics, joint limits or the animation, so a
%   small error here does not by itself guarantee a catch — see
%   evaluate_catch_rate.m for the end-to-end success rate.
%
%   THE TWO CONDITIONS
%   1. No drag      - the simulated ball obeys exactly the physics the
%                     estimator assumes. Remaining error is pure
%                     measurement noise amplified by extrapolation.
%   2. With drag    - the simulated ball experiences quadratic air drag
%                     while predict_intercept.m still assumes none. The
%                     estimator is now MIS-SPECIFIED, not just noisy, so
%                     part of the error is a systematic bias that more
%                     samples cannot remove.
%
%   Comparing the two is the point: it separates "error from noise"
%   (which the correction nearly eliminates) from "error from wrong
%   physics" (which it only partly absorbs).
%
%   THE TWO ESTIMATORS
%   Every trial is scored with both the original drag-free fit
%   (predict_intercept.m) and the drag-aware fit (predict_intercept_drag.m),
%   on exactly the same noisy observations, so the difference between the
%   rows is the estimator and nothing else. The drag-free numbers are
%   unchanged from the original study (same seed, same random draws).

    if nargin < 1 || isempty(nTrials), nTrials = 3000; end
    if nargin < 2 || isempty(makePlot), makePlot = true; end

    rng(1); % reproducible

    % --- Scenario: the project's default throw --------------------------
    g           = [0 0 -9.81];
    p0          = [3.0, 0.4, 1.4];
    v0          = [-2.5, -0.25, 4.3];
    dt          = 0.02;
    tSpan       = 0:dt:1.8;
    catchPlaneX = 0.4;
    noiseStd    = 0.006;   % m, per-axis Gaussian observation noise
    nObs        = 5;       % samples in the initial look
    corrFrac    = 0.8;     % correction fires 80% of the way to the predicted catch
    catchRadius = 0.13;    % m, used here only to report a "within radius" fraction

    dragTennis  = 0.0194;  % 1/m — see ball_dynamics.m for the derivation

    conditions = struct( ...
        'name',  {'No drag', 'With air drag'}, ...
        'dragK', {0,          dragTennis});

    fprintf('\n=== Monte Carlo prediction accuracy (%d trials per condition) ===\n', nTrials);
    fprintf('Throw: p0 = [%.1f %.1f %.1f] m, v0 = [%.2f %.2f %.2f] m/s\n', p0, v0);
    fprintf('Noise sigma = %.0f mm/axis | initial samples = %d | correction at %.0f%% of flight\n', ...
            1000*noiseStd, nObs, 100*corrFrac);
    fprintf('Catch radius used for the "within radius" column: %.0f mm\n\n', 1000*catchRadius);

    results = struct('name', {}, 'dragK', {}, 'truePos', {}, 'firstErr', {}, 'corrErr', {}, ...
                     'firstErrDrag', {}, 'corrErrDrag', {}, 'kFirst', {}, 'kCorr', {});
    dragOpts = struct('k0', dragTennis, 'sigmaK', 0.01, 'sigmaObs', noiseStd);

    for c = 1:numel(conditions)
        dragK = conditions(c).dragK;

        % True trajectory and true crossing of the catch plane
        [tFull, posFull] = ball_dynamics(p0, v0, g, tSpan, dragK);
        [tTrue, posTrue] = true_plane_crossing(tFull, posFull, catchPlaneX);

        if isnan(tTrue)
            error('Ball never reaches the catch plane for condition "%s".', conditions(c).name);
        end

        firstErr = zeros(nTrials, 1);
        corrErr  = zeros(nTrials, 1);
        firstErrDrag = zeros(nTrials, 1);
        corrErrDrag  = zeros(nTrials, 1);
        kFirst = zeros(nTrials, 1);
        kCorr  = zeros(nTrials, 1);

        for k = 1:nTrials
            % --- Initial look: first nObs samples, noisy ---
            tObs   = tFull(1:nObs);
            posObs = posFull(1:nObs, :) + noiseStd * randn(nObs, 3);
            [tC1, posC1] = predict_intercept(tObs, posObs, g, catchPlaneX);
            firstErr(k) = norm(posC1 - posTrue);

            % --- Mid-flight correction: re-fit with everything seen so far ---
            tReact  = tFull(nObs);
            tCorr   = tReact + corrFrac * (tC1 - tReact);
            idxCorr = find(tFull >= tCorr, 1, 'first');
            if isempty(idxCorr), idxCorr = numel(tFull); end
            idxCorr = max(idxCorr, nObs);

            tObs2   = tFull(1:idxCorr);
            posObs2 = posFull(1:idxCorr, :) + noiseStd * randn(idxCorr, 3);
            [~, posC2] = predict_intercept(tObs2, posObs2, g, catchPlaneX);
            corrErr(k) = norm(posC2 - posTrue);

            % --- Same samples, drag-aware estimator (no extra random draws) ---
            [~, posD1, mD1] = predict_intercept_drag(tObs, posObs, g, catchPlaneX, dragOpts);
            [~, posD2, mD2] = predict_intercept_drag(tObs2, posObs2, g, catchPlaneX, dragOpts);
            firstErrDrag(k) = norm(posD1 - posTrue);
            corrErrDrag(k)  = norm(posD2 - posTrue);
            kFirst(k) = mD1.k;
            kCorr(k)  = mD2.k;
        end

        results(c).name     = conditions(c).name;
        results(c).dragK    = dragK;
        results(c).truePos  = posTrue;
        results(c).firstErr = firstErr;
        results(c).corrErr  = corrErr;
        results(c).firstErrDrag = firstErrDrag;
        results(c).corrErrDrag  = corrErrDrag;
        results(c).kFirst   = kFirst;
        results(c).kCorr    = kCorr;

        fprintf('--- %s (dragK = %.4f 1/m) ---\n', conditions(c).name, dragK);
        fprintf('True crossing: t = %.3f s at [%.3f, %.3f, %.3f] m\n', tTrue, posTrue);
        fprintf('%-22s %10s %10s %14s\n', '', 'median', 'p90', 'within radius');
        fprintf('%-22s %7.0f mm %7.0f mm %12.1f %%\n', 'First look (5 samples)', ...
                1000*median(firstErr), 1000*prctile90(firstErr), 100*mean(firstErr < catchRadius));
        fprintf('%-22s %7.1f mm %7.1f mm %12.1f %%\n', 'After correction', ...
                1000*median(corrErr), 1000*prctile90(corrErr), 100*mean(corrErr < catchRadius));
        fprintf('  drag-aware fit (same samples):\n');
        fprintf('%-22s %7.0f mm %7.0f mm %12.1f %%\n', 'First look (5 samples)', ...
                1000*median(firstErrDrag), 1000*prctile90(firstErrDrag), 100*mean(firstErrDrag < catchRadius));
        fprintf('%-22s %7.1f mm %7.1f mm %12.1f %%\n', 'After correction', ...
                1000*median(corrErrDrag), 1000*prctile90(corrErrDrag), 100*mean(corrErrDrag < catchRadius));
        fprintf('  fitted k: first look median %.4f (IQR %.4f-%.4f), corrected median %.4f (IQR %.4f-%.4f) 1/m\n', ...
                median(kFirst), quantile_simple(kFirst, 0.25), quantile_simple(kFirst, 0.75), ...
                median(kCorr),  quantile_simple(kCorr, 0.25),  quantile_simple(kCorr, 0.75));
        fprintf('\n');
    end

    % --- Interpretation, printed so it ends up in the diary/transcript ---
    bias = norm(results(2).truePos - results(1).truePos);
    fprintf('Systematic shift in the true catch point caused by drag: %.0f mm\n', 1000*bias);
    fprintf(['Note the asymmetry: the correction takes the no-drag case to a few mm, but with\n' ...
             'drag it plateaus an order of magnitude higher. That residual is MODEL ERROR, not\n' ...
             'noise — more samples cannot remove it, because the estimator is fitting the wrong\n' ...
             'equation. It stays inside the catch radius only because the correction re-fits\n' ...
             'close to the catch, where the un-modelled drag has had less distance to act.\n\n']);
    fprintf(['Drag-aware fit: with 5 samples over 80 ms the data say almost nothing about k,\n' ...
             'so the first-look estimate of k is mostly the prior (%.4f 1/m, which is also the\n' ...
             'value the simulator uses; see the README limitations). After the correction the\n' ...
             'samples cover most of the flight and identify k from the data.\n\n'], dragTennis);

    if makePlot
        plot_results(results, catchRadius);
    end
end

% ------------------------------------------------------------------------
function p = prctile90(x)
%PRCTILE90 90th percentile without requiring the Statistics Toolbox.
    p = quantile_simple(x, 0.90);
end

% ------------------------------------------------------------------------
function p = quantile_simple(x, q)
%QUANTILE_SIMPLE Empirical quantile (no Statistics Toolbox needed).
    x = sort(x(:));
    n = numel(x);
    idx = max(1, min(n, ceil(q * n)));
    p = x(idx);
end

% ------------------------------------------------------------------------
function plot_results(results, catchRadius)
    figure('Name', 'Prediction accuracy — Monte Carlo', 'Color', 'w', ...
           'Position', [100 100 1150 430]);

    % --- Left: median error, grouped bars -------------------------------
    subplot(1, 2, 1);
    med = zeros(numel(results), 4);
    for c = 1:numel(results)
        med(c, 1) = 1000 * median(results(c).firstErr);
        med(c, 2) = 1000 * median(results(c).corrErr);
        med(c, 3) = 1000 * median(results(c).firstErrDrag);
        med(c, 4) = 1000 * median(results(c).corrErrDrag);
    end
    b = bar(med, 'grouped');
    b(1).FaceColor = [0.85 0.65 0.20];
    b(2).FaceColor = [0.15 0.35 0.55];
    b(3).FaceColor = [0.95 0.84 0.60];
    b(4).FaceColor = [0.55 0.72 0.88];
    set(gca, 'XTickLabel', {results.name});
    ylabel('Median catch-point error (mm)');
    title('Prediction error before and after correction');
    legend({'First look, drag-free fit', 'Corrected, drag-free fit', ...
            'First look, drag-aware fit', 'Corrected, drag-aware fit'}, ...
           'Location', 'northoutside', 'NumColumns', 2);
    grid on;
    ylim([0 1.12 * max(med(:))]);

    yline(1000 * catchRadius, '--r', sprintf('catch radius %.0f mm', 1000*catchRadius), ...
          'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');

    for c = 1:size(med, 1)
        for j = 1:4
            if mod(j, 2) == 1, fmt = '%.0f'; else, fmt = '%.1f'; end
            text(b(j).XEndPoints(c), med(c,j), sprintf(fmt, med(c,j)), 'FontSize', 8, ...
                 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
        end
    end

    % --- Right: error distributions after correction --------------------
    subplot(1, 2, 2);
    hold on;
    colors = [0.15 0.35 0.55; 0.80 0.35 0.25];
    names = {};
    for c = 1:numel(results)
        [f, xi] = simple_density(1000 * results(c).corrErr);
        plot(xi, f, 'LineWidth', 2, 'Color', colors(c, :));
        names{end+1} = [results(c).name ', drag-free fit']; %#ok<AGROW>
        [f, xi] = simple_density(1000 * results(c).corrErrDrag);
        plot(xi, f, '--', 'LineWidth', 2, 'Color', colors(c, :));
        names{end+1} = [results(c).name ', drag-aware fit']; %#ok<AGROW>
    end
    xline(1000 * catchRadius, '--r', 'catch radius', 'LineWidth', 1.2, 'HandleVisibility', 'off', ...
          'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'middle');
    xlim([0 1000 * catchRadius * 1.1]);
    xlabel('Error after correction (mm)');
    ylabel('Relative frequency');
    title('Where the corrected estimate actually lands');
    legend(names, 'Location', 'northeast');
    grid on;
    hold off;
end

% ------------------------------------------------------------------------
function [f, xi] = simple_density(x)
%SIMPLE_DENSITY Normalised histogram outline (no Statistics Toolbox needed).
    nb = 40;
    edges = linspace(0, max(x) * 1.05, nb + 1);
    counts = histcounts(x, edges);
    f  = counts / max(counts);
    xi = 0.5 * (edges(1:end-1) + edges(2:end));
end
