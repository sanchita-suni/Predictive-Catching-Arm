function T = tune_correction_timing(nTrials, seed, makePlot)
%TUNE_CORRECTION_TIMING Choose when the new method's correction fires.
%   T = tune_correction_timing()
%   T = tune_correction_timing(nTrials, seed, makePlot)
%
%   nTrials  - throws per condition (default 60)
%   seed     - VALIDATION seed (default 101). Never use one of the seeds
%              the results are reported on (2 and 7): choosing a parameter
%              on the test throws would inflate the reported catch rate.
%   makePlot - save figures/fig_correction_tuning.png (default true)
%
%   WHY THIS NEEDS RE-TUNING
%   The original method corrected at 80% of the way to the catch, which
%   gives the most accurate estimate (about 5 mm) but leaves about 0.2 s
%   to act on it. The first look is off by about 200 mm, so a correction
%   that late is rarely executable, even when the replan starts from the
%   arm's actual velocity. Earlier corrections are less accurate but leave
%   time to move. This sweeps that trade-off for the NEW method on the
%   corrected conditions, and also reports (without using it) how
%   sensitive the result is to the reach margin of the intercept search.
%
%   T - table of catch rate per correction fraction and condition.

    if nargin < 1 || isempty(nTrials),  nTrials  = 60;  end
    if nargin < 2 || isempty(seed),     seed     = 101; end
    if nargin < 3 || isempty(makePlot), makePlot = true; end
    assert(~ismember(seed, [2 7]), 'Use a validation seed, not a reporting seed.');

    g = [0 0 -9.81];  tSpan = 0:0.02:2.0;  nT = numel(tSpan);
    dragTennis = 0.0194;
    p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
    v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];
    condNames = {'No drag, corrected', 'Drag, corrected'};
    condDrag  = [0, dragTennis];

    ctx = load_catch_robot();
    rs  = RandStream('mt19937ar', 'Seed', seed);

    % Same throw distribution as evaluate_catch_rate, different throws.
    P0 = zeros(2, nTrials, 3); V0 = P0; NZ = cell(2, nTrials);
    for c = 1:2
        for k = 1:nTrials
            P0(c, k, :) = p0Nom + p0Spread .* (2*rand(rs, 1, 3) - 1);
            V0(c, k, :) = v0Nom + v0Spread .* (2*rand(rs, 1, 3) - 1);
            NZ{c, k}    = 0.006 * randn(rs, nT, 3);
        end
    end

    fracs = 0.2:0.1:0.8;
    rate  = zeros(numel(fracs), 2);
    fails = zeros(numel(fracs), 2, 5);
    fprintf('\n=== Correction timing, new method, validation seed %d (%d throws per condition) ===\n', ...
            seed, nTrials);
    fprintf('%-10s %24s %24s\n', 'corrFrac', condNames{:});
    for i = 1:numel(fracs)
        s = catch_settings('new');
        s.corrFrac = fracs(i);
        [rate(i, :), fails(i, :, :)] = run_set(ctx, s, P0, V0, NZ, condDrag, tSpan, g);
        fprintf('%-10.1f', fracs(i));
        for c = 1:2
            fprintf('   %5.1f%% [%2d/%2d/%2d/%2d]', 100 * rate(i, c), squeeze(fails(i, c, 2:5)));
        end
        fprintf('\n');
    end
    fprintf('[n/n/n/n] = misses: unreachable / IK / too slow / aim\n');

    meanRate = mean(rate, 2);
    best = find(meanRate == max(meanRate), 1, 'last');   % ties -> later (more accurate)
    fprintf('Best mean catch rate on the validation throws: corrFrac = %.1f (%.1f%%)\n\n', ...
            fracs(best), 100 * meanRate(best));

    % Reach-margin sensitivity at the chosen timing (reported, not tuned)
    reaches = [0.75 0.80 0.85];
    fprintf('Reach-margin sensitivity at corrFrac = %.1f (reported only; 0.80 m is fixed):\n', fracs(best));
    for i = 1:numel(reaches)
        s = catch_settings('new');
        s.corrFrac   = fracs(best);
        s.cand.reach = reaches(i);
        rr = run_set(ctx, s, P0, V0, NZ, condDrag, tSpan, g);
        fprintf('  reach %.2f m: %5.1f%% / %5.1f%%\n', reaches(i), 100 * rr);
    end
    fprintf('\n');

    T = array2table([fracs(:), 100 * rate], 'VariableNames', {'corrFrac', 'noDragPct', 'dragPct'});

    if makePlot
        figure('Name', 'Correction timing (validation)', 'Color', 'w', 'Position', [100 100 760 420]);
        plot(fracs, 100 * rate(:, 1), '-o', 'LineWidth', 2, 'MarkerFaceColor', 'w', 'Color', [0.15 0.35 0.55]);
        hold on;
        plot(fracs, 100 * rate(:, 2), '-s', 'LineWidth', 2, 'MarkerFaceColor', 'w', 'Color', [0.80 0.35 0.25]);
        xline(fracs(best), '--', sprintf('chosen: %.1f', fracs(best)), 'LineWidth', 1.2);
        xlabel('Correction time (fraction of the way from first look to catch)');
        ylabel('Catch rate (%)');
        ylim([0 100]); grid on;
        title(sprintf('New method: when to correct (validation seed %d, not the test throws)', seed));
        legend(condNames, 'Location', 'best');
        saveas(gcf, fullfile(project_root('figures'), 'fig_correction_tuning.png'));
    end
end

% ------------------------------------------------------------------------
function [rate, fails] = run_set(ctx, s, P0, V0, NZ, condDrag, tSpan, g)
    nTrials = size(P0, 2);
    rate  = zeros(1, 2);
    fails = zeros(2, 5);
    for c = 1:2
        fr = zeros(nTrials, 1);
        for k = 1:nTrials
            [~, pos] = ball_dynamics(squeeze(P0(c, k, :))', squeeze(V0(c, k, :))', g, tSpan, condDrag(c));
            nz = NZ{c, k};
            r = simulate_catch(ctx, s, tSpan, pos, @(n) pos(1:n, :) + nz(1:n, :));
            fr(k) = r.failReason;
        end
        rate(c) = mean(fr == 0);
        fails(c, :) = [sum(fr==0), sum(fr==1), sum(fr==2), sum(fr==3), sum(fr==4)];
    end
end
