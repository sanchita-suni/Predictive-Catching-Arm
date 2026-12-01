function results = evaluate_catch_rate(nTrials, makePlot, seed, opts)
%EVALUATE_CATCH_RATE End-to-end catch rate, original method vs new method.
%   results = evaluate_catch_rate()
%   results = evaluate_catch_rate(nTrials, makePlot, seed)
%   results = evaluate_catch_rate(nTrials, makePlot, seed, opts)
%
%   nTrials  - throws per condition (default 60)
%   makePlot - draw the summary figure (default true)
%   seed     - random seed (default 2, the seed of the original study)
%   opts     - struct: .ablation (default true) also runs the cumulative
%              ablation, one fix at a time
%
%   Where monte_carlo_accuracy.m measures only how good the AIM is, this
%   runs the whole decision chain (simulate_catch.m) for each throw and
%   asks the question the project actually cares about: did it catch the
%   ball? A trial counts as a CATCH only if every planned move finishes in
%   time under the UR5e's joint limits AND the final aim is within the
%   catch radius of the ball's true position. Misses are classified:
%     1 unreachable  - no catch point inside the reachable workspace
%     2 IK failed    - inverse kinematics did not converge
%     3 too slow     - the move cannot finish in the time available
%     4 aim error    - on time, but aimed further than the catch radius
%   Codes 1-3 are motion-planning failures; code 4 is a prediction failure.
%
%   HOW THE COMPARISON STAYS FAIR
%   1. The ORIGINAL method is run first, from rng(seed), consuming random
%      numbers in exactly the order the original study did. With seed 2
%      it reproduces the original numbers draw for draw, and it defines
%      the throws.
%   2. Every other method is run on those SAME throws. Its first-look
%      samples use the same noise as the original method's first look;
%      later samples use a separate, fixed noise stream, with each sample
%      observed once (the original study re-drew the noise on the first
%      five samples at the correction, which a real tracker would not).
%      All the new variants share that noise, so the ablation is paired.
%
%   Requires: Robotics System Toolbox.

    if nargin < 1 || isempty(nTrials),  nTrials  = 60;   end
    if nargin < 2 || isempty(makePlot), makePlot = true; end
    if nargin < 3 || isempty(seed),     seed     = 2;    end
    if nargin < 4 || isempty(opts),     opts     = struct(); end
    if ~isfield(opts, 'ablation'), opts.ablation = true; end

    % --- Fixed scenario (unchanged from the original study) --------------
    g           = [0 0 -9.81];
    dt          = 0.02;
    tSpan       = 0:dt:2.0;
    nT          = numel(tSpan);
    dragTennis  = 0.0194;
    p0Nom = [3.0, 0.4, 1.4];    p0Spread = [0.15, 0.20, 0.12];
    v0Nom = [-2.5, -0.25, 4.3]; v0Spread = [0.20, 0.15, 0.25];

    sOld = catch_settings('baseline');
    sNew = catch_settings('new');
    nObs = sOld.nObs;  noiseStd = sOld.noiseStd;  catchRadius = sOld.catchRadius;

    conditions = struct( ...
        'name',       {'No drag, no corr.', 'No drag, corrected', ...
                       'Drag, no corr.',    'Drag, corrected'}, ...
        'dragK',      {0, 0, dragTennis, dragTennis}, ...
        'useCorrect', {false, true, false, true});
    nC = numel(conditions);

    % --- Methods: the original, then the fixes added one at a time ------
    methods = struct('name', {}, 's', {}, 'legacy', {});
    methods(1) = struct('name', 'Original method', 's', sOld, 'legacy', true);
    if opts.ablation
        steps = {
            'Original, paired noise',          {};
            '+ time-optimal intercept',        {'intercept', sNew.intercept};
            '+ state-continuous replanning',   {'replan', sNew.replan};
            '+ drag-aware fit',                {'predictor', sNew.predictor}};
        if sNew.corrFrac ~= sOld.corrFrac
            steps(end + 1, :) = {sprintf('+ correction at %.0f%%', 100 * sNew.corrFrac), ...
                                 {'corrFrac', sNew.corrFrac}};
        end
        sCur = sOld;
        for i = 1:size(steps, 1)
            kv = steps{i, 2};
            for j = 1:2:numel(kv), sCur.(kv{j}) = kv{j + 1}; end
            methods(end + 1) = struct('name', steps{i, 1}, 's', sCur, 'legacy', false); %#ok<AGROW>
        end
        iNew = numel(methods);                % the last step IS the new method
        assert(isequal(rmfield(sCur, 'method'), rmfield(sNew, 'method')), ...
               'Ablation end point differs from catch_settings(''new'').');
        iCum = 2:iNew;

        % Leave-one-out at the final operating point: the new method with
        % ONE fix reverted, plus the original method with only the earlier
        % correction (does timing alone explain the gain?).
        loo = {
            'New, fixed catch plane instead',   'intercept';
            'New, rest-to-rest replanning',     'replan';
            'New, drag-free fit',               'predictor';
            'New, correction at 80% (original)', 'corrFrac'};
        for i = 1:size(loo, 1)
            sL = sNew;
            sL.(loo{i, 2}) = sOld.(loo{i, 2});
            methods(end + 1) = struct('name', loo{i, 1}, 's', sL, 'legacy', false); %#ok<AGROW>
        end
        sL = sOld;  sL.corrFrac = sNew.corrFrac;
        methods(end + 1) = struct('name', sprintf('Original + correction at %.0f%% only', 100 * sNew.corrFrac), ...
                                  's', sL, 'legacy', false);
        iLoo = iNew + 1 : numel(methods);
    else
        methods(2) = struct('name', 'New method', 's', sNew, 'legacy', false);
        iNew = 2;
    end
    nM = numel(methods);

    fprintf('\n=== End-to-end catch rate (%d randomised throws per condition, seed %d) ===\n', nTrials, seed);
    fprintf('Catch radius %.0f mm | noise sigma %.0f mm | %d initial samples\n', ...
            1000*catchRadius, 1000*noiseStd, nObs);

    % --- Pass 1: original method, original random draws ----------------
    % The original study seeded the generator BEFORE loading the robot, and
    % loadrobot / inverseKinematics themselves draw random numbers, so the
    % robot is loaded after rng(seed) here too. Changing this order changes
    % every noise draw that follows.
    rng(seed);
    fprintf('Loading UR5e model...\n');
    ctx = load_catch_robot();
    throwP0 = zeros(nC, nTrials, 3);  throwV0 = zeros(nC, nTrials, 3);
    noise1  = cell(nC, nTrials);
    R = cell(nM, nC);

    curPos = [];  firstNoise = [];
    function obs = legacy_observe(n)
        nz  = noiseStd * randn(n, 3);           % same call as the original study
        if isempty(firstNoise), firstNoise = nz; end
        obs = curPos(1:n, :) + nz;
    end

    for c = 1:nC
        sC = sOld;  sC.useCorrect = conditions(c).useCorrect;
        for k = 1:nTrials
            p0 = p0Nom + p0Spread .* (2*rand(1,3) - 1);
            v0 = v0Nom + v0Spread .* (2*rand(1,3) - 1);
            throwP0(c, k, :) = p0;  throwV0(c, k, :) = v0;
            [~, curPos] = ball_dynamics(p0, v0, g, tSpan, conditions(c).dragK);
            firstNoise = [];
            R{1, c}(k) = simulate_catch(ctx, sC, tSpan, curPos, @legacy_observe);
            noise1{c, k} = firstNoise;
        end
    end

    % --- Pass 2: every other method on the same throws, paired noise ----
    rs = RandStream('mt19937ar', 'Seed', seed + 1000);
    extraNoise = cell(nC, nTrials);
    for c = 1:nC
        for k = 1:nTrials
            extraNoise{c, k} = noiseStd * randn(rs, nT, 3);
            if ~isempty(noise1{c, k})
                extraNoise{c, k}(1:nObs, :) = noise1{c, k};
            end
        end
    end

    for m = 2:nM
        for c = 1:nC
            sC = methods(m).s;  sC.useCorrect = conditions(c).useCorrect;
            for k = 1:nTrials
                [~, pos] = ball_dynamics(squeeze(throwP0(c, k, :))', squeeze(throwV0(c, k, :))', ...
                                         g, tSpan, conditions(c).dragK);
                nz = extraNoise{c, k};
                R{m, c}(k) = simulate_catch(ctx, sC, tSpan, pos, @(n) pos(1:n, :) + nz(1:n, :));
            end
        end
    end

    % --- Summaries -------------------------------------------------------
    results.seed       = seed;
    results.nTrials    = nTrials;
    results.conditions = {conditions.name};
    results.iNew       = iNew;
    results.settingsNew = sNew;
    results.settingsOld = sOld;
    for m = 1:nM
        results.methods(m).name = methods(m).name;
        for c = 1:nC
            results.methods(m).cond(c) = summarise(R{m, c}, catchRadius);
        end
    end
    results.raw = R;

    print_method(results.methods(1), conditions, ...
        'Original method (fixed catch plane, rest-to-rest replanning, drag-free fit)');
    print_method(results.methods(iNew), conditions, ...
        'New method (time-optimal intercept, state-continuous replanning, drag-aware fit)');

    fprintf('Before vs after (catch rate):\n');
    fprintf('  %-20s %10s %10s\n', 'condition', 'original', 'new');
    for c = 1:nC
        fprintf('  %-20s %9.1f%% %9.1f%%\n', conditions(c).name, ...
                100 * results.methods(1).cond(c).catchRate, 100 * results.methods(iNew).cond(c).catchRate);
    end
    fprintf('\n');

    if opts.ablation
        results.iCum = iCum;
        results.iLoo = iLoo;
        print_table(results, conditions, iCum, ...
            'Ablation: fixes added one at a time (cumulative, same throws, same noise):');
        print_table(results, conditions, [iNew, iLoo], ...
            'Leave-one-out: the new method with one fix reverted (same throws, same noise):');
    end

    fprintf('Failure codes: 1 = no catch point inside the reachable workspace; 2 = IK did not\n');
    fprintf('converge; 3 = move could not finish inside the time budget under joint limits;\n');
    fprintf('4 = arm arrived on time but aimed further than the catch radius from the ball.\n');
    fprintf('Codes 1-3 are motion-planning failures; code 4 is a prediction failure.\n');
    fprintf(['"contact" = the ball passes within the catch radius of the tool on the executed\n' ...
             'arm trajectory (5 ms check). It is a physical cross-check of the decision-level score.\n\n']);

    if makePlot
        plot_catch_rate(results, conditions);
    end
end

% ------------------------------------------------------------------------
function cs = summarise(Rv, catchRadius)
    fr = [Rv.failReason]';
    cs.catchRate   = mean(fr == 0);
    cs.fails       = [sum(fr==0), sum(fr==1), sum(fr==2), sum(fr==3), sum(fr==4)];
    aim            = [Rv.aimErr]';
    cs.medianAimMm = 1000 * median(aim(~isnan(aim)));
    con            = [Rv.contact];
    cs.contactRate = mean([con.caught]);
    cs.nCorrApplied = sum([Rv.corrApplied]);
    cs.nResearch    = sum([Rv.research]);
    cs.failReason  = fr;
    cs.aimErr      = aim;
    cs.withinRadius = mean(aim(~isnan(aim)) <= catchRadius);
    cj = [Rv.condJ]';
    cs.medianCondJCaught = median(cj(fr == 0 & ~isnan(cj)));
end

% ------------------------------------------------------------------------
function print_table(results, conditions, idx, label)
    fprintf('%s\n', label);
    fprintf('  %-36s', '');
    for c = 1:numel(conditions), fprintf(' %20s', conditions(c).name); end
    fprintf('\n');
    for m = idx
        fprintf('  %-36s', results.methods(m).name);
        for c = 1:numel(conditions)
            cs = results.methods(m).cond(c);
            fprintf(' %6.1f%% [%2d/%2d/%2d/%2d]', 100 * cs.catchRate, cs.fails(2:5));
        end
        fprintf('\n');
    end
    fprintf('  [n/n/n/n] = misses: unreachable / IK / too slow / aim\n\n');
end

% ------------------------------------------------------------------------
function print_method(mr, conditions, label)
    fprintf('\n%s:\n', label);
    for c = 1:numel(conditions)
        cs = mr.cond(c);
        fprintf('  %-20s catch rate %5.1f %%  | median aim err %6.1f mm | ', ...
                conditions(c).name, 100 * cs.catchRate, cs.medianAimMm);
        fprintf('misses: unreachable %d, IK %d, timing %d, aim %d | contact %5.1f %%\n', ...
                cs.fails(2), cs.fails(3), cs.fails(4), cs.fails(5), 100 * cs.contactRate);
    end
    cj = arrayfun(@(x) x.medianCondJCaught, mr.cond);
    if any(~isnan(cj))
        fprintf('  Jacobian condition number at the catch pose (caught trials, median per condition): %s\n', ...
                strjoin(arrayfun(@(x) sprintf('%.1f', x), cj, 'UniformOutput', false), ' / '));
    end
    fprintf('\n');
end

% ------------------------------------------------------------------------
function plot_catch_rate(results, conditions)
    figure('Name', 'End-to-end catch rate', 'Color', 'w', 'Position', [100 100 1150 480]);
    nC = numel(conditions);
    mo = results.methods(1);
    mn = results.methods(results.iNew);

    % --- Left: catch rate, original vs new ------------------------------
    subplot(1, 2, 1);
    rates = 100 * [[mo.cond.catchRate]; [mn.cond.catchRate]]';
    b = bar(rates, 'grouped');
    b(1).FaceColor = [0.75 0.40 0.25];
    b(2).FaceColor = [0.15 0.45 0.30];
    set(gca, 'XTickLabel', {conditions.name}, 'XTickLabelRotation', 20);
    ylabel('Catch rate (%)');
    ylim([0 112]);
    title(sprintf('Catch rate over %d randomised throws', results.nTrials));
    legend({'Original method', 'New method'}, 'Location', 'northoutside', 'Orientation', 'horizontal');
    grid on;
    for j = 1:2
        for c = 1:nC
            text(b(j).XEndPoints(c), rates(c, j), sprintf('%.0f%%', rates(c, j)), ...
                 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontWeight', 'bold');
        end
    end

    % --- Right: stacked failure breakdown, original | new per condition --
    subplot(1, 2, 2);
    breakdown = zeros(2 * nC, 5);
    labels = repmat({'orig', 'new'}, 1, nC);
    for c = 1:nC
        breakdown(2*c - 1, :) = mo.cond(c).fails;
        breakdown(2*c, :)     = mn.cond(c).fails;
    end
    breakdown = 100 * breakdown ./ sum(breakdown, 2);
    xpos = reshape([(1:nC) * 3 - 2; (1:nC) * 3 - 1], 1, []);
    bh = bar(xpos, breakdown, 'stacked', 'BarWidth', 0.9);
    cols = [0.15 0.45 0.30; 0.45 0.45 0.70; 0.60 0.60 0.60; 0.85 0.60 0.20; 0.80 0.30 0.25];
    for i = 1:numel(bh), bh(i).FaceColor = cols(i, :); end
    set(gca, 'XTick', xpos, 'XTickLabel', labels, 'XTickLabelRotation', 0, 'FontSize', 8);
    ylabel('Share of trials (%)', 'FontSize', 10);
    ylim([0 100]);
    xlim([0 3 * nC]);
    shortNames = {'No drag', 'No drag + corr.', 'Drag', 'Drag + corr.'};
    for c = 1:nC            % condition names under each original/new pair
        text(3*c - 1.5, -7, shortNames{c}, 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'top', 'FontSize', 8.5, 'FontWeight', 'bold');
    end
    title('Why the misses happened');
    legend({'Caught', 'Unreachable', 'IK failed', 'Too slow', 'Aim error'}, ...
           'Location', 'eastoutside');
    grid on;
end
