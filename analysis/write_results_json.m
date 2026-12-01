function out = write_results_json(file, mc, cr2, cr7, tuneT)
%WRITE_RESULTS_JSON Save the headline numbers for the portfolio page.
%   out = write_results_json(file, mc, cr2, cr7, tuneT)
%
%   file  - output path (results.json)
%   mc    - from monte_carlo_accuracy
%   cr2   - from evaluate_catch_rate on seed 2 (with ablation)
%   cr7   - from evaluate_catch_rate on seed 7
%   tuneT - table from tune_correction_timing (validation seed)
%
%   Any input may be empty if its stage failed; that section is omitted.
%   Rates are percentages, errors millimetres.

    out = struct();
    out.generated = char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss'));
    out.matlab    = version;
    out.note = ['Simulation results. Catch = every planned move finishes within the UR5e joint ' ...
                'limits AND the final aim is within the catch radius of the ball''s true position. ' ...
                'Original method scored at its plane crossing; new method at its chosen catch time.'];

    if ~isempty(cr2)
        s = cr2.settingsNew;
        out.fixedProblem = struct('robot', 'UR5e', 'catchRadius_mm', 1000 * s.catchRadius, ...
            'noise_mm', 1000 * s.noiseStd, 'initialSamples', s.nObs, ...
            'accelLimit', '4x velocity limit (estimate)', 'throwsPerCondition', cr2.nTrials);
        out.newMethodParameters = struct( ...
            'reachMargin_m', s.cand.reach, 'minHeight_m', s.cand.zMin, 'minForward_m', s.cand.xMin, ...
            'candidateSpacing_s', s.cand.dt, 'maxCandidates', s.cand.maxN, ...
            'slackMargin_s', s.cand.slackMargin, 'correctionFraction', s.corrFrac, ...
            'correctionFractionOriginal', cr2.settingsOld.corrFrac, ...
            'dragPriorMean_per_m', s.drag.k0, 'dragPriorStd_per_m', s.drag.sigmaK, ...
            'ikResidualTol_m', s.ikTol, 'limitCheckSamples', s.plan.nSamples);
    end

    out.catchRate = struct();
    if ~isempty(cr2), out.catchRate.seed2 = catch_section(cr2); end
    if ~isempty(cr7), out.catchRate.seed7 = catch_section(cr7); end

    if ~isempty(cr2) && isfield(cr2, 'iCum')
        out.ablation = struct();
        out.ablation.conditions = cr2.conditions;
        out.ablation.cumulative = ablation_rows(cr2, cr2.iCum);
        out.ablation.leaveOneOut = ablation_rows(cr2, [cr2.iNew, cr2.iLoo]);
    end

    if ~isempty(mc)
        pe = struct();
        for c = 1:numel(mc)
            key = matlab.lang.makeValidName(mc(c).name);
            pe.(key) = struct( ...
                'dragK_per_m', mc(c).dragK, 'trials', numel(mc(c).firstErr), ...
                'firstLook_dragFree', 1000 * median(mc(c).firstErr), ...
                'firstLook_dragAware', 1000 * median(mc(c).firstErrDrag), ...
                'corrected_dragFree', 1000 * median(mc(c).corrErr), ...
                'corrected_dragAware', 1000 * median(mc(c).corrErrDrag), ...
                'fittedK_firstLook_median', median(mc(c).kFirst), ...
                'fittedK_corrected_median', median(mc(c).kCorr));
        end
        out.predictionErrorMedian_mm = pe;
        out.predictionErrorNote = ['Plane-crossing error at x = 0.4 m on the nominal throw, ' ...
                                   'correction at 80% of the flight (as in the original study).'];
    end

    if ~isempty(tuneT)
        out.correctionTimingValidation = struct('seed', 101, ...
            'corrFrac', tuneT.corrFrac', 'noDragCorrected_pct', tuneT.noDragPct', ...
            'dragCorrected_pct', tuneT.dragPct');
    end

    txt = jsonencode(out, 'PrettyPrint', true);
    fid = fopen(file, 'w');
    if fid < 0, error('write_results_json:open', 'Cannot write %s', file); end
    cleaner = onCleanup(@() fclose(fid));
    fwrite(fid, txt, 'char');
end

% ------------------------------------------------------------------------
function sec = catch_section(cr)
    sec = struct('seed', cr.seed, 'conditions', {cr.conditions});
    rows = cell(1, numel(cr.conditions));
    for c = 1:numel(cr.conditions)
        rows{c} = struct('condition', cr.conditions{c}, ...
                         'original', method_cond(cr.methods(1).cond(c)), ...
                         'new', method_cond(cr.methods(cr.iNew).cond(c)));
    end
    sec.byCondition = [rows{:}];
end

% ------------------------------------------------------------------------
function m = method_cond(cs)
    m = struct('catchRate_pct', 100 * cs.catchRate, ...
               'contactRate_pct', 100 * cs.contactRate, ...
               'medianAimError_mm', cs.medianAimMm, ...
               'caught', cs.fails(1), 'missUnreachable', cs.fails(2), 'missIK', cs.fails(3), ...
               'missTooSlow', cs.fails(4), 'missAim', cs.fails(5));
end

% ------------------------------------------------------------------------
function rows = ablation_rows(cr, idx)
    rows = cell(1, numel(idx));
    for i = 1:numel(idx)
        m = cr.methods(idx(i));
        rows{i} = struct('variant', m.name, ...
                         'catchRate_pct', 100 * arrayfun(@(x) x.catchRate, m.cond), ...
                         'missTooSlow', arrayfun(@(x) x.fails(4), m.cond), ...
                         'missAim', arrayfun(@(x) x.fails(5), m.cond), ...
                         'missUnreachable', arrayfun(@(x) x.fails(2), m.cond));
    end
    rows = [rows{:}];
end
