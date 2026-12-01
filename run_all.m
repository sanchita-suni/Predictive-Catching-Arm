%% RUN_ALL — verification and results driver
% Runs the whole project end to end and writes everything to
% run_all_log.txt, every figure to figures/, and the headline numbers to
% results.json. Every number in the README comes from this one run.
%
%   matlab -batch "run_all"        (from the repo root)
%
% Stage 0  lints every .m file with MATLAB's code analyser
% Stage 1  self-tests of the planners and predictors
% Stage 2  prediction accuracy (Monte Carlo, drag-free vs drag-aware fit)
% Stage 3  end-to-end catch rate, seed 2 (the original study's throws):
%          original vs new, plus cumulative and leave-one-out ablations
% Stage 4  the same on a second seed (7), to check the gain is not
%          specific to one set of throws
% Stage 5  how the correction time was chosen (validation seed 101)
% Stage 6  full animated runs, drag OFF and ON
% Stage 7  results.json
% Each stage is wrapped in try/catch so one failure does not hide the
% results of the others. Runtime is roughly 15-20 minutes.

clear; clc; close all;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cd(here);
addpath(fullfile(here, 'src'), fullfile(here, 'analysis'));
figDir = project_root('figures');
use_light_theme();     % saved figures stay white even if the OS is in dark mode

logFile = fullfile(here, 'run_all_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile);
diary on;
tAll = tic;

fprintf('================================================================\n');
fprintf(' PREDICTIVE CATCHING ARM — full verification run\n');
fprintf(' %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
fprintf(' MATLAB %s\n', version);
fprintf('================================================================\n\n');

nFailedStages = 0;
mcResults = []; cr2 = []; cr7 = []; tuneT = [];

%% Stage 0 — static code analysis on every file
fprintf('--- STAGE 0: code analysis ---\n');
files = [dir(fullfile(here, '*.m')); dir(fullfile(here, 'src', '*.m')); dir(fullfile(here, 'analysis', '*.m'))];
nErr = 0;
for i = 1:numel(files)
    msgs = checkcode(fullfile(files(i).folder, files(i).name), '-id');
    hard = {};
    for k = 1:numel(msgs)
        % Keep real errors; ignore pure style suggestions.
        m = lower(msgs(k).message);
        if contains(m, 'parse error') || contains(m, 'invalid') || contains(m, 'unbalanced') || ...
           contains(m, 'incorrect use') || contains(m, 'not enough') || contains(m, 'undefined')
            hard{end+1} = sprintf('      line %d: %s', msgs(k).line, msgs(k).message); %#ok<SAGROW>
        end
    end
    rel = strrep(fullfile(files(i).folder, files(i).name), [here filesep], '');
    if isempty(hard)
        fprintf('  OK    %s  (%d style note(s))\n', rel, numel(msgs));
    else
        nErr = nErr + numel(hard);
        fprintf('  ERROR %s\n', rel);
        for k = 1:numel(hard), fprintf('%s\n', hard{k}); end
    end
end
fprintf('\nStage 0 result: %d hard problem(s) found.\n\n', nErr);
if nErr > 0, nFailedStages = nFailedStages + 1; end

%% Stage 1 — self-tests
fprintf('--- STAGE 1: self-tests ---\n');
try
    nFail = self_test();
    if nFail > 0
        error('run_all:selfTest', '%d self-test(s) failed.', nFail);
    end
    fprintf('STAGE 1 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 1', ME);
end

%% Stage 2 — prediction accuracy (no toolbox needed)
fprintf('--- STAGE 2: monte_carlo_accuracy ---\n');
try
    mcResults = monte_carlo_accuracy(3000, true);
    saveFig(gcf, 'fig_prediction_accuracy', figDir);
    fprintf('STAGE 2 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 2', ME);
end

%% Stage 3 — end-to-end catch rate on the original study's throws
fprintf('--- STAGE 3: evaluate_catch_rate, seed 2 ---\n');
try
    cr2 = evaluate_catch_rate(60, true, 2);
    saveFig(gcf, 'fig_catch_rate', figDir);
    fprintf('STAGE 3 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 3', ME);
end

%% Stage 4 — second seed
fprintf('--- STAGE 4: evaluate_catch_rate, seed 7 ---\n');
try
    cr7 = evaluate_catch_rate(60, false, 7, struct('ablation', false));
    fprintf('STAGE 4 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 4', ME);
end

%% Stage 5 — how the correction time was chosen (validation throws only)
fprintf('--- STAGE 5: tune_correction_timing, validation seed 101 ---\n');
try
    tuneT = tune_correction_timing(60, 101, true);
    fprintf('STAGE 5 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 5', ME);
end

%% Stage 6 — one full animated run, drag OFF then ON
% Runs the GUI's pipeline headlessly in a FRESH figure per run, which is
% closed and flushed before the next one starts (see catch_scene_init.m
% for the axes-handle crash this used to hit on the drag-on run).
fprintf('--- STAGE 6: full pipeline animation ---\n');
for dragK = [0, 0.0194]
    if dragK == 0, label = 'drag OFF'; else, label = 'drag ON'; end
    fprintf('\n  >>> %s (dragK = %.4f) <<<\n', label, dragK);
    f = [];
    try
        p = struct();
        p.method        = 'new';
        p.playbackSpeed = Inf;            % no pauses; we only need it to complete
        p.readyVals     = [0, -pi/2, 0, -pi/2, 0, 0];
        p.p0            = [3.0, 0.4, 1.4];
        p.v0            = [-2.5, -0.25, 4.3];
        p.dragK         = dragK;
        p.noiseSeed     = 1;

        f = figure('Name', sprintf('Catch run — %s', label), 'Color', 'w', ...
                   'Position', [80 80 1000 650]);
        axq = axes('Parent', f);
        lines = run_catch_simulation(p, axq);
        for k = 1:numel(lines)
            fprintf('    %s\n', lines{k});
        end
        if ~isgraphics(axq)
            error('run_all:axesLost', 'Animation axes was deleted during the run.');
        end
        saveFig(f, sprintf('fig_run_drag%d', dragK > 0), figDir);
        fprintf('  STAGE 6 (%s) PASSED\n', label);
    catch ME
        nFailedStages = nFailedStages + 1;
        reportError(sprintf('STAGE 6 (%s)', label), ME);
    end
    if ~isempty(f) && isgraphics(f), close(f); end
    drawnow;                              % let the closed figure finish tearing down
end
fprintf('\n');

%% Stage 7 — machine-readable results
fprintf('--- STAGE 7: results.json ---\n');
try
    write_results_json(fullfile(here, 'results.json'), mcResults, cr2, cr7, tuneT);
    fprintf('  written: results.json\n');
    fprintf('STAGE 7 PASSED\n\n');
catch ME
    nFailedStages = nFailedStages + 1;
    reportError('STAGE 7', ME);
end

fprintf('================================================================\n');
fprintf(' RUN COMPLETE in %.1f min — %d stage(s) failed — log: run_all_log.txt\n', ...
        toc(tAll) / 60, nFailedStages);
fprintf('================================================================\n');
diary off;

%% ----------------------------------------------------------------------
function saveFig(f, name, folder)
    try
        saveas(f, fullfile(folder, [name '.png']));
        fprintf('  (figure saved: figures/%s.png)\n', name);
    catch
        fprintf('  (could not save figure %s)\n', name);
    end
end

function reportError(stage, ME)
    fprintf('\n  *** %s FAILED ***\n', stage);
    fprintf('  identifier: %s\n', ME.identifier);
    fprintf('  message   : %s\n', ME.message);
    for s = 1:numel(ME.stack)
        fprintf('    at %s (line %d)\n', ME.stack(s).name, ME.stack(s).line);
    end
    fprintf('\n');
end
