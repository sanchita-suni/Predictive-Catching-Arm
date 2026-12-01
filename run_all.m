%% RUN_ALL — verification and results driver
% Runs the whole deliverable end to end and writes everything to
% run_all_log.txt in this folder, plus a PNG of every figure in figures/.
%
% Stage 0 lints every .m file with MATLAB's own code analyser, so a
% syntax error is reported by name and line instead of just aborting.
% Stages 1-3 then actually execute the pipeline. Each stage is wrapped
% in try/catch so one failure does not hide the results of the others.

clear; clc; close all;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
cd(here);
addpath(fullfile(here, 'src'), fullfile(here, 'analysis'));
figDir = project_root('figures');

logFile = fullfile(here, 'run_all_log.txt');
if exist(logFile, 'file'), delete(logFile); end
diary(logFile);
diary on;

fprintf('================================================================\n');
fprintf(' PREDICTIVE CATCHING ARM — full verification run\n');
fprintf(' %s\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
fprintf(' MATLAB %s\n', version);
fprintf(' Folder: %s\n', here);
fprintf('================================================================\n\n');

%% Stage 0 — static code analysis on every file
fprintf('--- STAGE 0: code analysis ---\n');
files = [dir(fullfile(here, '*.m')); dir(fullfile(here, 'src', '*.m')); dir(fullfile(here, 'analysis', '*.m'))];
nErr = 0;
for i = 1:numel(files)
    if strcmp(files(i).name, 'run_all.m'), continue; end
    msgs = checkcode(fullfile(files(i).folder, files(i).name), '-id');
    hard = {};
    for k = 1:numel(msgs)
        % Keep real errors; ignore pure style suggestions.
        if ~isempty(strfind(lower(msgs(k).message), 'parse error')) || ...
           ~isempty(strfind(lower(msgs(k).message), 'invalid')) || ...
           ~isempty(strfind(lower(msgs(k).message), 'unbalanced')) || ...
           ~isempty(strfind(lower(msgs(k).message), 'incorrect use')) || ...
           ~isempty(strfind(lower(msgs(k).message), 'not enough')) || ...
           ~isempty(strfind(lower(msgs(k).message), 'undefined'))
            hard{end+1} = sprintf('      line %d: %s', msgs(k).line, msgs(k).message); %#ok<AGROW>
        end
    end
    if isempty(hard)
        fprintf('  OK    %s  (%d style note(s))\n', files(i).name, numel(msgs));
    else
        nErr = nErr + numel(hard);
        fprintf('  ERROR %s\n', files(i).name);
        for k = 1:numel(hard), fprintf('%s\n', hard{k}); end
    end
end
fprintf('\nStage 0 result: %d hard problem(s) found.\n\n', nErr);

%% Stage 1 — prediction accuracy Monte Carlo (no toolbox needed)
fprintf('--- STAGE 1: monte_carlo_accuracy ---\n');
try
    mcResults = monte_carlo_accuracy(3000, true); %#ok<NASGU>
    saveFig('fig_prediction_accuracy', figDir);
    fprintf('STAGE 1 PASSED\n\n');
catch ME
    reportError('STAGE 1', ME);
end

%% Stage 2 — end-to-end catch rate (needs Robotics System Toolbox)
fprintf('--- STAGE 2: evaluate_catch_rate ---\n');
try
    crResults = evaluate_catch_rate(60, true); %#ok<NASGU>
    saveFig('fig_catch_rate', figDir);
    fprintf('STAGE 2 PASSED\n\n');
catch ME
    reportError('STAGE 2', ME);
end

%% Stage 3 — one full animated run, drag OFF then ON
% Runs the GUI's pipeline headlessly (its own axes, no interaction) so
% the animation path and contact detection are exercised too.
fprintf('--- STAGE 3: full pipeline animation ---\n');
for dragK = [0, 0.0194]
    if dragK == 0
        label = 'drag OFF';
    else
        label = 'drag ON';
    end
    fprintf('\n  >>> %s (dragK = %.4f) <<<\n', label, dragK);
    try
        p = struct();
        p.playbackSpeed = 8;              % fast — we only need it to complete
        p.readyVals     = [0, -pi/2, 0, -pi/2, 0, 0];
        p.p0            = [3.0, 0.4, 1.4];
        p.v0            = [-2.5, -0.25, 4.3];
        p.catchPlaneX   = 0.4;
        p.noiseStd      = 0.006;
        p.catchRadius   = 0.13;
        p.nObs          = 5;
        p.dragK         = dragK;

        % Close everything first: the previous iteration's figure (and the
        % toolbox's own show() bookkeeping) can leave the axes handle this
        % loop creates in a stale state, which surfaced as
        % MATLAB:hg:axes:BadAxesHandle on the second pass.
        close all;
        f = figure('Name', sprintf('Catch run — %s', label), 'Color', 'w', ...
                   'Position', [80 80 900 650]);
        axq = axes('Parent', f); %#ok<LAXES>
        drawnow;
        lines = run_catch_simulation(p, axq);
        for k = 1:numel(lines)
            fprintf('    %s\n', lines{k});
        end
        saveFig(sprintf('fig_run_drag%d', dragK > 0), figDir);
        fprintf('  STAGE 3 (%s) PASSED\n', label);
    catch ME
        reportError(sprintf('STAGE 3 (%s)', label), ME);
    end
end

fprintf('\n================================================================\n');
fprintf(' RUN COMPLETE — log written to run_all_log.txt\n');
fprintf('================================================================\n');
diary off;

%% ----------------------------------------------------------------------
function saveFig(name, folder)
    f = gcf;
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
