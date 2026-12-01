%STARTUP Put the project folders on the MATLAB path.
%   MATLAB runs this automatically when it is started from the repo root.
%   You can also run it by hand (>> startup) after changing into the repo.
%   run_all.m, export_animation.m, main_catching_sim.m and
%   catching_arm_gui.m call it themselves, so they work either way.

repoRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(repoRoot, 'src'), fullfile(repoRoot, 'analysis'));
clear repoRoot
