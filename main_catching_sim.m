%% Robotic Catching Arm — one full run with animation
% A UR5e catching a thrown ball: noisy observation of the throw, trajectory
% prediction, intercept selection, inverse kinematics, joint-limit-aware
% motion planning, and a mid-flight correction. Prints the decision log and
% animates the run.
%
% Edit the parameters below. METHOD = 'new' runs the improved pipeline
% (time-optimal intercept, state-continuous replanning, drag-aware fit);
% 'baseline' runs the original one (fixed catch plane, rest-to-rest
% replanning, drag-free fit) for comparison.
%
% The logic lives in src/ (simulate_catch.m is the decision chain; see the
% README for the pipeline). This script only sets up one scenario.
%
% Coordinates: x = distance from the robot base (the ball flies toward -x),
% y = lateral, z = up.
%
% Requires: Robotics System Toolbox.

clear; clc; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), 'src'));

p = struct();
p.method        = 'new';                       % 'new' or 'baseline'
p.p0            = [3.0, 0.4, 1.4];             % ball start position (m)
p.v0            = [-2.5, -0.25, 4.3];          % ball start velocity (m/s)
p.dragK         = 0.0;                         % 0 = no drag, 0.0194 = tennis ball
p.readyVals     = [0, -pi/2, 0, -pi/2, 0, 0];  % upright "ready" pose (rad)
p.noiseSeed     = 1;                           % reproducible observation noise
p.playbackSpeed = 1;                           % 1 = real time (plus render cost)

f  = figure('Name', 'Robotic Catching Arm Simulation', 'Color', 'w', 'Position', [80 80 1000 650]);
ax = axes('Parent', f);
lines = run_catch_simulation(p, ax);
fprintf('%s\n', lines{:});
