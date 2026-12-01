function s = catch_settings(method)
%CATCH_SETTINGS Every decision-making parameter of the catching pipeline.
%   s = catch_settings('new')       % all fixes on (default)
%   s = catch_settings('baseline')  % the original method, for comparison
%
%   One place for the parameters, so the evaluation, the animation, the
%   GUI and the video export all run exactly the same logic. Callers may
%   override any field afterwards (the ablation study does this).
%
%   THE THREE SWITCHES
%     s.intercept  'plane'       - aim where the ball crosses x = catchPlaneX
%                  'timeOptimal' - search along the predicted path for the
%                                  point with the most time to spare
%     s.replan     'restToRest'  - the correction move starts from rest,
%                                  ignoring the arm's velocity
%                  'stateContinuous' - it starts from the arm's actual
%                                  position, velocity and acceleration
%     s.predictor  'ballistic'   - drag-free projectile fit
%                  'drag'        - also fits the drag coefficient
%
%   FIXED PROBLEM PARAMETERS (not tuned; identical for both methods)
%     5 initial samples, 6 mm noise, 130 mm catch radius, UR5e limits.

    if nargin < 1 || isempty(method), method = 'new'; end

    s.method      = method;
    s.g           = [0 0 -9.81];
    s.nObs        = 5;        % samples in the first look
    s.noiseStd    = 0.006;    % m, per-axis observation noise
    s.catchRadius = 0.13;     % m
    s.ikWeights   = [0.1 0.1 0.1 1 1 1];
    s.ikTol       = 0.005;    % m, IK position residual accepted by the new search
                              % (the 'plane' method keeps the original exit-flag check)
    s.useCorrect  = true;     % run the mid-flight correction
    s.corrThresh  = 0.01;     % m, replan only if the estimate moved more than this
    s.catchPlaneX = 0.4;      % m, only used by intercept = 'plane'

    % --- Time-optimal intercept search (intercept = 'timeOptimal') -------
    s.cand.dt          = 0.02;  % s between candidate catch times (the sensor rate)
    s.cand.maxN        = 25;    % cap on candidates per search (runtime)
    s.cand.horizon     = 2.5;   % s, how far ahead to look
    s.cand.reach       = 0.80;  % m from the shoulder: 50 mm inside the UR5e's 0.85 m reach
    s.cand.zMin        = 0.15;  % m, minimum catch height (clear of the floor)
    s.cand.xMin        = 0.15;  % m, catch point must be in front of the base
    s.cand.slackMargin = 0.05;  % s, spare time required at the first decision

    % --- Drag-aware fit (predictor = 'drag') ------------------------------
    s.drag.k0       = 0.0194;   % 1/m, prior mean: tennis-ball-sized sphere
    s.drag.sigmaK   = 0.01;     % 1/m, prior std (light: roughly +/-50%)
    s.drag.sigmaObs = s.noiseStd;

    % --- State-continuous planner -----------------------------------------
    s.plan.nSamples = 200;      % points for the |qdot|, |qddot| limit check

    switch method
        case 'baseline'
            s.intercept = 'plane';
            s.replan    = 'restToRest';
            s.predictor = 'ballistic';
            s.corrFrac  = 0.8;   % as in the original study
        case 'new'
            s.intercept = 'timeOptimal';
            s.replan    = 'stateContinuous';
            s.predictor = 'drag';
            % Correct EARLIER than the original 80%. Chosen on validation
            % throws (seed 101), never on the reported seeds 2 and 7: see
            % analysis/tune_correction_timing.m. 0.2-0.4 were equally good
            % there; 0.3 is the middle of that plateau. At 0.8 the
            % correction is accurate but leaves ~0.2 s to act on it.
            s.corrFrac  = 0.3;
        otherwise
            error('catch_settings:unknownMethod', 'Unknown method "%s".', method);
    end
end
