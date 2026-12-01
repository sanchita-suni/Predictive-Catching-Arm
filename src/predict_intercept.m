function [tCatch, posCatch, model] = predict_intercept(tObs, posObs, g, catchPlaneX)
%PREDICT_INTERCEPT Fit a projectile model to a handful of early, noisy
%   observations of the ball, then predict where/when it crosses a
%   fixed catch plane (x = catchPlaneX) in front of the robot base.
%
%   This mimics a camera-based trajectory estimator: in a real system
%   these samples would come from vision; here they are the first few
%   points of the true trajectory plus noise.
%
%   tObs       - Nx1 (or 1xN) observation times (s)
%   posObs     - Nx3 observed [x y z] positions (m)
%   g          - 1x3 gravity vector, e.g. [0 0 -9.81]
%   catchPlaneX - scalar, the x-coordinate of the catch plane (m)
%
%   tCatch   - predicted time at which the ball crosses the catch plane
%   posCatch - predicted [x y z] position at that time
%   model    - struct with fitted x0,vx,y0,vy,z0,vz for inspection/debug,
%              plus .type/.t0/.p0/.v0/.k so ball_model_position can use it
%
%   See predict_intercept_drag.m for the version that also fits air drag.

    tObs = tObs(:);
    gz = g(3);

    % x(t) and y(t) are linear (no horizontal acceleration)
    px = polyfit(tObs, posObs(:, 1), 1);   % [vx, x0]
    py = polyfit(tObs, posObs(:, 2), 1);   % [vy, y0]

    % z(t) = z0 + vz*t + 0.5*gz*t^2  -> remove the known gravity term,
    % then fit the remaining linear part for z0, vz
    zAdj = posObs(:, 3) - 0.5 * gz * tObs.^2;
    pz = polyfit(tObs, zAdj, 1);           % [vz, z0]

    model.vx = px(1); model.x0 = px(2);
    model.vy = py(1); model.y0 = py(2);
    model.vz = pz(1); model.z0 = pz(2);

    % Same model in the common form used by ball_model_position.m
    model.type = 'ballistic';
    model.t0   = 0;
    model.p0   = [model.x0, model.y0, model.z0];
    model.v0   = [model.vx, model.vy, model.vz];
    model.k    = 0;

    % Solve x0 + vx*t = catchPlaneX for t
    tCatch = (catchPlaneX - model.x0) / model.vx;

    yCatch = model.y0 + model.vy * tCatch;
    zCatch = model.z0 + model.vz * tCatch + 0.5 * gz * tCatch^2;

    posCatch = [catchPlaneX, yCatch, zCatch];
end
