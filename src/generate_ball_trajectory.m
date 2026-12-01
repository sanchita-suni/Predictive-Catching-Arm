function [t, pos, vel] = generate_ball_trajectory(p0, v0, g, tspan, dragK)
%GENERATE_BALL_TRAJECTORY Projectile motion, optionally with air drag.
%   [t, pos, vel] = generate_ball_trajectory(p0, v0, g, tspan)
%   [t, pos, vel] = generate_ball_trajectory(p0, v0, g, tspan, dragK)
%
%   p0    - 1x3 initial position [x y z] (m)
%   v0    - 1x3 initial velocity [vx vy vz] (m/s)
%   g     - 1x3 gravity vector, e.g. [0 0 -9.81]
%   tspan - vector of time samples (s)
%   dragK - OPTIONAL scalar quadratic drag coefficient (1/m). Omitted
%           or 0 gives pure constant-gravity projectile motion, exactly
%           as before.
%
%   t    - same as tspan
%   pos  - Nx3 position at each time sample
%   vel  - Nx3 velocity at each time sample
%
%   This is a thin wrapper over ball_dynamics.m, kept so that existing
%   four-argument calls behave identically to the original version.

    if nargin < 5
        dragK = 0;
    end

    [t, pos, vel] = ball_dynamics(p0, v0, g, tspan, dragK);
end
