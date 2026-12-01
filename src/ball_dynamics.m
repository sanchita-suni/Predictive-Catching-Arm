function [t, pos, vel] = ball_dynamics(p0, v0, g, tspan, dragK)
%BALL_DYNAMICS Projectile motion with optional quadratic air drag.
%   [t, pos, vel] = ball_dynamics(p0, v0, g, tspan, dragK)
%
%   Integrates the equation of motion
%
%       a(v) = g - dragK * |v| * v
%
%   where the drag term is the standard quadratic (high-Reynolds) model
%   with the mass divided out:
%
%       dragK = 0.5 * rho * Cd * A / m        [1/m]
%
%   For a tennis-ball-sized sphere — radius 35 mm, mass 57 g, Cd = 0.47
%   (sphere), rho = 1.225 kg/m^3 (sea-level air) — this works out to
%   dragK ~= 0.0194 1/m. At 5 m/s that is a deceleration of about
%   0.49 m/s^2, i.e. ~5% of gravity: small per instant, but it
%   accumulates into a systematic (not random) error over a full flight.
%
%   p0    - 1x3 initial position [x y z] (m)
%   v0    - 1x3 initial velocity [vx vy vz] (m/s)
%   g     - 1x3 gravity vector, e.g. [0 0 -9.81]
%   tspan - vector of time samples (s)
%   dragK - scalar drag coefficient (1/m). 0 or omitted = no drag.
%
%   t    - same as tspan
%   pos  - Nx3 position at each time sample
%   vel  - Nx3 velocity at each time sample
%
%   With dragK = 0 this returns the exact closed-form ballistic
%   solution (no integration error at all). With dragK > 0 it uses
%   fixed-step RK4 at the spacing of tspan; at the default 20 ms
%   sampling the RK4 result is within a micrometre of a 0.5 ms
%   reference integration over a 1.2 s flight, so the sampling rate is
%   not a meaningful source of error here.
%
%   WHY THIS MATTERS FOR THE PROJECT
%   predict_intercept.m deliberately keeps assuming *no* drag. When
%   dragK > 0, the estimator is therefore slightly wrong about the
%   physics, not merely noisy — which is exactly the situation a real
%   vision-based catcher is in (spin, drag and wind are never modelled
%   perfectly). See monte_carlo_accuracy.m for what that costs and how
%   much of it the mid-flight correction recovers.

    if nargin < 5 || isempty(dragK)
        dragK = 0;
    end

    t = tspan(:);
    n = numel(t);
    pos = zeros(n, 3);
    vel = zeros(n, 3);

    p0 = p0(:)';
    v0 = v0(:)';
    g  = g(:)';

    if dragK == 0
        % No drag: use the exact analytic solution.
        for i = 1:n
            pos(i, :) = p0 + v0 * t(i) + 0.5 * g * t(i)^2;
            vel(i, :) = v0 + g * t(i);
        end
        return;
    end

    % Drag present: integrate with RK4.
    pos(1, :) = p0;
    vel(1, :) = v0;

    for i = 2:n
        h = t(i) - t(i-1);
        p = pos(i-1, :);
        v = vel(i-1, :);

        k1v = g - dragK * norm(v) * v;                  k1p = v;
        v2  = v + (h/2) * k1v;
        k2v = g - dragK * norm(v2) * v2;                k2p = v2;
        v3  = v + (h/2) * k2v;
        k3v = g - dragK * norm(v3) * v3;                k3p = v3;
        v4  = v + h * k3v;
        k4v = g - dragK * norm(v4) * v4;                k4p = v4;

        vel(i, :) = v + (h/6) * (k1v + 2*k2v + 2*k3v + k4v);
        pos(i, :) = p + (h/6) * (k1p + 2*k2p + 2*k3p + k4p);
    end
end
