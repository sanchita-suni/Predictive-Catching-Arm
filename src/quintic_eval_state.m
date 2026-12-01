function [q, qd, qdd] = quintic_eval_state(C, T, t)
%QUINTIC_EVAL_STATE Position, velocity and acceleration on a quintic.
%   [q, qd, qdd] = quintic_eval_state(C, T, t)
%
%   C - 6xN coefficients from quintic_coeffs
%   T - duration of the move (s)
%   t - time(s) since the start of the move (s), scalar or vector
%
%   q, qd, qdd - numel(t) x N joint position / velocity / acceleration
%
%   Times are clamped to [0, T]. After T the arm holds the end pose with
%   zero velocity and acceleration, which matches a move that ends at rest
%   (the default in quintic_coeffs). Before 0 it holds the start position.

    t   = t(:);
    tau = min(max(t, 0), T);
    n   = numel(tau);

    P0 = [ones(n,1), tau, tau.^2, tau.^3, tau.^4, tau.^5];
    q  = P0 * C;

    if nargout > 1
        P1  = [zeros(n,1), ones(n,1), 2*tau, 3*tau.^2, 4*tau.^3, 5*tau.^4];
        qd  = P1 * C;
        P2  = [zeros(n,1), zeros(n,1), 2*ones(n,1), 6*tau, 12*tau.^2, 20*tau.^3];
        qdd = P2 * C;

        % Outside the move the arm is stationary at an end point.
        outside = (t > T) | (t < 0);
        qd(outside, :)  = 0;
        qdd(outside, :) = 0;
    end
end
