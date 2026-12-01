function posQ = true_position_at(t, pos, tq)
%TRUE_POSITION_AT Ball's true position at arbitrary times.
%   posQ = true_position_at(t, pos, tq)
%
%   t   - Nx1 sample times of the simulated (true) trajectory (s)
%   pos - Nx3 sampled true positions (m)
%   tq  - query time(s) (s)
%
%   posQ - numel(tq) x 3 true positions, NaN outside [t(1), t(end)]
%
%   Ground truth for the time-optimal intercept. The arm commits to a
%   catch TIME as well as a place, so a catch is scored against where the
%   ball really is at that time, not against where it crosses a plane.
%   Interpolates the 20 ms simulator samples with a cubic spline; for these
%   smooth trajectories that is accurate to well under a micrometre.

    t  = t(:);
    tq = tq(:);
    posQ = interp1(t, pos, tq, 'spline');
    outside = tq < t(1) | tq > t(end);
    posQ(outside, :) = NaN;
end
