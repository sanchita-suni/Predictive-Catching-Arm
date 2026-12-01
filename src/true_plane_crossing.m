function [tCross, posCross] = true_plane_crossing(t, pos, planeX)
%TRUE_PLANE_CROSSING Where/when a sampled trajectory crosses x = planeX.
%   [tCross, posCross] = true_plane_crossing(t, pos, planeX)
%
%   t      - Nx1 sample times (s)
%   pos    - Nx3 sampled positions (m)
%   planeX - scalar x-coordinate of the plane (m)
%
%   tCross   - time of the first crossing (s), NaN if it never crosses
%   posCross - 1x3 position at that instant (m), NaN(1,3) if no crossing
%
%   The crossing is found by linear interpolation between the two
%   samples that straddle the plane. For the no-drag case this agrees
%   with the closed-form answer (x(t) is exactly linear in t, so the
%   interpolation is exact). For the drag case there is no closed form,
%   which is precisely why this helper exists: with drag,
%   (planeX - x0)/vx is NOT the true crossing time, and using it would
%   silently score the predictor against the wrong ground truth.

    t   = t(:);
    x   = pos(:, 1);
    n   = numel(t);

    tCross   = NaN;
    posCross = NaN(1, 3);

    % Direction of travel through the plane is inferred from the data,
    % so this works whether the ball flies toward -x or +x.
    for i = 2:n
        if (x(i-1) - planeX) * (x(i) - planeX) <= 0 && x(i-1) ~= x(i)
            f = (x(i-1) - planeX) / (x(i-1) - x(i));   % 0..1 between samples
            tCross   = t(i-1) + f * (t(i) - t(i-1));
            posCross = pos(i-1, :) + f * (pos(i, :) - pos(i-1, :));
            return;
        end
    end
end
