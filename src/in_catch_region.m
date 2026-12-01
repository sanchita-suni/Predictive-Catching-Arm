function ok = in_catch_region(P, ws, cand)
%IN_CATCH_REGION Which points are acceptable catch points?
%   ok = in_catch_region(P, ws, cand)
%
%   P    - Mx3 points (m)
%   ws   - from ur5e_workspace (shoulderOffset)
%   cand - s.cand from catch_settings (reach, xMin, zMin)
%
%   A point qualifies if it is within cand.reach of the shoulder (a margin
%   inside the UR5e's 0.85 m reach), at least cand.xMin in front of the
%   base, and at least cand.zMin above the floor.

    d  = vecnorm(P - ws.shoulderOffset(:)', 2, 2);
    ok = d <= cand.reach & P(:, 1) >= cand.xMin & P(:, 3) >= cand.zMin;
end
