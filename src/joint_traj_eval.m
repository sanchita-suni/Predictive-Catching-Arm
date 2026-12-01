function [q, qd, qdd] = joint_traj_eval(traj, t)
%JOINT_TRAJ_EVAL Evaluate the arm's executed (piecewise quintic) trajectory.
%   [q, qd, qdd] = joint_traj_eval(traj, t)
%
%   traj - struct with fields
%            .qHome - 1xN pose the arm holds before the first segment
%            .segs  - struct array of segments with fields
%                       .tStart - absolute start time (s)
%                       .T      - duration (s)
%                       .C      - 6xN quintic coefficients
%   t    - absolute time (s), scalar
%
%   q, qd, qdd - 1xN joint position / velocity / acceleration at time t
%
%   A segment runs from its tStart until the next segment takes over (or
%   forever, holding its end pose). This one function is used by both the
%   catch-rate evaluation and the animation, so the two always see exactly
%   the same arm motion.

    N = numel(traj.qHome);
    if isempty(traj.segs) || t < traj.segs(1).tStart
        q = traj.qHome;  qd = zeros(1, N);  qdd = zeros(1, N);
        return;
    end

    k = find([traj.segs.tStart] <= t, 1, 'last');
    seg = traj.segs(k);
    [q, qd, qdd] = quintic_eval_state(seg.C, seg.T, t - seg.tStart);
end
