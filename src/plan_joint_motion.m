function [Tused, feasible, Treq] = plan_joint_motion(q0, q1, vLim, aLim, Tavail)
%PLAN_JOINT_MOTION Minimum-jerk (quintic) point-to-point joint motion,
%   time-scaled so no joint exceeds its velocity/acceleration limit.
%
%   [Tused, feasible, Treq] = plan_joint_motion(q0, q1, vLim, aLim, Tavail)
%
%   q0, q1  - 1xN start/end joint angles (rad)
%   vLim    - 1xN per-joint velocity limit (rad/s)
%   aLim    - 1xN per-joint acceleration limit (rad/s^2)
%   Tavail  - the time actually available for this move (s) — e.g. the
%             window between "arm starts reacting" and "ball reaches
%             the catch plane"
%
%   Tused    - the duration to actually use for quintic_eval(). This is
%              Tavail if the move is feasible in that time, otherwise the
%              minimum physically-achievable duration (which will be
%              LONGER than Tavail — i.e. the arm would arrive late).
%   feasible - true if Tavail is enough to respect every joint's limits.
%   Treq     - the minimum duration needed to respect every joint's
%              limits, regardless of Tavail (useful for diagnostics).
%
%   A quintic (minimum-jerk) profile has zero velocity/acceleration at
%   both endpoints and, for a move of distance d over duration T:
%     peak velocity     = (15/8)  * |d| / T
%     peak acceleration = (10/sqrt(3)) * |d| / T^2
%   Solving each for the minimum T that keeps peak <= the limit, and
%   taking the worst case across all joints, gives the minimum feasible
%   duration for the whole arm moving together.

    d = q1 - q0;

    TvPerJoint = (15/8) * abs(d) ./ vLim;
    TaPerJoint = sqrt((10/sqrt(3)) * abs(d) ./ aLim);

    Treq = max([TvPerJoint, TaPerJoint]);

    if Treq <= Tavail
        feasible = true;
        Tused = Tavail;
    else
        feasible = false;
        Tused = Treq;
    end
end
