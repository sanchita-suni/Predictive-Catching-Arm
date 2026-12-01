function q = quintic_eval(q0, q1, T, t)
%QUINTIC_EVAL Position along a minimum-jerk (quintic) joint trajectory.
%   q = quintic_eval(q0, q1, T, t)
%
%   q0, q1 - 1xN start/end joint angles (rad)
%   T      - trajectory duration (s), from plan_joint_motion
%   t      - time since the start of this move (s); scalar. Values
%            outside [0, T] are clamped, so it's safe to call this with
%            t < 0 (returns q0) or t > T (returns q1).
%
%   q - 1xN joint angles at time t

    tau = min(max(t / T, 0), 1);
    s = 10 * tau^3 - 15 * tau^4 + 6 * tau^5; % quintic smoothstep, 0->1

    q = q0 + s * (q1 - q0);
end
