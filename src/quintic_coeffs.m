function C = quintic_coeffs(q0, qd0, qdd0, q1, T, qd1, qdd1)
%QUINTIC_COEFFS Quintic joint trajectory from a general start state.
%   C = quintic_coeffs(q0, qd0, qdd0, q1, T)
%   C = quintic_coeffs(q0, qd0, qdd0, q1, T, qd1, qdd1)
%
%   Solves, for every joint, the 6x6 boundary-value system for
%       q(t) = c0 + c1 t + c2 t^2 + c3 t^3 + c4 t^4 + c5 t^5,  0 <= t <= T
%   with
%       q(0) = q0,  q'(0) = qd0,  q''(0) = qdd0     (where the arm IS)
%       q(T) = q1,  q'(T) = qd1,  q''(T) = qdd1     (where it must be)
%   The end velocity and acceleration default to zero, i.e. the arm comes
%   to rest at the catch pose.
%
%   q0, qd0, qdd0, q1 - 1xN joint position / velocity / acceleration
%   T                 - duration of the move (s), > 0
%   qd1, qdd1         - optional 1xN end velocity / acceleration
%
%   C - 6xN coefficients, row i+1 holds c_i for every joint. Evaluate with
%       quintic_eval_state(C, T, t).
%
%   With qd0 = qdd0 = 0 this reproduces the classic minimum-jerk profile
%   used by quintic_eval.m and plan_joint_motion.m. The general start
%   state is what lets a mid-flight correction begin from the arm's actual
%   velocity and acceleration instead of pretending it is standing still.

    N = numel(q0);
    if nargin < 6 || isempty(qd1),  qd1  = zeros(1, N); end
    if nargin < 7 || isempty(qdd1), qdd1 = zeros(1, N); end
    if ~(T > 0)
        error('quintic_coeffs:badDuration', 'Duration T must be positive (got %g).', T);
    end

    % The 6x6 boundary system is solved in normalised time tau = t/T, where
    % its matrix is the same for every T (rows: q(0), q'(0), q''(0), q(1),
    % q'(1), q''(1)). Solving it directly in t becomes badly conditioned
    % for short moves (T^5 terms), which the bisection in
    % plan_joint_motion_state does try. Velocities and accelerations are
    % scaled into tau units (x T and x T^2), and the solution is scaled
    % back: c_i = a_i / T^i. All joints share the matrix, so one backslash
    % solves the N right-hand sides together, which is the same as solving
    % joint by joint.
    M = [1  0  0  0   0   0;
         0  1  0  0   0   0;
         0  0  2  0   0   0;
         1  1  1  1   1   1;
         0  1  2  3   4   5;
         0  0  2  6  12  20];

    B = [q0(:)'; T*qd0(:)'; T^2*qdd0(:)'; q1(:)'; T*qd1(:)'; T^2*qdd1(:)'];
    A = M \ B;
    C = A ./ (T .^ (0:5)');
end
