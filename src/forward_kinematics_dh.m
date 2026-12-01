function [T, Ai] = forward_kinematics_dh(q, dhTable)
%FORWARD_KINEMATICS_DH End-effector pose via the Denavit-Hartenberg chain.
%   [T, Ai] = forward_kinematics_dh(q, dhTable)
%
%   Implements forward kinematics the way the course slides derive it:
%   the end-effector pose is the product of each link's DH transform,
%       T = A_1 * A_2 * ... * A_n
%   where A_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)
%   and theta_i = dhTable(i,4) + q(i)  (offset + joint variable).
%
%   q       - 1xN joint variables (rad) — the slides' q_1 ... q_n
%   dhTable - Nx4 [a, alpha, d, theta0] table, e.g. from ur5e_dh_parameters()
%
%   T  - 4x4 homogeneous transform, base frame {0} -> final frame {N}
%   Ai - 1xN cell array of each individual link transform (for inspection)

    n = size(dhTable, 1);
    Ai = cell(1, n);
    T = eye(4);

    for i = 1:n
        a      = dhTable(i, 1);
        alpha  = dhTable(i, 2);
        d      = dhTable(i, 3);
        theta  = dhTable(i, 4) + q(i);

        Ai{i} = dh_transform(a, alpha, d, theta);
        T = T * Ai{i};
    end
end
