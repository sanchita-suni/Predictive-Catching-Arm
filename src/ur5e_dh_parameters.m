function dhTable = ur5e_dh_parameters()
%UR5E_DH_PARAMETERS Standard Denavit-Hartenberg parameters for the UR5e.
%   dhTable = ur5e_dh_parameters()
%
%   Returns a 6x4 table, one row per joint, columns [a, alpha, d, theta0]:
%     a      - link length   (translation along x_i,   m)
%     alpha  - link twist    (rotation about x_i,       rad)
%     d      - link offset   (translation along z_{i-1}, m)
%     theta0 - joint angle OFFSET (rad); the actual joint angle used in
%              forward_kinematics_dh.m is theta0 + q_i, where q_i is the
%              i-th joint VARIABLE (what the slides call q_i / theta_i
%              for a revolute joint).
%
%   Convention matches the course slides exactly:
%     A_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)
%   i.e. "standard" (not modified) DH — rotate/translate about the
%   PREVIOUS frame's z-axis first, then translate/rotate into the new
%   x-axis.
%
%   These values are the UR5e's published kinematic parameters (the same
%   numbers that appear in Universal Robots' own URDF/xacro description).

    a      = [0,       -0.425,  -0.3922,  0,        0,        0     ];
    alpha  = [pi/2,      0,       0,       pi/2,    -pi/2,     0     ];
    d      = [0.1625,    0,       0,       0.1333,   0.0997,   0.0996];
    theta0 = [0,          0,       0,       0,        0,        0     ];

    dhTable = [a(:), alpha(:), d(:), theta0(:)];
end
