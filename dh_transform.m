function A = dh_transform(a, alpha, d, theta)
%DH_TRANSFORM Single-link Denavit-Hartenberg homogeneous transformation.
%   A = dh_transform(a, alpha, d, theta)
%
%   Builds A_i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha),
%   the standard DH convention used in the course slides (link length a,
%   link twist alpha, link offset d, joint angle theta).
%
%   a, alpha, d, theta - scalars (angles in radians, lengths in meters)
%   A - 4x4 homogeneous transformation matrix, frame {i-1} -> frame {i}

    Rz = [cos(theta) -sin(theta) 0 0;
          sin(theta)  cos(theta) 0 0;
          0           0          1 0;
          0           0          0 1];

    Tz = [1 0 0 0;
          0 1 0 0;
          0 0 1 d;
          0 0 0 1];

    Tx = [1 0 0 a;
          0 1 0 0;
          0 0 1 0;
          0 0 0 1];

    Rx = [1 0           0          0;
          0 cos(alpha) -sin(alpha) 0;
          0 sin(alpha)  cos(alpha) 0;
          0 0           0          1];

    A = Rz * Tz * Tx * Rx;
end
