function [vLim, aLim] = ur5e_joint_limits()
%UR5E_JOINT_LIMITS Nominal per-joint velocity/acceleration limits for the UR5e.
%   [vLim, aLim] = ur5e_joint_limits()
%
%   vLim - 1x6 max joint velocity (rad/s): joints 1-3 (shoulder/elbow)
%          ~180 deg/s, joints 4-6 (wrist) ~360 deg/s, per UR5e datasheet.
%   aLim - 1x6 max joint acceleration (rad/s^2). UR5e does not publish an
%          official per-joint accel limit, so this uses a commonly-used
%          engineering estimate (~4x the velocity limit, a typical
%          trapezoidal-profile ratio). Tighten this if your course wants
%          a more conservative/realistic number.

    degToRad = pi / 180;

    vLim = [180 180 180 360 360 360] * degToRad;  % rad/s
    aLim = 4 * vLim;                               % rad/s^2 (estimate)
end
