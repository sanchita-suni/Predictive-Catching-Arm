function wsInfo = ur5e_workspace()
%UR5E_WORKSPACE Approximate reachable workspace (RWS) of the UR5e.
%   wsInfo = ur5e_workspace()
%
%   Per the course slides: the Reachable Workspace (RWS) is the entire
%   set of points the end-effector can reach for SOME orientation; the
%   Dexterous Workspace (DWS) is the smaller subset reachable for EVERY
%   orientation, and is a subset of the RWS. This function approximates
%   the RWS as a sphere of radius maxReach centered at the shoulder
%   joint — a standard simplification. Actual reachability is further
%   limited by joint range limits and self-collision, neither of which
%   this simple spherical check models; it's a quick "is this point
%   even plausible" test, not a substitute for actually running IK.
%
%   wsInfo.shoulderOffset - 3x1 position of the shoulder joint relative
%                           to the robot base (the UR5e's first DH link
%                           offset, d1)
%   wsInfo.maxReach       - scalar (m), the UR5e's published maximum
%                           reach radius

    dh = ur5e_dh_parameters();
    wsInfo.shoulderOffset = [0; 0; dh(1, 3)]; % d1
    wsInfo.maxReach = 0.850; % m, UR5e published max reach
end
