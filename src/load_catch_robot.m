function ctx = load_catch_robot(readyVals)
%LOAD_CATCH_ROBOT UR5e model, limits and IK solver used by the pipeline.
%   ctx = load_catch_robot()
%   ctx = load_catch_robot(readyVals)
%
%   readyVals - 1x6 start ("ready") pose in rad. Default: the UR5e's
%               upright stance [0, -pi/2, 0, -pi/2, 0, 0].
%
%   ctx fields: robot, eeBody, homeConfig, homeVals, vLim, aLim, ws, ik,
%               robotRow (same robot, DataFormat 'row')
%
%   Requires: Robotics System Toolbox.

    if nargin < 1 || isempty(readyVals)
        readyVals = [0, -pi/2, 0, -pi/2, 0, 0];
    end

    try
        robot = loadrobot("universalUR5e", "Gravity", [0 0 -9.81]);
    catch
        warning('load_catch_robot:fallback', 'universalUR5e unavailable, falling back to universalUR5.');
        robot = loadrobot("universalUR5", "Gravity", [0 0 -9.81]);
    end

    homeConfig = homeConfiguration(robot);
    for k = 1:numel(homeConfig)
        homeConfig(k).JointPosition = readyVals(k);
    end

    ctx.robot      = robot;
    ctx.eeBody     = "tool0";
    ctx.homeConfig = homeConfig;
    ctx.homeVals   = [homeConfig.JointPosition];
    [ctx.vLim, ctx.aLim] = ur5e_joint_limits();
    ctx.ws         = ur5e_workspace();
    ctx.ik         = inverseKinematics('RigidBodyTree', robot);

    % Copy that takes plain joint vectors, for fast forward kinematics and
    % drawing (the IK above keeps the struct format of the original code).
    % Loading and copying a robot draws from the global random stream, so
    % the stream is restored afterwards: the original study's noise draws
    % then line up exactly (see evaluate_catch_rate.m).
    rngState = rng;
    ctx.robotRow = copy(robot);
    ctx.robotRow.DataFormat = 'row';
    rng(rngState);
end
