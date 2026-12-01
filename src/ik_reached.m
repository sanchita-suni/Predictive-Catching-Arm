function ok = ik_reached(ctx, info, q, target, tol)
%IK_REACHED Did inverse kinematics actually put the tool on the target?
%   ok = ik_reached(ctx, info, q, target, tol)
%
%   The toolbox solver returns a POSITIVE exit flag even when it stops on
%   its iteration limit with the tool still away from the target, so
%   "ExitFlag <= 0" alone never detects a failure (the original study's
%   IK-failure count was always 0 for this reason). This also checks the
%   position residual with forward kinematics.
%
%   info   - solution info from the inverseKinematics call
%   q      - 1x6 joint solution
%   target - 1x3 target position (m)
%   tol    - allowed position error (m)

    if info.ExitFlag <= 0
        ok = false;
        return;
    end
    T  = getTransform(ctx.robotRow, q, ctx.eeBody);
    ok = norm(T(1:3, 4)' - target(:)') <= tol;
end
