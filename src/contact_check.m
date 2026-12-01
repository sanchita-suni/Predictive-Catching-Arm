function c = contact_check(traj, ctx, s, tFull, posFull)
%CONTACT_CHECK Does the ball actually touch the cup on the executed motion?
%   c = contact_check(traj, ctx, s, tFull, posFull)
%
%   Walks along the arm's executed trajectory (joint_traj_eval) and the
%   ball's true path every 5 ms, computes the tool position with forward
%   kinematics, and reports the first instant the ball comes within
%   s.catchRadius of it. This is the physical check the animation shows;
%   the animation reads its result from here instead of re-deciding, so
%   the picture and the numbers always agree.
%
%   c fields: caught (logical), t (first contact time, NaN if none),
%             minDist (closest approach, m), tMin (when)
%
%   The headline catch rate uses the decision-level score in
%   simulate_catch (on time AND aimed within the radius); this contact
%   check is reported alongside it as a cross-check.

    tEnd = tFull(end);
    iG = find(posFull(:, 3) <= 0, 1, 'first');      % ball reaches the floor
    if ~isempty(iG), tEnd = tFull(iG); end

    tq = (tFull(1) : 0.005 : tEnd)';
    B  = true_position_at(tFull, posFull, tq);

    % Only bother near the arm.
    near = vecnorm(B - ctx.ws.shoulderOffset(:)', 2, 2) <= ctx.ws.maxReach + s.catchRadius + 0.2;

    c = struct('caught', false, 't', NaN, 'minDist', Inf, 'tMin', NaN);
    for i = find(near)'
        q  = joint_traj_eval(traj, tq(i));
        T  = getTransform(ctx.robotRow, q, ctx.eeBody);
        d  = norm(B(i, :) - T(1:3, 4)');
        if d < c.minDist
            c.minDist = d;
            c.tMin    = tq(i);
        end
        if d <= s.catchRadius
            c.caught = true;
            c.t      = tq(i);
            return;
        end
    end
end
