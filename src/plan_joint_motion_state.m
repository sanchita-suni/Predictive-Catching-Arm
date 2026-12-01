function [Tused, feasible, Treq, C] = plan_joint_motion_state(q0, qd0, qdd0, q1, vLim, aLim, Tavail, nSamples)
%PLAN_JOINT_MOTION_STATE Limit-checked quintic move from a moving start.
%   [Tused, feasible, Treq, C] = plan_joint_motion_state(q0, qd0, qdd0, q1, vLim, aLim, Tavail)
%   [...] = plan_joint_motion_state(..., nSamples)
%
%   Same contract as plan_joint_motion.m, but the move starts from the
%   arm's ACTUAL state (position, velocity, acceleration) instead of from
%   rest, and ends at q1 with zero velocity and acceleration.
%
%   q0, qd0, qdd0 - 1xN start position / velocity / acceleration
%   q1            - 1xN end position
%   vLim, aLim    - 1xN velocity / acceleration limits
%   Tavail        - time available for the move (s)
%   nSamples      - points used for the limit check (default 200)
%
%   Tused    - duration to execute: Tavail if feasible, otherwise Treq
%              (the arm arrives late)
%   feasible - true if a move of length Tavail respects every limit
%   Treq     - minimum feasible duration (s), found by bisection; Inf if
%              the start state already violates a limit
%   C        - 6xN quintic coefficients for the move of length Tused
%
%   WHY SAMPLING AND BISECTION
%   For a rest-to-rest quintic the peak velocity and acceleration have
%   closed forms (see plan_joint_motion.m). With a nonzero start velocity
%   or acceleration they don't: the peaks move around and can sit at the
%   start of the move. So feasibility is checked by sampling |q'| and |q''|
%   densely over the move, and the shortest feasible duration is found by
%   bisection. Longer moves never need more than the start state's own
%   velocity and acceleration, so a feasible upper bound always exists when
%   the start state itself is within limits.

    if nargin < 8 || isempty(nSamples), nSamples = 200; end

    tol = 1e-6;   % relative slack for round-off when a limit is hit exactly
    vMax = vLim(:)' * (1 + tol);
    aMax = aLim(:)' * (1 + tol);

    isOk = @(T) limits_ok(q0, qd0, qdd0, q1, T, vMax, aMax, nSamples);

    % Start state already outside the limits: nothing can fix that.
    startOk = all(abs(qd0(:)') <= vMax) && all(abs(qdd0(:)') <= aMax);

    feasible = startOk && Tavail > 0 && isOk(Tavail);

    needTreq = nargout >= 3 || ~feasible;
    Treq = NaN;
    if needTreq
        if ~startOk
            Treq = Inf;
        else
            Treq = min_duration(isOk, Tavail);
        end
    end

    if feasible
        Tused = Tavail;
    elseif isfinite(Treq)
        Tused = Treq;
    else
        % Should not happen for a physical start state; fall back to a long,
        % gentle move so callers still get a usable trajectory.
        Tused = max(Tavail, 5);
    end

    if nargout >= 4
        C = quintic_coeffs(q0, qd0, qdd0, q1, Tused);
    end
end

% ------------------------------------------------------------------------
function ok = limits_ok(q0, qd0, qdd0, q1, T, vMax, aMax, nSamples)
    if ~(T > 0), ok = false; return; end
    C = quintic_coeffs(q0, qd0, qdd0, q1, T);
    t = linspace(0, T, nSamples)';
    [~, qd, qdd] = quintic_eval_state(C, T, t);
    ok = all(all(abs(qd) <= vMax)) && all(all(abs(qdd) <= aMax));
end

% ------------------------------------------------------------------------
function Treq = min_duration(isOk, Tguess)
% Bracket, then bisect to 1 ms.
    hi = max(Tguess, 0.05);
    if ~(hi > 0) || ~isfinite(hi), hi = 0.5; end
    nDouble = 0;
    while ~isOk(hi)
        hi = 2 * hi;
        nDouble = nDouble + 1;
        if nDouble > 12            % > 200 s: treat as impossible
            Treq = Inf;
            return;
        end
    end
    % lo is known infeasible: 0 if the first guess already worked, otherwise
    % the last doubling step that failed.
    lo = (nDouble > 0) * hi / 2;
    while hi - lo > 1e-3
        mid = 0.5 * (lo + hi);
        if isOk(mid)
            hi = mid;
        else
            lo = mid;
        end
    end
    Treq = hi;
end
