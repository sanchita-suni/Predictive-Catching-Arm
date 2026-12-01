function P = ball_model_position(model, t, g)
%BALL_MODEL_POSITION Predicted ball position p(t) from a fitted model.
%   P = ball_model_position(model, t, g)
%
%   model - from fit_ball_model / predict_intercept / fit_drag_model,
%           with fields .type ('ballistic' or 'drag'), .t0, .p0, .v0, .k
%   t     - vector of absolute times (s), t >= model.t0
%   g     - 1x3 gravity
%
%   P - numel(t) x 3 predicted positions (m)
%
%   Ballistic models use the closed form. Drag models are integrated with
%   the same RK4 scheme as ball_dynamics.m on a 10 ms grid from t0 and
%   interpolated with a cubic spline (sub-micrometre error at these
%   speeds), so one call can answer many candidate catch times cheaply.

    t  = t(:);
    g  = g(:)';
    dt = t - model.t0;

    if strcmp(model.type, 'ballistic') || model.k == 0
        P = model.p0 + dt .* model.v0 + 0.5 * dt.^2 .* g;
        return;
    end

    h = 0.01;
    tEnd = max(t) + h;
    grid = model.t0 : h : max(tEnd, model.t0 + 2*h);
    [~, Pg] = ball_dynamics(model.p0, model.v0, g, grid, model.k);
    P = interp1(grid(:), Pg, t, 'spline');
end
