function [tCatch, posCatch, model] = predict_intercept_drag(tObs, posObs, g, catchPlaneX, opts)
%PREDICT_INTERCEPT_DRAG Drag-aware version of predict_intercept.
%   [tCatch, posCatch, model] = predict_intercept_drag(tObs, posObs, g, catchPlaneX)
%   [...] = predict_intercept_drag(..., opts)
%
%   Same inputs and outputs as predict_intercept.m, but the ball model
%   includes quadratic air drag and the drag coefficient is fitted along
%   with the initial state (see fit_drag_model.m for the fit and the prior
%   on k). The plane crossing is then found on the predicted trajectory.
%
%   tCatch is NaN (and posCatch NaN(1,3)) if the predicted trajectory does
%   not reach the plane within 3 s of the last observation.

    if nargin < 5, opts = struct(); end

    model = fit_drag_model(tObs, posObs, g, opts);

    tGrid = (model.t0 : 0.005 : tObs(end) + 3)';
    P = ball_model_position(model, tGrid, g);
    [tCatch, posCatch] = true_plane_crossing(tGrid, P, catchPlaneX);
end
