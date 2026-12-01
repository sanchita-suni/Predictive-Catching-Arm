function model = fit_ball_model(tObs, posObs, g, predictor, opts)
%FIT_BALL_MODEL Fit a flight model to observed ball positions.
%   model = fit_ball_model(tObs, posObs, g, predictor)
%   model = fit_ball_model(tObs, posObs, g, predictor, opts)
%
%   predictor - 'ballistic' : drag-free projectile (the original model,
%                             same least-squares fit as predict_intercept)
%               'drag'      : initial state plus drag coefficient, see
%                             fit_drag_model.m
%   opts      - passed to fit_drag_model (prior on k, noise level)
%
%   model - struct usable by ball_model_position(model, t, g)

    if nargin < 5, opts = struct(); end
    tObs = tObs(:);

    switch predictor
        case 'ballistic'
            gz = g(3);
            px = polyfit(tObs, posObs(:, 1), 1);
            py = polyfit(tObs, posObs(:, 2), 1);
            pz = polyfit(tObs, posObs(:, 3) - 0.5 * gz * tObs.^2, 1);
            model.type = 'ballistic';
            model.t0   = 0;
            model.p0   = [px(2), py(2), pz(2)];
            model.v0   = [px(1), py(1), pz(1)];
            model.k    = 0;
        case 'drag'
            model = fit_drag_model(tObs, posObs, g, opts);
        otherwise
            error('fit_ball_model:unknownPredictor', 'Unknown predictor "%s".', predictor);
    end
end
