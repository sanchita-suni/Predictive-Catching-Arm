function model = fit_drag_model(tObs, posObs, g, opts)
%FIT_DRAG_MODEL Fit the ball's initial state AND its drag coefficient.
%   model = fit_drag_model(tObs, posObs, g)
%   model = fit_drag_model(tObs, posObs, g, opts)
%
%   Fits the same physics the simulator uses (ball_dynamics.m, RK4 with
%   quadratic drag a = g - k|v|v) to the observed samples:
%
%       minimise   sum_i |p(t_i; p0, v0, k) - y_i|^2 / sigmaObs^2
%                + (k - k0)^2 / sigmaK^2                 subject to k >= 0
%
%   The second term is a light Gaussian prior on k, centred on the
%   tennis-ball value. Five noisy samples spread over 80 ms cannot pin
%   down k on their own (drag moves the ball by well under a millimetre in
%   that time), so without the prior k is essentially unconstrained at the
%   first look. Once more of the flight has been seen, the data dominate.
%
%   tObs   - Nx1 observation times (s)
%   posObs - Nx3 observed positions (m)
%   g      - 1x3 gravity
%   opts   - optional struct:
%              .k0       prior mean for k (1/m), default 0.0194
%              .sigmaK   prior std for k (1/m),  default 0.01
%              .sigmaObs observation noise (m),  default 0.006
%
%   model - struct with .type = 'drag', .t0, .p0, .v0 (state at t0), .k,
%           .cost, .exitflag, .nEvals. Evaluate with ball_model_position.
%
%   Uses fminsearch (base MATLAB, no Optimization Toolbox), started from
%   the drag-free least-squares fit for the state and from k0 for k, in
%   whitened coordinates (see below) so Nelder-Mead converges reliably.

    if nargin < 4, opts = struct(); end
    k0       = get_opt(opts, 'k0',       0.0194);
    sigmaK   = get_opt(opts, 'sigmaK',   0.01);
    sigmaObs = get_opt(opts, 'sigmaObs', 0.006);

    tObs = tObs(:);
    t0   = tObs(1);

    % --- Drag-free least-squares fit as the starting point ---------------
    gz = g(3);
    px = polyfit(tObs, posObs(:, 1), 1);
    py = polyfit(tObs, posObs(:, 2), 1);
    pz = polyfit(tObs, posObs(:, 3) - 0.5 * gz * tObs.^2, 1);
    p0 = [px(2) + px(1)*t0, py(2) + py(1)*t0, pz(2) + pz(1)*t0 + 0.5*gz*t0^2];
    v0 = [px(1), py(1), pz(1) + gz*t0];

    % --- Nelder-Mead in whitened coordinates ------------------------------
    % Over a short observation window the start position and velocity are
    % strongly correlated (many (p0, v0) pairs fit the samples almost
    % equally well), which makes the raw cost a long narrow valley that
    % Nelder-Mead crawls along and often stops in early. So the search runs
    % in whitened coordinates z, with
    %     theta = init + L * (z - z0)
    % where L*L' approximates the parameter covariance from the
    % Gauss-Newton Hessian at the starting point. In z the valley is
    % roughly round, and z0 = 10 makes fminsearch's default 5% initial
    % simplex a half-standard-deviation step in every direction.
    init = [p0, v0, k0];
    L  = whitening(init, tObs, g, k0, sigmaK, sigmaObs);
    z0 = 10 * ones(1, 7);
    unpack = @(z) init + (L * (z - z0)')';

    cost = @(z) fit_cost(unpack(z), tObs, posObs, g, k0, sigmaK, sigmaObs);
    fmsOpts = optimset('Display', 'off', 'TolX', 1e-3, 'TolFun', 1e-3, ...
                       'MaxFunEvals', 3000, 'MaxIter', 3000);
    [z, fval, exitflag, out] = fminsearch(cost, z0, fmsOpts);
    nEvals = out.funcCount;

    theta = unpack(z);
    model.type     = 'drag';
    model.t0       = t0;
    model.p0       = theta(1:3);
    model.v0       = theta(4:6);
    model.k        = abs(theta(7));
    model.cost     = fval;
    model.exitflag = exitflag;
    model.nEvals   = nEvals;
end

% ------------------------------------------------------------------------
function L = whitening(theta, tObs, g, k0, sigmaK, sigmaObs)
% Lower-triangular L with L*L' = inv(J'J/sigma^2 + prior), from a
% finite-difference Jacobian of the predicted samples at theta.
    h = [1e-4 1e-4 1e-4, 1e-4 1e-4 1e-4, 1e-4];
    [~, base] = ball_dynamics(theta(1:3), theta(4:6), g, tObs, max(theta(7), 0));
    J = zeros(numel(base), 7);
    for i = 1:7
        th = theta;  th(i) = th(i) + h(i);
        [~, Pi] = ball_dynamics(th(1:3), th(4:6), g, tObs, max(th(7), 0));
        J(:, i) = (Pi(:) - base(:)) / h(i);
    end
    H = (J' * J) / sigmaObs^2;
    H(7, 7) = H(7, 7) + 1 / sigmaK^2;
    H = (H + H') / 2 + 1e-9 * eye(7);
    L = chol(inv(H), 'lower');
end

% ------------------------------------------------------------------------
function J = fit_cost(theta, tObs, posObs, g, k0, sigmaK, sigmaObs)
    k = abs(theta(7));                       % keeps k >= 0
    [~, pPred] = ball_dynamics(theta(1:3), theta(4:6), g, tObs, k);
    r = (pPred - posObs) / sigmaObs;
    J = sum(r(:).^2) + ((k - k0) / sigmaK)^2;
end

% ------------------------------------------------------------------------
function v = get_opt(s, name, default)
    if isfield(s, name) && ~isempty(s.(name))
        v = s.(name);
    else
        v = default;
    end
end
