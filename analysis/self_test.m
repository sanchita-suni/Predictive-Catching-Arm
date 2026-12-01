function nFail = self_test()
%SELF_TEST Quick numerical checks of the building blocks (no toolbox needed).
%   nFail = self_test()
%
%   Prints one PASS/FAIL line per check and returns the number of failures.
%   run_all.m runs this before the studies, so a broken planner or
%   predictor is caught by name instead of showing up as a strange catch
%   rate later.

    nFail = 0;
    function check(name, ok, detail)
        if ok
            fprintf('  PASS  %s  (%s)\n', name, detail);
        else
            fprintf('  FAIL  %s  (%s)\n', name, detail);
            nFail = nFail + 1;
        end
    end

    [vLim, aLim] = ur5e_joint_limits();
    q0 = [0, -pi/2, 0, -pi/2, 0, 0];
    q1 = [0.03, -1.50, 1.22, -1.29, 1.57, -1.60];

    % --- B1: rest-to-rest special case matches the original quintic -------
    T = 0.9;
    C = quintic_coeffs(q0, zeros(1,6), zeros(1,6), q1, T);
    tt = linspace(0, T, 50);
    err = 0;
    for i = 1:numel(tt)
        err = max(err, max(abs(quintic_eval_state(C, T, tt(i)) - quintic_eval(q0, q1, T, tt(i)))));
    end
    check('quintic_coeffs(rest) == quintic_eval', err < 1e-10, sprintf('max diff %.1e rad', err));

    % --- B2: boundary conditions hold for a moving start ------------------
    qd0  = [0.8, -0.5, 1.2, -0.3, 0.2, 0.1];
    qdd0 = [-2.0, 1.0, 3.0, 0.5, -0.4, 0.0];
    C = quintic_coeffs(q0, qd0, qdd0, q1, T);
    [qa, qda, qdda] = quintic_eval_state(C, T, 0);
    [qb, qdb, qddb] = quintic_eval_state(C, T, T - 1e-12);
    bcErr = max([abs(qa - q0), abs(qda - qd0), abs(qdda - qdd0), ...
                 abs(qb - q1), abs(qdb), abs(qddb)]);
    check('quintic_coeffs boundary conditions', bcErr < 1e-8, sprintf('max error %.1e', bcErr));

    % --- B3: sampled planner agrees with the closed form at rest ----------
    [~, ~, TreqClosed] = plan_joint_motion(q0, q1, vLim, aLim, 1);
    [~, ~, TreqState]  = plan_joint_motion_state(q0, zeros(1,6), zeros(1,6), q1, vLim, aLim, 1);
    check('plan_joint_motion_state(rest) ~ closed form', abs(TreqState - TreqClosed) < 3e-3, ...
          sprintf('%.4f s vs %.4f s', TreqState, TreqClosed));

    % --- B4: the planned move really respects the limits ------------------
    [Tu, feas, Treq, C] = plan_joint_motion_state(q0, qd0, qdd0, q1, vLim, aLim, 0.2);
    t = linspace(0, Tu, 2000)';
    [~, qd, qdd] = quintic_eval_state(C, Tu, t);
    peakV = max(max(abs(qd)  ./ vLim));
    peakA = max(max(abs(qdd) ./ aLim));
    check('state planner output within limits', ~feas && Tu == Treq && peakV <= 1.01 && peakA <= 1.01, ...
          sprintf('Treq %.3f s, peak |v|/vLim %.3f, |a|/aLim %.3f', Treq, peakV, peakA));

    % --- B5: replanning from the actual state is continuous ---------------
    traj.qHome = q0;
    T1 = 1.0;  tStart1 = 0.08;  tCorr = 0.5;
    traj.segs = struct('tStart', tStart1, 'T', T1, 'C', quintic_coeffs(q0, zeros(1,6), zeros(1,6), q1, T1));
    [qc, qdc, qddc] = joint_traj_eval(traj, tCorr);
    q2 = q1 + [0.1 -0.1 0.15 0.05 0 0];
    [T2, ~, ~, C2] = plan_joint_motion_state(qc, qdc, qddc, q2, vLim, aLim, 0.5);
    traj.segs(2) = struct('tStart', tCorr, 'T', T2, 'C', C2);
    [qm, qdm, qddm] = joint_traj_eval(traj, tCorr - 1e-9);
    [qp, qdp, qddp] = joint_traj_eval(traj, tCorr);
    jump = max([abs(qp - qm), abs(qdp - qdm), abs(qddp - qddm) * 1e-3]);
    check('trajectory continuous at the correction', jump < 1e-6, ...
          sprintf('max jump in q/qd %.1e', jump));

    % --- C1: drag model evaluation matches the simulator ------------------
    g  = [0 0 -9.81];
    p0 = [3.0, 0.4, 1.4];  v0 = [-2.5, -0.25, 4.3];  kTrue = 0.0194;
    tRef = (0:0.001:1.2)';
    [~, Pref] = ball_dynamics(p0, v0, g, tRef, kTrue);
    m.type = 'drag'; m.t0 = 0; m.p0 = p0; m.v0 = v0; m.k = kTrue;
    tq = [0.137; 0.5; 0.981; 1.113];
    Pm = ball_model_position(m, tq, g);
    errMod = max(vecnorm(Pm - interp1(tRef, Pref, tq), 2, 2));
    check('ball_model_position(drag) vs 1 ms RK4', errMod < 1e-4, sprintf('max error %.2f um', 1e6*errMod));

    % --- C2: drag fit recovers k from clean data (k away from the prior) --
    kTest = 0.03;
    tObs = (0:0.02:0.86)';
    [~, Pobs] = ball_dynamics(p0, v0, g, tObs, kTest);
    mFit = fit_drag_model(tObs, Pobs, g);
    tDense = (0:0.001:1.0)';                 % ball_dynamics steps at the grid spacing
    [~, Ptrue] = ball_dynamics(p0, v0, g, tDense, kTest);
    errPos = norm(ball_model_position(mFit, 1.0, g) - Ptrue(end, :));
    % The prior (mean 0.0194, std 0.01) pulls the estimate slightly toward
    % 0.0194, so expect k a little under 0.030 and a mm-level residual.
    check('fit_drag_model recovers k (clean data, k = 0.030)', abs(mFit.k - kTest) < 0.003 && errPos < 0.005, ...
          sprintf('k = %.4f, position error at t=1 s %.2f mm, %d evals', mFit.k, 1000*errPos, mFit.nEvals));

    % --- C3: ballistic model matches the original predictor ---------------
    rs = RandStream('mt19937ar', 'Seed', 5);
    [~, Pn] = ball_dynamics(p0, v0, g, tObs(1:5), 0);
    Yn = Pn + 0.006 * randn(rs, 5, 3);
    [tC, pC, mOld] = predict_intercept(tObs(1:5), Yn, g, 0.4);
    mNew = fit_ball_model(tObs(1:5), Yn, g, 'ballistic');
    errB = norm(ball_model_position(mNew, tC, g) - pC) + norm(ball_model_position(mOld, tC, g) - pC);
    check('fit_ball_model(ballistic) == predict_intercept', errB < 1e-9, sprintf('difference %.1e m', errB));

    % --- A1: ground truth at an arbitrary time ---------------------------
    tS = (0:0.02:1.4)';
    [~, PS] = ball_dynamics(p0, v0, g, tS, kTrue);
    errT = max(vecnorm(true_position_at(tS, PS, tq) - interp1(tRef, Pref, tq), 2, 2));
    check('true_position_at vs 1 ms RK4', errT < 1e-4, sprintf('max error %.2f um', 1e6*errT));
end
