# Predictive Catching Arm

A MATLAB simulation of a UR5e arm trying to catch a thrown ball. It covers the full chain: noisy observation of the throw, trajectory prediction, inverse kinematics, joint-limit-aware motion planning, and a mid-flight correction. It also measures where and why the chain breaks.

![Simulation run](fig_run_drag0.png)

## Key findings

| | First look (5 samples) | After mid-flight correction |
|---|---|---|
| Median prediction error, no drag | 203 mm | **5.0 mm** |
| Median prediction error, with air drag | 270 mm | **47.8 mm** |

*3,000 Monte Carlo trials per condition. Noise: 6 mm per axis. Correction at 80% of the flight.*

1. **Prediction is not the bottleneck.** A second look at the ball during flight cuts median catch-point error from about 200 mm to 5 mm, well inside the 130 mm catch radius.
2. **Motion planning is.** Across 60 randomised throws per condition, the arm rarely caught the ball (0 to 5%). Almost every miss happened because the catch point was outside the reachable workspace, or because the move could not finish in time within the UR5e's joint velocity and acceleration limits. After correction, there were no misses caused by aim error.
3. **Model error does not shrink with more data.** The predictor assumes drag-free flight. With quadratic air drag switched on, the corrected error plateaus about 10x higher (around 48 mm), because the estimator is fitting the wrong equation. Extra samples remove noise but not model bias.

![Prediction accuracy](fig_prediction_accuracy.png)

![Catch rate and failure breakdown](fig_catch_rate.png)

Every miss is classified so that perception failures and motion-planning failures can be told apart:

| Failure | Meaning | Type |
|---|---|---|
| Unreachable | Predicted catch point is outside the reachable workspace | Planning |
| IK failed | Inverse kinematics did not converge | Planning |
| Too slow | Move could not finish in the time available under joint limits | Planning |
| Aim error | Arm arrived on time but further than the catch radius from the ball | Prediction |

## Pipeline

1. **Perception (synthetic).** The first few positions of the throw are observed with Gaussian noise, standing in for a 3D vision tracker. No images are processed. `predict_intercept.m` consumes a list of (time, position) samples, so a real vision pipeline could replace the synthetic samples without changing anything downstream.
2. **Prediction.** Fit a projectile model to the observed points and predict where and when the ball crosses a vertical catch plane.
3. **Motion planning.** Check the target against the reachable workspace, solve IK, and plan a quintic (minimum-jerk) joint trajectory, time-scaled so no joint exceeds the UR5e's velocity and acceleration limits. The planner reports whether the move is feasible in the time available.
4. **Execution and correction.** The arm moves while the ball is still in flight. Partway through, a second, better-informed observation re-predicts the catch point. If it has moved by more than 1 cm, a new limit-checked segment is planned from the arm's current pose.

## Running it

Requirements: MATLAB R2020b or later, and the Robotics System Toolbox. It uses `loadrobot("universalUR5e")` and falls back to `universalUR5` if that isn't available.

```matlab
main_catching_sim       % one full run, with animation and a console report
catching_arm_gui        % interactive GUI: throw, noise, catch plane, drag, start pose
monte_carlo_accuracy    % reproduces the prediction-error numbers (no toolbox needed, seconds)
evaluate_catch_rate     % end-to-end catch rate and failure breakdown (about 1 minute)
run_all                 % code checks, both studies and the animation, logged to run_all_log.txt
```

`run_all_log.txt` holds the output of the full verification run that produced the numbers above.

## Files

| File | Purpose |
|---|---|
| `main_catching_sim.m` | Full pipeline end to end, with fixed parameters at the top |
| `run_catch_simulation.m` | Parameterised version of the pipeline, used by the GUI |
| `catching_arm_gui.m` | Interactive GUI (plain `uicontrol`, no App Designer needed) |
| `ball_dynamics.m` | Projectile motion, optionally with quadratic air drag (RK4) |
| `generate_ball_trajectory.m` | Thin wrapper over `ball_dynamics` |
| `true_plane_crossing.m` | Ground-truth catch-plane crossing from a sampled trajectory |
| `predict_intercept.m` | Fits observations and predicts the catch point and time |
| `plan_joint_motion.m` | Minimum feasible move duration under joint limits |
| `quintic_eval.m` | Evaluates a quintic joint trajectory at time t |
| `ur5e_joint_limits.m` | UR5e velocity and acceleration limits |
| `ur5e_dh_parameters.m`, `dh_transform.m`, `forward_kinematics_dh.m` | Forward kinematics via the Denavit-Hartenberg convention, cross-checked against the toolbox (0.0 mm difference at the start pose) |
| `ur5e_workspace.m` | Approximate reachable workspace (0.85 m sphere at the shoulder) |
| `monte_carlo_accuracy.m` | Prediction-accuracy study |
| `evaluate_catch_rate.m` | End-to-end catch rate with failure classification |
| `diagnose_feasibility.m`, `run_sweep.m`, `sweep_correction_timing.m`, `sweep_final.m` | Feasibility diagnostics and parameter sweeps |
| `run_all.m` | Runs everything and writes `run_all_log.txt` |

## Design notes

- **Start pose.** The arm starts from the UR5e's upright "ready" stance, `[0, -pi/2, 0, -pi/2, 0, 0]`, rather than the toolbox's fully extended zero configuration, so that nearby catch points need only modest joint travel.
- **Workspace check.** The reachable workspace is approximated as a sphere of the UR5e's 0.85 m reach centred at the shoulder. This is a simplification: joint limits and self-collision are not modelled by this check.
- **Joint limits.** Velocity limits come from the UR5e datasheet. Acceleration limits are an engineering estimate, because Universal Robots does not publish one.
- **Air drag.** `a(v) = g - k |v| v`, with `k = 0.5 rho Cd A / m`. For a tennis-ball-sized sphere (r = 35 mm, m = 57 g, Cd = 0.47), k is about 0.0194 1/m, roughly 5% of gravity at 5 m/s.
- **Correction timing.** The correction fires at 80% of the way from the arm starting to react to the predicted arrival. Later is more accurate but leaves less time to act: at 80% the corrected median error is about 5 mm, and at 50% it is about 11 mm.
- **Catch detection.** A catch counts when the ball comes within the catch radius (130 mm) of the end effector, approximating a simple catch cup rather than a single point.

## Limitations and next steps

- Perception is synthetic. Replacing it with a real stereo or depth-camera tracker is the natural next step.
- The predictor ignores drag, spin and wind. A drag-aware or learned dynamics model should remove most of the residual model bias.
- The dominant failures are reachability and timing, which point to better start poses, earlier commitment from a first estimate, or a faster arm, rather than better prediction.
- In the latest verification run, the drag-on animation stage hit an axes-handle error in `run_catch_simulation.m`. The drag-on accuracy and catch-rate studies are unaffected.
