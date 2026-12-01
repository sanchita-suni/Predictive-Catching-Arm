# Predictive Catching Arm

![A UR5e catching a thrown ball in simulation](media/catch_demo.gif)

*Same throw, old method vs new: [before_after.mp4](media/before_after.mp4) · full demo: [catch_demo.mp4](media/catch_demo.mp4) · still: [poster.jpg](media/poster.jpg)*

A MATLAB simulation of a UR5e arm catching a thrown ball. It covers the full chain: noisy observation of the throw, trajectory prediction, choosing where and when to catch, inverse kinematics, joint-limit-aware motion planning, and a mid-flight correction. It also measures where and why the chain breaks.

**The story.** Predicting the ball turned out to be the easy part: a second look during the flight gets the catch point to within about 5 mm. Catching it was not. The first version caught 0 to 5% of throws, and the mid-flight correction made it *worse*, because the arm had to reach one fixed point on a catch plane, planned every move as if starting from standstill, and corrected so late that there was no time left to act. Three changes to the decision-making fixed that: catch at the point along the predicted path that leaves the most time to spare, replan from the arm's actual motion, and correct earlier. With a mid-flight correction the catch rate goes from **0% to 95–100%** on the same throws, with the same robot, joint limits, sensor noise and catch radius. A drag-aware fit removes the prediction bias that air drag caused, but it matters little for the catch itself.

## Before vs after

From one `run_all` run (`run_all_log.txt`, `results.json`). 60 randomised throws per condition, the same throws for both methods. Seed 2 is the original study's set of throws; seed 7 is a second set, to check the gain is not specific to one draw.

| Condition | Original, seed 2 | **New, seed 2** | Original, seed 7 | **New, seed 7** |
|---|---|---|---|---|
| No drag, no correction | 1.7% | **26.7%** | 8.3% | **35.0%** |
| No drag, corrected | 0.0% | **100.0%** | 0.0% | **95.0%** |
| Drag, no correction | 5.0% | **45.0%** | 3.3% | **30.0%** |
| Drag, corrected | 0.0% | **96.7%** | 0.0% | **100.0%** |

Why the misses happened (seed 2, counts out of 60: unreachable / IK failed / too slow / aim error):

| Condition | Original | New |
|---|---|---|
| No drag, no correction | 13 / 0 / 37 / 9 | 0 / 0 / 0 / 44 |
| No drag, corrected | 22 / 0 / 38 / 0 | 0 / 0 / 0 / 0 |
| Drag, no correction | 16 / 0 / 37 / 4 | 1 / 0 / 0 / 32 |
| Drag, corrected | 18 / 0 / 42 / 0 | 2 / 0 / 0 / 0 |

The original column reproduces the original study exactly, draw for draw. The new method turns almost every miss from a motion-planning failure into either a catch or, without a correction, an aim error, which is what you would expect: from five samples alone the median aim error is 15–16 cm, against a 13 cm catch radius.

![Catch rate and failure breakdown, original vs new](figures/fig_catch_rate.png)

### Prediction accuracy

| | First look (5 samples) | After mid-flight correction |
|---|---|---|
| No drag, drag-free fit | 203 mm | **5.0 mm** |
| No drag, drag-aware fit | 263 mm | 7.8 mm |
| With air drag, drag-free fit | 270 mm | 47.8 mm |
| With air drag, drag-aware fit | 212 mm | **7.7 mm** |

*Median catch-point error, 3,000 Monte Carlo trials per condition. Noise: 6 mm per axis. Correction at 80% of the flight, as in the original study. Both fits see exactly the same noisy samples, and the drag-free rows are unchanged from the original study.*

![Prediction accuracy](figures/fig_prediction_accuracy.png)

## What changed

Each change is behind a switch in `src/catch_settings.m`, so the original method is still one setting away. The measured effect is from the leave-one-out ablation in the log (seed 2): the new method with that one change reverted.

### 1. Time-optimal intercept (instead of a fixed catch plane)

*Why:* the original forced the catch onto the plane x = 0.4 m. From the upright ready pose, reaching that one point needs about 1.2 s, but the ball arrives about 1.0 s after the throw. A point slightly earlier along the same path, higher up and closer to where the tool already is, can be reached with time to spare.

*What it does* (`select_intercept.m`): from the fitted model, the predicted ball position is a function p(t). Candidate catch times run from the end of the first look every 20 ms (plus the exact moment the path enters the region below). A candidate is kept if p(t) is within 0.80 m of the shoulder, at least 0.15 m in front of the base and at least 0.15 m above the floor. For each candidate, IK is solved (warm-started from the previous candidate) and the planner gives the minimum feasible move time Treq. The arm takes the candidate with the largest **slack = (t − t_react) − Treq**, if that slack is at least 50 ms. Otherwise the trial is recorded as a miss with the reason. A catch is then judged against the ball's *true* position at the chosen time (`true_position_at.m`), not its plane crossing.

*Measured effect:* with it reverted, the catch rate falls back to 0–3% in every condition.

### 2. State-continuous replanning

*Why:* the original planner assumed zero velocity and acceleration at both ends of every move. A mid-flight correction then became "stop, then start a new move", with a fraction of a second left. In the animation the arm visibly jerked at the correction.

*What it does* (`quintic_coeffs.m`, `quintic_eval_state.m`, `plan_joint_motion_state.m`): a quintic from the arm's actual position, velocity and acceleration to rest at the new target. With a moving start, the closed-form peak formulas no longer apply, so |q̇| and |q̈| are checked at 200 points and the shortest feasible duration is found by bisection. The first move is still rest-to-rest. The evaluation and the animation evaluate the same piecewise trajectory (`joint_traj_eval.m`), so the jump is gone.

*Measured effect:* with it reverted, the corrected conditions drop from 100% / 96.7% to 0% / 1.7% (almost every miss "too slow").

### 3. Correcting earlier

*Why:* the original correction fired at 80% of the way to the catch. That gives the best estimate (5 mm) but leaves about 0.2 s, while the first guess is typically 15–20 cm off. With a continuous replan the arm can absorb a larger change if it has time, so an earlier, less precise correction is worth more than a late, precise one.

*How it was chosen:* `tune_correction_timing.m` sweeps the correction time on a separate **validation** set of throws (seed 101), never on the reporting seeds. 20–40% of the way were equally good there; 30% is the middle of that plateau. At 30% the corrected aim error is 16–44 mm (median), well inside the 130 mm catch radius.

![Correction timing on the validation throws](figures/fig_correction_tuning.png)

*Measured effect:* correcting at 80% instead drops the corrected conditions to 3.3% / 13.3%. Correcting at 30% does **not** help the original method on its own (0–1.7% with a correction): the gain needs all three changes together.

### 4. Drag-aware prediction

*Why:* the original predictor assumed drag-free flight, so with drag the corrected error plateaued at about 48 mm. That residual is model error, which more samples cannot remove.

*What it does* (`fit_drag_model.m`, `predict_intercept_drag.m`): fits the initial state **and** the drag coefficient k by least squares, using the same RK4 model as `ball_dynamics.m`, with `fminsearch` started from the drag-free fit. k is kept ≥ 0 and lightly regularised towards the tennis-ball value (0.0194 ± 0.01 1/m), because 5 samples over 80 ms say almost nothing about k on their own.

*Measured effect:* after the correction it removes the drag bias (47.8 → 7.7 mm median on drag throws), at a small cost on drag-free throws (5.0 → 7.8 mm, because it has an extra parameter to estimate). At the first look it helps on drag throws (270 → 212 mm) but **hurts on drag-free throws** (203 → 263 mm), because the prior assumes drag that isn't there. For the catch rate it barely matters: reverting it gives 100% / 93.3% instead of 100% / 96.7% with a correction, and without a correction it costs 20 points on drag-free throws (46.7% → 26.7%) while gaining 15 on drag throws (30.0% → 45.0%).

## Pipeline

1. **Perception (synthetic).** The first 5 positions of the throw are observed with 6 mm Gaussian noise, standing in for a 3D vision tracker. No images are processed; any tracker that outputs (time, position) samples could replace it.
2. **Prediction.** Fit a flight model to the samples: drag-free projectile (`predict_intercept.m`) or projectile with fitted drag (`fit_drag_model.m`).
3. **Intercept selection.** Search the predicted path for the catch point with the most time to spare (`select_intercept.m`), or, in the original method, take its crossing of a fixed plane.
4. **Motion planning.** IK for the catch point, then a quintic (minimum-jerk) joint trajectory, time-scaled so no joint exceeds the UR5e's velocity and acceleration limits. The planner reports whether the move can finish in time.
5. **Execution and correction.** The arm moves while the ball is in flight. At 30% of the way to the catch, every sample seen so far is refitted, and the ball's position at the committed catch time is re-predicted. If it moved by more than 1 cm, the arm replans from its current motion, and searches for a new catch point only if the old one is no longer feasible.
6. **Scoring.** A catch needs every move to finish in time AND the final aim to be within 130 mm of the ball's true position. As a physical cross-check, `contact_check.m` also replays the executed arm motion and tests whether the ball actually passes within the catch radius of the tool.

`simulate_catch.m` is that whole chain for one throw. The catch-rate study, the animation, the GUI and the video export all call it, so they make the same decisions.

## Running it

Requirements: MATLAB R2020b or later (developed on R2026b) and the Robotics System Toolbox. It uses `loadrobot("universalUR5e")` and falls back to `universalUR5` if that isn't available. Start MATLAB in the repo root, or run `startup` there, to put `src/` and `analysis/` on the path.

```matlab
main_catching_sim       % one full run with animation and a decision log
catching_arm_gui        % interactive GUI: throw, noise, drag, start pose, new vs original method
monte_carlo_accuracy    % prediction-error study (no toolbox needed)
evaluate_catch_rate     % catch rate, original vs new, with ablations (about 1 minute)
export_animation        % media/: demo video, GIF, poster, before/after video
run_all                 % all of the above, logged to run_all_log.txt, plus figures/ and results.json
```

From a terminal: `matlab -batch "run_all"` in the repo root (15–20 minutes). `run_all_log.txt` holds the output of the run that produced every number on this page, and `results.json` the same numbers in machine-readable form.

The GUI is a plain `uicontrol` figure (no App Designer), so it runs in desktop MATLAB and MATLAB Online. Its log box shows the same decision log as `main_catching_sim`.

## Files

```
run_all.m              verification driver: every number and figure in this README
export_animation.m     renders media/ (video, GIF, poster, before/after)
main_catching_sim.m    one run with animation
catching_arm_gui.m     interactive GUI
startup.m              adds src/ and analysis/ to the path
src/                   the pipeline
  catch_settings.m       every decision parameter; 'new' and 'baseline' methods
  simulate_catch.m       the decision chain for one throw (used by everything)
  select_intercept.m     time-optimal catch point search
  fit_drag_model.m, predict_intercept_drag.m, fit_ball_model.m, ball_model_position.m
  predict_intercept.m    drag-free fit and plane crossing (original)
  plan_joint_motion.m    rest-to-rest limit-checked quintic (closed form)
  plan_joint_motion_state.m, quintic_coeffs.m, quintic_eval_state.m, joint_traj_eval.m
  true_position_at.m, true_plane_crossing.m, contact_check.m, ik_reached.m, in_catch_region.m
  ball_dynamics.m        projectile motion with optional quadratic drag (RK4)
  ur5e_*.m, dh_transform.m, forward_kinematics_dh.m   robot model, limits, DH kinematics
  prepare_catch_run.m, run_catch_simulation.m, catch_scene_init.m, catch_scene_update.m   (animation)
  load_catch_robot.m, project_root.m, use_light_theme.m
analysis/              studies
  monte_carlo_accuracy.m, evaluate_catch_rate.m, tune_correction_timing.m, self_test.m, write_results_json.m
  diagnose_feasibility.m, run_sweep.m, sweep_correction_timing.m, sweep_final.m  (original-method studies)
figures/               generated PNGs
results.json           headline numbers from run_all, machine-readable
media/                 demo video, GIF, poster, before/after video
```

## Design notes

- **Fixed problem, changed decisions.** The UR5e model, its velocity limits, the acceleration estimate (4× the velocity limit, since Universal Robots doesn't publish one), the 130 mm catch radius, the 6 mm noise, the 5-sample first look, the throw distribution and the random seeds are all as in the original study.
- **Parameters I chose** (`catch_settings.m`). Reach margin 0.80 m (50 mm inside the UR5e's 0.85 m reach). Minimum catch height 0.15 m, to stay clear of the floor and the base. Catch point at least 0.15 m in front of the base. Candidates every 20 ms (the sensor rate), at most 25. 50 ms slack required at the first decision. 200-point limit check. Drag prior 0.0194 ± 0.01 1/m. IK accepted if the tool is within 5 mm of the target. None of these were tuned on the reported throws. The correction time (30%) is the one parameter chosen from data, on separate validation throws.
- **Fair comparison.** `evaluate_catch_rate` runs the original method first, consuming random numbers in exactly the original order (the robot has to be loaded *after* seeding, because `loadrobot` itself draws random numbers). Every other variant runs on the same throws, with the same noise on the first five samples. Later samples use one fixed noise stream, with each sample observed once. The original study re-drew the noise on the first five samples at the correction, which a real tracker would not do.
- **IK failures.** The toolbox's IK returns a positive exit flag even when it stops on its iteration limit, so the original "IK failed" count could never be non-zero. The new search also checks the position residual.
- **Start pose.** The arm starts from the UR5e's upright "ready" stance, `[0, -pi/2, 0, -pi/2, 0, 0]`, with the tool about 1.08 m up. That is why the best catch points are high, near the edge of the reach: they need the least joint travel. The catch poses are not near a singularity (median Jacobian condition number about 10).
- **Workspace.** The reachable workspace is approximated as a sphere of the UR5e's 0.85 m reach centred at the shoulder. Joint limits and self-collision are not modelled by that check; IK has the final say.
- **Air drag.** `a(v) = g − k|v|v`, with `k = 0.5 ρ Cd A / m`. For a tennis-ball-sized sphere (r = 35 mm, m = 57 g, Cd = 0.47), k ≈ 0.0194 1/m, roughly 5% of gravity at 5 m/s.
- **DH kinematics.** Forward kinematics is also derived with the Denavit–Hartenberg convention and cross-checked against the toolbox at the start pose (0.0 mm difference).
- **Animation.** The robot is drawn once and moved with `show(..., 'FastUpdate', true)`. The earlier per-frame redraw re-ran the toolbox's figure set-up every frame, which made a second run in the same MATLAB session lose its axes mid-animation (`MATLAB:hg:axes:BadAxesHandle`).

## Limitations

- **This is a simulation with a generous cup.** A catch means "the tool is at rest within 130 mm of the ball's true position at the chosen time". There is no gripper, no ball–cup contact physics, and no collision checking between the ball and the rest of the arm.
- **60 throws per condition.** A rate of 95–100% on 60 throws has a 95% confidence interval roughly 6–12 points wide (for example 86–98% for 57/60), so read the corrected rates as "almost always", not as an exact figure.
- **The contact cross-check is lenient.** It ignores how fast the tool is moving, so a late arm sweeping through the ball's path can count as contact. That is why the original method shows 22–48% "contact" against 0–8% decision-level catches. For the new method, contact and decision-level catches agree in the corrected conditions.
- **The drag prior equals the simulator's value.** The drag-aware fit's prior is centred on k = 0.0194, which is exactly the drag the simulated ball has. Most of its first-look benefit on drag throws comes from that. A real ball's drag would be less certain. After the correction the data dominate.
- **The reach margin matters.** On the validation throws, shrinking it from 0.80 m to 0.75 m drops the corrected catch rate from 100% to 38–48%, because the best catch points sit near the edge of the reach. 0.80 m was fixed in advance, not tuned, but the result depends on it.
- **One throw distribution, one start pose.** Throws come from a narrow spread around one nominal throw. Other throws, start poses or a faster arm would change the numbers.
- **Perception is synthetic.** A real stereo or depth-camera tracker is the natural next step, as are spin and wind in the flight model.
