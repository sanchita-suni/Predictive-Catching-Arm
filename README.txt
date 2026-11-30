ROBOTIC CATCHING ARM — MATLAB SIMULATION
==========================================

What this is
-------------
A UR5e arm catching a thrown ball, covering the full pipeline from the
project proposal:
  1. Perception    — observe the first few points of the throw (noisy,
                      simulating a camera).
  2. Prediction     — fit a projectile model to those points, predict
                      where/when the ball crosses a catch plane.
  3. Motion planning — solve IK for the target pose, then plan a
                      quintic (minimum-jerk) joint trajectory, time-scaled
                      so no joint exceeds the UR5e's velocity/
                      acceleration limits. Reports whether the move is
                      actually achievable in the time available.
  4. Execution       — move while the ball is still in flight (not after
                      it arrives), PLUS a reactive correction partway
                      through: a second, better-informed look at the
                      ball re-predicts the catch point, and if it moved
                      enough, a new limit-checked segment is planned
                      from the arm's current pose.

The ball follows its true trajectory and freezes in place the instant
it reaches the catch plane (contact stops it — it doesn't fall through).

Files
-----
main_catching_sim.m      - run this one. Full pipeline end to end.
ball_dynamics.m            - projectile motion, optionally with quadratic
                              air drag (RK4). dragK = 0 reduces exactly to
                              the closed-form ballistic solution.
generate_ball_trajectory.m - thin wrapper over ball_dynamics (kept so
                              existing 4-argument calls still work)
true_plane_crossing.m      - where/when a sampled trajectory actually
                              crosses the catch plane. With drag there is
                              no closed form, so ground truth must come
                              from the trajectory, not from a formula.
monte_carlo_accuracy.m     - prediction-accuracy study over many noise
                              draws; reproduces the reported first-look
                              vs corrected error figures, with and
                              without drag. Produces a summary figure.
evaluate_catch_rate.m      - END-TO-END catch success rate over randomised
                              throws, with a breakdown of WHY each miss
                              happened. Needs Robotics System Toolbox.
predict_intercept.m        - fits observed points, predicts catch point/time
ur5e_joint_limits.m        - UR5e nominal velocity/acceleration limits
plan_joint_motion.m        - computes the minimum feasible move duration
                              under those limits (quintic time-scaling)
quintic_eval.m              - evaluates a quintic joint trajectory at time t
ur5e_dh_parameters.m        - UR5e's Denavit-Hartenberg parameter table
dh_transform.m               - single-link DH transform A_i (course convention)
forward_kinematics_dh.m     - chains A_1...A_6 for forward kinematics via DH
ur5e_workspace.m             - approximate reachable workspace (RWS) sphere
catching_arm_gui.m           - interactive MATLAB GUI (run this for the GUI)
run_catch_simulation.m       - parameterized pipeline the GUI calls
README.txt                  - this file

Starting pose
-------------
The arm starts from an upright "ready" stance — [0, -pi/2, 0, -pi/2, 0, 0]
— not the toolbox's raw zero configuration (which has the UR5e lying
fully extended). This is the UR5e's standard "up" pose: shoulder lifts
the upper arm vertical, elbow stays straight, wrist bends 90 degrees so
the tool points forward at a working height. It's an intermediate
stance from which nearby catch points need only modest joint travel,
in any direction, rather than starting fully stretched out.

Workspace
---------
ur5e_workspace.m defines the Reachable Workspace (RWS) per the course
slides — the set of points reachable for SOME end-effector orientation
— approximated as a sphere of the UR5e's published max reach (0.85 m)
centered at the shoulder joint. main_catching_sim.m checks each
predicted catch point against this sphere before attempting IK, prints
the distance/limit, and warns if a point falls outside it. The sphere
is also drawn (translucent) in the figure. Note this is a simplified
check — actual reachability is further constrained by joint limits and
self-collision, which this spherical test does not model (consistent
with the slides' note that the Dexterous Workspace, reachable at EVERY
orientation, is a stricter subset of the RWS).

Denavit-Hartenberg forward kinematics
---------------------------------------
main_catching_sim.m now also derives forward kinematics explicitly via
the DH convention from the slides (A_i = Rot_z*Trans_z*Trans_x*Rot_x,
chained as T = A_1*...*A_6) and prints a comparison against the
Robotics System Toolbox's own forward kinematics at the home
configuration. A position difference here is expected unless the
URDF's zero pose happens to match the textbook DH theta offsets
exactly — it's a known convention nuance (not a bug), and doesn't
affect the catch itself, since the actual IK solve still uses the
toolbox's own kinematics model.

Perception
----------
The "camera" is synthetic: ball positions are the true simulated
physics with Gaussian noise added (noiseStd), standing in for what a
real vision-based 3D tracker would output. No images or actual
computer vision are involved — predict_intercept.m just consumes a
list of (time, position) samples, so a real vision pipeline's output
could later replace the synthetic samples without changing anything
downstream.

Catch detection and the "ghost" trajectory
---------------------------------------------
Each frame, the ball's distance to the end-effector (via real forward
kinematics) is checked against catchRadius (default 0.10 m) — this
approximates contact with the bulk of the last link / a simple catch
cup, not a single point. The dashed gray line in the figure is always
the ball's full true (uncaught) trajectory — what it would do if
nothing intercepted it. The ball follows that TRUE path exactly, with
no deviation, right up until contact; the instant it's within
catchRadius, it settles smoothly onto the end-effector over a few
frames (eased, not an instant jump) rather than snapping — so a
successful catch reads as the marker easing off the dashed line and
locking on, not teleporting.

Diagnosing "my parameter change had no effect"
-------------------------------------------------
run_catch_simulation.m now logs the exact parameter values it actually
used as the first lines of output, every run. If a value you just
edited doesn't match what's shown there, the field's new value isn't
being read — in MATLAB Online this is usually because an edited text
field doesn't commit until it loses focus (click elsewhere, or press
Enter/Tab) before you click Run. If the logged values DO match what you
set, the parameters are being applied correctly even if the visual
difference is subtle (e.g. a playback-speed change mostly affects a
small per-frame pause, not the dominant rendering cost — see below).

Ball visually "disappearing" at the moment of catching
-----------------------------------------------------------
Fixed: the ball now settles to a point offset slightly outward from
tool0 (along the tool's approach axis), not tool0's exact frame origin.
That origin can sit inside or right at the surface of the robot's own
opaque mesh, which was hiding the marker right when it mattered most.
Contact detection itself is unaffected — only where the ball visually
rests after being caught.

Interactive GUI
----------------
catching_arm_gui.m launches an interactive MATLAB window — sliders and
fields on the left, the live 3D simulation on the right. Run it with:

    catching_arm_gui

Controls include: playback speed, the arm's starting joint configuration
(6 fields, degrees — defaults to the UR5e's standard upright "ready"
pose), the ball's starting position and velocity, the catch plane,
observation noise, catch radius, and how many samples are used for the
first prediction. Click "Run Simulation" to execute the full pipeline
with those values and watch it animate; the log box shows the same
diagnostic output (prediction, feasibility, correction, catch/miss) that
main_catching_sim.m prints to the console.

This is a plain MATLAB figure built with uicontrol, not an App Designer
.mlapp file — it runs in any MATLAB installation (desktop or Online), no
extra toolbox or App Designer version dependency.

A note on playback speed: most of each frame's time used to be actual
re-rendering (robot mesh, workspace sphere, catch plane, trajectory
line redrawn from scratch every frame), not the pause this slider
controls. run_catch_simulation.m now tries a faster approach first: it
looks up each robot link's internal transform handle once and just
MOVES it each frame (and moves the ball marker the same way) instead
of redrawing the whole scene. This relies on an internal part of the
toolbox (show() tagging each link's transform with its body name),
which isn't guaranteed on every MATLAB version — if the lookup fails,
it falls back to a second approach: PreservePlot=true (not
FastUpdate, since the toolbox flatly disallows combining the two), so
the static scene is never cleared, and only the previous frame's robot
graphics are explicitly deleted right before the new ones are drawn —
nothing stacks, nothing else gets touched. The log box tells you which
of the two paths it used. Either way, the playback speed slider still
only controls the per-frame pause, not the underlying render cost of
whichever path is active.

Catch radius and the ball's path
-----------------------------------
catchRadius controls how close the ball must get to the end-effector to
count as caught. Since the settle is now smoothed (CATCH_SMOOTH_FRAMES,
5 frames by default) rather than instant, a moderate radius (0.10 m) no
longer produces a visible jump — raise it further if the arm's actual
positioning error is causing too many MISS results, or shorten/lengthen
CATCH_SMOOTH_FRAMES in the code to make the settle quicker or gentler.

run_catch_simulation.m is the pipeline itself (same logic as
main_catching_sim.m, parameterized and refactored to draw into a given
axes and return its log as a string array) — the GUI calls this
function; you generally won't call it directly, but it's there if you
want to script batches of runs with different parameters.

main_catching_sim.m still works standalone exactly as before, with its
own hardcoded parameters at the top of the file, if you just want to
run one fixed scenario without the GUI.

Requirements
------------
- MATLAB R2020b or later (for loadrobot("universalUR5e", ...); falls
  back to "universalUR5" automatically with a warning if unavailable)
- Robotics System Toolbox (required)

How to run
----------
1. Unzip/upload this folder.
2. Set MATLAB's Current Folder to this folder.
3. Open main_catching_sim.m and run it (F5, or type
   main_catching_sim in the Command Window).
4. Watch the Command Window output for the planning/feasibility report
   (predicted catch point, whether the move fits within joint limits,
   whether a reactive correction was triggered, and final prediction
   error), and the figure for the animation.

Reading the console output
---------------------------
- "Segment 1 feasible within joint limits" / "NOT feasible" tells you
  whether the arm can physically reach the predicted catch pose in the
  time it has, given the UR5e's joint speed/accel limits. If it says
  NOT feasible, the arm will still move (as fast as it's allowed to)
  but will arrive late — the console tells you by how much.
- The reactive correction always runs a second observation partway
  through the flight. It only replans ("Correction APPLIED") if the
  updated estimate moved more than 1 cm from the first one — otherwise
  it reports "Correction skipped" and keeps the original plan.
- "Final prediction error" is the distance between whatever the arm is
  actually aiming for (corrected target if a correction fired,
  otherwise the initial one) and the ball's true crossing point.

Easy tweaks for your first iteration
-------------------------------------
In main_catching_sim.m:
  p0, v0          - the ball's throw (position/velocity)
  catchPlaneX     - how far in front of the robot the catch happens
  nObs            - how many points are used for the initial prediction
  noiseStd        - how noisy the observations are
  correctionThreshold - how far the estimate must shift (meters) before
                        a reactive correction actually kicks in
  tCorrect        - currently set to the midpoint between reacting and
                    the first predicted catch time; change the 0.5
                    factor to move it earlier/later in the flight

In ur5e_joint_limits.m:
  vLim, aLim      - the UR5e's assumed velocity/acceleration limits.
                    Velocity is from the UR5e datasheet; acceleration is
                    an engineering estimate (UR5e doesn't publish one) —
                    tighten this if your course wants stricter numbers.

Air drag (and why it is the interesting case)
------------------------------------------------
ball_dynamics.m can apply quadratic air drag to the BALL:

    a(v) = g - dragK * |v| * v,    dragK = 0.5*rho*Cd*A/m

For a tennis-ball-sized sphere (r = 35 mm, m = 57 g, Cd = 0.47) this is
dragK ~= 0.0194 1/m — about 5% of gravity at 5 m/s.

predict_intercept.m deliberately still assumes DRAG-FREE flight. So with
drag switched on the estimator is not merely noisy, it is fitting the
wrong equation, which is the realistic situation for any vision-based
catcher (drag, spin and wind are never modelled exactly). Measured over
2000 trials at the default throw:

                          first look      after correction
    No drag                 195 mm             5.1 mm
    With drag               271 mm            50.5 mm

The correction nearly eliminates the no-drag error, because that error is
pure noise and more samples fix it. With drag it plateaus ten times
higher, because the remaining error is model bias and no amount of extra
samples removes it. It stays inside the 130 mm catch radius only because
the correction re-fits close to the catch, where the un-modelled drag has
had less distance to act. That is the main argument for the catch radius
being 130 mm rather than something tighter.

Set dragK in main_catching_sim.m, or type a value into the "Air drag k"
field in the GUI.

Reproducing the reported numbers
-----------------------------------
    monte_carlo_accuracy      % prediction error, no toolbox needed, ~seconds
    evaluate_catch_rate       % end-to-end catch rate, needs the toolbox, ~1 min

monte_carlo_accuracy.m runs the project's own prediction math over many
independent noise draws and prints median / 90th-percentile error for the
initial estimate and after the correction, for both the drag-free and
drag cases.

evaluate_catch_rate.m answers the question the accuracy figures do not:
over randomised throws, how often does the arm actually catch the ball?
It runs the full chain — prediction, reachable-workspace check, inverse
kinematics, joint-limit feasibility — and classifies every miss as one of:

    unreachable   predicted catch point outside the workspace sphere
    IK failed     solver did not converge on that point
    too slow      move could not finish in the time budget under limits
    aim error     arrived on time, but further than catchRadius away

The first three are motion-planning failures; the last is a prediction
failure. They have different fixes, which is why they are reported
separately rather than as one "miss" number.

Correction timing
--------------------
The mid-flight correction fires at 80% of the way from "arm starts
reacting" to "ball predicted to arrive" (the 0.8 factor in
main_catching_sim.m / run_catch_simulation.m). Later is more accurate —
more samples, less extrapolation left — but leaves less time to execute
the change. At 0.8 the corrected median error is about 5 mm; at 0.5 it is
about 11 mm, because the estimate is made earlier with fewer samples.
