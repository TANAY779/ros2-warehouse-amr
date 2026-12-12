# Project status

The living record of this project: what exists, what was decided and why, and what comes
next. Every commit that adds or changes a feature updates this file (see
[How this document is maintained](#how-this-document-is-maintained)). For the story of each
finished phase, written to teach, see [phase-reports/](phase-reports/).

**Where to read more:** the learning reports in [phase-reports/](phase-reports/) (start with
[Phase 0](phase-reports/phase-00-foundation.md), then
[Phase 1](phase-reports/phase-01-robot-description.md),
[Phase 2](phase-reports/phase-02-warehouse-world.md),
[Phase 3a](phase-reports/phase-03a-nav2-navigation.md) and
[Phase 3b](phase-reports/phase-03b-zones-and-safety.md)); the phased plan with architecture and
acceptance criteria in [PROJECT_PLAN.md](PROJECT_PLAN.md); the decision records in
[decisions/](decisions/). New to terms such as rosdep, colcon, ruleset or ADR? See
the [glossary in the Phase 0 report](phase-reports/phase-00-foundation.md#glossary); for URDF,
TF, ros2_control, QoS or sim time, the
[glossary in the Phase 1 report](phase-reports/phase-01-robot-description.md#glossary); for SLAM,
AMCL, occupancy grids, lifecycle managers or rosbag2, the
[glossary in the Phase 2 report](phase-reports/phase-02-warehouse-world.md#glossary); for Nav2,
costmaps, behaviour trees, twist_mux or the held command age, the
[glossary in the Phase 3a report](phase-reports/phase-03a-nav2-navigation.md#glossary); for
costmap filters, masks, safety fields, stopping length or nuisance stops, the
[glossary in the Phase 3b report](phase-reports/phase-03b-zones-and-safety.md#glossary).

## At a glance

- **Current phase (as of 2026-12-13):** Phase 3a (Nav2 navigation) is **done** (tag `phase-3a`),
  and Phase 3b (warehouse rules, safety and robot revision C) is **done** (tag `phase-3b`): its
  stages S6a to S11 are done, and its acceptance is met. Phase 4a is next. S6a: `generate` now also writes the three masks of
  Nav2's costmap filters from the layout's zones, and the new `masks` command checks them against
  nine rules, all of which pass (log, 2026-12-06, stage S6a). S6b: Nav2 loads the masks. A keep-out
  filter in each costmap keeps the planner's paths and the controller out of the six keep-out zones,
  and a speed filter caps the robot at 0.3 or 0.5 m/s in the ten speed zones. In goals 1-20 every
  goal succeeded and the robot never entered a keep-out zone nor went over a cap, and a goal inside
  the forklift area fails without the robot moving toward it (log, 2026-12-06, stage S6b). S6c: a
  clear of the local costmap no longer lets a limit of 30 or 50 m/s reach the controller (the new
  `speed_limit_guard` passes on only the zones' limits), and the trees' clears no longer time out
  (log, 2026-12-06, stage S6c). S7: robot revision C. Two low corner lidars, 0.17 m above the
  floor in a groove round the body, see what passes under the puck's 0.34 m plane, and both
  costmaps and the collision monitor read all three scans (AMCL only the puck's). A post 2 cm
  from the body showed in a corner scan at all 8 bearings, tall and low, no lidar sees the robot
  itself, and AMCL and goals 1-20 did as before, for 0.28 cores more (log, 2026-12-06, stage S7).
  S8a: the collision monitor's six safety fields are sized for a 0.25 s reaction, each with its
  derivation in `nav2_params.yaml`, and every spare is 0 m or more. Told to turn in place next to
  a post 2 cm from the body, tall or low, at 8 bearings, the robot did not turn at all: in two
  runs of the 16 placements the monitor stopped every turn 11-29 ms after its first command. Goals
  1-20 did as before in two runs: every goal succeeded, and the monitor stopped the robot only
  where it had stopped before (log, 2026-12-06, stage S8a). The goal-end stage closed S8a's two
  open points. `catch_all` now takes every command, however large, so teleop_twist_keyboard can no
  longer leave the bands; a post inside only `catch_all`'s field stopped 1.5 m/s and 2.5 rad/s
  teleop commands 21 ms after the first. The robot's turning back and forth at a goal it reached
  slowly is accepted: the Rotation Shim's `rotate_to_heading_once: true` did not stop it (3 times
  in a targeted run of 28 goals, as often as without it), and after teleop turned the robot round
  it made Nav2 drive a forward loop instead of turning in place, so it stays off (log, 2026-12-06,
  goal-end stage). S8b: the robot stops for a box in its way. Driven at a standing box, tall or
  low, at 0.3, 0.5 and 1.0 m/s ahead and 0.3 m/s back, it stopped in all 16 cases, the first zero
  command at most 54 ms after the box entered the safety field, and stood 0.196-0.356 m from it.
  When a box appeared 0.02 m inside the field during a Nav2 goal, at 1.0 m/s on the open floor
  and 0.5 m/s in an aisle, it stopped in all 8 cases, 67-142 ms after the box appeared and
  0.158-0.257 m from it. The limits are 0.25 s and no contact, so no field changed. Goals 21-40,
  driven for the first time with the zones, the corner lidars and the fields: 20 of 20, with one
  short STOP. The short STOPs that keep coming back at goals 12, 14, 16 and 19 are nuisance stops
  of the `fast` band, now explained point by point (log, 2026-12-12, stage S8b). S8c: the owner
  asked for the best option and delegated the choice, and plan §3.4's split of `fast` by turn rate
  was tried, a seventh band, `straight`, for 0.5-1.0 m/s turning at most 0.2 rad/s. Every safety
  case passed with it, but the short STOPs stayed (4 and 3 in two runs of goals 1-20, 3-5
  before): Nav2 drives straight at a wall near those goals, and any field for 1.0 m/s must reach
  0.953 m ahead, so a field 0.03 m shorter only delays the same stop. So the six bands stay and
  the short stops are accepted; the trial is kept as a record (log, 2026-12-12, stage S8c). S9:
  Phase 3b's acceptance runs passed, with nothing changed but two tools. All 50 goals of the
  frozen set succeeded with the zones, the corner lidars and the fields, with no keep-out entry
  and no speed over a zone's cap; the command the base holds was never older than 0.086 s, and
  Gazebo ran at 0.998 of real time. The monitor stopped the robot 6 times, for 0.04-0.40 s each,
  all nuisance stops. AMCL stayed within 0.084 m. On one launch the new `safety_scenarios --all`
  passed all five safety cases, 207 of 207 checks, the checks by hand H1-H10 printed their stated
  values, and `map_timelapse --nav`, which now draws the zones, made the Phase 3b GIF (log,
  2026-12-12, stage S9). S10: Phase 3b's documents are written, the
  [learning report](phase-reports/phase-03b-zones-and-safety.md) and
  [ADR-010](decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md),
  and the plan's §5 now holds Phase 3b as built, with what moves to Phase 4 (log, 2026-12-12,
  stage S10). S11 (2026-12-13) closed the part: an independent review of everything since Phase
  3a (one medium finding, the branch-protection text, fixed; none above low open), a clean build
  from a fresh clone, and a demo (a goal through the speed zones, a goal inside a keep-out zone
  refused, a teleop override handed back, a dropped box stopped 138 ms after it appeared), then the
  tag `phase-3b` (log, 2026-12-13, stage S11).
  Phase 3a's eight build stages, S0-S5: S0, the leftovers of the Phase 2 review; S1, measuring the
  laptop (`measure_load`, Gazebo without its window, the physics step as a launch argument, and
  odometry checks from a bag); S2a, Nav2 in the robot scope (`navigation:=true`: Nav2 and
  AMCL in one container drive the robot to a goal pose); S2b, RViz's navigation view, the
  checks by hand in the `warehouse_navigation` README and `safety_fields`, which prints the
  safety fields' derivation; S3a, a command line for named locations
  (`ros2 run warehouse_ops navigate --to pick_2_03`); S3b, a navigation benchmark: a frozen
  set of 50 goal poses, `nav_benchmark`, which drives them with Nav2 and records the run, and
  `evaluate_navigation`, which judges the run from its bag; S4, the physics step (below); and
  S5, command arbitration (below).
  S3a found that the collision monitor stops the robot for 10-40 s at a time at the mouths of
  the pick aisles and on a diagonal approach to the packing counter
  ([log](#ideas-and-decisions-log), 2026-11-16, stage S3a);
  S3b's baseline (goals 1-10) measured it: all ten goals succeeded, but the monitor held the
  robot for 62 s of the 283 s the goals took (log, 2026-11-17, stage S3b). The stall fix that
  followed changed three speed settings of Regulated Pure Pursuit: in three runs of goals 1-20
  every goal succeeded and no stop lasted over 0.8 s (log, 2026-11-17, the stall fix). The
  diagonal approach to the packing counter still stalls; what to change there is the owner's
  decision. S4 compared physics steps of 1, 2 and 5 ms on the same drives and goals: Nav2
  reached every goal at every step, but at 2 and 5 ms the EKF's odometry fails, so the world
  keeps 1 ms (log, 2026-11-28, stage S4). S5 put `twist_mux` in front of the collision monitor:
  teleop overrides Nav2, both pass the safety fields, and while Nav2 runs the teleop window
  drives in a manual mode capped at 0.3 m/s (log, 2026-11-29, stage S5). Phase 3a's acceptance
  runs (3a-runs) passed: in three runs of all 50 goals every goal succeeded, the command the
  base holds was never older than 0.092 s, and Gazebo kept real time; a teleop override handed
  the robot back to Nav2, the checks by hand printed their stated values, and the new
  `map_timelapse --nav` drew the Phase 3a GIF (log, 2026-11-29, stage 3a-runs). Phase 3a's
  documents are written (3a-docs, 2026-11-29): the
  [learning report](phase-reports/phase-03a-nav2-navigation.md) and
  [ADR-009](decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md), and the
  plan's §5 now holds Phase 3a and Phase 3b as two parts. 3a-close (2026-12-06) closed the part:
  an independent review of everything since Phase 2 (two medium findings fixed, none above low
  open), a clean build from a fresh clone, and a demo (`navigate --to pick_4_07` with a 2.5 s
  teleop override: SUCCEEDED), then the tag `phase-3a` (log, 2026-12-06, stage 3a-close).
  Phase 3 (navigation with keep-out and speed zones, safety) is planned in two parts, each with
  its own learning report, ADR, GIF and tag: Phase 3a, Nav2 navigation (stages S0-S5), then Phase 3b,
  warehouse rules, safety and robot revision C (stages S6a-S11). Phase 2 (warehouse world,
  mapping, localization) is
  **done**: the warehouse generated from one layout file (merged 2026-11-06), the SLAM map made
  on a scripted survey route (2026-11-07) and AMCL localization on it (2026-11-08), with
  [ADR-007](decisions/ADR-007-generate-the-warehouse-from-one-layout.md), the
  [learning report](phase-reports/phase-02-warehouse-world.md) and the mapping GIF. Phase 1
  (robot description and first drive in Gazebo) is **done and merged** into `main` (pull
  request #2, 2026-11-05), including the owner's design review: a 360° lidar puck on the deck
  and a new look. Its [learning report](phase-reports/phase-01-robot-description.md) is
  written. Phases 0, 1 and 2 carry the tags `phase-0`, `phase-1` and `phase-2`. Still open: the
  Phase 1 demo GIF (recorded by the maintainer, Phase 1 report exercise 7) and the owner's own
  teleop map (Phase 2 report exercise 6).
- **Last updated:** 2026-12-12
- **What runs today** (on `main`): our own robot (revision C, safety yellow and charcoal) drives by
  keyboard (the teleop window) through ros2_control, in an empty Gazebo world or in the generated 30
  x 20 m warehouse (`world:=warehouse`), inside the `/robot1` namespace, with a 360° lidar puck on
  its deck, two low corner lidars, an IMU and EKF odometry in RViz. The same launch file runs it on
  mock hardware without a simulator. In the warehouse it maps with slam_toolbox
  (`localization:=slam`), localizes on the saved map with AMCL (`localization:=amcl`), and with
  `navigation:=true` Nav2 drives it to a goal pose sent from the command line or RViz, whose
  navigation view shows the costmaps, the path and the active safety field, or to a named location
  of the location registry with `ros2 run warehouse_ops navigate`; teleop overrides Nav2 through
  `twist_mux`, checked by the same safety fields, at 0.3 m/s at most while Nav2 runs; command-line
  tools check a map against the layout, drive scripted routes, measure localization and odometry
  against Gazebo's ground truth from a bag, measure what a run costs the laptop and how fast Gazebo
  runs, drive a frozen set of goal poses with Nav2 and judge the run from its bag, and override a
  goal by teleop and judge the stop and the hand-back to Nav2. The layout also gives the keep-out
  and speed masks of Nav2's costmap filters, checked by `masks`; with `navigation:=true` Nav2 plans
  round the keep-out zones and slows down to 0.3 or 0.5 m/s in the speed zones, and
  `speed_limit_guard` passes on only the zones' limits. The collision monitor reads all three
  lidars, and its six safety fields, sized for a 0.25 s reaction, grow with the command;
  `safety_scenarios` makes posts and boxes round the robot in Gazebo and judges each case from its
  own bag (every case on one launch with `--all`), and `evaluate_navigation` explains each STOP as
  needed or a nuisance. Gazebo runs with or without its window, and with a 1, 2 or 5 ms physics step
  for one launch. Measured in Gazebo: sensor rates 10 / 100 / 50 Hz, 0 scanner self-hits, wheel
  odometry within 0.01 % of ground truth over 10 m, EKF within 0.09-0.42 %; the saved map lies
  within 0.043 m and 0.015° of the layout; AMCL stays within 0.092 m of ground truth over a
  7-minute, 175 m drive, and within 0.090-0.0997 m over the 50 goals of two acceptance runs, where a
  third crossed 0.10 m once (0.104 m, 1 of 2825 poses), and within 0.084 m over the 50 goals of
  Phase 3b's acceptance run (stage S9); the IMU noise is within 3 % of `robot.yaml`; Nav2 reaches a
  goal 8.3 m away in under 10 s and stops within 0.07 m of it by ground truth, and reaches all 50
  goals of the frozen set (three runs), 0.06 m from them on average, with no stop by the collision
  monitor over 0.6 s; with the zones, the corner lidars and the safety fields it reaches all 50
  again (stage S9) without entering a keep-out zone or going over a speed cap, and a box that
  appears just inside the safety field stops the robot 71-141 ms later (limit 0.25 s), without
  contact.
- **How changes are checked (since 2026-11-07):** there are no automated tests, lint checks or
  CI, and every commit goes straight to `main`, without branches or pull requests
  ([ADR-008](decisions/ADR-008-develop-on-main-without-automated-tests.md)). A change is checked by
  building it and running the system ([CONTRIBUTING](../CONTRIBUTING.md#build-and-run)).

### Progress

| Milestone | Phase | Scope | Status |
|---|---|---|---|
| M0 Foundation | 0 | Repository, lint gates, CI, dev containers, ADRs | **done** ([report](phase-reports/phase-00-foundation.md)); tag `phase-0` (annotated, on 73820c9, 2026-11-05, also on `origin`); its CI and lint gates removed on 2026-11-07 (ADR-008) |
| M1 Core AMR (`v1.0.0`) | 1 | Robot description, ros2_control drive, lidar + IMU, EKF, first drive in Gazebo | **done**, merged 2026-11-05 ([report](phase-reports/phase-01-robot-description.md)); tag `phase-1` on 14cb789, the merge of pull request #2; demo GIF pending |
| | 2 | Warehouse world generated from a layout file, mapping, localization | **done** 2026-11-08 ([report](phase-reports/phase-02-warehouse-world.md)); tag `phase-2` on 7da18a4 |
| | 3a | Nav2 navigation: Nav2 per robot, a command line for named locations, a navigation benchmark, the physics step, teleop and Nav2 through `twist_mux` with a manual mode | **done** (2026-11-13 to 2026-12-06, tag `phase-3a`): stages S0-S5 (with the stall fix between S3b and S4), the acceptance runs (3a-runs, acceptance met), the documents (3a-docs: [report](phase-reports/phase-03a-nav2-navigation.md), ADR-009) and the review, build and demo (3a-close) |
| | 3b | Warehouse rules, safety and robot revision C: keep-out and speed zones, safety fields, two low corner lidars | **done** (2026-12-06 to 2026-12-13, tag `phase-3b`): S6a, the keep-out and speed masks; S6b, the costmap filters; S6c, the fixes for the costmap clears; S7, robot revision C (the corner lidars) and test bodies; S8a, the safety fields and turning in place (all 2026-12-06); S8b, stopping and dropped boxes; S8c, a trial split of `fast` by turn rate, measured and taken back, with no config change; and S9, the acceptance runs, acceptance met, and the GIF (all three 2026-12-12); S10, the documents ([report](phase-reports/phase-03b-zones-and-safety.md), ADR-010, 2026-12-12); and S11, the review, build and demo (2026-12-13) |
| | 4a | Interfaces + behaviour-tree task executor | planned |
| | 4b | Order manager, order generator, KPIs | planned |
| | 4c | Operator dashboard v1 (Flask): overview, orders, live map, live updates | planned |
| | 5 | Battery, autonomous docking, diagnostics | planned |
| | 6 | Core hardening and the `v1.0.0` release | planned |
| M2 Perception (`v2.0.0`) | 7 | ArUco fiducial perception (tote and dock tags) | planned |
| | 8 | Inventory patrol and discrepancy reports | planned |
| | 8b (optional) | Learned ML/DL perception, trained on Google Colab | planned (optional; research done, [design](PERCEPTION.md#5-method-2-learned-tote-detection)) |
| M3 Fleet (`v3.0.0`) | 9 | Multi-robot bring-up | planned |
| | 10 | Fleet manager v1, greedy task allocation | planned |
| | 11 | Auction allocation and aisle traffic control | planned |
| | 12 | Dashboard polish and the showcase scenario | planned |
| Stretch | 13 | Mobile manipulation | stretch |

This table follows [PROJECT_PLAN.md](PROJECT_PLAN.md) (version 2), which holds each phase's
scope and acceptance criteria; since 2026-11-29 its §5 describes Phase 3 as two parts, and since
2026-12-12 both as built, with their measured numbers: Phase 3a, and Phase 3b, whose deferred
items (the tote and what needs it) moved to Phase 4a.

## Features

Only features that exist on `main` are listed. Commands assume the
repository is cloned as `~/warehouse_ws` (its root is the colcon workspace, ADR-006) and a shell with only ROS 2 Jazzy and this workspace
sourced (the [Phase 1 report](phase-reports/phase-01-robot-description.md#before-you-start)
has a `wh_shell` function for that).

### Repository skeleton

- **What it is:** the files every professional repository needs before any code: licence,
  README, editor and git settings, and the list of third-party sources.
- **What it does:** `.editorconfig` gives every editor the same indentation and line endings;
  `.gitattributes` forces LF line endings and marks images, bags and models as binary;
  `.gitignore` keeps colcon output, bags, datasets and model weights out of git;
  `dependencies.repos` lists source dependencies
  that have no Jazzy binary (none yet) for `vcs import`.
- **How to use it:** nothing to run; editors and git pick these files up automatically. To
  import third-party sources: `vcs import --input dependencies.repos src`
  from the workspace root.
- **Where it lives:** `LICENSE` (Apache-2.0), `README.md`, `.editorconfig`, `.gitattributes`,
  `.gitignore`, `dependencies.repos`.

### Robot description (`warehouse_description`, revision C)

- **What it is:** our own tote-carrying AMR ([plan §2.6](PROJECT_PLAN.md#26-robot-design-d1),
  [ADR-005](decisions/ADR-005-custom-tote-amr.md)), described once in `config/robot.yaml` and
  turned into URDF by xacro. Revision C (since 2026-12-06, stage S7): the drivable base (rev A),
  the first sensors (rev B) and two low corner lidars (rev C).
- **What it does:** builds the robot for Gazebo (`hardware:=gz`) or for mock hardware without
  a simulator (`hardware:=mock`; `real` is reserved and refused): a 0.64 x 0.48 m, 35 kg
  differential-drive base with sphere wheel collisions and frictionless casters, a 360° lidar
  puck on the deck (`gpu_lidar`, scan plane 0.34 m, 10 Hz), two corner lidars in a groove round
  the body (front-left facing +45° and rear-right facing -135°, 264° each, scan plane 0.17 m,
  10 Hz) and an IMU (100 Hz) read through ros2_control. The body is safety yellow and charcoal, built from parts that are easy to tell
  apart: charcoal skirt and deck top, yellow panels, black bumpers, a grey tote tray, a red
  emergency-stop button and a green status light (its colour is one property, which Phase 9
  makes per robot); the groove is dark grey.
  Each coloured part is its own link, so RViz shows its colour too.
  `config/controllers.yaml` sets up `joint_state_broadcaster`, `diff_drive_controller` (hard
  limits in both directions of travel, unprefixed frames, no odometry transform) and
  `imu_sensor_broadcaster`. Every gz topic carries the robot namespace. No test checks the URDF
  or `controllers.yaml` against `robot.yaml` any more: check a change with the commands below
  and by running the robot
  ([warehouse_description README](../src/warehouse_description/README.md#checking-a-change)).
  Since 2026-11-16 (stage S2b), `robot.yaml` also holds the inputs of the collision monitor's
  safety fields (`safety`: reaction time 0.25 s, stop margin 0.05 m, rotation margin 0.08 m),
  `robot_config` has the fields' sweep model, and `ros2 run warehouse_description
  safety_fields` prints, for each of the six bands, what its polygon must cover next to the
  polygon in `nav2_params.yaml` and the spare on each side. It is a table without a verdict:
  every spare is at least 0 (the smallest, 0.1 mm, at the rear of `aisle`), and every command
  Nav2, the base or the teleop window can send falls in a band. Since stage S8a it also prints
  the scans the monitor reads, matched to the lidars of `robot.yaml` with their planes (0.34 m
  and 0.17 m), each band's points as configured (check H10 compares them with the running
  monitor), and the band each key of teleop_twist_keyboard selects. Since the goal-end stage
  (2026-12-06) it also shows that any command at all falls in a band: `catch_all`'s band has no
  bounds, and its need comes from the band cut to the base's limits. Since stage S7 (2026-12-06)
  `robot.yaml` also holds the groove and Nav2's operating limits (`operating_limits`: 1.0 m/s,
  1.0 rad/s, braking 1.0 m/s²), the one source of the top speed and braking that the speed
  zones' masks are sized from, and `robot_config` reads every `lidar_*` block into one list
  (`lidars`) and checks the new keys. No lidar sees the robot itself: 0 points within the
  outline + 0.01 m, standing 10 s and while driving 28 m.
- **How to use it:** the launch files load it. To look at the URDF yourself:

  ```bash
  xacro $(ros2 pkg prefix warehouse_description)/share/warehouse_description/urdf/robot.urdf.xacro \
    namespace:=robot1 hardware:=gz > /tmp/robot.urdf
  check_urdf /tmp/robot.urdf          # prints the link tree
  ros2 run warehouse_description safety_fields   # the safety fields' derivation, as a table
  ```

- **Where it lives:** `warehouse_description/` (`config/`, `urdf/`, `warehouse_description/`);
  the README has the mass budget, the design notes and what each column of `safety_fields`
  means.

### Gazebo world and robot spawning (`warehouse_gazebo`)

- **What it is:** the simulator side: worlds, spawning, and the bridge between Gazebo and ROS
  topics.
- **What it does:** `gazebo.launch.py` starts Gazebo Harmonic with a world (headless or with a
  window) and bridges `/clock` once per world. It runs `gz sim` directly rather than through a
  shell, so one Ctrl-C (SIGINT) stops it. `gz_gui:=false` runs the Gazebo server without its
  window (since 2026-11-13; in `sim.launch.py` RViz stays on, while `headless:=true` turns both
  off). `physics_step:=0.001`, `0.002` or `0.005` runs one launch with that physics step: the
  world is copied into the launch's log directory with the new `<max_step_size>`, and any other
  value (4 ms, say) stops the launch before Gazebo starts, because the step must divide the
  10 ms period of the controller manager and the IMU. The world files keep 1 ms: stage S4
  (2026-11-28) found the EKF's odometry failing at 2 and 5 ms (log, 2026-11-28).
  `spawn_robot.launch.py` spawns a robot from its
  `robot_description` and bridges its three scans, `scan`, `scan_corner_fl` and
  `scan_corner_rr` (sensor-data QoS; the corner ones since S7), and `ground_truth/odom` (for
  the test tools and evaluation only). Two worlds: `empty` and `warehouse`, which
  `warehouse_layout` generates (next entry).
- **How to use it:** normally through `warehouse_bringup`'s `sim.launch.py`. On its own:
  `ros2 launch warehouse_gazebo gazebo.launch.py headless:=true`, or with
  `world:=warehouse physics_step:=0.002`. Measured on 2026-11-13, the robot standing headless:
  real-time factor 1.00 at 1, 2 and 5 ms, and Gazebo reported steps of exactly 1, 2 and 5 ms.
  Measured on 2026-11-28 with Nav2 driving goals 1-20: real-time factor 1.000 at every step, the
  run costing 2.96, 1.77 and 1.28 cores at 1, 2 and 5 ms
  ([warehouse_gazebo](../src/warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)).
- **Where it lives:** `warehouse_gazebo/` (`launch/`, `worlds/empty.sdf`,
  `worlds/warehouse.sdf` (generated), `config/robot_bridge.yaml`).

### Warehouse layout and the generated world (`warehouse_layout`)

- **What it is:** the warehouse described in one file, `config/layout.yaml` (plan D8), and the
  pure-Python package that checks it and generates everything else from it. The robot's size
  comes from `robot.yaml` through `warehouse_description.robot_config`.
- **What it does:** a 30 x 20 m hall with 4 pick aisles in 2 blocks (8 shelf rows A-H, 414
  slots), a packing station, 3 charging docks, spawn poses for 3 robots and an open handling
  floor in the east; plain uniform racks with no totes until Phase 7. It checks the layout
  against a schema and 9 fit rules (aisle width for the robot, everything the lidar must see
  solid up to 0.40 m, pick poses clear of shelves, ...), draws a to-scale preview, and
  generates committed files: the Gazebo world (`warehouse_gazebo/worlds/warehouse.sdf`,
  31 static models), the location registry (`generated/locations.yaml`: slots, 36 pick poses,
  docks, the drop point, spawns), the expected inventory (`generated/expected_inventory.yaml`:
  207 totes, seed 2, data for Phase 8) and, since 2026-12-06, the keep-out and speed masks
  ([below](#keep-out-and-speed-masks-warehouse_layout-since-2026-12-06)). The output is
  byte-identical run to run, and
  `generate --check` fails when a committed file is stale. `sim.launch.py world:=warehouse`
  spawns each robot at its spawn pose from the registry; values given on the command line win.
  Measured in Gazebo: spawn pose exact, controllers active, scan at 10 Hz with ranges within
  2 cm of the layout, real-time factor 1.01.
- **How to use it:**

  ```bash
  ros2 run warehouse_layout preview --out /tmp/layout.png    # picture + one PASS/FAIL line per rule
  ros2 run warehouse_layout generate                         # after editing layout.yaml (from ~/warehouse_ws)
  ros2 run warehouse_layout generate --check                 # exit 1 if a generated file is stale
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse
  ```

- **Where it lives:** `warehouse_layout/` (`config/layout.yaml`, `warehouse_layout/`,
  `generated/`); its README has the schema, the fit rules and the edit workflow, and
  `warehouse_bringup`'s README explains where each robot spawns.

### Odometry EKF (`warehouse_navigation`)

- **What it is:** a `robot_localization` extended Kalman filter, the robot's odometry
  ([ADR-005](decisions/ADR-005-custom-tote-amr.md), plan D3).
- **What it does:** fuses the wheel odometry (forward speed, the diff drive's zero sideways
  speed, yaw rate) with the IMU yaw rate, and publishes `odom` and the transform
  `odom -> base_footprint`. Over a 10 m drive in Gazebo its end point is within 0.09-0.42 % of
  ground truth (limit 1 %), over a 360° turn within 0.05 % (limit 2 %). The wheel odometry
  alone is closer (0.01 %): in Gazebo the controller's reported speed reads about 0.2 % high,
  and the EKF integrates that speed (Phase 1 report, concept 9). On mock hardware the IMU
  reports no turning, so there the EKF follows straight driving only.
- **How to use it:** it starts with every robot. Watch it with
  `ros2 topic echo /robot1/odom --field pose.pose`.
- **Where it lives:** `warehouse_navigation/config/ekf.yaml`,
  `warehouse_navigation/launch/ekf.launch.py`. SLAM and AMCL (Phase 2, the entries below) live in
  the same package; Nav2 joins them in Phase 3.

### Map tools (`warehouse_layout`)

- **What it is:** two commands that connect the layout with maps: `rasterize` draws the map an
  ideal SLAM run would make, and `check_map` measures how well a saved map lines up with the
  layout (plan F5, P2-D13).
- **What it does:** `rasterize` cuts every solid of `layout.yaml` at the lidar's scan plane
  (0.34 m) and writes a map in map_server's format (YAML and PGM, 0.05 m cells, map frame = world
  frame, yaw 0): the faces the lidar can see occupied, the hall floor free, the inside of solids
  and the space behind the walls unknown (636 x 428 cells, 6473 occupied). It is the fallback
  map of plan risk R6 and the grid of the Phase 3 masks. `check_map` fits a map's occupied cells
  to those faces (point-to-plane ICP) and prints one `[PASS]` or `[FAIL]` line per mapping limit:
  best-fit offset ≤ 0.05 m, rotation ≤ 0.2°, 95 % of occupied cells within 0.10 m of a face, at
  most 1 % farther than 0.25 m (ghost walls), origin yaw 0. `--overlay` draws the map over the
  layout. Measured: the rasterized map fits within 0.001 m, a copy shifted by 0.15 m fails with
  0.150 m, and the committed SLAM map passes with 0.043 m and 0.015°.
- **How to use it:**

  ```bash
  ros2 run warehouse_layout rasterize --out /tmp/layout_map     # writes layout_map.yaml and .pgm
  ros2 run warehouse_layout check_map src/warehouse_navigation/maps/warehouse.yaml \
    --overlay /tmp/overlay.png                                   # 5 [PASS] lines, exit 0
  ```

- **Where it lives:** `warehouse_layout/warehouse_layout/` (`rasterize.py`, `check_map.py`,
  `occupancy.py`); the package README's "Map tools" section explains the map files and the fit.

### Keep-out and speed masks (`warehouse_layout`, since 2026-12-06)

- **What it is:** the three masks of Nav2's costmap filters, made from the layout's zones (plan
  §3.3, stage S6a): `keepout_global` for the planner, `keepout_local` for the controller's
  footprint check, and `speed`. `generate` writes them as map files (YAML and PGM) into
  `warehouse_navigation/masks/`, committed like the world, and the `masks` command checks them.
- **What it does:** the planning mask is lethal within a core of 0.65 m round each keep-out zone
  (padded corner radius 0.456 + localization 0.10 + one cell diagonal 0.071 = 0.627 m, rounded up
  to a whole cell) and falls from 99 to 1 over a 0.30 m ramp beyond it; the controller mask is
  lethal within 0.10 m; the speed mask holds 30 within 0.80 m of the two 0.3 m/s zones and 50
  within 0.70 m of the eight pick-aisle zones (braking from Nav2's 1.0 m/s at 1.0 m/s², plus
  0.20 s of filter latency and the localization error). The two keep-out masks nest: from any
  cell outside the core the robot turns in place clear of the controller mask (smallest gap
  0.500 m against a 0.456 m corner radius). All three use the layout's grid (636 x 428 cells of
  0.05 m); the planning and speed masks are in scale mode, the controller mask trinary.
  `masks` prints one `[PASS]`/`[FAIL]` line per rule (zones, core, ramp, controller, nesting,
  speed, files, goal poses, connectivity); `--report` adds the margins with their derivation,
  each mask's grid and the SHA-256 of its cells (which the by-hand check H9 compares with the
  published masks), and the 46 registry poses against the masks; `--overlay` draws the masks
  over the SLAM map. Inputs: `zones.margins` in `layout.yaml`, and `robot.yaml` with Nav2's top
  speed and braking (`operating_limits`, since S7; `generate` and `masks` stop while the velocity
  smoother in `warehouse_navigation/config/nav2_params.yaml` repeats other values). Since S6b
  Nav2's costmap filters
  load them ([below](#keep-out-and-speed-zones-in-nav2-warehouse_navigation-since-2026-12-06)).
- **How to use it:**

  ```bash
  ros2 run warehouse_layout generate                          # writes the masks with the rest
  ros2 run warehouse_layout masks --report                    # 9 [PASS] lines, exit 0
  ros2 run warehouse_layout masks --overlay /tmp/masks.png
  ```

- **Where it lives:** `warehouse_layout/warehouse_layout/` (`masks.py`, `mask_report.py`), the
  files in `warehouse_navigation/masks/`; the `warehouse_layout` README's
  [keep-out and speed masks](../src/warehouse_layout/README.md#the-keepout-and-speed-masks)
  section explains the two masks, the margins and the rules.

### SLAM mapping (`warehouse_navigation`, slam_toolbox)

- **What it is:** online, asynchronous SLAM with slam_toolbox 2.8.5: the robot builds the map of
  the warehouse while it drives. It made the map AMCL uses.
- **What it does:** `localization:=slam` adds slam_toolbox to the robot's namespace, configured
  and activated by launch events (no lifecycle manager). It reads `/robot1/scan`, publishes
  `map -> odom` on `/robot1/tf` and the map on `/map` every 2 s, which RViz (`map.rviz`) shows
  growing. Its configuration is slam_toolbox's own sample with every key written out and each
  change explained in the package README. The committed map `maps/warehouse.{yaml,pgm}` (611 x 403 cells of 0.05 m)
  was made on the scripted survey route: 175.6 m in 9 min 40 s, real-time factor 0.999;
  `check_map` 0.043 m, 0.015°, P95 0.055 m, no ghost walls. It is the best of three runs made
  the same way; one missed the offset limit by 4 mm.
- **How to use it:** each command in its own terminal; `maps/README.md` has the full procedure
  with the recorder:

  ```bash
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=slam
  ros2 lifecycle get /robot1/slam_toolbox                       # active [3]
  ros2 run warehouse_system_tests drive_route --route survey --speed 0.4 --turn-rate 0.2
  ros2 run nav2_map_server map_saver_cli -f /tmp/my_map -t /map --fmt pgm \
    --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0
  ros2 run warehouse_layout check_map /tmp/my_map.yaml --overlay /tmp/my_overlay.png
  ```

- **Where it lives:** `warehouse_navigation/` (`config/slam_toolbox.yaml`,
  `launch/slam.launch.py`, `maps/` with its README: how the map was made, every run's numbers,
  how to make it again).

### AMCL localization (`warehouse_navigation`)

- **What it is:** Nav2's AMCL (adaptive Monte Carlo localization), a particle filter that keeps
  the robot's pose on the saved map, with `map_server` serving the map.
- **What it does:** `localization:=amcl` starts `map_server` and its lifecycle manager in `/` (the
  map on `/map`, reliable and transient local, so a late subscriber still gets it), and AMCL and
  its lifecycle manager in `/robot1`, starting at the spawn pose. AMCL publishes `map -> odom` on
  `/robot1/tf`, `amcl_pose` and `particle_cloud`. `map_server` is active 1.5-1.7 s and AMCL
  2.4-4.9 s after the launch. Tuned on the evaluation: 240 beams per scan and odometry noise 0.02 (Nav2's sample: 60
  and 0.2). Measured on the survey route at 0.5 m/s, started (0.3, -0.3) m and 8° off: converged
  after 0.78 m, then within 0.092 m of ground truth (mean 0.024 m) for 7 min 07 s; a repeat run
  converged after 1.22 m and stayed within 0.090 m. With Nav2 driving (Phase 3a's acceptance runs,
  three runs of 50 goals, AMCL in Nav2's container): mean 0.028-0.029 m, at most 0.090 m and
  0.0997 m in two runs, and in the third one pose of 2825 at 0.104 m, over the 0.10 m limit. The
  margin is thin; Phase 3a records it as information, and Phase 3b judges AMCL with the zones and
  the safety fields.
- **How to use it:**

  ```bash
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl
  ros2 lifecycle get /map_server && ros2 lifecycle get /robot1/amcl   # active [3] both
  ros2 run tf2_ros tf2_echo map base_footprint \
    --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
  ```

  In RViz, the "2D Pose Estimate" tool puts AMCL somewhere else; drive and watch the particle
  cloud find the robot again. `map:=` serves another map, for example the rasterized one.
- **Where it lives:** `warehouse_navigation/` (`config/amcl.yaml`, `config/map_server.yaml`,
  `launch/localization.launch.py`, `launch/map_server.launch.py`); the README explains the
  frames, scopes, QoS, lifecycle and every changed parameter.

### Nav2 navigation (`warehouse_navigation`, since 2026-11-16)

- **What it is:** Nav2 1.3.13 for one robot, in the robot scope (plan D20): give it a goal pose
  on the map and it plans a path, follows it and stops there. Stages S2a and S2b of Phase 3a;
  S3a added a command line for named locations ([below](#navigation-command-line-warehouse_ops-since-2026-11-16)),
  S5 twist_mux in front of the collision monitor ([below](#command-arbitration-twist_mux-and-the-manual-mode-since-2026-11-29)),
  S6b the keep-out and speed zones ([below](#keep-out-and-speed-zones-in-nav2-warehouse_navigation-since-2026-12-06)),
  and S7 the corner lidars, whose scans both costmaps' voxel layers and the collision monitor read
  next to the puck's (AMCL reads only the puck's).
- **What it does:** `navigation:=true` starts one process per robot, `/robot1/nav2_container`
  (a `component_container_isolated`), and loads into it AMCL and its lifecycle manager (from
  `localization.launch.py`, whose new `container` argument makes them components) and the ten
  servers of `nav2_bringup`'s `navigation_launch.py` with their manager. Smac 2D plans; the
  Rotation Shim turns in place and Regulated Pure Pursuit follows at 20 Hz; the velocity
  smoother holds 1.0 m/s and 1.0 rad/s; the collision monitor stops the robot with six stop
  fields chosen by the commanded speed, each sized for the fastest commands of its band and a
  0.25 s reaction time, with its derivation as a comment (stage S8a); in stage S8b it stopped
  the robot for a box in every case, at most 54 ms after a standing box entered the field and at
  most 142 ms after a box appeared inside it during a goal, with no contact
  ([measured](../src/warehouse_system_tests/README.md#safety-scenarios)); since stage S7 it reads
  all three scans. Every command topic carries `TwistStamped`, and the smoother stamps
  each command it sends, so the command the base holds stays well inside its 0.15 s timeout. Nav2
  never reverses: the behaviour trees are copies of Nav2's defaults without the back-up
  recovery. `navigation.launch.py` replaces `<robot_namespace>` in `config/nav2_params.yaml`,
  writes in the footprint from `robot.yaml` and the tree paths, and gives the processed file to
  the container too, because the costmaps read only the process's own parameter file. Measured
  in headless Gazebo on 2026-11-16, two runs: all 14 lifecycle nodes active 19.3 s and 12.0 s
  after the launch; a goal 8.3 m away reached in 9.6 s and 9.7 s, ground truth then 0.070 m and
  0.065 m, 0.041 rad and 0.038 rad from it. In the recorded run: up to 1.00 m/s, never in
  reverse, the command the base held at most 0.071 s old, real-time factor 1.00, the container
  0.89 cores. One Ctrl-C stops everything in 6-11 s: launch ends the container, which does not
  finish its own shutdown (a known teardown problem, also seen in the PC assessment).
  Stage S2b (2026-11-16) added RViz's navigation view, `nav.rviz` (in `warehouse_bringup`), and
  the checks by hand H1-H7 in the README: each check's exact command and the output it must
  print, with what the known wrong values mean. Run as written on the launch below, all seven
  printed the stated values (all 14 lifecycle nodes active 11.4 s and 12.4 s after the launch).
  With a scratch parameter file whose local costmap misspells `footprint_padding`, H2 printed
  Nav2's silent default `0.009999999776482582` for the local costmap and `0.04` for the global
  one. One `PoseStamped` on `/robot1/goal_pose`, what RViz's "2D Goal Pose" sends, drove the
  robot to (8.2, 1.5): `SUCCEEDED` in three runs, 0.060-0.074 m and 0.067-0.095 rad from the goal
  by ground truth. The stall fix (2026-11-17) changed three of Regulated Pure Pursuit's values:
  curves tighter than 1.25 m and the stretches within 0.7 m of an obstacle are now driven at
  0.5 m/s or less, so the collision monitor's large field for 0.5-1.0 m/s no longer stops the
  robot at aisle mouths and row ends ([log](#ideas-and-decisions-log), 2026-11-17). Still open:
  on a diagonal approach to the packing counter (`drop_pack_1`) the monitor holds the robot for
  up to 19 s at a time ([measured](../src/warehouse_system_tests/README.md#measured-after-the-stall-fix)).
- **How to use it:**

  ```bash
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
  ros2 lifecycle get                                     # every line active [3]
  ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: 8.2, y: 1.5}, orientation: {w: 1.0}}}}"
  ```

  Or click a goal with RViz's "2D Goal Pose". Read the configuration back from the running
  nodes rather than from the file: the README's
  [Checking Nav2 by hand](../src/warehouse_navigation/README.md#checking-nav2-by-hand) lists the
  commands, run with the robot standing and without RViz. Teleop overrides Nav2 through
  twist_mux; cancel a goal before driving by hand for longer than a few seconds, or the progress
  checker fails it.
- **Where it lives:** `warehouse_navigation/` (`config/nav2_params.yaml`, `behavior_trees/`,
  `launch/navigation.launch.py`, `launch/localization.launch.py`); the README's "Navigation with
  Nav2" section explains what runs, the velocity chain, the parameter route, the trees and the
  fields, and lists the checks by hand. Why it is built this way:
  [ADR-009](decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md); the
  concepts, the problems and exercises: the
  [Phase 3a report](phase-reports/phase-03a-nav2-navigation.md).

### Keep-out and speed zones in Nav2 (`warehouse_navigation`, since 2026-12-06)

- **What it is:** Nav2's costmap filters, which read the masks of S6a
  ([above](#keep-out-and-speed-masks-warehouse_layout-since-2026-12-06)), keep the robot out of
  the six keep-out zones and slow in the ten speed zones (plan §3.3, stage S6b of Phase 3b).
- **What it does:** with `navigation:=true`, `costmap_filters.launch.py` starts
  `/filter_container` (a `component_container_isolated`) in the system scope. In it run a mask
  server and a filter info server for each mask, six servers with a lifecycle manager of their
  own, all on latched, absolute topics such as `/keepout_global_filter_mask`. The global
  costmap's KeepoutFilter reads the planning mask, so Smac plans round each zone's 0.65 m core
  and keeps off its ramp where there is room. The local costmap's KeepoutFilter reads the
  controller mask (each zone grown 0.10 m) for RPP's footprint check; its `override_lethal_cost`
  lets the robot drive out of a zone it clipped. The local costmap's SpeedFilter publishes the
  limit on `/robot1/speed_limit_raw` (0.3 or 0.5 m/s, 0.0 for none); `speed_limit_guard` (stage
  S6c) passes it on to `/robot1/speed_limit`, and RPP drives no faster. The guard passes on only
  the zones' own limits: a clear of the local costmap resets the SpeedFilter, which can then send
  30 or 50 m/s for one update, and the guard sends 0.3 m/s instead. The trees' costmap clears
  wait 100 ms for their answer instead of 20 ms (S6c). The launch's `masks` argument serves
  another folder of masks. Measured headless on 2026-12-06:
  - **Checks by hand:** H1 printed the 20 lifecycle nodes active 17 s after the launch. H9
    printed the info messages (types 0, 0 and 2; multipliers 1.0, 1.0 and 0.01, which prints as
    0.009999999776482582), the three grids, whose cell hashes equal `masks --report`'s, the
    filters' parameters, and one publisher and one subscriber on `/robot1/speed_limit`.
  - **A goal past the forklift area**, (25.0, 10.25): `SUCCEEDED` in 48.6 s. `speed_limit`
    printed 0.3 for the packing area and the staff crossing, 0.5 three times at the ends of pick
    aisles 3 and 4, and 0.0 after each. The path bent round the forklift area, the outline
    0.72 m from it.
  - **Goals 1-20:** 20 of 20, and 9 of 9 checks with the zones judged. There was no keepout entry
    (the outline at least 0.87 m from a zone, the centre at least 0.51 m outside every core), no
    speed over the cap in the 6 speed zones entered, and no `Pose is in keepout zone`. The goals
    took 616.3 s against 447.6 s in S5 over the same 316.2 m, 44 % of it under a limit.
    `filter_container` used 0.42 cores, the run 3.98.
  - **A goal inside the forklift area**, (25.0, 6.5): `FAILED` with 208 `NO_VALID_PATH` and exit
    code 1 after 23.9 s, 23.8 s of it recoveries. The robot only turned in place, its outline at
    least 0.80 m from the area.

  - **After the clear fixes (S6c):** with the robot driving through the zones and the local
    costmap cleared 88 times, the SpeedFilter published 30 or 50 m/s 22 times, and the robot was
    commanded up to 0.075 m/s over a cap; with the guard, over 65 clears, `speed_limit` carried only 0.0,
    0.3 and 0.5, and nothing went over a cap. A local clear takes 13-28 ms, longer than the
    about 15 ms the tree's 20 ms timeout lets it see; with 100 ms the forklift goal's 11 clears
    passed. Goals 1-20 again: 20 of 20, 9 of 9 checks, no recovery, RTF 0.999.

  Accepted in the goal-end stage (2026-12-06, option (e)), no longer open: in one of the three
  runs of goals 1-20 with the zones the robot turned back and forth at a goal it had come to
  slowly, until the progress checker failed (goals 2 and 7 of S6b's run); by the goal-end stage it
  had happened 6 times in 10 runs. The setting tried against it, the shim's
  `rotate_to_heading_once: true`, did not stop it (3 times in a targeted run of 28 goals, as
  without it), and it makes the robot loop forward instead of turning in place when its path
  starts behind it, so it stays off; the options and the numbers are in the
  [`warehouse_system_tests` README](../src/warehouse_system_tests/README.md#measured-at-the-goal-end-goal-end-stage).
- **How to use it:**

  ```bash
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
  ros2 topic echo /robot1/speed_limit                    # second terminal, before the robot moves
  ros2 run warehouse_ops navigate --pose 25.0 10.25 0    # past the forklift area: 0.3, 0.0, ...
  ros2 run warehouse_ops navigate --pose 25.0 6.5 0      # inside it: FAILED, 208 NO_VALID_PATH
  ```

  RViz's navigation view draws the planning keep-out mask and the speed mask over the map. H9
  in the README checks the servers, the masks and the filters' parameters on the running nodes.
- **Where it lives:** `warehouse_navigation/` (`config/costmap_filters.yaml`,
  `launch/costmap_filters.launch.py`, the costmaps' `filters` in `config/nav2_params.yaml`, the
  masks in `masks/`, `scripts/speed_limit_guard`, started by `launch/navigation.launch.py`, and
  the clears' `server_timeout` in `behavior_trees/`). The README's
  [Keep-out and speed zones](../src/warehouse_navigation/README.md#keep-out-and-speed-zones)
  section explains the masks, the servers, the filters and the measured drives.
  `evaluate_navigation` judges the zones in every run whose costmaps ran filters. The
  [Phase 3b report](phase-reports/phase-03b-zones-and-safety.md) teaches how the filters, the
  masks and the speed limit work, with exercises, and
  [ADR-010](decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md)
  records why they were built this way.

### Navigation command line (`warehouse_ops`, since 2026-11-16)

- **What it is:** `ros2 run warehouse_ops navigate`, the operator's command line for Nav2
  (stage S3a of Phase 3a): it sends the robot to named locations of the location registry, or to
  poses on the map. An operator tool, in a new package `warehouse_ops`: it never reads ground
  truth (plan P3-D21).
- **What it does:** `--list` prints the registry's 46 named poses by kind (3 spawn, 36 pick,
  1 drop, 3 dock staging, 3 docked, each marked "docking only") without a ROS graph. `--to
  LOCATION` and `--pose X Y YAW` (yaw in radians) give the goals, repeatable and in order: by
  default one `NavigateToPose` goal each, sent once the one before succeeded; `--through` makes
  them one `NavigateThroughPoses` goal, `--waypoints` one `FollowWaypoints` goal. Docked poses
  are refused (exit 2): the docking server drives there (Phase 5). Before the first goal the tool
  checks for up to 60 s that AMCL is active and has published `amcl_pose` and that the navigator
  is active, then calls `BasicNavigator.waitUntilNav2Active(localizer='robot_localization')`.
  With the default localizer, `'amcl'`, BasicNavigator publishes an initial pose at the origin
  until AMCL answers, which would move AMCL's estimate of a robot standing anywhere else; the
  tool never publishes on `initialpose`. It prints a feedback line a second, the result with
  Nav2's error code and its name, and for `START_OCCUPIED` "the robot stands in a keepout margin
  or an obstacle: drive it out by hand". Exit codes: 0 succeeded, 1 failed, 2 usage, 130
  Ctrl-C. The first Ctrl-C cancels the goal and waits until Nav2 confirms it; a second one
  leaves at once. Measured in two headless runs on 2026-11-16: `--to pick_2_03` from the spawn
  succeeded, 0.013 m and 0.020 m, 0.033 rad and 0.057 rad from the pose by ground truth; a Ctrl-C
  at 1.0 m/s ended the goal `CANCELED` 146 ms and 77 ms after the signal, the robot stood (below
  0.05 m/s) 1.18 s and 1.09 s after it, and the tool exited with 130; `--pose 4.15 5.0 0`,
  inside the shelves, ended `FAILED` with 208 `NO_VALID_PATH` after 22-23 s, exit 1;
  `initialpose` stayed silent through 19 `navigate` runs. After `--to pick_1_01`, `--to
  drop_pack_1` succeeded in the second run but failed in the first (105
  `FAILED_TO_MAKE_PROGRESS`), because the collision monitor kept stopping the robot by the
  packing counter (see the [log](#ideas-and-decisions-log), 2026-11-16, stage S3a).
- **How to use it:** `--list` needs only the workspace sourced; the goals need the simulation
  with Nav2:

  ```bash
  ros2 run warehouse_ops navigate --list
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
  ros2 run warehouse_ops navigate --to pick_2_03                    # in a second terminal
  ros2 run warehouse_ops navigate --to pick_1_01 --to drop_pack_1   # one goal after the other
  ros2 run warehouse_ops navigate --pose 8.2 1.5 0                  # x and y in m, yaw in rad
  ```

  Teleop overrides Nav2 through twist_mux while a goal runs; stop `navigate` (Ctrl-C) before
  driving by hand for longer than a few seconds, or the progress checker fails the goal.
- **Where it lives:** `warehouse_ops/` (`warehouse_ops/navigate.py`, `warehouse_ops/locations.py`);
  its README explains every option, the checks before the first goal and the localizer trap,
  the error codes, the exit codes and how Ctrl-C works.

### Command arbitration (`twist_mux`) and the manual mode (since 2026-11-29)

- **What it is:** one path for every motion command (stage S5 of Phase 3a, plan P3-D13 and
  P3-D14): teleop and Nav2 both send to `twist_mux`, which forwards teleop's commands over
  Nav2's. With navigation its output goes to Nav2's collision monitor, so the safety fields check
  teleop's commands as well as Nav2's. While Nav2 runs, the teleop window drives in a manual mode
  capped at 0.3 m/s (the owner's answer Q2 (b)).
- **What it does:** `robot.launch.py` starts `twist_mux` in the robot's namespace for every
  hardware, configured by `warehouse_bringup/config/twist_mux.yaml`: `cmd_vel_teleop` with
  priority 100 over Nav2's `cmd_vel_smoothed` with priority 10, both with a 0.5 s timeout,
  stamped. Its output is remapped to `cmd_vel` without navigation and to `cmd_vel_mux` with it,
  and the collision monitor reads `cmd_vel_mux`. Teleop takes the robot with its first command,
  and Nav2 drives on half a second after teleop's last one. The teleop window publishes on
  `cmd_vel_teleop` (reliable, keep last 1), never reverses faster than 0.3 m/s
  (`max_reverse_speed`), and while Nav2's collision monitor exists in its namespace caps forward
  and reverse at 0.3 m/s (`manual_mode_speed`); its top line says which mode is on. Before it
  sends anything, it waits until its view of the ROS graph has stopped changing for 3 s, so
  that slow DDS discovery does not make it miss Nav2 or take Gazebo for mock hardware.
  `--ros-args -r cmd_vel_teleop:=cmd_vel` bypasses the mux and the monitor, for when the
  monitor is not active (Nav2's start-up, a bond reset), when teleop through the mux does
  nothing. `drive_route --cmd-topic` picks its topic and refuses `cmd_vel` while the collision
  monitor runs; `safety_scenarios mux_override` measures an override. Measured in headless Gazebo on
  2026-11-29: 2 s of teleop zero commands during a goal, starting at 0.96 m/s, stopped the robot
  in 0.72 s (limit 0.8 s), Nav2's commands reached the base again 0.53 s after the last one
  (limit 0.7 s), and the goal succeeded; at its top speed of 1.20 m/s the window sent 0.30 m/s
  with Nav2 and 1.20 m/s without, -0.30 m/s backward in both; holding ↑ for 2 s during a goal
  drove the robot at 0.300 m/s, then Nav2 drove on; goals 1-20 with twist_mux in the chain:
  20 of 20 in two runs, 6 of 6 checks each, held command age p99.9 0.081 and
  0.082 s, at most 0.082 s, as in S4; RTF 1.000 and 0.998. Run 1 held the robot 10.1 s at goal
  10, the stall the stall fix left open (a straight approach towards a wall, here 0.70 m from the
  goal), before a recovery; run 2 held it 0.7 s there, as every earlier run did; twist_mux itself uses about 0.07 cores.
- **How to use it:**

  ```bash
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
  # in a second terminal, the robot at its spawn: an override, judged from its own bag
  ros2 run warehouse_system_tests safety_scenarios mux_override
  # the teleop window, in its manual mode; in a third terminal a goal, and while the robot
  # drives, hold the up arrow for 2 s: teleop drives at 0.3 m/s, then Nav2 drives on
  ros2 run warehouse_bringup teleop_window
  ros2 run warehouse_ops navigate --to spawn_robot1
  ```

  `drive_route --cmd-topic cmd_vel_teleop` drives a route through the mux. The
  `warehouse_navigation` README's check H8 reads the chain back from the running system.
- **Where it lives:** `warehouse_bringup/` (`config/twist_mux.yaml`, `launch/robot.launch.py`,
  the teleop window in `warehouse_bringup/`; README "Driving with teleop"),
  `warehouse_navigation/config/nav2_params.yaml` (the monitor's input; README check H8),
  `warehouse_system_tests/` (`route_driver.py`, `safety_scenarios.py`).

### Simulation bring-up (`warehouse_bringup`)

- **What it is:** the top-level launch files, the entry point of every demo.
- **What it does:** `sim.launch.py` starts Gazebo, one robot in its namespace and RViz, and sets
  `use_sim_time` for all of them; with `hardware:=mock` it runs the same robot stack on mock
  hardware, without a simulator. `robot.launch.py` is the robot itself: `robot_state_publisher`,
  the controller manager, the three controllers, the EKF and (since 2026-11-29) `twist_mux`
  ([Command arbitration](#command-arbitration-twist_mux-and-the-manual-mode-since-2026-11-29))
  inside `/<namespace>`, with the robot's transforms on `/<namespace>/tf`. It sets `use_sim_time`
  and an absolute namespace itself, so it also runs on its own next to `gazebo.launch.py` or inside
  a fleet launch (Phase 9). `localization:=slam` adds slam_toolbox to the robot;
  `localization:=amcl` adds AMCL to the robot and the map server (the `map:=` file, by default the
  committed warehouse map) in the system scope. RViz then opens `map.rviz` (fixed frame `map`)
  instead of `robot.rviz` (fixed frame `odom`). `navigation:=true` (since 2026-11-16) adds Nav2
  with AMCL in one container ([Nav2
  navigation](#nav2-navigation-warehouse_navigation-since-2026-11-16)): it implies
  `localization:=amcl`, refuses `slam`, and `params_file:=` swaps its parameter file. RViz then
  opens `nav.rviz` (since 2026-11-16, stage S2b): the map, both costmaps, the path, the footprint,
  the collision monitor's active field and the points it checks, the scan and AMCL's particles,
  with the "2D Pose Estimate", "2D Goal Pose" and "Publish Point" tools on relative topics and
  Nav2's own panel. `sim.launch.py` remaps `/goal_pose` and `/clicked_point` into the namespace, as
  Nav2's own launch does for a namespaced RViz. Mock hardware has no lidar, so it refuses all three
  before anything starts.
- **How to use it:** from `~/warehouse_ws`:

  ```bash
  source /opt/ros/jazzy/setup.bash
  rosdep install --from-paths src --ignore-src -y
  colcon build --symlink-install && source install/setup.bash
  ros2 launch warehouse_bringup sim.launch.py                   # Gazebo + RViz, robot in /robot1
  ros2 launch warehouse_bringup sim.launch.py headless:=true    # no windows
  ros2 launch warehouse_bringup sim.launch.py gz_gui:=false     # RViz without the Gazebo window
  ros2 launch warehouse_bringup sim.launch.py physics_step:=0.002   # 2 ms physics steps
  ros2 launch warehouse_bringup sim.launch.py hardware:=mock    # no simulator
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=slam   # map
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl   # localize
  ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false   # Nav2
  ros2 control list_controllers -c /robot1/controller_manager   # three controllers, all active
  ```

  Check a change with these commands and the others in
  [Checking the robot by hand](../src/warehouse_bringup/README.md#checking-the-robot-by-hand).
- **Where it lives:** `warehouse_bringup/` (`launch/`, `config/twist_mux.yaml`,
  `rviz/robot.rviz`, `rviz/map.rviz`, `rviz/nav.rviz`, README with every argument, each RViz
  view and the checks to run by hand).

### Keyboard teleoperation

- **What it is:** driving the robot by keyboard. The teleop window of `warehouse_bringup`
  (since 2026-11-06) drives while a key is held and stops the moment it is released;
  `teleop_twist_keyboard` in a terminal, the Phase 1 demo, is the alternative without a desktop.
- **What it does:** both publish `TwistStamped` commands, stamped with the controller's clock
  (sim time in Gazebo), so `diff_drive_controller` brakes once the newest command is 0.15 s old
  (`cmd_vel_timeout`; 0.5 s until 2026-11-06). Since 2026-11-29 (stage S5) the window publishes
  on `/robot1/cmd_vel_teleop`, `twist_mux`'s teleop input, which overrides Nav2
  ([Command arbitration](#command-arbitration-twist_mux-and-the-manual-mode-since-2026-11-29));
  before, both published on `/robot1/cmd_vel`. While Nav2 runs, the window is in its manual mode,
  at most 0.3 m/s forward and backward, and it never reverses faster than 0.3 m/s. The window
  needs no arguments: its node starts in `/robot1`, and it chooses the clock itself (sim time as
  soon as `/clock` has a publisher, wall time once the robot has listened 2 s, the ROS graph has
  stopped changing and nothing publishes `/clock`). It publishes only while the line at its top
  is green. The window sees key presses and releases: it publishes
  at once, repeats the command at 20 Hz while a key is held, sends three zero commands over 0.1 s
  after the release and then nothing, and sends one zero command when it loses the keyboard
  (another window clicked, window closed, Ctrl-C). Its speeds start at 0.3 m/s and 0.6 rad/s, so
  braking takes 0.2 s; Q/Z and E/C change them. Measured in headless Gazebo on 2026-11-06 at
  0.5 m/s and 1.0 rad/s: after a release the robot stands still in 0.34 s, 8.3 cm or 9.7° further
  on (teleop_twist_keyboard: 0.49 s after the last key event, 16.0 cm or 18.2°), and a held key
  drives without teleop_twist_keyboard's 0.2-0.3 s stop; at the window's defaults, 0.21 s and
  3.1 cm or 3.5°. A tap of `i` with teleop_twist_keyboard moves 1.4 cm and a tap of `j` turns
  3.9° (15.4 cm and 28.6° with the old 0.5 s timeout); a 0.1 s tap in the window moves 0.7 cm or
  turns 1.7°. The controller's hard limits apply whatever teleop asks for (1.2 m/s forward,
  0.3 m/s reverse, 2 rad/s). While Nav2 runs, the collision monitor picks a stop field by the
  command (stage S8a): teleop_twist_keyboard at `-p speed:=0.3` selects `slow`, `rotate` and
  `reverse`; at its default 0.5 m/s its reverse keys select `catch_all`, which stops the robot in
  a pick aisle. Its `q`, `w` and `e` raise speed or turn without a limit, and since the goal-end
  stage (2026-12-06) `catch_all` takes every command, however large, so no press leaves the bands
  (before, after the 8th press of `e` or `q` or the 10th-15th of `w` its commands were in no
  band, and the monitor kept the field of the command before)
  ([warehouse_bringup README](../src/warehouse_bringup/README.md#teleop_twist_keyboard-in-a-terminal)).
- **How to use it:** with the simulation running (`ros2 launch warehouse_bringup
  sim.launch.py`), in a second terminal set up like the first (the same workspace sourced, the
  same `ROS_DOMAIN_ID`):

  ```bash
  ros2 run warehouse_bringup teleop_window                               # drives robot1
  ros2 run warehouse_bringup teleop_window --ros-args -r __ns:=/robot2   # another robot
  # or, in a terminal without a desktop (through twist_mux; add -p speed:=0.3 while Nav2 runs):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r __ns:=/robot1 \
    -r cmd_vel:=cmd_vel_teleop -p stamped:=true -p use_sim_time:=true
  ```

  In the window: click it, hold the arrows or W A S D to drive, Space stops. The line at its
  top is green ("Ready") when the keys drive, and says whether the manual mode is on; amber while
  it looks at the ROS graph (until it has stopped changing for 3 s, at most 10 s, once the robot
  is there) or chooses the clock; red when nothing listens on the topic it names
  (the simulation is not running, it runs with another `ROS_DOMAIN_ID`, or the robot is in
  another namespace, which it names when it finds it), or when it is on sim time and nothing
  publishes `/clock`. If the keys do nothing: click the window; read the line at the top; start
  the window from a terminal set up like the simulation's; hold ↑ and watch the Command line,
  which follows the keys whenever they reach the window, even with no robot. In
  teleop_twist_keyboard: `i` forward, `,` backward, `j`/`l` turn, `k` stop. Leave out
  `use_sim_time:=true` for `hardware:=mock`. Without it in Gazebo, the wall-clock stamps never
  look old and the robot keeps driving after you release the key (plan R1).
- **Where it lives:** `warehouse_bringup/warehouse_bringup/` (`hold_to_drive.py`, the key logic
  and the speed caps, and `connection.py`, the clock choice, the manual mode and the line at the
  top, both with no Qt and no ROS; `teleop_window.py`, the window and its node), and
  `warehouse_bringup/README.md` ("Driving with teleop", with the keys, the status line, a
  checklist for keys that do nothing, parameters and measurements); `teleop_twist_keyboard` is
  an exec dependency of `warehouse_bringup`.

### Simulation test tools (`warehouse_system_tests`)

- **What it is:** command-line tools that check the robot in simulation against Gazebo's ground
  truth; never part of the robot stack. Until 2026-11-07 the package also held the launch tests
  of the bring-up, removed with every other test ([ADR-008](decisions/ADR-008-develop-on-main-without-automated-tests.md)); it keeps
  its name.
- **What it does:** `drive_route` drives a route of the location registry (`survey`, 176 m, the
  mapping run; `smoke`, 24 m) with commands at 20 Hz stamped in sim time, steering on ground
  truth, on `cmd_vel` or (since 2026-11-29) the topic `--cmd-topic` names, such as
  `cmd_vel_teleop` through twist_mux; it refuses `cmd_vel` while Nav2's collision monitor runs;
  `evaluate_localization` reads a bag and reports AMCL's error against ground truth, the
  EKF's drift and the IMU noise, with a `[PASS]` or `[FAIL]` line per Phase 2 criterion, and with
  `--odometry` (since 2026-11-13) wheel odometry and the EKF against ground truth on every
  straight and every turn in place, judged with Phase 1's limits (1 % on straights of 10 m or
  more, 2 % on turns of 80° or more); `map_timelapse` turns a mapping bag into a GIF, and with
  `--nav` (since 2026-11-29, stage 3a-runs) a navigation bag: the saved map, the robot's
  footprint trail coloured by its ground-truth speed, Nav2's plan and goal, and who drives (Nav2,
  or teleop through twist_mux), and since S9 (2026-12-12) the layout's keep-out zones in red and
  speed zones in amber under the trail (`--no-zones` leaves them out);
  `measure_load` (since 2026-11-13) samples the CPU per process group, the machine total,
  memory, clocks and heat, and Gazebo's real-time factor and physics step, without being a ROS
  node itself. The navigation benchmark (since 2026-11-17, stage S3b): `goal_set` writes the
  frozen goal set, 50 goal poses drawn once (seed 1) from the layout and the SLAM map, each with
  a free 0.556 m circle, at least 0.95 m from every keepout zone, connected to the spawn and 3 m
  from the goal before; `nav_benchmark` drives goals of that set with Nav2 one after the other,
  each with a timeout of 60 s plus 4 s per metre, while it records a bag (sim time, no `/clock`,
  no scans, the goals' action status included) and runs `measure_load`, and writes
  `results.json` next to the bag; `evaluate_navigation` judges the run from the bag: per goal the
  result, time, path, recoveries, end error by ground truth and the time the collision monitor
  held the robot (where it stood, the command held, its velocity band, the monitor's state),
  the command age the base holds, the monitor's delay, the events of the log, the zones from the
  layout's polygons and the load, with a `[PASS]` or `[FAIL]` line for each Phase 3a limit. Since
  S6b (2026-12-06) `nav_benchmark` also records each costmap's `filters`, and for a run whose
  costmaps ran filters `evaluate_navigation` judges the zones: no keepout entry, no speed over a
  zone's cap, no `Pose is in keepout zone` (information before, as in Phase 3a). Its
  `--allowed-failures N` passes the goals check with all but N goals, for the repeat rule. `safety_scenarios` (since 2026-11-29, stage S5) drives the robot into
  safety situations and judges each case from a bag of its own; its first case, `mux_override`,
  overrides a goal with 2 s of teleop zero commands and checks the stop, the hand-back to Nav2
  and the goal. Since S7 (2026-12-06) its case `coverage` puts a 0.07 m post 2 cm from the
  outline at 8 bearings round the standing robot, 1.0 m and 0.20 m tall, through `gz_world.py`
  (Gazebo's create, set_pose and remove services, called with the gz-transport bindings), and
  counts the post's points in each lidar's scans; `coverage --empty` counts the robot's own.
  Since S8a its case `turn_in_place` puts the same posts round the robot and commands a turn in
  place on `cmd_vel_teleop`; from each placement's own bag it checks that twist_mux passed the
  turn on, the base got no turn, the monitor stopped it once for the post (not for a late scan),
  and the robot neither turned nor touched the post. Since S8b (2026-12-12) its case `stopping`
  drives the robot with teleop at a standing box (0.40 × 0.40 m, 1.70 or 0.20 m tall) at 0.3,
  0.5 and 1.0 m/s ahead and 0.3 m/s back, and `dropped_box` makes a box appear in the robot's
  way during a Nav2 goal, 0.02 m inside the active field or 1.0 m beyond it. From each case's
  bag they measure by ground truth the time from the box entering the field to the first zero
  on `cmd_vel`, the monitor's own delay (matched by stamp), the stop and the gaps.
  `nav_benchmark --with-scans` now records every lidar's scans, and `evaluate_navigation` then
  explains each STOP of the collision monitor: where, in which band, which lidar and how many
  points, the solid they lie on, and whether any lay inside what the command itself needed.
  Since S9 `safety_scenarios --all` runs every case on one launch, with Nav2 bringing the robot
  back to its start pose between cases, and ends with a summary table, one row per case.
  Measured: the survey route at 0.4 m/s took
  9 min 40 s of sim time, commands at 20.00 Hz; `evaluate_localization` on the acceptance bag
  passes 4 of 4 checks, and with `--odometry` 8 of 8 (wheels at most 0.005 %, EKF at most
  0.26 %); `map_timelapse` made the Phase 2 GIF (60 frames, 0.18 MB) in about 3 s, and with
  `--nav` the Phase 3a GIF (`docs/media/phase-03a-navigation.gif`, a `mux_override` run: 221
  frames, 0.09 MB) in 3 s; `measure_load` itself uses 0.03-0.04 cores; `goal_set` writes the
  same bytes on every run; the benchmark's baseline (goals 1-10) passed 6 of 6 checks, all ten
  goals within 0.095 m, held command age at most 0.082 s, RTF 1.000, while the monitor held the
  robot for 62 s of 283 s; Phase 3a's acceptance runs (all 50 goals, three runs) passed 6 of 6
  checks each, every goal reached, no hold over 0.6 s; S6b's run of goals 1-20 with the zones
  passed 9 of 9; S7's `coverage` passed 17 of 17 (at every placement at least 14 points of the
  post in each scan of one lidar) and `coverage --empty` 4 of 4; S8b's `stopping` passed 65 of
  65 checks (16 of 16 cases) and `dropped_box` 57 of 57 (16 of 16); in S9, Phase 3b's
  acceptance, `nav_benchmark --goals 50 --with-scans` reached 50 of 50 goals with 9 of 9 checks,
  `safety_scenarios --all --runs 2` passed 207 of 207 checks in 21 min 47 s, and `map_timelapse
  --nav` drew the Phase 3b GIF with the zones (`docs/media/phase-03b-zones.gif`, 237 frames,
  0.14 MB) in 3.4 s.
- **How to use it:** with `ros2 launch warehouse_bringup sim.launch.py world:=warehouse` running:

  ```bash
  ros2 run warehouse_system_tests drive_route --route smoke --dry-run   # print, touch nothing
  ros2 run warehouse_system_tests drive_route --route survey --speed 0.4
  ros2 run warehouse_system_tests evaluate_localization bags/loc_run --plot /tmp/loc.png
  ros2 run warehouse_system_tests evaluate_localization bags/loc_run --odometry
  ros2 run warehouse_system_tests map_timelapse bags/mapping docs/media/phase-02-mapping.gif
  ros2 run warehouse_system_tests measure_load --world warehouse --duration 60
  # with navigation:=true: three goals of the frozen set, then the verdict
  ros2 run warehouse_system_tests nav_benchmark --goals 3 --out bags/nav_try
  ros2 run warehouse_system_tests evaluate_navigation bags/nav_try --plot /tmp/nav.png
  ros2 run warehouse_system_tests map_timelapse --nav bags/nav_try /tmp/nav.gif   # the run as a GIF
  ros2 run warehouse_system_tests safety_scenarios mux_override             # a teleop override
  ros2 run warehouse_system_tests safety_scenarios coverage   # a post round the robot (x:=16 y:=6)
  ros2 run warehouse_system_tests safety_scenarios turn_in_place   # the monitor stops a turn there
  ros2 run warehouse_system_tests safety_scenarios stopping        # drive at a box, 16 cases
  ros2 run warehouse_system_tests safety_scenarios dropped_box     # a box appears during a goal
  ros2 run warehouse_system_tests safety_scenarios --all --runs 2  # every case, a summary table
  ```

  The package README says how to record the bags, and how to read the benchmark's output.
- **Where it lives:** `warehouse_system_tests/` (`scripts/`, `warehouse_system_tests/`,
  `config/goal_sets/warehouse_50.yaml`, README with every option).

### Branch protection (ruleset "Protect main")

- **What it is:** a GitHub repository ruleset, "Protect main" (id 26415716), on the default
  branch, with three rules: Restrict deletions, Block force pushes and Require a pull request
  before merging. No bypass list.
- **What it does:** nothing while its enforcement is **Disabled**, as it is now: GitHub enforces
  none of its rules. Every change is committed directly to `main`: no branches or pull requests
  since 2026-11-07 ([ADR-008](decisions/ADR-008-develop-on-main-without-automated-tests.md)). No
  checks or reviews are required.
- **Status:** disabled since 2026-11-07 (the ruleset's history on GitHub; checked 2026-12-13),
  its three rules unchanged. Direct pushes to `main` work: every commit since 2026-11-07 reached
  `main` that way. GitHub would not refuse a force-push to `main` or its deletion either. To
  enforce it again: Settings → Rules → Rulesets → Protect main, Enforcement status **Active**;
  with its pull-request rule still in it, GitHub would then refuse direct pushes to `main` again.
- **How to use it:** commit on `main` and push. Check the ruleset's state with
  `gh api repos/TANAY779/ros2-warehouse-amr/rulesets/26415716 --jq .enforcement` (prints
  `disabled`). `gh api repos/TANAY779/ros2-warehouse-amr/rules/branches/main --jq '.[].type'`
  prints the rules GitHub enforces on `main`: nothing while the ruleset is disabled.
- **Where it lives:** GitHub repository settings (Settings → Rules → Rulesets), not in the
  repository. To set up the protection ADR-008 describes (for example on a fork): new branch
  ruleset named "Protect main", enforcement **Active**, no bypass list, target **Default
  branch**; enable **Restrict deletions** and **Block force pushes**, nothing else. Unlike the
  ruleset on GitHub now, it has no pull-request rule, so direct pushes to `main` work while it
  blocks force-pushes and the deletion of `main`.

### Dev containers (GUI and headless)

- **What it is:** a Docker development environment for VS Code (Dev Containers extension),
  based on `osrf/ros:jazzy-desktop-full` (ROS 2 Jazzy plus Gazebo Harmonic) with clang-format
  and gdb added.
- **What it does:** gives a clean, reproducible ROS 2 environment. The
  **ros2-warehouse-amr (ROS 2 Jazzy)** configuration is for a Linux desktop: GPU
  access through `/dev/dri` and GUI windows (Gazebo, RViz) through X11, granted only to your
  user. The **ros2-warehouse-amr (headless)** configuration has the same tools without GPU or
  GUI, for macOS, Windows, servers or Codespaces (Codespaces not tested yet). Both set
  `ROS_DOMAIN_ID=42` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, install the dependencies on
  creation, and point VS Code's C++ formatter at the system clang-format and the repository's
  `.clang-format`.
- **How to use it:** open the repository in VS Code and run **Dev Containers: Reopen in
  Container**, then pick a configuration. The workspace is `/home/ros/ws`. Details and
  security notes are in the README.
- **Where it lives:** `.devcontainer/Dockerfile`, `.devcontainer/devcontainer.json`,
  `.devcontainer/headless/devcontainer.json`, `.devcontainer/post-create.sh`.

### Architecture decision records (ADRs)

- **What it is:** one short document per significant decision: context, decision, rejected
  alternatives, consequences.
- **What it does:** keeps the reasons behind the design findable. ADRs are never deleted; a
  changed decision gets a new ADR that supersedes the old one.
- **How to use it:** copy `docs/decisions/ADR-000-template.md` to the next number and add a
  row to the index.
- **Where it lives:** [docs/decisions/](decisions/) (ADR-001 to ADR-010 so far).

### Contribution workflow and conventions

- **What it is:** the written rules for commits, tags, code style, licence headers, media sizes
  and new packages. Every commit goes straight to `main`.
- **What it does:** keeps every change consistent: Conventional Commits with
  the package as scope, a `phase-N` tag per finished phase, release tags at milestones,
  double-quoted ROS includes, the Apache-2.0 header in every source file.
- **How to use it:** read it before the first change.
- **Where it lives:** [CONTRIBUTING.md](../CONTRIBUTING.md).

## Ideas and decisions log

Oldest first; each row is dated by the day the idea or decision was first made. Status
values: **adopted** (in effect), **done** (a one-off action that is complete), **planned**
(agreed, not built yet), **paused**, **replaced** (superseded by a later entry), **in review**.

| Date | Idea or decision | Why | Status | Reference |
|---|---|---|---|---|
| 2026-11-02 | Build a simulated warehouse AMR system: order fulfilment first, then perception, then a fleet | A realistic, demo-able system that covers the core of professional ROS 2 work; doubles as a portfolio | adopted | [Plan](PROJECT_PLAN.md) |
| 2026-11-02 | Stack: ROS 2 Jazzy, Gazebo Harmonic, Nav2; phased plan with a recorded demo per phase | Jazzy is a long-term-support distribution (supported until 2029) and Harmonic is its paired Gazebo release; small phases keep progress visible | adopted | [Plan](PROJECT_PLAN.md) |
| 2026-11-02 | Record decisions as ADRs | Reasons are easy to forget over months; reviewers want the "why" | adopted | [ADR-001](decisions/ADR-001-record-architecture-decisions.md) |
| 2026-11-02 | One multi-package repository inside a colcon workspace; packages prefixed `warehouse_`, created only when needed | Packages change together; keeps build output out of the repository | adopted | [ADR-002](decisions/ADR-002-repository-layout.md) |
| 2026-11-02 | clang-format (not uncrustify) for C++, flake8 for Python, both pinned to the ament versions; cpplint kept | One style across editor, pre-commit and `colcon test`; cpplint proved compatible | replaced (2026-11-07, ADR-008) | [ADR-003](decisions/ADR-003-formatting-and-linting.md) |
| 2026-11-02 | CI runs plain rosdep/colcon commands in `ros:jazzy-ros-base` instead of `action-ros-ci` | A CI failure must be reproducible locally with the same commands | replaced (2026-11-07, ADR-008) | [ADR-004](decisions/ADR-004-ci-pipeline.md) |
| 2026-11-02 | Operator UI is our own Flask web app on the LAN; Foxglove and rosbridge dropped | Own UI is a stronger learning and portfolio piece; fewer moving parts | adopted (replaces Foxglove) | Plan v2, Phase 4c |
| 2026-11-02 | Deployment (running the system as a service on the LAN) after all phases | Keep phases focused on robotics | planned | Plan v2 |
| 2026-11-02 | Perception method 1: ArUco fiducial markers on shelves and docks | Deterministic, cheap on CPU, ideal for a sim-only project | planned (Phases 7-8) | Plan v2 |
| 2026-11-02 | Perception method 2: learned ML/DL detector, trained on a Google Colab Pro GPU | Learn a modern perception pipeline without a local NVIDIA GPU | planned (optional Phase 8b) | Plan v2 |
| 2026-11-02 | Simulation only, no hardware | No robot available; ros2_control keeps the stack hardware-ready | adopted | Plan, assumption A1 |
| 2026-11-02 | Our own custom robot (a tote-carrying AMR), refined in revisions across phases | Biggest learning payoff (URDF, ros2_control, sensors); a TurtleBot would read as a tutorial | adopted | Plan, decision D1 |
| 2026-11-03 | Split Phase 4 into 4a (interfaces + BT task executor), 4b (order manager, generator, KPIs), 4c (dashboard v1, minimal) | Phase 4 was too large for one PR; `v1.0.0` ships with the dashboard | adopted | Plan v2 |
| 2026-11-03 | ML/DL perception research paused by the maintainer (3 of 4 topics done) | Focus on the core stack first | replaced (resumed 2026-11-06) | Plan v2, Phase 8b |
| 2026-11-03 | Repository named `ros2-warehouse-amr` (was `warehouse_amr`); ROS package names keep the `warehouse_` prefix | Descriptive, searchable name for a public repo | adopted | README |
| 2026-11-03 | Tags: `phase-N` marker per finished phase; releases `v1.0.0`, `v2.0.0`, `v3.0.0` at milestones; packages stay at `0.1.0` until `v1.0.0` | A per-phase version tag (`v0.N.0`) would make versions go backwards after `v1.0.0` (Phase 7 would be `v0.7.0`) | adopted (replaces per-phase version tags) | [CONTRIBUTING.md](../CONTRIBUTING.md) |
| 2026-11-03 | Environment notes: the local workspace was cleaned of files from earlier experiments; local shells may source other workspaces, so CI and the dev container are the clean reference | A clean, reproducible reference without disturbing other local work | adopted | [Dev containers](#dev-containers-gui-and-headless) |
| 2026-11-03 | Phase 0 verified in Docker by independent parallel reviews; every bug found was fixed and re-verified | Tooling that silently does nothing is worse than none | done | [Phase 0 report](phase-reports/phase-00-foundation.md#what-happened) |
| 2026-11-03 | cppcheck enabled with `AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1` in CI, the dev container and native setups | `ament_cppcheck` silently skips cppcheck 2.x otherwise | replaced (2026-11-07, ADR-008) | [ADR-003](decisions/ADR-003-formatting-and-linting.md) |
| 2026-11-03 | File size limits: 1 MB per file, 3 MB for GIFs in `docs/media/`, enforced in CI; long demos as MP4 on GitHub Releases | Keep clones small; git never forgets a large file | adopted; not enforced since 2026-11-07 (ADR-008) | [CONTRIBUTING.md](../CONTRIBUTING.md) |
| 2026-11-03 | Dev container: per-user X11 access, headless variant, render-group warning, CAP_SYS_PTRACE for gdb | Found during verification: the first version leaked X11 access and could not start on non-Linux hosts | adopted | [Dev containers](#dev-containers-gui-and-headless) |
| 2026-11-03 | Repository published on GitHub; `main` protected by a ruleset (PR plus both CI checks required, no force-push or deletion); Dependabot enabled | Nothing reaches `main` without passing CI | done; Dependabot removed and the ruleset disabled (2026-11-07, ADR-008) | [Features](#branch-protection-ruleset-protect-main) |
| 2026-11-04 | An accidental git repository at the workspace root (created from VS Code; it recorded this repository as an embedded repository) was moved aside; the workspace is not version-controlled | ADR-002: only `src/ros2-warehouse-amr` is a repository | done | [ADR-002](decisions/ADR-002-repository-layout.md) |
| 2026-11-04 | Keep this living status document plus one learning report per finished phase | The maintainer learns ROS 2 alongside the build | adopted | [Maintenance rules](#how-this-document-is-maintained) |
| 2026-11-04 | Plan v2: robot design in revisions (Rev A-G), Phases 4a/4b/4c, corrected estimates | Merge the maintainer's answers and the research into one plan | adopted | [Plan](PROJECT_PLAN.md) |
| 2026-11-05 | Our own tote AMR from one `robot.yaml`, driven through ros2_control (`hardware:=gz\|mock`), odometry from a `robot_localization` EKF | Teaches URDF, ros2_control and sensor fusion; mock hardware lets CI test the robot without Gazebo | adopted | [ADR-005](decisions/ADR-005-custom-tote-amr.md) |
| 2026-11-05 | CI's build-and-test job: LOCALHOST discovery for launch tests, Gazebo tests reported as skipped (`WAREHOUSE_SKIP_GZ_TESTS=1`) | The runners cannot render the scanner; the mock-hardware tests still run on every PR | replaced (2026-11-07, ADR-008) | [ADR-004](decisions/ADR-004-ci-pipeline.md) |
| 2026-11-05 | `controllers.yaml` sets the reverse acceleration limits explicitly | Found in review: left unset, braking from reverse fell back to the forward acceleration limit (0.8 instead of 1.5 m/s²); the Phase 3 reverse safety field relies on 1.5 | adopted | [warehouse_description](../src/warehouse_description/README.md#design-notes) |
| 2026-11-05 | The EKF fuses the diff drive's zero sideways speed (vy = 0) | Found in review: unfused, the y variance of `odom` grew without bound (about 4e4 m² after 30 s standing still, 7e5 m² after a minute); robot_localization recommends it | adopted | [ADR-005](decisions/ADR-005-custom-tote-amr.md), plan D3 |
| 2026-11-05 | `robot.launch.py` sets `use_sim_time` and an absolute namespace itself | Found in review: run on its own, its nodes ran on wall time and the EKF published nothing; inside another namespace, the ROS side moved away from the absolute gz names | adopted | [warehouse_bringup](../src/warehouse_bringup/README.md) |
| 2026-11-05 | The scanner self-hit test looks at a box placed 2 m from the robot | Found in review: in the empty world every ray missed, so a blind or misplaced scanner passed | replaced (2026-11-07, ADR-008) | [warehouse_system_tests](../src/warehouse_system_tests/README.md) |
| 2026-11-05 | Namespaced from Phase 1: every robot node and topic under `/robot1`, the robot's TF on `/robot1/tf` through `SetRemap`, unprefixed frames, gz topics prefixed with the namespace, `/**/` keys in parameter files | Phase 9 then only adds namespaces; gz topics are global, so unprefixed ones would merge robots; plain parameter keys silently match nothing in a namespace | adopted | Plan D7, R2, R12; [Phase 1 report](phase-reports/phase-01-robot-description.md#10-namespaces-and-the-tf-remaps) |
| 2026-11-05 | Sphere wheel collisions, frictionless caster spheres, unnamed `<collision>` elements | Cylinder wheels skewed in-place yaw odometry by 8-9 % in the prototype; Gazebo's URDF converter drops `<gazebo reference>` friction from named collisions (found while building) | adopted | Plan R13; [warehouse_description](../src/warehouse_description/README.md#design-notes) |
| 2026-11-05 | One static bridge file (`robot_bridge.yaml`, relative names, `expand_gz_topic_names: true`) instead of a bridge config generated per robot | `ros_gz_bridge` 1.0.24 expands relative gz names in the bridge's namespace, so one file serves every robot with no generator code | adopted (replaces the plan's per-robot generation) | [warehouse_gazebo](../src/warehouse_gazebo/README.md#topics) |
| 2026-11-05 | `gazebo.launch.py` starts `gz sim` directly instead of `ros_gz_sim`'s `gz_sim.launch.py` | That file runs Gazebo through a shell, so launch's SIGINT stopped only the shell and orphaned Gazebo servers broke later test runs | adopted | [warehouse_gazebo](../src/warehouse_gazebo/README.md#why-gz-sim-is-started-directly) |
| 2026-11-05 | Launch tests: each file in its own ROS domain (`run_test_isolated.py`), a private `GZ_PARTITION` for Gazebo, exit code 0 required from every process after one SIGINT, no leftover process; robot numbers read from `robot.yaml` and `controllers.yaml` | Tests must not see each other or other sessions, must catch shutdown leaks, and must not check stale values after a robot revision | replaced (2026-11-07, ADR-008) | [warehouse_system_tests](../src/warehouse_system_tests/README.md) |
| 2026-11-05 | Values the plan left open: wheel width 0.04 m, wheel motor effort limit 20 N m, mass split body 32.6 kg / wheels 2 x 1.0 kg / casters 2 x 0.2 kg, sensors massless | URDF needs them; totals (35 kg, centre of mass 0.14 m) match plan §2.6 and are tested | adopted | [warehouse_description](../src/warehouse_description/README.md#mass-budget) |
| 2026-11-05 | Upstream Gazebo shutdown hang ([gz-sim#4173](https://github.com/gazebosim/gz-sim/issues/4173)) accepted as a known issue: re-run when only the exit-code check fails | About 1 Gazebo test run in 15; not caused by this repository, CI unaffected (it skips the Gazebo test) | replaced (2026-11-07, ADR-008) | [warehouse_gazebo](../src/warehouse_gazebo/README.md#checking-a-change) |
| 2026-11-05 | Phase 1 built, reviewed, fixed and verified: one build, one review and fix round, three parallel final checks (CI reproduction, Gazebo acceptance, code review against the Jazzy sources) | Same practice as Phase 0; every acceptance criterion is measured, and every exercise in the report was run again in a clean shell (except the windowed demo) | done | [Phase 1 report](phase-reports/phase-01-robot-description.md#what-happened) |
| 2026-11-05 | Learning-report exercises and local runs use a clean shell (`wh_shell`: only `/opt/ros/jazzy` and this workspace, `ROS_DOMAIN_ID=42`, LOCALHOST discovery) | The maintainer's normal shell sources other workspaces and discovers across the LAN, which can shadow packages and mix graphs | adopted | [Phase 1 report](phase-reports/phase-01-robot-description.md#before-you-start) |
| 2026-11-05 | A render-free test of the Gazebo-side files (`warehouse_gazebo/test/test_gazebo_config.py`) runs in every pull request: the systems every world loads, the bridge file against the URDF (gz names expanded the way the bridge expands them, the same relative name and the matching ROS type on the ROS side, the ground-truth system's filename), and the caster friction after `gz sdf -p` | CI skips the Gazebo launch test, so a typo in the world or the bridge file passed CI: `gz sdf -k` accepts a misspelt system, a bridge entry for a topic nothing publishes fails silently, and one with a misspelt ROS type only logs a warning. Each of 19 single mistakes made on purpose fails the test, among them a misspelt system, an absolute scan topic, a misspelt or wrong ROS type, a misspelt plugin filename and a named caster collision | replaced (2026-11-07, ADR-008) | [warehouse_gazebo](../src/warehouse_gazebo/README.md#checking-a-change) |
| 2026-11-05 | Launch files keep rcutils' default log format: `sim.launch.py` no longer sets `RCUTILS_CONSOLE_OUTPUT_FORMAT`, and plan §6 says to override it only to add fields | The value it set was rcutils' built-in default (`[{severity}] [{time}] [{name}]: {message}`), so it changed nothing, and a reader would copy a no-op | adopted | Plan §6 |
| 2026-11-05 | Phase 1 acceptance reworded: after the key is released, the controller starts braking when `cmd_vel_timeout` (0.5 s) expires and stands still about 0.33 s later, at the -1.5 m/s² limit | "Stops within `cmd_vel_timeout`" cannot hold with a deceleration limit; the new wording is what the tests measure | replaced (0.15 s since 2026-11-06) | Plan, Phase 1 |
| 2026-11-05 | Phase 1 polish round before the pull request: the final review's six low findings and a fact-check of the learning report fixed (EKF explanation, RViz's absolute namespace, a discovery wait in the Gazebo test, the plan's references to ADR-005 and the static bridge file); the IMU sensor-name risk is now recorded in plan R2 and stays open until Phase 9. Two verifiers then checked the round, and a second, smaller round fixed what they found (the ROS side of the bridge test, the README status, the EKF speed explanation, two wordings) | Every document agrees with the code and with re-measured numbers before the merge | done | [Phase 1 report](phase-reports/phase-01-robot-description.md#what-happened) |
| 2026-11-05 | Automatic checks paused: CI runs only by hand, `main` needs a pull request but no passing checks, the pre-commit hook is optional, and a plain `colcon build` builds without tests (`colcon.meta` at the workspace root passes `-DBUILD_TESTING=OFF` to every package) | The owner prefers to verify changes by building and running them while the project is under heavy development; the tests stay in the repository for later | replaced (2026-11-07, ADR-008) | [ADR-004](decisions/ADR-004-ci-pipeline.md), [CONTRIBUTING](../CONTRIBUTING.md#build-and-run) |
| 2026-11-05 | The owner's design review of Phase 1: the 2D lidar becomes a 360° puck standing on the deck near the front edge (scan plane 0.34 m, 720 rays 0.5° apart) instead of a front-left corner scanner in a groove round the body (scan plane 0.20 m, 264°), accepting that a loaded tote blocks much of its rear view. The body is restyled in safety yellow and charcoal from simple, clearly separate parts (skirt, panels, bumpers, deck top, tote tray, emergency stop, status light); the status light's colour is one property, which Phase 9 turns into a per-robot argument | A simpler, familiar sensor layout and a robot that reads as a warehouse AMR. Found while building it: RViz draws all visuals of a link in one colour, so each coloured part is its own link. Open for Phase 3: what the puck cannot see (below 0.34 m, behind a tote), and when a tote is modelled on the robot (no phase does it yet) | adopted | [ADR-005](decisions/ADR-005-custom-tote-amr.md), plan §2.6 (Rev B, Rev C) |
| 2026-11-05 | The repository root is now the colcon workspace: the repository is cloned as `~/warehouse_ws`, packages moved to `src/`, `.gitignore` keeps `build/`, `install/` and `log/` out; CI, the dev container, README, CONTRIBUTING and the reports follow. History is kept (the move is one rename commit) | The owner wants one repository at the workspace root that VS Code finds directly; GitHub still finds the README, licence and `.github/` at the root | adopted | [ADR-006](decisions/ADR-006-workspace-root-repository.md) |
| 2026-11-05 | Phase 2 warehouse: a 30 x 20 m hall, 4 pick aisles in 2 blocks (8 shelf rows, 414 slots), an open handling floor in the east; plain uniform racks with no totes and no per-aisle colours until Phase 7 (colours live in the layout's `style:` block) | The owner's choices in the Phase 2 plan review: big enough for 3 robots and aisle traffic in Phase 11, small enough to map quickly; totes arrive with their tags in Phase 7 | adopted | [warehouse_layout](../src/warehouse_layout/README.md) |
| 2026-11-05 | One `layout.yaml` generates the Gazebo world, the location registry and the expected inventory; the generated files are committed, byte-identical run to run, and `generate --check` catches a stale one; fit rules are tests that read the robot's size from `robot.yaml` (`warehouse_description.robot_config`) | Plan D8: one source of truth, so the world, the waypoints and the inventory can never disagree; a reviewer sees every change to the world in the diff | adopted | [warehouse_layout](../src/warehouse_layout/README.md#generated-files) |
| 2026-11-05 | The committed SLAM map will come from a scripted survey route; a teleop map is a learning-report exercise | A scripted route is repeatable, so the map can be rebuilt after a layout change | adopted (the map of 2026-11-07) | [maps/README.md](../src/warehouse_navigation/maps/README.md) |
| 2026-11-05 | One frame for everything: `layout.yaml` is written in the map frame, which is the Gazebo world frame, with its origin at robot1's spawn pose facing east; a fit rule keeps robot1 at (0, 0, 0) | The EKF starts `odom` and slam_toolbox starts `map` where robot1 stands, so the saved map lines up with the world and the layout with no correction step, and the Phase 3 masks can use the layout's coordinates directly. A hall-corner origin would need every saved map shifted by hand | adopted | [ADR-007](decisions/ADR-007-generate-the-warehouse-from-one-layout.md), plan §2.4 |
| 2026-11-05 | Fit rules for the warehouse: the plinth rule of plan §2.6 becomes "everything the lidar must see is solid from the floor to at least 0.40 m, and nothing overhangs below 1.20 m"; pick aisles exactly 1.6 m between the faces; totes flush with the shelf face | The lidar sees only its 0.34 m plane, so the rule must hold for walls, counters, docks and fences too, not only shelves, and the robot's tote and mast must never meet what the lidar missed. The Phase 7 tag rule caps the aisle at about 1.62 m and leaves no room for a setback: 2 cm back, a tag is 39.6 px, under the 40 px limit | adopted | plan §2.6, [warehouse_layout](../src/warehouse_layout/README.md#fit-rules) |
| 2026-11-05 | The generated world: one static model per object, one collision box per solid, visuals for the detail, primitives only | Cheap physics and a simple generator. Measured on a prototype of the world with a lidar probe in headless Gazebo: real-time factor 1.000 with 262 visuals and 85 collisions, 0.999 with 207 totes added (468 visuals); the built world with the robot ran at 1.01 | adopted | [ADR-007](decisions/ADR-007-generate-the-warehouse-from-one-layout.md) |
| 2026-11-06 | The generated warehouse is merged into `main` before mapping starts | The owner reviews the world first; mapping and localization follow in a later pull request | done | [warehouse_layout](../src/warehouse_layout/README.md) |
| 2026-11-06 | ML/DL perception research resumed and finished: use cases, synthetic data from Gazebo, training on Colab, CPU inference and ROS 2 integration, each reviewed against the current robot and layout | The owner asked to resume it; the report recommends one class `tote`, D-FINE-N run on the CPU from C++, and a new `UNLABELED` discrepancy | done | [ML report](research/ML_PERCEPTION.md) |
| 2026-11-06 | Perception design document: the ArUco method (Phases 7-8) and the learned detector (8b) in one design, from the ArUco research, its skeptical review and the ML report, then two more reviews. It proposes 29 changes to the plan (among them: choose the IPPE pose that fits best, never the one nearest the stored dock yaw; a dock tag tilted 20°; M2 re-estimated at about 75-119 h) and asks five questions (O3-O7); the plan is not edited until they are answered | The review found that the plan's rule (pick the IPPE solution nearest the database dock yaw) makes a dock rotated by 5° worse; the owner wants an in-depth reference before Phase 7 | in review | [Perception design](PERCEPTION.md) |
| 2026-11-06 | Measured what this laptop can run (i5-1335U, 15 GiB, Iris Xe): today's stack in real time on about 1 of 12 threads; one robot with Nav2, two side cameras and ArUco at RTF 0.99; three robots with three Nav2 stacks at RTF 0.59-0.68 at the world's 1 ms physics step, about 1.0 at 2 ms or 5 ms. Phases 2-6 comfortable, 7-8b work with care, 9-12 need a larger physics step (to be tested in Phase 3) and Gazebo without its window | The owner asked whether the laptop can carry the project to the final showcase | done | [PC assessment](research/PC_ASSESSMENT.md), plan A4, R3 |
| 2026-11-06 | `cmd_vel_timeout` 0.5 → 0.15 s in `controllers.yaml`. The rule this creates: every `cmd_vel` publisher publishes continuously at 10 Hz or more while the robot should move (Nav2's velocity smoother 20 Hz, its docking server 50 Hz, the tests 20 Hz), or the robot brakes between commands; a command whose stamp is already 0.15 s old on arrival is ignored. The system tests now derive their time windows from the value | The owner's request after driving the warehouse by teleop: each key event drove the robot for 0.5 s, too long for small, accurate moves. Measured in headless Gazebo (keyboard emulated like teleop on this desktop, 3 runs each, real-time factor 1.00): a tap of `j` turns 3.9° instead of 28.6°, a tap of `i` moves 1.4 instead of 15.4 cm; after a held key is released the robot stands still 0.49 s after the last key event instead of 0.84 s (0.15 s timeout plus 0.33 s braking). The cost: teleop sends one command per key event and GNOME repeats a held key only after 500 ms, so a held key now stops for 0.20-0.30 s before it drives on (0.5 s bridged that gap). Removing that stop needs a teleop that sees key releases: the teleop window (next row) | adopted | [controllers.yaml](../src/warehouse_description/config/controllers.yaml), plan R1, [warehouse_bringup](../src/warehouse_bringup/README.md#driving-with-teleop) |
| 2026-11-06 | The teleop window, `ros2 run warehouse_bringup teleop_window`: a Qt window that publishes when a key is pressed, repeats the command at 20 Hz while it is held, sends three zero commands over 0.1 s when it is released and then nothing, and sends one zero command when the window loses the keyboard (a dead-man switch). Speeds start at 0.3 m/s and 0.6 rad/s, so braking takes 0.2 s. The key logic is plain Python, tested with pytest; `teleop_twist_keyboard` stays as the terminal alternative, and `cmd_vel_timeout` stays 0.15 s | The owner, after driving with 0.15 s: "remove the delay completely, I am not feeling it that in control". A terminal never sees a key release, so teleop_twist_keyboard leaves the stop to the timeout and stops a held key until auto-repeat starts. Measured in headless Gazebo (the real window offscreen, synthetic key events, ground truth, 3 runs each, real-time factor 1.00), at 0.5 m/s and 1.0 rad/s: the first zero command arrives under 2 ms after the release; the robot stands still 0.34 s after it instead of 0.49 s, 8.3 cm or 9.7° further on instead of 16.0 cm or 18.2°; a held key never stops (0.2-0.3 s before). At 0.3 m/s and 0.6 rad/s: 0.21 s and 3.1 cm or 3.5°. What remains is braking at the controller's deceleration limits. Cost: a Python node on sim time, 0.4-0.6 cores while open, the same as teleop_twist_keyboard | adopted | [warehouse_bringup](../src/warehouse_bringup/README.md#the-teleop-window) |
| 2026-11-06 | The teleop window needs no arguments: `ros2 run warehouse_bringup teleop_window` starts its node in `/robot1` (`--ros-args -r __ns:=/robotN` still picks another robot) and chooses its clock itself: sim time as soon as `/clock` has a publisher, wall time once the robot has listened 2 s without one (`use_sim_time:=true` still forces sim time). It publishes nothing until the robot listens and the clock is chosen, and a coloured line at its top says so: green when the keys drive, amber while it looks for the robot or chooses the clock, red when nothing listens on the topic it names, with the likely causes and any robot it finds in another namespace | The owner started the simulation, then the window with no arguments: its node came up in the root namespace and published `/cmd_vel` with wall-clock stamps while the robot listens on `/robot1/cmd_vel`, so real key presses did nothing, and the small status text that said so went unnoticed. Verified in headless Gazebo, with the real window offscreen and keys sent through Qt's window path: with no arguments it drove robot1 (54.8 cm for a 2 s hold of the up arrow, standing still 0.21 s after the release, all stamps in sim time); with `hardware:=mock` it chose wall time after 2 s and the robot moved; with `-r __ns:=/robot2` it published only on `/robot2/cmd_vel` and its red line named `/robot1/cmd_vel`; with nothing running it published nothing | adopted | [warehouse_bringup](../src/warehouse_bringup/README.md#the-teleop-window) |
| 2026-11-06 | Map tools in `warehouse_layout`: `rasterize` draws the map an ideal SLAM run would make (the faces the lidar sees occupied, the inside of solids unknown, written like `map_saver_cli`'s trinary maps with `free_thresh` 0.196); `check_map` fits a map to the layout's faces with point-to-plane ICP and checks the mapping limits, with the distances measured after the fit | A number with a limit instead of judging an overlay by eye (plan P2-D13); the same grid is the fallback map of R6 and the grid of the Phase 3 masks. With `free_thresh` 0.25 the unknown pixels (205) would load back as free floor. Measuring after the fit makes a misplaced map and a blurred map fail different lines | adopted | [warehouse_layout](../src/warehouse_layout/README.md#map-tools) |
| 2026-11-06 | `localization:=none\|slam\|amcl` (default `none`) and `map:=`: the map server in the system scope (one `/map` for every robot), slam_toolbox and AMCL in the robot scope. slam_toolbox is configured and activated by launch events, without a lifecycle manager or bond; `map_server` and AMCL each have a Nav2 lifecycle manager with a bond. Every parameter file uses `/**/` keys, scan topics are relative and every map topic is the absolute `/map`; slam_toolbox's whole 2.8.5 sample is written out, without `min_laser_range` | Plan P2-D8, P2-D9 and D20: Phase 9 adds robots without rewiring. A long loop-closure optimization could miss a bond heartbeat, and a manager would then shut the mapping down. A plain `slam_toolbox:` key matches nothing in `/robot1`; AMCL's default `map` topic resolves to `/robot1/map`, where nothing publishes; a key left out of slam_toolbox's file takes the node's built-in default, which differs from the sample for several keys; slam_toolbox 2.8.5 never reads `min_laser_range` | adopted | [warehouse_navigation](../src/warehouse_navigation/README.md#mapping-and-localization-phase-2) |
| 2026-11-06 | Test tools in `warehouse_system_tests`: `drive_route` drives a registry route steering on Gazebo's ground truth (20 Hz commands stamped in sim time), `evaluate_localization` measures AMCL at each `amcl_pose` stamp against interpolated ground truth and the IMU noise from still periods, `map_timelapse` writes the GIF with Pillow | Repeatable mapping and evaluation drives (plan P2-D11); ground truth stays in test tools, never in the robot stack. `amcl_pose` carries the scan's stamp, while AMCL dates its `map -> odom` transform 1 s into the future (P2-D12) | adopted | [warehouse_system_tests](../src/warehouse_system_tests/README.md) |
| 2026-11-07 | No automated tests, lint checks or CI, and every commit goes straight to `main`, without branches or pull requests. Removed: the CI workflow, Dependabot, the pull request template, the pre-commit and lint configuration (`.pre-commit-config.yaml`, `.flake8`, `.yamllint`), `colcon.meta`, and every test with its build settings (the `test/` folders, the `if(BUILD_TESTING)` blocks, every `test_depend`, the test settings of `warehouse_layout/setup.py`, the helpers only the launch tests used); the dev container drops pre-commit and the lint tools. Kept: the robot, every tool (`warehouse_system_tests` keeps its name and its three tools), `.editorconfig` and `.clang-format`. A change is checked by building it and running the system; the owner removes the pull-request rule of the "Protect main" ruleset on GitHub | The owner's decision: stop linting and testing, remove the testing files, and keep every commit on `main`. Paused tests still had to follow every change, and branches and pull requests added steps with nothing to gate. The cost: a regression shows up only when the system is run, and numbers shared between files are kept in step by hand | adopted; the "Protect main" ruleset was disabled that day, its pull-request rule kept ([Features](#branch-protection-ruleset-protect-main)) | [ADR-008](decisions/ADR-008-develop-on-main-without-automated-tests.md), [CONTRIBUTING](../CONTRIBUTING.md#build-and-run) |
| 2026-11-07 | Mapping settings: slam_toolbox's `fine_search_angle_offset` 0.00087 rad (0.05°) instead of the sample's 0.2°; the survey driven at 0.4 m/s with turns at 0.2 rad/s; nothing else running on the laptop and no ROS command-line tool started during the drive. The committed map is run 1 of 3: `check_map` 0.043 m, 0.015°, P95 0.055 m, no ghost walls; run 2 missed the offset limit by 4 mm (0.054 m), run 3 passed (0.047 m) | The setting is the fine scan match's angle step, so 0.2° steps left the map turned by 0.25°. The EKF lags ground truth by about 19 ms, which misplaces scans taken while turning (0.54° at 0.5 rad/s). A second Gazebo stalled the wheel odometry for 0.08-0.35 s, and starting a command-line tool paused it for 0.07-0.28 s. The cause of a 4-5 cm south-west offset in every map is not found yet | adopted | [maps/README.md](../src/warehouse_navigation/maps/README.md) |
| 2026-11-07 | `drive_route` sends its first command only once `diff_drive_controller`'s subscription is listed and matched and its publisher is 3 s old; the initial pose for AMCL waits the same way and is confirmed by AMCL's answer on `amcl_pose` | DDS matches the two ends of a connection separately: a command that reaches the controller before its end knows the publisher can arrive late, by then too old for `cmd_vel_timeout`, and is ignored (the first four commands of one run, 0.33-0.89 s late; corrected 2026-11-29: not resent, since the controller subscribes best effort, and what held them back is not known). With the wait, 6 of 6 starts were clean | adopted | [warehouse_system_tests](../src/warehouse_system_tests/README.md#drive_route) |
| 2026-11-08 | AMCL tuned on the evaluation: `max_beams` 60 → 240 and `alpha1`-`alpha4` 0.2 → 0.02, chosen one parameter at a time by replaying recorded drives through AMCL (the replay reproduced the live run's 464 poses exactly) | With Nav2's sample values the particle cloud stayed 0.15-0.45 m wide and the error wandered up to 0.26 m: the simulated odometry drifts only about 0.03 % of the distance driven. Two live survey drives with the tuned values passed every check (converged after 0.78 and 1.22 m, then within 0.092 and 0.090 m for 7 minutes). A real robot needs larger values, from its measured odometry error | adopted | [warehouse_navigation](../src/warehouse_navigation/README.md#amcl-what-changed-and-why) |
| 2026-11-08 | Long simulation runs on mains power with the lid open, under `systemd-inhibit --what=idle:sleep`; a run with a suspend in it does not count | The laptop suspends after 15 minutes idle on battery and when the lid closes; a suspend froze the first AMCL acceptance drive after 288 s | adopted | [Phase 2 report](phase-reports/phase-02-warehouse-world.md) |
| 2026-11-08 | Phase 2 done. Its acceptance is reworded for local runs (plan §9 and ADR-008: `generate --check` and `preview` replace the tests; the map, AMCL and IMU limits are unchanged) and met. [ADR-007](decisions/ADR-007-generate-the-warehouse-from-one-layout.md) records the layout decision; the learning report and the mapping GIF (0.18 MB, made by `map_timelapse` from the mapping bag) are written | Every criterion is measured with the tools; the report teaches the phase with exercises run against the real system | done | [Phase 2 report](phase-reports/phase-02-warehouse-world.md) |
| 2026-11-12 | Phase 3 in two parts, each closed by its own acceptance runs, learning report, ADR, GIF and tag: **Phase 3a, Nav2 navigation** (stages S0-S5, about 42 h; ADR-009, tag `phase-3a`), then **Phase 3b, warehouse rules, safety and robot revision C** (stages S6a-S11, about 31.5 h; ADR-010, tag `phase-3b`). The written acceptance is divided between them: the goal runs without zones, the command age and the physics step in 3a; zones, speed caps, safety fields and the goal runs with zones in 3b | The owner's answer to question Q6 of the Phase 3 plan (option b). Two finished, tagged parts of about 40 h each instead of one of about 75 h, and each report is written while its work is fresh; the split costs about 4.5 h | adopted | [Plan](PROJECT_PLAN.md), Phase 3 |
| 2026-11-12 | Robot revision C: two low corner lidars at 0.17 m in a groove round the body, so the robot sees obstacles from 0.17 m up on every side. The tote on the tray, its self-filter (`laser_filters`), the loaded acceptance checks and the loaded AMCL margin move to Phase 4; Phase 3 installs no new package | Q1 (C). The puck's scan plane at 0.34 m passes over low obstacles; the corner pair covers every side, as diagonal safety scanners do on industrial AMRs. The tote waits for Phase 4, which carries totes, and nothing needs sudo now | planned (Phase 3b) | [Plan](PROJECT_PLAN.md) §2.6 (Rev C) |
| 2026-11-12 | Teleop and Nav2 share the robot through `twist_mux`, in front of the collision monitor: teleop (priority 100) overrides Nav2 (priority 10), and both pass the same safety fields. While navigation runs, the teleop window drives in a manual mode capped at 0.3 m/s, and it never reverses faster than 0.3 m/s, the base's limit | Q2 (b). Commercial AMRs are driven by hand in a reduced-speed mode with their safety fields active; 0.3 m/s is the lowest zone cap, so manual driving keeps every zone's limit. The price: while Nav2's collision monitor is inactive, teleop does nothing (an unprotected bypass will be documented) | adopted (2026-11-29, stage S5) | [Plan](PROJECT_PLAN.md) §2.6 |
| 2026-11-12 | Keep-out zones as two masks that nest: for the planner, a lethal core 0.65 m round each zone with a 0.30 m cost ramp beyond it; for the controller, each zone grown by 0.10 m; the dock-bar boxes in both. The six filter servers run once, in the system scope, under their own lifecycle manager, apart from the map's; this amends plan D20 and D22 | Q3 (a). Paths keep off the core, so tracking error does not cost goals, while the controller's footprint check still stops the robot at a zone; a failing filter server must not reset the map that AMCL uses | planned (Phase 3b) | [Plan](PROJECT_PLAN.md) D20, D22 |
| 2026-11-12 | No checker tool for Phase 3's configuration: each stage reads the running system back by hand (`ros2 param get`, `ros2 topic info -v`, `ros2 lifecycle get`, `ros2 topic echo`), from a list the `warehouse_navigation` README will keep. `masks --report` stays, and the safety-field derivation is a printed table. On 2026-11-13 the owner accepted the sha256 of the mask cells that `masks --report` prints as the by-hand check of the masks | Q4 (c), and ADR-008: a change is checked by running the system. The price: a costmap left on silent defaults is caught only if the stage runs its checks | adopted | [ADR-008](decisions/ADR-008-develop-on-main-without-automated-tests.md) |
| 2026-11-12 | Phase 3 settles the physics step for Phase 9: Phase 3a measures 1, 2 and 5 ms steps and adopts the largest that passes; every comparison in Phase 3 uses three drives per condition | Q5 (a). Three robots with Nav2 run at a real-time factor of 0.59-0.68 at today's 1 ms step; one drive's largest AMCL error varies by about 37 mm, so one run per condition decides nothing | done (2026-11-28, stage S4: 1 ms kept) | [PC assessment](research/PC_ASSESSMENT.md), plan R3 |
| 2026-11-12 | The safety fields are sized for a reaction time of 0.25 s instead of the 0.2 s of plan §2.6 | The collision monitor waits 10-40 ms per command for the odometry transform, which 0.2 s left out; the fields grow by 1-5 cm, so they become more conservative | planned (Phase 3b) | [Plan](PROJECT_PLAN.md) §2.6 |
| 2026-11-13 | Tags `phase-1` on 14cb789 (the merge of pull request #2, 2026-11-05) and `phase-2` on 7da18a4 (Phase 2's documents, 2026-11-08), annotated like `phase-0` (on 73820c9) | CONTRIBUTING.md: a `phase-N` marker tag per finished phase. The owner chose the merge commit for Phase 1; the alternative was 2e487b6, the status commit that marked it merged | done | [CONTRIBUTING.md](../CONTRIBUTING.md) |
| 2026-11-13 | Phase 3a starts with stage S0, the Phase 2 leftovers: six wording fixes from the Phase 2 review (why a bag missed `tf_static`, the cell-centre share of the map offset, how often launch's shutdown error appears, the clock of the start-up times, the EKF's missed update when a tool joins, `PERCEPTION.md`'s status); `drive_route` keeps only its newest command (depth 1), names a subscription whose QoS can never match its publisher, acts on Ctrl-C only between its callbacks (a Ctrl-C inside rclpy could end it with a traceback and no stop command) and ignores a second Ctrl-C while it stops the robot; the plan's header and ADR lists brought up to date | The Phase 2 review's nine low findings, closed before the Nav2 work begins | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#drive_route) |
| 2026-11-13 | Stage S1, measuring the laptop. `measure_load`: the PC assessment's sampler as a tool. It is not a ROS node, because a node on sim time pays for every `/clock` message, and it reads Gazebo's `/world/<world>/stats` through the gz-transport Python bindings. It groups processes by command line and counts only those with its own `ROS_DOMAIN_ID` and `GZ_PARTITION`; it takes the machine total from `/proc/schedstat`; and it flags a suspend or MemAvailable below 1.5 GiB. `gz_gui:=false` runs Gazebo without its window while RViz stays on. `physics_step:=0.001\|0.002\|0.005` writes a copy of the world into the launch's log directory, and any other value stops the launch before Gazebo starts; the world files keep 1 ms. `evaluate_localization --odometry` brings back Phase 1's odometry checks as a measurement, judging turns in place from 80° rather than the planned 90° | The physics-step comparison of stage S4 needs RTF, CPU and odometry from the same runs (Q5 (a)), and the Gazebo window costs real time (PC assessment recommendations 1, 2 and 9). The step must divide the 10 ms period of the controller manager and the IMU. `drive_route`'s 90° corners turn 85.8° in place, because it stops a turn a few degrees early and turns the rest while driving, so a 90° threshold would judge none of them. Measured headless, robot standing: RTF 1.00 and steps of exactly 1, 2 and 5 ms. Gazebo used 1.57, 1.18 and 0.78 cores, more than the PC assessment's 0.70 at 1 ms. The power profile explains it: balanced here, performance then. A repeat at 1 ms under the performance profile cost Gazebo 0.90 cores (1.30 for the whole run), at 3.6 GHz instead of 2.5. Runs are compared only under one profile. The owner accepted the 80° turn threshold | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#measure_load), [warehouse_gazebo](../src/warehouse_gazebo/README.md#the-physics-step-physics_step) |
| 2026-11-16 | Stage S2a, Nav2 in the robot scope. Our `navigation.launch.py` starts one `component_container_isolated` per robot with the processed parameter file and the `/tf` remaps on its own command line, loads AMCL into it, and includes `nav2_bringup`'s `navigation_launch.py` composed, rather than `bringup_launch.py` (a map server per robot) or our own copy of Nav2's launch file. `nav2_params.yaml` keeps Nav2's style (plain node keys, `<robot_namespace>`); the launch writes in the footprint from `robot.yaml` and the tree paths. `base_footprint` in every section; stamped commands in the five servers that send or receive them; the velocity smoother stamps what it sends and starts a ramp to zero 0.2 s after the controller stops; the behavior server at 20 Hz; our copies of Nav2's two default trees without the back-up recovery, from the first run on; minimal docking and route server sections; AMCL composed only with navigation (plain nodes with `localization:=amcl`, as in Phase 2) | The costmaps are nodes the servers create inside the process and read only the process's parameter file: without it they run on defaults, silently (read back by hand, every value as planned). Nav2 1.3.13 publishes unstamped `Twist` by default, and the smoother's default repeated stamps let the base's command age reach its 0.15 s timeout. A tree whose behaviour has no server fails at load, so the stock trees would need the back-up behaviour, and with it Nav2 could reverse. Measured in two runs: all 14 lifecycle nodes active 12-19 s after the launch; a goal 8.3 m away reached in 9.6-9.7 s, 0.065-0.070 m and 0.038-0.041 rad from it by ground truth; held command age at most 0.071 s; RTF 1.00 | done | [warehouse_navigation](../src/warehouse_navigation/README.md#navigation-with-nav2-phase-3) |
| 2026-11-16 | Stage S2b, seeing Nav2 and checking it by hand. `nav.rviz` reads relative topics in `/robot1`, each display with a QoS its publisher can serve, and has Nav2's own panel: its source names the lifecycle managers relative, so it asks those in RViz's namespace (not yet seen, because RViz needs a screen). `sim.launch.py` also remaps `/goal_pose` and `/clicked_point` into the namespace. The `warehouse_navigation` README holds the checks H1-H7: the exact commands, the output each must print and what the known wrong values mean. `ros2 run warehouse_description safety_fields` works out what each band of the safety fields must cover from `robot.yaml` and `controllers.yaml`, with the sweep model of plan §3.4 now in `robot_config` (planned there for S7), and prints it next to the polygons of `nav2_params.yaml`. `robot.yaml` gets its `safety` section (reaction time, stop and rotation margins) now instead of with revision C in S7, so these inputs come from the file that holds the robot's numbers; no other revision C key comes early. `warehouse_description` does not declare `warehouse_navigation`, whose `nav2_params.yaml` the tool reads: `warehouse_navigation` depends on it, and colcon refuses the cycle | Q4 (c): the configuration is read back by hand, and the fields' derivation is a table, not a verdict; the safety scenarios of S8a and S8b are the verdict. Measured: H1-H7, run exactly as the README writes them, printed the stated values, with all 14 lifecycle nodes active 11.4-12.4 s after the launch; a scratch parameter file with a misspelt `footprint_padding` read back as `0.009999999776482582` for the local costmap and `0.04` for the global one; one `PoseStamped` on `/robot1/goal_pose`, what "2D Goal Pose" sends, drove the robot to the goal, 0.060-0.074 m and 0.067-0.095 rad from it by ground truth in three runs. Every band's spare is at least 0, and the model reproduces the plan's `sweep_check.py` to the millimetre | done | [warehouse_navigation](../src/warehouse_navigation/README.md#checking-nav2-by-hand), [warehouse_description](../src/warehouse_description/README.md#the-safety-fields-safety_fields), [warehouse_bringup](../src/warehouse_bringup/README.md#the-navigation-view-navrviz) |
| 2026-11-16 | Stage S3a, the navigation command line. A new ament_python package, `warehouse_ops`, for operator tools (plan P3-D21), with `ros2 run warehouse_ops navigate`: named locations from the installed location registry (its schema version and frame checked; docked poses listed but refused, since the docking server drives there in Phase 5), poses with `--pose`, one `NavigateToPose` goal per pose by default (each pose gets its own result, and the first failure stops the robot), `--through` and `--waypoints`. It checks AMCL itself and then calls `waitUntilNav2Active(localizer='robot_localization')`, so `BasicNavigator` never publishes its initial pose at the origin. rclpy's signal handlers are off: the first Ctrl-C cancels the goal and waits until Nav2 confirms it, a second one leaves at once, and once the tool exits it ignores further signals. It runs on the wall clock: its goals carry no time, and a Python node on sim time pays for every `/clock` message | Plan S3a and risk R3-14: with the default localizer `BasicNavigator` publishes an initial pose of (0, 0, 0) until AMCL answers (`nav2_simple_commander/robot_navigator.py:495-503, 795-801`). rclpy's default handler shuts the context down at the first Ctrl-C, before a cancel can go out; and at exit Python puts the default handlers back, so a late second Ctrl-C killed the process (`ros2 run` exited with 254) until the tool ignored signals while exiting. Measured in two headless runs: 46 poses listed; `--to pick_2_03` 0.013-0.020 m from the pose by ground truth; Ctrl-C at 1.0 m/s: `CANCELED` 77-146 ms after the signal, the robot below 0.05 m/s after 1.09-1.18 s, exit 130; two Ctrl-Cs, 50 ms apart or the second while cancelling: exit 130, no traceback; `--pose 4.15 5.0 0` `FAILED` with 208 `NO_VALID_PATH` after 22-23 s, exit 1; nothing on `initialpose` in 19 runs. Found: the collision monitor stops the robot for 10-40 s at a time at the mouths of the pick aisles and on a diagonal approach to the packing counter (inside the `fast` field), each time until the progress checker fails the controller and a recovery runs; probably because the open-loop velocity smoother keeps the command in its band while the robot stands. The stops added up to 42-44 s on pick_1_01 and 97-136 s on drop_pack_1, which failed once (105 `FAILED_TO_MAKE_PROGRESS`); from the spawn, along the counter, 0.6 s. The fields and the smoother are S2a's configuration and were not changed | done | [warehouse_ops](../src/warehouse_ops/README.md) |
| 2026-11-17 | Stage S3b, the navigation benchmark. `goal_set` writes the frozen goal set `warehouse_50.yaml` from the source tree (layout, robot, the committed SLAM map), as `generate` does, and rewrites it only when its text changes. Its rules: a free 0.556 m goal circle in the SLAM map and in `rasterize`'s ideal map, measured exactly to the nearest occupied or unknown cell; at least 0.95 m from every keepout zone's true polygon (the 0.65 m planning core and the 0.30 m ramp of Phase 3b); in the free space of the robot centre connected to the spawn, in both maps and without the cores; 3 m from the goal before; a uniform yaw. Candidates come from `random.Random(1).random()`, are rounded before they are checked and are written with fixed decimals; the header lists the inputs' sha256. `nav_benchmark` waits for Nav2 as `navigate` does and never publishes an initial pose; it runs on the wall clock and takes sim time from ground truth's stamps; it starts `ros2 bag record` (after Nav2 is active, `--use-sim-time`, no `/clock`, no scans, plan §3.6's topics plus the `navigate_to_pose` action status, a hidden topic) and `measure_load --duration 0` (new: until stopped) in sessions of their own, and stops them with SIGTERM; the bag folder is the run folder, with `results.json` (per goal, and the run's configuration read from the nodes) next to the MCAP file; each goal has a timeout of 60 s + 4 s per metre, in sim time. `evaluate_navigation` cuts the bag into goal windows by the action status and judges the Phase 3a limits: at least 96 % of the goals sent (48 of 50), held command age p99.9 under 0.12 s and never over 0.15 s, no base timeout while the held command is not zero, RTF at least 0.95, and the run rules. It also measures the collision monitor's holds per goal: inputs that are not zero, matched by stamp to a zero or missing output | Plan S3b and P3-D22: every later stage compares on the same goals, so the set must not change with the masks or with a run. The owner chose to record S3a's stalls as the baseline before fixing them (2026-11-17), so the evaluator measures the holds the fix will be judged on. The action status puts goal windows and results in the bag itself, so a bag can be judged, and checked, without `results.json`; `/rosout` is transient local, so events are counted per goal window. Measured: two `goal_set` runs wrote the same bytes (sha256 8df04cec…), 50 goals from 120 candidates, the tightest 0.580 m clear in the SLAM map and 1.03 m from a keepout zone. The baseline (goals 1-10, 5 min, a 45 MB bag) passed 6 of 6 checks: 10 of 10 goals, 0.032-0.095 m from their poses; held command age p99.9 0.081 s, at most 0.082 s; no base timeout while moving; RTF 1.000. The monitor held the robot for 62.0 s of 283.4 s: 9.0 + 10.2 s at the north mouth of aisle 3 and 41.2 s at the west end of the cross aisle, each time while the smoother asked for 0.5-0.95 m/s (band `fast`) and the robot stood. A separate reading of the bag gave the same numbers. A Ctrl-C during a goal at 1.0 m/s: Nav2 confirmed the cancel in 24 ms, exit code 130 after 1.8 s, and the bag, readable, ends with the robot standing | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#the-navigation-benchmark) |
| 2026-11-17 | The stall fix, between stages S3b and S4: three values of Regulated Pure Pursuit in `nav2_params.yaml`, so that it asks for 0.5 m/s or less in tight curves and close to obstacles. `regulated_linear_scaling_min_radius` 1.0 → 2.5 m: a curve of radius R below 2.5 m is driven at 1.0 m/s × R / 2.5, not below RPP's floor of 0.25 m/s, so every curve tighter than 1.25 m at 0.5 m/s or less. `cost_scaling_dist` 0.6 → 0.7 m and `cost_scaling_gain` 1.0 → 0.5: within 0.7 m of an obstacle at most 0.5 m/s (RPP sees an obstacle only through the cost under the robot, which is 0 beyond the inflation radius of 0.70 m). The safety fields, the rest of the collision monitor, the velocity smoother (still open loop), the progress and goal checkers, the costmaps, the planner, the trees and AMCL are unchanged. Tried on goals 1-10 and not taken: a 2.0 m radius with RPP's slow-down for the goal over 1.0 m instead of 0.6 m (a 20.7 s hold remained); the smoother in closed loop (no long hold, but the robot accelerated at 0.15 m/s², braked at 0.30 m/s² and overshot goals by up to 0.73 m); a 2.0 m radius with the cost scaling (holds up to 1.2 s, against one of 0.7 s with 2.5 m) | The owner's decision after S3b: speed settings only, no safety limit loosened; done when three runs of goals 1-20, each from a fresh launch with the robot at its spawn, reach every goal with no monitor hold over 2 s and pass the six checks. The S3b baseline held the robot still for 19-22 % of the goal time, up to 41 s at once: the monitor picks its field by the commanded speed, and while the `fast` field held the robot in a turn at an aisle mouth or near a row end, RPP kept asking for 0.5-0.95 m/s and the open-loop smoother passed that on, until the progress checker failed the controller. Measured in three runs of goals 1-20: 20 of 20 each, the longest hold 0.8 s, 6 of 6 checks, RTF 0.999-1.000. Goals 1-10 took 234.7-237.8 s against 283.4 s and 270.9 s before (with 62.0 s and 51.9 s of holds); the seven goals that stalled in neither S3b run took 3-4 % longer. Goals 11-20, not used to choose the values, held the robot for at most 0.4 s. A first run of goals 1-10 is void: a Wi-Fi network switch broke Nav2's bond with the collision monitor. Still open, outside the acceptance: on the diagonal approach from `pick_1_01` to `drop_pack_1` the robot stands at the packing counter for up to 19.4 s at a time (bands `fast`, `aisle` and `slow`). Speed settings could fix that only by slowing the end of every goal, so it waits for the owner's decision on the approach, the field shapes or the drop pose | adopted | [warehouse_system_tests](../src/warehouse_system_tests/README.md#measured-after-the-stall-fix), [warehouse_navigation](../src/warehouse_navigation/README.md#the-safety-fields) |
| 2026-11-28 | Stage S4, the physics step: the world files keep **1 ms** (plan P3-D23). Each step had its own runs, each from a fresh launch with `physics_step:=` (1 ms too), headless, alone on the laptop, on the performance power profile: three drives of Phase 2's acceptance route (`localization:=amcl`, the survey at 0.5 m/s after 30 s standing, started 0.3 m, -0.3 m and 8° off) judged with `evaluate_localization --odometry`, one run of goals 1-20 with `nav_benchmark` and `evaluate_navigation`, and `measure_load` throughout. The rule, fixed before the runs (Q5 (a)), takes the largest step, 5 ms and then 2 ms, at which odometry stays under 1 % on every straight and 2 % on every turn of the three drives, the IMU's σ within ±20 %, AMCL passes against 1 ms, goals 1-20 at most one fewer than at 1 ms, and RTF at least 0.99. 5 ms fails on odometry (the EKF's worst straight 10.8-13.2 % in each of five drives, against the 1 % limit) and on AMCL (no drive converged within 2 m); 2 ms fails on odometry (the EKF's worst straight 1.075 % and 1.429 % in two of three drives) and on AMCL (one drive's error rose again to 0.111 m, so it converged only after 132.3 m). The IMU (σ 0.98-1.03 times `robot.yaml`'s), the goals (20 of 20 at every step) and the RTF (1.000 at every step) pass. MPPI, the stage's optional part, was not run | The odometry fails because of the controllers' update stamps, not the physics: they follow `/clock` and fall one physics step early or late in 6-10 %, 12-30 % and 29-39 % of the 10 ms cycles at 1, 2 and 5 ms. `diff_drive_controller` divides 10 ms of wheel travel by the stamp interval, so the speed it reports, which the EKF integrates, reads high: +0.07 to +0.14 %, +0.33 to +1.14 % and +10.3 to +12.5 % against ground truth. The wheel odometry's own pose stayed within 0.04 %. AMCL is tuned for odometry that drifts 0.03 %, so at 5 ms it was off by up to 0.76-1.27 m; Nav2 still reached all 20 goals by AMCL's estimate, but stopped up to 0.315 m from them by ground truth (0.150 m at 1 ms). What a larger step would save, measured with Nav2: 1.28 cores at 5 ms and 1.77 at 2 ms against 2.96 at 1 ms. It first needs a speed that does not depend on those stamps (candidates, not tried: `diff_drive_controller`'s `position_feedback: false`, or the EKF fusing the wheel odometry's pose); until then Phase 9 starts from S4's table. The repeat rule added two drives at 5 ms, whose first three maxima lay 0.48 m apart (1 ms: 0.017 m, 2 ms: 0.025 m). Four drives did not count and were repeated: a mistake in the run script, Gazebo stopped twice by another simulation on the laptop, and other programs using up to 8.9 cores | adopted | [warehouse_gazebo](../src/warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared) |
| 2026-11-29 | Stage S5, command arbitration and the manual mode. `robot.launch.py` starts `twist_mux` (4.5.0) in the robot's namespace for every hardware itself, because the packaged launch file's absolute `/cmd_vel_out` remap never matches inside `/robot1`, with `config/twist_mux.yaml`: teleop's `cmd_vel_teleop` (priority 100) over Nav2's `cmd_vel_smoothed` (priority 10), timeouts 0.5 s, stamped, on the node's sim-time clock. Its output is `cmd_vel` without navigation and `cmd_vel_mux` with it, and the collision monitor reads `cmd_vel_mux`. The teleop window publishes on `cmd_vel_teleop` (reliable, keep last 1), never reverses faster than 0.3 m/s (`max_reverse_speed`) and, while Nav2's collision monitor exists in its namespace, drives forward and backward at 0.3 m/s at most (`manual_mode_speed`, the manual mode); its top line says which mode is on. `-r cmd_vel_teleop:=cmd_vel` is the documented, unprotected bypass for when the monitor is inactive. `drive_route --cmd-topic` (default `cmd_vel`) refuses `cmd_vel` while the monitor runs. `safety_scenarios` is new, with its first case `mux_override` | Plan P3-D13, P3-D14 and P3-D36, the owner's answer Q2 (b): the collision monitor checks only what passes through it, so teleop goes through the mux in front of it, the same way in every mode. Found while checking: DDS discovery tells a new node the other nodes' names 1-4 s after it starts, later than their endpoints. The first refusal check (the node name, 3 s after the start) missed the monitor, and drive_route drove the smoke route on `cmd_vel` next to Nav2; the window, deciding after a fixed 2 s, once went green with the manual mode off 0.2 s before it saw the monitor, and took Gazebo for mock hardware, stamping one second of commands with wall time. Now drive_route waits until the nodes behind its topic's endpoints are named and also counts the monitor's `get_state` service, and the window decides only once the graph has stopped changing for 3 s. twist_mux's and `diff_drive_controller`'s subscriptions are best effort (their code asks for the system default QoS, which Fast DDS makes best effort), so H8 cannot show every endpoint reliable as the plan expected; every publisher is reliable. Measured in headless Gazebo, 1 ms, on the performance power profile: H1, H3, H5 and H8 printed the README's values (H5: the monitor reads `cmd_vel_mux`); `mux_override`, the override started at 0.94 m/s by ground truth: the robot stood 0.72 s after the first zero command (limit 0.8 s), Nav2's commands reached `cmd_vel` again 0.53 s after the last one (limit 0.7 s), none reached it during the override, and the goal succeeded; with the window at its top speed of 1.20 m/s, holding the up arrow sent 0.30 m/s with Nav2 and 1.20 m/s without, the down arrow -0.30 m/s both ways; `drive_route` with Nav2 refused `cmd_vel` (exit 2, nothing sent) and drove the smoke route through `cmd_vel_teleop`; without Nav2 it drove Phase 2's acceptance drive on `cmd_vel` (175.6 m in 7 min 12 s, 0.02 m from the last waypoint; `evaluate_localization --odometry` 8 of 8, AMCL within 0.075 m); the plan's "See it": during `navigate --to pick_4_07` the window held the up arrow for 2 s, the robot drove 0.300 m/s, Nav2's commands reached the base 0.55 s after the window's last one and the goal succeeded; goals 1-20 with the mux in the chain: 20 of 20 in two runs, 6 of 6 checks each, held command age p99.9 0.081 and 0.082 s, at most 0.082 s, as in S4's 1 ms run (0.081 / 0.082 s), RTF 1.000 and 0.998; twist_mux passed on every one of Nav2's commands within 2 ms (99 % within 1 ms) and costs 0.07 cores, and the monitor's delay stayed at 20 ms median. Run 1 held the robot 10.1 s at goal 10, the tightest goal of the set next to the south wall, before a recovery: the stall the stall fix left open, a straight approach towards a wall (it stopped 0.70 m from the goal, outside RPP's 0.6 m slow-down for the goal, so the open-loop smoother kept band `fast`). In all ten earlier runs of goals 1-20 the longest hold was at that goal too, 0.4-0.8 s, and run 2 held it 0.7 s there | adopted | [warehouse_bringup](../src/warehouse_bringup/README.md#driving-with-teleop), [warehouse_navigation](../src/warehouse_navigation/README.md#checking-nav2-by-hand), [warehouse_system_tests](../src/warehouse_system_tests/README.md#safety-scenarios) |
| 2026-11-29 | Stage 3a-runs, Phase 3a's acceptance runs and its GIF. Three runs of all 50 goals of the frozen set, each from a fresh launch (`navigation:=true`, headless, the world file's 1 ms step, the robot at its spawn, the performance power profile, on mains, no other simulation), with `nav_benchmark --goals 50` and `evaluate_navigation`: 50 of 50 goals in each run and 6 of 6 checks; held command age p99.9 0.081, 0.081 and 0.082 s, at most 0.082, 0.082 and 0.092 s (limits 0.12 s and 0.15 s); no base timeout while moving; RTF 1.000, 1.000 and 0.998 (limit 0.95); no recovery, 7-9 holds per run, none over 0.6 s; 3.04-3.12 cores. Goals 21-50 were driven for the first time, and nothing was changed because of them (P3-D22). Information, judged in Phase 3b: AMCL's error over the goals 0.028-0.029 m on average and at most 0.090, 0.104 and 0.0997 m (one pose of run 2, at goal 38, over 0.10 m); no keepout entry by the zones' true polygons, the nearest pass 0.93 m from a dock bar's keepout box (R3-27); the speed zones crossed at up to 1.00 m/s, since no speed filter exists before S6b. Then `safety_scenarios mux_override` passed 3 of 3 again (the robot stood 0.70 s after the first zero command, and Nav2's commands came back 0.54 s after the last one), and H1-H8 printed the `warehouse_navigation` README's values, H8 with twist_mux's and `diff_drive_controller`'s subscriptions best effort, as the README states. `map_timelapse --nav` is new: it draws a navigation bag as a GIF, headless (the saved map, the footprint trail coloured by ground-truth speed, Nav2's plan and goal, and who drives), built so that S9 can add the zones; `safety_scenarios` records Nav2's `plan` for it. The Phase 3a GIF, `docs/media/phase-03a-navigation.gif`, is that `mux_override` run: 221 frames, 0.09 MB | The Phase 3a acceptance (plan §1 and stage 3a-runs): at least 48 of 50 goals per run, the held command age under 0.12 s for 99.9 % and never over 0.15 s while moving, no base timeout while moving, an RTF of at least 0.95 on average, `mux_override` passing, H1-H8 printing their values and a GIF of at most 3 MB. A first run 3 is void: programs outside the simulation took the free memory from 7.5 GB to 1.4 GB in two minutes, and the run's memory guard stopped the launch during goal 12; it was driven again after a restart. The repeat had bursts of load from other programs of up to 4.5 cores (RTF 0.946 over its worst 10 s; its largest held command age, 0.092 s, came at the start of one) and still passed every check, so it counts. H1 printed nothing when it was the first `ros2` command after the daemon had been stopped, because the command then looks for nodes itself for only 0.5 s; run again 5 s later it printed all 14 nodes active, and the `warehouse_navigation` README now says so | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#phase-3a-acceptance-runs), [warehouse_navigation](../src/warehouse_navigation/README.md#checking-nav2-by-hand) |
| 2026-11-29 | Stage 3a-docs, Phase 3a's documents: the learning report `docs/phase-reports/phase-03a-nav2-navigation.md` (14 concepts, 11 problems told as symptom, cause, fix and lesson, the measured results against the Phase 3a acceptance, nine exercises) and ADR-009, "Bring up Nav2 per robot and judge it by measured runs" (plan D6 and the robot scope of D20; P3-D1 to P3-D7, P3-D12 to P3-D16, P3-D21 to P3-D24, P3-D26 to P3-D28, P3-D30, P3-D33, P3-D34, P3-D36 and P3-D37), with its index row. The plan's §5 now holds Phase 3a as built, with its measured numbers, and Phase 3b as planned; its §2.3, §2.5, §2.6, §3, §4 and §7 follow what was built, among them that twist_mux and `diff_drive_controller` subscribe best effort. Corrections: the Phase 2 report's problem 7 and the `drive_route` README no longer explain the late first commands with reliable resends, since the controller's subscription is best effort (what held them back is not known); the `catch_all` comment in `nav2_params.yaml` says 0.870 m to the sides, as `safety_fields` derives (no value changed). AMCL's thin margin in the acceptance runs, and why `evaluate_localization` exits 1 on a benchmark bag (no IMU recorded), are written where AMCL's numbers are | Plan stage 3a-docs: each part's report and ADR are written while its work is fresh, before its review and tag. Every command of the report's "Try it yourself" was run as written on 2026-11-29, headless (`rviz:=false` added), in a clean shell: a goal reached 0.07 m from (8.2, 1.5) by ground truth; `navigate` ended with exit codes 0, 1 (208 `NO_VALID_PATH`) and 130 (Ctrl-C, `CANCELED`); a misspelt `footprint_padding` read back as `0.009999999776482582`; `mux_override` passed 3 of 3 (0.72 s, 0.54 s); three goals of the frozen set passed 6 of 6 checks (held command age at most 0.081 s); the 5 ms and 1 ms steps measured 5.000 and 1.000 ms (Gazebo 0.38 and 0.81 cores), and 4 ms was refused | done | [Phase 3a report](phase-reports/phase-03a-nav2-navigation.md), [ADR-009](decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md) |
| 2026-12-06 | Stage 3a-close, the fixes from the review of Phase 3a. `evaluate_navigation` judges the goals against `results.json`'s `requested` count, and only in a run whose `status` is `completed`: a goal requested without an entry (never sent, or running when the run ended) counts as not succeeded, and a goal that only the bag's action status shows is listed as `#N` but not counted; without `results.json` the goals the bag saw start are counted, as before. The velocity smoother's ramp to zero is now described as it is (`nav2_params.yaml`, ADR-009, the report's concept 9, the `warehouse_navigation` and `warehouse_bringup` READMEs): in Nav2 1.3.13 its stamps run up to about 1 s ahead of the clock, so during the ramp the base's 0.15 s timeout is no backstop | The old rule counted only the goals in `results.json`, "of the goals sent": the first 36 goals of an acceptance run, marked `failed`, passed as 36 of 36, and a run stopped during goal 25 would have passed too. The three acceptance runs were complete (`completed`, 50 of 50 requested), and the new rule gives them 6 of 6 checks again. The smoother: from the second step after `velocity_timeout` on, each stamp is the previous step's time plus the whole time since the controller's last command (`velocity_smoother.cpp:318-338`), and `diff_drive_controller` accepts a stamp from the future, so if twist_mux or the collision monitor stopped forwarding during the ramp, the base would keep the last ramp command for up to about 1.25 s instead of 0.15 s. Worked out from the source, not measured. The setting stays: the default stamps bring back the stop-start driving | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#evaluate_navigation), [warehouse_navigation](../src/warehouse_navigation/README.md#from-a-goal-to-the-wheels) |
| 2026-12-06 | Stage 3a-close, Phase 3a closed and tagged `phase-3a`. An independent review of `7da18a4..HEAD` against the Phase 3a plan in three parts (the navigation stack, the tools, the plan and the documents), each finding above low checked a second time: two medium findings, both fixed (row above) and checked again, none above low open. A clean build from a fresh clone of GitHub: 7 packages, no warnings. The demo, headless: `navigate --to pick_4_07` from the spawn (20.1 m), with a 2.5 s teleop override at 0.80 m/s on `cmd_vel_teleop` | The plan's 3a-close: done when no finding above low is open. In the demo the base's command was zero 0.021 s after the first teleop message, the robot stood 0.64 s after it (mux_override: 0.70 s), and Nav2's commands reached the base again 0.537 s after the last one (0.54 s); the goal ended SUCCEEDED after 31.1 s, 0.11 m from `pick_4_07`, no recoveries, exit code 0. Low findings left open for Phase 3b or later: `catch_all` selects only up to 1.25 m/s and 2.05 rad/s, so `teleop_twist_keyboard` raised past them is checked against the last band (S8a); the teleop window's status after Nav2's container exits and its Space key while a goal runs; `sim.launch.py`'s docstring calls `hardware:=mock` the CI mode; `nav_benchmark` drops a goal on a `RunError` and waits if the action server goes away; `navigate` keeps the previous goal's feedback; `evaluate_localization` prints only statistics after convergence; the root README's Try it command opens RViz (add `rviz:=false` when headless); the wording of `evaluate_navigation`'s line for a requested goal without an entry. The Phase 0 and Phase 1 reports and two old log rows now describe their reviews without naming the tools used | done | [Phase 3a report](phase-reports/phase-03a-nav2-navigation.md) |
| 2026-12-06 | Stage S6a, the keep-out and speed masks (plan §3.3). `masks.py` builds three masks on the layout's own grid (`rasterize.grid()`: 636 x 428 cells of 0.05 m, south-west corner (-2.2, -2.7)): the planning mask, 100 within the 0.65 m core of each keep-out zone and 99 down to 1 over a 0.30 m ramp; the controller mask, 100 within 0.10 m; the speed mask, the limit x 100 within each speed zone's braking margin, the lower where two meet. `layout.yaml` gains `zones.margins` (localization 0.10 m, raster cell 0.05 m, ramp 0.30 m, filter latency 0.20 s); the core comes from `robot.yaml` (padded corner radius 0.456 m), and Nav2's top speed and braking from the velocity smoother's `max_velocity` and `max_decel` in `nav2_params.yaml`, read rather than copied (robot.yaml's `operating_limits` come in S7). A cell belongs to a grown zone if any part of it does, measured exactly from the cell's square to the polygon and rounded to a micrometre, instead of the plan's distance transform from cell centres. `generate` writes the six files into `warehouse_navigation/masks/` (its `Output` now holds bytes) and `--check` covers them; CMake installs the folder. Scale mode for the planning and speed masks (`occupied_thresh` 1.0, `free_thresh` 0.0: the value v is the grey 2.55 x (100 - v), rounded), trinary for the controller mask. The `masks` command checks nine rules (zones, core, ramp, controller, nesting, speed, files, goal poses, connectivity) and prints the margins, each mask's grid and cell hash, the 46 registry poses and an overlay | The planner checks only the robot's centre and the controller the padded outline, so the planning mask is grown by the turning radius and the controller mask only by the localization error, and the two must nest. Exact cell distances make the masks the same on every computer and the margins exact where a centre-based transform can be off by half a cell diagonal; reading Nav2's limits keeps one source for them. Measured: margins core 0.627 -> 0.65 m, speed 0.755 -> 0.80 m (0.3 m/s) and 0.675 -> 0.70 m (0.5 m/s); 53,700 core and 9,192 ramp cells (along a straight edge 83, 66, 50, 34, 17, 1), 36,384 controller cells, 23,802 cells at 30 and 55,040 at 50, none unknown; nesting gap 0.500 m against the 0.456 m corner radius; the staging poses 0.320 m outside the core with their goal circles 0.264 m clear of the controller mask (the plan expected 0.19-0.26 m); one free region of 149,108 cells (372.8 m²) holding all 43 goal poses. All nine rules pass. Two `generate` runs, and a write from an empty folder, gave the same bytes; the world, the registry and the inventory are unchanged. A separate decoder that follows `map_io.cpp` (float32, `std::round`) reads the files back to the report's three cell hashes and grids, and maps the 256 grey levels onto every value 0-100. The pose table agrees with the plan's `keepout_check.py` on every pose's nearest zone, distance and centre-to-core; for 25 poses whose nearest zone point is a corner the circle-to-controller value is 0.001-0.009 m smaller, because the rasterised mask reaches up to 0.158 m past a corner where the script assumes 0.15 m. The goal set's header still lists the old `layout.yaml` hash; a copy written now differs only in that line | done | [warehouse_layout](../src/warehouse_layout/README.md#the-keepout-and-speed-masks), [masks/README.md](../src/warehouse_navigation/masks/README.md) |
| 2026-12-06 | Stage S6b, the costmap filters (plan §3.3). `costmap_filters.launch.py`, started by `sim.launch.py` with `navigation:=true`, runs `/filter_container` (a `component_container_isolated`) in the system scope: a mask server (`nav2_map_server::MapServer`) and a filter info server (`CostmapFilterInfoServer`) per mask, and `lifecycle_manager_filters`. Its `masks` argument names the folder, and the launch stops naming any missing file. Every topic is absolute and latched. The global costmap runs a KeepoutFilter on the planning mask (`override_lethal_cost` false); the local costmap runs one on the controller mask (true, plan P3-D32) and a SpeedFilter (type 2, absolute: limit = value x 0.01 m/s) that publishes on `<robot_namespace>/speed_limit`. `nav.rviz` shows the planning keep-out mask and the speed mask, with the controller mask switched off. `zones.py` takes the core from `masks.margins()` instead of a copied constant; `goal_set` keeps its own 0.65 m and 0.30 m, so the frozen goal set is unchanged. `nav_benchmark` records each costmap's `filters`; `evaluate_navigation` judges the three zone checks when they are not empty, and gains `--allowed-failures N`. The README's H1 now lists 20 lifecycle nodes. The new H9 checks the info messages, the masks' cell hashes against `masks --report`, the filters' parameters, and the one publisher and one subscriber of `/robot1/speed_limit` | One process and one DDS participant for the six servers (ROS 2 skill, `lifecycle-components.md` §5-6). A lifecycle manager of their own, so a filter server never resets the map server. Absolute names, because the filter subscribes to the mask topic exactly as the info names it. The speed filter only in the local costmap, which updates at 10 Hz. Measured headless under the performance profile: H1 printed its 20 lines `active [3]` at the first try, 17 s after the launch, and H9 the stated values, the three hashes equal. `navigate --pose 25.0 10.25 0`: SUCCEEDED in 48.6 s, 28.4 m, no recovery. `speed_limit` read 0.3 (0.29999999329447746) at the packing area and the staff crossing, 0.5 three times at aisle ends, and 0.0 after each; the path bent round the forklift area, the outline 0.72 m from it. `nav_benchmark --goals 20`: 20 of 20 goals and 9 of 9 checks with `--allowed-failures 1`. There was no keepout entry (the outline at least 0.87 m from a zone, the centre at least 0.51 m outside every core, at goal 12); in the 6 speed zones entered, commands and speeds reached the cap and never passed it; and there was no `Pose is in keepout zone`. Held command age p99.9 0.081 s, max 0.082 s; RTF 0.996 (0.966 over the worst 10 s). The goals took 616.3 s against 447.6 s in S5, over the same 316.2 m (172.5 s under 0.3 m/s, 100.1 s under 0.5 m/s); `filter_container` used 0.42 cores, the run 3.98. `navigate --pose 25.0 6.5 0`, inside the forklift area: FAILED, 208 NO_VALID_PATH, exit code 1, after 23.9 s (six recovery rounds, 16 recoveries). The robot only turned in place, its outline at least 0.80 m from the area. No tuning: `keepout_ramp` and the core are unchanged. Open for the owner: (1) goals 2 and 7 turned back and forth at the edge of the goal tolerance until the progress checker failed (3 recoveries each), because the Rotation Shim checks the position again at each 1 Hz replan; (2) a local clear resets the SpeedFilter to base 0 and multiplier 1 but keeps the old mask, so `speed_limit` once read 30.0 for 0.1 s; (3) 5 of 7 local clears outlasted the tree's 20 ms `default_server_timeout`, against none of 80 before S6b | done | [warehouse_navigation](../src/warehouse_navigation/README.md#keep-out-and-speed-zones), [warehouse_system_tests](../src/warehouse_system_tests/README.md#measured-with-the-zones-stage-s6b) |
| 2026-12-06 | Stage S6c, the fixes for the costmap clears. (1) `speed_limit_guard`, a Python node of `warehouse_navigation` that `navigation.launch.py` starts next to `nav2_container`: the local costmap's SpeedFilter now publishes on `<robot_namespace>/speed_limit_raw`, and the guard passes each limit on to `speed_limit`, the controller's topic, if it is a zone's limit (value x multiplier + base for each value in the mask, read from the same latched info and mask: 0.3 and 0.5 m/s) or 0.0; anything else goes on as the lowest zone limit, 0.3 m/s, with a warning. It runs on the wall clock, and the launch ends if it stops (`on_exit=Shutdown`). (2) `server_timeout="100"` on the eight `ClearEntireCostmap` nodes of the two trees; `default_server_timeout` stays 20 ms. No mask, no tuned value and no safety limit changed. The README's H9 now checks `speed_limit_raw`, `speed_limit` and the guard's clock | The cause, from Nav2 1.3.13's source: a clear resets the SpeedFilter, which keeps its mask but goes back to base 0, multiplier 1 and the percentage flag off (`speed_filter.cpp` 90-93 and 262-272), so until its info arrives again it publishes the mask value as m/s (line 220), and RPP takes any limit (`regulated_pure_pursuit_controller.cpp` 492-510). A percentage filter would not help (the flag is reset too), nor any mask encoding (the reset value is the mask value, at least 1 m/s), nor a tree change (anything can call the service); Nav2 is not patched. Measured by driving three goals through the zones while clearing the local costmap whenever the robot moved faster than 0.1 m/s on a speed-mask cell. Before: 22 of 88 clears published 30.0 (8) or 50.0 (14) for 0.086-0.101 s; RPP asked for up to 50 m/s and, held back by the velocity smoother's 0.5 m/s², the robot was commanded 0.350 m/s in the packing area (cap 0.3) and 0.575 m/s at aisle 2's south end (cap 0.5); 26 commands and 67 ground-truth samples over a cap. After: over 65 clears `speed_limit_raw` carried 26 reset values and `speed_limit` only 0.0, 0.3 and 0.5; in the zones the maxima were the caps, none over; the guard adds at most 1 ms. A local clear took 13.2-28.3 ms (medians 17.4 and 18.5 ms, 153 calls; the global 6.0-24.6 ms), about 13 ms of it the filters' reset. A service node of the tree looks for its answer for 5 ms in each 10 ms tick and fails at the tick when its timeout has passed (`bt_service_node.hpp` 62-69, 193-218), so with 20 ms it saw only answers within about 15 ms: 77 of the 88 local clears took longer, and in S6b 5 of 7 timed out. 100 ms is over three times the slowest. The forklift goal again: none of its 11 clears timed out, the six rounds ran clear, turn, wait, clear, turn, wait, and it FAILED with 208 after 23.2 s, the robot only turning. On a fresh launch: `navigate --pose 25.0 10.25 0` SUCCEEDED in 49.3 s, `speed_limit` 0.3, 0.0, 0.5, 0.0, 0.3, 0.0 (packing area, aisle 3's south end, staff crossing). `nav_benchmark --goals 20`: 20 of 20 and 9 of 9 checks with `--allowed-failures 1`; no keepout entry (the outline at least 0.79 m from a zone), no speed over a cap in the 6 zones entered, no `Pose is in keepout zone`; held command age p99.9 and max 0.082 s; RTF 0.999 (0.984 over the worst 10 s), 3.94 cores; no recovery. Stopping the guard alone ended the launch within 2.1 s. Open for the owner: the back-and-forth at goals 2 and 7 (2 of 4 runs with the zones had it: S6b's first run at goals 2 and 7, S6c's check run at goal 7 with one recovery), but goal 7 still crawls in at 0.07-0.08 m/s under the staff crossing's limit and stops 0.12 m from the goal by ground truth; the options (the shim's `rotate_to_heading_once`, a larger goal tolerance, a faster approach, no replans near the goal, or leave it) are in the `warehouse_system_tests` README | done | [warehouse_navigation](../src/warehouse_navigation/README.md#what-a-clear-does-to-the-speed-limit), [warehouse_system_tests](../src/warehouse_system_tests/README.md#measured-after-the-clear-fixes-stage-s6c) |
| 2026-12-06 | Stage S7, robot revision C and test bodies (plan §3.5, Q1 (C), P3-D18). `robot.yaml` (revision C): a groove round the body from 0.14 to 0.20 m, set back 0.03 m; two corner lidars, `lidar_corner_fl` at (0.29, 0.21) facing +45° and `lidar_corner_rr` at (-0.29, -0.21) facing -135°, each 264° in 529 rays, 10 Hz, 0.05-10 m, σ 0.01 m, scan plane 0.17 m; and `operating_limits`, Nav2's speeds and braking (1.0 m/s, 1.0 rad/s, 0.5 m/s², -1.0 m/s², 2.5 rad/s²). `robot_config` reads every `lidar_*` block into one list (`robot.lidars`, the puck also as `robot.puck`) and stops on a missing puck, two lidars on one topic, a lidar below the deck whose plane is not in the groove, or an operating limit beyond the hard limit. The xacro builds the groove (`groove_link`) and calls `lidar_2d` three times. The bridge carries `scan_corner_fl` and `scan_corner_rr` (sensor-data QoS). Both costmaps' voxel layers and the collision monitor read the three scans (`puck corner_fl corner_rr`); AMCL stays on `scan`. `robot.rviz` and `nav.rviz` show all three. `masks.margins()` takes Nav2's top speed and braking from `operating_limits`, and `generate` and `masks` stop while the velocity smoother's `max_velocity[0]` or `max_decel[0]` differ (`check_nav2_limits`). `gz_world.py` creates, moves and removes test bodies through Gazebo's own services. `safety_scenarios coverage` stands a 0.07 m post 0.02 m from the outline at 8 bearings, 1.0 m and 0.20 m tall, and `coverage --empty` looks for the robot's own points. No tote, no self-filter and no new package (Q1 (C)) | The puck at 0.34 m misses whatever is lower; two diagonal lidars at 0.17 m see all round from there up, as industrial AMRs cover their corners with diagonal safety scanners (plan Q1). 0.17 m clears the wheels' visual tops (0.15 m) and arches (0.165 m) and stays under a 0.20 m test body; the groove keeps the body out of the plane, because `gpu_lidar` renders visuals and would see it. A voxel layer keeps a low mark that the puck's higher rays pass over. One source for the speeds and braking: `robot.yaml`, which holds the robot's numbers (plan §4.4). Nav2 cannot read it, so its smoother repeats them by hand, and the masks, sized from them, are not built while the two differ. `safety_fields` still reads the smoother: it asks which commands can reach the monitor. Measured headless at 1 ms under the performance profile: `scan_corner_fl` 9.998 Hz, `scan_corner_rr` 9.990 Hz, `scan` 9.983 Hz (100-scan windows, all 64 of them within 9.976-10.047 Hz); `coverage --empty` 4 of 4, 0 points within the outline + 0.01 m in 131 scans of each lidar; `coverage` 17 of 17: every placement showed in a corner scan with 14-97 points in the 0.48 m circle, the low post never in the puck's, and the model list was the world's 33 again; the See it (180°, low): 36 points in each of 41 rear-right scans, none in the others. H4: each corner scan has `gz_bridge` as its publisher and the two costmaps and the monitor as subscribers, best effort. H7: both voxel layers and the monitor list the three sources. The masks are byte-identical: `masks --report` 9 of 9, cell hashes keepout_global 810b95aa…, keepout_local d55f7111…, speed 480cfe1a…; `generate --check` all 9 files current. `navigate --pose 25.0 10.25 0`: SUCCEEDED in 48.5 s, 28.4 m, 606 scans of each lidar without a self-hit, no monitor stop. Goals 1-20, three runs: 20 of 20 and 9 of 9 each (600.6, 602.8 and 613.3 s), held command age p99.9 0.082 s; 5, 4 and 4 monitor stops, all where S6b and S6c stopped, none for an invalid source; in the run that recorded the scans, 6,498 scans per lidar without a self-hit, and at each stop the puck saw the nearest object as close as the front-left lidar. AMCL, three survey drives: largest errors 0.074, 0.069 and 0.075 m, pooled p95 0.050 m (S4 0.053 m; limit 0.063 m). Load in goals 1-20: 4.15 cores in both runs against 3.76-3.98 (mean 3.87) in S6b and S6c, 0.28 more (Gazebo 0.16, `nav2_container` 0.07, bridges 0.02): under P3-D18's 0.3, but close; RTF 1.000. Open for the owner: goal 2 turned back and forth again in the third run (3 of 7 runs with the zones) | done | [warehouse_description](../src/warehouse_description/README.md#design-notes), [warehouse_navigation](../src/warehouse_navigation/README.md#three-scans-revision-c), [warehouse_system_tests](../src/warehouse_system_tests/README.md#measured-with-the-corner-lidars-stage-s7) |
| 2026-12-06 | Stage S8a, the safety fields and turning in place (plan §3.4, P3-D29). `nav2_params.yaml`: the six bands keep the plan's ranges and polygons, and each now carries its derivation as a comment: the straight-ahead stopping length at the band's top speed (0.32 + v × 0.25 + v²/3.0 + 0.05 m: 0.475 m at 0.3, 0.578 m at 0.5, 0.953 m at 1.0, 1.15 m at the base's 1.2) and the need with turning (the outline swept for every command in the band, as the base carries it out, plus 0.05 m). One change: the `rotate` 24-gon's corners move from 0.484 to 0.485 m, so its sides (now 0.4806 m out at the nearest, before 0.4796 m) hold the 0.48 m circle, as the plan intends; the field grows by at most 1 mm. `safety_fields` also prints the monitor's sources matched to the lidars of `robot.yaml` (planes 0.34 and 0.17 m; a body under 0.17 m is in no scan), each band's points as configured (for H10), whether `rotate` holds the circle, and the band each key of teleop_twist_keyboard selects. `safety_scenarios turn_in_place`: at `coverage`'s 16 placements, per placement its own bag from before a reset (one zero command on `cmd_vel_teleop`, the state back to DO_NOTHING), then the post, then ω +1.0 and -1.0 rad/s for 2 s each at 20 Hz; judged from the bag. After each Gazebo call the tool spins for 0.1 s, so its sim clock is current before it stamps a command. The navigation README gains check H10, the fields the running monitor holds | Each band is sized for its fastest commands, because the monitor picks the field by the command and keeps it until the command changes band. The state topic is not enough evidence: it changes only with the polygon's name, keeps no history, and a late scan's STOP differs only in its name; so each placement starts from DO_NOTHING and is judged from its bag. teleop_twist_keyboard is documented, not catered for (the bands stay as the plan sets them). Measured headless at 1 ms under the performance profile, the robot at x 16, y 6: `safety_fields`: every spare 0 m or more (`rotate` 0.018 m; the least, `aisle`'s rear, 0.0001 m); H10 on two fresh launches: the six bands in order, each `points` string equal to `safety_fields`' line (`rotate` 406 characters); `turn_in_place` 65 of 65 checks in two runs, 16 of 16 placements each: all 80 turn commands on `cmd_vel_mux`, `cmd_vel` silent (but for the reset's zero in each run's first placement), one STOP `velocity_fields` 11-29 ms after the first turn command and no `invalid source`, yaw change 0.000°, the post 0.0200 m from the outline throughout, its points per scan exactly `coverage`'s (puck 13-27 for the tall post, 0 for the low one; a corner lidar 14-97 at every placement); resets brought DO_NOTHING 10-31 ms after the zero command. The first run had no spin after Gazebo calls: its last reset, right after a remove, reported 0.587 s, against 0.011 s with the spin. The See it (180°, low) passed 5 of 5: STOP 33 ms after the first command, 36 of the post's points in each of 51 rear-right scans, none in the others, no message on `cmd_vel`, and `diff_drive_controller` braking for want of commands once a second through the turn. Goals 1-20, run twice (the first run shared the laptop with other work, so it was repeated; the repeat met a 3-minute burst of other work): 20 of 20 and 9 of 9 each (604.3 and 598.5 s), held command age p99.9 0.082 s, no keepout entry, no speed cap exceeded, RTF 0.998 and 0.992 (0.734 over the burst's worst 10 s); 4 and 5 monitor stops, all for commands of the `fast` band (0.52-0.86 m/s), each within 0.1 m of a stop on the same goal before S8a (goals 10, 12, 14, 16, 19), 0.10-0.46 s long, none for an invalid source and none while turning in place. Load 4.34 and 4.40 cores against S7's 4.15, but over the samples in which the rest of the laptop used under 0.15 cores, 4.10 and 4.17, against 4.10 and 4.14 for S7's runs counted the same way: the fields cost nothing that shows. Goal 2 turned back and forth again in the first run (in at 0.05 m/s, 8.7 s turning in place, one recovery, no monitor stop): 4 of the 9 runs with the zones. teleop_twist_keyboard: at its defaults (0.5 m/s) its reverse keys select `catch_all`, whose 0.88 m sides stop the robot in a pick aisle; after the 8th press of `e` or `q` (2.14 rad/s) or the 10th of `w` (1.30 m/s; the 15th from `speed:=0.3`) a key's command is in no band, and the monitor keeps the field of the command before. Plan §3.4's "the catch-all covers every command the mux can pass" does not hold for it. Open for the owner: whether to widen `catch_all`'s command range (its polygon, sized for what the base carries out, would stay), cap teleop's commands before twist_mux, or leave it documented, as now | done | [warehouse_navigation](../src/warehouse_navigation/README.md#the-safety-fields), [warehouse_system_tests](../src/warehouse_system_tests/README.md#safety-scenarios), [warehouse_bringup](../src/warehouse_bringup/README.md#teleop_twist_keyboard-in-a-terminal) |
| 2026-12-06 | Goal-end stage: `catch_all` takes every command, and the turning back and forth at the goal is accepted (option (e)). `nav2_params.yaml`: `catch_all`'s band goes from -1.25 … 1.25 m/s and ±2.05 rad/s to no bounds (`.inf`), its polygon as it was; the Rotation Shim's `rotate_to_heading_once` was tried at `true` and stays at Nav2's default `false`, with a comment saying why. `robot_config.field_need()` cuts a band to the base's limits before it spreads its 7 x 7 commands (every need in the table unchanged to the millimetre; `catch_all`'s front 1.1829 m instead of 1.1833). `safety_fields` prints a fourth set, any command, and for teleop_twist_keyboard `in no band: none` after any number of presses; H10 also reads `catch_all`'s four bounds | teleop_twist_keyboard raises its speed and turn by 10 % per press without a limit, so any finite band ran out (after the 8th press of `e` or `q`), and the monitor then kept the field of the command before, such as `rotate`'s 0.485 m where 1.2 m/s needs 1.18 m ahead. The base clamps every command to its limits, for which the field was already sized, so only the band's range had to change. The shim checks the path's direction at every new path (`setPlan`, `nav2_rotation_shim_controller.cpp` 395), once a second, and near the goal the point it checks is the goal itself (283-286), so after a slow approach it turned the robot back and forth, most times until the progress checker failed: 6 episodes in 10 runs of goals 1-20 with the zones, 3 in a targeted run of 28 goals (goals 6 and 7, then 1 and 2, alternately). With `true`: no episode in two runs of goals 1-20, in which goal 2 always came in fast (two more runs were void: other work slowed the simulation, once during goal 7, where the held command age reached 0.179 s and two checks failed), but 3 in the targeted run, as many as without it (goal 7 once, goal 6 twice; two of them with the laptop otherwise idle), because each new path still resets the shim's check of the goal's position whatever the setting (line 398), and in between RPP arcs back towards the goal point. Goal 7's episode took 20.2 s and ended in a forward loop out to 0.74 m from the goal, and goal 2's slowest end looped out to 0.65 m without one. And after teleop turned the robot round on open floor, Nav2 drove a forward loop of 0.72-1.01 m, up to 0.79 m from where teleop left it, before it faced the goal, where `false` turns it in place (4 trials each); by the same code a recovery's 90° turn or a replan the other way would do the same, and in a 1.6 m pick aisle such a loop does not fit (both worked out, not measured). Option (d) has no clean form in Nav2 1.3.13 (`GoalReached` takes the navigator's `goal_reached_tol`, and the navigator's blackboard keeps the previous goal's path); (b) and (c) were not tried. Measured headless at 1 ms under the performance profile: H10 passes (`-inf`, `inf`, `-inf`, `inf`); `turn_in_place` 65 of 65 checks (16 placements, STOP 11-22 ms after the first command); a post 1.10 m ahead, inside only `catch_all`'s field, stopped 1.5 m/s and 2.5 rad/s on `cmd_vel_teleop` 21 ms after the first command (0.000 m, 0.0°), and without it the same commands drove under `catch_all`'s field with no `not covered` warning. The final configuration (`false`, `catch_all` with no bounds), goals 1-20 on a fresh launch: 20 of 20 and 9 of 9 checks (600.7 s), no episode (goal 2 in at 0.61 m/s, goal 7 at 0.09 m/s), held command age p99.9 0.082 s and max 0.083 s, end error mean 0.061 m (max 0.133 m), no keepout entry, no command or speed over a cap, no `not covered` warning, 4 monitor stops where the runs before stopped (goals 12, 14, 16, 19), RTF 1.000 (0.998 over the worst 10 s), 4.14 cores with the rest of the laptop idle | done | [warehouse_navigation](../src/warehouse_navigation/README.md#the-shim-checks-every-new-path-goal-end-stage), [warehouse_system_tests](../src/warehouse_system_tests/README.md#measured-at-the-goal-end-goal-end-stage), [warehouse_bringup](../src/warehouse_bringup/README.md#teleop_twist_keyboard-in-a-terminal) |
| 2026-12-12 | Stage S8b, stopping and dropped boxes (plan §3.4, P3-D29). `safety_scenarios` gains two cases. `stopping`: the robot at x 16, y 6, a box 0.40 × 0.40 m, 1.70 m (tall) or 0.20 m (low) high, set ahead of it or behind it through `gz_world.box_sdf` (static, visual only, parked under the floor between cases); teleop drives at it at 0.3, 0.5 and 1.0 m/s ahead and 0.3 m/s back, from far enough to reach a steady speed, until the robot stands; two runs each, 16 cases. `dropped_box`: during a Nav2 goal, at 1.0 m/s on the open floor (y 6.0, band `fast`) and 0.5 m/s up aisle 4 (`aisle`), once the robot drives straight in that band, the box appears 0.02 m inside the active field, or 1.0 m beyond it. Each case records its own MCAP bag and is judged from it by ground truth: the box's entry into the active field (the band of the newest command on `cmd_vel_mux`; a separating-axis test, bisected to 0.1 ms), the first zero on `cmd_vel`, the monitor's own delay (matched by stamp), the stop and the gaps (the boxes have no collision, so contact is computed); one line per case and a summary table. `nav_benchmark --with-scans` records every lidar of `robot.yaml`, and `evaluate_navigation` explains each STOP: when, where, the command and its band, per lidar the points inside the field and the solid they lie on, and whether any lay within the command's own need (a needed stop) or none (a nuisance stop). `bags.read` takes a time window; `safety_fields.parse_bands` is public. No field, EKF value or tuned value changed | Plan S8b's acceptance, measured headless at 1 ms under the performance profile, one launch for `turn_in_place` (65 of 65 again, after its code moved into shared parts), `stopping` and `dropped_box`, RTF 0.997 (0.973 over the worst 10 s). `stopping`: 65 of 65 checks, 16 of 16 cases. The first zero on `cmd_vel` came -25 to +54 ms after the box entered the field, before it in 11 cases: with the lidars' 1 cm noise, the four nearest of the box's 60-240 points lie 1-2 cm in front of its face. The monitor's delay for that command 10-31 ms; over all 942 commands, medians 11-21 ms per case and at most 32 ms. Stops of 0.02-0.03, 0.07-0.09 and 0.32-0.38 m from 0.3, 0.5 and 1.0 m/s (the base's braking alone 0.030, 0.083 and 0.333 m), gaps at standstill 0.196-0.356 m, no contact. `dropped_box` (`--runs 2`): 57 of 57, 16 of 16; each box landed within 2 mm of its place. Inside the field: the first zero 67-142 ms after the box appeared (38-101 ms until a scan showed it, up to 49 ms until the next command, then the monitor's 11-31 ms), stops 0.40-0.48 m from 1.0 m/s and 0.14-0.15 m from 0.5, gaps 0.158-0.257 m; the least gap, 0.098-0.167 m, smaller in six cases because Nav2 then turned the robot in place by 7-37 degrees and a corner swings 0.08 m further out than the front. Beyond it: no contact (least gap 0.246 m); Nav2 slowed for the box first, drove round it on the open floor (3 of 4 goals succeeded) and stood before it in aisle 4 until the tool cancelled after 15 s. No reaction came near 0.25 s, so P3-D29's EKF fallback was not needed. Goals 1-20 with the scans: 20 of 20, 9 of 9 checks, 3 STOPs. Goals 21-40: a first run was void (a web browser took up to 10.6 cores and 3 GB; RTF 0.260 over 2 s, a STOP for a late scan) and was stopped and run again once: 20 of 20, 9 of 9, 1 STOP, RTF 0.981 (0.826 over the worst 10 s, other work again; counted, as S8a's repeat was); its 3 progress-checker failures were the accepted goal-end turning (goals 26 and 31). All 8 STOPs recorded with scans (S7's 4 and these 4) are nuisance stops of band `fast` (0.52-0.85 m/s): every point 0.95-1.00 m ahead, on a wall, a pilaster or an end guard, none within the command's own need (0.61-0.83 m ahead). Checked offline, a band for 0.50-0.75 m/s (its field 0.81 m ahead) would have removed 6 of them, the plan's \|ω\| ≤ 0.2 split (0.97 m ahead, 0.34 m aside) 7. Plan §3.4 makes such a split the tuning step only if these stops cost goals; they cost none, so the fields stay. Open for the owner: accept them, as now, or one of the options in the `warehouse_navigation` README. Bags 0.54 GB; with the three lidars a benchmark bag grows 17.9 MB a minute, 9.2 without | done | [warehouse_system_tests](../src/warehouse_system_tests/README.md#safety-scenarios), [measured](../src/warehouse_system_tests/README.md#measured-with-the-stops-explained-stage-s8b), [warehouse_navigation](../src/warehouse_navigation/README.md#the-safety-fields) |
| 2026-12-12 | Stage S8c, option (c) against the short STOPs, tried and taken back. The owner asked for the best option, and (c), plan §3.4's split of `fast` by turn rate, was tried: a seventh band, `straight`, for 0.50-1.00 m/s at \|ω\| ≤ 0.2 rad/s, after `aisle` and before `fast`, its points [[0.97, 0.34], [0.97, -0.34], [-0.37, -0.34], [-0.37, 0.34]] (need from `safety_fields`: front 0.965, rear -0.369, sides 0.332 m; spare 0.005, 0.001, 0.008 m). It was safe, but it did not reduce the stops, so the fields went back to S8b's six bands: option (a), accept the short stops. No config or code change remains; the trial is kept as a record in the `warehouse_navigation` and `warehouse_system_tests` READMEs | Safe, on fresh launches: `stopping` 16 of 16 (the 1.0 m/s drives in `straight`: the first zero 10-54 ms after the box entered the field, gaps 0.257-0.306 m), `dropped_box --runs 2` 16 of 16 (inside cases 35-155 ms, least gap 0.102 m, no contact), `turn_in_place` 16 of 16, `coverage` 16 of 16, a turning check 14 of 14, and 6884 fields in the scenario bags with 0 mismatches; a second check on its own launch gave the same (1.0 m/s: -7 to +55 ms, gaps 0.256-0.326 m; least gap 0.100 m). But the STOPs stayed, all nuisance stops: 4 and 3 in two runs of goals 1-20 (3-5 in each of the ten runs from S7 to S8b) and 4 in the second check's run; 0 in one run of goals 21-40 (1 before), and one run proves nothing. Goals 12, 16 and 19 lie 0.56-0.89 m from a wall or pilaster, and Nav2 drives straight at it at 0.55-0.85 m/s. Any band that serves 1.0 m/s must reach at least 0.32 + 0.25 + 0.333 + 0.05 = 0.953 m ahead, turning or not, so a field 0.03 m shorter only delays the same stop. Goal 14's STOPs come while turning (-0.40 rad/s), in `fast`, which the split does not touch. S8b's offline estimate (7 of 8 removed) counted the points only at the pose where `fast` had stopped the robot, not along the robot's continued approach; any future estimate must replay that approach. Plan §3.4 adds a split only when it fixes something, and this one fixed nothing measurable; one band fewer is simpler to explain, check and keep in step. Not tried, for Phase 4: (b) a band for 0.50-0.75 m/s reaching 0.81 m (goals 12 and 19, not 16); (d) a slower approach to goals near walls (RPP or velocity smoother changes, frozen in Phase 3b) | done; (a) **adopted** | [warehouse_navigation](../src/warehouse_navigation/README.md#option-c-tried-and-measured-stage-s8c), [measured](../src/warehouse_system_tests/README.md#trial-a-straight-band-stage-s8c) |
| 2026-12-12 | Stage S9, Phase 3b's acceptance runs and its GIF, with two tool additions and no behaviour change. `safety_scenarios --all` runs every case on one launch: `coverage`, `turn_in_place`, `stopping`, `dropped_box`, then `mux_override`, which drives away; Nav2 brings the robot back to its start pose between cases, and a summary table ends the run. `map_timelapse --nav` draws the layout's six keep-out zones in red and ten speed zones in amber under the trail, as their true polygons (`--no-zones` for runs before S6b). Then the measured runs, each on a fresh launch (headless, 1 ms, the performance profile, on mains, no other simulation). `nav_benchmark --goals 50 --with-scans` at the spawn: 50 of 50 goals and 9 of 9 checks; no keepout entry (nearest 0.61 m, the forklift area); 9 of 10 speed zones entered, 35 times, none over its cap; held command age p99.9 0.082 s, max 0.086 s; no base timeout while moving; RTF 0.998 (0.946 over the worst 10 s); 4.43 cores. 6 STOPs of 0.04-0.40 s in band `fast`, at goals 12, 14, 16, 19, 40 and 43, all nuisance stops (every point 0.95-1.00 m ahead, on walls, a pilaster and two rack end guards, none within the command's need); 2 progress failures, the accepted goal-end turning (goals 26 and 37). AMCL (information): 0.027 m mean, 0.053 m P95, 0.084 m max (goal 10), no pose at 0.10 m (Phase 3a: 0.090-0.104 m). `safety_scenarios --all --runs 2` at x 16, y 6, unloaded: 5 of 5 cases, 207 of 207 checks in 21 min 47 s (`turn_in_place` STOPs 11-22 ms after the first command; `stopping` reactions -48 to +54 ms, gaps from 0.202 m; `dropped_box` inside reactions 71-141 ms, least gap 0.099 m, beyond 0.216 m; `mux_override` stood after 0.72 s, Nav2 back after 0.52 s). H1-H10 printed the stated values, H1 at its second try; H9 (e) printed 11 messages during the demo drive. The GIF, `docs/media/phase-03b-zones.gif`: the demo from the spawn to (25.0, 10.25) and on to `pick_4_07`, both goals, 237 frames, 0.14 MB | The Phase 3b acceptance (plan §1 and S9): at least 48 of 50 goals with no keepout entry and no speed violation, the held command age under 0.12 s for 99.9 % and never over 0.15 s while moving, no base timeout while moving, an RTF of at least 0.95 on average, H1-H10 printing their values, every safety case passing, and a GIF of at most 3 MB: all met. Short nuisance STOPs are accepted and counted, not failed (R3-8). Bursts of other programs on the laptop came during two runs and changed no check: in the benchmark, 4.94 cores in one 2 s sample (RTF 0.762) during goals 35-36, with the held command age at most 0.083 s then; in the safety run, 1.5-3.2 cores over its last 90 s (RTF 0.884 over the worst 10 s), whose two cases gave the numbers of quiet runs. Both runs count, as 3a-runs' run 3 and S8b's repeat did. A first benchmark attempt was stopped in goal 25, before its end, and does not count. `--all` runs the whole safety acceptance with one command on one launch. The GIF draws the true polygons, not the masks, because `evaluate_navigation` judges against them, and the masks' margins then show as the trail slowing before a zone. A second benchmark on a quiet laptop (rest 0.27 cores) confirmed it: 9 of 9 checks, 50 of 50 goals, held command age at most 0.083 s, 7 nuisance STOPs, AMCL at most 0.086 m; two repeats before it met up to 9 cores of other programs and do not count. Bags 575 MB, and 209 MB for the stopped attempt | done | [measured](../src/warehouse_system_tests/README.md#phase-3b-acceptance-runs-stage-s9), [`--all`](../src/warehouse_system_tests/README.md#every-case-on-one-launch---all), [map_timelapse](../src/warehouse_system_tests/README.md#map_timelapse), [warehouse_navigation](../src/warehouse_navigation/README.md#checking-nav2-by-hand) |
| 2026-12-12 | Stage S10, Phase 3b's documents: the learning report `docs/phase-reports/phase-03b-zones-and-safety.md` (7 concepts, 8 problems told as symptom, cause, fix and lesson, the last, `drop_pack_1`, still open, things that look wrong but are not, the measured results against the Phase 3b acceptance with the source of each number, seven exercises, a glossary) and ADR-010, "Enforce the zones with costmap filters, and stop with speed-banded fields" (plan D21, D20's filter servers and D22's two managers; P3-D8 to P3-D11, P3-D17, P3-D18, P3-D25, P3-D29, P3-D31, P3-D32 and P3-D35; P3-D19 and P3-D20 recorded as deferred to Phase 4; also `speed_limit_guard`, `catch_all` for every command, the S8c trial and the short STOPs accepted), with its index row and the reports' index row. The plan's §5 now holds Phase 3b as built, with its measured numbers, and Phase 4a gains what Phase 3b deferred: the tote, the self-filter and its `ros-jazzy-laser-filters` install, and the loaded checks; its §2.3-§2.6, §3 and §4 follow what was built (the corner lidars' topics and frames, the six filter topics, `filter_container` and `speed_limit_guard`, revision C decided and accepted unloaded), and its §5 intro says how changes are made since ADR-008. Also: the root README's Phase 3b section with its GIF, "Change a zone" and the `KeepoutFilter` warning after teleop in the `warehouse_navigation` README, `warehouse_system_tests`' package description, and the `wait_for_receiver` docstring in `route_driver.py`, which no longer explains Phase 2's late first commands with resends, as the Phase 3a report had promised (no code or value changed) | Plan stage S10: each part's report and ADR are written while its work is fresh, before its review and tag. Every command of the report's "Try it yourself" was run as written on 2026-12-12, headless (`rviz:=false` added), in a clean shell, with another program using about four cores (copies and bags in a scratch folder instead of `/tmp/zone_try` and `bags/`): `masks --report` 9 of 9 rules; the staff crossing at 0.5 m/s in a copy failed the committed speed mask (14,714 cells), and after `generate` passed 9 of 9 with the speed hash 311023831c…; the filter servers alone served that hash; `navigate --pose 25.0 10.25 0` SUCCEEDED after 48.2 s, with `speed_limit` 0.3, 0.0 and 0.5; goals 11-12 with `--with-scans` passed 9 of 9 checks, and their one STOP (0.14 s at goal 12) was explained as a nuisance stop; a 0.20 m post behind the robot was seen by `lidar_corner_rr` only, 36 points per scan; a box dropped 0.018 m into `fast` stopped the robot 165 ms later (limit 250 ms), 0.164 m from it; `safety_scenarios --all` with one placement each passed 5 of 5 cases | done | [Phase 3b report](phase-reports/phase-03b-zones-and-safety.md), [ADR-010](decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md) |
| 2026-12-13 | Stage S11, Phase 3b closed and tagged `phase-3b`. An independent review of `phase-3a..HEAD` against the Phase 3b plan in three parts (the zones and safety stack, the tools, the plan and the documents), each finding above low checked a second time: one medium finding, fixed and checked again, none above low open. The medium finding: the branch-protection text said GitHub refuses direct pushes to `main`, but the "Protect main" ruleset has been disabled since 2026-11-07 and enforces nothing; the [Branch protection](#branch-protection-ruleset-protect-main) section, ADR-008 (a dated note), CONTRIBUTING and the root README now say so. `warehouse_navigation`'s package description now names the masks, the filter servers and `speed_limit_guard`. A clean build from a fresh clone of GitHub: 7 packages in 5 s, no warnings; `generate --check` and `masks --report` pass. The demo, headless: `navigate --pose 25.0 10.25 0` through the speed zones, a goal inside the forklift area, and a goal from `pick_4_07` with a teleop override; then `safety_scenarios dropped_box` from x 16, y 6 | The plan's S11: done when no finding above low is open. In the demo the zone goal SUCCEEDED after 50.1 s, the robot stayed within 0.308 m/s under the 0.3 m/s caps and 0.508 m/s under the 0.5 m/s caps (the cap plus 0.02 m/s, measured by ground truth), and came no closer than 0.747 m to a keep-out zone; the goal inside the forklift area failed with code 208 (no valid path), exit code 1, as documented. A 2.5 s teleop override of zero commands while the robot drove at about 1.0 m/s: the robot stood 0.74 s after the first teleop message (mux_override: 0.72 s) and Nav2's commands reached the base again 0.525 s after the last one; the goal ended SUCCEEDED. The dropped box: 6 of 6 checks, the first zero command 138 ms after the box appeared (limit 250 ms), the robot stood 0.191 m from it, Gazebo back to 33 models. `rosdep check` names one missing system package, `ros-jazzy-rqt-tf-tree`, used only for a README tip; the README's `rosdep install` installs it. Low findings left open for Phase 4 or later: comments that name `nav2_params.yaml` as the source of the masks' top speed and braking, which come from `robot.yaml` (`masks.py`, `masks/speed.yaml`, `masks/README.md`); the `allow_unknown` and `track_unknown_space` comments, since the keep-out filter writes over every unknown cell under its mask (no effect: the walls close the hall); `masks --report` would print a negative distance for a goal centre outside a core but on one of its cells; `speed_limit_guard` turns an unknown value below the lowest zone limit into that limit, not a lower one (nothing sends such a value); the RViz table's cyan at the planning core's edge; `evaluate_navigation`'s text and `--help` still speak of Phase 3a limits and name `nav2_params.yaml` for the margins; the system_tests README says `speed_limit_raw` is not recorded; `safety_scenarios`: a test body can stay in Gazebo if its creation fails half way or a second Ctrl-C lands inside it, the reaction check has no lower bound, a second Ctrl-C can exit 1 with a traceback, and `mux_override` accepts `--empty`; the plan's S9 summaries give the first run's numbers for both runs, and the deferred tote work is "Phase 4a" in two places and "the Phase 4 part the owner picks" in a third | done | [Phase 3b report](phase-reports/phase-03b-zones-and-safety.md) |

## Planned features

Short list per milestone; details and acceptance criteria are in the plan. All **planned**.

- **M1 Core AMR (`v1.0.0`)**
  - Phase 1's demo GIF: teleop with the RViz sensor view, recorded by the maintainer (steps in
    [exercise 7 of the Phase 1 report](phase-reports/phase-01-robot-description.md#exercise-7-run-the-demo-with-windows-and-record-the-gif)).
  - Phase 3b: its review, demo and tag (S11). The keep-out and speed zones (S6a, S6b), robot
    revision C with two low corner lidars (S7), the safety fields, measured (S8a, S8b), the
    acceptance runs and GIF (S9) and the documents (S10) exist.
  - Custom interfaces and a behaviour-tree task executor (Phase 4a).
  - What Phase 3b deferred to Phase 4 (plan §5, Phase 4a; P3-D19, P3-D20): the tote on the tray
    (`tote:=true`, visual only), the scan self-filter it needs (`laser_filters`, installed with
    `rosdep install`), `coverage` and `turn_in_place` with the tote (16 + 16 cases), AMCL with
    the tote, and the loaded information runs.
  - Order manager, order generator and KPI tracking (Phase 4b).
  - Operator dashboard v1, our own Flask web app: overview, orders, live map, live updates
    (Phase 4c).
  - Simulated battery, autonomous docking and recharging, diagnostics (Phase 5).
  - Hardening and the `v1.0.0` release with a recorded demo (Phase 6).
- **M2 Perception (`v2.0.0`)**
  - ArUco tags on totes and docks, detected by robot cameras (Phase 7).
  - Inventory patrol with discrepancy reports (Phase 8).
  - Optional: learned detector trained on Google Colab, deployed as an ONNX model (Phase 8b).
- **M3 Fleet (`v3.0.0`)**
  - Three namespaced robots in one simulation (Phase 9).
  - Fleet manager with greedy, then auction-based task allocation (Phases 10-11).
  - Aisle traffic control (Phase 11).
  - Dashboard polish and the final showcase scenario (Phase 12).
- **Stretch**
  - Mobile manipulation: navigate to a shelf, then pick with an arm (Phase 13).
- **After all phases**
  - Deployment of the system and dashboard on the LAN.

## How this document is maintained

- **Every commit that adds or changes a feature updates this file, in the same commit:** add or
  update the feature's entry under
  [Features](#features) (what, does, how to use, where), add a dated row to the
  [log](#ideas-and-decisions-log) for any new idea or decision, and move items out of
  [Planned features](#planned-features) once they exist.
- **Every finished phase adds a learning report** at
  `docs/phase-reports/phase-NN-<name>.md` (for example `phase-01-robot-description.md`), updates the
  [Progress](#progress) table, and gets its `phase-N` tag.
- A decision that is hard to reverse also gets an ADR in [decisions/](decisions/); the log
  row links to it.
- Keep entries short and factual. Only list features that exist on `main`.
