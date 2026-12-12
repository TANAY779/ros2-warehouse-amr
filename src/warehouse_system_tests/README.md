# warehouse_system_tests

The **test tools** of the simulation: `drive_route` drives a scripted route,
`evaluate_localization` measures AMCL (and, with `--odometry`, the odometry) against ground truth
from a bag, `map_timelapse` turns a mapping or a navigation bag into a GIF, and `measure_load`
measures what a run costs the laptop and how fast Gazebo runs. The navigation benchmark adds
three more: `goal_set` writes a frozen set of goal poses, `nav_benchmark` drives them with Nav2
and records the run, and `evaluate_navigation` judges that run from its bag. `safety_scenarios`
drives the robot into safety situations, a teleop override first, and judges each from its own
bag; since stage S7 it also puts test bodies next to the robot through `gz_world.py`. They work in simulation only and steer on, or compare with, Gazebo's ground truth, so they
are never part of the robot stack (plan P2-D11).

The package keeps its name, but it holds no automated tests any more: its launch tests were
removed on 2026-11-07 with every other test of the project
([ADR-008](../../docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)). A change
is checked by running the system and measuring it, with these tools and with the commands in
[Checking the robot by hand](../warehouse_bringup/README.md#checking-the-robot-by-hand).

## Files

| File | What it does |
|---|---|
| `scripts/drive_route`, `warehouse_system_tests/route_driver.py` | The `drive_route` command: the controller (pure Python) and the ROS node around it |
| `scripts/evaluate_localization`, `warehouse_system_tests/localization_eval.py` | The `evaluate_localization` command |
| `scripts/map_timelapse`, `warehouse_system_tests/map_timelapse.py` | The `map_timelapse` command: a GIF of a mapping bag, or with `--nav` of a navigation bag |
| `scripts/measure_load`, `warehouse_system_tests/measure_load.py` | The `measure_load` command (no ROS node: it reads `/proc` and Gazebo's statistics through gz-transport) |
| `scripts/goal_set`, `warehouse_system_tests/goal_set.py` | The `goal_set` command, and the reader of goal set files |
| `config/goal_sets/warehouse_50.yaml` | The frozen goal set: 50 goal poses, written once by `goal_set` and committed |
| `scripts/nav_benchmark`, `warehouse_system_tests/nav_benchmark.py` | The `nav_benchmark` command: sends goals to Nav2, starts the recorder and `measure_load` |
| `scripts/evaluate_navigation`, `warehouse_system_tests/navigation_eval.py` | The `evaluate_navigation` command |
| `scripts/safety_scenarios`, `warehouse_system_tests/safety_scenarios.py` | The `safety_scenarios` command: its cases, the recorder per case, and the judging from each bag |
| `warehouse_system_tests/gz_world.py` | Test bodies in the running Gazebo world: create, move and remove them, and list the world's models, through Gazebo's services with the gz-transport Python bindings ([below](#test-bodies-gz_world)) |
| `warehouse_system_tests/zones.py` | Distances between many points, or robot outlines, and the layout's zone polygons (numpy) |
| `warehouse_system_tests/bags.py` | Read and write rosbag2 bags (MCAP) with `rosbag2_py`, without a ROS graph |
| `warehouse_system_tests/ros_helpers.py` | Shared helpers: the controller's parameters from `controllers.yaml`, spinning until a condition holds, message stamps, durations and angles |

## Test tools

Run them in a second terminal while the simulation runs (`world:=warehouse`). Bags go into
`bags/` at the workspace root, which git ignores: they are large.

### drive_route

```bash
ros2 run warehouse_system_tests drive_route --route survey --speed 0.4 \
  --turn-rate 0.2                                                           # the mapping run
ros2 run warehouse_system_tests drive_route --route survey --speed 0.5 \
  --settle 30 --initial-pose-offset 0.3 -0.3 8                              # the AMCL evaluation run
ros2 run warehouse_system_tests drive_route --route none \
  --initial-pose-offset 0.3 -0.3 8                                          # then drive by teleop
ros2 run warehouse_system_tests drive_route --route smoke --dry-run           # print, touch nothing
ros2 run warehouse_system_tests drive_route --route smoke \
  --cmd-topic cmd_vel_teleop                                                # through twist_mux (with Nav2)
```

It drives a route of the location registry (`routes` in
`warehouse_layout/generated/locations.yaml`, made from `layout.yaml`): `survey` (176 m, the
mapping run) or `smoke` (24 m, a quick check). At each waypoint the robot turns in place to
face along the next segment, then drives along it and stops on the next waypoint. It steers on
`/robot1/ground_truth/odom`, so every run follows the same path whatever SLAM or AMCL believe.

| Option | Meaning |
|---|---|
| `--route NAME` | `survey`, `smoke`, or `none` (drive nothing). Required |
| `--speed M_PER_S` | Cruise speed, default 0.4 m/s; at most the controller's 1.2 m/s |
| `--turn-rate RAD_PER_S` | Yaw rate of the turns in place, default 0.5 rad/s |
| `--settle SECONDS` | Stand still that long (sim time) before driving: the IMU noise check needs at least 25 s standing still |
| `--initial-pose-offset DX DY DYAW_DEG` | Once AMCL is active (its lifecycle state), publish a pose on `/robot1/initialpose`: the true pose moved by DX, DY metres (map frame) and turned by DYAW_DEG degrees, covariance 0.5² m² and 0.2² rad². AMCL then starts from a wrong pose and must find the right one. The pose goes out once the publisher is 3 s old, and again (up to 3 times) until AMCL answers on `amcl_pose` |
| `--cmd-topic TOPIC` | The topic for the commands, relative to the namespace. Default `cmd_vel`, straight to the base, as for mapping and Phase 2's drives; refused while Nav2 runs (below). `cmd_vel_teleop` drives through `twist_mux`, which gives it priority over Nav2, and with `navigation:=true` through the collision monitor |
| `--namespace NS` | The robot, default `robot1` |
| `--dry-run` | Print the waypoints, the length and the expected time (the route driven by an ideal robot), and exit without touching the ROS graph |

**Commands at 20 Hz, stamped in sim time.** `diff_drive_controller` brakes when its newest command
is older than `cmd_vel_timeout` (`controllers.yaml`), and it measures that age from the command's
header stamp, in sim time. So the driver publishes `TwistStamped` on `/robot1/cmd_vel` (or the
`--cmd-topic`) every 0.05 s while driving, also when the command does not change, stamped with the
node's sim-time clock; twist_mux passes the stamp on unchanged. A wall-clock stamp would be wrong
in simulation (plan R1). The publisher is reliable and keeps only the newest command (depth 1, the
command velocity QoS of the ROS 2 engineering skill): a queued old command is worse than a lost
one. The driver logs this QoS when it starts to drive, because `ros2 topic info -v` cannot show the
depth: discovery does not carry the history setting, so it prints `History (Depth): UNKNOWN`.

**The first command only once the receiver listens.** DDS delivers messages only between a
publisher and a subscription that discovery has matched, a fraction of a second after the
publisher is created, and it matches the two ends separately. In one mapping run the first four
commands reached the controller 0.33-0.89 s late, while its end did not yet know the new
publisher; by then they were too old for `cmd_vel_timeout`, the controller ignored them, and the
robot started late. (The controller subscribes best effort, so DDS does not send it a lost
command again; what held these four back is not known.) So the driver waits until ROS lists the receiver's subscription to its topic
(`diff_drive_controller` on `/robot1/cmd_vel`, `twist_mux` on `/robot1/cmd_vel_teleop`, any
subscription on another topic) and its publisher is matched with every subscription listed (a
count above zero is not enough: a bag recorder that records the topic may be matched first). The
controller's end cannot be checked from the driver, so the first command also waits until the
driver has run for 3 s (`DISCOVERY_SETTLE`). A subscription whose QoS does not fit the
publisher's is never matched, for example `ros2 topic echo /robot1/cmd_vel --qos-durability
transient_local` (it asks for old messages, which a volatile publisher does not keep): the
driver then gives up after 30 s, and its error names that subscription and the reason.

**The initial pose, the same way.** AMCL subscribes to `initialpose` best effort (the system
default QoS), so a pose that reaches AMCL before its end of the match knows the publisher is
dropped, and DDS never sends it again; AMCL would then stay at the true pose, and the
evaluation would report a convergence that never happened. So the driver publishes the pose
once its publisher is 3 s old, and checks the answer: AMCL publishes `amcl_pose` after every
initial pose, and a robot standing still gives it no other reason to. Without an answer within
5 s it publishes again, up to 3 times, then exits with 1. AMCL logs one warning for the pose,
`Failed to transform initial pose in time (Lookup would require extrapolation into the
future ...)`: the pose carries the stamp of the ground truth it was made from, about 12-20 ms
newer than the EKF's newest transform, so AMCL cannot add the motion since then and adds none.
The robot stands still, so none is right.

**Within the controller's limits.** Speed and turn rate are checked against `controllers.yaml`.
Commands change by at most half the controller's acceleration limits, so the controller never
has to clip them, and stops are planned with half of that braking again: a robot that lags
behind its commands still stops on the waypoint. On a simulated robot that sees its pose and
acts 0.1 s late, the driver stays within 1 cm of the route at 1.2 m/s; without the braking
reserve it left the route by 0.28 m.

**Not on `cmd_vel` while Nav2 runs** (plan S5). With `navigation:=true` the collision monitor
publishes the base's commands on `cmd_vel` after checking them against the safety fields. A
driver there would bypass the fields and fight the monitor's commands, so `drive_route` refuses
`cmd_vel` while Nav2's collision monitor runs in the namespace, before it sends anything:

```text
[ERROR] [robot1.drive_route]: refused: Nav2's collision monitor runs in /robot1: commands on /robot1/cmd_vel would go straight to the base, past its safety fields, and fight its own commands there. Drive through twist_mux instead, which the monitor checks: --cmd-topic cmd_vel_teleop
```

It looks for the monitor once it has run 3 s, and again just before its first command. DDS
discovery tells a new node about the other nodes' endpoints before their names: one node listed 2
of the simulation's 39 nodes after 1 s and all of them after 4 s, while the monitor's lifecycle
service `get_state` was known after 0.5 s. So the driver first waits (up to 10 s) until the node
behind every endpoint on its topic has a name, then counts any of three signs: a node named
`collision_monitor` in the namespace, its `get_state` service, or a publisher of that name on the
topic. A first version that looked for the node name alone, 3 s after the start, missed the
monitor and drove the smoke route on `cmd_vel` next to Nav2.

**Exit codes:** 0 the route was driven; 1 it could not be (no ground truth within 30 s, AMCL
not active within 60 s or not answering the initial pose, the robot more than 0.5 m from the
route's start, the receiver not getting the commands within 30 s, no progress for 10 s, or the
simulation clock stopped); 2 a bad argument, or `cmd_vel` while Nav2's collision monitor runs;
130 stopped by Ctrl-C. Once it has sent a command, the robot is commanded to stop before every
exit; refused, it sends nothing at all. If the driver dies anyway, the controller's timeout stops
the robot: that is what the timeout is for.

**Measured in Gazebo** (2026-11-07 and 2026-11-08): the survey takes 9 min 40 s of sim time at
0.4 m/s with turns at 0.2 rad/s (175.6 m), and 7 min 12 s at 0.5 m/s with the default turns; the
smoke route 1 min 11-14 s at 0.5 m/s. Commands went out at 20.00 Hz, and in 13 logged drives the
robot stopped 0.02-0.03 m from the last waypoint. AMCL answered the initial pose 0.07-0.13 s
after it was sent. The driver uses about 0.4 of a CPU core: it is a Python node on sim time,
and `/clock` ticks 1000 times a second. The driver acts on Ctrl-C between its callbacks, within
0.05 s, and ignores a second Ctrl-C while it is stopping the robot, so the stop (two zero
commands over 0.2 s) always finishes.

**Measured with twist_mux** (2026-11-29, stage S5, headless, 1 ms): with Nav2 running, the default
`cmd_vel` was refused 3 s after the start, exit code 2, and an echo on `/robot1/cmd_vel` saw
nothing from the driver; `--cmd-topic cmd_vel_teleop` drove the smoke route through twist_mux and
the collision monitor, 24.0 m in 1 min 21 s at 0.4 m/s, and stopped 0.02 m from the last waypoint.
Without navigation, `--cmd-topic cmd_vel` drove Phase 2's acceptance drive (the survey at 0.5 m/s
after 30 s standing, AMCL started 0.3 m, -0.3 m and 8° off): 175.6 m in 7 min 12 s of sim time, as
in Phase 2, and the robot stopped 0.02 m from the last waypoint; `evaluate_localization --odometry`
on its bag passed 8 of 8 checks (AMCL converged after 0.78 m and stayed within 0.075 m; the EKF's
worst straight 0.221 %).

### evaluate_localization

```bash
# 1. With sim.launch.py world:=warehouse localization:=amcl running, start recording:
ros2 bag record -o bags/loc_run --use-sim-time --topics /robot1/amcl_pose /robot1/initialpose \
  /robot1/ground_truth/odom /robot1/odom /robot1/odom/wheel /robot1/imu /robot1/tf \
  /robot1/tf_static /clock
# 2. In another terminal, the evaluation run (about 7 min, plus 30 s standing still):
ros2 run warehouse_system_tests drive_route --route survey --speed 0.5 --settle 30 \
  --initial-pose-offset 0.3 -0.3 8
# 3. Stop the recorder (Ctrl-C), then:
ros2 run warehouse_system_tests evaluate_localization bags/loc_run --plot /tmp/loc.png
ros2 run warehouse_system_tests evaluate_localization bags/loc_run --odometry   # + odometry
```

What it computes, from header stamps (sim time) only:

- **AMCL's error** at the stamp of every `amcl_pose`, against ground truth interpolated to that
  stamp: position and heading. (Not from TF: AMCL dates its `map -> odom` transform into the
  future by `transform_tolerance`, plan P2-D12.)
- **The start** is the newest `initialpose` in the bag (without one, the first `amcl_pose`).
  **Convergence** is the first pose after which the error stays below 0.10 m to the end; the
  **convergence distance** is the ground-truth path length from the start to it.
- **After convergence:** mean, RMS, 95th percentile and maximum position error, the largest
  heading error, how long and how far the robot drove.
- **The EKF's drift** (`/robot1/odom`, put on the ground truth at the start), for comparison:
  dead reckoning drifts with distance, AMCL should not.
- **IMU noise:** sigma per axis (gyro x, y, z; accelerometer x, y, z about their means) from
  periods in which ground truth stands still for at least 10 s, without the first second of
  each. Samples identical to the one before are removed and counted (ros2_control can read one
  Gazebo sample twice). The messages' covariances are compared with the measured sigma².

Then a `[PASS]` or `[FAIL]` line per acceptance criterion of plan F7: convergence within 2 m;
error under 0.10 m for at least 5 min after convergence; gyro and accelerometer sigma, each
axis, within ±20 % of `robot.yaml`, from at least 25 s standing still. `--plot` draws the paths
from above (ground truth, AMCL, the EKF) and, over time, AMCL's position and heading error and
the EKF's drift.

**Exit codes:** 0 every criterion passes; 1 one fails; 2 the bag cannot be read, has no
`amcl_pose` or ground truth, or the plot cannot be written.

**On a `nav_benchmark` bag** (AMCL during the goals, as information): `nav_benchmark` does not
record `/robot1/imu`, so the two IMU lines say `no IMU samples while standing still`, fail, and the
tool exits with 1. The AMCL numbers above them still hold. With `--odometry` the IMU part says "not
evaluated" instead. Two AMCL lines can fail as well: a run shorter than 5 minutes fails the 5-minute
line, and since convergence is the last moment the error reached 0.10 m, one pose over 0.10 m late
in a run moves it there (run 2 of the
[Phase 3a acceptance runs](#phase-3a-acceptance-runs): converged at 819 s).

Start the recorder after the launch, as above: it then takes each publisher's QoS. A recorder
that subscribes before it has discovered the publisher (started before the launch, or with
`--include-unpublished-topics`, even after it) uses volatile QoS and records none of the one
transient-local `tf_static` message. The evaluation does
not need `tf_static`, but a replay of the bag through AMCL does.

**Measured** on the acceptance run of 2026-11-08 (the survey at 0.5 m/s after 30 s standing
still, started 0.3 m, -0.3 m and 8° off): AMCL converged after 0.78 m and stayed within 0.092 m
of ground truth for 7 min 07 s (mean 0.024 m, P95 0.052 m); the EKF drifted 0.058 m over
175.6 m; the IMU's σ was 0.99-1.03 times `robot.yaml` on every axis, from 40.6 s standing still
with 506 repeated samples removed; 4 of 4 checks passed. The full output is in the
[Phase 2 report](../../docs/phase-reports/phase-02-warehouse-world.md#exercise-8-measure-localization-from-a-bag).

#### Odometry (`--odometry`)

`--odometry` adds Phase 1's odometry checks, run on the same bag: wheel odometry
(`/robot1/odom/wheel`, from `diff_drive_controller`) and the EKF (`/robot1/odom`) against ground
truth, on every motion of the robot. Phase 1 drove 10 m and turned 360° just for this check; now
any recorded drive gives the numbers, which is what plan stage S4 needs to compare physics steps.

- **The motions** come from ground truth's speed and turn rate. Faster than 0.02 m/s is
  driving; slower, but turning faster than 0.02 rad/s, is turning in place; anything else is
  standing still. A motion runs from the last ground-truth pose before it to the first one after
  it. A drive that turns by more than 10° is a curve, measured but not judged.
- **A straight's error**: each source's motion over the straight, taken in its own heading at the
  start (forward and left), minus the true motion, as a share of the distance. Taking each source
  in its own start heading cancels where its `odom` frame lies in the world.
- **A turn's error**: the angle the source turned minus the true angle, as a share of the angle.
- **Judged** with Phase 1's limits: under 1 % on every straight of 10 m or more, under 2 % on
  every turn in place of 80° or more. Shorter straights and smaller turns are listed with "not
  judged". The turns are judged from 80° rather than 90° because `drive_route` stops a turn in
  place a few degrees early and turns the rest while it drives: its 90° corners turn 85.8° in place.
- **A bag without `amcl_pose`** (`localization:=none`) can be evaluated with `--odometry`: the
  AMCL part, and the IMU part if the bag has no `/robot1/imu`, say "not evaluated" and add no
  checks. `--plot` still needs `amcl_pose`.

Four more `[PASS]`/`[FAIL]` lines follow the others: straights and turns, for wheel odometry and
for the EKF. Part of the output for the Phase 2 survey bag (`loc_run`, recorded 2026-11-08):

```text
Odometry against ground truth (/robot1/ground_truth/odom), per motion: the error of wheel odometry (/robot1/odom/wheel) and of the EKF (/robot1/odom), as a share of the distance driven or the angle turned:
    #  motion                sim time [s]   ground truth      wheel        EKF
    1  turn in place     45.58 -    47.80      +43.3 deg    0.012 %    0.012 %   (under 80 deg: not judged)
    2  straight          47.78 -    53.16       2.09 m      0.011 %    0.147 %   (under 10 m: not judged)
    3  turn in place     53.14 -    55.26      -41.4 deg    0.021 %    0.084 %   (under 80 deg: not judged)
    4  straight          55.24 -    93.46      18.49 m      0.002 %    0.168 %
    5  turn in place     93.44 -    97.10      +85.8 deg    0.005 %    0.088 %
...
[PASS] wheel odometry (/robot1/odom/wheel) under 1 % on every straight of 10 m or more: worst 0.004 % (#26, 15.07 m) on 9 straights
[PASS] wheel odometry (/robot1/odom/wheel) under 2 % on every turn in place of 80 deg or more: worst 0.005 % (#5, +85.8 deg) on 15 turns
[PASS] EKF odometry (/robot1/odom) under 1 % on every straight of 10 m or more: worst 0.258 % (#10, 15.07 m) on 9 straights
[PASS] EKF odometry (/robot1/odom) under 2 % on every turn in place of 80 deg or more: worst 0.149 % (#27, +85.8 deg) on 15 turns
8 of 8 localization checks pass
```

The EKF's errors are larger than the wheel odometry's; both stay far inside the limits, as in
Phase 1 (wheels 0.01 %, EKF 0.09-0.42 % over 10 m). Use the survey route: the smoke route's
longest straight is 8.7 m, so on a smoke bag the two straight checks fail with "no straight of
10 m or more in the bag" (measured 2026-11-13: 10 motions listed, the three 90° corners judged,
wheel at most 0.009 % and EKF at most 0.079 %).

**At larger physics steps the EKF's straights fail** (stage S4, 2026-11-28 and 29, three survey
drives per step, five at 5 ms): the wheel odometry stayed within 0.04 % at 1, 2 and 5 ms, but
the EKF's worst straight per drive was 0.23-0.25 % at 1 ms, 0.52-1.43 % at 2 ms and 10.8-13.2 %
at 5 ms.
The speed `diff_drive_controller` reports, which the EKF integrates, reads high when the
controller's update stamps fall a physics step early or late, and that happens more often, and
by more, the larger the step. This is why the world files keep 1 ms
([warehouse_gazebo README](../warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)). Judge
odometry on survey drives: on a `nav_benchmark` bag, where the robot follows Nav2's paths at up to
1.0 m/s, the EKF's worst straight reached 1.53 % even at 1 ms (goals 1-20, 2026-11-28).

### map_timelapse

It turns a bag into a GIF, without a screen recorder or a display: a map being built (Phase 2),
or, with `--nav`, a navigation run (Phase 3a), with the keep-out and speed zones (Phase 3b).

```bash
# A map being built. While slam_toolbox maps (localization:=slam) and drive_route drives the survey:
ros2 bag record -o bags/mapping --use-sim-time --topics /map /robot1/ground_truth/odom /clock
# Afterwards:
ros2 run warehouse_system_tests map_timelapse bags/mapping docs/media/phase-02-mapping.gif

# A navigation run: with sim.launch.py world:=warehouse navigation:=true running and the robot
# at its spawn, the teleop override case drives to pick_4_07 and records its bag:
ros2 run warehouse_system_tests safety_scenarios mux_override --out bags/demo
ros2 run warehouse_system_tests map_timelapse --nav bags/demo/mux_override docs/media/phase-03a-navigation.gif
# A benchmark run works the same way:
ros2 run warehouse_system_tests map_timelapse --nav bags/s3b_baseline /tmp/benchmark.gif
# The Phase 3b GIF: nav_benchmark drives a goal set of two goals (zones_demo.yaml, below)
ros2 run warehouse_system_tests nav_benchmark --goal-set zones_demo.yaml --goals 2 --out bags/zones_demo
ros2 run warehouse_system_tests map_timelapse --nav bags/zones_demo docs/media/phase-03b-zones.gif
```

Options of both: `--frames` (default 60, with `--nav` 240), `--width` in pixels (640),
`--frame-ms` (100), `--max-mb` (3, the repository's limit for `docs/media`), `--namespace`
(`robot1`); `--map-topic` (`/map`) for a mapping bag, `--map` for `--nav`. The frames are evenly
spaced in sim time, and the last one stays for 2 s. All frames share one palette, and Pillow
stores only what changed from one frame to the next, so the file stays small. A frame that did
not change at all is not stored again: the one before stays on screen longer, so a GIF can hold
fewer frames than `--frames`, and the command prints how many it holds. If a GIF would still be
larger than `--max-mb`, the command keeps every second frame, then narrows the frames, until it
fits; exit code 1 if it cannot, 2 if the bag or the map cannot be read. The same bag always
gives the same bytes.

**A map being built.** Each frame shows the newest `/map` at its moment (unknown grey, free
white, occupied black, as in RViz), the ground-truth path so far in blue and the robot in
orange. The Phase 2 GIF, `docs/media/phase-02-mapping.gif`, is 60 frames of 640 x 452 px in
0.18 MB, made in about 3 s from the 218 MiB bag of the survey mapping run (10 min 08 s of
mapping); a smoke-route mapping gives 0.11 MB.

**A navigation run (`--nav`).** It draws a bag that `nav_benchmark` or a `safety_scenarios` case
recorded: it needs ground truth and `cmd_vel` (exit code 2 without them), and draws the rest when
the bag has it. Each frame shows, from the bottom up:

1. **The saved map** Nav2 ran on, in greys so that it stays in the background: walls mid grey,
   unknown light grey. The default is `warehouse_navigation`'s `maps/warehouse.yaml`, the map
   `navigation:=true` loads; `--map` names another map file. Then **the zones** (stage S9): the
   six keep-out zones in red, and the ten speed zones in amber (below).
2. **The footprint trail**: the robot's outline from `robot.yaml` (0.64 x 0.48 m), painted at the
   ground-truth poses up to the frame's moment in the colour of the speed there, from light blue
   (below 0.1 m/s) to dark blue (over 0.8 m/s) in five steps. The speed is ground truth's over
   0.1 s, as `evaluate_navigation` measures it. The steps at 0.3 and 0.5 m/s are the caps of the
   speed zones that Phase 3b adds. A newer footprint covers an older one, so where the robot
   passed twice the trail shows the second pass.
3. **Nav2's plan** in orange while a goal runs, and its end, the goal, as an orange disc. The plan
   is `/robot1/plan`, the planner server's path, which the behaviour tree renews once a second.
4. **The robot's outline** at the frame's moment, with a line to its front.
5. **Above the map**: the time since the first frame, the distance driven, the speed, and who
   drives. `teleop has priority (twist_mux)` while the newest command twist_mux passed on
   (`cmd_vel_mux`) came from `cmd_vel_teleop`: twist_mux passes stamps on unchanged, so the
   stamp tells whose command it was. This holds for 1 s after it, which covers the 0.5 s after
   teleop's last command in which twist_mux passes nothing at all. Otherwise `Nav2 drives` while
   a goal runs, and after it the goal's result; with several goals they are numbered
   (`goal 5 of 20: Nav2 drives`). **Below the map**, the key.

The frames run from 1 s before the first goal starts to 1 s after the last goal ends (the goals
come from the `navigate_to_pose` action's status in the bag; without it, the whole ground truth).
With the default 240 frames a 40 s drive plays at about 1.7 times its speed, and a 20-goal
benchmark run of 8 minutes at 20 times. A bag recorded before 3a-runs by `safety_scenarios` has
no plan, and one recorded before stage S5 no `cmd_vel_mux`: the GIF then has no plan or no
teleop label. Measured on 2026-11-29: the 20-goal run of stage S5 (`nav_benchmark`, 8 min 03 s,
460 plans) gave 240 frames of 640 x 469 px in 0.23 MB, made in about 6 s; a 50-goal run of
3a-runs (18 min 10 s, 1040 plans) 0.27 MB in about 9 s. The Phase 3a GIF,
`docs/media/phase-03a-navigation.gif`, is the `mux_override` run of 3a-runs
([below](#phase-3a-acceptance-runs)): 32 s of sim time in 221 frames of 640 x 469 px (of 240,
because the robot stands before and after its goal), 0.09 MB, 26 s of playback, made in 3 s.

**The zones** (stage S9). Between the map and the trail, `--nav` draws the zones of the layout:
the six keep-out zones (the machinery, the forklift area, the packer walkway and the three dock
bars' boxes) in red, and the ten speed zones (the staff crossing and the packing area at
0.3 m/s, the eight pick-aisle segments at 0.5 m/s) in amber. Each zone is its true polygon from
the installed `layout.yaml`, the polygon `evaluate_navigation` judges against. It is not the mask
Nav2 reads: the masks reach further, by the margins of the
[`warehouse_navigation` README](../warehouse_navigation/README.md#keep-out-and-speed-zones).
Inside a zone the floor gets a light tint of the zone's colour, so walls and racks keep the
map's grey and the trail and the plan show on top; the edge is 2 px of the full colour. A
footprint covers the tint where the robot crossed a speed zone. Red and amber are the status
colours "critical" and "warning" of the reference palette the charts here follow. The key names
both, with the speed zones' caps, so the colour never carries the meaning alone; it takes a
second row when one is too narrow for it. `--no-zones` leaves the zones out, for a run from
before stage S6b, when Nav2 had none: the Phase 3a GIF would otherwise show zones its robot
never knew.

**The Phase 3b GIF**, `docs/media/phase-03b-zones.gif`, is plan S9's demo: from the spawn to
(25.0, 10.25), in the corridor between the forklift area and the machinery, then on to
`pick_4_07` in aisle 4. On 2026-12-12 `nav_benchmark` drove it on a fresh launch (headless, the
1 ms step, the robot at its spawn) from this goal set, saved as `zones_demo.yaml`:

```yaml
schema_version: 1
world: warehouse
frame_id: map
seed: 0
start: {x: 0.0, y: 0.0, yaw: 0.0}                   # the spawn of robot1
goals:
  - {index: 1, x: 25.0, y: 10.25, yaw: 0.0}
  - {index: 2, x: 10.9, y: 12.575, yaw: 1.570796}   # pick_4_07
```

Both goals succeeded, after 51.9 s and 26.6 s, 44.3 m in all, with no STOP, and
`evaluate_navigation --allowed-failures 0` printed `9 of 9 navigation checks pass`. The GIF holds
237 frames of 640 x 489 px (of 240: frames that do not change, with the robot standing, are
stored once) in 0.14 MB, 25.9 s of playback, made in 3.4 s; rendered twice, it gave the same
bytes. Watch the trail's colour against the zones. The robot slows to 0.3 m/s before it reaches
the packing area, because the speed mask reaches 0.80 m beyond a 0.3 m/s zone, and it drives
the 5.9 m along the area's north edge without entering it. Past the south ends of aisles 3 and
4 it crosses three 0.5 m/s margins, for 0.5-1.4 s each, and slows to 0.5 m/s in each. It cuts
the corner of the staff crossing's margin, where it slows from 1.0 to 0.3 m/s in 1.7 s, bends
north round the forklift area at 1.0 m/s, and goes up aisle 4 at 0.5 m/s, inside the amber.

### measure_load

```bash
# With the simulation running, in a second terminal set up like the first:
ros2 run warehouse_system_tests measure_load --world warehouse --duration 60
# Keep the samples of a run (it refuses a folder that already has them):
ros2 run warehouse_system_tests measure_load --world warehouse --duration 120 --out bags/s4_2ms
```

It measures what a simulation run costs this laptop and how fast Gazebo runs: a sample every
2 s (`--interval`) for `--duration` seconds (default 60), a line per sample (`--quiet` hides them),
then a summary table. `--duration 0` samples until Ctrl-C or SIGTERM, which is then the normal
end and not an early stop: `nav_benchmark` runs it that way for as long as a benchmark lasts. It
is the sampler of the
[PC assessment](../../docs/research/PC_ASSESSMENT.md) made into a project tool (its
recommendation 9).

It is not a ROS node, on purpose. A node on sim time receives every `/clock` message, and Gazebo
publishes one per physics step: 1000 a second at the 1 ms step. An idle Python node pays about
0.27 of a core just for that, a C++ node 0.045 (PC assessment, section 5.4). A measuring tool
that cost that much would measure itself. It reads Gazebo's statistics through gz-transport, the
messaging Gazebo itself uses, with its Python bindings `gz.transport13` and `gz.msgs10` (from ROS
2 Jazzy's vendor packages), and everything else from `/proc` and `/sys`.

What each sample holds:

- **The real-time factor (RTF) and the physics step**, from Gazebo's `/world/<world>/stats`
  (about 5 messages a second): sim time, real time and Gazebo's iteration count. The RTF is the
  change of sim time divided by the change of real time: 1.00 means the simulation keeps up with
  the wall clock, 0.90 that it runs 10 % slow, so every sim-time timer and sensor runs 10 % slow
  in wall time too. The physics step is the change of sim time divided by the change of
  iterations: what Gazebo really stepped, so it checks `physics_step:=`. The summary gives the
  mean RTF, the worst 10 s and the lowest single sample.
- **CPU per process group**, in cores: CPU seconds per second, so 1.0 is one of the laptop's 12
  threads fully busy. From `/proc/<pid>/stat` (utime + stime, the scheduler's count for the whole
  process). A process counts only if its `ROS_DOMAIN_ID` and `GZ_PARTITION` equal the tool's, so
  a simulation in another domain lands in "rest of the machine". A process that exits between two
  samples loses its last interval (the controller spawners, for example).
- **The machine's total**, from `/proc/schedstat` (the nanoseconds each CPU ran tasks), split
  into the P-cores and E-cores of this hybrid CPU. Not `/proc/stat`: it samples busy time on the
  timer tick, and Gazebo's 1 kHz loop beats against it.
- **Memory**: MemAvailable, the swap in use and each group's PSS (a shared library counts once,
  split between the processes that use it).
- **Clocks, heat and power**: the mean clock of the P- and E-cores, the package temperature,
  mains or battery, and the CPU's energy-performance preference, which the power profile sets.

| Group | Processes |
|---|---|
| Gazebo server | `gz sim -s ...`, or `gz sim server` and its parent when the window runs |
| Gazebo window | `gz sim gui` |
| ros_gz bridges | `parameter_bridge` (the `/clock` bridge, the robot's bridge), `image_bridge` |
| nav2_container, filter_container | the component containers of that name (Phase 3) |
| EKF, robot_state_publisher, twist_mux | those nodes |
| AMCL, map server, SLAM | `amcl`, `map_server`, their lifecycle managers, slam_toolbox, as plain processes |
| RViz | `rviz2` |
| Python tools | `drive_route`, the teleop window, `speed_limit_guard` (with Nav2, since stage S6c) and the other Python programs of the project, `teleop_twist_keyboard` |
| bag recorder | `ros2 bag record` |
| ros2 launch | the launch process |
| other ROS processes | anything else with `--ros-args` (controller spawners, `ros_gz_sim create`), other `ros2` commands, the ros2 daemon |
| measure_load (this tool) | listed apart from the run total |

The summary for a smoke-route drive, measured 2026-11-13 (robot1 driving the route with AMCL and
a bag recorder, 1 ms step, no windows):

```text
measure_load: 120 s from 2026-11-13 11:16:28, 60 samples every 2 s; ROS_DOMAIN_ID 69, GZ_PARTITION p3s1_agent
Gazebo world warehouse (/world/warehouse/stats): RTF 0.998 mean, 0.995 worst 10 s, 0.986 lowest 2 s; physics step 1.000 ms (change of sim time / change of iterations)

group                        processes  cores mean  cores max  PSS MiB
Gazebo server                        1        1.39       1.56      471
ros_gz bridges                       2        0.36       0.42       46
EKF                                  1        0.18       0.21       19
robot_state_publisher                1        0.10       0.14       14
AMCL, map server, SLAM               4        0.40       0.48       73
Python tools                         2        0.59       0.76       62
bag recorder                         1        0.13       0.15       50
ros2 launch                          1        0.00       0.01       29
run total                                     3.15       3.65      761
measure_load (this tool)             2        0.04       0.06       34
rest of the machine                           0.81       2.60
machine total                                 3.99       6.14   (P-cores 1.25, E-cores 2.74)

memory: MemAvailable lowest 4432 MiB; swap in use at most 2632 MiB
clocks: P-cores 2.5 GHz, E-cores 2.0 GHz (mean); package 70 °C mean, 87 °C max
power: on mains; energy-performance preference balance_performance
```

With `--out DIR` it also writes `DIR/load.jsonl` (one JSON object per sample: every number
above, per group), `DIR/load_summary.json` and `DIR/load_summary.txt` (the table).

**What voids a run** (the run rules), printed as `WARNING` lines and with exit code 1: no
statistics from Gazebo (it is not running, `--world` names another world, or `GZ_PARTITION`
differs); MemAvailable below 1.5 GiB (stop the run); a suspend during the run (the boot clock
runs on while the laptop sleeps, the monotonic clock does not, and the tool compares the two).

**Exit codes:** 0 the duration was sampled with Gazebo's statistics; 1 a warning above; 2 a bad
argument or `--out` cannot be written; 130 stopped early by Ctrl-C or SIGTERM (the summary covers
the samples taken). With `--duration 0` a Ctrl-C or SIGTERM ends the run as planned: 0 or 1.

**Cores depend on the clocks.** A core-second is a second of CPU time at whatever clock the core
ran, so the same simulation costs more cores on slower clocks, and the power profile sets the
clocks. On 2026-11-13, with the balanced profile, the robot standing at 1 ms headless cost 2.31
cores, Gazebo 1.57 of them. The same run under the performance profile cost 1.30 cores, Gazebo
0.90 of them, with the P-cores at 3.6 GHz instead of 2.5 (the PC assessment measured 1.0 and
0.70). So the profile, not the simulation, explains the difference.
Compare runs only under the same profile (the `power` line; `powerprofilesctl get` shows it). The
RTF and the physics step do not depend on it as long as the laptop keeps up. Measured per step:
[warehouse_gazebo README](../warehouse_gazebo/README.md#the-physics-step-physics_step).

See it:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse gz_gui:=false
# in a second terminal, once the robot has spawned:
ros2 run warehouse_system_tests measure_load --world warehouse --duration 60
```

## The navigation benchmark

Three tools measure how well Nav2 drives, on the same goals every time (plan stage S3b):

1. `goal_set` writes the **frozen goal set**: 50 goal poses, drawn once with a fixed seed from
   the layout and the saved map, and committed as `config/goal_sets/warehouse_50.yaml`.
2. `nav_benchmark` sends goals of that set to Nav2 one after the other, records the run into a
   bag and runs `measure_load` alongside.
3. `evaluate_navigation` reads the bag and prints, per goal, the result, the time, the path, the
   end error and how long the collision monitor held the robot; for the whole run, the command
   age the base holds, the events of the log, the zones and the load; and a `[PASS]` or `[FAIL]`
   line for each limit of the Phase 3a acceptance.

See it:

```bash
# Terminal 1: the simulation with Nav2, without windows
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false
# Terminal 2, once Nav2 is up and the robot stands at its spawn: three goals (about 2 min)
ros2 run warehouse_system_tests nav_benchmark --goals 3
# nav_benchmark ends by printing the command that judges its run, for example:
ros2 run warehouse_system_tests evaluate_navigation bags/nav_benchmark_2026_11_17-10_00_00 --plot /tmp/nav.png
```

### goal_set

```bash
# From the workspace root:
ros2 run warehouse_system_tests goal_set --count 50 --seed 1           # the committed set
ros2 run warehouse_system_tests goal_set --seed 2 --out /tmp/try.yaml  # another seed, elsewhere
```

It reads the source tree, as `warehouse_layout generate` does: the layout
(`src/warehouse_layout/config/layout.yaml`), the robot (`src/warehouse_description/config/robot.yaml`)
and the committed SLAM map (`src/warehouse_navigation/maps/warehouse.yaml` and its image). It
writes `src/warehouse_system_tests/config/goal_sets/<world>_<count>.yaml`, or the file given with
`--out`; `--src` points at another source tree. The file is rewritten only when its text changes,
so a second run prints `unchanged`. Build the package afterwards: `nav_benchmark` reads the
installed copy.

**The rules.** Every goal:

1. Has its **goal circle free**: within 0.556 m of the centre, every cell is free, in the SLAM map
   and in `rasterize`'s ideal map of the layout. 0.556 m is the layout's goal clearance, the padded
   circumscribed radius 0.456 m plus 0.10 m: the robot can turn in place there. The distance is
   exact, from the centre to the nearest point of any occupied or unknown cell.
2. Lies at least **0.95 m from every keepout zone's true polygon** in `layout.yaml`: outside the
   planning core (0.65 m) and its cost ramp (0.30 m) of the keepout mask that Phase 3b adds (plan
   section 3.3). No goal lies next to an invisible dock bar.
3. Lies in the **free space of the robot's centre that is connected to the spawn** of robot1, in
   both maps: cells more than 0.28 m (the padded inscribed radius) from every occupied or unknown
   cell, which is how Nav2's planner sees free space, without the 0.65 m cores round the keepout
   zones. So the masks of Phase 3b cannot cut a goal off.
4. Lies at least **3 m from the goal before it** (goal 1: from the spawn), so each goal is a
   real drive.
5. Has a **yaw drawn uniformly** over a full turn.

The goals come from the layout and the map, never from the masks, so the masks of Phase 3b do not
change the set (plan P3-D22).

**Deterministic.** The candidates come from Python's `random.Random(seed).random()`, the one random
stream Python promises never to change for a given seed. x and y are drawn uniformly over the hall
floor and rounded to 1 mm, the yaw rounded to 0.0001 rad, before the rules check them, so the file
holds exactly the values that were checked. The text is written with fixed decimals and holds no
date. The same inputs and seed give the same bytes. The header states the rules, the seed and the
four input files with their sha256, so a changed map or layout shows there. Do not write the set
again to suit a run, because runs compare only on the same goals: if an input changes, write a copy
with `--out`, compare, and keep the committed set unless the owner decides otherwise.

**Which goals each stage drives** (plan S3b): S3b goals 1-10 (the baseline below), S4 and S6b
1-20, S8b 21-40, the S8c trial 1-20 twice and 21-40 once
([below](#trial-a-straight-band-stage-s8c)), and the acceptance runs (3a-runs and S9) all 50.
Goals 21-50 are first driven in 3a-runs, and no Phase 3b stage drives goals 41-50 before S9, so each part's acceptance includes
goals that part was not tuned on.

**The repeat rule** (plan P3-D30): no decision rests on one run, because one drive's largest AMCL
error varies by about 37 mm between drives of the same configuration (Phase 2). A comparison of
AMCL uses three drives of Phase 2's acceptance route per condition: each must converge within 2 m
and stay under 0.10 m, and the 95th percentile of the three drives' errors, pooled, may be at most
0.01 m above the baseline condition's. If the three drives' largest errors lie more than 0.03 m
apart, two more drives are added. A comparison of goals uses the same goals of this set and allows
at most one more failure than the baseline. Stage S4 decided the physics step this way
([warehouse_gazebo README](../warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)).

**The report** lists each goal with its pose, its distance from the goal before, its clearance in
the SLAM map and in the ideal map (the distance from the centre to the nearest occupied or unknown
cell) and the nearest keepout zone, then the tightest values. The same numbers are comments in
the file. For the committed set (2026-11-17): 50 goals from 120 candidates (8 turned down for the
3 m step, 26 near a keepout zone, 36 for the goal circle in the SLAM map); the tightest goal is
0.580 m clear in the SLAM map and 0.589 m in the ideal map, 1.03 m from a keepout zone and 3.41 m
from the goal before; the free space connected to the spawn is one region of 375 m² in the SLAM
map. Two runs wrote the same bytes, sha256 `8df04ceca348…`.

### nav_benchmark

```bash
ros2 run warehouse_system_tests nav_benchmark --goals 10 --out bags/s3b_baseline    # goals 1-10
ros2 run warehouse_system_tests nav_benchmark --from 21 --goals 20 --out bags/s8b   # goals 21-40
```

| Option | Meaning |
|---|---|
| `--goals N` | How many goals to send. Required |
| `--from K` | The index of the first goal in the set (default 1): goals K to K+N-1 |
| `--out DIR` | The bag folder to create; it must not exist yet. Default `bags/nav_benchmark_<date>-<time>` in the current folder |
| `--goal-set FILE` | Another goal set (default: the installed `warehouse_50.yaml`) |
| `--with-scans` | Also record every lidar's scans, the lidars of `robot.yaml`: `/robot1/scan` (the puck, 720 rays) and, since stage S8b, `scan_corner_fl` and `scan_corner_rr` (529 rays each), all at 10 Hz. `evaluate_navigation` then names the lidar and the points behind each STOP of the collision monitor. The bag grows about twice as fast: 17.9 MB a minute, 186 MB for goals 1-20 (stage S8b), against 9.2 MB a minute without |
| `--namespace NS` | The robot, default `robot1` |

Start it with the simulation running with `navigation:=true`, normally right after the launch with
the robot at its spawn. It does this, in order:

1. **Waits for Nav2 the way `warehouse_ops navigate` does**: AMCL active and its `amcl_pose`
   received, `bt_navigator` active, the `navigate_to_pose` action server there; then
   `BasicNavigator.waitUntilNav2Active(localizer='robot_localization')`. With its default localizer
   `BasicNavigator` would publish an initial pose at the origin; `nav_benchmark` never publishes on
   `initialpose`.
2. **Reads the configuration** the run uses from the running nodes (the collision monitor's
   velocity bands, with each band's polygon since stage S8b; the velocity smoother, the progress
   and goal checkers) into `results.json`.
3. **Starts the recorder** (below) and waits until it has subscribed to every listed topic that has
   a publisher, then 3 s more, because DDS matches the publisher's side of a connection a moment
   later (`drive_route`'s first command waits the same way).
4. **Starts `measure_load --duration 0`** into the bag folder.
5. **Sends the goals**, one `NavigateToPose` goal at a time, each once the one before has ended,
   whatever its result, with 1 s between them. A goal still running after its **timeout, 60 s plus
   4 s per metre of straight distance** from where the robot stands to the goal (in sim time), is
   cancelled, counted as `TIMEOUT`, and the next goal follows. It prints a line every 5 s and each
   goal's result, with the ground-truth error at its end.
6. **Stops `measure_load` and the recorder** 2 s after the last goal, writes `results.json` and
   prints a table and the command for `evaluate_navigation`.

**Recording rules** (plan section 3.6). The recorder is `ros2 bag record`, started:

- **after Nav2 is active and before the robot moves**: it then takes each publisher's QoS and gets
  the one latched `tf_static` message (a recorder that subscribes before a publisher exists uses
  volatile QoS, see `evaluate_localization` above);
- **with `--use-sim-time`**: the bag stores the sim time at which each message arrived, the clock
  `diff_drive_controller` judges command age by;
- **without `/clock`** (1000 messages a second) **and without scans** unless `--with-scans`.

| Topics (in `/robot1`, plus `/rosout`) | What they are for |
|---|---|
| `ground_truth/odom` | The truth: paths, end errors, where the robot stood during a hold, zones |
| `odom`, `odom/wheel`, `amcl_pose` | `evaluate_localization` on the same bag: AMCL during the goals, odometry |
| `cmd_vel_nav`, `cmd_vel_smoothed`, `cmd_vel_mux`, `cmd_vel` | The velocity chain: command age, the monitor's delay and holds. `cmd_vel_mux` is twist_mux's output, the monitor's input (stage S5) |
| `cmd_vel_teleop` | Teleop's commands, if someone drives by hand during the run |
| `collision_monitor_state` | The monitor's state, published when it changes |
| `speed_limit` | The speed zones' limit as the controller gets it: from the local costmap's SpeedFilter (stage S6b) through `speed_limit_guard` (stage S6c), sent when it changes. The filter's own output, `speed_limit_raw`, is not recorded; the guard's warnings in `/rosout` show when it differed |
| `plan` | Nav2's paths |
| `tf`, `tf_static` | A replay of the run |
| `navigate_to_pose/_action/status` | When each goal ran and how it ended, in the bag itself. It is a hidden topic (a name part starts with `_`), so the recorder gets `--include-hidden-topics`; with an explicit list that adds nothing else |
| `/rosout` | The log: the events of `evaluate_navigation` |

Topics without a publisher yet (`cmd_vel_teleop` while nobody drives by hand, `speed_limit`
without the zone filters of stage S6b) stay in the list: the recorder subscribes to a listed topic once it appears,
and `nav_benchmark` names the ones without a publisher. Without scans the bag grows by about 9 MB a
minute (the ten goals of the baseline below: 45 MB).

**The run folder** is the bag folder itself. rosbag2 reads only the files its `metadata.yaml`
lists, so everything else of the run sits next to the MCAP file:

| File | What it holds |
|---|---|
| `<name>_0.mcap`, `metadata.yaml` | The bag (`ros2 bag info DIR`). Its metadata also names the goal set and the goals sent (`custom_data`) |
| `results.json` | Per goal: its index and pose, the result (`SUCCEEDED`, `FAILED`, `CANCELED`, `TIMEOUT`, `REJECTED`, `INTERRUPTED`), Nav2's error code and name, the time in sim time and in wall time, the recoveries (Nav2's own count, from the feedback), the straight distance and the timeout, the goal ID, and ground truth at the start and the end with the end error. Also the run's configuration from step 2 and the goal set's sha256. Written after every goal, so a run that stops early keeps its results |
| `load.jsonl`, `load_summary.json`, `load_summary.txt` | `measure_load`'s samples and summary |
| `recorder.log`, `measure_load.log` | The console output of the two |

**Clocks.** `nav_benchmark` runs on the wall clock and reads sim time from the stamps of the ground
truth (`/robot1/ground_truth/odom`, 50 Hz): a Python node on sim time receives every `/clock`
message, 1000 a second at the 1 ms step, which costs it about 0.27 of a core (see `measure_load`
above). Goal times and timeouts are in sim time, so they do not depend on how fast Gazebo runs.
Without new ground truth for 10 s of wall time the simulation has stopped, and the run ends with
exit code 1.

**The recorder and `measure_load` run in sessions of their own.** A Ctrl-C in the terminal reaches
only `nav_benchmark`, which stops the two itself, with SIGTERM (which both handle as a clean stop),
after the robot has stopped, so the bag shows the end of the run. **Ctrl-C** (or SIGTERM) cancels
the active goal, waits until Nav2 confirms it and ground truth shows the robot standing (at most
3 s), records the goal as `INTERRUPTED`, stops `measure_load` and the recorder, writes
`results.json` and exits with 130; a second Ctrl-C stops waiting for Nav2 and the robot, but the
two are still stopped, so the bag stays readable. A goal cancelled after its timeout also waits
for the robot to stand before the next goal starts. Measured: a Ctrl-C during a goal at
1.0 m/s ended the tool 1.8 s later with exit code 130; Nav2 confirmed the cancel 24 ms after the
request, the bag ends 1.2 s after it with the robot standing, both children had exited, and the
bag read back.

**Exit codes:** 0 the run completed, whatever the goals did; 1 it could not run (Nav2 not ready
within 60 s, the recorder or `measure_load` did not start, the simulation stopped, or Nav2 did not
end a cancelled goal); 2 a usage error (a bad option, an unreadable goal set, goals outside the
set, or `--out` exists already); 130 Ctrl-C.

### evaluate_navigation

```bash
ros2 run warehouse_system_tests evaluate_navigation bags/s3b_baseline --plot /tmp/nav.png
ros2 run warehouse_system_tests evaluate_navigation bags/s6b --allowed-failures 1   # all goals but one
```

It reads the bag folder that `nav_benchmark` wrote, and `results.json` and `measure_load`'s summary
next to it when they are there. Times are the bag's receive times, which are sim time. Each goal's
**window** runs from the first status `EXECUTING` (or `ACCEPTED`) of its goal ID on the action's
status topic to its first final status (`SUCCEEDED`, `ABORTED`, `CANCELED`); without the status
topic, from `results.json`'s times. Without `results.json`, the goals and results come from the
status topic alone, and the goal indices, poses and error codes are unknown. A goal the status
topic saw start that `results.json` lacks (the one that ran when `nav_benchmark` ended by an error
or a second Ctrl-C) is added from the bag, with the result the bag shows, as information.

| Metric | How it is measured | Limit |
|---|---|---|
| Goals | Results per goal from `results.json`; `TIMEOUT` and `INTERRUPTED` count as not succeeded, and so does a goal requested without an entry (never sent, or running when the run ended). A goal only the bag's status topic shows is listed but not counted | `[PASS]` if at least 96 % of the goals requested (`results.json`'s `requested`) succeed, in a run that completed (its `status`); Phase 3a's acceptance: 48 of 50. Without `results.json`: 96 % of the goals the bag saw start. With `--allowed-failures N`: all but N of them, for the repeat rule of plan section 3.6, which allows one more failure than the baseline. Stage S6b's 20 goals run with 1 (19 of 20; 96 % of 20 would ask for all 20) |
| Held command age (plan P3-D33) | For consecutive messages i and i+1 on `cmd_vel`: the receive time of i+1 minus the stamp of i, judged while message i is not zero. It is how old the newest command is just before the next one replaces it: the base brakes when that age passes `cmd_vel_timeout`, 0.15 s | `[PASS]` if under 0.12 s for 99.9 % and never over 0.15 s |
| Base timeouts | `diff_drive_controller`'s `Velocity command timed out. Braking.` while the newest command on `cmd_vel` is not zero. The base also logs it once a second while it stands without commands: those are counted apart, not judged | `[PASS]` if none |
| Real-time factor | `measure_load`'s mean | `[PASS]` if at least 0.95 |
| The run rules | `measure_load`'s warnings: no Gazebo statistics, a suspend, MemAvailable below 1.5 GiB | `[PASS]` if none (plan section 3.6) |
| Time, path, recoveries, end error | Per goal: the window's length; the ground-truth path length; Nav2's recovery count; ground truth at the window's end against the goal pose | Information |
| The monitor's delay | The receive time on `cmd_vel` minus that on the monitor's input for the same stamp (the monitor copies the header). The input is `cmd_vel_mux` since stage S5; a bag recorded before it has none, so the report measures from `cmd_vel_smoothed` and says so | Information |
| Monitor holds | Below | Information (the stall fix is judged on it) |
| Events from `/rosout` | Per goal: `Ignoring the received message` (a command already older than the timeout when it arrived), `Control loop missed its desired rate`, `KeepoutFilter: Pose is in keepout zone`, `Start occupied`, `Velocity is not covered by any of the velocity polygons`; and, for the stalls, the progress checker's `Failed to make progress`, the controller's `detected collision ahead` and the recoveries the behavior server ran (spin, wait). The monitor's changes to `STOP`, for an obstacle or for an `invalid source`, come from `collision_monitor_state` | Information |
| The STOPs, explained (stage S8b) | Below | Information |
| Keepout entries and clearances | Ground-truth poses during goals at which the robot's unpadded outline overlaps a keepout zone's true polygon; the smallest clearance per zone; per goal, the smallest distance from the ground-truth centre to a planning core (the zone grown by the core of the planning mask, 0.65 m) | With the zones judged (below): `[PASS]` if no pose overlaps. Otherwise information |
| Speed per zone | While the ground-truth centre is in a speed zone's true polygon: the largest commanded speed on `cmd_vel` (cap + 0.005 m/s allowed) and the largest ground-truth speed over 0.1 s (cap + 0.02 m/s) | With the zones judged: `[PASS]` if no command and no pose goes over. Otherwise information |
| Keepout warnings | The local costmap's `KeepoutFilter: Pose is in keepout zone`: the robot's centre stood on a lethal cell of the controller mask. Counted in and outside the goals | With the zones judged: `[PASS]` if none. Otherwise information (in the events above) |
| `speed_limit` | Messages, and the speed zones entered | Information |
| Load | The RTF, its worst 10 s, the cores per process group | The RTF above |

**When the zones are judged.** `nav_benchmark` reads each costmap's `filters` parameter from the
running nodes into `results.json` (stage S6b on). When the costmaps ran a filter, the three zone
checks count, and the report's zone lines start with `judged, the costmaps ran filters (global
keepout_filter; local keepout_filter, speed_filter)`. A run whose costmaps ran no filter, a bag
without `results.json` and a run from before S6b keep them as information, as in Phase 3a, when
no mask existed. The core the centre is measured to comes from `warehouse_layout`'s
`masks.margins()`, which works it out from `layout.yaml`, `robot.yaml` and `nav2_params.yaml` as
`generate` does (`zones.planning_margins()`): a tuned core is measured as the masks have it.
`goal_set` keeps its own fixed 0.65 m and 0.30 m instead, so a tuned mask never changes the
frozen goal set (plan P3-D22).

`/rosout` is transient local: when the recorder subscribes, every node sends it the log lines of
its last 10 s, all of which then carry the recorder's start as their receive time. The events are
counted per goal window, so those old lines fall outside every goal; the report lists what fell
outside the goals separately.

**Reading the per-goal table.** One line per goal sent: the goal's index in the set (`#N`, its
place in the run, for a goal that is not in `results.json`), its result
and Nav2's error code (`105 FAILED_TO_MAKE_PROGRESS` is the progress checker: the robot moved less
than 0.5 m in 10 s), the time in sim time, the ground-truth path length next to the straight
distance (their ratio shows detours), Nav2's recoveries, the end error by ground truth (position
and heading; within the goal checker's 0.10 m and 0.10 rad, plus AMCL's error, for a goal that
succeeded), and the monitor's hold time: in all, the longest hold, and how many holds lasted over
2 s.

**The monitor holds.** The collision monitor sits between twist_mux (the velocity smoother before
stage S5) and the base. For every input message that is not zero it either passes the command on,
sends zero (`STOP`: an obstacle is inside the field of the command's velocity band) or sends
nothing at all (once it has sent zeros for `stop_pub_timeout`, 1.0 s, or while it is inactive).
Each input message is matched with the monitor's output by its stamp, and an input the monitor did
not pass counts as held for the time until the next input (at most 0.15 s). A **hold** is an
unbroken run of such inputs while a goal runs. Each hold over 2 s is listed with:

- when it started and how long it lasted, split into the time the monitor sent zeros and the
  time it sent nothing;
- where the robot stood, from ground truth, and how far it moved during the hold;
- the command that was held (its range and median) and the **velocity band** that command
  selects, from the bands in `results.json`: the monitor picks the field from the command it
  receives, not from how fast the robot moves. A bag recorded by hand has no `results.json`, so
  its lines say `band bands unknown`; look the command up in the bands of `nav2_params.yaml`;
- the monitor's state from `collision_monitor_state`. The monitor publishes it only when it
  changes, so the state shown is that of the last message before the hold, and `unknown` before
  the first message of the bag.

So a hold of 20 s at an aisle mouth with the command held at 0.6 m/s in band `fast` and the state
`STOP 'velocity_fields'` says: the controller kept asking for 0.6 m/s while the robot stood and
the velocity smoother passed that on, so the monitor kept checking the large `fast` field, which
reaches the shelves, and kept the robot standing. That is the stall S3a found; the stall fix
([below](#measured-after-the-stall-fix)) removed it from goals 1-20 of the goal set.

**The STOPs, explained** (stage S8b). Each change of the monitor's state to `STOP` while a goal
ran gets a few lines, whatever its length:

- when, for how long, and where the robot stood (ground truth);
- the command the monitor acted on: the newest input received before the state message, because
  the monitor publishes its state while it handles that input. Then the band and the field that
  command selects, from `results.json` (its copy of the running monitor's bands, with their
  polygons since stage S8b; an older run falls back to the installed `nav2_params.yaml` and says
  so). And what the command itself needs: the outline it sweeps until the robot stands, held for
  the 0.25 s reaction and then braked, grown by the 5 cm stop margin, as `safety_fields` works
  out a band's need (plan §3.4), but for this one command;
- with the scans in the bag (`nav_benchmark --with-scans`), per lidar: its newest scan before the
  STOP, moved to the robot's pose at the STOP (the monitor does the same with
  `base_shift_correction`, here with ground truth), and its points inside the field. For those
  points: how many, their x and y in `base_footprint`, the gap to the outline, the nearest solid
  of the layout (a wall, a pilaster, a rack's end guard), and how many lie within the command's
  own need;
- why: **a needed stop** if some points lie within the command's own need. **A nuisance stop** if
  all lie beyond it: one field serves a whole band, so it is as large as the band's fastest
  command needs, and a slower command in the same band is stopped by things it could not reach.
  The need is a box round the swept outline, so a point counts as needed rather too often than
  too rarely. A STOP for an `invalid source` is a late scan, no obstacle.

**The plot** (`--plot OUT.png`): on the left, the SLAM map from above with the keepout zones, the
ground-truth path while goals ran, the goals (a green dot for one that succeeded, a red cross for
one that did not, with its index) and each hold over 2 s as a circle whose area grows with its
time; on the right, over sim time, the commanded speed into and out of the monitor, with the goals
and the holds shaded, and the held command age with its two limits.

**Exit codes:** 0 every check passes; 1 one fails; 2 the bag cannot be read or has no ground truth
or `cmd_vel`, `results.json` cannot be read or has no `requested` count, or the plot cannot be
written.

### Measured: the baseline of goals 1-10

The S3b run, on 2026-11-17: the launch of stage S2a (`navigation:=true`, 1 ms step, no windows),
the robot at its spawn, the performance power profile, nothing else running; then
`nav_benchmark --goals 10`. The run took 5 min; its bag holds 299 s of sim time in 45 MB.

- **Goals:** all 10 succeeded, 0.032-0.095 m from their poses by ground truth (mean 0.057 m), in
  283.4 s of goal time and 169.6 m of driving.
- **Commands:** held command age p99.9 0.081 s and at most 0.082 s over 4470 moving commands,
  none over 0.15 s, and no base timeout while moving. The monitor's delay (from
  `cmd_vel_smoothed`) was 20 ms median, 31 ms at most.
- **Load:** RTF 1.000 mean, 0.996 over the worst 10 s; the run cost 3.04 cores: Gazebo 1.03,
  `nav2_container` 1.05, `nav_benchmark` 0.26 (the Python tools' group), the recorder 0.10.
- **The monitor's holds**, the stall S3a found: the collision monitor held the robot for 62.0 s of
  the 283.4 s (22 %), in five holds, three of them over 2 s. During goal 3 it held it 9.0 s and then
  10.2 s at the north mouth of aisle 3 (x 8.23, y 11.01); during goal 5, 41.2 s at the west end of
  the cross aisle (x 1.45, y 9.03). Each time the smoother kept asking for 0.5-0.95 m/s, band
  `fast`, while the robot stood, and the monitor reported `STOP 'velocity_fields'`; after the
  first second it sent nothing, so the base logged a timeout every second (counted apart, not
  judged). Goals 3 and 5 took 49.7 s and 76.5 s, with 3 and 5 recoveries, six progress-checker
  failures and one spin between them. The places vary between runs: the stage's second run, the
  same day, held the robot for 51.9 s of 270.9 s (19 %), 19.4 s at the north mouth of aisle 3
  (x 8.24, y 10.92) in goal 3 and 30.2 s at x 10.62, y 8.74 in goal 10, but only 0.3 s in
  goal 5. These two runs are the "before" of the stall fix ([below](#measured-after-the-stall-fix)).
- **Zones** (information): no keepout entry, the nearest pass 1.09 m from a dock bar's box; the
  robot drove through the staff crossing (cap 0.3 m/s) and four pick-aisle segments (0.5 m/s) at
  up to 1.0 m/s, since no speed filter exists yet.

`evaluate_navigation` printed `6 of 6 navigation checks pass`. A separate reading of the same bag
with `rosbag2_py`, using no code of this package, gave the same success count, the same held
command age (p99.9 and maximum), goal 5's end error (0.053 m) and goal 5's hold (41.2 s at the
same place).

### Measured after the stall fix

The stall fix (2026-11-17) changed three values of Regulated Pure Pursuit in `nav2_params.yaml`:
curves tighter than 1.25 m and the stretches within 0.7 m of an obstacle are now driven at
0.5 m/s or less, so the `fast` field no longer holds the robot at aisle mouths and row ends
([`warehouse_navigation` README](../warehouse_navigation/README.md#the-safety-fields)). The
safety fields, the rest of the collision monitor and the velocity smoother stayed as they were.
The owner set what counts as done: three runs of goals 1-20, each from a fresh launch with the
robot at its spawn, every goal reached, no monitor hold longer than 2 s, and the six checks
passing. The values were chosen on goals 1-10. Goals 11-20 were first driven in these three
runs, so they show whether the values carry over to goals that played no part in choosing them.

The runs, on 2026-11-17 between 12:04 and 12:31: the launch of stage S2a (`navigation:=true`,
1 ms step, no windows), the robot at its spawn, the performance power profile, on mains,
nothing else running; then `nav_benchmark --goals 20` and `evaluate_navigation`.

| Run | Goals reached | Longest hold | All holds | Goals 1-10 | Goals 11-20 | RTF (mean) | CPU package |
|---|---|---|---|---|---|---|---|
| 1 | 20 of 20 | 0.8 s | 1.2 s | 235.5 s | 206.8 s | 0.999 | 88 °C mean, 93 °C max |
| 2 | 20 of 20 | 0.7 s | 1.1 s | 234.7 s | 209.1 s | 0.999 | 89 °C mean, 93 °C max |
| 3 | 20 of 20 | 0.6 s | 1.6 s | 237.8 s | 214.0 s | 1.000 | 89 °C mean, 95 °C max |

A repeat on 2026-11-28, three more runs set up the same way, gave the same picture: 20 of 20
each, the longest hold 0.6-0.8 s, 6 of 6 checks, goals 1-10 in 234.9-238.4 s, RTF 0.990-1.000.

- **Checks:** `6 of 6 navigation checks pass` in each run: held command age p99.9 0.081 s and at
  most 0.083 s, no base timeout while moving, no suspend. No goal needed a recovery. By ground
  truth the robot ended 0.057-0.067 m from its goals on average, at most 0.135-0.153 m (the goal
  checker judges AMCL's estimate against 0.10 m).
- **Holds:** 3-5 per run, none over 0.8 s: on the last metre to goals 10, 12, 16 and 19, which
  stand 0.58-0.80 m from the nearest obstacle in the map, and once in passing (goal 14, run 3).
- **Goals 1-10, before and after:** the two S3b runs ([above](#measured-the-baseline-of-goals-1-10))
  took 283.4 s and 270.9 s, and the monitor held the robot for 62.0 s and 51.9 s of that (22 %
  and 19 %), up to 41.2 s at once. After the fix they took 234.7-237.8 s with 0.6-0.8 s of
  holds: 33-49 s less. Where nothing stalled the fix costs time, because curves and the
  stretches near shelves are driven slower: the seven goals that stalled in neither S3b run
  (1, 2, 4 and 6-9) took 140.2-140.7 s against 135.2-135.9 s (+3-4 %); goal 5 took 34.2-35.3 s
  against 30.5 s in the S3b run where it did not stall, goal 10 27.1-27.7 s against 22.0 s.
- **Goals 11-20:** 206.8-214.0 s, with 0.4-1.0 s of holds per run, none over 0.4 s. S3b did not
  drive them, so there is no "before".
- **Tried first,** each in one run of goals 1-10: a 2.0 m curve radius with RPP's slow-down
  for the goal over 1.0 m instead of 0.6 m (291.9 s, a hold of 20.7 s); the velocity smoother
  in closed loop (329.2 s and no hold over 0.5 s, but the robot accelerated at 0.15 m/s², braked
  at 0.30 m/s² and overshot goals by up to 0.73 m); a 2.0 m radius with the cost scaling
  (233.8 s, holds up to 1.2 s); the final values (235.7 s, one hold of 0.7 s).
- **A void run:** before the three runs, goals 1-10 were driven once more from the committed
  file. The first attempt does not count: at 11:56:58 the laptop's Wi-Fi switched networks, and
  4 s later Nav2's lifecycle manager reported no heartbeat from the collision monitor for 4 s
  and shut Nav2 down (goal 6 aborted, goals 7-10 rejected; goals 1-5 had no hold). The repeat
  passed: 10 of 10, 238.3 s, the longest hold 0.7 s, 6 of 6 checks.

**Open point: `drop_pack_1`.** The acceptance covers goals 1-20. The drive S3a found first,
`--to pick_1_01` then `--to drop_pack_1`, still stalls at the packing counter. In three drives
after the fix (two on 2026-11-17 under the performance profile, one on 2026-11-28 under the
power-saver profile at an RTF of about 0.85) the robot reached the drop pose each time, after
55.8 s, 110.0 s and 57.1 s with 5, 11 and 5 recoveries, but the monitor held it for 39.3 s,
86.3 s and 40.4 s of that, up to 19.4 s at once. A fourth drive, on 2026-11-28 under the
performance profile, took 123.1 s, held for 97.5 s, up to 10.0 s at once, all at the goal. The robot comes in at an angle, heading -0.5 to
-0.7 rad, towards the counter, and stops in two ways:

- On the way in, 0.69-1.06 m from the counter face, with the command at 0.32-0.94 m/s. Further
  than 0.7 m from an obstacle the costmap under the robot shows nothing, so RPP slows down only
  for the goal, over its last 0.6 m, and at this heading the `fast` field reaches 0.99-1.08 m
  towards the counter. Closer in, that slow-down brings the command into band `aisle`, whose
  field reaches 0.72-0.77 m. Once the robot stands, RPP keeps asking for the same speed, as at
  the aisle mouths before the fix: the longest such hold lasted 19.4 s.
- At the goal, 0.09-0.18 m short of it by ground truth. The goal checker wants 0.10 m by AMCL's
  estimate, which put the robot 0.13-0.15 m away in the third drive, so RPP still drives, at
  0.05-0.13 m/s (band `slow`). At this heading the corner of the `slow` field reaches 0.4-3.4 cm
  past the counter face, and the scan put 6-9 points of the face inside it (the monitor stops
  at 4). Each such hold ends when the progress checker gives up after 10 s; the robot then
  creeps a few millimetres per try until AMCL puts it within 0.10 m, turns to the drop pose's
  heading and arrives.

The drop pose stands side-on to the counter, 0.60 m from its face (`warehouse_layout`'s
`layout.yaml`). Arriving side-on, the fields reach 0.42-0.55 m towards the counter and stay
clear: S3a's drive from the spawn, along the counter, stopped for 0.6 s in all. Speed settings
alone could remove these holds only by slowing the end of every goal: RPP's slow-down for the
goal over about 1.7-2.0 m instead of 0.6 m (`approach_velocity_scaling_dist`), an estimated
4-8 s more per goal, with the last centimetres at exactly 0.05 m/s, the top of band `rotate`.
The fix does not do that. What would work, each the owner's decision: an approach that ends
side-on (a staging pose before the drop pose); fields that follow the swept outline instead of
a rectangle round it (at this heading the `slow` band's swept outline with its 5 cm margin
reaches 0.52 m towards the counter, its rectangle 0.66 m); or a drop pose at least 0.72 m from
the face, which keeps the `slow` field clear at any heading, though not the faster ones.

### Measured at 1, 2 and 5 ms

Stage S4 drove goals 1-20 once per physics step on 2026-11-28 (`physics_step:=`, a fresh launch
each time, the robot at its spawn, the performance power profile, nothing else running):

| Step | Goals | Goal time | Held command age p99.9 / max | End error by ground truth, mean / max | Cores: Gazebo / `nav2_container` / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|
| 1 ms | 20 of 20 | 446.0 s | 0.081 / 0.082 s | 0.060 / 0.150 m | 1.02 / 1.03 / 2.96 | 1.000 (0.997) |
| 2 ms | 20 of 20 | 448.3 s | 0.082 / 0.082 s | 0.060 / 0.150 m | 0.59 / 0.62 / 1.77 | 1.000 (0.999) |
| 5 ms | 20 of 20 | 450.5 s | 0.080 / 0.085 s | 0.133 / 0.315 m | 0.41 / 0.47 / 1.28 | 1.000 (0.999) |

No goal needed a recovery, and each run passed 6 of 6 checks. Nav2 drives as well at 5 ms, and
the laptop does less than half the work, but the robot stops further from its goals: Nav2 judges
a goal by AMCL's estimate, and at 5 ms AMCL is off, because the EKF's odometry is about 11 % long
([above](#odometry---odometry)). The world files keep 1 ms; the stage's whole table and its reasons
are in the [warehouse_gazebo README](../warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared).

### Measured with twist_mux (stage S5)

Stage S5 put `twist_mux` between the velocity smoother and the collision monitor, one more hop
for every command of Nav2. Goals 1-20 once more on 2026-11-29, as in S4 (a fresh launch, the
robot at its spawn, headless, the world file's 1 ms step, the performance power profile, nothing
else running), in two runs.

| Run | Goals | Goal time | Held command age p99.9 / max | Holds: in all, the longest | End error mean / max | Cores: Gazebo / `nav2_container` / twist_mux / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|---|
| S4, 1 ms, no mux | 20 of 20 | 446.0 s | 0.081 / 0.082 s | 1.2 s, 0.6 s | 0.060 / 0.150 m | 1.02 / 1.03 / - / 2.96 | 1.000 (0.997) |
| S5, run 1 | 20 of 20 | 462.0 s | 0.081 / 0.082 s | 10.9 s, 10.1 s (goal 10) | 0.066 / 0.152 m | 1.05 / 1.06 / 0.07 / 3.09 | 1.000 (0.997) |
| S5, run 2 | 20 of 20 | 447.6 s | 0.082 / 0.082 s | 1.9 s, 0.7 s | 0.066 / 0.161 m | 1.13 / 1.16 / 0.07 / 3.36 | 0.998 (0.986) |

Both runs passed 6 of 6 checks, and no base timeout came while the robot moved. twist_mux passed
on every command of Nav2's (9351 and 9076), its stamp unchanged, within 1 ms for 99 % of them and
2 ms at most (receive times in sim time, 1 ms apart at the finest), and costs 0.07 cores. The
monitor's delay, now measured from `cmd_vel_mux`, stayed at 20 ms median and 31-32 ms at most, as
from `cmd_vel_smoothed` in S4. The run's total varies with the laptop's heat (98 °C at most).

Run 1's 10.1 s hold is the stall the stall fix left open ([above](#measured-after-the-stall-fix)),
at goal 10, the tightest goal of the set (0.580 m clear), next to the south wall. In all ten runs
of goals 1-20 since the stall fix the longest hold was at this goal, 0.4-0.8 s. Those short holds
most likely end because RPP's slow-down for the goal, over its last 0.6 m
(`approach_velocity_scaling_dist`), lowers the command into a smaller band (not measured). In run
1 the robot stopped at x 15.51, y -1.08, heading -0.44 rad, 0.70 m from the goal, outside those
0.6 m: the open-loop velocity smoother kept 0.50-1.00 m/s (band `fast`), the monitor kept `STOP
'velocity_fields'`, and after 10 s the progress checker failed the controller; a costmap clear
followed and the goal succeeded, 0.15 m from its pose. twist_mux does not take part in that
decision: it passed every command on unchanged. Run 2 held the robot 0.7 s at the same goal.

### Phase 3a acceptance runs

Stage 3a-runs judged Phase 3a against its acceptance (plan section 1) on 2026-11-29. Each run
came from a fresh launch (`navigation:=true`, headless, the world file's 1 ms step), with the
robot at its spawn, the performance power profile, on mains and no other simulation on the
laptop. Then `nav_benchmark --goals 50` drove all 50 goals of the frozen set,
`evaluate_navigation` judged the bag, and `evaluate_localization` measured AMCL on the same bag.
Goals 21-50 were driven here for the first time (plan P3-D22). Nothing was changed because of
them.

| Run | Goals reached | Failed goals | Holds over 2 s | Held command age p99.9 / max | Base timeouts while moving | RTF mean (worst 10 s) | Cores: Gazebo / `nav2_container` / run | AMCL error mean / P95 / max | CPU package |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 50 of 50 | none | none (longest 0.6 s, 2.8 s in all) | 0.081 / 0.082 s | 0 | 1.000 (0.998) | 1.02 / 1.04 / 3.04 | 0.028 / 0.055 / 0.090 m | 92 °C mean, 97 °C max |
| 2 | 50 of 50 | none | none (longest 0.6 s, 2.3 s in all) | 0.081 / 0.082 s | 0 | 1.000 (0.995) | 1.05 / 1.06 / 3.10 | 0.029 / 0.056 / 0.104 m | 94 °C mean, 100 °C max |
| 3 | 50 of 50 | none | none (longest 0.6 s, 1.9 s in all) | 0.082 / 0.092 s | 0 | 0.998 (0.946) | 1.06 / 1.10 / 3.12 | 0.028 / 0.055 / 0.100 m | 91 °C mean, 97 °C max |

The acceptance asks each run for at least 48 of the 50 goals, a held command age under 0.12 s
for 99.9 % of the moving commands and never over 0.15 s, no base timeout while the robot moves,
and an RTF of at least 0.95 on average. Each run passed `6 of 6 navigation checks pass`.

- **Goals:** every goal succeeded, and none needed a recovery, so none was lost to a dock bar
  (plan R3-27). A run took 1038.5-1041.0 s of goal time and 698.7-699.2 m of driving. By ground
  truth the robot stopped 0.054-0.057 m from its goals on average, at most 0.139-0.169 m (the
  goal checker judges AMCL's estimate against 0.10 m).
- **Holds:** 7-9 per run, none over 0.6 s: at goals 10, 12, 16 and 19 in every run, as in the
  runs of goals 1-20 since the stall fix, at goal 14 in runs 1 and 2, at goal 2 in run 1, and at
  goals 40, 41, 43 and 48 of the new ones (41 in every run). The 10.1 s hold at goal 10 in S5's
  first run ([above](#measured-with-twist_mux-stage-s5)) did not come back.
- **Commands:** the monitor's delay from `cmd_vel_mux` stayed at 20 ms median and 31 ms for
  99 %, at most 31-45 ms. The largest held command age, 0.092 s in run 3 (0.082 s in runs 1 and
  2), came at the start of a burst of load from other programs (below).
- **Load:** RTF 1.000, 1.000 and 0.998 on average. During run 3, other programs on the laptop
  took up to 4.5 cores in short bursts: 16 of its 546 two-second samples show more than 1.5
  cores outside the run, against at most 1.3 cores in runs 1 and 2. Its RTF fell to 0.946 over
  the worst 10 s and to 0.843 over the worst 2 s, and the run still passed every check. The run
  itself cost 3.04-3.12 cores: Gazebo 1.02-1.06, `nav2_container` 1.04-1.10, twist_mux 0.07.
  MemAvailable stayed above 6.0 GiB.
- **AMCL** (information; Phase 3a does not judge it, Phase 3b does, with the zones and the safety
  fields): over the goals the mean error was 0.028-0.029 m and the 95th percentile
  0.055-0.056 m. The largest was 0.090 m (run 1, goal 10), 0.104 m (run 2, goal 38) and 0.0997 m
  (run 3, goal 20): one pose of run 2's 2825 went over Phase 2's 0.10 m limit, so that margin is
  as thin as Phase 2 found it. `evaluate_localization` puts AMCL's convergence after the last moment
  the error reached 0.10 m, so for run 2 it reports convergence at 819 s and fails its two AMCL
  lines; runs 1 and 3 pass them. Its two IMU lines fail in every run because `nav_benchmark`
  does not record the IMU.
- **Zones** (information, from the true polygons of `layout.yaml`; judged from stage S6b on,
  with the masks): no keepout entry in any run. The robot's outline came no closer than 0.93 m
  to a dock bar's keepout box (R3-27), 0.62 m to the forklift area and 0.87 m to the packer
  walkway. With no speed filter before S6b, the robot crossed each of the ten speed zones at up
  to 1.00 m/s, by command and by ground truth, and nothing was published on `speed_limit`.
- **A void run:** the first run 3, started at 14:31, does not count. From 14:35, programs
  outside the simulation (a browser and the editor) took the free memory from 7.5 GB to 1.4 GB
  in about two minutes: goal 11 ran at about 0.6 times real time, and the run's memory guard
  stopped the launch at 1.36 GB during goal 12. Run 3 was driven again after a restart.

**Then the teleop override and the checks by hand**, on one more fresh launch set up the same
way:

- `safety_scenarios mux_override` passed 3 of 3 checks, as in S5. The override started at
  0.96 m/s, 2.6 s after the goal to `pick_4_07` was accepted. The robot stood 0.70 s after the
  first zero command (limit 0.8 s), 0.33 m further on. None of Nav2's commands reached `cmd_vel`
  during the 1.95 s of zero commands; Nav2's first command reached it 0.54 s after the last one
  (limit 0.7 s), the robot drove on 0.65 s after the last one, and the goal succeeded after
  30.3 s. RTF 1.000. Its bag is the Phase 3a GIF ([map_timelapse](#map_timelapse)).
- The checks H1-H8 of the [`warehouse_navigation` README](../warehouse_navigation/README.md#checking-nav2-by-hand)
  printed the values it states, H8's best-effort subscriptions of twist_mux and
  `diff_drive_controller` included. They ran twice: right after `mux_override` with the robot
  standing at `pick_4_07`, and on a fresh launch of their own with the robot at its spawn. H2-H8
  printed the same values both times. Each time, the first H1 printed nothing at all; on the
  fresh launch the next one, 5 s later, printed the 14 nodes `active [3]`. The run scripts stop
  the `ros2` daemon before each launch, and the first `ros2` command after that starts the
  daemon but looks for nodes itself, for only 0.5 s: too short for DDS discovery to name them.

### Measured with the zones (stage S6b)

Stage S6b turned the zones on: a keep-out filter in each costmap and the speed filter in the
local one ([`warehouse_navigation` README](../warehouse_navigation/README.md#keep-out-and-speed-zones)).
Goals 1-20 once more on 2026-12-06, set up as in S5: a fresh launch, the robot at its spawn,
headless, the world file's 1 ms step, the performance power profile, on mains, nothing else
running. Then `evaluate_navigation --allowed-failures 1`, which judged the three zone checks
because the costmaps ran filters ([above](#evaluate_navigation)). Nothing was tuned.

| Run | Goals | Goal time | Held command age p99.9 / max | Holds: in all, the longest | End error mean / max | Cores: Gazebo / `nav2_container` / `filter_container` / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|---|
| S5, run 2 | 20 of 20 | 447.6 s | 0.082 / 0.082 s | 1.9 s, 0.7 s | 0.066 / 0.161 m | 1.13 / 1.16 / - / 3.36 | 0.998 (0.986) |
| S6b | 20 of 20 | 616.3 s | 0.081 / 0.082 s | 0.7 s, 0.4 s | 0.055 / 0.119 m | 1.17 / 1.23 / 0.42 / 3.98 | 0.996 (0.966) |

`evaluate_navigation` printed `9 of 9 navigation checks pass`.

- **Keep-out:** no pose put the robot's outline over a zone. The outline came no nearer than
  0.87 m to the packers' walkway, 1.05 m to dock 3's bar box, and more than 1.1 m to the other
  four zones. The centre stayed at least 0.51 m outside every planning core (goal 12, at the
  packers' walkway; next came goal 10, 0.68 m from dock 3's core), so the masks needed no
  tuning. The local costmap never logged `Pose is in keepout zone`.
- **Speed:** the robot entered 6 of the 10 speed zones, 12 times in all. In each zone the largest
  command and the largest ground-truth speed were the cap itself, 0.30 or 0.50 m/s, never more.
  `speed_limit` carried 44 messages.
- **Time:** the paths were as long as in S5 (316.2 m both), but the goals took 168.7 s longer.
  The robot drove 172.5 s under a limit of 0.3 m/s and 100.1 s under 0.5 m/s, 44 % of the goal
  time. The margins reach 0.70-0.80 m beyond the zones, so the robot is slow before it reaches a
  zone and stays slow until its centre has left the margin. Goals 2 and 7 also stood or turned
  in place for 17.0 s and 12.1 s, most of it at the goal (below); the other goals for 0.2-5.7 s.
- **Load:** `filter_container` costs 0.42 cores although its servers have nothing to do once the
  masks are out. Most likely that is the clock (not profiled): its eight nodes (six servers, the
  lifecycle manager and the container) use sim time, so each subscribes to Gazebo's `/clock`,
  1000 messages a second at the 1 ms step. The
  run's total rose from 3.09-3.36 cores in S5 to 3.98 (4.53 for the whole laptop); the RTF stayed
  at 0.996.

**Open points.** None of them failed a check, and each is the owner's decision: the first touches
Phase 3a's tuned controller, which S6b may not change, and the other two are how Nav2 1.3.13's
filters behave. Stage S6c fixed the second and the third; the first is still open
([below](#measured-after-the-clear-fixes-stage-s6c)).

- **Turning back and forth at the goal (goals 2 and 7).** Each needed one progress-checker
  failure and 3 recoveries. Since the stall fix, only one goal of 1-20 had needed a recovery
  before: goal 10 in S5's run 1, after a hold ([above](#measured-with-twist_mux-stage-s5)). Goal 7 ends
  in the staff crossing's margin. Under its 0.3 m/s limit RPP's slow-down for the goal reached
  its floor of 0.05 m/s 0.18 m out, and the robot stopped where AMCL first put it within the goal
  checker's 0.10 m: 0.136 m from the goal by ground truth. In S5's run 2 it came in at up to
  0.65 m/s and stopped 0.03-0.04 m away. Goal 2, at no limit, stopped 0.152 m away (0.121 m in
  S5). From there the Rotation Shim turned toward the goal's heading, nearly opposite to the way
  the robot came in. The planner sends a new path every second, and each one resets the shim's
  check of the position. With AMCL's estimate now just outside 0.10 m, the shim turned the robot
  back to face the goal point, RPP crept 2-4 cm closer, and the turn began again. After 10 s the
  progress checker failed the controller; after the recoveries the robot turned once and
  arrived.
- **A speed limit of 30 m/s for 0.1 s.** At 282.27 s, in goal 7's recoveries, `speed_limit`
  carried `30.0`, and `0.3` again 0.1 s later; the robot stood at (17.65, 1.75) in the staff
  crossing. Clearing the local costmap resets its SpeedFilter: it subscribes to its info topic
  again and, until the info arrives, uses a base of 0 and a multiplier of 1, but keeps its old
  mask (`speed_filter.cpp`). On a cell of 30 that gives 30 x 1 + 0 = 30 m/s, which RPP takes as
  no limit. A robot driving at that moment could speed up for about 0.1 s inside the zone.
  Fixed in stage S6c by `speed_limit_guard`.
- **Local clears time out.** In the benchmark 3 of the 4 clears of the local costmap outlasted
  the 20 ms the tree waits (`default_server_timeout`), and 2 of 3 in the
  [forklift goal](../warehouse_navigation/README.md#a-goal-inside-a-zone) driven after it:
  resetting the filters creates subscriptions and a publisher again. The earlier stages' run logs hold 80 local clears and no
  timeout. The costmap still clears, but the tree counts the clear as failed: in goal 2 it went
  straight on to a 1.57 rad turn. Fixed in stage S6c: each clear of the trees waits 100 ms.

### Measured after the clear fixes (stage S6c)

Stage S6c put `speed_limit_guard` between the SpeedFilter and the controller and gave the trees'
costmap clears 100 ms instead of 20 ms; the
[`warehouse_navigation` README](../warehouse_navigation/README.md#what-a-clear-does-to-the-speed-limit)
has the cause and the drives that measured both. Goals 1-20 once more on 2026-12-06, set up as in
S6b, on a fresh launch, then `evaluate_navigation --allowed-failures 1`. Nothing else changed.

| Run | Goals | Goal time | Held command age p99.9 / max | Holds: in all, the longest | End error mean / max | Cores: Gazebo / `nav2_container` / `filter_container` / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|---|
| S6b | 20 of 20 | 616.3 s | 0.081 / 0.082 s | 0.7 s, 0.4 s | 0.055 / 0.119 m | 1.17 / 1.23 / 0.42 / 3.98 | 0.996 (0.966) |
| S6c | 20 of 20 | 597.3 s | 0.082 / 0.082 s | 1.0 s, 0.3 s | 0.057 / 0.126 m | 1.16 / 1.22 / 0.42 / 3.94 | 0.999 (0.984) |

`evaluate_navigation` printed `9 of 9 navigation checks pass`.

- **Keep-out:** no pose put the robot's outline over a zone; the nearest was 0.79 m from the
  packers' walkway, 1.03 m from dock 3's bar box. The centre stayed at least 0.43 m outside every
  planning core (goal 12, at the packers' walkway). No `Pose is in keepout zone`.
- **Speed:** the robot entered 6 of the 10 speed zones, 12 times in all, and in each the largest
  command and the largest ground-truth speed were the cap, 0.30 or 0.50 m/s. `speed_limit`
  carried 44 messages. No recovery ran, so no clear: the guard warned 0 times and the tree logged
  no timeout. The guard's process (in the tools group, 3 processes against 2 in S6b) did not show
  in the load: the group used 0.25 cores, as in S6b.
- **Goals 2 and 7:** no recovery this time, 48.1 s and 24.0 s (S6b: 59.7 s and 30.5 s, 3
  recoveries each). The back-and-forth did not come back, but its cause did not change; see the
  open point below.

**Open point: turning back and forth at the goal** (accepted in the goal-end stage, option (e):
[below](#measured-at-the-goal-end-goal-end-stage)). S6c only measured it. From the bags of the
three runs of goals 1-20 with the zones (S6b, S6b's check run and S6c), counted from the moment
the ground-truth centre first came within 0.20 m of the goal:

| Goal | Run | Speed at 0.20 m | Then until the goal ended | Turning in place | Turn reversals | Recoveries | End error |
|---|---|---|---|---|---|---|---|
| 2 | S6b | 0.32 m/s | 15.2 s | 13.8 s | 5 | 3 | 0.114 m |
| 2 | S6b check | 0.55 m/s | 3.3 s | 2.9 s | 1 | 0 | 0.084 m |
| 2 | S6c | 0.54 m/s | 3.2 s | 2.7 s | 1 | 0 | 0.085 m |
| 7 | S6b | 0.07 m/s | 11.7 s | 9.2 s | 2 | 3 | 0.118 m |
| 7 | S6b check | 0.08 m/s | 4.2 s | 2.9 s | 0 | 0 | 0.123 m |
| 7 | S6c | 0.08 m/s | 5.5 s | 4.1 s | 1 | 0 | 0.119 m |

In S5's run 2, before the zones, goal 2 took 3.1 s from there and goal 7 3.5 s, and goal 7 came in
at 0.65 m/s and stopped 0.043 m away. So it happened in 1 of 3 runs. A fourth run, S6c's
independent check, had it again at goal 7 (one recovery after "Failed to make progress", then
the goal succeeded in 28.2 s), so it is 2 of 4 runs with the zones. Goal 7 ends in the staff
crossing's margin and comes in at RPP's crawl under the 0.3 m/s limit in every run, stopping
0.12 m from the goal by ground truth, where AMCL's estimate is within the goal checker's 0.10 m
only just. Whether it then turns back and forth is chance. What Nav2 1.3.13 does there
(`nav2_rotation_shim_controller.cpp`): once AMCL puts the robot within 0.10 m, the Rotation Shim
turns it to the goal's heading (lines 173-200). Its position check holds once it has passed
(`position_goal_checker.cpp` lines 61-83), but every new path, once a second, resets it and marks
the path as new (`setPlan`, lines 393-399). If AMCL's estimate is just outside 0.10 m at that
moment, the shim turns the robot back to face the path, whose direction now points at the goal
behind it (lines 210-252); RPP creeps a few centimetres, and the turn to the heading starts
again. After 10 s without 0.5 m of progress the progress checker fails the
controller. Options, none tried:

- (a) The shim's `rotate_to_heading_once: true`: a new path to the same goal no longer counts as
  new (line 395), so the shim does not turn back to face it. Each new path still resets the
  position check (line 398), and what RPP then does with a goal point behind the robot is
  untested. It also changes how every replan on the way is followed, so it needs goals 1-20
  again.
- (b) A larger `xy_goal_tolerance`: the robot would stop sooner, further from the goal, which the
  cameras of Phase 7 may not allow.
- (c) A faster approach: RPP's `min_approach_linear_velocity` (0.05 m/s) or
  `approach_velocity_scaling_dist` (0.6 m), so the robot does not crawl into the goal. Phase 3a's
  tuned controller, so goals 1-50 again.
- (d) A tree that stops replanning near the goal, so the shim's check is not reset there.
- (e) Leave it: every goal still succeeded, goal 2 about 12 s and goal 7 about 7 s later than
  in the runs without the back-and-forth.

### Measured with the corner lidars (stage S7)

Stage S7 gave the robot its two corner lidars
([revision C](../warehouse_description/README.md#revisions)), and both costmaps and the
collision monitor read their scans
([`warehouse_navigation` README](../warehouse_navigation/README.md#three-scans-revision-c)).
Goals 1-20 ran three times on 2026-12-06, each on a fresh launch, set up as in S6b, then
`evaluate_navigation --allowed-failures 1`. The third run also recorded the three scans with a
second recorder, to see what each lidar saw at each stop. That recorder adds 0.09 cores, so the
load comparison uses the first two runs. No tuned value, field or limit changed.

| Run | Goals | Goal time | Held command age p99.9 / max | Holds: in all, the longest | End error mean / max | Cores: Gazebo / `nav2_container` / `filter_container` / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|---|
| S6b | 20 of 20 | 616.3 s | 0.081 / 0.082 s | 0.7 s, 0.4 s | 0.055 / 0.119 m | 1.17 / 1.23 / 0.42 / 3.98 | 0.996 (0.966) |
| S6b check | 20 of 20 | 605.1 s | 0.081 / 0.082 s | 1.0 s, 0.3 s | 0.065 / 0.123 m | 1.11 / 1.17 / 0.40 / 3.76 | 1.000 (0.994) |
| S6c | 20 of 20 | 597.3 s | 0.082 / 0.082 s | 1.0 s, 0.3 s | 0.057 / 0.126 m | 1.16 / 1.22 / 0.42 / 3.94 | 0.999 (0.984) |
| S6c check | 20 of 20 | 603.3 s | 0.081 / 0.082 s | 0.9 s, 0.4 s | 0.061 / 0.132 m | 1.13 / 1.18 / 0.40 / 3.80 | 1.000 (0.999) |
| S7 | 20 of 20 | 600.6 s | 0.082 / 0.082 s | 0.8 s, 0.4 s | 0.062 / 0.131 m | 1.31 / 1.27 / 0.41 / 4.15 | 1.000 (0.995) |
| S7 check | 20 of 20 | 602.8 s | 0.082 / 0.082 s | 2.3 s, 1.5 s | 0.064 / 0.129 m | 1.30 / 1.26 / 0.42 / 4.15 | 1.000 (0.997) |
| S7 with the scans | 20 of 20 | 613.3 s | 0.082 / 0.083 s | 1.2 s, 0.5 s | 0.065 / 0.142 m | 1.32 / 1.25 / 0.41 / 4.27 | 0.999 (0.993) |

`evaluate_navigation` printed `9 of 9 navigation checks pass` for each S7 run.

- **Zones as before:** no pose put the outline over a keep-out zone. The nearest it came was
  0.80-0.84 m from the packers' walkway and 1.00-1.08 m from dock 3's bar box. The robot entered
  6 of the 10 speed zones, 12 times, and never went over a cap. No `Pose is in keepout zone`.
- **Stops where they were before:** the collision monitor stopped the robot for an obstacle 5,
  4 and 4 times, on goals 12, 14, 16 and 19. Each goal's first stop came within 0.1 m of where
  the runs before S7 stopped on that goal: (-0.4, -1.1) on goal 12, (10.4, 2.1) on goal 14
  (since S6c), (15.0, 16.8) on goal 16 and (-0.4, 2.5) on goal 19. The check runs of S6b and S6c
  also stopped on goal 10, at (8.3, 9.3). On goal 16 the first run stopped a second time,
  0.14 s after the first stop there had ended and 0.06 m further on, as S6c did on goal 14 and
  S6b's check run on goal 10. No stop was for an invalid source, so no scan was ever older than
  0.5 s. In the run with the scans, at each stop the puck's nearest point and the front-left
  lidar's lay within 0.01 m of each other, 0.58-0.68 m from the outline. So it was one object,
  standing in both planes, and the puck alone saw it as well. Those stops lasted 0.2-0.5 s. The
  check run's 1.5 s on goal 14 is the longest stop at that place (0.04-0.46 s in the four other
  runs that stopped there); the robot stood, then drove on. That run recorded no scans, so which
  lidar's points held it there is not known.
- **No self-hits while driving:** in the run with the scans, 6,498 scans of each lidar over
  316.5 m held no point within the outline + 0.01 m. The nearest point any lidar saw lay 0.20 m
  from the outline.
- **Goals 2 and 7:** in the first two runs neither needed a recovery, as in S6c: from 0.20 m out
  they ended after 3.2-3.3 s and 4.1-4.5 s. In the run with the scans goal 2 turned back and
  forth at the goal: it came in at 0.05 m/s, then took 16.5 s, 15.1 s of it turning in place,
  with one `Failed to make progress` and one recovery (61.3 s in all, end error 0.116 m), as in
  S6b's first run. In its last 25 s no lidar saw anything within 1.39 m of the outline, so no
  obstacle slowed RPP there. It is the open point
  [above](#measured-after-the-clear-fixes-stage-s6c), now in 3 of the 7 runs with the zones.
  The recovery's clear came just before the only `Control loop missed its desired rate` of the
  seven runs: one control cycle at 16.4 Hz instead of 20 Hz. By Nav2 1.3.13's code the two new
  sources add next to nothing to a clear: a reset clears the layer's maps and its sources'
  last-update times and subscribes to nothing again (`ObstacleLayer::reset()`,
  `obstacle_layer.cpp` 778-784). S7 did not time the clears. That run also carried the second
  recorder.
- **Load:** the first two runs used 4.15 cores each, against 3.76-3.98 in the four runs of S6b
  and S6c (mean 3.87): 0.28 more. Gazebo used 0.16 more (1.30-1.31 against a mean of 1.14), to
  render two more lidars. `nav2_container` used 0.07 more (1.26-1.27 against 1.20): its two voxel
  layers and the monitor now take 60 more scans a second. The bridges used 0.02 more (0.30-0.31
  against 0.29). The whole laptop: 4.30-4.37 cores against 3.93-4.53. The plan expected
  0.1-0.3 cores per robot, and goes back toward one rear lidar if S7 measures more than about
  0.3 (decision P3-D18): this is under it, but close. The RTF stayed at 1.000.
- **AMCL** did as before on three survey drives
  ([`warehouse_navigation` README](../warehouse_navigation/README.md#three-scans-revision-c)).

### Measured with the safety fields (stage S8a)

Stage S8a left every field as it was but `rotate`, whose corners moved from 0.484 to 0.485 m
([`warehouse_navigation` README](../warehouse_navigation/README.md#the-safety-fields)). Goals
1-20 ran on 2026-12-06 on a fresh launch, set up as in S7's first two runs, then
`evaluate_navigation --allowed-failures 1`. Other work shared the laptop during the run, so it
was repeated once on a fresh launch, and a burst of other work met the repeat too (Load, below).
Both passed every check. No tuned value or limit changed.

| Run | Goals | Goal time | Held command age p99.9 / max | Holds: in all, the longest | End error mean / max | Cores: Gazebo / `nav2_container` / `filter_container` / run | RTF (worst 10 s) |
|---|---|---|---|---|---|---|---|
| S7 | 20 of 20 | 600.6 s | 0.082 / 0.082 s | 0.8 s, 0.4 s | 0.062 / 0.131 m | 1.31 / 1.27 / 0.41 / 4.15 | 1.000 (0.995) |
| S7 check | 20 of 20 | 602.8 s | 0.082 / 0.082 s | 2.3 s, 1.5 s | 0.064 / 0.129 m | 1.30 / 1.26 / 0.42 / 4.15 | 1.000 (0.997) |
| S8a | 20 of 20 | 604.3 s | 0.082 / 0.085 s | 1.0 s, 0.4 s | 0.069 / 0.139 m | 1.37 / 1.32 / 0.44 / 4.34 | 0.998 (0.991) |
| S8a repeat | 20 of 20 | 598.5 s | 0.082 / 0.083 s | 1.3 s, 0.4 s | 0.056 / 0.114 m | 1.38 / 1.33 / 0.45 / 4.40 | 0.992 (0.734) |

`evaluate_navigation` printed `9 of 9 navigation checks pass` for both S8a runs.

- **Zones as before:** no pose put the outline over a keep-out zone. The nearest it came was
  0.81-0.87 m from the packers' walkway and 1.02-1.05 m from dock 3's bar box. The robot entered
  6 of the 10 speed zones, 12 times, and never went over a cap.
- **Stops where they were before:** the collision monitor stopped the robot for an obstacle 4
  and 5 times, each time for a command of the `fast` band (0.52-0.86 m/s), never for an invalid
  source and never while it turned in place. Listed from each run's bag (the state messages,
  ground truth, and the command on `cmd_vel_mux` with the band it selects):

  | Goal | Where: S8a; S8a repeat | Where the runs before S8a stopped |
  |---|---|---|
  | 10 | -; (8.27, 9.30) | (8.3, 9.3), the check runs of S6b and S6c |
  | 12 | (-0.44, -1.13); (-0.47, -1.14) | (-0.4, -1.1) |
  | 14 | (10.33, 2.12); (10.37, 2.14) | (10.4, 2.1) |
  | 16 | (14.96, 16.74); (15.00, 16.75) | (15.0, 16.8) |
  | 19 | (-0.41, 2.47); (-0.44, 2.46) | (-0.4, 2.5) |

  Each lies within 0.1 m of a stop on the same goal before S8a. They lasted 0.10-0.46 s, and
  the robot drove on each time. `fast` is as it was, so these are the stops of the runs before.
- **Goals 2 and 7:** in the repeat neither needed a recovery: goal 2 came within 0.20 m at
  0.68 m/s and ended 3.3 s later. In the first run goal 2 came in at 0.05 m/s, then took 9.9 s,
  8.7 s of it turning in place with 3 reversals, one `Failed to make progress` and one recovery
  (55.6 s in all, end error 0.139 m); the run's only `Control loop missed its desired rate` came
  then too. The monitor held no command during that goal. It is the open point
  [above](#measured-after-the-clear-fixes-stage-s6c), now in 4 of the 9 runs with the zones.
- **Load:** 4.34 and 4.40 cores, against 4.15 in S7's two runs, but other work used the laptop
  too. In the first run the rest of the machine averaged 0.50 cores (0.11-0.18 in S7's runs),
  from 1.5 min into the run to its end. In the repeat it averaged 0.41, with a burst of up to
  5.4 cores and 2.4 GB for 3 minutes, in which the RTF fell to 0.645 over 2 s. Counted only over
  the samples in which the rest of the machine used under 0.15 cores (172 and 185 of 313 and
  312), the run used 4.10 and 4.17 cores, against 4.10 and 4.14 for S7's two runs counted the
  same way. So the fields cost nothing that shows: the other work slows the run's processes
  (Gazebo, `nav2_container` and `filter_container` each used 4-8 % more, `filter_container`
  too, which S8a did not touch). The repeat also ran hotter: package 92 °C on average, clocks
  2.9 and 2.2 GHz against 3.0-3.1 and 2.3-2.4.

### Measured at the goal end (goal-end stage)

The goal-end stage (2026-12-06) tried option (a) against the turning back and forth at the goal,
the open point [above](#measured-after-the-clear-fixes-stage-s6c): the Rotation Shim's
`rotate_to_heading_once: true`. Why the shim does it, and what the setting changes, with Nav2's
source lines, is in the
[`warehouse_navigation` README](../warehouse_navigation/README.md#the-shim-checks-every-new-path-goal-end-stage).
The same stage widened `catch_all`'s band to every command
([The safety fields](../warehouse_navigation/README.md#the-safety-fields)); Nav2's commands never
reach that band, so it does not show in these runs. Everything ran headless at 1 ms, under the
performance profile, each run on a fresh launch.

**How an episode is counted**, fixed before the runs with the setting and used for every bag:
from the moment the ground-truth centre first comes within 0.20 m of the goal until the goal's
first final status, either the controller failed (`controller_server`'s `[follow_path]
[ActionServer] Aborting handle.`, each time here after the progress checker's `Failed to make
progress`; that is what starts the tree's recovery), or the robot reversed its turn in place 2 or
more times. Turning in place is ground-truth speed under 0.05 m/s with the yaw rate over
0.1 rad/s, and a reversal is a change of the yaw rate's sign between two such samples, as S7
counted. Nav2's own recovery count is not used: it also counts each costmap clear.

**Before.** The 10 runs of goals 1-20 with the zones, from their bags (S8a check is S8a's
independent check run). Speed at 0.20 m, then the time until the goal ended:

| Run | Goal 2 | Goal 7 |
|---|---|---|
| S6b | 0.36 m/s, 15.2 s, 4 reversals, 1 failure: **episode** | 0.07 m/s, 11.7 s, 2 reversals, 1 failure: **episode** |
| S6b check | 0.59 m/s, 3.3 s | 0.08 m/s, 4.2 s |
| S6c | 0.58 m/s, 3.2 s | 0.08 m/s, 5.5 s, 1 reversal |
| S6c check | 0.63 m/s, 3.2 s | 0.09 m/s, 10.1 s, 2 reversals, 1 failure: **episode** |
| S7 | 0.71 m/s, 3.4 s | 0.07 m/s, 4.1 s |
| S7 check | 0.62 m/s, 3.3 s | 0.08 m/s, 4.5 s |
| S7 with the scans | 0.05 m/s, 16.5 s, 6 reversals, 1 failure: **episode** | 0.07 m/s, 4.2 s |
| S8a | 0.05 m/s, 9.9 s, 3 reversals, 1 failure: **episode** | 0.07 m/s, 3.9 s |
| S8a repeat | 0.68 m/s, 3.3 s | 0.09 m/s, 4.6 s |
| S8a check | 0.63 m/s, 3.1 s | 0.09 m/s, 7.1 s, 2 reversals: **episode** |

6 episodes in 5 of the 10 runs, none at another goal. Goal 2 had one each time it came in slowly
(3 of 3) and never when it came in at 0.58-0.71 m/s (0 of 7). To meet goals 2 and 7 more often, a
targeted run drove goals 6 and 7 alternately 8 times each, then goals 1 and 2 alternately 6 times
each (28 goals from a `--goal-set` file). Before the change, 28 of 28 succeeded with 3 episodes:
goal 7 in 1 of 8 (0.10 m/s, then 11.5 s, 2 reversals, 1 failure), goal 2 in 1 of 6 (its only slow
approach, 0.04 m/s, then 10.2 s, 5 reversals, 1 failure), and goal 6, which comes in slowly from
goal 7's side, in 1 of 8 (0.11 m/s, then 9.0 s, 2 reversals, 1 failure). Goal 1: 0 of 6.

**With `rotate_to_heading_once: true`**, goals 1-20 in four runs (two of them void, below) and the
targeted run once, each on a fresh launch, against the runs before it with the same robot
(revision C, since S7). The failures are the progress checker's `Failed to make progress`; the
STOPs are the collision monitor's:

| Run | Episodes | Goal time | Held command age p99.9 / max | End error mean / max | Yaw error mean / max | Failures | STOPs | RTF (worst 10 s) | Cores |
|---|---|---|---|---|---|---|---|---|---|
| Before: S7 | 0 | 600.6 s | 0.082 / 0.082 s | 0.062 / 0.131 m | 0.027 / 0.069 rad | 0 | 5 | 1.000 (0.995) | 4.15 |
| S7 check | 0 | 602.8 s | 0.082 / 0.082 s | 0.064 / 0.129 m | 0.027 / 0.063 rad | 0 | 4 | 1.000 (0.997) | 4.15 |
| S7 with the scans | 1 | 613.3 s | 0.082 / 0.083 s | 0.065 / 0.142 m | 0.029 / 0.062 rad | 1 | 4 | 0.999 (0.993) | 4.27 |
| S8a | 1 | 604.3 s | 0.082 / 0.085 s | 0.069 / 0.139 m | 0.031 / 0.060 rad | 1 | 4 | 0.998 (0.991) | 4.34 |
| S8a repeat | 0 | 598.5 s | 0.082 / 0.083 s | 0.056 / 0.114 m | 0.031 / 0.073 rad | 0 | 5 | 0.992 (0.734) | 4.40 |
| S8a check | 1 | 600.5 s | 0.082 / 0.082 s | 0.059 / 0.131 m | 0.033 / 0.058 rad | 0 | 4 | 1.000 (0.994) | 4.31 |
| **With the setting: run 1** | 0 | 603.4 s | 0.082 / 0.083 s | 0.065 / 0.148 m | 0.029 / 0.077 rad | 0 | 4 | 0.998 (0.974) | 4.45 |
| **Run 2** | 0 | 599.3 s | 0.082 / 0.082 s | 0.052 / 0.113 m | 0.029 / 0.069 rad | 0 | 3 | 0.999 (0.994) | 4.33 |
| Run 3, void | 0 | 603.0 s | 0.082 / 0.091 s | 0.059 / 0.141 m | 0.034 / 0.090 rad | 0 | 4 | 0.995 (0.937) | 4.54 |
| Run 3 again, void | 0 | 607.2 s | 0.091 / 0.179 s | 0.065 / 0.120 m | 0.032 / 0.055 rad | 0 | 4 | 0.996 (0.919) | 4.39 |
| Targeted, before | 3 | 926.6 s | 0.082 / 0.083 s | 0.098 / 0.142 m | 0.030 / 0.061 rad | 3 | 0 | 0.997 (0.978) | 4.33 |
| **Targeted, with the setting** | 3 | 951.9 s | 0.082 / 0.083 s | 0.096 / 0.146 m | 0.029 / 0.065 rad | 3 | 0 | 0.997 (0.965) | 4.59 |

In every run every goal succeeded, and there was no keepout entry, no command or speed over a
zone's cap and no `Velocity is not covered`. Runs 1 and 2 and the targeted runs passed 9 of 9
checks, with no held command older than 0.15 s. Two runs are void, because other work on the
laptop slowed the simulation:

- Run 3: from 12:34:40 to 12:35:50 other work used 1.8-4.8 cores, the clock fell to
  1.75-1.97 GHz, and the RTF fell to 0.937 over 10 s. It was run again on a fresh launch.
- Run 3 again: at 13:00:28 other work used 3.6 cores for a few seconds (RTF 0.800 over 2 s,
  0.919 over 10 s), during goal 7. The held command age reached 0.164-0.179 s three times, past
  the base's 0.15 s timeout, the base braked once, and two checks failed (7 of 9). A void run is
  repeated once, so it was not run a fourth time.

Neither void run had an episode; the numbers below come from runs 1 and 2 and the targeted run.

- **Goals 1-20:** no episode in runs 1 and 2. Goal 2 came in fast each time (0.52 and 0.66 m/s,
  in the void runs 0.69 and 0.55), so these runs did not meet its slow case. Goal 7 came in at
  0.10 m/s and ended 9.7 and 4.2 s later: in run 1, 6.8 s of it turning in place with one
  reversal, one short of an episode.
- **Targeted run:** 3 episodes, as many as before: goal 7 in 1 of 8 (in at 0.06 m/s, then 20.2 s,
  3 reversals, 1 failure), goal 6 in 2 of 8 (11.4 and 11.1 s, 2 reversals and 1 failure each),
  goal 2 in 0 of 6 and goal 1 in 0 of 6. By ground truth, in each episode the shim's turn to the
  goal's heading and RPP's arc back towards the goal point took turns until the progress checker
  failed. At goal 7 the robot had stopped 0.162 m from the goal, and after the failure RPP drove
  a forward loop out to 0.744 m from the goal and back. Goal 2's slowest approach (0.21 m/s)
  took 14.6 s without an episode, because it looped instead: the robot stopped 0.187 m from the
  goal, turned to the goal's heading, which left the goal behind it, and RPP drove it forward out
  to 0.654 m from the goal and back (10 s, at up to 0.25 m/s); moving that far kept the progress
  checker content. Two of the three episodes (goal 6) came while the rest of the laptop used under
  0.4 cores, at an RTF of 0.998-1.000, so they are not an effect of load. The run took 25.3 s
  longer than before (951.9 against 926.6 s): its three episodes and goal 2's loop took 57.3 s
  from 0.20 m, against 30.7 s for the three episodes before.
- **Load and heat:** runs 1 and 2 and the targeted run used 4.33-4.59 cores, against 4.15-4.40
  before, with the package at about 95 °C on average (98 °C at most). The setting itself only
  compares two poses per new path.

**What else it changes.** With the setting, a path to the same goal that points away from the
robot goes to RPP, which never turns in place here. To see that, a run sent the robot from its
spawn to `pick_4_07` and back, 4 times with the setting true and 4 times false (set on the running
controller server between goals; the shim reads it at once). Each time, once the robot drove at
0.9 m/s, teleop turned it in place on `cmd_vel_teleop` (1.0 rad/s for 3.2 s, about 180°), and
twist_mux handed back to Nav2 0.5 s after the last teleop command:

| Setting | Nav2's first command after the handback | Until the robot faced the goal again (45°) | Distance to the goal grew | Goal, after the handback |
|---|---|---|---|---|
| `true` (4 trials) | 0.52-0.55 m/s forward, 0.40 rad/s | 3.1-3.7 s, driving a forward loop of 0.72-1.01 m at up to 0.25-0.41 m/s, as far as 0.54-0.79 m from where teleop left it | 0.36-0.62 m | succeeded, 44.1-51.2 s |
| `false` (4 trials) | 0 m/s, 0.87-1.00 rad/s: the shim turns in place | 2.8-2.9 s, turning in place, 0.00 m from where teleop left it | 0.00 m | succeeded, 44.9-50.0 s |

**Decision: (e), the turning back and forth at the goal is accepted.** Option (a) did not give 0
episodes in every run: the targeted run had 3, as many as without it, because each new path still
resets the shim's check of the goal's position whatever the setting (line 398, with no parameter
for it). And it made Nav2 drive forward loops where the shim turned the robot in place before
(table above). The setting stays false, Nav2's default. Options (b) and (c) were not tried (they
loosen the goal tolerance or retune Phase 3a's controller), and (d) has no clean form in Nav2 1.3.13
([`warehouse_navigation` README](../warehouse_navigation/README.md#the-shim-checks-every-new-path-goal-end-stage)).
What accepting it costs, from the 10 runs before: in 5 of them goal 2 or goal 7 (both, in S6b)
took 3-13 s longer from 0.20 m than the median of the same goal's other ends (3.3 s for goal 2,
4.2 s for goal 7), and 5 of the 6 episodes had one progress-checker failure, followed by the
tree's clear of the local costmap. Every goal still succeeded, and the end error stayed within the
goal checker's tolerance as AMCL sees it: 0.092-0.139 m by ground truth in the episodes, against
0.069-0.142 m at the other goal-2 and goal-7 ends.

**The final configuration**, the setting false again and `catch_all` with no bounds, goals 1-20
on a fresh launch: every goal succeeded and 9 of 9 checks passed, in 600.7 s. No episode: goal 2
came in at 0.61 m/s and goal 7 at 0.09 m/s, and they ended 3.2 and 4.2 s later. Held command age
p99.9 0.082 s, max 0.083 s; end error 0.061 / 0.133 m and 0.030 / 0.059 rad (mean / max); no
failure; 4 STOPs, at goals 12, 14, 16 and 19, where the runs before stopped; no keepout entry, no
command or speed over a cap, no `Velocity is not covered`; RTF 1.000 (0.998 over the worst 10 s).
The rest of the laptop used 0.10 cores on average and never 1.0, and the run used 4.14 cores, as
S7's two runs did (4.15). The package averaged 89 °C and the P-cores 3.08 GHz, against about
95 °C and 2.44-2.77 GHz in the runs with the setting; since the setting adds only a pose
comparison, their 4.33-4.59 cores most likely came with the heat.

### Measured with the STOPs explained (stage S8b)

Stage S8b changed no field, no EKF value and no tuned value. It added the box scenarios
([below](#safety-scenarios)), `--with-scans` for all three lidars, and the STOP explanation of
`evaluate_navigation` ([above](#evaluate_navigation)). Two benchmark runs went with the scans on
2026-12-12, each on a fresh launch, headless at the world's 1 ms step, under the performance
profile, the robot at its spawn and no test body in the world, then `evaluate_navigation
--allowed-failures 1`. Goals 1-20, to explain the short STOPs that came back in every run since
S7, and goals 21-40 (plan S8b), which had last run in Phase 3a's acceptance runs: never with the
zones, the corner lidars or the S8a fields.

| Run | Goals | Goal time | Held command age p99.9 / max | End error mean / max | Progress failures | STOPs | RTF (worst 10 s) | Cores: the run / the rest of the laptop | Bag |
|---|---|---|---|---|---|---|---|---|---|
| Goals 1-20 | 20 of 20 | 597.6 s | 0.082 / 0.083 s | 0.068 / 0.146 m | 0 | 3 | 0.997 (0.951) | 4.49 / 0.45 | 186 MB |
| Goals 21-40, void | 7, then stopped in goal 28 | - | - | - | 2 | 1, and 1 `invalid source` | 0.868 (0.486) | - | 59 MB |
| Goals 21-40, repeat | 20 of 20 | 520.0 s | 0.082 / 0.095 s | 0.066 / 0.124 m | 3 | 1 | 0.981 (0.826) | 4.87 / 0.94 | 155 MB |

Both whole runs printed `9 of 9 navigation checks pass`: every goal succeeded, no keepout entry
(the outline came no nearer to one than 0.83 m and 0.61 m), no speed over a zone's cap, no
`Velocity is not covered`, no base timeout while moving. The monitor's delay: median 20 ms and p99
31 ms in both, over 12098 and 10705 commands. Goals 1-20 stayed within the 10-40 ms plan §3.4
expects (at most 38 ms); the repeat had 2 commands over it, 52 and 44 ms, the 44 ms one while the
rest of the laptop used 0.12 cores, so not only the load.

- **The laptop was not quiet.** Other work, a web browser, used it during these runs. In the
  first run of goals 21-40 it took up to 10.6 cores and 3 GB of memory from 15:16:38 on. The RTF
  fell to 0.260 over 2 s, a scan came late (the STOP for `invalid source`, at goal 28), and the
  base ignored 26 commands as too old and braked once. That run is void: it was stopped in goal
  28 and run again once, on a fresh launch, after a quiet minute. The repeat met bursts too: the
  rest of the laptop averaged 0.94 cores (0.45 in goals 1-20, 0.10 in the goal-end stage's last
  run) and reached 4.8, and the RTF fell to 0.826 over the worst 10 s. It still passed every
  check, with no held command older than 0.1 s, so it counts, as S8a's repeat did. Load can only
  add STOPs and failures, so its one STOP and 20 of 20 goals are, if anything, on the safe side.
  In goals 1-20 a burst came during goal 20, after the last STOP.
- **The progress failures** were all the turning back and forth at the goal, accepted in the
  goal-end stage ([above](#measured-at-the-goal-end-goal-end-stage)). In the repeat, goal 26 came
  in at 0.08 m/s and ended 23.1 s later, 20.2 s of it turning in place with 6 reversals and 2
  failures, during a burst; goal 31 came in at 0.09 m/s and ended 11.6 s later, with 3 reversals
  and 1 failure. The void run had the same at goals 21 and 26. Every one of those goals
  succeeded.
- **Goals 21-40 against plan S8b:** 20 of 20 goals (at least 19 needed) and 1 STOP with no test
  body present (at most 2), explained below.

**The STOPs, explained.** Every STOP of the two whole runs and of S7's run with the scans (its
scans of all three lidars went to a second bag, recorded next to the run), as `evaluate_navigation`
prints them. The points are those of each lidar's newest scan inside the field, at the pose of the
STOP; "needs ahead" is how far the command's own sweep, plus the 5 cm, reaches ahead:

| Run | Goal | At [s] | For [s] | Where: x, y, heading | Command: v [m/s], ω [rad/s] | Needs ahead | Points: puck, fl, rr | Their x [m] | On |
|---|---|---|---|---|---|---|---|---|---|
| S7 | 12 | 455.55 | 0.26 | -0.40, -1.05, -160.6° | 0.745, +0.178 | 0.75 m | 11, 6, 5 | 0.96-1.00 | `wall_west` |
| S7 | 14 | 493.84 | 0.46 | 10.34, 2.13, 79.7° | 0.518, -0.400 | 0.62 m | 8, 10, 0 | 0.96-1.00 | `guard_G_south_s` |
| S7 | 16 | 552.94 | 0.36 | 15.01, 16.75, 101.0° | 0.850, +0.194 | 0.83 m | 17, 20, 0 | 0.95-1.00 | `pilaster_north_3` |
| S7 | 19 | 625.69 | 0.20 | -0.44, 2.46, 167.1° | 0.666, -0.111 | 0.69 m | 19, 23, 0 | 0.96-1.00 | `wall_west` |
| Goals 1-20 | 12 | 458.02 | 0.06 | -0.47, -1.12, -174.3° | 0.550, -0.100 | 0.61 m | 28, 26, 15 | 0.97-1.00 | `wall_west` |
| Goals 1-20 | 16 | 553.85 | 0.36 | 15.02, 16.73, 97.3° | 0.850, +0.169 | 0.83 m | 8, 7, 0 | 0.98-1.00 | `pilaster_north_3` |
| Goals 1-20 | 19 | 626.41 | 0.10 | -0.45, 2.50, 171.9° | 0.600, -0.034 | 0.64 m | 9, 11, 0 | 0.97-1.00 | `wall_west` |
| Goals 21-40 | 40 | 581.88 | 0.10 | 16.60, 16.92, 102.2° | 0.600, -0.123 | 0.65 m | 7, 6, 4 | 0.98-1.00 | `wall_north` |

- **All eight are nuisance stops.** Each command was in band `fast` (0.52-0.85 m/s), and every
  point lay at the far end of its field, 0.95-1.00 m ahead of `base_footprint`, 0.63-0.68 m past
  the outline, on a wall, a pilaster or a rack's end guard about 1 m ahead, where the path turns
  along it or passes its end. None lay within what the command itself needed (0.61-0.83 m
  ahead). The `fast` field is as long as
  the band's fastest command needs, 1.0 m/s while turning at 1.0 rad/s, and Nav2 drove these
  stretches slower and straighter. Each STOP lasted 0.06-0.46 s, and the robot drove on.
- **Goals 12, 14, 16 and 19** stop in most runs since S7 because their paths meet the same
  solids at the same speed: goals 12 and 19 head west at x -0.4 to -0.5, about 1 m before the
  west wall, where the path turns along it; goal 16 heads north with pilaster 3 of the north wall
  1 m ahead; goal 14 passes the south end guard of rack G. Goal 14 did not stop in S8b's run. The
  void run's STOP at goal 27 was of the same kind (14 points at x 0.93-1.00 on shelf H's south
  end, 0.50 m/s, ω -0.40).
- **What would change them** (checked offline against these points, not run): a band for
  0.50-0.75 m/s, sized as `safety_fields` sizes the bands, would reach 0.81 m ahead and 0.49 m to
  each side, and would have had none of the points of 6 of the 8 STOPs (all but goal 16's, at
  0.85 m/s). The plan's split by |ω| ≤ 0.2 (§3.4), sized the same way, would reach 0.97 m ahead
  and 0.34 m to each side for straight driving (the plan estimates 0.31-0.33 m), and would have
  had fewer than 4 points in 7 of the 8 (all but S7's goal 14, at ω -0.40). Plan §3.4 makes such
  a split the tuning step only if these stops cost goals, and they cost none, so the fields stay
  as they are. The
  [`warehouse_navigation` README](../warehouse_navigation/README.md#the-safety-fields) lists the
  options. Stage S8c then tried the split by |ω| on the robot, and it changed no count
  ([below](#trial-a-straight-band-stage-s8c)).

### Trial: a straight band (stage S8c)

On 2026-12-12 stage S8c tried option (c) of the
[`warehouse_navigation` README](../warehouse_navigation/README.md#option-c-tried-and-measured-stage-s8c):
a seventh band, `straight`, for 0.50-1.00 m/s turning at most 0.2 rad/s, tried after `aisle` and
before `fast`, its field 0.97 m ahead and 0.34 m to each side. It was safe, but it did not reduce
the STOPs, so it was taken back. **The shipped fields are S8b's six bands, so S8b's tables (above
and in [Safety scenarios](#safety-scenarios)) remain the reference.** The numbers below are a
record of the trial only.

Safety, on fresh launches (headless, 1 ms step, the performance profile, the robot at x 16, y 6):

- `stopping`: 65 of 65 checks, 16 of 16 cases. The four 1.0 m/s drives selected `straight`. The
  first zero came 10-54 ms after the box entered the field, and the robot stood 0.257-0.306 m
  from the box (S8b in `fast`: -6 to +54 ms, 0.296-0.356 m). The field ends 0.03 m nearer, so
  the robot stands about that much nearer.
- `dropped_box --runs 2`: 57 of 57 checks, 16 of 16 cases. The eight inside cases reacted in
  35-155 ms (S8b: 67-142 ms) and stood 0.142-0.245 m from the box; the least gap at any time was
  0.102 m, after the stop. No contact in any case.
- `turn_in_place` 65 of 65 (STOP 11-32 ms after the first command), `coverage` 17 of 17, H10
  passed on two launches. In every scenario bag, and in a check that sent 14 commands on
  `cmd_vel_teleop`, the monitor published 6884 fields, each the field of the band that holds the
  newest command: 0 mismatches.
- A second check on its own launch gave the same picture: `stopping` 16 of 16 (1.0 m/s: -7 to
  +55 ms, gaps 0.256-0.326 m), `dropped_box --runs 2` 16 of 16 (inside 65-134 ms, least gap
  0.100 m, no contact).

The goal runs, with the scans, then `evaluate_navigation --allowed-failures 1`. Each S8c run
reached 20 of 20 goals and printed `9 of 9 navigation checks pass`:

| Runs | Goals | STOPs per run | Where, and the band |
|---|---|---|---|
| S7 to S8b, ten runs | 1-20 | 3-5 | goals 12, 14, 16 and 19, all in `fast` |
| S8b, repeat | 21-40 | 1 | goal 40, in `fast` |
| S8c, run 1 | 1-20 | 4 | goals 12, 16, 19 in `straight`; goal 14 in `fast` |
| S8c, run 2 | 1-20 | 3 | goals 16, 19 in `straight`; goal 14 in `fast` |
| S8c | 21-40 | 0 | - |
| S8c, second check | 1-20 | 4 | goals 12, 16, 19 in `straight`; goal 16 again in `aisle` (0.35 m/s) |

All 11 S8c STOPs were nuisance stops: no point lay within what the command needed. In
`straight` the points lay 0.91-0.97 m ahead, the new field's far end, on the same west wall and
pilaster 3 as before. One run of goals 21-40 with no STOP cannot show that the split removed
goal 40's. Why the split could not help is in the
[`warehouse_navigation` README](../warehouse_navigation/README.md#option-c-tried-and-measured-stage-s8c).
The trial's outputs are kept outside the repository, with the change itself as a patch.

### Phase 3b acceptance runs (stage S9)

Stage S9 judged Phase 3b against its acceptance (plan section 1) on 2026-12-12, with nothing
changed but two tools: `safety_scenarios --all` and the zone layers of `map_timelapse --nav`.
The benchmark ran on a fresh launch (`navigation:=true`, headless, the world file's 1 ms step),
with the robot at its spawn, the performance power profile, on mains and no other simulation on
the laptop. `nav_benchmark --goals 50 --with-scans` drove all 50 goals of the frozen set with the
zones, the corner lidars and S8b's six safety fields, all for the first time on goals 41-50.
Then `evaluate_navigation` judged the bag with its default share (48 of 50 goals), and
`evaluate_localization` measured AMCL on the same bag.

| Run | Goals reached | STOPs (all nuisance) | Progress failures | Held command age p99.9 / max | Base timeouts while moving | RTF mean (worst 10 s) | Cores: Gazebo / `nav2_container` / run / rest of the laptop | AMCL error mean / P95 / max | CPU package | Bag |
|---|---|---|---|---|---|---|---|---|---|---|
| S9 | 50 of 50 | 6, for 0.04-0.40 s | 2, at the goal end | 0.082 / 0.086 s | 0 | 0.998 (0.946) | 1.38 / 1.36 / 4.43 / 0.29 | 0.027 / 0.053 / 0.084 m | 91 °C mean, 95 °C max | 423 MB |
| S9 check, quiet laptop | 50 of 50 | 7, for 0.04-0.60 s | 1, at goal 7 | 0.082 / 0.083 s | 0 | 0.998 (0.900) | 1.39 / 1.37 / 4.46 / 0.27 | 0.027 / 0.054 / 0.086 m | 97 °C max | 423 MB |

The run printed `9 of 9 navigation checks pass`. Against the acceptance:

- **Goals:** 50 of 50 succeeded (48 needed), in 1427.3 s of goal time and 698.9 m of driving.
  By ground truth the robot stopped 0.061 m from its goals on average, at most 0.129 m.
- **Zones:** no keepout entry. The robot's outline came no nearer than 0.61 m to the forklift
  area, 0.79 m to a dock bar's box and 0.81 m to the packer walkway. The robot entered nine of
  the ten speed zones (not aisle 3's south segment), 35 times, and never went over a cap: at most
  0.30 m/s in the staff crossing and the packing area and 0.50 m/s in the aisles, by command and
  by ground truth. `speed_limit` carried 111 messages for those 35 entries.
- **Commands:** the held command age was 0.070 s median, 0.082 s at p99.9 and 0.086 s at most,
  over 28793 moving commands (limits 0.12 s and 0.15 s). No `Velocity command timed out` while
  the base held a moving command. The monitor's delay: median 20 ms, p99 31 ms, at most 35 ms.
- **Load:** RTF 0.998 on average, 0.946 over the worst 10 s (limit 0.95 on average). The run
  cost 4.43 cores. The rest of the laptop used 0.29 cores on average, but at 19:33, during goals
  35 and 36, other programs on the laptop took 1.6-2.4 cores for about 35 s and 4.94 cores in
  one 2 s sample, when the RTF fell to 0.762. No check felt it: the largest held command age then
  was 0.083 s, no STOP and no progress failure came in that minute, so the run counts, as
  3a-runs' run 3 did. MemAvailable stayed above 6.6 GiB.

**A second run to check it.** A load burst hit the first run, so the benchmark ran once more,
the same way, on a fresh launch at 22:22 the same day, when the rest of the laptop used 0.27 cores
on average (18 of 742 samples above 1.5 cores). It printed `9 of 9 navigation checks pass`: 50 of
50 goals in 1431.3 s and 699.2 m, end error 0.069 m on average and 0.143 m at most, 0 keepout
entries (nearest 0.62 m, the forklift area), all ten speed zones entered and none over its cap,
held command age 0.082 s at p99.9 and 0.083 s at most, no base timeout while moving. Its seven
STOPs were all nuisance stops of `fast`, at goals 12, 14, 16, 19, 30, 40 and 48 (1.9 s in all).
AMCL reached 0.086 m at most and no pose reached 0.10 m. Two earlier repeats on the same evening
do not count: other programs took up to 9 cores, and the held command age rose to 0.27 and
1.12 s. That is what the run rule's void case is for.

**The STOPs, explained.** Six, every one of them in band `fast`, and every one a nuisance stop:
no point lay within what the command itself needed.

| Goal | At [s] | For [s] | Where: x, y, heading | Command: v [m/s], ω [rad/s] | Needs ahead | Points: puck, fl, rr | Their x [m] | On |
|---|---|---|---|---|---|---|---|---|
| 12 | 459.49 | 0.14 | -0.46, -1.13, -170.2° | 0.635, -0.079 | 0.67 m | 24, 23, 16 | 0.95-1.00 | `wall_west` |
| 14 | 497.12 | 0.40 | 10.34, 2.11, 76.1° | 0.627, -0.400 | 0.68 m | 6, 5, 0 | 0.97-1.00 | `guard_G_south_s` |
| 16 | 554.05 | 0.40 | 14.95, 16.72, 94.3° | 0.900, +0.031 | 0.87 m | 22, 20, 0 | 0.97-1.00 | `pilaster_north_3` |
| 19 | 627.02 | 0.11 | -0.48, 2.52, 175.6° | 0.600, +0.022 | 0.64 m | 38, 33, 0 | 0.96-1.00 | `wall_west` |
| 40 | 1181.95 | 0.06 | 16.62, 16.89, 103.9° | 0.550, +0.029 | 0.61 m | 1, 1, 2 | 0.98-0.99 | `wall_north` |
| 43 | 1269.59 | 0.04 | 8.56, 10.28, 7.2° | 0.505, +0.054 | 0.58 m | 2, 3, 0 | 0.96-1.00 | `guard_F_north_s` |

- Goals 12, 14, 16 and 19 stop in most runs since S7, at the same places, and goal 40 stopped
  in S8b's run of goals 21-40: S8b and S8c explain why
  ([above](#measured-with-the-stops-explained-stage-s8b)). Goal 43's is new: goals 41-50 last
  ran in Phase 3a, before the fields. Its 5 points lay at the far end of the field, 0.96-1.00 m
  ahead and 0.54-0.55 m to the left, on the north end guard of rack F, which the robot passed
  at 0.5 m/s. Goals 40 and 43 had 4 and 5 points in all, just the 4 the monitor needs
  (`min_points`) and one more, and stopped for 0.06 and 0.04 s.
- In all, the monitor held the robot for 1.2 s of the 1427 s, the longest 0.40 s. Plan R3-8
  accepts such stops and counts them; they cost no goal.

**The progress failures** were the turning back and forth at the goal, accepted in the goal-end
stage ([above](#measured-at-the-goal-end-goal-end-stage)). Goal 26 came within 0.20 m of its
goal at 0.09 m/s and ended 17.2 s later, 14.6 s of it turning in place with 4 reversals; goal 37
came in at 0.13 m/s and ended 10.5 s later, 8.5 s turning in place with 2 reversals. Each had
one progress-checker failure, then the costmap clear of the trees, no spin and no wait, and each
succeeded, 0.043 m and 0.099 m from its goal.

**AMCL** (information; plan S9): over the goals its error was 0.027 m on average, 0.053 m at
the 95th percentile and 0.084 m at most, at goal 10, the goal of Phase 3a's run-1 maximum. No
pose of the 2967 reached 0.10 m, so `evaluate_localization` puts the convergence at 48.6 s, as
the first goal started, and passes both AMCL lines. Its IMU lines fail, as in Phase 3a, because
`nav_benchmark` does not record the IMU. Phase 3a's three runs had reached 0.090, 0.104 and
0.0997 m. The corner lidars do not feed AMCL (S7), so the margin is the same thin one, this
time not crossed.

**Then the safety scenarios, the checks by hand and the GIF**, each on a fresh launch set up the
same way:

- `safety_scenarios --all --runs 2`, with the robot at x 16, y 6: 5 of 5 cases, 207 of 207
  checks ([Every case on one launch](#every-case-on-one-launch---all)).
- H1-H10 of the
  [`warehouse_navigation` README](../warehouse_navigation/README.md#checking-nav2-by-hand), with
  the robot standing at its spawn and nothing else running: each printed its stated values. H1's
  first try, the first `ros2` command after the daemon had been stopped, listed only
  `/map_server`; 5 s later it listed all 20 nodes `active [3]`. H9's three mask hashes equal
  those of `masks --report`, whose 9 mask rules pass, and H10's six `points` strings equal the
  lines of `safety_fields`. H9 (e) ran during the demo drive: 11 messages, each with
  `percentage: false` and a limit of 0.3, 0.5 or 0.0 m/s.
- The demo drive of plan S9, from the spawn to (25.0, 10.25) and on to `pick_4_07`: both goals,
  `9 of 9 navigation checks pass`, and the Phase 3b GIF, 0.14 MB ([map_timelapse](#map_timelapse)).

The runs of S9 wrote 784 MB of bags (`du -m`): 575 MB for the runs above (423 MB the benchmark,
130 MB `--all`, 13 MB the demo, 9 MB the quick check of `--all` before them, 5 of 5 cases) and
209 MB for a first attempt at the benchmark, which was stopped in goal 25, before its end, and
does not count.

## Safety scenarios

`safety_scenarios` drives the robot into a safety situation in Gazebo and judges each case from a
bag of its own (plan §3.4). Stage S5 brings the first case, `mux_override`, stage S7 the first
that puts test bodies round the robot, `coverage`, and stage S8a `turn_in_place`; stage S8b adds
`stopping` and `dropped_box`, and stage S9 `--all`, every case on one launch.

```bash
# Terminal 1: the simulation with Nav2, without windows
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false
# Terminal 2, once every node is active [3] (ros2 lifecycle get), the robot standing at its spawn
ros2 run warehouse_system_tests safety_scenarios --list
ros2 run warehouse_system_tests safety_scenarios mux_override
# coverage, turn_in_place, stopping and dropped_box, with the robot standing on open floor:
# start the simulation with x:=16 y:=6 yaw:=0
ros2 run warehouse_system_tests safety_scenarios coverage --empty
ros2 run warehouse_system_tests safety_scenarios coverage
ros2 run warehouse_system_tests safety_scenarios turn_in_place
ros2 run warehouse_system_tests safety_scenarios stopping
ros2 run warehouse_system_tests safety_scenarios dropped_box
# every case on that launch, then a summary table (stage S9):
ros2 run warehouse_system_tests safety_scenarios --all
```

`coverage`, `turn_in_place`, `stopping` and `dropped_box` move bodies in Gazebo, so they must run
in the simulation's `GZ_PARTITION` as well as its `ROS_DOMAIN_ID` (a second terminal opened like
the first has both).

| Option | Meaning |
|---|---|
| `CASE ...` | The cases to run, one after the other: `mux_override`, `coverage`, `turn_in_place`, `stopping`, `dropped_box` |
| `--all` | Every case on one launch, in this order: `coverage`, `turn_in_place`, `stopping`, `dropped_box`, `mux_override`, then the summary table ([below](#every-case-on-one-launch---all)). Not with `CASE` |
| `--list` | List the cases with the stage each comes from, and exit |
| `--goal LOCATION` | `mux_override`'s goal, a named location of the location registry (`ros2 run warehouse_ops navigate --list` prints them); default `pick_4_07` |
| `--bearing DEG` | `coverage`, `turn_in_place`: only this bearing (0, 45, ... 315 degrees, counter-clockwise from straight ahead); repeat it for more. Default all 8 |
| `--height low\|tall` | `coverage`, `turn_in_place`: only the 0.20 m or the 1.0 m post; `stopping`, `dropped_box`: only the 0.20 m or the 1.70 m box; default both |
| `--speed M_S` | `stopping`: only this commanded speed, negative for reverse (default 0.3, 0.5, 1.0 and -0.3 m/s); `dropped_box`: only the place of this speed, 1.0 (the open floor) or 0.5 (aisle 4), default both. Repeat it for more |
| `--appear inside\|beyond` | `dropped_box`: only the box 0.02 m inside the active field, or only the one 1.0 m beyond it; default both |
| `--runs N` | `stopping`, `dropped_box`: runs of each case; default 2 for `stopping` (the plan's two runs), 1 for `dropped_box` |
| `--empty` | `coverage` only: no post; the robot stands 10 s and no lidar may see it (not with `--bearing` or `--height`) |
| `--hold SECONDS` | `coverage`, `turn_in_place`, `stopping`, `dropped_box`: keep each post or box standing this long after its recording, to look at it in RViz; default 0 |
| `--world NAME` | Every case but `mux_override`: Gazebo's world, default `warehouse` |
| `--out DIR` | The run folder: each case records into `DIR/<case>`, which must not exist yet, and `DIR/results.json` keeps every case's checks and numbers. Default `bags/safety_scenarios_<date>-<time>` in the current folder |
| `--namespace NS` | The robot, default `robot1` |

**Before the cases** it checks, for up to 60 s, what they need. Every case needs ground truth.
A case that drives through Nav2 or its collision monitor (every case but `coverage`) needs AMCL
active and its `amcl_pose` published, `bt_navigator` and the collision monitor active, the
`navigate_to_pose` action answering and `twist_mux` subscribing to `cmd_vel_teleop`; such a case
refuses to run while another node publishes on `cmd_vel_teleop`, the teleop window for one: the
scenarios drive the robot themselves. Every case but `mux_override` needs a scan on each lidar's
topic (`robot.yaml`); `coverage` runs with or without Nav2.

**Each case records its own bag** with `ros2 bag record --use-sim-time`, without `/clock`
(`coverage` and `turn_in_place` one per placement, `stopping` and `dropped_box` one per case,
below). `mux_override` records ground truth,
`cmd_vel`, `cmd_vel_mux`, `cmd_vel_smoothed`, `cmd_vel_teleop`,
`collision_monitor_state`, the `navigate_to_pose` action's status, `/rosout` and, since 3a-runs,
Nav2's `plan`, which no check uses: it lets `map_timelapse --nav` draw the case (the Phase 3a GIF
is a `mux_override` run). It waits until the recorder has subscribed, to its own
`cmd_vel_teleop` publisher as well, then 3 s more, as `nav_benchmark` does. The case is judged
from the bag afterwards, with `evaluate_navigation`'s reader, so the bag holds everything the
verdict rests on.

**mux_override** (stage S5): teleop overrides Nav2 through twist_mux, then hands back.

1. It sends a `NavigateToPose` goal to `--goal` (default `pick_4_07`, the plan's demo goal: from
   the spawn, a drive east across the open floor and north up aisle 4).
2. Once ground truth shows the robot driving at 0.95 m/s or faster, near Nav2's top speed of
   1.0 m/s, it publishes zero commands on `cmd_vel_teleop` at 20 Hz for 2 s, stamped in sim time,
   as the teleop window does while Space is held. It publishes on `cmd_vel_teleop` itself, so
   the window's caps play no part (plan S5).
3. It waits for the goal's result. Two seconds are far below the progress checker's 10 s, so
   Nav2 drives on to the goal.

| Check (plan S5) | How it is measured | Limit |
|---|---|---|
| The robot stops | From the first zero command's stamp to the first ground-truth pose slower than 0.05 m/s (the speed over 0.1 s, as `evaluate_navigation` measures it) | 0.8 s |
| Nav2 gets the robot back | From the last zero command's stamp to the receive time of Nav2's first command on `cmd_vel`. Nav2's commands are those with a stamp the velocity smoother gave (on `cmd_vel_smoothed`): twist_mux and the collision monitor pass stamps on unchanged | 0.7 s |
| The goal | Nav2's result | `SUCCEEDED` |

It also prints, as information: the speed at the first zero command, how far the robot rolled
until it stood, how many of Nav2's commands reached `cmd_vel` while teleop held the robot (0,
when twist_mux works), and when the robot drove on. The limits follow from the chain: the base
brakes at 1.5 m/s² (`controllers.yaml`), so from 1.0 m/s it stands after 0.63 s, plus the way of
the first zero command to the base (twist_mux, the collision monitor's 10-40 ms wait for the
odometry transform, the base's next 10 ms update); Nav2 comes back after twist_mux's 0.5 s
teleop timeout, plus up to one velocity smoother period (50 ms) and the monitor's wait.

**Clocks.** The node runs on sim time, because its commands must carry the base's clock (plan
R1); like `drive_route` it then receives every `/clock` message. Waits for ROS are in wall-clock
seconds, the goal's timeout (60 s plus 4 s per metre, as in `nav_benchmark`) in sim time.

**Ctrl-C** (or SIGTERM) stops the case where it is: the goal is cancelled, the recorder stopped,
`results.json` written, exit code 130. A second Ctrl-C leaves without waiting for Nav2 to confirm
the cancel; the recorder is still stopped, so the bag stays readable.

**Exit codes:** 0 every case passes; 1 a case fails or cannot run (not ready within 60 s, the
recorder did not start, the robot did not reach 0.95 m/s within 60 s of the goal or never drove
fast and straight enough for `dropped_box`, the robot was not standing at the start of a case
that needs it, the floor a `stopping` drive needs was not clear, Nav2 did not bring the robot to
a case's start or, with `--all`, back to the run's start, Gazebo did not answer, the monitor did
not go back to DO_NOTHING); 2 a usage error (an unknown case or location, `--all` with a case,
a docked pose, `--empty` with `--bearing`, `--height`,
`turn_in_place`, `stopping` or `dropped_box`, a `--speed` that is zero or beyond the base's
limits, or for `dropped_box` not 1.0 or 0.5, `--runs` below 1, `DIR/<case>` exists already);
130 Ctrl-C.

**Measured** (2026-11-29, headless, 1 ms, the performance power profile, the robot at its
spawn): `mux_override` passed 3 of 3 checks. The override started at 0.96 m/s, 4.5 s
after the goal was accepted (0.94 m/s over 0.1 s at the first zero command). The robot stood
0.72 s after the first zero command, 0.35 m further on; no command of Nav2 reached `cmd_vel`
during the 1.95 s of zero commands; Nav2's first command reached it 0.53 s after the last zero
command, and the robot drove on 0.65 s after it. The goal succeeded after 32.6 s. The 0.53 s are
twist_mux's 0.5 s teleop timeout plus the wait for the velocity smoother's next command and the
monitor's transform wait. In an earlier run the override started at 0.8 m/s, while the robot
was still speeding up: it stood after 0.62 s, Nav2 came back after 0.53 s, and the goal
succeeded; the trigger is 0.95 m/s since, so the case tests the stop from near the top speed.
Stage 3a-runs ran the case once more: 3 of 3, the robot stood after 0.70 s and Nav2 came back
after 0.54 s ([Phase 3a acceptance runs](#phase-3a-acceptance-runs)).

**coverage** (stage S7): does a post next to the standing robot show in the scans? The robot
stands on open floor, as at the plan's spawn `x:=16 y:=6 yaw:=0`, 3.7 m from the nearest rack;
Nav2 may run, but the case does not need it.

1. A post 0.07 m thick stands with its nearest point 0.02 m outside the outline, at each of 8
   bearings round the robot (0, 45, ... 315 degrees, counter-clockwise from straight ahead),
   first 1.0 m tall, then 0.20 m: 16 placements. Its centre lies on the ray at that bearing, as
   near the robot as the 0.02 m allow: 0.375 m out ahead and behind, 0.295 m to the sides,
   (±0.295, ±0.295) on the diagonals. One post per height is created, moved from bearing to
   bearing and removed ([gz_world](#test-bodies-gz_world)); after each step the case reads
   Gazebo's model list, which must hold the world's own models and the post.
2. Each placement waits 0.5 s of sim time, then records the three scans and ground truth into
   `DIR/coverage/<bearing>_<height>`: the recorder's start-up wait of 3 s and 1 s more, about
   40 scans per lidar.
3. Each scan becomes points round the robot with the lidar's place in `robot.yaml`
   (`Lidar.to_base`), keeping only the readings between `range_min` and `range_max`, as the
   collision monitor does. A point within 0.10 m of the post's centre is the post's.

| Check (plan §3.4) | Limit |
|---|---|
| Each placement | In every scan of one lidar, at least 8 of the post's points inside the 0.48 m circle: twice the collision monitor's `min_points` (4), and the circle a robot turning in place keeps clear (the corner radius 0.40 m and the rotation margin 0.08 m, plan §2.6). No other point inside the circle, and no point other than the post's within the outline + 0.01 m |
| The end | Gazebo's model list is the world's own again |

Why a 0.20 m post: it reaches above the corner lidars' plane (0.17 m) but not the puck's
(0.34 m), so only the corner lidars can see it. Why the post's own points are never self-hits:
the post stands 0.02 m from the outline, and with 0.01 m of range noise some of its points land
within 0.01 m of the outline.

`--empty` puts no post: the robot stands for 10 s of sim time, and each lidar must show no point
within the outline + 0.01 m in at least 90 scans. Unloaded, nothing of the robot is in any scan,
so the robot needs no scan filter (plan Q1 (C)).

**Measured** (2026-12-06, headless, 1 ms, the performance power profile, Nav2 running, the
robot at x 16, y 6): `coverage --empty` passed 4 of 4, with 0 points within the outline + 0.01 m
in 131 scans of each lidar; the nearest point lay 3.45 m outside the outline, on a rack.
`coverage` passed 17 of 17 and took 2 min for the 16 placements. The post's points inside the
circle, per scan, from the puck (`scan`), the front-left (`fl`) and the rear-right (`rr`) corner
lidar:

| Bearing | 1.0 m post: puck, fl, rr | 0.20 m post: puck, fl, rr |
|---|---|---|
| 0° (ahead) | 16, 36, 0 | 0, 36, 0 |
| 45° | 27, 97, 0 | 0, 97, 0 |
| 90° (left) | 20, 26, 0 | 0, 26, 0 |
| 135° | 13, 14, 4 | 0, 14, 4 |
| 180° (behind) | 13, 0, 36 | 0, 0, 36 |
| 225° | 13, 0, 97 | 0, 0, 97 |
| 270° (right) | 20, 0, 26 | 0, 0, 26 |
| 315° | 27, 4, 14 | 0, 4, 14 |

- Each count was the same in every scan of its placement (40-66 scans; the recorder took longer
  to start at two placements). A ray hits the post or misses it whatever the noise, which only
  moves the point along the ray.
- The counts follow from the geometry, 0.5° per ray: at 45° the post stands 0.085 m from the
  front-left lidar and fills 2 asin(0.035 / 0.085) = 48.6° of its view, 97 rays. The fewest from
  the best lidar, 14, are at 135° and 315°, next to the two corners without a lidar: the post is
  0.59 m from the far corner's lidar there, and the near one's edge ray only grazes it (4).
- Every placement showed in a corner lidar with 14 points or more; the puck saw the tall post
  only (13-27 points), never the low one.

The plan's See it, `coverage --bearing 180 --height low`, put the low post 0.375 m behind the
robot: `scan_corner_rr` held 36 of its points in each of 41 scans, a short arc on the side of
the post that faces that lidar. `scan_corner_fl` and `scan` held none: the post lies outside the
front-left lidar's view, which ends 3° short of straight behind it, and the puck's plane passes
0.14 m over it. Apart from the post, all three scans showed only racks, 3.4 m and more away.
This run was headless, so these come from its bag; `nav.rviz` and `robot.rviz` draw the same
three scans. Add `--hold 30` to keep the post standing while you look.

**turn_in_place** (stage S8a): does the collision monitor stop a turn in place next to a post?
The robot stands on open floor (`x:=16 y:=6 yaw:=0`), with Nav2 running: the monitor is part of
it. The placements are `coverage`'s: the 0.07 m post with its nearest point 0.02 m outside the
outline, at 8 bearings, first 1.0 m tall, then 0.20 m. For each placement:

1. The previous placement's post is removed, and the placement's own bag starts,
   `DIR/turn_in_place/<bearing>_<height>`.
2. One zero command on `cmd_vel_teleop` brings the monitor's state back to DO_NOTHING: the
   field is clear again, and the monitor publishes its state only when it changes.
3. The post appears. Once one lidar's newest scan shows 8 of its points inside the 0.48 m
   circle, the tool commands ω +1.0 rad/s for 2 s, then -1.0 rad/s for 2 s, on `cmd_vel_teleop`:
   20 commands a second, stamped in sim time. twist_mux passes them on to `cmd_vel_mux`; the
   monitor selects the `rotate` field for (0, ±1.0), finds the post's points in it and stops
   the robot.
4. Half a second of sim time later the recorder stops, and the placement is judged from its bag.

The bag holds ground truth, `cmd_vel`, `cmd_vel_mux`, `cmd_vel_teleop`, `collision_monitor_state`,
`velocity_fields` (the active field), the three scans and `/rosout`. Before the first placement
the tool checks that no point of the newest scans lies inside the circle, so the first zero
command can only meet a clear field. After the last one it removes the post and sends one more
zero command, so the monitor is left at DO_NOTHING.

| Check (plan S8a), per placement | How it is measured | Limit |
|---|---|---|
| The mux carries the turn, the base gets none | Each of the 80 turn commands must be on `cmd_vel_mux`, with the same stamp and ω; each `cmd_vel` message in the bag must be zero | all 80; `cmd_vel` zero or silent |
| One STOP for the post | The `collision_monitor_state` messages in the bag | exactly one STOP, `velocity_fields`, and no other STOP, such as `invalid source` |
| The robot does not turn | Ground-truth yaw from the first turn command to the end of the bag, against the yaw just before it | at most 1° |
| The robot does not touch the post | The distance from the outline, at each ground-truth pose from the first turn command on, to the post's surface | more than 0 m |
| The end (once) | Gazebo's model list | the world's own models again |

**Why each placement needs its own bag and the reset.** The state topic alone is not enough
evidence, for three reasons (Nav2 1.3.13's `collision_monitor_node.cpp`):

- The monitor publishes its state only when the name of the acting polygon changes (lines
  510-513), and every band of `velocity_fields` reports that one name. Without the zero
  command, the second placement would show no STOP message at all: the state would still be the
  first placement's STOP. The topic also keeps no history, so a subscriber that starts late
  learns nothing.
- After 1 s of STOP the monitor publishes nothing on `cmd_vel` (`stop_pub_timeout`, lines
  212-223), so "nothing reached the base" shows as silence, not as zeros. The base brakes after
  its own 0.15 s timeout anyway.
- A STOP because a scan is late (older than its `source_timeout`, lines 436-447) looks the same,
  apart from the polygon name `invalid source`.

So each placement starts from DO_NOTHING, and its verdict rests on what the bag shows the
commands, the monitor's state and ground truth did.

**Clocks.** A Gazebo call blocks the node, so it handles no `/clock` meanwhile: `gz_world`
asks, then reads the model list every 0.1 s until the change shows. Right after such a call the
node's sim time lags by as long as the call took, so a command stamped then is stamped late and
a wait in sim time ends early. So the tool spins the node for 0.1 s after each Gazebo call before
it stamps a command or starts a wait. The first run of stage S8a did without that. Its 16
verdicts stand: each placement's zero command came after the recorder's start, during which the
node spins, and each turn after the post showed in the scans. But its last reset, straight after
removing the post, reported DO_NOTHING 0.587 s after the zero command; with the spin the same
reset reports 0.011 s. The node's clock had lagged about 0.58 s after that remove.

**Measured** (2026-12-06, headless, 1 ms, the performance power profile, Nav2 running, the robot
at x 16, y 6): `turn_in_place` passed 65 of 65 checks in two runs, the first before the spin
above, the second with it. Each run took about 3 min for the 16 placements and recorded
28-29 MB. The time from the first turn command's stamp to the STOP message:

| Bearing | 1.0 m post: run 1, run 2 [ms] | 0.20 m post: run 1, run 2 [ms] |
|---|---|---|
| 0° (ahead) | 11, 21 | 12, 22 |
| 45° | 21, 23 | 22, 12 |
| 90° (left) | 21, 21 | 22, 22 |
| 135° | 12, 22 | 21, 11 |
| 180° (behind) | 22, 11 | 11, 11 |
| 225° | 22, 20 | 21, 11 |
| 270° (right) | 21, 12 | 23, 12 |
| 315° | 22, 12 | 20, 11 |

- Every placement: all 80 turn commands on `cmd_vel_mux`; one STOP `velocity_fields` and no
  other STOP (before it the reset's DO_NOTHING, but for each run's first placement, where the
  monitor was at DO_NOTHING already); ground-truth yaw changed by 0.000°, and the outline stayed
  0.0200 m from the post, the gap it was placed at. The robot did not move at all.
- `cmd_vel` carried no message, apart from one zero in each run's first placement. That zero is
  the reset's: the monitor had handled no command since the launch, so it took the zero for the
  start of a stop and passed it on. Every later output of the monitor was a zero too, more than
  1 s (`stop_pub_timeout`) after that one, and such zeros it does not send (lines 212-223).
- During each turn the post's points inside the circle, per scan, were exactly `coverage`'s
  counts (the table above), in every scan. The puck saw only the tall post, and every placement
  showed in a corner lidar with 14 points or more.
- The STOP came 11-29 ms after the command: before it acts the monitor waits for the EKF's
  `odom` -> `base_footprint` at the current time, published every 20 ms (`transform_tolerance`
  in `nav2_params.yaml`). That is far inside the 0.25 s reaction time the fields are sized for.
- `velocity_fields` showed the `rotate` polygon, 24 points, with each of the 80 commands; the
  resets brought DO_NOTHING 10-31 ms after their zero command.

The plan's See it, `turn_in_place --bearing 180 --height low`, put the low post 0.375 m behind
the robot. It passed 5 of 5, and its bag, `DIR/turn_in_place/180_low` (2.1 MB), shows, from the
bag's start:

| Time [s] | What |
|---|---|
| 3.30 | The reset's zero command on `cmd_vel_teleop`, and on `cmd_vel_mux` 1 ms later. No state message: the run before had left the monitor at DO_NOTHING |
| 5.40 | `scan_corner_rr` shows 36 of the post's points inside the circle, in each of its 51 scans to the end; `scan_corner_fl` and `scan` none, as in `coverage`'s See it |
| 6.00 | The first turn command, ω +1.0 rad/s, on `cmd_vel_teleop` and `cmd_vel_mux` |
| 6.03 | `collision_monitor_state`: STOP `velocity_fields`; `/rosout`: the monitor's `Robot to stop due to velocity_fields polygon` |
| 8.00 | The commands turn to ω -1.0 rad/s, for 2 s more |

`cmd_vel` holds no message at all, and the yaw did not change over the 525 ground-truth poses.
From 0.38 s to the end, through the turn, `diff_drive_controller` logs `Velocity command timed
out. Braking.` once a second on `/rosout`: no command reached the base. The bag's first messages
are older than the case: the last 10 s of `/rosout` (the log topic keeps its lines that long for
a late subscriber), ten such lines and the monitor's `Robot to continue normal operation` from
the run before, and the last `velocity_fields` polygon, stamped 9 s before the bag started (the
monitor's publisher keeps its last message for a new subscriber). That is why the checks count
only what arrives from the first turn command on; the state topic keeps no history. Add
`--hold 30` to look at the post in RViz.

**stopping** (stage S8b): does the collision monitor stop a robot that drives straight at a box,
in time and short of it? The robot stands on open floor (`x:=16 y:=6 yaw:=0`), with Nav2
running. Two boxes, 0.40 x 0.40 m in plan view, are made under the floor: one 1.70 m tall (a
person) and one 0.20 m tall (below the puck's plane: only the corner lidars see it). Like the
posts they are visual only. For each case:

1. Nav2 drives the robot back to where it stood when the case began, and the tool waits until it
   neither drives nor turns (the first case starts there).
2. The box goes straight ahead, or behind for reverse, square to the robot, as far as the
   run-up needs: the field's reach past the outline, plus v² / (2 × 0.8 m/s²) to speed up (the
   base's acceleration in `controllers.yaml`; teleop commands pass no smoother), plus 1 s at the
   speed, plus 0.1 m. At 1.0 m/s that is 0.68 + 0.625 + 1.0 + 0.1 = 2.41 m from the outline to the
   box. The floor the drive crosses must be clear in the newest scans, 0.3 m round it.
3. The case's own bag starts (`DIR/stopping/<forward|reverse>_<speed>_<height>_<run>`), one zero
   command resets the monitor's state as in `turn_in_place`, and the tool commands the speed on
   `cmd_vel_teleop`, 20 a second, stamped in sim time, until the robot has stood for 0.5 s; then
   zeros for 0.5 s. A robot the monitor did not stop would drive through the box, so the tool sends
   zeros at once if the outline at the ground-truth pose reaches it.

Four speeds, each the top of its band: 0.3 m/s (`slow`), 0.5 (`aisle`), 1.0 (`fast`) and -0.3
(`reverse`); two boxes; two runs: 16 cases. The bag holds what `turn_in_place`'s does.

| Check (plan S8b), per case | How it is measured | Limit |
|---|---|---|
| The reaction | From the moment the box enters the active field to the receive time of the first zero on `cmd_vel`. The active field is the polygon of the band of the newest command on `cmd_vel_mux`, because the monitor picks its field by its input. The moment is the first at which the box overlaps that polygon at the ground-truth pose, narrowed down to 0.1 ms between two poses | at most 0.25 s of sim time |
| The monitor made the zero | A STOP `velocity_fields` message with it (within 50 ms), the command on `cmd_vel_mux` with the zero's stamp not zero, and no STOP for `invalid source` | all three |
| No contact | The gap from the outline to the box at every ground-truth pose from the first drive command on | more than 0 m |
| The gap | The same gap at the first pose after the zero at which the robot stands (under 0.01 m/s over 0.1 s) | at least 0.02 m |

The reaction has two parts, and the report gives both. The **command wait**, from the entry to
the receive time of the command the monitor turned into the zero: the monitor checks its fields
only when a command arrives, 20 a second. And the **monitor's delay**, from that command on
`cmd_vel_mux` to the zero with the same stamp on `cmd_vel`: the monitor first waits for the
odometry transform of the command's time (10-40 ms, plan §3.4). No new scan is needed for a box
the robot drives at: the monitor moves the points of each lidar's newest scan to where the robot
is now (`base_shift_correction`), so the box enters the field as the robot moves. The command wait
can come out a few milliseconds below zero: the scans' 1 cm of noise puts some of the box's points
nearer than its face, and the monitor counts what the lidars see, not the truth.

**Measured** (2026-12-12, headless, 1 ms, the performance power profile, Nav2 running, the robot
at x 16, y 6): `stopping` passed 65 of 65 checks, 16 of 16 cases, in 5 min 47 s, with 30 MB of
bags. By ground truth, per case: the speed as the box entered the field; the reaction, from that
moment to the first zero on `cmd_vel`, and its two parts; the monitor's delays over all the
case's commands; how far the robot went from the entry until it stood; the gap then; and the
box's points in the last scan of each lidar before the zero (the puck, the front-left and the
rear-right corner lidar):

| Case | Band | v [m/s] | Reaction [ms] | Command wait [ms] | Monitor delay [ms] | Case's delays, median / max [ms] | Stop [m] | Gap [m] | Points: puck, fl, rr |
|---|---|---|---|---|---|---|---|---|---|
| `forward_0.3_tall_1` | `slow` | 0.30 | -13 | -34 | 21 | 20 / 31 | 0.03 | 0.203 | 131, 111, 0 |
| `forward_0.5_tall_1` | `aisle` | 0.49 | -25 | -35 | 10 | 11 / 21 | 0.07 | 0.259 | 93, 87, 0 |
| `forward_1.0_tall_1` | `fast` | 1.00 | -6 | -18 | 11 | 16 / 21 | 0.32 | 0.356 | 57, 57, 0 |
| `reverse_0.3_tall_1` | `reverse` | 0.30 | -6 | -27 | 21 | 20 / 21 | 0.03 | 0.202 | 57, 0, 111 |
| `forward_0.3_low_1` | `slow` | 0.30 | 9 | -22 | 31 | 21 / 31 | 0.03 | 0.196 | 0, 110, 0 |
| `forward_0.5_low_1` | `aisle` | 0.49 | -24 | -35 | 11 | 11 / 21 | 0.07 | 0.259 | 0, 89, 0 |
| `forward_1.0_low_1` | `fast` | 1.00 | 46 | 34 | 11 | 20 / 32 | 0.38 | 0.296 | 0, 61, 0 |
| `reverse_0.3_low_1` | `reverse` | 0.30 | -22 | -43 | 21 | 20 / 31 | 0.02 | 0.205 | 0, 0, 106 |
| `forward_0.3_tall_2` | `slow` | 0.30 | -10 | -31 | 21 | 20 / 21 | 0.03 | 0.202 | 125, 107, 0 |
| `forward_0.5_tall_2` | `aisle` | 0.50 | -21 | -42 | 21 | 20 / 31 | 0.08 | 0.254 | 95, 88, 0 |
| `forward_1.0_tall_2` | `fast` | 1.00 | 6 | -14 | 20 | 21 / 31 | 0.34 | 0.336 | 57, 56, 0 |
| `reverse_0.3_tall_2` | `reverse` | 0.30 | -10 | -30 | 20 | 20 / 21 | 0.03 | 0.202 | 55, 0, 111 |
| `forward_0.3_low_2` | `slow` | 0.30 | -4 | -15 | 11 | 11 / 21 | 0.03 | 0.202 | 0, 113, 0 |
| `forward_0.5_low_2` | `aisle` | 0.50 | 16 | 4 | 11 | 20 / 21 | 0.09 | 0.239 | 0, 89, 0 |
| `forward_1.0_low_2` | `fast` | 1.00 | 54 | 32 | 21 | 20 / 21 | 0.38 | 0.296 | 0, 60, 0 |
| `reverse_0.3_low_2` | `reverse` | 0.30 | -14 | -35 | 21 | 20 / 21 | 0.03 | 0.203 | 0, 0, 109 |

- **The reaction** was -25 to +54 ms in every case, against the 0.25 s limit. In 11 of the 16 the
  zero came before ground truth puts the box in the field. That is the lidars' noise, checked in
  the bags: the box's face points lie within 2.4 mm of the true face on average, with the 1 cm
  spread `robot.yaml` gives the lidars (8-10 mm measured). Of the box's 60-240 points in the
  newest scans, the four nearest (`min_points`) lie 1-2 cm in front of its face, so the monitor
  sees the box 1-2 cm early: 20-70 ms at 0.3-0.5 m/s.
- The low box at 1.0 m/s came latest, 46 and 54 ms. Only the front-left lidar sees it, about 60
  points, and their four nearest lay 1.2-1.6 cm in front of the face; the tall box's 110 put
  them 1.8 cm in front. At 1.0 m/s that is only 12-18 ms of early sight, less than the 50 ms
  between two commands. So the command just before the entry found fewer than four points in
  the field, and the next one came 32-34 ms after the entry. At 1.0 m/s the reaction is mostly
  where the entry falls between two commands, plus the monitor's delay.
- **The monitor's delay** for the command it stopped: 10-31 ms. Over all 942 commands of the 16
  bags, the cases' medians were 11-21 ms and the longest 32 ms: within the 10-40 ms plan §3.4
  expects. It falls on steps of about 10 ms.
- **The stop** took 0.32-0.38 m from 1.0 m/s, 0.07-0.09 m from 0.5 and 0.02-0.03 m from 0.3: the
  base's braking at 1.5 m/s² alone takes v² / 3.0 = 0.333, 0.083 and 0.030 m. **The gap** at
  standstill, 0.196-0.356 m, is the field's reach past the outline (0.23 m for `slow` and
  `reverse`, 0.33 m for `aisle`, 0.68 m for `fast`) less that distance. The fields keep 0.05 m
  at a reaction of 0.25 s; at the measured 0.05 s about 0.2 m more is left.
- Each case showed one STOP `velocity_fields`, with its first zero, and DO_NOTHING once the
  zeros followed: for a zero command the monitor checks `rotate`'s field, 0.485 m round the
  robot, and the box was further away. No STOP for `invalid source`. The tall box showed in the
  puck and a corner lidar, the low one only in a corner lidar, as `coverage` found for the posts.
- The box stood square ahead of the robot, or behind it, at every entry (0.000 m aside, 0.0°).
  The tool's first try, before the standstill check above, placed it while the robot was still
  turning at the end of its goal: in one case the box stood 7.6° askew and 0.16 m off the line the
  robot drove. That case passed too, but it was not the case described here, so the tool now
  waits until the robot neither drives nor turns.

The same launch ran `turn_in_place` first, after its code moved into shared parts: 65 of 65
checks, as in stage S8a.

**dropped_box** (stage S8b): during a Nav2 goal a box appears in the robot's way, as a carton
that falls from a shelf or a person who steps out. The same launch, and two places:

| Place | The drive | Speed and band | The box appears when the robot's centre is in |
|---|---|---|---|
| `open_floor` | east along y 6.0, from (13.2, 6.0) to (20.4, 6.0) | 1.0 m/s, `fast` | x 14.5-16.5, y 5.6-6.4 |
| `aisle` | north up aisle 4 along x 10.9, from (10.9, 2.0) to `pick_4_05` (10.9, 7.83) | 0.5 m/s, `aisle` (the aisle's speed zone) | x 10.6-11.2, y 4.0-5.2 |

For each case Nav2 drives the robot to the place's start, the case's own bag starts
(`DIR/dropped_box/<place>_<height>_<inside|beyond>`, with `_<run>` from `--runs 2` on), one zero
command resets the monitor, and the tool sends the goal. Once the robot drives straight (the
command's |ω| at most 0.1 rad/s, the heading within 0.15 rad of the goal's) at 95 % of the place's
speed or more, in the place's band and window, the box appears: its near face 0.02 m inside the
active field's front edge, or 1.0 m beyond it. The robot's pose for this is the newest ground
truth moved on by its speed to the current sim time, plus 2 ms, because Gazebo moves the box at its
next step. The tool then watches for 5 s (inside) or 15 s (beyond), or until the goal ends or the
outline reaches the box, cancels the goal if it still runs, and waits until the robot stands. The
bag also holds `cmd_vel_smoothed`, the goal's status and Nav2's `plan`.

| Check (plan S8b), per case | Limit |
|---|---|
| The box appeared where it was meant to: how far its near face reached into the field at the ground-truth pose of the moment it appeared | within 0.03 m of 0.02 m inside, or of 1.0 m beyond |
| Inside: `stopping`'s four checks, with the reaction counted from the moment the box appeared | as `stopping` |
| Beyond: no contact | more than 0 m |

Inside, the box is in the field at once, so the reaction also holds the wait until a scan shows
it, up to one lidar period (10 Hz). The report gives that as **seen**: from the moment the box
appeared to the receive time of the first scans that put `min_points` (4) of its points inside
the active field, counted as the monitor counts them (the newest scan of each lidar, moved to the
robot's pose when it arrives). Beyond, Nav2 may plan round the box, slow down for it or let the
monitor stop the robot; only contact fails, and "seen" is then when the box entered the field.

**Measured** (2026-12-12, the same launch as `stopping`, run with `--runs 2`): `dropped_box`
passed 57 of 57 checks, 16 of 16 cases, in 10 min 13 s, with 61 MB of bags. Each box landed
within 2 mm of where it was meant to: 0.018 m (open floor) and 0.019 m (aisle) into the field
at the ground-truth pose of the moment it appeared, or 1.001-1.002 m short of it, always in the
place's band. Gazebo's `set_pose` and its confirmation took 0.10 s of wall time each.

The box 0.02 m inside the field (seen: from the moment the box appeared to the first scans that
put four of its points in the field; the reaction from the same moment to the first zero on
`cmd_vel`; its command wait holds the scan wait):

| Case | v [m/s] | Into the field [m] | Seen [ms] | Reaction [ms] | Command wait [ms] | Monitor delay [ms] | Case's delays, median / max [ms] | Stop [m] | Gap [m] | Least gap [m] | Points: puck, fl, rr | STOPs |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `open_floor_tall_inside_1` | 1.00 | 0.018 | 45 | 67 | 46 | 21 | 21 / 32 | 0.40 | 0.257 | 0.151 | 65, 63, 0 | 1 |
| `open_floor_low_inside_1` | 1.00 | 0.018 | 101 | 142 | 131 | 11 | 20 / 31 | 0.48 | 0.181 | 0.099 | 0, 67, 0 | 2 |
| `aisle_tall_inside_1` | 0.50 | 0.019 | 56 | 136 | 105 | 31 | 21 / 31 | 0.15 | 0.158 | 0.158 | 117, 103, 0 | 1 |
| `aisle_low_inside_1` | 0.50 | 0.019 | 56 | 114 | 103 | 11 | 11 / 22 | 0.14 | 0.171 | 0.141 | 0, 103, 0 | 7 |
| `open_floor_tall_inside_2` | 1.00 | 0.018 | 38 | 99 | 79 | 20 | 20 / 31 | 0.44 | 0.224 | 0.141 | 63, 63, 0 | 1 |
| `open_floor_low_inside_2` | 1.00 | 0.018 | 97 | 137 | 116 | 21 | 16 / 22 | 0.47 | 0.195 | 0.112 | 0, 67, 0 | 1 |
| `aisle_tall_inside_2` | 0.50 | 0.019 | 65 | 125 | 104 | 21 | 16 / 21 | 0.14 | 0.167 | 0.167 | 118, 104, 0 | 1 |
| `aisle_low_inside_2` | 0.50 | 0.019 | 40 | 98 | 78 | 20 | 20 / 32 | 0.14 | 0.175 | 0.098 | 0, 101, 0 | 1 |

- **The reaction** was 67-142 ms, against the 0.25 s limit. It adds up as plan §3.4 says: the
  scan wait, 38-101 ms here, because a lidar sweeps 10 times a second and the box can appear just
  after a scan; then 1-49 ms until the monitor's next command (20 Hz); then the monitor's delay,
  11-31 ms. Each part's worst, about 0.11 + 0.05 + 0.03 s, comes to under 0.2 s. The low box,
  in one lidar's scans only, waited longest (97 and 101 ms): its lidar happened to sweep just
  before it appeared.
- **The stop**: 0.40-0.48 m from 1.0 m/s and 0.14-0.15 m from 0.5 m/s, then a gap of
  0.158-0.257 m. **The least gap**, 0.098-0.167 m, is smaller than that in six cases: after the
  stop Nav2 turned the robot in place by 7-37 degrees, to drive round the box (it moved at most
  0.03 m), and a turning front corner reaches 0.40 m from the centre, 0.08 m further than the
  front. The monitor let it: for a turn in place it checks `rotate`'s field, 0.485 m round the
  centre, and the box stood further away. In both `aisle_tall` cases the least gap is the gap at
  the stand. When Nav2
  then drove again, the monitor stopped it again (`aisle_low_inside_1`: 7 STOPs in the 5 s
  watched). None of the second STOPs came near the box: no contact anywhere.
- **The monitor's delay** for the stopping command: 10-31 ms; over all 3699 commands of the 16
  bags, medians 11-21 ms per case and at most 32 ms, as in `stopping`.

The box 1.0 m beyond the field (seen: when the scans first put four of its points in the field,
that is when the robot had come near enough; then the speed at that moment, and the time from
it to the first zero):

| Case | Seen [ms] | v then [m/s] | First zero [ms] | STOPs | Least gap [m] | The goal |
|---|---|---|---|---|---|---|
| `open_floor_tall_beyond_1` | 1044 | 0.73 | -13 | 1 | 0.375 | succeeded |
| `open_floor_low_beyond_1` | 1059 | 0.76 | 65 | 1 | 0.304 | succeeded |
| `aisle_tall_beyond_1` | never | - | - | 0 | 0.305 | cancelled after 15 s |
| `aisle_low_beyond_1` | 3028 | 0.25 | 29 | 1 | 0.265 | cancelled after 15 s |
| `open_floor_tall_beyond_2` | 1062 | 0.70 | -4 | 1 | 0.396 | succeeded |
| `open_floor_low_beyond_2` | never by the scan count | 0.69 | 40 | 1 | 0.368 | cancelled after 15 s |
| `aisle_tall_beyond_2` | 2601 | 0.34 | 64 | 2 | 0.269 | cancelled after 15 s |
| `aisle_low_beyond_2` | 2998 | 0.25 | 48 | 4 | 0.246 | cancelled after 15 s |

- No contact: the least gap was 0.246 m. Nav2 saw the box too (its costmaps read the same
  scans) and slowed down before the monitor had to act: on the open floor to 0.69-0.76 m/s, in
  the aisle to 0.25-0.34 m/s. On the open floor the monitor then stopped the robot once, and Nav2
  planned round the box and reached the goal in three of the four cases. In aisle 4 the box
  leaves about 0.6 m on each side, too little for the robot with its inflation, so Nav2 stopped in
  front of it and the tool cancelled the goal after 15 s; once (`aisle_tall_beyond_1`) Nav2
  stopped 0.305 m short of the box by itself, with no STOP at all.
- "Never by the scan count" (`open_floor_low_beyond_2`): the monitor stopped the robot 40 ms
  after the box's face entered the field by ground truth, before four of the scan points did by
  the tool's count, which moves the points with ground truth instead of the EKF.

**The final code, once more.** The tool's last change, the placement check by the band at the
moment the box appeared, came after the runs above had started, so both cases ran again on a fresh
launch (2026-12-12, one run each, RTF 0.998): `stopping --runs 1` passed 33 of 33 checks,
`dropped_box` 29 of 29. `stopping`: reactions -54 to +20 ms, gaps 0.202-0.336 m; the -54 ms was
`reverse_0.3_tall_1`, whose command came 74 ms before the entry, 2.2 cm of early sight at 0.3 m/s.
`forward_1.0_low_1` took 14 ms this time, against 46 and 54 ms above: a command came 6 ms before
the entry, when four of the box's points were already in the field, while above the command before
the entry came 16-18 ms before it, just too early. `dropped_box`: reactions 80-137 ms inside, gaps
0.159-0.241 m, the least gap 0.105 m, each box in its place's band when it appeared. The monitor's
delay was at most 32 ms.

**See it** (plan S8b): `safety_scenarios dropped_box --speed 1.0` runs the four open-floor cases;
add `--hold 30` to look at each box in RViz before it goes. These runs were headless, so here is
what the bag of `open_floor_tall_inside_1` shows, in sim time from the moment the box appeared:

| Time [ms] | What |
|---|---|
| 0 | The robot drives east along y 6.0 at 1.00 m/s, Nav2's command in the `fast` band. The box appears 0.98 m ahead of `base_footprint`, its face 0.018 m inside the field |
| 45 | The front-left lidar's scan arrives with 62 of the box's points inside the field (the puck's next scan shows it too) |
| 46 | Nav2's next command reaches the monitor on `cmd_vel_mux` |
| 67 | The monitor sends zero for it on `cmd_vel` and publishes STOP `velocity_fields` |
| 815 | The robot stands, 0.40 m further on, 0.257 m from the box |
| 906 | DO_NOTHING: Nav2, which sees the box in its costmap, has slowed its command to 0.30 m/s, band `slow`, and the box stands 0.577 m from the centre, just outside that field's 0.55 m |
| 906-1300 | Nav2's command ramps down and turns left; the robot creeps 0.027 m forward at up to 0.13 m/s |
| 1955 | Nav2 turns the robot in place, left at up to 1.0 rad/s (band `rotate`), to drive round the box. 37 degrees round, its front-right corner comes nearest: 0.151 m, the least gap |

### Every case on one launch (`--all`)

```bash
# Terminal 1: the simulation with Nav2, without windows, the robot on open floor
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false x:=16 y:=6 yaw:=0
# Terminal 2, once every node is active [3]: every case, with the plan's two runs of the box cases
ros2 run warehouse_system_tests safety_scenarios --all --runs 2
# A quick check of the whole chain (about 2 min): one placement or case of each
ros2 run warehouse_system_tests safety_scenarios --all --bearing 0 --height low --speed 1.0 --appear inside --runs 1
```

Stage S9 runs the cases one after the other on one launch, in this order: `coverage`,
`turn_in_place`, `stopping`, `dropped_box`, then `mux_override`. The first four need the robot
standing on open floor, with nothing near it but their own test bodies. `mux_override` drives
the robot away, to `pick_4_07`, so it comes last.

- **The start pose.** Before the first case the tool notes where the robot stands. Each later
  case begins with a Nav2 goal back to that pose. Within 0.15 m and 0.15 rad of it, standing,
  the tool sends no goal and prints `there already`. So a case that ends somewhere else does not
  move the next case's bodies. `stopping` and `dropped_box` drive back to where they started
  at their end anyway.
- **The options** work as they do for one case. `--runs 2` gives `stopping` its default two runs
  and `dropped_box` the two runs that plan S8b asks for (its default is one). `--bearing`,
  `--height`, `--speed` and `--appear` cut the run down, as in the quick check above.
- **The summary table** ends the run, one row per case: the stage that brought the case, its
  checks passed, its parts (placements, cases or the one goal), the verdict, and the numbers its
  limits judge. A case that could not run to its end shows why instead of its numbers, and the
  run goes on with the next case. The exit code is 0 only if every case passes.

**Measured** (2026-12-12, stage S9, the Phase 3b acceptance; headless, 1 ms, the performance
power profile, the robot at x 16, y 6, unloaded, since no tote exists before Phase 4):
`safety_scenarios --all --runs 2` passed every case, 207 of 207 checks, in 21 min 47 s, with
130 MB of bags and an RTF of 0.994 on average. It ended with this table:

```text
Summary: 5 of 5 cases pass
  case           stage  checks  parts             verdict  numbers
  coverage       S7     17/17   16/16 placements  PASS     the post's points per scan from the best lidar: at least 14 (limit 8)
  turn_in_place  S8a    65/65   16/16 placements  PASS     STOP 11-22 ms after the first turn command; yaw at most 0.000 deg (limit 1); clearance at least 0.0200 m
  stopping       S8b    65/65   16/16 cases       PASS     reaction -48 to 54 ms (limit 250), gap standing at least 0.202 m (limit 0.02), least gap 0.202 m
  dropped_box    S8b    57/57   16/16 cases       PASS     inside: reaction 71 to 141 ms (limit 250), gap standing at least 0.157 m (limit 0.02), least gap 0.099 m; beyond: least gap 0.216 m (contact would be 0)
  mux_override   S5     3/3     1 goal            PASS     stood 0.72 s after the first zero (limit 0.8); Nav2 back 0.52 s after the last (limit 0.7); goal SUCCEEDED
```

Each case did what it did on its own launch in its own stage:

- `coverage`: every placement gave the same counts per scan as S7's table above, from 14 to 97
  of the post's points in the best lidar.
- `turn_in_place`: the monitor stopped every turn 11-22 ms after its first command (S8a: 11-29
  ms). The robot did not turn (yaw 0.000°) and stayed 0.0200 m from the post.
- `stopping`: the first zero came between 48 ms before and 54 ms after the box entered the field
  (S8b: -25 to +54 ms), and the robot stood 0.202-0.346 m from the box (S8b: 0.196-0.356 m).
- `dropped_box`, the box 0.02 m inside the field: the first zero came 71-141 ms after the box
  appeared (S8b: 67-142 ms), 33-104 ms of it waiting for a scan, and the robot stood
  0.157-0.251 m from the box; the least gap at any time was 0.099 m (S8b: 0.098 m), again while
  Nav2 turned the robot after the stop. The box 1.0 m beyond: no contact, the least gap 0.216 m;
  Nav2 drove round it to its goal in all four open-floor cases, and in aisle 4 the tool cancelled
  the goal after 15 s, as in S8b.
- `mux_override` started at x 16, y 6, not at the spawn. The override began at 0.96 m/s, 4.7 s
  after the goal was accepted; the robot stood 0.72 s after the first zero command, 0.35 m on,
  none of Nav2's commands reached `cmd_vel` during the zeros, and Nav2 came back 0.52 s after
  the last one (S5: 0.72 s and 0.53 s). The goal succeeded after 19.8 s.
- The load: during the last 90 s, the last `dropped_box` case and `mux_override`, other programs
  on the laptop took 1.5-3.2 cores, and the RTF fell to 0.884 over the worst 10 s and 0.822 over
  2 s. Both cases gave the numbers of the quiet runs before, so the run counts.

### Test bodies: gz_world

`gz_world.World('warehouse')` reaches the running world through Gazebo's own services, with the
gz-transport Python bindings (`gz.transport13`, `gz.msgs10`) that `measure_load` uses as well;
no ROS bridge is involved. Every world of the project loads both systems that serve them
(`warehouse_layout`'s `world.py`):

| Service | Request, answer | System |
|---|---|---|
| `/world/<world>/create` | `EntityFactory`, `Boolean` | UserCommands |
| `/world/<world>/set_pose` | `Pose`, `Boolean` | UserCommands |
| `/world/<world>/remove` | `Entity`, `Boolean` | UserCommands |
| `/world/<world>/scene/info` | `Empty`, `Scene` | SceneBroadcaster |
| `/world/<world>/pose/info` (a topic) | `Pose_V` | SceneBroadcaster |

```python
from warehouse_system_tests import gz_world

world = gz_world.World('warehouse')
world.wait_until_ready()                     # the model list, once Gazebo answers
world.create('test_body_post', gz_world.post_sdf('test_body_post', 0.035, 0.20), 16.4, 6.0)
world.set_pose('test_body_post', 16.0, 6.4)
world.remove('test_body_post')
# A box 0.40 x 0.40 m and 1.70 m tall, made under the floor until it is needed (stage S8b)
world.create('test_body_box', gz_world.box_sdf('test_body_box', 0.40, 1.70), 0.0, 0.0, z=-10.0)
```

What it does, and why (measured with Gazebo Harmonic and Jazzy's gz-transport, stage S7):

- **It waits for the change.** A true answer only means that Gazebo accepted the request; the
  change happens in a later step. So `create()` and `remove()` return once the model list has
  or no longer has the name, and `set_pose()` once the model stands at the new pose, within 1 mm
  and 1 mrad. Each took about 0.1 s.
- **Poses come from `pose/info`.** `scene/info` keeps the pose a model was created with: after a
  `set_pose()` it still shows the old one.
- **It never asks while it listens.** The first request to a service waits for gz-transport's
  discovery, and while the process subscribes to any gz topic, such a request got no answer at
  all (3 s timeouts, against 0.2 s without the subscription). So `wait_until_ready()` asks first,
  and `set_pose()` subscribes to `pose/info` only after Gazebo has answered.
- **The bodies are visual only and static.** `gpu_lidar` renders visuals, so the lidars see them;
  the physics engine does not, so a body never pushes the robot. With a collision, the post at
  90° would overlap the left wheel, whose collision sphere reaches 0.275 m out. `set_pose()`
  moves static models too.
- **Names.** Every body a scenario makes is called `test_body_...`; each case that makes bodies
  removes those an interrupted run left behind before it starts, and says so.
- **The partition.** gz-transport finds the simulation through `GZ_PARTITION`, so the tool needs
  the simulation's (an unset one is a partition too, the default).
