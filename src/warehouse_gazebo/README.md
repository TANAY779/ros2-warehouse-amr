# warehouse_gazebo

Gazebo Harmonic side of the simulation: worlds, spawning a robot, and the bridge between gz
transport topics and ROS topics. Two worlds: `empty` (Phase 1) and `warehouse`, which
`warehouse_layout` generates from its `layout.yaml`. Gazebo runs with or without its window
(`gz_gui`) and, for one launch, with a 2 or 5 ms physics step (`physics_step`).

Normally you do not start these files yourself: `warehouse_bringup/launch/sim.launch.py`
includes them.

## Files

| File | What it does |
|---|---|
| `worlds/empty.sdf` | Ground plane, sun and the Gazebo systems the robot needs (below). `sim.launch.py` spawns the robot at the origin |
| `worlds/warehouse.sdf` | The 30 x 20 m warehouse: the same physics and systems, plus 31 static models (walls, shelf rows, packing station, docks, fixtures, fence, floor paint). `sim.launch.py world:=warehouse` spawns each robot at its spawn pose from the location registry generated with it (warehouse_bringup README, "Where the robot spawns"). **Generated, do not edit:** change `warehouse_layout/config/layout.yaml` and run `ros2 run warehouse_layout generate` from the workspace root (warehouse_layout README, "Generated files") |
| `launch/gazebo.launch.py` | World scope: starts `gz sim` with a world and bridges `/clock` once per world. Arguments: `world`, `headless` and `gz_gui` ([Gazebo without its window](#gazebo-without-its-window-gz_gui)), `physics_step` ([The physics step](#the-physics-step-physics_step)) |
| `launch/spawn_robot.launch.py` | Robot scope: spawns a robot from its `robot_description` topic (`ros_gz_sim create`) and starts its bridge. Include it inside the robot's namespace |
| `config/robot_bridge.yaml` | The topics bridged per robot: the three scans `scan`, `scan_corner_fl` and `scan_corner_rr` (SENSOR_DATA QoS) and `ground_truth/odom` |

## Systems in the world

A world that lists any `<plugin>` loads only those systems, so every one the robot relies on
is listed in `worlds/empty.sdf` (and in the generated `worlds/warehouse.sdf`):

| System | Why |
|---|---|
| `gz-sim-physics-system` | Rigid-body dynamics (DART), 1 ms steps (`physics_step` runs a copy of the world with 2 or 5 ms) |
| `gz-sim-user-commands-system` | The create/remove services that `ros_gz_sim create` uses to spawn the robot |
| `gz-sim-scene-broadcaster-system` | Publishes the scene for the GUI and the rendering sensors |
| `gz-sim-sensors-system` (`ogre2`) | Renders the `gpu_lidar` scanners (three per robot since Rev C) |
| `gz-sim-imu-system` | Computes the IMU data |

The robot brings two more systems in its URDF (`hardware:=gz`): `gz_ros2_control-system`
(runs the controller manager inside Gazebo) and `gz-sim-odometry-publisher-system` (ground
truth).

## Topics

gz transport topics are global, so the robot description prefixes all of them with the robot
namespace (`/robot1/scan`, `/robot1/imu`, `/robot1/ground_truth/odom`, plan R12). The bridge
runs inside the robot's namespace with `expand_gz_topic_names: true`: it expands the relative gz
topic names of `config/robot_bridge.yaml` with its own namespace, exactly like ROS names, so
`scan` means `/robot1/scan` on both sides. One file therefore serves every robot.

| ROS topic (in `/robot1`) | gz topic | Type | QoS |
|---|---|---|---|
| `scan` | `/robot1/scan` | `sensor_msgs/LaserScan` | SENSOR_DATA (best effort, depth 5) |
| `scan_corner_fl` | `/robot1/scan_corner_fl` | `sensor_msgs/LaserScan` | SENSOR_DATA |
| `scan_corner_rr` | `/robot1/scan_corner_rr` | `sensor_msgs/LaserScan` | SENSOR_DATA |
| `ground_truth/odom` | `/robot1/ground_truth/odom` | `nav_msgs/Odometry` | reliable |
| `/clock` (no namespace) | `/clock` | `rosgraph_msgs/Clock` | reliable |

The scans are best effort because a late scan is worth nothing: a subscriber must not ask for
reliable delivery, or it gets none (RViz: Reliability Policy "Best Effort"). `scan` is the
puck's, which AMCL also reads; the corner lidars' two scans (Rev C) go to the costmaps and the
collision monitor only. Measured with `ros2 topic hz` (headless, stage S7): 9.998 Hz
(`scan_corner_fl`), 9.990 Hz (`scan_corner_rr`) and 9.983 Hz (`scan`) over 100 scans each.

The IMU and the wheels are not bridged: they go through `gz_ros2_control`. Inspect the gz side
with `gz topic -l` and `gz topic -e -t /robot1/scan` (in the same `GZ_PARTITION` as the
simulation, if you set one).

## Why `gz sim` is started directly

`ros_gz_sim`'s `gz_sim.launch.py` starts `gz sim` through a shell (`shell=True`). A SIGINT from
`ros2 launch` then stops only the shell, and the Gazebo server keeps running in the background
with its controller manager, which confused every later run in the same ROS domain. Ctrl-C in a
terminal hides the problem, because the terminal signals the whole process group. So
`gazebo.launch.py` runs `gz sim` itself (no shell), and Gazebo receives the signal directly. The
plugin path Gazebo needs (`GZ_SIM_SYSTEM_PLUGIN_PATH`) comes from the ROS environment, set by
`gz_ros2_control`'s setup hook.

## Running

```bash
ros2 launch warehouse_gazebo gazebo.launch.py world:=empty            # server + GUI
ros2 launch warehouse_gazebo gazebo.launch.py world:=warehouse        # the warehouse
ros2 launch warehouse_gazebo gazebo.launch.py headless:=true          # server only
ros2 launch warehouse_gazebo gazebo.launch.py world:=warehouse physics_step:=0.002   # 2 ms steps
```

`headless:=true` runs only the server, with `--headless-rendering`: the scanner still renders
through EGL without a display (fine on an Intel iGPU). Set `GZ_PARTITION` to keep two
simulations on one machine apart. A `world` that has no file in `worlds/` stops the launch
before Gazebo starts, with the list of worlds.

## Gazebo without its window (`gz_gui`)

`gz sim` with a window is three processes: the one launch starts, which forks `gz sim server`
(physics, sensors, and the controller manager inside it) and `gz sim gui` (the window). With `-s`
it runs only the server, in one process. `gz_gui:=false` and `headless:=true` both start it that
way, `gz sim -s --headless-rendering`. In this file the two mean the same; `sim.launch.py`
forwards both, and there `headless:=true` also turns RViz off while `gz_gui:=false` keeps it.

Why: the window draws the 3D scene all the time on the laptop's integrated GPU. With it, one robot
ran at a real-time factor of 0.92 instead of 1.00, the GPU 85 % busy; RViz costs about 0.7 of a
core and 2-3 % of the GPU (`docs/research/PC_ASSESSMENT.md`, section 5.7). Use the window for a
quick look, RViz for anything longer.

See it:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse gz_gui:=false
# in a second terminal:
pgrep -af "gz sim"    # one line: gz sim -s --headless-rendering -r -v 2 .../worlds/warehouse.sdf
pgrep -c rviz2        # 1
```

Without `gz_gui:=false`, `pgrep -af "gz sim"` lists three lines: `gz sim -r -v 2 ...`,
`gz sim server` and `gz sim gui`.

## The physics step (`physics_step`)

Gazebo moves the world forward in fixed steps of `<max_step_size>`: 1 ms in both worlds. After
every step it publishes `/clock`, so at 1 ms every node on sim time receives 1000 clock messages
a second, whether it needs them or not: an idle C++ node pays 0.045 of a core for that, a Python
node 0.27 (`docs/research/PC_ASSESSMENT.md`, section 5.4). A larger step means fewer steps and
fewer clock messages, but coarser physics. Plan stage S4 measured whether the robot still drives,
localizes and navigates as well at 2 or 5 ms. It navigates as well, but its odometry does not, so
the world files keep 1 ms ([below](#stage-s4-1-2-and-5-ms-compared)).

`physics_step:=0.001`, `0.002` or `0.005` (seconds) runs one launch with that step: the world
file is copied, with the new `<max_step_size>` and its physics profile renamed (`2ms`), into the
launch's log directory (the one launch names at the start, "All log files can be found below
..."), and Gazebo loads the copy. The launch says so:

```text
[INFO] [launch.user]: Gazebo steps the physics every 2 ms (physics_step): it loads /home/<you>/.ros/log/2026-11-13-11-11-44-460715-<host>-106501/warehouse_2ms.sdf
```

**Only steps that divide 10 ms.** The controller manager (`update_rate: 100` in
`controllers.yaml`) and the IMU (100 Hz in `robot.yaml`) work every 10 ms. With a step that divides
10 ms, every control cycle and every IMU sample falls on a physics step; with 4 ms they would fall
between steps (10 ms is 2.5 steps), so neither could keep its 10 ms period exactly (ROS 2 skill,
`simulation.md` section 9, "Physics step size vs sensor update rate"). The lidar's 100 ms is a
multiple of all three. 2.5 ms and 10 ms divide 10 ms too, but Phase 3 compares only 1, 2 and 5 ms
(plan question Q5). Any other value stops the launch before Gazebo starts:

```text
[ERROR] [launch]: Caught exception in launch (see debug for traceback): physics_step:=0.004 is refused. Use 0.001, 0.002 or 0.005 (seconds): these divide the 10 ms period of the controller manager and the IMU, so every control cycle and every IMU sample falls on a physics step (10 ms would be 2.5 steps of 4 ms). Leave physics_step empty to keep the step in the world file.
```

**Measured standing still** (stage S1) on 2026-11-13 with `warehouse_system_tests`'
`measure_load`: the robot standing in the warehouse, headless, 60 s per step, on mains with the
balanced power profile. The step is what Gazebo reported (the change of sim time over the change
of its iteration count):

| `physics_step` | Step measured | RTF mean / worst 10 s | Gazebo server (cores) | Everything the launch runs (cores) |
|---|---|---|---|---|
| empty (the world's 1 ms) | 1.000 ms | 1.000 / 0.999 | 1.57 | 2.31 |
| `0.002` | 2.000 ms | 1.000 / 1.000 | 1.18 | 1.73 |
| `0.005` | 5.000 ms | 1.000 / 1.000 | 0.78 | 1.11 |

The cores depend on the CPU's clocks, which depend on the power profile. The PC assessment
measured Gazebo at 0.70 cores at 1 ms with the performance profile (P-cores at 3.2 GHz); these
runs had the balanced profile (P-cores 2.0-2.6 GHz, most of the work on the slower E-cores), and
every process cost 2-3 times as much, which points at the clocks rather than at Gazebo. The two
profiles have not been compared on one day, so compare steps under one profile.

See it:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse headless:=true physics_step:=0.005
# in a second terminal, after the robot has spawned:
ros2 run warehouse_system_tests measure_load --world warehouse --duration 30   # "physics step 5.000 ms"
```

### Stage S4: 1, 2 and 5 ms compared

Stage S4 of the Phase 3 plan chose the step by a rule written down before the runs (plan question
Q5 (a), decision P3-D23): adopt the largest step, 5 ms first and then 2 ms, at which

- odometry stays under 1 % on every straight of 10 m or more and under 2 % on every turn in place
  of 80° or more, on each of three drives, for the wheels and for the EKF (`evaluate_localization
  --odometry`);
- the IMU's σ stays within ±20 % of `robot.yaml` on every axis;
- AMCL passes against 1 ms: every drive converges within 2 m and then stays under 0.10 m, and the
  95th percentile of the three drives' errors, pooled, is at most 0.01 m above 1 ms's;
- at least as many of goals 1-20 of the frozen goal set succeed as at 1 ms, minus one;
- the real-time factor is at least 0.99.

**The runs**, on 2026-11-28 and just after midnight, each from a fresh launch with
`physics_step:=` set (1 ms as well), headless, with the robot at its spawn, the laptop on mains
with the performance power profile and nothing else running, under `systemd-inhibit`:

- per step, three drives of Phase 2's acceptance route: `localization:=amcl`, then
  `drive_route --route survey --speed 0.5 --settle 30 --initial-pose-offset 0.3 -0.3 8`, recorded
  in sim time without `/clock` and scans, then `evaluate_localization --odometry`;
- per step, one navigation run: `navigation:=true`, then `nav_benchmark --goals 20` and
  `evaluate_navigation`;
- `measure_load` through every run. Each run reported exactly the step it was given.

Four drives did not count and were driven again: in one, `measure_load` never started (a mistake
in the script that ran the drives); in two, Gazebo was stopped from outside, by another simulation
started on the laptop; in one, other programs took up to 8.9 cores for a minute.

| | 1 ms | 2 ms | 5 ms |
|---|---|---|---|
| Odometry, worst drive: wheels, straights / turns | 0.004 % / 0.012 % | 0.010 % / 0.013 % | 0.025 % / 0.040 % |
| Odometry, worst drive: EKF, straights / turns | 0.249 % / 0.191 % | 1.429 % / 0.154 % | 13.243 % / 0.128 % |
| IMU σ against `robot.yaml`, every axis of every drive | 0.98-1.02 | 0.98-1.03 | 0.98-1.03 |
| AMCL: convergence, worst drive | 1.58 m | 132.3 m (the others 0.73 and 1.18 m) | none within 2 m: four never converged, one after 170.5 m |
| AMCL: largest error after convergence, per drive | 0.073, 0.083, 0.066 m | 0.087, 0.111 (after the first 2 m), 0.086 m | none converged; after the first 2 m: 0.76, 0.93, 1.24, 1.10, 1.27 m |
| AMCL: 95th percentile of the drives' errors, pooled | 0.053 m | 0.054 m (one drive after the first 2 m) | 0.845 m (after the first 2 m) |
| Goals 1-20: succeeded / mean time / `Start occupied` | 20 of 20 / 22.3 s / 0 | 20 of 20 / 22.4 s / 0 | 20 of 20 / 22.5 s / 0 |
| Goals 1-20: end error by ground truth, mean / largest | 0.060 / 0.150 m | 0.060 / 0.150 m | 0.133 / 0.315 m |
| Held command age p99.9 / max | 0.081 / 0.082 s | 0.082 / 0.082 s | 0.080 / 0.085 s |
| RTF mean (worst 10 s), lowest run | 1.000 (0.994) | 1.000 (0.990) | 1.000 (0.999) |
| Cores with Nav2 (goals 1-20): Gazebo / `nav2_container` / run | 1.02 / 1.03 / 2.96 | 0.59 / 0.62 / 1.77 | 0.41 / 0.47 / 1.28 |
| Cores on the drives (mean): Gazebo / run | 0.84 / 1.90 | 0.56 / 1.24 | 0.37 / 0.76 |

The navigation runs judge goals as Nav2 does, by AMCL's estimate; the end error is ground truth's
distance from the goal pose. "Run" is everything the launch and the tools ran (`measure_load`'s
run total). MPPI, an optional part of the stage, was not run.

**The decision: the world files keep 1 ms.**

| The rule, in its order | 5 ms | 2 ms |
|---|---|---|
| Odometry, every drive | fails: the EKF's worst straight was 10.8-13.2 % in each of the five drives | fails: the EKF's worst straight was 1.075 % and 1.429 % in two of the three drives (0.515 % in the third) |
| IMU σ | passes | passes |
| AMCL against 1 ms | fails: no drive converged within 2 m | fails: in one drive the error rose to 0.111 m after it had converged, so by the rule it converged only after 132.3 m (pooled p95 0.054 m against 0.053 m) |
| Goals 1-20, at least 19 | passes: 20 | passes: 20 |
| RTF at least 0.99 | passes: 1.000 | passes: 1.000 |

Neither larger step passes, so 1 ms stays and Phase 9 starts from this table. At 5 ms Nav2 still
reached all twenty goals by its own judgement, but by ground truth it stopped up to 0.315 m from
them, against 0.150 m at 1 ms: it judges with AMCL's estimate, and AMCL was off, by up to
0.211 m during the goals and by more than 0.10 m for 13 % of its poses (at most 0.083 m at 1 ms
and 0.081 m at 2 ms). No goal failed at 5 ms, so the plan's look at each failed goal had nothing
to examine.

The repeat rule added two drives at 5 ms, where the largest errors of the first three drives lay
0.48 m apart; at 1 and 2 ms they lay 0.017 m and 0.025 m apart, within the rule's 0.03 m. The
2 ms drive whose AMCL error rose again had short bursts of load from other programs (up to
4.2 cores for a few seconds, the RTF at least 0.990 over every 10 s). It counts, and the decision
does not rest on it: the first 2 ms drive, without such bursts, failed on odometry as well. The
1 ms numbers agree with earlier runs at 1 ms: the stall fix's six runs of goals 1-20 (20 of 20
each, held command age p99.9 0.081 s, RTF 0.990-1.000) and Phase 2's two AMCL acceptance drives
(converged after 0.78 and 1.22 m, then at most 0.092 and 0.090 m off).

**Why the odometry fails: the controllers' update stamps.** Gazebo runs the controller manager
(inside `gz_ros2_control`) every 10 ms of physics, but the stamp each update gets comes from the
controller manager's ROS clock, which follows `/clock` and so can be one physics step off (Phase 1
report, "What the numbers say"). The IMU messages carry those stamps (`imu_sensor_broadcaster`
publishes at every update), so the intervals between them show it, measured on the drives above:

| Step | Update intervals of exactly 10 ms | The others | Speed read too high: expected / measured |
|---|---|---|---|
| 1 ms | 90-94 % | 9 or 11 ms | +0.06 to +0.10 % / +0.07 to +0.14 % |
| 2 ms | 70-88 % | 8 or 12 ms | +0.50 to +1.27 % / +0.33 to +1.14 % |
| 5 ms | 61-71 % | 5 or 15 ms | +9.8 to +13.1 % / +10.3 to +12.5 % |

`diff_drive_controller` computes its speed as the wheels' travel in one update, always 10 ms of
physics, divided by the stamp interval, so an interval one step short reads high by more than one
a step long reads low: at 5 ms a 5 ms interval doubles the speed, a 15 ms one takes off a third.
"Expected" is that average, mean(10 ms / interval) - 1; "measured" is the forward speed on
`odom/wheel` against ground truth while the robot cruised at 0.5 m/s. The wheel odometry's own pose
adds up wheel positions and stays within 0.04 %; the EKF integrates the speed, so its
straights come out long by about as much, and AMCL, which moves its particles by the EKF's motion
and is tuned for odometry that drifts 0.03 % (`alpha1`-`alpha4` 0.02, `warehouse_navigation`
README), cannot follow 11 %. The physics itself is not the problem: wheel odometry, the IMU and
the goals pass at every step.

**What a larger step would need.** A speed that does not depend on those stamps. Candidates, not
tried: `diff_drive_controller` with `position_feedback: false` (speed from the wheels' velocities,
not from their travel over the stamp interval), or the EKF fusing the wheel odometry's pose
instead of its speed. After such a change the same runs can decide again, for example before
Phase 9. What is at stake, from the runs above: with Nav2, 1.28 cores for everything at 5 ms and
1.77 at 2 ms, against 2.96 at 1 ms; on the drives, `drive_route`, a Python node on sim time that
receives every `/clock` message, cost 0.11 cores at 5 ms, 0.22 at 2 ms and 0.40 at 1 ms.

## Checking a change

Nothing checks these files automatically
([ADR-008](../../docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)), and Gazebo
itself does not catch mistakes in them early: `gz sdf -k` calls a world with a misspelt system
name `Valid.`, a bridge entry for a gz topic that nothing publishes simply bridges nothing, and
the bridge skips an entry with a misspelt ROS type after only a warning. After editing a world
or `config/robot_bridge.yaml`, start the simulation and check that the data arrives:

```bash
ros2 launch warehouse_bringup sim.launch.py headless:=true
# in a second terminal:
ros2 topic hz /robot1/scan                                          # about 10 Hz
ros2 topic hz /robot1/scan_corner_fl                                # about 10 Hz, also _rr
ros2 topic echo /robot1/ground_truth/odom --once --field pose.pose.position
```

and read the launch output for warnings from the bridge. In Gazebo's own conversion of the
URDF (`gz sdf -p`, the conversion that spawning does) both casters must keep friction 0.

**Gazebo sometimes hangs on shutdown.** About one run in 15 (measured in Phase 1), the Gazebo
server ignores SIGINT and SIGTERM after Ctrl-C, and launch kills it (exit code -9). This is the
upstream bug [gazebosim/gz-sim#4173](https://github.com/gazebosim/gz-sim/issues/4173) (Harmonic
with a `gpu_lidar`, headless): gz-common's signal handler stops the Sensors system from inside
an interrupted gz-transport publish, and the render thread deadlocks.
