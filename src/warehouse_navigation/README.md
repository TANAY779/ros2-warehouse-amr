# warehouse_navigation

Localization and navigation of the warehouse AMR. Phase 1 adds the odometry EKF; Phase 2 makes
a map of the warehouse with slam_toolbox and localizes on it with AMCL; Phase 3 adds Nav2, which
drives the robot to a goal pose ([below](#navigation-with-nav2-phase-3)), keeps it out of the
keep-out zones and slows it down in the speed zones ([below](#keep-out-and-speed-zones)); docking
follows in Phase 5.

## Files

| File | What it does |
|---|---|
| `config/ekf.yaml` | `robot_localization` EKF parameters (key `/**/ekf_filter_node`, so it works in any namespace) |
| `launch/ekf.launch.py` | Starts `ekf_node` as `ekf_filter_node` and remaps its output `odometry/filtered` to `odom`. Include it inside the robot's namespace together with the `/tf` remaps, as `warehouse_bringup/launch/robot.launch.py` does |
| `config/slam_toolbox.yaml` | slam_toolbox's parameters: its own sample with our changes marked ([below](#slam_toolbox-what-changed-and-why)) |
| `config/amcl.yaml` | AMCL's parameters, and those of its lifecycle manager `lifecycle_manager_localization` |
| `config/map_server.yaml` | `map_server`'s parameters, and those of its lifecycle manager `lifecycle_manager_map` |
| `launch/slam.launch.py` | Robot scope: slam_toolbox (`async_slam_toolbox_node`), configured and activated by launch events. Include it in the robot's namespace after the `/tf` remaps, like the EKF (`robot.launch.py localization:=slam` does) |
| `launch/localization.launch.py` | Robot scope: `amcl` and `lifecycle_manager_localization`. `x`, `y`, `yaw`: AMCL's initial pose in the map frame (`robot.launch.py localization:=amcl` passes the spawn pose). `container`: empty (the default) starts both as nodes of their own; the full name of a running component container loads both into it (`navigation.launch.py` does) |
| `launch/map_server.launch.py` | System scope: `map_server` and `lifecycle_manager_map` in `/`, serving the `map:=` file on `/map` (default `maps/warehouse.yaml`). Refuses a map file that does not exist before it starts anything |
| `maps/` | The warehouse map AMCL uses, with a README that says how it was made ([maps/README.md](maps/README.md)) |
| `masks/` | The keepout and speed masks of the costmap filters (Phase 3b), which `ros2 run warehouse_layout generate` writes from `layout.yaml`; do not edit them ([masks/README.md](masks/README.md)) |
| `config/costmap_filters.yaml` | The parameters of the zones' servers: a mask server and a filter info server per mask, and `lifecycle_manager_filters`. Keys `/**/<name>`, so they match in the container |
| `launch/costmap_filters.launch.py` | System scope: one process, `filter_container` (a `component_container_isolated`), with the six servers and `lifecycle_manager_filters`, serving the three masks and their filter info on latched, absolute topics. `masks`: the folder of `keepout_global.yaml`, `keepout_local.yaml` and `speed.yaml` (default `masks/`); refuses a folder that lacks one, before it starts anything. `warehouse_bringup`'s `sim.launch.py navigation:=true` includes it ([Keep-out and speed zones](#keep-out-and-speed-zones)) |
| `config/nav2_params.yaml` | Nav2's parameters: the ten servers that `nav2_bringup`'s `navigation_launch.py` starts, and both costmaps with their zone filters. In Nav2's own style (plain node keys such as `controller_server:`, and `<robot_namespace>`), with the reason for every changed value next to it |
| `behavior_trees/` | `navigate_to_pose.xml` and `navigate_through_poses.xml`: Nav2's two default behaviour trees without the recovery that drives the robot backwards, and with 100 ms for each costmap clear |
| `launch/navigation.launch.py` | Robot scope: Nav2 and AMCL in one process, `nav2_container`. Processes `params_file` (default `config/nav2_params.yaml`), starts the container with it, loads AMCL through `localization.launch.py` and the Nav2 servers through `navigation_launch.py`, and starts `speed_limit_guard` next to it. `namespace`, `use_sim_time`, `x`, `y`, `yaw` as for AMCL. `robot.launch.py navigation:=true` includes it |
| `scripts/speed_limit_guard` | Robot scope, a Python node of its own: passes the speed zones' limit from the SpeedFilter (`speed_limit_raw`) on to the controller (`speed_limit`), and never a value that is no zone's limit, such as the 30 m/s a clear of the local costmap can make the filter send (stage S6c, [What a clear does to the speed limit](#what-a-clear-does-to-the-speed-limit)) |

## The EKF (plan D3)

| | |
|---|---|
| Inputs | `odom/wheel` (from `diff_drive_controller`): forward speed vx, sideways speed vy and yaw rate. `imu` (from `imu_sensor_broadcaster`): yaw rate |
| Why vy | A diff drive cannot slide sideways, so the controller always reports vy = 0, with a small variance. That zero is a real measurement. Without it nothing observes vy: standing still in Gazebo, the y variance of the output reached about 4e4 m² after 30 s and 7e5 m² after a minute (with it: 2-3 m², like x). Such a covariance is useless to RViz and to later fusion (AMCL, Phase 2). robot_localization's configuration guide recommends fusing it |
| Not fused | The IMU orientation: Gazebo reports the true orientation without noise, which would make localization look better than a real robot could manage. Accelerations: not needed for a planar robot at warehouse speeds |
| Mode | `two_d_mode: true`: z, roll and pitch stay zero |
| Outputs | `odom` (`nav_msgs/Odometry`, 50 Hz) and the transform `odom -> base_footprint` on the robot's `tf`. Nothing else publishes this transform: the controller runs with `enable_odom_tf: false` (plan R5) |

The filter weighs its inputs by their covariances: wheel yaw rate variance 0.01 (from
`controllers.yaml`) against IMU yaw rate variance 4e-6 (σ² of the simulated gyro), so the IMU
dominates the heading while the wheels give the speed.

Measured in Gazebo (Phase 1 acceptance test, 15 runs): over 10.4 m straight the EKF's end point
is within 0.1-0.4 % of ground truth, and over a 370° turn in place its heading is within 0.05 %.
The wheel odometry alone does better in simulation (0.01 % and 0.00 %). The EKF integrates the
controller's reported twist, and in Gazebo that twist reads about 0.2 % high (1.002 m/s at a
true 1.000 m/s): the controller manager's update stamps jitter between 9 and 11 ms, and the
controller computes speed as position change / stamp interval. Each update covers 10 ms of
physics, so a 9 ms interval reads 11 % high and an 11 ms one only 9 % low: the jitter pushes
the average up. The controller's own pose integrates the wheel positions and is unaffected.
The stamps jitter by one physics step, so a larger step makes this worse: with 2 ms steps the
reported speed read 0.33-1.14 % high and with 5 ms steps 10.3-12.5 %, and the EKF's straights
failed Phase 1's 1 % limit, which is why the world files keep 1 ms (stage S4,
[warehouse_gazebo README](../warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)).
Removing the IMU does not change the error. On mock hardware the EKF ends close to the wheel
odometry once the robot stops: 0.01-15 mm apart after eight short drives of 0.3-0.7 m.

**Mock hardware caveat.** With `hardware:=mock` the IMU reports its initial values (zero yaw
rate), and the EKF trusts the IMU's yaw rate far more than the wheels'. In mock mode the EKF
follows straight motion but not turns: mock hardware tests wiring, not localization.

The EKF starts with every robot (`ros2 launch warehouse_bringup sim.launch.py`). To watch it:

```bash
ros2 topic echo /robot1/odom --field pose.pose
ros2 topic echo /diagnostics     # the EKF's status; diagnostic topics are global (plan §2.3)
```

## Mapping and localization (Phase 2)

The EKF knows how far the robot has driven since it started, and that estimate drifts. Mapping
and localization tie the robot to the warehouse itself:

- **SLAM** (simultaneous localization and mapping, slam_toolbox) builds the map while it works
  out where the robot is. It keeps a graph: each node is a robot pose with the scan taken there,
  each edge says how two poses relate (from odometry, or from matching their scans). When the
  robot comes back to a place it has seen, a *loop closure* adds an edge between the old and the
  new pose, and the Ceres optimizer moves every pose so that all edges fit as well as possible.
  The map is drawn from the corrected poses and their scans.
- **Localization** (AMCL, adaptive Monte Carlo localization) uses a finished map and does not
  change it. It keeps 500 to 2000 guesses of the pose (particles), moves them with the odometry
  plus some noise, and weighs each by how well the scan, seen from it, lines up with the map's
  walls. Unlikely guesses die out, so the cloud tightens around the true pose.

Pick one with `localization:=none|slam|amcl` in `warehouse_bringup`'s `sim.launch.py` or
`robot.launch.py`. Never both: each publishes `map -> odom`.

### Frames

```text
map --(slam_toolbox or AMCL)--> odom --(EKF)--> base_footprint --(robot_state_publisher)--> ...
```

`odom -> base_footprint` is smooth but drifts. `map -> odom` is the correction: slam_toolbox or
AMCL computes where the robot is on the map, and publishes the transform that puts the drifting
`odom` frame in the right place. All of it goes to the robot's own `/robot1/tf`.

The map frame is the Gazebo world frame, with its origin at robot1's spawn pose (plan P2-D2).
slam_toolbox starts its map where the robot starts, so a map made with robot1 lines up with
the world and with the layout, with no correction step. Make maps with robot1.

### Scopes and topics

| Scope | Nodes | When |
|---|---|---|
| System (`/`) | `map_server`, `lifecycle_manager_map` | `localization:=amcl` or `navigation:=true`: one map for every robot (plan D20) |
| System (`/`) | `filter_container`: three mask servers, three filter info servers, `lifecycle_manager_filters` | `navigation:=true`: one set of zones for every robot (stage S6b, [below](#keep-out-and-speed-zones)) |
| Robot (`/robot1`) | `slam_toolbox` | `localization:=slam` |
| Robot (`/robot1`) | `amcl`, `lifecycle_manager_localization` | `localization:=amcl`: one AMCL per robot. With `navigation:=true` the same two run inside Nav2's container ([below](#navigation-with-nav2-phase-3)) |

| Topic | From -> to | QoS |
|---|---|---|
| `/robot1/scan` | Gazebo bridge -> slam_toolbox, AMCL, RViz | best effort (sensor data) |
| `/map` (and `/map_metadata` from slam_toolbox) | slam_toolbox or map_server -> AMCL, RViz, `map_saver_cli` | reliable, transient local, depth 1: a subscriber that starts later still gets the map, once |
| `/robot1/tf` | `map -> odom` from slam_toolbox or AMCL | as the EKF's |
| `/robot1/amcl_pose` | AMCL -> RViz, bags | reliable, transient local; published after each filter update |
| `/robot1/particle_cloud` | AMCL -> RViz | best effort |
| `/robot1/initialpose` | RViz's "2D Pose Estimate" -> AMCL | AMCL listens best effort and volatile. Send a pose once AMCL is active: before that it is lost, or replaced by the launch's initial pose at activation |

The scan and `initialpose` are relative names in the parameter files, so they resolve in the
robot's namespace. The map is absolute (`/map`) everywhere: AMCL's default `map` would resolve to
`/robot1/map`, where nothing publishes, and AMCL would wait for a map forever.

### Lifecycle: who starts what

All three are lifecycle nodes: they start *unconfigured* and do nothing until someone asks them
to *configure* (read parameters, create publishers) and then to *activate* (start working).

- **slam_toolbox** is started by launch events in `slam.launch.py`, the way slam_toolbox's own
  `online_async_launch.py` does it: a configure request at start-up, and an event handler that
  sends the activate request once the node reports `inactive`. No lifecycle manager and no bond
  (plan P2-D8): a long loop-closure optimization could delay a heartbeat, and a manager would
  then shut the mapping down.
- **map_server** and **AMCL** each have a Nav2 lifecycle manager (`autostart: true`) that
  configures and activates them, then watches them through a *bond*: both sides send
  heartbeats, and if one stops for `bond_timeout` (4 s), the manager brings the nodes down and
  waits up to 10 s for them to come back. The manager reaches its nodes by relative names, and
  the bond topic is relative too (`/robot1/bond`), so each manager stays within its scope.

Measured without Gazebo (wall time, 2026-11-06): slam_toolbox active 0.7 s after the launch
started, `map_server` 0.6 s, AMCL 0.8 s. In Gazebo (2026-11-07 and 2026-11-08; wall clock,
polled with `ros2 lifecycle get`, so the tool's own start-up is included): slam_toolbox
1.5-1.7 s, `map_server` 1.5-1.7 s, AMCL 2.4-4.9 s.

### slam_toolbox: what changed and why

`config/slam_toolbox.yaml` is slam_toolbox 2.8.5's `mapper_params_online_async.yaml` with these
changes. The whole sample is written out, because a key left out does not fall back to the
sample's value but to the value built into the node, and several of those differ (for example
`minimum_distance_penalty`: 0.05 built in, 0.5 in the sample).

| Key | Sample | Ours | Why |
|---|---|---|---|
| `scan_topic` | `/scan` | `scan` | relative: `/robot1/scan` |
| `map_name` | (not listed) | `/map` | the built-in value, written out: the one shared map |
| `use_lifecycle_manager` | (not listed) | `false` | the built-in value, written out: launch events, no bond |
| `use_map_saver` | `true` | `false` | maps are saved with `map_saver_cli` |
| `map_update_interval` | 5.0 s | 2.0 s | the map grows smoothly in RViz and in the time-lapse |
| `enable_interactive_mode` | `true` | `false` | no interactive markers for editing the graph |
| `minimum_travel_distance`, `minimum_travel_heading` | 0.5 m, 0.5 rad | 0.3 m, 0.3 rad | more graph nodes in the 4-5 m aisles |
| `loop_search_maximum_distance` | 3.0 m | 2.0 m | 3.0 m reaches into the next aisle, 2.7 m away: a false loop closure would merge two aisles (plan risk R2-1) |
| `loop_match_minimum_response_fine` | 0.45 | 0.5 | fewer false loop closures between look-alike aisles |
| `fine_search_angle_offset` | 0.00349 rad (0.2°) | 0.00087 rad (0.05°) | despite the name, the angle step of the fine scan match, which searches ±1° (half of `coarse_angle_resolution`) around the coarse match. With 0.2° steps it cannot correct a heading error under about 0.1° (half a step), and the map took on the EKF's heading drift ([maps/README.md](maps/README.md)) |
| `min_laser_range` | 0.0 | (removed) | slam_toolbox 2.8.5 never reads it; the shortest range comes from each scan's `range_min` (0.10 m from `robot.yaml`) |

`max_laser_range` stays 20.0 m, the lidar's range in `robot.yaml`. `mode: mapping` stays too:
the Ceres plugin reads it.

### AMCL: what changed and why

`config/amcl.yaml` lists only some keys; every other one keeps AMCL's built-in default, which
for AMCL equals Nav2's sample (`nav2_bringup/params/nav2_params.yaml`). Changed from the sample:

| Key | Sample | Ours | Why |
|---|---|---|---|
| `map_topic` | (not listed; built in: `map`) | `/map` | the one shared map (above) |
| `laser_max_range` | 100.0 m | -1 | use the scan's own 20 m from `robot.yaml`, as `laser_min_range: -1` already does; 100 m belongs to another robot's lidar |
| `set_initial_pose` | (not listed; built in: `false`) | `true` | start at the spawn pose from the launch, where the robot stands |
| `max_beams` | 60 | 240 | weigh every third of the 720 rays. With 60, too few beams hit rack ends and end walls to fix the robot's place along an aisle |
| `alpha1`-`alpha4` | 0.2 | 0.02 | the odometry noise. 0.2 suits wheels that slip: each 0.25 m update scattered the particles by about 0.11 m and 6°, while the EKF here drifts about 0.03 % of the distance. The cloud stayed 0.15-0.45 m wide and the estimate wandered up to 0.26 m off. Real robots need larger values |

Both tuned values come from the evaluation (plan F7), one parameter at a time: `max_beams` first,
then the odometry noise. To compare settings on identical input, the recorded scans and
odometry of a drive were played back through AMCL (`ros2 bag play --clock`) with each setting.
AMCL's random numbers repeat from start to start: replayed with the live run's settings, it
published exactly the live run's poses (464 of 464 identical).

| Setting (240 beams unless noted) | Largest error after convergence |
|---|---|
| Nav2's 60 beams, alpha 0.2 | 0.26 m; 141 poses over 0.10 m, a third of them |
| alpha 0.2 | 0.19 m |
| alpha 0.05 | 0.09-0.10 m; over 0.10 m in one of the four drives |
| alpha 0.02 | 0.06-0.09 m |

These replays used the first acceptance drive (to 106 m) and the three survey drives of the
mapping runs ([maps/README.md](maps/README.md)), each started 0.3 m and 8° off. Then, in Gazebo
with the tuned values, two survey drives at 0.5 m/s, started 0.3 m and 8° off, converged after
0.78 m and 1.22 m and stayed within 0.092 m and 0.090 m of ground truth for the next 7 minutes
(P95 0.052 m and 0.057 m). The largest errors lie along the direction of travel, in long aisles
and after the top-right corner, and recur at the same places from drive to drive.

With Nav2 driving (Phase 3a's acceptance runs, 2026-11-29, three runs of all 50 goals of the
frozen set, AMCL inside Nav2's container) the mean error over the goals was 0.028-0.029 m. The
largest was 0.090 m and 0.0997 m in two runs; in the third, one pose of 2825 reached 0.104 m (at
goal 38), over Phase 2's 0.10 m limit. The margin to that limit is thin. Phase 3a records it as
information; Phase 3b judges AMCL, together with the zones and the safety fields
([warehouse_system_tests README](../warehouse_system_tests/README.md#phase-3a-acceptance-runs)).

### The map, and how to make it again

`maps/warehouse.{yaml,pgm}` is the map AMCL uses by default: 611 x 403 cells of 0.05 m, made by
slam_toolbox on the scripted survey route on 2026-11-07 (run 1 of 3). `check_map` puts it 0.043 m
and 0.015° from the layout (limits 0.05 m and 0.2°), with every occupied cell within 0.10 m of a
layout face and no ghost walls. [maps/README.md](maps/README.md) has the exact commands to make it
again (after any change to `layout.yaml` that the lidar can see), the numbers of every run, and
what the runs taught: turn slowly, map alone on the laptop, start no ROS tools while driving.

The fallback (plan risk R6) is the map `rasterize` draws from the layout:
`ros2 run warehouse_layout rasterize --out /tmp/layout_map`, then
`localization:=amcl map:=/tmp/layout_map.yaml`. Measured on the smoke route (2026-11-08, started
0.42 m and 8° off): on the rasterized map AMCL converged after 1.62 m, then stayed within 0.096 m
(mean 0.041 m); on the SLAM map, after 1.21 m and within 0.076 m (mean 0.019 m). It works, but
the SLAM map is the better one.

### Mistakes that do not fail at start-up

ROS 2 ignores a parameter that matches no node or no declared name, without a warning, and a
relative topic name resolves wherever the node runs. Such mistakes do not fail at start-up; the
robot just never localizes. Nothing checks the files automatically
([ADR-008](../../docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)), so after
editing one, check by hand: every key starts with `/**/` (a plain `amcl:` matches only a node in
`/`); the scan topics are relative and every map topic is `/map`; the frames equal the EKF's;
the laser ranges agree with `robot.yaml`; slam_toolbox's keys are its sample's keys (no
misspelling) with the sample's types (`20` where the node expects `20.0` stops the node); the
lifecycle managers manage the right node; AMCL takes its initial pose from the launch; nothing
names ground truth. Then run it and read the values back from the running node with
`ros2 param get`.

## Navigation with Nav2 (Phase 3)

`navigation:=true` in `warehouse_bringup`'s `sim.launch.py` or `robot.launch.py` adds Nav2 to
the robot: give it a goal pose on the map, and it plans a path, follows it and stops there. Stage
S2a of Phase 3 built this, and S2b added RViz's navigation view and the checks by hand
([below](#checking-nav2-by-hand)). S3a added a command line for named locations, S5
twist_mux, through which teleop overrides Nav2 in front of the collision monitor, and S6b the
keep-out and speed zones ([below](#keep-out-and-speed-zones)). S7 added revision C's two low
corner lidars as sources of the costmaps and the collision monitor
([below](#three-scans-revision-c)). Why it is built this way is recorded in [ADR-009](../../docs/decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md);
the [Phase 3a report](../../docs/phase-reports/phase-03a-nav2-navigation.md) explains the concepts
and has exercises.

### What runs

One process per robot, `/robot1/nav2_container` (a `component_container_isolated`), holds AMCL
and the ten servers that `nav2_bringup`'s `navigation_launch.py` always starts. Each is a
*component*: a node built as a library and loaded into a running process. In this container each
component gets its own executor thread, so a slow planner cannot hold up another server's bond
heartbeat (ROS 2 skill, `lifecycle-components.md` §6). One process for the thirteen nodes (AMCL,
the ten servers, two lifecycle managers) also means one DDS participant instead of thirteen.
Next to it runs one small process of our own, `/robot1/speed_limit_guard` (stage S6c), between
the speed zones and the controller ([below](#what-a-clear-does-to-the-speed-limit)).

| Server | What it does here |
|---|---|
| `bt_navigator` | Runs a behaviour tree per goal: plan, follow, recover ([below](#the-behaviour-trees)). Serves the actions `navigate_to_pose` and `navigate_through_poses` |
| `planner_server` | Plans the path with Smac 2D on the global costmap: the map, the scan, inflation and the planning keep-out mask |
| `controller_server` | Follows the path on the local costmap at 20 Hz: the Rotation Shim turns the robot in place until it faces the path, then Regulated Pure Pursuit drives, no faster than the speed zone's limit on `speed_limit` (from `speed_limit_guard`) |
| `behavior_server` | The recoveries the trees call: a turn in place (`spin`) and a wait |
| `velocity_smoother` | Holds the commands to the operating limits: 1.0 m/s, 1.0 rad/s, +0.5 and -1.0 m/s² |
| `collision_monitor` | The last check before the base: stops the robot when the scan has points inside the field for the commanded speed ([below](#the-safety-fields)) |
| `smoother_server`, `waypoint_follower`, `route_server`, `docking_server` | Started by `navigation_launch.py` whether used or not, and configured so that they start. Docking is Phase 5's |

`lifecycle_manager_navigation` configures and activates the ten servers, one after the other;
`lifecycle_manager_localization` does the same for AMCL. Both then watch their nodes through
bonds. If one stops answering for 4 s of wall time (a stalled process, a laptop suspend), its
manager resets every node it manages and starts them again once they answer; a goal in progress
fails. The map server and the zones' filter servers stay in the system scope, once for all
robots.

### From a goal to the wheels

```text
goal ─> bt_navigator ─> planner_server: the path
controller_server (Shim + RPP, 20 Hz) ──┐
behavior_server (spin, wait, 20 Hz) ────┴─ cmd_vel_nav ─> velocity_smoother ─ cmd_vel_smoothed ─┐ priority 10
teleop window, drive_route --cmd-topic, safety_scenarios (20 Hz) ── cmd_vel_teleop ─────────────┤ priority 100
                                                                                                v
                          twist_mux ─ cmd_vel_mux ─> collision_monitor ─ cmd_vel ─> diff_drive_controller
docking_server (Phase 5): cmd_vel directly, past the monitor (plan D21)
```

`twist_mux` (stage S5, plan P3-D13) forwards the commands of the input with the higher priority
that has sent within the last 0.5 s: teleop's over Nav2's. So a person at the keys takes the
robot from Nav2 at once, Nav2 drives on 0.5 s after teleop's last command, and the collision
monitor checks both. It forwards each message unchanged, its stamp too, and sends nothing while
both inputs are silent. Its configuration is `warehouse_bringup`'s `config/twist_mux.yaml`;
[Driving with teleop](../warehouse_bringup/README.md#driving-with-teleop) in that README explains
the rest, the teleop window's manual mode among it. Without navigation, twist_mux's output goes
straight to `cmd_vel`.

- Each of these topics carries `geometry_msgs/msg/TwistStamped` and nothing else.
  `diff_drive_controller` accepts only stamped commands, and Nav2 1.3.13 publishes unstamped
  `Twist` unless `enable_stamped_cmd_vel` is true, so the five servers that publish or subscribe
  commands set it (controller, velocity smoother, collision monitor, docking and behavior server).
- The base brakes when its newest command is 0.15 s old (`cmd_vel_timeout`). So every publisher
  in the chain sends at 20 Hz, and the velocity smoother stamps each output with its input's
  stamp plus the time since that input (`stamp_smoothed_velocity_with_smoothing_time`), which is
  the time it sends it. By default it repeats its last input's stamp, and the command the base
  holds then ages towards the timeout: the robot brakes and drives on (Nav2 issue 5857). On the
  goal [below](#see-it) the command the base held was at most 0.071 s old while the robot drove.
- When the controller stops sending, the smoother keeps its last command for 0.2 s
  (`velocity_timeout`; after a cancelled goal that command is a zero, so it ramps down at once),
  then ramps it to zero at 1.0 m/s²: about 1 s from 1.0 m/s. The collision monitor checks every
  command of that ramp, but their stamps run ahead of the clock: from the second step after the
  0.2 s on, Nav2 1.3.13 stamps each with the previous step's time plus the whole time since the
  controller's last command, up to about 1 s ahead, and the base accepts a stamp from the future.
  So during the ramp the base's timeout is no backstop: if twist_mux or the collision monitor
  stopped forwarding then (a bond reset, the container exiting), the base would keep the last
  ramp command, a falling speed, for up to about 1.25 s instead of 0.15 s. Worked out from Nav2's
  source, not measured. The setting stays: without it the stop-start driving comes back, and no
  1.3.13 parameter avoids both.
- Nav2 never drives backwards: the smoother's lowest speed is 0, Regulated Pure Pursuit may not
  reverse, and the trees have no recovery that backs up.

### How the parameters reach the nodes

`config/nav2_params.yaml` uses plain node keys (`controller_server:`), Nav2's own convention, and
`<robot_namespace>` where a topic must be absolute. `navigation.launch.py` processes it before any
node starts:

1. `<robot_namespace>` becomes `/robot1`. A costmap layer resolves topic names under the costmap
   node (`/robot1/local_costmap/...`), so its scan has to be the absolute `/robot1/scan`.
2. `footprint` (the outline in `warehouse_description`'s `robot.yaml`) and the paths of the two
   trees are written in by their full parameter paths, such as
   `local_costmap.local_costmap.ros__parameters.footprint`. Nobody copies the outline by hand.
3. The result goes to `navigation_launch.py`, which wraps it under `robot1:` and hands each
   server its section. A second copy, wrapped under `robot1:` already, goes on the container's
   own command line, together with the `/tf` remaps.

The second copy is the step that is easy to miss. The two costmaps (made by the controller and
planner servers) and the servers' TF listeners are not loaded by launch: the servers create them
inside the process, and such nodes see only the process's own command line. Without it the costmaps would run on their
built-in defaults instead of this file, and nothing at start-up would say so. So read the values
back from the running nodes, not from the file:

```bash
ros2 param get /robot1/local_costmap/local_costmap footprint          # [[0.32, 0.24], [-0.32, 0.24], [-0.32, -0.24], [0.32, -0.24]]
ros2 param get /robot1/local_costmap/local_costmap footprint_padding  # 0.04; 0.009999999776482582 is the default, 0.01
ros2 topic info /robot1/cmd_vel                                       # Type: geometry_msgs/msg/TwistStamped, no other type
ros2 topic info -v /robot1/tf          # publishers: robot_state_publisher, ekf_filter_node, amcl; nothing on /tf
```

### The behaviour trees

`behavior_trees/` holds copies of Nav2's two default trees (`navigate_to_pose_w_replanning_and_recovery.xml`
and `navigate_through_poses_w_replanning_and_recovery.xml`) with one line removed: the `BackUp`
recovery, which drives the robot 0.30 m backwards. Nav2 never reverses here (reverse only to
undock, plan P3-D12), and once a tote rides on the tray the robot cannot see behind it. They are
copies from the first run on: a tree whose behaviour has no server fails as soon as the
navigator loads it, so the stock trees would need the back-up behaviour loaded, and that would
let Nav2 reverse. When planning or following fails, the recoveries take turns: clear both
costmaps, turn 90° in place, wait 5 s. After 6 failed rounds the goal fails. The second change
(stage S6c): each clear waits up to 100 ms for the costmap's answer (`server_timeout="100"`),
not the navigator's 20 ms, because since the zones a clear takes up to 28 ms
([below](#what-a-clear-does-to-the-speed-limit)).

### The shim checks every new path (goal-end stage)

The Rotation Shim checks the path's direction each time the controller gets a new path, and the
tree plans a new path once a second. If the path, taken 0.5 m along it, points more than 45° away
from the robot's heading, the shim turns the robot in place before Regulated Pure Pursuit drives
(Nav2 1.3.13, `nav2_rotation_shim_controller.cpp`: `setPlan` marks every new path as new,
line 395; the check, lines 210-252). That is what turns the robot back to its route after teleop
turned it round, after a recovery's 90° turn, or when a replan sends it back the way it came.

Close to the goal the same check misfires. The path is then shorter than 0.5 m, so the point the
shim checks is the goal itself (lines 283-286), a few centimetres away. Once AMCL puts the robot
within the goal checker's 0.10 m, the shim turns it to the goal's heading (lines 173-200), but
each new path, a second later, resets that check and marks the path as new again (lines 393-399).
If the robot then stands just outside 0.10 m with the goal beside or behind it, the shim turns it
to face the goal, RPP creeps a few centimetres, and the turn to the heading starts again. The
robot turns back and forth until it gets in, or until the progress checker (0.5 m in 10 s) fails
the controller and the tree's recovery clears the costmaps. It happens after a slow approach:
goal 2 when it comes in below 0.4 m/s, and goal 7, which always comes in at RPP's crawl in the
staff crossing (and goal 6 when it is reached from goal 7, in a targeted run). In the 10 runs of
goals 1-20 with the zones it happened 6 times, in 5 runs (goal 2 3 times, goal 7 3 times). Every
goal still succeeded; from 0.20 m out such a goal took 7.1-16.5 s, against 3.1-5.5 s without.

`rotate_to_heading_once: true` makes the shim check only the first path to a new goal: it
compares the last pose of each new path with the old path's (`isGoalChanged`, lines 382-391)
and treats a path to the same goal as old, unless the shim is turning at that moment. Tried in
the goal-end stage (2026-12-06), it did not remove the turning back and forth: two runs of goals
1-20 had none, but a targeted run that met goals 6 and 7 eight times each had it 3 times, as
often as without the setting. Each new path still resets the shim's check of the goal's
position whatever the setting (line 398), so the turn to the goal's heading still stops and
starts again; with the setting it is RPP that turns the robot back towards the goal point in
between. And a path to the same goal that points away from the robot now goes to RPP, which
never turns in place here (`use_rotate_to_heading: false`, `regulated_pure_pursuit_controller.cpp`
305-317) and with `allow_reversing: false` drives forward on the arc towards a point behind it
(148-160, 226-266). After teleop turned the robot round on open floor and handed back, Nav2 drove
it in a forward loop of 0.72-1.01 m, as far as 0.54-0.79 m from where teleop left it, before it
faced the goal (4 trials); with the setting false it turned in place there (4 trials). At goal 7,
after the progress checker had failed, it drove such a loop out to 0.74 m from the goal and back,
and at goal 2, after turning to the goal's heading, out to 0.65 m and back.
By the same code the same would happen after a recovery's 90° turn and after a replan the other
way, and in a 1.6 m pick aisle a loop like that does not fit (both worked out, not measured).
So the setting stays false, Nav2's default, and the turning back and forth at the goal is
accepted. The numbers are in the
[`warehouse_system_tests` README](../warehouse_system_tests/README.md#measured-at-the-goal-end-goal-end-stage).
Nav2 1.3.13 has no tree node that stops replanning near the goal (option (d) there): the nearest,
`GoalReached`, takes its radius from the navigator's `goal_reached_tol`, and a tree that skipped
planning inside it would follow the previous goal's path when a new goal starts that close (the
navigator keeps one blackboard for every goal, `bt_action_server_impl.hpp` 185 and 246-264).

### Three scans (revision C)

Since stage S7 the robot carries three lidars (`warehouse_description`): the puck's `scan` at
0.34 m, all round, and the corner lidars' `scan_corner_fl` and `scan_corner_rr` at 0.17 m, 264°
each, which together see all round the body. A box 0.20 m tall shows only in the corner scans.

| Reader | `scan` | `scan_corner_fl`, `scan_corner_rr` | Why |
|---|---|---|---|
| AMCL | yes | no | It compares the scan with the map, which slam_toolbox made from the puck's plane (Phase 2): the map holds what crosses 0.34 m, and a scan at another height may show what it does not hold. Plan Phase 3: AMCL stays on `scan` |
| Both costmaps' voxel layers | yes | yes | Obstacles at both heights, marked and cleared |
| Collision monitor | yes | yes | Each field counts the points of all three together (`polygon.cpp` 237-253) |

**Why a voxel layer: 2D against 3D clearing.** A costmap clears the cells a ray passes through,
from the lidar to the point it hit, and marks the cell of the point. In a 2D obstacle layer a
cell is free or not. Then the puck's ray, which passes over a 0.20 m box to the wall behind it,
clears the box's cell, and the mark comes back only while a corner lidar sees the box in its
newest scan: once the box is out of their view or past their 2.5 m (local) and 4.0 m (global)
marking range, the puck forgets it the next time it looks across. Both costmaps use a voxel
layer instead: each cell holds a column of 16 voxels of 5 cm, and a ray clears only the voxels
on its 3D line from the lidar to its point (`VoxelLayer::raytraceFreespace`,
`voxel_layer.cpp`). The corner lidars mark voxel 3 (0.15-0.20 m), the puck clears voxel 6
(0.30-0.35 m), so the low mark stays until a ray at 0.17 m passes through it.

**One stale scan stops the robot.** The monitor checks each source's age before it counts
points: one scan older than its `source_timeout` (0.5 s for each of the three) makes the monitor
stop the robot with the state `invalid source`, whatever the other two show
(`collision_monitor_node.cpp`). A lidar that stops publishing therefore stops the robot, as it
should. In stage S7's four navigation runs (the See-it drive and three runs of goals 1-20) it
happened 0 times, and the monitor stopped the robot for an obstacle only where it had stopped
before the corner lidars
([warehouse_system_tests README](../warehouse_system_tests/README.md#measured-with-the-corner-lidars-stage-s7)).
Stage S8a's two runs of goals 1-20 did the same: 0 times, and every stop for an obstacle came
in the `fast` band, where the runs before had stopped
([warehouse_system_tests README](../warehouse_system_tests/README.md#measured-with-the-safety-fields-stage-s8a)).

**AMCL did as before.** AMCL still reads only `scan`, but Gazebo now renders two more lidars on
the same laptop. So stage S7 drove Phase 2's acceptance route three times, as stage S4 did at
1 ms ([warehouse_gazebo README](../warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)),
with `localization:=amcl`, recorded and judged by `evaluate_localization --odometry`:

```bash
ros2 run warehouse_system_tests drive_route --route survey --speed 0.5 --settle 30 \
  --initial-pose-offset 0.3 -0.3 8
```

The three drives were judged by the repeat rule
([warehouse_system_tests README](../warehouse_system_tests/README.md#goal_set)).

| AMCL on the survey route, three drives | S4, 1 ms (2026-11-28) | S7 (2026-12-06) |
|---|---|---|
| Converged after, the worst drive | 1.58 m | 1.22 m |
| Largest error after convergence, per drive | 0.073, 0.083, 0.066 m | 0.074, 0.069, 0.075 m |
| 95th percentile of the three drives' errors, pooled | 0.053 m | 0.050 m (2328 poses) |
| Cores on the drives (mean): Gazebo / run | 0.84 / 1.90 | 0.96 / 2.12 |

Each drive converged within 2 m, stayed under 0.10 m and passed 8 of 8 checks. The pooled 95th
percentile is below S4's plus 0.01 m (0.063 m), so the rule passes. The largest errors lay
0.007 m apart, within the rule's 0.03 m, so no more drives were needed. Gazebo used 0.12 cores
more, for the two lidars it renders. The run used 0.22 more, 0.05 of it `twist_mux`, which S4's
drives did not have yet. The RTF was 1.000 (0.999 over the worst 10 s).

### The safety fields

The collision monitor has a stop field for each band of commanded speed v and turn rate ω
(`velocity_fields` in `config/nav2_params.yaml`). It uses the first band that contains the
command, bounds included, so `rotate` comes first and `catch_all` last. Since stage S7 it reads
three scans, the puck's and the two corner lidars' ([below](#three-scans-revision-c)): a field
counts their points together against `min_points` (4), and any one of them older than 0.5 s
stops the robot. The active field is published on `/robot1/velocity_fields`.

**How big each field is** (plan §3.4, stage S8a). A field must hold everything the robot can
still reach after an obstacle appears in it. So each field is the outline swept from that moment
until the robot stands, for every command in its band as the base carries it out, plus 5 cm,
rounded up to 1 cm. That makes each band as big as its fastest commands need. The sweep: the
command holds for the reaction time of 0.25 s, then the base brakes v at 1.5 m/s²
(`robot.yaml`) and ω at 3.0 rad/s² (`controllers.yaml`). The 0.25 s add up the waits on the way
from a new obstacle to the brakes: up to 0.10 s until the next scan (10 Hz), up to 0.05 s until
the next command reaches the monitor (20 Hz), 0.01-0.04 s while the monitor waits for the
odometry transform, up to 0.01 s until the controller's next update, and a few ms of transport.
That is about 0.21 s, and 0.04 s are left for jitter (plan P3-D29). Straight ahead the sweep is
plan §2.6's stopping length from `base_footprint`, 0.32 + v × 0.25 + v² / (2 × 1.5) + 0.05 m.
Turning at the same time swings the corners further out, so the need is larger than that:

| # | Band | v [m/s] | ω [rad/s] | Straight ahead at the top speed | Need, with turning: front, rear, side | Polygon: front, rear, side |
|---|---|---|---|---|---|---|
| 1 | `rotate` | -0.05 … 0.05 | -2.05 … 2.05 | - | a circle of 0.463 | 24-gon, corners 0.485 out, sides 0.4806 at the nearest |
| 2 | `reverse` | -0.30 … -0.05 | -1.0 … 1.0 | 0.475 back, at 0.3 | 0.427, -0.542, 0.417 | 0.43, -0.55, 0.42 |
| 3 | `slow` | 0.05 … 0.30 | -1.0 … 1.0 | 0.475, at 0.3 | 0.542, -0.427, 0.417 | 0.55, -0.43, 0.42 |
| 4 | `aisle` | 0.30 … 0.50 | -1.0 … 1.0 | 0.578, at 0.5 | 0.642, -0.370, 0.441 | 0.65, -0.37, 0.45 |
| 5 | `fast` | 0.50 … 1.00 | -1.0 … 1.0 | 0.953, at 1.0 | 0.997, -0.369, 0.549 | 1.00, -0.37, 0.55 |
| 6 | `catch_all` | any (-inf … inf) | any (-inf … inf) | 1.15 at 1.2, 0.475 back at 0.3 | 1.183, -0.551, 0.870 | 1.19, -0.56, 0.88 |

Metres from `base_footprint`. What each band is for:

- `rotate`, standing still or turning in place at up to the base's 2.0 rad/s. The sweep needs a
  circle of 0.463 m: the corners' 0.40 m circle, 0.013 m of creep at 0.05 m/s, and the 5 cm. The
  field is drawn bigger, round the circle a robot turning in place keeps clear (the corner
  radius 0.40 m plus 0.08 m, plan §2.6), as a 24-gon with a corner every 15°. Its corners stand
  0.485 m out, so its sides stay outside the 0.48 m circle, 0.4806 m out at the nearest. Until
  stage S8a the corners stood 0.484 m out, and the sides came 0.4 mm inside the circle.
- `reverse` and `slow`, up to 0.3 m/s: the base's reverse limit, the slow zones' speed and the
  teleop window's manual mode.
- `aisle`, up to 0.5 m/s, the pick aisles' speed. On a 1.6 m pick aisle's centreline it leaves
  0.35 m to each face.
- `fast`, up to 1.0 m/s, Nav2's top speed on the open floor.
- `catch_all`, every other command, however large: teleop turning faster than 1.0 rad/s while
  it drives, driving faster than 1.0 m/s, or reversing faster than 0.3 m/s. The base clamps
  every command to -0.3 … 1.2 m/s and ±2.0 rad/s, so the field is sized for those. The band has
  no bounds: `.inf` in YAML is infinity, and the monitor compares with it as with any number
  (`ros2 param get` prints `inf`). Its sides stand 0.88 m out, beyond the 0.80 m to the faces of
  a 1.6 m pick aisle, so in a pick aisle it stops the robot, by design.

Nav2's commands stay in bands 1, 3, 4 and 5: the velocity smoother caps them at 1.0 m/s and
1.0 rad/s, and Nav2 never reverses. A command in no band would keep the field of the command
before, and the monitor would warn `Velocity is not covered by any of the velocity polygons`
every 2 s; since `catch_all` takes every command, none is in no band. Until the goal-end stage
(2026-12-06) `catch_all` took only -1.25 … 1.25 m/s and ±2.05 rad/s, a little past the base's
limits. Nav2 and the teleop window stayed inside that, but teleop_twist_keyboard did not: each
press of `w` or `q` raises its speed by 10 %, and each press of `e` or `q` its turn, with no
limit, and after the 8th press of `e` or `q` its commands selected no band
([warehouse_bringup README](../warehouse_bringup/README.md#teleop_twist_keyboard-in-a-terminal)).
Widening only the band's range closed that, and the field stayed as it was: whatever the command,
the base carries out at most its limits, and the field is sized for them. Checked in Gazebo on
2026-12-06, the robot standing at x 16, y 6, commands on `cmd_vel_teleop`. With a 1.0 m post
1.10 m ahead (its near face 1.065 m out: inside `catch_all`'s field, outside `fast`'s 1.00 m and
every smaller field), 1.5 m/s forward and 2.5 rad/s in place each brought one STOP from
`velocity_fields`, 21 ms after the first command. `cmd_vel` stayed silent, and the robot moved
0.000 m and turned 0.0°. Without the post the same commands drove the robot (0.29 m, then 125°)
under `catch_all`'s field, with no STOP and no `not covered` warning. With the old range,
2.5 rad/s was in no band, so by Nav2's code the monitor would have kept the field of the command
before (here `rotate`'s, 0.485 m round the robot, which the post is outside); that was not run.

A rectangle's corners reach further than the sweep itself: the `slow` field's front corners lie
0.69 m from the centre, while its swept outline with the 5 cm reaches 0.55 m at most, in any
direction. The fields stay hand-written; `ros2 run warehouse_description safety_fields` prints
each need next to its polygon, from `robot.yaml` and `controllers.yaml`, with the spare on every
side (every spare is 0 m or more:
[warehouse_description README](../warehouse_description/README.md#the-safety-fields-safety_fields)). H10 below
checks that the running monitor holds these polygons. The verdict comes from the safety
scenarios: `turn_in_place` for `rotate` (stage S8a: in two runs the monitor stopped all 16
turns next to a post, 11-29 ms after the first command, and the robot did not turn; with
`catch_all`'s new range, in the goal-end stage, again all 16, 11-22 ms;
[warehouse_system_tests README](../warehouse_system_tests/README.md#safety-scenarios)), then
stage S8b's `stopping` and `dropped_box` for the bands that drive (2026-12-12, judged from
ground truth). Driven at a standing box, tall or low, at 0.3, 0.5 and 1.0 m/s ahead and
0.3 m/s back, the robot stopped in all 16 cases. The first zero on `cmd_vel` came -25 to +54 ms
after the box entered the active field (before it, when the lidars' noise put points on its face
early), and the robot stood 0.196-0.356 m from the box. When a box appeared 0.02 m inside the
field during a Nav2 goal, at 1.0 m/s on the open floor (`fast`) and 0.5 m/s in aisle 4 (`aisle`),
the robot stopped in all 8 cases, 67-142 ms after the box appeared, 0.158-0.257 m from it. The
limit is a reaction of 0.25 s and no contact, so the fields are big enough as they are, and the
EKF fallback of plan P3-D29 (`predict_to_current_time`) is not needed. No field changed.

The monitor picks the field from the command it receives, not from how fast the robot moves.
Before the stall fix (2026-11-17), the `fast` field, which reaches 1.0 m ahead and 0.55 m to
each side, stopped the robot in turns at aisle mouths and near row ends. Standing there, RPP
kept asking for 0.5-0.9 m/s, and the velocity smoother, which ramps from its own last command
(`feedback: OPEN_LOOP`), passed that on. The monitor kept checking the `fast` field, and the
robot stood until the progress checker gave up, for up to 41 s. So Regulated Pure Pursuit now
asks for 0.5 m/s or less (band `aisle`) in those two places: in every curve tighter than 1.25 m
(`regulated_linear_scaling_min_radius: 2.5`; curves of 0.625-1.25 m turn at 0.4 rad/s, tighter
ones are driven at RPP's floor of 0.25 m/s) and within 0.7 m of an obstacle
(`cost_scaling_dist: 0.7`, `cost_scaling_gain: 0.5`; RPP sees an obstacle only through the cost
under the robot, which is 0 beyond the inflation radius of 0.70 m). It does not cover a straight
approach that heads at a wall at an angle from further away: on the way to `drop_pack_1` the
robot still stands at the packing counter for up to 19 s at a time. The numbers before and
after, and that open point, are in the
[`warehouse_system_tests` README](../warehouse_system_tests/README.md#measured-after-the-stall-fix).

#### Short stops in the `fast` band

Stage S8b explained them, and stage S8c tried option (c) against them
([below](#option-c-tried-and-measured-stage-s8c)). Since stage S7 the monitor stops the robot 3-5
times in each run of goals 1-20, for 0.06-0.46 s, nearly always at the same goals: 12, 14, 16 and
19. With every lidar's scans in the bag, `evaluate_navigation` names the points behind each STOP
([measured](../warehouse_system_tests/README.md#measured-with-the-stops-explained-stage-s8b)).
In all 8 STOPs of S7's run with the scans and of S8b's runs, the command was in band `fast`
(0.52-0.85 m/s), and every point lay at the far end of the field, 0.95-1.00 m ahead of
`base_footprint`, on a wall, a pilaster or a rack's end guard about 1 m ahead. None lay within
what the command itself needs: its own sweep until the robot stands, plus the 5 cm, 0.61-0.83 m
ahead. So these are nuisance stops. One field serves the whole band, sized for its fastest
command, 1.0 m/s while turning at 1.0 rad/s, and Nav2 drives these stretches slower and
straighter. They cost no goal, and the robot drives on at once. Plan §3.4 makes splitting a band
the tuning step only if such stops cost goals, so S8b left the fields as they were and gave the
decision to the owner. The options as S8b listed them; the 6 and 7 of 8 come from checking the
recorded points against the smaller fields offline. Stage S8c tried (c) on the robot, and the
7 of 8 proved wrong:

| Option | What changes | Of the 8 STOPs | What it costs |
|---|---|---|---|
| (a) Accept them, **chosen** (2026-12-12, after S8c) | Nothing; S9 keeps counting them (plan R3-8) | none removed | A stop of up to 0.5 s a few times in 20 goals |
| (b) Split `fast` by speed | A band for 0.50-0.75 m/s, its field 0.81 m ahead and 0.49 m to each side; 0.75-1.00 m/s keeps today's field | 6 removed, not goal 16's (0.85 m/s) | A seventh band, and `stopping` and `dropped_box` again for it |
| (c) Split `fast` by turn rate (plan §3.4), **tried and measured in S8c, taken back** | A band for 0.50-1.00 m/s at \|ω\| ≤ 0.2 rad/s, its field 0.97 m ahead and 0.34 m to each side; the turning commands keep today's field | 7 removed by the offline check, not S7's goal 14 (ω -0.40); **none removed on the robot** ([below](#option-c-tried-and-measured-stage-s8c)) | As (b) |
| (d) RPP slows earlier near obstacles | A larger `cost_scaling_dist` (0.7 m now), so near walls the commands fall into `aisle` | not checked | Slower past every wall; retunes Phase 3a's controller |
| (e) Paths further from walls | A larger inflation for the planner | not checked | Less room in narrow places; the masks' planning margins follow it |
| (f) Fields shaped like the sweep | Each field follows the swept outline instead of a rectangle, so its far corners are cut | not checked; it helps where the points lie in a far corner | More polygon points to derive and check by hand |

Options (b), (c) and (f) make a field smaller for some commands, so each would need the bands
that drive measured again with `stopping` and `dropped_box`, as S8b did.

#### Option (c), tried and measured (stage S8c)

On 2026-12-12 the owner asked for the best option, and (c) was tried: it removed the most STOPs
in the offline check (7 of 8), and it is plan §3.4's own split. A seventh band, `straight`, took
0.50-1.00 m/s at |ω| ≤ 0.2 rad/s, after `aisle` and before `fast`, with the points
`[[0.97, 0.34], [0.97, -0.34], [-0.37, -0.34], [-0.37, 0.34]]`. Turning so little, the corners
swing out only 0.04 m in the sweep, so the sides could stand 0.34 m out instead of `fast`'s
0.55 m. `safety_fields` printed its need: front 0.965, rear -0.369, sides 0.332 m (at 1.0 m/s
turning 0.2 rad/s), so the spare was 0.005, 0.001 and 0.008 m.

**It was safe.** Every safety case passed with it, on fresh launches: `stopping` 16 of 16 (the
1.0 m/s drives in `straight`: the first zero 10-54 ms after the box entered the field, the robot
0.257-0.306 m from the box), `dropped_box --runs 2` 16 of 16 (inside cases 35-155 ms, the least
gap 0.102 m, no contact), `turn_in_place` 16 of 16, `coverage` 16 of 16, a turning check 14 of
14, and 6884 fields in the scenario bags with 0 mismatches
([measured](../warehouse_system_tests/README.md#trial-a-straight-band-stage-s8c)).

**It did not reduce the stops.** All of them were nuisance stops, as before:

| Runs, each on a fresh launch | Goals 1-20: STOPs per run | Goals 21-40: STOPs |
|---|---|---|
| S7 to S8b, six bands (ten runs of goals 1-20, one of goals 21-40) | 3-5 | 1 (goal 40) |
| S8c, seven bands (two runs of goals 1-20, one of goals 21-40) | 4 and 3 | 0 |
| S8c's second check, seven bands (one run of goals 1-20) | 4 | - |

The 0 in goals 21-40 is one run, and one run proves nothing.

**Why it could not help.** Goals 12, 16 and 19 lie close to a solid face: goal 12 0.89 m from the
west wall, goal 19 0.84 m, goal 16 0.56 m from pilaster 3 of the north wall. Nav2 drives straight
at the face at 0.55-0.85 m/s. Any band that serves 1.0 m/s must reach at least
0.32 + 0.25 + 0.333 + 0.05 = 0.953 m ahead, turning or not: that is the stopping length straight
ahead at 1.0 m/s (plan §2.6). So `straight` could only be 0.03 m shorter than `fast`. The robot
drove those 0.03 m further, the face entered the shorter field, and the same stop came a moment
later: at goals 12 and 19 the robot stood 0.04-0.06 m further west than at any STOP there
before, and the points lay 0.91-0.97 m ahead, at `straight`'s far end. Goal 14's STOPs came
while turning at -0.40 rad/s, in `fast`, which the split does not touch.

**Why S8b's estimate was wrong.** S8b's offline check put the recorded points into the smaller
field at the pose where `fast` had stopped the robot, and found 7 of 8 STOPs gone. But with a
smaller field the robot does not stop at that pose: it drives on towards the wall, and the wall
enters the smaller field too. The check froze the robot at the old STOP pose. An offline
estimate has to replay the robot's continued approach past that pose; option (b)'s 6 of 8 above
came from the same frozen check.

**The decision** (2026-12-12; the owner delegated the choice): go back to S8b's six bands, that
is option (a), and accept the short stops. Plan §3.4 adds a split only when it fixes something,
and this one fixed nothing measurable. One band fewer is also simpler to explain, to check
(`safety_fields`, H10) and to keep in step across the docs. The trial is kept as this record (its
range and points above are all it changed); the shipped fields are the six bands in the table above.

**Not tried, for Phase 4:**

- (b) a band for 0.50-0.75 m/s reaching 0.81 m ahead. It would cover goals 12 and 19 (0.55-0.60
  m/s at the STOP), not goal 16 (0.78-0.85 m/s).
- (d) a slower approach to goals near walls, so the commands there fall into `aisle`. That needs
  changes to RPP or the velocity smoother, which are frozen in Phase 3b.

### Keep-out and speed zones

`warehouse_layout`'s `layout.yaml` names six zones the robot must never enter (the machinery,
the forklift area, the packers' walkway and a box in front of each dock's bar, which no lidar
sees) and ten where it must drive slowly (the staff crossing and the packing area at 0.3 m/s,
each end of each pick aisle at 0.5 m/s). Stage S6b gives them to Nav2 as *costmap filters*. A
filter is a costmap plugin that reads a *mask*, a grid like the map whose cell values mean
something, and acts on the cells under it: a keep-out filter marks them lethal, a speed filter
publishes a speed limit while the robot stands on them.

| Mask | Topic | Read by | Cell values |
|---|---|---|---|
| planning keep-out | `/keepout_global_filter_mask` | the KeepoutFilter of the global costmap: Smac plans round it | 100 (lethal) in each zone grown 0.65 m (the core), then 99 down to 1 out to 0.95 m (the ramp) |
| controller keep-out | `/keepout_local_filter_mask` | the KeepoutFilter of the local costmap: RPP's collision check | 100 in each zone grown 0.10 m |
| speed | `/speed_filter_mask` | the SpeedFilter of the local costmap: `/robot1/speed_limit_raw`, which `speed_limit_guard` passes on to `/robot1/speed_limit` | 30 in the 0.3 m/s zones grown 0.80 m, 50 in the 0.5 m/s zones grown 0.70 m |

`ros2 run warehouse_layout generate` makes the masks from the layout, the robot's size and Nav2's
top speed and braking ([masks/README.md](masks/README.md)); the
[warehouse_layout README](../warehouse_layout/README.md#the-keepout-and-speed-masks) derives each
margin. In short: the planner checks only the cell under the robot's centre, so its mask must be
grown by the robot's whole turning radius (the padded corner radius 0.456 m, AMCL's 0.10 m and
one cell's diagonal, 0.627 m, rounded up to 0.65 m). The controller checks the whole padded
footprint, so its mask needs only the 0.10 m for AMCL. A speed zone is grown by the distance the
robot needs to brake from 1.0 m/s to the zone's limit, plus 0.2 s of latency and 0.10 m, so it is
slow by the time it reaches the zone itself.

**How the masks reach the costmaps.** `launch/costmap_filters.launch.py` runs, per mask, a *mask
server* (`nav2_map_server::MapServer`, the map server's own code) and a *filter info server*
(`nav2_map_server::CostmapFilterInfoServer`). The info message tells the filter its type (0
keep-out, 2 speed in m/s), the topic of its mask, and a `base` and `multiplier` that turn a cell
value into a speed: limit = value x multiplier + base, so 30 x 0.01 + 0.0 = 0.3 m/s. A filter
subscribes to its info topic, then to the mask topic the info names.

- **One process, in the system scope.** The six servers and their lifecycle manager are
  components of `/filter_container` (a `component_container_isolated`, one executor thread per
  component, ROS 2 skill `lifecycle-components.md` §5-6): one process and one DDS participant
  instead of seven. They run in `/`, once for every robot, like the map server.
  `lifecycle_manager_filters` is a manager of its own, so a filter server that stops answering
  never resets the map server, and the other way round.
- **Latched, absolute topics.** All six topics are reliable and transient local with depth 1,
  like `/map`: a costmap that starts later, or clears and subscribes again, still receives the
  info and the mask once. The filter subscribes to the mask topic exactly as the info names it,
  so every name is absolute. A relative `filter_info_topic` would resolve under the costmap node
  (`/robot1/global_costmap/...`), where nothing publishes. The costmap would then run without the
  zones, and the only sign would be the warning `KeepoutFilter: Filter mask was not received`
  (at most every 2 s) instead of a `Received filter mask from ... topic` line in the launch log.
- **Filters come after every layer.** The costmap runs its filters after its layers
  (`layered_costmap.cpp`), so inflation never sees the keep-out cells and never grows them. The
  planning mask's ramp is the zones' own inflation: Smac's `cost_travel_multiplier` makes paths
  through it dearer, so they keep their distance from a core where there is room.
- **`override_lethal_cost` only on the controller mask** (plan P3-D32). With it, while the
  robot's centre stands on a lethal cell, the KeepoutFilter writes cost 252 instead of 254 over
  the mask's cells, so RPP can finish driving out of a zone it clipped, and logs `KeepoutFilter:
  Pose is in keepout zone, reducing cost override to navigate out.`. On the planning mask that
  would open every zone to Smac, which takes 252 as free, so it stays off there: a robot whose
  centre stands in a core gets `START_OCCUPIED` from the planner, and `warehouse_ops navigate`
  says to drive it out by hand.
- **The speed limit.** The SpeedFilter is in the local costmap only, which updates at 10 Hz (the
  global one at 1 Hz). It publishes on `speed_limit_topic: <robot_namespace>/speed_limit_raw`,
  `/robot1/speed_limit_raw`; the filter's default would be under the costmap node. It publishes
  only when the limit changes, `0.0` meaning no limit, reliable and volatile: a subscriber that
  joins later hears nothing until the next change. `speed_limit_guard` passes each limit on to
  `/robot1/speed_limit`, where the controller listens (its own `speed_limit_topic: speed_limit`
  is relative to `/robot1`), and never a value that is no zone's limit
  ([below](#what-a-clear-does-to-the-speed-limit)). RPP then drives no faster than the limit. The
  route server's `AdjustSpeedLimit` is left out, so nothing else writes there.

#### See the zones

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
ros2 topic echo /robot1/speed_limit                    # second terminal, before the robot moves
ros2 run warehouse_ops navigate --pose 25.0 10.25 0    # third terminal
```

RViz shows the planning keep-out mask (purple cores, the ramp round them) and the speed mask over
the map ([warehouse_bringup README](../warehouse_bringup/README.md#the-navigation-view-navrviz)).
The goal lies in the corridor between the forklift area and the machinery, 1.25 m from each.

Measured headless on 2026-12-06, the robot at its spawn: the goal `SUCCEEDED` after 48.6 s, a
28.4 m path, no recovery, exit code 0. `speed_limit` printed ten messages; the first was

```text
header:
  stamp:
    sec: 178
    nanosec: 278000000
  frame_id: odom
percentage: false
speed_limit: 0.29999999329447746
---
```

and, placed on the map with the run's ground truth:

| Sim time [s] | `speed_limit` | Where the centre was |
|---|---|---|
| 178.3 | 0.29999999329447746 | (2.19, 1.66): into the packing area's margin, 0.81 m from the area, at 1.00 m/s |
| 198.5 | 0.0 | (8.09, 2.38): out of it, after 5.9 m at 0.30 m/s |
| 199.7, 201.5, 203.3 | 0.4999999888241291 | past the ends of pick aisles 3 and 4, 0.74-0.78 m from them |
| 200.1, 201.9, 203.4 | 0.0 | 0.1-0.4 s later each time |
| 206.2 | 0.29999999329447746 | (13.26, 3.21): into the staff crossing's margin at its north-west corner |
| 208.1 | 0.0 | (13.85, 3.79): out again, at 0.30 m/s |

Across the packing area the centre ran at y 1.85-2.0, 0.25-0.4 m north of the area's edge (the
first plans went through the area at y 1.1, and the replans moved north), so the robot drove the
whole 5.9 m at 0.3 m/s in the area's margin without its centre entering the area itself. It
only cut the staff crossing's corner. The aisle-end margins lasted 0.1-0.4 s, too short to slow down
before leaving them, and the centre came no nearer than 0.74 m to those zones (their margin is
0.70 m; a cell counts as inside if any part of it is). Then the detour: the straight line from
the aisle ends to the goal crosses the forklift area, so Smac's path bent north of it and passed
the area with the centre 0.96 m away (just outside the 0.95 m ramp) and the outline 0.72 m.

Again after stage S6c, with `speed_limit_guard` in place, on a fresh launch the same day: the
goal `SUCCEEDED` after 49.3 s, no recovery, exit code 0. `speed_limit` printed six messages, and
`speed_limit_raw` the same six: 0.3 at (2.22, 1.66), into the packing area's margin at 1.00 m/s;
0.0 at (8.08, 2.37), out of it at 0.30 m/s; 0.5 at (8.59, 2.41) and 0.0 at (9.11, 2.42), across
the margin of aisle 3's south end; 0.3 at (13.23, 3.19), the staff crossing's corner, and 0.0 at
(13.84, 3.80). With no clear during the drive, the guard had nothing to replace.

#### A goal inside a zone

```bash
ros2 run warehouse_ops navigate --pose 25.0 6.5 0    # the robot still at the goal above
```

(25.0, 6.5) is the middle of the forklift area (x 21.5-28.5, y 4.0-9.0). Nav2 must refuse it,
and the robot must not move toward it. Measured headless on 2026-12-06, with the robot at
(24.99, 10.20) after the goal above (in the launch of the benchmark of the
[`warehouse_system_tests` README](../warehouse_system_tests/README.md#measured-with-the-zones-stage-s6b)):

```text
pose (25, 6.5, 0): FAILED after 23.9 s, error code 208 NO_VALID_PATH (planner), no error message
```

and exit code 1. The command took 28.8 s in all, with its check that Nav2 is ready. A recording
of the goal shows what happened:

- **The plan.** Smac failed the first plan 0.08 s after the goal arrived: `GridBased plugin failed
  to plan from (24.99, 10.21) to (25.00, 6.50): "no valid path found"`. It does not reject a
  lethal goal at once: it checks the goal's cell only when its `tolerance` is 0 (`a_star.cpp`
  in Nav2 1.3.13), and ours is 0.125 m. So it searches for a path that ends within 0.125 m of
  the goal. Every cell that near is lethal (the zone grown 0.65 m), so the search fails.
- **The recoveries.** They ran for 23.8 s, six rounds of the [turns](#the-behaviour-trees).
  After each round the planner tried again and failed, 14 failed plans in all. The rounds were:
  clear (it timed out, so the round went on to a turn), wait 5 s, clear, turn, wait 5 s, and clear
  (timed out, then a turn). Each turn was 1.57 rad and took about 1.9 s. Clearing cannot help
  here, because the filter puts the zone back from its mask. `navigate` counted 16 recoveries:
  8 clears of the global costmap (one before each retry of a failed plan, one in a round), 3 of
  the local one, 3 turns and 2 waits.
- **The robot.** Its ground truth stayed at (24.985, 10.201) to the millimetre. It only turned in
  place (`cmd_vel`'s linear speed 0.000 m/s throughout, its turn rate up to 1.0 rad/s). Its
  outline came no nearer than 0.80 m to the forklift area (its centre 1.20 m) and 0.90 m to the
  machinery.

So a goal inside a keep-out zone fails, but only after about 24 s. Nothing in the tree knows that
such a goal can never be reached. A failed plan starts the recoveries meant for a costmap with old
obstacles in it, and the goal fails only when they run out. `navigate` sends a pose as it is
given; it does not check it against the zones.

Twice the tree logged `Node timed out while executing service call to
local_costmap/clear_entirely_local_costmap.`. Clearing the local costmap now also resets its two
filters: they subscribe again, and the SpeedFilter makes its speed-limit publisher again. That
took longer than the 20 ms the tree waits for a costmap service (`default_server_timeout: 20`).
The costmap still cleared (its log shows the filters subscribing again), but the tree counted the
clear as failed. Before stage S6b, none of the 80 local clears in the earlier stages' run logs
timed out. Stage S6c measured why and gave each clear 100 ms
([below](#what-a-clear-does-to-the-speed-limit)). The same goal after that, in the launch of the
S6c benchmark, from (25.03, 10.20): `FAILED` with 208 `NO_VALID_PATH` and exit code 1 after
23.2 s, 14 failed plans, and no timeout. The six rounds ran in the tree's order, clear, turn, wait, clear, turn, wait, and
`navigate` counted 15 recoveries: 9 clears of the global costmap, 2 of the local one, 2 turns and
2 waits. The robot again only turned in place, its ground truth at (25.030, 10.203) throughout,
the outline 0.80 m from the forklift area.

#### Change a zone

A zone lives in `warehouse_layout`'s `config/layout.yaml`, never in the masks: `generate` writes
them, and the six files in `masks/` are not edited by hand. To move, add or remove a zone, or to
change a speed zone's limit:

1. Edit `src/warehouse_layout/config/layout.yaml` (its `zones:`), run
   `ros2 run warehouse_layout preview --out /tmp/layout.png` and look at the picture.
2. Run `ros2 run warehouse_layout generate`, then `ros2 run warehouse_layout masks --report`. Its
   nine rules include the nesting, the goal poses (each centre outside every core, each goal
   circle clear of the controller mask) and one free region that holds every goal pose, so a
   registry pose that a new zone swallows fails here, before any launch.
3. Build again (`colcon build --symlink-install`), start Nav2 and run
   [H9](#checking-nav2-by-hand): its three hashes must equal the report's new `cells sha256` lines.
4. Drive past the zone ([See the zones](#see-the-zones)), and judge a run with `nav_benchmark` and
   `evaluate_navigation`, which take the zones from the installed `layout.yaml`. The frozen goal
   set is not drawn again: a goal of it that a new zone covers fails.
5. Commit `layout.yaml` together with every file `generate` wrote.

The [Phase 3b report](../../docs/phase-reports/phase-03b-zones-and-safety.md#exercise-2-change-a-zone)
makes one such change in a copy of the sources: the staff crossing at 0.5 m/s instead of 0.3.

A robot whose centre ends up inside a core, for example after teleop, gets `START_OCCUPIED`
(error 205) from the planner for every goal, because `override_lethal_cost` is off on the
planning mask ([above](#keep-out-and-speed-zones)). Drive it out by hand, slowly, until its centre
is outside the core, then send the goal again.

#### What a clear does to the speed limit

A clear of the local costmap (the service `clear_entirely_local_costmap`, which the trees call in
their recoveries) resets every layer and every filter in it. Stage S6c found two side effects of
that on the zones of stage S6b, measured them and fixed both. The numbers come from the same
drives before and after the fix, each on a fresh launch: three goals in a row, `pick_2_09`
(through the south end of aisle 2), `drop_pack_1` (in the packing area) and (25.0, 10.25), while
a script cleared the local costmap whenever the robot drove faster than 0.1 m/s with its centre
on a cell of the speed mask, at most once every 0.8 s, and the global costmap right after.

**The reset.** A SpeedFilter that is reset forgets its filter info but keeps its mask. In Nav2
1.3.13 its `resetFilter` (`speed_filter.cpp` lines 262-272) drops its subscriptions and its
publisher, not the mask, and its `initializeFilter` (lines 90-93) sets `base` back to 0,
`multiplier` back to 1 and the percentage flag back to off, then subscribes to the info topic
again. Until the info server's latched message arrives again with `base` 0.0 and `multiplier`
0.01, the filter computes limit = mask value x 1 + 0 (line 220): 30 m/s in a 0.3 m/s zone, 50 m/s
in a 0.5 m/s one. It publishes every change (lines 242-259), and RPP takes any limit as its top
speed without comparing it with its own (`regulated_pure_pursuit_controller.cpp` lines 492-510).

**Before the fix**, 88 local clears: 22 of them made the filter publish a mask value as m/s,
8 times 30.0 and 14 times 50.0, each for one costmap update (0.086-0.101 s), until the info
message brought the right limit back. RPP then asked for up to 50 m/s. The velocity smoother let
the speed rise by only 0.5 m/s² (0.025 m/s per 0.05 s step), so the robot gained 0.05-0.075 m/s
before the limit came back. In the zones themselves `cmd_vel` reached 0.350 m/s in the packing
area (cap 0.3) and 0.575 m/s at the south end of aisle 2 (cap 0.5), the ground truth 0.332 and
0.562 m/s. By `evaluate_navigation`'s measure (`cmd_vel` at most the cap + 0.005, the ground
truth the cap + 0.02) 26 commands and 67 ground-truth samples were over a cap, each command
within 0.3 s after a reset value.

**Why a relay and not another setting.** A percentage filter (type 1) would not help: the reset
turns the percentage flag off as well, so the mask value is again read as m/s. No mask encoding
helps either: during the reset the limit is the mask value itself, a whole number from 1 to 100,
so at least 1 m/s, which is Nav2's top speed and more than any zone's limit. A change to the
trees would not cover a clear that something else calls, as the script here did. Nav2 itself is
not patched in this project. So the check sits between the filter and the controller.

**The fix, `speed_limit_guard`.** The SpeedFilter now publishes on `/robot1/speed_limit_raw`
(`speed_filter.speed_limit_topic` in `config/nav2_params.yaml`), and `scripts/speed_limit_guard`,
which `launch/navigation.launch.py` starts, passes each message on to `/robot1/speed_limit`. It
reads the same filter info and mask as the filter and works out every limit the zones can give,
value x multiplier + base for each value in the mask: 0.3 and 0.5 m/s. A limit that is one of
those, or 0.0 (no limit), goes on unchanged, stamp included. Anything else goes on as the lowest
zone limit, 0.3 m/s, with a warning:

```text
[speed_limit_guard-12] [WARN] [1796515685.763908678] [robot1.speed_limit_guard]: speed_limit_raw sent 50 m/s, which is no zone limit (a clear of the local costmap resets the SpeedFilter): passed on 0.3 m/s, the lowest zone limit
```

The lowest limit is safe in every zone: a reset value comes only from a mask cell under the
robot, so the robot is in a zone or its margin, whose limit is 0.3 or 0.5 m/s. In a 0.5 m/s zone
it drives at 0.3 m/s for that one update, slower and never faster. When the info or the mask
changes (after a new `generate`), the guard works the limits out again. It runs on the wall clock:
it copies each message's stamp and needs no `/clock`. If it stops, the controller would keep its
last limit and hear no new one, so the whole launch ends with it.

**After the fix**, 65 local clears (28 on the 0.3 m/s zones' cells, 37 on the 0.5 m/s ones):
`speed_limit_raw` carried 26 reset values (10 times 30.0, 16 times 50.0, 0.081-0.100 s each), and
the guard warned 26 times. `speed_limit` carried 64 messages, every one 0.0, 0.3 or 0.5 m/s. In
the zones themselves the command and the ground truth stayed at the cap: at most 0.300 and
0.300 m/s in the packing area, 0.500 and 0.500 m/s at both ends of aisle 2, none over.

**How long a clear takes.** The script also timed each call, from the request to the answer, as
the caller waits. The local clear took 13.2-27.9 ms before the fix, median 17.4 ms (88 calls), and
15.2-28.3 ms after it, median 18.5 ms (65 calls). The global clear, whose costmap has one filter,
took 6.0-24.6 ms, median 8.6 ms (88 calls). The local costmap's log shows where the time goes
(medians of the 88): 5.1 ms until the KeepoutFilter subscribes again (all layers and that filter
reset), 8.5 ms more until the SpeedFilter subscribes again, and 3.3 ms more until the answer
reaches the caller. About 13 ms of it is the filters' reset, which a clear did not have before
the zones.

**Why the trees timed out.** In Nav2 1.3.13 a service node of the tree waits for its answer in
slices (`bt_service_node.hpp` lines 62-69 and 193-218): the navigator ticks the tree every 10 ms
(`bt_loop_duration`), and in each tick the node looks for the answer for at most half of that,
5 ms. At the tick when its timeout has passed, 20 ms by default (`default_server_timeout`), it
fails without looking again. So it saw only an answer that came within about 15 ms, and 77 of
the 88 local clears took longer. The costmap still cleared, but the tree counted the clear as
failed, and the round went straight on to the turn: in stage S6b's runs 5 of 7 local clears of
the trees timed out, none of 9 global ones. The fix is `server_timeout="100"` on the eight
`ClearEntireCostmap` nodes of the two trees, more than three times the slowest clear measured
(28.3 ms). The navigator's `default_server_timeout` stays 20 ms for its other service nodes.
In the [goal inside the forklift area](#a-goal-inside-a-zone), driven again after the fix, none
of its 11 clears timed out. In both of its clearing rounds the tree asked for the global clear
20-21 ms after the local one, so it saw the local answer only at its tick at about 20 ms, just
where the old timeout ran out.

The guard adds one hop: in the drives after the fix, each limit reached `speed_limit` within
1 ms of `speed_limit_raw` (the recording's sim-time clock counts whole milliseconds; median
0.5 ms over the 64 messages).

### See it

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
```

In a second terminal set up like the first:

```bash
ros2 lifecycle get   # 20 lines ending in active [3]: the zones' six servers, map_server, amcl, the ten servers, both costmaps
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.2, y: 1.5}, orientation: {w: 1.0}}}}"
ros2 topic echo --once /robot1/ground_truth/odom --field pose.pose.position   # about x 8.2, y 1.5
```

`send_goal` prints `Goal finished with status: SUCCEEDED`; Ctrl-C on it cancels the goal. RViz
opens `nav.rviz`, the navigation view: the map, the zones' masks, both costmaps, the path, the
footprint and the active safety field. Its "2D Goal Pose" tool sends a goal too: click on the map and drag to
set the heading
([warehouse_bringup README](../warehouse_bringup/README.md#the-navigation-view-navrviz)).

Measured in headless Gazebo on 2026-11-16, two runs: the 14 lifecycle nodes were active 19.3 s
and 12.0 s after the launch started (wall clock, polled with `ros2 lifecycle get`, so its own
start-up is included). The goal, 8.3 m from the spawn pose, was reached in 9.6 s and 9.7 s; ground
truth then lay 0.070 m and 0.065 m, 0.041 rad and 0.038 rad (2.3° and 2.2°) from it. Nav2 stops
within 0.10 m and 0.10 rad by AMCL's estimate, which was 0.058 m from the truth in the first run.
The first run was recorded: an 8.5 m path at up to 1.00 m/s, never in reverse, commands at
20.0 Hz; the real-time factor stayed at 1.00 and the container used 0.89 cores (`measure_load`).

Driving by hand while a goal runs works through twist_mux: teleop overrides Nav2, and Nav2
drives on half a second after teleop's last command. Cancel the goal before you drive by hand for
longer than a few seconds: while teleop holds the robot, the progress checker fails the goal
after 10 s without 0.5 m of progress
([Driving with teleop](../warehouse_bringup/README.md#driving-with-teleop)).

### Checking Nav2 by hand

Nav2 does not warn about a parameter it does not know, and a section that misses its node
leaves the node on its defaults. Nothing checks the configuration automatically (plan Q4 (c),
[ADR-008](../../docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)), so read the
running system back instead of the file. The checks H1-H10 below do that with standard `ros2`
commands. Run them after changing `config/nav2_params.yaml`, `launch/navigation.launch.py`,
`config/costmap_filters.yaml` or `launch/costmap_filters.launch.py`, `warehouse_bringup`'s
`config/twist_mux.yaml` or `robot.launch.py`, the outline in `warehouse_description`'s
`robot.yaml`, or the zones (`generate`); each stage of Phase 3 names the checks it runs. S7
added the corner lidars to H4 and H7, and S8a added H10, the fields the collision monitor runs.

How to run them:

1. Start Nav2 without RViz:
   `ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false`.
2. Open a second terminal set up like the first (the workspace sourced, the same
   `ROS_DOMAIN_ID`) and wait until H1 shows every node `active [3]`.
3. Leave the robot standing while the checks run: no goal, no teleop. Each `ros2` command joins
   DDS as a new participant, and a joining participant can pause the wheel odometry for a moment
   (Phase 2 report, problem 6). H1-H10 are about 132 commands.
4. Run no recorder, no RViz and no teleop window during the checks: they add subscribers and
   publishers, which H3, H4, H8 and H9 count.
5. Define these two first, in the same terminal:

   ```bash
   P() { n=$1; shift; for p in "$@"; do echo -n "$p: "; ros2 param get "$n" "$p"; done; }
   Q='--qos-durability transient_local --qos-reliability reliable'
   ```

   `P <node> <name>...` prints each parameter's name and its value. `Q` is for the latched
   topics of H9, used unquoted: `$Q`.

A check passes when its output shows the stated values. `ros2 param get` names the type, for
example `Double values are: [1.0, 0.0, 1.0]`.

**H1. Lifecycle states.** With no node name, `ros2 lifecycle get` lists every lifecycle node,
from one participant:

```bash
ros2 lifecycle get
```

It prints these 20 lines: the six servers of the zones (stage S6b), the map server, AMCL, the
ten Nav2 servers and the two costmaps.

```text
/keepout_global_info_server: active [3]
/keepout_global_mask_server: active [3]
/keepout_local_info_server: active [3]
/keepout_local_mask_server: active [3]
/map_server: active [3]
/robot1/amcl: active [3]
/robot1/behavior_server: active [3]
/robot1/bt_navigator: active [3]
/robot1/collision_monitor: active [3]
/robot1/controller_server: active [3]
/robot1/docking_server: active [3]
/robot1/global_costmap/global_costmap: active [3]
/robot1/local_costmap/local_costmap: active [3]
/robot1/planner_server: active [3]
/robot1/route_server: active [3]
/robot1/smoother_server: active [3]
/robot1/velocity_smoother: active [3]
/robot1/waypoint_follower: active [3]
/speed_info_server: active [3]
/speed_mask_server: active [3]
```

Within about 20 s of the launch; until then some say `unconfigured [1]` or `inactive [2]`. A
node that stays there failed to configure or activate: its error is in the launch's output. If
it prints nothing at all, or only some of the nodes (stage S9's first try listed only
`/map_server`), no `ros2` daemon was running: the command starts one, but lists the nodes itself
after only 0.5 s, before DDS discovery has named them all. Run it again.

**H2. Footprint, padding and frames.**

```bash
for c in local global; do P /robot1/${c}_costmap/${c}_costmap footprint footprint_padding robot_base_frame; done
for n in bt_navigator behavior_server smoother_server; do P /robot1/$n robot_base_frame; done
P /robot1/collision_monitor base_frame_id
for n in docking_server route_server; do P /robot1/$n base_frame; done
```

For each costmap it prints

```text
footprint: String value is: [[0.32, 0.24], [-0.32, 0.24], [-0.32, -0.24], [0.32, -0.24]]
footprint_padding: Double value is: 0.04
robot_base_frame: String value is: base_footprint
```

and then `base_footprint` on each of the other six lines. The footprint is `robot.yaml`'s
outline, which the launch writes in. Wrong values, and what they mean:

- `footprint: String value is: []`: Nav2's default. The launch did not write the outline in.
- `footprint_padding: Double value is: 0.009999999776482582`: Nav2's default, 0.01, kept as a
  float (`nav2_costmap_2d`'s `costmap_2d_ros.cpp`). That costmap's section did not reach it: a
  misspelt key, or a container started without its parameter file
  ([How the parameters reach the nodes](#how-the-parameters-reach-the-nodes)). A misspelt
  `footprint` would not show up here: the launch writes `footprint` in by its full path, and
  adds it where the file lacks it.
- `base_link`: the frame those servers use by default. Their section did not reach them.

**H3. Stamped commands, one type per topic.**

```bash
for n in controller_server velocity_smoother collision_monitor docking_server behavior_server; do ros2 param get /robot1/$n enable_stamped_cmd_vel; done
for t in cmd_vel_nav cmd_vel_smoothed cmd_vel_teleop cmd_vel_mux cmd_vel; do ros2 topic info /robot1/$t; done
```

It prints `Boolean value is: True` five times, then for the five topics in order:

```text
Type: geometry_msgs/msg/TwistStamped
Publisher count: 3
Subscription count: 1
Type: geometry_msgs/msg/TwistStamped
Publisher count: 1
Subscription count: 1
Type: geometry_msgs/msg/TwistStamped
Publisher count: 0
Subscription count: 1
Type: geometry_msgs/msg/TwistStamped
Publisher count: 1
Subscription count: 1
Type: geometry_msgs/msg/TwistStamped
Publisher count: 2
Subscription count: 1
```

`cmd_vel_nav` has three publishers, the controller and the spin and wait behaviours;
`cmd_vel_teleop` none while nobody drives by hand (the teleop window adds one); `cmd_vel` two,
the collision monitor and the docking server. A `False`, or a topic that lists two types
(`Type: ['geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped']`), means a node sends or
expects unstamped commands; diff_drive_controller takes only stamped ones, and twist_mux (with
`use_stamped: true`) only stamped ones too.

**H4. Topic map.**

```bash
ros2 topic info -v /robot1/scan
ros2 topic info -v /robot1/scan_corner_fl
ros2 topic info -v /robot1/scan_corner_rr
ros2 topic info -v /map
ros2 topic list | grep -xE '/(scan|odom|speed_limit|robot1/map|local_costmap/published_footprint)'
```

- `/robot1/scan` has one publisher, the bridge `gz_bridge`, and four subscribers: `amcl` and
  `collision_monitor` (`Node namespace: /robot1`), `local_costmap`
  (`/robot1/local_costmap`) and `global_costmap` (`/robot1/global_costmap`), all
  `BEST_EFFORT` like the bridge.
- `/robot1/scan_corner_fl` and `/robot1/scan_corner_rr` each have the publisher `gz_bridge` and
  three subscribers: `collision_monitor`, `local_costmap` and `global_costmap`, all
  `BEST_EFFORT`. `amcl` is not among them: it localizes on the puck's scan only.
- `/map` has one publisher, `map_server` (namespace `/`), and two subscribers: `amcl` and
  `global_costmap`.
- The `grep` prints nothing: none of `/scan`, `/odom`, `/speed_limit`, `/robot1/map` and
  `/local_costmap/published_footprint` exists. These are the absolute names of Nav2's sample
  parameter file; any of them means a topic left the robot's namespace.

`Unknown topic '/robot1/scan'` while `ros2 topic hz` shows the scan at 10 Hz means the command
asked before DDS discovery had found the bridge. Each `ros2` command looks at the graph through
the ROS daemon, which H1 starts; without a running daemon it joins DDS itself and looks only
briefly. In stage S7, with H4 run before any other command, the first three printed that line
and the fourth, after the daemon had started, did not.

**H5. Limits, rates and the route server.**

```bash
P /robot1/velocity_smoother max_velocity min_velocity max_accel max_decel smoothing_frequency velocity_timeout stamp_smoothed_velocity_with_smoothing_time feedback
P /robot1/controller_server controller_frequency speed_limit_topic FollowPath.desired_linear_vel FollowPath.rotate_to_heading_angular_vel FollowPath.max_angular_accel FollowPath.allow_reversing FollowPath.use_rotate_to_heading FollowPath.inflation_cost_scaling_factor FollowPath.cost_scaling_dist FollowPath.cost_scaling_gain FollowPath.regulated_linear_scaling_min_radius goal_checker.xy_goal_tolerance
P /robot1/behavior_server cycle_frequency behavior_plugins
for c in local global; do P /robot1/${c}_costmap/${c}_costmap inflation_layer.inflation_radius inflation_layer.cost_scaling_factor; done
P /robot1/route_server operations
P /robot1/collision_monitor transform_tolerance source_timeout base_shift_correction stop_pub_timeout cmd_vel_in_topic
```

The values of `config/nav2_params.yaml`, in the order asked:

- velocity smoother: `[1.0, 0.0, 1.0]`, `[0.0, 0.0, -1.0]`, `[0.5, 0.0, 2.5]`,
  `[-1.0, 0.0, -2.5]`, `20.0`, `0.2`, `True`, `OPEN_LOOP`
- controller server: `20.0`, `speed_limit`, `1.0`, `1.0`, `2.5`, `False`, `False`, `3.0`, `0.7`,
  `0.5`, `2.5`, `0.1`. `0.6`, `1.0` and `0.9` for the three after `3.0` are Nav2's defaults:
  the controller runs without the stall fix ([The safety fields](#the-safety-fields)).
- behavior server: `20.0`, `['spin', 'wait']`
- each costmap: `0.7`, `3.0`
- route server: `['ReroutingService']`. Its default list also has `AdjustSpeedLimit`, which
  would publish on `speed_limit` next to `speed_limit_guard`, which passes on the speed zones'
  limit; H9 (d) counts one publisher.
- collision monitor: `0.2`, `0.5`, `True`, `1.0`, `cmd_vel_mux` (twist_mux's output since S5;
  `cmd_vel_smoothed`, the velocity smoother's, would bypass twist_mux and leave teleop unchecked)

**H6. Trees without `BackUp`.** It prints each tree's path, then how many lines name `BackUp`:

```bash
for k in default_nav_to_pose_bt_xml default_nav_through_poses_bt_xml; do f=$(ros2 param get /robot1/bt_navigator $k | sed 's/^String value is: //'); echo "$f"; grep -c BackUp "$f"; done
```

The paths end in `share/warehouse_navigation/behavior_trees/navigate_to_pose.xml` and
`share/warehouse_navigation/behavior_trees/navigate_through_poses.xml`, and each is followed by
`0`. Nav2's stock trees would print `1`.

**H7. Costmap and collision monitor sources.**

```bash
for c in local global; do P /robot1/${c}_costmap/${c}_costmap voxel_layer.observation_sources; for s in puck corner_fl corner_rr; do P /robot1/${c}_costmap/${c}_costmap voxel_layer.$s.topic voxel_layer.$s.max_obstacle_height voxel_layer.$s.marking voxel_layer.$s.clearing; done; done
P /robot1/collision_monitor observation_sources
for s in puck corner_fl corner_rr; do P /robot1/collision_monitor $s.topic $s.type $s.source_timeout; done
```

- each costmap: `puck corner_fl corner_rr`, then for each source its topic and `0.8`, `True`,
  `True`. The topics: `/robot1/scan`, `/robot1/scan_corner_fl`, `/robot1/scan_corner_rr`
- collision monitor: `['puck', 'corner_fl', 'corner_rr']`, then `scan`, `scan`, `0.5`;
  `scan_corner_fl`, `scan`, `0.5`; `scan_corner_rr`, `scan`, `0.5`

A source left out of `observation_sources` is not read, even with its own block in the file: the
nodes set up only the sources the list names (`configureSources()` in
`collision_monitor_node.cpp`, the same list in `obstacle_layer.cpp`), and ROS ignores the
parameters of the other block without a warning. H4 then shows one subscriber fewer.

`0.0` and a `False` for `clearing` are the obstacle layer's defaults (`obstacle_layer.cpp`):
that costmap's layer section did not reach it, and with a top of 0.0 m it marks nothing. A
costmap topic without the leading `/robot1` is relative and resolves under the costmap node,
for example `/robot1/local_costmap/scan`, where nothing publishes. The monitor's `scan` is
relative on purpose: the monitor is a server node in `/robot1`.

**H8. The velocity chain.** Who publishes and who subscribes along the chain, with their QoS:

```bash
for t in cmd_vel_teleop cmd_vel_smoothed cmd_vel_mux cmd_vel; do ros2 topic info -v /robot1/$t; done
```

Each topic prints its type, `geometry_msgs/msg/TwistStamped`, then each publisher and each
subscription with its `Node name`, `Node namespace` (`/robot1` for every one here) and QoS:

| Topic | Publishers | Subscriptions |
|---|---|---|
| `cmd_vel_teleop` | none while nobody drives by hand (the teleop window adds one) | `twist_mux`, `BEST_EFFORT` |
| `cmd_vel_smoothed` | `velocity_smoother`, `RELIABLE` | `twist_mux`, `BEST_EFFORT` |
| `cmd_vel_mux` | `twist_mux`, `RELIABLE` | `collision_monitor`, `RELIABLE` |
| `cmd_vel` | `collision_monitor` and `docking_server`, both `RELIABLE` | `diff_drive_controller`, `BEST_EFFORT` |

Every endpoint is `VOLATILE`; `History (Depth)` prints `UNKNOWN` on Jazzy, because discovery
does not carry it. What the values mean:

- Every publisher is reliable. twist_mux and diff_drive_controller subscribe with the system
  default QoS (`SystemDefaultsQoS` in their code), which Fast DDS, Jazzy's default middleware,
  makes best effort for a subscription. A reliable publisher matches a best-effort subscription,
  and the messages then travel best effort: a lost one is not sent again. On one machine that
  is rare, and every sender repeats its command 20 times a second; the teleop window sends
  three zero commands when a key is released for the same reason.
- `cmd_vel_smoothed` with `collision_monitor` among its subscriptions, or `cmd_vel_mux` without
  one: the monitor still reads the smoother, past twist_mux (its `cmd_vel_in_topic`, H5), so
  teleop's commands reach nothing.
- `cmd_vel` with `twist_mux` among its publishers while Nav2 runs: twist_mux's output was not
  remapped to `cmd_vel_mux` (`warehouse_bringup`'s `robot.launch.py`), so teleop drives past the
  collision monitor.

Without navigation (`navigation:=false`) the same command shows the chain without Nav2:
`cmd_vel_teleop` and `cmd_vel_smoothed` with the subscription `twist_mux` and no publisher,
`Unknown topic '/robot1/cmd_vel_mux'`, and `cmd_vel` with one publisher, `twist_mux`, and the
subscription `diff_drive_controller`.

Then the mux's own parameters, which `warehouse_bringup`'s `config/twist_mux.yaml` sets:

```bash
P /robot1/twist_mux use_stamped topics.teleop.topic topics.teleop.timeout topics.teleop.priority topics.navigation.topic topics.navigation.timeout topics.navigation.priority use_sim_time
```

It prints `True`, `cmd_vel_teleop`, `0.5`, `100`, `cmd_vel_smoothed`, `0.5`, `10` and `True`.
`Parameter not set` for the `topics` keys means the file's section did not reach the node (its
key must match `/robot1/twist_mux`, as `/**/twist_mux` does): twist_mux then has no inputs, and
nothing reaches the base. `use_sim_time` `False` in Gazebo means the timeouts run on the wall
clock.

**H9. The zone filters and their masks** (stage S6b). Five parts: the filter info, the masks,
the costmaps' filters, who talks on `speed_limit_raw` and `speed_limit`, and what they say
during a drive.

(a) The three filter info messages, from the info servers:

```bash
for f in keepout_global keepout_local speed; do ros2 topic echo --once $Q /${f}_filter_info; done
```

Three messages, with `type` 0, 0 and 2 (0 is keep-out, 2 a speed limit in m/s),
`filter_mask_topic` `/keepout_global_filter_mask`, `/keepout_local_filter_mask` and
`/speed_filter_mask`, `base` 0.0 each, and `multiplier` 1.0, 1.0 and 0.009999999776482582. The
last is 0.01 as a float32, the message's type for it. The speed one:

```text
header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
type: 2
filter_mask_topic: /speed_filter_mask
base: 0.0
multiplier: 0.009999999776482582
---
```

`$Q` asks for the publishers' QoS. An info server sends its message once, when it activates, and
only a transient local subscription still gets it later. Without `$Q`, `ros2 topic echo` copies
the publisher's QoS if it has discovered the publisher already; if not, it subscribes volatile
and waits forever.

(b) Each mask's grid, and a hash of every one of its cells:

```bash
for M in /keepout_global_filter_mask /keepout_local_filter_mask /speed_filter_mask; do ros2 topic echo --once --field info $Q $M; ros2 topic echo --once --field data $Q $M | grep -oE -- '-?[0-9]+' | sha256sum; done
```

Each `info` shows `resolution: 0.05000000074505806`, `width: 636`, `height: 428` and the origin
`x: -2.2`, `y: -2.7`, `z: 0.0`. Then come the three hashes:

```text
810b95aad433faa95cc013bc85166a8c5870e62cb334a94ee1e2f59076ff3dad  -
d55f7111a4b2a3b43fbd7aaed50f040e673cea03f8692c0a0020634580b60a8e  -
480cfe1a06faa30df43f212621442732352f977e55f6fd309232c36dec3bc5bf  -
```

Compare them with `ros2 run warehouse_layout masks --report`, run from the workspace root: its
`grid:` line and its `cells sha256` line for `keepout_global`, `keepout_local` and `speed`. They
must be equal. `--field data` prints the cell array whole (`array('b', [0, 0, ...])`, 272,208
values), and `grep` turns it into one number per line, the text `masks --report` hashes. Equal
hashes mean that every cell the costmaps receive holds the value `generate` meant: the ramp's
values 1-99 and the speeds 30 and 50 survived the PGM files' scale encoding and the map server.
A different hash: the installed masks are older than the source (build again after `generate`),
or the launch's `masks:=` points at other files.

(c) The filters the two costmaps run:

```bash
P /robot1/global_costmap/global_costmap filters keepout_filter.filter_info_topic keepout_filter.override_lethal_cost
P /robot1/local_costmap/local_costmap filters keepout_filter.filter_info_topic keepout_filter.override_lethal_cost speed_filter.filter_info_topic speed_filter.speed_limit_topic
```

```text
filters: String values are: ['keepout_filter']
keepout_filter.filter_info_topic: String value is: /keepout_global_filter_info
keepout_filter.override_lethal_cost: Boolean value is: False
filters: String values are: ['keepout_filter', 'speed_filter']
keepout_filter.filter_info_topic: String value is: /keepout_local_filter_info
keepout_filter.override_lethal_cost: Boolean value is: True
speed_filter.filter_info_topic: String value is: /speed_filter_info
speed_filter.speed_limit_topic: String value is: /robot1/speed_limit_raw
```

`String values are: []` for `filters` means the costmap runs without zones: its section in
`config/nav2_params.yaml` lost its `filters` line. `Parameter not set` for a filter's key means
that filter is not in the costmap's list. `speed_limit_raw` without `/robot1/` would be relative
to the costmap node, `/robot1/local_costmap/speed_limit_raw`, where the guard does not listen.
`/robot1/speed_limit` would bypass the guard (stage S6c,
[What a clear does to the speed limit](#what-a-clear-does-to-the-speed-limit)).

(d) Who talks on `speed_limit_raw` and `speed_limit`, and the guard's clock:

```bash
ros2 topic info -v /robot1/speed_limit_raw
ros2 topic info -v /robot1/speed_limit
P /robot1/speed_limit_guard use_sim_time filter_info_topic
```

`speed_limit_raw`: `Publisher count: 1`, the node `local_costmap` in the namespace
`/robot1/local_costmap` (the SpeedFilter runs inside the local costmap), and
`Subscription count: 1`, `speed_limit_guard` in `/robot1`. `speed_limit`: `Publisher count: 1`,
`speed_limit_guard` in `/robot1`, and `Subscription count: 1`, `controller_server` in `/robot1`.
All four `RELIABLE` and `VOLATILE`. Then `use_sim_time: Boolean value is: False` and
`filter_info_topic: String value is: /speed_filter_info`. A recorder, `ros2 topic echo` and RViz
each add a subscription. A second publisher on `speed_limit` would be the route server's
`AdjustSpeedLimit` (H5), or a SpeedFilter that bypasses the guard; no subscriber on
`speed_limit_raw`, a guard that is not running.

(e) What it says during a drive: start `ros2 topic echo /robot1/speed_limit` before the robot
moves, then drive through a slow zone, as in [See the zones](#see-the-zones). Each message has
`percentage: false` and `speed_limit` 0.29999999329447746 or 0.4999999888241291 when the robot
enters a zone's margin, and 0.0 (no limit) when it leaves. They are 30 and 50 times the float32
multiplier of (a). The guard passes these on unchanged, so `speed_limit_raw` says the same, except
after a clear of the local costmap, when it can say 30.0 or 50.0 for one update and
`speed_limit` says 0.29999999329447746.

**H10. The fields the monitor runs** (stage S8a; `catch_all`'s range since the goal-end stage).
The bands in the order the monitor tries them, each band's points, then `catch_all`'s range:

```bash
P /robot1/collision_monitor velocity_fields.velocity_polygons velocity_fields.rotate.points velocity_fields.reverse.points velocity_fields.slow.points velocity_fields.aisle.points velocity_fields.fast.points velocity_fields.catch_all.points velocity_fields.catch_all.linear_min velocity_fields.catch_all.linear_max velocity_fields.catch_all.theta_min velocity_fields.catch_all.theta_max
```

```text
velocity_fields.velocity_polygons: String values are: ['rotate', 'reverse', 'slow', 'aisle', 'fast', 'catch_all']
velocity_fields.rotate.points: String value is: [[0.485, 0.000], [0.468, 0.126], [0.420, 0.243], [0.343, 0.343], [0.243, 0.420], [0.126, 0.468], [0.000, 0.485], [-0.126, 0.468], [-0.243, 0.420], [-0.343, 0.343], [-0.420, 0.243], [-0.468, 0.126], [-0.485, 0.000], [-0.468, -0.126], [-0.420, -0.243], [-0.343, -0.343], [-0.243, -0.420], [-0.126, -0.468], [0.000, -0.485], [0.126, -0.468], [0.243, -0.420], [0.343, -0.343], [0.420, -0.243], [0.468, -0.126]]
velocity_fields.reverse.points: String value is: [[0.43, 0.42], [0.43, -0.42], [-0.55, -0.42], [-0.55, 0.42]]
velocity_fields.slow.points: String value is: [[0.55, 0.42], [0.55, -0.42], [-0.43, -0.42], [-0.43, 0.42]]
velocity_fields.aisle.points: String value is: [[0.65, 0.45], [0.65, -0.45], [-0.37, -0.45], [-0.37, 0.45]]
velocity_fields.fast.points: String value is: [[1.00, 0.55], [1.00, -0.55], [-0.37, -0.55], [-0.37, 0.55]]
velocity_fields.catch_all.points: String value is: [[1.19, 0.88], [1.19, -0.88], [-0.56, -0.88], [-0.56, 0.88]]
velocity_fields.catch_all.linear_min: Double value is: -inf
velocity_fields.catch_all.linear_max: Double value is: inf
velocity_fields.catch_all.theta_min: Double value is: -inf
velocity_fields.catch_all.theta_max: Double value is: inf
```

It passes when the six bands come in this order, each `points` string equals, character for
character, the line that `ros2 run warehouse_description safety_fields` prints for that band
under "The points of each band as configured", and `catch_all`'s four bounds are `-inf`, `inf`,
`-inf` and `inf`: a finite bound would leave the commands beyond it in no band. The `rotate`
string is one line of 406 characters: YAML joins the five lines of the quoted string in
`nav2_params.yaml` with single spaces. A band left out of `velocity_polygons` is not used, even
with its own block in the file (as a source left out of `observation_sources`, H7), and a band
out of order changes which field a command gets, because the monitor takes the first band that
contains it. `Parameter not set` for a band's `points` means the band is not in the list. The
numbers behind each polygon are in [The safety fields](#the-safety-fields).

Pasted exactly as written here on 2026-11-16, H1-H7 printed the values above in two runs, with
every node active 11.4 s and 12.4 s after the launch. With a copy of `nav2_params.yaml` whose
local costmap section misspells `footprint_padding` (`params_file:=` the copy), H2 printed
`0.009999999776482582` for the local costmap and `0.04` for the global one. On 2026-11-17, after
the stall fix, H5 printed the values above in two runs, the stall fix's `0.7`, `0.5` and `2.5`
included. Right after the launch, a `ros2 param get` on the velocity smoother sometimes answers
`Node not found` or times out waiting for the node's parameter services (once in the first run,
twice in the second); each of those keys printed the stated value in the other run. On
2026-11-29 (stage S5), run as written here on a fresh launch, H1, H3, H5 and H8 printed the
values above, H5 with `cmd_vel_mux` as the monitor's input; with `localization:=amcl` and no
navigation, H8 printed the chain without Nav2 described under H8. In stage 3a-runs, the same
day, H2-H8 printed the values above on two fresh launches, once after a navigation goal and once
with the robot at its spawn. On each, the first H1 ran with no daemon running yet and printed
nothing; on the second launch the next H1, 5 s later, printed the 14 lines. On 2026-12-06
(stage S6b), on a fresh launch with the robot at its spawn and nothing else running, H1 printed
the 20 lines at its first try, 17 s after the launch started, and H9 (a)-(d) printed the values
above; the three hashes equal `masks --report`'s, whose 9 mask rules all pass. H9 (e) then ran
with the drive of [See the zones](#see-the-zones) and printed the values listed there. Later the
same day (stage S6c), on the launch of the S6c benchmark with the robot standing after its 20
goals, H9 (c) and (d) printed the values above, the guard's included. Later again (stage S8a),
on two fresh launches with the robot standing at x 16, y 6 and nothing else running, H10,
started about 20 s after the launch, printed the values above, each `points` string equal to
`safety_fields`' line. In the goal-end stage (2026-12-06), on a fresh launch set up the same way,
H10 started about 30 s after the launch printed the values above, `catch_all`'s four bounds
included, each `points` string again equal to `safety_fields`' line. On 2026-12-12 (stage S9,
Phase 3b's acceptance), H1-H10 ran in a row, as written here, on a fresh launch with the robot
standing at its spawn and nothing else running, from 26 s after the launch for 6 min 16 s. Each
printed the values above. H1's first try listed only `/map_server`, the next, 5 s later, the 20
nodes. H9's three hashes equal `masks --report`'s, whose 9 mask rules pass, and H10's six
`points` strings equal `safety_fields`' lines. H9 (e) then ran with the demo drive of the Phase 3b
GIF (spawn, (25.0, 10.25), `pick_4_07`) and printed 11 messages, each `percentage: false`: 0.3 at
(2.20, 1.77) into the packing area's margin and 0.0 at (8.07, 2.37) out of it; 0.5 and 0.0 three
times past the south ends of aisles 3 and 4; 0.3 and 0.0 across the staff crossing's corner
margin; and 0.5 at (11.89, 10.26), into aisle 4's north segment, where the drive ended.

### Things that look wrong but are not

- `diff_drive_controller` logs `Velocity command timed out. Braking.` once a second while the
  robot stands without a goal: Nav2 sends no commands then, and the base's 0.15 s timeout fires.
  `evaluate_navigation` counts these apart and judges only those while the robot is commanded to
  move.
- At start-up the costmaps log `Timed out waiting for transform from base_footprint to odom` (or
  `to map`) a few times, until the EKF and AMCL publish their transforms.
- Right after that the local costmap logs `CostmapFilter: failed to get costmap frame (odom)
  transformation to mask frame (map) with error: Lookup would require extrapolation into the
  past` for about half a second of sim time (6 times on 2026-12-06). The masks are in `map`, the
  local costmap in `odom`, and AMCL publishes its first `map -> odom` at 2 s of sim time. It
  stops by itself.
- After every clear of a costmap (a recovery), each of its filters warns `New filter mask arrived
  from /keepout_global_filter_mask topic. Updating old filter mask.` (or its own mask topic). The
  clear resets the filters, which subscribe again and receive the latched mask once more; they
  warn because they still hold the old one. The mask is the same.
- After a clear of the local costmap with the robot in a speed zone, `speed_limit_guard` may warn
  `speed_limit_raw sent 30 m/s, which is no zone limit (a clear of the local costmap resets the
  SpeedFilter): passed on 0.3 m/s, the lowest zone limit` (or 50 m/s). The clear reset the
  SpeedFilter for one update, and the controller got 0.3 m/s instead
  ([What a clear does to the speed limit](#what-a-clear-does-to-the-speed-limit)). A warning
  without a clear, or with another value, is worth a look.
- After teleop has driven the robot's centre onto a lethal cell of the controller mask (a zone
  grown by 0.10 m), the local costmap logs `KeepoutFilter: Pose is in keepout zone, reducing cost
  override to navigate out.`: `override_lethal_cost` lowers the zone's cost so that RPP can drive
  the robot out ([Keep-out and speed zones](#keep-out-and-speed-zones)). Nav2 on its own never
  drove there: `evaluate_navigation` counted 0 in every run with the zones.
- `ros2 topic echo /robot1/speed_limit` prints nothing while the robot stands, even inside a
  zone: the SpeedFilter publishes only when the limit changes, the guard only when the filter
  does, and a subscriber that joins later does not get the last message. It prints
  0.29999999329447746 and 0.4999999888241291 rather than 0.3 and 0.5: the multiplier 0.01
  travels as a float32 (H9 (a)).
- `docking_server` warns `Dock database filepath nor dock parameters set`: there are no docks
  until Phase 5.
- At the first goal `controller_server` warns `No goal checker was specified in parameter
  'current_goal_checker'` (and the same for the progress checker): the goal names none, so the
  server uses the only one it has.
- `ros2 topic info /robot1/cmd_vel_nav` counts 3 publishers: the controller and one for each
  behaviour (spin, wait). `/robot1/cmd_vel` counts 2: the collision monitor and the docking
  server, which publishes only while it docks.
- At Ctrl-C, launch reports `process[component_container_isolated-10] failed to terminate '5'
  seconds after receiving 'SIGINT', escalating to 'SIGTERM'`, sometimes also `... escalating to
  'SIGKILL'`, then `process has died` with exit code -11 (a segmentation fault) or -9 (killed).
  Every server deactivates and cleans up within about a second, but the container does not
  finish its own shutdown, so launch ends it. The container shut down this way in every run of
  the [PC assessment](../../docs/research/PC_ASSESSMENT.md) (§5.3, "Nav2") and of stage S2a.
  Every process still stops, 6-11 s after the Ctrl-C.

## Running

Mapping and localization need Gazebo (the lidar). From the workspace root:

```bash
# Make a map (maps/README.md has the whole procedure)
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=slam
ros2 lifecycle get /robot1/slam_toolbox            # active

# Localize on the saved map
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl
ros2 lifecycle get /map_server                     # active
ros2 lifecycle get /robot1/amcl                    # active
ros2 topic info -v /robot1/tf                      # publishers include amcl
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static

# Navigate with Nav2 (AMCL runs inside Nav2's container, the zones' servers in filter_container);
# a goal: see "See it" and "See the zones" above
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
```

In RViz (`map.rviz`, fixed frame `map`) the scan should lie on the map's walls. Drag the
"2D Pose Estimate" tool on the map to put AMCL somewhere else, then drive and watch the
particle cloud find the robot again.

The map server also runs on its own, without a simulator. A late subscriber still receives the
map:

```bash
ros2 run warehouse_layout rasterize --out /tmp/layout_map      # a map drawn from the layout
ros2 launch warehouse_navigation map_server.launch.py map:=/tmp/layout_map.yaml
ros2 topic echo /map --qos-durability transient_local --qos-reliability reliable --once --field info
```
