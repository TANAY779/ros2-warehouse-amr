# warehouse_bringup

Top-level launch files and configuration. This is the entry point for running the system: every
demo starts with `ros2 launch warehouse_bringup ...`. The package also has the teleop window, for
driving the robot by keyboard ([Driving with teleop](#driving-with-teleop)).

## Files

| File | What it does |
|---|---|
| `launch/sim.launch.py` | Everything for one simulated robot: Gazebo (world scope, `hardware:=gz` only; `gz_gui` and `physics_step` go to `warehouse_gazebo`'s `gazebo.launch.py`), the robot (`robot.launch.py`) at its spawn pose ([Where the robot spawns](#where-the-robot-spawns)), the map server (system scope, `localization:=amcl` only, which `navigation:=true` implies), the servers of the keep-out and speed zones (system scope, `navigation:=true` only: `warehouse_navigation`'s `costmap_filters.launch.py`) and RViz. Sets `use_sim_time` for every node with `SetParameter`. RViz runs in the robot's absolute namespace with the same `/tf` remaps as the robot, and `/goal_pose` and `/clicked_point` remapped into the namespace too; it opens `robot.rviz`, `map.rviz` or `nav.rviz` |
| `launch/robot.launch.py` | The robot scope (plan §2.3), inside `PushROSNamespace(/<namespace>)` with `/tf` and `/tf_static` remapped to the namespace: `robot_state_publisher`, the controller manager (in Gazebo, or `ros2_control_node` for mock hardware), the three controller spawners, the EKF, `twist_mux` ([How commands reach the base](#how-commands-reach-the-base-twist_mux)), and slam_toolbox or AMCL ([Mapping and localization](#mapping-and-localization)) or Nav2 with AMCL ([Navigation with Nav2](#navigation-with-nav2)). Sets `use_sim_time` for its own nodes, so it also runs on its own. The namespace is absolute because the gz topic names in the URDF are: an enclosing namespace must not move the ROS side away from them. Phase 9 includes it once per robot |
| `config/twist_mux.yaml` | `twist_mux`'s inputs: teleop (`cmd_vel_teleop`, priority 100) over Nav2 (`cmd_vel_smoothed`, priority 10), both with a 0.5 s timeout, stamped; the reason for each value is next to it |
| `rviz/robot.rviz` | RViz view of one robot: model, TF, the three scans (best effort: the puck's `scan` red, the corner lidars' `scan_corner_fl` blue and `scan_corner_rr` magenta), EKF and wheel odometry. Topic names are relative, so they resolve in the namespace RViz runs in. The TF display starts with the frames of the visual-only parts hidden (shell, groove, bumpers, tote tray, stop button, status light, the three lidar mounts, wheel hubs); tick them under TF > Frames |
| `rviz/map.rviz` | RViz view of the map, used instead of `robot.rviz` when `localization` is not `none`: fixed frame `map`, the whole hall from above, the map (`/map`, transient local), scan, model, TF, AMCL's particle cloud and pose, the ground-truth pose (magenta arrow) and the "2D Pose Estimate" tool on the relative `initialpose` |
| `rviz/nav.rviz` | RViz view of Nav2, used instead of `map.rviz` when `navigation:=true`: fixed frame `map`, the whole hall from above, the map, the keep-out and speed masks, both costmaps, the planned path, the footprint, the collision monitor's field and the points it checks, the scan, AMCL's particles and the robot; the tools "2D Pose Estimate", "2D Goal Pose", "Publish Point" and "Measure" ([The navigation view](#the-navigation-view-navrviz)) |
| `warehouse_bringup/hold_to_drive.py` | The teleop window's logic: which command to send for the keys held, and when, within its speed caps (reverse, manual mode). Plain Python, no Qt and no ROS |
| `warehouse_bringup/connection.py` | Which clock the teleop window stamps its commands with, whether its manual mode is on, and the text and colour of the line at its top. Plain Python, no Qt and no ROS |
| `warehouse_bringup/teleop_window.py` | The teleop window (Qt: key, focus and close events in, commands out) and its ROS node (parameters, the `cmd_vel_teleop` publisher in `/robot1` by default, the look at the ROS graph that chooses the clock and the manual mode) |
| `scripts/teleop_window.py` | Starts the window. CMake installs it as `lib/warehouse_bringup/teleop_window`, the file `ros2 run warehouse_bringup teleop_window` runs |

## Running

From the workspace root, after `colcon build` and `source install/setup.bash`:

```bash
# Gazebo window + RViz, robot in /robot1 (the defaults)
ros2 launch warehouse_bringup sim.launch.py world:=empty namespace:=robot1

# The warehouse, generated from warehouse_layout's layout.yaml; robot1 spawns at its spawn pose
ros2 launch warehouse_bringup sim.launch.py world:=warehouse

# No windows at all (SSH, scripted runs); the scanner still renders through EGL
ros2 launch warehouse_bringup sim.launch.py headless:=true

# RViz without the Gazebo window, which costs real time (warehouse_gazebo README)
ros2 launch warehouse_bringup sim.launch.py world:=warehouse gz_gui:=false

# Physics steps of 2 ms instead of the world's 1 ms (0.001, 0.002 or 0.005)
ros2 launch warehouse_bringup sim.launch.py world:=warehouse physics_step:=0.002

# No simulator: mock hardware, wall clock
ros2 launch warehouse_bringup sim.launch.py hardware:=mock

# Make a map with slam_toolbox, or localize on the saved map with AMCL (Gazebo only)
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=slam
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl

# Navigate with Nav2, localized by AMCL (Gazebo only)
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false

# World and robot separately, as Phase 9 will do once per robot (two terminals)
ros2 launch warehouse_gazebo gazebo.launch.py headless:=true
ros2 launch warehouse_bringup robot.launch.py namespace:=robot1
```

In the warehouse, RViz (fixed frame `odom`) shows the scan outlining the walls and the shelf
plinths.

`robot.launch.py` takes the same `namespace`, `hardware`, `use_sim_time`, `x`, `y`, `yaw`,
`localization`, `navigation` and `params_file` arguments as `sim.launch.py` (table below); it
does not start Gazebo, the map server or RViz. It does not know the world either, so it does
not read the registry: its `x`, `y` and `yaw` default to `0.0`.

| Argument | Default | Meaning |
|---|---|---|
| `world` | `empty` | World file in `warehouse_gazebo/worlds`: `empty` (ground plane) or `warehouse` (generated by `warehouse_layout`) |
| `namespace` | `robot1` | Robot namespace: nodes, topics, TF and gz topics live under it. `namespace:=/` runs the robot without one (`ros2 launch` refuses an empty value) |
| `hardware` | `gz` | `gz` (Gazebo through `gz_ros2_control`) or `mock` (`mock_components`). `real` is reserved and refused |
| `use_sim_time` | `true` for `gz`, `false` for `mock` | Use Gazebo's `/clock` |
| `headless` | `false` | No Gazebo window and no RViz |
| `gz_gui` | `true` | `false`: Gazebo runs without its window, RViz stays on ([warehouse_gazebo README](../warehouse_gazebo/README.md#gazebo-without-its-window-gz_gui)). `headless:=true` turns both off whatever `gz_gui` says. `gz` only |
| `rviz` | `true` | Start RViz (never when headless) |
| `physics_step` | empty | `0.001`, `0.002` or `0.005`: Gazebo runs a copy of the world with this physics step in seconds ([warehouse_gazebo README](../warehouse_gazebo/README.md#the-physics-step-physics_step)); any other value stops the launch before Gazebo starts. Empty: the world file's step (1 ms). `gz` only |
| `x`, `y`, `yaw` | empty | Spawn pose in the world, in m and rad (`gz` only). Each one not given comes from the location registry, or is 0: [Where the robot spawns](#where-the-robot-spawns) |
| `localization` | `none` | `none` (odometry only), `slam` (map with slam_toolbox) or `amcl` (localize on `map` with AMCL). Needs `hardware:=gz`: [Mapping and localization](#mapping-and-localization) |
| `map` | `warehouse_navigation/maps/warehouse.yaml` | The map `localization:=amcl` serves on `/map`, a `map_server` YAML file (`sim.launch.py` only) |
| `navigation` | `false` | `true`: Nav2 drives the robot to goal poses, with AMCL in the same container. Implies `localization:=amcl`, refuses `slam`. Needs `hardware:=gz`: [Navigation with Nav2](#navigation-with-nav2) |
| `params_file` | `warehouse_navigation/config/nav2_params.yaml` | Nav2's parameter file for `navigation:=true`, for experiments with a copy. A file that does not exist stops the launch before Gazebo starts |

## Where the robot spawns

`sim.launch.py` works out the spawn pose before anything starts, one value at a time:

1. `x`, `y` or `yaw` given on the command line: that value.
2. Otherwise, if the location registry `warehouse_layout/generated/locations.yaml` was
   generated for this world (its `world:` key), the value from the robot's spawn pose there:
   the entry with `kind: spawn` and `robot:` equal to the namespace. robot1 spawns at the world
   origin facing east (+x); robot2 and robot3 park 1.2 m to its south and north.
3. Otherwise (the `empty` world): 0.

It logs the result:

```text
[INFO] [launch.user]: /robot1 spawns at x 0 m, y 0 m, yaw 0 rad (its registry pose spawn_robot1)
```

In the warehouse, a namespace with no spawn pose in the registry stops the launch before
Gazebo starts, with an error that lists the namespaces it has. Give `x`, `y` and `yaw`, or add
a spawn to `layout.yaml` and run `ros2 run warehouse_layout generate`.

**Why the registry pose goes to Gazebo unchanged.** The layout and the registry are written in
the map frame, and the map frame is the Gazebo world frame, with its origin at robot1's spawn
pose (warehouse_layout README). The EKF starts `odom` where the robot spawns, so for robot1
`odom`, `map` and the world are the same frame at the start, and a map made from there lines up
with the world. A layout fit rule (`spawns`) keeps robot1 at (0, 0, 0).

**Why an `OpaqueFunction`.** A launch argument's default can be a substitution
(`use_sim_time`'s is "is `hardware` equal to `gz`"), but this one needs Python: read a file from
another package's share directory, then look up the namespace in it. An `OpaqueFunction` is a
Python function that launch calls once every argument has its value; it returns more actions.
Here it returns `SetLaunchConfiguration` actions that fill in `x`, `y` and `yaw`. It runs
first, before Gazebo: an error raised while `gz sim` is starting would leave the Gazebo server
running after the launch has stopped.

Check where the robot is (ground truth, the world pose, `frame_id` `map`):

```bash
ros2 topic echo /robot1/ground_truth/odom --once --field pose.pose.position   # about 0, 0
```

## Mapping and localization

`localization:=slam` adds slam_toolbox to the robot, which builds a map of the warehouse.
`localization:=amcl` adds AMCL to the robot, which localizes on a saved map, and starts the map
server in the system scope to serve that map. The argument takes one value, so the two never run
together (both would publish `map -> odom`). `warehouse_navigation`'s README explains SLAM, AMCL,
their parameters and how to make the map.

| | `none` | `slam` | `amcl` |
|---|---|---|---|
| Robot scope (`/robot1`) | EKF | + `slam_toolbox` | + `amcl`, `lifecycle_manager_localization` |
| System scope (`/`) | | | `map_server`, `lifecycle_manager_map`, serving `map` on `/map` |
| `map -> odom` from | nobody | slam_toolbox | AMCL |
| RViz | `robot.rviz` (fixed frame `odom`) | `map.rviz` (fixed frame `map`) | `map.rviz` |

Both are included inside `robot.launch.py`'s namespaced group, after the `/tf` remaps, like the
EKF: they read the robot's own `scan` and `tf`. AMCL starts at the spawn pose: the spawn pose is
a pose in the map frame, because the map frame is the Gazebo world frame.

Both need the lidar, so mock hardware refuses them before anything starts:

```text
[ERROR] [launch]: Caught exception in launch (see debug for traceback): localization:=slam needs
the lidar, and hardware:=mock has none: mock hardware simulates the wheels and the IMU only. Use
hardware:=gz, or leave localization at none.
```

With `localization:=amcl`, `sim.launch.py` checks that the map file exists before Gazebo starts.
By default it serves the committed warehouse map, made with slam_toolbox
([its README](../warehouse_navigation/maps/README.md)). `map:=` serves another one, for example a
map of your own or the map drawn from the layout (the fallback of plan risk R6):

```bash
ros2 run warehouse_layout rasterize --out /tmp/layout_map
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl map:=/tmp/layout_map.yaml
```

Measured in headless Gazebo (2026-11-07 and 2026-11-08): `map_server` active 1.5-1.7 s after the
launch, AMCL 2.4-4.9 s, slam_toolbox 1.5-1.7 s. With `localization:=slam` or `amcl`, RViz opens `map.rviz`.

`robot.launch.py localization:=amcl` on its own needs the map server next to it, as Phase 9 will
run it: the system scope once, the robot scope per robot.

```bash
ros2 launch warehouse_navigation map_server.launch.py map:=/tmp/layout_map.yaml
```

Check by hand:

```bash
ros2 lifecycle get /robot1/slam_toolbox   # localization:=slam: active
ros2 lifecycle get /map_server            # localization:=amcl: active
ros2 lifecycle get /robot1/amcl           # localization:=amcl: active
ros2 topic info -v /robot1/tf             # publishers: robot_state_publisher, ekf_filter_node, and slam_toolbox or amcl
```

## Navigation with Nav2

`navigation:=true` adds Nav2 to the robot: give it a goal pose on the map and it drives there.
AMCL localizes it, so `navigation:=true` implies `localization:=amcl`. `sim.launch.py` sets it
before anything starts, so the map server starts and the map file is checked as for AMCL, and
logs:

```text
[INFO] [launch.user]: navigation:=true runs AMCL: localization:=amcl, with the map server serving the map:= file
```

| | `localization:=amcl` | `navigation:=true` |
|---|---|---|
| Robot scope (`/robot1`) | `amcl` and `lifecycle_manager_localization`, two processes | one process, `nav2_container`: AMCL, its manager, the ten Nav2 servers and `lifecycle_manager_navigation` |
| System scope (`/`) | `map_server`, `lifecycle_manager_map` | the same, and one more process, `filter_container`: the six servers of the keep-out and speed masks and `lifecycle_manager_filters` (stage S6b, [Keep-out and speed zones](../warehouse_navigation/README.md#keep-out-and-speed-zones)) |
| RViz | `map.rviz` | `nav.rviz` ([below](#the-navigation-view-navrviz)) |

`warehouse_navigation`'s README explains what runs, how a goal becomes motion and how the
parameters reach the nodes ([Navigation with Nav2](../warehouse_navigation/README.md#navigation-with-nav2-phase-3)).
`params_file:=` runs Nav2 with another parameter file, for example a copy of
`warehouse_navigation/config/nav2_params.yaml` with one value changed; it must be in the same
style (plain node keys, `<robot_namespace>`).

See it:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
# in a second terminal, once `ros2 lifecycle get` shows every node active [3] (within 20 s):
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.2, y: 1.5}, orientation: {w: 1.0}}}}"
```

The robot drives the 8.3 m to (8.2, 1.5), across the open floor south of the shelves, and stops
within 0.10 m and 0.10 rad of the goal by AMCL's estimate. Measured in headless Gazebo on
2026-11-16, two runs: 9.6 s and 9.7 s, then 0.070 m and 0.065 m from the goal by ground truth.

Nav2 needs the lidar, and AMCL cannot share the robot with slam_toolbox, so these two stop the
launch before anything starts:

```text
[ERROR] [launch]: Caught exception in launch (see debug for traceback): navigation:=true needs
the lidar (AMCL, the costmaps and the collision monitor read the scan), and hardware:=mock has
none: mock hardware simulates the wheels and the IMU only. Use hardware:=gz, or leave navigation
at false.
[ERROR] [launch]: Caught exception in launch (see debug for traceback): navigation:=true
localizes with AMCL on the saved map, and localization:=slam would run slam_toolbox next to it:
both publish map -> odom. Leave localization at none or amcl with navigation:=true.
```

`robot.launch.py navigation:=true` on its own needs the map server next to it, as for AMCL.

**Teleop while Nav2 runs.** The teleop window overrides Nav2 through twist_mux, and the
collision monitor checks its commands too; while Nav2 runs, the window drives at 0.3 m/s at most
(its manual mode). Cancel a goal (Ctrl-C on `send_goal`) before you drive by hand for longer
than a few seconds: [Driving with teleop](#driving-with-teleop) says why.

### The navigation view (`nav.rviz`)

With `navigation:=true`, RViz opens `rviz/nav.rviz`: fixed frame `map`, the whole hall from
above. Like the other views it runs in `/robot1`, so a relative topic such as `plan` is
`/robot1/plan`.

| Display | Topic | What it shows |
|---|---|---|
| Map | `/map` | The saved map, from the map server |
| Planning keepout mask | `/keepout_global_filter_mask` | Where the planner may not put the robot's centre: purple where lethal (each keep-out zone grown 0.65 m), then the ramp out to 0.95 m, cyan at the core's edge (99), then red fading to blue (98 down to 1). Faint (alpha 0.3) |
| Speed mask | `/speed_filter_mask` | The speed zones grown by their braking margins: 30 (0.3 m/s, 0.80 m) blue-violet, 50 (0.5 m/s, 0.70 m) purple. Faint |
| Controller keepout mask | `/keepout_local_filter_mask` | The keep-out zones grown 0.10 m, which the controller checks the footprint against. Off at start: it lies under the planning mask's purple core |
| Global costmap | `global_costmap/costmap` | What the planner plans on: the map's walls and what the three scans see, each with its inflation. Faint (alpha 0.3) |
| Local costmap | `local_costmap/costmap` | What the controller checks the path ahead against: what the three scans see and its inflation, in a 4 x 4 m window that moves with the robot |
| Path | `plan` | The planner's path to the goal (blue) |
| Footprint | `local_costmap/published_footprint` | The outline grown by its 0.04 m padding, as the local costmap uses it (white) |
| Safety field | `velocity_fields` | The collision monitor's field for the last command it checked (orange). It grows and shrinks with the speed band: `rotate`, `slow`, `aisle`, `fast`, ... ([warehouse_description README](../warehouse_description/README.md#the-safety-fields-safety_fields)) |
| Collision points | `collision_monitor/collision_points_marker` | The points of the three scans that the monitor checks against the field |
| LaserScan (scan) | `scan` | The lidar puck's scan, 0.34 m above the floor (red) |
| LaserScan (scan_corner_fl), (scan_corner_rr) | `scan_corner_fl`, `scan_corner_rr` | The corner lidars' scans, 0.17 m above the floor (blue front-left, magenta rear-right): what passes under the puck's plane, such as the low post of `safety_scenarios coverage` |
| ParticleCloud | `particle_cloud` | AMCL's particles |
| RobotModel | `robot_description` | The robot |

Each display subscribes with a QoS its publisher can serve (`ros2 topic info -v`, measured on
2026-11-16). The map and both costmaps are reliable and transient local, so RViz gets them
whenever it starts. The scans and the particles are best effort: a reliable display would receive
nothing from them. The path, the footprint, the field and the points are reliable. The field is
sent when the collision monitor starts and with each command after that, so it changes only
while the robot is given commands.

The tools in the toolbar:

- **2D Pose Estimate** (`initialpose`): click where the robot really is and drag for its
  heading, to put AMCL there.
- **2D Goal Pose** (`goal_pose`): click the goal on the map and drag for the heading.
  `bt_navigator` listens on `/robot1/goal_pose` and drives there.
- **Publish Point** (`clicked_point`): click a point to publish it;
  `ros2 topic echo /robot1/clicked_point` prints its coordinates, for example to pick a goal.
- **Measure**: click two points; RViz shows the distance between them.

The tools' topics are relative, so they reach this robot's AMCL and `bt_navigator`.
`sim.launch.py` also remaps `/goal_pose` and `/clicked_point` into the namespace, next to `/tf`
and `/tf_static`, as `nav2_bringup`'s `rviz_launch.py` does for a namespaced RViz: a tool reset
to its absolute default topic still reaches this robot.

The **Navigation 2** panel (Nav2's own) shows whether Nav2 and AMCL are active and how a goal
is going. Its buttons cancel the goal in progress, pause and resume Nav2, or reset it (which
stops every server until "Startup"). It runs inside RViz, in `/robot1`, and Nav2's source
(`nav2_panel.cpp`) gives it the managers' names relative, so it asks this robot's
`/robot1/lifecycle_manager_navigation` and `/robot1/lifecycle_manager_localization`. That has
not been seen yet: RViz needs a screen, and stage S2b was checked without one. Check it once
with a window: with Nav2 up, the panel should show both as active.

The three masks (stage S6b) come from the filter servers in the system scope, so their topics
are absolute, and they are latched like the map: RViz draws them whenever it starts. The colour
scheme is `costmap`, which leaves value 0 (no zone) transparent. Stage S7 added the two corner
lidars' scans.

Checked without a window on 2026-11-16 (RViz itself does not start without a display: its GL
renderer needs one). The launch starts RViz as
`rviz2 -d .../nav.rviz --ros-args -r __ns:=/robot1 ... -r /tf:=tf -r /tf_static:=tf_static -r /goal_pose:=goal_pose -r /clicked_point:=clicked_point`.
Every topic a display of `nav.rviz` reads exists, with the display's message type: `/map`, and
the others under `/robot1`. One `geometry_msgs/msg/PoseStamped` on `/robot1/goal_pose`, which is
what "2D Goal Pose" sends, drove the robot to (8.2, 1.5): the goal ended `SUCCEEDED`, in three
runs 0.060-0.074 m and 0.067-0.095 rad from it by ground truth.

## Driving with teleop

Two ways to drive the robot by keyboard: the teleop window of this package, which drives while
you hold a key and stops the moment you let go, and `teleop_twist_keyboard` in a terminal, for
when there is no desktop. Both send their commands to `twist_mux`, not to the base directly.

### How commands reach the base (`twist_mux`)

`robot.launch.py` starts `twist_mux` in the robot's namespace for every hardware (plan P3-D13,
P3-D14). It takes commands from two inputs and forwards those of the input with the higher
priority that has sent within its timeout (`config/twist_mux.yaml`):

| Input | Topic | Priority | Timeout | Who sends |
|---|---|---|---|---|
| `teleop` | `cmd_vel_teleop` | 100 | 0.5 s | the teleop window, `teleop_twist_keyboard` (remapped, below), `drive_route --cmd-topic cmd_vel_teleop`, `safety_scenarios` |
| `navigation` | `cmd_vel_smoothed` | 10 | 0.5 s | Nav2's velocity smoother, with `navigation:=true` only |

Without navigation the mux's output drives the base. With navigation it goes to Nav2's collision
monitor, which checks every command against the safety fields before the base gets it:

```text
navigation:=false   cmd_vel_teleop ─> twist_mux ─ cmd_vel ────────────────────────────> diff_drive_controller
navigation:=true    cmd_vel_teleop ───┐
                    cmd_vel_smoothed ─┴> twist_mux ─ cmd_vel_mux ─> collision_monitor ─ cmd_vel ─> diff_drive_controller
```

- **Teleop wins at once**, with its first command: its priority is higher. twist_mux forwards
  each message unchanged, its stamp too, so the base still judges a command's age by the stamp
  teleop gave it.
- **Nav2 drives on half a second after teleop's last command**, teleop's timeout: long enough
  that Nav2 never slips in between two teleop commands (20 Hz), nor among the three zero
  commands the window sends when you let go.
- **twist_mux sends nothing while both inputs are silent.** When nobody sends, the base's own
  0.15 s `cmd_vel_timeout` brakes the robot, as before, counted from the last command's stamp.
  One exception: the commands of Nav2's velocity smoother while it ramps to zero carry stamps up
  to about 1 s ahead of the clock, so if that ramp is cut off, the base keeps its last command
  for up to about 1.25 s
  ([warehouse_navigation](../warehouse_navigation/README.md#from-a-goal-to-the-wheels)).
- **Cancel a goal before you drive by hand for longer than a few seconds.** While teleop holds
  the robot, Nav2's controller keeps trying, and its progress checker fails the goal once the
  robot has not come 0.5 m closer in 10 s. That is expected. A short override, such as stopping
  the robot for a moment, leaves the goal running, and Nav2 drives on.
- **With Nav2, teleop does nothing while the collision monitor is inactive:** during Nav2's
  start-up (until `ros2 lifecycle get` shows `/robot1/collision_monitor: active [3]`) and after a
  bond reset, when the lifecycle manager takes every Nav2 server down and up again. The monitor
  drops every command it receives while it is not active, teleop's as well as Nav2's (Nav2
  1.3.13's `collision_monitor_node.cpp`). To drive then, bypass the mux and the monitor:

  ```bash
  ros2 run warehouse_bringup teleop_window --ros-args -r cmd_vel_teleop:=cmd_vel
  ```

  The window then publishes on `/robot1/cmd_vel`, straight to the base: no safety field checks
  these commands, and with a goal running they fight the collision monitor's. Its top line says
  so. Use it only to get the robot out of a corner, then restart the window without the remap.

Read the chain back from the running system with check H8 of the
[`warehouse_navigation` README](../warehouse_navigation/README.md#checking-nav2-by-hand). Without
navigation, `ros2 topic info -v /robot1/cmd_vel` lists one publisher, `twist_mux`.

### The teleop window

With the simulation running, in a second terminal set up like the first (the same workspace
sourced, the same `ROS_DOMAIN_ID`):

```bash
ros2 run warehouse_bringup teleop_window
```

It drives robot1, the robot `sim.launch.py` starts by default, in Gazebo or with
`hardware:=mock`. For another robot, give its namespace:

```bash
ros2 run warehouse_bringup teleop_window --ros-args -r __ns:=/robot2
```

A small window opens. Click it, then hold keys to drive:

| Key | What it does |
|---|---|
| ↑ or W, ↓ or S | Drive forward, backward |
| ← or A, → or D | Turn left (counter-clockwise), turn right. The same while driving backward: ← always turns the robot's nose to the left |
| Two keys together | They combine: ↑ and ← drive a curve to the left |
| Space | Stop, even while a key is still held |
| Q, Z | Driving speed up, down by 0.1 m/s |
| E, C | Turning speed up, down by 0.1 rad/s |

The window shows these keys, both speeds, the highest speeds the keys send right now, and the
command it is sending. **The line at its top says whether the keys drive**, in colour:

| Line | Meaning | The keys |
|---|---|---|
| Green: "Ready: the robot listens on /robot1/cmd_vel_teleop. Manual mode ..." | twist_mux listens, and the clock is chosen. The line says whether the manual mode is on (below) and which clock stamps the commands | drive |
| Amber | Looking at the ROS graph: the first 2 s, and once the robot appears, until the graph has stopped changing for 3 s (at most 10 s), so the clock and the manual mode are decided before the first command; or waiting for the first `/clock` message | send nothing yet |
| Red: "Nothing listens on /robot1/cmd_vel_teleop" | No twist_mux on that topic. The simulation is not running, it runs with another `ROS_DOMAIN_ID` (the line shows the window's), or the robot is in another namespace. A robot it finds in another namespace is named, with the `-r __ns:=` to use | send nothing |
| Red: "Sim time, but nothing publishes /clock" | The simulation has stopped, or `use_sim_time:=true` was given for `hardware:=mock` | send nothing |

The terminal shows the same: the topic and its QoS at the start, the clock once it is chosen,
and every change to green or red, or of the manual mode.

**The manual mode** (plan Q2 (b)). While Nav2 runs, the window drives in its manual mode: forward
and backward at most `manual_mode_speed`, 0.3 m/s, whatever driving speed Q has set. 0.3 m/s is
the lowest cap of the warehouse's speed zones, so manual driving keeps every zone's limit;
commercial AMRs are driven by hand the same way, at reduced speed with their safety fields on.
The turning speed is not capped. The window knows that Nav2 runs when Nav2's collision monitor
exists in its namespace: a node named `collision_monitor`, or that node's `get_state` service,
which discovery reports earlier. It looks five times a second, so the mode follows Nav2 as it
comes and goes. The top line says which mode is on:

- `Manual mode: Nav2's collision monitor runs in /robot1, so the keys drive at most 0.30 m/s, forward and backward.`
- `Manual mode off: no collision monitor in /robot1, so the keys drive up to 1.20 m/s forward and 0.30 m/s backward.`

The speed Q sets stays as it is: only the commands are capped, so the speed comes back once Nav2
stops.

**Backwards at most 0.3 m/s** (`max_reverse_speed`), with or without Nav2: the base cannot
reverse faster (`controllers.yaml`), and the collision monitor's `reverse` field covers commands
down to -0.3 m/s; a faster reverse command would select the large `catch_all` field instead
(plan §3.4). Before stage S5 the window reversed as fast as it drove forward, and the base
clamped it.

**Why it looks until the graph stops changing.** DDS discovery tells a new node about the rest
of the system over a few seconds, and not always in the same order. With Nav2 running, a new
node saw the collision monitor and `/clock`'s publisher within 0.1-0.6 s in three tries, but in
another after 2.2 s and 3 s, and the graph went quiet for up to 2.4 s before its last change
(stage S5). A window that decided after a fixed 2 s once turned green in the manual mode's "off"
state, 0.2 s before it saw the collision monitor, and took Gazebo for mock hardware: for one
second it stamped its commands with wall time, which the base never sees as old. So once the
robot listens, the window waits until the numbers of nodes, topics and services have stayed the
same for 3 s, at most 10 s, and decides then. That verdict holds while the robot listens, so a
command-line tool started later does not hold the keys back.

**The namespace.** The window's node starts in `/robot1`, so the relative topic `cmd_vel_teleop`
becomes `/robot1/cmd_vel_teleop`. `--ros-args -r __ns:=/robot2` replaces that namespace (ROS
applies the remap over the one the code gives), and `-r __ns:=/` gives none: `/cmd_vel_teleop`.

**The QoS.** The window publishes reliable, volatile, keep last 1: the command velocity profile
of the ROS 2 engineering skill. Only the newest command is kept, because a queued old command is
worse than a lost one. It logs this at the start, because `ros2 topic info -v` cannot show the
depth (it prints `History (Depth): UNKNOWN`).

**The clock.** The controller judges a command's age from its header stamp, on its own clock:
sim time in Gazebo, wall time with `hardware:=mock`. A stamp from the other clock either never
gets old (wall time in Gazebo: the controller never brakes by itself, plan R1) or is always too
old (sim time with mock hardware: every command is ignored). twist_mux passes the stamp on
unchanged. So the window chooses its clock from what it finds, five times a second:

- As soon as `/clock` has a publisher (Gazebo is running): sim time, and it stays on sim time.
- Once the robot has listened for 2 s, the window's view of the ROS graph has stopped changing
  and nothing publishes `/clock`: wall time (mock hardware). If `/clock` appears later after
  all, it switches to sim time.
- Until one of these holds, the line is amber and the keys send nothing.
- `-p use_sim_time:=true` sets sim time from the start. `-p use_sim_time:=false` changes
  nothing: false is ROS's default, so the window cannot tell it from not given, and with Gazebo
  running it still switches to sim time, the clock the controller there needs.

No `stamped` parameter: the window always publishes `TwistStamped`.

**If the keys do nothing:**

1. Click the window. Keys go to the window that has the focus; at the bottom it says "Click
   this window to drive" while it does not have the focus.
2. Read the line at the top: it names the topic the window publishes on, and what is missing.
3. Start the window from a terminal set up like the simulation's: the same workspace sourced
   and the same `ROS_DOMAIN_ID`. Nodes in different domains never see each other.
4. Hold ↑ and watch the Command line. It follows the keys whenever they reach the window, even
   with no robot ("not sent: see the line at the top"). If it changes, the keys arrive and the
   line at the top says why the robot does not move; if it does not, the window does not get
   the keys (step 1).
5. With `navigation:=true`, the line is green and the Command line follows the keys, but the
   robot stands: is Nav2's collision monitor active (`ros2 lifecycle get
   /robot1/collision_monitor`)? While it is not, nothing reaches the base; drive with the
   bypass above.

What it does, once the line is green:

1. **A key press drives at once.** The window publishes the command from inside the key event,
   then repeats it 20 times a second while the key is held, so `cmd_vel_timeout` (0.15 s) never
   runs out while you drive. The desktop's auto-repeat (a held key repeats after 500 ms, then
   every 30 ms) changes nothing: Qt marks those events (`isAutoRepeat()`) and the window
   ignores them.
2. **Letting go stops the robot at once.** When the last key is released, the window publishes a
   zero command from inside the release event, two more 50 and 100 ms later, then nothing. More
   than one, because twist_mux and the controller subscribe best effort, so a lost message is
   not resent. Publishing nothing afterwards hands the robot back: twist_mux lets Nav2's
   commands through again half a second after the last zero command.
3. **Losing the keyboard stops the robot too** (a dead-man switch). Clicking another window,
   closing the window or Ctrl-C in its terminal publishes one zero command. The window does not
   see the release of a key that was down at that moment, so it forgets the key: press it again
   to drive on.

**Why it feels direct.** A terminal receives characters, not keys, so teleop_twist_keyboard
never learns that you released a key. It publishes one command per key event and leaves the
stopping to `cmd_vel_timeout`, and a held key stops the robot for 0.2-0.3 s before the desktop's
auto-repeat starts. A window receives a press and a release event for every key. Measured in
headless Gazebo on 2026-11-06 at teleop_twist_keyboard's speeds (0.5 m/s, 1.0 rad/s), the real
window driven offscreen by synthetic key events, ground truth, 3 runs each, when both published
on `cmd_vel` directly (before twist_mux; the mux passed each command on within the 1 ms that a
recording in sim time can tell apart, measured on 2026-11-29):

| | Teleop window | teleop_twist_keyboard |
|---|---|---|
| Key released to the first zero command | under 2 ms | none: it sends nothing on release |
| Key released to standing still | 0.34 s | 0.49 s (from the last key event) |
| Motion after the release, driving / turning | 8.3 cm / 9.7° | 16.0 cm / 18.2° |
| A held key | drives on without a stop | stops for 0.2-0.3 s after the press |
| A short tap, driving / turning | 0.6 cm / 1.7° (held 0.1 s) | 1.4 cm / 3.9° (one key event) |

What remains after a release is braking: `diff_drive_controller` slows the robot at its
deceleration limits (1.5 m/s² and 3 rad/s², `controllers.yaml`). That takes speed ÷ deceleration
seconds and covers speed² ÷ (2 × deceleration).

**The default speeds, 0.3 m/s and 0.6 rad/s,** are chosen for precise driving: at both, braking
takes 0.2 s (0.3 ÷ 1.5 and 0.6 ÷ 3.0). Measured: the robot stands still 0.21 s after a release,
3.1 cm or 3.5° further on, against 0.34 s and 8.3 cm or 9.7° at 0.5 m/s and 1.0 rad/s. A tap
moves it less, because it never reaches full speed: 0.7 cm or 1.7° for a 0.1 s tap, 0.2 cm or
0.4° for 0.05 s. Without Nav2, raise the speeds with Q and E to cross the warehouse; its speed
zones are a guide (0.5 m/s in the pick aisles, 0.3 m/s at the packing area and the staff
crossing, in `warehouse_layout/config/layout.yaml`). With Nav2 the manual mode keeps 0.3 m/s.

Parameters, given with `-p name:=value` at the start. The window reads them once, so
`ros2 param set` refuses them.

| Parameter | Default | Meaning |
|---|---|---|
| `linear_speed` | `0.3` | Driving speed at the start, m/s |
| `angular_speed` | `0.6` | Turning speed at the start, rad/s |
| `max_linear_speed` | `1.2` | Highest driving speed Q sets, m/s (the controller's forward limit) |
| `max_angular_speed` | `2.0` | Highest turning speed E sets, rad/s (the controller's limit) |
| `max_reverse_speed` | `0.3` | Highest backward speed the keys send, whatever the driving speed, m/s (the controller's reverse limit) |
| `manual_mode_speed` | `0.3` | Highest speed, forward and backward, while Nav2's collision monitor runs in the namespace (the manual mode), m/s (the lowest speed zone's cap) |
| `publish_rate` | `20.0` | Commands per second while a key is held; at least 10, the rule in `controllers.yaml` |
| `frame_id` | `base_footprint` | `header.frame_id` of the commands |

Write a decimal point (`linear_speed:=1.0`, not `1`): ROS refuses an integer for a
floating-point parameter.

How the code is split, so that each part can be read and run on its own: `hold_to_drive.py` decides
which command to send and when, within the reverse and manual-mode caps, and `connection.py`
which clock to use, whether the manual mode is on and what the line at the top says, both with
no Qt and no ROS; `teleop_window.py` turns Qt events into calls to them, looks at the ROS graph,
and publishes what they return. The window runs in the main thread, as Qt requires; the ROS
callbacks (the graph check, the `/clock` subscription behind sim time, the parameter services)
run in a second thread. The window applies the manual mode's cap before each command, and the
node caps once more as it publishes, in case the mode changed in between.

The window needs a desktop; over SSH, use teleop_twist_keyboard.

**Measured in stage S5** (2026-11-29, headless Gazebo, 1 ms; the real window offscreen, driven by
synthesized key events; `ros2 topic echo /robot1/cmd_vel_teleop` and ground truth alongside):

| | With Nav2 (`navigation:=true`) | Without Nav2 (`localization:=amcl`) |
|---|---|---|
| The top line | `Manual mode: Nav2's collision monitor runs in /robot1, ...` | `Manual mode off: no collision monitor in /robot1, ...` |
| Green after the window started | 3.9 s and 6.0 s (two starts), sim time chosen at once | 5.6 s, sim time chosen at once |
| ↑ held at the window's top speed, 1.20 m/s | 0.30 m/s sent; the robot drove at 0.30 m/s | 1.20 m/s sent; the robot reached 0.80 m/s in the 1 s hold (0.8 m/s²) |
| ↓ held at 1.20 m/s | -0.30 m/s sent; the robot reversed at 0.30 m/s | -0.30 m/s sent; the robot reversed at 0.30 m/s |

With `-r cmd_vel_teleop:=cmd_vel` (no Nav2) the window published on `/robot1/cmd_vel`, 11
commands of -0.30 m/s for a 0.5 s hold of ↓ and then three zero commands, and its top line
ended with "These commands go straight to the base: twist_mux and the collision monitor do not
see them." The plan's "See it": during `ros2 run warehouse_ops navigate --to pick_4_07`, with
Nav2 driving, the window held ↑ for 2 s at its default speed. The robot drove at 0.300 m/s by
ground truth, none of Nav2's commands reached the base meanwhile, and Nav2's reached it again
0.55 s after the window's last zero command, 0.70 s after the key was released; the goal
succeeded after 29.5 s.

### teleop_twist_keyboard (in a terminal)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r __ns:=/robot1 \
  -r cmd_vel:=cmd_vel_teleop -p stamped:=true -p use_sim_time:=true
```

- `-r __ns:=/robot1` puts teleop in the robot's namespace, and `-r cmd_vel:=cmd_vel_teleop`
  sends its commands to twist_mux's teleop input, `/robot1/cmd_vel_teleop`, so they override
  Nav2 and, with navigation, pass the collision monitor. Without the second remap it publishes on
  `/robot1/cmd_vel`, straight to the base: the same bypass as the window's above.
- `stamped:=true`: Jazzy's `diff_drive_controller` 4.42 accepts only `TwistStamped`, and
  twist_mux here only takes stamped commands too (`use_stamped`).
- `use_sim_time:=true` (Gazebo only; leave it out for `hardware:=mock`): the controller computes
  the age of a command from its header stamp and brakes once the newest command is older than
  `cmd_vel_timeout` (0.15 s). A wall-clock stamp is decades ahead of sim time, never looks old,
  and the robot keeps driving after you release the key (plan R1).
- It has no manual mode and no reverse cap. While Nav2 runs, start it with `-p speed:=0.3`, so
  it drives at the manual mode's 0.3 m/s (its default is 0.5 m/s), and do not raise it.

**What the collision monitor makes of it** (stage S8a). While Nav2 runs, its commands pass the
collision monitor, which picks a stop field by the command
([warehouse_navigation README](../warehouse_navigation/README.md#the-safety-fields)).
`ros2 run warehouse_description safety_fields` prints the field each key selects:

| Keys | `-p speed:=0.3` | Its defaults, speed 0.5 and turn 1.0 |
|---|---|---|
| `i`, `u`, `o` (forward) | `slow` | `aisle` |
| `j`, `l` (turn in place) | `rotate` | `rotate` |
| `,`, `.`, `m` (backward) | `reverse` | `catch_all`: the base reverses at its 0.3 m/s, but the field's sides, 0.88 m out, stop the robot in a 1.6 m pick aisle |

- `q` raises speed and turn by 10 % per press, `w` only speed, `e` only turn, with no limit; `z`,
  `x` and `c` lower them by 10 %. One press of `q` or `e` makes `u` and `o` turn at 1.1 rad/s
  while driving, which selects `catch_all`, the field that stops the robot in a pick aisle.
- However often you press them, every command still selects a band: `catch_all` takes every
  command that no smaller band takes, with no upper bound (since the goal-end stage,
  2026-12-06). The base clamps the command to its 1.2 m/s and 2.0 rad/s, and `catch_all`'s
  field, 1.19 m ahead and 0.88 m to each side, is sized for those. Before, `catch_all` ended at
  1.25 m/s and 2.05 rad/s: after the 8th press of `e` or `q` (turn 2.14 rad/s), or the 15th of
  `w` from 0.3 m/s (the 10th from 0.5 m/s, 1.30 m/s), a key's command selected no band. The
  monitor then kept the field of the command before, such as `rotate`'s 0.485 m round the robot,
  where 1.2 m/s needs 1.18 m ahead, and warned `Velocity is not covered by any of the velocity
  polygons` every 2 s.

So, while Nav2 runs, keep `-p speed:=0.3`, do not press `q`, `w` or `e`, and use the teleop
window when you can: it caps speed itself. Faster commands are covered now, but `catch_all`'s
field stops the robot in a pick aisle, and on open floor the robot then drives at up to 1.2 m/s.
The project's own teleop is the window.

It reads characters from the terminal, so it needs no desktop, but it never sees a key release:
it publishes one command per key event and nothing when you let go, so each command drives the
robot for 0.15 s before it brakes. Measured in Gazebo on 2026-11-06, at its 0.5 m/s and
1.0 rad/s:

- **Tap** a key for a small move: `j` turns the robot about 4°, `i` moves it about 1.4 cm, and
  it stands still within about 0.3 s of the key press.
- **Hold** a key to drive. After you release it, the robot stands still about 0.5 s later:
  0.15 s until the timeout, then 0.33 s of braking from full teleop speed. A held key starts
  with a short stop (see [below](#things-that-look-wrong-but-are-not)).

Both ways, the controller's hard limits (1.2 m/s forward, 0.3 m/s reverse, 2 rad/s) apply
whatever teleop asks for. The window never asks for more than 0.3 m/s backward;
teleop_twist_keyboard can, and the robot then reverses at 0.3 m/s.

## Checking the robot by hand

```bash
ros2 control list_controllers -c /robot1/controller_manager    # three controllers, all active
ros2 topic info -v /robot1/cmd_vel     # TwistStamped; diff_drive_controller subscribes, best effort;
                                       # twist_mux publishes (with navigation: collision_monitor, docking_server)
ros2 topic info -v /robot1/cmd_vel_teleop   # twist_mux subscribes; the teleop window publishes while open
ros2 topic info -v /robot1/tf          # publishers: robot_state_publisher and ekf_filter_node
ros2 topic echo /robot1/odom/wheel --field child_frame_id      # base_footprint, no prefix
ros2 topic hz /robot1/scan             # 10 Hz (when Gazebo runs at real time)
ros2 topic hz /robot1/scan_corner_fl   # 10 Hz too, and scan_corner_rr
# TF tools listen on /tf, so remap them to the robot's tree:
ros2 run tf2_tools view_frames --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
ros2 run rqt_tf_tree rqt_tf_tree --ros-args -r /tf:=/robot1/tf -r /tf_static:=/robot1/tf_static
```

## Things that look wrong but are not

- `diff_drive_controller` logs `Velocity command timed out. Braking.` once per second whenever
  no command is arriving, including at rest. That is `cmd_vel_timeout` at work.
- Without navigation, `ros2 topic info /robot1/cmd_vel_smoothed` shows one subscription and no
  publisher: twist_mux subscribes to its Nav2 input in every mode, and only Nav2's velocity
  smoother would publish there.
- With navigation, holding a key in the teleop window does nothing for the first seconds after
  the launch: Nav2's collision monitor is not active yet and drops every command (see
  [How commands reach the base](#how-commands-reach-the-base-twist_mux)).
- A held teleop_twist_keyboard key moves the robot a little, stops it for 0.2-0.3 s, then drives
  on smoothly. The desktop repeats a held key only after a delay (GNOME: 500 ms, then every
  30 ms), teleop sends nothing in that gap, and `cmd_vel_timeout` (0.15 s) brakes the robot until
  the repeats arrive. Taps are not affected, and the teleop window does not have this stop.
- In Gazebo, the teleop window's Python process uses about half a CPU core while it sends
  nothing: 0.4-0.6 cores measured on this laptop, the same as teleop_twist_keyboard side by
  side. Both are Python nodes on sim time, and Gazebo publishes `/clock` 1000 times a second
  (one message per 1 ms physics step; `docs/research/PC_ASSESSMENT.md`). With
  `hardware:=mock` the window stays on wall time and does not subscribe to `/clock`.
- `ros2 param set` on the teleop window fails with `Trying to set a read-only parameter`: it
  reads its parameters once, at the start. Give them with `-p` instead.
- `ros2 topic info /tf` shows one publisher, `diff_drive_controller`, which never sends anything:
  the controller always creates its `/tf` publisher and only `enable_odom_tf: false` keeps it
  quiet. The controller manager runs inside Gazebo (or, for mock hardware, outside the `/tf`
  remaps, which it would otherwise pass on to every controller), so that publisher stays on the
  global `/tf`.
- `Could not enable FIFO RT scheduling policy` from the controller manager: a normal desktop
  user may not use real-time scheduling. Simulation does not need it.
- With `localization:=amcl`, AMCL logs `Failed to transform initial pose in time (Lookup would
  require extrapolation into the future ...)` once for each initial pose (at the start, from
  RViz's "2D Pose Estimate", from `drive_route --initial-pose-offset`). The pose is a few
  milliseconds newer than the EKF's latest transform, so AMCL adds no motion since then; the robot
  stands still, so that is right.
- At some Ctrl-Cs, not at every one, launch logs `[ERROR] [launch]: Caught exception in launch
  (see debug for traceback): Cannot shutdown a ROS adapter that is not running`. Every process
  still stops.
- Now and then Gazebo ignores the SIGINT and launch escalates (`failed to terminate '5' seconds
  after receiving 'SIGINT', escalating to 'SIGTERM'`, then `'SIGKILL'`): the upstream shutdown
  hang described in the warehouse_gazebo README. Launch still stops everything.
- `ros2 lifecycle get` right after a launch may answer `Node not found`: discovery has not
  finished. Run it again a second later.
- With `navigation:=true`, a Ctrl-C ends with launch escalating `nav2_container` to SIGTERM (or
  SIGKILL) and reporting exit code -11 (a segmentation fault) or -9: the container does not finish
  its own shutdown. Every process still stops, 6-11 s after the Ctrl-C.
  `warehouse_navigation`'s README lists this and Nav2's other harmless messages
  ([Things that look wrong but are not](../warehouse_navigation/README.md#things-that-look-wrong-but-are-not)).

## Prerequisites

`rosdep install --from-paths src --ignore-src -y` installs everything this package names,
including the tools above (`teleop_twist_keyboard`, `rqt_tf_tree`, `tf2_tools`, `ros2controlcli`)
and `python_qt_binding` (Qt for Python, part of ROS desktop) for the teleop window.
