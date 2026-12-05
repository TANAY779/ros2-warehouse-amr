# Phase 3a report: Nav2 navigation

- **Milestone:** M1 Core AMR (Phases 1-6; Phase 3a is the first of the two parts of Phase 3)
- **Dates:** 2026-11-12 (plan) to 2026-12-06 (review and tag)
- **Branch / tag:** committed straight to `main`, one commit per checked stage
  ([ADR-008](../decisions/ADR-008-develop-on-main-without-automated-tests.md)), from d70bd1a to
  49a3e4f, then this report's commit and the review's fixes (stage 3a-close, 2026-12-06); tag
  `phase-3a` on the commit that closed the review
- **Result:** Nav2 drives the robot to goal poses and to named locations of the warehouse, with
  one Nav2 per robot in one process. In the acceptance runs it reached all 50 goals of a frozen
  goal set, three runs in a row; the command the base held was never older than 0.092 s (the
  base brakes at 0.15 s), and Gazebo kept real time. Teleop takes the robot from Nav2 through
  `twist_mux` and gives it back: the robot stood 0.70 s after the first teleop command, and Nav2
  drove on 0.54 s after the last. The physics step stays at 1 ms, because 2 and 5 ms broke the
  odometry. Every Phase 3a acceptance criterion was measured and met; the demo is
  [docs/media/phase-03a-navigation.gif](../media/phase-03a-navigation.gif).

This report is written for someone who has read the [Phase 2 report](phase-02-warehouse-world.md)
and knows the robot, TF, QoS, lifecycle nodes, AMCL and bags from there. It explains what
Phase 3a built, why each piece exists, what went wrong on the way, and how to try every piece
yourself. Paths are relative to the repository root unless they start with `~/warehouse_ws`.
"The plan" is [docs/PROJECT_PLAN.md](../PROJECT_PLAN.md). "The Phase 3 plan" is the detailed
working plan Phase 3 is built from (not in the repository). Its stage names (S0 to S5, then
3a-runs, 3a-docs and 3a-close), decision IDs (P3-D1 to P3-D38), risk IDs (R3-1 to R3-28) and the
owner's questions (Q1-Q6) appear in code comments and READMEs; this report explains the ones that
matter where they come up. The design decisions are recorded in
[ADR-009](../decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md).

The commands in [Try it yourself](#try-it-yourself) were run on 2026-11-29 on the development
laptop, in a clean shell like `wh_shell` (its own ROS domain), with Gazebo headless and
`rviz:=false` added to every launch. Not run: the windowed parts (RViz's tools and Nav2's panel,
Gazebo's window, the keys of the teleop window, which was only started offscreen), `xdg-open`,
and `rosdep install`, which needs `sudo` (every package was already installed).

> **Words you will meet** (full list in the [Glossary](#glossary))
>
> - **Nav2:** ROS 2's navigation stack: a set of servers that plan a path, follow it and recover
>   when something goes wrong.
> - **server (in Nav2):** a lifecycle node that offers one job as a ROS action, for example "follow
>   this path".
> - **costmap:** a grid over the map in which every cell has a cost, from free to "the robot would
>   hit something here".
> - **behaviour tree:** a tree of small steps (plan, follow, recover) that Nav2 runs for each goal.
> - **component:** a node built as a library and loaded into a running process, a **container**.
> - **collision monitor:** the last node before the base; it stops the robot when the lidar sees
>   something inside a field round it.
> - **held command age:** how old the newest velocity command is just before the next one
>   replaces it; the base brakes when it passes 0.15 s.
> - **twist_mux:** a node that picks one of several velocity command streams by priority.
> - **frozen goal set:** 50 goal poses, drawn once and committed, so that every run drives the
>   same goals.
> - **RTF** (real-time factor): simulated seconds per wall-clock second; 1.0 is real time.

## Contents

- [TL;DR](#tldr)
- [What was built](#what-was-built)
- [Concepts](#concepts)
  1. [Nav2: servers, plugins and a behaviour tree](#1-nav2-servers-plugins-and-a-behaviour-tree)
  2. [Lifecycle managers and bonds, on the wall clock](#2-lifecycle-managers-and-bonds-on-the-wall-clock)
  3. [One process per robot, and the route of the parameters](#3-one-process-per-robot-and-the-route-of-the-parameters)
  4. [Topic names in a namespace](#4-topic-names-in-a-namespace)
  5. [Reading the running system back](#5-reading-the-running-system-back)
  6. [Costmaps: layers, voxels and inflation](#6-costmaps-layers-voxels-and-inflation)
  7. [Smac 2D: planning on the grid](#7-smac-2d-planning-on-the-grid)
  8. [Rotation Shim and Regulated Pure Pursuit](#8-rotation-shim-and-regulated-pure-pursuit)
  9. [The velocity smoother and the command age the base holds](#9-the-velocity-smoother-and-the-command-age-the-base-holds)
  10. [The collision monitor and its speed bands](#10-the-collision-monitor-and-its-speed-bands)
  11. [One path for every command: twist_mux and the manual mode](#11-one-path-for-every-command-twist_mux-and-the-manual-mode)
  12. [Actions and nav2_simple_commander](#12-actions-and-nav2_simple_commander)
  13. [Benchmarking: a frozen goal set, a bag and repeated runs](#13-benchmarking-a-frozen-goal-set-a-bag-and-repeated-runs)
  14. [The physics step, /clock and the controllers' clock](#14-the-physics-step-clock-and-the-controllers-clock)
- [What happened](#what-happened)
- [Measured results](#measured-results)
- [Try it yourself](#try-it-yourself)
- [Pitfalls and lessons](#pitfalls-and-lessons)
- [Glossary](#glossary)
- [Further reading](#further-reading)
- [What comes next](#what-comes-next)

## TL;DR

Phase 3a made the robot drive itself, and measured how well it does:

- **Nav2 per robot, in one process.** `navigation:=true` starts AMCL and Nav2's ten servers in
  one container in `/robot1`. Smac 2D plans, the Rotation Shim turns the robot in place and
  Regulated Pure Pursuit follows the path at up to 1.0 m/s, forward only. All 14 lifecycle nodes
  are active 12-19 s after the launch, and a goal 8.3 m away is reached in under 10 s.
- **One path for every command.** Nav2's commands and teleop's both go through `twist_mux` and
  then the collision monitor, so the safety fields check both. Teleop wins at once; Nav2 drives
  on half a second after teleop's last command. While Nav2 runs, the teleop window drives at
  0.3 m/s at most (its manual mode).
- **Named locations.** `ros2 run warehouse_ops navigate --to pick_2_03` sends the robot to any
  of the 43 drivable poses of the location registry.
- **Measured, not tested.** `measure_load` (what a run costs the laptop), a frozen goal set with
  `nav_benchmark` and `evaluate_navigation` (drive it, record it, judge it from the bag),
  `safety_scenarios` (a teleop override), `safety_fields` (how big each safety field must be)
  and the checks by hand H1-H8 (read the running system back with standard `ros2` commands).
- **Accepted** in three runs of all 50 goals: 50 of 50 each, the held command age at most
  0.092 s, no base timeout while moving, an RTF of 0.998-1.000.
- **The physics step stays at 1 ms.** At 2 and 5 ms the controllers' update stamps land a
  physics step off more often, the wheel speed reads high, and the EKF's odometry fails.

The most important lesson: **the running system is the truth, not the file.** The costmaps
would have run on their defaults without a word, a remap in a packaged launch file did nothing
inside a namespace, two subscriptions were best effort where reliable was expected, and the
collision monitor judged the robot by the speed it was told, not by the speed it had. Each was
found by reading the running system back or by measuring a whole run.

## What was built

| Piece | Files | Purpose |
|---|---|---|
| Nav2 configuration | `warehouse_navigation/config/nav2_params.yaml` | The ten servers and both costmaps, with the reason for every changed value |
| Behaviour trees | `warehouse_navigation/behavior_trees/{navigate_to_pose,navigate_through_poses}.xml` | Nav2's two default trees without the back-up recovery, so Nav2 never reverses |
| Nav2 launch | `warehouse_navigation/launch/navigation.launch.py`, `launch/localization.launch.py` (`container:=`) | One container per robot with AMCL and the Nav2 servers; the parameter route |
| Bring-up | `warehouse_bringup/launch/{sim,robot}.launch.py` | `navigation:=true`, `params_file:=`, `gz_gui:=false`, `physics_step:=`; `twist_mux` in every mode |
| Command arbitration | `warehouse_bringup/config/twist_mux.yaml` | Teleop (priority 100) over Nav2 (priority 10), 0.5 s timeouts |
| Teleop window | `warehouse_bringup/warehouse_bringup/{teleop_window,hold_to_drive,connection}.py` | Publishes on `cmd_vel_teleop`; reverse capped at 0.3 m/s; the manual mode while Nav2 runs |
| Navigation view | `warehouse_bringup/rviz/nav.rviz` | The map, both costmaps, the path, the footprint and the active safety field |
| Physics step and window | `warehouse_gazebo/launch/gazebo.launch.py` | `physics_step:=0.001\|0.002\|0.005` (a copy of the world), `gz_gui:=false` |
| Safety-field derivation | `warehouse_description/warehouse_description/{robot_config,safety_fields}.py`, `config/robot.yaml` (`safety:`) | `ros2 run warehouse_description safety_fields`: what each field must cover |
| Operator command line | `warehouse_ops/warehouse_ops/{navigate,locations}.py` (a new package) | `ros2 run warehouse_ops navigate --to LOCATION` |
| Measuring tools | `warehouse_system_tests/warehouse_system_tests/{measure_load,goal_set,nav_benchmark,navigation_eval,safety_scenarios,zones}.py` | The load sampler, the frozen goal set, the benchmark, its evaluator, the teleop override case |
| Older tools, extended | `route_driver.py` (`--cmd-topic`), `localization_eval.py` (`--odometry`), `map_timelapse.py` (`--nav`) | Drive through twist_mux; odometry against ground truth; a navigation bag as a GIF |
| The goal set | `warehouse_system_tests/config/goal_sets/warehouse_50.yaml` | 50 goal poses, drawn once with seed 1, committed |
| Decision | `docs/decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md` | Why Nav2 is brought up and judged this way |
| Demo | `docs/media/phase-03a-navigation.gif` | A named-location run with a teleop override (0.09 MB) |

Each package README explains its files in detail. The `warehouse_navigation` README holds the
checks by hand, H1-H8.

## Concepts

### 1. Nav2: servers, plugins and a behaviour tree

**What it is.** Nav2 is not one program but a set of *servers*. Each server is a lifecycle node
that offers one job as a ROS *action* (a goal, feedback while it runs, a result, and a way to
cancel it; [concept 12](#12-actions-and-nav2_simple_commander)). The planner server plans a path;
the controller server follows a path; the behavior server runs recoveries such as a turn in
place. Each server loads its algorithm as a *plugin*, a library named in the parameter file
(`plugin: "nav2_smac_planner::SmacPlanner2D"`), so the algorithm can change without changing
the server. The *BT navigator* ties them together: for each goal it runs a *behaviour tree*, a
tree of small steps read from an XML file. Nav2's default tree says, roughly: plan a path to the
goal, replan once a second, follow the newest path; if planning or following fails, clear the
costmaps, turn, wait, and try again.

**How it works here.** `nav2_bringup`'s `navigation_launch.py` always starts ten servers, so all
ten run, configured in `warehouse_navigation/config/nav2_params.yaml`:

| Server | Its job here |
|---|---|
| `bt_navigator` | Runs a tree per goal; serves `navigate_to_pose` and `navigate_through_poses` |
| `planner_server` | Smac 2D on the global costmap ([concept 7](#7-smac-2d-planning-on-the-grid)) |
| `controller_server` | The Rotation Shim and Regulated Pure Pursuit on the local costmap, at 20 Hz ([concept 8](#8-rotation-shim-and-regulated-pure-pursuit)) |
| `behavior_server` | Two recoveries: a turn in place (`spin`) and a `wait` |
| `velocity_smoother` | Holds the commands to the operating limits ([concept 9](#9-the-velocity-smoother-and-the-command-age-the-base-holds)) |
| `collision_monitor` | The last check before the base ([concept 10](#10-the-collision-monitor-and-its-speed-bands)) |
| `smoother_server`, `waypoint_follower`, `route_server`, `docking_server` | Started whether used or not, with small sections so that they configure. Docking is Phase 5's |

The trees in `behavior_trees/` are copies of Nav2's two default trees with one line removed: the
`BackUp` recovery, which drives the robot 0.30 m backwards. When planning or following fails, the
recoveries take turns: clear both costmaps, turn 90° in place, wait 5 s. After 6 failed rounds
the goal fails. The copies were used from the very first launch (P3-D34): a tree step whose
server is missing makes the tree fail as soon as the navigator loads it, so the stock tree would
have needed the back-up behaviour loaded, and with it Nav2 could reverse.

Measured in headless Gazebo (stages S2a and S2b): all 14 lifecycle nodes (the map server, AMCL,
the ten servers, two costmaps) were active 12.0-19.3 s after the launch; a goal 8.3 m from the
spawn was reached in 9.6 s and 9.7 s, and ground truth then lay 0.065-0.070 m from it.

**Why industry does it.** Separate servers can be tuned, restarted or replaced one at a time, and
plugins let a fleet use another planner without new code. A behaviour tree makes the recovery
logic something you can read and edit, not a state machine buried in C++. Phase 4's task
executor reuses Nav2's own tree nodes for the same reason.

### 2. Lifecycle managers and bonds, on the wall clock

**What it is.** [Phase 2, concept 7](phase-02-warehouse-world.md#7-lifecycle-nodes-launch-events-or-a-lifecycle-manager)
introduced lifecycle nodes and Nav2's lifecycle manager, which configures and activates its nodes
and then watches each through a *bond*: both sides send heartbeats, and if one stops for
`bond_timeout` (4 s), the manager brings every node it manages down and starts them again once
they answer. New in Phase 3a: **bonds run on the wall clock**, not on sim time.

**How it works here.** Three managers run: `lifecycle_manager_map` (the map server, system
scope), and inside the container `lifecycle_manager_localization` (AMCL) and
`lifecycle_manager_navigation` (the ten servers). A slow simulation does not break a bond: the
heartbeats are timed on the wall clock, and the nodes keep sending them however slowly sim time
runs. Anything that stops the heartbeats for 4 s does: a suspend, a stall of the laptop, or, as
happened once, a network switch. On 2026-11-17 the laptop's Wi-Fi switched networks during a
run; 4 s later the navigation manager reported no heartbeat from the collision monitor, shut Nav2
down, and the goal in progress aborted ([problem 9](#9-runs-disturbed-from-outside-and-the-run-rules)).

**Why industry does it.** A crashed server is noticed within seconds, not when a robot drives
without a planner. The price on a laptop: anything that freezes the machine resets Nav2, so the
run rules keep it awake and its network steady.

### 3. One process per robot, and the route of the parameters

**What it is.** A *component* is a node built as a shared library. A *container* is a process
that loads components while it runs. Nodes in one process share its memory and its DDS
participant (the process's connection to the middleware), so they cost less than one process
each. `component_container_isolated` gives each component its own executor thread, so a slow
component cannot hold up another one's callbacks.

**How it works here.** `navigation.launch.py` starts one container per robot,
`/robot1/nav2_container`, and loads 13 nodes into it: AMCL, the ten servers and two lifecycle
managers. That is one DDS participant instead of thirteen, and a slow planner cannot delay a
bond heartbeat of another server (ROS 2 skill, `lifecycle-components.md` §6).

The parameters need care. `nav2_params.yaml` uses Nav2's own style: plain node keys
(`controller_server:`) and the placeholder `<robot_namespace>`. Before any node starts, the
launch processes the file:

1. `<robot_namespace>` becomes `/robot1`.
2. The footprint (the outline in `warehouse_description`'s `robot.yaml`) and the paths of the
   two trees are written in by their full parameter paths, so nobody copies the outline by hand.
3. This file goes to `navigation_launch.py`, which hands each server its section. A second copy,
   already wrapped under `robot1:`, goes on the container's own command line, with the `/tf`
   remaps.

Step 3's second copy is the one that is easy to miss. The two costmaps and the TF listeners are
not loaded by launch: the controller and planner servers create them inside the process, and
such nodes see only the process's own command line. Without that copy both costmaps would run on
their built-in defaults, and nothing at start-up would say so. Check H2 reads them back
([concept 5](#5-reading-the-running-system-back)).

AMCL joins the container only with navigation. `localization:=amcl` on its own still starts it
as plain nodes, the way Phase 2 measured it (P3-D27).

Measured: the container used 0.89 cores on the first recorded goal, and 1.03-1.16 cores in the
benchmark runs at 1 ms.

**Why industry does it.** Composition saves CPU, memory and discovery traffic, and Nav2's own
bringup composes by default. One process per robot also makes a robot one unit: Phase 9 starts
three.

### 4. Topic names in a namespace

**What it is.** A relative name (`scan`) resolves in the node's namespace (`/robot1/scan`). An
absolute name (`/map`) never moves. A node created inside a server has a namespace of its own:
the local costmap is `/robot1/local_costmap/local_costmap`, so a relative topic read by a costmap
layer resolves to `/robot1/local_costmap/scan`, where nothing publishes. A remap rule matches
names too: a rule whose "from" is absolute (`/cmd_vel_out:=...`) matches only that absolute name.

**How it works here.** Three kinds of topics, each written its own way in `nav2_params.yaml`:

- Server-level topics are relative: `odom` for the EKF's `/robot1/odom`, `scan` for the
  collision monitor.
- Topics read inside costmap layers are written `<robot_namespace>/scan`, which the launch turns
  into the absolute `/robot1/scan`.
- Shared topics are absolute: `/map`.

The remap rule mattered for `twist_mux`: its packaged launch file remaps the absolute
`/cmd_vel_out`, but inside `/robot1` the node's output is `/robot1/cmd_vel_out`, which that rule
never matches ([problem 5](#5-a-remap-that-did-nothing-inside-a-namespace)). Check H4 lists the
subscribers of `/robot1/scan` (AMCL, both costmaps, the collision monitor) and confirms that none
of the absolute names of Nav2's sample file (`/scan`, `/odom`, `/speed_limit`, `/robot1/map`,
`/local_costmap/published_footprint`) exists.

**Why industry does it.** Phase 9 runs three robots by adding namespaces. A topic that leaves
its namespace connects one robot's costmap to another robot's lidar, without an error.

### 5. Reading the running system back

**What it is.** ROS 2 ignores a parameter that matches no node or no declared name, without a
warning. Nav2 does not warn about a key it does not know, and a section that misses its node
leaves the node on its defaults. A file can look right while the running node uses something
else. So the checks read the values back from the running nodes, with standard commands:
`ros2 lifecycle get`, `ros2 param get`, `ros2 topic info -v`.

**How it works here.** The `warehouse_navigation` README's
[Checking Nav2 by hand](../../src/warehouse_navigation/README.md#checking-nav2-by-hand) lists
eight checks, each with its exact commands and the output it must print:

| Check | Reads back |
|---|---|
| H1 | Every lifecycle node `active [3]`: 14 lines |
| H2 | Both costmaps' footprint and padding, and `base_footprint` in every server |
| H3 | `enable_stamped_cmd_vel` in the five velocity servers; one message type per command topic |
| H4 | The topic map: who reads `/robot1/scan` and `/map`; no topic outside the namespace |
| H5 | Limits and rates: the smoother, the controller, the behavior server, inflation, the monitor |
| H6 | The trees in use, and that neither names `BackUp` |
| H7 | The costmaps' and the monitor's sources |
| H8 | The velocity chain: every publisher and subscription with its QoS; twist_mux's inputs |

A full pass is about 85 `ros2` commands. They run with the robot standing and with no RViz or
recorder, because every `ros2` command joins DDS as a new participant (which can pause the wheel
odometry for a moment, [Phase 2 problem 6](phase-02-warehouse-world.md#6-another-simulation-and-every-command-line-tool-paused-the-wheel-odometry)),
and RViz and recorders add endpoints that H3, H4 and H8 count.

Here is what a silent default looks like. A copy of the parameter file whose local costmap
misspells `footprint_padding` starts without a single warning, and H2 then reads back
`0.009999999776482582` for that costmap: Nav2's built-in 0.01, stored as a 32-bit float. The other
costmap reads `0.04` ([exercise 4](#exercise-4-a-silent-default)).

There is no checker tool. The owner chose this (Q4 (c)), in line with
[ADR-008](../decisions/ADR-008-develop-on-main-without-automated-tests.md): a change is checked
by running the system. The price: a check that nobody runs catches nothing, so each stage names
the checks it ran.

**Why industry does it.** Commissioning a robot means reading back what the controller actually
runs, not what the configuration file says: the same habit as Phase 2's `ros2 param get`, made
into a list.

### 6. Costmaps: layers, voxels and inflation

**What it is.** A costmap is a grid laid over the map, one byte per cell. 254 means an obstacle
(*lethal*); 253 means "the robot's centre here puts its body into an obstacle" (*inscribed*);
lower values mean "close to an obstacle, better not"; 0 is free. The grid is built from
*layers*, one after the other: a static layer copies the saved map, an obstacle or voxel layer
marks what the sensors see and clears what they see through, and an inflation layer spreads cost
outward from every obstacle. The inflation cost falls with the distance d from the nearest
obstacle:

```text
cost(d) = 252 · exp(−k · (d − r_inscribed))   for r_inscribed < d < inflation_radius
```

with k the `cost_scaling_factor` and r_inscribed the radius of the largest circle that fits in
the padded footprint; beyond `inflation_radius` the cost is 0.

**How it works here.**

- **The global costmap** (the planner's): the saved map, the scan and inflation, in the `map`
  frame, cells of 0.05 m, updated once a second.
- **The local costmap** (the controller's): the scan and inflation in a 4 x 4 m window that moves
  with the robot, in the `odom` frame, updated 10 times a second. 4 m leaves room for the
  controller's longest lookahead (1.2 m) plus the footprint.
- **A voxel layer, not a 2D obstacle layer.** Each cell keeps a column of 16 voxels of 5 cm
  (0 to 0.8 m). A ray clears only the voxels it passes through. Phase 3b adds two low lidars; a
  2D layer would let the puck's higher rays erase the low obstacles those lidars mark.
  `inf_is_valid: true` lets a ray with no return (Gazebo sends `inf`) clear along its way.
- **Inflation** with a radius of 0.70 m and a scaling factor of 3.0 (Nav2's default is 10). The
  cost is then about 149 at the padded corner radius (0.46 m) and 0 beyond 0.70 m, so the
  centreline of a 1.6 m pick aisle, 0.80 m from each shelf face, costs nothing (the comments of
  `nav2_params.yaml`). The radius came first and the factor second, the tuning order of the ROS 2
  skill (`navigation.md` §3).

**Why industry does it.** A costmap turns sensors and maps into one picture a planner can search.
Inflation is the dial between "keep away from shelves" and "fit through the aisle".

### 7. Smac 2D: planning on the grid

**What it is.** Smac 2D is A* search on the costmap's cells: it expands the cheapest cells first
until it reaches the goal, where each step costs its length plus a share of the cell's cost
(`cost_travel_multiplier`). It plans for a point: the robot's centre may cross any cell below
253, which is right for a robot that turns in place and fits its circle. Smac's Hybrid-A* plans
curves for cars that cannot turn on the spot; its State Lattice is for odd shapes in tight
spaces.

**How it works here.** `cost_travel_multiplier: 2.0` (default 1.0) makes the planner avoid
inflated cells harder, so paths run along the aisle centres. `allow_unknown: false`: the map is
complete, so the planner never plans through cells nobody has seen. `tolerance: 0.125`: a path
may end that close to a goal it cannot reach exactly. The tree replans once a second, so a new
obstacle in the scan changes the path within about a second. A pose inside the shelves
(`navigate --pose 4.15 5.0 0`) has no free cell within 0.125 m: every plan fails, the recoveries
run, and after 22-23 s the goal ends with error 208, `NO_VALID_PATH`
([exercise 2](#exercise-2-named-locations)).

**Why industry does it.** On a warehouse-sized grid (611 x 403 cells here) grid search is fast
and predictable: the same map gives the same path. Robots that cannot turn in place need the
other planners.

### 8. Rotation Shim and Regulated Pure Pursuit

**What it is.** *Pure pursuit* follows a path by aiming at a point on it a little way ahead, the
*carrot*, at the *lookahead distance*, and driving the arc that reaches it. As the robot moves, the
carrot moves on, and the robot curves along the path. *Regulated* pure pursuit (RPP) also lowers
the speed: in tight curves, close to obstacles (it reads the cost under the robot in the local
costmap), and over the last stretch before the goal. Before it drives an arc, it checks the
padded footprint along it against the local costmap and stops instead of driving into an
obstacle. The *Rotation Shim* sits in front of RPP: when the path points far away from the
robot's heading, it turns the robot in place first, and at the goal it turns to the goal's
heading. Then it hands over to RPP.

**How it works here** (`controller_server` in `nav2_params.yaml`, 20 Hz):

- **The shim** turns in place when the path points more than 45° away, at 1.0 rad/s at most,
  and owns the final turn to the goal's heading. RPP's own turning in place is off: one owner per
  motion.
- **RPP** drives at up to 1.0 m/s, forward only. Its lookahead is the speed times 1.2 s, kept
  between 0.4 and 1.2 m. It slows down over the last 0.6 m before the goal, to 0.05 m/s at the
  least, and checks for collisions up to 1.0 s ahead.
- **Slower near shelves**, since the stall fix (problem 1): in a curve of radius R below 2.5 m it
  drives at 1.0 m/s × R / 2.5 (but not below 0.25 m/s), so every curve tighter than 1.25 m at
  0.5 m/s or less; within 0.7 m of an obstacle at most 0.5 m/s.
- **The goal checker** counts a goal reached within 0.10 m and 0.10 rad by AMCL's estimate
  (Nav2's default is 0.25 m and 0.25 rad): pick poses face the shelves for the cameras of
  Phase 7, and AMCL keeps within about 0.10 m. **The progress checker** fails a goal when the
  robot has moved less than 0.5 m in 10 s.

Measured: at 1 ms, goals 1-20 of the frozen set took 22.3 s each on average (stage S4). In the
acceptance runs ground truth put the robot 0.054-0.057 m from its goals on average, at most
0.139-0.169 m: the goal checker judges AMCL's estimate, and AMCL's own error adds to the 0.10 m.

**Why industry does it.** RPP was written for service and industrial robots in aisles: it is
simple, predictable and cheap. MPPI, Nav2's other main controller, plans by sampling many
trajectories at every step, which costs more CPU than three robots on this laptop can spare
(plan D6). The comparison of the two was an optional part of stage S4 and was not run.

### 9. The velocity smoother and the command age the base holds

**What it is.** `diff_drive_controller` checks at each of its 100 Hz updates how old its newest
command is, from the command's stamp, and brakes when it is older than `cmd_vel_timeout`, 0.15 s
(Phase 1 set this up so that a robot whose sender dies stops on its own). So the age that matters
is not the age on arrival, but the age just before the next command replaces it: the **held
command age**, receive(i+1) − stamp(i). Every sender must send often and stamp with sim time.

The *velocity smoother* sits between the controller and the base and limits speed and
acceleration. By default it stamps each output with the stamp of its last input. The controller
and the smoother both run at 20 Hz but not in step, so now and then the smoother sends the same
old stamp twice, and the held age creeps towards the timeout: the robot brakes and drives on
(Nav2 issue 5857, stop-start motion on Jazzy).

**How it works here.**

- **Fresh stamps while the controller sends:** `stamp_smoothed_velocity_with_smoothing_time:
  true`. The smoother stamps each output with its input's stamp plus the time since that input,
  which is the time it sends it.
- **Everything at 20 Hz:** the controller, the smoother, and the behavior server's recoveries
  (its default, 10 Hz, alone puts the held age at the 0.15 s timeout).
- **Limits** below the base's hard limits: 1.0 m/s and 1.0 rad/s; +0.5 and -1.0 m/s²; 2.5 rad/s².
  The lowest speed is 0: Nav2 never reverses.
- **`velocity_timeout: 0.2`**: if the controller stops sending, the smoother keeps its last
  command for 0.2 s (Nav2's default is 1.0 s), then ramps it to zero at 1.0 m/s², for up to
  1 s. After a cancelled goal that command is a zero, so the ramp starts at once. The ramp's
  stamps are not all fresh: from the second step after the 0.2 s on, Nav2 1.3.13 stamps each
  command with the previous step's time plus the whole time since the controller's last command,
  up to about 1 s ahead of the clock, and the base accepts a stamp from the future. The collision
  monitor still checks every command of the ramp. But during the ramp the base's timeout is no
  backstop: if twist_mux or the monitor stopped forwarding then (a bond reset, the container
  exiting), the base would keep the last ramp command, a falling speed, for up to about 1.25 s
  instead of 0.15 s, about 0.3 m further at worst. Worked out from Nav2's source, not measured.
  The setting stays: without it the stop-start driving comes back.
- **Open loop.** The smoother ramps from its own last output (`feedback: OPEN_LOOP`), not from
  the measured speed. When something else holds the robot still, the smoother's command does not
  drop. That matters in [problem 1](#1-the-collision-monitor-held-the-robot-at-aisle-mouths).
- The collision monitor copies each command's header and passes it on, after waiting for the
  odometry transform: its delay was 20 ms at the median and 31-45 ms at most.

Measured: the held command age was at most 0.071 s on the first recorded goal (stage S2a). In
every benchmark run at 1 ms under the performance power profile its 99.9th percentile was
0.081-0.082 s and its maximum 0.081-0.093 s; the two largest came in runs with bursts of load
from other programs. Under the power-saver profile it reached 0.474 s
([problem 9](#9-runs-disturbed-from-outside-and-the-run-rules)).

**Why industry does it.** A command timeout is the base's dead-man switch: if the computer above
it dies, the robot stops by itself. Stamped commands let the base judge age by its own clock, so
a command delayed in a queue cannot drive the robot late.

### 10. The collision monitor and its speed bands

**What it is.** Nav2's collision monitor is the last node before the base. It keeps a *field*, a
polygon round the robot, and when at least 4 scan points (`min_points`) fall inside the active
field, it sends zero instead of the command (STOP). With a `velocity_polygon` the field depends
on the command: one field per *band* of commanded speed v and turn rate ω, and the monitor uses
the first band whose ranges contain the command it receives. After it has sent zeros for 1.0 s
(`stop_pub_timeout`) it sends nothing at all, and the base's own timeout keeps the robot
standing. A scan older than 0.5 s (`source_timeout`) stops the robot too, as an "invalid source".
It checks only what arrives on its input, and only while it is active.

**How it works here.** Six bands, tried in this order (`velocity_fields` in `nav2_params.yaml`):

| # | Band | v [m/s] | ω [rad/s] | Field (from `base_footprint`) |
|---|---|---|---|---|
| 1 | `rotate` | -0.05 … 0.05 | -2.05 … 2.05 | a 24-sided polygon round a 0.48 m circle |
| 2 | `reverse` | -0.30 … -0.05 | -1.0 … 1.0 | 0.43 m ahead, 0.55 m behind, 0.42 m to each side |
| 3 | `slow` | 0.05 … 0.30 | -1.0 … 1.0 | 0.55 m ahead, 0.43 m behind, 0.42 m to each side |
| 4 | `aisle` | 0.30 … 0.50 | -1.0 … 1.0 | 0.65 m ahead, 0.37 m behind, 0.45 m to each side |
| 5 | `fast` | 0.50 … 1.00 | -1.0 … 1.0 | 1.00 m ahead, 0.37 m behind, 0.55 m to each side |
| 6 | `catch_all` | -1.25 … 1.25 | -2.05 … 2.05 | 1.19 m ahead, 0.56 m behind, 0.88 m to each side |

Each rectangle holds the outline swept from the moment an obstacle appears until the robot
stands: the command holds for a reaction time of 0.25 s, then the base brakes at 1.5 m/s², plus
5 cm. `ros2 run warehouse_description safety_fields` prints that need next to each polygon
([exercise 5](#exercise-5-the-safety-fields)): `fast`, for example, needs 0.997 m ahead and
0.549 m to each side, and its polygon reaches 1.000 m and 0.550 m. Nav2's commands use bands 1
and 3-5; `reverse` and `catch_all` are for teleop. The fields belong to Phase 3b, which judges
them with test bodies in Gazebo (stages S8a and S8b); Phase 3a runs them as configured.

The property that mattered most in Phase 3a: **the monitor picks the field by the command it
receives, not by the speed the robot has** ([problem 1](#1-the-collision-monitor-held-the-robot-at-aisle-mouths)).

**Why industry does it.** Safety laser scanners on industrial AMRs switch between field sets by
speed in the same way, so that a slow robot can come close to shelves and a fast one stops early.
Here it is a software check in a simulation, not a certified safety function.

### 11. One path for every command: twist_mux and the manual mode

**What it is.** `twist_mux` takes velocity commands from several inputs, each a topic with a
priority and a timeout. It forwards every message of the input with the highest priority that
has sent within its timeout, unchanged (its stamp too), and drops the others. When every input
is silent, it sends nothing.

**How it works here** (`warehouse_bringup/config/twist_mux.yaml`, started by `robot.launch.py`
in every mode):

```text
navigation:=false   cmd_vel_teleop ─> twist_mux ─ cmd_vel ────────────────────────────> diff_drive_controller
navigation:=true    cmd_vel_teleop ───┐ priority 100
                    cmd_vel_smoothed ─┴> twist_mux ─ cmd_vel_mux ─> collision_monitor ─ cmd_vel ─> diff_drive_controller
                      priority 10
```

- **Teleop wins at once** with its first command, and the collision monitor checks it as it
  checks Nav2's.
- **Nav2 drives on half a second after teleop's last command**, teleop's timeout. That is long
  enough that Nav2 never slips in between two teleop commands (20 Hz), nor among the three zero
  commands the teleop window sends when a key is released.
- **The manual mode.** While a collision monitor exists in its namespace, the teleop window
  drives forward and backward at 0.3 m/s at most, the lowest cap of the warehouse's speed zones
  (the owner's answer Q2 (b)). It never reverses faster than 0.3 m/s, the base's limit, so a
  teleop reverse selects the `reverse` field.
- **While the monitor is inactive** (during Nav2's start-up, after a bond reset) it drops every
  command, so teleop through the mux does nothing then. The bypass
  `--ros-args -r cmd_vel_teleop:=cmd_vel` drives the base directly, unchecked.
- **A long override fails the goal:** while teleop holds the robot, the progress checker fails
  the goal after 10 s without 0.5 m of progress. Cancel the goal before driving by hand for
  longer.

Measured (stages S5 and 3a-runs): during a goal, 2 s of teleop zero commands, started at
0.96 m/s, stopped the robot 0.72 s and 0.70 s after the first one (limit 0.8 s); none of Nav2's
commands reached the base meanwhile; Nav2's first command reached it 0.53 s and 0.54 s after the
last one (limit 0.7 s); the goal succeeded. The limits follow from the chain: braking at
1.5 m/s² from 1.0 m/s, the base is below 0.05 m/s after 0.63 s, plus the way of the first zero
command to the base; Nav2 comes back after the 0.5 s timeout plus up to one smoother period
(50 ms) and the monitor's wait. Set to its top speed, 1.20 m/s, the teleop window sent 0.30 m/s
with Nav2 and 1.20 m/s without, and -0.30 m/s backward both ways. twist_mux passed on every one of
Nav2's commands within 1 ms for 99 % of them (2 ms at most), and costs about 0.07 cores.

**Why industry does it.** Commercial AMRs are driven by hand in a reduced-speed mode with their
safety fields on, and every source of motion passes the same safety check. Arbitration by
priority and timeout is the standard way to let a person take over from autonomy.

### 12. Actions and nav2_simple_commander

**What it is.** A ROS 2 *action* is a long task with four parts: a goal, feedback while it
runs, a result at the end, and a way to cancel it. Nav2's `NavigateToPose` takes a pose, reports
the distance left and the recoveries so far, and ends with a result that carries an error code.
`nav2_simple_commander`'s `BasicNavigator` wraps Nav2's actions for Python scripts.

**How it works here.** `ros2 run warehouse_ops navigate` (stage S3a) sends the robot to named
locations of the location registry (`--to pick_2_03`) or to poses (`--pose X Y YAW`), one
`NavigateToPose` goal each, in order; `--through` sends one `NavigateThroughPoses` goal and
`--waypoints` one `FollowWaypoints` goal. It prints a feedback line a second and each result with
Nav2's error code and its name: 105 `FAILED_TO_MAKE_PROGRESS` (the progress checker), 205
`START_OCCUPIED` (the robot's centre on a lethal cell), 208 `NO_VALID_PATH`. Exit codes: 0
succeeded, 1 failed, 2 usage, 130 Ctrl-C. Three details:

- **Its own checks first.** Before the first goal it checks, for up to 60 s, that AMCL is active
  and has published `amcl_pose`, that `bt_navigator` is active and that the action answers. Only
  then does it call `BasicNavigator.waitUntilNav2Active(localizer='robot_localization')`
  ([problem 7](#7-the-localizer-trap)).
- **Ctrl-C cancels first.** rclpy's own signal handlers are off. The first Ctrl-C sends the
  cancel and waits until Nav2 confirms it; a second one leaves at once.
- **The wall clock.** The tool does not use sim time: its goals carry no time, and a Python node
  on sim time reads `/clock` 1000 times a second (`drive_route` spends about 0.4 of a core on it).

Measured (stage S3a, two runs): a Ctrl-C at 1.0 m/s ended the goal `CANCELED` 77 ms and 146 ms
after the signal, the robot stood (below 0.05 m/s) 1.09 s and 1.18 s after it, and the tool
exited with 130; nothing was published on `initialpose` in 19 runs; the tool used 0.19-0.27 of a
core.

**Why industry does it.** Actions are how ROS 2 runs a task that takes time, reports progress
and can be stopped. Phase 4's behaviour tree sends the same `NavigateToPose` goals.

### 13. Benchmarking: a frozen goal set, a bag and repeated runs

**What it is.** To learn whether a change helps, drive the same goals before and after it, record
everything, judge from the recording, and repeat, because a single run can be lucky. Keep some
goals back for the final judgement, so that a configuration tuned on some goals is tested on
others.

**How it works here** (stage S3b; the `warehouse_system_tests` README has every detail):

- **`goal_set`** drew the frozen goal set once, with seed 1, from the layout and the committed
  map: 50 goal poses from 120 candidates. Each goal has a free 0.556 m circle (the robot can turn
  in place there), lies at least 0.95 m from every keep-out zone (outside the margins Phase 3b
  draws round the zones), is reachable from the spawn, and lies at least 3 m from the goal before
  it. The goals come from the layout and the map, never from the masks, so Phase 3b's masks cannot
  change the set. The file is committed, and two runs of `goal_set` write the same bytes.
- **Who drives which goals.** S3b drove goals 1-10; the stall fix, S4 and S5 goals 1-20; the
  acceptance runs all 50. Goals 21-50 were first driven in the acceptance runs, and nothing was
  changed because of them.
- **`nav_benchmark`** sends the goals one after the other, each with a timeout of 60 s plus 4 s
  per metre of straight distance. It starts `ros2 bag record` after Nav2 is active (so it gets
  `tf_static`), in sim time, without `/clock` (1000 messages a second) and without scans, and runs
  `measure_load` alongside. A run without scans grows the bag by about 9 MB a minute.
- **`evaluate_navigation`** cuts the bag into goal windows by the action's status messages, which
  the bag records, and judges six checks: goals reached (at least 96 % of those requested, that
  is 48 of 50, in a run that completed: a goal never sent counts as failed), held command age
  (99.9 % under 0.12 s, never over 0.15 s), no base timeout while moving, RTF at least 0.95, and
  the run rules. It also measures each **hold**: time in which the collision
  monitor stopped a moving command, with where the robot stood and which band the command
  selected.
- **The repeat rule.** One drive's largest AMCL error varies by about 37 mm between drives of the
  same configuration, so every comparison uses three runs per condition.

**Why industry does it.** A frozen, seeded experiment can be repeated by anyone, and a verdict
computed from a recording can be checked again later. Holding goals back is the same idea as a
test set in machine learning.

### 14. The physics step, /clock and the controllers' clock

**What it is.** Gazebo moves the world forward in fixed steps, 1 ms in our worlds, and publishes
`/clock` after every step. Every node on sim time receives each of those 1000 messages a second:
an idle C++ node pays about 0.045 of a core for that, a Python node about 0.27
([PC assessment](../research/PC_ASSESSMENT.md) §5.4). A larger step means fewer steps and fewer
clock messages. The step must divide the 10 ms period of the controller manager and the IMU, so
only 1, 2 and 5 ms are compared.

A second clock matters too. The controller manager runs inside Gazebo, every 10 ms of physics,
but it stamps each update with its ROS clock, which follows `/clock`. That stamp can land one
physics step early or late. `diff_drive_controller` computes the wheel speed as the wheels'
travel in one update (always 10 ms of physics) divided by the stamp interval, so a short interval
reads high by more than a long one reads low.

**How it works here.** `physics_step:=0.002` (or `0.001`, `0.005`) runs one launch with a copy of
the world at that step; any other value stops the launch before Gazebo starts. `measure_load`
reads Gazebo's own statistics (sim time, real time, iterations) through gz-transport, not as a
ROS node, so it pays nothing for `/clock`, and reports the RTF and the step Gazebo really took.
Stage S4 fixed a rule before its runs: adopt the largest step, 5 ms and then 2 ms, at which
odometry, the IMU's noise, AMCL, goals 1-20 and the RTF all still pass, with three drives per
step. Neither passed, so the world keeps 1 ms ([problem 4](#4-a-larger-physics-step-broke-the-odometry-not-the-physics)).

Measured: standing still, every step ran at an RTF of 1.00, and Gazebo cost 1.57, 1.18 and 0.78
cores at 1, 2 and 5 ms under the balanced power profile; under the performance profile, 0.90
cores at 1 ms (stage S1). With Nav2 driving goals 1-20, the whole run cost 2.96, 1.77 and
1.28 cores at 1, 2 and 5 ms (stage S4).

**Why industry does it.** The step is the biggest dial on what a simulation costs, and Phase 9
needs three robots on one laptop. Choosing it by a rule written before the runs keeps the wish
for a cheaper simulation from bending the result.

## What happened

### Timeline

- **2026-11-12, the plan.** Revision 3 of the Phase 3 plan took in the owner's answers: Phase 3
  in two parts, each with its own report, ADR, GIF and tag (Q6 (b)); teleop through `twist_mux`
  in front of the collision monitor, with a manual mode (Q2 (b)); no checker tool (Q4 (c)); the
  physics step measured at 1, 2 and 5 ms (Q5 (a)); the safety fields sized for a 0.25 s reaction
  time; the tote moved to Phase 4 (Q1 (C)).
- **2026-11-13, S0 and S1.** The Phase 2 review's leftovers (six wording fixes, three
  `drive_route` fixes) and the tags `phase-1` and `phase-2`. Then the laptop was measured:
  `measure_load`, Gazebo without its window (`gz_gui:=false`), the physics step as a launch
  argument, and `evaluate_localization --odometry`.
- **2026-11-16, S2a, S2b and S3a.** Nav2 in the robot scope ([problem 10](#10-the-costmaps-would-have-run-on-their-defaults));
  RViz's navigation view, the checks H1-H7 and `safety_fields`; the `navigate` command line
  ([problems 7](#7-the-localizer-trap) and [11](#11-a-second-ctrl-c-killed-the-tool)). S3a found
  the robot standing for 7-41 s at the mouths of pick aisles ([problem 1](#1-the-collision-monitor-held-the-robot-at-aisle-mouths)).
- **2026-11-17, S3b and the stall fix.** The frozen goal set, `nav_benchmark` and
  `evaluate_navigation`. The owner chose to record the stalls as the baseline first; goals 1-10
  then measured them. The owner limited the fix to speed settings, and three runs of goals 1-20
  passed it, after one run that a network switch voided ([problem 9](#9-runs-disturbed-from-outside-and-the-run-rules)).
- **2026-11-28, the stall fix checked again, and S4.** A second check of the fix passed on the
  performance power profile after a first attempt on the power-saver profile was stopped. The
  owner moved the open `drop_pack_1` stall to Phase 3b ([problem 3](#3-two-approaches-still-stall-drop_pack_1-and-goal-10)).
  S4's drives and goals at 1, 2 and 5 ms ran into the night.
- **2026-11-29, S4's decision, S5, 3a-runs and these documents.** The world keeps 1 ms
  ([problem 4](#4-a-larger-physics-step-broke-the-odometry-not-the-physics)). S5 put `twist_mux`
  in front of the collision monitor ([problems 5](#5-a-remap-that-did-nothing-inside-a-namespace),
  [6](#6-best-effort-where-reliable-was-expected) and [8](#8-discovery-is-slow-and-names-come-last)).
  The acceptance runs drove all 50 goals three times (one run void and repeated), the teleop
  override and the checks H1-H8, and made the GIF. Then this report and ADR-009.

### The problems, and what they taught

Each story is told as symptom → cause → fix → lesson.

#### 1. The collision monitor held the robot at aisle mouths

- *Symptom:* in stage S3a the robot stood still for 7-41 s at a time: at the mouths of pick
  aisles as it turned in, and on a diagonal approach to the packing counter. Each stop ended only
  after the progress checker had failed the controller and a recovery had run. One drive from
  `pick_1_01` to `drop_pack_1` failed with 105 `FAILED_TO_MAKE_PROGRESS` after 164.4 s. Stage
  S3b's baseline measured it: all ten goals were reached, but the monitor held the robot for
  62.0 s of 283.4 s (22 %), 9.0 s and 10.2 s at the north mouth of aisle 3 and 41.2 s at the west
  end of the cross aisle. A second run held it for 51.9 s of 270.9 s (19 %), partly at other
  places.
- *Cause:* `evaluate_navigation` showed the same picture in every hold: the robot stood, the
  monitor reported `STOP 'velocity_fields'`, and the smoother kept sending 0.5-0.95 m/s, band
  `fast`. Three things came together:
  1. The monitor picks its field by the command it receives ([concept 10](#10-the-collision-monitor-and-its-speed-bands)).
     The `fast` field reaches 1.0 m ahead and 0.55 m to each side, so in a turn at an aisle mouth
     or close to a row end it covers the shelf, and the robot stops.
  2. Standing there, Regulated Pure Pursuit kept asking for 0.5-0.9 m/s: its curve slow-down
     started only below a 1.0 m radius, and its slow-down near obstacles still allowed 0.9 m/s
     0.54 m from a row end.
  3. The velocity smoother works open loop: it ramps from its own last command, not from the
     robot's speed, so it passed that on.

  The command stayed in band `fast`, the field kept covering the shelf, and the robot stood (after
  1 s the monitor sent nothing, and the base's timeout held it) until the progress checker gave up
  after 10 s.
- *Fix:* the owner decided after S3b (2026-11-17): speed settings only, no safety limit loosened;
  done when three runs of goals 1-20, each from a fresh launch, reach every goal with no hold over
  2 s and pass the six checks. Three values of RPP changed:
  - `regulated_linear_scaling_min_radius` 1.0 → 2.5 m: every curve tighter than 1.25 m is driven at
    0.5 m/s or less;
  - `cost_scaling_dist` 0.6 → 0.7 m and `cost_scaling_gain` 1.0 → 0.5: at most 0.5 m/s within
    0.7 m of an obstacle. RPP sees an obstacle only through the cost under the robot, which is 0
    beyond the inflation radius of 0.70 m.

  In those places the command now stays in band `aisle`, whose field (0.65 m ahead, 0.45 m to the
  sides) stays clear of the shelves. Measured in three runs of goals 1-20: 20 of 20 each, the
  longest hold 0.8, 0.7 and 0.6 s, 6 of 6 checks. Goals 1-10 took 234.7-237.8 s, against 283.4 s
  and 270.9 s before. Goals 11-20, which played no part in choosing the values, held the robot for
  at most 0.4 s at a time. The price: the seven goals that never stalled took 3-4 % longer, because
  curves and the stretches near shelves are driven slower.
- *Lesson:* a safety layer that decides by the command is only as good as the commands it gets.
  Here the commands did not fall when the robot stood. Measure a whole run, hold by hold, before
  changing anything; then tune on some goals and check on others.

#### 2. Closed loop was not the cure

- *Symptom:* the obvious cure for problem 1 was the smoother in closed loop, which ramps from the
  measured speed: a robot held still would then be commanded slowly, in a small band. In one run of
  goals 1-10 it did remove the long holds (none over 0.5 s), but the goals took 329.2 s instead of
  about 235 s: the robot accelerated at only 0.15 m/s², braked at only 0.30 m/s², and overshot
  goals by up to 0.73 m.
- *Cause:* the measured speed lags: it is the EKF's odometry, which the smoother averages over
  another 0.1 s. A ramp that starts from an old speed grows slowly, and a brake that starts from
  an old, higher speed ends late.
- *Fix:* not taken. The smoother stays open loop, and problem 1 was fixed where it started, in the
  speed RPP asks for. Two other tries were not taken either: a 2.0 m curve radius with RPP's
  slow-down for the goal over 1.0 m instead of 0.6 m (291.9 s, and a 20.7 s hold remained), and a
  2.0 m radius with the slow-down near obstacles (holds up to 1.2 s, against one of 0.7 s with
  2.5 m).
- *Lesson:* feedback from a lagging measurement makes a slow, overshooting loop. Fix a cause where
  it starts, not further down the chain.

#### 3. Two approaches still stall: drop_pack_1 and goal 10

- *Symptom:* after the fix, the drive from `pick_1_01` to `drop_pack_1` still stands at the
  packing counter. In three drives the robot reached the drop pose after 55.8 s, 110.0 s and
  57.1 s, but the monitor held it for 39.3 s, 86.3 s and 40.4 s of that, up to 19.4 s at once; a
  fourth drive took 123.1 s, 97.5 s of them held. In stage S5's first run of goals 1-20, goal 10
  held the robot for 10.1 s.
- *Cause:* both are straight approaches at an angle towards a wall. The robot comes in at a
  heading of -0.5 to -0.7 rad towards the counter, and stops in two ways:
  - On the way in, 0.69-1.06 m from the counter face, with the command at 0.32-0.94 m/s. Further
    than 0.7 m from an obstacle RPP sees no cost, so it slows down only for the goal, over its last
    0.6 m, and at this angle the `fast` field reaches 0.99-1.08 m towards the counter.
  - At the goal, 0.09-0.18 m short of it. AMCL put the robot 0.13-0.15 m away (in the third drive),
    more than the goal checker's 0.10 m, so RPP still drove at 0.05-0.13 m/s, band `slow`. At this
    heading the corner of the `slow` rectangle reaches 0.4-3.4 cm past the counter face, and the
    scan put 6-9 points inside it; the monitor stops at 4.

  Goal 10, the tightest goal of the set, next to the south wall, stopped 0.70 m from the goal: just
  outside RPP's 0.6 m slow-down, so the smoother kept 0.50-1.00 m/s, band `fast`.
- *Fix:* none in Phase 3a. Speed settings could remove these holds only by slowing the end of every
  goal (RPP's slow-down over about 1.7-2.0 m instead of 0.6 m, an estimated 4-8 s more per goal).
  The owner decided on 2026-11-28 to settle it in Phase 3b, with the rework of the fields: fields
  that follow the swept outline instead of a rectangle round it (at this heading the `slow` band's
  swept outline with its 5 cm reaches 0.52 m towards the counter, its rectangle 0.66 m), and a
  staging pose that ends side-on as the fallback. In the acceptance runs no hold lasted over 0.6 s,
  goal 10's included.
- *Lesson:* a rectangle round a swept shape is generous at an angle. Report an open problem with its
  numbers and its options, and let the owner choose what to trade.

#### 4. A larger physics step broke the odometry, not the physics

- *Symptom:* stage S4 drove the same routes and goals at 1, 2 and 5 ms. At 5 ms the EKF's odometry
  ran 10.8-13.2 % long on the straights of every drive (limit 1 %), and AMCL converged within 2 m
  in none of the drives, with errors of 0.76-1.27 m. Nav2 still reached 20 of 20 goals by its own
  judgement, but stopped up to 0.315 m from them by ground truth (0.150 m at 1 ms). At 2 ms the
  EKF failed in two of three drives (1.075 % and 1.429 %), and one drive's AMCL error rose again to
  0.111 m. The wheel odometry's own pose, the IMU's noise, the goals and the RTF passed at every
  step.
- *Cause:* the controllers' update stamps ([concept 14](#14-the-physics-step-clock-and-the-controllers-clock)).
  The intervals between them were exactly 10 ms in 90-94 % of the updates at 1 ms, 70-88 % at 2 ms
  and 61-71 % at 5 ms; the others were one physics step short or long. At 5 ms a 5 ms interval
  doubles the reported speed and a 15 ms one takes off a third, so on average the speed reads high:
  by 0.07-0.14 % at 1 ms, 0.33-1.14 % at 2 ms and 10.3-12.5 % at 5 ms, measured against ground
  truth while the robot cruised at 0.5 m/s. The EKF integrates that speed. AMCL is tuned for
  odometry that drifts about 0.03 % (`alpha1`-`alpha4` 0.02) and cannot follow 11 %.
- *Fix:* the rule decided: neither larger step passes, so the world keeps 1 ms. A larger step first
  needs a wheel speed that does not depend on those stamps. Candidates, not tried:
  `diff_drive_controller` with `position_feedback: false` (the speed from the wheels' velocities),
  or the EKF fusing the wheel odometry's pose. What is at stake: with Nav2, 1.28 cores at 5 ms and
  1.77 at 2 ms, against 2.96 at 1 ms. The repeat rule also worked as meant: the first three 5 ms
  drives' largest AMCL errors lay 0.48 m apart, so two more drives were added (at 1 and 2 ms they
  lay 0.017 m and 0.025 m apart).
- *Lesson:* write the decision rule before the runs. When a measurement fails, follow the chain link
  by link: here the fault was in the stamps, not in the physics that was changed.

#### 5. A remap that did nothing inside a namespace

- *Symptom:* none in a run: found while reading `twist_mux`'s installed launch file before stage
  S5. Started with it, `twist_mux` would have published on `/robot1/cmd_vel_out`, where nothing
  listens, and neither teleop nor Nav2 would have moved the robot.
- *Cause:* the file remaps the absolute `/cmd_vel_out`. Inside `/robot1` the node's relative
  output `cmd_vel_out` resolves to `/robot1/cmd_vel_out`, and a rule whose "from" is absolute
  matches only that exact absolute name ([concept 4](#4-topic-names-in-a-namespace)).
- *Fix:* `robot.launch.py` starts `twist_mux` itself, with the relative remap
  `cmd_vel_out:=cmd_vel_mux` with navigation and `cmd_vel_out:=cmd_vel` without. Check H8 reads the
  chain back.
- *Lesson:* a launch file written for a robot without a namespace can break silently inside one.
  Read what it remaps, and check the result with `ros2 topic info -v`.

#### 6. Best effort where reliable was expected

- *Symptom:* check H8 in stage S5 showed the subscriptions of `twist_mux` and
  `diff_drive_controller` as `BEST_EFFORT`. The plan had expected every endpoint of the chain to
  be reliable. Every publisher is.
- *Cause:* both nodes subscribe with the system default QoS (`SystemDefaultsQoS` in their code),
  which Fast DDS, Jazzy's default middleware, makes best effort for a subscription. A reliable
  publisher still connects to a best-effort subscription, and the messages then travel best
  effort: a lost one is not sent again.
- *Fix:* nothing in the code: on one machine a loss is rare, every sender repeats its command
  20 times a second, and the teleop window sends three zero commands when a key is released. The
  `warehouse_navigation` README states what H8 prints. It also corrected an explanation of Phase 2:
  [problem 7 of the Phase 2 report](phase-02-warehouse-world.md#7-the-first-commands-were-ignored)
  said that reliable delivery had sent the first commands again, late. A best-effort subscription
  gets no resends, so that is not what delayed them; the delay was measured, its mechanism is not
  known. The Phase 2 report and the `drive_route` README now say so.
- *Lesson:* QoS is agreed per connection, and a node's default may not be the one you expect. Read
  it from the running system.

#### 7. The localizer trap

- *Symptom:* none in a run: found while reading `nav2_simple_commander`'s source for stage S3a.
- *Cause:* `BasicNavigator.waitUntilNav2Active()` takes `localizer='amcl'` by default. Then, until
  it hears `amcl_pose`, it publishes its own initial pose on `initialpose` once a second: (0, 0, 0)
  in the map frame, unless the script set another one. AMCL takes it, so the estimate of a robot
  standing anywhere else jumps to the origin, and Nav2 plans from a place where the robot is not.
  With robot1 on its spawn pose, the origin, the mistake stays hidden until the robot has driven
  somewhere.
- *Fix:* `navigate` calls it with `localizer='robot_localization'`, which skips both the AMCL check
  and the initial pose, after checking AMCL itself. An echo on `/robot1/initialpose` stayed silent
  through 19 `navigate` runs. `nav_benchmark` and `safety_scenarios` wait the same way.
- *Lesson:* a convenience call can do more than its name says. Read its source before trusting it
  with a robot.

#### 8. Discovery is slow, and names come last

- *Symptom:* in stage S5, `drive_route`'s first check for the collision monitor (it looked for the
  node's name 3 s after its start) missed it, and drove the smoke route on `cmd_vel` next to Nav2.
  The teleop window, which then decided after a fixed 2 s, once turned green with the manual mode
  off, 0.2 s before it saw the monitor, and took Gazebo for mock hardware: for one second it
  stamped its commands with wall time. In stage 3a-runs, `ros2 lifecycle get` printed nothing at
  all whenever it was the first `ros2` command after the run scripts had stopped the daemon.
- *Cause:* DDS discovery tells a new node about the other nodes' endpoints before their names: one
  node listed 2 of the simulation's 39 nodes after 1 s and all of them after 4 s, while the
  monitor's lifecycle service `get_state` was known after 0.5 s. And `ros2 lifecycle get` without
  a daemon starts one, but looks for the nodes itself for only 0.5 s.
- *Fix:* `drive_route` waits (up to 10 s) until the node behind every endpoint on its topic has a
  name, then counts any of three signs of the monitor: its name, its `get_state` service, a
  publisher of that name. The teleop window decides only once its view of the graph has stopped
  changing for 3 s (at most 10 s). The README says to run H1 again when it prints nothing.
- *Lesson:* in DDS, "not seen yet" is not "not there". Wait for the graph to settle before deciding
  anything from it.

#### 9. Runs disturbed from outside, and the run rules

- *Symptom:* runs went wrong without any fault of the robot:
  - **The power profile.** On 2026-11-28 the laptop ran on the power-saver profile. The first
    check run of the stall fix then ran at an RTF of 0.691 (0.148 over its worst 10 s), the held
    command age reached 0.474 s, 184 commands were held over 0.15 s, and the base logged its
    timeout 8 times while moving: 2 of 6 checks. In stage S1, the balanced profile had made
    Gazebo cost 1.57 cores where the performance profile cost 0.90.
  - **The network.** On 2026-11-17 the Wi-Fi switched networks during a run of goals 1-10. 4 s
    later the lifecycle manager reported no heartbeat from the collision monitor for 4 s and shut
    Nav2 down: goal 6 aborted, goals 7-10 were rejected.
  - **Another simulation.** In stage S4, Gazebo stopped twice in the middle of a drive (after
    109 m and after 35.7 m): a check script of another simulation on the laptop ended with
    `pkill -f 'gz sim'`, which stops every Gazebo on the machine. In another drive, other programs
    used up to 8.9 cores for a minute.
  - **Memory.** During the first attempt at the third acceptance run, programs outside the
    simulation (a browser and the editor) took the free memory from 7.5 GB to 1.4 GB in about two
    minutes. Goal 11 ran at about 0.6 times real time, and the run's memory guard stopped the
    launch at 1.36 GB during goal 12.
- *Cause:* the simulation shares the laptop with everything else, and the bonds and the base's
  timeout run on clocks that a stall does not pause.
- *Fix:* the run rules, checked by the run scripts and the tools. Before a run: the performance
  power profile, on mains, browsers closed, no other Gazebo (`pgrep -af "[g]z sim"` prints
  nothing). During it: `systemd-inhibit`, a memory guard that stops the launch below 1.5 GiB, and
  `measure_load`'s samples. After it: the journal searched for a suspend and for network events,
  and `evaluate_navigation`'s checks of the RTF and the run rules. A run that breaks a rule is
  void: it is driven again, never judged. Each void run above was repeated and passed.
- *Lesson:* a measurement needs a quiet machine. Check the machine as well as the robot, and repeat
  a disturbed run rather than explain it away.

#### 10. The costmaps would have run on their defaults

- *Symptom:* none in a run: found in Nav2's source while planning stage S2a, and shown on purpose in
  stage S2b.
- *Cause:* the costmaps are nodes that the controller and planner servers create inside their
  process, with only a namespace, a name and `use_sim_time` as options. They read only the process's
  own parameter file. Launch hands each component only the parameters of its own node name, so in a
  container started without the file both costmaps would run on their defaults (among them an
  empty footprint and a padding of 0.01 m), and nothing would warn.
- *Fix:* the processed file goes on the container's own command line too ([concept 3](#3-one-process-per-robot-and-the-route-of-the-parameters)).
  Check H2 reads the footprint, the padding and the frames back. In S2b a copy of the file with a
  misspelt `footprint_padding` read back `0.009999999776482582` for the local costmap and `0.04`
  for the global one.
- *Lesson:* where a parameter comes from is part of the design. Read the value from the node that
  uses it.

#### 11. A second Ctrl-C killed the tool

- *Symptom:* in stage S3a, two Ctrl-Cs 50 ms apart ended `navigate` with `ros2 run`'s `Interrupt`
  and exit code 254, not the tool's 130. With rclpy's default handlers, a Ctrl-C could not cancel
  a goal at all.
- *Cause:* rclpy's default handler shuts the ROS context down at the first Ctrl-C, and a cancel is
  a request to `bt_navigator` that needs a live context. And when Python exits, it puts the default
  handlers back, so a late second Ctrl-C killed the process.
- *Fix:* rclpy's handlers are off (`SignalHandlerOptions.NO`). The tool's own handler only sets a
  flag, which the tool checks between its steps, at least every 0.1 s, and then cancels the goal;
  a second press stops any wait; once the tool exits, it ignores further signals. Measured: two
  Ctrl-Cs 50 ms apart give exit code 130 and no traceback, with the cancel sent.
- *Lesson:* Ctrl-C is part of the interface of a tool that moves a robot: cancel first, exit second.
  Test it the way a terminal sends it, to the whole process group.

### Things that look wrong but are not

- `diff_drive_controller` logs `Velocity command timed out. Braking.` once a second whenever no
  command arrives, also while Nav2 waits without a goal. `evaluate_navigation` counts these apart
  ("while standing, not counted") and judges only those while the robot is commanded to move.
- `ros2 lifecycle get` prints nothing at all as the first `ros2` command after the daemon was
  stopped ([problem 8](#8-discovery-is-slow-and-names-come-last)). Run it again.
- At start-up the costmaps log `Timed out waiting for transform from base_footprint to odom` (or
  `to map`) a few times, until the EKF and AMCL publish their transforms.
- `docking_server` warns `Dock database filepath nor dock parameters set`: there are no docks
  until Phase 5.
- At the first goal `controller_server` warns `No goal checker was specified in parameter
  'current_goal_checker'` (and the same for the progress checker): the goal names none, so the
  server uses the only one it has.
- `ros2 topic info /robot1/cmd_vel_nav` counts 3 publishers: the controller and the spin and wait
  behaviours. `/robot1/cmd_vel` counts 2: the collision monitor and the docking server, which
  publishes only while it docks.
- `ros2 topic info -v` prints `History (Depth): UNKNOWN`: discovery does not carry the history
  depth. `drive_route` and the teleop window log their own QoS when they start.
- At Ctrl-C, launch reports `process has died [... exit code -11 ...]` for
  `component_container_isolated`: the container crashes (a segmentation fault) while it shuts
  down. Sometimes launch first reports that it `failed to terminate '5' seconds after receiving
  'SIGINT'` and escalates to SIGTERM or SIGKILL (exit code -9). Every process still stops: within
  2-3 s in the runs of 2026-11-29, within 6-11 s in stage S2a's.
- `navigate`'s result line ends with `no error message`: Nav2 1.3.13 fills in the error code but
  leaves the message empty.
- While `navigate` runs, `ros2 topic info -v /robot1/initialpose` lists `/robot1/navigate` as a
  publisher: `BasicNavigator` creates it. Nothing goes out on it.
- `evaluate_localization` on a `nav_benchmark` bag fails its two IMU lines and exits with 1
  (`[ros2run]: Process exited with failure 1`): the benchmark does not record the IMU. Its AMCL
  numbers hold.
- `evaluate_navigation` lists a `STOP for an obstacle` now and then, and holds of under a second:
  the monitor stopping a slow command close to a shelf on the last metre to a goal.
- With navigation, teleop does nothing for the first seconds after the launch: the collision
  monitor is not active yet.
- The teleop window's top line stays amber for a few seconds after it starts: it waits until its
  view of the ROS graph has stopped changing for 3 s.
- `nav_benchmark` names `cmd_vel_teleop` and `speed_limit` as topics without a publisher: nobody
  drives by hand, and the speed filter comes in Phase 3b. They stay in the recorder's list.
- `[ERROR] [robot1.ekf_filter_node]: Failed to meet update rate!` when a new `ros2` command starts:
  the EKF missed one update while discovery ran (Phase 2). It is harmless.

## Measured results

Measured on the development laptop (i5-1335U, Intel Iris Xe, headless EGL rendering), in a clean
environment, in sim time, on mains with the performance power profile, alone on the laptop and at
the world's 1 ms physics step unless noted. The criteria are the Phase 3a acceptance of the
Phase 3 plan, which the plan's §5 now holds.

| Acceptance criterion (Phase 3a) | Target | Measured (stage 3a-runs, 2026-11-29) | Status |
|---|---|---|---|
| Goals of the frozen set, no zones loaded | at least 48 of 50 per run | 50 of 50 in each of three runs, no recovery | met |
| Held command age while the robot is commanded to move | under 0.12 s for 99.9 %, never over 0.15 s | p99.9 0.081, 0.081 and 0.082 s; at most 0.082, 0.082 and 0.092 s | met |
| Base timeouts while moving | none | 0 in each run | met |
| Real-time factor | mean at least 0.95 | 1.000, 1.000 and 0.998 (worst 10 s: 0.998, 0.995, 0.946) | met |
| Physics step | decided by S4's rule (1, 2 and 5 ms, three drives each) | 1 ms kept: 2 and 5 ms fail odometry and AMCL (stage S4) | met |
| Teleop override through `twist_mux` | the robot stands within 0.8 s, Nav2 drives again within 0.7 s, the goal succeeds | 0.70 s, 0.54 s, `SUCCEEDED` (stage S5: 0.72 s, 0.53 s, `SUCCEEDED`) | met |
| The wiring, read back by hand | H1-H8 print the README's values | all eight, on two fresh launches; H1 run a second time where the first printed nothing ([problem 8](#8-discovery-is-slow-and-names-come-last)) | met |
| GIF | a named-location run with a teleop override, at most 3 MB | `docs/media/phase-03a-navigation.gif`: 221 frames of 640 x 469 px, 0.09 MB | met |

The three acceptance runs, each from a fresh launch with the robot at its spawn:

| Run | Goals | Holds (longest, in all) | Held command age p99.9 / max | RTF (worst 10 s) | Cores: Gazebo / `nav2_container` / run | AMCL error mean / P95 / max |
|---|---|---|---|---|---|---|
| 1 | 50 of 50 | 0.6 s, 2.8 s | 0.081 / 0.082 s | 1.000 (0.998) | 1.02 / 1.04 / 3.04 | 0.028 / 0.055 / 0.090 m |
| 2 | 50 of 50 | 0.6 s, 2.3 s | 0.081 / 0.082 s | 1.000 (0.995) | 1.05 / 1.06 / 3.10 | 0.029 / 0.056 / 0.104 m |
| 3 | 50 of 50 | 0.6 s, 1.9 s | 0.082 / 0.092 s | 0.998 (0.946) | 1.06 / 1.10 / 3.12 | 0.028 / 0.055 / 0.0997 m |

- **Goals:** a run took 1038.5-1041.0 s of goal time and 698.7-699.2 m of driving. By ground
  truth the robot stopped 0.054-0.057 m from its goals on average, at most 0.139-0.169 m.
- **AMCL** (information; Phase 3b judges it, together with the zones and the safety fields):
  Phase 2's 0.10 m limit was crossed once in 150 goals, by one pose of run 2's 2825 (0.104 m, at
  goal 38); otherwise the largest error was 0.090-0.0997 m. The margin is thin, as Phase 2 found
  (0.057-0.094 m in six drives).
- **Zones** (information, from the true polygons of `layout.yaml`; no masks before Phase 3b): no
  keep-out entry in any run. The robot's outline came no closer than 0.93 m to a dock bar's
  keep-out box. With no speed filter yet, it crossed each of the ten speed zones at up to
  1.00 m/s.
- **Run 3** had bursts of load from other programs of up to 4.5 cores; its largest held command
  age, 0.092 s, came at the start of one. It still passed every check, so it counts. A first run 3
  was void ([problem 9](#9-runs-disturbed-from-outside-and-the-run-rules)).

Additional numbers, by stage:

- **The first goal** (S2a, two runs): all 14 lifecycle nodes active 19.3 s and 12.0 s after the
  launch (wall clock, polled with `ros2 lifecycle get`, so its start-up is included); the goal
  (8.2, 1.5), 8.3 m away, reached in 9.6 s and 9.7 s, ground truth then 0.070 m and 0.065 m,
  0.041 rad and 0.038 rad from it; up to 1.00 m/s, never in reverse; held command age at most
  0.071 s; RTF 1.00; the container 0.89 cores. In S2b, a `PoseStamped` on `/robot1/goal_pose`,
  what RViz's "2D Goal Pose" sends, reached the same goal in three runs, 0.060-0.074 m from it.
- **The laptop** (S1, robot standing, headless): RTF 1.00 and steps of exactly 1, 2 and 5 ms;
  Gazebo 1.57, 1.18 and 0.78 cores under the balanced profile, 0.90 cores at 1 ms under the
  performance profile (1.30 for everything the launch runs). `measure_load` itself uses
  0.03-0.04 cores.
- **`navigate`** (S3a, two runs): 46 named poses listed; `--to pick_2_03` ended 0.013 m and
  0.020 m from the pose; a Ctrl-C at 1.0 m/s gave `CANCELED` after 77-146 ms and the robot stood
  after 1.09-1.18 s; `--pose 4.15 5.0 0` failed with 208 `NO_VALID_PATH` after 22-23 s;
  nothing on `initialpose` in 19 runs.
- **The goal set** (S3b): two runs of `goal_set` wrote the same bytes (sha256 `8df04cec…`); 50
  goals from 120 candidates; the tightest 0.580 m clear in the SLAM map and 1.03 m from a keep-out
  zone.
- **The baseline** (S3b, goals 1-10): 10 of 10, 0.032-0.095 m from the goals; held command age
  p99.9 0.081 s, at most 0.082 s; RTF 1.000; 3.04 cores (Gazebo 1.03, `nav2_container` 1.05); the
  monitor held the robot for 62.0 s of 283.4 s; a 45 MB bag for 5 minutes.
- **The stall fix** (goals 1-20, three runs, then three more on 2026-11-28): 20 of 20 in each, the
  longest hold 0.6-0.8 s, 6 of 6 checks, RTF 0.990-1.000.
- **The physics step** (S4, three drives per step, five at 5 ms; goals 1-20 once per step):

  | | 1 ms | 2 ms | 5 ms |
  |---|---|---|---|
  | EKF, worst straight of any drive | 0.249 % | 1.429 % | 13.243 % |
  | Wheel odometry, worst straight | 0.004 % | 0.010 % | 0.025 % |
  | AMCL, worst convergence | 1.58 m | 132.3 m | none within 2 m |
  | Goals 1-20 / end error mean, largest | 20 / 0.060, 0.150 m | 20 / 0.060, 0.150 m | 20 / 0.133, 0.315 m |
  | Cores with Nav2: Gazebo / `nav2_container` / run | 1.02 / 1.03 / 2.96 | 0.59 / 0.62 / 1.77 | 0.41 / 0.47 / 1.28 |

  The [warehouse_gazebo README](../../src/warehouse_gazebo/README.md#stage-s4-1-2-and-5-ms-compared)
  holds the whole table.
- **twist_mux** (S5, goals 1-20, two runs): 20 of 20 each, held command age p99.9 0.081 and
  0.082 s, at most 0.082 s, RTF 1.000 and 0.998; twist_mux passed on every one of Nav2's commands
  within 1 ms for 99 % of them and 2 ms at most, at 0.07 cores; the monitor's delay stayed at
  20 ms median.
- **The GIF:** 221 frames over 32 s of sim time, 26 s of playback, made by `map_timelapse --nav`
  in 3 s.

### What was not verified

- **The windowed views.** `nav.rviz` was checked without a window: every topic its displays read
  exists with the display's type, and a `PoseStamped` on `/robot1/goal_pose` stood in for "2D Goal
  Pose". RViz itself, its tools and Nav2's panel have not been seen, nor Gazebo's window with Nav2.
- **The teleop window on a desktop.** It was driven offscreen by synthesized key events (S5).
  `teleop_twist_keyboard` through twist_mux, the bypass `-r cmd_vel_teleop:=cmd_vel` while Nav2
  runs, and `hardware:=mock` with twist_mux were not tried.
- **MPPI,** the optional comparison of stage S4: not run.
- **The two stalling approaches** of [problem 3](#3-two-approaches-still-stall-drop_pack_1-and-goal-10):
  open until Phase 3b.
- **AMCL against its limit, and the zones:** information only in Phase 3a. Phase 3b judges them.
- **More than one robot** (Phase 9), and a larger physics step with a wheel speed that does not
  depend on the update stamps.
- **The mechanism of Phase 2's late first commands** ([problem 6](#6-best-effort-where-reliable-was-expected)):
  not resends; not known.

## Try it yourself

Each exercise lists the commands and what you should see. Numbers from a simulation differ a
little from run to run; the ones below were measured on the development laptop on 2026-11-29.

### Before you start

1. **Install the dependencies** (needs `sudo`; Phase 3a adds Nav2's servers and plugins,
   `nav2_simple_commander` and `twist_mux`):

   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ~/warehouse_ws
   rosdep install --from-paths src --ignore-src -y
   ```

2. **Use the clean shell** `wh_shell` from the
   [Phase 1 report](phase-01-robot-description.md#before-you-start). Every command below runs in
   such a shell, from `~/warehouse_ws`; exercises that need several terminals need `wh_shell` in
   each.
3. **Build and source:**

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ros2 daemon stop
   mkdir -p bags
   ```

   `colcon build` ends with `Summary: 7 packages finished` (Phase 3a added `warehouse_ops`).
4. **Keep the laptop quiet** for the runs ([problem 9](#9-runs-disturbed-from-outside-and-the-run-rules)):
   on mains with the lid open, browsers closed, and no other simulation:

   ```bash
   powerprofilesctl get        # performance
   pgrep -af "[g]z sim"        # prints nothing: no other Gazebo runs
   ```

   The brackets keep `pgrep` from finding a script whose own command line contains the words.

   On another profile, set the performance profile in the desktop's power settings first. Put
   `systemd-inhibit --what=idle:sleep` in front of a long command to keep the laptop awake while it
   runs.

### Exercise 1: Nav2 up, and a goal

About 3 minutes, Gazebo. Terminal 1:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
```

Gazebo runs without its window ([concept 14](#14-the-physics-step-clock-and-the-controllers-clock)),
and RViz opens `nav.rviz`. The launch log says `Managed nodes are active` three times: for the map,
for AMCL and for Nav2. Terminal 2:

```bash
ros2 lifecycle get
```

It prints 14 lines, each ending in `active [3]`:

```text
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
```

If it prints nothing at all, no daemon was running yet (you stopped it above): run it again a few
seconds later ([problem 8](#8-discovery-is-slow-and-names-come-last)). Now send a goal 8.3 m east
of the spawn, and ask Gazebo where the robot ended up:

```bash
ros2 action send_goal /robot1/navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.2, y: 1.5}, orientation: {w: 1.0}}}}"
ros2 topic echo --once /robot1/ground_truth/odom --field pose.pose.position
```

`send_goal` prints the goal, `Goal accepted with ID: ...`, then about 10 s later
`error_code: 0` and `Goal finished with status: SUCCEEDED`. Ground truth then printed `x:
8.16081787747361`, `y: 1.4383066877424355`: 0.07 m from the goal, inside the goal checker's
0.10 m plus AMCL's error. Ctrl-C on `send_goal` would have cancelled the goal.

Next, the message RViz's **2D Goal Pose** tool sends: a `PoseStamped` on `/robot1/goal_pose`, to
which `bt_navigator` listens. Send one by hand, back to the spawn:

```bash
ros2 topic pub --once /robot1/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}"
```

It prints `publishing #1: ...` and the robot drives back. About 20 s later ground truth printed
`x: -0.0256`, `y: -0.0513` (shortened here). If nothing moves, the message was lost in discovery:
publish it again.

In RViz (this part needs the windows, and was not run for this report): watch the plan (blue), the
footprint (white) and the collision monitor's field (orange), which changes with the commanded
speed ([concept 10](#10-the-collision-monitor-and-its-speed-bands)). Then pick **2D Goal Pose**
in the toolbar, click a free spot in an aisle and drag to set the heading. Leave the simulation
running for exercise 2.

### Exercise 2: named locations

About 3 minutes, the simulation of exercise 1. Terminal 2:

```bash
ros2 run warehouse_ops navigate --list
```

It prints the 46 named poses of the registry by kind, without needing the simulation:

```text
46 named poses in .../share/warehouse_layout/generated/locations.yaml
(world warehouse, frame map; x and y in metres, yaw in radians)

spawn: 3, where each robot starts and parks
  spawn_robot1    x   0.000  y   0.000  yaw  0.000  robot robot1
...
dock_docked: 3, on a dock's charging contacts: docking only, refused by --to
  dock_1_docked   x  10.000  y  -1.130  yaw -1.571  dock dock_1, docking only
```

Now a pick location, then a pose inside the shelves:

```bash
ros2 run warehouse_ops navigate --to pick_2_03
ros2 run warehouse_ops navigate --pose 4.15 5.0 0; echo exit=$?
```

The first prints its checks, a feedback line a second and the result:

```text
Checking AMCL and Nav2 in /robot1 (for up to 60 s)
AMCL is active, its last estimate x -0.00 m, y -0.05 m, yaw -0.02 rad; /robot1/navigate_to_pose is ready
[INFO] [...] [robot1.navigate]: Nav2 is ready for use!
Goal 1 of 1: pick_2_03 (x 5.50 m, y 5.83 m, yaw 1.57 rad), NavigateToPose
  pick_2_03: 9.2 m to go, about 37 s left (1 s so far, recoveries 0)
...
pick_2_03: SUCCEEDED after 13.3 s, the robot 0.10 m and 0.00 rad from pick_2_03 by Nav2's last feedback
```

The pose inside the shelves cannot be reached: the planner finds no path, the recoveries run (the
feedback counts them), and after 22.8 s it ends `FAILED after 22.8 s, error code 208 NO_VALID_PATH
(planner), no error message`, then `exit=1` ([concept 7](#7-smac-2d-planning-on-the-grid)).

Now Ctrl-C. Start a long goal, and press Ctrl-C while the robot drives:

```bash
ros2 run warehouse_ops navigate --to pick_4_07
echo exit=$?
```

```text
Ctrl-C: cancelling pick_4_07
Nav2 accepted the cancel after 0.00 s
pick_4_07: CANCELED, 0.05 s after the cancel request
[ros2run]: Process exited with failure 130
exit=130
```

The robot stops where it is. Send it home:

```bash
ros2 run warehouse_ops navigate --to spawn_robot1
```

It ended `spawn_robot1: SUCCEEDED after 22.6 s`. Then stop the simulation with Ctrl-C in
terminal 1: launch reports that the container died with exit code -11, which is expected
([Things that look wrong](#things-that-look-wrong-but-are-not)).

### Exercise 3: read the running system back

About 3 minutes, Gazebo. RViz would add subscribers that these checks count, so start without it.
Terminal 1:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false
```

Terminal 2, once `ros2 lifecycle get` shows the 14 nodes `active [3]`, with the robot standing
([concept 5](#5-reading-the-running-system-back)). These are a few of the README's checks H1-H8;
`P` prints each parameter's name and value:

```bash
P() { n=$1; shift; for p in "$@"; do echo -n "$p: "; ros2 param get "$n" "$p"; done; }
for c in local global; do P /robot1/${c}_costmap/${c}_costmap footprint footprint_padding robot_base_frame; done
for t in cmd_vel_nav cmd_vel_smoothed cmd_vel_teleop cmd_vel_mux cmd_vel; do ros2 topic info /robot1/$t; done
P /robot1/velocity_smoother max_velocity min_velocity stamp_smoothed_velocity_with_smoothing_time feedback
P /robot1/controller_server FollowPath.desired_linear_vel FollowPath.regulated_linear_scaling_min_radius FollowPath.cost_scaling_dist FollowPath.cost_scaling_gain
P /robot1/collision_monitor cmd_vel_in_topic source_timeout transform_tolerance
for t in cmd_vel_smoothed cmd_vel_mux cmd_vel; do ros2 topic info -v /robot1/$t; done | grep -E 'Node name:|Endpoint type:|Reliability:'
P /robot1/twist_mux topics.teleop.topic topics.teleop.priority topics.navigation.topic topics.navigation.priority
```

What you should see, in order:

- Both costmaps: `footprint: String value is: [[0.32, 0.24], [-0.32, 0.24], [-0.32, -0.24], [0.32,
  -0.24]]`, `footprint_padding: Double value is: 0.04`, `robot_base_frame: String value is:
  base_footprint`. The launch wrote the outline in from `robot.yaml`.
- Every command topic is `Type: geometry_msgs/msg/TwistStamped`, with these counts:
  `cmd_vel_nav` 3 publishers and 1 subscription, `cmd_vel_smoothed` 1 and 1, `cmd_vel_teleop`
  0 and 1 (nobody drives by hand), `cmd_vel_mux` 1 and 1, `cmd_vel` 2 and 1.
- The smoother: `[1.0, 0.0, 1.0]`, `[0.0, 0.0, -1.0]` (never backwards), `True`, `OPEN_LOOP`.
- The controller: `1.0`, then the stall fix's `2.5`, `0.7` and `0.5`.
- The monitor: `cmd_vel_mux`, `0.5`, `0.2`. It reads twist_mux's output, not the smoother's.
- The chain with its QoS:

  ```text
  Node name: velocity_smoother
  Endpoint type: PUBLISHER
    Reliability: RELIABLE
  Node name: twist_mux
  Endpoint type: SUBSCRIPTION
    Reliability: BEST_EFFORT
  Node name: twist_mux
  Endpoint type: PUBLISHER
    Reliability: RELIABLE
  Node name: collision_monitor
  Endpoint type: SUBSCRIPTION
    Reliability: RELIABLE
  Node name: collision_monitor
  Endpoint type: PUBLISHER
    Reliability: RELIABLE
  Node name: docking_server
  Endpoint type: PUBLISHER
    Reliability: RELIABLE
  Node name: diff_drive_controller
  Endpoint type: SUBSCRIPTION
    Reliability: BEST_EFFORT
  ```

  The two `BEST_EFFORT` subscriptions are [problem 6](#6-best-effort-where-reliable-was-expected).
- twist_mux: `cmd_vel_teleop`, `100`, `cmd_vel_smoothed`, `10`.

The full list, with what each wrong value means, is in the `warehouse_navigation` README's
[Checking Nav2 by hand](../../src/warehouse_navigation/README.md#checking-nav2-by-hand). Stop the
simulation.

### Exercise 4: a silent default

About 2 minutes, Gazebo. Make a copy of the parameter file whose local costmap misspells one key,
and compare the two:

```bash
sed '/^local_costmap:/,/^velocity_smoother:/ s/footprint_padding:/footprint_paddng:/' \
  src/warehouse_navigation/config/nav2_params.yaml > /tmp/nav2_misspelt.yaml
diff src/warehouse_navigation/config/nav2_params.yaml /tmp/nav2_misspelt.yaml
```

`diff` shows the one changed line, 227. Start Nav2 with the copy (terminal 1):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false \
  params_file:=/tmp/nav2_misspelt.yaml
```

Every node comes up `active [3]`, and the launch log never names the misspelt key. Terminal 2,
with `P` defined as in exercise 3:

```bash
for c in local global; do P /robot1/${c}_costmap/${c}_costmap footprint_padding; done
```

```text
footprint_padding: Double value is: 0.009999999776482582
footprint_padding: Double value is: 0.04
```

If a read says `Node not found`, run it again a few seconds later: discovery names nodes last
(problem 8).

The local costmap runs on Nav2's default padding, 0.01 m kept as a float; the global one has
`robot.yaml`'s 0.04. Only reading the value back shows it. A misspelt `footprint` would not show
up this way: the launch writes `footprint` in by its full path, and adds it where the file lacks
it. Stop the simulation.

### Exercise 5: the safety fields

No simulator needed:

```bash
ros2 run warehouse_description safety_fields
```

It lists its inputs (the outline, the braking, the 0.25 s reaction time, the margins, the limits),
then one row per band:

```text
                                             need                   polygon                spare
 #  band       v [m/s]        ω [rad/s]       front    rear    |y|   front    rear    |y|   front    rear    |y|
 1  rotate     -0.05 … 0.05   -2.05 … 2.05    radius 0.463           radius 0.480           radius 0.017
 2  reverse    -0.30 … -0.05  -1.00 … 1.00    0.427  -0.542  0.417   0.430  -0.550  0.420   0.003   0.008  0.003
 3  slow       0.05 … 0.30    -1.00 … 1.00    0.542  -0.427  0.417   0.550  -0.430  0.420   0.008   0.003  0.003
 4  aisle      0.30 … 0.50    -1.00 … 1.00    0.642  -0.370  0.441   0.650  -0.370  0.450   0.008   0.000  0.009
 5  fast       0.50 … 1.00    -1.00 … 1.00    0.997  -0.369  0.549   1.000  -0.370  0.550   0.003   0.001  0.001
 6  catch_all  -1.25 … 1.25   -2.05 … 2.05    1.183  -0.551  0.870   1.190  -0.560  0.880   0.007   0.009  0.010
```

and which bands each kind of command selects: Nav2's `rotate, slow, aisle, fast`; the teleop
window's in its manual mode `rotate, reverse, slow, catch_all`; none in no band. Two questions to
answer from it:

- The `fast` field reaches 1.00 m ahead of the robot's centre. Where does that come from? (The
  front face at 0.32 m, 0.25 m driven at 1.0 m/s during the reaction time, 0.33 m of braking at
  1.5 m/s², 0.05 m of margin: 0.95 m. A robot that turns while it brakes sweeps a little further,
  so the need is 0.997 m.)
- Which band does a teleop turn at 1.5 rad/s while driving slowly select, and would its field fit
  in a 1.6 m pick aisle? (`catch_all`, the only band that allows more than 1.0 rad/s while moving.
  It reaches 0.88 m to each side, more than the 0.80 m to the shelf faces, so it stops the robot:
  by design.)

### Exercise 6: a teleop override

About 3 minutes, Gazebo. A fresh simulation, so the robot stands at its spawn (terminal 1):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
```

Terminal 2: the measured override ([concept 11](#11-one-path-for-every-command-twist_mux-and-the-manual-mode)),
then its GIF:

```bash
ros2 run warehouse_system_tests safety_scenarios mux_override --out bags/override
ros2 run warehouse_system_tests map_timelapse --nav bags/override/mux_override /tmp/override.gif
xdg-open /tmp/override.gif
```

`safety_scenarios` sends a goal to `pick_4_07`, and once the robot drives at 0.95 m/s it publishes
2 s of zero commands on `/robot1/cmd_vel_teleop`. Then it judges the case from its own bag:

```text
Judged from the bag bags/override/mux_override (times in sim time):
  40 zero commands on /robot1/cmd_vel_teleop over 1.95 s; the robot drove 0.93 m/s (ground truth, over 0.1 s) at the first one
  it stood (below 0.05 m/s) 0.72 s after the first zero command, 0.35 m further on
  Nav2's commands that reached /robot1/cmd_vel between the first and the last zero command: 0
  Nav2's first command reached /robot1/cmd_vel 0.54 s after the last zero command
  the robot drove on (above 0.05 m/s) 0.65 s after the last zero command
[PASS] stops: below 0.05 m/s within 0.8 s of the first zero command (ground truth): 0.72 s
[PASS] hands back: Nav2's commands reach /robot1/cmd_vel within 0.7 s of the last zero command: 0.54 s
[PASS] the goal still succeeds: SUCCEEDED
mux_override: PASS (3 of 3 checks)
```

`map_timelapse` wrote 223 frames of 640 x 469 px, 0.10 MB, like the Phase 3a GIF: the trail turns
light where the robot stops, and the label above the map reads `teleop has priority (twist_mux)`.

Now by hand (this part needs the windows; the window was only started offscreen for this report).
Terminal 2 and 3:

```bash
ros2 run warehouse_bringup teleop_window
ros2 topic echo /robot1/cmd_vel_teleop --field twist.linear.x
```

After a few seconds the window's top line turns green and the terminal says `Ready: the robot
listens on /robot1/cmd_vel_teleop. Manual mode: Nav2's collision monitor runs in /robot1, so the
keys drive at most 0.30 m/s, forward and backward.` Press Q until the driving speed shows 1.2 m/s,
then hold ↑ for a moment: the echo prints `0.3`, not 1.2. In terminal 4, send the robot home with
`ros2 run warehouse_ops navigate --to spawn_robot1`, and while it drives, hold ↑ for 2 s: the
robot slows to 0.3 m/s, and half a second after you let go Nav2 drives on. In stage S5 (a drive
from the spawn to `pick_4_07`) the robot drove at 0.300 m/s by ground truth, and Nav2's commands
reached the base 0.55 s after the window's last zero command.

### Exercise 7: the benchmark

About 4 minutes, Gazebo. A fresh simulation without windows (terminal 1):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false
```

Terminal 2: the first three goals of the frozen set ([concept 13](#13-benchmarking-a-frozen-goal-set-a-bag-and-repeated-runs)):

```bash
ros2 run warehouse_system_tests nav_benchmark --goals 3 --out bags/nav_try
```

It waits for Nav2, starts the recorder and `measure_load`, sends the goals, prints a line every
5 s, and ends with a table:

```text
 goal  result       error                     time [s]  straight [m]  timeout [s]  recoveries  end error [m]
    1  SUCCEEDED    -                             21.5         15.16        120.6           0          0.122
    2  SUCCEEDED    -                             38.6         24.68        158.7           0          0.036
    3  SUCCEEDED    -                             34.7         23.92        155.7           0          0.038
3 of 3 goals succeeded
measure_load: RTF 1.000 mean, run 3.11 cores mean over 98 s
```

Stop the simulation. The rest needs no simulator:

```bash
ros2 run warehouse_system_tests evaluate_navigation bags/nav_try --plot /tmp/nav.png
ros2 run warehouse_system_tests map_timelapse --nav bags/nav_try /tmp/nav_try.gif
ros2 run warehouse_system_tests evaluate_localization bags/nav_try; echo exit=$?
xdg-open /tmp/nav.png
```

`evaluate_navigation` prints the per-goal table (here with the path length: 15.89, 27.76 and
25.83 m against straight lines of 15.16, 24.68 and 23.92 m), the holds (none over 2 s), the
command ages, the events of the log, the zones as information, the load, and six checks:

```text
  held command age on /robot1/cmd_vel (receive of the next minus stamp, while not zero): 1906 commands, median 0.070 s, p99 0.081 s, p99.9 0.081 s, max 0.081 s, 0 over 0.15 s
  monitor delay, receive on cmd_vel minus receive on its input for the same stamp: 1910 messages, median 20 ms, p99 31 ms, max 31 ms
...
[PASS] goals succeed: at least 96 % of those requested, in a run that completed (Phase 3a: 48 of 50): 3 of 3 requested (100 %; 3 needed)
[PASS] held command age under 0.12 s for 99.9 % of the moving commands: p99.9 0.081 s over 1906 commands
[PASS] held command age never over 0.15 s (cmd_vel_timeout) while the command is not zero: max 0.081 s, 0 over 0.15 s
[PASS] no 'Velocity command timed out' while the held command is not zero: 0 while moving (18 more while standing, not counted)
[PASS] RTF mean at least 0.95 (measure_load): 1.000, worst 10 s 0.998
[PASS] the run counts: Gazebo statistics, no suspend, MemAvailable above 1.5 GiB (measure_load): yes
6 of 6 navigation checks pass
```

The zones part says the robot crossed pick-aisle segments at up to 1.00 m/s, against their
0.5 m/s cap: information only, because the speed filter comes in Phase 3b. The GIF has 237 frames
(0.14 MB). `evaluate_localization` measures AMCL on the same bag (mean 0.026 m, at most 0.082 m)
and then fails three of its four lines by design: the drive is shorter than 5 minutes, and the
benchmark does not record the IMU. So it ends `1 of 4 localization checks pass` and `exit=1`.

### Exercise 8: the physics step, and what /clock costs

About 3 minutes, Gazebo. Terminal 1, a 5 ms step without any window:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse headless:=true physics_step:=0.005
```

It logs `Gazebo steps the physics every 5 ms (physics_step): it loads .../warehouse_5ms.sdf`.
Terminal 2, after the robot has spawned:

```bash
ros2 run warehouse_system_tests measure_load --world warehouse --duration 30
```

The summary's first lines read `RTF 1.000 mean ...; physics step 5.000 ms (change of sim time /
change of iterations)`, then Gazebo at 0.38 cores and the whole run at 0.53. Stop the simulation,
start it again without `physics_step:=` (the world's 1 ms), and run `measure_load` again: `physics
step 1.000 ms`, RTF 0.999, Gazebo 0.81 cores and the run 1.23. Gazebo, stepping five times as
often, accounts for 0.43 of the 0.70 cores between the two. Most of the rest is the nodes on sim
time, which handle five times as many `/clock` messages: the bridges 0.20 against 0.08 cores, the
EKF 0.10 against 0.04. Last, a step that does not divide 10 ms:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse headless:=true physics_step:=0.004
```

It stops before Gazebo starts: `physics_step:=0.004 is refused. Use 0.001, 0.002 or 0.005
(seconds): these divide the 10 ms period of the controller manager and the IMU, ...`.

### Exercise 9: the held command age from a bag, by hand

No simulator needed; it uses `bags/nav_try` from exercise 7. Compute the held command age
yourself with `rosbag2_py` ([concept 9](#9-the-velocity-smoother-and-the-command-age-the-base-holds)):

```bash
python3 - bags/nav_try <<'EOF'
import sys

import numpy as np
from geometry_msgs.msg import TwistStamped
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions

reader = SequentialReader()
reader.open(StorageOptions(uri=sys.argv[1], storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
reader.set_filter(StorageFilter(topics=['/robot1/cmd_vel']))
received, stamped, moving = [], [], []
while reader.has_next():
    _, data, t = reader.read_next()  # t: when the recorder received it, in sim time (ns)
    msg = deserialize_message(data, TwistStamped)
    received.append(t * 1e-9)
    stamped.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
    moving.append(abs(msg.twist.linear.x) > 1e-6 or abs(msg.twist.angular.z) > 1e-6)
received, stamped, moving = np.array(received), np.array(stamped), np.array(moving)
# How old command i is when command i+1 replaces it, judged while command i is not zero
held = (received[1:] - stamped[:-1])[moving[:-1]]
print(f'{len(received)} commands on /robot1/cmd_vel, {len(held)} of them moving')
print(f'held command age: median {np.median(held):.3f} s, p99.9 {np.percentile(held, 99.9):.3f} s, '
      f'max {held.max():.3f} s, {(held > 0.15).sum()} over 0.15 s')
EOF
```

```text
1910 commands on /robot1/cmd_vel, 1906 of them moving
held command age: median 0.070 s, p99.9 0.081 s, max 0.081 s, 0 over 0.15 s
```

The same numbers as `evaluate_navigation`'s line. The receive times are sim time because
`nav_benchmark` records with `--use-sim-time`, the clock the base judges by. Now change one line:
`held = (received - stamped)[moving]`, the age of each command on arrival. On this bag it gave a
median of 0.020 s and at most 0.031 s: it leaves out the 50 ms the base waits for the next command,
which is why the evaluation measures the held age (P3-D33).

## Pitfalls and lessons

The problem stories above each end with their lesson. These are the everyday pitfalls:

- **Read Nav2's configuration back after every change.** A misspelt key or a section that misses
  its node leaves a default, without a word. Run the checks H1-H8 of the `warehouse_navigation`
  README; nothing runs them for you (ADR-008).
- **Write each topic the way its reader resolves it:** relative for the servers (`odom`, `scan`),
  `<robot_namespace>/scan` inside costmap layers, the absolute `/map` for what all robots share.
- **Every velocity server needs `enable_stamped_cmd_vel: true`** in Nav2 1.3.13. A server left on
  the default publishes `Twist`, which the base never takes.
- **Never publish on `cmd_vel` while Nav2 runs.** Drive through `cmd_vel_teleop`, where twist_mux
  gives teleop priority and the collision monitor checks it. The bypass
  `-r cmd_vel_teleop:=cmd_vel` is for getting a robot out of a corner, unchecked.
- **Cancel a goal before you drive by hand for longer than a few seconds,** or the progress checker
  fails it after 10 s.
- **Give discovery time.** Run `ros2 lifecycle get` again if it prints nothing; a tool that decides
  from the graph must wait until it has settled.
- **No new `ros2` commands, RViz or recorders during a measured run.** Start the recorder after Nav2
  is active, so that it gets `tf_static`, and run the checks by hand with the robot standing.
- **Use `navigate`, or `localizer='robot_localization'`, never `waitUntilNav2Active()` with its
  default,** for a robot that may not stand at the origin.
- **Compare configurations on the frozen goals, from fresh launches, three runs each.** Never write
  the goal set again to suit a run, and keep some goals back for the final judgement.
- **Keep the laptop quiet:** the performance profile, mains, the lid open, browsers closed, one
  simulation. Repeat a run that broke a rule instead of judging it.
- **Keep the world at 1 ms** until the wheel speed no longer depends on the controllers' update
  stamps.
- **Remember that the safety field follows the command.** A robot that stands while its command
  says "fast" keeps the large field.

## Glossary

| Term | Meaning |
|---|---|
| action | A long ROS 2 task: a goal, feedback while it runs, a result, and a cancel |
| AMCL | Adaptive Monte Carlo localization: the particle filter that keeps the robot on the map ([Phase 2](phase-02-warehouse-world.md#9-amcl-a-particle-filter)) |
| band (velocity band) | A range of commanded speed and turn rate for which the collision monitor uses one field |
| `BasicNavigator` | The Python class of `nav2_simple_commander` that sends Nav2's actions from a script |
| behaviour tree (BT) | A tree of small steps that Nav2's BT navigator runs for each goal: plan, follow, recover |
| best effort / reliable | QoS reliability: a lost message is not sent again / is sent again until it arrives ([Phase 1](phase-01-robot-description.md#glossary)) |
| bond | A two-way heartbeat between a lifecycle manager and a node; it runs on the wall clock, with a 4 s timeout |
| carrot | The point on the path, a lookahead distance ahead, that pure pursuit steers towards |
| collision monitor | Nav2's last check before the base: it stops the robot when the scan has points inside the active field |
| component, container | A node built as a library, and the process that loads it; `component_container_isolated` gives each component its own executor thread |
| costmap | A grid over the map with a cost per cell: 0 free, 253 inscribed, 254 lethal |
| `cmd_vel_timeout` | `diff_drive_controller`'s 0.15 s: it brakes when its newest command is older |
| discovery | How DDS participants find each other's endpoints and names; it takes seconds |
| error code | The number in a Nav2 result: 105 `FAILED_TO_MAKE_PROGRESS`, 205 `START_OCCUPIED`, 208 `NO_VALID_PATH` |
| field (safety field) | The polygon round the robot that the collision monitor watches |
| footprint, padding | The robot's outline for the costmaps (0.64 x 0.48 m) and the margin added round it (0.04 m) |
| frozen goal set | `warehouse_50.yaml`: 50 goal poses drawn once with seed 1 and committed |
| goal checker, progress checker | The controller's tests for "goal reached" (0.10 m, 0.10 rad) and "still making progress" (0.5 m in 10 s) |
| held command age | receive(i+1) − stamp(i) on `cmd_vel`: how old the newest command is just before the next replaces it |
| hold (monitor hold) | Time in which the collision monitor stopped a moving command, measured by `evaluate_navigation` |
| inflation | Cost spread outward from every obstacle in a costmap, falling with the distance |
| lifecycle manager | Nav2's node that configures, activates and watches a list of lifecycle nodes |
| lookahead | How far ahead on the path pure pursuit aims: here the speed times 1.2 s, between 0.4 and 1.2 m |
| manual mode | The teleop window's cap of 0.3 m/s, forward and backward, while Nav2 runs |
| MPPI | Model Predictive Path Integral: Nav2's sampling controller, more capable and more costly than RPP |
| Nav2 | ROS 2's navigation stack |
| `nav2_container` | The one process per robot that holds AMCL and the Nav2 servers |
| open loop / closed loop (smoother) | The velocity smoother ramps from its own last command / from the measured speed |
| physics step | How far Gazebo moves the world per iteration: 1 ms here |
| plugin | A library that a Nav2 server loads by name: the planner, the controller, a costmap layer |
| Regulated Pure Pursuit (RPP) | The path follower: pure pursuit that slows down in curves, near obstacles and before the goal |
| recovery | What the tree does after a failure: clear the costmaps, turn in place, wait |
| remap rule | `from:=to` on a node's names; an absolute "from" matches only the absolute name |
| repeat rule | Three runs per condition for every comparison |
| Rotation Shim | The controller in front of RPP that turns the robot in place to the path and to the goal's heading |
| RTF (real-time factor) | Sim time passed divided by wall time passed; 1.0 is real time |
| run rules | What a measured run needs: the performance profile, mains, no other simulation, no suspend, enough memory |
| server (Nav2) | A lifecycle node that offers one job as an action |
| Smac 2D | Nav2's grid A* planner, for robots that turn in place |
| stamped command | A `geometry_msgs/msg/TwistStamped`: a velocity with a time |
| topic map | Which topic names in `nav2_params.yaml` are relative, written with `<robot_namespace>`, or absolute |
| twist_mux | The node that forwards the velocity commands of the input with the highest priority |
| velocity smoother | Nav2's node that limits speed and acceleration between the controller and the base |
| void run | A run that broke a run rule: driven again, never judged |
| voxel layer | A costmap layer that keeps a column of small cubes per cell, so a ray clears only what it passes |

## Further reading

- Nav2 documentation (Jazzy):
  - Navigation concepts (servers, behaviour trees, costmaps, lifecycle):
    <https://docs.nav2.org/jazzy/getting_started/navigation_concepts/>
  - The default behaviour tree, step by step:
    <https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/trees/nav_to_pose_recovery/>
  - Costmaps, the voxel layer and the inflation layer:
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/>,
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/>,
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/inflation/>
  - Smac 2D: <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/planners_plugins/smac/smac_2d/configuring_smac_2d/>
  - Regulated Pure Pursuit: <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/>
  - Rotation Shim: <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_rotation_shim_controller/>
  - Velocity smoother: <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_velocity_smoother/>
  - Collision monitor, and a tutorial for it:
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/>,
    <https://docs.nav2.org/jazzy/tutorials/general_tutorials/using_collision_monitor/using_collision_monitor/>
  - Lifecycle manager: <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_lifecycle_manager/>
  - Simple Commander API (`BasicNavigator`): <https://docs.nav2.org/jazzy/configuration_and_development/simple_commander_api/simple_commander_api/>
  - Tuning guide: <https://docs.nav2.org/jazzy/configuration_and_development/tuning_guide/>
  - The docs describe newer versions in places (for example the default of
    `enable_stamped_cmd_vel`); where they disagree with the installed 1.3.13, its source wins:
    <https://github.com/ros-navigation/navigation2/tree/1.3.13>
- Nav2 issue 5857, stop-start motion from repeated stamps:
  <https://github.com/ros-navigation/navigation2/issues/5857>
- twist_mux 4.5.0: <https://github.com/ros-teleop/twist_mux/tree/4.5.0>
- `diff_drive_controller` (ros2_controllers, Jazzy), with `cmd_vel_timeout` and
  `position_feedback`: <https://control.ros.org/jazzy/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html>
- ROS 2 (Jazzy):
  - Composition: <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html>
  - Actions: <https://docs.ros.org/en/jazzy/Concepts/Basic/About-Actions.html>
  - QoS settings, reliability included: <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html>
  - Managed nodes (the lifecycle design): <https://design.ros2.org/articles/node_lifecycle.html>
- S. Macenski, F. Martín, R. White and J. Ginés Clavero, "The Marathon 2: A Navigation System",
  IROS 2020: Nav2's design. <https://arxiv.org/abs/2003.00368>
- S. Macenski, S. Singh, F. Martín and J. Ginés, "Regulated Pure Pursuit for Robot Path
  Tracking", Autonomous Robots, 2023. <https://arxiv.org/abs/2305.20026>
- S. Macenski, T. Moore, D. Lu, A. Merzlyakov and M. Ferguson, "From the Desks of ROS Maintainers:
  A Survey of Modern & Capable Mobile Robotics Algorithms in the Robot Operating System 2",
  Robotics and Autonomous Systems, 2023: the planners, controllers and costmaps of Nav2 compared.
  <https://arxiv.org/abs/2307.15236>

## What comes next

Phase 3b (stages S6a-S11) adds the warehouse's rules and the safety layer to the robot that now
drives itself:

- **Keep-out and speed zones** as costmap filters, from masks that `generate` draws from
  `layout.yaml`: for the planner, a lethal core 0.65 m round each keep-out zone with a 0.30 m cost
  ramp; for the controller, each zone grown by 0.10 m; a speed mask with the 0.3 m/s and 0.5 m/s
  zones. Six filter servers run once, in the system scope, under their own lifecycle manager; the
  speed filter publishes `/robot1/speed_limit`.
- **Robot revision C:** two low corner lidars at 0.17 m in a groove round the body, so that the
  robot sees obstacles from 0.17 m up on every side.
- **The safety fields judged in Gazebo** by `safety_scenarios`: turning in place next to a post in
  each of 8 sectors, and stopping for a pedestrian box and a low box. With them, the decision on
  the stalling approaches of [problem 3](#3-two-approaches-still-stall-drop_pack_1-and-goal-10).
- **Its acceptance:** at least 48 of the 50 goals with the zones loaded and no keep-out entry,
  speed at or below each zone's cap, one publisher and one subscriber on `/robot1/speed_limit`,
  the stops, and the checks H1-H10. Then ADR-010, the report
  `docs/phase-reports/phase-03b-zones-and-safety.md`, a GIF of a detour round a keep-out zone, and
  the tag `phase-3b`.

The tote on the tray, its self-filter (`laser_filters`) and the checks with a load move to Phase 4.

Carried over, open:

- AMCL's 0.10 m margin is thin: touched once in 150 goals ([Measured results](#measured-results)).
  Phase 3b judges it with the zones.
- A larger physics step needs a wheel speed that does not depend on the update stamps
  ([problem 4](#4-a-larger-physics-step-broke-the-odometry-not-the-physics)), before Phase 9 runs
  three robots.
- The windowed checks: RViz's tools and Nav2's panel, and the teleop window driven by hand on a
  desktop.
- The mechanism of Phase 2's late first commands; a code comment in `route_driver.py` still
  explains them with resends, to be corrected with the next change to that file.
- The optional RPP against MPPI comparison.
- From Phase 2: the south-west offset of every map, and the odometry pauses when a DDS participant
  joins.
