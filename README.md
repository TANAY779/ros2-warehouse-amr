# Warehouse AMR

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)

A simulated warehouse in which autonomous mobile robots (AMRs) will fulfil orders, recharge
themselves, scan inventory and work as a fleet. It is being built with ROS 2 Jazzy, Nav2 and
Gazebo Harmonic, one phase at a time, and each phase will end with a recorded demo.

> **Status:** Phases 1, 2, 3a (Nav2 navigation) and 3b (zones and safety) are done; Phase 4a
> (the task executor) is next. Our own robot drives itself with Nav2 to
> goal poses and named locations in a warehouse generated from one layout file, localized by
> AMCL on a map it made with slam_toolbox. It plans round six keep-out zones, slows to 0.3 or
> 0.5 m/s in ten speed zones, and stops for what is in its way on every side, seen by the lidar
> puck on its deck and two low corner lidars (robot revision C). Teleop overrides Nav2 through
> `twist_mux`, checked by the same safety fields. Phase 1's demo GIF is still to be recorded.

## Roadmap

| Milestone | Planned deliverables | Status |
|---|---|---|
| M0 Foundation (Phase 0) | CI green on a one-package repo, lint gates, GUI and headless dev containers, protected `main` | done (CI and lint gates removed on 2026-11-07, [ADR-008](docs/decisions/ADR-008-develop-on-main-without-automated-tests.md); the `main` ruleset disabled the same day, [Branch protection](docs/PROJECT_STATUS.md#branch-protection-ruleset-protect-main)) |
| M1 Core AMR (Phases 1-6, v1.0.0) | A custom tote-carrying AMR that fulfils a stream of orders in a generated warehouse, respects keepout and speed zones, docks to recharge on its own and logs KPIs. Operators submit orders and watch the live map in our Flask dashboard | in progress |
| M2 Perception (Phases 7-8, v2.0.0) | Docking on a detected ArUco tag. An inventory patrol that reads tote tags with the side cameras, keeps inventory state and flags discrepancies in RViz and the dashboard | planned |
| M3 Fleet (Phases 9-12, v3.0.0) | 3 identical robots, greedy then auction allocation, aisle traffic control, fleet and traffic views in the dashboard, and the final showcase | planned |
| Optional (Phases 8b, 13) | Learned tote detection trained on Colab (8b, research done) and mobile manipulation (13, stretch) | planned |

The full phased plan is in [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md); design decisions are
recorded in [docs/decisions/](docs/decisions/).

## Phase 3b: zones, safety fields and revision C

![Nav2 drives the robot from its spawn past the packing area and round the forklift area to a corridor, then up aisle 4 to pick_4_07; the keep-out zones are drawn in red and the speed zones in amber, and the robot slows inside the speed zones](docs/media/phase-03b-zones.gif)

Nav2 drives the robot from its spawn to (25.0, 10.25), between the forklift area and the
machinery, then on to `pick_4_07` in aisle 4. Keep-out zones are red and speed zones amber; the
trail is the robot's outline, darker where it drove faster, and the orange line is its plan. The
robot slows to 0.3 m/s before it reaches the packing area and drives along its edge without
entering it, bends round the forklift area at 1.0 m/s, and goes up aisle 4 at 0.5 m/s. Two goals,
78.5 s of driving, shown in 26 seconds.

- **Keep-out and speed zones.** `generate` turns the zones of `layout.yaml` into masks for Nav2's
  costmap filters: Smac plans round the six keep-out zones, and the controller slows to a speed
  zone's cap (0.3 or 0.5 m/s) a margin before the robot reaches it. A small node,
  `speed_limit_guard`, passes on only a zone's limit
  ([ADR-010](docs/decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md)).
- **Safety fields on every side.** Two low lidars on opposite corners (robot revision C) see what
  is too low for the lidar puck on the deck. The collision monitor's six fields grow with the
  command, sized for a 0.25 s reaction.
- **Measured, not tested.** With the zones loaded, Nav2 reached all 50 goals of the frozen set.
  The robot never entered a keep-out zone (it kept at least 0.61 m away) and never went over a
  speed cap in 35 zone entries. A box that appeared just inside the field stopped the robot
  71-141 ms later (limit 250 ms) without contact, and the safety cases passed 207 of 207 checks.
  The zones cost time: 1427 s for the 50 goals, against about 1040 s without them.

Try it (after the quick start below):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
ros2 run warehouse_ops navigate --pose 25.0 10.25 0   # in a second terminal: past the zones
```

The [Phase 3b report](docs/phase-reports/phase-03b-zones-and-safety.md) explains how it works and
has seven hands-on exercises, among them changing a zone, a STOP explained and every safety case
at once.

## Phase 3a: Nav2 navigation

![Nav2 drives the robot from its spawn to the pick location pick_4_07; on the way teleop takes priority through twist_mux for 2 s, the robot stops, and Nav2 drives on](docs/media/phase-03a-navigation.gif)

Nav2 drives the robot from its spawn to the pick location `pick_4_07`: the orange line is its
plan, and the trail is the robot's outline, darker where it drove faster. On the way, teleop
takes priority through `twist_mux` for 2 s: the robot stops, then Nav2 drives on to the goal.
A 30-second drive, shown in 26 seconds.

- **Nav2 per robot.** `navigation:=true` starts AMCL and Nav2's servers in one process in the
  robot's namespace. Smac 2D plans, the Rotation Shim and Regulated Pure Pursuit follow the path
  at up to 1.0 m/s, and Nav2 never reverses
  ([ADR-009](docs/decisions/ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md)).
- **Named locations.** `ros2 run warehouse_ops navigate --to pick_2_03` sends the robot to a pose
  of the location registry, by name.
- **One path for every command.** Teleop and Nav2 both pass `twist_mux` and then the collision
  monitor's safety fields; while Nav2 runs, the teleop window drives at 0.3 m/s at most.
- **Measured, not tested.** In three runs of a frozen set of 50 goals, Nav2 reached all 50 each
  time, the command the base held was never older than 0.092 s (it brakes at 0.15 s), and Gazebo
  kept real time. A teleop override stopped the robot 0.70 s after its first command, and Nav2
  drove on 0.54 s after its last. The world keeps its 1 ms physics step: 2 and 5 ms broke the
  odometry.

Try it (after the quick start below):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false
ros2 run warehouse_ops navigate --to pick_2_03     # in a second terminal
```

The [Phase 3a report](docs/phase-reports/phase-03a-nav2-navigation.md) explains how it works and
has nine hands-on exercises, among them a teleop override, a benchmark run and a silent default.

## Phase 2: the warehouse, its map and localization

![The map of the warehouse growing while the robot drives the scripted survey route](docs/media/phase-02-mapping.gif)

slam_toolbox maps the warehouse while the robot drives a scripted 176 m survey route (the blue
path, the robot in orange): 10 minutes of mapping in 8 seconds.

- **The warehouse from one file.** `layout.yaml` describes a 30 x 20 m hall with 8 shelf rows,
  4 pick aisles, 414 tote slots, a packing station, 3 charging docks and spawn poses for 3 robots.
  The Gazebo world, the location registry and the expected inventory are generated from it, and
  9 fit rules check it against the robot's size
  ([ADR-007](docs/decisions/ADR-007-generate-the-warehouse-from-one-layout.md)).
- **A map that is checked, not eyeballed.** `check_map` fits the saved map to the layout: it lies
  within 0.043 m and 0.015° of where it should (limits 0.05 m and 0.2°), with no ghost walls.
- **Localization on the map.** AMCL, started 0.42 m and 8° off, found the robot within 0.78 m of
  driving and then stayed within 0.092 m of Gazebo's ground truth for a 7-minute drive.

Try it (after the quick start below):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse localization:=amcl
ros2 run warehouse_bringup teleop_window          # in a second terminal: drive with the arrow keys
```

The [Phase 2 report](docs/phase-reports/phase-02-warehouse-world.md) explains how it works and
has ten hands-on exercises, among them making a map of your own.

## Documentation

- [docs/PROJECT_STATUS.md](docs/PROJECT_STATUS.md): current status, every feature that exists
  (what it does, how to use it, where it lives) and a dated log of ideas and decisions.
- [docs/phase-reports/](docs/phase-reports/): one learning report per finished phase,
  explaining what was built, the concepts behind it, what went wrong and how it was fixed, with
  hands-on exercises. Start with
  [Phase 0: repository foundation](docs/phase-reports/phase-00-foundation.md), then
  [Phase 1: the robot](docs/phase-reports/phase-01-robot-description.md),
  [Phase 2: the warehouse world, its map and localization](docs/phase-reports/phase-02-warehouse-world.md),
  [Phase 3a: Nav2 navigation](docs/phase-reports/phase-03a-nav2-navigation.md) and
  [Phase 3b: zones, safety fields and revision C](docs/phase-reports/phase-03b-zones-and-safety.md).
- [docs/decisions/](docs/decisions/): architecture decision records (ADRs).
- [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md): the phased project plan.
- [docs/PERCEPTION.md](docs/PERCEPTION.md): the perception design (not built yet): ArUco
  tags for docking and inventory (Phases 7-8) and the optional learned tote detector (8b), with
  the plan changes it proposes. The learned method's research report is
  [docs/research/ML_PERCEPTION.md](docs/research/ML_PERCEPTION.md).
- [docs/research/PC_ASSESSMENT.md](docs/research/PC_ASSESSMENT.md): what the development laptop
  can run, measured: one robot up to cameras and Nav2, and three robots with Nav2.

## Quick start

Requires Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)
(including `ros-dev-tools`), or the dev container below.

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/TANAY779/ros2-warehouse-amr.git ~/warehouse_ws
cd ~/warehouse_ws
vcs import --input dependencies.repos src
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

The project has no automated tests or CI
([ADR-008](docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)): check a change by
building it and running the system, as [CONTRIBUTING.md](CONTRIBUTING.md#build-and-run) shows.

First time using rosdep on this machine? Run `sudo rosdep init` once before `rosdep update`.

### Dev container

Open the repository in VS Code and run **Dev Containers: Reopen in Container**. The image
has ROS 2 Jazzy, Gazebo Harmonic, clang-format and gdb; the workspace is at `/home/ros/ws`.

- The default configuration, **ros2-warehouse-amr (ROS 2 Jazzy)**, is for a Linux desktop only:
  it needs `/dev/dri` and an X11 display. On any other host (macOS, Windows, a headless server),
  choose **ros2-warehouse-amr (headless)** when VS Code asks for a configuration. It has the
  same tools but no GUI or GPU access. GitHub Codespaces does not ask (and is not tested yet):
  create the codespace with **Code → Codespaces → ⋯ → New with options** and pick the headless
  configuration under *Dev container configuration*.
- GPU: `/dev/dri` is passed through. If your `render` group ID is not 992, put
  `export RENDER_GID=$(getent group render | cut -d: -f3)` in `~/.profile` and log in again
  (or start VS Code with `code .` from a shell that has it). VS Code started from the dock
  does not see variables set only in `~/.bashrc`. With the wrong ID, rendering falls back to
  software (llvmpipe) without an error; the container prints a warning when it starts.
- GUI apps (Gazebo, RViz) use X11, through XWayland on a Wayland desktop. Before the container
  starts, VS Code runs `xhost +SI:localuser:$(id -un)` on the host (`initializeCommand`), which
  lets only processes running with your UID, including the container user, open windows. Never
  use `xhost +local:`: it lets every local user and every container use your display.
- The container mounts the whole workspace at `/home/ros/ws`, so it shares `build/`, `install/`
  and `log/` with the host. When you switch between building on the host and in the container,
  run `rm -rf build install log` first: CMake refuses a build folder made at another path.
- The container sets `ROS_DOMAIN_ID=42` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Export
  the same values on the host to see the container's topics there.
- Security: the container shares the host network (`--network=host`) and IPC namespace
  (`--ipc=host`), has `CAP_SYS_PTRACE` (so `sudo gdb -p <pid>` can attach to a running node),
  and `ros` has passwordless sudo. Anything you install in it can listen on your network
  interfaces, read shared memory in `/dev/shm` and, through X11, see other windows and
  keystrokes. Install only trusted dependencies, and bind web servers (such as the Flask
  dashboard) to `127.0.0.1`.

## Development

Every change is committed straight to `main` with a
[Conventional Commits](https://www.conventionalcommits.org/) message: no branches, no pull
requests. Check it first by building it and running the system. See
[CONTRIBUTING.md](CONTRIBUTING.md) for the details.

## Repository layout

The repository root is the colcon workspace: packages live in `src/`, and colcon's `build/`,
`install/` and `log/` (git-ignored) appear next to it.

| Path | Contents |
|---|---|
| `src/warehouse_bringup/` | Top-level launch files (`sim.launch.py`, `localization:=none\|slam\|amcl`, `navigation:=true`), twist_mux's configuration, RViz configurations, the teleop window |
| `src/warehouse_description/` | The robot (revision C: a front lidar and two low corner lidars): `robot.yaml`, xacro model, ros2_control and controller configuration; `safety_fields`, the derivation of the collision monitor's fields |
| `src/warehouse_gazebo/` | Gazebo worlds (the warehouse world is generated by `warehouse_layout`), robot spawning, ros_gz bridge configuration |
| `src/warehouse_layout/` | The warehouse in one `layout.yaml`: fit rules, preview, generators (the world, the location registry and the zone masks), `masks` to report on the masks, and the map tools `rasterize` and `check_map` |
| `src/warehouse_navigation/` | The odometry EKF, slam_toolbox mapping, AMCL localization, the warehouse map, the zone masks and their filter servers, `speed_limit_guard`, and Nav2 (parameters, behaviour trees, launch) |
| `src/warehouse_ops/` | Operator tools: `navigate` sends the robot to named locations of the location registry, or to poses on the map, with Nav2 |
| `src/warehouse_system_tests/` | Simulation test tools: `drive_route`, `evaluate_localization`, `map_timelapse`, `measure_load`, the navigation benchmark (`goal_set`, `nav_benchmark`, `evaluate_navigation`) and `safety_scenarios`, the safety cases, with test bodies made in Gazebo by `gz_world` |
| `docs/` | Project status, phase reports, project plan, perception design and research, architecture decision records |
| `.devcontainer/` | Development container (default and headless configurations) |

More packages are added as the phases need them (see the plan).

## License

[Apache-2.0](LICENSE)
