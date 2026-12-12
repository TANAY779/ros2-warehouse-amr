# Phase 3b report: zones, safety fields and revision C

- **Milestone:** M1 Core AMR (Phases 1-6; Phase 3b is the second of the two parts of Phase 3)
- **Dates:** 2026-11-12 (plan), 2026-12-06 to 2026-12-12 (stages S6a to S10), 2026-12-13
  (review, demo and tag, stage S11)
- **Branch / tag:** committed straight to `main`, one commit per checked stage
  ([ADR-008](../decisions/ADR-008-develop-on-main-without-automated-tests.md)), from d60ce07 to
  f9d160c, then this report's commit and the review's fixes (stage S11, 2026-12-13); tag
  `phase-3b` on the commit that closed the review
- **Result:** the robot keeps to the warehouse's rules and stops for what is in its way, on every
  side. Nav2 plans round six keep-out zones and slows to 0.3 or 0.5 m/s in ten speed zones, from
  masks generated from `layout.yaml`. Two low corner lidars (robot revision C) see what passes
  under the puck. The collision monitor's six safety fields were sized for a 0.25 s reaction and
  tried against posts and boxes in Gazebo. In the acceptance runs all 50 goals succeeded, the
  robot never entered a keep-out zone nor went over a speed cap, and the command the base held was
  never older than 0.086 s. The safety cases passed 207 of 207 checks: a box that appeared just
  inside the field during a goal stopped the robot 71-141 ms later (limit 250 ms), without
  contact. Every Phase 3b acceptance criterion was measured and met; the demo is
  [docs/media/phase-03b-zones.gif](../media/phase-03b-zones.gif).

This report is written for someone who has read the [Phase 3a report](phase-03a-nav2-navigation.md)
and knows Nav2, its costmaps, the collision monitor's speed bands and `twist_mux` from there. It
explains what Phase 3b built, why each piece exists, what went wrong on the way, and how to try
every piece yourself. Paths are relative to the repository root unless they start with
`~/warehouse_ws`. "The plan" is [docs/PROJECT_PLAN.md](../PROJECT_PLAN.md). "The Phase 3 plan"
is the detailed working plan Phase 3 is built from (not in the repository). Its stage names (S6a
to S11, with a goal-end stage between S8a and S8b), decision IDs (P3-D1 to P3-D38), risk IDs
(R3-1 to R3-28) and the owner's questions (Q1-Q6) appear in code comments and READMEs; this report
explains the ones that matter where they come up. The design decisions are recorded in
[ADR-010](../decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md).

The commands in [Try it yourself](#try-it-yourself) were run on 2026-12-12 on the development
laptop, in a clean shell like `wh_shell` (its own ROS domain and Gazebo partition), with Gazebo
headless and `rviz:=false` added to every launch. Another program used about four of the laptop's
cores during those runs, so some times there came out slower than in the measured runs; every
check still passed. Not run: the windowed parts (RViz's views of the masks and the fields, Gazebo's
window) and `rosdep install`, which needs `sudo` (Phase 3b adds no system package).

> **Words you will meet** (full list in the [Glossary](#glossary))
>
> - **keep-out zone / speed zone:** an area of `layout.yaml` the robot must never enter / must
>   cross slowly, at 0.3 or 0.5 m/s.
> - **mask:** a grid like the map, whose cell values tell a costmap filter what to do there.
> - **costmap filter:** a costmap plugin that reads a mask. The KeepoutFilter makes cells lethal;
>   the SpeedFilter publishes a speed limit.
> - **core, ramp:** the lethal part of the planning mask round a keep-out zone (0.65 m wide), and
>   the falling cost beyond it (0.30 m).
> - **revision C:** the robot with two low corner lidars, at 0.17 m in a groove round its body.
> - **safety field, band:** the polygon round the robot that the collision monitor watches, and
>   the range of commands that selects it.
> - **reaction time:** from the moment an obstacle appears to the first zero command reaching the
>   base. The fields are sized for 0.25 s.
> - **test body:** a post or a box that a tool creates, moves and removes in the running Gazebo.
> - **nuisance stop:** a stop for points that lie beyond what the robot's command needed.

## Contents

- [TL;DR](#tldr)
- [What was built](#what-was-built)
- [Concepts](#concepts)
  1. [Costmap filters: a mask, its info and two servers](#1-costmap-filters-a-mask-its-info-and-two-servers)
  2. [Masks that grow, and two that must nest](#2-masks-that-grow-and-two-that-must-nest)
  3. [The speed limit: a margin, a latency and a guard](#3-the-speed-limit-a-margin-a-latency-and-a-guard)
  4. [Safety fields: reaction time and stopping length](#4-safety-fields-reaction-time-and-stopping-length)
  5. [Blind sectors and revision C](#5-blind-sectors-and-revision-c)
  6. [Test bodies in Gazebo, and a case judged from its own bag](#6-test-bodies-in-gazebo-and-a-case-judged-from-its-own-bag)
  7. [Needed stops and nuisance stops](#7-needed-stops-and-nuisance-stops)
- [What happened](#what-happened)
- [Measured results](#measured-results)
- [Try it yourself](#try-it-yourself)
- [Pitfalls and lessons](#pitfalls-and-lessons)
- [Glossary](#glossary)
- [Further reading](#further-reading)
- [What comes next](#what-comes-next)

## TL;DR

Phase 3b gave the robot the warehouse's rules and a safety layer that was shown to work:

- **Zones from the layout.** `generate` writes three masks from the zones of `layout.yaml`: a
  planning keep-out mask (a lethal core 0.65 m round each zone, then a 0.30 m cost ramp), a
  controller keep-out mask (each zone grown by 0.10 m) and a speed mask (the limit x 100, grown
  by a braking margin of 0.80 or 0.70 m). `ros2 run warehouse_layout masks` checks them against
  nine rules.
- **Filters in Nav2.** Six servers in one container, `/filter_container`, publish the masks once
  for every robot, under a lifecycle manager of their own. A KeepoutFilter in each costmap keeps
  the planner and the controller out of the zones. A SpeedFilter in the local costmap limits the
  speed, through `speed_limit_guard`, which lets only a zone's limit reach the controller.
- **Robot revision C.** Two corner lidars at 0.17 m see what passes under the puck's 0.34 m plane.
  Both costmaps and the collision monitor read all three scans, AMCL only the puck's. A post 2 cm
  from the body shows in at least 14 points of one lidar at every bearing, and no lidar sees the
  robot itself.
- **Safety fields, sized and tried.** Six speed bands, sized for a 0.25 s reaction.
  `safety_scenarios` puts posts and boxes round the robot in Gazebo: a turn in place next to a
  post stopped 11-29 ms after the first command, and a box that appeared inside the field during
  a goal stopped the robot 67-142 ms later, without contact. `--all` runs every case on one launch.
- **Accepted** in stage S9: 50 of 50 goals with the zones, no keep-out entry, no speed over a cap,
  the held command age at most 0.086 s, an RTF of 0.998, and 207 of 207 safety checks. Six short
  stops of 0.04-0.40 s were all nuisance stops, accepted and counted.
- **The price:** with the zones the same 50 goals take about 37 % longer (1427 s against about
  1040 s in Phase 3a, over the same 699 m), and the two lidars cost 0.28 cores.

The most important lesson: **a safety layer is not done until it has been made to act.** Phase 3a
sized the fields by formula, but no obstacle had ever stopped the robot. Phase 3b put a body in
front of every field and judged each stop from its own bag. Two surprises came only from the
running system: a cleared costmap that passed on 30 m/s as a "speed limit", and a smaller field
that removed seven of eight short stops on paper and none on the robot.

## What was built

| Piece | Files | Purpose |
|---|---|---|
| Masks | `warehouse_layout/warehouse_layout/{masks,mask_report}.py`, `config/layout.yaml` (`zones.margins`), `warehouse_navigation/masks/` (three YAML files and their PGM images) | The planning keep-out, controller keep-out and speed masks, generated from the layout with their margins and committed |
| The masks command | `ros2 run warehouse_layout masks` (`--report`, `--overlay`, `--src`) | Nine rules, the margins worked out, each mask's grid and a hash of its cells, the goal poses against the zones |
| Filter servers | `warehouse_navigation/launch/costmap_filters.launch.py`, `config/costmap_filters.yaml` | `/filter_container`: a mask server and an info server per mask, and `lifecycle_manager_filters`; `masks:=` takes another folder |
| Filters in the costmaps | `warehouse_navigation/config/nav2_params.yaml` | A KeepoutFilter in each costmap, the SpeedFilter in the local one |
| Speed-limit guard | `warehouse_navigation/scripts/speed_limit_guard`, `launch/navigation.launch.py` | Passes on only a zone's limit or "no limit" from `speed_limit_raw` to `speed_limit` |
| Trees | `warehouse_navigation/behavior_trees/*.xml` | The eight costmap clears wait 100 ms instead of 20 ms |
| Revision C | `warehouse_description/config/robot.yaml`, `urdf/{body,lidar,robot.urdf}.xacro`, `robot_config.py` | Two corner lidars in a groove round the body; Nav2's operating limits in `robot.yaml` |
| Corner scans | `warehouse_gazebo/config/robot_bridge.yaml`, `nav2_params.yaml` | `scan_corner_fl` and `scan_corner_rr` bridged; both voxel layers and the collision monitor read three scans |
| Safety fields | `nav2_params.yaml` (`velocity_fields`), `warehouse_description/.../safety_fields.py` | Six bands with their derivation; `safety_fields` prints what each must cover |
| Test bodies | `warehouse_system_tests/warehouse_system_tests/gz_world.py` | Create, move and remove posts and boxes in the running Gazebo |
| Safety cases | `safety_scenarios.py` | `coverage`, `turn_in_place`, `stopping`, `dropped_box`, Phase 3a's `mux_override`, and `--all` |
| STOPs explained, zones checked | `navigation_eval.py`, `nav_benchmark.py` (`--with-scans`), `zones.py` | Each STOP of the monitor with its points, called needed or nuisance; keep-out entries and speed caps from the true polygons |
| Zones in the GIF | `map_timelapse.py` | `--nav` draws the keep-out zones in red and the speed zones in amber |
| Checks by hand | `warehouse_navigation/README.md` | H9 (the filters and their masks) and H10 (the fields the monitor runs) join H1-H8 |
| Decision | `docs/decisions/ADR-010-enforce-zones-with-costmap-filters-and-stop-with-speed-banded-fields.md` | Why the zones and the safety layer are built this way |
| Demo | `docs/media/phase-03b-zones.gif` | Two goals past the zones (0.14 MB) |

Each package README explains its files in detail. The `warehouse_navigation` README holds the
checks by hand, H1-H10; the `warehouse_system_tests` README holds every measured run.

## Concepts

### 1. Costmap filters: a mask, its info and two servers

**What it is.** A *costmap filter* is a costmap plugin that acts on the cells a *mask* marks. A
mask is a map file like the SLAM map (a YAML file and a PGM image in map_server's format), but its
cells hold the filter's values instead of "free" and "occupied". Nav2 1.3.13 has three filters:
the KeepoutFilter makes the marked cells lethal; the SpeedFilter publishes a speed limit while the
robot stands on marked cells; the BinaryFilter switches something on and off (not used here).

A filter does not load its mask itself. It first subscribes to a *filter info* topic. Its
`CostmapFilterInfo` message names the filter's type, the topic of its mask, and a `base` and a
`multiplier` that turn a cell value into a number. Then the filter subscribes to that mask topic.
So each mask needs two servers: a *mask server*, which is the map server's own code
(`nav2_map_server::MapServer`) pointed at the mask's files, and a *filter info server*
(`nav2_map_server::CostmapFilterInfoServer`).

**How it works here.** Three masks, six servers:

| Mask | Topics | Read by | Info: type, multiplier |
|---|---|---|---|
| planning keep-out | `/keepout_global_filter_mask`, `/keepout_global_filter_info` | the global costmap's KeepoutFilter: Smac 2D plans round it | 0 (keep-out), 1.0 |
| controller keep-out | `/keepout_local_filter_mask`, `/keepout_local_filter_info` | the local costmap's KeepoutFilter: the collision check of RPP and the Rotation Shim | 0, 1.0 |
| speed | `/speed_filter_mask`, `/speed_filter_info` | the local costmap's SpeedFilter | 2 (a limit in m/s), 0.01 |

- **One container, in the system scope.** The six servers and their manager,
  `lifecycle_manager_filters`, are components of `/filter_container`, a
  `component_container_isolated` (one executor thread per component). That is one process and one
  DDS participant instead of seven. They run in `/`, once for every robot, like the map server
  (plan D20).
- **A manager of their own** (the owner's answer Q3 (a)). A filter server that stops answering
  its bond is reset by `lifecycle_manager_filters`, never by the map's manager, so it cannot take
  down the map server that AMCL needs (plan D22).
- **Latched, absolute topics.** All six topics are reliable and transient local with depth 1,
  like `/map`. "Latched" means the last message waits for subscribers that join later: a costmap
  that starts late, or clears and subscribes again, still receives the info and the mask. The
  filter subscribes to the mask topic exactly as the info names it, so every name is absolute. A
  relative name would resolve under the costmap node, where nothing publishes. The costmap would
  then run without the zones, and the only sign would be the warning `KeepoutFilter: Filter mask
  was not received` (at most every 2 s) instead of the launch log's `Received filter mask from
  /keepout_global_filter_mask topic`, one such line per filter.
- **Filters come after every layer.** A costmap runs its filters after its layers, so the
  inflation layer never sees the keep-out cells and never grows them. That is why the planning
  mask brings its own cost ramp ([concept 2](#2-masks-that-grow-and-two-that-must-nest)).

**Why it is done this way.** The rules stay apart from the map the robot localizes on, so a zone
can change without a new map, and one set of servers serves every robot. Commercial fleet
software keeps no-go and slow areas on a layer of their own in the same way.

### 2. Masks that grow, and two that must nest

**What it is.** A zone in `layout.yaml` is a polygon on the floor. Nav2 never checks the robot
against polygons; it checks cells. And two parts of Nav2 check different cells:

- **Smac 2D**, the planner, checks only the cell under the robot's centre. A cost of 253 or more
  there blocks the path.
- **RPP and the Rotation Shim**, the controller, check every cell under the padded outline (the
  0.64 x 0.48 m footprint plus 0.04 m). A cost of 254 there stops them.

So each mask must be grown, or *inflated*, by what its reader does not check.

**How it works here.**

- **The planning mask** grows each zone by the robot's whole turning radius, because the planner
  sees only the centre. The *core*, value 100 (lethal), is:

  ```text
  core = padded corner radius + localization error + one cell's diagonal
       = 0.456 + 0.10 + 0.071 = 0.627 m, rounded up to a whole cell: 0.65 m
  ```

  The cell's diagonal pays for the grid: a cell counts as part of a grown zone if any part of it
  is in range. Beyond the core the *ramp* falls from 99 to 1 over 0.30 m (along a straight edge:
  83, 66, 50, 34, 17 and 1 at 0.70, 0.75, … 0.95 m). The KeepoutFilter turns those values into
  costs of 3-251, and Smac keeps away from such costs where there is room. Without the ramp, the
  cheapest path would run along the core's edge.
- **The controller mask** grows each zone by only 0.10 m, AMCL's error, because the controller
  already checks the outline.
- **The two must nest.** Wherever the planner lets the robot's centre stand (outside the core),
  the robot must be able to turn in place without its padded corners reaching the controller
  mask. Otherwise the controller would stop a robot that the planner sent there. On paper the gap
  is 0.65 − 0.10 = 0.55 m, against a corner radius of 0.456 m. On the real cells `masks` measures
  0.500 m: 0.044 m to spare.
- **`override_lethal_cost` on the controller mask only** (P3-D32). Suppose teleop drives the
  robot so that its centre stands on a lethal cell of the controller mask. Then the
  KeepoutFilter lowers the zone's cells to cost 252, so RPP can finish driving out, and logs
  `Pose is in keepout zone`. On the planning mask the same override would open the zone to Smac,
  which takes 252 as free. So it stays off there: a robot whose centre stands in a core gets
  `START_OCCUPIED` from the planner, and `navigate` says to drive it out by hand.
- **Goal poses** (P3-D31). Every goal pose of the location registry has its centre outside the
  core, and its 0.556 m goal circle (the padded corner radius plus 0.10 m, plan §2.6) clear of the
  controller mask. The tightest, each dock's staging pose, stands 0.320 m outside the core with
  its circle 0.264 m clear. The three docked poses break the rule on purpose: only the docking
  server drives there (Phase 5).
- **One region.** The free space for the robot's centre, minus the cores, is one connected region
  of 149,108 cells (372.8 m²) that holds all 43 goal poses. No zone cuts a goal off.

| Mask | Cells | Mode |
|---|---|---|
| planning keep-out | 53,700 at 100 (the core), 9,192 at 1-99 (the ramp) | scale |
| controller keep-out | 36,384 at 100 | trinary |
| speed | 23,802 at 30, 55,040 at 50 | scale |

All three share the layout's grid: 636 x 428 cells of 0.05 m, with the south-west corner at
(-2.2, -2.7). *Scale mode* lets a PGM grey value carry every value 0-100; *trinary* knows only
free, occupied and unknown, like the SLAM map. There is no unknown cell in any mask.

**Why it matters.** A margin is not a guess. Each term is something a reader does not see: the
planner the outline, every reader the localization error, the grid what lies inside a cell.
Written down that way, a margin can be checked, and `masks` checks all of it in nine rules
([exercise 1](#exercise-1-the-masks-and-their-margins)).

### 3. The speed limit: a margin, a latency and a guard

**What it is.** At each costmap update the SpeedFilter looks up the speed mask under the robot's
centre. When the value changes, it publishes a `nav2_msgs/SpeedLimit`: limit = value x multiplier
+ base, here 30 x 0.01 + 0 = 0.3 m/s. A limit of 0.0 means "no limit". The controller listens on
`speed_limit`, and RPP then drives no faster.

**How it works here.**

- **In the local costmap only** (P3-D9), which updates at 10 Hz. The global costmap updates at
  1 Hz and would be up to 1 m late at 1.0 m/s.
- **A margin for braking and latency.** A limit that starts at the zone's edge comes too late.
  So each speed zone is grown until the robot is down to the cap by the time it reaches the zone:

  ```text
  margin = (top² − cap²) / (2 x braking) + top x latency + localization error
  0.3 m/s zones: (1.0² − 0.3²) / 2.0 + 1.0 x 0.20 + 0.10 = 0.755 m, rounded up: 0.80 m (value 30)
  0.5 m/s zones: (1.0² − 0.5²) / 2.0 + 1.0 x 0.20 + 0.10 = 0.675 m, rounded up: 0.70 m (value 50)
  ```

  The top speed (1.0 m/s) and the braking (1.0 m/s²) are Nav2's, from `robot.yaml`'s
  `operating_limits`; the velocity smoother repeats them in `nav2_params.yaml`, and `generate`
  stops while the two differ. The 0.20 s of latency is one costmap update at 10 Hz, then one
  controller period and one smoother period of 0.05 s each. Where two grown zones meet, the lower
  limit wins (none meet in this layout).
- **Judged at the centre.** While the robot's centre is inside a zone's true polygon, its
  commanded speed must stay at the cap (plus 0.005 m/s for rounding) and its ground-truth speed
  within 0.02 m/s of it. `evaluate_navigation` checks both from the bag.
- **A guard in between** (stage S6c). A clear of the local costmap resets Nav2 1.3.13's
  SpeedFilter: it keeps its mask, but goes back to base 0 and multiplier 1 until its info arrives
  again. If its next update comes first, a cell of 30 gives 30 m/s, and RPP takes any limit it
  receives ([problem 1](#1-a-cleared-costmap-passed-on-30-ms)). So the filter now publishes on
  `speed_limit_raw`, and a small Python node relays it:

  ```text
  local costmap's SpeedFilter ─ speed_limit_raw ─> speed_limit_guard ─ speed_limit ─> controller_server
  ```

  `speed_limit_guard` reads the same latched info and mask as the filter, and works out every
  limit a zone can have: 0.3 and 0.5 m/s. It passes those on unchanged, and 0.0. Anything else
  goes on as the lowest zone limit, 0.3 m/s, with a warning; the filter's next update, about
  0.1 s later, brings the right limit. The guard runs on the wall clock and keeps no time of its
  own, so it needs no `/clock`. If it stops, the launch ends with it: the controller would keep
  its last limit and hear no new one.

**Why industry does it.** A safety-related value passes through one place that knows what values
are allowed, rather than trusting each producer. Here the producer is a filter that, for one
update after a reset, publishes a mask value as a speed.

### 4. Safety fields: reaction time and stopping length

**What it is.** Recall from the Phase 3a report ([concept 10](phase-03a-nav2-navigation.md#10-the-collision-monitor-and-its-speed-bands)):
the collision monitor keeps one *field* per *band* of commanded speed and turn rate, picks the
field by the command it receives, and sends zero instead of the command when at least 4 scan
points (`min_points`) lie inside it. Phase 3b sized each field from a measured budget and then
tried each one against obstacles.

**How it works here.**

- **The reaction time is 0.25 s** (P3-D29). From the moment an obstacle appears to the moment the
  base receives a zero: up to one scan period (0.10 s) until a lidar shows it, up to one command
  period (0.05 s) until the next command arrives at the monitor, the monitor's wait for the
  odometry transform (0.01-0.04 s), its own work (about 0.01 s), and the transport. That is about
  0.21 s; 0.25 s leaves a margin. The plan's first figure, 0.2 s, left out the transform wait.
- **The stopping length.** During the reaction the robot keeps its speed v; then the base brakes
  at 1.5 m/s². Straight ahead, from the centre:

  ```text
  front face + v x 0.25 + v² / (2 x 1.5) + 0.05 m margin
  0.3 m/s: 0.32 + 0.075 + 0.030 + 0.05 = 0.475 m
  0.5 m/s: 0.32 + 0.125 + 0.083 + 0.05 = 0.578 m
  1.0 m/s: 0.32 + 0.250 + 0.333 + 0.05 = 0.953 m
  1.2 m/s (the base's limit): 1.15 m
  ```

- **The need, with turning.** A robot that turns while it stops sweeps wider at its corners than
  a straight rectangle. `ros2 run warehouse_description safety_fields` spreads 7 x 7 commands over
  each band, clamps each to the base's limits, sweeps the outline for each until the robot stands,
  adds the 0.05 m, and prints that *need* next to the band's polygon. The *spare* is how much
  further the polygon reaches; every spare is 0 m or more.

| # | Band | v [m/s] | ω [rad/s] | Field (from `base_footprint`) | Need |
|---|---|---|---|---|---|
| 1 | `rotate` | -0.05 … 0.05 | -2.05 … 2.05 | a 24-gon round a 0.48 m circle (corners 0.485 m, sides 0.4806 m out) | radius 0.463 m |
| 2 | `reverse` | -0.30 … -0.05 | -1.0 … 1.0 | 0.43 m ahead, 0.55 m behind, 0.42 m to each side | 0.427, 0.542, 0.417 m |
| 3 | `slow` | 0.05 … 0.30 | -1.0 … 1.0 | 0.55 m ahead, 0.43 m behind, 0.42 m to each side | 0.542, 0.427, 0.417 m |
| 4 | `aisle` | 0.30 … 0.50 | -1.0 … 1.0 | 0.65 m ahead, 0.37 m behind, 0.45 m to each side | 0.642, 0.370, 0.441 m |
| 5 | `fast` | 0.50 … 1.00 | -1.0 … 1.0 | 1.00 m ahead, 0.37 m behind, 0.55 m to each side | 0.997, 0.369, 0.549 m |
| 6 | `catch_all` | any | any | 1.19 m ahead, 0.56 m behind, 0.88 m to each side | 1.183, 0.551, 0.870 m |

- **The monitor uses the first band that holds the command.** Nav2's commands select `rotate`,
  `slow`, `aisle` and `fast`; teleop's may select any. Since the goal-end stage `catch_all` has no
  bounds, so every command selects a band
  ([problem 5](#5-a-teleop-key-that-left-every-band)). Its polygon is sized for what the base can
  carry out, because the base clamps every command to its limits.
- **The same budget, measured.** Every reaction measured in Phase 3b stayed well below 0.25 s: a
  turn in place next to a post stopped 11-29 ms after the first command; a box in the robot's way
  stopped it 48 ms before to 54 ms after it entered the field; a box that appeared inside the
  field during a goal stopped it 67-142 ms later ([Measured results](#measured-results)). The plan's
  fallback for a slow reaction (making the EKF predict to the current time) was not needed.

**Why industry does it.** Safety laser scanners switch between stored field sets by speed, and a
field's length comes from the same sum: the response time, the stopping distance and a margin.
The standards for driverless industrial trucks ask for it. Here it is a software check in a
simulation, not a certified safety function.

### 5. Blind sectors and revision C

**What it is.** A *blind sector* is a direction round the robot in which no sensor sees an
obstacle of a given height at a given distance. The puck's scan plane is at 0.34 m, so everything
lower was invisible to it: a pallet's base, a person lying on the floor, a 0.20 m box, another
robot's 0.30 m body. A ray-cast comparison in the plan's research put a 0.07 m post 0.02 m from
the body at 8 bearings, and counted the rays that hit it from each option:

| Bearing | 0° | 45° | 90° | 135° | 180° | 225° | 270° | 315° |
|---|---|---|---|---|---|---|---|---|
| The puck, a post lower than 0.34 m | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| A: one low lidar at the rear centre, 180° | 0 | 0 | 0 | 16 | 97 | 16 | 0 | 0 |
| B: two low lidars at diagonal corners, 264°, `range_min` 0.05 m | 35 | 97 | 26 | 18 | 35 | 97 | 26 | 18 |
| B with Phase 1's `range_min` of 0.10 m | 35 | **0** | 26 | 18 | 35 | **0** | 26 | 18 |

Option A leaves the front and the sides blind. With `range_min` 0.10 m, a post next to a lidar's
own corner falls inside that lidar's blind disc, and the other lidar cannot see past the body.
Depth cameras, emulated sonars and a bumper were weighed too: a camera that feeds the monitor must
render all the time, gz-sensors 8 has no sonar, and a bumper reports only after contact. The
owner chose B, and moved the tote and everything that comes with it to Phase 4 (Q1 (C),
2026-11-12).

**How it works here** (`robot.yaml`, revision C):

- **Two corner lidars.** `lidar_corner_fl` at (0.29, 0.21) facing +45°, `lidar_corner_rr` at
  (-0.29, -0.21) facing -135°. Each has 264° in 529 rays (0.5° apart, both end rays included),
  10 Hz, a range of 0.05-10 m and 0.01 m of noise. The front-left one sees from -87° to 177°, the
  rear-right one from 93° to 357°: between them, all round.
- **A plane at 0.17 m, in a groove.** 0.17 m clears the wheels' tops (0.15 m) and their arches
  (0.165 m), and stays under a 0.20 m test body. The groove, 0.03 m deep from 0.14 to 0.20 m,
  keeps the body out of the plane: a `gpu_lidar` renders visuals, so it would see the robot's own
  shell.
- **Who reads what.** Both costmaps' voxel layers and the collision monitor read `scan`,
  `scan_corner_fl` and `scan_corner_rr`. AMCL stays on `scan`: the map holds what crosses the
  puck's 0.34 m plane, and a scan at another height may show what the map does not hold.
- **Why voxel layers.** A costmap clears the cells a ray passes through and marks the cell where
  it ends. In a 2D layer, the puck's ray that passes over a 0.20 m box to the wall behind would
  clear the box's cell. A voxel layer keeps a column of 16 voxels of 5 cm per cell, and a ray
  clears only the voxels on its own 3D line. The corner lidars mark voxel 3 (0.15-0.20 m), the
  puck clears voxel 6 (0.30-0.35 m), so the low mark stays.
- **One stale scan stops the robot.** The monitor checks each source's age before it counts
  points. One scan older than its `source_timeout` of 0.5 s makes it stop the robot with the state
  `invalid source`, whatever the other two show. So a lidar that dies stops the robot, as it should.

Measured in stage S7, with a 0.07 m post 0.02 m from the outline, the points per scan from the
best lidar: 36, 97, 26, 14, 36, 97, 26, 14 at the 8 bearings, for the tall and the low post
alike. The puck saw the tall post only (13-27 points), never the low one. No lidar saw the robot
itself: 0 points within the outline + 0.01 m in 6,498 scans of each lidar over 316.5 m of driving.
AMCL did as before (largest errors on three survey drives 0.074, 0.069 and 0.075 m). The two
lidars cost 0.28 cores, under the 0.3 the plan allowed before going back to option A (P3-D18).

**Why industry does it.** Industrial AMRs often carry two safety scanners at diagonal corners,
for 360° from two devices, low enough to see a person's legs and a pallet's base.

### 6. Test bodies in Gazebo, and a case judged from its own bag

**What it is.** A *test body* is an obstacle that a tool puts into the running simulation for one
case, then takes away: a post (0.07 m across, 1.0 m or 0.20 m tall) or a box (0.40 x 0.40 m,
1.70 m tall as a pedestrian, or 0.20 m as a low box). `gz_world` makes them through Gazebo's own
services, not through ROS: `/world/warehouse/create`, `/set_pose` and `/remove`.

- **It waits for the change.** Gazebo's "true" only means it accepted the request. So `create()`
  returns once the model list has the name, `set_pose()` once the model stands at the new pose
  (within 1 mm and 1 mrad), each in about 0.1 s.
- **The bodies are visual only, and static.** A `gpu_lidar` renders visuals, so the lidars see a
  body; the physics engine does not, so a body never pushes the robot. Contact is computed from
  ground truth instead.
- **Every body is called `test_body_...`.** A case removes those an interrupted run left behind.

**How a case is judged.** Each case records its own MCAP bag (ROS 2's default bag format) and is
then judged from that bag by ground truth, not from the live topics:

| Case (stage) | What happens | Passes when |
|---|---|---|
| `coverage` (S7) | A post 0.02 m from the outline at 8 bearings, 1.0 m and 0.20 m tall | Every scan of one lidar holds at least 8 of its points |
| `turn_in_place` (S8a) | The same 16 posts; teleop turns at ±1.0 rad/s for 2 s each | The monitor stops the first turn command (one STOP), the yaw changes by at most 1°, no contact |
| `stopping` (S8b) | Teleop drives at a standing box at 0.3, 0.5 and 1.0 m/s ahead and 0.3 m/s back | The first zero within 0.25 s of the box entering the field; at least 0.02 m left; no contact |
| `dropped_box` (S8b) | During a Nav2 goal (1.0 m/s on open floor, 0.5 m/s in aisle 4) a box appears 0.02 m inside the active field, or 1.0 m beyond it | Inside: the first zero within 0.25 s, no contact. Beyond: no contact |
| `mux_override` (S5) | Teleop zeros through `twist_mux` during a goal | The robot stands within 0.8 s, Nav2 is back within 0.7 s, the goal succeeds |

The words in each case's result line:

- **entry:** when the body first lay inside the field of the newest command, by ground truth (a
  geometric overlap test, bisected to 0.1 ms).
- **seen:** from the entry until a scan showed the body.
- **command:** from the entry until the command that the monitor turned into a zero.
- **monitor:** the monitor's own delay for that command, matched by stamp.
- **reaction:** from the entry to the first zero on `cmd_vel`; the limit is 250 ms.
- **gap / least gap:** the distance from the outline to the body once the robot stands, and the
  smallest at any time.

Why from a bag (P3-D35): the monitor's state topic publishes only when the polygon's name changes
and keeps no history, so a STOP for a late scan and a STOP for the body look alike there. The bag
holds the commands before and after the monitor, the state messages and ground truth, and the
judgement reads all of them.

**One command for the whole acceptance** (stage S9). `safety_scenarios --all` runs `coverage`,
`turn_in_place`, `stopping`, `dropped_box` and then `mux_override` on one launch, with the robot
on open floor at x 16, y 6. Nav2 drives the robot back to its start pose between cases, and a
summary table ends the run ([exercise 7](#exercise-7-every-safety-case-at-once)).

### 7. Needed stops and nuisance stops

**What it is.** One field serves a whole band, so it is sized for the band's fastest command:
`fast` holds the sweep of 1.0 m/s turning at 1.0 rad/s. A slower command in the same band needs
less. So a STOP is one of two kinds:

- **needed:** at least one point lay within what the command itself needed (its own sweep until
  the robot stands, plus 0.05 m). Without the stop, the robot could have touched something.
- **nuisance:** every point lay beyond that, in the part of the field the command did not need.

**How it works here.** `nav_benchmark --with-scans` records every lidar's scans, and
`evaluate_navigation` then explains each STOP: when and where, the command and its band, per lidar
the points inside the field and the solid they lie on, and the verdict
([exercise 5](#exercise-5-the-safety-fields-and-a-stop-explained)). With the scans a benchmark bag
grows 17.9 MB a minute instead of 9.2.

In stage S9's 50 goals the monitor stopped the robot 6 times, for 0.04-0.40 s, 1.2 s in all. All
six were nuisance stops in band `fast`: every point lay 0.95-1.00 m ahead, on a wall, a pilaster
or a rack's end guard, while the command needed 0.58-0.87 m. They cost no goal; the plan accepts
such stops and counts them (R3-8). Why a smaller field does not remove them is
[problem 6](#6-short-stops-and-an-estimate-that-froze-the-robot).

## What happened

### Timeline

- **2026-11-12, the plan.** Revision 3 of the Phase 3 plan took in the owner's answers: two corner
  lidars, with the tote moved to Phase 4 (Q1 (C)); two keep-out masks that nest, served under a
  manager of their own (Q3 (a)); the fields sized for a 0.25 s reaction.
- **2026-12-06, S6a to S8a and the goal-end stage**, after Phase 3a's tag the same day.
  S6a generated the masks and `masks` (d60ce07). S6b gave them to Nav2 (3721a24) and found two
  open points in the clears; S6c fixed both with the guard and 100 ms clears (ae5eeb3)
  ([problems 1](#1-a-cleared-costmap-passed-on-30-ms) and [2](#2-clears-that-timed-out-after-20-ms)).
  S7 built revision C and `gz_world` (f64dd02). S8a gave each band its derivation and tried
  turning in place next to posts (75a4a94). The goal-end stage made `catch_all` take every command
  and accepted the turning at the goal (3d1cd8f)
  ([problems 4](#4-turning-back-and-forth-at-the-goal) and [5](#5-a-teleop-key-that-left-every-band)).
- **2026-12-12, S8b to S10.** S8b drove at boxes and dropped boxes in the robot's way, and
  explained every STOP (b9fbaf4). S8c tried a seventh band and took it back (d6fe2fe)
  ([problem 6](#6-short-stops-and-an-estimate-that-froze-the-robot)). S9 ran the acceptance:
  `--all`, the zones in the GIF, the benchmark and the GIF (481ccbf, f9d160c). Then these
  documents (S10).

### The problems, and what they taught

Each story is told as symptom → cause → fix → lesson.

#### 1. A cleared costmap passed on 30 m/s

- *Symptom:* in stage S6b's checks, `/robot1/speed_limit` once read 30.0 for 0.1 s. No zone has
  that limit: 30 is a mask value.
- *Cause:* found in Nav2 1.3.13's source, then measured. A clear of the local costmap (the trees'
  recoveries call one) resets every filter. The SpeedFilter keeps its mask through the reset, but
  its base, multiplier and percentage flag go back to 0, 1 and off until its info arrives again.
  If its next update comes first, a cell of 30 gives 30 x 1 + 0 = 30 m/s, and RPP takes any limit.
  Stage S6c cleared the local costmap whenever the robot drove faster than 0.1 m/s on a speed-mask
  cell: 22 of 88 clears published 30.0 or 50.0, for 0.086-0.101 s. RPP asked for up to 50 m/s.
  The velocity smoother's acceleration limit held the robot back, but it was still commanded
  0.350 m/s in the packing area (cap 0.3) and 0.575 m/s at aisle 2's south end (cap 0.5): 26
  commands and 67 ground-truth samples over a cap.
- *Fix:* `speed_limit_guard` ([concept 3](#3-the-speed-limit-a-margin-a-latency-and-a-guard)).
  After it, over 65 clears, `speed_limit_raw` carried 26 reset values, but `speed_limit` carried
  only 0.0, 0.3 and 0.5, and no command went over a cap. The guard adds at most 1 ms. Not taken: a
  percentage filter (the reset turns that flag off too), another mask encoding (the reset value is
  the mask value itself, at least 1 m/s whatever the encoding), a change to the trees (any node can
  call the clear service), a patch to Nav2.
- *Lesson:* a reset is part of the design. Ask what a component publishes in the moment after it
  is reset, and look for it in the running system, not only in the steady state.

#### 2. Clears that timed out after 20 ms

- *Symptom:* in S6b, 5 of 7 clears of the local costmap timed out in the trees, against none of
  80 before the filters.
- *Cause:* the filters made a clear slower. A local clear took 13.2-28.3 ms (medians 17.4 and
  18.5 ms over 153 calls), about 13 ms of it the filters' reset. A service node of the behaviour
  tree looks for its answer for 5 ms in each 10 ms tick, and fails at the tick after its timeout.
  With the default 20 ms it accepted only answers within about 15 ms: 77 of S6c's 88 local clears
  took longer.
- *Fix:* `server_timeout="100"` on the eight `ClearEntireCostmap` nodes of the two trees; the
  default for every other node stays 20 ms. 100 ms is over three times the slowest clear. A goal
  inside the forklift area, which fails with many recoveries, then ran 11 clears without a timeout.
- *Lesson:* work added to a service changes the timeouts of everyone who calls it. Time the service
  again after the change.

#### 3. A core that did not nest, and a margin counted twice

- *Symptom:* found on paper, while planning, before any mask existed. The plan's first draft sized
  the core from the unpadded corner radius (0.55 m). It also asked for each goal's circle to stay
  clear of the grown planning mask.
- *Cause:* with a 0.55 m core, a robot that the planner let stand at the core's edge could not turn
  in place without its padded corners reaching the controller mask: the masks did not nest. And
  the goal rule counted the margin twice. The planning mask is already grown by the turning radius,
  so asking the goal circle to clear it as well failed all three dock staging poses, which are
  fine.
- *Fix:* the core from the padded radius, the localization error and a cell's diagonal (0.65 m),
  and the nesting measured on the cells by `masks` (0.500 m against 0.456 m). The goal rule: the
  centre outside the core, the circle clear of the controller mask (P3-D31).
- *Lesson:* write each margin as the sum of what its reader does not see. Then check that two masks
  for two readers agree with each other, not only each with the zone.

#### 4. Turning back and forth at the goal

- *Symptom:* with the zones, some goals ended in a slow dance. The robot came within reach of the
  goal slowly, then turned in place back and forth until the progress checker failed after 10 s;
  the tree's recovery followed, and then the goal succeeded. It happened 6 times in 10 runs of
  goals 1-20, mostly at goals 2 and 7.
- *Cause:* the Rotation Shim checks the path's direction at every new path, once a second, and
  near the goal the point it checks is the goal itself. After a slow approach the robot stood
  almost on the goal, so the direction to it swung with every small move. The zones made slow
  approaches more common: goal 7 crawls in at 0.07-0.08 m/s under the staff crossing's limit.
- *Fix:* none; the turning is accepted (option (e)). The shim's `rotate_to_heading_once: true` was
  tried. Two runs of goals 1-20 had no episode with it (goal 2 happened to come in fast in both),
  but a targeted run of 28 goals still had 3 episodes, as many as without it, because each new
  path resets the shim's check whatever the setting. Worse, after teleop turned the robot round, Nav2 drove a forward loop of 0.72-1.01 m
  before it faced the goal, where `false` turns the robot in place. Such a loop does not fit in a
  1.6 m pick aisle. So `false` stays. In S9 it cost two progress failures in 50 goals (goals 26
  and 37); both goals then succeeded.
- *Lesson:* a fix that removes a symptom in the usual runs can add a worse one in an unusual case.
  Try the targeted case and the odd one (teleop, a recovery) before keeping it.

#### 5. A teleop key that left every band

- *Symptom:* found in S8a with teleop_twist_keyboard. After the 8th press of `e` or `q`
  (2.14 rad/s), or the 10th of `w` (1.30 m/s), a key's command matched no band. The monitor then
  kept the field of the command before: for example `rotate`'s 0.485 m, where 1.2 m/s needs 1.18 m
  ahead.
- *Cause:* teleop_twist_keyboard multiplies its speed or turn by 1.1 per press, without a limit,
  and `catch_all` covered only -1.25 … 1.25 m/s and ±2.05 rad/s. The plan's "the catch-all covers
  every command the mux can pass" did not hold for this tool.
- *Fix:* `catch_all`'s command range has no bounds since the goal-end stage. Its polygon stays as
  it was, sized for what the base carries out, because the base clamps every command to its
  limits. Measured: a post 1.10 m ahead, inside only `catch_all`'s field, stopped 1.5 m/s and
  2.5 rad/s commands on `cmd_vel_teleop` 21 ms after the first.
- *Lesson:* "every command" means every command any sender can send, not every command you expect.
  Size the field for what the base carries out, and let the band take anything.

#### 6. Short stops, and an estimate that froze the robot

- *Symptom:* since S7 the monitor stopped the robot 3-5 times in each run of goals 1-20, for
  0.06-0.46 s, nearly always at goals 12, 14, 16 and 19. They cost no goal.
- *Cause:* S8b recorded every lidar's scans and made `evaluate_navigation` explain each STOP
  ([concept 7](#7-needed-stops-and-nuisance-stops)). All 8 STOPs recorded with scans were in band
  `fast` (0.52-0.85 m/s): every point lay 0.95-1.00 m ahead, at the far end of the field, on a
  wall, a pilaster or a rack's end guard. None lay within what the command needed (0.61-0.83 m
  ahead). Nuisance stops: Nav2 drives those stretches slower and straighter than the 1.0 m/s turn
  that `fast` is sized for.
- *What was tried* (S8c): the owner asked for the best option, and plan §3.4's split of `fast` by
  turn rate was tried. A seventh band, `straight`, took 0.50-1.00 m/s at |ω| ≤ 0.2 rad/s, with a
  field 0.97 m ahead and 0.34 m to each side. In S8b's offline check it removed 7 of the 8 STOPs.
  On the robot it was safe: every safety case passed, and each of the 6884 fields the monitor
  published in the scenario bags was the field of the band that held the newest command. But it
  removed no STOP: 4 and 3 in two runs of goals 1-20, against 3-5 before.
- *Why the estimate was wrong:* the offline check put the recorded points into the smaller field
  at the pose where `fast` had stopped the robot. But with a smaller field the robot does not stop
  there. It drives on towards the wall, and the wall enters the smaller field a moment later. Any
  field for 1.0 m/s must reach 0.953 m ahead (0.32 + 0.25 + 0.333 + 0.05), turning or not, so
  `straight` was only 0.03 m shorter than `fast`.
- *Fix:* back to the six bands; the short stops are accepted and counted (option (a), plan R3-8).
  Left for Phase 4: (b) a band for 0.50-0.75 m/s reaching 0.81 m ahead, and (d) a slower approach
  to goals near walls.
- *Lesson:* an offline replay must replay what the robot would do next, not freeze it where it
  was. A change is judged on the robot.

#### 7. Other programs on the laptop, and void runs

- *Symptom:* load from outside the simulation hit several runs. In S8b a web browser took up to
  10.6 cores and 3 GB during a run of goals 21-40: the RTF fell to 0.260 over 2 s, and a scan came
  so late that the monitor stopped the robot as an `invalid source`. Two runs of the goal-end
  stage were slowed the same way, once with the held command age at 0.179 s. In S9 two repeats of
  the benchmark met up to 9 cores of other programs, and the held command age rose to 0.27 and
  1.12 s.
- *Cause:* the simulation shares the laptop with everything else. A busy CPU delays scans and
  commands; the monitor stops for a late scan, and the base brakes for an old command.
- *Fix:* Phase 3a's run rules ([Phase 3a report, problem 9](phase-03a-nav2-navigation.md#9-runs-disturbed-from-outside-and-the-run-rules)),
  plus one: wait for a quiet laptop before a measured run starts. A run that other work disturbs
  is void: driven again on a fresh launch, never judged. A short burst that `measure_load` records
  but that changes no check is reported, and the run counts. S9's benchmark met such a burst (4.94
  cores in one 2 s sample during goals 35-36, the RTF 0.762 then), with the held command age at
  most 0.083 s at the time; a second benchmark later, on a quiet laptop, gave the same results.
- *Lesson:* judge the machine as well as the robot. Repeat a disturbed run instead of explaining it
  away, and report a burst that changed nothing instead of hiding it.

#### 8. `drop_pack_1`: still open

- *Symptom:* Phase 3a's open point. From `pick_1_01` to `drop_pack_1` the robot approaches the
  packing counter at an angle, and the monitor held it for up to 19 s at a time. On 2026-11-28 the
  owner moved it to Phase 3b, to be settled with fields that follow the swept outline, and a
  staging pose as the fallback.
- *What happened:* Phase 3b explained and accepted the short stops of the frozen goal set
  (problem 6), but that drive was not driven again, and fields shaped like the sweep (option (f)
  in the `warehouse_navigation` README) were neither built nor checked. It is still open, and it
  is the owner's decision ([What comes next](#what-comes-next)).
- *Lesson:* a point moved to a later phase needs a stage of its own there, or it travels along
  undone.

### Things that look wrong but are not

- `ros2 topic echo /robot1/speed_limit` prints nothing while the robot stands, even inside a zone:
  the SpeedFilter publishes only when the limit changes, the guard only when the filter does, and a
  late subscriber does not get the last message.
- It prints `0.29999999329447746` and `0.4999999888241291` rather than 0.3 and 0.5: the multiplier
  0.01 travels as a float32 (`0.009999999776482582`), and the guard passes the filter's value on
  unchanged.
- The `SpeedLimit` message has a header with `frame_id: odom`: the local costmap's frame. Nothing
  reads it.
- The filter info messages have a zero stamp and an empty `frame_id`: the info server fills in
  neither, and the filters read only the type, the mask topic, the base and the multiplier.
- Right after the start, the local costmap logs `CostmapFilter: failed to get costmap frame (odom)
  transformation to mask frame (map)` for about half a second, until AMCL publishes its first
  `map -> odom`.
- After every clear of a costmap, each of its filters warns `New filter mask arrived from ...
  Updating old filter mask.`: the reset made it subscribe again, and the latched mask arrived once
  more. The mask is the same.
- After a clear with the robot in a speed zone, `speed_limit_guard` may warn `speed_limit_raw sent
  30 m/s, which is no zone limit ...: passed on 0.3 m/s`: the guard doing its job
  ([problem 1](#1-a-cleared-costmap-passed-on-30-ms)).
- `KeepoutFilter: Pose is in keepout zone, reducing cost override to navigate out.` after teleop
  drove the robot's centre onto a lethal cell of the controller mask: the filter lets RPP drive
  out ([concept 2](#2-masks-that-grow-and-two-that-must-nest)). It never appeared in a Nav2 run.
- A goal inside a keep-out zone, such as `navigate --pose 25.0 6.5 0` in the forklift area, fails
  with `208 NO_VALID_PATH` after about 22-24 s. Meanwhile the robot only turns in place: the trees
  run their recoveries (clear, turn, wait) before they give up.
- `stopping` reports negative reaction times, down to -48 ms: the first zero came before the box
  entered the field by ground truth. The lidars' 1 cm of noise puts a few of the box's points 1-2
  cm in front of its face, and four points are enough.
- In `dropped_box` the *least gap* can be smaller than the gap once the robot stands: after the
  stop, Nav2 turned the robot in place by 7-37°, and a corner swings 0.08 m further out than the
  front.
- In `dropped_box` with the box beyond the field in aisle 4, the tool cancels the goal after 15 s:
  the box blocks the aisle, and Nav2 waits in front of it.
- During `turn_in_place`, `diff_drive_controller` logs `Velocity command timed out. Braking.` once
  a second: the monitor stopped the turn, and after 1 s (`stop_pub_timeout`) it sends nothing at
  all.
- `coverage` prints the same count of points in every scan of a placement (`36-36`): a ray hits
  the post or misses it whatever the noise, which only moves the point along the ray.
- H1's first `ros2 lifecycle get` after the daemon was stopped may list only `/map_server`: the
  command starts a daemon, but lists the nodes itself after 0.5 s, before discovery has named
  them all. Run it again.
- At Ctrl-C launch reports `process has died` for both containers, `/filter_container` as well as
  `/robot1/nav2_container`, with exit code -11: they crash on the way out, as in Phase 3a. Some
  plain nodes report exit code -2: they stopped on the SIGINT itself. Every process still stops.
- In the GIF the trail slows before it reaches the amber of a speed zone: the GIF draws the zones'
  true polygons, and the speed mask reaches 0.70-0.80 m further.

## Measured results

Measured on the development laptop (i5-1335U, Intel Iris Xe, headless EGL rendering), in a clean
environment, in sim time, on mains with the performance power profile, alone on the laptop (or
with the bursts noted) and at the world's 1 ms physics step. The criteria are the Phase 3b
acceptance of the Phase 3 plan, which the plan's §5 holds.

| Acceptance criterion (Phase 3b) | Target | Measured (stage S9, 2026-12-12) | Status |
|---|---|---|---|
| Goals of the frozen set, zones loaded | at least 48 of 50 | 50 of 50 (`9 of 9 navigation checks pass`); a second run on a quiet laptop: 50 of 50 | met |
| Keep-out entries: the outline at its ground-truth pose over a zone of `layout.yaml` while a goal runs | none | none; the outline at least 0.61 m from the forklift area, 0.79 m from a dock bar's box, 0.81 m from the packer walkway | met |
| `ros2 topic info -v /robot1/speed_limit` | one publisher (`speed_limit_guard`), one subscriber (`controller_server`) | one and one (H9 (d)) | met |
| Speed while the centre is in a speed zone | commanded at most the cap, ground truth within 0.02 m/s of it | 9 of 10 zones entered, 35 times; none over its cap, by command or by ground truth | met |
| A pedestrian box or a low box appearing just inside the active field during navigation | the first zero on `cmd_vel` within 0.25 s of sim time, no contact | 71-141 ms in 8 cases (tall and low, 1.0 m/s on open floor, 0.5 m/s in aisle 4); the least gap 0.099 m | met |
| Turning in place with a post between the outline and the swept circle, 8 sectors, a 1.0 m and a 0.20 m post (unloaded) | stops on the first command in each | 16 of 16 placements: one STOP 11-22 ms after the first command, yaw change 0.000°, no contact | met |
| Coverage (revision C, unloaded): all 8 bearings | at least 8 points from one lidar, 1.0 m and 0.20 m posts | at least 14 points at every placement | met |
| The wiring, read back by hand | H1-H10 print the README's values | all ten; H1 at its second try ([Things that look wrong](#things-that-look-wrong-but-are-not)) | met |
| Held command age while the robot is commanded to move | as in Phase 3a: under 0.12 s for 99.9 %, never over 0.15 s, no base timeout | p99.9 0.082 s, at most 0.086 s; no base timeout while moving | met |
| Real-time factor | mean at least 0.95 | 0.998 (0.946 over the worst 10 s) | met |
| GIF | a detour round a keep-out zone and slowing in a speed zone, at most 3 MB | `docs/media/phase-03b-zones.gif`: 237 frames of 640 x 489 px, 0.14 MB | met |

The two benchmark runs of all 50 goals, each on a fresh launch with the robot at its spawn,
recorded with every lidar's scans:

| Run | Goals | STOPs (all nuisance) | Progress failures | Held command age p99.9 / max | RTF (worst 10 s) | Cores: Gazebo / `nav2_container` / run | AMCL error mean / P95 / max |
|---|---|---|---|---|---|---|---|
| S9 | 50 of 50 | 6, for 0.04-0.40 s | 2, at the goal end | 0.082 / 0.086 s | 0.998 (0.946) | 1.38 / 1.36 / 4.43 | 0.027 / 0.053 / 0.084 m |
| S9 check, quiet laptop | 50 of 50 | 7, for 0.04-0.60 s | 1, at the goal end | 0.082 / 0.083 s | 0.998 (0.900) | 1.39 / 1.37 / 4.46 | 0.027 / 0.054 / 0.086 m |

- **Goals:** the S9 run took 1427.3 s of goal time and 698.9 m of driving; Phase 3a's runs of the
  same goals took 1038.5-1041.0 s without zones. By ground truth the robot stopped 0.061 m from its
  goals on average, at most 0.129 m.
- **Zones:** the robot entered every speed zone but aisle 3's south segment. `speed_limit`
  carried 111 messages for the 35 entries.
- **Commands:** the held command age was 0.070 s at the median over 28,793 moving commands. The
  monitor's delay was 20 ms at the median, 31 ms at p99 and 35 ms at most.
- **STOPs:** at goals 12, 14, 16, 19, 40 and 43; the monitor held the robot for 1.2 s of 1427 s.
- **AMCL** (information): no pose of 2967 reached 0.10 m; Phase 3a's three runs had reached 0.090,
  0.104 and 0.0997 m. The corner lidars do not feed AMCL, so the margin is the same thin one, this
  time not crossed.
- **The burst:** during goals 35-36 other programs took 4.94 cores in one 2 s sample (RTF 0.762);
  no check felt it, so the run counts, and the quiet second run confirms it
  ([problem 7](#7-other-programs-on-the-laptop-and-void-runs)).

`safety_scenarios --all --runs 2`, on one fresh launch with the robot at x 16, y 6, unloaded:
5 of 5 cases and 207 of 207 checks in 21 min 47 s, with 130 MB of bags.

| Case | Checks | Parts | Numbers |
|---|---|---|---|
| `coverage` | 17 of 17 | 16 placements | at least 14 of the post's points per scan from the best lidar (limit 8) |
| `turn_in_place` | 65 of 65 | 16 placements | STOP 11-22 ms after the first turn command; yaw at most 0.000°; clearance at least 0.0200 m |
| `stopping` | 65 of 65 | 16 cases | reaction -48 to +54 ms (limit 250); gap standing 0.202-0.346 m |
| `dropped_box` | 57 of 57 | 16 cases | inside: reaction 71-141 ms (limit 250), 33-104 ms of it until a scan showed the box; gap standing 0.157-0.251 m, least gap 0.099 m. Beyond: least gap 0.216 m |
| `mux_override` | 3 of 3 | 1 goal | stood 0.72 s after the first zero (limit 0.8); Nav2 back 0.52 s after the last (limit 0.7); goal succeeded |

Additional numbers, by stage:

- **The masks** (S6a): the counts and margins of [concept 2](#2-masks-that-grow-and-two-that-must-nest);
  two `generate` runs, and a write into an empty folder, gave the same bytes. A separate decoder
  that follows map_server's own code read every cell back to the intended value. The cell hashes:
  `keepout_global` 810b95aa…, `keepout_local` d55f7111…, `speed` 480cfe1a…
- **The filters** (S6b): H1 listed 20 lifecycle nodes `active [3]` 17 s after the launch.
  `navigate --pose 25.0 10.25 0` succeeded in 48.6 s over 28.4 m, with `speed_limit` 0.3 at the
  packing area and the staff crossing and 0.5 three times at aisle ends. Goals 1-20: 20 of 20 in
  616.3 s, against 447.6 s without zones (S5), over the same 316.2 m. `filter_container` used
  0.42 cores.
- **The clears** (S6c): before the guard, 22 of 88 clears let 30 or 50 m/s through; after it, none
  of 65. A local clear took 13.2-28.3 ms.
- **Revision C** (S7): `scan_corner_fl` 9.998 Hz, `scan_corner_rr` 9.990 Hz, `scan` 9.983 Hz; 0
  self-hits standing (131 scans of each lidar) and driving (6,498 scans each); AMCL on three survey
  drives 0.074, 0.069 and 0.075 m at most, pooled P95 0.050 m (0.053 m before); 4.15 cores for
  goals 1-20 against a mean of 3.87 before, 0.28 more (Gazebo 0.16, `nav2_container` 0.07, the
  bridges 0.02).
- **The fields and turning in place** (S8a): every spare 0 m or more (`rotate` 0.018 m, the least
  `aisle`'s rear, 0.0001 m); `turn_in_place` 65 of 65 checks in each of two runs, STOP 11-29 ms
  after the first turn command. Goals 1-20 twice: 20 of 20, with 4 and 5 STOPs, all in `fast`,
  each within 0.1 m of a stop before S8a.
- **The goal end** (goal-end stage): the post 1.10 m ahead stopped 1.5 m/s and 2.5 rad/s 21 ms
  after the first command. The final configuration, goals 1-20: 20 of 20 in 600.7 s, no turning
  episode, 4.14 cores.
- **Stopping and dropped boxes** (S8b): `stopping` 65 of 65, the first zero -25 to +54 ms after the
  entry, the monitor's delay 10-31 ms, stops of 0.02-0.03, 0.07-0.09 and 0.32-0.38 m from 0.3, 0.5
  and 1.0 m/s, gaps 0.196-0.356 m. `dropped_box` 57 of 57: inside, 67-142 ms (38-101 ms until a
  scan showed the box, up to 49 ms until the next command, then the monitor's 11-31 ms), gaps
  0.158-0.257 m, least gaps 0.098-0.167 m; beyond, no contact (least gap 0.246 m). Goals 21-40,
  first driven with the zones, the corner lidars and the fields: 20 of 20, 1 STOP.
- **The straight band** (S8c): [problem 6](#6-short-stops-and-an-estimate-that-froze-the-robot).
- **The GIF** (S9): both goals succeeded, after 51.9 s and 26.6 s, 44.3 m in all, with no STOP;
  237 frames, 25.9 s of playback, made in 3.4 s; rendered twice, the same bytes. The runs of S9
  wrote 784 MB of bags, 209 MB of them for a first benchmark attempt stopped in goal 25.

Every number above comes from a stage's measured section in the
[`warehouse_system_tests` README](../../src/warehouse_system_tests/README.md#phase-3b-acceptance-runs-stage-s9)
(stages S6b-S9, with `--all` under
[Every case on one launch](../../src/warehouse_system_tests/README.md#every-case-on-one-launch---all)),
the [`warehouse_layout` README](../../src/warehouse_layout/README.md#the-keepout-and-speed-masks)
(S6a), the [`warehouse_navigation` README](../../src/warehouse_navigation/README.md#three-scans-revision-c)
(S7's AMCL drives, S8c) and the dated rows of the
[log](../PROJECT_STATUS.md#ideas-and-decisions-log).

### What was not verified

- **The windowed views.** RViz's displays of the masks and the active field (`nav.rviz`) and
  Gazebo's window with the test bodies were not looked at; every run was headless.
- **The loaded robot.** No tote exists yet. The loaded `coverage` and `turn_in_place` cases, AMCL
  with the tote hiding about 98° of the puck's view, and the scan self-filter come with the tote in
  Phase 4.
- **`drop_pack_1`.** Not driven again ([problem 8](#8-drop_pack_1-still-open)).
- **Teleop by hand.** teleop_twist_keyboard's bands were worked out by `safety_fields`, and one
  case was measured (1.5 m/s and 2.5 rad/s against a post); nobody drove the keys on a desktop.
- **A dead lidar.** The `invalid source` stop was not provoked on purpose. It happened once by
  accident, in S8b's void run, when other load delayed a scan.
- **Other robots as obstacles** (Phase 9): the corner lidars should see their 0.30 m bodies; not
  tried.
- **The options left for Phase 4** against the short stops: (b) a band for 0.50-0.75 m/s, (d) a
  slower approach to goals near walls, and (f) fields shaped like the sweep.

## Try it yourself

Each exercise lists the commands and what you should see. Numbers from a simulation differ a
little from run to run; the ones below were measured on the development laptop on 2026-12-12,
while another program kept part of it busy.

### Before you start

1. **The dependencies.** Phase 3b adds no system package: the filters, their servers and the
   collision monitor came with Nav2 in Phase 3a. If you skipped that step (needs `sudo`):

   ```bash
   source /opt/ros/jazzy/setup.bash
   cd ~/warehouse_ws
   rosdep install --from-paths src --ignore-src -y
   ```

2. **Use the clean shell** `wh_shell` from the
   [Phase 1 report](phase-01-robot-description.md#before-you-start). Every command below runs in
   such a shell, from `~/warehouse_ws`; exercises that need several terminals need `wh_shell` in
   each. The safety cases move bodies in Gazebo, so a second terminal must have the simulation's
   `GZ_PARTITION` as well as its `ROS_DOMAIN_ID`; a terminal opened the same way has both.
3. **Build and source:**

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ros2 daemon stop
   mkdir -p bags
   ```

   `colcon build` ends with `Summary: 7 packages finished`.
4. **Keep the laptop quiet** for the runs
   ([problem 7](#7-other-programs-on-the-laptop-and-void-runs)): on mains, browsers closed, and no
   other simulation:

   ```bash
   powerprofilesctl get        # performance
   pgrep -af "[g]z sim"        # prints nothing: no other Gazebo runs
   ```

### Exercise 1: the masks and their margins

No simulator needed:

```bash
ros2 run warehouse_layout masks --report
```

It works each margin out from its inputs, then describes each mask:

```text
Margins: how far each mask reaches beyond its zones
  core        padded corner radius 0.456 + localization 0.100 + cell diagonal 0.071 = 0.627 m, rounded up to a whole cell: 0.65 m
  ramp        0.30 m beyond the core, to 0.95 m: the planning mask falls from 99 to 1
  controller  localization 0.10 m
  speed 0.3   braking (1.0² - 0.3²) / (2 x 1.0) 0.455 + latency 1.0 x 0.20 0.200 + localization 0.100 = 0.755 m, rounded up: 0.80 m (mask value 30)
  speed 0.5   braking (1.0² - 0.5²) / (2 x 1.0) 0.375 + latency 1.0 x 0.20 0.200 + localization 0.100 = 0.675 m, rounded up: 0.70 m (mask value 50)

Masks, on the layout's grid (0.05 m cells, south-west corner (-2.2, -2.7)); generate writes them into src/warehouse_navigation/masks/
  keepout_global  planning keepout mask, scale mode: 53,700 cells at 100, 9,192 cells at 1-99
                  grid: resolution 0.05000000074505806 (0.05 as a float32), width 636, height 428, origin (-2.2, -2.7, 0.0)
                  cells sha256 810b95aad433faa95cc013bc85166a8c5870e62cb334a94ee1e2f59076ff3dad
  keepout_local   controller keepout mask, trinary mode: 36,384 cells at 100
  ...
  speed           speed mask, scale mode: 23,802 cells at 30, 55,040 cells at 50
                  cells sha256 480cfe1a06faa30df43f212621442732352f977e55f6fd309232c36dec3bc5bf
```

(shortened). Then come the 46 poses of the location registry, nearest a keep-out zone first, and
the nine rules:

```text
  pose            kind         nearest keepout    distance centre-to-core circle-to-controller  goal rule
  dock_1_docked   dock_docked  dock_1_bar_keepout    0.270         -0.380               -0.436  docking only
  ...
  dock_1_staging  dock_staging dock_1_bar_keepout    0.970         +0.320               +0.264  PASS
  ...
[PASS] the keepout masks nest: from any cell outside the core the robot turns in place clear of the controller mask: smallest gap 0.500 m >= padded corner radius 0.456 m (0.044 m to spare)
...
9 of 9 mask rules pass
```

Questions to answer from it:

- Why is the planning margin 0.65 m but the controller margin only 0.10 m? (The planner checks
  only the centre, so its mask carries the turning radius; the controller checks the outline
  itself. [Concept 2](#2-masks-that-grow-and-two-that-must-nest).)
- `dock_1_docked` fails both distances. Why is that fine? (Only the docking server drives there,
  in Phase 5; a goal for Nav2 never does.)
- Where does the 0.455 in the 0.3 m/s line come from? (The braking from 1.0 to 0.3 m/s at
  1.0 m/s²: (1.0 − 0.09) / 2.)

Now draw the masks over the SLAM map:

```bash
ros2 run warehouse_layout masks --overlay /tmp/masks.png
```

It prints the rules again and `wrote /tmp/masks.png` (about 0.3 MB). Open it in an image viewer:
the keep-out masks over the map (the core, the ramp, the controller mask), the speed mask, and a
close-up of a dock with the goal circles of its staging pose.

### Exercise 2: change a zone

No simulator needed. Make the staff crossing a 0.5 m/s zone, in a copy of the sources so that
your tree stays as it is:

```bash
rm -rf /tmp/zone_try && cp -r src /tmp/zone_try
sed -i 's/{id: staff_crossing, limit: 0.3,/{id: staff_crossing, limit: 0.5,/' /tmp/zone_try/warehouse_layout/config/layout.yaml
ros2 run warehouse_layout masks --src /tmp/zone_try
```

`masks` judges the committed masks against the edited layout:

```text
[PASS] speed mask: limit x 100 within each speed zone's margin, the lower where two meet, 0 elsewhere: 30 in 9,088 cells (1 zone at 0.3 m/s, grown 0.80 m); 50 in 69,030 cells (9 zones at 0.5 m/s, grown 0.70 m); no cell where two limits meet
[FAIL] the six files are current, and load as these values with no unknown cell: warehouse_navigation/masks/: 3 masks read back with map_server's rule (32-bit floats)
    - /tmp/zone_try/warehouse_navigation/masks/speed.pgm is out of date: run `ros2 run warehouse_layout generate`
    - /tmp/zone_try/warehouse_navigation/masks/speed.yaml: 14,714 cells load as another value than intended
...
8 of 9 mask rules pass
```

and exits with 1. Where do the 14,714 cells come from? The 0.3 m/s cells drop from 23,802 to
9,088: 14,714 cells that held 30 should now hold 50 (within 0.70 m of the crossing) or 0 (the ring
from 0.70 to 0.80 m). Now generate the files again, and check:

```bash
ros2 run warehouse_layout generate --src /tmp/zone_try
ros2 run warehouse_layout masks --src /tmp/zone_try --report | grep -E 'speed|sha256|rules pass'
```

`generate` lists every file it owns: it `wrote` the location registry (it lists each zone's
limit) and `speed.pgm`, and left the other seven `unchanged`, among them both keep-out masks. Then
`masks` prints `9,088 cells at 30, 69,030 cells at 50`, the same two keep-out hashes as in
exercise 1, a new speed hash, `311023831c51385dd3e3a0280f2a45559aede63e7f4191799838d7bc1fcee9c4`,
and `9 of 9 mask rules pass`. Your own tree is untouched:

```bash
ros2 run warehouse_layout generate --check
```

prints that all 9 generated files are current, and exits with 0. To change a zone for real, the
same steps run on `src/`: edit `layout.yaml`, run `preview` and look at the picture, `generate`,
`masks --report`, build, run H9 on the running system, and commit `layout.yaml` together with the
generated files (the `warehouse_navigation` README's
[Change a zone](../../src/warehouse_navigation/README.md#change-a-zone)).

### Exercise 3: the filter servers alone, and a mask's hash

No Gazebo and no robot: the six servers are map servers and info servers, nothing more. Serve the
masks of exercise 2's copy. Terminal 1:

```bash
ros2 launch warehouse_navigation costmap_filters.launch.py masks:=/tmp/zone_try/warehouse_navigation/masks
```

Within about a second `lifecycle_manager_filters` logs `Managed nodes are active`. Terminal 2:

```bash
ros2 lifecycle get
```

Six lines, `/keepout_global_info_server: active [3]` to `/speed_mask_server: active [3]` (run it
again if it prints nothing). Now hash what the servers publish, as check H9 does:

```bash
Q='--qos-durability transient_local --qos-reliability reliable'
for M in /keepout_global_filter_mask /keepout_local_filter_mask /speed_filter_mask; do ros2 topic echo --once --field data $Q $M | grep -oE -- '-?[0-9]+' | sha256sum; done
ros2 topic echo --once $Q /speed_filter_info
```

The three hashes are `810b95aa…`, `d55f7111…` and `311023831c51…`: the edited copy's speed mask,
equal to exercise 2's report, not the committed `480cfe1a…`. That is H9's point: the servers
publish whatever files they are given, and only the hash tells you which. `$Q` asks for the
publishers' QoS: an info server sends its message once, and only a transient local subscription
still gets it. The info message:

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

Stop terminal 1 with Ctrl-C. Launch reports `process has died [... exit code -11 ...]` for
`filter_container` ([Things that look wrong](#things-that-look-wrong-but-are-not)).

### Exercise 4: the speed limit, and a goal inside a zone

About 5 minutes, Gazebo. Terminal 1:

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false
```

The launch log shows `speed_limit_guard` start with `Waiting for the speed filter info on
/speed_filter_info`, then `Zone limits from /speed_filter_mask: 0.3, 0.5 m/s`. Terminal 2, once
`ros2 lifecycle get` prints 20 lines ending in `active [3]` (H1):

```bash
ros2 topic info -v /robot1/speed_limit
```

Shortened:

```text
Publisher count: 1
Node name: speed_limit_guard
Node namespace: /robot1
Topic type: nav2_msgs/msg/SpeedLimit
Endpoint type: PUBLISHER
  Reliability: RELIABLE
  Durability: VOLATILE
Subscription count: 1
Node name: controller_server
Node namespace: /robot1
...
```

One publisher and one subscriber: the acceptance's wiring. Terminal 3, before the robot moves:

```bash
ros2 topic echo /robot1/speed_limit
```

Terminal 2: send the robot from the spawn to the corridor between the forklift area and the
machinery:

```bash
ros2 run warehouse_ops navigate --pose 25.0 10.25 0
```

It ended `pose (25, 10.25, 0): SUCCEEDED after 48.2 s, the robot 0.11 m and 0.09 rad from pose
(25, 10.25, 0) by Nav2's last feedback`. Terminal 3 printed eight messages, each with `percentage:
false`; their limits and sim times:

```text
0.29999999329447746   44.9 s   the packing area's margin
0.0                   64.8 s
0.4999999888241291    66.2 s   an aisle end's margin
0.0                   66.4 s
0.4999999888241291    69.1 s   another aisle end
0.0                   69.2 s
0.29999999329447746   71.7 s   the staff crossing's margin
0.0                   73.9 s
```

The path differs a little from run to run, so the aisle ends it crosses do too (S6b's drive
crossed three). Now a goal inside the forklift area:

```bash
ros2 run warehouse_ops navigate --pose 25.0 6.5 0
```

It ended `pose (25, 6.5, 0): FAILED after 22.4 s, error code 208 NO_VALID_PATH (planner), no error
message` and exit code 1, after 15 recoveries. The robot turned in place but never drove towards
the zone: the goal lies in a core, so Smac finds no path. Leave the simulation running for
exercise 5.

### Exercise 5: the safety fields, and a STOP explained

First the fields, no simulator needed:

```bash
ros2 run warehouse_description safety_fields
```

Next to its inputs and the three scans the monitor reads, it prints what each band needs, its
polygon and the spare:

```text
                                             need                   polygon                spare
 #  band       v [m/s]        ω [rad/s]       front    rear    |y|   front    rear    |y|   front    rear    |y|
 1  rotate     -0.05 … 0.05   -2.05 … 2.05    radius 0.463           radius 0.481           radius 0.018
 2  reverse    -0.30 … -0.05  -1.00 … 1.00    0.427  -0.542  0.417   0.430  -0.550  0.420   0.003   0.008  0.003
 3  slow       0.05 … 0.30    -1.00 … 1.00    0.542  -0.427  0.417   0.550  -0.430  0.420   0.008   0.003  0.003
 4  aisle      0.30 … 0.50    -1.00 … 1.00    0.642  -0.370  0.441   0.650  -0.370  0.450   0.008   0.000  0.009
 5  fast       0.50 … 1.00    -1.00 … 1.00    0.997  -0.369  0.549   1.000  -0.370  0.550   0.003   0.001  0.001
 6  catch_all  -inf … inf     -inf … inf      1.183  -0.551  0.870   1.190  -0.560  0.880   0.007   0.009  0.010
```

and, for each kind of sender, the bands its commands select and `in no band: none`. Now drive two
goals of the frozen set with every lidar recorded, on the simulation of exercise 4 (terminal 2):

```bash
ros2 run warehouse_system_tests nav_benchmark --from 11 --goals 2 --with-scans --out bags/stops
ros2 run warehouse_system_tests evaluate_navigation bags/stops
```

The benchmark drives goals 11 and 12 from wherever the robot stands (both succeeded, in 11.6 s
and 52.0 s). Goal 12 lies 0.89 m from the west wall, and the robot drives at the wall in band
`fast`.
`evaluate_navigation` printed `9 of 9 navigation checks pass`, and explained the one STOP:

```text
  goal 12: STOP 'velocity_fields' at 213.99 s, for 0.14 s; at x -0.43, y -1.13, heading -169.4 deg
    command v 0.642 m/s, w -0.048 rad/s: band fast, field x -0.37..1.00, y -0.55..+0.55; the command itself needs x -0.37..0.67, |y| up to 0.30 (its sweep + the stop margin)
    lidar_corner_fl: 10 points in a scan 87 ms old, x 0.97..1.00, y -0.53..-0.40, 0.70 m from the outline; nearest solid wall_west (wall) (0.00 m); 0 within the need
    lidar_corner_rr: 6 points in a scan 87 ms old, x 0.97..1.00, y -0.54..-0.40, 0.70 m from the outline; nearest solid wall_west (wall) (0.00 m); 0 within the need
    lidar_front: 11 points in a scan 87 ms old, x 0.98..0.99, y -0.54..-0.43, 0.70 m from the outline; nearest solid wall_west (wall) (0.00 m); 0 within the need
    why: all 27 points lie beyond what this command needs: a nuisance stop, the field is as large as the band's fastest command (1 m/s, 1 rad/s) needs
```

Read it with [concept 7](#7-needed-stops-and-nuisance-stops): at 0.64 m/s the robot needed 0.67 m
ahead, and the wall's points lay 0.97-1.00 m ahead, at the far end of `fast`'s field. Goal 12
stopped like this in most runs since S7; in yours it may not stop at all. The same output judges
the zones: no keep-out entry, the packing area entered once at 0.30 m/s by command and by ground
truth. Stop the simulation with Ctrl-C in terminal 1.

### Exercise 6: a post the puck cannot see, and a dropped box

About 5 minutes, Gazebo. The safety cases need the robot on open floor, so start it at x 16, y 6
(terminal 1):

```bash
ros2 launch warehouse_bringup sim.launch.py world:=warehouse navigation:=true gz_gui:=false rviz:=false x:=16 y:=6 yaw:=0
```

Terminal 2, once H1 shows 20 lines `active [3]`: a 0.20 m post 0.375 m behind the robot's centre,
lower than the puck's plane:

```bash
ros2 run warehouse_system_tests safety_scenarios coverage --bearing 180 --height low --out bags/coverage
```

About 12 s:

```text
  180_low: the 0.20 m post at (-0.375, +0.000) m from the robot, 0.375 m out (x 15.625, y 6.000 in the world)
[PASS] 180 deg, low post (0.20 m): at least 8 of its points in the 0.48 m circle in every scan of one lidar: lidar_corner_rr 36 at least; the post's points per scan: lidar_front 0-0 in 38 scans, lidar_corner_fl 0-0 in 38 scans, lidar_corner_rr 36-36 in 38 scans
[PASS] Gazebo's model list is back to the world's own models: 33 models
coverage: PASS (2 of 2 checks)
```

The puck (`lidar_front`) and the front-left lidar see nothing; the rear-right lidar sees 36 points
in every scan. Without revision C this post would be invisible. Now a pedestrian box that appears
0.02 m inside the `fast` field while Nav2 drives at 1.0 m/s:

```bash
ros2 run warehouse_system_tests safety_scenarios dropped_box --speed 1.0 --height tall --appear inside --out bags/dropped
```

About 40 s. Nav2 drives the robot to its run-up, sends it east along y 6.0, and once it drives
0.95 m/s or more in `fast`, the box appears 0.98 m ahead of `base_footprint`. Shortened:

```text
  case                   band v [m/s] seen [ms] reaction [ms] command [ms] monitor [ms] med/max [ms] stop [m] gap [m] least [m]
  open_floor_tall_inside fast    1.00        94           165          144           21        19/33     0.50   0.164     0.164 PASS
...
dropped_box: PASS (6 of 6 checks)
```

Read the row with [concept 6](#6-test-bodies-in-gazebo-and-a-case-judged-from-its-own-bag): a scan
showed the box 94 ms after it appeared; the next command reached the monitor 50 ms later (144 ms
after the entry); the monitor turned it into a zero 21 ms after that, 165 ms after the entry, under
the 250 ms limit. The robot stood 0.50 m on, 0.164 m from the box. The acceptance runs measured
71-141 ms; here both waits fell near their worst. A lidar scans every 100 ms and Nav2 commands
every 50 ms, so the two waits can add up to about 150 ms, and with the monitor's delay (at most
35 ms measured) to about 190 ms: still inside the 0.25 s budget, which is what its margin is for.
Leave the simulation running for exercise 7.

### Exercise 7: every safety case at once

About 2 minutes, the simulation of exercise 6. One placement or case of each, on one launch:

```bash
ros2 run warehouse_system_tests safety_scenarios --all --bearing 0 --height low --speed 1.0 --appear inside --runs 1 --out bags/all_quick
```

Between cases Nav2 drives the robot back to where it started (`there already` when it stands
there). The run ends with the summary table:

```text
Summary: 5 of 5 cases pass
  case           stage  checks  parts           verdict  numbers
  coverage       S7     2/2     1/1 placements  PASS     the post's points per scan from the best lidar: at least 35 (limit 8)
  turn_in_place  S8a    5/5     1/1 placements  PASS     STOP 22-22 ms after the first turn command; yaw at most 0.000 deg (limit 1); clearance at least 0.0200 m
  stopping       S8b    5/5     1/1 cases       PASS     reaction 54 to 54 ms (limit 250), gap standing at least 0.296 m (limit 0.02), least gap 0.296 m
  dropped_box    S8b    6/6     1/1 cases       PASS     inside: reaction 109 to 109 ms (limit 250), gap standing at least 0.215 m (limit 0.02), least gap 0.133 m
  mux_override   S5     3/3     1 goal          PASS     stood 0.70 s after the first zero (limit 0.8); Nav2 back 0.51 s after the last (limit 0.7); goal SUCCEEDED
```

and exit code 0. The whole acceptance is the same command with `--runs 2` and no other option:
every placement and case, about 22 minutes, 130 MB of bags; stage S9's table is in
[Measured results](#measured-results). Stop the simulation with Ctrl-C.

## Pitfalls and lessons

The problem stories above each end with their lesson. These are the everyday pitfalls:

- **Never edit a mask by hand.** Edit `layout.yaml` (or the robot's size or Nav2's limits), then
  `generate`, `masks --report` and H9 on a running system. Its hashes must equal the report's.
- **Keep Nav2's top speed and braking in step** in `robot.yaml`'s `operating_limits` and the
  velocity smoother's `max_velocity[0]` and `max_decel[0]`; `generate` refuses while they differ.
- **Every filter topic is absolute.** A relative `filter_info_topic` resolves under the costmap
  node, where nothing publishes. The costmap then runs without the zones, and only a warning,
  `Filter mask was not received`, tells you; look for the three `Received filter mask` lines.
- **Nothing but the guard publishes on `speed_limit`.** RPP takes any value it receives; a stray
  publisher there is a speed limit nobody checks.
- **Read the limit on `speed_limit`, not `speed_limit_raw`.** After a clear the raw topic may carry
  a reset value for one update.
- **Drive a robot out of a core by hand, slowly.** Nav2 answers `START_OCCUPIED` while its centre
  stands in one.
- **Start the safety cases on open floor** (`x:=16 y:=6 yaw:=0`), in the simulation's
  `GZ_PARTITION`, and leave the bodies to the tool: it removes any `test_body_...` it finds.
- **A field follows the command, not the speed.** To explain a STOP, look at the command's band,
  and record the scans (`--with-scans`) so that `evaluate_navigation` can name the points.
- **Replay the approach, not a frozen pose,** when you estimate what a smaller field would change.
- **Keep the laptop quiet,** repeat a disturbed run on a fresh launch, and report a burst that
  changed nothing.

## Glossary

Terms from earlier phases are in the [Phase 3a glossary](phase-03a-nav2-navigation.md#glossary)
(Nav2, costmap, the collision monitor, the held command age, RTF) and the
[Phase 2 glossary](phase-02-warehouse-world.md#glossary) (map server, transient local, lifecycle
manager) and the [Phase 1 glossary](phase-01-robot-description.md#glossary) (EKF,
ground truth).

| Term | Meaning |
|---|---|
| blind sector | A direction round the robot in which no sensor sees an obstacle of a given height at a given distance |
| catch_all | The last band: it takes every command, with a field sized for what the base can carry out |
| cells sha256 | The SHA-256 of a mask's cell values, one per line; `masks --report` prints it, and H9 computes it from the published mask |
| controller mask | `keepout_local`: each keep-out zone grown by 0.10 m, read by the local costmap's KeepoutFilter |
| core | The lethal part of the planning mask: each keep-out zone grown by 0.65 m |
| corner lidar | `lidar_corner_fl` and `lidar_corner_rr`: 264° lidars at two diagonal corners, scan plane 0.17 m |
| costmap filter | A costmap plugin that changes the costmap or the robot's behaviour where a mask says so |
| entry | The moment a test body first lies inside the field of the newest command, by ground truth |
| filter info | The `CostmapFilterInfo` message that tells a filter its type, its mask topic, a base and a multiplier |
| filter info server | `nav2_map_server::CostmapFilterInfoServer`: publishes one filter info message, latched |
| `filter_container` | The system-scope process that holds the six filter servers and `lifecycle_manager_filters` |
| gap, least gap | The distance from the outline to a test body once the robot stands, and the smallest at any time |
| goal circle | The 0.556 m circle round a goal pose (padded corner radius plus 0.10 m) that must be clear of the controller mask |
| groove | The 0.03 m deep recess round the body from 0.14 to 0.20 m, where the corner lidars' plane runs |
| `gz_world` | The module of `warehouse_system_tests` that creates, moves and removes test bodies through Gazebo's services |
| `invalid source` | The collision monitor's stop when a source's newest message is older than its `source_timeout` (0.5 s here) |
| keep-out zone | An area of `layout.yaml` the robot must never enter: six here, among them a box round each dock bar |
| KeepoutFilter | The costmap filter that makes the cells its mask marks lethal |
| latched | A topic whose last message waits for late subscribers: reliable, transient local, depth 1 |
| mask | A grid in map_server's format whose cell values tell a filter what to do there |
| mask server | `nav2_map_server::MapServer` pointed at a mask: publishes it as an `OccupancyGrid` |
| monitor delay | The collision monitor's own time for one command: receive on `cmd_vel` minus receive on its input, for the same stamp |
| needed stop | A STOP with at least one point within what the command itself needed |
| nesting | The rule that from any cell outside the core the robot can turn in place clear of the controller mask |
| nuisance stop | A STOP whose points all lie beyond what the command needed, in the part of the field sized for the band's fastest command |
| `override_lethal_cost` | A KeepoutFilter option: with the robot's centre on a lethal cell, it lowers the zone's cost so the robot can drive out; on the controller mask only |
| planning mask | `keepout_global`: the core and the ramp, read by the global costmap's KeepoutFilter |
| puck | The robot's main 360° lidar on the deck, `lidar_front_link`; its scan plane is at 0.34 m and AMCL uses only its scan |
| ramp | The planning mask's values 99 down to 1 over 0.30 m beyond the core, which keep paths off it |
| reaction time | From an obstacle's entry into the field to the first zero on `cmd_vel`; the fields are sized for 0.25 s |
| revision C | The robot with the two corner lidars (stage S7) |
| scale mode, trinary mode | How map_server reads a PGM: scale gives every value 0-100; trinary only free, occupied and unknown |
| seen | From a test body's entry until a scan shows it |
| speed margin | How far a speed zone's mask reaches past the zone: 0.80 m for 0.3 m/s, 0.70 m for 0.5 m/s |
| speed zone | An area of `layout.yaml` with a speed cap: the staff crossing and the packing area at 0.3 m/s, each pick-aisle end at 0.5 m/s |
| `speed_limit_guard` | The node between the SpeedFilter (`speed_limit_raw`) and the controller (`speed_limit`) that passes on only a zone's limit |
| SpeedFilter | The costmap filter that publishes a speed limit from the mask cell under the robot |
| spare | How much further a band's polygon reaches than its need |
| `START_OCCUPIED` | Nav2's error 205: the planner's start (the robot's centre) is on a blocked cell |
| stopping length | How far ahead of the centre the robot comes to rest: front face + v x reaction time + v²/(2 x braking) + margin |
| test body | A post or a box that `safety_scenarios` puts into the running Gazebo for one case; visual only and static |
| void run | A run that outside load disturbed: driven again on a fresh launch, never judged |
| voxel layer | A costmap layer with a column of small cubes per cell, so a ray clears only what it passes through |

## Further reading

- Nav2 documentation (Jazzy):
  - Navigating with keep-out zones, a tutorial:
    <https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_keepout_filter/navigation2_with_keepout_filter/>
  - Navigating with speed limits, a tutorial:
    <https://docs.nav2.org/jazzy/tutorials/general_tutorials/navigation2_with_speed_filter/navigation2_with_speed_filter/>
  - The KeepoutFilter's and the SpeedFilter's parameters:
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_filters/keepout_filter/>,
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_filters/speed_filter/>
  - The voxel layer:
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/>
  - The collision monitor:
    <https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/>
  - Where the docs and the installed 1.3.13 disagree, the source wins. The SpeedFilter's reset
    ([problem 1](#1-a-cleared-costmap-passed-on-30-ms)) is in
    <https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_costmap_2d/plugins/costmap_filters/speed_filter.cpp>
- Gazebo Sim 8, creating entities through the world's services (what `gz_world` uses):
  <https://gazebosim.org/api/sim/8/entity_creation.html>
- ISO 3691-4:2023, the safety requirements for driverless industrial trucks, where speed-dependent
  protective fields and stopping distances come from (the standard itself is not free):
  <https://www.iso.org/standard/83545.html>

## What comes next

- **Phase 3b's review, demo and tag (S11, done 2026-12-13).** An independent review of everything
  since Phase 3a's tag (one medium finding, fixed; the low ones are listed in the
  [log](../PROJECT_STATUS.md#ideas-and-decisions-log), 2026-12-13), a clean build from a fresh
  clone, a demo (zones, a teleop override, a dropped box), then the tag `phase-3b`.
- **`drop_pack_1`, for the owner.** The drive from `pick_1_01` to `drop_pack_1`
  ([problem 8](#8-drop_pack_1-still-open)) is still open. The choices: drive it again with today's
  fields and measure; fields that follow the swept outline (option (f)); a staging pose before the
  counter; or accept it as it is.
- **Phase 4a: interfaces and a task executor.** A behaviour-tree task executor sends
  `NavigateToPose` goals to the named locations, so every task drives through the zones and the
  fields of Phase 3b. Phase 4 also takes the list deferred from Phase 3b (Q1 (C)), about 3 h plus
  an install, with 4a the natural place:
  - the tote: `tote:=true`, a visual-only 0.40 x 0.30 x 0.20 m box on the tray, `robot.yaml`'s
    `tote` key (P3-D20);
  - its scan self-filter: `laser_filters`' `scan_to_scan_filter_chain` with a box filter on the
    outline, `scan` to `scan_filtered`, always on once it exists, read by AMCL, the costmaps and the
    monitor (P3-D19); the `ros-jazzy-laser-filters` install, through rosdep;
  - the loaded `coverage` and `turn_in_place` cases (16 + 16), which complete revision C's written
    acceptance;
  - AMCL with the tote, which hides about 98° of the puck's view: three drives;
  - the loaded information runs: goals 1-20 and `safety_scenarios --all` with the tote.

  And two options against the short stops that Phase 3b left untried: (b) a band for
  0.50-0.75 m/s, and (d) a slower approach to goals near walls.
- **Phase 5: docking.** The docking server publishes on `cmd_vel` directly, past the collision
  monitor (plan D21), and drives to the docked poses, which lie inside the dock bars' planning
  cores; the bars themselves stay invisible to every lidar, so the keep-out boxes stay.

Carried over, open:

- AMCL's 0.10 m margin is thin: 0.084 and 0.086 m at most in S9's two runs, 0.104 m once in
  Phase 3a.
- A larger physics step needs a wheel speed that does not depend on the controllers' update
  stamps, before Phase 9 runs three robots.
- The windowed checks: RViz's views of the masks and the fields, the teleop window driven by hand.
- The optional RPP against MPPI comparison.
- From Phase 2: the south-west offset of every map, and the odometry pauses when a DDS participant
  joins.
- The code comment in `route_driver.py` that explained Phase 2's late first commands with resends
  is corrected with this report.
