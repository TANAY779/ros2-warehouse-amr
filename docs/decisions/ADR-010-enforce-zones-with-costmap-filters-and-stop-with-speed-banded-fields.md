# ADR-010: Enforce the zones with costmap filters, and stop with speed-banded fields

- **Status:** accepted
- **Date:** 2026-12-12 (decided in the Phase 3 plan on 2026-11-12, with the owner's answers Q1 (C)
  and Q3 (a); built in Phase 3b, 2026-12-06 to 2026-12-12)
- **Plan reference:** D21, the filter servers of D20 and the two managers of D22 in
  docs/PROJECT_PLAN.md; the Phase 3 plan's P3-D8 to P3-D11, P3-D17, P3-D18, P3-D25, P3-D29,
  P3-D31, P3-D32 and P3-D35, and P3-D19 and P3-D20, deferred to Phase 4. How Nav2 is brought up
  and how a run is judged: [ADR-009](ADR-009-bring-up-nav2-per-robot-and-judge-it-by-measured-runs.md)

## Context

Phase 3a made the robot drive itself. Phase 3b makes it keep to the warehouse's rules and stop
for what is in its way, on every side. These constraints shaped how:

- **The rules are in `layout.yaml`** ([ADR-007](ADR-007-generate-the-warehouse-from-one-layout.md)).
  Six keep-out zones the robot must never enter: the machinery, the forklift area, the packers'
  walkway, and a box round each dock's contact bar, which stands 0.12 m high, below every lidar.
  Ten speed zones: the staff crossing and the packing area at 0.3 m/s, each end of each pick
  aisle at 0.5 m/s. A copy of a rule kept anywhere else drifts from the file.
- **Nav2 checks in two places.** Smac 2D plans for the robot's centre on the global costmap.
  Regulated Pure Pursuit (RPP) and the Rotation Shim check the padded outline on the local
  costmap. A zone must be closed to both, and wherever the planner lets the robot stand, the
  robot must be able to turn in place without the controller calling it a collision.
- **A speed limit arrives late.** The local costmap updates at 10 Hz, and Nav2 brakes at
  1.0 m/s². A limit that starts at a zone's edge comes too late to hold the cap inside it.
- **One map for every robot** (D20). What serves the zones runs once, in the system scope, like
  the map server. A fault there must not reset the map server that AMCL needs (D22).
- **The puck sees from 0.34 m up.** Below that plane the robot was blind: a pallet's base, a
  person lying on the floor, a low box, another robot's 0.30 m body (plan §2.6, revision C).
- **The safety fields were sized but never tried.** Phase 3a sized the collision monitor's six
  fields by formula. No obstacle had ever stopped the robot, and the time from an obstacle's
  appearance to the first zero command was not known.
- **No automated tests and no checker tool** ([ADR-008](ADR-008-develop-on-main-without-automated-tests.md),
  Q4 (c)). The running system is read back by hand (checks H1-H10 of the `warehouse_navigation`
  README) and judged from recorded bags.

## Decision

**Generate three masks from the layout and give them to Nav2's costmap filters, served once for
every robot under a lifecycle manager of their own; pass the speed limit through a guard; give
the robot two low corner lidars that feed both costmaps and the collision monitor; size six
speed bands for a 0.25 s reaction; and judge the fields with test bodies in Gazebo, each case
from its own bag.**

- **Two keep-out masks that nest** (P3-D8). The planning mask is 100 (lethal) in a core 0.65 m
  round each zone (the padded corner radius 0.456 m, AMCL's 0.10 m and one cell's diagonal,
  0.071 m: 0.627 m, rounded up to a whole cell), then falls from 99 to 1 over a 0.30 m ramp,
  which keeps paths off the core where there is room. The controller mask is 100 in each zone
  grown by 0.10 m, the localization error. From any cell outside the core the robot can turn in
  place clear of the controller mask: `masks` measures the gap on the cells, 0.500 m against the
  0.456 m corner radius. An entry is any overlap of the robot's outline at its ground-truth pose
  with a zone's true polygon while a goal runs.
- **`override_lethal_cost` on the controller mask only** (P3-D32). RPP can finish driving out of
  a zone it clipped. On the planning mask it would let Smac plan through a zone, so a robot whose
  centre stands in a core gets `START_OCCUPIED` and is driven out by hand.
- **Goal poses against the zones** (P3-D31): the centre outside the core, and the 0.556 m goal
  circle clear of the controller mask. The three docked poses are for the docking server only
  (Phase 5). The tightest goal, each dock's staging pose, stands 0.320 m outside the core with
  its circle 0.264 m clear.
- **A speed mask** (P3-D9): the zone's limit x 100 in each speed zone grown by its braking margin,
  the lower limit where two meet. The margin is the braking from 1.0 m/s at 1.0 m/s², 0.20 s of
  latency at 1.0 m/s and 0.10 m: 0.80 m round a 0.3 m/s zone and 0.70 m round a 0.5 m/s zone.
  The SpeedFilter runs in the local costmap (10 Hz), absolute (type 2, base 0, multiplier 0.01).
- **Generated and committed** (P3-D11). `ros2 run warehouse_layout generate` writes the three
  masks (YAML and PGM) into `warehouse_navigation/masks/`, byte-identical from run to run, and
  `generate --check` finds a stale one. Scale mode for the planning and speed masks, trinary for
  the controller mask, no unknown cell. The masks read the robot's size from `robot.yaml` and
  Nav2's top speed and braking from `robot.yaml`'s `operating_limits`, and `generate` stops while
  the velocity smoother's values differ. `ros2 run warehouse_layout masks` checks nine rules and
  prints a sha256 of each mask's cells, which check H9 compares with what the servers publish.
- **One container for the filter servers, with its own manager** (D20 amended, D22, P3-D10, Q3
  (a)). `/filter_container`, a `component_container_isolated` in the system scope, holds a mask
  server and a filter info server per mask and `lifecycle_manager_filters`, apart from the map's
  manager. Every topic is absolute and latched.
- **A guard on the speed limit** (stage S6c). A clear of the local costmap resets Nav2 1.3.13's
  SpeedFilter to base 0 and multiplier 1 until its info arrives again, and for one update it
  publishes the mask value as m/s: 30 or 50 m/s, which RPP takes. So the filter publishes on
  `speed_limit_raw`, and `speed_limit_guard` passes on to `speed_limit` only a zone's limit (worked
  out from the same latched info and mask) or 0.0 (no limit); anything else goes on as the lowest
  zone limit, 0.3 m/s, with a warning. If the guard stops, the launch ends. The trees' costmap
  clears wait 100 ms instead of 20 ms, because a local clear takes 13-28 ms.
- **Revision C** (D21, P3-D18, Q1 (C)). Two corner lidars, front-left at (0.29, 0.21) facing +45°
  and rear-right at (-0.29, -0.21) facing -135°, each 264° in 529 rays at 10 Hz, 0.05-10 m,
  scan plane 0.17 m, inside a groove 0.03 m deep round the body from 0.14 to 0.20 m. Together they
  see all round the body from 0.17 m up. AMCL stays on the puck's `scan`. No tote, no scan
  self-filter and no new package in Phase 3.
- **Three scans for the costmaps and the monitor** (P3-D25). Both costmaps' voxel layers and the
  collision monitor read `scan`, `scan_corner_fl` and `scan_corner_rr`. The monitor's
  `source_timeout` is 0.5 s for each, so one stale scan stops the robot; `stop_pub_timeout` 1.0 s,
  `transform_tolerance` 0.2 s.
- **Six bands for a 0.25 s reaction** (P3-D17, P3-D29). The reaction time is 0.25 s: a scan
  period, a command period, the monitor's wait for a transform and its own work, with a margin.
  Each band's polygon holds the outline the robot sweeps, for any command in the band, until it
  stands (0.25 s of reaction, then braking at 1.5 m/s²), plus 0.05 m. Straight ahead at
  1.0 m/s that is 0.32 + 0.25 + 0.333 + 0.05 = 0.953 m from the centre. The bands are `rotate` (a
  24-gon round a 0.48 m circle), `reverse`, `slow`, `aisle`, `fast` and `catch_all`, written by
  hand; `ros2 run warehouse_description safety_fields` prints what each must cover.
- **`catch_all` takes every command** (the goal-end stage, 2026-12-06): its command range has no
  bounds, its polygon stays the one sized for what the base can carry out. teleop_twist_keyboard
  raises its speed without a limit, and a command in no band would have kept the field of the
  command before.
- **The short stops are accepted** (plan R3-8; S8b, S8c, 2026-12-12). The few STOPs per run in
  the `fast` band are nuisance stops: every point lies beyond what the command itself needs, in
  the part of the field sized for the band's fastest command. They cost no goal. A seventh band
  (`straight`, the split of `fast` by turn rate) was tried and taken back; the six bands stay.
- **The turning at a goal reached slowly is accepted** (the goal-end stage, option (e)). The
  Rotation Shim's `rotate_to_heading_once` stays `false`.
- **Judged by scenarios** (P3-D35). `ros2 run warehouse_system_tests safety_scenarios` creates,
  moves and removes test bodies in the running Gazebo (`gz_world`) and judges each case from its
  own bag, by ground truth: `coverage`, `turn_in_place`, `stopping`, `dropped_box` and Phase 3a's
  `mux_override`; `--all` runs every case on one launch. A STOP counts from the monitor's state
  message together with the commands before and after it, not from the state topic alone.
- **Deferred to Phase 4** (P3-D19, P3-D20, Q1 (C)): the tote (`tote:=true`, a visual-only
  0.40 x 0.30 x 0.20 m box on the tray); the scan self-filter (`laser_filters`'
  `scan_to_scan_filter_chain` with a box filter, `scan` to `scan_filtered`, always on once it
  exists; the `ros-jazzy-laser-filters` install); the loaded `coverage` and `turn_in_place`
  cases; AMCL with the tote, which hides about 98° of the puck's view; and the loaded information
  runs. About 3 h plus the install; 4a is the natural place.

## Alternatives considered

| Option | Why not |
|---|---|
| One keep-out mask for both costmaps | The planner checks only the centre and the controller the padded outline: one mask is too small for one of them or too large for the other |
| A core from the unpadded corner radius (0.55 m, the plan's first draft) | It did not nest: at the core's edge a turn in place would reach the controller mask |
| A hard core without a ramp (Q3 (b)) | Paths would run along the core's edge |
| `override_lethal_cost` on both masks, or on neither | On both, Smac plans through a zone while the centre is in a core (it takes the override cost as free); on neither, RPP cannot finish leaving a zone it clipped |
| The goal circle clear of the planning mask | Counts the margin twice; it failed all three staging poses |
| The keep-out boxes of the dock bars in the controller mask only | The planner would route over bars that no lidar sees |
| The SpeedFilter in the global costmap | It updates at 1 Hz: up to 1 m late at 1.0 m/s |
| A percentage speed filter (type 1) | The zones are stated in m/s, and a clear resets the percentage flag as well |
| The filter servers under the map's manager (Q3 (c)) | A filter server's fault would reset the map server that AMCL uses |
| Plain nodes for the filter servers | Seven DDS participants instead of one |
| Masks drawn at launch, or by hand | Output that nobody sees, or masks that drift from the layout; generating and committing follows ADR-007 |
| Patching Nav2's SpeedFilter, another mask encoding, or a change to the trees | Nav2 is not patched; the reset value is the mask value itself, at least 1 m/s in any encoding; anything can call the clear service |
| A single low rear lidar (Q1 (A)) | Low obstacles in front and at the sides unseen: in the ray-cast comparison of the plan's research, 0 points on a low post at 5 of 8 bearings, against 18-97 for the corner pair |
| The tote, its self-filter and `laser_filters` now (Q1 (B)) | About 3 h and an install that Phase 3 did not need for the unloaded robot; they come with the tote |
| Depth cameras, emulated sonars, a bumper | A camera that feeds the monitor must render all the time (about 0.5-0.8 cores, estimated, against the rule that cameras render only when needed); gz-sensors 8 has no sonar, and each emulated cone costs a render pass; a bumper reports only after contact |
| Corner lidars with Phase 1's `range_min` of 0.10 m | A post next to a lidar's own corner falls inside its blind disc, and the other lidar cannot see past the body: blind at 45° and 225° |
| 2D obstacle layers | The puck's ray passes over a low box and clears the mark a corner lidar made |
| A reaction time of 0.2 s (the plan's first figure) | It leaves out the monitor's 10-40 ms wait for the odometry transform |
| Rectangles from the straight-ahead formula only | A turning robot sweeps wider at its corners than the formula's rectangle |
| `catch_all` bounded at ±1.25 m/s and ±2.05 rad/s | After the 8th press of teleop_twist_keyboard's turn keys a command was in no band |
| A seventh band, `straight` (S8c, option (c)) | Safe in every case, but it removed no STOP: any field for 1.0 m/s must reach 0.953 m ahead, so it was only 0.03 m shorter than `fast` |
| `rotate_to_heading_once: true` | As many turning episodes in a targeted run of 28 goals (3) as without it, and a forward loop of 0.72-1.01 m after teleop turned the robot round |
| The monitor's state topic alone as the evidence of a STOP | It publishes only when the polygon's name changes and keeps no history |

## Consequences

- **Measured** in the acceptance runs (stage S9, 2026-12-12, headless, 1 ms, the performance
  power profile): all 50 goals of the frozen set with the zones, the corner lidars and the
  fields; no keep-out entry (the outline at least 0.61 m from a zone); nine of the ten speed
  zones entered 35 times, never over a cap; held command age p99.9 0.082 s and at most 0.086 s;
  RTF 0.998; 4.43 cores. Six STOPs of 0.04-0.40 s, all nuisance stops; two progress-checker
  failures, the accepted turning at the goal. AMCL stayed within 0.084 m. `safety_scenarios
  --all --runs 2` passed 5 of 5 cases and 207 of 207 checks: every bearing seen by at least 14
  points of one lidar (limit 8); every turn in place stopped 11-22 ms after its first command;
  the first zero 48 ms before to 54 ms after a box entered the field when teleop drove at it,
  and 71-141 ms after a box appeared inside the field during a goal (limit 250 ms), with no
  contact. The checks H1-H10 printed their stated values. Before the guard, 22 of 88 clears of
  the local costmap let 30 or 50 m/s through; after it, none of 65. The two corner lidars cost
  0.28 cores. The numbers and how they were measured are in the
  [Phase 3b report](../phase-reports/phase-03b-zones-and-safety.md) and the
  `warehouse_system_tests` README.
- **What becomes easier:** a zone changes in one place, `layout.yaml`, and `generate` and `masks`
  carry the change into the masks with its margins. More robots share the six filter servers and
  need only their own filters.
- **What becomes harder:**
  - After `generate`, the change is checked by hand: `masks --report` (nine rules), then H9 on a
    running system, whose hashes must equal the report's. Nothing checks it otherwise.
  - A robot whose centre stands in a core, after teleop, gets `START_OCCUPIED` from the planner
    and must be driven out by hand: no recovery drives out in Phase 3.
  - Nav2's top speed and braking live in two files, `robot.yaml` and `nav2_params.yaml`; the
    masks are not generated while they differ.
  - The guard is one more node, and if it stops the launch ends. After a clear inside a zone the
    controller may get 0.3 m/s for one costmap update where 0.5 m/s was right.
  - A few short stops per run, and the robot turning back and forth before a goal it reached
    slowly, until the progress checker fails it and the tree's recovery lets it finish.
  - The fields are judged on the unloaded robot only. With a tote on the tray the puck's rear is
    blocked and the tote shows in its scan; Phase 4 adds the self-filter and the loaded checks.
  - It is a software check in a simulation, not a certified safety function.
- **Open:** the approach from `pick_1_01` to `drop_pack_1`, where the collision monitor held the
  robot for up to 19 s at a time in Phase 3a, was not driven again in Phase 3b. Fields that follow
  the swept outline (option (f)) and a staging pose are not built. What to do about it is the
  owner's decision.
- **Follow-up:** Phase 4 takes the deferred list above, and with it two options against the short
  stops that Phase 3b left untried: (b) a band for 0.50-0.75 m/s whose field reaches 0.81 m, and
  (d) a slower approach to goals near walls. Phase 5's docking server publishes on `cmd_vel`
  directly, past the monitor (D21), to reach the docked poses, which lie inside the planning
  cores of the dock bars' keep-out boxes and are for docking only.
