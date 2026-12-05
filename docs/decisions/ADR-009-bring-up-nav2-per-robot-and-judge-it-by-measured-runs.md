# ADR-009: Bring up Nav2 per robot and judge it by measured runs

- **Status:** accepted
- **Date:** 2026-11-29 (decided in the Phase 3 plan on 2026-11-12, with the owner's answers;
  built in Phase 3a, 2026-11-13 to 2026-11-29)
- **Plan reference:** D6 and the robot scope of D20 in docs/PROJECT_PLAN.md; the Phase 3 plan's
  P3-D1 to P3-D7, P3-D12 to P3-D16, P3-D21 to P3-D24, P3-D26 to P3-D28, P3-D30, P3-D33, P3-D34,
  P3-D36 and P3-D37. The keep-out and speed zones, the safety fields and robot revision C are
  Phase 3b's, for ADR-010

## Context

Phase 3a makes the robot drive itself: give it a goal pose or a named location, and Nav2 plans a
path, follows it and stops there. These constraints shaped how Nav2 is brought up and
configured:

- **More robots later.** Phase 9 runs three robots by adding namespaces only. So everything one
  robot needs lives in its namespace, `/robot1`, and only the map is shared (plan D20).
- **A laptop.** An i5-1335U with 15 GB of memory and no GPU for computing. The
  [PC assessment](../research/PC_ASSESSMENT.md) measured one robot with Nav2 at a real-time
  factor of 1.00, and three robots with Nav2 at only 0.59-0.68 at the world's 1 ms physics
  step.
- **The base's rules.** `diff_drive_controller` takes only stamped commands (`TwistStamped`)
  and brakes when its newest command is 0.15 s old (`cmd_vel_timeout`, judged from the
  command's stamp). Nav2 1.3.13 publishes unstamped `Twist` unless each server is told otherwise.
- **The warehouse.** Pick aisles are 1.6 m wide, the robot turns in place, and it reverses only
  to undock (plan §2.6).
- **People drive too.** Teleop must work with and without Nav2, and the collision monitor's
  safety fields must check teleop's commands as well (the owner's answer Q2 (b)).
- **No automated tests** ([ADR-008](ADR-008-develop-on-main-without-automated-tests.md)), and no
  checker tool for the configuration (the owner's answer Q4 (c)). Nav2 does not warn about a
  parameter it does not know, and a parameter section that misses its node leaves that node on
  its defaults. So the running system must be read back, and Nav2 must be judged by measured
  runs.

## Decision

**One Nav2 per robot, in one process in the robot's namespace, fed through one command path
(twist_mux, then the collision monitor), configured from one file that is read back by hand, and
judged by recorded, repeatable runs.**

- **Bring-up in the robot scope** (D20, P3-D1, P3-D2, P3-D3, P3-D27). Our
  `warehouse_navigation/launch/navigation.launch.py` starts one `component_container_isolated`,
  `/robot1/nav2_container`, loads AMCL into it, and includes `nav2_bringup`'s
  `navigation_launch.py` composed, for the ten servers it always starts. `nav2_params.yaml` keeps
  Nav2's own style: plain node keys and `<robot_namespace>`. The launch replaces the namespace,
  writes in the footprint from `robot.yaml` and the paths of the behaviour trees by their full
  parameter paths, and gives the processed file to the container on its own command line too,
  because the costmaps are created inside the servers and read only the process's file. AMCL is
  composed only with navigation; `localization:=amcl` alone keeps Phase 2's plain nodes.
- **One base frame** (P3-D4): `base_footprint` in every section, the smoother server's included.
- **Planner and controller** (D6, P3-D5, P3-D6, P3-D26). Smac 2D plans on the global costmap
  (`cost_travel_multiplier` 2.0, never through unknown cells, tolerance 0.125 m). The Rotation
  Shim turns the robot in place, to the path and to the goal's heading, and Regulated Pure
  Pursuit (RPP) follows the path at 20 Hz, forward only, at up to 1.0 m/s. A goal is reached
  within 0.10 m and 0.10 rad; the progress checker fails a goal after 10 s without 0.5 m of
  progress. After the stall that stage S3b measured, the owner limited the fix to speed settings
  (2026-11-17): RPP now asks for 0.5 m/s or less in curves tighter than 1.25 m and within 0.7 m
  of an obstacle (`regulated_linear_scaling_min_radius` 2.5, `cost_scaling_dist` 0.7,
  `cost_scaling_gain` 0.5); the safety fields stayed as they were.
- **Costmaps** (P3-D7): a voxel layer in both, its source marking and clearing; inflation 0.70 m
  with a scaling factor of 3.0, so the centreline of a pick aisle costs nothing; a local window
  of 4 x 4 m, updated at 10 Hz.
- **Never reverse** (P3-D12, P3-D34): our copies of Nav2's two default behaviour trees without
  the `BackUp` recovery, used from the first launch; the velocity smoother's lowest speed is 0;
  RPP may not reverse.
- **One command path** (P3-D13, P3-D14, P3-D36):

  ```text
  controller, behaviors ─ cmd_vel_nav ─> velocity smoother ─ cmd_vel_smoothed ─┐ priority 10
  teleop window, drive_route --cmd-topic, safety_scenarios ── cmd_vel_teleop ───┤ priority 100
                     twist_mux ─ cmd_vel_mux ─> collision monitor ─ cmd_vel ─> diff_drive_controller
  ```

  twist_mux runs in every mode, with 0.5 s timeouts; without navigation its output is `cmd_vel`.
  The teleop window never reverses faster than 0.3 m/s, and while Nav2 runs it drives at
  0.3 m/s at most (the manual mode). Only the docking server (Phase 5) will publish on
  `cmd_vel` directly, past the monitor (plan D21).
- **Command age** (P3-D15, P3-D16, P3-D33). Every sender sends at 20 Hz, the behavior server
  included. The velocity smoother stamps each output with its input's stamp plus the time since
  that input, and starts a ramp to zero 0.2 s after the controller stops (the stamps of that
  ramp: under Consequences). The five servers that send or take commands use
  `TwistStamped`. The age that counts is the held command age, receive(i+1) − stamp(i): how old
  the newest command is just before the next one replaces it. `docking_server` and
  `route_server` get minimal sections, so that both configure and `route_server` publishes no
  `speed_limit`.
- **Tools, and where they live** (P3-D21). Tools that read Gazebo's ground truth (`measure_load`,
  `goal_set`, `nav_benchmark`, `evaluate_navigation`, `safety_scenarios`) are in
  `warehouse_system_tests`. The operator's `navigate` is in a new package, `warehouse_ops`, and
  never reads ground truth. A derivation sits with its source: `safety_fields` in
  `warehouse_description`.
- **Acceptance by measured runs** (P3-D22, P3-D24, P3-D30, P3-D37). A frozen set of 50 goal
  poses, drawn once (seed 1) from the layout and the map, is committed. Each stage drives its
  first N goals; goals 21-50 were first driven in the acceptance runs. Each run is recorded
  (after Nav2 is active, in sim time, without `/clock` and without scans) and judged from its
  bag. A comparison uses three runs per condition. The wiring is read back by hand with standard
  `ros2` commands (the checks H1-H8 of the `warehouse_navigation` README); there is no checker
  tool.
- **The physics step** (P3-D23), by a rule written down before the runs: adopt the largest of
  5 and 2 ms at which odometry, the IMU, AMCL, the goals and the real-time factor still pass.
  Neither passed, so the world keeps **1 ms**.
- **RViz** (P3-D28): `nav.rviz`, with relative topics in the robot's namespace; Gazebo without its
  window (`gz_gui:=false`) is the default for Nav2 work.

## Alternatives considered

| Option | Why not |
|---|---|
| `nav2_bringup`'s `bringup_launch.py` per robot | It starts a map server per robot; Phase 9 needs one shared map |
| Our own copy of `navigation_launch.py` | It would miss upstream fixes |
| Plain nodes, one process per server | Thirteen DDS participants per robot instead of one, and more discovery traffic with three robots |
| `/**/` keys in the Nav2 file | Nav2's multi-robot files use plain keys with `<robot_namespace>`; one convention per file |
| MPPI as the controller | Its cost on this laptop for three robots (PC assessment). The optional comparison was not run; it is the first item to cut (plan R10) |
| The Graceful controller | Less exact in long aisles |
| RPP turning in place as well | Two owners of one motion |
| NavFn (Nav2's default planner); Smac Hybrid-A*; Smac State Lattice | Smac 2D gives cost-aware, straight aisle paths; Hybrid-A* cannot turn in place; State Lattice is for aisles below about 1.2 m (D6) |
| 2D obstacle layers | The puck's rays would erase the marks of low obstacles that the corner lidars of Phase 3b see |
| Nav2's stock trees | They need the back-up behaviour loaded, which reverses the robot 0.30 m; behind a tote (Phase 4) it would be blind |
| twist_mux after the collision monitor, or teleop straight on `cmd_vel` | Teleop unchecked by the safety fields; on `cmd_vel` it would also fight Nav2's commands after every goal |
| twist_mux only with navigation | The teleop topic would change with the mode |
| The smoother's default stamps (it repeats its input's stamp) | The held command age reaches the base's 0.15 s timeout, and the robot brakes and drives on (Nav2 issue 5857) |
| The smoother in closed loop | Tried in the stall fix: no long stall, but the robot accelerated at 0.15 m/s², braked at 0.30 m/s² and overshot goals by up to 0.73 m |
| Nav2's goal tolerance, 0.25 m and 0.25 rad | Pick poses face the shelves for the cameras of Phase 7; AMCL keeps within 0.10 m |
| Goals sampled anew for each run | Stages would not compare; the first draft's set changed once the masks appeared |
| A checker tool (Q4 (a)) or offline rules for the YAML files (Q4 (b)) | The owner's answer Q4 (c) and ADR-008 |
| One run per condition | One drive's largest AMCL error varies by about 37 mm between drives |
| The age of a command on arrival (receive time minus stamp) | It misses the gap the base waits through until the next command |
| Choosing the physics step without a rule, or comparing only 1 and 2 ms | Phase 9 needs the answer for 5 ms too, and a rule fixed in advance cannot be bent by the results |

## Consequences

- **Measured** in the acceptance runs (2026-11-29, three runs of all 50 goals, headless, 1 ms):
  50 of 50 goals in each run with no recovery; held command age p99.9 0.081-0.082 s and at most
  0.092 s (timeout 0.15 s); no base timeout while moving; real-time factor 0.998-1.000; a run
  cost 3.04-3.12 cores, `nav2_container` 1.04-1.10 of them. A teleop override through
  twist_mux stopped the robot 0.70 s after its first command, and Nav2 drove on 0.54 s after its
  last. The checks H1-H8 printed their stated values. The numbers and how they were measured are
  in the [Phase 3a report](../phase-reports/phase-03a-nav2-navigation.md) and the
  `warehouse_system_tests` README.
- **More robots** need only more namespaces: nothing in the Nav2 files names `robot1` except
  defaults.
- **What becomes harder:**
  - A Nav2 change is checked by hand (H1-H8), because a mistake is silent. A check that is
    skipped catches nothing.
  - Teleop does nothing while the collision monitor is inactive: during Nav2's start-up and after
    a bond reset. The bypass `--ros-args -r cmd_vel_teleop:=cmd_vel` drives the base directly and
    is unprotected.
  - The base's 0.15 s timeout is no backstop for most of the velocity smoother's ramp to zero
    after the controller stops (a cancelled goal, a stalled controller; about 1 s from
    1.0 m/s). From the second step after `velocity_timeout` (0.2 s) on, Nav2 1.3.13 stamps each
    command with the previous step's time plus the whole time since the controller's last
    command, up to about 1 s ahead of the clock, and the base accepts a stamp from the future.
    The collision monitor still checks every command of the ramp. But if twist_mux or the
    monitor stopped forwarding during it (a bond reset, the container exiting), the base would
    keep the last ramp command, a falling speed, for up to about 1.25 s instead of 0.15 s.
    Worked out from Nav2's source, not measured; the smoother's default stamps would bring the
    stop-start driving back.
  - Bonds run on the wall clock: a stall of more than 4 s (a suspend, a network switch) makes the
    lifecycle manager reset every Nav2 server, and the goal in progress fails.
  - The container does not finish its own shutdown cleanly: it crashes on the way out (exit code
    -11), at times only after launch has escalated to SIGTERM. Every process still stops, within
    2-11 s of a Ctrl-C.
  - 1 ms is expensive: with Nav2, one robot cost 2.96 cores at 1 ms against 1.28 at 5 ms. A
    larger step first needs a wheel speed that does not depend on the controllers' update stamps
    (not tried yet: `position_feedback: false` in `diff_drive_controller`, or the EKF fusing the
    wheel odometry's pose). Phase 9 starts from S4's table.
- **Open:** on a straight approach at an angle towards a wall, such as from `pick_1_01` to
  `drop_pack_1`, the collision monitor can still hold the robot for up to 19 s at a time. The
  owner decided on 2026-11-28 to settle it in Phase 3b, with fields that follow the swept outline
  (a staging pose as the fallback).
- **Follow-up:** ADR-010 (Phase 3b) records the keep-out and speed zones, the safety fields judged
  by scenarios, and robot revision C. The RPP against MPPI comparison stays optional.
