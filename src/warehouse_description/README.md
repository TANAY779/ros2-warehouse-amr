# warehouse_description

The robot: a tote-carrying pick-assist AMR of our own design (plan §2.6, D1), described once in
`config/robot.yaml` and turned into URDF by xacro. The same description drives Gazebo
(`hardware:=gz`) and mock hardware without a simulator (`hardware:=mock`), through ros2_control
(D2).

**Revision C** (Phase 3, stage S7): a diff-drive base (Rev A: body, drive with sphere wheel
collisions, casters, ros2_control), the first sensors (Rev B: a 360° lidar puck on the deck and an
IMU read through ros2_control) and two low corner lidars in a groove round the body (Rev C:
`scan_corner_fl` and `scan_corner_rr`, 0.17 m above the floor). No cameras until Rev E.

**The look** (the owner's design review, 2026-11-05): safety yellow and charcoal, built from simple
parts that are easy to tell apart.

| Part | Colour | Link | Module |
|---|---|---|---|
| Chassis: skirt, wheel arches, deck top | charcoal | `base_link` | `body.xacro` (`chassis`) |
| Body panels (the shell), with a well for each wheel | safety yellow | `shell_link` | `body.xacro` (`shell`) |
| Front and rear bumpers, wrapping round the corners | black | `front_bumper_link`, `rear_bumper_link` | `body.xacro` (`bumper`) |
| Tote tray: a 1.5 cm rim on the rear part of the deck | grey | `tote_tray_link` | `deck.xacro` (`tote_tray`) |
| Emergency-stop button, front-right corner of the deck | red | `emergency_stop_link` | `deck.xacro` (`emergency_stop`) |
| Status light, front-left corner of the deck | green (set in `materials.xacro`) | `status_light_link` | `deck.xacro` (`status_light`) |
| Groove round the body (Rev C), where the corner lidars stand | dark grey | `groove_link` | `body.xacro` (`groove`) |
| Lidar puck: fixed base and spinning head | graphite, black | `lidar_front_mount_link`, `lidar_front_link` | `lidar.xacro` |
| Corner lidars (Rev C): fixed base and head, front-left and rear-right | graphite, black | `lidar_corner_<fl\|rr>_mount_link`, `lidar_corner_<fl\|rr>_link` | `lidar.xacro` |
| Wheels: tyre and hub | black, grey | `<side>_wheel_link`, `<side>_wheel_hub_link` | `drive.xacro` (`wheel`) |
| Casters | grey | `<position>_caster_link` | `drive.xacro` (`caster`) |

## Files

| File | What it does |
|---|---|
| `config/robot.yaml` | The single source of the geometry: outline, heights, masses, the groove, wheels, casters, hard limits, Nav2's operating limits (`operating_limits`: its top speed, turn rate, accelerations and braking, which `nav2_params.yaml` repeats and the speed zones' masks are sized from), the tote tray, the three lidars (one `lidar_<where>` block each) and the IMU, and the inputs of the safety fields (`safety`: reaction time, stop margin, rotation margin). The xacro reads it with `xacro.load_yaml()`; nothing in the URDF repeats its numbers. Purely cosmetic sizes (bumper depth, button size) are named properties in the module that draws them |
| `config/controllers.yaml` | ros2_control: controller manager (100 Hz, `enforce_command_limits`), `joint_state_broadcaster`, `diff_drive_controller`, `imu_sensor_broadcaster`. Keys start with `/**/` so they match in any namespace |
| `urdf/robot.urdf.xacro` | Top level: the `namespace` and `hardware` arguments, loads `robot.yaml`, includes the parts below |
| `urdf/inertia.xacro` | `<inertial>` macros for a box, a cylinder and a sphere |
| `urdf/materials.xacro` | The colour palette for RViz and Gazebo, and the status light's colour (one property, for Phase 9's per-robot colours) |
| `urdf/base.xacro` | `base_footprint` (root, on the floor), `base_link` (on the drive axle) with the chassis visuals, one collision box and the body inertia |
| `urdf/body.xacro` | The body's visible parts, one macro each: `chassis` (charcoal, inside `base_link`), `shell` (yellow panels), `groove` (the set-back band between the bumpers and the upper shell) and `bumper` (front and rear). xacro stops with an error if the groove does not fit between them |
| `urdf/deck.xacro` | What stands on the deck, one macro each: `tote_tray`, `emergency_stop`, `status_light` |
| `urdf/drive.xacro` | The two wheels (continuous joints, sphere collisions, a tyre and a hub) and the two frictionless casters |
| `urdf/lidar.xacro` | A 2D lidar macro, `lidar_2d`: the fixed base (`<name>_mount_link`), the head (`<name>_link`, the scan plane) and the gz `gpu_lidar` sensor, all from one `robot.yaml` block. Rev C calls it three times: `lidar_front` on the deck, `lidar_corner_fl` and `lidar_corner_rr` on the groove's floor |
| `urdf/imu.xacro` | The IMU link and its gz `imu` sensor with Gaussian noise |
| `urdf/ros2_control.xacro` | The `<ros2_control>` block (wheel velocity commands, wheel and IMU states) with the hardware plugin for `gz` or `mock`, and the `gz_ros2_control` system plugin for `gz` |
| `urdf/gazebo.xacro` | Gazebo-only systems: the ground-truth `OdometryPublisher` |
| `warehouse_description/robot_config.py` | Python module: `robot_config.load()` returns `robot.yaml` as a frozen dataclass plus the numbers derived from it (half length and width, inscribed and circumscribed radii with and without padding, the outline as a polygon and as Nav2's `footprint` string). Every lidar is in one list, `lidars`, in the file's order (`lidar(name)` finds one, `puck` is `lidar_front`, `scan_plane_height` the puck's height), and `Lidar.to_base()` turns a scan into points round the robot. The loader checks the new keys of Rev C: every lidar block complete with a topic of its own, a lidar below the deck inside the groove, the groove between the bumpers and the deck, and the operating limits inside the hard limits. `load_base()` adds the base's limits from `controllers.yaml`, and `field_need()` is the sweep model of the safety fields ([below](#the-safety-fields-safety_fields)). Other packages' Python code uses it instead of copying numbers (the warehouse layout's fit rules, Nav2's footprint) |
| `warehouse_description/safety_fields.py` | `ros2 run warehouse_description safety_fields`: what each safety field must cover, next to the field in `warehouse_navigation`'s `nav2_params.yaml` ([below](#the-safety-fields-safety_fields)). Reads files only, no ROS node |
| `scripts/safety_fields` | Starts the tool above. CMake installs it as `lib/warehouse_description/safety_fields`, the file `ros2 run` runs |

## Arguments

| Argument | Values | Effect |
|---|---|---|
| `namespace` | e.g. `robot1` (default empty) | Prefixes every gz transport topic (`/robot1/scan`) and puts the controller manager in `/robot1`. gz topics are global, so without the prefix all robots would share one topic (plan R12). Frames are never prefixed (D7) |
| `hardware` | `gz` (default), `mock`, `real` | `gz`: `gz_ros2_control/GazeboSimSystem` plus the Gazebo plugins. `mock`: `mock_components/GenericSystem` with `calculate_dynamics`, no Gazebo plugins. `real` is reserved for a future `SystemInterface` and stops xacro with a clear message, as does any unknown value |

The robot's numbers in Python (after `colcon build` and sourcing the workspace):

```bash
python3 -c "from warehouse_description import robot_config as rc; c = rc.load(); print(c.r_circumscribed_padded, c.scan_plane_height)"
# 0.45607017003965516 0.34
python3 -c "from warehouse_description import robot_config as rc; print([(l.topic, l.height) for l in rc.load().lidars])"
# [('scan', 0.34), ('scan_corner_fl', 0.17), ('scan_corner_rr', 0.17)]
```

Build and check the URDF by hand:

```bash
xacro $(ros2 pkg prefix warehouse_description)/share/warehouse_description/urdf/robot.urdf.xacro \
  namespace:=robot1 hardware:=gz > /tmp/robot.urdf
check_urdf /tmp/robot.urdf          # prints the link tree
gz sdf -p /tmp/robot.urdf | less    # what Gazebo makes of it (merged links, friction, sensors)
```

## Frames (plan §2.4, Phase 1 part)

```text
odom ──(EKF)──> base_footprint ──> base_link            (drive axle, 0.075 m above the floor)
                                   ├── lidar_front_link (0.25, 0, 0.34 m: the scan plane)
                                   ├── lidar_corner_fl_link (0.29, 0.21, 0.17 m, turned +45°)
                                   ├── lidar_corner_rr_link (-0.29, -0.21, 0.17 m, turned -135°)
                                   ├── imu_link         (0, 0, 0.10 m)
                                   ├── left_wheel_link, right_wheel_link (joint_states)
                                   │   └── left_wheel_hub_link, right_wheel_hub_link
                                   ├── front_caster_link, rear_caster_link
                                   └── shell_link, groove_link, front_bumper_link,
                                       rear_bumper_link, tote_tray_link, emergency_stop_link,
                                       status_light_link, lidar_front_mount_link,
                                       lidar_corner_fl_mount_link, lidar_corner_rr_mount_link
```

The links in the last group and the hubs are visual only: fixed, massless, one colour each
(design notes). Gazebo merges them into `base_footprint` and the wheels. `tote_tray_link` sits in
the middle of the tray on the deck, where a tote model goes (no phase adds one yet; plan §2.6,
Rev C).

`base_footprint` is the root and has no inertia: KDL, used by `robot_state_publisher`, does not
accept a root link with inertia. `base_link` sits on the drive axle, which is also the geometric
centre, so the robot turns in place inside its own circle. All heights in `robot.yaml` are
above the floor; the xacro subtracts the axle height for poses in `base_link`.

## Mass budget

| Part | Shape (macro) | Size | Mass | Centre of mass above the floor |
|---|---|---|---|---|
| Body (chassis, battery, drives, electronics) | box | 0.64 x 0.48 x 0.27 m | 32.6 kg | 0.145 m |
| Wheels | cylinder | r 0.075 m, width 0.04 m | 2 x 1.0 kg | 0.075 m |
| Casters | sphere | r 0.03 m | 2 x 0.2 kg | 0.03 m |
| Lidar, IMU and the visual-only parts | none | | 0 | |
| **Total** | | | **35.0 kg** | **0.140 m** |

The battery sits low, so the body's centre of mass is 2 cm below the centre of its box; the
uniform-box inertia about that point is a close approximation. Sensor links and the visual-only
parts have no mass: on a fixed joint Gazebo merges them into the base anyway, and the body's mass
already includes them.

## Design notes

- **Sphere wheel collisions (plan R13).** The wheels look like cylinders but collide as spheres.
  A cylinder touches the floor along a line whose ends drag when the robot turns in place; in
  the prototype that skewed in-place yaw odometry by -8 to -9 %. A sphere touches in one point
  (0.00 %). The spheres stick out 3.5 cm past the outline, inside the 4 cm Nav2 footprint padding.
- **Frictionless casters, unnamed collisions.** The casters only carry load (`mu1`/`mu2` 0 in a
  `<gazebo reference>` block). Gazebo's URDF converter applies such surface settings only to the
  collision names it generates itself (`<link>_collision`): a `<collision name="...">` silently
  loses them. All collisions are therefore unnamed; Gazebo's converted model (`gz sdf -p`)
  shows whether both casters kept friction 0.
- **A lidar puck on the deck, 0 self-hits.** The lidar stands on the deck 7 cm behind the front
  of the outline, TurtleBot style, and scans one horizontal plane 0.34 m above the floor, all
  round: 720 rays, 0.5° apart. The first ray points straight back (-180°) and the last at
  +179.5°, so the same direction is never measured twice. `gpu_lidar` renders the scene, so it
  sees visuals, not collisions: its own spinning head (radius 4 cm) is hidden by `range_min`
  (10 cm), and every other part stays at least 2 cm below the scan plane (tote tray rim 0.315 m,
  stop button 0.316 m, status light 0.318 m, the puck's base 0.32 m).
  What the puck cannot see: anything below 0.34 m (pallets, forks, the 0.30 m bodies of other
  robots like this one; only their pucks show) and, once a tote rides on the tray, much
  of the rear. Rev C's corner lidars cover both (next note). The puck stays the localization
  scan: AMCL, slam_toolbox and the map use `scan` only.
- **Two corner lidars in a groove (Rev C), 0 self-hits.** Between 0.14 and 0.20 m the body is
  set back by 3 cm on every side: the groove. A lidar stands on the groove's floor at the
  front-left and at the rear-right corner of the set-back body (0.29, 0.21 and -0.29, -0.21) and
  scans at 0.17 m. Each looks diagonally outwards (+45° and -135°) over 264°: 529 rays 0.5°
  apart, both ends included, 10 Hz, 0.05-10 m, noise σ 0.01 m. 264° keeps each edge ray 3° off
  the two set-back faces next to the lidar, so the body is never in its plane: the edge ray runs
  along the 3 cm gap between the face and the outline, and nothing of the body crosses 0.17 m in
  that gap (the bumpers end at 0.14 m, the wheels' tops are at 0.15 m, the wheel arches at
  0.165 m, the upper shell starts at 0.20 m). `range_min` 0.05 m hides the lidar's own head
  (radius 2.4 cm); the puck's 0.10 m would also hide a post 2 cm from the body next to the
  lidar's own corner, which the other lidar cannot see. Standing in the open for 10 s
  (`safety_scenarios coverage --empty`), each of the three lidars showed 0 points within the
  outline + 0.01 m in 131 scans. While Nav2 drove the robot at up to 1.0 m/s, they showed 0 in
  606 scans each over 28 m, and 0 in 6,498 scans each over goals 1-20 (316.5 m), where the
  nearest point any of them saw lay 0.20 m from the outline (stage S7).
- **What the two corner lidars cover.** In the robot's frame the front-left lidar sees from -87°
  (right) through ahead to +177° (behind), the rear-right one from +93° through behind to +357°.
  So each side of the robot is in view of at least one of them: the front and the left of the
  front-left one, the rear and the right of the rear-right one. Neither sees the other: each
  points away from it. Their only common blind spots are two slivers under 2 mm thick, along the
  right face next to the front-right corner and along the left face next to the rear-left corner,
  where an edge ray leaves the outline; nothing that can stand there is thinner. What is lower
  than 0.17 m, such as the docks' 0.12 m contact bars, shows in no scan; a 0.20 m box on the
  floor shows in the corner scans only, and a body taller than 0.34 m also in the puck's.
  `safety_scenarios coverage` puts a 7 cm post 2 cm from the outline at 8 bearings round the
  robot, 1.0 m and 0.20 m tall, and counts its points (`warehouse_system_tests`).
- **One colour per link.** RViz 2 (Jazzy) draws every `<visual>` of a link in the material of the
  link's first visual: `rviz_default_plugins` passes no per-visual material for primitive shapes.
  A body built as differently coloured visuals of `base_link` showed up in RViz in one colour.
  Each coloured part is therefore a link of its own, on a fixed joint and without mass, as in
  Clearpath's Husky (`front_bumper_link`, `top_plate_link`) and TurtleBot 4 (`shell_link`).
  Gazebo keeps each visual's colour anyway and merges the links, so the physics are unchanged.
  RViz's TF display starts with these frames hidden (`warehouse_bringup/rviz/robot.rviz`).
- **Colours in Gazebo and RViz.** Gazebo's URDF converter (sdformat) multiplies a URDF colour by
  1.25 and clips at 1, so every channel stays at or below 0.8 to keep its hue. Gazebo's ogre2
  renderer then lights in linear space and outputs sRGB, so dark colours look lighter than in
  RViz, which uses the values as they are, lit from the camera. The palette in `materials.xacro`
  is a compromise checked in both: the yellow (0.80, 0.58, 0.0) shows as safety yellow in
  Gazebo, a little more golden in RViz; the charcoal (0.09) is dark grey in Gazebo and nearly
  black in RViz. Under the default sun the faces turned away from it (rear, left side) get
  ambient light only and look darker.
- **Status light colour.** `status_light_rgba` at the top of `materials.xacro` is the one place
  to change it. Phase 9, which gives each robot its own colour, turns it into a xacro argument.
- **IMU through ros2_control.** The gz IMU is read by `gz_ros2_control` (matched by the sensor
  name `imu_sensor`) and published by `imu_sensor_broadcaster`, the path real hardware would use.
  Gyro σ 0.002 rad/s, accelerometer σ 0.02 m/s²; `controllers.yaml` sets the covariances to σ².
  The orientation is noise-free ground truth, so it gets a large covariance and the EKF ignores
  it (D3). Mock hardware reports the initial values (identity orientation, zero rates).
- **Limits.** `diff_drive_controller` enforces the body limits (v +1.2 / -0.3 m/s, ω ±2 rad/s,
  accel 0.8, decel -1.5 m/s², α ±3 rad/s²), the accelerations in both directions of travel:
  braking from reverse is 1.5 m/s² too. `controllers.yaml` therefore sets the `*_reverse` limits
  explicitly. Left unset, `max_deceleration_reverse` falls back to `max_acceleration`, and the
  robot would brake from reverse at only 0.8 m/s². The controller manager clamps wheel commands
  to the URDF joint limit of 22 rad/s because `enforce_command_limits: true` (off by default in
  Jazzy).
- **Every gz sensor sets `<gz_frame_id>`** to its URDF link, so message headers carry
  `lidar_front_link` instead of a scoped gz name. sdformat warns that the element is not in the
  SDF spec and copies it through; the sensors read it.
- **Ground truth.** `OdometryPublisher` (hardware `gz` only) publishes the robot's world pose
  with frame `map` (the Gazebo world frame is the map frame, plan §2.4). It is for tests and
  evaluation only.

## The safety fields: `safety_fields`

Nav2's collision monitor stops the robot when the lidars have points inside a *field*, a polygon
round the robot. The field depends on the command: one polygon per band of commanded speed v and
turn rate ω, six bands in all (`velocity_fields` in `warehouse_navigation`'s
`config/nav2_params.yaml`, plan §3.4). The monitor uses the first band that contains the command.
Each polygon must hold the area the robot sweeps from the moment an obstacle appears until it
stands: for that long, nothing stops it. The polygons are written by hand; this tool prints
what each one must cover, worked out from this package's files, next to the polygon itself:

```bash
ros2 run warehouse_description safety_fields
# --robot, --controllers, --nav2-params: read a copy of a file instead of the installed one
```

After the files and the inputs it prints five parts: the scans the monitor reads, the bands with
their needs, each band's points as configured, the bands that commands select, and the bands
that teleop_twist_keyboard's keys select.

**The sources** (since stage S8a). The monitor's `observation_sources`, each matched by its topic
to a lidar of `robot.yaml`:

```text
  source     topic           timeout  lidar            x, y [m]      plane   view             range
  puck       scan              0.5 s  lidar_front      +0.25, +0.00  0.34 m  all round        0.1 … 20 m
  corner_fl  scan_corner_fl    0.5 s  lidar_corner_fl  +0.29, +0.21  0.17 m  -87° … 177°      0.05 … 10 m
  corner_rr  scan_corner_rr    0.5 s  lidar_corner_rr  -0.29, -0.21  0.17 m  93° … 357°       0.05 … 10 m
  Lidars of robot.yaml that no source reads: none.
  A body less than 0.17 m tall crosses no scan plane: the monitor cannot see it.
  A body at least 0.17 m but less than 0.34 m tall crosses only the plane of scan_corner_fl, scan_corner_rr.
```

`plane` is the height of the scan above the floor. `view` gives the angles each lidar sees,
counter-clockwise from straight ahead, measured at the lidar: the corner lidars see 264° each,
and their views overlap at the two corners without a lidar. A source whose topic no lidar
publishes is listed as such; it would stop the robot for good, as a scan that never arrives is
always too old (`invalid source`). A lidar that no source reads is listed too: the monitor would
not see what only that lidar sees.

**The model** (`robot_config`'s `field_need()`, the plan's `sweep_check.py`). An obstacle
appears. The command (v, ω) holds for the reaction time, then the base brakes v and ω to zero,
each at its own deceleration. The outline's corners are moved in steps of 2 ms, and the extents
of everything they pass are kept, in `base_footprint` as it stood when the obstacle appeared.
That is done for 7 x 7 commands spread over the band, and the extents are grown by the stop
margin. The band is first cut to the base's limits: the base clamps every command to them, so a
command beyond them sweeps what the limit sweeps. That is how `catch_all`, whose band has no
bounds, gets a finite need. Each input and the file it comes from:

| Input | Value | From |
|---|---|---|
| Outline | 0.64 x 0.48 m | `robot.yaml`: `footprint.length`, `footprint.width` |
| Braking | 1.5 m/s² | `robot.yaml`: `limits.linear.max_deceleration` |
| Reaction time | 0.25 s | `robot.yaml`: `safety.reaction_time` (its comments give the budget) |
| Stop margin | 0.05 m | `robot.yaml`: `safety.stop_margin` |
| Rotation margin | 0.08 m | `robot.yaml`: `safety.rotation_margin` |
| The base's limits | v -0.3 … 1.2 m/s, ω ±2.0 rad/s | `controllers.yaml`: `diff_drive_controller` `linear.x`, `angular.z` |
| Angular braking | 3.0 rad/s² | `controllers.yaml`: `angular.z.max_deceleration` |
| Nav2's limits | v 0.0 … 1.0 m/s, ω ±1.0 rad/s | `nav2_params.yaml`: `velocity_smoother`, which repeats `robot.yaml`'s `operating_limits`. The tool reads the smoother on purpose: it asks which commands can reach the monitor, and every command of Nav2's passes the smoother |
| The bands | ranges and polygons | `nav2_params.yaml`: `collision_monitor` `velocity_fields` |

**The table** (its first lines list the files and these inputs):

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

- `#`: the order in which the monitor tries the bands; the first that contains the command wins.
- `v`, `ω`: the commands the band takes, bounds included. `-inf … inf` is no bound at all
  (`.inf` in `nav2_params.yaml`).
- `need`: how far the swept outline plus the stop margin reaches, in metres from
  `base_footprint`: forward (`front`), backward (`rear`, negative) and to either side (`|y|`).
- `polygon`: how far the configured polygon reaches the same ways; for the sides, the nearer
  of the two.
- `spare`: the polygon minus the need on each side, so how much further the polygon reaches.
  A negative spare means the polygon is too small on that side.
- `rotate` is not a rectangle but a 24-sided polygon round the circle a robot standing or
  turning in place keeps clear, the corner radius plus the rotation margin, 0.48 m (plan §2.6).
  For it the table gives radii: the farthest the sweep reaches from `base_footprint`, and the
  nearest side of the polygon (0.4806 m; its corners are 0.485 m out). A line under the table
  repeats that circle and says whether the polygon holds all of it. Until stage S8a the corners
  stood 0.484 m out, and that line read `Its polygon's sides are 0.4796 m from base_footprint
  at the nearest, so the circle reaches 0.4 mm past them.`; now it reads `... 0.4806 m ... so it
  holds the whole circle.`

**The points as configured** (since stage S8a): each band's `points` string, as YAML hands it to
the monitor (the lines of the `rotate` string joined with single spaces). Check H10 in
`warehouse_navigation`'s README reads the same parameters back from the running monitor with
`ros2 param get`, and each must be equal to this line, character for character:

```text
  rotate: [[0.485, 0.000], [0.468, 0.126], [0.420, 0.243], [0.343, 0.343], [0.243, 0.420], ...
  reverse: [[0.43, 0.42], [0.43, -0.42], [-0.55, -0.42], [-0.55, 0.42]]
  slow: [[0.55, 0.42], [0.55, -0.42], [-0.43, -0.42], [-0.43, 0.42]]
  aisle: [[0.65, 0.45], [0.65, -0.45], [-0.37, -0.45], [-0.37, 0.45]]
  fast: [[1.00, 0.55], [1.00, -0.55], [-0.37, -0.55], [-0.37, 0.55]]
  catch_all: [[1.19, 0.88], [1.19, -0.88], [-0.56, -0.88], [-0.56, 0.88]]
```

(`rotate` is shortened here: it is one line of 406 characters, its 24 corners.)

The last part lists, for four sets of commands, the bands they select and the commands that
fall in no band. For such a command the monitor keeps the previous field and warns. The sets are
Nav2's commands (the velocity smoother's limits), every command the base carries out, the
teleop window's while Nav2 runs, and any command at all (`-inf … inf`, for
teleop_twist_keyboard, below). Since stage S5 the window sends to twist_mux, which passes its
commands to the monitor only while Nav2 runs, and then the window is in its manual mode: forward
and backward at most 0.3 m/s, turning at up to the base's 2.0 rad/s. Nav2 uses `rotate`, `slow`,
`aisle` and `fast`; the base all six; the teleop window `rotate`, `reverse`, `slow` and, when it
turns faster than 1.0 rad/s while it drives, `catch_all`; any command all six. In none of the
four sets does a command fall in no band. A last line says what the window does without Nav2:
up to 1.2 m/s forward and 0.3 m/s backward, through twist_mux straight to the base, with no
monitor running. The window's two speeds are written in
`safety_fields.py` by hand (`TELEOP_MANUAL_MODE_SPEED`, `TELEOP_MAX_REVERSE_SPEED`):
`warehouse_bringup`, which holds the window, depends on this package, so this package cannot
read them from there.

**teleop_twist_keyboard** (since stage S8a). Jazzy's keyboard teleop (2.4.1) is not part of this
project, but `warehouse_bringup`'s README shows how to point it at `cmd_vel_teleop`, so while Nav2
runs its commands pass the monitor. It sends the key's factor times its `speed` and times its
`turn`, with no limit of its own. The tool prints the band each of its keys selects, at the
`speed:=0.3` that the bringup README advises and at its defaults:

```text
    keys  speed 0.3, turn 1.0 (advised)    speed 0.5, turn 1.0 (its defaults)
    i      0.30  0.00  slow                 0.50  0.00  aisle
    u o    0.30 ±1.00  slow                 0.50 ±1.00  aisle
    j l    0.00 ±1.00  rotate               0.00 ±1.00  rotate
    ,     -0.30  0.00  reverse             -0.50  0.00  catch_all
    . m   -0.30 ±1.00  reverse             -0.50 ±1.00  catch_all
    Each press of w multiplies speed by 1.1, of e turn, of q both, without a limit.
    After any number of presses of q, w or e, in no band: none (the bands take every command:
    any command, above).
```

At its defaults its reverse keys ask for 0.5 m/s and select `catch_all`; the base reverses at
its 0.3 m/s, for which `catch_all`'s rear is sized, but the field's sides, 0.88 m out, stop the
robot in a pick aisle. However often `q`, `w` or `e` is pressed, every command still selects a
band: whatever does not fit a smaller band selects `catch_all`, whose band has no bounds, and the
base clamps the command to 1.2 m/s and 2.0 rad/s, for which `catch_all`'s field is sized. Until
the goal-end stage (2026-12-06) `catch_all` took only 1.25 m/s and 2.05 rad/s, and the tool
printed instead the press after which a key's command left every band: the 8th of `e` or `q`
(turn 2.14 rad/s), the 15th of `w` from 0.3 m/s, the 10th from 0.5 m/s (1.30 m/s). The monitor
then kept the field of the command before, `rotate`'s 0.485 m for one, where 1.2 m/s needs
1.183 m ahead. The tool still prints that press for bands that leave a command in no band. What
a person driving with it should do is in `warehouse_bringup`'s README.

**Why a table without a verdict.** The owner chose not to have a checker tool (plan Q4 (c)).
What decides whether the fields are right is the robot: the safety scenarios of stages S8a
(turning in place next to a post) and S8b (stopping for boxes), measured in Gazebo. The table
shows the reasoning behind the polygons and how much room each one has, so a change to
`robot.yaml`, `controllers.yaml` or the fields can be read at a glance. It always exits 0 once it
has printed the table, whatever the spares; it exits 1 only when it cannot read a file. The model
reproduces the plan's `sweep_check.py --reaction 0.25` exactly, and the comments in
`nav2_params.yaml` quote its needs. One difference since the goal-end stage: the plan's script
spreads its 7 x 7 commands over the band itself, the tool over the band cut to the base's
limits, so for `catch_all` (then -1.25 … 1.25 m/s) the commands differ, and its front need is
1.1829 m instead of 1.1833 and its rear -0.5508 instead of -0.5506; to the millimetre the table
is the same. Its precision is about 1 mm: with 1 ms steps, two of the needs in the table grow by
1 mm (`fast`'s rear to -0.370 and `catch_all`'s sides to 0.871), and `catch_all`'s front by
0.6 mm (1.1835). So the spares under 1 mm, at the rear of
`aisle` and `fast` and at the sides of `fast`, are within the model's precision. Those two rear
needs are little more than the outline's own rear plus the margin, 0.32 + 0.05 m. More commands
per band change little (checked on 2026-12-12, stage S8c): with 41 x 41 commands instead of
7 x 7, every need stays within 0.2 mm except `catch_all`'s front, which grows by 1.9 mm to
1.1848 m. That is still 5 mm inside its 1.19 m polygon.

`safety_fields` reads `nav2_params.yaml` from `warehouse_navigation`'s share directory, but this
package cannot declare a dependency on `warehouse_navigation`, which depends on this one: colcon
refuses the cycle. If `warehouse_navigation` is not built, the tool says so; build it, or pass
`--nav2-params`.

## Revisions

| Rev | Phase | Change |
|---|---|---|
| A | 1 | Body, drive with sphere wheel collisions, casters, ros2_control for `gz` and `mock` |
| B | 1 | 360° lidar puck on the deck (`scan`), IMU through ros2_control; body restyled in safety yellow and charcoal with a tote tray, an emergency-stop button and a status light. A front-left corner scanner in a groove around the body (264°, scan plane 0.20 m) came first; the owner replaced it on 2026-11-05 |
| C | 3 | Two corner lidars, `scan_corner_fl` (front-left, +45°) and `scan_corner_rr` (rear-right, -135°), 264° at 0.17 m, in a groove round the body (0.14-0.20 m, 3 cm deep); `robot.yaml` gains `operating_limits` (Nav2's speeds and braking), next to the safety-field inputs `safety` of stage S2b. No tote yet (Phase 4) (current) |

Later revisions (charging contacts, cameras, ...) are listed in plan §2.6.

## Checking a change

Nothing checks this package automatically
([ADR-008](../../docs/decisions/ADR-008-develop-on-main-without-automated-tests.md)). After
changing `robot.yaml`, a xacro file or `controllers.yaml`, rebuild and check by hand:

```bash
xacro $(ros2 pkg prefix warehouse_description)/share/warehouse_description/urdf/robot.urdf.xacro \
  namespace:=robot1 hardware:=gz > /tmp/robot.urdf
check_urdf /tmp/robot.urdf          # prints the link tree
```

then run the robot and go through
[Checking the robot by hand](../warehouse_bringup/README.md#checking-the-robot-by-hand). Numbers
that are in both `robot.yaml` and `controllers.yaml` (wheel radius and separation, the speed and
acceleration limits, the IMU rate and its noise as covariances σ²) must be changed together.
