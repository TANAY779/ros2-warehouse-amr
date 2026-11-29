# Phase reports

One learning report per finished phase, written for someone learning ROS 2: what was built,
the concepts behind it, what went wrong and how it was fixed, and hands-on exercises. Each
finished phase adds `phase-NN-<name>.md` here before its `phase-N` tag; the current state of
every feature is in [PROJECT_STATUS.md](../PROJECT_STATUS.md).

| Phase | Report | Summary |
|---|---|---|
| 0 | [Repository foundation](phase-00-foundation.md) | Workspace layout, ament lint gates, pre-commit, CI, dev containers, ADRs, git workflow, and the bugs verification found |
| 1 | [The robot, its controllers and the first drive in Gazebo](phase-01-robot-description.md) | URDF/xacro from one `robot.yaml`, TF, ros2_control (Gazebo and mock hardware), gz sensors and the ros_gz bridge, QoS, diff-drive odometry, the EKF, namespaces, sim time, launch files and launch_testing; the problems found and the measured results; exercises including recording the demo GIF |
| 2 | [The warehouse world, its map and localization](phase-02-warehouse-world.md) | The warehouse generated from one `layout.yaml` (fit rules, byte-identical generated files, SDF for a rendering lidar, one frame for map and world), occupancy grids, SLAM with slam_toolbox, lifecycle nodes, transient local, AMCL's particle filter, the `map -> odom -> base_footprint` chain, checking a map with ICP, evaluation from bags and the IMU's noise; the problems found, the measured results, and exercises including your own map by teleop |
| 3a | [Nav2 navigation](phase-03a-nav2-navigation.md) | Nav2's servers, plugins and behaviour trees, lifecycle bonds on the wall clock, one container per robot and the route of its parameters, topic names in a namespace, reading the running system back by hand, costmaps (voxels, inflation), Smac 2D, the Rotation Shim and Regulated Pure Pursuit, the held command age, the collision monitor's speed bands, twist_mux and the manual mode, actions and `nav2_simple_commander`, benchmarking on a frozen goal set, the physics step; the problems found (the stall at aisle mouths among them), the measured results, and exercises from a goal to a silent default |
