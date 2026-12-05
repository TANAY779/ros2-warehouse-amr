# The costmap filter masks

The six files in this folder are the masks of Nav2's keepout and speed filters: three map files
(YAML) and their images (PGM), in nav2_map_server's format. `ros2 run warehouse_layout generate`
writes them from `warehouse_layout/config/layout.yaml` (its keepout and speed zones and
`zones.margins`), the robot's size in `warehouse_description/config/robot.yaml` and Nav2's top
speed and braking in `../config/nav2_params.yaml`. Do not edit them: edit those files and
generate again. They are committed with the code, like the Gazebo world (plan P2-D1), and CMake
installs this folder.

| Mask | Read by | Values | Mode |
|---|---|---|---|
| `keepout_global` (planning) | the KeepoutFilter of the global costmap | 100 within 0.65 m of a keepout zone (the core); 99 down to 1 out to 0.95 m (the ramp); 0 beyond | scale |
| `keepout_local` (controller) | the KeepoutFilter of the local costmap | 100 within 0.10 m of a keepout zone; 0 beyond | trinary |
| `speed` | the SpeedFilter of the local costmap | the speed limit x 100: 30 within 0.80 m of a 0.3 m/s zone, 50 within 0.70 m of a 0.5 m/s zone; 0 (no limit) elsewhere | scale |

All three use the layout's own grid: 636 x 428 cells of 0.05 m with the south-west corner at
(-2.2, -2.7), the hall plus 0.5 m. The filters look cells up by position, so the masks need not
share the SLAM map's grid. The [warehouse_layout README](../../warehouse_layout/README.md#the-keepout-and-speed-masks)
explains why there are two keepout masks, where each margin comes from, and the encoding.

From the workspace root:

```bash
ros2 run warehouse_layout generate --check                # exits 1 while a mask is out of date
ros2 run warehouse_layout masks --report                  # rules, margins, grids, cell hashes, poses
ros2 run warehouse_layout masks --overlay /tmp/masks.png  # the masks over the SLAM map
```

`../launch/costmap_filters.launch.py` serves them: one mask server per file publishes it on a
latched topic (`/keepout_global_filter_mask`, `/keepout_local_filter_mask`,
`/speed_filter_mask`), and `sim.launch.py navigation:=true` starts it. Its `masks:=` argument
takes another folder with the same three map files (default: this one, installed), and refuses
one that lacks any of them. Check H9 in the
[package README](../README.md#checking-nav2-by-hand) compares each published mask's grid and the
sha256 of its cells with what `masks --report` prints. After `generate`, build again: the
servers read the installed copies.
