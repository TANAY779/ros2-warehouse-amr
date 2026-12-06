# warehouse_layout

The warehouse from one file (plan D8). `config/layout.yaml` describes the hall, the shelf rows,
the packing station, the docks, the spawn poses, the zones and the look. This package reads
it, checks it against a schema, derives everything else from it (bays, slots, aisles, pick
poses, dock poses, keepout and speed zones, floor markings), checks the fit rules that make the
warehouse work for our robot, and draws a to-scale preview.

Pure Python, no ROS nodes: everything here runs without a ROS graph. The robot's
dimensions come from `robot.yaml` through `warehouse_description.robot_config`.

From the same `layout.yaml` it generates files that are committed to git: the Gazebo world,
the location registry, the expected inventory ([Generated files](#generated-files)) and the
three masks of Nav2's keepout and speed filters
([The keepout and speed masks](#the-keepout-and-speed-masks)). Two map tools compare the layout
with what the lidar sees ([Map tools](#map-tools)): `rasterize` draws the map an ideal SLAM run
would make, and `check_map` measures how well a saved map lines up with the layout. The `masks`
command checks the masks against their rules.

## Try it

After `colcon build --symlink-install` and `source install/setup.bash`:

```bash
ros2 run warehouse_layout preview --out /tmp/layout.png    # draws it, prints the fit rules
ros2 run warehouse_layout generate                         # from the workspace root
ros2 run warehouse_layout generate --check                 # exit 1 if a generated file is stale
ros2 run warehouse_layout rasterize --out /tmp/layout_map  # the map the lidar would make
ros2 run warehouse_layout check_map /tmp/layout_map.yaml --overlay /tmp/overlay.png
ros2 run warehouse_layout masks --report                   # the masks against their rules
ros2 run warehouse_layout masks --overlay /tmp/masks.png   # the masks over the SLAM map
```

`preview` prints one `[PASS]` or `[FAIL]` line per fit rule with what it measured, writes the
PNG and exits with 1 if a rule fails (the picture is written anyway, so you can see what is
wrong) or 2 if `layout.yaml` does not match the schema. `--layout FILE` draws another file,
for example an edited copy; `--robot FILE` uses another `robot.yaml`.

**Edit workflow:** change `config/layout.yaml`, run `preview` and look at the picture, run
`generate`, look at the result in Gazebo (`ros2 launch warehouse_bringup sim.launch.py
world:=warehouse`), and commit `layout.yaml` together with the generated files. With
`--symlink-install` the installed files are links to the source files, so no rebuild is needed
between edits (only after a new file appears).

## Files

| File | What it does |
|---|---|
| `config/layout.yaml` | The single source of the warehouse (schema below) |
| `warehouse_layout/model.py` | `load()` reads and checks `layout.yaml` and returns a `Layout`: the hall and every solid object as boxes, row segments with bays and slots, aisle segments, pick poses, stations, docks, spawns, fences, zones, corridors, routes, markings, inventory settings and style. A malformed file raises `LayoutError` naming the bad key |
| `warehouse_layout/rules.py` | The fit rules (plan §3.6): one function per rule, each returning a `RuleResult` whose violations name the object at fault; `check()` runs them all |
| `warehouse_layout/geometry.py` | Plan-view geometry: axis-aligned boxes, polygons, distances, segment and ray tests |
| `warehouse_layout/preview.py` | The `preview` command (matplotlib, no display needed) |
| `warehouse_layout/cli.py` | The `generate` command: writes the generated files into the source tree, or compares them (`--check`). Each file is an `Output` that holds its bytes, so the binary mask images go the same way as the text files |
| `warehouse_layout/world.py`, `registry.py`, `inventory.py` | The generators of the Gazebo world, the location registry and the expected inventory |
| `warehouse_layout/formatting.py` | What makes the generated files byte-identical run to run: fixed number formats, YAML written as text, the do-not-edit notice |
| `warehouse_layout/occupancy.py` | Map files in map_server's format (a YAML file and a PGM image): `OccupancyMap`, `load()` as the map tools read them, `save()` as map_saver_cli writes them, `encode()` in trinary or scale mode, and `load_published()`, which gives the cell values map_server publishes (1-99 included). A malformed file raises `MapError` naming the file and the problem |
| `warehouse_layout/rasterize.py` | What the lidar sees at its scan plane: `surfaces()` (the faces it can see, as points with directions), `grid()` (the layout's own grid, which the masks share) and `rasterize()` (the map an ideal SLAM run would make); the `rasterize` command |
| `warehouse_layout/check_map.py` | The `check_map` command: the ICP fit of a map to the faces, the distances, the acceptance criteria and the overlay picture |
| `warehouse_layout/masks.py` | The keepout and speed masks: their margins (from `zones.margins` and `robot.yaml`, whose operating limits Nav2's velocity smoother must repeat), each cell's exact distance to a zone, the three masks and their files |
| `warehouse_layout/mask_report.py` | The `masks` command: the nine mask rules, the margins, each mask's grid and cell hash, the registry poses against the masks, and the overlay picture |
| `generated/locations.yaml`, `generated/expected_inventory.yaml` | Generated and committed: do not edit (the world goes to `warehouse_gazebo/worlds/`) |

## Frame and units

Every coordinate is in the **map frame, which is the Gazebo world frame**. Its origin is
robot1's spawn pose, facing +x: the mapping run starts there, so the SLAM map lines up with
the world with no correction step (a fit rule keeps robot1 at the origin). x points east, y
north, yaw is counter-clockwise from +x (REP-103). Metres, radians, m/s; colours are sRGB
`'#rrggbb'`. The hall's inner wall faces are at x -1.5 / 28.5 and y -2.0 / 18.0.

Positions on a wall (`span`, `at`, the pilaster lists) are measured along it: x on the south
and north walls, y on the west and east walls.

## Schema (`schema_version: 1`)

Unknown keys are errors, so a typo cannot be silently ignored. Every `id` must be letters,
digits and `_`; in Python an object's `id` is its `name`, so no attribute shadows the builtin
`id`.

| Section | Keys |
|---|---|
| top level | `schema_version`, `name` (the world's name), `seed` (makes the random inventory repeatable) |
| `hall` | `x`, `y` (inner wall faces as `[low, high]`), `wall_thickness`, `wall_height`; optional `recesses` (`id`, `wall`, `span`, `depth`: the wall steps out round a doorway), `doors` (`id`, `wall`, `span`: visual only), `pilasters` (`size: [along, out]` and a list of positions per wall) |
| `shelving` | `depth`, `bay_width` (upright to upright), `upright`, `plinth_height` (its top is level 1), `board_heights` (tops of levels 2, 3, ...), `board_thickness`, `top_height`, `positions_per_level`, `end_guard: {depth, height}` |
| `blocks` | `id`, `y_start`, `bays`: rows run north-south through every block; bay numbers continue from block to block |
| `rows` | `id` (one letter, see slot IDs), `x_face`, `face` (`+x` or `-x`: the way the face looks), optional `bays: {<block>: n}` for a shorter row |
| `aisles` | `id`, `rows: [west, east]`: two rows facing each other. Every row belongs to exactly one aisle |
| `packing_stations` | `id`, `counter: {x, y, height}` (solid to the floor), `drop: {x, y, yaw}` |
| `docks` | `pedestal: {width, depth, height}`, `contact_bar: {width, depth, height}`, `plate_height`, `tag_setback`, `staging_distance`, `keepout_margin: {side, front}`, `units` (`id`, `wall`, `at`) |
| `spawns` | `<robot>: {x, y, yaw}` |
| `fixtures` | `id`, `kind` (picks the colour), `x`, `y`, `height`: solid boxes from the floor |
| `fences` | `id`, `path` (segments parallel to x or y), `gates` (`segment` index from 0, `span`), `thickness`, `kick_plate_height`, `height` |
| `zones` | `pick_aisle_speed`, `keepout` (`id`, `polygon`), `speed` (`id`, `limit`, `polygon`), `margins` (`localization`, `raster_cell`, `keepout_ramp`, `speed_filter_latency`: the inputs of the masks' margins, [below](#where-the-numbers-come-from)) |
| `corridors` | `id`, `at: [x, y]`, `axis`: where the corridor rule measures a clear width |
| `markings` | `line_width`, `bay_margin`, `zebras` (`id`, `x`, `y`, `stripe`, `walk`) |
| `inventory` | `fill_ratio`, `skus`, `tote: {length, width, height, setback}` |
| `style` | `show_totes`, `wall_band_height`, one colour per element (see [The look](#the-look)), `fixtures: {<kind>: colour}` |
| `routes` | `<name>: [[x, y], ...]`: waypoints for the route driver |

## What the model derives

| Object | Names | How |
|---|---|---|
| Walls | `wall_south`, `wall_east_1`, `loading_door_back`, ... | The south and north walls run past the corners; a recess splits its wall and adds a back and two side walls |
| Row segments | `A_south`, ... (solids `shelf_A_south`, `guard_A_south_s`, `guard_A_south_n`) | One per row and block; bays of `bay_width` with an upright at each end; a solid end guard at both ends. A shelf is solid only to its plinth: the lidar sees through the levels above |
| Slots | `C07-2-1` | Every level of every bay has `positions_per_level` slots sharing the clear opening; a tote's front stands `setback` behind the face |
| Aisle segments | `aisle_1_south`, ... | Between the two faces, from end guard to end guard |
| Pick poses | `pick_1_02`, ... | On the aisle centreline at each bay centre, yaw +π/2: the Phase 7 side cameras then see both faces. 36 in all |
| Docks | `dock_1` (solids `dock_1_pedestal`, `dock_1_bar`, `dock_1_plate`; poses `dock_1_docked`, `dock_1_staging`) | Pedestal against the wall, contact face `tag_setback` in front of it; docked pose half the robot's length out from the contact face (robots dock forwards), staging `staging_distance` further |
| Zones | `dock_1_bar_keepout`; speed zones named like the aisle segments | A keepout box round each dock's plate and bar (below the scan plane); a `pick_aisle_speed` zone over each aisle segment |
| Markings | `robot1_parking_bay`, `dock_1_bay`, `aisle_1_south_stripe_s`, `staff_crossing_1`, ... | Parking bays round the spawns, dock bays from the contact face to beyond the staging pose, a stripe across each aisle mouth, the zebra bands |
| Goals | `spawn_robot1`, `drop_pack_1`, `dock_1_staging`, `pick_*` | `Layout.goals()`: the poses robots are sent to and stop at (docked poses are not goals: the robot touches the dock there) |

**Slot IDs:** `<row><bay:02d>-<level>-<position>`, for example `C07-2-1` is row C, bay 07, level 2
(the first board), position 1 (the south one). Regex `^[A-HJ-NP-Z][0-9]{2}-[1-9]-[1-9]$`: row
letters skip I and O, which read like 1 and 0 on a label. 69 bays x 3 levels x 2 positions =
414 slots.

## Fit rules

`rules.py` derives every robot-dependent limit from `robot.yaml` (Rev C: 0.64 x 0.48 m, padding
0.04 m, so a padded circumscribed radius R = hypot(0.36, 0.28) = 0.456 m; the puck's scan plane
0.34 m, which the map is made from).

| Rule | Value | Derivation |
|---|---|---|
| `pick_aisle_width` | exactly 1.60 m between the faces | Turning in place on the centreline needs 2 x (R + 0.10) = 1.11 m; the centreline (0.80 m from each face) stays outside Nav2's 0.70 m inflation; the tag rule below caps the width at about 1.62 m (P2-D3) |
| `corridor_width` | >= 2.40 m clear | Plan §2.6. Measured along each `corridors` entry to the first solid or keepout zone: main aisle 3.40, at the docks 4.60, mid cross aisle 2.50, north cross aisle 2.80, west aisle 2.70 (at a pilaster), office corridor 2.50, east corridor 2.50, column corridor 3.45 m |
| `goal_clearance` | free circle >= 0.556 m round every spawn, drop, staging and pick pose; no keepout within 0.456 m | R + 0.10 m, so the 0.48 m stopped/rotating safety field never blocks the turn away from a goal. Tightest: the drop pose, 0.600 m from the counter |
| `visibility` | solid from the floor to >= 0.40 m; nothing overhangs below 1.20 m | The lidar sees only its scan plane: 0.34 + 0.06 m. Only the dock contact bars (0.12 m) and base plates (0.01 m) are lower, on purpose, and each lies inside a keepout box. No overhang up to the Rev E mast top (1.10 m) + 0.10 m: totes stay behind the face the lidar sees |
| `docks` | docked = contact face + 0.32 m; staging 0.70 m further; bar <= 0.15 m; pedestal face 0.25 m behind the contact face | Plan §2.6 (D10); 0.32 m is the robot's half length from `robot_config` |
| `spawns` | robot1 at (0, 0, 0); spawns >= 1.11 m apart | Map = world (above); two goal circles side by side |
| `totes` | <= 230 totes, flush with the shelf face | D23 reserves ArUco IDs 20-249 for totes; 414 slots x 0.5 = 207. Flush, because the tag rule below has no spare margin |
| `containment` | everything inside the hall, no two objects overlap, slot IDs unique and valid | Touching is fine, and so are parts of one object (a row and its guards, a fence's pieces) |
| `routes` | waypoints >= 0.556 m and segments >= 0.40 m from objects; the robot's half width out of every keepout | The driver turns in place at waypoints (a goal circle); along a segment, half the robot's width (0.24 m) + 0.16 m for steering error |

**The Phase 7 tag rule** (why aisles are 1.6 m and totes flush). A side camera (640 px wide,
horizontal field of view 1.57 rad) has a focal length f = 320 / tan(0.785) = 320.3 px. A 0.12 m
tag at distance d spans f x 0.12 / d pixels and must be at least 40 px (D23). The robot keeps
within 0.15 m of the centreline, so the far face is at most half the aisle + 0.15 m away:

- 1.6 m aisle: d = 0.80 + 0.15 = 0.95 m, 40.4 px. The widest aisle that still gives 40 px is
  2 x (320.3 x 0.12 / 40 - 0.15) = 1.62 m.
- Totes 2 cm back from the face: d = 0.97 m, 39.6 px, too small: totes stand flush (setback 0).
- A 1.8 m aisle (rejected in P2-D3): d = 1.05 m, 36.6 px.

## The look

Every colour of the world and the preview is in `style:`, so changing the look is one edit
(the owner's design decision of 2026-11-05):

- **Racks:** plain industrial, the same in every aisle: dark plinth `rack_plinth`, steel
  uprights `rack_upright`, orange boards `rack_board`, steel end guards `rack_guard`.
- **Bare shelves until Phase 7:** `show_totes: false`. The expected inventory (which slot holds
  which SKU) is still generated, because it is data for Phase 8; setting `show_totes: true`
  puts its totes on the shelves in colour `tote`.
- **Infrastructure:** violet packing counter, green dock pedestals with copper contact bars, a
  red fire point, grey fixtures (`style.fixtures` by kind), off-white walls with a slate band
  below `wall_band_height`, concrete floor.
- **Floor paint:** keepouts red-tinted with a red border, the 0.3 m/s zones amber, a white zebra
  crossing, white parking bays and aisle-mouth stripes, green dashed dock bays. Safety yellow is
  left to the robot.

## Generated files

`ros2 run warehouse_layout generate`, run from the workspace root, reads
`src/warehouse_layout/config/layout.yaml` and, from `src/warehouse_description/config/robot.yaml`,
the robot's size and its operating limits (the source tree, not the install; `--src` points
elsewhere). It stops with an error while Nav2's velocity smoother in
`src/warehouse_navigation/config/nav2_params.yaml` does not repeat the top speed and the braking
(below). Then it writes:

| File | What it holds | Read by |
|---|---|---|
| `src/warehouse_gazebo/worlds/warehouse.sdf` | The Gazebo world: 32 static models (with the ground plane), 461 visuals, 89 collisions (a box per solid of the layout, and the ground plane) | `gazebo.launch.py world:=warehouse` |
| `generated/locations.yaml` | Poses by location ID (3 spawns, 1 drop, 3 docked and 3 staging poses, 36 picks with their aisle and bays), the docks' contact and tag points, the 8 pick-aisle segments, the keepout and speed zones, the routes | spawn poses in `sim.launch.py`, Phase 4 location lookups, Phase 5 docking, the route driver |
| `generated/expected_inventory.yaml` | 207 totes in 414 slots: per slot the tote ID (also its ArUco tag ID, 20 and up) and its SKU; 60 SKUs, each in 3 or 4 totes | Phase 8 inventory checks; the world shows these totes when `style.show_totes` is true |
| `src/warehouse_navigation/masks/{keepout_global,keepout_local,speed}.{yaml,pgm}` | The three masks of the costmap filters, each a map file and its image: 636 x 428 cells of 0.05 m ([The keepout and speed masks](#the-keepout-and-speed-masks)) | Nav2's keepout and speed filters, from stage S6b; `masks --report` |

It prints what it wrote, rewrites only files whose bytes changed, and warns if the layout breaks
a fit rule. `generate --check` writes nothing and exits 1, naming the file, if one is stale or
missing.

**Committed, not built (plan P2-D1).** A layout change then shows up in review as a change to
the world and the registry, and Gazebo and later nodes load plain files. The cost is that a
generated file can go stale: every one starts with a do-not-edit notice, and `generate --check`
compares them with what the layout gives now.

**Same layout, same bytes.** Numbers are printed with a fixed number of decimals (6 in YAML, 4
in SDF), never with `str()`, whose shortest round-trip text can change with the order of a
calculation (`0.1 + 0.2` prints `0.30000000000000004`). Lists are written in the layout's
order, never in a set's (Python orders a set of strings differently in every process). The
inventory's randomness comes from `random.Random(seed).random()`, the one part of `random`
whose sequence Python keeps the same across versions. No dates.

**The world** (`world.py`):

- The physics (1 ms steps) and the five systems of `empty.sdf`: a world that lists any
  `<plugin>` loads only those (warehouse_gazebo README).
- One static model per object (the walls with pilasters and doors, each shelf row segment, the
  packing station, each dock, each fixture, the fence, the floor paint) and one collision box per
  solid of the model, named `<solid>_collision`: what a robot can hit is what the fit rules
  checked. One box per shelf segment keeps the physics cheap (P2-D6).
- The lidar (`gpu_lidar`) sees visuals, not collisions, so every solid has a visual that fills
  its footprint from the floor to above the scan plane: the shelf plinth, the fence's kick plate,
  the guards. Below 1.20 m no visual reaches out of the solids.
- Racks: a dark plinth up to level 1, open uprights (a square post at the face and one at the
  back, so cameras can look into the bays), orange level boards and a top board, steel end
  guards.
- Floor paint: boxes 1 to 6 mm thin without collision. Each kind has its own height (speed and
  keepout tints, their borders, white lane paint, dock bays), and parts that pass through others
  stay 2 mm inside them: two faces in one plane flicker in the renderer (z-fighting).
- Colours: `style:` colours are sRGB. Gazebo's ogre2 renderer treats material colours as linear
  light and stores the picture as sRGB, so `world.py` converts them. Measured: a surface that
  emits 0.2 shows as pixel value 123 and 0.5 as 187, the sRGB codes of those values; written
  unconverted, every colour would look washed out.
- Every pose is in the map frame and every model stays at the origin, so a number in the SDF is
  the number in `layout.yaml` and the preview, and a layout edit changes only the lines of the
  parts it moves.

## Map tools

The lidar scans one plane, 0.34 m above the floor (`scan_plane_height`, from `robot.yaml`). It
sees a solid if that plane cuts it: walls, pilasters, shelf plinths, guards, the counter, dock
pedestals, the fence's kick plates and the fixtures. It never sees the dock contact bars
(0.12 m) or base plates (0.01 m). The Gazebo world is generated to agree (`world.py`, above), so
the layout's solids are exactly what the lidar can see. Both tools start from there.

### rasterize: the map an ideal SLAM run would make

```bash
ros2 run warehouse_layout rasterize --out /tmp/layout_map    # layout_map.yaml and .pgm
```

```text
wrote /tmp/layout_map.yaml and /tmp/layout_map.pgm: 636 x 428 cells of 0.05 m, origin (-2.2, -2.7, 0)
6473 occupied cells (the faces the lidar sees at 0.34 m), 214869 free, 50866 unknown
below the scan plane, so not drawn: contact_bar, dock_plate
```

- **Occupied:** the cells just behind every face the lidar can see (a solid cell next to a free
  one). That is where its beams end, so a SLAM map has its occupied cells there too.
- **Free:** the rest of the hall floor, including the floor under the dock contact bars.
- **Unknown:** what the lidar cannot see: the inside of the solids (shelf plinths, the office)
  and everything behind the walls.
- **Map frame = world frame:** the origin's yaw is 0 and its lower-left corner sits on a
  multiple of 0.05 m, so cell edges fall on the layout's round numbers (the hall's inner faces
  at x -1.5 / 28.5, y -2.0 / 18.0). Nothing has to be shifted or turned.

It is the fallback map of plan risk R6 (AMCL can run on it if the SLAM map fails), and in
Phase 3 the grid on which the keepout and speed masks are drawn. Measured in Gazebo on the smoke
route (2026-11-08): AMCL on this map converged after 1.62 m and then stayed within 0.096 m of
ground truth (mean 0.041 m); on the SLAM map, within 0.076 m (mean 0.019 m). `--resolution` changes the
cell size; `--layout` and `--robot` work as in `preview`. The same layout always gives the same
bytes.

The files are what `map_saver_cli` writes in trinary mode, so `map_server` loads them as they
are. The PGM holds one byte per cell, north row first: 0 (black) occupied, 254 free, 205
unknown. The YAML:

```yaml
image: 'layout_map.pgm'
mode: trinary
resolution: 0.05
origin: [-2.2, -2.7, 0.0]     # x, y, yaw of the image's lower-left corner
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

**Why `free_thresh` is 0.196, not 0.25.** map_server turns a pixel into an occupancy of
1 - value / 255. An unknown pixel (205) gives 50 / 255 = 0.19608. With `free_thresh: 0.25` it
would load as free, and everything behind the walls would become floor. map_saver_cli writes
0.196 in trinary mode for this reason, and so does `rasterize`. Keep it if you edit a map by
hand.

### check_map: does a saved map line up with the layout?

For the SLAM map of plan F5, saved with `map_saver_cli`:

```bash
ros2 run warehouse_layout check_map src/warehouse_navigation/maps/warehouse.yaml --overlay /tmp/overlay.png
```

On the rasterized layout it prints:

```text
map /tmp/layout_map.yaml: 636 x 428 cells of 0.05 m, origin (-2.2, -2.7, 0), 6473 occupied
layout "warehouse": 33433 points on the faces the lidar sees at 0.34 m
best fit after 4 ICP iterations: 6473 of 6473 cells within 0.25 m of a face took part
[PASS] best-fit offset <= 0.05 m: 0.001 m (move the map x +0.000, y +0.001 m)
[PASS] best-fit rotation <= 0.2 deg: 0.001 deg (turn the map -0.001 deg)
[PASS] 95% of occupied cells within 0.10 m of a face: 100.0% (P50 0.025 m, P95 0.026 m, max 0.03 m)
[PASS] at most 1% of occupied cells farther than 0.25 m from every face (ghost walls): 0.00% (0 cells)
[PASS] map origin yaw 0: 0 rad
wrote /tmp/overlay.png
5 of 5 map checks pass
```

On the committed SLAM map (`src/warehouse_navigation/maps/warehouse.yaml`) all five lines pass:
offset 0.043 m (move the map x -0.022, y -0.036 m), rotation 0.015 deg, 100 % of the 7285 occupied
cells within 0.10 m (P50 0.012 m, P95 0.055 m, max 0.06 m), no ghost cells, yaw 0.

It takes the centre of every occupied cell, fits the cells to the faces the lidar can see (ICP,
below), and then measures each cell's distance to the nearest face after that fit. The lines
are plan F5's acceptance criteria:

| Line | What it measures | Passes when | Why that limit |
|---|---|---|---|
| best-fit offset | How far the fit moves the map's origin (robot1's spawn) to put the map on the layout, and that move in x and y | <= 0.05 m | One cell. The map frame must be the world frame (P2-D2), or every AMCL pose is off by the same amount |
| best-fit rotation | How far the fit turns the map, about the origin | <= 0.2 deg | Turning 0.2 deg moves a wall 30 m away by 0.10 m (two cells) |
| within 0.10 m | The share of occupied cells within 0.10 m of a face; also the median distance (P50), the distance 95 % of the cells stay within (P95) and the largest | >= 95 % | SLAM draws a wall one or two cells thick; the lidar's noise is 0.01 m |
| ghost walls | The share of occupied cells farther than 0.25 m from every face | <= 1 % | A cell that far from every face is a wall that is not there: a false loop closure that doubled an aisle, or something in the world that is not in `layout.yaml` |
| origin yaw | The yaw in the map's `origin` | 0 | Nav2's AMCL and costmaps use only the origin's x and y, and the Phase 4 dashboard draws the map unturned |

A cell's centre lies half a cell (0.025 m) from the face it holds, so a perfect map reads P50
0.025 m. A SLAM map can read less (0.012 m above): slam_toolbox marks the cell in which a beam
ends, and that cell can lie on either side of the face. Exit codes: 0 every line passes; 1 a line fails, or no fit is possible (an empty map,
or a map of somewhere else); 2 the map file, `layout.yaml` or `robot.yaml` cannot be read,
or the overlay cannot be written. A malformed map file gives an error that names the file and
the problem, for example
`missing key resolution`. check_map reads maps as map_server does, in trinary or scale mode.

**The overlay** draws the map where the file places it, with the layout's faces in blue on top.
Cells within 0.10 m of a face are black, cells 0.10-0.25 m away amber squares, ghost cells red
crosses; those distances are measured after the fit. So the colours show the map's shape
(blurred or ghost walls), and a gap between the black cells and the blue lines shows an offset
or a turn: a map turned by 1 degree drifts away from the faces the farther it is from the
origin. The picture is written even when a line fails (or no fit is possible).

### Why ICP

To measure how far the map is from the layout, each occupied cell must be paired with the face
it belongs to; but to pair them, you must already know how the map sits on the layout. ICP
(iterative closest point) breaks this loop by alternating:

1. Pair every cell with the nearest face point. A KD-tree (`scipy.spatial.cKDTree`) finds it
   among the 33,000 face points by narrowing down the space instead of comparing with every
   point, so all the cells are paired in a few milliseconds.
2. Solve for the small turn and shift that best move the cells onto their faces (least
   squares).
3. Move the map and pair again. Stop when the map stops moving.

- **Point-to-plane:** a cell is pulled across its face, never along it. A cell on a long wall
  has no true partner along the wall (its nearest face point is just the foot of a
  perpendicular), so only the distance across the wall is an error. On the maps of Phase 2 it
  settles in 4 iterations; on maps shifted or turned on purpose it needed 4 to 16 and came
  within a millimetre, where the textbook point-to-point form (pull each cell towards the face
  point itself) needed 9 to 28 and stopped 2 to 3 mm short.
- **A shrinking cut-off:** pairs farther apart than a cut-off take no part, so ghost walls
  cannot drag the fit. The cut-off starts at 1.0 m, so a map that is off by more than a few
  cells is still caught (a 0.5 m shift or a 2 degree turn is found), and shrinks to 0.25 m,
  the ghost-wall distance.
- **Distances after the fit:** the offset and the rotation say where the map sits; the
  distances say what shape it has. A perfect map shifted by 0.15 m fails the offset line and
  passes the others, so the output tells you which problem you have.
- **About the origin:** the fit turns the map about the world origin, robot1's spawn, where
  the mapping run starts. Its result is the transform from the map frame to the world frame,
  which should be the identity (P2-D2).

## The keepout and speed masks

Nav2's costmap filters change a costmap wherever a *mask* tells them to. A mask is a map file
like the SLAM map (a YAML file and a PGM image in map_server's format), but its cells hold the
filter's values instead of free and occupied. `generate` writes three masks from the layout's
zones into `src/warehouse_navigation/masks/` (six files, committed like the world), and
`ros2 run warehouse_layout masks` checks them against the rules of plan §3.3. Since stage S6b,
`warehouse_navigation`'s `costmap_filters.launch.py` publishes them and the costmaps' filters
read them ([Keep-out and speed zones](../warehouse_navigation/README.md#keep-out-and-speed-zones)).

| Mask | Read by | Cell values | Mode |
|---|---|---|---|
| `keepout_global` (planning) | the KeepoutFilter of the global costmap: the planner | 100 (lethal) within 0.65 m of a keepout zone, the *core*; 99 down to 1 over the next 0.30 m, the *ramp*; 0 beyond | scale |
| `keepout_local` (controller) | the KeepoutFilter of the local costmap: the controller's footprint check | 100 within 0.10 m of a keepout zone; 0 beyond | trinary |
| `speed` | the SpeedFilter of the local costmap | the zone's limit x 100 (30 for 0.3 m/s, 50 for 0.5 m/s) within its speed margin, the lower where two meet; 0 (no limit) elsewhere | scale |

The keepout zones are the three in `layout.yaml` (machinery, forklift area, packer walkway) and a
box round each dock's plate and contact bar. The bars are 0.12 m high, below every lidar's scan
plane, so the planner learns about them only from the mask. The speed zones are the two in
`layout.yaml` (staff crossing and packing area, 0.3 m/s) and one per pick-aisle segment
(0.5 m/s).

### Why two keepout masks, and why they nest

The two halves of Nav2 check for collisions in different ways. The planner, Smac 2D, checks
only the cell under the robot's centre, and treats a cost of 253 or more as blocked. The
controller (Regulated Pure Pursuit, and the Rotation Shim before it) checks the robot's padded
outline against the local costmap and stops at 254. So one mask cannot serve both:

- the planner's mask must be grown by the robot's turning radius, because a centre that stands
  just outside it still needs room for the corners to swing;
- the controller's mask needs only the localization error, because the controller already
  checks the outline.

The two must **nest**: wherever the planner lets the robot's centre stand, the robot must be able
to turn in place without its padded corners touching the controller's mask. That sets the core:

```text
core = padded corner radius + localization + one cell diagonal
     = 0.456 + 0.10 + 0.071 = 0.627 m, rounded up to a whole cell: 0.65 m
```

The cell diagonal pays for the rasterising (below). `masks` measures the nesting itself: the
smallest gap between a cell outside the core and a cell of the controller mask is 0.500 m, more
than the padded corner radius of 0.456 m. A first draft sized the core from the unpadded 0.40 m
radius (0.55 m), and the two masks did not nest for turns in place.

### The ramp: our own inflation for zones

Nav2 never inflates a keepout cell: the filters run after every costmap layer, the inflation
layer included. With a bare core, Smac's cheapest path would run along the core's edge, and every
bit of tracking error would land in the controller's footprint check ("collision ahead"). So
beyond the core the planning mask falls from 99 to 1 over 0.30 m. The KeepoutFilter turns values
1-99 into costs 3-251, and Smac keeps away from those costs where there is room. Along a straight
zone edge the cells read 83, 66, 50, 34, 17 and 1 at 0.70, 0.75, ... 0.95 m. If a run passes
too close to a core, the ramp's width is the first thing to tune, then the core (by 0.05 m). S6b's
benchmark of goals 1-20 on 2026-12-06 needed neither: no keepout entry, and the robot's centre
stayed at least 0.51 m outside every core (goal 12, at the packers' walkway); the outline came no
nearer than 0.87 m to a zone
([`warehouse_system_tests` README](../warehouse_system_tests/README.md#measured-with-the-zones-stage-s6b)).

### Speed margins from braking

The SpeedFilter reads the cell under the robot's centre. When the centre reaches a speed zone's
mask, the robot must already be able to reach the zone's limit by the time it reaches the zone
itself. So each zone is grown by

```text
margin = (top² - limit²) / (2 x braking) + top x latency + localization
0.3 m/s zones: (1.0² - 0.3²) / 2.0 + 1.0 x 0.20 + 0.10 = 0.455 + 0.200 + 0.100 = 0.755 m -> 0.80 m
0.5 m/s zones: (1.0² - 0.5²) / 2.0 + 1.0 x 0.20 + 0.10 = 0.375 + 0.200 + 0.100 = 0.675 m -> 0.70 m
```

That is the braking distance from Nav2's top speed (1.0 m/s) at its braking rate (1.0 m/s²),
the distance driven while the new limit reaches the base (0.20 s: the local costmap updates at
10 Hz, then one controller period and one smoother period of 0.05 s each), and the localization
error, rounded up to a whole cell. Where the grown zones of two limits meet, the lower limit
wins (none meet in this layout).

### Where the numbers come from

| Input | Value | From |
|---|---|---|
| `localization` | 0.10 m | `zones.margins` in `layout.yaml`: how far AMCL's estimate may be off (its acceptance limit). It is the controller mask's whole margin and part of every other |
| `raster_cell` | 0.05 m | `zones.margins`: the masks' cell size, as the map's |
| `keepout_ramp` | 0.30 m | `zones.margins` |
| `speed_filter_latency` | 0.20 s | `zones.margins` |
| padded corner radius | 0.456 m | `robot.yaml`, through `robot_config`: the distance from the centre to a corner of the outline grown by Nav2's 0.04 m footprint padding |
| top speed, braking | 1.0 m/s, 1.0 m/s² | `operating_limits.max_velocity` and `-operating_limits.max_deceleration` in `robot.yaml`, through `robot_config`. Nav2 cannot read `robot.yaml`, so its velocity smoother repeats them as `max_velocity[0]` and `max_decel[0]` in `warehouse_navigation/config/nav2_params.yaml`; every command Nav2 sends passes the smoother. `generate` and `masks` stop with an error while the two differ (`masks.check_nav2_limits`) |

Only the top speed and the braking are typed in twice, and the tools check that copy. They are
the robot's limits, like its size, so `robot.yaml` holds them (plan §4.4) and Nav2 repeats them:
Nav2 cannot read `robot.yaml`, while the layout tools read it already. After a change to one of
these inputs, `generate --check` fails if the masks change, until they are written again;
`masks --report` prints each margin worked out from them.

### Rasterising and encoding

- **The grid** is the layout's own (`rasterize.grid()`): 636 x 428 cells of 0.05 m with the
  south-west corner at (-2.2, -2.7), the same grid `rasterize` draws on. The filters look a cell
  up by its position, so the masks need not share the SLAM map's grid.
- **A cell is in a grown zone if any part of it is**, its edges included. `cell_distances()`
  measures each cell's square against the zone's polygon exactly, not from the cell's centre,
  which can be off by half a cell diagonal. Distances are rounded to a micrometre, so a cell that
  just touches a margin is in on every computer. Every zone corner here lies on a multiple of
  0.05 m, so the first cell beyond a zone edge touches the edge: each mask reaches one cell
  (0.05 m) past its margin there, and a little more round a corner, never more than one cell
  diagonal (0.071 m). That cell also covers the half cell a costmap with other cell edges can
  lose, since a filter looks the mask up at each costmap cell's centre.
- **Scale mode** (the planning and speed masks): map_server loads a grey value p as
  round(100 x (1 - p / 255)), so `encode()` writes the value v as 2.55 x (100 - v), rounded: 255
  is 0, 128 is 50 and 0 is 100. One grey step is 0.39 of a value, so every value 0-100 has a grey
  value of its own. The controller mask is trinary, like the SLAM map (0 is 100, 254 is 0).
- **No unknown cells:** an unknown cell makes the SpeedFilter log an error and keep its last
  limit.
- **`cells sha256`:** the SHA-256 of a mask's values, one per line, row by row from the origin,
  the order of `nav_msgs/OccupancyGrid`. It is what
  `ros2 topic echo --once --field data <mask topic> | grep -oE -- '-?[0-9]+' | sha256sum` gives for
  the published mask, so check H9 of the
  [`warehouse_navigation` README](../warehouse_navigation/README.md#checking-nav2-by-hand)
  shows by hand that every published cell holds the intended value (plan §3.6).

### Goal poses against the zones

A goal pose must have its centre outside the core, so the planner can reach it, and its 0.556 m
goal circle (the padded corner radius plus 0.10 m, plan §2.6) clear of the controller mask, so the
turn when the robot leaves passes the footprint check. A first draft asked for the circle to clear
the grown planning mask, which counts the margin twice: all three dock staging poses failed it.
With this rule every goal pose passes; the staging poses, the tightest, have their centre 0.320 m
outside the core and their circle 0.264 m clear of the controller mask. The docked poses lie
inside the core on purpose: docking (Phase 5) drives there through the controller mask, so they
are listed as "docking only".

### The masks command

```bash
ros2 run warehouse_layout masks                           # one [PASS] or [FAIL] line per rule
ros2 run warehouse_layout masks --report                  # also the margins, grids, hashes and poses
ros2 run warehouse_layout masks --overlay /tmp/masks.png  # the masks over the SLAM map
```

Like `generate`, it reads the source tree (`--src`), and the SLAM map
`src/warehouse_navigation/maps/warehouse.yaml` (`--map`). It builds the masks as `generate`
does and checks nine rules:

| Rule | Checks |
|---|---|
| zones | every cell a keepout zone touches is 100 in both keepout masks |
| core | the planning mask is 100 within 0.65 m of a keepout zone, and nowhere else |
| ramp | beyond the core it holds 1-99, never rising with the distance, out to 0.95 m, and 0 beyond |
| controller | the controller mask is 100 within 0.10 m of a keepout zone, 0 elsewhere |
| nesting | the smallest gap between a cell outside the core and a controller-mask cell is at least the padded corner radius. It measures the gap between the cells' squares with a distance transform (`scipy.ndimage`) of the controller mask grown by one cell |
| speed | each speed zone's margin holds its limit x 100, the lower where two meet, and every other cell 0 |
| files | the six files are current, and map_server's rule (32-bit floats, `load_published()`) reads them back as exactly these values, none unknown |
| goal poses | every spawn, drop, staging and pick pose, as above |
| connectivity | the free space of the robot's centre on the SLAM map (known-free cells more than the padded inscribed radius, 0.28 m, from every occupied or unknown cell), minus the cores, is one region (counting regions over 0.1 m²) that holds every goal pose. The cores are looked up at the map's cell centres, as the global costmap's filter does |

Exit codes: 0 every rule passes; 1 a rule fails; 2 an input cannot be read, or the overlay
cannot be written. With `localization: 0.40` in a copy of `layout.yaml`, for example, the core
grows to 0.95 m, the staging circles reach 0.036 m into the controller mask, and the goal-pose and
connectivity rules fail.

The report on this layout (the pose table cut short: it lists all 46 registry poses, nearest a
zone first):

```text
Margins: how far each mask reaches beyond its zones
  core        padded corner radius 0.456 + localization 0.100 + cell diagonal 0.071 = 0.627 m, rounded up to a whole cell: 0.65 m
  ramp        0.30 m beyond the core, to 0.95 m: the planning mask falls from 99 to 1
  controller  localization 0.10 m
  speed 0.3   braking (1.0² - 0.3²) / (2 x 1.0) 0.455 + latency 1.0 x 0.20 0.200 + localization 0.100 = 0.755 m, rounded up: 0.80 m (mask value 30)
  speed 0.5   braking (1.0² - 0.5²) / (2 x 1.0) 0.375 + latency 1.0 x 0.20 0.200 + localization 0.100 = 0.675 m, rounded up: 0.70 m (mask value 50)
  (top speed 1.0 m/s and braking 1.0 m/s²: robot.yaml's operating_limits, which the velocity smoother in warehouse_navigation/config/nav2_params.yaml repeats)

Masks, on the layout's grid (0.05 m cells, south-west corner (-2.2, -2.7)); generate writes them into src/warehouse_navigation/masks/
  keepout_global  planning keepout mask, scale mode: 53,700 cells at 100, 9,192 cells at 1-99
                  grid: resolution 0.05000000074505806 (0.05 as a float32), width 636, height 428, origin (-2.2, -2.7, 0.0)
                  cells sha256 810b95aad433faa95cc013bc85166a8c5870e62cb334a94ee1e2f59076ff3dad
  keepout_local   controller keepout mask, trinary mode: 36,384 cells at 100
                  grid: resolution 0.05000000074505806 (0.05 as a float32), width 636, height 428, origin (-2.2, -2.7, 0.0)
                  cells sha256 d55f7111a4b2a3b43fbd7aaed50f040e673cea03f8692c0a0020634580b60a8e
  speed           speed mask, scale mode: 23,802 cells at 30, 55,040 cells at 50
                  grid: resolution 0.05000000074505806 (0.05 as a float32), width 636, height 428, origin (-2.2, -2.7, 0.0)
                  cells sha256 480cfe1a06faa30df43f212621442732352f977e55f6fd309232c36dec3bc5bf

Registry poses (46), nearest a keepout zone first. centre-to-core: distance - 0.65; circle-to-controller: from the 0.556 m goal circle to the nearest controller-mask cell
  pose            kind         nearest keepout    distance centre-to-core circle-to-controller  goal rule
  dock_1_docked   dock_docked  dock_1_bar_keepout    0.270         -0.380               -0.436  docking only
  dock_1_staging  dock_staging dock_1_bar_keepout    0.970         +0.320               +0.264  PASS
  drop_pack_1     drop         packer_walkway        1.400         +0.750               +0.694  PASS
  spawn_robot2    spawn        packer_walkway        3.500         +2.850               +2.794  PASS
  ...

[PASS] every keepout zone lies inside both keepout masks: 6 zones (3 listed, 3 dock bars); the 33,616 cells they touch are 100 in both
[PASS] planning mask: 100 within the core (0.65 m) of a keepout zone, and nowhere else: 53,700 cells within 0.65 m
[PASS] planning mask: 1-99 beyond the core, falling to 1 at 0.95 m, 0 beyond: 9,192 cells hold 1-98, never rising outward; along a straight edge 0.70 m 83, 0.75 m 66, 0.80 m 50, 0.85 m 34, 0.90 m 17, 0.95 m 1
[PASS] controller mask: 100 within 0.10 m of a keepout zone, 0 elsewhere: 36,384 cells within 0.10 m
[PASS] the keepout masks nest: from any cell outside the core the robot turns in place clear of the controller mask: smallest gap 0.500 m >= padded corner radius 0.456 m (0.044 m to spare)
[PASS] speed mask: limit x 100 within each speed zone's margin, the lower where two meet, 0 elsewhere: 30 in 23,802 cells (2 zones at 0.3 m/s, grown 0.80 m); 50 in 55,040 cells (8 zones at 0.5 m/s, grown 0.70 m); no cell where two limits meet
[PASS] the six files are current, and load as these values with no unknown cell: warehouse_navigation/masks/: 3 masks read back with map_server's rule (32-bit floats), every cell as intended
[PASS] goal poses: centre outside the core, 0.556 m circle clear of the controller mask: 43 goal poses; tightest dock_1_staging: centre +0.320 m outside the core, circle +0.264 m clear of the controller mask; 3 docked poses are for docking only (Phase 5)
[PASS] the free space of the robot centre minus the cores is one region holding every goal pose: 1 region larger than 0.1 m² (149,108 cells, 372.8 m²); 43 of 43 goal poses in it
9 of 9 mask rules pass
```

The free region (149,108 cells) is a little smaller than one measured with the cores drawn from
cell centres (149,933 at 0.65 m): a rasterised core reaches one cell further at a straight edge.

**The overlay** draws three panels and a key. On the left, the keepout masks over the SLAM map,
in one red from light to dark: the ramp, the core, then the controller mask, with each zone's
own outline in white. On the right, the speed mask, darker amber for the slower limit. Below, a
close-up of the docks: each staging pose with its goal circle, which clears the controller mask
round the bar's box by 0.264 m. Walls stay drawn over the core and the ramp, so you can see
where a zone meets a wall.

## Design notes

- **Corridors are named in the layout.** The corridor rule needs to know where to measure. Fixed
  probe points in the code would silently measure the wrong place after a layout change; in
  `layout.yaml` they move with the design, and the preview draws each one with its width.
- **Schema errors before fit rules.** `LayoutError` means the file cannot be read as a layout (a
  missing key, a typo, rows that do not face each other). A fit rule failure means the layout
  is readable but does not fit the robot; the rules report every violation at once.
- **One source of truth.** The robot's dimensions are never typed into this package; they come
  from `robot_config`. The constants in `rules.py` are design margins and limits from the plan
  (goal margin, aisle width, tag IDs, ...).
