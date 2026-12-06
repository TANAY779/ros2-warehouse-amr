# Copyright 2026 Tanay Baisware
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The keepout and speed masks of Nav2's costmap filters (plan section 3.3), made from the layout.

A costmap filter changes a costmap where its *mask* says so. A mask is a map file like the
SLAM map (a YAML file and a PGM image, in map_server's format), but its cells hold the
filter's values. There are three, all on the layout's own grid (rasterize.grid(): 0.05 m
cells, the hall plus 0.5 m, cell edges on the layout's round numbers):

- ``keepout_global``, the planning mask, for the KeepoutFilter of the global costmap: 100
  (lethal) within the *core* of every keepout zone, 99 down to 1 over the *ramp* beyond it,
  0 further out;
- ``keepout_local``, the controller mask, for the KeepoutFilter of the local costmap: 100
  within the *controller margin* of every keepout zone, 0 beyond;
- ``speed``, for the SpeedFilter of the local costmap: a speed zone's limit x 100 (30 for
  0.3 m/s, 50 for 0.5 m/s) within the zone's *speed margin*, the lower one where two meet,
  and 0 (no limit) elsewhere.

**Why two keepout masks.** The planner, Smac 2D, checks only the cell under the robot's
centre, so its mask must be grown by the robot's whole turning radius. The controller checks
the padded outline itself, so its mask needs only the localization error. The two must *nest*:
a robot whose centre the planner lets stand anywhere outside the core must be able to turn in
place without its padded corners touching the controller's mask. Hence

    core = padded corner radius + localization + one cell diagonal
         = 0.456 + 0.10 + 0.071 = 0.627 m, rounded up to a whole cell: 0.65 m

(the cell diagonal pays for the rasterising, below). The ramp beyond the core is our own
inflation for zones: Smac's path then keeps off the core where there is room, instead of
running along its edge.

**Speed margins.** The SpeedFilter looks at the cell under the robot's centre. When that
centre enters a speed zone's mask, the robot must already be slow enough at the zone itself:

    speed margin = (top² - limit²) / (2 x braking) + top x latency + localization

braking from Nav2's top speed (1.0 m/s) at its 1.0 m/s², the distance driven while the limit
reaches the base (0.20 s), and the localization error; rounded up to a whole cell: 0.80 m for
0.3 m/s zones and 0.70 m for 0.5 m/s zones.

The margins' inputs: layout.yaml's ``zones.margins`` (localization, the cell size, the ramp,
the latency) and robot.yaml (the padded corner radius, and Nav2's top speed and braking from
``operating_limits``). robot.yaml is the one source of Nav2's limits; Nav2 cannot read it, so
the velocity smoother in warehouse_navigation's nav2_params.yaml repeats them by hand.
check_nav2_limits() stops ``generate`` and ``masks`` while the smoother's two differ: masks
sized for another top speed would let the robot reach a slow zone too fast.

**Rasterising.** A cell belongs to a grown zone if any part of it does, its edges included.
cell_distances() measures each cell's distance to a zone exactly: from the cell's square to the
zone's polygon, not between cell centres, which can be off by half a cell diagonal. Distances
are rounded to a micrometre, so a cell that just touches a margin is in on every computer.
Every zone of this layout has its corners on multiples of 0.05 m, so the first cell beyond a
zone's edge touches the edge: each mask reaches one cell (0.05 m) past its margin there. That
cell also covers the half cell a costmap with other cell edges can lose, because a filter
looks the mask up at each costmap cell's centre.

**Encoding** (occupancy.encode()): the planning and speed masks in scale mode, where a grey
value p loads as round(100 x (1 - p / 255)), so every value 0-100 has a grey value of its own;
the controller mask trinary, like the SLAM map. No mask has an unknown cell: an unknown cell
makes the SpeedFilter log an error and keep its last limit.

The files go into warehouse_navigation/masks/, in the package that loads them (from stage
S6b). ``generate`` writes them and ``generate --check`` compares them (cli.py); the ``masks``
command (mask_report.py) checks them against the rules of plan section 3.3.
"""

from dataclasses import dataclass
import hashlib
import math
import textwrap

import numpy as np
from warehouse_layout import formatting
from warehouse_layout import occupancy
from warehouse_layout import rasterize
import yaml

PACKAGE = 'warehouse_navigation'       # the package that holds and loads the masks
FOLDER = 'masks'                       # src/warehouse_navigation/masks/
NAV2_PARAMS = 'config/nav2_params.yaml'   # in warehouse_navigation: its smoother repeats them

KEEPOUT_GLOBAL = 'keepout_global'
KEEPOUT_LOCAL = 'keepout_local'
SPEED = 'speed'

LETHAL = 100       # a KeepoutFilter turns 100 into cost 254, lethal
NO_LIMIT = 0       # the SpeedFilter: no speed limit here
RAMP_TOP = 99      # the planning mask just outside the core (cost 251)...
RAMP_END = 1       # ...falling to 1 (cost 3) at the ramp's far end
DECIMALS = 6       # distances are rounded to a micrometre


@dataclass(frozen=True)
class Nav2Limits:
    """What the velocity smoother has: x of ``max_velocity`` and of ``max_decel``, negated."""

    top_speed: float   # m/s, forward
    braking: float     # m/s², positive
    path: str          # the nav2_params.yaml they were read from


@dataclass(frozen=True)
class SpeedMargin:
    """How far the speed mask reaches beyond a zone with this limit, and why (metres)."""

    limit: float       # m/s
    value: int         # the mask value: the limit x 100
    braking: float     # (top² - limit²) / (2 x braking); 0 for a limit at or above the top speed
    latency: float     # top speed x the filter's latency
    needed: float      # braking + latency + localization
    margin: float      # needed, rounded up to a whole cell


@dataclass(frozen=True)
class Margins:
    """How far each mask reaches beyond its zones (metres), with the numbers they come from."""

    cell: float               # the masks' cell size
    corner_radius: float      # the padded outline's corner radius (robot.yaml)
    localization: float
    core_needed: float        # corner radius + localization + one cell diagonal
    core: float               # core_needed rounded up to a whole cell
    ramp: float
    controller: float
    top_speed: float          # Nav2's (robot.yaml's operating_limits)
    braking: float
    latency: float            # s
    speeds: tuple             # SpeedMargin per speed limit, slowest first

    @property
    def cell_diagonal(self):
        """Return one cell's diagonal: how far past a margin a touching cell can reach."""
        return self.cell * math.sqrt(2.0)

    @property
    def ramp_end(self):
        """Return how far the planning mask's ramp reaches from a zone (core + ramp)."""
        return round(self.core + self.ramp, DECIMALS)

    def speed(self, limit):
        """Return the SpeedMargin of a speed limit."""
        for margin in self.speeds:
            if margin.limit == limit:
                return margin
        raise KeyError(f'no speed margin for {limit} m/s')


@dataclass(frozen=True, eq=False)
class Mask:
    """One mask: its name, the map_server mode its files use, and its cells (0-100)."""

    name: str
    mode: str                 # 'scale' or 'trinary'
    title: str                # what it is, for people: 'planning keepout mask'
    reader: str               # which filter of which costmap reads it
    grid: occupancy.OccupancyMap   # cells: the values map_server publishes

    @property
    def cells(self):
        """Return the cell values, row 0 in the south."""
        return self.grid.cells


@dataclass(frozen=True, eq=False)
class Masks:
    """
    The three masks of a layout, and what they were made from.

    ``keepout_distance`` holds every cell's distance to the nearest keepout zone and
    ``speed_distances`` one such array per speed zone, as (zone, distances): the masks'
    values follow from them and the margins. Cells far from every zone hold infinity.
    """

    margins: Margins
    keepout_distance: np.ndarray
    speed_distances: tuple
    masks: tuple              # Mask, in the order keepout_global, keepout_local, speed

    def __getitem__(self, name):
        """Return the Mask with this name."""
        for mask in self.masks:
            if mask.name == name:
                return mask
        raise KeyError(name)


# ----------------------------------------------------------------------------- the margins


def nav2_params_path(src):
    """Return the path of nav2_params.yaml in a workspace's source tree (``src``)."""
    return f'{src}/{PACKAGE}/{NAV2_PARAMS}'


def read_nav2_limits(path):
    """
    Return the top speed and braking that Nav2's parameter file gives (plain node keys).

    They are x of the velocity smoother's ``max_velocity`` and ``max_decel`` ([x, y, theta]):
    every command Nav2 sends passes the smoother, so no command is faster or brakes harder.
    Raises OSError if the file cannot be read and ValueError if the values are missing.
    """
    with open(path, encoding='utf-8') as stream:
        try:
            data = yaml.safe_load(stream)
        except yaml.YAMLError as error:
            raise ValueError(f'{path}: not valid YAML: {error}') from None
    section = data.get('velocity_smoother') if isinstance(data, dict) else None
    parameters = section.get('ros__parameters') if isinstance(section, dict) else None
    if not isinstance(parameters, dict):
        raise ValueError(f'{path}: no velocity_smoother: ros__parameters section')

    def first(key, valid, rule):
        values = parameters.get(key)
        if not (isinstance(values, list) and len(values) == 3
                and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                        for v in values)):
            raise ValueError(f'{path}: velocity_smoother {key} must be a list [x, y, theta]')
        if not valid(values[0]):
            raise ValueError(f'{path}: velocity_smoother {key}[0] must be {rule}, not '
                             f'{values[0]}')
        return float(values[0])

    top = first('max_velocity', lambda v: v > 0.0, 'above 0')
    decel = first('max_decel', lambda v: v < 0.0, 'below 0 (a deceleration is negative)')
    return Nav2Limits(top, -decel, path)


def check_nav2_limits(robot, nav2):
    """
    Raise ValueError unless the velocity smoother repeats robot.yaml's top speed and braking.

    ``robot`` is a RobotConfig, whose ``operating_limits`` size the masks; ``nav2`` is the
    Nav2Limits read from nav2_params.yaml. The check covers only the two numbers the masks are
    made from. The rest of the operating limits that Nav2 repeats are read back by hand from the
    running nodes (warehouse_navigation's README).
    """
    limits = robot.operating_limits
    for key, found, robot_key, wanted in (
            ('max_velocity[0]', nav2.top_speed, 'max_velocity', limits.max_velocity),
            ('max_decel[0]', -nav2.braking, 'max_deceleration', limits.max_deceleration)):
        if abs(found - wanted) > 1e-9:
            raise ValueError(
                f"{nav2.path}: velocity_smoother {key} is {found:g}, but robot.yaml's "
                f'operating_limits.{robot_key} is {wanted:g}. robot.yaml is the source of '
                'the operating limits and the masks are sized from it: change the two together.')


def whole_cells(length, cell):
    """Return a length rounded up to a whole number of cells (to a micrometre)."""
    # round() first: 0.7 / 0.05 is 13.999999999999998 in floating point, and 0.65 / 0.05
    # 13.000000000000002, which ceil() would turn into 14.
    return round(math.ceil(round(length / cell, DECIMALS)) * cell, DECIMALS)


def margins(layout):
    """
    Return the Margins of the layout's masks (module docstring).

    Nav2's top speed and braking are the robot's operating limits (layout.robot, robot.yaml).
    A speed limit must be a whole number of hundredths of a m/s from 0.01 to 1.0, because the
    speed mask holds limit x 100 in a cell (ValueError otherwise).
    """
    given = layout.zone_margins
    top_speed = layout.robot.operating_limits.max_velocity
    braking_rate = layout.robot.operating_limits.braking
    cell = given.raster_cell
    corner = layout.robot.r_circumscribed_padded
    core_needed = corner + given.localization + cell * math.sqrt(2.0)
    speeds = []
    for limit in sorted({zone.limit for zone in layout.speed_zones}):
        value = round(limit * 100)
        if not 1 <= value <= 100 or abs(value - limit * 100) > 1e-6:
            names = ', '.join(z.name for z in layout.speed_zones if z.limit == limit)
            raise ValueError(f'speed zone {names}: limit {limit:g} m/s cannot be stored in the '
                             'speed mask, which holds the limit x 100 as a whole number from '
                             '1 to 100 (0.01 to 1.0 m/s)')
        braking = max(top_speed ** 2 - limit ** 2, 0.0) / (2.0 * braking_rate)
        latency = top_speed * given.speed_filter_latency
        needed = braking + latency + given.localization
        speeds.append(SpeedMargin(limit, value, braking, latency, needed,
                                  whole_cells(needed, cell)))
    return Margins(
        cell=cell, corner_radius=corner, localization=given.localization,
        core_needed=core_needed, core=whole_cells(core_needed, cell), ramp=given.keepout_ramp,
        controller=given.localization, top_speed=top_speed, braking=braking_rate,
        latency=given.speed_filter_latency, speeds=tuple(speeds))


# ----------------------------------------------------------------------------- distances


def _edges(polygon):
    """Return the polygon's edges as ((x0, y0), (x1, y1)), the closing edge included."""
    corners = [(float(x), float(y)) for x, y in polygon]
    return list(zip(corners, corners[1:] + corners[:1]))


def _inside(xs, ys, polygon):
    """Return which points (arrays) lie strictly inside the polygon (even-odd rule)."""
    inside = np.zeros(xs.shape, dtype=bool)
    for (x0, y0), (x1, y1) in _edges(polygon):
        crosses = (y0 > ys) != (y1 > ys)
        if crosses.any():
            # Where the edge crosses the horizontal line through the point; used only where
            # it does cross, so y1 != y0 there.
            with np.errstate(divide='ignore', invalid='ignore'):
                x_cross = x0 + (ys - y0) * (x1 - x0) / (y1 - y0)
            inside ^= crosses & (xs < x_cross)
    return inside


def _segment_distance(xs, ys, a, b):
    """Return the distance from each point (arrays) to the segment a-b."""
    (ax, ay), (bx, by) = a, b
    vx, vy = bx - ax, by - ay
    length_squared = vx * vx + vy * vy
    if length_squared == 0.0:
        dx, dy = xs - ax, ys - ay
    else:
        t = np.clip(((xs - ax) * vx + (ys - ay) * vy) / length_squared, 0.0, 1.0)
        dx, dy = xs - (ax + t * vx), ys - (ay + t * vy)
    # sqrt of a sum, not hypot: IEEE 754 rounds both exactly, so every computer gets the same
    # bits (hypot comes from the C library and may differ in the last bit).
    return np.sqrt(dx * dx + dy * dy)


def _segment_meets_square(cx, cy, half, a, b):
    """Return which squares (centres cx, cy, half side ``half``) the segment a-b meets."""
    (ax, ay), (bx, by) = a, b
    # Separating axes: x, y and the segment's normal. They meet, edges included, if no axis
    # separates them.
    meets = ((min(ax, bx) <= cx + half) & (max(ax, bx) >= cx - half)
             & (min(ay, by) <= cy + half) & (max(ay, by) >= cy - half))
    nx, ny = ay - by, bx - ax
    return meets & (np.abs(nx * (cx - ax) + ny * (cy - ay)) <= half * (abs(nx) + abs(ny)))


def cell_distances(grid, polygon, reach=math.inf):
    """
    Return, for every cell of ``grid``, the distance from the cell's square to the polygon.

    0 where they meet, the square's edges included: the polygon covers the cell's centre, or
    one of its edges crosses or touches the square. Otherwise the shortest distance between
    the two, which lies between a corner of one and an edge of the other: the cell's corners
    against the polygon's edges, and the polygon's corners against the square. Rounded to a
    micrometre. ``grid`` is an OccupancyMap (only its size, resolution and origin are used);
    cells farther than ``reach`` from the polygon's bounding box are not measured and hold
    infinity. A (height, width) array, row 0 in the south.
    """
    size = grid.resolution
    half = size / 2.0
    x0, y0 = grid.origin[0], grid.origin[1]
    distance = np.full((grid.height, grid.width), np.inf)
    xs = [float(x) for x, _ in polygon]
    ys = [float(y) for _, y in polygon]
    if math.isinf(reach):
        c0, c1, r0, r1 = 0, grid.width, 0, grid.height
    else:   # the window of cells within reach of the bounding box, plus one
        c0 = max(0, math.floor((min(xs) - reach - x0) / size) - 1)
        c1 = min(grid.width, math.ceil((max(xs) + reach - x0) / size) + 1)
        r0 = max(0, math.floor((min(ys) - reach - y0) / size) - 1)
        r1 = min(grid.height, math.ceil((max(ys) + reach - y0) / size) + 1)
    if c0 >= c1 or r0 >= r1:
        return distance
    corner_x, corner_y = np.meshgrid(x0 + np.arange(c0, c1 + 1) * size,
                                     y0 + np.arange(r0, r1 + 1) * size)
    centre_x, centre_y = corner_x[:-1, :-1] + half, corner_y[:-1, :-1] + half
    nearest = np.full(centre_x.shape, np.inf)
    meets = _inside(centre_x, centre_y, polygon)
    for a, b in _edges(polygon):
        # The cells' corners against this edge; each corner is shared by four cells.
        d = _segment_distance(corner_x, corner_y, a, b)
        d = np.minimum(np.minimum(d[:-1, :-1], d[:-1, 1:]), np.minimum(d[1:, :-1], d[1:, 1:]))
        # The edge's ends against the squares.
        for px, py in (a, b):
            gap_x = np.maximum(np.abs(centre_x - px) - half, 0.0)
            gap_y = np.maximum(np.abs(centre_y - py) - half, 0.0)
            d = np.minimum(d, np.sqrt(gap_x * gap_x + gap_y * gap_y))
        nearest = np.minimum(nearest, d)
        meets |= _segment_meets_square(centre_x, centre_y, half, a, b)
    nearest[meets] = 0.0
    distance[r0:r1, c0:c1] = np.round(nearest, DECIMALS)
    return distance


# ----------------------------------------------------------------------------- the masks


def layout_grid(layout, cell):
    """Return an empty OccupancyMap on the layout's own grid with cells of ``cell`` metres."""
    x0, y0, width, height = rasterize.grid(layout, cell)
    return occupancy.OccupancyMap(np.zeros((height, width), dtype=np.int8), cell,
                                  (x0, y0, 0.0))


def planning_values(distance, margins):
    """Return the planning mask's values for cells at these distances from a keepout zone."""
    values = np.zeros(distance.shape, dtype=np.int8)
    in_ramp = (distance > margins.core) & (distance <= margins.ramp_end)
    # Linear from 99 just outside the core to 1 at the ramp's end, rounded half up.
    share = (margins.ramp_end - distance[in_ramp]) / margins.ramp    # 1 at the core, 0 at the end
    values[in_ramp] = RAMP_END + np.floor((RAMP_TOP - RAMP_END) * share + 0.5)
    values[distance <= margins.core] = LETHAL
    return values


def controller_values(distance, margins):
    """Return the controller mask's values for cells at these distances from a keepout zone."""
    return np.where(distance <= margins.controller, LETHAL, 0).astype(np.int8)


def speed_values(speed_distances, margins):
    """
    Return the speed mask's values from (zone, distances) per speed zone.

    A cell within a zone's speed margin holds the zone's limit x 100; where the grown zones of
    two limits meet, the lower limit wins; elsewhere 0, no limit.
    """
    values = None
    for zone, distance in speed_distances:
        if values is None:
            values = np.zeros(distance.shape, dtype=np.int8)
        margin = margins.speed(zone.limit)
        covered = (distance <= margin.margin) & ((values == NO_LIMIT) | (margin.value < values))
        values[covered] = margin.value
    return values


def build(layout):
    """Return the layout's Masks (module docstring)."""
    found = margins(layout)
    grid = layout_grid(layout, found.cell)
    # Cells beyond the farthest margin are 0 in every mask; there is no need to measure them.
    reach = max([found.ramp_end, found.controller] + [s.margin for s in found.speeds]) + found.cell
    keepout = np.full((grid.height, grid.width), np.inf)
    for zone in layout.keepouts:
        keepout = np.minimum(keepout, cell_distances(grid, zone.polygon, reach))
    speed = tuple((zone, cell_distances(grid, zone.polygon, reach))
                  for zone in layout.speed_zones)

    def mask(name, mode, title, reader, values):
        return Mask(name, mode, title, reader, occupancy.OccupancyMap(
            values if values is not None else np.zeros_like(grid.cells), grid.resolution,
            grid.origin))

    return Masks(found, keepout, speed, (
        mask(KEEPOUT_GLOBAL, 'scale', 'planning keepout mask',
             'the KeepoutFilter of the global costmap (the planner)',
             planning_values(keepout, found)),
        mask(KEEPOUT_LOCAL, 'trinary', 'controller keepout mask',
             "the KeepoutFilter of the local costmap (the controller's footprint check)",
             controller_values(keepout, found)),
        mask(SPEED, 'scale', 'speed mask', 'the SpeedFilter of the local costmap',
             speed_values(speed, found)),
    ))


# ----------------------------------------------------------------------------- the files


def cells_text(cells):
    """
    Return a mask's cell values as text: each value on its own line, a newline after each.

    Row by row from the origin (row 0 is the south edge, each row west to east), the order of
    nav_msgs/OccupancyGrid's ``data``. It is what
    ``ros2 topic echo --once --field data <mask topic> | grep -oE -- '-?[0-9]+'`` prints for
    the mask map_server publishes, so the two can be compared through their SHA-256.
    """
    return '\n'.join(map(str, np.asarray(cells).ravel().tolist())) + '\n'


def cells_sha256(cells):
    """Return the SHA-256 of cells_text(cells), as hex."""
    return hashlib.sha256(cells_text(cells).encode('ascii')).hexdigest()


def float32(value):
    """Return a number as a 32-bit float prints in ROS messages: 0.05 -> 0.05000000074505806."""
    return float(np.float32(value))


def _number(value, decimals=2):
    """Return a number with fixed decimals, for the files' comments."""
    return f'{value:.{decimals}f}'


def _comment(mask, found):
    """Return the comment lines at the top of a mask's YAML file, wrapped to 90 characters."""
    if mask.name == KEEPOUT_GLOBAL:
        what = (f'The planning keepout mask, for {mask.reader}. Values: 100 (lethal) within '
                f'{_number(found.core)} m of a keepout zone, {RAMP_TOP} down to {RAMP_END} over '
                f'the next {_number(found.ramp)} m, 0 beyond.')
    elif mask.name == KEEPOUT_LOCAL:
        what = (f'The controller keepout mask, for {mask.reader}. Values: 100 (lethal) within '
                f'{_number(found.controller)} m of a keepout zone, 0 beyond.')
    else:
        reaches = ', '.join(f'{s.limit:g} m/s zones grown {_number(s.margin)} m'
                            for s in found.speeds)
        what = (f'The speed mask, for {mask.reader}. Values: the speed limit x 100 ({reaches}), '
                "the lower where two meet; 0 is no limit. Nav2's top speed and braking come "
                f'from the velocity smoother in warehouse_navigation/{NAV2_PARAMS}.')
    if mask.mode == 'scale':
        encoding = 'Scale mode: map_server loads a grey value p as round(100 x (1 - p / 255)).'
    else:
        encoding = 'Trinary mode, like the SLAM map: grey 0 loads as 100 and grey 254 as 0.'
    return (formatting.notice() + [''] + textwrap.wrap(what + ' ' + encoding, 90) + [''] +
            textwrap.wrap('Plan section 3.3 and the warehouse_layout README explain the masks. '
                          "This command checks them and prints each mask's grid and the sha256 "
                          'of its cells:', 90) +
            ['  ros2 run warehouse_layout masks --report'])


def files(masks):
    """
    Return the masks' files as (file name, bytes, one-line summary), in a fixed order.

    Per mask a YAML file and a PGM image, for warehouse_navigation/masks/. Same layout, same
    bytes.
    """
    found = []
    for mask in masks.masks:
        text, image = occupancy.encode(mask.grid, f'{mask.name}.pgm', mask.mode,
                                       _comment(mask, masks.margins))
        cells = mask.cells
        counts = (f'{np.count_nonzero(cells == LETHAL)} cells at 100' if mask.name != SPEED
                  else ', '.join(f'{np.count_nonzero(cells == s.value)} cells at {s.value}'
                                 for s in masks.margins.speeds))
        if mask.name == KEEPOUT_GLOBAL:
            ramp = np.count_nonzero((cells > NO_LIMIT) & (cells < LETHAL))
            counts += f', {ramp} at 1-99'
        found.append((f'{mask.name}.yaml', text.encode('utf-8'),
                      f'{mask.title}, {mask.mode}, {mask.grid.width} x {mask.grid.height} '
                      f'cells of {mask.grid.resolution:g} m: {counts}'))
        found.append((f'{mask.name}.pgm', image,
                      f'its image, {mask.grid.width} x {mask.grid.height} grey values'))
    return found
