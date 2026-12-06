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
The masks command: check the keepout and speed masks against the rules of plan 3.3, and draw them.

Usage, from the workspace root::

    ros2 run warehouse_layout masks                    # one [PASS] or [FAIL] line per rule
    ros2 run warehouse_layout masks --report           # also margins, grids, hashes and poses
    ros2 run warehouse_layout masks --overlay /tmp/masks.png

Like ``generate``, it reads the source tree (``--src`` points elsewhere): layout.yaml,
robot.yaml, Nav2's nav2_params.yaml, the six mask files that ``generate`` wrote into
warehouse_navigation/masks/, and the SLAM map warehouse_navigation/maps/<layout name>.yaml
(``--map``). It builds the masks the way ``generate`` does (masks.py) and checks them:

1. **zones**: every cell a keepout zone touches is 100 in both keepout masks;
2. **core**: the planning mask is 100 at every cell within the core (0.65 m) of a keepout
   zone, and nowhere else;
3. **ramp**: beyond the core it holds 1-99, never rising with the distance, out to the core
   plus the ramp (0.95 m), and 0 beyond;
4. **controller**: the controller mask is 100 within 0.10 m of a keepout zone, 0 elsewhere;
5. **nesting**: from every cell outside the core, the robot can turn in place without its
   padded corners reaching a cell of the controller mask. Smac 2D lets the robot's centre
   go anywhere outside the core, and the controller then checks the padded outline;
6. **speed**: every cell within a speed zone's margin holds the zone's limit x 100 (the lower
   limit where two zones' margins meet), and every other cell 0;
7. **files**: the six files are current, and map_server's rule reads them back as exactly
   these values, with no unknown cell;
8. **goal poses**: every spawn, drop, dock staging and pick pose has its centre outside the
   core, so the planner can reach it, and its goal circle (0.556 m, plan 2.6) clear of the
   controller mask, so the turn on leaving passes the controller's footprint check;
9. **connectivity**: the space where the robot's centre can be on the SLAM map (known-free
   cells farther than the padded inscribed radius, 0.28 m, from every occupied or unknown
   cell), minus the cores, is one region that holds every goal pose. The cores are looked up
   at the map's cell centres, as the global costmap's filter does.

A cell's distance to a zone is measured from the cell's square, so "within 0.65 m" means that
some part of the cell is (masks.py explains why). The dock poses where the robot touches the
charger (dock_docked) sit inside the core on purpose: docking (Phase 5) drives there through
the controller mask, so they are listed but are not goal poses.

``--report`` also prints how each margin is worked out, each mask's grid and the SHA-256 of
its cell values (stage S6b compares both with what the mask servers publish, plan 3.6 H9),
and a table of all 46 registry poses: the nearest keepout zone, the distance to it, how far
the centre is outside the core, and how far the goal circle is from the controller mask.
``--overlay`` draws the masks over the SLAM map, with a close-up of the docks.

Exit codes: 0 every rule passes; 1 a rule fails; 2 an input cannot be read, or the overlay
cannot be written.
"""

import argparse
from dataclasses import dataclass
import math
import os
import sys
import textwrap

import matplotlib
from matplotlib.colors import to_rgb
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
from matplotlib.patches import Patch
from matplotlib.patches import Polygon
import matplotlib.patheffects
import numpy as np
from scipy import ndimage
from warehouse_description import robot_config
from warehouse_layout import geometry
from warehouse_layout import masks
from warehouse_layout import model
from warehouse_layout import occupancy
from warehouse_layout import rules
from warehouse_layout.formatting import yaml_float as number
from warehouse_layout.rules import RuleResult

DOCKED = 'dock_docked'        # the registry kind of the poses where the robot meets a charger
MIN_REGION = 0.1              # m²: free regions this small (a few cells) are not counted
DECIMALS = masks.DECIMALS

# The overlay. The SLAM map in greys, as check_map draws it; the keepout masks in the layout
# preview's red, from light (the ramp's low values) to dark (the controller mask); the speed mask
# in the preview's amber, darker for the slower limit. Each step is clearly darker than the one
# before, and the lightest still stands out from the free floor (at least 2:1 contrast).
FREE_COLOUR = '#fcfcfb'
UNKNOWN_COLOUR = '#e1e0d9'
WALL_COLOUR = '#1b1b1b'
INK = '#1b1b1b'
INK_LIGHT = '#52514e'
SPINE_COLOUR = '#c3c2b7'
DPI = 120


# ----------------------------------------------------------------------------- the inputs


@dataclass(frozen=True, eq=False)
class Inputs:
    """What the masks command reads, and the masks built from it."""

    src: str
    layout_path: str
    robot_path: str
    layout: model.Layout
    nav2: masks.Nav2Limits
    built: masks.Masks
    slam_path: str
    slam: occupancy.OccupancyMap


def read_inputs(src, map_path=None):
    """Read the source tree and build the masks; raise OSError or ValueError on bad input."""
    robot_path = os.path.join(src, 'warehouse_description', 'config', 'robot.yaml')
    layout_path = os.path.join(src, 'warehouse_layout', 'config', 'layout.yaml')
    layout = model.load(layout_path, robot=robot_config.load(robot_path))
    nav2 = masks.read_nav2_limits(masks.nav2_params_path(src))
    masks.check_nav2_limits(layout.robot, nav2)
    if map_path is None:
        map_path = os.path.join(src, 'warehouse_navigation', 'maps', f'{layout.name}.yaml')
    slam = occupancy.load(map_path)
    return Inputs(src, layout_path, robot_path, layout, nav2, masks.build(layout),
                  map_path, slam)


def registry_poses(layout):
    """Return the location registry's poses as (pose, kind), in the registry's order."""
    found = [(spawn.pose, 'spawn') for spawn in layout.spawns]
    found += [(station.drop, 'drop') for station in layout.stations]
    for dock in layout.docks:
        found += [(dock.docked, DOCKED), (dock.staging, 'dock_staging')]
    found += [(pick, 'pick') for pick in layout.picks]
    return found


# ----------------------------------------------------------------------------- measurements


@dataclass(frozen=True)
class PoseCheck:
    """One registry pose against the keepout masks (the goal-pose rule of plan 3.3)."""

    name: str
    kind: str
    x: float
    y: float
    zone: str                 # the nearest keepout zone
    distance: float           # from the centre to that zone, m
    to_core: float            # distance - core: how far the centre is outside the core
    to_controller: float      # from the goal circle to the nearest controller-mask cell
    on_core_cell: bool        # the planning-mask cell under the centre is 100

    @property
    def is_goal(self):
        """Return True for a goal pose: every kind except the docked poses."""
        return self.kind != DOCKED

    @property
    def passes(self):
        """Return True if the centre is outside the core and the goal circle is clear."""
        return self.to_core > 0.0 and not self.on_core_cell and self.to_controller >= 0.0

    @property
    def verdict(self):
        """Return PASS, FAIL, or 'docking only' for a docked pose."""
        if not self.is_goal:
            return 'docking only'
        return 'PASS' if self.passes else 'FAIL'


def cell_squares(grid, chosen):
    """Return the centres (x, y) of the chosen cells of a grid whose origin has no yaw."""
    rows, columns = np.nonzero(chosen)
    size = grid.resolution
    return (grid.origin[0] + (columns + 0.5) * size, grid.origin[1] + (rows + 0.5) * size)


def distance_to_cells(grid, chosen, x, y):
    """Return the distance from the point (x, y) to the nearest chosen cell's square."""
    centre_x, centre_y = cell_squares(grid, chosen)
    if not centre_x.size:
        return math.inf
    half = grid.resolution / 2.0
    gap_x = np.maximum(np.abs(centre_x - x) - half, 0.0)
    gap_y = np.maximum(np.abs(centre_y - y) - half, 0.0)
    return round(float(np.sqrt(gap_x * gap_x + gap_y * gap_y).min()), DECIMALS)


def check_poses(layout, built):
    """Return a PoseCheck per registry pose, nearest to a keepout zone first."""
    found = built.margins
    planning = built[masks.KEEPOUT_GLOBAL].grid
    controller = built[masks.KEEPOUT_LOCAL].grid
    lethal = controller.cells == masks.LETHAL
    circle = rules.goal_clearance(layout.robot)
    checks = []
    for pose, kind in registry_poses(layout):
        # Ties go to the zone whose name sorts first, so the table does not depend on the order
        # of the zones in layout.yaml.
        distance, name = min((round(geometry.distance_to_polygon(pose.x, pose.y, zone.polygon),
                                    DECIMALS), zone.name) for zone in layout.keepouts)
        checks.append(PoseCheck(
            pose.name, kind, pose.x, pose.y, name, distance,
            round(distance - found.core, DECIMALS),
            round(distance_to_cells(controller, lethal, pose.x, pose.y) - circle, DECIMALS),
            planning.value_at(pose.x, pose.y) == masks.LETHAL))
    return sorted(checks, key=lambda check: (check.distance, check.name))


@dataclass(frozen=True, eq=False)
class Connectivity:
    """The robot-centre free space of the SLAM map minus the cores (rule 9)."""

    space: np.ndarray         # on the SLAM map's grid: where the centre may be
    labels: np.ndarray        # the regions of ``space`` (4-connected), 0 outside it
    main: int                 # the label of the largest region
    sizes: tuple              # cells per region larger than MIN_REGION, largest first
    cell_area: float          # m² per cell
    outside: tuple            # names of the goal poses not in the largest region


def map_centres(grid):
    """Return the centres of every cell of a map, as x and y arrays shaped like its cells."""
    size = grid.resolution
    x0, y0, yaw = grid.origin
    columns, rows = np.meshgrid(np.arange(grid.width), np.arange(grid.height))
    local_x, local_y = (columns + 0.5) * size, (rows + 0.5) * size
    c, s = math.cos(yaw), math.sin(yaw)
    return x0 + c * local_x - s * local_y, y0 + s * local_x + c * local_y


def check_connectivity(layout, built, slam):
    """Return the Connectivity of the SLAM map's centre space minus the planning cores."""
    known_free = slam.cells == occupancy.FREE
    # The distance from every free cell to the nearest occupied or unknown cell (centre to
    # centre, in cells): the centre space is where the padded robot fits.
    clear = (ndimage.distance_transform_edt(known_free) * slam.resolution
             > layout.robot.r_inscribed_padded)
    planning = built[masks.KEEPOUT_GLOBAL].grid
    xs, ys = map_centres(slam)
    rows, columns = planning.cell_index(np.column_stack((xs.ravel(), ys.ravel())))
    inside = planning.contains(rows, columns)
    core = np.zeros(xs.size, dtype=bool)
    core[inside] = planning.cells[rows[inside], columns[inside]] == masks.LETHAL
    space = clear & ~core.reshape(xs.shape)
    labels, count = ndimage.label(space)        # 4-connected: cells that share an edge
    sizes = np.bincount(labels.ravel(), minlength=count + 1)[1:] if count else np.array([])
    main = 1 + int(np.argmax(sizes)) if count else 0
    area = slam.resolution ** 2
    counted = tuple(sorted((int(size) for size in sizes if size * area > MIN_REGION),
                           reverse=True))
    outside = []
    for pose in layout.goals():
        rows, columns = slam.cell_index([(pose.x, pose.y)])
        if not slam.contains(rows, columns)[0] or labels[rows[0], columns[0]] != main:
            outside.append(pose.name)
    return Connectivity(space, labels, main, counted, area, tuple(outside))


# ----------------------------------------------------------------------------- the rules


def _cells(number):
    """Return a cell count for people: '53,700 cells'."""
    return f'{number:,} cell' + ('' if number == 1 else 's')


def rule_zones(layout, built):
    """Rule 1: every cell a keepout zone touches is 100 in both keepout masks."""
    planning = built[masks.KEEPOUT_GLOBAL].cells
    controller = built[masks.KEEPOUT_LOCAL].cells
    grid = built[masks.KEEPOUT_GLOBAL].grid
    violations = []
    touched = 0
    for zone in layout.keepouts:
        cells = masks.cell_distances(grid, zone.polygon) == 0.0
        touched += int(np.count_nonzero(cells))
        for name, values in (('planning', planning), ('controller', controller)):
            short = int(np.count_nonzero(cells & (values != masks.LETHAL)))
            if short:
                violations.append(f'{zone.name}: {_cells(short)} it touches are not 100 in the '
                                  f'{name} mask')
    generated = sum(zone.generated for zone in layout.keepouts)
    return RuleResult(
        'zones', 'every keepout zone lies inside both keepout masks', tuple(violations),
        f'{len(layout.keepouts)} zones ({len(layout.keepouts) - generated} listed, {generated} '
        f'dock bars); the {_cells(touched)} they touch are 100 in both')


def rule_core(built):
    """Rule 2: the planning mask is 100 within the core of a keepout zone, and nowhere else."""
    found = built.margins
    values = built[masks.KEEPOUT_GLOBAL].cells
    within = built.keepout_distance <= found.core
    violations = []
    short = int(np.count_nonzero(within & (values != masks.LETHAL)))
    if short:
        violations.append(f'{_cells(short)} within {found.core:.2f} m of a zone are not 100')
    extra = int(np.count_nonzero(~within & (values == masks.LETHAL)))
    if extra:
        violations.append(f'{_cells(extra)} farther than {found.core:.2f} m from every zone '
                          'are 100')
    return RuleResult(
        'core', f'planning mask: 100 within the core ({found.core:.2f} m) of a keepout zone, '
                'and nowhere else', tuple(violations),
        f'{_cells(int(np.count_nonzero(within)))} within {found.core:.2f} m')


def rule_ramp(built):
    """Rule 3: beyond the core 1-99, never rising with the distance, to the ramp's end; then 0."""
    found = built.margins
    values = built[masks.KEEPOUT_GLOBAL].cells
    distance = built.keepout_distance
    ramp = (distance > found.core) & (distance <= found.ramp_end)
    violations = []
    low, high = masks.RAMP_END, masks.RAMP_TOP
    wrong = int(np.count_nonzero(ramp & ((values < low) | (values > high))))
    if wrong:
        violations.append(f'{_cells(wrong)} of the ramp are outside {low}-{high}')
    order = np.argsort(distance[ramp], kind='stable')
    by_distance = values[ramp][order].astype(int)
    rises = int(np.count_nonzero(np.diff(by_distance) > 0))
    if rises:
        violations.append(f'the ramp rises {rises} time(s) with the distance')
    beyond = int(np.count_nonzero((distance > found.ramp_end) & (values != masks.NO_LIMIT)))
    if beyond:
        violations.append(f'{_cells(beyond)} beyond {found.ramp_end:.2f} m are not 0')
    # Along a straight zone edge whose ends sit on cell edges, the cells beyond it lie whole
    # cells away: what the ramp looks like there.
    steps = []
    step = 1
    while round(found.core + step * found.cell, DECIMALS) <= found.ramp_end:
        at = round(found.core + step * found.cell, DECIMALS)
        seen = np.unique(values[distance == at])
        if seen.size == 1:
            steps.append(f'{at:.2f} m {int(seen[0])}')
        step += 1
    ramp_values = values[ramp]
    span = (f'{int(ramp_values.min())}-{int(ramp_values.max())}' if ramp_values.size
            else 'nothing')
    return RuleResult(
        'ramp', f'planning mask: {low}-{high} beyond the core, falling to {low} at '
                f'{found.ramp_end:.2f} m, 0 beyond', tuple(violations),
        f'{_cells(int(np.count_nonzero(ramp)))} hold {span}, never rising outward; along a '
        f'straight edge {", ".join(steps)}')


def rule_controller(built):
    """Rule 4: the controller mask is 100 within its margin of a keepout zone, 0 elsewhere."""
    found = built.margins
    values = built[masks.KEEPOUT_LOCAL].cells
    within = built.keepout_distance <= found.controller
    violations = []
    short = int(np.count_nonzero(within & (values != masks.LETHAL)))
    if short:
        violations.append(f'{_cells(short)} within {found.controller:.2f} m of a zone are not '
                          '100')
    extra = int(np.count_nonzero(~within & (values != masks.NO_LIMIT)))
    if extra:
        violations.append(f'{_cells(extra)} farther than {found.controller:.2f} m are not 0')
    return RuleResult(
        'controller', f'controller mask: 100 within {found.controller:.2f} m of a keepout zone, '
                      '0 elsewhere', tuple(violations),
        f'{_cells(int(np.count_nonzero(within)))} within {found.controller:.2f} m')


def nesting_gap(built):
    """
    Return the smallest gap between a cell outside the core and a controller-mask cell (m).

    The gap between two cells' squares that lie (di, dj) cells apart is
    sqrt(max(|di| - 1, 0)² + max(|dj| - 1, 0)²) cells. Growing the controller mask by one cell
    all round (a 3 x 3 dilation) takes those 1s off, so the distance transform's centre-to-centre
    distance to the grown mask is exactly that gap.
    """
    grid = built[masks.KEEPOUT_LOCAL].grid
    controller = built[masks.KEEPOUT_LOCAL].cells == masks.LETHAL
    outside_core = built[masks.KEEPOUT_GLOBAL].cells != masks.LETHAL
    if not controller.any() or not outside_core.any():
        return math.inf
    grown = ndimage.binary_dilation(controller, structure=np.ones((3, 3), dtype=bool))
    gap = ndimage.distance_transform_edt(~grown) * grid.resolution
    return round(float(gap[outside_core].min()), DECIMALS)


def rule_nesting(layout, built):
    """Rule 5: from every cell outside the core, a turn in place stays clear of the controller mask."""
    radius = layout.robot.r_circumscribed_padded
    gap = nesting_gap(built)
    violations = []
    if gap < round(radius, DECIMALS):
        violations.append(f'a cell outside the core lies {gap:.3f} m from the controller mask, '
                          f'less than the padded corner radius {radius:.3f} m')
    spare = (f'{gap - radius:.3f} m to spare' if math.isfinite(gap) else 'no controller cells')
    return RuleResult(
        'nesting', 'the keepout masks nest: from any cell outside the core the robot turns in '
                   'place clear of the controller mask', tuple(violations),
        f'smallest gap {gap:.3f} m >= padded corner radius {radius:.3f} m ({spare})')


def rule_speed(layout, built):
    """Rule 6: limit x 100 within each speed zone's margin (the lower where two meet), else 0."""
    found = built.margins
    values = built[masks.SPEED].cells
    expected = np.full(values.shape, np.inf)
    reach = {}
    for zone, distance in built.speed_distances:
        margin = found.speed(zone.limit)
        near = distance <= margin.margin
        expected[near] = np.minimum(expected[near], margin.value)
        reach[margin.value] = reach.get(margin.value, np.zeros(values.shape, dtype=bool)) | near
    expected[np.isinf(expected)] = masks.NO_LIMIT
    violations = []
    wrong = int(np.count_nonzero(values != expected))
    if wrong:
        violations.append(f'{_cells(wrong)} differ from the zones and their margins')
    limits = sorted(reach)
    meet = np.zeros(values.shape, dtype=bool)
    for i, low in enumerate(limits):
        for high in limits[i + 1:]:
            meet |= reach[low] & reach[high]
    parts = []
    for margin in found.speeds:
        zones = sum(1 for zone in layout.speed_zones if zone.limit == margin.limit)
        parts.append(f'{margin.value} in {_cells(int(np.count_nonzero(values == margin.value)))} '
                     f'({zones} zone{"s" if zones != 1 else ""} at {margin.limit:g} m/s, grown '
                     f'{margin.margin:.2f} m)')
    met = int(np.count_nonzero(meet))
    parts.append(f'{_cells(met)} where two limits meet' if met
                 else 'no cell where two limits meet')
    return RuleResult(
        'speed', 'speed mask: limit x 100 within each speed zone\'s margin, the lower where two '
                 'meet, 0 elsewhere', tuple(violations), '; '.join(parts))


def rule_files(src, built):
    """Rule 7: the six files are current, and map_server's rule reads them back as these values."""
    folder = os.path.join(src, masks.PACKAGE, masks.FOLDER)
    violations = []
    for name, data, _ in masks.files(built):
        path = os.path.join(folder, name)
        try:
            with open(path, 'rb') as stream:
                current = stream.read() == data
        except FileNotFoundError:
            violations.append(f'{path} is missing: run `ros2 run warehouse_layout generate`')
            continue
        if not current:
            violations.append(f'{path} is out of date: run `ros2 run warehouse_layout generate`')
    unknown = 0
    for mask in built.masks:
        path = os.path.join(folder, f'{mask.name}.yaml')
        try:
            loaded = occupancy.load_published(path)
        except occupancy.MapError as error:
            if os.path.exists(path):
                violations.append(str(error))
            continue
        unknown += int(np.count_nonzero(loaded.cells == occupancy.UNKNOWN))
        if (loaded.cells.shape != mask.cells.shape
                or masks.float32(loaded.resolution) != masks.float32(mask.grid.resolution)
                or tuple(loaded.origin) != tuple(mask.grid.origin)):
            violations.append(f'{path}: its grid differs from the intended one')
        elif not np.array_equal(loaded.cells, mask.cells):
            wrong = int(np.count_nonzero(loaded.cells != mask.cells))
            violations.append(f'{path}: {_cells(wrong)} {"loads" if wrong == 1 else "load"} '
                              'as another value than intended')
    if unknown:
        violations.append(f'{_cells(unknown)} {"loads" if unknown == 1 else "load"} as unknown '
                          '(-1)')
    return RuleResult(
        'files', 'the six files are current, and load as these values with no unknown cell',
        tuple(violations),
        f'{masks.PACKAGE}/{masks.FOLDER}/: {len(built.masks)} masks read back with '
        "map_server's rule (32-bit floats)" + ('' if violations else ', every cell as intended'))


def rule_goal_poses(layout, poses):
    """Rule 8: every goal pose's centre outside the core and its circle clear of the controller mask."""
    goals = [check for check in poses if check.is_goal]
    violations = []
    for check in goals:
        if check.to_core <= 0.0 or check.on_core_cell:
            violations.append(f'{check.name}: the centre is {-check.to_core:.3f} m inside the core '
                              f'of {check.zone}')
        if check.to_controller < 0.0:
            violations.append(f'{check.name}: the goal circle reaches {-check.to_controller:.3f} m '
                              'into the controller mask')
    tightest = min(goals, key=lambda check: (check.to_core, check.name)) if goals else None
    docked = sum(1 for check in poses if not check.is_goal)
    summary = f'{len(goals)} goal poses'
    if tightest is not None:
        summary += (f'; tightest {tightest.name}: centre {tightest.to_core:+.3f} m outside the '
                    f'core, circle {tightest.to_controller:+.3f} m clear of the controller mask')
    if docked:
        summary += f'; {docked} docked poses are for docking only (Phase 5)'
    circle = rules.goal_clearance(layout.robot)
    return RuleResult(
        'goal_poses', f'goal poses: centre outside the core, {circle:.3f} m circle clear of the '
                      'controller mask', tuple(violations), summary)


def rule_connectivity(layout, connectivity):
    """Rule 9: the centre space minus the cores is one region holding every goal pose."""
    sizes = connectivity.sizes
    violations = []
    if len(sizes) != 1:
        violations.append(f'{len(sizes)} regions larger than {MIN_REGION:g} m²: '
                          f'{", ".join(_cells(size) for size in sizes)}')
    for name in connectivity.outside:
        violations.append(f'{name}: not in the largest region')
    main = sizes[0] if sizes else 0
    held = len(layout.goals()) - len(connectivity.outside)
    return RuleResult(
        'connectivity', 'the free space of the robot centre minus the cores is one region holding '
                        'every goal pose', tuple(violations),
        f'{len(sizes)} region{"s" if len(sizes) != 1 else ""} larger than {MIN_REGION:g} m² '
        f'({_cells(main)}, {main * connectivity.cell_area:.1f} m²); {held} of '
        f'{len(layout.goals())} goal poses in it')


@dataclass(frozen=True, eq=False)
class Report:
    """Everything the masks command found."""

    inputs: Inputs
    poses: tuple
    connectivity: Connectivity
    results: tuple

    @property
    def failed(self):
        """Return the rules that fail."""
        return [result for result in self.results if not result.passed]


def run_checks(inputs):
    """Return the Report of the masks built from the inputs."""
    layout, built = inputs.layout, inputs.built
    poses = tuple(check_poses(layout, built))
    connectivity = check_connectivity(layout, built, inputs.slam)
    results = (
        rule_zones(layout, built),
        rule_core(built),
        rule_ramp(built),
        rule_controller(built),
        rule_nesting(layout, built),
        rule_speed(layout, built),
        rule_files(inputs.src, built),
        rule_goal_poses(layout, poses),
        rule_connectivity(layout, connectivity),
    )
    return Report(inputs, poses, connectivity, results)


# ----------------------------------------------------------------------------- the report


def margin_lines(built):
    """Return the lines that show how each margin is worked out."""
    found = built.margins
    lines = [
        f'  core        padded corner radius {found.corner_radius:.3f} + localization '
        f'{found.localization:.3f} + cell diagonal {found.cell_diagonal:.3f} = '
        f'{found.core_needed:.3f} m, rounded up to a whole cell: {found.core:.2f} m',
        f'  ramp        {found.ramp:.2f} m beyond the core, to {found.ramp_end:.2f} m: the planning '
        f'mask falls from {masks.RAMP_TOP} to {masks.RAMP_END}',
        f'  controller  localization {found.controller:.2f} m',
    ]
    top, braking = number(found.top_speed), number(found.braking)
    for margin in found.speeds:
        limit = number(margin.limit)
        lines.append(
            f'  speed {limit:5} braking ({top}² - {limit}²) / (2 x {braking}) '
            f'{margin.braking:.3f} + latency {top} x {found.latency:.2f} {margin.latency:.3f} + '
            f'localization {found.localization:.3f} = {margin.needed:.3f} m, rounded up: '
            f'{margin.margin:.2f} m (mask value {margin.value})')
    lines.append(f'  (top speed {top} m/s and braking {braking} m/s²: robot.yaml\'s '
                 f'operating_limits, which the velocity smoother in '
                 f'{masks.PACKAGE}/{masks.NAV2_PARAMS} repeats)')
    return lines


def grid_line(mask):
    """Return a mask's grid as ``ros2 topic echo --field info`` shows it on the mask topic."""
    grid = mask.grid
    x0, y0, yaw = grid.origin
    return (f'grid: resolution {masks.float32(grid.resolution)!r} ({grid.resolution:g} as a '
            f'float32), width {grid.width}, height {grid.height}, origin ({number(x0)}, '
            f'{number(y0)}, {number(yaw)})')


def mask_lines(built):
    """Return two lines per mask: its grid and the SHA-256 of its cells."""
    lines = []
    for mask in built.masks:
        values, counts = np.unique(mask.cells, return_counts=True)
        tally = dict(zip(values.tolist(), counts.tolist()))
        middle = sum(count for value, count in tally.items()
                     if masks.NO_LIMIT < value < masks.LETHAL)
        if mask.name == masks.SPEED:
            held = ', '.join(f'{_cells(tally.get(m.value, 0))} at {m.value}'
                             for m in built.margins.speeds)
        else:
            held = f'{_cells(tally.get(masks.LETHAL, 0))} at 100'
            if middle:
                held += f', {_cells(middle)} at 1-99'
        lines += [
            f'  {mask.name:15} {mask.title}, {mask.mode} mode: {held}',
            f'  {"":15} {grid_line(mask)}',
            f'  {"":15} cells sha256 {masks.cells_sha256(mask.cells)}',
        ]
    return lines


def pose_lines(report):
    """Return the table of the registry poses, nearest to a keepout zone first."""
    lines = [f'  {"pose":15} {"kind":12} {"nearest keepout":18} {"distance":>8} '
             f'{"centre-to-core":>14} {"circle-to-controller":>20}  goal rule']
    for check in report.poses:
        lines.append(f'  {check.name:15} {check.kind:12} {check.zone:18} {check.distance:8.3f} '
                     f'{check.to_core:+14.3f} {check.to_controller:+20.3f}  {check.verdict}')
    return lines


def print_report(report, full):
    """Print the report: with ``full``, everything; otherwise the rules and the verdict."""
    inputs = report.inputs
    built = inputs.built
    if full:
        found = built.margins
        print(f'The masks of the layout "{inputs.layout.name}", from {inputs.layout_path}, '
              f'{inputs.robot_path} and {inputs.nav2.path}')
        print()
        print('Margins: how far each mask reaches beyond its zones')
        for line in margin_lines(built):
            print(line)
        print()
        x0, y0, _ = built[masks.KEEPOUT_GLOBAL].grid.origin
        print(f'Masks, on the layout\'s grid ({found.cell:g} m cells, south-west corner '
              f'({number(x0)}, {number(y0)})); generate writes them into '
              f'{os.path.join(inputs.src, masks.PACKAGE, masks.FOLDER)}/')
        for line in mask_lines(built):
            print(line)
        print()
        circle = rules.goal_clearance(inputs.layout.robot)
        print(f'Registry poses ({len(report.poses)}), nearest a keepout zone first. '
              f'centre-to-core: distance - {found.core:.2f}; circle-to-controller: from the '
              f'{circle:.3f} m goal circle to the nearest controller-mask cell')
        for line in pose_lines(report):
            print(line)
        print()
        print(f'Rules (the SLAM map: {inputs.slam_path})')
    for result in report.results:
        print(result)
    failed = report.failed
    print(f'{len(report.results) - len(failed)} of {len(report.results)} mask rules pass')


# ----------------------------------------------------------------------------- the overlay


def _mix(colour, other, share):
    """Return the RGB colour ``share`` of the way from ``colour`` to ``other``."""
    a, b = np.array(to_rgb(colour)), np.array(to_rgb(other))
    return tuple(a + (b - a) * share)


@dataclass(frozen=True)
class Palette:
    """The overlay's colours, from the layout's style (its keepout red and speed amber)."""

    ramp_low: tuple           # planning mask 1
    ramp_high: tuple          # planning mask 99
    core: tuple               # planning mask 100
    controller: tuple         # controller mask 100
    slow: tuple               # the lowest speed limit
    fast: tuple               # the highest speed limit


def palette(layout):
    """Return the overlay's Palette: one red for the keepout masks, one amber for speed."""
    red, amber = layout.style.keepout_paint, layout.style.speed_paint
    return Palette(ramp_low=_mix(red, 'white', 0.50), ramp_high=_mix(red, 'white', 0.25),
                   core=to_rgb(red), controller=_mix(red, 'black', 0.45),
                   slow=_mix(amber, 'black', 0.30), fast=to_rgb(amber))


def _rgba(shape):
    return np.zeros(shape + (4,))


def _paint(image, chosen, colour):
    image[chosen, :3] = colour
    image[chosen, 3] = 1.0


def _extent(grid):
    x0, y0, _ = grid.origin
    return (x0, x0 + grid.width * grid.resolution, y0, y0 + grid.height * grid.resolution)


def _draw_slam(ax, slam, under=None):
    """
    Draw the SLAM map, and its occupied cells again over the masks (zorder 4).

    ``under`` (on the SLAM map's grid) marks the cells whose walls stay under the masks: the
    controller mask's dark red would swallow the wall ink.
    """
    cells = slam.cells
    base = np.empty(cells.shape + (3,))
    base[...] = to_rgb(UNKNOWN_COLOUR)
    base[cells == occupancy.FREE] = to_rgb(FREE_COLOUR)
    base[cells == occupancy.OCCUPIED] = to_rgb(WALL_COLOUR)
    ax.imshow(base, origin='lower', extent=_extent(slam), interpolation='nearest', zorder=1)
    walls = _rgba(cells.shape)
    on_top = cells == occupancy.OCCUPIED
    if under is not None:
        on_top &= ~under
    _paint(walls, on_top, to_rgb(WALL_COLOUR))
    ax.imshow(walls, origin='lower', extent=_extent(slam), interpolation='nearest', zorder=4)


def _under_controller(built, slam):
    """Return which SLAM map cells have their centre on a controller-mask cell."""
    controller = built[masks.KEEPOUT_LOCAL].grid
    xs, ys = map_centres(slam)
    rows, columns = controller.cell_index(np.column_stack((xs.ravel(), ys.ravel())))
    inside = controller.contains(rows, columns)
    found = np.zeros(xs.size, dtype=bool)
    found[inside] = controller.cells[rows[inside], columns[inside]] == masks.LETHAL
    return found.reshape(xs.shape)


def _draw_keepout(ax, built, colours):
    planning = built[masks.KEEPOUT_GLOBAL]
    values = planning.cells.astype(float)
    image = _rgba(values.shape)
    ramp = (values > 0) & (values < masks.LETHAL)
    share = ((values[ramp] - masks.RAMP_END) / (masks.RAMP_TOP - masks.RAMP_END))[:, None]
    image[ramp, :3] = np.array(colours.ramp_low) + (np.array(colours.ramp_high)
                                                    - np.array(colours.ramp_low)) * share
    image[ramp, 3] = 1.0
    _paint(image, values == masks.LETHAL, colours.core)
    _paint(image, built[masks.KEEPOUT_LOCAL].cells == masks.LETHAL, colours.controller)
    ax.imshow(image, origin='lower', extent=_extent(planning.grid), interpolation='nearest',
              zorder=2)


def _draw_speed(ax, built, colours):
    speed = built[masks.SPEED]
    image = _rgba(speed.cells.shape)
    limits = [margin.value for margin in built.margins.speeds]
    for value in limits:
        colour = colours.slow if value == min(limits) else colours.fast
        _paint(image, speed.cells == value, colour)
    ax.imshow(image, origin='lower', extent=_extent(speed.grid), interpolation='nearest',
              zorder=2)


HALO = [matplotlib.patheffects.withStroke(linewidth=2.4, foreground='white')]


def _zone_outlines(ax, zones, colour, width=0.7, style='-'):
    for zone in zones:
        ax.add_patch(Polygon(zone.polygon, closed=True, fill=False, edgecolor=colour,
                             linewidth=width, linestyle=style, zorder=5))


def _label(ax, x, y, text, size=7.5, **kwargs):
    ax.text(x, y, text, fontsize=size, color=INK, ha=kwargs.pop('ha', 'center'),
            va=kwargs.pop('va', 'center'), zorder=7, path_effects=HALO, **kwargs)


def _centre(polygon):
    xs = [x for x, _ in polygon]
    ys = [y for _, y in polygon]
    return (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0


def _frame(ax, xlim, ylim, title):
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect('equal')
    ax.set_title(title, loc='left', fontsize=9, color=INK)
    ax.tick_params(colors=INK_LIGHT, length=2, labelsize=7)
    for spine in ax.spines.values():
        spine.set_color(SPINE_COLOUR)


def _goal_dots(ax, report, docked=True):
    goals = [check for check in report.poses if check.is_goal]
    ax.scatter([c.x for c in goals], [c.y for c in goals], s=9, color=INK, edgecolors='white',
               linewidths=0.6, zorder=6)
    if docked:
        rest = [check for check in report.poses if not check.is_goal]
        ax.scatter([c.x for c in rest], [c.y for c in rest], s=12, facecolors='white',
                   edgecolors=INK, linewidths=0.8, zorder=6)


def draw_overlay(path, report, title):
    """Draw the masks over the SLAM map, with a close-up of the docks, and save it as a PNG."""
    inputs = report.inputs
    layout, built, slam = inputs.layout, inputs.built, inputs.slam
    colours = palette(layout)
    hall = _extent(built[masks.KEEPOUT_GLOBAL].grid)
    with matplotlib.rc_context({'font.size': 8}):
        figure = Figure(figsize=(16.0, 11.0), dpi=DPI)
        grid = figure.add_gridspec(2, 2, height_ratios=[1.35, 1.0], wspace=0.08, hspace=0.14,
                                   left=0.04, right=0.99, top=0.94, bottom=0.04)

        under = _under_controller(built, slam)
        ax = figure.add_subplot(grid[0, 0])
        _draw_slam(ax, slam, under)
        _draw_keepout(ax, built, colours)
        _zone_outlines(ax, layout.keepouts, 'white')
        _goal_dots(ax, report)
        for zone in layout.keepouts:
            if not zone.generated:
                _label(ax, *_centre(zone.polygon), zone.name.replace('_', ' '))
        _frame(ax, hall[:2], hall[2:], 'Keepout masks: planning (core and ramp) and controller')

        ax = figure.add_subplot(grid[0, 1])
        _draw_slam(ax, slam)
        _draw_speed(ax, built, colours)
        _zone_outlines(ax, layout.speed_zones, INK, width=0.6, style=(0, (3, 2)))
        _goal_dots(ax, report, docked=False)
        for zone in layout.speed_zones:
            if not zone.generated:
                _label(ax, *_centre(zone.polygon), f'{zone.name.replace("_", " ")}\n'
                       f'{zone.limit:g} m/s')
        aisle = next((zone for zone in layout.speed_zones if zone.generated), None)
        if aisle is not None:
            x, y = _centre(aisle.polygon)
            _label(ax, x, y, f'{aisle.limit:g} m/s', size=7)
        _frame(ax, hall[:2], hall[2:], 'Speed mask: each speed zone grown by its braking margin')

        _draw_docks(figure.add_subplot(grid[1, 0]), report, colours, under)
        _draw_key(figure.add_subplot(grid[1, 1]), report, colours)
        figure.suptitle(title, x=0.04, y=0.985, ha='left', fontsize=11, color=INK)
        figure.savefig(path, dpi=DPI, facecolor='white')


def _draw_docks(ax, report, colours, under):
    """The close-up of the docks: the tightest goal poses, with their goal circles."""
    inputs = report.inputs
    layout, built = inputs.layout, inputs.built
    _draw_slam(ax, inputs.slam, under)
    _draw_keepout(ax, built, colours)
    bars = [zone for zone in layout.keepouts if zone.generated]
    _zone_outlines(ax, bars, 'white')
    circle = rules.goal_clearance(layout.robot)
    xs, ys = [], []
    for check in report.poses:
        if check.kind not in (DOCKED, 'dock_staging'):
            continue
        xs.append(check.x)
        ys.append(check.y)
        if check.is_goal:
            ax.add_patch(Circle((check.x, check.y), circle, fill=False, edgecolor=INK,
                                linewidth=0.9, zorder=6))
            _label(ax, check.x, check.y + circle + 0.08,
                   f'{check.name}\ncentre {check.to_core:+.2f} m outside the core\n'
                   f'circle {check.to_controller:+.2f} m clear', size=6.5, va='bottom')
        else:
            _label(ax, check.x + 0.06, check.y - 0.02, 'docked', size=6.5, ha='left',
                   va='top')
    _goal_dots(ax, report)
    for zone in bars:
        xs += [x for x, _ in zone.polygon]
        ys += [y for _, y in zone.polygon]
    if not xs:
        ax.axis('off')
        return
    reach = built.margins.ramp_end
    xlim = (min(xs) - reach - 0.3, max(xs) + reach + 0.3)
    ylim = (min(ys) - reach - 0.1, max(ys) + circle + 0.75)
    _frame(ax, xlim, ylim, f'The docks, close up: the staging poses with their {circle:.3f} m '
                           'goal circles')


def _draw_key(ax, report, colours):
    ax.axis('off')
    built = report.inputs.built
    found = built.margins
    speeds = found.speeds
    handles = [
        Patch(facecolor=colours.controller, label=f'controller mask: 100 within '
                                                  f'{found.controller:.2f} m'),
        Patch(facecolor=colours.core, label=f'planning mask core: 100 within {found.core:.2f} m'),
        Patch(facecolor=colours.ramp_high, label=f'planning mask ramp: {masks.RAMP_TOP} '
                                                 f'at the core ...'),
        Patch(facecolor=colours.ramp_low, label=f'... down to {masks.RAMP_END} at '
                                                f'{found.ramp_end:.2f} m'),
        Line2D([], [], color='white', linewidth=0, marker='s', markersize=7,
               markerfacecolor=colours.controller, markeredgecolor='white',
               label='keepout zone (white outline)'),
    ]
    if speeds:
        handles.append(Patch(facecolor=colours.slow, label=f'speed mask {speeds[0].value}: '
                                                           f'{speeds[0].limit:g} m/s'))
    if len(speeds) > 1:
        handles.append(Patch(facecolor=colours.fast, label=f'speed mask {speeds[-1].value}: '
                                                           f'{speeds[-1].limit:g} m/s'))
    handles += [
        Line2D([], [], color=INK, linewidth=0.8, linestyle=(0, (3, 2)), label='speed zone'),
        Patch(facecolor=WALL_COLOUR, label='SLAM map: occupied cell'),
        Patch(facecolor=FREE_COLOUR, edgecolor=SPINE_COLOUR, linewidth=0.6,
              label='SLAM map: free cell'),
        Patch(facecolor=UNKNOWN_COLOUR, label='SLAM map: unknown cell'),
        Line2D([], [], linestyle='none', marker='o', markersize=4, markerfacecolor=INK,
               markeredgecolor='white', label='goal pose'),
        Line2D([], [], linestyle='none', marker='o', markersize=4.5, markerfacecolor='white',
               markeredgecolor=INK, label='docked pose (docking only)'),
    ]
    ax.legend(handles=handles, loc='upper left', ncol=2, frameon=False, fontsize=7.5,
              handlelength=1.8, columnspacing=1.5, borderaxespad=0.0, labelcolor=INK)
    lines = []
    for result in report.results:
        for line in str(result).split('\n'):
            lines.append(textwrap.fill(line, 92, subsequent_indent='       '))
    ax.text(0.0, 0.68, '\n'.join(lines), transform=ax.transAxes, va='top', fontsize=6.6,
            family='monospace', color=INK, linespacing=1.35)


def _write_overlay(path, report, title):
    """Draw the overlay; print what happened and return True if it was written."""
    try:
        draw_overlay(path, report, title)
    except OSError as error:
        print(f'error: cannot write the overlay {path}: {error.strerror}', file=sys.stderr)
        return False
    print(f'wrote {path}')
    return True


# ----------------------------------------------------------------------------- the command


def main(argv=None):
    """Run the masks command; return its exit code."""
    parser = argparse.ArgumentParser(
        description='Check the keepout and speed masks against the rules of plan 3.3, and draw '
                    'them over the SLAM map. Reads the source tree, like generate.')
    parser.add_argument('--src', default='src',
                        help='the workspace source directory (default: ./src)')
    parser.add_argument('--map', help='the SLAM map YAML file (default: '
                                      'SRC/warehouse_navigation/maps/<layout name>.yaml)')
    parser.add_argument('--report', action='store_true',
                        help='also print the margins, each mask\'s grid and cell hash, and the '
                             'registry poses against the masks')
    parser.add_argument('--overlay', help='PNG file to draw the masks over the SLAM map in')
    args = parser.parse_args(argv)

    try:
        inputs = read_inputs(args.src, args.map)
    except OSError as error:
        print(f'error: {error}\nRun this from the workspace root (the folder with src/ in it), '
              'or pass --src.', file=sys.stderr)
        return 2
    except ValueError as error:   # a LayoutError, a MapError, a bad robot.yaml or Nav2 limit
        print(f'error: {error}', file=sys.stderr)
        return 2

    report = run_checks(inputs)
    print_report(report, args.report)
    failed = report.failed
    if args.overlay:
        verdict = ('all mask rules pass' if not failed
                   else '1 rule fails' if len(failed) == 1 else f'{len(failed)} rules fail')
        title = (f'masks: the keepout and speed masks of "{inputs.layout.name}" over the SLAM '
                 f'map {os.path.basename(inputs.slam_path)}: {verdict}')
        if not _write_overlay(args.overlay, report, title):
            return 2
    return 0 if not failed else 1


if __name__ == '__main__':
    sys.exit(main())
