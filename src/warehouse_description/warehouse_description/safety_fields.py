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
Print what each safety field must cover next to the field as configured (plan section 3.4).

    ros2 run warehouse_description safety_fields

The collision monitor stops the robot when its scans have points inside the field of the band
that the command falls in: warehouse_navigation's config/nav2_params.yaml, collision_monitor,
velocity_fields. This prints four parts:

1. Sources: the scans the monitor reads, each matched by its topic to a lidar of robot.yaml, with
   the height of its scan plane. A body lower than every plane is in no scan.
2. Bands: for each band what its polygon must cover, from robot.yaml and controllers.yaml
   through robot_config's sweep model, next to the polygon and the spare on each side. Then each
   band's points as the file gives them: check H10 (warehouse_navigation's README) compares them
   with the running monitor's.
3. The band that each command selects, for the commands of Nav2, of the base, of the teleop
   window and any command at all (teleop_twist_keyboard has no limit), and the commands that
   select none. The teleop window's commands reach the monitor through twist_mux only while Nav2
   runs, and then in its manual mode (0.3 m/s both ways).
4. teleop_twist_keyboard: the band each of its keys selects, and the press of q, w or e after
   which a key's command is in no band, if any press does.

It is a table without a verdict (plan Q4 (c)): the safety scenarios of stages S8a and S8b are
the verdict. It reads files only, starts no ROS node, and exits 0 once it has printed the
table, whatever the spares are; 1 if it cannot read its inputs.
"""

import argparse
from dataclasses import dataclass
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError
import yaml

from warehouse_description import robot_config

# The teleop window's defaults (warehouse_bringup's teleop_window.py, parameters
# manual_mode_speed and max_reverse_speed). warehouse_bringup depends on this package, so they
# are written here by hand: keep them in step.
TELEOP_MANUAL_MODE_SPEED = 0.3   # m/s, forward and backward while Nav2 runs (plan Q2 (b))
TELEOP_MAX_REVERSE_SPEED = 0.3   # m/s, backward at any time: the base's reverse limit

# teleop_twist_keyboard, Jazzy's 2.4.1 (teleop_twist_keyboard.py). It sends key x speed forward
# and key x turn, with no limit of its own; a press of q multiplies speed and turn by 1.1, w
# speed only, e turn only. Not part of this project, so written here by hand.
KEYBOARD_SPEED = 0.5             # m/s, its parameter speed
KEYBOARD_TURN = 1.0              # rad/s, its parameter turn
KEYBOARD_ADVISED_SPEED = 0.3     # m/s: -p speed:=0.3, as warehouse_bringup's README advises
KEYBOARD_STEP = 1.1
KEYBOARD_PRESSES = 100           # the most presses looked at
# Its keys for a robot that drives and turns: (forward, turn) factors. The others drive
# sideways or up (holonomic robots), which this base ignores.
KEYBOARD_KEYS = {'i': (1, 0), 'u': (1, 1), 'o': (1, -1), 'j': (0, 1), 'l': (0, -1),
                 ',': (-1, 0), '.': (-1, 1), 'm': (-1, -1)}
KEYBOARD_ROWS = (('i',), ('u', 'o'), ('j', 'l'), (',',), ('.', 'm'))

# Nav2 1.3.13's defaults for the collision monitor: the node's source_timeout
# (collision_monitor_node.cpp 269), a source's type (361-362), topic and enabled (source.cpp
# 65-72), and a polygon's min_points (polygon.cpp 356). A source's source_timeout defaults to
# the node's.
NODE_SOURCE_TIMEOUT = 2.0        # s
MIN_POINTS_DEFAULT = 4


@dataclass(frozen=True)
class Band:
    """One band of velocity_fields: the commands it takes and its polygon in base_footprint."""

    name: str
    linear: tuple    # (min, max) of v [m/s], bounds included
    angular: tuple   # (min, max) of w [rad/s], bounds included
    points: tuple    # ((x, y), ...) [m]
    text: str        # the points as the file gives them: one string, as the monitor reads it

    def contains(self, v, w):
        """Return True if the command (v, w) falls in this band."""
        return (self.linear[0] <= v <= self.linear[1]
                and self.angular[0] <= w <= self.angular[1])


@dataclass(frozen=True)
class Source:
    """One source of the collision monitor (observation_sources), as configured."""

    name: str
    type: str
    topic: str              # relative to the robot's namespace, as robot.yaml's lidar topics
    source_timeout: float   # s
    enabled: bool


@dataclass(frozen=True)
class Monitor:
    """What this tool reads from nav2_params.yaml."""

    bands: tuple            # Band per entry of velocity_polygons, in their order
    min_points: int         # velocity_fields.min_points
    sources: tuple          # Source per entry of observation_sources, in their order
    nav2_linear: tuple      # (min, max) of v: the velocity smoother's limits [m/s]
    nav2_angular: tuple     # (min, max) of w [rad/s]


def nav2_params_path():
    """
    Return the path of warehouse_navigation's installed nav2_params.yaml.

    warehouse_navigation depends on this package, so this package cannot declare a dependency
    on it (colcon refuses the cycle): the file is looked up only when the tool runs.
    """
    try:
        share = get_package_share_directory('warehouse_navigation')
    except PackageNotFoundError:
        raise ValueError('warehouse_navigation is not installed: build it (colcon build '
                         '--packages-up-to warehouse_navigation) or give --nav2-params') from None
    return os.path.join(share, 'config', 'nav2_params.yaml')


def _parameters(data, node, path):
    """Return a node's ros__parameters from nav2_params.yaml (plain node keys, Nav2's style)."""
    section = data.get(node) if isinstance(data, dict) else None
    parameters = section.get('ros__parameters') if isinstance(section, dict) else None
    if not isinstance(parameters, dict):
        raise ValueError(f'{path}: no {node}: ros__parameters section (plain node keys)')
    return parameters


def _number(value, what):
    """Return a YAML number as a float; raise ValueError naming it otherwise."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{what} must be a number, not {value!r}')
    return float(value)


def parse_bands(fields, path):
    """
    Return the Bands of velocity_fields, in the order of velocity_polygons.

    ``fields`` is the velocity_fields section as a dict: from nav2_params.yaml here, or the
    running monitor's parameters (safety_scenarios), with each band's points as the one string
    Nav2 takes. ``path`` names the source in error messages.
    """
    names = fields.get('velocity_polygons')
    if not names:
        raise ValueError(f'{path}: collision_monitor has no velocity_fields.velocity_polygons')
    bands = []
    for name in names:
        where = f'{path}: collision_monitor velocity_fields.{name}'
        entry = fields.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f'{where} is missing')
        # Nav2 1.3.13 takes the points as one string, "[[x, y], ...]", which reads as YAML.
        text = entry.get('points')
        points = yaml.safe_load(text) if isinstance(text, str) else None
        if not (isinstance(points, list) and len(points) >= 3
                and all(isinstance(p, list) and len(p) == 2 for p in points)):
            raise ValueError(f'{where}.points must be a string of three or more [x, y] pairs')
        bands.append(Band(
            name=name,
            linear=tuple(_number(entry.get(key), f'{where}.{key}')
                         for key in ('linear_min', 'linear_max')),
            angular=tuple(_number(entry.get(key), f'{where}.{key}')
                          for key in ('theta_min', 'theta_max')),
            points=tuple((_number(x, f'{where}.points'), _number(y, f'{where}.points'))
                         for x, y in points),
            text=text))
    return tuple(bands)


def _sources(monitor, path):
    """Return the Sources of observation_sources, with Nav2's defaults filled in."""
    names = monitor.get('observation_sources')
    if not (isinstance(names, list) and names and all(isinstance(n, str) for n in names)):
        raise ValueError(f'{path}: collision_monitor observation_sources must be a list of names')
    node_timeout = _number(monitor.get('source_timeout', NODE_SOURCE_TIMEOUT),
                           f'{path}: collision_monitor source_timeout')
    sources = []
    for name in names:
        where = f'{path}: collision_monitor {name}'
        entry = monitor.get(name, {})
        if not isinstance(entry, dict):
            raise ValueError(f'{where} must be a section')
        enabled = entry.get('enabled', True)
        if not isinstance(enabled, bool):
            raise ValueError(f'{where}.enabled must be true or false')
        sources.append(Source(
            name=name, type=str(entry.get('type', 'scan')), topic=str(entry.get('topic', 'scan')),
            source_timeout=_number(entry.get('source_timeout', node_timeout),
                                   f'{where}.source_timeout'),
            enabled=enabled))
    return tuple(sources)


def read_nav2(path):
    """
    Return the Monitor configured in nav2_params.yaml: bands, min_points, sources, Nav2's limits.

    The velocity smoother's limits ([x, y, theta] lists) bound every command Nav2 sends.
    """
    with open(path) as stream:
        data = yaml.safe_load(stream)
    monitor = _parameters(data, 'collision_monitor', path)
    fields = monitor.get('velocity_fields')
    if not isinstance(fields, dict):
        raise ValueError(f'{path}: collision_monitor has no velocity_fields section')
    min_points = fields.get('min_points', MIN_POINTS_DEFAULT)
    if isinstance(min_points, bool) or not isinstance(min_points, int):
        raise ValueError(f'{path}: collision_monitor velocity_fields.min_points must be an '
                         f'integer, not {min_points!r}')
    smoother = _parameters(data, 'velocity_smoother', path)
    limits = {}
    for key in ('min_velocity', 'max_velocity'):
        values = smoother.get(key)
        if not (isinstance(values, list) and len(values) == 3):
            raise ValueError(f'{path}: velocity_smoother {key} must be a list [x, y, theta]')
        limits[key] = [_number(value, f'{path}: velocity_smoother {key}') for value in values]
    return Monitor(bands=parse_bands(fields, path), min_points=min_points,
                   sources=_sources(monitor, path),
                   nav2_linear=(limits['min_velocity'][0], limits['max_velocity'][0]),
                   nav2_angular=(limits['min_velocity'][2], limits['max_velocity'][2]))


def band_of(bands, v, w):
    """Return the first band that contains the command (v, w), as the monitor picks; or None."""
    return next((band for band in bands if band.contains(v, w)), None)


def _distance_from_origin(a, b):
    """Return the distance from base_footprint (0, 0) to the segment from a to b."""
    (x1, y1), (x2, y2) = a, b
    dx, dy = x2 - x1, y2 - y1
    t = max(0.0, min(1.0, -(x1 * dx + y1 * dy) / (dx * dx + dy * dy)))
    return math.hypot(x1 + t * dx, y1 + t * dy)


def _contains_origin(points):
    """Return True if the polygon contains base_footprint (0, 0): count edge crossings."""
    inside = False
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        if (y1 > 0.0) != (y2 > 0.0) and x1 + (0.0 - y1) * (x2 - x1) / (y2 - y1) > 0.0:
            inside = not inside
    return inside


def polygon_reach(points):
    """
    Return how far a polygon round base_footprint is sure to reach, in metres.

    An axis-aligned rectangle: ('box', front, rear, half_width), where half_width is the nearer
    of its two sides. Any other polygon: ('radius', r), the distance from base_footprint to its
    nearest side (the largest circle round base_footprint inside it), negative if
    base_footprint lies outside it.
    """
    xs = sorted({x for x, _ in points})
    ys = sorted({y for _, y in points})
    if len(points) == 4 and set(points) == {(x, y) for x in xs for y in ys}:
        return 'box', xs[1], xs[0], min(ys[1], -ys[0])
    nearest = min(_distance_from_origin(a, b) for a, b in zip(points, points[1:] + points[:1]))
    return 'radius', nearest if _contains_origin(points) else -nearest


def coverage(bands, linear, angular):
    """
    Return the bands that commands in a range select, and the parts of the range in none.

    The monitor takes the first band that contains the command, bounds included. The bands'
    bounds cut the range into cells: each bound, and each gap between two bounds, on each axis.
    One command per cell tests it, which is exact for rectangles. A range or a bound may be
    infinite (-inf, inf). The parts in no band come back as ((v_low, v_high), (w_low, w_high))
    rectangles of neighbouring cells; an edge of such a part may itself lie in a band.
    """
    def between(a, b):
        """Return a command inside the gap from a to b, also when a or b is infinite."""
        if math.isinf(a) and math.isinf(b):
            return 0.0
        if math.isinf(a):
            return b - 1.0
        if math.isinf(b):
            return a + 1.0
        return (a + b) / 2

    def cells(low, high, bounds):
        """Return (a command, its cell's low end, high end) for each cell, in order."""
        values = sorted({low, high} | {b for b in bounds if low < b < high})
        samples = [(value, value, value) for value in values]
        samples += [(between(a, b), a, b) for a, b in zip(values, values[1:])]
        return sorted(samples)

    v_bounds = [bound for band in bands for bound in band.linear]
    w_bounds = [bound for band in bands for bound in band.angular]
    selected = set()
    rows = []   # per cell of v: its runs of neighbouring w cells that are in no band
    for v, v_low, v_high in cells(*linear, v_bounds):
        runs = []
        in_run = False
        for w, w_low, w_high in cells(*angular, w_bounds):
            first = band_of(bands, v, w)
            if first is not None:
                selected.add(first.name)
                in_run = False
            elif in_run:
                runs[-1] = (runs[-1][0], w_high)
            else:
                runs.append((w_low, w_high))
                in_run = True
        rows.append((v_low, v_high, tuple(runs)))
    # Neighbouring cells of v with the same runs of w form one rectangle.
    merged = []
    for v_low, v_high, runs in rows:
        if runs and merged and merged[-1][2] == runs and merged[-1][1] == v_low:
            merged[-1] = (merged[-1][0], v_high, runs)
        elif runs:
            merged.append((v_low, v_high, runs))
    uncovered = [((v_low, v_high), run) for v_low, v_high, runs in merged for run in runs]
    return [band.name for band in bands if band.name in selected], uncovered


def _span(low, high, decimals=2):
    """Return a range as text, '-0.30 … 1.20', or one value when low equals high."""
    if low == high:
        return f'{low:.{decimals}f}'
    return f'{low:.{decimals}f} … {high:.{decimals}f}'


def _ordinal(number):
    """Return 1st, 2nd, 3rd, 4th, ... 11th, 12th, 13th, ... 21st."""
    if 10 <= number % 100 <= 20:
        suffix = 'th'
    else:
        suffix = {1: 'st', 2: 'nd', 3: 'rd'}.get(number % 10, 'th')
    return f'{number}{suffix}'


def print_inputs(paths, robot, base, monitor):
    """Print the files read and every input with the file and key it comes from."""
    safety = robot.safety
    print('Safety fields of the collision monitor (plan §3.4): what each band needs, next to '
          'its polygon.')
    print('A table without a verdict: the safety scenarios of stages S8a and S8b are the '
          'verdict.')
    print('\nFiles')
    for name, path in paths.items():
        print(f'  {name:<17} {path}')
    # Numbers as the files write them (str() of a float: 0.25, -0.3, 1.0).
    inputs = [
        ('outline', f'{robot.length} x {robot.width} m: x ±{robot.half_length}, '
                    f'y ±{robot.half_width}', 'robot.yaml', 'footprint.length, .width'),
        ('braking', f'{base.braking} m/s²', 'robot.yaml', 'limits.linear.max_deceleration'),
        ('reaction time', f'{safety.reaction_time} s', 'robot.yaml', 'safety.reaction_time'),
        ('stop margin', f'{safety.stop_margin} m', 'robot.yaml', 'safety.stop_margin'),
        ('rotation margin', f'{safety.rotation_margin} m', 'robot.yaml',
         'safety.rotation_margin'),
        ("base's limits",
         f'v {base.min_velocity} … {base.max_velocity} m/s, '
         f'ω {base.min_angular_velocity} … {base.max_angular_velocity} rad/s',
         'controllers.yaml', 'linear.x, angular.z: min/max_velocity'),
        ('angular braking', f'{base.angular_braking} rad/s²', 'controllers.yaml',
         'angular.z.max_deceleration'),
        ("Nav2's limits",
         f'v {monitor.nav2_linear[0]} … {monitor.nav2_linear[1]} m/s, '
         f'ω {monitor.nav2_angular[0]} … {monitor.nav2_angular[1]} rad/s',
         'nav2_params.yaml', 'velocity_smoother: min/max_velocity'),
        ('bands', ' '.join(band.name for band in monitor.bands), 'nav2_params.yaml',
         'collision_monitor: velocity_fields'),
        ('sources', ' '.join(source.name for source in monitor.sources), 'nav2_params.yaml',
         'collision_monitor: observation_sources'),
    ]
    print('\nInputs (the base is diff_drive_controller, configured in controllers.yaml)')
    for name, value, source, key in inputs:
        print(f'  {name:<16} {value:<41} {source:<17} {key}')


def _view(lidar):
    """Return what a lidar sees, as angles counter-clockwise from straight ahead."""
    if lidar.fov_deg >= 360.0:
        return 'all round'
    start = (lidar.yaw_deg - lidar.fov_deg / 2.0 + 180.0) % 360.0 - 180.0
    return f'{start:.0f}° … {start + lidar.fov_deg:.0f}°'


def print_sources(robot, monitor):
    """Print the scans the monitor reads, each next to the lidar of robot.yaml that makes it."""
    print(f'\nSources (collision_monitor observation_sources). A field counts the points of all '
          f'of them\ntogether and stops the robot at {monitor.min_points} points or more '
          '(min_points); a scan older than its\nsource_timeout stops the robot too ("invalid '
          'source"). Each scan is matched by its topic to a\nlidar of robot.yaml: where it '
          'stands (from base_footprint), the height of its scan plane, and\nthe angles it sees, '
          'counter-clockwise from straight ahead.\n')
    print(f'  {"source":<10} {"topic":<15} {"timeout":>7}  {"lidar":<16} {"x, y [m]":<13} '
          f'{"plane":<7} {"view":<16} range')
    lidars = {lidar.topic: lidar for lidar in robot.lidars}
    read = []
    for source in monitor.sources:
        lidar = lidars.get(source.topic) if source.type == 'scan' else None
        start = f'  {source.name:<10} {source.topic:<15} {source.source_timeout:>5g} s  '
        off = '' if source.enabled else '   disabled: not read'
        if lidar is None:
            print(f'{start}no lidar of robot.yaml publishes it (type {source.type}){off}')
            continue
        if source.enabled:
            read.append(lidar)
        where = f'{lidar.x:+.2f}, {lidar.y:+.2f}'
        print(f'{start}{lidar.name:<16} {where:<13} {lidar.height:.2f} m  {_view(lidar):<16} '
              f'{lidar.range_min:g} … {lidar.range_max:g} m{off}')
    unread = [lidar.name for lidar in robot.lidars if lidar not in read]
    print(f'  Lidars of robot.yaml that no source reads: {", ".join(unread) or "none"}.')
    planes = sorted({lidar.height for lidar in read})
    if planes:
        print(f'  A body less than {planes[0]:.2f} m tall crosses no scan plane: the monitor '
              'cannot see it.')
    for low, high in zip(planes, planes[1:]):
        topics = ', '.join(lidar.topic for lidar in read if lidar.height <= low)
        print(f'  A body at least {low:.2f} m but less than {high:.2f} m tall crosses only the '
              f'plane of {topics}.')


def print_bands(robot, base, bands):
    """Print one row per band: its commands, its need, its polygon and the spare."""
    samples = robot_config.BAND_SAMPLES
    print(f'\nNeed: the outline swept from the moment an obstacle appears until the robot '
          f'stands, for {samples} x {samples}\ncommands spread over the band, each clamped to '
          'the base\'s limits: the command holds for the reaction\ntime, then the base brakes '
          'v and ω to zero. Plus the stop margin. Spare: how much further the polygon\n'
          'reaches on that side (negative: not far enough). Metres, in base_footprint.\n')
    group = 23   # the width of one group of three sides, as in `sides` below
    print(f'{"":<45}{"need":<{group}}{"polygon":<{group}}spare')
    sides = f'{"front":>6} {"rear":>7} {"|y|":>6}  '
    print(f' #  {"band":<10} {"v [m/s]":<14} {"ω [rad/s]":<14} {sides * 3}'.rstrip())
    notes = []
    for order, band in enumerate(bands, start=1):
        need = robot.field_need(base, band.linear, band.angular)
        reach = polygon_reach(band.points)
        if reach[0] == 'box':
            _, front, rear, half_width = reach
            cells = (f'{need.front:6.3f} {need.rear:7.3f} {need.half_width:6.3f}  '
                     f'{front:6.3f} {rear:7.3f} {half_width:6.3f}  '
                     f'{front - need.front:6.3f} {need.rear - rear:7.3f} '
                     f'{half_width - need.half_width:6.3f}')
        else:
            radius = reach[1]
            cells = ''.join(f'{" radius " + format(value, ".3f"):<{group}}' for value in (
                need.radius, radius, radius - need.radius)).rstrip()
            circle = robot.rotation_circle_radius
            holds = ('so it holds the whole circle' if radius >= circle else
                     f'so the circle reaches {(circle - radius) * 1000:.1f} mm past them')
            notes.append(
                f'{band.name}: drawn round the circle that a robot standing or turning in '
                f'place keeps clear (plan §2.6):\n  corner radius {robot.r_circumscribed:.3f} '
                f'+ rotation margin {robot.safety.rotation_margin:.3f} = {circle:.3f} m.\n  Its '
                f'polygon\'s sides are {radius:.4f} m from base_footprint at the nearest, '
                f'{holds}.')
        print(f'{order:2d}  {band.name:<10} {_span(*band.linear):<14} '
              f'{_span(*band.angular):<14} {cells}')
    for note in notes:
        print(f'\n{note}')


def print_points(bands):
    """Print each band's points as configured: H10 compares them with the running monitor's."""
    print("\nThe points of each band as configured: the string the monitor reads. Check H10 "
          "(warehouse_navigation's\nREADME) compares each with what `ros2 param get` prints "
          'for the running monitor.')
    for band in bands:
        print(f'  {band.name}: {band.text}')


def print_coverage(base, monitor):
    """Print, for the commands of Nav2, the base, the teleop window and any command, the bands."""
    bands = monitor.bands
    print('\nThe band each command selects: the first that contains it, bounds included.')
    base_angular = (base.min_angular_velocity, base.max_angular_velocity)
    # The teleop window sends to twist_mux (cmd_vel_teleop), which passes its commands to the
    # collision monitor only while Nav2 runs, and then the window is in its manual mode: forward
    # and backward at most its manual_mode_speed, turning at up to the base's limit (plan
    # Q2 (b)). Without Nav2 no monitor checks any command.
    teleop_linear = (max(-TELEOP_MANUAL_MODE_SPEED, base.min_velocity),
                     min(TELEOP_MANUAL_MODE_SPEED, base.max_velocity))
    for name, linear, angular in (
            ("Nav2's commands (the velocity smoother's limits)", monitor.nav2_linear,
             monitor.nav2_angular),
            ('the base (every command it carries out)',
             (base.min_velocity, base.max_velocity), base_angular),
            ('the teleop window in its manual mode, while Nav2 runs', teleop_linear,
             base_angular),
            # teleop_twist_keyboard: no limit of its own (print_keyboard()).
            ('any command (teleop_twist_keyboard after any number of presses)',
             (-math.inf, math.inf), (-math.inf, math.inf))):
        selected, uncovered = coverage(bands, linear, angular)
        print(f'  {name}: v {_span(*linear)} m/s, ω {_span(*angular)} rad/s')
        print(f'    selects {", ".join(selected) or "no band"}')
        if not uncovered:
            print('    in no band: none')
        for v_range, w_range in uncovered:
            print(f'    in no band: v {_span(*v_range)} m/s, ω {_span(*w_range)} rad/s')
    print(f'  Without Nav2 the teleop window drives up to {base.max_velocity:g} m/s forward and '
          f'{TELEOP_MAX_REVERSE_SPEED:g} m/s backward\n  (max_reverse_speed), through '
          'twist_mux straight to the base: no collision monitor runs then.')


def first_press_in_no_band(bands, speed, turn, speed_step, turn_step):
    """
    Return (presses, speed, turn) after the first press that puts a key's command in no band.

    Each press multiplies speed by speed_step and turn by turn_step, as teleop_twist_keyboard
    does. None if no key leaves every band within KEYBOARD_PRESSES presses.
    """
    for presses in range(1, KEYBOARD_PRESSES + 1):
        speed *= speed_step
        turn *= turn_step
        if any(band_of(bands, forward * speed, turning * turn) is None
               for forward, turning in KEYBOARD_KEYS.values()):
            return presses, speed, turn
    return None


def print_keyboard(base, bands):
    """Print the band each key of teleop_twist_keyboard selects, and when they select none."""
    print('\n  teleop_twist_keyboard, remapped to cmd_vel_teleop while Nav2 runs '
          "(warehouse_bringup's README).\n  It sends key x speed [m/s] and key x turn [rad/s], "
          'with no limit of its own:')
    speeds = (KEYBOARD_ADVISED_SPEED, KEYBOARD_SPEED)
    titles = (f'speed {KEYBOARD_ADVISED_SPEED:g}, turn {KEYBOARD_TURN:.1f} (advised)',
              f'speed {KEYBOARD_SPEED:g}, turn {KEYBOARD_TURN:.1f} (its defaults)')
    print(f'    {"keys":<6}' + ''.join(f'{title:<33}' for title in titles).rstrip())
    for row in KEYBOARD_ROWS:
        cells = []
        for speed in speeds:
            forward, turning = KEYBOARD_KEYS[row[0]]
            v, w = forward * speed, turning * KEYBOARD_TURN
            names = []
            for key in row:
                band = band_of(bands, KEYBOARD_KEYS[key][0] * speed,
                               KEYBOARD_KEYS[key][1] * KEYBOARD_TURN)
                names.append(band.name if band else 'no band')
            names = list(dict.fromkeys(names))    # one name when both keys select the same
            turn = f'±{abs(w):.2f}' if len(row) == 2 else f'{w:.2f}'
            cells.append(f'{v:5.2f} {turn:>5}  {", ".join(names):<20}')
        print(f'    {" ".join(row):<6}' + ''.join(f'{cell:<33}' for cell in cells).rstrip())
    print(f'    Each press of w multiplies speed by {KEYBOARD_STEP:g}, of e turn, of q both, '
          'without a limit.')
    if not coverage(bands, (-math.inf, math.inf), (-math.inf, math.inf))[1]:
        print('    After any number of presses of q, w or e, in no band: none (the bands take '
              'every command:\n    any command, above).')
        return
    print("    The first press after which a key's command is in no band, and speed and turn "
          'then:')
    for speed in speeds:
        found = []
        for key, steps in (('w', (KEYBOARD_STEP, 1.0)), ('e', (1.0, KEYBOARD_STEP)),
                           ('q', (KEYBOARD_STEP, KEYBOARD_STEP))):
            press = first_press_in_no_band(bands, speed, KEYBOARD_TURN, *steps)
            found.append(f'{key} none in {KEYBOARD_PRESSES}' if press is None else
                         f'{key} the {_ordinal(press[0])} ({press[1]:.3f}, {press[2]:.3f})')
        print(f'      from speed {speed:g}: {"; ".join(found)}')
    print('    In no band the monitor keeps the field of the command before and warns every 2 s, '
          f'while the base\n    drives at up to {base.max_velocity:g} m/s and '
          f'{base.max_angular_velocity:g} rad/s: that field may be sized for a slower band.')


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Print what each safety field must cover (from robot.yaml and '
                    'controllers.yaml) next to the polygons in nav2_params.yaml, and the scans '
                    'the collision monitor reads. A table, no verdict.')
    parser.add_argument('--robot', metavar='FILE',
                        help='robot.yaml (default: the installed one)')
    parser.add_argument('--controllers', metavar='FILE',
                        help='controllers.yaml (default: the installed one)')
    parser.add_argument('--nav2-params', metavar='FILE',
                        help="nav2_params.yaml (default: warehouse_navigation's installed one)")
    args = parser.parse_args(argv)
    try:
        paths = {
            'robot.yaml': args.robot or robot_config.default_path(),
            'controllers.yaml': args.controllers or robot_config.controllers_path(),
            'nav2_params.yaml': args.nav2_params or nav2_params_path(),
        }
        robot = robot_config.load(paths['robot.yaml'])
        base = robot_config.load_base(robot, paths['controllers.yaml'])
        monitor = read_nav2(paths['nav2_params.yaml'])
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(f'safety_fields: {error}', file=sys.stderr)
        return 1
    print_inputs(paths, robot, base, monitor)
    print_sources(robot, monitor)
    print_bands(robot, base, monitor.bands)
    print_points(monitor.bands)
    print_coverage(base, monitor)
    print_keyboard(base, monitor.bands)
    return 0
