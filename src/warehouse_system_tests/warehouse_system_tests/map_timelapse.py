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

r"""
Make a time-lapse GIF from a bag: a map being built, or a navigation run (``--nav``).

Usage::

    ros2 run warehouse_system_tests map_timelapse BAG OUT.gif [--namespace robot1]
        [--map-topic /map] [--frames 60] [--width 640] [--frame-ms 100] [--max-mb 3.0]
    ros2 run warehouse_system_tests map_timelapse --nav BAG OUT.gif [--map MAP.yaml]
        [--no-zones] [--namespace robot1] [--frames 240] [--width 640] [--frame-ms 100]
        [--max-mb 3.0]

**A map being built** (Phase 2). Record the map and the ground truth while slam_toolbox maps
(plan F5 and F8)::

    ros2 bag record -o bags/mapping --use-sim-time --topics /map \
        /robot1/ground_truth/odom /clock

Each frame shows the newest /map at its moment, coloured as RViz and check_map colour maps
(unknown light grey, free off-white, occupied black), the ground-truth path so far in blue and
the robot in orange. The frames are evenly spaced in sim time (header stamps) from the first
map to the last.

**A navigation run** (``--nav``, plan stage 3a-runs). The bag is one that nav_benchmark or a
safety_scenarios case recorded (with --use-sim-time): it needs ground truth and cmd_vel, and
draws Nav2's plan, the twist_mux chain (cmd_vel_mux, cmd_vel_teleop) and the navigate_to_pose
action's status when the bag has them. Each frame shows, from the bottom up:

1. the saved map Nav2 ran on (``--map``, default warehouse_navigation's maps/warehouse.yaml),
   in greys, so that it stays in the background;
   then the zones of the layout (stage S9; ``--no-zones`` leaves them out, for a run from
   before stage S6b, when Nav2 had none): keep-out zones in red, speed zones in amber, the
   status colours "critical" and "warning" of the dataviz reference palette. Each zone is its
   true polygon (layout.yaml, the polygons evaluate_navigation judges against), drawn as a light
   tint of the floor inside it, so walls and racks keep the map's grey, and an edge in the full
   colour. They lie under the trail: the robot's footprints cover a speed zone it crosses;
2. the footprint trail: the robot's outline (robot.yaml) painted at the ground-truth poses up to
   the frame's moment, each in the colour of the ground-truth speed there (over 0.1 s, as
   evaluate_navigation measures it). The trail is as wide as the robot, and a newer footprint
   covers an older one;
3. Nav2's newest plan while a goal runs, with its end, the goal, as a disc;
4. the robot's outline at the frame's moment, with a line to its front;
5. a strip above the map with the time since the first frame, the distance driven, the speed
   and who drives: "teleop has priority" while the newest command twist_mux passed on came from
   cmd_vel_teleop (twist_mux passes stamps on unchanged, so the stamp tells), else "Nav2 drives"
   while a goal runs, else the last goal's result. A strip below the map holds the key; it
   takes a second row when the picture is too narrow for one.

The frames are evenly spaced in sim time from 1 s before the first goal starts to 1 s after
the last goal ends; without the action status, over the whole ground truth.

The GIF is written with Pillow: no screen recorder, no ffmpeg, no display. All frames share one
palette, and Pillow stores of each frame only the rectangle that changed since the frame
before, which keeps the file small. A frame identical to the one before is not stored at all:
the one before stays on screen longer instead (the robot standing before and after a goal, for
example), so the file can hold fewer frames than --frames. If it would still be larger than
--max-mb (3 MB, the repository's limit for files in docs/media), the command keeps every
second frame (each shown twice as long, so the GIF plays as long as before), then makes the
frames narrower, until the file fits. The last frame stays on screen for 2 s.

Exit codes: 0 written; 1 it cannot be made small enough; 2 the bag cannot be read or lacks
what the mode needs (a map; with --nav ground truth and cmd_vel), the map file cannot be
read, or the GIF cannot be written.
"""

import argparse
from dataclasses import dataclass
import io
import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
import numpy as np
from PIL import Image
from PIL import ImageDraw
from PIL import ImageFont
from warehouse_description import robot_config
from warehouse_layout import model
from warehouse_layout import occupancy
from warehouse_system_tests import bags
from warehouse_system_tests import navigation_eval
from warehouse_system_tests import ros_helpers as rh
from warehouse_system_tests import zones

# The palette: one index per colour, shared by all frames. Map colours as in check_map's
# overlay; the path and the robot wear categorical slots 1 and 2 of the dataviz palette.
UNKNOWN, FREE, OCCUPIED, PATH, ROBOT, INK_SECONDARY = range(6)
PALETTE = ('#e1e0d9', '#fcfcfb', '#0b0b0b', '#2a78d6', '#eb6834', '#52514e')

# nav_msgs/OccupancyGrid values (0-100, -1 unknown) read with map_saver_cli's default
# thresholds (0.65 and 0.25). slam_toolbox publishes only 0, 100 and -1.
OCCUPIED_FROM = 65
FREE_UP_TO = 25

MARGIN = 0.5                     # m around the largest map and the path
BAND = 20                        # px: the label strip above the map (and the key below, --nav)
HOLD_MS = 2000                   # ms the last frame stays on screen
MIN_FRAMES = 8                   # fitting the size limit drops frames down to this many
MIN_WIDTH = 160                  # px, and shrinks the width down to this
MAPPING_FRAMES = 60              # default --frames of a mapping time-lapse

# --nav. Its palette keeps the first three indices for the map (GridMap.colours returns them),
# but with mid-grey walls: the map is the background here, as in evaluate_navigation's plot.
# The trail's speed is a magnitude, so it takes one hue from light to dark: steps 250, 350, 450,
# 550 and 700 of the dataviz reference palette's sequential blue, which pass its ordinal checks
# against the free floor (lightness falls step by step, the lightest step at 2:1). The plan and
# its goal are one series, in categorical slot 2 (orange). The robot is drawn in the primary ink
# inside a ring of the floor colour, so it shows on every step of the ramp. The zones (stage S9)
# wear the reference palette's fixed status colours, never a series colour: keep-out is
# "critical" (#dc3c3d), a speed zone "warning" (#fbb315), each as its edge, and as a tint of the
# floor for its inside: the status colour at 30 % (keep-out) and 35 % (speed) over the floor
# #fcfcfb, light enough that the plan and every step of the speed ramp read on it. The key
# names both, so the colour never carries the meaning alone.
NAV_PALETTE = ('#e1e0d9', '#fcfcfb', '#898781', '#0b0b0b', '#52514e', '#f47230',
               '#84b9f3', '#519ced', '#257de0', '#1b64be', '#0e3d7e',
               '#f2c2c2', '#dc3c3d', '#fce2aa', '#fbb315')
NAV_INK, NAV_INK_SECONDARY, NAV_PLAN = 3, 4, 5
NAV_SPEEDS = (6, 7, 8, 9, 10)
NAV_KEEPOUT_FILL, NAV_KEEPOUT_EDGE, NAV_SPEED_FILL, NAV_SPEED_EDGE = 11, 12, 13, 14
ZONE_EDGE = 2                    # px: the width of a zone's edge
# m/s: the upper edges of the first four speed colours; a speed on an edge takes the slower one.
# Below 0.1 the robot stands or creeps; 0.3 and 0.5 are the caps of the speed zones (plan
# section 2.6, enforced from Phase 3b), so a zone's cap shows as a step of colour; above 0.8 it
# cruises on the open floor, where Nav2 drives at up to 1.0 m/s.
SPEED_EDGES = (0.1, 0.3, 0.5, 0.8)
NAV_FRAMES = 240                 # default --frames with --nav: 0.17 s apart for a 40 s drive
LEAD = 1.0                       # s: the first frame, before the first goal starts
TAIL = 1.0                       # s: the last frame, after the last goal ends
PLAN_LEAD = 0.5                  # s: a plan stamped this much before a goal's start is its own
# s: twist_mux's newest output counts as "who drives" for this long. It must cover twist_mux's
# 0.5 s teleop timeout (warehouse_bringup's twist_mux.yaml): for that long after teleop's last
# command it passes nothing at all, while teleop still has priority.
DRIVER_HOLD = 1.0
TRAIL_TURN = 0.05                # rad: a new footprint once the robot has turned this much


class BagError(ValueError):
    """The bag cannot be made into a time-lapse (the message says why)."""


class TooLarge(ValueError):
    """The GIF does not fit the size limit even with the fewest frames and pixels."""


@dataclass(frozen=True, eq=False)
class GridMap:
    """One nav_msgs/OccupancyGrid: cells (row 0 is the south edge), resolution, origin."""

    stamp: float                 # s, the header stamp
    resolution: float            # m per cell
    origin: tuple                # x, y, yaw of the lower-left corner of cell (0, 0)
    cells: np.ndarray            # int8, (height, width)

    @staticmethod
    def from_message(message):
        info = message.info
        cells = np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width)
        origin = info.origin
        return GridMap(rh.stamp_to_seconds(message.header.stamp), info.resolution,
                       (origin.position.x, origin.position.y, rh.yaw_of(origin.orientation)),
                       cells)

    @staticmethod
    def from_file(yaml_path):
        """Read a saved map (YAML and image) as map_server does; raise occupancy.MapError."""
        saved = occupancy.load(yaml_path)
        # Free 0, occupied 100, unknown -1, row 0 the south edge: the values of a message.
        return GridMap(0.0, saved.resolution, saved.origin, saved.cells)

    def corners(self):
        """Return the map's four corners in the map frame, as an array (4, 2)."""
        x0, y0, yaw = self.origin
        height, width = self.cells.shape
        local = np.array([(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)])
        local *= self.resolution
        cos, sin = math.cos(yaw), math.sin(yaw)
        return np.column_stack((x0 + cos * local[:, 0] - sin * local[:, 1],
                                y0 + sin * local[:, 0] + cos * local[:, 1]))

    def colours(self, x, y):
        """Return the palette index (UNKNOWN, FREE or OCCUPIED) of the cells under points."""
        x0, y0, yaw = self.origin
        cos, sin = math.cos(yaw), math.sin(yaw)
        dx, dy = x - x0, y - y0
        columns = np.floor((cos * dx + sin * dy) / self.resolution).astype(int)
        rows = np.floor((-sin * dx + cos * dy) / self.resolution).astype(int)
        height, width = self.cells.shape
        inside = (columns >= 0) & (columns < width) & (rows >= 0) & (rows < height)
        values = self.cells[rows[inside], columns[inside]]
        colours = np.full(x.shape, UNKNOWN, dtype=np.uint8)
        colours[inside] = np.where(values >= OCCUPIED_FROM, OCCUPIED,
                                   np.where((values >= 0) & (values <= FREE_UP_TO), FREE, UNKNOWN))
        return colours


@dataclass(frozen=True, eq=False)
class Path:
    """The ground-truth path: stamps [s] and positions [m], in stamp order."""

    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray

    def travelled(self, t):
        """Return the path length from the first pose up to the time t."""
        steps = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(self.x), np.diff(self.y)))))
        return float(np.interp(t, self.t, steps)) if len(self.t) else 0.0


def read_mapping(bag, map_topic, truth_topic, frames):
    """
    Read the bag: the maps for ``frames`` evenly spaced moments, and the ground-truth path.

    Returns (moments, maps, path): the frame times, the newest GridMap at each (repeated
    objects where several frames show the same map) and the Path. Two passes over the bag:
    the first reads every map's stamp and the path, the second keeps only the maps shown, so
    a long run never has all its maps in memory.
    """
    available = bags.topic_types(bag)
    if map_topic not in available:
        raise BagError(f'{bag} has no {map_topic} (it has: '
                       f'{", ".join(sorted(available)) or "no topics"})')
    stamps, poses = [], []
    for topic, message, _ in bags.read(bag, {map_topic, truth_topic}):
        stamp = rh.stamp_to_seconds(message.header.stamp)
        if topic == map_topic:
            stamps.append(stamp)
        else:
            pose = message.pose.pose
            poses.append((stamp, pose.position.x, pose.position.y, rh.yaw_of(pose.orientation)))
    if not stamps:
        raise BagError(f'{bag}: {map_topic} has no messages')
    stamps = np.asarray(stamps)
    order = np.argsort(stamps, kind='stable')          # bag order -> stamp order
    first, last = stamps[order[0]], stamps[order[-1]]
    count = 1 if last <= first else max(1, frames)
    moments = np.linspace(first, last, count) if count > 1 else np.array([last])
    # For each moment, the newest map stamped at or before it (its index in bag order).
    newest = order[np.searchsorted(stamps[order], moments, side='right') - 1]
    wanted = set(newest.tolist())
    loaded = {}
    for index, (_, message, _) in enumerate(bags.read(bag, {map_topic})):
        if index in wanted:
            loaded[index] = GridMap.from_message(message)
    poses = np.asarray(sorted(poses), dtype=float).reshape(-1, 4)
    return moments, [loaded[index] for index in newest], Path(*poses.T)


class Canvas:
    """The picture's pixel grid over the map frame: a label strip on top, then the map."""

    def __init__(self, extent, width, bottom=0):
        """Cover ``extent`` (x_min, y_min, x_max, y_max) ``width`` px wide; ``bottom`` px below."""
        x_min, y_min, x_max, y_max = extent
        self.scale = width / (x_max - x_min)            # px per m
        self.width = width
        self.map_height = max(1, int(round((y_max - y_min) * self.scale)))
        self.height = self.map_height + BAND + bottom
        self.x_min, self.y_max = x_min, y_max
        # The map-frame point at the centre of every pixel of the map area.
        x = x_min + (np.arange(self.width) + 0.5) / self.scale
        y = y_max - (np.arange(self.map_height) + 0.5) / self.scale
        self.x, self.y = np.meshgrid(x, y)

    def pixel(self, x, y):
        """Return the pixel position (column, row) of map-frame points."""
        column = (np.asarray(x) - self.x_min) * self.scale
        row = (self.y_max - np.asarray(y)) * self.scale + BAND
        return column, row


def extent_of(maps, path):
    """Return (x_min, y_min, x_max, y_max) covering every map and the path, plus a margin."""
    points = [grid.corners() for grid in {id(grid): grid for grid in maps}.values()]
    if len(path.t):
        points.append(np.column_stack((path.x, path.y)))
    points = np.concatenate(points)
    low, high = points.min(axis=0) - MARGIN, points.max(axis=0) + MARGIN
    return low[0], low[1], high[0], high[1]


def _font(size):
    try:
        return ImageFont.load_default(size=size)        # FreeType, Pillow 10.1 and newer
    except TypeError:
        return ImageFont.load_default()


def _palette_values(colours):
    """Return the flat list of RGB values Image.putpalette takes for '#rrggbb' colours."""
    return [value for colour in colours
            for value in (int(colour[1:3], 16), int(colour[3:5], 16), int(colour[5:7], 16))]


def render(canvas, grid, path, moment, start, font):
    """Return one frame (a palette image): the map, the path up to ``moment``, the robot."""
    image = Image.new('P', (canvas.width, canvas.height), FREE)
    image.putpalette(_palette_values(PALETTE))
    image.paste(Image.fromarray(grid.colours(canvas.x, canvas.y), mode='P'), (0, BAND))
    draw = ImageDraw.Draw(image)
    shown = path.t <= moment
    if np.count_nonzero(shown) >= 2:
        columns, rows = canvas.pixel(path.x[shown], path.y[shown])
        # About one point per pixel of path is enough for a 2 px line. (Measured along the
        # path: two poses 20 ms apart are much less than a pixel apart.)
        along = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(columns), np.diff(rows)))))
        keep = np.append(True, np.diff(np.floor(along)) > 0.0)
        keep[-1] = True
        draw.line(list(zip(columns[keep].tolist(), rows[keep].tolist())), fill=PATH, width=2,
                  joint='curve')
    if len(path.t):
        x = float(np.interp(moment, path.t, path.x))
        y = float(np.interp(moment, path.t, path.y))
        yaw = float(np.interp(moment, path.t, np.unwrap(path.yaw)))
        column, row = canvas.pixel(x, y)
        draw.ellipse((column - 6, row - 6, column + 6, row + 6), fill=FREE)   # a 2 px ring
        draw.ellipse((column - 4, row - 4, column + 4, row + 4), fill=ROBOT)
        draw.line((column, row, column + 10 * math.cos(yaw), row - 10 * math.sin(yaw)),
                  fill=ROBOT, width=2)
    label = (f'{rh.duration_text(moment - start)} of mapping, '
             f'{path.travelled(moment):.0f} m driven')
    draw.text((6, 4), label, fill=OCCUPIED, font=font)
    _legend(draw, canvas.width, 6 + draw.textlength(label, font=font) + 16, font)
    return image


def _legend(draw, width, left_limit, font):
    """Draw the key at the right of the label strip, as many entries as there is room for."""
    entries = (('path', PATH), ('robot', ROBOT), ('occupied', OCCUPIED), ('free', FREE),
               ('unknown', UNKNOWN))
    right = width - 6
    for text, colour in entries:
        size = draw.textlength(text, font=font) + 16
        if right - size < left_limit:
            break
        x = right - size
        if colour == PATH:
            draw.line((x, 10, x + 10, 10), fill=PATH, width=2)
        elif colour == ROBOT:
            draw.ellipse((x + 1, 6, x + 9, 14), fill=ROBOT)
        else:
            draw.rectangle((x + 1, 6, x + 9, 14), fill=colour, outline=INK_SECONDARY)
        draw.text((x + 13, 4), text, fill=INK_SECONDARY, font=font)
        right = x - 10


def encode(frames, frame_ms):
    """Return the GIF file's bytes: every frame for ``frame_ms``, the last for HOLD_MS."""
    buffer = io.BytesIO()
    durations = [int(round(frame_ms))] * (len(frames) - 1) + [HOLD_MS]
    frames[0].save(buffer, format='GIF', save_all=True, append_images=frames[1:],
                   duration=durations, loop=0)
    return buffer.getvalue()


def frames_in(data):
    """Return how many frames the GIF bytes hold (fewer than rendered where frames repeat)."""
    with Image.open(io.BytesIO(data)) as image:
        return image.n_frames


def fit_gif(render_frames, count, width, frame_ms, max_bytes):
    """
    Return (gif bytes, frames, width, height) for ``count`` moments, fitted under ``max_bytes``.

    ``render_frames(chosen, width)`` returns the frames of the moments with the indices
    ``chosen``, ``width`` px wide. The frames returned are those the file holds: Pillow keeps a
    frame identical to the one before only as more time for that one. Raises TooLarge if even
    MIN_FRAMES frames MIN_WIDTH pixels wide do not fit.
    """
    chosen = list(range(count))
    while True:
        frames = render_frames(chosen, width)
        data = encode(frames, frame_ms)
        if len(data) <= max_bytes:
            return data, frames_in(data), frames[0].width, frames[0].height
        if (len(chosen) + 1) // 2 >= MIN_FRAMES:
            # Every second frame, counted back from the last one so that it stays.
            kept = chosen[::-1][::2][::-1]
            frame_ms *= len(chosen) / len(kept)          # the GIF keeps playing as long
            chosen = kept
        elif width > MIN_WIDTH:
            width = max(MIN_WIDTH, int(width * 0.8))
        else:
            raise TooLarge(f'{len(data) / 1e6:.2f} MB with {len(chosen)} frames {width} px wide')


def make_gif(moments, maps, path, width, frame_ms, max_bytes):
    """
    Return (gif bytes, frames, width, height): the mapping time-lapse, fitted under ``max_bytes``.

    Raises TooLarge if even MIN_FRAMES frames MIN_WIDTH pixels wide do not fit.
    """
    extent = extent_of(maps, path)

    def render_frames(chosen, width):
        canvas = Canvas(extent, width)
        font = _font(12 if width >= 400 else 10)
        return [render(canvas, maps[i], path, moments[i], moments[0], font) for i in chosen]

    return fit_gif(render_frames, len(moments), width, frame_ms, max_bytes)


# ----------------------------------------------------------------------------- --nav


@dataclass(frozen=True, eq=False)
class NavRun:
    """What --nav draws, from a navigation bag. Times are seconds of sim time."""

    truth: object                # navigation_eval.Truth: ground truth, by header stamp
    speed: np.ndarray            # m/s per ground-truth pose (navigation_eval's 0.1 s window)
    plan_stamps: np.ndarray      # header stamps of Nav2's plans, in order
    plans: tuple                 # N x 2 map-frame points per plan
    goals: tuple                 # navigation_eval.GoalRun per goal, from the action status
    mux: tuple                   # (receive times, from teleop?) of twist_mux's output
    plan_topic: str

    def window(self):
        """Return the first and the last moment to draw: round the goals, else everything."""
        first, last = float(self.truth.t[0]), float(self.truth.t[-1])
        if self.goals:
            first = max(first, self.goals[0].start - LEAD)
            last = min(last, self.goals[-1].end + TAIL)
        return first, last

    def teleop_time(self):
        """Return how long, in s of sim time, teleop had priority (see who_drives)."""
        times, from_teleop = self.mux
        if not len(times):
            return 0.0
        gaps = np.minimum(np.diff(np.append(times, times[-1])), DRIVER_HOLD)
        return float(np.sum(gaps[from_teleop]))

    def who_drives(self, moment):
        """Return the label of who drives at ``moment`` (module docstring, item 5)."""
        times, from_teleop = self.mux
        newest = int(np.searchsorted(times, moment, side='right')) - 1
        if newest >= 0 and from_teleop[newest] and moment - times[newest] <= DRIVER_HOLD:
            return 'teleop has priority (twist_mux)'
        for number, goal in enumerate(self.goals, 1):
            if goal.start <= moment <= goal.end:
                return f'{self._goal_name(number)}: Nav2 drives' if len(self.goals) > 1 \
                    else 'Nav2 drives'
        ended = [(number, goal) for number, goal in enumerate(self.goals, 1) if goal.end < moment]
        if ended:
            number, goal = ended[-1]
            return f'{self._goal_name(number)} {goal.result.lower()}'
        return ''

    def _goal_name(self, number):
        """Return 'goal 5 of 20' for the 5th of 20 goals, and 'goal' for the only one."""
        return f'goal {number} of {len(self.goals)}' if len(self.goals) > 1 else 'goal'

    def plan_at(self, moment):
        """Return the newest plan (N x 2 points) of the goal running at ``moment``, or None."""
        since = -math.inf
        if self.goals:
            goal = navigation_eval.window_of(list(self.goals), moment)
            if goal is None:
                return None
            since = goal.start - PLAN_LEAD
        newest = int(np.searchsorted(self.plan_stamps, moment, side='right')) - 1
        if newest < 0 or self.plan_stamps[newest] < since:
            return None
        return self.plans[newest]


def read_navigation(bag, namespace):
    """Read a navigation bag into a NavRun; raise navigation_eval.BagError if it cannot be."""
    recording = navigation_eval.read_recording(navigation_eval.bag_path(bag), namespace)
    plan_topic = f'/{namespace.strip("/")}/plan'
    plans = []
    for _, message, _ in bags.read(bag, {plan_topic}):
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        plans.append((rh.stamp_to_seconds(message.header.stamp),
                      np.asarray(points, dtype=float).reshape(-1, 2)))
    plans.sort(key=lambda plan: plan[0])            # bag order -> stamp order
    # twist_mux's output (cmd_vel_mux) and where each message came from: teleop's stamps are
    # those on cmd_vel_teleop. A bag without the mux (before stage S5) has no teleop label.
    commands = recording.commands
    times, from_teleop = np.empty(0), np.empty(0, dtype=bool)
    if 'mux' in commands:
        mux = commands['mux']
        teleop = set(commands['teleop'].stamp_key) if 'teleop' in commands else set()
        times = mux.recv
        from_teleop = np.array([key in teleop for key in mux.stamp_key], dtype=bool)
    return NavRun(truth=recording.truth, speed=recording.truth.speed(),
                  plan_stamps=np.array([plan[0] for plan in plans], dtype=float),
                  plans=tuple(plan[1] for plan in plans),
                  goals=tuple(navigation_eval.goal_runs(recording, None)),
                  mux=(times, from_teleop), plan_topic=plan_topic)


def default_map():
    """Return the map navigation:=true runs on: warehouse_navigation's maps/warehouse.yaml."""
    return os.path.join(get_package_share_directory('warehouse_navigation'), 'maps',
                        'warehouse.yaml')


class NavFrames:
    """
    The frames of --nav at one width.

    The trail is painted into one image as the moments advance, each ground-truth pose once,
    so the moments must come in time order. A frame is a copy of that image with the plan, the
    robot and the label strip drawn on top, and the key pasted below. ``layout`` (a
    warehouse_layout Layout) gives the zones; None draws none.
    """

    def __init__(self, run, grid, robot, extent, width, layout=None):
        self.run = run
        self.grid = grid
        self.keepouts = layout.keepouts if layout is not None else ()
        self.speed_zones = layout.speed_zones if layout is not None else ()
        self.font = _font(12 if width >= 400 else 10)
        self.key = self.key_strip(width)
        self.canvas = Canvas(extent, width, bottom=self.key.height)
        half_length, half_width = robot.half_length, robot.half_width
        # The outline's corners in the robot's frame (x forward, y left), robot.yaml's rectangle
        # centred on base_footprint, which ground truth follows.
        self.outline = np.array([(half_length, half_width), (-half_length, half_width),
                                 (-half_length, -half_width), (half_length, -half_width)])
        self.half_length = half_length
        truth = run.truth
        self.colours = np.array(NAV_SPEEDS)[np.digitize(run.speed, SPEED_EDGES, right=True)]
        steps = np.concatenate(([0.0], np.hypot(np.diff(truth.x), np.diff(truth.y))))
        self.travelled = np.cumsum(steps)
        self.start = run.window()[0]
        self.trail = self.background()
        self.next_pose = 0               # the first ground-truth pose not painted yet
        self.last_painted = None         # (x, y, yaw, colour) of the newest footprint

    def background(self):
        """Return the picture without the robot: the map, then the zones (module docstring)."""
        canvas = self.canvas
        image = Image.new('P', (canvas.width, canvas.height), FREE)
        image.putpalette(_palette_values(NAV_PALETTE))
        cells = self.grid.colours(canvas.x, canvas.y)
        # The tint covers the floor in a zone, free or unknown; walls and racks keep their grey.
        floor = cells != OCCUPIED
        layers = ((self.speed_zones, NAV_SPEED_FILL, NAV_SPEED_EDGE),
                  (self.keepouts, NAV_KEEPOUT_FILL, NAV_KEEPOUT_EDGE))
        for kind, fill, _ in layers:
            for zone in kind:
                cells[floor & zones.inside_polygon(canvas.x, canvas.y, zone.polygon)] = fill
        image.paste(Image.fromarray(cells, mode='P'), (0, BAND))
        draw = ImageDraw.Draw(image)
        for kind, _, edge in layers:
            for zone in kind:
                columns, rows = canvas.pixel([x for x, _ in zone.polygon],
                                             [y for _, y in zone.polygon])
                corners = list(zip(columns.tolist(), rows.tolist()))
                draw.line(corners + corners[:1], fill=edge, width=ZONE_EDGE)
        return image

    def key_strip(self, width):
        """
        Return the key below the map: the speed colours, the plan, the goal, the robot and,
        with zones, the keep-out and speed zones. Entries that do not fit go on a new row.
        """
        font = self.font
        probe = ImageDraw.Draw(Image.new('P', (1, 1)))

        def length(text):
            return probe.textlength(text, font=font)

        def label(text, lead, mark):
            """An entry: ``mark`` drawn in the first ``lead`` px, then the text."""
            def paint(draw, x, top):
                if mark is not None:
                    mark(draw, x, top)
                draw.text((x + lead, top + 4), text, fill=NAV_INK_SECONDARY, font=font)
            return lead + length(text), paint

        def box(fill=None, outline=None):
            return lambda draw, x, top: draw.rectangle((x, top + 5, x + 11, top + 14),
                                                       fill=fill, outline=outline)
        # (entry, gap after it): the speed colours, then the plan, the goal and the robot, then
        # the zones.
        ranges = (['0-0.1'] + [f'{low:g}-{high:g}' for low, high
                               in zip(SPEED_EDGES, SPEED_EDGES[1:])] + [f'{SPEED_EDGES[-1]:g}+'])
        entries = [(label('speed m/s', 0, None), 8)]
        entries += [(label(text, 15, box(fill=colour)), 10)
                    for text, colour in zip(ranges, NAV_SPEEDS)]
        entries[-1] = (entries[-1][0], 18)
        entries += [
            (label('plan', 18, lambda draw, x, top: draw.line((x, top + 10, x + 14, top + 10),
                                                              fill=NAV_PLAN, width=2)), 12),
            (label('goal', 12, lambda draw, x, top: draw.ellipse((x, top + 6, x + 8, top + 14),
                                                                 fill=NAV_PLAN)), 12),
            (label('robot', 15, lambda draw, x, top: draw.rectangle(
                (x, top + 6, x + 11, top + 14), outline=NAV_INK)), 18)]
        if self.keepouts:
            entries.append((label('keep-out', 15, box(NAV_KEEPOUT_FILL, NAV_KEEPOUT_EDGE)), 12))
        if self.speed_zones:
            caps = sorted({zone.limit for zone in self.speed_zones})
            entries.append((label(f'speed zone ({" or ".join(f"{cap:g}" for cap in caps)} '
                                  'm/s)', 15, box(NAV_SPEED_FILL, NAV_SPEED_EDGE)), 12))
        placed, x, row = [], 6, 0
        for (size, paint), gap in entries:
            if x > 6 and x + size > width - 6:
                x, row = 6, row + 1
            placed.append((paint, x, row * BAND))
            x += size + gap
        image = Image.new('P', (width, (row + 1) * BAND), FREE)
        image.putpalette(_palette_values(NAV_PALETTE))
        draw = ImageDraw.Draw(image)
        for paint, x, top in placed:
            paint(draw, x, top)
        return image

    def footprint(self, x, y, yaw):
        """Return the outline's corners at a map-frame pose, as pixel positions."""
        cos, sin = math.cos(yaw), math.sin(yaw)
        corners_x = x + cos * self.outline[:, 0] - sin * self.outline[:, 1]
        corners_y = y + sin * self.outline[:, 0] + cos * self.outline[:, 1]
        columns, rows = self.canvas.pixel(corners_x, corners_y)
        return list(zip(columns.tolist(), rows.tolist()))

    def paint_trail(self, moment):
        """Paint the footprints of the poses up to ``moment`` that are not painted yet."""
        truth = self.run.truth
        end = int(np.searchsorted(truth.t, moment, side='right'))
        draw = ImageDraw.Draw(self.trail)
        pixel = 1.0 / self.canvas.scale             # m
        for i in range(self.next_pose, end):
            x, y, yaw, colour = truth.x[i], truth.y[i], truth.yaw[i], int(self.colours[i])
            last = self.last_painted
            # Ground truth comes at 50 Hz, many poses per pixel: a new footprint once the robot
            # has moved a pixel or turned TRAIL_TURN, or its speed has changed colour.
            if (last is not None and colour == last[3]
                    and math.hypot(x - last[0], y - last[1]) < pixel
                    and abs(rh.wrap_angle(yaw - last[2])) < TRAIL_TURN):
                continue
            draw.polygon(self.footprint(x, y, yaw), fill=colour)
            self.last_painted = (x, y, yaw, colour)
        self.next_pose = max(self.next_pose, end)

    def frame(self, moment):
        """Return the frame of ``moment`` (later than the frame before)."""
        self.paint_trail(moment)
        image = self.trail.copy()
        draw = ImageDraw.Draw(image)
        plan = self.run.plan_at(moment)
        if plan is not None and len(plan):
            columns, rows = self.canvas.pixel(plan[:, 0], plan[:, 1])
            if len(plan) >= 2:
                draw.line(list(zip(columns.tolist(), rows.tolist())), fill=NAV_PLAN, width=2,
                          joint='curve')
            column, row = columns[-1], rows[-1]
            draw.ellipse((column - 6, row - 6, column + 6, row + 6), fill=FREE)  # a 2 px ring
            draw.ellipse((column - 4, row - 4, column + 4, row + 4), fill=NAV_PLAN)
        x, y, yaw = (float(value) for value in self.run.truth.at(moment))
        corners = self.footprint(x, y, yaw)
        draw.line(corners + corners[:1], fill=FREE, width=3)           # a ring round the ink
        draw.line(corners + corners[:1], fill=NAV_INK, width=1)
        centre = self.canvas.pixel(x, y)
        front = self.canvas.pixel(x + self.half_length * math.cos(yaw),
                                  y + self.half_length * math.sin(yaw))
        draw.line((centre[0], centre[1], front[0], front[1]), fill=NAV_INK, width=1)
        truth = self.run.truth
        speed = float(np.interp(moment, truth.t, self.run.speed))
        driven = float(np.interp(moment, truth.t, self.travelled)
                       - np.interp(self.start, truth.t, self.travelled))
        label = f'{rh.duration_text(moment - self.start)}, {driven:.0f} m driven, {speed:.2f} m/s'
        draw.text((6, 4), label, fill=NAV_INK, font=self.font)
        state = self.run.who_drives(moment)
        if state:
            draw.text((self.canvas.width - 6 - draw.textlength(state, font=self.font), 4), state,
                      fill=NAV_INK, font=self.font)
        image.paste(self.key, (0, self.canvas.height - self.key.height))
        return image


def nav_extent(grid, run):
    """Return (x_min, y_min, x_max, y_max) covering the map, the path and the plans."""
    points = [grid.corners(), np.column_stack((run.truth.x, run.truth.y))]
    points += [plan for plan in run.plans if len(plan)]
    points = np.concatenate(points)
    low, high = points.min(axis=0) - MARGIN, points.max(axis=0) + MARGIN
    return low[0], low[1], high[0], high[1]


def make_nav_gif(run, grid, robot, moments, width, frame_ms, max_bytes, layout=None):
    """
    Return (gif bytes, frames, width, height): the navigation run, fitted under ``max_bytes``.

    ``layout`` gives the zones to draw (None: none). Raises TooLarge if even MIN_FRAMES frames
    MIN_WIDTH pixels wide do not fit.
    """
    extent = nav_extent(grid, run)

    def render_frames(chosen, width):
        frames = NavFrames(run, grid, robot, extent, width, layout)
        return [frames.frame(moments[i]) for i in chosen]

    return fit_gif(render_frames, len(moments), width, frame_ms, max_bytes)


# ----------------------------------------------------------------------------- the command


def main(argv=None):
    """Run the map_timelapse command; return its exit code."""
    parser = argparse.ArgumentParser(
        prog='map_timelapse',
        description='Make a time-lapse GIF from a recorded bag: a map being built (the map '
                    'snapshots, the ground-truth path and the robot), or with --nav a '
                    "navigation run (the saved map, the robot's footprint trail coloured by "
                    "speed, Nav2's plan and who drives).")
    parser.add_argument('bag',
                        help='the bag: a folder made by ros2 bag record, or one .mcap file')
    parser.add_argument('out', help='the GIF file to write')
    parser.add_argument('--nav', action='store_true',
                        help='a navigation run (a bag of nav_benchmark or safety_scenarios), '
                             'not a mapping run')
    parser.add_argument('--namespace', default='robot1',
                        help='the robot whose ground truth to draw (default %(default)s)')
    parser.add_argument('--map-topic', help='mapping: the map topic (default /map)')
    parser.add_argument('--map', metavar='MAP.yaml',
                        help="--nav: the saved map to draw (default warehouse_navigation's "
                             'maps/warehouse.yaml, the map navigation:=true uses)')
    parser.add_argument('--no-zones', action='store_true',
                        help="--nav: leave out the layout's keep-out and speed zones (for a run "
                             'from before stage S6b, when Nav2 had none)')
    parser.add_argument('--frames', type=int,
                        help=f'number of frames, at most (default {MAPPING_FRAMES}, with --nav '
                             f'{NAV_FRAMES})')
    parser.add_argument('--width', type=int, default=640,
                        help='width of the GIF in pixels, at most (default %(default)s)')
    parser.add_argument('--frame-ms', type=float, default=100.0,
                        help='how long each frame is shown, in ms (default %(default)s)')
    parser.add_argument('--max-mb', type=float, default=3.0,
                        help='largest file size in MB (default %(default)s)')
    args = parser.parse_args(argv)
    frames = args.frames if args.frames is not None else (
        NAV_FRAMES if args.nav else MAPPING_FRAMES)
    if frames < 1 or args.width < MIN_WIDTH or args.frame_ms <= 0.0 or args.max_mb <= 0.0:
        parser.error(f'--frames must be at least 1, --width at least {MIN_WIDTH}, --frame-ms and '
                     '--max-mb above 0')
    if args.nav and args.map_topic:
        parser.error('--map-topic is for a mapping bag; with --nav, --map names the saved map')
    if args.map and not args.nav:
        parser.error('--map is for --nav; a mapping bag holds its own maps (--map-topic)')
    if args.no_zones and not args.nav:
        parser.error('--no-zones is for --nav; a mapping time-lapse draws no zones')

    if args.nav:
        made = _navigation_gif(args, frames)
    else:
        made = _mapping_gif(args, frames)
    if isinstance(made, int):
        return made
    data, count, width, height = made
    try:
        with open(args.out, 'wb') as stream:
            stream.write(data)
    except OSError as error:
        print(f'error: cannot write {args.out}: {error.strerror}', file=sys.stderr)
        return 2
    print(f'wrote {args.out}: {count} frames of {width} x {height} px, '
          f'{len(data) / 1e6:.2f} MB')
    return 0


def _mapping_gif(args, frames):
    """Return the mapping GIF's (bytes, frames, width, height), or an exit code."""
    map_topic = args.map_topic or '/map'
    truth_topic = f'/{args.namespace.strip("/")}/ground_truth/odom'
    try:
        moments, maps, path = read_mapping(args.bag, map_topic, truth_topic, frames)
    except (OSError, RuntimeError, ValueError) as error:   # BagError is a ValueError
        print(f'error: {error}', file=sys.stderr)
        return 2
    print(f'{args.bag}: {len(moments)} frames from {map_topic}, '
          f'{rh.duration_text(moments[-1] - moments[0])} of mapping; {len(path.t)} ground-truth '
          f'poses on {truth_topic}' + ('' if len(path.t) else ' (no path drawn)'))
    try:
        return make_gif(moments, maps, path, args.width, args.frame_ms, args.max_mb * 1e6)
    except TooLarge as error:
        print(f'error: the GIF does not fit in {args.max_mb:g} MB: {error}', file=sys.stderr)
        return 1


def _navigation_gif(args, frames):
    """Return the navigation GIF's (bytes, frames, width, height), or an exit code."""
    try:
        map_path = args.map or default_map()
        grid = GridMap.from_file(map_path)
        robot = robot_config.load()
        # The installed layout.yaml: the zones' true polygons, the generated ones included.
        layout = None if args.no_zones else model.load(robot=robot)
        run = read_navigation(args.bag, args.namespace)
    except (OSError, RuntimeError, ValueError, LookupError) as error:
        # navigation_eval.BagError, occupancy.MapError and the layout's errors are ValueErrors;
        # a missing package share is a LookupError.
        print(f'error: {error}', file=sys.stderr)
        return 2
    first, last = run.window()
    moments = np.linspace(first, last, frames) if frames > 1 and last > first else \
        np.array([last])
    teleop = run.teleop_time()
    print(f'{args.bag}: {len(moments)} frames over {rh.duration_text(last - first)} of sim '
          f'time, {len(run.goals)} goal{"s" if len(run.goals) != 1 else ""} '
          f'(navigate_to_pose status), {len(run.truth.t)} ground-truth poses, '
          f'{len(run.plans)} plans on {run.plan_topic}'
          + ('' if run.plans else ' (no plan drawn)')
          + (f', teleop had priority for {teleop:.1f} s' if teleop else '')
          + f'; map {map_path}'
          + ('; no zones' if layout is None else
             f'; zones: {len(layout.keepouts)} keep-out, {len(layout.speed_zones)} speed'))
    try:
        return make_nav_gif(run, grid, robot, moments, args.width, args.frame_ms,
                            args.max_mb * 1e6, layout)
    except TooLarge as error:
        print(f'error: the GIF does not fit in {args.max_mb:g} MB: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
