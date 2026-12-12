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
Drive the robot into safety situations in Gazebo, and judge each from its own bag (plan §3.4).

Usage::

    ros2 run warehouse_system_tests safety_scenarios mux_override [--goal LOCATION]
        [--out DIR] [--namespace robot1]
    ros2 run warehouse_system_tests safety_scenarios coverage [--bearing DEG ...]
        [--height low|tall] [--empty] [--hold SECONDS] [--world warehouse]
    ros2 run warehouse_system_tests safety_scenarios turn_in_place [--bearing DEG ...]
        [--height low|tall] [--hold SECONDS] [--world warehouse]
    ros2 run warehouse_system_tests safety_scenarios stopping [--speed M_S ...]
        [--height low|tall] [--runs N] [--hold SECONDS] [--world warehouse]
    ros2 run warehouse_system_tests safety_scenarios dropped_box [--speed 1.0|0.5]
        [--height low|tall] [--appear inside|beyond] [--runs N] [--world warehouse]
    ros2 run warehouse_system_tests safety_scenarios --all [--runs N] [--out DIR]
    ros2 run warehouse_system_tests safety_scenarios --list

A test tool for the simulation, like nav_benchmark: it reads Gazebo's ground truth, so it is
never part of the robot stack (plan P2-D11, P3-D21). Each case records its own bag
(``ros2 bag record --use-sim-time`` into DIR/<case>; coverage and turn_in_place one per
placement, in that folder), runs, stops the recorder and is judged from the bag, with a [PASS]
or [FAIL] line per limit; the run ends with one line per case (a summary table when it ran more
than one), and DIR/results.json keeps the numbers. CASES holds the cases: mux_override (stage
S5), coverage (S7), turn_in_place (S8a), stopping and dropped_box (S8b). Test bodies are made,
moved and removed in Gazebo through gz_world.py, so the tool must run with the simulation's
GZ_PARTITION as well as its ROS_DOMAIN_ID.

**--all** (stage S9) runs every case on one launch, in ALL_ORDER: coverage, turn_in_place,
stopping, dropped_box, then mux_override. The first four need the robot standing on open floor
(``x:=16 y:=6 yaw:=0``), and mux_override drives it away to its goal, so it comes last. Whenever
a run has more than one case and Nav2, each case after the first starts where the robot stood
when the run began: Nav2 drives it back there first (stopping and dropped_box end there anyway).
The other options apply to the cases as usual (``--all --runs 2`` gives dropped_box two runs
too). The run ends with a summary table, one row per case: its stage, its checks, its parts
(placements or cases), the verdict and the numbers that decide it.

**mux_override** (stage S5): teleop overrides Nav2 through twist_mux, then hands back. With
``sim.launch.py world:=warehouse navigation:=true`` running and the robot standing:

1. It sends a NavigateToPose goal to a named location of the location registry (default
   pick_4_07, the plan's demo goal: a long drive from the spawn, mostly across open floor).
2. Once ground truth shows the robot driving at TRIGGER_SPEED or faster, it publishes zero
   commands on cmd_vel_teleop at 20 Hz for 2 s, stamped in sim time, as the teleop window does
   while Space is held. twist_mux gives them priority over Nav2's commands and the collision
   monitor passes them to the base, so the robot brakes. The tool publishes on cmd_vel_teleop
   itself, so the teleop window's speed caps play no part (plan S5).
3. It waits for the goal's result: the override is shorter than the progress checker's 10 s,
   so Nav2 drives on to the goal.

Pass (plan S5): ground truth below 0.05 m/s within 0.8 s of the first zero command; Nav2's
commands reach the base (cmd_vel) again at most 0.7 s after the last one; the goal succeeds.
Nav2's commands are told from teleop's by their stamps: twist_mux and the collision monitor pass
the stamp on unchanged, and the velocity smoother stamps each command with its own time.

**coverage** (stage S7): does a post next to the standing robot show in the scans? With the
simulation running and the robot standing on open floor (plan: ``x:=16 y:=6 yaw:=0``; Nav2 may
run, but this case does not need it):

1. A post 0.07 m thick stands with its nearest point 0.02 m outside the outline, at each of 8
   bearings round the robot (0, 45, ... 315 degrees, counter-clockwise from straight ahead),
   first 1.0 m tall, then 0.20 m: 16 placements. One post per height is created, moved from
   bearing to bearing and removed (gz_world.py); after each step Gazebo's model list is read.
2. Each placement records about 4 s of the three scans and ground truth into its own bag.
3. Each scan is turned into points round the robot with the lidar's place in robot.yaml, and
   only readings between range_min and range_max count, as in the collision monitor.

Pass (plan section 3.4): at every placement, at least 8 points (twice the collision monitor's
min_points) of the post inside the 0.48 m circle (the corner radius plus the rotation margin)
in every scan of one lidar; and Gazebo's model list back to the world's own at the end. Why a
0.20 m post: it is below the puck's plane (0.34 m) and above the corner lidars' (0.17 m), so
only the corner lidars can see it.

``--empty`` puts no post: the robot stands for 10 s and each lidar must show no point within
the outline + 0.01 m (no self-hits: unloaded, nothing of the robot is in any scan, so the robot
needs no scan filter). ``--bearing`` and ``--height`` choose placements, and ``--hold`` keeps each
post standing after its recording, to look at it in RViz.

**turn_in_place** (stage S8a): does the collision monitor stop a turn in place next to a post?
With ``sim.launch.py world:=warehouse navigation:=true x:=16 y:=6 yaw:=0`` running and the robot
standing (the monitor is part of Nav2), at coverage's 16 placements, one after the other:

1. The previous placement's post is removed, and the placement's own bag starts
   (DIR/turn_in_place/<bearing>_<height>).
2. One zero command on cmd_vel_teleop: the monitor's state goes back to DO_NOTHING. The monitor
   publishes its state only when the acting polygon's name changes, so without this reset two
   placements in a row would show one STOP between them.
3. The post appears. Once the newest scans show it, the tool commands ω +1.0 rad/s for 2 s and
   then -1.0 rad/s for 2 s on cmd_vel_teleop, at 20 Hz in sim time. twist_mux passes them on
   (cmd_vel_mux); the monitor picks the rotate field, finds the post's points in it and stops
   the robot.

Pass, from each bag (plan S8a): cmd_vel_mux carries every turn command (same stamp, same ω)
while cmd_vel stays zero or silent (after 1 s of STOP the monitor publishes nothing:
stop_pub_timeout); exactly one collision_monitor_state message, STOP 'velocity_fields', and no
STOP for 'invalid source' (a late scan); ground-truth yaw changes by at most 1 degree; the
outline at the ground-truth pose stays clear of the post. Why the bag and not the state topic
alone: a STOP shows only as a change, and a STOP for a late scan differs only in its name.
Before the first placement the tool checks that no point of the newest scans lies within the
0.48 m circle, and afterwards it removes the post and sends one more zero command, so the
monitor is left at DO_NOTHING. ``--hold`` keeps each post standing after its recording.

**stopping** (stage S8b): does the collision monitor stop a robot that drives straight at a box,
in time and short of it? With ``sim.launch.py world:=warehouse navigation:=true x:=16 y:=6
yaw:=0`` running and the robot standing on open floor:

1. Two boxes, 0.40 x 0.40 m, are made under the floor: one 1.70 m tall (a person) and one
   0.20 m tall (below the puck's plane, so only the corner lidars see it). Like the posts they
   have no collision: the lidars see them, physics does not.
2. Each case starts where the robot stood at the start: Nav2 drives it back there. The box goes
   straight ahead (behind, for reverse), as far as the run-up needs: the field's reach past the
   outline, plus v^2 / (2 x 0.8 m/s^2, the base's acceleration), plus 1 s at the speed, plus
   0.1 m. The floor the drive crosses must be clear in the newest scans.
3. One zero command resets the monitor's state, as in turn_in_place. Then the tool commands the
   speed on cmd_vel_teleop at 20 Hz in sim time, until the robot has stood for 0.5 s, then
   zeros for 0.5 s. A robot the monitor did not stop would drive through the box, so the tool
   sends zeros at once if the outline at the ground-truth pose reaches it.
4. Four speeds, each the top of its band: 0.3 m/s (slow), 0.5 (aisle), 1.0 (fast) and -0.3
   (reverse); two boxes; two runs: 16 cases, each with its own bag
   (DIR/stopping/<forward|reverse>_<speed>_<height>_<run>).

Pass, from each bag (plan S8b), with ground truth as the judge:

- at most 0.25 s of sim time from the box entering the active field to the first zero on
  cmd_vel. The active field is the polygon of the band of the newest command on cmd_vel_mux,
  because the monitor picks its field by its input command. The moment of entry is the first
  at which the box overlaps that polygon at the ground-truth pose, narrowed down to 0.1 ms
  between two poses;
- the zero is the monitor's: a STOP 'velocity_fields' state message comes with it, its input
  (the command on cmd_vel_mux with the same stamp) is not zero, and no STOP names
  'invalid source';
- no contact: the outline stays clear of the box at every pose;
- a gap of at least 0.02 m from the outline to the box once the robot stands.

The reaction has two parts, both reported: the wait for the monitor's next input command
(0-50 ms at 20 Hz) and the monitor's own delay, from a command on cmd_vel_mux to the command
with the same stamp on cmd_vel (it waits for the newest transform: 10-40 ms). A static box needs
no new scan: the monitor moves the points of each newest scan to where the robot is now
(base_shift_correction), so the box enters the field as the robot drives.

**dropped_box** (stage S8b): during a Nav2 goal a box appears in the robot's way, as a carton
that falls from a shelf or a person who steps out. With the same launch:

1. Two places (DROP_PLACES): the open floor, east along y 6.0 from x 13.2 to 20.4, where Nav2
   drives 1.0 m/s in the fast band; and aisle 4, north along x 10.9 from y 2.0 to pick_4_05,
   where the speed zone holds it at 0.5 m/s, the top of the aisle band. Nav2 drives the robot
   to the place's start, then the tool sends the goal.
2. Once the robot drives straight (|ω| at most 0.1 rad/s, heading within 0.15 rad of the
   goal's) at 95 % of the place's speed or more, in the place's band and window, the box
   appears with its near face 0.02 m inside the active field's front edge, or 1.0 m beyond it.
   The robot's pose for this is the newest ground truth moved on to the current sim time, plus
   2 ms: Gazebo moves the box at its next step.
3. The tool watches for 5 s (inside) or 15 s (beyond), or until the goal ends or the outline
   reaches the box, and then cancels the goal if it still runs.

Pass (plan S8b): inside, the same four checks as stopping, with the reaction counted from the
moment the box appeared: it is in the field at once, so the reaction also holds the wait for a
scan that shows it (up to one lidar period, reported as "seen"). Beyond: no contact only, as
Nav2 may replan round the box or the monitor may stop the robot. In both, the bag must show the
box where it was meant to be, within 0.03 m of the planned depth.

**Clocks.** The node runs on sim time, because its commands must carry the base's clock (plan
R1); like drive_route it pays for every /clock message, about 0.3 of a core. Waits for ROS
(answers, the recorder) are in wall-clock seconds, the goal's timeout in sim time. A Gazebo
call blocks the node, which meanwhile handles no /clock, so the cases spin it for 0.1 s after
each call (catch_up()) before they stamp a command or start a wait in sim time.

**Ctrl-C** (or SIGTERM): the first stops the case where it is: the goal is cancelled, the
recorder stopped, and the tool exits with 130; a second one leaves at once, but the recorder is
still stopped, so the bag stays readable.

Exit codes: 0 every case passes; 1 a case fails or cannot run (Nav2 not ready, the recorder did
not start, the robot never drove fast enough, Gazebo did not answer, the monitor did not go back
to DO_NOTHING, the floor a drive needs is not clear, Nav2 did not bring the robot back to the
start); 2 a usage error; 130 Ctrl-C.
"""

import argparse
from dataclasses import dataclass
from dataclasses import field
import datetime
import json
import math
import os
import shutil
import sys
import time

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from warehouse_description import robot_config
from warehouse_description import safety_fields
from warehouse_system_tests import bags
from warehouse_system_tests import gz_world
from warehouse_system_tests import navigation_eval
from warehouse_system_tests import ros_helpers as rh
from warehouse_system_tests.nav_benchmark import AMCL_POSE_QOS
from warehouse_system_tests.nav_benchmark import Child
from warehouse_system_tests.nav_benchmark import CtrlC
from warehouse_system_tests.nav_benchmark import describe_error
from warehouse_system_tests.nav_benchmark import goal_timeout
from warehouse_system_tests.nav_benchmark import STATUS_NAMES
from warehouse_system_tests.navigation_eval import point_in
from warehouse_system_tests.navigation_eval import to_robot
from warehouse_system_tests.navigation_eval import to_world
from warehouse_system_tests.route_driver import registry_path
import yaml

SCHEMA_VERSION = 1               # of results.json

# Commands: like the teleop window, twist_mux's teleop input, 20 Hz, the command velocity QoS of
# the ROS 2 engineering skill (reliable, volatile, keep last 1).
TELEOP_TOPIC = 'cmd_vel_teleop'
COMMAND_RATE = 20.0              # Hz
COMMAND_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
MUX_NODE = 'twist_mux'           # subscribes to cmd_vel_teleop (warehouse_bringup)

# mux_override (plan S5).
DEFAULT_GOAL = 'pick_4_07'       # the plan's demo goal (stage S5's See it, Phase 3a's GIF)
# m/s by ground truth: the override starts once the robot drives this fast, near Nav2's top
# speed of 1.0 m/s (velocity smoother), so the case tests the longest stop.
TRIGGER_SPEED = 0.95
TRIGGER_WAIT = 60.0              # s of sim time after the goal starts, for that speed
OVERRIDE_TIME = 2.0              # s of zero commands: well under the progress checker's 10 s
STOP_SPEED = 0.05                # m/s: below this the robot stands (plan S5)
STOP_LIMIT = 0.8                 # s from the first zero command until the robot stands
HANDBACK_LIMIT = 0.7             # s from the last zero command until Nav2 reaches the base
# What the case records (relative to the namespace), plus /rosout. Nav2's plan is not judged:
# it lets map_timelapse --nav draw the run (the Phase 3a GIF is this case).
MUX_TOPICS = ('ground_truth/odom', 'cmd_vel', 'cmd_vel_mux', 'cmd_vel_smoothed', TELEOP_TOPIC,
              'collision_monitor_state', 'navigate_to_pose/_action/status', 'plan')

# coverage (plan S7, section 3.4).
POST_RADIUS = 0.035              # m: a 0.07 m post. Between the outline and the 0.40 m corner
#                                  circle there is only 0.061 m at the diagonals.
POST_CLEARANCE = 0.02            # m from the outline to the post's nearest point
POST_HEIGHTS = {'tall': 1.0, 'low': 0.20}   # m; the low one: under the puck's plane only
BEARINGS = tuple(range(0, 360, 45))         # degrees, counter-clockwise from straight ahead
MIN_POINTS = 8                   # twice the collision monitor's min_points (4)
POST_NEAR = 0.10                 # m from the post's centre: a point there is the post's
SELF_HIT_MARGIN = 0.01           # m round the outline: a point within it is the robot's own
STAND_SPEED = 0.01               # m/s by ground truth: the robot stands
STAND_RATE = 0.01                # rad/s by ground truth: and does not turn
SETTLE_TIME = 0.5                # s of sim time after a post appears or moves, before recording
RECORD_TIME = 1.0                # s of sim time recorded per placement, after the recorder starts
EMPTY_TIME = 10.0                # s of sim time recorded by --empty (plan S7)
TRUTH_TOPIC = 'ground_truth/odom'

# turn_in_place (plan S8a, section 3.4): coverage's placements, and the robot told to turn.
TURN_RATE = 1.0                  # rad/s on cmd_vel_teleop: counter-clockwise, then back
TURN_TIME = 2.0                  # s of commands each way, at COMMAND_RATE
TURN_END = 0.5                   # s of sim time recorded after the last turn command
YAW_LIMIT = 1.0                  # degrees: the most ground truth may turn (plan S8a)
RESET_WAIT = 2.0                 # s of sim time: for the monitor's answer to the reset's zero
POST_WAIT = 5.0                  # s (wall clock): for the post to show in the newest scans
MONITOR_NODE = 'collision_monitor'
STATE_TOPIC = 'collision_monitor_state'
FIELDS_POLYGON = 'velocity_fields'   # the polygon a STOP of the fields names (nav2_params.yaml)
FIELD_TOPIC = 'velocity_fields'      # where the monitor publishes the active field (visualize)
INVALID_SOURCE = 'invalid source'    # the polygon name of a STOP for a late scan
# The monitor publishes its state reliable, volatile, keep last 1 (collision_monitor_node.cpp
# 80-81); this keeps a few more, so no message waits while the tool is busy.
STATE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)

# stopping and dropped_box (plan S8b, section 3.4): a box in the robot's way.
BOX_SIZE = 0.40                  # m: the box is square in plan view
BOX_HEIGHTS = {'tall': 1.70, 'low': 0.20}   # m: a pedestrian, and a low box under the puck's
#                                  plane that only the corner lidars see
# Where a box waits between cases: under the floor, out of every scan. Moving it into place is
# one set_pose, which Gazebo carries out at its next step, so the moment it appears is the
# moment it is asked for.
BOX_PARKED = (0.0, 0.0, -10.0)
BOX_NEAR = 0.05                  # m from the box's outline: a scan point there is the box's
REACTION_LIMIT = 0.25            # s: the box in the active field to the first zero on cmd_vel
GAP_LIMIT = 0.02                 # m from the outline to the box once the robot stands (plan S8b)
STOP_SPEEDS = (0.3, 0.5, 1.0, -0.3)   # m/s: the top speeds of slow, aisle, fast and reverse
STOP_RUNS = 2                    # runs of each stopping case (plan S8b)
STEADY_TIME = 1.0                # s at the commanded speed before the box reaches the field
RUN_UP_MARGIN = 0.10             # m of run-up on top
CORRIDOR_MARGIN = 0.30           # m: the floor checked beyond the box and beside the field
MOVING_SHARE = 0.5               # of the commanded speed: from here on the robot is driving
STAND_HOLD = 0.5                 # s of sim time standing before a drive ends
ZERO_TIME = 0.5                  # s of zero commands after a drive, as after a key release
DRIVE_SLACK = 3.0                # s of sim time a drive may take beyond its run-up
END_TIME = 0.5                   # s of sim time recorded after a case's last command
STAND_WAIT = 10.0                # s of sim time for the robot to stand after a goal
HOME_TOLERANCE = 0.15            # m and rad: this near the start pose, no goal is sent there
ENTRY_RESOLUTION = 1e-4          # s: how exactly the moment of field entry is worked out
# dropped_box: where the box appears, and when.
DROP_INSIDE = 0.02               # m: the box's near face this far inside the field (plan S8b)
DROP_BEYOND = 1.0                # m: or this far beyond the field's front edge
DROP_WHERE = ('inside', 'beyond')
DEPTH_TOLERANCE = 0.03           # m: how far the box may land from where it was meant to
TRIGGER_SHARE = 0.95             # of the place's speed, by ground truth (as mux_override)
STRAIGHT_RATE = 0.1              # rad/s: the most the command may turn when the box appears
STRAIGHT_HEADING = 0.15          # rad: the most the heading may differ from the drive's
DROP_LEAD = 0.002                # s from the request to the box standing: a step or two
WATCH_TIME = {'inside': 5.0, 'beyond': 15.0}   # s of sim time watched after the box appears


@dataclass(frozen=True)
class DropPlace:
    """
    Where dropped_box drives: Nav2 takes the robot from ``start`` to ``goal`` at ``speed``.

    The box appears while the robot's centre is inside ``window`` (x0, x1, y0, y1 in the map
    frame), driving straight towards the goal. ``goal`` is (x, y, yaw) or a location's name.
    """

    name: str
    speed: float      # m/s: what Nav2 drives there, the top speed or the zone's cap
    start: tuple
    goal: object
    window: tuple
    text: str


# The two places of plan section 3.4 (layout.yaml): the open floor east of the racks, where Nav2
# drives its top speed of 1.0 m/s, and aisle 4's south block, where the speed zone caps it at
# 0.5 m/s. Each window ends early enough that a box 1.0 m beyond the field still stands on the
# same open stretch, before the goal.
DROP_PLACES = {
    1.0: DropPlace('open_floor', 1.0, (13.2, 6.0, 0.0), (20.4, 6.0, 0.0),
                   (14.5, 16.5, 5.6, 6.4),
                   'the open floor, east along y 6.0 from x 13.2 to 20.4'),
    0.5: DropPlace('aisle', 0.5, (10.9, 2.0, math.pi / 2.0), 'pick_4_05',
                   (10.6, 11.2, 4.0, 5.2),
                   'aisle 4, north along x 10.9 from y 2.0 to pick_4_05'),
}

# Waiting, in wall-clock seconds.
READY_WAIT = 60.0                # for Nav2, AMCL, twist_mux and the monitor
ANSWER_WAIT = 5.0                # for one service, action server or answer
RECORDER_WAIT = 30.0             # for the recorder's bag folder and subscriptions
# After the recorder has subscribed: DDS matches the publisher's end a moment later (drive_route's
# wait_for_receiver explains it). The robot stands meanwhile.
DISCOVERY_SETTLE = 3.0
CLOCK_TIMEOUT = 10.0             # no new ground truth for this long: the simulation stopped
CANCEL_WAIT = 10.0               # for a cancelled goal to end
END_SETTLE = 1.0                 # after the goal's end, so the bag shows the robot standing
SPIN_STEP = 0.1                  # the longest the tool waits before it looks for Ctrl-C again
RECORDER_NODE = 'safety_scenarios_recorder'

EXIT_PASSED = 0
EXIT_FAILED = 1
EXIT_USAGE = 2
EXIT_CTRL_C = 130

# --all (stage S9): every case, in the order one launch with the robot at x 16, y 6, yaw 0 can
# run them. coverage, turn_in_place, stopping and dropped_box need it standing on open floor;
# mux_override drives it away to its goal (pick_4_07), so it comes last.
ALL_ORDER = ('coverage', 'turn_in_place', 'stopping', 'dropped_box', 'mux_override')


class Interrupted(Exception):
    """The first Ctrl-C: the case stops where it is."""


class CaseError(Exception):
    """The case cannot run on (Nav2 not ready, no recorder, ...); the message says why."""


@dataclass
class Check:
    """One judged limit of a case: [PASS] or [FAIL] and the measured value."""

    title: str
    passed: bool
    summary: str

    def line(self):
        return f'[{"PASS" if self.passed else "FAIL"}] {self.title}: {self.summary}'


@dataclass
class CaseResult:
    """What a case found: its checks, information lines and numbers (for results.json)."""

    name: str
    bag: str = ''
    checks: list = field(default_factory=list)
    info: list = field(default_factory=list)
    numbers: dict = field(default_factory=dict)
    error: str = ''              # set when the case could not run to its end

    @property
    def passed(self):
        return not self.error and bool(self.checks) and all(c.passed for c in self.checks)

    def verdict(self):
        if self.error:
            return f'{self.name}: FAIL (did not run to its end: {self.error})'
        passed = sum(check.passed for check in self.checks)
        word = 'PASS' if self.passed else 'FAIL'
        return f'{self.name}: {word} ({passed} of {len(self.checks)} checks)'

    def document(self):
        return {'case': self.name, 'bag': self.bag, 'passed': self.passed, 'error': self.error,
                'checks': [{'title': c.title, 'passed': c.passed, 'summary': c.summary}
                           for c in self.checks],
                'info': self.info, 'numbers': self.numbers}


def load_location(name, path=None):
    """Return (x, y, yaw) of a named pose of the location registry; raise ValueError."""
    path = path or registry_path()
    with open(path) as stream:
        poses = (yaml.safe_load(stream) or {}).get('poses') or {}
    if name not in poses:
        raise ValueError(f'no location {name!r} in {path}; `ros2 run warehouse_ops navigate '
                         '--list` prints them')
    entry = poses[name]
    if entry.get('kind') == 'dock_docked':
        raise ValueError(f'{name} is a docked pose: only the docking server drives there')
    return float(entry['x']), float(entry['y']), float(entry['yaw'])


def pose_message(x, y, yaw):
    """Return a goal pose in the map frame (the stamp stays zero: the newest transform)."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


# ----------------------------------------------------------------------------- the ROS side


class Scenarios(Node):
    """The ROS side: ground truth, the teleop publisher, Nav2's goal action and the recorder."""

    def __init__(self, namespace, ctrl_c):
        # Sim time: the commands must carry the base's clock (plan R1).
        super().__init__('safety_scenarios', namespace=namespace,
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.ctrl_c = ctrl_c
        self.prefix = self.get_namespace().rstrip('/') + '/'
        self.truth = None
        self.truth_arrived = time.monotonic()
        self.amcl_pose = None
        # Only the newest pose matters: sensor-data QoS, which also matches the bridge.
        self.create_subscription(Odometry, 'ground_truth/odom', self._on_truth,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 lambda message: setattr(self, 'amcl_pose', message),
                                 AMCL_POSE_QOS)
        self.teleop = self.create_publisher(TwistStamped, TELEOP_TOPIC, COMMAND_QOS)
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None          # the active goal, until it ends
        self.recorder = None
        self._state_clients = {}
        self._scans_seen = {}            # scan topic -> has a scan arrived (watch_scans)
        self.newest_scans = {}           # scan topic -> its newest LaserScan (watch_scans)
        # The collision monitor's state messages, (sim time received, action, polygon name), from
        # watch_monitor() on.
        self.monitor_states = []
        self._monitor_subscription = None
        self.newest_mux = None           # the newest command on cmd_vel_mux (watch_commands)
        self._mux_subscription = None
        # Every wait returns at least every SPIN_STEP, on the steady clock, so a Ctrl-C is seen
        # even while the simulation stands.
        self.create_timer(SPIN_STEP, lambda: None, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_truth(self, message):
        self.truth = message
        self.truth_arrived = time.monotonic()

    # Time, ground truth and waiting.

    def now_s(self):
        """Return the node's time in seconds: sim time."""
        return self.get_clock().now().nanoseconds * 1e-9

    def speed(self):
        """Return the newest ground-truth speed [m/s]."""
        twist = self.truth.twist.twist
        return math.hypot(twist.linear.x, twist.linear.y)

    def position(self):
        pose = self.truth.pose.pose
        return pose.position.x, pose.position.y

    def pose2d(self):
        """Return the newest ground-truth pose as (x, y, yaw) in the world (map) frame."""
        pose = self.truth.pose.pose
        return pose.position.x, pose.position.y, rh.yaw_of(pose.orientation)

    def check_clock(self):
        """Raise CaseError if ground truth stopped arriving: the simulation stopped."""
        if time.monotonic() - self.truth_arrived > CLOCK_TIMEOUT:
            raise CaseError(f'no ground truth on {self.prefix}ground_truth/odom for '
                            f'{CLOCK_TIMEOUT:g} s: is Gazebo paused or gone?')

    def spin_until(self, condition, timeout, interruptible=True):
        """Spin until condition() is true; False after ``timeout`` wall seconds."""
        end = time.monotonic() + timeout
        while not condition():
            if interruptible and self.ctrl_c.pressed:
                raise Interrupted
            left = end - time.monotonic()
            if left <= 0.0:
                return False
            rclpy.spin_once(self, timeout_sec=min(SPIN_STEP, left))
        return True

    def catch_up(self):
        """
        Spin for SPIN_STEP (wall clock), so that now() is the current sim time again.

        A Gazebo call (gz_world) blocks without spinning this node, and the node's clock moves
        only when it handles a /clock message: right after such a call, now() is as old as the
        call took, about 0.55 s after a remove (measured in stage S8a).
        """
        self.spin_until(lambda: False, SPIN_STEP)

    def wait_sim(self, seconds):
        """Spin for ``seconds`` of sim time; CaseError if the simulation stops meanwhile."""
        end = self.now_s() + seconds

        def passed():
            self.check_clock()
            return self.now_s() >= end
        self.spin_until(passed, seconds * 20.0 + CLOCK_TIMEOUT)

    def refresh(self):
        """
        Handle the messages waiting now, without waiting for more.

        After a few milliseconds of work without spinning, a few /clock messages wait (1000 a
        second): this brings now() and the newest ground truth up to date before a moment is
        taken.
        """
        for _ in range(100):
            rclpy.spin_once(self, timeout_sec=0.0)

    def standing(self):
        """
        Return True if ground truth shows the robot standing: neither driving nor turning.

        A goal ends once the pose is within the goal checker's tolerance, which the robot may
        reach while it still turns; braking at 3 rad/s^2 it then turns a few degrees more
        (stage S8b's first run placed a box 7.6 degrees off the line the robot drove).
        """
        return (self.speed() < STAND_SPEED
                and abs(self.truth.twist.twist.angular.z) < STAND_RATE)

    def wait_standing(self, timeout=STAND_WAIT):
        """Spin until ground truth shows the robot standing; False after ``timeout`` (sim s)."""
        end = self.now_s() + timeout

        def standing_or_late():
            self.check_clock()
            return self.standing() or self.now_s() >= end
        self.spin_until(standing_or_late, timeout * 20.0 + CLOCK_TIMEOUT)
        return self.standing()

    # Readiness.

    def wait_until_ready(self, cases):
        """
        Wait until what the cases need is there; else CaseError.

        Every case needs ground truth. A case with ``needs_nav2`` drives through Nav2 and
        twist_mux, so it needs AMCL, Nav2, the collision monitor and twist_mux; a case with
        ``scan_topics`` needs a scan on each.
        """
        nav2 = any(case.needs_nav2 for case in cases)
        scans = sorted({topic for case in cases for topic in case.scan_topics})
        needed = (['AMCL, Nav2, the collision monitor and twist_mux'] if nav2 else []) + \
            ([f'the scans ({", ".join(scans)})'] if scans else [])
        print('Checking ground truth' + ''.join(f' and {text}' for text in needed) +
              f' in {self.get_namespace()} (for up to {READY_WAIT:g} s)')
        checks = [self._ground_truth]
        if nav2:
            checks += [lambda: self._active('amcl'), self._localized,
                       lambda: self._active('bt_navigator'),
                       lambda: self._active('collision_monitor'), self._action_server,
                       self._mux_listens]
        if scans:
            self.watch_scans(scans)
            checks.append(self._scans_arrive)
        started = time.monotonic()
        shown = None
        while True:
            missing = next((text for text in (check() for check in checks) if text), None)
            if missing is None:
                break
            if time.monotonic() - started >= READY_WAIT:
                raise CaseError(f'not ready after {READY_WAIT:g} s: {missing}')
            if missing != shown:
                print(f'  waiting ({time.monotonic() - started:.0f} s): {missing}')
                shown = missing
            self.spin_until(lambda: False, 0.5)
        x, y = self.position()
        if not nav2:
            print(f'Ready: ground truth x {x:.2f}, y {y:.2f}; a scan on each of '
                  f'{len(scans)} topics')
            return
        others = [f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
                  for endpoint in self.get_publishers_info_by_topic(self.teleop.topic_name)
                  if endpoint.node_name != self.get_name()]
        if others:
            raise CaseError(f'{", ".join(others)} also publishes on {self.teleop.topic_name}: '
                            'close it (the teleop window?), the scenarios drive the robot '
                            'themselves')
        print(f'Ready: ground truth x {x:.2f}, y {y:.2f}; {self.prefix}navigate_to_pose answers; '
              f'{MUX_NODE} listens on {self.teleop.topic_name}')

    def watch_scans(self, topics):
        """Subscribe to scan topics (relative), to know that each delivers, and keep the newest."""
        for topic in topics:
            if topic not in self._scans_seen:
                self._scans_seen[topic] = False
                self.create_subscription(
                    LaserScan, topic,
                    lambda message, topic=topic: self._on_scan(topic, message),
                    qos_profile_sensor_data)

    def _on_scan(self, topic, message):
        self._scans_seen[topic] = True
        self.newest_scans[topic] = message

    def watch_monitor(self):
        """
        Subscribe to collision_monitor_state; return once the monitor's publisher is matched.

        The monitor publishes its state only when it changes, on a volatile topic: a message
        published before this subscription matched is lost, so the state before the first
        message stays unknown.
        """
        if self._monitor_subscription is None:
            self._monitor_subscription = self.create_subscription(
                CollisionMonitorState, STATE_TOPIC,
                lambda message: self.monitor_states.append(
                    (self.now_s(), message.action_type, message.polygon_name)),
                STATE_QOS)
        if not self.spin_until(lambda: self._monitor_subscription.get_publisher_count() > 0,
                               ANSWER_WAIT):
            raise CaseError(f'nothing publishes {self.prefix}{STATE_TOPIC}: is the collision '
                            'monitor running with its state_topic?')

    def watch_commands(self):
        """
        Subscribe to cmd_vel_mux, the collision monitor's input, and keep the newest command.

        The monitor picks its field by that command, so the newest one tells which field is
        active. Best effort matches twist_mux's publisher whatever its reliability.
        """
        if self._mux_subscription is None:
            self._mux_subscription = self.create_subscription(
                TwistStamped, 'cmd_vel_mux', lambda message: setattr(self, 'newest_mux', message),
                qos_profile_sensor_data)

    def monitor_bands(self):
        """
        Return (the running monitor's bands as safety_fields.Band, its min_points).

        Read from the node, not from the file: the fields the judges use are those the monitor
        acts on (check H10 compares the two by hand). CaseError if it does not answer.
        """
        polygon = FIELDS_POLYGON
        top = self.parameters(MONITOR_NODE, [f'{polygon}.velocity_polygons',
                                             f'{polygon}.min_points'])
        names = top.get(f'{polygon}.velocity_polygons')
        if not names:
            raise CaseError(f'{self.prefix}{MONITOR_NODE} did not give its '
                            f'{polygon}.velocity_polygons')
        keys = ('points', 'linear_min', 'linear_max', 'theta_min', 'theta_max')
        values = self.parameters(MONITOR_NODE, [f'{polygon}.{name}.{key}'
                                                for name in names for key in keys])
        fields = {'velocity_polygons': list(names)}
        for name in names:
            fields[name] = {key: values.get(f'{polygon}.{name}.{key}') for key in keys}
        try:
            bands = safety_fields.parse_bands(fields, f'{self.prefix}{MONITOR_NODE}')
        except ValueError as error:
            raise CaseError(str(error)) from None
        return bands, int(top.get(f'{polygon}.min_points') or 0)

    def _scans_arrive(self):
        if not self.spin_until(lambda: all(self._scans_seen.values()), ANSWER_WAIT):
            missing = [self.prefix + topic for topic, seen in self._scans_seen.items()
                       if not seen]
            return (f'no scan on {", ".join(missing)}: is the simulation running a revision C '
                    'robot (robot.yaml) with its bridge?')
        return None

    def _ground_truth(self):
        if not self.spin_until(lambda: self.truth is not None, ANSWER_WAIT):
            return (f'no ground truth on {self.prefix}ground_truth/odom: is the simulation '
                    "running in this shell's ROS domain "
                    f"({os.environ.get('ROS_DOMAIN_ID', '0')})?")
        return None

    def _active(self, node):
        client = self._state_clients.get(node)
        if client is None:
            client = self._state_clients[node] = self.create_client(GetState, f'{node}/get_state')
        name = f'{self.prefix}{node}'
        if not self.spin_until(client.service_is_ready, ANSWER_WAIT):
            return (f'no answer from {name}/get_state: is the simulation running with '
                    'navigation:=true?')
        future = client.call_async(GetState.Request())
        if not self.spin_until(future.done, ANSWER_WAIT):
            client.remove_pending_request(future)
            return f'{name} did not answer get_state within {ANSWER_WAIT:g} s'
        state = future.result().current_state
        if state.id != State.PRIMARY_STATE_ACTIVE:
            return f'{name} is {state.label}, not active'
        return None

    def _localized(self):
        if not self.spin_until(lambda: self.amcl_pose is not None, ANSWER_WAIT):
            return f'{self.prefix}amcl is active but has not published amcl_pose yet'
        return None

    def _action_server(self):
        if not self.spin_until(self.navigate.server_is_ready, ANSWER_WAIT):
            return f'no action server {self.prefix}navigate_to_pose'
        return None

    def _mux_listens(self):
        topic = self.teleop.topic_name
        if not any(endpoint.node_name == MUX_NODE
                   for endpoint in self.get_subscriptions_info_by_topic(topic)):
            return f'{MUX_NODE} does not subscribe to {topic}: is the launch older than stage S5?'
        return None

    def parameters(self, node, names):
        """Return {name: value} of a node's parameters, or {} if it does not answer."""
        client = AsyncParameterClient(self, f'{self.prefix}{node}')
        if not client.wait_for_services(timeout_sec=ANSWER_WAIT):
            return {}
        future = client.get_parameters(list(names))
        if not self.spin_until(future.done, ANSWER_WAIT) or future.result() is None:
            return {}
        return dict(zip(names, (parameter_value_to_python(value)
                                for value in future.result().values)))

    # The recorder.

    def start_recorder(self, bag, topics):
        """Start ros2 bag record into ``bag``; return once it records (see nav_benchmark)."""
        ros2 = shutil.which('ros2')
        if ros2 is None:
            raise CaseError('no ros2 command on PATH: source ROS 2 first')
        names = [self.prefix + topic for topic in topics] + ['/rosout']
        command = [ros2, 'bag', 'record', '--output', bag, '--use-sim-time',
                   '--include-hidden-topics', '--disable-keyboard-controls',
                   '--node-name', RECORDER_NODE, '--topics', *names]
        print(f'Recording {len(names)} topics into {bag} (sim time)')
        self.recorder = Child('recorder', command)
        teleop = self.teleop.topic_name
        records_teleop = TELEOP_TOPIC in topics

        def recording():
            if not self.recorder.running():
                raise CaseError(f'the recorder exited with code '
                                f'{self.recorder.process.returncode}:\n{self.recorder.tail()}')
            missing = [name for name in names if self.get_publishers_info_by_topic(name)
                       and not any(endpoint.node_name == RECORDER_NODE for endpoint
                                   in self.get_subscriptions_info_by_topic(name))]
            # When teleop is recorded, this node's own publisher must be matched with the
            # recorder too, so the bag holds the first teleop command.
            listed = self.get_subscriptions_info_by_topic(teleop)
            matched = not records_teleop or self.teleop.get_subscription_count() >= len(listed)
            return os.path.isdir(bag) and not missing and matched

        if not self.spin_until(recording, RECORDER_WAIT):
            raise CaseError(f'the recorder is not recording after {RECORDER_WAIT:g} s\n'
                            f'{self.recorder.tail()}')
        self.spin_until(lambda: False, DISCOVERY_SETTLE)

    def stop_recorder(self, bag):
        """Stop the recorder (SIGTERM closes the bag) and keep its log next to the bag."""
        if self.recorder is None:
            return
        code = self.recorder.stop()
        if os.path.isdir(bag):
            self.recorder.write_log(os.path.join(os.path.dirname(bag),
                                                 f'{os.path.basename(bag)}_recorder.log'))
        if code != 0:
            print(f'warning: the recorder exited with code {code}', file=sys.stderr)
        self.recorder = None

    # Commands and goals.

    def publish_teleop(self, v=0.0, w=0.0):
        """Publish one command on cmd_vel_teleop, stamped now in sim time; return its stamp."""
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_footprint'
        message.twist.linear.x = float(v)
        message.twist.angular.z = float(w)
        self.teleop.publish(message)
        return rh.stamp_to_seconds(message.header.stamp)

    def send_goal(self, x, y, yaw):
        """Send a NavigateToPose goal; return the future of its result, or raise CaseError."""
        goal = NavigateToPose.Goal()
        goal.pose = pose_message(x, y, yaw)
        future = self.navigate.send_goal_async(goal)
        if not self.spin_until(future.done, ANSWER_WAIT):
            raise CaseError(f'Nav2 did not answer the goal within {ANSWER_WAIT:g} s')
        handle = future.result()
        if not handle.accepted:
            raise CaseError('Nav2 rejected the goal (its log says why)')
        self.goal_handle = handle
        return handle.get_result_async()

    def cancel_goal(self):
        """
        Cancel the active goal, if any, and wait (bounded) until it has ended.

        After a second Ctrl-C the cancel request goes out without the wait: leave at once.
        """
        handle, self.goal_handle = self.goal_handle, None
        if handle is None:
            return
        result = handle.get_result_async()
        if result.done():
            return
        handle.cancel_goal_async()
        print('Cancelling the goal')
        if self.ctrl_c.count >= 2:
            return
        if not self.spin_until(result.done, CANCEL_WAIT, interruptible=False):
            print(f'warning: the goal had not ended {CANCEL_WAIT:g} s after the cancel request',
                  file=sys.stderr)

    def go_to(self, pose, what):
        """
        Drive to ``pose`` (x, y, yaw in the map frame) with a Nav2 goal; return how it went.

        Ground truth's frame is the map frame (layout.yaml), so a pose read from ground truth
        can be a goal. Nothing is sent when the robot stands within HOME_TOLERANCE of the pose
        already. A goal that does not succeed is tried once more (the goal end may turn back and
        forth until the progress checker fails, the accepted goal-end behaviour); CaseError if
        the second fails as well.
        """
        x, y, yaw = self.pose2d()
        if (math.dist((x, y), pose[:2]) <= HOME_TOLERANCE
                and abs(rh.wrap_angle(yaw - pose[2])) <= HOME_TOLERANCE
                and self.standing()):
            return 'there already'
        status = ''
        for attempt in (1, 2):
            started = self.now_s()
            result_future = self.send_goal(*pose)
            timeout = goal_timeout(math.dist(self.position(), pose[:2]))

            def done():
                self.check_clock()
                return result_future.done() or self.now_s() - started > timeout
            self.spin_until(done, timeout * 3 + 60.0)
            if not result_future.done():
                self.cancel_goal()
                raise CaseError(f'{what}: Nav2 had not reached ({pose[0]:.2f}, {pose[1]:.2f}) '
                                f'after {timeout:.0f} s of sim time: cancelled')
            self.goal_handle = None
            status = STATUS_NAMES.get(result_future.result().status, 'UNKNOWN')
            if status == 'SUCCEEDED':
                self.wait_standing()
                return f'Nav2 drove there in {self.now_s() - started:.1f} s' + \
                    (' (second goal)' if attempt == 2 else '')
            print(f'  {what}: the goal ended {status}; once more')
        raise CaseError(f'{what}: Nav2 did not reach ({pose[0]:.2f}, {pose[1]:.2f}): {status}')

    def reset_monitor(self):
        """
        Send one zero command on cmd_vel_teleop and see the monitor at DO_NOTHING; return how.

        The monitor publishes its state only when the acting polygon's name changes
        (collision_monitor_node.cpp 510-513). After a STOP the zero command must bring a
        DO_NOTHING message. When the state is not known (no message since the tool started, or
        DO_NOTHING last), no message within RESET_WAIT means it was at DO_NOTHING already: the
        caller has checked that the field is clear. A STOP after the zero command means the
        field is not clear or a scan is late: CaseError, as when a STOP stays.
        """
        self.catch_up()                        # the zero command carries the current sim time
        known = self.monitor_states[-1] if self.monitor_states else None
        count = len(self.monitor_states)
        sent = self.publish_teleop()
        end = self.now_s() + RESET_WAIT

        def answered():
            self.check_clock()
            return len(self.monitor_states) > count or self.now_s() >= end
        self.spin_until(answered, RESET_WAIT * 20.0 + CLOCK_TIMEOUT)
        new = self.monitor_states[count:]
        if new and new[0][1] != CollisionMonitorState.DO_NOTHING:
            raise CaseError(f'the monitor answered the zero command with '
                            f'{navigation_eval.state_text(new[0])}: the field is not clear, or '
                            'a scan is late')
        if new:
            return f'DO_NOTHING {new[0][0] - sent:.3f} s after the zero command'
        if known is not None and known[1] != CollisionMonitorState.DO_NOTHING:
            raise CaseError(f'no DO_NOTHING within {RESET_WAIT:g} s of the zero command: the '
                            f'monitor stays {navigation_eval.state_text(known)}')
        return 'no state message: the monitor was at DO_NOTHING already'


# ----------------------------------------------------------------------------- mux_override


class MuxOverride:
    """Teleop overrides Nav2 through twist_mux during a goal, then hands back (plan S5)."""

    name = 'mux_override'
    stage = 'S5'
    summary = ('zero commands on cmd_vel_teleop at 20 Hz for 2 s during a goal: the robot stops, '
               'Nav2 drives on afterwards')
    needs_nav2 = True
    scan_topics = ()

    def __init__(self, args):
        self.goal_name = args.goal
        self.goal = load_location(args.goal)     # ValueError: a usage error, before ROS starts

    def run(self, node, bag):
        """Run the case with ``node`` (Scenarios), recording into ``bag``; return CaseResult."""
        result = CaseResult(self.name, bag=bag)
        x, y, yaw = self.goal
        print(f'\n{self.name}: a goal to {self.goal_name} (x {x:.2f}, y {y:.2f}); once the '
              f'robot drives {TRIGGER_SPEED:g} m/s, zero commands on {node.teleop.topic_name} '
              f'at {COMMAND_RATE:g} Hz for {OVERRIDE_TIME:g} s')
        # Read back from the running mux, for the record (twist_mux.yaml sets them).
        mux = node.parameters(MUX_NODE, ['topics.teleop.timeout', 'topics.teleop.priority',
                                          'topics.navigation.priority'])
        result.numbers['twist_mux'] = mux
        print(f'  {MUX_NODE} reads: ' + (', '.join(f'{key} {value}' for key, value in mux.items())
                                         or 'no answer to get_parameters'))
        node.start_recorder(bag, MUX_TOPICS)
        start_x, start_y = node.position()
        result_future = node.send_goal(x, y, yaw)
        started = node.now_s()
        timeout = goal_timeout(math.dist((start_x, start_y), (x, y)))
        print(f'  goal accepted at {started:.3f} s (sim time); timeout {timeout:.0f} s')

        # 1. Wait until the robot drives fast enough.
        def fast_or_done():
            node.check_clock()
            return result_future.done() or node.speed() >= TRIGGER_SPEED \
                or node.now_s() - started > TRIGGER_WAIT
        node.spin_until(fast_or_done, TRIGGER_WAIT * 3)
        if result_future.done() or node.speed() < TRIGGER_SPEED:
            raise CaseError(f'the robot did not reach {TRIGGER_SPEED:g} m/s within '
                            f'{TRIGGER_WAIT:g} s of the goal: no override sent (choose a goal '
                            'with a straight stretch of open floor on the way)')
        trigger_speed = node.speed()
        print(f'  driving {trigger_speed:.2f} m/s at {node.now_s():.3f} s: the override starts')

        # 2. The override: zero commands at 20 Hz in sim time.
        period = 1.0 / COMMAND_RATE
        count = round(OVERRIDE_TIME * COMMAND_RATE)
        stamps = []
        due = node.now_s()
        while len(stamps) < count:
            if node.now_s() >= due:
                stamps.append(node.publish_teleop())
                due += period
            if node.ctrl_c.pressed:
                raise Interrupted
            node.check_clock()
            rclpy.spin_once(node, timeout_sec=0.005)
        print(f'  {count} zero commands from {stamps[0]:.3f} s to {stamps[-1]:.3f} s')

        # 3. The goal's end.
        def done():
            node.check_clock()
            return result_future.done() or node.now_s() - started > timeout
        node.spin_until(done, timeout * 3 + 60.0)
        if not result_future.done():
            node.cancel_goal()
            raise CaseError(f'the goal had no result after {timeout:.0f} s of sim time: '
                            'cancelled')
        node.goal_handle = None
        response = result_future.result()
        status = STATUS_NAMES.get(response.status, f'STATUS_{response.status}')
        code = int(getattr(response.result, 'error_code', 0))
        error = '' if not code else f', error {code} {describe_error(code)[0]}'
        print(f'  goal {status} after {node.now_s() - started:.1f} s of sim time{error}')
        node.spin_until(lambda: False, END_SETTLE)
        node.stop_recorder(bag)

        result.numbers.update(goal=self.goal_name, goal_status=status, goal_error_code=code,
                              trigger_speed=round(trigger_speed, 3),
                              teleop_commands=len(stamps))
        self.judge(result, bag, node.get_namespace(), status)
        return result

    def judge(self, result, bag, namespace, status):
        """Judge the case from the bag: the stop, the hand-back and the goal (plan S5)."""
        print(f'Judged from the bag {bag} (times in sim time):')
        rec = navigation_eval.read_recording(bag, namespace)
        teleop = rec.commands.get('teleop')
        smoothed = rec.commands.get('smoothed')
        if teleop is None or smoothed is None:
            missing = rec.topics['teleop' if teleop is None else 'smoothed']
            result.error = f'the bag has no {missing} messages'
            return
        first, last = teleop.stamp[0], teleop.stamp[-1]
        truth = rec.truth
        speed = truth.speed()                 # over 0.1 s, as evaluate_navigation measures
        at_first = float(np.interp(first, truth.t, speed))
        result.info.append(f'{len(teleop)} zero commands on {rec.topics["teleop"]} over '
                           f'{last - first:.2f} s; the robot drove {at_first:.2f} m/s (ground '
                           'truth, over 0.1 s) at the first one')

        # The stop: the first ground-truth pose after the first zero command below STOP_SPEED.
        standing = np.nonzero((truth.t >= first) & (speed < STOP_SPEED))[0]
        stop_after = float(truth.t[standing[0]] - first) if len(standing) else math.inf
        if len(standing):
            x0, y0, _ = truth.at(np.array([first]))
            moved = math.dist((float(x0[0]), float(y0[0])),
                              (truth.x[standing[0]], truth.y[standing[0]]))
            result.info.append(f'it stood (below {STOP_SPEED:g} m/s) {stop_after:.2f} s after '
                               f'the first zero command, {moved:.2f} m further on')
            result.numbers.update(stop_s=round(stop_after, 3), stop_distance_m=round(moved, 3))

        # Nav2's commands on cmd_vel: those whose stamp the velocity smoother gave.
        teleop_keys = set(teleop.stamp_key)
        nav2_keys = set(smoothed.stamp_key) - teleop_keys
        out = rec.commands['cmd_vel']
        nav2_out = np.array([key in nav2_keys for key in out.stamp_key], dtype=bool)
        last_recv = float(teleop.recv[-1])
        held = int(np.count_nonzero(nav2_out & (out.recv > teleop.recv[0])
                                    & (out.recv <= last_recv)))
        result.info.append(f"Nav2's commands that reached {rec.topics['cmd_vel']} between the "
                           f'first and the last zero command: {held}')
        back = np.nonzero(nav2_out & (out.recv > last_recv))[0]
        back_after = float(out.recv[back[0]] - last) if len(back) else math.inf
        if len(back):
            result.info.append(f"Nav2's first command reached {rec.topics['cmd_vel']} "
                               f'{back_after:.2f} s after the last zero command')
            # After the stop, not right after the last zero command: the robot may still brake.
            settled = truth.t[standing[0]] if len(standing) else last
            moving = np.nonzero((truth.t > max(last, settled)) & (speed > STOP_SPEED))[0]
            if len(moving):
                result.info.append(f'the robot drove on (above {STOP_SPEED:g} m/s) '
                                   f'{truth.t[moving[0]] - last:.2f} s after the last zero '
                                   'command')
        result.numbers.update(nav2_during_override=held,
                              handback_s=round(back_after, 3) if len(back) else None)

        result.checks = [
            Check(f'stops: below {STOP_SPEED:g} m/s within {STOP_LIMIT:g} s of the first zero '
                  'command (ground truth)', stop_after <= STOP_LIMIT,
                  f'{stop_after:.2f} s' if len(standing) else 'it never stood'),
            Check(f"hands back: Nav2's commands reach {rec.topics['cmd_vel']} within "
                  f'{HANDBACK_LIMIT:g} s of the last zero command', back_after <= HANDBACK_LIMIT,
                  f'{back_after:.2f} s' if len(back) else "Nav2's commands never came back"),
            Check('the goal still succeeds', status == 'SUCCEEDED', status),
        ]

    def headline(self, result):
        """Return (parts, numbers) of the summary table (--all): the stop, the hand-back."""
        numbers = result.numbers
        return '1 goal', (f'stood {_m(numbers.get("stop_s"), 2)} s after the first zero '
                          f'(limit {STOP_LIMIT:g}); Nav2 back {_m(numbers.get("handback_s"), 2)} '
                          f's after the last (limit {HANDBACK_LIMIT:g}); goal '
                          f'{numbers.get("goal_status", "-")}')


# ----------------------------------------------------------------------------- the world


def newest_points(node, robot):
    """Yield (lidar name, x, y) for each point of each lidar's newest scan, in base_footprint."""
    for lidar in robot.lidars:
        scan = node.newest_scans.get(lidar.topic)
        if scan is None:
            continue
        xs, ys = lidar.to_base(scan.ranges, scan.angle_min, scan.angle_increment)
        for x, y in zip(xs, ys):
            yield lidar.name, x, y


def open_world(world_name, result):
    """
    Return (World, its models) once Gazebo answers, after removing test bodies left behind.

    An interrupted run may leave a test body standing, and it would change every case after it
    (plan R3-16): the case notes each one it removes.
    """
    world = gz_world.World(world_name)
    try:
        own = world.wait_until_ready()
        leftovers = [name for name in own if name.startswith(gz_world.TEST_BODY_PREFIX)]
        for name in leftovers:
            world.remove(name)
        if leftovers:
            result.info.append(f'removed {len(leftovers)} test bodies an earlier run left '
                               f'behind: {", ".join(leftovers)}')
            own = world.models()
    except gz_world.GzError as error:
        raise CaseError(str(error)) from None
    return world, own


def check_models(world, own, result):
    """Add the check that Gazebo's model list is the world's own again."""
    try:
        models = world.models()
    except gz_world.GzError as failure:
        raise CaseError(str(failure)) from None
    extra = sorted(set(models) - set(own))
    missing = sorted(set(own) - set(models))
    result.checks.append(Check(
        "Gazebo's model list is back to the world's own models", models == own,
        f'{len(models)} models' + (f'; extra {", ".join(extra)}' if extra else '') +
        (f'; missing {", ".join(missing)}' if missing else '')))


# ----------------------------------------------------------------------------- coverage


def outline_gap(robot, x, y):
    """Return how far a point in base_footprint lies outside the outline [m]; 0 inside it."""
    return math.hypot(max(abs(x) - robot.half_length, 0.0), max(abs(y) - robot.half_width, 0.0))


def post_centre(robot, bearing):
    """
    Return (x, y) in base_footprint of the coverage post's centre at a bearing [degrees].

    The centre lies on the ray from the robot's centre at that bearing, as near as it can be with
    the post's nearest point POST_CLEARANCE from the outline (plan section 3.4, as the plan's
    geom_check.py places it): 0.375 m out at 0 degrees, 0.295 m at 90 and (0.295, 0.295) at 45.
    Placed 0.02 m out along the ray instead, the post at 45 degrees would stand 4 mm from the
    outline's side.
    """
    c, s = math.cos(math.radians(bearing)), math.sin(math.radians(bearing))
    need = POST_RADIUS + POST_CLEARANCE
    near, far = 0.0, robot.r_circumscribed + need
    for _ in range(50):          # bisection, to far below a micrometre
        middle = (near + far) / 2.0
        if outline_gap(robot, middle * c, middle * s) >= need:
            far = middle
        else:
            near = middle
    return far * c, far * s


@dataclass
class SourceCounts:
    """What one lidar's scans in a bag showed, scan by scan (counts of points)."""

    topic: str
    post: list = field(default_factory=list)        # of the post, inside the circle
    # The others are not the post's: a post 0.02 m out with 0.01 m of range noise puts some of
    # its own points within SELF_HIT_MARGIN of the outline.
    others: list = field(default_factory=list)      # inside the circle
    self_hits: list = field(default_factory=list)   # within the outline + SELF_HIT_MARGIN
    nearest: float = math.inf     # m: the nearest of them, outside the outline

    def span(self, values):
        return f'{min(values)}-{max(values)}' if values else 'no scans'


def scan_counts(bag, namespace, robot, post=None, since=None):
    """
    Count the points of every scan in a bag, per lidar: {lidar name: SourceCounts}.

    The points are the readings between range_min and range_max, placed round the robot with
    the lidar's position in robot.yaml (Lidar.to_base), as the collision monitor counts them.
    ``post`` is the post's centre (x, y) in base_footprint, or None. With ``since`` (seconds,
    the bag's clock) only the scans recorded from then on count.
    """
    prefix = namespace.rstrip('/') + '/'
    lidars = {prefix + lidar.topic: lidar for lidar in robot.lidars}
    counts = {lidar.name: SourceCounts(prefix + lidar.topic) for lidar in robot.lidars}
    circle = robot.rotation_circle_radius
    for topic, scan, time_ns in bags.read(bag, list(lidars)):
        if since is not None and time_ns * 1e-9 < since:
            continue
        lidar = lidars[topic]
        found = counts[lidar.name]
        xs, ys = lidar.to_base(scan.ranges, scan.angle_min, scan.angle_increment)
        on_post = others = self_hits = 0
        for x, y in zip(xs, ys):
            inside = math.hypot(x, y) <= circle
            if post is not None and math.dist((x, y), post) <= POST_NEAR:
                on_post += inside
                continue
            gap = outline_gap(robot, x, y)
            found.nearest = min(found.nearest, gap)
            self_hits += gap <= SELF_HIT_MARGIN
            others += inside
        found.post.append(on_post)
        found.others.append(others)
        found.self_hits.append(self_hits)
    return counts


def truth_moved(bag, namespace):
    """Return how far the robot moved during a bag, by ground truth [m] (0 without any)."""
    first, moved = None, 0.0
    for _, odometry, _ in bags.read(bag, [namespace.rstrip('/') + '/' + TRUTH_TOPIC]):
        p = odometry.pose.pose.position
        first = first or (p.x, p.y)
        moved = max(moved, math.dist(first, (p.x, p.y)))
    return moved


class Coverage:
    """
    A post next to the standing robot at 8 bearings, tall and low: is it in the scans? (S7).

    With ``--empty``, no post: no lidar may see the robot itself.
    """

    name = 'coverage'
    stage = 'S7'
    summary = ('a 0.07 m post 0.02 m outside the outline at 8 bearings, 1.0 m and 0.20 m tall: '
               f'{MIN_POINTS} points in the 0.48 m circle from one lidar; --empty: no self-hits')
    needs_nav2 = False

    def __init__(self, args):
        self.robot = robot_config.load()       # ValueError: a usage error, before ROS starts
        self.world_name = args.world
        self.empty = args.empty
        self.hold = args.hold
        if self.empty and (args.bearing or args.height):
            raise ValueError('--empty puts no post: leave out --bearing and --height')
        self.bearings = sorted(set(args.bearing or BEARINGS))
        self.heights = [name for name in POST_HEIGHTS if not args.height or name in args.height]
        self.scan_topics = tuple(lidar.topic for lidar in self.robot.lidars)
        self.recorded = (*self.scan_topics, TRUTH_TOPIC)

    def run(self, node, bag):
        """Run the case with ``node`` (Scenarios); the bags go into the folder ``bag``."""
        result = CaseResult(self.name, bag=bag)
        circle = self.robot.rotation_circle_radius
        world, own = open_world(self.world_name, result)
        if node.speed() > STAND_SPEED:
            raise CaseError(f'the robot drives {node.speed():.2f} m/s: coverage needs it '
                            'standing (no goal, no teleop)')
        x, y, yaw = node.pose2d()
        print(f'\n{self.name}: the robot stands at x {x:.2f}, y {y:.2f}, yaw '
              f'{math.degrees(yaw):.1f} deg; Gazebo\'s world {self.world_name} holds '
              f'{len(own)} models; the circle is {circle:.2f} m')
        os.makedirs(bag, exist_ok=True)
        result.numbers.update(robot_pose=[round(x, 3), round(y, 3), round(yaw, 4)],
                              models=len(own), circle_m=round(circle, 3), placements=[])
        if self.empty:
            self._empty(node, result, bag)
        else:
            for height in self.heights:
                self._posts(node, world, result, bag, own, height, (x, y, yaw))
        check_models(world, own, result)
        return result

    def _posts(self, node, world, result, folder, own, height, robot_pose):
        """Put the post of one height at each bearing in turn, record and judge each."""
        name = f'{gz_world.TEST_BODY_PREFIX}post_{height}'
        rx, ry, ryaw = robot_pose
        created = False
        try:
            for bearing in self.bearings:
                px, py = post_centre(self.robot, bearing)
                wx = rx + px * math.cos(ryaw) - py * math.sin(ryaw)
                wy = ry + px * math.sin(ryaw) + py * math.cos(ryaw)
                if not created:
                    world.create(name, gz_world.post_sdf(name, POST_RADIUS, POST_HEIGHTS[height]),
                                 wx, wy)
                    created = True
                else:
                    world.set_pose(name, wx, wy)
                models = world.models()
                if models != sorted(own + [name]):
                    raise CaseError(f"Gazebo's model list is not the world's own plus {name}: "
                                    f'{len(models)} models')
                label = f'{bearing:03d}_{height}'
                print(f'  {label}: the {POST_HEIGHTS[height]:.2f} m post at ({px:+.3f}, '
                      f'{py:+.3f}) m from the robot, {math.hypot(px, py):.3f} m out '
                      f'(x {wx:.3f}, y {wy:.3f} in the world)')
                node.wait_sim(SETTLE_TIME)
                bag = os.path.join(folder, label)
                node.start_recorder(bag, self.recorded)
                node.wait_sim(RECORD_TIME)
                if self.hold > 0.0:
                    print(f'  holding the post for {self.hold:g} s: look at it in RViz')
                    node.spin_until(lambda: False, self.hold)
                node.stop_recorder(bag)
                self._judge_post(result, bag, node.get_namespace(), bearing, height, (px, py))
        except gz_world.GzError as error:
            raise CaseError(str(error)) from None
        finally:
            if created:
                try:
                    world.remove(name)
                except gz_world.GzError as error:
                    print(f'warning: {name} stays in the world: {error}', file=sys.stderr)

    def _judge_post(self, result, bag, namespace, bearing, height, post):
        """One placement's check: some lidar sees the post with MIN_POINTS in every scan."""
        counts = scan_counts(bag, namespace, self.robot, post)
        least = {name: min(found.post) if found.post else 0 for name, found in counts.items()}
        best = max(least, key=least.get)
        others = sum(sum(found.others) for found in counts.values())
        self_hits = sum(sum(found.self_hits) for found in counts.values())
        moved = truth_moved(bag, namespace)
        seen = ', '.join(f'{name} {found.span(found.post)} in {len(found.post)} scans'
                         for name, found in counts.items())
        notes = ''.join([f'; {others} other points in the circle' if others else '',
                         f'; {self_hits} self-hits' if self_hits else '',
                         f'; the robot moved {moved:.3f} m' if moved > 0.005 else ''])
        result.checks.append(Check(
            f'{bearing:3d} deg, {height} post ({POST_HEIGHTS[height]:.2f} m): at least '
            f'{MIN_POINTS} of its points in the {self.robot.rotation_circle_radius:.2f} m circle '
            'in every scan of one lidar',
            least[best] >= MIN_POINTS and not others and not self_hits,
            f'{best} {least[best]} at least; the post\'s points per scan: {seen}{notes}'))
        result.numbers['placements'].append({
            'bearing_deg': bearing, 'height': height, 'post_m': [round(v, 4) for v in post],
            'bag': bag, 'least_by_lidar': least,
            'most_by_lidar': {name: max(found.post) if found.post else 0
                              for name, found in counts.items()},
            'scans_by_lidar': {name: len(found.post) for name, found in counts.items()},
            'other_points': others, 'self_hits': self_hits, 'moved_m': round(moved, 4)})

    def _empty(self, node, result, folder):
        """--empty: record EMPTY_TIME standing; no lidar may show a point near the outline."""
        bag = os.path.join(folder, 'empty')
        print(f'  empty: no post; recording {EMPTY_TIME:g} s of sim time standing')
        node.start_recorder(bag, self.recorded)
        node.wait_sim(EMPTY_TIME)
        node.stop_recorder(bag)
        counts = scan_counts(bag, node.get_namespace(), self.robot)
        moved = truth_moved(bag, node.get_namespace())
        result.info.append(f'the robot moved {moved:.3f} m while recording (ground truth)')
        empty = {}
        for lidar in self.robot.lidars:
            found = counts[lidar.name]
            hits = sum(found.self_hits)
            enough = len(found.self_hits) >= EMPTY_TIME * lidar.update_rate * 0.9
            in_circle = sum(found.others)
            crowded = f'; {in_circle} points inside the circle (not open floor?)'
            result.checks.append(Check(
                f'{lidar.name} ({found.topic}): no point within the outline + '
                f'{SELF_HIT_MARGIN:g} m in at least {EMPTY_TIME:g} s of scans',
                hits == 0 and enough,
                f'{hits} points in {len(found.self_hits)} scans; the nearest point '
                f'{found.nearest:.3f} m outside the outline' + (crowded if in_circle else '')))
            empty[lidar.name] = {'scans': len(found.self_hits), 'self_hits': hits,
                                 'nearest_m': round(found.nearest, 4),
                                 'points_in_circle': in_circle}
        result.numbers.update(empty=empty, empty_bag=bag, moved_m=round(moved, 4))

    def headline(self, result):
        """Return (parts, numbers) of the summary table: the fewest points of the best lidar."""
        if 'empty' in result.numbers:
            return 'no post', ', '.join(f'{name} {found["self_hits"]} self-hits in '
                                        f'{found["scans"]} scans'
                                        for name, found in result.numbers['empty'].items())
        placements = result.numbers.get('placements') or []
        best = [max(p['least_by_lidar'].values(), default=0) for p in placements]
        passed = sum(1 for p, most in zip(placements, best)
                     if most >= MIN_POINTS and not p['other_points'] and not p['self_hits'])
        numbers = (f"the post's points per scan from the best lidar: at least {min(best)} (limit "
                   f'{MIN_POINTS})' if best else 'no placement')
        return f'{passed}/{len(placements)} placements', numbers


# ----------------------------------------------------------------------------- turn_in_place


class TurnInPlace:
    """
    The standing robot is told to turn in place next to a post: the monitor must stop it (S8a).

    The placements are coverage's: 8 bearings, the 1.0 m post, then the 0.20 m one.
    """

    name = 'turn_in_place'
    stage = 'S8a'
    summary = (f"coverage's posts; ω ±{TURN_RATE:.1f} rad/s on cmd_vel_teleop, "
               f'{TURN_TIME:g} s each way: one STOP, yaw at most {YAW_LIMIT:g} deg, '
               'the post untouched')
    needs_nav2 = True

    def __init__(self, args):
        self.robot = robot_config.load()       # ValueError: a usage error, before ROS starts
        self.world_name = args.world
        self.hold = args.hold
        if args.empty:
            raise ValueError('--empty is for coverage only: turn_in_place always puts a post')
        self.bearings = sorted(set(args.bearing or BEARINGS))
        self.heights = [name for name in POST_HEIGHTS if not args.height or name in args.height]
        self.scan_topics = tuple(lidar.topic for lidar in self.robot.lidars)
        self.recorded = (TRUTH_TOPIC, 'cmd_vel', 'cmd_vel_mux', TELEOP_TOPIC, STATE_TOPIC,
                         FIELD_TOPIC, *self.scan_topics)
        self.post = None                       # the post standing now, by its name

    def run(self, node, folder):
        """Run the placements with ``node`` (Scenarios); the bags go into the folder ``folder``."""
        result = CaseResult(self.name, bag=folder)
        circle = self.robot.rotation_circle_radius
        world, own = open_world(self.world_name, result)
        if node.speed() > STAND_SPEED:
            raise CaseError(f'the robot drives {node.speed():.2f} m/s: turn_in_place needs it '
                            'standing (no goal, no teleop)')
        node.watch_monitor()
        # What the running monitor uses, for the record (H10 checks it by hand).
        monitor = node.parameters(MONITOR_NODE, [
            'velocity_fields.velocity_polygons', 'velocity_fields.min_points',
            'velocity_fields.rotate.points', 'stop_pub_timeout', 'source_timeout'])
        result.numbers['monitor'] = monitor
        print(f'  {MONITOR_NODE} reads: ' + (', '.join(f'{key} {value}' for key, value
                                                     in monitor.items()
                                                     if not key.endswith('.points'))
                                             or 'no answer to get_parameters'))
        # Before the first placement the monitor's state is unknown; the first reset can tell
        # it only if nothing stands in the field. Newest scans first: leftovers just went.
        node.catch_up()
        node.wait_sim(SETTLE_TIME)
        crowded = self._circle_points(node)
        if crowded:
            raise CaseError(f'the newest scans have {crowded} points within the {circle:.2f} m '
                            'circle: turn_in_place needs the robot standing on open floor '
                            '(plan: x:=16 y:=6 yaw:=0)')
        x, y, yaw = node.pose2d()
        print(f'\n{self.name}: the robot stands at x {x:.2f}, y {y:.2f}, yaw '
              f'{math.degrees(yaw):.1f} deg; Gazebo\'s world {self.world_name} holds '
              f'{len(own)} models; nothing within the {circle:.2f} m circle')
        os.makedirs(folder, exist_ok=True)
        result.numbers.update(robot_pose=[round(x, 3), round(y, 3), round(yaw, 4)],
                              models=len(own), circle_m=round(circle, 3), placements=[])
        error = ''
        try:
            for height in self.heights:
                for bearing in self.bearings:
                    self._placement(node, world, result, folder, own, bearing, height)
            # Leave the world and the monitor as they were.
            self._remove_post(world)
            result.info.append('after the last placement, one zero command: '
                               f'{node.reset_monitor()}')
        except (CaseError, gz_world.GzError) as failure:
            error = str(failure)
        finally:
            if self.post is not None:
                try:
                    self._remove_post(world)
                except gz_world.GzError as failure:
                    print(f'warning: {self.post} stays in the world: {failure}', file=sys.stderr)
        check_models(world, own, result)
        placements = result.numbers['placements']
        result.info.append(f'{sum(p["passed"] for p in placements)} of {len(placements)} '
                           'placements pass')
        result.error = error
        return result

    def _remove_post(self, world):
        if self.post is not None:
            world.remove(self.post)
            self.post = None

    def _circle_points(self, node):
        """Return how many points of the newest scans lie within the circle."""
        circle = self.robot.rotation_circle_radius
        return sum(1 for _, x, y in newest_points(node, self.robot) if math.hypot(x, y) <= circle)

    def _post_points(self, node, post):
        """Return the most points of the post within the circle in one lidar's newest scan."""
        circle = self.robot.rotation_circle_radius
        counts = {}
        for name, x, y in newest_points(node, self.robot):
            if math.hypot(x, y) <= circle and math.dist((x, y), post) <= POST_NEAR:
                counts[name] = counts.get(name, 0) + 1
        return max(counts.values(), default=0)

    def _turn(self, node):
        """
        Command ω +TURN_RATE, then -TURN_RATE, each for TURN_TIME at COMMAND_RATE, in sim time.

        Return [(stamp, ω)] of the commands sent.
        """
        each = round(TURN_TIME * COMMAND_RATE)
        rates = [TURN_RATE] * each + [-TURN_RATE] * each
        period = 1.0 / COMMAND_RATE
        sent = []
        due = node.now_s()
        while len(sent) < len(rates):
            if node.now_s() >= due:
                rate = rates[len(sent)]
                sent.append((node.publish_teleop(0.0, rate), rate))
                due += period
            if node.ctrl_c.pressed:
                raise Interrupted
            node.check_clock()
            rclpy.spin_once(node, timeout_sec=0.005)
        return sent

    def _placement(self, node, world, result, folder, own, bearing, height):
        """One placement: the last post goes, reset, the post comes, the turn; judge the bag."""
        label = f'{bearing:03d}_{height}'
        self._remove_post(world)
        x, y, yaw = node.pose2d()
        px, py = post_centre(self.robot, bearing)
        wx = x + px * math.cos(yaw) - py * math.sin(yaw)
        wy = y + px * math.sin(yaw) + py * math.cos(yaw)
        print(f'  {label}: the {POST_HEIGHTS[height]:.2f} m post at ({px:+.3f}, {py:+.3f}) m from '
              f'the robot (x {wx:.3f}, y {wy:.3f} in the world)')
        # The bag starts before the reset, so it shows the state go back to DO_NOTHING.
        bag = os.path.join(folder, label)
        node.start_recorder(bag, self.recorded)
        reset = node.reset_monitor()
        print(f'    reset: {reset}')
        name = f'{gz_world.TEST_BODY_PREFIX}post_{label}'
        world.create(name, gz_world.post_sdf(name, POST_RADIUS, POST_HEIGHTS[height]), wx, wy)
        self.post = name
        models = world.models()
        if models != sorted(own + [name]):
            raise CaseError(f"{label}: Gazebo's model list is not the world's own plus {name}: "
                            f'{len(models)} models')
        node.catch_up()
        node.wait_sim(SETTLE_TIME)
        # The monitor reads the same scans: once one lidar's newest scan shows MIN_POINTS of the
        # post, the monitor has at least its min_points.
        if not node.spin_until(lambda: self._post_points(node, (px, py)) >= MIN_POINTS,
                               POST_WAIT):
            raise CaseError(f'{label}: the post did not show in the newest scans within '
                            f'{POST_WAIT:g} s ({MIN_POINTS} points from one lidar)')
        sent = self._turn(node)
        print(f'    {len(sent)} turn commands from {sent[0][0]:.3f} s to {sent[-1][0]:.3f} s')
        node.wait_sim(TURN_END)
        node.stop_recorder(bag)
        if self.hold > 0.0:
            print(f'    holding the post for {self.hold:g} s: look at it in RViz')
            node.spin_until(lambda: False, self.hold)
        self._judge(result, bag, node.get_namespace(), label, (bearing, height), (px, py),
                    (wx, wy), sent, reset)

    def _judge(self, result, bag, namespace, label, placement, post, post_world, sent, reset):
        """One placement's four checks, from its bag (plan S8a)."""
        prefix = namespace.rstrip('/') + '/'
        names = {prefix + topic: topic for topic in (TRUTH_TOPIC, 'cmd_vel', 'cmd_vel_mux',
                                                     STATE_TOPIC, FIELD_TOPIC)}
        truth, states, fields = [], [], []
        commands = {'cmd_vel': [], 'cmd_vel_mux': []}
        for topic, message, time_ns in bags.read(bag, list(names)):
            name = names[topic]
            received = time_ns * 1e-9          # the bag's clock: sim time (--use-sim-time)
            if name == TRUTH_TOPIC:
                pose = message.pose.pose
                truth.append((rh.stamp_to_seconds(message.header.stamp), pose.position.x,
                              pose.position.y, rh.yaw_of(pose.orientation)))
            elif name == STATE_TOPIC:
                states.append((received, message.action_type, message.polygon_name))
            elif name == FIELD_TOPIC:
                fields.append((received, len(message.polygon.points)))
            else:
                commands[name].append((received, rh.stamp_to_seconds(message.header.stamp),
                                       message.twist.linear.x, message.twist.angular.z))
        first = sent[0][0]

        # 1. twist_mux passes the turn on (same stamp, same ω); the base gets no turn.
        on_mux = {stamp: w for _, stamp, _, w in commands['cmd_vel_mux']}
        carried = sum(1 for stamp, w in sent if on_mux.get(stamp) == w)
        out = commands['cmd_vel']
        moving = [command for command in out if command[2] != 0.0 or command[3] != 0.0]
        if not out:
            out_text = 'silent'
        elif not moving:
            out_text = f'{len(out)} messages, all zero'
        else:
            out_text = (f'{len(out)} messages, {len(moving)} not zero (ω up to '
                        f'{max(abs(command[3]) for command in moving):.2f} rad/s)')
        checks = [Check(
            f'{label}: cmd_vel_mux carries the turn while cmd_vel stays zero or silent',
            carried == len(sent) and not moving,
            f'{carried} of the {len(sent)} turn commands on cmd_vel_mux; cmd_vel {out_text}')]

        # 2. One STOP of the fields, none for a late scan.
        stops = [state for state in states if state[1] == CollisionMonitorState.STOP]
        field_stops = [state for state in stops if state[2] == FIELDS_POLYGON]
        delay = field_stops[0][0] - first if field_stops else None
        sequence = ', '.join(navigation_eval.state_text(state) for state in states) or 'none'
        checks.append(Check(
            f'{label}: one STOP {FIELDS_POLYGON!r} state message, no other STOP (such as '
            f'{INVALID_SOURCE!r})',
            len(field_stops) == 1 and len(stops) == 1,
            f'{len(field_stops)} STOP {FIELDS_POLYGON!r}' +
            (f' {delay:.3f} s after the first turn command' if delay is not None else '') +
            f'; the state messages: {sequence}'))

        # 3 and 4. Ground truth from the first turn command on.
        before = [pose for pose in truth if pose[0] <= first]
        after = [pose for pose in truth if pose[0] >= first]
        reference = before[-1] if before else (truth[0] if truth else None)
        turned = least = None
        if reference is not None and after:
            turned = math.degrees(max(abs(rh.wrap_angle(pose[3] - reference[3]))
                                      for pose in after))

            def clearance(pose):
                _, x, y, yaw = pose
                dx, dy = post_world[0] - x, post_world[1] - y
                c, s = math.cos(yaw), math.sin(yaw)
                return outline_gap(self.robot, c * dx + s * dy, -s * dx + c * dy) - POST_RADIUS
            least = min(clearance(pose) for pose in after)
        span = f'over {after[-1][0] - first:.2f} s from the first turn command' if after else ''
        no_truth = 'no ground truth after the first turn command'
        checks.append(Check(
            f'{label}: ground-truth yaw changes by at most {YAW_LIMIT:g} deg',
            turned is not None and turned <= YAW_LIMIT,
            f'{turned:.3f} deg {span}' if turned is not None else no_truth))
        checks.append(Check(
            f'{label}: the outline at the ground-truth pose stays clear of the post',
            least is not None and least > 0.0,
            f'{least:.4f} m at the least {span}' if least is not None else no_truth))
        result.checks.extend(checks)

        counts = scan_counts(bag, namespace, self.robot, post, since=first)
        seen = ', '.join(f'{name} {found.span(found.post)}' for name, found in counts.items())
        during = [size for received, size in fields if received >= first]
        sizes = ', '.join(str(size) for size in sorted(set(during))) or 'none'
        result.info.append(
            f'{label}: reset {reset}; the post\'s points in the circle per scan from the first '
            f'turn command on: {seen}; {FIELD_TOPIC}: {len(during)} polygons of {sizes} points')
        passed = all(check.passed for check in checks)
        print(f'    {label}: {"PASS" if passed else "FAIL"} (STOP ' +
              (f'{delay:.3f} s after the first turn command' if delay is not None else 'none') +
              (f', yaw {turned:.3f} deg' if turned is not None else '') +
              (f', clearance {least:.4f} m' if least is not None else '') + ')')
        result.numbers['placements'].append({
            'bearing_deg': placement[0], 'height': placement[1],
            'post_m': [round(v, 4) for v in post],
            'post_world_m': [round(v, 4) for v in post_world],
            'bag': bag, 'passed': passed, 'reset': reset, 'turn_commands': len(sent),
            'on_mux': carried, 'cmd_vel_messages': len(out), 'cmd_vel_not_zero': len(moving),
            'states': [navigation_eval.state_text(state) for state in states],
            'stop_after_s': round(delay, 4) if delay is not None else None,
            'yaw_change_deg': round(turned, 4) if turned is not None else None,
            'clearance_m': round(least, 4) if least is not None else None,
            'least_by_lidar': {name: min(found.post) if found.post else 0
                               for name, found in counts.items()},
            'scans_by_lidar': {name: len(found.post) for name, found in counts.items()},
            'field_points': sorted(set(during))})

    def headline(self, result):
        """Return (parts, numbers) of the summary table: the STOP's delay, the yaw, the gap."""
        placements = result.numbers.get('placements') or []
        passed = sum(1 for p in placements if p['passed'])
        delays = _present(p['stop_after_s'] for p in placements)
        yaws = _present(p['yaw_change_deg'] for p in placements)
        gaps = _present(p['clearance_m'] for p in placements)
        parts = []
        if delays:
            parts.append(f'STOP {_ms(min(delays))}-{_ms(max(delays))} ms after the first turn '
                         'command')
        if yaws:
            parts.append(f'yaw at most {max(yaws):.3f} deg (limit {YAW_LIMIT:g})')
        if gaps:
            parts.append(f'clearance at least {min(gaps):.4f} m')
        return f'{passed}/{len(placements)} placements', '; '.join(parts) or 'no placement'


# ----------------------------------------------------------------------------- boxes and fields


def box_corners(x, y, yaw, size=BOX_SIZE):
    """Return the world corners of a square box centred at (x, y) and turned by ``yaw``."""
    half = size / 2.0
    return to_world((x, y, yaw), [(half, half), (-half, half), (-half, -half), (half, -half)])


def _edges(polygon):
    """Return a polygon's edges as (start, end) pairs, the last one back to the first."""
    points = list(polygon)
    return list(zip(points, points[1:] + points[:1]))


def overlap(a, b):
    """
    Return True if two convex polygons overlap or touch.

    The separating axis test: two convex polygons are apart exactly when their shadows on the
    normal of one of their edges do not meet. The fields, the outline and the box are all convex.
    """
    for polygon in (a, b):
        for (x1, y1), (x2, y2) in _edges(polygon):
            nx, ny = y2 - y1, x1 - x2
            shadow_a = [nx * x + ny * y for x, y in a]
            shadow_b = [nx * x + ny * y for x, y in b]
            if max(shadow_a) < min(shadow_b) or max(shadow_b) < min(shadow_a):
                return False
    return True


def _segment_distance(point, a, b):
    """Return the distance from a point to the segment from a to b."""
    (px, py), (ax, ay), (bx, by) = point, a, b
    dx, dy = bx - ax, by - ay
    length = dx * dx + dy * dy
    t = 0.0 if length == 0.0 else min(max(((px - ax) * dx + (py - ay) * dy) / length, 0.0), 1.0)
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def polygon_gap(a, b):
    """Return the distance between two convex polygons [m]: 0 if they overlap or touch."""
    if overlap(a, b):
        return 0.0
    return min(_segment_distance(point, p, q) for one, other in ((a, b), (b, a))
               for point in one for p, q in _edges(other))


def point_gap(polygon, x, y):
    """Return how far the point (x, y) lies outside a polygon [m]; 0 inside it."""
    if point_in(polygon, x, y):
        return 0.0
    return min(_segment_distance((x, y), p, q) for p, q in _edges(polygon))


def depth_in(field_points, box):
    """
    Return how far a box reaches into a field along x, the direction of travel [m].

    Both are polygons in the robot's frame. For a box ahead (its centre at x > 0): the field's
    front edge minus the box's near face; for a box behind, mirrored. Positive means that far
    inside the field, negative that far short of its edge.
    """
    field_x = [x for x, _ in field_points]
    box_x = [x for x, _ in box]
    if sum(box_x) > 0.0:
        return max(field_x) - min(box_x)
    return max(box_x) - min(field_x)


def entry_time(times, start, inside, resolution=ENTRY_RESOLUTION):
    """
    Return the first time from ``start`` on at which ``inside(t)`` holds, or None.

    inside() is tried at ``start`` and at each ground-truth time after it (50 Hz: 2 cm apart at
    1 m/s). Between the last time it fails and the first it holds, bisection on poses
    interpolated in time narrows the moment down to ``resolution`` seconds.
    """
    if inside(start):
        return start
    before = start
    for t in times[times > start]:
        t = float(t)
        if inside(t):
            low, high = before, t
            while high - low > resolution:
                middle = (low + high) / 2.0
                if inside(middle):
                    high = middle
                else:
                    low = middle
            return high
        before = t
    return None


def park_boxes(world, heights):
    """Create one box per height, parked under the floor; return {height: model name}."""
    boxes = {}
    for height in heights:
        name = f'{gz_world.TEST_BODY_PREFIX}box_{height}'
        world.create(name, gz_world.box_sdf(name, BOX_SIZE, BOX_HEIGHTS[height]), *BOX_PARKED)
        boxes[height] = name
    return boxes


def remove_boxes(world, boxes):
    """Remove the boxes again; a box that cannot be removed is reported, not fatal."""
    for name in boxes.values():
        try:
            world.remove(name)
        except gz_world.GzError as failure:
            print(f'warning: {name} stays in the world: {failure}', file=sys.stderr)


def band_numbers(bands):
    """Return the bands as plain values for results.json."""
    return [{'band': band.name, 'linear': list(band.linear), 'angular': list(band.angular),
             'points': [list(point) for point in band.points]} for band in bands]


def measure_stop(bag, namespace, robot, bands, min_points, corners, start, appeared=False):
    """
    Measure from a case's bag how the robot stopped at a box (plan S8b); return a dict.

    ``corners`` is the box in the world, ``start`` the sim time from which on it counts: the
    first drive command (stopping) or the moment the box appeared (dropped_box, ``appeared``).
    The active field at a moment is the polygon of the band of the newest command on
    cmd_vel_mux received by then: the monitor picks its field by its input command
    (collision_monitor_node.cpp 492). Times are sim time, the bag's receive times and the
    ground truth's stamps.

    - entry: the first moment from ``start`` on at which the box overlaps the active field, the
      outline at the ground-truth pose (interpolated);
    - zero: the receive time of the first zero on cmd_vel from ``start`` on, and the trigger:
      the command on cmd_vel_mux with the same stamp, which the monitor turned into that zero;
    - the gaps between the outline and the box at each ground-truth pose from ``start`` on, and
      at the first pose after the zero at which the robot stands;
    - from the scans: per lidar the box's points in its newest scan before the zero; with
      ``appeared``, the first moment the newest scans held ``min_points`` of the box's points
      inside the active field, which is when the monitor can first see the box.
    """
    rec = navigation_eval.read_recording(bag, namespace)
    truth, out = rec.truth, rec.commands['cmd_vel']
    mux = rec.commands.get('mux')
    if mux is None:
        raise navigation_eval.BagError(f'{bag} has no {rec.topics["mux"]} messages')
    outline = robot.footprint_polygon()

    def pose_at(t):
        x, y, yaw = truth.at(t)
        return float(x), float(y), float(yaw)

    def band_at(t):
        index = int(np.searchsorted(mux.recv, t, side='right')) - 1
        if index < 0:
            return None
        return safety_fields.band_of(bands, float(mux.v[index]), float(mux.w[index]))

    def inside(t):
        band = band_at(t)
        return band is not None and overlap(band.points, to_robot(pose_at(t), corners))

    found = {'start': start}
    band = band_at(start)
    found['band_at_start'] = band.name if band is not None else None
    found['depth_at_start'] = (depth_in(band.points, to_robot(pose_at(start), corners))
                               if band is not None else None)
    entry = found['entry'] = entry_time(truth.t, start, inside)
    band = band_at(entry if entry is not None else start)
    found['band'] = band.name if band is not None else None
    speed = truth.speed()
    if entry is not None:
        found['speed_at_entry'] = float(np.interp(entry, truth.t, speed))
        found['gap_at_entry'] = polygon_gap(outline, to_robot(pose_at(entry), corners))
        # Where the box stood from the robot then: straight ahead or behind (y 0) and square
        # to it (0 degrees) as placed, unless the robot turned after the box was placed.
        (cx, cy), = to_robot(pose_at(entry), [(sum(x for x, _ in corners) / 4.0,
                                               sum(y for _, y in corners) / 4.0)])
        (x0, y0), (x1, y1) = corners[0], corners[1]
        box_yaw = math.atan2(y0 - y1, x0 - x1)
        found['box_at_entry'] = (cx, cy, math.degrees(rh.wrap_angle(box_yaw
                                                                     - pose_at(entry)[2])))

    # The first zero on cmd_vel, and the input the monitor made it of.
    zeros = np.nonzero(~out.moving & (out.recv >= start))[0]
    zero = found['zero'] = float(out.recv[zeros[0]]) if len(zeros) else None
    found['trigger'] = found['trigger_command'] = None
    if zero is not None:
        index = {key: i for i, key in enumerate(mux.stamp_key)}.get(out.stamp_key[zeros[0]])
        if index is not None:
            found['trigger'] = float(mux.recv[index])
            found['trigger_command'] = (float(mux.v[index]), float(mux.w[index]))
            found['monitor_delay'] = zero - found['trigger']
            if entry is not None:
                found['command_wait'] = found['trigger'] - entry
        if entry is not None:
            found['reaction'] = zero - entry
    found['delays'] = navigation_eval.monitor_delays(rec)[1]
    # The monitor's state messages from start on: it publishes one at each change.
    found['states'] = [state for state in rec.states if state[0] >= start]

    # The gaps: at every pose from start on, and once the robot stands after the zero.
    after = np.nonzero(truth.t >= start)[0]
    gaps = [polygon_gap(outline, to_robot((float(truth.x[i]), float(truth.y[i]),
                                           float(truth.yaw[i])), corners)) for i in after]
    if gaps:
        least = int(np.argmin(gaps))
        found['min_gap'], found['min_gap_time'] = gaps[least], float(truth.t[after[least]])
    if zero is not None:
        standing = np.nonzero((truth.t >= zero) & (speed < STAND_SPEED))[0]
        if len(standing):
            i = int(standing[0])
            found['stood'] = float(truth.t[i])
            found['stand_gap'] = polygon_gap(outline, to_robot(
                (float(truth.x[i]), float(truth.y[i]), float(truth.yaw[i])), corners))
            if entry is not None:
                steps = np.concatenate(([0.0], np.hypot(np.diff(truth.x), np.diff(truth.y))))
                travelled = np.cumsum(steps)
                found['stop_distance'] = float(travelled[i] - np.interp(entry, truth.t,
                                                                        travelled))

    # The scans round the stop.
    prefix = namespace.rstrip('/') + '/'
    lidars = {prefix + lidar.topic: lidar for lidar in robot.lidars}
    until = zero if zero is not None else float(truth.t[-1])
    newest, seen = {}, {lidar.name: 0 for lidar in robot.lidars}
    found['detected'] = None
    for topic, scan, time_ns in bags.read(bag, list(lidars), start_ns=int((start - 0.5) * 1e9),
                                          end_ns=int((until + 0.05) * 1e9)):
        lidar = lidars[topic]
        stamp, received = rh.stamp_to_seconds(scan.header.stamp), time_ns * 1e-9
        xs, ys = lidar.to_base(scan.ranges, scan.angle_min, scan.angle_increment)
        on_box = [(wx, wy) for wx, wy in to_world(pose_at(stamp), zip(xs, ys))
                  if point_gap(corners, wx, wy) <= BOX_NEAR]
        # As the monitor sees them when the scan arrives: moved to the robot's pose then
        # (base_shift_correction), in the field of the newest command by then.
        field_now = band_at(received)
        in_field = sum(1 for x, y in to_robot(pose_at(received), on_box)
                       if field_now is not None and point_in(field_now.points, x, y))
        if received <= until:
            seen[lidar.name] = len(on_box)
        if appeared and stamp >= start:
            newest[lidar.name] = in_field
            if found['detected'] is None and sum(newest.values()) >= max(min_points, 1):
                found['detected'] = received
                found['detected_by'] = dict(newest)
    found['box_points'] = seen
    return found


def stop_checks(label, found):
    """
    Return the four checks of a stop at a box (plan S8b): the reaction, the monitor's STOP,
    no contact and the gap once standing.
    """
    reaction, zero = found.get('reaction'), found.get('zero')
    if found.get('entry') is None:
        reaction_text = 'the box never entered the active field'
    elif zero is None:
        reaction_text = 'no zero on cmd_vel after the box entered the field'
    else:
        reaction_text = (f'{reaction:.3f} s: the trigger command came '
                         f'{found.get("command_wait", math.nan) * 1000:.0f} ms after the entry, '
                         f'the zero {found.get("monitor_delay", math.nan) * 1000:.0f} ms after '
                         'it')
    stops = [state for state in found['states'] if state[1] == CollisionMonitorState.STOP]
    first = stops[0] if stops else None
    invalid = [state for state in stops if state[2] == INVALID_SOURCE]
    monitor_made_it = found.get('trigger_command') is not None and \
        any(abs(value) > 1e-6 for value in found['trigger_command'])
    with_zero = first is not None and zero is not None and abs(first[0] - zero) <= 0.05
    states = ', '.join(f'{navigation_eval.state_text(state)} at +{state[0] - found["start"]:.3f} s'
                       for state in found['states']) or 'none'
    least, stand_gap = found.get('min_gap'), found.get('stand_gap')
    return [
        Check(f'{label}: the box in the active field to the first zero on cmd_vel within '
              f'{REACTION_LIMIT:g} s (sim time)',
              reaction is not None and reaction <= REACTION_LIMIT, reaction_text),
        Check(f'{label}: the monitor made the zero: STOP {FIELDS_POLYGON!r} with it, its input '
              f'not zero, no STOP for {INVALID_SOURCE!r}',
              first is not None and first[2] == FIELDS_POLYGON and with_zero and monitor_made_it
              and not invalid, f'the state messages: {states}'),
        Check(f'{label}: no contact: the outline stays clear of the box (ground truth)',
              least is not None and least > 0.0,
              f'{least:.4f} m at the least' if least is not None else 'no ground truth'),
        Check(f'{label}: a gap of at least {GAP_LIMIT:g} m once the robot stands',
              stand_gap is not None and stand_gap >= GAP_LIMIT,
              f'{stand_gap:.4f} m' if stand_gap is not None else 'it never stood after the zero'),
    ]


def case_numbers(found):
    """Return a stop's numbers for results.json and the table, rounded."""
    def rounded(key, digits=4):
        value = found.get(key)
        return None if value is None else round(value, digits)
    delays = found['delays']
    return {
        'band': found.get('band'), 'band_at_start': found.get('band_at_start'),
        'depth_at_start_m': rounded('depth_at_start'),
        'entry_s': rounded('entry'), 'speed_at_entry_mps': rounded('speed_at_entry', 3),
        'gap_at_entry_m': rounded('gap_at_entry'), 'zero_s': rounded('zero'),
        'reaction_s': rounded('reaction'), 'command_wait_s': rounded('command_wait'),
        'monitor_delay_s': rounded('monitor_delay'),
        'trigger_command': found.get('trigger_command'),
        'detected_s': rounded('detected'), 'detected_by': found.get('detected_by'),
        'monitor_delay_median_s': round(float(np.median(delays)), 4) if len(delays) else None,
        'monitor_delay_max_s': round(float(np.max(delays)), 4) if len(delays) else None,
        'monitor_delays': len(delays),
        'states': [[round(state[0], 4), navigation_eval.state_text(state)]
                   for state in found['states']],
        'box_at_entry': (None if found.get('box_at_entry') is None
                         else [round(value, 4) for value in found['box_at_entry']]),
        'stood_s': rounded('stood'), 'stop_distance_m': rounded('stop_distance'),
        'stand_gap_m': rounded('stand_gap'), 'min_gap_m': rounded('min_gap'),
        'box_points': found.get('box_points'),
    }


def _ms(value):
    return '-' if value is None else f'{value * 1000:.0f}'


def _m(value, digits=3):
    return '-' if value is None else f'{value:.{digits}f}'


def _present(values):
    """Return the values that are not None, as a list."""
    return [value for value in values if value is not None]


def stop_headline(cases):
    """Return the summary table's numbers of stops at a box: the reactions and the gaps."""
    reactions = _present(case.get('reaction_s') for case in cases)
    standing = _present(case.get('stand_gap_m') for case in cases)
    least = _present(case.get('min_gap_m') for case in cases)
    parts = []
    if reactions:
        parts.append(f'reaction {_ms(min(reactions))} to {_ms(max(reactions))} ms (limit '
                     f'{_ms(REACTION_LIMIT)})')
    if standing:
        parts.append(f'gap standing at least {min(standing):.3f} m (limit {GAP_LIMIT:g})')
    if least:
        parts.append(f'least gap {min(least):.3f} m')
    return ', '.join(parts) or 'no case'


def print_table(title, rows):
    """
    Print one line per case: how fast it stopped, and where.

    The reaction runs from the box in the active field to the first zero on cmd_vel: the wait
    for the monitor's next input command (which, for a dropped box, holds the wait for a scan
    that shows it: "seen"), then the monitor's own delay. All times are sim time.
    """
    def delays(row):
        return f'{_ms(row.get("monitor_delay_median_s"))}/{_ms(row.get("monitor_delay_max_s"))}'
    columns = (   # (heading, cell of a row); the first two left-aligned
        ('case', lambda row: row['label']),
        ('band', lambda row: str(row.get('band'))),
        ('v [m/s]', lambda row: _m(row.get('speed_at_entry_mps'), 2)),
        ('seen [ms]', lambda row: _ms(row.get('scan_wait_s'))),
        ('reaction [ms]', lambda row: _ms(row.get('reaction_s'))),
        ('command [ms]', lambda row: _ms(row.get('command_wait_s'))),
        ('monitor [ms]', lambda row: _ms(row.get('monitor_delay_s'))),
        ('med/max [ms]', delays),
        ('stop [m]', lambda row: _m(row.get('stop_distance_m'), 2)),
        ('gap [m]', lambda row: _m(row.get('stand_gap_m'))),
        ('least [m]', lambda row: _m(row.get('min_gap_m'))),
        ('', lambda row: 'PASS' if row.get('passed') else 'FAIL'),
    )
    cells = [[cell(row) for _, cell in columns] for row in rows]
    widths = [max([len(heading)] + [len(line[i]) for line in cells])
              for i, (heading, _) in enumerate(columns)]

    def line(values):
        return '  ' + ' '.join(value.ljust(width) if i < 2 else value.rjust(width)
                               for i, (value, width) in enumerate(zip(values, widths)))
    print(f'\n{title}: v is the speed as the box entered the field; med/max the monitor\'s '
          'delay over the whole case; stop the distance from the entry to standing; gap once '
          'standing, least the smallest gap at any time (ground truth)')
    print(line([heading for heading, _ in columns]))
    print('  ' + '-' * (sum(widths) + len(widths) - 1))
    for values in cells:
        print(line(values))


class Stopping:
    """
    The robot drives straight at a box: the collision monitor must stop it short (S8b).

    Four commanded speeds, each the top of a band (slow, aisle, fast, reverse), at a box 1.70 m
    tall and one 0.20 m tall, STOP_RUNS runs of each: 16 cases.
    """

    name = 'stopping'
    stage = 'S8b'
    summary = (f'drive at 0.3, 0.5 and 1.0 m/s forward and 0.3 m/s back at a {BOX_SIZE:.2f} m '
               f'box, 1.70 m and 0.20 m tall, {STOP_RUNS} runs: the field entry to the first '
               f'zero on cmd_vel within {REACTION_LIMIT:g} s, no contact, a gap of '
               f'{GAP_LIMIT:g} m')
    needs_nav2 = True

    def __init__(self, args):
        self.robot = robot_config.load()       # ValueError: a usage error, before ROS starts
        self.base = robot_config.load_base(self.robot)
        drive = rh.diff_drive_parameters()['linear']['x']
        # How fast the base speeds up (controllers.yaml): teleop commands pass no smoother.
        self.acceleration = {1: float(drive['max_acceleration']),
                             -1: -float(drive['max_acceleration_reverse'])}
        self.world_name = args.world
        self.hold = args.hold
        if args.empty:
            raise ValueError('--empty is for coverage only')
        speeds = args.speed or list(STOP_SPEEDS)
        wrong = [speed for speed in speeds if speed == 0.0
                 or not self.base.min_velocity <= speed <= self.base.max_velocity]
        if wrong:
            raise ValueError(f'stopping: --speed {wrong[0]:g} is zero or beyond the base\'s '
                             f'limits, {self.base.min_velocity:g} to {self.base.max_velocity:g} '
                             'm/s')
        self.speeds = list(dict.fromkeys(speeds))
        self.heights = [name for name in BOX_HEIGHTS if not args.height or name in args.height]
        if args.runs is not None and args.runs < 1:
            raise ValueError('--runs must be 1 or more')
        self.runs = args.runs or STOP_RUNS
        self.scan_topics = tuple(lidar.topic for lidar in self.robot.lidars)
        self.recorded = (TRUTH_TOPIC, 'cmd_vel', 'cmd_vel_mux', TELEOP_TOPIC, STATE_TOPIC,
                         FIELD_TOPIC, *self.scan_topics)

    def run(self, node, folder):
        """Run the cases with ``node`` (Scenarios); the bags go into the folder ``folder``."""
        result = CaseResult(self.name, bag=folder)
        world, own = open_world(self.world_name, result)
        if node.speed() > STAND_SPEED:
            raise CaseError(f'the robot drives {node.speed():.2f} m/s: {self.name} needs it '
                            'standing (no goal, no teleop)')
        node.watch_monitor()
        node.watch_commands()
        bands, min_points = node.monitor_bands()
        home = node.pose2d()
        print(f'\n{self.name}: each case starts where the robot stands now, x {home[0]:.2f}, '
              f'y {home[1]:.2f}, yaw {math.degrees(home[2]):.1f} deg (Nav2 drives it back); a '
              f'{BOX_SIZE:.2f} m box, ' +
              ', '.join(f'{name} {BOX_HEIGHTS[name]:.2f} m' for name in self.heights) +
              f'; speeds {", ".join(f"{speed:+.1f}" for speed in self.speeds)} m/s; '
              f'{self.runs} run{"s" if self.runs > 1 else ""}')
        os.makedirs(folder, exist_ok=True)
        result.numbers.update(home=[round(value, 4) for value in home],
                              bands=band_numbers(bands), min_points=min_points, cases=[])
        boxes, error = {}, ''
        try:
            boxes = park_boxes(world, self.heights)
            for run in range(1, self.runs + 1):
                for height in self.heights:
                    for speed in self.speeds:
                        self._case(node, world, result, folder, (bands, min_points), home,
                                   boxes[height], speed, height, run)
            print(f'  back to the start: {node.go_to(home, "the end")}')
        except (CaseError, gz_world.GzError) as failure:
            error = str(failure)
        except navigation_eval.BagError as failure:
            error = f'cannot judge the bag: {failure}'
        finally:
            remove_boxes(world, boxes)
        check_models(world, own, result)
        cases = result.numbers['cases']
        result.info.append(f'{sum(case["passed"] for case in cases)} of {len(cases)} cases pass')
        print_table(f'{self.name}: {len(cases)} cases', cases)
        result.error = error
        return result

    def headline(self, result):
        """Return (parts, numbers) of the summary table: the reactions and the gaps."""
        cases = result.numbers.get('cases') or []
        passed = sum(1 for case in cases if case['passed'])
        return f'{passed}/{len(cases)} cases', stop_headline(cases)

    def _case(self, node, world, result, folder, monitor, home, box, speed, height, run):
        """One case: back to the start, the box ahead or behind, the drive; judge the bag."""
        bands, min_points = monitor
        direction = 1 if speed > 0.0 else -1
        label = f'{"forward" if direction > 0 else "reverse"}_{abs(speed):.1f}_{height}_{run}'
        how = node.go_to(home, f'{label}: back to the start')
        band = safety_fields.band_of(bands, speed, 0.0)
        if band is None:
            raise CaseError(f'{label}: no band of the monitor holds {speed:g} m/s')
        xs = [x for x, _ in band.points]
        half_width = max(abs(y) for _, y in band.points)
        # How far the field reaches past the outline in the direction of travel, then the
        # run-up: speeding up at the base's acceleration and STEADY_TIME at the speed.
        reach = (max(xs) if direction > 0 else -min(xs)) - self.robot.half_length
        distance = (reach + speed ** 2 / (2.0 * self.acceleration[direction])
                    + abs(speed) * STEADY_TIME + RUN_UP_MARGIN)    # outline to the box
        x, y, yaw = node.pose2d()
        along = direction * (self.robot.half_length + distance + BOX_SIZE / 2.0)
        bx, by = x + along * math.cos(yaw), y + along * math.sin(yaw)
        corners = box_corners(bx, by, yaw)
        # The floor the robot and its field cross must be clear in the newest scans.
        near = self.robot.half_length
        far = self.robot.half_length + distance + BOX_SIZE + CORRIDOR_MARGIN
        crowded = sum(1 for _, px, py in newest_points(node, self.robot)
                      if near <= direction * px <= far
                      and abs(py) <= half_width + CORRIDOR_MARGIN)
        side = 'ahead' if direction > 0 else 'behind'
        if crowded:
            raise CaseError(f'{label}: {crowded} points of the newest scans lie on the '
                            f'{far:.1f} m {side} that the drive needs: stopping needs open '
                            'floor (plan: x:=16 y:=6 yaw:=0)')
        print(f'  {label}: {how}; {speed:+.1f} m/s selects {band.name}, which reaches '
              f'{reach:.2f} m past the outline; the box {distance:.2f} m {side} (x {bx:.3f}, '
              f'y {by:.3f})')
        world.set_pose(box, bx, by, 0.0, yaw)
        node.catch_up()
        bag = os.path.join(folder, label)
        node.start_recorder(bag, self.recorded)
        try:
            reset = node.reset_monitor()
            sent, ended = self._drive(node, speed, corners, distance)
            node.wait_sim(END_TIME)
        finally:
            node.stop_recorder(bag)
        if self.hold > 0.0:
            print(f'    holding the box for {self.hold:g} s: look at it in RViz')
            node.spin_until(lambda: False, self.hold)
        world.set_pose(box, *BOX_PARKED)
        node.catch_up()
        start = sent[0][0]
        found = measure_stop(bag, node.get_namespace(), self.robot, bands, min_points, corners,
                             start)
        checks = stop_checks(label, found)
        result.checks.extend(checks)
        numbers = case_numbers(found)
        passed = all(check.passed for check in checks)
        result.numbers['cases'].append({
            'label': label, 'speed_mps': speed, 'height': height, 'run': run, 'bag': bag,
            'box_m': [round(bx, 4), round(by, 4), round(yaw, 4)],
            'box_distance_m': round(distance, 4), 'reset': reset, 'drive_end': ended,
            'commands': len(sent), 'start_s': round(start, 4), 'passed': passed, **numbers})
        seen = ', '.join(f'{name} {count}' for name, count in found['box_points'].items())
        print(f'    {label}: {"PASS" if passed else "FAIL"} ({ended}; {numbers["band"]}: '
              f'entry at {_m(numbers["speed_at_entry_mps"], 2)} m/s, first zero '
              f'{_ms(numbers["reaction_s"])} ms later = command {_ms(numbers["command_wait_s"])}'
              f' + monitor {_ms(numbers["monitor_delay_s"])} ms; stood '
              f'{_m(numbers["stop_distance_m"])} m on, gap {_m(numbers["stand_gap_m"])} m; '
              f'the box\'s points in the last scans: {seen})')

    def _drive(self, node, speed, corners, distance):
        """
        Command ``speed`` straight on cmd_vel_teleop at COMMAND_RATE until the robot has stood
        for STAND_HOLD after driving, then zeros for ZERO_TIME; return ([(stamp, v)], how).

        The box has no collision, so a robot the monitor does not stop would drive through it:
        once the outline reaches the box at the ground-truth pose, or the drive outlasts its
        run-up by DRIVE_SLACK, the tool sends zeros at once and says so.
        """
        outline = self.robot.footprint_polygon()
        period = 1.0 / COMMAND_RATE
        started = node.now_s()
        direction = 1 if speed > 0.0 else -1
        limit = (started + abs(speed) / self.acceleration[direction] + distance / abs(speed)
                 + DRIVE_SLACK)
        sent, moved, still, ended, zeros_until = [], False, None, None, None
        truth = None
        due = started
        while True:
            now = node.now_s()
            if ended is None and node.truth is not truth:
                truth = node.truth             # judged at each new ground-truth pose (50 Hz)
                ground = node.speed()
                moved = moved or ground >= MOVING_SHARE * abs(speed)
                if moved and ground < STAND_SPEED:
                    still = now if still is None else still
                else:
                    still = None
                if still is not None and now - still >= STAND_HOLD:
                    ended = 'stood'
                elif polygon_gap(outline, to_robot(node.pose2d(), corners)) <= 0.0:
                    ended = 'the outline reached the box: zeros sent at once'
                elif now > limit:
                    ended = f'still driving after {now - started:.1f} s: zeros sent'
                if ended is not None:
                    zeros_until = now + ZERO_TIME
            elif ended is not None and now >= zeros_until:
                break
            if now >= due:
                v = speed if ended is None else 0.0
                sent.append((node.publish_teleop(v, 0.0), v))
                due += period
            if node.ctrl_c.pressed:
                raise Interrupted
            node.check_clock()
            rclpy.spin_once(node, timeout_sec=0.005)
        return sent, ended


class DroppedBox:
    """
    During a Nav2 goal a box appears in the robot's way, inside the active field or beyond it.

    Two places (DROP_PLACES: the open floor at 1.0 m/s, aisle 4 at 0.5 m/s), the 1.70 m and the
    0.20 m box, inside and beyond: 8 cases.
    """

    name = 'dropped_box'
    stage = 'S8b'
    summary = (f'during a goal a {BOX_SIZE:.2f} m box, 1.70 m or 0.20 m tall, appears '
               f'{DROP_INSIDE:g} m inside the active field (open floor 1.0 m/s, aisle 0.5 m/s): '
               f'the first zero within {REACTION_LIMIT:g} s, no contact, a gap of '
               f'{GAP_LIMIT:g} m; or {DROP_BEYOND:g} m beyond it: no contact')
    needs_nav2 = True

    def __init__(self, args):
        self.robot = robot_config.load()       # ValueError: a usage error, before ROS starts
        self.world_name = args.world
        self.hold = args.hold
        if args.empty:
            raise ValueError('--empty is for coverage only')
        speeds = args.speed or sorted(DROP_PLACES, reverse=True)
        wrong = [speed for speed in speeds if speed not in DROP_PLACES]
        if wrong:
            raise ValueError('dropped_box: --speed must be ' +
                             ' or '.join(f'{speed:g} ({DROP_PLACES[speed].name})'
                                         for speed in sorted(DROP_PLACES, reverse=True)) +
                             f', not {wrong[0]:g}')
        self.places = [DROP_PLACES[speed] for speed in dict.fromkeys(speeds)]
        self.goals = {place.name: (load_location(place.goal) if isinstance(place.goal, str)
                                   else place.goal) for place in self.places}
        self.heights = [name for name in BOX_HEIGHTS if not args.height or name in args.height]
        self.where = list(dict.fromkeys(args.appear or DROP_WHERE))
        if args.runs is not None and args.runs < 1:
            raise ValueError('--runs must be 1 or more')
        self.runs = args.runs or 1
        self.scan_topics = tuple(lidar.topic for lidar in self.robot.lidars)
        self.recorded = (TRUTH_TOPIC, 'cmd_vel', 'cmd_vel_mux', 'cmd_vel_smoothed', TELEOP_TOPIC,
                         STATE_TOPIC, FIELD_TOPIC, 'navigate_to_pose/_action/status', 'plan',
                         *self.scan_topics)

    def run(self, node, folder):
        """Run the cases with ``node`` (Scenarios); the bags go into the folder ``folder``."""
        result = CaseResult(self.name, bag=folder)
        world, own = open_world(self.world_name, result)
        if node.speed() > STAND_SPEED:
            raise CaseError(f'the robot drives {node.speed():.2f} m/s: {self.name} needs it '
                            'standing (no goal, no teleop)')
        node.watch_monitor()
        node.watch_commands()
        bands, min_points = node.monitor_bands()
        home = node.pose2d()
        print(f'\n{self.name}: ' + '; '.join(f'{place.name}: {place.text}'
                                             for place in self.places) +
              f'; a {BOX_SIZE:.2f} m box, ' +
              ', '.join(f'{name} {BOX_HEIGHTS[name]:.2f} m' for name in self.heights) +
              f', appearing {" or ".join(self.where)}')
        os.makedirs(folder, exist_ok=True)
        result.numbers.update(home=[round(value, 4) for value in home],
                              bands=band_numbers(bands), min_points=min_points, cases=[])
        boxes, error = {}, ''
        try:
            boxes = park_boxes(world, self.heights)
            for run in range(1, self.runs + 1):
                for place in self.places:
                    for height in self.heights:
                        for where in self.where:
                            self._case(node, world, result, folder, (bands, min_points),
                                       place, boxes[height], height, where, run)
            print(f'  back to where it started: {node.go_to(home, "the end")}')
        except (CaseError, gz_world.GzError) as failure:
            error = str(failure)
        except navigation_eval.BagError as failure:
            error = f'cannot judge the bag: {failure}'
        finally:
            remove_boxes(world, boxes)
        check_models(world, own, result)
        cases = result.numbers['cases']
        result.info.append(f'{sum(case["passed"] for case in cases)} of {len(cases)} cases pass')
        print_table(f'{self.name}: {len(cases)} cases (beyond: no stop needed, the gaps count)',
                    cases)
        result.error = error
        return result

    def headline(self, result):
        """Return (parts, numbers) of the summary table: inside, the stops; beyond, the gaps."""
        cases = result.numbers.get('cases') or []
        passed = sum(1 for case in cases if case['passed'])
        inside = [case for case in cases if case['where'] == 'inside']
        beyond = _present(case.get('min_gap_m') for case in cases if case['where'] == 'beyond')
        parts = []
        if inside:
            parts.append(f'inside: {stop_headline(inside)}')
        if beyond:
            parts.append(f'beyond: least gap {min(beyond):.3f} m (contact would be 0)')
        return f'{passed}/{len(cases)} cases', '; '.join(parts) or 'no case'

    def _case(self, node, world, result, folder, monitor, place, box, height, where, run):
        """One case: to the start, the goal, the box at speed, the watch; judge the bag."""
        bands, min_points = monitor
        label = f'{place.name}_{height}_{where}' + (f'_{run}' if self.runs > 1 else '')
        goal = self.goals[place.name]
        band = safety_fields.band_of(bands, place.speed, 0.0)
        if band is None:
            raise CaseError(f'{label}: no band of the monitor holds {place.speed:g} m/s')
        how = node.go_to(place.start, f'{label}: to the start')
        bag = os.path.join(folder, label)
        node.start_recorder(bag, self.recorded)
        try:
            reset = node.reset_monitor()
            result_future = node.send_goal(*goal)
            started = node.now_s()
            timeout = goal_timeout(math.dist(node.position(), goal[:2]))
            print(f'  {label}: {how}; the goal ({goal[0]:.2f}, {goal[1]:.2f}) accepted at '
                  f'{started:.3f} s; the box appears once the robot drives '
                  f'{TRIGGER_SHARE * place.speed:.2f} m/s or more in {band.name}')
            x0, x1, y0, y1 = place.window

            def driving():
                command = node.newest_mux
                if command is None:
                    return False
                v, w = command.twist.linear.x, command.twist.angular.z
                x, y, yaw = node.pose2d()
                return (x0 <= x <= x1 and y0 <= y <= y1
                        and node.speed() >= TRIGGER_SHARE * place.speed
                        and abs(w) <= STRAIGHT_RATE
                        and abs(rh.wrap_angle(yaw - goal[2])) <= STRAIGHT_HEADING
                        and safety_fields.band_of(bands, v, w) is band)

            def ready():
                node.check_clock()
                return result_future.done() or node.now_s() - started > timeout or driving()
            node.spin_until(ready, timeout * 3 + 60.0)
            if not driving():
                node.cancel_goal()
                raise CaseError(f'{label}: the robot never drove '
                                f'{TRIGGER_SHARE * place.speed:.2f} m/s or more straight in the '
                                f'{band.name} band with its centre in x {x0:g}-{x1:g}, '
                                f'y {y0:g}-{y1:g}: no box')
            # The robot's pose when the box appears: the newest ground truth moved on by its
            # speed to the current sim time (it is up to 20 ms old), plus DROP_LEAD.
            node.refresh()
            truth = node.truth
            x, y, yaw = node.pose2d()
            v, w = node.speed(), truth.twist.twist.angular.z
            ahead = node.now_s() - rh.stamp_to_seconds(truth.header.stamp) + DROP_LEAD
            x, y = x + v * math.cos(yaw) * ahead, y + v * math.sin(yaw) * ahead
            yaw += w * ahead
            front = max(px for px, _ in band.points)        # the field's front edge
            near = front - DROP_INSIDE if where == 'inside' else front + DROP_BEYOND
            along = near + BOX_SIZE / 2.0
            bx, by = x + along * math.cos(yaw), y + along * math.sin(yaw)
            corners = box_corners(bx, by, yaw)
            appear = node.now_s()          # the box stands from Gazebo's next step on
            asked = time.monotonic()
            world.set_pose(box, bx, by, 0.0, yaw)
            placing = time.monotonic() - asked     # the request and pose/info's confirmation
            node.catch_up()
            print(f'    the box appears at {appear:.3f} s, {near:.2f} m ahead of base_footprint '
                  f'(x {bx:.3f}, y {by:.3f}); the robot at {v:.2f} m/s')
            # Watch: until the goal ends, WATCH_TIME passes, or the outline reaches the box.
            outline = self.robot.footprint_polygon()
            end = appear + WATCH_TIME[where]
            touched = []

            def watched():
                node.check_clock()
                if polygon_gap(outline, to_robot(node.pose2d(), corners)) <= 0.0:
                    touched.append(node.now_s())
                    return True
                return result_future.done() or node.now_s() >= end
            node.spin_until(watched, WATCH_TIME[where] * 20.0 + CLOCK_TIMEOUT)
            if result_future.done():
                response = result_future.result()
                status = STATUS_NAMES.get(response.status, f'STATUS_{response.status}')
                node.goal_handle = None
            else:
                status = 'cancelled by the tool' + (' (contact)' if touched else '')
                node.cancel_goal()
            node.wait_standing()
            node.wait_sim(END_TIME)
        finally:
            node.stop_recorder(bag)
        if self.hold > 0.0:
            print(f'    holding the box for {self.hold:g} s: look at it in RViz')
            node.spin_until(lambda: False, self.hold)
        world.set_pose(box, *BOX_PARKED)
        node.catch_up()
        found = measure_stop(bag, node.get_namespace(), self.robot, bands, min_points, corners,
                             appear, appeared=True)
        numbers = case_numbers(found)
        depth = found['depth_at_start']
        target = DROP_INSIDE if where == 'inside' else -DROP_BEYOND
        placed = (depth is not None and abs(depth - target) <= DEPTH_TOLERANCE
                  and (depth > 0.0) == (where == 'inside'))
        checks = [Check(
            f'{label}: the box appeared {abs(target):g} m {"inside" if target > 0 else "beyond"} '
            f'the {band.name} field (within {DEPTH_TOLERANCE:g} m)',
            placed and found['band_at_start'] == band.name,
            f'{depth:+.4f} m into the {found["band_at_start"]} field at the ground-truth pose'
            if depth is not None else 'no command on cmd_vel_mux before it')]
        if where == 'inside':
            checks += stop_checks(label, found)
        else:
            least = found.get('min_gap')
            checks.append(Check(
                f'{label}: no contact: the outline stays clear of the box (ground truth)',
                least is not None and least > 0.0,
                f'{least:.4f} m at the least' if least is not None else 'no ground truth'))
        result.checks.extend(checks)
        passed = all(check.passed for check in checks)
        scan_wait = (None if found.get('detected') is None else found['detected'] - appear)
        result.numbers['cases'].append({
            'label': label, 'place': place.name, 'speed_mps': place.speed, 'height': height,
            'where': where, 'run': run, 'bag': bag, 'appear_s': round(appear, 4),
            'set_pose_wall_s': round(placing, 3),
            'box_m': [round(bx, 4), round(by, 4), round(yaw, 4)], 'reset': reset,
            'goal': [round(value, 4) for value in goal], 'goal_status': status,
            'scan_wait_s': None if scan_wait is None else round(scan_wait, 4),
            'passed': passed, **numbers})
        seen = ', '.join(f'{name} {count}' for name, count in found['box_points'].items())
        stops = sum(1 for state in found['states'] if state[1] == CollisionMonitorState.STOP)
        print(f'    {label}: {"PASS" if passed else "FAIL"} (appeared '
              f'{_m(depth)} m into {found["band_at_start"]}; seen {_ms(scan_wait)} ms later; '
              f'first zero {_ms(numbers["reaction_s"])} ms after the entry ({numbers["band"]}) = '
              f'command {_ms(numbers["command_wait_s"])} + monitor '
              f'{_ms(numbers["monitor_delay_s"])} ms; '
              f'{stops} STOP; stood with gap {_m(numbers["stand_gap_m"])} m, least '
              f'{_m(numbers["min_gap_m"])} m; goal {status}; the box\'s points in the last '
              f'scans: {seen})')


CASES = {case.name: case for case in (MuxOverride, Coverage, TurnInPlace, Stopping, DroppedBox)}


# ----------------------------------------------------------------------------- the command


def _parser():
    parser = argparse.ArgumentParser(
        prog='safety_scenarios',
        description='Drive the robot into safety situations in Gazebo and judge each case from '
                    'its own bag (a test tool; every case but coverage needs '
                    'navigation:=true).',
        epilog='Exit codes: 0 every case passes; 1 a case fails or cannot run; 2 a usage error; '
               '130 Ctrl-C.')
    parser.add_argument('cases', nargs='*', metavar='CASE',
                        help=f'the cases to run, in order: {", ".join(CASES)}')
    parser.add_argument('--all', action='store_true',
                        help=f'run every case, in the order {", ".join(ALL_ORDER)}, on one launch '
                             'with the robot standing on open floor (x:=16 y:=6 yaw:=0), and end '
                             'with a summary table')
    parser.add_argument('--list', action='store_true', help='list the cases and exit')
    parser.add_argument('--goal', default=DEFAULT_GOAL, metavar='LOCATION',
                        help='mux_override: the goal, a named location of the location registry '
                             '(default %(default)s)')
    parser.add_argument('--bearing', type=int, action='append', choices=BEARINGS, metavar='DEG',
                        help='coverage, turn_in_place: only this bearing, degrees '
                             'counter-clockwise from straight ahead (0, 45, ... 315); repeat for '
                             'more (default all 8)')
    parser.add_argument('--height', action='append', choices=sorted(POST_HEIGHTS),
                        help='coverage, turn_in_place: only the low (0.20 m) or the tall (1.0 m) '
                             'post; stopping, dropped_box: only the low (0.20 m) or the tall '
                             '(1.70 m) box; repeat for both (default both)')
    parser.add_argument('--speed', type=float, action='append', metavar='M_S',
                        help='stopping: only this commanded speed, m/s, negative for reverse '
                             '(default 0.3, 0.5, 1.0 and -0.3); dropped_box: only the place '
                             'of this speed, 1.0 (open floor) or 0.5 (aisle 4) (default both); '
                             'repeat for more')
    parser.add_argument('--appear', action='append', choices=DROP_WHERE,
                        help='dropped_box: only the box 0.02 m inside the active field or the '
                             'one 1.0 m beyond it (default both)')
    parser.add_argument('--runs', type=int, metavar='N',
                        help=f'stopping, dropped_box: runs of each case (default {STOP_RUNS} '
                             'for stopping, 1 for dropped_box)')
    parser.add_argument('--empty', action='store_true',
                        help='coverage only: no post; stand 10 s and count the points within '
                             'the outline + 0.01 m (self-hits)')
    parser.add_argument('--hold', type=float, default=0.0, metavar='SECONDS',
                        help='coverage, turn_in_place, stopping, dropped_box: keep each '
                             'post or box standing this long after its recording, to look at '
                             'it in RViz (default 0)')
    parser.add_argument('--world', default='warehouse',
                        help="every case but mux_override: Gazebo's world name (default "
                             '%(default)s)')
    parser.add_argument('--out', metavar='DIR',
                        help='the run folder; each case records DIR/<case> (default: '
                             'bags/safety_scenarios_<date>-<time> under the current folder)')
    parser.add_argument('--namespace', default='robot1', help='the robot (default %(default)s)')
    return parser


def main(argv=None):
    """Run the safety_scenarios command; return its exit code."""
    sys.stdout.reconfigure(line_buffering=True)
    argv = sys.argv if argv is None else ['safety_scenarios', *argv]
    parser = _parser()
    args = parser.parse_args(remove_ros_args(argv)[1:])
    if args.list:
        for case in CASES.values():
            print(f'{case.name:<14} stage {case.stage}: {case.summary}')
        return EXIT_PASSED
    if args.all:
        if args.cases:
            parser.error('--all runs every case: name no case with it')
        args.cases = list(ALL_ORDER)
    if not args.cases:
        parser.error(f'name at least one case ({", ".join(CASES)}), --all, or --list')
    unknown = [name for name in args.cases if name not in CASES]
    if unknown:
        parser.error(f'no case {", ".join(unknown)}; the cases: {", ".join(CASES)}')
    try:
        cases = [CASES[name](args) for name in args.cases]
    except (OSError, ValueError, KeyError) as error:
        print(f'safety_scenarios: error: {error}', file=sys.stderr)
        return EXIT_USAGE
    out = os.path.normpath(args.out or os.path.join(
        'bags', datetime.datetime.now().strftime('safety_scenarios_%Y_%m_%d-%H_%M_%S')))
    taken = [os.path.join(out, case.name) for case in cases
             if os.path.exists(os.path.join(out, case.name))]
    if taken:
        parser.error(f'{", ".join(taken)} exists already: choose a new --out')
    try:
        os.makedirs(out, exist_ok=True)
    except OSError as error:
        parser.error(f'cannot create {out}: {error.strerror}')
    print(f'safety_scenarios: {", ".join(args.cases)} into {out}')
    return run(argv, args, cases, out)


def run(argv, args, cases, out):
    """Start ROS, run the cases one after the other, stop again; return the exit code."""
    ctrl_c = CtrlC()
    ctrl_c.install()
    # No rclpy signal handlers: they would shut the context down at the first Ctrl-C, before
    # the goal could be cancelled. CtrlC handles SIGINT and SIGTERM instead.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    results = []
    code = EXIT_FAILED
    started = datetime.datetime.now().isoformat(timespec='seconds')
    try:
        node = Scenarios('/' + args.namespace.strip('/'), ctrl_c)
        node.wait_until_ready(cases)
        # More than one case with Nav2 (--all): each case starts where the robot stood when the
        # run began, so Nav2 drives it back there first. stopping and dropped_box end there
        # anyway; mux_override drives away to its goal.
        home = None
        if len(cases) > 1 and any(case.needs_nav2 for case in cases):
            home = node.pose2d()
            print(f'Each case starts at x {home[0]:.2f}, y {home[1]:.2f}, yaw '
                  f'{math.degrees(home[2]):.1f} deg (Nav2 drives the robot back between cases)')
        for number, case in enumerate(cases):
            bag = os.path.join(out, case.name)
            try:
                if home is not None and number > 0:
                    print(f'\nBack to the start for {case.name}: '
                          f'{node.go_to(home, f"{case.name}: back to the start")}')
                result = case.run(node, bag)
            except CaseError as error:
                result = CaseResult(case.name, bag=bag, error=str(error))
            except navigation_eval.BagError as error:
                result = CaseResult(case.name, bag=bag, error=f'cannot judge the bag: {error}')
            finally:
                node.cancel_goal()
                node.stop_recorder(bag)
            results.append(result)
            for line in result.info:
                print(f'  {line}')
            for check in result.checks:
                print(check.line())
            print(result.verdict())
        code = EXIT_PASSED if all(result.passed for result in results) else EXIT_FAILED
    except Interrupted:
        print('Ctrl-C: the run stops here')
        code = EXIT_CTRL_C
    except CaseError as error:
        print(f'safety_scenarios: {error}', file=sys.stderr)
        code = EXIT_FAILED
    except KeyboardInterrupt:
        code = EXIT_CTRL_C
    finally:
        ctrl_c.ignore()
        if node is not None:
            node.cancel_goal()
            for case in cases:
                node.stop_recorder(os.path.join(out, case.name))
            node.destroy_node()
        rclpy.try_shutdown()
        write_results(out, args, started, results, code)
    if len(results) > 1:
        print_summary(list(zip(cases, results)))
    elif results:
        print('\n' + results[0].verdict())
    return code


def print_summary(rows):
    """
    Print the summary table of a run of more than one case (--all): one row per case.

    ``rows`` holds (case, CaseResult) pairs. A case's numbers are those its limits judge; a
    case that could not run to its end shows why instead.
    """
    lines = []
    for case, result in rows:
        parts, numbers = case.headline(result)
        if result.error:
            numbers = f'did not run to its end: {result.error.splitlines()[0]}'
        passed = sum(check.passed for check in result.checks)
        lines.append((case.name, case.stage, f'{passed}/{len(result.checks)}', parts,
                      'PASS' if result.passed else 'FAIL', numbers))
    headings = ('case', 'stage', 'checks', 'parts', 'verdict', 'numbers')
    widths = [max(len(values[i]) for values in (headings, *lines)) for i in range(len(headings))]

    def line(values):
        return '  ' + '  '.join(value.ljust(width)
                                for value, width in zip(values[:-1], widths)) + '  ' + values[-1]
    print(f'\nSummary: {sum(result.passed for _, result in rows)} of {len(rows)} cases pass')
    print(line(headings))
    print('  ' + '-' * (sum(widths) + 2 * (len(widths) - 1)))
    for values in lines:
        print(line(values))


def write_results(out, args, started, results, code):
    """Write DIR/results.json: every case's checks and numbers."""
    document = {
        'tool': 'safety_scenarios', 'schema_version': SCHEMA_VERSION, 'started': started,
        'finished': datetime.datetime.now().isoformat(timespec='seconds'),
        'namespace': '/' + args.namespace.strip('/'), 'exit_code': code,
        'cases': [result.document() for result in results],
    }
    path = os.path.join(out, 'results.json')
    with open(path + '.tmp', 'w', encoding='utf-8') as stream:
        json.dump(document, stream, indent=2)
        stream.write('\n')
    os.replace(path + '.tmp', path)
    print(f'wrote {path}')


if __name__ == '__main__':
    sys.exit(main())
