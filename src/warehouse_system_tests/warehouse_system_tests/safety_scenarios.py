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
    ros2 run warehouse_system_tests safety_scenarios --list

A test tool for the simulation, like nav_benchmark: it reads Gazebo's ground truth, so it is
never part of the robot stack (plan P2-D11, P3-D21). Each case records its own bag
(``ros2 bag record --use-sim-time`` into DIR/<case>; coverage and turn_in_place one per
placement, in that folder), runs, stops the recorder and is judged from the bag, with a [PASS]
or [FAIL] line per limit; the run ends with one line per case, and DIR/results.json keeps the
numbers. CASES holds the cases: mux_override (stage S5), coverage (S7) and turn_in_place (S8a);
stage S8b adds stopping and dropped_box (plan §3.4). Test bodies are made, moved and removed in
Gazebo through gz_world.py, so the tool must run with the simulation's GZ_PARTITION as well as
its ROS_DOMAIN_ID.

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

**Clocks.** The node runs on sim time, because its commands must carry the base's clock (plan
R1); like drive_route it pays for every /clock message, about 0.3 of a core. Waits for ROS
(answers, the recorder) are in wall-clock seconds, the goal's timeout in sim time. A Gazebo
call blocks the node, which meanwhile handles no /clock, so turn_in_place spins it for 0.1 s
after each call (catch_up()) before it stamps a command or starts a wait in sim time.

**Ctrl-C** (or SIGTERM): the first stops the case where it is: the goal is cancelled, the
recorder stopped, and the tool exits with 130; a second one leaves at once, but the recorder is
still stopped, so the bag stays readable.

Exit codes: 0 every case passes; 1 a case fails or cannot run (Nav2 not ready, the recorder did
not start, the robot never drove fast enough, Gazebo did not answer, the monitor did not go back
to DO_NOTHING); 2 a usage error; 130 Ctrl-C.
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
        world = gz_world.World(self.world_name)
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
        try:
            models = world.models()
        except gz_world.GzError as error:
            raise CaseError(str(error)) from None
        extra = sorted(set(models) - set(own))
        missing = sorted(set(own) - set(models))
        result.checks.append(Check(
            "Gazebo's model list is back to the world's own models", models == own,
            f'{len(models)} models' + (f'; extra {", ".join(extra)}' if extra else '') +
            (f'; missing {", ".join(missing)}' if missing else '')))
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
        world = gz_world.World(self.world_name)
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
            result.info.append(f'after the last placement, one zero command: {self._reset(node)}')
        except (CaseError, gz_world.GzError) as failure:
            error = str(failure)
        finally:
            if self.post is not None:
                try:
                    self._remove_post(world)
                except gz_world.GzError as failure:
                    print(f'warning: {self.post} stays in the world: {failure}', file=sys.stderr)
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
        placements = result.numbers['placements']
        result.info.append(f'{sum(p["passed"] for p in placements)} of {len(placements)} '
                           'placements pass')
        result.error = error
        return result

    def _remove_post(self, world):
        if self.post is not None:
            world.remove(self.post)
            self.post = None

    def _newest_points(self, node):
        """Yield (lidar name, x, y) for each point of each lidar's newest scan.

        The points are in base_footprint.
        """
        for lidar in self.robot.lidars:
            scan = node.newest_scans.get(lidar.topic)
            if scan is None:
                continue
            xs, ys = lidar.to_base(scan.ranges, scan.angle_min, scan.angle_increment)
            for x, y in zip(xs, ys):
                yield lidar.name, x, y

    def _circle_points(self, node):
        """Return how many points of the newest scans lie within the circle."""
        circle = self.robot.rotation_circle_radius
        return sum(1 for _, x, y in self._newest_points(node) if math.hypot(x, y) <= circle)

    def _post_points(self, node, post):
        """Return the most points of the post within the circle in one lidar's newest scan."""
        circle = self.robot.rotation_circle_radius
        counts = {}
        for name, x, y in self._newest_points(node):
            if math.hypot(x, y) <= circle and math.dist((x, y), post) <= POST_NEAR:
                counts[name] = counts.get(name, 0) + 1
        return max(counts.values(), default=0)

    def _reset(self, node):
        """
        Send one zero command on cmd_vel_teleop and see the monitor at DO_NOTHING; return how.

        The monitor publishes its state only when the acting polygon's name changes
        (collision_monitor_node.cpp 510-513). After a placement it is STOP, so the zero command
        must bring a DO_NOTHING message. Before the first placement the state is unknown: then
        no message within RESET_WAIT means it was at DO_NOTHING already (run() saw the circle
        clear). A STOP after the zero command means the field is not clear or a scan is late:
        CaseError, as when a STOP stays.
        """
        node.catch_up()                        # the zero command carries the current sim time
        known = node.monitor_states[-1] if node.monitor_states else None
        count = len(node.monitor_states)
        sent = node.publish_teleop()
        end = node.now_s() + RESET_WAIT

        def answered():
            node.check_clock()
            return len(node.monitor_states) > count or node.now_s() >= end
        node.spin_until(answered, RESET_WAIT * 20.0 + CLOCK_TIMEOUT)
        new = node.monitor_states[count:]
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
        reset = self._reset(node)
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


CASES = {case.name: case for case in (MuxOverride, Coverage, TurnInPlace)}


# ----------------------------------------------------------------------------- the command


def _parser():
    parser = argparse.ArgumentParser(
        prog='safety_scenarios',
        description='Drive the robot into safety situations in Gazebo and judge each case from '
                    'its own bag (a test tool; mux_override and turn_in_place need '
                    'navigation:=true).',
        epilog='Exit codes: 0 every case passes; 1 a case fails or cannot run; 2 a usage error; '
               '130 Ctrl-C.')
    parser.add_argument('cases', nargs='*', metavar='CASE',
                        help=f'the cases to run, in order: {", ".join(CASES)}')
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
                             'post; repeat for both (default both)')
    parser.add_argument('--empty', action='store_true',
                        help='coverage only: no post; stand 10 s and count the points within '
                             'the outline + 0.01 m (self-hits)')
    parser.add_argument('--hold', type=float, default=0.0, metavar='SECONDS',
                        help='coverage, turn_in_place: keep each post standing this long after '
                             'its recording, to look at it in RViz (default 0)')
    parser.add_argument('--world', default='warehouse',
                        help="coverage, turn_in_place: Gazebo's world name (default "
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
    if not args.cases:
        parser.error(f'name at least one case ({", ".join(CASES)}), or --list')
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
        for case in cases:
            bag = os.path.join(out, case.name)
            try:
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
    if results:
        print('\n' + '\n'.join(result.verdict() for result in results))
    return code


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
