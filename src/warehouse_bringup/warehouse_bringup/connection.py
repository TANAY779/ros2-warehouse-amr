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
Which clock the teleop window stamps its commands with, its manual mode, and its top line.

Plain Python with no Qt and no ROS, like hold_to_drive.py, so it can be called on its own.
TeleopNode (teleop_window.py) looks at the ROS graph five times a second and passes what it
sees to choose_clock(), drive_mode() and connection_status().

Why the clock matters: diff_drive_controller judges a command's age from its header stamp, on
its own clock, and brakes once the newest command is cmd_vel_timeout (0.15 s) old (plan R1).
In Gazebo the controller runs on sim time; with hardware:=mock, on wall time. A wall-clock stamp
is decades ahead of sim time, so in Gazebo a command never gets old and the controller never
brakes by itself. A sim-time stamp is decades behind wall time, so mock hardware ignores every
command as too old.

The rule (choose_clock):

- use_sim_time:=true: sim time from the start.
- Otherwise, as soon as /clock has a publisher (Gazebo is running): sim time, for good.
- Otherwise, once the robot has listened for DISCOVERY_TIME, the window's view of the ROS graph
  has settled (graph_settled) and nothing publishes /clock: wall time (hardware:=mock). If
  /clock appears later after all, sim time.
- use_sim_time:=false counts as not given. False is ROS's default, so the window cannot tell
  the two apart, and with Gazebo running it switches to sim time anyway.

The manual mode (plan Q2 (b), drive_mode): while Nav2's collision monitor runs in the robot's
namespace, Nav2 drives the robot, and the keys drive at most manual_mode_speed (0.3 m/s, the
lowest speed zone's cap), forward and backward. Without it (no navigation: mapping, Phase 2's
modes) they drive up to the window's top speeds. The window decides by the ROS graph: a node
named collision_monitor in its namespace, or that node's get_state service.

The keys drive only while the line is green (Status.can_send): the robot listens, the
window's view of the ROS graph has settled since then, the clock is chosen and, on sim time,
/clock has a publisher and its first message has arrived. Otherwise the window publishes
nothing.
"""

from dataclasses import dataclass

SIM_TIME = 'sim time'
WALL_TIME = 'wall time'

# How long the window gives DDS discovery at least to find the robot, /clock and Nav2's
# collision monitor. The window reports that nothing listens only after this, and chooses wall
# time only once the robot has listened this long with no /clock publisher in sight.
DISCOVERY_TIME = 2.0  # s
# Once the robot listens, the window looks at the ROS graph until it stops changing: the number
# of nodes, topics and services the same for GRAPH_SETTLE_TIME, at most LOOK_LIMIT after the
# robot appeared. In a graph as large as Nav2's, discovery reported the collision monitor and
# /clock's publisher up to 3 s after a node started, with quiet gaps of up to 2.4 s in between
# (measured in stage S5), so after a fixed 2 s the window once took Gazebo for mock hardware and
# Nav2 for absent. The keys send nothing while it looks, so the clock and the manual mode are
# decided before the first command.
GRAPH_SETTLE_TIME = 3.0  # s
LOOK_LIMIT = 10.0  # s

# The node that turns the manual mode on: Nav2's collision monitor (plan Q2 (b)).
MONITOR_NODE = 'collision_monitor'

# The levels of the line at the top of the window: green, amber and red.
OK = 'ok'
WAIT = 'wait'
PROBLEM = 'problem'


@dataclass(frozen=True)
class DriveMode:
    """How fast the keys may drive: the manual mode's cap, and its sentence for the top line."""

    cap: float | None   # m/s forward and backward while the manual mode is on; None while off
    text: str


@dataclass(frozen=True)
class Status:
    """The line at the top of the window, whether the keys may publish, and the drive mode."""

    level: str
    text: str
    can_send: bool = False
    mode: DriveMode | None = None   # set whenever the keys may publish


def drive_mode(*, monitor_running, namespace, manual_mode_speed, max_linear_speed,
               max_reverse_speed):
    """
    Return the DriveMode: the manual mode while Nav2's collision monitor runs (plan Q2 (b)).

    monitor_running: a node named MONITOR_NODE, or its get_state service, exists in
    ``namespace`` (the window's). The speeds are the window's parameters, in m/s.
    """
    if monitor_running:
        return DriveMode(manual_mode_speed, (
            f"Manual mode: Nav2's collision monitor runs in {namespace}, so the keys drive at "
            f'most {manual_mode_speed:.2f} m/s, forward and backward.'))
    return DriveMode(None, (
        f'Manual mode off: no collision monitor in {namespace}, so the keys drive up to '
        f'{max_linear_speed:.2f} m/s forward and {max_reverse_speed:.2f} m/s backward.'))


def graph_settled(looking_for, unchanged_for):
    """
    Return True once the window may trust its view of the ROS graph.

    looking_for: seconds since the robot started to listen on the command topic.
    unchanged_for: seconds since the number of nodes, topics or services last changed.
    """
    return looking_for >= LOOK_LIMIT or (looking_for >= DISCOVERY_TIME
                                         and unchanged_for >= GRAPH_SETTLE_TIME)


def choose_clock(clock, clock_published, listening_for):
    """
    Return the clock to stamp commands with: SIM_TIME, WALL_TIME, or None (not chosen yet).

    clock: the clock chosen so far (None at the start; SIM_TIME with use_sim_time:=true).
    clock_published: True if /clock has a publisher.
    listening_for: seconds since something started to listen on the command topic; None while
    nothing listens.
    """
    if clock == SIM_TIME or clock_published:
        return SIM_TIME
    if listening_for is not None and listening_for >= DISCOVERY_TIME:
        return WALL_TIME
    return clock


def connection_status(*, topic, clock, listeners, clock_publishers, sim_time_started,
                      domain_id, mode, others=(), searching=False, direct=False):
    """
    Return the Status for the line at the top of the window.

    topic: the command topic, such as /robot1/cmd_vel_teleop. clock: what choose_clock()
    returned. listeners: subscriptions on the topic. clock_publishers: publishers on /clock.
    sim_time_started: the node's clock has received a /clock message (it reads 0 until then).
    domain_id: the window's ROS_DOMAIN_ID. mode: what drive_mode() returned. others: topics of
    the same name in other namespaces that something listens on, such as
    /robot2/cmd_vel_teleop. searching: the window is still looking at the ROS graph (the first
    DISCOVERY_TIME, or since the robot appeared until graph_settled()), so it may not have found
    the robot, /clock or Nav2 yet. direct: diff_drive_controller itself subscribes to the topic,
    so the commands go straight to the base, past twist_mux and the collision monitor (the
    bypass, -r cmd_vel_teleop:=cmd_vel).
    """
    if searching:
        return Status(WAIT, (
            f'Looking at the ROS graph until it stops changing: for the robot on {topic}, for '
            "/clock and for Nav2's collision monitor (the manual mode). The keys send nothing "
            'yet.'))
    if listeners == 0:
        return Status(PROBLEM, _nothing_listens(topic, domain_id, others))
    if clock is None:
        return Status(WAIT, (
            f'The robot listens on {topic}. Choosing the clock: wall time (hardware:=mock) '
            f'if nothing publishes /clock within {DISCOVERY_TIME:g} s. The keys send nothing '
            'until then.'))
    if clock == SIM_TIME and clock_publishers == 0:
        return Status(PROBLEM, (
            'Sim time, but nothing publishes /clock, so the keys send nothing. Is the '
            'simulation running? For hardware:=mock, restart this window without '
            'use_sim_time:=true.'))
    if clock == SIM_TIME and not sim_time_started:
        return Status(WAIT, (
            'Sim time: waiting for the first /clock message. The keys send nothing until '
            'then.'))
    if clock == SIM_TIME:
        stamps = 'sim time (from /clock)'
    else:
        stamps = 'wall time (nothing publishes /clock: mock hardware)'
    text = f'Ready: the robot listens on {topic}. {mode.text} Commands are stamped with {stamps}.'
    if direct:
        text += (' These commands go straight to the base: twist_mux and the collision monitor do '
                 'not see them.')
    return Status(OK, text, can_send=True, mode=mode)


def _nothing_listens(topic, domain_id, others):
    # The commands stand inside the sentences: a full stop right after one would be copied too.
    text = f'Nothing listens on {topic}, so the keys send nothing.'
    if others:
        # Found a robot in another namespace: say how to drive it.
        return text + ''.join(
            f' {other} has a listener: start this window with --ros-args -r '
            f'__ns:={namespace_of(other)} to drive that robot.' for other in others)
    return text + (
        ' Is the simulation running? Was it started from a terminal set up like this one '
        f'(ROS_DOMAIN_ID here: {domain_id})? Is the robot in another namespace? Then give '
        'it with --ros-args -r __ns:=/robotN when you start this window.')


def namespace_of(topic):
    """Return the namespace of a topic name: /robot2 for /robot2/cmd_vel_teleop, / for /cmd_vel."""
    return topic.rsplit('/', 1)[0] or '/'
