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
Test bodies in the running Gazebo world: create, move and remove them, and list the models.

The safety scenarios (plan section 3.4) put bodies next to the robot, such as a post at each of
8 bearings, and take them away again. Gazebo does this through services of two systems that
every world of this project loads (warehouse_layout's world.py). This module calls them with
the gz-transport Python bindings (gz.transport13, gz.msgs10), as measure_load reads Gazebo's
statistics; no ROS bridge is involved::

    /world/<world>/create      gz.msgs.EntityFactory -> gz.msgs.Boolean   UserCommands
    /world/<world>/set_pose    gz.msgs.Pose          -> gz.msgs.Boolean   UserCommands
    /world/<world>/remove      gz.msgs.Entity        -> gz.msgs.Boolean   UserCommands
    /world/<world>/scene/info  gz.msgs.Empty         -> gz.msgs.Scene     SceneBroadcaster
    /world/<world>/pose/info   gz.msgs.Pose_V, a topic                    SceneBroadcaster

A true answer only means that Gazebo accepted the request: the change happens in a later
simulation step. So World waits after each change until Gazebo shows it: the body in the
model list after create(), out of it after remove(), at its new pose after set_pose(). The
model list comes from scene/info. The poses come from pose/info, which the SceneBroadcaster
publishes every few steps: the models' poses in scene/info stay those they were created with,
even after a set_pose has moved them (measured with Gazebo Harmonic, stage S7). A scenario also
checks the model list after each case, because a body left behind would change every case after
it (plan R3-16).

gz-transport finds the simulation through GZ_PARTITION, so this tool must run with the
simulation's (an unset one is a partition too: the default). A request to a service that the
process has not used before waits for gz-transport's discovery, and while the process listens to
a gz topic that request gets no answer at all (measured in stage S7 with the bindings of
Jazzy's gz_transport_vendor: 3 s timeouts, against 0.2 s without the subscription). So World
never asks while it listens: wait_until_ready() asks first, and set_pose() listens to pose/info
only after Gazebo has answered.

The bodies made here are static and have a visual but no collision. Gazebo's gpu_lidar renders
the visuals, so the lidars see them; the physics engine does not, so a body never pushes the
robot and the robot never moves it. A post with a collision 0.26 m from the robot's centre at
90 degrees would touch a wheel: the wheels' collision spheres reach 0.275 m out. set_pose moves
static models too.

Usage::

    from warehouse_system_tests import gz_world

    world = gz_world.World('warehouse')
    world.models()                                    # ['column_1', 'dock_1', ...]
    world.create('test_post', gz_world.post_sdf('test_post', 0.035, 0.20), 16.4, 6.0)
    world.set_pose('test_post', 16.0, 6.4)
    world.remove('test_post')
    world.create('test_box', gz_world.box_sdf('test_box', 0.40, 1.70), 0.0, 0.0, z=-10.0)
"""

import math
import os
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

ANSWER_MS = 5000          # ms: the longest wait for one service's answer
READY_WAIT = 30.0         # s (wall clock): for the world's services to answer at all
CHANGE_WAIT = 10.0        # s (wall clock): the longest wait for a change to show in the scene
POLL = 0.1                # s between two looks at the scene
POSE_TOLERANCE = 0.001    # m and rad: a model this close to its target pose has arrived
TEST_BODY_PREFIX = 'test_body_'   # every body a scenario makes is named so


class GzError(Exception):
    """A Gazebo service did not answer or refused a request; the message says which."""


def post_sdf(name, radius, height, rgba=(0.80, 0.10, 0.10, 1.0)):
    """
    Return the SDF of a post: a static, visual-only cylinder standing on the floor.

    Its frame is the centre of its base, on the floor, so create() puts it at z = 0. The colour
    is for people watching in Gazebo or RViz; the lidars do not see colours.
    """
    colour = ' '.join(f'{channel:g}' for channel in rgba)
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="link"><visual name="visual">'
            f'<pose>0 0 {height / 2.0:g} 0 0 0</pose>'
            f'<geometry><cylinder><radius>{radius:g}</radius><length>{height:g}</length>'
            f'</cylinder></geometry>'
            f'<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>'
            f'</visual></link></model></sdf>')


def box_sdf(name, size, height, rgba=(0.85, 0.55, 0.10, 1.0)):
    """
    Return the SDF of a box: static and visual only, ``size`` x ``size`` in plan view.

    Its frame is the centre of its base, on the floor, as post_sdf()'s: create() and set_pose()
    put it at z = 0 unless told otherwise. The safety scenarios use a 0.40 m box, 1.70 m tall (a
    pedestrian) or 0.20 m (a low obstacle only the corner lidars see).
    """
    colour = ' '.join(f'{channel:g}' for channel in rgba)
    return (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="link"><visual name="visual">'
            f'<pose>0 0 {height / 2.0:g} 0 0 0</pose>'
            f'<geometry><box><size>{size:g} {size:g} {height:g}</size></box></geometry>'
            f'<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>'
            f'</visual></link></model></sdf>')


def _fill_pose(message, x, y, z, yaw):
    """Write a position and a yaw into a gz.msgs.Pose."""
    message.position.x, message.position.y, message.position.z = x, y, z
    message.orientation.z = math.sin(yaw / 2.0)
    message.orientation.w = math.cos(yaw / 2.0)


def _yaw(orientation):
    """Return the yaw of a gz.msgs.Quaternion (a body standing upright)."""
    return 2.0 * math.atan2(orientation.z, orientation.w)


class World:
    """A running Gazebo world, by the name in its SDF (``<world name="warehouse">``)."""

    def __init__(self, name):
        self.name = name
        # Kept as a member: gz-transport ends the node's requests and subscriptions when it is
        # destroyed.
        self._node = Node()
        self._poses = {}                 # name -> (x, y, z, yaw), from pose/info
        self._lock = threading.Lock()    # pose/info arrives in a gz-transport thread

    def wait_until_ready(self, timeout=READY_WAIT):
        """
        Return the model list once scene/info answers; GzError after ``timeout`` seconds.

        The first request of a new node may wait for gz-transport's discovery; later ones
        answer within milliseconds.
        """
        end = time.monotonic() + timeout
        while True:
            try:
                return self.models()
            except GzError:
                if time.monotonic() > end:
                    raise

    def _call(self, service, request, request_type, response_type):
        """Call /world/<name>/<service>; return the answer, or raise GzError."""
        topic = f'/world/{self.name}/{service}'
        answered, response = self._node.request(topic, request, request_type, response_type,
                                                 ANSWER_MS)
        if not answered:
            raise GzError(f'no answer from the gz service {topic} within {ANSWER_MS} ms: is '
                          f'the simulation running world:={self.name} with this GZ_PARTITION '
                          f'({os.environ.get("GZ_PARTITION") or "unset"})?')
        return response

    def scene(self):
        """Return the scene as Gazebo has it now (gz.msgs.Scene)."""
        return self._call('scene/info', Empty(), Empty, Scene)

    def models(self):
        """Return the names of the world's models, sorted."""
        return sorted(model.name for model in self.scene().model)

    def _on_poses(self, message):
        with self._lock:
            for pose in message.pose:
                p = pose.position
                self._poses[pose.name] = (p.x, p.y, p.z, _yaw(pose.orientation))

    def _newest_pose(self, name):
        with self._lock:
            return self._poses.get(name)

    def _listen_to_poses(self):
        """Subscribe to pose/info, forgetting older poses; return the topic, to unsubscribe."""
        topic = f'/world/{self.name}/pose/info'
        with self._lock:
            self._poses.clear()
        if not self._node.subscribe(Pose_V, topic, self._on_poses):
            raise GzError(f'cannot subscribe to the gz topic {topic}')
        return topic

    def pose(self, name):
        """
        Return (x, y, z, yaw) of a model as pose/info shows it now, or None if it shows none.

        Listens to pose/info only while it waits, for up to CHANGE_WAIT seconds: the topic
        carries every pose of the world many times a second.
        """
        topic = self._listen_to_poses()
        try:
            end = time.monotonic() + CHANGE_WAIT
            while self._newest_pose(name) is None and time.monotonic() < end:
                time.sleep(POLL)
            return self._newest_pose(name)
        finally:
            self._node.unsubscribe(topic)

    def create(self, name, sdf, x, y, z=0.0, yaw=0.0):
        """Create a model from SDF at a pose; return once the model list holds ``name``."""
        if name in self.models():
            raise GzError(f'the world has a model {name} already')
        request = EntityFactory(sdf=sdf, allow_renaming=False)
        _fill_pose(request.pose, x, y, z, yaw)
        if not self._call('create', request, EntityFactory, Boolean).data:
            raise GzError(f'Gazebo refused to create {name}')
        self._wait(lambda: name in self.models(), f'{name} to appear in the model list')

    def set_pose(self, name, x, y, z=0.0, yaw=0.0):
        """Move a model; return once pose/info shows it at the new pose."""
        request = Pose(name=name)
        _fill_pose(request, x, y, z, yaw)
        # Ask first, then listen (module docstring).
        if not self._call('set_pose', request, Pose, Boolean).data:
            raise GzError(f'Gazebo refused to move {name}')
        topic = self._listen_to_poses()
        try:
            def arrived():
                pose = self._newest_pose(name)
                return (pose is not None
                        and math.dist(pose[:3], (x, y, z)) <= POSE_TOLERANCE
                        and abs(math.remainder(pose[3] - yaw, math.tau)) <= POSE_TOLERANCE)
            self._wait(arrived, f'{name} to reach ({x:.3f}, {y:.3f}, {z:.3f}) on {topic}')
        finally:
            self._node.unsubscribe(topic)

    def remove(self, name):
        """Remove a model; return once the model list no longer holds it."""
        if not self._call('remove', Entity(name=name, type=Entity.MODEL), Entity, Boolean).data:
            raise GzError(f'Gazebo refused to remove {name}')
        self._wait(lambda: name not in self.models(), f'{name} to leave the model list')

    def _wait(self, condition, what):
        end = time.monotonic() + CHANGE_WAIT
        while not condition():
            if time.monotonic() > end:
                raise GzError(f'waited {CHANGE_WAIT:g} s for {what}')
            time.sleep(POLL)
