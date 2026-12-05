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
Serve the keep-out and speed masks to every robot's costmap filters (plan section 3.3, S6b).

Start it once for all robots, at the top level (in /), as sim.launch.py does with
navigation:=true. It starts one process, filter_container (a component_container_isolated), and
loads seven components into it:

- three map servers (nav2_map_server::MapServer), one per mask: keepout_global_mask_server,
  keepout_local_mask_server and speed_mask_server. Each loads its mask file from the masks
  folder and publishes it on /<mask>_filter_mask;
- three filter info servers (nav2_map_server::CostmapFilterInfoServer): keepout_global_info_server,
  keepout_local_info_server and speed_info_server. Each publishes one CostmapFilterInfo message
  on /<mask>_filter_info: the filter's type, its mask topic, and base and multiplier;
- lifecycle_manager_filters, which configures and activates the six servers and watches them
  through bonds.

Every topic is reliable and transient local, so a costmap filter that starts later still gets
the info and the mask, once (config/costmap_filters.yaml). A robot's costmaps find them through
the filter_info_topic of each filter in nav2_params.yaml.

One process instead of seven: one DDS participant, and in this container each component has an
executor thread of its own, so a map server busy publishing a mask cannot hold up a bond
heartbeat (ROS 2 skill, lifecycle-components.md sections 5 and 6). A manager of their own, not
the map server's: a filter server that fails never resets the map server that every AMCL needs.

masks names the folder with the three mask files (keepout_global.yaml, keepout_local.yaml,
speed.yaml, each next to its image). By default it is this package's masks/ folder, which
`ros2 run warehouse_layout generate` writes from layout.yaml.

  ros2 launch warehouse_navigation costmap_filters.launch.py
  ros2 launch warehouse_navigation costmap_filters.launch.py masks:=/tmp/my_masks
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CONTAINER = 'filter_container'
# The masks, in the order of the lifecycle manager's node_names: each has a mask server, an
# info server and a file <mask>.yaml in the masks folder.
MASKS = ('keepout_global', 'keepout_local', 'speed')


def check_masks(context):
    """Stop the launch before anything starts if a mask file is missing."""
    folder = LaunchConfiguration('masks').perform(context)
    missing = [f'{name}.yaml' for name in MASKS
               if not os.path.isfile(os.path.join(folder, f'{name}.yaml'))]
    if missing:
        # A map server without its file fails to configure, and its manager then gives up on
        # all six, with errors that bury the cause.
        raise FileNotFoundError(
            f'masks:={folder} lacks {", ".join(missing)}. The masks come from the layout: run '
            '`ros2 run warehouse_layout generate` from the workspace root, build, and leave '
            'masks out (warehouse_navigation/masks/README.md)')
    return []


def generate_launch_description():
    navigation_share = FindPackageShare('warehouse_navigation')
    config = PathJoinSubstitution([navigation_share, 'config', 'costmap_filters.yaml'])
    masks = LaunchConfiguration('masks')

    servers = []
    for name in MASKS:
        servers += [
            ComposableNode(
                package='nav2_map_server', plugin='nav2_map_server::MapServer',
                name=f'{name}_mask_server',
                # value_type=str: a path stays a string even if it looks like a number.
                parameters=[config, {'yaml_filename': ParameterValue(
                    PathJoinSubstitution([masks, f'{name}.yaml']), value_type=str)}]),
            ComposableNode(
                package='nav2_map_server', plugin='nav2_map_server::CostmapFilterInfoServer',
                name=f'{name}_info_server', parameters=[config]),
        ]
    manager = ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_filters', parameters=[config])

    return LaunchDescription([
        DeclareLaunchArgument(
            'masks', default_value=PathJoinSubstitution([navigation_share, 'masks']),
            description='Folder with the three mask files keepout_global.yaml, '
                        'keepout_local.yaml and speed.yaml. Default: warehouse_navigation/masks, '
                        'written by `ros2 run warehouse_layout generate`'),
        OpaqueFunction(function=check_masks),
        # namespace '': the system scope. Launched inside a robot's namespace by mistake, the
        # nodes would move into it, but the topics are absolute and would stay where they are.
        ComposableNodeContainer(
            name=CONTAINER, namespace='', package='rclcpp_components',
            executable='component_container_isolated',
            composable_node_descriptions=servers + [manager], output='screen'),
    ])
