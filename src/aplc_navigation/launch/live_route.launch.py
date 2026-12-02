"""Walk the robot's route by hand: plan from the live Quest headset through the route graph
and show what the robot's controller would command at every moment (nothing drives).
An add-on to Van's live Quest view, which runs unchanged next to it:

  ros2 launch aplc_scene_ros view.launch.py live:=true             # Van's bridge and windows
  ros2 launch aplc_navigation live_route.launch.py                 # this; goal: podium
  ros2 launch aplc_navigation live_route.launch.py quest:=true     # or both in one command

See docs/navigation/live_route.md. Starts, all in the map frame of the scan the route graph
was made from:
  quest_bridge       only with quest:=true: aplc_scene_ros view.launch.py live:=true with its
                     RViz windows off (live headset pose, scene and floor grid)
  map_server         the scene's floor map, maps/<scene>.yaml
  route_server       the robot's Route Server on graphs/<scene>_route.geojson, length only
  quest_base         TF map -> odom -> base_footprint and /odom from the Quest pose
  controller_server  the robot's controller on that pose (Regulated Pure Pursuit, or
                     MPPI), local costmap from the floor map; its command goes to
                     /live_route/cmd_vel_suggested and nothing subscribes to drive
  route_graph_viz    the named graph, edges of the current plan highlighted
  live_route         global plan, progress, events, guidance markers (/live_route/*)
  rviz2              rviz/live_route.rviz, top-down; "2D Goal Pose" picks the goal node

controller:=none uses live_route's built-in pure pursuit without Nav2's controller.
"""
import json
import os
import tempfile

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    share = get_package_share_directory('aplc_navigation')
    find = lambda name, sub: name if os.path.isabs(name) else os.path.join(share, sub, name)
    scene = arg('scene')
    live_graph = find(f'{scene}_live_route.geojson', 'graphs')
    graph = find(arg('graph') or (os.path.basename(live_graph) if os.path.exists(live_graph)
                                  else f'{scene}_route.geojson'), 'graphs')
    map_yaml = find(arg('floor_map') or f'{scene}.yaml', 'maps')
    with open(graph) as f:
        floor_z = float((json.load(f).get('aplc') or {}).get('z') or 0.0)
    controller = arg('controller')
    params = os.path.join(share, 'config', 'live_route.yaml')
    with open(params) as f:
        cfg = yaml.safe_load(f)
    # Demo robot size: footprint and inflation of the controller's local costmap.
    lc = cfg['local_costmap']['local_costmap']['ros__parameters']
    lc['footprint'] = arg('footprint')
    lc['inflation_layer']['inflation_radius'] = float(arg('inflation_radius'))
    if controller == 'mppi':
        # Add the robot's MPPI (rotation shim + MPPI) from the route demo as "MPPI".
        with open(os.path.join(share, 'config', 'nav2_route_demo.yaml')) as f:
            robot = yaml.safe_load(f)['controller_server']['ros__parameters']
        cs = cfg['controller_server']['ros__parameters']
        cs['controller_plugins'] = ['FollowPath', 'MPPI']
        cs['MPPI'] = robot['FollowPath']
        cs['MPPI'].pop('use_sim_time', None)
    fd, params = tempfile.mkstemp(prefix='aplc_live_route_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(cfg, f)
    lifecycle = ['map_server', 'route_server'] + (['controller_server'] if controller != 'none' else [])
    quest = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('aplc_scene_ros'), 'launch', 'view.launch.py')),
        launch_arguments={'live': 'true', 'rviz': 'false', 'map': '', 'capture_dir': arg('capture_dir'),
                          'pose_port': arg('pose_port'),
                          'alignment_port': arg('alignment_port')}.items(),
        condition=IfCondition(arg('quest')),
    )
    return [
        quest,
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml, 'frame_id': 'map'}]),
        Node(package='nav2_route', executable='route_server', name='route_server', output='screen',
             parameters=[params, {'graph_filepath': graph}]),
        Node(package='aplc_navigation', executable='quest_base', name='quest_base', output='screen',
             parameters=[{'floor_z': floor_z, 'headset_to_base_x': float(arg('headset_to_base_x'))}]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server', output='screen',
             parameters=[params], remappings=[('cmd_vel', '/live_route/cmd_vel_suggested')],
             prefix=arg('controller_prefix') or None,
             condition=IfCondition('true' if controller != 'none' else 'false')),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_live_route',
             output='screen', parameters=[{'autostart': True, 'node_names': lifecycle, 'bond_timeout': 0.0}]),
        Node(package='aplc_navigation', executable='route_graph_viz', name='route_graph_viz', output='screen',
             parameters=[{'graph_filepath': graph}], remappings=[('plan', '/live_route/path')]),
        Node(package='aplc_navigation', executable='live_route', name='live_route', output='screen',
             parameters=[{'graph_filepath': graph, 'goal': arg('goal'), 'use_controller': controller != 'none',
                          'controller_id': 'MPPI' if controller == 'mppi' else 'FollowPath'}]),
        Node(package='rviz2', executable='rviz2', name='live_route_rviz', output='screen',
             arguments=['-d', os.path.join(share, 'rviz', 'live_route.rviz')],
             condition=IfCondition(arg('rviz'))),
    ]


def generate_launch_description():
    d = lambda name, default, desc: DeclareLaunchArgument(name, default_value=default, description=desc)
    return LaunchDescription([
        d('goal', 'podium', 'Goal graph node (podium, room_a, room_b, door_ab, ...); empty = click 2D Goal Pose.'),
        d('scene', 'quest3s_20261202_top', 'Scene made by gen_scan_scene.sh: maps/<scene>.yaml, graphs/<scene>_route.geojson.'),
        d('graph', '', 'Route graph instead of the scene\'s (default graphs/<scene>_live_route.geojson '
                       'if present, else graphs/<scene>_route.geojson).'),
        # The live demo assumes a smaller robot than the APLC (0.42 x 0.54 m) so that every
        # aisle between the tables is passable; the graph's clearance (LIVE_CLEARANCE in
        # gen_scan_scene.sh) must match its half width plus a margin.
        d('footprint', '[[0.175, 0.15], [0.175, -0.15], [-0.175, -0.15], [-0.175, 0.15]]',
          'Demo robot footprint (m), base_footprint frame: 0.35 x 0.30 m.'),
        d('inflation_radius', '0.15', 'Local costmap inflation radius (m) for the demo robot.'),
        d('floor_map', '', 'Floor map instead of the scene\'s (file in maps/ or absolute path).'),
        DeclareLaunchArgument('controller', default_value='rpp', choices=['rpp', 'mppi', 'none'],
                              description='Local planner: Regulated Pure Pursuit, the robot\'s MPPI, or none (built-in pure pursuit).'),
        d('controller_prefix', '', 'Debug: command prefix for controller_server, e.g. "gdb -batch -ex run -ex bt --args".'),
        d('headset_to_base_x', '0.0', 'Base center relative to the headset, along its heading (m).'),
        d('quest', 'false', 'Also start the Quest bridge (aplc_scene_ros view.launch.py live:=true, its RViz '
                            'windows off); leave false when view.launch.py live:=true already runs.'),
        d('pose_port', '5005', 'Quest pose port.'),
        d('capture_dir', 'maps/captures', 'Where the Quest bridge saves received scenes (its default).'),
        d('alignment_port', '5006', 'Quest scene and alignment port.'),
        d('rviz', 'true', 'Open RViz.'),
        OpaqueFunction(function=setup),
    ])
