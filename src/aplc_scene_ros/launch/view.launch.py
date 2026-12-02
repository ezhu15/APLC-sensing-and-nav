from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def scene_nodes(context, share):
    live = IfCondition(LaunchConfiguration('live')).evaluate(context)
    map_file = LaunchConfiguration('map').perform(context)
    display = {
        'show_ceilings': ParameterValue(LaunchConfiguration('show_ceilings'), value_type=bool),
        'show_labels': ParameterValue(LaunchConfiguration('show_labels'), value_type=bool),
    }
    nodes = []
    if map_file or not live:
        nodes.append(Node(package='aplc_scene_ros', executable='scene_publisher', output='screen', parameters=[{
            'map_file': ParameterValue(map_file or str(share/'maps/quest_20261104.scene.json'), value_type=str),
            **display,
        }]))
    if live:
        nodes.append(Node(package='aplc_scene_ros', executable='quest_bridge', output='screen', parameters=[{
                 'map_file': ParameterValue(map_file, value_type=str),
                 'capture_dir': ParameterValue(LaunchConfiguration('capture_dir'), value_type=str),
                 'bind_address':LaunchConfiguration('bind_address'),
                 'pose_port':ParameterValue(LaunchConfiguration('pose_port'),value_type=int),
                 'alignment_port':ParameterValue(LaunchConfiguration('alignment_port'),value_type=int),
                 'occupancy':ParameterValue(LaunchConfiguration('occupancy'), value_type=bool),
                 'occupancy_resolution':ParameterValue(LaunchConfiguration('occupancy_resolution'), value_type=float),
                 'headset_height':ParameterValue(LaunchConfiguration('headset_height'), value_type=float),
                 **display,
        }]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('aplc_scene_ros'))
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='Portable map path. Live mode receives the map from the Quest when this is empty.'),
        DeclareLaunchArgument('capture_dir', default_value='maps/captures', description='Directory for received Quest startup map captures.'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('live',default_value='false'),
        DeclareLaunchArgument('pov',default_value='true'),
        DeclareLaunchArgument('occupancy',default_value='true', description='Generate and display live floor occupancy grids.'),
        DeclareLaunchArgument('occupancy_resolution',default_value='0.05', description='Live grid cell size in meters.'),
        DeclareLaunchArgument('headset_height',default_value='0.0', description='Use 0 for automatic floor selection, or set a fixed mount height in meters.'),
        DeclareLaunchArgument('bind_address',default_value='0.0.0.0'),
        DeclareLaunchArgument('pose_port',default_value='5005'),
        DeclareLaunchArgument('alignment_port',default_value='5006'),
        DeclareLaunchArgument('show_ceilings',default_value='false'),
        DeclareLaunchArgument('show_labels',default_value='true'),
        OpaqueFunction(function=scene_nodes, args=[share]),
        Node(package='rviz2',executable='rviz2',name='aplc_overview',arguments=['-d',str(share/'rviz/scene.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rviz2',executable='rviz2',name='aplc_quest_pov',arguments=['-d',str(share/'rviz/quest_pov.rviz')],
             condition=IfCondition(PythonExpression(["'",LaunchConfiguration('rviz'),"'.lower() == 'true' and '",LaunchConfiguration('pov'),"'.lower() == 'true'"]))),
        Node(package='rviz2', executable='rviz2', name='aplc_occupancy_live',
             arguments=['-d', str(share / 'rviz' / 'occupancy_live.rviz')],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('rviz'), "'.lower() == 'true' and '",
                 LaunchConfiguration('live'), "'.lower() == 'true' and '",
                 LaunchConfiguration('occupancy'), "'.lower() == 'true'",
             ]))),
    ])
