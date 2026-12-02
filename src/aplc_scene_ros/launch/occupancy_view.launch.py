import json
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import Shutdown, matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def floor_maps(selected):
    manifest = selected.with_name('manifest.json')
    if manifest.is_file():
        data = json.loads(manifest.read_text())
        if data.get('format') == 'aplc.nav2_maps' and data.get('schema_version') == 1:
            floors = [selected.with_name(entry['yaml']) for entry in data['floors']]
            if selected in floors:
                return floors, data['frame_id']
    return [selected], 'map'


def map_actions(map_file, topic, name, frame_id):
    map_server = LifecycleNode(
        package='nav2_map_server', executable='map_server', name=name, namespace='',
        output='screen', parameters=[{
            'yaml_filename': ParameterValue(str(map_file), value_type=str),
            'frame_id': ParameterValue(frame_id, value_type=str),
            'topic_name': ParameterValue(topic, value_type=str),
        }],
    )
    return [
        RegisterEventHandler(OnProcessStart(target_action=map_server, on_start=[
            EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(map_server),
                                        transition_id=Transition.TRANSITION_CONFIGURE)),
        ])),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=map_server, start_state='configuring', goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(map_server), transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=map_server, start_state='configuring', goal_state='unconfigured',
            entities=[EmitEvent(event=Shutdown(reason=f'Map server could not load {map_file.name}'))],
        )),
        RegisterEventHandler(OnProcessExit(target_action=map_server, on_exit=[
            EmitEvent(event=Shutdown(reason=f'Map server for {map_file.name} exited')),
        ])),
        map_server,
    ]


def viewer_actions(context):
    selected = Path(LaunchConfiguration('map').perform(context))
    floors, manifest_frame = floor_maps(selected)
    frame_id = LaunchConfiguration('frame_id').perform(context) or manifest_frame
    config = Path(__file__).resolve().parents[1] / 'rviz' / 'occupancy.rviz'
    if len(floors) == 1:
        actions = map_actions(selected, '/map', 'map_server', frame_id)
    else:
        actions = []
        topics = {}
        for index, floor in enumerate(floors, start=1):
            suffix = f'floor_{index:02d}'
            topics[floor] = f'/floors/{suffix}'
            actions.extend(map_actions(floor, topics[floor], f'map_server_{suffix}', frame_id))

        config_directory = TemporaryDirectory(prefix='aplc-occupancy-')
        settings = yaml.safe_load(config.read_text())
        displays = settings['Visualization Manager']['Displays']
        map_display = next(display for display in displays if display['Class'] == 'rviz_default_plugins/Map')
        map_display['Topic']['Value'] = topics[selected]
        config = Path(config_directory.name) / config.name
        config.write_text(yaml.safe_dump(settings, sort_keys=False))
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _context: config_directory.cleanup()),
        ])))

    viewer = Node(package='rviz2', executable='rviz2', name='aplc_occupancy_rviz',
                  arguments=['-d', str(config), '-f', frame_id], output='screen')
    actions.extend([
        RegisterEventHandler(OnProcessExit(target_action=viewer, on_exit=[
            EmitEvent(event=Shutdown(reason='RViz closed')),
        ])),
        viewer,
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Nav2 YAML for the floor shown at startup.'),
        DeclareLaunchArgument('frame_id', default_value='', description='Override the map frame.'),
        OpaqueFunction(function=viewer_actions),
    ])
