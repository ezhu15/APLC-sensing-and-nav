"""APLC in the Quest-captured building (Gazebo world quest_20261104), shown in the map frame.

Starts:
- Gazebo with the robot, controllers and EKF 1 (aplc_gazebo world.launch.py; odom ->
  base_footprint from the wheels and IMU) in quest_20261104.sdf, without the camera and the
  parked car. Localization here uses only the wheel encoders, the IMU and the simulated
  Quest pose. The simulated gyro
  bias defaults to 0 here, as in mapping/localization (startup calibration assumed): with
  world.launch.py's default 1 deg/s bias the EKF's heading turns 60 deg a minute while the
  robot stands still, because the gyro is its only turn-rate input.
- The captured scene as RViz markers in frame map (aplc_scene_ros scene_publisher),
  ceilings hidden.
- quest:=true (default):
  - The simulated Quest (aplc_localization simulate_quest): Gazebo's true pose, delayed
    and noised, on /quest/robot_pose (frame map, 20 Hz). Dropout service:
    /simulate_quest/dropout.
  - EKF 2 (robot_localization, aplc_localization config/ekf_map.yaml, node ekf_map): wheel
    odometry, IMU turn rate and the Quest pose in the map frame, publishing map -> odom and
    /odometry/map. It starts at the spawn pose.
- quest:=false: EKF 1 only, placed in the map by a static map -> odom equal to the spawn
  pose (Gazebo's world origin is the map origin, and EKF 1's odom frame starts where the
  robot spawns).
- Trails for RViz, all in frame map: /paths/ground_truth (Gazebo's true pose),
  /paths/ekf1 (EKF 1, /odometry/filtered, placed in the map with only the fixed spawn
  offset, so it shows the wheel + IMU estimate without any Quest correction) and
  /paths/ekf2 (EKF 2, /odometry/map; quest:=true).
- RViz with rviz/quest_sim.rviz (fixed frame map).

    ros2 launch aplc_bringup quest_sim.launch.py
"""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def ekf_map(context):
    """EKF 2, starting at the spawn pose (initial_state needs numbers, not substitutions)."""
    x, y, z, yaw = (float(LaunchConfiguration(n).perform(context)) for n in ('x', 'y', 'floor_z', 'yaw'))
    if not all(map(math.isfinite, (x, y, z, yaw))):
        raise RuntimeError('x, y, floor_z and yaw must be finite numbers')
    return [Node(
        package='robot_localization', executable='ekf_node', name='ekf_map', output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('aplc_localization'), 'config', 'ekf_map.yaml']),
            {'use_sim_time': True,
             'initial_state': [x, y, z, 0.0, 0.0, yaw] + [0.0] * 9},
        ],
        remappings=[('odometry/filtered', '/odometry/map'), ('set_pose', '/ekf_map/set_pose')],
    )]


def generate_launch_description():
    x, y, yaw = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('yaw')
    floor_z = LaunchConfiguration('floor_z')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo GUI.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz in the map frame.'),
        # Spawn room 8120258E on the top storey; see worlds/quest_20261104.sdf.
        DeclareLaunchArgument('x', default_value='-2.89', description='Spawn x in the map (m).'),
        DeclareLaunchArgument('y', default_value='1.07', description='Spawn y in the map (m).'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn yaw in the map (rad).'),
        DeclareLaunchArgument('quest', default_value='true',
                              description='Run the simulated Quest pose and EKF 2 (map -> odom). false: '
                                          'EKF 1 only, with a static map -> odom at the spawn pose.'),
        DeclareLaunchArgument('floor_z', default_value='3.2',
                              description='Floor height of the spawn room in the map (m). The robot is '
                                          'dropped from 5 cm above it.'),

        DeclareLaunchArgument('seed', default_value='',
                              description='Gazebo random seed (IMU noise and the sign of the gyro bias). '
                                          'Empty = random each launch.'),
        DeclareLaunchArgument('quest_seed', default_value='-1',
                              description='Noise seed of the simulated Quest; -1 = random.'),
        DeclareLaunchArgument(
            'imu_gyro_bias', default_value='0.0',
            description='Simulated gyro bias (rad/s). Default 0 (startup calibration assumed); '
                        '0.017453 is the uncalibrated 1 deg/s.'),

        # Gazebo + robot + EKF. Scoped so these arguments don't leak into the include.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('aplc_gazebo'), 'launch', 'world.launch.py'])),
            launch_arguments={
                'world': 'quest_20261104.sdf',
                'x': x, 'y': y, 'yaw': yaw,
                'z': PythonExpression([floor_z, ' + 0.05']),
                'car': 'false',
                'camera': 'false',
                'imu_gyro_bias': LaunchConfiguration('imu_gyro_bias'),
                'seed': LaunchConfiguration('seed'),
                'gui': LaunchConfiguration('gui'),
                'rviz': 'false',
            }.items(),
        )]),

        # quest:=false only: static map -> odom at the spawn pose, so EKF 1 alone shows in the
        # map. With quest:=true EKF 2 publishes map -> odom instead (never both).
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='static_map_to_odom', output='screen',
            arguments=['--x', x, '--y', y, '--z', floor_z, '--yaw', yaw,
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
            condition=UnlessCondition(LaunchConfiguration('quest')),
        ),

        # quest:=true: simulated Quest pose (parameters noise_xy, noise_yaw, delay, enabled,
        # seed; see the node) and EKF 2.
        GroupAction(condition=IfCondition(LaunchConfiguration('quest')), actions=[
            Node(
                package='aplc_localization', executable='simulate_quest', name='simulate_quest',
                output='screen',
                parameters=[{'seed': ParameterValue(LaunchConfiguration('quest_seed'), value_type=int)}],
            ),
            OpaqueFunction(function=ekf_map),
        ]),

        # Captured scene in frame map, ceilings hidden.
        Node(
            package='aplc_scene_ros', executable='scene_publisher', name='scene_publisher', output='screen',
            parameters=[{
                'map_file': PathJoinSubstitution([
                    FindPackageShare('aplc_scene_ros'), 'maps', 'quest_20261104.scene.json']),
                'show_ceilings': False,
            }],
        ),

        # Trails. Ground truth is for display and evaluation only, never a localization input.
        Node(
            package='aplc_bringup', executable='odom_path', name='ground_truth_path', output='screen',
            parameters=[{'use_sim_time': True, 'odom_topic': '/ground_truth/odom',
                         'path_topic': '/paths/ground_truth', 'frame_id': 'map'}],
        ),
        # EKF 1 in the map with only the spawn offset (not through map -> odom, which EKF 2
        # corrects): sparser points, drawn as arrows in RViz.
        Node(
            package='aplc_bringup', executable='odom_path', name='ekf1_path', output='screen',
            parameters=[{'use_sim_time': True, 'odom_topic': '/odometry/filtered',
                         'path_topic': '/paths/ekf1', 'frame_id': 'map', 'min_step': 0.2,
                         'offset_x': ParameterValue(x, value_type=float),
                         'offset_y': ParameterValue(y, value_type=float),
                         'offset_z': ParameterValue(floor_z, value_type=float),
                         'offset_yaw': ParameterValue(yaw, value_type=float)}],
        ),
        Node(
            package='aplc_bringup', executable='odom_path', name='ekf2_path', output='screen',
            parameters=[{'use_sim_time': True, 'odom_topic': '/odometry/map', 'path_topic': '/paths/ekf2'}],
            condition=IfCondition(LaunchConfiguration('quest')),
        ),

        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', PathJoinSubstitution([FindPackageShare('aplc_bringup'), 'rviz', 'quest_sim.rviz'])],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
