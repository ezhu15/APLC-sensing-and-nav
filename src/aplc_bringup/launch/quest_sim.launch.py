"""APLC in the Quest-captured building (Gazebo world quest_20261104), shown in the map frame.

Starts:
- Gazebo with the robot, controllers and EKF (aplc_gazebo world.launch.py) in
  quest_20261104.sdf, without the camera and the parked car. Localization here uses only
  the wheel encoders and the IMU (plus the simulated Quest pose later). The simulated gyro
  bias defaults to 0 here, as in mapping/localization (startup calibration assumed): with
  world.launch.py's default 1 deg/s bias the EKF's heading turns 60 deg a minute while the
  robot stands still, because the gyro is its only turn-rate input.
- The captured scene as RViz markers in frame map (aplc_scene_ros scene_publisher),
  ceilings hidden.
- TEMPORARY map -> odom: a static transform equal to the spawn pose. Gazebo's world origin
  is the map origin, and the EKF's odom frame starts where the robot spawns, so this puts
  the robot in the right place in the map until a map-frame EKF replaces it.
- The simulated Quest (aplc_localization simulate_quest, quest:=true): Gazebo's true pose,
  delayed and noised, on /quest/robot_pose (frame map, 20 Hz). Dropout service:
  /simulate_quest/dropout.
- Trails for RViz: /paths/ground_truth (Gazebo's true pose, frame map) and
  /paths/odometry_filtered (the EKF, frame odom).
- RViz with rviz/quest_sim.rviz (fixed frame map).

    ros2 launch aplc_bringup quest_sim.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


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
                              description='Run the simulated Quest pose (/quest/robot_pose).'),
        DeclareLaunchArgument('floor_z', default_value='3.2',
                              description='Floor height of the spawn room in the map (m). The robot is '
                                          'dropped from 5 cm above it.'),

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
                'gui': LaunchConfiguration('gui'),
                'rviz': 'false',
            }.items(),
        )]),

        # TEMPORARY placeholder for map -> odom, equal to the spawn pose. To be replaced by
        # the map-frame EKF (fusing the simulated Quest pose), which publishes map -> odom.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='temporary_map_to_odom', output='screen',
            arguments=['--x', x, '--y', y, '--z', floor_z, '--yaw', yaw,
                       '--frame-id', 'map', '--child-frame-id', 'odom'],
        ),

        # Simulated Quest pose; parameters noise_xy, noise_yaw, delay, enabled, seed (see the node).
        Node(
            package='aplc_localization', executable='simulate_quest', name='simulate_quest', output='screen',
            condition=IfCondition(LaunchConfiguration('quest')),
        ),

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
        Node(
            package='aplc_bringup', executable='odom_path', name='odometry_filtered_path', output='screen',
            parameters=[{'use_sim_time': True, 'odom_topic': '/odometry/filtered',
                         'path_topic': '/paths/odometry_filtered'}],
        ),

        Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', PathJoinSubstitution([FindPackageShare('aplc_bringup'), 'rviz', 'quest_sim.rviz'])],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
