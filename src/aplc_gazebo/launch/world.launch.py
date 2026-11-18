"""Start the APLC world, spawn the parked car and the robot, start the wheel controllers,
bridge clock and camera topics to ROS, and build the camera point cloud."""

from launch import LaunchDescription
import re

from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def gz_sim(context, world):
    """Gazebo command line from the gui, paused, seed and render_engine arguments."""
    arg = lambda name: LaunchConfiguration(name).perform(context)
    gui_config = PathJoinSubstitution([
        FindPackageShare('aplc_gazebo'), 'config', 'gui.config'
    ]).perform(context)
    cmd = [
        'gz', 'sim', '-v', '3', '--render-engine', arg('render_engine'),
        '--gui-config', gui_config,
    ]
    if arg('paused').lower() != 'true':
        cmd.append('-r')      # run immediately; spawning works either way
    if arg('gui').lower() != 'true':
        cmd.append('-s')      # server only, no GUI window
    if arg('seed'):
        cmd += ['--seed', arg('seed')]   # repeatable sensor noise and bias signs
    return [ExecuteProcess(cmd=cmd + [world.perform(context)], output='screen')]


def world_name(context, world):
    """Read the <world name> from the selected SDF, so spawning targets the loaded world."""
    path = world.perform(context)
    with open(path) as f:
        match = re.search(r'<world\s+name="([^"]+)"', f.read())
    if not match:
        raise RuntimeError(f'no <world name="..."> in {path}')
    return [SetLaunchConfiguration('world_name', match.group(1))]


def generate_launch_description():
    world = PathJoinSubstitution([
        FindPackageShare('aplc_gazebo'), 'worlds', LaunchConfiguration('world')
    ])
    # Spawn into the loaded world (world_name is read from its SDF). The create
    # utility waits for the description and the world's creation service.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', LaunchConfiguration('world_name'),
            '-name', 'aplc',
            '-topic', '/robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-R', '0', '-P', '0', '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )
    # The controller manager runs inside Gazebo, so it exists only once the robot is spawned.
    # Activation needs the simulation running: with paused:=true, allow 10 minutes to press Play.
    spawn_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster', 'diff_drive_controller',
            '--switch-timeout', '600', '--service-call-timeout', '610',
        ],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='house_1.sdf',
            choices=['house_1.sdf', 'house_ramp.sdf', 'quest_20261104.sdf'],
            description='Installed APLC world to load. quest_20261104.sdf is the Quest building capture '
                        '(spawn with x:=-2.89 y:=1.07 z:=3.25 yaw:=0.0 car:=false camera:=false imu_gyro_bias:=0.0; '
                        'or use aplc_bringup quest_sim.launch.py).',
        ),
        DeclareLaunchArgument('x', default_value='5.0', description='Robot spawn x position (m).'),
        DeclareLaunchArgument('y', default_value='-3.0', description='Robot spawn y position (m).'),
        DeclareLaunchArgument(
            'z', default_value='0.05',
            description='Robot spawn height of base_footprint (m), the ground point under the robot; '
                        'it settles to the floor height (0 outside, 0.45 indoors).',
        ),
        DeclareLaunchArgument(
            'yaw', default_value='3.14159',
            description='Robot spawn yaw (rad); the default faces the house, away from the parked car.',
        ),
        DeclareLaunchArgument('car', default_value='true', description='Spawn the parked RAV4.'),
        DeclareLaunchArgument(
            'car_x', default_value='7.0',
            description='Car rear bumper center x (m). The driveway spans x 2 to 14.',
        ),
        DeclareLaunchArgument(
            'car_y', default_value='-3.4',
            description='Car rear bumper center y (m). The driveway is centered at y -3.4, 3.5 m wide.',
        ),
        DeclareLaunchArgument(
            'car_yaw', default_value='0.0',
            description='Car heading (rad); 0 points the front at the street, the trunk at the house.',
        ),
        DeclareLaunchArgument('camera', default_value='true',
                              description='Add the RGB-D camera. false removes it from the robot (no camera '
                                          'link, sensor or point cloud); use false for quest_20261104.sdf.'),
        DeclareLaunchArgument(
            'camera_model', default_value='d435', choices=['d435', 'd435i', 'd455'],
            description='RealSense model.',
        ),
        DeclareLaunchArgument(
            'camera_xyz', default_value='0.2062 0 0.02',
            description='Camera bottom screw position in base_link (m); default: chassis front face.',
        ),
        DeclareLaunchArgument(
            'camera_rpy', default_value='0 0 0',
            description='Camera roll pitch yaw in base_link (rad); positive pitch tilts it down.',
        ),
        DeclareLaunchArgument(
            'imu_xyz', default_value='0 0 0',
            description='IMU (imu_link) position in base_link (m); default: chassis center.',
        ),
        DeclareLaunchArgument(
            'imu_rpy', default_value='0 0 0', description='IMU roll pitch yaw in base_link (rad).',
        ),
        DeclareLaunchArgument(
            'imu_gyro_bias', default_value='0.017453',
            description='Gyro bias magnitude per axis (rad/s); BMF055 typ 1 deg/s. 0 = calibrated.',
        ),
        DeclareLaunchArgument(
            'imu_accel_bias', default_value='0.784532',
            description='Accel bias magnitude per axis (m/s^2); BMF055 typ 80 mg. 0 = calibrated.',
        ),
        DeclareLaunchArgument(
            'wheel_encoders', default_value='true',
            description='Publish quantized, noisy encoder data on /wheel_encoders.',
        ),
        DeclareLaunchArgument(
            'encoder_ticks_per_rev', default_value='1024',
            description='Encoder ticks per wheel revolution (placeholder until hardware is chosen).',
        ),
        DeclareLaunchArgument(
            'encoder_tick_noise', default_value='0.25',
            description='Encoder edge jitter, stddev in ticks.',
        ),
        DeclareLaunchArgument(
            'render_engine', default_value='ogre', choices=['ogre', 'ogre2'],
            description='ogre works in VMs; ogre2 is needed for camera noise.',
        ),
        DeclareLaunchArgument(
            'localization', default_value='true',
            description='Start the EKF (aplc_localization), which publishes odom -> base_footprint. '
                        'With false, nothing publishes that transform.',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Also open RViz with the robot, TF, depth cloud and camera image.',
        ),
        DeclareLaunchArgument(
            'paused', default_value='false',
            description='Start Gazebo paused; controllers then activate only after pressing Play.',
        ),
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo GUI.'),
        DeclareLaunchArgument(
            'seed', default_value='',
            description='Gazebo random seed (sensor noise, bias signs). Empty = random each launch.',
        ),
        DeclareLaunchArgument(
            'ekf_config',
            default_value=PathJoinSubstitution([FindPackageShare('aplc_localization'), 'config', 'ekf.yaml']),
            description='robot_localization parameter file for the EKF.',
        ),
        OpaqueFunction(function=world_name, args=[world]),
        # Models referenced as model://<name> (aplc_rooms for the Quest world).
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([FindPackageShare('aplc_gazebo'), 'models'])),
        OpaqueFunction(function=gz_sim, args=[world]),
        # Clock and camera topics; see config/bridge.yaml.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{
                'config_file': PathJoinSubstitution([
                    FindPackageShare('aplc_gazebo'), 'config', 'bridge.yaml',
                ]),
                'use_sim_time': True,
            }],
            output='screen',
        ),
        Node(
            package='aplc_gazebo',
            executable='stamp_cmd_vel',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        # Colored point cloud from the aligned depth and color images, in the optical
        # frame, like realsense2_camera's /camera/camera/depth/color/points.
        ComposableNodeContainer(
            name='camera_processing',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            condition=IfCondition(LaunchConfiguration('camera')),
            composable_node_descriptions=[ComposableNode(
                package='depth_image_proc',
                plugin='depth_image_proc::PointCloudXyzrgbNode',
                name='point_cloud_xyzrgb',
                remappings=[
                    ('rgb/image_rect_color', '/camera/camera/color/image_raw'),
                    ('rgb/camera_info', '/camera/camera/color/camera_info'),
                    ('depth_registered/image_rect', '/camera/camera/aligned_depth_to_color/image_raw'),
                    ('points', '/camera/camera/depth/color/points'),
                ],
                parameters=[{'use_sim_time': True}],
            )],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('aplc_description'),
                'launch', 'description.launch.py',
            ])),
            launch_arguments={
                'publish_joint_states': 'false',
                'use_sim_time': 'true',
                'camera': LaunchConfiguration('camera'),
                'camera_model': LaunchConfiguration('camera_model'),
                'camera_xyz': LaunchConfiguration('camera_xyz'),
                'camera_rpy': LaunchConfiguration('camera_rpy'),
                'imu_xyz': LaunchConfiguration('imu_xyz'),
                'imu_rpy': LaunchConfiguration('imu_rpy'),
                'imu_gyro_bias': LaunchConfiguration('imu_gyro_bias'),
                'imu_accel_bias': LaunchConfiguration('imu_accel_bias'),
            }.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_car',
            condition=IfCondition(LaunchConfiguration('car')),
            arguments=[
                '-world', LaunchConfiguration('world_name'),
                '-name', 'car',
                '-file', PathJoinSubstitution([FindPackageShare('aplc_gazebo'), 'models', 'rav4.sdf']),
                '-x', LaunchConfiguration('car_x'),
                '-y', LaunchConfiguration('car_y'),
                '-z', '0',
                '-Y', LaunchConfiguration('car_yaw'),
            ],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('aplc_localization'), 'launch', 'localization.launch.py',
            ])),
            launch_arguments={'ekf_config': LaunchConfiguration('ekf_config')}.items(),
            condition=IfCondition(LaunchConfiguration('localization')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('aplc_gazebo'), 'launch', 'rviz.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
        # Real-world-like encoder readings from the ideal /joint_states.
        Node(
            package='aplc_gazebo',
            executable='wheel_encoders',
            condition=IfCondition(LaunchConfiguration('wheel_encoders')),
            parameters=[{
                'use_sim_time': True,
                'ticks_per_rev': ParameterValue(LaunchConfiguration('encoder_ticks_per_rev'), value_type=int),
                'tick_noise_stddev': ParameterValue(LaunchConfiguration('encoder_tick_noise'), value_type=float),
            }],
            output='screen',
        ),
        spawn_robot,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot, on_exit=[spawn_controllers],
        )),
    ])
