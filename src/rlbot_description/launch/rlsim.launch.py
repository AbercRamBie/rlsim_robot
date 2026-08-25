"""Launch the SO-101 robot description and its visualization tools."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE_NAME = 'rlbot_description'

def _launch_nodes(context):
    """Create nodes after launch arguments have been resolved."""
    model_path = Path(LaunchConfiguration('model').perform(context))
    package_share = Path(get_package_share_directory(PACKAGE_NAME))
    sim_backend = LaunchConfiguration('sim_backend').perform(context).strip().lower()

    if sim_backend not in ('rviz', 'gazebo'):
        raise RuntimeError(
            f'Invalid sim_backend "{sim_backend}". Expected "rviz" or "gazebo".'
        )

    try:
        robot_description = model_path.read_text(encoding='utf-8')
    except OSError as error:
        raise RuntimeError(
            f'Unable to read robot model "{model_path}": {error}'
        ) from error

    # The supplied URDF uses paths such as "assets/link.stl". Convert them to
    # absolute file URIs so RViz can resolve meshes regardless of its cwd.
    asset_uri = (package_share / 'assets').as_uri() + '/'
    robot_description = robot_description.replace(
        'filename="assets/',
        f'filename="{asset_uri}',
    )

    controller_config = package_share / 'config' / 'controllers.yaml'
    robot_description = robot_description.replace(
        'CONTROLLER_YAML_ABSOLUTE_PATH',
        str(controller_config),
    )

    description_parameter = {
        'robot_description': ParameterValue(
            robot_description,
            value_type=str,
        ),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[description_parameter],
        ),
    ]

    if sim_backend == 'rviz':
        nodes.extend([
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                name='joint_state_publisher_gui',
                output='screen',
                condition=IfCondition(LaunchConfiguration('gui')),
            ),
            Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                output='screen',
                condition=UnlessCondition(LaunchConfiguration('gui')),
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=[
                    '-d',
                    LaunchConfiguration('rviz_config'),
                ],
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
        ])
        return nodes

    world_path = Path(LaunchConfiguration('world').perform(context))
    ros_gz_sim_share = Path(get_package_share_directory('ros_gz_sim'))

    nodes.extend([
        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            str(package_share),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(ros_gz_sim_share / 'launch' / 'gz_sim.launch.py')
            ),
            launch_arguments={
                'gz_args': f'-r {world_path}',
            }.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_so101',
            output='screen',
            arguments=[
                '-name',
                'so101',
                '-topic',
                'robot_description',
                '-x',
                LaunchConfiguration('spawn_x'),
                '-y',
                LaunchConfiguration('spawn_y'),
                '-z',
                LaunchConfiguration('spawn_z'),
                '-Y',
                LaunchConfiguration('spawn_yaw'),
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            output='screen',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='wrist_camera_bridge',
            output='screen',
            arguments=[
                '/wrist_camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/wrist_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
            ],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='top_camera_bridge',
            output='screen',
            arguments=[
                '/top_camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/top_camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
            ],
        ),
        Node(
            package=PACKAGE_NAME,
            executable='so101_command_relay',
            name='so101_command_relay',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_command_relay')),
            parameters=[{
                'input_topic': LaunchConfiguration('command_in_topic'),
                'output_topic': LaunchConfiguration('command_out_topic'),
            }],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_trajectory_controller', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
    ])

    return nodes


def generate_launch_description():
    """Build the ROS 2 launch description."""
    package_share = Path(get_package_share_directory(PACKAGE_NAME))
    default_model = package_share / 'urdf' / 'so101_new_calib.urdf'
    default_rviz_config = package_share / 'config' / 'rlsim.rviz'
    default_world = package_share / 'worlds' / 'color_match_world.sdf'

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim_backend',
            default_value='rviz',
            description='Simulation backend: "rviz" or "gazebo".',
        ),
        DeclareLaunchArgument(
            'model',
            default_value=str(default_model),
            description='Absolute path to the URDF model.',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start the joint-state publisher GUI.',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(default_rviz_config),
            description='Absolute path to the RViz configuration.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use a simulator-provided clock.',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=str(default_world),
            description='Absolute path to the Gazebo world file.',
        ),
        DeclareLaunchArgument(
            'spawn_x',
            default_value='0.30',
            description='Robot spawn X position in the Gazebo world (metres).',
        ),
        DeclareLaunchArgument(
            'spawn_y',
            default_value='0.0',
            description='Robot spawn Y position in the Gazebo world (metres).',
        ),
        DeclareLaunchArgument(
            'spawn_z',
            default_value='0.755',
            description='Robot base height; the default is just above the 0.75 m table.',
        ),
        DeclareLaunchArgument(
            'spawn_yaw',
            default_value='0.0',
            description='Robot spawn yaw in radians; pi faces the target wall.',
        ),
        DeclareLaunchArgument(
            'enable_command_relay',
            default_value='true',
            description='Run topic relay for external SO-101 JointTrajectory commands.',
        ),
        DeclareLaunchArgument(
            'command_in_topic',
            default_value='/so101/joint_cmd',
            description='External command topic (JointTrajectory input).',
        ),
        DeclareLaunchArgument(
            'command_out_topic',
            default_value='/joint_trajectory_controller/joint_trajectory',
            description='Controller command topic (JointTrajectory output).',
        ),
        OpaqueFunction(function=_launch_nodes),
    ])
