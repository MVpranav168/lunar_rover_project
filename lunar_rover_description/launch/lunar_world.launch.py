from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    xacro_file = PathJoinSubstitution([FindPackageShare('osr_gazebo'), 'urdf', 'osr.urdf.xacro'])
    world_file = PathJoinSubstitution([FindPackageShare('lunar_rover_description'), 'worlds', 'lunar_surface.sdf'])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' collision:=', LaunchConfiguration('collision')]),
        value_type=str,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
        ),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'rover', '-z', '0.05'],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )

    controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster', 'wheel_controller', 'servo_controller'],
    )

    rover = Node(
        package='osr_control',
        executable='rover',
        name='rover',
        output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('osr_bringup'), 'config', 'osr_params.yaml']),
            {
                'rover_dimensions.wheel_radius': 0.082,
                'enable_odometry': False,
                'publish_transform': False,
                'use_sim_time': True,
            },
        ],
    )

    adapter = Node(
        package='osr_gazebo',
        executable='gazebo_command_adapter.py',
        name='gazebo_command_adapter',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'collision',
            default_value='simple',
            choices=['simple', 'mesh'],
            description='Collision shapes: simple or mesh',
        ),
        gazebo,
        robot_state_publisher,
        spawn,
        clock_bridge,
        controllers,
        rover,
        adapter,
    ])
