from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('rover_description')
    xacro_file = PathJoinSubstitution([pkg_share, 'urdf', 'rover.urdf.xacro'])
    bridge_config = PathJoinSubstitution([pkg_share, 'config', 'gz_bridge.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'config', 'rover.rviz'])

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    # Which world to load. Default: Gazebo's empty world.
    # Other worlds: ros2 launch rover_description maze.launch.py
    world_arg = DeclareLaunchArgument('world', default_value='empty.sdf')

    # 1. Gazebo with the chosen world. -r = start running (not paused)
    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items(),
    )

    # 2. Publishes /robot_description and the TF of every joint
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}],
        output='screen',
    )

    # 3. Reads /robot_description and spawns the rover just above the ground.
    #    Delayed so the (slow) Gazebo GUI is fully loaded first; otherwise the
    #    GUI can miss the new model and the rover is invisible in the window.
    spawn = TimerAction(period=10.0, actions=[Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'rover', '-z', '0.12'],
        output='screen',
    )])

    # 4. Connects Gazebo topics to ROS topics (see config/gz_bridge.yaml)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    # 5. RViz, following the robot in the odom frame
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config, '-f', 'odom'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription(
        [world_arg, gazebo, robot_state_publisher, spawn, bridge, rviz])
