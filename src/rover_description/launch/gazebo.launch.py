from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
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

    # RViz's fixed frame. odom = follow the robot's own odometry (default);
    # slam.launch.py sets it to map, so the growing map stays still.
    frame_arg = DeclareLaunchArgument('rviz_fixed_frame', default_value='odom')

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

    # 3. Reads /robot_description and spawns the rover just above the ground
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'rover', '-z', '0.12'],
        output='screen',
    )

    # 4. Connects Gazebo topics to ROS topics (see config/gz_bridge.yaml)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
        output='screen',
    )

    # 5. RViz, in the frame chosen by rviz_fixed_frame
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config, '-f', LaunchConfiguration('rviz_fixed_frame')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 6. Gazebo camera: rigid chase cam, 1 m behind and 0.5 m up, looking at
    #    the rover. Waits 5 s so Gazebo's window is open and the rover exists.
    #    (wasd_teleop.py switches camera modes with V)
    camera_follow = TimerAction(period=5.0, actions=[
        ExecuteProcess(cmd=[
            'gz', 'topic', '-t', '/gui/track', '-m', 'gz.msgs.CameraTrack', '-p',
            'track_mode: FOLLOW, follow_target: {name: "rover"}, '
            'follow_offset: {x: -1.0, y: 0, z: 0.5}, '
            'follow_pgain: 1.0, track_pgain: 1.0']),
    ])

    return LaunchDescription(
        [world_arg, frame_arg, gazebo, robot_state_publisher, spawn, bridge, rviz, camera_follow])
