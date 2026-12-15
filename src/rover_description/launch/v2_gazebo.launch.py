# Monkey Bot V2 in Gazebo. World: banana field by default (needs its Sensors system for
# the cameras and lidar). Any other: ros2 launch rover_description v2_gazebo.launch.py world:=empty.sdf
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('rover_description')
    pkg_share = FindPackageShare('rover_description')
    xacro_file = PathJoinSubstitution([pkg_share, 'urdf', 'monkey_bot_v2.urdf.xacro'])
    bridge_config = PathJoinSubstitution([pkg_share, 'config', 'gz_bridge_v2.yaml'])
    rviz_config = PathJoinSubstitution([pkg_share, 'config', 'monkey_bot_v2.rviz'])
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    world_arg = DeclareLaunchArgument(
        'world', default_value=os.path.join(share, 'worlds', 'banana_field.sdf'))
    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')
    # Extra Gazebo flags, e.g. gz_extra:='-s --headless-rendering' to run without windows
    extra_arg = DeclareLaunchArgument('gz_extra', default_value='')

    # Lets Gazebo find the V2 meshes (package://rover_description/meshes/v2/...)
    mesh_path = AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share))

    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('gz_extra'), ' ',
                                      LaunchConfiguration('world')]}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
               output='screen')
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'monkey_bot_v2', '-z', '0.02'],
                 output='screen')
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': bridge_config, 'use_sim_time': True}], output='screen')
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config, '-f', 'odom'],
                parameters=[{'use_sim_time': True}], output='screen',
                condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([world_arg, rviz_arg, extra_arg, mesh_path, gazebo, rsp, spawn, bridge, rviz])
