# The rover in the banana field (Banana Bot V2). Same as gazebo.launch.py,
# with worlds/banana_field.sdf.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('rover_description')
    return LaunchDescription([
        # RViz's fixed frame: odom while just driving, map while mapping
        DeclareLaunchArgument('rviz_fixed_frame', default_value='odom'),
        IncludeLaunchDescription(
            PathJoinSubstitution([pkg_share, 'launch', 'gazebo.launch.py']),
            launch_arguments={
                'world': PathJoinSubstitution([pkg_share, 'worlds', 'banana_field.sdf']),
                'rviz_fixed_frame': LaunchConfiguration('rviz_fixed_frame'),
            }.items(),
        ),
    ])
