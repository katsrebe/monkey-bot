# The rover in the banana maze. Same as gazebo.launch.py, with worlds/maze.sdf.
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('rover_description')
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([pkg_share, 'launch', 'gazebo.launch.py']),
            launch_arguments={
                'world': PathJoinSubstitution([pkg_share, 'worlds', 'maze.sdf']),
            }.items(),
        ),
    ])
