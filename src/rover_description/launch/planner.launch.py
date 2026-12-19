# Lesson 2: the maze planner + RViz (no Gazebo needed).
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz_config = PathJoinSubstitution([FindPackageShare('rover_description'), 'config', 'planner.rviz'])
    return LaunchDescription([
        Node(package='rover_description', executable='maze_planner.py', output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config], output='screen'),
    ])
