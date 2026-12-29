"""Launch the E3 seed1 replay visualizer together with RViz2 (display only).

Usage (from /work/wuyuxuan/final):
  ros2 launch explore_ros e3_replay_rviz.launch.py
  ros2 launch explore_ros e3_replay_rviz.launch.py run_dir:=out/runs/e3_seed1 speed:=1.0 loop:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run_dir', default_value='out/runs/e3_seed1'),
        DeclareLaunchArgument('speed', default_value='2.0'),
        DeclareLaunchArgument('loop', default_value='true'),
        Node(
            package='explore_ros',
            executable='e3_replay_rviz',
            name='e3_replay_rviz',
            output='screen',
            parameters=[{
                'run_dir': LaunchConfiguration('run_dir'),
                'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('explore_ros'), 'rviz', 'e3_seed1.rviz'])],
        ),
    ])
