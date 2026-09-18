from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic', default_value='/vlp/position'),
        DeclareLaunchArgument('history_seconds', default_value='60.0'),
        DeclareLaunchArgument('frame_id', default_value='map'),
        Node(package='vlp_serial', executable='vlp_trajectory_plot', output='screen',
             parameters=[{
                 'topic': ParameterValue(LaunchConfiguration('topic'), value_type=str),
                 'history_seconds': ParameterValue(LaunchConfiguration('history_seconds'), value_type=float),
                 'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
             }]),
    ])
