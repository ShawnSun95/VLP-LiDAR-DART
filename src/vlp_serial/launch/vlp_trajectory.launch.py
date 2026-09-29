from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('topic', default_value='/vlp/position'),
        DeclareLaunchArgument('rss_topic', default_value='/vlp/rss'),
        DeclareLaunchArgument('spectrum_topic', default_value='/vlp/spectrum'),
        DeclareLaunchArgument('raw_topic', default_value='/vlp/raw'),
        DeclareLaunchArgument('history_seconds', default_value='60.0'),
        DeclareLaunchArgument('frame_id', default_value='map'),
        Node(package='vlp_serial', executable='vlp_trajectory_plot', output='screen',
             parameters=[{
                 'topic': ParameterValue(LaunchConfiguration('topic'), value_type=str),
                 'rss_topic': ParameterValue(LaunchConfiguration('rss_topic'), value_type=str),
                 'spectrum_topic': ParameterValue(LaunchConfiguration('spectrum_topic'), value_type=str),
                 'raw_topic': ParameterValue(LaunchConfiguration('raw_topic'), value_type=str),
                 'history_seconds': ParameterValue(LaunchConfiguration('history_seconds'), value_type=float),
                 'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
             }]),
    ])
