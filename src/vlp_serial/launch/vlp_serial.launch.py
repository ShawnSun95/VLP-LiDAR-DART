from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = str(Path(get_package_share_directory('vlp_serial')) /
                 'config' / 'VLP_parameter.yaml')
    arguments = [
        ('port', '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0', str,
         'CH340 stable by-id path; or "auto" to detect a single CH340'),
        ('baud_rate', '115200', int, 'Serial baud rate'),
        ('dtr', 'true', bool, 'DTR line state (matches tested Windows settings)'),
        ('rts', 'false', bool, 'RTS line state (matches tested Windows settings)'),
        ('config_file', config, str, 'VLP signal and calibration YAML'),
        ('frame_id', 'map', str, 'Coordinate frame of the calibrated LED positions'),
        ('enable_position', 'true', bool, 'Enable position solver using dynamic calibration'),
        ('use_hamming', 'true', bool, 'Use Hamming window for FFT; false disables windowing'),
        ('save_data', 'false', bool, 'Save raw serial bytes and timestamped RSS CSV'),
        ('record_dir', str(Path.home() / 'vlp_records'), str, 'Recording directory'),
        ('reconnect_interval', '2.0', float, 'Seconds between serial connection attempts'),
    ]
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, default, _, description in arguments],
        Node(package='vlp_serial', executable='vlp_serial_node',
             name='vlp_serial', output='screen', parameters=[{
                 name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                 for name, _, kind, _ in arguments
             }]),
    ])
