"""Fixed-map building and localization for the existing FAST-LIO frontend."""
import os
from pathlib import Path


def workspace_directory():
    """Use the source workspace, an explicit override, or the current directory."""
    if os.environ.get('VLP_LIDAR_WORKSPACE'):
        return Path(os.environ['VLP_LIDAR_WORKSPACE']).expanduser().resolve()
    package_root = Path(__file__).resolve().parents[1]
    if package_root.parent.name == 'src':
        return package_root.parent.parent
    return Path.cwd()


def config_directory():
    """Find configuration in the source tree or the ROS package installation."""
    source_config = Path(__file__).resolve().parents[1] / 'config'
    if source_config.is_dir():
        return source_config
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('fastlio_localization')) / 'config'
