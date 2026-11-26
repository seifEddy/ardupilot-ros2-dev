""" Start the tethered drone controller launch file for the tethered drone system. """
from logging import config

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    srm_share_dir = get_package_share_directory('tethered_drone')
    params_file = os.path.join(srm_share_dir, 'config', 'tethered_drone_params.yaml')
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='tethered_drone',
            executable='tethered_drone_node',
            name='controller',
            output='screen',
            parameters=[params_file]
        )
    ])