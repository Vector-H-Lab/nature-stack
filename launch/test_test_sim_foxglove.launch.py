import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    nature_dir = get_package_share_directory("nature")

    return LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nature_dir, "launch", "test_test_sim.launch.py")
            )
        ),
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nature_dir, "launch", "foxglove_bridge.launch.py")
            )
        ),
    ])
