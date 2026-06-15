import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap

def generate_launch_description():
    teleop_launch_dir = os.path.join(
        get_package_share_directory('teleop_twist_joy'), 'launch')

    return LaunchDescription([
        # Intercept and remap the topic
        SetRemap(src='/cmd_vel', dst='/TT_robot0/cmd_vel'),

        # Include the standard launch file with the PS5 config
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(teleop_launch_dir, 'teleop-launch.py')
            ),
            launch_arguments={
                'joy_config': 'ps5'
            }.items()
        )
    ])