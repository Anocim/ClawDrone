"""Preset launch for variants without a downward camera."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from f550_bringup.launch_args import ARGUMENTS, declare_bringup_arguments


def generate_launch_description():
    """Launch bringup with camera and detector disabled."""
    bringup = os.path.join(
        get_package_share_directory('f550_bringup'),
        'launch',
        'bringup.launch.py',
    )
    arguments = {
        name: LaunchConfiguration(name) for name in ARGUMENTS}
    arguments['camera'] = 'false'
    arguments['detector'] = 'false'
    return LaunchDescription(
        declare_bringup_arguments({
            'variant': 'f550',
            'camera': False,
            'detector': False,
        }) + [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(bringup),
                launch_arguments=arguments.items(),
            ),
        ])
