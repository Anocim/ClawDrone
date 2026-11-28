"""Start the camera bridge, the viewer and the YOLO ball detector."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _detector_executable():
    """
    Return (package, executable, arguments) for the detector process.

    A ROS 2 console script carries the interpreter used at build time in its
    shebang, so it can silently point at the system Python. When a virtual
    environment is active at launch time, run the module with that
    environment's interpreter instead: ultralytics is then importable even if
    the workspace was built before the environment was activated.
    """
    venv = os.environ.get('VIRTUAL_ENV')
    if venv:
        python = os.path.join(venv, 'bin', 'python3')
        if os.path.isfile(python):
            return None, python, ['-m', 'f550_vision.ball_detector_node']
    return 'f550_vision', 'ball_detector', None


def _launch_setup(context):
    """Build the camera (unless attached to one) and detector actions."""
    package, executable, arguments = _detector_executable()
    camera_launch = os.path.join(
        get_package_share_directory('f550_vision'), 'launch', 'camera.launch.py')
    actions = [
        LogInfo(msg=f'Ball detector Python: {executable} '
                    f'{" ".join(arguments) if arguments else "(console script)"}'),
    ]
    if LaunchConfiguration('start_camera').perform(context) == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'model': LaunchConfiguration('model'),
                'link': LaunchConfiguration('link'),
                'sensor': LaunchConfiguration('sensor'),
                'gz_image_topic': LaunchConfiguration('gz_image_topic'),
                'gz_info_topic': LaunchConfiguration('gz_info_topic'),
                'annotated_topic': LaunchConfiguration('annotated_topic'),
                'viewer': LaunchConfiguration('viewer'),
                'show_window': LaunchConfiguration('show_window'),
            }.items(),
        ))
    else:
        actions.append(LogInfo(
            msg='Camera launch skipped: using the camera already running '
                '(start_camera:=false)'))
    actions.append(Node(
        package=package,
        executable=executable,
        arguments=arguments,
        parameters=[{
            'model_path': ParameterValue(LaunchConfiguration('model_path'), value_type=str),
            'conf_threshold': ParameterValue(
                LaunchConfiguration('conf_threshold'), value_type=float),
            'target_labels': ParameterValue(
                LaunchConfiguration('target_labels'), value_type=str),
            'max_rate_hz': ParameterValue(
                LaunchConfiguration('max_rate_hz'), value_type=float),
            'device': ParameterValue(LaunchConfiguration('device'), value_type=str),
            'annotated_topic': ParameterValue(
                LaunchConfiguration('annotated_topic'), value_type=str),
        }],
        output='screen',
    ))
    return actions


def generate_launch_description():
    """Declare the launch arguments and defer the node creation."""
    return LaunchDescription([
        DeclareLaunchArgument('model_path',
                              description='Absolute path to the YOLO .pt file'),
        DeclareLaunchArgument('world', default_value='tenis'),
        DeclareLaunchArgument('model', default_value='f550_detailed_mono_cam_down_0'),
        DeclareLaunchArgument('link', default_value='camera_link'),
        DeclareLaunchArgument('sensor', default_value='camera'),
        DeclareLaunchArgument('gz_image_topic', default_value=''),
        DeclareLaunchArgument('gz_info_topic', default_value=''),
        DeclareLaunchArgument('conf_threshold', default_value='0.4'),
        DeclareLaunchArgument('target_labels', default_value='',
                              description='Comma-separated class names; empty keeps all'),
        DeclareLaunchArgument('max_rate_hz', default_value='5.0'),
        DeclareLaunchArgument('device', default_value='',
                              description="Empty = automatic; 'cpu' or '0' to force"),
        DeclareLaunchArgument('start_camera', default_value='true',
                              description='False when a camera launch is already running'),
        DeclareLaunchArgument('viewer', default_value='true',
                              description='Show the camera; it displays boxes while '
                                          'the detector publishes annotated frames'),
        DeclareLaunchArgument('show_window', default_value='true',
                              description='Open the OpenCV preview window'),
        DeclareLaunchArgument('annotated_topic', default_value='/camera_down/image_annotated',
                              description='Topic where the detector draws the bounding boxes'),
        OpaqueFunction(function=_launch_setup),
    ])
