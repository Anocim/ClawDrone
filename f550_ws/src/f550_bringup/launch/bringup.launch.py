"""Launch the F550 control, monitoring and optional camera stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from f550_bringup.launch_args import declare_bringup_arguments
from f550_bringup.variants import default_model, has_camera, validate_variant

VALID_MODES = ('offboard', 'ball_retriever', 'emergency', 'emergency_hold')


def _value(context, name):
    """Perform a launch configuration and return its string value."""
    return LaunchConfiguration(name).perform(context)


def _error(message):
    """Return a launch description that logs an error and shuts down."""
    return [LogInfo(msg=f'ERROR: {message}'), Shutdown()]


def _float_param(name):
    """Return a typed float parameter from a launch argument."""
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def _launch_setup(context):
    """Validate arguments and build the selected node actions."""
    variant = _value(context, 'variant')
    try:
        validate_variant(variant)
        model_supports_camera = has_camera(variant)
    except ValueError as error:
        return _error(str(error))

    camera_request = _value(context, 'camera')
    if camera_request == 'auto':
        camera = model_supports_camera
    elif camera_request == 'true':
        camera = True
    else:
        camera = False
    if camera and not model_supports_camera:
        return _error(
            f'variant {variant!r} has no camera; use a *_mono_cam_down variant')

    detector = _value(context, 'detector') == 'true'
    if detector and not camera:
        return _error('detector:=true requires a camera launch')
    if detector and not _value(context, 'model_path'):
        return _error('model_path is required when detector:=true')

    initial_mode = _value(context, 'initial_mode')
    if initial_mode not in VALID_MODES:
        return _error(f'initial_mode must be one of {", ".join(VALID_MODES)}')

    control = _value(context, 'control') == 'true'
    safety = _value(context, 'safety') == 'true'
    if control and not safety:
        return _error('safety:=true is required when control:=true')

    model = _value(context, 'model') or default_model(variant)
    actions = [LogInfo(
        msg=f'Bringup: variant={variant}, model={model}, camera={camera}, '
            f'detector={detector}, initial_mode={initial_mode}, '
            f'control={control}, safety={safety}, '
            f'telemetry={_value(context, "telemetry")}')]

    if control and not detector:
        actions.append(LogInfo(
            msg='WARNING: ball_retriever needs the ball detector '
                '(--detector / detector:=true with a camera variant). '
                'Without it the mission only hovers at the search height.'))

    if control:
        mission_parameters = {
            name: _float_param(name)
            for name in ('drop_x', 'drop_y', 'drop_height', 'search_height',
                         'grab_height', 'transit_height', 'ball_diameter',
                         'max_speed')
        }
        actions.extend([
            Node(
                package='f550_control',
                executable='offboard_node',
                output='screen',
            ),
            Node(
                package='f550_control',
                executable='ball_retriever_node',
                parameters=[mission_parameters],
                output='screen',
            ),
        ])

    if safety:
        actions.append(Node(
            package='f550_control',
            executable='safety_node',
            parameters=[{
                'initial_mode': LaunchConfiguration('initial_mode'),
                'keyboard_enabled': ParameterValue(
                    LaunchConfiguration('keyboard'), value_type=bool),
                'joy_topic': LaunchConfiguration('joy_topic'),
                'joy_deadzone': _float_param('joy_deadzone'),
            }],
            output='screen',
            on_exit=Shutdown(),
        ))

    if _value(context, 'telemetry') == 'true':
        actions.append(Node(
            package='f550_monitor',
            executable='telemetry_monitor',
            output='screen',
        ))

    vision_share = get_package_share_directory('f550_vision')
    if camera:
        camera_launch = os.path.join(vision_share, 'launch', 'camera.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(camera_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'model': model,
                'link': LaunchConfiguration('link'),
                'sensor': LaunchConfiguration('sensor'),
                'gz_image_topic': LaunchConfiguration('gz_image_topic'),
                'gz_info_topic': LaunchConfiguration('gz_info_topic'),
                'viewer': LaunchConfiguration('viewer'),
                'show_window': LaunchConfiguration('show_window'),
                'annotated_topic': LaunchConfiguration('annotated_topic'),
            }.items(),
        ))

    if detector:
        detector_launch = os.path.join(vision_share, 'launch', 'detector.launch.py')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(detector_launch),
            launch_arguments={
                'model_path': LaunchConfiguration('model_path'),
                'world': LaunchConfiguration('world'),
                'model': model,
                'link': LaunchConfiguration('link'),
                'sensor': LaunchConfiguration('sensor'),
                'gz_image_topic': LaunchConfiguration('gz_image_topic'),
                'gz_info_topic': LaunchConfiguration('gz_info_topic'),
                'conf_threshold': LaunchConfiguration('conf_threshold'),
                'target_labels': LaunchConfiguration('target_labels'),
                'max_rate_hz': LaunchConfiguration('max_rate_hz'),
                'device': LaunchConfiguration('device'),
                'start_camera': 'false',
                'viewer': LaunchConfiguration('viewer'),
                'show_window': LaunchConfiguration('show_window'),
                'annotated_topic': LaunchConfiguration('annotated_topic'),
            }.items(),
        ))

    return actions


def generate_launch_description():
    """Declare all bringup arguments and defer node creation."""
    return LaunchDescription(
        declare_bringup_arguments() + [OpaqueFunction(function=_launch_setup)])
