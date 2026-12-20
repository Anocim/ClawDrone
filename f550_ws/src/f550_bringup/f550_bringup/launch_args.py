"""Shared launch argument declarations for f550_bringup launch files."""

from launch.actions import DeclareLaunchArgument

ARGUMENTS = {
    'variant': (
        'f550',
        'Installed variant folder: f550, f550_simple, f550_patas or a '
        '*_mono_cam_down variant.'),
    'camera': (
        'auto',
        'auto derives camera support from the variant; true or false overrides it.'),
    'control': ('true', 'Start the offboard and ball_retriever control nodes.'),
    'safety': ('true', 'Start the safety/arbitration node.'),
    'telemetry': ('true', 'Start the read-only telemetry monitor.'),
    'initial_mode': (
        'offboard',
        'Initial arbiter mode: offboard, ball_retriever, emergency or emergency_hold.'),
    'keyboard': ('true', 'Allow the safety node to read the terminal keyboard.'),
    'joy_topic': ('', 'Optional sensor_msgs/msg/Joy topic for future joystick control.'),
    'joy_deadzone': ('0.2', 'Axis threshold that counts as manual joystick input.'),
    'drop_x': ('0.0', 'Drop-off X in Gazebo world ENU coordinates.'),
    'drop_y': ('0.0', 'Drop-off Y in Gazebo world ENU coordinates.'),
    'drop_height': ('1.2', 'Drop-off height above the ground in metres (positive up).'),
    'search_height': ('3.0', 'Height at which the closest ball is searched, in metres.'),
    'grab_height': ('0.5', 'Camera height above the ball at which PX4 landing starts.'),
    'transit_height': ('2.0', 'Height used to carry the ball to the drop-off, in metres.'),
    'ball_diameter': ('0.066', 'Real ball diameter in metres (tennis 0.066, padel 0.065).'),
    'max_speed': ('0.20', 'Autonomous speed limit in m/s; values above 0.20 are clamped.'),
    'world': ('tenis', 'Gazebo world name.'),
    'model': ('', 'Spawned Gazebo model name; empty uses <variant>_0.'),
    'link': ('camera_link', 'Link that holds the downward camera.'),
    'sensor': ('camera', 'Name of the camera sensor.'),
    'gz_image_topic': ('', 'Full Gazebo image topic; overrides the names above.'),
    'gz_info_topic': ('', 'Gazebo camera_info topic; empty means beside the image.'),
    'viewer': ('true', 'Start the camera_viewer node.'),
    'show_window': ('true', 'Open the OpenCV camera preview window.'),
    'detector': ('false', 'Start the YOLO detector and publish annotated frames.'),
    'model_path': ('', 'Absolute path to the YOLO .pt weights; required with detector.'),
    'conf_threshold': ('0.5', 'Minimum YOLO confidence.'),
    'target_labels': ('', 'Comma-separated class names; empty keeps all.'),
    'max_rate_hz': ('30.0', 'Maximum detector publication rate.'),
    'device': ('', "Empty is automatic; 'cpu' or '0' forces a device."),
    'annotated_topic': (
        '/camera_down/image_annotated',
        'Topic where the detector publishes bounding boxes.'),
}


def as_launch_value(value):
    """Convert Python values into the lowercase strings launch expects."""
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def declare_bringup_arguments(overrides=None):
    """Return all bringup arguments, with optional defaults overridden."""
    overrides = overrides or {}
    declarations = []
    for name, (default, description) in ARGUMENTS.items():
        value = overrides.get(name, default)
        declarations.append(DeclareLaunchArgument(
            name,
            default_value=as_launch_value(value),
            description=description,
        ))
    return declarations
