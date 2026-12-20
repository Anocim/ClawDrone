"""
Arbitrate manual, autonomous and emergency control of the F550.

The node owns the terminal keyboard so that no two control nodes read stdin at
the same time.  It publishes the active mode, forwards flight keys to the
offboard node, and keeps the previous POSCTL emergency behaviour available on
``/emergency_override``.
"""

import math
import sys
import termios
import threading
import time
import tty

from px4_msgs.msg import VehicleCommand, VehicleLocalPosition
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Float32MultiArray, String

from f550_control.control_mode import (
    BALL_RETRIEVER,
    EMERGENCY,
    EMERGENCY_HOLD,
    ControlArbiter,
)


class SafetyNode(Node):
    """Own the control mode and decide which control node may publish."""

    def __init__(self):
        """Declare parameters, create I/O and start the keyboard reader."""
        super().__init__('safety_node')
        read_only = ParameterDescriptor(read_only=True)
        initial_mode = self.declare_parameter(
            'initial_mode', 'offboard', read_only).value
        self._keyboard_enabled = self.declare_parameter(
            'keyboard_enabled', True, read_only).value
        joy_topic = self.declare_parameter('joy_topic', '', read_only).value
        self._joy_deadzone = self.declare_parameter(
            'joy_deadzone', 0.2, read_only).value

        self._arbiter = ControlArbiter(initial_mode)
        self._hold_position = None
        self._shutdown_requested = threading.Event()
        self._keyboard_stream = None
        self._owns_keyboard_stream = False

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._mode_publisher = self.create_publisher(
            String, '/clawdrone/control_mode', latched)
        self._events_publisher = self.create_publisher(
            String, '/clawdrone/control_events', 10)
        self._manual_publisher = self.create_publisher(
            String, '/clawdrone/manual_cmd', 10)
        self._activity_publisher = self.create_publisher(
            Bool, '/clawdrone/manual_activity', 10)
        self._hold_publisher = self.create_publisher(
            Float32MultiArray, '/clawdrone/hold_position', latched)
        self._command_publisher = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        self._takeoff_publisher = self.create_publisher(
            Bool, '/clawdrone/takeoff_trigger', 10)

        self.create_subscription(
            Bool, '/emergency_override', self._on_emergency_override, 10)
        self.create_subscription(
            Bool, '/clawdrone/manual_activity', self._on_manual_activity, 10)
        self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self._on_local_position,
            sensor_qos,
        )
        if joy_topic:
            self.create_subscription(Joy, joy_topic, self._on_joy, 10)

        self.create_timer(0.1, self._shutdown_check)
        self._publish_mode()
        if self._arbiter.mode == EMERGENCY:
            self._publish_posctl()
        self.get_logger().info(
            f'Safety node active. Mode={self._arbiter.mode}. '
            f'Keys: m=switch, t=takeoff, e=POSCTL, h=hold, q=quit')

        self._keyboard_thread = None
        if self._keyboard_enabled:
            self._keyboard_thread = threading.Thread(
                target=self._keyboard_loop, daemon=True)
            self._keyboard_thread.start()

    def _shutdown_check(self):
        """Shut ROS down from the main executor when ``q`` was pressed."""
        if self._shutdown_requested.is_set() and rclpy.ok():
            self.get_logger().info('Quit requested from the keyboard')
            rclpy.shutdown()

    def _open_keyboard(self):
        """
        Return a terminal stream for keyboard input.

        ROS 2 launch does not pass the parent terminal's stdin to child
        processes, so ``sys.stdin`` is usually a pipe here. The controlling
        terminal is still reachable through ``/dev/tty`` in a real terminal
        session, which is what the launcher uses.
        """
        if sys.stdin.isatty():
            return sys.stdin
        try:
            stream = open('/dev/tty', 'r', buffering=1)
        except OSError:
            self.get_logger().warning(
                'No interactive terminal: keyboard control is disabled')
            return None
        if not stream.isatty():
            stream.close()
            self.get_logger().warning(
                '/dev/tty is not a terminal: keyboard control is disabled')
            return None
        self._owns_keyboard_stream = True
        return stream

    def _keyboard_loop(self):
        """Read single keys and translate them into arbiter transitions."""
        time.sleep(1.0)
        stream = self._open_keyboard()
        if stream is None:
            return
        self._keyboard_stream = stream
        self._print_help()
        descriptor = stream.fileno()
        settings = termios.tcgetattr(descriptor)
        try:
            tty.setcbreak(descriptor)
            while rclpy.ok() and not self._shutdown_requested.is_set():
                key = stream.read(1)
                if not key:
                    continue
                if key == '\x1b':
                    key += stream.read(2)
                self._on_key(key)
        except (termios.error, OSError, ValueError) as error:
            self.get_logger().warning(f'Keyboard reader stopped: {error}')
        finally:
            termios.tcsetattr(descriptor, termios.TCSADRAIN, settings)
            if self._owns_keyboard_stream:
                stream.close()

    def _print_help(self):
        """Print the available keys once at startup."""
        print('\n' + '=' * 60)
        print(' F550 SAFETY / CONTROL ARBITER')
        print(' m                  : switch offboard <-> ball_retriever')
        print(' t                  : take off after grab landing')
        print(' e                  : emergency, send POSCTL to PX4')
        print(' h                  : hold current position with offboard_node')
        print(' arrows / w / s / c : manual flight keys')
        print(' q                  : quit')
        print('=' * 60 + '\n', flush=True)

    def _on_key(self, key):
        """Handle one key press according to the current mode."""
        if key == 'm':
            self._record(self._arbiter.toggle())
        elif key == 't':
            self._publish_takeoff_trigger()
        elif key == 'e':
            self._record(self._arbiter.emergency('emergency_key'))
            self._publish_posctl()
        elif key == 'h':
            self._try_hold()
        elif key == 'q':
            self._shutdown_requested.set()
        elif key in ('\x1b[A', '\x1b[B', '\x1b[C', '\x1b[D', 'w', 's', 'c'):
            self._record(self._arbiter.manual_activity('keyboard'))
            self._publish_manual_key(key)

    def _publish_takeoff_trigger(self):
        """Trigger autonomous take-off after a grab landing."""
        self._takeoff_publisher.publish(Bool(data=True))
        message = 'Takeoff trigger sent (/clawdrone/takeoff_trigger)'
        self.get_logger().info(message)
        self._events_publisher.publish(String(data=message))

    def _try_hold(self):
        """Enter hold mode only when a valid current position is available."""
        if self._hold_position is None:
            self.get_logger().warning(
                'Cannot hold: no PX4 local position received yet')
            return
        self._hold_publisher.publish(Float32MultiArray(data=self._hold_position))
        self._record(self._arbiter.hold())

    def _publish_manual_key(self, key):
        """Publish a flight command token for the offboard node."""
        tokens = {
            '\x1b[A': 'x+',
            '\x1b[B': 'x-',
            '\x1b[C': 'y+',
            '\x1b[D': 'y-',
            'w': 'z-',
            's': 'z+',
        }
        if key in tokens:
            command = tokens[key]
        elif key == 'c':
            command = self._read_coordinates()
            if command is None:
                return
        else:
            return
        if not self._arbiter.should_publish('offboard_node'):
            self.get_logger().warning(
                f'Manual command ignored in mode {self._arbiter.mode}')
            return
        self._manual_publisher.publish(String(data=command))
        self._activity_publisher.publish(Bool(data=True))
        self.get_logger().info(f'Manual command: {command}')

    def _read_coordinates(self):
        """Prompt for exact coordinates while temporarily leaving cbreak."""
        stream = self._keyboard_stream or sys.stdin
        descriptor = stream.fileno()
        settings = termios.tcgetattr(descriptor)
        print('\nEnter X Y Z for the offboard target: ', end='', flush=True)
        try:
            termios.tcsetattr(descriptor, termios.TCSADRAIN, settings)
            value = stream.readline()
        finally:
            tty.setcbreak(descriptor)
        if not value:
            self.get_logger().warning('Coordinate input closed')
            return None
        try:
            coords = [float(item) for item in value.split()]
        except ValueError:
            self.get_logger().warning('Invalid coordinates; expected: X Y Z')
            return None
        if len(coords) != 3 or not all(math.isfinite(item) for item in coords):
            self.get_logger().warning('Invalid coordinates; expected three finite values')
            return None
        return 'coord ' + ' '.join(str(item) for item in coords)

    def _record(self, event):
        """Log a mode transition and publish the new state and event."""
        if event is None:
            return
        self._publish_mode()
        message = (
            f"Control mode {event['from']} -> {event['to']} "
            f"(trigger={event['trigger']}, active_node={event['active_node']})")
        self.get_logger().info(message)
        self._events_publisher.publish(String(data=message))
        if event['to'] == BALL_RETRIEVER:
            note = 'Autonomous mission restart requested from ball coordinates'
            self.get_logger().info(note)
            self._events_publisher.publish(String(data=note))

    def _publish_mode(self):
        """Publish the latched active control mode."""
        self._mode_publisher.publish(String(data=self._arbiter.mode))

    def _publish_posctl(self):
        """Send the POSCTL mode command used by the emergency key."""
        msg = VehicleCommand()
        msg.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        msg.param1 = 1.0
        msg.param2 = 3.0
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self._command_publisher.publish(msg)
        message = 'Emergency POSCTL command sent to PX4'
        self.get_logger().warning(message)
        self._events_publisher.publish(String(data=message))

    def _on_emergency_override(self, msg):
        """Map the legacy emergency topic to the POSCTL emergency state."""
        if msg.data:
            self._record(self._arbiter.emergency('emergency_override_topic'))
            self._publish_posctl()

    def _on_manual_activity(self, msg):
        """Take manual control when an external source reports manual input."""
        if msg.data:
            self._record(self._arbiter.manual_activity('manual_activity_topic'))

    def _on_local_position(self, msg):
        """Remember the last valid position for the hold key."""
        position = [msg.x, msg.y, msg.z]
        if not all(math.isfinite(value) for value in position):
            return
        self._hold_position = position
        if self._arbiter.mode == EMERGENCY_HOLD:
            # Covers initial_mode:=emergency_hold as well as pressing h before
            # the first position has arrived.
            self._hold_publisher.publish(Float32MultiArray(data=position))

    def _on_joy(self, msg):
        """Convert a future joystick bridge into a manual takeover signal."""
        active = any(abs(axis) > self._joy_deadzone for axis in msg.axes)
        active = active or any(msg.buttons)
        if active:
            self._record(self._arbiter.manual_activity('joy_topic'))
            self._activity_publisher.publish(Bool(data=True))


def main(args=None):
    """Run the safety node until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = SafetyNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
