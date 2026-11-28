"""
Keyboard-controlled OFFBOARD node with an emergency hold mode.

The safety node owns stdin and forwards flight keys on ``/clawdrone/manual_cmd``.
This node publishes only while the arbiter selects ``offboard`` or
``emergency_hold``, so it can never compete with the autonomous mission.
"""

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from f550_control.control_mode import EMERGENCY_HOLD, OFFBOARD

UNKNOWN = 'unknown'


class OffboardHybridControl(Node):
    """Publish OFFBOARD setpoints only when arbitration allows it."""

    STEP = 0.5

    def __init__(self):
        """Create publishers, subscriptions and the 10 Hz control timer."""
        super().__init__('offboard_hybrid_control')

        self._publisher_offboard_mode = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self._publisher_trajectory = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self._publisher_vehicle_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String, '/clawdrone/control_mode', self._on_control_mode, latched)
        self.create_subscription(
            String, '/clawdrone/manual_cmd', self._on_manual_command, 10)
        self.create_subscription(
            Float32MultiArray,
            '/clawdrone/hold_position',
            self._on_hold_position,
            latched,
        )

        # Start silent: no node publishes until safety announces the mode.
        self._mode = UNKNOWN
        self._target_position = [0.0, 0.0, -5.0]
        self._target_yaw = 0.0
        self._hold_position = None
        self._counter = 0
        self._timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info(
            'Offboard node ready. Waiting for /clawdrone/control_mode')

    def _on_control_mode(self, msg):
        """Reset startup counters when arbitration changes the active mode."""
        new_mode = msg.data
        if new_mode == self._mode:
            return
        self.get_logger().info(f'Offboard node mode: {self._mode} -> {new_mode}')
        self._mode = new_mode
        self._counter = 0
        if new_mode == EMERGENCY_HOLD and self._hold_position is not None:
            self._target_position = list(self._hold_position)

    def _on_hold_position(self, msg):
        """Use the captured position as the setpoint while holding."""
        if len(msg.data) != 3:
            self.get_logger().warning('Hold position must contain three values')
            return
        self._hold_position = list(msg.data)
        if self._mode == EMERGENCY_HOLD:
            self._target_position = list(self._hold_position)

    def _on_manual_command(self, msg):
        """Apply a flight token received from the safety node."""
        if self._mode != OFFBOARD:
            return
        token = msg.data.strip()
        deltas = {
            'x+': (self.STEP, 0.0, 0.0),
            'x-': (-self.STEP, 0.0, 0.0),
            'y+': (0.0, self.STEP, 0.0),
            'y-': (0.0, -self.STEP, 0.0),
            'z-': (0.0, 0.0, -self.STEP),
            'z+': (0.0, 0.0, self.STEP),
        }
        if token in deltas:
            delta = deltas[token]
            self._target_position = [
                self._target_position[index] + delta[index] for index in range(3)]
            self.get_logger().info(f'Target: {self._target_position}')
            return
        if token.startswith('coord '):
            values = token.split()[1:]
            if len(values) == 3:
                try:
                    self._target_position = [float(value) for value in values]
                except ValueError:
                    self.get_logger().warning('Invalid coordinate command')
            return
        self.get_logger().warning(f'Unknown manual command: {token!r}')

    def _timestamp_us(self):
        """Return the ROS clock in microseconds for PX4 message fields."""
        return int(self.get_clock().now().nanoseconds / 1000)

    def _publish_offboard_mode(self):
        """Publish the position-control OFFBOARD mode message."""
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self._timestamp_us()
        self._publisher_offboard_mode.publish(msg)

    def _publish_trajectory(self):
        """Publish the current target position as a trajectory setpoint."""
        msg = TrajectorySetpoint()
        msg.position = self._target_position
        msg.yaw = self._target_yaw
        msg.timestamp = self._timestamp_us()
        self._publisher_trajectory.publish(msg)

    def _publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Publish one PX4 vehicle command."""
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._timestamp_us()
        self._publisher_vehicle_command.publish(msg)

    def timer_callback(self):
        """Publish setpoints only in the two states owned by this node."""
        if self._mode not in (OFFBOARD, EMERGENCY_HOLD):
            return
        if (self._mode == EMERGENCY_HOLD
                and self._hold_position is not None
                and self._target_position != self._hold_position):
            self._target_position = list(self._hold_position)

        self._publish_offboard_mode()
        self._publish_trajectory()

        if 10 <= self._counter < 30:
            self._publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            if self._mode == OFFBOARD:
                self._publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        if self._counter < 35:
            self._counter += 1


def main(args=None):
    """Run the offboard node until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = OffboardHybridControl()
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
