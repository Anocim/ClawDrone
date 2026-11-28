"""
Timed ball-retrieval mission node for the F550.

Ball and drop-off positions are ROS parameters, so the node never blocks on
terminal input when it is started from a launch file.  It publishes PX4
commands only while the safety arbiter selects ``ball_retriever``.  Returning
to that mode restarts the mission from a climb to transit altitude.
"""

import math
import time

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String

from f550_control.control_mode import BALL_RETRIEVER


class BallRetrieverNode(Node):
    """Fly a timed pickup and drop-off mission under arbiter control."""

    TIMER_PERIOD = 0.1
    TRANSIT_Z = -5.0
    HORIZONTAL_SPEED = 0.6  # m/s
    VERTICAL_SPEED = 0.25  # m/s
    XY_TOLERANCE = 0.3  # m
    Z_TOLERANCE = 0.2  # m
    PICKUP_PAUSE_TICKS = 50  # 5 seconds at 10 Hz
    DROP_PAUSE_TICKS = 50

    def __init__(self):
        """Declare mission parameters, create I/O and wait for arbitration."""
        super().__init__('ball_retriever_node')
        read_only = ParameterDescriptor(read_only=True)
        values = {}
        for name in ('ball_x', 'ball_y', 'ball_z',
                     'drop_x', 'drop_y', 'drop_z'):
            values[name] = self.declare_parameter(name, 0.0, read_only).value

        self.publisher_offboard_mode = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.publisher_trajectory = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.publisher_vehicle_command = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String, '/clawdrone/control_mode', self._on_control_mode, latched)
        self.position_subscriptions = [
            self.create_subscription(
                VehicleLocalPosition, topic, self.position_callback, px4_qos)
            for topic in (
                '/fmu/out/vehicle_local_position',
                '/fmu/out/vehicle_local_position_v1',
            )
        ]
        self.odometry_subscription = self.create_subscription(
            VehicleOdometry, '/fmu/out/vehicle_odometry',
            self.odometry_callback, px4_qos)
        self.land_subscription = self.create_subscription(
            VehicleLandDetected, '/fmu/out/vehicle_land_detected',
            self.land_callback, px4_qos)
        self.status_subscription = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self.status_callback, px4_qos)

        # Gazebo world coordinates are ENU; PX4 setpoints are NED, so X/Y swap.
        self.ball_coords = [values['ball_y'], values['ball_x'], values['ball_z']]
        self.drop_coords = [values['drop_y'], values['drop_x'], values['drop_z']]
        self.current_pos = [0.0, 0.0, 0.0]
        self.commanded_position = [0.0, 0.0, 0.0]
        self.target_position = list(self.current_pos)
        self.position_received = False
        self.position_wait_counter = 0
        self.armed = None
        self.status_received = False
        self.nav_state = None
        self.landed = False
        self.has_taken_off = False
        self.state = 'IDLE'
        self.active = False
        self.wait_counter = 0
        self.counter = 0
        self.landing_counter = 0
        self.disarm_counter = 0
        self.last_setpoint_update = time.monotonic()
        self.timer = self.create_timer(self.TIMER_PERIOD, self.timer_callback)
        self.get_logger().info(
            f'Mission ready. Ball={self.ball_coords}, drop={self.drop_coords}. '
            'Waiting for ball_retriever mode.')

    def _on_control_mode(self, msg):
        """Start or pause the mission when arbitration changes."""
        if msg.data == BALL_RETRIEVER:
            if not self.active:
                self.active = True
                self.restart_mission()
            return
        if self.active:
            self.active = False
            self.get_logger().info(
                f'Mission paused: control mode changed to {msg.data}')

    def restart_mission(self):
        """Restart from a climb, then fly to the ball coordinates."""
        self.state = 'CLIMB'
        self.target_position = [
            self.current_pos[0], self.current_pos[1], self.TRANSIT_Z]
        self.commanded_position = list(self.current_pos)
        self.counter = 0
        self.wait_counter = 0
        self.has_taken_off = not self.landed
        self.landing_counter = 0
        self.disarm_counter = 0
        self.last_setpoint_update = time.monotonic()
        self.get_logger().info(
            'Mission restarted. Climbing to transit altitude before '
            'heading to the ball.')

    def update_position(self, x, y, z, source):
        """Store the latest valid PX4 position."""
        self.current_pos = [x, y, z]
        if not self.position_received:
            self.get_logger().info(
                f'PX4 position received ({source}): '
                f'[{x:.2f}, {y:.2f}, {z:.2f}] m')
        self.position_received = True

    def position_callback(self, msg):
        """Handle a local-position message."""
        self.update_position(msg.x, msg.y, msg.z, 'vehicle_local_position')

    def odometry_callback(self, msg):
        """Handle NED odometry when local position is unavailable."""
        if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED:
            return
        if not all(math.isfinite(value) for value in msg.position):
            return
        self.update_position(*msg.position, 'vehicle_odometry')

    def land_callback(self, msg):
        """Track landing detection."""
        self.landed = msg.landed
        if not msg.landed:
            self.has_taken_off = True

    def status_callback(self, msg):
        """Track arming and PX4 navigation state."""
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.status_received = True
        self.nav_state = msg.nav_state

    def distance_to_target(self):
        """Return the Euclidean distance to the current target."""
        return math.dist(self.current_pos, self.target_position)

    def target_reached(self):
        """Return whether the vehicle is inside X/Y and Z tolerances."""
        dx = self.current_pos[0] - self.target_position[0]
        dy = self.current_pos[1] - self.target_position[1]
        dz = self.current_pos[2] - self.target_position[2]
        return (math.hypot(dx, dy) <= self.XY_TOLERANCE
                and abs(dz) <= self.Z_TOLERANCE)

    def timestamp_us(self):
        """Return the ROS clock in microseconds for PX4 message fields."""
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_offboard_mode(self):
        """Publish the position-control OFFBOARD mode message."""
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self.timestamp_us()
        self.publisher_offboard_mode.publish(msg)

    def publish_trajectory(self):
        """Publish the smoothed setpoint."""
        msg = TrajectorySetpoint()
        msg.position = self.commanded_position
        msg.yaw = 0.0
        msg.timestamp = self.timestamp_us()
        self.publisher_trajectory.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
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
        msg.timestamp = self.timestamp_us()
        self.publisher_vehicle_command.publish(msg)

    def advance_commanded_position(self):
        """Move the commanded setpoint toward the target at limited speed."""
        now = time.monotonic()
        dt = min(max(now - self.last_setpoint_update, 0.0), 0.2)
        self.last_setpoint_update = now

        dx = self.target_position[0] - self.commanded_position[0]
        dy = self.target_position[1] - self.commanded_position[1]
        horizontal_distance = math.hypot(dx, dy)
        horizontal_step = self.HORIZONTAL_SPEED * dt
        if horizontal_distance <= horizontal_step:
            self.commanded_position[0] = self.target_position[0]
            self.commanded_position[1] = self.target_position[1]
        elif horizontal_distance > 0.0:
            scale = horizontal_step / horizontal_distance
            self.commanded_position[0] += dx * scale
            self.commanded_position[1] += dy * scale

        dz = self.target_position[2] - self.commanded_position[2]
        vertical_step = self.VERTICAL_SPEED * dt
        self.commanded_position[2] += max(-vertical_step, min(vertical_step, dz))

    def landing_callback_cycle(self):
        """Complete landing and disarming, then mark the mission complete."""
        if self.has_taken_off and self.landed:
            if self.status_received and not self.armed:
                self.state = 'COMPLETE'
                self.get_logger().info(
                    'Landing and disarming confirmed. Mission complete. '
                    'Toggle m away and back to run it again.')
                return
            if self.status_received and self.armed and self.disarm_counter % 10 == 0:
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            self.disarm_counter += 1
            return

        if (self.status_received
                and self.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            return

        # Keep Offboard active until PX4 confirms Auto Land.
        self.publish_offboard_mode()
        self.publish_trajectory()
        if self.landing_counter % 10 == 0:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.landing_counter += 1

    def timer_callback(self):
        """Advance the mission only while this node owns PX4 commands."""
        if not self.active or self.state in ('IDLE', 'COMPLETE'):
            return
        if self.state == 'LANDING':
            self.landing_callback_cycle()
            return

        self.publish_offboard_mode()
        self.advance_commanded_position()

        if self.counter % 10 == 0:
            self.get_logger().info(
                f'[{self.state}] Target: {self.target_position} | '
                f'Actual: [{self.current_pos[0]:.1f}, '
                f'{self.current_pos[1]:.1f}, {self.current_pos[2]:.1f}]')
        if not self.position_received and self.position_wait_counter % 20 == 0:
            topic_counts = {
                topic: self.count_publishers(topic)
                for topic in (
                    '/fmu/out/vehicle_local_position',
                    '/fmu/out/vehicle_local_position_v1',
                    '/fmu/out/vehicle_odometry',
                )
            }
            self.get_logger().warning(
                f'No PX4 local position; publishers detected: {topic_counts}')
        if not self.position_received:
            self.position_wait_counter += 1

        if self.state == 'CLIMB':
            if self.target_reached():
                self.state = 'APPROACH_BALL'
                self.target_position = [
                    self.ball_coords[0], self.ball_coords[1], self.TRANSIT_Z]
                self.get_logger().info(
                    'Transit altitude reached. Flying over the ball.')
        elif self.state == 'APPROACH_BALL':
            if self.target_reached():
                self.state = 'DESCEND_BALL'
                self.target_position = list(self.ball_coords)
                self.get_logger().info(
                    'Over the ball coordinate. Descending slowly.')
        elif self.state == 'DESCEND_BALL':
            if self.target_reached():
                self.state = 'GRAB'
                self.wait_counter = self.PICKUP_PAUSE_TICKS
                self.get_logger().warning(
                    'Reached the pickup point. No sensor or controlled gripper: '
                    'pickup is NOT confirmed. 5 s pause.')
        elif self.state == 'GRAB':
            self.wait_counter -= 1
            if self.wait_counter <= 0:
                self.state = 'ASCEND'
                self.target_position = [
                    self.ball_coords[0], self.ball_coords[1], self.TRANSIT_Z]
                self.get_logger().info(
                    'Pause over; continuing without pickup confirmation. Ascending.')
        elif self.state == 'ASCEND':
            if self.target_reached():
                self.state = 'GOTO_DROP'
                self.target_position = [
                    self.drop_coords[0], self.drop_coords[1], self.TRANSIT_Z]
                self.get_logger().info(
                    'Transit altitude reached. Heading to the drop-off.')
        elif self.state == 'GOTO_DROP':
            if self.target_reached():
                self.state = 'DESCEND_DROP'
                self.target_position = list(self.drop_coords)
                self.get_logger().info(
                    'Over the drop-off area. Descending slowly.')
        elif self.state == 'DESCEND_DROP':
            if self.target_reached():
                self.state = 'DROP'
                self.wait_counter = self.DROP_PAUSE_TICKS
                self.get_logger().warning(
                    'Reached the drop-off coordinate. No controlled release '
                    'mechanism; delivery is NOT confirmed. 5 s pause.')
        elif self.state == 'DROP':
            self.wait_counter -= 1
            if self.wait_counter <= 0:
                self.state = 'RTL'
                self.target_position = [0.0, 0.0, self.TRANSIT_Z]
                self.get_logger().info('Pause over. Returning to origin.')
        elif self.state == 'RTL':
            if self.target_reached():
                self.state = 'LANDING'
                self.landing_counter = 0
                self.disarm_counter = 0
                self.get_logger().info('Origin reached. Requesting landing.')
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                return

        self.publish_trajectory()
        if 10 <= self.counter < 30:
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            self.publish_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        if self.counter < 35:
            self.counter += 1


def main(args=None):
    """Run the mission node until shutdown."""
    rclpy.init(args=args)
    node = None
    try:
        node = BallRetrieverNode()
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
