"""
Vision-guided ball-retrieval mission node for the F550 (velocity control).

The node no longer receives the ball position.  It climbs to a search height
over the take-off point, picks the closest ball seen by the downward camera,
centres itself over it and only then descends vertically.  Every setpoint is a
NED velocity limited to 20 cm/s; no position setpoint is ever published.  The
height above the ball comes from the apparent ball size (see
``f550_control.ball_approach``).

It publishes PX4 commands only while the safety arbiter selects
``ball_retriever``.  Returning to that mode restarts the mission.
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
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, String
from vision_msgs.msg import Detection2DArray

from f550_control.ball_approach import (
    Camera,
    COMPLETE,
    GRAB_LAND,
    LANDING,
    Observation,
    PickupPlanner,
    PlannerConfig,
    WAIT_TAKEOFF,
)
from f550_control.control_mode import BALL_RETRIEVER

NAN3 = [math.nan, math.nan, math.nan]

# Intrinsics of the PX4 ``mono_cam`` model, used until a CameraInfo arrives.
FALLBACK_WIDTH = 1280
FALLBACK_HEIGHT = 960
FALLBACK_HFOV = 1.74


def _box_center(bbox):
    """Return the (u, v) centre of a vision_msgs box, any message layout."""
    center = bbox.center
    if hasattr(center, 'position'):
        return center.position.x, center.position.y
    return center.x, center.y


def observations_from_message(msg):
    """Convert a ``Detection2DArray`` into planner observations."""
    observations = []
    for index, detection in enumerate(msg.detections):
        u, v = _box_center(detection.bbox)
        diameter = (detection.bbox.size_x + detection.bbox.size_y) / 2.0
        if not all(math.isfinite(value) for value in (u, v, diameter)):
            continue
        track_id = detection.id or f'det_{index}'
        observations.append(Observation(track_id, u, v, diameter))
    return observations


class BallRetrieverNode(Node):
    """Fly a vision-guided pickup and drop-off mission under arbitration."""

    TIMER_PERIOD = 0.1
    MAX_DT = 0.2

    def __init__(self):
        """Declare parameters, create I/O and wait for arbitration."""
        super().__init__('ball_retriever_node')
        read_only = ParameterDescriptor(read_only=True)

        def param(name, default):
            return self.declare_parameter(name, default, read_only).value

        config = PlannerConfig(
            max_speed=float(param('max_speed', 0.20)),
            search_height=float(param('search_height', 3.0)),
            grab_height=float(param('grab_height', 0.5)),
            transit_height=float(param('transit_height', 2.0)),
            drop_height=float(param('drop_height', 1.2)),
            ground_height=float(param('ground_height', 0.2)),
            lost_speed_scale=float(param('lost_speed_scale', 0.5)),
            align_tolerance=float(param('align_tolerance', 0.05)),
            align_release=float(param('align_release', 0.2)),
            align_tolerance_high=float(param('align_tolerance_high', 0.35)),
            align_release_high=float(param('align_release_high', 0.55)),
            align_high_height=float(param('align_high_height', 2.0)),
            align_low_height=float(param('align_low_height', 1.0)),
            ekf_max_updates=int(param('ekf_max_updates', 20)),
        )
        ball_diameter = float(param('ball_diameter', 0.066))
        drop_x = float(param('drop_x', 0.0))
        drop_y = float(param('drop_y', 0.0))
        detections_topic = param('detections_topic', '/camera_down/detections')
        camera_info_topic = param('camera_info_topic', '/camera_down/camera_info')
        self.height_source = param('height_source', 'vision')
        if self.height_source not in ('vision', 'px4'):
            raise ValueError("height_source must be 'vision' or 'px4'")
        if ball_diameter <= 0.0:
            raise ValueError('ball_diameter must be positive')

        self.camera = Camera.from_fov(
            FALLBACK_WIDTH, FALLBACK_HEIGHT, FALLBACK_HFOV)
        self.camera_from_info = False
        # Gazebo world coordinates are ENU; PX4 is NED, so X/Y swap.
        self.planner = PickupPlanner(
            config, self.camera, ball_diameter,
            drop_ned=(drop_y, drop_x),
            right_sign=float(param('camera_right_sign', 1.0)),
            forward_sign=float(param('camera_forward_sign', 1.0)))
        self.config = config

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
        self.create_subscription(
            Bool, '/clawdrone/takeoff_trigger', self._on_takeoff_trigger, 10)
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
            VehicleStatus, '/fmu/out/vehicle_status_v4',
            self.status_callback, px4_qos)
        self.create_subscription(
            Detection2DArray, detections_topic, self.detections_callback, 10)
        self.create_subscription(
            CameraInfo, camera_info_topic, self.camera_info_callback,
            qos_profile_sensor_data)

        self.current_pos = [0.0, 0.0, 0.0]
        self.heading = 0.0
        self.hold_yaw = 0.0
        self.position_received = False
        self.position_wait_counter = 0
        self.armed = None
        self.status_received = False
        self.nav_state = None
        self.landed = True
        self.land_received = False
        self.has_taken_off = False
        self.active = False
        self.counter = 0
        self.log_counter = 0
        self.landing_counter = 0
        self.disarm_counter = 0
        self.wait_log_counter = 0
        self.last_update = time.monotonic()
        self.timer = self.create_timer(self.TIMER_PERIOD, self.timer_callback)
        self.get_logger().info(
            f'Mission ready (velocity control, max {config.max_speed:.2f} '
            f'm/s, height from {self.height_source}). Search height '
            f'{config.search_height} m; grab_land={config.grab_height} m; '
            f'drop-off NED={self.planner.drop_ned}. Waiting for '
            'ball_retriever mode.')

    # ------------------------------------------------------------ arbitration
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

    def _on_takeoff_trigger(self, msg):
        """Take off again when key ``t`` is pressed after grab landing."""
        if not msg.data or not self.active:
            return
        if self.planner.state != WAIT_TAKEOFF:
            self.get_logger().info(
                f'Takeoff key ignored in state {self.planner.state}')
            return
        now = time.monotonic()
        if self.planner.trigger_takeoff(now):
            self.counter = 0
            self.landing_counter = 0
            self.disarm_counter = 0
            self.wait_log_counter = 0
            self.has_taken_off = False
            self.hold_yaw = self.heading
            self.last_update = now
            self.get_logger().info(
                'Takeoff key received: arming and climbing to transit height '
                'for drop-off.')

    def restart_mission(self):
        """Restart from take-off to the search height over this position."""
        flying = self.land_received and not self.landed
        if flying and self.position_received:
            seed = self.config.ground_height - self.current_pos[2]
        else:
            seed = 0.0
        self.hold_yaw = self.heading
        self.planner.reset(max(seed, 0.0), time.monotonic())
        self.counter = 0
        self.landing_counter = 0
        self.disarm_counter = 0
        self.wait_log_counter = 0
        self.has_taken_off = flying
        self.last_update = time.monotonic()
        self.get_logger().info(
            f'Mission restarted from height {seed:.2f} m. Climbing to '
            f'{self.config.search_height} m, then searching for the closest '
            'ball.')

    # ---------------------------------------------------------------- inputs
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
        if math.isfinite(msg.heading):
            self.heading = msg.heading

    def odometry_callback(self, msg):
        """Handle NED odometry when local position is unavailable."""
        if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED:
            return
        if not all(math.isfinite(value) for value in msg.position):
            return
        self.update_position(*msg.position, 'vehicle_odometry')
        w, x, y, z = msg.q
        if all(math.isfinite(value) for value in (w, x, y, z)):
            self.heading = math.atan2(
                2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

    def land_callback(self, msg):
        """Track landing detection and force height to 0 m on ground."""
        self.landed = msg.landed
        self.land_received = True
        if msg.landed:
            self.planner.height.reset(0.0)
        else:
            self.has_taken_off = True

    def status_callback(self, msg):
        """Track arming and PX4 navigation state."""
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.status_received = True
        self.nav_state = msg.nav_state

    def camera_info_callback(self, msg):
        """Use the real intrinsics as soon as the camera publishes them."""
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx <= 0.0 or fy <= 0.0:
            return
        camera = Camera(fx, fy, cx, cy)
        if camera == self.camera:
            return
        self.camera = camera
        self.planner.camera = camera
        if not self.camera_from_info:
            self.camera_from_info = True
            self.get_logger().info(
                f'Camera intrinsics from CameraInfo: fx={fx:.1f} fy={fy:.1f} '
                f'cx={cx:.1f} cy={cy:.1f}')

    def detections_callback(self, msg):
        """Feed the planner with the latest ball detections."""
        if not self.active or (self.land_received and self.landed):
            return
        self.planner.on_detections(
            observations_from_message(msg), time.monotonic(), self.heading,
            self.current_pos)

    # ---------------------------------------------------------------- output
    def timestamp_us(self):
        """Return the ROS clock in microseconds for PX4 message fields."""
        return int(self.get_clock().now().nanoseconds / 1000)

    def publish_offboard_mode(self):
        """Publish the velocity-control OFFBOARD mode message."""
        msg = OffboardControlMode()
        msg.position = False
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self.timestamp_us()
        self.publisher_offboard_mode.publish(msg)

    def publish_velocity(self, vn, ve, vd):
        """Publish a NED velocity setpoint holding the mission heading."""
        msg = TrajectorySetpoint()
        msg.position = list(NAN3)
        msg.velocity = [float(vn), float(ve), float(vd)]
        msg.acceleration = list(NAN3)
        msg.jerk = list(NAN3)
        msg.yaw = float(self.hold_yaw)
        msg.yawspeed = math.nan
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

    def is_flying(self):
        """Return whether the vehicle has left the ground (for dead reckoning)."""
        if self.land_received:
            return not self.landed
        return self.counter >= 35

    def landing_callback_cycle(self):
        """Complete landing and disarming, then mark the mission complete."""
        if self.has_taken_off and self.landed:
            self.planner.height.reset(0.0)
            if self.status_received and not self.armed:
                self.planner.state = COMPLETE
                self.get_logger().info(
                    'Landing and disarming confirmed '
                    f'(height(est)={self.planner.height.value:.2f} m). '
                    'Mission complete. Toggle m away and back to run it '
                    'again.')
                return
            if (self.status_received and self.armed
                    and self.disarm_counter % 10 == 0):
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            self.disarm_counter += 1
            return

        if (self.status_received
                and self.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            return

        # Keep Offboard active (zero velocity) until PX4 confirms Auto Land.
        self.publish_offboard_mode()
        self.publish_velocity(0.0, 0.0, 0.0)
        if self.landing_counter % 10 == 0:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.landing_counter += 1

    def grab_landing_cycle(self):
        """Land over the ball via PX4 Auto Land, disarm and wait for key."""
        if self.has_taken_off and self.landed:
            self.planner.height.reset(0.0)
            if self.status_received and not self.armed:
                self.planner.on_grab_landed(time.monotonic())
                self.wait_log_counter = 0
                self.get_logger().info(
                    'Landed and disarmed over ball '
                    f'(height(est)={self.planner.height.value:.2f} m). '
                    'Press "t" in the safety terminal to take off and '
                    'continue to drop-off.')
                return
            if (self.status_received and self.armed
                    and self.disarm_counter % 10 == 0):
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
            self.disarm_counter += 1
            return

        if (self.status_received
                and self.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            return

        self.publish_offboard_mode()
        self.publish_velocity(0.0, 0.0, 0.0)
        if self.landing_counter % 10 == 0:
            self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.landing_counter += 1

    def log_status(self, command):
        """Log state, estimated height and the PX4 height for comparison."""
        px4_height = self.config.ground_height - self.current_pos[2]
        ekf_info = ''
        mem = self.planner.ball_memory.get(self.planner.locked_memory_id)
        if mem is not None:
            state = 'FROZEN' if mem.ekf.frozen else f'u={mem.ekf.updates}'
            ekf_info = (
                f' ekf=({mem.world_n:+.2f}, {mem.world_e:+.2f})[{state}]'
            )
        self.get_logger().info(
            f'[{self.planner.state}] height(est)={self.planner.height.value:.2f}'
            f' m  height(px4)={px4_height:.2f} m  cmd NED=('
            f'{command.vn:+.2f}, {command.ve:+.2f}, {command.vd:+.2f}) m/s  '
            f'ball={self.planner.locked_id} '
            f'mem={len(self.planner.ball_memory)}{ekf_info}')

    def timer_callback(self):
        """Advance the mission only while this node owns PX4 commands."""
        if not self.active or self.planner.state == COMPLETE:
            return
        now = time.monotonic()
        dt = min(max(now - self.last_update, 0.0), self.MAX_DT)
        self.last_update = now

        if self.planner.state == GRAB_LAND:
            self.grab_landing_cycle()
            return

        if self.planner.state == WAIT_TAKEOFF:
            self.planner.height.reset(0.0)
            if self.wait_log_counter % 50 == 0:
                self.get_logger().info(
                    '[WAIT_TAKEOFF] Disarmed on ground '
                    f'(height(est)={self.planner.height.value:.2f} m). '
                    'Press "t" to take off.')
            self.wait_log_counter += 1
            return

        if self.planner.state == LANDING:
            self.landing_callback_cycle()
            return

        if self.land_received and self.landed:
            self.planner.height.reset(0.0)
        elif self.height_source == 'px4' and self.position_received:
            self.planner.height.reset(
                self.config.ground_height - self.current_pos[2])

        self.publish_offboard_mode()
        previous_state = self.planner.state
        command = self.planner.update(
            dt, now, self.current_pos, flying=self.is_flying())
        self.publish_velocity(command.vn, command.ve, command.vd)

        if self.planner.state != previous_state:
            self.get_logger().info(
                f'State {previous_state} -> {self.planner.state}')
            if self.planner.state == GRAB_LAND:
                self.landing_counter = 0
                self.disarm_counter = 0
                self.get_logger().info(
                    f'Reached grab height ({self.config.grab_height:.2f} m). '
                    'Requesting PX4 Auto Land.')
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                return
            elif self.planner.state == 'DROP':
                self.get_logger().warning(
                    'Reached the drop height. No controlled release '
                    'mechanism; delivery is NOT confirmed. Pausing.')
            elif self.planner.state == LANDING:
                self.landing_counter = 0
                self.disarm_counter = 0
                self.get_logger().info('Origin reached. Requesting landing.')
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                return

        if self.log_counter % 10 == 0:
            self.log_status(command)
        self.log_counter += 1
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
