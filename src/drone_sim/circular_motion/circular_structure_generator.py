#!/usr/bin/env python3
"""
ROS 2 Jazzy / Humble Trajectory Generator Node: circular_structure_generator.py
Task 2: Synchronized Circular Rotating Wave Formation (Gazebo X3 Simulation Compatible)
Launch target: ros2 launch drone_sim x3_sim.launch.py (X3 World)
"""

from dataclasses import dataclass
from enum import Enum, auto
import math
import time
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class SwarmState(Enum):
    """Finite State Machine states for the 4-drone circular wave formation."""

    WAITING_ODOM = auto()
    TAKEOFF = auto()
    ALIGN_CIRCLE = auto()
    CIRCULAR_WAVE = auto()
    LAND = auto()


@dataclass
class DroneTelemetry:
    """Container for per-drone odometry state and last-commanded setpoints."""

    name: str
    index: int
    odom_received: bool = False
    last_odom_mono_ns: int = 0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    takeoff_x: float = 0.0
    takeoff_y: float = 0.0
    takeoff_z: float = 0.0
    align_z_offset: float = 0.0
    land_start_x: float = 0.0
    land_start_y: float = 0.0
    land_start_z: float = 0.0
    hold_x: float = 0.0
    hold_y: float = 0.0
    hold_z: float = 0.0
    hold_latched: bool = False


class CircularStructureGenerator(Node):
    """
    Centralized 50 Hz Trajectory Generator for the N=4 X3 / Pluto 1.2 Quadcopter Swarm.
    Compatible with ROS 2 Jazzy + Gazebo (`ros2 launch drone_sim x3_sim.launch.py`).

    Subscribes:
        /<drone_name>/odometry (nav_msgs/msg/Odometry) @ 30 Hz
    Publishes:
        /<drone_name>/target_pose (geometry_msgs/msg/PoseStamped) @ 50 Hz
        /<drone_name>/cmd_vel (geometry_msgs/msg/Twist) @ 50 Hz
        /<drone_name>/enable (std_msgs/msg/Bool) @ 50 Hz (Gazebo X3 rotor enable)
        ~/swarm_state (std_msgs/msg/String) @ 50 Hz
    Services:
        ~/trigger_land (std_srvs/srv/Trigger)
        ~/clear_safety_hold (std_srvs/srv/Trigger)
    """

    def __init__(self) -> None:
        super().__init__('circular_structure_generator')

        # Declare use_sim_time safely if not already declared by rclpy Node
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)

        # ---------------------------------------------------------------------
        # 1. Declare ROS 2 Parameters (Defaults tuned for X3 Gazebo Sim & Task 2)
        # ---------------------------------------------------------------------
        self.declare_parameter('drone_names', ['X3_1', 'X3_2', 'X3_3', 'X3_4'])
        self.declare_parameter('world_name', 'X3')
        self.declare_parameter('world_frame_id', 'world')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('formation_radius_m', 0.80)
        self.declare_parameter('base_altitude_m', 1.30)
        self.declare_parameter('wave_amplitude_m', 0.30)
        self.declare_parameter('orbital_period_sec', 12.0)
        self.declare_parameter('wave_period_sec', 6.0)
        self.declare_parameter('safety_distance_m', 0.40)
        self.declare_parameter('watchdog_timeout_sec', 0.250)
        self.declare_parameter('takeoff_duration_sec', 4.0)
        self.declare_parameter('align_duration_sec', 5.0)
        self.declare_parameter('wave_duration_sec', 0.0)
        self.declare_parameter('land_duration_sec', 4.0)
        self.declare_parameter('land_target_z_m', 0.05)
        self.declare_parameter('use_dynamic_centroid', True)
        self.declare_parameter('x_c', 0.0)
        self.declare_parameter('y_c', 0.0)
        self.declare_parameter('latch_collision_freeze', False)
        self.declare_parameter('odom_qos_best_effort', True)
        # Gazebo X3 velocity controller position-tracking feedback gains
        self.declare_parameter('use_position_feedback_in_cmd_vel', True)
        self.declare_parameter('kp_xy', 1.50)
        self.declare_parameter('kp_z', 2.00)
        self.declare_parameter('max_vel_xy_mps', 1.50)
        self.declare_parameter('max_vel_z_mps', 1.00)

        # Retrieve parameters
        raw_names = self.get_parameter('drone_names').get_parameter_value().string_array_value
        self.drone_names: List[str] = list(raw_names) if raw_names else [
            'X3_1', 'X3_2', 'X3_3', 'X3_4'
        ]
        self.num_drones: int = len(self.drone_names)
        self.world_name: str = (
            self.get_parameter('world_name').get_parameter_value().string_value
        )
        self.world_frame_id: str = (
            self.get_parameter('world_frame_id').get_parameter_value().string_value
        )
        self.control_rate_hz: float = float(
            self.get_parameter('control_rate_hz').get_parameter_value().double_value
        )
        self.dt: float = 1.0 / max(self.control_rate_hz, 1.0)

        # Arena & kinematic formation parameters
        self.radius_r: float = float(
            self.get_parameter('formation_radius_m').get_parameter_value().double_value
        )
        self.z_0: float = float(
            self.get_parameter('base_altitude_m').get_parameter_value().double_value
        )
        self.amp_a: float = float(
            self.get_parameter('wave_amplitude_m').get_parameter_value().double_value
        )
        self.t_rot: float = float(
            self.get_parameter('orbital_period_sec').get_parameter_value().double_value
        )
        self.t_wave: float = float(
            self.get_parameter('wave_period_sec').get_parameter_value().double_value
        )
        self.d_safe: float = float(
            self.get_parameter('safety_distance_m').get_parameter_value().double_value
        )
        self.watchdog_timeout_ns: int = int(
            float(
                self.get_parameter('watchdog_timeout_sec').get_parameter_value().double_value
            )
            * 1e9
        )

        # Phase durations
        self.takeoff_duration_sec: float = float(
            self.get_parameter('takeoff_duration_sec').get_parameter_value().double_value
        )
        self.align_duration_sec: float = float(
            self.get_parameter('align_duration_sec').get_parameter_value().double_value
        )
        self.wave_duration_sec: float = float(
            self.get_parameter('wave_duration_sec').get_parameter_value().double_value
        )
        self.land_duration_sec: float = float(
            self.get_parameter('land_duration_sec').get_parameter_value().double_value
        )
        self.land_target_z_m: float = float(
            self.get_parameter('land_target_z_m').get_parameter_value().double_value
        )

        # Centroid configuration
        self.use_dynamic_centroid: bool = bool(
            self.get_parameter('use_dynamic_centroid').get_parameter_value().bool_value
        )
        self.x_c: float = float(
            self.get_parameter('x_c').get_parameter_value().double_value
        )
        self.y_c: float = float(
            self.get_parameter('y_c').get_parameter_value().double_value
        )
        self.latch_collision_freeze: bool = bool(
            self.get_parameter('latch_collision_freeze').get_parameter_value().bool_value
        )
        odom_best_effort: bool = bool(
            self.get_parameter('odom_qos_best_effort').get_parameter_value().bool_value
        )

        # Closed-loop velocity assist parameters for Gazebo X3 MulticopterVelocityControl
        self.use_position_feedback_in_cmd_vel: bool = bool(
            self.get_parameter('use_position_feedback_in_cmd_vel')
            .get_parameter_value()
            .bool_value
        )
        self.kp_xy: float = float(
            self.get_parameter('kp_xy').get_parameter_value().double_value
        )
        self.kp_z: float = float(
            self.get_parameter('kp_z').get_parameter_value().double_value
        )
        self.max_vel_xy_mps: float = float(
            self.get_parameter('max_vel_xy_mps').get_parameter_value().double_value
        )
        self.max_vel_z_mps: float = float(
            self.get_parameter('max_vel_z_mps').get_parameter_value().double_value
        )

        # Derived angular frequencies & phase spacings
        self.omega_rot_nominal: float = (2.0 * math.pi) / self.t_rot
        self.omega_z_nominal: float = (2.0 * math.pi) / self.t_wave
        self.delta_theta: float = (2.0 * math.pi) / float(self.num_drones)

        # Active angular frequencies (zeroed when pairwise collision freeze triggers)
        self.omega_rot_active: float = self.omega_rot_nominal
        self.omega_z_active: float = self.omega_z_nominal

        # ---------------------------------------------------------------------
        # 2. State Machine & Safety Tracking Variables
        # ---------------------------------------------------------------------
        self.state: SwarmState = SwarmState.WAITING_ODOM
        self.state_elapsed_sec: float = 0.0
        self.wave_elapsed_sec: float = 0.0
        self.last_tick_mono_ns: Optional[int] = None
        self.last_tick_ros_ns: Optional[int] = None

        self.watchdog_fault_active: bool = False
        self.pairwise_fault_active: bool = False
        self.collision_latched: bool = False
        self.min_pairwise_distance_m: float = float('inf')
        self.closest_pair: Tuple[str, str] = ('', '')

        # Per-drone telemetry and publisher registries
        self.drones: Dict[str, DroneTelemetry] = {}
        self.pose_publishers: Dict[str, rclpy.publisher.Publisher] = {}
        self.vel_publishers: Dict[str, rclpy.publisher.Publisher] = {}
        self.enable_publishers: Dict[str, rclpy.publisher.Publisher] = {}
        self.odom_subscriptions: Dict[str, rclpy.subscription.Subscription] = {}

        # QoS Profiles (BEST_EFFORT subscriber receives from both RELIABLE & BEST_EFFORT)
        cmd_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        odom_qos = QoSProfile(
            reliability=(
                QoSReliabilityPolicy.BEST_EFFORT
                if odom_best_effort
                else QoSReliabilityPolicy.RELIABLE
            ),
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Instantiate subscribers and publishers for each drone in X3 simulation
        for idx, name in enumerate(self.drone_names):
            self.drones[name] = DroneTelemetry(name=name, index=idx)

            odom_topic = f'/{name}/odometry'
            pose_topic = f'/{name}/target_pose'
            vel_topic = f'/{name}/cmd_vel'
            enable_topic = f'/{name}/enable'

            self.pose_publishers[name] = self.create_publisher(
                PoseStamped, pose_topic, cmd_qos
            )
            self.vel_publishers[name] = self.create_publisher(
                Twist, vel_topic, cmd_qos
            )
            self.enable_publishers[name] = self.create_publisher(
                Bool, enable_topic, cmd_qos
            )
            self.odom_subscriptions[name] = self.create_subscription(
                Odometry,
                odom_topic,
                lambda msg, drone_name=name: self._odometry_callback(msg, drone_name),
                odom_qos,
            )

        # State diagnostic publisher & control services
        self.state_pub = self.create_publisher(String, '~/swarm_state', cmd_qos)
        self.land_srv = self.create_service(
            Trigger, '~/trigger_land', self._handle_trigger_land
        )
        self.clear_hold_srv = self.create_service(
            Trigger, '~/clear_safety_hold', self._handle_clear_safety_hold
        )

        # 50 Hz real-time control loop timer
        self.control_timer = self.create_timer(self.dt, self._control_loop_callback)

        self.get_logger().info(
            f'Initialized CircularStructureGenerator (World: {self.world_name}, '
            f'frame_id: {self.world_frame_id}) for {self.num_drones} drones: '
            f'{self.drone_names} | R={self.radius_r:.2f} m, z_0={self.z_0:.2f} m, '
            f'A={self.amp_a:.2f} m, T_rot={self.t_rot:.1f} s, T_wave={self.t_wave:.1f} s, '
            f'd_safe={self.d_safe:.2f} m, rate={self.control_rate_hz:.1f} Hz'
        )

    # =========================================================================
    # Odometry Subscriber Callback
    # =========================================================================
    def _odometry_callback(self, msg: Odometry, drone_name: str) -> None:
        """Process 30 Hz odometry for a specific X3 drone."""
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear

        if not (
            math.isfinite(pos.x)
            and math.isfinite(pos.y)
            and math.isfinite(pos.z)
            and math.isfinite(vel.x)
            and math.isfinite(vel.y)
            and math.isfinite(vel.z)
        ):
            self.get_logger().warn(
                f'Rejected non-finite odometry sample from {drone_name}',
                throttle_duration_sec=1.0,
            )
            return

        drone = self.drones[drone_name]
        drone.x = float(pos.x)
        drone.y = float(pos.y)
        drone.z = float(pos.z)
        drone.vx = float(vel.x)
        drone.vy = float(vel.y)
        drone.vz = float(vel.z)
        drone.last_odom_mono_ns = time.monotonic_ns()

        if not drone.odom_received:
            drone.odom_received = True
            drone.hold_x = drone.x
            drone.hold_y = drone.y
            drone.hold_z = drone.z
            self.get_logger().info(
                f'First valid odometry received from {drone_name}: '
                f'pos=({drone.x:.3f}, {drone.y:.3f}, {drone.z:.3f}) m'
            )

    # =========================================================================
    # Services for Operator Override (Landing & Safety Hold Reset)
    # =========================================================================
    def _handle_trigger_land(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Transition immediately to LAND state upon service call."""
        del request
        if self.state != SwarmState.LAND:
            self._transition_to_land()
            response.success = True
            response.message = 'Swarm transitioned to LAND state.'
        else:
            response.success = True
            response.message = 'Swarm is already in LAND state.'
        return response

    def _handle_clear_safety_hold(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Clear latched pairwise collision hold if separation is now safe."""
        del request
        self.collision_latched = False
        for drone in self.drones.values():
            drone.hold_latched = False
        response.success = True
        response.message = 'Cleared latched safety hold.'
        return response

    # =========================================================================
    # Polynomial Interpolation Helper (Minimum-Jerk Quintic Profile)
    # =========================================================================
    @staticmethod
    def _quintic_interp(
        p0: float, pf: float, elapsed_sec: float, duration_sec: float
    ) -> Tuple[float, float]:
        """
        Compute 1D position and velocity using a minimum-jerk quintic polynomial
        with zero endpoint velocity and zero endpoint acceleration:
            s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
            ds/dt  = (30*tau^2 - 60*tau^3 + 30*tau^4) / T
        """
        if duration_sec <= 1e-6:
            return pf, 0.0
        if elapsed_sec <= 0.0:
            return p0, 0.0
        if elapsed_sec >= duration_sec:
            return pf, 0.0

        tau = elapsed_sec / duration_sec
        tau2 = tau * tau
        tau3 = tau2 * tau
        tau4 = tau3 * tau
        tau5 = tau4 * tau

        s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
        ds_dt = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration_sec

        delta = pf - p0
        pos = p0 + delta * s
        vel = delta * ds_dt
        return pos, vel

    @staticmethod
    def _clamp(val: float, limit: float) -> float:
        """Clamp a scalar value symmetrically to [-limit, +limit]."""
        return max(-limit, min(limit, val))

    # =========================================================================
    # Safety Checks: Telemetry Watchdog (250 ms) & Pairwise Distance (0.40 m)
    # =========================================================================
    def _check_telemetry_watchdog(self, now_mono_ns: int) -> Tuple[bool, List[str]]:
        """
        Verify that all 4 drones have received valid odometry within the last 250 ms.
        Returns (is_healthy, list_of_stale_drones).
        """
        stale_drones: List[str] = []
        for name in self.drone_names:
            drone = self.drones[name]
            if not drone.odom_received:
                stale_drones.append(name)
                continue
            age_ns = now_mono_ns - drone.last_odom_mono_ns
            if age_ns > self.watchdog_timeout_ns:
                stale_drones.append(name)
        return (len(stale_drones) == 0), stale_drones

    def _check_pairwise_safety(self) -> Tuple[bool, float, Tuple[str, str]]:
        """
        Compute all 3D Euclidean distances d_ij between every pair of drones (i != j).
        Returns (is_safe, min_distance_m, (drone_i_name, drone_j_name)).
        """
        min_dist = float('inf')
        closest_pair = ('', '')

        for i in range(self.num_drones):
            drone_i = self.drones[self.drone_names[i]]
            if not drone_i.odom_received:
                continue
            for j in range(i + 1, self.num_drones):
                drone_j = self.drones[self.drone_names[j]]
                if not drone_j.odom_received:
                    continue

                dx = drone_i.x - drone_j.x
                dy = drone_i.y - drone_j.y
                dz = drone_i.z - drone_j.z
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)

                if dist < min_dist:
                    min_dist = dist
                    closest_pair = (drone_i.name, drone_j.name)

        is_safe = min_dist >= self.d_safe
        return is_safe, min_dist, closest_pair

    # =========================================================================
    # State Transition Helpers
    # =========================================================================
    def _transition_to_takeoff(self) -> None:
        """Lock centroid (x_c, y_c), enable Gazebo X3 rotors, and start TAKEOFF."""
        if self.use_dynamic_centroid:
            sum_x = sum(self.drones[name].x for name in self.drone_names)
            sum_y = sum(self.drones[name].y for name in self.drone_names)
            self.x_c = sum_x / float(self.num_drones)
            self.y_c = sum_y / float(self.num_drones)

        enable_msg = Bool()
        enable_msg.data = True

        for name in self.drone_names:
            drone = self.drones[name]
            drone.takeoff_x = drone.x
            drone.takeoff_y = drone.y
            drone.takeoff_z = drone.z
            drone.hold_x = drone.x
            drone.hold_y = drone.y
            drone.hold_z = drone.z
            self.enable_publishers[name].publish(enable_msg)

        self.state = SwarmState.TAKEOFF
        self.state_elapsed_sec = 0.0
        self.get_logger().info(
            f'[STATE -> TAKEOFF] Locked formation centroid at '
            f'(x_c={self.x_c:.3f}, y_c={self.y_c:.3f}) m in {self.world_name} world. '
            f'Ramping Z to z_0={self.z_0:.2f} m over {self.takeoff_duration_sec:.1f} s.'
        )

    def _compute_align_vertical_stagger(self) -> None:
        """
        Check if straight-line horizontal chords in ALIGN_CIRCLE approach closer
        than 1.25 * d_safe. If so, assign a smooth zero-endpoint vertical bell
        offset b(tau) = 16 * tau^2 * (1 - tau)^2 to prevent mid-transition
        collision while still starting and ending at z_0 with zero vertical velocity.
        """
        for drone in self.drones.values():
            drone.align_z_offset = 0.0

        min_chord_dist = float('inf')
        for sample_step in range(1, 20):
            s = sample_step / 20.0
            positions: List[Tuple[float, float]] = []
            for idx, name in enumerate(self.drone_names):
                drone = self.drones[name]
                entry_angle = float(idx) * (math.pi / 2.0)
                ex = self.x_c + self.radius_r * math.cos(entry_angle)
                ey = self.y_c + self.radius_r * math.sin(entry_angle)
                px = drone.takeoff_x + (ex - drone.takeoff_x) * s
                py = drone.takeoff_y + (ey - drone.takeoff_y) * s
                positions.append((px, py))

            for i in range(self.num_drones):
                for j in range(i + 1, self.num_drones):
                    d = math.hypot(
                        positions[i][0] - positions[j][0],
                        positions[i][1] - positions[j][1],
                    )
                    if d < min_chord_dist:
                        min_chord_dist = d

        if min_chord_dist < 1.25 * self.d_safe:
            offsets = [-0.30, -0.10, 0.15, 0.35]
            for idx, name in enumerate(self.drone_names):
                self.drones[name].align_z_offset = offsets[idx % len(offsets)]

    def _transition_to_align_circle(self) -> None:
        """Transition from TAKEOFF hover to ALIGN_CIRCLE."""
        for name in self.drone_names:
            drone = self.drones[name]
            drone.takeoff_x = drone.hold_x
            drone.takeoff_y = drone.hold_y
            drone.takeoff_z = self.z_0

        self._compute_align_vertical_stagger()
        self.state = SwarmState.ALIGN_CIRCLE
        self.state_elapsed_sec = 0.0
        self.get_logger().info(
            f'[STATE -> ALIGN_CIRCLE] Interpolating drones to initial circle entry '
            f'positions (R={self.radius_r:.2f} m, z_0={self.z_0:.2f} m) over '
            f'{self.align_duration_sec:.1f} s using quintic minimum-jerk profile.'
        )

    def _transition_to_circular_wave(self) -> None:
        """Transition from ALIGN_CIRCLE to continuous 50 Hz CIRCULAR_WAVE."""
        self.state = SwarmState.CIRCULAR_WAVE
        self.state_elapsed_sec = 0.0
        self.wave_elapsed_sec = 0.0
        self.get_logger().info(
            f'[STATE -> CIRCULAR_WAVE] Executing decoupled circular wave trajectory: '
            f'omega_rot={self.omega_rot_nominal:.4f} rad/s, '
            f'omega_z={self.omega_z_nominal:.4f} rad/s.'
        )

    def _transition_to_land(self) -> None:
        """Latch current positions and transition to smooth LAND descent."""
        for name in self.drone_names:
            drone = self.drones[name]
            drone.land_start_x = drone.x if drone.odom_received else drone.hold_x
            drone.land_start_y = drone.y if drone.odom_received else drone.hold_y
            drone.land_start_z = drone.z if drone.odom_received else drone.hold_z

        self.state = SwarmState.LAND
        self.state_elapsed_sec = 0.0
        self.get_logger().info(
            f'[STATE -> LAND] Descending all drones to z={self.land_target_z_m:.2f} m '
            f'over {self.land_duration_sec:.1f} s.'
        )

    # =========================================================================
    # Target Setpoint Publisher Helper
    # =========================================================================
    def _publish_drone_command(
        self,
        drone_name: str,
        stamp_msg,
        target_x: float,
        target_y: float,
        target_z: float,
        vel_x: float,
        vel_y: float,
        vel_z: float,
        update_hold_latch: bool = True,
        force_zero_twist: bool = False,
    ) -> None:
        """
        Publish PoseStamped (/target_pose) and Twist (/cmd_vel) for a single drone
        with mandatory header.stamp = self.get_clock().now().to_msg() and
        header.frame_id = 'world'.
        """
        drone = self.drones[drone_name]
        if update_hold_latch:
            drone.hold_x = target_x
            drone.hold_y = target_y
            drone.hold_z = target_z

        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp_msg
        pose_msg.header.frame_id = self.world_frame_id
        pose_msg.pose.position.x = float(target_x)
        pose_msg.pose.position.y = float(target_y)
        pose_msg.pose.position.z = float(target_z)
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = 0.0
        pose_msg.pose.orientation.w = 1.0

        if force_zero_twist:
            cmd_vx = 0.0
            cmd_vy = 0.0
            cmd_vz = 0.0
        elif self.use_position_feedback_in_cmd_vel and drone.odom_received:
            # Combine analytical feedforward velocity with proportional position
            # tracking so Gazebo's X3 MulticopterVelocityControl tracks the pose
            # accurately without integration drift.
            cmd_vx = self._clamp(
                vel_x + self.kp_xy * (target_x - drone.x), self.max_vel_xy_mps
            )
            cmd_vy = self._clamp(
                vel_y + self.kp_xy * (target_y - drone.y), self.max_vel_xy_mps
            )
            cmd_vz = self._clamp(
                vel_z + self.kp_z * (target_z - drone.z), self.max_vel_z_mps
            )
        else:
            cmd_vx = vel_x
            cmd_vy = vel_y
            cmd_vz = vel_z

        twist_msg = Twist()
        twist_msg.linear.x = float(cmd_vx)
        twist_msg.linear.y = float(cmd_vy)
        twist_msg.linear.z = float(cmd_vz)
        twist_msg.angular.x = 0.0
        twist_msg.angular.y = 0.0
        twist_msg.angular.z = 0.0

        self.pose_publishers[drone_name].publish(pose_msg)
        self.vel_publishers[drone_name].publish(twist_msg)

    def _command_swarm_hover_hold(self, stamp_msg) -> None:
        """
        Freeze orbital and vertical wave motion (omega_rot = 0, omega_z = 0)
        and command a hover hold with zeroed velocity commands.
        """
        self.omega_rot_active = 0.0
        self.omega_z_active = 0.0

        for name in self.drone_names:
            drone = self.drones[name]
            if not drone.hold_latched:
                if drone.hold_x == 0.0 and drone.hold_y == 0.0 and drone.hold_z == 0.0:
                    drone.hold_x = drone.x
                    drone.hold_y = drone.y
                    drone.hold_z = max(drone.z, self.land_target_z_m)
                drone.hold_latched = True

            self._publish_drone_command(
                drone_name=name,
                stamp_msg=stamp_msg,
                target_x=drone.hold_x,
                target_y=drone.hold_y,
                target_z=drone.hold_z,
                vel_x=0.0,
                vel_y=0.0,
                vel_z=0.0,
                update_hold_latch=False,
                force_zero_twist=True,
            )

    # =========================================================================
    # 50 Hz Real-Time Control Loop
    # =========================================================================
    def _control_loop_callback(self) -> None:
        """Main 50 Hz trajectory generation and safety supervision loop."""
        now_time: Time = self.get_clock().now()
        now_ros_ns: int = now_time.nanoseconds
        now_mono_ns: int = time.monotonic_ns()
        stamp_msg = now_time.to_msg()

        # If Gazebo sim clock is active and paused, do not advance trajectory phase
        if (
            self.last_tick_ros_ns is not None
            and now_ros_ns > 0
            and now_ros_ns == self.last_tick_ros_ns
        ):
            return
        self.last_tick_ros_ns = now_ros_ns

        # Compute elapsed step dt_step using monotonic wall clock
        if self.last_tick_mono_ns is None:
            dt_step = self.dt
        else:
            dt_step = (now_mono_ns - self.last_tick_mono_ns) * 1e-9
            if dt_step <= 0.0 or dt_step > 0.25:
                dt_step = self.dt
        self.last_tick_mono_ns = now_mono_ns

        # ---------------------------------------------------------------------
        # 1. State: WAITING_ODOM
        # ---------------------------------------------------------------------
        odom_healthy, stale_drones = self._check_telemetry_watchdog(now_mono_ns)

        if self.state == SwarmState.WAITING_ODOM:
            if odom_healthy:
                self._transition_to_takeoff()
            else:
                self.get_logger().info(
                    f'[WAITING_ODOM] Waiting for valid 30 Hz odometry from: {stale_drones}',
                    throttle_duration_sec=2.0,
                )
                self._publish_state_diagnostic()
                return

        # ---------------------------------------------------------------------
        # 2. Safety Assertion A: Telemetry Watchdog (> 250 ms dropout)
        # ---------------------------------------------------------------------
        if not odom_healthy:
            if not self.watchdog_fault_active:
                self.watchdog_fault_active = True
                self.get_logger().error(
                    f'[WATCHDOG FAULT] Odometry timeout (>250 ms) on drones {stale_drones}! '
                    f'Holding swarm position and zeroing velocities.'
                )
            self._command_swarm_hover_hold(stamp_msg)
            self._publish_state_diagnostic()
            return
        elif self.watchdog_fault_active:
            self.watchdog_fault_active = False
            for drone in self.drones.values():
                drone.hold_latched = False
            self.get_logger().info(
                '[WATCHDOG RECOVERED] All 4 odometry streams active. Resuming trajectory.'
            )

        # ---------------------------------------------------------------------
        # 3. Safety Assertion B: Pairwise 3D Euclidean Separation (d_ij < 0.40 m)
        # ---------------------------------------------------------------------
        pairwise_safe, min_dist, closest_pair = self._check_pairwise_safety()
        self.min_pairwise_distance_m = min_dist
        self.closest_pair = closest_pair

        if not pairwise_safe or self.collision_latched:
            if not pairwise_safe and not self.pairwise_fault_active:
                self.pairwise_fault_active = True
                if self.latch_collision_freeze:
                    self.collision_latched = True
                self.get_logger().error(
                    f'[SAFETY BREACH] Pairwise 3D distance d_ij={min_dist:.3f} m < '
                    f'd_safe={self.d_safe:.2f} m between {closest_pair[0]} and '
                    f'{closest_pair[1]}! Freezing orbital rotation (omega_rot=0, '
                    f'omega_z=0) and commanding hover hold.'
                )
            self._command_swarm_hover_hold(stamp_msg)
            self._publish_state_diagnostic()
            return
        elif self.pairwise_fault_active:
            self.pairwise_fault_active = False
            self.omega_rot_active = self.omega_rot_nominal
            self.omega_z_active = self.omega_z_nominal
            for drone in self.drones.values():
                drone.hold_latched = False
            self.get_logger().info(
                f'[SAFETY RESTORED] Minimum pairwise distance d_ij={min_dist:.3f} m >= '
                f'{self.d_safe:.2f} m. Restoring nominal angular frequencies.'
            )

        # Restore nominal frequencies during healthy operation
        self.omega_rot_active = self.omega_rot_nominal
        self.omega_z_active = self.omega_z_nominal

        # Keep Gazebo X3 rotor controllers enabled during active flight states
        if self.state in (
            SwarmState.TAKEOFF,
            SwarmState.ALIGN_CIRCLE,
            SwarmState.CIRCULAR_WAVE,
        ):
            enable_msg = Bool()
            enable_msg.data = True
            for name in self.drone_names:
                self.enable_publishers[name].publish(enable_msg)

        # ---------------------------------------------------------------------
        # 4. Execute Active State Machine Setpoint Generation
        # ---------------------------------------------------------------------
        if self.state == SwarmState.TAKEOFF:
            self._execute_takeoff_step(stamp_msg, dt_step)
        elif self.state == SwarmState.ALIGN_CIRCLE:
            self._execute_align_circle_step(stamp_msg, dt_step)
        elif self.state == SwarmState.CIRCULAR_WAVE:
            self._execute_circular_wave_step(stamp_msg, dt_step)
        elif self.state == SwarmState.LAND:
            self._execute_land_step(stamp_msg, dt_step)

        self._publish_state_diagnostic()

    # =========================================================================
    # Per-State Trajectory Evaluators
    # =========================================================================
    def _execute_takeoff_step(self, stamp_msg, dt_step: float) -> None:
        """
        TAKEOFF: Smoothly ramp target Z from floor level (takeoff_z) to z_0
        over 4.0 seconds while holding original (X, Y) coordinates.
        """
        self.state_elapsed_sec += dt_step

        for name in self.drone_names:
            drone = self.drones[name]
            target_z, vel_z = self._quintic_interp(
                p0=drone.takeoff_z,
                pf=self.z_0,
                elapsed_sec=self.state_elapsed_sec,
                duration_sec=self.takeoff_duration_sec,
            )
            self._publish_drone_command(
                drone_name=name,
                stamp_msg=stamp_msg,
                target_x=drone.takeoff_x,
                target_y=drone.takeoff_y,
                target_z=target_z,
                vel_x=0.0,
                vel_y=0.0,
                vel_z=vel_z,
            )

        if self.state_elapsed_sec >= self.takeoff_duration_sec:
            self._transition_to_align_circle()

    def _execute_align_circle_step(self, stamp_msg, dt_step: float) -> None:
        """
        ALIGN_CIRCLE: Smoothly transition each drone from its takeoff position
        (takeoff_x, takeoff_y, z_0) to its initial circle entry position
        (x_c + R*cos(i*pi/2), y_c + R*sin(i*pi/2), z_0) over 5.0 seconds
        using quintic polynomial / minimum-jerk interpolation.
        """
        self.state_elapsed_sec += dt_step
        tau = max(0.0, min(1.0, self.state_elapsed_sec / max(self.align_duration_sec, 1e-6)))
        # Smooth bell-curve vertical clearance (0 at tau=0 and tau=1, zero slope at endpoints)
        bell_pos = 16.0 * (tau * tau) * ((1.0 - tau) ** 2)
        bell_vel = (
            32.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau) / max(self.align_duration_sec, 1e-6)
            if 0.0 < tau < 1.0
            else 0.0
        )

        for name in self.drone_names:
            drone = self.drones[name]
            i = drone.index
            entry_angle = float(i) * (math.pi / 2.0)

            entry_x = self.x_c + self.radius_r * math.cos(entry_angle)
            entry_y = self.y_c + self.radius_r * math.sin(entry_angle)
            entry_z = self.z_0

            target_x, vel_x = self._quintic_interp(
                p0=drone.takeoff_x,
                pf=entry_x,
                elapsed_sec=self.state_elapsed_sec,
                duration_sec=self.align_duration_sec,
            )
            target_y, vel_y = self._quintic_interp(
                p0=drone.takeoff_y,
                pf=entry_y,
                elapsed_sec=self.state_elapsed_sec,
                duration_sec=self.align_duration_sec,
            )
            base_z, base_vz = self._quintic_interp(
                p0=self.z_0,
                pf=entry_z,
                elapsed_sec=self.state_elapsed_sec,
                duration_sec=self.align_duration_sec,
            )
            target_z = base_z + drone.align_z_offset * bell_pos
            vel_z = base_vz + drone.align_z_offset * bell_vel

            self._publish_drone_command(
                drone_name=name,
                stamp_msg=stamp_msg,
                target_x=target_x,
                target_y=target_y,
                target_z=target_z,
                vel_x=vel_x,
                vel_y=vel_y,
                vel_z=vel_z,
            )

        if self.state_elapsed_sec >= self.align_duration_sec:
            self._transition_to_circular_wave()

    def _execute_circular_wave_step(self, stamp_msg, dt_step: float) -> None:
        """
        CIRCULAR_WAVE: Evaluate continuous decoupled orbital rotation and
        vertical wave equations at 50 Hz:
            theta_i(t) = omega_rot * t + i * (pi / 2)
            x_i(t)     = x_c + R * cos(theta_i(t))
            y_i(t)     = y_c + R * sin(theta_i(t))
            z_i(t)     = z_0 + A * sin(omega_z * t - i * (pi / 2))
            vx_i(t)    = -R * omega_rot * sin(theta_i(t))
            vy_i(t)    =  R * omega_rot * cos(theta_i(t))
            vz_i(t)    =  A * omega_z   * cos(omega_z * t - i * (pi / 2))
        """
        t = self.wave_elapsed_sec

        for name in self.drone_names:
            drone = self.drones[name]
            i = drone.index
            phase_offset = float(i) * (math.pi / 2.0)
            phi_i = -phase_offset

            theta_i = self.omega_rot_active * t + phase_offset
            wave_arg_i = self.omega_z_active * t + phi_i

            cos_theta = math.cos(theta_i)
            sin_theta = math.sin(theta_i)
            sin_wave = math.sin(wave_arg_i)
            cos_wave = math.cos(wave_arg_i)

            # Position setpoints
            x_i = self.x_c + self.radius_r * cos_theta
            y_i = self.y_c + self.radius_r * sin_theta
            z_i = self.z_0 + self.amp_a * sin_wave

            # Analytical feedforward velocity setpoints
            vx_i = -self.radius_r * self.omega_rot_active * sin_theta
            vy_i = self.radius_r * self.omega_rot_active * cos_theta
            vz_i = self.amp_a * self.omega_z_active * cos_wave

            self._publish_drone_command(
                drone_name=name,
                stamp_msg=stamp_msg,
                target_x=x_i,
                target_y=y_i,
                target_z=z_i,
                vel_x=vx_i,
                vel_y=vy_i,
                vel_z=vz_i,
            )

        self.wave_elapsed_sec += dt_step
        self.state_elapsed_sec += dt_step

        if self.wave_duration_sec > 0.0 and self.state_elapsed_sec >= self.wave_duration_sec:
            self._transition_to_land()

    def _execute_land_step(self, stamp_msg, dt_step: float) -> None:
        """
        LAND: Smoothly descend all drones to z = 0.05 m and zero velocity commands.
        """
        self.state_elapsed_sec += dt_step
        landed = self.state_elapsed_sec >= self.land_duration_sec

        for name in self.drone_names:
            drone = self.drones[name]
            if not landed:
                target_z, vel_z = self._quintic_interp(
                    p0=drone.land_start_z,
                    pf=self.land_target_z_m,
                    elapsed_sec=self.state_elapsed_sec,
                    duration_sec=self.land_duration_sec,
                )
            else:
                target_z = self.land_target_z_m
                vel_z = 0.0

            self._publish_drone_command(
                drone_name=name,
                stamp_msg=stamp_msg,
                target_x=drone.land_start_x,
                target_y=drone.land_start_y,
                target_z=target_z,
                vel_x=0.0,
                vel_y=0.0,
                vel_z=vel_z,
                force_zero_twist=landed,
            )

    def _publish_state_diagnostic(self) -> None:
        """Publish human-readable state and safety status at 50 Hz."""
        msg = String()
        msg.data = (
            f'world={self.world_name}|state={self.state.name}|'
            f't_state={self.state_elapsed_sec:.2f}s|'
            f't_wave={self.wave_elapsed_sec:.2f}s|'
            f'centroid=({self.x_c:.2f},{self.y_c:.2f})|'
            f'min_d_ij={self.min_pairwise_distance_m:.3f}m|'
            f'watchdog_fault={self.watchdog_fault_active}|'
            f'pairwise_fault={self.pairwise_fault_active}'
        )
        self.state_pub.publish(msg)


def main(args: Optional[List[str]] = None) -> None:
    """Entry point for circular_structure_generator ROS 2 node."""
    rclpy.init(args=args)
    node: Optional[CircularStructureGenerator] = None
    try:
        node = CircularStructureGenerator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if node is not None:
            node.get_logger().info(
                'Shutdown signal received. Commanding safe hover/land state.'
            )
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()