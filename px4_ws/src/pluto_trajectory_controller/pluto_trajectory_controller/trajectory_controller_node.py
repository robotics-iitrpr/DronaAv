#!/usr/bin/env python3
"""Cascaded localization trajectory controller for PX4 attitude/thrust offboard."""

import math
from typing import Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitude,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleStatus,
)
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from pluto_trajectory_controller.coordinate_frames import (
    acceleration_enu_to_px4_attitude,
)
from pluto_trajectory_controller.vehicle_topics import (
    px4_topic_prefix,
    resolve_target_system,
)

Vector3 = Tuple[float, float, float]
GAIN_PARAMETERS = ("kp_pos", "ki_pos", "kp_vel", "ki_vel", "kd_vel")
GRAVITY = 9.81


def _yaw_from_quaternion(q) -> float:
    """Extract PX4 NED yaw from a Hamilton quaternion ordered as w, x, y, z."""
    w, x, y, z = (float(value) for value in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _clip(value: float, lower: float, upper: float) -> float:
    return min(max(value, lower), upper)


def _vector_sub(left: Vector3, right: Vector3) -> Vector3:
    return tuple(a - b for a, b in zip(left, right))


def _vector_scale(vector: Vector3, scale: float) -> Vector3:
    return tuple(value * scale for value in vector)


class Px4TrajectoryController(Node):
    """Track ENU trajectories from localization and send PX4 attitude/thrust setpoints."""

    def __init__(self):
        super().__init__("pluto_trajectory_controller")

        self.declare_parameter("vehicle_name", "x500_0")
        self.declare_parameter("control_rate_hz", 50.0)
        self.declare_parameter("kp_pos", [1.0, 1.0, 1.0])
        self.declare_parameter("ki_pos", [0.08, 0.08, 0.03])
        self.declare_parameter("kp_vel", [2.0, 2.0, 2.5])
        self.declare_parameter("ki_vel", [0.25, 0.25, 0.15])
        self.declare_parameter("kd_vel", [0.0, 0.0, 0.0])
        self.declare_parameter("max_vel_xy", 0.5)
        self.declare_parameter("max_vel_z", 0.5)
        self.declare_parameter("max_tilt_deg", 15.0)
        self.declare_parameter("max_accel_z", 1.5)
        self.declare_parameter("hover_thrust", 0.76)
        self.declare_parameter("max_thrust", 0.9)
        self.declare_parameter("odom_velocity_filter_alpha", 0.35)
        self.declare_parameter("odom_timeout_sec", 0.30)
        self.declare_parameter("attitude_timeout_sec", 0.50)
        self.declare_parameter("setpoint_timeout_sec", 1.00)
        self.declare_parameter("offboard_warmup_sec", 1.2)
        self.declare_parameter("offboard_request_timeout_sec", 8.0)
        self.declare_parameter("hold_yaw_at_arm", True)
        self.declare_parameter("auto_arm", True)
        self.declare_parameter("odom_topic", "")
        self.declare_parameter("trajectory_setpoint_topic", "")
        self.declare_parameter("arm_topic", "")
        self.declare_parameter("armed_topic", "")
        self.declare_parameter("px4_namespace", "")
        self.declare_parameter(
            "px4_offboard_control_mode_topic",
            "",
        )
        self.declare_parameter(
            "px4_attitude_setpoint_topic",
            "",
        )
        self.declare_parameter(
            "px4_vehicle_command_topic",
            "",
        )
        self.declare_parameter(
            "px4_attitude_topic",
            "",
        )
        self.declare_parameter(
            "px4_vehicle_status_topic",
            "",
        )
        self.declare_parameter("target_system", 0)
        self.declare_parameter("target_component", 1)

        self.vehicle_name = str(self.get_parameter("vehicle_name").value).strip("/")
        if not self.vehicle_name:
            raise ValueError("vehicle_name must not be empty")
        rate_hz = float(self.get_parameter("control_rate_hz").value)
        if not math.isfinite(rate_hz) or rate_hz <= 0.0:
            raise ValueError("control_rate_hz must be positive and finite")
        self.control_period = 1.0 / rate_hz
        self.kp_pos = self._read_gain("kp_pos")
        self.ki_pos = self._read_gain("ki_pos")
        self.kp_vel = self._read_gain("kp_vel")
        self.ki_vel = self._read_gain("ki_vel")
        self.kd_vel = self._read_gain("kd_vel")
        self.max_vel_xy = self._positive_parameter("max_vel_xy")
        self.max_vel_z = self._positive_parameter("max_vel_z")
        self.max_tilt_deg = self._positive_parameter("max_tilt_deg")
        self.max_accel_z = self._positive_parameter("max_accel_z")
        self.hover_thrust = float(self.get_parameter("hover_thrust").value)
        self.max_thrust = float(self.get_parameter("max_thrust").value)
        self.odom_velocity_alpha = float(
            self.get_parameter("odom_velocity_filter_alpha").value
        )
        self.odom_timeout = self._positive_parameter("odom_timeout_sec")
        self.attitude_timeout = self._positive_parameter("attitude_timeout_sec")
        self.setpoint_timeout = self._positive_parameter("setpoint_timeout_sec")
        self.offboard_warmup = self._positive_parameter("offboard_warmup_sec")
        self.offboard_request_timeout = self._positive_parameter(
            "offboard_request_timeout_sec"
        )
        self.hold_yaw_at_arm = bool(self.get_parameter("hold_yaw_at_arm").value)
        self.auto_arm = bool(self.get_parameter("auto_arm").value)
        self.target_system = resolve_target_system(
            self.vehicle_name, int(self.get_parameter("target_system").value)
        )
        self.target_component = int(self.get_parameter("target_component").value)
        self._validate_operating_parameters()

        prefix = f"/{self.vehicle_name}"
        px4_prefix = px4_topic_prefix(
            self.vehicle_name,
            str(self.get_parameter("px4_namespace").value),
        )
        self.odom_topic = self._configured_topic(
            "odom_topic", f"{prefix}/vision/odom"
        )
        self.trajectory_topic = self._configured_topic(
            "trajectory_setpoint_topic", f"{prefix}/trajectory_setpoint"
        )
        self.arm_topic = self._configured_topic("arm_topic", f"{prefix}/arm")
        self.armed_topic = self._configured_topic("armed_topic", f"{prefix}/armed")
        self.px4_offboard_control_mode_topic = self._configured_topic(
            "px4_offboard_control_mode_topic",
            f"{px4_prefix}/in/offboard_control_mode",
        )
        self.px4_attitude_setpoint_topic = self._configured_topic(
            "px4_attitude_setpoint_topic",
            f"{px4_prefix}/in/vehicle_attitude_setpoint_v1",
        )
        self.px4_vehicle_command_topic = self._configured_topic(
            "px4_vehicle_command_topic",
            f"{px4_prefix}/in/vehicle_command_v1",
        )
        self.px4_attitude_topic = self._configured_topic(
            "px4_attitude_topic", f"{px4_prefix}/out/vehicle_attitude"
        )
        self.px4_vehicle_status_topic = self._configured_topic(
            "px4_vehicle_status_topic", f"{px4_prefix}/out/vehicle_status_v5"
        )

        self._px4_input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.position: Optional[Vector3] = None
        self.velocity: Vector3 = (0.0, 0.0, 0.0)
        self._previous_position: Optional[Vector3] = None
        self._previous_odom_time: Optional[float] = None
        self.last_odom_time: Optional[float] = None
        self.position_d: Vector3 = (0.0, 0.0, 0.0)
        self.velocity_d: Vector3 = (0.0, 0.0, 0.0)
        self.last_setpoint_time: Optional[float] = None
        self.last_attitude_time: Optional[float] = None
        self.yaw_measured = 0.0
        self.yaw_desired = 0.0
        self._setpoint_yaw: Optional[float] = None
        self.last_status_time: Optional[float] = None
        self.offboard_active = False
        self.px4_armed = False
        self.armed_published = False

        self.int_pos: Vector3 = (0.0, 0.0, 0.0)
        self.int_vel: Vector3 = (0.0, 0.0, 0.0)
        self.prev_err_vel: Vector3 = (0.0, 0.0, 0.0)
        self.arm_intent = False
        self.auto_arm_triggered = False
        self.arm_request_is_automatic = False
        self.arming_sensor_loss_reported = False
        self.arm_start_time: Optional[float] = None
        self.first_setpoint_stream_time: Optional[float] = None
        self.last_mode_command_time: Optional[float] = None
        self.arm_command_sent = False
        self.disarm_command_sent = False
        self.sensor_loss_reported = False
        self.setpoint_loss_reported = False

        self.add_on_set_parameters_callback(self._on_parameters_set)

        self.mode_pub = self.create_publisher(
            OffboardControlMode,
            self.px4_offboard_control_mode_topic,
            self._px4_input_qos,
        )
        self.attitude_setpoint_pub = self.create_publisher(
            VehicleAttitudeSetpoint,
            self.px4_attitude_setpoint_topic,
            self._px4_input_qos,
        )
        self.command_pub = self.create_publisher(
            VehicleCommand,
            self.px4_vehicle_command_topic,
            self._px4_input_qos,
        )
        self.armed_pub = self.create_publisher(Bool, self.armed_topic, 10)

        self.create_subscription(Odometry, self.odom_topic, self._odom_callback, 10)
        self.create_subscription(
            Odometry, self.trajectory_topic, self._trajectory_callback, 10
        )
        self.create_subscription(
            VehicleAttitude,
            self.px4_attitude_topic,
            self._attitude_callback,
            self._sensor_qos,
        )
        self.create_subscription(
            VehicleStatus,
            self.px4_vehicle_status_topic,
            self._status_callback,
            self._sensor_qos,
        )
        self.create_subscription(Bool, self.arm_topic, self._arm_topic_callback, 10)
        self.arm_service = self.create_service(
            SetBool, self.arm_topic, self._arm_service_callback
        )

        self.timer = self.create_timer(self.control_period, self._control_tick)
        self.get_logger().info(
            "PX4 attitude trajectory controller ready: "
            f"odom={self.odom_topic}, trajectory={self.trajectory_topic}, "
            f"attitude={self.px4_attitude_topic}, "
            f"attitude setpoint={self.px4_attitude_setpoint_topic}, "
            f"system_id={self.target_system}, "
            f"auto_arm={self.auto_arm}"
        )

    def _read_gain(self, name: str) -> Vector3:
        values = tuple(float(value) for value in self.get_parameter(name).value)
        if len(values) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError(f"{name} must contain three finite numbers")
        return values

    def _positive_parameter(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be a positive finite number")
        return value

    def _validate_operating_parameters(self):
        if not 0.0 < self.max_tilt_deg < 45.0:
            raise ValueError("max_tilt_deg must be between 0 and 45 degrees")
        if not 0.0 < self.hover_thrust < 1.0:
            raise ValueError("hover_thrust must be between 0 and 1")
        if not self.hover_thrust < self.max_thrust <= 1.0:
            raise ValueError("max_thrust must be above hover_thrust and at most 1")
        if not 0.0 < self.odom_velocity_alpha <= 1.0:
            raise ValueError("odom_velocity_filter_alpha must be in (0, 1]")

    def _configured_topic(self, parameter: str, default: str) -> str:
        return str(self.get_parameter(parameter).value).strip() or default

    def _on_parameters_set(self, parameters):
        updates = {}
        for parameter in parameters:
            if parameter.name == "control_rate_hz":
                return SetParametersResult(
                    successful=False,
                    reason="control_rate_hz takes effect after restarting the node",
                )
            if parameter.name in GAIN_PARAMETERS:
                try:
                    values = tuple(float(value) for value in parameter.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must contain three numbers",
                    )
                if len(values) != 3 or not all(math.isfinite(value) for value in values):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must contain three finite numbers",
                    )
                updates[parameter.name] = values
            elif parameter.name == "hold_yaw_at_arm":
                updates[parameter.name] = bool(parameter.value)
            elif parameter.name == "auto_arm":
                updates[parameter.name] = bool(parameter.value)
            elif parameter.name in {
                "max_vel_xy",
                "max_vel_z",
                "max_tilt_deg",
                "max_accel_z",
                "odom_timeout_sec",
                "attitude_timeout_sec",
                "setpoint_timeout_sec",
                "offboard_warmup_sec",
                "offboard_request_timeout_sec",
            }:
                try:
                    value = float(parameter.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must be numeric",
                    )
                if not math.isfinite(value) or value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must be positive and finite",
                    )
                if parameter.name == "max_tilt_deg" and value >= 45.0:
                    return SetParametersResult(
                        successful=False,
                        reason="max_tilt_deg must be below 45 degrees",
                    )
                updates[parameter.name] = value
            elif parameter.name in {
                "hover_thrust",
                "max_thrust",
                "odom_velocity_filter_alpha",
            }:
                try:
                    value = float(parameter.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must be numeric",
                    )
                if not math.isfinite(value):
                    return SetParametersResult(
                        successful=False,
                        reason=f"{parameter.name} must be finite",
                    )
                updates[parameter.name] = value

        candidate_hover = updates.get("hover_thrust", self.hover_thrust)
        candidate_max = updates.get("max_thrust", self.max_thrust)
        candidate_alpha = updates.get(
            "odom_velocity_filter_alpha", self.odom_velocity_alpha
        )
        if not 0.0 < candidate_hover < candidate_max <= 1.0:
            return SetParametersResult(
                successful=False,
                reason="require 0 < hover_thrust < max_thrust <= 1",
            )
        if not 0.0 < candidate_alpha <= 1.0:
            return SetParametersResult(
                successful=False,
                reason="odom_velocity_filter_alpha must be in (0, 1]",
            )
        for name, value in updates.items():
            attribute = {
                "odom_velocity_filter_alpha": "odom_velocity_alpha",
                "odom_timeout_sec": "odom_timeout",
                "attitude_timeout_sec": "attitude_timeout",
                "setpoint_timeout_sec": "setpoint_timeout",
                "offboard_warmup_sec": "offboard_warmup",
                "offboard_request_timeout_sec": "offboard_request_timeout",
            }.get(name, name)
            setattr(self, attribute, value)
        return SetParametersResult(successful=True)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _now_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    @staticmethod
    def _finite_vector(vector: Vector3) -> bool:
        return all(math.isfinite(value) for value in vector)

    def _odom_callback(self, message: Odometry):
        if message.header.frame_id and message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring odometry frame {message.header.frame_id!r}; expected 'world'"
            )
            return
        point = message.pose.pose.position
        position = (float(point.x), float(point.y), float(point.z))
        if not self._finite_vector(position):
            self.get_logger().warning("Ignoring non-finite localization odometry")
            return

        now = self._now()
        if self._previous_position is not None and self._previous_odom_time is not None:
            sample_dt = now - self._previous_odom_time
            if 1e-3 <= sample_dt <= 0.5:
                measured = _vector_scale(
                    _vector_sub(position, self._previous_position),
                    1.0 / sample_dt,
                )
                measured = tuple(_clip(value, -5.0, 5.0) for value in measured)
                alpha = self.odom_velocity_alpha
                self.velocity = tuple(
                    alpha * sample + (1.0 - alpha) * previous
                    for sample, previous in zip(measured, self.velocity)
                )
            else:
                self.velocity = (0.0, 0.0, 0.0)
        else:
            self.velocity = (0.0, 0.0, 0.0)

        self.position = position
        self._previous_position = position
        self._previous_odom_time = now
        self.last_odom_time = now

    def _trajectory_callback(self, message: Odometry):
        if message.header.frame_id and message.header.frame_id != "world":
            self.get_logger().warning(
                f"Ignoring trajectory frame {message.header.frame_id!r}; expected 'world'"
            )
            return
        point = message.pose.pose.position
        velocity = message.twist.twist.linear
        position_d = (float(point.x), float(point.y), float(point.z))
        velocity_d = (float(velocity.x), float(velocity.y), float(velocity.z))
        if not self._finite_vector(position_d + velocity_d):
            self.get_logger().warning("Ignoring non-finite trajectory setpoint")
            return
        self.position_d = position_d
        self.velocity_d = velocity_d
        orientation = message.pose.pose.orientation
        quaternion = (
            float(orientation.w),
            float(orientation.x),
            float(orientation.y),
            float(orientation.z),
        )
        if (
            all(math.isfinite(value) for value in quaternion)
            and sum(value * value for value in quaternion) >= 1e-12
        ):
            self._setpoint_yaw = self._enu_yaw_to_ned(
                _yaw_from_quaternion(quaternion)
            )
        else:
            self._setpoint_yaw = None
        self.last_setpoint_time = self._now()

    def _attitude_callback(self, message: VehicleAttitude):
        quaternion = tuple(float(value) for value in message.q)
        if len(quaternion) != 4 or not all(math.isfinite(v) for v in quaternion):
            return
        norm_squared = sum(value * value for value in quaternion)
        if norm_squared < 1e-12:
            return
        self.yaw_measured = _yaw_from_quaternion(quaternion)
        self.last_attitude_time = self._now()

    def _status_callback(self, message: VehicleStatus):
        self.offboard_active = (
            message.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )
        self.px4_armed = message.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if self.px4_armed:
            self.auto_arm_triggered = True
        self.last_status_time = self._now()

    @staticmethod
    def _enu_yaw_to_ned(yaw_enu: float) -> float:
        return _wrap_angle(math.pi / 2.0 - yaw_enu)

    def _fresh(self, received_at: Optional[float], timeout: float) -> bool:
        if received_at is None:
            return False
        age = self._now() - received_at
        return 0.0 <= age <= timeout

    def _stale_sensor_names(self) -> Tuple[str, ...]:
        stale = []
        if self.position is None or not self._fresh(
            self.last_odom_time, self.odom_timeout
        ):
            stale.append("localization odometry")
        if not self._fresh(self.last_attitude_time, self.attitude_timeout):
            stale.append("PX4 attitude")
        if not self._fresh(self.last_status_time, self.attitude_timeout):
            stale.append("PX4 vehicle status")
        return tuple(stale)

    def _sensors_ready(self) -> bool:
        return not self._stale_sensor_names()

    def _reset_integrators(self):
        self.int_pos = (0.0, 0.0, 0.0)
        self.int_vel = (0.0, 0.0, 0.0)
        self.prev_err_vel = (0.0, 0.0, 0.0)

    def _arm_topic_callback(self, message: Bool):
        accepted, reason = self._request_arm(bool(message.data))
        if not accepted:
            self.get_logger().error(reason)

    def _arm_service_callback(
        self, request: SetBool.Request, response: SetBool.Response
    ):
        accepted, reason = self._request_arm(bool(request.data))
        response.success = accepted
        response.message = reason
        return response

    def _request_arm(self, arm: bool, automatic: bool = False):
        if not arm:
            self.auto_arm_triggered = True
            should_send_disarm = self.px4_armed or self.arm_command_sent
            self.arm_intent = False
            self.arm_request_is_automatic = False
            self.arm_start_time = None
            self.arm_command_sent = False
            self.last_mode_command_time = None
            if should_send_disarm and not self.disarm_command_sent:
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0
                )
                self.disarm_command_sent = True
            return True, f"Disarm requested for {self.vehicle_name}"

        if self.px4_armed:
            return True, f"{self.vehicle_name} is already armed"
        if not self._sensors_ready():
            return (
                False,
                "Refusing to arm: fresh localization odometry, PX4 attitude, "
                "and PX4 vehicle status are required",
            )
        self.arm_intent = True
        self.auto_arm_triggered = True
        self.arm_request_is_automatic = automatic
        self.arm_start_time = self._now()
        self.last_mode_command_time = None
        self.arm_command_sent = False
        self.disarm_command_sent = False
        self.arming_sensor_loss_reported = False
        self._reset_integrators()
        self.position_d = self.position
        self.velocity_d = (0.0, 0.0, 0.0)
        self.yaw_desired = self.yaw_measured
        return True, f"Offboard arming sequence started for {self.vehicle_name}"

    def _send_vehicle_command(
        self, command: int, param1: float, param2: float = 0.0
    ):
        message = VehicleCommand()
        message.timestamp = self._now_us()
        message.command = command
        message.param1 = float(param1)
        message.param2 = float(param2)
        message.target_system = self.target_system
        message.target_component = self.target_component
        message.source_system = self.target_system
        message.source_component = self.target_component
        message.from_external = True
        self.command_pub.publish(message)

    def _publish_attitude_stream(self):
        now = self._now()
        timestamp = self._now_us()
        mode = OffboardControlMode()
        mode.timestamp = timestamp
        mode.position = False
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = True
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False
        self.mode_pub.publish(mode)

        attitude_fresh = self._fresh(
            self.last_attitude_time, self.attitude_timeout
        )
        odom_fresh = (
            self.position is not None
            and self._fresh(self.last_odom_time, self.odom_timeout)
        )
        trajectory_fresh = self._fresh(
            self.last_setpoint_time, self.setpoint_timeout
        )

        if attitude_fresh:
            yaw = self.yaw_desired if self.hold_yaw_at_arm else (
                self._setpoint_yaw
                if self._setpoint_yaw is not None and trajectory_fresh
                else self.yaw_measured
            )
        else:
            yaw = self.yaw_desired

        if odom_fresh:
            if trajectory_fresh:
                self.sensor_loss_reported = False
                self.setpoint_loss_reported = False
            elif not self.setpoint_loss_reported:
                self.position_d = self.position
                self.velocity_d = (0.0, 0.0, 0.0)
                self.int_pos = (0.0, 0.0, 0.0)
                self.get_logger().warning(
                    "Trajectory setpoint is stale; holding the current localization position"
                )
                self.setpoint_loss_reported = True
            acceleration = self._compute_acceleration()
        else:
            acceleration = (0.0, 0.0, 0.0)
            self._reset_integrators()
            if not odom_fresh and not self.sensor_loss_reported:
                self.get_logger().warning(
                    "Localization odometry is stale; commanding level hover attitude"
                )
                self.sensor_loss_reported = True

        quaternion, thrust_ratio = acceleration_enu_to_px4_attitude(
            acceleration, yaw
        )
        thrust = _clip(
            self.hover_thrust * thrust_ratio,
            0.0,
            self.max_thrust,
        )
        setpoint = VehicleAttitudeSetpoint()
        setpoint.timestamp = timestamp
        setpoint.yaw_sp_move_rate = 0.0
        setpoint.q_d = list(quaternion)
        setpoint.thrust_body = [0.0, 0.0, -thrust]
        self.attitude_setpoint_pub.publish(setpoint)
        if self.first_setpoint_stream_time is None:
            self.first_setpoint_stream_time = now

    def _compute_acceleration(self) -> Vector3:
        dt = self.control_period
        error_position = _vector_sub(self.position_d, self.position)
        self.int_pos = tuple(
            _clip(value + error * dt, -0.6, 0.6)
            for value, error in zip(self.int_pos, error_position)
        )
        velocity_command = tuple(
            feedforward + kp * error + ki * integral
            for feedforward, kp, error, ki, integral in zip(
                self.velocity_d,
                self.kp_pos,
                error_position,
                self.ki_pos,
                self.int_pos,
            )
        )
        horizontal_speed = math.hypot(velocity_command[0], velocity_command[1])
        if horizontal_speed > self.max_vel_xy:
            scale = self.max_vel_xy / horizontal_speed
            velocity_command = (
                velocity_command[0] * scale,
                velocity_command[1] * scale,
                velocity_command[2],
            )
        velocity_command = (
            velocity_command[0],
            velocity_command[1],
            _clip(velocity_command[2], -self.max_vel_z, self.max_vel_z),
        )

        error_velocity = _vector_sub(velocity_command, self.velocity)
        previous_int_vel = self.int_vel
        candidate_int_vel = tuple(
            _clip(value + error * dt, -2.5, 2.5)
            for value, error in zip(self.int_vel, error_velocity)
        )
        derivative_velocity = _vector_scale(
            _vector_sub(error_velocity, self.prev_err_vel), 1.0 / dt
        )
        self.prev_err_vel = error_velocity
        acceleration = tuple(
            kp * error + ki * integral + kd * derivative
            for kp, error, ki, integral, kd, derivative in zip(
                self.kp_vel,
                error_velocity,
                self.ki_vel,
                candidate_int_vel,
                self.kd_vel,
                derivative_velocity,
            )
        )

        vertical_min = max(-self.max_accel_z, -GRAVITY + 1e-6)
        vertical_max = min(
            self.max_accel_z,
            GRAVITY * (self.max_thrust / self.hover_thrust - 1.0),
        )
        if (
            acceleration[2] > vertical_max and error_velocity[2] > 0.0
        ) or (acceleration[2] < vertical_min and error_velocity[2] < 0.0):
            rejected_integral = candidate_int_vel[2]
            candidate_int_vel = (
                candidate_int_vel[0],
                candidate_int_vel[1],
                previous_int_vel[2],
            )
            acceleration = (
                acceleration[0],
                acceleration[1],
                acceleration[2]
                - self.ki_vel[2]
                * (rejected_integral - previous_int_vel[2]),
            )
        self.int_vel = candidate_int_vel

        max_horizontal_accel = GRAVITY * math.tan(
            math.radians(self.max_tilt_deg)
        )
        horizontal_accel = math.hypot(acceleration[0], acceleration[1])
        if horizontal_accel > max_horizontal_accel:
            scale = max_horizontal_accel / horizontal_accel
            acceleration = (
                acceleration[0] * scale,
                acceleration[1] * scale,
                acceleration[2],
            )
        return (
            acceleration[0],
            acceleration[1],
            _clip(acceleration[2], vertical_min, vertical_max),
        )

    def _advance_arming(self):
        if not self.arm_intent:
            return
        now = self._now()
        if self.px4_armed:
            self.arm_intent = False
            self.arm_start_time = None
            self.arm_request_is_automatic = False
            return
        if self.arm_start_time is None:
            self.arm_start_time = now
        if now - self.arm_start_time > self.offboard_request_timeout:
            self.get_logger().error(
                "Arming timed out waiting for fresh sensor data and PX4 mode confirmation"
            )
            self.arm_intent = False
            self.arm_start_time = None
            if self.arm_request_is_automatic and self.auto_arm:
                self.auto_arm_triggered = False
            self.arm_request_is_automatic = False
            return

        stale_sensors = self._stale_sensor_names()
        if stale_sensors:
            if not self.arming_sensor_loss_reported:
                self.get_logger().warning(
                    "Waiting to arm; stale sensor data: "
                    + ", ".join(stale_sensors)
                )
                self.arming_sensor_loss_reported = True
            return
        self.arming_sensor_loss_reported = False

        stream_ready = (
            self.first_setpoint_stream_time is not None
            and now - self.first_setpoint_stream_time >= self.offboard_warmup
        )
        if not self.offboard_active:
            if (
                stream_ready
                and (
                    self.last_mode_command_time is None
                    or now - self.last_mode_command_time >= 1.0
                )
            ):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0
                )
                self.last_mode_command_time = now
            return

        if not self.arm_command_sent:
            self._send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0
            )
            self.arm_command_sent = True
            self.get_logger().info("PX4 confirmed Offboard mode; sent arm command")

    def _control_tick(self):
        self._publish_attitude_stream()
        if (
            self.auto_arm
            and not self.auto_arm_triggered
            and not self.px4_armed
            and self._sensors_ready()
        ):
            accepted, reason = self._request_arm(True, automatic=True)
            if accepted:
                self.get_logger().info(f"Auto-arm: {reason}")
        self._advance_arming()
        if self.armed_published != self.px4_armed:
            self.armed_published = self.px4_armed
            self.armed_pub.publish(Bool(data=self.px4_armed))
            self.disarm_command_sent = False


def main(args=None):
    rclpy.init(args=args)
    node = Px4TrajectoryController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
