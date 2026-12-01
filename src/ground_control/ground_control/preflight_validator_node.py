#!/usr/bin/env python3
"""ROS 2 Pre-Flight Validator, 4-Layer Pipeline Health Auditor & Motor Test Orchestrator.

Compatible with ROS 2 Humble (Python 3.10 Airlink) and ROS 2 Jazzy (Python 3.12).
Supports live ROS graph + telemetry auditing AND standalone --mock scenario testing.
"""

import argparse
from collections import deque
from functools import partial
import json
import math
from pathlib import Path
import re
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Set, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, Int32MultiArray, String

from ground_control.preflight_validator_core import (
    CheckStatus,
    PreFlightValidatorCore,
    evaluate_formation_algorithm,
    evaluate_pipeline_edge,
    load_preflight_config,
    make_check,
)

try:
    from custom_msgs.msg import PlutoMsg, SensorMsg
except ImportError:
    PlutoMsg = None  # type: ignore[assignment]
    SensorMsg = None  # type: ignore[assignment]


OBSERVER_NODE_NAMES: Set[str] = {
    'ground_control_websocket_server',
    'ground_control_video_server',
    'preflight_validator',
    'ground_control_preflight_validator',
}

MOCK_SCENARIOS = (
    'all_pass',
    'imu_tilt',
    'tilted',
    'low_battery',
    'too_close',
    'algo_fov_breach',
    'fov_breach',
    'pipeline_broken',
    'comms_broken',
    'warmup',
)


def _check_qos_pair_compatible(pub_qos: Any, sub_qos: Any) -> Tuple[bool, str]:
    """Verify DDS/ROS 2 Reliability & Durability compatibility between pub and sub."""
    pub_rel = getattr(pub_qos, 'reliability', ReliabilityPolicy.RELIABLE)
    sub_rel = getattr(sub_qos, 'reliability', ReliabilityPolicy.BEST_EFFORT)
    pub_dur = getattr(pub_qos, 'durability', DurabilityPolicy.VOLATILE)
    sub_dur = getattr(sub_qos, 'durability', DurabilityPolicy.VOLATILE)

    p_rel_s = 'BEST_EFFORT' if pub_rel == ReliabilityPolicy.BEST_EFFORT else 'RELIABLE'
    s_rel_s = 'BEST_EFFORT' if sub_rel == ReliabilityPolicy.BEST_EFFORT else 'RELIABLE'

    if (
        pub_rel == ReliabilityPolicy.BEST_EFFORT
        and sub_rel == ReliabilityPolicy.RELIABLE
    ):
        return False, f'Pub={p_rel_s} -> Sub={s_rel_s} (INCOMPATIBLE)'
    if (
        pub_dur == DurabilityPolicy.VOLATILE
        and sub_dur == DurabilityPolicy.TRANSIENT_LOCAL
    ):
        return False, 'Pub=VOLATILE -> Sub=TRANSIENT_LOCAL (INCOMPATIBLE)'
    return True, f'{p_rel_s}->{s_rel_s}'


def _extract_numeric_id(drone_ns: str, fallback_idx: int) -> int:
    match = re.search(r'(\d+)$', drone_ns)
    if match:
        val = int(match.group(1))
        return val if val >= 1 else val + 1
    return fallback_idx + 1


class PreFlightValidatorNode(Node):
    """ROS 2 Pre-Flight Validator publishing /swarm/preflight_status at 4 Hz."""

    def __init__(
        self,
        cli_mock: bool = False,
        cli_scenario: str = 'all_pass',
        cli_profile: str = '',
    ) -> None:
        super().__init__('preflight_validator')

        self.declare_parameter('config_file', '')
        self.declare_parameter('profile', cli_profile or 'sim_circular_x3')
        self.declare_parameter('num_drones', 4)
        self.declare_parameter('publish_rate_hz', 4.0)
        self.declare_parameter('mock_mode', bool(cli_mock))
        self.declare_parameter('mock_scenario', cli_scenario or 'all_pass')

        cfg_file_raw = str(self.get_parameter('config_file').value).strip()
        cfg_path = Path(cfg_file_raw) if cfg_file_raw else None
        config = load_preflight_config(cfg_path)

        profile_id = str(self.get_parameter('profile').value).strip()
        num_drones = int(self.get_parameter('num_drones').value)
        self.publish_rate_hz: float = max(
            1.0, min(10.0, float(self.get_parameter('publish_rate_hz').value))
        )
        self.mock_mode: bool = bool(self.get_parameter('mock_mode').value)
        self.mock_scenario: str = str(self.get_parameter('mock_scenario').value).strip()
        if self.mock_scenario not in MOCK_SCENARIOS:
            self.mock_scenario = 'all_pass'

        now_sec = time.monotonic()
        self.core = PreFlightValidatorCore(
            config=config,
            profile_id=profile_id,
            num_drones=num_drones,
            now_sec=now_sec,
        )

        self._topic_rx_times: Dict[str, Deque[float]] = {}
        self._dynamic_subs: List[Any] = []
        self._motor_pubs: Dict[int, Any] = {}

        # Motor test orchestration state
        self._motor_orch_lock = threading.Lock()
        self._motor_cancel_event = threading.Event()
        self._motor_active_pulse: Optional[Dict[str, Any]] = None
        self._cached_pipeline_hops: Dict[str, Dict[str, Any]] = {}

        self.status_pub = self.create_publisher(String, '/swarm/preflight_status', 10)
        self.dryrun_result_pub = self.create_publisher(
            String, '/swarm/preflight_dryrun_result', 10
        )

        for d_idx in range(1, 11):
            self._motor_pubs[d_idx] = self.create_publisher(
                String, f'/d{d_idx}_motor_test', 10
            )

        self.create_subscription(
            String, '/swarm/preflight_ack', self._on_preflight_ack, 10
        )
        self.create_subscription(
            String, '/swarm/preflight_dryrun', self._on_preflight_dryrun, 10
        )
        self.create_subscription(
            String, '/swarm/motor_test', self._on_motor_test_request, 10
        )
        self.create_subscription(
            Empty, '/swarm/emergency_stop', self._on_estop, 10
        )
        self.create_subscription(
            String, '/swarm/state', self._on_swarm_state, 10
        )
        self.create_subscription(
            String, '/aruco/diagnostics', self._on_aruco_diagnostics, 10
        )
        self.create_subscription(
            Bool, '/aruco/origin_locked', self._on_origin_locked, 10
        )
        self.create_subscription(
            Bool, '/swarm/bypass_localization', self._on_bypass_localization, 10
        )

        self._setup_profile_subscriptions()

        if self.mock_mode:
            self._apply_mock_scenario_initial_state()
            self.mock_feed_timer = self.create_timer(0.05, self._tick_mock_telemetry)
        self.pipeline_timer = self.create_timer(0.5, self._audit_pipeline_health)
        self.publish_timer = self.create_timer(
            1.0 / self.publish_rate_hz, self._publish_status_tick
        )

        self.get_logger().info(
            f'PreFlightValidator started (profile={self.core.profile_id}, '
            f'N={self.core.num_drones}, mock={self.mock_mode}, scenario={self.mock_scenario}).'
        )

    def _record_topic_rx(self, topic: str, now_sec: float) -> None:
        dq = self._topic_rx_times.get(topic)
        if dq is None:
            dq = deque(maxlen=240)
            self._topic_rx_times[topic] = dq
        dq.append(now_sec)
        cutoff = now_sec - 2.0
        while dq and dq[0] < cutoff:
            dq.popleft()

    def _topic_hz_and_age(self, topic: str, now_sec: float) -> Tuple[float, Optional[float]]:
        dq = self._topic_rx_times.get(topic)
        if not dq:
            return 0.0, None
        cutoff = now_sec - 2.0
        while dq and dq[0] < cutoff:
            dq.popleft()
        if not dq:
            return 0.0, None
        age_ms = max(0.0, (now_sec - dq[-1]) * 1000.0)
        if len(dq) >= 2:
            span = max(1e-3, dq[-1] - dq[0])
            hz = (len(dq) - 1) / span
        else:
            hz = 0.0
        return hz, age_ms

    def _clear_dynamic_subscriptions(self) -> None:
        for sub in self._dynamic_subs:
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass
        self._dynamic_subs.clear()

    def _setup_profile_subscriptions(self) -> None:
        self._clear_dynamic_subscriptions()
        prof = self.core.profile_cfg
        topics_cfg = prof.get('topics', {})

        for idx, ns in enumerate(self.core.drone_ids):
            num_id = _extract_numeric_id(ns, idx)
            odom_topic = str(topics_cfg.get('odometry', '/{ns}/odometry')).replace('{ns}', ns)
            self._dynamic_subs.append(
                self.create_subscription(
                    Odometry,
                    odom_topic,
                    partial(self._on_odom, drone_ns=ns, topic_name=odom_topic),
                    qos_profile_sensor_data,
                )
            )
            # Subscribe to /d{id}_odom fallback if different
            alt_odom = f'/d{num_id}_odom'
            if alt_odom != odom_topic:
                self._dynamic_subs.append(
                    self.create_subscription(
                        Odometry,
                        alt_odom,
                        partial(self._on_odom, drone_ns=ns, topic_name=alt_odom),
                        qos_profile_sensor_data,
                    )
                )

            fc_topic = f'/d{num_id}_fc_status'
            self._dynamic_subs.append(
                self.create_subscription(
                    String,
                    fc_topic,
                    partial(self._on_fc_status, drone_ns=ns, topic_name=fc_topic),
                    10,
                )
            )

            if SensorMsg is not None:
                sens_topic = f'/d{num_id}_sensor_data'
                self._dynamic_subs.append(
                    self.create_subscription(
                        SensorMsg,
                        sens_topic,
                        partial(self._on_sensor_msg, drone_ns=ns, topic_name=sens_topic),
                        10,
                    )
                )

            if PlutoMsg is not None:
                cmd_topic = f'/d{num_id}_drone_command'
                self._dynamic_subs.append(
                    self.create_subscription(
                        PlutoMsg,
                        cmd_topic,
                        partial(self._on_pluto_cmd, drone_ns=ns),
                        10,
                    )
                )

            # Track controller_node setpoint Hz so Hop 2 (Traj -> Ctrl) stays green without /swarm/state
            sp_topic = f'/d{num_id}_trajectory_setpoint'
            self._dynamic_subs.append(
                self.create_subscription(
                    Odometry,
                    sp_topic,
                    lambda _msg, _t=sp_topic: self._record_topic_rx(_t, time.monotonic()),
                    10,
                )
            )

            rc_arr_topic = f'/{ns}/magis_rc'
            self._dynamic_subs.append(
                self.create_subscription(
                    Int32MultiArray,
                    rc_arr_topic,
                    partial(self._on_magis_rc_array, drone_ns=ns),
                    10,
                )
            )

            arm_topic = str(topics_cfg.get('armed', '/{ns}/arm')).replace('{ns}', ns)
            self._dynamic_subs.append(
                self.create_subscription(
                    Bool,
                    arm_topic,
                    partial(self._on_armed_bool, drone_ns=ns),
                    10,
                )
            )

    def _on_odom(self, msg: Odometry, drone_ns: str, topic_name: str) -> None:
        if self.mock_mode:
            return
        now_sec = time.monotonic()
        self._record_topic_rx(topic_name, now_sec)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        self.core.ingest_odometry(
            drone_ns,
            {
                'x': p.x,
                'y': p.y,
                'z': p.z,
                'qx': q.x,
                'qy': q.y,
                'qz': q.z,
                'qw': q.w,
                'vx': v.x,
                'vy': v.y,
                'vz': v.z,
                'wx': w.x,
                'wy': w.y,
                'wz': w.z,
            },
            now_sec,
        )

    def _on_fc_status(self, msg: String, drone_ns: str, topic_name: str) -> None:
        if self.mock_mode:
            return
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            data = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        now_sec = time.monotonic()
        if bool(data.get('tcp_connected', data.get('connected', True))):
            self._record_topic_rx(topic_name, now_sec)
        self.core.ingest_fc_status(drone_ns, data, now_sec)

    def _on_sensor_msg(self, msg: Any, drone_ns: str, topic_name: str) -> None:
        if self.mock_mode:
            return
        buf = self.core.buffers.get(drone_ns)
        now_sec = time.monotonic()
        # Only use /dN_sensor_data if higher-precision /dN_fc_status is not streaming
        if buf is not None and (now_sec - buf.last_imu_ts) < 0.25:
            return
        self._record_topic_rx(topic_name, now_sec)
        self.core.ingest_fc_status(
            drone_ns,
            {
                'connected': True,
                'roll_deg': float(msg.roll),
                'pitch_deg': float(msg.pitch),
                'yaw_deg': float(msg.yaw),
                'acc_x': float(msg.acc_x),
                'acc_y': float(msg.acc_y),
                'acc_z': float(msg.acc_z),
                'gyro_x': float(msg.gyro_x),
                'gyro_y': float(msg.gyro_y),
                'gyro_z': float(msg.gyro_z),
                'battery_v': float(msg.battery),
                'has_raw_imu': True,
            },
            now_sec,
        )

    def _on_pluto_cmd(self, msg: Any, drone_ns: str) -> None:
        if self.mock_mode:
            return
        buf = self.core.buffers.get(drone_ns)
        if buf is None:
            return
        buf.rc_channels = [
            int(msg.rc_roll),
            int(msg.rc_pitch),
            int(msg.rc_throttle),
            int(msg.rc_yaw),
            int(msg.rc_aux1),
            int(msg.rc_aux2),
            int(msg.rc_aux3),
            int(msg.rc_aux4),
        ]
        buf.armed = int(msg.rc_aux4) >= 1400

    def _on_magis_rc_array(self, msg: Int32MultiArray, drone_ns: str) -> None:
        if self.mock_mode:
            return
        buf = self.core.buffers.get(drone_ns)
        if buf is None or len(msg.data) < 4:
            return
        buf.rc_channels = [int(x) for x in msg.data[:8]]
        if len(msg.data) >= 8:
            buf.armed = int(msg.data[7]) >= 1400

    def _on_armed_bool(self, msg: Bool, drone_ns: str) -> None:
        if self.mock_mode:
            return
        buf = self.core.buffers.get(drone_ns)
        if buf is not None:
            buf.armed = bool(msg.data)

    def _on_swarm_state(self, msg: String) -> None:
        raw = msg.data.strip()
        now_sec = time.monotonic()
        self._record_topic_rx('/swarm/state', now_sec)
        if raw.startswith('{'):
            try:
                snap = json.loads(raw)
                if isinstance(snap, dict):
                    self.core.ingest_swarm_state(snap)
            except json.JSONDecodeError:
                pass

    def _on_aruco_diagnostics(self, msg: String) -> None:
        if self.mock_mode:
            return
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            diag = json.loads(raw)
            if isinstance(diag, dict):
                now_sec = time.monotonic()
                self._record_topic_rx('/aruco/diagnostics', now_sec)
                self.core.ingest_aruco_diagnostics(diag, now_sec)
        except json.JSONDecodeError:
            pass

    def _on_origin_locked(self, msg: Bool) -> None:
        if self.mock_mode:
            return
        self.core.ingest_origin_locked(bool(msg.data), time.monotonic())

    def _on_bypass_localization(self, msg: Bool) -> None:
        self.core.apply_ack(
            {'action': 'SET_BYPASS_LOCALIZATION', 'enabled': bool(msg.data)},
            time.monotonic(),
        )

    def _on_estop(self, _msg: Empty) -> None:
        self._stop_all_motors()

    def _on_preflight_ack(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict):
            return

        action = str(payload.get('action', '')).strip().upper()
        now_sec = time.monotonic()

        if action == 'SET_PROFILE':
            new_prof = str(payload.get('profile_id', '')).strip()
            n_req = payload.get('num_drones')
            self.core.set_profile(
                new_prof,
                num_drones=int(n_req) if n_req is not None else None,
                now_sec=now_sec,
            )
            self._setup_profile_subscriptions()
            return

        if action == 'SET_MOCK_SCENARIO' and self.mock_mode:
            scen = str(payload.get('scenario', 'all_pass')).strip()
            if scen in MOCK_SCENARIOS:
                self.mock_scenario = scen
                self._apply_mock_scenario_initial_state()
            return

        ok, note = self.core.apply_ack(payload, now_sec)
        if not ok:
            self.get_logger().warning(f'preflight_ack rejected: {note}')

    def _on_preflight_dryrun(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            payload = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(payload, dict):
            return
        task_mode = str(payload.get('task_mode', self.core.task_mode))
        params = payload.get('params', {})
        if not isinstance(params, dict):
            params = {}
        merged = dict(self.core.algo_params)
        merged.update(params)
        res = evaluate_formation_algorithm(
            task_mode=task_mode,
            params=merged,
            algo_thresholds=self.core.config.get('thresholds', {}).get('algo', {}),
        )
        out = String()
        out.data = json.dumps({
            'req_id': payload.get('req_id'),
            'algo_validation': res,
        })
        self.dryrun_result_pub.publish(out)

    # ------------------------------------------------------------------
    # Motor Test Orchestrator (/swarm/motor_test -> /d{id}_motor_test)
    # ------------------------------------------------------------------
    def _stop_all_motors(self) -> None:
        self._motor_cancel_event.set()
        stop_msg = String()
        stop_msg.data = json.dumps({'action': 'STOP', 'stop': True, 'pwm': 1000})
        for idx in range(1, self.core.num_drones + 1):
            pub = self._motor_pubs.get(idx)
            if pub is not None and rclpy.ok():
                try:
                    pub.publish(stop_msg)
                except Exception:
                    pass
        with self._motor_orch_lock:
            self._motor_active_pulse = None

    def _on_motor_test_request(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw.startswith('{'):
            return
        try:
            req = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(req, dict):
            return

        scope = str(req.get('scope', 'motor')).strip().lower()
        action = str(req.get('action', 'SPIN')).strip().upper()
        if scope == 'stop_all' or action in ('STOP', 'STOP_ALL') or req.get('stop') is True:
            self._stop_all_motors()
            return

        # Disarmed-only fleet safety interlock
        active_ids = [
            ns for ns in self.core.drone_ids if ns not in self.core.evicted_drones
        ]
        if any(self.core.buffers[ns].armed for ns in active_ids):
            self.get_logger().warning(
                'Rejected /swarm/motor_test: one or more drones are ARMED.'
            )
            return

        motors_cfg = self.core.config.get('motors', {})
        max_pwm = min(1300, int(motors_cfg.get('max_pwm', 1300)))
        max_dur = min(2000, int(motors_cfg.get('max_duration_ms', 2000)))
        pwm = max(
            1050,
            min(max_pwm, int(req.get('pwm', motors_cfg.get('default_pwm', 1150)))),
        )
        duration_ms = max(
            150,
            min(
                max_dur,
                int(req.get('duration_ms', motors_cfg.get('default_duration_ms', 1400))),
            ),
        )
        mode = str(req.get('mode', 'sequential')).strip().lower()

        if scope in ('motor', 'drone'):
            target_ns = str(req.get('drone_id', active_ids[0] if active_ids else 'd1')).strip()
            if target_ns in active_ids:
                target_list = [target_ns]
            else:
                req_idx = _extract_numeric_id(target_ns, -1)
                matched = [ns for ns in active_ids if _extract_numeric_id(ns, -2) == req_idx]
                target_list = matched[:1] if matched else active_ids[:1]
        else:
            target_list = list(active_ids)

        if not target_list:
            return

        if scope == 'motor':
            m_id = str(req.get('motor_id', 'M5')).strip().upper()
            motors = [m_id]
        else:
            raw_m = req.get('motors')
            motors = (
                [str(x).upper() for x in raw_m]
                if isinstance(raw_m, list) and raw_m
                else ['M5', 'M6', 'M7', 'M8']
            )

        # Cancel any prior test before launching the new sequence
        self._motor_cancel_event.set()
        time.sleep(0.02)
        self._motor_cancel_event = threading.Event()
        cancel_ev = self._motor_cancel_event

        def _orchestrate() -> None:
            gap_s = float(motors_cfg.get('sequential_gap_ms', 200)) / 1000.0
            dur_s = float(duration_ms) / 1000.0
            if scope == 'swarm' and mode == 'sequential':
                for ns in target_list:
                    if cancel_ev.is_set():
                        break
                    if self.core.buffers.get(ns) and self.core.buffers[ns].armed:
                        break
                    idx_1 = _extract_numeric_id(ns, 0)
                    atomic = String()
                    atomic.data = json.dumps({
                        'action': 'SPIN',
                        'motors': motors,
                        'pwm': pwm,
                        'duration_ms': duration_ms,
                    })
                    pub = self._motor_pubs.get(idx_1)
                    if pub is not None:
                        pub.publish(atomic)
                    started = time.monotonic()
                    with self._motor_orch_lock:
                        self._motor_active_pulse = {
                            'active': True,
                            'scope': scope,
                            'mode': mode,
                            'drones': [ns],
                            'motors': motors,
                            'pwm': pwm,
                            'duration_ms': duration_ms,
                            'started_mono': started,
                        }
                    if cancel_ev.wait(dur_s):
                        break
                    stop_m = String()
                    stop_m.data = json.dumps({'action': 'STOP', 'stop': True})
                    if pub is not None:
                        pub.publish(stop_m)
                    if cancel_ev.wait(gap_s):
                        break
            else:
                for ns in target_list:
                    idx_1 = _extract_numeric_id(ns, 0)
                    atomic = String()
                    atomic.data = json.dumps({
                        'action': 'SPIN',
                        'motors': motors,
                        'pwm': pwm,
                        'duration_ms': duration_ms,
                    })
                    pub = self._motor_pubs.get(idx_1)
                    if pub is not None:
                        pub.publish(atomic)
                started = time.monotonic()
                with self._motor_orch_lock:
                    self._motor_active_pulse = {
                        'active': True,
                        'scope': scope,
                        'mode': mode,
                        'drones': target_list,
                        'motors': motors,
                        'pwm': pwm,
                        'duration_ms': duration_ms,
                        'started_mono': started,
                    }
                cancel_ev.wait(dur_s)
                for ns in target_list:
                    idx_1 = _extract_numeric_id(ns, 0)
                    pub = self._motor_pubs.get(idx_1)
                    if pub is not None:
                        stop_m = String()
                        stop_m.data = json.dumps({'action': 'STOP', 'stop': True})
                        pub.publish(stop_m)

            with self._motor_orch_lock:
                self._motor_active_pulse = None

        threading.Thread(target=_orchestrate, daemon=True).start()

    # ------------------------------------------------------------------
    # 4-Layer ROS 2 Graph + QoS + Data-Plane Pipeline Auditor (2 Hz)
    # ------------------------------------------------------------------
    def _inspect_ros_topic_endpoints(
        self, topic: str, ignore_ws_pub: bool = True
    ) -> Tuple[List[str], List[str], bool, str]:
        pubs_raw = self.get_publishers_info_by_topic(topic)
        subs_raw = self.get_subscriptions_info_by_topic(topic)

        pub_infos = [
            ep
            for ep in pubs_raw
            if not (ignore_ws_pub and ep.node_name in OBSERVER_NODE_NAMES)
        ]
        sub_infos = [
            ep for ep in subs_raw if ep.node_name not in OBSERVER_NODE_NAMES
        ]

        pub_names = [ep.node_name for ep in pub_infos]
        sub_names = [ep.node_name for ep in sub_infos]

        qos_ok = True
        qos_summary = 'RELIABLE->RELIABLE'
        for p_ep in pub_infos:
            for s_ep in sub_infos:
                ok, desc = _check_qos_pair_compatible(
                    p_ep.qos_profile, s_ep.qos_profile
                )
                qos_summary = desc
                if not ok:
                    qos_ok = False
                    break
            if not qos_ok:
                break

        return pub_names, sub_names, qos_ok, qos_summary

    def _audit_pipeline_health(self) -> None:
        now_sec = time.monotonic()
        if self.mock_mode:
            self._cached_pipeline_hops = self._build_mock_pipeline_hops()
            return

        prof = self.core.profile_cfg
        t_cfg = prof.get('topics', {})
        p_thresh = self.core.config.get('thresholds', {}).get('pipeline', {})
        active_ids = [
            ns for ns in self.core.drone_ids if ns not in self.core.evicted_drones
        ]
        rep_ns = active_ids[0] if active_ids else (self.core.drone_ids[0] if self.core.drone_ids else 'X3_1')
        rep_num = _extract_numeric_id(rep_ns, 0)

        # Hop 1: Vision / Sim Odom -> Trajectory Planner (Continuous)
        odom_topic = str(t_cfg.get('odometry', '/{ns}/odometry')).replace('{ns}', rep_ns)
        pubs1, subs1, qos1, qsum1 = self._inspect_ros_topic_endpoints(odom_topic)
        hz1, age1 = self._topic_hz_and_age(odom_topic, now_sec)
        if not pubs1 and f'/d{rep_num}_odom' != odom_topic:
            alt_t = f'/d{rep_num}_odom'
            alt_p, alt_s, alt_q, alt_qs = self._inspect_ros_topic_endpoints(alt_t)
            if alt_p:
                odom_topic = alt_t
                pubs1, subs1, qos1, qsum1 = alt_p, alt_s, alt_q, alt_qs
                hz1, age1 = self._topic_hz_and_age(alt_t, now_sec)

        hop1 = evaluate_pipeline_edge(
            label='Vision -> Traj',
            edge_type='continuous',
            topic=odom_topic,
            publisher_nodes=pubs1,
            subscriber_nodes=subs1,
            qos_match=qos1,
            qos_summary=qsum1,
            hz=hz1,
            age_ms=age1,
            single_owner_required=True,
            hz_nominal=float(p_thresh.get('vision_hz_nominal', 20.0)),
            hz_advisory=float(p_thresh.get('vision_hz_advisory', 10.0)),
            age_nominal_ms=float(p_thresh.get('vision_age_nominal_ms', 150.0)),
            age_critical_ms=float(p_thresh.get('vision_age_critical_ms', 250.0)),
        )

        # Hop 2: Trajectory Planner -> Controller (/swarm/state OR direct /dN_trajectory_setpoint)
        state_topic = str(t_cfg.get('swarm_state', '/swarm/state'))
        target_topic = str(t_cfg.get('target_pose', '/{ns}/target_pose')).replace('{ns}', rep_ns)
        pubs_st, subs_st, qos_st, qsum_st = self._inspect_ros_topic_endpoints(state_topic)
        pubs_tp, subs_tp, qos_tp, qsum_tp = self._inspect_ros_topic_endpoints(target_topic)
        hz_st, age_st = self._topic_hz_and_age(state_topic, now_sec)
        hz_tp, age_tp = self._topic_hz_and_age(target_topic, now_sec)

        # Support BOTH unified_healing_swarm (/swarm/state) AND controller_node planners (/dN_trajectory_setpoint)
        use_direct_sp = (not pubs_st) and bool(pubs_tp)
        eff_subs2 = subs_tp if subs_tp else subs_st
        eff_pubs2 = pubs_tp if pubs_tp else pubs_st
        eff_hz2 = hz_tp if use_direct_sp else (hz_st if hz_st > 0.0 else hz_tp)
        eff_age2 = age_tp if use_direct_sp else (age_st if age_st is not None else age_tp)
        hop2 = evaluate_pipeline_edge(
            label='Traj -> Ctrl',
            edge_type='continuous',
            topic=target_topic if use_direct_sp else f'{state_topic} + {target_topic}',
            publisher_nodes=eff_pubs2,
            subscriber_nodes=eff_subs2,
            qos_match=(qos_tp if use_direct_sp else (qos_st and qos_tp)),
            qos_summary=qsum_tp if (use_direct_sp or not qos_tp) else qsum_st,
            hz=eff_hz2,
            age_ms=eff_age2,
            single_owner_required=True,
            hz_nominal=float(p_thresh.get('swarm_state_hz_nominal', 8.0)),
            hz_advisory=float(p_thresh.get('swarm_state_hz_advisory', 4.0)),
            age_nominal_ms=float(p_thresh.get('swarm_state_age_nominal_ms', 250.0)),
            age_critical_ms=float(p_thresh.get('swarm_state_age_critical_ms', 500.0)),
        )

        # Hop 3: Controller -> FC / Sim (FC continuous if hardware, Command/Dormant twist if Gazebo)
        act_topic = str(t_cfg.get('actuator_cmd', '/{ns}/gazebo/command/twist')).replace('{ns}', rep_ns)
        fc_req = bool(prof.get('fc_status_required', False))
        if fc_req:
            fc_topic = f'/d{rep_num}_fc_status'
            pubs_fc, _subs_fc, qos_fc, qsum_fc = self._inspect_ros_topic_endpoints(fc_topic)
            pubs_cmd, subs_cmd, qos_cmd, qsum_cmd = self._inspect_ros_topic_endpoints(act_topic)
            hz_fc, age_fc = self._topic_hz_and_age(fc_topic, now_sec)
            hop3 = evaluate_pipeline_edge(
                label='Ctrl -> FC',
                edge_type='continuous',
                topic=f'{act_topic} / {fc_topic}',
                publisher_nodes=pubs_fc if pubs_fc else pubs_cmd,
                subscriber_nodes=subs_cmd,
                qos_match=(qos_fc and qos_cmd),
                qos_summary=qsum_cmd,
                hz=hz_fc,
                age_ms=age_fc,
                single_owner_required=True,
                hz_nominal=10.0,
                hz_advisory=5.0,
                age_nominal_ms=float(p_thresh.get('fc_age_nominal_ms', 150.0)),
                age_critical_ms=float(p_thresh.get('fc_age_critical_ms', 300.0)),
            )
        else:
            pubs_cmd, subs_cmd, qos_cmd, qsum_cmd = self._inspect_ros_topic_endpoints(act_topic)
            # Headless mock stack without Gazebo bridge: mark N/A if neither bridge nor gazebo controller active
            if not pubs_cmd and not subs_cmd:
                na_chk = make_check(
                    CheckStatus.ADVISORY.value,
                    'Headless',
                    'sim',
                    'Optional in headless odom mode',
                    'ros_graph',
                    f'Gazebo actuator topic {act_topic} idle (headless mock localizer mode).',
                    'Launch x3_sim.launch.py for full Gazebo physics actuation.',
                )
                hop3 = {
                    'label': 'Ctrl -> Sim',
                    'edge_type': 'dormant',
                    'status': na_chk['status'],
                    'topic': act_topic,
                    'publisher_nodes': [],
                    'subscriber_nodes': [],
                    'pub_count': 0,
                    'sub_count': 0,
                    'qos_match': True,
                    'qos_summary': 'N/A (Headless)',
                    'publishable': True,
                    'hz': 0.0,
                    'age_ms': None,
                    'failure_code': 'HEADLESS_NO_GZ',
                    'check': na_chk,
                }
            else:
                hop3 = evaluate_pipeline_edge(
                    label='Ctrl -> Sim',
                    edge_type='dormant',
                    topic=act_topic,
                    publisher_nodes=pubs_cmd,
                    subscriber_nodes=subs_cmd,
                    qos_match=qos_cmd,
                    qos_summary=qsum_cmd,
                    hz=0.0,
                    age_ms=0.0,
                    single_owner_required=True,
                    publishable=True,
                )

        # Hop 4: GCS Bridge & E-Stop Command Edge (Command edge — never false-alarms on 0 Hz!)
        estop_topic = str(t_cfg.get('emergency_stop', '/swarm/emergency_stop'))
        all_pubs_estop = self.get_publishers_info_by_topic(estop_topic)
        all_subs_estop = self.get_subscriptions_info_by_topic(estop_topic)
        ws_estop_pub = [
            ep.node_name
            for ep in all_pubs_estop
            if 'websocket' in ep.node_name or ep.node_name not in ('preflight_validator',)
        ]
        estop_subs = [
            ep.node_name
            for ep in all_subs_estop
            if ep.node_name not in OBSERVER_NODE_NAMES
        ]
        node_names = [name for name, _ns in self.get_node_names_and_namespaces()]
        ws_running = any('websocket' in n for n in node_names)

        hop4 = evaluate_pipeline_edge(
            label='GCS & E-Stop',
            edge_type='command',
            topic=estop_topic,
            publisher_nodes=ws_estop_pub if ws_estop_pub else (['websocket_server'] if ws_running else []),
            subscriber_nodes=estop_subs,
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=0.0,
            age_ms=0.0,
            single_owner_required=False,
            allow_multiple_publishers=True,
            publishable=bool(ws_estop_pub or ws_running),
        )

        if self.core.bypass_localization:
            byp_hop1_chk = make_check(
                CheckStatus.NA.value,
                'BYPASSED',
                'mode',
                'No-Cam Arm Mode',
                'operator',
                'Vision -> Traj hop bypassed via GCS No-Cam Arm switch.',
                'None',
            )
            hop1 = {
                **hop1,
                'status': CheckStatus.NA.value,
                'failure_code': 'BYPASSED',
                'check': byp_hop1_chk,
            }
            if not eff_pubs2:
                byp_hop2_chk = make_check(
                    CheckStatus.NA.value,
                    'BYPASSED',
                    'mode',
                    'Optional in No-Cam Arm',
                    'operator',
                    'Trajectory planner optional during in-place No-Cam bench arm.',
                    'None',
                )
                hop2 = {
                    **hop2,
                    'status': CheckStatus.NA.value,
                    'failure_code': 'BYPASSED',
                    'check': byp_hop2_chk,
                }

        self._cached_pipeline_hops = {
            'vision_to_traj': hop1,
            'traj_to_ctrl': hop2,
            'ctrl_to_fc': hop3,
            'gcs_and_safety': hop4,
        }

    # ------------------------------------------------------------------
    # Standalone --mock Scenario Generator
    # ------------------------------------------------------------------
    def _apply_mock_scenario_initial_state(self) -> None:
        now_sec = time.monotonic()
        self.core.reset_for_next_flight(now_sec=now_sec, preserve_physical=False)
        if self.mock_scenario != 'warmup':
            # Fast-forward start_sec past 2.5 s warmup so scenario verdict is immediately visible
            self.core.start_sec = now_sec - 4.0

        # Reset algo params to nominal unless fov_breach scenario
        self.core.algo_params['circle_radius'] = 0.70
        self.core.algo_params['amplitude'] = 0.25
        self.core.algo_params['camera_aspect_ratio'] = 1.3333
        if self.mock_scenario in ('algo_fov_breach', 'fov_breach'):
            self.core.algo_params['circle_radius'] = 1.15
            self.core.algo_params['camera_aspect_ratio'] = 16.0 / 9.0

        if self.mock_scenario == 'all_pass':
            self.core.apply_ack(
                {'action': 'SET_PHYSICAL_CHECKS', 'confirm_all': True}, now_sec
            )
            self.core.apply_ack(
                {'action': 'SET_MOTOR_CLEARANCE', 'all_drones': True, 'status': 'PASS'},
                now_sec,
            )

        # Pre-seed 60 frames over 2.0 s so rolling statistics are immediately populated
        for step in range(60):
            ts = now_sec - 2.0 + (float(step) / 30.0)
            self._inject_mock_step_at(ts, step)
        self._cached_pipeline_hops = self._build_mock_pipeline_hops()

    def _inject_mock_step_at(self, ts: float, step_idx: int) -> None:
        scen = self.mock_scenario
        n = len(self.core.drone_ids)
        r_floor = 0.65

        detections: List[Dict[str, Any]] = []
        for idx, ns in enumerate(self.core.drone_ids):
            ang = (2.0 * math.pi * float(idx)) / float(max(1, n))
            x = r_floor * math.cos(ang)
            y = r_floor * math.sin(ang)
            if scen == 'too_close' and idx == 1:
                # Place drone 2 only 0.28 m from drone 1 (< 0.40 m critical)
                x0 = r_floor * math.cos(0.0)
                y0 = r_floor * math.sin(0.0)
                x = x0 + 0.28
                y = y0

            roll_deg = 0.4 * math.sin(0.2 * step_idx + idx)
            pitch_deg = -0.3 * math.cos(0.2 * step_idx + idx)
            if scen in ('imu_tilt', 'tilted') and idx == 1:
                roll_deg = 9.2
                pitch_deg = -3.4

            bat_v = 4.08 - 0.02 * idx
            if scen == 'low_battery' and idx == 2:
                bat_v = 3.64

            if scen in ('comms_broken', 'pipeline_broken') and idx == n - 1:
                continue

            unit_mode = str(self.core.profile_cfg.get('unit_mode', 'magis_v2'))
            if unit_mode == 'magis_v2':
                acc_1g = 512.0
                acc_noise = 0.4 * math.sin(0.7 * step_idx + idx)
                gx_val = 2.0 * math.sin(0.5 * step_idx + idx)
                gy_val = 1.8 * math.cos(0.4 * step_idx + idx)
                gz_val = 1.5 * math.sin(0.3 * step_idx + idx)
            else:
                acc_1g = 9.80665
                acc_noise = 0.015 * math.sin(0.7 * step_idx + idx)
                gx_val = math.radians(0.12 * math.sin(0.5 * step_idx + idx))
                gy_val = math.radians(0.11 * math.cos(0.4 * step_idx + idx))
                gz_val = math.radians(0.09 * math.sin(0.3 * step_idx + idx))

            self.core.ingest_fc_status(
                ns,
                {
                    'connected': True,
                    'tcp_connected': True,
                    'armed': False,
                    'roll_deg': roll_deg,
                    'pitch_deg': pitch_deg,
                    'yaw_deg': math.degrees(ang),
                    'acc_x': acc_1g * math.sin(math.radians(pitch_deg)) + acc_noise,
                    'acc_y': acc_1g * math.sin(math.radians(roll_deg)) - acc_noise,
                    'acc_z': acc_1g * math.cos(math.radians(roll_deg)) * math.cos(math.radians(pitch_deg)) + acc_noise,
                    'gyro_x': gx_val,
                    'gyro_y': gy_val,
                    'gyro_z': gz_val,
                    'battery_v': bat_v,
                    'rc_channels': [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1200],
                    'has_raw_imu': True,
                },
                ts,
            )
            cr = math.cos(math.radians(roll_deg) * 0.5)
            sr = math.sin(math.radians(roll_deg) * 0.5)
            cp = math.cos(math.radians(pitch_deg) * 0.5)
            sp = math.sin(math.radians(pitch_deg) * 0.5)
            cy = math.cos(ang * 0.5)
            sy = math.sin(ang * 0.5)
            qx = sr * cp * cy - cr * sp * sy
            qy = cr * sp * cy + sr * cp * sy
            qz = cr * cp * sy - sr * sp * cy
            qw = cr * cp * cy + sr * sp * sy

            self.core.ingest_odometry(
                ns,
                {
                    'x': x,
                    'y': y,
                    'z': 0.04,
                    'qx': qx,
                    'qy': qy,
                    'qz': qz,
                    'qw': qw,
                    'vx': 0.0,
                    'vy': 0.0,
                    'vz': 0.0,
                },
                ts,
            )
            detections.append({
                'tag_id': idx,
                'drone_id': idx + 1,
                'namespace': ns,
                'detected': True,
                'cam_roll_deg': roll_deg + 0.5,
                'cam_pitch_deg': pitch_deg - 0.4,
                'cam_yaw_deg': math.degrees(ang) + 2.5,
                'pixel_bbox': [580.0, 420.0, 620.0, 460.0],
                'in_inner_80_fov': True,
                'corner_jitter_px': 0.22,
            })

        self.core.ingest_aruco_diagnostics(
            {
                'timestamp': ts,
                'source_mode': 'mock_validator',
                'fps': 30.0,
                'frame_age_ms': 28.0,
                'frame_width': 1280,
                'frame_height': 960,
                'marker_size_m': self.core.configured_tag_size_m,
                'origin_marker_size_m': self.core.origin_tag_size_m,
                'camera_hfov_deg': 80.0,
                'aspect_ratio': float(self.core.algo_params['camera_aspect_ratio']),
                'origin_tag_id': 100,
                'origin_locked': True,
                'origin_lock_pct': 100.0,
                'duplicate_id_count': 0,
                'exposure_mean': 128.0,
                'glare_clipped_pct': 0.2,
                'laplacian_sharpness': 260.0,
                'frozen_frame': False,
                'detections': detections,
            },
            ts,
        )

    def _tick_mock_telemetry(self) -> None:
        self._mock_step_counter = getattr(self, '_mock_step_counter', 60) + 1
        self._inject_mock_step_at(time.monotonic(), self._mock_step_counter)

    def _build_mock_pipeline_hops(self) -> Dict[str, Dict[str, Any]]:
        broken = self.mock_scenario in ('pipeline_broken', 'comms_broken')
        hop1 = evaluate_pipeline_edge(
            label='Vision -> Traj',
            edge_type='continuous',
            topic='/X3_1/odometry',
            publisher_nodes=[] if broken else ['aruco_odometry_bridge'],
            subscriber_nodes=['unified_healing_swarm'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=0.0 if broken else 30.2,
            age_ms=1450.0 if broken else 26.0,
        )
        hop2 = evaluate_pipeline_edge(
            label='Traj -> Ctrl',
            edge_type='continuous',
            topic='/swarm/state + /X3_1/target_pose',
            publisher_nodes=['unified_healing_swarm'],
            subscriber_nodes=['x3_swarm_gazebo_controller'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=10.0,
            age_ms=48.0,
            hz_nominal=8.0,
            hz_advisory=4.0,
            age_nominal_ms=250.0,
            age_critical_ms=500.0,
        )
        hop3 = evaluate_pipeline_edge(
            label='Ctrl -> FC/Sim',
            edge_type='dormant',
            topic='/X3_1/gazebo/command/twist',
            publisher_nodes=['x3_swarm_gazebo_controller'],
            subscriber_nodes=['x3_swarm_gazebo_bridge'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=0.0,
            age_ms=0.0,
            publishable=True,
        )
        hop4 = evaluate_pipeline_edge(
            label='GCS & E-Stop',
            edge_type='command',
            topic='/swarm/emergency_stop',
            publisher_nodes=['ground_control_websocket_server'],
            subscriber_nodes=['unified_healing_swarm', 'x3_swarm_gazebo_controller'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=0.0,
            age_ms=0.0,
            allow_multiple_publishers=True,
            publishable=True,
        )
        return {
            'vision_to_traj': hop1,
            'traj_to_ctrl': hop2,
            'ctrl_to_fc': hop3,
            'gcs_and_safety': hop4,
        }

    def _publish_status_tick(self) -> None:
        now_sec = time.monotonic()
        if not self._cached_pipeline_hops:
            self._audit_pipeline_health()

        pulse_out: Optional[Dict[str, Any]] = None
        with self._motor_orch_lock:
            if self._motor_active_pulse is not None:
                p = self._motor_active_pulse
                rem = max(
                    0,
                    int(
                        round(
                            float(p['duration_ms'])
                            - (now_sec - float(p['started_mono'])) * 1000.0
                        )
                    ),
                )
                pulse_out = {
                    'active': rem > 0,
                    'scope': p['scope'],
                    'mode': p['mode'],
                    'drones': p['drones'],
                    'motors': p['motors'],
                    'pwm': p['pwm'],
                    'duration_ms': p['duration_ms'],
                    'remaining_ms': rem,
                }

        snap = self.core.evaluate(
            now_sec=now_sec,
            pipeline_hops=self._cached_pipeline_hops,
            motor_active_pulse=pulse_out,
        )
        snap['mock_mode'] = self.mock_mode
        snap['mock_scenario'] = self.mock_scenario if self.mock_mode else None

        msg = String()
        msg.data = json.dumps(snap)
        self.status_pub.publish(msg)

    def destroy_node(self) -> None:
        self._stop_all_motors()
        super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    parser = argparse.ArgumentParser(
        description='ROS 2 Swarm Pre-Flight & Pipeline Health Validator Node'
    )
    parser.add_argument(
        '--mock',
        action='store_true',
        help='Run standalone mock telemetry & scenario generator without Gazebo/hardware',
    )
    parser.add_argument(
        '--scenario',
        type=str,
        default='all_pass',
        choices=list(MOCK_SCENARIOS),
        help='Initial mock scenario when --mock is enabled',
    )
    parser.add_argument(
        '--profile',
        type=str,
        default='',
        help='Active profile override (sim_circular_x3 | hardware_pluto | sim_aruco_line)',
    )
    parsed, ros_args = parser.parse_known_args(args=args)

    rclpy.init(args=ros_args)
    node = PreFlightValidatorNode(
        cli_mock=bool(parsed.mock),
        cli_scenario=str(parsed.scenario),
        cli_profile=str(parsed.profile),
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
