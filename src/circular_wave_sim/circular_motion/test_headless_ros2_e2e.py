#!/usr/bin/env python3
"""Headless ROS 2 End-to-End Integration Suite for Swarm Edge-Case Hardening.

Spawns live ROS 2 processes (aruco_odometry_bridge in mock responder mode +
unified_healing_swarm + x3_swarm_gazebo_controller) over an isolated
ROS_DOMAIN_ID and validates all 6 Wave-2 scenarios end-to-end:
  1. WAITING_ODOM -> READY_TO_START -> START_SWARM -> TAKEOFF -> ALIGN_CIRCLE -> CIRCULAR_WAVE
  2. Mid-wave SET_SPEED (0.75x) smooth progression without snaps/faults
  3. LAND_DRONE (X3_2) -> surviving N-1 hold within 2 cm until touchdown -> 3-drone 120 deg wave
  4. ignore_kill fault (X3_3) -> OBSTACLE_HOLD -> CONFIRM_FLOOR_CLEAR -> 2-drone 180 deg wave
  5. tumble_kill fault (X3_4) -> Branch B ballistic wait -> DEGRADED_HOVER
  6. LINE_WAVE sanity test (START_SWARM, LAND_DRONE, LAND_ALL, ESTOP, 3D Euclidean mode)
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional
import unittest

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

_MODULE_DIR = Path(__file__).resolve().parent
_SCRIPTS_DIR = _MODULE_DIR.parent / 'scripts'


class _E2EObserverNode(Node):
    """Lightweight ROS 2 client that records /swarm/state, odom, and armed feedback."""

    def __init__(self) -> None:
        super().__init__('e2e_swarm_observer')
        self.latest_state: Optional[Dict[str, Any]] = None
        self.state_history: List[Dict[str, Any]] = []
        self.latest_odom: Dict[str, tuple[float, float, float]] = {}
        self.latest_armed: Dict[str, bool] = {}

        self.cmd_pub = self.create_publisher(String, '/swarm/command', 10)
        self.mock_fault_pub = self.create_publisher(String, '/swarm/mock_fault', 10)
        self.create_subscription(String, '/swarm/state', self._on_state, 20)
        for idx in range(1, 5):
            ns = f'X3_{idx}'
            self.create_subscription(
                Odometry,
                f'/{ns}/odometry',
                lambda m, k=ns: self._on_odom(m, k),
                10,
            )
            self.create_subscription(
                Bool,
                f'/d{idx}_armed',
                lambda m, k=ns: self._on_armed(m, k),
                10,
            )

    def _on_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict):
            self.latest_state = payload
            self.state_history.append(payload)

    def _on_odom(self, msg: Odometry, ns: str) -> None:
        p = msg.pose.pose.position
        self.latest_odom[ns] = (float(p.x), float(p.y), float(p.z))

    def _on_armed(self, msg: Bool, ns: str) -> None:
        self.latest_armed[ns] = bool(msg.data)

    def send_cmd(self, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        self.cmd_pub.publish(msg)

    def send_mock_fault(self, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        self.mock_fault_pub.publish(msg)

    def wait_for(self, predicate, timeout_sec: float, desc: str) -> Dict[str, Any]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest_state is not None and predicate(self.latest_state):
                return self.latest_state
        hist_fsm = []
        for s in self.state_history:
            f = s.get('fsm_state')
            if not hist_fsm or hist_fsm[-1] != f:
                hist_fsm.append(f)
        raise TimeoutError(
            f'Timeout ({timeout_sec:.1f}s) waiting for {desc}; '
            f'last_state={self.latest_state.get("fsm_state") if self.latest_state else None}; '
            f'transitions={hist_fsm}; '
            f'events={self.latest_state.get("recent_events") if self.latest_state else None}'
        )


def _terminate_procs(procs: List[subprocess.Popen]) -> None:
    for p in procs:
        if p.poll() is None:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
    deadline = time.monotonic() + 3.0
    for p in procs:
        if p.poll() is None:
            rem = max(0.1, deadline - time.monotonic())
            try:
                p.wait(timeout=rem)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass


class TestHeadlessROS2EndToEnd(unittest.TestCase):
    """End-to-end live ROS 2 DDS tests across scenarios 1–6."""

    @classmethod
    def setUpClass(cls) -> None:
        cls._prev_domain = os.environ.get('ROS_DOMAIN_ID')
        os.environ['ROS_DOMAIN_ID'] = '97'
        cls._owns_rclpy = False
        if not rclpy.ok():
            rclpy.init(args=[])
            cls._owns_rclpy = True

    @classmethod
    def tearDownClass(cls) -> None:
        if cls._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
        if cls._prev_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = cls._prev_domain

    def _launch_stack(
        self,
        task: str = 'circle_wave',
        wait_for_start_cmd: bool = True,
    ) -> tuple[List[subprocess.Popen], _E2EObserverNode]:
        env = dict(os.environ)
        env['ROS_DOMAIN_ID'] = '97'
        bridge_cmd = [
            sys.executable,
            str(_MODULE_DIR / 'aruco_odometry_bridge.py'),
            '--ros-args',
            '-p', 'use_mock:=true',
            '-p', 'use_gazebo_vision:=false',
            '-p', 'simulate_motion:=true',
            '-p', 'publish_sim_odom:=true',
            '-p', 'num_drones:=4',
            '-p', 'publish_rate_hz:=50.0',
        ]
        planner_cmd = [
            sys.executable,
            str(_MODULE_DIR / 'unified_healing_swarm.py'),
            '--ros-args',
            '-p', f'task:={task}',
            '-p', 'num_drones:=4',
            '-p', 'localization_source:=sim',
            '-p', f'wait_for_start_cmd:={"true" if wait_for_start_cmd else "false"}',
            '-p', 'floor_z_threshold:=0.12',
            '-p', 'd_safe_xy:=0.40',
            '-p', 'takeoff_duration:=1.5',
            '-p', 'align_duration:=1.8',
            '-p', 'wave_ramp_duration:=0.8',
            '-p', 'level_z_duration:=1.0',
            '-p', 'reconfig_xy_duration:=1.4',
            '-p', 'land_duration:=2.5',
        ]
        ctrl_cmd = [
            sys.executable,
            str(_SCRIPTS_DIR / 'x3_swarm_gazebo_controller.py'),
            '--ros-args',
            '-p', 'num_drones:=4',
            '-p', 'localization_source:=sim',
        ]
        procs = [
            subprocess.Popen(
                cmd,
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            for cmd in (bridge_cmd, planner_cmd, ctrl_cmd)
        ]
        obs = _E2EObserverNode()
        self.addCleanup(obs.destroy_node)
        self.addCleanup(_terminate_procs, procs)
        return procs, obs

    def test_scenarios_1_to_5_circular_wave_full_lifecycle(self) -> None:
        _, obs = self._launch_stack(task='circle_wave', wait_for_start_cmd=True)

        # Scenario 1: WAITING_ODOM -> READY_TO_START -> START_SWARM -> TAKEOFF -> ALIGN -> CIRCULAR_WAVE
        st_ready = obs.wait_for(
            lambda s: s.get('fsm_state') == 'READY_TO_START',
            timeout_sec=10.0,
            desc='READY_TO_START',
        )
        self.assertEqual(st_ready.get('missing_odom_drones'), [])
        self.assertEqual(st_ready.get('proximity_mode'), '2d_xy')
        self.assertAlmostEqual(float(st_ready.get('d_safe_active_m', 0.0)), 0.40, places=2)

        # Verify drones remain idle grounded in READY_TO_START
        for _ in range(15):
            rclpy.spin_once(obs, timeout_sec=0.05)
        self.assertEqual(obs.latest_state.get('fsm_state'), 'READY_TO_START')
        for ns in ('X3_1', 'X3_2', 'X3_3', 'X3_4'):
            if ns in obs.latest_odom:
                self.assertLess(obs.latest_odom[ns][2], 0.15)

        obs.send_cmd({'cmd_id': 'e2e-start', 'action': 'START_SWARM'})
        obs.wait_for(
            lambda s: s.get('fsm_state') == 'TAKEOFF',
            timeout_sec=4.0,
            desc='TAKEOFF after START_SWARM',
        )
        st_wave = obs.wait_for(
            lambda s: s.get('fsm_state') == 'CIRCULAR_WAVE'
            and float(s.get('formation', {}).get('wave_envelope', 0.0)) >= 0.99,
            timeout_sec=12.0,
            desc='CIRCULAR_WAVE ramped in',
        )
        self.assertEqual(len(st_wave.get('active_drones', [])), 4)

        # Scenario 2: Pre/mid-wave SET_SPEED ('scale' alias -> 0.50x, then 'speed_scale' -> 0.75x)
        obs.send_cmd({'cmd_id': 'e2e-spd-alias', 'action': 'SET_SPEED', 'scale': 0.50})
        st_spd_half = obs.wait_for(
            lambda s: abs(float(s.get('formation', {}).get('speed_scale_current', 1.0)) - 0.50) < 0.02,
            timeout_sec=4.0,
            desc='speed_scale_current == 0.50 via scale alias',
        )
        self.assertAlmostEqual(float(st_spd_half['formation']['effective_t_wave']), 12.0, delta=0.2)

        obs.send_cmd({'cmd_id': 'e2e-spd', 'action': 'SET_SPEED', 'speed_scale': 0.75})
        st_spd = obs.wait_for(
            lambda s: abs(float(s.get('formation', {}).get('speed_scale_current', 1.0)) - 0.75) < 0.01,
            timeout_sec=4.0,
            desc='speed_scale_current == 0.75',
        )
        self.assertEqual(st_spd.get('fsm_state'), 'CIRCULAR_WAVE')
        self.assertAlmostEqual(float(st_spd['formation']['effective_t_wave']), 8.0, delta=0.1)

        # Scenario 3: LAND_DRONE (X3_2) -> survivors hold within 2 cm -> 3-drone 120 deg wave
        obs.send_cmd({'cmd_id': 'e2e-land2', 'action': 'LAND_DRONE', 'drone_id': 'X3_2'})
        obs.wait_for(
            lambda s: s.get('fsm_state') == 'SINGLE_LAND_HOLD' and s.get('landing_drone') == 'X3_2',
            timeout_sec=4.0,
            desc='SINGLE_LAND_HOLD for X3_2',
        )
        # Wait past 0.70s brake phase, then record survivor poses during solo descent
        t_brake_wait = time.monotonic() + 0.90
        while time.monotonic() < t_brake_wait:
            rclpy.spin_once(obs, timeout_sec=0.05)

        if obs.latest_state and obs.latest_state.get('fsm_state') == 'SINGLE_LAND_HOLD':
            survivor_ref = {
                ns: obs.latest_odom[ns]
                for ns in ('X3_1', 'X3_3', 'X3_4')
                if ns in obs.latest_odom
            }
            while time.monotonic() < t_brake_wait + 4.0:
                rclpy.spin_once(obs, timeout_sec=0.05)
                if obs.latest_state and obs.latest_state.get('fsm_state') != 'SINGLE_LAND_HOLD':
                    break
                for ns, p_ref in survivor_ref.items():
                    p_cur = obs.latest_odom.get(ns)
                    if p_cur is not None:
                        drift = math.sqrt(sum((p_cur[i] - p_ref[i]) ** 2 for i in range(3)))
                        self.assertLess(drift, 0.025, f'{ns} moved during X3_2 solo land!')

        st_3 = obs.wait_for(
            lambda s: s.get('fsm_state') == 'CIRCULAR_WAVE'
            and len(s.get('active_drones', [])) == 3,
            timeout_sec=12.0,
            desc='3-drone 120 deg CIRCULAR_WAVE after X3_2 landed',
        )
        self.assertIn('X3_2', st_3.get('landed_drones', []))
        self.assertIn('X3_2', st_3.get('confirmed_grounded_drones', []))
        self.assertAlmostEqual(float(st_3['formation']['angular_spacing_deg']), 120.0, delta=0.5)

        # Scenario 4: ignore_kill (X3_3) -> OBSTACLE_HOLD -> CONFIRM_FLOOR_CLEAR -> 2-drone 180 deg wave
        obs.send_mock_fault({'drone_id': 'X3_3', 'mode': 'ignore_kill'})
        time.sleep(0.15)
        obs.send_cmd({'cmd_id': 'e2e-kill3', 'action': 'KILL_DRONE', 'drone_id': 'X3_3'})
        st_obs = obs.wait_for(
            lambda s: s.get('fsm_state') == 'OBSTACLE_HOLD',
            timeout_sec=6.0,
            desc='OBSTACLE_HOLD on ignore_kill X3_3',
        )
        self.assertIn('X3_3', st_obs.get('obstacle_hold_drones', []))
        self.assertNotIn('X3_3', st_obs.get('confirmed_grounded_drones', []))

        obs.send_cmd({'cmd_id': 'e2e-clr3', 'action': 'CONFIRM_FLOOR_CLEAR', 'drone_id': 'X3_3'})
        st_2 = obs.wait_for(
            lambda s: s.get('fsm_state') == 'CIRCULAR_WAVE'
            and len(s.get('active_drones', [])) == 2,
            timeout_sec=10.0,
            desc='2-drone 180 deg CIRCULAR_WAVE after CONFIRM_FLOOR_CLEAR',
        )
        self.assertEqual(st_2.get('obstacle_hold_drones'), [])
        self.assertIn('X3_3', st_2.get('confirmed_grounded_drones', []))
        self.assertAlmostEqual(float(st_2['formation']['angular_spacing_deg']), 180.0, delta=0.5)

        # Scenario 5: tumble_kill (X3_4) -> Branch B ballistic wait -> DEGRADED_HOVER
        obs.send_mock_fault({'drone_id': 'X3_4', 'mode': 'tumble_kill'})
        time.sleep(0.15)
        obs.send_cmd({'cmd_id': 'e2e-kill4', 'action': 'KILL_DRONE', 'drone_id': 'X3_4'})
        st_deg = obs.wait_for(
            lambda s: s.get('fsm_state') == 'DEGRADED_HOVER',
            timeout_sec=10.0,
            desc='DEGRADED_HOVER after tumble_kill X3_4 Branch B',
        )
        self.assertEqual(st_deg.get('active_drones'), ['X3_1'])
        self.assertIn('X3_4', st_deg.get('confirmed_grounded_drones', []))

    def test_scenario_6_line_wave_sanity_and_estop(self) -> None:
        _, obs = self._launch_stack(task='line_wave', wait_for_start_cmd=True)

        st_ready = obs.wait_for(
            lambda s: s.get('fsm_state') == 'READY_TO_START',
            timeout_sec=10.0,
            desc='LINE_WAVE READY_TO_START',
        )
        self.assertEqual(st_ready.get('proximity_mode'), '3d_euclidean')
        self.assertAlmostEqual(float(st_ready['formation']['line_axis_deg']), 0.0, delta=0.1)
        self.assertAlmostEqual(float(st_ready['formation']['line_spacing_m']), 0.56, delta=0.01)

        # Verify SET_SPEED also ramps during READY_TO_START (before takeoff)
        obs.send_cmd({'cmd_id': 'lw-pre-spd', 'action': 'SET_SPEED', 'speed_scale': 0.75})
        obs.wait_for(
            lambda s: abs(float(s.get('formation', {}).get('speed_scale_current', 1.0)) - 0.75) < 0.02,
            timeout_sec=4.0,
            desc='LINE_WAVE READY_TO_START speed ramp -> 0.75',
        )
        obs.send_cmd({'cmd_id': 'lw-rst-spd', 'action': 'SET_SPEED', 'speed_scale': 1.0})

        obs.send_cmd({'cmd_id': 'lw-start', 'action': 'START_SWARM'})
        st_line = obs.wait_for(
            lambda s: s.get('fsm_state') == 'LINE_WAVE'
            and float(s.get('formation', {}).get('wave_envelope', 0.0)) >= 0.99,
            timeout_sec=12.0,
            desc='LINE_WAVE active',
        )
        self.assertEqual(st_line.get('proximity_mode'), '3d_euclidean')
        for ns in st_line.get('active_drones', []):
            if ns in obs.latest_odom:
                self.assertLessEqual(abs(obs.latest_odom[ns][0]), 0.86)
                self.assertLessEqual(abs(obs.latest_odom[ns][1]), 0.05)

        obs.send_cmd({'cmd_id': 'lw-land1', 'action': 'LAND_DRONE', 'drone_id': 'X3_4'})
        st_line3 = obs.wait_for(
            lambda s: s.get('fsm_state') == 'LINE_WAVE'
            and len(s.get('active_drones', [])) == 3,
            timeout_sec=14.0,
            desc='LINE_WAVE 3-drone after LAND_DRONE X3_4',
        )
        self.assertIn('X3_4', st_line3.get('landed_drones', []))

        obs.send_cmd({'cmd_id': 'lw-landall', 'action': 'LAND_ALL'})
        obs.wait_for(
            lambda s: s.get('fsm_state') == 'LAND',
            timeout_sec=3.0,
            desc='LAND_ALL',
        )
        obs.send_cmd({'cmd_id': 'lw-estop', 'action': 'ESTOP'})
        st_estop = obs.wait_for(
            lambda s: s.get('fsm_state') == 'GLOBAL_FAILSAFE'
            and s.get('estop_active') is True,
            timeout_sec=3.0,
            desc='GLOBAL_FAILSAFE after ESTOP',
        )
        self.assertTrue(st_estop.get('estop_active'))


if __name__ == '__main__':
    unittest.main()
