"""Comprehensive Unit Test Suite for Pre-Flight Validator, MSP Protocol & Pipeline Audit."""

import math
from pathlib import Path
import sys
import unittest

# Ensure local package roots are importable before colcon install if run directly
_REPO_ROOT = Path(__file__).resolve().parents[3]
for _rel in (
    'src/ground_control',
    'src/pluto_ros2_package/plutodrone',
):
    _p = str(_REPO_ROOT / _rel)
    if _p not in sys.path:
        sys.path.insert(0, _p)

from ground_control.preflight_validator_core import (  # noqa: E402
    CHECK_KEYS,
    CheckStatus,
    PreFlightValidatorCore,
    SwarmVerdict,
    UnitNormalizationAdapter,
    circular_mean_and_std_deg,
    evaluate_formation_algorithm,
    evaluate_pipeline_edge,
    load_preflight_config,
    wrap_deg_180,
)
from plutodrone.Communication import Communication  # noqa: E402
from plutodrone.Protocol import (  # noqa: E402
    MSP_ANALOG,
    MSP_ATTITUDE,
    MSP_SET_MOTOR,
    Protocol,
    build_safe_motor_pulse,
)


class _DummySocket:
    def __init__(self) -> None:
        self.sent_packets = []

    def sendall(self, data: bytes) -> None:
        self.sent_packets.append(bytes(data))


class TestPreFlightValidatorSuite(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = load_preflight_config()

    def test_unit_normalization_magis_v2_vs_gazebo_si(self) -> None:
        adapter = UnitNormalizationAdapter(self.cfg['unit_normalization'])

        # 1. MagisV2 Primus V5: 512 LSB = 1g (9.80665 m/s^2), 16.4 LSB/(deg/s), mV -> V
        magis = adapter.normalize(
            'magis_v2',
            {
                'acc_x': 0.0,
                'acc_y': 0.0,
                'acc_z': 512.0,
                'gyro_x': 16.4,
                'gyro_y': -32.8,
                'gyro_z': 0.0,
                'roll_deg': 1.2,
                'pitch_deg': -0.8,
                'yaw_deg': 179.0,
                'battery_v': 4050.0,  # mV auto-normalized
            },
        )
        self.assertTrue(magis['valid_finite'])
        self.assertAlmostEqual(magis['acc_norm_mps2'], 9.80665, places=4)
        self.assertAlmostEqual(magis['gyro_dps'][0], 1.0, places=4)
        self.assertAlmostEqual(magis['gyro_dps'][1], -2.0, places=4)
        self.assertAlmostEqual(magis['battery_v'], 4.05, places=3)

        # 2. Gazebo SI: 9.80665 m/s^2 direct, rad/s -> deg/s
        gz = adapter.normalize(
            'gazebo_si',
            {
                'acc_x': 0.0,
                'acc_y': 0.0,
                'acc_z': 9.80665,
                'gyro_x': math.radians(5.0),
                'gyro_y': 0.0,
                'gyro_z': 0.0,
                'qx': 0.0,
                'qy': 0.0,
                'qz': 0.0,
                'qw': 1.0,
            },
        )
        self.assertTrue(gz['valid_finite'])
        self.assertAlmostEqual(gz['acc_norm_mps2'], 9.80665, places=4)
        self.assertAlmostEqual(gz['gyro_dps'][0], 5.0, places=4)

        # 3. NaN / Inf rejection
        bad = adapter.normalize('magis_v2', {'acc_x': float('nan'), 'acc_y': 0, 'acc_z': 512})
        self.assertFalse(bad['valid_finite'])

    def test_imu_tilt_frozen_bus_nan_warmup_hysteresis_and_latch(self) -> None:
        core = PreFlightValidatorCore(
            config=self.cfg, profile_id='hardware_pluto', num_drones=2, now_sec=10.0
        )

        # During < 2.5 s warmup -> verdict MUST be INITIALIZING
        for k in range(10):
            ts = 10.0 + k * 0.1
            for idx, ns in enumerate(('d1', 'd2')):
                core.ingest_fc_status(
                    ns,
                    {
                        'connected': True,
                        'roll_deg': 0.5,
                        'pitch_deg': -0.4,
                        'yaw_deg': 10.0,
                        'acc_x': 0.0,
                        'acc_y': 0.0,
                        'acc_z': 512.0 + (k % 3),
                        'gyro_x': 1.0 + (k % 2),
                        'gyro_y': 0.0,
                        'gyro_z': 0.0,
                        'battery_v': 4.05,
                        'rc_channels': [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1200],
                    },
                    ts,
                )
                core.ingest_odometry(
                    ns, {'x': idx * 0.70, 'y': 0.0, 'z': 0.04, 'qw': 1.0}, ts
                )

        snap_warm = core.evaluate(now_sec=11.0)
        self.assertEqual(snap_warm['swarm_verdict'], SwarmVerdict.INITIALIZING.value)

        # Past 2.5 s warmup with single-camera 16:9 compatible radius (0.50m) + non-crossing spawns -> FLIGHT_READY
        core.apply_ack(
            {'action': 'UPDATE_ALGO_PARAMS', 'params': {'circle_radius': 0.50, 'z_base': 1.30}}, 13.0
        )
        core.apply_ack({'action': 'SET_PHYSICAL_CHECKS', 'confirm_all': True}, 13.0)
        core.apply_ack(
            {'action': 'SET_MOTOR_CLEARANCE', 'all_drones': True, 'status': 'PASS'}, 13.0
        )
        for k in range(25):
            ts = 11.2 + k * 0.08
            for idx, ns in enumerate(('d1', 'd2')):
                core.ingest_fc_status(
                    ns,
                    {
                        'connected': True,
                        'roll_deg': 0.8,
                        'pitch_deg': -0.5,
                        'yaw_deg': 10.0,
                        'acc_x': float(k % 3 - 1),
                        'acc_y': 0.0,
                        'acc_z': 512.0 + float(k % 2),
                        'gyro_x': float(k % 3),
                        'gyro_y': 0.0,
                        'gyro_z': 0.0,
                        'battery_v': 4.05,
                        'rc_channels': [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1200],
                    },
                    ts,
                )
                spawn_x = 0.50 if idx == 0 else -0.50
                core.ingest_odometry(
                    ns, {'x': spawn_x, 'y': 0.0, 'z': 0.04, 'qw': 1.0}, ts
                )
        core.ingest_aruco_diagnostics(
            {
                'fps': 30.0,
                'frame_age_ms': 20.0,
                'marker_size_m': 0.070,
                'origin_locked': True,
                'origin_lock_pct': 100.0,
                'duplicate_id_count': 0,
                'exposure_mean': 125.0,
                'glare_clipped_pct': 0.1,
                'laplacian_sharpness': 220.0,
                'frozen_frame': False,
                'detections': [
                    {'drone_id': 1, 'namespace': 'd1', 'detected': True, 'cam_roll_deg': 1.0, 'cam_pitch_deg': -0.3, 'cam_yaw_deg': 12.0, 'in_inner_80_fov': True},
                    {'drone_id': 2, 'namespace': 'd2', 'detected': True, 'cam_roll_deg': 0.9, 'cam_pitch_deg': -0.4, 'cam_yaw_deg': 12.0, 'in_inner_80_fov': True},
                ],
            },
            13.1,
        )

        snap_ready = core.evaluate(now_sec=13.2)
        self.assertEqual(snap_ready['swarm_verdict'], SwarmVerdict.FLIGHT_READY.value)
        self.assertTrue(snap_ready['recommended_go'])

        # Verify uniform 7-key check contract everywhere
        for check in snap_ready['drones']['d1']['checks'].values():
            self.assertEqual(tuple(check.keys()), CHECK_KEYS)

        # Arm d1 and bank 14 deg in flight -> ground checks MUST stay latched NOMINAL!
        core.ingest_fc_status(
            'd1',
            {
                'connected': True,
                'armed': True,
                'roll_deg': 14.5,
                'pitch_deg': -8.0,
                'yaw_deg': 25.0,
                'acc_x': 50.0,
                'acc_y': 80.0,
                'acc_z': 520.0,
                'gyro_x': 40.0,
                'gyro_y': 20.0,
                'gyro_z': 10.0,
                'battery_v': 3.92,
                'rc_channels': [1560, 1480, 1520, 1500, 1500, 1500, 1500, 1500],
            },
            13.4,
        )
        snap_latched = core.evaluate(now_sec=13.4)
        self.assertTrue(snap_latched['latched'])
        self.assertEqual(
            snap_latched['drones']['d1']['checks']['imu_level']['status'],
            CheckStatus.NOMINAL.value,
        )

        # Reset for next flight -> unlatches immediately
        core.apply_ack({'action': 'RESET_FLIGHT'}, 14.0)
        self.assertFalse(core.latched)

        # Test Frozen-Bus Guard (std == 0 over >= 55 identical raw IMU samples within 2.0 s window)
        for k in range(55):
            ts = 15.0 + k * 0.03
            core.ingest_fc_status(
                'd1',
                {
                    'connected': True,
                    'armed': False,
                    'roll_deg': 0.0,
                    'pitch_deg': 0.0,
                    'yaw_deg': 0.0,
                    'acc_x': 0.0,
                    'acc_y': 0.0,
                    'acc_z': 512.0,
                    'gyro_x': 0.0,
                    'gyro_y': 0.0,
                    'gyro_z': 0.0,
                    'battery_v': 4.05,
                    'has_raw_imu': True,
                },
                ts,
            )
        snap_frozen = core.evaluate(now_sec=16.7)
        self.assertEqual(
            snap_frozen['drones']['d1']['checks']['imu_gravity_gyro']['status'],
            CheckStatus.CRITICAL.value,
        )

        # Test Tilt Thresholds: 5.0 deg -> ADVISORY, 9.0 deg -> CRITICAL + Hysteresis
        core2 = PreFlightValidatorCore(
            config=self.cfg, profile_id='sim_circular_x3', num_drones=1, now_sec=0.0
        )
        q_5deg_roll = math.sin(math.radians(5.0) * 0.5)
        w_5deg = math.cos(math.radians(5.0) * 0.5)
        core2.ingest_odometry(
            'X3_1', {'x': 0.0, 'y': 0.0, 'z': 0.04, 'qx': q_5deg_roll, 'qw': w_5deg}, 3.0
        )
        s_adv = core2.evaluate(now_sec=3.0)
        self.assertEqual(
            s_adv['drones']['X3_1']['checks']['imu_level']['status'],
            CheckStatus.ADVISORY.value,
        )

        # Escalate to >7 deg CRITICAL
        q_10deg = math.sin(math.radians(10.0) * 0.5)
        w_10deg = math.cos(math.radians(10.0) * 0.5)
        for step in range(8):
            core2.ingest_odometry(
                'X3_1',
                {'x': 0.0, 'y': 0.0, 'z': 0.04, 'qx': q_10deg, 'qw': w_10deg},
                5.5 + step * 0.05,
            )
        s_crit = core2.evaluate(now_sec=6.0)
        self.assertEqual(
            s_crit['drones']['X3_1']['checks']['imu_level']['status'],
            CheckStatus.CRITICAL.value,
        )

        # Hysteresis: 1 single level tick after window flush does NOT clear CRITICAL until 3 ticks
        core2.ingest_odometry(
            'X3_1', {'x': 0.0, 'y': 0.0, 'z': 0.04, 'qx': 0.0, 'qw': 1.0}, 8.5
        )
        self.assertEqual(
            core2.evaluate(now_sec=8.5)['drones']['X3_1']['checks']['imu_level']['status'],
            CheckStatus.CRITICAL.value,
        )
        self.assertEqual(
            core2.evaluate(now_sec=8.6)['drones']['X3_1']['checks']['imu_level']['status'],
            CheckStatus.CRITICAL.value,
        )
        self.assertEqual(
            core2.evaluate(now_sec=8.7)['drones']['X3_1']['checks']['imu_level']['status'],
            CheckStatus.NOMINAL.value,
        )

    def test_camera_skew_advisory_and_wrapped_yaw_offset(self) -> None:
        # Wraparound across +/-180 deg seam: -175 deg vs +175 deg is only 10 deg apart!
        diff = wrap_deg_180(175.0 - (-175.0))
        self.assertAlmostEqual(diff, -10.0, places=4)

        mean_deg, std_deg = circular_mean_and_std_deg([-179.2, 179.4, -179.8, 179.6])
        self.assertLess(std_deg, 1.0)
        self.assertGreater(abs(mean_deg), 179.0)

        # Camera solvePnP corner jitter (15 deg cam tilt vs 0.5 deg IMU) must be ADVISORY, never CRITICAL
        core = PreFlightValidatorCore(
            config=self.cfg, profile_id='hardware_pluto', num_drones=1, now_sec=0.0
        )
        core.ingest_fc_status(
            'd1',
            {
                'connected': True,
                'roll_deg': 0.5,
                'pitch_deg': 0.0,
                'yaw_deg': -175.0,
                'acc_x': 1.0,
                'acc_y': 0.0,
                'acc_z': 512.0,
                'gyro_x': 0.5,
                'gyro_y': 0.0,
                'gyro_z': 0.0,
                'battery_v': 4.10,
                'rc_channels': [1500, 1500, 1000, 1500, 1500, 1500, 1500, 1200],
            },
            3.0,
        )
        core.ingest_aruco_diagnostics(
            {
                'fps': 30.0,
                'frame_age_ms': 20.0,
                'marker_size_m': 0.070,
                'origin_locked': True,
                'origin_lock_pct': 100.0,
                'detections': [
                    {
                        'drone_id': 1,
                        'namespace': 'd1',
                        'detected': True,
                        'cam_roll_deg': 15.5,
                        'cam_pitch_deg': 0.0,
                        'cam_yaw_deg': 175.0,
                        'in_inner_80_fov': True,
                    }
                ],
            },
            3.0,
        )
        snap = core.evaluate(now_sec=3.0)
        d1 = snap['drones']['d1']
        self.assertEqual(d1['checks']['imu_level']['status'], CheckStatus.NOMINAL.value)
        self.assertEqual(d1['checks']['cam_imu_skew']['status'], CheckStatus.ADVISORY.value)
        self.assertAlmostEqual(d1['yaw_offset_deg'], -10.0, places=1)

    def test_pairwise_floor_spacing_identifies_offending_pair(self) -> None:
        core = PreFlightValidatorCore(
            config=self.cfg, profile_id='sim_circular_x3', num_drones=3, now_sec=0.0
        )
        core.ingest_odometry('X3_1', {'x': 0.0, 'y': 0.0, 'z': 0.04, 'qw': 1.0}, 3.0)
        core.ingest_odometry('X3_2', {'x': 0.31, 'y': 0.0, 'z': 0.04, 'qw': 1.0}, 3.0)
        core.ingest_odometry('X3_3', {'x': 0.0, 'y': 0.85, 'z': 0.04, 'qw': 1.0}, 3.0)

        snap = core.evaluate(now_sec=3.0)
        sp = snap['swarm_checks']['floor_spacing']
        self.assertEqual(sp['status'], CheckStatus.CRITICAL.value)
        self.assertIn('X3_1 <-> X3_2', sp['reason'])

    def test_16_by_9_rectangular_frustum_catches_vertical_clipping(self) -> None:
        algo_cfg = self.cfg['thresholds']['algo']

        # R = 0.80 m at z_crest = 1.55 m fits 4:3 Gazebo camera (Y_fov = 0.844 m >= 0.80 m)
        res_43 = evaluate_formation_algorithm(
            task_mode='circle_wave',
            params={
                'num_drones': 4,
                'circle_radius': 0.80,
                'z_base': 1.30,
                'amplitude': 0.25,
                'ceiling_height': 3.05,
                'camera_hfov_deg': 80.0,
                'camera_aspect_ratio': 4.0 / 3.0,
                'fov_margin_m': 0.10,
            },
            algo_thresholds=algo_cfg,
        )
        self.assertIn(
            res_43['checks']['camera_frustum']['status'],
            (CheckStatus.NOMINAL.value, CheckStatus.ADVISORY.value),
        )

        # Under 16:9 USB camera (VFOV = 50.5 deg -> Y_fov = 0.608 m), R = 0.80 m MUST fail VFOV!
        res_169_clip = evaluate_formation_algorithm(
            task_mode='circle_wave',
            params={
                'num_drones': 4,
                'circle_radius': 0.80,
                'z_base': 1.30,
                'amplitude': 0.25,
                'ceiling_height': 3.05,
                'camera_hfov_deg': 80.0,
                'camera_aspect_ratio': 16.0 / 9.0,
                'fov_margin_m': 0.10,
            },
            algo_thresholds=algo_cfg,
        )
        self.assertEqual(
            res_169_clip['checks']['camera_frustum']['status'],
            CheckStatus.CRITICAL.value,
        )
        self.assertIn('VFOV', res_169_clip['checks']['camera_frustum']['reason'])

        # X-Axis Line Wave (L=2.10 m -> half_x=1.05 m <= X_fov=1.158 m, y=0) fits 16:9 cleanly!
        res_line_x = evaluate_formation_algorithm(
            task_mode='line_wave',
            params={
                'num_drones': 4,
                'line_spacing': 0.70,
                'line_axis': 'X',
                'z_base': 1.30,
                'amplitude': 0.25,
                'ceiling_height': 3.05,
                'camera_hfov_deg': 80.0,
                'camera_aspect_ratio': 16.0 / 9.0,
                'fov_margin_m': 0.10,
            },
            algo_thresholds=algo_cfg,
        )
        self.assertEqual(
            res_line_x['checks']['camera_frustum']['status'],
            CheckStatus.NOMINAL.value,
        )
        self.assertEqual(
            res_line_x['checks']['separation']['status'],
            CheckStatus.NOMINAL.value,
        )
        # Degraded N=4, 3, 2 states all checked
        self.assertEqual(
            [d['n_active'] for d in res_line_x['metrics']['degraded_formations']],
            [4, 3, 2],
        )

    def test_motor_test_interlocks_msp_packet_and_tilt_invalidation(self) -> None:
        # 1. Reject when ARMED
        ok_arm, reason_arm, pwms_arm, _ = build_safe_motor_pulse(
            request={'action': 'SPIN', 'motor_id': 'M5', 'pwm': 1150, 'duration_ms': 1000},
            is_armed=True,
            is_airborne=False,
            motor_msp_slots=[4, 5, 6, 7],
        )
        self.assertFalse(ok_arm)
        self.assertIn('ARMED', reason_arm)
        self.assertEqual(pwms_arm, [1000] * 8)

        # 2. Clamp excessive PWM (1800 -> 1300) and excessive duration (5000 -> 2000)
        ok_cap, _, pwms_cap, dur_cap = build_safe_motor_pulse(
            request={'action': 'SPIN', 'motor_id': 'M6', 'pwm': 1800, 'duration_ms': 5000},
            is_armed=False,
            is_airborne=False,
            motor_msp_slots=[4, 5, 6, 7],
        )
        self.assertTrue(ok_cap)
        self.assertEqual(dur_cap, 2000)
        self.assertEqual(pwms_cap, [1000, 1000, 1000, 1000, 1000, 1300, 1000, 1000])

        # 3. Instant STOP zeroes all 8 slots
        ok_stop, r_stop, pwms_stop, dur_stop = build_safe_motor_pulse(
            request={'action': 'STOP_ALL'},
            is_armed=False,
            is_airborne=False,
            motor_msp_slots=[4, 5, 6, 7],
        )
        self.assertTrue(ok_stop)
        self.assertEqual(r_stop, 'STOP')
        self.assertEqual(dur_stop, 0)
        self.assertEqual(pwms_stop, [1000] * 8)

        # 4. Verify MSP_SET_MOTOR (214) binary packet encoding & signed MSP decoding
        dummy_sock = _DummySocket()
        proto = Protocol(dummy_sock)  # type: ignore[arg-type]
        pkt = proto.sendRequestMSP_SET_MOTOR(pwms_cap)
        self.assertEqual(bytes(pkt[:3]), b'$M<')
        self.assertEqual(pkt[3], 16)  # 8 x uint16
        self.assertEqual(pkt[4], MSP_SET_MOTOR)
        self.assertEqual(len(dummy_sock.sent_packets), 1)

        # Signed MSP_ATTITUDE & extended MSP_ANALOG round-trip through Communication.feed_byte
        comm = Communication(proto, dummy_sock)  # type: ignore[arg-type]
        # Attitude: roll = -25 (-2.5 deg), pitch = +14 (+1.4 deg), yaw = -90
        att_payload = [
            (-25) & 0xFF, ((-25) >> 8) & 0xFF,
            14 & 0xFF, 0,
            (-90) & 0xFF, ((-90) >> 8) & 0xFF,
        ]
        att_pkt = [ord('$'), ord('M'), ord('>'), 6, MSP_ATTITUDE, *att_payload]
        csum = 6 ^ MSP_ATTITUDE
        for b in att_payload:
            csum ^= b
        att_pkt.append(csum & 0xFF)
        for byte_v in att_pkt:
            comm.feed_byte(byte_v)
        ext = proto.returnExtendedStatus()
        self.assertAlmostEqual(ext['roll_deg'], -2.5, places=2)
        self.assertAlmostEqual(ext['pitch_deg'], 1.4, places=2)
        self.assertAlmostEqual(ext['yaw_deg'], -90.0, places=2)

        # Extended 10-byte MagisV2 MSP_ANALOG: 4085 mV -> 4.085 V
        ana_payload = [4085 & 0xFF, (4085 >> 8) & 0xFF, 120, 0, 10, 0, 500, 1, 88, 0]
        ana_pkt = [ord('$'), ord('M'), ord('>'), len(ana_payload), MSP_ANALOG, *ana_payload]
        csum_a = len(ana_payload) ^ MSP_ANALOG
        for b in ana_payload:
            csum_a ^= b
        ana_pkt.append(csum_a & 0xFF)
        for byte_v in ana_pkt:
            comm.feed_byte(byte_v)
        self.assertAlmostEqual(proto.returnExtendedStatus()['battery_v'], 4.085, places=3)
        self.assertEqual(proto.returnExtendedStatus()['battery_soc'], 88)

        # 5. Auto-invalidate PASS motor clearance back to PENDING on tilt > 25 deg
        core = PreFlightValidatorCore(
            config=self.cfg, profile_id='hardware_pluto', num_drones=1, now_sec=0.0
        )
        core.apply_ack({'action': 'SET_MOTOR_CLEARANCE', 'drone_id': 'd1', 'status': 'PASS'}, 1.0)
        self.assertEqual(core.motor_clearances['d1'], 'PASS')
        core.ingest_fc_status(
            'd1',
            {
                'connected': True,
                'armed': False,
                'roll_deg': 28.0,
                'pitch_deg': 0.0,
                'yaw_deg': 0.0,
                'acc_x': 0.0,
                'acc_y': 240.0,
                'acc_z': 450.0,
                'gyro_x': 0.0,
                'gyro_y': 0.0,
                'gyro_z': 0.0,
                'battery_v': 4.05,
            },
            1.5,
        )
        self.assertEqual(core.motor_clearances['d1'], CheckStatus.PENDING.value)

    def test_pipeline_health_4_layer_audit(self) -> None:
        # 1. Duplicate publisher conflict -> PUB_CONFLICT CRITICAL
        dup = evaluate_pipeline_edge(
            label='Vision -> Traj',
            edge_type='continuous',
            topic='/X3_1/odometry',
            publisher_nodes=['aruco_odometry_bridge', 'ros_gz_bridge'],
            subscriber_nodes=['unified_healing_swarm'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=30.0,
            age_ms=25.0,
            single_owner_required=True,
        )
        self.assertEqual(dup['status'], CheckStatus.CRITICAL.value)
        self.assertEqual(dup['failure_code'], 'PUB_CONFLICT')

        # 2. QoS mismatch -> QOS_MISMATCH CRITICAL
        qos_bad = evaluate_pipeline_edge(
            label='Vision -> Traj',
            edge_type='continuous',
            topic='/X3_1/odometry',
            publisher_nodes=['aruco_odometry_bridge'],
            subscriber_nodes=['unified_healing_swarm'],
            qos_match=False,
            qos_summary='BEST_EFFORT->RELIABLE',
            hz=0.0,
            age_ms=None,
        )
        self.assertEqual(qos_bad['status'], CheckStatus.CRITICAL.value)
        self.assertEqual(qos_bad['failure_code'], 'QOS_MISMATCH')

        # 3. Stale continuous stream -> STALE_DATA CRITICAL
        stale = evaluate_pipeline_edge(
            label='Vision -> Traj',
            edge_type='continuous',
            topic='/X3_1/odometry',
            publisher_nodes=['aruco_odometry_bridge'],
            subscriber_nodes=['unified_healing_swarm'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=30.0,
            age_ms=650.0,
        )
        self.assertEqual(stale['status'], CheckStatus.CRITICAL.value)
        self.assertEqual(stale['failure_code'], 'STALE_DATA')

        # 4. Command / dormant edge at 0 Hz with valid topology & allowlist -> NOMINAL (no false alarm!)
        cmd_ok = evaluate_pipeline_edge(
            label='GCS & E-Stop',
            edge_type='command',
            topic='/swarm/emergency_stop',
            publisher_nodes=['ground_control_websocket_server'],
            subscriber_nodes=['unified_healing_swarm'],
            qos_match=True,
            qos_summary='RELIABLE->RELIABLE',
            hz=0.0,
            age_ms=None,
            allow_multiple_publishers=True,
            publishable=True,
        )
        self.assertEqual(cmd_ok['status'], CheckStatus.NOMINAL.value)
        self.assertEqual(cmd_ok['failure_code'], 'NONE')

    def test_magisv2_i2c_high_baseline_and_controller_checks_are_advisory_only(self) -> None:
        cfg = load_preflight_config()
        core = PreFlightValidatorCore(
            config=cfg, profile_id='hardware_pluto', num_drones=2, now_sec=0.0
        )
        core.apply_ack(
            {'action': 'UPDATE_ALGO_PARAMS', 'params': {'circle_radius': 0.50, 'z_base': 1.30}}, 0.1
        )
        # Feed healthy hardware drones EXCEPT high i2c_errors (~5200) and conflicting BARO mode on d2
        for t in (0.5, 1.5, 3.0):
            core.ingest_odometry('d1', {'x': -0.4, 'y': 0.0, 'z': 0.02, 'qw': 1.0}, t)
            core.ingest_odometry('d2', {'x': 0.4, 'y': 0.0, 'z': 0.02, 'qw': 1.0}, t)
            core.ingest_fc_status(
                'd1',
                {
                    'tcp_connected': True,
                    'roll_deg': 0.5,
                    'pitch_deg': -0.4,
                    'yaw_deg': 10.0,
                    'acc_x': 0.0,
                    'acc_y': 0.0,
                    'acc_z': 512.0,
                    'gyro_x': 0.0,
                    'gyro_y': 0.0,
                    'gyro_z': 0.0,
                    'battery_v': 4.05,
                    'battery_soc_pct': 85,
                    'battery_warning': 0,
                    'current_ma': 120,
                    'rc_channels': [1500, 1500, 1000, 1500, 2000, 1000, 1000, 1200],
                    'active_modes': ['ANGLE'],
                    'box_names': ['ARM', 'ANGLE', 'BARO', 'HEADFREE'],
                    'i2c_errors': 5200,
                    'cycle_time_us': 3500,
                    'sensors': {'ACC': True, 'BARO': True, 'MAG': True},
                    'trim_roll': 0,
                    'trim_pitch': 0,
                    'uid': 'aaa-111',
                    'pid_hash': 'hash1',
                },
                t,
            )
            core.ingest_fc_status(
                'd2',
                {
                    'tcp_connected': True,
                    'roll_deg': 0.3,
                    'pitch_deg': 0.2,
                    'yaw_deg': 12.0,
                    'acc_x': 0.0,
                    'acc_y': 0.0,
                    'acc_z': 512.0,
                    'gyro_x': 0.0,
                    'gyro_y': 0.0,
                    'gyro_z': 0.0,
                    'battery_v': 4.02,
                    'battery_soc_pct': 80,
                    'battery_warning': 0,
                    'current_ma': 130,
                    'rc_channels': [1500, 1500, 1000, 1500, 2000, 1000, 1000, 1200],
                    'active_modes': ['ANGLE', 'BARO'],
                    'box_names': ['ARM', 'ANGLE', 'BARO', 'HEADFREE'],
                    'i2c_errors': 5350,
                    'cycle_time_us': 3500,
                    'sensors': {'ACC': True, 'BARO': True, 'MAG': True},
                    'trim_roll': 0,
                    'trim_pitch': 0,
                    'uid': 'aaa-111',  # Intentional duplicate UID -> advisory warning
                    'pid_hash': 'hash2',  # Intentional PID mismatch -> advisory warning
                },
                t,
            )

        snap = core.evaluate(now_sec=3.0)
        d1_checks = snap['drones']['d1']['checks']
        d2_checks = snap['drones']['d2']['checks']

        # High baseline i2c_errors (~5200) MUST be ADVISORY (never CRITICAL/NO_GO!)
        self.assertEqual(d1_checks['i2c_bus']['status'], CheckStatus.ADVISORY.value)
        self.assertEqual(d1_checks['fc_modes']['status'], CheckStatus.NOMINAL.value)
        self.assertEqual(d1_checks['fc_sensors_loop']['status'], CheckStatus.NOMINAL.value)
        self.assertEqual(d1_checks['bms_health']['status'], CheckStatus.NOMINAL.value)
        self.assertNotEqual(snap['drones']['d1']['verdict'], SwarmVerdict.NO_GO.value)

        # Conflicting BARO mode & duplicate UID/PID mismatch MUST be ADVISORY (warning only)
        self.assertEqual(d2_checks['fc_modes']['status'], CheckStatus.ADVISORY.value)
        self.assertEqual(snap['swarm_checks']['board_uid_parity']['status'], CheckStatus.ADVISORY.value)
        self.assertNotEqual(snap['swarm_verdict'], SwarmVerdict.NO_GO.value)

    def test_bypass_localization_and_midflight_latching_with_live_low_battery(self) -> None:
        core = PreFlightValidatorCore(
            config=self.cfg,
            profile_id='hardware_pluto',
            num_drones=1,
            now_sec=0.0,
        )
        core.algo_params['circle_radius'] = 0.50
        core.algo_params['z_base'] = 1.30

        # 1. Single Pluto connected over Wi-Fi WITHOUT camera/odom -> camera checks CRITICAL initially
        for step in range(12):
            t = 0.4 + step * 0.25
            core.ingest_fc_status(
                'd1',
                {
                    'tcp_connected': True,
                    'armed': False,
                    'roll_deg': 0.4,
                    'pitch_deg': -0.2,
                    'yaw_deg': 45.0,
                    'acc_x': 1.0,
                    'acc_y': -1.0,
                    'acc_z': 512.0,
                    'gyro_x': 2.0,
                    'gyro_y': -1.0,
                    'gyro_z': 1.0,
                    'battery_v': 4.05,
                    'rc_channels': [1500, 1500, 1000, 1500, 2000, 1000, 1000, 1200],
                },
                t,
            )

        snap_no_cam = core.evaluate(now_sec=3.0)
        self.assertEqual(
            snap_no_cam['camera_checks']['stream_fps_age']['status'],
            CheckStatus.CRITICAL.value,
        )
        self.assertEqual(snap_no_cam['swarm_verdict'], SwarmVerdict.NO_GO.value)

        # 2. Toggle Bypass Localization ON + confirm arena_clear + motor_clearance -> FLIGHT_READY without odom!
        ok, _ = core.apply_ack({'action': 'SET_BYPASS_LOCALIZATION', 'enabled': True}, 3.1)
        self.assertTrue(ok)
        core.apply_ack({'action': 'SET_PHYSICAL_CHECKS', 'checks': {'arena_clear': True}}, 3.1)
        core.apply_ack({'action': 'SET_MOTOR_CLEARANCE', 'all_drones': True, 'status': 'PASS'}, 3.1)

        snap_byp = core.evaluate(now_sec=3.2)
        self.assertTrue(snap_byp['bypass_localization'])
        self.assertEqual(
            snap_byp['camera_checks']['stream_fps_age']['status'],
            CheckStatus.NA.value,
        )
        self.assertEqual(snap_byp['swarm_verdict'], SwarmVerdict.FLIGHT_READY.value)

        # 3. Disable bypass, provide normal odom, then ARM & fly aggressively (bank 16 deg, gyro 45 dps, throttle 1780)
        core.apply_ack({'action': 'SET_BYPASS_LOCALIZATION', 'enabled': False}, 3.3)
        core.ingest_odometry('d1', {'x': 0.35, 'y': -0.20, 'z': 0.85, 'qw': 1.0}, 3.5)
        core.ingest_fc_status(
            'd1',
            {
                'tcp_connected': True,
                'armed': True,
                'roll_deg': 16.0,
                'pitch_deg': -11.5,
                'yaw_deg': 110.0,
                'acc_x': 120.0,
                'acc_y': -95.0,
                'acc_z': 590.0,
                'gyro_x': 740.0,   # ~45 dps!
                'gyro_y': -520.0,
                'gyro_z': 380.0,
                'battery_v': 3.74,  # Normal load sag in flight (>= 3.68 V)
                'rc_channels': [1590, 1420, 1780, 1540, 2000, 1500, 1000, 1500],
                'msp_motor': [1000, 1000, 1000, 1000, 1760, 1790, 1750, 1800],
            },
            3.5,
        )
        snap_fly = core.evaluate(now_sec=3.5)
        d1_fly = snap_fly['drones']['d1']['checks']
        self.assertTrue(snap_fly['latched'])
        for gkey in (
            'imu_level',
            'imu_gravity_gyro',
            'cam_imu_skew',
            'yaw_stability',
            'floor_fov_margin',
            'rc_neutral',
            'motors_idle',
            'floor_z_zero',
        ):
            self.assertIn(
                d1_fly[gkey]['status'],
                (CheckStatus.NOMINAL.value, CheckStatus.NA.value),
                f'{gkey} falsely errored mid-flight: {d1_fly[gkey]}',
            )
        self.assertEqual(d1_fly['battery_1s']['status'], CheckStatus.NOMINAL.value)

        # 4. Mid-flight battery drops critically to 3.44 V (< 3.52 V) -> MUST fire CRITICAL Safe Land alert!
        core.ingest_fc_status(
            'd1',
            {
                'tcp_connected': True,
                'armed': True,
                'roll_deg': 12.0,
                'pitch_deg': -6.0,
                'yaw_deg': 112.0,
                'acc_x': 80.0,
                'acc_y': -50.0,
                'acc_z': 540.0,
                'gyro_x': 300.0,
                'gyro_y': -200.0,
                'gyro_z': 150.0,
                'battery_v': 3.44,
                'rc_channels': [1540, 1470, 1810, 1500, 2000, 1500, 1000, 1500],
            },
            3.7,
        )
        snap_low_bat = core.evaluate(now_sec=3.7)
        bat_c = snap_low_bat['drones']['d1']['checks']['battery_1s']
        self.assertEqual(bat_c['status'], CheckStatus.CRITICAL.value)
        self.assertIn('SAFE LAND', bat_c['action'].upper())
        self.assertEqual(snap_low_bat['drones']['d1']['verdict'], SwarmVerdict.NO_GO.value)

    def test_default_040m_height_across_all_four_formations(self) -> None:
        cfg = load_preflight_config()
        algo_cfg = cfg['thresholds']['algo']
        self.assertAlmostEqual(float(algo_cfg['z_base_m']), 0.40, places=3)

        # Hover & Move +X use static zero-amplitude flight -> 0.40 m clears min_floor_z (0.35 m)
        for mode in ('hover', 'move_x'):
            res = evaluate_formation_algorithm(
                task_mode=mode,
                params={'num_drones': 4},
                algo_thresholds=algo_cfg,
            )
            self.assertEqual(res['task_mode'], mode)
            self.assertAlmostEqual(res['metrics']['z_min_m'], 0.40, places=3)
            self.assertAlmostEqual(res['metrics']['z_max_m'], 0.40, places=3)
            self.assertNotEqual(
                res['checks']['vertical_envelope']['status'],
                CheckStatus.CRITICAL.value,
            )

        # Line/Circular Wave default to z_base=0.40 m too; default A=0.25 m flags floor margin until reduced
        for mode in ('line_wave', 'circle_wave'):
            res_default_amp = evaluate_formation_algorithm(
                task_mode=mode,
                params={'num_drones': 4},
                algo_thresholds=algo_cfg,
            )
            self.assertAlmostEqual(res_default_amp['metrics']['z_min_m'], 0.15, places=3)
            self.assertEqual(
                res_default_amp['checks']['vertical_envelope']['status'],
                CheckStatus.CRITICAL.value,
            )
            res_safe_amp = evaluate_formation_algorithm(
                task_mode=mode,
                params={'num_drones': 4, 'amplitude': 0.05},
                algo_thresholds=algo_cfg,
            )
            self.assertNotEqual(
                res_safe_amp['checks']['vertical_envelope']['status'],
                CheckStatus.CRITICAL.value,
            )


if __name__ == '__main__':
    unittest.main()
