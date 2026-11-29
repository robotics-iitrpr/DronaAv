#!/usr/bin/env python3
"""Unit tests for PreflightValidator covering all 6 domains and injectable faults."""

import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from ground_control.preflight_validator import (  # noqa: E402
    FAIL,
    PASS,
    WARN,
    PreflightValidator,
    load_thresholds_config,
    parse_drone_ids,
)


CONFIG_YAML = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "config", "preflight_thresholds.yaml")
)


def populate_healthy_swarm(v: PreflightValidator, drone_ids, now=1000.0):
    """Feed realistic Primus V5 healthy telemetry for all drone_ids."""
    nodes = []
    pubs = {}
    subs = {}
    for d in drone_ids:
        nodes.extend([
            f"/pluto_node_d{d}",
            f"/pluto_server_d{d}",
            f"/pluto_trajectory_controller_d{d}",
            f"/aruco_localization_d{d}",
        ])
        pubs[d] = 1
        subs[d] = 1
    v.update_graph(nodes, pubs, subs, now=now)

    n = len(drone_ids)
    for idx, d in enumerate(drone_ids):
        ang = 2.0 * math.pi * idx / max(n, 1)
        x0, y0, z0 = 0.65 * math.cos(ang), 0.65 * math.sin(ang), 0.02

        # 50 Hz commands & sensors & 30 Hz odom over last 1.0 s
        for k in range(50):
            t = now - 1.0 + k * 0.02
            v.ingest_command(d, {
                "rc_roll": 1500, "rc_pitch": 1500, "rc_yaw": 1500, "rc_throttle": 1000,
                "rc_aux1": 1800, "rc_aux2": 1500, "rc_aux3": 1000, "rc_aux4": 1200,
            }, now=t)
            v.ingest_sensor(d, {
                "roll": -0.3, "pitch": 0.1, "yaw": (110 + (k % 3)) % 360,
                "acc_x": 0.0, "acc_y": -2.0, "acc_z": 511.0,
                "gyro_x": -1.0 + (k % 2), "gyro_y": -1.0, "gyro_z": -2.0,
                "mag_x": -64.0, "mag_y": 161.0, "mag_z": -101.0,
                "alt": 0.0, "battery": 4.10 - 0.02 * idx, "rssi": 0,
            }, now=t)
        for k in range(30):
            t = now - 1.0 + k * (1.0 / 30.0)
            jitter = 0.002 * ((k % 3) - 1)
            v.ingest_odom(d, (x0 + jitter, y0 - jitter, z0), (0.0, 0.0, 0.0), now=t)

        # 2 Hz fc_status
        for k in range(4):
            t = now - 1.5 + k * 0.5
            v.ingest_fc_status(d, {
                "variant": "MAGIS V2",
                "board_name": "PRIMUS V5",
                "build_date": "03-11-2026",
                "build_time": "11:16:12",
                "uid": f"002d003{d}-4748570a-20373134",
                "pid_hash": "deadbeef1234",
                "cycle_time_us": 128,
                "i2c_errors": 4,
                "sensor_mask": 7,
                "flight_mode_flags": 0x02,
                "active_modes": ["ANGLE"],
                "motors": [1000, 1000, 1000, 1000],
                "rc": [1500, 1500, 1500, 1000, 1800, 1500, 1000, 1200],
                "trim_pitch": 10,
                "trim_roll": 1,
                "battery_v": 4.10 - 0.02 * idx,
                "current_ma": 130,
                "mah_drawn": 5,
                "mah_remaining": 538,
                "battery_soc_pct": 89,
                "battery_warning": 0,
            }, now=t)

        v.ingest_armed(d, False, now=now)

        # Smooth circular wave path starting at spawn (x0, y0, z0)
        pts = []
        for k in range(41):
            frac = k / 40.0
            if frac <= 0.25:
                s = frac / 0.25
                pts.append((x0, y0, z0 + s * (1.0 - z0)))
            else:
                th = ang + 2.0 * math.pi * ((frac - 0.25) / 0.75)
                pts.append((0.65 * math.cos(th), 0.65 * math.sin(th), 1.0 + 0.15 * math.sin(2.0 * th)))
        v.ingest_path(d, pts, now=now)


def find_check(report, drone_id, check_id):
    if drone_id == "swarm":
        items = report["swarm_checks"]
    else:
        items = report["drones"][str(drone_id)]["checks"]
    for c in items:
        if c["id"] == check_id:
            return c
    raise AssertionError(f"Check {check_id} not found for {drone_id}")


class TestPreflightValidator(unittest.TestCase):
    def setUp(self):
        self.cfg = load_thresholds_config(CONFIG_YAML)
        self.cfg["drone_ids"] = [1, 2, 3, 4]

    def test_healthy_four_drone_swarm_is_go(self):
        with tempfile.TemporaryDirectory() as tmp:
            v = PreflightValidator(self.cfg, log_dir=tmp)
            populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
            rep = v.evaluate(now=1000.0, log_report=True)
            self.assertEqual(rep["overall"], "GO", rep["blocker_reasons"])
            # Ensure strictly valid JSON (no NaN/Inf)
            json.dumps(rep, allow_nan=False)
            snap = v.build_telemetry_snapshot(now=1000.0)
            json.dumps(snap, allow_nan=False)
            self.assertTrue(os.path.isfile(v.logger.log_path))
            v.logger.close()

    def test_baro_and_headfree_active_blocks_arming(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        v.ingest_fc_status(2, {
            **v.drones[2].last_fc_status,
            "flight_mode_flags": 0x2A,
            "active_modes": ["ANGLE", "BARO", "HEADFREE"],
        }, now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, 2, "FC_01")["status"], FAIL)

    def test_warm_drone3_i2c_trickle_warns_not_blocks_while_storm_blocks(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        # Simulate Drone 3 warm session: 139 -> 142 over 17s (~0.18/s) -> WARN only
        v.drones[3].i2c_history.clear()
        v.ingest_fc_status(3, {**v.drones[3].last_fc_status, "i2c_errors": 139}, now=983.0)
        v.ingest_fc_status(3, {**v.drones[3].last_fc_status, "i2c_errors": 142}, now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(find_check(rep, 3, "FC_02")["status"], WARN)
        self.assertEqual(rep["overall"], "GO")

        # Now inject active I2C bus storm (+20 errors in 1s) -> FAIL / NO_GO
        v.ingest_fc_status(3, {**v.drones[3].last_fc_status, "i2c_errors": 162}, now=1001.0)
        rep2 = v.evaluate(now=1001.0)
        self.assertEqual(find_check(rep2, 3, "FC_02")["status"], FAIL)
        self.assertEqual(rep2["overall"], "NO_GO")

    def test_duplicate_uid_and_publisher_conflict_block(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        # Duplicate UID between d1 and d2
        v.ingest_fc_status(2, {**v.drones[2].last_fc_status, "uid": v.drones[1].last_fc_status["uid"]}, now=1000.0)
        # Duplicate publisher on /d1_drone_command (e.g. key_handling running!)
        v.graph_state["cmd_pub_count"][1] = 2
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, "swarm", "NET_03")["status"], FAIL)
        self.assertEqual(find_check(rep, 1, "NET_02")["status"], FAIL)

    def test_low_battery_and_rc_echo_mismatch_block(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        v.ingest_sensor(1, {**v.drones[1].last_sensor, "battery": 3.55}, now=1000.0)
        v.ingest_fc_status(1, {
            **v.drones[1].last_fc_status,
            "battery_v": 3.55,
            "battery_soc_pct": 18,
            "battery_warning": 2,
            "rc": [1500, 1500, 1500, 1200, 1500, 1500, 1500, 1275],
        }, now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, 1, "PWR_01")["status"], FAIL)
        self.assertEqual(find_check(rep, 1, "PWR_02")["status"], FAIL)
        self.assertEqual(find_check(rep, 1, "PWR_03")["status"], FAIL)
        self.assertEqual(find_check(rep, 1, "FC_10")["status"], FAIL)

    def test_nan_odom_sanitized_and_blocks(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        v.ingest_odom(4, (float("nan"), 0.0, 0.02), (0.0, 0.0, 0.0), now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, 4, "LOC_02")["status"], FAIL)
        # Must still serialize cleanly with allow_nan=False
        json.dumps(rep, allow_nan=False)
        json.dumps(v.build_telemetry_snapshot(now=1000.0), allow_nan=False)

    def test_trajectory_collision_and_geofence_oob_block(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        # Give drone 2 the exact same path as drone 1 -> predicted collision!
        v.ingest_path(2, list(v.drones[1].last_path), now=1000.0)
        # Push drone 3 path outside arena x_max=1.5
        bad_path = [(p[0] + 2.0, p[1], p[2]) for p in v.drones[3].last_path]
        v.ingest_path(3, bad_path, now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, "swarm", "SWM_02")["status"], FAIL)
        self.assertEqual(find_check(rep, 3, "TRJ_03")["status"], FAIL)

    def test_strict_mode_blocks_on_unconfirmed_axis_bench(self):
        cfg = load_thresholds_config(CONFIG_YAML)
        cfg["drone_ids"] = [1]
        cfg["strict_mode"] = True
        v = PreflightValidator(cfg)
        populate_healthy_swarm(v, [1], now=1000.0)
        rep = v.evaluate(now=1000.0)
        self.assertEqual(rep["overall"], "NO_GO")
        self.assertEqual(find_check(rep, 1, "LOC_06")["status"], WARN)
        v.set_axis_bench_confirmed(1, True)
        rep2 = v.evaluate(now=1000.0)
        self.assertEqual(find_check(rep2, 1, "LOC_06")["status"], PASS)
        self.assertEqual(rep2["overall"], "GO", rep2["blocker_reasons"])


    def test_net02_allows_extra_subscribers_but_not_extra_publishers(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        v.graph_state["cmd_sub_count"][1] = 2
        self.assertEqual(find_check(v.evaluate(now=1000.0), 1, "NET_02")["status"], PASS)
        v.graph_state["cmd_sub_count"][1] = 0
        self.assertEqual(find_check(v.evaluate(now=1000.0), 1, "NET_02")["status"], FAIL)
        v.graph_state["cmd_sub_count"][1] = 1
        v.graph_state["cmd_pub_count"][1] = 2
        self.assertEqual(find_check(v.evaluate(now=1000.0), 1, "NET_02")["status"], FAIL)

    def test_armed_in_flight_does_not_false_fail(self):
        v = PreflightValidator(self.cfg)
        populate_healthy_swarm(v, [1, 2, 3, 4], now=1000.0)
        v.ingest_armed(1, True, now=1000.0)
        v.ingest_command(1, {
            "rc_roll": 1500, "rc_pitch": 1500, "rc_yaw": 1500, "rc_throttle": 1500,
            "rc_aux1": 1800, "rc_aux2": 1500, "rc_aux3": 1000, "rc_aux4": 1500,
        }, now=1000.0)
        v.ingest_fc_status(1, {
            **v.drones[1].last_fc_status,
            "motors": [1450, 1450, 1450, 1450],
            "active_modes": ["ANGLE", "ARM"],
            "flight_mode_flags": 0x03,
        }, now=1000.0)
        rep = v.evaluate(now=1000.0)
        for cid in ("FC_01", "FC_09", "CTL_02"):
            self.assertEqual(find_check(rep, 1, cid)["status"], PASS, cid)

        # Unexpected FC ARM while controller says disarmed must still fail
        v.ingest_armed(1, False, now=1000.5)
        v.ingest_command(1, {
            "rc_roll": 1500, "rc_pitch": 1500, "rc_yaw": 1500, "rc_throttle": 1000,
            "rc_aux1": 1800, "rc_aux2": 1500, "rc_aux3": 1000, "rc_aux4": 1200,
        }, now=1000.5)
        rep2 = v.evaluate(now=1000.5)
        self.assertEqual(find_check(rep2, 1, "FC_01")["status"], FAIL)
        self.assertEqual(find_check(rep2, 1, "FC_09")["status"], FAIL)

    def test_two_drone_bench_only_mode_validates_hardware_without_camera_or_controller(self):
        cfg = load_thresholds_config(CONFIG_YAML)
        cfg["drone_ids"] = [1, 2]
        cfg["bench_only_mode"] = True
        v = PreflightValidator(cfg)
        now = 1000.0
        v.update_graph(
            ["/pluto_node_d1", "/pluto_server_d1", "/pluto_node_d2", "/pluto_server_d2"],
            {1: 0, 2: 0}, {1: 0, 2: 0}, now=now,
        )
        for idx, d in enumerate([1, 2]):
            for k in range(50):
                t = now - 1.0 + k * 0.02
                v.ingest_sensor(d, {
                    "roll": -0.3, "pitch": 0.1, "yaw": 110 + (k % 3),
                    "acc_x": 0.0, "acc_y": -2.0, "acc_z": 511.0,
                    "gyro_x": -1.0 + (k % 2), "gyro_y": -1.0, "gyro_z": -2.0,
                    "mag_x": -64.0, "mag_y": 161.0, "mag_z": -101.0,
                    "alt": 0.0, "battery": 4.10 - 0.02 * idx, "rssi": 0,
                }, now=t)
            for k in range(4):
                v.ingest_fc_status(d, {
                    "ip_address": f"192.168.1.10{d}",
                    "variant": "MAGIS V2", "board_name": "PRIMUS V5",
                    "build_date": "03-11-2026", "build_time": "11:16:12",
                    "uid": f"002d003{d}-4748570a-20373134", "pid_hash": "deadbeef1234",
                    "cycle_time_us": 128, "i2c_errors": 4, "sensor_mask": 7,
                    "flight_mode_flags": 0x02, "active_modes": ["ANGLE"],
                    "motors": [1000] * 4, "rc": [1500, 1500, 1500, 1000, 1800, 1500, 1000, 1200],
                    "trim_pitch": 10, "trim_roll": 1,
                    "battery_v": 4.10, "current_ma": 130, "mah_drawn": 5,
                    "mah_remaining": 538, "battery_soc_pct": 89, "battery_warning": 0,
                }, now=now - 1.5 + k * 0.5)
        rep = v.evaluate(now=now)
        self.assertEqual(rep["overall"], "GO", rep["blocker_reasons"])
        self.assertTrue(rep["bench_only_mode"])
        self.assertEqual(find_check(rep, 1, "LOC_01")["status"], "SKIP")
        self.assertEqual(find_check(rep, 2, "CTL_01")["status"], "SKIP")
        self.assertEqual(find_check(rep, "swarm", "SWM_01")["status"], "SKIP")

        snap = v.build_telemetry_snapshot(now=now)
        json.dumps(snap, allow_nan=False)
        d1 = snap["drones"]["1"]
        for key in ("motors", "rc_echo", "rates", "current_ma", "ip_address", "trim", "acc"):
            self.assertIsNotNone(d1[key], key)

        # Drone 2 gets BARO ON -> must block even in bench mode
        v.ingest_fc_status(2, {**v.drones[2].last_fc_status, "active_modes": ["ANGLE", "BARO"]}, now=now)
        self.assertEqual(v.evaluate(now=now)["overall"], "NO_GO")
        # Drone 2 low battery -> must block even in bench mode
        v.ingest_fc_status(2, {**v.drones[2].last_fc_status, "active_modes": ["ANGLE"],
                               "battery_soc_pct": 10, "battery_v": 3.5}, now=now)
        v.ingest_sensor(2, {**v.drones[2].last_sensor, "battery": 3.5}, now=now)
        self.assertEqual(v.evaluate(now=now)["overall"], "NO_GO")

    def test_parse_drone_ids_variants(self):
        self.assertEqual(parse_drone_ids("[1,2]"), [1, 2])
        self.assertEqual(parse_drone_ids("1, 2, 3, 4"), [1, 2, 3, 4])
        self.assertEqual(parse_drone_ids([1, 2]), [1, 2])
        self.assertEqual(parse_drone_ids(3), [3])
        self.assertEqual(parse_drone_ids(""), [])
        self.assertEqual(parse_drone_ids(None), [])
        self.assertEqual(parse_drone_ids("[1,1,99,2]"), [1, 2])


if __name__ == "__main__":
    unittest.main()
