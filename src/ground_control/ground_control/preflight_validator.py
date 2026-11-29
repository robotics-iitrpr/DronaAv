#!/usr/bin/env python3
"""Pre-Flight Validation Engine for DronaAv Pluto 1.2 Multi-Drone Swarm.

Pure-Python validation core (no rclpy imports inside the evaluator) fed by
live ROS 2 telemetry snapshots from TopicWebSocketBridge (or unit tests).
Evaluates all 6 domains:
  1. Network, ROS 2 Graph & Hardware Identity (NET_01..NET_05)
  2. Power & MagisV2 BMS Battery Health       (PWR_01..PWR_05)
  3. MagisV2 Flight Controller & Sensors      (FC_01..FC_10)
  4. External Vision Localization (ArUco)     (LOC_01..LOC_06)
  5. Controller & Safety State                (CTL_01..CTL_02)
  6. Trajectory & Multi-Drone Swarm Safety    (TRJ_01..TRJ_04, SWM_01..SWM_03)
"""

from collections import deque
import copy
import datetime
import json
import math
import os
import statistics
import time

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


PASS = "PASS"
WARN = "WARN"
FAIL = "FAIL"
SKIP = "SKIP"

BLOCKER = "BLOCKER"
WARNING = "WARNING"


DEFAULT_CONFIG = {
    "drone_ids": [1],
    "strict_mode": False,
    "allow_missing_fc_status": False,
    "require_trajectory_path": True,
    "bench_only_mode": False,
    "arena": {
        "x_min": -1.5,
        "x_max": 1.5,
        "y_min": -1.5,
        "y_max": 1.5,
        "z_min": -0.05,
        "z_max": 1.8,
        "wall_margin_m": 0.25,
    },
    "network": {
        "sensor_min_hz_pass": 20.0,
        "sensor_min_hz_warn": 10.0,
        "sensor_max_age_pass_s": 0.30,
        "sensor_max_age_fail_s": 0.50,
        "fc_status_max_age_s": 2.0,
    },
    "power": {
        "battery_v_pass": 3.85,
        "battery_v_warn": 3.70,
        "battery_v_max": 4.35,
        "soc_pct_pass": 50,
        "soc_pct_warn": 30,
        "swarm_voltage_spread_pass": 0.15,
        "swarm_voltage_spread_warn": 0.25,
        "idle_current_ma_pass": 250,
        "idle_current_ma_warn": 400,
    },
    "fc": {
        "require_angle_on": True,
        "forbid_baro_on": True,
        "forbid_headfree_on": True,
        "forbid_mag_on": True,
        "i2c_rate_pass_per_s": 0.5,
        "i2c_rate_fail_per_s": 5.0,
        "i2c_total_warn": 50,
        "required_sensor_mask": 7,
        "cycle_time_us_pass": 250,
        "cycle_time_us_warn": 500,
        "level_deg_pass": 3.0,
        "level_deg_warn": 8.0,
        "acc_1g_lsb": 512.0,
        "acc_norm_tol_pass": 32.0,
        "acc_norm_tol_warn": 52.0,
        "gyro_abs_mean_pass": 12.0,
        "gyro_abs_mean_warn": 25.0,
        "gyro_std_pass": 5.0,
        "gyro_std_warn": 10.0,
        "mag_norm_min_pass": 120.0,
        "mag_norm_max_pass": 420.0,
        "mag_norm_min_fail": 50.0,
        "mag_norm_max_fail": 600.0,
        "yaw_std_pass_deg": 3.5,
        "yaw_std_warn_deg": 7.0,
        "trim_abs_pass": 25,
        "trim_abs_warn": 60,
        "trim_abs_fail": 100,
        "motor_idle_max": 1020,
        "rc_echo_tol_pass": 15,
        "rc_echo_tol_warn": 30,
    },
    "localization": {
        "odom_min_hz_pass": 25.0,
        "odom_min_hz_warn": 18.0,
        "odom_max_age_pass_s": 0.15,
        "odom_max_age_fail_s": 0.30,
        "floor_z_pass_m": 0.10,
        "floor_z_warn_m": 0.18,
        "stationary_speed_pass_ms": 0.08,
        "stationary_speed_warn_ms": 0.15,
        "pos_jitter_pass_m": 0.015,
        "pos_jitter_warn_m": 0.030,
    },
    "controller": {
        "cmd_min_hz_pass": 45.0,
        "cmd_min_hz_warn": 35.0,
        "cmd_max_age_s": 0.15,
        "disarmed_throttle": 1000,
        "disarmed_aux4_max": 1299,
        "neutral_rc": 1500,
        "neutral_tol": 10,
    },
    "trajectory": {
        "path_max_age_s": 3.5,
        "start_align_pass_m": 0.12,
        "start_align_warn_m": 0.20,
        "max_step_jump_m": 0.35,
        "max_horiz_speed_pass_ms": 1.2,
        "max_horiz_speed_warn_ms": 1.8,
        "max_vert_speed_pass_ms": 0.8,
        "max_vert_speed_warn_ms": 1.2,
    },
    "swarm": {
        "init_sep_pass_m": 0.50,
        "init_sep_warn_m": 0.40,
        "traj_sep_pass_m": 0.45,
        "traj_sep_warn_m": 0.35,
        "downwash_dz_m": 0.25,
        "downwash_xy_warn_m": 0.35,
    },
}


def parse_drone_ids(raw) -> list:
    """Parse drone ids from an int list, '[1,2]', '1,2', or a single int (range 1..10)."""
    import re as _re
    if raw is None:
        return []
    if isinstance(raw, (list, tuple)):
        vals = [int(x) for x in raw]
    elif isinstance(raw, int):
        vals = [raw]
    else:
        vals = [int(m) for m in _re.findall(r"\d+", str(raw))]
    out = []
    for v in vals:
        if 1 <= v <= 10 and v not in out:
            out.append(v)
    return out


def deep_merge(base: dict, override: dict) -> dict:
    """Recursively merge override dict into a deep copy of base."""
    result = copy.deepcopy(base)
    if not isinstance(override, dict):
        return result
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            result[k] = deep_merge(result[k], v)
        else:
            result[k] = copy.deepcopy(v)
    return result


def load_thresholds_config(yaml_path=None) -> dict:
    """Load YAML thresholds file merged onto DEFAULT_CONFIG."""
    cfg = copy.deepcopy(DEFAULT_CONFIG)
    if yaml_path and os.path.isfile(yaml_path) and yaml is not None:
        with open(yaml_path, "r", encoding="utf-8") as fh:
            loaded = yaml.safe_load(fh) or {}
        cfg = deep_merge(cfg, loaded)
    return cfg


def sanitize_json(obj):
    """Recursively replace NaN/Inf floats with None and convert numpy/arrays to lists."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {str(k): sanitize_json(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [sanitize_json(v) for v in obj]
    if hasattr(obj, "tolist"):
        return sanitize_json(obj.tolist())
    if isinstance(obj, bytes):
        return list(obj)
    return obj


def _rate_hz(timestamps: deque, now: float, window_s: float = 2.0) -> float:
    """Estimate message frequency (Hz) from recent timestamps within window_s."""
    recent = [t for t in timestamps if (now - t) <= window_s]
    if len(recent) < 2:
        return 0.0
    span = max(recent[-1] - recent[0], 1e-3)
    return (len(recent) - 1) / span


def _circular_yaw_std_deg(yaws_deg) -> float:
    """Compute circular standard deviation (degrees) handling 0/359 wraparound."""
    if len(yaws_deg) < 2:
        return 0.0
    s = sum(math.sin(math.radians(a)) for a in yaws_deg) / len(yaws_deg)
    c = sum(math.cos(math.radians(a)) for a in yaws_deg) / len(yaws_deg)
    R = max(min(math.hypot(s, c), 1.0), 1e-9)
    return math.degrees(math.sqrt(-2.0 * math.log(R)))


def _check(check_id, domain, label, status, severity, value, threshold, message, hint=""):
    return {
        "id": check_id,
        "domain": domain,
        "label": label,
        "status": status,
        "severity": severity,
        "value": value,
        "threshold": threshold,
        "message": message,
        "hint": hint,
    }


class DroneTelemetryBuffer:
    """Rolling telemetry state for a single drone."""

    def __init__(self, drone_id: int):
        self.drone_id = drone_id
        self.sensor_ts = deque(maxlen=120)
        self.sensor_samples = deque(maxlen=40)
        self.last_sensor = None

        self.fc_status_ts = deque(maxlen=40)
        self.i2c_history = deque(maxlen=30)  # (t, i2c_errors)
        self.last_fc_status = None

        self.odom_ts = deque(maxlen=120)
        self.odom_positions = deque(maxlen=40)  # (t, x, y, z)
        self.last_odom = None

        self.cmd_ts = deque(maxlen=150)
        self.last_cmd = None

        self.last_armed = None
        self.last_armed_ts = 0.0

        self.last_setpoint = None
        self.last_setpoint_ts = 0.0

        self.last_path = None       # list of (x, y, z)
        self.last_path_ts = 0.0

        self.axis_bench_confirmed = False
        self.bench_origin = None


class EventLogger:
    """Timestamped JSONL flight/pre-flight event logger."""

    def __init__(self, log_dir: str):
        self.log_dir = log_dir
        self.log_path = None
        self._fp = None
        if log_dir:
            try:
                os.makedirs(log_dir, exist_ok=True)
                ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                self.log_path = os.path.join(log_dir, f"preflight_events_{ts}.jsonl")
                self._fp = open(self.log_path, "a", encoding="utf-8")
            except OSError:
                self._fp = None

    def write(self, event_type: str, payload: dict):
        if self._fp is None:
            return
        record = {
            "ts": time.time(),
            "iso": datetime.datetime.now().isoformat(),
            "event": event_type,
            "data": sanitize_json(payload),
        }
        try:
            self._fp.write(json.dumps(record, allow_nan=False) + "\n")
            self._fp.flush()
        except (OSError, ValueError):
            pass

    def close(self):
        if self._fp is not None:
            try:
                self._fp.close()
            except OSError:
                pass
            self._fp = None


class PreflightValidator:
    """Evaluates the complete 6-domain Pre-Flight Validation Matrix."""

    def __init__(self, config: dict = None, log_dir: str = None):
        self.cfg = deep_merge(DEFAULT_CONFIG, config or {})
        self.drone_ids = [int(d) for d in self.cfg.get("drone_ids", [1])]
        self.drones = {d: DroneTelemetryBuffer(d) for d in self.drone_ids}
        self.graph_state = {
            "nodes": set(),
            "cmd_pub_count": {},
            "cmd_sub_count": {},
            "updated_at": 0.0,
        }
        self.logger = EventLogger(log_dir) if log_dir else None
        self.last_report = None

    def set_drone_ids(self, drone_ids):
        ids = sorted({int(d) for d in drone_ids if 1 <= int(d) <= 10})
        if not ids:
            return
        self.drone_ids = ids
        self.cfg["drone_ids"] = ids
        for d in ids:
            if d not in self.drones:
                self.drones[d] = DroneTelemetryBuffer(d)

    def update_config(self, partial: dict):
        self.cfg = deep_merge(self.cfg, partial)
        if "drone_ids" in partial:
            self.set_drone_ids(partial["drone_ids"])

    def _buf(self, drone_id: int) -> DroneTelemetryBuffer:
        if drone_id not in self.drones:
            self.drones[drone_id] = DroneTelemetryBuffer(drone_id)
        return self.drones[drone_id]

    # ------------------------------------------------------------------ data ingest
    def update_graph(self, node_names, cmd_pub_counts: dict, cmd_sub_counts: dict, now: float = None):
        self.graph_state = {
            "nodes": set(node_names),
            "cmd_pub_count": dict(cmd_pub_counts),
            "cmd_sub_count": dict(cmd_sub_counts),
            "updated_at": now if now is not None else time.time(),
        }

    def ingest_sensor(self, drone_id: int, data: dict, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.sensor_ts.append(t)
        b.sensor_samples.append((t, data))
        b.last_sensor = data

    def ingest_fc_status(self, drone_id: int, data: dict, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.fc_status_ts.append(t)
        b.last_fc_status = data
        i2c = data.get("i2c_errors")
        if i2c is not None:
            b.i2c_history.append((t, int(i2c)))

    def ingest_odom(self, drone_id: int, pos, vel, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.odom_ts.append(t)
        p = [float(pos[0]), float(pos[1]), float(pos[2])]
        v = [float(vel[0]), float(vel[1]), float(vel[2])]
        b.last_odom = {"pos": p, "vel": v, "t": t}
        if all(math.isfinite(x) for x in p):
            b.odom_positions.append((t, p[0], p[1], p[2]))

    def ingest_command(self, drone_id: int, data: dict, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.cmd_ts.append(t)
        b.last_cmd = data

    def ingest_armed(self, drone_id: int, armed: bool, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.last_armed = bool(armed)
        b.last_armed_ts = t

    def ingest_setpoint(self, drone_id: int, pos, vel, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.last_setpoint = {
            "pos": [float(pos[0]), float(pos[1]), float(pos[2])],
            "vel": [float(vel[0]), float(vel[1]), float(vel[2])],
            "t": t,
        }
        b.last_setpoint_ts = t

    def ingest_path(self, drone_id: int, poses_xyz, now: float = None):
        t = now if now is not None else time.time()
        b = self._buf(drone_id)
        b.last_path = [(float(p[0]), float(p[1]), float(p[2])) for p in poses_xyz]
        b.last_path_ts = t

    def set_axis_bench_confirmed(self, drone_id: int, confirmed: bool):
        b = self._buf(drone_id)
        b.axis_bench_confirmed = bool(confirmed)
        if self.logger:
            self.logger.write("axis_bench_confirmed", {"drone_id": drone_id, "confirmed": bool(confirmed)})

    def start_bench_axis_test(self, drone_id: int) -> dict:
        """Capture current /dN_odom as reference for live +X/+Y/+Z hand-move verification."""
        b = self._buf(drone_id)
        if b.last_odom is None or not all(math.isfinite(x) for x in b.last_odom["pos"]):
            return {"ok": False, "error": f"No valid /d{drone_id}_odom available for bench axis test"}
        b.bench_origin = list(b.last_odom["pos"])
        return {
            "ok": True,
            "drone_id": drone_id,
            "origin_m": [round(x, 4) for x in b.bench_origin],
            "instructions": (
                "With PROPELLERS OFF, move drone +20 cm North (+X), +20 cm West (+Y), "
                "and +20 cm Up (+Z); confirm delta signs match, then confirm LOC_06."
            ),
        }

    # ------------------------------------------------------------------ per-drone checks
    def _evaluate_drone(self, d: int, now: float) -> list:
        b = self._buf(d)
        net = self.cfg["network"]
        pwr = self.cfg["power"]
        fc = self.cfg["fc"]
        loc = self.cfg["localization"]
        ctl = self.cfg["controller"]
        trj = self.cfg["trajectory"]
        arena = self.cfg["arena"]

        checks = []
        is_controller_armed = bool(b.last_armed)
        nodes = self.graph_state["nodes"]
        expected_bridge = [f"pluto_node_d{d}", f"/pluto_node_d{d}", "pluto_node", "/pluto_node"]
        expected_server = [f"pluto_server_d{d}", f"/pluto_server_d{d}", "pluto_service", "/pluto_service"]
        expected_ctrl = [
            f"pluto_trajectory_controller_d{d}",
            f"/pluto_trajectory_controller_d{d}",
            "pluto_trajectory_controller",
            "/pluto_trajectory_controller",
        ]
        expected_loc = [
            f"aruco_localization_d{d}",
            f"/aruco_localization_d{d}",
            "aruco_localization",
            "/aruco_localization",
        ]
        missing = []
        bench_only = bool(self.cfg.get("bench_only_mode", False))
        if not any(n in nodes for n in expected_bridge):
            missing.append(f"pluto_node_d{d}")
        if not any(n in nodes for n in expected_server):
            missing.append(f"pluto_server_d{d}")
        if not bench_only:
            if not any(n in nodes for n in expected_ctrl):
                missing.append(f"pluto_trajectory_controller_d{d}")
            if not any(n in nodes for n in expected_loc):
                missing.append(f"aruco_localization_d{d}")
        if not missing:
            alive_txt = "2/2 bench nodes alive" if bench_only else "4/4 alive"
            checks.append(_check("NET_01", "Network", "Required ROS nodes", PASS, BLOCKER, alive_txt, "all alive", "All required nodes active"))
        else:
            checks.append(_check(
                "NET_01", "Network", "Required ROS nodes", FAIL, BLOCKER,
                f"missing: {', '.join(missing)}", "all alive",
                f"Missing nodes: {', '.join(missing)}",
                "Launch missing nodes before pre-flight.",
            ))

        pubs = self.graph_state["cmd_pub_count"].get(d, 0)
        subs = self.graph_state["cmd_sub_count"].get(d, 0)
        if bench_only and pubs == 0:
            checks.append(_check("NET_02", "Network", "Command topic exclusivity", SKIP, BLOCKER, f"pub={pubs}, sub={subs}", "pub=1, sub>=1", "No controller in Bench Mode"))
        elif pubs == 1 and subs >= 1:
            checks.append(_check("NET_02", "Network", "Command topic exclusivity", PASS, BLOCKER, f"pub={pubs}, sub={subs}", "pub=1, sub>=1", f"/d{d}_drone_command has 1 publisher & {subs} subscriber(s)"))
        else:
            hint = "Stop key_handling or test_flight_sequence to avoid duplicate publishers." if pubs > 1 else "Ensure trajectory_controller and plutonode are running."
            checks.append(_check("NET_02", "Network", "Command topic exclusivity", FAIL, BLOCKER, f"pub={pubs}, sub={subs}", "pub=1, sub>=1", f"Expected 1 publisher & >=1 subscriber on /d{d}_drone_command", hint))

        sensor_age = (now - b.sensor_ts[-1]) if b.sensor_ts else float("inf")
        sensor_hz = _rate_hz(b.sensor_ts, now)
        if sensor_age <= net["sensor_max_age_pass_s"] and sensor_hz >= net["sensor_min_hz_pass"]:
            checks.append(_check("NET_05", "Network", "Telemetry link rate", PASS, BLOCKER, f"{sensor_hz:.1f} Hz (age {sensor_age:.2f}s)", f">={net['sensor_min_hz_pass']} Hz", "Telemetry link healthy"))
        elif sensor_age <= net["sensor_max_age_fail_s"] and sensor_hz >= net["sensor_min_hz_warn"]:
            checks.append(_check("NET_05", "Network", "Telemetry link rate", WARN, BLOCKER, f"{sensor_hz:.1f} Hz (age {sensor_age:.2f}s)", f">={net['sensor_min_hz_pass']} Hz", "Telemetry rate slightly degraded", "Check Wi-Fi signal or router congestion."))
        else:
            val_str = "no data" if not b.sensor_ts else f"{sensor_hz:.1f} Hz (age {sensor_age:.2f}s)"
            checks.append(_check("NET_05", "Network", "Telemetry link rate", FAIL, BLOCKER, val_str, f">={net['sensor_min_hz_warn']} Hz, age<={net['sensor_max_age_fail_s']}s", "Telemetry link missing or stale", f"Verify plutonode & plutoserver for drone {d}."))

        # --- Domain 2: Power & MagisV2 BMS ---
        fcs = b.last_fc_status
        fcs_age = (now - b.fc_status_ts[-1]) if b.fc_status_ts else float("inf")
        fcs_fresh = (fcs is not None) and (fcs_age <= net["fc_status_max_age_s"])

        vbat = None
        if b.last_sensor is not None and sensor_age <= net["sensor_max_age_fail_s"]:
            vbat = float(b.last_sensor.get("battery", 0.0))
        elif fcs_fresh and fcs.get("battery_v") is not None:
            vbat = float(fcs["battery_v"])

        if vbat is None or vbat <= 0.0 or vbat > pwr["battery_v_max"]:
            checks.append(_check("PWR_01", "Power", "Battery voltage", FAIL, BLOCKER, f"{vbat} V" if vbat is not None else "no data", f">={pwr['battery_v_pass']} V", "Invalid or missing battery voltage", "Check drone power & telemetry link."))
        elif vbat >= pwr["battery_v_pass"]:
            checks.append(_check("PWR_01", "Power", "Battery voltage", PASS, BLOCKER, f"{vbat:.3f} V", f">={pwr['battery_v_pass']} V", "Battery voltage healthy"))
        elif vbat >= pwr["battery_v_warn"]:
            checks.append(_check("PWR_01", "Power", "Battery voltage", WARN, BLOCKER, f"{vbat:.3f} V", f">={pwr['battery_v_pass']} V", "Battery mid-charge (OK for short test)", "Swap/recharge battery before full swarm demo."))
        else:
            checks.append(_check("PWR_01", "Power", "Battery voltage", FAIL, BLOCKER, f"{vbat:.3f} V", f">={pwr['battery_v_warn']} V", "Battery too low for safe takeoff", "Replace with a freshly charged 1S LiPo."))

        fc_missing_status = SKIP if self.cfg.get("allow_missing_fc_status", False) else FAIL

        if fcs_fresh and fcs.get("battery_soc_pct") is not None:
            soc = int(fcs["battery_soc_pct"])
            mah_rem = fcs.get("mah_remaining")
            val_txt = f"{soc}% ({mah_rem} mAh rem)" if mah_rem is not None else f"{soc}%"
            if soc >= pwr["soc_pct_pass"]:
                checks.append(_check("PWR_02", "Power", "BMS State of Charge", PASS, BLOCKER, val_txt, f">={pwr['soc_pct_pass']}%", "Battery SoC healthy"))
            elif soc >= pwr["soc_pct_warn"]:
                checks.append(_check("PWR_02", "Power", "BMS State of Charge", WARN, BLOCKER, val_txt, f">={pwr['soc_pct_pass']}%", "Battery SoC moderate", "Charge battery before multi-drone wave."))
            else:
                checks.append(_check("PWR_02", "Power", "BMS State of Charge", FAIL, BLOCKER, val_txt, f">={pwr['soc_pct_warn']}%", "Battery SoC critically low", "Swap battery immediately."))
        else:
            checks.append(_check("PWR_02", "Power", "BMS State of Charge", fc_missing_status, BLOCKER, "no /fc_status", f">={pwr['soc_pct_pass']}%", f"No fresh /d{d}_fc_status BMS data", "Ensure updated plutodrone is built and running."))

        if fcs_fresh and fcs.get("battery_warning") is not None:
            bw = int(fcs["battery_warning"])
            if bw == 0:
                checks.append(_check("PWR_03", "Power", "Firmware battery warning", PASS, BLOCKER, "0 (OK)", "==0", "No firmware battery warning"))
            elif bw == 1:
                checks.append(_check("PWR_03", "Power", "Firmware battery warning", WARN, BLOCKER, "1 (LOW)", "==0", "Firmware reports low battery warning", "Charge battery soon."))
            else:
                checks.append(_check("PWR_03", "Power", "Firmware battery warning", FAIL, BLOCKER, f"{bw} (CRITICAL)", "==0", "Firmware critical battery flag", "Replace battery immediately."))
        else:
            checks.append(_check("PWR_03", "Power", "Firmware battery warning", fc_missing_status, BLOCKER, "no /fc_status", "==0", f"No fresh /d{d}_fc_status"))

        if fcs_fresh and fcs.get("current_ma") is not None:
            curr = float(fcs["current_ma"])
            if curr <= pwr["idle_current_ma_pass"]:
                checks.append(_check("PWR_05", "Power", "Disarmed idle current", PASS, WARNING, f"{curr:.0f} mA", f"<={pwr['idle_current_ma_pass']} mA", "Idle current draw normal"))
            elif curr <= pwr["idle_current_ma_warn"]:
                checks.append(_check("PWR_05", "Power", "Disarmed idle current", WARN, WARNING, f"{curr:.0f} mA", f"<={pwr['idle_current_ma_pass']} mA", "Elevated idle current", "Inspect motors/wires for drag or short."))
            else:
                checks.append(_check("PWR_05", "Power", "Disarmed idle current", FAIL, WARNING, f"{curr:.0f} mA", f"<={pwr['idle_current_ma_warn']} mA", "Abnormal high idle current", "Power off and inspect hardware."))
        else:
            checks.append(_check("PWR_05", "Power", "Disarmed idle current", SKIP, WARNING, "no /fc_status", f"<={pwr['idle_current_ma_pass']} mA", "Waiting for /fc_status"))

        # --- Domain 3: MagisV2 Flight Controller & Onboard Sensors ---
        if fcs_fresh and fcs.get("flight_mode_flags") is not None:
            modes = set(fcs.get("active_modes") or [])
            bad_modes = []
            if fc["require_angle_on"] and "ANGLE" not in modes:
                bad_modes.append("ANGLE is OFF")
            if fc["forbid_baro_on"] and "BARO" in modes:
                bad_modes.append("BARO is ON (set rc_aux3 < 1300)")
            if fc["forbid_headfree_on"] and "HEADFREE" in modes:
                bad_modes.append("HEADFREE is ON (set rc_aux1 > 1700)")
            if fc["forbid_mag_on"] and "MAG" in modes:
                bad_modes.append("MAG is ON (set rc_aux1 > 1700)")
            if "FAILSAFE" in modes:
                bad_modes.append("FAILSAFE active")
            if "ARM" in modes and not is_controller_armed:
                bad_modes.append("FC already ARMED")
            mode_str = ", ".join(sorted(modes)) if modes else "NONE"
            if not bad_modes:
                checks.append(_check("FC_01", "FlightController", "Flight modes (ANGLE only)", PASS, BLOCKER, mode_str, "ANGLE ON; BARO/HEADFREE/ARM OFF", "Flight modes properly configured"))
            else:
                checks.append(_check(
                    "FC_01", "FlightController", "Flight modes (ANGLE only)", FAIL, BLOCKER,
                    mode_str, "ANGLE ON; BARO/HEADFREE/ARM OFF",
                    "; ".join(bad_modes),
                    "Set controller rc_aux1=1800, rc_aux3=1000, rc_aux4=1200.",
                ))
        else:
            checks.append(_check("FC_01", "FlightController", "Flight modes (ANGLE only)", fc_missing_status, BLOCKER, "no MSP_STATUS", "ANGLE ON; BARO/HEADFREE OFF", "Waiting for MSP_STATUS via /fc_status"))

        if fcs_fresh and fcs.get("i2c_errors") is not None:
            i2c_now = int(fcs["i2c_errors"])
            rate = 0.0
            recent_i2c = [(ti, ei) for ti, ei in b.i2c_history if (now - ti) <= 6.0]
            if len(recent_i2c) < 2 and len(b.i2c_history) >= 2:
                recent_i2c = [b.i2c_history[-2], b.i2c_history[-1]]
            if len(recent_i2c) >= 2:
                t0, e0 = recent_i2c[0]
                t1, e1 = recent_i2c[-1]
                rate_win = max(0.0, (e1 - e0) / max(t1 - t0, 1e-3))
                t_prev, e_prev = recent_i2c[-2]
                rate_inst = max(0.0, (e1 - e_prev) / max(t1 - t_prev, 1e-3))
                rate = max(rate_win, rate_inst)
            val_txt = f"total={i2c_now}, rate={rate:.2f}/s"
            if rate > fc["i2c_rate_fail_per_s"]:
                checks.append(_check("FC_02", "FlightController", "I2C bus error rate", FAIL, BLOCKER, val_txt, f"<={fc['i2c_rate_fail_per_s']}/s", "Rapid I2C bus errors (sensor bus failing)", "Reboot drone and inspect Primus V5 board."))
            elif rate > fc["i2c_rate_pass_per_s"] or i2c_now > fc["i2c_total_warn"]:
                checks.append(_check("FC_02", "FlightController", "I2C bus error rate", WARN, BLOCKER, val_txt, f"<={fc['i2c_rate_pass_per_s']}/s, total<={fc['i2c_total_warn']}", "Elevated cumulative or slow-ticking I2C errors", "Power-cycle drone if count keeps rising."))
            else:
                checks.append(_check("FC_02", "FlightController", "I2C bus error rate", PASS, BLOCKER, val_txt, f"<={fc['i2c_rate_pass_per_s']}/s", "I2C bus healthy"))
        else:
            checks.append(_check("FC_02", "FlightController", "I2C bus error rate", fc_missing_status, BLOCKER, "no MSP_STATUS", f"<={fc['i2c_rate_pass_per_s']}/s", "Waiting for MSP_STATUS"))

        if fcs_fresh and fcs.get("sensor_mask") is not None:
            mask = int(fcs["sensor_mask"])
            req = int(fc["required_sensor_mask"])
            if (mask & req) == req:
                checks.append(_check("FC_03", "FlightController", "Onboard sensors present", PASS, BLOCKER, f"mask=0x{mask:02x}", f"mask&0x{req:02x}==0x{req:02x}", "ACC, BARO, and MAG detected"))
            else:
                checks.append(_check("FC_03", "FlightController", "Onboard sensors present", FAIL, BLOCKER, f"mask=0x{mask:02x}", f"mask&0x{req:02x}==0x{req:02x}", "Missing critical onboard sensor", "Power-cycle drone; inspect IMU/Mag hardware."))
        else:
            checks.append(_check("FC_03", "FlightController", "Onboard sensors present", fc_missing_status, BLOCKER, "no MSP_STATUS", "ACC+BARO+MAG", "Waiting for MSP_STATUS"))

        if fcs_fresh and fcs.get("cycle_time_us") is not None:
            ct = int(fcs["cycle_time_us"])
            if 0 < ct <= fc["cycle_time_us_pass"]:
                checks.append(_check("FC_04", "FlightController", "FC loop cycle time", PASS, WARNING, f"{ct} us", f"<={fc['cycle_time_us_pass']} us", "FC loop timing nominal"))
            elif ct <= fc["cycle_time_us_warn"]:
                checks.append(_check("FC_04", "FlightController", "FC loop cycle time", WARN, WARNING, f"{ct} us", f"<={fc['cycle_time_us_pass']} us", "FC loop slightly slow"))
            else:
                checks.append(_check("FC_04", "FlightController", "FC loop cycle time", FAIL, WARNING, f"{ct} us", f"<={fc['cycle_time_us_warn']} us", "FC loop stalled or invalid"))
        else:
            checks.append(_check("FC_04", "FlightController", "FC loop cycle time", SKIP, WARNING, "no MSP_STATUS", f"<={fc['cycle_time_us_pass']} us", "Waiting for MSP_STATUS"))

        if b.last_sensor is not None and sensor_age <= net["sensor_max_age_fail_s"]:
            r_deg = float(b.last_sensor.get("roll", 0.0))
            p_deg = float(b.last_sensor.get("pitch", 0.0))
            tilt = max(abs(r_deg), abs(p_deg))
            val_txt = f"roll={r_deg:+.1f}°, pitch={p_deg:+.1f}°"
            if tilt <= fc["level_deg_pass"]:
                checks.append(_check("FC_05", "FlightController", "Floor level orientation", PASS, BLOCKER, val_txt, f"<={fc['level_deg_pass']}°", "Drone level on floor"))
            elif tilt <= fc["level_deg_warn"]:
                checks.append(_check("FC_05", "FlightController", "Floor level orientation", WARN, BLOCKER, val_txt, f"<={fc['level_deg_pass']}°", "Slight tilt offset detected", "Place on flat surface or trigger Calibrate ACC."))
            else:
                checks.append(_check("FC_05", "FlightController", "Floor level orientation", FAIL, BLOCKER, val_txt, f"<={fc['level_deg_warn']}°", "Drone tilted too far to arm safely", "Level drone and run ACC calibration."))
        else:
            checks.append(_check("FC_05", "FlightController", "Floor level orientation", FAIL, BLOCKER, "no sensor data", f"<={fc['level_deg_pass']}°", "No attitude telemetry"))

        # FC_06: IMU liveness, 1g = 512 LSB, resting gyro noise
        recent_s = [s for t, s in b.sensor_samples if (now - t) <= 2.0]
        if len(recent_s) >= 3:
            acc_norms = [
                math.sqrt(float(s.get("acc_x", 0))**2 + float(s.get("acc_y", 0))**2 + float(s.get("acc_z", 0))**2)
                for s in recent_s
            ]
            acc_mean = statistics.mean(acc_norms)
            gx = [float(s.get("gyro_x", 0)) for s in recent_s]
            gy = [float(s.get("gyro_y", 0)) for s in recent_s]
            gz = [float(s.get("gyro_z", 0)) for s in recent_s]
            g_max_mean = max(abs(statistics.mean(gx)), abs(statistics.mean(gy)), abs(statistics.mean(gz)))
            g_max_std = max(statistics.stdev(gx), statistics.stdev(gy), statistics.stdev(gz))
            all_zero = (acc_mean < 1.0)
            acc_err = abs(acc_mean - fc["acc_1g_lsb"])
            val_txt = f"|acc|={acc_mean:.1f}, |gyro|={g_max_mean:.1f} (std {g_max_std:.1f})"
            if all_zero or acc_err > fc["acc_norm_tol_warn"] or g_max_mean > fc["gyro_abs_mean_warn"] or g_max_std > fc["gyro_std_warn"]:
                checks.append(_check("FC_06", "FlightController", "IMU 1g & gyro health", FAIL, BLOCKER, val_txt, f"|acc|≈{fc['acc_1g_lsb']}±{fc['acc_norm_tol_pass']}", "IMU out of spec, moving, or dead", "Keep drone still on floor; check IMU sensor."))
            elif acc_err > fc["acc_norm_tol_pass"] or g_max_mean > fc["gyro_abs_mean_pass"] or g_max_std > fc["gyro_std_pass"]:
                checks.append(_check("FC_06", "FlightController", "IMU 1g & gyro health", WARN, BLOCKER, val_txt, f"|acc|≈{fc['acc_1g_lsb']}±{fc['acc_norm_tol_pass']}", "IMU slightly noisy/off-1g"))
            else:
                checks.append(_check("FC_06", "FlightController", "IMU 1g & gyro health", PASS, BLOCKER, val_txt, f"|acc|≈{fc['acc_1g_lsb']}±{fc['acc_norm_tol_pass']}", "IMU healthy and stationary"))
        else:
            checks.append(_check("FC_06", "FlightController", "IMU 1g & gyro health", FAIL, BLOCKER, f"{len(recent_s)} samples", ">=3 samples", "Insufficient IMU samples"))

        # FC_07: Magnetometer & yaw stability
        if len(recent_s) >= 3:
            mag_norms = [
                math.sqrt(float(s.get("mag_x", 0))**2 + float(s.get("mag_y", 0))**2 + float(s.get("mag_z", 0))**2)
                for s in recent_s
            ]
            yaws = [float(s.get("yaw", 0)) for s in recent_s]
            m_mean = statistics.mean(mag_norms)
            y_std = _circular_yaw_std_deg(yaws)
            val_txt = f"|mag|={m_mean:.1f}, yaw={yaws[-1]:.0f}° (std {y_std:.2f}°)"
            if m_mean < fc["mag_norm_min_fail"] or m_mean > fc["mag_norm_max_fail"] or y_std > fc["yaw_std_warn_deg"]:
                checks.append(_check("FC_07", "FlightController", "Magnetometer & yaw", FAIL, BLOCKER, val_txt, f"|mag|∈[{fc['mag_norm_min_pass']},{fc['mag_norm_max_pass']}], std<={fc['yaw_std_pass_deg']}°", "Magnetic anomaly or dead compass", "Move drone away from steel/magnets/laptops."))
            elif m_mean < fc["mag_norm_min_pass"] or m_mean > fc["mag_norm_max_pass"] or y_std > fc["yaw_std_pass_deg"]:
                checks.append(_check("FC_07", "FlightController", "Magnetometer & yaw", WARN, BLOCKER, val_txt, f"std<={fc['yaw_std_pass_deg']}°", "Moderate magnetic interference", "Check nearby metal objects."))
            else:
                checks.append(_check("FC_07", "FlightController", "Magnetometer & yaw", PASS, BLOCKER, val_txt, f"std<={fc['yaw_std_pass_deg']}°", "Compass heading stable"))
        else:
            checks.append(_check("FC_07", "FlightController", "Magnetometer & yaw", FAIL, BLOCKER, "no data", "stable yaw", "Insufficient magnetometer samples"))

        # FC_08: EEPROM ACC trim
        if fcs_fresh and fcs.get("trim_pitch") is not None and fcs.get("trim_roll") is not None:
            tp, tr = int(fcs["trim_pitch"]), int(fcs["trim_roll"])
            tmax = max(abs(tp), abs(tr))
            val_txt = f"pitch={tp}, roll={tr}"
            if tmax <= fc["trim_abs_pass"]:
                checks.append(_check("FC_08", "FlightController", "EEPROM ACC trim", PASS, WARNING, val_txt, f"|trim|<={fc['trim_abs_pass']}", "ACC trims nominal"))
            elif tmax <= fc["trim_abs_fail"]:
                checks.append(_check("FC_08", "FlightController", "EEPROM ACC trim", WARN, WARNING, val_txt, f"|trim|<={fc['trim_abs_pass']}", "Large residual EEPROM trim", "Verify level flight or reset trim."))
            else:
                checks.append(_check("FC_08", "FlightController", "EEPROM ACC trim", FAIL, WARNING, val_txt, f"|trim|<={fc['trim_abs_fail']}", "Extreme EEPROM trim value"))
        else:
            checks.append(_check("FC_08", "FlightController", "EEPROM ACC trim", SKIP, WARNING, "no /fc_status", f"|trim|<={fc['trim_abs_pass']}", "Waiting for MSP_ACC_TRIM"))

        # FC_09: Motors idle
        if fcs_fresh and fcs.get("motors"):
            mots = [int(m) for m in fcs["motors"][:4]]
            if is_controller_armed:
                checks.append(_check("FC_09", "FlightController", "Motors idle (disarmed)", PASS, BLOCKER, str(mots), "n/a while armed", "In-flight motors active"))
            elif all(m <= fc["motor_idle_max"] for m in mots):
                checks.append(_check("FC_09", "FlightController", "Motors idle (disarmed)", PASS, BLOCKER, str(mots), f"all<={fc['motor_idle_max']}", "All 4 motors idle"))
            else:
                checks.append(_check("FC_09", "FlightController", "Motors idle (disarmed)", FAIL, BLOCKER, str(mots), f"all<={fc['motor_idle_max']}", "Motor output active while disarmed!", "Trigger KILL ALL immediately."))
        else:
            checks.append(_check("FC_09", "FlightController", "Motors idle (disarmed)", fc_missing_status, BLOCKER, "no MSP_MOTOR", f"all<={fc['motor_idle_max']}", "Waiting for MSP_MOTOR"))

        # FC_10: RC echo loopback (MSP_RC vs /dN_drone_command)
        cmd_age = (now - b.cmd_ts[-1]) if b.cmd_ts else float("inf")
        if fcs_fresh and fcs.get("rc") and b.last_cmd is not None and cmd_age <= ctl["cmd_max_age_s"] * 2.0:
            rc_echo = [int(x) for x in fcs["rc"][:8]]
            # Primus V5 MSP_RC echoes [roll, pitch, yaw, throttle, aux1, aux2, aux3, aux4]
            rc_sent = [
                int(b.last_cmd.get("rc_roll", 1500)),
                int(b.last_cmd.get("rc_pitch", 1500)),
                int(b.last_cmd.get("rc_yaw", 1500)),
                int(b.last_cmd.get("rc_throttle", 1000)),
                int(b.last_cmd.get("rc_aux1", 1500)),
                int(b.last_cmd.get("rc_aux2", 1500)),
                int(b.last_cmd.get("rc_aux3", 1500)),
                int(b.last_cmd.get("rc_aux4", 1200)),
            ]
            max_diff = max(abs(a - c) for a, c in zip(rc_echo, rc_sent))
            if max_diff <= fc["rc_echo_tol_pass"]:
                checks.append(_check("FC_10", "FlightController", "RC echo loopback", PASS, BLOCKER, f"max Δ={max_diff} us", f"<={fc['rc_echo_tol_pass']} us", "FC receives commanded RC channels accurately"))
            elif max_diff <= fc["rc_echo_tol_warn"]:
                checks.append(_check("FC_10", "FlightController", "RC echo loopback", WARN, BLOCKER, f"max Δ={max_diff} us", f"<={fc['rc_echo_tol_pass']} us", "Minor RC echo lag/offset"))
            else:
                checks.append(_check("FC_10", "FlightController", "RC echo loopback", FAIL, BLOCKER, f"max Δ={max_diff} us (echo={rc_echo[:4]}..aux4={rc_echo[7]})", f"<={fc['rc_echo_tol_warn']} us", "Echoed RC does not match commanded RC", "Check PlutoNode TCP link or channel mapping."))
        else:
            checks.append(_check("FC_10", "FlightController", "RC echo loopback", fc_missing_status, BLOCKER, "no RC echo/cmd", f"<={fc['rc_echo_tol_pass']} us", "Waiting for MSP_RC & /drone_command"))

        # --- Domain 4: External Vision Localization ---
        odom_age = (now - b.odom_ts[-1]) if b.odom_ts else float("inf")
        odom_hz = _rate_hz(b.odom_ts, now)
        if odom_age <= loc["odom_max_age_pass_s"] and odom_hz >= loc["odom_min_hz_pass"]:
            checks.append(_check("LOC_01", "Localization", "Odometry rate & freshness", PASS, BLOCKER, f"{odom_hz:.1f} Hz (age {odom_age:.2f}s)", f">={loc['odom_min_hz_pass']} Hz, age<={loc['odom_max_age_pass_s']}s", "ArUco tracking strong"))
        elif odom_age <= loc["odom_max_age_fail_s"] and odom_hz >= loc["odom_min_hz_warn"]:
            checks.append(_check("LOC_01", "Localization", "Odometry rate & freshness", WARN, BLOCKER, f"{odom_hz:.1f} Hz (age {odom_age:.2f}s)", f">={loc['odom_min_hz_pass']} Hz", "Odometry rate below optimal", "Check camera exposure/lighting."))
        else:
            val_txt = "no /odom" if not b.odom_ts else f"{odom_hz:.1f} Hz (age {odom_age:.2f}s)"
            checks.append(_check("LOC_01", "Localization", "Odometry rate & freshness", FAIL, BLOCKER, val_txt, f">={loc['odom_min_hz_warn']} Hz, age<={loc['odom_max_age_fail_s']}s", "Localization missing or stale", "Calibrate floor plane & confirm marker visibility."))

        odom_valid = False
        if b.last_odom is not None and odom_age <= loc["odom_max_age_fail_s"]:
            vals = b.last_odom["pos"] + b.last_odom["vel"]
            odom_valid = all(math.isfinite(x) for x in vals)
            if odom_valid:
                checks.append(_check("LOC_02", "Localization", "Finite pose & velocity", PASS, BLOCKER, "all finite", "finite", "Pose and velocity values valid"))
            else:
                checks.append(_check("LOC_02", "Localization", "Finite pose & velocity", FAIL, BLOCKER, "NaN/Inf detected", "finite", "Non-finite localization values"))
        else:
            checks.append(_check("LOC_02", "Localization", "Finite pose & velocity", FAIL, BLOCKER, "no data", "finite", "No fresh odometry"))

        if odom_valid:
            x, y, z = b.last_odom["pos"]
            vx, vy, vz = b.last_odom["vel"]
            if abs(z) <= loc["floor_z_pass_m"]:
                checks.append(_check("LOC_03", "Localization", "Floor height calibration", PASS, BLOCKER, f"z={z:+.3f} m", f"|z|<={loc['floor_z_pass_m']} m", "Drone resting on calibrated floor"))
            elif abs(z) <= loc["floor_z_warn_m"]:
                checks.append(_check("LOC_03", "Localization", "Floor height calibration", WARN, BLOCKER, f"z={z:+.3f} m", f"|z|<={loc['floor_z_pass_m']} m", "Floor height slightly offset", "Re-check floor plane points (P key)."))
            else:
                checks.append(_check("LOC_03", "Localization", "Floor height calibration", FAIL, BLOCKER, f"z={z:+.3f} m", f"|z|<={loc['floor_z_warn_m']} m", "Abnormal Z height on floor (uncalibrated/flipped)", "Recalibrate floor plane before arming."))

            speed = math.sqrt(vx * vx + vy * vy + vz * vz)
            recent_pos = [(px, py, pz) for t, px, py, pz in b.odom_positions if (now - t) <= 1.5]
            jitter = 0.0
            if len(recent_pos) >= 3:
                jitter = max(
                    statistics.stdev([p[0] for p in recent_pos]),
                    statistics.stdev([p[1] for p in recent_pos]),
                    statistics.stdev([p[2] for p in recent_pos]),
                )
            val_txt = f"v={speed:.3f} m/s, jitter={jitter * 100:.2f} cm"
            if speed <= loc["stationary_speed_pass_ms"] and jitter <= loc["pos_jitter_pass_m"]:
                checks.append(_check("LOC_04", "Localization", "Stationary & low jitter", PASS, BLOCKER, val_txt, f"v<={loc['stationary_speed_pass_ms']}, std<={loc['pos_jitter_pass_m']*100:.1f}cm", "Marker lock crisp and stationary"))
            elif speed <= loc["stationary_speed_warn_ms"] and jitter <= loc["pos_jitter_warn_m"]:
                checks.append(_check("LOC_04", "Localization", "Stationary & low jitter", WARN, BLOCKER, val_txt, f"std<={loc['pos_jitter_pass_m']*100:.1f}cm", "Noticeable ArUco pixel jitter", "Improve overhead lighting or focus."))
            else:
                checks.append(_check("LOC_04", "Localization", "Stationary & low jitter", FAIL, BLOCKER, val_txt, f"v<={loc['stationary_speed_warn_ms']}, std<={loc['pos_jitter_warn_m']*100:.1f}cm", "Drone moving or high pose jitter", "Wait until drone is still and marker is steady."))

            margin = min(
                x - arena["x_min"], arena["x_max"] - x,
                y - arena["y_min"], arena["y_max"] - y,
            )
            if margin >= arena["wall_margin_m"]:
                checks.append(_check("LOC_05", "Localization", "Inside operating arena", PASS, BLOCKER, f"({x:+.2f},{y:+.2f}) margin={margin:.2f}m", f"margin>={arena['wall_margin_m']}m", "Well inside operating geofence"))
            elif margin >= 0.0:
                checks.append(_check("LOC_05", "Localization", "Inside operating arena", WARN, BLOCKER, f"({x:+.2f},{y:+.2f}) margin={margin:.2f}m", f"margin>={arena['wall_margin_m']}m", "Close to arena boundary", "Move drone closer to arena center."))
            else:
                checks.append(_check("LOC_05", "Localization", "Inside operating arena", FAIL, BLOCKER, f"({x:+.2f},{y:+.2f})", "inside arena", "Drone outside configured geofence!", "Reposition drone or update arena bounds."))
        else:
            for cid, lbl in (("LOC_03", "Floor height calibration"), ("LOC_04", "Stationary & low jitter"), ("LOC_05", "Inside operating arena")):
                checks.append(_check(cid, "Localization", lbl, FAIL, BLOCKER, "no /odom", "valid odom", "Waiting for valid /odom"))

        if b.axis_bench_confirmed:
            checks.append(_check("LOC_06", "Localization", "Mag North / +X alignment", PASS, WARNING, "confirmed", "operator verified", "World +X <-> Magnetic North verified"))
        else:
            checks.append(_check("LOC_06", "Localization", "Mag North / +X alignment", WARN, WARNING, "unverified", "operator verified", "Axis alignment not yet confirmed this session", "Run prop-off Bench Axis Check and confirm."))

        # --- Domain 5: Controller & Safety State ---
        cmd_hz = _rate_hz(b.cmd_ts, now)
        if cmd_age <= ctl["cmd_max_age_s"] and cmd_hz >= ctl["cmd_min_hz_pass"]:
            checks.append(_check("CTL_01", "Controller", "Controller 50 Hz heartbeat", PASS, BLOCKER, f"{cmd_hz:.1f} Hz", f">={ctl['cmd_min_hz_pass']} Hz", "Controller loop running nominally"))
        elif cmd_age <= ctl["cmd_max_age_s"] * 2.0 and cmd_hz >= ctl["cmd_min_hz_warn"]:
            checks.append(_check("CTL_01", "Controller", "Controller 50 Hz heartbeat", WARN, BLOCKER, f"{cmd_hz:.1f} Hz", f">={ctl['cmd_min_hz_pass']} Hz", "Controller loop slightly slow"))
        else:
            val_txt = "no /drone_command" if not b.cmd_ts else f"{cmd_hz:.1f} Hz (age {cmd_age:.2f}s)"
            checks.append(_check("CTL_01", "Controller", "Controller 50 Hz heartbeat", FAIL, BLOCKER, val_txt, f">={ctl['cmd_min_hz_warn']} Hz", "Trajectory controller not publishing", f"Start pluto_trajectory_controller for drone {d}."))

        if b.last_cmd is not None and cmd_age <= ctl["cmd_max_age_s"] * 2.0:
            thr = int(b.last_cmd.get("rc_throttle", 0))
            aux4 = int(b.last_cmd.get("rc_aux4", 0))
            roll_c = int(b.last_cmd.get("rc_roll", 0))
            pitch_c = int(b.last_cmd.get("rc_pitch", 0))
            yaw_c = int(b.last_cmd.get("rc_yaw", 0))
            ntol = ctl["neutral_tol"]
            neutral_ok = (
                abs(roll_c - ctl["neutral_rc"]) <= ntol
                and abs(pitch_c - ctl["neutral_rc"]) <= ntol
                and abs(yaw_c - ctl["neutral_rc"]) <= ntol
            )
            armed_flag = bool(b.last_armed) if b.last_armed is not None else False
            if armed_flag:
                checks.append(_check("CTL_02", "Controller", "Safe disarmed idle", PASS, BLOCKER, f"thr={thr}, aux4={aux4}, armed={armed_flag}", "n/a while armed", "Controller ARMED (active flight)"))
            elif thr <= ctl["disarmed_throttle"] + 10 and aux4 <= ctl["disarmed_aux4_max"] and neutral_ok:
                checks.append(_check("CTL_02", "Controller", "Safe disarmed idle", PASS, BLOCKER, f"thr={thr}, aux4={aux4}, armed={armed_flag}", "thr=1000, aux4<1300, disarmed", "Controller safely disarmed and neutral"))
            else:
                checks.append(_check("CTL_02", "Controller", "Safe disarmed idle", FAIL, BLOCKER, f"thr={thr}, aux4={aux4}, armed={armed_flag}", "thr=1000, aux4<1300, disarmed", "Controller is armed or not outputting safe idle", "Disarm controller before pre-flight."))
        else:
            checks.append(_check("CTL_02", "Controller", "Safe disarmed idle", FAIL, BLOCKER, "no command", "safe idle", "No controller output observed"))

        # --- Domain 6 (Per-Drone): Planned Trajectory Validation ---
        path_age = (now - b.last_path_ts) if b.last_path is not None else float("inf")
        path_ok = b.last_path is not None and len(b.last_path) >= 2 and path_age <= trj["path_max_age_s"]
        if not self.cfg.get("require_trajectory_path", True) and not path_ok:
            for cid, lbl in (("TRJ_01", "Planned path available"), ("TRJ_02", "Start-position alignment"), ("TRJ_03", "Trajectory geofence"), ("TRJ_04", "Path continuity / smoothness")):
                checks.append(_check(cid, "Trajectory", lbl, SKIP, BLOCKER, "planner optional", "optional", "require_trajectory_path is false"))
        elif not path_ok:
            val_txt = "no /trajectory_path" if b.last_path is None else f"{len(b.last_path)} pts (age {path_age:.1f}s)"
            checks.append(_check("TRJ_01", "Trajectory", "Planned path available", FAIL, BLOCKER, val_txt, f">=2 pts, age<={trj['path_max_age_s']}s", f"No fresh /d{d}_trajectory_path", "Launch planner node (hover / move_x / circular_wave / swarm)."))
            for cid, lbl in (("TRJ_02", "Start-position alignment"), ("TRJ_03", "Trajectory geofence"), ("TRJ_04", "Path continuity / smoothness")):
                checks.append(_check(cid, "Trajectory", lbl, FAIL, BLOCKER, "no path", "valid path", "Waiting for planned trajectory"))
        else:
            pts = b.last_path
            finite_pts = all(all(math.isfinite(c) for c in p) for p in pts)
            if not finite_pts:
                checks.append(_check("TRJ_01", "Trajectory", "Planned path available", FAIL, BLOCKER, "NaN in path", "finite poses", "Planned path contains NaN/Inf"))
            else:
                checks.append(_check("TRJ_01", "Trajectory", "Planned path available", PASS, BLOCKER, f"{len(pts)} waypoints", ">=2 finite pts", "Planned trajectory received"))

                if odom_valid:
                    ox, oy, oz = b.last_odom["pos"]
                    px0, py0, pz0 = pts[0]
                    d_start = math.sqrt((px0 - ox)**2 + (py0 - oy)**2 + (pz0 - oz)**2)
                    if d_start <= trj["start_align_pass_m"]:
                        checks.append(_check("TRJ_02", "Trajectory", "Start-position alignment", PASS, BLOCKER, f"Δ={d_start:.3f} m", f"<={trj['start_align_pass_m']} m", "Path starts at current drone pose"))
                    elif d_start <= trj["start_align_warn_m"]:
                        checks.append(_check("TRJ_02", "Trajectory", "Start-position alignment", WARN, BLOCKER, f"Δ={d_start:.3f} m", f"<={trj['start_align_pass_m']} m", "Small offset between spawn and path start"))
                    else:
                        checks.append(_check("TRJ_02", "Trajectory", "Start-position alignment", FAIL, BLOCKER, f"Δ={d_start:.3f} m", f"<={trj['start_align_warn_m']} m", "Path start far from current drone position (takeoff jerk risk!)", "Restart planner after positioning drone."))
                else:
                    checks.append(_check("TRJ_02", "Trajectory", "Start-position alignment", FAIL, BLOCKER, "no /odom", f"<={trj['start_align_pass_m']} m", "Cannot check start alignment without /odom"))

                oob = []
                min_margin = float("inf")
                for idx, (px, py, pz) in enumerate(pts):
                    m_xy = min(px - arena["x_min"], arena["x_max"] - px, py - arena["y_min"], arena["y_max"] - py)
                    m_ceil = arena["z_max"] - pz
                    m_floor = pz - arena["z_min"]
                    # Floor takeoff starts near z=0; proximity margin warns on walls and ceiling
                    min_margin = min(min_margin, m_xy, m_ceil)
                    if m_xy < 0.0 or m_ceil < 0.0 or m_floor < 0.0:
                        oob.append((idx, px, py, pz))
                if oob:
                    idx0, bx, by, bz = oob[0]
                    checks.append(_check("TRJ_03", "Trajectory", "Trajectory geofence", FAIL, BLOCKER, f"{len(oob)} pts out (first #{idx0}: {bx:.2f},{by:.2f},{bz:.2f})", f"x∈[{arena['x_min']},{arena['x_max']}], z<={arena['z_max']}", "Planned trajectory exits arena bounds!", "Reduce trajectory radius/height or adjust center."))
                elif min_margin < 0.10:
                    checks.append(_check("TRJ_03", "Trajectory", "Trajectory geofence", WARN, BLOCKER, f"min margin={min_margin:.2f} m", ">=0.10 m margin", "Trajectory passes close to arena boundary"))
                else:
                    checks.append(_check("TRJ_03", "Trajectory", "Trajectory geofence", PASS, BLOCKER, f"min margin={min_margin:.2f} m", "inside bounds", "All waypoints safely inside geofence"))

                max_step = max(
                    math.sqrt((pts[i + 1][0] - pts[i][0])**2 + (pts[i + 1][1] - pts[i][1])**2 + (pts[i + 1][2] - pts[i][2])**2)
                    for i in range(len(pts) - 1)
                )
                if max_step <= trj["max_step_jump_m"]:
                    checks.append(_check("TRJ_04", "Trajectory", "Path continuity / smoothness", PASS, BLOCKER, f"max step={max_step:.3f} m", f"<={trj['max_step_jump_m']} m", "Planned trajectory is smooth and continuous"))
                else:
                    checks.append(_check("TRJ_04", "Trajectory", "Path continuity / smoothness", FAIL, BLOCKER, f"max step={max_step:.3f} m", f"<={trj['max_step_jump_m']} m", "Discontinuous jump detected in planned trajectory", "Inspect trajectory planner equation."))

        if bench_only:
            no_odom = not b.odom_ts
            no_cmd = not b.cmd_ts
            no_path = b.last_path is None
            for chk in checks:
                cid = chk["id"]
                if chk["status"] not in (FAIL, WARN):
                    continue
                reason = None
                if cid in ("LOC_01", "LOC_02", "LOC_03", "LOC_04", "LOC_05") and no_odom:
                    reason = "Camera optional in Bench Mode"
                elif cid in ("CTL_01", "CTL_02") and no_cmd:
                    reason = "Controller optional in Bench Mode"
                elif cid == "FC_10" and no_cmd:
                    reason = "No controller in Bench Mode"
                    if fcs_fresh and fcs.get("rc"):
                        chk["value"] = f"echo={[int(x) for x in fcs['rc'][:8]]}"
                elif cid.startswith("TRJ_") and no_path:
                    reason = "Planner optional in Bench Mode"
                if reason:
                    chk["status"] = SKIP
                    chk["message"] = reason
                    chk["hint"] = ""

        return checks

    # ------------------------------------------------------------------ swarm-level checks
    def _evaluate_swarm(self, now: float) -> tuple:
        """Return (swarm_checks_list, swarm_metrics_dict)."""
        checks = []
        metrics = {
            "min_init_separation_m": None,
            "min_traj_separation_m": None,
            "closest_pair_live": None,
            "closest_pair_traj": None,
        }
        bench_only = bool(self.cfg.get("bench_only_mode", False))
        pwr = self.cfg["power"]
        swm = self.cfg["swarm"]
        net = self.cfg["network"]
        loc = self.cfg["localization"]
        trj = self.cfg["trajectory"]

        # NET_03: Unique 96-bit STM32 UIDs
        uids = {}
        for d in self.drone_ids:
            fcs = self._buf(d).last_fc_status
            if fcs and fcs.get("uid"):
                uids[d] = fcs["uid"]
        if len(uids) == len(self.drone_ids) and len(uids) > 0:
            if len(set(uids.values())) == len(uids):
                checks.append(_check("NET_03", "Swarm", "Unique STM32 board UIDs", PASS, BLOCKER, f"{len(uids)}/{len(self.drone_ids)} unique", "all distinct", "Every drone has a distinct hardware UID"))
            else:
                checks.append(_check("NET_03", "Swarm", "Unique STM32 board UIDs", FAIL, BLOCKER, str(uids), "all distinct", "Duplicate STM32 UID detected (two drone_ids pointing to same IP!)", "Fix drone IP launch arguments."))
        else:
            st = SKIP if self.cfg.get("allow_missing_fc_status", False) else WARN
            checks.append(_check("NET_03", "Swarm", "Unique STM32 board UIDs", st, BLOCKER, f"{len(uids)}/{len(self.drone_ids)} received", "all distinct", "Waiting for MSP_UID from all drones"))

        # NET_04: Firmware build & PID parity across active drones
        builds = {}
        pids = {}
        for d in self.drone_ids:
            fcs = self._buf(d).last_fc_status
            if fcs:
                if fcs.get("build_date"):
                    builds[d] = f"{fcs.get('variant')}|{fcs.get('board_name')}|{fcs.get('build_date')} {fcs.get('build_time')}"
                if fcs.get("pid_hash"):
                    pids[d] = fcs["pid_hash"]
        if builds:
            same_build = len(set(builds.values())) == 1
            same_pid = (not pids) or (len(set(pids.values())) == 1)
            if same_build and same_pid:
                sample_b = next(iter(builds.values()))
                checks.append(_check("NET_04", "Swarm", "Firmware & PID parity", PASS, WARNING, sample_b, "identical across swarm", "All drones share identical MagisV2 build & PIDs"))
            else:
                checks.append(_check("NET_04", "Swarm", "Firmware & PID parity", WARN, WARNING, f"builds={len(set(builds.values()))}, pids={len(set(pids.values()))}", "identical", "Firmware or PID mismatch across drones", "Verify all drones have matching MagisV2 PID config."))
        else:
            checks.append(_check("NET_04", "Swarm", "Firmware & PID parity", SKIP, WARNING, "no build info", "identical", "Waiting for MSP_BUILD_INFO / MSP_PID"))

        if len(self.drone_ids) < 2:
            checks.append(_check("SWM_00", "Swarm", "Multi-drone swarm checks", SKIP, WARNING, f"1 drone (d{self.drone_ids[0]})", ">=2 drones", "Single-drone mode; pairwise checks skipped"))
            return checks, metrics

        # PWR_04: Battery parity across swarm
        vbats = {}
        for d in self.drone_ids:
            b = self._buf(d)
            if b.last_sensor and b.sensor_ts and (now - b.sensor_ts[-1]) <= net["sensor_max_age_fail_s"]:
                v = float(b.last_sensor.get("battery", 0.0))
                if v > 0.0:
                    vbats[d] = v
        if len(vbats) >= 2:
            spread = max(vbats.values()) - min(vbats.values())
            if spread <= pwr["swarm_voltage_spread_pass"]:
                checks.append(_check("PWR_04", "Swarm", "Swarm battery parity", PASS, WARNING, f"ΔV={spread:.3f} V", f"<={pwr['swarm_voltage_spread_pass']} V", "Battery levels well matched"))
            elif spread <= pwr["swarm_voltage_spread_warn"]:
                checks.append(_check("PWR_04", "Swarm", "Swarm battery parity", WARN, WARNING, f"ΔV={spread:.3f} V", f"<={pwr['swarm_voltage_spread_pass']} V", "Moderate battery imbalance across drones"))
            else:
                checks.append(_check("PWR_04", "Swarm", "Swarm battery parity", FAIL, WARNING, f"ΔV={spread:.3f} V", f"<={pwr['swarm_voltage_spread_warn']} V", "Large battery mismatch across swarm", "Charge/swap lowest battery drone."))

        # SWM_01: Live / initial pairwise separation
        live_pos = {}
        for d in self.drone_ids:
            b = self._buf(d)
            if b.last_odom and b.odom_ts and (now - b.odom_ts[-1]) <= loc["odom_max_age_fail_s"]:
                p = b.last_odom["pos"]
                if all(math.isfinite(x) for x in p):
                    live_pos[d] = p

        if len(live_pos) >= 2:
            min_d = float("inf")
            closest = None
            ids_live = sorted(live_pos.keys())
            for i in range(len(ids_live)):
                for j in range(i + 1, len(ids_live)):
                    di, dj = ids_live[i], ids_live[j]
                    pi, pj = live_pos[di], live_pos[dj]
                    dist = math.sqrt((pi[0] - pj[0])**2 + (pi[1] - pj[1])**2 + (pi[2] - pj[2])**2)
                    if dist < min_d:
                        min_d = dist
                        closest = (di, dj)
            metrics["min_init_separation_m"] = round(min_d, 4)
            metrics["closest_pair_live"] = list(closest)
            val_txt = f"{min_d:.3f} m (d{closest[0]}-d{closest[1]})"
            if min_d >= swm["init_sep_pass_m"]:
                checks.append(_check("SWM_01", "Swarm", "Initial inter-drone separation", PASS, BLOCKER, val_txt, f">={swm['init_sep_pass_m']} m", "Safe starting separation"))
            elif min_d >= swm["init_sep_warn_m"]:
                checks.append(_check("SWM_01", "Swarm", "Initial inter-drone separation", WARN, BLOCKER, val_txt, f">={swm['init_sep_pass_m']} m", "Tight starting spacing", "Increase ground spacing before takeoff."))
            else:
                checks.append(_check("SWM_01", "Swarm", "Initial inter-drone separation", FAIL, BLOCKER, val_txt, f">={swm['init_sep_warn_m']} m", "Drones placed too close together!", f"Separate d{closest[0]} and d{closest[1]} to >= {swm['init_sep_pass_m']} m."))
        else:
            checks.append(_check("SWM_01", "Swarm", "Initial inter-drone separation", FAIL, BLOCKER, f"{len(live_pos)}/{len(self.drone_ids)} tracked", f">={swm['init_sep_pass_m']} m", "Insufficient live odom for pairwise check"))

        # SWM_02 & SWM_03: Synchronized trajectory collision & downwash cylinder check
        paths = {}
        for d in self.drone_ids:
            b = self._buf(d)
            if b.last_path and len(b.last_path) >= 2 and (now - b.last_path_ts) <= trj["path_max_age_s"]:
                paths[d] = b.last_path

        if len(paths) >= 2:
            min_tsep = float("inf")
            closest_t = None
            downwash_hits = []
            ids_p = sorted(paths.keys())
            for i in range(len(ids_p)):
                for j in range(i + 1, len(ids_p)):
                    di, dj = ids_p[i], ids_p[j]
                    pi_list, pj_list = paths[di], paths[dj]
                    n_steps = max(len(pi_list), len(pj_list))
                    for k in range(n_steps):
                        # Index proportionally so paths with slightly different sample counts still align
                        idx_i = min(int(round(k * (len(pi_list) - 1) / max(n_steps - 1, 1))), len(pi_list) - 1)
                        idx_j = min(int(round(k * (len(pj_list) - 1) / max(n_steps - 1, 1))), len(pj_list) - 1)
                        a, c = pi_list[idx_i], pj_list[idx_j]
                        dxy = math.hypot(a[0] - c[0], a[1] - c[1])
                        dz = abs(a[2] - c[2])
                        d3 = math.hypot(dxy, dz)
                        if d3 < min_tsep:
                            min_tsep = d3
                            closest_t = (di, dj, k)
                        if dz > swm["downwash_dz_m"] and dxy < swm["downwash_xy_warn_m"]:
                            downwash_hits.append((di, dj, k, round(dxy, 3), round(dz, 3)))

            metrics["min_traj_separation_m"] = round(min_tsep, 4)
            metrics["closest_pair_traj"] = [closest_t[0], closest_t[1]]
            val_txt = f"{min_tsep:.3f} m (d{closest_t[0]}-d{closest_t[1]} @ step {closest_t[2]})"
            if min_tsep >= swm["traj_sep_pass_m"]:
                checks.append(_check("SWM_02", "Swarm", "Planned trajectory separation", PASS, BLOCKER, val_txt, f">={swm['traj_sep_pass_m']} m", "No trajectory collisions predicted"))
            elif min_tsep >= swm["traj_sep_warn_m"]:
                checks.append(_check("SWM_02", "Swarm", "Planned trajectory separation", WARN, BLOCKER, val_txt, f">={swm['traj_sep_pass_m']} m", "Close approach along planned paths"))
            else:
                checks.append(_check("SWM_02", "Swarm", "Planned trajectory separation", FAIL, BLOCKER, val_txt, f">={swm['traj_sep_warn_m']} m", "COLLISION PREDICTED along planned trajectories!", "Increase formation spacing or phase separation."))

            if not downwash_hits:
                checks.append(_check("SWM_03", "Swarm", "Downwash vertical cylinder", PASS, WARNING, "0 overlaps", f"XY>={swm['downwash_xy_warn_m']}m if |dZ|>{swm['downwash_dz_m']}m", "No drone flies under another's downwash"))
            else:
                di, dj, k, dxy, dz = downwash_hits[0]
                checks.append(_check("SWM_03", "Swarm", "Downwash vertical cylinder", WARN, WARNING, f"{len(downwash_hits)} pts (d{di}-d{dj} xy={dxy}m dz={dz}m)", f"XY>={swm['downwash_xy_warn_m']}m", "Planned paths stack vertically (downwash risk)"))
        elif self.cfg.get("require_trajectory_path", True):
            checks.append(_check("SWM_02", "Swarm", "Planned trajectory separation", FAIL, BLOCKER, f"{len(paths)}/{len(self.drone_ids)} paths", f">={swm['traj_sep_pass_m']} m", "Missing planned paths for collision check"))
            checks.append(_check("SWM_03", "Swarm", "Downwash vertical cylinder", SKIP, WARNING, "no paths", "no overlap", "Waiting for planned paths"))

        if bench_only:
            for chk in checks:
                if chk["status"] not in (FAIL, WARN):
                    continue
                if chk["id"] == "SWM_01" and len(live_pos) < 2:
                    chk["status"] = SKIP
                    chk["message"] = "Camera optional in Bench Mode"
                    chk["hint"] = ""
                elif chk["id"] in ("SWM_02", "SWM_03") and len(paths) < 2:
                    chk["status"] = SKIP
                    chk["message"] = "Planner optional in Bench Mode"
                    chk["hint"] = ""

        return checks, metrics

    # ------------------------------------------------------------------ full report
    def evaluate(self, now: float = None, log_report: bool = False) -> dict:
        t = now if now is not None else time.time()
        strict = bool(self.cfg.get("strict_mode", False))

        per_drone = {}
        blocker_fails = []
        warnings = []
        counts = {PASS: 0, WARN: 0, FAIL: 0, SKIP: 0}

        for d in self.drone_ids:
            d_checks = self._evaluate_drone(d, t)
            d_counts = {PASS: 0, WARN: 0, FAIL: 0, SKIP: 0}
            d_go = True
            for chk in d_checks:
                st = chk["status"]
                d_counts[st] += 1
                counts[st] += 1
                if st == FAIL and (chk["severity"] == BLOCKER or strict):
                    d_go = False
                    blocker_fails.append(f"d{d}:{chk['id']} ({chk['message']})")
                elif st == WARN:
                    warnings.append(f"d{d}:{chk['id']} ({chk['message']})")
                    if strict:
                        d_go = False
                        blocker_fails.append(f"d{d}:{chk['id']} [strict WARN] ({chk['message']})")
            per_drone[str(d)] = {
                "drone_id": d,
                "ready": d_go,
                "counts": d_counts,
                "checks": d_checks,
            }

        swarm_checks, swarm_metrics = self._evaluate_swarm(t)
        swarm_go = True
        for chk in swarm_checks:
            st = chk["status"]
            counts[st] += 1
            if st == FAIL and (chk["severity"] == BLOCKER or strict):
                swarm_go = False
                blocker_fails.append(f"swarm:{chk['id']} ({chk['message']})")
            elif st == WARN:
                warnings.append(f"swarm:{chk['id']} ({chk['message']})")
                if strict:
                    swarm_go = False
                    blocker_fails.append(f"swarm:{chk['id']} [strict WARN] ({chk['message']})")

        overall_go = swarm_go and all(v["ready"] for v in per_drone.values())
        report = sanitize_json({
            "op": "preflight_report",
            "timestamp": t,
            "overall": "GO" if overall_go else "NO_GO",
            "strict_mode": strict,
            "bench_only_mode": bool(self.cfg.get("bench_only_mode", False)),
            "drone_ids": list(self.drone_ids),
            "counts": counts,
            "blocker_reasons": blocker_fails,
            "warning_reasons": warnings,
            "arena": self.cfg["arena"],
            "swarm_metrics": swarm_metrics,
            "swarm_checks": swarm_checks,
            "drones": per_drone,
        })
        self.last_report = report
        if log_report and self.logger:
            self.logger.write("preflight_report", {
                "overall": report["overall"],
                "counts": report["counts"],
                "blocker_reasons": report["blocker_reasons"],
                "warning_reasons": report["warning_reasons"],
                "swarm_metrics": report["swarm_metrics"],
            })
        return report

    def build_telemetry_snapshot(self, now: float = None) -> dict:
        """Compact, throttled state snapshot for live GUI visualization (no 36-float covariance bloat)."""
        t = now if now is not None else time.time()
        drones_out = {}
        live_pos = {}
        for d in self.drone_ids:
            b = self._buf(d)
            odom = b.last_odom if (b.last_odom and b.odom_ts and (t - b.odom_ts[-1]) <= 1.0) else None
            sp = b.last_setpoint if (b.last_setpoint and (t - b.last_setpoint_ts) <= 1.5) else None
            err_m = None
            if odom and sp and all(math.isfinite(x) for x in odom["pos"] + sp["pos"]):
                err_m = round(math.sqrt(sum((odom["pos"][i] - sp["pos"][i])**2 for i in range(3))), 4)
            if odom and all(math.isfinite(x) for x in odom["pos"]):
                live_pos[d] = odom["pos"]

            bench_delta = None
            if odom and b.bench_origin and all(math.isfinite(x) for x in odom["pos"]):
                bench_delta = [round(odom["pos"][i] - b.bench_origin[i], 3) for i in range(3)]

            fcs = b.last_fc_status or {}
            sens = b.last_sensor or {}
            drones_out[str(d)] = {
                "drone_id": d,
                "armed": bool(b.last_armed) if b.last_armed is not None else False,
                "pos": odom["pos"] if odom else None,
                "vel": odom["vel"] if odom else None,
                "setpoint": sp["pos"] if sp else None,
                "tracking_error_m": err_m,
                "yaw_deg": sens.get("yaw"),
                "roll_deg": sens.get("roll"),
                "pitch_deg": sens.get("pitch"),
                "battery_v": sens.get("battery") if sens.get("battery") is not None else fcs.get("battery_v"),
                "battery_soc_pct": fcs.get("battery_soc_pct"),
                "mah_remaining": fcs.get("mah_remaining"),
                "active_modes": fcs.get("active_modes"),
                "uid": fcs.get("uid"),
                "i2c_errors": fcs.get("i2c_errors"),
                "planned_path": b.last_path if (b.last_path and (t - b.last_path_ts) <= 5.0) else None,
                "bench_delta_m": bench_delta,
                "ip_address": fcs.get("ip_address"),
                "variant": fcs.get("variant"),
                "board_name": fcs.get("board_name"),
                "build_date": fcs.get("build_date"),
                "current_ma": fcs.get("current_ma"),
                "mah_drawn": fcs.get("mah_drawn"),
                "battery_warning": fcs.get("battery_warning"),
                "alt_m": sens.get("alt"),
                "vario_cms": fcs.get("vario_cms"),
                "cycle_time_us": fcs.get("cycle_time_us"),
                "acc": [sens.get("acc_x"), sens.get("acc_y"), sens.get("acc_z")] if sens else None,
                "gyro": [sens.get("gyro_x"), sens.get("gyro_y"), sens.get("gyro_z")] if sens else None,
                "mag": [sens.get("mag_x"), sens.get("mag_y"), sens.get("mag_z")] if sens else None,
                "motors": fcs.get("motors"),
                "rc_echo": fcs.get("rc"),
                "rc_cmd": [
                    b.last_cmd.get(k) for k in (
                        "rc_roll", "rc_pitch", "rc_yaw", "rc_throttle",
                        "rc_aux1", "rc_aux2", "rc_aux3", "rc_aux4")
                ] if b.last_cmd else None,
                "trim": [fcs.get("trim_pitch"), fcs.get("trim_roll")] if fcs.get("trim_pitch") is not None else None,
                "rates": {
                    "sensor_hz": round(_rate_hz(b.sensor_ts, t), 1),
                    "odom_hz": round(_rate_hz(b.odom_ts, t), 1),
                    "cmd_hz": round(_rate_hz(b.cmd_ts, t), 1),
                },
            }

        pairs = []
        ids_live = sorted(live_pos.keys())
        for i in range(len(ids_live)):
            for j in range(i + 1, len(ids_live)):
                di, dj = ids_live[i], ids_live[j]
                pi, pj = live_pos[di], live_pos[dj]
                dist = math.sqrt(sum((pi[k] - pj[k])**2 for k in range(3)))
                pairs.append({
                    "a": di,
                    "b": dj,
                    "dist_m": round(dist, 3),
                    "warning": dist < self.cfg["swarm"]["traj_sep_pass_m"],
                })

        return sanitize_json({
            "op": "telemetry_snapshot",
            "timestamp": t,
            "arena": self.cfg["arena"],
            "min_sep_m": self.cfg["swarm"]["traj_sep_pass_m"],
            "drones": drones_out,
            "pairs": pairs,
        })
