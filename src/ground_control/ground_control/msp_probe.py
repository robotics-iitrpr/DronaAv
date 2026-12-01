#!/usr/bin/env python3
"""Read-only MagisV2 MSP capability probe and stationary baseline recorder.

Connects to a Pluto drone over TCP (default 192.168.4.1:23), sends ONLY
read-only MSP GET queries (never arms, never spins motors, never writes
EEPROM), discovers which MSP commands stock MagisV2 firmware responds to,
and records stationary baseline telemetry statistics to calibrate Pre-Flight
Validation thresholds from real Pluto 1.2 hardware data.

Usage:
    python3 msp_probe.py --ip 192.168.4.1 --label drone1 --duration 15
    python3 msp_probe.py --ip 192.168.1.101 --label drone1 --duration 15
"""

import argparse
import datetime
import json
import math
import os
import socket
import statistics
import struct
import sys
import time


DEFAULT_IP = "192.168.4.1"
DEFAULT_PORT = 23

# Read-only MSP v1 GET commands (empty payload only — 100% safe, no writes)
READONLY_MSP_COMMANDS = [
    (1, "MSP_API_VERSION"),
    (2, "MSP_FC_VARIANT"),
    (3, "MSP_FC_VERSION"),
    (4, "MSP_BOARD_INFO"),
    (5, "MSP_BUILD_INFO"),
    (10, "MSP_NAME"),
    (32, "MSP_BATTERY_CONFIG"),
    (34, "MSP_MODE_RANGES"),
    (36, "MSP_FEATURE"),
    (38, "MSP_BOARD_ALIGNMENT"),
    (100, "MSP_IDENT"),
    (101, "MSP_STATUS"),
    (102, "MSP_RAW_IMU"),
    (103, "MSP_SERVO"),
    (104, "MSP_MOTOR"),
    (105, "MSP_RC"),
    (106, "MSP_RAW_GPS"),
    (108, "MSP_ATTITUDE"),
    (109, "MSP_ALTITUDE"),
    (110, "MSP_ANALOG"),
    (111, "MSP_RC_TUNING"),
    (112, "MSP_PID"),
    (113, "MSP_BOX"),
    (114, "MSP_MISC"),
    (115, "MSP_MOTOR_PINS"),
    (116, "MSP_BOXNAMES"),
    (117, "MSP_PIDNAMES"),
    (119, "MSP_BOXIDS"),
    (130, "MSP_BATTERY_STATE"),
    (150, "MSP_STATUS_EX"),
    (160, "MSP_UID"),
    (240, "MSP_ACC_TRIM"),
    (254, "MSP_DEBUG"),
]

# Dynamic telemetry commands polled during stationary baseline recording
BASELINE_POLL_COMMANDS = [
    101,  # MSP_STATUS
    102,  # MSP_RAW_IMU
    104,  # MSP_MOTOR
    105,  # MSP_RC
    108,  # MSP_ATTITUDE
    109,  # MSP_ALTITUDE
    110,  # MSP_ANALOG
]


def build_msp_request(cmd_id: int, payload: bytes = b"") -> bytes:
    """Construct an MSP v1 request packet: $M< <len> <cmd> [payload] <xor>."""
    size = len(payload) & 0xFF
    cmd = cmd_id & 0xFF
    checksum = size ^ cmd
    for b in payload:
        checksum ^= b
    return b"$M<" + bytes([size, cmd]) + payload + bytes([checksum & 0xFF])


class MSPClient:
    """Minimal blocking MSP v1 client over TCP with clean frame parsing."""

    def __init__(self, ip: str, port: int = DEFAULT_PORT, connect_timeout: float = 5.0):
        self.ip = ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(connect_timeout)
        self.sock.connect((ip, port))
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._rx_buf = bytearray()

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    def drain(self, duration: float = 0.15):
        """Discard any pending unread bytes from the socket."""
        end = time.monotonic() + duration
        self.sock.settimeout(0.03)
        while time.monotonic() < end:
            try:
                chunk = self.sock.recv(1024)
                if not chunk:
                    break
            except socket.timeout:
                break
        self._rx_buf.clear()

    def _read_byte(self, deadline: float):
        while not self._rx_buf:
            rem = deadline - time.monotonic()
            if rem <= 0:
                return None
            self.sock.settimeout(min(rem, 0.1))
            try:
                chunk = self.sock.recv(1024)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("Drone closed the TCP connection")
            self._rx_buf.extend(chunk)
        return self._rx_buf.pop(0)

    def read_frame(self, timeout: float = 0.35):
        """Read one MSP response frame.

        Returns (status, cmd_id, payload_bytes) where status is 'OK' ($M>),
        'ERR' ($M!), or 'TIMEOUT'.
        """
        deadline = time.monotonic() + timeout
        state = 0
        is_err = False
        data_size = 0
        cmd = 0
        checksum = 0
        payload = bytearray()

        while True:
            b = self._read_byte(deadline)
            if b is None:
                return ("TIMEOUT", None, b"")

            if state == 0:
                state = 1 if b == ord("$") else 0
            elif state == 1:
                state = 2 if b == ord("M") else (1 if b == ord("$") else 0)
            elif state == 2:
                if b == ord(">"):
                    is_err = False
                    state = 3
                elif b == ord("!"):
                    is_err = True
                    state = 3
                else:
                    state = 0
            elif state == 3:
                data_size = b
                checksum = b
                payload.clear()
                state = 4
            elif state == 4:
                cmd = b
                checksum ^= b
                state = 5
            elif state == 5:
                if len(payload) < data_size:
                    payload.append(b)
                    checksum ^= b
                else:
                    if (checksum & 0xFF) == b:
                        return ("ERR" if is_err else "OK", cmd, bytes(payload))
                    state = 0

    def query(self, cmd_id: int, timeout: float = 0.35):
        """Send one read-only MSP request and wait for its matching response."""
        t0 = time.perf_counter()
        self.sock.sendall(build_msp_request(cmd_id))
        deadline = time.monotonic() + timeout
        while True:
            rem = deadline - time.monotonic()
            if rem <= 0:
                return ("TIMEOUT", b"", None)
            status, rx_cmd, payload = self.read_frame(timeout=rem)
            if status == "TIMEOUT":
                return ("TIMEOUT", b"", None)
            if rx_cmd == cmd_id:
                rtt_ms = (time.perf_counter() - t0) * 1000.0
                return (status, payload, rtt_ms)


def decode_payload(cmd_id: int, payload: bytes) -> dict:
    """Decode known MSP payloads cleanly without crashing on unexpected sizes."""
    n = len(payload)
    out = {"len": n, "hex": payload.hex()}

    try:
        if cmd_id == 1 and n >= 3:  # MSP_API_VERSION
            out["msp_protocol_version"] = payload[0]
            out["api_version"] = f"{payload[1]}.{payload[2]}"
        elif cmd_id == 2 and n >= 4:  # MSP_FC_VARIANT (MagisV2 sends 8 bytes: "MAGIS V2")
            out["variant"] = payload.decode("ascii", errors="replace").strip("\x00")
        elif cmd_id == 3 and n >= 3:  # MSP_FC_VERSION
            out["version"] = f"{payload[0]}.{payload[1]}.{payload[2]}"
        elif cmd_id == 4 and n >= 4:  # MSP_BOARD_INFO (Primus V5: u16 name_len + ASCII name)
            name_len = struct.unpack_from("<H", payload, 0)[0]
            if 2 + name_len <= n and name_len > 0:
                out["board_name"] = payload[2:2 + name_len].decode("ascii", errors="replace").strip("\x00")
            else:
                out["board_name"] = payload.decode("ascii", errors="replace").strip("\x00")
        elif cmd_id == 5 and n >= 19:  # MSP_BUILD_INFO
            out["build_date"] = payload[:11].decode("ascii", errors="replace").strip("\x00 ")
            out["build_time"] = payload[11:19].decode("ascii", errors="replace").strip("\x00 ")
            if n > 19:
                out["version_info"] = payload[19:].decode("ascii", errors="replace").strip("\x00 ")
        elif cmd_id == 10:  # MSP_NAME
            out["name"] = payload.decode("ascii", errors="replace").strip("\x00")
        elif cmd_id == 34 and n >= 4:  # MSP_MODE_RANGES
            ranges = []
            for off in range(0, n - 3, 4):
                box_id, aux_ch, start_step, end_step = struct.unpack_from("<BBBB", payload, off)
                start_us = 900 + start_step * 25
                end_us = 900 + end_step * 25
                if start_step != end_step:
                    ranges.append({
                        "box_id": box_id,
                        "aux_channel": aux_ch + 1,
                        "start_us": start_us,
                        "end_us": end_us,
                    })
            out["active_mode_ranges"] = ranges
        elif cmd_id == 36 and n >= 4:  # MSP_FEATURE
            out["feature_mask"] = f"0x{struct.unpack_from('<I', payload, 0)[0]:08x}"
        elif cmd_id in (101, 150) and n >= 11:  # MSP_STATUS / MSP_STATUS_EX
            cycle_us, i2c_err, sensors, flags, profile = struct.unpack_from("<HHHIB", payload, 0)
            out["cycle_time_us"] = cycle_us
            out["i2c_errors"] = i2c_err
            out["sensor_mask"] = sensors
            out["sensors"] = {
                "ACC": bool(sensors & (1 << 0)),
                "BARO": bool(sensors & (1 << 1)),
                "MAG": bool(sensors & (1 << 2)),
                "GPS": bool(sensors & (1 << 3)),
                "SONAR": bool(sensors & (1 << 4)),
            }
            out["flight_mode_flags"] = flags
            out["flight_mode_flags_hex"] = f"0x{flags:08x}"
            out["profile"] = profile
            if cmd_id == 150 and n >= 13:
                out["cpu_load_pct"] = struct.unpack_from("<H", payload, 11)[0]
        elif cmd_id == 102 and n >= 18:  # MSP_RAW_IMU
            vals = struct.unpack_from("<9h", payload, 0)
            out["acc"] = list(vals[0:3])
            out["gyro"] = list(vals[3:6])
            out["mag"] = list(vals[6:9])
            out["acc_norm"] = round(math.sqrt(sum(v * v for v in vals[0:3])), 2)
            out["mag_norm"] = round(math.sqrt(sum(v * v for v in vals[6:9])), 2)
        elif cmd_id == 104 and n >= 8:  # MSP_MOTOR
            count = n // 2
            out["motors"] = list(struct.unpack_from(f"<{count}H", payload, 0))
        elif cmd_id == 105 and n >= 16:  # MSP_RC
            count = n // 2
            vals = list(struct.unpack_from(f"<{count}H", payload, 0))
            out["rc"] = vals
            out["channels"] = {
                "roll": vals[0],
                "pitch": vals[1],
                "yaw": vals[2],
                "throttle": vals[3],
                "aux1": vals[4],
                "aux2": vals[5],
                "aux3": vals[6],
                "aux4": vals[7],
            }
        elif cmd_id == 108 and n >= 6:  # MSP_ATTITUDE
            r, p, y = struct.unpack_from("<hhH", payload, 0)
            out["roll_deg"] = r / 10.0
            out["pitch_deg"] = p / 10.0
            out["yaw_deg"] = y
        elif cmd_id == 109 and n >= 6:  # MSP_ALTITUDE
            alt_cm, vario = struct.unpack_from("<ih", payload, 0)
            out["alt_m"] = alt_cm / 100.0
            out["vario_cms"] = vario
        elif cmd_id == 110:  # MSP_ANALOG (MagisV2 BMS = 10 bytes; standard Cleanflight = 7 bytes)
            if n == 10:
                mv, curr, mah_drawn, mah_rem, soc, warn = struct.unpack_from("<HHHHBB", payload, 0)
                out["format"] = "magis_v2_bms_10B"
                out["battery_v"] = mv / 1000.0
                out["current_raw"] = curr
                out["mah_drawn"] = mah_drawn
                out["mah_remaining"] = mah_rem
                out["battery_soc_pct"] = soc
                out["battery_warning"] = warn
            elif n == 7:
                vbat_01v, mah_sum, rssi, amps = struct.unpack_from("<BHHh", payload, 0)
                out["format"] = "cleanflight_7B"
                out["battery_v"] = vbat_01v / 10.0
                out["mah_drawn"] = mah_sum
                out["rssi"] = rssi
                out["current_raw"] = amps
            else:
                out["format"] = f"unknown_{n}B"
        elif cmd_id == 112 and n >= 3:  # MSP_PID
            out["pid_bytes"] = list(payload)
        elif cmd_id in (116, 117):  # MSP_BOXNAMES / MSP_PIDNAMES
            text = payload.decode("ascii", errors="replace")
            out["names"] = [item for item in text.split(";") if item]
        elif cmd_id == 119:  # MSP_BOXIDS
            out["box_ids"] = list(payload)
        elif cmd_id == 160 and n >= 12:  # MSP_UID
            u0, u1, u2 = struct.unpack_from("<III", payload, 0)
            out["uid"] = f"{u0:08x}-{u1:08x}-{u2:08x}"
        elif cmd_id == 240 and n >= 4:  # MSP_ACC_TRIM
            trim_pitch, trim_roll = struct.unpack_from("<hh", payload, 0)
            out["trim_pitch"] = trim_pitch
            out["trim_roll"] = trim_roll
        elif cmd_id == 254 and n >= 8:  # MSP_DEBUG
            out["debug"] = list(struct.unpack_from("<4h", payload, 0))
    except struct.error as exc:
        out["decode_error"] = str(exc)

    return out


def summarize_series(values):
    """Return min, max, mean, stdev for a list of numbers."""
    if not values:
        return None
    return {
        "n": len(values),
        "min": round(min(values), 4),
        "max": round(max(values), 4),
        "mean": round(statistics.mean(values), 4),
        "stdev": round(statistics.stdev(values), 4) if len(values) >= 2 else 0.0,
    }


def run_probe_and_baseline(ip: str, port: int, label: str, duration: float, out_dir: str):
    print(f"\n=== MagisV2 Read-Only MSP Probe & Baseline Recorder ===")
    print(f"Target : {ip}:{port} (label={label})")
    print("Safety : Read-only MSP GET packets ONLY. Keep drone flat and stationary on floor.\n")

    client = MSPClient(ip, port)
    try:
        client.drain()

        # ------------------------------------------------------------------
        # 1. Capability Probe
        # ------------------------------------------------------------------
        print("--- [1/2] Probing Read-Only MSP Commands ---")
        probe_results = {}
        supported_ids = set()

        for cmd_id, name in READONLY_MSP_COMMANDS:
            status, payload, rtt_ms = client.query(cmd_id, timeout=0.50)
            entry = {
                "cmd_id": cmd_id,
                "name": name,
                "status": status,
                "rtt_ms": round(rtt_ms, 2) if rtt_ms is not None else None,
            }
            if status == "OK":
                supported_ids.add(cmd_id)
                decoded = decode_payload(cmd_id, payload)
                entry["decoded"] = decoded
                preview = {k: v for k, v in decoded.items() if k not in ("hex", "len")}
                print(f"  [OK     ] {cmd_id:3d} {name:<22s} ({len(payload):2d} B, {rtt_ms:5.1f} ms) -> {preview}")
            elif status == "ERR":
                print(f"  [UNSUP  ] {cmd_id:3d} {name:<22s} ($M! error frame)")
            else:
                print(f"  [TIMEOUT] {cmd_id:3d} {name:<22s}")
            probe_results[name] = entry

        # Decode active flight modes cleanly if both MSP_BOXNAMES and MSP_STATUS responded
        active_modes = []
        if "MSP_BOXNAMES" in probe_results and probe_results["MSP_BOXNAMES"]["status"] == "OK":
            box_names = probe_results["MSP_BOXNAMES"]["decoded"].get("names", [])
            if "MSP_STATUS" in probe_results and probe_results["MSP_STATUS"]["status"] == "OK":
                flags = probe_results["MSP_STATUS"]["decoded"].get("flight_mode_flags", 0)
                active_modes = [
                    box_names[i] for i in range(len(box_names)) if (flags & (1 << i))
                ]
                print(f"\n  >> Decoded Active Flight Modes right now: {active_modes}")

        # ------------------------------------------------------------------
        # 2. Stationary Baseline Recording
        # ------------------------------------------------------------------
        poll_ids = [cid for cid in BASELINE_POLL_COMMANDS if cid in supported_ids]
        print(f"\n--- [2/2] Recording Stationary Baseline for {duration:.1f} s ---")
        print(f"Polling supported telemetry IDs: {poll_ids}")
        print("Do not touch or move the drone while sampling...")

        series = {
            "rtt_ms": [],
            "cycle_time_us": [],
            "i2c_errors": [],
            "roll_deg": [],
            "pitch_deg": [],
            "yaw_deg": [],
            "acc_x": [],
            "acc_y": [],
            "acc_z": [],
            "acc_norm": [],
            "gyro_x": [],
            "gyro_y": [],
            "gyro_z": [],
            "mag_x": [],
            "mag_y": [],
            "mag_z": [],
            "mag_norm": [],
            "alt_m": [],
            "vario_cms": [],
            "battery_v": [],
            "current_raw": [],
            "mah_drawn": [],
            "mah_remaining": [],
            "battery_soc_pct": [],
            "battery_warning": [],
        }
        motor_samples = []
        rc_samples = []
        raw_samples = []

        t_start = time.monotonic()
        cycles = 0
        timeouts = 0

        while (time.monotonic() - t_start) < duration:
            cycle_rec = {"t_s": round(time.monotonic() - t_start, 3)}
            for cid in poll_ids:
                status, payload, rtt_ms = client.query(cid, timeout=0.50)
                if status != "OK":
                    timeouts += 1
                    continue
                series["rtt_ms"].append(rtt_ms)
                d = decode_payload(cid, payload)
                cycle_rec[str(cid)] = d

                if cid == 101:
                    if "cycle_time_us" in d:
                        series["cycle_time_us"].append(d["cycle_time_us"])
                        series["i2c_errors"].append(d["i2c_errors"])
                elif cid == 102 and "acc" in d:
                    series["acc_x"].append(d["acc"][0])
                    series["acc_y"].append(d["acc"][1])
                    series["acc_z"].append(d["acc"][2])
                    series["acc_norm"].append(d["acc_norm"])
                    series["gyro_x"].append(d["gyro"][0])
                    series["gyro_y"].append(d["gyro"][1])
                    series["gyro_z"].append(d["gyro"][2])
                    series["mag_x"].append(d["mag"][0])
                    series["mag_y"].append(d["mag"][1])
                    series["mag_z"].append(d["mag"][2])
                    series["mag_norm"].append(d["mag_norm"])
                elif cid == 104 and "motors" in d:
                    motor_samples.append(d["motors"][:4])
                elif cid == 105 and "rc" in d:
                    rc_samples.append(d["rc"][:8])
                elif cid == 108 and "roll_deg" in d:
                    series["roll_deg"].append(d["roll_deg"])
                    series["pitch_deg"].append(d["pitch_deg"])
                    series["yaw_deg"].append(d["yaw_deg"])
                elif cid == 109 and "alt_m" in d:
                    series["alt_m"].append(d["alt_m"])
                    series["vario_cms"].append(d["vario_cms"])
                elif cid == 110 and "battery_v" in d:
                    series["battery_v"].append(d["battery_v"])
                    for k in ("current_raw", "mah_drawn", "mah_remaining", "battery_soc_pct", "battery_warning"):
                        if k in d:
                            series[k].append(d[k])
            raw_samples.append(cycle_rec)
            cycles += 1
            time.sleep(0.02)

        elapsed = time.monotonic() - t_start
        summary = {k: summarize_series(v) for k, v in series.items() if v}

        print(f"\n=== Baseline Summary ({cycles} cycles in {elapsed:.1f} s, {timeouts} timeouts) ===")
        for key, stats in summary.items():
            print(
                f"  {key:<18s}: min={stats['min']:9.3f}  max={stats['max']:9.3f}  "
                f"mean={stats['mean']:9.3f}  std={stats['stdev']:8.3f}"
            )
        if motor_samples:
            print(f"  motors (last)     : {motor_samples[-1]}")
        if rc_samples:
            print(f"  rc     (last)     : {rc_samples[-1]}")

        os.makedirs(out_dir, exist_ok=True)
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_ip = ip.replace(".", "_")
        out_path = os.path.join(out_dir, f"baseline_{label}_{safe_ip}_{ts}.json")
        report = {
            "meta": {
                "label": label,
                "ip": ip,
                "port": port,
                "timestamp": datetime.datetime.now().isoformat(),
                "duration_s": round(elapsed, 2),
                "cycles": cycles,
                "timeouts": timeouts,
                "active_modes": active_modes,
            },
            "probe": probe_results,
            "summary": summary,
            "last_motors": motor_samples[-1] if motor_samples else None,
            "last_rc": rc_samples[-1] if rc_samples else None,
            "samples": raw_samples,
        }
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)

        print(f"\nSaved full raw report to: {out_path}")
        return out_path
    finally:
        client.close()


def main():
    parser = argparse.ArgumentParser(
        description="Read-only MagisV2 MSP probe and stationary baseline recorder for Pluto drones."
    )
    parser.add_argument("--ip", default=DEFAULT_IP, help=f"Drone IP address (default: {DEFAULT_IP})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"TCP port (default: {DEFAULT_PORT})")
    parser.add_argument("--label", default="drone1", help="Label for this drone (e.g. drone1..drone4)")
    parser.add_argument("--duration", type=float, default=15.0, help="Baseline recording duration in seconds")
    parser.add_argument(
        "--out-dir",
        default=os.path.join(os.getcwd(), "preflight_baselines"),
        help="Directory to save baseline JSON reports",
    )
    args = parser.parse_args()

    try:
        run_probe_and_baseline(args.ip, args.port, args.label, args.duration, args.out_dir)
    except (OSError, ConnectionError) as exc:
        print(f"\nConnection/Socket error: {exc}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
