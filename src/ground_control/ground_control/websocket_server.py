#!/usr/bin/env python3
"""Ground Control WebSocket Bridge & Pre-Flight Validation Server.

Bridges ROS 2 telemetry and MagisV2 FC diagnostics (/dN_fc_status) to a
local WebSocket API (127.0.0.1:8765), evaluates the 6-domain Pre-Flight
Validation Matrix internally in ROS 2, enforces GO/NO-GO arming safety
gates, supports emergency KILL ALL, logs all events to JSONL, and serves
the offline HTML/JS Pre-Flight Dashboard on 127.0.0.1:8080.
"""

import asyncio
import functools
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import re
import threading
import time

import rclpy
import websockets
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from custom_msgs.msg import PlutoMsg, SensorMsg
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from ground_control.preflight_validator import (
    PreflightValidator,
    parse_drone_ids,
    load_thresholds_config,
    sanitize_json,
)


def _find_package_asset(relative_path: str):
    """Locate a package config/web asset in installed share/ or source tree."""
    try:
        share = get_package_share_directory("ground_control")
        cand = os.path.join(share, relative_path)
        if os.path.exists(cand):
            return cand
    except PackageNotFoundError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    cand = os.path.abspath(os.path.join(here, "..", relative_path))
    if os.path.exists(cand):
        return cand
    return None


_LOCAL_ORIGIN_RE = re.compile(r"^https?://(localhost|127\.0\.0\.1)(:\d+)?$")


def _is_allowed_origin(websocket) -> bool:
    """Allow only localhost browser origins (works across websockets 10.x-14.x)."""
    hdrs = getattr(websocket, "request_headers", None)
    if hdrs is None:
        req = getattr(websocket, "request", None)
        hdrs = getattr(req, "headers", {}) if req is not None else {}
    origin = hdrs.get("Origin") or hdrs.get("origin")
    if origin is None or origin == "null":
        return True
    return bool(_LOCAL_ORIGIN_RE.match(origin))


class _ReusableHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class _QuietHTTPHandler(SimpleHTTPRequestHandler):
    def log_message(self, format, *args):  # noqa: A002
        pass


class TopicWebSocketBridge(Node):
    """ROS 2 node combining Pre-Flight Validation, safety gating, and WebSocket streaming."""

    def __init__(self):
        super().__init__("ground_control_websocket_server")

        self.declare_parameter("port", 8765)
        self.declare_parameter("http_port", 8080)
        self.declare_parameter(
            "drone_ids",
            "[1]",
            ParameterDescriptor(
                description="Drone IDs as '[1,2]', '1,2', or integer array",
                dynamic_typing=True,
            ),
        )
        self.declare_parameter("config_file", "")
        self.declare_parameter("log_dir", "preflight_logs")
        self.declare_parameter("strict_mode", False)
        self.declare_parameter("allow_missing_fc_status", False)
        self.declare_parameter("require_trajectory_path", True)
        self.declare_parameter("bench_only_mode", False)
        self.declare_parameter("raw_stream_default", False)
        self.declare_parameter("raw_topic_max_hz", 10.0)
        self.declare_parameter(
            "publish_allowlist",
            "",
            ParameterDescriptor(
                description="Comma-separated ROS topic names allowed for raw publishing"
            ),
        )

        self._port = int(self.get_parameter("port").value)
        if not 1 <= self._port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        self._http_port = int(self.get_parameter("http_port").value)

        config_file = str(self.get_parameter("config_file").value).strip()
        if not config_file:
            config_file = _find_package_asset(os.path.join("config", "preflight_thresholds.yaml")) or ""
        cfg = load_thresholds_config(config_file)

        parsed_ids = parse_drone_ids(self.get_parameter("drone_ids").value)
        if parsed_ids:
            cfg["drone_ids"] = parsed_ids
        cfg["strict_mode"] = bool(self.get_parameter("strict_mode").value)
        cfg["allow_missing_fc_status"] = bool(self.get_parameter("allow_missing_fc_status").value)
        cfg["require_trajectory_path"] = bool(self.get_parameter("require_trajectory_path").value)
        cfg["bench_only_mode"] = bool(self.get_parameter("bench_only_mode").value)

        log_dir = str(self.get_parameter("log_dir").value).strip()
        self.validator = PreflightValidator(config=cfg, log_dir=log_dir or None)
        self._last_overall = None

        allowlist = str(self.get_parameter("publish_allowlist").value)
        self._publish_allowlist = {
            topic.strip() for topic in allowlist.split(",") if topic.strip()
        }
        self._raw_stream_default = bool(self.get_parameter("raw_stream_default").value)
        self._raw_topic_max_hz = max(0.5, float(self.get_parameter("raw_topic_max_hz").value))

        # Generic topic bridge state
        self._topics = {}
        self._raw_subscriptions = {}
        self._publishers_by_topic = {}
        self._last_raw_sent = {}

        # Structured per-drone subscriptions, arm publishers, and calibration clients
        self._drone_subs = {}
        self._arm_pubs = {}
        self._cal_clients = {}
        for d in sorted(set(self.validator.drone_ids) | {1, 2, 3, 4}):
            self._ensure_drone_interfaces(d)

        # WebSocket client registry: ws -> {"raw_topics": set|None, "max_hz": float, "last_sent": dict}
        self._ws_clients = {}
        self._last_topics_message = None
        self._http_server = None
        self._http_thread = None

        self.get_logger().info(
            f"Pre-Flight Validator ready | drone_ids={self.validator.drone_ids} | "
            f"config={config_file or 'built-in defaults'} | "
            f"log={self.validator.logger.log_path if self.validator.logger else 'disabled'}"
        )

    # ------------------------------------------------------------------ drone interfaces
    def _ensure_drone_interfaces(self, d: int):
        if d in self._drone_subs:
            return
        prefix = f"/d{d}"
        subs = [
            self.create_subscription(
                SensorMsg,
                f"{prefix}_sensor_data",
                lambda m, did=d: self._on_sensor(did, m),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                String,
                f"{prefix}_fc_status",
                lambda m, did=d: self._on_fc_status(did, m),
                10,
            ),
            self.create_subscription(
                Odometry,
                f"{prefix}_odom",
                lambda m, did=d: self._on_odom(did, m),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                PlutoMsg,
                f"{prefix}_drone_command",
                lambda m, did=d: self._on_command(did, m),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                Bool,
                f"{prefix}_armed",
                lambda m, did=d: self.validator.ingest_armed(did, bool(m.data)),
                10,
            ),
            self.create_subscription(
                Odometry,
                f"{prefix}_trajectory_setpoint",
                lambda m, did=d: self._on_setpoint(did, m),
                qos_profile_sensor_data,
            ),
            self.create_subscription(
                Path,
                f"{prefix}_trajectory_path",
                lambda m, did=d: self._on_path(did, m),
                10,
            ),
        ]
        self._drone_subs[d] = subs
        arm_pub = self.create_publisher(Bool, f"{prefix}_arm", 10)
        self._arm_pubs[d] = arm_pub
        self._publishers_by_topic[f"{prefix}_arm"] = ("std_msgs/msg/Bool", arm_pub, Bool)
        self._cal_clients[d] = self.create_client(Trigger, f"{prefix}_calibrate_acc")

    def _on_sensor(self, d: int, msg: SensorMsg):
        self.validator.ingest_sensor(d, {
            "roll": msg.roll,
            "pitch": msg.pitch,
            "yaw": msg.yaw,
            "acc_x": msg.acc_x,
            "acc_y": msg.acc_y,
            "acc_z": msg.acc_z,
            "gyro_x": msg.gyro_x,
            "gyro_y": msg.gyro_y,
            "gyro_z": msg.gyro_z,
            "mag_x": msg.mag_x,
            "mag_y": msg.mag_y,
            "mag_z": msg.mag_z,
            "alt": msg.alt,
            "battery": msg.battery,
            "rssi": msg.rssi,
        })

    def _on_fc_status(self, d: int, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.validator.ingest_fc_status(d, data)
        except json.JSONDecodeError:
            pass

    def _on_odom(self, d: int, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.validator.ingest_odom(d, (p.x, p.y, p.z), (v.x, v.y, v.z))

    def _on_command(self, d: int, msg: PlutoMsg):
        self.validator.ingest_command(d, {
            "rc_roll": msg.rc_roll,
            "rc_pitch": msg.rc_pitch,
            "rc_yaw": msg.rc_yaw,
            "rc_throttle": msg.rc_throttle,
            "rc_aux1": msg.rc_aux1,
            "rc_aux2": msg.rc_aux2,
            "rc_aux3": msg.rc_aux3,
            "rc_aux4": msg.rc_aux4,
            "command_type": msg.command_type,
        })

    def _on_setpoint(self, d: int, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.validator.ingest_setpoint(d, (p.x, p.y, p.z), (v.x, v.y, v.z))

    def _on_path(self, d: int, msg: Path):
        if not msg.poses:
            return
        pts = [
            (ps.pose.position.x, ps.pose.position.y, ps.pose.position.z)
            for ps in msg.poses
        ]
        self.validator.ingest_path(d, pts)

    # ------------------------------------------------------------------ graph & topics
    def _topic_message(self) -> str:
        topics = []
        for topic_name, type_names in sorted(self._topics.items()):
            for type_name in type_names:
                topics.append({
                    "name": topic_name,
                    "type": type_name,
                    "publishable": topic_name in self._publishers_by_topic,
                })
        return json.dumps({"op": "topics", "topics": topics}, allow_nan=False)

    def _refresh_graph_and_topics(self):
        # 1. Update validator ROS graph snapshot
        node_names = self.get_node_names()
        cmd_pubs = {}
        cmd_subs = {}
        for d in self.validator.drone_ids:
            cmd_topic = f"/d{d}_drone_command"
            own_subs = (1 if d in self._drone_subs else 0) + (
                1 if (cmd_topic, "custom_msgs/msg/PlutoMsg") in self._raw_subscriptions else 0
            )
            cmd_pubs[d] = self.count_publishers(cmd_topic)
            cmd_subs[d] = max(0, self.count_subscribers(cmd_topic) - own_subs)
        self.validator.update_graph(node_names, cmd_pubs, cmd_subs)

        # 2. Discover topics for raw bridge & allowlist
        discovered = {}
        for topic_name, type_names in self.get_topic_names_and_types():
            discovered[topic_name] = sorted(set(type_names))
        self._topics = discovered

        for topic_name in self._publish_allowlist:
            type_names = discovered.get(topic_name, [])
            if len(type_names) != 1 or topic_name in self._publishers_by_topic:
                continue
            type_name = type_names[0]
            try:
                message_type = get_message(type_name)
                self._publishers_by_topic[topic_name] = (
                    type_name,
                    self.create_publisher(message_type, topic_name, 10),
                    message_type,
                )
            except (ImportError, AttributeError, RuntimeError, TypeError, ValueError) as error:
                self.get_logger().error(f"Cannot publish to {topic_name} ({type_name}): {error}")

        # Subscribe to raw topics only when at least one client wants raw topic streaming
        wanted_raw = set()
        want_all = False
        for prefs in self._ws_clients.values():
            rt = prefs["raw_topics"]
            if rt is None:
                continue
            if "*" in rt:
                want_all = True
                break
            wanted_raw.update(rt)

        if want_all or wanted_raw:
            for topic_name, type_names in discovered.items():
                if not want_all and topic_name not in wanted_raw:
                    continue
                for type_name in type_names:
                    key = (topic_name, type_name)
                    if key in self._raw_subscriptions:
                        continue
                    try:
                        message_type = get_message(type_name)
                        sub = self.create_subscription(
                            message_type,
                            topic_name,
                            lambda message, name=topic_name, mtype=type_name:
                                self._on_raw_ros_message(name, mtype, message),
                            qos_profile_sensor_data,
                        )
                        self._raw_subscriptions[key] = sub
                    except (ImportError, AttributeError, RuntimeError, TypeError, ValueError):
                        pass

        topics_message = self._topic_message()
        if topics_message != self._last_topics_message:
            self._last_topics_message = topics_message
            self._schedule_broadcast(topics_message)

    def _on_raw_ros_message(self, topic_name: str, type_name: str, message):
        if not self._ws_clients:
            return
        now = time.monotonic()
        min_dt = 1.0 / self._raw_topic_max_hz
        if (now - self._last_raw_sent.get(topic_name, 0.0)) < min_dt:
            return
        self._last_raw_sent[topic_name] = now

        targets = [
            ws for ws, prefs in self._ws_clients.items()
            if prefs["raw_topics"] is not None
            and ("*" in prefs["raw_topics"] or topic_name in prefs["raw_topics"])
        ]
        if not targets:
            return

        try:
            payload = json.dumps(
                sanitize_json({
                    "op": "message",
                    "topic": topic_name,
                    "type": type_name,
                    "msg": message_to_ordereddict(message),
                }),
                allow_nan=False,
            )
        except (TypeError, ValueError):
            return
        self._schedule_broadcast(payload, targets=targets)

    # ------------------------------------------------------------------ broadcasting
    def _schedule_broadcast(self, payload: str, targets=None):
        loop = getattr(self, "_loop", None)
        if loop is None or loop.is_closed():
            return
        loop.create_task(self._broadcast(payload, targets=targets))

    async def _broadcast(self, payload: str, targets=None):
        clients = list(targets) if targets is not None else list(self._ws_clients.keys())
        if not clients:
            return

        async def _send_one(ws):
            try:
                await asyncio.wait_for(ws.send(payload), timeout=0.5)
            except Exception:
                self._ws_clients.pop(ws, None)

        await asyncio.gather(*(_send_one(ws) for ws in clients), return_exceptions=True)

    async def _emit_event(self, level: str, text: str, extra: dict = None):
        ev = {
            "op": "event_log",
            "timestamp": time.time(),
            "level": level,
            "text": text,
            "extra": extra or {},
        }
        if self.validator.logger:
            self.validator.logger.write("ui_event", ev)
        await self._broadcast(json.dumps(sanitize_json(ev), allow_nan=False))

    # ------------------------------------------------------------------ websocket handlers
    async def _handle_client(self, websocket, _path=None):
        if not _is_allowed_origin(websocket):
            await websocket.close(1008, "Origin not allowed")
            return
        self._ws_clients[websocket] = {
            "raw_topics": {"*"} if self._raw_stream_default else None,
            "max_hz": self._raw_topic_max_hz,
        }
        try:
            await websocket.send(self._topic_message())
            report = self.validator.evaluate()
            await websocket.send(json.dumps(report, allow_nan=False))
            snap = self.validator.build_telemetry_snapshot()
            await websocket.send(json.dumps(snap, allow_nan=False))
            async for raw_message in websocket:
                await self._handle_client_message(websocket, raw_message)
        finally:
            self._ws_clients.pop(websocket, None)

    async def _send_json(self, websocket, obj: dict):
        await websocket.send(json.dumps(sanitize_json(obj), allow_nan=False))

    async def _handle_client_message(self, websocket, raw_message: str):
        try:
            request = json.loads(raw_message)
        except json.JSONDecodeError as error:
            await self._send_json(websocket, {"op": "error", "error": f"Invalid JSON: {error.msg}"})
            return

        if not isinstance(request, dict) or not isinstance(request.get("op"), str):
            await self._send_json(websocket, {"op": "error", "error": "Expected JSON object with 'op'"})
            return

        op = request["op"]

        if op == "run_preflight":
            if isinstance(request.get("drone_ids"), list) and request["drone_ids"]:
                self.validator.set_drone_ids(request["drone_ids"])
                for d in self.validator.drone_ids:
                    self._ensure_drone_interfaces(d)
            self._refresh_graph_and_topics()
            report = self.validator.evaluate(log_report=True)
            await self._send_json(websocket, report)
            await self._emit_event("INFO", f"Manual pre-flight run -> {report['overall']}")
            return

        if op == "arm":
            target_ids = request.get("drone_ids") or list(self.validator.drone_ids)
            target_ids = [int(d) for d in target_ids]
            force = bool(request.get("force", False))
            if self.validator.cfg.get("bench_only_mode", False) and not force:
                await self._send_json(websocket, {
                    "op": "arm_result",
                    "ok": False,
                    "overall": "BENCH_ONLY",
                    "blocked_by": ["Profile is set to Hardware Bench Only (localization/controller checks skipped)"],
                    "error": "ARM BLOCKED: Switch profile to 'Full Flight Stack' before arming.",
                })
                await self._emit_event("WARN", "ARM blocked: Hardware Bench Only mode is active")
                return
            self._refresh_graph_and_topics()
            report = self.validator.evaluate(log_report=True)

            if report["overall"] != "GO" and not force:
                await self._send_json(websocket, {
                    "op": "arm_result",
                    "ok": False,
                    "overall": report["overall"],
                    "blocked_by": report["blocker_reasons"],
                    "error": "ARM BLOCKED by Pre-Flight Validation (NO_GO)",
                })
                await self._emit_event(
                    "WARN",
                    f"ARM blocked for {target_ids}: {len(report['blocker_reasons'])} blocker(s)",
                    {"blockers": report["blocker_reasons"]},
                )
                return

            for d in target_ids:
                self._ensure_drone_interfaces(d)
                self._arm_pubs[d].publish(Bool(data=True))

            await self._send_json(websocket, {
                "op": "arm_result",
                "ok": True,
                "drone_ids": target_ids,
                "forced": force,
            })
            await self._emit_event(
                "WARN" if force else "INFO",
                f"ARM sent to drones {target_ids}" + (" (FORCED OVERRIDE)" if force else " (Pre-Flight GO)"),
            )
            return

        if op == "disarm":
            target_ids = request.get("drone_ids") or list(self.validator.drone_ids)
            target_ids = [int(d) for d in target_ids]
            for d in target_ids:
                self._ensure_drone_interfaces(d)
                self._arm_pubs[d].publish(Bool(data=False))
            await self._send_json(websocket, {"op": "disarm_result", "ok": True, "drone_ids": target_ids})
            await self._emit_event("INFO", f"DISARM sent to drones {target_ids}")
            return

        if op == "kill_all":
            all_ids = sorted(set(self.validator.drone_ids) | set(self._arm_pubs.keys()) | {1, 2, 3, 4})
            for d in all_ids:
                self._ensure_drone_interfaces(d)
                self._arm_pubs[d].publish(Bool(data=False))
            await self._send_json(websocket, {"op": "kill_all_result", "ok": True, "drone_ids": all_ids})
            await self._emit_event("ERROR", f"EMERGENCY KILL ALL sent to drones {all_ids}")
            return

        if op == "calibrate_acc":
            d = int(request.get("drone_id", 1))
            self._ensure_drone_interfaces(d)
            buf = self.validator._buf(d)
            if buf.last_armed:
                await self._send_json(websocket, {
                    "op": "calibrate_result",
                    "ok": False,
                    "drone_id": d,
                    "error": f"Refused: Drone {d} is armed",
                })
                return
            client = self._cal_clients[d]
            if not client.service_is_ready():
                await self._send_json(websocket, {
                    "op": "calibrate_result",
                    "ok": False,
                    "drone_id": d,
                    "error": f"/d{d}_calibrate_acc service not ready (is updated plutonode running?)",
                })
                return
            future = client.call_async(Trigger.Request())
            t_wait = time.monotonic()
            while not future.done() and (time.monotonic() - t_wait) < 2.0:
                await asyncio.sleep(0.05)
            if future.done() and future.result() is not None:
                res = future.result()
                await self._send_json(websocket, {
                    "op": "calibrate_result",
                    "ok": bool(res.success),
                    "drone_id": d,
                    "message": res.message,
                })
                await self._emit_event("INFO", f"Drone {d} ACC calibration: {res.message}")
            else:
                await self._send_json(websocket, {
                    "op": "calibrate_result",
                    "ok": False,
                    "drone_id": d,
                    "error": "Calibration service timed out",
                })
            return

        if op == "bench_axis_start":
            d = int(request.get("drone_id", 1))
            res = self.validator.start_bench_axis_test(d)
            res["op"] = "bench_axis_result"
            await self._send_json(websocket, res)
            if res.get("ok"):
                await self._emit_event("INFO", f"Started prop-off bench axis check for Drone {d}")
            return

        if op == "bench_axis_confirm":
            d = int(request.get("drone_id", 1))
            confirmed = bool(request.get("confirmed", True))
            self.validator.set_axis_bench_confirmed(d, confirmed)
            await self._send_json(websocket, {
                "op": "bench_axis_confirm_result",
                "ok": True,
                "drone_id": d,
                "confirmed": confirmed,
            })
            await self._emit_event("INFO", f"Drone {d} Magnetic North / +X alignment set to {confirmed}")
            return

        if op == "set_config":
            cfg_patch = request.get("config")
            if not isinstance(cfg_patch, dict):
                await self._send_json(websocket, {"op": "error", "error": "config must be a JSON object"})
                return
            self.validator.update_config(cfg_patch)
            for d in self.validator.drone_ids:
                self._ensure_drone_interfaces(d)
            self._refresh_graph_and_topics()
            report = self.validator.evaluate(log_report=True)
            await self._send_json(websocket, {"op": "config_updated", "ok": True, "drone_ids": self.validator.drone_ids})
            await self._broadcast(json.dumps(report, allow_nan=False))
            await self._emit_event("INFO", f"Updated pre-flight config (drones={self.validator.drone_ids})")
            return

        if op == "subscribe":
            topics = request.get("topics")
            if not isinstance(topics, list) or not all(isinstance(t, str) for t in topics):
                await self._send_json(websocket, {"op": "error", "error": "topics must be a list of topic strings"})
                return
            prefs = self._ws_clients.get(websocket)
            if prefs is not None:
                prefs["raw_topics"] = set(topics) if topics else None
                if "max_hz" in request:
                    prefs["max_hz"] = max(0.5, float(request["max_hz"]))
                    self._raw_topic_max_hz = max(self._raw_topic_max_hz, prefs["max_hz"])
            self._refresh_graph_and_topics()
            await self._send_json(websocket, {"op": "subscribe_result", "ok": True, "topics": topics})
            return

        if op == "publish":
            topic_name = request.get("topic")
            message_values = request.get("msg")
            if not isinstance(topic_name, str):
                await self._send_json(websocket, {"op": "error", "error": "The topic field must be a string"})
                return
            publisher_data = self._publishers_by_topic.get(topic_name)
            if publisher_data is None:
                await self._send_json(websocket, {
                    "op": "error",
                    "error": f"Topic is not in the publish allowlist or is unavailable: {topic_name}",
                })
                return
            if not isinstance(message_values, dict):
                await self._send_json(websocket, {"op": "error", "error": "The msg field must be a JSON object"})
                return

            type_name, publisher, message_type = publisher_data
            message = message_type()
            try:
                set_message_fields(message, message_values)
            except (AssertionError, AttributeError, TypeError, ValueError) as error:
                await self._send_json(websocket, {"op": "error", "error": f"Invalid {type_name} message: {error}"})
                return

            publisher.publish(message)
            await self._send_json(websocket, {"op": "publish_result", "ok": True, "topic": topic_name})
            return

        await self._send_json(websocket, {"op": "error", "error": f"Unknown op: {op}"})

    # ------------------------------------------------------------------ background loops
    def _start_http_dashboard(self):
        if self._http_port <= 0:
            return
        web_dir = _find_package_asset("web")
        if not web_dir or not os.path.isdir(web_dir):
            self.get_logger().warning("Dashboard web/ directory not found; HTTP server disabled.")
            return
        handler = functools.partial(_QuietHTTPHandler, directory=web_dir)
        try:
            self._http_server = _ReusableHTTPServer(("127.0.0.1", self._http_port), handler)
            self._http_thread = threading.Thread(target=self._http_server.serve_forever, daemon=True)
            self._http_thread.start()
            self.get_logger().info(f"Pre-Flight Dashboard served at http://127.0.0.1:{self._http_port}")
        except OSError as exc:
            self.get_logger().error(
                f"Could not bind dashboard HTTP port {self._http_port}: {exc}. "
                "Another websocket_server may still be running: pkill -f websocket_server"
            )

    async def _periodic_graph_refresh(self):
        while True:
            await asyncio.sleep(1.0)
            self._refresh_graph_and_topics()

    async def _periodic_preflight_report(self):
        while True:
            await asyncio.sleep(0.5)
            report = self.validator.evaluate()
            overall = report["overall"]
            if self._last_overall is not None and overall != self._last_overall:
                await self._emit_event(
                    "INFO" if overall == "GO" else "WARN",
                    f"Pre-flight status changed: {self._last_overall} -> {overall}",
                    {"blockers": report["blocker_reasons"][:5]},
                )
            self._last_overall = overall
            if self._ws_clients:
                await self._broadcast(json.dumps(report, allow_nan=False))

    async def _periodic_telemetry_snapshot(self):
        while True:
            await asyncio.sleep(0.1)
            if self._ws_clients:
                snap = self.validator.build_telemetry_snapshot()
                await self._broadcast(json.dumps(snap, allow_nan=False))

    async def _spin_ros(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            await asyncio.sleep(0.005)

    async def run(self):
        self._loop = asyncio.get_running_loop()
        self._start_http_dashboard()
        self._refresh_graph_and_topics()

        tasks = [
            asyncio.create_task(self._periodic_graph_refresh()),
            asyncio.create_task(self._periodic_preflight_report()),
            asyncio.create_task(self._periodic_telemetry_snapshot()),
            asyncio.create_task(self._spin_ros()),
        ]
        try:
            async with websockets.serve(
                self._handle_client,
                host="127.0.0.1",
                port=self._port,
                max_size=1_048_576,
                origins=None,
                reuse_address=True,
            ):
                self.get_logger().info(
                    f"WebSocket Pre-Flight Server listening on ws://127.0.0.1:{self._port}"
                )
                await asyncio.gather(*tasks)
        finally:
            for t in tasks:
                t.cancel()
            if self._http_server is not None:
                self._http_server.shutdown()
                self._http_server.server_close()
            if self.validator.logger is not None:
                self.validator.logger.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TopicWebSocketBridge()
        asyncio.run(node.run())
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
