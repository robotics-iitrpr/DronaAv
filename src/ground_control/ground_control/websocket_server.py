import asyncio
import json
import math
import os
import re
from typing import Any, Dict, List, Optional, Set, Tuple, Union

import rclpy
import websockets
import yaml
from rcl_interfaces.msg import ParameterDescriptor
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message, get_service

PID_DEFAULT_GAINS: Dict[str, List[float]] = {
    'kp_pos': [1.0, 1.0, 2.2],
    'ki_pos': [0.04, 0.04, 0.12],
    'kp_vel': [2.2, 2.2, 4.0],
    'ki_vel': [0.15, 0.15, 0.35],
    'kd_vel': [0.0, 0.0, 0.0],
}
PID_GAIN_KEYS = tuple(PID_DEFAULT_GAINS.keys())
CONTROLLER_SET_PARAM_RE = re.compile(r'^/pluto_trajectory_controller_d(\d+)/set_parameters$')


def _pid_config_path() -> str:
    path = os.path.expanduser('~/.ros/pluto_trajectory_controller/pid_gains.yaml')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    return path


def _load_pid_gains() -> Tuple[Dict[str, List[float]], str]:
    path = _pid_config_path()
    if not os.path.exists(path):
        _save_pid_gains(PID_DEFAULT_GAINS, path)
        return {k: list(v) for k, v in PID_DEFAULT_GAINS.items()}, path
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    params = doc.get('/**', {}).get('ros__parameters', {})
    gains = {
        k: [float(x) for x in params.get(k, PID_DEFAULT_GAINS[k])]
        for k in PID_GAIN_KEYS
    }
    return gains, path


def _save_pid_gains(gains: Dict[str, List[float]], path: Optional[str] = None) -> str:
    out_path = path or _pid_config_path()
    doc = {
        '/**': {
            'ros__parameters': {
                k: [float(v) for v in gains[k]] for k in PID_GAIN_KEYS
            }
        }
    }
    tmp = out_path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    os.replace(tmp, out_path)
    return out_path


def _validate_pid_gains(raw: Any) -> Tuple[Optional[Dict[str, List[float]]], Optional[str]]:
    if not isinstance(raw, dict):
        return None, 'Expected gains object with kp_pos, ki_pos, kp_vel, ki_vel, kd_vel'
    cleaned: Dict[str, List[float]] = {}
    for key in PID_GAIN_KEYS:
        arr = raw.get(key)
        if not isinstance(arr, list) or len(arr) != 3:
            return None, f'{key} must be a 3-element [X, Y, Z] array'
        vals: List[float] = []
        for x in arr:
            try:
                fx = float(x)
            except (TypeError, ValueError):
                return None, f'{key} contains non-numeric value'
            if not math.isfinite(fx):
                return None, f'{key} contains non-finite value'
            vals.append(fx)
        cleaned[key] = vals
    return cleaned, None

IMAGE_MESSAGE_TYPES = frozenset({
    'sensor_msgs/msg/Image',
    'sensor_msgs/msg/CompressedImage',
})

IGNORED_SYSTEM_TOPICS = frozenset({
    '/rosout',
    '/parameter_events',
})

LOCALHOST_ORIGIN_RE = re.compile(r'^https?://(localhost|127\.0\.0\.1)(:\d+)?$')
MAX_DRAIN_PER_TICK = 512
IDLE_SPIN_SLEEP_SEC = 0.002


def _parse_allowlist_entries(raw: str) -> Tuple[Set[str], Dict[str, str]]:
    """Parse comma-separated 'name' or 'name:pkg/interface/Type' entries."""
    names: Set[str] = set()
    explicit_types: Dict[str, str] = {}
    for entry in raw.split(','):
        token = entry.strip()
        if not token:
            continue
        if ':' in token:
            name_part, type_part = token.split(':', 1)
            clean_name = name_part.strip()
            clean_type = type_part.strip()
            if clean_name:
                names.add(clean_name)
                if clean_type:
                    explicit_types[clean_name] = clean_type
        else:
            names.add(token)
    return names, explicit_types


class TopicWebSocketBridge(Node):
    """High-throughput localhost ROS 2 JSON WebSocket telemetry & command bridge."""

    def __init__(self) -> None:
        super().__init__('ground_control_websocket_server')
        self.declare_parameter('port', 8765)
        self.declare_parameter(
            'publish_allowlist',
            '',
            ParameterDescriptor(
                description=(
                    'Comma-separated ROS topic names (optionally topic:type) '
                    'allowed for publishing'
                )
            ),
        )
        self.declare_parameter(
            'service_allowlist',
            '',
            ParameterDescriptor(
                description=(
                    'Comma-separated ROS service names (optionally service:type) '
                    'allowed for calling'
                )
            ),
        )

        self._port = int(self.get_parameter('port').value)
        if not 1 <= self._port <= 65535:
            raise ValueError('port must be between 1 and 65535')

        pub_raw = str(self.get_parameter('publish_allowlist').value or '')
        self._publish_allowlist, self._publish_explicit_types = _parse_allowlist_entries(
            pub_raw
        )

        srv_raw = str(self.get_parameter('service_allowlist').value or '')
        self._service_allowlist, self._service_explicit_types = _parse_allowlist_entries(
            srv_raw
        )

        self._discovered_topics: Dict[str, List[str]] = {}
        self._discovered_services: Dict[str, List[str]] = {}
        self._subscriptions_by_topic: Dict[Tuple[str, str], Any] = {}
        self._publishers_by_topic: Dict[str, Tuple[str, Any, Any]] = {}
        self._service_clients_by_name: Dict[str, Tuple[str, Any, Any]] = {}
        self._pid_set_clients: Dict[str, Any] = {}
        self._pid_get_clients: Dict[str, Any] = {}
        self._last_live_pid_gains: Optional[Dict[str, List[float]]] = None
        self._ws_clients: Set[Any] = set()
        self._message_queue: asyncio.Queue[str] = asyncio.Queue(maxsize=2048)
        self._queue_full_warning = False
        self._last_topics_message: Optional[str] = None
        self._ros_work_counter = 0

    def _is_topic_allowlisted(self, topic_name: str) -> bool:
        return '*' in self._publish_allowlist or topic_name in self._publish_allowlist

    def _is_service_allowlisted(self, service_name: str) -> bool:
        return '*' in self._service_allowlist or service_name in self._service_allowlist

    def _topic_message(self) -> str:
        topics: List[Dict[str, Any]] = []
        known_topics = dict(self._discovered_topics)
        for pub_topic, (pub_type, _, _) in self._publishers_by_topic.items():
            if pub_topic not in known_topics:
                known_topics[pub_topic] = [pub_type]

        for topic_name, type_names in sorted(known_topics.items()):
            if topic_name in IGNORED_SYSTEM_TOPICS:
                continue
            for type_name in type_names:
                topics.append({
                    'name': topic_name,
                    'type': type_name,
                    'publishable': (
                        topic_name in self._publishers_by_topic
                        or self._is_topic_allowlisted(topic_name)
                    ),
                    'is_image': type_name in IMAGE_MESSAGE_TYPES,
                })

        services: List[Dict[str, Any]] = []
        for srv_name, srv_types in sorted(self._discovered_services.items()):
            for srv_type in srv_types:
                services.append({
                    'name': srv_name,
                    'type': srv_type,
                    'callable': self._is_service_allowlisted(srv_name),
                })

        return json.dumps({
            'op': 'topics',
            'topics': topics,
            'services': services,
        })

    def _ensure_publisher(
        self, topic_name: str, fallback_type_name: Optional[str] = None
    ) -> Optional[Tuple[str, Any, Any]]:
        existing = self._publishers_by_topic.get(topic_name)
        if existing is not None:
            return existing
        if not self._is_topic_allowlisted(topic_name):
            return None

        type_name = self._publish_explicit_types.get(topic_name)
        if not type_name:
            discovered_types = self._discovered_topics.get(topic_name, [])
            if len(discovered_types) == 1:
                type_name = discovered_types[0]
            elif fallback_type_name:
                type_name = fallback_type_name

        if not type_name:
            return None

        try:
            message_type = get_message(type_name)
            publisher_tuple = (
                type_name,
                self.create_publisher(message_type, topic_name, 10),
                message_type,
            )
            self._publishers_by_topic[topic_name] = publisher_tuple
            return publisher_tuple
        except (
            ImportError,
            AttributeError,
            RuntimeError,
            TypeError,
            ValueError,
        ) as error:
            self.get_logger().error(
                f'Cannot publish to {topic_name} ({type_name}): {error}'
            )
            return None

    def _ensure_service_client(
        self, service_name: str, fallback_type_name: Optional[str] = None
    ) -> Optional[Tuple[str, Any, Any]]:
        existing = self._service_clients_by_name.get(service_name)
        if existing is not None:
            return existing
        if not self._is_service_allowlisted(service_name):
            return None

        type_name = self._service_explicit_types.get(service_name)
        if not type_name:
            discovered_types = self._discovered_services.get(service_name, [])
            if len(discovered_types) == 1:
                type_name = discovered_types[0]
            elif fallback_type_name:
                type_name = fallback_type_name

        if not type_name:
            return None

        try:
            srv_cls = get_service(type_name)
            client_tuple = (
                type_name,
                self.create_client(srv_cls, service_name),
                srv_cls,
            )
            self._service_clients_by_name[service_name] = client_tuple
            return client_tuple
        except (
            ImportError,
            AttributeError,
            RuntimeError,
            TypeError,
            ValueError,
        ) as error:
            self.get_logger().error(
                f'Cannot create client for service {service_name} ({type_name}): {error}'
            )
            return None

    def _refresh_topics(self) -> None:
        discovered: Dict[str, List[str]] = {}
        for topic_name, type_names in self.get_topic_names_and_types():
            discovered[topic_name] = sorted(set(type_names))
        self._discovered_topics = discovered

        discovered_services: Dict[str, List[str]] = {}
        for srv_name, srv_types in self.get_service_names_and_types():
            if srv_name.endswith((
                '/describe_parameters',
                '/get_parameter_types',
                '/get_parameters',
                '/list_parameters',
                '/set_parameters',
                '/set_parameters_atomically',
                '/get_type_description',
            )):
                continue
            discovered_services[srv_name] = sorted(set(srv_types))
        self._discovered_services = discovered_services

        active_keys = {
            (t_name, ty_name)
            for t_name, ty_list in discovered.items()
            for ty_name in ty_list
        }
        for stale_key in list(self._subscriptions_by_topic.keys()):
            if stale_key not in active_keys:
                sub = self._subscriptions_by_topic.pop(stale_key, None)
                if sub is not None:
                    self.destroy_subscription(sub)

        for topic_name, type_names in discovered.items():
            if topic_name in IGNORED_SYSTEM_TOPICS:
                continue
            for type_name in type_names:
                # Never subscribe to heavy pixel payloads on the JSON WebSocket lane
                if type_name in IMAGE_MESSAGE_TYPES:
                    continue
                key = (topic_name, type_name)
                if key in self._subscriptions_by_topic:
                    continue
                try:
                    message_type = get_message(type_name)
                    subscription = self.create_subscription(
                        message_type,
                        topic_name,
                        lambda message, name=topic_name, msg_type=type_name:
                            self._on_ros_message(name, msg_type, message),
                        qos_profile_sensor_data,
                    )
                    self._subscriptions_by_topic[key] = subscription
                except (
                    ImportError,
                    AttributeError,
                    RuntimeError,
                    TypeError,
                    ValueError,
                ) as error:
                    self.get_logger().error(
                        f'Cannot subscribe to {topic_name} ({type_name}): {error}'
                    )

        for topic_name in self._publish_allowlist:
            if topic_name != '*':
                self._ensure_publisher(topic_name)

        for srv_name in self._service_allowlist:
            if srv_name != '*':
                self._ensure_service_client(srv_name)

        topics_message = self._topic_message()
        if topics_message != self._last_topics_message:
            self._last_topics_message = topics_message
            self._enqueue_message(topics_message)

    def _on_ros_message(self, topic_name: str, type_name: str, message: Any) -> None:
        self._ros_work_counter += 1
        if not self._ws_clients:
            return
        try:
            payload = json.dumps({
                'op': 'message',
                'topic': topic_name,
                'type': type_name,
                'msg': message_to_ordereddict(message),
            })
        except (TypeError, ValueError) as error:
            self.get_logger().error(
                f'Cannot serialize message from {topic_name} ({type_name}): {error}'
            )
            return
        self._enqueue_message(payload)

    def _enqueue_message(self, payload: str) -> None:
        if self._message_queue.full():
            if not self._queue_full_warning:
                self.get_logger().warning(
                    'WebSocket output queue is full; dropping oldest ROS message'
                )
                self._queue_full_warning = True
            try:
                self._message_queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
        try:
            self._message_queue.put_nowait(payload)
        except asyncio.QueueFull:
            pass

    async def _broadcast_messages(self) -> None:
        while True:
            payload = await self._message_queue.get()
            for client in tuple(self._ws_clients):
                try:
                    await client.send(payload)
                except websockets.exceptions.ConnectionClosed:
                    self._ws_clients.discard(client)
            if self._message_queue.qsize() < self._message_queue.maxsize // 2:
                self._queue_full_warning = False

    async def _handle_client(
        self, websocket: Any, _path: Optional[str] = None
    ) -> None:
        headers = getattr(websocket, 'request_headers', None)
        if headers is None and hasattr(websocket, 'request'):
            headers = getattr(websocket.request, 'headers', None)
        if headers is not None:
            origin = headers.get('Origin')
            if origin and not LOCALHOST_ORIGIN_RE.match(origin):
                await websocket.close(code=1008, reason='Origin not allowed')
                return

        self._ws_clients.add(websocket)
        try:
            await websocket.send(self._topic_message())
            async for raw_message in websocket:
                await self._handle_client_message(websocket, raw_message)
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            self._ws_clients.discard(websocket)

    async def _send_reply(
        self, websocket: Any, payload: Dict[str, Any], req_id: Any = None
    ) -> None:
        if req_id is not None:
            payload['id'] = req_id
        await websocket.send(json.dumps(payload))

    async def _handle_client_message(
        self, websocket: Any, raw_message: Union[str, bytes]
    ) -> None:
        try:
            request = json.loads(raw_message)
        except json.JSONDecodeError as error:
            await self._send_reply(websocket, {
                'op': 'error',
                'error': f'Invalid JSON: {error.msg}',
            })
            return

        if not isinstance(request, dict):
            await self._send_reply(websocket, {
                'op': 'error',
                'error': 'Expected a JSON object request',
            })
            return

        req_id = request.get('id')
        op = request.get('op')
        if op == 'publish':
            await self._handle_publish_request(websocket, request, req_id)
        elif op == 'call_service':
            await self._handle_service_request(websocket, request, req_id)
        elif op == 'pid_get':
            await self._handle_pid_get(websocket, request, req_id)
        elif op == 'pid_set':
            await self._handle_pid_set(websocket, request, req_id)
        elif op == 'refresh_topics':
            self._refresh_topics()
            await websocket.send(self._topic_message())
        elif op == 'ping':
            await self._send_reply(
                websocket,
                {'op': 'pong', 'ts': request.get('ts')},
                req_id,
            )
        else:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'error': 'Expected a publish or call_service request',
                },
                req_id,
            )

    async def _handle_publish_request(
        self, websocket: Any, request: Dict[str, Any], req_id: Any
    ) -> None:
        topic_name = request.get('topic')
        message_values = request.get('msg')
        explicit_type = request.get('type')

        if not isinstance(topic_name, str) or not topic_name.strip():
            await self._send_reply(
                websocket,
                {'op': 'error', 'error': 'The topic field must be a non-empty string'},
                req_id,
            )
            return

        if not isinstance(message_values, dict):
            await self._send_reply(
                websocket,
                {'op': 'error', 'error': 'The msg field must be a JSON object'},
                req_id,
            )
            return

        fallback_type = explicit_type.strip() if isinstance(explicit_type, str) else None
        publisher_data = self._ensure_publisher(topic_name, fallback_type_name=fallback_type)
        if publisher_data is None:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'topic': topic_name,
                    'error': (
                        'Topic is not in the publish allowlist or its message type '
                        f'is not yet available: {topic_name}'
                    ),
                },
                req_id,
            )
            return

        type_name, publisher, message_type = publisher_data
        message = message_type()
        try:
            # Allow dict payloads under std_msgs/msg/String.data by JSON-encoding cleanly if needed
            if (
                type_name == 'std_msgs/msg/String'
                and 'data' in message_values
                and isinstance(message_values['data'], dict)
            ):
                normalized_values: Dict[str, Any] = {
                    'data': json.dumps(message_values['data'])
                }
            else:
                normalized_values = message_values
            set_message_fields(message, normalized_values)
        except (AssertionError, AttributeError, TypeError, ValueError) as error:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'topic': topic_name,
                    'error': f'Invalid {type_name} message: {error}',
                },
                req_id,
            )
            return

        publisher.publish(message)
        await self._send_reply(
            websocket,
            {
                'op': 'publish_result',
                'ok': True,
                'topic': topic_name,
            },
            req_id,
        )

    async def _handle_service_request(
        self, websocket: Any, request: Dict[str, Any], req_id: Any
    ) -> None:
        service_name = request.get('service')
        request_values = request.get('request', {})
        explicit_type = request.get('type')

        if not isinstance(service_name, str) or not service_name.strip():
            await self._send_reply(
                websocket,
                {'op': 'error', 'error': 'The service field must be a non-empty string'},
                req_id,
            )
            return

        if not isinstance(request_values, dict):
            await self._send_reply(
                websocket,
                {'op': 'error', 'error': 'The request field must be a JSON object'},
                req_id,
            )
            return

        fallback_type = explicit_type.strip() if isinstance(explicit_type, str) else None
        client_data = self._ensure_service_client(
            service_name, fallback_type_name=fallback_type
        )
        if client_data is None:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'service': service_name,
                    'error': (
                        'Service is not in the service allowlist or is unavailable: '
                        f'{service_name}'
                    ),
                },
                req_id,
            )
            return

        type_name, client, srv_cls = client_data
        if not client.service_is_ready():
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'service': service_name,
                    'error': f'ROS 2 service server is not ready: {service_name}',
                },
                req_id,
            )
            return

        srv_req = srv_cls.Request()
        try:
            set_message_fields(srv_req, request_values)
        except (AssertionError, AttributeError, TypeError, ValueError) as error:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'service': service_name,
                    'error': f'Invalid {type_name} request: {error}',
                },
                req_id,
            )
            return

        result_msg, err_str = await self._await_service_call(
            client, service_name, srv_req, timeout_sec=2.5
        )
        if err_str is not None:
            await self._send_reply(
                websocket,
                {
                    'op': 'error',
                    'service': service_name,
                    'error': err_str,
                },
                req_id,
            )
            return

        await self._send_reply(
            websocket,
            {
                'op': 'service_result',
                'ok': True,
                'service': service_name,
                'result': (
                    message_to_ordereddict(result_msg)
                    if result_msg is not None
                    else {}
                ),
            },
            req_id,
        )

    async def _await_service_call(
        self, client: Any, service_name: str, srv_req: Any, timeout_sec: float = 2.5
    ) -> Tuple[Optional[Any], Optional[str]]:
        ros_future = client.call_async(srv_req)
        deadline = asyncio.get_running_loop().time() + timeout_sec
        while not ros_future.done():
            if asyncio.get_running_loop().time() >= deadline:
                ros_future.cancel()
                return None, f'Service call timed out: {service_name}'
            await asyncio.sleep(0.005)
        exc = ros_future.exception()
        if exc is not None:
            return None, f'Service call failed: {exc}'
        return ros_future.result(), None

    def _discover_ready_pid_controllers(self) -> List[Tuple[str, str]]:
        """Return [(node_path, display_label)] for live Pluto trajectory controllers."""
        found_hw: Dict[int, str] = {}
        for srv_name, _ in self.get_service_names_and_types():
            m = CONTROLLER_SET_PARAM_RE.match(srv_name)
            if m:
                did = int(m.group(1))
                found_hw[did] = f'/pluto_trajectory_controller_d{did}'
        return [(found_hw[did], f'd{did}') for did in sorted(found_hw.keys())]

    def _get_pid_clients(self, node_path: str) -> Tuple[Any, Any]:
        sc = self._pid_set_clients.get(node_path)
        if sc is None:
            sc = self.create_client(SetParameters, f'{node_path}/set_parameters')
            self._pid_set_clients[node_path] = sc
        gc = self._pid_get_clients.get(node_path)
        if gc is None:
            gc = self.create_client(GetParameters, f'{node_path}/get_parameters')
            self._pid_get_clients[node_path] = gc
        return gc, sc

    async def _query_live_pid_gains(
        self, node_path: str
    ) -> Optional[Dict[str, List[float]]]:
        gc, _ = self._get_pid_clients(node_path)
        if not gc.service_is_ready():
            return None
        req = GetParameters.Request()
        req.names = list(PID_GAIN_KEYS)
        resp, err = await self._await_service_call(
            gc, f'{node_path}/get_parameters', req, timeout_sec=1.5
        )
        if err or resp is None or len(resp.values) != len(PID_GAIN_KEYS):
            return None
        live: Dict[str, List[float]] = {}
        for key, pval in zip(PID_GAIN_KEYS, resp.values):
            arr = list(pval.double_array_value)
            if len(arr) != 3:
                return None
            live[key] = [round(float(x), 6) for x in arr]
        return live

    async def _handle_pid_get(
        self, websocket: Any, request: Dict[str, Any], req_id: Any
    ) -> None:
        yaml_gains, path = _load_pid_gains()
        controllers = self._discover_ready_pid_controllers()
        labels = [lbl for _, lbl in controllers]
        source = str(request.get('source', 'live')).strip().lower()

        chosen_gains = yaml_gains
        used_source = 'yaml'
        if source != 'yaml' and controllers:
            live = await self._query_live_pid_gains(controllers[0][0])
            if live is not None:
                chosen_gains = live
                self._last_live_pid_gains = live
                used_source = 'live'
            elif self._last_live_pid_gains is not None:
                chosen_gains = self._last_live_pid_gains
                used_source = 'live'

        await self._send_reply(
            websocket,
            {
                'op': 'pid_result',
                'ok': True,
                'action': 'get',
                'source': used_source,
                'gains': chosen_gains,
                'defaults': PID_DEFAULT_GAINS,
                'config_path': path,
                'controllers': labels,
                'message': (
                    f'Synced live PID gains from {labels[0]}'
                    if used_source == 'live' and labels
                    else f'Loaded saved YAML PID gains ({len(labels)} controller(s) online)'
                ),
            },
            req_id,
        )

    async def _handle_pid_set(
        self, websocket: Any, request: Dict[str, Any], req_id: Any
    ) -> None:
        gains, err = _validate_pid_gains(request.get('gains'))
        if err or gains is None:
            await self._send_reply(
                websocket,
                {
                    'op': 'pid_result',
                    'ok': False,
                    'action': 'set',
                    'error': err or 'Invalid PID gains',
                },
                req_id,
            )
            return

        save = bool(request.get('save', True))
        raw_ids = request.get('drone_ids')
        controllers = self._discover_ready_pid_controllers()
        labels = [lbl for _, lbl in controllers]

        requested_ids: Optional[Set[int]] = None
        if isinstance(raw_ids, list) and len(raw_ids) > 0:
            requested_ids = {int(i) for i in raw_ids if 1 <= int(i) <= 10}

        targets: List[Tuple[str, str]] = []
        for node_path, lbl in controllers:
            if requested_ids is None:
                targets.append((node_path, lbl))
            else:
                m = CONTROLLER_SET_PARAM_RE.match(f'{node_path}/set_parameters')
                if m and int(m.group(1)) in requested_ids:
                    targets.append((node_path, lbl))

        applied_labels: List[str] = []
        param_msgs = [
            Parameter(k, Parameter.Type.DOUBLE_ARRAY, vals).to_parameter_msg()
            for k, vals in gains.items()
        ]
        for node_path, lbl in targets:
            srv_name = f'{node_path}/set_parameters'
            _, sc = self._get_pid_clients(node_path)
            if not sc.service_is_ready():
                continue
            req = SetParameters.Request()
            req.parameters = param_msgs
            resp, call_err = await self._await_service_call(
                sc, srv_name, req, timeout_sec=2.5
            )
            if call_err:
                await self._send_reply(
                    websocket,
                    {
                        'op': 'pid_result',
                        'ok': False,
                        'action': 'set',
                        'error': call_err,
                    },
                    req_id,
                )
                return
            if resp is not None:
                rej = next((r.reason for r in resp.results if not r.successful), None)
                if rej:
                    await self._send_reply(
                        websocket,
                        {
                            'op': 'pid_result',
                            'ok': False,
                            'action': 'set',
                            'error': f'Controller {lbl} rejected gains: {rej}',
                        },
                        req_id,
                    )
                    return
            applied_labels.append(lbl)

        self._last_live_pid_gains = {k: list(v) for k, v in gains.items()}
        saved_path: Optional[str] = None
        if save:
            saved_path = _save_pid_gains(gains)

        detail_parts = []
        if applied_labels:
            detail_parts.append('live -> ' + ', '.join(applied_labels))
        else:
            detail_parts.append('no live controllers online')
        if saved_path:
            detail_parts.append(f'saved {saved_path}')
        await self._send_reply(
            websocket,
            {
                'op': 'pid_result',
                'ok': True,
                'action': 'set',
                'gains': gains,
                'controllers': labels,
                'applied_controllers': applied_labels,
                'saved': save,
                'config_path': saved_path or _pid_config_path(),
                'message': 'PID gains ' + ' | '.join(detail_parts),
            },
            req_id,
        )

    async def run(self) -> None:
        self._refresh_topics()
        refresh_task = asyncio.create_task(self._refresh_topics_periodically())
        ros_task = asyncio.create_task(self._spin_ros())
        broadcast_task = asyncio.create_task(self._broadcast_messages())
        try:
            async with websockets.serve(
                self._handle_client,
                host='127.0.0.1',
                port=self._port,
                max_size=1_048_576,
                origins=None,
            ):
                self.get_logger().info(
                    f'WebSocket topic bridge listening on 127.0.0.1:{self._port}'
                )
                await asyncio.gather(refresh_task, ros_task, broadcast_task)
        finally:
            refresh_task.cancel()
            ros_task.cancel()
            broadcast_task.cancel()

    async def _refresh_topics_periodically(self) -> None:
        while True:
            await asyncio.sleep(2.0)
            self._refresh_topics()

    async def _spin_ros(self) -> None:
        """Drain all queued ROS callbacks per tick without a 100 msg/s ceiling."""
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        try:
            while rclpy.ok():
                drained = 0
                while drained < MAX_DRAIN_PER_TICK and rclpy.ok():
                    before = self._ros_work_counter
                    try:
                        executor.spin_once(timeout_sec=0)
                    except ExternalShutdownException:
                        return
                    except Exception:
                        if not rclpy.ok():
                            return
                        raise
                    drained += 1
                    if self._ros_work_counter == before:
                        break
                if drained >= MAX_DRAIN_PER_TICK:
                    await asyncio.sleep(0)
                else:
                    await asyncio.sleep(IDLE_SPIN_SLEEP_SEC)
        finally:
            executor.remove_node(self)
            executor.shutdown()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[TopicWebSocketBridge] = None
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


if __name__ == '__main__':
    main()
