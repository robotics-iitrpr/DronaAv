import asyncio
import json
import re

import rclpy
import websockets
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.utilities import get_message


class TopicWebSocketBridge(Node):
    def __init__(self):
        super().__init__('ground_control_websocket_server')
        self.declare_parameter('port', 8765)
        self.declare_parameter(
            'publish_allowlist',
            '',
            ParameterDescriptor(
                description=(
                    'Comma-separated ROS topic names allowed for publishing'
                )
            ),
        )
        self._port = self.get_parameter('port').value
        if not 1 <= self._port <= 65535:
            raise ValueError('port must be between 1 and 65535')

        allowlist = self.get_parameter('publish_allowlist').value
        self._publish_allowlist = {
            topic.strip() for topic in allowlist.split(',') if topic.strip()
        }
        self._topics = {}
        self._subscriptions_by_topic = {}
        self._publishers_by_topic = {}
        self._ws_clients = set()
        self._message_queue = asyncio.Queue(maxsize=512)
        self._queue_full_warning = False
        self._last_topics_message = None

    def _topic_message(self):
        topics = []
        for topic_name, type_names in sorted(self._topics.items()):
            for type_name in type_names:
                topics.append({
                    'name': topic_name,
                    'type': type_name,
                    'publishable': topic_name in self._publishers_by_topic,
                })
        return json.dumps({'op': 'topics', 'topics': topics})

    def _refresh_topics(self):
        discovered = {}
        for topic_name, type_names in self.get_topic_names_and_types():
            discovered[topic_name] = sorted(set(type_names))

        self._topics = discovered

        for topic_name, type_names in discovered.items():
            for type_name in type_names:
                key = (topic_name, type_name)
                if key in self._subscriptions_by_topic:
                    continue
                try:
                    message_type = get_message(type_name)
                    subscription = self.create_subscription(
                        message_type,
                        topic_name,
                        lambda message, name=topic_name, msg_type=type_name:
                            self._on_ros_message(
                                name, msg_type, message
                            ),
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
                        f'Cannot subscribe to {topic_name} '
                        f'({type_name}): {error}'
                    )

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

        topics_message = self._topic_message()
        if topics_message != self._last_topics_message:
            self._last_topics_message = topics_message
            self._enqueue_message(topics_message)

    def _on_ros_message(self, topic_name, type_name, message):
        try:
            payload = json.dumps({
                'op': 'message',
                'topic': topic_name,
                'type': type_name,
                'msg': message_to_ordereddict(message),
            })
        except (TypeError, ValueError) as error:
            self.get_logger().error(
                f'Cannot serialize message from {topic_name} '
                f'({type_name}): {error}'
            )
            return
        self._enqueue_message(payload)

    def _enqueue_message(self, payload):
        if self._message_queue.full():
            if not self._queue_full_warning:
                self.get_logger().warning(
                    'WebSocket output queue is full; dropping ROS messages'
                )
                self._queue_full_warning = True
            return
        self._message_queue.put_nowait(payload)

    async def _broadcast_messages(self):
        while True:
            payload = await self._message_queue.get()
            for client in tuple(self._ws_clients):
                try:
                    await client.send(payload)
                except websockets.exceptions.ConnectionClosed:
                    self._ws_clients.discard(client)
            if self._message_queue.qsize() < self._message_queue.maxsize // 2:
                self._queue_full_warning = False

    async def _handle_client(self, websocket, _path=None):
        self._ws_clients.add(websocket)
        try:
            await websocket.send(self._topic_message())
            async for raw_message in websocket:
                await self._handle_client_message(websocket, raw_message)
        finally:
            self._ws_clients.discard(websocket)

    async def _handle_client_message(self, websocket, raw_message):
        try:
            request = json.loads(raw_message)
        except json.JSONDecodeError as error:
            await websocket.send(json.dumps({
                'op': 'error',
                'error': f'Invalid JSON: {error.msg}',
            }))
            return

        if not isinstance(request, dict) or request.get('op') != 'publish':
            await websocket.send(json.dumps({
                'op': 'error',
                'error': 'Expected a publish request',
            }))
            return

        topic_name = request.get('topic')
        message_values = request.get('msg')
        if not isinstance(topic_name, str):
            await websocket.send(json.dumps({
                'op': 'error',
                'error': 'The topic field must be a string',
            }))
            return
        publisher_data = self._publishers_by_topic.get(topic_name)
        if publisher_data is None:
            await websocket.send(json.dumps({
                'op': 'error',
                'error': (
                    'Topic is not in the publish allowlist or is unavailable: '
                    f'{topic_name}'
                ),
            }))
            return
        if not isinstance(message_values, dict):
            await websocket.send(json.dumps({
                'op': 'error',
                'error': 'The msg field must be a JSON object',
            }))
            return

        type_name, publisher, message_type = publisher_data
        message = message_type()
        try:
            set_message_fields(message, message_values)
        except (
            AssertionError, AttributeError, TypeError, ValueError
        ) as error:
            await websocket.send(json.dumps({
                'op': 'error',
                'error': f'Invalid {type_name} message: {error}',
            }))
            return

        publisher.publish(message)
        await websocket.send(json.dumps({
            'op': 'publish_result',
            'ok': True,
            'topic': topic_name,
        }))

    async def run(self):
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
                origins=[
                    None,
                    re.compile(r'^https?://(localhost|127\.0\.0\.1)(:\d+)?$'),
                ],
            ):
                self.get_logger().info(
                    'WebSocket topic bridge listening on '
                    f'127.0.0.1:{self._port}'
                )
                await asyncio.gather(refresh_task, ros_task, broadcast_task)
        finally:
            refresh_task.cancel()
            ros_task.cancel()
            broadcast_task.cancel()

    async def _refresh_topics_periodically(self):
        while True:
            await asyncio.sleep(2)
            self._refresh_topics()

    async def _spin_ros(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0)
            await asyncio.sleep(0.01)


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


if __name__ == '__main__':
    main()
