# Ground control WebSocket bridge

Run the local topic bridge after sourcing the ROS 2 workspace:

```bash
ros2 run ground_control websocket_server
```

The server listens on `127.0.0.1:8765`, subscribes to discovered ROS 2 topics,
and streams JSON messages. Its initial `topics` event lists topic names, types,
and whether publishing is enabled for each topic.

Publishing is disabled by default. To enable it for specific topics, set the
comma-separated `publish_allowlist` parameter to exact topic names:

```bash
ros2 run ground_control websocket_server --ros-args \
  -p publish_allowlist:="/example_topic"
```

Clients can publish a JSON message only to an allowlisted topic:

```json
{"op":"publish","topic":"/example_topic","msg":{"data":"hello"}}
```

ROS messages are streamed as `message` events with `topic`, `type`, and `msg`
fields. The server accepts browser origins on localhost and clients without an
`Origin` header; it does not listen for connections from other machines.
