# Ground control

Use the web portal to monitor physical Pluto drones, inspect pre-flight checks and record telemetry.

## Connect to the drones

First follow the [workspace and Wi-Fi setup](../../README.md). Check that the bridge and telemetry server are running and that you can read a sensor message.

```bash
ros2 topic echo /d1_sensor_data --once
```

In a sourced terminal, start the backend. Set `num_drones` to the number connected.

```bash
ros2 launch ground_control ground_control.launch.py profile:=hardware_pluto num_drones:=1
```

## Open the portal

With Node.js 18.19+ and npm installed, run the following from the checkout.

```bash
cd ~/DronaAv/src/ground_control/web_portal
npm ci
npm run dev
```

Open the URL printed by Vite and select **LIVE WS**. The **WS OK** indicator confirms the portal has connected to the backend. Open the pre-flight validator to inspect the hardware checks, or **Live Graphs** to view telemetry.

| What to check | Expected result |
|---|---|
| Portal connection | **WS OK** when connected to `ws://127.0.0.1:8765` |
| Validator output | `ros2 topic echo /swarm/preflight_status --once` returns a status message in a second sourced terminal |
| Camera panel | The video server uses port `8080`. Select a ROS image topic with an active camera publisher. |

## Serve the built portal offline

After installing npm dependencies, build the static files once. From the portal directory run:

```bash
npm run build
python3 -m http.server 4173 --bind 127.0.0.1 --directory dist
```

Open http://127.0.0.1:4173. Keep the ROS backend running and select **LIVE WS** to view the connected drones.

## Check the validator

From the sourced workspace root:

```bash
python -m pytest src/ground_control/test/test_preflight_validator.py -q
```

The [validator configuration](config/preflight_config.yaml) defines the profiles and thresholds. The [GCS reference](../../docs/swarm_gcs_documentation.md) describes topics, commands and telemetry exports.
