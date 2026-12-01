# DronaAv setup instructions

This guide separates the work the organisers need to do before the session from
the software setup to do on the host PC.

## Organisers: prepare the drone and repository

1. Configure the Pluto drone in **Access Point (AP) mode** and connect the host
   PC to the drone's Wi-Fi network.
2. If the drone is not already in AP mode or the host PC cannot connect, give
   us the drone Wi-Fi **SSID and password**.
3. Clone the repository onto the host PC:

   ```bash
   git clone <repository-url> DronaAv
   cd DronaAv
   ```

## Team: build and start the container

Run these commands from the repository root on the host PC. Docker must be
installed and running.

1. On an Ubuntu desktop host, allow local container windows to use the display,
   then build the image and start the container:

   ```bash
   xhost +local:root
   docker compose -f compose.yaml -f compose.linux-gui.yaml up --build -d
   ```

   Docker installs dependencies and builds the ROS workspace into the image.
   Compose publishes the camera page on port `8080` and creates a persistent
   volume named `dronaav-calibration` for calibration output.

2. Open a shell in the running container:

   ```bash
   docker compose exec dronaav bash
   ```

   ROS and the workspace are sourced automatically in interactive shells. If
   you open a shell another way, run `source /workspace/install/setup.bash`.
   Additional shells can be opened from the host with the same command above.

   The host PC must be connected to the Pluto's Wi-Fi network. The container
   connects to the drone over the host's network; camera access is through the
   browser page and does not require passing a USB device into Docker.

To rebuild after changing source code, run `docker compose up --build -d` again.
To stop the container while keeping calibration data, run:

   ```bash
   docker compose -f compose.yaml -f compose.linux-gui.yaml down
   ```

## Team: calibrate the camera

Camera frames are supplied by the browser through the camera web server. Save
the resulting calibration file to
`/workspace/calibration-output/camera_calibration.npz` so the bringup command
below can find it.

To make the browser camera stream available during calibration, start the
camera server in a container terminal:

```bash
ros2 run camera_bridge camera_server
```

On the host PC, open [http://localhost:8080](http://localhost:8080), allow
camera access, and select **Start Camera**. The server publishes the incoming
frames to `/camera/image_raw`. In another container terminal, launch ChArUco
calibration and save its output into the persistent volume:

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  camera_topic:=/camera/image_raw \
  enable_camera_gui:=false \
  restore_camera_settings:=false \
  output:=/workspace/calibration-output/camera_calibration.npz \
  log_file:=/workspace/calibration-output/camera_calibration_log.csv
```

The Linux GUI Compose override forwards the host's X11 display for the
calibration and localization windows. On hosts without X11, Docker can still
build the workspace and run the camera bridge, but the OpenCV calibration and
localization windows are unavailable. When calibration is complete, stop the
camera server with `Ctrl+C`; the bringup launch starts its own camera server.

## Team: launch bringup and open the camera page

In the container terminal, set the IP address supplied by the organisers and
the ID printed on the drone's marker:

```bash
DRONE_IP="replace-with-drone-ip"
MARKER_ID="replace-with-marker-id"
ros2 launch bringup bringup.launch.py \
  drone_id:=1 \
  ip_address:="$DRONE_IP" \
  marker_id:="$MARKER_ID" \
  calibration_file:=/workspace/calibration-output/camera_calibration.npz \
  north_angle_deg:=0.0 \
  z_hover:=0.80
```

On the host PC, open [http://localhost:8080](http://localhost:8080) in a browser,
allow camera access, and select **Start Camera**. Keep the bringup process
running while using the page.

Starting bringup does **not** arm the drone. Calibrate the floor and verify
tracking before any flight.

When finished, stop the running processes with `Ctrl+C`, then stop the
container and revoke local X11 access from the host:

```bash
docker compose -f compose.yaml -f compose.linux-gui.yaml down
xhost -local:root
```
