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
   docker compose -f docker-compose.yml up --build -d
   ```

   Docker installs dependencies and builds the ROS workspace into the image.
   Compose publishes the browser camera page on port `8082`, the GCS MJPEG
   stream on `8080`, telemetry on `8765` and the Web Portal on `5173`, and
   creates a persistent volume named `dronaav-calibration` for calibration output.

2. Open a shell in the running container (Compose created the persistent
   `dronaav-calibration` volume on startup):

   ```bash
   docker exec -it ros2 bash
   ```

3. In the container terminal, source ROS and the prebuilt workspace overlay:

   ```bash
   source /opt/ros/humble/setup.bash
   source /workspace/install/setup.bash
   ```

## Team: calibrate the camera

Camera frames for calibration come from the host camera mapped to
`/dev/video2` in the container. If the overhead camera is a different device,
start Compose with `CAMERA_DEVICE` set (for example
`CAMERA_DEVICE=/dev/video1 docker compose -f docker-compose.yml up --build -d`);
the container still exposes it as `/dev/video2`. Save the resulting calibration
file to `/workspace/calibration-output/camera_calibration.npz` so the bringup
command below can load it:

```bash
ros2 launch camera_calibration camera_calibration.launch.py \
  enable_camera_gui:=false \
  restore_camera_settings:=false \
  output:=/workspace/calibration-output/camera_calibration.npz \
  log_file:=/workspace/calibration-output/camera_calibration_log.csv
```

The compose file forwards the host's X11 socket for the calibration and
localization windows. On hosts without X11, Docker can still build the workspace
and stream the GCS camera feed, but the OpenCV calibration and localization
windows are unavailable.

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
  z_hover:=0.40
```

On the host PC, open [http://localhost:8082](http://localhost:8082) in a browser,
allow camera access, and select **Start Camera**. Keep the bringup process
running while using the page. When the full GCS stack is running, the Web
Portal is at [http://localhost:5173](http://localhost:5173) and its MJPEG feed
is at `http://localhost:8080`.

Starting bringup does **not** arm the drone. Calibrate the floor and verify
tracking before any flight.

When finished, stop the running processes with `Ctrl+C`, then stop the
container and revoke local X11 access from the host:

```bash
docker compose -f docker-compose.yml down
xhost -local:root
```
