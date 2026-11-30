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
   git clone https://github.com/Team6739/DronaAv.git
   cd DronaAv
   ```

## Team: build and start the container

Run these commands from the repository root on the host PC. Docker must be
installed and running.

1. Build the image:

   ```bash
   docker build -t dronaav:humble .
   ```

   The Dockerfile installs dependencies and builds the ROS workspace as part of
   this step.

2. Create a persistent Docker volume for the camera calibration output:

   ```bash
   docker volume create dronaav-calibration
   ```

3. Start an interactive container and forward port `8080`:

   ```bash
   docker run --name dronaav --rm -it \
     -p 8080:8080 \
     --volume dronaav-calibration:/workspace/calibration-output \
     dronaav:humble
   ```

4. In the container terminal, source ROS, build the workspace, and source the
   workspace overlay:

   ```bash
   source /opt/ros/humble/setup.bash
   cd /workspace
   colcon build --symlink-install
   source install/setup.bash
   ```

   The image build already builds the workspace; this build is useful if the
   source has changed since the image was built.

5. To open another terminal in the running container, leave the first terminal
   running and execute this on the host PC:

   ```bash
   docker exec -it dronaav bash
   ```

   In the new container terminal, source ROS and the workspace overlay before
   running ROS commands:

   ```bash
   source /opt/ros/humble/setup.bash
   cd /workspace
   source install/setup.bash
   ```

## Team: calibrate the camera

Camera frames are supplied by the browser through the camera web server. Use
the browser-stream calibration workflow once the corresponding code changes
are available. Save the resulting calibration file to
`/workspace/calibration-output/camera_calibration.npz` so the bringup command
below can find it.

To make the browser camera stream available during calibration, start the
camera server in a container terminal:

```bash
source /opt/ros/humble/setup.bash
cd /workspace
source install/setup.bash
ros2 run camera_bridge camera_server
```

On the host PC, open [http://localhost:8080](http://localhost:8080), allow
camera access, and select **Start Camera**. The server publishes the incoming
frames to `/camera/image_raw`. When calibration is complete, stop the camera
server with `Ctrl+C`; the bringup launch starts its own camera server.

## Team: launch bringup and open the camera page

In the container terminal, set the IP address supplied by the organisers and
the ID printed on the drone's marker:

```bash
DRONE_IP="replace-with-drone-ip"
MARKER_ID="replace-with-marker-id"
source /opt/ros/humble/setup.bash
cd /workspace
source install/setup.bash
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

When finished, stop the running processes with `Ctrl+C`.
