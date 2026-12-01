# DronaAv setup instructions

This guide separates the work the organisers need to do before the session from
the software setup to do on the host PC.

## Organisers: Printing & Mounting Instructions (Critical Scale Requirements)

### ChArUco Calibration Board

-   **Print Settings:** Print on standard A4 paper (210 × 297 mm) at
    exactly 100% scale ("Actual Size").
-   **CRITICAL:** Do NOT select "Fit to Page" or "Shrink to Printable
    Area." Scaling alters physical square sizes and introduces severe
    Z-axis (altitude) estimation errors.
-   **Verification:** Confirm with a ruler that each checkerboard square
    measures 40 mm × 40 mm and each inner marker measures 30 mm × 30 mm
    (5×7 grid, DICT_4X4).
-   **Rigid Backing:** Mount the sheet onto a flat, stiff backing (e.g.,
    thick cardboard or foam board) so it remains entirely flat during
    movement.

### Drone Canopy ArUco Marker

-   **Print & Trim:** Print clearly with scale set to Actual Size and
    not fit to page. The marker size should be 85 cm. Trim while
    preserving a clean white border of around 2--5 mm around the black
    square.
-   **Two-Step Mounting:**
    1.  Paste the printed marker onto a flat, rigid piece of cardboard
        cut to match the marker size.
    2.  Attach the cardboard-backed marker to the top of the drone
        canopy using double-sided tape.
    3.  Do not stick paper directly onto the curved canopy; surface
        curvature distorts corner detection.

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

1. Build the image:

   ```bash
   docker build -t dronaav:humble .
   ```

   The Dockerfile installs dependencies and builds the ROS workspace as part of
   this step.

2. Start an interactive container and forward port `8080`:

   ```bash
   docker run --name dronaav --rm -it -p 8080:8080 dronaav:humble
   ```

3. In the container terminal, source ROS, build the workspace, and source the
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

## Team: Overhead Camera Calibration Procedure

### Pre-Calibration Check

Ensure the overhead camera is rigidly mounted in its final test position
and configured to **1980 × 1080 @ 30 fps (MJPG)** to match the
localization node resolution. Lock focus and exposure if supported (or
tune via `qv4l2` and save to `camera_settings.yaml`).

### Execution & Protocol

-   **Run Calibration Script:**

    ``` bash
    ros2 launch camera_calibration camera_calibration.launch.py
    ```

-   **Board Movement & Coverage:**

    -   Move the rigid ChArUco board smoothly across the camera field of
        view at heights from 1.0 m to 2.5 m. Press `c` to capture when
        stable.
    -   Move into all corners and edges until all red grid cells turn
        green (target ≥ 85% coverage).
    -   Tilt the board ±30° to 45° along multiple axes in at least 30%
        of captures. Flat/frontal views fail to accurately constrain
        focal length or Z-scale.
    -   Capture at least 25 distinct views (minimum 12 detected corners
        per view).
    -   Press `q` to get the `camera_calibration.npz` file.

### Keyboard Controls

  --------------------------------------------------------------------------
  Key                     Action                  Output Requirements
  ----------------------- ----------------------- --------------------------
  `c`                     Capture current view    Target ≥ 25 captured
                                                  frames

  `u`                     Undo last capture       Remove blurred or
                                                  misaligned frames

  `q` / `Ctrl+C`          Finish and save         Saves
                                                  `camera_calibration.npz`
                                                  (plus CSV/logs)

  `ESC`                   Abort calibration       Exit without saving
                                                  parameters
  --------------------------------------------------------------------------

### Verification

Check terminal output upon saving. Confirm RMS reprojection error is
**\< 0.5 px**. Re-run calibration if error exceeds **0.8 px** or if
sanity warnings appear.
