FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-opencv \
    python3-numpy \
    python3-pip \
    python3-pil \
    psmisc \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
COPY src/drone_sim /ros2_ws/src/drone_sim
COPY markers /ros2_ws/markers

RUN bash -c "source /opt/ros/humble/setup.bash && \
    chmod +x /ros2_ws/src/drone_sim/scripts/*.py /ros2_ws/src/drone_sim/scripts/*.sh && \
    colcon build --symlink-install"

RUN printf '#!/bin/bash\n\
set -e\n\
source /opt/ros/humble/setup.bash\n\
source /ros2_ws/install/setup.bash\n\
N_DRONES="${NUM_DRONES:-4}"\n\
CEIL_H="${CEILING_HEIGHT_M:-2.743}"\n\
MK_SZ="${MARKER_SIZE_M:-0.070}"\n\
MULTI_CAM="${USE_MULTI_CAM:-false}"\n\
WEB_PORT="${PORT:-8080}"\n\
HOLD_CMD="${HOLD_UNTIL_COMMAND:-true}"\n\
ros2 run drone_sim aruco_vision_localizer.py --ros-args -p num_drones:="${N_DRONES}" -p show_gui:=false -p ceiling_height_m:="${CEIL_H}" -p marker_size_m:="${MK_SZ}" -p use_multi_cam:="${MULTI_CAM}" &\n\
ros2 run drone_sim virtual_structure_generator.py --ros-args -p num_drones:="${N_DRONES}" -p hold_until_command:="${HOLD_CMD}" &\n\
ros2 run drone_sim pluto_drift_controller.py --ros-args -p num_drones:="${N_DRONES}" &\n\
ros2 run drone_sim pluto_hardware_bridge.py --ros-args -p num_drones:="${N_DRONES}" &\n\
ros2 run drone_sim web_camera_hud_server.py --ros-args -p port:="${WEB_PORT}" -p num_drones:="${N_DRONES}" -p marker_size_m:="${MK_SZ}" -p ceiling_height_m:="${CEIL_H}" &\n\
wait\n' > /ros2_ws/entrypoint.sh && chmod +x /ros2_ws/entrypoint.sh

EXPOSE 8080

CMD ["/ros2_ws/entrypoint.sh"]
