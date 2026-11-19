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
ros2 run drone_sim aruco_vision_localizer.py --ros-args -p show_gui:=false -p ceiling_height_m:=2.743 -p marker_size_m:=0.070 -p use_multi_cam:=false &\n\
ros2 run drone_sim virtual_structure_generator.py &\n\
ros2 run drone_sim pluto_drift_controller.py &\n\
ros2 run drone_sim web_camera_hud_server.py --ros-args -p port:=8080 &\n\
wait\n' > /ros2_ws/entrypoint.sh && chmod +x /ros2_ws/entrypoint.sh

EXPOSE 8080

CMD ["/ros2_ws/entrypoint.sh"]
