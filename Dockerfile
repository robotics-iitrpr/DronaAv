FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-pip \
        python3-rosdep \
        python3-yaml \
        qv4l2 \
        v4l-utils \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep update

WORKDIR /workspace
COPY . /workspace

RUN apt-get update \
    && source /opt/ros/humble/setup.bash \
    && rosdep install --from-paths src --ignore-src --skip-keys=ament_python -r -y \
    && python3 -m pip install --user --no-cache-dir \
        "numpy<2" \
        "opencv-contrib-python==4.11.0.86" \
        "websockets>=12.0" \
        "PyYAML>=6.0" \
    && colcon build --symlink-install \
    && rm -rf /var/lib/apt/lists/*

EXPOSE 8765 8080 8082 5173

CMD ["bash"]
