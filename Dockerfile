# syntax=docker/dockerfile:1

FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive
ARG XRCE_AGENT_TAG=v2.4.3

ENV ROS_DISTRO=humble
ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8
ENV PX4_AUTOPILOT_DIR=/DronaAv/PX4-Autopilot
ENV RUNS_IN_DOCKER=true
ENV QT_X11_NO_MITSHM=1

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        curl \
        git \
        gnupg \
        gosu \
        gstreamer1.0-gl \
        gstreamer1.0-libav \
        gstreamer1.0-plugins-bad \
        libasio-dev \
        libfuse2 \
        libtinyxml2-dev \
        libxcb-cursor0 \
        libxcb-xinerama0 \
        libxkbcommon-x11-0 \
        lsb-release \
        mesa-utils \
        python3-colcon-common-extensions \
        python3-pip \
        python3-opencv \
        python3-rosdep \
        python3-setuptools \
        python3-tk \
        python3-vcstool \
        ros-humble-ros-gz \
        ros-humble-ros-gz-bridge \
        ros-humble-ros-gz-image \
        ros-humble-ros-gz-sim \
        software-properties-common \
        sudo \
        wget \
        x11-apps \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /DronaAv

# Copy the complete simulation checkout. Local build/install trees are excluded
# by .dockerignore so they are rebuilt in the image.
COPY . /DronaAv/

# Install the PX4 host and Gazebo dependencies.
RUN bash /DronaAv/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx

# Build the v2.4.3 Micro XRCE-DDS Agent used by the PX4 DDS bridge.
RUN git clone --branch "${XRCE_AGENT_TAG}" --depth 1 \
        https://github.com/eProsima/Micro-XRCE-DDS-Agent.git \
        /tmp/Micro-XRCE-DDS-Agent \
    && cmake -S /tmp/Micro-XRCE-DDS-Agent \
        -B /tmp/Micro-XRCE-DDS-Agent/build \
        -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/Micro-XRCE-DDS-Agent/build --parallel \
    && cmake --install /tmp/Micro-XRCE-DDS-Agent/build \
    && ldconfig \
    && rm -rf /tmp/Micro-XRCE-DDS-Agent

# Build PX4 SITL and the repository's ROS 2 workspace.
RUN source /opt/ros/humble/setup.bash \
    && cd /DronaAv/PX4-Autopilot \
    && make px4_sitl_default \
    && cd /DronaAv/px4_ws \
    && (rosdep init || true) \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y --rosdistro humble \
    && colcon build --symlink-install

# Expose the DDS and MAVLink ports used by PX4 simulation components.
EXPOSE 8888/udp 14540/udp 14550/udp

WORKDIR /DronaAv
CMD ["/bin/bash", "-lc", "source /opt/ros/humble/setup.bash && source /DronaAv/px4_ws/install/setup.bash && exec bash"]
