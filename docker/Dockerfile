# syntax=docker/dockerfile:1
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

ARG UBUNTU_MIRROR=http://archive.ubuntu.com/ubuntu/
ARG ROS2_MIRROR=http://packages.ros.org/ros2/ubuntu

RUN printf 'Acquire::ForceIPv4 "true";\nAcquire::Retries "3";\n' > /etc/apt/apt.conf.d/99fast-apt \
    && rm -f /etc/apt/apt.conf.d/docker-clean \
    && sed -i "s|http://archive.ubuntu.com/ubuntu/|${UBUNTU_MIRROR}|g; s|http://security.ubuntu.com/ubuntu/|${UBUNTU_MIRROR}|g" /etc/apt/sources.list.d/ubuntu.sources \
    && sed -i "s|Types: deb deb-src|Types: deb|g; s|http://packages.ros.org/ros2/ubuntu|${ROS2_MIRROR}|g" /usr/share/ros-apt-source/ros2.sources

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pip \
    git \
    curl \
    liburdfdom-tools \
    mesa-utils \
    libgl1 \
    libegl1 \
    libgles2 \
    libvulkan1 \
    libx11-6 \
    libxext6 \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-rmw-cyclonedds-cpp \
    ros-jazzy-tf2-tools

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-robot-localization \
    ros-jazzy-twist-mux \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-image-transport-plugins \
    ros-jazzy-diagnostic-updater

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-rmf-building-sim-gz-plugins \
    ros-jazzy-rmf-building-map-tools \
    ros-jazzy-rmf-demos-assets \
    ros-jazzy-rmf-lift-msgs \
    ros-jazzy-rmf-door-msgs

ENV ROS_DISTRO=jazzy \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    CYCLONEDDS_URI=file:///ws/docker/cyclonedds.xml \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all \
    GZ_SIM_RESOURCE_PATH=/ws/install/amr_description/share:/ws/src/amr_description:/ws/install/amr_sim_world/share:/ws/src/amr_sim_world:/opt/ros/jazzy/share/rmf_demos_assets/models

WORKDIR /ws

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
