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

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
    python3-pandas \
    && rm -rf /var/lib/apt/lists/*

# Build LightSFM + people_msgs + HuNavSim 2.0 overlay in /opt/hunav_ws
RUN <<'EOF'
set -e
git clone --depth 1 --branch master https://github.com/robotics-upo/lightsfm.git /tmp/lightsfm
make -C /tmp/lightsfm install
ldconfig
rm -rf /tmp/lightsfm

mkdir -p /opt/hunav_ws/src
git clone --depth 1 --branch ros2 https://github.com/wg-perception/people.git /tmp/people
mv /tmp/people/people_msgs /opt/hunav_ws/src/people_msgs
rm -rf /tmp/people /opt/hunav_ws/src/people_msgs/.git

git clone --depth 1 --branch v2.0 https://github.com/robotics-upo/hunav_sim.git /opt/hunav_ws/src/hunav_sim
rm -rf /opt/hunav_ws/src/hunav_sim/hunav_behavior_tree_generator \
       /opt/hunav_ws/src/hunav_sim/hunav_rviz2_panel \
       /opt/hunav_ws/src/hunav_sim/hunav_sim \
       /opt/hunav_ws/src/hunav_sim/images \
       /opt/hunav_ws/src/hunav_sim/.git

python3 - <<'PYEOF'
p = "/opt/hunav_ws/src/hunav_sim/hunav_agent_manager/src/bt_node.cpp"
s = open(p).read()
old = '      if (simulator_name_ == "Gazebo Classic") {'
new = """      if (simulator_name_ == "Gazebo Harmonic") {
        try {
          bt_dir_base_ = ament_index_cpp::get_package_share_directory("amr_hunav_bridge") + "/behavior_trees";
          RCLCPP_INFO(this->get_logger(), "Using Gazebo Harmonic BT dir: %s", bt_dir_base_.c_str());
        } catch (const ament_index_cpp::PackageNotFoundError &) {
          RCLCPP_WARN(this->get_logger(), "amr_hunav_bridge package not found");
        }
      }
      else if (simulator_name_ == "Gazebo Classic") {"""
assert old in s, "missing Gazebo Classic branch"
s = s.replace(old, new, 1)

g_old = "publisher_ = std::make_unique<BT::Groot2Publisher>(trees_[_agent.id], 5555);"
g_new = 'try { publisher_ = std::make_unique<BT::Groot2Publisher>(trees_[_agent.id], 5555); } catch (const std::exception & e) { RCLCPP_WARN(this->get_logger(), "Groot2Publisher skipped: %s", e.what()); }'
assert g_old in s, "missing Groot2Publisher"
s = s.replace(g_old, g_new, 1)

share_old = '      try {\n        std::string share_dir = ament_index_cpp::get_package_share_directory(package_name);'
share_new = '      if (!package_name.empty()) try {\n        std::string share_dir = ament_index_cpp::get_package_share_directory(package_name);'
assert share_old in s, "missing share_dir try"
s = s.replace(share_old, share_new, 1)

open(p, "w").write(s)
print("Patched bt_node.cpp successfully")
PYEOF

bash -c "source /opt/ros/jazzy/setup.bash && cd /opt/hunav_ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && rm -rf /opt/hunav_ws/build /opt/hunav_ws/log"
EOF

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
