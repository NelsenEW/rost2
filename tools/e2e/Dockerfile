# Test image for rost2 e2e checks: ROS 2 (Lyrical by default) + the reference Python ros2cli,
# three RMWs, MCAP/sqlite3 bags, SROS2, demo nodes, lifecycle/composition demos
# and real-world launch files (turtlesim, nav2_bringup) to compare against.
#   docker build -t rost2-test:lyrical-full -f tools/e2e/Dockerfile tools/e2e
#   (Jazzy: --build-arg DISTRO=jazzy -t rost2-test:jazzy-full)
ARG DISTRO=lyrical
FROM ros:${DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-demo-nodes-cpp ros-${ROS_DISTRO}-demo-nodes-py ros-${ROS_DISTRO}-rmw-cyclonedds-cpp ros-${ROS_DISTRO}-rmw-zenoh-cpp \
    ros-${ROS_DISTRO}-example-interfaces ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-sensor-msgs ros-${ROS_DISTRO}-action-tutorials-cpp \
    ros-${ROS_DISTRO}-rosbag2-storage-mcap ros-${ROS_DISTRO}-rosbag2-storage-default-plugins ros-${ROS_DISTRO}-rosbag2-compression-zstd \
    ros-${ROS_DISTRO}-lifecycle ros-${ROS_DISTRO}-composition ros-${ROS_DISTRO}-turtlesim ros-${ROS_DISTRO}-image-tools \
    ros-${ROS_DISTRO}-robot-state-publisher ros-${ROS_DISTRO}-joint-state-publisher ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-nav2-bringup ros-${ROS_DISTRO}-sros2 ros-${ROS_DISTRO}-ros2doctor \
    hyperfine iproute2 procps \
 && rm -rf /var/lib/apt/lists/*
# Ubuntu 26.04's Rust `timeout` (uutils 0.10) can miss its deadline and leave
# commands running; the suites need the GNU one.
RUN if [ -x /usr/bin/gnutimeout ]; then ln -sf gnutimeout /usr/bin/timeout; fi
