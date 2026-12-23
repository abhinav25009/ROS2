# AHPPA navigation stack (ROS 2 Humble) for an onboard computer.
#   docker build -f docker/Dockerfile -t ahppa_nav .            (from the repository root)
#   docker run --rm --net=host ahppa_nav                         (launch, variant v3.1 + safety)
#   docker run --rm ahppa_nav ros2 run ahppa_nav profile_nav     (compute profile of this machine)
# Multi-arch: builds natively on amd64 and arm64 (Jetson / Apple silicon). PX4 runs elsewhere
# (autopilot over uXRCE-DDS, or SITL); camera drivers publish the 360 depth clouds.
FROM ros:humble-ros-base-jammy AS base
ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1
RUN echo "Acquire::Retries \"5\";" > /etc/apt/apt.conf.d/80-retries \
    && apt-get update && apt-get install -y --no-install-recommends \
      python3-dev python3-numpy python3-scipy python3-pytest python3-colcon-common-extensions git \
      ros-humble-octomap-server ros-humble-sensor-msgs-py ros-humble-tf2-ros \
      ros-humble-visualization-msgs ros-humble-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

# px4_msgs (matches PX4 v1.14), in its own layer: it changes rarely and takes minutes to build
WORKDIR /ws
RUN git clone --depth 1 -b release/1.14 https://github.com/PX4/px4_msgs.git src/px4_msgs \
    && . /opt/ros/humble/setup.sh \
    && colcon build --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# the navigator code; ros2/ahppa_nav/ahppa_nav/{core,planners} are symlinks into these dirs
COPY core /ws/repo/core
COPY planners /ws/repo/planners
COPY ros2 /ws/repo/ros2
RUN ln -s /ws/repo/ros2/ahppa_nav /ws/src/ahppa_nav \
    && . /opt/ros/humble/setup.sh && . /ws/install/setup.sh \
    && colcon build --packages-select ahppa_nav \
    && rm -rf build log

# test stage: docker build --target test ... fails the build if any test fails
FROM base AS test
RUN . /opt/ros/humble/setup.sh && . /ws/install/setup.sh \
    && colcon test --packages-select ahppa_nav --event-handlers console_direct- \
    && colcon test-result --verbose

FROM base AS runtime
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "ahppa_nav", "ahppa_nav.launch.py"]
