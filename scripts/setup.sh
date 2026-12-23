#!/bin/bash
# One-time setup for the AHPPA simulation on Ubuntu 22.04 (amd64 or arm64).
#   bash scripts/setup.sh            check, then install the drone models into PX4, build PX4 SITL and px4_msgs
#   bash scripts/setup.sh --deps     also install system packages with apt (asks for sudo)
#   bash scripts/setup.sh --check    only report what is present and what is missing
# Versions used for every reported result (pinned below): PX4-Autopilot ff80586b5d (v1.18.0-alpha1),
# px4_msgs release/1.18, Gazebo Harmonic 8, ROS 2 Humble, Micro XRCE-DDS Agent v3.0.1 (v2.4.3 has no install target).
set -u
. "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/ahppa_env.sh"
PX4_COMMIT=ff80586b5dc38b979303c82639ae5e6c4e69f008
PX4_MSGS_BRANCH=release/1.18
XRCE_TAG=v3.0.1
ROS_GZ_TAG=0.244.25
MODE=${1:-build}

ok()   { printf '  [ok]   %s\n' "$*"; }
miss() { printf '  [MISS] %s\n' "$*"; MISSING=1; }
MISSING=0

check() {
  echo "AHPPA setup check  (repo: $AHPPA_HOME)"
  . /etc/os-release 2>/dev/null
  [ "${VERSION_ID:-}" = "22.04" ] && ok "Ubuntu 22.04" || miss "Ubuntu 22.04 (found ${PRETTY_NAME:-unknown}); other versions are untested"
  [ -f "$ROS_SETUP" ] && ok "ROS 2 Humble ($ROS_SETUP)" || miss "ROS 2 Humble"
  command -v gz >/dev/null && gz sim --versions 2>/dev/null | grep -q '^8' && ok "Gazebo Harmonic $(gz sim --versions 2>/dev/null)" || miss "Gazebo Harmonic (gz sim 8)"
  ( set +u; . "$ROS_SETUP" 2>/dev/null; if [ -n "$GZ_SETUP" ]; then . "$GZ_SETUP"; fi; ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 ) && ok "ros_gz bridge" || miss "ros_gz bridge for Harmonic (ros-humble-ros-gzharmonic)"
  ( set +u; . "$ROS_SETUP" 2>/dev/null; ros2 pkg prefix octomap_server >/dev/null 2>&1 ) && ok "octomap_server" || miss "ros-humble-octomap-server"
  command -v MicroXRCEAgent >/dev/null && ok "MicroXRCEAgent" || miss "Micro XRCE-DDS Agent"
  command -v tmux >/dev/null && ok "tmux" || miss "tmux"
  python3 -c "import numpy, scipy" 2>/dev/null && ok "python3 numpy, scipy" || miss "python3-numpy python3-scipy"
  [ -d "$PX4_DIR/.git" ] && ok "PX4-Autopilot at $PX4_DIR ($(git -C "$PX4_DIR" rev-parse --short HEAD 2>/dev/null))" || miss "PX4-Autopilot checkout at $PX4_DIR"
  [ -f "$PX4_DIR/Tools/simulation/gz/models/x500_depth_360/model.sdf" ] && ok "360-camera drone models installed in PX4" || miss "drone models in PX4 (setup installs them)"
  [ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] && ok "PX4 SITL built" || miss "PX4 SITL build (setup builds it)"
  [ -n "$PX4_MSGS_SETUP" ] && ok "px4_msgs workspace ($PX4_MSGS_SETUP)" || miss "px4_msgs workspace (setup builds it in $AHPPA_HOME/.ws)"
}

install_deps() {
  echo "== apt packages (sudo)"
  sudo apt-get update
  sudo apt-get install -y curl gnupg lsb-release git tmux python3-pip python3-numpy python3-scipy python3-colcon-common-extensions build-essential cmake libopencv-dev
  if [ ! -f /opt/ros/humble/setup.bash ]; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
      | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
    sudo apt-get update && sudo apt-get install -y ros-humble-desktop
  fi
  if ! command -v gz >/dev/null; then
    sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
      | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
    sudo apt-get update && sudo apt-get install -y gz-harmonic
  fi
  # ros_gz for Gazebo Harmonic: the binary ros-humble-ros-gzharmonic where published (amd64), else build_ros_gz
  # builds ros_gz $ROS_GZ_TAG from source into ~/gz_ws (arm64; this is what every reported result used)
  sudo apt-get install -y ros-humble-ros-gzharmonic 2>/dev/null || sudo apt-get install -y ros-humble-actuator-msgs ros-humble-gps-msgs ros-humble-image-transport ros-humble-vision-msgs ros-humble-rclcpp-components ros-humble-yaml-cpp-vendor ros-humble-trajectory-msgs libgflags-dev libgz-transport13-dev libgz-msgs10-dev libgz-sim8-dev libgz-math7-dev libgz-plugin2-dev libgz-utils2-dev
  sudo apt-get install -y ros-humble-octomap-server ros-humble-octomap-msgs ros-humble-sensor-msgs-py
  if ! command -v MicroXRCEAgent >/dev/null; then
    echo "== Micro XRCE-DDS Agent $XRCE_TAG"
    T=$(mktemp -d); git clone --depth 1 -b "$XRCE_TAG" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$T/agent"
    cmake -S "$T/agent" -B "$T/agent/build" && make -C "$T/agent/build" -j"$(nproc)" && sudo make -C "$T/agent/build" install && sudo ldconfig
  fi
}

get_px4() {
  if [ ! -d "$PX4_DIR/.git" ]; then
    echo "== PX4-Autopilot $PX4_COMMIT -> $PX4_DIR"
    git clone https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR"
    git -C "$PX4_DIR" checkout "$PX4_COMMIT"
    git -C "$PX4_DIR" submodule update --init --recursive
    [ "$MODE" = --deps ] && bash "$PX4_DIR/Tools/setup/ubuntu.sh" --no-nuttx
  fi
}

install_models() {
  echo "== drone models and airframes -> $PX4_DIR"
  bash "$AHPPA_HOME/sim/px4/install_360_rig.sh" "$PX4_DIR"
}

build_px4() {
  echo "== build PX4 SITL (first time: 10-30 min)"
  make -C "$PX4_DIR" px4_sitl || { echo "PX4 SITL build failed (see above)"; exit 1; }
}

build_ros_gz() {
  # ros_gz built against Gazebo Harmonic (gz-transport13); the Humble binaries talk to Fortress and see no topics
  [ -n "${GZ_SETUP:-}" ] && return 0
  dpkg -s ros-humble-ros-gzharmonic >/dev/null 2>&1 && return 0
  echo "== ros_gz $ROS_GZ_TAG for Gazebo Harmonic -> $HOME/gz_ws"
  mkdir -p "$HOME/gz_ws/src"
  [ -d "$HOME/gz_ws/src/ros_gz" ] || git clone --depth 1 -b "$ROS_GZ_TAG" https://github.com/gazebosim/ros_gz.git "$HOME/gz_ws/src/ros_gz"
  ( set +u; . "$ROS_SETUP" && cd "$HOME/gz_ws" && GZ_VERSION=harmonic MAKEFLAGS=-j${AHPPA_JOBS:-2} colcon build --executor sequential \
      --packages-up-to ros_gz_bridge ros_gz_sim ros_gz_image --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release ) \
    || { echo "ros_gz build failed (see above)"; exit 1; }
}

build_msgs() {
  [ -n "$PX4_MSGS_SETUP" ] && return 0
  echo "== px4_msgs $PX4_MSGS_BRANCH -> $AHPPA_HOME/.ws"
  mkdir -p "$AHPPA_HOME/.ws/src"
  [ -d "$AHPPA_HOME/.ws/src/px4_msgs" ] || git clone --depth 1 -b "$PX4_MSGS_BRANCH" https://github.com/PX4/px4_msgs.git "$AHPPA_HOME/.ws/src/px4_msgs"
  ( set +u; . "$ROS_SETUP" && cd "$AHPPA_HOME/.ws" && colcon build --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release )
}

case "$MODE" in
  --check) check; exit $MISSING ;;
  --deps) install_deps; build_ros_gz; get_px4; install_models; build_px4; build_msgs ;;
  build|*) build_ros_gz; get_px4; install_models; build_px4; build_msgs ;;
esac
. "$AHPPA_HOME/scripts/ahppa_env.sh"
echo; check
[ $MISSING = 0 ] && echo "Ready. Try:  ./ahppa test   then   ./ahppa fly v31" || echo "Some items are missing (see above); './ahppa setup --deps' installs them on Ubuntu 22.04."
exit $MISSING
