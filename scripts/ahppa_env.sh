# shellcheck shell=bash
# Source this file: it sets every path the AHPPA scripts use, worked out from where the
# repository is, so a clone anywhere works without editing. Override any of them first:
#   AHPPA_HOME   the repository (default: the folder above this script)
#   PX4_DIR      a PX4-Autopilot checkout             (default: ~/PX4-Autopilot)
#   AHPPA_LOGS   where flight logs go                 (default: ~/flight_logs)
#   ROS_SETUP    ROS 2 Humble setup file              (default: /opt/ros/humble/setup.bash)
#   PX4_MSGS_SETUP  a workspace with px4_msgs built   (default: first found, see below)
#   GZ_SETUP     a ros_gz workspace built from source (optional; apt's ros-humble-ros-gz* needs none)
_ahppa_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export AHPPA_HOME="${AHPPA_HOME:-$(cd "$_ahppa_here/.." && pwd)}"
export PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
export AHPPA_LOGS="${AHPPA_LOGS:-$HOME/flight_logs}"
export ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [ -z "${PX4_MSGS_SETUP:-}" ]; then
  for f in "$AHPPA_HOME/.ws/install/setup.bash" "$HOME/px4_ros_ws/install/setup.bash" "/ws/install/setup.bash"; do
    [ -f "$f" ] && { PX4_MSGS_SETUP="$f"; break; }
  done
fi
export PX4_MSGS_SETUP="${PX4_MSGS_SETUP:-}"
if [ -z "${GZ_SETUP:-}" ] && [ -f "$HOME/gz_ws/install/setup.bash" ]; then GZ_SETUP="$HOME/gz_ws/install/setup.bash"; fi
export GZ_SETUP="${GZ_SETUP:-}"
export SRC_ROS="source $ROS_SETUP"
export SRC_PX4="$SRC_ROS${PX4_MSGS_SETUP:+ && source $PX4_MSGS_SETUP}"
export SRC_GZ="$SRC_ROS${GZ_SETUP:+ && source $GZ_SETUP}"
export AHPPA_FLIGHT="$AHPPA_HOME/scripts/flight"
mkdir -p "$AHPPA_LOGS"
unset _ahppa_here
