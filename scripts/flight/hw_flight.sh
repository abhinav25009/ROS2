#!/bin/bash
# hw_flight.sh LABEL "ENV=1 ..." [GX GY GZ TIMEOUT]
#   Stage 6 hardware rehearsal: one PX4 SITL flight in which NOTHING in the AHPPA stack reads
#   simulator ground truth. PX4 runs with GPS off and EKF2 fusing external vision from
#   sim_vio.py (a drifting VIO model); the navigator and TF broadcaster take their pose from
#   px4_pose_bridge.py (PX4's own estimate). Ground truth is only logged, for scoring.
#   Same spec format as glass_flight.sh. Logs: $AHPPA_LOGS/<stamp>/
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
set -u
LABEL=$1; ENVS=$2; GX=${3:-8.0}; GY=${4:-0.0}; GZ=${5:-1.8}; TO=${6:-360}
WORLD=glass_test
for e in $ENVS; do export "$e"; done
export WORLD
LAT=${AHPPA_VIO_LAT_MS:-30}
# PX4: indoor, no GPS, no magnetometer; position, height, velocity and yaw from vision
export PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_EV_CTRL=15 PX4_PARAM_EKF2_HGT_REF=3 \
       PX4_PARAM_EKF2_MAG_TYPE=5 PX4_PARAM_EKF2_EV_DELAY=$LAT PX4_PARAM_EKF2_EV_NOISE_MD=0 \
       PX4_PARAM_COM_ARM_WO_GPS=1
REPO=$AHPPA_HOME
SRC="$SRC_PX4"
LOGDIR=$(bash $AHPPA_FLIGHT/flight_up.sh | tail -1)
echo "$LABEL | $ENVS | goal $GX $GY $GZ | HW-REHEARSAL" > "$LOGDIR/label.txt"
echo "log: $LOGDIR"
for e in $ENVS AHPPA_LOG_DIR=$LOGDIR; do tmux set-environment -t flight "${e%%=*}" "${e#*=}"; done
win() { tmux new-window -t flight -n "$1"; tmux pipe-pane -t "flight:$1" "cat >> $LOGDIR/$1.log"; tmux send-keys -t "flight:$1" "$2" Enter; }
# the VIO must be running before PX4 can get a position (and set home)
timeout 300 bash -c "until grep -q 'gz_bridge.*world:' $LOGDIR/px4.log 2>/dev/null; do sleep 2; done" \
  || { echo "Gazebo not up"; exit 1; }
win truth "$SRC_GZ && ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock /world/$WORLD/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V --ros-args -r /world/$WORLD/dynamic_pose/info:=/sim_vio/truth"
win vio "$SRC && AHPPA_LOG_DIR=$LOGDIR python3 $REPO/core/sim_vio.py --ros-args -p use_sim_time:=true"
# Stage 8: simulated ultrasonic rangers (ray-cast on the true pose; the navigator sees only ranges)
case "$ENVS" in *AHPPA_SONAR*) win sonar "$SRC && AHPPA_LOG_DIR=$LOGDIR python3 $REPO/core/sim_sonar.py --ros-args -p use_sim_time:=true" ;; esac
timeout 120 bash -c "until [ -s $LOGDIR/vio_origin.txt ]; do sleep 2; done" \
  || { echo "VIO got no truth pose"; exit 1; }
read OX OY OZ < "$LOGDIR/vio_origin.txt"
win posebr "$SRC && python3 $REPO/core/px4_pose_bridge.py --ros-args -p use_sim_time:=true -p origin_x:=$OX -p origin_y:=$OY -p origin_z:=$OZ"
# Without GPS, PX4 never prints 'home set' / 'Ready for takeoff' (those need a global position).
# Ready = the bridge publishes a finite estimate (it drops NaN positions until EKF2 has converged).
timeout 300 bash -c "$SRC; until timeout 8 ros2 topic echo --no-daemon --once /ahppa/odom >/dev/null 2>&1; do sleep 2; done" \
  || { echo "PX4 not ready (no valid vision-based position)"; exit 1; }
# rest of the stack, with the TF broadcaster on the estimated pose
TFPOSE=1 bash $AHPPA_FLIGHT/flight_up2.sh
sleep 20
tmux new-window -t flight -n pose
tmux send-keys -t flight:pose "$SRC && python3 $REPO/benchmark/flight_pose_logger.py $LOGDIR/pose.csv --ros-args -p use_sim_time:=true -p world:=$WORLD" Enter
tmux new-window -t flight -n disturb
tmux send-keys -t flight:disturb "python3 $AHPPA_FLIGHT/s3_disturb.py $WORLD $LOGDIR/disturb.log" Enter
tmux new-window -t flight -n nav
tmux pipe-pane -t flight:nav "cat >> $LOGDIR/nav.log"
tmux send-keys -t flight:nav "$SRC && cd $REPO/planners && $ENVS AHPPA_PORTFOLIO=1 PYTHONUNBUFFERED=1 AHPPA_LOG_DIR=$LOGDIR python3 -W ignore navigator_astar.py --ros-args -p use_sim_time:=true -p world:=$WORLD -p pose_topic:=/ahppa/pose 2>/dev/null" Enter
timeout 240 bash -c "until grep -q 'Airborne' $LOGDIR/nav.log 2>/dev/null; do sleep 2; done" \
  || { echo "no takeoff"; exit 1; }
sleep 10
date +%s > "$LOGDIR/goal_wall.txt"
$AHPPA_FLIGHT/fly2.sh "$GX" "$GY" "$GZ" "$TO"
sleep 2
tmux send-keys -t flight:px4 "commander land" Enter
sleep 12
echo "done: $LOGDIR"
