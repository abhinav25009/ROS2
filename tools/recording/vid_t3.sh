#!/bin/bash
# vid_t3.sh LABEL "ENV=1 ..." -- one tower3 flight (t3_flight.sh) recorded three ways at once:
#   Gazebo GUI (screenshot service; opens on an exterior shot, then follows the drone), RViz2 (xwd of its
#   window: whole-building orbit view of the map), and logs (px4.log, nav.log tails + pose and leg status).
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths
set -u
LABEL=$1; ENVS=$2
T3=$AHPPA_HOME/worlds/tower3
GZENV="source $PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh"
SRC="$SRC_PX4"
XA=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* 2>/dev/null | head -1)
before=$(ls -t $AHPPA_LOGS | grep -v latest | head -1)
bash $AHPPA_FLIGHT/tower3_flight.sh "$LABEL" "$ENVS" ${TO:-2400} > $AHPPA_LOGS/vid_t3_flight.out 2>&1 &
FP=$!
for i in $(seq 120); do L=$(ls -t $AHPPA_LOGS | grep -v latest | head -1); [ "$L" != "$before" ] && break; sleep 2; done
LOGDIR=$AHPPA_LOGS/$L
timeout 400 bash -c "until grep -q 'gz_bridge.*world:' $LOGDIR/px4.log 2>/dev/null; do sleep 2; done"
setsid bash -c "$GZENV; DISPLAY=:0 XAUTHORITY=$XA QT_QPA_PLATFORM=xcb gz sim -g --gui-config $T3/t3_gui.config --verbose=1 > $LOGDIR/gzgui.log 2>&1" &
GP=$!
# RViz runs in its own nested X server (Xephyr :7) so no window can cover it; captured with xwd -root
DISPLAY=:0 XAUTHORITY=$XA setsid Xephyr :7 -screen 1400x860 -ac -br -noreset > $LOGDIR/xephyr.log 2>&1 &
XP=$!
sleep 3
setsid bash -c "$SRC; DISPLAY=:7 QT_QPA_PLATFORM=xcb rviz2 -d $T3/t3.rviz > $LOGDIR/rviz.log 2>&1" &
RP=$!
sleep 15; WIN=root
echo "rviz window: $WIN"
mkdir -p $LOGDIR/shots $LOGDIR/rviz $LOGDIR/console; echo "capturing $LOGDIR"
svc() { gz service -s "$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 3000 --req "$3"; }
n=0; following=0; t_air=""
while kill -0 $FP 2>/dev/null; do
  t=$(date +%s.%N)
  if [ $following = 0 ]; then
    PY=$(tail -n 1 $LOGDIR/pose.csv 2>/dev/null | cut -d, -f3)
    if [ -n "$PY" ] && awk -v y="$PY" 'BEGIN{exit !(y > -1.6)}'; then
      svc /gui/follow gz.msgs.StringMsg "data: \"${FOLLOW:-x500_depth_360_0}\"" >/dev/null 2>&1
      svc /gui/follow/offset gz.msgs.Vector3d "x: ${OFFX:--2.6}, y: ${OFFY:-0.0}, z: ${OFFZ:-0.9}" >/dev/null 2>&1
      following=1; echo "follow on at frame $n"
    fi
  fi
  gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 2000 --req "data: \"$LOGDIR/shots\"" >/dev/null 2>&1
  DISPLAY=:7 xwd -root -silent > $LOGDIR/rviz/$(printf %05d $n)_$t.xwd 2>/dev/null
  { echo "$t"; echo "### PX4"; sed 's/\x1b\[[0-9;]*m//g' $LOGDIR/px4.log | grep -v "^\s*$" | tail -n 8;
    echo "### NAV"; sed 's/\x1b\[[0-9;]*m//g' $LOGDIR/nav.log | grep -vE "Layer [0-9]|^\s*$|blocked cells|X range|Y range|Z range|Ground \(|WP [0-9]+/" | tail -n 16;
    echo "### POSE"; tail -n 1 $LOGDIR/pose.csv 2>/dev/null; echo "### LEGS"; cat $LOGDIR/legs.txt 2>/dev/null; } > $LOGDIR/console/$(printf %05d $n).txt
  n=$((n+1))
  sleep 0.3
done
kill -- -$GP 2>/dev/null; kill -- -$RP 2>/dev/null; kill $XP 2>/dev/null
echo "frames: $(ls $LOGDIR/shots | wc -l) gz, $(ls $LOGDIR/rviz | wc -l) rviz, $n console"
echo "VID_DONE $LOGDIR"
