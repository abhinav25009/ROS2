#!/bin/bash
# t3_flight.sh LABEL "ENV=1 ..." [TIMEOUT_S]
#   Stage 27: one hardware-mode flight (PX4 on the drifting sim_vio estimate, no GPS) in the three-floor building tower3. The drone spawns outside on the
#   forecourt, flies in through the (held-open) automatic entrance to the lobby (leg 1), then up the
#   atrium to the landing pad in the top-floor target room (leg 2). People, delivery robots and sliding
#   doors move throughout (dyn_driver.py). Logs: $AHPPA_LOGS/<stamp>/ (+ dyn.csv, legs.txt).
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
set -u
LABEL=$1; ENVS=$2; TO=${3:-2400}
T3=$AHPPA_HOME/worlds/tower3
export AHPPA_ZLAYERS=1.2,1.8,2.4,3.1,4.4,5.0,5.6,6.3,7.6,8.2,8.6 OCC_MAX_Z=9.8 \
       PX4_GZ_MODEL_POSE=4.5,-5.0,0.2,0,0,0 \
       PX4_PARAM_SIM_BAT_DRAIN=100000 PX4_PARAM_SIM_BAT_MIN_PCT=90 PX4_PARAM_COM_LOW_BAT_ACT=0 \
       PX4_PARAM_BAT_LOW_THR=0.02 PX4_PARAM_BAT_CRIT_THR=0.01 PX4_PARAM_BAT_EMERGEN_THR=0.005 \
       PX4_PARAM_COM_OF_LOSS_T=20
ENVS="$ENVS WORLD=tower3 AHPPA_ZLAYERS=$AHPPA_ZLAYERS AHPPA_SLAB_LAYERS=3,7 AHPPA_VERTICAL_ZONES=7.6,5.6,10.4,8.4"
L1=${L1:-"5.5 2.5 1.8"}; L2=${L2:-"15.5 11.8 8.2"}
# run the standard OpenVINS flight with leg 1 as its goal, and fly leg 2 from here once leg 1 ends
sed -e 's#^\$AHPPA_FLIGHT/fly2.sh "\$GX" "\$GY" "\$GZ" "\$TO"#$AHPPA_FLIGHT/fly2.sh "$GX" "$GY" "$GZ" "$TO"; echo "LEG1_END" >> $LOGDIR/legs.txt; until [ -f $LOGDIR/leg2_done ]; do sleep 2; done#' \
    $AHPPA_FLIGHT/hw_flight.sh > /tmp/ov_flight_t3.sh
grep -q LEG1_END /tmp/ov_flight_t3.sh || { echo "ov_flight patch failed"; exit 1; }
before=$(ls -t $AHPPA_LOGS | grep -v latest | head -1)
bash /tmp/ov_flight_t3.sh "$LABEL" "$ENVS" $L1 "$TO" &
FP=$!
for i in $(seq 120); do L=$(ls -t $AHPPA_LOGS | grep -v latest | head -1); [ "$L" != "$before" ] && break; sleep 2; done
LOGDIR=$AHPPA_LOGS/$L; echo "T3 log: $LOGDIR"
timeout 400 bash -c "until grep -q 'gz_bridge.*world:' $LOGDIR/px4.log 2>/dev/null; do sleep 2; done"
[ -n "${NO_DYN:-}" ] && T3DRV=/bin/true || T3DRV=python3
HOLD_OPEN=slide_entrance_l,slide_entrance_r PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python \
  $T3DRV $T3/dyn_driver.py tower3 $T3/tower3_dyn.json $LOGDIR/dyn.csv > $LOGDIR/dyn_driver.log 2>&1 &
DP=$!
until grep -q LEG1_END $LOGDIR/legs.txt 2>/dev/null; do kill -0 $FP 2>/dev/null || break; sleep 3; done
R1=$(sed 's/\x1b\[[0-9;]*m//g' $LOGDIR/nav.log | grep -cE 'DESTINATION REACHED')
echo "leg1 reached=$R1" >> $LOGDIR/legs.txt
if [ "$R1" -ge 1 ] && ! grep -q "CRASH:" $LOGDIR/nav.log; then
  sleep 4; date +%s > $LOGDIR/leg2_wall.txt
  $AHPPA_FLIGHT/fly2.sh $L2 "$TO"
  echo "leg2 reached=$(sed 's/\x1b\[[0-9;]*m//g' $LOGDIR/nav.log | grep -cE 'DESTINATION REACHED')" >> $LOGDIR/legs.txt
fi
touch $LOGDIR/leg2_done
wait $FP
kill $DP 2>/dev/null
echo "T3_DONE $LOGDIR"
