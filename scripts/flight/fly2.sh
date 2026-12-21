#!/bin/bash
# fly2.sh X Y Z [timeout]: send goal; follow ONLY this goal's log lines until an outcome
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
LOG=$AHPPA_LOGS/latest/nav.log
$AHPPA_FLIGHT/goal.sh "$1" "$2" "$3" | head -1
GX=$(printf "%.2f" "$1")
timeout 20 bash -c "until grep -q \"Goal received: ($GX\" $LOG; do sleep 1; done"
S=$(grep -n "Goal received: ($GX" $LOG | tail -1 | cut -d: -f1)
timeout "${4:-200}" bash -c "until tail -n +$S $LOG | grep -qE 'DESTINATION REACHED|CRASH:|GOAL ABANDONED'; do sleep 3; done"
echo "wait rc=$? (124 = timed out)"
tail -n +$S $LOG | sed 's/\x1b\[[0-9;]*m//g' | grep -E 'portfolio\]|start layer|Path found|Replann|Obstacle|DEADLOCK|REACHED|No path|No 2.5D|fallback|failed' | cut -c1-160
$AHPPA_FLIGHT/goal.sh | tail -1
