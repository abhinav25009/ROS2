#!/bin/bash
# stop a tower3 flight: the wrapper scripts by PID, then the whole stack
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
me=$$
for p in $(pgrep -f "tower3_flight.sh|ov_flight_t3.sh|fly2.sh|dyn_driver.py|vid_t3.sh"); do [ "$p" != "$me" ] && kill $p 2>/dev/null; done
bash $AHPPA_FLIGHT/stop.sh >/dev/null 2>&1
sleep 3
echo "left: $(pgrep -fc 'gz sim|bin/px4|dyn_driver') processes"
