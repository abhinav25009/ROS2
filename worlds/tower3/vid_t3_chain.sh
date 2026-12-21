#!/bin/bash
# Stage 27 recordings: every variant in tower3 (outside start -> lobby -> atrium -> top-floor pad).
log(){ echo "$(date +%H:%M:%S) $*" >> ~/vid_t3_chain.log; }
C="AHPPA_GOAL_NUDGE=1 AHPPA_SAFETY_MARGIN=0.55 AHPPA_BODY_R=0.44 AHPPA_GLASS_SENSOR=1 AHPPA_SAFETY=lite AHPPA_SEED=3001"
M="AHPPA_V3=1 AHPPA_V3_DEPART=1 AHPPA_V3_PRESS=1"
for v in "v2|AHPPA_V2=1 $C" "bumper|$M AHPPA_BUMPER=1 $C" "v31|$M $C" "sonar|$M AHPPA_SONAR=1 AHPPA_SONAR_SLOW=1 $C" "dv|$M AHPPA_BUMPER=1 AHPPA_DV=1 $C"; do
  n=${v%%|*}; e=${v#*|}
  case " ${ONLY:-$n} " in *" $n "*) ;; *) continue;; esac
  log "T3 $n start"; TO=1800 bash ~/vid_t3.sh T3VID-$n "$e" > ~/vt3_$n.out 2>&1
  bash ~/t3stop.sh >/dev/null 2>&1; log "T3 $n done $(tail -1 ~/vt3_$n.out)"
  sleep ${COOL:-300}
done
log "T3_ALL_DONE"
