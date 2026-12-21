#!/bin/bash
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
pkill -f hw_flight.sh; pkill -f fly2.sh
tmux kill-session -t flight 2>/dev/null
pkill -f navigator_; pkill -f cloud_merger.py; pkill -f tf_broadcaster; pkill -f octomap_server_node; pkill -f sim_vio.py; pkill -f px4_pose_bridge.py; pkill -f flight_pose_logger; pkill -f s3_disturb
pkill -f parameter_bridge; pkill -f "gz sim"; pkill -x px4; pkill -x ruby; pkill -x MicroXRCEAgent
pkill -f ov_[f]light.sh; pkill -f run_subscribe_[m]sckf; pkill -f ov_vio_[b]ridge  # AHPPA-S10
true
