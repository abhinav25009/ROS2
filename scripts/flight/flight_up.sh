#!/bin/bash
# Headless 360-rig flight stack in tmux session "flight"; every window logs to $LOG.
. "${AHPPA_HOME:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}/scripts/ahppa_env.sh"   # paths: AHPPA_HOME, PX4_DIR, AHPPA_LOGS, ...
set -u
REPO=$AHPPA_HOME
WORLD=${WORLD:-house_2floor}
MODEL=${MODEL:-gz_x500_depth_360}
LOG=$AHPPA_LOGS/$(date +%Y-%m-%d_%H-%M)
mkdir -p "$LOG"; ln -sfn "$LOG" $AHPPA_LOGS/latest

tmux kill-session -t flight 2>/dev/null
pkill -f navigator_; pkill -f cloud_merger.py; pkill -f tf_broadcaster; pkill -f octomap_server_node
pkill -f parameter_bridge; pkill -f "gz sim"; pkill -x px4; pkill -x ruby; pkill -x MicroXRCEAgent
sleep 3
# worlds keep @AHPPA_WORLDS@ for their own meshes/textures: fill in this clone's path
sed "s#@AHPPA_WORLDS@#$REPO/worlds#g" "$REPO/worlds/$WORLD.sdf" > "$PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf"

win() {  # name, command
  tmux new-window -t flight -n "$1"
  tmux pipe-pane -t "flight:$1" "cat >> $LOG/$1.log"
  tmux send-keys -t "flight:$1" "$2" Enter
}
tmux new-session -d -s flight -n shell
win dds  "MicroXRCEAgent udp4 -p 8888"
sleep 2
# AHPPA-S6: with no desktop session the GPU is not ours; GZ_EGL=1 pre-starts the server with
# headless EGL rendering (PX4 then attaches to the running world). GZ_SOFT=1 forces llvmpipe.
if [ -n "${GZ_EGL:-}" ]; then
  win gzsrv "source $PX4_DIR/build/px4_sitl_default/rootfs/gz_env.sh; ${GZ_SOFT:+LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe MESA_GL_VERSION_OVERRIDE=4.5 MESA_GLSL_VERSION_OVERRIDE=450} gz sim --verbose=1 -r -s --headless-rendering $PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf"
  sleep 8
fi
win px4  "cd $PX4_DIR && HEADLESS=1 PX4_GZ_WORLD=$WORLD ${PX4_GZ_MODEL_POSE:+PX4_GZ_MODEL_POSE=$PX4_GZ_MODEL_POSE} make px4_sitl $MODEL"  # AHPPA-S27
echo "$LOG"
