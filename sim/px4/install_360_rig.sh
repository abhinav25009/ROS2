#!/bin/bash
# Install the AHPPA drone models into a PX4-Autopilot checkout:
#   x500_depth_360 (5 depth cameras, airframe 4099), its caged version (4098), and x500_vio_cage (4097).
#   bash sim/px4/install_360_rig.sh [PX4_DIR]     (default: $PX4_DIR or ~/PX4-Autopilot)
set -e
PX4=${1:-${PX4_DIR:-$HOME/PX4-Autopilot}}
HERE=$(cd "$(dirname "$0")" && pwd)
M="$PX4/Tools/simulation/gz/models"
for m in OakD-360 x500_depth_360 x500_depth_360_cage x500_vio_cage; do rm -rf "${M:?}/$m"; cp -r "$HERE/models/$m" "$M/"; done
A="$PX4/ROMFS/px4fmu_common/init.d-posix/airframes"
for a in 4097_gz_x500_vio_cage 4098_gz_x500_depth_360_cage 4099_gz_x500_depth_360; do
  cp "$HERE/airframes/$a" "$A/"
  grep -q "$a" "$A/CMakeLists.txt" || sed -i "/4001_gz_x500/a\\	$a" "$A/CMakeLists.txt"
done
echo "Installed into $PX4. Build with: make -C $PX4 px4_sitl"
