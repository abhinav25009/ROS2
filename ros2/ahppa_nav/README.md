# ahppa_nav

AHPPA indoor navigation for a PX4 drone with a 360° depth rig, packaged for ROS 2 Humble.

The package runs the same code the simulation studies ran: `ahppa_nav/core` and
`ahppa_nav/planners` are symlinks to the repository's `core/` and `planners/`.

## Nodes

| Executable | Script | Role |
|---|---|---|
| `tf_broadcaster_360` | `core/tf_broadcaster_360.py` | map → base_link → camera frames |
| `cloud_merger` | `core/cloud_merger.py` | fuses the 5 depth clouds into `/fused_points` |
| `navigator` | `planners/navigator_astar.py` | planner portfolio, contact memory, safety layer, PX4 offboard setpoints |
| `pose_bridge` | `core/px4_pose_bridge.py` | PX4 EKF2 odometry (NED) → `/ahppa/pose` + `/ahppa/odom` (ENU map frame); used with `pose:=px4` |
| `sim_vio` | `core/sim_vio.py` | simulation only: a drifting VIO model that feeds PX4 external vision in place of a tracking camera |
| `profile_nav` | `ahppa_nav/profile_nav.py` | timing of the compute workloads on this machine (no ROS needed) |

`octomap_server` (from apt) builds the map from `/fused_points`.

## Build and run

```bash
mkdir -p ~/ahppa_ws/src && ln -s <repo>/ros2/ahppa_nav ~/ahppa_ws/src/
cd ~/ahppa_ws && source /opt/ros/humble/setup.bash && source <px4_msgs ws>/install/setup.bash
colcon build --packages-select ahppa_nav && colcon test --packages-select ahppa_nav
source install/setup.bash
ros2 launch ahppa_nav ahppa_nav.launch.py variant:=v31 world:=glass_test
```

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `v31` | `stock`, `v1`, `v2`, `v3`, `v31`, `v32` (learned detector + localiser), `v33` (v3.1 + start relief) or `bumper` |
| `safety` | (empty) | `true` = full Stage 4 layer (lowered reach in the Stage 4 test); `lite` = only the lost-estimate hold/land and the geofence; `false` = off. Empty = `lite` with `pose:=px4`, off otherwise |
| `body_r` | `0.44` | body radius in metres (0.44 = caged x500) |
| `safety_margin` | `0.55` | A* obstacle inflation in metres |
| `world` | `glass_test` | Gazebo world name (simulation pose source) |
| `use_sim_time` | `true` | |
| `octomap` | `true` | start `octomap_server` |
| `log_dir` | (empty) | planner CSV logs |
| `pose` | `gazebo` | `gazebo` = simulator ground truth (the simulation studies); `px4` = PX4's own estimate through `pose_bridge` (hardware) |
| `camera_topics` | (empty) | comma-separated PointCloud2 topics for the merger; empty = the 5 simulated cameras |
| `origin_x/y/z` | `0.0` | with `pose:=px4`: map position of the take-off point |

## Hardware mode (`pose:=px4`)

On a real drone nothing reads Gazebo. PX4 estimates its pose with EKF2 from an external
vision source (a tracking camera on `/fmu/in/vehicle_visual_odometry`, GPS off), and the
stack takes that estimate:

```bash
ros2 launch ahppa_nav ahppa_nav.launch.py variant:=v31 pose:=px4 use_sim_time:=false \
    camera_topics:=/cam_front/points,/cam_left/points,/cam_right/points,/cam_back/points,/cam_down/points
```

The PX4 parameters, wiring, and the flight-test ladder are in the Stage 6 hardware kit.
`hw_flight.sh` rehearses this mode in SITL: `sim_vio` stands in for the tracking camera.

## Docker

```bash
docker build -f docker/Dockerfile --target test -t ahppa_nav:test .   # build + colcon test
docker build -f docker/Dockerfile -t ahppa_nav .
docker run --rm --net=host ahppa_nav                                   # launch with defaults (v3.1)
docker run --rm ahppa_nav ros2 run ahppa_nav profile_nav               # profile this machine
```

The image builds natively on amd64 and arm64 (Jetson).

## Safety layer (`planners/ahppa/safety.py`)

The last filter between the planner and PX4. It never plans; it only limits the setpoint
"lead" (how far ahead of the drone the position setpoint is placed, normally up to 1.5 m),
which is what sets how hard the drone can hit something it did not see.

| Rule | Effect |
|---|---|
| proximity | lead shrinks from 1.5 m to 0.35 m as clearance to mapped obstacles (±0.25 m of flight height) or remembered barriers falls from 1.5 m to 0.25 m |
| contact | lead capped at 0.35 m for 10 s after any contact alarm |
| tilt | tilt above 25°: hold position until under 10° |
| odometry | no odometry for 0.5 s: hold; for 3 s: land (final: the mission never resumes). With `pose:=px4` this also fires when PX4 stops fusing vision (`estimator_status_flags.cs_ev_pos`), since the estimate then keeps streaming on dead reckoning |
| fence | optional x/y/z box |

All thresholds can be set with `AHPPA_SAFE_*` environment variables (see the file).

`lite` mode (`AHPPA_SAFETY=lite`) keeps only the odometry and fence rules. They never act in a healthy
flight, so the planner flies exactly as without the layer. Tested in SITL with a scripted 8 s tracking
loss (`AHPPA_VIO_LOSS=80:8`): PX4 dropped vision fusion, the navigator held, then landed after 3 s.

## v3.3: start relief under drift

`AHPPA_V3_RELIEF=1` (variant `v33`). Barriers live in the drifting estimate frame, so drift can put the
drone inside a barrier's inflated footprint, and the planner then jumps to the nearest free cell (the
Stage 3 drift crash). Relief shrinks the inflation near the drone to its current distance from the
barrier line: it can plan straight out, but no path gets closer to a remembered barrier than it already is.
