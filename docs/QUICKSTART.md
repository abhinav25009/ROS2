# AHPPA quick start

Everything runs from wherever you clone the repository. No file needs editing: all paths are
worked out from the clone's location (`scripts/ahppa_env.sh`), and can be overridden with
environment variables if your setup differs.

## Option A: Ubuntu 22.04 (native)

```bash
git clone <this repository> AHPPA && cd AHPPA
./ahppa setup --deps     # first time only: ROS 2 Humble, Gazebo Harmonic, PX4, Micro XRCE-DDS, px4_msgs (needs sudo)
./ahppa check            # every line should say [ok]
./ahppa test             # planner self-tests, no simulator
./ahppa fly v31          # one flight in the glass test room
```

`./ahppa setup` without `--deps` skips the `apt` installs; use it when ROS 2 and Gazebo are already
installed. It clones PX4-Autopilot at the pinned commit into `~/PX4-Autopilot` (or `$PX4_DIR`) if it
is not there, installs the AHPPA drone models, builds PX4 SITL (10-30 min the first time) and
builds `px4_msgs` into `.ws/` inside the clone.

## Option B: Docker (any OS with Docker)

```bash
docker build -f docker/Dockerfile.sim -t ahppa_sim .                       # ~10 GB, 30-60 min
docker run --rm -it -v $PWD/flight_logs:/root/flight_logs ahppa_sim ./ahppa fly v31
```

The image runs headless: Gazebo renders the depth cameras in software, so no GPU or display is needed.
Logs appear in `./flight_logs` on the host.

## Commands

| Command | What it does |
|---|---|
| `./ahppa fly VARIANT [WORLD [X Y Z]] [OPTIONS]` | one flight (no GPS, drifting VIO) to a goal; default world `glass_test`, goal (8, 0, 1.8) |
| `./ahppa tower3 VARIANT [OPTIONS]` | the three-floor building: outside, lobby, then the top-floor pad |
| `./ahppa stop` | stop every simulation process |
| `./ahppa test` | self-tests (planner, Stage 29-30 modules, flight safety); no simulator needed |
| `./ahppa check` / `./ahppa env` | what is installed / which paths are in use |

Environment knobs: `AHPPA_TIMEOUT` (seconds per goal), `AHPPA_SEED`, `GZ_EGL=1 GZ_SOFT=1`
(headless software rendering).

## Variants

| Name | What it is |
|---|---|
| `v2` | baseline planner, no contact memory |
| `bumper` | standard costmap bumper layer (touches mark cells that expire) |
| `v31` | AHPPA v3.1 contact memory (the method in the report) |
| `sonar` | v3.1 plus simulated ultrasonic rangers and slowing where sonar and camera disagree |
| `dv` | detect-then-verify: a glass detector proposes panes, a touch confirms them |

`--people` adds the people-aware layer (Stage 28): a simulated person/robot detector, keep-out
round predicted positions, no flying over heads, and a step-aside reflex.

## Options (combine freely)

| Option | What it adds |
|---|---|
| `--people` | people-aware layer with a simulated person/robot detector: keep-out round predicted positions, step aside, wait for gaps away from walking lanes, timed crossing of a pacing walker, and (after 30 s of waiting) another route or floor |
| `--depth-people` | the same layer fed by a person detector on the drone's own depth cameras (moving, person-sized blobs) instead of the simulated detector. **Experimental:** on a drifting map it mistakes static objects for people (Stage 30: 8.7 % precision) |
| `--voxel` | 3D grid planner (layers every 0.3 m, climbing while moving) with 3D contact memory. Better under low or hanging obstacles and at windows; worse than the default in multi-room buildings |
| `--loop` | loop closure: the live scan is matched to places seen before and the drift correction is fed to the odometry; the region mapped while drifting is re-mapped. **Experimental:** in Stage 30 flights its matches were mostly false and made drift worse; a strict gate now rejects such matches, so it rarely corrects anything |
| `--battery` | low-battery return home and landing |
| `--anchor` | re-align contact walls to the live depth cloud (helps little; see the report) |

Always on since Stages 29-30: forgetting moving obstacles in the voxel map, deleting a wall the drone flies
through, slowing near walls, a narrower margin (0.45 m) for doorways of 1.2-1.3 m when nothing else fits, and
expiring contacts that look like stalls rather than impacts unless a second contact confirms them.

A real glass detector can feed detect-then-verify: run with `AHPPA_DV=1 AHPPA_DV_SOURCE=topic` and publish
`std_msgs/Float32MultiArray` `[x0, y0, x1, y1, z0, z1]` per pane on `/ahppa/glass_proposals`
(`scripts/glass_proposals_replay.py` publishes a world's panes in that format).

## Paths you can override

| Variable | Default |
|---|---|
| `AHPPA_HOME` | the clone |
| `PX4_DIR` | `~/PX4-Autopilot` |
| `AHPPA_LOGS` | `~/flight_logs` |
| `ROS_SETUP` | `/opt/ros/humble/setup.bash` |
| `PX4_MSGS_SETUP` | `.ws/install/setup.bash` in the clone, else `~/px4_ros_ws/install/setup.bash` |
| `GZ_SETUP` | none (set it if you built `ros_gz` from source) |

World files keep `@AHPPA_WORLDS@` where they refer to their own meshes and textures; the flight
scripts fill in the clone's path when they hand the world to PX4. The walking people come from
Gazebo Fuel and are downloaded on first use.

## Pinned versions (all reported results)

PX4-Autopilot `ff80586b5d` (v1.18.0-alpha1), `px4_msgs` `release/1.18`, Gazebo Harmonic 8,
ROS 2 Humble, Micro XRCE-DDS Agent v3.0.1, Ubuntu 22.04 (tested on arm64).
