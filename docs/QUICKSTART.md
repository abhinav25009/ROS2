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
| `./ahppa fly VARIANT [WORLD [X Y Z]] [--people]` | one flight (no GPS, drifting VIO) to a goal; default world `glass_test`, goal (8, 0, 1.8) |
| `./ahppa tower3 VARIANT [--people]` | the three-floor building: outside, lobby, then the top-floor pad |
| `./ahppa stop` | stop every simulation process |
| `./ahppa test` | planner self-tests |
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
ROS 2 Humble, Micro XRCE-DDS Agent v2.4.3, Ubuntu 22.04 (tested on arm64).
