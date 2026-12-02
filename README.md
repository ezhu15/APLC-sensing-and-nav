# Autonomous Personal Load Carrier (APLC)

A ROS 2–based project to develop and evaluate a four-wheel autonomous personal load carrier. The robot is intended to transport cargo, starting with manual driving and progressing toward assisted and autonomous navigation.

## Project goals

- Model a four-wheel mobile robot and its sensors in simulation.
- Support manual teleoperation and basic vehicle control.
- Simulate wheel odometry, IMU, depth camera, and proximity/safety sensors.
- Develop localization, obstacle detection, and navigation incrementally.
- Validate functionality in simulation before deploying on hardware.

## Technology stack

- **ROS 2 Jazzy** — robot software and message passing
- **Gazebo** — robot physics and sensor simulation
- **RViz 2** — visualization and debugging
- **Python / C++** — ROS nodes and algorithms
- **URDF/Xacro** — robot description

## Repository structure

The repository is expected to contain ROS 2 packages with responsibilities similar to:

```text
aplc/
├── README.md
├── docker/               # Dockerfile and Compose configurations
├── scripts/              # Host setup and container launch helpers
├── src/
│   ├── aplc_description/   # Robot model, meshes, and sensor frames
│   ├── aplc_bringup/       # Launch files and system configuration
│   ├── aplc_simulation/    # Gazebo worlds and simulation integration
│   ├── aplc_control/       # Drive control and teleoperation
│   ├── aplc_localization/  # Odometry and state estimation
│   ├── aplc_perception/    # Camera/depth processing and obstacle detection
│   └── aplc_navigation/    # Planning and autonomous navigation
└── ...
```

> This is a proposed layout; packages may be added or renamed as development progresses.

## Getting started

Choose Docker development below to build without installing ROS on the host,
or use a native Ubuntu environment with ROS 2 Jazzy and matching Gazebo/ROS
integration packages installed. Run host commands from the repository root.

### Docker development

On your Linux host, with Docker and Docker Compose installed, run as your
regular user (without sudo):

```bash
bash scripts/docker-host-setup.sh
bash scripts/docker-dev.sh build
bash scripts/docker-dev.sh run --rm dev
```

The setup script creates or updates the repository's `.env` with your host
user and group IDs so the container can write to the mounted workspace.
Other `.env` settings are preserved. Run it once per machine, or again if
your IDs change. `.env` is excluded from Git and the Docker build context.
Unset any previously exported `LOCAL_UID` or `LOCAL_GID` values if they are
incorrect: shell environment variables take precedence over `.env`.

The Dockerfile and Compose files live in `docker/`. `.dockerignore` stays at
the repository root (the build context) for compatibility with both classic
Docker builds and BuildKit. The repository is mounted at `/ws`. The scripts explicitly load
the root `.env` and select the Compose files, so no root Compose file is needed.
`docker-dev.sh` forwards its arguments to Compose (for example, `config` or
`build`). The project name stays `aplc-sensing-and-nav` for both launchers.

The image creates a named `dev` user with these IDs and `/home/dev` as its
home directory. Rebuild the image and start a new container after changing
the IDs or updating the Dockerfile; existing containers keep their old setup.

Inside the container:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Gazebo GUI container

The separate `gazebo` service uses the same image and mounts the same repository
at `/ws`. Run the host setup and image build above first, then launch it from
your Linux desktop terminal:

```bash
bash scripts/docker-gazebo.sh
```

This starts Gazebo Harmonic's server and GUI with the selected house world
paused and spawns APLC at `(5, -3, 0.05)`. It uses X11
or XWayland (including a Wayland desktop), and requires `xauth` on the host.
The launcher copies the current display authentication cookie into a temporary
file, mounts it read-only, and removes it when the container exits. It does not
change your display server's access policy.

The launcher detects the local Linux host's GPU on each run and selects:

1. NVIDIA when `nvidia-smi` works and Docker has an `nvidia` runtime.
2. Intel/AMD Mesa using an available render node and its device group ID.
3. Software rendering when neither is detected (slower for complex scenes).

It prints the selected renderer. Override detection on hybrid machines or
when troubleshooting:

```bash
bash scripts/docker-gazebo.sh --renderer nvidia
bash scripts/docker-gazebo.sh --renderer mesa
bash scripts/docker-gazebo.sh --renderer software
```

`--gpu` remains an alias for `--renderer mesa`. NVIDIA uses
`docker/compose.gazebo.nvidia.yml`, including graphics/display driver capabilities
and PRIME offload settings. Mesa uses `docker/compose.gazebo.gpu.yml` and passes
through the first detected Intel/AMD render device.

On NVIDIA machines, install the host NVIDIA driver and follow the
[NVIDIA Container Toolkit installation and Docker configuration instructions](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
first. This launcher selects container settings; it does not install host
drivers, change Docker daemon settings, or restart Docker. If NVIDIA is
detected but its Docker runtime is missing, auto mode explains the issue
and falls back to Mesa or software. Explicit NVIDIA mode fails with guidance.
Driver/runtime detection does not guarantee working OpenGL; if GUI startup
fails, inspect the error or try `--renderer software`.

This setup targets local Linux Docker Engine with X11/XWayland. Remote Docker
hosts, Docker Desktop/WSL, and rootless GPU configurations need separate setup.

To open a shell instead of starting the simulation:

```bash
bash scripts/docker-gazebo.sh bash
```

Inside that container:

```bash
source install/setup.bash
# Run the merged package's actual ros2 launch command here.
```

After merging `src/aplc-gazebo`, its files are immediately visible in both
containers. Add its package manifests to the Dockerfile's dependency COPY
step and rebuild the image to install any additional rosdep dependencies.
Then run `colcon build --symlink-install` in one container and source
`install/setup.bash` in each shell that will use the new packages. The ROS
package name comes from `package.xml`, not the folder name.

Both services share `build/`, `install/`, and `log/`; do not build concurrently
in the two containers. They also share the Compose network for ROS discovery;
use the same `ROS_DOMAIN_ID` if you set one. Sharing files alone does not bridge
Gazebo topics into ROS: the merged launch setup should start `ros_gz_bridge`
with the needed topic mappings. No APLC world or launch file is assumed until
that branch is merged.

### Stopping Docker containers

Exit an interactive container shell, or press Ctrl+C in the Gazebo launcher.
To stop and remove this project's containers, including one-off containers
created by the launch scripts, run on the host:

```bash
bash scripts/docker-dev.sh down --remove-orphans
```

The Docker image and files in the mounted workspace remain intact.

### Native build

With ROS 2 Jazzy, colcon, rosdep, and the required development tools installed,
resolve package dependencies and build from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Running APLC

After building and sourcing the workspace in a native ROS environment:

```bash
ros2 launch aplc_gazebo world.launch.py
# Or select the other installed world:
ros2 launch aplc_gazebo world.launch.py world:=house_ramp.sdf
```

### Docker and Gazebo GUI

From the repository root in a Linux desktop terminal, with Docker Compose
and `xauth` installed:

```bash
bash scripts/docker-host-setup.sh
bash scripts/docker-dev.sh build
bash scripts/docker-dev.sh run --rm dev bash -c 'colcon build --symlink-install'
bash scripts/docker-gazebo.sh
```

The host setup writes your UID/GID to the local `.env`. Docker configuration
lives in `docker/`; the scripts load `.env` and select the Compose files.
The separate Gazebo container shares the workspace at `/ws` and starts
`aplc_gazebo/world.launch.py` with `house_1.sdf`, RViz, and Gazebo's **Drive APLC**
teleop panel. It refreshes `aplc_gazebo` before launch so GUI assets and helper
scripts are installed after branch updates. Select the other world with:

```bash
APLC_WORLD=house_ramp.sdf bash scripts/docker-gazebo.sh
```

You can also set `APLC_WORLD` in `.env`. The GUI launcher automatically selects
NVIDIA, Intel/AMD Mesa, or software rendering. NVIDIA requires the host driver
and NVIDIA Container Toolkit configured for Docker. Override detection with
`--renderer nvidia`, `--renderer mesa`, or `--renderer software`.
GUI access uses X11/XWayland on the local Linux desktop. In the Gazebo
**Drive APLC** panel, select its **Keyboard** tab and focus Gazebo to drive with
W/S (forward/backward) and A/D (turn); release the keys to stop. RViz shows the
camera image and depth cloud. Disable RViz with `rviz:=false` when launching
manually if you do not need it.

For an interactive simulation shell:

```bash
bash scripts/docker-gazebo.sh bash
# Inside the container:
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch aplc_gazebo world.launch.py world:=house_ramp.sdf
```

Rebuild the image after dependency changes, and rebuild the workspace after
adding packages or launch files. Both containers share build outputs; do not
build concurrently. To stop this project's containers, including one-off runs:

```bash
bash scripts/docker-dev.sh down --remove-orphans
```

The world launch starts Gazebo running, publishes the robot description, starts
the EKF and sensor bridges, and spawns the base APLC model (without cargo) at
`(5, -3, 0.05)` meters. It also activates the drive controllers. Do not launch a
second description publisher alongside it. Gravity lets the robot settle onto
the driveway after spawning. Both worlds reference an SUV model on Gazebo Fuel;
the first load needs network access to download it.

## Development roadmap

| Phase | Target | Deliverables |
| --- | --- | --- |
| October 2026 | Simulation foundation | Robot description, Gazebo world, simulated drivetrain and sensors |
| November 2026 | Simulated Skills | Teleoperation, basic motion control, odometry, safety behavior |
| December 2026 | Beginning HWIL integration | Beginning stages of hardware integration, simulation using hardware sensors and collecting canned data |

## Planned sensors and safety systems

- Wheel encoders / wheel speed feedback
- Inertial measurement unit (IMU)
- RGB-D or stereo depth camera
- RGB Mono Camera
- Short-range obstacle and/or cliff detection
- Bump switches and emergency stop

Actual sensor selection and hardware interfaces are subject to change. Safety mechanisms must be validated on physical hardware before real-world use.

## Sensors

Simulated sensors are documented in [`docs/sensors/`](docs/sensors/): what each one
models, its ROS topic and frame, noise parameters and their datasheet sources, how to
verify it, and known gaps between simulation and hardware.

| Sensor | Hardware | ROS topic | Docs |
|---|---|---|---|
| IMU | CEVA BNO085 | `/imu` | [docs/sensors/imu.md](docs/sensors/imu.md) |
| RGB-D camera | Intel RealSense D435 | `/camera/camera/...` | [instructions.md](instructions.md) |
| Wheel encoders | — | `/joint_states`, `/wheel_encoders`, `/diff_drive_controller/odom` | [docs/sensors/wheel_encoders.md](docs/sensors/wheel_encoders.md) |

## Localization

An EKF (`robot_localization`, package `aplc_localization`) fuses wheel odometry and the
IMU into `/odometry/filtered` and the `odom → base_footprint` transform. It starts with
`ros2 launch aplc_gazebo world.launch.py`. Frames, fused inputs, covariances, the
evaluation tool and results against Gazebo ground truth:
[docs/localization/ekf.md](docs/localization/ekf.md).

## Project status

**Early development — simulation-first.** Features described above are goals, not necessarily implemented functionality.

## Contributing

Use focused branches and pull requests for changes. Include a short description of the change and how it was tested. Document new ROS nodes, parameters, topics, and launch files as they are added.

Each pull request should be associated with a GitHub Issue to maintain traceability, encourage separation of concerns, and ensure changes remain focused on a specific feature, bug fix, or task.

Each issue GitHub issue should be directly attached to a branch labeled [issue #]-issue-name, for example: 12-create-basic-robot-description

## License

To be determined.

### External Quest room scenes

The MetaXR project provides a companion launcher for its captured room exports:

```bash
bash '/home/van/Documents/Unreal Projects/APLC_Test/Plugins/MetaXR/Tools/Gazebo/docker/run.sh' --build
```

It builds/reuses this repository's `aplc-dev:jazzy` image and GUI/GPU launcher,
then mounts the selected Quest export read-only and opens its `world.sdf`.
No colcon build is required for this scene-only launch. The regular house-world
and robot launcher keeps its existing behavior.

The companion's `--validate` and `--headless` modes validate SDF or run 20
physics iterations without a desktop. Use `--scene /path/to/export` for another
capture, `--repo /path/to/this/checkout` for another checkout, and `--renderer
software` to select software rendering.

`scripts/docker-gazebo.sh` accepts the optional absolute path
`APLC_GAZEBO_COMPOSE_OVERRIDE` for external scene-specific Compose settings.
It applies this file after the base files and before GPU overrides. Leaving the
variable unset preserves the existing default house/robot launch.

## Portable scene conversion

The [scene converter](tools/scene_converter/README.md) imports APLC Quest room
snapshots into a portable meter-valued map and exports Gazebo SDF/OBJ geometry.
It also generates [one Nav2 occupancy map per floor](tools/scene_converter/README.md#nav2-occupancy-maps).
It uses Python 3.10+ with no ROS, Unreal, or AI runtime dependency.

```bash
cd tools/scene_converter
python3 -m aplc_scene validate ../../maps/quest_20261104.scene.json
python3 -m aplc_scene gazebo ../../maps/quest_20261104.scene.json --output /tmp/aplc-building-gazebo
```

The included map contains 12 rooms and 142 anchors from the November 4 capture.
See [validation](tools/scene_converter/VALIDATION.md) and [map notes](maps/README.md).

## RViz captured scene

The [scene publisher](src/aplc_scene_ros/README.md) displays the portable map,
room labels and landmarks. Build it once, then launch using the existing Docker
display and renderer setup:

```bash
bash scripts/docker-dev.sh run --rm dev bash -c 'source /opt/ros/jazzy/setup.bash; colcon build --symlink-install --packages-select aplc_scene_ros'
bash scripts/docker-rviz.sh
```

Add `--live` to receive the Quest's startup map and live poses on both receiver ports.
See [live Quest RViz instructions](docs/LiveQuest.md).

## Quest USB / Wi-Fi transport

USB remains available. Choose the receiver LAN IP without rebuilding the app:

```bash
python3 scripts/quest-network.py wifi --host YOUR_COMPUTER_LAN_IP --restart
python3 scripts/quest-network.py usb --restart
```

For optional Docker receiver ports, use `bash scripts/docker-rviz.sh --quest-network`.
See [network configuration and diagnostic receiver](docs/QuestNetworking.md).
Use `bash scripts/docker-rviz.sh --live` for the live ROS bridge and RViz display.
