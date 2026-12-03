# Project Abyss

ROS 2 workspace for a six-thruster underwater robot. It supports gamepad control, depth regulation, Gazebo simulation, and live telemetry.

The code and test records come from a 2026 underwater robotics course project.

[简体中文](README.zh-CN.md)

## Pool test

[![Abyss underwater robot in the test pool](docs/media/pool-test.webp)](docs/media/pool-motion.mp4)

[Watch the robot move in the pool (8 seconds, MP4)](docs/media/pool-motion.mp4)

## Features

| Component | Current implementation |
| --- | --- |
| Hardware communication | UDP telemetry and PWM commands; IMU, depth, status, claw, and auxiliary channels |
| Operator control | Gamepad commands, direct horizontal PWM, depth setpoints, and motor-hold control |
| Depth control | Single-loop and cascaded PID modes, buoyancy feedforward, and bounded thrust allocation |
| State feedback | Madgwick orientation on hardware; depth measurements with filtered vertical velocity and IMU-assisted depth prediction |
| Simulation | Gazebo Classic model, underwater hydrodynamics plugin integration, sensor bridging, and thruster-force commands |
| Inspection | Foxglove layouts, a custom parameter-tuning panel, and a standalone PWM link-test tool |

The default configuration uses cascaded depth control. Four vertical thrusters share the depth force, while the two horizontal thrusters receive direct gamepad PWM on hardware. The allocator supports other mixing options, but its default surge, yaw, roll, and pitch scales are zero. Pitch control is enabled in the controller; with a zero pitch allocation scale, that term does not reach the thrusters.

State feedback is limited to depth and orientation. The node holds `x`, `y`, `vx`, and `vy` at zero. Position EKF, autonomous navigation, and computer-vision modules are not included.

## Packages and interfaces

| Layer | Source | Responsibility |
| --- | --- | --- |
| Hardware / simulation | [`abyss_base`](src/abyss_base) | UDP transport, simulated telemetry, and Gazebo force translation |
| State feedback | [`abyss_filter`](src/abyss_filter) | Depth/orientation state and TF publication |
| Control | [`abyss_control`](src/abyss_control) | Gamepad input, PID control, and manual thrust mixing |
| Robot model | [`abyss_description`](src/abyss_description) | URDF, meshes, Gazebo world, and simulation launch |
| Integration | [`abyss_bringup`](src/abyss_bringup) | System launch, configuration, and Foxglove tooling |
| Link checks | [`abyss_thruster_test`](src/abyss_thruster_test) | PWM configuration, packet generation, and dry-run checks |

Sensor data feeds the state node and controller. The allocator then converts the controller output to thruster commands for hardware or simulation. Gamepad horizontal PWM uses a separate hardware command path.

| ROS topic | Purpose |
| --- | --- |
| `/abyss/sensor/imu`, `/abyss/sensor/depth` | Orientation and depth inputs |
| `/abyss/state/odom` | State used by the controller |
| `/abyss/cmd/pose` | Requested depth |
| `/abyss/control/wrench` | Controller force/torque output |
| `/abyss/control/thrust` | Named thruster commands |
| `/abyss/cmd/horizontal_pwm` | Direct hardware horizontal control |

## PWM dry run

To preview a PWM command without ROS or a connected robot, install Python 3 and PyYAML and run this from the repository root:

```bash
python3 src/abyss_thruster_test/abyss_thruster_test/thruster_link_tester.py \
  --config src/abyss_thruster_test/config/pwm_sequence.yaml \
  --dry-run
```

`--dry-run` prints the command without opening a UDP socket. Keep it enabled when checking the supplied YAML: the file contains non-neutral PWM values and disables the arm prompt. Before a hardware test, check the configuration against the connected robot.

## Build and run

### Dependencies

Build dependencies include Python 3, ROS 2, `colcon`, the standard ROS message packages, `tf2_ros`, and ROS launch utilities. The system also uses `joy`, `robot_state_publisher`, and `imu_filter_madgwick`. Install `foxglove_bridge` if you want the Foxglove connection.

The simulation launch uses Gazebo Classic 11 paths and requires `gazebo_ros` and `libuuv_underwater_object_ros_plugin.so`. A validated OS/ROS version and complete dependency-installation procedure are still missing.

`src/Plankton` and `src/thruster_manager` are Git links without a `.gitmodules` file. Their source URLs need to be restored before these dependencies can be fetched from a fresh clone. Prepare those sources and the hydrodynamics plugin before running the full simulation. The system launch starts `manual_thruster_allocator`; `thruster_manager` is not started.

### Build

With ROS 2 and the dependencies available:

```bash
git clone https://github.com/Exusiai-R/ProjectAbyss.git
cd ProjectAbyss
# Source your installed ROS 2 environment first.
colcon build --symlink-install --packages-select \
  abyss_base abyss_bringup abyss_control abyss_description \
  abyss_filter abyss_thruster_test
source install/setup.bash
```

This builds the six project packages. Install external runtime plugins separately.

### Simulation

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true
```

With Foxglove installed:

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true foxglove:=true
```

The launch starts `gzserver` without the Gazebo GUI and bridges simulated sensor messages into the controller's topics. The repository does not include a simulation-to-hardware performance comparison.

### Hardware

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=false
```

Hardware operation requires compatible lower-controller firmware and UDP telemetry. The driver listens on port `8888`, learns the robot endpoint from incoming packets, and starts with motor hold enabled. Before releasing hold, check the vehicle's channel order, motor directions, neutral PWM, and controller settings.

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `sim` | `false` | Use Gazebo instead of the UDP hardware path |
| `foxglove` | `false` | Start `foxglove_bridge` |
| `use_magnetometer` | `false` | Include magnetometer input in hardware Madgwick filtering |
| `control_config` | Installed `basic_depth_control.yaml` | Control and selected node parameters |

Set `sim:=true` explicitly when running simulation. Edit [`basic_depth_control.yaml`](src/abyss_bringup/config/basic_depth_control.yaml) for control settings. The simulation bridge's launch file passes only `use_sim_time`; it does not load that node's YAML entries.

## Tests

The [PWM link-test suite](src/abyss_thruster_test/test/test_thruster_link_tester.py) has six tests for packet order, input normalization, YAML parsing, PWM bounds, neutral commands, and dry-run behavior. Install `pytest` and PyYAML, then run from the repository root:

```bash
PYTHONPATH=src/abyss_thruster_test \
python3 -m pytest -q \
  -c src/abyss_thruster_test/pytest.ini \
  src/abyss_thruster_test/test/test_thruster_link_tester.py
```

[Thruster test records](thruster_test_results) contain manual commissioning observations. The [direction-check report](thruster_test_results/thruster_test_summary_20260601_230636.md) and its [CSV](thruster_test_results/thruster_test_20260601_230636.csv) record two observations per motor and flag possible reversals on m3 and m6. Recheck directions after hardware changes.

These records cover motor direction, and the automated tests cover protocol and configuration behavior. Depth-control accuracy and step response have not been measured in the linked records.

## Visualization and parameter tuning

Import a layout from [`src/abyss_bringup/foxglove`](src/abyss_bringup/foxglove) into Foxglove. The [Abyss Parameter Tuner](src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner/README.md) has sliders for controller, gamepad, and communication parameters. Nodes can reject invalid parameter updates.

To build the optional extension in a compatible Node.js/npm environment:

```bash
cd src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner
npm ci
npm run build
npm run package
```

## Dependencies and license

The `abyss_*` packages use ROS 2, Gazebo ROS plugins, Madgwick filtering, and Foxglove. External source setup is described under Dependencies.

There is no top-level license file. Check each package's declaration and third-party terms before reuse or redistribution. The Foxglove extension declares `UNLICENSED`.

