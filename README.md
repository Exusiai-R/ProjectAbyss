# Project Abyss

ROS 2 control and integration software for a six-thruster underwater robot, developed as a **2026 course project at Hunan University**.

The project brings together manual horizontal control, closed-loop depth control, underwater simulation, and live telemetry. This repository contains the ROS 2 workspace and engineering test records maintained by Ran Zhang.

[简体中文](README.zh-CN.md)

## What is implemented

| Component | Current implementation |
| --- | --- |
| Hardware communication | UDP telemetry and PWM commands; IMU, depth, status, claw, and auxiliary channels |
| Operator control | Gamepad commands, direct horizontal PWM, depth setpoints, and motor-hold control |
| Depth control | Single-loop and cascaded PID modes, buoyancy feedforward, and bounded thrust allocation |
| State feedback | Madgwick orientation on hardware; depth measurements with filtered vertical velocity and IMU-assisted depth prediction |
| Simulation | Gazebo Classic model, underwater hydrodynamics plugin integration, sensor bridging, and thruster-force commands |
| Inspection | Foxglove layouts, a custom parameter-tuning panel, and a standalone PWM link-test tool |

The supplied configuration selects **cascaded depth control**. Four vertical thrusters share the depth force; the two horizontal thrusters receive direct gamepad PWM on hardware. Although the allocator has additional mixing options, the supplied surge, yaw, roll, and pitch mixing scales are zero. A pitch-control term is enabled in the controller configuration but has zero allocation scale.

The state node publishes depth and orientation with `x`, `y`, `vx`, and `vy` held at zero. This snapshot does not implement full-position EKF localization or autonomous navigation. Computer-vision modules are outside the current repository contents.

## System organization

| Layer | Source | Responsibility |
| --- | --- | --- |
| Hardware / simulation | [`abyss_base`](src/abyss_base) | UDP transport, simulated telemetry, and Gazebo force translation |
| State feedback | [`abyss_filter`](src/abyss_filter) | Depth/orientation state and TF publication |
| Control | [`abyss_control`](src/abyss_control) | Gamepad input, PID control, and manual thrust mixing |
| Robot model | [`abyss_description`](src/abyss_description) | URDF, meshes, Gazebo world, and simulation launch |
| Integration | [`abyss_bringup`](src/abyss_bringup) | System launch, configuration, and Foxglove tooling |
| Link checks | [`abyss_thruster_test`](src/abyss_thruster_test) | PWM configuration, packet generation, and dry-run checks |

The feedback path is sensor input → state publication → controller → thrust allocator → hardware or simulator. Gamepad horizontal PWM uses a separate hardware command path.

Key interfaces:

| ROS topic | Purpose |
| --- | --- |
| `/abyss/sensor/imu`, `/abyss/sensor/depth` | Orientation and depth inputs |
| `/abyss/state/odom` | State used by the controller |
| `/abyss/cmd/pose` | Requested depth |
| `/abyss/control/wrench` | Controller force/torque output |
| `/abyss/control/thrust` | Named thruster commands |
| `/abyss/cmd/horizontal_pwm` | Direct hardware horizontal control |

## Start with a hardware-free check

The PWM tool can be inspected without ROS or a connected robot. It requires Python 3 and PyYAML. From the repository root:

```bash
python3 src/abyss_thruster_test/abyss_thruster_test/thruster_link_tester.py \
  --config src/abyss_thruster_test/config/pwm_sequence.yaml \
  --dry-run
```

`--dry-run` prints the command without opening a UDP socket. The supplied YAML contains non-neutral PWM values and disables the arm prompt, so keep this flag for an initial inspection. A hardware test requires a configuration checked against the connected robot.

## ROS 2 setup and launch

### Dependencies and current setup gap

The workspace uses Python 3, ROS 2, `colcon`, the standard ROS message packages, `tf2_ros`, and ROS launch utilities. Runtime components also include `joy`, `robot_state_publisher`, and `imu_filter_madgwick`; `foxglove_bridge` is optional when launching without Foxglove.

Simulation targets **Gazebo Classic 11** paths and requires `gazebo_ros` plus `libuuv_underwater_object_ros_plugin.so`. The repository does not currently record a fully validated OS/ROS distribution and dependency-installation recipe.

Two external source entries, `src/Plankton` and `src/thruster_manager`, are stored as Git links, but their source URLs are absent because `.gitmodules` is missing. A normal clone therefore does not provide a complete external dependency setup. Resolve these sources and the hydrodynamics plugin before attempting the full simulation. The current system launch uses `manual_thruster_allocator`; it does not launch `thruster_manager`.

### Build the project packages

After preparing a compatible ROS 2 environment and the dependencies above:

```bash
git clone https://github.com/Exusiai-R/ProjectAbyss.git
cd ProjectAbyss
# Source your installed ROS 2 environment first.
colcon build --symlink-install --packages-select \
  abyss_base abyss_bringup abyss_control abyss_description \
  abyss_filter abyss_thruster_test
source install/setup.bash
```

The build command selects the six project packages. External runtime plugins must be prepared separately.

### Simulation

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true
```

With Foxglove installed:

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=true foxglove:=true
```

The simulation launch starts `gzserver`; it does not start the Gazebo GUI automatically. Sensor messages are bridged into the controller's topic interfaces. This provides an integration path for simulation, without establishing equivalence to real-world performance.

### Hardware

```bash
ros2 launch abyss_bringup core_system.launch.py sim:=false
```

The hardware path requires compatible lower-controller firmware and UDP telemetry. The driver binds port `8888`, learns the robot endpoint from incoming data, and starts with motor hold enabled. Check channel order, direction, neutral PWM, and the controller configuration for the actual vehicle before releasing hold.

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `sim` | `false` | Use Gazebo instead of the UDP hardware path |
| `foxglove` | `false` | Start `foxglove_bridge` |
| `use_magnetometer` | `false` | Include magnetometer input in hardware Madgwick filtering |
| `control_config` | Installed `basic_depth_control.yaml` | Control and selected node parameters |

Always specify `sim:=true` for simulation. The main configuration is [`basic_depth_control.yaml`](src/abyss_bringup/config/basic_depth_control.yaml). The simulation bridge currently receives only `use_sim_time` from its launch file, so YAML entries for that node are not automatically applied.

## Tests and recorded observations

The [PWM link-test suite](src/abyss_thruster_test/test/test_thruster_link_tester.py) contains six tests covering packet order, input normalization, YAML parsing, PWM bounds, neutral commands, and dry-run behavior. With `pytest` and PyYAML installed, run from the repository root:

```bash
PYTHONPATH=src/abyss_thruster_test \
python3 -m pytest -q \
  -c src/abyss_thruster_test/pytest.ini \
  src/abyss_thruster_test/test/test_thruster_link_tester.py
```

The repository includes [thruster test records](thruster_test_results). One [recorded direction check](thruster_test_results/thruster_test_summary_20260601_230636.md), with its [CSV](thruster_test_results/thruster_test_20260601_230636.csv), contains two observations per motor and flags possible direction reversals on channels m3 and m6. These are historical commissioning observations; they do not establish the direction of a later hardware setup or quantify depth-control accuracy.

The automated suite checks protocol and configuration behavior. The linked CSV records manually observed thruster directions; it contains no depth step-response measurements.

## Visualization and parameter tuning

Import one of the layouts under [`src/abyss_bringup/foxglove`](src/abyss_bringup/foxglove) into Foxglove. The [Abyss Parameter Tuner](src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner/README.md) provides sliders for controller, gamepad, and communication parameters. Node-side validation can reject invalid updates.

To build the optional extension in a compatible Node.js/npm environment:

```bash
cd src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner
npm ci
npm run build
npm run package
```

## Attribution and project status

This course-project workspace integrates ROS 2, Gazebo ROS plugins, Madgwick filtering, and Foxglove. External Git-link entries are listed above; their exact source URLs still need to be restored. Project-specific control, communication, and visualization code is organized in the `abyss_*` packages.

The repository has no top-level license file. Package declarations and third-party terms need to be reviewed before reuse or redistribution; the Foxglove extension currently declares `UNLICENSED`. This README does not introduce a new license.

Current maintenance priorities are to restore external dependency metadata, document a validated environment, and publish a reproducible simulation/demo record.
