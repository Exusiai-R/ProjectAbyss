# Abyss Parameter Tuner

Foxglove extension panel for live tuning Project Abyss ROS2 parameters with
sliders. The panel calls `context.setParameter()` with the same fully qualified
parameter names shown by the Foxglove Parameters panel.

## Panels

- `Abyss Parameter Tuner`

## Tuned Parameters

- `/pid_controller.kp_*`, `/pid_controller.ki_*`, `/pid_controller.kd_*`
- `/abyss_ekf_node.Q`, `/abyss_ekf_node.R_depth`, `/abyss_ekf_node.R_imu`
- `/abyss_gamepad_teleop.deadzone`, axis mapping, velocity scales, depth limits,
  and depth step
- `/abyss_udp_driver.magnetic_field_scale` and PWM conversion parameters. The
  default scale is `1e-6` because the lower controller reports magnetometer
  values in microtesla and ROS `sensor_msgs/MagneticField` uses tesla.
- `/abyss_sim_data_bridge` simulated status, magnetic field, and PWM conversion
  parameters

## Build

Foxglove currently documents Node.js 14+ as the minimum for extension authoring.
This extension follows the current `create-foxglove-extension` package layout.

```bash
cd src/abyss_bringup/foxglove/extensions/abyss_parameter_tuner
npm install
npm run build
npm run package
```

For local development you can also run:

```bash
npm run local-install
```

Then open Foxglove, add the `Abyss Parameter Tuner` panel, and keep the built-in
Parameters panel open to verify accepted ROS parameter writes. `npm run package`
produces a `.foxe` file for manual import/distribution.

If a slider write violates a node-side validation rule, the ROS parameter update
will be rejected by that node. Move dependent PWM bounds in a valid order, for
example keep `pwm_min < pwm_neutral < pwm_max`.
