#!/usr/bin/env python3
import json
from pathlib import Path

from foxglove.layouts import (
    DataSourceInfoPanel,
    GaugeConfig,
    GaugePanel,
    Layout,
    LogConfig,
    LogPanel,
    MarkdownConfig,
    MarkdownPanel,
    ParametersPanel,
    PlotConfig,
    PlotPanel,
    PlotSeries,
    PublishConfig,
    PublishPanel,
    RawMessagesConfig,
    RawMessagesPanel,
    SplitContainer,
    SplitItem,
    StackContainer,
    StackItem,
    TabContainer,
    TabItem,
    TeleopButton,
    TeleopConfig,
    TeleopPanel,
    ThreeDeeConfig,
    ThreeDeePanel,
    TopicGraphPanel,
    TransformTreePanel,
)


OUTPUT = Path(__file__).with_name("abyss_rov_debug.modern.layout.json")


def series(value, label, color):
    return PlotSeries(
        value=value,
        label=label,
        color=color,
        enabled=True,
        timestamp_method="receiveTime",
        show_line=True,
        line_size=1.5,
    )


def plot(title, paths, min_y=None, max_y=None, y_label=None, window=30.0):
    return PlotPanel(
        title=title,
        config=PlotConfig(
            paths=paths,
            x_axis_val="timestamp",
            time_window_mode="sliding",
            following_view_width=window,
            is_synced=True,
            show_legend=True,
            legend_display="top",
            show_plot_values_in_legend=True,
            min_y_value=min_y,
            max_y_value=max_y,
            y_axis_label=y_label,
        ),
    )


def raw(title, topic_path):
    return RawMessagesPanel(
        title=title,
        config=RawMessagesConfig(
            topic_path=topic_path,
            diff_enabled=False,
            default_expanded=False,
            font_size=12,
        ),
    )


def stack(title, panels):
    return StackContainer(
        title=title,
        panels=[StackItem(panel=panel, size=size) for panel, size in panels],
    )


def row(items):
    return SplitContainer(
        direction="row",
        items=[SplitItem(content=content, proportion=proportion) for content, proportion in items],
    )


def col(items):
    return SplitContainer(
        direction="column",
        items=[SplitItem(content=content, proportion=proportion) for content, proportion in items],
    )


def markdown(title, body):
    return MarkdownPanel(title=title, config=MarkdownConfig(markdown=body))


def overview_tab():
    three_d = ThreeDeePanel(
        title="3D / TF",
        config=ThreeDeeConfig(
            fixed_frame="odom",
            follow_tf="base_link",
            follow_mode="follow-pose",
        ),
    )

    depth = plot(
        "Depth: sensor vs EKF",
        [
            series("/abyss/sensor/depth.pose.pose.position.z", "depth sensor", "#4e79a7"),
            series("/abyss/state/odom.pose.pose.position.z", "ekf z", "#f28e2b"),
        ],
        min_y=-5.0,
        max_y=1.0,
        y_label="m",
    )

    attitude = plot(
        "Attitude quaternion from EKF",
        [
            series("/abyss/state/odom.pose.pose.orientation.x", "x", "#59a14f"),
            series("/abyss/state/odom.pose.pose.orientation.y", "y", "#edc948"),
            series("/abyss/state/odom.pose.pose.orientation.z", "z", "#b07aa1"),
            series("/abyss/state/odom.pose.pose.orientation.w", "w", "#4e79a7"),
        ],
        min_y=-1.1,
        max_y=1.1,
        y_label="quaternion",
    )

    wrench = plot(
        "Control wrench",
        [
            series("/abyss/control/wrench.force.x", "Fx", "#4e79a7"),
            series("/abyss/control/wrench.force.y", "Fy", "#59a14f"),
            series("/abyss/control/wrench.force.z", "Fz", "#f28e2b"),
            series("/abyss/control/wrench.torque.z", "Tz", "#e15759"),
        ],
        y_label="N / Nm",
    )

    gauges = stack(
        "Quick gauges",
        [
            (
                GaugePanel(
                    title="EKF depth",
                    config=GaugeConfig(
                        path="/abyss/state/odom.pose.pose.position.z",
                        style="bar",
                        min_value=-5.0,
                        max_value=1.0,
                        color_mode="gradient",
                        gradient=("#59a14f", "#e15759"),
                    ),
                ),
                0.25,
            ),
            (
                GaugePanel(
                    title="Yaw",
                    config=GaugeConfig(
                        path="/abyss/state/odom.twist.twist.angular.z",
                        style="dial",
                        min_value=-2.0,
                        max_value=2.0,
                        tick_interval=0.5,
                        show_ticks=True,
                    ),
                ),
                0.25,
            ),
            (ParametersPanel(title="Live parameters"), 0.5),
        ],
    )

    return row(
        [
            (three_d, 1.3),
            (col([(depth, 1), (attitude, 1), (wrench, 1)]), 1.4),
            (gauges, 0.8),
        ]
    )


def tuning_tab():
    guide = markdown(
        "Tuning guide",
        "\n".join(
            [
                "# Abyss live tuning",
                "",
                "Use the Parameters panel to edit these nodes at runtime:",
                "",
                "- `/pid_controller`: `kp_*`, `ki_*`, `kd_*`",
                "- `/abyss_ekf_node`: `Q`, `R_depth`, `R_imu`",
                "- `/abyss_gamepad_teleop`: deadzone, axis mapping, velocity scale, depth step",
                "- `/abyss_udp_driver`: magnetic scale and PWM model parameters",
                "- `/abyss_sim_data_bridge`: simulation PWM model and simulated status values",
                "",
                "Suggested workflow: change one parameter, watch the plots for 10-20 seconds, then continue.",
                "",
                "For true slider-to-parameter controls, add a small custom Foxglove extension that calls",
                "`context.setParameter(...)`. This layout keeps the built-in Parameters panel as the safe baseline.",
            ]
        ),
    )

    pid = plot(
        "PID result: wrench",
        [
            series("/abyss/control/wrench.force.x", "Fx", "#4e79a7"),
            series("/abyss/control/wrench.force.y", "Fy", "#59a14f"),
            series("/abyss/control/wrench.force.z", "Fz", "#f28e2b"),
            series("/abyss/control/wrench.torque.x", "Tx", "#76b7b2"),
            series("/abyss/control/wrench.torque.y", "Ty", "#edc948"),
            series("/abyss/control/wrench.torque.z", "Tz", "#e15759"),
        ],
        y_label="N / Nm",
    )

    thrust = plot(
        "Thruster effort",
        [
            series("/abyss/control/thrust.effort[0]", "l1", "#4e79a7"),
            series("/abyss/control/thrust.effort[1]", "l2", "#59a14f"),
            series("/abyss/control/thrust.effort[2]", "s1 / m3 right-front", "#f28e2b"),
            series("/abyss/control/thrust.effort[3]", "s2 / m5 right-rear", "#e15759"),
            series("/abyss/control/thrust.effort[4]", "s3 / m4 left-front", "#b07aa1"),
            series("/abyss/control/thrust.effort[5]", "s4 / m6 left-rear", "#76b7b2"),
        ],
        y_label="N",
    )

    pwm = plot(
        "PWM output",
        [
            series("/abyss/debug/pwm.data[0]", "m1 l1", "#4e79a7"),
            series("/abyss/debug/pwm.data[1]", "m2 l2", "#59a14f"),
            series("/abyss/debug/pwm.data[2]", "m3 s1 right-front", "#f28e2b"),
            series("/abyss/debug/pwm.data[3]", "m4 s3 left-front", "#b07aa1"),
            series("/abyss/debug/pwm.data[4]", "m5 s2 right-rear", "#e15759"),
            series("/abyss/debug/pwm.data[5]", "m6 s4 left-rear", "#76b7b2"),
        ],
        min_y=1000.0,
        max_y=2000.0,
        y_label="us",
    )

    return row(
        [
            (ParametersPanel(title="Live parameters"), 0.95),
            (col([(guide, 0.75), (pid, 1), (thrust, 1), (pwm, 1)]), 1.55),
        ]
    )


def sensors_tab():
    imu_attitude = plot(
        "IMU orientation quaternion",
        [
            series("/abyss/sensor/imu.orientation.x", "x", "#59a14f"),
            series("/abyss/sensor/imu.orientation.y", "y", "#edc948"),
            series("/abyss/sensor/imu.orientation.z", "z", "#b07aa1"),
            series("/abyss/sensor/imu.orientation.w", "w", "#4e79a7"),
        ],
        min_y=-1.1,
        max_y=1.1,
        y_label="quaternion",
    )

    imu_motion = plot(
        "IMU accel and gyro",
        [
            series("/abyss/sensor/imu.linear_acceleration.x", "ax", "#4e79a7"),
            series("/abyss/sensor/imu.linear_acceleration.y", "ay", "#59a14f"),
            series("/abyss/sensor/imu.linear_acceleration.z", "az", "#f28e2b"),
            series("/abyss/sensor/imu.angular_velocity.x", "gx", "#76b7b2"),
            series("/abyss/sensor/imu.angular_velocity.y", "gy", "#edc948"),
            series("/abyss/sensor/imu.angular_velocity.z", "gz", "#e15759"),
        ],
        y_label="m/s2 / rad/s",
    )

    mag = plot(
        "Magnetometer",
        [
            series("/abyss/sensor/mag.magnetic_field.x", "mx", "#4e79a7"),
            series("/abyss/sensor/mag.magnetic_field.y", "my", "#59a14f"),
            series("/abyss/sensor/mag.magnetic_field.z", "mz", "#f28e2b"),
        ],
        y_label="T",
    )

    status = plot(
        "Status slots",
        [
            series("/abyss/sensor/status.data[0]", "temp", "#4e79a7"),
            series("/abyss/sensor/status.data[1]", "status", "#59a14f"),
            series("/abyss/sensor/status.data[2]", "mag x slot", "#f28e2b"),
            series("/abyss/sensor/status.data[3]", "mag y slot", "#e15759"),
            series("/abyss/sensor/status.data[4]", "mag z slot", "#b07aa1"),
            series("/abyss/sensor/status.data[5]", "depth slot", "#76b7b2"),
            series("/abyss/sensor/status.data[6]", "s5", "#edc948"),
        ],
        y_label="raw",
    )

    return row(
        [
            (col([(imu_attitude, 1), (imu_motion, 1), (mag, 1), (status, 1)]), 1.6),
            (
                stack(
                    "Raw sensor messages",
                    [
                        (raw("IMU", "/abyss/sensor/imu"), 0.25),
                        (raw("Raw IMU", "/abyss/sensor/imu_raw"), 0.25),
                        (raw("Mag", "/abyss/sensor/mag"), 0.2),
                        (raw("Depth", "/abyss/sensor/depth"), 0.2),
                        (raw("Status", "/abyss/sensor/status"), 0.2),
                    ],
                ),
                0.8,
            ),
        ]
    )


def control_tab():
    joy = plot(
        "Joystick axes",
        [
            series("/joy.axes[0]", "axis0", "#4e79a7"),
            series("/joy.axes[1]", "axis1", "#59a14f"),
            series("/joy.axes[3]", "axis3", "#f28e2b"),
            series("/joy.axes[7]", "dpad heave", "#e15759"),
        ],
        min_y=-1.1,
        max_y=1.1,
    )

    cmd = plot(
        "Commanded velocity and target depth",
        [
            series("/abyss/cmd/vel.linear.x", "vx cmd", "#4e79a7"),
            series("/abyss/cmd/vel.linear.y", "vy cmd", "#59a14f"),
            series("/abyss/cmd/vel.angular.z", "yaw rate cmd", "#f28e2b"),
            series("/abyss/cmd/pose.pose.position.z", "target z", "#e15759"),
        ],
    )

    teleop = TeleopPanel(
        title="Keyboard teleop to /abyss/cmd/vel",
        config=TeleopConfig(
            topic="/abyss/cmd/vel",
            publish_rate=10.0,
            up_button=TeleopButton(field="linear.x", value=0.4),
            down_button=TeleopButton(field="linear.x", value=-0.4),
            left_button=TeleopButton(field="linear.y", value=0.4),
            right_button=TeleopButton(field="linear.y", value=-0.4),
            stop_button=TeleopButton(field="linear.x", value=0.0),
            auto_send_stop_on_release=True,
        ),
    )

    zero_vel = PublishPanel(
        title="Publish zero velocity",
        config=PublishConfig(
            topic_name="/abyss/cmd/vel",
            datatype="geometry_msgs/msg/Twist",
            button_text="Zero velocity",
            button_color="#e15759",
            value=json.dumps(
                {
                    "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
                },
                indent=2,
            ),
        ),
    )

    hold_depth = PublishPanel(
        title="Publish target depth -0.5m",
        config=PublishConfig(
            topic_name="/abyss/cmd/pose",
            datatype="geometry_msgs/msg/PoseStamped",
            button_text="Depth -0.5 m",
            button_color="#4e79a7",
            value=json.dumps(
                {
                    "header": {"frame_id": "odom"},
                    "pose": {
                        "position": {"x": 0.0, "y": 0.0, "z": -0.5},
                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                    },
                },
                indent=2,
            ),
        ),
    )

    return row(
        [
            (col([(joy, 1), (cmd, 1), (teleop, 1)]), 1.4),
            (
                stack(
                    "Command tools and raw messages",
                    [
                        (zero_vel, 0.25),
                        (hold_depth, 0.25),
                        (raw("Joy", "/joy"), 0.25),
                        (raw("Cmd vel", "/abyss/cmd/vel"), 0.25),
                        (raw("Cmd pose", "/abyss/cmd/pose"), 0.25),
                        (raw("Thrust", "/abyss/control/thrust"), 0.25),
                    ],
                ),
                0.9,
            ),
        ]
    )


def topology_tab():
    return row(
        [
            (TopicGraphPanel(title="Topic graph"), 1),
            (
                col(
                    [
                        (TransformTreePanel(title="TF tree"), 1),
                        (
                            LogPanel(
                                title="ROS logs",
                                config=LogConfig(
                                    topic_to_render="/rosout",
                                    min_log_level=2,
                                    search_terms=[
                                        "/abyss",
                                        "udp",
                                        "ekf",
                                        "thruster",
                                        "gazebo",
                                    ],
                                ),
                            ),
                            1,
                        ),
                        (DataSourceInfoPanel(title="Data source"), 0.75),
                    ]
                ),
                1,
            ),
        ]
    )


def make_layout():
    return Layout(
        variables={
            "depth_target": -0.5,
            "plot_window_sec": 30.0,
        },
        content=TabContainer(
            selected_tab_index=0,
            tabs=[
                TabItem(title="Overview", content=overview_tab()),
                TabItem(title="Live Tuning", content=tuning_tab()),
                TabItem(title="Sensors", content=sensors_tab()),
                TabItem(title="Control", content=control_tab()),
                TabItem(title="Topology", content=topology_tab()),
            ],
        ),
    )


def main():
    data = json.loads(make_layout().to_json())
    OUTPUT.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n")
    print(OUTPUT)


if __name__ == "__main__":
    main()
