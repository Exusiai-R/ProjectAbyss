#!/usr/bin/env python3
import json
from pathlib import Path


OUTPUT = Path(__file__).with_name("abyss_rov_debug.layout.json")


def split(direction, first, second, split_percentage=50):
    return {
        "direction": direction,
        "first": first,
        "second": second,
        "splitPercentage": split_percentage,
    }


def plot(panel_id, paths, min_y="", max_y=""):
    def path_config(path):
        if isinstance(path, dict):
            return {
                "enabled": True,
                "timestampMethod": "receiveTime",
                **path,
            }
        return {
            "value": path,
            "enabled": True,
            "timestampMethod": "receiveTime",
        }

    return {
        "paths": [path_config(path) for path in paths],
        "minYValue": min_y,
        "maxYValue": max_y,
        "showLegend": True,
        "xAxisVal": "timestamp",
        "isSynced": True,
        "followingViewWidth": 30,
        "legendDisplay": "top",
        "showPlotValuesInLegend": True,
        "sidebarDimension": 240,
        "panelTitle": panel_id,
    }


def raw(topic_path):
    return {
        "topicPath": topic_path,
        "diffTopicPath": "",
        "diffMethod": "custom",
        "diffEnabled": False,
        "showFullMessageForDiff": False,
        "defaultExpanded": False,
        "fontSize": 12,
    }


def series(value, label, color):
    return {
        "value": value,
        "label": label,
        "color": color,
    }


def publish(topic_name, datatype, value, button_text, color):
    return {
        "topicName": topic_name,
        "datatype": datatype,
        "buttonText": button_text,
        "buttonColor": color,
        "advancedView": True,
        "value": json.dumps(value, indent=2),
    }


left_tools = split(
    "column",
    "Markdown!scene_note",
    split(
        "column",
        "Parameters!live_parameters",
        split(
            "column",
            "RawMessages!raw_state",
            split(
                "row",
                "Publish!zero_velocity",
                "RawMessages!rosout",
                45,
            ),
            55,
        ),
        55,
    ),
    30,
)

state_plots = split(
    "row",
    split(
        "row",
        "Plot!depth",
        "Plot!attitude",
        50,
    ),
    split(
        "row",
        "Plot!imu_rpy",
        "Plot!ekf_rpy",
        50,
    ),
    50,
)

imu_plots = split(
    "row",
    split(
        "row",
        "Plot!imu_raw_accel",
        "Plot!imu_raw_gyro",
        50,
    ),
    split(
        "row",
        "Plot!imu_filtered_accel",
        "Plot!imu_filtered_gyro",
        50,
    ),
    50,
)

control_plots = split(
    "row",
    split(
        "row",
        "Plot!mag",
        "Plot!control_wrench",
        50,
    ),
    split(
        "row",
        "Plot!thrusters",
        "Plot!pwm",
        50,
    ),
    50,
)

imu_raw_messages = split(
    "row",
    split(
        "row",
        "RawMessages!raw_imu_raw",
        "RawMessages!raw_imu",
        50,
    ),
    split(
        "row",
        "RawMessages!raw_mag",
        split(
            "row",
            "RawMessages!raw_imu_rpy",
            "RawMessages!raw_ekf_rpy",
            50,
        ),
        38,
    ),
    46,
)

right_dashboard = split(
    "column",
    state_plots,
    split(
        "column",
        imu_plots,
        split(
            "column",
            control_plots,
            imu_raw_messages,
            72,
        ),
        44,
    ),
    26,
)

layout = {
    "layout": split("row", left_tools, right_dashboard, 24),
    "savedProps": {
        "Markdown!scene_note": {
            "renderMode": "static",
            "markdown": "\n".join(
                [
                    "# Abyss ROV debug",
                    "",
                    "This import-safe layout only embeds panel types already verified in",
                    "your Foxglove build: `Markdown`, `Parameters`, `RawMessages`,",
                    "`Plot`, and `Publish`.",
                    "",
                    "IMU debug topics:",
                    "",
                    "- `/abyss/debug/imu_rpy_deg`: filtered IMU roll/pitch/yaw in degrees",
                    "- `/abyss/debug/ekf_rpy_deg`: EKF roll/pitch/yaw in degrees",
                    "- `/abyss/debug/mag_norm`: magnetic field norm",
                    "",
                    "Parameter sliders:",
                    "",
                    "1. Build/install `foxglove/extensions/abyss_parameter_tuner`",
                    "2. Add panel -> `Abyss Parameter Tuner`",
                    "3. Keep this `Parameters` panel open to confirm ROS writes",
                    "",
                    "3D panel is still manual because imported legacy JSON 3D panel",
                    "type names are rejected by recent Foxglove builds:",
                    "",
                    "1. Add panel -> 3D",
                    "2. Fixed frame: `odom`",
                    "3. Display/follow frame: `base_link`",
                    "4. Enable `/tf`, `/tf_static`, and `/abyss/state/odom` if shown",
                    "",
                    "Then save the layout inside Foxglove.",
                ]
            ),
        },
        "Parameters!live_parameters": {},
        "RawMessages!raw_state": raw("/abyss/state/odom"),
        "RawMessages!raw_imu_raw": raw("/abyss/sensor/imu_raw"),
        "RawMessages!raw_imu": raw("/abyss/sensor/imu"),
        "RawMessages!raw_mag": raw("/abyss/sensor/mag"),
        "RawMessages!raw_imu_rpy": raw("/abyss/debug/imu_rpy_deg"),
        "RawMessages!raw_ekf_rpy": raw("/abyss/debug/ekf_rpy_deg"),
        "Plot!depth": plot(
            "Depth",
            [
                "/abyss/sensor/depth.pose.pose.position.z",
                "/abyss/state/odom.pose.pose.position.z",
                "/abyss/cmd/pose.pose.position.z",
            ],
            -5,
            1,
        ),
        "Plot!attitude": plot(
            "Attitude quaternion",
            [
                "/abyss/state/odom.pose.pose.orientation.x",
                "/abyss/state/odom.pose.pose.orientation.y",
                "/abyss/state/odom.pose.pose.orientation.z",
                "/abyss/state/odom.pose.pose.orientation.w",
                "/abyss/sensor/imu.orientation.x",
                "/abyss/sensor/imu.orientation.y",
                "/abyss/sensor/imu.orientation.z",
                "/abyss/sensor/imu.orientation.w",
            ],
            -1.1,
            1.1,
        ),
        "Plot!imu_rpy": plot(
            "Filtered IMU RPY deg",
            [
                "/abyss/debug/imu_rpy_deg.vector.x",
                "/abyss/debug/imu_rpy_deg.vector.y",
                "/abyss/debug/imu_rpy_deg.vector.z",
            ],
            -180,
            180,
        ),
        "Plot!ekf_rpy": plot(
            "EKF RPY deg",
            [
                "/abyss/debug/ekf_rpy_deg.vector.x",
                "/abyss/debug/ekf_rpy_deg.vector.y",
                "/abyss/debug/ekf_rpy_deg.vector.z",
            ],
            -180,
            180,
        ),
        "Plot!imu_raw_accel": plot(
            "IMU raw accel",
            [
                "/abyss/sensor/imu_raw.linear_acceleration.x",
                "/abyss/sensor/imu_raw.linear_acceleration.y",
                "/abyss/sensor/imu_raw.linear_acceleration.z",
                "/abyss/imu/data_raw.linear_acceleration.x",
                "/abyss/imu/data_raw.linear_acceleration.y",
                "/abyss/imu/data_raw.linear_acceleration.z",
            ],
            -20,
            20,
        ),
        "Plot!imu_raw_gyro": plot(
            "IMU raw gyro",
            [
                "/abyss/sensor/imu_raw.angular_velocity.x",
                "/abyss/sensor/imu_raw.angular_velocity.y",
                "/abyss/sensor/imu_raw.angular_velocity.z",
                "/abyss/imu/data_raw.angular_velocity.x",
                "/abyss/imu/data_raw.angular_velocity.y",
                "/abyss/imu/data_raw.angular_velocity.z",
            ],
            -5,
            5,
        ),
        "Plot!imu_filtered_accel": plot(
            "IMU filtered accel",
            [
                "/abyss/sensor/imu.linear_acceleration.x",
                "/abyss/sensor/imu.linear_acceleration.y",
                "/abyss/sensor/imu.linear_acceleration.z",
            ],
            -20,
            20,
        ),
        "Plot!imu_filtered_gyro": plot(
            "IMU filtered gyro",
            [
                "/abyss/sensor/imu.angular_velocity.x",
                "/abyss/sensor/imu.angular_velocity.y",
                "/abyss/sensor/imu.angular_velocity.z",
            ],
            -5,
            5,
        ),
        "Plot!mag": plot(
            "Magnetic field",
            [
                "/abyss/sensor/mag.magnetic_field.x",
                "/abyss/sensor/mag.magnetic_field.y",
                "/abyss/sensor/mag.magnetic_field.z",
                "/abyss/debug/mag_norm.data",
                "/abyss/sensor/status.data[2]",
                "/abyss/sensor/status.data[3]",
                "/abyss/sensor/status.data[4]",
            ],
        ),
        "Plot!control_wrench": plot(
            "Control wrench",
            [
                "/abyss/control/wrench.force.x",
                "/abyss/control/wrench.force.y",
                "/abyss/control/wrench.force.z",
                "/abyss/control/wrench.torque.x",
                "/abyss/control/wrench.torque.y",
                "/abyss/control/wrench.torque.z",
            ],
        ),
        "Plot!thrusters": plot(
            "Thruster effort",
            [
                series("/abyss/control/thrust.effort[0]", "l1", "#4e79a7"),
                series("/abyss/control/thrust.effort[1]", "l2", "#59a14f"),
                series("/abyss/control/thrust.effort[2]", "s1 / m3 right-front", "#f28e2b"),
                series("/abyss/control/thrust.effort[3]", "s2 / m5 right-rear", "#e15759"),
                series("/abyss/control/thrust.effort[4]", "s3 / m4 left-front", "#b07aa1"),
                series("/abyss/control/thrust.effort[5]", "s4 / m6 left-rear", "#76b7b2"),
            ],
        ),
        "Plot!pwm": plot(
            "PWM",
            [
                series("/abyss/debug/pwm.data[0]", "m1 l1", "#4e79a7"),
                series("/abyss/debug/pwm.data[1]", "m2 l2", "#59a14f"),
                series("/abyss/debug/pwm.data[2]", "m3 s1 right-front", "#f28e2b"),
                series("/abyss/debug/pwm.data[3]", "m4 s3 left-front", "#b07aa1"),
                series("/abyss/debug/pwm.data[4]", "m5 s2 right-rear", "#e15759"),
                series("/abyss/debug/pwm.data[5]", "m6 s4 left-rear", "#76b7b2"),
            ],
            1000,
            2000,
        ),
        "Publish!zero_velocity": publish(
            "/abyss/cmd/vel",
            "geometry_msgs/msg/Twist",
            {
                "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            },
            "Zero velocity",
            "#e15759",
        ),
        "RawMessages!rosout": raw("/rosout"),
    },
    "globalVariables": {
        "depth_target": -0.5,
    },
    "userNodes": {},
    "linkedGlobalVariables": [],
    "playbackConfig": {
        "speed": 1,
    },
}


def main():
    OUTPUT.write_text(json.dumps(layout, indent=2, ensure_ascii=False) + "\n")
    print(OUTPUT)


if __name__ == "__main__":
    main()
