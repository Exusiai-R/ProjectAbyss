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
            "RawMessages!debug_summary",
            split("row", "Publish!zero_velocity", "RawMessages!rosout", 45),
            55,
        ),
        55,
    ),
    30,
)

state_plots = split(
    "row",
    split("row", "Plot!depth", "Plot!rpy", 50),
    split("row", "Plot!quaternion", "Plot!mag", 50),
    50,
)

imu_plots = split(
    "row",
    split("row", "Plot!imu_accel", "Plot!imu_gyro", 50),
    split("row", "Plot!wrench", "Plot!thrusters", 50),
    50,
)

right_dashboard = split(
    "column",
    state_plots,
    split("column", imu_plots, split("row", "Plot!pwm", "RawMessages!odom", 50), 68),
    36,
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
                    "This layout follows the simplified Abyss interface.",
                    "",
                    "Primary topics:",
                    "",
                    "- `/abyss/sensors/imu_raw`",
                    "- `/abyss/sensors/imu`",
                    "- `/abyss/sensors/mag`",
                    "- `/abyss/sensors/depth`",
                    "- `/abyss/estimate/odom`",
                    "- `/abyss/actuation/wrench`",
                    "- `/abyss/actuation/thrust`",
                    "- `/abyss/debug/summary`",
                    "",
                    "3D panel remains manual:",
                    "",
                    "1. Add panel -> 3D",
                    "2. Fixed frame: `odom`",
                    "3. Display/follow frame: `base_link`",
                    "4. Enable `/tf`, `/tf_static`, and `/robot_description`",
                ]
            ),
        },
        "Parameters!live_parameters": {},
        "RawMessages!debug_summary": raw("/abyss/debug/summary"),
        "RawMessages!odom": raw("/abyss/estimate/odom"),
        "Plot!depth": plot(
            "Depth",
            [
                "/abyss/debug/summary.depth_m",
                "/abyss/debug/summary.odom.pose.pose.position.z",
                "/abyss/cmd/pose.pose.position.z",
            ],
            -5,
            1,
        ),
        "Plot!rpy": plot(
            "RPY deg",
            [
                "/abyss/debug/summary.imu_rpy_deg.x",
                "/abyss/debug/summary.imu_rpy_deg.y",
                "/abyss/debug/summary.imu_rpy_deg.z",
                "/abyss/debug/summary.ekf_rpy_deg.x",
                "/abyss/debug/summary.ekf_rpy_deg.y",
                "/abyss/debug/summary.ekf_rpy_deg.z",
            ],
            -180,
            180,
        ),
        "Plot!quaternion": plot(
            "Quaternion",
            [
                "/abyss/debug/summary.imu_filtered.orientation.x",
                "/abyss/debug/summary.imu_filtered.orientation.y",
                "/abyss/debug/summary.imu_filtered.orientation.z",
                "/abyss/debug/summary.imu_filtered.orientation.w",
                "/abyss/debug/summary.odom.pose.pose.orientation.x",
                "/abyss/debug/summary.odom.pose.pose.orientation.y",
                "/abyss/debug/summary.odom.pose.pose.orientation.z",
                "/abyss/debug/summary.odom.pose.pose.orientation.w",
            ],
            -1.1,
            1.1,
        ),
        "Plot!mag": plot(
            "Magnetic field",
            [
                "/abyss/debug/summary.magnetic_field.magnetic_field.x",
                "/abyss/debug/summary.magnetic_field.magnetic_field.y",
                "/abyss/debug/summary.magnetic_field.magnetic_field.z",
                "/abyss/debug/summary.mag_norm",
            ],
        ),
        "Plot!imu_accel": plot(
            "IMU accel",
            [
                "/abyss/debug/summary.imu_raw.linear_acceleration.x",
                "/abyss/debug/summary.imu_raw.linear_acceleration.y",
                "/abyss/debug/summary.imu_raw.linear_acceleration.z",
                "/abyss/debug/summary.imu_filtered.linear_acceleration.x",
                "/abyss/debug/summary.imu_filtered.linear_acceleration.y",
                "/abyss/debug/summary.imu_filtered.linear_acceleration.z",
            ],
            -20,
            20,
        ),
        "Plot!imu_gyro": plot(
            "IMU gyro",
            [
                "/abyss/debug/summary.imu_raw.angular_velocity.x",
                "/abyss/debug/summary.imu_raw.angular_velocity.y",
                "/abyss/debug/summary.imu_raw.angular_velocity.z",
                "/abyss/debug/summary.imu_filtered.angular_velocity.x",
                "/abyss/debug/summary.imu_filtered.angular_velocity.y",
                "/abyss/debug/summary.imu_filtered.angular_velocity.z",
            ],
            -5,
            5,
        ),
        "Plot!wrench": plot(
            "Control wrench",
            [
                "/abyss/actuation/wrench.force.x",
                "/abyss/actuation/wrench.force.y",
                "/abyss/actuation/wrench.force.z",
                "/abyss/actuation/wrench.torque.x",
                "/abyss/actuation/wrench.torque.y",
                "/abyss/actuation/wrench.torque.z",
            ],
        ),
        "Plot!thrusters": plot(
            "Thruster effort",
            [
                series("/abyss/debug/summary.thrust_n[0]", "l1", "#4e79a7"),
                series("/abyss/debug/summary.thrust_n[1]", "l2", "#59a14f"),
                series("/abyss/debug/summary.thrust_n[2]", "s1 / m3 right-front", "#f28e2b"),
                series("/abyss/debug/summary.thrust_n[3]", "s3 / m4 left-front", "#b07aa1"),
                series("/abyss/debug/summary.thrust_n[4]", "s2 / m5 right-rear", "#e15759"),
                series("/abyss/debug/summary.thrust_n[5]", "s4 / m6 left-rear", "#76b7b2"),
            ],
        ),
        "Plot!pwm": plot(
            "PWM",
            [
                series("/abyss/debug/summary.pwm_us[0]", "m1 l1", "#4e79a7"),
                series("/abyss/debug/summary.pwm_us[1]", "m2 l2", "#59a14f"),
                series("/abyss/debug/summary.pwm_us[2]", "m3 s1 right-front", "#f28e2b"),
                series("/abyss/debug/summary.pwm_us[3]", "m4 s3 left-front", "#b07aa1"),
                series("/abyss/debug/summary.pwm_us[4]", "m5 s2 right-rear", "#e15759"),
                series("/abyss/debug/summary.pwm_us[5]", "m6 s4 left-rear", "#76b7b2"),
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
