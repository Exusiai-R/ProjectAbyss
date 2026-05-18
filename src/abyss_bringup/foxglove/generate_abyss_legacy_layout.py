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
    return {
        "paths": [
            {
                "value": value,
                "enabled": True,
                "timestampMethod": "receiveTime",
            }
            for value in paths
        ],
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


def publish(topic_name, datatype, value, button_text, color):
    return {
        "topicName": topic_name,
        "datatype": datatype,
        "buttonText": button_text,
        "buttonColor": color,
        "advancedView": True,
        "value": json.dumps(value, indent=2),
    }


layout = {
    "layout": split(
        "row",
        split(
            "column",
            "Markdown!scene_note",
            split(
                "row",
                "Parameters!live_parameters",
                "RawMessages!raw_state",
                55,
            ),
            58,
        ),
        split(
            "column",
            split(
                "row",
                "Plot!depth",
                "Plot!attitude",
                50,
            ),
            split(
                "column",
                split(
                    "row",
                    "Plot!control_wrench",
                    "Plot!thrusters",
                    50,
                ),
                split(
                    "row",
                    "Plot!pwm",
                    split(
                        "column",
                        "Publish!zero_velocity",
                        "RawMessages!rosout",
                        35,
                    ),
                    55,
                ),
                50,
            ),
            35,
        ),
        36,
    ),
    "savedProps": {
        "Markdown!scene_note": {
            "renderMode": "static",
            "markdown": "\n".join(
                [
                    "# 3D panel",
                    "",
                    "This import-safe layout intentionally does not embed a 3D panel,",
                    "because recent Foxglove desktop/web builds reject legacy JSON panel",
                    "type names such as `3D Panel` and `ThreeDee` during file import.",
                    "",
                    "After importing this layout, add it manually:",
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
                "/abyss/control/thrust.effort[0]",
                "/abyss/control/thrust.effort[1]",
                "/abyss/control/thrust.effort[2]",
                "/abyss/control/thrust.effort[3]",
                "/abyss/control/thrust.effort[4]",
                "/abyss/control/thrust.effort[5]",
            ],
        ),
        "Plot!pwm": plot(
            "PWM",
            [
                "/abyss/debug/pwm.data[0]",
                "/abyss/debug/pwm.data[1]",
                "/abyss/debug/pwm.data[2]",
                "/abyss/debug/pwm.data[3]",
                "/abyss/debug/pwm.data[4]",
                "/abyss/debug/pwm.data[5]",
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
