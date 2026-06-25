#!/usr/bin/env python3
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ThrusterVisualJointStatePublisher(Node):
    def __init__(self):
        super().__init__('abyss_thruster_visual_joint_state_publisher')

        self.declare_parameter('publish_rate', 20.0)  # 螺旋桨可视化 joint_state 发布频率，单位 Hz
        self.declare_parameter('joint_names', [       # 需要归零发布的推进器 joint 名称，必须与 URDF 对齐
            'thruster_s1',                            # 垂推 s1 可视化关节
            'thruster_s2',                            # 垂推 s2 可视化关节
            'thruster_s3',                            # 垂推 s3 可视化关节
            'thruster_s4',                            # 垂推 s4 可视化关节
            'thruster_l1',                            # 水平推进 l1 可视化关节
            'thruster_l2',                            # 水平推进 l2 可视化关节
        ])

        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.joint_names = [
            str(name)
            for name in self.get_parameter('joint_names').value
        ]
        self.add_on_set_parameters_callback(self.on_param_update)
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish)

        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.get_logger().info(
            'Thruster visual joint state publisher started with zero positions.'
        )

    def on_param_update(self, params):
        next_publish_rate = self.publish_rate
        next_joint_names = self.joint_names

        for param in params:
            if param.name == 'publish_rate':
                try:
                    value = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate must be numeric',
                    )

                if not math.isfinite(value) or value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate must be finite and > 0.0',
                    )
                next_publish_rate = value
            elif param.name == 'joint_names':
                try:
                    value = [str(name) for name in param.value]
                except TypeError:
                    return SetParametersResult(
                        successful=False,
                        reason='joint_names must be a string array',
                    )

                if not value or any(not name for name in value):
                    return SetParametersResult(
                        successful=False,
                        reason='joint_names must contain non-empty names',
                    )
                next_joint_names = value

        if next_publish_rate != self.publish_rate:
            self.timer.cancel()
            self.publish_rate = next_publish_rate
            self.timer = self.create_timer(1.0 / self.publish_rate, self.publish)

        self.joint_names = next_joint_names
        return SetParametersResult(successful=True)

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [0.0] * len(self.joint_names)
        msg.velocity = [0.0] * len(self.joint_names)
        msg.effort = [0.0] * len(self.joint_names)
        self.joint_state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ThrusterVisualJointStatePublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
