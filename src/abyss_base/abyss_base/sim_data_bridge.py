#!/usr/bin/env python3
import math
from copy import deepcopy

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray, Int16MultiArray


class SimDataBridgeNode(Node):
    def __init__(self):
        super().__init__('abyss_sim_data_bridge')

        self.imu_pub = self.create_publisher(Imu, '/abyss/sensor/imu', 10)
        self.depth_pub = self.create_publisher(Odometry, '/abyss/sensor/depth', 10)
        self.status_pub = self.create_publisher(Float32MultiArray, '/abyss/sensor/status', 10)
        self.debug_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/debug/pwm', 10)

        self.create_subscription(Imu, '/abyss/imu/data_raw', self.imu_cb, 10)
        self.create_subscription(Odometry, '/abyss/depth/data_raw', self.depth_cb, 10)
        self.create_subscription(JointState, '/abyss/control/thrust', self.thrust_cb, 10)

        self.motor_names = [
            'thruster_l1',
            'thruster_l2',
            'thruster_s1',
            'thruster_s2',
            'thruster_s3',
            'thruster_s4',
        ]
        self.force_data = [0.0] * len(self.motor_names)
        self.current_depth = 0.0
        self.sim_temperature = 25.0
        self.sim_status = 0.0
        self.sim_magnetic_field = [0.0, 0.0, 0.0]

        self.create_timer(0.02, self.publish_pwm)
        self.create_timer(0.05, self.publish_status)

        self.get_logger().info(
            'Sim data bridge started: Gazebo raw topics are mirrored to hardware-compatible topics.'
        )

    def imu_cb(self, msg):
        imu_msg = deepcopy(msg)
        if not imu_msg.header.frame_id:
            imu_msg.header.frame_id = 'imu_link'
        self.imu_pub.publish(imu_msg)

    def depth_cb(self, msg):
        self.current_depth = float(msg.pose.pose.position.z)

        odom_msg = Odometry()
        odom_msg.header.stamp = msg.header.stamp
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position.z = self.current_depth
        self.depth_pub.publish(odom_msg)

    def thrust_cb(self, msg):
        if len(msg.effort) < len(msg.name):
            self.get_logger().warn(
                f'JointState effort length is shorter than name length: '
                f'name={len(msg.name)}, effort={len(msg.effort)}. Frame ignored.'
            )
            return

        for i, name in enumerate(msg.name):
            if name in self.motor_names:
                self.force_data[self.motor_names.index(name)] = msg.effort[i]

    def publish_status(self):
        status_msg = Float32MultiArray()
        status_msg.data = [
            self.sim_temperature,
            self.sim_status,
            self.sim_magnetic_field[0],
            self.sim_magnetic_field[1],
            self.sim_magnetic_field[2],
            self.current_depth,
            0.0,
        ]
        self.status_pub.publish(status_msg)

    def publish_pwm(self):
        pwm_msg = Int16MultiArray()
        pwm_msg.data = [
            self.bldc_force_to_pwm(self.force_data[0]),
            self.bldc_force_to_pwm(self.force_data[1]),
            self.dc_force_to_pwm(self.force_data[2]),
            self.dc_force_to_pwm(self.force_data[3]),
            self.dc_force_to_pwm(self.force_data[4]),
            self.dc_force_to_pwm(self.force_data[5]),
        ]
        self.debug_pwm_pub.publish(pwm_msg)

    def bldc_force_to_pwm(self, force):
        if abs(force) < 0.05:
            return 1500
        deadband = 25
        k_coef = 73.0
        sign = 1.0 if force > 0 else -1.0
        pwm = 1500 + (sign * deadband) + (sign * k_coef * math.sqrt(abs(force)))
        return int(max(min(pwm, 1900), 1100))

    def dc_force_to_pwm(self, force):
        if abs(force) < 0.02:
            return 1500
        deadband = 30
        force = max(min(force, 2.45), -1.5)
        if force > 0:
            pwm = 1500 + deadband + 236.0 * math.sqrt(force)
        else:
            pwm = 1500 - deadband - 280.0 * math.sqrt(abs(force))
        return int(max(min(pwm, 1900), 1100))


def main(args=None):
    rclpy.init(args=args)
    node = SimDataBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
