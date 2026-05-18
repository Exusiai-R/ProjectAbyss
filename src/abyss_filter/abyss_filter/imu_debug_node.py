#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Float32


def quaternion_to_euler(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 1e-9:
        return None

    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


def vector_norm(vec):
    return math.sqrt(vec.x * vec.x + vec.y * vec.y + vec.z * vec.z)


class ImuDebugNode(Node):
    def __init__(self):
        super().__init__('abyss_imu_debug_node')

        self.create_subscription(Imu, '/abyss/sensor/imu_raw', self.imu_raw_cb, 10)
        self.create_subscription(Imu, '/abyss/sensor/imu', self.imu_cb, 10)
        self.create_subscription(MagneticField, '/abyss/sensor/mag', self.mag_cb, 10)
        self.create_subscription(Odometry, '/abyss/state/odom', self.odom_cb, 10)

        self.imu_rpy_pub = self.create_publisher(
            Vector3Stamped,
            '/abyss/debug/imu_rpy_deg',
            10,
        )
        self.ekf_rpy_pub = self.create_publisher(
            Vector3Stamped,
            '/abyss/debug/ekf_rpy_deg',
            10,
        )
        self.mag_norm_pub = self.create_publisher(Float32, '/abyss/debug/mag_norm', 10)

        self.last_raw_stamp = None
        self.get_logger().info(
            'IMU debug node started: publishing filtered/EKF RPY and magnetic field norm.'
        )

    def imu_raw_cb(self, msg):
        self.last_raw_stamp = msg.header.stamp

    def imu_cb(self, msg):
        self.publish_rpy(msg.header, msg.orientation, self.imu_rpy_pub)

    def odom_cb(self, msg):
        self.publish_rpy(msg.header, msg.pose.pose.orientation, self.ekf_rpy_pub)

    def mag_cb(self, msg):
        out = Float32()
        out.data = float(vector_norm(msg.magnetic_field))
        self.mag_norm_pub.publish(out)

    def publish_rpy(self, header, quaternion, publisher):
        rpy = quaternion_to_euler(quaternion)
        if rpy is None:
            return

        out = Vector3Stamped()
        out.header = header
        out.vector.x = math.degrees(rpy[0])
        out.vector.y = math.degrees(rpy[1])
        out.vector.z = math.degrees(rpy[2])
        publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuDebugNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
