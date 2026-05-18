#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from rcl_interfaces.msg import SetParametersResult

# 导入刚才写的独立数学模块
from .ekf_core import ExtendedKalmanFilter
from .motion_model import motion_function, motion_jacobian
from .measurement_model import h_depth, H_jac_depth, h_imu, H_jac_imu

def euler_to_quaternion(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5); sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5); sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5); sr = math.sin(roll * 0.5)
    return Quaternion(
        w=cr * cp * cy + sr * sp * sy,
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy
    )

def quaternion_to_euler(q):
    sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1 - 2 * (q.x**2 + q.y**2)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2 * (q.w * q.y - q.z * q.x)
    pitch = math.asin(sinp) if abs(sinp) <= 1 else math.copysign(math.pi/2, sinp)
    siny_cosp = 2 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1 - 2 * (q.y**2 + q.z**2)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw

class AUVStateEstimatorNode(Node):
    def __init__(self):
        super().__init__('auv_ekf_node')
        
        self.ekf = ExtendedKalmanFilter(dim_x=12)
        
        self.declare_parameter('Q', 0.05)
        self.declare_parameter('R_depth', 0.1)
        self.declare_parameter('R_imu', 0.1)
        self.q_process = float(self.get_parameter('Q').value)
        self.r_depth = float(self.get_parameter('R_depth').value)
        self.r_imu = float(self.get_parameter('R_imu').value)
        self.update_noise_matrices()
        self.add_on_set_parameters_callback(self.on_param_update)
        
        self.last_time = self.get_clock().now()

        self.create_subscription(Imu, '/abyss/sensor/imu', self.imu_callback, 10)
        self.create_subscription(Odometry, '/abyss/sensor/depth', self.depth_callback, 10)
        
        self.odom_pub = self.create_publisher(Odometry, '/abyss/state/odom', 10)

    def update_noise_matrices(self):
        self.Q = np.eye(12) * self.q_process
        self.R_depth = np.array([[self.r_depth]])
        self.R_imu = np.eye(6) * self.r_imu

    def on_param_update(self, params):
        next_values = {
            'Q': self.q_process,
            'R_depth': self.r_depth,
            'R_imu': self.r_imu,
        }

        for param in params:
            if param.name not in next_values:
                continue

            try:
                value = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be numeric',
                )

            if not math.isfinite(value):
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be finite',
                )

            if param.name == 'Q':
                if value < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='Q must be >= 0.0',
                    )
            elif value <= 0.0:
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be > 0.0',
                )

            next_values[param.name] = value

        self.q_process = next_values['Q']
        self.r_depth = next_values['R_depth']
        self.r_imu = next_values['R_imu']
        self.update_noise_matrices()
        return SetParametersResult(successful=True)

    def depth_callback(self, msg):
        # 1. 触发预测步
        self.do_predict()
        
        # 2. 从 Odometry 中提取带噪声的 Z 轴位置
        noisy_z = msg.pose.pose.position.z
        
        # 3. 构造观测矩阵并更新 EKF
        z = np.array([[noisy_z]])
        self.ekf.update(z, h_depth, H_jac_depth, self.R_depth)
        
        # 4. 发布滤波后的里程计
        self.publish_odom()
        
        # 5. 打印对比日志
        self.get_logger().info(f"Depth -> Noisy Sensor: {noisy_z:.3f} m  |  EKF Filtered: {self.ekf.x[2,0]:.3f} m")

    def imu_callback(self, msg):
        self.do_predict()
        # 提取 IMU 数据并更新
        r, p, y = quaternion_to_euler(msg.orientation)
        gx, gy, gz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
        
        z = np.array([[r], [p], [y], [gx], [gy], [gz]])
        self.ekf.update(z, h_imu, H_jac_imu, self.R_imu)
        self.publish_odom()

    def do_predict(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        if dt > 0:
            self.ekf.predict(motion_function, motion_jacobian, self.Q, dt)
        self.last_time = now

    def publish_odom(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        
        # 填充位置 (x, y, z)
        odom.pose.pose.position.x = self.ekf.x[0,0]
        odom.pose.pose.position.y = self.ekf.x[1,0]
        odom.pose.pose.position.z = self.ekf.x[2,0]
        
        # 填充姿态 (转换为四元数)
        odom.pose.pose.orientation = euler_to_quaternion(self.ekf.x[3,0], self.ekf.x[4,0], self.ekf.x[5,0])
        
        # 填充速度 (u, v, w 和 p, q, r)
        odom.twist.twist.linear.x = self.ekf.x[6,0]
        odom.twist.twist.linear.y = self.ekf.x[7,0]
        odom.twist.twist.linear.z = self.ekf.x[8,0]
        odom.twist.twist.angular.x = self.ekf.x[9,0]
        odom.twist.twist.angular.y = self.ekf.x[10,0]
        odom.twist.twist.angular.z = self.ekf.x[11,0]
        
        # 注意: 工业级还应该填充 odom.pose.covariance，此处略去
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = AUVStateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
