#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, TransformStamped
from rcl_interfaces.msg import SetParametersResult
from tf2_ros import TransformBroadcaster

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

def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))

def quaternion_to_euler(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 1e-9:
        return None

    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm

    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x**2 + y**2)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2 * (w * y - z * x)
    pitch = math.asin(sinp) if abs(sinp) <= 1 else math.copysign(math.pi/2, sinp)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y**2 + z**2)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw

def all_finite(*values):
    return all(math.isfinite(float(value)) for value in values)

class AUVStateEstimatorNode(Node):
    def __init__(self):
        super().__init__('auv_ekf_node')
        
        self.ekf = ExtendedKalmanFilter(dim_x=12)
        
        self.declare_parameter('Q', 0.05)
        self.declare_parameter('R_depth', 0.1)
        self.declare_parameter('R_imu', 0.1)
        self.declare_parameter('max_dt', 0.25)
        self.declare_parameter('dt_warn_period', 5.0)
        self.declare_parameter('publish_tf', True)
        self.q_process = float(self.get_parameter('Q').value)
        self.r_depth = float(self.get_parameter('R_depth').value)
        self.r_imu = float(self.get_parameter('R_imu').value)
        self.max_dt = float(self.get_parameter('max_dt').value)
        self.dt_warn_period = float(self.get_parameter('dt_warn_period').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.update_noise_matrices()
        self.add_on_set_parameters_callback(self.on_param_update)
        
        self.last_time = self.get_clock().now()
        self.last_dt_warn_time = self.last_time
        self.depth_initialized = False
        self.max_abs_depth = 50.0
        self.max_abs_velocity = 20.0
        self.max_abs_rate = 20.0
        self.max_abs_position_xy = 200.0

        self.create_subscription(Imu, '/abyss/sensors/imu', self.imu_callback, 10)
        self.create_subscription(Odometry, '/abyss/sensors/depth', self.depth_callback, 10)
        
        self.odom_pub = self.create_publisher(Odometry, '/abyss/estimate/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

    def update_noise_matrices(self):
        self.Q = np.eye(12) * self.q_process
        self.R_depth = np.array([[self.r_depth]])
        self.R_imu = np.eye(6) * self.r_imu

    def on_param_update(self, params):
        next_values = {
            'Q': self.q_process,
            'R_depth': self.r_depth,
            'R_imu': self.r_imu,
            'max_dt': self.max_dt,
            'dt_warn_period': self.dt_warn_period,
        }
        next_publish_tf = self.publish_tf

        for param in params:
            if param.name == 'publish_tf':
                next_publish_tf = bool(param.value)
                continue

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
            elif param.name == 'max_dt':
                if not 0.001 <= value <= 2.0:
                    return SetParametersResult(
                        successful=False,
                        reason='max_dt must be in [0.001, 2.0]',
                    )
            elif param.name == 'dt_warn_period':
                if value < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='dt_warn_period must be >= 0.0',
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
        self.max_dt = next_values['max_dt']
        self.dt_warn_period = next_values['dt_warn_period']
        self.publish_tf = next_publish_tf
        self.update_noise_matrices()
        return SetParametersResult(successful=True)

    def depth_callback(self, msg):
        # 1. 触发预测步
        self.do_predict()
        
        # 2. 从 Odometry 中提取带噪声的 Z 轴位置
        noisy_z = msg.pose.pose.position.z
        if not math.isfinite(noisy_z):
            self.get_logger().warn('Depth measurement is not finite; frame ignored.')
            return

        if not self.depth_initialized:
            self.ekf.x[2, 0] = noisy_z
            self.depth_initialized = True
        
        # 3. 构造观测矩阵并更新 EKF
        z = np.array([[noisy_z]])
        if not self.ekf.update(z, h_depth, H_jac_depth, self.R_depth):
            self.reset_filter('depth update produced a non-finite state', noisy_z)
            return

        self.wrap_state_angles()
        if not self.enforce_state_limits(noisy_z):
            return
        
        # 4. 发布滤波后的里程计
        self.publish_odom()
        
        # 5. 打印对比日志
        self.get_logger().info(f"Depth -> Noisy Sensor: {noisy_z:.3f} m  |  EKF Filtered: {self.ekf.x[2,0]:.3f} m")

    def imu_callback(self, msg):
        rpy = quaternion_to_euler(msg.orientation)
        if rpy is None:
            self.get_logger().warn('IMU orientation quaternion is invalid; frame ignored.')
            return

        r, p, y = rpy
        gx, gy, gz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
        if not all_finite(r, p, y, gx, gy, gz):
            self.get_logger().warn('IMU measurement contains non-finite values; frame ignored.')
            return

        if abs(math.cos(p)) < 0.05:
            self.get_logger().warn(
                f'IMU pitch is near the Euler singularity ({math.degrees(p):.1f} deg); frame ignored.'
            )
            return

        if max(abs(gx), abs(gy), abs(gz)) > self.max_abs_rate:
            self.get_logger().warn(
                f'IMU angular rate too large: gx={gx:.3f}, gy={gy:.3f}, gz={gz:.3f}; frame ignored.'
            )
            return

        self.do_predict()
        # 提取 IMU 数据并更新
        z = np.array([[r], [p], [y], [gx], [gy], [gz]])
        if not self.ekf.update(z, h_imu, H_jac_imu, self.R_imu, angle_indices=(0, 1, 2)):
            self.reset_filter('IMU update produced a non-finite state')
            return

        self.wrap_state_angles()
        if not self.enforce_state_limits():
            return

        self.publish_odom()

    def do_predict(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        if dt > self.max_dt:
            if self.should_warn_large_dt(now):
                self.get_logger().warn(
                    f'EKF predict dt={dt:.3f}s is too large; clamped to {self.max_dt:.3f}s.'
                )
            dt = self.max_dt
        if dt > 0:
            self.ekf.predict(motion_function, motion_jacobian, self.Q, dt)
            self.wrap_state_angles()
        self.last_time = now

    def should_warn_large_dt(self, now):
        if self.dt_warn_period <= 0.0:
            return True

        elapsed = (now - self.last_dt_warn_time).nanoseconds / 1e9
        if elapsed < self.dt_warn_period:
            return False

        self.last_dt_warn_time = now
        return True

    def wrap_state_angles(self):
        self.ekf.x[3, 0] = wrap_angle(self.ekf.x[3, 0])
        self.ekf.x[4, 0] = wrap_angle(self.ekf.x[4, 0])
        self.ekf.x[5, 0] = wrap_angle(self.ekf.x[5, 0])

    def enforce_state_limits(self, reference_depth=None):
        x = self.ekf.x
        invalid = (
            not np.all(np.isfinite(x))
            or abs(x[0, 0]) > self.max_abs_position_xy
            or abs(x[1, 0]) > self.max_abs_position_xy
            or abs(x[2, 0]) > self.max_abs_depth
            or np.max(np.abs(x[6:9, 0])) > self.max_abs_velocity
            or np.max(np.abs(x[9:12, 0])) > self.max_abs_rate
        )
        if invalid:
            self.reset_filter('EKF state exceeded sanity limits', reference_depth)
            return False
        return True

    def reset_filter(self, reason, reference_depth=None):
        self.get_logger().error(f'{reason}; resetting EKF state.')
        self.ekf = ExtendedKalmanFilter(dim_x=12)
        if reference_depth is not None and math.isfinite(reference_depth):
            self.ekf.x[2, 0] = reference_depth
            self.depth_initialized = True
        else:
            self.depth_initialized = False
        self.last_time = self.get_clock().now()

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
        if self.publish_tf:
            self.publish_odom_tf(odom)

    def publish_odom_tf(self, odom):
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = odom.pose.pose.position.x
        transform.transform.translation.y = odom.pose.pose.position.y
        transform.transform.translation.z = odom.pose.pose.position.z
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

def main(args=None):
    rclpy.init(args=args)
    node = AUVStateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
