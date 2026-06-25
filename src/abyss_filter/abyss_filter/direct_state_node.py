#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster


def quaternion_is_valid(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    return math.isfinite(norm) and norm > 1e-9


def finite(*values):
    return all(math.isfinite(float(value)) for value in values)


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


class DirectStateNode(Node):
    def __init__(self):
        super().__init__('abyss_direct_state_node')

        self.declare_parameter('depth_velocity_alpha', 0.85)  # 深度差分速度低通系数，越大 vz 越平滑但响应越慢
        self.declare_parameter('max_depth_dt', 0.5)           # 深度差分允许的最大时间间隔，超时则清零 vz
        self.declare_parameter('publish_tf', True)            # 是否发布 odom -> base_link TF，Foxglove 3D 显示通常需要开启
        self.declare_parameter('publish_predicted_depth', True) # 是否发布 IMU 补帧后的深度话题
        self.declare_parameter('enable_imu_depth_prediction', True)  # 是否用 IMU z 轴加速度在深度帧之间预测 z/vz
        self.declare_parameter('imu_prediction_max_dt', 0.1)         # IMU 预测允许的最大 dt，超过则跳过积分
        self.declare_parameter('imu_accel_z_bias', 9.80665)          # IMU z 轴静止偏置，未去重力时通常约 9.80665
        self.declare_parameter('imu_accel_z_scale', 1.0)             # IMU z 轴加速度方向/比例修正，方向反了改 -1
        self.declare_parameter('imu_accel_z_deadzone', 0.05)         # IMU z 轴加速度死区，过滤小抖动
        self.declare_parameter('imu_accel_z_alpha', 0.7)             # IMU z 轴加速度低通系数，越大越平滑
        self.declare_parameter('imu_max_abs_accel_z', 3.0)           # IMU z 轴预测最大加速度限幅，单位 m/s^2
        self.declare_parameter('depth_position_correction_gain', 0.35) # 深度计到来时 z 位置校正比例
        self.declare_parameter('depth_velocity_correction_gain', 0.15) # 深度计到来时 vz 校正比例
        self.depth_velocity_alpha = float(
            self.get_parameter('depth_velocity_alpha').value
        )
        self.max_depth_dt = float(self.get_parameter('max_depth_dt').value)
        self.publish_tf_enabled = bool(self.get_parameter('publish_tf').value)
        self.publish_predicted_depth_enabled = bool(
            self.get_parameter('publish_predicted_depth').value
        )
        self.enable_imu_depth_prediction = bool(
            self.get_parameter('enable_imu_depth_prediction').value
        )
        self.imu_prediction_max_dt = float(self.get_parameter('imu_prediction_max_dt').value)
        self.imu_accel_z_bias = float(self.get_parameter('imu_accel_z_bias').value)
        self.imu_accel_z_scale = float(self.get_parameter('imu_accel_z_scale').value)
        self.imu_accel_z_deadzone = float(self.get_parameter('imu_accel_z_deadzone').value)
        self.imu_accel_z_alpha = float(self.get_parameter('imu_accel_z_alpha').value)
        self.imu_max_abs_accel_z = float(self.get_parameter('imu_max_abs_accel_z').value)
        self.depth_position_correction_gain = float(
            self.get_parameter('depth_position_correction_gain').value
        )
        self.depth_velocity_correction_gain = float(
            self.get_parameter('depth_velocity_correction_gain').value
        )
        self.add_on_set_parameters_callback(self.on_param_update)

        self.latest_imu = None
        self.current_z = 0.0
        self.current_vz = 0.0
        self.filtered_accel_z = 0.0
        self.last_depth_z = None
        self.last_depth_time = None
        self.last_imu_time = None
        self.have_depth = False

        self.create_subscription(Imu, '/abyss/sensor/imu', self.imu_cb, 10)
        self.create_subscription(Odometry, '/abyss/sensor/depth', self.depth_cb, 10)
        self.create_subscription(MagneticField, '/abyss/sensor/mag', self.mag_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/abyss/state/odom', 10)
        self.predicted_depth_pub = self.create_publisher(
            Odometry,
            '/abyss/state/depth_predicted',
            10,
        )
        self.rpy_pub = self.create_publisher(Vector3Stamped, '/abyss/debug/rpy_deg', 10)
        self.mag_norm_pub = self.create_publisher(Float32, '/abyss/debug/mag_norm', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().warn(
            'Direct state node started: /abyss/state/odom uses depth z and '
            'Madgwick IMU orientation directly; IMU z acceleration predicts z/vz '
            'between depth frames; x/y/vx/vy are locked to zero. '
            'Publishing /abyss/state/depth_predicted as IMU-filled depth. '
            'Publishing /abyss/debug/rpy_deg as roll/pitch/yaw in degrees.'
        )

    def on_param_update(self, params):
        next_alpha = self.depth_velocity_alpha
        next_max_dt = self.max_depth_dt
        next_publish_tf = self.publish_tf_enabled
        next_publish_predicted_depth = self.publish_predicted_depth_enabled
        next_enable_prediction = self.enable_imu_depth_prediction
        next_prediction_max_dt = self.imu_prediction_max_dt
        next_accel_bias = self.imu_accel_z_bias
        next_accel_scale = self.imu_accel_z_scale
        next_accel_deadzone = self.imu_accel_z_deadzone
        next_accel_alpha = self.imu_accel_z_alpha
        next_max_abs_accel = self.imu_max_abs_accel_z
        next_position_gain = self.depth_position_correction_gain
        next_velocity_gain = self.depth_velocity_correction_gain

        for param in params:
            if param.name == 'depth_velocity_alpha':
                try:
                    next_alpha = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='depth_velocity_alpha must be numeric',
                    )
                if not 0.0 <= next_alpha <= 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason='depth_velocity_alpha must be in [0, 1]',
                    )
            elif param.name == 'max_depth_dt':
                try:
                    next_max_dt = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='max_depth_dt must be numeric',
                    )
                if not math.isfinite(next_max_dt) or next_max_dt <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='max_depth_dt must be finite and > 0',
                    )
            elif param.name == 'publish_tf':
                try:
                    next_publish_tf = self.parameter_to_bool(param.value)
                except ValueError as e:
                    return SetParametersResult(successful=False, reason=str(e))
            elif param.name == 'publish_predicted_depth':
                try:
                    next_publish_predicted_depth = self.parameter_to_bool(param.value)
                except ValueError as e:
                    return SetParametersResult(successful=False, reason=str(e))
            elif param.name == 'enable_imu_depth_prediction':
                try:
                    next_enable_prediction = self.parameter_to_bool(param.value)
                except ValueError as e:
                    return SetParametersResult(successful=False, reason=str(e))
            elif param.name in (
                'imu_prediction_max_dt',
                'imu_accel_z_bias',
                'imu_accel_z_scale',
                'imu_accel_z_deadzone',
                'imu_accel_z_alpha',
                'imu_max_abs_accel_z',
                'depth_position_correction_gain',
                'depth_velocity_correction_gain',
            ):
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
                if param.name == 'imu_prediction_max_dt':
                    next_prediction_max_dt = value
                elif param.name == 'imu_accel_z_bias':
                    next_accel_bias = value
                elif param.name == 'imu_accel_z_scale':
                    next_accel_scale = value
                elif param.name == 'imu_accel_z_deadzone':
                    next_accel_deadzone = value
                elif param.name == 'imu_accel_z_alpha':
                    next_accel_alpha = value
                elif param.name == 'imu_max_abs_accel_z':
                    next_max_abs_accel = value
                elif param.name == 'depth_position_correction_gain':
                    next_position_gain = value
                elif param.name == 'depth_velocity_correction_gain':
                    next_velocity_gain = value

        if next_prediction_max_dt <= 0.0:
            return SetParametersResult(
                successful=False,
                reason='imu_prediction_max_dt must be > 0',
            )
        if next_accel_deadzone < 0.0:
            return SetParametersResult(
                successful=False,
                reason='imu_accel_z_deadzone must be >= 0',
            )
        if not 0.0 <= next_accel_alpha <= 1.0:
            return SetParametersResult(
                successful=False,
                reason='imu_accel_z_alpha must be in [0, 1]',
            )
        if next_max_abs_accel <= 0.0:
            return SetParametersResult(
                successful=False,
                reason='imu_max_abs_accel_z must be > 0',
            )
        if not 0.0 <= next_position_gain <= 1.0:
            return SetParametersResult(
                successful=False,
                reason='depth_position_correction_gain must be in [0, 1]',
            )
        if not 0.0 <= next_velocity_gain <= 1.0:
            return SetParametersResult(
                successful=False,
                reason='depth_velocity_correction_gain must be in [0, 1]',
            )

        self.depth_velocity_alpha = next_alpha
        self.max_depth_dt = next_max_dt
        self.publish_tf_enabled = next_publish_tf
        self.publish_predicted_depth_enabled = next_publish_predicted_depth
        self.enable_imu_depth_prediction = next_enable_prediction
        self.imu_prediction_max_dt = next_prediction_max_dt
        self.imu_accel_z_bias = next_accel_bias
        self.imu_accel_z_scale = next_accel_scale
        self.imu_accel_z_deadzone = next_accel_deadzone
        self.imu_accel_z_alpha = next_accel_alpha
        self.imu_max_abs_accel_z = next_max_abs_accel
        self.depth_position_correction_gain = next_position_gain
        self.depth_velocity_correction_gain = next_velocity_gain
        return SetParametersResult(successful=True)

    def parameter_to_bool(self, value):
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)) and math.isfinite(float(value)):
            return bool(value)
        if isinstance(value, str):
            lowered = value.strip().lower()
            if lowered in ('true', '1', 'yes', 'on'):
                return True
            if lowered in ('false', '0', 'no', 'off'):
                return False
        raise ValueError('boolean parameter must be boolean')

    def imu_cb(self, msg):
        if not quaternion_is_valid(msg.orientation):
            self.get_logger().warn('Filtered IMU quaternion is invalid; frame ignored.')
            return

        av = msg.angular_velocity
        if not finite(av.x, av.y, av.z):
            self.get_logger().warn('Filtered IMU angular velocity is invalid; frame ignored.')
            return

        la = msg.linear_acceleration
        if not finite(la.x, la.y, la.z):
            self.get_logger().warn('Filtered IMU linear acceleration is invalid; frame ignored.')
            return

        now = self.get_clock().now()
        self.predict_depth_from_imu(msg, now)
        self.latest_imu = msg
        self.publish_state()

    def predict_depth_from_imu(self, msg, now):
        if not self.enable_imu_depth_prediction or not self.have_depth:
            self.last_imu_time = now
            return

        if self.last_imu_time is None:
            self.last_imu_time = now
            return

        dt = (now - self.last_imu_time).nanoseconds / 1e9
        self.last_imu_time = now
        if not 0.0 < dt <= self.imu_prediction_max_dt:
            return

        accel_z = (float(msg.linear_acceleration.z) - self.imu_accel_z_bias)
        accel_z *= self.imu_accel_z_scale
        if abs(accel_z) < self.imu_accel_z_deadzone:
            accel_z = 0.0
        accel_z = max(min(accel_z, self.imu_max_abs_accel_z), -self.imu_max_abs_accel_z)

        alpha = self.imu_accel_z_alpha
        self.filtered_accel_z = alpha * self.filtered_accel_z + (1.0 - alpha) * accel_z
        self.current_vz += self.filtered_accel_z * dt
        self.current_z += self.current_vz * dt

    def depth_cb(self, msg):
        z = float(msg.pose.pose.position.z)
        if not math.isfinite(z):
            self.get_logger().warn('Depth z is not finite; frame ignored.')
            return

        now = self.get_clock().now()
        if self.last_depth_z is not None and self.last_depth_time is not None:
            dt = (now - self.last_depth_time).nanoseconds / 1e9
            if 0.0 < dt <= self.max_depth_dt:
                raw_vz = (z - self.last_depth_z) / dt
                alpha = self.depth_velocity_alpha
                innovation = z - self.current_z
                corrected_vz = raw_vz
                if dt > 1e-6:
                    corrected_vz += self.depth_velocity_correction_gain * innovation / dt
                self.current_vz = alpha * self.current_vz + (1.0 - alpha) * corrected_vz
            else:
                self.current_vz = 0.0
        else:
            self.current_vz = 0.0

        if self.have_depth:
            self.current_z += self.depth_position_correction_gain * (z - self.current_z)
        else:
            self.current_z = z
        self.last_depth_z = z
        self.last_depth_time = now
        self.have_depth = True
        self.publish_state()

    def mag_cb(self, msg):
        out = Float32()
        out.data = float(vector_norm(msg.magnetic_field))
        self.mag_norm_pub.publish(out)

    def publish_state(self):
        if self.latest_imu is None or not self.have_depth:
            return

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = 0.0
        odom.pose.pose.position.y = 0.0
        odom.pose.pose.position.z = self.current_z
        odom.pose.pose.orientation = self.latest_imu.orientation

        odom.twist.twist.linear.x = 0.0
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = self.current_vz
        odom.twist.twist.angular = self.latest_imu.angular_velocity

        self.odom_pub.publish(odom)
        if self.publish_predicted_depth_enabled:
            self.publish_predicted_depth(odom)
        self.publish_rpy(odom)
        if self.publish_tf_enabled:
            self.publish_tf(odom)

    def publish_predicted_depth(self, odom):
        depth = Odometry()
        depth.header = odom.header
        depth.child_frame_id = odom.child_frame_id
        depth.pose.pose.position.z = odom.pose.pose.position.z
        depth.pose.pose.orientation = odom.pose.pose.orientation
        depth.twist.twist.linear.z = odom.twist.twist.linear.z
        self.predicted_depth_pub.publish(depth)

    def publish_rpy(self, odom):
        rpy = quaternion_to_euler(odom.pose.pose.orientation)
        if rpy is None:
            return

        out = Vector3Stamped()
        out.header = odom.header
        out.vector.x = math.degrees(rpy[0])
        out.vector.y = math.degrees(rpy[1])
        out.vector.z = math.degrees(rpy[2])
        self.rpy_pub.publish(out)

    def publish_tf(self, odom):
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
    node = DirectStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
