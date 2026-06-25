#!/usr/bin/env python3
import math
from copy import deepcopy

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, MagneticField
from std_msgs.msg import Float32MultiArray, Int16MultiArray


class SimDataBridgeNode(Node):
    def __init__(self):
        super().__init__('abyss_sim_data_bridge')

        self.imu_raw_pub = self.create_publisher(Imu, '/abyss/sensor/imu_raw', 10)
        self.imu_pub = self.create_publisher(Imu, '/abyss/sensor/imu', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/abyss/sensor/mag', 10)
        self.depth_pub = self.create_publisher(Odometry, '/abyss/sensor/depth', 10)
        self.status_pub = self.create_publisher(Float32MultiArray, '/abyss/sensor/status', 10)
        self.debug_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/debug/pwm', 10)

        self.create_subscription(Imu, '/abyss/imu/data_raw', self.imu_cb, 10)
        self.create_subscription(Odometry, '/abyss/depth/data_raw', self.depth_cb, 10)
        self.create_subscription(JointState, '/abyss/control/thrust', self.thrust_cb, 10)

        # Match the real lower-controller PWM channel order. Top view with
        # x-forward/y-left: m3=s1 right-front, m4=s3 left-front,
        # m5=s2 right-rear, m6=s4 left-rear.
        self.motor_names = [
            'thruster_l1',
            'thruster_l2',
            'thruster_s1',
            'thruster_s3',
            'thruster_s2',
            'thruster_s4',
        ]
        self.force_data = [0.0] * len(self.motor_names)
        self.current_depth = 0.0
        self.declare_runtime_parameters()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.create_timer(0.02, self.publish_pwm)
        self.create_timer(0.02, self.publish_mag)
        self.create_timer(0.05, self.publish_status)

        self.get_logger().info(
            'Sim data bridge started: Gazebo raw topics are mirrored to hardware-compatible topics.'
        )

    def declare_runtime_parameters(self):
        defaults = {
            'sim_temperature': 25.0,               # 仿真状态温度占位值，用于 /abyss/sensor/status
            'sim_status': 0.0,                     # 仿真状态码占位值，用于 /abyss/sensor/status
            'sim_magnetic_field_x': 0.0,           # 仿真磁力计 X 分量，单位 T
            'sim_magnetic_field_y': 0.0,           # 仿真磁力计 Y 分量，单位 T
            'sim_magnetic_field_z': 0.0,           # 仿真磁力计 Z 分量，单位 T
            'pwm_neutral': 1500.0,                 # 仿真 PWM 中位，用于对齐实机停转值
            'pwm_min': 1100.0,                     # 仿真 PWM 下限，用于 Foxglove 观察限幅
            'pwm_max': 1900.0,                     # 仿真 PWM 上限，用于 Foxglove 观察限幅
            'bldc_force_deadzone': 0.05,           # 仿真水平电机推力死区
            'bldc_pwm_deadband': 25.0,             # 仿真水平电机 PWM 死区补偿
            'bldc_k': 73.0,                        # 仿真水平电机力到 PWM 系数
            'dc_force_deadzone': 0.02,             # 仿真垂直电机推力死区
            'dc_pwm_deadband': 30.0,               # 仿真垂直电机 PWM 死区补偿
            'dc_k_forward': 236.0,                 # 仿真垂直电机正向力到 PWM 系数
            'dc_k_backward': 302.0,                # 仿真垂直电机反向力到 PWM 系数
            'dc_min_force': -1.5,                  # 仿真垂直电机反向力限幅，单位 N
            'dc_max_force': 2.45,                  # 仿真垂直电机正向力限幅，单位 N
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.apply_runtime_params({
            name: float(self.get_parameter(name).value)
            for name in defaults
        })

    def current_runtime_params(self):
        return {
            'sim_temperature': self.sim_temperature,
            'sim_status': self.sim_status,
            'sim_magnetic_field_x': self.sim_magnetic_field_x,
            'sim_magnetic_field_y': self.sim_magnetic_field_y,
            'sim_magnetic_field_z': self.sim_magnetic_field_z,
            'pwm_neutral': self.pwm_neutral,
            'pwm_min': self.pwm_min,
            'pwm_max': self.pwm_max,
            'bldc_force_deadzone': self.bldc_force_deadzone,
            'bldc_pwm_deadband': self.bldc_pwm_deadband,
            'bldc_k': self.bldc_k,
            'dc_force_deadzone': self.dc_force_deadzone,
            'dc_pwm_deadband': self.dc_pwm_deadband,
            'dc_k_forward': self.dc_k_forward,
            'dc_k_backward': self.dc_k_backward,
            'dc_min_force': self.dc_min_force,
            'dc_max_force': self.dc_max_force,
        }

    def apply_runtime_params(self, values):
        for name, value in values.items():
            setattr(self, name, float(value))

    def validate_runtime_params(self, values):
        for name, value in values.items():
            if not math.isfinite(value):
                return f'{name} must be finite'

        if not values['pwm_min'] < values['pwm_neutral'] < values['pwm_max']:
            return 'pwm_min < pwm_neutral < pwm_max is required'
        if values['bldc_force_deadzone'] < 0.0 or values['dc_force_deadzone'] < 0.0:
            return 'force deadzone values must be >= 0.0'
        if values['bldc_pwm_deadband'] < 0.0 or values['dc_pwm_deadband'] < 0.0:
            return 'PWM deadband values must be >= 0.0'
        if values['bldc_k'] < 0.0 or values['dc_k_forward'] < 0.0 or values['dc_k_backward'] < 0.0:
            return 'PWM force coefficients must be >= 0.0'
        if not values['dc_min_force'] < 0.0 < values['dc_max_force']:
            return 'dc_min_force < 0.0 < dc_max_force is required'
        return ''

    def on_param_update(self, params):
        next_values = self.current_runtime_params()

        for param in params:
            if param.name not in next_values:
                continue
            try:
                next_values[param.name] = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be numeric',
                )

        reason = self.validate_runtime_params(next_values)
        if reason:
            return SetParametersResult(successful=False, reason=reason)

        self.apply_runtime_params(next_values)
        return SetParametersResult(successful=True)

    def imu_cb(self, msg):
        imu_msg = deepcopy(msg)
        if not imu_msg.header.frame_id:
            imu_msg.header.frame_id = 'imu_link'
        raw_msg = deepcopy(imu_msg)
        self.imu_raw_pub.publish(raw_msg)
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
            self.sim_magnetic_field_x,
            self.sim_magnetic_field_y,
            self.sim_magnetic_field_z,
            self.current_depth,
            0.0,
        ]
        self.status_pub.publish(status_msg)

    def publish_mag(self):
        mag_msg = MagneticField()
        mag_msg.header.stamp = self.get_clock().now().to_msg()
        mag_msg.header.frame_id = 'imu_link'
        mag_msg.magnetic_field.x = self.sim_magnetic_field_x
        mag_msg.magnetic_field.y = self.sim_magnetic_field_y
        mag_msg.magnetic_field.z = self.sim_magnetic_field_z
        self.mag_pub.publish(mag_msg)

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
        if abs(force) < self.bldc_force_deadzone:
            return int(self.pwm_neutral)
        sign = 1.0 if force > 0 else -1.0
        pwm = (
            self.pwm_neutral
            + (sign * self.bldc_pwm_deadband)
            + (sign * self.bldc_k * math.sqrt(abs(force)))
        )
        return int(max(min(pwm, self.pwm_max), self.pwm_min))

    def dc_force_to_pwm(self, force):
        if abs(force) < self.dc_force_deadzone:
            return int(self.pwm_neutral)
        force = max(min(force, self.dc_max_force), self.dc_min_force)
        if force > 0:
            pwm = self.pwm_neutral + self.dc_pwm_deadband + self.dc_k_forward * math.sqrt(force)
        else:
            pwm = self.pwm_neutral - self.dc_pwm_deadband - self.dc_k_backward * math.sqrt(abs(force))
        return int(max(min(pwm, self.pwm_max), self.pwm_min))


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
