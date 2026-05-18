#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import UInt8
from rcl_interfaces.msg import SetParametersResult


class GamepadTeleop(Node):
    def __init__(self):
        super().__init__('abyss_gamepad_teleop')
        self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.vel_pub = self.create_publisher(Twist, '/abyss/cmd/vel', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/abyss/cmd/pose', 10)
        self.claw_pub = self.create_publisher(UInt8, '/abyss/cmd/claw', 10)

        self.declare_runtime_parameters()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.target_z = 0.0
        self.last_dpad_val = 0.0

    def declare_runtime_parameters(self):
        defaults = {
            'deadzone': 0.1,
            'axis_surge': 1,
            'axis_sway': 0,
            'axis_yaw': 3,
            'axis_dpad_heave': 7,
            'surge_scale': 1.0,
            'sway_scale': 1.0,
            'yaw_rate_scale': 1.5,
            'depth_step': 0.2,
            'depth_surface_limit': 0.0,
            'depth_floor_limit': -20.0,
            'debug_input_log_threshold': 0.05,
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.deadzone = float(self.get_parameter('deadzone').value)
        self.axis_surge = int(self.get_parameter('axis_surge').value)
        self.axis_sway = int(self.get_parameter('axis_sway').value)
        self.axis_yaw = int(self.get_parameter('axis_yaw').value)
        self.axis_dpad_heave = int(self.get_parameter('axis_dpad_heave').value)
        self.surge_scale = float(self.get_parameter('surge_scale').value)
        self.sway_scale = float(self.get_parameter('sway_scale').value)
        self.yaw_rate_scale = float(self.get_parameter('yaw_rate_scale').value)
        self.depth_step = float(self.get_parameter('depth_step').value)
        self.depth_surface_limit = float(self.get_parameter('depth_surface_limit').value)
        self.depth_floor_limit = float(self.get_parameter('depth_floor_limit').value)
        self.debug_input_log_threshold = float(self.get_parameter('debug_input_log_threshold').value)

    def on_param_update(self, params):
        next_values = {
            'deadzone': self.deadzone,
            'axis_surge': self.axis_surge,
            'axis_sway': self.axis_sway,
            'axis_yaw': self.axis_yaw,
            'axis_dpad_heave': self.axis_dpad_heave,
            'surge_scale': self.surge_scale,
            'sway_scale': self.sway_scale,
            'yaw_rate_scale': self.yaw_rate_scale,
            'depth_step': self.depth_step,
            'depth_surface_limit': self.depth_surface_limit,
            'depth_floor_limit': self.depth_floor_limit,
            'debug_input_log_threshold': self.debug_input_log_threshold,
        }

        axis_params = {'axis_surge', 'axis_sway', 'axis_yaw', 'axis_dpad_heave'}
        ratio_params = {'deadzone', 'debug_input_log_threshold'}
        scale_params = {'surge_scale', 'sway_scale', 'yaw_rate_scale'}

        for param in params:
            if param.name not in next_values:
                continue

            if param.name in axis_params:
                try:
                    raw_value = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be numeric',
                    )

                if not raw_value.is_integer():
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be an integer',
                    )

                value = int(raw_value)
                if value < 0 or value > 31:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be an integer in [0, 31]',
                    )
            else:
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

                if param.name in ratio_params and not 0.0 <= value <= 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be in [0.0, 1.0]',
                    )
                if param.name in scale_params and abs(value) > 10.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} absolute value must be <= 10.0',
                    )
                if param.name == 'depth_step' and value <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='depth_step must be > 0.0',
                    )

            next_values[param.name] = value

        if next_values['depth_floor_limit'] > next_values['depth_surface_limit']:
            return SetParametersResult(
                successful=False,
                reason='depth_floor_limit must be <= depth_surface_limit',
            )

        for name, value in next_values.items():
            setattr(self, name, value)

        self.target_z = max(
            min(self.target_z, self.depth_surface_limit),
            self.depth_floor_limit,
        )

        return SetParametersResult(successful=True)

    def apply_deadzone(self, value):
        return value if abs(value) > self.deadzone else 0.0

    def get_axis(self, msg, axis_index):
        if axis_index >= len(msg.axes):
            return 0.0
        return msg.axes[axis_index]

    def joy_cb(self, msg):
        # ====== 调试诊断：实时监控硬件信号 ======
        # 提取绝对值大于 0.05 的轴（过滤掉物理死区的微小抖动）
        active_axes = {
            i: round(val, 2)
            for i, val in enumerate(msg.axes)
            if abs(val) > self.debug_input_log_threshold
        }
        # 提取当前值为 1 的按键
        active_btns = [i for i, val in enumerate(msg.buttons) if val == 1]
        
        # 只要有任何摇杆或按键被触发，就打印出来
        if active_axes or active_btns:
            self.get_logger().info(f"⚡ 硬件输入 -> 轴: {active_axes} | 按键: {active_btns}")
        # ========================================

        # 1. 速度指令 (X, Y, Yaw 全走速度环！)
        tw = Twist()
        tw.linear.x = self.apply_deadzone(self.get_axis(msg, self.axis_surge)) * self.surge_scale
        tw.linear.y = self.apply_deadzone(self.get_axis(msg, self.axis_sway)) * self.sway_scale
        # 右摇杆直接下发角速度 (最大 1.5 rad/s)
        tw.angular.z = self.apply_deadzone(self.get_axis(msg, self.axis_yaw)) * self.yaw_rate_scale
        self.vel_pub.publish(tw)

        # 2. 十字键定深逻辑 (位置指令)
        dpad_val = self.get_axis(msg, self.axis_dpad_heave)
        if dpad_val != self.last_dpad_val and dpad_val != 0:
            if dpad_val > 0.5:
                self.target_z += self.depth_step
            elif dpad_val < -0.5:
                self.target_z -= self.depth_step

            self.target_z = max(
                min(self.target_z, self.depth_surface_limit),
                self.depth_floor_limit,
            )
            
            ps = PoseStamped()
            ps.pose.position.z = self.target_z
            self.pose_pub.publish(ps)
            
        self.last_dpad_val = dpad_val

def main(args=None):
    rclpy.init(args=args)
    node = GamepadTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
