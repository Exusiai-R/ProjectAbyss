#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Bool, Int16MultiArray, UInt8
from rcl_interfaces.msg import SetParametersResult


class GamepadTeleop(Node):
    def __init__(self):
        super().__init__('abyss_gamepad_teleop')
        self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.vel_pub = self.create_publisher(Twist, '/abyss/cmd/vel', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/abyss/cmd/pose', 10)
        self.claw_pub = self.create_publisher(UInt8, '/abyss/cmd/claw', 10)
        self.extra_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/cmd/extra_pwm', 10)
        self.horizontal_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/cmd/horizontal_pwm', 10)
        self.motor_hold_pub = self.create_publisher(Bool, '/abyss/cmd/motor_hold', 10)
        self.force_dive_pub = self.create_publisher(Bool, '/abyss/cmd/force_dive', 10)

        self.declare_runtime_parameters()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.target_z = 0.0
        self.last_dpad_val = 0.0
        self.last_motor_hold_button = 0
        self.force_dive_active = False
        self.motor_hold_active = True
        self.claw_travel_pwm = 1500
        self.claw_grip_pwm = 1500
        self.left_horizontal_pwm = 1500
        self.right_horizontal_pwm = 1500
        self.get_logger().warn(
            '手柄控制启动：默认处于马达静默模式，按 Xbox X 解除；按住 A 强制下潜。'
            '水平推进：左摇杆 Y 控制左水平电机，右摇杆 Y 控制右水平电机。'
            '爪子：RB/LB 前后移动，Y/B 开合。'
        )

    def declare_runtime_parameters(self):
        defaults = {
            'deadzone': 0.1,                       # 摇杆死区，增大可过滤轻微漂移
            'axis_surge': 1,                       # 前进/后退摇杆轴编号，Xbox 常用左摇杆 Y
            'axis_sway': 0,                        # 左右平移摇杆轴编号，Xbox 常用左摇杆 X
            'axis_yaw': 3,                         # 偏航角速度摇杆轴编号，Xbox 常用右摇杆 X
            'axis_left_horizontal': 1,              # 左水平电机 PWM 轴编号，Xbox 左摇杆 Y
            'axis_right_horizontal': 4,             # 右水平电机 PWM 轴编号，Xbox 右摇杆 Y
            'axis_left_trigger': 2,                 # Xbox LT 扳机轴编号，仅用于调试日志识别
            'axis_right_trigger': 5,                # Xbox RT 扳机轴编号，仅用于调试日志识别
            'axis_dpad_heave': 7,                  # 十字键上下轴编号，用于调整目标深度
            'button_motor_hold': 2,                # 电机静默/恢复按钮编号，Xbox X
            'button_force_dive': 0,                # 强制下潜按钮编号，Xbox A
            'button_claw_forward': 5,              # 爪子前后移动舵机向前按钮，Xbox RB
            'button_claw_backward': 4,             # 爪子前后移动舵机向后按钮，Xbox LB
            'button_claw_open': 3,                 # 爪子开关舵机张开按钮，Xbox Y
            'button_claw_close': 1,                # 爪子开关舵机闭合按钮，Xbox B
            'claw_pwm_neutral': 1500,              # 爪子舵机中位 PWM，松手后保持最近位置
            'claw_pwm_min': 500,                   # 爪子舵机 PWM 下限，按实际机械限位收窄
            'claw_pwm_max': 2500,                  # 爪子舵机 PWM 上限，按实际机械限位收窄
            'claw_pwm_step': 30,                   # 每个手柄周期调整的 PWM 步长，越大动作越快
            'horizontal_pwm_neutral': 1500,         # 水平电机摇杆中位/停止 PWM
            'horizontal_pwm_span': 400,             # 水平电机摇杆满量程偏移，方向反了可改为负值
            'horizontal_pwm_min': 1100,             # 水平电机手柄直控 PWM 下限
            'horizontal_pwm_max': 1900,             # 水平电机手柄直控 PWM 上限
            'surge_scale': 1.0,                    # 前进/后退速度命令比例，越大越激进
            'sway_scale': 1.0,                     # 左右平移速度命令比例，当前控制默认不启用 sway
            'yaw_rate_scale': 1.5,                 # 偏航角速度命令比例，越大转向越快
            'depth_step': 0.2,                     # 每次按十字键调整的目标深度步长，单位 m
            'force_dive_target_z': -0.5,           # 强制下潜时写入的目标深度，负值表示下潜
            'depth_surface_limit': 0.0,            # 目标深度上限，通常不允许高于水面
            'depth_floor_limit': -20.0,            # 目标深度下限，防止误操作给过深目标
            'debug_input_log_threshold': 0.05,     # 手柄输入日志阈值，超过该幅度才打印调试信息
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.deadzone = float(self.get_parameter('deadzone').value)
        self.axis_surge = int(self.get_parameter('axis_surge').value)
        self.axis_sway = int(self.get_parameter('axis_sway').value)
        self.axis_yaw = int(self.get_parameter('axis_yaw').value)
        self.axis_left_horizontal = int(self.get_parameter('axis_left_horizontal').value)
        self.axis_right_horizontal = int(self.get_parameter('axis_right_horizontal').value)
        self.axis_left_trigger = int(self.get_parameter('axis_left_trigger').value)
        self.axis_right_trigger = int(self.get_parameter('axis_right_trigger').value)
        self.axis_dpad_heave = int(self.get_parameter('axis_dpad_heave').value)
        self.button_motor_hold = int(self.get_parameter('button_motor_hold').value)
        self.button_force_dive = int(self.get_parameter('button_force_dive').value)
        self.button_claw_forward = int(self.get_parameter('button_claw_forward').value)
        self.button_claw_backward = int(self.get_parameter('button_claw_backward').value)
        self.button_claw_open = int(self.get_parameter('button_claw_open').value)
        self.button_claw_close = int(self.get_parameter('button_claw_close').value)
        self.claw_pwm_neutral = int(self.get_parameter('claw_pwm_neutral').value)
        self.claw_pwm_min = int(self.get_parameter('claw_pwm_min').value)
        self.claw_pwm_max = int(self.get_parameter('claw_pwm_max').value)
        self.claw_pwm_step = int(self.get_parameter('claw_pwm_step').value)
        self.horizontal_pwm_neutral = int(self.get_parameter('horizontal_pwm_neutral').value)
        self.horizontal_pwm_span = int(self.get_parameter('horizontal_pwm_span').value)
        self.horizontal_pwm_min = int(self.get_parameter('horizontal_pwm_min').value)
        self.horizontal_pwm_max = int(self.get_parameter('horizontal_pwm_max').value)
        self.claw_travel_pwm = self.claw_pwm_neutral
        self.claw_grip_pwm = self.claw_pwm_neutral
        self.left_horizontal_pwm = self.horizontal_pwm_neutral
        self.right_horizontal_pwm = self.horizontal_pwm_neutral
        self.surge_scale = float(self.get_parameter('surge_scale').value)
        self.sway_scale = float(self.get_parameter('sway_scale').value)
        self.yaw_rate_scale = float(self.get_parameter('yaw_rate_scale').value)
        self.depth_step = float(self.get_parameter('depth_step').value)
        self.force_dive_target_z = float(self.get_parameter('force_dive_target_z').value)
        self.depth_surface_limit = float(self.get_parameter('depth_surface_limit').value)
        self.depth_floor_limit = float(self.get_parameter('depth_floor_limit').value)
        self.debug_input_log_threshold = float(self.get_parameter('debug_input_log_threshold').value)

    def on_param_update(self, params):
        next_values = {
            'deadzone': self.deadzone,
            'axis_surge': self.axis_surge,
            'axis_sway': self.axis_sway,
            'axis_yaw': self.axis_yaw,
            'axis_left_horizontal': self.axis_left_horizontal,
            'axis_right_horizontal': self.axis_right_horizontal,
            'axis_left_trigger': self.axis_left_trigger,
            'axis_right_trigger': self.axis_right_trigger,
            'axis_dpad_heave': self.axis_dpad_heave,
            'button_motor_hold': self.button_motor_hold,
            'button_force_dive': self.button_force_dive,
            'button_claw_forward': self.button_claw_forward,
            'button_claw_backward': self.button_claw_backward,
            'button_claw_open': self.button_claw_open,
            'button_claw_close': self.button_claw_close,
            'claw_pwm_neutral': self.claw_pwm_neutral,
            'claw_pwm_min': self.claw_pwm_min,
            'claw_pwm_max': self.claw_pwm_max,
            'claw_pwm_step': self.claw_pwm_step,
            'horizontal_pwm_neutral': self.horizontal_pwm_neutral,
            'horizontal_pwm_span': self.horizontal_pwm_span,
            'horizontal_pwm_min': self.horizontal_pwm_min,
            'horizontal_pwm_max': self.horizontal_pwm_max,
            'surge_scale': self.surge_scale,
            'sway_scale': self.sway_scale,
            'yaw_rate_scale': self.yaw_rate_scale,
            'depth_step': self.depth_step,
            'force_dive_target_z': self.force_dive_target_z,
            'depth_surface_limit': self.depth_surface_limit,
            'depth_floor_limit': self.depth_floor_limit,
            'debug_input_log_threshold': self.debug_input_log_threshold,
        }

        button_axis_params = {
            'axis_surge',
            'axis_sway',
            'axis_yaw',
            'axis_left_horizontal',
            'axis_right_horizontal',
            'axis_left_trigger',
            'axis_right_trigger',
            'axis_dpad_heave',
            'button_motor_hold',
            'button_force_dive',
            'button_claw_forward',
            'button_claw_backward',
            'button_claw_open',
            'button_claw_close',
        }
        pwm_params = {
            'claw_pwm_neutral',
            'claw_pwm_min',
            'claw_pwm_max',
            'horizontal_pwm_neutral',
            'horizontal_pwm_min',
            'horizontal_pwm_max',
        }
        integer_params = {
            *button_axis_params,
            *pwm_params,
            'claw_pwm_step',
            'horizontal_pwm_span',
        }
        ratio_params = {'deadzone', 'debug_input_log_threshold'}
        scale_params = {'surge_scale', 'sway_scale', 'yaw_rate_scale'}

        for param in params:
            if param.name not in next_values:
                continue

            if param.name in integer_params:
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
                if param.name in button_axis_params and (value < 0 or value > 31):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be an integer in [0, 31]',
                    )
                if param.name in pwm_params and (value < 500 or value > 2500):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be an integer in [500, 2500]',
                    )
                if param.name == 'claw_pwm_step' and (value <= 0 or value > 200):
                    return SetParametersResult(
                        successful=False,
                        reason='claw_pwm_step must be an integer in [1, 200]',
                    )
                if param.name == 'horizontal_pwm_span' and abs(value) > 1000:
                    return SetParametersResult(
                        successful=False,
                        reason='horizontal_pwm_span absolute value must be <= 1000',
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
        if not (
            next_values['depth_floor_limit']
            <= next_values['force_dive_target_z']
            <= next_values['depth_surface_limit']
        ):
            return SetParametersResult(
                successful=False,
                reason='force_dive_target_z must be within depth limits',
            )
        if not next_values['claw_pwm_min'] < next_values['claw_pwm_neutral'] < next_values['claw_pwm_max']:
            return SetParametersResult(
                successful=False,
                reason='claw_pwm_min < claw_pwm_neutral < claw_pwm_max is required',
            )
        if not next_values['horizontal_pwm_min'] < next_values['horizontal_pwm_neutral'] < next_values['horizontal_pwm_max']:
            return SetParametersResult(
                successful=False,
                reason='horizontal_pwm_min < horizontal_pwm_neutral < horizontal_pwm_max is required',
            )
        if next_values['claw_pwm_step'] <= 0:
            return SetParametersResult(
                successful=False,
                reason='claw_pwm_step must be > 0',
            )

        for name, value in next_values.items():
            setattr(self, name, value)

        self.target_z = max(
            min(self.target_z, self.depth_surface_limit),
            self.depth_floor_limit,
        )
        self.claw_travel_pwm = self.clamp_claw_pwm(self.claw_travel_pwm)
        self.claw_grip_pwm = self.clamp_claw_pwm(self.claw_grip_pwm)
        self.left_horizontal_pwm = self.clamp_horizontal_pwm(self.left_horizontal_pwm)
        self.right_horizontal_pwm = self.clamp_horizontal_pwm(self.right_horizontal_pwm)

        return SetParametersResult(successful=True)

    def apply_deadzone(self, value):
        return value if abs(value) > self.deadzone else 0.0

    def get_axis(self, msg, axis_index):
        if axis_index >= len(msg.axes):
            return 0.0
        return msg.axes[axis_index]

    def get_button(self, msg, button_index):
        if button_index >= len(msg.buttons):
            return 0
        return int(msg.buttons[button_index])

    def publish_motor_hold(self):
        out = Bool()
        out.data = self.motor_hold_active
        self.motor_hold_pub.publish(out)

    def publish_force_dive(self):
        out = Bool()
        out.data = self.force_dive_active
        self.force_dive_pub.publish(out)

    def publish_zero_velocity(self):
        self.vel_pub.publish(Twist())

    def publish_target_depth(self):
        ps = PoseStamped()
        ps.pose.position.z = self.target_z
        self.pose_pub.publish(ps)

    def clamp_claw_pwm(self, value):
        return max(min(int(value), self.claw_pwm_max), self.claw_pwm_min)

    def clamp_horizontal_pwm(self, value):
        return max(min(int(value), self.horizontal_pwm_max), self.horizontal_pwm_min)

    def trigger_axis_to_ratio(self, value):
        # Xbox trigger axes are usually +1 released and -1 fully pressed.
        value = max(min(float(value), 1.0), -1.0)
        return (1.0 - value) * 0.5

    def axis_to_horizontal_pwm(self, value):
        value = self.apply_deadzone(float(value))
        pwm = self.horizontal_pwm_neutral + value * self.horizontal_pwm_span
        return self.clamp_horizontal_pwm(round(pwm))

    def publish_horizontal_pwm(self):
        out = Int16MultiArray()
        out.data = [
            self.left_horizontal_pwm,
            self.right_horizontal_pwm,
        ]
        self.horizontal_pwm_pub.publish(out)

    def publish_extra_pwm(self):
        out = Int16MultiArray()
        out.data = [
            self.claw_travel_pwm,
            self.claw_grip_pwm,
            self.claw_pwm_neutral,
        ]
        self.extra_pwm_pub.publish(out)

    def update_claw_pwm(self, msg):
        travel_delta = 0
        if self.get_button(msg, self.button_claw_forward) == 1:
            travel_delta += self.claw_pwm_step
        if self.get_button(msg, self.button_claw_backward) == 1:
            travel_delta -= self.claw_pwm_step

        grip_delta = 0
        if self.get_button(msg, self.button_claw_open) == 1:
            grip_delta += self.claw_pwm_step
        if self.get_button(msg, self.button_claw_close) == 1:
            grip_delta -= self.claw_pwm_step

        if travel_delta:
            self.claw_travel_pwm = self.clamp_claw_pwm(
                self.claw_travel_pwm + travel_delta
            )
        if grip_delta:
            self.claw_grip_pwm = self.clamp_claw_pwm(
                self.claw_grip_pwm + grip_delta
            )
        self.publish_extra_pwm()

    def update_horizontal_pwm(self, msg):
        self.left_horizontal_pwm = self.axis_to_horizontal_pwm(
            self.get_axis(msg, self.axis_left_horizontal)
        )
        self.right_horizontal_pwm = self.axis_to_horizontal_pwm(
            self.get_axis(msg, self.axis_right_horizontal)
        )
        self.publish_horizontal_pwm()

    def joy_cb(self, msg):
        # ====== 调试诊断：实时监控硬件信号 ======
        # 提取绝对值大于 0.05 的轴（过滤掉物理死区的微小抖动）
        active_axes = {}
        for i, val in enumerate(msg.axes):
            if i in (self.axis_left_trigger, self.axis_right_trigger):
                active = self.trigger_axis_to_ratio(val) > self.debug_input_log_threshold
            else:
                active = abs(val) > self.debug_input_log_threshold
            if active:
                active_axes[i] = round(val, 2)
        # 提取当前值为 1 的按键
        active_btns = [i for i, val in enumerate(msg.buttons) if val == 1]
        
        # 只要有任何摇杆或按键被触发，就打印出来
        if active_axes or active_btns:
            self.get_logger().info(f"⚡ 硬件输入 -> 轴: {active_axes} | 按键: {active_btns}")
        # ========================================

        self.update_claw_pwm(msg)
        self.update_horizontal_pwm(msg)

        motor_hold_button = self.get_button(msg, self.button_motor_hold)
        if motor_hold_button == 1 and self.last_motor_hold_button == 0:
            self.motor_hold_active = not self.motor_hold_active
            self.publish_motor_hold()
            self.publish_zero_velocity()
            if self.motor_hold_active:
                self.get_logger().warn('Xbox X: 电机停转保持已开启。')
            else:
                self.get_logger().warn('Xbox X: 电机停转保持已解除。')
        self.last_motor_hold_button = motor_hold_button

        if self.motor_hold_active:
            if self.force_dive_active:
                self.force_dive_active = False
                self.publish_force_dive()
            self.publish_zero_velocity()
            return

        force_dive_pressed = self.get_button(msg, self.button_force_dive) == 1
        if force_dive_pressed != self.force_dive_active:
            self.force_dive_active = force_dive_pressed
            self.publish_force_dive()
            if self.force_dive_active:
                self.target_z = max(
                    min(self.force_dive_target_z, self.depth_surface_limit),
                    self.depth_floor_limit,
                )
                self.publish_target_depth()
                self.get_logger().warn(
                    f'Xbox A: 强制下潜已开启，目标深度设为 {self.target_z:.2f} m。'
                )
            else:
                self.get_logger().warn('Xbox A: 强制下潜已解除。')

        # 1. 速度指令 (X, Y, Yaw 全走速度环！)
        tw = Twist()
        # X 方向功能取消：水平电机由左右摇杆 Y 轴直接 PWM 控制。
        tw.linear.x = 0.0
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
            
            self.publish_target_depth()
            
        self.last_dpad_val = dpad_val

def main(args=None):
    rclpy.init(args=args)
    node = GamepadTeleop()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
