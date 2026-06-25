#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, MagneticField
from nav_msgs.msg import Odometry
# 【新增】引入 Int16MultiArray 用于发布 PWM 数组
from std_msgs.msg import Bool, Float32MultiArray, UInt8, Int16MultiArray
from rcl_interfaces.msg import SetParametersResult
import socket
import struct
import threading
import math
import select
import sys
import termios
import time
import tty


def all_finite(*values):
    return all(math.isfinite(float(value)) for value in values)


def format_debug_value(value):
    try:
        return f'{float(value):.6g}'
    except (TypeError, ValueError):
        return repr(value)


class UDPDriverNode(Node):
    SAFE_PWM_NEUTRAL = 1500
    HORIZONTAL_PWM_NEUTRAL = 1500

    def __init__(self):
        super().__init__('abyss_udp_driver')

        # --- 1. 网络与 Socket 配置 ---
        self.udp_port = 8888
        self.rov_address = None

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', self.udp_port))

        # --- 2. ROS 2 话题发布 ---
        self.imu_pub = self.create_publisher(Imu, '/abyss/sensor/imu_raw', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/abyss/sensor/mag', 10)
        self.depth_pub = self.create_publisher(Odometry, '/abyss/sensor/depth', 10)
        self.status_pub = self.create_publisher(Float32MultiArray, '/abyss/sensor/status', 10)
        self.debug_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/debug/pwm', 10)

        # --- 3. ROS 2 话题订阅 ---
        self.create_subscription(JointState, '/abyss/control/thrust', self.thrust_cb, 10)
        self.create_subscription(UInt8, '/abyss/cmd/claw', self.claw_cb, 10)
        self.create_subscription(Int16MultiArray, '/abyss/cmd/extra_pwm', self.extra_pwm_cb, 10)
        self.create_subscription(Int16MultiArray, '/abyss/cmd/horizontal_pwm', self.horizontal_pwm_cb, 10)
        self.create_subscription(Bool, '/abyss/cmd/motor_hold', self.motor_hold_cb, 10)

        # Hardware PWM channel order. Top view with x-forward/y-left:
        # m1/m2 are horizontal, m3-m6 are vertical thrusters.
        self.motor_names = [
            'thruster_l1',
            'thruster_l2',
            'thruster_s1',
            'thruster_s3',
            'thruster_s2',
            'thruster_s4',
        ]
        self.motor_direction_param_names = [
            f'pwm_direction_{name}' for name in self.motor_names
        ]
        self.force_data = [0.0] * 6 
        self.extra_pwm = [self.SAFE_PWM_NEUTRAL] * 3
        self.horizontal_pwm = [self.HORIZONTAL_PWM_NEUTRAL, self.HORIZONTAL_PWM_NEUTRAL]
        self.claw_state = 0x00
        self.motor_hold_active = True
        self.keyboard_stop_event = threading.Event()
        self.keyboard_thread = None
        self.keyboard_stream = None
        self.stdin_fd = None
        self.stdin_attrs = None
        self.last_bad_imu_warn_time = None
        self.last_bad_mag_warn_time = None
        self.bad_imu_warn_period = 5.0
        self.bad_mag_warn_period = 5.0
        self.declare_runtime_parameters()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.receive_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.receive_thread.start()
        self.start_keyboard_hotkeys()

        self.create_timer(0.02, self.transmit_loop)

        self.get_logger().warn(
            f"UDP 驱动启动完毕 (端口: {self.udp_port})，默认进入马达静默模式："
            "6 路推进 PWM 保持 1500。"
        )

    def declare_runtime_parameters(self):
        defaults = {
            'imu_accel_min_norm': 1e-6,             # IMU 加速度最小有效模长，过小视为坏帧避免除零
            'magnetic_field_scale': 1e-6,           # 磁力计单位换算系数：下位机 uT -> ROS Tesla
            'magnetic_field_min_norm': 1e-9,        # 磁力计最小有效模长，过小视为无效磁场
            'pwm_neutral': 1500.0,                  # 电机停转中位 PWM
            'horizontal_pwm_neutral': 1500.0,       # 水平电机急停/归中 PWM，当前硬件为 1500
            'pwm_min': 1100.0,                      # 水平电机 PWM 下限，调大更保守
            'pwm_max': 1900.0,                      # 水平电机 PWM 上限，调小更保守
            'vertical_pwm_min': 1000.0,             # 垂直电机 PWM 下限，影响最大反向垂推
            'vertical_pwm_max': 2000.0,             # 垂直电机 PWM 上限，影响最大正向垂推
            'bldc_force_deadzone': 0.05,            # 水平电机推力死区，小于该力直接停转
            'bldc_pwm_deadband': 25.0,              # 水平电机 PWM 死区补偿，跨过 1500 附近无效区
            'bldc_k': 73.0,                         # 水平电机力到 PWM 的系数，越小同样力给的 PWM 越激进
            'dc_force_deadzone': 0.02,              # 垂直电机推力死区，小于该力直接停转
            'dc_pwm_deadband': 30.0,                # 垂直电机 PWM 死区补偿，跨过 1500 附近无效区
            'dc_k_forward': 236.0,                  # 垂直电机正向力到 PWM 系数，越小正向输出越激进
            'dc_k_backward': 302.0,                 # 垂直电机反向力到 PWM 系数，越小反向输出越激进
            'dc_min_force': -10.0,                  # 单路垂直电机反向力限幅，单位 N
            'dc_max_force': 10.0,                   # 单路垂直电机正向力限幅，单位 N
            'pwm_direction_thruster_l1': 1.0,       # l1 PWM 方向系数，实测反向时改为 -1
            'pwm_direction_thruster_l2': 1.0,       # l2 PWM 方向系数，实测反向时改为 -1
            'pwm_direction_thruster_s1': -1.0,      # s1 1700 实测向下，软件 +Z 向上，因此需要翻转
            'pwm_direction_thruster_s3': 1.0,       # s3 1700 实测向上，与软件 +Z 一致
            'pwm_direction_thruster_s2': 1.0,       # s2 1700 实测向上，与软件 +Z 一致
            'pwm_direction_thruster_s4': -1.0,      # s4 1700 实测向下，软件 +Z 向上，因此需要翻转
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.apply_runtime_params({
            name: float(self.get_parameter(name).value)
            for name in defaults
        })

    def current_runtime_params(self):
        return {
            'imu_accel_min_norm': self.imu_accel_min_norm,
            'magnetic_field_scale': self.magnetic_field_scale,
            'magnetic_field_min_norm': self.magnetic_field_min_norm,
            'pwm_neutral': self.pwm_neutral,
            'horizontal_pwm_neutral': self.horizontal_pwm_neutral,
            'pwm_min': self.pwm_min,
            'pwm_max': self.pwm_max,
            'vertical_pwm_min': self.vertical_pwm_min,
            'vertical_pwm_max': self.vertical_pwm_max,
            'bldc_force_deadzone': self.bldc_force_deadzone,
            'bldc_pwm_deadband': self.bldc_pwm_deadband,
            'bldc_k': self.bldc_k,
            'dc_force_deadzone': self.dc_force_deadzone,
            'dc_pwm_deadband': self.dc_pwm_deadband,
            'dc_k_forward': self.dc_k_forward,
            'dc_k_backward': self.dc_k_backward,
            'dc_min_force': self.dc_min_force,
            'dc_max_force': self.dc_max_force,
            'pwm_direction_thruster_l1': self.pwm_direction_thruster_l1,
            'pwm_direction_thruster_l2': self.pwm_direction_thruster_l2,
            'pwm_direction_thruster_s1': self.pwm_direction_thruster_s1,
            'pwm_direction_thruster_s3': self.pwm_direction_thruster_s3,
            'pwm_direction_thruster_s2': self.pwm_direction_thruster_s2,
            'pwm_direction_thruster_s4': self.pwm_direction_thruster_s4,
        }

    def apply_runtime_params(self, values):
        for name, value in values.items():
            setattr(self, name, float(value))
        self.motor_pwm_directions = [
            float(getattr(self, param_name))
            for param_name in self.motor_direction_param_names
        ]

    def validate_runtime_params(self, values):
        for name, value in values.items():
            if not math.isfinite(value):
                return f'{name} must be finite'

        if values['imu_accel_min_norm'] < 0.0:
            return 'imu_accel_min_norm must be >= 0.0'
        if values['magnetic_field_scale'] <= 0.0:
            return 'magnetic_field_scale must be > 0.0'
        if values['magnetic_field_min_norm'] < 0.0:
            return 'magnetic_field_min_norm must be >= 0.0'
        if not values['pwm_min'] < values['pwm_neutral'] < values['pwm_max']:
            return 'pwm_min < pwm_neutral < pwm_max is required'
        if not 1000.0 <= values['horizontal_pwm_neutral'] <= 2000.0:
            return 'horizontal_pwm_neutral must be in [1000.0, 2000.0]'
        if not values['vertical_pwm_min'] < values['pwm_neutral'] < values['vertical_pwm_max']:
            return 'vertical_pwm_min < pwm_neutral < vertical_pwm_max is required'
        if values['bldc_force_deadzone'] < 0.0 or values['dc_force_deadzone'] < 0.0:
            return 'force deadzone values must be >= 0.0'
        if values['bldc_pwm_deadband'] < 0.0 or values['dc_pwm_deadband'] < 0.0:
            return 'PWM deadband values must be >= 0.0'
        if values['bldc_k'] < 0.0 or values['dc_k_forward'] < 0.0 or values['dc_k_backward'] < 0.0:
            return 'PWM force coefficients must be >= 0.0'
        if not values['dc_min_force'] < 0.0 < values['dc_max_force']:
            return 'dc_min_force < 0.0 < dc_max_force is required'
        for name in self.motor_direction_param_names:
            if abs(abs(values[name]) - 1.0) > 1e-6:
                return f'{name} must be either 1.0 or -1.0'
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

    def start_keyboard_hotkeys(self):
        self.keyboard_stream = sys.stdin if sys.stdin.isatty() else None
        if self.keyboard_stream is None:
            try:
                self.keyboard_stream = open('/dev/tty', 'r')
            except OSError:
                self.keyboard_stream = None

        if self.keyboard_stream is None:
            self.get_logger().warn(
                "未检测到可交互终端，键盘快捷键已禁用；仍可发布 "
                "/abyss/cmd/motor_hold 控制电机停转。"
            )
            return

        try:
            self.stdin_fd = self.keyboard_stream.fileno()
            self.stdin_attrs = termios.tcgetattr(self.stdin_fd)
            tty.setcbreak(self.stdin_fd)
        except termios.error as e:
            self.get_logger().warn(f"键盘快捷键初始化失败: {e}")
            if self.keyboard_stream is not sys.stdin:
                try:
                    self.keyboard_stream.close()
                except OSError:
                    pass
            self.keyboard_stream = None
            self.stdin_fd = None
            self.stdin_attrs = None
            return

        self.keyboard_thread = threading.Thread(
            target=self.keyboard_loop,
            daemon=True,
        )
        self.keyboard_thread.start()
        self.get_logger().info("快捷键: 按 s 切换电机停转/恢复，停转时仍可观测传感器数据。")

    def keyboard_loop(self):
        while rclpy.ok() and not self.keyboard_stop_event.is_set():
            try:
                readable, _, _ = select.select([self.keyboard_stream], [], [], 0.1)
                if not readable:
                    continue

                key = self.keyboard_stream.read(1)
                if key.lower() == 's':
                    self.set_motor_hold(
                        not self.motor_hold_active,
                        'keyboard shortcut s',
                    )
            except Exception as e:
                self.get_logger().warn(f"键盘快捷键监听异常，已停止监听: {e}")
                return

    def restore_terminal(self):
        self.keyboard_stop_event.set()
        if self.stdin_fd is None or self.stdin_attrs is None:
            return

        try:
            termios.tcsetattr(self.stdin_fd, termios.TCSADRAIN, self.stdin_attrs)
        except termios.error:
            pass
        finally:
            self.stdin_fd = None
            self.stdin_attrs = None
            if (
                self.keyboard_stream is not None
                and self.keyboard_stream is not sys.stdin
            ):
                try:
                    self.keyboard_stream.close()
                except OSError:
                    pass
            self.keyboard_stream = None

    def set_motor_hold(self, active, reason):
        active = bool(active)
        if self.motor_hold_active == active:
            return

        self.motor_hold_active = active
        self.force_data = [0.0] * len(self.force_data)
        if active:
            self.get_logger().warn(
                f"电机停转保持已开启 ({reason})：6 路推进 PWM 持续归中到 1500。"
            )
        else:
            self.get_logger().warn(f"电机停转保持已解除 ({reason})。")

    def motor_hold_cb(self, msg):
        self.set_motor_hold(msg.data, '/abyss/cmd/motor_hold')

    def receive_loop(self):
        unpack_fmt = '<BB13fB'
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                if len(data) == 55 and data[0] == 0xA5 and data[1] == 0x5A:
                    if self.rov_address != addr:
                        self.rov_address = addr
                        self.get_logger().info(f"已锁定 ROV 实体机 IP: {addr[0]}:{addr[1]}")

                    ck = 0
                    for i in range(54):
                        ck ^= data[i]
                    if ck != data[54]:
                        continue

                    parsed = struct.unpack(unpack_fmt, data)
                    ax, ay, az = parsed[2], parsed[3], parsed[4]
                    gx, gy, gz = parsed[5], parsed[6], parsed[7]
                    temp, status = parsed[8], parsed[9]
                    mag_x, mag_y, mag_z, depth, s5 = parsed[10:15]
                    depth_z = -float(depth)

                    current_time = self.get_clock().now().to_msg()
                    imu_msg = self.build_imu_raw_message(
                        current_time,
                        ax,
                        ay,
                        az,
                        gx,
                        gy,
                        gz,
                    )
                    if imu_msg is not None:
                        self.imu_pub.publish(imu_msg)

                    self.publish_magnetic_field(
                        current_time,
                        mag_x,
                        mag_y,
                        mag_z,
                    )

                    odom_msg = Odometry()
                    odom_msg.header.stamp = current_time
                    odom_msg.header.frame_id = "odom"
                    odom_msg.child_frame_id = "base_link"
                    odom_msg.pose.pose.position.z = depth_z
                    self.depth_pub.publish(odom_msg)

                    status_msg = Float32MultiArray()
                    status_msg.data = [
                        temp,
                        status,
                        mag_x,
                        mag_y,
                        mag_z,
                        depth,
                        s5,
                    ]
                    self.status_pub.publish(status_msg)

            except Exception as e:
                self.get_logger().error(f"UDP 接收异常: {e}")

    def build_imu_raw_message(self, stamp, ax, ay, az, gx, gy, gz):
        try:
            accel_x = float(ax)
            accel_y = float(ay)
            accel_z = float(az)
            gyro_x = math.radians(float(gx))
            gyro_y = math.radians(float(gy))
            gyro_z = math.radians(float(gz))

            if not all_finite(accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z):
                self.warn_bad_imu(
                    'contains non-finite values',
                    accel_x,
                    accel_y,
                    accel_z,
                    gyro_x,
                    gyro_y,
                    gyro_z,
                )
                return None

            accel_norm = math.sqrt(
                accel_x * accel_x + accel_y * accel_y + accel_z * accel_z
            )
            if accel_norm <= self.imu_accel_min_norm:
                self.warn_bad_imu(
                    f'accel norm {accel_norm:.6g} is below minimum '
                    f'{self.imu_accel_min_norm:.6g}',
                    accel_x,
                    accel_y,
                    accel_z,
                    gyro_x,
                    gyro_y,
                    gyro_z,
                )
                return None

            imu_msg = Imu()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = "imu_link"
            imu_msg.orientation_covariance[0] = -1.0
            imu_msg.linear_acceleration.x = accel_x
            imu_msg.linear_acceleration.y = accel_y
            imu_msg.linear_acceleration.z = accel_z
            imu_msg.angular_velocity.x = gyro_x
            imu_msg.angular_velocity.y = gyro_y
            imu_msg.angular_velocity.z = gyro_z
            return imu_msg
        except Exception as e:
            self.warn_bad_imu(f'build failed: {e}', ax, ay, az, gx, gy, gz)
            return None

    def warn_bad_imu(self, reason, ax, ay, az, gx, gy, gz):
        now = self.get_clock().now()
        if self.last_bad_imu_warn_time is not None:
            elapsed = (now - self.last_bad_imu_warn_time).nanoseconds / 1e9
            if elapsed < self.bad_imu_warn_period:
                return

        self.last_bad_imu_warn_time = now
        self.get_logger().warn(
            f"IMU 原始数据异常，已跳过本帧 IMU 发布: {reason} "
            f"(ax={format_debug_value(ax)}, "
            f"ay={format_debug_value(ay)}, "
            f"az={format_debug_value(az)}, "
            f"gx={format_debug_value(gx)}, "
            f"gy={format_debug_value(gy)}, "
            f"gz={format_debug_value(gz)})"
        )

    def publish_magnetic_field(self, stamp, mag_x, mag_y, mag_z):
        try:
            field_x = float(mag_x) * self.magnetic_field_scale
            field_y = float(mag_y) * self.magnetic_field_scale
            field_z = float(mag_z) * self.magnetic_field_scale

            if not all_finite(field_x, field_y, field_z):
                self.warn_bad_magnetic_field(
                    'contains non-finite values',
                    field_x,
                    field_y,
                    field_z,
                )
                return False

            field_norm = math.sqrt(
                field_x * field_x + field_y * field_y + field_z * field_z
            )
            if field_norm <= self.magnetic_field_min_norm:
                self.warn_bad_magnetic_field(
                    f'norm {field_norm:.6g} T is below minimum '
                    f'{self.magnetic_field_min_norm:.6g} T',
                    field_x,
                    field_y,
                    field_z,
                )
                return False

            mag_msg = MagneticField()
            mag_msg.header.stamp = stamp
            mag_msg.header.frame_id = "imu_link"
            mag_msg.magnetic_field.x = field_x
            mag_msg.magnetic_field.y = field_y
            mag_msg.magnetic_field.z = field_z
            self.mag_pub.publish(mag_msg)
            return True
        except Exception as e:
            self.warn_bad_magnetic_field(
                f'publish failed: {e}',
                mag_x,
                mag_y,
                mag_z,
            )
            return False

    def warn_bad_magnetic_field(self, reason, field_x, field_y, field_z):
        now = self.get_clock().now()
        if self.last_bad_mag_warn_time is not None:
            elapsed = (now - self.last_bad_mag_warn_time).nanoseconds / 1e9
            if elapsed < self.bad_mag_warn_period:
                return

        self.last_bad_mag_warn_time = now
        self.get_logger().warn(
            f"磁力计数据异常，已跳过本帧磁力计发布，不影响 IMU/深度链路: {reason} "
            f"(x={format_debug_value(field_x)}, "
            f"y={format_debug_value(field_y)}, "
            f"z={format_debug_value(field_z)})"
        )

    def thrust_cb(self, msg):
        if len(msg.effort) < len(msg.name):
            self.get_logger().warn(
                f"JointState effort 数量不足: name={len(msg.name)}, effort={len(msg.effort)}，本帧已忽略。"
            )
            return

        for i, name in enumerate(msg.name):
            if name in self.motor_names:
                idx = self.motor_names.index(name)
                self.force_data[idx] = msg.effort[i]

    def claw_cb(self, msg):
        self.claw_state = msg.data

    def extra_pwm_cb(self, msg):
        next_extra_pwm = list(self.extra_pwm)
        for index, value in enumerate(msg.data[:len(next_extra_pwm)]):
            next_extra_pwm[index] = self.clamp_extra_pwm(value)
        self.extra_pwm = next_extra_pwm

    def horizontal_pwm_cb(self, msg):
        next_horizontal_pwm = list(self.horizontal_pwm)
        for index, value in enumerate(msg.data[:len(next_horizontal_pwm)]):
            next_horizontal_pwm[index] = self.clamp_horizontal_pwm(value)
        self.horizontal_pwm = next_horizontal_pwm

    def clamp_extra_pwm(self, value):
        try:
            pwm = int(value)
        except (TypeError, ValueError):
            return self.SAFE_PWM_NEUTRAL
        return max(min(pwm, 2500), 500)

    def clamp_horizontal_pwm(self, value):
        try:
            pwm = int(value)
        except (TypeError, ValueError):
            return int(self.horizontal_pwm_neutral)
        return max(min(pwm, int(self.pwm_max)), int(self.pwm_min))

    def bldc_force_to_pwm(self, force):
        """【水平无刷电机】非线性(开方)推力预测模型"""
        if abs(force) < self.bldc_force_deadzone:
            return int(self.pwm_neutral)
        
        # 3. 核心数学预测公式：PWM = 1500 ± 死区 ± K * sqrt(|Force|)
        sign = 1.0 if force > 0 else -1.0
        pwm = (
            self.pwm_neutral
            + (sign * self.bldc_pwm_deadband)
            + (sign * self.bldc_k * math.sqrt(abs(force)))
        )
        
        return int(max(min(pwm, self.pwm_max), self.pwm_min))
        
    def bldc_vertical_force_to_pwm(self, force):
        """垂直推进器：使用可调的强推力 PWM 映射。"""
        if abs(force) < self.dc_force_deadzone:
            return int(self.pwm_neutral)

        force = max(min(force, self.dc_max_force), self.dc_min_force)
        if force > 0.0:
            pwm = (
                self.pwm_neutral
                + self.dc_pwm_deadband
                + self.dc_k_forward * math.sqrt(force)
            )
        else:
            pwm = (
                self.pwm_neutral
                - self.dc_pwm_deadband
                - self.dc_k_backward * math.sqrt(abs(force))
            )

        return int(max(min(pwm, self.vertical_pwm_max), self.vertical_pwm_min))

    def transmit_loop(self):
        if self.rov_address is None:
            return  

        if self.motor_hold_active:
            pwm_values = self.neutral_pwm_values()
        else:
            pwm_values = self.force_to_pwm_values()

        # 【新增】将计算出的 6 路 PWM 打包发布到 ROS 网络
        pwm_out_msg = Int16MultiArray()
        pwm_out_msg.data = pwm_values
        self.debug_pwm_pub.publish(pwm_out_msg)

        self.send_pwm_packet(pwm_values)

    def force_to_pwm_values(self):
        values = [
            self.bldc_force_to_pwm(self.directed_force(0)),
            self.bldc_force_to_pwm(self.directed_force(1)),
            self.bldc_vertical_force_to_pwm(self.directed_force(2)),
            self.bldc_vertical_force_to_pwm(self.directed_force(3)),
            self.bldc_vertical_force_to_pwm(self.directed_force(4)),
            self.bldc_vertical_force_to_pwm(self.directed_force(5)),
        ]
        values[0] = self.horizontal_pwm[0]
        values[1] = self.horizontal_pwm[1]
        return values

    def directed_force(self, index):
        return self.force_data[index] * self.motor_pwm_directions[index]

    def neutral_pwm_values(self):
        return [
            int(self.horizontal_pwm_neutral),
            int(self.horizontal_pwm_neutral),
            self.SAFE_PWM_NEUTRAL,
            self.SAFE_PWM_NEUTRAL,
            self.SAFE_PWM_NEUTRAL,
            self.SAFE_PWM_NEUTRAL,
        ]

    def neutral_extra_pwm_values(self):
        return [self.SAFE_PWM_NEUTRAL] * len(self.extra_pwm)

    def send_pwm_packet(self, pwm_values, extra_pwm_values=None):
        if self.rov_address is None:
            return False

        if extra_pwm_values is None:
            extra_pwm_values = self.extra_pwm

        pack_fmt = '<BB9HBB'
        try:
            pkt = struct.pack(
                pack_fmt,
                0x5A,
                0xA5,
                *pwm_values,
                *extra_pwm_values,
                self.claw_state,
                0xBB,
            )
            self.sock.sendto(pkt, self.rov_address)
            return True
        except Exception as e:
            self.get_logger().error(f"UDP 发送异常: {e}")
            return False

    def send_neutral_pwm_burst(self, reason, count=8, delay=0.02):
        if self.rov_address is None:
            self.get_logger().warn(
                f"无法执行 {reason} 归中：尚未锁定 ROV 地址。"
            )
            return

        self.get_logger().warn(
            f"{reason}: 发送 {count} 次急停包 "
            f"(水平={int(self.horizontal_pwm_neutral)}, 垂推/附加={self.SAFE_PWM_NEUTRAL})。"
        )
        neutral_pwm = self.neutral_pwm_values()
        neutral_extra_pwm = self.neutral_extra_pwm_values()
        self.force_data = [0.0] * len(self.force_data)
        for _ in range(count):
            self.send_pwm_packet(neutral_pwm, neutral_extra_pwm)
            time.sleep(delay)

    def shutdown_safely(self):
        self.restore_terminal()
        self.set_motor_hold(True, 'shutdown')
        self.send_neutral_pwm_burst('节点退出急停')

def main(args=None):
    rclpy.init(args=args)
    node = UDPDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_safely()
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
