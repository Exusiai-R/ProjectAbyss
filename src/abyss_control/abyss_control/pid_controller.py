#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Wrench, PoseStamped, Twist
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool

class HybridROVController(Node):
    def __init__(self):
        super().__init__('abyss_hybrid_controller')
        
        # --- 1. 参数声明 ---
        pid_defaults = {
            'vx':    {'p': 50.0, 'i': 5.0,  'd': 0.0},  # 前进/后退速度环，主要影响水平电机
            'vy':    {'p': 50.0, 'i': 5.0,  'd': 0.0},  # 左右平移速度环，默认关闭 sway 时不参与输出
            'vyaw':  {'p': 20.0, 'i': 2.0,  'd': 0.0},  # 手柄偏航角速度环，影响水平电机差速
            'z':     {'p': 20.0, 'i': 0.0,  'd': 15.0}, # 定深环，主要影响四个垂直电机总推力
            'vz':    {'p': 35.0, 'i': 0.0,  'd': 0.0},  # 定深串级内环：垂向速度误差到 Z 向力
            'roll':  {'p': 20.0, 'i': 0.0,  'd': 5.0},  # 横滚姿态环，影响左右垂推差动
            'pitch': {'p': 20.0, 'i': 0.0,  'd': 5.0},  # 俯仰姿态环，影响前后垂推差动
            'yaw':   {'p': 5.0,  'i': 0.0,  'd': 2.0}   # 绝对偏航保持环，默认关闭 yaw hold 时不参与输出
        }
        self.pid_axes = tuple(pid_defaults.keys())
        self.pid_gains = {}
        
        for axis, params in pid_defaults.items():
            self.declare_parameter(f'kp_{axis}', params['p'])
            self.declare_parameter(f'ki_{axis}', params['i'])
            self.declare_parameter(f'kd_{axis}', params['d'])
            self.pid_gains[axis] = {
                'p': float(self.get_parameter(f'kp_{axis}').value),
                'i': float(self.get_parameter(f'ki_{axis}').value),
                'd': float(self.get_parameter(f'kd_{axis}').value),
            }

        self.declare_parameter('control_mode', 'hybrid')                       # 控制模式：hybrid、basic_depth 或 cascaded_depth
        self.declare_parameter('force_dive_force_z', -30.0)                    # 强制下潜时直接给的 Z 向力，负值表示下潜
        self.declare_parameter('force_dive_stop_depth', -0.3)                  # 强制下潜自动停止深度，z 小于等于该值后退出
        self.declare_parameter('enable_sway_control', False)                   # 是否启用左右平移闭环，实机漂移阶段建议关闭
        self.declare_parameter('enable_horizontal_buoyancy_projection', False)  # 是否把姿态导致的浮力投影补到水平力，乱漂时建议关闭
        self.declare_parameter('enable_yaw_hold', False)                       # 是否启用绝对 yaw 保持，磁力计不用时建议关闭
        self.declare_parameter('enable_roll_control', True)                    # 是否启用 roll 姿态闭环，仿真调试震荡时可关闭
        self.declare_parameter('enable_pitch_control', True)                   # 是否启用 pitch 姿态闭环，仿真调试震荡时可关闭
        self.declare_parameter('enable_buoyancy_feedforward', True)             # 是否启用固定浮力前馈，只作用在 Z 轴
        self.declare_parameter('estimated_buoyancy', 10.0)                     # 固定净浮力估计，单位 N，正值表示需要向下抵消
        self.declare_parameter('max_roll_torque', 5.0)                         # roll 姿态环最大输出力矩，单位 Nm
        self.declare_parameter('max_pitch_torque', 5.0)                        # pitch 姿态环最大输出力矩，单位 Nm
        self.declare_parameter('cascade_max_target_vz', 0.25)                  # 串级定深外环最大目标垂向速度，单位 m/s
        self.declare_parameter('cascade_z_integral_limit', 1.0)                # 串级定深外环积分限幅
        self.declare_parameter('cascade_vz_integral_limit', 20.0)              # 串级定深内环速度积分限幅
        self.declare_parameter('cascade_max_force_z', 30.0)                    # 串级定深内环最大 Z 向输出力，单位 N
        self.control_mode = str(self.get_parameter('control_mode').value)
        self.force_dive_force_z = float(self.get_parameter('force_dive_force_z').value)
        self.force_dive_stop_depth = float(self.get_parameter('force_dive_stop_depth').value)
        self.enable_sway_control = bool(self.get_parameter('enable_sway_control').value)
        self.enable_horizontal_buoyancy_projection = bool(
            self.get_parameter('enable_horizontal_buoyancy_projection').value
        )
        self.enable_yaw_hold = bool(self.get_parameter('enable_yaw_hold').value)
        self.enable_roll_control = bool(self.get_parameter('enable_roll_control').value)
        self.enable_pitch_control = bool(self.get_parameter('enable_pitch_control').value)
        self.enable_buoyancy_feedforward = bool(
            self.get_parameter('enable_buoyancy_feedforward').value
        )
        self.estimated_buoyancy = float(self.get_parameter('estimated_buoyancy').value)
        self.max_roll_torque = float(self.get_parameter('max_roll_torque').value)
        self.max_pitch_torque = float(self.get_parameter('max_pitch_torque').value)
        self.cascade_max_target_vz = float(self.get_parameter('cascade_max_target_vz').value)
        self.cascade_z_integral_limit = float(self.get_parameter('cascade_z_integral_limit').value)
        self.cascade_vz_integral_limit = float(self.get_parameter('cascade_vz_integral_limit').value)
        self.cascade_max_force_z = float(self.get_parameter('cascade_max_force_z').value)

        self.add_on_set_parameters_callback(self.on_param_update)

        # --- 2. 状态与目标缓存 ---
        self.current_pose = {'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        self.current_vel = {'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 'roll': 0.0, 'pitch': 0.0, 'vyaw': 0.0}
        
        self.target_vel = {'vx': 0.0, 'vy': 0.0, 'vyaw': 0.0} 
        self.target_pose = {'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        
        self.integrals = {
            'vx': 0.0,
            'vy': 0.0,
            'vyaw': 0.0,
            'z': 0.0,
            'vz': 0.0,
            'roll': 0.0,
            'pitch': 0.0,
            'yaw': 0.0,
        }

        self.force_dive_active = False

        # --- 3. ROS 2 通信总线 ---
        # 订阅直接状态估计：深度 z + IMU 姿态，x/y/vx/vy 由状态节点锁零
        self.create_subscription(Odometry, '/abyss/state/odom', self.odom_cb, 10)
        # 订阅外部遥控器/UI发来的目标深度/姿态
        self.create_subscription(PoseStamped, '/abyss/cmd/pose', self.setpoint_cb, 10)
        # 订阅外部遥控器/UI发来的目标速度
        self.create_subscription(Twist, '/abyss/cmd/vel', self.cmd_vel_cb, 10)
        self.create_subscription(Bool, '/abyss/cmd/force_dive', self.force_dive_cb, 10)
        
        # 发布给推力分配器的六自由度合力
        self.wrench_pub = self.create_publisher(Wrench, '/abyss/control/wrench', 10)
        
        self.dt = 0.02 
        self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info(
            f"保守混合控制器已启动：control_mode={self.control_mode}，"
            "当前控制器主要输出定深 Z 向力，水平电机可由手柄节点直接 PWM 控制，"
            f"定深闭环开启，roll 控制={'开' if self.enable_roll_control else '关'}，"
            f"pitch 控制={'开' if self.enable_pitch_control else '关'}。"
        )

    def on_param_update(self, params):
        updates = []
        force_dive_updates = {}
        mode_updates = {}
        limit_updates = {}
        scalar_updates = {}
        for param in params:
            if param.name == 'control_mode':
                value = str(param.value)
                if value not in ('hybrid', 'basic_depth', 'cascaded_depth'):
                    return SetParametersResult(
                        successful=False,
                        reason='control_mode must be hybrid, basic_depth, or cascaded_depth',
                    )
                mode_updates[param.name] = value
                continue

            if param.name in ('force_dive_force_z', 'force_dive_stop_depth'):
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
                force_dive_updates[param.name] = value
                continue

            if param.name in (
                'enable_sway_control',
                'enable_horizontal_buoyancy_projection',
                'enable_yaw_hold',
                'enable_roll_control',
                'enable_pitch_control',
                'enable_buoyancy_feedforward',
            ):
                try:
                    mode_updates[param.name] = self.parameter_to_bool(param.value)
                except ValueError as e:
                    return SetParametersResult(
                        successful=False,
                        reason=str(e),
                    )
                continue

            if param.name in (
                'max_roll_torque',
                'max_pitch_torque',
                'cascade_max_target_vz',
                'cascade_z_integral_limit',
                'cascade_vz_integral_limit',
                'cascade_max_force_z',
            ):
                try:
                    value = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be numeric',
                    )
                if not math.isfinite(value) or value < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{param.name} must be finite and >= 0.0',
                    )
                limit_updates[param.name] = value
                continue

            if param.name == 'estimated_buoyancy':
                try:
                    value = float(param.value)
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='estimated_buoyancy must be numeric',
                    )
                if not math.isfinite(value) or value < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='estimated_buoyancy must be finite and >= 0.0',
                    )
                scalar_updates[param.name] = value
                continue

            parts = param.name.split('_', 1)
            if len(parts) != 2:
                continue

            prefix, axis = parts
            if prefix not in ('kp', 'ki', 'kd') or axis not in self.pid_axes:
                continue

            try:
                value = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be numeric',
                )

            if not math.isfinite(value) or value < 0.0:
                return SetParametersResult(
                    successful=False,
                    reason=f'{param.name} must be a finite value >= 0.0',
                )

            updates.append((axis, {'kp': 'p', 'ki': 'i', 'kd': 'd'}[prefix], value))

        next_force_dive_force_z = force_dive_updates.get(
            'force_dive_force_z',
            self.force_dive_force_z,
        )
        next_force_dive_stop_depth = force_dive_updates.get(
            'force_dive_stop_depth',
            self.force_dive_stop_depth,
        )
        if next_force_dive_force_z > 0.0:
            return SetParametersResult(
                successful=False,
                reason='force_dive_force_z must be <= 0.0',
            )
        if next_force_dive_stop_depth >= 0.0:
            return SetParametersResult(
                successful=False,
                reason='force_dive_stop_depth must be < 0.0',
            )

        next_cascade_max_target_vz = limit_updates.get(
            'cascade_max_target_vz',
            self.cascade_max_target_vz,
        )
        next_cascade_max_force_z = limit_updates.get(
            'cascade_max_force_z',
            self.cascade_max_force_z,
        )
        if next_cascade_max_target_vz <= 0.0:
            return SetParametersResult(
                successful=False,
                reason='cascade_max_target_vz must be > 0.0',
            )
        if next_cascade_max_force_z <= 0.0:
            return SetParametersResult(
                successful=False,
                reason='cascade_max_force_z must be > 0.0',
            )

        for axis, gain_name, value in updates:
            self.pid_gains[axis][gain_name] = value
        self.force_dive_force_z = next_force_dive_force_z
        self.force_dive_stop_depth = next_force_dive_stop_depth
        for name, value in mode_updates.items():
            setattr(self, name, value)
        for name, value in limit_updates.items():
            setattr(self, name, value)
        for name, value in scalar_updates.items():
            setattr(self, name, value)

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
        raise ValueError('control mode parameters must be boolean')

    def quaternion_to_euler(self, q):
        sinr_cosp = 2 * (q.w * q.x + q.y * q.z)
        cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        sinp = 2 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(sinp) if abs(sinp) <= 1 else math.copysign(math.pi/2, sinp)
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    def odom_cb(self, msg):
        self.current_pose['z'] = msg.pose.pose.position.z
        r, p, y = self.quaternion_to_euler(msg.pose.pose.orientation)
        self.current_pose['roll'], self.current_pose['pitch'], self.current_pose['yaw'] = r, p, y
        
        self.current_vel['vx'] = msg.twist.twist.linear.x
        self.current_vel['vy'] = msg.twist.twist.linear.y
        self.current_vel['vz'] = msg.twist.twist.linear.z
        self.current_vel['roll'] = msg.twist.twist.angular.x
        self.current_vel['pitch'] = msg.twist.twist.angular.y
        self.current_vel['vyaw'] = msg.twist.twist.angular.z

    def setpoint_cb(self, msg):
        # 严禁上位机干扰姿态，只接收目标深度
        self.target_pose['z'] = msg.pose.position.z

    def cmd_vel_cb(self, msg):
        self.target_vel['vx'] = msg.linear.x
        self.target_vel['vy'] = msg.linear.y
        self.target_vel['vyaw'] = msg.angular.z

    def force_dive_cb(self, msg):
        active = bool(msg.data)
        if active == self.force_dive_active:
            return

        self.force_dive_active = active
        if active:
            self.get_logger().warn(
                f'强制下潜辅助已开启：浅于 {self.force_dive_stop_depth:.2f} m 时'
                f'叠加 {self.force_dive_force_z:.1f} N 向下力。'
            )
        else:
            self.get_logger().warn('强制下潜辅助已关闭。')

    def calculate_pid(self, axis, error, derivative, max_integral, max_output):
        gains = self.pid_gains[axis]
        kp = gains['p']
        ki = gains['i']
        kd = gains['d']
        
        if axis in ['yaw', 'roll', 'pitch'] and abs(error) < 0.035:
            self.integrals[axis] = 0.0
            output = - (kd * derivative)
        else:
            self.integrals[axis] += error * self.dt
            self.integrals[axis] = max(min(self.integrals[axis], max_integral), -max_integral)
            output = (kp * error) + (ki * self.integrals[axis]) - (kd * derivative)
            
        return max(min(output, max_output), -max_output)

    def depth_feedforward_force(self):
        if not self.enable_buoyancy_feedforward:
            return 0.0
        dynamic_buoyancy = self.estimated_buoyancy - (0.1 * abs(self.current_pose['z']))
        return -max(dynamic_buoyancy, 0.0)

    def force_dive_force_if_needed(self):
        if (
            self.force_dive_active
            and self.current_pose['z'] > self.force_dive_stop_depth
        ):
            return self.force_dive_force_z
        return 0.0

    def calculate_cascaded_depth_force(self, err_z):
        target_vz = self.calculate_pid(
            'z',
            err_z,
            0.0,
            self.cascade_z_integral_limit,
            self.cascade_max_target_vz,
        )
        err_vz = target_vz - self.current_vel['vz']
        force_z = self.calculate_pid(
            'vz',
            err_vz,
            0.0,
            self.cascade_vz_integral_limit,
            self.cascade_max_force_z,
        )
        force_z += self.depth_feedforward_force()
        force_z += self.force_dive_force_if_needed()
        return force_z

    def control_loop(self):
        # ================== 1. 速度与位置误差计算 ==================
        err_vx = self.target_vel['vx'] - self.current_vel['vx']
        if self.enable_sway_control:
            err_vy = self.target_vel['vy'] - self.current_vel['vy']
        else:
            err_vy = 0.0
        
        if abs(self.target_vel['vx']) < 0.01: self.integrals['vx'] = 0.0
        if (
            not self.enable_sway_control
            or abs(self.target_vel['vy']) < 0.01
        ):
            self.integrals['vy'] = 0.0
            
        err_z = self.target_pose['z'] - self.current_pose['z']
        err_roll = self.target_pose['roll'] - self.current_pose['roll']
        err_pitch = self.target_pose['pitch'] - self.current_pose['pitch']

        if self.control_mode in ('basic_depth', 'cascaded_depth'):
            if self.control_mode == 'cascaded_depth':
                force_z = self.calculate_cascaded_depth_force(err_z)
            else:
                self.integrals['vz'] = 0.0
                force_z = self.calculate_pid('z', err_z, self.current_vel['vz'], 30.0, 100.0)
                force_z += self.depth_feedforward_force()
                force_z += self.force_dive_force_if_needed()

            w = Wrench()
            w.force.z = force_z
            self.wrench_pub.publish(w)
            return

        # ================== 2. 智能双模态 Yaw 控制 ==================
        if abs(self.target_vel['vyaw']) > 0.01:
            err_vyaw = self.target_vel['vyaw'] - self.current_vel['vyaw']
            torque_z = self.calculate_pid('vyaw', err_vyaw, 0.0, 10.0, 20.0)
            self.target_pose['yaw'] = self.current_pose['yaw']
            self.integrals['yaw'] = 0.0 
        elif not self.enable_yaw_hold:
            torque_z = 0.0
            self.target_pose['yaw'] = self.current_pose['yaw']
            self.integrals['yaw'] = 0.0
            self.integrals['vyaw'] = 0.0
        else:
            err_yaw = self.target_pose['yaw'] - self.current_pose['yaw']
            err_yaw = math.atan2(math.sin(err_yaw), math.cos(err_yaw))
            torque_z = self.calculate_pid('yaw', err_yaw, self.current_vel['vyaw'], 10.0, 20.0)
            self.integrals['vyaw'] = 0.0 

        # ================== 3. 基础 PID 计算 ==================
        force_x_pid = self.calculate_pid('vx', err_vx, 0.0, 30.0, 100.0)
        force_y_pid = self.calculate_pid('vy', err_vy, 30.0, 30.0, 100.0)
        force_z_pid = self.calculate_pid('z', err_z, self.current_vel['vz'], 30.0, 100.0)
        
        if self.enable_roll_control:
            torque_x = self.calculate_pid(
                'roll',
                err_roll,
                self.current_vel['roll'],
                5.0,
                self.max_roll_torque,
            )
        else:
            self.integrals['roll'] = 0.0
            torque_x = 0.0

        if self.enable_pitch_control:
            torque_y = self.calculate_pid(
                'pitch',
                err_pitch,
                self.current_vel['pitch'],
                5.0,
                self.max_pitch_torque,
            )
        else:
            self.integrals['pitch'] = 0.0
            torque_y = 0.0

        # ================== 4. 固定浮力前馈与姿态投影 ==================
        roll = self.current_pose['roll']
        pitch = self.current_pose['pitch']

        # 4.1 深度物理衰减模型 (假设每深 1m 损失 0.1N 浮力)
        dynamic_buoyancy = self.estimated_buoyancy - (0.1 * abs(self.current_pose['z']))
        dynamic_buoyancy = max(dynamic_buoyancy, 0.0)

        # 4.2 姿态投影 (将向上的净浮力分配给 XYZ 三轴抵消)
        if self.enable_horizontal_buoyancy_projection:
            ff_x = dynamic_buoyancy * math.sin(pitch)
            ff_y = -dynamic_buoyancy * math.sin(roll) * math.cos(pitch)
        else:
            ff_x = 0.0
            ff_y = 0.0
        ff_z = -dynamic_buoyancy * math.cos(roll) * math.cos(pitch)

        # 4.3 最终推力合成
        force_x = force_x_pid + ff_x
        force_y = force_y_pid + ff_y if self.enable_sway_control else 0.0
        force_z = force_z_pid + (ff_z if self.enable_buoyancy_feedforward else 0.0)
        if (
            self.force_dive_active
            and self.current_pose['z'] > self.force_dive_stop_depth
        ):
            force_z += self.force_dive_force_z

        # ================== 5. 打包下发 ==================
        w = Wrench()
        w.force.x, w.force.y, w.force.z = force_x, force_y, force_z
        w.torque.x, w.torque.y, w.torque.z = torque_x, torque_y, torque_z
        self.wrench_pub.publish(w)

def main(args=None):
    rclpy.init(args=args)
    node = HybridROVController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
