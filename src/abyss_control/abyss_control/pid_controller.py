#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Wrench, PoseStamped, Twist
from rcl_interfaces.msg import SetParametersResult

class HybridROVController(Node):
    def __init__(self):
        super().__init__('abyss_hybrid_controller')
        
        # --- 1. 参数声明 ---
        pid_defaults = {
            'vx':    {'p': 50.0, 'i': 5.0,  'd': 0.0}, 
            'vy':    {'p': 50.0, 'i': 5.0,  'd': 0.0}, 
            'vyaw':  {'p': 20.0, 'i': 2.0,  'd': 0.0},  # 灵活转弯的角速度环
            'z':     {'p': 20.0, 'i': 0.0,  'd': 15.0}, 
            'roll':  {'p': 20.0, 'i': 0.0,  'd': 5.0},  
            'pitch': {'p': 20.0, 'i': 0.0,  'd': 5.0},  
            'yaw':   {'p': 5.0,  'i': 0.0,  'd': 2.0}   # 温和的锁死参数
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

        self.add_on_set_parameters_callback(self.on_param_update)

        # --- 2. 状态与目标缓存 ---
        self.current_pose = {'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        self.current_vel = {'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 'roll': 0.0, 'pitch': 0.0, 'vyaw': 0.0}
        
        self.target_vel = {'vx': 0.0, 'vy': 0.0, 'vyaw': 0.0} 
        self.target_pose = {'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
        
        self.integrals = {'vx': 0.0, 'vy': 0.0, 'vyaw': 0.0, 'z': 0.0, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}

        # --- 智能浮力观测器 (DOB) 内存 ---
        self.estimated_buoyancy = 10.0  # 初始猜测净浮力为 10N
        self.adaptation_rate = 0.01     # 在线学习率

        # --- 3. ROS 2 通信总线 ---
        # --- 3. ROS 2 通信总线 ---
        # 订阅 EKF 滤波后的完整状态
        self.create_subscription(Odometry, '/abyss/estimate/odom', self.odom_cb, 10)
        # 订阅外部遥控器/UI发来的目标深度/姿态
        self.create_subscription(PoseStamped, '/abyss/cmd/pose', self.setpoint_cb, 10)
        # 订阅外部遥控器/UI发来的目标速度
        self.create_subscription(Twist, '/abyss/cmd/vel', self.cmd_vel_cb, 10)
        
        # 发布给推力分配器的六自由度合力
        self.wrench_pub = self.create_publisher(Wrench, '/abyss/actuation/wrench', 10)
        
        self.dt = 0.02 
        self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info("工业级混合大脑已启动 (双模态Yaw + DOB自适应浮力学习)...")

    def on_param_update(self, params):
        updates = []
        for param in params:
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

        for axis, gain_name, value in updates:
            self.pid_gains[axis][gain_name] = value

        return SetParametersResult(successful=True)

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

    def control_loop(self):
        # ================== 1. 速度与位置误差计算 ==================
        err_vx = self.target_vel['vx'] - self.current_vel['vx']
        err_vy = self.target_vel['vy'] - self.current_vel['vy']
        
        if abs(self.target_vel['vx']) < 0.01: self.integrals['vx'] = 0.0
        if abs(self.target_vel['vy']) < 0.01: self.integrals['vy'] = 0.0
            
        err_z = self.target_pose['z'] - self.current_pose['z']
        err_roll = self.target_pose['roll'] - self.current_pose['roll']
        err_pitch = self.target_pose['pitch'] - self.current_pose['pitch']

        # ================== 2. 智能双模态 Yaw 控制 ==================
        if abs(self.target_vel['vyaw']) > 0.01:
            err_vyaw = self.target_vel['vyaw'] - self.current_vel['vyaw']
            torque_z = self.calculate_pid('vyaw', err_vyaw, 0.0, 10.0, 20.0)
            self.target_pose['yaw'] = self.current_pose['yaw']
            self.integrals['yaw'] = 0.0 
        else:
            err_yaw = self.target_pose['yaw'] - self.current_pose['yaw']
            err_yaw = math.atan2(math.sin(err_yaw), math.cos(err_yaw))
            torque_z = self.calculate_pid('yaw', err_yaw, self.current_vel['vyaw'], 10.0, 20.0)
            self.integrals['vyaw'] = 0.0 

        # ================== 3. 基础 PID 计算 ==================
        force_x_pid = self.calculate_pid('vx', err_vx, 0.0, 30.0, 100.0)
        force_y_pid = self.calculate_pid('vy', err_vy, 30.0, 30.0, 100.0)
        force_z_pid = self.calculate_pid('z', err_z, self.current_vel['vz'], 30.0, 100.0)
        
        torque_x = self.calculate_pid('roll', err_roll, self.current_vel['roll'], 5.0, 5.0)
        torque_y = self.calculate_pid('pitch', err_pitch, self.current_vel['pitch'], 5.0, 5.0)

        # ================== 4. DOB 自适应浮力学习与姿态前馈 ==================
        roll = self.current_pose['roll']
        pitch = self.current_pose['pitch']
        
        # 4.1 在线学习浮力差 (仅在悬停和水平状态下学习)
        if abs(self.current_vel['vz']) < 0.05 and abs(pitch) < 0.1 and abs(roll) < 0.1:
            self.estimated_buoyancy -= force_z_pid * self.adaptation_rate * self.dt
            self.estimated_buoyancy = max(min(self.estimated_buoyancy, 40.0), 0.0)
            
        # 4.2 深度物理衰减模型 (假设每深 1m 损失 0.1N 浮力)
        dynamic_buoyancy = self.estimated_buoyancy - (0.1 * abs(self.current_pose['z']))
        dynamic_buoyancy = max(dynamic_buoyancy, 0.0)

        # 4.3 姿态投影 (将向上的净浮力分配给 XYZ 三轴抵消)
        ff_x = dynamic_buoyancy * math.sin(pitch)
        ff_y = -dynamic_buoyancy * math.sin(roll) * math.cos(pitch)
        ff_z = -dynamic_buoyancy * math.cos(roll) * math.cos(pitch)

        # 4.4 最终推力合成
        force_x = force_x_pid + ff_x
        force_y = force_y_pid + ff_y
        force_z = force_z_pid + ff_z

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
