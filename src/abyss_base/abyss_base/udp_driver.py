#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, MagneticField
from nav_msgs.msg import Odometry
# 【新增】引入 Int16MultiArray 用于发布 PWM 数组
from std_msgs.msg import Float32MultiArray, UInt8, Int16MultiArray
import socket
import struct
import threading
import math

class UDPDriverNode(Node):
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

        self.force_data = [0.0] * 6 
        self.extra_pwm = [0] * 3
        self.claw_state = 0x00
        self.declare_parameter('magnetic_field_scale', 1.0)

        self.receive_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.receive_thread.start()

        self.create_timer(0.02, self.transmit_loop)

        self.get_logger().info(f"UDP 驱动启动完毕 (端口: {self.udp_port})。已开放 PWM 调试监控节点。")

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

                    current_time = self.get_clock().now().to_msg()
                    magnetic_field_scale = self.get_parameter('magnetic_field_scale').value

                    imu_msg = Imu()
                    imu_msg.header.stamp = current_time
                    imu_msg.header.frame_id = "imu_link"
                    imu_msg.orientation_covariance[0] = -1.0
                    imu_msg.linear_acceleration.x = ax
                    imu_msg.linear_acceleration.y = ay
                    imu_msg.linear_acceleration.z = az
                    imu_msg.angular_velocity.x = math.radians(gx)
                    imu_msg.angular_velocity.y = math.radians(gy)
                    imu_msg.angular_velocity.z = math.radians(gz)
                    self.imu_pub.publish(imu_msg)

                    mag_msg = MagneticField()
                    mag_msg.header.stamp = current_time
                    mag_msg.header.frame_id = "imu_link"
                    mag_msg.magnetic_field.x = float(mag_x) * magnetic_field_scale
                    mag_msg.magnetic_field.y = float(mag_y) * magnetic_field_scale
                    mag_msg.magnetic_field.z = float(mag_z) * magnetic_field_scale
                    self.mag_pub.publish(mag_msg)

                    odom_msg = Odometry()
                    odom_msg.header.stamp = current_time
                    odom_msg.header.frame_id = "odom"
                    odom_msg.child_frame_id = "base_link"
                    odom_msg.pose.pose.position.z = float(depth)
                    self.depth_pub.publish(odom_msg)

                    status_msg = Float32MultiArray()
                    status_msg.data = [temp, status, mag_x, mag_y, mag_z, depth, s5]
                    self.status_pub.publish(status_msg)

            except Exception as e:
                self.get_logger().error(f"UDP 接收异常: {e}")

    def thrust_cb(self, msg):
        motor_names = [
            'thruster_l1', 
            'thruster_l2', 
            'thruster_s1', 
            'thruster_s2', 
            'thruster_s3', 
            'thruster_s4'  
        ]
        if len(msg.effort) < len(msg.name):
            self.get_logger().warn(
                f"JointState effort 数量不足: name={len(msg.name)}, effort={len(msg.effort)}，本帧已忽略。"
            )
            return

        for i, name in enumerate(msg.name):
            if name in motor_names:
                idx = motor_names.index(name)
                self.force_data[idx] = msg.effort[i]

    def claw_cb(self, msg):
        self.claw_state = msg.data

    def bldc_force_to_pwm(self, force):
        """【水平无刷电机】非线性(开方)推力预测模型"""
        if abs(force) < 0.05:
            return 1500
        # 2. 定义电调死区和预测系数 K
        deadband = 25  # 无刷电调死区补偿 (1475~1525)
        k_coef = 73.0  # 我们刚才通过 30N 极值推算出的 K 系数
        
        # 3. 核心数学预测公式：PWM = 1500 ± 死区 ± K * sqrt(|Force|)
        sign = 1.0 if force > 0 else -1.0
        pwm = 1500 + (sign * deadband) + (sign * k_coef * math.sqrt(abs(force)))
        
        return int(max(min(pwm, 1900), 1100))
        
    def dc_force_to_pwm(self, force):
        """【垂直打窝船有刷电机】非对称、非线性(开方)推力预测模型"""
        if abs(force) < 0.02:
            return 1500
            
        deadband = 30  # 有刷电调通常死区更大 (1470~1530)
        
        # 1. 物理限幅：算法要的力再大，物理上也只能输出 2.45N 和 -1.5N
        force = max(min(force, 2.45), -1.5)
        
        # 2. 核心数学预测公式 (正反转分开预测)
        if force > 0:
            # 正向：推力上限大，K 系数较小
            k_forward = 236.0 
            pwm = 1500 + deadband + k_forward * math.sqrt(force)
        else:
            # 反向：被挡水导致效率低，需要更大的 K 系数才能逼出推力
            k_backward = 302.0 
            pwm = 1500 - deadband - k_backward * math.sqrt(abs(force))
            
        return int(max(min(pwm, 1900), 1100))

    def transmit_loop(self):
        if self.rov_address is None:
            return  

        pwm_m1 = self.bldc_force_to_pwm(self.force_data[0])
        pwm_m2 = self.bldc_force_to_pwm(self.force_data[1])
        pwm_m3 = self.dc_force_to_pwm(self.force_data[2])
        pwm_m4 = self.dc_force_to_pwm(self.force_data[3])
        pwm_m5 = self.dc_force_to_pwm(self.force_data[4])
        pwm_m6 = self.dc_force_to_pwm(self.force_data[5])

        # 【新增】将计算出的 6 路 PWM 打包发布到 ROS 网络
        pwm_out_msg = Int16MultiArray()
        pwm_out_msg.data = [pwm_m1, pwm_m2, pwm_m3, pwm_m4, pwm_m5, pwm_m6]
        self.debug_pwm_pub.publish(pwm_out_msg)

        pack_fmt = '<BB9HBB'
        try:
            pkt = struct.pack(pack_fmt,
                0x5A, 0xA5,                             
                pwm_m1, pwm_m2,                         
                pwm_m3, pwm_m4, pwm_m5, pwm_m6,         
                self.extra_pwm[0], self.extra_pwm[1], self.extra_pwm[2], 
                self.claw_state,                        
                0xBB                                    
            )
            self.sock.sendto(pkt, self.rov_address)
        except Exception as e:
            self.get_logger().error(f"UDP 发送异常: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UDPDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
