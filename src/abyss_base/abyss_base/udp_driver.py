#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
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

        # --- 2. ROS 2 话题发布 (上报传感器与调试数据) ---
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.depth_pub = self.create_publisher(Odometry, '/abyss/depth/data_raw', 10)
        self.status_pub = self.create_publisher(Float32MultiArray, '/abyss/base/status', 10)
        
        # 【新增】发布实际下发的 PWM 数组，供调试使用
        self.debug_pwm_pub = self.create_publisher(Int16MultiArray, '/abyss/debug/pwm_out', 10)

        # --- 3. ROS 2 话题订阅 ---
        self.create_subscription(JointState, '/abyss/hardware/cmd_thrust', self.thrust_cb, 10)
        self.create_subscription(UInt8, '/abyss/control/claw_cmd', self.claw_cb, 10)

        self.force_data = [0.0] * 6 
        self.extra_pwm = [0] * 3
        self.claw_state = 0x00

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
                    s1, s2, s3, s4, s5 = parsed[10:15]

                    current_time = self.get_clock().now().to_msg()

                    imu_msg = Imu()
                    imu_msg.header.stamp = current_time
                    imu_msg.header.frame_id = "imu_link"
                    imu_msg.linear_acceleration.x = ax
                    imu_msg.linear_acceleration.y = ay
                    imu_msg.linear_acceleration.z = az
                    imu_msg.angular_velocity.x = math.radians(gx)
                    imu_msg.angular_velocity.y = math.radians(gy)
                    imu_msg.angular_velocity.z = math.radians(gz)
                    self.imu_pub.publish(imu_msg)

                    odom_msg = Odometry()
                    odom_msg.header.stamp = current_time
                    odom_msg.header.frame_id = "odom"
                    odom_msg.child_frame_id = "base_link"
                    odom_msg.pose.pose.position.z = float(s1)
                    self.depth_pub.publish(odom_msg)

                    status_msg = Float32MultiArray()
                    status_msg.data = [temp, status, s1, s2, s3, s4, s5]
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
        for i, name in enumerate(msg.name):
            if name in motor_names:
                idx = motor_names.index(name)
                self.force_data[idx] = msg.effort[i]

    def claw_cb(self, msg):
        self.claw_state = msg.data

    def bldc_force_to_pwm(self, force):
        if abs(force) < 0.05:
            return 1500
        deadband = 25  
        k_coef = 73.0
        sign = 1.0 if force > 0 else -1.0
        pwm = 1500 + (sign * deadband) + (sign * k_coef * math.sqrt(abs(force)))
        return int(max(min(pwm, 1900), 1100))
        
    def dc_force_to_pwm(self, force):
        if abs(force) < 0.02:
            return 1500
        deadband = 30  
        force = max(min(force, 2.45), -1.5)
        if force > 0:
            pwm = 1500 + deadband + 236.0 * math.sqrt(force)
        else:
            pwm = 1500 - deadband - 280.0 * math.sqrt(abs(force))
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