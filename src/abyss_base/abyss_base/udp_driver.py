#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import socket
import threading
import struct
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

class UDPDriverNode(Node):
    def __init__(self):
        super().__init__('udp_driver_node')
        
        # --- 1. 参数配置 ---
        # 绑定上位机（此电脑）的 IP 和 监听端口
        # "0.0.0.0" 表示监听所有网卡，如果在固定局域网，建议写死上位机的静态IP (如 "192.168.1.100")
        self.local_ip = "0.0.0.0" 
        self.local_port = 8080    
        
        # --- 2. 初始化 ROS 2 发布者 ---
        # 参考 smarc2 架构，发布原始 IMU 和深度数据，准备喂给后期的 EKF 节点
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.depth_pub = self.create_publisher(Float32, '/depth/data_raw', 10)
        
        # --- 3. 初始化 UDP Socket ---
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((self.local_ip, self.local_port))
        self.get_logger().info(f"UDP Driver 启动，正在监听 {self.local_port} 端口...")
        
        # --- 4. 开启独立接收线程 ---
        self.receive_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.receive_thread.start()

    def receive_loop(self):
        """后台线程：死循环监听 UDP 数据包"""
        while rclpy.ok():
            try:
                # 假设单次最大接收 1024 字节
                data, addr = self.sock.recvfrom(1024) 
                self.parse_and_publish(data)
            except Exception as e:
                self.get_logger().error(f"接收出错: {e}")

    def parse_and_publish(self, data):
        """
        解析 STM32 发来的自定义通信协议
        假设 STM32 发送的数据结构为 (Little Endian):
        [Header 2 bytes] [Roll float 4b] [Pitch float 4b] [Yaw float 4b] [Depth float 4b] [Tail 2 bytes]
        总长度 = 20 字节
        """
        # 这里需要根据你在 STM32 (Windows 端开发) 实际打包的 C struct 来写解析逻辑
        # 这里的 '<2sffff2s' 只是一个例子 (小端序, 2字节字符, 4个float, 2字节字符)
        try:
            if len(data) == 20:
                header, roll, pitch, yaw, depth, tail = struct.unpack('<2sffff2s', data)
                
                if header == b'\xAA\xBB': # 假设帧头是 0xAA 0xBB
                    # 发布深度
                    depth_msg = Float32()
                    depth_msg.data = depth
                    self.depth_pub.publish(depth_msg)
                    
                    # 组装并发布 IMU (这里为了简便只填了姿态，实际应当转为四元数并填充角速度/加速度)
                    # 你可以在这里加入欧拉角转四元数的逻辑
                    self.get_logger().debug(f"收到有效数据: R:{roll:.2f} P:{pitch:.2f} Depth:{depth:.2f}m")
            else:
                self.get_logger().warn(f"收到未知长度数据包: {len(data)} bytes")
                
        except struct.error as e:
            self.get_logger().error(f"解包失败: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UDPDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close() # 安全关闭套接字
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()