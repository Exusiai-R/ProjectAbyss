#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Wrench

class GzForceTranslator(Node):
    def __init__(self):
        super().__init__('gz_force_translator')
        
        # 1. 订阅主链路推力管理器输出，不改变主链路发布话题
        self.create_subscription(JointState, '/abyss/control/thrust', self.thrust_cb, 10)
        
        # 2. 为 Gazebo 的 6 个插件创建 Wrench 发布者
        self.pubs = {
            'thruster_s1': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_s1', 10),
            'thruster_s2': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_s2', 10),
            'thruster_s3': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_s3', 10),
            'thruster_s4': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_s4', 10),
            'thruster_l1': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_l1', 10),
            'thruster_l2': self.create_publisher(Wrench, '/abyss/hardware/cmd_thruster_l2', 10),
        }
        self.get_logger().info("仿真神经翻译器已启动，正在桥接推力数据到 Gazebo...")

    def thrust_cb(self, msg):
        if len(msg.effort) < len(msg.name):
            self.get_logger().warn(
                f"JointState effort 数量不足: name={len(msg.name)}, effort={len(msg.effort)}，本帧已忽略。"
            )
            return

        # 遍历 JointState 里的 6 个电机
        for i, name in enumerate(msg.name):
            if name in self.pubs:
                w = Wrench()
                effort = msg.effort[i]
                
                # 【极其关键】物理映射！
                # 根据你 URDF 里的设定：
                # 垂直电机 (s1-s4) 的 axis 是 "0 0 -1"，所以推力要沿 Z 轴反向施加
                if name.startswith('thruster_s'):
                    w.force.z = -effort
                # 水平电机 (l1-l2) 的 axis 是 "0 0 1"，推力沿 Z 轴正向施加
                elif name.startswith('thruster_l'):
                    w.force.z = effort
                    
                self.pubs[name].publish(w)

def main(args=None):
    rclpy.init(args=args)
    node = GzForceTranslator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
