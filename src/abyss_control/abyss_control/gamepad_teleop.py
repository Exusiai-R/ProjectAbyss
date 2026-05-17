#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import UInt8
class GamepadTeleop(Node):
    def __init__(self):
        super().__init__('abyss_gamepad_teleop')
        self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.vel_pub = self.create_publisher(Twist, '/abyss/cmd/vel', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/abyss/cmd/pose', 10)
        self.claw_pub = self.create_publisher(UInt8, '/abyss/cmd/claw', 10)
        
        self.AXIS_SURGE = 1      
        self.AXIS_SWAY = 0       
        self.AXIS_YAW = 3        # 右摇杆索引
        self.AXIS_DPAD_HEAVE = 7 
        
        self.target_z = 0.0
        self.last_dpad_val = 0.0

    def apply_deadzone(self, value, deadzone=0.1): # 死区给到 10%
        return value if abs(value) > deadzone else 0.0

    def joy_cb(self, msg):
        # ====== 调试诊断：实时监控硬件信号 ======
        # 提取绝对值大于 0.05 的轴（过滤掉物理死区的微小抖动）
        active_axes = {i: round(val, 2) for i, val in enumerate(msg.axes) if abs(val) > 0.05}
        # 提取当前值为 1 的按键
        active_btns = [i for i, val in enumerate(msg.buttons) if val == 1]
        
        # 只要有任何摇杆或按键被触发，就打印出来
        if active_axes or active_btns:
            self.get_logger().info(f"⚡ 硬件输入 -> 轴: {active_axes} | 按键: {active_btns}")
        # ========================================

        # 1. 速度指令 (X, Y, Yaw 全走速度环！)
        tw = Twist()
        tw.linear.x = self.apply_deadzone(msg.axes[self.AXIS_SURGE]) * 1.0
        tw.linear.y = self.apply_deadzone(msg.axes[self.AXIS_SWAY]) * 1.0
        # 右摇杆直接下发角速度 (最大 1.5 rad/s)
        tw.angular.z = self.apply_deadzone(msg.axes[self.AXIS_YAW]) * 1.5
        self.vel_pub.publish(tw)

        # 2. 十字键定深逻辑 (位置指令)
        dpad_val = msg.axes[self.AXIS_DPAD_HEAVE]
        if dpad_val != self.last_dpad_val and dpad_val != 0:
            if dpad_val > 0.5: self.target_z += 0.2
            elif dpad_val < -0.5: self.target_z -= 0.2
            self.target_z = min(self.target_z, 0.0) 
            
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