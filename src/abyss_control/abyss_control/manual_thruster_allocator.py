#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Wrench
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ManualThrusterAllocator(Node):
    def __init__(self):
        super().__init__('manual_thruster_allocator')

        self.declare_parameter('allocation_mode', 'basic_depth')       # 分配模式：basic_depth 或 manual_6dof
        self.declare_parameter('max_abs_thrust', 10.0)                 # 单路推力限幅，单位 N
        self.declare_parameter('heave_scale', 0.25)                    # Z 向总力分到每个垂推的比例，4 垂推通常为 0.25
        self.declare_parameter('surge_scale', 0.5)                     # X 向总力分到每个水平推进器的比例
        self.declare_parameter('yaw_scale', 0.5)                       # yaw 力矩到水平推进器差动的比例
        self.declare_parameter('roll_scale', 0.0)                      # roll 力矩到垂推左右差动的比例，基础定深默认关闭
        self.declare_parameter('pitch_scale', 0.0)                     # pitch 力矩到垂推前后差动的比例，基础定深默认关闭

        self.motor_names = [
            'thruster_l1',
            'thruster_l2',
            'thruster_s1',
            'thruster_s3',
            'thruster_s2',
            'thruster_s4',
        ]
        self.apply_params_from_node()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.thrust_pub = self.create_publisher(JointState, '/abyss/control/thrust', 10)
        self.create_subscription(Wrench, '/abyss/control/wrench', self.wrench_cb, 10)

        self.get_logger().warn(
            f'手写推力分配器已启动：allocation_mode={self.allocation_mode}，'
            '不读取 URDF/TAM；基础定深模式只驱动四个垂推。'
        )

    def apply_params_from_node(self):
        self.allocation_mode = str(self.get_parameter('allocation_mode').value)
        self.max_abs_thrust = float(self.get_parameter('max_abs_thrust').value)
        self.heave_scale = float(self.get_parameter('heave_scale').value)
        self.surge_scale = float(self.get_parameter('surge_scale').value)
        self.yaw_scale = float(self.get_parameter('yaw_scale').value)
        self.roll_scale = float(self.get_parameter('roll_scale').value)
        self.pitch_scale = float(self.get_parameter('pitch_scale').value)

    def on_param_update(self, params):
        next_values = {
            'allocation_mode': self.allocation_mode,
            'max_abs_thrust': self.max_abs_thrust,
            'heave_scale': self.heave_scale,
            'surge_scale': self.surge_scale,
            'yaw_scale': self.yaw_scale,
            'roll_scale': self.roll_scale,
            'pitch_scale': self.pitch_scale,
        }

        for param in params:
            if param.name not in next_values:
                continue
            if param.name == 'allocation_mode':
                value = str(param.value)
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
            next_values[param.name] = value

        reason = self.validate_params(next_values)
        if reason:
            return SetParametersResult(successful=False, reason=reason)

        for name, value in next_values.items():
            setattr(self, name, value)
        return SetParametersResult(successful=True)

    def validate_params(self, values):
        if values['allocation_mode'] not in ('basic_depth', 'manual_6dof'):
            return 'allocation_mode must be basic_depth or manual_6dof'
        if values['max_abs_thrust'] <= 0.0:
            return 'max_abs_thrust must be > 0.0'
        return ''

    def clamp(self, value):
        return max(min(float(value), self.max_abs_thrust), -self.max_abs_thrust)

    def wrench_cb(self, msg):
        heave = self.heave_scale * msg.force.z

        if self.allocation_mode == 'basic_depth':
            efforts = [0.0, 0.0, heave, heave, heave, heave]
        else:
            surge = self.surge_scale * msg.force.x
            yaw = self.yaw_scale * msg.torque.z
            roll = self.roll_scale * msg.torque.x
            pitch = self.pitch_scale * msg.torque.y

            efforts = [
                surge + yaw,
                surge - yaw,
                heave + roll + pitch,
                heave - roll + pitch,
                heave + roll - pitch,
                heave - roll - pitch,
            ]

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(self.motor_names)
        out.effort = [self.clamp(value) for value in efforts]
        self.thrust_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ManualThrusterAllocator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
