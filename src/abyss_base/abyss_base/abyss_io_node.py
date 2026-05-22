#!/usr/bin/env python3
import math
import socket
import struct
import threading
from copy import deepcopy

import rclpy
from abyss_msgs.msg import AbyssDebug
from geometry_msgs.msg import TransformStamped, Wrench
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, MagneticField
from std_msgs.msg import UInt8
from tf2_ros import TransformBroadcaster


THRUSTER_ORDER = [
    'thruster_l1',
    'thruster_l2',
    'thruster_s1',
    'thruster_s3',
    'thruster_s2',
    'thruster_s4',
]

JOINT_STATE_ORDER = [
    'thruster_l1',
    'thruster_l2',
    'thruster_s1',
    'thruster_s2',
    'thruster_s3',
    'thruster_s4',
]

SIM_FORCE_TOPICS = {
    'thruster_s1': '/abyss/sim/actuation/cmd_thruster_s1',
    'thruster_s2': '/abyss/sim/actuation/cmd_thruster_s2',
    'thruster_s3': '/abyss/sim/actuation/cmd_thruster_s3',
    'thruster_s4': '/abyss/sim/actuation/cmd_thruster_s4',
    'thruster_l1': '/abyss/sim/actuation/cmd_thruster_l1',
    'thruster_l2': '/abyss/sim/actuation/cmd_thruster_l2',
}


def quaternion_to_euler_deg(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 1e-9:
        return 0.0, 0.0, 0.0

    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm

    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(sinp) if abs(sinp) <= 1.0 else math.copysign(math.pi / 2.0, sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class AbyssIONode(Node):
    def __init__(self):
        super().__init__('abyss_io_node')

        self.declare_parameter('mode', 'real')
        self.mode = str(self.get_parameter('mode').value).lower()
        if self.mode not in ('real', 'sim'):
            raise ValueError("abyss_io_node mode must be 'real' or 'sim'")

        self.rov_address = None
        self.sock = None
        self.receive_thread = None
        self.claw_state = 0x00

        self.motor_names = list(THRUSTER_ORDER)
        self.force_data = [0.0] * len(self.motor_names)
        self.pwm_data = [1500] * len(self.motor_names)
        self.extra_pwm = [0] * 3

        self.current_depth = 0.0
        self.temperature_c = 25.0
        self.hardware_status = 0.0

        self.latest_imu_raw = Imu()
        self.latest_imu_filtered = Imu()
        self.latest_mag = MagneticField()
        self.latest_odom = Odometry()

        self.declare_parameters()
        self.add_on_set_parameters_callback(self.on_param_update)

        self.imu_raw_pub = self.create_publisher(Imu, '/abyss/sensors/imu_raw', 10)
        self.mag_pub = self.create_publisher(MagneticField, '/abyss/sensors/mag', 10)
        self.depth_pub = self.create_publisher(Odometry, '/abyss/sensors/depth', 10)
        self.debug_pub = self.create_publisher(AbyssDebug, '/abyss/debug/summary', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)

        self.create_subscription(JointState, '/abyss/actuation/thrust', self.thrust_cb, 10)
        self.create_subscription(UInt8, '/abyss/cmd/claw', self.claw_cb, 10)
        self.create_subscription(Imu, '/abyss/sensors/imu', self.filtered_imu_cb, 10)
        self.create_subscription(Odometry, '/abyss/estimate/odom', self.odom_cb, 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.sim_force_pubs = {}
        self.imu_filtered_pub = None

        if self.mode == 'real':
            self.start_udp()
        else:
            self.start_sim_bridge()

        self.create_timer(1.0 / self.joint_state_publish_rate, self.publish_joint_states)
        self.create_timer(1.0 / self.debug_publish_rate, self.publish_debug_summary)
        self.create_timer(0.02, self.periodic_io)

        self.get_logger().info(f'Abyss IO node started in {self.mode!r} mode.')

    def declare_parameters(self):
        self.declare_parameter('udp_port', 8888)
        self.declare_parameter('joint_state_publish_rate', 20.0)
        self.declare_parameter('debug_publish_rate', 20.0)
        self.declare_parameter('publish_ground_truth_tf', True)
        self.declare_parameter('ground_truth_parent_frame', 'odom')
        self.declare_parameter('ground_truth_child_frame', 'base_link')

        defaults = {
            'magnetic_field_scale': 1e-6,
            'sim_temperature': 25.0,
            'sim_status': 0.0,
            'sim_magnetic_field_x': 0.0,
            'sim_magnetic_field_y': 0.0,
            'sim_magnetic_field_z': 0.0,
            'pwm_neutral': 1500.0,
            'pwm_min': 1100.0,
            'pwm_max': 1900.0,
            'bldc_force_deadzone': 0.05,
            'bldc_pwm_deadband': 25.0,
            'bldc_k': 73.0,
            'dc_force_deadzone': 0.02,
            'dc_pwm_deadband': 30.0,
            'dc_k_forward': 236.0,
            'dc_k_backward': 302.0,
            'dc_min_force': -1.5,
            'dc_max_force': 2.45,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.udp_port = int(self.get_parameter('udp_port').value)
        self.joint_state_publish_rate = self.read_positive_float('joint_state_publish_rate', 20.0)
        self.debug_publish_rate = self.read_positive_float('debug_publish_rate', 20.0)
        self.publish_ground_truth_tf = bool(self.get_parameter('publish_ground_truth_tf').value)
        self.ground_truth_parent_frame = str(self.get_parameter('ground_truth_parent_frame').value)
        self.ground_truth_child_frame = str(self.get_parameter('ground_truth_child_frame').value)
        self.apply_runtime_params({
            name: float(self.get_parameter(name).value)
            for name in defaults
        })
        self.temperature_c = self.sim_temperature
        self.hardware_status = self.sim_status
        self.pwm_data = self.compute_pwm_data()

    def read_positive_float(self, name, fallback):
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            return fallback
        return value

    def current_runtime_params(self):
        return {
            'magnetic_field_scale': self.magnetic_field_scale,
            'sim_temperature': self.sim_temperature,
            'sim_status': self.sim_status,
            'sim_magnetic_field_x': self.sim_magnetic_field_x,
            'sim_magnetic_field_y': self.sim_magnetic_field_y,
            'sim_magnetic_field_z': self.sim_magnetic_field_z,
            'pwm_neutral': self.pwm_neutral,
            'pwm_min': self.pwm_min,
            'pwm_max': self.pwm_max,
            'bldc_force_deadzone': self.bldc_force_deadzone,
            'bldc_pwm_deadband': self.bldc_pwm_deadband,
            'bldc_k': self.bldc_k,
            'dc_force_deadzone': self.dc_force_deadzone,
            'dc_pwm_deadband': self.dc_pwm_deadband,
            'dc_k_forward': self.dc_k_forward,
            'dc_k_backward': self.dc_k_backward,
            'dc_min_force': self.dc_min_force,
            'dc_max_force': self.dc_max_force,
        }

    def apply_runtime_params(self, values):
        for name, value in values.items():
            setattr(self, name, float(value))

    def validate_runtime_params(self, values):
        for name, value in values.items():
            if not math.isfinite(value):
                return f'{name} must be finite'
        if values['magnetic_field_scale'] <= 0.0:
            return 'magnetic_field_scale must be > 0.0'
        if not values['pwm_min'] < values['pwm_neutral'] < values['pwm_max']:
            return 'pwm_min < pwm_neutral < pwm_max is required'
        if values['bldc_force_deadzone'] < 0.0 or values['dc_force_deadzone'] < 0.0:
            return 'force deadzone values must be >= 0.0'
        if values['bldc_pwm_deadband'] < 0.0 or values['dc_pwm_deadband'] < 0.0:
            return 'PWM deadband values must be >= 0.0'
        if values['bldc_k'] < 0.0 or values['dc_k_forward'] < 0.0 or values['dc_k_backward'] < 0.0:
            return 'PWM force coefficients must be >= 0.0'
        if not values['dc_min_force'] < 0.0 < values['dc_max_force']:
            return 'dc_min_force < 0.0 < dc_max_force is required'
        return ''

    def on_param_update(self, params):
        next_values = self.current_runtime_params()
        next_publish_ground_truth_tf = self.publish_ground_truth_tf
        next_ground_truth_parent_frame = self.ground_truth_parent_frame
        next_ground_truth_child_frame = self.ground_truth_child_frame

        for param in params:
            if param.name == 'mode':
                return SetParametersResult(
                    successful=False,
                    reason='mode cannot be changed at runtime',
                )
            if param.name == 'publish_ground_truth_tf':
                next_publish_ground_truth_tf = bool(param.value)
                continue
            if param.name == 'ground_truth_parent_frame':
                next_ground_truth_parent_frame = str(param.value)
                continue
            if param.name == 'ground_truth_child_frame':
                next_ground_truth_child_frame = str(param.value)
                continue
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
        if not next_ground_truth_parent_frame or not next_ground_truth_child_frame:
            return SetParametersResult(
                successful=False,
                reason='ground truth TF frame names must not be empty',
            )

        self.apply_runtime_params(next_values)
        self.publish_ground_truth_tf = next_publish_ground_truth_tf
        self.ground_truth_parent_frame = next_ground_truth_parent_frame
        self.ground_truth_child_frame = next_ground_truth_child_frame
        self.temperature_c = self.sim_temperature if self.mode == 'sim' else self.temperature_c
        self.hardware_status = self.sim_status if self.mode == 'sim' else self.hardware_status
        self.pwm_data = self.compute_pwm_data()
        return SetParametersResult(successful=True)

    def start_udp(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', self.udp_port))
        self.receive_thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.receive_thread.start()

    def start_sim_bridge(self):
        self.imu_filtered_pub = self.create_publisher(Imu, '/abyss/sensors/imu', 10)
        self.sim_force_pubs = {
            name: self.create_publisher(Wrench, topic, 10)
            for name, topic in SIM_FORCE_TOPICS.items()
        }
        self.create_subscription(Imu, '/abyss/sim/raw/imu', self.sim_imu_cb, 10)
        self.create_subscription(Odometry, '/abyss/sim/raw/depth', self.sim_depth_cb, 10)
        self.create_subscription(Odometry, '/abyss/sim/ground_truth/odom', self.sim_truth_cb, 10)

    def receive_loop(self):
        unpack_fmt = '<BB13fB'
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                if len(data) != 55 or data[0] != 0xA5 or data[1] != 0x5A:
                    continue

                ck = 0
                for i in range(54):
                    ck ^= data[i]
                if ck != data[54]:
                    continue

                if self.rov_address != addr:
                    self.rov_address = addr
                    self.get_logger().info(f'Locked ROV UDP endpoint: {addr[0]}:{addr[1]}')

                parsed = struct.unpack(unpack_fmt, data)
                self.publish_real_sensor_frame(parsed)

            except OSError:
                return
            except Exception as exc:
                self.get_logger().error(f'UDP receive error: {exc}')

    def publish_real_sensor_frame(self, parsed):
        ax, ay, az = parsed[2], parsed[3], parsed[4]
        gx, gy, gz = parsed[5], parsed[6], parsed[7]
        temp, status = parsed[8], parsed[9]
        mag_x, mag_y, mag_z, depth = parsed[10], parsed[11], parsed[12], parsed[13]

        now = self.get_clock().now().to_msg()

        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = 'imu_link'
        imu_msg.orientation_covariance[0] = -1.0
        imu_msg.linear_acceleration.x = ax
        imu_msg.linear_acceleration.y = ay
        imu_msg.linear_acceleration.z = az
        imu_msg.angular_velocity.x = math.radians(gx)
        imu_msg.angular_velocity.y = math.radians(gy)
        imu_msg.angular_velocity.z = math.radians(gz)
        self.latest_imu_raw = deepcopy(imu_msg)
        self.imu_raw_pub.publish(imu_msg)

        mag_msg = MagneticField()
        mag_msg.header.stamp = now
        mag_msg.header.frame_id = 'imu_link'
        mag_msg.magnetic_field.x = float(mag_x) * self.magnetic_field_scale
        mag_msg.magnetic_field.y = float(mag_y) * self.magnetic_field_scale
        mag_msg.magnetic_field.z = float(mag_z) * self.magnetic_field_scale
        self.latest_mag = deepcopy(mag_msg)
        self.mag_pub.publish(mag_msg)

        depth_msg = Odometry()
        depth_msg.header.stamp = now
        depth_msg.header.frame_id = 'odom'
        depth_msg.child_frame_id = 'base_link'
        depth_msg.pose.pose.position.z = float(depth)
        self.current_depth = float(depth)
        self.depth_pub.publish(depth_msg)

        self.temperature_c = float(temp)
        self.hardware_status = float(status)

    def sim_imu_cb(self, msg):
        imu_msg = deepcopy(msg)
        if not imu_msg.header.frame_id:
            imu_msg.header.frame_id = 'imu_link'

        self.latest_imu_raw = deepcopy(imu_msg)
        self.latest_imu_filtered = deepcopy(imu_msg)
        self.imu_raw_pub.publish(imu_msg)
        self.imu_filtered_pub.publish(deepcopy(imu_msg))

    def sim_depth_cb(self, msg):
        depth_msg = Odometry()
        depth_msg.header.stamp = msg.header.stamp
        depth_msg.header.frame_id = 'odom'
        depth_msg.child_frame_id = 'base_link'
        depth_msg.pose.pose.position.z = float(msg.pose.pose.position.z)
        self.current_depth = depth_msg.pose.pose.position.z
        self.depth_pub.publish(depth_msg)

    def sim_truth_cb(self, msg):
        if not self.publish_ground_truth_tf:
            return

        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.ground_truth_parent_frame
        transform.child_frame_id = self.ground_truth_child_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def filtered_imu_cb(self, msg):
        self.latest_imu_filtered = deepcopy(msg)

    def odom_cb(self, msg):
        self.latest_odom = deepcopy(msg)

    def thrust_cb(self, msg):
        if len(msg.effort) < len(msg.name):
            self.get_logger().warn(
                f'JointState effort length is shorter than name length: '
                f'name={len(msg.name)}, effort={len(msg.effort)}. Frame ignored.'
            )
            return

        for i, name in enumerate(msg.name):
            if name in self.motor_names:
                self.force_data[self.motor_names.index(name)] = float(msg.effort[i])
        self.pwm_data = self.compute_pwm_data()

        if self.mode == 'sim':
            self.publish_sim_forces(msg)

    def claw_cb(self, msg):
        self.claw_state = int(msg.data)

    def publish_sim_forces(self, msg):
        for i, name in enumerate(msg.name):
            if i >= len(msg.effort) or name not in self.sim_force_pubs:
                continue

            wrench = Wrench()
            effort = float(msg.effort[i])
            if name.startswith('thruster_s'):
                wrench.force.z = -effort
            elif name.startswith('thruster_l'):
                wrench.force.z = effort
            self.sim_force_pubs[name].publish(wrench)

    def periodic_io(self):
        if self.mode == 'real':
            self.transmit_udp()
        else:
            self.publish_sim_mag()

    def transmit_udp(self):
        if self.rov_address is None:
            return

        self.pwm_data = self.compute_pwm_data()
        pack_fmt = '<BB9HBB'
        try:
            pkt = struct.pack(
                pack_fmt,
                0x5A,
                0xA5,
                self.pwm_data[0],
                self.pwm_data[1],
                self.pwm_data[2],
                self.pwm_data[3],
                self.pwm_data[4],
                self.pwm_data[5],
                self.extra_pwm[0],
                self.extra_pwm[1],
                self.extra_pwm[2],
                self.claw_state,
                0xBB,
            )
            self.sock.sendto(pkt, self.rov_address)
        except Exception as exc:
            self.get_logger().error(f'UDP transmit error: {exc}')

    def publish_sim_mag(self):
        now = self.get_clock().now().to_msg()
        mag_msg = MagneticField()
        mag_msg.header.stamp = now
        mag_msg.header.frame_id = 'imu_link'
        mag_msg.magnetic_field.x = self.sim_magnetic_field_x
        mag_msg.magnetic_field.y = self.sim_magnetic_field_y
        mag_msg.magnetic_field.z = self.sim_magnetic_field_z
        self.temperature_c = self.sim_temperature
        self.hardware_status = self.sim_status
        self.latest_mag = deepcopy(mag_msg)
        self.mag_pub.publish(mag_msg)

    def compute_pwm_data(self):
        return [
            self.bldc_force_to_pwm(self.force_data[0]),
            self.bldc_force_to_pwm(self.force_data[1]),
            self.dc_force_to_pwm(self.force_data[2]),
            self.dc_force_to_pwm(self.force_data[3]),
            self.dc_force_to_pwm(self.force_data[4]),
            self.dc_force_to_pwm(self.force_data[5]),
        ]

    def bldc_force_to_pwm(self, force):
        if abs(force) < self.bldc_force_deadzone:
            return int(self.pwm_neutral)
        sign = 1.0 if force > 0.0 else -1.0
        pwm = (
            self.pwm_neutral
            + (sign * self.bldc_pwm_deadband)
            + (sign * self.bldc_k * math.sqrt(abs(force)))
        )
        return int(max(min(pwm, self.pwm_max), self.pwm_min))

    def dc_force_to_pwm(self, force):
        if abs(force) < self.dc_force_deadzone:
            return int(self.pwm_neutral)
        force = max(min(force, self.dc_max_force), self.dc_min_force)
        if force > 0.0:
            pwm = self.pwm_neutral + self.dc_pwm_deadband + self.dc_k_forward * math.sqrt(force)
        else:
            pwm = self.pwm_neutral - self.dc_pwm_deadband - self.dc_k_backward * math.sqrt(abs(force))
        return int(max(min(pwm, self.pwm_max), self.pwm_min))

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINT_STATE_ORDER)
        msg.position = [0.0] * len(msg.name)
        self.joint_pub.publish(msg)

    def publish_debug_summary(self):
        msg = AbyssDebug()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.imu_raw = deepcopy(self.latest_imu_raw)
        msg.imu_filtered = deepcopy(self.latest_imu_filtered)
        msg.magnetic_field = deepcopy(self.latest_mag)
        msg.odom = deepcopy(self.latest_odom)

        imu_r, imu_p, imu_y = quaternion_to_euler_deg(self.latest_imu_filtered.orientation)
        ekf_r, ekf_p, ekf_y = quaternion_to_euler_deg(self.latest_odom.pose.pose.orientation)
        msg.imu_rpy_deg.x = imu_r
        msg.imu_rpy_deg.y = imu_p
        msg.imu_rpy_deg.z = imu_y
        msg.ekf_rpy_deg.x = ekf_r
        msg.ekf_rpy_deg.y = ekf_p
        msg.ekf_rpy_deg.z = ekf_y

        mag = self.latest_mag.magnetic_field
        msg.mag_norm = float(math.sqrt(mag.x * mag.x + mag.y * mag.y + mag.z * mag.z))
        msg.depth_m = float(self.current_depth)
        msg.temperature_c = float(self.temperature_c)
        msg.hardware_status = float(self.hardware_status)
        msg.thruster_names = list(self.motor_names)
        msg.thrust_n = [float(v) for v in self.force_data]
        msg.pwm_us = [int(v) for v in self.pwm_data]
        self.debug_pub.publish(msg)

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None


def main(args=None):
    rclpy.init(args=args)
    node = AbyssIONode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
