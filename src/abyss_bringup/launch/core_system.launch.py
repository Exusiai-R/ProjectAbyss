import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 指向 SW 导出的真实 URDF 文件
    pkg_path = get_package_share_directory('abyss_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'ROS_o1.urdf')

    # 读取 URDF 文件内容
    with open(urdf_file, 'r') as infp:
        robot_description_raw = infp.read()

    return LaunchDescription([
        # --- 机器人状态发布器 (广播真实的 3D 模型给全网) ---
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description_raw}]
        ),

        # --- 感知层：UDP 驱动 ---
        Node(
            package='abyss_base',
            executable='udp_driver',
            name='abyss_udp_driver',
            output='screen'
        ),

        # --- 滤波层：EKF ---
        Node(
            package='abyss_filter',
            executable='ekf_node',
            name='abyss_ekf_node',
            output='screen'
        ),

        # --- 执行层：推力分配管理器 ---
        Node(
            package='thruster_manager',
            executable='thruster_manager_node',
            name='thruster_manager',
            output='screen',
            parameters=[
                {'publish_joint_state': True}, 
                {'publish_gz_command': False},
                {'tam.min_thrust': -50.0},
                {'tam.max_thrust': 50.0},
                {'tam.deadzone': 2.0},
                # 分配器会扫描 URDF，自动接管所有带 thruster_ 前缀的关节
                {'tam.thruster_prefix': 'thruster_'} 
            ],
            remappings=[
                ('/wrench', '/abyss/control/wrench_cmd'),
                ('/cmd_thrust', '/abyss/hardware/cmd_thrust')
            ]
        )
    ])