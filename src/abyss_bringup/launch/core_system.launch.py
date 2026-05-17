import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('abyss_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'ROS_o1.urdf')

    with open(urdf_file, 'r') as infp:
        robot_description_raw = infp.read()

    return LaunchDescription([
        # --- 机器人状态发布器 (广播真实的 3D 模型给全网) ---

        # # --- 感知层：UDP 驱动 ---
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

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description_raw}]
        ),
        # --- 执行层：推力分配管理器 ---
        # 推力分配管理器 (核心修改点)
        Node(
            package='thruster_manager',
            executable='thruster_manager_node',
            name='thruster_manager',
            output='screen',
            parameters=[
                # 【关键点 1】前缀必须与 URDF 中的 "thruster_s1" 匹配
                {'tam.thruster_prefix': 'thruster_'}, 
                
                # 【关键点 2】如果是跑 Gazebo 仿真，必须设为 True
                # 它会将力发布到 /cmd_thruster_s1, /cmd_thruster_l1 等独立话题
                {'publish_gz_command': False}, 
                
                # 实机控制时通常设为 True 以获得合并消息，仿真时可选
                {'publish_joint_state': True}, 
                
                {'tam.min_thrust': -1.5},
                {'tam.max_thrust': 2.45},
            ],
            remappings=[
                # 将输入话题映射为你控制器输出的话题
                ('/wrench', '/abyss/control/wrench_cmd'),
                # 【关键点 3】由于我们在 URDF 插件里加了 /abyss/hardware 命名空间
                # 我们需要通过 remapping 将输出指令推送到正确的命名空间下
                # 这样插件才能收到：/abyss/hardware/cmd_thruster_s1
                ('/cmd_thrust', '/abyss/hardware/cmd_thrust'),
            ]
        ),

        Node(
            package='abyss_base',
            executable='gz_translator',
            name='gz_translator',
            output='screen'
        ),

        # 5. 控制层：闭环 PID
        Node(
            package='abyss_control',
            executable='pid_controller',
            name='pid_controller',
            output='screen'
        )
    ])