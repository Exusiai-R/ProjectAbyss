from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. 感知接入层：启动 UDP 驱动节点 (接收下位机数据)
        Node(
            package='abyss_base',
            executable='udp_driver',
            name='abyss_udp_driver',
            output='screen'
        ),

        # 2. 状态清洗层：启动 EKF 滤波节点
        Node(
            package='abyss_filter',
            executable='ekf_node',   # <--- 注意这里，改为 ekf_node
            name='abyss_ekf_node',
            output='screen'
        ),

        # 3. 推力分配层：启动 thruster_manager 节点
        # 注意：这里我们配置了它的输入和输出的话题映射，以适配我们的命名规范
        Node(
            package='thruster_manager',
            executable='thruster_manager_node',
            name='thruster_manager',
            output='screen',
            parameters=[
                # 这里告诉管理器我们要输出合并的 JointState 消息
                {'publish_joint_state': True}, 
                {'publish_gz_command': False},
                # 可以预留电机的物理死区和极限参数
                {'tam.min_thrust': -50.0},
                {'tam.max_thrust': 50.0},
                {'tam.deadzone': 2.0}
            ],
            remappings=[
                # 将它默认监听的 /wrench 映射为我们的控制输出话题
                ('/wrench', '/abyss/control/wrench_cmd'),
                # 将它的推力输出映射为我们要发送给下位机的话题
                ('/cmd_thrust', '/abyss/hardware/cmd_thrust')
            ]
        )
    ])