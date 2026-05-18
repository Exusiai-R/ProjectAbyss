import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    description_pkg_path = get_package_share_directory('abyss_description')
    urdf_file = os.path.join(description_pkg_path, 'urdf', 'ROS_o1.urdf')
    simulation_launch = os.path.join(description_pkg_path, 'launch', 'simulation.launch.py')
    sim = LaunchConfiguration('sim')
    foxglove = LaunchConfiguration('foxglove')
    use_sim_time = ParameterValue(sim, value_type=bool)

    with open(urdf_file, 'r') as infp:
        robot_description_raw = infp.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='Set true to run Gazebo offline simulation instead of the UDP hardware link.'
        ),
        DeclareLaunchArgument(
            'foxglove',
            default_value='false',
            description='Set true to start foxglove_bridge for live visualization and parameter tuning.'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(simulation_launch),
            condition=IfCondition(sim),
        ),

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(foxglove),
        ),

        # =====================================================================
        # 1. 基础描述与模型层
        # =====================================================================
        # 机器人状态发布器 (广播真实的 3D 模型和 TF 树，确保推力分配器正常初始化)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description_raw,
                'use_sim_time': use_sim_time,
            }],
            condition=UnlessCondition(sim),
        ),

        # =====================================================================
        # 2. 感知与硬件通信层 (实机部署)
        # =====================================================================
        # UDP 驱动节点 (负责与下位机进行双向二进制数据吞吐)
        Node(
            package='abyss_base',
            executable='udp_driver',
            name='abyss_udp_driver',
            output='screen',
            condition=UnlessCondition(sim),
        ),

        # Madgwick IMU 姿态融合：使用 UDP 原始加速度/角速度 + 磁力计，输出带 orientation 的 IMU
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter_madgwick',
            output='screen',
            parameters=[{
                'use_mag': True,
                'publish_tf': False,
                'world_frame': 'enu',
                'fixed_frame': 'odom',
            }],
            remappings=[
                ('imu/data_raw', '/abyss/sensor/imu_raw'),
                ('imu/mag', '/abyss/sensor/mag'),
                ('imu/data', '/abyss/sensor/imu'),
            ],
            condition=UnlessCondition(sim),
        ),

        # =====================================================================
        # 3. 滤波与状态估计层
        # =====================================================================
        # EKF 状态观测器
        Node(
            package='abyss_filter',
            executable='ekf_node',
            name='abyss_ekf_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # IMU 调试派生量：Euler 角和磁力计模长，供 Foxglove 直接绘图
        Node(
            package='abyss_filter',
            executable='imu_debug_node',
            name='abyss_imu_debug_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # =====================================================================
        # 4. 指令输入与遥控层 (新增并对齐规范)
        # =====================================================================
        # Linux 原生手柄驱动节点 (捕获物理输入并发布 /joy 话题)
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'deadzone': 0.05,       # 摇杆死区
                'autorepeat_rate': 20.0 # 保持 20Hz 的控制下发
            }]
        ),
        # 自定义手柄逻辑解析节点
        Node(
            package='abyss_control',
            executable='gamepad_teleop',
            name='abyss_gamepad_teleop',
            output='screen'
        ),

        # =====================================================================
        # 5. 控制大脑与闭环层
        # =====================================================================
        # 工业级混合 PID 大脑 (双模态 Yaw + DOB 浮力自适应)
        Node(
            package='abyss_control',
            executable='pid_controller',
            name='pid_controller',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # =====================================================================
        # 6. 执行与推力分配层
        # =====================================================================
        # 推力分配管理器
        Node(
            package='thruster_manager',
            executable='thruster_manager_node',
            name='thruster_manager',
            output='screen',
            parameters=[
                {'tam.thruster_prefix': 'thruster_'}, 
                {'publish_gz_command': False}, # 关闭 Gazebo 独立发布
                {'publish_joint_state': True}, # 实机控制开启 JointState
                {'tam.min_thrust': -1.5},       # 严格绑定打窝船反转物理上限 (牛顿)
                {'tam.max_thrust': 2.45},      # 严格绑定打窝船正转物理上限 (牛顿)
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                # 将输入端映射为规范化的全局控制话题
                ('/wrench', '/abyss/control/wrench'),
                # 将解算出的各个电机出力推送到规范化的执行频道
                ('/cmd_thrust', '/abyss/control/thrust'),
            ]
        )
    ])
