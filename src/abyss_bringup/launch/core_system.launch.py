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
    bringup_pkg_path = get_package_share_directory('abyss_bringup')
    description_pkg_path = get_package_share_directory('abyss_description')
    urdf_file = os.path.join(description_pkg_path, 'urdf', 'ROS_o1_foxglove.urdf')
    simulation_launch = os.path.join(description_pkg_path, 'launch', 'simulation.launch.py')
    default_control_config = os.path.join(
        bringup_pkg_path,
        'config',
        'basic_depth_control.yaml',
    )
    sim = LaunchConfiguration('sim')
    foxglove = LaunchConfiguration('foxglove')
    use_magnetometer = LaunchConfiguration('use_magnetometer')
    control_config = LaunchConfiguration('control_config')
    use_sim_time = ParameterValue(sim, value_type=bool)

    with open(urdf_file, 'r') as infp:
        robot_description_raw = infp.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',  # 是否启动 Gazebo 仿真模式；false 表示实机 UDP 链路
            description='Set true to run Gazebo offline simulation instead of the UDP hardware link.'
        ),
        DeclareLaunchArgument(
            'foxglove',
            default_value='false',  # 是否随核心系统启动 foxglove_bridge
            description='Set true to start foxglove_bridge for live visualization and parameter tuning.'
        ),
        DeclareLaunchArgument(
            'use_magnetometer',
            default_value='false',  # 是否让 Madgwick 融合磁力计；磁场异常时保持 false
            description=(
                'Set true to let Madgwick fuse magnetometer data in the '
                'hardware IMU link.'
            )
        ),
        DeclareLaunchArgument(
            'control_config',
            default_value=default_control_config,  # 控制参数 YAML，集中管理闭环模式、PID 和手写分配器参数
            description='YAML file for control modes, PID gains, and manual allocation parameters.'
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

        # 实机 Foxglove 可视化：给推进器 continuous joints 发布零位，
        # 避免缺少 /joint_states 时螺旋桨相对机体错位。
        Node(
            package='abyss_base',
            executable='thruster_visual_joint_state_publisher',
            name='abyss_thruster_visual_joint_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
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
            parameters=[control_config],
            condition=UnlessCondition(sim),
        ),

        # Madgwick IMU 姿态融合：默认只使用 UDP 原始加速度/角速度，
        # 避免磁力计坏帧影响主链路。
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter_madgwick',
            output='screen',
            parameters=[{
                'use_mag': ParameterValue(use_magnetometer, value_type=bool),  # 磁力计融合开关，由 use_magnetometer 控制
                'publish_tf': False,                                           # IMU 滤波器不发布 TF，TF 由 direct_state_node 统一发布
                'world_frame': 'enu',                                          # Madgwick 世界坐标约定，需与 ROS/Foxglove 显示一致
                'fixed_frame': 'odom',                                         # IMU 滤波器内部固定参考坐标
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
        # 直接状态发布：拼接深度计 z 和 IMU 姿态，避免未观测的 x/y/vx/vy
        # 漂移影响 Foxglove 和控制器。实机和仿真统一使用这条状态链路。
        Node(
            package='abyss_filter',
            executable='direct_state_node',
            name='abyss_direct_state_node',
            output='screen',
            parameters=[control_config, {'use_sim_time': use_sim_time}],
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
                'deadzone': 0.05,       # joy_node 原始摇杆死区，过滤硬件轻微漂移
                'autorepeat_rate': 20.0 # joy_node 重发频率，保持 20Hz 的控制下发
            }]
        ),
        # 自定义手柄逻辑解析节点
        Node(
            package='abyss_control',
            executable='gamepad_teleop',
            name='abyss_gamepad_teleop',
            output='screen',
            parameters=[control_config],
        ),

        # =====================================================================
        # 5. 控制大脑与闭环层
        # =====================================================================
        # 实机 PID：参数来自 YAML，默认 cascaded_depth，用深度外环 + 垂向速度内环定深。
        Node(
            package='abyss_control',
            executable='pid_controller',
            name='pid_controller',
            output='screen',
            parameters=[control_config, {'use_sim_time': use_sim_time}],
            condition=UnlessCondition(sim),
        ),

        # 仿真 PID：与实机使用同一份 YAML，保证控制模式一致。
        Node(
            package='abyss_control',
            executable='pid_controller',
            name='pid_controller',
            output='screen',
            parameters=[control_config, {'use_sim_time': use_sim_time}],
            condition=IfCondition(sim),
        ),

        # =====================================================================
        # 6. 执行与推力分配层
        # =====================================================================
        # 手写推力分配器：关闭 TAM/URDF 伪逆分配，只将深度力平均给四个垂推。
        Node(
            package='abyss_control',
            executable='manual_thruster_allocator',
            name='manual_thruster_allocator',
            output='screen',
            parameters=[control_config, {'use_sim_time': use_sim_time}],
        )
    ])
