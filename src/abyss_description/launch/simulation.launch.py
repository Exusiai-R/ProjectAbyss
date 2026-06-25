import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction # 引入定时器
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'abyss_description'
    pkg_share = get_package_share_directory(pkg_name)
    
    world_path = os.path.join(pkg_share, 'worlds', 'abyss.world')  # 仿真世界文件路径，需要换水池/环境时改这里
    urdf_path = os.path.join(pkg_share, 'urdf', 'ROS_o1.urdf')     # Gazebo 专用 URDF，保持与 foxglove URDF 分离

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read().replace(f'package://{pkg_name}', f'file://{pkg_share}')

    env_actions = [
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('WAYLAND_DISPLAY', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', f'/usr/share/gazebo-11:{pkg_share}:{os.path.dirname(world_path)}'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', f'/usr/share/gazebo-11/models:{os.path.join(pkg_share, "..")}'),
    ]

    # 1. 启动 Gazebo 后端
    start_gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so', world_path],
        output='screen'
    )

    # 2. 状态发布器
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,  # Gazebo 使用的机器人描述
            'use_sim_time': True,             # 仿真链路必须使用 Gazebo 时钟
        }]
    )

    # 3. 【核心修复】给生成实体节点加 5 秒延时
    # 确保 Gazebo 已经彻底刷完 Loading world 日志后再开始生成
    spawn_entity = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=['-topic', 'robot_description', '-entity', 'abyss_rov', '-z', '-0.5'],
                output='screen'
            )
        ]
    )

    gz_translator = Node(
        package='abyss_base',
        executable='gz_translator',
        name='gz_force_translator',
        output='screen',
        parameters=[{'use_sim_time': True}]  # 仿真推力翻译器使用 Gazebo 时钟
    )

    sim_data_bridge = Node(
        package='abyss_base',
        executable='sim_data_bridge',
        name='abyss_sim_data_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}]  # 仿真数据桥使用 Gazebo 时钟
    )

    return LaunchDescription(env_actions + [
        start_gzserver,
        robot_state_publisher,
        spawn_entity,
        gz_translator,
        sim_data_bridge
    ])
