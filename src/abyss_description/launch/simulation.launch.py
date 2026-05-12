import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'abyss_description'
    pkg_path = get_package_share_directory(pkg_name)
    
    # 1. 读取 URDF
    urdf_file = os.path.join(pkg_path, 'urdf', 'ROS_o1.urdf')
    with open(urdf_file, 'r') as infp:
        robot_description_raw = infp.read()

    # 2. 【核心大招】将 package:// 替换为本地绝对路径 file://
    # 这将彻底绕过 Gazebo 找不到包路径的千年老 Bug
    robot_description_raw = robot_description_raw.replace(
        f'package://{pkg_name}', 
        f'file://{pkg_path}'
    )

    # 3. 启动 Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
    )

    # 4. 产生实体 (在 1.5 米高空生成，防止卡入地下)
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-topic', 'robot_description',
                                   '-entity', 'abyss_rov',
                                   '-z', '1.5'],
                        output='screen')

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw}]
    )

    return LaunchDescription([
        gazebo,
        node_robot_state_publisher,
        spawn_entity,
    ])