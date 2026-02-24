import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 指定 Package 名稱 [cite: 2026-02-23]
    pkg_name = 'slam_pkg'

    # 2. 包含你寫好的 rsp.launch.py [cite: 2025-12-25]
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory(pkg_name), 'launch', 'rsp.launch.py'
        )]), launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 3. 包含 Gazebo 官方的啟動檔 (這是內建的，不用自己寫) [cite: 2025-12-25]
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
    )

    # 4. 執行 Spawn Entity 節點，把機器人放進 Gazebo [cite: 2025-12-25]
    spawn_entity = Node(package='gazebo_ros', executable='spawn_entity.py',
                        arguments=['-topic', 'robot_description',
                                   '-entity', 'xlk_gcvxe200'],
                        output='screen')

    # 5. 回傳描述 [cite: 2025-12-25]
    return LaunchDescription([
        rsp,
        gazebo,
        spawn_entity
    ])