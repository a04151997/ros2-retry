import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('slam_pkg')

    # PyQt5 GUI 節點（包含手動控制 / SLAM / 地圖 / F2C 覆蓋路徑）
    gui_node = Node(
        package='slam_pkg',
        executable='mower_gui.py',
        name='mower_control_gui',
        output='screen',
    )

    return LaunchDescription([gui_node])