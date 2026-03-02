import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    # 1. 指定你的 Package 名稱與 Xacro 檔案路徑 
    pkg_name = 'slam_pkg'
    xacro_file_name = 'robot_try.urdf.xacro'
    
    pkg_path = get_package_share_directory(pkg_name)
    xacro_file = os.path.join(pkg_path, 'urdf', xacro_file_name)

    # 2. 處理 Xacro 轉為 URDF 
    robot_description_config = xacro.process_file(xacro_file)
    params = {'robot_description': robot_description_config.toxml(), 'use_sim_time': True}

    # 3. 定義 Robot State Publisher 節點                                                                                                                                    
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[params]
    )

    # 4. 回傳啟動清單 
    return LaunchDescription([
        node_robot_state_publisher
    ])