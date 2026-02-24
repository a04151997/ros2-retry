import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    # 1. SLAM 參數設定 
    # 這些參數 Xacro 裡的 base_footprint 和 odom 設定 [cite: 2026-02-24]
    slam_params = {
        "use_sim_time": True,          # 模擬器環境必須設為 True [cite: 2025-12-25]
        "base_frame": "base_footprint", # XLK 割草機的地面中心點 [cite: 2026-02-24]
        "odom_frame": "odom",          # 來自 diff_drive 插件的里程計 [cite: 2025-12-25]
        "map_frame": "map"
    }

    # 2. SLAM Toolbox 節點 [cite: 2025-12-25]
    slam_cmd = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        parameters=[slam_params]
    )

    # 3. RViz 2 視覺化介面 [cite: 2025-12-25]
    pkg_path = get_package_share_directory('slam_pkg')
    rviz_file = os.path.join(pkg_path, 'rviz', 'slam.rviz')
    
    rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file]
    )

    # 4. 建立 Launch 描述並回傳 [cite: 2025-12-25]
    ld = LaunchDescription()
    ld.add_action(slam_cmd)
    ld.add_action(rviz_cmd)

    return ld