import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 取得套件的路徑
    pkg_path = get_package_share_directory('slam_pkg')

    # 2. 包含機器人狀態發佈器的 Launch 檔 (rsp.launch.py)
    # 這樣可以確保 robot_try 的 URDF 模型被正確載入
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 3. 定義 PyQt5 介面節點
    # 假設你的 mower_gui.py 放在 scripts 資料夾並已安裝
    gui_node = Node(
        package='slam_pkg',
        executable='mower_gui.py',
        name='mower_control_gui',
        output='screen'
    )

    # 回傳啟動描述，這會同時啟動模型與介面
    return LaunchDescription([
        rsp,
        gui_node
    ])