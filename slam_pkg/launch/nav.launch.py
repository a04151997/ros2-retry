import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. 設定路徑 (請確認資料夾名稱與你的結構一致)
    pkg_path = os.path.join(get_package_share_directory('slam_pkg'))
    nav2_launch_file = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')
    
    # 2. 設定你的地圖與參數檔位置
    map_file = os.path.join(pkg_path, 'maps', 'room.yaml')
    params_file = os.path.join(pkg_path, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch_file),
            launch_arguments={
                'map': map_file,
                'params_file': params_file,
                'use_sim_time': 'true'
            }.items()
        )
    ])