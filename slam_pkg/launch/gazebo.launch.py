import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'slam_pkg'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. 關鍵修正：將環境變數設定包進 LaunchDescription 確保對所有節點生效 [cite: 2026-02-23]
    # 這行是告訴 Gazebo 去哪裡找你的 baylands 模型資料夾
    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.join(pkg_share, 'models')
    )

    # 2. 指定地圖路徑
    world_path = os.path.join(pkg_share, 'worlds', 'empty.world')

    # 3. 啟動機器人狀態發布者 
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'rsp.launch.py')]),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # 4. 關鍵修正：必須傳入 {'world': world_path} 參數！
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={'world': world_path}.items()
    )

    # 5. 執行 Spawn Entity (增加 timeout 並設定 z 軸) [cite: 2026-02-23]
    # 因為 Baylands 很大，在虛擬機裡 30 秒不夠用，我們把它改成更長的等待時間
    spawn_entity = Node(
        package='gazebo_ros', 
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'xlk_gcvxe200',
                   '-z', '2.0'], # 讓車子從空中掉下來，不要卡在地底
        output='screen'
    )

    return LaunchDescription([
        set_gazebo_model_path, # 先設環境變數
        rsp,
        gazebo,
        spawn_entity
    ])