import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'slam_pkg'                              #pkg_share: 獲取 slam_pkg 在系統中的位置
    pkg_share = get_package_share_directory(pkg_name)

    # 將環境變數設定包進 LaunchDescription 確保對所有節點生效 
    set_gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.join(pkg_share, 'models')
    )                                                   #去models資料夾裡找模型

    #開啟哪一個世界檔  
    world_path = os.path.join(pkg_share, 'worlds', 'garden_field.world')

    #負責讀取你的 URDF 把各個零件的tf發布出去
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(pkg_share, 'launch', 'rsp.launch.py')]),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    #必須傳入 {'world': world_path} 參數
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={'world': world_path,
        'extra_gazebo_args': '--ros-args -r /mower_base_controller/cmd_vel_unstamped:=/cmd_vel'
        }.items()
    )

    #執行 Spawn Entity (增加 timeout 設定 z 軸) 
    spawn_entity = Node(
        package='gazebo_ros', 
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description',
                   '-entity', 'xlk_gcvxe200',
                   '-z', '0.3'], # 讓車子從空中掉下來，不要卡在地底
        output='screen'
    )
    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )
    load_mower_base_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['mower_base_controller'],
        remappings=[
            ('/mower_base_controller/cmd_vel_unstamped', '/cmd_vel')
        ]
    )
    delayed_controller_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_broadcaster, load_mower_base_controller],
        )
    )

    return LaunchDescription([
        set_gazebo_model_path, 
        rsp,
        gazebo,
        spawn_entity,
        delayed_controller_handler
    ])
#設定變數 -> 讀取模型描述 -> 開啟模擬器 -> 最後才產出機器人