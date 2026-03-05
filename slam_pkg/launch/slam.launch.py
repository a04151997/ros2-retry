import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

def generate_launch_description():
    
    # --- 1. 路徑與設定檔準備 ---
    pkg_share = get_package_share_directory('slam_pkg')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')
    
    slam_config_path = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')
    nav2_params_path = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # 宣告 SLAM 參數檔路徑 [cite: 2025-12-25]
    slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=slam_config_path,
        description='Full path to the SLAM Toolbox configuration file to use'
    )

    # --- 2. 啟動 SLAM Toolbox ---
    start_async_slam_toolbox_node = Node(
        parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )

    # --- 3. 啟動 EKF (定位融合) ---
    start_robot_localization_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, {'use_sim_time': True}]
    )

    # --- 4. 關鍵修正：使用 GroupAction 來實現話題重新映射 ---
    # 因為 IncludeLaunchDescription 不支援 remappings，所以我們必須把導航節點包在一個 Group 裡 [cite: 2025-12-25]
    # 這樣在這個 Group 內的所有節點都會將 /cmd_vel 指向你的 mower 控制器 [cite: 2026-03-05-08-31-41]
    start_nav2_cmd = GroupAction(
        actions=[
            # 設定全局重新映射規則 [cite: 2025-12-25]
            SetRemap(src='/cmd_vel', dst='/mower_base_controller/cmd_vel_unstamped'),
            
            # 啟動 Nav2 導航堆疊 [cite: 2025-12-25]
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
                ),
                launch_arguments={
                    'use_sim_time': 'true',
                    'params_file': nav2_params_path,
                }.items()
            ),
        ]
    )

    # --- 5. 啟動 RViz2 ---
    start_rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # --- 6. 回傳啟動清單 ---
    return LaunchDescription([
        slam_params_file_cmd,
        start_async_slam_toolbox_node,
        start_robot_localization_node,
        start_nav2_cmd,
        start_rviz2_node
    ])