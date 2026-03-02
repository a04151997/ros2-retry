import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. 定義參數檔的路徑
    config_path = os.path.join(
        get_package_share_directory('slam_pkg'),
        'config',
        'mapper_params_online_async.yaml'
    )

    # 宣告啟動參數 
    slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=config_path,
        description='Full path to the SLAM Toolbox configuration file to use'
    )

    #啟動 slam_toolbox 節點  
    start_async_slam_toolbox_node = Node(
        parameters=[
            LaunchConfiguration('slam_params_file'),
            {'use_sim_time': True} # 強制使用模擬時間
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )

    # 啟動 RViz2 節點 
    start_rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        slam_params_file_cmd,
        start_async_slam_toolbox_node,
        start_rviz2_node  # 把 RViz 加入啟動清單
    ])