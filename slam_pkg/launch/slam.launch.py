import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    pkg_share = get_package_share_directory('slam_pkg')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    slam_config_path = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    nav2_params_path = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'slam.rviz')

    slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=slam_config_path,
        description='Full path to the SLAM Toolbox configuration file'
    )

    # --- SLAM Toolbox ---
    start_async_slam_toolbox_node = Node(
        parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen'
    )

    # --- Nav2 (直接使用 /cmd_vel，控制器已在 xacro 中映射到此 topic) ---
    start_nav2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params_path,
        }.items()
    )

    # --- RViz2 (載入預設配置) ---
    start_rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        slam_params_file_cmd,
        start_async_slam_toolbox_node,
        start_nav2_cmd,
        start_rviz2_node
    ])