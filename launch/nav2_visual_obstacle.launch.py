import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('nav2_visual_obstacle')
    default_params = os.path.join(pkg_share, 'config', 'visual_obstacle_sim_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='设为 true 时使用仿真时钟（Gazebo）',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='视觉避障节点参数 YAML 文件路径（默认仿真配置；真机可传入 visual_obstacle_real_params.yaml）',
    )

    depth_obstacle_node = Node(
        package='nav2_visual_obstacle',
        executable='depth_obstacle_node',
        name='depth_obstacle_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        depth_obstacle_node,
    ])
