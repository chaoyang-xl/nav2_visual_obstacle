"""Gazebo A/B experiment. One unfiltered XYZ source per visual layer."""
import atexit
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _start(context):
    sim = Path(get_package_share_directory('movebot_gazebo_sim'))
    cfg = Path(get_package_share_directory('nav2_visual_obstacle')) / 'config'
    nav = yaml.safe_load((sim / 'config/nav2_params_sim.yaml').read_text())
    vision = yaml.safe_load((cfg / 'visual_obstacle_params.yaml').read_text())
    overlay = yaml.safe_load((cfg / 'voxel_layer.yaml').read_text())
    camera = vision['depth_obstacle_node']['ros__parameters']
    camera.update(voxel_mode=True, pixel_stride=int(LaunchConfiguration('pixel_stride').perform(context)))
    for name in ('local_costmap', 'global_costmap'):
        params = nav[name][name]['ros__parameters']
        layer = overlay[name][name]['ros__parameters']['visual_obstacle_layer']
        layer['visual_cloud']['topic'] = camera['output_points_topic']
        # Humble only applies the minimum height at the observation source.
        if os.getenv('ROS_DISTRO') == 'humble' and 'min_obstacle_height' in layer:
            cloud = layer['visual_cloud']
            cloud['min_obstacle_height'] = max(
                cloud['min_obstacle_height'], layer.pop('min_obstacle_height'))
        # Preserve the host's existing plugins and their order.
        plugins = params['plugins']
        if 'visual_obstacle_layer' in plugins:
            plugins.remove('visual_obstacle_layer')
        index = plugins.index('inflation_layer') if 'inflation_layer' in plugins else len(plugins)
        plugins.insert(index, 'visual_obstacle_layer')
        params['visual_obstacle_layer'] = layer

    # Keep parameter files alive for delayed Nav2 startup and any process respawn.
    tmp = TemporaryDirectory(prefix='visual_voxel_')
    atexit.register(tmp.cleanup)
    nav_file = Path(tmp.name) / 'nav.yaml'
    vis_file = Path(tmp.name) / 'vision.yaml'
    nav_file.write_text(yaml.safe_dump(nav, sort_keys=False))
    vis_file.write_text(yaml.safe_dump(vision, sort_keys=False))
    args = {k: LaunchConfiguration(k).perform(context) for k in ('headless', 'use_rviz')}
    args.update(nav2_params_file=str(nav_file), visual_params_file=str(vis_file))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim / 'launch/sim_visual_avoidance.launch.py')),
        launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('pixel_stride', default_value='2', choices=['1', '2', '3', '4']),
        OpaqueFunction(function=_start),
    ])
