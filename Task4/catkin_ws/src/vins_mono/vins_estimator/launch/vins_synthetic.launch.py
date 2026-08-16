import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('vins_estimator'), 'config', 'synthetic')

    config_arg = DeclareLaunchArgument(
        'config',
        default_value='synthetic_config.yaml',
        description='synthetic config yaml name (in vins_estimator/config/synthetic/)')
    config_file = PathJoinSubstitution([config_dir, LaunchConfiguration('config')])

    data_player = Node(
        package='vins_data_player',
        executable='vins_data_player',
        name='vins_data_player',
        output='screen')

    feature_tracker = Node(
        package='feature_tracker',
        executable='feature_tracker',
        name='feature_tracker',
        output='screen',
        parameters=[{'config_file': config_file}])

    vins_estimator = Node(
        package='vins_estimator',
        executable='vins_estimator',
        name='vins_estimator',
        output='screen',
        parameters=[{'config_file': config_file}])

    pose_graph = Node(
        package='pose_graph',
        executable='pose_graph',
        name='pose_graph',
        output='screen',
        parameters=[{'config_file': config_file}])

    return LaunchDescription([
        config_arg,
        data_player,
        feature_tracker,
        vins_estimator,
        pose_graph,
    ])
