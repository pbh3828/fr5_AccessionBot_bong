"""cell_vision, inspect, color_model, motion, task_manager, ui."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from color_bringup.config import default_config_dir, default_data_dir


def generate_launch_description():
    cfg = LaunchConfiguration('config_dir')
    data = LaunchConfiguration('data_dir')
    common = [{'config_dir': cfg, 'data_dir': data}]

    def node(pkg, exe, name, **kw):
        return Node(package=pkg, executable=exe, name=name, parameters=common,
                    output='screen', **kw)

    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=default_config_dir()),
        DeclareLaunchArgument('data_dir', default_value=default_data_dir()),
        DeclareLaunchArgument('ui', default_value='true'),

        node('color_vision', 'cell_vision_node', 'cell_vision'),
        node('color_vision', 'inspect_node', 'inspect'),
        node('color_model', 'color_model_node', 'color_model'),
        node('color_motion', 'motion_node', 'motion'),
        node('color_app', 'task_manager_node', 'task_manager'),
        node('color_app', 'ui_node', 'ui', condition=IfCondition(LaunchConfiguration('ui'))),
    ])
