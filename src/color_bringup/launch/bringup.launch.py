"""robot + cameras + app 한 번에. mock이면 카메라를 끈다 (P04 8.2)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('color_bringup'), 'launch')
    mode = LaunchConfiguration('mode')
    real = PythonExpression(["'true' if '", mode, "' == 'real' else 'false'"])

    def inc(name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=args.items())

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', choices=['mock', 'real']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('ui', default_value='true'),
        inc('robot.launch.py', {'mode': mode, 'rviz': LaunchConfiguration('rviz')}),
        inc('cameras.launch.py', {'d435': real, 'c922': real}),
        inc('app.launch.py', {'ui': LaunchConfiguration('ui')}),
    ])
