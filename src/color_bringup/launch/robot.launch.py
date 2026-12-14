"""robot_state_publisher, move_group, static TF, RViz, (real이면) fr5_driver.

mode:=mock  MoveIt 가짜 컨트롤러로 경로만 확인 (NFR-01)
mode:=real  fr5_driver가 FollowJointTrajectory 액션으로 실물 실행

fr5_moveit_config는 MoveIt Setup Assistant로 만든다 (src/README.md 참고).
Setup Assistant가 만드는 demo.launch.py(가짜 컨트롤러)와 move_group.launch.py, rsp.launch.py를 쓴다.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from color_bringup.config import default_config_dir, load


def _static_tf(parent, child, xyz_mm, quat_xyzw=(0.0, 0.0, 0.0, 1.0), name=None):
    x, y, z = (v / 1000.0 for v in xyz_mm)
    qx, qy, qz, qw = quat_xyzw
    return Node(
        package='tf2_ros', executable='static_transform_publisher',
        name=name or f'tf_{parent}_to_{child}',
        arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                   '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(qw),
                   '--frame-id', parent, '--child-frame-id', child],
    )


def _setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    cfg_dir = LaunchConfiguration('config_dir').perform(context)
    moveit_share = get_package_share_directory('fr5_moveit_config')
    actions = []

    # world -> base_link: 로봇 바닥을 world로 쓴다 (P04 5.2)
    actions.append(_static_tf('world', 'base_link', (0, 0, 0), name='tf_world_base'))

    # flange -> camera_link: 핸드아이 (URDF에 넣었다면 이 줄은 지운다)
    he = load('handeye.yaml', cfg_dir)
    actions.append(_static_tf(he['parent'], he['child'], he['xyz_mm'], he['quat_xyzw'],
                              name='tf_handeye'))

    # world -> inspect_station: 값이 채워졌을 때만
    cell = load('cell.yaml', cfg_dir)
    st = cell.get('inspect_station') or {}
    if st.get('xyz_mm') is not None and st.get('yaw_deg') is not None:
        yaw = math.radians(st['yaw_deg'])
        actions.append(_static_tf('world', 'inspect_station', st['xyz_mm'],
                                  (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)),
                                  name='tf_inspect_station'))

    if mode == 'mock':
        # demo.launch.py = rsp + move_group + 가짜 컨트롤러 + RViz
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit_share, 'launch', 'demo.launch.py'))))
        actions.append(Node(package='fr5_driver', executable='fr5_driver_node', name='fr5_driver',
                            parameters=[{'sim': True, 'config_dir': cfg_dir}]))
    elif mode == 'real':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit_share, 'launch', 'rsp.launch.py'))))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(moveit_share, 'launch', 'move_group.launch.py'))))
        actions.append(Node(package='fr5_driver', executable='fr5_driver_node', name='fr5_driver',
                            parameters=[{'sim': False, 'config_dir': cfg_dir}], output='screen'))
        if rviz == 'true':
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(moveit_share, 'launch', 'moveit_rviz.launch.py'))))
    else:
        raise RuntimeError(f'mode는 mock 또는 real: {mode}')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mock', choices=['mock', 'real']),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('config_dir', default_value=default_config_dir()),
        OpaqueFunction(function=_setup),
    ])
