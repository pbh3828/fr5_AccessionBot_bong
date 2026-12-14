"""realsense2_camera(D435, 손목)와 usb_cam(C922, 검사 위치).

D435: 컬러 1280x720 30fps, 깊이를 컬러에 정렬 -> /camera/camera/...
C922: 1920x1080, 자동 노출·WB·초점은 inspect.yaml 값으로 고정 -> /inspect/image_raw
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'),
                             'launch', 'rs_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('d435', default_value='true'),
        DeclareLaunchArgument('c922', default_value='true'),
        DeclareLaunchArgument('c922_device', default_value='/dev/video4',
                              description='v4l2-ctl --list-devices 로 확인'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            condition=IfCondition(LaunchConfiguration('d435')),
            launch_arguments={
                'rgb_camera.color_profile': '1280,720,30',
                'depth_module.depth_profile': '848,480,30',
                'align_depth.enable': 'true',
                'pointcloud.enable': 'false',
            }.items(),
        ),

        # 노출·WB·초점 고정은 inspect_node가 시작할 때 v4l2-ctl로 건다 (P05 4.4)
        Node(
            package='usb_cam', executable='usb_cam_node_exe', name='inspect_cam',
            condition=IfCondition(LaunchConfiguration('c922')),
            parameters=[{
                'video_device': LaunchConfiguration('c922_device'),
                'image_width': 1920,
                'image_height': 1080,
                'pixel_format': 'mjpeg2rgb',
                'framerate': 30.0,
                'camera_name': 'c922',
            }],
            remappings=[('image_raw', '/inspect/image_raw')],
        ),
    ])
