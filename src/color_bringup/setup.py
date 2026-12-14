from glob import glob

from setuptools import setup

package_name = 'color_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.csv')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='박봉현',
    maintainer_email='pbh3828@todo.todo',
    description='FR5 조색 로봇 launch, 설정',
    license='MIT',
    entry_points={'console_scripts': []},
)
