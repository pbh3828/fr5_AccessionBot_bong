from setuptools import setup

package_name = 'color_motion'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='박봉현',
    maintainer_email='pbh3828@todo.todo',
    description='motion_node: Skill 액션, MoveIt 호출',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motion_node = color_motion.motion_node:main',
        ],
    },
)
