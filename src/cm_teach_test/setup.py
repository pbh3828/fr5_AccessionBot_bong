from glob import glob

from setuptools import setup

package_name = 'cm_teach_test'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='박봉현',
    maintainer_email='pbh3828@todo.todo',
    description='교시점으로 튜브 pick/place 시험 (cmd_server)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_place_test = cm_teach_test.pick_place_test:main',
            'record_points = cm_teach_test.record_points:main',
            'funnel_pick = cm_teach_test.funnel_pick:main',
            'pour_test = cm_teach_test.pour_test:main',
            'cycle = cm_teach_test.cycle:main',
        ],
    },
)
