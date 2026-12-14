from setuptools import setup

package_name = 'color_app'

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
    description='task_manager_node(상태 머신), ui_node(PyQt5)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'task_manager_node = color_app.task_manager_node:main',
            'ui_node = color_app.ui_node:main',
        ],
    },
)
