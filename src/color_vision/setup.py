from setuptools import setup

package_name = 'color_vision'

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
    description='cell_vision_node(D435, ArUco), inspect_node(C922 측정)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cell_vision_node = color_vision.cell_vision_node:main',
            'inspect_node = color_vision.inspect_node:main',
            'sample_tool = color_vision.sample_tool:main',
        ],
    },
)
