from setuptools import setup

package_name = 'fr5_driver'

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
    description='FAIRINO SDK 드라이버: 궤적 액션, 관절 상태, 그리퍼',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fr5_driver_node = fr5_driver.fr5_driver_node:main',
            'fr5_check = fr5_driver.fr5_check:main',
        ],
    },
)
