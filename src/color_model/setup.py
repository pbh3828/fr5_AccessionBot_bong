from setuptools import setup

package_name = 'color_model'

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
    description='흡광 모델 계산과 color_model_node',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'color_model_node = color_model.color_model_node:main',
            'fit_eps = color_model.fit_eps:main',
        ],
    },
)
