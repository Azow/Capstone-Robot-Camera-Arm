from setuptools import find_packages, setup

package_name = 'arm_config'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/arm.yaml', 'config/lens.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zachw',
    maintainer_email='zachw@todo.todo',
    description='The one place the arm hardware config lives: motors, drivers, limits, lens.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_config_show = arm_config.cli:show',
            'arm_config_board_lines = arm_config.cli:board_lines',
        ],
    },
)
