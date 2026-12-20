from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'amr_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'meshes', 'visual'), glob('meshes/visual/*.stl')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Yousef Edrees',
    maintainer_email='yousefedrees2004@gmail.com',
    description='Core ROS 2 autonomy nodes, pure URDF, configs, and launch files for the MCT443s AMR.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lane_node = amr_robot.lane_node:main',
            'obstacle_node = amr_robot.obstacle_node:main',
            'control_node = amr_robot.control_node:main',
            'env_viz_node = amr_robot.env_viz_node:main',
            'esp32_bridge_node = amr_robot.esp32_bridge_node:main',
            'imu_gyro_calib = amr_robot.imu_gyro_calib:main',
            'tof_calib_node = amr_robot.tof_calib_node:main',
            'encoder_filter_node = amr_robot.encoder_filter_node:main',
            'hw_gui = amr_robot.hw_gui:main',
            'run_gui = amr_robot.run_gui:main',
            'goto_pose_node = amr_robot.goto_pose_node:main',
        ],
    },
)
