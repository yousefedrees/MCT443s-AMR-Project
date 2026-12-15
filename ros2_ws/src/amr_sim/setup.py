from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'amr_sim'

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
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'worlds', 'textures'), glob('worlds/textures/*.png')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Yousef Edrees',
    maintainer_email='yousefedrees2004@gmail.com',
    description='Gazebo Harmonic simulation worlds and bridge for the MCT443s AMR (Laptop Only).',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_gui = amr_sim.sim_gui:main',
        ],
    },
)
