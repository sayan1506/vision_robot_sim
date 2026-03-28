from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'vision_robot_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament index registration
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        # package.xml
        ('share/' + package_name, ['package.xml']),
        # launch files
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),
        # world SDF files
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.sdf')),
        # robot model files
        (os.path.join('share', package_name, 'models', 'vision_robot'),
         glob('models/vision_robot/*')),
        # config / bridge params
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Vision-controlled mobile robot simulation (ROS 2 Jazzy + Gazebo Harmonic)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Node executables registered with ROS 2
            'vision_node  = vision_robot_sim.vision_node:main',
            'control_node = vision_robot_sim.control_node:main',
        ],
    },
)
