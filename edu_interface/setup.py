import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'edu_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'description'), glob('description/*.xacro')),
        (os.path.join('share', package_name, 'description', 'meshes', 'visual'), glob('description/meshes/visual/*.dae')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alejandro Diaz',  
    maintainer_email='alejandro.diaz-benavidez@eleves.ec-nantes.fr',
    description='ODrive Ros2 control interface for Franka robot teleoperation',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'edu_interface_control = edu_interface.edu_interface_control:main',
            'edu_interface_rviz_ros2 = edu_interface.edu_interface_rviz_ros2:main',
            'virtual_wall_bridge = edu_interface.virtual_wall_bridge:main',
        ],
    },
)