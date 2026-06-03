import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'edu_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Archivos obligatorios de ROS 2
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # Copiar la carpeta launch
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        
        # Copiar la carpeta config (donde vive tu ros2_control.yaml)
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        
        # Copiar el archivo Xacro/URDF
        (os.path.join('share', package_name, 'description'), glob('description/*.xacro')),
        
        # Copiar todas las mallas (.dae) del brazo Franka
        (os.path.join('share', package_name, 'description', 'meshes', 'visual'), glob('description/meshes/visual/*.dae')),
        
        # Copiar la configuración de RViz
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tu Nombre',  # Cambia esto por tus datos
    maintainer_email='tu_correo@email.com',
    description='Interfaz de control para ODrive y brazo robot',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Registramos tus scripts de Python como nodos ejecutables
            'edu_interface_control = edu_interface.edu_interface_control:main',
            'edu_interface_rviz_ros2 = edu_interface.edu_interface_rviz_ros2:main',
        ],
    },
)