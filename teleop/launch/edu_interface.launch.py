#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    pkg_share = get_package_share_directory('edu_interface')

    # Rutas a archivos de configuración
    urdf_xacro = os.path.join(pkg_share, 'description', 'robot.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'edu_interface.rviz')
    controllers_yaml = os.path.join(pkg_share, 'config', 'ros2_control.yaml')

    # Procesamiento del archivo Xacro del Robot Físico
    robot_description_content = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_xacro]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}
    
    # 1. Transformada estática (map -> world)
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_frame',
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'world'],
    )

    # NUEVO: Publicador de estado del robot (Necesario para que RViz lea las mallas de Franka)
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='odrive',
        output='screen',
        parameters=[robot_description],
    )

    # 2. Administrador del ODrive protegido dentro de su propio NAMESPACE
    odrive_controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace='odrive',  # Aísla el nodo limpiamente en Humble
        output='screen',
        parameters=[robot_description, controllers_yaml],
    )

    # 3. Spawner para el Broadcaster (Lanzado de inmediato)
    odrive_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/odrive/controller_manager'],
        output='screen',
    )

    # 4. Spawner para el Controlador de Esfuerzos (Corregido a effort_controller en singular según el YAML)
    odrive_effort_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager', '/odrive/controller_manager'],
        output='screen',
    )

    # Lógica de Eventos: Forzamos a que el esfuerzo espere a que el broadcaster esté 100% listo
    delay_effort_spawner_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=odrive_broadcaster_spawner,
            on_exit=[odrive_effort_spawner],
        )
    )

    # 5. Nodo del Sensor IMU original
    imu_node = Node(
        package='dfrobot_imu_can',
        executable='can_imu_receiver_node',
        name='imu',
        output='screen',
    )

    # 6. Nodo de visualización interna edu_interface RViz
    edu_rviz_node = Node(
        package='edu_interface',
        executable='edu_interface_rviz_ros2',
        name='edu_interface',
        output='screen'
    )

    # 7. El Nodo de Control Purificado de Python (Retrasado 3.5s para asegurar que el hardware cargó)
    edu_control_node = TimerAction(
        period=3.5,
        actions=[
            Node(
                package='edu_interface',
                executable='edu_interface_control',
                name='control_node',
                output='screen'
            )
        ]
    )

    # 8. Interfaz Gráfica GUI
    gui_node = Node(
        package='edu_interface_gui',
        executable='edu_interface_gui',
        name='edu_interface_gui',
        output='screen',
    )

    # 9. Entorno de RViz2 Global
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_interface',
        output='screen',
        arguments=['-d', rviz_config],
    )

    return LaunchDescription([
        static_tf,
        robot_state_pub_node,  # <-- Añadido para procesar el URDF/Mallas
        odrive_controller_manager,
        odrive_broadcaster_spawner,
        delay_effort_spawner_after_broadcaster, # <-- Reemplaza al TimerAction del esfuerzo
        imu_node,
        edu_rviz_node,
        edu_control_node,
        gui_node,
        rviz_node,
    ])