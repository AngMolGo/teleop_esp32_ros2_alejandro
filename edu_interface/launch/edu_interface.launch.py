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

    # Paths to config files
    urdf_xacro = os.path.join(pkg_share, 'description', 'robot.urdf.xacro')
    rviz_config = os.path.join(pkg_share, 'rviz', 'edu_interface.rviz')
    controllers_yaml = os.path.join(pkg_share, 'config', 'ros2_control.yaml')

    # Turn the robot's Xacro file into a full URDF, for robot_state_publisher
    # and ros2_control to use.
    robot_description_content = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf_xacro]),
        value_type=str
    )
    robot_description = {'robot_description': robot_description_content}

    # Static link between the "map" and "world" frames — needed so RViz
    # has a common reference frame for everything else.
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_frame',
        arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'world'],
    )

    # Publishes TF transforms from the robot's joint states
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace='odrive',
        output='screen',
        parameters=[robot_description],
    )

    # ros2_control's main node — loads the ODrive hardware interface
    odrive_controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace='odrive',
        output='screen',
        parameters=[robot_description, controllers_yaml],
    )

    # Publishes joint states (position/velocity/effort) from the ODrive
    odrive_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/odrive/controller_manager'],
        output='screen',
    )

    # Torque/effort controller — this is what edu_interface_control.py
    # sends haptic commands to
    odrive_effort_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['effort_controller', '--controller-manager', '/odrive/controller_manager'],
        output='screen',
    )

    # The effort_controller can only load once the joint_state_broadcaster
    # is up — this waits for it to finish starting before spawning it.
    delay_effort_spawner_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=odrive_broadcaster_spawner,
            on_exit=[odrive_effort_spawner],
        )
    )

    # CAN bridge: reads IMU + joystick + trigger data from the ESP32 over
    # CAN, and publishes it as ROS2 topics
    imu_node = Node(
        package='teleop_can_bridge',
        executable='teleop_can_bridge',
        name='teleop_can_bridge',
        output='screen',
    )

    # RViz helper node for the interface (markers, visualization extras)
    edu_rviz_node = Node(
        package='edu_interface',
        executable='edu_interface_rviz_ros2',
        name='edu_interface',
        output='screen'
    )

    # Main interface control node — delayed 3.5s so the ODrive and its
    # controllers are fully up and ready before this starts sending commands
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

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_interface',
        output='screen',
        arguments=['-d', rviz_config],
    )

    return LaunchDescription([
        static_tf,
        robot_state_pub_node,
        odrive_controller_manager,
        odrive_broadcaster_spawner,
        delay_effort_spawner_after_broadcaster,
        imu_node,
        edu_rviz_node,
        edu_control_node,
        rviz_node,
    ])