# Launch Franka FR3 Gazebo simulation with CartImpKDL6DoF based on joint_impedance_example_controller with KDL

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def get_robot_description(context: LaunchContext, robot_type, load_gripper, franka_hand):
    robot_type_str = context.perform_substitution(robot_type)
    load_gripper_str = context.perform_substitution(load_gripper)
    franka_hand_str = context.perform_substitution(franka_hand)

    franka_ls2n_share = get_package_share_directory('franka_ls2n')

    xacro_file = os.path.join(franka_ls2n_share, 'description', 'fr3_ls2n.urdf.xacro')

    robot_description_config = xacro.process_file(
        xacro_file,
        mappings={
            'robot_type':    robot_type_str,
            'hand':          load_gripper_str,
            'ros2_control':  'true',
            'gazebo':        'true',
            'gazebo_effort': 'true',
            'ee_id':         franka_hand_str,
        },
    )
    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    return [robot_state_publisher]


def generate_launch_description() -> LaunchDescription:

    load_gripper = LaunchConfiguration('load_gripper')
    franka_hand  = LaunchConfiguration('franka_hand')
    robot_type   = LaunchConfiguration('robot_type')
    namespace    = LaunchConfiguration('namespace')

    load_gripper_arg = DeclareLaunchArgument('load_gripper', default_value='false')
    franka_hand_arg  = DeclareLaunchArgument('franka_hand',  default_value='franka_hand')
    robot_type_arg   = DeclareLaunchArgument('robot_type',   default_value='fr3')
    namespace_arg    = DeclareLaunchArgument('namespace',     default_value='')


    #  robot_state_publisher 
    robot_state_publisher = OpaqueFunction(
        function=get_robot_description,
        args=[robot_type, load_gripper, franka_hand],
    )

    # Gazebo
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(
        get_package_share_directory('franka_description')
    )

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': 'empty.sdf -r'}.items(),
    )

    # Spawn 
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=namespace,
        arguments=['-topic', '/robot_description'],
        output='screen',
    )

    # RViz visualisation
    rviz_config = os.path.join(
        get_package_share_directory('franka_ls2n'), 'rviz', 'franka_interactive_marker.rviz'
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=namespace,
        arguments=['--display-config', rviz_config, '-f', 'world'],
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        namespace=namespace,
        parameters=[{'source_list': ['joint_states'], 'rate': 30}],
    )

    interactive_marker = Node(
        package='franka_ls2n',
        executable='interactive_marker.py',
        name='interactive_marker',
        parameters=[{'tcp_frame': 'fr3_link8'}],
        output='screen',
    )

    # Controller
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=[
            'ros2', 'control', 'load_controller',
            '--set-state', 'active',
            'joint_state_broadcaster',
        ],
        output='screen',
    )

    load_joint_impedance_coro_controller = ExecuteProcess(
        cmd=[
            'ros2', 'control', 'load_controller',
            '--set-state', 'active',
            'cart_imp_kdl_6dof',
        ],
        output='screen',
    )

    return LaunchDescription([
        load_gripper_arg,
        franka_hand_arg,
        robot_type_arg,
        namespace_arg,

        gazebo,
        robot_state_publisher,
        rviz,
        spawn,
        joint_state_publisher,

        # load joint_state_broadcaster after robot is spawned
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn,
                on_exit=[load_joint_state_broadcaster],
            )
        ),
        # load controller after joint_state_broadcaster is active
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_joint_state_broadcaster,
                on_exit=[load_joint_impedance_coro_controller],
            )
        ),
        # start interactive marker only after controller is active 
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=load_joint_impedance_coro_controller,
                on_exit=[interactive_marker],
            )
        ),
    ])
