from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution


def generate_launch_description():

    world= Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_frame',
            arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'map', 'world'],
            output='screen'
    )
    
    
    can_imu_receiver = Node(
        package='dfrobot_imu_can',
        executable='can_imu_receiver_node',
        name='can_imu_receiver',
        output='screen'
    )   


    imu_rviz = Node(
        package='dfrobot_imu_can',
        executable='imu_rviz.py',
        name='imu_rviz_node',
        output='screen',
    )

    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare('dfrobot_imu_can'), 'rviz', 'imu.rviz']
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
   
    )
    
    return LaunchDescription([
        can_imu_receiver,
        imu_rviz,
        rviz_node,
        world,
        
        
    ])
