"""Start exactly one simulator and its controller manager."""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def bench(context):
    backend = LaunchConfiguration('backend').perform(context)
    share = Path(get_package_share_directory('elbow_lab'))
    description = xacro.process_file(
        str(share / 'description/elbow.urdf.xacro'),
        mappings={'backend': backend, 'share': str(share)},
    ).toxml()
    publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
    )
    if backend == 'mujoco':
        servers = [Node(
            package='mujoco_ros2_control', executable='ros2_control_node',
            parameters=[str(share / 'config/controllers.yaml'), {'use_sim_time': True}],
            output='screen',
        )]
    else:
        servers = [
            ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', str(share / 'description/bench.sdf')]),
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'bench', '-name', 'bench_elbow', '-topic', 'robot_description']),
        ]
    spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'elbow_controller', '--controller-manager-timeout', '90',
                   '--param-file', str(share / 'config/controllers.yaml')],
    )
    return [publisher, *servers, spawner]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='mujoco', choices=['mujoco', 'gazebo']),
        OpaqueFunction(function=bench),
    ])
