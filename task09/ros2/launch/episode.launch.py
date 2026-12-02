"""Run a finite episode with a shared profile or a backend-specific transfer profile."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def episode(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    config_dir = Path(get_package_share_directory('elbow_lab')) / 'config'
    profile = config_dir / 'reference.yaml'
    if value('profile') == 'transfer' and value('backend') == 'mujoco':
        profile = config_dir / 'mujoco_transfer.yaml'
    if value('config_file'):
        profile = Path(value('config_file')).resolve()
    if not profile.is_file():
        raise FileNotFoundError(profile)
    probe = Node(
        package='elbow_lab', executable='probe', output='screen',
        arguments=['--mode', value('mode'), '--output', value('output'),
                   '--start', value('start'), '--goal', value('goal')],
        parameters=[str(profile)],
    )

    def finished(event, _context):
        if event.returncode:
            raise RuntimeError(f'probe exited with status {event.returncode}')
        return [EmitEvent(event=Shutdown(reason='episode complete'))]

    return [RegisterEventHandler(OnProcessExit(target_action=probe, on_exit=finished)), probe]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='mujoco', choices=['mujoco', 'gazebo']),
        DeclareLaunchArgument('profile', default_value='reference', choices=['reference', 'transfer']),
        DeclareLaunchArgument('mode', default_value='policy', choices=['policy', 'step']),
        DeclareLaunchArgument('start', default_value='-0.45'),
        DeclareLaunchArgument('goal', default_value='-0.60'),
        DeclareLaunchArgument('output', description='Path to episode CSV'),
        DeclareLaunchArgument('config_file', default_value='', description='Override the chosen ROS parameter file'),
        OpaqueFunction(function=episode),
    ])
