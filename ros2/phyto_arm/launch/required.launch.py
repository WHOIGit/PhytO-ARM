"""Run a deployment until any of its launched processes exits."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include_deployment(context):
    return [
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare('phyto_arm'), 'launch', LaunchConfiguration('launch_file')]
            ),
            launch_arguments=context.launch_configurations.items(),
        )
    ]


def stop_deployment(event, context):
    if not context.is_shutdown:
        return [Shutdown(reason=f'{event.process_name} exited')]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('launch_file'),
            RegisterEventHandler(OnProcessExit(on_exit=stop_deployment, handle_once=True)),
            OpaqueFunction(function=include_deployment),
        ]
    )
