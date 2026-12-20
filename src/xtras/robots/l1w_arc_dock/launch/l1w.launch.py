"""The L1W for Pashupati: l1w_bringup plus arc_dock_node (ROBOT_DRIVER=l1w_arc_dock/l1w.launch.py).

arc_dock_node runs in the driver namespace, so its docking services are /<namespace>/docking/*
and never meet the stack's own docking_node (/docking/*): point the handheld and NETRA at them
with docking_ns: <namespace>/docking in the site file.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    bringup = PathJoinSubstitution([FindPackageShare('l1w_bringup'), 'launch', 'bringup.launch.py'])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='l1w'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # This L1W carries no RealSense: its node only kept failing and the health monitor
        # reported its missing camera_info (true: start it, as l1w_bringup does by default).
        DeclareLaunchArgument('use_camera', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'namespace': namespace,
                'use_camera': LaunchConfiguration('use_camera'),
            }.items(),
        ),
        Node(
            package='l1w_arc_dock',
            executable='arc_dock_node',
            name='arc_dock_node',
            namespace=namespace,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[{'robot_ns': namespace}],
        ),
    ])
