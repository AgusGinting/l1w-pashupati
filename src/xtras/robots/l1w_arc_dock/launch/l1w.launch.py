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
        # The D435i for the low obstacles (as l1w_bringup does by default); false where none is
        # fitted. On this L1W its USB link is flaky: some boots it does not enumerate at all.
        DeclareLaunchArgument('use_camera', default_value='true'),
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
