"""The L1W for Pashupati: l1w_bringup plus the docking backend (ROBOT_DRIVER=l1w_arc_dock/l1w.launch.py).

dock_mode (L1W_DOCK_MODE in pashupati.env, default arc) must match scripts/dock_mode.sh:
  arc: the vendor ARC docks; arc_dock_node runs in the driver namespace, so its docking services
       are /<namespace>/docking/* (site file: docking_ns: <namespace>/docking, DOCKING=false).
  sdk: the stack's own docking_node docks (DOCKING=true, docking_ns: docking, its parameters from
       config/l1w_docking_sdk.yaml in the site file); dock_support_node supplies the dock tag TF
       and the charge hooks /l1w/dock_power/on|off.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    bringup = PathJoinSubstitution([FindPackageShare('l1w_bringup'), 'launch', 'bringup.launch.py'])
    sdk_params = PathJoinSubstitution(
        [FindPackageShare('l1w_arc_dock'), 'config', 'l1w_docking_sdk.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='l1w'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # The D435i for the low obstacles (as l1w_bringup does by default); false where none is
        # fitted. On this L1W its USB link is flaky: some boots it does not enumerate at all.
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument(
            'dock_mode', default_value=EnvironmentVariable('L1W_DOCK_MODE', default_value='arc'),
            choices=['arc', 'sdk'], description='docking backend, as scripts/dock_mode.sh set it'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'namespace': namespace,
                'use_camera': LaunchConfiguration('use_camera'),
            }.items(),
        ),
        Node(
            condition=LaunchConfigurationEquals('dock_mode', 'arc'),
            package='l1w_arc_dock',
            executable='arc_dock_node',
            name='arc_dock_node',
            namespace=namespace,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[{'robot_ns': namespace}],
        ),
        # Root namespace: the file's dock_support_node section matches /dock_support_node.
        Node(
            condition=LaunchConfigurationEquals('dock_mode', 'sdk'),
            package='l1w_arc_dock',
            executable='dock_support_node',
            name='dock_support_node',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[sdk_params, {'robot_ns': namespace}],
        ),
    ])
