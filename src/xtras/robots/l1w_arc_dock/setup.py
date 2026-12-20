from setuptools import setup

package_name = 'l1w_arc_dock'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # arc_bridge.py also as a plain file: its systemd unit runs it with the vendor ROS
        # env only, where this workspace's Python path (egg-link with --symlink-install) is absent.
        ('share/' + package_name, ['package.xml', 'README.md', 'l1w_arc_dock/arc_bridge.py']),
        ('share/' + package_name + '/systemd',
         ['systemd/l1w-arc-bridge.service', 'systemd/l1w-arc-bridge-sdk.service']),
        ('share/' + package_name + '/launch', ['launch/l1w.launch.py']),
        ('share/' + package_name + '/config', ['config/l1w_docking_sdk.yaml', 'config/robot_l1w.yaml']),
        ('share/' + package_name + '/scripts', ['scripts/dock_mode.sh']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='l1w-pashupati',
    maintainer_email='dev@example.com',
    description='L1W docking and charging through the vendor ARC',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arc_dock_node = l1w_arc_dock.arc_dock_node:main',
            'arc_bridge = l1w_arc_dock.arc_bridge:main',
            'dock_support_node = l1w_arc_dock.dock_support_node:main',
        ],
    },
)
