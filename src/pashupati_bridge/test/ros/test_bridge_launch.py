"""bridge.launch.py: the DDS profile for images goes to the camera node only."""

from __future__ import annotations

import importlib.util
from pathlib import Path

from launch import LaunchContext
import pytest

LAUNCH_FILE = Path(__file__).resolve().parents[2] / 'launch' / 'bridge.launch.py'


@pytest.mark.parametrize('profile', ['', '/etc/x.xml'])
def test_only_the_camera_node_gets_the_dds_profile(monkeypatch, profile):
    """Every process that loads the profile allocates its large shared-memory segment."""
    spec = importlib.util.spec_from_file_location('bridge_launch', LAUNCH_FILE)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    monkeypatch.setattr(launch.pl, 'parameter_files', lambda *_: [])
    monkeypatch.setenv('IMAGE_DDS_PROFILE', profile)
    context = LaunchContext()
    for action in launch.generate_launch_description().get_launch_arguments():
        action.visit(context)
    context.launch_configurations.update({'camera': 'rtsp', 'camera_url': 'rtsp://10.0.0.5/live'})
    teleop, camera = launch.nodes(context)
    assert not teleop.additional_env
    env = [tuple(s[0].text for s in pair) for pair in camera.additional_env or []]
    assert env == ([('FASTRTPS_DEFAULT_PROFILES_FILE', profile)] if profile else [])
