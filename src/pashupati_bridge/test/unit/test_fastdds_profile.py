"""deploy/l1w/fastdds.xml: room for the camera images in shared memory, UDP on localhost only."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

DEPLOY = Path(__file__).resolve().parents[4] / 'deploy' / 'l1w'
NS = {'f': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
FRAME = 1280 * 720 * 3


def transports() -> dict:
    """Return the profile's transport descriptors by id."""
    root = ET.parse(DEPLOY / 'fastdds.xml').getroot()
    found = root.iterfind('.//f:transport_descriptor', NS)
    return {t.findtext('f:transport_id', namespaces=NS): t for t in found}


def test_shared_memory_holds_several_frames():
    """The default 512 KB segment lost nearly every 2.7 MB image; a few frames must fit."""
    shm = [t for t in transports().values() if t.findtext('f:type', namespaces=NS) == 'SHM']
    assert len(shm) == 1
    assert int(shm[0].findtext('f:segment_size', namespaces=NS)) >= 8 * FRAME


def test_udp_stays_on_localhost_and_the_profile_is_used():
    """The profile replaces the built-in transports, so it must keep ROS_LOCALHOST_ONLY's limit."""
    root = ET.parse(DEPLOY / 'fastdds.xml').getroot()
    participant = root.find('f:participant', NS)
    assert participant.get('is_default_profile') == 'true'
    assert participant.findtext('f:rtps/f:useBuiltinTransports', namespaces=NS) == 'false'
    used = [t.text for t in participant.iterfind('f:rtps/f:userTransports/f:transport_id', NS)]
    assert sorted(used) == sorted(transports())
    for t in transports().values():
        if t.findtext('f:type', namespaces=NS) == 'UDPv4':
            addresses = [a.text for a in t.iterfind('f:interfaceWhiteList/f:address', NS)]
            assert addresses == ['127.0.0.1']


def test_robot_env_points_at_the_profile():
    """The image publishers get the profile, not the whole stack (32 MB of RAM per process)."""
    env = (DEPLOY / 'pashupati.env').read_text()
    assert '\nIMAGE_DDS_PROFILE=/etc/pashupati/fastdds.xml\n' in env
    assert '\nFASTRTPS_DEFAULT_PROFILES_FILE=' not in env
    assert 'ROS_LOCALHOST_ONLY=1\n' in env
