from __future__ import annotations

from pashupati_bridge.core import commands
import pytest


def test_every_trigger_is_a_dharma_service():
    assert commands.TRIGGERS['estop'] == 'control/estop/engage'
    assert commands.TRIGGERS['nav_start'] == 'navigation/start'
    assert commands.TRIGGERS['record_start'] == 'route/start'
    assert commands.TRIGGERS['dock'] == 'docking/dock'
    assert commands.TRIGGERS['dock_start'] == 'docking/dock'
    assert commands.TRIGGERS['dock_stop'] == 'docking/undock'
    assert commands.TRIGGERS['mapping_save'] == 'mapping/save'
    assert 'list_sites' in commands.LOCAL


def test_mapping_start_maps_the_active_site_unless_one_is_given():
    start = commands.mapping_start_fields
    assert start({}, 'mall_lippo') == {'site': 'mall_lippo', 'reset': False}
    assert start({'reset': True}, 'lobby') == {'site': 'lobby', 'reset': True}
    assert commands.mapping_start_fields({'site': 'gudang-2'}, 'lobby')['site'] == 'gudang-2'
    for args, active in (({}, ''), ({'site': '../etc'}, 'lobby'), ({'reset': 'yes'}, 'lobby')):
        with pytest.raises(ValueError):
            commands.mapping_start_fields(args, active)


def test_docking_services_follow_the_docking_namespace():
    assert commands.docking_service('docking/dock', 'docking') == 'docking/dock'
    assert commands.docking_service('docking/undock', '/l1w/docking/') == 'l1w/docking/undock'
    assert commands.docking_service('docking/status', 'l1w/docking') == 'l1w/docking/status'
    assert commands.docking_service('navigation/start', 'l1w/docking') == 'navigation/start'
    assert commands.docking_service('docking/dock', '') == 'docking/dock'


def test_moves_wait_for_the_undock():
    docked = {'state': 'docked', 'message': '', 'charging': True}
    for name in ('nav_start', 'nav_resume', 'stand_up'):
        assert commands.docked_refusal(name, docked) == 'docking docked: undock first'
    for name in ('dock_stop', 'undock', 'estop', 'sit_down', 'nav_stop'):
        assert commands.docked_refusal(name, docked) is None
    for word in ('idle', 'failed'):
        assert commands.docked_refusal('nav_start', {'state': word}) is None
    assert commands.docked_refusal('nav_start', None) is None
    assert commands.docking_busy({'state': 'undocking'}) == 'undocking'
    assert commands.docking_busy(None) == ''


def test_modes():
    assert commands.mode_of({'mode': 'REMOTE'}) == 'remote'
    assert commands.mode_of({}) == 'auto'
    with pytest.raises(ValueError):
        commands.mode_of({'mode': 'fly'})


def test_dwell():
    assert commands.dwell_seconds(5) == 5.0
    for bad in (0, -1, 4000, 'x', float('nan'), True):
        with pytest.raises(ValueError):
            commands.dwell_seconds(bad)


def test_inspection_arguments():
    assert commands.inspection_parameters({'interval': 0.05}) == [('interval_sec', 0.1)]
    assert commands.people_parameters({'enabled': False}) == [('enabled', False)]
    with pytest.raises(ValueError):
        commands.people_parameters({'enabled': 0})


def test_patrol_speed():
    assert commands.patrol_speed(0.456, 0.1, 0.6) == 0.46
    for bad in (0.05, 0.7, None, 'fast'):
        with pytest.raises(ValueError, match=r'0\.1 to 0\.6'):
            commands.patrol_speed(bad, 0.1, 0.6)


def test_ids_and_camera_rate():
    assert commands.command_id(3) == 3 and commands.command_id('a') == 'a'
    assert commands.command_id(True) is None and commands.command_id([1]) is None
    assert commands.camera_period(2.0, 8.0) == 0.5
    assert commands.camera_period(100.0, 8.0) == 1.0 / 8.0
    assert commands.camera_period(float('nan'), 8.0) is None
    assert commands.camera_period(None, 8.0) is None


def test_mapping_stop_saves_unless_told_not_to():
    assert commands.mapping_stop_saves({}) is True
    assert commands.mapping_stop_saves({'save': True}) is True
    assert commands.mapping_stop_saves({'save': False}) is False
    with pytest.raises(ValueError):
        commands.mapping_stop_saves({'save': 'no'})


def test_load_site_takes_a_valid_site_name():
    assert commands.load_site_fields({'site': 'kantor'}) == {'site': 'kantor'}
    for args in ({}, {'site': ''}, {'site': '../etc'}, {'site': 'Lobby'}, {'site': 3}):
        with pytest.raises(ValueError):
            commands.load_site_fields(args)


def test_load_site_origin_is_a_bool_and_its_reply_reads_not_localized():
    assert commands.load_site_origin({}) is False
    assert commands.load_site_origin({'origin': True}) is True
    with pytest.raises(ValueError):
        commands.load_site_origin({'origin': 'yes'})
    assert commands.origin_reply('lobby').startswith('loaded lobby, not localized: ')
