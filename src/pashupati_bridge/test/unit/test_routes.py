from __future__ import annotations

import os
import time

from pashupati_bridge.core.routes import has_dock, list_routes, list_sites, route_path
import pytest


def test_routes_are_listed_relative_and_newest_first(tmp_path):
    (tmp_path / 'lobby' / 'routes').mkdir(parents=True)
    old, new = tmp_path / 'lobby' / 'routes' / 'a.csv', tmp_path / 'lobby' / 'routes' / 'b.csv'
    old.write_text('x')
    new.write_text('x')
    os.utime(old, (time.time() - 100, time.time() - 100))
    (tmp_path / 'lobby' / 'tags.json').write_text('{}')
    assert list_routes(str(tmp_path)) == ['lobby/routes/b.csv', 'lobby/routes/a.csv']
    assert list_routes(str(tmp_path / 'missing')) == []


def test_only_csv_files_inside_the_sites(tmp_path):
    assert route_path(str(tmp_path), 'lobby/routes/a.csv') == 'lobby/routes/a.csv'
    assert route_path(str(tmp_path), str(tmp_path / 'lobby' / 'a.csv')) == 'lobby/a.csv'
    for bad in ('../x.csv', '/etc/passwd', 'lobby/tags.json', '', None):
        with pytest.raises(ValueError):
            route_path(str(tmp_path), bad)


def test_sites_are_listed_with_their_map_routes_and_dock(tmp_path):
    lobby = tmp_path / 'lobby'
    (lobby / 'routes').mkdir(parents=True)
    (lobby / 'routes' / 'a.csv').write_text('x,y\n')
    (lobby / 'routes' / 'notes.txt').write_text('')
    (lobby / 'map.yaml').write_text('image: map.pgm\n')
    (lobby / 'tags.json').write_text('{"charging_dock": {"x": 0.7}}')
    (tmp_path / 'gudang-2').mkdir()
    (tmp_path / 'gudang-2' / 'tags.json').write_text('{"pillar_3": {"x": 1.0}}')
    (tmp_path / 'Bad Name').mkdir()
    (tmp_path / 'stray.txt').write_text('')
    sites = list_sites(str(tmp_path), 'lobby')
    assert [s['site'] for s in sites] == ['gudang-2', 'lobby']
    gudang, lobby_site = sites
    assert gudang == {'site': 'gudang-2', 'active': False, 'map': False, 'mapped': 0,
                      'routes': 0, 'dock': False}  # fmt: skip
    assert lobby_site['active'] and lobby_site['map'] and lobby_site['dock']
    assert lobby_site['routes'] == 1 and lobby_site['mapped'] > 0
    assert list_sites(str(tmp_path / 'missing'), '') == []


def test_a_dock_needs_a_dock_tag(tmp_path):
    tags = tmp_path / 'tags.json'
    assert not has_dock(str(tags))  # no file
    for text, dock in (('{"pillar": {}}', False), ('{"a": {"role": "dock"}}', True),
                       ('{"charging_dock": {}}', True), ('not json', False), ('[1]', False)):
        tags.write_text(text)
        assert has_dock(str(tags)) is dock, text
