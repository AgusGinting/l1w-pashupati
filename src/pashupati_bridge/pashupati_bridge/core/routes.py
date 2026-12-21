"""Taught routes under the sites directory, as the handheld lists and loads them (no ROS)."""

from __future__ import annotations

import json
import os

from dharma_utils.io import PathError, expand, resolve_inside
from pashupati_bridge.core.commands import SITE_NAME

MAX_ROUTES = 50


def list_routes(sites_dir: str) -> list[str]:
    """Return route CSVs inside sites_dir, newest first, relative to it (<site>/routes/x.csv)."""
    root = os.path.realpath(expand(sites_dir))
    found = []
    for directory, _, files in os.walk(root):
        for name in files:
            if name.endswith('.csv'):
                path = os.path.join(directory, name)
                try:
                    found.append((os.path.getmtime(path), os.path.relpath(path, root)))
                except OSError:  # deleted while listing
                    continue
    return [path for _, path in sorted(found, reverse=True)[:MAX_ROUTES]]


def list_sites(sites_dir: str, active: str) -> list[dict]:
    """Return every site under sites_dir: {site, active, map, mapped (epoch s), routes, dock}."""
    root = os.path.realpath(expand(sites_dir))
    try:
        names = sorted(os.listdir(root))
    except OSError:
        return []
    sites = []
    for name in names:
        directory = os.path.join(root, name)
        if not SITE_NAME.match(name) or not os.path.isdir(directory):
            continue
        map_yaml = os.path.join(directory, 'map.yaml')
        try:
            mapped = int(os.path.getmtime(map_yaml))
        except OSError:
            mapped = 0
        try:
            routes = sum(f.endswith('.csv') for f in os.listdir(os.path.join(directory, 'routes')))
        except OSError:
            routes = 0
        dock = has_dock(os.path.join(directory, 'tags.json'))
        sites.append(
            {'site': name, 'active': name == active, 'map': mapped > 0, 'mapped': mapped,
             'routes': routes, 'dock': dock}
        )  # fmt: skip
    return sites


def has_dock(tags_file: str) -> bool:
    """Return True when a site's tags hold a charging dock (role "dock", or a *dock* frame)."""
    try:
        with open(tags_file, encoding='utf-8') as stream:
            tags = json.load(stream)
    except (OSError, ValueError):
        return False
    if not isinstance(tags, dict):
        return False
    return any(
        'dock' in name or (isinstance(tag, dict) and tag.get('role') == 'dock')
        for name, tag in tags.items()
    )


def route_path(sites_dir: str, file) -> str:
    """Return a route from the handheld as a path inside sites_dir; ValueError otherwise."""
    text = str(file or '').strip()
    if not text.endswith('.csv'):
        raise ValueError('route must be a .csv file of a site')
    root = os.path.realpath(expand(sites_dir))
    try:
        full = resolve_inside(root, text)
    except PathError as error:
        raise ValueError(f'route must be a file under {sites_dir}') from error
    return os.path.relpath(full, root)
