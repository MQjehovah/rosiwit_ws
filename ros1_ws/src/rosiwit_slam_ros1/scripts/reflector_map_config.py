#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Map-scoped reflector calibration config helpers.

反光贴坐标是相对某一张地图的; 多楼层机器人必须按地图目录分别保存/加载:
    <map_dir>/reflectors.yaml   # 运行时优先
    <map_dir>/landmarks.yaml    # tools/landmark_map 的后处理输出, 作为回退

文件内容支持:
    reflectors: [{x, y}, ...]
    landmarks:  [{key, x, y, ...}, ...]
    pair_landmarks: [...]
    board_landmarks: [...]
    map_id: floor/map id

Python 2/3 compatible, no ROS dependency.
"""
from __future__ import print_function

import os

_CONFIG_NAMES = ('reflectors.yaml', 'landmarks.yaml')
_SUFFIXES = ('.yaml', '.yml', '.pgm', '.pcd', '.xzmap', '.jpg', '.jpeg', '.png')


def map_dir_from_path(path):
    """'/dir/map.yaml' / '/dir/map.pcd' / '/dir/map' / '/dir' -> '/dir'."""
    p = (path or '').strip()
    if not p:
        return ''
    if p.endswith(_SUFFIXES):
        return os.path.dirname(p)
    if os.path.isdir(p):
        return p.rstrip('/') or '/'
    return os.path.dirname(p)


def map_id_from_dir(map_dir):
    if not map_dir:
        return ''
    return os.path.basename(map_dir.rstrip('/')) or map_dir


def reflector_config_path(map_dir):
    if not map_dir:
        return ''
    for name in _CONFIG_NAMES:
        p = os.path.join(map_dir, name)
        if os.path.isfile(p):
            return p
    return os.path.join(map_dir, _CONFIG_NAMES[0])


def _load_yaml(path):
    try:
        import yaml
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _points(items):
    out = []
    if not isinstance(items, (list, tuple)):
        return out
    for it in items:
        try:
            if isinstance(it, dict):
                out.append((float(it['x']), float(it['y'])))
            elif isinstance(it, (list, tuple)) and len(it) >= 2:
                out.append((float(it[0]), float(it[1])))
        except (KeyError, TypeError, ValueError):
            continue
    return out


def load_map_reflector_config(map_dir):
    """Return dict(map_id, config_path, reflectors, pair_landmarks, board_landmarks).

    No file -> empty lists; never raises.
    """
    out = {'map_id': map_id_from_dir(map_dir), 'config_path': '',
           'reflectors': [], 'pair_landmarks': [], 'board_landmarks': []}
    if not map_dir:
        return out
    path = reflector_config_path(map_dir)
    if not os.path.isfile(path):
        return out
    out['config_path'] = path
    data = _load_yaml(path)
    out['reflectors'] = _points(data.get('reflectors'))
    if not out['reflectors']:
        out['reflectors'] = _points(data.get('landmarks'))
    for key in ('pair_landmarks', 'board_landmarks'):
        v = data.get(key)
        if isinstance(v, list):
            out[key] = v
    if data.get('map_id'):
        out['map_id'] = str(data['map_id'])
    return out
