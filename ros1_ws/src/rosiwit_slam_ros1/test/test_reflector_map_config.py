#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Map-scoped reflector calibration config helpers (offline, no ROS).

    python3 -m unittest test_reflector_map_config
"""
import os
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')
sys.path.insert(0, SCRIPTS)

from reflector_map_config import (load_map_reflector_config,
                                  map_dir_from_path, map_id_from_dir,
                                  reflector_config_path)


class ReflectorMapConfigTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def test_map_dir_from_path_accepts_file_or_dir(self):
        base = os.path.join(self.tmp, 'map')
        self.assertEqual(self.tmp, map_dir_from_path(base))
        self.assertEqual(self.tmp, map_dir_from_path(base + '.yaml'))
        self.assertEqual(self.tmp, map_dir_from_path(base + '.pcd'))
        self.assertEqual(self.tmp, map_dir_from_path(self.tmp))
        self.assertEqual('', map_dir_from_path(''))

    def test_map_id_and_config_path(self):
        d = os.path.join(self.tmp, 'floor3')
        os.makedirs(d)
        self.assertEqual('floor3', map_id_from_dir(d))
        self.assertEqual(os.path.join(d, 'reflectors.yaml'),
                         reflector_config_path(d))

    def test_load_reflectors_yaml(self):
        d = os.path.join(self.tmp, 'floor3')
        os.makedirs(d)
        with open(os.path.join(d, 'reflectors.yaml'), 'w') as f:
            yaml.safe_dump({'map_id': 'floor3',
                            'reflectors': [{'x': 1.0, 'y': 2.0},
                                           {'x': 3.0, 'y': 4.0}]}, f)
        cfg = load_map_reflector_config(d)
        self.assertEqual('floor3', cfg['map_id'])
        self.assertEqual([(1.0, 2.0), (3.0, 4.0)], cfg['reflectors'])
        self.assertEqual([], cfg['pair_landmarks'])

    def test_landmarks_yaml_is_fallback_for_reflectors(self):
        d = os.path.join(self.tmp, 'floor4')
        os.makedirs(d)
        with open(os.path.join(d, 'landmarks.yaml'), 'w') as f:
            yaml.safe_dump({'landmarks': [{'key': 'A-1', 'x': 5.0, 'y': 6.0,
                                           'n': 10}]}, f)
        cfg = load_map_reflector_config(d)
        self.assertEqual([(5.0, 6.0)], cfg['reflectors'])

    def test_missing_config_returns_empty(self):
        d = os.path.join(self.tmp, 'empty')
        os.makedirs(d)
        cfg = load_map_reflector_config(d)
        self.assertEqual([], cfg['reflectors'])
        self.assertEqual('', cfg['config_path'])
        self.assertEqual([], load_map_reflector_config('')['reflectors'])


if __name__ == '__main__':
    unittest.main()
