# -*- coding: utf-8 -*-
"""build_from_obs.py --map-dir: 输出必须落到对应地图目录, 不能全局共用."""
import os
import sys
import tempfile
import unittest

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_from_obs
from landmark_observations import (Observation, Pose, map_to_body,
                                   write_observations, write_poses_csv)


class BuildFromObsMapDirTest(unittest.TestCase):
    def test_map_dir_writes_reflectors_yaml(self):
        outdir = tempfile.mkdtemp()
        map_dir = os.path.join(outdir, 'floor3')
        os.makedirs(map_dir)
        poses = [Pose(1, 0.0, 0.0, 0.0, 0.0),
                 Pose(2, 1.0, 1.0, 0.0, 0.0),
                 Pose(3, 2.0, 2.0, 0.0, 0.0)]
        truth = (10.0, 5.0)
        obs = []
        for p in poses:
            bx, by = map_to_body(truth[0], truth[1], p)
            obs.append(Observation('floor3', p.kf, p.t, 'reflector', 'K',
                                   bx, by, 0.0))
        write_observations(os.path.join(outdir, 'observations.jsonl'), obs)
        write_poses_csv(os.path.join(outdir, 'poses.csv'), poses)

        old_argv = sys.argv
        sys.argv = ['build_from_obs.py', outdir, '--map-dir', map_dir]
        try:
            build_from_obs.main()
        finally:
            sys.argv = old_argv

        path = os.path.join(map_dir, 'reflectors.yaml')
        self.assertTrue(os.path.isfile(path))
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
        self.assertEqual('floor3', data['map_id'])
        self.assertEqual(1, len(data['landmarks']))


if __name__ == '__main__':
    unittest.main()
