#!/usr/bin/env python3
"""Offline map_convert checks. Pass the built executable as the only argument."""
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest


def pcd(path, intensity, weight=None):
    names = "x y z intensity normal_x normal_y normal_z curvature"
    sizes = "4 4 4 4 4 4 4 4"
    types = "F F F F F F F F"
    data = struct.pack("<8f", 1., 2., 3., intensity, 0., 1., 0., 0.)
    if weight is not None:
        names += " w flags"
        sizes += " 4 1"
        types += " F U"
        data += struct.pack("<fB", weight, 8)
    counts = " ".join(["1"] * len(names.split()))
    header = ("VERSION 0.7\nFIELDS {}\nSIZE {}\nTYPE {}\nCOUNT {}\n"
              "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n")
    path.write_bytes(header.format(names, sizes, types, counts).encode() + data)


class Migration(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.old = self.root / "legacy.overlay.pcd"
        self.out = self.root / "new.overlay.pcd"
        self.base = self.root / "map.pcd"
        pcd(self.old, 1.)
        pcd(self.base, 72.)

    def convert(self, status, src, dst, *args):
        cmd = [executable, "--old", str(src), "--out", str(dst)] + list(map(str, args))
        run = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=15)
        self.assertEqual(run.returncode, status, run.stdout.decode(errors="replace"))
        self.assertFalse(list(self.root.glob("*.tmp.*")))

    def test_migrate_once(self):
        for weight in (None, 127.5, 255.):
            pcd(self.old, 1. if weight is None else 32., weight)
            original = self.old.read_bytes()
            self.convert(0, self.old, self.out, "--base", self.base)
            self.assertEqual(self.old.read_bytes(), original)
            payload = self.out.read_bytes()
            header, raw = payload.split(b"DATA binary\n", 1)
            self.assertIn(b"w flags v wm_version", header)
            values = struct.unpack_from("<9fBfB", raw)
            self.assertEqual(values[3], 72. if weight is None else 32.)
            self.assertEqual(values[4:7], (0., 1., 0.))
            self.assertAlmostEqual(values[8], (weight or 1.) / 255.)
            if weight is not None:
                self.assertEqual(values[9], 8)
            self.assertEqual(values[-2:], (0.5, 2))
            self.convert(3, self.out, self.old)
            self.assertEqual(self.old.read_bytes(), original)
            self.assertEqual(self.out.read_bytes(), payload)

    def test_aliases(self):
        original = self.old.read_bytes()
        base = self.base.read_bytes()
        link = self.root / "alias.pcd"
        os.link(str(self.old), str(link))
        sym = self.root / "sym.pcd"
        sym.symlink_to(self.base)
        for path in (self.old, self.base, link, sym):
            self.convert(1, self.old, path, "--base", self.base)
        self.assertEqual(self.old.read_bytes(), original)
        self.assertEqual(self.base.read_bytes(), base)
        self.assertTrue(sym.is_symlink())

    def test_invalid_inputs_preserve_output(self):
        self.out.write_bytes(b"previous")
        self.convert(2, self.old, self.out, "--leaf", "nan")
        self.convert(1, self.old, self.root / "missing" / "out.pcd")
        pcd(self.old, 12., math.nan)
        self.convert(1, self.old, self.out)
        self.old.write_bytes(self.old.read_bytes()[:-4])
        self.convert(1, self.old, self.out)
        self.assertEqual(self.out.read_bytes(), b"previous")


if __name__ == "__main__":
    executable = str(Path(sys.argv.pop(1)).resolve())
    unittest.main()
