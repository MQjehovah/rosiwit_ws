# -*- coding: utf-8 -*-
"""不依赖 dpkg-deb 打 .deb (Windows / 无 dpkg 环境用)。

.deb = ar 归档, 成员依次为:
  debian-binary   "2.0\\n"
  control.tar.gz  ./control (+ ./md5sums)
  data.tar.gz     ./opt/...

用法: python scripts/deb/reflector_pair/build_deb.py [--version 0.1.0]
"""
from __future__ import print_function

import argparse
import gzip
import hashlib
import io
import os
import tarfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
SRC = os.path.join(ROOT, 'ros1_ws', 'src', 'rosiwit_slam_ros1')
PKG = 'xzrobot-reflector-pair'
DEST_REL = 'opt/ros/melodic/share/rosiwit_slam_ros1'

# (源文件, 安装后相对 DEST_REL 的路径, 权限)
FILES = [
    ('scripts/reflector_pairs.py', 'scripts/reflector_pairs.py', 0o644),
    ('scripts/reflector_observe_node.py', 'scripts/reflector_observe_node.py', 0o755),
    ('config/reflector_pair_14004361.yaml', 'config/reflector_pair.yaml', 0o644),
    ('launch/reflector_pair.launch', 'launch/reflector_pair.launch', 0o644),
]

CONTROL = """Package: {pkg}
Version: {ver}
Section: misc
Priority: optional
Architecture: all
Maintainer: rosiwit <dev@rosiwit.local>
Depends: python, python-numpy, python-rospkg
Description: Reflector-pair absolute localization for XZ robots
 Pair-aware reflector localization node for the rosiwit_slam_ros1 package.
 Sticker-pair spacing (0.20/0.29/0.41/0.50 m) is used as the identity code, so
 no combinatorial 2-point registration is performed. Publishes /absolute_pose.
"""


def add_bytes(tf, arcname, data, mode):
    ti = tarfile.TarInfo(arcname)
    ti.size = len(data)
    ti.mode = mode
    ti.mtime = int(time.time())
    ti.uid = ti.gid = 0
    ti.uname = ti.gname = 'root'
    tf.addfile(ti, io.BytesIO(data))


def add_dir(tf, arcname):
    ti = tarfile.TarInfo(arcname)
    ti.type = tarfile.DIRTYPE
    ti.mode = 0o755
    ti.mtime = int(time.time())
    ti.uid = ti.gid = 0
    ti.uname = ti.gname = 'root'
    tf.addfile(ti)


def gz_tar(build):
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w', format=tarfile.GNU_FORMAT) as tf:
        build(tf)
    raw = buf.getvalue()
    out = io.BytesIO()
    with gzip.GzipFile(fileobj=out, mode='wb', mtime=0) as g:
        g.write(raw)
    return out.getvalue()


def ar_member(name, data):
    hdr = '%-16s%-12s%-6s%-6s%-8s%-10s`\n' % (
        name, str(int(time.time())), '0', '0', '100644', str(len(data)))
    pad = b'\n' if len(data) % 2 else b''
    return hdr.encode('ascii') + data + pad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--version', default=os.environ.get('VERSION', '0.1.0'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'artifacts', 'debs'))
    args = ap.parse_args()

    payload = []
    for src_rel, dst_rel, mode in FILES:
        with open(os.path.join(SRC, src_rel), 'rb') as f:
            payload.append((dst_rel, f.read(), mode))

    md5 = ''.join('%s  %s\n' % (hashlib.md5(d).hexdigest(), './' + DEST_REL + '/' + n)
                  for n, d, _ in payload)

    def build_data(tf):
        add_dir(tf, './')
        parts = ['opt', 'opt/ros', 'opt/ros/melodic', 'opt/ros/melodic/share',
                 'opt/ros/melodic/share/rosiwit_slam_ros1']
        for p in parts:
            add_dir(tf, './' + p)
        for sub in ('scripts', 'config', 'launch'):
            add_dir(tf, './' + DEST_REL + '/' + sub)
        for name, data, mode in payload:
            add_bytes(tf, './' + DEST_REL + '/' + name, data, mode)

    def build_control(tf):
        add_bytes(tf, './control', CONTROL.format(pkg=PKG, ver=args.version).encode('ascii'), 0o644)
        add_bytes(tf, './md5sums', md5.encode('ascii'), 0o644)

    deb = b'!<arch>\n'
    deb += ar_member('debian-binary', b'2.0\n')
    deb += ar_member('control.tar.gz', gz_tar(build_control))
    deb += ar_member('data.tar.gz', gz_tar(build_data))

    if not os.path.isdir(args.out):
        os.makedirs(args.out)
    path = os.path.join(args.out, '%s_%s_all.deb' % (PKG, args.version))
    with open(path, 'wb') as f:
        f.write(deb)
    print('built: %s  (%d bytes)' % (path, len(deb)))
    for name, data, mode in payload:
        print('  %04o  %s/%s  (%d bytes)' % (mode, DEST_REL, name, len(data)))


if __name__ == '__main__':
    main()
