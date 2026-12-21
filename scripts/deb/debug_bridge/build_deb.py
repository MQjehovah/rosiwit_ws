# -*- coding: utf-8 -*-
"""不依赖 dpkg-deb 打 .deb (Windows / 无 dpkg 环境用)。

打的是 debug_bridge 的 .deb:
  /home/xzrobot/debug_bridge/debug_bridge.py
  /etc/systemd/system/debug-bridge.service
  /etc/systemd/system/debug-bridge.service.d/zlib.conf
  /usr/share/doc/xzrobot-debug-bridge/README.md
  postinst / prerm / postrm

用法: python scripts/deb/debug_bridge/build_deb.py [--version 0.1.0] [--out artifacts/debs]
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
SRC = os.path.join(ROOT, 'debug_bridge')

PKG = 'xzrobot-debug-bridge'

# (源文件相对 debug_bridge/, 安装后绝对路径(不带前导 /), 权限, 是否 conffile)
FILES = [
    ('debug_bridge.py', 'home/xzrobot/debug_bridge/debug_bridge.py', 0o755, False),
    ('debug-bridge.service', 'etc/systemd/system/debug-bridge.service', 0o644, True),
    ('debug-bridge.service.d/zlib.conf',
     'etc/systemd/system/debug-bridge.service.d/zlib.conf', 0o644, True),
    ('README.md', 'usr/share/doc/xzrobot-debug-bridge/README.md', 0o644, False),
]

POSTINST = """#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl daemon-reload || true
    systemctl enable debug-bridge >/dev/null 2>&1 || true
    systemctl restart debug-bridge || true
fi
"""

PRERM = """#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl stop debug-bridge || true
fi
"""

POSTRM = """#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl daemon-reload || true
    systemctl disable debug-bridge >/dev/null 2>&1 || true
fi
"""

CONTROL = """Package: {pkg}
Version: {ver}
Section: misc
Priority: optional
Architecture: all
Maintainer: rosiwit <dev@rosiwit.local>
Depends: python, python-tornado, python-numpy, python-opencv, python-rospkg, ros-melodic-rosbridge-library, ros-melodic-rosgraph-msgs, ros-melodic-tf2-msgs, ros-melodic-sensor-msgs, ros-melodic-nav-msgs, ros-melodic-geometry-msgs
Description: WebSocket + protobuf topic bridge for debug_hmi
 Bridges ROS topics to the debug_hmi browser front-end: cluster/quantize/zlib
 point clouds, grids, scans, images and paths over a single WebSocket
 (protocol v9). Installs /home/xzrobot/debug_bridge/debug_bridge.py and a
 debug-bridge.service systemd unit (port 9100).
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
    out = io.BytesIO()
    with gzip.GzipFile(fileobj=out, mode='wb', mtime=0) as g:
        g.write(buf.getvalue())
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
    for src_rel, dst_rel, mode, is_conf in FILES:
        with open(os.path.join(SRC, src_rel), 'rb') as f:
            payload.append((dst_rel, f.read(), mode, is_conf))

    conffiles = ''.join('/%s\n' % n for n, _, _, c in payload if c)
    md5 = ''.join('%s  ./%s\n' % (hashlib.md5(d).hexdigest(), n)
                  for n, d, _, c in payload if not c)

    def build_data(tf):
        add_dir(tf, './')
        dirs = set()
        for dst_rel, _, _, _ in payload:
            parts = dst_rel.split('/')[:-1]
            for k in range(1, len(parts) + 1):
                dirs.add('/'.join(parts[:k]))
        for d in sorted(dirs):
            add_dir(tf, './' + d)
        for dst_rel, data, mode, _ in payload:
            add_bytes(tf, './' + dst_rel, data, mode)

    def build_control(tf):
        add_bytes(tf, './control',
                  CONTROL.format(pkg=PKG, ver=args.version).encode('ascii'), 0o644)
        add_bytes(tf, './md5sums', md5.encode('ascii'), 0o644)
        add_bytes(tf, './conffiles', conffiles.encode('ascii'), 0o644)
        add_bytes(tf, './postinst', POSTINST.encode('ascii'), 0o755)
        add_bytes(tf, './prerm', PRERM.encode('ascii'), 0o755)
        add_bytes(tf, './postrm', POSTRM.encode('ascii'), 0o755)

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
    for n, d, mode, c in payload:
        print('  %04o  /%s  (%d bytes)%s' % (mode, n, len(d), '  [conffile]' if c else ''))


if __name__ == '__main__':
    main()
