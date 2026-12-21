#!/bin/bash
# 打包 debug_bridge 为 .deb (Linux 上用 dpkg-deb; Windows 可用 build_deb.py)
#
#   VERSION=0.1.0 bash scripts/deb/debug_bridge/build_deb.sh
#
# 输出: artifacts/debs/xzrobot-debug-bridge_<ver>_all.deb
# 纯 Python (依赖 ROS/系统 python 包, 都写在 Depends 里), Architecture: all。
set -e

VERSION="${VERSION:-0.1.0}"
PKG="xzrobot-debug-bridge"
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
SRC="$ROOT/debug_bridge"
OUT="${OUT:-$ROOT/artifacts/debs}"

STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT

install -d "$STAGE/DEBIAN" \
  "$STAGE/home/xzrobot/debug_bridge" \
  "$STAGE/etc/systemd/system/debug-bridge.service.d" \
  "$STAGE/usr/share/doc/xzrobot-debug-bridge"

install -m 755 "$SRC/debug_bridge.py"                       "$STAGE/home/xzrobot/debug_bridge/debug_bridge.py"
install -m 644 "$SRC/debug-bridge.service"                  "$STAGE/etc/systemd/system/debug-bridge.service"
install -m 644 "$SRC/debug-bridge.service.d/zlib.conf"      "$STAGE/etc/systemd/system/debug-bridge.service.d/zlib.conf"
install -m 644 "$SRC/README.md"                             "$STAGE/usr/share/doc/xzrobot-debug-bridge/README.md"

cat > "$STAGE/DEBIAN/control" <<EOF
Package: $PKG
Version: $VERSION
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
EOF

cat > "$STAGE/DEBIAN/conffiles" <<'EOF'
/etc/systemd/system/debug-bridge.service
/etc/systemd/system/debug-bridge.service.d/zlib.conf
EOF

cat > "$STAGE/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl daemon-reload || true
    systemctl enable debug-bridge >/dev/null 2>&1 || true
    systemctl restart debug-bridge || true
fi
EOF
cat > "$STAGE/DEBIAN/prerm" <<'EOF'
#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl stop debug-bridge || true
fi
EOF
cat > "$STAGE/DEBIAN/postrm" <<'EOF'
#!/bin/sh
set -e
if [ -d /run/systemd/system ]; then
    systemctl daemon-reload || true
    systemctl disable debug-bridge >/dev/null 2>&1 || true
fi
EOF
chmod 755 "$STAGE/DEBIAN/postinst" "$STAGE/DEBIAN/prerm" "$STAGE/DEBIAN/postrm"

( cd "$STAGE" && find . -path ./DEBIAN -prune -o -type f -print0 | \
    xargs -0 md5sum | sed 's#  \./#  ./#' > DEBIAN/md5sums )

install -d "$OUT"
DEB="$OUT/${PKG}_${VERSION}_all.deb"
dpkg-deb --build --root-owner-group "$STAGE" "$DEB" >/dev/null
echo "built: $DEB"
dpkg-deb -c "$DEB" | sed 's/^/  /'
