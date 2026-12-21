#!/bin/bash
# 打包反光贴板对定位插件为 .deb
#
#   VERSION=0.1.0 bash scripts/deb/reflector_pair/build_deb.sh
#
# 输出: artifacts/debs/xzrobot-reflector-pair_<ver>_all.deb
# 纯 Python + yaml, 所以 Architecture: all, amd64/arm64 都能装。
set -e

VERSION="${VERSION:-0.1.0}"
PKG="xzrobot-reflector-pair"
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
SRC="$ROOT/ros1_ws/src/rosiwit_slam_ros1"
OUT="${OUT:-$ROOT/artifacts/debs}"
DEST_REL="opt/ros/melodic/share/rosiwit_slam_ros1"

STAGE="$(mktemp -d)"
trap 'rm -rf "$STAGE"' EXIT
DEST="$STAGE/$DEST_REL"
mkdir -p "$DEST/scripts" "$DEST/config" "$DEST/launch" "$STAGE/DEBIAN"

install -m 644 "$SRC/scripts/reflector_pairs.py"        "$DEST/scripts/"
install -m 755 "$SRC/scripts/reflector_observe_node.py" "$DEST/scripts/"
# 现场配置以 reflector_pair.yaml 的名字安装 (与 reflector.yaml 的约定一致)
install -m 644 "$SRC/config/reflector_pair_14004361.yaml" "$DEST/config/reflector_pair.yaml"
install -m 644 "$SRC/launch/reflector_pair.launch"      "$DEST/launch/"

cat > "$STAGE/DEBIAN/control" <<EOF
Package: $PKG
Version: $VERSION
Section: misc
Priority: optional
Architecture: all
Maintainer: rosiwit <dev@rosiwit.local>
Depends: python, python-numpy, python-rospkg
Description: Reflector-pair absolute localization for XZ robots
 Pair-aware reflector localization node for the rosiwit_slam_ros1 package.
 Sticker-pair spacing (0.20/0.29/0.41/0.50 m) is used as the identity code, so
 no combinatorial 2-point registration is performed. Publishes /absolute_pose.
EOF

mkdir -p "$OUT"
DEB="$OUT/${PKG}_${VERSION}_all.deb"
dpkg-deb --build --root-owner-group "$STAGE" "$DEB" >/dev/null
echo "built: $DEB"
dpkg-deb -c "$DEB" | sed 's/^/  /'
