#!/usr/bin/env bash
# build_arm64_deb.sh -- build, package and verify the arm64 deb of rosiwit_slam_ros1 on the x86 build
# server, inside the arm64 ROS-melodic image (qemu user emulation).
#
# usage (full build):
#   build_arm64_deb.sh <src.tgz> <deb_version> <build_name> [jobs] [commit]
#     src.tgz      archive holding src/rosiwit_slam, src/rosiwit_common, ros1_ws/src/rosiwit_slam_ros1,
#                  ros1_ws/src/xzrobot_ros_dependency and vendor/fast_gicp (git archive of the repo)
#     deb_version  e.g. 0.1.6+a4fe79f   (line "X.Y.Z+<short hash>", see dist/INSTALL_UNINSTALL_*.md)
#     build_name   container + workspace name, e.g. arm_build14  ->  /tmp/<build_name> (must not exist)
#     jobs         parallel compile jobs in the container (default 16)
#     commit       free text recorded in the control file, e.g. "a4fe79f"
# usage (package again on an already built workspace, e.g. after editing pack.sh / control):
#   build_arm64_deb.sh --repack <build_name> <deb_version> [commit]
#
# exit: 0 = deb built, verified and nodes started; anything else = failure.
# Output in /tmp/<build_name>/out/: rosiwit-slam-ros1_<deb_version>_arm64.deb, SHA256SUMS, deb_files.txt,
#          manifest_<deb_version>.txt
#   logs: /tmp/<build_name>.build.log / .pack.log / .verify.log / .smoke.log
set -euo pipefail

usage() { sed -n '2,21p' "$0"; }
IMG=${IMG:-xzrobot_ros_melodic_compile:arm-0.1.3}      # arm64: Ubuntu 18.04 + melodic + ceres/pcl/opencv/eigen
SOPHUS_SRC=${SOPHUS_SRC:-/tmp/arm_build12/sophus}      # headers only exist in the images / old workspaces, not in the repo
# vendor/fast_gicp replaces ros1_ws/src/fast_gicp since the 2026-12-12 vendor split: the core compiles it
# into librosiwit_slam.so (src/rosiwit_slam/CMakeLists.txt: ROSIWIT_FAST_GICP_DIR = <repo>/vendor/fast_gicp).
SRC_DIRS="src/rosiwit_slam src/rosiwit_common ros1_ws/src/rosiwit_slam_ros1 ros1_ws/src/xzrobot_ros_dependency vendor/fast_gicp"
# launch/reflector_pair.launch belongs to xzrobot-reflector-pair (scripts/deb/reflector_pair/build_deb.sh
# installs the same path) and is therefore not shipped in this deb. The rule lives in the inner scripts
# below (the heredocs are quoted, so a variable defined here would not reach them).
log() { echo "[$(date +%F' '%T)] $*"; }
need_image() { docker image inspect "$IMG" >/dev/null 2>&1 || { echo "docker image missing: $IMG" >&2; exit 2; }; }

# ---------------------------------------------------------------- inner scripts (run inside the image)
write_inner_scripts() {
local W=$1
cat > "$W/pack.sh" <<'PACK_EOF'
#!/bin/bash
# Stage debroot from the catkin devel space and build the deb. Runs inside the build image as root.
# Content = the layout of the 0.1.5 deb (dist/INSTALL_UNINSTALL_0.1.5.md) plus every file the package's
# install() rules gained since then: map_convert, vo_rgbd_node, the Python nodes, config/reflector.yaml,
# planar_vo.py + vo_ground_node.py (2026-12-12).
# Developer helper scripts (share/scripts) are deliberately not shipped, as in 0.1.5.
# Not shipped either: files another package owns (see share below).
set -euo pipefail
VER="$1"; COMMIT="${2:-unknown}"; SRC_SHA="$3"
D=/ws/ros1_ws/devel; DBIN="$D/lib/rosiwit_slam_ros1"; P=/opt/ros/melodic; S=/ws/ros1_ws/src/rosiwit_slam_ros1
R=/ws/debroot; OUT=/ws/out
BIN="$P/lib/rosiwit_slam_ros1"; SHR="$P/share/rosiwit_slam_ros1"      # destinations inside the deb
rm -rf "$R"; mkdir -p "$R/DEBIAN" "$R$P/lib" "$R$BIN" "$R$SHR" "$OUT"
need() { [ -s "$1" ] || { echo "missing build product: $1 (was the workspace built completely?)" >&2; exit 1; }; }
# shared libraries. fast_gicp is compiled into librosiwit_slam.so since the 2026-12-12 vendor split
# (vendor/fast_gicp), so there is no separate libfast_gicp.so any more.
for f in librosiwit_slam.so librosiwit_common.so librosiwit_slam_ros1_lib.so; do
  need "$D/lib/$f"; cp -a "$D/lib/$f" "$R$P/lib/$f"
done
[ ! -e "$D/lib/libfast_gicp.so" ] || { echo "unexpected build product devel/lib/libfast_gicp.so -- fast_gicp is built into librosiwit_slam.so, the packaging rules are stale" >&2; exit 1; }
for f in rosiwit_slam_ros1_node repair_map_grid map_cleanup map_convert bag_stitch_map vo_rgbd_node; do   # native executables
  need "$DBIN/$f"; cp -a "$DBIN/$f" "$R$BIN/$f"
done
# Python executables: the real sources, laid out like an install space (devel only holds relays into the source tree).
# reflector_pairs.py / reflector_observe_node.py have install rules too, but ship in their own deb
# (xzrobot-reflector-pair, scripts/deb/reflector_pair/build_deb.sh).
for f in load_saved_map.py reflector_absolute_node.py reflector_map_config.py planar_vo.py vo_ground_node.py; do install -m 755 "$S/scripts/$f" "$R$BIN/$f"; done
install -m 755 "$S/test/synthetic_publisher.py" "$R$BIN/synthetic_publisher.py"
# share: package.xml (without it xzrobot_start.py dies with ResourceNotFound), launch, config.
# launch/reflector_pair.launch belongs to xzrobot-reflector-pair (it installs the same path): not shipped
# here, otherwise dpkg -i of whichever package comes second fails with "trying to overwrite".
cp -a "$S/package.xml" "$R$SHR/"
mkdir -p "$R$SHR/launch"
for f in "$S"/launch/*; do
  [ "$(basename "$f")" = reflector_pair.launch ] && continue
  cp -a "$f" "$R$SHR/launch/"
done
cp -a "$S/config" "$R$SHR/"
find "$R" -name __pycache__ -type d -prune -exec rm -rf {} +
chmod -R u=rwX,go=rX "$R/opt"
# Depends: every name was checked present on device 14004361 (Ubuntu 18.04 / melodic). libgomp1 is what
# the binaries load (libgomp.so.1); 0.1.5 named libomp1, which the devices do not have.
# libgoogle-glog0v5 (2026-12-20): the core links the system glog when the build image has one (faster-lio
# logging; the arm64 image has libgoogle-glog-dev 0.3.5), so librosiwit_slam.so NEEDs libglog.so.0.
# Checked present on 14003BP6 / AO7 / 4361 / 4861 (libgoogle-glog0v5 0.3.5-1). verify.sh checks the link.
# python-opencv (2026-12-20): vo_ground_node.py imports cv2. Checked present on 14003BP6 / AO7 / 4361 / 4861
# (python-opencv 3.2.0+dfsg-4ubuntu0.1); smoke_node.sh starts the node.
cat > "$R/DEBIAN/control" <<EOF
Package: rosiwit-slam-ros1
Version: $VER
Section: misc
Priority: optional
Architecture: arm64
Maintainer: Rosiwit <dev@rosiwit.com>
Installed-Size: $(du -sk --apparent-size "$R" | cut -f1)
Depends: ros-melodic-roscpp, ros-melodic-rospy, ros-melodic-tf2-ros, ros-melodic-pcl-ros, ros-melodic-cv-bridge, libgomp1, libgoogle-glog0v5, libc6, ros-melodic-xz-3d-slam, ros-melodic-xzrobot-slam, python-numpy, python-yaml, python-opencv
Description: rosiwit_slam ROS1 interface node (arm64, bionic/melodic)
 Installs files only; no maintainer scripts, no system-node changes.
 Use the separate rosiwit_slam_node.sh to replace/restore the vendor node.
 Build $COMMIT ($(date +%F)); source archive sha256 $SRC_SHA.
EOF
out="$OUT/rosiwit-slam-ros1_${VER}_arm64.deb"; rm -f "$out"
dpkg-deb --root-owner-group --build "$R" "$out"
ls -la "$out"
dpkg-deb --field "$out" Package Version Architecture Installed-Size Depends
echo "--- contents (prefix ./opt/ros/melodic/ stripped)"
dpkg-deb --contents "$out" | awk '$1 !~ /^d/ {print $1, $3, $6}' | sed 's#\./opt/ros/melodic/##' | tee "$OUT/deb_files.txt"
(cd "$OUT" && sha256sum "rosiwit-slam-ros1_${VER}_arm64.deb" > SHA256SUMS && cat SHA256SUMS)
PACK_EOF

cat > "$W/verify.sh" <<'VERIFY_EOF'
#!/bin/bash
# Install the deb in a pristine arm64 image and check everything that needs no robot.
# This container is started with only /deb (the built deb) and /src (the package sources) mounted, never the
# build workspace: the binaries carry a build-tree RPATH (/ws/ros1_ws/devel/lib), so with the workspace
# mounted ldd could resolve a library that the deb actually lacks.
# No `set -u`: sourcing the ROS setup.bash below references unset variables.
set -o pipefail
VER="$1"; DEB="/deb/rosiwit-slam-ros1_${VER}_arm64.deb"; fail=0
ok() { echo "  [ OK ] $*"; }; bad() { echo "  [FAIL] $*"; fail=1; }
step() { echo; echo "== $*"; }
LIBS="/opt/ros/melodic/lib/librosiwit_slam.so /opt/ros/melodic/lib/librosiwit_common.so /opt/ros/melodic/lib/librosiwit_slam_ros1_lib.so"
BIN=/opt/ros/melodic/lib/rosiwit_slam_ros1; SHR=/opt/ros/melodic/share/rosiwit_slam_ros1; SRC=/src
# Files this deb must ship under lib/rosiwit_slam_ros1 (6 native + 6 python executables) and must NOT ship:
# launch/reflector_pair.launch belongs to xzrobot-reflector-pair (same path in that deb).
EXP_BIN="rosiwit_slam_ros1_node repair_map_grid map_cleanup map_convert bag_stitch_map vo_rgbd_node load_saved_map.py reflector_absolute_node.py reflector_map_config.py synthetic_publisher.py planar_vo.py vo_ground_node.py"
OWNED_BY_OTHERS="launch/reflector_pair.launch"

step "dpkg -i (dependencies forced: the vendor packages named in Depends are not in this image)"
if dpkg -i --force-depends "$DEB" >/tmp/dpkg_i.log 2>&1; then ok "dpkg -i --force-depends"; else bad "dpkg -i"; cat /tmp/dpkg_i.log; fi
dpkg -s rosiwit-slam-ros1 | grep -E '^(Status|Version|Architecture):'
source /opt/ros/melodic/setup.bash

step "rospack / package.xml / file count"
p=$(rospack find rosiwit_slam_ros1 2>/dev/null || true)
[ "$p" = "$SHR" ] && ok "rospack find -> $p" || bad "rospack find -> '${p:-<not found>}'"
[ -f "$SHR/package.xml" ] && ok "package.xml present" || bad "package.xml missing (xzrobot_start.py would crash)"
for f in $LIBS; do [ -s "$f" ] || bad "not installed: $f"; done
for f in $EXP_BIN; do [ -s "$BIN/$f" ] || bad "not installed: $BIN/$f"; done
n_shr=$(find "$SHR" -type f 2>/dev/null | wc -l); n_bin=$(find "$BIN" -type f 2>/dev/null | wc -l)
# share: package.xml + every file of the source launch/ (minus the ones another package owns) and config/;
# bin: 6 native + 6 python executables
exp_shr=$(( 1 + $(ls "$SRC/launch" | grep -v -x reflector_pair.launch | wc -l) + $(ls "$SRC/config" | wc -l) ))
[ "$n_shr" = "$exp_shr" ] && ok "$n_shr files under share/ (= package.xml + launch/ + config/ of the sources)" || bad "$n_shr files under share/ (expected $exp_shr): $(find "$SHR" -type f 2>/dev/null | tr '\n' ' ')"
for f in $OWNED_BY_OTHERS; do
  [ -e "$SHR/$f" ] && bad "$SHR/$f is shipped, but xzrobot-reflector-pair owns that path (dpkg -i of the second package fails with 'trying to overwrite')" || ok "$f not shipped (owned by xzrobot-reflector-pair)"
done
exp_bin=$(echo $EXP_BIN | wc -w)
[ "$n_bin" = "$exp_bin" ] && ok "$n_bin files under lib/rosiwit_slam_ros1/ (6 native + 6 python executables)" || bad "$n_bin files under lib/rosiwit_slam_ros1/ (expected $exp_bin): $(find "$BIN" -type f 2>/dev/null | tr '\n' ' ')"

step "ELF machine of every native file"
for f in $LIBS "$BIN"/*; do
  case "$f" in *.py|*.golden|*.sh) continue;; esac
  [ -e "$f" ] || continue          # already reported above; readelf/ldd on a missing file would mislead
  m=$(readelf -h "$f" 2>/dev/null | awk '$1=="Machine:"{print $2}')     # readelf indents, so no ^ anchor
  [ "$m" = AArch64 ] && ok "aarch64  ${f#/opt/ros/melodic/}" || bad "machine=$m  ${f#/opt/ros/melodic/}"
done

step "shared library resolution (ldd; deb + image only; the build workspace is not mounted here)"
for f in $LIBS "$BIN"/*; do
  case "$f" in *.py|*.golden|*.sh) continue;; esac
  [ -e "$f" ] || continue
  miss=$(ldd "$f" 2>/dev/null | grep -c 'not found')
  if [ "$miss" = 0 ]; then ok "ldd clean  ${f#/opt/ros/melodic/}"; else bad "ldd: $miss missing in ${f#/opt/ros/melodic/}"; ldd "$f" | grep 'not found'; fi
  odd=$(ldd "$f" 2>/dev/null | awk '{print $3}' | grep -v '^$' | grep -v -E '^(/opt/ros/melodic/|/usr/lib/|/lib/|/usr/local/lib/)' | tr '\n' ' ')
  [ -z "$odd" ] || bad "resolved outside deb/image: $odd"
done
echo "  dynamic section of the libraries (NEEDED count / RPATH):"
for f in $LIBS; do
  [ -e "$f" ] || continue
  r=$(readelf -d "$f" | awk '/\(RPATH\)|\(RUNPATH\)/{gsub(/.*\[/,""); gsub(/\]/,""); printf "%s ", $0}')
  echo "    ${f#/opt/ros/melodic/}: $(readelf -d "$f" | grep -c '(NEEDED)') NEEDED; RPATH/RUNPATH: ${r:-none}"
done
if readelf -d /opt/ros/melodic/lib/librosiwit_slam.so 2>/dev/null | grep -q 'NEEDED.*libfast_gicp\.so'; then bad "librosiwit_slam.so still NEEDs an external libfast_gicp.so (fast_gicp is compiled into the core since the 2026-12-12 vendor split)"; else ok "librosiwit_slam.so needs no external libfast_gicp.so (vendored fast_gicp is compiled in)"; fi

step "external library closure versus the previous deb (0.1.23+374788b5)"
# Every NEEDED soname of the packaged ELF files that this deb does not ship itself. BASE_0123 is the set
# 0.1.23 needed (read off that deb with readelf). A soname that is new here is a new runtime dependency on
# the devices: it has to be on ALLOWED_NEW on purpose, and the package providing it has to be in Depends
# (checked on the devices with dpkg -s before the deb goes out).
rm -f /tmp/needed.txt
for f in $LIBS "$BIN"/*; do
  case "$f" in *.py) continue;; esac
  [ -e "$f" ] || continue
  readelf -d "$f" 2>/dev/null | sed -n 's/.*(NEEDED).*\[\(.*\)\].*/\1/p'
done | sort -u > /tmp/needed.txt
IN_DEB="librosiwit_slam.so librosiwit_common.so librosiwit_slam_ros1_lib.so"
BASE_0123="ld-linux-aarch64.so.1 libboost_system.so.1.65.1 libceres.so.1 libcpp_common.so libc.so.6 libgcc_s.so.1 libgomp.so.1 libm.so.6 libopencv_calib3d.so.3.2 libopencv_core.so.3.2 libopencv_highgui.so.3.2 libopencv_imgcodecs.so.3.2 libopencv_imgproc.so.3.2 libopencv_video.so.3.2 libopencv_ximgproc.so.3.2 libpcl_common.so.1.8 libpcl_features.so.1.8 libpcl_filters.so.1.8 libpcl_io.so.1.8 libpcl_kdtree.so.1.8 libpcl_recognition.so.1.8 libpcl_search.so.1.8 libpcl_segmentation.so.1.8 libpthread.so.0 librosbag_storage.so librosconsole.so libroscpp_serialization.so libroscpp.so libroslib.so librostime.so libstdc++.so.6 libtf2_ros.so libtf2.so libyaml-cpp.so.0.5"
ALLOWED_NEW="libglog.so.0"      # 2026-12-20: the core links the system glog (faster-lio logging); Depends: libgoogle-glog0v5
new_list=""
for s in $(cat /tmp/needed.txt); do
  case " $IN_DEB " in *" $s "*) continue;; esac
  case " $BASE_0123 " in *" $s "*) continue;; esac
  case " $ALLOWED_NEW " in *" $s "*) new_list="$new_list $s";; *) bad "unexpected external soname (0.1.23 did not need it): $s";; esac
done
[ -n "$new_list" ] && echo "  external sonames new versus 0.1.23:$new_list" || echo "  no external soname is new versus 0.1.23"
# Depends as ",name,name,": dpkg-deb prints the names separated by ", " and may wrap the field; an entry may
# carry "(>= version)" or alternatives "a | b". Keep the first name of every entry, whitespace removed.
# (2026-12-20: the first version matched the raw field with ",<pkg>," and so missed every name because of
# the space after the comma -- a false [FAIL] for a Depends that was complete.)
DEPS=",$(dpkg-deb -f "$DEB" Depends | tr '\n' ' ' | tr ',' '\n' | sed -E 's/\([^)]*\)//g; s/\|.*//; s/[[:space:]]+//g' | grep -v '^$' | tr '\n' ',')"
echo "  Depends:$DEPS"
for s in $new_list; do
  # file providing the soname in this image (ldconfig cache first, else ldd of a packaged ELF file)
  # -> owning package -> package name (before the first ":", i.e. without the :arm64 suffix)
  file=$(ldconfig -p 2>/dev/null | awk -v s="$s" '$1==s{print $NF; exit}')
  if [ -z "$file" ]; then
    for f in $LIBS "$BIN"/*; do
      case "$f" in *.py) continue;; esac
      file=$(ldd "$f" 2>/dev/null | awk -v s="$s" '$1==s{print $3; exit}'); [ -n "$file" ] && break
    done
  fi
  pkg=""; [ -n "$file" ] && pkg=$(dpkg -S "$(readlink -f "$file")" 2>/dev/null | cut -d: -f1)
  case "$DEPS" in *",$pkg,"*) ok "new soname $s is covered: Depends names $pkg";; *) bad "new soname $s comes from '${pkg:-<unknown>}' (file '${file:-not resolved in this image}'), which Depends does not name (add it after dpkg -s on the devices)";; esac
done
case "$new_list" in *libglog.so.0*) ;; *) echo "  note: this build does not need libglog.so.0; Depends lists libgoogle-glog0v5 anyway (present on the devices)";; esac

step "Python 2 nodes compile"
pyfiles=$(ls "$BIN"/*.py 2>/dev/null || true)
if [ -z "$pyfiles" ]; then
  bad "no Python nodes under $BIN"
else
  for f in $pyfiles; do head -n 1 "$f"; done
  if python -m py_compile $pyfiles; then ok "py_compile ($(python -V 2>&1))"; else bad "py_compile"; fi
fi
find "$BIN" -name '*.pyc' -delete 2>/dev/null; find "$BIN" -name __pycache__ -type d -prune -exec rm -rf {} + 2>/dev/null   # py_compile leftovers

step "packaged data files are byte-identical to the sources; no CRLF"
if (cd "$SRC" && { ls launch/* | grep -v '/reflector_pair.launch$' | xargs md5sum; md5sum package.xml config/*; }) | (cd "$SHR" && md5sum -c --quiet); then ok "package.xml, launch/* (minus reflector_pair.launch), config/* identical to the build sources"; else bad "packaged data files differ from the sources"; fi
n=$(grep -rlIU $'\r' "$SHR" "$BIN" 2>/dev/null | wc -l)
[ "$n" = 0 ] && ok "0 files contain CR" || bad "$n files contain CR: $(grep -rlIU $'\r' "$SHR" "$BIN" 2>/dev/null | tr '\n' ' ')"

step "installed file tree"
(cd /opt/ros/melodic && find lib/rosiwit_slam_ros1 share/rosiwit_slam_ros1 -type f | sort && ls -la lib/librosiwit*.so)
echo; echo "VERIFY_RESULT fail=$fail"
exit $fail
VERIFY_EOF

cat > "$W/smoke_node.sh" <<'SMOKE_EOF'
#!/bin/bash
# Install the deb in this pristine arm64 container and make sure the packaged nodes start and register
# with a ROS master (no robot, no sensors: they only have to come up).
# usage (inside the build image, started with only the deb mounted at /deb): bash /smoke_node.sh <deb_version>
# No `set -u`: sourcing the ROS setup.bash below references unset variables.
set -o pipefail
VER="$1"; DEB="/deb/rosiwit-slam-ros1_${VER}_arm64.deb"; fail=0
ok() { echo "  [ OK ] $*"; }; bad() { echo "  [FAIL] $*"; fail=1; }
dpkg -i --force-depends "$DEB" >/dev/null 2>&1 || { bad "dpkg -i"; exit 1; }
source /opt/ros/melodic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311

roscore > /tmp/roscore.log 2>&1 &
RC=$!
for i in $(seq 1 40); do sleep 2; rosnode list >/dev/null 2>&1 && break; done
if rosnode list >/dev/null 2>&1; then ok "roscore up"; else bad "roscore did not come up"; tail -n 5 /tmp/roscore.log; fi

roslaunch rosiwit_slam_ros1 legacy_dev.launch > /tmp/node.log 2>&1 &
NL=$!
up=0
for i in $(seq 1 60); do
  sleep 3
  if rosnode list 2>/dev/null | grep -q '^/rosiwit_slam$'; then up=1; break; fi
done
# Node name: legacy_dev.launch (like xz_3d_slam.launch) calls the node "rosiwit_slam" since 2026-12-11;
# before that it was "xz_3d_slam".
if [ "$up" = 1 ]; then
  ok "rosiwit_slam_ros1_node registered as /rosiwit_slam"
elif rosnode list 2>/dev/null | grep -q '^/xz_3d_slam$'; then
  bad "rosiwit_slam_ros1_node registered under the old name /xz_3d_slam (legacy_dev.launch in the deb is stale)"
else
  bad "rosiwit_slam_ros1_node did not register with the master"
fi
sleep 5
rosnode list 2>/dev/null | sed 's/^/    node: /'
if grep -aqE "terminate|Segmentation|what\(\): |symbol lookup error|cannot open shared object" /tmp/node.log; then
  bad "node log has crash / dynamic-loader errors"
  grep -aE "terminate|Segmentation|what\(\): |symbol lookup error|cannot open shared object" /tmp/node.log | head -n 5 | sed 's/^/    /'
else
  ok "node log free of crash / dynamic-loader errors"
fi
grep -a '\[slam_algo\] config:' /tmp/node.log | tail -n 1 | cut -c1-170 | sed 's/^/    /'

# The reflector node is started the way it is shipped (reflector.launch loads config/reflector.yaml): started
# with rosrun and no parameters it dies in rospy.get_param('~') before any of its defaults apply.
roslaunch rosiwit_slam_ros1 reflector.launch > /tmp/refl.log 2>&1 &
RL=$!
rup=0
for i in $(seq 1 20); do sleep 3; rosnode list 2>/dev/null | grep -q '^/reflector_absolute$' && { rup=1; break; }; done
if [ "$rup" = 1 ]; then ok "reflector_absolute_node.py registered as /reflector_absolute (via reflector.launch)"; else bad "reflector_absolute_node.py did not register"; tail -n 5 /tmp/refl.log | sed 's/^/    /'; fi
grep -a '\[reflector\] mode=' /tmp/refl.log | tail -n 1 | cut -c1-170 | sed 's/^/    /'

# vo_ground_node.py is shipped since the sources of 2026-12-12 (vo_ground.launch; it imports planar_vo.py from
# this deb and cv2 from python-opencv): started the way it is shipped, it has to register without a camera.
roslaunch rosiwit_slam_ros1 vo_ground.launch > /tmp/vo.log 2>&1 &
VL=$!
vup=0
for i in $(seq 1 20); do sleep 3; rosnode list 2>/dev/null | grep -q '^/vo_ground$' && { vup=1; break; }; done
if [ "$vup" = 1 ]; then ok "vo_ground_node.py registered as /vo_ground (via vo_ground.launch)"; else bad "vo_ground_node.py did not register"; tail -n 5 /tmp/vo.log | sed 's/^/    /'; fi

kill $NL $RL $VL 2>/dev/null; sleep 2; rosnode kill -a >/dev/null 2>&1; kill $RC 2>/dev/null
echo "SMOKE_RESULT fail=$fail"
exit $fail
SMOKE_EOF
chmod 755 "$W/pack.sh" "$W/verify.sh" "$W/smoke_node.sh"
}

check_products() {
local W=$1 D=$1/ros1_ws/devel
for f in lib/librosiwit_slam.so lib/librosiwit_common.so lib/librosiwit_slam_ros1_lib.so \
         lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node lib/rosiwit_slam_ros1/repair_map_grid \
         lib/rosiwit_slam_ros1/map_cleanup lib/rosiwit_slam_ros1/map_convert lib/rosiwit_slam_ros1/bag_stitch_map \
         lib/rosiwit_slam_ros1/vo_rgbd_node; do
  [ -s "$D/$f" ] || { echo "missing build product: devel/$f (was the workspace built completely?)" >&2; return 1; }
done
log "build products present"
}

package_verify_smoke() {
local W=$1 NAME=$2 VER=$3 COMMIT=$4 SRC_SHA=$5
log "packaging"
docker run --rm --platform linux/arm64 -v "$W:/ws" -w /ws "$IMG" bash /ws/pack.sh "$VER" "$COMMIT" "$SRC_SHA" 2>&1 | tee "$W.pack.log"
# The verify / smoke containers get the deb and (for verify) the package sources only -- never the build
# workspace: its devel/lib is the binaries' build-tree RPATH and would hide a library missing from the deb.
log "verifying in a pristine container"
docker run --rm --platform linux/arm64 -v "$W/out:/deb:ro" -v "$W/ros1_ws/src/rosiwit_slam_ros1:/src:ro" \
  -v "$W/verify.sh:/verify.sh:ro" "$IMG" bash /verify.sh "$VER" 2>&1 | tee "$W.verify.log"
log "smoke test: starting the packaged nodes in a pristine container (slow under qemu, 2-6 min)"
docker run --rm --platform linux/arm64 -v "$W/out:/deb:ro" -v "$W/smoke_node.sh:/smoke_node.sh:ro" \
  "$IMG" bash /smoke_node.sh "$VER" 2>&1 | tee "$W.smoke.log"
}

write_manifest() {
local W=$1 NAME=$2 VER=$3 COMMIT=$4 SRC_SHA=$5 SRC_NAME=$6
cd "$W/out"
{
  echo "package: rosiwit-slam-ros1"
  echo "version: $VER"
  echo "commit: ${COMMIT:-unknown}"
  echo "source_archive: $SRC_NAME"
  echo "source_sha256: $SRC_SHA"
  echo "image: $IMG ($(docker image inspect -f '{{.Id}}' "$IMG" | cut -c8-19))"
  echo "build_name: $NAME"
  echo "build_log: $W.build.log"
  echo "deb: rosiwit-slam-ros1_${VER}_arm64.deb"
  echo "deb_size: $(stat -c %s "rosiwit-slam-ros1_${VER}_arm64.deb")"
  echo "deb_md5: $(md5sum "rosiwit-slam-ros1_${VER}_arm64.deb" | cut -c1-32)"
  echo "deb_sha256: $(sha256sum "rosiwit-slam-ros1_${VER}_arm64.deb" | cut -c1-64)"
  echo "files: $(wc -l < deb_files.txt)"
  echo "built: $(date -Iseconds)"
} > "manifest_${VER}.txt"
log "DONE"
cat "manifest_${VER}.txt"
}

# ================================================================ mode: --repack
if [ "${1:-}" = "--repack" ]; then
  [ $# -ge 3 ] || { usage; exit 2; }
  NAME=$2; VER=$3; COMMIT="${4:-}"; W=/tmp/$NAME
  need_image
  [ -d "$W/ros1_ws/devel" ] || { echo "no built workspace at $W (run the full build first)" >&2; exit 2; }
  echo $$ > "/tmp/$NAME.pid"; trap 'rm -f /tmp/$NAME.pid' EXIT     # the workstation polls this instead of pgrep
  SRC_NAME=unknown; SRC_SHA=unknown
  for m in "$W"/out/manifest_*.txt; do
    [ -f "$m" ] || continue
    SRC_NAME=$(sed -n 's/^source_archive: //p' "$m" | tail -n 1); SRC_SHA=$(sed -n 's/^source_sha256: //p' "$m" | tail -n 1)
  done
  if [ -n "$COMMIT" ] && [ -f "/tmp/build_src_${COMMIT}.tgz" ]; then
    SRC_NAME="build_src_${COMMIT}.tgz"; SRC_SHA=$(sha256sum "/tmp/build_src_${COMMIT}.tgz" | cut -c1-64)
  fi
  mkdir -p "$W/out"
  write_inner_scripts "$W"
  check_products "$W"
  package_verify_smoke "$W" "$NAME" "$VER" "$COMMIT" "$SRC_SHA"
  write_manifest "$W" "$NAME" "$VER" "$COMMIT" "$SRC_SHA" "$SRC_NAME"
  exit 0
fi

# ================================================================ mode: full build
[ $# -ge 3 ] || { usage; exit 2; }
SRC_TGZ=$(readlink -f "$1"); VER="$2"; NAME="$3"; JOBS="${4:-16}"; COMMIT="${5:-}"
W=/tmp/$NAME

# ---- pre-flight
[ -f "$SRC_TGZ" ] || { echo "source archive not found: $SRC_TGZ" >&2; exit 2; }
need_image
grep -q enabled /proc/sys/fs/binfmt_misc/qemu-aarch64 2>/dev/null || { echo "qemu-aarch64 binfmt is not enabled (apt-get install qemu-user-static)" >&2; exit 2; }
avail=$(df --output=avail -m /tmp | tail -n 1 | tr -d ' ')
[ "$avail" -ge 2048 ] || { echo "less than 2 GB free in /tmp (${avail} MB)" >&2; exit 2; }
[ ! -e "$W" ] || { echo "workspace already exists: $W -- pick another build name" >&2; exit 2; }
if docker container inspect "$NAME" >/dev/null 2>&1; then
  st=$(docker container inspect -f '{{.State.Status}}' "$NAME")
  case "$st" in exited|created) docker rm "$NAME" >/dev/null ;; *) echo "container $NAME is $st" >&2; exit 2 ;; esac
fi
if [ ! -f "$SOPHUS_SRC/common.hpp" ] || [ ! -f "$SOPHUS_SRC/se3.hpp" ]; then    # this Sophus has no umbrella sophus.hpp
  log "Sophus headers not at $SOPHUS_SRC: extracting them from xzrobot_ros_compile:1.0.3-ceres"
  rm -rf /tmp/sophus_from_image && mkdir -p /tmp/sophus_from_image
  docker run --rm xzrobot_ros_compile:1.0.3-ceres tar -C /usr/local/include -czf - sophus | tar xzf - -C /tmp/sophus_from_image
  SOPHUS_SRC=/tmp/sophus_from_image/sophus
fi
SRC_SHA=$(sha256sum "$SRC_TGZ" | cut -c1-64)

# ---- workspace
# The workstation polls this pid file instead of pgrep (pgrep -f on a pattern built from the version
# string breaks on the "+" and matches the polling shell itself). Written only after the pre-flight, so a
# refused start cannot delete the pid file of a run that owns the name.
echo $$ > "/tmp/$NAME.pid"; trap 'rm -f /tmp/$NAME.pid' EXIT
mkdir -p "$W/out"
tar xzf "$SRC_TGZ" -C "$W"
for d in $SRC_DIRS; do
  [ -d "$W/$d" ] || { echo "source archive lacks $d" >&2; exit 2; }
done
# Fail now (not after 30+ minutes of qemu compiling) when the package no longer has a file pack.sh ships.
for f in scripts/load_saved_map.py scripts/reflector_absolute_node.py scripts/reflector_map_config.py \
         scripts/planar_vo.py scripts/vo_ground_node.py test/synthetic_publisher.py package.xml; do
  [ -s "$W/ros1_ws/src/rosiwit_slam_ros1/$f" ] || { echo "rosiwit_slam_ros1/$f is missing at this commit -- pack.sh / verify.sh lists are stale" >&2; exit 2; }
done
cp -r "$SOPHUS_SRC" "$W/sophus"
write_inner_scripts "$W"
log "workspace $W ready (source $(basename "$SRC_TGZ"), sha256 $SRC_SHA)"

# ---- build (arm64 container, detached)
log "starting container $NAME from $IMG with -j$JOBS"
docker run -d --platform linux/arm64 --name "$NAME" -v "$W:/ws" -w /ws "$IMG" bash -lc "
cp -r /ws/sophus /usr/local/include/ && source /opt/ros/melodic/setup.bash &&
echo BUILD_START \$(date +%F_%T) &&
cd /ws/ros1_ws && catkin_make -j$JOBS -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_DISABLE_FIND_PACKAGE_GTSAM=ON &&
echo BUILD_END \$(date +%F_%T)" >/dev/null
t0=$(date +%s); last=$t0; now=$t0
while [ "$(docker inspect -f '{{.State.Running}}' "$NAME")" = "true" ]; do
  sleep 20; now=$(date +%s)
  if [ $((now - last)) -ge 300 ]; then
    last=$now
    log "building ... $(( (now - t0) / 60 )) min; $(docker logs --tail 600 "$NAME" 2>&1 | grep -E 'Built target|\[ *[0-9]+%\]' | tail -n 1 | cut -c1-110)"
  fi
  if [ $((now - t0)) -ge 14400 ]; then echo "build timed out after 4 h" >&2; docker stop "$NAME" >/dev/null; exit 1; fi
done
docker logs "$NAME" > "$W.build.log" 2>&1
rc=$(docker inspect -f '{{.State.ExitCode}}' "$NAME")
log "container exited rc=$rc after $(( (now - t0) / 60 )) min; build log $W.build.log ($(wc -l < "$W.build.log") lines)"
grep -E 'BUILD_START|BUILD_END' "$W.build.log" || true
if [ "$rc" != 0 ]; then
  echo "BUILD FAILED -- last 80 log lines:" >&2; tail -n 80 "$W.build.log" >&2; exit 1
fi
check_products "$W"
if grep -q 'fast_gicp\.cpp\.o' "$W.build.log"; then log "core built with the vendored fast_gicp (compiled into librosiwit_slam.so)"; else echo "WARNING: the build log does not show vendor/fast_gicp/src/fast_gicp.cpp.o being built" >&2; fi
grep -m1 -E 'faster_lio: (using system glog|system glog not found)' "$W.build.log" || echo "WARNING: no 'faster_lio: ... glog' decision line in the build log" >&2
package_verify_smoke "$W" "$NAME" "$VER" "$COMMIT" "$SRC_SHA"
write_manifest "$W" "$NAME" "$VER" "$COMMIT" "$SRC_SHA" "$(basename "$SRC_TGZ")"
