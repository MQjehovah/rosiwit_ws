#!/usr/bin/env bash
# export_build_src.sh -- export the build inputs of rosiwit_slam_ros1 from a git commit of the repo.
#
# usage: export_build_src.sh [commit] [output_dir]      (default commit HEAD; REPO overrides the repo path)
# Prints: the archive path, the commit, its sha256 and the file count. The archive is a plain
# `git archive` of five paths, so it holds the committed blobs only: LF line endings, no untracked
# files, no build products. vendor/fast_gicp is compiled into librosiwit_slam.so (since the
# 2026-12-12 vendor split it is no longer a catkin package under ros1_ws/src); xzrobot_ros_dependency
# is built too because the image does not ship it.
# Every path must exist at the commit: the paths are listed on the command line, so git archive
# itself fails on a path that was moved or renamed (the 2026-12-20 layout is the second one).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=${REPO:-$(cd "$HERE/../.." && pwd)}       # the repository this script lives in (works from any checkout path)
COMMIT="${1:-HEAD}"
OUT_DIR="${2:-/tmp/rosiwit_deb_build}"
mkdir -p "$OUT_DIR"
cd "$REPO"
SHA=$(git rev-parse --verify "${COMMIT}^{commit}")
SHORT=$(git rev-parse --short "$SHA")
TGZ="$OUT_DIR/build_src_${SHORT}.tgz"
# core.autocrlf=false: take the blobs as stored (the repo is LF, see .gitattributes), whatever the
# Windows checkout setting is.
git -c core.autocrlf=false archive --format=tar.gz -o "$TGZ" "$SHA" \
  src/rosiwit_slam src/rosiwit_common \
  ros1_ws/src/rosiwit_slam_ros1 ros1_ws/src/xzrobot_ros_dependency vendor/fast_gicp
cr=$(tar xzOf "$TGZ" | tr -cd '\r' | wc -c)
files=$(tar tzf "$TGZ" | grep -vc '/$')
{
  echo "archive: $TGZ"
  echo "commit: $SHA"
  echo "subject: $(git log -1 --format=%s "$SHA" | cut -c1-120)"
  echo "files: $files"
  echo "cr_bytes: $cr"
  echo "sha256: $(sha256sum "$TGZ" | cut -c1-64)"
  echo "md5: $(md5sum "$TGZ" | cut -c1-32)"
} | tee "$OUT_DIR/build_src_${SHORT}.manifest"
if [ "$cr" != 0 ]; then echo "ERROR: archive contains CR bytes" >&2; exit 1; fi
