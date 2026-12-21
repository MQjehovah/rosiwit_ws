#!/usr/bin/env bash
# build_deb.sh -- from the workstation or a CI runner: export the sources, build + verify the arm64 deb on the
# build server (docker + qemu), fetch the deb and its manifest back, and check what arrived.
#
# usage: build_deb.sh <deb_version> [commit] [build_name] [jobs] [dest_dir]
#        build_deb.sh --resume <deb_version> <build_name> <commit_short> [dest_dir]
#        build_deb.sh --repack <deb_version> <build_name> <commit_short> [dest_dir]
#   deb_version  e.g. 0.1.6+a4fe79f  -- line "X.Y.Z+<short hash>": bump Z when the commit has functional
#                changes over the last deb's commit, keep X.Y.Z for a packaging-only rebuild
#   commit       git commit to build (default HEAD)
#   build_name   server workspace + container name (default arm_build_<MMDD_HHMM>); /tmp/<build_name>
#                must not exist on the server (use a unique one per CI run)
#   jobs         compile jobs inside the container (default 16; the 40-core server needs 30 min for it)
#   dest_dir     local directory that holds the debs (default <repo>/dist);
#                manifest, checksums and logs land in <dest_dir>/deb_meta/<deb_version>/
#   --resume     this script was killed after step 3 (ssh dropped, terminal closed, the caller's timeout):
#                the build keeps running on the server (it is started detached with nohup setsid), so skip
#                steps 1-3 and only do 4-6. <build_name> is what step 3 printed ("workspace /tmp/<...>"),
#                <commit_short> what step 1 printed ("export sources (<...>)").
#   --repack     only the packaging changed (control, file lists, verify / smoke scripts): push the current
#                build_arm64_deb.sh and let the server package, verify and smoke again on the already built
#                workspace /tmp/<build_name> (no compile, 5-10 min), then fetch. Same arguments as --resume.
#                Follows /tmp/<build_name>.repack.out, so a "] DONE" of an earlier run on the same workspace
#                cannot be taken for this one's.
# Env: SERVER  ssh target of the build server (default: ssh alias "rosiwit-build" = xzrobot@192.168.31.34);
#      REPO    repository to export from (default: the repository this script lives in).
# Needs ssh key access to the build server (BatchMode, no password prompt); see setup_server_access.py.
# The header above (lines 2-27) is printed as usage when the arguments are missing.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ $# -ge 1 ] || { sed -n '2,27p' "$0"; exit 2; }
SERVER=${SERVER:-rosiwit-build}
WORK=/tmp/rosiwit_deb_build
SSH="ssh -o BatchMode=yes -o ServerAliveInterval=30 -o ConnectTimeout=15 $SERVER"
OUTF=      # server-side log that step 4 follows: /tmp/<build_name>.out, or .repack.out for --repack
if [ "$1" = "--resume" ]; then
  [ $# -ge 4 ] || { sed -n '2,27p' "$0"; exit 2; }
  VER="$2"; NAME="$3"; SHORT="$4"; DEST="${5:-${REPO:-$ROOT}/dist}"
  # Follow the log of the latest run on that workspace: the one that compiled, or the last --repack. (Fixed
  # 2026-12-20: --resume looked at the compile run's .out only, so after a --repack it never saw the DONE.)
  OUTF=$($SSH "ls -t /tmp/$NAME.out /tmp/$NAME.repack.out 2>/dev/null | head -n 1")
  [ -n "$OUTF" ] || { echo "no /tmp/$NAME.out or /tmp/$NAME.repack.out on $SERVER: is '$NAME' a build of this chain?" >&2; exit 1; }
  echo "== resume: $VER was started before as /tmp/$NAME on $SERVER; following $OUTF; steps 1-3 skipped"
elif [ "$1" = "--repack" ]; then
  [ $# -ge 4 ] || { sed -n '2,27p' "$0"; exit 2; }
  VER="$2"; NAME="$3"; SHORT="$4"; DEST="${5:-${REPO:-$ROOT}/dist}"; OUTF=/tmp/$NAME.repack.out
  echo "== 1/6 repack $VER on the built workspace /tmp/$NAME of $SERVER (no compile): push the current packaging script"
  $SSH 'mkdir -p ~/rosiwit_tools'
  scp -q "$HERE/build_arm64_deb.sh" "$SERVER:rosiwit_tools/build_arm64_deb.sh"
  $SSH 'chmod 755 ~/rosiwit_tools/build_arm64_deb.sh; bash -n ~/rosiwit_tools/build_arm64_deb.sh' || { echo "server-side script failed its syntax check" >&2; exit 1; }
  # The server side needs the built workspace and -- for the source sha256 in the manifest -- the source archive.
  $SSH "test -d /tmp/$NAME/ros1_ws/devel && test -f /tmp/$NAME/verify.sh && test -s /tmp/build_src_$SHORT.tgz" || { echo "/tmp/$NAME is not a built workspace of this chain, or /tmp/build_src_$SHORT.tgz is gone, on $SERVER" >&2; exit 1; }
  # Same form as the start of step 3: the redirections belong to the background command itself, and the
  # background command stands on its own line.
  $SSH "nohup setsid ~/rosiwit_tools/build_arm64_deb.sh --repack $NAME '$VER' $SHORT > $OUTF 2>&1 < /dev/null &
  echo started"
  echo "== 2/6 started (detached); server log $OUTF"
else
VER="$1"; COMMIT="${2:-HEAD}"; NAME="${3:-arm_build_$(date +%m%d_%H%M)}"; JOBS="${4:-16}"
DEST="${5:-${REPO:-$ROOT}/dist}"; OUTF=/tmp/$NAME.out

echo "== 1/6 export sources ($COMMIT)"
bash "$HERE/export_build_src.sh" "$COMMIT" "$WORK"
SHORT=$(git -C "${REPO:-$ROOT}" rev-parse --short "$COMMIT")
SRC="$WORK/build_src_${SHORT}.tgz"
SRC_MD5=$(md5sum "$SRC" | cut -c1-32)
SRC_NAME=$(basename "$SRC")

echo "== 2/6 push build script + sources to $SERVER"
$SSH 'mkdir -p ~/rosiwit_tools'
scp -q "$HERE/build_arm64_deb.sh" "$SERVER:rosiwit_tools/build_arm64_deb.sh"
$SSH 'chmod 755 ~/rosiwit_tools/build_arm64_deb.sh; bash -n ~/rosiwit_tools/build_arm64_deb.sh' || { echo "server-side script failed its syntax check" >&2; exit 1; }
scp -q "$SRC" "$SERVER:/tmp/$SRC_NAME"
got=$($SSH "md5sum /tmp/$SRC_NAME | cut -c1-32; test ! -e /tmp/$NAME && echo NAME_FREE || echo NAME_TAKEN")
echo "$got" | grep -q "^$SRC_MD5\$" || { echo "source archive md5 mismatch on the server: $got" >&2; exit 1; }
echo "$got" | grep -q NAME_FREE || { echo "/tmp/$NAME already exists on the server, pick another build name" >&2; exit 1; }

echo "== 3/6 start (detached) on $SERVER: $VER from $SHORT, workspace /tmp/$NAME, -j$JOBS"
# The redirections belong to the background command itself. Do not chain it with && into a list:
# bash would run that list in a subshell that keeps ssh's output pipes, and ssh would not return
# until the build is over.
$SSH "nohup setsid ~/rosiwit_tools/build_arm64_deb.sh /tmp/$SRC_NAME $VER $NAME $JOBS $SHORT > /tmp/$NAME.out 2>&1 < /dev/null &
echo started"
fi   # not --resume

echo "== 4/6 wait (about 35 min under qemu: compile 30, verify + smoke 1-5)"
t0=$(date +%s); ssh_fail=0
# RUNNING / STOPPED come from the pid file the server script writes; pgrep -f is not used on purpose: the
# version string contains "+" (a regex metacharacter) and the pattern would also match the polling shell.
# The state comes first, then the last log line. DONE is looked for anywhere in the .out (the server
# script prints the manifest after its "] DONE" line, so the last line is never the DONE line itself).
while :; do
  sleep 60
  if ! state=$($SSH "if grep -q '] DONE' $OUTF 2>/dev/null; then echo DONE; elif [ -f /tmp/$NAME.pid ] && kill -0 \$(cat /tmp/$NAME.pid) 2>/dev/null; then echo RUNNING; elif [ ! -f /tmp/$NAME.pid ] && [ \$(( \$(date +%s) - $t0 )) -lt 180 ]; then echo STARTING; else echo STOPPED; fi; tail -n 1 $OUTF | cut -c1-160" 2>/dev/null); then
    ssh_fail=$((ssh_fail + 1)); echo "[$(( ($(date +%s) - t0) / 60 )) min] poll failed ($ssh_fail in a row)"
    [ "$ssh_fail" -lt 10 ] || { echo "cannot reach $SERVER; the build keeps running there ($OUTF)"; exit 1; }
    continue
  fi
  ssh_fail=0
  st=$(echo "$state" | sed -n 1p); line=$(echo "$state" | sed -n 2p)
  echo "[$(( ($(date +%s) - t0) / 60 )) min] ${st:-STOPPED} | $line"
  case "${st:-STOPPED}" in DONE) break;; RUNNING|STARTING) ;; *) echo "BUILD SCRIPT STOPPED WITHOUT DONE"; break;; esac
  if [ $(( $(date +%s) - t0 )) -ge 10800 ]; then echo "gave up waiting after 3 h (the build keeps running on the server)"; exit 1; fi
done
if ! $SSH "grep -q '] DONE' $OUTF"; then
  echo "== failure details" >&2
  $SSH "tail -n 40 $OUTF; for f in /tmp/$NAME.build.log /tmp/$NAME.pack.log /tmp/$NAME.verify.log /tmp/$NAME.smoke.log; do [ -f \$f ] && { echo \"--- tail \$f\"; tail -n 40 \$f; }; done" >&2
  exit 1
fi

echo "== 5/6 fetch deb + manifest + logs"
# The deb goes where the previous debs are (dist/); everything else goes to dist/deb_meta/<version>/.
DEB=rosiwit-slam-ros1_${VER}_arm64.deb
META="$DEST/deb_meta/${VER}"
mkdir -p "$META"
scp -q "$SERVER:/tmp/$NAME/out/$DEB" "$DEST/$DEB"
for f in "manifest_${VER}.txt" SHA256SUMS deb_files.txt; do scp -q "$SERVER:/tmp/$NAME/out/$f" "$META/$f"; done
for l in build pack verify smoke; do scp -q "$SERVER:/tmp/$NAME.$l.log" "$META/${l}_${VER}.log"; done
# The server script's own logs, as far as they exist: the run that compiled ("container exited rc=0", "core
# built with ...") and, after a --repack, that one. They hold the evidence the checklist asks for, and /tmp on
# the server is not kept. (2026-12-20: the first 0.1.24 run's .out stayed there and had to be fetched by hand.)
for pair in build:$NAME.out repack:$NAME.repack.out; do
  $SSH "test -f /tmp/${pair#*:}" 2>/dev/null && scp -q "$SERVER:/tmp/${pair#*:}" "$META/server_${pair%%:*}_${VER}.log" || echo "note: no /tmp/${pair#*:} on $SERVER (nothing to fetch)"
done
if [ ! -f "$WORK/build_src_${SHORT}.manifest" ]; then
  # WSL stops the distro instance once no session is left, and its next start empties /tmp (systemd-tmpfiles,
  # "D /tmp" in /usr/lib/tmpfiles.d/tmp.conf), so after a --resume the export of step 1 is usually gone
  # (2026-12-20: every file that run had put under /tmp). Export the same commit again: git archive is
  # deterministic for a commit, so the archive -- and the sha256 the server built from, recorded in its
  # manifest -- have to be identical. Only then is the re-exported manifest a truthful record.
  echo "source manifest not under $WORK any more: exporting $SHORT again"
  bash "$HERE/export_build_src.sh" "$SHORT" "$WORK" > /dev/null
  [ -f "$WORK/build_src_${SHORT}.manifest" ] || { echo "exporting $SHORT did not produce $WORK/build_src_${SHORT}.manifest" >&2; exit 1; }
  want=$(grep '^source_sha256: ' "$META/manifest_${VER}.txt" | cut -d' ' -f2)
  have=$(grep '^sha256: ' "$WORK/build_src_${SHORT}.manifest" | cut -d' ' -f2)
  [ -n "$want" ] && [ "$want" = "$have" ] || { echo "re-exported archive of $SHORT is not the one the server built (sha256 $have there, $want in the server manifest): its manifest is not copied" >&2; exit 1; }
  echo "re-exported archive of $SHORT is identical to the one the server built (sha256 $have)"
fi
cp "$WORK/build_src_${SHORT}.manifest" "$META/source_${VER}.manifest"

echo "== 6/6 check what arrived"
want=$(grep '^deb_md5: ' "$META/manifest_${VER}.txt" | cut -d' ' -f2)
have=$(md5sum "$DEST/$DEB" | cut -c1-32)
[ "$want" = "$have" ] || { echo "deb md5 mismatch: manifest $want, local $have" >&2; exit 1; }
(cd "$DEST" && sha256sum -c "$META/SHA256SUMS" --quiet) || { echo "deb sha256 mismatch against SHA256SUMS" >&2; exit 1; }
grep -h -E '_RESULT' "$META/verify_${VER}.log" "$META/smoke_${VER}.log"
if grep -q -E '\[FAIL\]|fail=[1-9]' "$META/verify_${VER}.log" "$META/smoke_${VER}.log"; then echo "verification / smoke log has failures" >&2; exit 1; fi
echo "files in deb: $(wc -l < "$META/deb_files.txt")   (0.1.23 had 26; since then: -libfast_gicp.so [compiled into librosiwit_slam.so], +planar_vo.py +vo_ground_node.py +vo_ground.launch +reflector_pair_14004361.yaml, launch/reflector_pair.launch not shipped [xzrobot-reflector-pair])"
echo "deb:   $DEST/$DEB ($(stat -c %s "$DEST/$DEB") bytes, md5 $have)"
echo "arch:  $(dpkg-deb --field "$DEST/$DEB" Architecture)   version: $(dpkg-deb --field "$DEST/$DEB" Version)"
echo "depends: $(dpkg-deb --field "$DEST/$DEB" Depends)"
cat "$META/deb_files.txt"
