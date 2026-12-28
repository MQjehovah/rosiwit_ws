#!/usr/bin/env bash
# 纯数学/解码层单测（不依赖浏览器、不连设备）：
#   tf 变换、PointCloud2 / PointCloud / OccupancyGrid / LaserScan 解码、栅格降采样、PCD / xzmap 解析
set -euo pipefail

cd "$(dirname "$0")/.."
export PATH="$HOME/.local/node/bin:$PATH"

if [ ! -x ./node_modules/.bin/esbuild ]; then
  echo "先执行 ./dev.sh install" >&2
  exit 1
fi

# 输出放在项目 node_modules/.cache 下 (不会提交): navgoal 测试要 import npm 的 protobufjs,
# 目录在项目外 node 解析不到依赖
mkdir -p node_modules/.cache
out="$(mktemp -d node_modules/.cache/navtest.XXXXXX)"
trap 'rm -rf "$out"' EXIT

./node_modules/.bin/esbuild src/ros/tf.ts --bundle --format=esm --outfile="$out/tf.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/decode.ts --bundle --format=esm --outfile="$out/decode.mjs" >/dev/null
./node_modules/.bin/esbuild src/three/gridImage.ts --bundle --format=esm --outfile="$out/gridImage.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/mapFile.ts --bundle --format=esm --outfile="$out/mapFile.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/bridge.ts --bundle --format=esm --outfile="$out/bridge.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/debugRos.ts --bundle --format=esm --outfile="$out/debugRos.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/slamState.ts --bundle --format=esm --outfile="$out/slamState.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/navDebug.ts --bundle --format=esm --outfile="$out/navDebug.mjs" >/dev/null
./node_modules/.bin/esbuild src/ros/poseTool.ts --bundle --format=esm --outfile="$out/poseTool.mjs" >/dev/null
./node_modules/.bin/esbuild src/three/layers.ts --bundle --format=esm --outfile="$out/layers.mjs" >/dev/null
cp tests/ros.test.mjs tests/pcd.test.mjs tests/xzmap.test.mjs tests/navgoal.test.mjs tests/slamstate.test.mjs tests/navdebug.test.mjs tests/navdebuglayer.test.mjs tests/posetool.test.mjs tests/reconnect.test.mjs "$out/"
cp -r tests/fixtures "$out/" 2>/dev/null || true
node "$out/ros.test.mjs"
node "$out/pcd.test.mjs"
node "$out/xzmap.test.mjs"
# 导航点下发 (2026-12-02): publish -> setNavGoal -> protobuf wire (cwd = 项目根)
node "$out/navgoal.test.mjs"
# /slam/debug/state 解析 (2026-12-06)
node "$out/slamstate.test.mjs"
# /nav/debug/state 解析 (2026-12-27)
node "$out/navdebug.test.mjs"
node "$out/navdebuglayer.test.mjs"
# 插件化工具：分类/地图点选确认 (2026-12-28)
node "$out/posetool.test.mjs"
# 断开再连接后恢复订阅
node "$out/reconnect.test.mjs"
