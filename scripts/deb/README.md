# rosiwit-slam-ros1 arm64 deb 打包（CI/CD 接入说明）

把 `rosiwit_slam_ros1`（ROS1 接口层 + SLAM 核心 + 内置 fast_gicp）打成设备可装的
`rosiwit-slam-ros1_<版本>_arm64.deb`（arm64 / Ubuntu 18.04 / ROS Melodic）。

本文给 CI/CD 接入用；完整的人工手册（流程细节、判据表、故障排查、仓库大改后的核对清单）在
`docs/runbooks/ros1_deb_build_runbook.md`。

## 产物

`dest_dir`（默认 `<仓库>/dist/`，`.gitignore` 已忽略）下：

| 文件 | 说明 |
|---|---|
| `rosiwit-slam-ros1_<版本>_arm64.deb` | 约 2 MB，29 个文件，装到 `/opt/ros/melodic/` |
| `deb_meta/<版本>/manifest_<版本>.txt` | 版本、提交、源码 sha256、deb md5/sha256、文件数、镜像、构建名、时间 |
| `deb_meta/<版本>/SHA256SUMS` | `sha256sum -c` 用 |
| `deb_meta/<版本>/deb_files.txt` | 包内文件清单（29 行） |
| `deb_meta/<版本>/{build,pack,verify,smoke}_<版本>.log` | 构建 / 打包 / 验证 / 冒烟日志 |
| `deb_meta/<版本>/server_build_<版本>.log`（做过 `--repack` 的还有 `server_repack_<版本>.log`） | 服务器端脚本日志（`container exited rc=0`、`] DONE` 在这里） |
| `deb_meta/<版本>/source_<版本>.manifest` | 源码归档清单（sha256/md5/文件数/CR） |

版本号：`X.Y.Z+<7 位短哈希>`，如 `0.1.24+3d6b42f`。上一个 deb 的提交之后**有功能改动** → Z 加 1；仅重新打包 → Z 不变；
短哈希取要编的提交（`git rev-parse --short=7 <commit>`）。CI 里由 pipeline 传入（例如来自 tag `v0.1.24`）。

## 一条命令

```bash
bash scripts/deb/build_deb.sh '<deb_version>' '<commit>' '<build_name>' [jobs=16] [dest_dir=<仓库>/dist]
```

例：

```bash
bash scripts/deb/build_deb.sh '0.1.24+3d6b42f' 3d6b42f3 arm_build_1220_2326 16 "$PWD/dist"
```

- 顺序：导出源码（`git archive` 5 个目录 → tar.gz）→ scp 到构建服务器 → 服务器容器里 `catkin_make`（docker + qemu）
  → 打包 → 全新 arm64 容器验证 → 全新容器冒烟 → 取回并核对。
- **exit 0 当且仅当**：编译 `rc=0`、验证 `VERIFY_RESULT fail=0`、冒烟 `SMOKE_RESULT fail=0`、取回的 deb md5/sha256 与 manifest 一致。
  失败时 exit 非 0；诊断看 `deb_meta/<版本>/` 下的日志和服务器 `/tmp/<build_name>.*.log`。
- 耗时约 35 分钟（qemu 下编译 29–30 分钟 + 验证约 15 秒 + 冒烟 1–2 分钟）。
  CI job 超时建议 ≥ 90 分钟（脚本内：服务器编译上限 4 h，本机等待上限 3 h）。
- `build_name` 是服务器上的工作区/容器名（`/tmp/<build_name>`），**每次唯一且不存在**；建议 `arm_build_${CI_PIPELINE_ID}`，
  不传则默认 `arm_build_<月日_时分>`。
- 环境变量：`SERVER` = 构建服务器的 ssh 目标（默认 ssh 别名 `rosiwit-build`，即 `xzrobot@192.168.31.34`）；
  `REPO` = 导出的仓库（默认脚本所在的仓库根目录）。
- 另两个子命令（参数：`<deb_version> <build_name> <commit_short> [dest_dir]`，`<commit_short>` 是第 1 步打印的
  `export sources (<短哈希>)`，即 `git rev-parse --short` 的自动长度，如 `3d6b42f3`）：
  - `--resume`：调用 `build_deb.sh` 的进程中途被杀后接上（服务器端构建是 `nohup setsid` 脱离启动的，不受影响）；
    跟随该工作区最近一次运行的服务器日志。
  - `--repack`：源码没变、只改了打包/验证脚本时用；在已有工作区上重新打包 + 验证 + 冒烟（约 2 分钟，不重编）。

## 对执行环境的要求

| 在哪 | 要求 |
|---|---|
| CI runner（跑 `build_deb.sh`） | Linux + bash；`git`，且检出里含待编提交的对象（`git archive` 用）；`ssh`/`scp` 免密到构建服务器（BatchMode，无密码提示；key 放 CI secret/agent，或 `SERVER=xzrobot@192.168.31.34`）；`md5sum sha256sum tar gzip dpkg-deb`；可写 `dest_dir` |
| 构建服务器（`SERVER`） | ssh 用户 `xzrobot` 在 `docker` 组（无需 sudo）；镜像 `xzrobot_ros_melodic_compile:arm-0.1.3`；`qemu-user-static` binfmt 为 `enabled`（`/proc/sys/fs/binfmt_misc/qemu-aarch64`，宿主机重启后会丢）；`/tmp` ≥ 2 GB 空闲（常年 95% 以上，一次构建约 75 MB，需定期清理旧工作区）；可选镜像 `xzrobot_ros_compile:1.0.3-ceres`（Sophus 头回退用） |
| 网络 | runner → 构建服务器 ssh 可达 |

一次性 ssh 配置：`python3 scripts/deb/setup_server_access.py`（生成专用 key，写 `~/.ssh/config` 的 `rosiwit-build` 别名并验证）。

## CI 接入示例

```bash
DEB_VERSION="0.1.24+$(git rev-parse --short=7 "$CI_COMMIT_SHA")"   # Z 由 pipeline 的版本/tag 决定
BUILD_NAME="arm_build_${CI_PIPELINE_ID}"
DEST="$CI_PROJECT_DIR/dist"
mkdir -p "$DEST"
bash scripts/deb/build_deb.sh "$DEB_VERSION" "$CI_COMMIT_SHA" "$BUILD_NAME" 16 "$DEST"
# exit 0：发布 $DEST/rosiwit-slam-ros1_${DEB_VERSION}_arm64.deb 与 $DEST/deb_meta/${DEB_VERSION}/
# 失败：收集 $DEST/deb_meta/${DEB_VERSION}/ 下的日志 + 服务器 /tmp/${BUILD_NAME}.*.log 作为诊断产物
```

作为 artifacts 保留：`dist/rosiwit-slam-ros1_<版本>_arm64.deb` 和 `dist/deb_meta/<版本>/` 全部（`dist/` 不会被提交）。

## 验证与冒烟包含什么（摘要）

- 全新 arm64 容器 `dpkg -i --force-depends`（镜像里没有厂商包）；`rospack find`、`package.xml`、文件数（29）、
  `launch/reflector_pair.launch` 不在包内（归插件包 `xzrobot-reflector-pair`）；
- 全部原生产物 `AArch64`；`ldd` 无缺失、没有库从 deb/镜像之外解析；打印 NEEDED 数与 RPATH；
- 不再依赖外部 `libfast_gicp.so`；外部系统库闭包相对上一个 deb（`BASE_0123`）只允许 `ALLOWED_NEW` 里登记的
  （当前仅 `libglog.so.0`，`Depends` 须有 `libgoogle-glog0v5`）；
- Python 2 `py_compile` 5 个脚本；`package.xml` / `launch/*` / `config/*` 与源码 md5 一致、无 CR；
- 冒烟：`/rosiwit_slam`、`/reflector_absolute`、`/vo_ground` 三个节点注册，日志无崩溃。

冒烟只证明"能起来"，不证明定位行为。

## 维护约定（改打包内容时看这里）

- 导出固定 5 个目录：`src/rosiwit_slam`、`src/rosiwit_common`、`ros1_ws/src/rosiwit_slam_ros1`、
  `ros1_ws/src/xzrobot_ros_dependency`、`vendor/fast_gicp`（`export_build_src.sh` 与 `build_arm64_deb.sh` 的 `SRC_DIRS`）；
  仓库布局变了要同步改这两个文件和 `build_arm64_deb.sh` 里 `pack.sh` / `verify.sh` 的清单。
- 包内 29 个文件是 `build_arm64_deb.sh` 的 `pack.sh` 写死的，对照清单是 `verify.sh` 的 `EXP_BIN` / `OWNED_BY_OTHERS`；
  `share/rosiwit_slam_ros1/` 下归别的包所有的文件不能进本包。
- 新链的系统库加进 `Depends` + 验证的 `ALLOWED_NEW`（先在设备上 `dpkg -s` 核过）；Python 节点新 `import` 的第三方模块同理。
- 包里的 `default.yaml` 是出厂默认；装机后要重套现场参数。本链路不装设备、不上传 OSS、不推送。

## 文件

| 文件 | 说明 |
|---|---|
| `scripts/deb/build_deb.sh` | 入口（本机 / CI runner）：导出、推送、启动、等待、取回、核对；`--resume` / `--repack` |
| `scripts/deb/build_arm64_deb.sh` | 服务器端脚本：预检、建工作区、容器编译、打包（`pack.sh`）、验证（`verify.sh`）、冒烟（`smoke_node.sh`）、manifest、`--repack` |
| `scripts/deb/export_build_src.sh` | `git archive` 导出 5 个目录，写源码清单、统计 CR |
| `scripts/deb/setup_server_access.py` | 一次性配 ssh 免密（专用 key + `~/.ssh/config`） |
| `scripts/deb/debug_bridge/` | `xzrobot-debug-bridge` deb（纯 Python，`Architecture: all`）的打包脚本与说明 |
| `scripts/deb/reflector_pair/` | `xzrobot-reflector-pair` deb（反光贴板对插件，`Architecture: all`）的打包脚本与说明 |
| `docs/runbooks/ros1_deb_build_runbook.md` | 详细手册：完整流程、成功判据、故障排查、仓库大改后的核对清单 |
