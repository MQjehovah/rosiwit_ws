# rosiwit-slam-ros1 arm64 deb 打包手册（2026-12-21，以 0.1.24+3d6b42f 实跑为例）

> 目标：把仓库某个提交打成设备可装的 `rosiwit-slam-ros1_<版本>_arm64.deb`（arm64 / Ubuntu 18.04 / ROS Melodic）。
> 一条命令跑完：导出源码 → 构建机容器编译 → 打包 → 全新容器验证 → 冒烟 → 取回核对。
> **验证或冒烟不过，就没有 deb**——不要绕过。

打包脚本就在本仓库 `scripts/deb/`（CI 用同一套），CI 接入速查见 `scripts/deb/README.md`；
更细的踩坑记录在工作机 `dist/building-rosiwit-arm64-deb/SKILL.md`（该目录不进 git，只给 agent 用）。
两者冲突时以脚本为准，并回头改这里。

## 1. 产出

| 产物 | 位置 |
|---|---|
| deb | `dist/rosiwit-slam-ros1_<版本>_arm64.deb` |
| manifest（版本、提交、源码 sha256、deb md5/sha256、文件数） | `dist/deb_meta/<版本>/manifest_<版本>.txt` |
| `SHA256SUMS`、`deb_files.txt` | `dist/deb_meta/<版本>/` |
| 四份日志：`build` / `pack` / `verify` / `smoke` | `dist/deb_meta/<版本>/<阶段>_<版本>.log` |
| 服务器脚本日志：首轮构建 / 重新打包 | `dist/deb_meta/<版本>/server_build_<版本>.log`、`server_repack_<版本>.log` |
| 源码清单（归档 sha256/md5/文件数/CR 字节数） | `dist/deb_meta/<版本>/source_<版本>.manifest` |

版本号规则：`X.Y.Z+<7 位短哈希>`。上一个 deb 的提交之后**有功能改动** → Z 加 1；只是重新打包 → Z 不变；
短哈希取这次要编的提交（`git rev-parse --short=7 <commit>`）。不是 `package.xml` 里的 `1.0.0`。

例：上一个 `0.1.23+374788b5`；这次编 `3d6b42f3`（多了 79 个提交，含功能改动）→ `0.1.24+3d6b42f`。

## 2. 前提（一次性）

- 本机 WSL（`Ubuntu-22.04`）能免密 ssh 到构建服务器：`~/.ssh/config` 里有别名 `rosiwit-build`
  （`xzrobot@192.168.31.34`）。没有就先配（一次性，密码只在这一次用）：
  `ROSIWIT_BUILD_PW='<向用户要>' python3 scripts/deb/setup_server_access.py`
- 构建服务器（40 核，磁盘常年 95% 以上，别碰别人的目录/镜像）：

  | 项 | 要求 | 不满足时 |
  |---|---|---|
  | 镜像 | `xzrobot_ros_melodic_compile:arm-0.1.3` 存在 | 脚本预检退出 |
  | qemu | `/proc/sys/fs/binfmt_misc/qemu-aarch64` 为 `enabled` | 宿主机重启后会丢：`sudo apt-get install qemu-user-static` |
  | `/tmp` 空闲 | ≥ 2 GB | 换 build_name 或清理自己的旧工作区（见 §8） |

- 本机 WSL 有 `git ssh scp md5sum sha256sum dpkg-deb`。
- 脚本自动处理：Sophus 头（`/tmp/arm_build12/sophus`，没了就从 `xzrobot_ros_compile:1.0.3-ceres` 镜像里取）、
  `xzrobot_ros_dependency`（镜像里没有，跟着源码一起编）。

## 3. 跑

### 3.1 全量构建（改了源码）

```bash
wsl -d Ubuntu-22.04 -- bash /mnt/e/rosiwit_ws/scripts/deb/build_deb.sh '0.1.24+3d6b42f' 3d6b42f3
```

参数：`<deb_version> [commit=HEAD] [build_name=arm_build_<月日_时分>] [jobs=16] [dest_dir=<repo>/dist]`。

- `build_name` 对应服务器上的 `/tmp/<build_name>` 和容器名，必须是新名字。
- 整条链约 35 分钟（qemu 下编译 29–30 分钟，验证约 15 秒，冒烟 1–2 分钟）。
- **要放到后台跑**（终端、自动化工具都行），调用方给的超时要 ≥ 3 小时；本机脚本每 60 秒打印一行进度。

### 3.2 本机脚本中途死了：`--resume`（接着等 + 取回）

本机脚本被杀（调用方超时、断网、终端关掉）**不影响服务器上的构建**：服务器端是 `nohup setsid` 脱离启动的，
`/tmp/<build_name>.pid` 和 `/tmp/<build_name>.out` 都还在。不要重跑整条命令（那会在服务器上再起一个构建），用：

```bash
wsl -d Ubuntu-22.04 -- bash /mnt/e/rosiwit_ws/scripts/deb/build_deb.sh \
  --resume '0.1.24+3d6b42f' arm_build_1220_2326 3d6b42f3
```

`<build_name>` 是第 3 步打印的 `/tmp/<build_name>`；`<短哈希>` 是第 1 步打印的 `export sources (<短哈希>)`
（注意导出脚本用的是 `git rev-parse --short` 自动长度，这次是 8 位 `3d6b42f3`）。
`--resume` 跳过 1–3 步、只做 4–6 步，跟随该工作区**最近一次运行**的日志（首轮 `.out`，或最近一次 `--repack` 的 `.repack.out`）。
WSL 的 `/tmp` 跨调用不保留（下次启动时 systemd 会清空），所以取回时源码清单若不在，会自动重新导出同一提交并与服务器 manifest 的
`source_sha256` 比对，一致才采用。

### 3.3 只改了打包（control、文件清单、验证/冒烟脚本）：`--repack`

源码没动、只是打包脚本或验证逻辑变了——在已构建好的工作区上重新打包、验证、冒烟并取回（不重编，约 2 分钟），参数同 `--resume`：

```bash
wsl -d Ubuntu-22.04 -- bash /mnt/e/rosiwit_ws/scripts/deb/build_deb.sh \
  --repack '0.1.24+3d6b42f' arm_build_1220_2326 3d6b42f3
```

它把当前的 `build_arm64_deb.sh` 推到服务器并重做后四步；服务器端跟踪 `/tmp/<build_name>.repack.out`，
不会把同一工作区上一次运行的 `] DONE` 当成这次的。验证或冒烟没过、修完脚本之后用它重跑，不要重编。

## 4. 流程做的六件事

| 步 | 做什么 | 要点 |
|---|---|---|
| 1/6 导出 | `git -c core.autocrlf=false archive` 五个目录 → `build_src_<短哈希>.tgz` + manifest | 目录固定：`src/rosiwit_slam`、`src/rosiwit_common`、`ros1_ws/src/rosiwit_slam_ros1`、`ros1_ws/src/xzrobot_ros_dependency`、`vendor/fast_gicp`；只取提交里的文件（无未跟踪文件、无 CR）。0.1.24 是 585 个文件 |
| 2/6 推送 | scp `build_arm64_deb.sh`（服务器上先 `bash -n`）和归档，核对 md5 与名字空闲 | |
| 3/6 启动 | 服务器 `nohup setsid … > /tmp/<name>.out`；写 `/tmp/<name>.pid` | 容器 `arm_build_...`；`catkin_make -j16 -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_DISABLE_FIND_PACKAGE_GTSAM=ON`；编译超时 4 小时 |
| 4/6 等待 | 每分钟看 pid 文件和 `.out` | 状态 RUNNING / STARTING / DONE / STOPPED；本机最多等 3 小时 |
| 5/6 打包+验证+冒烟 | 容器里跑 `pack.sh` → 全新容器跑 `verify.sh` → 又一个全新容器跑 `smoke_node.sh` | 验证/冒烟容器只挂 deb 和包源码，**不挂构建工作区**（二进制的 RPATH 指向 `/ws/ros1_ws/devel/lib`，挂上会掩盖漏打库） |
| 6/6 取回核对 | scp deb、manifest、SHA256SUMS、deb_files、四份日志、服务器 `.out` → `dist/`；核对 md5 / sha256 | 任何 `[FAIL]` 或 `fail=[1-9]` 都退出非 0 |

冒烟启动方式：`roslaunch rosiwit_slam_ros1 legacy_dev.launch`（只起 SLAM 本体）→ `/rosiwit_slam` 注册、日志无崩溃；
`reflector.launch` → `/reflector_absolute`；`vo_ground.launch` → `/vo_ground`。

## 5. 怎么算成功

| 看什么 | 通过的样子 |
|---|---|
| `server_build_<版本>.log` | `container exited rc=0`、`core built with the vendored fast_gicp`、`faster_lio: using system glog` |
| `server_repack_<版本>.log`（做过 `--repack` 时） | 结尾 `] DONE` + manifest（本机脚本在整个文件里找 `] DONE`） |
| `build_<版本>.log` | 编了 `vendor/fast_gicp/src/fast_gicp.cpp.o`（0.1.24 起核心直接编进 `librosiwit_slam.so`，不再有 `fast_gicp: found` 这行） |
| `pack_<版本>.log` | 文件清单 30 行（见 §6），`Depends` 含 `libgoogle-glog0v5` 和 `python-opencv` |
| `verify_<版本>.log` | 每项 `[ OK ]`，`VERIFY_RESULT fail=0`；"external library closure" 一步相对 0.1.23 新增的系统库只有 `libglog.so.0` 且已被 `Depends` 覆盖 |
| `smoke_<版本>.log` | `/rosiwit_slam`、`/reflector_absolute`、`/vo_ground` 都 `registered`，日志无崩溃，`SMOKE_RESULT fail=0` |
| 本机 6/6 | `deb md5` 与 manifest 一致、`sha256sum -c` 通过 |

`0.1.24+3d6b42f` 的实际数字：2,013,128 字节，29 个文件，md5 `93f84a743366c6679b41527458f138d9`，
sha256 `c333339ee1942fbc1cde7a34d96a5678f6cda5655411a096cefca52596a53f76`，提交 `3d6b42f3`，
源码归档 sha256 `bd3d85de3a942216d25cc74bb67f2a30ab9e0e7d827c90bfd71882f0156fd51d`，镜像 `ac1ec85b1813`，编译 29 分钟。

## 6. deb 里有什么（30 个文件，前缀 `/opt/ros/melodic/`）

| 路径 | 说明 |
|---|---|
| `lib/librosiwit_slam.so`、`lib/librosiwit_common.so`、`lib/librosiwit_slam_ros1_lib.so` | 三个一起换。`fast_gicp` 自 2026-12-12 起由核心 CMake 直接编进 `librosiwit_slam.so`，**不再有** `lib/libfast_gicp.so`（打包时 `devel/lib/` 里若出现它反而报错） |
| `lib/rosiwit_slam_ros1/{rosiwit_slam_ros1_node, repair_map_grid, map_cleanup, map_convert, bag_stitch_map, vo_rgbd_node}` | 6 个原生可执行 |
| `lib/rosiwit_slam_ros1/{load_saved_map.py, reflector_absolute_node.py, reflector_map_config.py, planar_vo.py, vo_ground_node.py, synthetic_publisher.py}` | 6 个 Python（装真实源文件，不是 devel 里的转发脚本）；`planar_vo.py` 是 `vo_ground_node.py` 导入的模块，`reflector_map_config.py` 是反光贴按地图加载的公共模块 |
| `share/rosiwit_slam_ros1/package.xml` | 漏了 `xzrobot_start.py` 会报 `ResourceNotFound`，SLAM 起不来 |
| `share/rosiwit_slam_ros1/launch/*`（8 个） | `legacy_dev`、`reflector`、`reflector_calib`、`reflector_observe`、`rosiwit_slam`、`slam_simulation`、`vo_ground`、`xz_3d_slam`。**不带 `reflector_pair.launch`**——它归 `xzrobot-reflector-pair` 插件包，两个包都带的话后装的 `dpkg -i` 报 `trying to overwrite` |
| `share/rosiwit_slam_ros1/config/*`（6 个） | `default.yaml`、`reflector.yaml`、`reflector_observe.yaml`、`reflector_pair_14004361.yaml`、`simulation.yaml`、`warning_code.json` |

不带：`share/scripts/` 的开发工具脚本（`reflector_pairs.py`、`reflector_observe_node.py` 走插件包）、maintainer scripts（只装文件）、
`bench_matcher` 等没有 install 规则的可执行。

`Depends`：`ros-melodic-roscpp, ros-melodic-rospy, ros-melodic-tf2-ros, ros-melodic-pcl-ros, ros-melodic-cv-bridge,
libgomp1, libgoogle-glog0v5, libc6, ros-melodic-xz-3d-slam, ros-melodic-xzrobot-slam, python-numpy, python-yaml, python-opencv`。
原有包名 2026-12-06 在 14004361 上核过；`libgoogle-glog0v5`（核心链系统 glog）和 `python-opencv`（`vo_ground_node.py` 要 `cv2`）
2026-12-20 在 14003BP6 / 14003AO7 / 14004361 / 14004861 上核过（14003AO3 当时离线，没核）。

## 7. 验证各防什么

| 检查 | 防的是 |
|---|---|
| 全新 arm64 容器 `dpkg -i --force-depends` | 包本身装不上（镜像里没有厂商包，所以强制依赖；设备上 `dpkg -i` 才做真实依赖检查） |
| `rospack find`、`package.xml`、文件数（share 15 = 1 + 8 + 6；bin 12 = 6 原生 + 6 Python）、`reflector_pair.launch` 没带 | 漏文件、带上归别的包所有的文件 |
| 每个原生文件 `readelf` 为 `AArch64` | 混进 x86 产物 |
| `ldd` 无 `not found`、没有库从 deb/镜像之外解析；打印 NEEDED 数与 RPATH/RUNPATH | 漏打自带的库、借了构建工作区的库 |
| 不再 NEEDED 外部 `libfast_gicp.so` | 核心编进了 vendored fast_gicp |
| 外部依赖库闭包对比 0.1.23（34 个系统库） | 核心新链了设备上没有的系统库：新增的 soname 必须在脚本 `ALLOWED_NEW` 里且 `Depends` 写了提供它的包 |
| Python 2 `py_compile` 五个脚本 | 设备是 Python 2.7 |
| `package.xml`、`launch/*`、`config/*` 与源码 md5 一致；无 CR | 打进旧文件或 CRLF |
| 冒烟：三个节点都注册、日志无崩溃 | 动态加载、配置读取、Python 2 下 launch/yaml 加载这类只有真起进程才暴露的问题 |

冒烟只证明"能起来"，不证明定位行为；定位回归要回放或实车。

## 8. 失败怎么查

| 症状 | 原因 / 处理 |
|---|---|
| `container exited rc=1` | 看 `build_<版本>.log` 末尾。多半是源码包少了构建需要的路径、或镜像缺依赖 |
| `VERIFY_RESULT fail=1` / `SMOKE_RESULT fail=0` 以外 | `verify_<版本>.log` 里带 `[FAIL]` 的行就是原因；修完脚本用 `--repack` 重跑 |
| 冒烟里节点没注册 | 看 `smoke_<版本>.log` 的 `node:` 列表和节点日志摘录；qemu 下启动慢，脚本留了几分钟 |
| 本机脚本跑了十分钟左右就没了、没有 deb、`dist/build_<版本>.log` 停在轮询行 | 调用方超时把本机脚本杀了——服务器构建不受影响，用 `--resume` 接上（§3.2） |
| `--resume` 时提示源码清单不在、重新导出 | WSL 的 `/tmp` 被清空（无会话时实例被停掉，下次启动 systemd 清 `/tmp`）。脚本会自动重导并比对 `source_sha256`；正常现象 |
| 验证里 `unexpected external soname (0.1.23 did not need it): lib…` | 核心新链了系统库：查清哪个库、设备上有没有（`ldconfig -p`、`dpkg -S`）；有就加进 `ALLOWED_NEW` 和 `Depends` 后 `--repack`，没有就改构建让它不链 |
| 设备上 `dpkg -i` 报 `trying to overwrite '…/launch/reflector_pair.launch'` | 包里带了归插件包的文件（已从打包清单排除，别加回来） |
| `fatal error: fast_gicp/gicp/fast_gicp.hpp: No such file` | 源码包里没带 fast_gicp：导出路径应是 `vendor/fast_gicp`（2026-12-12 前是 `ros1_ws/src/fast_gicp`） |
| 清理旧工作区时 `rm: 权限不够` | 构建/打包容器以 root 写文件。借容器删：`docker rm <build_name>; docker run --rm -v /tmp/<build_name>:/w xzrobot_ros_compile:1.0.3-ceres find /w -mindepth 1 -delete && rmdir /tmp/<build_name>`。一个工作区约 75 MB（0.1.24 实测） |
| 取回后 md5 对不上 | 传输不完整，重取；以服务器 `/tmp/<name>/out/manifest_<版本>.txt` 为准 |

## 9. 上次出包之后仓库大改过的话，先核对再跑

打包脚本认的是某一时刻的仓库布局。之后每进一批提交，跑之前花几分钟对一遍，免得白等半小时
（2026-12-20 出 0.1.24 时，0.1.23 之后进了 79 个提交，下面每一条都踩中了）：

1. **源码目录**：`git diff --stat <上个提交>..HEAD -- '*CMakeLists.txt'`，看有没有引用仓库里的新路径（如 `vendor/`），
   对照 `export_build_src.sh` 的 5 个目录。`git archive` 遇到不存在的路径会在导出那步就报错。
2. **产物**：原来单独的库有没有被并进核心、有没有新的 install 规则——对照 `pack.sh` 的库/可执行清单和 `verify.sh` 的 `EXP_BIN`。
   以 `dist/deb_meta/<上个版本>/deb_files.txt` 为基线逐项对。
3. **运行时依赖**：核心 CMake 的 `find_package(... QUIET)` 里新增"构建镜像里有就链"的可选依赖，出来的库会多一个 NEEDED，
   设备上没有节点就起不来。验证的闭包检查会报出来；到设备上 `dpkg -s` 核过再加进 `Depends`。Python 节点新 `import` 的第三方模块同理。
4. **节点名**：冒烟认的 `/rosiwit_slam` 来自 launch 文件（2026-12-11 起由 `xz_3d_slam` 改成 `rosiwit_slam`），改了要同步 `smoke_node.sh`。
5. **文件归属**：`share/rosiwit_slam_ros1/` 下别的包也会装文件（现在是 `reflector_pair.launch`）。整目录拷贝前先在设备上 `dpkg -S` 看一眼，
   归别人的不加进这个 deb，并登记到 `OWNED_BY_OTHERS`。
6. **新加的校验逻辑先用真实样本跑**：`bash -n` 只查语法，查不出匹配写错（2026-12-20 的 `Depends` 空格假失败就是这么来的）。
7. 文档（本手册和 `SKILL.md`）的判据、注释一起改。

## 10. 约定

- **不自动**安装到设备、**不自动**传 OSS、**不自动**推送代码，除非用户要求。
- 包里的 `default.yaml` 是**出厂默认**（0.1.24 里 `session_map`、`map_maintainer: overlay` 实写、`elevator.mode: amcl` 等仍是默认值）；
  装完必须重套现场参数（`site_<sn>.sh`，或部署手册 §11 的现场配置文件）。
- 设备上切新旧 SLAM 节点用 `dist/rosiwit_slam_node.sh`（`replace [arg:=value …]` / `restore` / `status`；新节点走 `rosiwit_slam.launch`，
  参数如 `start_reflector:=true`、`start_vo_ground:=true` 透传给 include）。节点名由 `rosiwit_slam.launch` 决定（`/rosiwit_slam`）。
- 文件名里的 `+` 进 URL（OSS 等）要编码成 `%2B`；shell 里给文件名加引号。
- 构建机磁盘常年紧张：只清自己的工作区，别动别人的镜像和目录。

## 11. 相关文件

| 文件 | 说明 |
|---|---|
| `scripts/deb/README.md` | CI/CD 接入速查：产物、命令、环境要求、接入示例 |
| `scripts/deb/build_deb.sh` | 入口（本机 / CI runner）：导出、推送、启动、等待、取回、核对；`--resume` / `--repack` |
| `scripts/deb/export_build_src.sh` | `git archive` 导出 5 个目录并写源码清单、统计 CR |
| `scripts/deb/build_arm64_deb.sh` | 服务器端：预检、建工作区、容器编译、打包（`pack.sh`）、验证（`verify.sh`）、冒烟（`smoke_node.sh`）、manifest、`--repack` |
| `scripts/deb/setup_server_access.py` | 一次性配 ssh 免密（专用 key + `~/.ssh/config`） |
| `dist/building-rosiwit-arm64-deb/SKILL.md` | 同一流程的"技能版"（给 agent 看的操作卡 + 踩坑表，工作机本地，不进 git），比本手册更细 |
| `docs/runbooks/ros1_deploy_runbook.md` | 设备端部署与验证；§17 为键名对齐升级注意 |
| `dist/rosiwit_slam_node.sh` | 设备上在新旧 SLAM 节点间切换 |
| `dist/build_0.1.24.log` | 0.1.24 这次完整输出（含一次本机脚本被杀后的 `--resume` 和一次 `--repack`） |
