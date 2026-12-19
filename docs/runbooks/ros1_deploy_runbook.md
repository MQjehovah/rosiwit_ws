# rosiwit_slam_ros1 部署手册（设备 14003AO7 实操，2026-11-21）

> 目标：用我们自己的节点替换厂商 `xz_3d_slam_node`，**只换 SLAM 节点**，底盘/相机/App 仍由厂商 `xzrobot.service` 管理。

## 0. 结论先行（这次实测）

| 项 | 结果 |
|---|---|
| 设备原生编译 | ✅ 8 核 `nice -n 19 catkin_make -j3`，**约 15 分钟**（服务器 qemu 仿真要 ~50 分钟） |
| deb 安装 | ✅ `rosiwit-slam-ros1 0.2.0 arm64`，`ldd` 零缺失 |
| 持久替换 | ✅ 改厂商 launch 一行 + `systemctl restart xzrobot`，重启后自动起我们的节点 |
| App 兼容 | ✅ App 自动调用 `/switch_map`（`map_name: "1楼"`），`/slam/info` 正常 |
| 踩坑 1 | **deb 必须包含 `package.xml`**，否则 `$(find rosiwit_slam_ros1)` 失败 → `xzrobot_start.py` 崩（`ResourceNotFound`），SLAM 起不来 |
| 踩坑 2 | **`robot_monitor` 会用 gdb attach 高 CPU 进程**（`gdb -q -n -batch -p <pid> -ex "thread N" -ex bt`），ptrace 会把节点冻住 → 表现为"卡死" |

## 1. 设备原生编译（推荐）

设备已具备完整编译环境（ceres 1.13 / pcl 1.8 / opencv 3.2 / eigen 3.3.4 / yaml-cpp / gtest / gcc 7.5），**只缺 Sophus**。

```bash
# 1) 准备源码 + Sophus（从 amd64 镜像里取：tar -C /usr/local/include -czf - sophus）
mkdir -p ~/rosiwit_build && cd ~/rosiwit_build
curl -sSL -o src.tgz    '<OSS: build_src.tgz>'
curl -sSL -o sophus.tgz '<OSS: sophus.tgz>'
tar xzf src.tgz && tar xzf sophus.tgz -C /tmp
sudo cp -r /tmp/sophus /usr/local/include/

# 2) 工作区里不要重复编译厂商 msg 包（设备 /opt/ros 里已装）
rm -rf ros1_ws/src/xzrobot_ros_dependency

# 3) 编译（nice 降低对厂商节点的影响）
cd ros1_ws && source /opt/ros/melodic/setup.bash
nice -n 19 catkin_make -j3 -DCATKIN_ENABLE_TESTING=OFF \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_DISABLE_FIND_PACKAGE_GTSAM=ON
```

## 2. 打包 deb（**必须含 package.xml**）

```bash
cd ~/rosiwit_build
rm -rf debroot && mkdir -p debroot/DEBIAN \
  debroot/opt/ros/melodic/lib/rosiwit_slam_ros1 \
  debroot/opt/ros/melodic/share/rosiwit_slam_ros1
cp ros1_ws/devel/lib/rosiwit_slam_ros1/* debroot/opt/ros/melodic/lib/rosiwit_slam_ros1/
cp -a ros1_ws/devel/lib/librosiwit*.so* debroot/opt/ros/melodic/lib/
cp -a ros1_ws/src/rosiwit_slam_ros1/{launch,config,package.xml} \
      debroot/opt/ros/melodic/share/rosiwit_slam_ros1/     # ← package.xml 不能漏
printf '%s\n' 'Package: rosiwit-slam-ros1' 'Version: 0.2.0' 'Section: misc' \
  'Priority: optional' 'Architecture: arm64' 'Maintainer: Rosiwit <dev@rosiwit.com>' \
  'Description: rosiwit_slam ROS1 interface node (arm64)' > debroot/DEBIAN/control
dpkg-deb --build debroot rosiwit-slam-ros1_0.2.0_arm64.deb
sudo dpkg -i rosiwit-slam-ros1_0.2.0_arm64.deb
source /opt/ros/melodic/setup.bash && rospack find rosiwit_slam_ros1   # 必须能找到
```

> 漏 `package.xml` 的表现：`systemctl restart xzrobot` 后整个 `xzrobot_all` 反复 `process has died`，
> journal 里是 `rospkg.common.ResourceNotFound: rosiwit_slam_ros1`，且 `rosnode list | grep xz_3d_slam` 为空。

## 3. 关掉会 gdb attach 的监控（调试期）

`robot_monitor` 是那个会在高 CPU 时 `gdb -batch -p <pid> -ex bt` 的进程，ptrace 期间节点被冻住。
调试期间禁用（可逆）：

```bash
rosnode kill /robot_monitor
sudo mv /opt/ros/melodic/lib/robot_monitor/robot_monitor \
        /opt/ros/melodic/lib/robot_monitor/robot_monitor.disabled
# 恢复：sudo mv .../robot_monitor.disabled .../robot_monitor && sudo systemctl restart xzrobot
```

`xz_3d_monitor` **不是**元凶（它只做 livox 话题频率与 CPU 统计），不用动。

## 4. 持久替换（只改一行）

厂商由 `xzrobot_start.py:198` 拉起 `/opt/ros/melodic/share/xz_3d_slam/launch/xz_3d_slam.launch`，
里面第 34 行是唯一的 SLAM 节点定义。**只替换这一行**（其余保持厂商原样）：

```bash
F=/opt/ros/melodic/share/xz_3d_slam/launch/xz_3d_slam.launch
sudo cp -a $F $F.bak_vendor
sudo sed -i '34s|.*|  <node name="xz_3d_slam" pkg="rosiwit_slam_ros1" type="rosiwit_slam_ros1_node" output="log">\n    <param name="config_file" value="$(find rosiwit_slam_ros1)/config/default.yaml" />\n  </node>|' $F
python3 -c "import xml.etree.ElementTree as ET;ET.parse('$F');print('XML_OK')"

sudo systemctl restart xzrobot
```

节点名保持 `xz_3d_slam`：`xzrobot_all` / App / `xz_3d_monitor` 都按这个部署名找它。

### 4.1 SLAM 跟踪线程实时优先级（systemd drop-in，2026-11-27）—— **暂不安装**

> **当前状态：已撤回（11-27 22:05），设备上没有这个 drop-in，`LimitRTPRIO=0`。**
> 起因：当晚一次带 RT 的诊断回放期间整机硬重启；回放用的优先级 50 与内核中断线程同级，当天 USB 主机控制器报错
> 只出现在带 RT 的回放里。部署值 40 是否安全没有验证过。恢复前先按 `HANDOVER_2026-11-27.md` §3 P1 验证。
> 下面是验证通过后的安装步骤，保留备查。

节点启动后自己把跟踪线程（线程名 `slam_loc`）设成 `SCHED_FIFO 40`。非特权进程要有
`RLIMIT_RTPRIO >= 40` 才设得上，而 systemd 单元默认是 0 —— 所以**不装这个 drop-in，实时优先级就静默不生效**
（节点日志会打 `tracking thread scheduling: NOT realtime ... need LimitRTPRIO>=40`）。换机器 / 重装服务后要重做：

```bash
D=/etc/systemd/system/xzrobot.service.d
sudo mkdir -p $D
sudo install -m 644 -o root -g root ros1_ws/src/rosiwit_slam_ros1/systemd/xzrobot.service.d/10-slam-rt.conf $D/
sudo systemctl daemon-reload          # 不重启服务; 下次 restart xzrobot 时对节点生效
systemctl show xzrobot -p LimitRTPRIO # 40
```

只放开到代码用到的 40：本机中断线程是 50、内核线程 50/99，都在跟踪线程之上。

## 5. 验证

```bash
rosnode list | grep '^/xz_3d_slam$'                 # 有
pgrep -c -f rosiwit_slam_ros1_node                  # 1（厂商进程为 0）
rosparam list | grep /xz_3d_slam/config_file        # 有
rosservice list | grep -cE '^/(slam/mode_switch|switch_map|relocation|stop_map_operation|global_localization|finish_task|start_task|slam/dump_recorder|update_map_operation)$'   # 9
rostopic hz /slam/info                              # ~10 Hz
rostopic echo -n1 /slam/info                        # map_name / location_status
grep -a 'tracking thread scheduling' $(ls -t /tmp/[0-9a-f]*-*/xz_3d_slam-*-stdout.log | head -1) | tail -1
                                                   # 实时优先级启用时是 SCHED_FIFO prio=40; 现在应为 NOT realtime (§4.1 已撤回)
grep -a '^\[LocPerf\]' $(ls -t /tmp/[0-9a-f]*-*/xz_3d_slam-*-stdout.log | head -1) | tail -1
                                                   # 行驶中 drop_50 应为 0、age_ms_ema 远小于 100 (帧周期)
```

切图（App 通常自己会调）：

```bash
rosservice call /switch_map "{map_dir: '/opt/xzrobot/maps/1794281848635', map_name: '3AO7_XC2', \
  initial_pose: {header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, \
  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}}"
```

之后 `location_status` 需要一次正确的初始位姿（App 里给，或发 `/initialpose`）；位姿不对时会看到
`initial seed rejected: fitness=... < 0.8 -> INIT`，然后 `LOST` —— 这是**保护**，不是故障。

## 6. 回滚

```bash
F=/opt/ros/melodic/share/xz_3d_slam/launch/xz_3d_slam.launch
sudo mv $F.bak_vendor $F
sudo systemctl restart xzrobot
# 需要时再恢复 robot_monitor 二进制（见 §3）
```

## 6.5 假定位（"明明是错的说成功"）—— 2026-11-21 现场

**现象**：`/slam/info` 报 `location_status=0`(LOCALIZED)、`matching≈0.80`，但位姿明显是错的。

**日志证据**（`/tmp/<uuid>/xz_3d_slam-*.log`）：

```
initial seed rejected: fitness=0.775956 < 0.8 -> INIT        # App 种子被拒, 正确
[locstate] mode=LOCALIZATION st=1 matching=0.804 pos=(0.105,0.010)   # 4s 后在 0.804 处被接受
[DropProbe] fitness=0.79~0.84 correction_m=0.03 target_points=12195 accepted=1
```

**机制**：种子接受线 `global.relocation_fitness=0.80`，而种子判定只看**局部** GICP fitness
（局部子图仅 1.2 万点）。在错误位姿附近只要有可配的墙面，fitness 就能到 0.80~0.84 →
被判"定位成功"；之后局部子图围绕错误位姿裁剪，永远"自洽"，不会自己掉出来。

**处置**（已在本机执行）：

```bash
C=/opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml
sudo cp -a $C $C.bak_080
sudo sed -i 's/relocation_fitness: 0.80/relocation_fitness: 0.85/' $C   # 与厂商 th_fitness_relocalization 对齐
sudo systemctl restart xzrobot
```

结果：`location_status` 从 0 变为 **2 (LOST)** —— 弱锁被拒，界面如实显示未定位。
阈值链保持合法：`min_coverage 0.35 < lost 0.75 < credible 0.80 ≤ reloc_accept 0.85`。

**代价**：如果真实位姿也只能到 0.82 左右，会一直 LOST（宁可失败也不给错位姿）。
此时要么 App 里人工给一次初始位姿，要么把 `relocation_fitness` 降到 0.82 再观察。

**根治方向（尚未做）**：种子接受加"连续 N 帧 healthy 才报 LOCALIZED"或引入全局一致性
（scan-context 多候选 / 更大范围校验），而不是单帧局部 fitness。

## 7. 已知差异/待办

- 我们节点启动是 `startup_mode: mapping`（`config/default.yaml`）。App 切图后会变 LOCALIZATION；
  若要开机即定位，改这个参数。
- `/lio_odom`、`/slam/fusion_diag` 仍在发；`/world_cloud` 已删除（导航改订原始雷达，见
  `docs/archive/details/ros1/ros1_thread_model.md` §2）。
- 本次没跑长时间定位精度对比（需要实车走一段）；建议上机后跑 10 分钟并看
  `[locstate]` 的 `matching` 与 `location_status` 抖动。

## 8. 2026-11-22 更新（0.2.2：相对锚判据 + overlay 沉淀）

### 8.1 新增配置（`localization.submap` 与 `localization.maintainer`）

```yaml
localization:
  submap:
    anchor_min_inliers: 50     # 绝对下限(防 3 个点也当锚)
    anchor_min_ratio: 0.5      # inliers / 匹配前可见点数(dynamic_filter 之前)
    anchor_min_eig_ratio: 0.001
    anchor_patience: 5         # 支撑不足的连续 1Hz 计数 -> 进入桥接
                               # 进入阈值用 monitor.degraded_fitness(0.70);
                               # 退出用后台探测重锚 fitness_base >= monitor.credible_fitness(0.85)
  maintainer:
    persistency_unit: session  # frame|view|session|day
    persistency_hit_gain: 8    # 每个单位 +8 -> anchor 128 = 16 个会话
    persistency_anchor: 128
    persist_hits: 3            # 按 unit 计票: session => 3 个会话
    delta_min: 0.3
    novel_min_cluster: 3       # 26 邻域最小簇(按整帧扫描体素计数)
```

### 8.2 为什么改

实车窄过道整帧只有 ~176 个 0.4m 体素、inliers 最多 ~105；`anchor_min_inliers=500`
永远不可达 → overlay 不写、`session_map` 不关。改为相对可见证据后：
`inl=170/vis=172` → `anchor=OK`，`session_map` 10 帧后关闭，`novel_commits` 2~5/s。

### 8.3 新日志字段

`[quality]`（1 Hz）新增 `vis=`、`novel_votes=`、`novel_commits=`。
`[maint]`（每 100 帧）：

```
[maint] scan=3627 seen=3088 base=262 kd=71 cand=11 cluster_rej=0 votes=11 commits=11
```

- `seen`：落在已沉淀体素的点；`base`：被底图同体素挡住；`kd`：离底图 < `delta_min`；
- `cand`：候选体素；`cluster_rej`：被最小簇拒掉；`votes/commits`：本帧计票/写入。
- 排查"新结构不沉淀"：看 `cand` 是否涨、`cluster_rej` 是否吃掉、`base/kd` 是否挡住。

### 8.4 已知风险

- **`dynamic_filter` 的选择偏差**：关掉后同一帧 fitness 从 0.86 掉到 0.72。
  当前 `[quality]` 的 fitness 是在滤除后的点上算的；健康判定可能偏乐观。
- **簇阈值 3** 对稀疏雷达偏严（仿真 16 线在 3~4m 处点数密度低）；设备万集 722 更密，
  先在设备上看 `[maint] cluster_rej` 再定。
- **`persistency_cov`** 在 `w=8/会话`、`anchor=128` 下需要 **16 个会话** 才会 >0，
  前期一直是 0.000 属正常。

## 9. 2026-12-05 更新：14004361 经远程终端通道升级到 `b2c3a11`（电梯 2D 定位）

设备 14004361 连不到本机、AO3 和 192.168.31.34（IP 是 192.168.1.100 / 192.168.12.1 / 4G），
只能走 **terminal MCP**（`connect_terminal` → `send_command`）。§0 里"文件只能走 OSS"不再成立：
终端通道本身就能传文件。

### 9.1 通道用法（实测）

- 先 `stty -echo; set +o emacs; set +o vi`：不关回显时，回显会和输出交错，读不准。
- **传文件**：本机起 HTTP 服务 → 脚本运行时 `fetch` → base64 → 每行 3000 字符
  `printf '%s' '...' >> /tmp/x.b64` → 设备 `base64 -d`。约 83 ms/行，1 MB 源码包（base64 后 1.36 MB）约 40 s。
  探针实测 100~3800 字符/行内容完好；每一步都用 `md5sum` 对本地校验。
- **读大段输出**：MCP 缓冲区里输出块会重复出现，直接拼接会切碎长行。要每行带编号和校验和
  （`awk` 打 `R<行号> L<长度> S<校验和> D<数据>`），读取端按长度取数据、校验通过才收。
- **别用 `rostopic hz | grep -m1`**：会把远程终端会话挂死，要 `disconnect_terminal` 后重连。
  测频率用 `timeout -s INT 6 rostopic echo /slam/info | grep -c '^---$'`。

### 9.2 步骤

1. **先弄清设备现状**（只读）：`~/rosiwit_ws` 是 rsync 来的源码树（不是 git 仓库）。用"逐文件 md5 对 git 历史"
   的办法确定它对应哪个提交：这次是 `db06cbb` + 一处 `services.cpp` 热补丁（设备上有 `.bak_20261204_212621`）。
2. 传 HEAD 的逐文件 md5 清单，在设备上比对，确认差异**恰好**等于这两个包里上游改过的文件
   （`git diff --stat <基线> HEAD -- src/rosiwit_slam ros1_ws/src/rosiwit_slam_ros1`），没有设备本地改动才会被覆盖。
3. 备份：`tar czf ~/slam_deploy/backup_1205/src_before.tgz` + 已安装的 `default.yaml` + 三个已部署二进制。
4. 传源码包 → `tar xzf … -C ~/rosiwit_ws --exclude='__pycache__'` → 再比一次清单（应全同）。
5. 设备原生编译（同 §1），这次约 8 分钟。
6. **配置不能直接覆盖**：设备上的 `default.yaml` 是现场版，和任何提交都不一样（丢了注释 + 16 处特调）。
   做法：取回设备版 → 找最接近的提交当基线（`8238594`）→ 以 HEAD 文本为底写入 16 处现场值 →
   语义校验（合并结果 == HEAD 全部键值 + 16 处覆盖）→ 上传安装。
   （2026-12-06 起改用现场配置文件，这一步不再需要，见 §11；在设备迁移到现场配置之前仍然适用。）
7. 二进制：`sudo install … <目标>.new` 再 `sudo mv -f`（原子替换，运行中的进程不受影响），然后
   `sudo systemctl restart xzrobot`。重启后 App 自己切回原地图并定位。

### 9.3 现场特调（14004361，相对仓库默认；设备端专用，不回写仓库）

| 键 | 仓库 | 设备 |
|---|---|---|
| `localization.matcher.inlier_dist` | 0.3 | 0.4 |
| `localization.matcher.match_z_min` | 0.15 | −10.0 |
| `localization.local_map.max_keyframes` | 24 | 96 |
| `localization.local_map.radius` | 20（HEAD 已是 60） | 60 |
| `localization.maintainer.max_rmse` | 0.20 | 0.25 |
| `localization.maintainer.write_min_fitness` | 0.60 | 0.75 |
| `localization.fusion.trans_update_mode` | 0 | 1 |
| `localization.accept.mode` | 0 | 1 |
| `localization.corridor.relock_enabled` | true | false |
| `localization.submap.enabled` | true | false |
| `localization.session_map.enabled` | true | false |
| `localization.session_map.max_keyframes` | 400 | 96 |
| `localization.experimental.corridor_landmark.enabled` | false | true |
| `localization.experimental.corridor_landmark.max_offset_m` | 2.5 | 6.0 |
| `localization.experimental.corridor_landmark.search_radius_m` | 3.0 | 8.0 |
| `localization.experimental.corridor_landmark.shadow` | true | false |

### 9.4 验证结果

`/xz_3d_slam` 在、9 个服务在、`/slam/info` 约 16 Hz、启动 3 帧内 LOCALIZED（fitness 0.99）、
节点日志 0 错误、SLAM 节点约占单核 80%。

### 9.5 回滚

```bash
B=~/slam_deploy/backup_1205
sudo install -m 775 -o xzrobot -g xzrobot $B/bin/rosiwit_slam_ros1_node /opt/ros/melodic/lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node.new && sudo mv -f /opt/ros/melodic/lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node.new /opt/ros/melodic/lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node
sudo install -m 775 -o xzrobot -g xzrobot $B/bin/librosiwit_slam.so /opt/ros/melodic/lib/librosiwit_slam.so.new && sudo mv -f /opt/ros/melodic/lib/librosiwit_slam.so.new /opt/ros/melodic/lib/librosiwit_slam.so
sudo install -m 775 -o xzrobot -g xzrobot $B/bin/librosiwit_slam_ros1_lib.so /opt/ros/melodic/lib/librosiwit_slam_ros1_lib.so.new && sudo mv -f /opt/ros/melodic/lib/librosiwit_slam_ros1_lib.so.new /opt/ros/melodic/lib/librosiwit_slam_ros1_lib.so
cat $B/installed_default.yaml > /opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml
sudo systemctl restart xzrobot
```

源码树回滚：`tar xzf $B/src_before.tgz -C ~/rosiwit_ws` 后重新编译。

## 10. 2026-12-06 待部署：跟踪线程过载修复 + 调试状态话题 + 现场配置（部署包按 `93be89c` 生成，**尚未部署**）

背景与根因见 `docs/superpowers/plans/2026-12-05-tracking-overload-fix.md`：扩展建图一动车，`rt_grid` 线程拿着跟踪线程的锁
（`core_mu_`）等栅格线程、再按值拷贝整张旧图（67 MB），跟踪线程每秒只处理 28 个 IMU，里程计发散。
要部署的提交：`541d972`（基础层优先级/命名）、`da38555`（摘锁 + 跟踪线程优先 + 打爆告警日志）、`d7a914b`（发散会话不并入旧图）、
`58a6fbc`（`/slam/debug/state` + 现场配置，设计见 `docs/superpowers/specs/2026-12-06-slam-debug-state-design.md`）。
`93be89c` 是 HMI 插件，不进设备源码树；部署包按它生成，设备源码范围内的内容与 `58a6fbc` 相同。

### 10.1 动手前必须确认

**设备上没有别的会话在作业。** 2026-12-06 00:10 核实时另一个会话正在这台设备上做实机验证
（22:18 传 `5a59a02` 源码 → 22:24 编译 → 22:36 装核心库并重启节点 → 00:07 仍在写 `~/slam_deploy/verify/abs_log.txt`）。
此时替换二进制 / 重启服务会打断对方，所以这次没有部署。检查：

```bash
who; ls -lat --time-style=long-iso ~/slam_deploy/verify | head -4; pgrep -af 'catkin|cc1plus|make '   # 最近几分钟没在写、没在编译
```

### 10.2 现状（00:10 只读核实）

- 源码树 `~/rosiwit_ws` = `5a59a02`。部署包共 48 个文件。其中 33 个在 00:10 核实过：13 个 md5 与 `5a59a02` 一致，6 个新文件不存在，
  14 个只是 CRLF 行尾不同（上次部署带过去的）。后加的 15 个（`58a6fbc`）**没有在设备上核对**，解包前用 `md5_base.txt` 逐行比。
  **包叠上去正好等于 `93be89c`。**
- 已装产物：节点 + `librosiwit_slam_ros1_lib.so` = 20:01（`b2c3a11`）；`librosiwit_slam.so` = 22:36（`5a59a02`）；
  `librosiwit_common.so` = 11-20 原装。
- `devel` 里 00:10 只有 22:24 编出的 `librosiwit_slam.so`，没有节点二进制（22:24 那次只编了核心库）→ 这次是全量编译（约 15 分钟），
  **装之前先 `ls -la --time-style=long-iso` 确认 4 个产物都是这次编的**，别把旧产物装回去。
- 本次**不改 `default.yaml`**，不需要 §9.2 第 6 步的配置合并。

### 10.3 步骤

部署包在本机 `%LOCALAPPDATA%\Temp\opencode\deploy_14004361_1206\`：`deploy_93be89c.tgz`（48 个文件，md5 `2381961c430a226b44d841ae6d4b9c51`）、
`md5_base.txt`（解包前核对设备树）、`md5_head.txt`（解包后核对）、`files.txt`。传法同 §9.1（本机 HTTP → base64 → 每行 3000 字符 → `base64 -d` → `md5sum`）。

```bash
# 1) 解包前核对: 在 ~/rosiwit_ws 下逐行比 md5_base.txt。预期 same 13 / absent 6 / DIFF 14 (仅行尾)。
#    出现预期之外的差异 = 设备本地改动, 先弄清再覆盖。
# 2) 备份 (4 个已装产物 + 将被覆盖的源码)
B=~/slam_deploy/backup_1206; mkdir -p $B/bin
cp -p /opt/ros/melodic/lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node /opt/ros/melodic/lib/librosiwit_slam.so \
      /opt/ros/melodic/lib/librosiwit_slam_ros1_lib.so /opt/ros/melodic/lib/librosiwit_common.so $B/bin/
cp /opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml $B/installed_default.yaml
tar czf $B/src_before.tgz -C ~/rosiwit_ws --ignore-failed-read -T /tmp/files.txt
# 3) 传包 -> md5sum 对上 -> 解包 -> 逐文件核对 md5_head.txt (应全 OK)
tar xzf /tmp/deploy_93be89c.tgz -C ~/rosiwit_ws && (cd ~/rosiwit_ws && md5sum -c /tmp/md5_head.txt | grep -vc ': OK$')   # 应输出 0
# 4) 编译 (同 §1; 这次会重编 rosiwit_common)
# 5) 装产物: 比上次多一个 librosiwit_common.so (rosiwit_common 的 Thread 构造函数 / LaneSpec 布局变了)
D=~/rosiwit_ws/ros1_ws/devel; O=/opt/ros/melodic/lib
for p in "$D/lib/rosiwit_slam_ros1/rosiwit_slam_ros1_node:$O/rosiwit_slam_ros1/rosiwit_slam_ros1_node" \
         "$D/lib/librosiwit_slam.so:$O/librosiwit_slam.so" \
         "$D/lib/librosiwit_slam_ros1_lib.so:$O/librosiwit_slam_ros1_lib.so" \
         "$D/lib/librosiwit_common.so:$O/librosiwit_common.so"; do
  src=${p%%:*}; dst=${p##*:}
  sudo install -m 775 -o xzrobot -g xzrobot "$src" "$dst.new" && sudo mv -f "$dst.new" "$dst" || { echo "FAILED $dst"; break; }
done
sudo systemctl restart xzrobot
```

ABI 提醒：工作区里没有别的包链接 `rosiwit_common`（`rosiwit_navigation_ros1` / `rosiwit_perception_ros1` 都不用），
设备上已装的工具程序（`bag_stitch_map` / `map_cleanup` / `repair_map_grid`）也不涉及改过布局的类，所以只替换上面 4 个产物即可。
今后若有别的包链接 `rosiwit_common`，必须和它一起重编。

### 10.4 验证时看什么

| 看哪里 | 期望 |
|---|---|
| 节点启动日志 | `[slam_algo] tracking thread (slam_fe) nice=-5`；若是 `nice=0 (wanted -5: no CAP_SYS_NICE; …)` 说明节点没权限调低 nice，后台线程仍已降档 |
| 节点启动日志 `[slam_algo] config:` | 设备上还没有现场配置文件时：`site=(none) state=none applied=0 … -> effective=<安装目录里的 default.yaml>`（与部署前行为完全一样）。之后按 §11.2 加现场文件，期望 `state=applied applied=15 unknown=0 rejected=0` |
| `rostopic list \| grep slam/debug` | 有 `/slam/debug/state`，不再有 `/slam/debug/loc_stats`；`timeout -s INT 4 rostopic echo -n 1 /slam/debug/state \| head -40` 能看到带格式的 JSON |
| `ps -eLo ni,comm -p $(pgrep -f rosiwit_slam_ros1_node)` | 能看到 `slam_fe`、`rt_grid`(10)、`slam_grid`(10)、`slam_be`/`slam_be_loop`(5)、`pool_0..2`(5) |
| 扩展建图动车时 `[slam_algo] input 1s:` | `dropped_oldest+0`、`pending` 个位数；**不应出现** `TRACKING OVERLOADED` |
| 若出现 `[slam_algo] TRACKING OVERLOADED` | 这是告警日志（不上报故障码）。`core_lock_wait_ms` 大 = 还有线程占着核心锁；`busy_ms` 远大于 `cpu_ms` = 抢不到 CPU |
| 保存后 `/slam/mode_switch 0` | 不再出现 `resetCore FAILED (core busy)` |
| 里程计发散时 | 日志 `[SlamPipeline] MAPPING DIVERGED`；扩展建图保存被拒，返回 `MAP_EXTEND_SESSION_DIVERGED`，旧图不变 |
| 回放同一段录包做定位 | 定位行为与部署前一致（本次没改定位链路的算法） |

**根因是否真被修掉只有实车能证明**（回放是定位链路，复现不了建图模式）：需要在设备上再跑一次扩展建图并动车。

### 10.5 回滚

```bash
B=~/slam_deploy/backup_1206
for f in bin/rosiwit_slam_ros1_node:rosiwit_slam_ros1/rosiwit_slam_ros1_node bin/librosiwit_slam.so:librosiwit_slam.so \
         bin/librosiwit_slam_ros1_lib.so:librosiwit_slam_ros1_lib.so bin/librosiwit_common.so:librosiwit_common.so; do
  sudo install -m 775 -o xzrobot -g xzrobot $B/${f%%:*} /opt/ros/melodic/lib/${f##*:}.new && sudo mv -f /opt/ros/melodic/lib/${f##*:}.new /opt/ros/melodic/lib/${f##*:}
done
cat $B/installed_default.yaml > /opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml
sudo systemctl restart xzrobot
```

源码树回滚：`tar xzf $B/src_before.tgz -C ~/rosiwit_ws` 后重新编译。

## 11. 2026-12-06 现场配置：机器自带的覆盖文件（随机器走，不随版本刷掉；**2026-12-07 起 14003AO3 已启用，见 §12**）

设计见 `docs/superpowers/specs/2026-12-06-slam-debug-state-design.md` 第二节。

### 11.1 机制

- 包里的 `default.yaml` 是**出厂默认**，升级时原样覆盖，不再手工合并。
- 机器自己的调参放 `/opt/xzrobot/config/rosiwit_slam/` 下的 **`config.yaml` / `config.yml` / `config.json` 任选一个**
  （按此顺序取第一个存在的，同时有多个时其余的只提示、不应用）。YAML 和 JSON 都行。参数 `~site_config` 可指到别的文件或目录，设为空串 = 不用。
- 启动时：出厂默认 ⊕ 现场配置（深合并；数组整体替换）→ 写到 `/dev/shm/rosiwit_slam/config.effective.<pid>.yaml` →
  核心和接口层都读这一份。没有现场文件时不生成文件，行为与以前完全相同。
- 出厂默认里没有的键：照常写入，但 WARN 提示可能有拼写错误。类型不相容的键（按读取方的转换规则读不成出厂值的类型）：
  **不应用**，保留出厂值，ERROR。现场文件写坏了：节点照常启动、用出厂默认、ERROR。
- **节点不会因为配置有问题而拒绝启动**，所以升级后必须看一眼启动日志里的 `applied=`：

```
[slam_algo] config: factory=<出厂默认> | site=<现场文件|(none)> state=applied|none|INVALID applied=15 unknown=0 rejected=0 -> effective=<实际读的文件>
```

  同样的信息在 `/slam/debug/state` 的 `config` 段里（HMI 的「SLAM 状态」卡片会显示）。

### 11.2 14004361 迁移步骤（未执行；设备上有别的会话在作业时不要做）

候选文件：本机 `%LOCALAPPDATA%\Temp\opencode\deploy_14004361_1206\config.json`（15 项；`local_map.radius` 已与出厂默认相同，
不在其中；上游已删的 `absolute.max_trans` 没写）。它由"设备现装配置的副本（`b2c3a11` 部署时）vs 出厂默认 (HEAD)"比对生成，
**上线前要和设备上此刻的实际文件重新核对**（另一个会话 22:36 之后可能改过安装目录里的 `default.yaml`）。

```bash
# 1) 取回设备现装的 default.yaml, 和要部署版本的出厂默认做语义比对, 生成并自检 config.json
#    (本机 WSL: deploy_14004361_1206/gen_site_config.sh <出厂默认所在的提交>; 脚本会打印 15 项覆盖和自检结果)
# 2) 传到设备 (终端通道, 同 §9.1):
sudo mkdir -p /opt/xzrobot/config/rosiwit_slam
sudo install -m 644 -o xzrobot -g xzrobot /tmp/config.json /opt/xzrobot/config/rosiwit_slam/config.json
python -m json.tool /opt/xzrobot/config/rosiwit_slam/config.json > /dev/null && echo json_ok   # 设备上是 python2: 语法检查
# 3) 先不动安装目录里的 default.yaml (现场配置叠在它上面结果不变), 重启后核对:
sudo systemctl restart xzrobot
grep -a '\[slam_algo\] config:' /tmp/*/<uuid>/xz_3d_slam-23-stdout.log | tail -1     # 期望: state=applied applied=15 unknown=0 rejected=0
# 4) 核对无误后, 把安装目录里的 default.yaml 换回出厂默认 (从部署包 / git show <提交>:ros1_ws/src/rosiwit_slam_ros1/config/default.yaml),
#    再重启, 再核对一次 applied=15, 并确认定位行为与迁移前一致
```

之后升级不再需要 §9.2 第 6 步的配置三方合并：部署 = 出厂 `default.yaml` 原样覆盖 + 现场文件不动。回滚 = 把现场文件改个名字。

### 11.3 部署包已按最终提交重新生成

部署包 `deploy_93be89c.tgz`（§10.3）已包含跟踪线程过载修复、调试状态话题和现场配置三部分，共 48 个文件。
§10.2 里 00:10 的设备树核对只覆盖前 33 个文件，解包前要用新的 `md5_base.txt` 重新核对一遍。

## 12. 2026-12-07：14003AO3 升级到 `0.1.7+426ced8`（deb + 现场配置文件首次启用）

**升级前**：设备没装过 deb，SLAM 是 12-03 用 `~/rosiwit_ws` 原生编译后手工替换的 `build_1203f`；厂商 launch 10-20 已换成我们的节点
（`xz_3d_slam.launch:35` → `pkg="rosiwit_slam_ros1"`）；安装目录的 `default.yaml` 是 2026-11-03 的现场版（462 行）+ 12-03 的阈值编辑，
不是任何一版出厂默认。升级前定位正常（`[quality] state=LOCALIZED fitness 0.97 inl≈800`）。

**现场参数迁移**：设备现装 `default.yaml` 与目标提交 `426ced81` 的出厂默认做语义比对，31 个键不同，逐项核对后全部按现场值写进
`/opt/xzrobot/config/rosiwit_slam/config.json`（现场配置机制第一次在设备上真正启用；出厂 `default.yaml` 由 deb 原样覆盖）。

- 明确的现场调参：`localization.pipeline.matcher gicp`、`matcher.max_correspondence_dist 2.5`、`voxel_resolution 0.4`、
  `dynamic_filter true`、`transformation_epsilon 1e-6`、`planar.mode none`、`accept.mode 1`、`accept.min_coverage 0.35`、
  `monitor.lost_patience 100`、`motion_prior.use_odom true`、`local_map.cache_move 0.5`、`global.fpfh_*`、`retry_interval 45`、
  `maintainer.*`、`absolute.enabled false`；`mapping.frontend.acc_noise/gyro_noise 0.002`、`*_bias_random_walk 0.0001`、
  `imu_init_samples 400`、`dynamic_removal true`、`grid.max_range 30`、`grid.post_pipeline +dilate`。
- 11-03 之后没再跟过的旧出厂值同样按现场值保留（不改变行为）：`local_map.max_keyframes 15`（工厂 24）、
  `loop_closure.icp_fitness_thresh 1.0`（工厂 0.5）。现场对比后要不要跟到新出厂值，另定。
- 设备现装文件里 21 个上游已删的键没有写进现场配置（`global.pipeline` / `pipeline_mode` / `slam_algorithm`、
  `global.map.resolution`、`localization.absolute.max_trans`、`fusion.*` 旧门控、`global.reloc_accept_score`、
  `maintainer.autosave_frames`、`pose_fusion`、`bbs_mount_r`）。启动模式由 launch 的 `slam_init_type` 决定（重启后 = `free`，
  App 自动切回 `Ttt` 地图定位），`global.pipeline_mode: mapping` 不再起作用。
- 迁移前的文件：设备 `~/slam_deploy/backup_1207_ao3/installed_default.yaml`；本机 `ao3_deploy/upload/ao3_yaml_before.yaml`
  （md5 `35d5ec3610808a5474a19e73ff780a16`）。现场配置原样存在仓库 `dist/site_config_14003AO3.json`
  （md5 `c8cbe053b23341a714fbbeec7156b473`，31 个键；设备上的 `/opt/xzrobot/config/rosiwit_slam/config.json` 与它相同）。

**步骤**（设备与开发机同在 192.168.21.0/24，用本机 HTTP 直接传，替代 §9.1 的终端 base64）：

```bash
# 本机: 临时文件服务 (GET 下载 / PUT 上传; 脚本见 ao3_deploy/file_xfer_server.py)
python file_xfer_server.py <dir> 8123
# 设备:
curl -sS -o /tmp/ao3_slam.deb http://192.168.21.234:8123/ao3_slam.deb
md5sum /tmp/ao3_slam.deb                  # de10785b1c650523893e039d66fe101e
sudo mkdir -p /opt/xzrobot/config/rosiwit_slam
sudo install -m 644 -o xzrobot -g xzrobot /tmp/ao3_slam_config.json /opt/xzrobot/config/rosiwit_slam/config.json
sudo DEBIAN_FRONTEND=noninteractive dpkg -i /tmp/ao3_slam.deb
sudo systemctl restart xzrobot
```

**备份**：`~/slam_deploy/backup_1207_ao3/`——节点 + `librosiwit_slam.so` + `librosiwit_slam_ros1_lib.so` + `librosiwit_common.so` +
`libfast_gicp.so`、`installed_default.yaml`、`share_before.tgz`（49 KB）。

**验证（2026-12-07 15:36–15:40）**：

| 看哪里 | 结果 |
|---|---|
| `dpkg -l` | `rosiwit-slam-ros1 0.1.7+426ced8`，`dpkg -i` 无依赖问题 |
| 启动 `[slam_algo] config:` | `site=/opt/xzrobot/config/rosiwit_slam/config.json state=applied applied=31 unknown=0 rejected=0` |
| `[compat] core yaml` | `/dev/shm/rosiwit_slam/config.effective.25549.yaml`；文件里 `matcher: gicp`、`acc_noise 0.002`、`max_range 30`、`max_keyframes 15`、`odom_mode fuse`、`genz_p2p_cov_scale 0.05`、`ground_follow_z false` |
| `[LocPipeline]` | `matcher=gicp ... accept_mode=1`（现场值生效，不是出厂 fast_gicp / accept_mode 0） |
| 节点/服务/话题 | `/xz_3d_slam` 在、9 个服务、`/slam/info` 16 Hz、新增 `/slam/debug/state`（`site_state: applied`、`overrides_applied: 31`） |
| 定位 | `[quality] state=LOCALIZED fitness 0.975–0.978 inl≈780`；`[locstate]` 10 s 内位姿抖动 < 1 cm；map `Ttt` 由 App 自动切回 |
| 实时性 | `TRACKING OVERLOADED=0`、`dropped_frames=0`、积压 3/4 |
| 其他 | `robot_move_base` 正常；`tracking thread scheduling: NOT realtime`（§4.1 的 drop-in 本来就没装，与升级前一致） |

**回滚**（回到 12-03 的二进制 + 旧配置；不删 deb，`dpkg -l` 会暂时仍显示 0.1.7）：

```bash
B=~/slam_deploy/backup_1207_ao3
for f in rosiwit_slam_ros1/rosiwit_slam_ros1_node:rosiwit_slam_ros1/rosiwit_slam_ros1_node \
         librosiwit_slam.so:librosiwit_slam.so librosiwit_slam_ros1_lib.so:librosiwit_slam_ros1_lib.so \
         librosiwit_common.so:librosiwit_common.so libfast_gicp.so:libfast_gicp.so; do
  sudo install -m 775 -o xzrobot -g xzrobot $B/bin/${f%%:*} /opt/ros/melodic/lib/${f##*:}.new && \
    sudo mv -f /opt/ros/melodic/lib/${f##*:}.new /opt/ros/melodic/lib/${f##*:}
done
cat $B/installed_default.yaml > /opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml
sudo mv /opt/xzrobot/config/rosiwit_slam/config.json \
        /opt/xzrobot/config/rosiwit_slam/config.json.disabled_1207   # 12-03 的二进制不读它, 留着也无害
sudo systemctl restart xzrobot
```

彻底移回厂商/旧包：`sudo dpkg -r rosiwit-slam-ros1` 会把 `/opt/ros/melodic/lib/rosiwit_slam_ros1/` 和 share 里的包文件一起删掉，
必须先有别的节点可用（vendor launch 备份是 `xz_3d_slam.launch.rosiwit_bak_20261020`），不要单独 `dpkg -r`。

## 13. 2026-12-07：navi_cmd=3 多段执行 + LQR 贴线（14003AO3 已装）

**问题**（见 §12 之后的排查）：5L 任务 path.json 有 3 段（延边 17.66 m / 内部 58.71 m / 收尾 3.93 m），
旧节点只跟第 0 段就回 `result=1`，app 显示“任务完成”；速度被 `max_velocity_x=0.30` 收敛；
LQR 横向/航向误差取 0.45 m 前视点、曲率用 ±4 点（按 5–6 cm 点距设计），现场路径 2.1 cm 点距，
曲率/切线噪声变成车身左右摆（bag：`/cmd_vel` 角速度 3 s 峰峰值中位 0.19 rad/s；SLAM 位姿高频残差仅 5.7 mm）。

**改动**（源码在仓库）：
- `rosiwit_navigation_ros1_node.cpp`：`navi_cmd=3` 按厂商语义跑完 `path` 的所有段；
  段间用现有全局规划器规划到下一段起点（目标朝向 = 下一段切线），拼成一条 FOLLOW_PATH；
  只有最后一段完成才 `result=1`；`execution_path_segment_index` 为当前段；取消/失败清队列。
  段起点的朝向/接头去重在 `src/follow_path_sequence.h`（纯逻辑，有单测）。
- `lqr_controller`：横向/航向误差改最近点，切线/曲率改弧长窗口（`lqr_tangent_window_m=0.15`、
  `lqr_curvature_window_m=0.40`），kappa 一阶低通 `lqr_kappa_filter=0.5`；可选
  `lqr_path_smooth_window_m`（默认 0，内部弓字有折返先不开）。
- `config/default.yaml`：`max_velocity_x 0.50`、`movebase_default_speed 0.50`；
  **保留设备原有的** `controller_name: lqr`、`voxel_cloud_topic: /world_cloud`。

**离线 A/B（5L seg0 仿真）**：0.3 m/s 航向 3s 峰峰值 10.4°→6.7°、横向 p95 16.7→6.3 cm；
0.5 m/s 14.7°→7.4°、18.9→9.2 cm。0.8 m/s 未放开（航向 0.65 rad/s、直道 12 cm）。

**构建/安装**（设备原生；`BUILD_SHARED_LIBS=ON`，要同时装 .so）：
```bash
cd ~/rosiwit_ws/ros1_ws && catkin_make --pkg rosiwit_navigation_ros1 -j2
D=~/rosiwit_ws/ros1_ws/devel
sudo install -m 775 -o xzrobot -g xzrobot $D/lib/rosiwit_navigation_ros1/rosiwit_navigation_ros1_node \
  /opt/ros/melodic/lib/rosiwit_navigation_ros1/rosiwit_navigation_ros1_node.new
sudo mv -f .../rosiwit_navigation_ros1_node.new .../rosiwit_navigation_ros1_node
sudo install -m 775 -o xzrobot -g xzrobot $D/lib/librosiwit_navigation.so /opt/ros/melodic/lib/librosiwit_navigation.so.new
sudo mv -f /opt/ros/melodic/lib/librosiwit_navigation.so.new /opt/ros/melodic/lib/librosiwit_navigation.so
sudo install -m 644 -o xzrobot -g xzrobot ~/rosiwit_ws/ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml \
  /opt/ros/melodic/share/rosiwit_navigation_ros1/config/default.yaml
source /opt/ros/melodic/setup.bash
rosparam load /opt/ros/melodic/share/rosiwit_navigation_ros1/config/default.yaml /robot_move_base
pkill -f 'rosiwit_navigation_ros1/rosiwit_navigation_ros1_node'   # roslaunch respawn=true, 2s
```
⚠ 只 kill 节点 respawn 时，roslaunch 不会重新执行 `<rosparam load>`；参数仍是 15:36 的旧值，
必须先 `rosparam load`（或整机 `systemctl restart xzrobot`）。验证：
`rosparam get /robot_move_base/max_velocity_x` = 0.50、`lqr_tangent_window_m` = 0.15；
`strings 节点 | grep FAILED_SEGMENT_PLAN` 非空；SLAM 仍 LOCALIZED。

**备份/回滚**：`~/slam_deploy/backup_1207_nav/`（旧节点、`librosiwit_navigation.so`、`installed_default.yaml`、`src_default.yaml`）。
回滚：把这两个文件 `install ... .new && mv -f` 回去 + 恢复 `default.yaml` + `rosparam load` + kill 节点。

**待验证（现场跑一条 5L 任务）**：三段全部执行、`result=1` 段号=2、用时约 3.5–4 min、
无 nav ERROR/过载；bag 里 `/cmd_vel` 航向摆动和贴线误差按上面的指标复核。

## 14. 2026-12-07 追加：最高 1.2 m/s（驱动 + 速度剖面）

现场要求最高 1.2 m/s。**只改导航没用**：驱动 `/opt/xzrobot/configs/driver_calib.yaml` 的
`MaxXVel: 0.5` 会把 cmd_vel 压到 0.5（`MaxXAcc: 1.2`、`MaxWAcc: 1.0`）。

**驱动**（先备份，再改主配置；`xzrobot_chassis.launch` 只读 `/opt/xzrobot/configs/driver_calib.yaml`）：
```bash
B=~/slam_deploy/backup_1207_nav
cp -p /opt/xzrobot/configs/driver_calib.yaml $B/driver_calib.yaml
sudo sed -i 's/^MaxXVel:.*/MaxXVel: 1.2/' /opt/xzrobot/configs/driver_calib.yaml
# 同步两份 share 副本 (别的 launch/标定工具可能读)
sudo sed -i 's/^MaxXVel:.*/MaxXVel: 1.2/' /opt/ros/melodic/share/xzrobot_chassis/driver_calib.yaml \
    /opt/ros/melodic/share/chassis/driver_calib.yaml
source /opt/ros/melodic/setup.bash
rosparam set /xzrobot_driver/MaxXVel 1.2    # respawn 读参数服务器
```
只 kill 驱动节点 respawn 时 roslaunch 不会重跑 `<rosparam file>`，所以要么 `rosparam set` + kill，
要么整机 `sudo systemctl restart xzrobot`（更干净，SLAM 会重启一次）。

**导航**（`max_velocity_x: 1.2`、`max_velocity_theta: 1.0`、`max_accel_x/theta: 0.8/0.8`、
`movebase_default_speed: 1.2`、`velocity_shaper_jerk_v/w: 4/8`、`lqr_lat_accel: 0.8`、
`path_max_lat_accel: 0.8`、`safety_brake_decel: 1.0`、`safety_reaction_time: 0.2`、
`safety_stop_margin: 0.15`、`clearance_brake_decel: 1.0`）：
- `beginFollowPath`/`applyPlanningResult` 用 `parameterizeTrajectory` 生成速度剖面
  （弧长窗口曲率 + `v<=w_max/kappa` + 前向/后向加减速 + 3 点平滑），写回 `velocity_x`；LQR 跟随 `|velocity_x|`。
- 末端/段末减速改用**沿路径剩余弧长**（闭环路径的起点就在终点旁边；用直线距离会把起步
  速度压到 0.06，实测起步 3.8 s 才到 0.3 m/s；现在 0.7 s 到 1.0）。
- 最近点搜索前向窗口保持 2.5 m（曾缩到 0.5 m 试图防 U 形掉头切到下一车道，但现场
  在内部 U 形掉头出现 **v=0、w=-1.5 原地转 530°**：窗口太小 idx 卡住，横向反馈把角速度
  打满。已回退 2.5 m，并在 LQR 加低速保护：`v<0.1` 时 |w|≤0.55，防止原地打转）。
- 低速保护 `v<0.1 -> |w|<=0.55`；`max_velocity_theta` 保持 1.0（1.5 会放大打转）。
- 前馈曲率只预瞄 `lqr_feedforward_preview_m: 0.25`（不要用 `v*lookahead_time`，1.2 时会切弯 30cm+）。
- `lqr_lat_accel: 0.8`、`path_max_lat_accel: 0.8`。
- app 请求速度现在被尊重（`min(action_speed_, max)`）：navi_cmd=1 的 0.8 不会被抬到 1.2；
  沿路径（vel=0）用 `movebase_default_speed` = 1.2。

**离线（5L seg0）**：0.5 → 40.4 s/6.2 cm；0.8 → 29.1 s/6.7 cm；**1.2 → 21.3 s / 0.820 m/s / 10.3 cm**
（保守版：max_w 1.0 / accel 0.8 / jerk 4；起步修正后 1.2 s 到 1.0；原版 0.3 是 75.7 s/16.7 cm）。
弯道/U 形掉头自动降到 0.4–0.6，直线才到 1.2。
转弯/直行衔接：旧版弯道台阶速度 + 加速度从 +a 瞬跳 -a（现场 0.5 版反馈“生硬”）；
新版速度剖面（前后向加减速 + 3 点平滑）+ 速度整形 jerk 限制（6/8）。

**安全**：`safety_brake_decel` 先按 1.0（动态 stop 区在 1.2 m/s 约 1.1 m 前）；
第一次 1.2 必须有人守着急停；有条件先做一次实车制动测试（1.2 → 0），按实测改 `safety_brake_decel`。
回滚：`cp $B/driver_calib.yaml /opt/xzrobot/configs/driver_calib.yaml` + `rosparam set MaxXVel 0.5` +
恢复上一版导航（§13 的备份）+ 重启。

### 14.2 路径控制器切换 nav2 RPP（2026-12-07 19:00，20:00 修复）

`path_controller_name: "rpp"`（单点导航仍 `controller_name: "lqr"`）；`door_lane_enabled: false`
（内部 U 形会被窄口逻辑误判）；`rotate_to_heading_min_angle: 0.3925`（nav2 默认，0.10 会频繁原地转）。
`beginFollowPath` 现在把速度剖面同时 `setPath` + `setTrajectory`，RPP 用它做速度前馈。
RPP 的 `isGoalReached` 加了 `idx_+3 >= size`（闭环路径起点=终点，否则第一步就判到达）。

**19:31 实车 seg1 “不沿路径走”**：按 path.json 三段单调匹配，seg0 横向 4–8 cm（很好），
seg1 却到 1.2 m。原因是 `updateProgress` 取“最近顶点”，切内角时索引滞后 2–3 m，
速度前馈一直按直道给 1.2 m/s → 0.40 m 半径掉头实际用 0.6–1.0 m/s 冲进去 → 切弯。
之前离线 15.8 cm 是用控制器自身 idx 量误差，idx 滞后会把误差量小，不可信。

**20:00 修复**：
- `updateProgress` 改为**线段投影**（准确沿路径弧长，单调前进，cut 内角不滞后）；
- `computeSpeedLimits()` 预计算每点 `min(vmax, sqrt(a_lat/κ), w_max/κ)` + 反向可达性积分；
  `speedLimitAhead(v*0.2 + v²/2a + 0.2)` 取制动距离内最低速 → **进弯前就减速**；
- 保留 `L=|v|*1.5` 与航向偏差调速。

离线 5L @1.2（20 Hz + 100 ms；10 Hz + 200 ms 同样）：延边 25.3 s/0.69 m/s/4 cm；
内部 98.1 s/0.59 m/s/**2 cm（p95 10 cm，max 11 cm）**；角加速度 0.6–1.2 都稳定；
RPP 单测 3/3。完整任务预计 ~2:15–2:30。切回 LQR：`path_controller_name: "lqr"` + `rosparam load`。

若现场稳定且要更快：**一次只动一个** —— 先把 `max_velocity_theta 1.0→1.2`
（驱动实测能到 ~1.16 rad/s，掉头速度随之上到 ~0.48），再考虑
`regulated_linear_scaling_min_radius 0.9→0.6`（减少掉头额外降速）。每次短程复核。

**20:25 二次修复（20:09 实车仍切弯）**：逐拍对比指令/底盘发现掉头时
`v=0.20, w=1.00` → 转弯半径 0.20 m，而路径掉头半径 0.40 m，车切到弯内侧再甩出。
原因是“航向偏差调速”在弯里又压了一次（0.40→0.20）。修复：
- 弯里（`v_preview < 0.95*vmax`）不再叠航向调速，半径 = 路径半径；
- 曲率限速改为 `0.85*w_max/κ`，半径仍 = 1/κ，但 w 留 15% 修正余量；
- 用底盘当前 (v,w) 把控制位姿前推 0.12s，补偿实测 0.16s 的 `cmd_vel→odom` 时延。

离线：延边 26.1s/3.8cm；内部 87.0s/**3cm(p95 9cm, max 11cm)**；单测 3/3；
设备 `.so 8e094cc7`。

## 15. 导航后端配置切换（new / legacy，2026-12-08）

现场要求「不改代码、通过配置切回原厂节点」。现在导航节点由
/opt/ros/melodic/share/robot_movebase/launch/xz_robot_movebase.launch 里的

av_backend 参数选择，默认值来自环境变量 NAV_BACKEND：

| 值 | 运行的节点 | 说明 |
|---|---|---|
| 
ew | osiwit_navigation_ros1_node | 新栈（RPP/TEB，当前贴线稳定版） |
| legacy | obot_movebase（原厂） | 真 TEB + 全局规划 + 避障，最高 0.8 |

切换（**不用改 launch**）：

``bash
# 切原厂节点
echo 'NAV_BACKEND=legacy' | sudo tee /opt/xzrobot/configs/nav_backend.env
sudo systemctl daemon-reload && sudo systemctl restart xzrobot

# 切回新节点
echo 'NAV_BACKEND=new' | sudo tee /opt/xzrobot/configs/nav_backend.env
sudo systemctl daemon-reload && sudo systemctl restart xzrobot
``

环境变量通过 systemd drop-in
/etc/systemd/system/xzrobot.service.d/20-nav-backend.conf
（EnvironmentFile=-/opt/xzrobot/configs/nav_backend.env）注入，
xzrobot-start 继承后 roslaunch 用 $(optenv NAV_BACKEND new) 读取。

注意：ROS1 的 $(env VAR) **不支持默认值**，必须用 $(optenv VAR default)，
否则会 Invalid <arg> tag 并让 xzrobot_start.py 在 movebase 这一步抛异常，
后面的 SLAM/驱动也不会启动（2026-12-08 踩过）。

仓库留档：docs/runbooks/deploy/xz_robot_movebase.launch、docs/runbooks/deploy/switch_nav_backend.sh。
切到 legacy 后验证：pgrep -af robot_move_base 指向
/opt/ros/melodic/lib/robot_movebase/robot_move_base，且
osparam get /robot_move_base/use_teb_planner = true、max_v = 0.8。
## 16. 新节点路径避障（RPP + 横向绕行，2026-12-07 22:00）

path_avoidance: true（RPP）：前方 1.5m 内路径被 lethal 挡住时，在
void_max_offset 处选左/右能过的一侧，按 0.4/0.6/0.8 选最小可行偏移，
绕行时限速到  .55*max_v，通过后保持 2s 再回原线。

- 代码：pp_controller.cpp 的 pathBlockedAhead() + computeVelocityCommand()；
- 参数：path_avoidance / avoid_max_offset / avoid_trigger_dist / avoid_rate；
- 离线：0.4m 方块 + 0.9x0.6 车体，min 距中心 0.51–0.59m（碰撞边界 0.5m），能回线；
- 局限：反应式、只处理前方阻挡，不做移动目标预测。

切回老节点已停用（NAV_BACKEND=new）；老节点仅作参考，不再运行。

## 17. 建图配置键名对齐：升级注意（2026-12-10，**已提交、尚未部署**）

建图侧同一个意思的键改成与定位侧同名（两边仍分别配置，定位侧这次一个键都没动）。核心**不再读旧键、不做回退**。
设计与实施记录：`docs/superpowers/specs/2026-12-10-config-naming-align-design.md`；
实施计划与逐任务提交：`docs/superpowers/plans/2026-12-10-config-naming-align.md`。
包含它的提交（`master`；未出包、未部署）：`1b7d46eb` `1c546b12` `8dec3d69` `e267e838` `c3279f89` `820e3fd7` `7208dab6` `565ea3fd`，
以及整条分支审查后的修复 `b7d62b83` `b80437d4` `8a21ec32`。
ROS1 与 ROS2 两侧都改了；本节只讲 ROS1 设备。

### 17.1 键名对照

| 旧键（不再读） | 新键（`mapping.frontend.` 下） | 说明 |
|---|---|---|
| `planar_lock_enable: true`（+ `planar_lock_roll_pitch`） | `planar.mode: lock_zrp` | 锁 z + roll/pitch，地面在 z=0 |
| `ground_follow_z: true` | `planar.mode: ground_plane` | 跟地面走，保留坡度 |
| 两个开关都是关的 | `planar.mode: none` | 不约束。手持建图配 `map_manager.ground_posegraph_enable: true` |
| `planar_lock_z`（IMU 的绝对世界 z） | （删；高度改由 TF 推导）要让 footprint 高于/低于地面才写 `planar.z` | 旧值 = 新的 `z + sensor_height`，而实机的 `sensor_height` 会被 TF 覆盖 |
| 根节点 / `global.input` / `mapping.frontend` 的 `init_z` | `planar.sensor_height` | 传感器（IMU body）离地高度 |
| `imu_init_samples`（别名 `imu_init_num`） | `imu_calib_samples` | 值不变 |
| `wheel_min_span` / `wheel_max_span` | `odom_vel_min_span` / `odom_vel_max_span` | 值不变 |

旧键留在配置里不报错，但**不再生效（按出厂值走）**，启动日志每个旧键一条
`[FastLio2 Config] WARN: 旧键 '...' 已废弃, 不读取; 改用 ...`。

### 17.2 升级前：逐台核对现场配置

现场配置 `/opt/xzrobot/config/rosiwit_slam/config.{json,yaml}` 里如果有左列的键，按上表处理后再升级：

```bash
grep -nE 'planar_lock|ground_follow_z|init_z|imu_init_samples|imu_init_num|wheel_min_span|wheel_max_span' \
    /opt/xzrobot/config/rosiwit_slam/config.*
```

2026-12-10 只读巡查（只看正在生效的 `config.*`，不含备份文件）：

| 设备 | 现场配置里的旧键 | 升级时要做什么 |
|---|---|---|
| 14003AO3 | `imu_init_samples: 400`（`config.json`） | 改成 `imu_calib_samples: 400`，否则升级后回到出厂的 100 |
| 14003AO7 | `planar_lock_enable: true`、`planar_lock_z: 0.0`（`config.yaml`） | 删掉这两行：出厂建图已是 `lock_zrp`，高度由 TF 推导 |
| 14003BP6 | 无 | 不用改（`localization.planar.mode: none` 是定位的键，这次不动） |
| 14004361 / 14004861 | 没有现场配置文件 | 不用改 |

- `planar_lock_*` / `ground_follow_z` 是**建图**的键，别和定位的 `localization.planar.mode` 弄混。
- 现场配置里如果写过 `planar_lock_z`（IMU 的绝对世界 z）：一般直接删，高度由 TF 给。它等于新键的
  `z + sensor_height`，而实机的 `sensor_height` 会被 TF 覆盖 —— 想要的 footprint 高度 = 旧值 − TF 高度，
  不为 0 时才写 `planar.z`。
- 14003AO7 那两条在旧版本下的效果正是这次要修的问题：`planar_lock_z: 0.0` 等于把 IMU 锁在 z=0、地面建在
  −安装高度。

### 17.3 建图默认变成 `lock_zrp`：高度由 TF 推导，不用填

- 出厂 `default.yaml`：`mapping.frontend.planar: {mode: lock_zrp, z: 0.0, sensor_height: 0.0}`。
  传感器离地高度是安装外参的一部分，ROS 层按 TF（`base_footprint` ← 雷达；帧名 = 启动参数
  `base_frame` / `lidar_frame`，默认 `base_footprint` / `lidar`）推导后写进核心读的那份配置。
- 升级后核对启动日志：
  - `[planar] sensor_height=1.044 (TF base_footprint<-lidar) -> mapping.frontend.planar.sensor_height`
    （BP6 实测 1.044）；
  - 紧接着的 `[compat] core yaml = /dev/shm/rosiwit_slam/config.effective.<pid>.yaml` 是核心实际读的文件，
    里面 `mapping.frontend.planar.sensor_height` 就是这个高度。
- 日志是 `sensor_height=config (TF ... unavailable)`：启动时没拿到 TF 高度。此时**节点照常启动、定位不受影响**，
  建图打一条 `[FastLio2 Config] WARN: ... 按 none 处理` 后按 `none`（和升级前一样不锁地面）。
  要锁地面：修好 TF，或在建图配置里给 `mapping.frontend.planar.sensor_height`，然后重启节点。
- 另外两种也是"不注入、建图按 none"：
  - `sensor_height=config (TF 里没有 base_footprint 帧; "base_link + 0.07" 的回退估算不是 TF, 不当作离地高度)`：
    URDF 里没有 `base_footprint` 帧。位姿换算仍沿用那个 7 cm 的估算（输入/输出互逆，自洽），但它不当作离地高度。
    要锁地面就在 URDF 里补上 `base_footprint`，或改启动参数 `base_frame` 指向实际的 footprint 帧。
  - `config (TF ... 给出的高度 ... 不可用 (要在 0.05 ~ 5 m 之间), 不注入)`：TF 给出的高度小得不真实或离谱
    （URDF 把雷达画在底盘上 / 帧接错）。
- 高度只在节点**启动时**推导一次（之后切建图重建核心，读的还是启动时写的那份配置）：TF 要在 SLAM 节点起来之前
  就绪。BP6 整栈重启实测：`robot_state_publisher` 比 SLAM 早约 6 s 起，SLAM 构造时 TF 已在。
- 现有地图不用重扫，但只有升级后**新建**的图地面才在 z=0。旧图（地面不在 0）的站点，定位继续用现场配置里的
  `localization.planar.mode: none`；重建地图后再切回 `lock_zrp`。
- 有坡道的站点：建图、定位分别把 `planar.mode` 改成 `ground_plane`（两边各自改）。

### 17.4 回滚

只回滚二进制和出厂 `default.yaml` 即可：新键旧二进制不认识（按代码默认值走），不会报错。但回滚前把 17.2 里
改过名的现场配置改回去（或删掉这几个键），否则现场调参在旧版本上同样不生效。
