# debug_hmi

调试 rosiwit SLAM 机器人的浏览器前端：状态面板 + Three.js 三维视图 + RViz 风格动态话题显示。
Vue 3 + TypeScript + Vite + Three.js。

只有一条数据通道：

```
浏览器 ──ws(s)://…:9100──> debug_bridge（WebSocket + protobuf）
```

TF、定位状态、日志、服务调用以及所有点云 / 栅格 / 激光 / 路径话题都走这里。
厂商的 `http_bridge`（9090）保持不动，本项目不再使用 rosbridge。

## 快速开始

开发机需要 Node ≥ 18。Windows 侧如果通过 `\\wsl.localhost\...` 打开本仓库，不要在 UNC 路径下直接跑 npm
（9P 文件系统会让 esbuild 崩掉），统一用 WSL：

```bash
cd ~/rosiwit_ws/debug_hmi

# 一次性：把免 root 的 Node 装到 ~/.local/node
curl -fsSL https://npmmirror.com/mirrors/node/v18.20.4/node-v18.20.4-linux-x64.tar.xz -o /tmp/node.tar.xz
mkdir -p ~/.local && tar -xJf /tmp/node.tar.xz -C ~/.local
mv ~/.local/node-v18.20.4-linux-x64 ~/.local/node

./dev.sh install       # npm install
./dev.sh dev           # vite，监听 0.0.0.0:5173
./dev.sh test          # 解码 / TF / PCD / xzmap / 导航点 / SLAM 调试状态解析单测（不连设备）
./dev.sh bridge-test   # debug_bridge 端到端测试（demo + WebSocket + protobuf）
./dev.sh build         # vue-tsc + 生产构建
```

浏览器打开 `http://<开发机 IP>:5173/`。

### 地址配置

连接地址在顶栏左侧的胶囊里改，会存到 localStorage。也可以用 `.env.local`（已被 gitignore）：

```bash
cp .env.example .env.local
# VITE_BRIDGE_URL=wss://dev.xzrobot.com/terminal/tunnel/XZ-SC50/<SN>/127.0.0.1/9100/?token=<TOKEN>
# VITE_TUNNEL_URL=wss://…（同上，会出现在顶栏的「远程隧道」预设里）
```

远程隧道的 `?token=...` 从 terminal 页面「设备隧道」复制（默认 30 分钟有效）；
debug_hmi 会在过期前自动调用 `/api/tunnel-ticket/refresh` 续期并保守更新重连地址；
如果长时间离线导致 token 彻底过期，连接失败时重新复制即可。

## 显示模型（RViz 风格）

- **系统只自动订阅 TF**（`/tf`、`/tf_static`），用于坐标转换；其他所有话题都要在左栏手动订阅。
- 左栏分两个 tab：
  - **话题**：添加任意 ROS 话题，自动识别类型，按类型给出可用渲染方式和参数（点云/栅格/激光/路径/多边形/图像/JSON）。
  - **插件**：统一管理工具插件和话题可视化插件（常用功能、通用服务调用、设备控制、缓存/诊断、定位状态、导航状态、设备信息、资源监控等）。常用功能集成任务列表 `/task/list` 选择并开始任务 `/task/start`、返回工作站 `/nav/charge`、重定位 `/relocation`、初始位姿 `/initialpose`、导航目标点 `/move_base_simple/goal` 与地图管理；卡片支持启用/停用（话题插件等价于订阅/停订）、上移/下移调整顺序；可拖到中间画布或点「画布」投放，位置会记住。初始位姿/重定位/导航目标点在地图上点选并拖动朝向后直接弹窗确认，确认才下发。
- 底部日志面板默认也不订阅 `/rosout_agg`，点面板里的「订阅」才开始收设备日志（本机日志始终显示）。
- 显示项、颜色、频率、插件开关和画布位置都存到 localStorage，刷新后保留。

| 消息类型 | 默认渲染 | 可调参数 |
|---|---|---|
| `sensor_msgs/PointCloud2` / `PointCloud` | 点云 | 点大小、固定色/高度/强度着色、体素、点数上限、频率 |
| `nav_msgs/OccupancyGrid` | 栅格 | 频率 / 单帧抓取 |
| `sensor_msgs/LaserScan` | 激光点 | 点大小、固定/强度着色、频率（需要设备端 `debug_bridge` 转发 `intensities`） |
| `nav_msgs/Path` | 折线 | 颜色、频率 |
| `geometry_msgs/PolygonStamped` | 闭合线 | 颜色、频率 |
| `sensor_msgs/Image` / `CompressedImage` | 图像 | 频率或手动抓取；点开缩略图看大图 |
| 其它 | JSON（右栏查看） | — |

每个显示项实时显示：**速率 Hz、每帧字节、累计流量、最后更新时间、点数/格数**。
频率最低可选 **「手动」**：服务端只保持订阅和最新缓存，不自动推送，由「抓取」按钮主动要一帧。
`/map`、`/global_map` 这类大话题也建议用「手动」+「抓取」。

图像话题由服务端转成 JPEG（`Image` 支持 rgb8/bgr8/mono8/mono16/32FC1；`CompressedImage` 直接转发 jpeg/png），
前端用缩略图或点击放大显示。

面板底部显示**所有话题合计的总流量和当前总速率**（服务端按实际发送字节统计）。

## 大数据：debug_bridge

机器人侧的 [`../debug_bridge`](../debug_bridge) 是通用话题传输层，不随前端显示逻辑改动：

1. 按话题真实类型订阅（`getTopicTypes` + `roslib.message.get_message_class`）
2. 点云体素降采样（可传 `voxel`，0 = 不降采样）
3. 坐标量化成 int16 厘米
4. zlib 压缩
5. protobuf（手写 wire format，Python 2.7 无 protobuf runtime）后通过 WebSocket 推送

协议见 `../debug_bridge/proto/debug_bridge.proto`，浏览器端用 `protobufjs/light` + 生成的 JSON descriptor。

实测：

- `/map` 4300 万格 → **1.4MB zlib**，机器人生成 6.4s，隧道约 15s
- `/curr_scan_point` 约 4.6k 点 → **17KB zlib/帧**
- `/scan` LaserScan 4000 字节 ranges/帧
- `/camera_01/color/image_raw`（640×480 rgb8）→ 服务端转 JPEG **约 17~26KB/帧**
- `/detected/camera_02/image/compressed` → 直接转发原始 JPEG
- `/global_map`（设备地图 599 万点，5cm 体素）**二十多 MB zlib**

### 全局地图

`/global_map` 就是一个普通点云话题，和 `/curr_scan_point` 一样按显示项订阅 / 手动抓取。
它由 `rosiwit_slam_ros1` 的 `debug_publish` 开关控制，默认关闭：

```bash
# 设备上（xzrobot / xzyz2022!）
sudo sed -i 's/debug_publish: false/debug_publish: true/' \
  /opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml
sudo systemctl restart xzrobot
```

⚠️ **会重启整个 xzrobot bringup（SLAM/导航都会中断）**，请在机器人空闲时操作。

当前版本的 SLAM 节点只在“进模式”时尝试发一次 `/global_map`，地图还没装好时会错过。
遇到这种情况，直接在左侧加载本机 PCD 地图即可，不需要走话题。

## SLAM 调试状态

`/slam/debug/state`（`std_msgs/String`，1 Hz）是 SLAM 节点发的**带格式 JSON**，一个话题看全：
定位状态 / 位姿 / 匹配度 / 是否在长走廊 / 各功能开关的**实际生效值**（会话子图、自更新、桥接、沿廊重锁…）/
地图更新事件 / 内存，加上跟踪线程（激光-惯性里程计）上一秒的健康度和这台机器**实际生效的配置**。
它取代了原来的 `/slam/debug/loc_stats`（一行压缩 JSON，键名是缩写）。字段说明见仓库
`docs/superpowers/specs/2026-12-06-slam-debug-state-design.md`。

用「插件」里的 **SLAM 状态** 卡片看：徽章（模式 / 定位状态 / 匹配度 / 长走廊 / 跟踪线程被打爆 / 建图发散）、
位姿、开关指示、匹配度曲线（最近 3 分钟）、匹配明细、跟踪线程、生效配置，可展开原始 JSON。

同样受 SLAM 节点 `global.debug_publish` 控制（仓库默认开）；节点版本不带这个话题时卡片一直显示“等待”。

## 导航调试状态与画布叠加

`/nav/debug/state`（`std_msgs/String`，默认 2 Hz；节点参数 `nav_debug_state_topic` / `nav_debug_state_rate`）是导航节点发的带几何 JSON：
任务/规划状态、定位健康、当前路径（map 系点列）、footprint（base 系多边形）、
安全监控状态与动态 STOP/SLOWDOWN 区（map 系多边形）、覆盖清洁进度、贴边状态。

用法：
- 左栏「插件」→「导航状态」（`/nav/debug/state`）点「启用」查看状态卡片（规划器/控制器/速度/定位健康/安全计数/覆盖进度/贴边）。
- 启用后画布自动叠加：沿规划路径的半透明扫掠车道与左右边界、中间高亮的规划路径、绿色实际行驶轨迹、当前 footprint、目标点环、红色 STOP 区、黄色 SLOWDOWN/APPROACH 区。
- 停用后叠加层隐藏；数据 6 秒无更新自动隐藏，不保留假旧图。
- 离线可视化样例与 JSON 几何见 `../artifacts/nav_visual_20261227/`。

## 本地地图（PCD / xzmap）

点云显示项（`PointCloud2` / `PointCloud`）的数据源可以切换成「本地 PCD / xzmap」，
直接在卡片里选择本机文件，不需要设备端配合。

- **PCD**：支持 `ascii` / `binary` / `binary_compressed`（LZF），`intensity` 会保留（`x y z intensity` 或 `x y z i`）。
  显示项「着色」选「强度/持久度」即可按该标量上色；值全部落在 0~255 时用固定色标
  （与 overlay 的持久度 `w` 一致），超出范围时按文件 min/max 自动拉伸。
- **xzmap**：直接解析机器人定位用的关键帧地图（`kf_frame_poses` + `key_frame_points`，
  mm/mrad、关键帧局部点），按位姿变换到世界系后复用点云渲染。xzmap 只有 `x/y/z`，
  没有 intensity/normal；需要强度/法向时用同目录的 `map.pcd`。坐标是 mm 量化、
  位姿扁平（z/roll/pitch=0），不是原始 float 6-DoF 点云。

解析后限制在 120 万点（实机 xzmap 约 150 万点，会被抽稀），并按显示项写入 IndexedDB；
刷新页面自动恢复，不需要重新选择文件。

`../debug_bridge/tools/xzmap_to_pcd.py` 仍可用于离线转换、超大图或需要 `--raw` 全量点的场景：

```bash
python3 xzmap_to_pcd.py ~/Downloads/map.xzmap -o ~/Downloads/map_raw.pcd --raw
```

## 界面

- **顶栏**：连接胶囊（改地址 / 局域网 / 远程隧道 / 断开）、左右栏开关。
- **左栏**（两个 tab）
  - **话题**：选择/刷新话题，自动识别类型，添加后按类型显示可用渲染方式与参数（数据源、点大小、颜色、着色、体素、上限、频率、抓取、实时速率/流量）。
  - **插件**：统一显示所有工具与数据插件卡片；支持启用/停用、上移/下移调整顺序；拖卡片左上角 `⠿` 到画布即可浮在主视图，位置会保存；「收回」放回左栏。
- **中间三维视图**：拖动旋转、右键平移、滚轮缩放；`M` 测距、`F` 适配、`T` 顶视；
  右下角工具条（顶视/适配/跟随/测距/截图）。
- **下方日志面板**：按模块 / 等级筛选、暂停、清空、按来源静音、重复消息合并；可折叠。设备日志需要先手动订阅 `/rosout_agg`。
- **右栏**：话题速率/流量表、任意话题 JSON。

## 机器人模型

三维视图默认加载 `public/models/robot.glb`（由 `gt.glb` 优化而来：29MB → 3.5MB，约 30 万三角面 → 12 万）。
模型直接使用 GLB 自身尺寸（根节点已带毫米→米缩放，不再二次缩放），脚底对齐 `z=0`，
并绕 X 轴转 90° 让机身立起来；显示时用 `map→base_footprint` 的 z 作为地面高度，
参考网格也随之抬到该高度，避免悬空。Z 轴保持 0°（再加 180° 会让车头朝后）。

替换模型：把新的 GLB 放到 `public/models/robot.glb` 即可；如果姿态不对，改
`src/three/layers.ts` 里 `loadModel()` 的 `qx` 旋转。

## Electron 桌面端

```
electron/
├── main.cjs       # 主进程；开发加载 Vite，生产用本地 HTTP 服务加载 dist
└── preload.cjs    # 只暴露 hmiDesktop 版本信息
scripts/electron-dev.mjs
```

命令：

```bash
./dev.sh install          # 或 npm install
npm run electron:dev      # 起 127.0.0.1:5178 的 Vite + Electron
npm run electron:pack:win # 构建 Windows x64 免安装目录
```

产物：

```
release/debug_hmi-win32-x64/debug_hmi.exe
```

生产模式不直接用 `file://`，而是由主进程在本机随机端口起一个只监听 `127.0.0.1` 的静态服务，
这样 IndexedDB（地图 / 栅格缓存）、WebSocket 和 `public/models/robot.glb` 都按正常 HTTP 页面工作。
窗口大小会记录到 Electron 的 `userData`。

如果从 WSL 打包 Windows 时 Electron 下载很慢，可以先用 npm 镜像：

```bash
export ELECTRON_MIRROR=https://npmmirror.com/mirrors/electron/
npm run electron:pack:win
```

## 坐标与渲染约定

- Three.js 场景直接用 ROS 约定：**Z 轴向上**，`map` 系为世界原点。
- 机器人位姿优先 `tf: map→base_link`，回退到 `/slam/info.robot_pose`。
- 位姿显示完整的 **xyz / rpy（ZYX）**；渲染机器人时用完整四元数。
- 点云按消息 `header.frame_id` 查 TF 后放到 map 系。
- 栅格地图用 `map.info.origin` 摆放，`z=0.01`；降采样按块取最大占据值，墙线保持连续。

## 目录

```
debug_hmi/
├── src/
│   ├── ros/
│   │   ├── bridge.ts    # debug_bridge 客户端（WebSocket + protobuf）
│   │   ├── debugRos.ts  # 内置流（TF/状态/日志）到旧话题 API 的兼容层
│   │   ├── slamState.ts # /slam/debug/state 的解析（snake_case → 前端类型）
│   │   ├── proto/debug_bridge.json # 由 debug_bridge/proto 生成
│   │   ├── decode.ts    # PointCloud2 / PointCloud / OccupancyGrid / LaserScan / Path / Polygon
│   │   ├── mapFile.ts   # 标准 PCD / xzmap 解析（ascii / binary / binary_compressed / xzmap JSON）
│   │   ├── mapCache.ts  # PCD IndexedDB 缓存
│   │   ├── gridCache.ts # 栅格快照 IndexedDB 缓存
│   │   ├── tf.ts        # TF 树、lookup、四元数 → rpy
│   │   └── app.ts       # 全局状态、显示项、订阅编排、快照、服务
│   ├── three/           # SceneView / layers / gridImage
│   ├── components/      # ConnectionPill / ControlPanel / InspectorPanel
│   └── App.vue, main.ts
├── scripts/             # gen-proto.mjs / test-ros.sh / test-bridge.sh
├── tests/               # 解码/TF/PCD 单测、bridge 端到端、真机探针
└── dev.sh

debug_bridge/
├── debug_bridge.py      # ROS 侧 WebSocket + protobuf 桥（通用话题传输）
├── debug-bridge.service # systemd 单元（PartOf=xzrobot）
├── proto/               # debug_bridge.proto
├── tools/xzmap_to_pcd.py
└── README.md
```

## 已知限制

- 只支持 ROS1。
- 桥接没有鉴权，默认 `0.0.0.0:9100`；建议只走隧道/内网，必要时 `--host 127.0.0.1`。
- `/global_map` 和普通话题一样，设备不发布时就没有数据；可用本地地图（PCD / xzmap）导入作为替代。
- 超大点云（数百万点）解码和渲染会占用较多内存，建议用体素/点数上限控制。
- 位姿的 z/rpy 是 TF 真值；如果 `map→odom` 的 z 有偏移，debug_hmi 会如实显示。
