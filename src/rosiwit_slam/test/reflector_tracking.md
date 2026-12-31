# 长走廊反光贴验证

所有开关位于 `default.yaml` 的 `localization.corridor`。沿轴更新只在 `mode: legacy` 下使用。多假设模式保留原有纵向估计器。反光贴跟踪不依赖 VO，也不要求修改地图格式。

## 分组回放

对同一段录包、同一初始位姿和同一地图分别测试。记录轮速、IMU、3D 原始强度、带强度的 2D LaserScan、外参、定位输出和日志。滑移段的真值建议使用外部测距或人工标记，不能用轮速自身作真值。

| 分组 | reflector_landmark.enabled | shadow | relative_enabled | slip_guard | fingerprint.mode |
| --- | --- | --- | --- | --- | --- |
| 基线 | false | true | false | false | off |
| 默认观察 | true | true | true | true | observe |
| 仅绝对地标 | true | false | false | false | off |
| 加入相对位移 | true | false | true | false | off |
| 加入轮速降权 | true | false | true | true | off |
| 联合消歧 | true | false | true | true | apply |

联合组将 `joint_geometry` 设为 true，再切换为 false 比较重复排列处的峰值选择。只观察的来源不会改变正在应用的来源。测试单一雷达时分别关闭 `use_scan2d` 或 `use_scan3d`，先从原始消息确认强度取值范围。

## 日志和判据

- 查看 `[landmark]`。确认 `tracks`、`measured`、`wheel_ok`、`wheel`。位移单位为米，符号取决于走廊轴方向，两路符号应一致。无轮速覆盖时不允许触发降权。
- 无贴、单贴、左右交错、多高度、同侧等距各走一次。原地重复扫描、同一竖贴跨高度命中、反复看到同一张贴都不能独自形成绝对锚。等距重复而无独立几何支持时应拒绝多解。
- 正向、反向、转弯和停驻段检查静止漂移。让单个高反射物体移动，检查静止机器人是否出现位移。丢帧、时间回退和重新定位后，旧跟踪窗口不得继续使用。
- 打滑回放中先看 `slip`，再看诊断中的 `reflector_wheel_downweight`。默认每个窗口至少 0.4 秒、3 个观测帧，连续两个窗口同向超差才允许短时降权。单贴只允许抑制过大的轮速位移，单次修正最多 3 厘米。
- `absolute_used`、`relative_used` 和同一帧 `[corridor_fp] used` 至多一个为真。观察组均应为假。相对位移不能提前解除出口保护。持续确认的绝对冲突可触发原有丢定位恢复。
- 对比纵向最大误差、出口残差、误触发次数、重新定位次数和处理耗时。强度门限与速度范围需在实际机型验证。

## 地标的有效期

当前会话从可信且分离的视角学习地标。普通学习要求非退化配准、足够的匹配分数和有效的轴向精度。走廊里有独立强锚时也可学习。已有静态 `.landmarks` 时沿用只读加载。没有静态文件时，重定位或切图后需重新学习。首次进入完全退化走廊时，即使存在反光贴，也可能只有相对约束。
