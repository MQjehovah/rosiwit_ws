# TODO：长走廊尽头错误位姿不重锚（140045E5）

- 日期：2026-12-22
- 设备：140045E5
- 地图：M4车间3楼
- 状态：**未修复**；现场可先用关闭会话子图做临时验证
- 优先级：P0（会堵路/导航反复失败）

## 现象

机器人在走廊尽头停留在错误纵向位姿，长时间不重锚；导航反复二次规划失败，最后 action 结束，机器人停在走廊里堵路。

关键日志时间线：

```text
17:22:09  OPEN->BRIDGING cause=low_base_support fit=0.6597 pts=14779
17:22:44  BRIDGING->OPEN cause=probe_reanchor fitness_base=0.85
17:23:22 ~ 17:30:33
          pose≈(-349.67, -1.35), matching≈0.50~0.53, health=2
          [quality] fitness≈0.99, fitness_base≈0.50
17:29:44  重规划次数 11，规划异常导致 action 直接结束
17:30:34  CLOSED->OPEN fitness=0.963
          BRIDGING->OPEN cause=probe_reanchor fitness_base=0.958
          re-anchored to base
17:30:35  pose 修正为 (-352.07, -1.35)，沿廊约 2.4m
17:31:36  新 action 下发，机器人开始旋转、移动
```

## 根因（当前判断）

1. **会话子图/联合目标自匹配**
   - 会话子图在进走廊前已经 active（14779 点）；
   - 走廊里 `corridor_write_ok=false` 只禁止新增写入，不会让旧子图失效；
   - 总匹配 `res.fitness` 仍可高达 0.99，但底图支撑 `fitness_base` 只有约 0.50。

2. **桥接触发用总 fitness**
   - `support_ok = (res.fitness >= degraded_fitness)`；
   - 总 fitness 被旧子图/自相似几何撑高，`m_anchor_weak_streak` 一直被清零；
   - 所以不会再 `OPEN->BRIDGING`，也不会运行后台 `probe_reanchor`。

3. **重锚只在 BRIDGING 路径**
   - `re-anchored to base` 只在 `m_on_submap == true` 时发生；
   - 不进 BRIDGING 就没有重锚机会。

4. **LOST 判据也看总 fitness**
   - `matching≈0.53 > lost_fitness=0.45`，状态一直 `LOCALIZED`；
   - 不触发 LOST / bounded recovery。

5. **写门只管“不继续污染子图”**
   - 不阻止旧子图作为目标；
   - 不阻止总 fitness 虚高；
   - 因此不能靠写门解决。

## 临时止血（现场可做，先 A/B 验证）

在设备配置：

```text
/opt/xzrobot/config/rosiwit_slam/config.yaml
```

现有 `localization:` 下增加：

```yaml
localization:
  # ...原有配置...
  submap:
    enabled: false
  session_map:
    enabled: false
```

重启：

```bash
sudo systemctl restart xzrobot.service
```

验证：

```bash
journalctl -u xzrobot.service -n 300 | grep -E 'session_map|submap_state|session_submap'
```

应不再出现 `[session_map] open` / `submap_state` 等日志；`/slam/debug/state` 中 `session_submap=false`。

风险：

- 失去子图桥接能力，底图变化/临时障碍区域鲁棒性下降；
- 长走廊底图本身自相似，错误纵向位置的 `res.fitness` 仍可能很高；
- 所以这只是验证“子图自匹配是否为主要来源”，不是最终修复。

## 正式修复待办

### P0

- [ ] 增加 `base_support` 状态机（按 1Hz `fitness_base` 采样）
  - 进入桥接：`fitness_base < degraded_fitness` 连续 N 个 1Hz tick；
  - 不要再用总 `res.fitness` 作为桥接触发条件；
  - 加滞回，避免 1Hz 抖动。

- [ ] 增加 BRIDGING 超时与主动恢复
  - 如果 `fitness_base` 持续低于 `credible_fitness` 超过 `bridge_timeout_s`（建议先取 5s）：
    - 进入 DEGRADED/RELOCATE；
    - 优先做沿弱轴的受限重锁（结合里程计/反光贴/landmark）；
    - 不行再触发全局重定位；
    - 让导航知道当前位姿不可信，避免继续堵路。

- [ ] 修复 BRIDGING->OPEN 后目标切换
  - 检查 `m_on_submap=false` 后 `m_cached_target_joint` 是否仍为 true；
  - 如果联合目标残留，强制重建纯底图目标；
  - 否则总 fitness 仍可能是旧子图自匹配。

- [ ] 健康判定不要只看总 fitness
  - 会话子图 active 时，健康/LOST 判定应参考 `fitness_base`；
  - 用“低支撑 + 持续时间 + 滞回”，避免地图稀疏区域误判 LOST。

### P1

- [ ] 回归测试：会话子图 active、总 fitness 高、底图支撑低时，不能无限期 LOCALIZED
- [ ] 回归测试：BRIDGING->OPEN 后目标必须切回底图
- [ ] 用本次 17:20~17:31 日志/录包回放验证
- [ ] 明确阈值：
  - `base_enter`：是否沿用 `degraded_fitness=0.70`；
  - `bridge_timeout_s`：5s 还是 8s；
  - `exit`：`credible_fitness=0.85`。

### P2

- [ ] 反光贴按地图标定/加载（多楼层 map_id 隔离）
- [ ] 走廊尽头增加反光贴/二维码等绝对锚点
- [ ] 恢复搜索受里程计/landmark 约束，避免错误别名跳变
- [ ] 评估是否只在走廊态禁用旧子图，而不是全局关闭会话子图

## 验收标准

- 不再出现“错误纵向位姿 + 总 fitness 高 + 底图支撑低”持续数分钟不重锚；
- 从底图支撑低到触发桥接/恢复的时间有上界（建议 ≤5s）；
- BRIDGING->OPEN 后目标必须是纯底图；
- 走廊尽头不再反复 `二次规划失败 / action 直接结束`；
- 临时关闭会话子图后，若问题消失，需再验证正式修复后重新开启子图。

## 相关代码位置

- `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`
  - `support_ok` / `m_anchor_weak_streak` / `OPEN->BRIDGING`
  - `runBaseProbeJob` / `submitBaseProbe`
  - `BRIDGING->OPEN` / `requestTargetBuild`
  - 健康判定 / `lost_patience`
- `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`
  - `localization.session_map.enabled`
  - `localization.submap.enabled`
  - `monitor.degraded_fitness`
  - `monitor.credible_fitness`
- `src/rosiwit_slam/test/`
  - 建议新增走廊尽头桥接/恢复回归测试

## 备注

- 当前设备仍是 `0.1.34+60cf8ff`，本次新增的弱轴注入修复、landmark 可靠性、按地图反光贴标定都还没部署。
- 临时关闭会话子图只用于验证，不建议作为长期方案。
