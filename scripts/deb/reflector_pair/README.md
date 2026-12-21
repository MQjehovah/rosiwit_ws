# xzrobot-reflector-pair .deb

把反光贴**板对定位**插件打成 Debian 包。纯 Python + yaml，`Architecture: all`，
amd64 / arm64 都能装。

## 打包

两种方式，产物相同。

**A. Linux / WSL（用 dpkg-deb）**

```bash
VERSION=0.1.0 bash scripts/deb/reflector_pair/build_deb.sh
```

**B. Windows / 无 dpkg 环境（纯 Python 构造 ar + tar.gz）**

```bash
py -3.12 scripts/deb/reflector_pair/build_deb.py --version 0.1.0
```

输出：`artifacts/debs/xzrobot-reflector-pair_<ver>_all.deb`

校验（任一台有 dpkg 的机器，或设备上）：

```bash
dpkg-deb -I xzrobot-reflector-pair_0.1.0_all.deb   # control
dpkg-deb -c xzrobot-reflector-pair_0.1.0_all.deb   # 文件列表/权限
```

## 装到设备

```bash
scp artifacts/debs/xzrobot-reflector-pair_0.1.1_all.deb root@<robot>:/tmp/
# 设备上
dpkg -i /tmp/xzrobot-reflector-pair_0.1.1_all.deb
```

装上的文件：

```
/opt/ros/melodic/share/rosiwit_slam_ros1/scripts/reflector_pairs.py
/opt/ros/melodic/share/rosiwit_slam_ros1/scripts/reflector_observe_node.py
/opt/ros/melodic/share/rosiwit_slam_ros1/config/reflector_pair.yaml
/opt/ros/melodic/share/rosiwit_slam_ros1/launch/reflector_pair.launch
```

## 启用（替换旧节点）

```bash
pkill -f reflector_absolute_node.py
roslaunch rosiwit_slam_ros1 reflector_pair.launch
# 或 nohup python -u .../scripts/reflector_observe_node.py > /tmp/reflector_pair.log 2>&1 &
```

## 回滚

```bash
pkill -f reflector_observe_node.py
nohup python /opt/ros/melodic/share/rosiwit_slam_ros1/scripts/reflector_absolute_node.py \
    > /tmp/reflector_viz_node.log 2>&1 &
```

## 注意

- **配置不是 conffile**：装新版 deb 会直接覆盖 `config/reflector_pair.yaml`。
  现场手改过坐标的话，重装前先备份。
- 坐标更新流程：改 `config/reflector_pair_14004361.yaml` → 升 `VERSION` → 重新打包。
- `Depends` 只写了 `python / python-numpy / python-rospkg`；ROS 由设备自带，不写进依赖，
  以免 dpkg 因为 ROS 的安装方式（源码/二进制）拒绝配置。
- 卸载：`dpkg -r xzrobot-reflector-pair`（不会动 `reflector.yaml`）。
