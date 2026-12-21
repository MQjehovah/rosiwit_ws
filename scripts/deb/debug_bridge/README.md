# debug_bridge .deb 打包

把 `debug_bridge/` 打成 `xzrobot-debug-bridge_<ver>_all.deb`（纯 Python，`Architecture: all`，amd64/arm64 都能装）。

## 装了什么

| 路径 | 说明 |
|---|---|
| `/home/xzrobot/debug_bridge/debug_bridge.py` | 桥接脚本（0755） |
| `/etc/systemd/system/debug-bridge.service` | systemd 单元（conffile） |
| `/etc/systemd/system/debug-bridge.service.d/zlib.conf` | `DEBUG_BRIDGE_ZLIB_LEVEL=3` 覆盖（conffile） |
| `/usr/share/doc/xzrobot-debug-bridge/README.md` | 说明 |
| postinst / prerm / postrm | 安装后 `daemon-reload` + `enable` + `restart`；卸载时 stop/disable |

## 构建

```bash
# 推荐（不依赖 dpkg-deb，Windows 也能跑）
python scripts/deb/debug_bridge/build_deb.py --version 0.1.0
# 或 Linux 上
VERSION=0.1.0 bash scripts/deb/debug_bridge/build_deb.sh
```

输出默认在 `artifacts/debs/xzrobot-debug-bridge_<ver>_all.deb`，可用 `--out` / `OUT=` 改。

## 安装

```bash
sudo dpkg -i xzrobot-debug-bridge_0.1.0_all.deb
# 或
sudo apt install ./xzrobot-debug-bridge_0.1.0_all.deb
systemctl status --no-pager debug-bridge
```

## 依赖

`python`、`python-tornado`、`python-numpy`、`python-opencv`、`python-rospkg`、
`ros-melodic-rosbridge-library`、`ros-melodic-rosgraph-msgs`、`ros-melodic-tf2-msgs`、
`ros-melodic-sensor-msgs`、`ros-melodic-nav-msgs`、`ros-melodic-geometry-msgs`。
（`xzrobot_ros_dependency` 的消息由板端已有的 `/opt/ros/melodic/share/xzrobot_ros_dependency` 提供，不在此 deb 的 Depends 里。）
