#!/bin/bash
# 导航后端配置切换: new (rosiwit_navigation_ros1) / legacy (原厂 robot_movebase)
# 用法: switch_nav_backend.sh new|legacy
set -e
B=${1:-new}
case "$B" in
  new|legacy) ;;
  *) echo "usage: $0 new|legacy"; exit 2 ;;
esac
echo "NAV_BACKEND=$B" | sudo tee /opt/xzrobot/configs/nav_backend.env
sudo systemctl daemon-reload
sudo systemctl restart xzrobot
echo "switched to $B (wait ~30s for SLAM/nav to come up)"
