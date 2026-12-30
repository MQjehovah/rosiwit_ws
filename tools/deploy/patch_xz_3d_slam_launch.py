# -*- coding: utf-8 -*-
"""把反光板绝对定位节点加进设备的 xz_3d_slam.launch，并把核心节点名改为 rosiwit_slam。

幂等：已经改过就只做校验；备份只在第一次创建（不会被二次运行覆盖）。

可重复执行（xz_3d_slam 包升级后重跑一次即可恢复到本项目的配置）。
"""
from __future__ import print_function

import os
import shutil
import sys
import xml.dom.minidom as minidom

P = '/opt/ros/melodic/share/xz_3d_slam/launch/xz_3d_slam.launch'
BAK = P + '.bak-20261211'

BLOCK = """
  <!-- 反光板绝对定位 (标定后提供 /absolute_pose):
       关闭: roslaunch ... start_reflector:=false -->
  <arg name="start_reflector" default="true" />
  <arg name="reflector_config" default="$(find rosiwit_slam_ros1)/config/reflector.yaml" />
  <include if="$(arg start_reflector)" file="$(find rosiwit_slam_ros1)/launch/reflector.launch">
    <arg name="config" value="$(arg reflector_config)" />
  </include>
"""

VO_BLOCK = """
  <!-- 下视地面 3DoF VO 相对里程 (2026-12-15): 发布 /slam/vo_odom;
       是否融合到定位由 config 的 global.input.use_vo_odom 控制。 -->
  <arg name="start_vo_ground" default="true" />
  <include if="$(arg start_vo_ground)" file="$(find rosiwit_slam_ros1)/launch/vo_ground.launch" />
"""

OLD_NODE = 'name="xz_3d_slam" pkg="rosiwit_slam_ros1"'
NEW_NODE = 'name="rosiwit_slam" pkg="rosiwit_slam_ros1"'


def main():
    with open(P) as f:
        s = f.read()
    original = s

    if 'reflector.launch' not in s:
        if '</launch>' not in s:
            print('ERROR: no </launch> in %s' % P)
            return 1
        s = s.replace('</launch>', BLOCK + '\n</launch>')
        print('+ added reflector include')

    if 'vo_ground.launch' not in s:
        if '</launch>' not in s:
            print('ERROR: no </launch> in %s' % P)
            return 1
        s = s.replace('</launch>', VO_BLOCK + '\n</launch>')
        print('+ added vo_ground include')

    if OLD_NODE in s:
        s = s.replace(OLD_NODE, NEW_NODE)
        print('+ renamed node xz_3d_slam -> rosiwit_slam')

    if s == original:
        print('already patched, skip')
    else:
        if not os.path.exists(BAK):
            shutil.copy2(P, BAK)
            print('  backup -> %s' % BAK)
        with open(P, 'w') as f:
            f.write(s)
        print('  written')

    minidom.parse(P)
    print('xml ok')
    return 0


if __name__ == '__main__':
    sys.exit(main())
