# -*- coding: utf-8 -*-
"""把反光贴板对节点加进设备的 xz_3d_slam.launch（幂等，带备份，XML 校验）。

可重复执行: 已经加过就只做校验。
"""
from __future__ import print_function

import shutil
import sys
import xml.dom.minidom as minidom

P = '/opt/ros/melodic/share/xz_3d_slam/launch/xz_3d_slam.launch'
BAK = P + '.bak-20261211'

BLOCK = """
  <!-- 反光贴板对绝对约束 (pair-aware, 2026-12-11):
       间距编码定身份, 不枚举组合; 发布 /absolute_pose。
       关闭: roslaunch ... start_reflector:=false
       回滚到旧盲配准: 把 include 指回 reflector.launch -->
  <arg name="start_reflector" default="true" />
  <arg name="reflector_config" default="$(find rosiwit_slam_ros1)/config/reflector_pair.yaml" />
  <include if="$(arg start_reflector)" file="$(find rosiwit_slam_ros1)/launch/reflector_pair.launch">
    <arg name="config" value="$(arg reflector_config)" />
  </include>
"""


def main():
    with open(P) as f:
        s = f.read()
    if 'reflector_pair.launch' in s:
        print('already patched, skip')
    else:
        if '</launch>' not in s:
            print('ERROR: no </launch> in %s' % P)
            return 1
        shutil.copy2(P, BAK)
        s = s.replace('</launch>', BLOCK + '\n</launch>')
        with open(P, 'w') as f:
            f.write(s)
        print('patched, backup=%s' % BAK)
    minidom.parse(P)
    print('xml ok')
    with open(P) as f:
        lines = f.read().splitlines()
    print('--- tail ---')
    for line in lines[-12:]:
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
