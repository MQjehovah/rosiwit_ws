# 清洁覆盖测试图复现

基线为 5c132891。脚本只读取或生成离线试验数据，不启动机器人。交付包内的 raw/ 可直接用于绘图，不需要 ROS。重新计算路线需要此仓库的完整源码以及 Linux 的 CMake、G++、GTest 和 Eigen3。

## 重新导出

在仓库根目录执行。导出器复用 test_cleaning_routes.cpp 的 Room 夹具与真实算法库，不需要修改业务代码。

```bash
set -e
B=build/nav
cmake -S src/rosiwit_navigation -B "$B" -DCMAKE_BUILD_TYPE=Release -G "Unix Makefiles"
cmake --build "$B" -j4
ctest --test-dir "$B" --output-on-failure
g++ -O2 -std=c++17 $(sed -n 's/^CXX_INCLUDES = //p' "$B/CMakeFiles/test_cleaning_routes.dir/flags.make") \
    tools/cleaning_report/export.cpp "$B/librosiwit_navigation.a" -lgtest -pthread -o "$B/export_cleaning"
"$B/export_cleaning" raw
g++ -O2 -std=c++17 $(sed -n 's/^CXX_INCLUDES = //p' "$B/CMakeFiles/test_cleaning_routes.dir/flags.make") \
    tools/cleaning_report/p1.cpp "$B/librosiwit_navigation.a" -lgtest -pthread -o "$B/p1_probe"
"$B/p1_probe" raw
"$B/test_cleaning_p1"
```

指标文件 raw/metrics.csv 中 base 只跑基准方向，best 的预算为 2000 ms。variant 为 -1 时该次规划无解，不输出路径文件。budget_reached 表示下一个候选因预算停止，基准模式的 1 符合预期。

- grid.csv 是从 y 最小到最大的地图行，分辨率 0.05 m，原点 (0, 0)。0 未刷、50 已刷、100 障碍、-1 区域外或未知。
- path.csv 记录驱动轴位姿及到达该点的边。leg 为 -1 起点、0 转场、1 边环、2 扫线、3 换行。work 是该边的刷洗预测，pass 是累计开刷次数，pivot 为原地转向事件。
- brush.csv 记录刷盘中心和开刷段编号。plot.py 逐段独立重建栅格，并校验新增面积和重复面积。
- rows 的 trace.csv 记录理想轨迹回放角度和 pending。时间为插值步长累计值。ros1_checks.txt 是已有隔离试验日志的状态切换及检查项摘录，ctest.txt 是本次核心测试结果。

## 生成 PNG 与 PDF

Python 环境需要 numpy、matplotlib 和 reportlab。示例使用 Windows 字体，可换用包含所需中文字形的 TrueType 字体。路径中的 raw 为导出结果目录。绘图脚本会覆盖同名 PNG，建议新版本使用独立目录。图文注释与本次基准绑定，修改算法后需要按新结果复审图注、Markdown 和数值断言。

```powershell
python tools/cleaning_report/plot.py raw docs/dev/cleaning-planner C:/Windows/Fonts/msyh.ttc C:/Windows/Fonts/msyhbd.ttc
Copy-Item raw/metrics.csv docs/dev/cleaning-planner/metrics.csv
python tools/cleaning_report/pdf.py docs/dev/navigation-cleaning-route-planner.md output/pdf/cleaning-route-planner.pdf C:/Windows/Fonts/Deng.ttf C:/Windows/Fonts/Dengb.ttf
```

设计文档见 [区域覆盖规划器](../../docs/dev/navigation-cleaning-route-planner.md)。


## P1 专项

p1.cpp 输出 turns.csv、turn_path.csv、boundary.csv、adaptive.csv。换行测试 0 是默认停转，1 允许半圆，2 允许连续曲率，3 在模式 2 上叠加示例铰接模型的曲率上限。其余工具约束没有注入此组，适合隔离几何问题。贴边场景按 0 至 5 依次表示双门框、内凹角、外凸角、无支撑墙端、前景障碍和障碍贴近车体。自适应测试的 difference 为 -1 时表示未提供样本。上述探针不向设备下发指令。

本次补充的 test_cleaning_p1.txt 含 11 个既有算法用例的运行记录。它属于 48 组 CTest 中的一组。用例通过不代表全部 P1 需求已实现。

## 双刷盘和 700 mm 水扒回放

[清洁业务导航设计 PDF](../../output/pdf/cleaning-business-design.pdf) 与 [五行动态回放](../../output/sweep-replay/sweeps.mp4) 使用新的设备尺寸。旧版 810 mm 数据留作历史对照。刷盘直径各 250 mm，盘心相对 base_link 为前 200 mm、左右各 125 mm。水扒回正中心后 260 mm。算例假定驱动轴与 base_link 重合、铰接臂长 250 mm、单侧限角 0.52 rad，未模拟实机外壳、吸水能力或滑移。

沿用上方编译方式生成 export_cleaning，再在仓库根目录执行以下命令。新版参数只生成 rows 场景，使用独立目录以免覆盖旧实验。默认导出仍保持旧尺寸。代码已附新版轨迹，可直接跳到 Python 步骤。

```bash
"$B/export_cleaning" "$B/rows700" --rows-700
cp "$B/rows700/rows_best_trace.csv" output/sweep-replay/rows_best_trace.csv
```

Python 需要 numpy、Pillow，生成视频需要 PATH 中有带 libx264 的 FFmpeg。按顺序执行以下命令。PDF 的 Markdown 源文件遵循仓库约定，仅保留在本机 docs/dev 下，重新排版另需 reportlab。

```powershell
py -3.12 tools/cleaning_report/replay.py output/sweep-replay/rows_best_trace.csv output/sweep-replay C:/Windows/Fonts/msyh.ttc C:/Windows/Fonts/msyhbd.ttc
ffmpeg -loglevel error -y -i output/sweep-replay/sweeps.mp4 -filter_complex "fps=8,scale=864:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4" -loop 0 output/sweep-replay/sweeps.gif
py -3.12 -B tools/cleaning_report/check_sweeps.py output/sweep-replay/rows_best_trace.csv output/sweep-replay/areas.csv C:/Windows/Fonts/msyh.ttc C:/Windows/Fonts/msyhbd.ttc
python tools/cleaning_report/pdf.py docs/dev/navigation-cleaning-business-design.md output/pdf/cleaning-business-design.pdf C:/Windows/Fonts/Deng.ttf C:/Windows/Fonts/Dengb.ttf
```

rows_best_trace.csv 为现有单圆盘规划器的开刷窗口、轨迹、摆角和未收记录。replay.py 以两个圆盘扫掠，重新计算每格的最后刷洗和水扒穿越时间。可选 --diameter、--spacing、--stagger、--brush-y 单位为米，直径与横距相加应为 0.5。更改参数后请用独立输出目录。改变水扒或铰接几何需要同步修改 C++ 夹具和 Python 常量并重导轨迹。

areas.csv 每行对应一帧，时间单位为秒，面积单位为平方米。brush_m2 和 bar_m2 分别是区内累计并集，waiting_m2 是刷后仍待水扒扫过的面积，recovered_m2 为已通过的刷洗面积。真实出水与有效吸水仍需业务反馈。末帧保持 1.6 秒，不重复记账。

check_sweeps.py 只核验本次标准场景，检查每个转向采样没有区内待收格、逐帧面积相符、累计并集单调，并用两个重合大盘复算旧单圆近似。提供字体参数时同时生成 comparison.png。
