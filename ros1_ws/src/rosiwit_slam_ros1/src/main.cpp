// ============================================================================
// rosiwit_slam_ros1 节点入口
//
// ros::init -> 构造 SlamRosNode(组装根) -> 两个 spinner -> 等退出。
// 组装根内部持有 SlamAlgorithm(算法) 与 SlamRos1Interface(ROS 适配)。
//
// 为什么不是 ros::spin():
//   单线程 spin 时, 任何一个服务回调阻塞 (切图等地图就绪 / 切模式重建核心 /
//   存图等待) 都会让 IMU/雷达回调与 0.1s 发布定时器一起停摆 —— 表现为
//   "切图期间点云不动、定位瞬间丢失"。所以:
//     io_spinner  (1 线程, 默认队列): 话题 + 定时器, 保持原有串行顺序
//     srv_spinner (1 线程, 服务队列): 服务, 阻塞只影响服务自身
// ============================================================================
#include <malloc.h>
#include <ros/ros.h>

#include "node/slam_ros_node.h"

int main(int argc, char** argv) {
    // 长航时建图的内存 (2026-12-07, 14003AO7): 建图每秒都有多轮 5~40 MB 的临时缓冲
    // (实时栅格/后处理/点云/消息) 在多个线程里分配释放。glibc 默认的动态 mmap 阈值会
    // 把这些大块留在各线程的 arena 里不还给 OS —— 实测 28 分钟 RSS 1.6 -> 3.7 GB,
    // smaps 里 25 个匿名映射 (arena) 占 2 GB, 主堆只有 19 MB; 会话结束后仍多占 1.1 GB。
    // 固定策略: >=256 KB 走 mmap (free 即归还), 堆顶回落阈值 1 MB, arena 最多 2 个。
    // 2026-12-24 14004B04: 12k 点关键帧云 ≈ 580 KB (<1 MB) 全落进 arena; 后端每次
    // 回环优化重建 observations_ (几百~上千个 580 KB 云) 反复 alloc/free, arena 碎片化
    // 涨到 5.4 GB RSS + 1.6 GB swap, 整机 swap 抖动下前端卡 5s+ 丢 IMU。
    // 把阈值降到 256 KB, 让关键帧/观测云走 mmap, 释放即还 OS。
#ifdef M_ARENA_MAX
    mallopt(M_ARENA_MAX, 2);
#endif
#ifdef M_MMAP_THRESHOLD
    mallopt(M_MMAP_THRESHOLD, 256 << 10);
#endif
#ifdef M_TRIM_THRESHOLD
    mallopt(M_TRIM_THRESHOLD, 1 << 20);
#endif

    ros::init(argc, argv, "rosiwit_slam_ros1");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    rosiwit_slam_ros1::SlamRosNode node(nh, pnh);
    if (!node.ok()) {
        return 0;
    }
    ROS_INFO("[rosiwit_slam_ros1] node up (SlamRosNode / SlamAlgorithm / SlamRos1Interface)");

    // 声明顺序 = 析构反向 -> spinner 先停, 再析构 node
    ros::AsyncSpinner srv_spinner(1, node.serviceQueue());
    ros::AsyncSpinner io_spinner(1);
    srv_spinner.start();
    io_spinner.start();
    ros::waitForShutdown();
    srv_spinner.stop();
    io_spinner.stop();
    return 0;
}
