// ============================================================================
// thread.hpp — 带生命周期的线程 (基础设施层)
//
// 只做三件事:
//   1. RAII: 析构 = requestStop + join (**永不 detach**)
//   2. 取消: 线程体拿到 CancelToken, 循环里检查
//   3. 命名: 通过 pthread_setname_np 写进 OS, htop/top 里能看到 (上限 15 字符)
//
// 为什么不用裸 std::thread: 现有代码里出现过 std::thread(...).detach() 捕获 this,
// 退出时对象已析构线程还在跑 -> 必崩。这里从类型上就不允许。
// ============================================================================
#ifndef ROSIWIT_COMMON__THREAD_HPP_
#define ROSIWIT_COMMON__THREAD_HPP_

#include <functional>
#include <string>
#include <thread>

#include "rosiwit_common/cancel.hpp"

namespace rosiwit_common
{

// ---- 线程优先级 (nice) ----
// 只用普通调度策略里的 nice (同进程线程之间比较), **不碰 SCHED_FIFO/RR**:
// 系统级实时优先级曾让整机硬重启 (docs/runbooks/ros1_deploy_runbook.md §4.1)。
// 背景 (2026-12-05): 整机过载时栅格重建/发布/后端与跑激光-惯性里程计的跟踪线程平权,
// 跟踪线程被拖到每秒只处理 28 个 IMU, 里程计发散。后台线程创建时降优先级。
inline constexpr int kNiceTracking = -5;         // 跟踪线程: 调低 nice 需要 CAP_SYS_NICE, 设不上就保持 0
inline constexpr int kNiceBackground = 5;        // 后台: 发布 / 后端优化 / 地图维护
inline constexpr int kNiceHeavyBackground = 10;  // 重活: 栅格重建

/// 当前线程的 nice (非 Linux 恒为 0)
int currentThreadNice();
/// 把当前线程的 nice 设为 target, 返回读回的实际值。调高 (正值) 总是允许;
/// 调低需要特权, 拿不到时保持原值 —— 调用方不能把它当错误。
int setCurrentThreadNice(int target);
/// 线程名写进 OS (top -H / perf 按名字认线程; 上限 15 字符, 超出截断)
void setCurrentThreadName(const std::string & name);

class Thread
{
public:
  using Body = std::function<void(CancelToken)>;

  /// body 在独立线程里执行; 返回后线程结束。body 抛异常会被捕获并打到 stderr。
  /// nice: 0 = 不碰 (继承创建线程的值); 非 0 = 线程启动时设成该值 (见 kNice*)。
  Thread(std::string name, Body body, int nice = 0);
  ~Thread();

  Thread(const Thread &) = delete;
  Thread & operator=(const Thread &) = delete;

  /// 置取消位并唤醒 (线程体自己退出循环)。不阻塞。
  void requestStop() { source_.cancel(); }

  /// 等待线程结束 (幂等)。requestStop 之后调用; 析构里会自动调。
  void join();

  /// 放弃等待: 置取消位后 detach, 析构/join 不再阻塞。
  /// **使用条件(缺一不可)**:
  ///   1. 线程体只访问由 shared_ptr 保活的独立状态 —— 里面**不能**有
  ///      "可能先于本线程析构的 owner 的 this";
  ///   2. 调用方是在不能阻塞的线程上 (ROS 服务回调 / 关停路径)。
  /// 典型场景: 后端 worker 正卡在一次 optimize 里, 关停时不能把服务线程挂死。
  /// 默认析构仍然 join; 这个方法只是显式放弃, 不会静默发生。
  void abandon();

  bool joinable() const { return thread_.joinable(); }
  bool stopRequested() const { return source_.cancelled(); }
  const std::string & name() const { return name_; }

private:
  std::string name_;
  Body body_;
  int nice_ = 0;
  CancellationSource source_;
  std::thread thread_;
};

}  // namespace rosiwit_common

#endif  // ROSIWIT_COMMON__THREAD_HPP_
