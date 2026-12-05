#include "rosiwit_common/thread.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <utility>

#if defined(__linux__)
#include <pthread.h>
#include <sys/resource.h>
#endif

namespace rosiwit_common
{

void setCurrentThreadName(const std::string & name)
{
#if defined(__linux__)
  // pthread 限制 16 字节 (含 '\0')
  char buf[16] = {0};
  std::strncpy(buf, name.c_str(), sizeof(buf) - 1);
  pthread_setname_np(pthread_self(), buf);
#else
  (void)name;
#endif
}

int currentThreadNice()
{
#if defined(__linux__)
  errno = 0;
  const int v = getpriority(PRIO_PROCESS, 0);   // -1 是合法值, 用 errno 区分失败
  return (v == -1 && errno != 0) ? 0 : v;
#else
  return 0;
#endif
}

int setCurrentThreadNice(int target)
{
#if defined(__linux__)
  // Linux 上 nice 是每线程属性: who=0 指调用线程自己 (不是整个进程)。
  // 调高自己线程的 nice 不需要特权; 调低需要 CAP_SYS_NICE, 失败就保持原值。
  setpriority(PRIO_PROCESS, 0, target);
  return currentThreadNice();
#else
  (void)target;
  return 0;
#endif
}

Thread::Thread(std::string name, Body body, int nice)
: name_(std::move(name)), body_(std::move(body)), nice_(nice)
{
  const std::string thread_name = name_;
  const Body body_copy = body_;
  const int nice_copy = nice_;
  CancellationSource source = source_;
  thread_ = std::thread([thread_name, body_copy, nice_copy, source]() {
    setCurrentThreadName(thread_name);
    if (nice_copy != 0) { setCurrentThreadNice(nice_copy); }
    try {
      if (body_copy) { body_copy(source.token()); }
    } catch (const CancelledException &) {
      // 正常退出路径
    } catch (const std::exception & e) {
      std::fprintf(stderr, "[thread:%s] uncaught exception: %s\n",
                   thread_name.c_str(), e.what());
    } catch (...) {
      std::fprintf(stderr, "[thread:%s] uncaught unknown exception\n", thread_name.c_str());
    }
  });
}

Thread::~Thread()
{
  requestStop();
  join();
}

void Thread::join()
{
  if (thread_.joinable()) { thread_.join(); }
}

void Thread::abandon()
{
  requestStop();
  if (thread_.joinable()) { thread_.detach(); }
}

}  // namespace rosiwit_common
