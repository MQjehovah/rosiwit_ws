#ifndef FASTER_LIO_GLOG_SHIM_LOGGING_H
#define FASTER_LIO_GLOG_SHIM_LOGGING_H

// Minimal glog replacement for the vendored FASTER-LIO core.
//
// Phase 1 must build self-contained on the GCC 7.5 / Ubuntu 18.04 baseline
// where system glog may be absent. This shim keeps only the surface used by
// the vendored sources:
//   LOG(INFO|WARNING|ERROR) << ...
//   CHECK(cond)
//   DLOG(severity)  -> LOG(severity)
//   VLOG(level)     -> discarded
//   InitGoogleLogging / ShutdownGoogleLogging -> no-op
//
// It is not a general glog implementation: no log files, no severity levels,
// no flags.

#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>

namespace faster_lio_glog_shim {

class LogMessage {
   public:
    LogMessage(const char* severity, const char* file, int line) : severity_(severity), file_(file), line_(line) {}
    ~LogMessage() {
        std::cerr << "[" << severity_ << "] " << file_ << ":" << line_ << " " << stream_.str() << std::endl;
    }

    std::ostream& stream() { return stream_; }

   private:
    const char* severity_;
    const char* file_;
    int line_;
    std::ostringstream stream_;
};

/// Swallows everything; used by VLOG so verbose logging is compiled out at runtime.
class NullStream {
   public:
    template <typename T>
    NullStream& operator<<(const T&) {
        return *this;
    }
};

inline void CheckFail(const char* expr, const char* file, int line) {
    std::cerr << "[CHECK] " << file << ":" << line << " Check failed: " << expr << std::endl;
    std::abort();
}

inline void InitGoogleLogging(const char* /*argv*/) {}
inline void ShutdownGoogleLogging() {}

}  // namespace faster_lio_glog_shim

// Match glog's global-namespace API used by some call sites.
inline void InitGoogleLogging(const char* argv) { faster_lio_glog_shim::InitGoogleLogging(argv); }
inline void ShutdownGoogleLogging() { faster_lio_glog_shim::ShutdownGoogleLogging(); }

#define LOG(severity) ::faster_lio_glog_shim::LogMessage(#severity, __FILE__, __LINE__).stream()

#define CHECK(condition) \
    ((condition) ? static_cast<void>(0) : ::faster_lio_glog_shim::CheckFail(#condition, __FILE__, __LINE__))

#define DLOG(severity) LOG(severity)

#define VLOG(level) ::faster_lio_glog_shim::NullStream()

#endif  // FASTER_LIO_GLOG_SHIM_LOGGING_H
