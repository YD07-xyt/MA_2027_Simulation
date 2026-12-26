#pragma once

#include "mid360.hpp"
#include <chrono>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>

// One bounded frame. Physics is the single producer, and still publishes the
// result at the original frame boundary. No missing ticks or delayed old frames.
class ScanWorker {
 public:
  explicit ScanWorker(Mid360 & sensor);
  ~ScanWorker();
  void reset();
  void begin(const Mid360::Pose & previous, uint64_t elapsed_ticks);
  std::optional<Mid360::Cloud> submit(const Mid360::Pose & pose);
  double lastFrameMs() const { return last_frame_ms_; }

 private:
  void run();
  Mid360 & sensor_;
  std::array<Mid360::Snapshot, Mid360::ticks_per_frame> snapshots_;
  std::mutex mutex_;
  std::condition_variable ready_, finished_;
  size_t produced_{}, consumed_{};
  bool stopping_{};
  std::exception_ptr error_;
  std::optional<Mid360::Cloud> frame_;
  std::chrono::steady_clock::duration trace_time_{};
  double last_frame_ms_{};
  std::thread thread_;
};
