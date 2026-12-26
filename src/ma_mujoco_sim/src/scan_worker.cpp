#include "scan_worker.hpp"

#include <stdexcept>

ScanWorker::ScanWorker(Mid360 & sensor) : sensor_(sensor), thread_(&ScanWorker::run, this) {}

ScanWorker::~ScanWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  ready_.notify_one();
  thread_.join();
}

void ScanWorker::reset() {
  std::unique_lock<std::mutex> lock(mutex_);
  finished_.wait(lock, [&] { return error_ || produced_ == consumed_; });
  if (error_) std::rethrow_exception(error_);
  produced_ = consumed_ = 0;
  trace_time_ = {};
  frame_.reset();
}

void ScanWorker::begin(const Mid360::Pose & previous, uint64_t elapsed_ticks) {
  reset();
  sensor_.reset(previous, elapsed_ticks);
}

std::optional<Mid360::Cloud> ScanWorker::submit(const Mid360::Pose & pose) {
  // The consumer cannot see this slot until produced_ advances under the lock.
  sensor_.capture(pose, snapshots_.at(produced_));
  std::unique_lock<std::mutex> lock(mutex_);
  if (error_) std::rethrow_exception(error_);
  ++produced_;
  ready_.notify_one();
  if (produced_ != snapshots_.size()) return std::nullopt;
  finished_.wait(lock, [&] { return error_ || consumed_ == produced_; });
  if (error_) std::rethrow_exception(error_);
  if (!frame_) throw std::logic_error("Incomplete Mid-360 frame");
  last_frame_ms_ = std::chrono::duration<double, std::milli>(trace_time_).count();
  return std::move(frame_);
}

void ScanWorker::run() {
  using Wall = std::chrono::steady_clock;
  std::unique_lock<std::mutex> lock(mutex_);
  for (;;) {
    ready_.wait(lock, [&] { return stopping_ || consumed_ < produced_; });
    if (stopping_) return;
    const auto & snapshot = snapshots_[consumed_];
    lock.unlock();
    try {
      const auto start = Wall::now();
      auto result = sensor_.trace(snapshot);
      const auto cost = Wall::now() - start;
      lock.lock();
      trace_time_ += cost;
      if (result) frame_ = std::move(result);
      if (++consumed_ == produced_) finished_.notify_one();
    } catch (...) {
      if (!lock.owns_lock()) lock.lock();
      error_ = std::current_exception();
      finished_.notify_one();
      return;
    }
  }
}
