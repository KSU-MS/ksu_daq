#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace ksu_daq::logging {

// One serialized message on its way to the channels
struct Record {
  uint32_t channel = 0;
  uint64_t log_time = 0;  // ns since the epoch
  std::string data;
};

// Bounded, for any number of producers and one consumer. A full queue drops the new record
// and counts it, so a stalled consumer never blocks a CAN reader.
class BoundedQueue {
 public:
  explicit BoundedQueue(size_t capacity) : capacity_(capacity) {}

  bool push(Record&& record) {
    {
      std::lock_guard lock(mutex_);
      if (records_.size() >= capacity_) {
        drops_.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
      records_.push_back(std::move(record));
    }
    ready_.notify_one();
    return true;
  }

  // Moves everything queued into out (cleared first), waiting up to timeout for the first.
  void pop_all(std::vector<Record>& out, std::chrono::milliseconds timeout) {
    out.clear();
    std::unique_lock lock(mutex_);
    ready_.wait_for(lock, timeout, [this] { return !records_.empty(); });
    out.reserve(records_.size());
    for (auto& record : records_) {
      out.push_back(std::move(record));
    }
    records_.clear();
  }

  uint64_t drops() const { return drops_.load(std::memory_order_relaxed); }

 private:
  const size_t capacity_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Record> records_;
  std::atomic<uint64_t> drops_{0};
};

}  // namespace ksu_daq::logging
