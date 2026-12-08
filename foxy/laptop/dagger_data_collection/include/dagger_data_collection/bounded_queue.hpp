#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <utility>

namespace dagger_data_collection
{

template<typename T>
class BoundedQueue
{
public:
  explicit BoundedQueue(std::size_t capacity)
  : capacity_(capacity)
  {
  }

  BoundedQueue(const BoundedQueue &) = delete;
  BoundedQueue & operator=(const BoundedQueue &) = delete;

  // Never waits for the consumer. Returns false and counts a drop when full.
  bool tryPush(T value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.size() >= capacity_) {
      ++dropped_;
      return false;
    }

    queue_.emplace_back(std::move(value));
    return true;
  }

  bool tryPop(T & value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) {
      return false;
    }

    value = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  std::size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

  uint64_t dropped() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_;
  }

  bool empty() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.empty();
  }

private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::deque<T> queue_;
  uint64_t dropped_{0};
};

}  // namespace dagger_data_collection
