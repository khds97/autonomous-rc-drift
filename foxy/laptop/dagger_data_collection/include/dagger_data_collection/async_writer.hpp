#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <mutex>
#include <string>
#include <thread>

#include "dagger_data_collection/bounded_queue.hpp"
#include "dagger_data_collection/record.hpp"
#include "dagger_data_collection/session_writer.hpp"

namespace dagger_data_collection
{

class AsyncWriter
{
public:
  explicit AsyncWriter(const std::string & session_dir);
  ~AsyncWriter();

  AsyncWriter(const AsyncWriter &) = delete;
  AsyncWriter & operator=(const AsyncWriter &) = delete;

  bool enqueueFixedCamera(CameraRecord record);
  bool enqueueRotatingCamera(CameraRecord record);
  bool enqueueImu(ImuRecord record);
  bool enqueueSensors(SensorsRecord record);

  void stop();
  bool good() const;
  std::string error() const;

  std::size_t fixedQueueSize() const;
  std::size_t rotatingQueueSize() const;
  std::size_t imuQueueSize() const;
  std::size_t sensorsQueueSize() const;
  uint64_t fixedDropped() const;
  uint64_t rotatingDropped() const;
  uint64_t imuDropped() const;
  uint64_t sensorsDropped() const;

private:
  void run();
  bool writeOne();

  BoundedQueue<CameraRecord> fixed_queue_{120};
  BoundedQueue<CameraRecord> rotating_queue_{120};
  BoundedQueue<ImuRecord> imu_queue_{880};
  BoundedQueue<SensorsRecord> sensors_queue_{240};

  SessionWriter session_writer_;
  std::thread worker_;
  std::size_t next_queue_{0};
  mutable std::mutex wait_mutex_;
  std::condition_variable condition_;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> failed_{false};
  mutable std::mutex error_mutex_;
  std::string error_;
};

}  // namespace dagger_data_collection
