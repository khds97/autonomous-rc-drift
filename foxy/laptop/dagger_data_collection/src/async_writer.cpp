#include "dagger_data_collection/async_writer.hpp"

#include <chrono>
#include <utility>

namespace dagger_data_collection
{

AsyncWriter::AsyncWriter(const std::string & session_dir)
: session_writer_(session_dir)
{
  if (!session_writer_.good()) {
    failed_.store(true);
    error_ = session_writer_.error();
    return;
  }
  worker_ = std::thread(&AsyncWriter::run, this);
}
AsyncWriter::~AsyncWriter() { stop(); }

bool AsyncWriter::enqueueFixedCamera(CameraRecord r)
{
  if (stopping_.load() || failed_.load()) return false;
  const bool ok = fixed_queue_.tryPush(std::move(r));
  if (ok) condition_.notify_one();
  return ok;
}
bool AsyncWriter::enqueueRotatingCamera(CameraRecord r)
{
  if (stopping_.load() || failed_.load()) return false;
  const bool ok = rotating_queue_.tryPush(std::move(r));
  if (ok) condition_.notify_one();
  return ok;
}
bool AsyncWriter::enqueueImu(ImuRecord r)
{
  if (stopping_.load() || failed_.load()) return false;
  const bool ok = imu_queue_.tryPush(std::move(r));
  if (ok) condition_.notify_one();
  return ok;
}
bool AsyncWriter::enqueueSensors(SensorsRecord r)
{
  if (stopping_.load() || failed_.load()) return false;
  const bool ok = sensors_queue_.tryPush(std::move(r));
  if (ok) condition_.notify_one();
  return ok;
}

void AsyncWriter::stop()
{
  stopping_.store(true);
  condition_.notify_all();
  if (worker_.joinable()) worker_.join();
  session_writer_.close();
  if (!session_writer_.good()) {
    {
      std::lock_guard<std::mutex> lock(error_mutex_);
      if (error_.empty()) error_ = session_writer_.error().empty() ?
        "Session data files failed while closing" : session_writer_.error();
    }
    failed_.store(true);
  }
}

bool AsyncWriter::writeOne()
{
  for (std::size_t attempt = 0; attempt < 4; ++attempt) {
    const std::size_t selected = next_queue_;
    next_queue_ = (next_queue_ + 1) % 4;

    if (selected == 0) {
      CameraRecord record;
      if (fixed_queue_.tryPop(record)) return session_writer_.writeFixedCamera(record);
    } else if (selected == 1) {
      CameraRecord record;
      if (rotating_queue_.tryPop(record)) return session_writer_.writeRotatingCamera(record);
    } else if (selected == 2) {
      ImuRecord record;
      if (imu_queue_.tryPop(record)) return session_writer_.writeImu(record);
    } else {
      SensorsRecord record;
      if (sensors_queue_.tryPop(record)) return session_writer_.writeSensors(record);
    }
  }
  return true;
}

void AsyncWriter::run()
{
  while (true) {
    bool did_work = false;
    for (int i = 0; i < 256; ++i) {
      const bool queues_empty = fixed_queue_.empty() && rotating_queue_.empty() &&
        imu_queue_.empty() && sensors_queue_.empty();
      if (queues_empty) break;

      if (!writeOne()) {
        {
          std::lock_guard<std::mutex> lock(error_mutex_);
          error_ = session_writer_.error();
        }
        failed_.store(true);
        break;
      }
      did_work = true;
    }

    if (failed_.load()) break;
    if (stopping_.load() && fixed_queue_.empty() && rotating_queue_.empty() &&
      imu_queue_.empty() && sensors_queue_.empty()) break;

    if (!did_work) {
      std::unique_lock<std::mutex> lock(wait_mutex_);
      condition_.wait_for(lock, std::chrono::milliseconds(100), [this]() {
        return stopping_.load() || !fixed_queue_.empty() || !rotating_queue_.empty() ||
               !imu_queue_.empty() || !sensors_queue_.empty();
      });
    }
  }
}

bool AsyncWriter::good() const { return !failed_.load(); }
std::string AsyncWriter::error() const
{
  std::lock_guard<std::mutex> lock(error_mutex_);
  return error_;
}
std::size_t AsyncWriter::fixedQueueSize() const { return fixed_queue_.size(); }
std::size_t AsyncWriter::rotatingQueueSize() const { return rotating_queue_.size(); }
std::size_t AsyncWriter::imuQueueSize() const { return imu_queue_.size(); }
std::size_t AsyncWriter::sensorsQueueSize() const { return sensors_queue_.size(); }
uint64_t AsyncWriter::fixedDropped() const { return fixed_queue_.dropped(); }
uint64_t AsyncWriter::rotatingDropped() const { return rotating_queue_.dropped(); }
uint64_t AsyncWriter::imuDropped() const { return imu_queue_.dropped(); }
uint64_t AsyncWriter::sensorsDropped() const { return sensors_queue_.dropped(); }

}  // namespace dagger_data_collection
