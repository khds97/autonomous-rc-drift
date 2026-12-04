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

AsyncWriter::~AsyncWriter()
{
  stop();
}

bool AsyncWriter::enqueueFixedCamera(CameraRecord record)
{
  if (stopping_.load() || failed_.load()) {
    return false;
  }
  const bool accepted = fixed_queue_.tryPush(std::move(record));
  if (accepted) {
    condition_.notify_one();
  }
  return accepted;
}

bool AsyncWriter::enqueueRotatingCamera(CameraRecord record)
{
  if (stopping_.load() || failed_.load()) {
    return false;
  }
  const bool accepted = rotating_queue_.tryPush(std::move(record));
  if (accepted) {
    condition_.notify_one();
  }
  return accepted;
}

bool AsyncWriter::enqueueImu(ImuRecord record)
{
  if (stopping_.load() || failed_.load()) {
    return false;
  }
  const bool accepted = imu_queue_.tryPush(std::move(record));
  if (accepted) {
    condition_.notify_one();
  }
  return accepted;
}

bool AsyncWriter::enqueueSensors(SensorsRecord record)
{
  if (stopping_.load() || failed_.load()) {
    return false;
  }
  const bool accepted = sensors_queue_.tryPush(std::move(record));
  if (accepted) {
    condition_.notify_one();
  }
  return accepted;
}

void AsyncWriter::stop()
{
  stopping_.store(true);
  condition_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  session_writer_.close();
}

bool AsyncWriter::writeOne()
{
  CameraRecord camera;
  if (fixed_queue_.tryPop(camera)) {
    return session_writer_.writeFixedCamera(camera);
  }
  if (rotating_queue_.tryPop(camera)) {
    return session_writer_.writeRotatingCamera(camera);
  }

  ImuRecord imu;
  if (imu_queue_.tryPop(imu)) {
    return session_writer_.writeImu(imu);
  }

  SensorsRecord sensors;
  if (sensors_queue_.tryPop(sensors)) {
    return session_writer_.writeSensors(sensors);
  }
  return true;
}

void AsyncWriter::run()
{
  while (true) {
    bool did_work = false;

    while (writeOne()) {
      if (fixed_queue_.empty() && rotating_queue_.empty() &&
        imu_queue_.empty() && sensors_queue_.empty())
      {
        break;
      }
      did_work = true;
    }

    if (failed_.load()) {
      break;
    }

    if (stopping_.load() && fixed_queue_.empty() &&
      rotating_queue_.empty() && imu_queue_.empty() && sensors_queue_.empty())
    {
      break;
    }

    if (!did_work) {
      std::unique_lock<std::mutex> lock(wait_mutex_);
      condition_.wait_for(lock, std::chrono::milliseconds(100), [this]() {
        return stopping_.load() || !fixed_queue_.empty() ||
               !rotating_queue_.empty() || !imu_queue_.empty() ||
               !sensors_queue_.empty();
      });
    }
  }

  if (!session_writer_.good() && !failed_.load()) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    error_ = session_writer_.error();
    failed_.store(true);
  }
}

bool AsyncWriter::good() const
{
  return !failed_.load();
}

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
