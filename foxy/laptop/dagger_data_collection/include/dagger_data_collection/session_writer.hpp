#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "dagger_data_collection/record.hpp"

namespace dagger_data_collection
{

class SessionWriter
{
public:
  explicit SessionWriter(const std::string & session_dir);
  ~SessionWriter();

  SessionWriter(const SessionWriter &) = delete;
  SessionWriter & operator=(const SessionWriter &) = delete;

  bool writeFixedCamera(const CameraRecord & record);
  bool writeRotatingCamera(const CameraRecord & record);
  bool writeImu(const ImuRecord & record);
  bool writeSensors(const SensorsRecord & record);

  void close();
  bool good() const;
  const std::string & error() const;

private:
  bool openFile(std::ofstream & stream, const std::string & path, std::ios::openmode mode);
  bool writeCamera(
    const CameraRecord & record, std::ofstream & data, std::ofstream & index,
    uint64_t & offset, uint64_t & frame_index);
  bool writeError(const std::string & message);

  std::string error_;
  std::ofstream fixed_data_, fixed_index_, rotating_data_, rotating_index_;
  std::ofstream imu_csv_, sensors_csv_;
  uint64_t fixed_offset_{0}, rotating_offset_{0};
  uint64_t fixed_frame_index_{0}, rotating_frame_index_{0};
  bool closed_{false};
};

}  // namespace dagger_data_collection
