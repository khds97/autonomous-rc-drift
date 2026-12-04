#include "dagger_data_collection/session_writer.hpp"

#include <cerrno>
#include <cstring>
#include <iomanip>
#include <sys/stat.h>
#include <sys/types.h>

namespace dagger_data_collection
{
namespace
{

bool makeDirectory(const std::string & path)
{
  if (::mkdir(path.c_str(), 0755) == 0 || errno == EEXIST) {
    struct stat info;
    return ::stat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode);
  }
  return false;
}

}  // namespace

SessionWriter::SessionWriter(const std::string & session_dir)
{
  const std::string sensor_dir = session_dir + "/sensor_data";
  const std::string fixed_dir = sensor_dir + "/fixed_camera";
  const std::string rotating_dir = sensor_dir + "/rotating_camera";

  if (!makeDirectory(session_dir) || !makeDirectory(sensor_dir) ||
    !makeDirectory(fixed_dir) || !makeDirectory(rotating_dir))
  {
    writeError("Failed to create session directories: " + std::string(std::strerror(errno)));
    return;
  }

  if (!openFile(fixed_data_, fixed_dir + "/data.bin", std::ios::binary) ||
    !openFile(fixed_index_, fixed_dir + "/index.csv", std::ios::out) ||
    !openFile(rotating_data_, rotating_dir + "/data.bin", std::ios::binary) ||
    !openFile(rotating_index_, rotating_dir + "/index.csv", std::ios::out) ||
    !openFile(imu_csv_, sensor_dir + "/imu.csv", std::ios::out) ||
    !openFile(sensors_csv_, sensor_dir + "/sensors.csv", std::ios::out))
  {
    return;
  }

  fixed_index_ << "frame_index,stamp_ns,receive_ns,offset,length\n";
  rotating_index_ << "frame_index,stamp_ns,receive_ns,offset,length\n";
  imu_csv_ << "stamp_ns,receive_ns,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z\n";
  sensors_csv_ <<
    "stamp_ns,receive_ns,rpm,tire_pwm,fl_speed,fr_speed,rl_speed,rr_speed,current\n";

  if (!fixed_index_.good() || !rotating_index_.good() ||
    !imu_csv_.good() || !sensors_csv_.good())
  {
    writeError("Failed to write CSV headers");
  }
}

SessionWriter::~SessionWriter()
{
  close();
}

bool SessionWriter::openFile(
  std::ofstream & stream, const std::string & path, std::ios::openmode mode)
{
  stream.open(path.c_str(), mode | std::ios::out);
  if (!stream.is_open()) {
    return writeError("Failed to open file: " + path);
  }
  return true;
}

bool SessionWriter::writeCamera(
  const CameraRecord & record, std::ofstream & data, std::ofstream & index,
  uint64_t & offset)
{
  if (!record.message) {
    return writeError("Received an empty camera message");
  }

  const auto & bytes = record.message->data;
  const uint64_t length = static_cast<uint64_t>(bytes.size());
  const uint64_t frame_index = offset == 0 ? 0 : 0;  // Frame count is stored below.

  data.write(reinterpret_cast<const char *>(bytes.data()),
    static_cast<std::streamsize>(bytes.size()));
  if (!data.good()) {
    return writeError("Failed to write compressed camera data");
  }

  static uint64_t fixed_frame_index = 0;
  static uint64_t rotating_frame_index = 0;
  uint64_t & frame_index_ref = (&data == &fixed_data_) ?
    fixed_frame_index : rotating_frame_index;

  index << frame_index_ref++ << ','
        << record.timestamp.stamp_ns << ','
        << record.timestamp.receive_ns << ','
        << offset << ',' << length << '\n';
  if (!index.good()) {
    return writeError("Failed to write camera index");
  }

  offset += length;
  (void)frame_index;
  return true;
}

bool SessionWriter::writeFixedCamera(const CameraRecord & record)
{
  return writeCamera(record, fixed_data_, fixed_index_, fixed_offset_);
}

bool SessionWriter::writeRotatingCamera(const CameraRecord & record)
{
  return writeCamera(record, rotating_data_, rotating_index_, rotating_offset_);
}

bool SessionWriter::writeImu(const ImuRecord & record)
{
  imu_csv_ << record.timestamp.stamp_ns << ',' << record.timestamp.receive_ns;
  for (double value : record.linear_acceleration) {
    imu_csv_ << ',' << std::setprecision(10) << value;
  }
  for (double value : record.angular_velocity) {
    imu_csv_ << ',' << std::setprecision(10) << value;
  }
  imu_csv_ << '\n';
  return imu_csv_.good() || writeError("Failed to write IMU CSV");
}

bool SessionWriter::writeSensors(const SensorsRecord & record)
{
  sensors_csv_ << record.timestamp.stamp_ns << ','
               << record.timestamp.receive_ns << ','
               << record.rpm << ',' << record.tire_pwm << ','
               << record.fl_speed << ',' << record.fr_speed << ','
               << record.rl_speed << ',' << record.rr_speed << ','
               << record.current << '\n';
  return sensors_csv_.good() || writeError("Failed to write Sensors CSV");
}

void SessionWriter::close()
{
  if (closed_) {
    return;
  }
  fixed_data_.flush();
  fixed_index_.flush();
  rotating_data_.flush();
  rotating_index_.flush();
  imu_csv_.flush();
  sensors_csv_.flush();

  fixed_data_.close();
  fixed_index_.close();
  rotating_data_.close();
  rotating_index_.close();
  imu_csv_.close();
  sensors_csv_.close();
  closed_ = true;
}

bool SessionWriter::good() const
{
  return error_.empty() &&
         fixed_data_.good() && fixed_index_.good() &&
         rotating_data_.good() && rotating_index_.good() &&
         imu_csv_.good() && sensors_csv_.good();
}

const std::string & SessionWriter::error() const
{
  return error_;
}

bool SessionWriter::writeError(const std::string & message)
{
  if (error_.empty()) {
    error_ = message;
  }
  return false;
}

}  // namespace dagger_data_collection
