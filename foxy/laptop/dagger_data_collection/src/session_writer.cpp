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

bool makeDirectories(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  std::string current;
  std::size_t pos = 0;
  if (path[0] == '/') {
    current = "/";
    pos = 1;
  }
  while (pos <= path.size()) {
    const std::size_t next = path.find('/', pos);
    const std::string part = path.substr(pos, next == std::string::npos ? next : next - pos);
    if (!part.empty()) {
      if (!current.empty() && current.back() != '/') {
        current += '/';
      }
      current += part;
      if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
        return false;
      }
      struct stat info;
      if (::stat(current.c_str(), &info) != 0 || !S_ISDIR(info.st_mode)) {
        return false;
      }
    }
    if (next == std::string::npos) {
      break;
    }
    pos = next + 1;
  }
  return true;
}

}  // namespace

SessionWriter::SessionWriter(const std::string & session_dir)
{
  const std::string sensor_dir = session_dir + "/sensor_data";
  const std::string fixed_dir = sensor_dir + "/fixed_camera";
  const std::string rotating_dir = sensor_dir + "/rotating_camera";

  if (!makeDirectories(fixed_dir) || !makeDirectories(rotating_dir)) {
    writeError("Failed to create session directories: " + std::string(std::strerror(errno)));
    return;
  }

  if (!openFile(fixed_data_, fixed_dir + "/data.bin", std::ios::binary | std::ios::trunc) ||
    !openFile(fixed_index_, fixed_dir + "/index.csv", std::ios::trunc) ||
    !openFile(rotating_data_, rotating_dir + "/data.bin", std::ios::binary | std::ios::trunc) ||
    !openFile(rotating_index_, rotating_dir + "/index.csv", std::ios::trunc) ||
    !openFile(imu_csv_, sensor_dir + "/imu.csv", std::ios::trunc) ||
    !openFile(sensors_csv_, sensor_dir + "/sensors.csv", std::ios::trunc))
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

SessionWriter::~SessionWriter() { close(); }

bool SessionWriter::openFile(
  std::ofstream & stream, const std::string & path, std::ios::openmode mode)
{
  stream.open(path.c_str(), mode | std::ios::out);
  return stream.is_open() || writeError("Failed to open file: " + path);
}

bool SessionWriter::writeCamera(
  const CameraRecord & record, std::ofstream & data, std::ofstream & index,
  uint64_t & offset, uint64_t & frame_index)
{
  if (!record.message) {
    return writeError("Received an empty camera message");
  }

  const auto & bytes = record.message->data;
  const uint64_t length = static_cast<uint64_t>(bytes.size());
  if (!bytes.empty()) {
    data.write(reinterpret_cast<const char *>(bytes.data()),
      static_cast<std::streamsize>(bytes.size()));
  }
  if (!data.good()) {
    return writeError("Failed to write compressed camera data");
  }

  index << frame_index++ << ',' << record.timestamp.stamp_ns << ','
        << record.timestamp.receive_ns << ',' << offset << ',' << length << '\n';
  if (!index.good()) {
    return writeError("Failed to write camera index");
  }
  offset += length;
  return true;
}

bool SessionWriter::writeFixedCamera(const CameraRecord & r)
{
  return writeCamera(r, fixed_data_, fixed_index_, fixed_offset_, fixed_frame_index_);
}
bool SessionWriter::writeRotatingCamera(const CameraRecord & r)
{
  return writeCamera(r, rotating_data_, rotating_index_, rotating_offset_, rotating_frame_index_);
}

bool SessionWriter::writeImu(const ImuRecord & r)
{
  imu_csv_ << r.timestamp.stamp_ns << ',' << r.timestamp.receive_ns;
  for (double value : r.linear_acceleration) {
    imu_csv_ << ',' << std::setprecision(10) << value;
  }
  for (double value : r.angular_velocity) {
    imu_csv_ << ',' << std::setprecision(10) << value;
  }
  imu_csv_ << '\n';
  return imu_csv_.good() || writeError("Failed to write IMU CSV");
}

bool SessionWriter::writeSensors(const SensorsRecord & r)
{
  sensors_csv_ << r.timestamp.stamp_ns << ',' << r.timestamp.receive_ns << ','
               << r.rpm << ',' << r.tire_pwm << ',' << r.fl_speed << ','
               << r.fr_speed << ',' << r.rl_speed << ',' << r.rr_speed << ','
               << r.current << '\n';
  return sensors_csv_.good() || writeError("Failed to write Sensors CSV");
}

void SessionWriter::close()
{
  if (closed_) return;

  fixed_data_.flush();
  fixed_index_.flush();
  rotating_data_.flush();
  rotating_index_.flush();
  imu_csv_.flush();
  sensors_csv_.flush();

  if (!fixed_data_.good() || !fixed_index_.good() ||
    !rotating_data_.good() || !rotating_index_.good() ||
    !imu_csv_.good() || !sensors_csv_.good())
  {
    writeError("Failed to flush one or more session data files");
  }

  fixed_data_.close();
  fixed_index_.close();
  rotating_data_.close();
  rotating_index_.close();
  imu_csv_.close();
  sensors_csv_.close();

  if (fixed_data_.fail() || fixed_index_.fail() ||
    rotating_data_.fail() || rotating_index_.fail() ||
    imu_csv_.fail() || sensors_csv_.fail())
  {
    writeError("Failed to close one or more session data files");
  }
  closed_ = true;
}

bool SessionWriter::good() const
{
  return error_.empty() && fixed_data_.good() && fixed_index_.good() &&
         rotating_data_.good() && rotating_index_.good() &&
         imu_csv_.good() && sensors_csv_.good();
}
const std::string & SessionWriter::error() const { return error_; }
bool SessionWriter::writeError(const std::string & message)
{
  if (error_.empty()) error_ = message;
  return false;
}

}  // namespace dagger_data_collection
