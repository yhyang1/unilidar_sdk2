#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace lidar_time {

constexpr std::size_t kFrameHeaderSize = 12;
constexpr std::size_t kFrameTailSize = 12;
constexpr std::uint8_t kMagic[4] = {0x55, 0xaa, 0x05, 0x0a};

enum class PacketType : std::uint32_t {
  Ack = 101,
  Point3d = 102,
  Point2d = 103,
  Imu = 104,
  Version = 105,
  TimeSync = 106,
  LegacyWorkMode = 107,
  Command = 2000,
  Parameter = 2001,
  WorkMode = 2002,
};

struct Frame {
  std::uint32_t packet_type{};
  std::uint32_t packet_size{};
  std::vector<std::uint8_t> bytes;
  bool crc_ok{};
  bool tail_ok{};
  std::optional<std::uint32_t> sequence;
  std::optional<std::uint64_t> device_time_ns;
  std::optional<float> scan_period;
  std::optional<float> time_increment;
  std::optional<std::uint32_t> point_count;
};

std::uint32_t read_le32(const std::uint8_t* data);
float read_le_float(const std::uint8_t* data);
std::uint32_t crc32_ieee(const std::uint8_t* data, std::size_t size);
std::vector<std::uint8_t> build_time_sync_frame(std::uint32_t sec,
                                                std::uint32_t nsec);
std::vector<std::uint8_t> build_user_command_frame(std::uint32_t command,
                                                   std::uint32_t value);
bool is_data_packet(std::uint32_t packet_type);
std::string packet_type_name(std::uint32_t packet_type);
std::optional<Frame> decode_frame(const std::uint8_t* data, std::size_t size);

class StreamDecoder {
 public:
  std::vector<Frame> append(const std::uint8_t* data, std::size_t size);
  std::size_t discarded_bytes() const { return discarded_bytes_; }
  std::size_t buffered_bytes() const { return buffer_.size(); }

 private:
  std::vector<std::uint8_t> buffer_;
  std::size_t discarded_bytes_{};
};

}  // namespace lidar_time
