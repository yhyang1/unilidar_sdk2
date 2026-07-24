#include "protocol.hpp"

#include <algorithm>
#include <cstring>
#include <limits>

namespace lidar_time {
namespace {

constexpr std::uint32_t kMinimumFrameSize = 24;
constexpr std::uint32_t kMaximumFrameSize = 1U << 20;

bool has_magic(const std::uint8_t* data) {
  return std::equal(std::begin(kMagic), std::end(kMagic), data);
}

}  // namespace

std::uint32_t read_le32(const std::uint8_t* data) {
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8U) |
         (static_cast<std::uint32_t>(data[2]) << 16U) |
         (static_cast<std::uint32_t>(data[3]) << 24U);
}

void write_le32(std::uint8_t* data, std::uint32_t value) {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
  data[2] = static_cast<std::uint8_t>(value >> 16U);
  data[3] = static_cast<std::uint8_t>(value >> 24U);
}

float read_le_float(const std::uint8_t* data) {
  const std::uint32_t value = read_le32(data);
  float result = 0.0F;
  static_assert(sizeof(result) == sizeof(value), "unexpected float size");
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

std::uint32_t crc32_ieee(const std::uint8_t* data, std::size_t size) {
  std::uint32_t crc = 0xffffffffU;
  while (size-- != 0U) {
    crc ^= *data++;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1U) != 0U ? (crc >> 1U) ^ 0xedb88320U : crc >> 1U;
    }
  }
  return ~crc;
}

std::vector<std::uint8_t> build_control_frame(std::uint32_t packet_type,
                                              std::uint32_t first,
                                              std::uint32_t second) {
  std::vector<std::uint8_t> frame(32, 0);
  std::copy(std::begin(kMagic), std::end(kMagic), frame.begin());
  write_le32(frame.data() + 4, packet_type);
  write_le32(frame.data() + 8, static_cast<std::uint32_t>(frame.size()));
  write_le32(frame.data() + 12, first);
  write_le32(frame.data() + 16, second);
  write_le32(frame.data() + 20, crc32_ieee(frame.data() + kFrameHeaderSize, 8));
  frame[30] = 0x00;
  frame[31] = 0xff;
  return frame;
}

std::vector<std::uint8_t> build_time_sync_frame(std::uint32_t sec,
                                                std::uint32_t nsec) {
  if (nsec >= 1000000000U) return {};
  return build_control_frame(static_cast<std::uint32_t>(PacketType::TimeSync),
                             sec, nsec);
}

std::vector<std::uint8_t> build_user_command_frame(std::uint32_t command,
                                                   std::uint32_t value) {
  return build_control_frame(static_cast<std::uint32_t>(PacketType::Command),
                             command, value);
}

bool is_data_packet(std::uint32_t type) {
  return type == static_cast<std::uint32_t>(PacketType::Point3d) ||
         type == static_cast<std::uint32_t>(PacketType::Point2d) ||
         type == static_cast<std::uint32_t>(PacketType::Imu);
}

std::string packet_type_name(std::uint32_t type) {
  switch (static_cast<PacketType>(type)) {
    case PacketType::Ack: return "ack";
    case PacketType::Point3d: return "point3d";
    case PacketType::Point2d: return "point2d";
    case PacketType::Imu: return "imu";
    case PacketType::Version: return "version";
    case PacketType::TimeSync: return "time_sync";
    case PacketType::LegacyWorkMode: return "legacy_work_mode";
    case PacketType::Command: return "command";
    case PacketType::Parameter: return "parameter";
    case PacketType::WorkMode: return "work_mode";
    default: return "unknown";
  }
}

std::optional<Frame> decode_frame(const std::uint8_t* data, std::size_t size) {
  if (size < kMinimumFrameSize || !has_magic(data)) return std::nullopt;
  const std::uint32_t packet_size = read_le32(data + 8);
  if (packet_size != size || packet_size < kMinimumFrameSize ||
      packet_size > kMaximumFrameSize) {
    return std::nullopt;
  }

  Frame frame;
  frame.packet_type = read_le32(data + 4);
  frame.packet_size = packet_size;
  frame.bytes.assign(data, data + size);
  const std::size_t tail = size - kFrameTailSize;
  const std::uint32_t recorded_crc = read_le32(data + tail);
  frame.crc_ok =
      recorded_crc == crc32_ieee(data + kFrameHeaderSize,
                                 size - kFrameHeaderSize - kFrameTailSize);
  frame.tail_ok = data[size - 2] == 0x00 && data[size - 1] == 0xff;

  if (is_data_packet(frame.packet_type) && size >= 28) {
    frame.sequence = read_le32(data + 12);
    const std::uint32_t sec = read_le32(data + 20);
    const std::uint32_t nsec = read_le32(data + 24);
    if (nsec < 1000000000U) {
      frame.device_time_ns =
          static_cast<std::uint64_t>(sec) * 1000000000ULL + nsec;
    }
  }

  if (frame.packet_type == static_cast<std::uint32_t>(PacketType::Point3d) &&
      size >= 132) {
    frame.scan_period = read_le_float(data + 104);
    frame.time_increment = read_le_float(data + 124);
    frame.point_count = read_le32(data + 128);
  } else if (frame.packet_type ==
                 static_cast<std::uint32_t>(PacketType::Point2d) &&
             size >= 120) {
    frame.scan_period = read_le_float(data + 96);
    frame.time_increment = read_le_float(data + 116);
    frame.point_count = read_le32(data + 120);
  }
  return frame;
}

std::vector<Frame> StreamDecoder::append(const std::uint8_t* data,
                                         std::size_t size) {
  buffer_.insert(buffer_.end(), data, data + size);
  std::vector<Frame> frames;
  while (true) {
    auto magic = std::search(buffer_.begin(), buffer_.end(),
                             std::begin(kMagic), std::end(kMagic));
    if (magic != buffer_.begin()) {
      const std::size_t drop = static_cast<std::size_t>(magic - buffer_.begin());
      discarded_bytes_ += drop;
      buffer_.erase(buffer_.begin(), magic);
    }
    if (buffer_.size() < kFrameHeaderSize) break;
    const std::uint32_t packet_size = read_le32(buffer_.data() + 8);
    if (packet_size < kMinimumFrameSize || packet_size > kMaximumFrameSize) {
      buffer_.erase(buffer_.begin());
      ++discarded_bytes_;
      continue;
    }
    if (buffer_.size() < packet_size) break;
    auto frame = decode_frame(buffer_.data(), packet_size);
    if (frame) {
      frames.push_back(std::move(*frame));
      buffer_.erase(buffer_.begin(), buffer_.begin() + packet_size);
    } else {
      buffer_.erase(buffer_.begin());
      ++discarded_bytes_;
    }
  }
  return frames;
}

}  // namespace lidar_time
