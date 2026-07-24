#include "protocol.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <vector>

namespace {

void put_u32(std::vector<std::uint8_t>& data, std::size_t offset,
             std::uint32_t value) {
  data[offset] = value & 0xffU;
  data[offset + 1] = (value >> 8U) & 0xffU;
  data[offset + 2] = (value >> 16U) & 0xffU;
  data[offset + 3] = (value >> 24U) & 0xffU;
}

void put_float(std::vector<std::uint8_t>& data, std::size_t offset, float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  put_u32(data, offset, bits);
}

std::vector<std::uint8_t> point_frame() {
  std::vector<std::uint8_t> frame(1044, 0);
  std::copy(std::begin(lidar_time::kMagic), std::end(lidar_time::kMagic),
            frame.begin());
  put_u32(frame, 4, 102);
  put_u32(frame, 8, frame.size());
  put_u32(frame, 12, 42);
  put_u32(frame, 16, 1020);
  put_u32(frame, 20, 1234);
  put_u32(frame, 24, 5678);
  put_float(frame, 104, 0.1F);
  put_float(frame, 124, 0.0005F);
  put_u32(frame, 128, 200);
  const std::size_t tail = frame.size() - lidar_time::kFrameTailSize;
  put_u32(frame, tail,
          lidar_time::crc32_ieee(frame.data() + lidar_time::kFrameHeaderSize,
                                 tail - lidar_time::kFrameHeaderSize));
  frame[frame.size() - 2] = 0x00;
  frame[frame.size() - 1] = 0xff;
  return frame;
}

}  // namespace

int main() {
  const std::uint8_t known[] = "123456789";
  assert(lidar_time::crc32_ieee(known, 9) == 0xcbf43926U);

  auto bytes = point_frame();
  auto decoded = lidar_time::decode_frame(bytes.data(), bytes.size());
  assert(decoded);
  assert(decoded->packet_type == 102);
  assert(decoded->sequence == 42);
  assert(decoded->device_time_ns == 1234000005678ULL);
  assert(decoded->crc_ok);
  assert(decoded->tail_ok);
  assert(decoded->point_count == 200);
  assert(std::abs(*decoded->scan_period - 0.1F) < 1e-6F);
  assert(std::abs(*decoded->time_increment - 0.0005F) < 1e-8F);

  auto sync = lidar_time::build_time_sync_frame(1234, 5678);
  assert(sync.size() == 32);
  decoded = lidar_time::decode_frame(sync.data(), sync.size());
  assert(decoded && decoded->packet_type == 106);
  assert(decoded->crc_ok && decoded->tail_ok);
  assert(lidar_time::read_le32(sync.data() + 12) == 1234);
  assert(lidar_time::read_le32(sync.data() + 16) == 5678);
  assert(lidar_time::build_time_sync_frame(1, 1000000000U).empty());

  auto latency = lidar_time::build_user_command_frame(6, 0);
  decoded = lidar_time::decode_frame(latency.data(), latency.size());
  assert(decoded && decoded->packet_type == 2000 && decoded->crc_ok);

  lidar_time::StreamDecoder stream;
  const std::uint8_t noise[] = {1, 2, 3, 4, 5};
  auto frames = stream.append(noise, sizeof(noise));
  assert(frames.empty());
  frames = stream.append(bytes.data(), 17);
  assert(frames.empty());
  frames = stream.append(bytes.data() + 17, bytes.size() - 17);
  assert(frames.size() == 1);
  assert(stream.discarded_bytes() == sizeof(noise));

  bytes[100] ^= 0x80;
  decoded = lidar_time::decode_frame(bytes.data(), bytes.size());
  assert(decoded && !decoded->crc_ok);

  std::cout << "protocol tests passed\n";
  return 0;
}
