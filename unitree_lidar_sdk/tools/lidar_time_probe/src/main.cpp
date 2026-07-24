#include "protocol.hpp"
#include "unitree_lidar_sdk.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/errqueue.h>
#include <linux/net_tstamp.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using lidar_time::Frame;
using lidar_time::StreamDecoder;

namespace {

volatile sig_atomic_t g_stop = 0;

void signal_handler(int) { g_stop = 1; }

std::uint64_t clock_ns(clockid_t id) {
  timespec ts{};
  if (clock_gettime(id, &ts) != 0) throw std::runtime_error("clock_gettime failed");
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
}

struct Args {
  std::string command;
  std::map<std::string, std::string> values;
  std::vector<std::string> flags;

  bool has(const std::string& name) const {
    return std::find(flags.begin(), flags.end(), name) != flags.end() ||
           values.count(name) != 0;
  }
  std::string get(const std::string& name, const std::string& fallback = {}) const {
    auto it = values.find(name);
    return it == values.end() ? fallback : it->second;
  }
  int get_int(const std::string& name, int fallback) const {
    auto it = values.find(name);
    return it == values.end() ? fallback : std::stoi(it->second);
  }
  std::vector<double> get_double_list(const std::string& name) const {
    std::vector<double> result;
    const auto text = get(name);
    if (text.empty()) return result;
    std::istringstream input(text);
    std::string item;
    while (std::getline(input, item, ',')) {
      const double value = std::stod(item);
      if (value < 0.0) throw std::runtime_error(name + " cannot be negative");
      result.push_back(value);
    }
    if (!std::is_sorted(result.begin(), result.end())) {
      throw std::runtime_error(name + " must be sorted");
    }
    return result;
  }
};

Args parse_args(int argc, char** argv) {
  if (argc < 2) return {};
  Args args;
  args.command = argv[1];
  for (int i = 2; i < argc; ++i) {
    std::string key = argv[i];
    if (key.rfind("--", 0) != 0) throw std::runtime_error("unexpected argument: " + key);
    if (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) {
      args.values[key] = argv[++i];
    } else {
      args.flags.push_back(key);
    }
  }
  return args;
}

void usage() {
  std::cout
      << "Usage:\n"
      << "  unilidar_time_probe capture --transport udp --duration SEC --output DIR\n"
      << "      [--sync-at SEC,SEC] [--latency-at SEC,SEC]\n"
      << "      [--allow-device-time-change]\n"
      << "  unilidar_time_probe inspect --transport udp|serial [--duration SEC]\n"
      << "  unilidar_time_probe sdk-stability --duration SEC [--cloud-scan-num N]\n"
      << "  unilidar_time_probe control --transport udp|serial --action sync|latency|mode\n"
      << "\nUDP defaults: lidar 192.168.1.62:6101, local 192.168.1.2:6201\n"
      << "Serial default: /dev/ttyCH343USB0 at 4000000 baud\n";
}

std::string read_file(const fs::path& path) {
  std::ifstream input(path);
  std::ostringstream out;
  out << input.rdbuf();
  return out.str();
}

void verify_serial_device(const std::string& device) {
  if (device == "/dev/ttyACM0") {
    throw std::runtime_error("/dev/ttyACM0 is the Embedfire CMSIS-DAP; refusing it");
  }
  const fs::path name = fs::path(device).filename();
  const fs::path uevent = fs::path("/sys/class/tty") / name / "device/../uevent";
  std::error_code ec;
  const fs::path resolved = fs::weakly_canonical(uevent, ec);
  std::string identity;
  if (!ec && fs::exists(resolved)) identity = read_file(resolved);
  if (identity.find("PRODUCT=1a86/55d3/") == std::string::npos) {
    throw std::runtime_error("serial device is not the expected CH343 1a86:55d3: " +
                             device);
  }
}

class SessionWriter {
 public:
  explicit SessionWriter(const fs::path& output) : output_(output) {
    fs::create_directories(output_);
    packets_.open(output_ / "packets.csv");
    clocks_.open(output_ / "clock_map.csv");
    stats_.open(output_ / "system_stats.csv");
    controls_.open(output_ / "control_events.csv");
    wire_.open(output_ / "udp_datagrams.bin", std::ios::binary);
    if (!packets_ || !clocks_ || !stats_ || !controls_ || !wire_) {
      throw std::runtime_error("cannot create output files");
    }
    packets_
        << "transport,packet_type,packet_name,sequence,frame_size,crc_ok,tail_ok,"
           "device_time_ns,receive_reference_kind,receive_reference_realtime_ns,"
           "kernel_rx_realtime_ns,kernel_rx_monotonic_raw_ns,rx_queue_overflow,"
           "app_before_realtime_ns,app_before_monotonic_raw_ns,"
           "app_after_realtime_ns,app_after_monotonic_raw_ns,"
           "app_after_boottime_ns,parse_done_realtime_ns,"
           "parse_done_monotonic_raw_ns,sync_generation,"
           "scan_period_ns,time_increment_ns,point_count,last_point_time_ns,"
           "scan_end_time_ns,apparent_gap_ns,kernel_to_app_ns,discarded_stream_bytes\n";
    clocks_ << "monotonic_raw_ns,boottime_ns,realtime_before_ns,realtime_after_ns,"
               "realtime_mid_ns,uncertainty_ns\n";
    stats_ << "monotonic_raw_ns,loadavg\n";
    controls_ << "event_id,action,phase,scheduled_elapsed_ns,encoded_realtime_ns,"
                 "syscall_before_realtime_ns,syscall_after_realtime_ns,"
                 "kernel_tx_realtime_ns,command_staleness_ns,"
                 "first_rx_realtime_ns,first_packet_type,first_sequence,"
                 "first_device_time_ns,first_apparent_gap_ns\n";
  }

  void write_clock_sample() {
    const auto r1 = clock_ns(CLOCK_REALTIME);
    const auto mono = clock_ns(CLOCK_MONOTONIC_RAW);
    const auto boot = clock_ns(CLOCK_BOOTTIME);
    const auto r2 = clock_ns(CLOCK_REALTIME);
    clocks_ << mono << ',' << boot << ',' << r1 << ',' << r2 << ','
            << r1 + (r2 - r1) / 2 << ',' << (r2 - r1) / 2 << '\n';
    std::ifstream load("/proc/loadavg");
    std::string loadavg;
    std::getline(load, loadavg);
    std::replace(loadavg.begin(), loadavg.end(), ',', ';');
    stats_ << mono << ",\"" << loadavg << "\"\n";
  }

  void write_frame(const std::string& transport, const Frame& frame,
                   std::uint64_t kernel_rx, std::uint32_t rx_overflow,
                   std::uint64_t app_before, std::uint64_t mono_before,
                   std::uint64_t app_after, std::uint64_t mono_after,
                   std::uint64_t boot_after, std::uint64_t parse_done,
                   std::uint64_t parse_mono, std::uint64_t sync_generation,
                   std::size_t discarded) {
    const std::uint64_t device = frame.device_time_ns.value_or(0);
    const std::uint64_t scan_ns =
        frame.scan_period ? static_cast<std::uint64_t>(*frame.scan_period * 1e9) : 0;
    const std::uint64_t increment_ns =
        frame.time_increment
            ? static_cast<std::uint64_t>(*frame.time_increment * 1e9)
            : 0;
    const std::uint64_t count = frame.point_count.value_or(0);
    const std::uint64_t last_point =
        device != 0 && count != 0 ? device + (count - 1) * increment_ns : 0;
    const std::uint64_t scan_end = device != 0 ? device + scan_ns : 0;
    const std::uint64_t receive_reference = kernel_rx != 0 ? kernel_rx : app_after;
    const std::uint64_t kernel_rx_mono =
        kernel_rx != 0 && app_after >= kernel_rx
            ? mono_after - std::min(mono_after, app_after - kernel_rx)
            : 0;
    const std::int64_t gap =
        device != 0
            ? static_cast<std::int64_t>(receive_reference) -
                  static_cast<std::int64_t>(device)
            : 0;
    const std::int64_t kernel_to_app =
        kernel_rx != 0 ? static_cast<std::int64_t>(app_after - kernel_rx) : 0;
    packets_ << transport << ',' << frame.packet_type << ','
             << lidar_time::packet_type_name(frame.packet_type) << ','
             << frame.sequence.value_or(0) << ',' << frame.packet_size << ','
             << frame.crc_ok << ',' << frame.tail_ok << ',' << device << ','
             << (kernel_rx != 0 ? "kernel_software_rx" : "tty_read_end") << ','
             << receive_reference << ',' << kernel_rx << ',' << kernel_rx_mono
             << ',' << rx_overflow << ',' << app_before << ',' << mono_before << ','
             << app_after << ',' << mono_after << ',' << boot_after << ','
             << parse_done << ',' << parse_mono << ',' << sync_generation << ','
             << scan_ns << ',' << increment_ns << ','
             << count << ',' << last_point << ',' << scan_end << ',' << gap << ','
             << kernel_to_app << ',' << discarded << '\n';
  }

  void write_datagram(std::uint64_t kernel_rx, const std::uint8_t* data,
                      std::uint32_t size) {
    wire_.write(reinterpret_cast<const char*>(&kernel_rx), sizeof(kernel_rx));
    wire_.write(reinterpret_cast<const char*>(&size), sizeof(size));
    wire_.write(reinterpret_cast<const char*>(data), size);
  }

  void write_control_tx(std::uint64_t id, const std::string& action,
                        std::uint64_t scheduled, std::uint64_t encoded,
                        std::uint64_t before, std::uint64_t after,
                        std::uint64_t kernel_tx) {
    const std::int64_t stale =
        kernel_tx && encoded
            ? static_cast<std::int64_t>(kernel_tx) -
                  static_cast<std::int64_t>(encoded)
            : 0;
    controls_ << id << ',' << action << ",tx," << scheduled << ',' << encoded
              << ',' << before << ',' << after << ',' << kernel_tx << ','
              << stale << ",0,0,0,0,0\n";
  }

  void write_first_rx(std::uint64_t id, const std::string& action,
                      std::uint64_t receive, const Frame& frame) {
    const auto device = frame.device_time_ns.value_or(0);
    const std::int64_t gap =
        device ? static_cast<std::int64_t>(receive) -
                     static_cast<std::int64_t>(device)
               : 0;
    controls_ << id << ',' << action
              << ",first_rx,0,0,0,0,0,0," << receive << ','
              << frame.packet_type << ',' << frame.sequence.value_or(0) << ','
              << device << ',' << gap << '\n';
  }

  const fs::path& output() const { return output_; }

 private:
  fs::path output_;
  std::ofstream packets_;
  std::ofstream clocks_;
  std::ofstream stats_;
  std::ofstream controls_;
  std::ofstream wire_;
};

void write_manifest(const fs::path& output, const Args& args,
                    const std::string& transport) {
  std::ofstream file(output / "manifest.json");
  const auto now = clock_ns(CLOCK_REALTIME);
  file << "{\n"
       << "  \"schema_version\": 2,\n"
       << "  \"transport\": \"" << transport << "\",\n"
       << "  \"start_realtime_ns\": " << now << ",\n"
       << "  \"lidar_ip\": \"" << args.get("--lidar-ip", "192.168.1.62") << "\",\n"
       << "  \"local_ip\": \"" << args.get("--local-ip", "192.168.1.2") << "\",\n"
       << "  \"lidar_port\": " << args.get_int("--lidar-port", 6101) << ",\n"
       << "  \"local_port\": " << args.get_int("--local-port", 6201) << ",\n"
       << "  \"sync_at\": \"" << args.get("--sync-at") << "\",\n"
       << "  \"latency_at\": \"" << args.get("--latency-at") << "\"\n"
       << "}\n";
}

struct RxMetadata {
  std::uint64_t timestamp_ns{};
  std::uint32_t queue_overflow{};
};

RxMetadata extract_rx_metadata(msghdr& message) {
  RxMetadata metadata;
  for (cmsghdr* cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
       cmsg = CMSG_NXTHDR(&message, cmsg)) {
    if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMPING) {
      const auto* stamps = reinterpret_cast<const timespec*>(CMSG_DATA(cmsg));
      const timespec& ts = stamps[0];
      if (ts.tv_sec != 0 || ts.tv_nsec != 0) {
        metadata.timestamp_ns =
            static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
      }
    } else if (cmsg->cmsg_level == SOL_SOCKET &&
               cmsg->cmsg_type == SO_RXQ_OVFL &&
               cmsg->cmsg_len >= CMSG_LEN(sizeof(std::uint32_t))) {
      std::memcpy(&metadata.queue_overflow, CMSG_DATA(cmsg),
                  sizeof(metadata.queue_overflow));
    }
  }
  return metadata;
}

std::uint64_t read_tx_timestamp(int fd) {
  std::array<std::uint8_t, 256> control{};
  std::array<std::uint8_t, 1> payload{};
  iovec iov{payload.data(), payload.size()};
  msghdr message{};
  message.msg_iov = &iov;
  message.msg_iovlen = 1;
  message.msg_control = control.data();
  message.msg_controllen = control.size();

  for (int attempt = 0; attempt < 20; ++attempt) {
    const ssize_t received = recvmsg(fd, &message, MSG_ERRQUEUE | MSG_DONTWAIT);
    if (received >= 0) {
      for (cmsghdr* cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
           cmsg = CMSG_NXTHDR(&message, cmsg)) {
        if (cmsg->cmsg_level == SOL_SOCKET &&
            cmsg->cmsg_type == SCM_TIMESTAMPING) {
          const auto* stamps =
              reinterpret_cast<const timespec*>(CMSG_DATA(cmsg));
          if (stamps[0].tv_sec != 0 || stamps[0].tv_nsec != 0) {
            return static_cast<std::uint64_t>(stamps[0].tv_sec) *
                       1000000000ULL +
                   stamps[0].tv_nsec;
          }
        }
      }
      return 0;
    }
    if (errno != EAGAIN && errno != EWOULDBLOCK) return 0;
    pollfd item{fd, POLLERR, 0};
    poll(&item, 1, 1);
  }
  return 0;
}

int open_udp(const Args& args) {
  const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) throw std::runtime_error("socket: " + std::string(strerror(errno)));
  const int timestamp_flags = SOF_TIMESTAMPING_RX_SOFTWARE |
                              SOF_TIMESTAMPING_TX_SOFTWARE |
                              SOF_TIMESTAMPING_SOFTWARE |
                              SOF_TIMESTAMPING_OPT_ID;
  if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPING, &timestamp_flags,
                 sizeof(timestamp_flags)) != 0) {
    close(fd);
    throw std::runtime_error("SO_TIMESTAMPING unavailable: " +
                             std::string(strerror(errno)));
  }
  int overflow = 1;
  setsockopt(fd, SOL_SOCKET, SO_RXQ_OVFL, &overflow, sizeof(overflow));
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(args.get_int("--local-port", 6201));
  if (inet_pton(AF_INET, args.get("--local-ip", "192.168.1.2").c_str(),
                &local.sin_addr) != 1) {
    close(fd);
    throw std::runtime_error("invalid local IP");
  }
  if (bind(fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) != 0) {
    const std::string error = strerror(errno);
    close(fd);
    throw std::runtime_error("bind: " + error);
  }
  sockaddr_in remote{};
  remote.sin_family = AF_INET;
  remote.sin_port = htons(args.get_int("--lidar-port", 6101));
  if (inet_pton(AF_INET, args.get("--lidar-ip", "192.168.1.62").c_str(),
                &remote.sin_addr) != 1 ||
      connect(fd, reinterpret_cast<sockaddr*>(&remote), sizeof(remote)) != 0) {
    const std::string error = strerror(errno);
    close(fd);
    throw std::runtime_error("connect UDP peer: " + error);
  }
  return fd;
}

std::size_t run_udp_capture(const Args& args, SessionWriter* writer, int duration) {
  const auto sync_at = args.get_double_list("--sync-at");
  const auto latency_at = args.get_double_list("--latency-at");
  if (!sync_at.empty() && !args.has("--allow-device-time-change")) {
    throw std::runtime_error(
        "--sync-at requires --allow-device-time-change");
  }
  const int fd = open_udp(args);
  StreamDecoder decoder;
  std::size_t frame_count = 0;
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::seconds(duration);
  auto next_clock = start;
  std::size_t sync_index = 0;
  std::size_t latency_index = 0;
  std::uint64_t event_id = 0;
  std::uint64_t sync_generation = 0;
  std::optional<std::pair<std::uint64_t, std::string>> pending_first_rx;
  std::array<std::uint8_t, 65536> data{};
  std::array<std::uint8_t, 512> control{};

  while (!g_stop && std::chrono::steady_clock::now() < deadline) {
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(now - start).count();
    const double elapsed = static_cast<double>(elapsed_ns) / 1e9;
    while (sync_index < sync_at.size() && elapsed >= sync_at[sync_index]) {
      const auto encoded = clock_ns(CLOCK_REALTIME);
      const auto sec = static_cast<std::uint32_t>(encoded / 1000000000ULL);
      const auto nsec = static_cast<std::uint32_t>(encoded % 1000000000ULL);
      const auto frame = lidar_time::build_time_sync_frame(sec, nsec);
      const auto before = clock_ns(CLOCK_REALTIME);
      const ssize_t sent = send(fd, frame.data(), frame.size(), 0);
      const auto after = clock_ns(CLOCK_REALTIME);
      if (sent != static_cast<ssize_t>(frame.size())) {
        close(fd);
        throw std::runtime_error("failed to send time-sync frame");
      }
      const auto kernel_tx = read_tx_timestamp(fd);
      ++event_id;
      ++sync_generation;
      if (writer) {
        writer->write_control_tx(
            event_id, "sync",
            static_cast<std::uint64_t>(sync_at[sync_index] * 1e9), encoded,
            before, after, kernel_tx);
      }
      pending_first_rx = std::make_pair(event_id, "sync");
      ++sync_index;
    }
    while (latency_index < latency_at.size() &&
           elapsed >= latency_at[latency_index]) {
      const auto frame = lidar_time::build_user_command_frame(6, 0);
      const auto before = clock_ns(CLOCK_REALTIME);
      const ssize_t sent = send(fd, frame.data(), frame.size(), 0);
      const auto after = clock_ns(CLOCK_REALTIME);
      if (sent != static_cast<ssize_t>(frame.size())) {
        close(fd);
        throw std::runtime_error("failed to send latency frame");
      }
      const auto kernel_tx = read_tx_timestamp(fd);
      ++event_id;
      if (writer) {
        writer->write_control_tx(
            event_id, "latency",
            static_cast<std::uint64_t>(latency_at[latency_index] * 1e9), 0,
            before, after, kernel_tx);
      }
      ++latency_index;
    }
    pollfd item{fd, POLLIN, 0};
    const int ready = poll(&item, 1, 100);
    if (ready < 0 && errno != EINTR) throw std::runtime_error("poll failed");
    if (std::chrono::steady_clock::now() >= next_clock) {
      if (writer) writer->write_clock_sample();
      next_clock += std::chrono::seconds(1);
    }
    if (ready <= 0 || (item.revents & POLLIN) == 0) continue;

    sockaddr_in source{};
    iovec iov{data.data(), data.size()};
    msghdr message{};
    message.msg_name = &source;
    message.msg_namelen = sizeof(source);
    message.msg_iov = &iov;
    message.msg_iovlen = 1;
    message.msg_control = control.data();
    message.msg_controllen = control.size();
    const auto before = clock_ns(CLOCK_REALTIME);
    const auto mono_before = clock_ns(CLOCK_MONOTONIC_RAW);
    const ssize_t received = recvmsg(fd, &message, 0);
    const auto after = clock_ns(CLOCK_REALTIME);
    const auto mono_after = clock_ns(CLOCK_MONOTONIC_RAW);
    const auto boot_after = clock_ns(CLOCK_BOOTTIME);
    if (received <= 0) continue;
    if ((message.msg_flags & MSG_TRUNC) != 0) {
      std::cerr << "warning: truncated UDP datagram\n";
      continue;
    }
    const auto metadata = extract_rx_metadata(message);
    if (writer) {
      writer->write_datagram(metadata.timestamp_ns, data.data(),
                             static_cast<std::uint32_t>(received));
    }
    auto frames = decoder.append(data.data(), static_cast<std::size_t>(received));
    const auto parsed = clock_ns(CLOCK_REALTIME);
    const auto parsed_mono = clock_ns(CLOCK_MONOTONIC_RAW);
    for (const auto& frame : frames) {
      ++frame_count;
      if (pending_first_rx && frame.device_time_ns) {
        if (writer) {
          writer->write_first_rx(pending_first_rx->first,
                                 pending_first_rx->second,
                                 metadata.timestamp_ns, frame);
        }
        pending_first_rx.reset();
      }
      if (writer) {
        writer->write_frame("udp", frame, metadata.timestamp_ns,
                            metadata.queue_overflow, before, mono_before, after,
                            mono_after, boot_after, parsed, parsed_mono,
                            sync_generation, decoder.discarded_bytes());
      }
    }
  }
  close(fd);
  return frame_count;
}

speed_t baud_constant(int baud) {
  if (baud == 4000000) return B4000000;
  if (baud == 115200) return B115200;
  throw std::runtime_error("unsupported baudrate (supported: 4000000, 115200)");
}

int open_serial(const Args& args) {
  const std::string device = args.get("--device", "/dev/ttyCH343USB0");
  verify_serial_device(device);
  const int fd = open(device.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) throw std::runtime_error("open serial: " + std::string(strerror(errno)));
  if (ioctl(fd, TIOCEXCL) != 0) {
    const std::string error = strerror(errno);
    close(fd);
    throw std::runtime_error("cannot lock serial device exclusively: " + error);
  }
  termios tty{};
  if (tcgetattr(fd, &tty) != 0) {
    close(fd);
    throw std::runtime_error("tcgetattr failed");
  }
  cfmakeraw(&tty);
  const speed_t speed = baud_constant(args.get_int("--baudrate", 4000000));
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &tty) != 0) {
    close(fd);
    throw std::runtime_error("tcsetattr failed: " + std::string(strerror(errno)));
  }
  return fd;
}

std::size_t run_serial_capture(const Args& args, SessionWriter* writer, int duration) {
  const int fd = open_serial(args);
  StreamDecoder decoder;
  std::size_t frame_count = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(duration);
  auto next_clock = std::chrono::steady_clock::now();
  std::array<std::uint8_t, 16384> data{};
  while (!g_stop && std::chrono::steady_clock::now() < deadline) {
    pollfd item{fd, POLLIN, 0};
    const int ready = poll(&item, 1, 100);
    if (ready < 0 && errno != EINTR) throw std::runtime_error("serial poll failed");
    if (std::chrono::steady_clock::now() >= next_clock) {
      if (writer) writer->write_clock_sample();
      next_clock += std::chrono::seconds(1);
    }
    if (ready <= 0 || (item.revents & POLLIN) == 0) continue;
    const auto before = clock_ns(CLOCK_REALTIME);
    const auto mono_before = clock_ns(CLOCK_MONOTONIC_RAW);
    const ssize_t received = read(fd, data.data(), data.size());
    const auto after = clock_ns(CLOCK_REALTIME);
    const auto mono_after = clock_ns(CLOCK_MONOTONIC_RAW);
    const auto boot_after = clock_ns(CLOCK_BOOTTIME);
    if (received <= 0) continue;
    auto frames = decoder.append(data.data(), static_cast<std::size_t>(received));
    const auto parsed = clock_ns(CLOCK_REALTIME);
    const auto parsed_mono = clock_ns(CLOCK_MONOTONIC_RAW);
    for (const auto& frame : frames) {
      ++frame_count;
      if (writer) {
        writer->write_frame("serial", frame, 0, 0, before, mono_before, after,
                            mono_after, boot_after, parsed, parsed_mono, 0,
                            decoder.discarded_bytes());
      }
    }
  }
  close(fd);
  return frame_count;
}

int run_capture(const Args& args, bool inspect) {
  const std::string transport = args.get("--transport");
  if (transport != "udp" && transport != "serial") {
    throw std::runtime_error("--transport must be udp or serial");
  }
  const int duration = args.get_int("--duration", inspect ? 5 : 60);
  std::optional<SessionWriter> writer;
  if (!inspect) {
    const std::string output = args.get("--output");
    if (output.empty()) throw std::runtime_error("--output is required");
    writer.emplace(output);
    write_manifest(writer->output(), args, transport);
  }
  const std::size_t frames =
      transport == "udp" ? run_udp_capture(args, writer ? &*writer : nullptr, duration)
                         : run_serial_capture(args, writer ? &*writer : nullptr, duration);
  std::cout << "{\"transport\":\"" << transport << "\",\"frames\":" << frames
            << ",\"duration_seconds\":" << duration << "}\n";
  return frames == 0 ? 3 : 0;
}

struct SdkHandle {
  unilidar_sdk2::UnitreeLidarReader* reader{};
  std::string transport;

  SdkHandle(unilidar_sdk2::UnitreeLidarReader* value, std::string kind)
      : reader(value), transport(std::move(kind)) {}
  SdkHandle(const SdkHandle&) = delete;
  SdkHandle& operator=(const SdkHandle&) = delete;
  SdkHandle(SdkHandle&& other) noexcept
      : reader(other.reader), transport(std::move(other.transport)) {
    other.reader = nullptr;
  }

  ~SdkHandle() {
    // The vendor interface has no virtual destructor, and the supplied
    // UDPHandler destructor recursively calls itself on this SDK build.
    // Process teardown safely reclaims the allocation and closes the fd.
  }
};

SdkHandle initialize_sdk(const Args& args, const std::string& transport) {
  SdkHandle handle{unilidar_sdk2::createUnitreeLidarReader(), transport};
  auto* reader = handle.reader;
  int result = -1;
  if (transport == "udp") {
    result = reader->initializeUDP(
        args.get_int("--lidar-port", 6101),
        args.get("--lidar-ip", "192.168.1.62"),
        args.get_int("--local-port", 6201),
        args.get("--local-ip", "192.168.1.2"), 1, false);
  } else {
    const std::string device = args.get("--device", "/dev/ttyCH343USB0");
    verify_serial_device(device);
    result = reader->initializeSerial(device, args.get_int("--baudrate", 4000000),
                                      1, false);
  }
  if (result != 0) throw std::runtime_error("vendor SDK initialization failed");
  return handle;
}

struct StabilityStats {
  std::size_t count{};
  double min_us{};
  double median_us{};
  double p95_us{};
  double p99_us{};
  double max_us{};
  double peak_to_peak_us{};
  double drift_us{};
};

StabilityStats summarize_us(const std::vector<double>& values) {
  StabilityStats result;
  result.count = values.size();
  if (values.empty()) return result;
  std::vector<double> sorted = values;
  std::sort(sorted.begin(), sorted.end());
  const auto percentile = [&](double p) {
    const auto index = static_cast<std::size_t>(
        std::llround(p * static_cast<double>(sorted.size() - 1)));
    return sorted[index];
  };
  result.min_us = sorted.front();
  result.median_us = percentile(0.50);
  result.p95_us = percentile(0.95);
  result.p99_us = percentile(0.99);
  result.max_us = sorted.back();
  result.peak_to_peak_us = result.max_us - result.min_us;
  result.drift_us = values.back() - values.front();
  return result;
}

void print_stats(const char* name, const StabilityStats& stats) {
  std::cout << '"' << name << "\":{\"count\":" << stats.count
            << ",\"min_us\":" << stats.min_us
            << ",\"median_us\":" << stats.median_us
            << ",\"p95_us\":" << stats.p95_us
            << ",\"p99_us\":" << stats.p99_us
            << ",\"max_us\":" << stats.max_us
            << ",\"peak_to_peak_us\":" << stats.peak_to_peak_us
            << ",\"first_to_last_drift_us\":" << stats.drift_us << '}';
}

int run_sdk_stability(const Args& args) {
  const int duration = args.get_int("--duration", 30);
  const int cloud_scan_num = args.get_int("--cloud-scan-num", 18);
  if (duration <= 0 || cloud_scan_num <= 0 || cloud_scan_num > 300) {
    throw std::runtime_error("invalid duration or cloud scan count");
  }
  SdkHandle handle{unilidar_sdk2::createUnitreeLidarReader(), "udp"};
  auto* reader = handle.reader;
  if (reader->initializeUDP(
          args.get_int("--lidar-port", 6101),
          args.get("--lidar-ip", "192.168.1.62"),
          args.get_int("--local-port", 6201),
          args.get("--local-ip", "192.168.1.2"),
          static_cast<std::uint16_t>(cloud_scan_num), true) != 0) {
    throw std::runtime_error("vendor SDK UDP initialization failed");
  }

  std::vector<double> imu_after_minus_stamp_us;
  std::vector<double> cloud_after_minus_start_us;
  std::vector<double> cloud_after_minus_end_us;
  std::size_t rejected_clouds = 0;
  const auto measurement_start = std::chrono::steady_clock::now();
  const auto deadline =
      measurement_start + std::chrono::seconds(duration);
  while (!g_stop && std::chrono::steady_clock::now() < deadline) {
    const int type = reader->runParse();
    const std::uint64_t after_ns = clock_ns(CLOCK_REALTIME);
    if (std::chrono::steady_clock::now() - measurement_start <
        std::chrono::seconds(2)) {
      continue;
    }
    if (type == LIDAR_IMU_DATA_PACKET_TYPE) {
      unilidar_sdk2::LidarImuData imu{};
      if (reader->getImuData(imu)) {
        const std::uint64_t stamp_ns =
            static_cast<std::uint64_t>(imu.info.stamp.sec) * 1000000000ULL +
            imu.info.stamp.nsec;
        imu_after_minus_stamp_us.push_back(
            static_cast<double>(after_ns - stamp_ns) / 1000.0);
      }
    } else if (type == LIDAR_POINT_DATA_PACKET_TYPE) {
      unilidar_sdk2::PointCloudUnitree cloud;
      if (reader->getPointCloud(cloud) && !cloud.points.empty()) {
        double max_relative = 0.0;
        for (const auto& point : cloud.points) {
          max_relative = std::max(max_relative, static_cast<double>(point.time));
        }
        const double after_seconds = static_cast<double>(after_ns) / 1.0e9;
        const double age = after_seconds - cloud.stamp;
        if (!std::isfinite(cloud.stamp) || cloud.stamp <= 0.0 ||
            !std::isfinite(max_relative) || max_relative < 0.0 ||
            max_relative > 1.0 || age < 0.0 || age > 1.0) {
          ++rejected_clouds;
          continue;
        }
        cloud_after_minus_start_us.push_back(
            age * 1.0e6);
        cloud_after_minus_end_us.push_back(
            (after_seconds - cloud.stamp - max_relative) * 1.0e6);
      }
    }
  }

  std::cout << std::fixed << std::setprecision(3) << '{';
  print_stats("imu_after_minus_stamp", summarize_us(imu_after_minus_stamp_us));
  std::cout << ',';
  print_stats("cloud_after_minus_start",
              summarize_us(cloud_after_minus_start_us));
  std::cout << ',';
  print_stats("cloud_after_minus_end", summarize_us(cloud_after_minus_end_us));
  std::cout << ",\"duration_seconds\":" << duration
            << ",\"cloud_scan_num\":" << cloud_scan_num
            << ",\"warmup_seconds\":2"
            << ",\"rejected_clouds\":" << rejected_clouds << "}\n";
  return imu_after_minus_stamp_us.empty() || cloud_after_minus_end_us.empty() ? 3 : 0;
}

int run_control(const Args& args) {
  const std::string transport = args.get("--transport");
  const std::string action = args.get("--action");
  if (transport != "udp" && transport != "serial") {
    throw std::runtime_error("--transport must be udp or serial");
  }
  if (action == "sync" && !args.has("--allow-device-time-change")) {
    throw std::runtime_error("sync requires --allow-device-time-change");
  }
  if (action == "mode" && !args.has("--allow-mode-switch")) {
    throw std::runtime_error("mode requires --allow-mode-switch");
  }
  auto handle = initialize_sdk(args, transport);
  auto* reader = handle.reader;
  const auto before = clock_ns(CLOCK_REALTIME);
  if (action == "sync") {
    reader->syncLidarTimeStamp();
  } else if (action == "mode") {
    const int mode = args.get_int("--mode", -1);
    if (mode != 0 && mode != 8) throw std::runtime_error("--mode must be 0 or 8");
    reader->setLidarWorkMode(static_cast<std::uint32_t>(mode));
  } else if (action == "latency") {
    double delay = 0.0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline && !reader->getTimeDelay(delay)) {
      reader->runParse();
    }
    if (delay <= 0.0) throw std::runtime_error("vendor latency response timed out");
    const auto after = clock_ns(CLOCK_REALTIME);
    std::cout << "{\"action\":\"latency\",\"before_ns\":" << before
              << ",\"after_ns\":" << after
              << ",\"vendor_reported_delay_seconds\":" << std::setprecision(12)
              << delay << "}\n";
    return 0;
  } else {
    throw std::runtime_error("--action must be sync, latency, or mode");
  }
  const auto after = clock_ns(CLOCK_REALTIME);
  std::cout << "{\"action\":\"" << action << "\",\"before_ns\":" << before
            << ",\"after_ns\":" << after << "}\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  signal(SIGINT, signal_handler);
  signal(SIGTERM, signal_handler);
  try {
    const Args args = parse_args(argc, argv);
    if (args.command.empty() || args.has("--help")) {
      usage();
      return args.command.empty() ? 2 : 0;
    }
    if (args.command == "capture") return run_capture(args, false);
    if (args.command == "inspect") return run_capture(args, true);
    if (args.command == "sdk-stability") return run_sdk_stability(args);
    if (args.command == "control") return run_control(args);
    usage();
    return 2;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n';
    return 1;
  }
}
