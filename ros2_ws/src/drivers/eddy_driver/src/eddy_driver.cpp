#include "eddy_driver/eddy_driver.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <vector>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace eddy_driver
{
namespace
{
constexpr uint16_t UDP_PORT = 8080;

uint64_t system_time_now_ns()
{
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
}
}  // namespace

EddyDriver::EddyDriver() = default;

EddyDriver::~EddyDriver()
{
  disconnect();
}

bool EddyDriver::connect(
  const std::string & device,
  int baud,
  std::size_t queue_capacity)
{
  if (is_connected()) {
    return true;
  }

  disconnect();
  udp_ = false;
  if (!open_serial(device, baud)) return false;
  start_receiver(queue_capacity);
  return true;
}

bool EddyDriver::connect_udp(const std::string & host_ip, const std::string & device_ip,
                             std::size_t queue_capacity)
{
  if (is_connected()) return true;
  disconnect();
  sockaddr_in local{};
  local.sin_family = AF_INET;
  local.sin_port = htons(UDP_PORT);
  if (inet_pton(AF_INET, host_ip.c_str(), &local.sin_addr) != 1 ||
      inet_pton(AF_INET, device_ip.c_str(), &device_ip_) != 1) return false;
  fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0) return false;
  if (bind(fd_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0) {
    std::perror("[EDDY] bind UDP");
    disconnect();
    return false;
  }
  udp_ = true;
  start_receiver(queue_capacity);
  return true;
}

void EddyDriver::start_receiver(std::size_t queue_capacity)
{
  queue_capacity_ = std::max<std::size_t>(1, queue_capacity);
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    latest_status_ = {};
    has_status_ = false;
    pending_command_ = 0;
  }
  current_amplitude_.store(0);
  current_frequency_.store(0);
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    frame_queue_.clear();
  }

  sequence_.store(0);
  received_frames_.store(0);
  received_bytes_.store(0);
  discarded_serial_bytes_.store(0);
  dropped_frames_.store(0);

  running_.store(true);
  receive_thread_ = std::thread(&EddyDriver::receive_loop, this);
}

void EddyDriver::disconnect()
{
  running_.store(false);
  frame_cv_.notify_all();
  status_cv_.notify_all();

  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  std::lock_guard<std::mutex> lock(tx_mutex_);
  if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

bool EddyDriver::is_connected() const
{
  return running_.load();
}

bool EddyDriver::open_serial(const std::string & device, int baud)
{
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    if (errno != ENOENT) {
      std::fprintf(stderr, "[EDDY] Failed to open %s: %s\n", device.c_str(), std::strerror(errno));
    }
    return false;
  }

  termios options{};
  const auto fail = [this, &device](const char * operation) {
    std::fprintf(stderr, "[EDDY] %s %s: %s\n", device.c_str(), operation, std::strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  };
  if (baud != 4000000) {
    errno = EINVAL;
    return fail("requires 4000000 baud");
  }
  if (tcgetattr(fd_, &options) < 0) return fail("tcgetattr");
  cfmakeraw(&options);
  options.c_cflag &= ~(CSIZE | PARENB | CSTOPB | CRTSCTS);
  options.c_cflag |= CS8 | CLOCAL | CREAD;
  options.c_iflag &= ~(IXON | IXOFF | IXANY);
  options.c_cc[VMIN] = 0;
  options.c_cc[VTIME] = 0;
#ifdef B4000000
  if (cfsetispeed(&options, B4000000) < 0 || cfsetospeed(&options, B4000000) < 0 ||
      tcsetattr(fd_, TCSANOW, &options) < 0) return fail("4 Mbaud 8N1 setup");
  if (tcgetattr(fd_, &options) < 0) return fail("verify termios");
  if (cfgetispeed(&options) != B4000000 || cfgetospeed(&options) != B4000000 ||
      (options.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) != CS8 ||
      (options.c_iflag & (IXON | IXOFF | IXANY))) {
    errno = EINVAL;
    return fail("4 Mbaud 8N1 readback");
  }
#else
  errno = ENOTSUP;
  return fail("4 Mbaud unavailable");
#endif
  return true;
}

void EddyDriver::receive_loop()
{
  wire::Stream stream;
  uint8_t buffer[16384];
  while (running_.load()) {
    pollfd input{fd_, POLLIN, 0};
    const int ready = ::poll(&input, 1, 50);
    if (ready < 0 && errno == EINTR) continue;
    if (ready < 0 || (input.revents & POLLNVAL)) break;
    if (!ready) continue;
    if (!(input.revents & POLLIN)) break;
    if (udp_) {
      sockaddr_in sender{};
      socklen_t length = sizeof(sender);
      const auto n = ::recvfrom(fd_, buffer, sizeof(buffer), MSG_TRUNC,
                                reinterpret_cast<sockaddr *>(&sender), &length);
      if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
        break;
      }
      if (sender.sin_addr.s_addr != device_ip_) continue;
      received_bytes_.fetch_add(n);
      if (n != kAdcFrameSize && n != kCmdFrameSize) continue;
      const auto kind = wire::inspect(buffer, n);
      if ((n == kAdcFrameSize && kind == wire::Kind::Sampling) ||
          (n == kCmdFrameSize && kind == wire::Kind::Response)) accept(kind, buffer);
    } else {
      const auto n = ::read(fd_, buffer, sizeof(buffer));
      if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
      if (n <= 0) break;
      received_bytes_.fetch_add(n);
      stream.append(buffer, static_cast<std::size_t>(n));
      const uint8_t * frame{};
      for (;;) {
        const auto kind = stream.next(frame);
        if (kind == wire::Kind::Partial) break;
        accept(kind, frame);
      }
      discarded_serial_bytes_.store(stream.discarded_bytes());
    }
  }
  running_.store(false);
  status_cv_.notify_all();
  frame_cv_.notify_all();
}

void EddyDriver::accept(wire::Kind kind, const uint8_t * bytes)
{
  if (kind == wire::Kind::Response) {
    set_status(wire::status(bytes));
    return;
  }
  AdcFrame frame{};
  frame.host_receive_time_ns = system_time_now_ns();
  frame.sequence = sequence_.fetch_add(1);
  frame.channels = wire::samples(bytes);
  received_frames_.fetch_add(1);
  push_frame(frame);
}

void EddyDriver::push_frame(const AdcFrame & frame)
{
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);

    if (frame_queue_.size() >= queue_capacity_) {
      frame_queue_.pop_front();
      dropped_frames_.fetch_add(1);
    }

    frame_queue_.push_back(frame);
  }

  frame_cv_.notify_one();
}

bool EddyDriver::wait_for_frame(AdcFrame & frame, int timeout_ms)
{
  std::unique_lock<std::mutex> lock(frame_mutex_);

  const bool ready = frame_cv_.wait_for(
    lock,
    std::chrono::milliseconds(std::max(0, timeout_ms)),
    [this]() {
      return !frame_queue_.empty() || !running_.load();
    });

  if (!ready || frame_queue_.empty()) {
    return false;
  }

  frame = frame_queue_.front();
  frame_queue_.pop_front();
  return true;
}

bool EddyDriver::write_packet(const wire::Control & packet,
                              std::chrono::steady_clock::time_point deadline)
{
  if (udp_) {
    sockaddr_in target{};
    target.sin_family = AF_INET;
    target.sin_port = htons(UDP_PORT);
    target.sin_addr.s_addr = device_ip_;
    return ::sendto(fd_, packet.data(), packet.size(), 0, reinterpret_cast<sockaddr *>(&target),
                    sizeof(target)) == static_cast<ssize_t>(packet.size());
  }
  std::size_t used = 0;
  while (used < packet.size() && running_.load() && std::chrono::steady_clock::now() < deadline) {
    const auto n = ::write(fd_, packet.data() + used, packet.size() - used);
    if (n > 0) {
      used += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd output{fd_, POLLOUT, 0};
      const int ready = ::poll(&output, 1, 20);
      if ((ready >= 0 && !(output.revents & (POLLERR | POLLHUP | POLLNVAL))) ||
          (ready < 0 && errno == EINTR)) continue;
    }
    return false;
  }
  return used == packet.size();
}

EddyDriver::CommandResult EddyDriver::transact(uint8_t cmd, uint32_t value, StatusFrame & reply,
                                               std::chrono::milliseconds timeout)
{
  reply = {};
  wire::Control packet{};
  if (timeout.count() <= 0 || !wire::encode(cmd, value, packet)) return CommandResult::Invalid;
  std::lock_guard<std::mutex> tx_lock(tx_mutex_);
  if (!is_connected()) return CommandResult::Disconnected;

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::unique_lock<std::mutex> state(status_mutex_);
  pending_command_ = cmd;
  if (!write_packet(packet, deadline)) {
    pending_command_ = 0;
    has_status_ = false;
    return is_connected() ? CommandResult::WriteError : CommandResult::Disconnected;
  }
  status_cv_.wait_until(state, deadline, [this] {
    return !pending_command_ || !running_.load();
  });
  if (pending_command_) {
    pending_command_ = 0;
    has_status_ = false;
    return is_connected() ? CommandResult::Timeout : CommandResult::Disconnected;
  }
  reply = latest_status_;
  return reply.is_error ? CommandResult::DeviceError : CommandResult::Success;
}

bool EddyDriver::send_command(uint8_t cmd, uint32_t value, StatusFrame * reply)
{
  StatusFrame status{};
  const auto result = transact(cmd, value, status);
  if (reply) *reply = status;
  return result == CommandResult::Success;
}

void EddyDriver::set_status(const StatusFrame & status)
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  if (!wire::matches(pending_command_, status)) return;
  if (!status.is_error) {
    if (status.cmd == RESP_SET_AMPLITUDE || status.cmd == CMD_QUERY_AMPLITUDE) {
      current_amplitude_.store(status.value);
    } else if (status.cmd == RESP_SET_FREQUENCY || status.cmd == CMD_QUERY_FREQUENCY) {
      current_frequency_.store(status.value);
    }
  }

  latest_status_ = status;
  pending_command_ = 0;
  status_cv_.notify_all();
  has_status_ = true;
}

uint32_t EddyDriver::current_amplitude() const
{
  return current_amplitude_.load();
}

uint32_t EddyDriver::current_frequency() const
{
  return current_frequency_.load();
}

bool EddyDriver::get_status_snapshot(StatusFrame & status) const
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  if (!has_status_) {
    return false;
  }
  status = latest_status_;
  return true;
}

uint64_t EddyDriver::received_frames() const
{
  return received_frames_.load();
}

uint64_t EddyDriver::dropped_frames() const
{
  return dropped_frames_.load();
}

std::size_t EddyDriver::queue_depth() const
{
  std::lock_guard<std::mutex> lock(frame_mutex_);
  return frame_queue_.size();
}

}  // namespace eddy_driver
