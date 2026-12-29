#ifndef EDDY_DRIVER__EDDY_DRIVER_HPP_
#define EDDY_DRIVER__EDDY_DRIVER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include "eddy_driver/wire.hpp"

namespace eddy_driver
{

class EddyDriver
{
public:
  static constexpr std::size_t kSamples = wire::kGroups;
  static constexpr std::size_t kChannels = wire::kChannels;
  static constexpr std::size_t kAdcPayloadSize = kSamples * kChannels * sizeof(int16_t);
  static constexpr std::size_t kAdcFrameSize = 2 + kAdcPayloadSize + 2;  // 324 字节
  static constexpr std::size_t kCmdFrameSize = wire::Control{}.size();

  static constexpr uint8_t CMD_SET_AMPLITUDE = wire::SetAmplitude;
  static constexpr uint8_t CMD_SET_FREQUENCY = wire::SetFrequency;
  static constexpr uint8_t CMD_QUERY_AMPLITUDE = wire::QueryAmplitude;
  static constexpr uint8_t CMD_QUERY_FREQUENCY = wire::QueryFrequency;
  static constexpr uint8_t CMD_DDS_SELF_TEST = wire::SelfTest;
  static constexpr uint8_t RESP_SET_AMPLITUDE = wire::AmplitudeSet;
  static constexpr uint8_t RESP_SET_FREQUENCY = wire::FrequencySet;
  static constexpr uint8_t RESP_DDS_SELF_TEST = wire::SelfTestPassed;
  static constexpr uint8_t RESP_ERROR = wire::Error;

  // STM32 固件会将设置值限制在这些实际生效范围内。
  static constexpr uint32_t kMinAmplitude = wire::kMinAmplitude;
  static constexpr uint32_t kMaxAmplitude = wire::kMaxAmplitude;
  static constexpr uint32_t kMinFrequency = 0;
  static constexpr uint32_t kMaxFrequency = wire::kMaxFrequency;

  struct AdcFrame
  {
    uint32_t sequence{0};
    uint64_t host_receive_time_ns{0};
    wire::Samples channels{};
  };

  using StatusFrame = wire::Status;
  enum class CommandResult { Success, DeviceError, Timeout, WriteError, Disconnected, Invalid };

  EddyDriver();
  ~EddyDriver();

  EddyDriver(const EddyDriver &) = delete;
  EddyDriver & operator=(const EddyDriver &) = delete;

  bool connect(
    const std::string & device,
    int baud = 4000000,
    std::size_t queue_capacity = 256);
  bool connect_udp(const std::string & host_ip, const std::string & device_ip,
                   std::size_t queue_capacity = 256);

  void disconnect();
  bool is_connected() const;

  // 带超时的阻塞等待。帧按 FIFO 顺序逐个取出。
  bool wait_for_frame(AdcFrame & frame, int timeout_ms);

  // Serializes requests and waits for the matching reply (including E0).
  CommandResult transact(uint8_t cmd, uint32_t value, StatusFrame & reply,
                         std::chrono::milliseconds timeout = std::chrono::seconds(2));
  bool send_command(uint8_t cmd, uint32_t value = 0, StatusFrame * reply = nullptr);

  uint32_t current_amplitude() const;
  uint32_t current_frequency() const;

  bool get_status_snapshot(StatusFrame & status) const;

  uint64_t received_frames() const;
  uint64_t received_bytes() const { return received_bytes_.load(); }
  uint64_t discarded_serial_bytes() const { return discarded_serial_bytes_.load(); }
  uint64_t dropped_frames() const;
  std::size_t queue_depth() const;

private:
  bool open_serial(const std::string & device, int baud);
  void start_receiver(std::size_t queue_capacity);

  void receive_loop();
  void accept(wire::Kind kind, const uint8_t * bytes);
  bool write_packet(const wire::Control & packet, std::chrono::steady_clock::time_point deadline);
  void push_frame(const AdcFrame & frame);
  void set_status(const StatusFrame & status);

  int fd_{-1};
  bool udp_{false};
  uint32_t device_ip_{0};
  std::atomic<bool> running_{false};
  std::thread receive_thread_;

  mutable std::mutex tx_mutex_;

  mutable std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  std::deque<AdcFrame> frame_queue_;
  std::size_t queue_capacity_{256};

  mutable std::mutex status_mutex_;
  std::condition_variable status_cv_;
  uint8_t pending_command_{0};
  StatusFrame latest_status_{};
  bool has_status_{false};

  std::atomic<uint32_t> current_amplitude_{0};
  std::atomic<uint32_t> current_frequency_{0};

  std::atomic<uint32_t> sequence_{0};
  std::atomic<uint64_t> received_frames_{0}, received_bytes_{0}, discarded_serial_bytes_{0};
  std::atomic<uint64_t> dropped_frames_{0};
};

}  // namespace eddy_driver

#endif  // EDDY_DRIVER__EDDY_DRIVER_HPP_
