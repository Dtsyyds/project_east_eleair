#include "eddy_driver/eddy_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <stdexcept>

namespace eddy_driver
{

EddyNode::EddyNode(const rclcpp::NodeOptions & options)
: Node("eddy_driver_node", options)
{
  const auto transport = declare_parameter<std::string>("transport", "serial");
  const auto host_ip = declare_parameter<std::string>("udp_host_ip", "192.168.31.100");
  const auto device_ip = declare_parameter<std::string>("udp_device_ip", "192.168.31.222");
  declare_parameter<std::string>("device", device_);
  declare_parameter<int>("baud", baud_);
  declare_parameter<std::string>("frame_id", frame_id_);
  declare_parameter<int>("queue_capacity", static_cast<int>(queue_capacity_));
  declare_parameter<double>("status_publish_rate", status_publish_rate_);
  declare_parameter<double>("settings_query_rate", settings_query_rate_);
  declare_parameter<std::string>("data_topic", data_topic_);
  declare_parameter<std::string>("channel_mean_topic", channel_mean_topic_);
  declare_parameter<std::string>("status_topic", status_topic_);
  declare_parameter<std::string>("command_topic", command_topic_);

  const auto timeout_ms = declare_parameter<int>("command_timeout_ms", 2000);
  if (timeout_ms <= 0) throw std::invalid_argument("command_timeout_ms must be positive");
  command_timeout_ = std::chrono::milliseconds(timeout_ms);
  link_.command_timeout_ms = timeout_ms;
  link_.receive_only = declare_parameter<bool>("receive_only", false);

  device_ = get_parameter("device").as_string();
  baud_ = get_parameter("baud").as_int();
  frame_id_ = get_parameter("frame_id").as_string();

  const int queue_capacity_param = get_parameter("queue_capacity").as_int();
  queue_capacity_ = static_cast<std::size_t>(std::max(1, queue_capacity_param));

  status_publish_rate_ = get_parameter("status_publish_rate").as_double();
  settings_query_rate_ = get_parameter("settings_query_rate").as_double();
  data_topic_ = get_parameter("data_topic").as_string();
  channel_mean_topic_ = get_parameter("channel_mean_topic").as_string();
  status_topic_ = get_parameter("status_topic").as_string();
  command_topic_ = get_parameter("command_topic").as_string();

  if (!std::isfinite(status_publish_rate_) || status_publish_rate_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "status_publish_rate must be > 0, using 1.0 Hz");
    status_publish_rate_ = 1.0;
  }

  if (!std::isfinite(settings_query_rate_) || settings_query_rate_ < 0.0) {
    RCLCPP_WARN(get_logger(), "invalid settings_query_rate; querying each setting once");
    settings_query_rate_ = 0.0;
  }

  // 高速传感器数据流：尽力而为的 SensorDataQoS。
  data_pub_ = create_publisher<eddy_driver::msg::EddyFrame>(
    data_topic_, rclcpp::SensorDataQoS());
  channel_mean_pub_ = create_publisher<eddy_driver::msg::EddyChannelMean>(
    channel_mean_topic_, rclcpp::SensorDataQoS());

  // 低速设备状态：可靠队列。
  status_pub_ = create_publisher<eddy_driver::msg::EddyStatus>(status_topic_, 10);

  link_pub_ = create_publisher<eddy_driver::msg::EddyLinkStatus>(
    declare_parameter<std::string>("link_status_topic", "/eddy/link_status"), 10);
  link_.outcome = "idle";

  if (!link_.receive_only) {
    command_sub_ = create_subscription<eddy_driver::msg::EddyCommand>(
      command_topic_, 10, std::bind(&EddyNode::command_callback, this, std::placeholders::_1));
  }

  if (transport == "serial") {
    if (baud_ != 4000000) throw std::invalid_argument("EDDY serial requires 4000000 baud");
    reconnect_timer_ = create_wall_timer(std::chrono::seconds(2), [this] {
      if (!driver_.is_connected()) connect_serial();
    });
  } else if (transport == "udp") {
    if (!driver_.connect_udp(host_ip, device_ip, queue_capacity_)) {
      throw std::runtime_error("Failed to bind Eddy UDP " + host_ip + ":8080");
    }
  } else {
    throw std::invalid_argument("Eddy transport must be serial or udp");
  }

  const auto status_period = std::chrono::duration<double>(1.0 / status_publish_rate_);
  status_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(status_period),
    std::bind(&EddyNode::publish_status, this));

  if (!link_.receive_only) {
    const auto period = std::chrono::duration<double>(
      settings_query_rate_ > 0 ? 0.5 / settings_query_rate_ : 0.1);
    query_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&EddyNode::query_settings, this));
  }

  if (transport == "serial") connect_serial();
  data_thread_running_.store(true);
  data_thread_ = std::thread(&EddyNode::data_publish_loop, this);

  RCLCPP_INFO(
    get_logger(),
    "Eddy driver ready: %s (%s), frame_id=%s, data=%s, channel_mean=%s, status=%s, cmd=%s",
    transport.c_str(), (transport == "serial" ? device_ : device_ip).c_str(), frame_id_.c_str(),
    data_topic_.c_str(), channel_mean_topic_.c_str(), status_topic_.c_str(),
    command_topic_.c_str());
}

EddyNode::~EddyNode()
{
  data_thread_running_.store(false);
  driver_.disconnect();

  if (data_thread_.joinable()) {
    data_thread_.join();
  }
}

void EddyNode::connect_serial()
{
  if (!driver_.connect(device_, baud_, queue_capacity_)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000,
      "EDDY serial unavailable, waiting for %s", device_.c_str());
    return;
  }

  // A reconnected device has its own counters and fresh parameter readbacks.
  const bool receive_only = link_.receive_only;
  link_ = eddy_driver::msg::EddyLinkStatus{};
  link_.receive_only = receive_only;
  link_.command_timeout_ms = command_timeout_.count();
  link_.outcome = "idle";
  next_query_ = EddyDriver::CMD_QUERY_AMPLITUDE;
  if (query_timer_) query_timer_->reset();
  RCLCPP_INFO(get_logger(), "EDDY serial connected: %s", device_.c_str());
}

void EddyNode::data_publish_loop()
{
  while (data_thread_running_.load() && rclcpp::ok()) {
    EddyDriver::AdcFrame frame{};

    if (!driver_.wait_for_frame(frame, 100)) {
      if (!driver_.is_connected()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }

    eddy_driver::msg::EddyFrame msg;

    // 时间戳在解析完一帧完整 UART 数据后立即记录。
    msg.header.stamp.sec = static_cast<int32_t>(frame.host_receive_time_ns / 1000000000ULL);
    msg.header.stamp.nanosec = static_cast<uint32_t>(frame.host_receive_time_ns % 1000000000ULL);
    msg.header.frame_id = frame_id_;

    msg.sequence = frame.sequence;
    msg.samples_per_channel = static_cast<uint16_t>(EddyDriver::kSamples);
    msg.channel_count = static_cast<uint16_t>(EddyDriver::kChannels);

    int64_t sums[EddyDriver::kChannels]{};
    std::size_t output_index = 0;

    for (std::size_t s = 0; s < EddyDriver::kSamples; ++s) {
      for (std::size_t c = 0; c < EddyDriver::kChannels; ++c) {
        const int16_t value = frame.channels[s][c];
        msg.data[output_index++] = value;
        sums[c] += value;
      }
    }

    for (std::size_t c = 0; c < EddyDriver::kChannels; ++c) {
      msg.channel_mean[c] =
        static_cast<double>(sums[c]) / static_cast<double>(EddyDriver::kSamples);
    }

    msg.excitation_amplitude = driver_.current_amplitude();
    msg.excitation_frequency = driver_.current_frequency();
    msg.dropped_frames = driver_.dropped_frames();

    eddy_driver::msg::EddyChannelMean mean_msg;
    mean_msg.header = msg.header;
    mean_msg.channel_mean = msg.channel_mean;
    channel_mean_pub_->publish(mean_msg);
    data_pub_->publish(msg);
  }
}

void EddyNode::publish_status()
{
  eddy_driver::msg::EddyStatus msg;
  msg.header.stamp = now();
  msg.header.frame_id = frame_id_;

  msg.connected = driver_.is_connected();
  msg.current_amplitude = driver_.current_amplitude();
  msg.current_frequency = driver_.current_frequency();

  EddyDriver::StatusFrame status{};
  msg.has_status = driver_.get_status_snapshot(status);
  if (msg.has_status) {
    msg.last_status_cmd = status.cmd;
    msg.last_status_value = status.value;
    msg.last_status_is_error = status.is_error;
    msg.error_command = status.failed_command;
    msg.error_stage = status.error_stage;
    msg.error_hal_status = status.hal_status;
    msg.error_detail = status.detail;
  }

  msg.received_frames = driver_.received_frames();
  msg.dropped_frames = driver_.dropped_frames();
  msg.queue_depth = static_cast<uint32_t>(driver_.queue_depth());

  status_pub_->publish(msg);
  link_.status = msg;
  link_.received_bytes = driver_.received_bytes();
  link_.discarded_serial_bytes = driver_.discarded_serial_bytes();
  link_pub_->publish(link_);
}

void EddyNode::query_settings()
{
  if (!driver_.is_connected()) {
    return;
  }

  const auto command = next_query_;
  next_query_ = command == EddyDriver::CMD_QUERY_AMPLITUDE ?
    EddyDriver::CMD_QUERY_FREQUENCY : EddyDriver::CMD_QUERY_AMPLITUDE;
  execute_command(command, 0, false);
  if (settings_query_rate_ == 0 && command == EddyDriver::CMD_QUERY_FREQUENCY) query_timer_->cancel();
}

void EddyNode::execute_command(uint8_t command, uint32_t value, bool from_operator)
{
  using Result = EddyDriver::CommandResult;
  EddyDriver::StatusFrame reply{};
  const Result result = driver_.transact(command, value, reply, command_timeout_);
  link_.request.command = command;
  link_.request.value = value;
  if (from_operator && command == EddyDriver::CMD_SET_AMPLITUDE) {
    link_.amplitude_requested = true;
    link_.requested_amplitude = value;
  }
  if (from_operator && command == EddyDriver::CMD_SET_FREQUENCY) {
    link_.frequency_requested = true;
    link_.requested_frequency = value;
  }
  switch (result) {
    case Result::Success:
      link_.outcome = "ok";
      if (command == EddyDriver::CMD_SET_AMPLITUDE || command == EddyDriver::CMD_QUERY_AMPLITUDE)
        link_.amplitude_confirmed = true;
      if (command == EddyDriver::CMD_SET_FREQUENCY || command == EddyDriver::CMD_QUERY_FREQUENCY)
        link_.frequency_confirmed = true;
      if (from_operator) {
        RCLCPP_INFO(get_logger(), "EDDY cmd=0x%02X request=%u reply=0x%02X value=%u",
                    command, value, reply.cmd, reply.value);
      }
      break;
    case Result::DeviceError:
      link_.outcome = "device_error";
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "EDDY E0 cmd=0x%02X stage=%u status=%u detail=%u",
        reply.failed_command, reply.error_stage, reply.hal_status, reply.detail);
      break;
    case Result::Timeout:      link_.outcome = "timeout"; break;
    case Result::WriteError:   link_.outcome = "write_error"; break;
    case Result::Disconnected: link_.outcome = "disconnected"; break;
    case Result::Invalid:      link_.outcome = "invalid"; break;
  }
  if (result != Result::Success && result != Result::DeviceError) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "EDDY cmd=0x%02X request=%u outcome=%s", command, value, link_.outcome.c_str());
  }
  publish_status();
}

void EddyNode::command_callback(const eddy_driver::msg::EddyCommand::SharedPtr msg)
{
  if (msg) execute_command(msg->command, msg->value, true);
}

}  // namespace eddy_driver
