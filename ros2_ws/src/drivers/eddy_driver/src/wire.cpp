#include "eddy_driver/wire.hpp"

#include <algorithm>

namespace eddy_driver::wire
{
namespace
{
uint8_t success_reply(uint8_t command)
{
  switch (command) {
    case SetAmplitude: return AmplitudeSet;
    case SetFrequency: return FrequencySet;
    case QueryAmplitude:
    case QueryFrequency: return command;
    case SelfTest: return SelfTestPassed;
    default: return 0;
  }
}

bool is_response(uint8_t cmd)
{
  return cmd == AmplitudeSet || cmd == FrequencySet || cmd == QueryAmplitude ||
         cmd == QueryFrequency || cmd == SelfTestPassed || cmd == Error;
}
}  // namespace

bool encode(uint8_t command, uint32_t value, Control & packet)
{
  if (!success_reply(command)) return false;
  switch (command) {
    case SetAmplitude:
      if (value < kMinAmplitude || value > kMaxAmplitude) return false;
      break;
    case SetFrequency:
      if (value > kMaxFrequency) return false;
      break;
    default:
      if (value) return false;
  }
  packet = {0xaa, command, uint8_t(value), uint8_t(value >> 8),
            uint8_t(value >> 16), uint8_t(value >> 24), 0x55};
  return true;
}

bool matches(uint8_t command, const Status & reply)
{
  const uint8_t expected = success_reply(command);
  if (!expected || (reply.cmd == SelfTestPassed && reply.value != 1)) return false;
  return reply.is_error ? reply.failed_command == command : reply.cmd == expected;
}

Kind inspect(const uint8_t * bytes, std::size_t size)
{
  if (!size) return Kind::Partial;
  if (bytes[0] == 0x55) {
    if (size < 2) return Kind::Partial;
    if (bytes[1] != 0xaa) return Kind::Invalid;
    if (size < kAdcSize) return Kind::Partial;
    return bytes[kAdcSize-2] == 0x7e && bytes[kAdcSize-1] == 0xfe ?
           Kind::Sampling : Kind::Invalid;
  }
  if (bytes[0] != 0xaa) return Kind::Invalid;
  if (size < 2) return Kind::Partial;
  if (!is_response(bytes[1])) return Kind::Invalid;
  if (size < Control{}.size()) return Kind::Partial;
  if (bytes[6] != 0x55) return Kind::Invalid;
  return Kind::Response;
}

Samples samples(const uint8_t * bytes)
{
  Samples out{};
  const uint8_t * payload = bytes + 2;
  for (auto & group : out) {
    for (auto & channel : group) {
      const int value = payload[0] + 256 * payload[1];
      channel = static_cast<int16_t>(value < 32768 ? value : value - 65536);
      payload += 2;
    }
  }
  return out;
}

Status status(const uint8_t * bytes)
{
  Status out{};
  out.cmd = bytes[1];
  out.is_error = out.cmd == Error;
  if (out.is_error) {
    out.failed_command = bytes[2];
    out.error_stage = bytes[3];
    out.hal_status = bytes[4];
    out.detail = bytes[5];
  } else {
    out.value = uint32_t(bytes[2]) | (uint32_t(bytes[3]) << 8) |
                (uint32_t(bytes[4]) << 16) | (uint32_t(bytes[5]) << 24);
  }
  return out;
}

void Stream::append(const uint8_t * bytes, std::size_t count)
{
  buffer_.erase(buffer_.begin(), buffer_.begin() + offset_);
  offset_ = 0;
  buffer_.insert(buffer_.end(), bytes, bytes + count);
}

Kind Stream::next(const uint8_t *& frame)
{
  while (offset_ < buffer_.size()) {
    frame = buffer_.data() + offset_;
    const Kind kind = inspect(frame, buffer_.size() - offset_);
    switch (kind) {
      case Kind::Sampling: offset_ += kAdcSize; return kind;
      case Kind::Response: offset_ += Control{}.size(); return kind;
      case Kind::Partial: return kind;
      case Kind::Invalid: break;
    }
    ++offset_;
    ++discarded_;
  }
  frame = nullptr;
  return Kind::Partial;
}
}  // namespace eddy_driver::wire
