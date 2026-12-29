#ifndef EDDY_DRIVER__WIRE_HPP_
#define EDDY_DRIVER__WIRE_HPP_

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace eddy_driver::wire
{
constexpr std::size_t kGroups = 20;
constexpr std::size_t kChannels = 8;
constexpr std::size_t kAdcSize = 4 + 2 * kGroups * kChannels;
using Control = std::array<uint8_t, 7>;
using Samples = std::array<std::array<int16_t, kChannels>, kGroups>;

enum Command : uint8_t {
  SetAmplitude = 0x01, SetFrequency = 0x02, QueryAmplitude = 0x11,
  QueryFrequency = 0x12, SelfTest = 0x13
};
enum Reply : uint8_t {
  AmplitudeSet = 0x81, FrequencySet = 0x82, SelfTestPassed = 0x93, Error = 0xe0
};
constexpr uint32_t kMinAmplitude = 1;
constexpr uint32_t kMaxAmplitude = 800;
constexpr uint32_t kMaxFrequency = 216000000;

struct Status {
  uint8_t cmd{};
  uint32_t value{};
  bool is_error{};
  uint8_t failed_command{}, error_stage{}, hal_status{}, detail{};
};

bool encode(uint8_t command, uint32_t value, Control & packet);
bool matches(uint8_t command, const Status & status);

enum class Kind { Partial, Invalid, Sampling, Response };
Kind inspect(const uint8_t * bytes, std::size_t size);
Samples samples(const uint8_t * bytes);
Status status(const uint8_t * bytes);

// Keep at most one incomplete frame between reads. The receive loop supplies
// fixed-size chunks. A partial frame can span an arbitrary gap between reads.
class Stream {
public:
  uint64_t discarded_bytes() const { return discarded_; }
  void append(const uint8_t * bytes, std::size_t count);
  Kind next(const uint8_t *& frame);
private:
  std::vector<uint8_t> buffer_;
  std::size_t offset_{};
  uint64_t discarded_{};
};
}  // namespace eddy_driver::wire
#endif
