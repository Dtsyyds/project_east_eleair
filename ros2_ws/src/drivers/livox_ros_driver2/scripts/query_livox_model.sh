#!/usr/bin/env bash
set -euo pipefail

host_ip=${1:-192.168.2.100}
lidar_ip=${2:-192.168.2.3}
sdk=${LIVOX_SDK_SOURCE:-../third_party/Livox-SDK2}

if [[ ! -s "$sdk/sdk_core/comm/comm_port.cpp" || ! -s "$sdk/sdk_core/comm/sdk_protocol.cpp" ]]; then
  echo "未找到完整的 Livox-SDK2 源码：$sdk。请用 LIVOX_SDK_SOURCE 指定源码目录。" >&2
  exit 2
fi

broadcast=$(ip -o -4 addr show to "$host_ip/32" |
  awk '{for (i=1; i<NF; i++) if ($i=="brd" && !seen++) print $(i+1)}')
if [[ -z "$broadcast" ]]; then
  echo "本机没有配置 $host_ip，或该地址没有 IPv4 广播地址。" >&2
  exit 2
fi
source_ip=$(ip -4 route get "$broadcast" |
  awk '{for (i=1; i<NF; i++) if ($i=="src" && !seen++) print $(i+1)}')
if [[ "$source_ip" != "$host_ip" ]]; then
  echo "广播地址 $broadcast 的路由没有使用源地址 $host_ip。" >&2
  exit 2
fi

work=$(mktemp -d)
trap 'rm -r -- "$work"' EXIT
cat > "$work/livox_model.cpp" <<'CPP'
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include "comm/define.h"
#include "comm/comm_port.h"

using namespace livox::lidar;

int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "Usage: %s BROADCAST_IP LIDAR_IP\n", argv[0]);
    return 2;
  }
  sockaddr_in broadcast{};
  broadcast.sin_family = AF_INET;
  broadcast.sin_port = htons(kDetectionPort);
  if (inet_pton(AF_INET, argv[1], &broadcast.sin_addr) != 1) {
    return 2;
  }

  CommPort codec;
  uint8_t buffer[kMaxCommandBufferSize]{};
  uint8_t empty_payload{};
  uint32_t length{};
  CommPacket request{};
  request.protocol = kLidarSdk;
  request.seq_num = getpid() & 0xffff;
  request.cmd_id = kCommandIDLidarSearch;
  request.cmd_type = kCommandTypeCmd;
  request.sender_type = kHostSend;
  request.data = &empty_payload;
  if (codec.Pack(buffer, sizeof(buffer), &length, request) != 0) {
    return 2;
  }

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  const int enable = 1;
  if (fd < 0 || setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &enable, sizeof(enable)) < 0 ||
      sendto(fd, buffer, length, 0, reinterpret_cast<sockaddr*>(&broadcast),
             sizeof(broadcast)) < 0) {
    std::perror("Livox discovery");
    return 2;
  }

  pollfd incoming{fd, POLLIN, 0};
  while (poll(&incoming, 1, 3000) > 0) {
    const auto size = recv(fd, buffer, sizeof(buffer), 0);
    CommPacket reply{};
    if (size < 24 || !codec.ParseCommStream(buffer, size, &reply) ||
        reply.cmd_id != kCommandIDLidarSearch || reply.cmd_type != kCommandTypeAck ||
        reply.seq_num != request.seq_num || reply.data_len < sizeof(DetectionData)) {
      continue;
    }
    DetectionData device{};
    std::memcpy(&device, reply.data, sizeof(device));
    char ip[INET_ADDRSTRLEN]{};
    inet_ntop(AF_INET, device.lidar_ip, ip, sizeof(ip));
    if (device.ret_code != 0 || std::strcmp(ip, argv[2]) != 0) {
      continue;
    }
    const char* model = device.dev_type == kLivoxLidarTypeMid360 ? "MID-360" :
                        device.dev_type == kLivoxLidarTypeMid360s ? "MID-360S" : "other";
    std::printf("ip=%s model=%s dev_type=%u SN=%.16s\n",
                ip, model, unsigned(device.dev_type), device.sn);
    close(fd);
    return 0;
  }

  std::fprintf(stderr, "No Livox discovery reply for %s\n", argv[2]);
  close(fd);
  return 1;
}
CPP
g++ -std=c++14 -I"$sdk/include" -I"$sdk/sdk_core" -I"$sdk/3rdparty" \
  "$work/livox_model.cpp" "$sdk/sdk_core/comm/comm_port.cpp" \
  "$sdk/sdk_core/comm/sdk_protocol.cpp" "$sdk/3rdparty/FastCRC/FastCRCsw.cpp" \
  -o "$work/livox_model"
"$work/livox_model" "$broadcast" "$lidar_ip"
