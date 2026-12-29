#include "eddy_driver/eddy_driver.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <limits>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <future>
#include <stdexcept>
#include <vector>

using Driver = eddy_driver::EddyDriver;
using Bytes = std::vector<uint8_t>;
using namespace std::chrono_literals;

static void check(bool ok, const char * reason)
{
  if (!ok) throw std::runtime_error(reason);
}

static Bytes control(uint8_t cmd, uint32_t value)
{
  return {0xaa, cmd, uint8_t(value), uint8_t(value >> 8), uint8_t(value >> 16),
          uint8_t(value >> 24), 0x55};
}

static Bytes samples()
{
  Bytes b{0x55, 0xaa};
  for (unsigned sample = 0; sample < 20; ++sample) {
    for (unsigned ch = 0; ch < 8; ++ch) {
      const int16_t value = int(sample) * 100 + int(ch) - 1000;
      b.push_back(uint8_t(value));
      b.push_back(uint8_t(uint16_t(value) >> 8));
    }
  }
  b[40]=0x55; b[41]=0xaa; b[42]=0x7e; b[43]=0xfe;
  b.push_back(0x7e); b.push_back(0xfe);
  return b;
}

static void expect_request(int fd, const Bytes &expected)
{
  Bytes data(7);
  std::size_t used = 0;
  while (used < data.size()) {
    pollfd p{fd, POLLIN, 0};
    check(poll(&p, 1, 2000) == 1, "request did not arrive");
    auto n = read(fd, data.data()+used, data.size()-used);
    check(n > 0, "request read failed");
    used += n;
  }
  check(data == expected, "wrong request bytes");
}

static void send_bytes(int fd, const Bytes &data)
{
  check(write(fd,data.data(),data.size()) == static_cast<ssize_t>(data.size()), "short test write");
}

static void verify_samples(Driver &d)
{
  Driver::AdcFrame f{};
  check(d.wait_for_frame(f, 1000), "missing ADC frame");
  check(f.channels[0][0] == -1000 && f.channels[0][7] == -993 &&
        f.channels[19][7] == 907, "signed mV or channel order incorrect");
  check(!d.wait_for_frame(f, 50), "extra ADC frame");
}

static void serial_test()
{
  int master = posix_openpt(O_RDWR | O_NOCTTY);
  check(master >= 0 && grantpt(master)==0 && unlockpt(master)==0, "open PTY");
  Driver d;
  check(d.connect(ptsname(master)), "driver open PTY");
  Driver::StatusFrame error{};
  auto first=std::async(std::launch::async,[&]{return d.send_command(0x12, 0, &error);});
  expect_request(master,control(0x12,0));
  auto next=std::async(std::launch::async,[&]{return d.send_command(0x13);});
  send_bytes(master,control(0x11,400));
  send_bytes(master,control(0x77,0));
  send_bytes(master,control(0xe0,0x00010411));
  pollfd p{master,POLLIN,0};
  check(poll(&p,1,70)==0, "overlapping requests or mismatched reply accepted");
  auto frame=samples();
  send_bytes(master,Bytes(frame.begin(),frame.begin()+1));
  std::this_thread::sleep_for(5ms);
  send_bytes(master,Bytes(frame.begin()+1,frame.begin()+173));
  Bytes combined(frame.begin()+173,frame.end());
  const auto mismatch=control(0xe0,0x00010412);
  combined.insert(combined.end(),mismatch.begin(),mismatch.end());
  send_bytes(master,combined);
  check(!first.get() && error.failed_command==0x12 && error.error_stage==4 &&
        error.hal_status==1 && error.detail==0,"E0 fields");
  verify_samples(d);
  expect_request(master,control(0x13,0));
  send_bytes(master,control(0x93,0));
  check(next.wait_for(30ms)==std::future_status::timeout,"invalid self-test accepted");
  send_bytes(master,control(0x93,1));
  check(next.get(),"self-test reply not accepted");

  auto set=std::async(std::launch::async,[&]{return d.send_command(0x02,0);});
  expect_request(master,control(0x02,0));send_bytes(master,control(0x82,0));
  check(set.get() && d.current_frequency()==0,"0 Hz");
  auto amp=std::async(std::launch::async,[&]{return d.send_command(0x01,450);});
  expect_request(master,control(0x01,450));send_bytes(master,control(0x81,449));
  check(amp.get() && d.current_amplitude()==449,"readback vs request");
  check(!d.send_command(0x01,801),"invalid amplitude");
  check(!d.send_command(0x11),"missing reply reported success");
  check(!d.get_status_snapshot(error),"stale reply after timeout");
  d.disconnect();close(master);
}

// Exercise a continuous acquisition at the firmware's nominal frame cadence on a PTY.
static void continuous_serial_test()
{
  const int master = posix_openpt(O_RDWR | O_NOCTTY);
  check(master >= 0 && grantpt(master) == 0 && unlockpt(master) == 0, "create stream PTY");
  Driver driver;
  check(driver.connect(ptsname(master), 4000000, 64), "open stream PTY");
  const int slave = open(ptsname(master), O_RDONLY | O_NOCTTY);
  termios tty{};
  check(slave >= 0 && tcgetattr(slave, &tty) == 0, "get tty settings");
  check(cfgetispeed(&tty) == B4000000 && cfgetospeed(&tty) == B4000000 &&
        (tty.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) == CS8 &&
        !(tty.c_iflag & (IXON | IXOFF | IXANY)), "expected 4 Mbaud 8N1 without flow control");
  close(slave);

  constexpr unsigned frames = 1000;
  const Bytes adc = samples();
  auto producer = std::async(std::launch::async, [&] {
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0; i < frames; ++i) {
      std::this_thread::sleep_until(start + i * 2ms);
      send_bytes(master, adc);
      if (i == 200) {
        expect_request(master, control(0x02, 150000));
        send_bytes(master, control(0x82, 149999));
      }
    }
  });
  Driver::StatusFrame reply{};
  auto transaction = std::async(std::launch::async, [&] {
    return driver.transact(0x02, 150000, reply);
  });
  for (unsigned i = 0; i < frames; ++i) {
    Driver::AdcFrame frame{};
    check(driver.wait_for_frame(frame, 1500) && frame.sequence == i, "missing stream frame");
    for (unsigned group = 0; group < Driver::kSamples; ++group) {
      for (unsigned channel = 0; channel < Driver::kChannels; ++channel) {
        const auto offset = 2 + (group * 8 + channel) * 2;
        const int u = adc[offset] + 256 * adc[offset + 1];
        check(frame.channels[group][channel] == (u < 32768 ? u : u - 65536), "stream sample mismatch");
      }
    }
  }
  producer.get();
  check(transaction.get() == Driver::CommandResult::Success && reply.value == 149999,
        "request or readback lost while streaming");
  check(driver.received_frames() == frames && !driver.dropped_frames(), "stream FIFO lost frames");

  auto query = std::async(std::launch::async, [&] { return driver.transact(0x12, 0, reply); });
  expect_request(master, control(0x12, 0));
  // A truncated ADC candidate hides the E0 until the stale prefix expires.
  send_bytes(master, {0x55, 0xaa, 0x30, 0x55, 0xaa, 0x30, 0xaa, 0xe0, 0x12, 4, 1, 6, 0x55});
  send_bytes(master, adc);  // enough bytes to reject the truncated frame by its tail
  check(query.get() == Driver::CommandResult::DeviceError &&
        reply.error_stage == 4 && reply.hal_status == 1 && reply.detail == 6, "stale prefix recovery");
  check(driver.current_frequency() == 149999, "E0 overwrote confirmed frequency");

  auto missing = std::async(std::launch::async, [&] { return driver.transact(0x01, 400, reply); });
  expect_request(master, control(0x01, 400));
  check(missing.get() == Driver::CommandResult::Timeout && !reply.cmd, "no reply must time out");
  pollfd unread{master, POLLIN, 0};
  check(poll(&unread, 1, 10) == 0, "timed out setting was retransmitted");

  auto unplug = std::async(std::launch::async, [&] { return driver.transact(0x11, 0, reply); });
  expect_request(master, control(0x11, 0));
  close(master);
  check(unplug.get() == Driver::CommandResult::Disconnected && !driver.is_connected(),
        "USB unplug mistaken for board reply");
}

static void wire_test()
{
  using namespace eddy_driver::wire;
  Control packet{};
  check(encode(SetFrequency, 125000, packet) &&
        packet == Control{0xaa, 2, 0x48, 0xe8, 1, 0, 0x55}, "125 kHz example");
  check(!encode(SetFrequency, 216000001, packet) && !encode(QueryFrequency, 42, packet) &&
        !encode(SelfTest, 1, packet), "invalid requests");
  check(encode(SetFrequency, kMaxFrequency, packet) &&
        packet == Control{0xaa, 2, 0x00, 0xe6, 0xdf, 0x0c, 0x55}, "frequency limit");
  check(!encode(SetAmplitude, 0, packet) && !encode(SetAmplitude, 801, packet) &&
        !encode(0x99, 0, packet), "invalid command or amplitude");

  Stream stream;
  const uint8_t * frame{};
  Bytes bytes(4096, 0xf1);
  auto adc = ::samples();
  adc[2] = 0; adc[3] = 0x80;
  adc[4] = 0xff; adc[5] = 0x7f;
  Bytes corrupt = adc;
  corrupt[323] = 0x23;
  // Use an otherwise unambiguous damaged frame when testing recovery.
  std::fill(corrupt.begin() + 2, corrupt.begin() + 322, 0x24);
  bytes.insert(bytes.end(), corrupt.begin(), corrupt.end());
  bytes.push_back(0x55);
  stream.append(bytes.data(), bytes.size());
  check(stream.next(frame) == Kind::Partial, "corrupt ADC accepted");
  for (size_t i = 1; i < adc.size(); ++i) {
    if (i == 100) std::this_thread::sleep_for(300ms);
    stream.append(adc.data() + i, 1);
    check(stream.next(frame) == (i + 1 == adc.size() ? Kind::Sampling : Kind::Partial),
          "bytewise parsing lost sync");
  }
  auto decoded = eddy_driver::wire::samples(frame);
  check(stream.discarded_bytes() == 4096 + corrupt.size(), "resync byte count");
  check(decoded[0][0] == -32768 && decoded[0][1] == 32767, "signed extremes clipped");
}

static sockaddr_in endpoint(const char *address,unsigned port)
{
  sockaddr_in a{};a.sin_family=AF_INET;a.sin_port=htons(port);inet_pton(AF_INET,address,&a.sin_addr);
  return a;
}

static void udp_test()
{
  auto host=endpoint("127.0.0.21",8080);
  auto device=endpoint("127.0.0.22",8080);
  auto sender=endpoint("127.0.0.22",0);
  int dst=socket(AF_INET,SOCK_DGRAM,0), tx=socket(AF_INET,SOCK_DGRAM,0);
  check(bind(dst,reinterpret_cast<sockaddr*>(&device),sizeof(device))==0,"device bind");
  check(bind(tx,reinterpret_cast<sockaddr*>(&sender),sizeof(sender))==0,"ephemeral sender bind");
  Driver d;
  check(d.connect_udp("127.0.0.21","127.0.0.22"),"UDP bind");
  auto send=[&](const Bytes &b,int fd){
    check(sendto(fd,b.data(),b.size(),0,reinterpret_cast<sockaddr*>(&host),sizeof(host))==
          static_cast<ssize_t>(b.size()),"UDP send");
  };
  auto q=std::async(std::launch::async,[&]{return d.send_command(0x11);});
  expect_request(dst,control(0x11,0));send(control(0x11,400),tx);
  check(q.get() && d.current_amplitude()==400,"ephemeral-port reply");
  auto f=samples();send(Bytes(f.begin(),f.begin()+150),tx);send(Bytes(f.begin()+150,f.end()),tx);
  auto oversized=f;oversized.resize(5000);send(oversized,tx);
  int foreign=socket(AF_INET,SOCK_DGRAM,0);
  send(f,foreign);send(f,tx);verify_samples(d);
  check(d.received_frames()==1,"bad datagram accepted");
  d.disconnect();close(foreign);close(tx);close(dst);
}

int main()
{
  wire_test();
  serial_test();
  continuous_serial_test();
  udp_test();
}
