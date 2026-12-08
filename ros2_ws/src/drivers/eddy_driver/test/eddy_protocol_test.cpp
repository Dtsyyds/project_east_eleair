#include "eddy_driver/eddy_driver.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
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
  auto first=std::async(std::launch::async,[&]{return d.send_command(0x12, 42, &error);});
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
  serial_test();
  udp_test();
}
