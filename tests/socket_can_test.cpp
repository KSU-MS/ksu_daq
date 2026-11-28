// SocketCanReader against virtual CAN interfaces. Needs CAP_NET_ADMIN to create them, so run
// it in a user and network namespace (the vcan module loaded on the host):
//   unshare -rn ctest --test-dir build
// Without that, every test skips.
#include "ksu_daq/comms/socket_can.hpp"

#include <gtest/gtest.h>

#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using ksu_daq::comms::CanFrame;
using ksu_daq::comms::SocketCanReader;
using namespace std::chrono_literals;

namespace {

bool ip(const std::string& args) { return std::system(("ip link " + args + " 2>/dev/null").c_str()) == 0; }

bool make_vcan(const std::string& name) { return ip("add " + name + " type vcan") && ip("set " + name + " up"); }

uint64_t now_ns() {
  timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1'000'000'000u + static_cast<uint64_t>(ts.tv_nsec);
}

void send(const std::string& name, canid_t id, std::vector<uint8_t> data) {
  const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
  ASSERT_GE(fd, 0);
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = static_cast<int>(if_nametoindex(name.c_str()));
  ASSERT_EQ(bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
  can_frame frame{};
  frame.can_id = id;
  frame.len = static_cast<uint8_t>(data.size());
  std::copy(data.begin(), data.end(), frame.data);
  ASSERT_EQ(write(fd, &frame, sizeof(frame)), static_cast<ssize_t>(sizeof(frame)));
  close(fd);
}

// Collects frames from the reader thread
struct Sink {
  std::mutex mutex;
  std::vector<CanFrame> frames;

  SocketCanReader::Handler handler() {
    return [this](const CanFrame& frame) {
      std::lock_guard lock(mutex);
      frames.push_back(frame);
    };
  }

  bool wait_for(size_t n, std::chrono::milliseconds timeout = 2s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard lock(mutex);
        if (frames.size() >= n) {
          return true;
        }
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }
};

class SocketCan : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!make_vcan(name_)) {
      GTEST_SKIP() << "can't create " << name_ << " (run under unshare -rn, with the vcan module loaded)";
    }
  }
  void TearDown() override { ip("del " + name_); }

  std::string name_ = "ksutest0";
};

TEST_F(SocketCan, ReceivesStandardAndExtendedFrames) {
  Sink sink;
  SocketCanReader reader(name_, sink.handler());
  reader.start();
  std::this_thread::sleep_for(200ms);  // let it bind before sending

  const uint64_t before = now_ns();
  send(name_, 0x1F9, {1, 2, 3, 4, 5, 6, 7, 8});
  send(name_, 0x12345 | CAN_EFF_FLAG, {0xAA, 0xBB});
  send(name_, 0x100 | CAN_RTR_FLAG, {});  // remote frames are skipped
  ASSERT_TRUE(sink.wait_for(2));
  std::this_thread::sleep_for(100ms);

  std::lock_guard lock(sink.mutex);
  ASSERT_EQ(sink.frames.size(), 2u);
  EXPECT_EQ(sink.frames[0].id, 0x1F9u);
  EXPECT_FALSE(sink.frames[0].extended);
  EXPECT_EQ(sink.frames[0].len, 8);
  EXPECT_EQ(sink.frames[0].data[7], 8);
  EXPECT_EQ(sink.frames[1].id, 0x12345u);
  EXPECT_TRUE(sink.frames[1].extended);
  EXPECT_EQ(sink.frames[1].len, 2);
  EXPECT_EQ(sink.frames[1].data[1], 0xBB);
  for (const auto& frame : sink.frames) {
    EXPECT_GE(frame.rx_time_ns, before);
    EXPECT_LE(frame.rx_time_ns, now_ns());
  }
  EXPECT_EQ(reader.stats().frames, 2u);
}

TEST_F(SocketCan, StopsPromptlyOnAnIdleBus) {
  Sink sink;
  SocketCanReader reader(name_, sink.handler());
  reader.start();
  std::this_thread::sleep_for(200ms);
  const auto start = std::chrono::steady_clock::now();
  reader.stop();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
}

TEST_F(SocketCan, WaitsForAMissingInterfaceAndSurvivesItsRemoval) {
  const std::string late = "ksutest1";
  Sink sink;
  SocketCanReader reader(late, sink.handler());
  reader.start();
  std::this_thread::sleep_for(200ms);

  // Plugged in after the logger started
  ASSERT_TRUE(make_vcan(late));
  std::this_thread::sleep_for(1500ms);  // the retry interval is 1 s
  send(late, 0x10, {1});
  ASSERT_TRUE(sink.wait_for(1));

  // Unplugged and plugged back in
  ASSERT_TRUE(ip("del " + late));
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(make_vcan(late));
  std::this_thread::sleep_for(1500ms);
  send(late, 0x11, {2});
  ASSERT_TRUE(sink.wait_for(2));
  EXPECT_EQ(reader.stats().reopens, 1u);

  reader.stop();
  ip("del " + late);
}

}  // namespace
