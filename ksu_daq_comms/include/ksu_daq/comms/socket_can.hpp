#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace ksu_daq::comms {

// One classic CAN frame as received.
struct CanFrame {
  uint32_t id = 0;        // 11 or 29 bits, flags stripped
  bool extended = false;  // 29-bit identifier
  uint8_t len = 0;
  std::array<uint8_t, 8> data{};
  uint64_t rx_time_ns = 0;  // kernel receive time, CLOCK_REALTIME
};

struct SocketCanStats {
  uint64_t frames = 0;        // data frames handed to the handler
  uint64_t kernel_drops = 0;  // frames the socket queue dropped (SO_RXQ_OVFL)
  uint64_t reopens = 0;       // times the interface went away and came back
};

// Reads one SocketCAN interface on its own thread and calls the handler there for every
// data frame (RTR and error frames are skipped). The interface may be missing or down at
// start, or vanish later (a USB adapter unplugged): the reader keeps retrying until stopped.
class SocketCanReader {
 public:
  using Handler = std::function<void(const CanFrame&)>;

  SocketCanReader(std::string interface, Handler handler);
  ~SocketCanReader();  // stops and joins

  SocketCanReader(const SocketCanReader&) = delete;
  SocketCanReader& operator=(const SocketCanReader&) = delete;

  void start();
  void stop();

  const std::string& interface() const { return interface_; }
  SocketCanStats stats() const;

 private:
  void run(std::stop_token stop);
  int open_socket() const;
  bool read_batch(int fd);

  std::string interface_;
  Handler handler_;
  std::jthread thread_;

  std::atomic<uint64_t> frames_{0};
  std::atomic<uint64_t> kernel_drops_{0};
  std::atomic<uint64_t> reopens_{0};
  uint32_t last_overflow_ = 0;  // the open socket's drop count so far; reader thread only
};

}  // namespace ksu_daq::comms

namespace ksu_daq::comms {

// Sends frames on one SocketCAN interface without ever blocking, so a real-time loop can
// call it: a frame that can't go now (interface missing or down, transmit queue full) is
// dropped and counted, and the interface is looked for again on the next send after a
// failure. Receives nothing.
class SocketCanSender {
 public:
  explicit SocketCanSender(std::string interface);
  ~SocketCanSender();

  SocketCanSender(const SocketCanSender&) = delete;
  SocketCanSender& operator=(const SocketCanSender&) = delete;

  bool send(uint32_t id, bool extended, const uint8_t* data, uint8_t len);

  const std::string& interface() const { return interface_; }
  uint64_t sent() const { return sent_.load(std::memory_order_relaxed); }
  uint64_t failed() const { return failed_.load(std::memory_order_relaxed); }
  // errno of the last failure, 0 once a send works again
  int last_error() const { return last_error_.load(std::memory_order_relaxed); }

 private:
  bool open_socket();

  std::string interface_;
  int fd_ = -1;
  std::atomic<uint64_t> sent_{0};
  std::atomic<uint64_t> failed_{0};
  std::atomic<int> last_error_{0};
};

}  // namespace ksu_daq::comms
