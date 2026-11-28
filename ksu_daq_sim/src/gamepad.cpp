#include "ksu_daq/sim/gamepad.hpp"

#include <fcntl.h>
#include <linux/joystick.h>
#include <unistd.h>

#include <cerrno>

namespace ksu_daq::sim {

Gamepad::Gamepad(std::string device) : device_(std::move(device)) {
  axes_.fill(0.0);
  // Triggers rest at -1 until they first report; 0 here would be half pressed
  axes_[2] = axes_[5] = -1.0;
}

Gamepad::~Gamepad() {
  if (fd_ >= 0) {
    close(fd_);
  }
}

bool Gamepad::poll() {
  if (fd_ < 0) {
    fd_ = open(device_.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      return false;
    }
  }
  js_event e{};
  while (read(fd_, &e, sizeof(e)) == static_cast<ssize_t>(sizeof(e))) {
    const int type = e.type & ~JS_EVENT_INIT;
    if (type == JS_EVENT_AXIS && e.number < kAxes) {
      axes_[e.number] = e.value / 32767.0;
    } else if (type == JS_EVENT_BUTTON && e.number < kButtons) {
      buttons_[e.number] = e.value != 0;
    }
  }
  if (errno != EAGAIN) {
    close(fd_);  // unplugged
    fd_ = -1;
    return false;
  }
  return true;
}

}  // namespace ksu_daq::sim
