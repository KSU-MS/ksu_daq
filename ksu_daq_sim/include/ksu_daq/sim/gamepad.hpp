#pragma once

// A gamepad through Linux's joystick interface (/dev/input/js*), read without blocking. The
// axes and buttons keep their latest values; numbering is the pad's (an Xbox pad: left stick
// x 0, left trigger 2, right trigger 5, A 0, B 1).

#include <array>
#include <string>

namespace ksu_daq::sim {

class Gamepad {
 public:
  explicit Gamepad(std::string device);
  ~Gamepad();
  Gamepad(const Gamepad&) = delete;
  Gamepad& operator=(const Gamepad&) = delete;

  // Takes whatever events have arrived; false while the device isn't there (it's retried)
  bool poll();
  bool connected() const { return fd_ >= 0; }
  // -1..1 (a trigger rests at -1)
  double axis(int i) const { return i >= 0 && i < kAxes ? axes_[i] : 0.0; }
  bool button(int i) const { return i >= 0 && i < kButtons && buttons_[i]; }

 private:
  static constexpr int kAxes = 16, kButtons = 32;
  std::string device_;
  int fd_ = -1;
  std::array<double, kAxes> axes_{};
  std::array<bool, kButtons> buttons_{};
};

}  // namespace ksu_daq::sim
