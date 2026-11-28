#include "ksu_daq/control/pi_command.hpp"

#include "can_frames.h"

#include <algorithm>
#include <cmath>

namespace ksu_daq::control {

uint8_t crc8_sae_j1850(std::span<const uint8_t> bytes) {
  uint8_t crc = 0xFF;
  for (const uint8_t byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) != 0 ? static_cast<uint8_t>((crc << 1) ^ 0x1D) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc ^ 0xFF;
}

uint8_t pi_frame_crc(uint32_t id, std::span<const uint8_t, 7> data) {
  std::array<uint8_t, 9> bytes{static_cast<uint8_t>(id & 0xFF), static_cast<uint8_t>((id >> 8) & 0xFF)};
  std::copy(data.begin(), data.end(), bytes.begin() + 2);
  return crc8_sae_j1850(bytes);
}

uint32_t pi_torque_command_id() { return CAN_FRAMES_PI_TORQUE_COMMAND_FRAME_ID; }
uint32_t vcu_pi_status_id() { return CAN_FRAMES_VCU_PI_STATUS_FRAME_ID; }

std::array<uint8_t, 8> pi_torque_command(double ceiling_nm, bool engage, uint8_t counter) {
  can_frames_pi_torque_command_t message{};
  const double nm = std::isfinite(ceiling_nm) ? ceiling_nm : 0.0;
  message.pi_torque_ceiling = static_cast<uint16_t>(
    std::lround(std::clamp(nm, 0.0, can_frames_pi_torque_command_pi_torque_ceiling_decode(UINT16_MAX)) /
                can_frames_pi_torque_command_pi_torque_ceiling_decode(1)));
  message.pi_engage = engage ? 1 : 0;
  message.pi_counter = counter & 0x0F;

  std::array<uint8_t, 8> data{};
  can_frames_pi_torque_command_pack(data.data(), &message, data.size());
  data[7] = pi_frame_crc(CAN_FRAMES_PI_TORQUE_COMMAND_FRAME_ID, std::span<const uint8_t, 7>(data.data(), 7));
  return data;
}

bool unpack_vcu_pi_status(const uint8_t* data, uint8_t len, VcuPiStatus& out) {
  can_frames_vcu_pi_status_t message{};
  if (len < CAN_FRAMES_VCU_PI_STATUS_LENGTH || can_frames_vcu_pi_status_unpack(&message, data, len) != 0) {
    return false;
  }
  out.pi_in_control = message.vcu_pi_mode != 0;
  out.reason = message.vcu_pi_reason;
  out.rejected_frames = message.vcu_pi_rejected_frames;
  out.driver_torque_nm = can_frames_vcu_pi_status_vcu_pi_driver_torque_decode(message.vcu_pi_driver_torque);
  out.torque_sent_nm = can_frames_vcu_pi_status_vcu_pi_torque_sent_decode(message.vcu_pi_torque_sent);
  out.ceiling_nm = message.vcu_pi_ceiling == UINT16_MAX
                     ? -1.0
                     : can_frames_vcu_pi_status_vcu_pi_ceiling_decode(message.vcu_pi_ceiling);
  return true;
}

const char* vcu_pi_reason_name(uint8_t reason) {
  static constexpr const char* kNames[] = {"ok",          "silent",    "not requested", "bad checksum",
                                           "bad counter", "bad value", "settling",      "waiting for lift"};
  return reason < std::size(kNames) ? kNames[reason] : "unknown";
}

}  // namespace ksu_daq::control
