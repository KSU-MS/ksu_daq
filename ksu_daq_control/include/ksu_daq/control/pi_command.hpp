#pragma once

// The Pi's side of the VCU's supervisor (kms-vcu docs/pi-supervisor.md): the torque ceiling
// it sends, pi_torque_command, and the VCU's view of it, vcu_pi_status, both on the DAQ bus.

#include <array>
#include <cstdint>
#include <span>

namespace ksu_daq::control {

// CRC-8 SAE J1850: poly 0x1D, init and final xor 0xFF
uint8_t crc8_sae_j1850(std::span<const uint8_t> bytes);

// The CRC the VCU checks: over the frame ID as 2 bytes little endian, then data bytes 0-6
uint8_t pi_frame_crc(uint32_t id, std::span<const uint8_t, 7> data);

uint32_t pi_torque_command_id();

// pi_torque_command's 8 bytes: the ceiling (clamped to what the frame can carry; the VCU
// rejects more than its MAX_TORQUE_LIMIT_NM), whether the Pi wants control, the low 4 bits
// of counter, and the CRC
std::array<uint8_t, 8> pi_torque_command(double ceiling_nm, bool engage, uint8_t counter);

uint32_t vcu_pi_status_id();

struct VcuPiStatus {
  bool pi_in_control = false;  // vcu_pi_mode
  uint8_t reason = 0;          // vcu_pi_reason: why control is local, 0 when it isn't
  uint8_t rejected_frames = 0;
  double driver_torque_nm = 0;  // the driver's pedal request
  double torque_sent_nm = 0;    // what the VCU commands
  double ceiling_nm = 0;        // the ceiling in force; negative for none
};

// false if the frame is too short
bool unpack_vcu_pi_status(const uint8_t* data, uint8_t len, VcuPiStatus& out);

// vcu_pi_reason's DBC choice name
const char* vcu_pi_reason_name(uint8_t reason);

}  // namespace ksu_daq::control
