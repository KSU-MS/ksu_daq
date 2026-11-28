// pi_torque_command as the VCU checks it: frames from kms-vcu's reference (renode/fakepi.py's
// crc8 and command(), on its DBC), and vcu_pi_status read back.
#include "ksu_daq/control/pi_command.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <string_view>

using namespace ksu_daq::control;

TEST(PiCommand, Crc8SaeJ1850CheckValue) {
  constexpr std::string_view check = "123456789";
  EXPECT_EQ(crc8_sae_j1850({reinterpret_cast<const uint8_t*>(check.data()), check.size()}), 0x4B);
}

TEST(PiCommand, MatchesFakePi) {
  struct Case {
    double ceiling_nm;
    bool engage;
    uint8_t counter;
    std::array<uint8_t, 8> frame;
  };
  const Case cases[] = {
    {24.5, true, 0x13, {0xF5, 0x00, 0x01, 0x00, 0x00, 0x00, 0x03, 0xB2}},
    {240.0, true, 0, {0x60, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0xF5}},
    {0.0, false, 15, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0F, 0xD9}},
    {6553.5, true, 7, {0xFF, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x07, 0xA7}},
  };
  EXPECT_EQ(pi_torque_command_id(), 0x010u);
  for (const auto& c : cases) {
    EXPECT_EQ(pi_torque_command(c.ceiling_nm, c.engage, c.counter), c.frame) << c.ceiling_nm;
  }
}

TEST(PiCommand, ClampsWhatTheFrameCantCarry) {
  EXPECT_EQ(pi_torque_command(-5, true, 0), pi_torque_command(0, true, 0));
  EXPECT_EQ(pi_torque_command(1e9, true, 0), pi_torque_command(6553.5, true, 0));
  EXPECT_EQ(pi_torque_command(0.0 / 0.0, true, 0), pi_torque_command(0, true, 0));
}

TEST(VcuPiStatus, Unpacks) {
  // In control, reason ok, 3 rejected, driver 100.0 Nm, sent 50.0 Nm, ceiling 50.0 Nm
  const std::array<uint8_t, 8> frame{0x01, 0x03, 0xE8, 0x03, 0xF4, 0x01, 0xF4, 0x01};
  VcuPiStatus s;
  ASSERT_TRUE(unpack_vcu_pi_status(frame.data(), 8, s));
  EXPECT_TRUE(s.pi_in_control);
  EXPECT_EQ(s.reason, 0);
  EXPECT_EQ(s.rejected_frames, 3);
  EXPECT_DOUBLE_EQ(s.driver_torque_nm, 100.0);
  EXPECT_DOUBLE_EQ(s.torque_sent_nm, 50.0);
  EXPECT_DOUBLE_EQ(s.ceiling_nm, 50.0);

  // Local, waiting for lift (7 in bits 1-4), no ceiling
  const std::array<uint8_t, 8> local{0x0E, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF};
  ASSERT_TRUE(unpack_vcu_pi_status(local.data(), 8, s));
  EXPECT_FALSE(s.pi_in_control);
  EXPECT_STREQ(vcu_pi_reason_name(s.reason), "waiting for lift");
  EXPECT_LT(s.ceiling_nm, 0);

  EXPECT_FALSE(unpack_vcu_pi_status(frame.data(), 7, s));
}
