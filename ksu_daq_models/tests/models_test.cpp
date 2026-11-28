// The parameter loader, the wheel-load estimator by hand, and parity with kmslap's
// estimate_fz on the vectors it exports (tests/vectors/wheel_loads_<vehicle>.csv, with
// vehicle_params/<vehicle>.toml).
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/models/wheel_loads.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace ksu_daq::models;
namespace fs = std::filesystem;

namespace {

const char* kParams = R"(
schema = 1
vehicle = "test"
generated_by = "hand"

[car.mass]
value = 285.0
unit = "kg"
source = "estimate"
note = "car + driver"
[car.cg_height]
value = 0.2751
unit = "m"
source = "measured"
[car.wheelbase]
value = 1.61544
[car.front_weight]
value = 0.5
[car.track_front]
value = 1.22
[car.track_rear]
value = 1.20
[car.roll_stiffness_front]
value = 0.5
[car.rho]
value = 1.226
[car.cla]
value = 1.69
[car.aero_front]
value = 0.45
[car.central_drive]
value = true
[car.hub_motor]
value = "dti"
)";

WheelLoadParams test_params() {
  std::string error;
  const auto params = VehicleParams::parse(kParams, error);
  EXPECT_TRUE(params) << error;
  const auto p = WheelLoadParams::from(*params, error);
  EXPECT_TRUE(p) << error;
  return *p;
}

}  // namespace

TEST(VehicleParams, Parses) {
  std::string error;
  const auto params = VehicleParams::parse(kParams, error);
  ASSERT_TRUE(params) << error;
  EXPECT_EQ(params->vehicle(), "test");
  const Param* mass = params->find("mass");
  ASSERT_NE(mass, nullptr);
  EXPECT_DOUBLE_EQ(mass->value, 285.0);
  EXPECT_EQ(mass->unit, "kg");
  EXPECT_EQ(mass->source, "estimate");
  EXPECT_EQ(mass->note, "car + driver");
  // Not numbers: skipped
  EXPECT_EQ(params->find("central_drive"), nullptr);
  EXPECT_EQ(params->find("hub_motor"), nullptr);
}

TEST(VehicleParams, RejectsOtherSchemasAndSaysWhatsMissing) {
  std::string error;
  EXPECT_FALSE(VehicleParams::parse("schema = 2\n", error));
  EXPECT_FALSE(VehicleParams::parse("schema = \n", error));
  EXPECT_FALSE(error.empty());

  const auto params = VehicleParams::parse("schema = 1\n[car.mass]\nvalue = 285\n", error);
  ASSERT_TRUE(params) << error;
  EXPECT_DOUBLE_EQ(params->find("mass")->value, 285.0);  // an integer is fine
  EXPECT_FALSE(WheelLoadParams::from(*params, error));
  EXPECT_NE(error.find("cg_height"), std::string::npos);
  EXPECT_NE(error.find("aero_front"), std::string::npos);
  EXPECT_EQ(error.find("mass"), std::string::npos);
}

TEST(WheelLoads, StandingStill) {
  const auto fz = estimate_wheel_loads(test_params(), 0, 0, 0);
  const double each = 285.0 * 9.81 / 4;
  for (const double f : fz) {
    EXPECT_NEAR(f, each, 1e-9);
  }
}

TEST(WheelLoads, TransfersAndClamps) {
  const auto p = test_params();
  // Accelerating loads the rear; turning left (ay > 0) loads the right
  auto fz = estimate_wheel_loads(p, 10, 5, 0);
  EXPECT_GT(fz[2], fz[0]);
  EXPECT_DOUBLE_EQ(fz[0], fz[1]);
  fz = estimate_wheel_loads(p, 10, 0, 10);
  EXPECT_GT(fz[1], fz[0]);
  EXPECT_GT(fz[3], fz[2]);
  // The total is weight plus downforce while nothing clamps
  double total = 0;
  for (const double f : fz) {
    total += f;
  }
  EXPECT_NEAR(total, 285.0 * 9.81 + 0.5 * 1.226 * 100 * 1.69, 1e-9);
  // Hard enough that the inside wheels would go negative
  fz = estimate_wheel_loads(p, 0, 0, 40);
  EXPECT_DOUBLE_EQ(fz[0], 50.0);
  EXPECT_DOUBLE_EQ(fz[2], 50.0);
}

TEST(WheelLoads, MatchesKmslap) {
  const fs::path data(KSU_DAQ_MODELS_DATA);
  std::vector<fs::path> files;
  if (fs::is_directory(data / "tests" / "vectors")) {
    for (const auto& entry : fs::directory_iterator(data / "tests" / "vectors")) {
      const auto name = entry.path().filename().string();
      if (name.starts_with("wheel_loads_") && name.ends_with(".csv")) {
        files.push_back(entry.path());
      }
    }
  }
  if (files.empty()) {
    GTEST_SKIP() << "no vectors from kmslap in " << (data / "tests" / "vectors");
  }

  for (const auto& file : files) {
    const auto vehicle = file.stem().string().substr(std::string("wheel_loads_").size());
    std::string error;
    const auto params = VehicleParams::load((data / "vehicle_params" / (vehicle + ".toml")).string(), error);
    ASSERT_TRUE(params) << error;
    const auto p = WheelLoadParams::from(*params, error);
    ASSERT_TRUE(p) << vehicle << ": " << error;

    std::ifstream in(file);
    std::string line;
    // Either line ending
    const auto next_line = [&] {
      if (!std::getline(in, line)) {
        return false;
      }
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      return true;
    };
    next_line();
    ASSERT_EQ(line, "vx,ax,ay,fz_fl,fz_fr,fz_rl,fz_rr") << file;
    int rows = 0;
    while (next_line()) {
      std::istringstream row(line);
      std::vector<double> v;
      for (std::string cell; std::getline(row, cell, ',');) {
        v.push_back(std::stod(cell));
      }
      ASSERT_EQ(v.size(), 7u) << file << ": " << line;
      const auto fz = estimate_wheel_loads(*p, v[0], v[1], v[2]);
      for (int w = 0; w < 4; ++w) {
        EXPECT_NEAR(fz[w], v[3 + w], 1e-9 * std::max(1.0, std::abs(v[3 + w]))) << vehicle << ": " << line;
      }
      ++rows;
    }
    EXPECT_GT(rows, 0) << file;
    std::cout << vehicle << ": " << rows << " vectors match kmslap\n";
  }
}
