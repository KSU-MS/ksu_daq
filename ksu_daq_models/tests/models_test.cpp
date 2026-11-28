// The parameter loader, the wheel-load estimator by hand, and parity with kmslap on the
// vectors it exports (tests/vectors/<kind>_<vehicle>.csv, with vehicle_params/<vehicle>.toml):
// estimate_fz, and the pack's Pack.solve_at and Pack.step.
#include "ksu_daq/models/pack.hpp"
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/models/wheel_loads.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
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

namespace {

struct Vectors {
  std::string vehicle;
  VehicleParams params;
  std::vector<std::vector<double>> rows;
};

// Every vehicle's tests/vectors/<kind>_<vehicle>.csv with that header, and its parameters
std::vector<Vectors> load_vectors(const std::string& kind, const std::string& header) {
  const fs::path data(KSU_DAQ_MODELS_DATA);
  std::vector<Vectors> out;
  if (!fs::is_directory(data / "tests" / "vectors")) {
    return out;
  }
  for (const auto& entry : fs::directory_iterator(data / "tests" / "vectors")) {
    const auto name = entry.path().filename().string();
    if (!name.starts_with(kind + "_") || !name.ends_with(".csv")) {
      continue;
    }
    Vectors v;
    v.vehicle = entry.path().stem().string().substr(kind.size() + 1);
    std::string error;
    auto params = VehicleParams::load((data / "vehicle_params" / (v.vehicle + ".toml")).string(), error);
    EXPECT_TRUE(params) << error;
    if (!params) {
      continue;
    }
    v.params = std::move(*params);

    std::ifstream in(entry.path());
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
    EXPECT_EQ(line, header) << entry.path();
    while (next_line()) {
      std::istringstream row(line);
      std::vector<double> cells;
      for (std::string cell; std::getline(row, cell, ',');) {
        cells.push_back(std::stod(cell));
      }
      v.rows.push_back(std::move(cells));
    }
    EXPECT_FALSE(v.rows.empty()) << entry.path();
    out.push_back(std::move(v));
  }
  return out;
}

// Within 1e-9 relative; counts the ones that are bit for bit
void expect_close(double got, double want, int& exact, const std::string& context) {
  EXPECT_NEAR(got, want, 1e-9 * std::max(1.0, std::abs(want))) << context;
  exact += got == want;
}

}  // namespace

TEST(WheelLoads, MatchesKmslap) {
  const auto all = load_vectors("wheel_loads", "vx,ax,ay,fz_fl,fz_fr,fz_rl,fz_rr");
  if (all.empty()) {
    GTEST_SKIP() << "no wheel_loads vectors from kmslap";
  }
  for (const auto& v : all) {
    std::string error;
    const auto p = WheelLoadParams::from(v.params, error);
    ASSERT_TRUE(p) << v.vehicle << ": " << error;
    int exact = 0;
    for (const auto& r : v.rows) {
      ASSERT_EQ(r.size(), 7u);
      const auto fz = estimate_wheel_loads(*p, r[0], r[1], r[2]);
      for (int w = 0; w < 4; ++w) {
        expect_close(fz[w], r[3 + w], exact, v.vehicle);
      }
    }
    std::cout << v.vehicle << ": " << v.rows.size() << " wheel-load vectors, " << exact << "/" << 4 * v.rows.size()
              << " values bit for bit\n";
  }
}

TEST(Pack, SolveMatchesKmslap) {
  const auto all = load_vectors("pack_solve", "soc,temp_c,power_w,charge_peak,bus_v,current_a");
  if (all.empty()) {
    GTEST_SKIP() << "no pack_solve vectors from kmslap";
  }
  for (const auto& v : all) {
    std::string error;
    const auto p = PackParams::from(v.params, error);
    ASSERT_TRUE(p) << v.vehicle << ": " << error;
    int exact = 0;
    for (const auto& r : v.rows) {
      ASSERT_EQ(r.size(), 6u);
      const auto op = pack_solve_at(*p, r[0], r[1], r[2], r[3] != 0);
      const std::string context = v.vehicle + " soc " + std::to_string(r[0]) + " T " + std::to_string(r[1]) + " P " +
                                  std::to_string(r[2]) + " peak " + std::to_string(r[3]);
      expect_close(op.bus_v, r[4], exact, context);
      expect_close(op.current_a, r[5], exact, context);
    }
    std::cout << v.vehicle << ": " << v.rows.size() << " pack_solve vectors, " << exact << "/" << 2 * v.rows.size()
              << " values bit for bit\n";
  }
}

TEST(Pack, StepMatchesKmslap) {
  const auto all = load_vectors(
    "pack_step", "soc,temp_c,current_a,dt,charge_peak_used,soc_next,temp_next,charge_peak_used_next");
  if (all.empty()) {
    GTEST_SKIP() << "no pack_step vectors from kmslap";
  }
  for (const auto& v : all) {
    std::string error;
    const auto p = PackParams::from(v.params, error);
    ASSERT_TRUE(p) << v.vehicle << ": " << error;
    int exact = 0;
    for (const auto& r : v.rows) {
      ASSERT_EQ(r.size(), 8u);
      const auto next = pack_step(*p, {r[0], r[1], r[4]}, r[2], r[3]);
      expect_close(next.soc, r[5], exact, v.vehicle);
      expect_close(next.temp_c, r[6], exact, v.vehicle);
      expect_close(next.charge_peak_used, r[7], exact, v.vehicle);
    }
    std::cout << v.vehicle << ": " << v.rows.size() << " pack_step vectors, " << exact << "/" << 3 * v.rows.size()
              << " values bit for bit\n";
  }
}
