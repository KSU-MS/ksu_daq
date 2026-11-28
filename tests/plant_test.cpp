// The plant against kmslap: its scripted 3 s drives (tests/vectors/plant_<vehicle>.csv:
// launch, steering, DRS, braking, regen), each row's inputs held for 10 steps from the row's
// state, onto the next row's state; and each row's first-step outputs. kmslap compiles the
// same C with -ffp-contract=off, as this build does, so it should match bit for bit.
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/sim/plan_follower.hpp"
#include "ksu_daq/sim/plant_model.hpp"
#include "ksu_daq/sim/track.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using ksu_daq::sim::PlantModel;
namespace fs = std::filesystem;

namespace {

constexpr int kHold = 10;

struct Csv {
  std::map<std::string, size_t> column;
  std::vector<std::vector<double>> rows;
};

Csv read_csv(const fs::path& path) {
  Csv csv;
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  std::istringstream header(line);
  for (std::string name; std::getline(header, name, ',');) {
    csv.column[name] = csv.column.size();
  }
  while (std::getline(in, line)) {
    std::istringstream row(line);
    std::vector<double> cells;
    for (std::string cell; std::getline(row, cell, ',');) {
      cells.push_back(std::stod(cell));
    }
    csv.rows.push_back(std::move(cells));
  }
  return csv;
}

}  // namespace

TEST(Plant, MatchesKmslap) {
  const fs::path data(KSU_DAQ_DATA);
  int vehicles = 0;
  for (const auto& entry : fs::directory_iterator(data / "tests" / "vectors")) {
    const auto name = entry.path().filename().string();
    if (!name.starts_with("plant_") || !name.ends_with(".csv")) {
      continue;
    }
    const auto vehicle = entry.path().stem().string().substr(6);
    std::string error;
    auto model = PlantModel::load((data / "plant" / (vehicle + ".json")).string(), error);
    ASSERT_TRUE(model) << error;
    const Csv csv = read_csv(entry.path());
    ASSERT_GT(csv.rows.size(), 2u);

    const auto col = [&](const std::string& n) {
      const auto it = csv.column.find(n);
      EXPECT_NE(it, csv.column.end()) << vehicle << ": no column " << n;
      return it == csv.column.end() ? size_t{0} : it->second;
    };
    const auto load_state = [&](const std::vector<double>& row) {
      for (size_t i = 0; i < model->state_names().size(); ++i) {
        model->state()[i] = row[col(model->state_names()[i])];
      }
    };
    load_state(csv.rows[0]);

    size_t exact = 0, values = 0;
    double worst = 0;
    const auto compare = [&](double got, double want, const std::string& what) {
      const double diff = std::abs(got - want) / std::max(1.0, std::abs(want));
      worst = std::max(worst, diff);
      exact += got == want;
      ++values;
      EXPECT_LT(diff, 1e-9) << vehicle << ": " << what << " " << got << ", kmslap " << want;
    };

    for (size_t r = 0; r + 1 < csv.rows.size(); ++r) {
      const auto& row = csv.rows[r];
      for (size_t i = 0; i < model->input_names().size(); ++i) {
        model->inputs()[i] = row[col(model->input_names()[i])];
      }
      for (int k = 0; k < kHold; ++k) {
        ASSERT_TRUE(model->step());
        if (k == 0) {
          for (size_t i = 0; i < model->output_names().size(); ++i) {
            compare(model->outputs()[i], row[col(model->output_names()[i])],
                    "row " + std::to_string(r) + " output " + model->output_names()[i]);
          }
        }
      }
      const auto& next = csv.rows[r + 1];
      for (size_t i = 0; i < model->state_names().size(); ++i) {
        compare(model->state()[i], next[col(model->state_names()[i])],
                "row " + std::to_string(r + 1) + " state " + model->state_names()[i]);
      }
      if (::testing::Test::HasFailure()) {
        return;  // past the first divergence everything differs
      }
    }
    std::cout << vehicle << ": " << csv.rows.size() - 1 << " holds of " << kHold << " steps, " << exact << "/"
              << values << " values bit for bit, worst relative difference " << worst << ", ends at vx "
              << model->state()[model->state_index("vx")] << " m/s\n";
    ++vehicles;
  }
  EXPECT_GT(vehicles, 0) << "no plant vectors in " << (data / "tests" / "vectors");
}

TEST(Track, LoadsAc18) {
  std::string error;
  const auto track = ksu_daq::sim::Track::load(std::string(KSU_DAQ_DATA) + "/tracks/ac18.json", error);
  ASSERT_TRUE(track) << error;
  EXPECT_EQ(track->x.size(), track->y.size());
  EXPECT_GT(track->x.size(), 1000u);
  EXPECT_EQ(track->cones.size(), 179u);
  double lat = 0, lon = 0;
  track->to_lat_lon(0, 0, lat, lon);
  EXPECT_DOUBLE_EQ(lat, track->origin_lat);
  EXPECT_DOUBLE_EQ(lon, track->origin_lon);
}

namespace {

struct LapResult {
  double lap = 0;   // the flying second lap
  double p90 = 0;   // tracking error, m
  double max_error = 0;
  size_t cones = 0;
};

// A plan driven as kmslap laptime drives it: the car at rest on the line's first point, the
// follower at 100 Hz on sim time, the plant at its 5 kHz; the lap is the second, from the
// first crossing back past the start to the next, the integrators warm and the car settled
LapResult drive_plan(const std::string& vehicle, const std::string& track_name, const std::string& lateral) {
  const std::string data(KSU_DAQ_DATA);
  std::string error;
  auto plant = PlantModel::load(data + "/plant/" + vehicle + ".json", error);
  EXPECT_TRUE(plant) << error;
  auto plan = ksu_daq::sim::Plan::load(data + "/plans/" + track_name + "_" + vehicle + ".json", error);
  EXPECT_TRUE(plan) << error;
  const auto params = ksu_daq::models::VehicleParams::load(data + "/vehicle_params/" + vehicle + ".toml", error);
  EXPECT_TRUE(params) << error;
  const auto track = ksu_daq::sim::Track::load(data + "/tracks/" + track_name + ".json", error);
  EXPECT_TRUE(track) << error;
  if (!plant || !plan || !params || !track) {
    return {};
  }
  plan->lateral = lateral;
  auto driver = ksu_daq::sim::PlanFollower::create(*plan, *params, error);
  EXPECT_TRUE(driver) << error;

  const auto st = [&](const char* n) { return size_t(plant->state_index(n)); };
  const auto out = [&](const char* n) { return size_t(plant->output_index(n)); };
  const auto in = [&](const char* n) { return size_t(plant->input_index(n)); };
  const double steer_ratio = params->find("steer_ratio")->value;
  const double max_brake = params->find("max_brake_torque")->value;
  auto& x = plant->state();
  x[st("X")] = plan->x[0];
  x[st("Y")] = plan->y[0];
  x[st("psi")] = plan->heading[0] - plan->beta_ff[0];

  const int per_tick = int(std::lround(0.01 / plant->dt()));
  std::vector<double> errors;
  std::set<size_t> hit;
  LapResult r;
  double t = 0;
  while (driver->laps_done() < 2 && t < 240) {
    const auto& y = plant->outputs();
    const auto cmd = (*driver)(t, {x[st("X")], x[st("Y")], x[st("psi")], x[st("vx")], x[st("vy")], x[st("r")],
                                   y[out("ay")]});
    plant->inputs()[in("steer")] = cmd.steering_wheel / steer_ratio;
    plant->inputs()[in("brake_torque")] = cmd.brake * max_brake;
    plant->inputs()[in("torque_cmd")] = cmd.pedal * plan->peak_torque;
    for (int k = 0; k < per_tick; ++k) {
      EXPECT_TRUE(plant->step());
    }
    t += per_tick * plant->dt();
    if (driver->laps_done() == 1) {  // the flying lap
      errors.push_back(std::abs(driver->lateral_error()));
      r.max_error = std::max(r.max_error, errors.back());
      for (const size_t c : track->cones_touching(x[st("X")], x[st("Y")], x[st("psi")], 1.4, 0.7)) {
        hit.insert(c);
      }
    }
  }
  EXPECT_EQ(driver->laps_done(), 2) << track_name << ": two laps not done in " << t << " s; at s = "
                                    << plan->s[driver->index()];
  if (driver->laps_done() < 2 || errors.empty()) {
    return r;
  }
  std::sort(errors.begin(), errors.end());
  r.lap = driver->lap_times()[1] - driver->lap_times()[0];
  r.p90 = errors[errors.size() * 9 / 10];
  r.cones = hit.size();
  std::cout << track_name << " " << vehicle << " (" << lateral << "): lap " << r.lap << " s (plan " << plan->lap_time
            << " s), tracking " << r.p90 << " m p90, " << r.max_error << " m max, " << r.cones << " cones\n";
  return r;
}

}  // namespace

// kmslap laptime's run of this plan: 59.11 s, no cones
TEST(PlanFollower, LapsAc18AsKmslap) {
  const auto r = drive_plan("rwd_emrax", "ac18", "lqr");
  EXPECT_NEAR(r.lap, 59.11, 0.3);
  EXPECT_LT(r.p90, 0.3);
  EXPECT_EQ(r.cones, 0u);
}

// kmslap's best driven lap of this plan (with the PID; its LQR slides at Michigan's speeds):
// 59.85 s. Michigan 2026's line has no cones
TEST(PlanFollower, LapsMichigan2026AsKmslap) {
  const auto r = drive_plan("rwd_emrax", "michigan2026", "pid");
  EXPECT_NEAR(r.lap, 59.85, 0.5);
  EXPECT_LT(r.p90, 0.5);
}
