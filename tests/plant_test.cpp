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

// A lap of ac18 the way kmslap drove its plan: the plan follower at 100 Hz, the plant at its
// 5 kHz, from a rolling start at the plan's first point and speed. kmslap's own run of this
// plan took 59.11 s without touching a cone
TEST(PlanFollower, LapsAc18) {
  const std::string data(KSU_DAQ_DATA);
  std::string error;
  auto plant = PlantModel::load(data + "/plant/rwd_emrax.json", error);
  ASSERT_TRUE(plant) << error;
  auto plan = ksu_daq::sim::Plan::load(data + "/plans/ac18_rwd_emrax.json", error);
  ASSERT_TRUE(plan) << error;
  const auto params = ksu_daq::models::VehicleParams::load(data + "/vehicle_params/rwd_emrax.toml", error);
  ASSERT_TRUE(params) << error;
  const auto track = ksu_daq::sim::Track::load(data + "/tracks/ac18.json", error);
  ASSERT_TRUE(track) << error;
  auto driver = ksu_daq::sim::PlanFollower::create(*plan, *params, error);
  ASSERT_TRUE(driver) << error;

  const auto st = [&](const char* n) { return size_t(plant->state_index(n)); };
  const auto out = [&](const char* n) { return size_t(plant->output_index(n)); };
  const auto in = [&](const char* n) { return size_t(plant->input_index(n)); };
  const double radius = params->find("tire_radius")->value;
  const double steer_ratio = params->find("steer_ratio")->value;
  const double max_brake = params->find("max_brake_torque")->value;
  auto& x = plant->state();
  x[st("X")] = plan->x[0];
  x[st("Y")] = plan->y[0];
  x[st("psi")] = plan->heading[0] - plan->beta_ff[0];
  x[st("vx")] = plan->v[0];
  for (const char* w : {"omega_fl", "omega_fr", "omega_rl", "omega_rr"}) {
    x[st(w)] = plan->v[0] / radius;
  }

  const int per_tick = int(std::lround(0.01 / plant->dt()));
  std::vector<double> errors;
  std::set<size_t> hit;
  double t = 0, max_error = 0;
  while (driver->laps_done() < 1 && t < 120) {
    const auto& y = plant->outputs();
    const auto cmd = (*driver)(t, {x[st("X")], x[st("Y")], x[st("psi")], x[st("vx")], x[st("vy")], x[st("r")],
                                   y[out("ay")]});
    plant->inputs()[in("steer")] = cmd.steering_wheel / steer_ratio;
    plant->inputs()[in("brake_torque")] = cmd.brake * max_brake;
    plant->inputs()[in("torque_cmd")] = cmd.pedal * plan->peak_torque;
    for (int k = 0; k < per_tick; ++k) {
      ASSERT_TRUE(plant->step());
    }
    t += per_tick * plant->dt();
    errors.push_back(std::abs(driver->lateral_error()));
    max_error = std::max(max_error, errors.back());
    for (const size_t c : track->cones_touching(x[st("X")], x[st("Y")], x[st("psi")], 1.4, 0.7)) {
      hit.insert(c);
    }
  }
  ASSERT_EQ(driver->laps_done(), 1) << "no lap in " << t << " s; stuck at s = " << plan->s[driver->index()];
  std::sort(errors.begin(), errors.end());
  const double lap = driver->lap_times().front();
  const double p90 = errors[errors.size() * 9 / 10];
  std::cout << "ac18: lap " << lap << " s (plan " << plan->lap_time << " s, kmslap's driver 59.11 s), tracking "
            << p90 << " m p90, " << max_error << " m max, " << hit.size() << " cones\n";
  EXPECT_NEAR(lap, 59.11, 1.5);
  EXPECT_LT(p90, 0.3);
  EXPECT_EQ(hit.size(), 0u);
}
