// The plant against kmslap: its scripted 3 s drives (tests/vectors/plant_<vehicle>.csv:
// launch, steering, DRS, braking, regen), each row's inputs held for 10 steps from the row's
// state, onto the next row's state; and each row's first-step outputs. kmslap compiles the
// same C with -ffp-contract=off, as this build does, so it should match bit for bit.
#include "ksu_daq/sim/plant_model.hpp"
#include "ksu_daq/sim/track.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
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
