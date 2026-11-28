#include "ksu_daq/sim/plant_model.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>

extern "C" {
#include "car_step_amk.h"
#include "car_step_dti.h"
}

namespace ksu_daq::sim {

namespace {

using WorkFn = int (*)(long long* n_arg, long long* n_res, long long* n_iw, long long* n_w);

struct Function {
  const char* name;
  int (*step)(const double**, double**, long long*, double*, int);
  WorkFn work;
};

// The hub-motor tables are compiled into each, so one per hub kind (kmslap export-plant)
constexpr Function kFunctions[] = {
  {"car_step_dti", car_step_dti, car_step_dti_work},
  {"car_step_amk", car_step_amk, car_step_amk_work},
};

}  // namespace

int PlantModel::index(const std::vector<std::string>& names, const std::string& name) {
  const auto it = std::find(names.begin(), names.end(), name);
  return it == names.end() ? -1 : static_cast<int>(it - names.begin());
}

std::optional<PlantModel> PlantModel::load(const std::string& json_path, std::string& error) {
  nlohmann::json j;
  try {
    std::ifstream in(json_path);
    if (!in) {
      error = json_path + ": can't read it";
      return std::nullopt;
    }
    j = nlohmann::json::parse(in);
  } catch (const nlohmann::json::exception& e) {
    error = json_path + ": " + e.what();
    return std::nullopt;
  }

  try {
    if (j.at("schema").get<int>() != 1) {
      error = json_path + ": not a schema 1 plant file";
      return std::nullopt;
    }
    PlantModel m;
    m.vehicle_ = j.at("vehicle").get<std::string>();
    m.generated_by_ = j.value("generated_by", "");
    m.dt_ = j.at("dt").get<double>();

    const auto name = j.at("function").get<std::string>();
    const auto f = std::find_if(std::begin(kFunctions), std::end(kFunctions),
                                [&](const Function& fn) { return name == fn.name; });
    if (f == std::end(kFunctions)) {
      error = json_path + ": this build has no step function " + name;
      return std::nullopt;
    }
    m.fn_ = f->step;

    // Each layout's entries are in index order
    const auto names = [&](const char* key, std::vector<std::string>& out) {
      for (const auto& e : j.at(key)) {
        if (e.at("index").get<size_t>() != out.size()) {
          throw std::runtime_error(std::string(key) + " isn't in index order");
        }
        out.push_back(e.at("name").get<std::string>());
      }
    };
    names("state", m.state_names_);
    names("inputs", m.input_names_);
    names("outputs", m.output_names_);
    names("params", m.param_names_);
    for (const auto& e : j.at("params")) {
      m.params_.push_back(e.at("value").get<double>());
    }
    const auto& initial = j.at("initial_state");
    for (const auto& s : m.state_names_) {
      m.initial_state_.push_back(initial.at(s).get<double>());
    }
    m.state_ = m.initial_state_;
    m.next_state_.assign(m.state_.size(), 0);
    m.inputs_.assign(m.input_names_.size(), 0);
    m.outputs_.assign(m.output_names_.size(), 0);

    long long n_arg = 0, n_res = 0, n_iw = 0, n_w = 0;
    f->work(&n_arg, &n_res, &n_iw, &n_w);
    m.iw_.assign(static_cast<size_t>(std::max(n_iw, 1LL)), 0);
    m.w_.assign(static_cast<size_t>(std::max(n_w, 1LL)), 0);
    m.arg_.assign(static_cast<size_t>(std::max(n_arg, 3LL)), nullptr);
    m.res_.assign(static_cast<size_t>(std::max(n_res, 2LL)), nullptr);
    return m;
  } catch (const std::exception& e) {
    error = json_path + ": " + e.what();
    return std::nullopt;
  }
}

bool PlantModel::step() {
  arg_[0] = state_.data();
  arg_[1] = inputs_.data();
  arg_[2] = params_.data();
  res_[0] = next_state_.data();
  res_[1] = outputs_.data();
  if (fn_(arg_.data(), res_.data(), iw_.data(), w_.data(), 0) != 0) {
    return false;
  }
  state_.swap(next_state_);
  return true;
}

}  // namespace ksu_daq::sim
