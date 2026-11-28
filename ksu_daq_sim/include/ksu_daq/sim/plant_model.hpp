#pragma once

// The car's physics for a virtual car: kmslap's double-track model (python-data-analysis
// kmslap/models/twotrack.py), exported by kmslap export-plant as CasADi-generated C
// (plant/car_step_<hub kind>.c) with its vector layouts and the vehicle's parameters
// (plant/<vehicle>.json). The same step kmslap's drive() runs, checked against its vectors.

#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::sim {

class PlantModel {
 public:
  // Nothing, and why in error, if the layout file can't be read or names a step function
  // this build doesn't have
  static std::optional<PlantModel> load(const std::string& json_path, std::string& error);

  PlantModel(PlantModel&&) = default;
  PlantModel& operator=(PlantModel&&) = default;

  // One step of dt(): state() becomes the next state, outputs() that step's outputs
  bool step();

  const std::string& vehicle() const { return vehicle_; }
  const std::string& generated_by() const { return generated_by_; }
  double dt() const { return dt_; }

  // Indexes by name into each vector; -1 if there's no such entry
  int state_index(const std::string& name) const { return index(state_names_, name); }
  int input_index(const std::string& name) const { return index(input_names_, name); }
  int output_index(const std::string& name) const { return index(output_names_, name); }
  int param_index(const std::string& name) const { return index(param_names_, name); }
  const std::vector<std::string>& state_names() const { return state_names_; }
  const std::vector<std::string>& input_names() const { return input_names_; }
  const std::vector<std::string>& output_names() const { return output_names_; }

  std::vector<double>& state() { return state_; }
  std::vector<double>& inputs() { return inputs_; }
  std::vector<double>& params() { return params_; }
  const std::vector<double>& state() const { return state_; }
  const std::vector<double>& inputs() const { return inputs_; }
  const std::vector<double>& outputs() const { return outputs_; }
  const std::vector<double>& initial_state() const { return initial_state_; }

 private:
  using StepFn = int (*)(const double** arg, double** res, long long* iw, double* w, int mem);
  PlantModel() = default;
  static int index(const std::vector<std::string>& names, const std::string& name);

  std::string vehicle_, generated_by_;
  double dt_ = 0;
  StepFn fn_ = nullptr;
  std::vector<std::string> state_names_, input_names_, output_names_, param_names_;
  std::vector<double> state_, next_state_, inputs_, params_, outputs_, initial_state_;
  std::vector<long long> iw_;
  std::vector<double> w_;
  std::vector<const double*> arg_;  // CasADi uses the slots past its arguments as scratch
  std::vector<double*> res_;
};

}  // namespace ksu_daq::sim
