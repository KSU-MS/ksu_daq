#include "ksu_daq/sim/plan_follower.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>

namespace ksu_daq::sim {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kG = 9.81;  // kmslap's G

// numpy.interp: linear between breakpoints, the end values outside them
double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
  if (x <= xp.front()) {
    return fp.front();
  }
  if (x >= xp.back()) {
    return fp.back();
  }
  const auto j = size_t(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin()) - 1;
  return (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]) * (x - xp[j]) + fp[j];
}

// Python's %, for the heading error's wrap
double pymod(double a, double b) {
  const double r = std::fmod(a, b);
  return r < 0 ? r + b : r;
}

}  // namespace

std::optional<Plan> Plan::load(const std::string& json_path, std::string& error) {
  try {
    std::ifstream jin(json_path);
    if (!jin) {
      error = json_path + ": can't read it";
      return std::nullopt;
    }
    const auto j = nlohmann::json::parse(jin);
    Plan p;
    p.length = j.at("plan").at("line_length_m").get<double>();
    p.lap_time = j.at("plan").value("lap_time_s", 0.0);
    const auto& g = j.at("follower").at("gains");
    p.lateral = g.value("lateral", "lqr");
    if (p.lateral != "lqr" && p.lateral != "pid") {
      error = json_path + ": lateral " + p.lateral + ", not lqr or pid";
      return std::nullopt;
    }
    p.k_lateral = g.at("k_lateral").get<double>();
    p.k_heading = g.at("k_heading").get<double>();
    p.k_yaw = g.at("k_yaw").get<double>();
    p.k_lateral_i = g.at("k_lateral_i").get<double>();
    p.speed_preview = g.at("speed_preview").get<double>();
    p.speed_kp = g.at("speed_kp").get<double>();
    p.speed_ki = g.at("speed_ki").get<double>();
    p.accel_max = g.at("accel_max").get<double>();
    p.brake_max = g.at("brake_max").get<double>();
    p.peak_torque = g.at("peak_torque").get<double>();
    p.max_steering_wheel = g.at("max_steering_wheel").get<double>();
    p.slide_lo = g.at("slide_lift").at(0).get<double>();
    p.slide_hi = g.at("slide_lift").at(1).get<double>();
    const auto& l = j.at("follower").at("lqr");
    p.lqr_speeds = l.at("speeds_m_s").get<std::vector<double>>();
    p.lqr_fracs = l.at("ay_fractions").get<std::vector<double>>();
    p.ay_peak_speeds = l.at("ay_peak_speeds_m_s").get<std::vector<double>>();
    p.ay_peak = l.at("ay_peak_m_s2").get<std::vector<double>>();
    p.lqr = l.at("gains").get<std::vector<std::vector<std::array<double, 4>>>>();
    if (p.lqr.size() != p.lqr_speeds.size() || p.lqr.front().size() != p.lqr_fracs.size()) {
      error = json_path + ": the LQR table doesn't match its speeds and fractions";
      return std::nullopt;
    }

    std::string csv_path = json_path;
    csv_path.replace(csv_path.size() - 5, 5, ".csv");
    std::ifstream cin(csv_path);
    if (!cin) {
      error = csv_path + ": can't read it";
      return std::nullopt;
    }
    std::string line;
    std::getline(cin, line);
    std::map<std::string, size_t> col;
    {
      std::istringstream header(line);
      for (std::string name; std::getline(header, name, ',');) {
        col[name] = col.size();
      }
    }
    std::vector<double>* fields[] = {&p.s, &p.x, &p.y, &p.heading, &p.k, &p.v, &p.a_target, &p.steer_ff, &p.beta_ff,
                                     &p.yaw_ff};
    const char* names[] = {"s", "x", "y", "heading", "curvature", "v", "a_target", "steer_ff", "beta_ff", "yaw_ff"};
    std::vector<size_t> at;
    for (const char* name : names) {
      if (!col.contains(name)) {
        error = csv_path + ": no column " + name;
        return std::nullopt;
      }
      at.push_back(col[name]);
    }
    while (std::getline(cin, line)) {
      std::istringstream row(line);
      std::vector<double> cells;
      for (std::string cell; std::getline(row, cell, ',');) {
        cells.push_back(std::stod(cell));
      }
      for (size_t f = 0; f < at.size(); ++f) {
        fields[f]->push_back(cells.at(at[f]));
      }
    }
    if (p.s.size() < 10) {
      error = csv_path + ": too short";
      return std::nullopt;
    }
    return p;
  } catch (const std::exception& e) {
    error = json_path + ": " + e.what();
    return std::nullopt;
  }
}

std::optional<PlanFollower> PlanFollower::create(Plan plan, const models::VehicleParams& params, std::string& error) {
  Car c{};
  const std::pair<const char*, double*> fields[] = {
    {"mass", &c.mass}, {"front_weight", &c.front_weight}, {"wheelbase", &c.wheelbase},
    {"steer_ratio", &c.steer_ratio}, {"tire_radius", &c.tire_radius}, {"final_drive", &c.final_drive},
    {"driveline_eff", &c.driveline_eff}, {"max_brake_torque", &c.max_brake_torque}, {"rho", &c.rho},
    {"cda", &c.cda}, {"cla", &c.cla}, {"crr", &c.crr},
  };
  std::string missing;
  for (const auto& [name, field] : fields) {
    if (const auto* p = params.find(name)) {
      *field = p->value;
    } else {
      missing += missing.empty() ? name : std::string(", ") + name;
    }
  }
  if (!missing.empty()) {
    error = "missing " + missing;
    return std::nullopt;
  }
  return PlanFollower(std::move(plan), c);
}

// Path.ahead: the first point at least dist past point i, around the loop
size_t PlanFollower::ahead(size_t i, double dist) const {
  const double rem = pymod(plan_.s[i] + dist, plan_.length);
  return size_t(std::lower_bound(plan_.s.begin(), plan_.s.end(), rem) - plan_.s.begin()) % plan_.s.size();
}

DriverCommand PlanFollower::operator()(double t, const DriverObs& o) {
  const auto& p = plan_;
  const size_t n = p.s.size();

  // The nearest point, searching forward from the last
  size_t best = i_;
  double best_d = INFINITY;
  for (size_t k = 0; k < 200; ++k) {
    const size_t j = (i_ + k) % n;
    const double d = std::hypot(p.x[j] - o.X, p.y[j] - o.Y);
    if (d < best_d) {
      best_d = d;
      best = j;
    }
  }
  if (best + n / 2 < i_) {
    ++laps_done_;
    lap_times_.push_back(t);
  }
  i_ = best;
  const double dt = t_last_ ? t - *t_last_ : 0.0;
  t_last_ = t;
  const size_t i = i_;

  double h = p.heading[i];
  e_lat_ = -std::sin(h) * (o.X - p.x[i]) + std::cos(h) * (o.Y - p.y[i]);  // + left of the line
  // The plan's feedforward scaled from its speed to this one (steady-state bicycle)
  const double ratio = std::min(std::max(o.vx / std::max(p.v[i], 1.0), 0.0), 1.5);
  const double slip = ratio * ratio;
  const double lr = car_.front_weight * car_.wheelbase;
  const double beta = lr * p.k[i] + (p.beta_ff[i] - lr * p.k[i]) * slip;
  h = h - beta;  // the body's planned heading
  const double e_head = pymod(o.psi - h + kPi, 2 * kPi) - kPi;
  const size_t j = ahead(i, 0.0);  // the plan's steer already leads: no preview
  const double kin = car_.wheelbase * p.k[j];
  const double delta_ff = kin + (p.steer_ff[j] - kin) * slip;
  const double yaw_ref = p.yaw_ff[i] * ratio;

  // The lateral feedback: LQR on the path errors (its gains for this speed and how near the
  // tires are to their peak), or the PID's fixed gains
  double fb = 0;
  if (p.lateral == "pid") {
    fb = p.k_lateral * e_lat_ + p.k_heading * e_head + p.k_yaw * (o.r - yaw_ref) + lat_integral_;
  } else {
    const double beta_now = std::atan2(o.vy, std::max(o.vx, 0.5));
    const double e_lat_rate = std::hypot(o.vx, o.vy) * std::sin(o.psi + beta_now - p.heading[i]);
    const double frac = std::min(std::abs(o.ay) / interp(o.vx, p.ay_peak_speeds, p.ay_peak), p.lqr_fracs.back());
    double k[4];
    for (int c = 0; c < 4; ++c) {
      std::vector<double> at_speed(p.lqr_fracs.size());
      for (size_t f = 0; f < p.lqr_fracs.size(); ++f) {
        std::vector<double> column(p.lqr_speeds.size());
        for (size_t v = 0; v < p.lqr_speeds.size(); ++v) {
          column[v] = p.lqr[v][f][size_t(c)];
        }
        at_speed[f] = interp(o.vx, p.lqr_speeds, column);
      }
      k[c] = interp(frac, p.lqr_fracs, at_speed);
    }
    fb = k[0] * e_lat_ + k[1] * e_lat_rate + k[2] * e_head + k[3] * (o.r - yaw_ref) + lat_integral_;
  }
  double sw = (delta_ff - fb) * car_.steer_ratio;
  if (std::abs(sw) < p.max_steering_wheel) {  // anti-windup
    lat_integral_ += p.k_lateral_i * e_lat_ * dt;
  }
  sw = std::clamp(sw, -p.max_steering_wheel, p.max_steering_wheel);

  // Speed: the lowest target over the preview, the plan's acceleration there, and a PI
  const size_t end = ahead(i, p.speed_preview * o.vx);
  double target = INFINITY;
  for (size_t w = i;; w = (w + 1) % n) {
    target = std::min(target, p.v[w]);
    if (w == end) {
      break;
    }
  }
  const double a_ff = p.a_target[end];
  const double err = target - o.vx;
  double a_des = a_ff + p.speed_kp * err + integral_;
  if (std::abs(a_ff) < 0.5 && -p.brake_max < a_des && a_des < p.accel_max) {
    integral_ = std::min(std::max(integral_ + p.speed_ki * err * dt, -2.0), 4.0);
  }
  a_des = std::min(std::max(a_ff + p.speed_kp * err + integral_, -p.brake_max), p.accel_max);

  const auto& c = car_;
  const double resist = 0.5 * c.rho * c.cda * o.vx * o.vx + c.crr * (c.mass * kG + 0.5 * c.rho * c.cla * o.vx * o.vx);
  const double force = c.mass * a_des + resist;
  const double motor = force * c.tire_radius / (c.final_drive * c.driveline_eff);
  double pedal = std::max(0.0, motor / p.peak_torque);
  const double brake = std::max(0.0, -force * c.tire_radius / c.max_brake_torque);
  const double rear_slip = std::abs(std::atan2(o.vy - o.r * lr, std::max(o.vx, 0.5)));
  pedal *= std::min(1.0, std::max(0.0, (p.slide_hi - rear_slip) / (p.slide_hi - p.slide_lo)));
  return {std::min(pedal, 1.0), std::min(brake, 1.0), sw};
}

}  // namespace ksu_daq::sim
