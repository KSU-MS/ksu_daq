// ksu_daq_plant: the car's physics for a virtual car, closing the loop over CAN. Runs
// kmslap's double-track model (ksu_daq_sim's PlantModel) in real time, 5 steps of 0.2 ms
// each millisecond:
//   - in: the VCU's torque command to the inverter (Cascadia M192, on the inverter bus), or a
//     gamepad's throttle through the VCU's pedal map when there's no VCU; the driver's
//     steering and brake from the gamepad
//   - out, at 100 Hz, as the car's own boards would send them: the inverter's motor speed, DC
//     bus current and voltage and torque feedback on the inverter bus (the current also drives
//     ksu_daq_bms_sim --current-from); wheel speeds and the VectorNav's velocity,
//     acceleration, yaw rate, heading and position on the DAQ bus
//   - a Foxglove view: the track's cones and the car in 3D (/plant/track, /plant/car, /tf) and
//     its state (/plant/state)
// The model has no sensor models: what goes out is exact, with only the frames' resolution.
#include "ksu_daq/comms/socket_can.hpp"
#include "ksu_daq/core/signals.hpp"
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/sim/gamepad.hpp"
#include "ksu_daq/sim/plan_follower.hpp"
#include "ksu_daq/sim/plant_model.hpp"
#include "ksu_daq/sim/track.hpp"

#include "can_frames.h"

#include <foxglove/channel.hpp>
#include <foxglove/messages.hpp>
#include <foxglove/server.hpp>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#include <getopt.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cmath>
#include <ctime>
#include <iostream>
#include <memory>
#include <numbers>
#include <filesystem>
#include <optional>
#include <set>
#include <string>
#include <string_view>

#ifndef KSU_VEHICLE
#define KSU_VEHICLE "unknown"
#endif
#ifndef KSU_DAQ_SHARE_DIR
#define KSU_DAQ_SHARE_DIR "."
#endif

namespace {

using ksu_daq::comms::CanFrame;
using ksu_daq::comms::SocketCanReader;
using ksu_daq::comms::SocketCanSender;
using ksu_daq::sim::Gamepad;
using ksu_daq::sim::PlantModel;
using ksu_daq::sim::Track;

constexpr double kPi = std::numbers::pi;
constexpr int64_t kTickNs = 1'000'000;
constexpr double kPedalMapNm = 230;     // the VCU's pedal map without TC: pedal x the EMRAX's peak
constexpr double kSteeringWheelMax = 2.0;  // rad of steering wheel at full stick

struct Options {
  std::string plant = std::string(KSU_DAQ_SHARE_DIR) + "/plant/" KSU_VEHICLE ".json";
  std::string params = std::string(KSU_DAQ_SHARE_DIR) + "/vehicle_params/" KSU_VEHICLE ".toml";
  std::string track = std::string(KSU_DAQ_SHARE_DIR) + "/tracks/ac18.json";
  std::string inv = "vcan_inv";
  std::string daq = "vcan_daq";
  bool torque_from_gamepad = false;
  bool autodrive = false;
  std::string plan;  // default plans/<track>_<vehicle>.json
  std::string lateral;  // override the plan's: lqr or pid
  std::string gamepad;
  int steer_axis = 0, throttle_axis = 5, brake_axis = 2, reset_button = 1;
  std::string host = "0.0.0.0";
  uint16_t port = 8770;
};

void usage(const char* program, std::ostream& out) {
  out << "Usage: " << program << " [options]\n"
      << "\n"
      << "      --inv IF              the inverter bus (default vcan_inv)\n"
      << "      --daq IF              the DAQ bus (default vcan_daq)\n"
      << "      --gamepad DEV         drive with a gamepad (e.g. /dev/input/js0): steering, brake\n"
      << "      --torque-from-gamepad its throttle through the VCU's pedal map, without a VCU\n"
      << "      --autodrive           lap the track on its own: kmslap's driver on its lap plan\n"
      << "      --plan FILE           the lap plan (default plans/<track>_" KSU_VEHICLE ".json)\n"
      << "      --lateral MODE        the driver's steering feedback: lqr or pid (default the plan's)\n"
      << "      --steer-axis N        (default 0)   --throttle-axis N (default 5)\n"
      << "      --brake-axis N        (default 2)   --reset-button N  (default 1: back to the start)\n"
      << "      --plant FILE          the plant layout (default the " KSU_VEHICLE " build's)\n"
      << "      --params FILE         vehicle parameters (steering ratio, brakes)\n"
      << "      --track FILE          (default ac18)\n"
      << "      --host ADDR           Foxglove server address (default 0.0.0.0)\n"
      << "  -p, --port PORT           Foxglove server port (default 8770)\n"
      << "  -h, --help                show this help\n";
}

template <typename T>
bool parse(const char* text, T& out) {
  const std::string_view view(text);
  const auto [end, err] = std::from_chars(view.data(), view.data() + view.size(), out);
  return err == std::errc() && end == view.data() + view.size();
}

enum Long { Inv = 1000, Daq, Pad, TorquePad, Autodrive, PlanOpt, Lateral, SteerAxis, ThrottleAxis, BrakeAxis, ResetButton, Plant, Params, TrackOpt,
            Host };

std::optional<Options> parse_options(int argc, char** argv, int& exit_code) {
  static const option options[] = {
    {"inv", required_argument, nullptr, Inv},
    {"daq", required_argument, nullptr, Daq},
    {"gamepad", required_argument, nullptr, Pad},
    {"torque-from-gamepad", no_argument, nullptr, TorquePad},
    {"autodrive", no_argument, nullptr, Autodrive},
    {"plan", required_argument, nullptr, PlanOpt},
    {"lateral", required_argument, nullptr, Lateral},
    {"steer-axis", required_argument, nullptr, SteerAxis},
    {"throttle-axis", required_argument, nullptr, ThrottleAxis},
    {"brake-axis", required_argument, nullptr, BrakeAxis},
    {"reset-button", required_argument, nullptr, ResetButton},
    {"plant", required_argument, nullptr, Plant},
    {"params", required_argument, nullptr, Params},
    {"track", required_argument, nullptr, TrackOpt},
    {"host", required_argument, nullptr, Host},
    {"port", required_argument, nullptr, 'p'},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
  };
  Options o;
  int opt = 0;
  while ((opt = getopt_long(argc, argv, "p:h", options, nullptr)) != -1) {
    bool ok = true;
    switch (opt) {
      case Inv: o.inv = optarg; break;
      case Daq: o.daq = optarg; break;
      case Pad: o.gamepad = optarg; break;
      case TorquePad: o.torque_from_gamepad = true; break;
      case Autodrive: o.autodrive = true; break;
      case PlanOpt: o.plan = optarg; break;
      case Lateral:
        o.lateral = optarg;
        ok = o.lateral == "lqr" || o.lateral == "pid";
        break;
      case SteerAxis: ok = parse(optarg, o.steer_axis); break;
      case ThrottleAxis: ok = parse(optarg, o.throttle_axis); break;
      case BrakeAxis: ok = parse(optarg, o.brake_axis); break;
      case ResetButton: ok = parse(optarg, o.reset_button); break;
      case Plant: o.plant = optarg; break;
      case Params: o.params = optarg; break;
      case TrackOpt: o.track = optarg; break;
      case Host: o.host = optarg; break;
      case 'p': ok = parse(optarg, o.port); break;
      case 'h':
        usage(argv[0], std::cout);
        exit_code = 0;
        return std::nullopt;
      default:
        usage(argv[0], std::cerr);
        exit_code = 2;
        return std::nullopt;
    }
    if (!ok) {
      std::cerr << argv[0] << ": bad value for " << argv[optind - 1] << "\n";
      exit_code = 2;
      return std::nullopt;
    }
  }
  if (optind < argc || (o.torque_from_gamepad && o.gamepad.empty())) {
    std::cerr << argv[0] << ": " << (optind < argc ? "unexpected arguments" : "--torque-from-gamepad needs --gamepad")
              << "\n";
    exit_code = 2;
    return std::nullopt;
  }
  return o;
}

int64_t monotonic_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t{ts.tv_sec} * 1'000'000'000 + ts.tv_nsec;
}

uint64_t realtime_ns() {
  timespec ts{};
  clock_gettime(CLOCK_REALTIME, &ts);
  return uint64_t(ts.tv_sec) * 1'000'000'000u + uint64_t(ts.tv_nsec);
}

// Encoders without clamping wrap; keep each value in its signal's range first
template <typename Raw>
Raw encode(Raw (*f)(double), double value, double lo, double hi) {
  return f(std::clamp(value, lo, hi));
}

// The plant's state and outputs by name, looked up once
struct Signals {
  int X, Y, psi, vx, vy, r, bus_v, soc, pack_temp, omega[4], kappa[4];
  int ax, ay, motor_torque, motor_rpm, bus_i, fz[4];
  int torque_cmd, steer, brake_torque, drs;

  explicit Signals(const PlantModel& m) {
    const auto need = [](int i, const char* name) {
      if (i < 0) {
        throw std::runtime_error(std::string("the plant has no ") + name);
      }
      return i;
    };
    X = need(m.state_index("X"), "X");
    Y = need(m.state_index("Y"), "Y");
    psi = need(m.state_index("psi"), "psi");
    vx = need(m.state_index("vx"), "vx");
    vy = need(m.state_index("vy"), "vy");
    r = need(m.state_index("r"), "r");
    bus_v = need(m.state_index("bus_v"), "bus_v");
    soc = need(m.state_index("soc"), "soc");
    pack_temp = need(m.state_index("pack_temp"), "pack_temp");
    const char* wheels[] = {"fl", "fr", "rl", "rr"};
    for (int w = 0; w < 4; ++w) {
      omega[w] = need(m.state_index(std::string("omega_") + wheels[w]), "omega");
      kappa[w] = need(m.state_index(std::string("kappa_") + wheels[w]), "kappa");
      fz[w] = need(m.output_index(std::string("fz_") + wheels[w]), "fz");
    }
    ax = need(m.output_index("ax"), "ax");
    ay = need(m.output_index("ay"), "ay");
    motor_torque = need(m.output_index("motor_torque"), "motor_torque");
    motor_rpm = need(m.output_index("motor_rpm"), "motor_rpm");
    bus_i = need(m.output_index("bus_i"), "bus_i");
    torque_cmd = need(m.input_index("torque_cmd"), "torque_cmd");
    steer = need(m.input_index("steer"), "steer");
    brake_torque = need(m.input_index("brake_torque"), "brake_torque");
    drs = need(m.input_index("drs"), "drs");
  }
};

class CanOut {
 public:
  CanOut(const std::string& inv, const std::string& daq) : inv_(inv), daq_(daq) {}

  void send(const PlantModel& m, const Signals& s, const Track& track) {
    const auto& x = m.state();
    const auto& y = m.outputs();
    uint8_t data[8];

    can_frames_m165_motor_position_info_t m165{};
    m165.inv_motor_speed =
      encode(can_frames_m165_motor_position_info_inv_motor_speed_encode, y[s.motor_rpm], -32768, 32767);
    inv_.send(CAN_FRAMES_M165_MOTOR_POSITION_INFO_FRAME_ID, false, data,
              uint8_t(can_frames_m165_motor_position_info_pack(data, &m165, 8)));
    can_frames_m166_current_info_t m166{};
    m166.inv_dc_bus_current = encode(can_frames_m166_current_info_inv_dc_bus_current_encode, y[s.bus_i], -3276.8, 3276.7);
    inv_.send(CAN_FRAMES_M166_CURRENT_INFO_FRAME_ID, false, data, uint8_t(can_frames_m166_current_info_pack(data, &m166, 8)));
    can_frames_m167_voltage_info_t m167{};
    m167.inv_dc_bus_voltage = encode(can_frames_m167_voltage_info_inv_dc_bus_voltage_encode, x[s.bus_v], -3276.8, 3276.7);
    inv_.send(CAN_FRAMES_M167_VOLTAGE_INFO_FRAME_ID, false, data, uint8_t(can_frames_m167_voltage_info_pack(data, &m167, 8)));
    can_frames_m172_torque_and_timer_info_t m172{};
    m172.inv_torque_feedback =
      encode(can_frames_m172_torque_and_timer_info_inv_torque_feedback_encode, y[s.motor_torque], -3276.8, 3276.7);
    inv_.send(CAN_FRAMES_M172_TORQUE_AND_TIMER_INFO_FRAME_ID, false, data,
              uint8_t(can_frames_m172_torque_and_timer_info_pack(data, &m172, 8)));

    // Wheel speeds, rpm
    const uint32_t wheel_ids[] = {CAN_FRAMES_AN1_FL_WHEELSPEED_FRAME_ID, CAN_FRAMES_AN1_FR_WHEELSPEED_FRAME_ID,
                                  CAN_FRAMES_AN1_RL_WHEELSPEED_FRAME_ID, CAN_FRAMES_AN1_RR_WHEELSPEED_FRAME_ID};
    for (int w = 0; w < 4; ++w) {
      can_frames_an1_fl_wheelspeed_t ws{};
      ws.wheel_rpm = encode(can_frames_an1_fl_wheelspeed_wheel_rpm_encode, std::abs(x[s.omega[w]]) * 60 / (2 * kPi), 0,
                            65535);
      daq_.send(wheel_ids[w], false, data, uint8_t(can_frames_an1_fl_wheelspeed_pack(data, &ws, 4)));
    }

    // The VectorNav: NED velocity, body accelerations and rates (x forward, y right, z down),
    // heading clockwise from north. The plant's frame is x east, y north, psi counter-clockwise
    // from east, y left
    const double psi = x[s.psi];
    const double east = x[s.vx] * std::cos(psi) - x[s.vy] * std::sin(psi);
    const double north = x[s.vx] * std::sin(psi) + x[s.vy] * std::cos(psi);
    can_frames_vectornav_velocity_t vel{};
    vel.vn_v_n = encode(can_frames_vectornav_velocity_vn_v_n_encode, north, -327.68, 327.67);
    vel.vn_v_e = encode(can_frames_vectornav_velocity_vn_v_e_encode, east, -327.68, 327.67);
    daq_.send(CAN_FRAMES_VECTORNAV_VELOCITY_FRAME_ID, false, data, uint8_t(can_frames_vectornav_velocity_pack(data, &vel, 6)));
    can_frames_vectornav_acceleration_t acc{};
    acc.vn_accel_x = encode(can_frames_vectornav_acceleration_vn_accel_x_encode, y[s.ax], -327.68, 327.67);
    acc.vn_accel_y = encode(can_frames_vectornav_acceleration_vn_accel_y_encode, -y[s.ay], -327.68, 327.67);
    acc.vn_accel_z = encode(can_frames_vectornav_acceleration_vn_accel_z_encode, -9.81, -327.68, 327.67);
    daq_.send(CAN_FRAMES_VECTORNAV_ACCELERATION_FRAME_ID, false, data,
              uint8_t(can_frames_vectornav_acceleration_pack(data, &acc, 6)));
    can_frames_vectornav_gyro_t gyro{};
    gyro.vn_w_z = encode(can_frames_vectornav_gyro_vn_w_z_encode, -x[s.r], -327.68, 327.67);
    daq_.send(CAN_FRAMES_VECTORNAV_GYRO_FRAME_ID, false, data, uint8_t(can_frames_vectornav_gyro_pack(data, &gyro, 6)));
    can_frames_vectornav_attitude_t att{};
    att.vn_yaw = encode(can_frames_vectornav_attitude_vn_yaw_encode, std::remainder(90 - psi * 180 / kPi, 360), -180, 180);
    daq_.send(CAN_FRAMES_VECTORNAV_ATTITUDE_FRAME_ID, false, data, uint8_t(can_frames_vectornav_attitude_pack(data, &att, 6)));
    double lat = 0, lon = 0;
    track.to_lat_lon(x[s.X], x[s.Y], lat, lon);
    can_frames_vectornav_position_t pos{};
    pos.vn_latitude = encode(can_frames_vectornav_position_vn_latitude_encode, lat, -90, 90);
    pos.vn_longitude = encode(can_frames_vectornav_position_vn_longitude_encode, lon, -180, 180);
    daq_.send(CAN_FRAMES_VECTORNAV_POSITION_FRAME_ID, false, data, uint8_t(can_frames_vectornav_position_pack(data, &pos, 8)));
  }

  uint64_t failed() const { return inv_.failed() + daq_.failed(); }

 private:
  SocketCanSender inv_, daq_;
};

foxglove::messages::Quaternion yaw_quaternion(double yaw) {
  return foxglove::messages::Quaternion{0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
}

// The track, and the racing line a lap plan drives (if there is one)
foxglove::messages::SceneUpdate track_scene(const Track& track, const ksu_daq::sim::Plan* plan) {
  foxglove::messages::SceneEntity e;
  e.frame_id = "world";
  e.id = "track";
  for (const auto& c : track.cones) {
    foxglove::messages::CylinderPrimitive cone;
    cone.pose = foxglove::messages::Pose{foxglove::messages::Vector3{c.x, c.y, 0.16}, foxglove::messages::Quaternion{0, 0, 0, 1}};
    cone.size = foxglove::messages::Vector3{2 * track.cone_radius, 2 * track.cone_radius, 0.32};
    cone.bottom_scale = 1;
    cone.top_scale = 0.15;
    // FSAE Michigan's cones are orange; blue left and yellow right read better here
    cone.color = c.role != "course" ? foxglove::messages::Color{1, 0.45, 0, 1}
                 : c.side == "left" ? foxglove::messages::Color{0.1, 0.3, 1, 1}
                                    : foxglove::messages::Color{1, 0.85, 0, 1};
    e.cylinders.push_back(cone);
  }
  foxglove::messages::LinePrimitive line;
  line.type = foxglove::messages::LinePrimitive::LineType::LINE_LOOP;
  line.thickness = 0.05;
  line.color = foxglove::messages::Color{1, 1, 1, 0.35};
  for (size_t i = 0; i < track.x.size(); ++i) {
    line.points.push_back(foxglove::messages::Point3{track.x[i], track.y[i], 0.01});
  }
  e.lines.push_back(line);
  if (plan != nullptr) {
    foxglove::messages::LinePrimitive racing;
    racing.type = foxglove::messages::LinePrimitive::LineType::LINE_LOOP;
    racing.thickness = 0.08;
    racing.color = foxglove::messages::Color{0.1, 0.9, 0.3, 0.8};
    for (size_t i = 0; i < plan->x.size(); ++i) {
      racing.points.push_back(foxglove::messages::Point3{plan->x[i], plan->y[i], 0.02});
    }
    e.lines.push_back(std::move(racing));
  }
  foxglove::messages::SceneUpdate u;
  u.entities.push_back(std::move(e));
  return u;
}

foxglove::messages::SceneUpdate car_scene(const PlantModel& m, const Signals& s, double wheelbase, double track_width) {
  foxglove::messages::SceneEntity e;
  e.frame_id = "car";
  e.id = "car";
  e.frame_locked = true;
  foxglove::messages::CubePrimitive body;
  body.pose = foxglove::messages::Pose{foxglove::messages::Vector3{0, 0, 0.35}, foxglove::messages::Quaternion{0, 0, 0, 1}};
  body.size = foxglove::messages::Vector3{wheelbase + 1.2, 0.8, 0.5};
  body.color = foxglove::messages::Color{0.55, 0.0, 0.85, 1};  // KSU purple
  e.cubes.push_back(body);
  const double steer = m.inputs()[size_t(s.steer)];
  for (int w = 0; w < 4; ++w) {
    const double x = w < 2 ? wheelbase / 2 : -wheelbase / 2;
    const double y = w % 2 == 0 ? track_width / 2 : -track_width / 2;
    // A cylinder's axis is z: lay it on y, then steer the fronts
    const double yaw = w < 2 ? steer : 0;
    foxglove::messages::CylinderPrimitive wheel;
    wheel.pose = foxglove::messages::Pose{
      foxglove::messages::Vector3{x, y, 0.229},
      foxglove::messages::Quaternion{std::cos(yaw / 2) * std::sin(kPi / 4), std::sin(yaw / 2) * std::sin(kPi / 4),
                           std::sin(yaw / 2) * std::cos(kPi / 4), std::cos(yaw / 2) * std::cos(kPi / 4)}};
    wheel.size = foxglove::messages::Vector3{0.458, 0.458, 0.2};
    wheel.bottom_scale = wheel.top_scale = 1;
    wheel.color = foxglove::messages::Color{0.08, 0.08, 0.08, 1};
    e.cylinders.push_back(wheel);
  }
  foxglove::messages::SceneUpdate u;
  u.entities.push_back(std::move(e));
  return u;
}

}  // namespace

int main(int argc, char** argv) {
  ksu_daq::core::block_shutdown_signals();
  int exit_code = 0;
  const auto options = parse_options(argc, argv, exit_code);
  if (!options) {
    return exit_code;
  }
  const Options o = *options;

  std::string error;
  auto plant = PlantModel::load(o.plant, error);
  const auto track = Track::load(o.track, error);
  const auto params = ksu_daq::models::VehicleParams::load(o.params, error);
  if (!plant || !track || !params) {
    spdlog::critical("{}", error);
    return 1;
  }
  const auto car = [&](const char* name, double fallback) {
    const auto* p = params->find(name);
    return p != nullptr ? p->value : fallback;
  };
  const double steer_ratio = car("steer_ratio", 4.5);
  const double max_brake = car("max_brake_torque", 1500);
  const double wheelbase = car("wheelbase", 1.6);
  const double track_width = car("track_front", 1.2);
  std::optional<Signals> s;
  try {
    s.emplace(*plant);
  } catch (const std::exception& e) {
    spdlog::critical("{}: {}", o.plant, e.what());
    return 1;
  }

  // With --autodrive, kmslap's driver on its lap plan for this track
  std::optional<ksu_daq::sim::Plan> plan;
  std::optional<ksu_daq::sim::PlanFollower> driver;
  if (o.autodrive) {
    const std::string plan_path =
      !o.plan.empty() ? o.plan
                      : std::string(KSU_DAQ_SHARE_DIR) + "/plans/" + std::filesystem::path(o.track).stem().string() + "_" +
                          plant->vehicle() + ".json";
    plan = ksu_daq::sim::Plan::load(plan_path, error);
    if (!plan) {
      spdlog::critical("{}", error);
      return 1;
    }
    if (!o.lateral.empty()) {
      plan->lateral = o.lateral;
    }
    spdlog::info("autodrive: {} (plan {:.2f} s, {} steering)", plan_path, plan->lap_time, plan->lateral);
  }

  // The car at the start of the track, along it; with a plan, rolling at its first point and
  // speed
  const double tire_radius = car("tire_radius", 0.229);
  const auto start = [&] {
    if (plan) {
      driver = ksu_daq::sim::PlanFollower::create(*plan, *params, error);
      if (!driver) {
        throw std::runtime_error(error);
      }
      auto& x = plant->state();
      x = plant->initial_state();
      x[size_t(s->X)] = plan->x[0];
      x[size_t(s->Y)] = plan->y[0];
      x[size_t(s->psi)] = plan->heading[0] - plan->beta_ff[0];
      x[size_t(s->vx)] = plan->v[0];
      for (const int w : s->omega) {
        x[size_t(w)] = plan->v[0] / tire_radius;
      }
      return;
    }
    plant->state() = plant->initial_state();
    plant->state()[size_t(s->X)] = track->x.front();
    plant->state()[size_t(s->Y)] = track->y.front();
    plant->state()[size_t(s->psi)] = track->heading.empty() ? std::atan2(track->y[1] - track->y[0], track->x[1] - track->x[0])
                                                            : track->heading.front();
  };
  try {
    start();
  } catch (const std::exception& e) {
    spdlog::critical("autodrive: {}", e.what());
    return 1;
  }
  spdlog::info("ksu_daq_plant: {} ({}) on {}, {} cones; CAN {} and {}; Foxglove {}:{}", plant->vehicle(),
               plant->generated_by(), track->name, track->cones.size(), o.inv, o.daq, o.host, o.port);

  // The VCU's latest torque command, 0 unless it enables the inverter
  std::atomic<double> vcu_torque{0};
  std::atomic<uint64_t> vcu_frames{0};
  SocketCanReader reader(o.inv, [&](const CanFrame& f) {
    if (!f.extended && f.id == CAN_FRAMES_M192_COMMAND_MESSAGE_FRAME_ID && f.len == 8) {
      can_frames_m192_command_message_t m{};
      if (can_frames_m192_command_message_unpack(&m, f.data.data(), f.len) == 0) {
        vcu_torque.store(m.vcu_inv_inverter_enable != 0
                           ? can_frames_m192_command_message_vcu_inv_torque_command_decode(m.vcu_inv_torque_command)
                           : 0.0);
        vcu_frames.fetch_add(1);
      }
    }
  });
  reader.start();

  CanOut can_out(o.inv, o.daq);
  std::unique_ptr<Gamepad> pad;
  if (!o.gamepad.empty()) {
    pad = std::make_unique<Gamepad>(o.gamepad);
    spdlog::info("gamepad {}: steering axis {}, brake axis {}{}", o.gamepad, o.steer_axis, o.brake_axis,
                 o.torque_from_gamepad ? fmt::format(", throttle axis {} (no VCU)", o.throttle_axis) : "");
  }

  // Foxglove
  foxglove::WebSocketServerOptions server_options;
  server_options.name = "ksu_daq_plant";
  server_options.host = o.host;
  server_options.port = o.port;
  auto server = foxglove::WebSocketServer::create(std::move(server_options));
  if (!server.has_value()) {
    spdlog::critical("Foxglove server on {}:{}: {}", o.host, o.port, foxglove::strerror(server.error()));
    return 1;
  }
  auto track_channel = foxglove::messages::SceneUpdateChannel::create("/plant/track");
  auto car_channel = foxglove::messages::SceneUpdateChannel::create("/plant/car");
  auto tf_channel = foxglove::messages::FrameTransformChannel::create("/tf");
  foxglove::Schema state_schema;
  state_schema.name = "ksu_daq.PlantState";
  state_schema.encoding = "jsonschema";
  static const std::string kStateSchema = R"({"type":"object"})";
  state_schema.data = reinterpret_cast<const std::byte*>(kStateSchema.data());
  state_schema.data_len = kStateSchema.size();
  auto state_channel = foxglove::RawChannel::create("/plant/state", "json", std::move(state_schema));
  if (!track_channel.has_value() || !car_channel.has_value() || !tf_channel.has_value() || !state_channel.has_value()) {
    spdlog::critical("can't make the Foxglove channels");
    return 1;
  }
  const auto track_update = track_scene(*track, plan ? &*plan : nullptr);

  const int substeps = std::max(1, int(std::lround(1e-3 / plant->dt())));
  int64_t next = monotonic_ns();
  uint64_t tick = 0, late = 0;
  double sim_time = 0;
  bool reset_held = false;
  ksu_daq::sim::DriverCommand cmd;
  int laps_seen = 0;
  double lap_start = 0;
  std::set<size_t> cones_hit;
  int sig = 0;
  while ((sig = ksu_daq::core::wait_for_shutdown_signal(std::chrono::milliseconds(0))) == 0) {
    next += kTickNs;
    const timespec wake{time_t(next / 1'000'000'000), long(next % 1'000'000'000)};
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr);
    if (monotonic_ns() - next > 10 * kTickNs) {
      ++late;
      next = monotonic_ns();  // behind by more than 10 ms: don't try to catch up
    }

    // Inputs, held through the tick's steps
    auto& in = plant->inputs();
    double steer = 0, brake = 0, throttle = 0;
    if (pad && pad->poll()) {
      steer = -pad->axis(o.steer_axis);                   // stick left (negative) steers left (+)
      brake = (pad->axis(o.brake_axis) + 1) / 2;          // triggers rest at -1
      throttle = (pad->axis(o.throttle_axis) + 1) / 2;
      const bool reset = pad->button(o.reset_button);
      if (reset && !reset_held) {
        start();
        laps_seen = 0;
        lap_start = sim_time;
        cones_hit.clear();
        spdlog::info("back to the start");
      }
      reset_held = reset;
    }
    if (driver) {
      // kmslap's driver at 100 Hz, as in its sim; its pedal through the VCU's pedal map
      if (tick % 10 == 0) {
        const auto& x = plant->state();
        cmd = (*driver)(sim_time, {x[size_t(s->X)], x[size_t(s->Y)], x[size_t(s->psi)], x[size_t(s->vx)],
                                   x[size_t(s->vy)], x[size_t(s->r)], plant->outputs()[size_t(s->ay)]});
      }
      in[size_t(s->steer)] = cmd.steering_wheel / steer_ratio;
      in[size_t(s->brake_torque)] = cmd.brake * max_brake;
      in[size_t(s->torque_cmd)] = cmd.pedal * plan->peak_torque;
    } else {
      in[size_t(s->steer)] = steer * kSteeringWheelMax / steer_ratio;
      in[size_t(s->brake_torque)] = brake * max_brake;
      in[size_t(s->torque_cmd)] = o.torque_from_gamepad ? throttle * kPedalMapNm : vcu_torque.load();
    }

    for (int i = 0; i < substeps; ++i) {
      if (!plant->step()) {
        spdlog::critical("the plant's step failed");
        return 1;
      }
    }
    sim_time += substeps * plant->dt();

    const auto& x = plant->state();
    const auto& y = plant->outputs();
    if (tick % 10 == 0) {
      can_out.send(*plant, *s, *track);
      for (const size_t c : track->cones_touching(x[size_t(s->X)], x[size_t(s->Y)], x[size_t(s->psi)], 1.4, 0.7)) {
        cones_hit.insert(c);
      }
      if (driver && driver->laps_done() > laps_seen) {
        laps_seen = driver->laps_done();
        const double crossed = driver->lap_times().back();
        spdlog::info("lap {}: {:.2f} s, {} cones", laps_seen, crossed - lap_start, cones_hit.size());
        lap_start = crossed;
        cones_hit.clear();
      }
      const uint64_t now = realtime_ns();
      foxglove::messages::FrameTransform tf;
      tf.parent_frame_id = "world";
      tf.child_frame_id = "car";
      tf.translation = foxglove::messages::Vector3{x[size_t(s->X)], x[size_t(s->Y)], 0};
      tf.rotation = yaw_quaternion(x[size_t(s->psi)]);
      tf_channel->log(tf, now);
      nlohmann::json st = {
        {"t", sim_time}, {"X", x[size_t(s->X)]}, {"Y", x[size_t(s->Y)]}, {"psi", x[size_t(s->psi)]},
        {"vx", x[size_t(s->vx)]}, {"vy", x[size_t(s->vy)]}, {"r", x[size_t(s->r)]}, {"ax", y[size_t(s->ax)]},
        {"ay", y[size_t(s->ay)]}, {"torque_cmd", in[size_t(s->torque_cmd)]}, {"steer", in[size_t(s->steer)]},
        {"brake_torque", in[size_t(s->brake_torque)]}, {"motor_torque", y[size_t(s->motor_torque)]},
        {"motor_rpm", y[size_t(s->motor_rpm)]}, {"bus_v", x[size_t(s->bus_v)]}, {"bus_i", y[size_t(s->bus_i)]},
        {"soc", x[size_t(s->soc)]}, {"pack_temp", x[size_t(s->pack_temp)]},
        {"omega", {x[size_t(s->omega[0])], x[size_t(s->omega[1])], x[size_t(s->omega[2])], x[size_t(s->omega[3])]}},
        {"kappa", {x[size_t(s->kappa[0])], x[size_t(s->kappa[1])], x[size_t(s->kappa[2])], x[size_t(s->kappa[3])]}},
        {"fz", {y[size_t(s->fz[0])], y[size_t(s->fz[1])], y[size_t(s->fz[2])], y[size_t(s->fz[3])]}},
        {"vcu_frames", vcu_frames.load()}, {"cones_this_lap", cones_hit.size()}};
      if (driver) {
        st["driver"] = {{"pedal", cmd.pedal}, {"brake", cmd.brake}, {"steering_wheel", cmd.steering_wheel},
                        {"lateral_error", driver->lateral_error()}, {"laps", driver->laps_done()},
                        {"lap_time", sim_time - lap_start}};
      }
      const std::string text = st.dump();
      state_channel->log(reinterpret_cast<const std::byte*>(text.data()), text.size(), now);
    }
    if (tick % 33 == 0) {
      car_channel->log(car_scene(*plant, *s, wheelbase, track_width), realtime_ns());
    }
    if (tick % 1000 == 0) {
      track_channel->log(track_update, realtime_ns());
    }
    if (tick % 5000 == 0) {
      spdlog::info("t {:.0f} s: at ({:.1f}, {:.1f}) m, {:.1f} m/s, {:.0f} N m, {:.0f} V {:.0f} A, SOC {:.3f}{}{}{}",
                   sim_time, x[size_t(s->X)], x[size_t(s->Y)], x[size_t(s->vx)], y[size_t(s->motor_torque)],
                   x[size_t(s->bus_v)], y[size_t(s->bus_i)], x[size_t(s->soc)],
                   !o.torque_from_gamepad && !driver && vcu_frames.load() == 0 ? "; no torque command from a VCU yet" : "",
                   late > 0 ? fmt::format("; {} times behind", late) : "",
                   can_out.failed() > 0 ? fmt::format("; {} frames not sent", can_out.failed()) : "");
    }
    ++tick;
  }

  spdlog::info("{}: stopping", strsignal(sig));
  reader.stop();
  server->stop();
  return 0;
}
