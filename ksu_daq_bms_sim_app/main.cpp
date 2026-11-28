// ksu_daq_bms_sim: the accumulator and its BMS, simulated, for a virtual car. Every cell
// follows kmslap's pack model (ksu_daq_models' pack, from the vehicle's [pack.*]
// parameters), with optional cell-to-cell spread, and the BMS reports them over CAN as the
// car's would:
//   - the Orion summary every 8 ms: pack current and voltages (0x6B1), lowest and average
//     cell voltage and the temperatures (0x6B2), and SOC (0x6B3) every 100 ms;
//   - its charge limits (the charger message, 0x1806E5F4) every 800 ms;
//   - every cell voltage (0x6B5) and temperature (0x6B6), all groups every 200 ms.
// On every interface given: the next car's BMS sends on the DAQ bus as well as its own.
//
// The pack current is fixed (--current) or the inverter's DC bus current (--current-from),
// which the plant node sends on a virtual car.
#include "ksu_daq/comms/socket_can.hpp"
#include "ksu_daq/core/signals.hpp"
#include "ksu_daq/models/pack.hpp"
#include "ksu_daq/models/vehicle_params.hpp"

#include "can_frames.h"

#include <spdlog/fmt/ranges.h>
#include <spdlog/spdlog.h>

#include <getopt.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cmath>
#include <ctime>
#include <iostream>
#include <memory>
#include <numeric>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <vector>

#ifndef KSU_VEHICLE
#define KSU_VEHICLE "unknown"
#endif
#ifndef KSU_DAQ_PARAMS_DIR
#define KSU_DAQ_PARAMS_DIR "vehicle_params"
#endif

namespace {

using ksu_daq::comms::CanFrame;
using ksu_daq::comms::SocketCanReader;
using ksu_daq::comms::SocketCanSender;
using namespace ksu_daq::models;

constexpr int kVoltagesPerFrame = 3;
constexpr int kTempsPerFrame = 7;
constexpr int64_t kTickNs = 8'000'000;  // the Orion's summary period
constexpr int kCellFramesTicks = 25;    // 200 ms for every cell frame

struct Options {
  std::vector<std::string> interfaces;
  std::string params = std::string(KSU_DAQ_PARAMS_DIR) + "/" KSU_VEHICLE ".toml";
  double current_a = 0;
  std::string current_from;
  double soc = 0.9;
  double temp_c = 25;
  unsigned sensors = 0;  // 0: one per cell
  uint32_t seed = 1;
  // Cell-to-cell spread, standard deviations as fractions. UNVERIFIED defaults: capacity and
  // resistance from published studies of new cells (not our cells), cooling from the KS6e
  // pack's thermistors (~10% of the temperature rise; a different pack)
  double capacity_sd = 0.0075;
  double resistance_sd = 0.035;
  double cooling_sd = 0.10;
  double soc_sd = 0.002;
};

void usage(const char* program, std::ostream& out) {
  out << "Usage: " << program << " -c IF [-c IF...] [options]\n"
      << "\n"
      << "  -c, --can-interface NAME  send on this interface (repeatable: the accumulator and DAQ buses)\n"
      << "      --params FILE         vehicle parameters (default the " KSU_VEHICLE " build's)\n"
      << "      --current A           fixed pack current, + discharging (default 0)\n"
      << "      --current-from IF     the inverter's DC bus current on IF instead (Cascadia M166)\n"
      << "      --soc F               starting charge, 0-1 (default 0.9)\n"
      << "      --temp C              starting temperature (default 25)\n"
      << "      --sensors N           temperature sensors, spread over the cells (default one per cell)\n"
      << "      --seed N              for the cell spread (default 1)\n"
      << "      --capacity-sd F       cell capacity spread (default 0.0075; unverified)\n"
      << "      --resistance-sd F     cell resistance spread (default 0.035; unverified)\n"
      << "      --cooling-sd F        cell cooling spread (default 0.10; from another pack)\n"
      << "      --soc-sd F            starting charge spread (default 0.002)\n"
      << "      --no-spread           identical cells: the pack is exactly kmslap's lumped one\n"
      << "  -h, --help                show this help\n";
}

template <typename T>
bool parse(const char* text, T& out) {
  const std::string_view view(text);
  const auto [end, err] = std::from_chars(view.data(), view.data() + view.size(), out);
  return err == std::errc() && end == view.data() + view.size();
}

enum Long { Params = 1000, Current, CurrentFrom, Soc, Temp, Sensors, Seed, CapSd, ResSd, CoolSd, SocSd, NoSpread };

std::optional<Options> parse_options(int argc, char** argv, int& exit_code) {
  static const option options[] = {
    {"can-interface", required_argument, nullptr, 'c'},
    {"params", required_argument, nullptr, Params},
    {"current", required_argument, nullptr, Current},
    {"current-from", required_argument, nullptr, CurrentFrom},
    {"soc", required_argument, nullptr, Soc},
    {"temp", required_argument, nullptr, Temp},
    {"sensors", required_argument, nullptr, Sensors},
    {"seed", required_argument, nullptr, Seed},
    {"capacity-sd", required_argument, nullptr, CapSd},
    {"resistance-sd", required_argument, nullptr, ResSd},
    {"cooling-sd", required_argument, nullptr, CoolSd},
    {"soc-sd", required_argument, nullptr, SocSd},
    {"no-spread", no_argument, nullptr, NoSpread},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
  };
  const auto fail = [&](const std::string& message) {
    std::cerr << argv[0] << ": " << message << "\n";
    exit_code = 2;
    return std::nullopt;
  };

  Options o;
  int opt = 0;
  while ((opt = getopt_long(argc, argv, "c:h", options, nullptr)) != -1) {
    bool ok = true;
    switch (opt) {
      case 'c':
        o.interfaces.emplace_back(optarg);
        break;
      case Params:
        o.params = optarg;
        break;
      case Current:
        ok = parse(optarg, o.current_a);
        break;
      case CurrentFrom:
        o.current_from = optarg;
        break;
      case Soc:
        ok = parse(optarg, o.soc) && o.soc >= 0 && o.soc <= 1;
        break;
      case Temp:
        ok = parse(optarg, o.temp_c);
        break;
      case Sensors:
        ok = parse(optarg, o.sensors);
        break;
      case Seed:
        ok = parse(optarg, o.seed);
        break;
      case CapSd:
        ok = parse(optarg, o.capacity_sd) && o.capacity_sd >= 0;
        break;
      case ResSd:
        ok = parse(optarg, o.resistance_sd) && o.resistance_sd >= 0;
        break;
      case CoolSd:
        ok = parse(optarg, o.cooling_sd) && o.cooling_sd >= 0;
        break;
      case SocSd:
        ok = parse(optarg, o.soc_sd) && o.soc_sd >= 0;
        break;
      case NoSpread:
        o.capacity_sd = o.resistance_sd = o.cooling_sd = o.soc_sd = 0;
        break;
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
      return fail(std::string("bad value for ") + argv[optind - 1] + ": " + (optarg != nullptr ? optarg : ""));
    }
  }
  if (optind < argc) {
    return fail(std::string("unexpected argument '") + argv[optind] + "'");
  }
  if (o.interfaces.empty()) {
    return fail("say where to send: -c IF");
  }
  return o;
}

// One cell of the series string: kmslap's pack model divided by the series count, each cell
// with its own capacity, resistance and cooling. Identical cells add up to the lumped pack.
struct Cell {
  double soc = 0;
  double temp_c = 0;
  double capacity = 1;    // factors on the nominal cell
  double resistance = 1;
  double cooling = 1;
};

class Pack {
 public:
  Pack(PackParams p, const Options& o) : p_(std::move(p)) {
    std::mt19937 rng(o.seed);
    std::normal_distribution<double> n(0, 1);
    cells_.resize(static_cast<size_t>(p_.series));
    for (auto& c : cells_) {
      c.soc = std::clamp(o.soc + o.soc_sd * n(rng), 0.0, 1.0);
      c.temp_c = o.temp_c;
      c.capacity = std::max(0.5, 1 + o.capacity_sd * n(rng));
      c.resistance = std::max(0.5, 1 + o.resistance_sd * n(rng));
      c.cooling = std::max(0.3, 1 + o.cooling_sd * n(rng));
    }
  }

  const std::vector<Cell>& cells() const { return cells_; }
  const PackParams& params() const { return p_; }
  double current() const { return current_; }

  // A cell's open-circuit voltage: kmslap's pack OCV over the series count
  double ocv(const Cell& c) const { return pack_ocv(p_, c.soc) / p_.series; }
  double resistance(const Cell& c) const { return pack_resistance(p_, c.temp_c) / p_.series * c.resistance; }
  double voltage(const Cell& c) const { return ocv(c) - current_ * resistance(c); }

  void step(double current_a, double dt) {
    current_ = current_a;
    const double mass = p_.thermal_mass / p_.series;
    const double h_a = p_.h_a / p_.series;
    for (auto& c : cells_) {
      const double charge = current_a < 0 ? current_a * p_.coulombic_eff : current_a;
      const double heat = current_a * current_a * resistance(c) - h_a * c.cooling * (c.temp_c - p_.ambient_c);
      c.soc -= charge * dt / (p_.capacity_ah * c.capacity * 3600);
      c.temp_c += dt * heat / mass;
    }
  }

  double soc() const {
    return std::accumulate(cells_.begin(), cells_.end(), 0.0, [](double s, const Cell& c) { return s + c.soc; }) /
           static_cast<double>(cells_.size());
  }

  // The charge current the BMS allows: kmslap's limit at the pack's state (continuous; the
  // VCU's regen budgets the peak itself)
  double charge_limit() const {
    double v_oc = 0, r = 0;
    for (const auto& c : cells_) {
      v_oc += ocv(c);
      r += resistance(c);
    }
    const double floor = (v_oc - p_.series * p_.v_cell_max) / r;
    return std::clamp(-floor, 0.0, p_.charge_continuous_a * p_.parallel);
  }

 private:
  PackParams p_;
  std::vector<Cell> cells_;
  double current_ = 0;
};

class Bus {
 public:
  explicit Bus(const std::vector<std::string>& interfaces) {
    for (const auto& i : interfaces) {
      senders_.push_back(std::make_unique<SocketCanSender>(i));
    }
  }
  void send(uint32_t id, const uint8_t* data, uint8_t len) {
    for (auto& s : senders_) {
      s->send(id, id > 0x7FF, data, len);
    }
  }
  uint64_t failed() const {
    uint64_t n = 0;
    for (const auto& s : senders_) {
      n += s->failed();
    }
    return n;
  }

 private:
  std::vector<std::unique_ptr<SocketCanSender>> senders_;
};

// Encoders without clamping wrap; keep each value in its signal's range first
template <typename Raw>
Raw encode(Raw (*f)(double), double value, double lo, double hi) {
  return f(std::clamp(value, lo, hi));
}

void send_summary(Bus& bus, const Pack& pack, bool with_soc) {
  const auto& cells = pack.cells();
  double inst = 0, open = 0, low_v = 1e9, high_t = -1e9, low_t = 1e9, sum_t = 0;
  for (const auto& c : cells) {
    const double v = pack.voltage(c);
    inst += v;
    open += pack.ocv(c);
    low_v = std::min(low_v, v);
    high_t = std::max(high_t, c.temp_c);
    low_t = std::min(low_t, c.temp_c);
    sum_t += c.temp_c;
  }
  const double n = static_cast<double>(cells.size());

  uint8_t data[8];
  can_frames_msgid_0_x6_b1_t b1{};
  b1.pack_current = encode(can_frames_msgid_0_x6_b1_pack_current_encode, pack.current(), -3276.8, 3276.7);
  b1.pack_inst_voltage = encode(can_frames_msgid_0_x6_b1_pack_inst_voltage_encode, inst, 0, 6553.5);
  b1.pack_open_voltage = encode(can_frames_msgid_0_x6_b1_pack_open_voltage_encode, open, 0, 6553.5);
  b1.pack_summed_voltage = encode(can_frames_msgid_0_x6_b1_pack_summed_voltage_encode, inst, 0, 655.35);
  bus.send(CAN_FRAMES_MSGID_0_X6_B1_FRAME_ID, data,
           static_cast<uint8_t>(can_frames_msgid_0_x6_b1_pack(data, &b1, sizeof(data))));

  // The Orion's temperatures are whole degrees from 0
  can_frames_msgid_0_x6_b2_t b2{};
  b2.high_temperature = encode(can_frames_msgid_0_x6_b2_high_temperature_encode, std::round(high_t), 0, 255);
  b2.low_temperature = encode(can_frames_msgid_0_x6_b2_low_temperature_encode, std::round(low_t), 0, 255);
  b2.average_temperature = encode(can_frames_msgid_0_x6_b2_average_temperature_encode, std::round(sum_t / n), 0, 255);
  b2.low_cell_voltage = encode(can_frames_msgid_0_x6_b2_low_cell_voltage_encode, low_v, 0, 6.5535);
  b2.avg_cell_voltage = encode(can_frames_msgid_0_x6_b2_avg_cell_voltage_encode, inst / n, 0, 6.5535);
  bus.send(CAN_FRAMES_MSGID_0_X6_B2_FRAME_ID, data,
           static_cast<uint8_t>(can_frames_msgid_0_x6_b2_pack(data, &b2, sizeof(data))));

  if (with_soc) {
    can_frames_msgid_0_x6_b3_t b3{};
    b3.pack_soc = encode(can_frames_msgid_0_x6_b3_pack_soc_encode, 100 * pack.soc(), 0, 100);
    bus.send(CAN_FRAMES_MSGID_0_X6_B3_FRAME_ID, data,
             static_cast<uint8_t>(can_frames_msgid_0_x6_b3_pack(data, &b3, sizeof(data))));
  }
}

void send_charge_limit(Bus& bus, const Pack& pack) {
  uint8_t data[8];
  can_frames_msgid_0_x1806_e5_f4_t m{};
  m.pack_ccl = encode(can_frames_msgid_0_x1806_e5_f4_pack_ccl_encode, pack.charge_limit(), 0, 6553.5);
  m.maximum_pack_voltage = encode(can_frames_msgid_0_x1806_e5_f4_maximum_pack_voltage_encode,
                                  pack.params().series * pack.params().v_cell_max, 0, 6553.5);
  bus.send(CAN_FRAMES_MSGID_0_X1806_E5_F4_FRAME_ID, data,
           static_cast<uint8_t>(can_frames_msgid_0_x1806_e5_f4_pack(data, &m, sizeof(data))));
}

void send_cell_voltages(Bus& bus, const Pack& pack, int group) {
  const auto& cells = pack.cells();
  const auto volts = [&](int slot) {
    const size_t i = static_cast<size_t>(group * kVoltagesPerFrame + slot);
    // 0xFFFF raw: no cell
    return i < cells.size() ? encode(can_frames_bms_cell_voltages_bms_cell_voltage_a_encode, pack.voltage(cells[i]), 0,
                                     6.5534)
                            : uint16_t{0xFFFF};
  };
  can_frames_bms_cell_voltages_t m{};
  m.bms_cell_voltages_group = static_cast<uint8_t>(group);
  m.bms_cell_voltage_a = volts(0);
  m.bms_cell_voltage_b = volts(1);
  m.bms_cell_voltage_c = volts(2);
  uint8_t data[8];
  bus.send(CAN_FRAMES_BMS_CELL_VOLTAGES_FRAME_ID, data,
           static_cast<uint8_t>(can_frames_bms_cell_voltages_pack(data, &m, sizeof(data))));
}

void send_cell_temps(Bus& bus, const Pack& pack, unsigned sensors, int group) {
  const auto& cells = pack.cells();
  const auto temp = [&](int slot) {
    const unsigned s = static_cast<unsigned>(group * kTempsPerFrame + slot);
    if (s >= sensors) {
      return uint8_t{0xFF};  // no sensor
    }
    // Sensors spread evenly over the string
    const auto& c = cells[s * cells.size() / sensors];
    return encode(can_frames_bms_cell_temps_bms_cell_temp_a_encode, c.temp_c, -40, 87.0);
  };
  can_frames_bms_cell_temps_t m{};
  m.bms_cell_temps_group = static_cast<uint8_t>(group);
  m.bms_cell_temp_a = temp(0);
  m.bms_cell_temp_b = temp(1);
  m.bms_cell_temp_c = temp(2);
  m.bms_cell_temp_d = temp(3);
  m.bms_cell_temp_e = temp(4);
  m.bms_cell_temp_f = temp(5);
  m.bms_cell_temp_g = temp(6);
  uint8_t data[8];
  bus.send(CAN_FRAMES_BMS_CELL_TEMPS_FRAME_ID, data,
           static_cast<uint8_t>(can_frames_bms_cell_temps_pack(data, &m, sizeof(data))));
}

int64_t monotonic_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t{ts.tv_sec} * 1'000'000'000 + ts.tv_nsec;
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
  const auto params = VehicleParams::load(o.params, error);
  if (!params) {
    spdlog::critical("{}", error);
    return 1;
  }
  auto pack_params = PackParams::from(*params, error);
  if (!pack_params) {
    spdlog::critical("{}: {}", o.params, error);
    return 1;
  }
  Pack pack(std::move(*pack_params), o);
  const auto& p = pack.params();
  const unsigned sensors = o.sensors > 0 ? o.sensors : static_cast<unsigned>(p.series);
  const int voltage_groups = static_cast<int>((pack.cells().size() + kVoltagesPerFrame - 1) / kVoltagesPerFrame);
  const int temp_groups = static_cast<int>((sensors + kTempsPerFrame - 1) / kTempsPerFrame);
  if (voltage_groups > 256 || temp_groups > 256 ||
      !can_frames_bms_cell_voltages_bms_cell_voltages_group_is_in_range(static_cast<uint8_t>(voltage_groups - 1)) ||
      !can_frames_bms_cell_temps_bms_cell_temps_group_is_in_range(static_cast<uint8_t>(temp_groups - 1))) {
    spdlog::critical("{} cells and {} sensors don't fit the DBC's cell frames", pack.cells().size(), sensors);
    return 2;
  }
  spdlog::info("ksu_daq_bms_sim: {} ({}), {}s{}p, {} temperature sensors, SOC {:.3f}, {} C, on {}", params->vehicle(),
               params->generated_by(), p.series, p.parallel, sensors, pack.soc(), o.temp_c, fmt::join(o.interfaces, ", "));

  // The pack current: fixed, or the inverter's DC bus current as it reports it
  std::atomic<double> inverter_current{0};
  std::atomic<bool> heard_inverter{false};
  std::unique_ptr<SocketCanReader> reader;
  if (!o.current_from.empty()) {
    reader = std::make_unique<SocketCanReader>(o.current_from, [&](const CanFrame& f) {
      if (!f.extended && f.id == CAN_FRAMES_M166_CURRENT_INFO_FRAME_ID && f.len == 8) {
        can_frames_m166_current_info_t m{};
        if (can_frames_m166_current_info_unpack(&m, f.data.data(), f.len) == 0) {
          inverter_current.store(can_frames_m166_current_info_inv_dc_bus_current_decode(m.inv_dc_bus_current));
          heard_inverter.store(true);
        }
      }
    });
    reader->start();
    spdlog::info("pack current: the inverter's DC bus current on {}", o.current_from);
  } else {
    spdlog::info("pack current: {} A", o.current_a);
  }

  Bus bus(o.interfaces);
  int64_t next = monotonic_ns();
  uint64_t tick = 0;
  int voltage_group = 0, temp_group = 0;
  int sig = 0;
  while ((sig = ksu_daq::core::wait_for_shutdown_signal(std::chrono::milliseconds(0))) == 0) {
    next += kTickNs;
    const timespec wake{static_cast<time_t>(next / 1'000'000'000), static_cast<long>(next % 1'000'000'000)};
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr);

    pack.step(o.current_from.empty() ? o.current_a : inverter_current.load(), kTickNs / 1e9);
    send_summary(bus, pack, tick % 12 == 0);
    if (tick % 100 == 0) {
      send_charge_limit(bus, pack);
    }
    // Every cell frame once per kCellFramesTicks ticks, a few each tick
    const int frames = voltage_groups + temp_groups;
    const int start = static_cast<int>(tick % kCellFramesTicks) * frames / kCellFramesTicks;
    const int end = static_cast<int>(tick % kCellFramesTicks + 1) * frames / kCellFramesTicks;
    for (int i = start; i < end; ++i) {
      if (i < voltage_groups) {
        send_cell_voltages(bus, pack, voltage_group++ % voltage_groups);
      } else {
        send_cell_temps(bus, pack, sensors, temp_group++ % temp_groups);
      }
    }
    if (tick % 1250 == 0) {  // 10 s
      spdlog::info("{:.1f} A, SOC {:.4f}, {:.1f}-{:.1f} C{}{}", pack.current(), pack.soc(),
                   std::min_element(pack.cells().begin(), pack.cells().end(),
                                    [](const Cell& a, const Cell& b) { return a.temp_c < b.temp_c; })->temp_c,
                   std::max_element(pack.cells().begin(), pack.cells().end(),
                                    [](const Cell& a, const Cell& b) { return a.temp_c < b.temp_c; })->temp_c,
                   !o.current_from.empty() && !heard_inverter.load() ? "; no inverter current heard yet" : "",
                   bus.failed() > 0 ? fmt::format("; {} frames not sent", bus.failed()) : "");
    }
    ++tick;
  }

  spdlog::info("{}: stopping", strsignal(sig));
  if (reader) {
    reader->stop();
  }
  return 0;
}
