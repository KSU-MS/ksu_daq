#pragma once

// A track as kmslap export-plant writes it (tracks/<name>.json): the centerline, the cones
// with their side, and where the local frame (x east, y north, m) sits on the earth.

#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::sim {

struct Cone {
  double x = 0, y = 0;
  std::string side;  // left, right (meaningless for the start chute)
  std::string role;  // course, start chute
};

struct Track {
  std::string name;
  std::vector<double> x, y, heading;  // the centerline
  std::vector<Cone> cones;
  double cone_radius = 0.15;
  double origin_lon = 0, origin_lat = 0;

  static std::optional<Track> load(const std::string& path, std::string& error);

  // The course cones (not the start chute) a car at (x, y, heading psi) touches: its footprint
  // a rectangle half_length by half_width about that point
  std::vector<size_t> cones_touching(double x, double y, double psi, double half_length, double half_width) const;

  // The local frame's equirectangular projection, as kmslap made it
  void to_lat_lon(double x_m, double y_m, double& lat, double& lon) const;
};

}  // namespace ksu_daq::sim
