// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

struct PavementCell3D {
  int layer = 0;  // 0=HMA Asphalt, 1=Crushed Base, 2=Geogrid, 3=Freeze-Thaw Subgrade, 4=Heavy Vehicle Bogie
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.10, sy = 0.03, sz = 0.10;
  double rut_mm = 0.0;
  double crack_damage = 0.0;
  double temp_c = 20.0;
};

struct RoadPavementV3Config {
  int vehicle_kind = 0;         // 0=80-ton Multi-Axle Haul Trailer, 1=65-ton Tracked MBT Tank
  double axle_load_kn = 135.0;  // Per-axle load [40..280 kN]
  double surface_temp_c = 45.0; // -25 C (frost heave!) to +62 C (rutting!)
  double subgrade_moisture = 0.55;  // 0..1 groundwater saturation
  bool geogrid_reinforced = true;
};

struct RoadPavementV3Summary {
  double sim_time_s = 0.0;
  double hma_modulus_mpa = 4200.0;
  double subgrade_modulus_mpa = 85.0;
  double frost_heave_mm = 0.0;      // Ice-lens frost heave below 0 C [mm]!
  double rut_depth_mm = 0.0;
  double edge_dropoff_mm = 0.0;
  double alligator_crack_pct = 0.0;
  double pothole_risk_pct = 0.0;
  double remaining_life_esals = 1.0e6;
  bool pavement_failed = false;
};

/// Multi-Layer Highway & Heavy-Haul Pavement 3.0 Solver:
/// Models HMA Asphalt + Crushed Aggregate Base + Geogrid + Moisture/Freeze-Thaw Subgrade
/// under moving multi-axle trailers or 65-ton tracked tanks with frost heave, edge drop-off & potholes.
class RoadPavementV3Solver {
 public:
  explicit RoadPavementV3Solver(const RoadPavementV3Config& cfg = {});

  void configure(const RoadPavementV3Config& cfg);
  void reset();
  [[nodiscard]] RoadPavementV3Summary step(double dt_s);

  [[nodiscard]] const RoadPavementV3Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<PavementCell3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] const RoadPavementV3Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  RoadPavementV3Config cfg_;
  double time_s_ = 0.0;
  std::vector<PavementCell3D> cells_;
  RoadPavementV3Summary summary_{};
};

}  // namespace ms
