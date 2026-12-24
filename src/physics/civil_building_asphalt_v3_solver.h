// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class CivilAsphaltV3Preset : std::uint8_t {
  TimberCabinAutoSize = 0,   // Eurocode 5 Scots Pine C24 log cabin: auto-sizes log diameter & roof rafters
  BalconyRebarAutoSize = 1,  // Eurocode 2 RC cantilever balcony: auto-sizes slab thickness & B500B rebar spacing
  CableStayedBridge = 2,     // 3D cable-stayed bridge pylons + stay cables + deck progressive collapse
  AsphaltAlligatorV2 = 3,    // Heavy multi-axle truck / tracked tank on hot/frozen asphalt: Miner alligator cracks + rut
};

struct CivilNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.2, sy = 0.2, sz = 0.2;
  double stress_mpa = 0.0;
  double safety_factor = 3.0;
  double crack_damage = 0.0;
  int role = 0;  // 0=structural member/road, 1=cable/rebar, 2=heavy axle/tank load
  bool failed = false;
};

struct CivilAsphaltV3Config {
  CivilAsphaltV3Preset preset = CivilAsphaltV3Preset::BalconyRebarAutoSize;
  double span_or_axle_val = 2.2;  // Span [m] OR axle load [kN*10]
  double live_load_or_temp = 5.0; // Live/snow load [kPa] OR asphalt pavement temp [C]
  double target_sf = 2.0;         // Target Eurocode safety factor for auto-sizing
};

struct CivilAsphaltV3Summary {
  double sim_time_s = 0.0;
  double optimal_dim_mm = 0.0;      // Auto-sized slab thickness / log diameter / cable diameter [mm]
  double optimal_spacing_mm = 0.0;  // Auto-sized rebar / rafter / pile spacing [mm]
  double achieved_sf = 2.0;
  double max_deflection_mm = 0.0;
  double alligator_crack_pct = 0.0; // Asphalt fatigue alligator-crack area [%]
  double rut_depth_mm = 0.0;        // Permanent rutting depth [mm]
  double estimated_mass_kg = 0.0;
  int failed_members = 0;
  bool code_compliant = true;       // Eurocode 2/3/5/7 compliance flag
  std::string design_recommendation;
};

[[nodiscard]] CivilAsphaltV3Preset parseCivilAsphaltV3Preset(std::string_view name) noexcept;

/// Civil & Building Engineering Calculator (Eurocode 2/3/5/7) + Heavy-Axle Asphalt Fatigue 2.0.
class CivilBuildingAsphaltV3Solver {
 public:
  explicit CivilBuildingAsphaltV3Solver(const CivilAsphaltV3Config& cfg = {});

  void configure(const CivilAsphaltV3Config& cfg);
  void reset();
  [[nodiscard]] CivilAsphaltV3Summary step(double dt_s);

  [[nodiscard]] const CivilAsphaltV3Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CivilNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const CivilAsphaltV3Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  CivilAsphaltV3Config cfg_;
  double time_s_ = 0.0;
  std::vector<CivilNode3D> nodes_;
  CivilAsphaltV3Summary summary_{};
};

}  // namespace ms
