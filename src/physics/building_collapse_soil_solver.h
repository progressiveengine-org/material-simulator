// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class BuildingCollapsePreset : std::uint8_t {
  SkyscraperPancake = 0,   // 6-story RC frame + column knockout -> progressive pancake collapse + dust
  BrickHouseSeismic = 1,   // Unreinforced brick masonry house + seismic ground acceleration -> shear collapse
  TimberCabinSnowSoil = 2, // Log house on Cam-Clay soil piles under extreme snow + pile settlement
  BridgeLiquefaction = 3,  // Multi-span concrete bridge on loose saturated sand -> seismic liquefaction drop!
};

struct StructuralMember3D {
  int id = 0;
  int story = 0;
  int kind = 0;  // 0=column/wall, 1=slab/beam, 2=pile/foundation, 3=dust/debris
  double x = 0.0, y = 0.0, z = 0.0;
  double vy = 0.0;
  double sx = 0.08, sy = 0.08, sz = 0.08;
  double axial_mpa = 0.0;
  double safety_factor = 3.0;
  double damage = 0.0;
  bool collapsed = false;
  bool knocked_out = false;
};

struct BuildingCollapseConfig {
  BuildingCollapsePreset preset = BuildingCollapsePreset::SkyscraperPancake;
  double seismic_pga_g = 0.42;     // Peak ground acceleration [0.0..1.5 g]
  double overload_factor = 1.35;   // Live/snow load multiplier [0.5..3.5]
  double soil_saturation = 0.85;   // Soil groundwater saturation for liquefaction [0..1]
  int knockout_col_idx = 0;        // Column index removed (-1 = none, 0+ = removed!)
};

struct BuildingCollapseSummary {
  double sim_time_s = 0.0;
  int total_members = 0;
  int failed_members = 0;
  int collapsed_stories = 0;
  double min_safety_factor = 3.0;
  double pile_settlement_mm = 0.0;    // Cam-Clay / Mohr-Coulomb foundation settlement [mm]
  double liquefaction_ru = 0.0;       // Pore-pressure ratio r_u (r_u >= 0.90 => soil liquefaction!)
  double debris_impact_kj = 0.0;
  bool progressive_collapse = false;
  bool soil_liquefied = false;
};

[[nodiscard]] BuildingCollapsePreset parseBuildingCollapsePreset(std::string_view name) noexcept;

/// Architectural Design & Progressive Building Collapse Solver:
/// Per-member axial/shear/bending SF, interactive column knockout, Cam-Clay & Mohr-Coulomb
/// pile foundation settlement, Seed-Idriss seismic liquefaction, and floor-by-floor pancake collapse.
class BuildingCollapseSoilSolver {
 public:
  explicit BuildingCollapseSoilSolver(const BuildingCollapseConfig& cfg = {});

  void configure(const BuildingCollapseConfig& cfg);
  void knockoutMember(int member_id);
  void reset();
  [[nodiscard]] BuildingCollapseSummary step(double dt_s);

  [[nodiscard]] const BuildingCollapseConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<StructuralMember3D>& members() const noexcept { return mems_; }
  [[nodiscard]] const BuildingCollapseSummary& lastSummary() const noexcept { return summary_; }

 private:
  BuildingCollapseConfig cfg_;
  double time_s_ = 0.0;
  std::vector<StructuralMember3D> mems_;
  BuildingCollapseSummary summary_{};
};

}  // namespace ms
