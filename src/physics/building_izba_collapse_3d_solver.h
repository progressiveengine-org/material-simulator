// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 2: Interactive 3D Building, Timber Log Cabin (Izba),
// Cantilever Balcony Slab & Eurocode 7 Pile Foundation Progressive Collapse Solver
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class BuildingSystemType : std::uint8_t {
  TimberIzbaLogCabin = 0,     // Interlocking pine/oak logs + orthotropic timber roof + snow load
  BrickMasonryHouse = 1,      // Multi-story brick wall + mortar bonds + slab
  RcBalconyAndSlabs = 2,      // Reinforced concrete slab + customizable cantilever balcony
  HighRiseDemolition = 3,     // 5-story RC frame progressive pancake collapse on column removal
};

enum class SoilProfileType : std::uint8_t {
  DenseSand = 0,
  SoftClay = 1,
  PeatBog = 2,
  Bedrock = 3,
};

struct StructureBlock3D {
  int id = 0;
  int kind = 0;  // 0=pile, 1=column/wall/log, 2=slab/balcony, 3=roof/beam
  int floor_idx = 0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double rx = 0.0;
  double ry = 0.0;
  double rz = 0.0;
  double sx = 0.4;
  double sy = 0.25;
  double sz = 0.4;
  double load_kn = 0.0;
  double safety_factor = 3.0;
  double damage_01 = 0.0;
  bool removed_by_user = false;
  bool collapsed = false;
};

struct BuildingIzbaConfig {
  BuildingSystemType system = BuildingSystemType::TimberIzbaLogCabin;
  SoilProfileType soil = SoilProfileType::SoftClay;
  int stories = 3;
  int pile_count = 6;
  double pile_length_m = 6.0;
  double balcony_slab_mm = 180.0;  // Customizable balcony / floor slab thickness [80..350 mm]
  double snow_live_kpa = 3.5;
  double seismic_pga_g = 0.0;
};

struct BuildingIzbaSummary {
  double sim_time_s = 0.0;
  int total_blocks = 0;
  int intact_blocks = 0;
  int collapsed_blocks = 0;
  double total_weight_kn = 0.0;
  double pile_capacity_kn = 0.0;
  double pile_settlement_mm = 0.0;
  double min_safety_factor = 3.0;
  double balcony_hogging_knm = 0.0;
  double punching_util_01 = 0.0;
  double rebar_pullout_kn = 0.0;
  double modal_freq_hz = 110.0;
  double fracture_impulse = 0.0;
  bool progressive_collapse = false;
  std::string status = "STRUCTURALLY STABLE";
};

class BuildingIzbaCollapse3DSolver {
 public:
  explicit BuildingIzbaCollapse3DSolver(const BuildingIzbaConfig& cfg = {});

  void configure(const BuildingIzbaConfig& cfg);
  /// Updates live loads/seismic PGA/slab thickness WITHOUT resetting existing collapse state!
  void updateLiveLoading(double snow_live_kpa, double seismic_pga_g, double balcony_slab_mm);
  void reset();

  /// Removes/detonates a specific support column, pile, or log to trigger progressive collapse.
  bool demolishElement(int block_id);
  void triggerColumnDemolition();

  BuildingIzbaSummary step(double dt_s);

  [[nodiscard]] const BuildingIzbaConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const BuildingIzbaSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<StructureBlock3D>& blocks() const noexcept { return blocks_; }
  [[nodiscard]] std::string statusJson() const;

  /// Eurocode 7 / SP 24 analytical single-pile ultimate bearing capacity [kN] (shaft + base).
  [[nodiscard]] static double analyticalEurocode7PileCapacityKn(
      SoilProfileType soil, double diameter_m, double length_m) noexcept;

  /// Eurocode 2 / Hankinson orthotropic timber strength [MPa] at grain angle theta_deg.
  [[nodiscard]] static double analyticalHankinsonTimberMpa(
      double f0_mpa, double f90_mpa, double theta_deg) noexcept;

 private:
  void buildStructure();

  BuildingIzbaConfig cfg_{};
  BuildingIzbaSummary summary_{};
  std::vector<StructureBlock3D> blocks_;
  double time_s_ = 0.0;
  bool demolition_triggered_ = false;
};

[[nodiscard]] BuildingSystemType parseBuildingSystemType(std::string_view name) noexcept;
[[nodiscard]] SoilProfileType parseSoilProfileType(std::string_view name) noexcept;

}  // namespace ms
