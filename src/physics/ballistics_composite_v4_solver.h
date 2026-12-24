// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ArmorLayerMat : std::uint8_t {
  RhaSteel = 0,
  HhaSteel = 1,
  CeramicSiC_JH2 = 2,    // Johnson-Holmquist JH-2 SiC / Al2O3 / B4C ceramic dwell & comminution
  NeraRubberSteel = 3,   // Non-Explosive Reactive Armor (bulging steel-elastomer-steel sandwich)
  EraHeavy = 4,          // Explosive Reactive Armor (defeats single HEAT, stripped by Tandem precursor!)
  KevlarUhmwpe = 5,      // Woven Aramid / Dyneema UHMWPE spall liner & NIJ body armor
  Ti6Al4V = 6,
  ConcreteUhpc = 7,
};

enum class AmmoClassV4 : std::uint8_t {
  ApfsdsDuSelfSharp = 0, // Depleted Uranium adiabatic-shear self-sharpening APFSDS rod
  ApfsdsWhaRod = 1,      // Tungsten Heavy Alloy mushrooming APFSDS rod
  TandemHeatAtgm = 2,    // Precursor strips ERA -> main copper shaped-charge jet penetrates composite!
  HeFragMott3D = 3,      // 3D Mott casing fragmentation with aerodynamic drag & ricochet
  ThermobaricBlast = 4,  // Extended-duration fuel-air shock impulse
  NijRifleBodyArmor = 5, // 7.62x51 M80 / .30-06 M2 AP vs NIJ Level III/IV Ceramic+UHMWPE Vest + Thoracic BFS!
};

struct CompositeLayerSpec {
  ArmorLayerMat mat = ArmorLayerMat::RhaSteel;
  double thickness_mm = 40.0;
  double damage_01 = 0.0;
  double bulge_mm = 0.0;
};

struct BallisticsV4Frag3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 700.0;
  bool ricocheted = false;
};

struct BallisticsV4Config {
  AmmoClassV4 ammo = AmmoClassV4::TandemHeatAtgm;
  double impact_vel_m_s = 1650.0;
  double obliquity_deg = 45.0;
  int armor_pack_preset = 0;  // 0=Modern MBT (ERA+SiC+NERA+RHA+Kevlar), 1=NIJ Level IV Vest (B4C+UHMWPE+Thorax)
};

struct BallisticsV4Summary {
  double sim_time_ms = 0.0;
  double total_rha_equiv_mm = 0.0;
  double penetration_rha_mm = 0.0;
  double residual_vel_m_s = 0.0;
  double ceramic_dwell_us = 0.0;       // JH-2 ceramic interface defeat dwell time [us]
  double nera_jet_disrupt_pct = 0.0;   // NERA bulging lateral shear disruption [%]
  bool era_stripped_by_precursor = false;
  bool perforated = false;
  // NIJ / GOST Body Armor & Behind-Armor Blunt Trauma (BABT) linked to BodySim biomechanics
  double backface_bfs_mm = 0.0;        // NIJ 0101.06 clay limit = 44.0 mm!
  double thoracic_viscous_vc = 0.0;    // Blunt thoracic trauma Viscous Criterion VC [m/s] (critical > 1.0 m/s)
  std::string nij_rating_status;
  int active_fragments = 0;
};

[[nodiscard]] AmmoClassV4 parseAmmoClassV4(std::string_view name) noexcept;

/// Composite Ballistics & Armor Lab 4.0:
/// Arbitrary multi-layer armor stack (RHA/HHA/JH-2 Ceramic/NERA/ERA/UHMWPE/Ti/UHPC) vs
/// DU Self-Sharpening APFSDS, Tandem HEAT ATGM, 3D Mott HE-FRAG, Thermobaric Blast &
/// NIJ Level I-IV / GOST Br1-Br5 Body Armor with Back-Face Signature (BFS) thoracic trauma.
class BallisticsCompositeV4Solver {
 public:
  explicit BallisticsCompositeV4Solver(const BallisticsV4Config& cfg = {});

  void configure(const BallisticsV4Config& cfg);
  void setCustomStack(std::vector<CompositeLayerSpec> stack);
  void reset();
  [[nodiscard]] BallisticsV4Summary step(double dt_ms);

  [[nodiscard]] const BallisticsV4Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CompositeLayerSpec>& layers() const noexcept { return layers_; }
  [[nodiscard]] const std::vector<BallisticsV4Frag3D>& fragments() const noexcept { return frags_; }
  [[nodiscard]] const BallisticsV4Summary& lastSummary() const noexcept { return summary_; }

 private:
  void evaluate();

  BallisticsV4Config cfg_;
  double time_ms_ = 0.0;
  std::vector<CompositeLayerSpec> layers_;
  std::vector<BallisticsV4Frag3D> frags_;
  BallisticsV4Summary summary_{};
};

}  // namespace ms
