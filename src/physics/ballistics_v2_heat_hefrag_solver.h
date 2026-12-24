// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class OrdnanceModeV2 : std::uint8_t {
  HeatShapedCharge = 0,  // Birkhoff-PER copper liner collapse + Tate-Alekseevskii hypervelocity jet vs composite/ERA
  HeFragWarhead = 1,     // Gurney ejection + Mott casing fragmentation + 180 3D flying fragments & behind-armor penetration
  CompositeArmorV50 = 2, // Multi-layer RHA/SiC/B4C/UHMWPE/ERA ballistic limit V50 & dwell calibration
};

struct ArmorLayerV2 {
  std::string name;
  double thickness_mm = 50.0;
  double density_kg_m3 = 7850.0;
  double strength_mpa = 950.0;
  bool is_ceramic = false;
  bool is_era = false;
  bool is_air_gap = false;
  double era_disruption = 0.0;  // [0..0.75] jet/rod disruption efficiency
};

struct HeatJetSegment3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0;
  double radius_m = 0.003;
  double temperature_k = 950.0;
  bool eroded = false;
};

struct HeFragment3D {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double mass_g = 2.5;
  double temp_k = 1400.0;
  bool hit_target = false;
  bool perforated = false;
};

struct BallisticsV2Config {
  OrdnanceModeV2 mode = OrdnanceModeV2::HeatShapedCharge;
  double caliber_mm = 125.0;          // Shaped-charge / HE-FRAG warhead diameter [mm]
  double cone_half_angle_deg = 21.0;  // Copper liner half-angle alpha (18..35 deg)
  double standoff_calibers = 4.5;     // Standoff distance in charge diameters (CD)
  double charge_mass_kg = 3.2;        // High-explosive mass C (RDX/Comp-B) [kg]
  double casing_mass_kg = 11.5;       // Steel fragmentation casing mass M [kg]
  double obliquity_deg = 30.0;        // Armor plate obliquity [deg]
  bool enable_era_blocks = true;      // Reactive armor ERA flyer-plate disruption
  double target_distance_m = 4.0;     // Stand-off to target armor plate for HE-FRAG
};

struct BallisticsV2Summary {
  double sim_time_us = 0.0;
  double jet_tip_vel_m_s = 0.0;       // Birkhoff-PER shaped-charge tip velocity (~7500-9200 m/s)
  double jet_slug_vel_m_s = 0.0;
  double rha_penetration_mm = 0.0;    // Tate-Alekseevskii hydrodynamic + strength penetration [mm]
  double effective_los_mm = 0.0;      // Effective Line-of-Sight RHA-equivalent armor thickness [mm]
  double era_reduction_pct = 0.0;     // Jet disruption % by ERA flyer plates
  double gurney_vel_m_s = 0.0;        // Gurney fragment ejection velocity [m/s]
  double mott_mean_mass_g = 0.0;      // Mott characteristic fragment mass [g]
  int fragment_count = 0;
  int fragments_hit = 0;
  int fragments_perforated = 0;
  double v50_ballistic_limit_m_s = 0.0;
  bool armor_perforated = false;
};

[[nodiscard]] OrdnanceModeV2 parseOrdnanceModeV2(std::string_view name) noexcept;

/// Ballistics & Armor Lab 2.0:
///   - Birkhoff-PER 3D Shaped-Charge (HEAT) liner collapse & Tate-Alekseevskii jet penetration vs ERA/composite stacks
///   - Gurney + Mott 3D HE-FRAG casing fragmentation with 180+ flying 3D shards & behind-armor lethality
///   - Multi-layer Composite Armor V50 calibration (RHA + SiC/B4C + UHMWPE + ERA)
class BallisticsV2HeatHeFragSolver {
 public:
  explicit BallisticsV2HeatHeFragSolver(const BallisticsV2Config& cfg = {});

  void configure(const BallisticsV2Config& cfg);
  void reset();
  [[nodiscard]] BallisticsV2Summary step(double dt_us);

  [[nodiscard]] const BallisticsV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ArmorLayerV2>& layers() const noexcept { return layers_; }
  [[nodiscard]] const std::vector<HeatJetSegment3D>& jetSegments() const noexcept { return jet_; }
  [[nodiscard]] const std::vector<HeFragment3D>& fragments() const noexcept { return frags_; }
  [[nodiscard]] const BallisticsV2Summary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] double timeUs() const noexcept { return time_us_; }

 private:
  void buildArmorStack();
  void evaluateAnalyticalModels();

  BallisticsV2Config cfg_;
  double time_us_ = 0.0;
  std::vector<ArmorLayerV2> layers_;
  std::vector<HeatJetSegment3D> jet_;
  std::vector<HeFragment3D> frags_;
  BallisticsV2Summary summary_{};
};

}  // namespace ms
