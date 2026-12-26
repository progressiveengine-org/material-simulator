// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 102 (Tab #58): 3D Ballistic Armor Regime & Edge-Case Tester --
// Exact Terminal-Ballistics Classification & Coupled 3D Simulation of 6 Regimes:
//   1. RICOCHET          (oblique scoop gouging, tip bending & upward deflection)
//   2. BULGE / DENT      (front crater lip + global thin-plate dishing & rear bulge)
//   3. BULGE + SPALL     (deep bulge + rear Hopkinson tensile stress-wave spall scabs)
//   4. SHATTER GAP       (brittle APCR/APCBC projectile shatter on high-hardness AR500!)
//   5. OVERMATCH TEAR    (large caliber D/T >= 3 rips open jagged "can-opener" slot at steep angles!)
//   6. DIRECT PENETRATION(clean through-bore, giant plug, rear exit petals & witness stack)
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ArmorImpactRegime : std::uint8_t {
  Ricochet = 0,           // Oblique deflection: front molten gouge scar, no perforation
  BulgeDent = 1,          // Plastic indentation, thin-plate global dishing & rear bulge
  BulgeWithSpall = 2,     // Deep bulge + rear Hopkinson tensile stress-wave spall scabbing
  ShatterGap = 3,         // Projectile shatters against high-hardness AR500 in mid-high velocity window!
  OvermatchTear = 4,      // Heavy caliber D/T >= 3 folds thin sheet & rips open oblique "can-opener" slot!
  DirectPenetration = 5,  // Full perforation: through-bore, rear exit petals, plug & residual core
};

enum class BallisticProjectileKind : std::uint8_t {
  ApfsdsTungsten = 0,  // 26 mm x 468 mm WHA long-rod dart (17,600 kg/m^3, L/D = 18)
  ApcbcSteel = 1,      // 75 mm hardened steel APCBC full-caliber shell (7,850 kg/m^3, L/D = 3.6)
  ApcrSubcaliber = 2,  // 40 mm tungsten-carbide core APCR (14,800 kg/m^3, L/D = 5.2, shatter-gap prone!)
  AutoCannon30mm = 3,  // 30 mm APDS-T autocannon dart (16,800 kg/m^3, L/D = 8.5)
  Heavy152mmAphe = 4,  // 152 mm heavy naval/howitzer shell (~43 kg, L/D = 3.2 -- extreme overmatch!)
};

enum class ArmorAlloyKind : std::uint8_t {
  Rha300Hb = 0,       // MIL-DTL-12560 Rolled Homogeneous Armor (300 HB, sigma_y = 950 MPa, ductile)
  Ar500HighHard = 1,  // High-Hardness AR500 Armor (500 HB, sigma_y = 1420 MPa, spall & shatter-gap prone!)
  Ti6Al4V = 2,        // Aerospace/Armor Titanium Ti-6Al-4V (4,430 kg/m^3, sigma_y = 1020 MPa)
  Al7075T6 = 3,       // Light Armored Vehicle Aluminum 7075-T6 (2,810 kg/m^3, sigma_y = 505 MPa)
};

struct ArmorRegimeConfig {
  BallisticProjectileKind projectile = BallisticProjectileKind::ApcbcSteel;
  ArmorAlloyKind armor = ArmorAlloyKind::Rha300Hb;
  double impact_speed_ms = 920.0;    // Impact velocity v0 [180 .. 2000 m/s]
  double obliquity_deg = 42.0;       // Impact obliquity from plate normal [0 .. 86 deg]
  double thickness_mm = 100.0;       // Normal armor plate thickness T [4 .. 220 mm]
  double proj_diameter_mm = 75.0;    // Projectile diameter D [20 .. 155 mm]
  bool cutaway_section = false;      // Live half-plate metallurgical cross-section cutaway (z <= 0)!
};

struct RegimePointEval {
  ArmorImpactRegime regime = ArmorImpactRegime::BulgeDent;
  double v50_ballistic_limit_ms = 0.0;
  double v_bulge_threshold_ms = 0.0;
  double v_spall_threshold_ms = 0.0;
  double ricochet_crit_deg = 70.0;
  double overmatch_dt_ratio = 0.75;   // Caliber-to-thickness ratio D / T (> 3.0 = classic overmatch!)
  double effective_los_mm = 100.0;
  double max_penetration_mm = 0.0;
  double depth_ratio = 0.0;
  double residual_speed_ms = 0.0;
  double rear_bulge_mm = 0.0;
  double global_dish_mm = 0.0;        // Thin-plate global membrane bending deflection!
  double gouge_length_mm = 0.0;
  double ricochet_exit_deg = 0.0;
  double kinetic_energy_mj = 0.0;
  bool proj_shattered = false;
};

struct RegimeSweepCell {
  double speed_ms = 0.0;
  double obliquity_deg = 0.0;
  ArmorImpactRegime regime = ArmorImpactRegime::BulgeDent;
};

struct RegimeSweepResult {
  static constexpr int kNv = 24;
  static constexpr int kNa = 18;
  double v_min_ms = 180.0, v_max_ms = 2000.0;
  double a_min_deg = 0.0, a_max_deg = 86.0;
  std::vector<RegimeSweepCell> cells;  // kNv * kNa row-major [ia * kNv + iv]
  int count_ricochet = 0;
  int count_bulge = 0;
  int count_spall = 0;
  int count_shatter = 0;
  int count_overmatch = 0;
  int count_penetration = 0;
};

struct BallisticDebris3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double scale = 0.04;
  double age_s = 0.0;
  double max_age_s = 1.6;
  int kind = 0;  // 0=hot_steel_spark, 1=armor_or_shattered_proj_chunk, 2=smoke_plume, 3=molten_jet_droplet
  std::uint32_t color_hex = 0xf97316u;
  bool active = false;
};

struct ArmorPlateMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

/// Exact shared ballistic ray-vs-sloped-plate intersection geometry (single source of truth for
/// projectile impact, 3D deformed mesh entry/exit/tunnel/petals, ricochet gouge & laser beams!).
struct ArmorBallisticGeometry {
  double t_vis = 0.10;
  double half_t = 0.05;
  double y_entry_local = 0.0;        // Plate-local Y where incoming world ray hits front face (-half_t)
  double y_exit_local = 0.0;         // Plate-local Y where through-ray exits rear face (+half_t)
  double x_entry_world = -0.05;      // World X where incoming horizontal ray meets front face
  double y_entry_world = 1.65;       // World Y of entry impact point (= kPlateCenterY)
  double x_exit_world = +0.05;       // World X where through-ray leaves rear face
  double y_exit_world = 1.65;        // World Y of exit point (= kPlateCenterY)
  double ric_gouge_len = 0.32;       // Plate-local sliding gouge length along +Y on front face
  double x_ric_liftoff_world = 0.0;  // World X where ricocheting shell lifts off end of gouge prow
  double y_ric_liftoff_world = 1.65; // World Y where ricocheting shell lifts off end of gouge prow
  double ric_exit_rad = 0.35;        // World deflection angle above +X (strictly above plate slope!)
};

struct ArmorRegimeSummary {
  double sim_time_s = 0.0;
  ArmorImpactRegime predicted_regime = ArmorImpactRegime::BulgeDent;
  double impact_speed_ms = 920.0;
  double current_speed_ms = 920.0;
  double obliquity_deg = 42.0;
  double thickness_mm = 100.0;
  double proj_diameter_mm = 75.0;
  double overmatch_dt_ratio = 0.75;
  double effective_los_mm = 134.5;
  double v50_ms = 960.0;
  double ricochet_crit_deg = 66.0;
  double v_spall_ms = 760.0;
  double max_penetration_mm = 0.0;
  double rear_bulge_mm = 0.0;
  double global_dish_mm = 0.0;
  double residual_speed_ms = 0.0;
  double kinetic_energy_mj = 0.0;
  double progress_01 = 0.0;

  double proj_x = -3.4, proj_y = 1.65, proj_z = 0.0;
  double proj_vx = 0.0, proj_vy = 0.0, proj_vz = 0.0;
  double proj_pitch_rad = 0.0;
  double proj_yaw_rad = 0.0;
  double proj_len_m = 0.45;
  double proj_rad_m = 0.038;
  bool proj_visible = true;
  bool proj_shattered = false;

  bool plug_active = false;
  double plug_x = 0.0, plug_y = 1.65, plug_z = 0.0;
  double plug_rx = 0.0, plug_ry = 0.0, plug_rz = 0.0;

  int witness_plates_pierced = 0;
  double flash_intensity = 0.0;
  int active_particles = 0;
  bool impacted = false;
  bool launched = false;
  std::string regime_code = "BULGE_DENT";
  std::string outcome = "BALLISTIC TESTER ARMED";
};

[[nodiscard]] BallisticProjectileKind parseBallisticProjectileKind(std::string_view name) noexcept;
[[nodiscard]] ArmorAlloyKind parseArmorAlloyKind(std::string_view name) noexcept;
[[nodiscard]] const char* armorImpactRegimeCode(ArmorImpactRegime r) noexcept;

class ArmorRegimeTester3DSolver {
 public:
  static constexpr double kPlateCenterX = 0.0;
  static constexpr double kPlateCenterY = 1.65;
  static constexpr double kPlateWidthM = 1.60;
  static constexpr double kPlateHeightM = 1.60;
  static constexpr int kNTheta = 48;  // High-res circumferential polar sectors (7.5 deg)
  static constexpr int kNRad = 22;    // Cubic-clustered radial rings (4-6 mm around crater/bore!)

  explicit ArmorRegimeTester3DSolver(const ArmorRegimeConfig& cfg = {});

  void configure(const ArmorRegimeConfig& cfg);
  void setCutawaySection(bool enabled) noexcept { cfg_.cutaway_section = enabled; }
  void reset();
  void fire();
  [[nodiscard]] ArmorRegimeSummary step(double dt_s);

  [[nodiscard]] static RegimePointEval evaluatePoint(const ArmorRegimeConfig& cfg) noexcept;
  [[nodiscard]] ArmorBallisticGeometry ballisticGeometry() const noexcept;
  [[nodiscard]] RegimeSweepResult computeRegimeSweep() const;
  [[nodiscard]] ArmorPlateMeshData buildDeformedArmorPlateMesh() const;

  [[nodiscard]] const ArmorRegimeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const RegimePointEval& evaluation() const noexcept { return eval_; }
  [[nodiscard]] const ArmorRegimeSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<BallisticDebris3D>& particles() const noexcept { return particles_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string sweepJson() const;

 private:
  void spawnImpactBurst(bool rear_side, int n_sparks, int n_chunks, int n_smoke);
  double nextRand() noexcept;

  ArmorRegimeConfig cfg_{};
  RegimePointEval eval_{};
  ArmorRegimeSummary summary_{};
  std::vector<BallisticDebris3D> particles_;

  double time_s_ = 0.0;
  double impact_time_s_ = -1.0;
  double plug_vx_ = 0.0, plug_vy_ = 0.0, plug_vz_ = 0.0;
  double plug_wx_ = 0.0, plug_wy_ = 0.0, plug_wz_ = 0.0;
  double vis_speed_scale_ = 0.0085;
  std::uint32_t rng_ = 0xA8908E57u;
};

}  // namespace ms
