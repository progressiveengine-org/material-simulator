// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 102 (Tab #58): 3D Ballistic Armor Regime Tester --
// Exact Terminal-Ballistics Classification & Coupled 3D Simulation of:
//   1. RICOCHET (oblique scoop gouging, tip bending & upward deflection)
//   2. BULGE / DENT / EMBED (front crater lip + rear plastic dome bulging & Hopkinson spall)
//   3. PLUG SHEAR (ballistic-limit v50 adiabatic shear band plug tear)
//   4. DIRECT PENETRATION (clean through-bore, rear exit petals, residual velocity & witness stack)
//
// Physics kernels: Lanz-Odermatt (APFSDS long rods), Recht-Ipson / De Marre (APCBC steel),
// Rosenberg-Dekel oblique ricochet criterion, Tate-Alekseevskii hydrodynamic erosion,
// and real-time 24x18 (432-point) velocity-obliquity regime phase map sweep!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class ArmorImpactRegime : std::uint8_t {
  Ricochet = 0,           // Oblique deflection: front molten gouge scar, no perforation
  BulgeDent = 1,          // Plastic indentation & rear-face dome bulging without perforation
  BulgeWithSpall = 2,     // Deep bulge + rear Hopkinson tensile stress-wave spall scabbing
  DirectPenetration = 3,  // Full perforation: through-bore, rear exit petals, plug & residual core
};

enum class BallisticProjectileKind : std::uint8_t {
  ApfsdsTungsten = 0,  // 26 mm x 520 mm WHA long-rod dart (17,600 kg/m^3, L/D = 20)
  ApcbcSteel = 1,      // 88 mm / 75 mm hardened steel APCBC full-caliber shell (7,850 kg/m^3, L/D = 3.6)
  ApcrSubcaliber = 2,  // 40 mm tungsten-carbide core APCR (14,800 kg/m^3, L/D = 5.5)
  AutoCannon30mm = 3,  // 30 mm APDS-T autocannon dart (16,800 kg/m^3, L/D = 9.0)
};

enum class ArmorAlloyKind : std::uint8_t {
  Rha300Hb = 0,      // MIL-DTL-12560 Rolled Homogeneous Armor (300 HB, sigma_y = 950 MPa, ductile)
  Ar500HighHard = 1, // High-Hardness AR500 Steel (500 HB, sigma_y = 1420 MPa, spall-prone)
  Ti6Al4V = 2,       // Aerospace/Armor Titanium Ti-6Al-4V (4,430 kg/m^3, sigma_y = 1020 MPa)
  Al7075T6 = 3,      // Light Armored Vehicle Aluminum 7075-T6 (2,810 kg/m^3, sigma_y = 505 MPa)
};

struct ArmorRegimeConfig {
  BallisticProjectileKind projectile = BallisticProjectileKind::ApcbcSteel;
  ArmorAlloyKind armor = ArmorAlloyKind::Rha300Hb;
  double impact_speed_ms = 920.0;    // Impact velocity v0 [200 .. 2000 m/s]
  double obliquity_deg = 42.0;       // Impact obliquity from plate normal [0 .. 82 deg] (0 = perpendicular)
  double thickness_mm = 100.0;       // Normal armor plate thickness T [15 .. 220 mm]
  double proj_diameter_mm = 75.0;    // Projectile diameter D [20 .. 125 mm]
};

struct RegimePointEval {
  ArmorImpactRegime regime = ArmorImpactRegime::BulgeDent;
  double v50_ballistic_limit_ms = 0.0;
  double v_bulge_threshold_ms = 0.0;
  double v_spall_threshold_ms = 0.0;
  double ricochet_crit_deg = 70.0;
  double effective_los_mm = 100.0;
  double max_penetration_mm = 0.0;
  double depth_ratio = 0.0;           // penetration / effective_los
  double residual_speed_ms = 0.0;
  double rear_bulge_mm = 0.0;
  double gouge_length_mm = 0.0;
  double ricochet_exit_deg = 0.0;
  double kinetic_energy_mj = 0.0;
};

struct RegimeSweepCell {
  double speed_ms = 0.0;
  double obliquity_deg = 0.0;
  ArmorImpactRegime regime = ArmorImpactRegime::BulgeDent;
};

struct RegimeSweepResult {
  static constexpr int kNv = 24;
  static constexpr int kNa = 18;
  double v_min_ms = 200.0, v_max_ms = 2000.0;
  double a_min_deg = 0.0, a_max_deg = 82.0;
  std::vector<RegimeSweepCell> cells;  // kNv * kNa row-major [ia * kNv + iv]
  int count_ricochet = 0;
  int count_bulge = 0;
  int count_spall = 0;
  int count_penetration = 0;
};

struct BallisticDebris3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double scale = 0.04;
  double age_s = 0.0;
  double max_age_s = 1.6;
  int kind = 0;  // 0=hot_steel_spark, 1=armor_plug_or_spall_chunk, 2=smoke_plume, 3=molten_jet_droplet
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

struct ArmorRegimeSummary {
  double sim_time_s = 0.0;
  ArmorImpactRegime predicted_regime = ArmorImpactRegime::BulgeDent;
  double impact_speed_ms = 920.0;
  double current_speed_ms = 920.0;
  double obliquity_deg = 42.0;
  double thickness_mm = 100.0;
  double effective_los_mm = 134.5;
  double v50_ms = 960.0;
  double ricochet_crit_deg = 66.0;
  double v_spall_ms = 760.0;
  double max_penetration_mm = 0.0;
  double rear_bulge_mm = 0.0;
  double residual_speed_ms = 0.0;
  double kinetic_energy_mj = 0.0;
  double progress_01 = 0.0;  // [0..1] live crater/bulge/perforation growth

  // Live 6-DOF projectile pose (World: X = downrange left->right, Y = vertical up, Z = lateral)
  double proj_x = -3.8, proj_y = 1.65, proj_z = 0.0;
  double proj_vx = 0.0, proj_vy = 0.0, proj_vz = 0.0;
  double proj_pitch_rad = 0.0;
  double proj_yaw_rad = 0.0;
  double proj_len_m = 0.45;
  double proj_rad_m = 0.038;
  bool proj_visible = true;

  // Detached sheared armor plug (DirectPenetration / Spall)
  bool plug_active = false;
  double plug_x = 0.0, plug_y = 1.65, plug_z = 0.0;
  double plug_rx = 0.0, plug_ry = 0.0, plug_rz = 0.0;

  // 3 witness aluminum plates behind target at x = +1.4, +2.0, +2.6 m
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
  static constexpr int kGridN = 32;  // 32x32 dual-skin deformable armor mesh!

  explicit ArmorRegimeTester3DSolver(const ArmorRegimeConfig& cfg = {});

  void configure(const ArmorRegimeConfig& cfg);
  void reset();
  void fire();
  [[nodiscard]] ArmorRegimeSummary step(double dt_s);

  /// Analytical terminal-ballistics evaluation of a single (speed, obliquity, thickness, proj, armor) condition!
  [[nodiscard]] static RegimePointEval evaluatePoint(const ArmorRegimeConfig& cfg) noexcept;

  /// Computes full 24x18 (432-point) Velocity x Obliquity Phase Regime Map for current armor/thickness/projectile!
  [[nodiscard]] RegimeSweepResult computeRegimeSweep() const;

  /// Builds live deformable dual-skin 3D armor plate mesh (front crater/gouge + rear bulge/exit petals + through-bore!)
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
  double vis_speed_scale_ = 0.0085;  // Slow-motion ballistic high-speed camera scaling (~120x slow-mo!)
  std::uint32_t rng_ = 0xA8908E57u;
};

}  // namespace ms
