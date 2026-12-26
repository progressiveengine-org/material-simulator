// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 108 (Tab #64): 3D Mid-Air Bullet-on-Bullet Collision (1,000,000 FPS Macro Lab) --
// Taylor / Johnson-Cook Dynamic Mushrooming, Crimean Lead Fusion Welding, Supersonic
// Hydrodynamic Radial Splash Corona, AP Core Splitting & Grazing Off-Axis Deflection!
//
// Governing Physics:
//   - Exact Center-of-Momentum (COM) collision kinematics & impact parameter (offset b in mm):
//       E_com = 0.5 * (m_L*m_R/(m_L+m_R)) * v_rel^2
//   - Hugoniot impact pressure P_H = 0.5 * rho * v_rel^2 vs Johnson-Cook dynamic flow stress Y_d:
//       * Sub-hydrodynamic soft lead (P_H ~ 1..4 GPa, T_int > 600 K): plastic fusion welding!
//       * Supersonic FMJ head-on (v_rel > 1400 m/s, P_H > 10 GPa): 360 deg radial hydrodynamic splash corona!
//       * Hard AP tungsten core vs soft FMJ: asymmetric core splitting & copper jacket shredding!
//       * Off-axis grazing (b > 0.35*D): violent torque spin-up, shear gouging & symmetric/asymmetric deflection!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class BulletColPresetKind : std::uint8_t {
  FmjSupersonicSplash = 0,  // 7.62mm FMJ head-on (840 + 840 = 1680 m/s): glowing 360 deg molten splash corona!
  CrimeanLeadFusion = 1,    // Historic soft lead Minie balls (410 + 410 m/s): adiabatic pressure-welded twin pancake!
  ApTungstenSplit = 2,      // 12.7mm Tungsten AP vs soft FMJ (920 + 840 m/s): hard core slices soft bullet in two!
  GrazingRicochet = 3,      // Off-axis grazing hit (offset = 5.2 mm, 820 + 820 m/s): violent torque spin & deflection!
};

struct BulletColConfig {
  BulletColPresetKind preset = BulletColPresetKind::FmjSupersonicSplash;
  double left_speed_ms = 840.0;   // Left bullet (+X) velocity [250 .. 1250 m/s]
  double right_speed_ms = 840.0;  // Right bullet (-X) velocity [250 .. 1250 m/s]
  double caliber_mm = 7.62;       // Bullet caliber [5.56 .. 14.5 mm]
  double offset_mm = 0.0;         // Vertical center-to-center impact offset b [0.0 .. 12.0 mm]
};

struct BulletSplashFrag3D {
  double x = 0.0, y = 1.60, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double radius_m = 0.015;
  bool is_copper_jacket = false;
  bool is_molten_lead = false;
  bool active = false;
};

struct BulletColMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct BulletColSummary {
  double sim_time_us = 0.0;  // Ultra-slow-motion microseconds [0 .. 140 us]
  std::string preset_name = "7.62 mm FMJ Head-On Splash";
  std::string regime_code = "HYDRODYNAMIC_SPLASH";
  std::string outcome = "BULLETS INBOUND AT SUPERSONIC CLOSING SPEED";

  double closing_speed_ms = 1680.0;
  double com_energy_j = 0.0;
  double hugoniot_pressure_gpa = 0.0;
  double interface_temp_k = 300.0;
  double melt_temp_k = 600.0;

  double left_mushroom_ratio = 1.0;   // Deformed R_max / R_0 (up to 2.5x!)
  double right_mushroom_ratio = 1.0;
  double deflection_deg = 0.0;        // Post-impact grazing deflection angle (deg)
  double spin_rate_krad_s = 0.0;      // Induced grazing tumble spin rate (krad/s)
  double corona_radius_mm = 0.0;      // Expanding radial splash corona radius (mm)
  double plastic_work_pct = 0.0;
  double splash_ke_pct = 0.0;
  double residual_ke_pct = 100.0;

  int splash_count = 0;
  bool collided = false;
  bool fused_weld = false;
  bool grazing_deflected = false;
  bool core_split_target = false;
};

[[nodiscard]] BulletColPresetKind parseBulletColPresetKind(std::string_view name) noexcept;

class BulletCollision3DSolver {
 public:
  static constexpr double kCenterY = 1.60;
  static constexpr double kMaxSimUs = 135.0;
  static constexpr double kVisScale = 32.0;  // 32x macro studio scale: 7.62 mm bullet -> ~0.24 m diameter in studio!

  explicit BulletCollision3DSolver(const BulletColConfig& cfg = {});

  void configure(const BulletColConfig& cfg);
  void reset();
  void fire();
  [[nodiscard]] BulletColSummary step(double dt_s);

  // Live 3D dynamically mushrooming ogive-cylinder bullet meshes (Left & Right) + 360 deg splash corona disk!
  [[nodiscard]] BulletColMeshData buildBulletMesh(bool is_right) const;
  [[nodiscard]] BulletColMeshData buildCoronaDiskMesh() const;

  [[nodiscard]] const BulletColConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const BulletColSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<BulletSplashFrag3D>& splashFrags() const noexcept { return frags_; }
  [[nodiscard]] double leftX() const noexcept { return lx_; }
  [[nodiscard]] double leftY() const noexcept { return ly_; }
  [[nodiscard]] double leftPitch() const noexcept { return l_pitch_; }
  [[nodiscard]] double rightX() const noexcept { return rx_; }
  [[nodiscard]] double rightY() const noexcept { return ry_; }
  [[nodiscard]] double rightPitch() const noexcept { return r_pitch_; }
  [[nodiscard]] double shockRingRadiusM() const noexcept { return shock_ring_r_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string energyJson() const;

 private:
  struct BulletMat {
    double rho = 10800.0;   // Effective density (kg/m3)
    double yield_mpa = 220.0;
    double melt_k = 600.0;
    double mass_g = 9.7;
    bool soft_lead = false;
    bool hard_tungsten = false;
  };

  [[nodiscard]] BulletMat bulletMat(bool is_right) const noexcept;
  double nextRand() noexcept;
  void triggerCollision();

  BulletColConfig cfg_{};
  BulletColSummary summary_{};
  std::vector<BulletSplashFrag3D> frags_;

  bool launched_ = false;
  double time_us_ = 0.0;
  double impact_time_us_ = 0.0;

  // Macro-scaled studio 3D coordinates (1 m studio = 31.25 mm real!)
  double lx_ = -1.10, ly_ = kCenterY, l_vx_ = 0.0, l_vy_ = 0.0, l_pitch_ = 0.0, l_omega_ = 0.0;
  double rx_ = +1.10, ry_ = kCenterY, r_vx_ = 0.0, r_vy_ = 0.0, r_pitch_ = 0.0, r_omega_ = 0.0;
  double l_crush_ = 0.0, r_crush_ = 0.0;      // Live axial crush progress [0..1]
  double l_mush_ = 1.0, r_mush_ = 1.0;        // Live radial mushroom expansion factor [1.0..2.6]
  double corona_r_m_ = 0.0;
  double shock_ring_r_ = 0.0;
  std::uint32_t rng_ = 0xB011E755u;
};

}  // namespace ms
