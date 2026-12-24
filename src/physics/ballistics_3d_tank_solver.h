// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class TankBallisticsPreset : std::uint8_t {
  MbtApfsdsGlacis = 0,   // 120mm DM53/M829A4 WHA long-rod vs sloped MBT glacis + turret + internal ammo/engine
  MbtHeatVsEra = 1,      // 125mm HEAT shaped charge vs ERA bricks + composite hull + bulkhead
  Ifv30mmApdsSide = 2,   // 30x173mm APDS-T vs IFV spaced side skirt + aluminum/steel hull
  Stanag4569Lvl4 = 3,    // STANAG 4569 Level 4: 14.5x114mm B32 API at 200 m vs sloped RHA + spall liner
};

struct TankArmorSegment3D {
  int id = 0;
  std::string name;
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.5, sy = 0.3, sz = 0.5;
  double rha_equiv_mm = 100.0;
  double obliquity_deg = 0.0;
  int role = 0;     // 0=hull/turret armor, 1=ERA brick, 2=internal ammo rack, 3=engine/bulkhead
  bool hit = false;
  bool breached = false;
  double damage = 0.0;
};

struct SpallFragment3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double mass_g = 2.0;
  double temp_k = 1200.0;
  bool active = true;
  bool hit_internal = false;
};

struct TankBallisticsConfig {
  TankBallisticsPreset preset = TankBallisticsPreset::MbtApfsdsGlacis;
  double range_m = 1500.0;          // Engagement range [50..4000 m]
  double impact_yaw_deg = 15.0;     // Horizontal azimuth obliquity [0..75 deg]
  double crosswind_m_s = 8.0;       // 6-DOF crosswind [m/s]
  bool era_enabled = true;          // Explosive Reactive Armor blocks active
  int target_zone = 0;              // 0=Upper Glacis, 1=Turret Cheek, 2=Side Hull
};

struct TankBallisticsSummary {
  double sim_time_ms = 0.0;
  double muzzle_vel_m_s = 1680.0;
  double impact_vel_m_s = 1540.0;
  double impact_mach = 4.5;
  double wind_drift_cm = 0.0;
  double flight_time_s = 0.0;
  double effective_los_mm = 0.0;
  double rha_penetration_mm = 0.0;
  double residual_vel_m_s = 0.0;
  int spall_count = 0;
  int spall_internal_hits = 0;
  double spall_cone_half_deg = 22.0;
  bool ricochet = false;
  bool rod_shattered = false;
  bool armor_perforated = false;
  bool ammo_or_engine_hit = false;
  std::string failure_mechanism;    // "Perforation + Spall Cone", "Shear Plugging", "Ricochet", "Stopped"
};

[[nodiscard]] TankBallisticsPreset parseTankBallisticsPreset(std::string_view name) noexcept;

/// Ballistics 3.0: Full 3D Tank/IFV Armor Assembly + 6-DOF External Ballistics + Behind-Armor Spall Cone.
class Ballistics3DTankSolver {
 public:
  explicit Ballistics3DTankSolver(const TankBallisticsConfig& cfg = {});

  void configure(const TankBallisticsConfig& cfg);
  void reset();
  [[nodiscard]] TankBallisticsSummary step(double dt_ms);

  [[nodiscard]] const TankBallisticsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<TankArmorSegment3D>& segments() const noexcept { return segs_; }
  [[nodiscard]] const std::vector<SpallFragment3D>& spall() const noexcept { return spall_; }
  [[nodiscard]] double projectileX() const noexcept { return proj_x_; }
  [[nodiscard]] double projectileY() const noexcept { return proj_y_; }
  [[nodiscard]] double projectileZ() const noexcept { return proj_z_; }
  [[nodiscard]] const TankBallisticsSummary& lastSummary() const noexcept { return summary_; }

 private:
  void buildTankGeometry();
  void evaluateSixDofAndTerminal();

  TankBallisticsConfig cfg_;
  double time_ms_ = 0.0;
  double proj_x_ = -2.2;
  double proj_y_ = 0.52;
  double proj_z_ = 0.0;
  bool spall_spawned_ = false;
  std::vector<TankArmorSegment3D> segs_;
  std::vector<SpallFragment3D> spall_;
  TankBallisticsSummary summary_{};
};

}  // namespace ms
