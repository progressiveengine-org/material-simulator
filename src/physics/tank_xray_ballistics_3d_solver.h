// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 4: Full 3D Main Battle Tank & IFV X-Ray Ballistics Studio
// External Range Ballistics (100 m .. 4000 m), Compound Obliquity, ERA Defeat,
// Internal Module Lethality (Ammo Carousel, V12 Engine, Fuel, Crew) & 48-Ray Behind-Armor Spall Cone!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class TankAmmoType : std::uint8_t {
  Apfsds120Dm63 = 0,
  Apfsds120M829A4Du = 1,
  Heat125Bk29 = 2,
  Atgm152Tandem = 3,
  HeFrag125Of26 = 4,
  Hesh120L31 = 5,
};

enum class TankHitZone : std::uint8_t {
  UpperGlacisUfp = 0,
  LowerGlacisLfp = 1,
  TurretCheekComposite = 2,
  SideHullEraSkirt = 3,
  TurretRoofTopAttack = 4,
};

struct TankModule3D {
  std::string name;
  int kind = 0;  // 0=armor_plate, 1=ammo_carousel, 2=engine_v12, 3=fuel_tank, 4=crew_zone, 5=era_brick
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double sx = 0.5;
  double sy = 0.4;
  double sz = 0.5;
  double rha_equiv_mm = 100.0;
  double health_01 = 1.0;
  double temp_c = 35.0;
  bool hit = false;
  bool destroyed = false;
};

struct TankSpallRay3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 1200.0;
  bool active = false;
};

struct TankXrayConfig {
  TankAmmoType ammo = TankAmmoType::Apfsds120M829A4Du;
  TankHitZone target_zone = TankHitZone::UpperGlacisUfp;
  double range_m = 1500.0;       // 100 .. 4000 m
  double azimuth_deg = 15.0;     // Horizontal side angle (-90 .. +90 deg)
  bool era_enabled = true;
};

struct TankXraySummary {
  double sim_time_us = 0.0;
  double muzzle_vel_m_s = 1670.0;
  double impact_vel_m_s = 1580.0;
  double effective_armor_rha_mm = 620.0;
  double penetration_cap_rha_mm = 740.0;
  double residual_vel_m_s = 0.0;
  double spall_cone_deg = 32.0;
  int active_spall_rays = 0;
  int modules_damaged = 0;
  bool era_triggered = false;
  bool armor_perforated = false;
  bool ammo_cookoff = false;
  double turret_lift_m = 0.0;
  double proj_x = -3.2;
  double proj_y = 0.9;
  double proj_z = 0.0;
  double modal_freq_hz = 480.0;
  double fracture_impulse = 0.0;
  std::string status = "PROJECTILE IN FLIGHT";
};

class TankXrayBallistics3DSolver {
 public:
  explicit TankXrayBallistics3DSolver(const TankXrayConfig& cfg = {});

  void configure(const TankXrayConfig& cfg);
  void reset();
  TankXraySummary step(double dt_us);

  [[nodiscard]] const TankXrayConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const TankXraySummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<TankModule3D>& modules() const noexcept { return modules_; }
  [[nodiscard]] const std::vector<TankSpallRay3D>& spallRays() const noexcept { return spall_rays_; }
  [[nodiscard]] std::string statusJson() const;

  /// MIL-STD-662F / Recht-Ipson analytical residual velocity [m/s] above ballistic limit V50.
  [[nodiscard]] static double analyticalRechtIpsonResidualVel(
      double v_impact_m_s, double v50_m_s, double a_coeff = 0.92, double p_exp = 2.0) noexcept;

 private:
  void buildTankGeometry();
  void computeBallisticBudget();

  TankXrayConfig cfg_{};
  TankXraySummary summary_{};
  std::vector<TankModule3D> modules_;
  std::vector<TankSpallRay3D> spall_rays_;
  double impact_point_x_ = -1.35;
  double impact_point_y_ = 0.72;
  double impact_point_z_ = 0.0;
  bool impacted_ = false;
  double time_us_ = 0.0;
};

[[nodiscard]] TankAmmoType parseTankAmmoType(std::string_view name) noexcept;
[[nodiscard]] TankHitZone parseTankHitZone(std::string_view name) noexcept;

}  // namespace ms
