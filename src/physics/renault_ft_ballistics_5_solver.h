// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/metal_tube_shell_3d_solver.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Historical WWI/WWII and modern anti-armor projectiles tested against Renault FT-17 & composite armor.
enum class FtProjectileKind : std::uint8_t {
  Rifle792SmkAp = 0,       // 7.92x57 mm SmK AP (11.5 g @ 785 m/s, ~11 mm RHA) -> bounces/dents 16mm FT-17!
  Mauser132TufAt = 1,      // 13.2x92 mm Tankgewehr M1918 (51.5 g @ 785 m/s, ~22 mm RHA) -> pierces 16mm hull, bounces on oblique!
  Pak37mmAphe = 2,         // 37 mm Pak 36 / Puteaux APHE (685 g @ 760 m/s, ~48 mm RHA) -> clean perforation + ammo cook-off!
  Kwk75mmApcbc = 3,        // 75 mm KwK 40 APCBC (6.8 kg @ 750 m/s, ~135 mm RHA) -> overmatching through-and-through!
  Heat105mmShaped = 4,     // 105 mm HEAT-FS copper jet (8200 m/s, ~400 mm RHA) -> molten jet + ERA disruption!
  Apfsds120mmDm53 = 5,     // 120 mm DM53 tungsten dart (4.6 kg @ 1750 m/s, ~680 mm RHA) -> hypervelocity spall cone!
};

/// Armor configuration applied to the museum-scale Renault FT-17 hull (alexeyw/renault-ft-by-code geometry).
enum class FtArmorPackage : std::uint8_t {
  HistoricalRivetedFt17 = 0,  // Authentic 1918 riveted 16 mm hull / 22 mm cast Berliet turret steel (BHN 280)
  CompositeSicCeramicRha = 1, // 16 mm RHA + 28 mm SiC Voronoi ceramic tiles + 12 mm aramid spall liner
  ModernEraNeraSandwich = 2,  // Kontakt-5 ERA bricks + NERA rubber/steel + RHA (disrupts HEAT jet!)
};

/// Target impact zone on the Renault FT-17 hull/turret.
enum class FtTargetZone : std::uint8_t {
  HullSide16mm = 0,     // Vertical 16 mm riveted hull side wall (x = +0.461 m)
  FrontGlacis16mm = 1,  // Sloped 16 mm front nose glacis (~42 deg natural slope -> high ricochet chance!)
  CastTurret22mm = 2,   // Curved 22 mm cast Berliet turret wall (y = 1.68 m)
};

struct RenaultFtBallisticsConfig {
  FtProjectileKind projectile = FtProjectileKind::Pak37mmAphe;
  FtArmorPackage armor = FtArmorPackage::HistoricalRivetedFt17;
  FtTargetZone zone = FtTargetZone::HullSide16mm;
  double obliquity_deg = 15.0;  // [0 .. 78 deg] additional horizontal/oblique impact angle
  double range_m = 150.0;       // [50 .. 1500 m] engagement distance (aerodynamic drag slowdown)
  bool xray_cutaway = true;     // Translucent outer armor showing internal driver, engine, ammo rack & spall cone
};

struct FtBallisticFragment3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.02, sy = 0.02, sz = 0.02;
  std::uint32_t color_hex = 0xfb923cu;
  bool active = false;
  bool is_hot_spark = false;
  bool is_rivet = false;
  bool is_ceramic_tile = false;
  bool is_era_plate = false;
};

struct FtShockDust3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double age_s = 0.0;
  bool active = false;
};

struct RenaultFtBallisticsSummary {
  double sim_time_s = 0.0;
  double impact_velocity_ms = 760.0;
  double residual_velocity_ms = 0.0;
  double kinetic_energy_kj = 0.0;
  double base_armor_mm = 16.0;
  double effective_los_mm = 16.0;
  double rha_penetration_mm = 48.0;
  double total_obliquity_deg = 15.0;
  double crater_depth_mm = 0.0;
  double crater_diameter_mm = 0.0;
  double peak_temp_c = 20.0;
  double shell_x = 0.0, shell_y = 1.0, shell_z = 0.0;
  double shell_vx = 0.0, shell_vy = 0.0, shell_vz = 0.0;
  double turret_x_offset_m = 0.0;
  double turret_y_offset_m = 0.0;
  double turret_z_offset_m = 0.0;
  double turret_pitch_rad = 0.0;
  double turret_roll_rad = 0.0;
  double hull_heave_m = 0.0;
  double hull_roll_rad = 0.0;
  double hull_pitch_rad = 0.0;
  double scorch_intensity_01 = 0.0;
  double flash_intensity_01 = 0.0;
  int popped_rivets = 0;
  int spall_fragments = 0;
  int shattered_ceramic_tiles = 0;
  int active_shock_dust = 0;
  bool impacted = false;
  bool perforated = false;
  bool exit_perforated = false;
  bool ricocheted = false;
  bool era_detonated = false;
  bool ammo_cookoff = false;
  bool turret_popped = false;
  std::string outcome = "INCOMING";
};

[[nodiscard]] FtProjectileKind parseFtProjectileKind(std::string_view name) noexcept;
[[nodiscard]] FtArmorPackage parseFtArmorPackage(std::string_view name) noexcept;
[[nodiscard]] FtTargetZone parseFtTargetZone(std::string_view name) noexcept;

/// Museum-Scale Renault FT-17 (alexeyw/renault-ft-by-code No. 73523) 3D Armor & Ballistics 5.0 Solver.
/// Implements De Marre / Lanz-Odermatt / Tate penetration, oblique ricochet deflection, Recht-Ipson
/// residual velocity, live 3D deformable armor crater & petaling mesh, flying popped rivets, Voronoi SiC
/// ceramic tile shatter, ERA explosive flyer-plate jet disruption, internal spall cone, and turret pop-off.
class RenaultFtBallistics5Solver {
 public:
  explicit RenaultFtBallistics5Solver(const RenaultFtBallisticsConfig& cfg = {});

  void reset();
  void setConfig(const RenaultFtBallisticsConfig& cfg);
  [[nodiscard]] RenaultFtBallisticsSummary step(double dt_s);

  /// Live 24x24 plastically deformable struck armor patch with 3D punched crater, radial petals & glowing rim!
  [[nodiscard]] TubeShellMeshData buildDeformedTargetPlateMesh() const;
  /// Live 16x16 far-side through-and-through jagged outward exit petaling plate (75/105/120mm overmatch)!
  [[nodiscard]] TubeShellMeshData buildExitPetalingPlateMesh() const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical reference equations for Experimental V&V 8.5 (VV-201 .. VV-208)
  [[nodiscard]] static double analyticalLineOfSightThicknessMm(double plate_mm, double obliquity_deg) noexcept;
  [[nodiscard]] static double analyticalRechtIpsonResidualMs(double v_imp_ms, double v_bl_ms, double mass_ratio_a = 1.0) noexcept;
  [[nodiscard]] static double analyticalDeMarrePenetrationMm(double mass_kg, double vel_ms, double cal_m, double k_const = 2000.0) noexcept;
  [[nodiscard]] static double analyticalRicochetCriticalAngleDeg(double cal_mm, double plate_mm, double vel_ms) noexcept;

  [[nodiscard]] const RenaultFtBallisticsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const RenaultFtBallisticsSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<FtBallisticFragment3D>& fragments() const noexcept { return fragments_; }
  [[nodiscard]] const std::vector<FtShockDust3D>& shockDust() const noexcept { return shock_dust_; }
  [[nodiscard]] double hitX() const noexcept { return hit_x_; }
  [[nodiscard]] double hitY() const noexcept { return hit_y_; }
  [[nodiscard]] double hitZ() const noexcept { return hit_z_; }

 private:
  void resolveImpact();
  void emitGroundShockDust(double strength);

  RenaultFtBallisticsConfig cfg_{};
  RenaultFtBallisticsSummary summary_{};
  std::vector<FtBallisticFragment3D> fragments_;
  std::vector<FtShockDust3D> shock_dust_;

  double time_s_ = 0.0;
  double impact_time_s_ = -1.0;
  double hit_x_ = 0.461, hit_y_ = 1.02, hit_z_ = 0.12;
  double norm_x_ = 1.0, norm_y_ = 0.0, norm_z_ = 0.0;
  double shell_mass_kg_ = 0.685;
  double shell_cal_mm_ = 37.0;
  double v_bl_ms_ = 410.0;
  double turret_vx_ = 0.0;
  double turret_vy_ = 0.0;
  double turret_vz_ = 0.0;
  double turret_vpitch_ = 0.0, turret_vroll_ = 0.0;
  double hull_vheave_ = 0.0;
  double hull_vroll_ = 0.0;
  double hull_vpitch_ = 0.0;
  bool cookoff_recoil_applied_ = false;
};

}  // namespace ms
