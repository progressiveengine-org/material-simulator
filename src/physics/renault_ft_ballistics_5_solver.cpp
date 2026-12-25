// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/renault_ft_ballistics_5_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {
namespace {

constexpr double kPiF = 3.14159265358979323846;
constexpr double kGravityF = 9.81;

double ftHash(int a, int b, int c) noexcept {
  std::uint32_t x = static_cast<std::uint32_t>(a) * 374761393u +
                    static_cast<std::uint32_t>(b) * 668265263u +
                    static_cast<std::uint32_t>(c) * 2147483647u;
  x = (x ^ (x >> 13u)) * 1274126177u;
  x ^= (x >> 16u);
  return static_cast<double>(x & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

}  // namespace

FtProjectileKind parseFtProjectileKind(std::string_view name) noexcept {
  if (name == "rifle_792_smk" || name == "792_smk" || name == "792") return FtProjectileKind::Rifle792SmkAp;
  if (name == "mauser_132_tuf" || name == "132_tuf" || name == "132") return FtProjectileKind::Mauser132TufAt;
  if (name == "kwk_75_apcbc" || name == "75mm_apcbc" || name == "75mm") return FtProjectileKind::Kwk75mmApcbc;
  if (name == "heat_105_fs" || name == "105mm_heat" || name == "heat105") return FtProjectileKind::Heat105mmShaped;
  if (name == "apfsds_120_dm53" || name == "120mm_dm53" || name == "dm53") return FtProjectileKind::Apfsds120mmDm53;
  return FtProjectileKind::Pak37mmAphe;
}

FtArmorPackage parseFtArmorPackage(std::string_view name) noexcept {
  if (name == "composite_sic" || name == "ceramic") return FtArmorPackage::CompositeSicCeramicRha;
  if (name == "modern_era_nera" || name == "era_nera" || name == "era") return FtArmorPackage::ModernEraNeraSandwich;
  return FtArmorPackage::HistoricalRivetedFt17;
}

FtTargetZone parseFtTargetZone(std::string_view name) noexcept {
  if (name == "front_glacis" || name == "glacis") return FtTargetZone::FrontGlacis16mm;
  if (name == "cast_turret" || name == "turret") return FtTargetZone::CastTurret22mm;
  return FtTargetZone::HullSide16mm;
}

double RenaultFtBallistics5Solver::analyticalLineOfSightThicknessMm(double plate_mm, double obliquity_deg) noexcept {
  const double rad = std::clamp(obliquity_deg, 0.0, 84.0) * kPiF / 180.0;
  return std::max(0.0, plate_mm) / std::max(0.10, std::cos(rad));
}

double RenaultFtBallistics5Solver::analyticalRechtIpsonResidualMs(double v_imp_ms, double v_bl_ms, double mass_ratio_a) noexcept {
  if (v_imp_ms <= v_bl_ms) return 0.0;
  const double a = std::clamp(mass_ratio_a, 0.25, 1.0);
  return a * std::sqrt(std::max(0.0, v_imp_ms * v_imp_ms - v_bl_ms * v_bl_ms));
}

double RenaultFtBallistics5Solver::analyticalDeMarrePenetrationMm(double mass_kg, double vel_ms, double cal_m, double k_const) noexcept {
  // Classical De Marre naval/tank armor penetration formula: e = d * (m*v^2 / (K^2 * d^3))^(1/1.4)
  const double d = std::max(0.005, cal_m);
  const double num = std::max(1.0, mass_kg * vel_ms * vel_ms);
  const double den = std::max(1.0, k_const * k_const * d * d * d);
  return d * std::pow(num / den, 1.0 / 1.4) * 1e3;
}

double RenaultFtBallistics5Solver::analyticalRicochetCriticalAngleDeg(double cal_mm, double plate_mm, double vel_ms) noexcept {
  // Empirical AP ricochet angle: increases with overmatch (cal/plate) and velocity, ~65..76 deg
  const double overmatch = std::clamp(cal_mm / std::max(4.0, plate_mm), 0.35, 3.0);
  const double base = 62.0 + 6.5 * std::log(overmatch + 0.8) + 0.004 * std::clamp(vel_ms - 500.0, 0.0, 1400.0);
  return std::clamp(base, 58.0, 79.0);
}

RenaultFtBallistics5Solver::RenaultFtBallistics5Solver(const RenaultFtBallisticsConfig& cfg) : cfg_(cfg) {
  reset();
}

void RenaultFtBallistics5Solver::setConfig(const RenaultFtBallisticsConfig& cfg) {
  cfg_ = cfg;
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 78.0);
  cfg_.range_m = std::clamp(cfg_.range_m, 50.0, 1500.0);
  reset();
}

void RenaultFtBallistics5Solver::reset() {
  time_s_ = 0.0;
  impact_time_s_ = -1.0;
  turret_vx_ = 0.0; turret_vy_ = 0.0; turret_vz_ = 0.0;
  turret_vpitch_ = 0.0; turret_vroll_ = 0.0;
  hull_vheave_ = 0.0; hull_vroll_ = 0.0; hull_vpitch_ = 0.0;
  cookoff_recoil_applied_ = false;
  fragments_.clear();
  shock_dust_.clear();
  summary_ = {};

  // Exact Renault FT-17 No. 73523 (alexeyw/renault-ft-by-code) armor thicknesses & hit points!
  double base_mm = 16.0;
  double natural_slope_deg = 0.0;
  switch (cfg_.zone) {
    case FtTargetZone::FrontGlacis16mm:
      base_mm = 16.0; natural_slope_deg = 36.0;
      hit_x_ = 0.0; hit_y_ = 0.88; hit_z_ = 1.56;
      norm_x_ = 0.0; norm_y_ = 0.588; norm_z_ = 0.809;
      break;
    case FtTargetZone::CastTurret22mm:
      base_mm = 22.0; natural_slope_deg = 16.0;
      hit_x_ = 0.47; hit_y_ = 1.66; hit_z_ = 0.254;
      norm_x_ = 0.961; norm_y_ = 0.276; norm_z_ = 0.0;
      break;
    case FtTargetZone::HullSide16mm:
    default:
      base_mm = 16.0; natural_slope_deg = 0.0;
      hit_x_ = 0.461; hit_y_ = 1.02; hit_z_ = 0.12;
      norm_x_ = 1.0; norm_y_ = 0.0; norm_z_ = 0.0;
      break;
  }

  // Armor package equivalent RHA multiplier & thickness
  double pkg_eq_rha_mm = base_mm;
  if (cfg_.armor == FtArmorPackage::CompositeSicCeramicRha) {
    pkg_eq_rha_mm = base_mm + 46.0;  // 28 mm SiC ceramic tiles + 12 mm Kevlar spall liner (~62 mm RHA eq)
  } else if (cfg_.armor == FtArmorPackage::ModernEraNeraSandwich) {
    pkg_eq_rha_mm = base_mm + 95.0;  // Base NERA + RHA; HEAT additionally attenuated by ERA flyer plate!
  }

  const double total_obliq = std::clamp(natural_slope_deg + cfg_.obliquity_deg, 0.0, 82.0);
  const double los_mm = analyticalLineOfSightThicknessMm(pkg_eq_rha_mm, total_obliq);

  // Projectile muzzle properties & range drag
  double v0 = 760.0, drag_k = 0.00025;
  double base_pen_mm = 48.0;
  switch (cfg_.projectile) {
    case FtProjectileKind::Rifle792SmkAp:
      shell_mass_kg_ = 0.0115; shell_cal_mm_ = 7.92; v0 = 785.0; drag_k = 0.00045; base_pen_mm = 11.5; break;
    case FtProjectileKind::Mauser132TufAt:
      shell_mass_kg_ = 0.0515; shell_cal_mm_ = 13.2; v0 = 785.0; drag_k = 0.00032; base_pen_mm = 22.0; break;
    case FtProjectileKind::Pak37mmAphe:
      shell_mass_kg_ = 0.685; shell_cal_mm_ = 37.0; v0 = 760.0; drag_k = 0.00022; base_pen_mm = 48.0; break;
    case FtProjectileKind::Kwk75mmApcbc:
      shell_mass_kg_ = 6.80; shell_cal_mm_ = 75.0; v0 = 750.0; drag_k = 0.00016; base_pen_mm = 135.0; break;
    case FtProjectileKind::Heat105mmShaped:
      shell_mass_kg_ = 10.5; shell_cal_mm_ = 105.0; v0 = 920.0; drag_k = 0.00005; base_pen_mm = 400.0; break;
    case FtProjectileKind::Apfsds120mmDm53:
      shell_mass_kg_ = 4.60; shell_cal_mm_ = 26.0; v0 = 1750.0; drag_k = 0.00007; base_pen_mm = 680.0; break;
  }

  const double v_imp = v0 * std::exp(-drag_k * cfg_.range_m);
  double eff_pen_mm = base_pen_mm * (cfg_.projectile == FtProjectileKind::Heat105mmShaped ? 1.0 : std::pow(v_imp / v0, 1.4));
  if (cfg_.armor == FtArmorPackage::ModernEraNeraSandwich && cfg_.projectile == FtProjectileKind::Heat105mmShaped) {
    eff_pen_mm *= 0.24;  // Kontakt-5 ERA explosive flyer plate disrupts 76% of shaped-charge copper jet!
  }

  // Ballistic limit V_bl scaled cleanly from pen/LOS ratio
  v_bl_ms_ = v_imp * std::pow(los_mm / std::max(1.0, eff_pen_mm), 0.70);

  summary_.base_armor_mm = base_mm;
  summary_.effective_los_mm = los_mm;
  summary_.rha_penetration_mm = eff_pen_mm;
  summary_.impact_velocity_ms = v_imp;
  summary_.kinetic_energy_kj = 0.5 * shell_mass_kg_ * v_imp * v_imp * 1e-3;
  summary_.total_obliquity_deg = total_obliq;

  // Launch shell cleanly along approach vector (obliquity angle around Y or X relative to target normal)
  const double ob_rad = cfg_.obliquity_deg * kPiF / 180.0;
  double dir_x = -norm_x_, dir_y = -norm_y_ * 0.25, dir_z = -norm_z_;
  if (cfg_.zone == FtTargetZone::FrontGlacis16mm) {
    dir_x = -std::sin(ob_rad);
    dir_z = -std::cos(ob_rad);
  } else {
    dir_x = -std::cos(ob_rad);
    dir_z = -std::sin(ob_rad);
  }
  const double dl = std::max(1e-6, std::hypot(dir_x, std::hypot(dir_y, dir_z)));
  dir_x /= dl; dir_y /= dl; dir_z /= dl;

  // Visual approach speed scaled nicely for high-speed-camera observation (reaches armor at t = 0.28 s!)
  const double vis_speed = 9.5;
  summary_.shell_vx = dir_x * vis_speed;
  summary_.shell_vy = dir_y * vis_speed;
  summary_.shell_vz = dir_z * vis_speed;
  summary_.shell_x = hit_x_ - dir_x * 2.66;
  summary_.shell_y = hit_y_ - dir_y * 2.66;
  summary_.shell_z = hit_z_ - dir_z * 2.66;
  summary_.outcome = "INCOMING";
}

void RenaultFtBallistics5Solver::emitGroundShockDust(double strength) {
  const double s = std::clamp(strength, 0.35, 2.2);
  for (int k = 0; k < 56; ++k) {
    if (shock_dust_.size() >= 96) break;
    const int idx = static_cast<int>(shock_dust_.size());
    const double ang = 2.0 * kPiF * (static_cast<double>(k) / 56.0) + (ftHash(idx, 13, 29) - 0.5) * 0.14;
    const double rad = 0.85 + 0.55 * ftHash(idx, 19, 37);
    const double spd = (1.8 + 3.6 * ftHash(idx, 41, 47)) * s;
    FtShockDust3D d{};
    d.x = std::cos(ang) * rad;
    d.y = 0.10 + 0.16 * ftHash(idx, 53, 59);
    d.z = std::sin(ang) * rad * 1.45;
    d.vx = std::cos(ang) * spd;
    d.vy = (0.30 + 0.85 * ftHash(idx, 61, 67)) * s;
    d.vz = std::sin(ang) * spd * 1.15;
    d.age_s = 0.0;
    d.active = true;
    shock_dust_.push_back(d);
  }
}

void RenaultFtBallistics5Solver::resolveImpact() {
  if (summary_.impacted) return;
  summary_.impacted = true;
  impact_time_s_ = time_s_;
  summary_.flash_intensity_01 = 1.0;

  // Apply real 3-DOF suspension recoil impulse (p = m_shell * v_imp acting on 6500 kg FT-17 coil springs!)
  const double imp_scale = std::clamp(shell_mass_kg_ * summary_.impact_velocity_ms / 1800.0, 0.06, 2.4);
  hull_vroll_ += norm_x_ * 0.42 * imp_scale;
  hull_vpitch_ -= norm_z_ * 0.34 * imp_scale;
  hull_vheave_ -= 0.18 * imp_scale;
  if (imp_scale > 0.25) emitGroundShockDust(0.55 * imp_scale);

  const double crit_ric_deg = analyticalRicochetCriticalAngleDeg(shell_cal_mm_, summary_.base_armor_mm, summary_.impact_velocity_ms);
  const bool is_heat = (cfg_.projectile == FtProjectileKind::Heat105mmShaped);
  const bool can_ricochet = !is_heat && (summary_.total_obliquity_deg >= crit_ric_deg) &&
                            (summary_.rha_penetration_mm < summary_.effective_los_mm * 2.2);

  if (cfg_.armor == FtArmorPackage::ModernEraNeraSandwich && shell_cal_mm_ >= 30.0) {
    summary_.era_detonated = true;
    // Launch 2 heavy exploding ERA steel flyer plates + bright orange blast flash chunks!
    for (int k = 0; k < 14; ++k) {
      FtBallisticFragment3D f{};
      f.x = hit_x_ + norm_x_ * 0.04;
      f.y = hit_y_ + (ftHash(k, 3, 7) - 0.5) * 0.18;
      f.z = hit_z_ + (ftHash(k, 5, 11) - 0.5) * 0.22;
      const double spd = 4.2 + 5.5 * ftHash(k, 13, 17);
      f.vx = norm_x_ * spd + (ftHash(k, 19, 23) - 0.5) * 3.0;
      f.vy = 1.2 + 3.2 * ftHash(k, 29, 31);
      f.vz = norm_z_ * spd + (ftHash(k, 37, 41) - 0.5) * 3.0;
      f.wx = (ftHash(k, 43, 47) - 0.5) * 20.0; f.wy = 12.0; f.wz = -14.0;
      f.sx = (k < 2) ? 0.16 : 0.035;
      f.sy = (k < 2) ? 0.14 : 0.035;
      f.sz = (k < 2) ? 0.015 : 0.035;
      f.color_hex = (k < 2) ? 0x3b4232u : 0xf97316u;
      f.active = true;
      f.is_era_plate = (k < 2);
      f.is_hot_spark = (k >= 2);
      fragments_.push_back(f);
    }
  }

  if (cfg_.armor == FtArmorPackage::CompositeSicCeramicRha) {
    summary_.shattered_ceramic_tiles = 32;
    for (int k = 0; k < 32; ++k) {
      FtBallisticFragment3D c{};
      const double ang = 2.0 * kPiF * ftHash(k, 53, 59);
      const double r = 0.02 + 0.11 * ftHash(k, 61, 67);
      c.x = hit_x_ + norm_x_ * 0.035;
      c.y = hit_y_ + std::sin(ang) * r;
      c.z = hit_z_ + std::cos(ang) * r;
      const double spd = 2.4 + 4.8 * ftHash(k, 71, 73);
      c.vx = norm_x_ * spd + (ftHash(k, 79, 83) - 0.5) * 2.5;
      c.vy = 0.8 + 2.6 * ftHash(k, 89, 97);
      c.vz = norm_z_ * spd + std::cos(ang) * 2.0;
      c.wx = 18.0; c.wy = -15.0; c.wz = 22.0;
      c.sx = 0.028; c.sy = 0.026; c.sz = 0.016;
      c.color_hex = (k % 2 == 0) ? 0x334155u : 0x1e293bu;  // Dark sintered SiC ceramic Voronoi shards
      c.active = true;
      c.is_ceramic_tile = true;
      fragments_.push_back(c);
    }
  }

  if (can_ricochet) {
    summary_.ricocheted = true;
    summary_.perforated = false;
    summary_.residual_velocity_ms = summary_.impact_velocity_ms * 0.62;
    summary_.crater_depth_mm = std::min(summary_.base_armor_mm * 0.35, shell_cal_mm_ * 0.18);
    summary_.crater_diameter_mm = shell_cal_mm_ * 1.15;
    summary_.peak_temp_c = 620.0;
    summary_.outcome = "RICOCHET_DEFLECTED";
    // Reflect shell cleanly upward & away along exterior normal!
    const double vn = summary_.shell_vx * norm_x_ + summary_.shell_vy * norm_y_ + summary_.shell_vz * norm_z_;
    summary_.shell_vx -= 1.85 * vn * norm_x_;
    summary_.shell_vy = std::abs(summary_.shell_vy) + 3.4;
    summary_.shell_vz -= 1.85 * vn * norm_z_;
  } else if (summary_.rha_penetration_mm >= summary_.effective_los_mm) {
    summary_.perforated = true;
    summary_.residual_velocity_ms = analyticalRechtIpsonResidualMs(summary_.impact_velocity_ms, v_bl_ms_, 0.88);
    summary_.crater_depth_mm = summary_.base_armor_mm;
    summary_.crater_diameter_mm = shell_cal_mm_ * (is_heat ? 0.55 : 1.38);
    summary_.peak_temp_c = is_heat ? 1850.0 : 1240.0;
    // Slow shell visually inside hull to show internal penetration
    summary_.shell_vx *= 0.42; summary_.shell_vy *= 0.42; summary_.shell_vz *= 0.42;

    // Historical FT-17 riveted armor pops steel rivets off around the crater!
    if (cfg_.armor == FtArmorPackage::HistoricalRivetedFt17) {
      summary_.popped_rivets = 10;
      for (int k = 0; k < 10; ++k) {
        FtBallisticFragment3D rv{};
        const double ang = 2.0 * kPiF * static_cast<double>(k) / 10.0;
        rv.x = hit_x_ - norm_x_ * 0.04;
        rv.y = hit_y_ + std::sin(ang) * 0.14;
        rv.z = hit_z_ + std::cos(ang) * 0.14;
        rv.vx = -norm_x_ * (3.2 + 2.8 * ftHash(k, 3, 17));
        rv.vy = 0.6 + 1.8 * ftHash(k, 7, 19);
        rv.vz = -norm_z_ * 3.0 + std::cos(ang) * 1.4;
        rv.wx = 25.0; rv.wy = 18.0; rv.wz = -20.0;
        rv.sx = 0.016; rv.sy = 0.016; rv.sz = 0.022;
        rv.color_hex = 0xdbe2e9u;
        rv.active = true;
        rv.is_rivet = true;
        fragments_.push_back(rv);
      }
    }

    // Internal conical spall shower behind the perforated armor (suppressed by 80% with Kevlar spall liner!)
    const int n_spall = (cfg_.armor == FtArmorPackage::CompositeSicCeramicRha) ? 14 : 56;
    summary_.spall_fragments = n_spall;
    for (int k = 0; k < n_spall; ++k) {
      FtBallisticFragment3D sp{};
      const double cone_ang = (0.12 + 0.42 * ftHash(k, 101, 107));
      const double phi = 2.0 * kPiF * ftHash(k, 109, 113);
      const double spd = 3.2 + 6.5 * ftHash(k, 127, 131);
      sp.x = hit_x_ - norm_x_ * 0.05;
      sp.y = hit_y_ + (ftHash(k, 137, 139) - 0.5) * 0.06;
      sp.z = hit_z_ - norm_z_ * 0.05;
      sp.vx = -norm_x_ * spd * std::cos(cone_ang) + std::sin(cone_ang) * std::cos(phi) * spd * 0.7;
      sp.vy = std::sin(cone_ang) * std::sin(phi) * spd * 0.8 + 0.5;
      sp.vz = -norm_z_ * spd * std::cos(cone_ang) + std::sin(cone_ang) * std::cos(phi) * spd * 0.7;
      sp.wx = 30.0; sp.wy = -24.0; sp.wz = 28.0;
      sp.sx = 0.018; sp.sy = 0.012; sp.sz = 0.014;
      sp.color_hex = (k % 3 == 0) ? 0xfef08au : 0xf97316u;
      sp.active = true;
      sp.is_hot_spark = true;
      fragments_.push_back(sp);
    }

    // Through-and-through far-side exit perforation when projectile massively overmatches both walls (75/105/120 mm)!
    if (cfg_.zone == FtTargetZone::HullSide16mm && summary_.rha_penetration_mm > summary_.effective_los_mm * 2.2) {
      summary_.exit_perforated = true;
      for (int k = 0; k < 24; ++k) {
        FtBallisticFragment3D ex{};
        const double ang = 2.0 * kPiF * ftHash(k, 311, 317);
        const double spd = 4.2 + 7.2 * ftHash(k, 331, 337);
        ex.x = -hit_x_ - 0.05;
        ex.y = hit_y_ + (ftHash(k, 347, 349) - 0.5) * 0.10;
        ex.z = hit_z_ + (ftHash(k, 353, 359) - 0.5) * 0.10;
        ex.vx = -spd * (0.75 + 0.25 * ftHash(k, 367, 373));
        ex.vy = 0.8 + std::sin(ang) * spd * 0.45;
        ex.vz = std::cos(ang) * spd * 0.50;
        ex.sx = 0.020; ex.sy = 0.016; ex.sz = 0.016;
        ex.color_hex = (k % 2 == 0) ? 0xfef08au : 0xf97316u;
        ex.active = true;
        ex.is_hot_spark = (k >= 6);
        fragments_.push_back(ex);
      }
    }

    // Ammo rack cook-off & cast Berliet turret pop-off on heavy APHE / HEAT / APFSDS hull perforation!
    if (cfg_.projectile != FtProjectileKind::Rifle792SmkAp && cfg_.projectile != FtProjectileKind::Mauser132TufAt &&
        cfg_.zone != FtTargetZone::CastTurret22mm) {
      summary_.ammo_cookoff = true;
      summary_.turret_popped = true;
      turret_vx_ = -norm_x_ * 2.35 - 0.35;
      turret_vy_ = 5.4;
      turret_vz_ = 0.42;
      turret_vpitch_ = 2.4;
      turret_vroll_ = -2.1;
      summary_.outcome = "PERFORATED_AMMO_COOKOFF_TURRET_POP";
    } else {
      summary_.outcome = "PERFORATED_SPALL_CONE";
    }
  } else {
    // Non-penetrating armor arrest (deep plastic dent + bright entry spark shower!)
    summary_.perforated = false;
    summary_.residual_velocity_ms = 0.0;
    const double pen_frac = std::clamp(summary_.rha_penetration_mm / std::max(1.0, summary_.effective_los_mm), 0.1, 0.92);
    summary_.crater_depth_mm = summary_.base_armor_mm * pen_frac;
    summary_.crater_diameter_mm = shell_cal_mm_ * 1.25;
    summary_.peak_temp_c = 540.0 + 380.0 * pen_frac;
    summary_.shell_vx = 0.0; summary_.shell_vy = 0.0; summary_.shell_vz = 0.0;
    summary_.outcome = "NON_PENETRATION_ARRESTED";
  }

  // Exterior molten splash sparks on every impact!
  for (int k = 0; k < 28; ++k) {
    FtBallisticFragment3D sp{};
    const double ang = 2.0 * kPiF * ftHash(k, 211, 223);
    const double spd = 2.8 + 5.6 * ftHash(k, 227, 229);
    sp.x = hit_x_ + norm_x_ * 0.03;
    sp.y = hit_y_;
    sp.z = hit_z_ + norm_z_ * 0.03;
    sp.vx = norm_x_ * spd * 0.75 + std::cos(ang) * spd * 0.6;
    sp.vy = 1.4 + 3.8 * ftHash(k, 233, 239);
    sp.vz = norm_z_ * spd * 0.75 + std::sin(ang) * spd * 0.6;
    sp.sx = 0.012; sp.sy = 0.012; sp.sz = 0.012;
    sp.color_hex = (k % 2 == 0) ? 0xfffbebu : 0xfb923cu;
    sp.active = true;
    sp.is_hot_spark = true;
    fragments_.push_back(sp);
  }
}

RenaultFtBallisticsSummary RenaultFtBallistics5Solver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.032);
  time_s_ += dt;

  if (!summary_.impacted) {
    summary_.shell_x += summary_.shell_vx * dt;
    summary_.shell_y += summary_.shell_vy * dt;
    summary_.shell_z += summary_.shell_vz * dt;
    const double dist = std::hypot(summary_.shell_x - hit_x_,
                                   std::hypot(summary_.shell_y - hit_y_, summary_.shell_z - hit_z_));
    if (dist < 0.16 || time_s_ >= 0.28) {
      summary_.shell_x = hit_x_; summary_.shell_y = hit_y_; summary_.shell_z = hit_z_;
      resolveImpact();
    }
  } else {
    // Advance ricocheting or perforating shell smoothly
    if (summary_.ricocheted || summary_.perforated) {
      summary_.shell_vy -= kGravityF * dt;
      summary_.shell_x += summary_.shell_vx * dt;
      summary_.shell_y = std::max(0.04, summary_.shell_y + summary_.shell_vy * dt);
      summary_.shell_z += summary_.shell_vz * dt;
      // Arrest perforating shell at opposite hull wall unless overmatching 75mm/120mm
      if (summary_.perforated && cfg_.projectile == FtProjectileKind::Pak37mmAphe &&
          std::hypot(summary_.shell_x, summary_.shell_z) < 0.20) {
        summary_.shell_vx *= 0.2; summary_.shell_vz *= 0.2;
      }
    }
    // Turret blow-off kinematics on ammo cook-off (arcs cleanly clear of hull onto ground beside tracks!)
    if (summary_.turret_popped && time_s_ > impact_time_s_ + 0.12) {
      if (!cookoff_recoil_applied_) {
        cookoff_recoil_applied_ = true;
        // Massive internal cook-off gas pressure compresses FT-17 suspension downward & blasts shock dust under tracks!
        hull_vheave_ -= 1.35;
        hull_vroll_ += 0.72;
        hull_vpitch_ -= 0.48;
        summary_.flash_intensity_01 = 1.0;
        emitGroundShockDust(1.45);
      }
      turret_vy_ -= kGravityF * dt;
      summary_.turret_x_offset_m += turret_vx_ * dt;
      summary_.turret_y_offset_m += turret_vy_ * dt;
      summary_.turret_z_offset_m += turret_vz_ * dt;
      summary_.turret_pitch_rad += turret_vpitch_ * dt;
      summary_.turret_roll_rad += turret_vroll_ * dt;
      // Prevent clipping into hull roof while still laterally over hull; once clear of tracks (|x|>0.98), land on ground!
      const bool over_hull = (std::abs(summary_.turret_x_offset_m) < 0.98 &&
                              std::abs(summary_.turret_z_offset_m) < 1.35);
      const double min_turret_dy = over_hull ? 0.02 : -1.02;
      if (summary_.turret_y_offset_m < min_turret_dy) {
        summary_.turret_y_offset_m = min_turret_dy;
        turret_vy_ = -turret_vy_ * 0.22;
        turret_vx_ *= 0.68; turret_vz_ *= 0.68;
        turret_vpitch_ *= 0.45; turret_vroll_ *= 0.45;
      }
    }

    // 3-DOF FT-17 Coil-Spring Suspension Dynamics (m = 6500 kg, omega_n ~ 6.2 rad/s, zeta ~ 0.26)
    {
      constexpr double kWh = 42.0, kCh = 3.4;
      constexpr double kWr = 34.0, kCr = 2.8;
      constexpr double kWp = 36.0, kCp = 3.0;
      hull_vheave_ += (-kWh * summary_.hull_heave_m - kCh * hull_vheave_) * dt;
      hull_vroll_ += (-kWr * summary_.hull_roll_rad - kCr * hull_vroll_) * dt;
      hull_vpitch_ += (-kWp * summary_.hull_pitch_rad - kCp * hull_vpitch_) * dt;
      summary_.hull_heave_m = std::clamp(summary_.hull_heave_m + hull_vheave_ * dt, -0.14, 0.09);
      summary_.hull_roll_rad = std::clamp(summary_.hull_roll_rad + hull_vroll_ * dt, -0.14, 0.14);
      summary_.hull_pitch_rad = std::clamp(summary_.hull_pitch_rad + hull_vpitch_ * dt, -0.10, 0.10);
    }

    // Step expanding ground shock-dust ring beneath tracks!
    int act_sd = 0;
    for (auto& d : shock_dust_) {
      if (!d.active) continue;
      d.age_s += dt;
      const double drag = std::exp(-1.85 * dt);
      d.vx *= drag; d.vz *= drag;
      d.vy = d.vy * drag + 0.16 * dt;
      d.x += d.vx * dt; d.y = std::max(0.10, d.y + d.vy * dt); d.z += d.vz * dt;
      if (d.age_s < 4.5) ++act_sd;
      else d.active = false;
    }
    summary_.active_shock_dust = act_sd;

    // Flash decay & progressive soot/scorch buildup around turret ring and crater
    summary_.flash_intensity_01 = std::max(0.0, summary_.flash_intensity_01 * std::exp(-14.0 * dt));
    const double target_scorch = summary_.ammo_cookoff ? 0.92 : (summary_.perforated ? 0.55 : 0.28);
    summary_.scorch_intensity_01 = std::min(target_scorch, summary_.scorch_intensity_01 + 1.4 * dt);
    // Step all flying spall fragments, rivets, ceramic Voronoi shards & ERA plates!
    for (auto& f : fragments_) {
      if (!f.active) continue;
      f.vy -= kGravityF * dt;
      f.x += f.vx * dt; f.y += f.vy * dt; f.z += f.vz * dt;
      f.rx += f.wx * dt; f.ry += f.wy * dt; f.rz += f.wz * dt;
      const double fy = 0.5 * f.sy + 0.01;
      if (f.y < fy) {
        f.y = fy;
        f.vy = -f.vy * 0.26;
        f.vx *= 0.72; f.vz *= 0.72;
        f.wx *= 0.55; f.wy *= 0.55; f.wz *= 0.55;
      }
    }
    // Radiative cooling of molten crater rim
    summary_.peak_temp_c = std::max(85.0, summary_.peak_temp_c * std::exp(-0.35 * dt));
  }

  summary_.sim_time_s = time_s_;
  return summary_;
}

TubeShellMeshData RenaultFtBallistics5Solver::buildDeformedTargetPlateMesh() const {
  TubeShellMeshData out{};
  // 24x24 plastically deformable struck armor plate with 3D punched crater, jagged petaling & molten glow!
  constexpr int kN = 24;
  const double pw = (cfg_.zone == FtTargetZone::CastTurret22mm) ? 0.52 : 0.72;
  const double ph = (cfg_.zone == FtTargetZone::CastTurret22mm) ? 0.44 : 0.62;
  const double cr_r = std::clamp(summary_.crater_diameter_mm * 0.5e-3 * 2.2, 0.028, 0.15);
  const double cr_d = summary_.impacted ? std::clamp(summary_.crater_depth_mm * 1e-3 * 3.8, 0.012, 0.14) : 0.0;
  const double cool = (impact_time_s_ >= 0.0) ? std::exp(-0.75 * std::max(0.0, time_s_ - impact_time_s_)) : 0.0;

  // Orthonormal tangent basis (U, V) on the struck armor plate
  double ux = 0.0, uy = 0.0, uz = 1.0;
  if (cfg_.zone == FtTargetZone::FrontGlacis16mm) { ux = 1.0; uy = 0.0; uz = 0.0; }
  double vx = norm_y_ * uz - norm_z_ * uy;
  double vy = norm_z_ * ux - norm_x_ * uz;
  double vz = norm_x_ * uy - norm_y_ * ux;
  const double vl = std::max(1e-6, std::hypot(vx, std::hypot(vy, vz)));
  vx /= vl; vy /= vl; vz /= vl;

  // Authentic alexeyw/renault-ft-by-code WWI olive-green paint (PAL['olive'] = 0x4a4325)
  const float br = 0.29f, bg = 0.27f, bb = 0.16f;

  for (int iv = 0; iv <= kN; ++iv) {
    const double lv = (-0.5 + static_cast<double>(iv) / static_cast<double>(kN)) * ph;
    for (int iu = 0; iu <= kN; ++iu) {
      const double lu = (-0.5 + static_cast<double>(iu) / static_cast<double>(kN)) * pw;
      const double r = std::hypot(lu, lv);
      const double ang = std::atan2(lv, lu);
      double disp_n = 0.008;  // Proud of underlying solid hull wall
      float glow = 0.0f;
      float bare = 0.0f;
      if (summary_.impacted) {
        // Real 3D inward crater depression + 6-petal jagged lip bulge around rim!
        const double petal = 1.0 + 0.35 * std::cos(ang * 6.0 + 0.5);
        const double r_norm = r / std::max(0.015, cr_r);
        if (r_norm < 1.0) {
          disp_n -= cr_d * (1.0 - r_norm * r_norm) * (summary_.perforated ? 1.45 : 0.85);
          bare = 0.92f;
          glow = static_cast<float>(cool * (0.45 + 0.55 * r_norm));
        } else if (r_norm < 1.85) {
          const double rim = std::exp(-std::pow((r_norm - 1.18) / 0.32, 2.0));
          disp_n += cr_d * 0.42 * rim * petal;
          bare = static_cast<float>(0.80 * rim);
          glow = static_cast<float>(cool * 0.85 * rim);
        }
      }
      const double wx = hit_x_ + ux * lu + vx * lv + norm_x_ * disp_n;
      const double wy = hit_y_ + uy * lu + vy * lv + norm_y_ * disp_n;
      const double wz = hit_z_ + uz * lu + vz * lv + norm_z_ * disp_n;
      out.positions.push_back(static_cast<float>(wx));
      out.positions.push_back(static_cast<float>(wy));
      out.positions.push_back(static_cast<float>(wz));

      // Blend painted WWI olive armor -> bright bare scraped steel -> white-orange incandescent crater rim!
      float r_col = br + (0.76f - br) * bare;
      float g_col = bg + (0.78f - bg) * bare;
      float b_col = bb + (0.80f - bb) * bare;
      if (summary_.impacted && summary_.perforated && r < cr_r * 0.62) {
        // Dark punched-through hole interior
        r_col = 0.06f; g_col = 0.05f; b_col = 0.05f;
      } else if (glow > 0.02f) {
        r_col = std::min(1.0f, r_col + 0.95f * glow);
        g_col = std::min(1.0f, g_col + 0.48f * glow);
        b_col = std::max(0.04f, b_col * (1.0f - 0.7f * glow));
      }
      out.colors.push_back(r_col);
      out.colors.push_back(g_col);
      out.colors.push_back(b_col);
    }
  }

  for (int iv = 0; iv < kN; ++iv) {
    for (int iu = 0; iu < kN; ++iu) {
      const std::uint32_t r0 = static_cast<std::uint32_t>(iv * (kN + 1) + iu);
      const std::uint32_t r1 = r0 + static_cast<std::uint32_t>(kN + 1);
      out.indices.push_back(r0); out.indices.push_back(r1); out.indices.push_back(r0 + 1);
      out.indices.push_back(r0 + 1); out.indices.push_back(r1); out.indices.push_back(r1 + 1);
    }
  }
  return out;
}

TubeShellMeshData RenaultFtBallistics5Solver::buildExitPetalingPlateMesh() const {
  TubeShellMeshData out{};
  if (!summary_.exit_perforated) return out;
  constexpr int kN = 16;
  const double pw = 0.64, ph = 0.54;
  const double cr_r = std::clamp(summary_.crater_diameter_mm * 0.5e-3 * 2.6, 0.045, 0.18);
  const double cool = (impact_time_s_ >= 0.0) ? std::exp(-0.65 * std::max(0.0, time_s_ - impact_time_s_)) : 0.0;

  // Outward-facing blown petals on far left hull wall (x = -0.468, outward normal = (-1, 0, 0))
  for (int iv = 0; iv <= kN; ++iv) {
    const double lv = (-0.5 + static_cast<double>(iv) / static_cast<double>(kN)) * ph;
    for (int iu = 0; iu <= kN; ++iu) {
      const double lu = (-0.5 + static_cast<double>(iu) / static_cast<double>(kN)) * pw;
      const double r = std::hypot(lu, lv);
      const double ang = std::atan2(lv, lu);
      const double r_norm = r / std::max(0.02, cr_r);
      const double petal = 1.0 + 0.52 * std::cos(ang * 5.0 - 0.3);
      double disp_out = 0.008;
      float bare = 0.0f, glow = 0.0f;
      if (r_norm < 0.85) {
        disp_out += 0.13 * (r_norm / 0.85) * petal;  // Torn steel petals flaring OUTWARD!
        bare = 0.95f;
        glow = static_cast<float>(cool * 0.90);
      } else if (r_norm < 1.9) {
        const double lip = std::exp(-std::pow((r_norm - 1.05) / 0.34, 2.0));
        disp_out += 0.14 * lip * petal;
        bare = static_cast<float>(0.85 * lip);
        glow = static_cast<float>(cool * 0.80 * lip);
      }
      out.positions.push_back(static_cast<float>(-hit_x_ - disp_out));
      out.positions.push_back(static_cast<float>(hit_y_ + lv));
      out.positions.push_back(static_cast<float>(hit_z_ + lu));

      float rc = 0.29f + (0.78f - 0.29f) * bare;
      float gc = 0.27f + (0.80f - 0.27f) * bare;
      float bc = 0.16f + (0.82f - 0.16f) * bare;
      if (r_norm < 0.58) {
        rc = 0.04f; gc = 0.04f; bc = 0.04f;  // Torn-open dark exit hole!
      } else if (glow > 0.02f) {
        rc = std::min(1.0f, rc + 0.95f * glow);
        gc = std::min(1.0f, gc + 0.42f * glow);
        bc = std::max(0.04f, bc * (1.0f - 0.7f * glow));
      }
      out.colors.push_back(rc); out.colors.push_back(gc); out.colors.push_back(bc);
    }
  }
  for (int iv = 0; iv < kN; ++iv) {
    for (int iu = 0; iu < kN; ++iu) {
      const std::uint32_t r0 = static_cast<std::uint32_t>(iv * (kN + 1) + iu);
      const std::uint32_t r1 = r0 + static_cast<std::uint32_t>(kN + 1);
      out.indices.push_back(r0); out.indices.push_back(r0 + 1); out.indices.push_back(r1);
      out.indices.push_back(r0 + 1); out.indices.push_back(r1 + 1); out.indices.push_back(r1);
    }
  }
  return out;
}

std::string RenaultFtBallistics5Solver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"sim_time_s\":" << summary_.sim_time_s
    << ",\"impact_v_ms\":" << summary_.impact_velocity_ms
    << ",\"residual_v_ms\":" << summary_.residual_velocity_ms
    << ",\"ke_kj\":" << summary_.kinetic_energy_kj
    << ",\"base_mm\":" << summary_.base_armor_mm
    << ",\"los_mm\":" << summary_.effective_los_mm
    << ",\"pen_mm\":" << summary_.rha_penetration_mm
    << ",\"obliquity_deg\":" << summary_.total_obliquity_deg
    << ",\"crater_depth_mm\":" << summary_.crater_depth_mm
    << ",\"crater_diam_mm\":" << summary_.crater_diameter_mm
    << ",\"peak_temp_c\":" << summary_.peak_temp_c
    << ",\"hull_heave_mm\":" << (summary_.hull_heave_m * 1e3)
    << ",\"hull_roll_deg\":" << (summary_.hull_roll_rad * 180.0 / kPiF)
    << ",\"rivets_popped\":" << summary_.popped_rivets
    << ",\"spall_count\":" << summary_.spall_fragments
    << ",\"ceramic_shattered\":" << summary_.shattered_ceramic_tiles
    << ",\"shock_dust\":" << summary_.active_shock_dust
    << ",\"perforated\":" << (summary_.perforated ? "true" : "false")
    << ",\"exit_perforated\":" << (summary_.exit_perforated ? "true" : "false")
    << ",\"ricocheted\":" << (summary_.ricocheted ? "true" : "false")
    << ",\"era_detonated\":" << (summary_.era_detonated ? "true" : "false")
    << ",\"ammo_cookoff\":" << (summary_.ammo_cookoff ? "true" : "false")
    << ",\"turret_popped\":" << (summary_.turret_popped ? "true" : "false")
    << ",\"outcome\":\"" << summary_.outcome << "\"}";
  return o.str();
}

}  // namespace ms
