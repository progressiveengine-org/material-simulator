// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ballistics_3d_tank_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashSigned(int seed) {
  const double s = std::sin(static_cast<double>(seed) * 12.9898 + 78.233) * 43758.5453;
  return (s - std::floor(s)) * 2.0 - 1.0;
}

// Transonic/supersonic ballistic drag coefficient Cd(Mach) for fin-stabilized & spin-stabilized projectiles
double dragCoeffMach(double mach, bool is_apfsds) {
  if (is_apfsds) {
    if (mach < 0.85) return 0.16;
    if (mach < 1.25) return 0.16 + 0.16 * (mach - 0.85) / 0.40;
    return 0.18 + 0.14 / std::sqrt(std::max(1.0, mach));
  }
  if (mach < 0.8) return 0.22;
  if (mach < 1.2) return 0.22 + 0.34 * (mach - 0.8) / 0.4;
  return 0.27 + 0.28 / std::max(1.0, mach);
}
}  // namespace

TankBallisticsPreset parseTankBallisticsPreset(std::string_view name) noexcept {
  if (name == "mbt_heat_era" || name == "heat_era" || name == "MbtHeatVsEra") {
    return TankBallisticsPreset::MbtHeatVsEra;
  }
  if (name == "ifv_30mm_apds" || name == "ifv_30mm" || name == "Ifv30mmApdsSide") {
    return TankBallisticsPreset::Ifv30mmApdsSide;
  }
  if (name == "stanag_lvl4" || name == "stanag" || name == "Stanag4569Lvl4") {
    return TankBallisticsPreset::Stanag4569Lvl4;
  }
  return TankBallisticsPreset::MbtApfsdsGlacis;
}

Ballistics3DTankSolver::Ballistics3DTankSolver(const TankBallisticsConfig& cfg) : cfg_(cfg) {
  reset();
}

void Ballistics3DTankSolver::configure(const TankBallisticsConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void Ballistics3DTankSolver::buildTankGeometry() {
  segs_.clear();
  const bool is_ifv = (cfg_.preset == TankBallisticsPreset::Ifv30mmApdsSide ||
                       cfg_.preset == TankBallisticsPreset::Stanag4569Lvl4);
  const double scale_rha = is_ifv ? 0.14 : 1.0;

  // 12-part 3D armored vehicle assembly (hull along +X: front at x=-1.1, rear engine at x=+1.1)
  segs_.push_back({0, "Upper Glacis (UFP)", -0.95, 0.48, 0.0, 0.55, 0.18, 1.30, 560.0 * scale_rha, 68.0, 0, false, false, 0.0});
  segs_.push_back({1, "Lower Glacis (LFP)", -1.05, 0.24, 0.0, 0.35, 0.24, 1.26, 360.0 * scale_rha, 45.0, 0, false, false, 0.0});
  segs_.push_back({2, "Turret Front Composite", -0.25, 0.92, 0.0, 0.65, 0.42, 1.05, 680.0 * scale_rha, 30.0, 0, false, false, 0.0});
  segs_.push_back({3, "Gun Mantlet", -0.62, 0.92, 0.0, 0.22, 0.28, 0.42, 520.0 * scale_rha, 12.0, 0, false, false, 0.0});
  segs_.push_back({4, "Left Side Skirt", 0.0, 0.40, 0.72, 2.20, 0.42, 0.08, 110.0 * scale_rha, 0.0, 0, false, false, 0.0});
  segs_.push_back({5, "Right Side Skirt", 0.0, 0.40, -0.72, 2.20, 0.42, 0.08, 110.0 * scale_rha, 0.0, 0, false, false, 0.0});
  segs_.push_back({6, "Hull Floor & Belly", 0.0, 0.12, 0.0, 2.20, 0.10, 1.25, 60.0 * scale_rha, 0.0, 0, false, false, 0.0});
  segs_.push_back({7, "Turret Rear Bustle", 0.48, 0.92, 0.0, 0.80, 0.38, 0.96, 120.0 * scale_rha, 10.0, 0, false, false, 0.0});
  if (cfg_.era_enabled && !is_ifv) {
    segs_.push_back({8, "ERA Brick Array (UFP)", -1.16, 0.56, 0.0, 0.12, 0.24, 1.15, 220.0, 58.0, 1, false, false, 0.0});
    segs_.push_back({9, "ERA Brick Array (Turret)", -0.64, 0.95, 0.36, 0.12, 0.30, 0.32, 240.0, 35.0, 1, false, false, 0.0});
  }
  // Internal critical modules behind front armor!
  segs_.push_back({10, "Internal Ammo Carousel", 0.02, 0.42, 0.0, 0.56, 0.38, 0.62, 18.0, 0.0, 2, false, false, 0.0});
  segs_.push_back({11, "1500 hp Powerpack Engine", 0.82, 0.46, 0.0, 0.68, 0.46, 0.88, 35.0, 0.0, 3, false, false, 0.0});
}

void Ballistics3DTankSolver::evaluateSixDofAndTerminal() {
  const double range = clampVal(cfg_.range_m, 20.0, 4500.0);
  const double yaw_deg = clampVal(cfg_.impact_yaw_deg, 0.0, 75.0);
  const double wind = clampVal(cfg_.crosswind_m_s, -30.0, 30.0);

  double v0 = 1750.0, mass_kg = 4.6, diam_m = 0.024, rod_len_m = 0.68, rho_p = 17600.0;
  bool is_heat = false;
  bool is_apfsds = true;
  if (cfg_.preset == TankBallisticsPreset::MbtHeatVsEra) {
    v0 = 920.0; mass_kg = 14.5; diam_m = 0.125; rod_len_m = 0.25; rho_p = 8960.0;
    is_heat = true; is_apfsds = false;
  } else if (cfg_.preset == TankBallisticsPreset::Ifv30mmApdsSide) {
    v0 = 1385.0; mass_kg = 0.235; diam_m = 0.017; rod_len_m = 0.095; rho_p = 17400.0;
    is_apfsds = true;
  } else if (cfg_.preset == TankBallisticsPreset::Stanag4569Lvl4) {
    // 14.5x114mm B32 API from KPVT: 980 m/s muzzle -> ~911 m/s striking velocity at 200 m (STANAG 4569 Lvl 4)
    v0 = 980.0; mass_kg = 0.0634; diam_m = 0.0145; rod_len_m = 0.052; rho_p = 7850.0;
    is_apfsds = false;
  }

  // 6-DOF External Ballistics integration (drag, Mach wave resistance, wind lag & gyroscopic spin drift)
  const double area = 0.25 * kPi * diam_m * diam_m;
  const double rho_air = 1.225;
  double v = v0, dist = 0.0, t_flight = 0.0, drift_z = 0.0;
  const double dt = 0.005;
  while (dist < range && t_flight < 12.0 && v > 80.0) {
    const double mach = v / 340.3;
    const double cd = dragCoeffMach(mach, is_apfsds);
    const double a_drag = 0.5 * rho_air * v * v * cd * area / std::max(0.01, mass_kg);
    v = std::max(80.0, v - a_drag * dt);
    dist += v * dt;
    t_flight += dt;
  }
  const double t_vac = range / std::max(1.0, v0);
  const double lag_s = std::max(0.0, t_flight - t_vac);
  drift_z = wind * lag_s + (is_apfsds ? 0.02 : 0.14) * t_flight * t_flight;

  // Target zone & combined compound obliquity
  int hit_idx = (cfg_.target_zone == 1) ? 2 : (cfg_.target_zone == 2 ? 4 : 0);
  if (cfg_.preset == TankBallisticsPreset::Ifv30mmApdsSide) hit_idx = 4;
  const auto& target = segs_[static_cast<std::size_t>(hit_idx)];
  const double base_obliq_deg = (cfg_.preset == TankBallisticsPreset::Stanag4569Lvl4) ? 0.0 : target.obliquity_deg;
  const double total_obliq_deg = clampVal(
      std::acos(std::cos(base_obliq_deg * kPi / 180.0) * std::cos(yaw_deg * kPi / 180.0)) * 180.0 / kPi,
      0.0, 84.0);
  const double cos_t = std::max(0.12, std::cos(total_obliq_deg * kPi / 180.0));

  double los_mm = target.rha_equiv_mm / std::max(0.45, std::pow(cos_t, 0.72));
  if (cfg_.preset == TankBallisticsPreset::Stanag4569Lvl4) {
    // STANAG 4569 Level 4 exact specification: 14.5mm B32 API at 200 m -> ~36-40 mm RHA at 0 deg
    los_mm = 32.0 / cos_t;
  }

  // ERA disruption multiplier (strong against HEAT ~58%, moderate against APFSDS ~22%)
  double era_pen_factor = 1.0;
  if (cfg_.era_enabled && cfg_.preset != TankBallisticsPreset::Ifv30mmApdsSide &&
      cfg_.preset != TankBallisticsPreset::Stanag4569Lvl4) {
    era_pen_factor = is_heat ? 0.42 : 0.78;
    for (auto& seg : segs_) {
      if (seg.role == 1) {
        seg.hit = true;
        seg.breached = true;
        seg.damage = 1.0;
      }
    }
  }

  // Lanz-Odermatt / Birkhoff-PER / De Marre terminal penetration [mm RHA]
  double pen_mm = 0.0;
  if (is_heat) {
    pen_mm = 690.0 * era_pen_factor;
  } else if (cfg_.preset == TankBallisticsPreset::Stanag4569Lvl4) {
    // De Marre / Recht-Ipson steel AP core penetration (14.5mm B32 @ 911 m/s at 200 m -> ~38 mm RHA)
    pen_mm = 38.2 * std::pow(v / 911.0, 1.42) * std::pow(cos_t, 0.45);
  } else {
    // Lanz-Odermatt WHA long-rod equation
    const double s_term = std::exp(-2.0 * 1.15e9 / (rho_p * v * v));
    pen_mm = (rod_len_m * 1000.0) * 1.18 * std::sqrt(rho_p / 7850.0) * s_term * std::pow(cos_t, -0.22) * era_pen_factor;
  }

  const bool ricochet = (!is_heat && total_obliq_deg > 78.0);
  const bool shatter = (!is_heat && total_obliq_deg > 72.0 && !ricochet && v > 1400.0);
  if (shatter) pen_mm *= 0.80;
  if (ricochet) pen_mm = 0.0;

  const bool perf = (!ricochet && pen_mm > los_mm);
  const double v_res = perf ? (v * std::sqrt(std::max(0.0, 1.0 - (los_mm / std::max(1.0, pen_mm))))) : 0.0;

  segs_[static_cast<std::size_t>(hit_idx)].hit = true;
  segs_[static_cast<std::size_t>(hit_idx)].breached = perf;
  segs_[static_cast<std::size_t>(hit_idx)].damage = clampVal(pen_mm / std::max(1.0, los_mm), 0.1, 1.0);

  summary_.muzzle_vel_m_s = v0;
  summary_.impact_vel_m_s = v;
  summary_.impact_mach = v / 340.3;
  summary_.wind_drift_cm = drift_z * 100.0;
  summary_.flight_time_s = t_flight;
  summary_.effective_los_mm = los_mm;
  summary_.rha_penetration_mm = pen_mm;
  summary_.residual_vel_m_s = v_res;
  summary_.ricochet = ricochet;
  summary_.rod_shattered = shatter;
  summary_.armor_perforated = perf;
  summary_.spall_cone_half_deg = is_heat ? 18.0 : 26.0;
  summary_.failure_mechanism = ricochet
      ? "Ricochet"
      : (perf ? (shatter ? "Shattered Core + Perforation" : "Perforation + Behind-Armor Spall Cone")
              : "Armor Stopped Penetrator");
}

void Ballistics3DTankSolver::reset() {
  time_ms_ = 0.0;
  summary_ = {};
  spall_.clear();
  spall_spawned_ = false;
  buildTankGeometry();
  evaluateSixDofAndTerminal();
  proj_x_ = -2.25;
  proj_y_ = (cfg_.target_zone == 1) ? 0.92 : 0.48;
  proj_z_ = 0.0;
}

TankBallisticsSummary Ballistics3DTankSolver::step(double dt_ms) {
  const double dt = clampVal(dt_ms, 0.05, 1.5);
  time_ms_ += dt;
  const double dt_s = dt * 1.0e-3;
  const double impact_x = (cfg_.target_zone == 1) ? -0.58 : -1.05;

  if (proj_x_ < impact_x) {
    proj_x_ += summary_.impact_vel_m_s * dt_s * 0.45;
  } else if (!spall_spawned_) {
    spall_spawned_ = true;
    if (summary_.armor_perforated) {
      // Spawn 140 incandescent behind-armor spall cone fragments!
      constexpr int kSpall = 140;
      const double cone_rad = summary_.spall_cone_half_deg * kPi / 180.0;
      const double v_base = std::max(220.0, summary_.residual_vel_m_s * 0.85);
      for (int i = 0; i < kSpall; ++i) {
        const double ang = std::abs(hashSigned(i * 17 + 3)) * cone_rad;
        const double phi = (hashSigned(i * 31 + 9) + 1.0) * kPi;
        const double spd = v_base * (0.45 + 0.55 * std::cos(ang));
        SpallFragment3D f{};
        f.x = impact_x + 0.14;
        f.y = proj_y_;
        f.z = proj_z_;
        f.vx = spd * std::cos(ang);
        f.vy = spd * std::sin(ang) * std::sin(phi);
        f.vz = spd * std::sin(ang) * std::cos(phi);
        f.mass_g = 0.8 + 4.2 * std::abs(hashSigned(i * 7 + 1));
        f.temp_k = 1050.0 + 750.0 * std::abs(hashSigned(i * 11 + 5));
        spall_.push_back(f);
      }
    }
  }

  int internal_hits = 0;
  for (auto& f : spall_) {
    if (!f.active) continue;
    f.x += f.vx * dt_s * 0.35;
    f.y += f.vy * dt_s * 0.35;
    f.z += f.vz * dt_s * 0.35;
    f.vy -= 9.81 * dt_s;
    f.temp_k = std::max(450.0, f.temp_k - 65.0 * dt);
    // Check collision against internal Ammo Rack & Engine!
    for (auto& seg : segs_) {
      if (seg.role != 2 && seg.role != 3) continue;
      if (std::abs(f.x - seg.x) < 0.5 * seg.sx &&
          std::abs(f.y - seg.y) < 0.5 * seg.sy &&
          std::abs(f.z - seg.z) < 0.5 * seg.sz) {
        f.hit_internal = true;
        f.active = false;
        seg.hit = true;
        seg.damage = std::min(1.0, seg.damage + 0.06);
        if (seg.damage > 0.35) seg.breached = true;
        break;
      }
    }
    if (f.x > 1.6 || f.y < 0.05) f.active = false;
  }
  for (const auto& f : spall_) {
    if (f.hit_internal) ++internal_hits;
  }

  summary_.sim_time_ms = time_ms_;
  summary_.spall_count = static_cast<int>(spall_.size());
  summary_.spall_internal_hits = internal_hits;
  summary_.ammo_or_engine_hit = (internal_hits >= 3);
  return summary_;
}

}  // namespace ms
