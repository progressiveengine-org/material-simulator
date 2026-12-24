// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/tank_xray_ballistics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

TankAmmoType parseTankAmmoType(std::string_view name) noexcept {
  if (name == "dm63" || name == "wha") return TankAmmoType::Apfsds120Dm63;
  if (name == "heat" || name == "3bk29") return TankAmmoType::Heat125Bk29;
  if (name == "atgm" || name == "tandem") return TankAmmoType::Atgm152Tandem;
  if (name == "he" || name == "hefrag") return TankAmmoType::HeFrag125Of26;
  if (name == "hesh") return TankAmmoType::Hesh120L31;
  return TankAmmoType::Apfsds120M829A4Du;
}

TankHitZone parseTankHitZone(std::string_view name) noexcept {
  if (name == "lfp" || name == "lower") return TankHitZone::LowerGlacisLfp;
  if (name == "turret" || name == "cheek") return TankHitZone::TurretCheekComposite;
  if (name == "side" || name == "skirt") return TankHitZone::SideHullEraSkirt;
  if (name == "roof" || name == "top") return TankHitZone::TurretRoofTopAttack;
  return TankHitZone::UpperGlacisUfp;
}

double TankXrayBallistics3DSolver::analyticalRechtIpsonResidualVel(
    double v_impact_m_s, double v50_m_s, double a_coeff, double p_exp) noexcept {
  if (v_impact_m_s <= v50_m_s) return 0.0;
  const double p = std::clamp(p_exp, 1.2, 3.0);
  return std::clamp(a_coeff, 0.2, 1.0) * std::pow(std::pow(v_impact_m_s, p) - std::pow(v50_m_s, p), 1.0 / p);
}

TankXrayBallistics3DSolver::TankXrayBallistics3DSolver(const TankXrayConfig& cfg) {
  configure(cfg);
}

void TankXrayBallistics3DSolver::configure(const TankXrayConfig& cfg) {
  cfg_ = cfg;
  cfg_.range_m = std::clamp(cfg_.range_m, 100.0, 4000.0);
  cfg_.azimuth_deg = std::clamp(cfg_.azimuth_deg, -90.0, 90.0);
  reset();
}

void TankXrayBallistics3DSolver::reset() {
  time_us_ = 0.0;
  impacted_ = false;
  spall_rays_.clear();
  summary_ = {};
  buildTankGeometry();
  computeBallisticBudget();
}

void TankXrayBallistics3DSolver::buildTankGeometry() {
  modules_.clear();
  // External armor shells (rendered translucent in X-Ray mode!)
  modules_.push_back({"Upper Glacis Composite (UFP)", 0, -1.65, 0.78, 0.0, 0.72, 0.45, 1.72, 580.0, 1.0, 32.0, false, false});
  modules_.push_back({"Lower Glacis Plate (LFP)",     0, -1.78, 0.36, 0.0, 0.48, 0.32, 1.68, 320.0, 1.0, 32.0, false, false});
  modules_.push_back({"Turret Composite Cheeks",      0, -0.35, 1.48, 0.0, 1.45, 0.56, 1.54, 710.0, 1.0, 35.0, false, false});
  modules_.push_back({"Side Hull & Composite Skirt",  0,  0.10, 0.65, 0.92, 3.10, 0.58, 0.16, 165.0, 1.0, 32.0, false, false});
  modules_.push_back({"Turret Roof Armor",            0, -0.20, 1.80, 0.0, 1.55, 0.12, 1.40, 85.0,  1.0, 32.0, false, false});

  // Relikt / Kontakt-5 ERA bricks on UFP & side skirt
  if (cfg_.era_enabled) {
    modules_.push_back({"ERA Glacis Block #1", 5, -2.02, 0.84, -0.45, 0.14, 0.34, 0.68, 180.0, 1.0, 30.0, false, false});
    modules_.push_back({"ERA Glacis Block #2", 5, -2.02, 0.84,  0.45, 0.14, 0.34, 0.68, 180.0, 1.0, 30.0, false, false});
    modules_.push_back({"ERA Side Panel",      5, -0.40, 0.72,  1.04, 1.45, 0.42, 0.12, 160.0, 1.0, 30.0, false, false});
  }

  // Internal lethal modules (glow vividly inside X-Ray silhouette!)
  modules_.push_back({"Driver Station",             4, -1.05, 0.68,  0.00, 0.55, 0.48, 0.58, 20.0, 1.0, 37.0, false, false});
  modules_.push_back({"Autoloader Ammo Carousel",   1, -0.18, 0.54,  0.00, 1.02, 0.42, 1.02, 35.0, 1.0, 30.0, false, false});
  modules_.push_back({"Gunner & Commander Crew",    4, -0.22, 1.25,  0.22, 0.76, 0.52, 0.84, 20.0, 1.0, 37.0, false, false});
  modules_.push_back({"V12 Diesel Powerpack",       2,  1.25, 0.72,  0.00, 1.15, 0.64, 1.12, 95.0, 1.0, 92.0, false, false});
  modules_.push_back({"Internal Diesel Fuel Cell",  3, -0.95, 0.55, -0.64, 0.78, 0.44, 0.34, 15.0, 1.0, 34.0, false, false});
}

void TankXrayBallistics3DSolver::computeBallisticBudget() {
  double v0 = 1670.0;
  double drag_drop_per_km = 55.0;
  double pen_0m_rha = 790.0;
  bool is_chemical = false;
  bool is_tandem = false;

  switch (cfg_.ammo) {
    case TankAmmoType::Apfsds120Dm63:
      v0 = 1750.0; drag_drop_per_km = 62.0; pen_0m_rha = 650.0; break;
    case TankAmmoType::Apfsds120M829A4Du:
      v0 = 1670.0; drag_drop_per_km = 48.0; pen_0m_rha = 790.0; break;
    case TankAmmoType::Heat125Bk29:
      v0 = 915.0; drag_drop_per_km = 22.0; pen_0m_rha = 680.0; is_chemical = true; break;
    case TankAmmoType::Atgm152Tandem:
      v0 = 320.0; drag_drop_per_km = 0.0;  pen_0m_rha = 1150.0; is_chemical = true; is_tandem = true; break;
    case TankAmmoType::HeFrag125Of26:
      v0 = 850.0; drag_drop_per_km = 75.0; pen_0m_rha = 65.0; is_chemical = true; break;
    case TankAmmoType::Hesh120L31:
      v0 = 670.0; drag_drop_per_km = 65.0; pen_0m_rha = 180.0; is_chemical = true; break;
  }

  const double km = cfg_.range_m * 0.001;
  const double v_imp = std::max(120.0, v0 - drag_drop_per_km * km);
  const double ke_scale = is_chemical ? 1.0 : std::pow(v_imp / v0, 1.65);
  const double pen_cap = pen_0m_rha * ke_scale;

  // Target zone base RHA & geometry coordinates
  double base_rha = 580.0;
  double era_bonus = 0.0;
  switch (cfg_.target_zone) {
    case TankHitZone::UpperGlacisUfp:
      base_rha = 580.0; era_bonus = is_chemical ? (is_tandem ? 60.0 : 380.0) : 140.0;
      impact_point_x_ = -1.65; impact_point_y_ = 0.78; impact_point_z_ = 0.0; break;
    case TankHitZone::LowerGlacisLfp:
      base_rha = 320.0; era_bonus = 0.0;
      impact_point_x_ = -1.78; impact_point_y_ = 0.36; impact_point_z_ = 0.0; break;
    case TankHitZone::TurretCheekComposite:
      base_rha = 710.0; era_bonus = is_chemical ? (is_tandem ? 80.0 : 350.0) : 110.0;
      impact_point_x_ = -0.95; impact_point_y_ = 1.48; impact_point_z_ = 0.25; break;
    case TankHitZone::SideHullEraSkirt:
      base_rha = 165.0; era_bonus = is_chemical ? (is_tandem ? 50.0 : 320.0) : 85.0;
      impact_point_x_ = -0.25; impact_point_y_ = 0.68; impact_point_z_ = 0.92; break;
    case TankHitZone::TurretRoofTopAttack:
      base_rha = 85.0; era_bonus = 0.0;
      impact_point_x_ = -0.20; impact_point_y_ = 1.80; impact_point_z_ = 0.0; break;
  }

  const double az_rad = std::abs(cfg_.azimuth_deg) * (3.14159265358979323846 / 180.0);
  const double los_mult = (cfg_.target_zone == TankHitZone::SideHullEraSkirt)
      ? (1.0 / std::max(0.45, std::sin(std::max(0.35, az_rad))))
      : (1.0 / std::max(0.55, std::cos(az_rad)));
  const double eff_rha = base_rha * los_mult + (cfg_.era_enabled ? era_bonus : 0.0);

  summary_.muzzle_vel_m_s = v0;
  summary_.impact_vel_m_s = v_imp;
  summary_.effective_armor_rha_mm = eff_rha;
  summary_.penetration_cap_rha_mm = pen_cap;
  summary_.proj_x = impact_point_x_ - 1.9;
  summary_.proj_y = (cfg_.target_zone == TankHitZone::TurretRoofTopAttack) ? 3.2 : (impact_point_y_ + 0.08);
  summary_.proj_z = impact_point_z_;
}

TankXraySummary TankXrayBallistics3DSolver::step(double dt_us) {
  const double dt = std::clamp(dt_us, 5.0, 120.0);
  time_us_ += dt;
  const double dt_s = dt * 1.0e-6;
  const double vis_dt = dt * 0.00055;  // scaled 10,000 fps playback speed

  double impulse = 0.0;
  if (!impacted_) {
    if (cfg_.target_zone == TankHitZone::TurretRoofTopAttack) {
      summary_.proj_y = std::max(impact_point_y_, summary_.proj_y - 4.2 * vis_dt);
      if (summary_.proj_y <= impact_point_y_ + 0.02) impacted_ = true;
    } else {
      summary_.proj_x = std::min(impact_point_x_, summary_.proj_x + 4.8 * vis_dt);
      if (summary_.proj_x >= impact_point_x_ - 0.02) impacted_ = true;
    }

    if (impacted_) {
      impulse = 1.0;
      const bool perf = (summary_.penetration_cap_rha_mm > summary_.effective_armor_rha_mm) ||
                        (cfg_.ammo == TankAmmoType::Hesh120L31 && summary_.effective_armor_rha_mm < 280.0);
      summary_.armor_perforated = perf;
      summary_.era_triggered = cfg_.era_enabled &&
                               (cfg_.target_zone == TankHitZone::UpperGlacisUfp ||
                                cfg_.target_zone == TankHitZone::SideHullEraSkirt ||
                                cfg_.target_zone == TankHitZone::TurretCheekComposite);

      // Recht-Ipson ballistic residual velocity
      const double v50 = summary_.impact_vel_m_s *
                         std::sqrt(std::clamp(summary_.effective_armor_rha_mm / std::max(1.0, summary_.penetration_cap_rha_mm), 0.1, 2.5));
      summary_.residual_vel_m_s = perf ? analyticalRechtIpsonResidualVel(summary_.impact_vel_m_s, v50) : 0.0;
      summary_.spall_cone_deg = perf ? std::clamp(22.0 + 0.024 * summary_.residual_vel_m_s, 18.0, 58.0) : 0.0;

      // Damage ERA & struck armor plate
      for (auto& m : modules_) {
        if (m.kind == 5 && summary_.era_triggered) {
          m.hit = true; m.destroyed = true; m.health_01 = 0.0; m.temp_c = 1450.0;
        }
      }

      if (perf) {
        // Spawn 48 high-temperature behind-armor spall rays tearing into internal modules!
        spall_rays_.clear();
        spall_rays_.reserve(48);
        const double cone_rad = summary_.spall_cone_deg * (3.1415926535 / 180.0);
        for (int i = 0; i < 48; ++i) {
          const double phi = static_cast<double>(i) * 2.3999632;
          const double r_ang = cone_rad * (0.15 + 0.85 * (static_cast<double>(i) / 48.0));
          TankSpallRay3D sp{};
          sp.x = impact_point_x_ + 0.12;
          sp.y = impact_point_y_;
          sp.z = impact_point_z_;
          const double spd = 3.2 + 2.4 * (1.0 - r_ang / std::max(0.2, cone_rad));
          if (cfg_.target_zone == TankHitZone::TurretRoofTopAttack) {
            sp.vx = spd * std::sin(r_ang) * std::cos(phi);
            sp.vy = -spd * std::cos(r_ang);
            sp.vz = spd * std::sin(r_ang) * std::sin(phi);
          } else {
            sp.vx = spd * std::cos(r_ang);
            sp.vy = spd * std::sin(r_ang) * std::sin(phi);
            sp.vz = spd * std::sin(r_ang) * std::cos(phi);
          }
          sp.temp_k = 1100.0 + 950.0 * (static_cast<double>(i % 7) / 6.0);
          sp.active = true;
          spall_rays_.push_back(sp);
        }
      }
    }
  } else {
    // Advance behind-armor spall cloud & hit internal modules
    int damaged = 0;
    for (auto& sp : spall_rays_) {
      if (!sp.active) continue;
      sp.x += sp.vx * vis_dt;
      sp.y += sp.vy * vis_dt;
      sp.z += sp.vz * vis_dt;
      sp.temp_k = std::max(550.0, sp.temp_k - 650.0 * vis_dt);
      if (sp.x > 2.2 || sp.y < 0.05 || std::abs(sp.z) > 1.3) sp.active = false;
      for (auto& m : modules_) {
        if (m.kind == 0 || m.kind == 5) continue;
        if (std::abs(sp.x - m.x) <= 0.65 * m.sx &&
            std::abs(sp.y - m.y) <= 0.65 * m.sy &&
            std::abs(sp.z - m.z) <= 0.65 * m.sz) {
          m.hit = true;
          m.health_01 = std::max(0.0, m.health_01 - 0.14);
          m.temp_c = std::min(1800.0, m.temp_c + 120.0);
          if (m.health_01 <= 0.25) m.destroyed = true;
          if (m.kind == 1 && m.health_01 <= 0.35) summary_.ammo_cookoff = true;
        }
      }
    }
    for (const auto& m : modules_) {
      if (m.kind >= 1 && m.kind <= 4 && m.hit) ++damaged;
    }
    summary_.modules_damaged = damaged;
    if (summary_.ammo_cookoff) {
      summary_.turret_lift_m = std::min(1.65, summary_.turret_lift_m + 2.4 * vis_dt);
    }
    if (summary_.armor_perforated) {
      summary_.proj_x = std::min(2.1, summary_.proj_x + (summary_.residual_vel_m_s * dt_s * 1.4 + 1.8 * vis_dt));
    }
  }

  summary_.sim_time_us = time_us_;
  summary_.active_spall_rays = static_cast<int>(spall_rays_.size());
  summary_.fracture_impulse = impulse;
  summary_.modal_freq_hz = summary_.armor_perforated ? 620.0 : 390.0;
  if (!impacted_) {
    summary_.status = "EXTERNAL BALLISTICS APPROACH";
  } else if (summary_.ammo_cookoff) {
    summary_.status = "PENETRATION -> AMMO CAROUSEL COOK-OFF!";
  } else if (summary_.armor_perforated) {
    summary_.status = "ARMOR PERFORATED — BEHIND-ARMOR SPALL CONE";
  } else {
    summary_.status = "ARMOR DEFEATED PROJECTILE (NO PENETRATION)";
  }
  return summary_;
}

std::string TankXrayBallistics3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"time_us\":%.0f,\"v_impact_m_s\":%.0f,\"eff_rha_mm\":%.0f,\"pen_rha_mm\":%.0f,"
      "\"v_res_m_s\":%.0f,\"spall_deg\":%.1f,\"spall_rays\":%d,\"modules_hit\":%d,"
      "\"era_triggered\":%s,\"perforated\":%s,\"ammo_cookoff\":%s,\"turret_lift_m\":%.2f,"
      "\"modal_freq_hz\":%.1f,\"fracture_impulse\":%.3f,\"status\":\"%s\"}",
      summary_.sim_time_us,
      summary_.impact_vel_m_s,
      summary_.effective_armor_rha_mm,
      summary_.penetration_cap_rha_mm,
      summary_.residual_vel_m_s,
      summary_.spall_cone_deg,
      summary_.active_spall_rays,
      summary_.modules_damaged,
      summary_.era_triggered ? "true" : "false",
      summary_.armor_perforated ? "true" : "false",
      summary_.ammo_cookoff ? "true" : "false",
      summary_.turret_lift_m,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
