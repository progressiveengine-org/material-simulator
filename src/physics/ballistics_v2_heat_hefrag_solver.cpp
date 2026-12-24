// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ballistics_v2_heat_hefrag_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

OrdnanceModeV2 parseOrdnanceModeV2(std::string_view name) noexcept {
  if (name == "he_frag" || name == "hefrag" || name == "frag") return OrdnanceModeV2::HeFragWarhead;
  if (name == "composite_v50" || name == "v50" || name == "armor_stack") return OrdnanceModeV2::CompositeArmorV50;
  return OrdnanceModeV2::HeatShapedCharge;
}

BallisticsV2HeatHeFragSolver::BallisticsV2HeatHeFragSolver(const BallisticsV2Config& cfg) : cfg_(cfg) {
  configure(cfg);
}

void BallisticsV2HeatHeFragSolver::configure(const BallisticsV2Config& cfg) {
  cfg_ = cfg;
  cfg_.caliber_mm = std::clamp(cfg_.caliber_mm, 30.0, 200.0);
  cfg_.cone_half_angle_deg = std::clamp(cfg_.cone_half_angle_deg, 15.0, 40.0);
  cfg_.standoff_calibers = std::clamp(cfg_.standoff_calibers, 0.5, 14.0);
  cfg_.charge_mass_kg = std::clamp(cfg_.charge_mass_kg, 0.2, 30.0);
  cfg_.casing_mass_kg = std::clamp(cfg_.casing_mass_kg, 0.5, 60.0);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 75.0);
  cfg_.target_distance_m = std::clamp(cfg_.target_distance_m, 1.0, 25.0);
  reset();
}

void BallisticsV2HeatHeFragSolver::buildArmorStack() {
  layers_.clear();
  if (cfg_.enable_era_blocks) {
    layers_.push_back({"ERA Kontakt/Relikt Flyer", 45.0, 4400.0, 750.0, false, true, false, 0.52});
    layers_.push_back({"Air Spaced Gap", 60.0, 1.225, 0.0, false, false, true, 0.0});
  }
  layers_.push_back({"B4C / SiC Ceramic NERA", 75.0, 3160.0, 3900.0, true, false, false, 0.0});
  layers_.push_back({"RHA Rolled Steel Hull", 260.0, 7850.0, 950.0, false, false, false, 0.0});
  layers_.push_back({"UHMWPE Spall Liner", 30.0, 970.0, 2600.0, false, false, false, 0.0});
}

void BallisticsV2HeatHeFragSolver::evaluateAnalyticalModels() {
  constexpr double kPi = std::numbers::pi;
  const double alpha = cfg_.cone_half_angle_deg * (kPi / 180.0);
  const double obliq = cfg_.obliquity_deg * (kPi / 180.0);
  const double cos_ob = std::max(0.25, std::cos(obliq));

  // 1. Birkhoff-Pugh-Eichelberger-Rostoker (PER) Shaped-Charge Hydrodynamic Jet Theory
  // Detonation speed D (Octol/Comp-B ~ 8650 m/s), Gurney sqrt(2E) ~ 2850 m/s, thin Cu liner C/M ~ 3.2
  constexpr double kDetVel = 8650.0;
  constexpr double kGurney2E = 2850.0;
  const double v_collapse = kGurney2E * 0.95;  // Thin copper liner wall collapse speed V0 (~2707 m/s)
  const double delta_rad = 2.0 * std::asin(std::clamp(v_collapse / (2.0 * kDetVel), 0.02, 0.45));
  const double beta = alpha + delta_rad;
  // Classic Birkhoff-PER jet tip & slug velocities:
  //   V_j = V0 * csc(beta/2) * cos(alpha + delta/2 - beta/2)
  const double v_jet_tip = v_collapse * (1.0 / std::max(0.12, std::sin(0.5 * beta))) *
                           std::cos(alpha + 0.5 * delta_rad - 0.5 * beta);
  const double v_slug = v_collapse * std::sin(0.5 * beta) / std::max(0.12, std::cos(0.5 * beta));

  // Optimal standoff curve (peaks around 4.5-6.0 CD, decays past breakup standoff)
  const double cd = cfg_.standoff_calibers;
  const double standoff_eff = std::exp(-0.045 * (cd - 5.2) * (cd - 5.2)) * (0.45 + 0.55 * std::min(1.0, cd / 2.2));
  // Effective jet length L_j ~ 3.4 * caliber * standoff_eff; hydrodynamic ratio sqrt(rho_Cu / rho_RHA)
  constexpr double kRhoCu = 8960.0;
  constexpr double kRhoRha = 7850.0;
  const double hydro_factor = std::sqrt(kRhoCu / kRhoRha);
  // Tate-Alekseevskii strength correction (Y_t / (0.5 * rho_j * v_j^2))
  const double dyn_p = 0.5 * kRhoCu * v_jet_tip * v_jet_tip;
  const double tate_corr = std::clamp(1.0 - (2.2e9 / std::max(1.0e9, dyn_p)), 0.55, 0.98);
  double raw_pen_mm = 4.65 * cfg_.caliber_mm * hydro_factor * standoff_eff * tate_corr;

  // Compute effective LOS armor thickness & ERA jet disruption
  double los_rha_mm = 0.0;
  double era_red = 0.0;
  for (const auto& ly : layers_) {
    if (ly.is_air_gap) continue;
    const double t_los = ly.thickness_mm / cos_ob;
    if (ly.is_era) {
      era_red = std::min(0.75, era_red + ly.era_disruption * (1.0 + 0.25 * std::sin(obliq)));
      los_rha_mm += t_los * 0.45;
    } else if (ly.is_ceramic) {
      // Ceramic dwell & radial confinement gives ~1.45x mass-equivalent RHA against jets/AP
      los_rha_mm += t_los * 1.35;
    } else {
      los_rha_mm += t_los * std::sqrt(ly.density_kg_m3 / kRhoRha);
    }
  }
  const double eff_pen_mm = raw_pen_mm * (1.0 - era_red);

  // 2. Gurney + Mott HE-FRAG Casing Fragmentation
  const double cm_ratio = cfg_.charge_mass_kg / std::max(0.2, cfg_.casing_mass_kg);
  // Cylindrical warhead Gurney formula: V_g = sqrt(2E) * sqrt((C/M) / (1 + 0.5 * C/M))
  const double v_gurney = kGurney2E * std::sqrt(cm_ratio / (1.0 + 0.5 * cm_ratio));
  // Mott characteristic fragment mass scale (grams): scales with casing wall thickness & diameter
  const double d_cm = cfg_.caliber_mm * 0.1;
  const double t_cm = std::clamp(0.08 * d_cm, 0.3, 2.2);
  const double mott_g = std::clamp(0.18 * std::pow(t_cm, 1.2) * std::pow(d_cm, 0.65), 0.6, 28.0);

  // 3. Borvik / Anderson-Walker Composite V50 Ballistic Limit Velocity estimate [m/s]
  const double v50 = 320.0 * std::pow(std::max(10.0, los_rha_mm) / 25.0, 0.58) * (1.0 + 0.15 * era_red);

  summary_.jet_tip_vel_m_s = v_jet_tip;
  summary_.jet_slug_vel_m_s = v_slug;
  summary_.rha_penetration_mm = eff_pen_mm;
  summary_.effective_los_mm = los_rha_mm;
  summary_.era_reduction_pct = era_red * 100.0;
  summary_.gurney_vel_m_s = v_gurney;
  summary_.mott_mean_mass_g = mott_g;
  summary_.v50_ballistic_limit_m_s = v50;
  summary_.armor_perforated = (eff_pen_mm > los_rha_mm);
}

void BallisticsV2HeatHeFragSolver::reset() {
  time_us_ = 0.0;
  buildArmorStack();
  evaluateAnalyticalModels();
  jet_.clear();
  frags_.clear();

  // Build 48 stretching copper HEAT jet particles along velocity gradient (tip -> slug)
  const double d_m = cfg_.caliber_mm * 1.0e-3;
  for (int i = 0; i < 48; ++i) {
    const double u = static_cast<double>(i) / 47.0;  // 0 = slug tail, 1 = hypervelocity tip
    HeatJetSegment3D seg;
    seg.x = -0.35 + 0.22 * u;
    seg.y = 0.0;
    seg.z = 0.0;
    seg.vx = summary_.jet_slug_vel_m_s + u * (summary_.jet_tip_vel_m_s - summary_.jet_slug_vel_m_s);
    seg.radius_m = (0.045 - 0.025 * u) * d_m;
    seg.temperature_k = 720.0 + 580.0 * u;  // Plastic shear heating of solid-state copper jet
    seg.eroded = false;
    jet_.push_back(seg);
  }

  // Build 180 3D HE-FRAG fragments following Mott exponential mass distribution M(m) = exp(-(m/M_k)^(1/2))
  constexpr int kNFrags = 180;
  frags_.reserve(kNFrags);
  for (int i = 0; i < kNFrags; ++i) {
    // Golden-angle Fibonacci sphere distribution around cylindrical warhead axis
    const double phi = static_cast<double>(i) * 2.39996323;
    const double u = (static_cast<double>(i) + 0.5) / static_cast<double>(kNFrags);
    const double costh = 1.0 - 2.0 * u;
    const double sinth = std::sqrt(std::max(0.0, 1.0 - costh * costh));

    // Deterministic Mott-distributed fragment mass & slight velocity scatter
    const double q = std::clamp(0.08 + 0.88 * std::fmod(static_cast<double>(i) * 0.61803398875, 1.0), 0.05, 0.96);
    const double mass_g = std::max(0.3, summary_.mott_mean_mass_g * std::pow(-std::log(1.0 - q), 2.0) * 0.45);
    const double v_mag = summary_.gurney_vel_m_s * (0.82 + 0.36 * std::fmod(static_cast<double>(i) * 0.381966, 1.0));

    HeFragment3D f;
    f.id = i;
    f.x = -0.45 + 0.06 * sinth * std::cos(phi);
    f.y = 0.12 + 0.06 * costh;
    f.z = 0.06 * sinth * std::sin(phi);
    f.vx = v_mag * (0.28 + 0.72 * sinth * std::cos(phi));  // Forward warhead spray bias toward armor target
    f.vy = v_mag * 0.65 * costh;
    f.vz = v_mag * 0.65 * sinth * std::sin(phi);
    f.mass_g = mass_g;
    f.temp_k = 1350.0 + 450.0 * (1.0 - q);
    frags_.push_back(f);
  }

  summary_.fragment_count = kNFrags;
  summary_.fragments_hit = 0;
  summary_.fragments_perforated = 0;
}

BallisticsV2Summary BallisticsV2HeatHeFragSolver::step(double dt_us) {
  const double dt_s = std::clamp(dt_us, 0.2, 200.0) * 1.0e-6;
  time_us_ += dt_s * 1.0e6;

  // Armor front face at x = +0.18 m, back face at x = +0.18 + effective_los_mm*1e-3 (capped visually)
  const double armor_x0 = 0.18;
  const double pen_depth_m = std::min(0.55, summary_.rha_penetration_mm * 1.0e-3);
  const double armor_x1 = armor_x0 + std::min(0.45, summary_.effective_los_mm * 1.0e-3);

  // Advance HEAT jet segments with Tate erosion inside armor stack
  for (auto& seg : jet_) {
    if (seg.eroded) continue;
    seg.x += seg.vx * dt_s;
    if (seg.x >= armor_x0) {
      // Inside armor: hydrodynamic penetration speed u = v / (1 + sqrt(rho_t / rho_j))
      seg.vx *= std::exp(-2.8e4 * dt_s);
      seg.temperature_k = std::min(2800.0, seg.temperature_k + 4.5e7 * dt_s);
      if (seg.x >= armor_x0 + pen_depth_m && !summary_.armor_perforated) {
        seg.eroded = true;
      }
      if (seg.x > armor_x1 && summary_.armor_perforated) {
        // Behind-armor residual jet exit!
        seg.vx = std::max(seg.vx, 1800.0);
      }
    }
  }

  // Advance 3D HE-FRAG fragments with quadratic aerodynamic drag & behind-armor Thor penetration check
  int hits = 0;
  int perfs = 0;
  const double target_x = 0.35;
  for (auto& f : frags_) {
    const double spd = std::sqrt(f.vx * f.vx + f.vy * f.vy + f.vz * f.vz);
    // Air drag deceleration a_d ~ 0.5 * rho_air * Cd * A / m * v^2
    const double k_drag = 0.0022 / std::cbrt(std::max(0.2, f.mass_g));
    const double drag_mul = 1.0 / (1.0 + k_drag * spd * dt_s);
    f.vx *= drag_mul;
    f.vy = f.vy * drag_mul - 9.81 * dt_s;
    f.vz *= drag_mul;
    f.x += f.vx * dt_s;
    f.y += f.vy * dt_s;
    f.z += f.vz * dt_s;
    f.temp_k = std::max(450.0, f.temp_k * std::exp(-350.0 * dt_s));

    if (!f.hit_target && f.x >= target_x && std::abs(f.y - 0.12) < 0.45 && std::abs(f.z) < 0.45) {
      f.hit_target = true;
      // THOR empirical fragment perforation thickness (mm mild/RHA steel): t_max ~ 0.004 * m^(1/3) * v^1.1
      const double t_pen_mm = 0.0028 * std::cbrt(f.mass_g) * std::pow(std::max(10.0, spd), 1.08);
      if (t_pen_mm >= 12.0) {
        f.perforated = true;
        f.vx *= 0.48;
      } else {
        f.vx *= -0.18;  // Ricochet / embed
      }
    }
    if (f.hit_target) ++hits;
    if (f.perforated) ++perfs;
  }

  summary_.sim_time_us = time_us_;
  summary_.fragments_hit = hits;
  summary_.fragments_perforated = perfs;
  return summary_;
}

}  // namespace ms
