// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/automotive_workshop_v2_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

AutoWorkshopV2Preset parseAutoWorkshopV2Preset(std::string_view name) noexcept {
  if (name == "gearbox_shock" || name == "gearbox") return AutoWorkshopV2Preset::GearboxClutchDump;
  if (name == "euro_ncap_crash" || name == "crash") return AutoWorkshopV2Preset::EuroNcapCrashRail;
  return AutoWorkshopV2Preset::BrakeDiscGlow850C;
}

AutomotiveWorkshopV2Solver::AutomotiveWorkshopV2Solver(const AutoWorkshopV2Config& cfg) : cfg_(cfg) {
  reset();
}

void AutomotiveWorkshopV2Solver::configure(const AutoWorkshopV2Config& cfg) {
  cfg_ = cfg;
  reset();
}

void AutomotiveWorkshopV2Solver::reset() {
  time_s_ = 0.0;
  evaluate();
}

void AutomotiveWorkshopV2Solver::evaluate() {
  nodes_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;
  const double v_param = clampVal(cfg_.speed_or_torque, 40.0, 360.0);
  const double mass_kg = clampVal(cfg_.mass_or_decel, 900.0, 3500.0);

  if (cfg_.preset == AutoWorkshopV2Preset::BrakeDiscGlow850C) {
    // Emergency braking from v0 [km/h] -> 0: 70% kinetic energy absorbed by front pair of ventilated brake discs!
    const double v0_ms = v_param / 3.6;
    const double ke_front_one_j = 0.35 * 0.5 * mass_kg * v0_ms * v0_ms;
    const bool is_ccb = (cfg_.material_opt == 1);
    // Effective friction-ring thermal mass heated during a 3.2 s emergency stop (hub/hat lags behind)
    const double m_disc_kg = is_ccb ? 2.6 : 4.8;
    const double cp_disc = is_ccb ? 1150.0 : 490.0;
    const double progress = clampVal(time_s_ / 3.2, 0.15, 1.0);
    const double dT = (ke_front_one_j * progress) / (m_disc_kg * cp_disc) * (is_ccb ? 0.85 : 1.08);
    const double t_c = clampVal(45.0 + dT, 45.0, 1080.0);

    // Thermal hoop stress & pad fade above 620 C (iron) / 920 C (carbon-ceramic)
    const double alpha_cte = is_ccb ? 2.8e-6 : 12.2e-6;
    const double e_mod_gpa = is_ccb ? 45.0 : 120.0;
    const double sigma_th_mpa = e_mod_gpa * 1000.0 * alpha_cte * (t_c - 45.0) * 0.42;
    const double fade_t = is_ccb ? 940.0 : 620.0;
    const double mu_eff = clampVal(0.42 * (1.0 - 0.55 * std::max(0.0, (t_c - fade_t) / 260.0)), 0.16, 0.45);
    const double coning_mm = clampVal(0.00085 * (t_c - 45.0) * (is_ccb ? 0.25 : 1.0), 0.0, 1.8);
    const double sf = (is_ccb ? 420.0 : 310.0) / std::max(1.0, sigma_th_mpa);

    summary_.peak_temp_c = t_c;
    summary_.peak_stress_mpa = sigma_th_mpa;
    summary_.safety_factor = sf;
    summary_.friction_mu_eff = mu_eff;
    summary_.rotor_coning_mm = coning_mm;
    summary_.thermal_cracks = (sf < 1.05);
    summary_.failure_or_fade = (summary_.thermal_cracks || mu_eff < 0.28);

    // 24-segment glowing ventilated brake rotor + fixed 6-piston brake caliper!
    const double spin = time_s_ * (18.0 * (1.0 - 0.75 * progress));
    for (int i = 0; i < 24; ++i) {
      const double a = static_cast<double>(i) * (2.0 * kPi / 24.0) + spin;
      const double r = 0.155;
      const double loc_t = t_c + 45.0 * std::cos(a - 0.2);
      nodes_.push_back({r * std::cos(a), r * std::sin(a), 0.0, 0.048, 0.048, 0.032,
                        loc_t + 273.15, sigma_th_mpa, summary_.thermal_cracks ? 0.85 : 0.15, 0});
    }
    nodes_.push_back({0.175, 0.0, 0.0, 0.075, 0.145, 0.075, t_c * 0.55 + 273.15, 85.0, 0.0, 1});
  } else if (cfg_.preset == AutoWorkshopV2Preset::EuroNcapCrashRail) {
    // Euro NCAP 64 km/h Frontal Offset Crash: Abramowicz-Jones progressive accordion folding of longitudinal rail!
    const double v_ms = clampVal(v_param * 0.28, 10.0, 35.0) / 1.0;  // ~17.8 m/s (64 km/h) at default 64
    const double ke_j = 0.5 * (0.5 * mass_kg) * v_ms * v_ms;  // Per front rail
    const bool is_al = (cfg_.material_opt == 1);
    // Abramowicz-Jones mean crush force P_m = 13.06 * sigma_0 * t^1.67 * b^0.33 [N]
    const double sigma0_mpa = is_al ? 285.0 : 440.0;
    const double p_mean_n = 13.06 * (sigma0_mpa * 1.0e6) * std::pow(0.0024, 1.67) * std::pow(0.09, 0.33);
    const double total_crush_m = clampVal(ke_j / std::max(1.0e4, p_mean_n), 0.05, 0.65);
    const double prog = clampVal(time_s_ / 0.12, 0.1, 1.0);
    const double cur_crush_m = total_crush_m * prog;
    const int folds = std::max(1, static_cast<int>(cur_crush_m / 0.055));
    const double decel_g = (p_mean_n * 2.0) / (mass_kg * 9.81);
    const double glass_dmg = clampVal((cur_crush_m / 0.38) * 100.0, 5.0, 100.0);

    summary_.peak_temp_c = 25.0 + 48.0 * prog;
    summary_.peak_stress_mpa = sigma0_mpa * 1.35;
    summary_.safety_factor = clampVal(0.55 / std::max(0.05, cur_crush_m), 0.4, 4.0);
    summary_.crush_distance_mm = cur_crush_m * 1000.0;
    summary_.peak_decel_g = decel_g;
    summary_.accordion_folds = folds;
    summary_.windshield_damage_pct = glass_dmg;
    summary_.failure_or_fade = (cur_crush_m > 0.52);

    // Rigid barrier + 10 accordion-buckling rail segments + laminated PVB windshield!
    nodes_.push_back({-0.34, 0.04, 0.0, 0.08, 0.34, 0.40, 293.15, 0.0, 0.0, 2});
    for (int i = 0; i < 10; ++i) {
      const double u = static_cast<double>(i) / 9.0;
      const bool buckled = (u * 0.56 < cur_crush_m);
      const double x = -0.26 + u * (0.56 - cur_crush_m * 0.72);
      const double fold_y = buckled ? ((i % 2 == 0 ? 1.0 : -1.0) * 0.032) : 0.0;
      nodes_.push_back({x, fold_y, 0.0, 0.055, 0.068, 0.072, 293.15 + (buckled ? 55.0 : 0.0),
                        buckled ? sigma0_mpa * 1.35 : 180.0, buckled ? 0.92 : 0.15, 0});
    }
    nodes_.push_back({0.28, 0.22, 0.0, 0.18, 0.14, 0.34, 293.15, 95.0, glass_dmg * 0.01, 1});
  } else {
    // Multi-stage 3D Gearbox & Diff under Clutch-Dump Shock (3.2x shock multiplier)
    const double shock_nm = clampVal(v_param * 4.5, 180.0, 2200.0);
    const double hertz_mpa = 52.0 * std::sqrt(shock_nm);
    const double root_mpa = shock_nm * 0.48;
    const double sf = std::min(1550.0 / std::max(1.0, hertz_mpa), 680.0 / std::max(1.0, root_mpa));
    summary_.peak_temp_c = 95.0 + 0.08 * shock_nm;
    summary_.peak_stress_mpa = std::max(root_mpa, 0.62 * hertz_mpa);
    summary_.safety_factor = sf;
    summary_.failure_or_fade = (sf < 1.05);

    const double ang = time_s_ * 8.0;
    for (int g = 0; g < 3; ++g) {
      const double gx = -0.18 + g * 0.18;
      const double r = (g == 1) ? 0.095 : 0.065;
      nodes_.push_back({gx, (g == 1 ? 0.06 : -0.02), 0.0, r * 2.0, r * 2.0, 0.045,
                        summary_.peak_temp_c + 273.15, summary_.peak_stress_mpa * (g == 1 ? 1.0 : 0.72),
                        sf < 1.05 ? 0.95 : 0.1, g == 1 ? 1 : 0});
      nodes_.push_back({gx + r * 0.6 * std::cos(ang), (g == 1 ? 0.06 : -0.02) + r * 0.6 * std::sin(ang), 0.03,
                        0.025, 0.025, 0.02, 370.0, root_mpa, 0.0, 0});
    }
  }
}

AutoWorkshopV2Summary AutomotiveWorkshopV2Solver::step(double dt_s) {
  time_s_ += clampVal(dt_s, 0.004, 0.04);
  evaluate();
  return summary_;
}

}  // namespace ms
