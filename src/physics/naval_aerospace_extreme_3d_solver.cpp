// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/naval_aerospace_extreme_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

NavalAeroScenario parseNavalAeroScenario(std::string_view name) noexcept {
  if (name == "undex" || name == "ship_mine") return NavalAeroScenario::ShipUndexMineWhipping;
  if (name == "rocket" || name == "nozzle") return NavalAeroScenario::RocketNozzleRegenPlume;
  if (name == "bird" || name == "bird_strike") return NavalAeroScenario::TurbofanBirdStrikeDecomp;
  return NavalAeroScenario::SubmersibleImplosion4000m;
}

double NavalAerospaceExtreme3DSolver::analyticalZoellySphereBucklingMpa(
    double e_gpa, double nu, double thickness_m, double radius_m, double knockdown) noexcept {
  // Zoelly (1915) spherical shell buckling with NASA SP-8032 imperfection knockdown gamma:
  // P_cr = gamma * (2 * E / sqrt(3 * (1 - nu^2))) * (t / R)^2
  const double tr = thickness_m / std::max(0.05, radius_m);
  const double denom = std::sqrt(3.0 * std::max(0.1, 1.0 - nu * nu));
  return knockdown * (2.0 * (e_gpa * 1000.0) / denom) * tr * tr;
}

double NavalAerospaceExtreme3DSolver::analyticalColeUndexPeakMpa(double tnt_kg, double standoff_m) noexcept {
  // Cole (1948) empirical TNT underwater explosion peak shock pressure:
  // P_m = 52.4 * (W^(1/3) / R)^1.13  [MPa]
  const double ratio = std::cbrt(std::max(0.5, tnt_kg)) / std::max(0.5, standoff_m);
  return 52.4 * std::pow(ratio, 1.13);
}

double NavalAerospaceExtreme3DSolver::analyticalWillisBubblePeriodS(double tnt_kg, double depth_m) noexcept {
  // Willis (1941) / Rayleigh-Plesset first pulsation period of underwater gas globe:
  // T_b = 2.11 * W^(1/3) / (D + 10.1)^(5/6)  [s]
  return 2.11 * std::cbrt(std::max(0.5, tnt_kg)) / std::pow(std::max(1.0, depth_m) + 10.1, 5.0 / 6.0);
}

NavalAerospaceExtreme3DSolver::NavalAerospaceExtreme3DSolver(const NavalAeroConfig& cfg) : cfg_(cfg) {
  reset();
}

void NavalAerospaceExtreme3DSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  elems_.clear();
  for (int i = 0; i < 36; ++i) {
    const double ang = 2.0 * kPi * static_cast<double>(i % 12) / 12.0;
    const double ring = -1.2 + 1.2 * static_cast<double>(i / 12);
    elems_.push_back({ring, 0.75 * std::cos(ang), 0.75 * std::sin(ang), 0.0, 0.0, 0.0, 0.0, false});
  }
  (void)step(0.01);
}

NavalAeroSummary NavalAerospaceExtreme3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 0.05);
  time_s_ += dt;

  if (cfg_.scenario == NavalAeroScenario::SubmersibleImplosion4000m) {
    const double depth_m = std::clamp(cfg_.primary_param, 100.0, 11000.0);
    const double p_ext_mpa = 1025.0 * 9.81 * depth_m * 1e-6;  // Seawater hydrostatic pressure
    const double r_hull_m = 0.75;
    const double t_hull_m = std::clamp(cfg_.wall_or_standoff, 20.0, 220.0) * 1e-3;
    // Compare cyclic-fatigued CFRP cylinder (lower transverse shear & knockdown 0.24) vs Ti-6Al-4V Grade 5 sphere (0.65)
    const double p_cr_mpa = cfg_.advanced_material
        ? analyticalZoellySphereBucklingMpa(114.0, 0.34, t_hull_m, r_hull_m, 0.65)
        : analyticalZoellySphereBucklingMpa(62.0, 0.30, t_hull_m, r_hull_m, 0.22) * 0.55;
    const double sf = p_cr_mpa / std::max(0.1, p_ext_mpa);
    const double hull_vol_m3 = kPi * r_hull_m * r_hull_m * 2.5;
    const double pv_energy_mj = p_ext_mpa * hull_vol_m3;
    const double tnt_eq_kg = pv_energy_mj / 4.184;

    const bool imploding = (sf < 1.0);
    for (std::size_t i = 0; i < elems_.size(); ++i) {
      auto& e = elems_[i];
      const double ang = 2.0 * kPi * static_cast<double>(i % 12) / 12.0;
      const double r_collapse = imploding ? std::max(0.10, 0.75 * std::exp(-time_s_ * 14.0) + 0.14 * std::cos(3.0 * ang))
                                          : (0.75 - 0.03 * (p_ext_mpa / std::max(1.0, p_cr_mpa)));
      e.y = r_collapse * std::cos(ang);
      e.z = r_collapse * std::sin(ang);
      e.field_01 = std::clamp(p_ext_mpa / std::max(1.0, p_cr_mpa), 0.0, 1.0);
      e.ruptured = imploding;
    }

    summary_.applied_pressure_mpa = p_ext_mpa;
    summary_.critical_buckling_mpa = p_cr_mpa;
    summary_.implosion_energy_tnt_kg = tnt_eq_kg;
    summary_.safety_factor = sf;
    summary_.catastrophic_failure = imploding;
    summary_.status = imploding ? "CATASTROPHIC_HYDROSTATIC_IMPLOSION" : "PRESSURE_HULL_INTACT";
  } else if (cfg_.scenario == NavalAeroScenario::ShipUndexMineWhipping) {
    const double tnt_kg = std::clamp(cfg_.primary_param, 25.0, 1000.0);
    const double standoff_m = std::clamp(cfg_.wall_or_standoff, 3.0, 45.0);
    const double pm_mpa = analyticalColeUndexPeakMpa(tnt_kg, standoff_m);
    const double tb_s = analyticalWillisBubblePeriodS(tnt_kg, standoff_m + 6.0);
    const double hull_yield_mpa = cfg_.advanced_material ? 550.0 : 355.0;  // HY-80 vs AH36 steel
    const double whip_stress_mpa = pm_mpa * (cfg_.advanced_material ? 11.5 : 18.0);
    const double sf = hull_yield_mpa / std::max(1.0, whip_stress_mpa);
    const bool broke_keel = (sf < 1.0);

    for (std::size_t i = 0; i < elems_.size(); ++i) {
      auto& e = elems_[i];
      const double x_norm = -1.0 + 2.0 * static_cast<double>(i) / 35.0;
      e.x = x_norm * 3.0;
      const double whip_amp = (broke_keel ? 0.45 : 0.14) * std::sin(2.0 * kPi * time_s_ / std::max(0.2, tb_s));
      e.y = (1.0 - std::abs(x_norm)) * whip_amp + (broke_keel && std::abs(x_norm) < 0.25 ? 0.30 : 0.0);
      e.z = 0.0;
      e.field_01 = std::clamp((1.0 - std::abs(x_norm)) / std::max(0.2, sf), 0.0, 1.0);
      e.ruptured = (broke_keel && std::abs(x_norm) < 0.25);
    }

    summary_.applied_pressure_mpa = pm_mpa;
    summary_.critical_buckling_mpa = hull_yield_mpa;
    summary_.undex_bubble_period_s = tb_s;
    summary_.implosion_energy_tnt_kg = tnt_kg;
    summary_.safety_factor = sf;
    summary_.catastrophic_failure = broke_keel;
    summary_.status = broke_keel ? "UNDEX_KEEL_BACK_BROKEN" : "HULL_WHIPPING_SURVIVED";
  } else if (cfg_.scenario == NavalAeroScenario::RocketNozzleRegenPlume) {
    const double pc_bar = std::clamp(cfg_.primary_param, 20.0, 320.0);
    const double area_ratio = std::clamp(cfg_.wall_or_standoff, 4.0, 80.0);
    const double gamma = 1.22;
    const double mach_exit = 1.6 + 1.15 * std::log(area_ratio);
    const double d_exit_m = 0.85;
    const double l_diamond = 1.25 * d_exit_m * std::sqrt(std::max(0.1, mach_exit * mach_exit - 1.0));
    // Bartz convective heat flux at throat scales as Pc^0.8; CuCrZr regen cooling dramatically lowers wall temp
    const double q_throat_mw_m2 = 22.0 * std::pow(pc_bar / 100.0, 0.80);
    const double h_cool = cfg_.advanced_material ? 62000.0 : 32000.0;  // Supercritical CH4/RP-1 + CuCrZr vs Inconel
    const double wall_temp_k = 340.0 + (q_throat_mw_m2 * 1e6) / h_cool;
    const double melt_limit_k = cfg_.advanced_material ? 1350.0 : 1280.0;
    const double sf = melt_limit_k / std::max(300.0, wall_temp_k);
    (void)gamma;

    for (std::size_t i = 0; i < elems_.size(); ++i) {
      auto& e = elems_[i];
      const double s = static_cast<double>(i) / 35.0;
      e.x = -0.8 + 4.2 * s;
      const double diamond_r = 0.35 + 0.14 * std::abs(std::sin(kPi * (s * 4.2) / std::max(0.3, l_diamond * 0.45) - time_s_ * 12.0));
      e.y = diamond_r * std::cos(static_cast<double>(i) * 1.7);
      e.z = diamond_r * std::sin(static_cast<double>(i) * 1.7);
      e.field_01 = std::clamp((wall_temp_k - 300.0) / 1100.0, 0.0, 1.0);
      e.ruptured = (wall_temp_k > melt_limit_k);
    }

    summary_.applied_pressure_mpa = pc_bar * 0.1;
    summary_.nozzle_wall_temp_k = wall_temp_k;
    summary_.mach_diamond_spacing_m = l_diamond;
    summary_.safety_factor = sf;
    summary_.catastrophic_failure = (wall_temp_k > melt_limit_k);
    summary_.status = summary_.catastrophic_failure ? "THROAT_THERMAL_BURNTHROUGH" : "REGEN_COOLING_NOMINAL";
  } else {
    // Turbofan Composite Fan Blade Bird-Strike (Wilbeck Hugoniot pressure)
    const double v_rel = std::clamp(cfg_.primary_param, 80.0, 420.0);
    const double bird_mass_kg = std::clamp(cfg_.wall_or_standoff, 0.5, 4.5);
    const double rho_gel = 950.0;
    const double c_shock = 1480.0 + 2.0 * v_rel;  // Linear Us-Up gelatin EOS
    const double p_hugoniot_mpa = rho_gel * c_shock * v_rel * 1e-6;
    const double blade_limit_mpa = cfg_.advanced_material ? 640.0 : 390.0;  // Ti-LE woven 3D CFRP vs Al/unshielded
    const double sf = blade_limit_mpa / std::max(1.0, p_hugoniot_mpa * std::cbrt(bird_mass_kg / 1.8));
    const bool blade_out = (sf < 1.0);

    for (std::size_t i = 0; i < elems_.size(); ++i) {
      auto& e = elems_[i];
      const double ang = 2.0 * kPi * static_cast<double>(i) / 36.0 + time_s_ * 14.0;
      const double rad = 0.25 + 0.65 * static_cast<double>(i % 4) / 3.0;
      e.x = blade_out && (i < 6) ? (0.45 * time_s_ * 6.0) : 0.0;
      e.y = rad * std::cos(ang);
      e.z = rad * std::sin(ang);
      e.field_01 = std::clamp(1.0 / std::max(0.2, sf), 0.0, 1.0);
      e.ruptured = (blade_out && i < 6);
    }

    summary_.applied_pressure_mpa = p_hugoniot_mpa;
    summary_.hugoniot_impact_mpa = p_hugoniot_mpa;
    summary_.critical_buckling_mpa = blade_limit_mpa;
    summary_.safety_factor = sf;
    summary_.catastrophic_failure = blade_out;
    summary_.status = blade_out ? "FAN_BLADE_OUT_CONTAINMENT_EVENT" : "BIRD_STRIKE_CONTAINED_INTACT";
  }

  summary_.sim_time_s = time_s_;
  return summary_;
}

std::string NavalAerospaceExtreme3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(3)
    << "{\"p_app_mpa\":" << summary_.applied_pressure_mpa
    << ",\"p_cr_mpa\":" << summary_.critical_buckling_mpa
    << ",\"tnt_kg\":" << summary_.implosion_energy_tnt_kg
    << ",\"tb_s\":" << summary_.undex_bubble_period_s
    << ",\"wall_k\":" << summary_.nozzle_wall_temp_k
    << ",\"l_diam_m\":" << summary_.mach_diamond_spacing_m
    << ",\"hugoniot_mpa\":" << summary_.hugoniot_impact_mpa
    << ",\"sf\":" << summary_.safety_factor
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
