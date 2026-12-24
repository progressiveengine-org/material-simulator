// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/fsi_leidenfrost_flutter_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

FsiLeidenfrostFlutterMode parseFsiLeidenfrostMode(std::string_view name) noexcept {
  if (name == "dam_bridge_washout" || name == "dam") return FsiLeidenfrostFlutterMode::DamBridgeWashout;
  if (name == "water_hammer_burst" || name == "hammer") return FsiLeidenfrostFlutterMode::WaterHammerCavitation;
  if (name == "bridge_wing_flutter" || name == "flutter") return FsiLeidenfrostFlutterMode::AeroelasticFlutter;
  return FsiLeidenfrostFlutterMode::LeidenfrostQuench;
}

FsiLeidenfrostFlutterSolver::FsiLeidenfrostFlutterSolver(const FsiLeidenfrostConfig& cfg) : cfg_(cfg) {
  reset();
}

void FsiLeidenfrostFlutterSolver::configure(const FsiLeidenfrostConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void FsiLeidenfrostFlutterSolver::reset() {
  time_s_ = 0.0;
  block_t_c_ = clampVal(cfg_.flow_or_temp, 150.0, 1150.0);
  summary_ = {};
  (void)step(0.05);
}

FsiLeidenfrostSummary FsiLeidenfrostFlutterSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.005, 0.08);
  time_s_ += dt;
  nodes_.clear();

  if (cfg_.mode == FsiLeidenfrostFlutterMode::WaterHammerCavitation) {
    // Exact Joukowsky Water Hammer: dP = rho * c_eff * dv
    // Korteweg effective wave speed c_eff = c0 / sqrt(1 + (K_w * D) / (E_steel * e))
    const double rho = 998.0;
    const double k_w = 2.15e9;
    const double e_pipe = 205.0e9;
    const double D = 0.20;
    const double thick_m = clampVal(cfg_.wall_or_press * 0.004, 0.0015, 0.020);
    const double c0 = std::sqrt(k_w / rho);  // ~1468 m/s
    const double c_eff = c0 / std::sqrt(1.0 + (k_w * D) / (e_pipe * thick_m));
    const double dv = clampVal(cfg_.flow_or_temp * 0.015, 1.0, 25.0);
    const double dp_pa = rho * c_eff * dv;
    const double dp_mpa = dp_pa * 1.0e-6;
    const double hoop_mpa = (dp_mpa * D) / (2.0 * thick_m);
    const bool burst = (hoop_mpa > 320.0);

    summary_.sim_time_s = time_s_;
    summary_.joukowsky_dp_mpa = dp_mpa;
    summary_.pipe_hoop_mpa = hoop_mpa;
    summary_.pipe_burst = burst;
    summary_.flutter_or_washout = burst;

    // 12-segment steel pipe with travelling pressure shock ring & bulge/rupture!
    const double wave_x = 0.30 - std::fmod(time_s_ * 0.75, 0.64);
    for (int i = 0; i < 12; ++i) {
      const double x = -0.30 + static_cast<double>(i) * 0.055;
      const double pulse = std::exp(-((x - wave_x) * (x - wave_x)) / 0.0045);
      const double bulge = 1.0 + pulse * (burst ? 0.55 : 0.16);
      nodes_.push_back({x, 0.0, 0.0, 0.050, 0.11 * bulge, 0.11 * bulge, dp_mpa * (0.2 + 0.8 * pulse), pulse > 0.5 && burst ? 2 : 1});
    }
  } else if (cfg_.mode == FsiLeidenfrostFlutterMode::LeidenfrostQuench) {
    // Nukiyama Boiling Curve in Water (T_sat = 100 C, T_Leidenfrost ~ 360 C):
    // Film boiling (T > 360 C): insulating vapor blanket -> h ~ 380 W/m^2K!
    // Nucleate boiling (115 < T <= 360 C): vapor film collapses -> explosive boiling h ~ 12,500 W/m^2K!
    int regime = 0;
    double htc = 550.0;
    if (block_t_c_ > 360.0) {
      regime = 2;
      htc = 360.0 + 0.25 * (block_t_c_ - 360.0);
    } else if (block_t_c_ > 115.0) {
      regime = 1;
      const double peak = std::sin(((block_t_c_ - 115.0) / 245.0) * kPi);
      htc = 1800.0 + 11500.0 * peak;
    } else {
      regime = 0;
      htc = 420.0;
    }
    // Lumped steel billet (rho*c*V/A ~ 48,000 J/m^2K) cooling step
    const double dT_dt = -(htc * (block_t_c_ - 25.0)) / 18000.0;
    block_t_c_ = std::max(28.0, block_t_c_ + dT_dt * dt * 6.0);

    summary_.sim_time_s = time_s_;
    summary_.block_temp_c = block_t_c_;
    summary_.htc_w_m2k = htc;
    summary_.boiling_regime = regime;

    // Quench tank water + incandescent hot steel block + rising steam/vapor bubble plume!
    nodes_.push_back({0.0, -0.05, 0.0, 0.44, 0.26, 0.34, 300.0, 0});
    nodes_.push_back({0.0, -0.04, 0.0, 0.14, 0.12, 0.14, block_t_c_ + 273.15, 1});
    const int n_bubbles = (regime == 1) ? 28 : (regime == 2 ? 16 : 4);
    for (int b = 0; b < n_bubbles; ++b) {
      const double ph = std::fmod(time_s_ * (regime == 1 ? 1.8 : 0.9) + static_cast<double>(b) * 0.17, 1.0);
      const double ang = static_cast<double>(b) * 1.1;
      const double rad = 0.075 + 0.03 * std::sin(ang * 3.0);
      nodes_.push_back({rad * std::cos(ang), -0.04 + ph * 0.36, rad * std::sin(ang), 0.022, 0.022, 0.022, 373.15, 2});
    }
  } else if (cfg_.mode == FsiLeidenfrostFlutterMode::AeroelasticFlutter) {
    // Tacoma Narrows Bridge / Wing Torsional Flutter: U_crit scales with sqrt(stiffness)
    const double u_wind = clampVal(cfg_.flow_or_temp * 0.05, 5.0, 85.0);
    const double u_crit = 19.0 * std::sqrt(clampVal(cfg_.wall_or_press, 0.3, 3.0));  // Tacoma Narrows ~19 m/s!
    const bool flutter = (u_wind >= u_crit);
    const double growth = flutter ? std::min(38.0, 6.0 + 18.0 * (u_wind / u_crit - 0.85) * std::min(1.8, time_s_)) : 2.2;
    const double twist_deg = growth * std::sin(time_s_ * 5.2);

    summary_.sim_time_s = time_s_;
    summary_.flutter_crit_m_s = u_crit;
    summary_.torsion_amp_deg = std::abs(twist_deg);
    summary_.flutter_or_washout = flutter;

    for (int i = 0; i < 12; ++i) {
      const double u = static_cast<double>(i) / 11.0;
      const double x = (u - 0.5) * 0.72;
      const double mode_shape = std::sin(2.0 * kPi * u);  // Classic antisymmetric 2nd torsional mode!
      const double lift = 0.06 * mode_shape * (twist_deg / 30.0);
      nodes_.push_back({x, lift, 0.0, 0.058, 0.024, 0.18, u_wind, 1});
      if (i % 2 == 0) {
        nodes_.push_back({x, lift + 0.10, -0.14 + std::fmod(time_s_ * 0.5 + u, 0.28), 0.025, 0.015, 0.025, u_wind, 2});
      }
    }
  } else {
    // 2-Way FSI Dam-Break Wave Washing Out Bridge Piers!
    const double flood_v = clampVal(cfg_.flow_or_temp * 0.02, 2.0, 22.0);
    const double pier_f_kn = 0.5 * 998.0 * flood_v * flood_v * 1.4 * 6.0 * 1.0e-3;
    const bool washed_out = (pier_f_kn > 320.0 * clampVal(cfg_.wall_or_press, 0.3, 3.0));
    summary_.sim_time_s = time_s_;
    summary_.joukowsky_dp_mpa = pier_f_kn * 1.0e-3;
    summary_.flutter_or_washout = washed_out;

    const double wave_x = -0.35 + std::fmod(time_s_ * 0.35, 0.78);
    for (int i = 0; i < 18; ++i) {
      const double wx = wave_x - static_cast<double>(i % 6) * 0.06;
      const double wy = 0.04 + static_cast<double>(i / 6) * 0.05;
      nodes_.push_back({wx, wy, ((i % 3) - 1) * 0.08, 0.055, 0.048, 0.075, flood_v, 0});
    }
    const double push = (washed_out && wave_x > 0.02) ? (wave_x - 0.02) * 0.9 : 0.0;
    nodes_.push_back({0.05 + push, 0.09, 0.0, 0.06, 0.18, 0.26, pier_f_kn, 1});
    nodes_.push_back({0.05 + push * 1.2, 0.20 - push * 0.3, 0.0, 0.36, 0.04, 0.22, pier_f_kn, 1});
  }
  return summary_;
}

}  // namespace ms
