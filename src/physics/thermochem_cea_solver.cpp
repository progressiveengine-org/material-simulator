// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/thermochem_cea_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

ThermoChemCeaMode parseThermoChemCeaMode(std::string_view name) noexcept {
  if (name == "wagner_oxidation" || name == "oxidation") return ThermoChemCeaMode::WagnerOxidationScale;
  if (name == "polymer_cure" || name == "cure") return ThermoChemCeaMode::PolymerEpoxyCure;
  if (name == "liion_pack" || name == "battery") return ThermoChemCeaMode::LiIonPackPropagation;
  return ThermoChemCeaMode::CombustionDdtCea;
}

ThermoChemCeaSolver::ThermoChemCeaSolver(const ThermoChemCeaConfig& cfg) : cfg_(cfg) {
  reset();
}

void ThermoChemCeaSolver::configure(const ThermoChemCeaConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void ThermoChemCeaSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  cells_.clear();
  if (cfg_.mode == ThermoChemCeaMode::LiIonPackPropagation) {
    // 3x3 = 9 cylindrical 21700 NMC811 cells; center cell [4] receives nail penetration / short-circuit!
    for (int iz = -1; iz <= 1; ++iz) {
      for (int ix = -1; ix <= 1; ++ix) {
        const bool hot = (ix == 0 && iz == 0);
        cells_.push_back({static_cast<double>(ix) * 0.09, 0.0, static_cast<double>(iz) * 0.09,
                          0.068, 0.20, 0.068, hot ? 640.0 : 303.15, hot ? 0.20 : 0.0, hot ? 1 : 0});
      }
    }
  }
  (void)step(0.05);
}

ThermoChemCeaSummary ThermoChemCeaSolver::step(double dt_s) {
  const double dt = clampV(dt_s, 0.005, 0.08);
  time_s_ += dt;

  if (cfg_.mode == ThermoChemCeaMode::CombustionDdtCea) {
    // NASA CEA / JANAF equilibrium adiabatic flame temperature & Deflagration-to-Detonation (DDT)!
    const double phi = clampV(cfg_.equiv_or_temp, 0.4, 2.2);
    const int fuel = std::clamp(static_cast<int>(std::round(cfg_.fuel_or_cell)), 0, 2);
    // Reference NASA CEA stoichiometric values:
    //   0: H2 + O2  -> T_ad = 3495 K, D_CJ = 2838 m/s, P_CJ = 18.8 bar
    //   1: CH4 + Air -> T_ad = 2226 K, D_CJ = 1805 m/s, P_CJ = 17.2 bar
    //   2: C2H2 + O2 -> T_ad = 3434 K, D_CJ = 2425 m/s, P_CJ = 33.6 bar
    const double t_stoich = (fuel == 0) ? 3495.0 : (fuel == 1 ? 2226.0 : 3434.0);
    const double d_cj = (fuel == 0) ? 2838.0 : (fuel == 1 ? 1805.0 : 2425.0);
    const double p_cj = (fuel == 0) ? 18.8 : (fuel == 1 ? 17.2 : 33.6);

    const double t_ad = t_stoich * std::exp(-0.28 * (phi - 1.03) * (phi - 1.03));
    const bool ddt = (phi >= 0.72 && phi <= 1.55 && (fuel != 1 || time_s_ > 0.25));
    const double vel = ddt ? (d_cj * std::exp(-0.12 * (phi - 1.0) * (phi - 1.0))) : (3.2 * std::exp(-0.5 * (phi - 1.05) * (phi - 1.05)));
    const double p_bar = ddt ? p_cj : (1.0 + 7.5 * std::min(1.0, time_s_ * 2.0));

    summary_.sim_time_s = time_s_;
    summary_.adiabatic_flame_k = t_ad;
    summary_.flame_or_cj_vel_m_s = vel;
    summary_.overpressure_bar = p_bar;
    summary_.ddt_triggered = ddt;

    cells_.clear();
    const double front_x = -0.30 + std::fmod(time_s_ * (ddt ? 0.55 : 0.18), 0.65);
    for (int i = 0; i < 16; ++i) {
      const double x = -0.30 + static_cast<double>(i) * 0.042;
      const double burned = clampV((front_x - x) / 0.08 + 0.5, 0.0, 1.0);
      const double tk = 300.0 + (t_ad - 300.0) * burned;
      cells_.push_back({x, 0.0, 0.0, 0.038, 0.14 * (1.0 + (ddt && std::abs(x - front_x) < 0.05 ? 0.45 : 0.0)), 0.14,
                        tk, burned, burned > 0.7 ? (ddt ? 2 : 1) : 0});
    }
  } else if (cfg_.mode == ThermoChemCeaMode::WagnerOxidationScale) {
    // High-Temperature Wagner Parabolic Steel Oxidation: x^2 = k_p(T) * t (FeO / Fe3O4 / Fe2O3 scale!)
    const double t_c = clampV((cfg_.equiv_or_temp < 10.0) ? (cfg_.equiv_or_temp * 650.0) : cfg_.equiv_or_temp, 250.0, 1150.0);
    const double t_k = t_c + 273.15;
    const double kp_um2_h = 8.5e9 * std::exp(-19800.0 / t_k);  // Arrhenius parabolic rate constant [um^2 / hr]
    const double hours = std::max(1.0, time_s_ * 40.0);
    const double scale_um = clampV(std::sqrt(kp_um2_h * hours), 0.05, 2400.0);

    summary_.sim_time_s = time_s_;
    summary_.adiabatic_flame_k = t_k;
    summary_.oxide_scale_um = scale_um;
    summary_.ddt_triggered = (scale_um > 120.0);  // Scale spallation threshold!

    cells_.clear();
    for (int iy = 0; iy < 4; ++iy) {
      for (int ix = -3; ix <= 3; ++ix) {
        const bool is_scale = (iy == 3);
        cells_.push_back({static_cast<double>(ix) * 0.075, -0.06 + iy * 0.042, 0.0,
                          0.070, is_scale ? clampV(0.012 + scale_um * 0.00018, 0.012, 0.06) : 0.038, 0.18,
                          t_k, is_scale ? clampV(scale_um / 200.0, 0.1, 1.0) : 0.0, is_scale ? (scale_um > 120.0 ? 2 : 1) : 0});
      }
    }
  } else if (cfg_.mode == ThermoChemCeaMode::PolymerEpoxyCure) {
    // Kamal-Sourour Autocatalytic Epoxy / Rubber Vulcanization Cure Kinetics: d(alpha)/dt = (k1 + k2*alpha^m)*(1 - alpha)^n
    const double t_c = clampV((cfg_.equiv_or_temp < 10.0) ? (80.0 + cfg_.equiv_or_temp * 50.0) : cfg_.equiv_or_temp, 40.0, 220.0);
    const double t_k = t_c + 273.15;
    const double k_eff = 2.4e5 * std::exp(-5600.0 / t_k);
    const double alpha = clampV(1.0 - std::exp(-k_eff * (time_s_ * 18.0 + 0.5)), 0.02, 0.99);
    const double shrink_pct = alpha * 4.2;  // Typical epoxy cure shrinkage ~4.2% volumetric!

    summary_.sim_time_s = time_s_;
    summary_.adiabatic_flame_k = t_k + 38.0 * alpha * (1.0 - alpha);
    summary_.cure_alpha_pct = alpha * 100.0;
    summary_.cure_shrinkage_pct = shrink_pct;
    summary_.ddt_triggered = (alpha >= 0.65);  // Gelation point crossed!

    cells_.clear();
    const double s_shrink = 1.0 - shrink_pct * 0.015;
    for (int iz = -1; iz <= 1; ++iz) {
      for (int ix = -2; ix <= 2; ++ix) {
        cells_.push_back({static_cast<double>(ix) * 0.08 * s_shrink, 0.0, static_cast<double>(iz) * 0.08 * s_shrink,
                          0.072 * s_shrink, 0.065 * s_shrink, 0.072 * s_shrink,
                          summary_.adiabatic_flame_k, alpha, alpha > 0.65 ? 1 : 0});
      }
    }
  } else {
    // 3x3 Multi-Cell Li-Ion Battery Pack Thermal Runaway Cascade (SEI -> Anode -> Cathode Arrhenius decomposition!)
    const double abuse = clampV(cfg_.equiv_or_temp, 0.5, 2.5);
    std::vector<double> dT(cells_.size(), 0.0);
    for (std::size_t i = 0; i < cells_.size(); ++i) {
      auto& c = cells_[i];
      // Conduction + radiation from hot neighbor cells
      for (std::size_t j = 0; j < cells_.size(); ++j) {
        if (i == j) continue;
        const double dist = std::hypot(c.x - cells_[j].x, c.z - cells_[j].z);
        if (dist < 0.105) {
          dT[i] += 0.85 * (cells_[j].temp_k - c.temp_k) * dt;
        }
      }
      // Exothermic Arrhenius SEI + cathode runaway onset above 410 K (137 C)!
      if (c.temp_k > 410.0 && c.progress_01 < 1.0) {
        const double q_exo = 650.0 * abuse * (1.0 - c.progress_01) * std::exp(-1200.0 / c.temp_k);
        dT[i] += q_exo * dt * 18.0;
        c.progress_01 = clampV(c.progress_01 + 0.35 * abuse * dt, 0.0, 1.0);
      }
    }
    int n_run = 0;
    double t_peak = 300.0;
    for (std::size_t i = 0; i < cells_.size(); ++i) {
      cells_[i].temp_k = clampV(cells_[i].temp_k + dT[i], 295.0, 1480.0);
      if (cells_[i].temp_k > 520.0) { cells_[i].state = 2; ++n_run; }
      else if (cells_[i].temp_k > 400.0) { cells_[i].state = 1; }
      t_peak = std::max(t_peak, cells_[i].temp_k);
    }
    summary_.sim_time_s = time_s_;
    summary_.cells_in_runaway = n_run;
    summary_.pack_peak_temp_k = t_peak;
    summary_.vent_gas_bar = clampV(1.0 + n_run * 1.45, 1.0, 18.0);
    summary_.ddt_triggered = (n_run >= 2);
  }
  return summary_;
}

}  // namespace ms
