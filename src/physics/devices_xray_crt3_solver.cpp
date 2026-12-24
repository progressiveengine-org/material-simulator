// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/devices_xray_crt3_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

DevicesV3Mode parseDevicesV3Mode(std::string_view name) noexcept {
  if (name == "crt_tv_v3_implosion" || name == "implosion") return DevicesV3Mode::CrtV3VacuumImplosion;
  if (name == "busbar_short_circuit" || name == "busbar") return DevicesV3Mode::BusbarShortCircuit;
  return DevicesV3Mode::XrayRadiographyTube;
}

DevicesXrayCrt3Solver::DevicesXrayCrt3Solver(const DevicesV3Config& cfg) : cfg_(cfg) {
  reset();
}

void DevicesXrayCrt3Solver::configure(const DevicesV3Config& cfg) {
  cfg_ = cfg;
  reset();
}

void DevicesXrayCrt3Solver::reset() {
  time_s_ = 0.0;
  evaluate();
}

void DevicesXrayCrt3Solver::evaluate() {
  elems_.clear();
  summary_ = {};
  summary_.sim_time_s = time_s_;

  if (cfg_.mode == DevicesV3Mode::XrayRadiographyTube) {
    // Kramers bremsstrahlung mean energy E_eff ~ 0.45 * kVp + W K_alpha (59.3 keV)
    // Mass attenuation mu/rho = C_pe * Z^3 / E^3 + C_compton (NIST XCOM calibrated for Al/Fe/Pb!)
    const double kvp = clampVal(cfg_.kv_or_ka, 35.0, 300.0);
    const double e_eff_kev = std::max(20.0, 0.48 * kvp);
    const double thick_cm = clampVal(cfg_.thick_or_strike, 2.0, 80.0) * 0.1;
    const int Z = std::clamp(cfg_.target_z, 6, 82);
    const double rho = (Z == 13) ? 2.70 : (Z == 82 ? 11.34 : 7.87);

    // NIST XCOM approximation for photoelectric + Compton linear attenuation [1/cm]
    const double mu_pe = 0.0020 * std::pow(static_cast<double>(Z) / 26.0, 3.2) * std::pow(100.0 / e_eff_kev, 2.9);
    const double mu_comp = 0.145 * std::pow(100.0 / e_eff_kev, 0.35);
    const double mu_cm1 = rho * (mu_pe + mu_comp);
    const double trans_solid = std::exp(-mu_cm1 * thick_cm);
    const double flaw_void_cm = std::min(thick_cm * 0.42, 0.45);
    const double trans_flaw = std::exp(-mu_cm1 * std::max(0.02, thick_cm - flaw_void_cm));
    const double contrast_pct = ((trans_flaw - trans_solid) / std::max(1.0e-5, trans_flaw)) * 100.0;

    summary_.photon_peak_kev = kvp;
    summary_.mu_linear_cm1 = mu_cm1;
    summary_.transmission_pct = trans_solid * 100.0;
    summary_.flaw_contrast_pct = clampVal(contrast_pct, 0.0, 99.0);

    // X-ray anode tube (left) + steel part with internal crack (center) + 10x10 live radiograph detector panel (right)!
    elems_.push_back({-0.36, 0.0, 0.0, 0.08, 0.10, 0.08, 1.0, 1800.0, 2});
    elems_.push_back({-0.06, 0.0, 0.0, 0.07, 0.24, 0.24, 0.45, 310.0, 0});
    for (int iy = 0; iy < 10; ++iy) {
      for (int iz = 0; iz < 10; ++iz) {
        const double y = (static_cast<double>(iy) - 4.5) * 0.026;
        const double z = (static_cast<double>(iz) - 4.5) * 0.026;
        // Internal hidden diagonal fatigue crack + central porosity void projected onto flat-panel detector!
        const bool on_crack = (std::abs(y - z * 0.85) < 0.020 && std::abs(z) < 0.085);
        const bool on_void = (y * y + z * z < 0.0011);
        const double t_pix = (on_crack || on_void) ? trans_flaw : trans_solid;
        elems_.push_back({0.28, y, z, 0.012, 0.024, 0.024, clampVal(t_pix * 3.5, 0.06, 1.0), 300.0, (on_crack || on_void) ? 1 : 0});
      }
    }
  } else if (cfg_.mode == DevicesV3Mode::CrtV3VacuumImplosion) {
    // CRT Glass Vacuum Implosion: 1 atm (101.3 kPa) across 21-inch face = ~15 kN crushing inward then rebounding outward!
    const double strike_j = clampVal(cfg_.thick_or_strike, 2.0, 120.0);
    const bool imploded = (strike_j >= 18.0);
    const double v_shard = imploded ? clampVal(14.0 + 0.65 * strike_j, 15.0, 75.0) : 0.0;
    summary_.vacuum_delta_p_kpa = 101.325;
    summary_.shard_peak_vel_m_s = v_shard;
    summary_.implosion_triggered = imploded;

    const double phase = std::fmod(time_s_, 2.4);
    for (int iy = 0; iy < 6; ++iy) {
      for (int ix = 0; ix < 8; ++ix) {
        double x = (static_cast<double>(ix) - 3.5) * 0.055;
        double y = (static_cast<double>(iy) - 2.5) * 0.050;
        double z = 0.08;
        if (imploded && phase > 0.35) {
          const double t_imp = phase - 0.35;
          // First 0.35 s: vacuum sucks shards violently INWARD (-z); then collision rebound explodes OUTWARD!
          if (t_imp < 0.35) {
            const double u = t_imp / 0.35;
            x *= (1.0 - 0.65 * u);
            y *= (1.0 - 0.65 * u);
            z = 0.08 - 0.24 * u;
          } else {
            const double u = t_imp - 0.35;
            x = x * 0.35 + x * u * 2.8;
            y = y * 0.35 + y * u * 2.4 - 0.35 * u * u;
            z = -0.16 + u * 0.72;
          }
        }
        elems_.push_back({x, y, z, 0.048, 0.044, 0.014, imploded ? 0.92 : 0.35, 320.0 + (imploded ? 220.0 : 0.0), imploded ? 1 : 0});
      }
    }
  } else {
    // 3-Phase High-Current Short-Circuit Electrodynamic Busbar Rupture: F/L = (mu0 / 2*pi) * I_pk^2 / d
    const double i_ka = clampVal(cfg_.kv_or_ka, 5.0, 200.0);
    const double spacing_m = 0.065;
    const double i_a = i_ka * 1000.0;
    const double f_n_m = (2.0e-7 * i_a * i_a) / spacing_m;  // exact Ampere law force per meter [N/m]
    const double f_kn_m = f_n_m * 1.0e-3;
    const double span_m = 0.65;
    // Copper busbar 40x8 mm (I = 1.71e-9 m^4, E = 117 GPa, sigma_y = 220 MPa)
    const double defl_mm = ((f_n_m * std::pow(span_m, 4.0)) / (384.0 * 117.0e9 * 1.71e-9)) * 1000.0;
    const double sigma_mpa = ((f_n_m * span_m * span_m / 12.0) * 0.004 / 1.71e-9) * 1.0e-6;
    const double t_joule_k = clampVal(310.0 + 0.045 * i_ka * i_ka, 310.0, 1450.0);
    const bool rupt = (sigma_mpa > 220.0 || t_joule_k > 1356.0);

    summary_.lorentz_force_kn_m = f_kn_m;
    summary_.busbar_deflection_mm = clampVal(defl_mm, 0.0, 120.0);
    summary_.busbar_temp_k = t_joule_k;
    summary_.busbar_ruptured = rupt;

    const double pulse = std::abs(std::sin(time_s_ * 12.0));
    for (int bar = -1; bar <= 1; bar += 2) {
      for (int i = 0; i < 12; ++i) {
        const double u = static_cast<double>(i) / 11.0;
        const double x = (u - 0.5) * 0.62;
        const double bow = bar * std::sin(kPi * u) * std::min(0.14, defl_mm * 0.0022) * (0.4 + 0.6 * pulse);
        elems_.push_back({x, 0.0, bar * 0.065 + bow, 0.052, 0.042, 0.012,
                          clampVal(sigma_mpa / 300.0, 0.1, 1.0), t_joule_k, rupt ? 1 : 0});
      }
    }
  }
}

DevicesV3Summary DevicesXrayCrt3Solver::step(double dt_s) {
  time_s_ += clampVal(dt_s, 0.005, 0.04);
  evaluate();
  return summary_;
}

}  // namespace ms
