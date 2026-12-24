// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/fatigue_creep_corrosion_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

FatigueCreepPreset parseFatigueCreepPreset(std::string_view name) noexcept {
  if (name == "crankshaft" || name == "crankshaft_fillet") return FatigueCreepPreset::CrankshaftFillet;
  if (name == "bridge_corrosion" || name == "corrosion") return FatigueCreepPreset::BridgeWeldCorrosion;
  if (name == "turbine_creep" || name == "creep") return FatigueCreepPreset::TurbineBladeCreep;
  return FatigueCreepPreset::GearToothFatigue;
}

FatigueCreepCorrosionSolver::FatigueCreepCorrosionSolver(
    const MaterialSpec& mat,
    const FatigueCreepConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.cyclic_stress_mpa = std::clamp(cfg_.cyclic_stress_mpa, 5.0, 1200.0);
  cfg_.mean_stress_mpa = std::clamp(cfg_.mean_stress_mpa, -300.0, 900.0);
  cfg_.shear_stress_mpa = std::clamp(cfg_.shear_stress_mpa, 0.0, 800.0);
  cfg_.initial_crack_mm = std::clamp(cfg_.initial_crack_mm, 0.05, 10.0);
  cfg_.section_thick_mm = std::clamp(cfg_.section_thick_mm, 3.0, 200.0);
  cfg_.temperature_k = std::clamp(cfg_.temperature_k, 220.0, 1450.0);
  cfg_.corrosion_years = std::clamp(cfg_.corrosion_years, 0.0, 60.0);
  cfg_.salinity_scale = std::clamp(cfg_.salinity_scale, 0.0, 4.0);
}

FatigueCreepSummary FatigueCreepCorrosionSolver::evaluate() {
  curve_.clear();
  FatigueCreepSummary s{};

  const double E_mpa = std::max(1000.0, mat_.youngs_modulus_pa * 1e-6);
  const double sy_mpa = std::max(10.0, mat_.yield_strength_pa * 1e-6);
  const double uts_mpa = std::max(sy_mpa * 1.05, mat_.ultimate_tensile_pa * 1e-6);
  const double G_mpa = E_mpa / (2.0 * (1.0 + std::clamp(mat_.poissons_ratio, 0.1, 0.45)));

  // Fracture toughness K_Ic from plane-strain Irwin relation K_Ic = sqrt(E' * G_c)
  const double ep_pa = mat_.youngs_modulus_pa / (1.0 - mat_.poissons_ratio * mat_.poissons_ratio);
  const double k_ic_mpa_sqrtm = std::clamp(std::sqrt(ep_pa * std::max(10.0, mat_.fracture_energy_j_m2)) * 1e-6, 4.0, 140.0);
  const double k_iscc = 0.38 * k_ic_mpa_sqrtm;

  // 1. Electrochemical Uniform + Pitting Corrosion Thickness Loss
  // Road salt / marine carbon-alloy steel rate ~ 0.08 mm/yr uniform + pit growth k_p * t^0.62
  const double env_factor = (cfg_.preset == FatigueCreepPreset::BridgeWeldCorrosion ? 1.8 : 0.65) * cfg_.salinity_scale;
  const double uniform_loss_mm = 0.065 * env_factor * cfg_.corrosion_years;
  const double pit_depth_mm = 0.32 * env_factor * std::pow(cfg_.corrosion_years, 0.62);
  s.corrosion_loss_mm = std::min(0.65 * cfg_.section_thick_mm, uniform_loss_mm + pit_depth_mm);

  const double eff_thick_mm = std::max(1.5, cfg_.section_thick_mm - uniform_loss_mm);
  const double section_amp = cfg_.section_thick_mm / eff_thick_mm;
  const double pit_kt = 1.0 + 0.45 * std::sqrt(std::max(0.0, pit_depth_mm) / std::max(0.5, 0.15 * eff_thick_mm));

  // Effective multiaxial stresses amplified by corrosion thinning and pit stress concentration
  const double sig_a = cfg_.cyclic_stress_mpa * section_amp * pit_kt;
  const double sig_m = cfg_.mean_stress_mpa * section_amp;
  const double tau_a = cfg_.shear_stress_mpa * section_amp;

  // 2. Multiaxial Fatemi-Socie Critical-Plane Parameter & Basquin-Coffin-Manson Initiation Life
  const double sigma_n_max = std::max(0.0, 0.5 * (sig_a + sig_m) + std::sqrt(0.25 * (sig_a + sig_m) * (sig_a + sig_m) + tau_a * tau_a));
  const double gamma_max = std::sqrt((sig_a / E_mpa) * (sig_a / E_mpa) + (tau_a / G_mpa) * (tau_a / G_mpa));
  constexpr double kFs = 0.45;
  s.fatemi_socie_param = gamma_max * (1.0 + kFs * (sigma_n_max / sy_mpa));

  // Marin-modified endurance limit + Morrow/Goodman mean-stress correction
  const double se_mpa = 0.42 * uts_mpa * (1.0 / (1.0 + 0.12 * env_factor));
  s.endurance_limit_mpa = se_mpa;
  const double eq_a = std::sqrt(sig_a * sig_a + 3.0 * tau_a * tau_a);
  const double goodman_den = std::max(0.12, 1.0 - std::max(0.0, sig_m) / uts_mpa);
  const double eq_rev = eq_a / goodman_den;

  // Basquin exponent b ~ -0.095, fatigue strength coeff sigma_f' ~ 1.45 * UTS
  const double sigma_f_prime = 1.45 * uts_mpa;
  const double b_exp = -0.095;
  const double n_init = (eq_rev > 0.55 * se_mpa)
      ? std::clamp(0.5 * std::pow(eq_rev / sigma_f_prime, 1.0 / b_exp), 100.0, 1.0e9)
      : 1.0e9;
  s.initiation_cycles = n_init;

  // 3. Explicit Paris-Erdogan 3D Surface-Crack Integration: da/dN = C * (Delta K)^m
  // Calibrated Paris constants (BS 7910 / ASM for alloy steel in air vs marine brine)
  const double paris_c = (env_factor > 0.5) ? 1.8e-11 : 6.9e-12;  // m/cycle / (MPa*sqrt(m))^m
  const double paris_m = 3.0;
  const double delta_k_th = (env_factor > 0.5) ? 2.5 : 4.2;       // Threshold MPa*sqrt(m)

  double a_m = (cfg_.initial_crack_mm + 0.35 * pit_depth_mm) * 1.0e-3;
  const double t_m = eff_thick_mm * 1.0e-3;
  const double delta_sigma = 2.0 * eq_a;
  const double sigma_max = sig_m + eq_a;

  // Newman-Raju finite-thickness surface crack geometry factor Y(a/t)
  auto geomY = [&](double ratio) {
    const double r = std::clamp(ratio, 0.0, 0.85);
    return 1.12 - 0.23 * r + 10.55 * r * r - 21.72 * r * r * r + 30.39 * r * r * r * r;
  };

  // Critical crack length a_c where K_max = Y * sigma_max * sqrt(pi * a_c) = K_Ic
  const double y0 = geomY(a_m / t_m);
  const double ac_m = std::min(0.75 * t_m, (k_ic_mpa_sqrtm * k_ic_mpa_sqrtm) /
                                               (std::numbers::pi * std::max(1.0, y0 * sigma_max * y0 * sigma_max)));
  s.critical_crack_mm = ac_m * 1000.0;

  double cycles_p = 0.0;
  const double dk0 = geomY(a_m / t_m) * delta_sigma * std::sqrt(std::numbers::pi * a_m);
  s.initial_delta_k = dk0;
  const double kmax0 = geomY(a_m / t_m) * sigma_max * std::sqrt(std::numbers::pi * a_m);
  s.scc_active = (env_factor > 0.35 && kmax0 > k_iscc);

  constexpr int kSteps = 48;
  const double target_max_cycles = 2.5e7;
  bool ruptured = false;
  for (int step = 0; step <= kSteps; ++step) {
    const double y = geomY(a_m / t_m);
    const double dk = y * delta_sigma * std::sqrt(std::numbers::pi * a_m);
    const double kmax = y * sigma_max * std::sqrt(std::numbers::pi * a_m);
    const double sf_k = k_ic_mpa_sqrtm / std::max(0.1, kmax);
    const double sf_lig = (sy_mpa * std::max(0.05, 1.0 - a_m / t_m)) / std::max(1.0, sigma_max);
    curve_.push_back({cycles_p, a_m * 1000.0, dk, std::min(sf_k, sf_lig)});

    if (kmax >= k_ic_mpa_sqrtm || a_m >= 0.78 * t_m) {
      ruptured = true;
      break;
    }
    if (dk <= delta_k_th && !s.scc_active) {
      cycles_p = target_max_cycles;
      break;
    }

    const double dadn_paris = (dk > delta_k_th) ? (paris_c * std::pow(dk, paris_m)) : 0.0;
    const double dadn_scc = s.scc_active ? (4.5e-10 * std::pow(std::max(0.0, kmax - k_iscc), 1.6)) : 0.0;
    const double dadn = std::max(1e-13, dadn_paris + dadn_scc);

    // Adaptive cycle increment advancing crack by ~2.5% of remaining ligament
    const double da_step = std::clamp(0.035 * std::max(0.0002, ac_m - a_m), 1.0e-5, 0.0015);
    const double dn = std::min(target_max_cycles - cycles_p, da_step / dadn);
    a_m += dadn * dn;
    cycles_p += dn;
    if (cycles_p >= target_max_cycles) break;
  }

  s.propagation_cycles = cycles_p;
  s.total_life_cycles = std::min(1.0e9, n_init + cycles_p);
  s.final_crack_mm = a_m * 1000.0;

  // 4. High-Temperature Norton-Bailey Creep & Larson-Miller Rupture Life
  // Homologous temperature T_h = T / T_melt
  const double t_melt = std::max(600.0, mat_.melting_or_decomp_k);
  const double th = cfg_.temperature_k / t_melt;
  constexpr double kR = 8.31446;
  const double q_creep = 2.4e5;  // J/mol activation energy for lattice self-diffusion
  const double sig_creep = std::max(5.0, sig_m + 0.5 * sig_a);
  if (th > 0.32) {
    s.creep_strain_rate_1_s = 1.8e-4 * std::pow(sig_creep / 100.0, 4.6) * std::exp(-q_creep / (kR * cfg_.temperature_k));
    // Larson-Miller Parameter: LMP = T[K] * (20 + log10(t_r[hr])) ~ 22000 - 3800 * log10(sig_MPa)
    const double lmp = std::clamp(26500.0 - 3400.0 * std::log10(std::max(10.0, sig_creep)), 12000.0, 32000.0);
    const double log10_tr = std::clamp(lmp / cfg_.temperature_k - 20.0, -1.0, 8.0);
    s.larson_miller_hours = std::pow(10.0, log10_tr);
  } else {
    s.creep_strain_rate_1_s = 0.0;
    s.larson_miller_hours = 1.0e8;
  }

  s.degraded_sf = curve_.empty() ? 10.0 : curve_.back().safety_factor;
  s.fracture_predicted = ruptured || (s.degraded_sf < 1.0) || (s.larson_miller_hours < 2000.0);
  summary_ = s;
  return s;
}

}  // namespace ms
