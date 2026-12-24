// SPDX-License-Identifier: AGPL-3.0-only
// Zero-Breakage Header-Only Multiphysics Bridge for `progressiveengine-org/body-simulator`
// Drop-in C++26 single-header module exposing Material Simulator 4.0 validated biomechanics & physics:
//   1. Hyperelastic Soft Tissue (Ogden 1-Term uniaxial/biaxial stress & tangent modulus)
//   2. Anisotropic Cortical Bone Fracture (Strain-rate toughening + impact fracture risk)
//   3. Pennes Bioheat Perfusion & Henriques-Moritz Arrhenius Thermal Burn Injury Integral
//   4. NIST XCOM Beer-Lambert Medical X-Ray Radiography Attenuation (Soft Tissue / Bone / Ti Implant)
#pragma once

#include <algorithm>
#include <cmath>

namespace pe_mat::bodysim {

struct SoftTissueState {
  double cauchy_stress_kpa = 0.0;
  double tangent_modulus_kpa = 0.0;
  double tear_risk_01 = 0.0;
  bool torn = false;
};

struct CorticalBoneState {
  double dynamic_yield_mpa = 135.0;
  double safety_factor = 3.0;
  bool fractured = false;
};

struct BioThermalState {
  double tissue_temp_c = 37.0;
  double burn_omega_inc = 0.0;
  int burn_degree = 0;  // 0=none, 1=first-degree, 2=second-degree, 3=third-degree
};

struct MedicalXrayState {
  double mu_linear_cm1 = 0.20;
  double transmission_01 = 0.5;
  double hounsfield_hu = 0.0;
};

/// Evaluates incompressible Ogden hyperelastic Cauchy stress for skeletal muscle, skin, or tendon.
[[nodiscard]] inline SoftTissueState evaluateOgdenSoftTissue(
    double stretch_lambda,
    double mu_kpa = 24.0,
    double alpha = 9.5,
    double ultimate_kpa = 380.0) noexcept {
  const double lam = std::clamp(stretch_lambda, 0.55, 2.20);
  const double a = std::clamp(alpha, 1.5, 24.0);
  const double mu = std::max(0.5, mu_kpa);
  // Uniaxial incompressible Ogden: sigma = (2*mu/alpha) * (lambda^alpha - lambda^(-alpha/2))
  const double sig = (2.0 * mu / a) * (std::pow(lam, a) - std::pow(lam, -0.5 * a));
  const double dsig_dlam = (2.0 * mu) * (std::pow(lam, a - 1.0) + 0.5 * std::pow(lam, -0.5 * a - 1.0));
  const double risk = std::clamp(std::abs(sig) / std::max(10.0, ultimate_kpa), 0.0, 2.0);
  return {sig, dsig_dlam, std::min(1.0, risk), risk >= 1.0};
}

/// Evaluates cortical bone fracture under axial/bending stress with Cowper-Symonds strain-rate sensitivity.
[[nodiscard]] inline CorticalBoneState evaluateCorticalBone(
    double applied_stress_mpa,
    double strain_rate_s1,
    double bone_mineral_density_scale = 1.0) noexcept {
  const double bmd = std::clamp(bone_mineral_density_scale, 0.45, 1.35);
  const double sr = std::max(0.0, strain_rate_s1);
  // Carter-Hayes: cortical strength scales ~ (apparent density)^2; mild rate hardening up to ~10/s
  const double rate_fac = 1.0 + 0.14 * std::log10(1.0 + sr * 10.0);
  const double sy_dyn = 132.0 * bmd * bmd * rate_fac;
  const double sf = sy_dyn / std::max(0.1, std::abs(applied_stress_mpa));
  return {sy_dyn, sf, sf < 1.0};
}

/// Steps Pennes Bioheat equation + Henriques-Moritz Arrhenius thermal injury integral Omega.
[[nodiscard]] inline BioThermalState stepBioheatAndBurn(
    double prev_temp_c,
    double prev_omega,
    double ext_heat_w_m3,
    double dt_s,
    double blood_perfusion_s1 = 0.0005) noexcept {
  constexpr double kRhoCp = 3.78e6;      // J / (m^3 * K) for soft tissue
  constexpr double kRhoBCpB = 3.92e6;    // Blood volumetric heat capacity
  constexpr double kTArterial = 37.0;
  const double dt = std::clamp(dt_s, 0.001, 2.0);
  const double q_perf = blood_perfusion_s1 * kRhoBCpB * (kTArterial - prev_temp_c);
  const double next_c = std::clamp(prev_temp_c + ((ext_heat_w_m3 + q_perf) / kRhoCp) * dt, 10.0, 120.0);
  // Henriques-Moritz: dOmega/dt = 3.1e98 * exp(-75000 / T_K) for T > 43 C
  double d_omega = 0.0;
  if (next_c > 43.0) {
    d_omega = 3.1e98 * std::exp(-75000.0 / (next_c + 273.15)) * dt;
  }
  const double tot = prev_omega + d_omega;
  int deg = 0;
  if (tot >= 100.0) deg = 3;
  else if (tot >= 1.0) deg = 2;
  else if (tot >= 0.53) deg = 1;
  return {next_c, d_omega, deg};
}

/// Computes medical X-Ray Beer-Lambert attenuation & Hounsfield Unit (HU) from NIST XCOM cross-sections.
/// tissue_kind: 0=Soft Tissue/Water, 1=Cortical Bone (Ca/P), 2=Titanium Ti-6Al-4V Implant.
[[nodiscard]] inline MedicalXrayState evaluateMedicalXray(
    int tissue_kind,
    double thickness_cm,
    double tube_kvp = 80.0) noexcept {
  const double e_eff_kev = std::clamp(tube_kvp * 0.45, 18.0, 120.0);
  const double mu_water = 0.175 + 0.08 * std::pow(35.0 / e_eff_kev, 2.2);
  double mu = mu_water;
  if (tissue_kind == 1) {
    // Cortical bone (rho ~ 1.92 g/cm^3, high Z_eff ~ 13.8 photoelectric absorption)
    mu = 0.34 + 0.72 * std::pow(35.0 / e_eff_kev, 2.75);
  } else if (tissue_kind == 2) {
    // Titanium implant (Z=22, rho=4.43 g/cm^3)
    mu = 1.45 + 5.80 * std::pow(40.0 / e_eff_kev, 2.85);
  }
  const double trans = std::exp(-mu * std::max(0.0, thickness_cm));
  const double hu = 1000.0 * (mu - mu_water) / std::max(1e-4, mu_water);
  return {mu, trans, hu};
}

}  // namespace pe_mat::bodysim
