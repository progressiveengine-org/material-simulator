// SPDX-License-Identifier: AGPL-3.0-only
#include "materials/constitutive_models.h"

#include <algorithm>
#include <array>
#include <limits>

namespace ms {

bool JohnsonCookParams::validateInvariants() const noexcept {
  return !material_id.empty() &&
         !provenance_ref.empty() &&
         isFinitePositive(A_pa) &&
         std::isfinite(B_pa) && B_pa >= 0.0 &&
         std::isfinite(n) && n >= 0.0 &&
         std::isfinite(C) && C >= 0.0 &&
         isFinitePositive(m) &&
         isFinitePositive(T_ref_k) &&
         isFinitePositive(T_melt_k) && T_melt_k > T_ref_k &&
         isFinitePositive(eps_dot_0_s1);
}

double JohnsonCookParams::flowStressPa(double eps_p, double eps_dot_s1, double temp_k) const noexcept {
  const double ep = std::max(0.0, eps_p);
  const double strain_term = A_pa + B_pa * std::pow(ep, n);
  const double rate_ratio = std::max(1.0, eps_dot_s1 / eps_dot_0_s1);
  const double rate_term = 1.0 + C * std::log(rate_ratio);
  const double t_star = std::clamp((temp_k - T_ref_k) / (T_melt_k - T_ref_k), 0.0, 1.0);
  const double thermal_term = 1.0 - std::pow(t_star, m);
  return std::max(0.0, strain_term * rate_term * thermal_term);
}

double JohnsonCookParams::fractureStrain(double sigma_star, double eps_dot_s1, double temp_k) const noexcept {
  const double triax_term = D1 + D2 * std::exp(D3 * sigma_star);
  const double rate_ratio = std::max(1.0, eps_dot_s1 / eps_dot_0_s1);
  const double rate_term = 1.0 + D4 * std::log(rate_ratio);
  const double t_star = std::clamp((temp_k - T_ref_k) / (T_melt_k - T_ref_k), 0.0, 1.0);
  const double thermal_term = 1.0 + D5 * t_star;
  return std::max(1e-4, triax_term * rate_term * thermal_term);
}

bool MieGruneisenEOS::validateInvariants() const noexcept {
  return !material_id.empty() &&
         !provenance_ref.empty() &&
         rho0_kg_m3 >= PhysicalInvariants::kMinDensityKgM3 &&
         isFinitePositive(c0_m_s) &&
         std::isfinite(s) && s >= 0.0 && s < 5.0 &&
         std::isfinite(gamma0) && gamma0 >= 0.0;
}

double MieGruneisenEOS::pressurePa(double rho_kg_m3, double e_j_kg) const noexcept {
  const double rho = std::max(1e-6, rho_kg_m3);
  const double mu = (rho / rho0_kg_m3) - 1.0;
  const double k0 = rho0_kg_m3 * c0_m_s * c0_m_s;
  if (mu <= 0.0) {
    // Elastic tension / rarefaction branch
    return k0 * mu + gamma0 * rho0_kg_m3 * e_j_kg;
  }
  const double eta = 1.0 - (rho0_kg_m3 / rho);  // volumetric compression 1 - V/V0
  const double denom = std::max(1e-4, 1.0 - s * eta);
  const double p_hugoniot = (k0 * eta) / (denom * denom);
  const double e_hugoniot = 0.5 * p_hugoniot * eta / rho0_kg_m3;
  // Assume rho * Gamma = rho0 * Gamma0 = const
  return p_hugoniot + gamma0 * rho0_kg_m3 * (e_j_kg - e_hugoniot);
}

bool JohnsonHolmquist2Params::validateInvariants() const noexcept {
  return !material_id.empty() &&
         !provenance_ref.empty() &&
         isFinitePositive(density_kg_m3) &&
         isFinitePositive(shear_modulus_pa) &&
         isFinitePositive(hugoniot_elastic_limit_pa) &&
         isFinitePositive(p_hel_pa) &&
         isFinitePositive(tensile_strength_pa) &&
         isFinitePositive(A) && isFinitePositive(N) &&
         isFinitePositive(B) && isFinitePositive(M) &&
         std::isfinite(C) && C >= 0.0 &&
         isFinitePositive(sf_max);
}

double JohnsonHolmquist2Params::equivalentStrengthPa(double p_pa, double eps_dot_s1, double damage) const noexcept {
  const double d = std::clamp(damage, 0.0, 1.0);
  const double p_star = p_pa / p_hel_pa;
  const double t_star = tensile_strength_pa / p_hel_pa;
  const double rate_term = 1.0 + C * std::log(std::max(1.0, eps_dot_s1));

  // Intact normalized strength sigma_i*
  const double intact_base = std::max(0.0, p_star + t_star);
  const double sigma_i_star = A * std::pow(intact_base, N) * rate_term;

  // Fractured normalized strength sigma_f* (zero tensile cohesion)
  const double frac_base = std::max(0.0, p_star);
  const double sigma_f_star = std::min(sf_max, B * std::pow(frac_base, M) * rate_term);

  const double sigma_star = sigma_i_star - d * (sigma_i_star - sigma_f_star);
  // Sigma_HEL = 1.5 * (HEL - P_HEL)
  const double sigma_hel = std::max(1.0, 1.5 * (hugoniot_elastic_limit_pa - p_hel_pa));
  return std::max(0.0, sigma_star * sigma_hel);
}

bool ArchardFatigueParams::validateInvariants() const noexcept {
  return !material_id.empty() &&
         !provenance_ref.empty() &&
         isFinitePositive(hardness_pa) &&
         std::isfinite(archard_k) && archard_k >= 0.0 &&
         std::isfinite(friction_coeff) && friction_coeff >= 0.0 &&
         isFinitePositive(fatigue_strength_coeff_pa) &&
         std::isfinite(basquin_b) && basquin_b < 0.0 && basquin_b > -0.5 &&
         std::isfinite(endurance_limit_pa) && endurance_limit_pa >= 0.0;
}

double ArchardFatigueParams::wornVolumeM3(double normal_force_n, double sliding_dist_m) const noexcept {
  if (normal_force_n <= 0.0 || sliding_dist_m <= 0.0) {
    return 0.0;
  }
  return archard_k * (normal_force_n * sliding_dist_m) / hardness_pa;
}

double ArchardFatigueParams::cyclesToFailure(double sigma_a_pa) const noexcept {
  if (sigma_a_pa <= 0.0 || (endurance_limit_pa > 0.0 && sigma_a_pa <= endurance_limit_pa)) {
    return std::numeric_limits<double>::infinity();
  }
  // sigma_a = sigma_f' * (2 * N_f)^b  =>  N_f = 0.5 * (sigma_a / sigma_f')^(1/b)
  const double ratio = sigma_a_pa / fatigue_strength_coeff_pa;
  return std::max(0.5, 0.5 * std::pow(ratio, 1.0 / basquin_b));
}

namespace {

constexpr std::array<JohnsonCookParams, 4> kJohnsonCookCatalog = {{
    {
        "steel_4340_drivetrain",
        792.0e6, 510.0e6, 0.26, 0.014, 1.03,
        293.15, 1793.0, 1.0,
        0.05, 3.44, -2.12, 0.002, 0.61,
        "JohnsonCook1985:AISI4340-EngFractMech",
    },
    {
        "copper_ofhc",
        90.0e6, 292.0e6, 0.31, 0.025, 1.09,
        293.15, 1356.0, 1.0,
        0.54, 4.89, -3.03, 0.014, 1.12,
        "JohnsonCook1985:OFHC-Copper-EngFractMech",
    },
    {
        "al_6061_t6",
        324.0e6, 114.0e6, 0.42, 0.002, 1.34,
        293.15, 925.0, 1.0,
        -0.77, 1.45, -0.47, 0.0, 1.60,
        "Lesuer2001:Al6061T6-LLNL-OSTI",
    },
    {
        "ti_6al_4v",
        1098.0e6, 1092.0e6, 0.93, 0.014, 1.10,
        293.15, 1878.0, 1.0,
        -0.09, 0.25, -0.50, 0.014, 3.87,
        "Lesuer2000:Ti6Al4V-LLNL-OSTI",
    },
}};

constexpr std::array<MieGruneisenEOS, 3> kMieGruneisenCatalog = {{
    {"steel_4340_drivetrain", 7850.0, 4569.0, 1.49, 2.17, "Marsh1980:LANL-ShockHugoniot-IronSteel"},
    {"copper_ofhc", 8930.0, 3940.0, 1.489, 2.02, "Marsh1980:LANL-ShockHugoniot-Copper"},
    {"al_6061_t6", 2703.0, 5240.0, 1.40, 1.97, "Marsh1980:LANL-ShockHugoniot-Al6061"},
}};

constexpr std::array<JohnsonHolmquist2Params, 2> kJH2Catalog = {{
    {
        "ceramic_sic_armor",
        3163.0, 183.0e9, 14.567e9, 5.9e9, 0.37e9,
        0.96, 0.65, 0.35, 1.0, 0.009, 0.80, 0.48, 0.48,
        "Cronin2003:SiC-B-JH2-IntJImpactEng",
    },
    {
        "glass_soda_lime",
        2530.0, 30.4e9, 5.95e9, 2.92e9, 0.15e9,
        0.93, 0.77, 0.088, 0.35, 0.003, 0.50, 0.053, 0.85,
        "Holmquist1995:FloatGlass-JH2",
    },
}};

constexpr std::array<ArchardFatigueParams, 2> kArchardFatigueCatalog = {{
    {
        "steel_4340_drivetrain",
        3.5e9, 1.5e-5, 0.12, 1655.0e6, -0.076, 510.0e6,
        "ASM-Vol18-Vol19:AISI4340-Gear-Baseline",
    },
    {
        "steel_h13_die_mold",
        5.2e9, 8.0e-6, 0.15, 1950.0e6, -0.082, 620.0e6,
        "NADCA-ASM:H13-DieCastingMold-Baseline",
    },
}};

}  // namespace

const JohnsonCookParams* findJohnsonCook(std::string_view material_id) noexcept {
  for (const auto& p : kJohnsonCookCatalog) {
    if (p.material_id == material_id) return &p;
  }
  return nullptr;
}

const MieGruneisenEOS* findMieGruneisen(std::string_view material_id) noexcept {
  for (const auto& p : kMieGruneisenCatalog) {
    if (p.material_id == material_id) return &p;
  }
  return nullptr;
}

const JohnsonHolmquist2Params* findJH2Ceramic(std::string_view material_id) noexcept {
  for (const auto& p : kJH2Catalog) {
    if (p.material_id == material_id) return &p;
  }
  return nullptr;
}

const ArchardFatigueParams* findArchardFatigue(std::string_view material_id) noexcept {
  for (const auto& p : kArchardFatigueCatalog) {
    if (p.material_id == material_id) return &p;
  }
  return nullptr;
}

}  // namespace ms
