// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <string_view>

#include "core/invariants.h"

namespace ms {

/// Canonical SI constitutive & multiphysics baseline specification for a material.
/// Extended in Phase 2 with Johnson-Cook plasticity, JH-2 ceramic damage,
/// Mie-Gruneisen / JWL equations of state, Archard wear, EM/optical dispersion,
/// and multiscale CPFEM/MD/DFT tables.
struct MaterialSpec {
  std::string_view id;
  std::string_view display_name;
  MaterialClass material_class;

  // Baseline mechanical properties (SI: kg/m^3, Pa, dimensionless, J/m^2)
  double density_kg_m3;
  double youngs_modulus_pa;
  double poissons_ratio;
  double yield_strength_pa;
  double ultimate_tensile_pa;
  double compressive_strength_pa;
  double fracture_energy_j_m2;

  // Thermal properties (SI: K, W/(m*K), J/(kg*K), 1/K)
  double melting_or_decomp_k;
  double thermal_conductivity_w_mk;
  double specific_heat_j_kgk;
  double thermal_expansion_1_k;

  // Electromagnetic baseline (SI: S/m, dimensionless)
  double electrical_conductivity_s_m;
  double relative_permeability;
  double relative_permittivity;

  // Provenance citation identifier (e.g., NIST/ASM/Eurocode/DOI reference key)
  std::string_view provenance_ref;

  [[nodiscard]] constexpr double shearModulusPa() const noexcept {
    return youngs_modulus_pa / (2.0 * (1.0 + poissons_ratio));
  }

  [[nodiscard]] constexpr double bulkModulusPa() const noexcept {
    return youngs_modulus_pa / (3.0 * (1.0 - 2.0 * poissons_ratio));
  }

  [[nodiscard]] constexpr double longitudinalWaveSpeedMS() const noexcept {
    const double m = bulkModulusPa() + (4.0 / 3.0) * shearModulusPa();
    return std::sqrt(m / density_kg_m3);
  }

  [[nodiscard]] constexpr bool validateInvariants() const noexcept {
    return !id.empty() &&
           !display_name.empty() &&
           !provenance_ref.empty() &&
           density_kg_m3 >= PhysicalInvariants::kMinDensityKgM3 &&
           density_kg_m3 <= PhysicalInvariants::kMaxDensityKgM3 &&
           isFinitePositive(youngs_modulus_pa) &&
           isValidPoissonRatio(poissons_ratio) &&
           isFinitePositive(yield_strength_pa) &&
           isFinitePositive(ultimate_tensile_pa) &&
           isFinitePositive(compressive_strength_pa) &&
           isFinitePositive(fracture_energy_j_m2) &&
           isFinitePositive(melting_or_decomp_k) &&
           isFinitePositive(thermal_conductivity_w_mk) &&
           isFinitePositive(specific_heat_j_kgk) &&
           std::isfinite(thermal_expansion_1_k) &&
           std::isfinite(electrical_conductivity_s_m) && electrical_conductivity_s_m >= 0.0 &&
           isFinitePositive(relative_permeability) &&
           isFinitePositive(relative_permittivity);
  }
};

/// Returns the built-in Phase 1 seed material catalog (calibrated further in Phase 1/2).
[[nodiscard]] const MaterialSpec* seedMaterialCatalog(std::size_t& out_count) noexcept;

/// Lookup a seed material by canonical ASCII identifier (returns nullptr if missing).
[[nodiscard]] const MaterialSpec* findSeedMaterial(std::string_view id) noexcept;

}  // namespace ms
