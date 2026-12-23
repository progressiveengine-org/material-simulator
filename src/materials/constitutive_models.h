// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cmath>
#include <cstddef>
#include <string_view>

#include "core/invariants.h"

namespace ms {

/// Johnson-Cook plasticity & fracture model (metals under high strain rate,
/// ballistic impact, hydraulic forging/crushing, and CNC orthogonal cutting).
/// Flow stress: sigma_y = (A + B * eps_p^n) * (1 + C * ln(eps_dot*)) * (1 - T*^m)
/// Fracture strain: eps_f = (D1 + D2 * exp(D3 * sigma*)) * (1 + D4 * ln(eps_dot*)) * (1 + D5 * T*)
struct JohnsonCookParams {
  std::string_view material_id;
  double A_pa;            // Initial yield stress [Pa]
  double B_pa;            // Strain hardening coefficient [Pa]
  double n;               // Strain hardening exponent [-]
  double C;               // Strain-rate sensitivity [-]
  double m;               // Thermal softening exponent [-]
  double T_ref_k;         // Reference temperature [K]
  double T_melt_k;        // Melting temperature [K]
  double eps_dot_0_s1;    // Reference plastic strain rate [1/s]
  double D1;              // Fracture constants D1..D5
  double D2;
  double D3;
  double D4;
  double D5;
  std::string_view provenance_ref;

  [[nodiscard]] bool validateInvariants() const noexcept;

  /// Evaluates von Mises flow stress [Pa] at equivalent plastic strain `eps_p`,
  /// strain rate `eps_dot_s1` [1/s], and absolute temperature `temp_k` [K].
  [[nodiscard]] double flowStressPa(double eps_p, double eps_dot_s1, double temp_k) const noexcept;

  /// Evaluates equivalent plastic fracture strain at stress triaxiality
  /// `sigma_star = sigma_m / sigma_eq`, strain rate `eps_dot_s1`, and `temp_k`.
  [[nodiscard]] double fractureStrain(double sigma_star, double eps_dot_s1, double temp_k) const noexcept;
};

/// Mie-Gruneisen linear Us-Up Hugoniot equation of state for shocked solids
/// (ballistic impact, explosive shock, hypervelocity compression).
/// Us = c0 + s * Up
struct MieGruneisenEOS {
  std::string_view material_id;
  double rho0_kg_m3;      // Reference density [kg/m^3]
  double c0_m_s;          // Bulk sound speed [m/s]
  double s;               // Linear Hugoniot slope [-]
  double gamma0;          // Reference Gruneisen parameter [-]
  std::string_view provenance_ref;

  [[nodiscard]] bool validateInvariants() const noexcept;

  /// Evaluates shock pressure [Pa] for current density `rho_kg_m3` and specific
  /// internal energy `e_j_kg` [J/kg] (compression mu = rho/rho0 - 1 >= 0,
  /// tension uses elastic bulk release K0 * mu with linear tension cap).
  [[nodiscard]] double pressurePa(double rho_kg_m3, double e_j_kg) const noexcept;
};

/// Johnson-Holmquist 2 (JH-2) brittle ceramic & glass constitutive model
/// (SiC, B4C, Al2O3 armor tiles and soda-lime glass under ballistic/press loads).
struct JohnsonHolmquist2Params {
  std::string_view material_id;
  double density_kg_m3;
  double shear_modulus_pa;
  double hugoniot_elastic_limit_pa; // HEL [Pa]
  double p_hel_pa;                  // Pressure at HEL [Pa]
  double tensile_strength_pa;       // Hydrostatic tensile limit T [Pa]
  double A;                         // Intact strength coefficient
  double N;                         // Intact strength exponent
  double B;                         // Fractured strength coefficient
  double M;                         // Fractured strength exponent
  double C;                         // Strain-rate sensitivity
  double sf_max;                    // Normalized maximum fractured strength
  double D1;                        // Damage constant 1
  double D2;                        // Damage constant 2
  std::string_view provenance_ref;

  [[nodiscard]] bool validateInvariants() const noexcept;

  /// Evaluates normalized & dimensional equivalent strength [Pa] as a function of
  /// hydrostatic pressure `p_pa`, strain rate `eps_dot_s1`, and damage `D in [0, 1]`.
  [[nodiscard]] double equivalentStrengthPa(double p_pa, double eps_dot_s1, double damage) const noexcept;
};

/// Archard sliding wear + Basquin S-N cyclic fatigue model (automotive
/// differentials, gear teeth, bearings, press dies, CNC tool flanks).
struct ArchardFatigueParams {
  std::string_view material_id;
  double hardness_pa;              // Indentation hardness H [Pa]
  double archard_k;                // Dimensionless wear coefficient K [-]
  double friction_coeff;           // Dry/boundary Coulomb friction mu [-]
  double fatigue_strength_coeff_pa;// Basquin sigma_f' [Pa]
  double basquin_b;                // Basquin exponent b (< 0, typically -0.06..-0.12)
  double endurance_limit_pa;       // Endurance limit sigma_e [Pa] (0 if non-ferrous)
  std::string_view provenance_ref;

  [[nodiscard]] bool validateInvariants() const noexcept;

  /// Archard worn volume [m^3]: V = K * (F_n * s_slide) / H
  [[nodiscard]] double wornVolumeM3(double normal_force_n, double sliding_dist_m) const noexcept;

  /// Basquin high-cycle fatigue life (cycles to failure) at alternating stress
  /// amplitude `sigma_a_pa` [Pa]. Returns +inf when below endurance limit.
  [[nodiscard]] double cyclesToFailure(double sigma_a_pa) const noexcept;
};

// Provenance-verified seed constitutive catalogs for Phase 2 verification.
[[nodiscard]] const JohnsonCookParams* findJohnsonCook(std::string_view material_id) noexcept;
[[nodiscard]] const MieGruneisenEOS* findMieGruneisen(std::string_view material_id) noexcept;
[[nodiscard]] const JohnsonHolmquist2Params* findJH2Ceramic(std::string_view material_id) noexcept;
[[nodiscard]] const ArchardFatigueParams* findArchardFatigue(std::string_view material_id) noexcept;

}  // namespace ms
