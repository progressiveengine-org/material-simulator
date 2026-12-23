// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <string_view>

namespace ms {

/// High-Pressure Die Casting (HPDC) & Press Mold Solidification Specification.
struct HpdcProcessSpec {
  std::string_view alloy_name = "AlSi9Cu3 (ADC12)";
  double melt_density_kg_m3 = 2500.0;      // Liquid alloy density [kg/m^3]
  double solid_density_kg_m3 = 2740.0;     // Solid alloy density [kg/m^3] (volumetric shrinkage!)
  double melt_viscosity_pa_s = 0.0018;     // Dynamic melt viscosity [Pa*s]
  double pour_temp_k = 953.15;             // 680 C melt injection temperature [K]
  double liquidus_temp_k = 863.15;         // 590 C liquidus [K]
  double solidus_temp_k = 798.15;          // 525 C solidus (mushy range = 65 K) [K]
  double latent_heat_j_kg = 3.89e5;        // Latent heat of fusion [J/kg]
  double specific_heat_j_kgk = 960.0;      // Melt/solid specific heat [J/(kg*K)]

  // H13 tool steel mold & injection parameters
  double mold_initial_temp_k = 493.15;     // 220 C preheated H13 die [K]
  double mold_htc_w_m2k = 12000.0;         // Die-melt interfacial heat transfer coeff [W/(m^2*K)]
  double injection_pressure_pa = 70.0e6;   // 70 MPa intensification pressure [Pa]
  double gate_thickness_m = 0.0020;        // 2.0 mm ingate slot [m]
  double gate_area_m2 = 1.6e-4;            // Gate cross-section [m^2]
  double cavity_volume_m3 = 4.5e-4;        // 450 cm^3 automotive housing casting [m^3]
  double wall_thickness_m = 0.005;         // Representative casting wall thickness [m]
};

struct HpdcProcessResult {
  double gate_velocity_m_s = 0.0;          // Bernoulli-viscous melt velocity through gate [m/s]
  double gate_reynolds_number = 0.0;       // Re > 2300 turbulent / atomized spray fill
  double cavity_fill_time_s = 0.0;         // Total mold fill duration [s]
  double solidification_time_s = 0.0;      // Chvorinov-Stefan solidification time [s]
  double volumetric_shrinkage_pct = 0.0;   // Uncompensated phase shrinkage [%]
  double predicted_porosity_pct = 0.0;     // Combined entrapped gas + shrinkage porosity [%]
  double hot_tearing_risk_index = 0.0;     // RDG mushy-zone crack susceptibility (>= 1.0 = hot tear)
  double h13_mold_thermal_shock_mpa = 0.0; // Biaxial surface thermal stress in H13 steel die [MPa]
  bool cold_shut_risk = false;             // True if fill_time approaches/exceeds freezing time
  bool hot_tearing_predicted = false;
};

/// Evaluates HPDC mold filling velocity, turbulent atomization regime, Stefan-Chvorinov
/// solidification time, shrinkage & gas porosity, RDG hot-tearing crack index, and H13
/// tool-steel die thermal shock stress.
[[nodiscard]] HpdcProcessResult evaluateHpdcCasting(const HpdcProcessSpec& spec) noexcept;

}  // namespace ms
