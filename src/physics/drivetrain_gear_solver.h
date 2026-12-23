// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

/// Parametric involute gear mesh & automotive differential load specification (ISO 6336 baseline).
struct GearPairSpec {
  double module_m = 0.004;          // Normal module m_n [m] (4 mm typical passenger/truck diff)
  int teeth_pinion = 17;            // Driving pinion tooth count z_1
  int teeth_gear = 41;              // Driven ring/differential gear tooth count z_2
  double face_width_m = 0.032;      // Active tooth face width b [m]
  double pressure_angle_deg = 20.0; // Standard involute pressure angle alpha [deg]
  double helix_angle_deg = 15.0;    // Helix/spiral angle beta [deg] (0 = straight spur)
  double input_torque_nm = 450.0;   // Pinion torque T_1 [N*m]
  double input_rpm = 2500.0;        // Pinion rotational speed [rpm]
  double friction_coeff = 0.06;     // Lubricated EHL (~0.04-0.08) vs dry (~0.18-0.35)
  double bulk_oil_temp_k = 353.15;  // 80 C transmission oil temperature [K]
  double application_factor_ka = 1.25; // Shock/load factor K_A (automotive dynamic peak)
};

struct GearStressWearResult {
  double pitch_diameter_pinion_m = 0.0;
  double tangential_force_n = 0.0;
  double pitch_line_velocity_m_s = 0.0;
  double hertz_contact_pressure_pa = 0.0;   // ISO 6336-2 p_H [Pa]
  double tooth_root_bending_pa = 0.0;       // Lewis / ISO 6336-3 sigma_F [Pa]
  double blok_flash_temp_rise_k = 0.0;      // Peak Blok contact flash temperature Delta T [K]
  double peak_contact_temp_k = 0.0;         // bulk_oil_temp_k + blok_flash_temp_rise_k [K]
  double archard_wear_depth_per_1m_cycles_m = 0.0;
  double safety_factor_bending = 0.0;
  double safety_factor_contact = 0.0;
  double bending_fatigue_cycles = 0.0;
  bool scuffing_risk = false;
  bool root_fracture_risk = false;
};

/// Evaluates ISO 6336-inspired Hertz contact pressure, tooth-root bending stress,
/// Blok flash temperature, Archard flank wear per 10^6 cycles, and Basquin fatigue life.
[[nodiscard]] GearStressWearResult evaluateGearPairStressWear(
    const MaterialSpec& gear_mat,
    const ArchardFatigueParams& wear_fatigue,
    const GearPairSpec& gear) noexcept;

}  // namespace ms
