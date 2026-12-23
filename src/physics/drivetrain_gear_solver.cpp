// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/drivetrain_gear_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

GearStressWearResult evaluateGearPairStressWear(
    const MaterialSpec& gear_mat,
    const ArchardFatigueParams& wear_fatigue,
    const GearPairSpec& gear) noexcept {
  constexpr double kDegToRad = std::numbers::pi / 180.0;

  const double m_n = std::max(1e-4, gear.module_m);
  const double z1 = static_cast<double>(std::max(6, gear.teeth_pinion));
  const double z2 = static_cast<double>(std::max(6, gear.teeth_gear));
  const double u = z2 / z1;  // Gear ratio
  const double b = std::max(1e-4, gear.face_width_m);
  const double alpha = std::clamp(gear.pressure_angle_deg, 14.5, 30.0) * kDegToRad;
  const double beta = std::clamp(gear.helix_angle_deg, 0.0, 45.0) * kDegToRad;

  const double m_t = m_n / std::cos(beta);
  const double d1 = m_t * z1;
  const double r1 = 0.5 * d1;
  const double ft = (std::abs(gear.input_torque_nm) / r1) * std::max(1.0, gear.application_factor_ka);
  const double omega1 = (std::abs(gear.input_rpm) * 2.0 * std::numbers::pi) / 60.0;
  const double v_pitch = omega1 * r1;

  // Equivalent elastic modulus E* for identical mating gear steels: E* = E / (2 * (1 - nu^2))
  const double e_star = gear_mat.youngs_modulus_pa / (2.0 * (1.0 - gear_mat.poissons_ratio * gear_mat.poissons_ratio));

  // Equivalent curvature radius at pitch point: R_eq = (r1 * sin(alpha) * u) / (1 + u)
  const double rho1 = r1 * std::sin(alpha) / std::cos(beta);
  const double rho2 = rho1 * u;
  const double r_eq = (rho1 * rho2) / std::max(1e-6, rho1 + rho2);

  // Normal load per unit face width w_n = F_t / (b * cos(alpha) * cos(beta))
  const double fn = ft / std::max(0.2, std::cos(alpha) * std::cos(beta));
  const double w_n = fn / b;

  // Hertzian line-contact half-width a_H and peak contact pressure p_H (ISO 6336-2)
  const double a_h = std::sqrt((4.0 * w_n * r_eq) / (std::numbers::pi * e_star));
  const double p_h = (2.0 * w_n) / std::max(1e-9, std::numbers::pi * a_h);

  // Lewis / ISO 6336-3 tooth-root bending stress sigma_F = (F_t / (b * m_n)) * Y_F * Y_S * Y_beta
  // Empirical form+stress-correction product Y_F * Y_S ~ 2.15 + 14.0 / z1 (20 deg full-depth involute)
  const double y_fs = 2.15 + (14.0 / z1);
  const double y_beta = 1.0 - (gear.helix_angle_deg / 120.0);
  const double sigma_f = (ft / (b * m_n)) * y_fs * std::max(0.75, y_beta);

  // Blok flash temperature rise at tip/root sliding (~0.25 * v_pitch relative sliding speed):
  // Delta T_flash = 1.11 * mu * w_n * |v_1 - v_2| / (b_M * sqrt(a_H * v_roll))
  // Thermal effusivity b_M = sqrt(k * rho * c_p) [W * s^0.5 / (m^2 * K)]
  const double b_m = std::sqrt(
      std::max(1.0, gear_mat.thermal_conductivity_w_mk * gear_mat.density_kg_m3 * gear_mat.specific_heat_j_kgk));
  const double v_slide = 0.25 * v_pitch;
  const double v_roll = std::max(0.05, v_pitch * std::sin(alpha));
  const double q_fric = std::max(0.0, gear.friction_coeff) * w_n * v_slide;
  const double flash_dt = (q_fric > 0.0)
                              ? ((0.78 * q_fric) / (b_m * std::sqrt(std::max(1e-9, 2.0 * a_h * v_roll))))
                              : 0.0;
  const double peak_temp_k = gear.bulk_oil_temp_k + flash_dt;

  // Archard flank wear depth per 1,000,000 mesh cycles (sliding stroke per mesh ~ 0.15 * m_n)
  const double slide_per_cycle_m = 0.15 * m_n;
  const double wear_vol_1m = wear_fatigue.wornVolumeM3(fn, slide_per_cycle_m * 1.0e6);
  const double flank_area_m2 = std::max(1e-7, b * (2.2 * m_n));
  const double wear_depth_1m_m = wear_vol_1m / flank_area_m2;

  // Safety factors & Basquin bending fatigue life (allowable contact stress ~ 0.42 * H_indentation)
  const double allowable_contact_pa = 0.42 * wear_fatigue.hardness_pa;
  const double sf_bend = (sigma_f > 0.0) ? (gear_mat.yield_strength_pa / sigma_f) : 1000.0;
  const double sf_cont = (p_h > 0.0) ? (allowable_contact_pa / p_h) : 1000.0;
  const double n_bend = wear_fatigue.cyclesToFailure(sigma_f);

  return GearStressWearResult{
      .pitch_diameter_pinion_m = d1,
      .tangential_force_n = ft,
      .pitch_line_velocity_m_s = v_pitch,
      .hertz_contact_pressure_pa = p_h,
      .tooth_root_bending_pa = sigma_f,
      .blok_flash_temp_rise_k = flash_dt,
      .peak_contact_temp_k = peak_temp_k,
      .archard_wear_depth_per_1m_cycles_m = wear_depth_1m_m,
      .safety_factor_bending = sf_bend,
      .safety_factor_contact = sf_cont,
      .bending_fatigue_cycles = n_bend,
      .scuffing_risk = (peak_temp_k > 473.15),  // > 200 C oil film breakdown threshold
      .root_fracture_risk = (sf_bend < 1.0),
  };
}

}  // namespace ms
