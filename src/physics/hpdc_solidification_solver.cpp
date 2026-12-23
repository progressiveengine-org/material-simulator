// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/hpdc_solidification_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

HpdcProcessResult evaluateHpdcCasting(const HpdcProcessSpec& spec) noexcept {
  const double rho_l = std::max(100.0, spec.melt_density_kg_m3);
  const double rho_s = std::max(rho_l, spec.solid_density_kg_m3);
  const double dp = std::max(1e4, spec.injection_pressure_pa);

  // 1. Gate velocity (discharge coefficient C_d ~ 0.62 for sharp HPDC steel runner/gate)
  //    and Reynolds number based on hydraulic diameter D_h ~ 2 * gate_thickness
  const double v_gate = 0.62 * std::sqrt((2.0 * dp) / rho_l);
  const double d_h = 2.0 * std::max(1e-4, spec.gate_thickness_m);
  const double re = (rho_l * v_gate * d_h) / std::max(1e-6, spec.melt_viscosity_pa_s);

  // 2. Cavity fill time
  const double q_vol = v_gate * std::max(1e-7, spec.gate_area_m2);
  const double fill_time = std::max(1e-6, spec.cavity_volume_m3) / std::max(1e-9, q_vol);

  // 3. Interfacial-resistance-controlled Stefan/Chvorinov solidification time for thin wall (half-thickness s = wall/2):
  //    Total heat removed per unit area = rho_s * s * (L_f + c_p * (T_pour - T_solidus))
  //    Heat flux q'' = h_mold * (T_avg_freeze - T_mold)
  const double half_wall = 0.5 * std::max(5e-4, spec.wall_thickness_m);
  const double superheat = std::max(0.0, spec.pour_temp_k - spec.solidus_temp_k);
  const double total_enthalpy_j_kg = spec.latent_heat_j_kg + spec.specific_heat_j_kgk * superheat;
  const double t_freeze_mid = 0.5 * (spec.liquidus_temp_k + spec.solidus_temp_k);
  const double delta_t_mold = std::max(20.0, t_freeze_mid - spec.mold_initial_temp_k);
  const double heat_flux = std::max(100.0, spec.mold_htc_w_m2k) * delta_t_mold;
  const double solid_time = (rho_s * half_wall * total_enthalpy_j_kg) / heat_flux;

  // 4. Volumetric shrinkage & predicted porosity (higher intensification pressure compresses gas pores
  //    and feeds mushy shrinkage, whereas excessive turbulent gate velocity > 55 m/s entraps air)
  const double vol_shrink_pct = ((rho_s - rho_l) / rho_s) * 100.0;
  const double pressure_comp_factor = 1.0 / (1.0 + (dp / 25.0e6));
  const double air_entrap_pct = (v_gate > 45.0) ? (0.045 * (v_gate - 45.0)) : (0.01 * v_gate);
  const double porosity_pct = std::clamp(vol_shrink_pct * 0.45 * pressure_comp_factor + air_entrap_pct, 0.05, 18.0);

  // 5. Rappaz-Drezet-Gremaud (RDG) inspired hot-tearing susceptibility index:
  //    scales with freezing range Delta T_mushy, wall thickness cooling gradient, and low intensification feeding
  const double mushy_range_k = std::max(1.0, spec.liquidus_temp_k - spec.solidus_temp_k);
  const double hot_tear_idx = (mushy_range_k / 85.0) * (1.0 + 0.6 * pressure_comp_factor) * (delta_t_mold / 450.0);

  // 6. H13 tool-steel die surface biaxial thermal shock stress:
  //    sigma_th = E_H13 * alpha_H13 * Delta T_surface / (1 - nu_H13)
  constexpr double kH13E = 210.0e9;
  constexpr double kH13Alpha = 11.5e-6;
  constexpr double kH13Nu = 0.30;
  // Contact interface temperature jump ~ 0.55 * (T_pour - T_mold) for Al-melt on H13 steel
  const double surf_jump_k = 0.55 * std::max(0.0, spec.pour_temp_k - spec.mold_initial_temp_k);
  const double thermal_shock_mpa = ((kH13E * kH13Alpha * surf_jump_k) / (1.0 - kH13Nu)) * 1e-6;

  return HpdcProcessResult{
      .gate_velocity_m_s = v_gate,
      .gate_reynolds_number = re,
      .cavity_fill_time_s = fill_time,
      .solidification_time_s = solid_time,
      .volumetric_shrinkage_pct = vol_shrink_pct,
      .predicted_porosity_pct = porosity_pct,
      .hot_tearing_risk_index = hot_tear_idx,
      .h13_mold_thermal_shock_mpa = thermal_shock_mpa,
      .cold_shut_risk = (fill_time > 0.35 * solid_time),
      .hot_tearing_predicted = (hot_tear_idx >= 1.0),
  };
}

}  // namespace ms
