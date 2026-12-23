// SPDX-License-Identifier: AGPL-3.0-only
// C-ABI WebAssembly / FFI bridge exposing Material Simulator C++26 core physics
// (`MasonryWallSimulator`, `HydraulicPressSpecimenSolver`, `BendingCrackForecast`)
// to Emscripten WASM and native hosts without duplicating solver math.

#include <cmath>
#include <cstdint>
#include <memory>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/bending_crack_forecast.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/progressive_fracture_solver.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define MS_WASM_EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define MS_WASM_EXPORT
#endif

extern "C" {

MS_WASM_EXPORT double ms_eval_johnson_cook_mpa(
    const char* material_id,
    double eps_p,
    double eps_dot_s1,
    double temp_k) {
  if (material_id == nullptr) return -1.0;
  const auto* jc = ms::findJohnsonCook(material_id);
  if (jc == nullptr) return -1.0;
  return jc->flowStressPa(eps_p, eps_dot_s1, temp_k) * 1.0e-6;
}

MS_WASM_EXPORT double ms_eval_cantilever_crack_risk(
    const char* material_id,
    double span_m,
    double width_m,
    double thickness_m,
    double pressure_pa) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (mat == nullptr) return -1.0;
  const ms::RectangularBeamSpec slab{span_m, width_m, thickness_m, 5.0 / 6.0};
  return ms::forecastCantileverSlab(*mat, slab, pressure_pa, true).crack_risk_index;
}

MS_WASM_EXPORT double ms_eval_vacuum_holding_shear_n(
    double area_m2,
    double delta_p_pa,
    double mu_static) {
  return ms::vacuumTableMaxHoldingShearN(area_m2, delta_p_pa, mu_static);
}

MS_WASM_EXPORT double ms_eval_rha_penetration_mm(
    const char* projectile_id,
    double rha_thickness_mm,
    double range_m,
    double obliquity_deg) {
  if (projectile_id == nullptr) return -1.0;
  const auto* proj = ms::findSeedProjectile(projectile_id);
  if (proj == nullptr) return -1.0;
  std::vector<ms::ArmorLayerSpec> stack = {
      {"RHA", rha_thickness_mm * 1e-3, 7850.0, 950.0e6, false, false, false, 0.0},
  };
  return ms::evaluateTerminalImpact(*proj, stack, range_m, obliquity_deg).estimated_penetration_rha_m * 1000.0;
}

MS_WASM_EXPORT double ms_eval_gear_hertz_mpa(
    double torque_nm,
    double rpm,
    double module_mm,
    double friction_coeff) {
  const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* wf = ms::findArchardFatigue("steel_4340_drivetrain");
  if (!mat || !wf) return -1.0;
  ms::GearPairSpec gear;
  gear.module_m = module_mm * 1e-3;
  gear.input_torque_nm = torque_nm;
  gear.input_rpm = rpm;
  gear.friction_coeff = friction_coeff;
  return ms::evaluateGearPairStressWear(*mat, *wf, gear).hertz_contact_pressure_pa * 1e-6;
}

}  // extern "C"
