// SPDX-License-Identifier: AGPL-3.0-only
// C-ABI WebAssembly / FFI bridge exposing Material Simulator C++26 core physics
// (`MasonryWallSimulator`, `HydraulicPressSpecimenSolver`, `BendingCrackForecast`)
// to Emscripten WASM and native hosts without duplicating solver math.

#include <cmath>
#include <cstdint>
#include <memory>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/bending_crack_forecast.h"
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

}  // extern "C"
