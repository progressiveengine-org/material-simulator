// SPDX-License-Identifier: AGPL-3.0-only
#include <cmath>
#include <filesystem>
#include <iostream>

#include "materials/constitutive_models.h"
#include "materials/material_registry.h"
#include "materials/material_spec.h"
#include "physics/progressive_fracture_solver.h"

namespace {

bool check(bool cond, const char* msg) {
  if (!cond) {
    std::cerr << "FAIL: " << msg << "\n";
    return false;
  }
  return true;
}

}  // namespace

int main() {
  bool ok = true;

  // 1. Verify MaterialRegistry loads CODATA 2022 + 118 elements + MP DFT elastic tensors
  ms::MaterialRegistry reg;
  const std::filesystem::path datasets_dir = std::filesystem::path(MS_SOURCE_DIR) / "research/datasets";
  ok &= check(reg.loadOpenDatasets(datasets_dir), "Load open datasets JSON tables");
  ok &= check(reg.constantCount() >= 20, "CODATA 2022 constants loaded");
  ok &= check(reg.elementCount() == 118, "All 118 periodic elements loaded");
  ok &= check(reg.dftCompoundCount() >= 50, "Materials Project DFT elastic compounds loaded");

  const auto* c_light = reg.findConstant("speed of light in vacuum");
  ok &= check(c_light != nullptr && std::abs(c_light->value - 299792458.0) < 1e-6, "CODATA speed of light exact");

  const auto* iron = reg.findElementBySymbol("Fe");
  ok &= check(iron != nullptr && iron->atomic_number == 26 && iron->melting_point_k.value_or(0.0) > 1700.0,
              "Iron element (Z=26) metadata valid");

  const auto* dft_sic = reg.findDftCompound("SiC");
  ok &= check(dft_sic != nullptr && dft_sic->youngsModulusPa() > 350.0e9 && dft_sic->youngsModulusPa() < 500.0e9,
              "DFT SiC VRH Young's modulus in physical 350-500 GPa range");

  // 2. Verify MasonryWallSimulator: stable self-weight vs overloaded progressive collapse
  const auto* brick = ms::findSeedMaterial("clay_brick_common");
  ok &= check(brick != nullptr, "Clay brick seed material present");
  if (brick != nullptr) {
    ms::MasonryWallConfig stable_cfg;
    stable_cfg.cols = 6;
    stable_cfg.rows = 8;
    stable_cfg.top_surcharge_pa = 50.0e3;  // Mild 50 kPa roof load -> safe
    ms::MasonryWallSimulator stable_wall(*brick, stable_cfg);
    const auto s_stable = stable_wall.step(0.02);
    ok &= check(!s_stable.collapse_initiated && s_stable.broken_bonds == 0 && s_stable.min_safety_factor > 10.0,
                "Normal-load brick wall stays intact with high safety factor");

    // Extreme overload (30 MPa > 20 MPa brick compressive strength) triggers sequential collapse
    ms::MasonryWallConfig overload_cfg = stable_cfg;
    overload_cfg.top_surcharge_pa = 30.0e6;
    overload_cfg.mode = ms::SimulationMode::HighPrecision;
    ms::MasonryWallSimulator failing_wall(*brick, overload_cfg);
    ms::MasonryStepSummary s_fail{};
    for (int step_i = 0; step_i < 15; ++step_i) {
      s_fail = failing_wall.step(0.02);
    }
    ok &= check(s_fail.collapse_initiated && s_fail.crushed_bricks > 0 && s_fail.broken_bonds > 0,
                "Overloaded brick wall crushes and ruptures mortar bonds sequentially");
    ok &= check(s_fail.mean_y_displacement_m > 0.001, "Unsupported bricks dynamically settle/fall under gravity");
  }

  // 3. Verify HydraulicPressSpecimenSolver: 500-ton ductile metal barreling & heating vs brittle shatter
  const auto* al_jc = ms::findJohnsonCook("al_6061_t6");
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* glass = ms::findSeedMaterial("glass_soda_lime");
  ok &= check(al_jc != nullptr && steel != nullptr && glass != nullptr, "Press specimen materials present");
  if (al_jc != nullptr && steel != nullptr && glass != nullptr) {
    // 500-ton press compressing aluminum cylinder -> ductile barreling + adiabatic heating
    ms::MaterialSpec al_mat = *steel;
    al_mat.id = "al_6061_t6";
    al_mat.density_kg_m3 = 2700.0;
    al_mat.youngs_modulus_pa = 68.9e9;
    al_mat.poissons_ratio = 0.33;
    al_mat.specific_heat_j_kgk = 896.0;

    ms::HydraulicPressConfig press_cfg;
    press_cfg.max_force_n = 5.0e6;  // 500 tons
    press_cfg.platen_speed_m_s = 0.05;
    press_cfg.mode = ms::SimulationMode::HighPrecision;

    ms::HydraulicPressSpecimenSolver ductile_press(al_mat, al_jc, press_cfg);
    ms::HydraulicPressState st_duct{};
    for (int i = 0; i < 16; ++i) {
      st_duct = ductile_press.step(0.05);  // ~40% compression
    }
    ok &= check(st_duct.yielded && st_duct.barreling_ratio > 1.15, "500t press produces ductile plastic barreling");
    ok &= check(st_duct.temperature_k > press_cfg.ambient_temp_k + 20.0,
                "Plastic work produces measurable adiabatic heating (> +20 K)");
    ok &= check(!st_duct.platen_stalled_at_tonnage_limit, "500t press easily overcomes 60 mm Al cylinder");

    // Same press crushing clay brick cylinder -> sudden catastrophic brittle shatter
    ms::HydraulicPressSpecimenSolver brittle_press(*brick, nullptr, press_cfg);
    ms::HydraulicPressState st_brittle{};
    for (int i = 0; i < 6; ++i) {
      st_brittle = brittle_press.step(0.01);
    }
    ok &= check(st_brittle.fractured_or_shattered && st_brittle.damage == 1.0,
                "Hydraulic press shatters brittle clay brick cleanly");
  }

  if (!ok) {
    return 1;
  }
  std::cout << "PASS: MaterialRegistry (CODATA+118 elements+DFT), MasonryWall progressive collapse, and 500t HydraulicPress tests passed\n";
  return 0;
}
