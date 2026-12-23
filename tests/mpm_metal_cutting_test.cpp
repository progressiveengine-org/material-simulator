// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cstdio>
#include <vector>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testMlsMpmContinuumMetalCuttingChips() {
  const auto* al = ms::findSeedMaterial("al_6061_t6");
  const auto* jc_al = ms::findJohnsonCook("al_6061_t6");
  const auto* ti = ms::findSeedMaterial("ti_6al_4v");
  const auto* jc_ti = ms::findJohnsonCook("ti_6al_4v");
  assert(al && jc_al && ti && jc_ti);

  ms::MpmMetalCuttingConfig cfg;
  cfg.grid_n = 48;
  cfg.depth_of_cut_m = 0.0018;
  cfg.rake_angle_deg = 12.0;
  cfg.tool_friction_mu = 0.32;
  cfg.mode = ms::SimulationMode::RealTime;

  // 1. Continuous chip formation in Aluminum 6061-T6
  ms::MlsMpmMetalCuttingSolver al_sim(*al, *jc_al, cfg);
  const auto r_al = al_sim.advanceCut(0.0055);
  assert(r_al.measured_cutting_force_n > 50.0);
  assert(r_al.chip_particles >= 10);
  assert(r_al.chip_max_height_mm > 0.8);
  assert(r_al.max_plastic_strain > 0.4);
  assert(r_al.peak_temperature_k > 330.0);

  // 2. High-strength adiabatic shear-band serrated chip formation in Titanium Ti-6Al-4V
  ms::MlsMpmMetalCuttingSolver ti_sim(*ti, *jc_ti, cfg);
  const auto r_ti = ti_sim.advanceCut(0.0055);
  assert(r_ti.measured_cutting_force_n > r_al.measured_cutting_force_n * 1.4);
  assert(r_ti.peak_temperature_k > r_al.peak_temperature_k + 120.0);
  assert(r_ti.chip_particles >= 10);
  assert(r_ti.shear_band_particles >= 5);

  // 3. Verify zero-copy render particle packing for WebAssembly / WebGL2
  std::vector<float> buf(ti_sim.particles().size() * 5, 0.0f);
  const std::size_t packed = ti_sim.packParticlesForRender(buf.data(), ti_sim.particles().size());
  assert(packed == ti_sim.particles().size());

#if MS_HAS_PROGRESSIVE_ENGINE
  auto pe_scene = ms::buildMpmMetalCuttingPEScene(ti_sim);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.phantom_wedge != nullptr);
  assert(pe_scene.particle_cloud->geometry->position()->count() == ti_sim.particles().size());
#endif

  std::printf("[PASS] 2D MLS-MPM Metal Cutting & Chips (Al Fc=%.0f N T=%.0f K chipH=%.2f mm | Ti64 Fc=%.0f N T=%.0f K bands=%zu)\n",
              r_al.measured_cutting_force_n, r_al.peak_temperature_k, r_al.chip_max_height_mm,
              r_ti.measured_cutting_force_n, r_ti.peak_temperature_k, r_ti.shear_band_particles);
}

}  // namespace

int main() {
  testMlsMpmContinuumMetalCuttingChips();
  return 0;
}
