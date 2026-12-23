// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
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

  // 1. Linear phantom cutting wedge: Al 6061-T6 continuous vs Ti-6Al-4V serrated shear bands
  ms::MpmMetalCuttingConfig cfg;
  cfg.grid_n = 48;
  cfg.depth_of_cut_m = 0.0018;
  cfg.rake_angle_deg = 12.0;
  cfg.tool_friction_mu = 0.32;
  cfg.tool_mode = ms::CuttingToolMode::LinearWedge;
  cfg.mode = ms::SimulationMode::RealTime;

  ms::MlsMpmMetalCuttingSolver al_sim(*al, *jc_al, cfg);
  const auto r_al = al_sim.advanceCut(0.0055);
  assert(r_al.measured_cutting_force_n > 50.0);
  assert(r_al.chip_particles >= 10);
  assert(r_al.chip_max_height_mm > 0.8);
  assert(r_al.max_plastic_strain > 0.4);
  assert(r_al.peak_temperature_k > 330.0);

  ms::MlsMpmMetalCuttingSolver ti_sim(*ti, *jc_ti, cfg);
  const auto r_ti = ti_sim.advanceCut(0.0055);
  assert(r_ti.measured_cutting_force_n > r_al.measured_cutting_force_n * 1.4);
  assert(r_ti.peak_temperature_k > r_al.peak_temperature_k + 120.0);
  assert(r_ti.chip_particles >= 10);
  assert(r_ti.shear_band_particles >= 5);

  // 2. Rotating 4-Flute Phantom End-Mill: periodic crescent chips & tangential spark ejection
  ms::MpmMetalCuttingConfig mill_cfg = cfg;
  mill_cfg.tool_mode = ms::CuttingToolMode::RotatingEndMill4Flute;
  mill_cfg.tool_radius_m = 0.0036;
  mill_cfg.flute_count = 4;
  ms::MlsMpmMetalCuttingSolver mill_ti(*ti, *jc_ti, mill_cfg);
  const auto r_mill = mill_ti.advanceCut(0.0075);
  assert(std::abs(r_mill.tool_angle_rad) > 3.0);
  assert(r_mill.measured_cutting_force_n > 100.0);
  assert(r_mill.chip_particles >= 8);
  assert(r_mill.peak_temperature_k > 480.0 && r_mill.peak_temperature_k <= jc_ti->T_melt_k);
  assert(r_mill.max_chip_speed_m_s > 5.0 && r_mill.max_chip_speed_m_s < 100.0);

  // 3. Verify zero-copy render particle packing for WebAssembly / WebGL2
  std::vector<float> buf(mill_ti.particles().size() * 5, 0.0f);
  const std::size_t packed = mill_ti.packParticlesForRender(buf.data(), mill_ti.particles().size());
  assert(packed == mill_ti.particles().size());

#if MS_HAS_PROGRESSIVE_ENGINE
  auto pe_scene = ms::buildMpmMetalCuttingPEScene(mill_ti);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.phantom_tool_group != nullptr);
  assert(pe_scene.phantom_tool_group->children.size() >= 5);  // Core + 4 rotating phantom flutes
  assert(pe_scene.particle_cloud->geometry->position()->count() == mill_ti.particles().size());
#endif

  std::printf("[PASS] 2D MLS-MPM Metal Cutting (Wedge Al=%.0fK Ti=%.0fK | 4-Flute EndMill rot=%.1f rad T=%.0fK chips=%zu v=%.1f m/s)\n",
              r_al.peak_temperature_k, r_ti.peak_temperature_k,
              std::abs(r_mill.tool_angle_rad), r_mill.peak_temperature_k,
              r_mill.chip_particles, r_mill.max_chip_speed_m_s);
}

}  // namespace

int main() {
  testMlsMpmContinuumMetalCuttingChips();
  return 0;
}
