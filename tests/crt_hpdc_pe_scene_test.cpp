// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>

#include "materials/material_spec.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testCrtElectronOptics() {
  ms::CrtTubeSpec tube;
  tube.anode_voltage_v = 25000.0;
  tube.cathode_temp_k = 1100.0;

  // 1. Undeflected beam must hit center (0, 0) at relativistic beta ~ 0.302
  const auto center = ms::simulateCrtElectronBeam(tube, 0.0, 0.0, 120);
  assert(center.hit_phosphor_screen);
  assert(center.lorentz_gamma > 1.045 && center.lorentz_gamma < 1.055);
  assert(center.relativistic_beta > 0.295 && center.relativistic_beta < 0.310);
  assert(std::abs(center.landing_x_m) < 1e-9);
  assert(std::abs(center.landing_y_m) < 1e-9);
  assert(center.actual_beam_current_a > 1e-4 && center.actual_beam_current_a < 0.1);
  assert(center.beam_power_w > 1.0);
  assert(center.phosphor_luminous_flux_lm > 10.0);
  assert(center.vacuum_faceplate_stress_mpa > 15.0 && center.vacuum_faceplate_stress_mpa < 45.0);

  // 2. Horizontal magnetic deflection B_y shifts landing_x while keeping landing_y = 0
  const auto horiz = ms::simulateCrtElectronBeam(tube, 0.0, 0.005, 160);
  assert(horiz.hit_phosphor_screen);
  assert(std::abs(horiz.landing_x_m) > 0.03);
  assert(std::abs(horiz.landing_y_m) < 1e-9);

  // 3. Vertical magnetic deflection B_x shifts landing_y while keeping landing_x = 0
  const auto vert = ms::simulateCrtElectronBeam(tube, 0.005, 0.0, 160);
  assert(vert.hit_phosphor_screen);
  assert(std::abs(vert.landing_y_m) > 0.03);
  assert(std::abs(vert.landing_x_m) < 1e-9);

  // 4. Higher cathode temperature increases Richardson thermionic emission exponentially
  ms::CrtTubeSpec cold_tube = tube;
  cold_tube.cathode_temp_k = 850.0;
  const auto cold = ms::simulateCrtElectronBeam(cold_tube, 0.0, 0.0, 80);
  assert(center.richardson_current_a > cold.richardson_current_a * 20.0);

  std::printf("[PASS] CRT Electron Optics (25 kV beta=%.4f, gamma=%.4f, I=%.2f mA, %.1f lm, B_y=5mT -> x=%.1f mm)\n",
              center.relativistic_beta, center.lorentz_gamma, center.actual_beam_current_a * 1e3,
              center.phosphor_luminous_flux_lm, horiz.landing_x_m * 1e3);
}

void testHpdcSolidification() {
  ms::HpdcProcessSpec nominal;
  const auto res = ms::evaluateHpdcCasting(nominal);

  // AlSi9Cu3 at 70 MPa produces turbulent high-velocity fill well faster than solidification
  assert(res.gate_velocity_m_s > 60.0 && res.gate_velocity_m_s < 220.0);
  assert(res.gate_reynolds_number > 1.0e5);
  assert(res.cavity_fill_time_s > 0.005 && res.cavity_fill_time_s < 0.25);
  assert(res.solidification_time_s > res.cavity_fill_time_s * 3.0);
  assert(!res.cold_shut_risk);
  assert(res.volumetric_shrinkage_pct > 5.0 && res.volumetric_shrinkage_pct < 12.0);
  assert(res.h13_mold_thermal_shock_mpa > 400.0 && res.h13_mold_thermal_shock_mpa < 1200.0);

  // Intensification pressure vs low pressure (at fixed gate speed comparison via pressure compression)
  ms::HpdcProcessSpec low_p = nominal;
  low_p.injection_pressure_pa = 8.0e6;
  ms::HpdcProcessSpec med_p = nominal;
  med_p.injection_pressure_pa = 40.0e6;
  const auto r_low = ms::evaluateHpdcCasting(low_p);
  const auto r_med = ms::evaluateHpdcCasting(med_p);
  assert(r_med.hot_tearing_risk_index < r_low.hot_tearing_risk_index);

  // Very thin wall + low pressure + tiny gate must trigger cold-shut risk
  ms::HpdcProcessSpec cold_shut_case = nominal;
  cold_shut_case.injection_pressure_pa = 2.0e6;
  cold_shut_case.gate_area_m2 = 2.0e-5;
  cold_shut_case.wall_thickness_m = 0.0015;
  const auto r_cold = ms::evaluateHpdcCasting(cold_shut_case);
  assert(r_cold.cold_shut_risk);

  std::printf("[PASS] HPDC AlSi9Cu3 (v_gate=%.1f m/s, fill=%.1f ms, t_solid=%.2f s, porosity=%.2f%%, H13 shock=%.0f MPa)\n",
              res.gate_velocity_m_s, res.cavity_fill_time_s * 1e3, res.solidification_time_s,
              res.predicted_porosity_pct, res.h13_mold_thermal_shock_mpa);
}

void testProgressiveEngineSceneBridge() {
  assert(ms::safetyFactorToHexColor(6.0, false) == 0x238636u);
  assert(ms::safetyFactorToHexColor(0.8, false) == 0xf85149u);
  assert(ms::safetyFactorToHexColor(10.0, true) == 0x484f58u);

#if MS_HAS_PROGRESSIVE_ENGINE
  const auto* brick_mat = ms::findSeedMaterial("clay_brick_common");
  assert(brick_mat != nullptr);

  ms::MasonryWallConfig cfg;
  cfg.cols = 6;
  cfg.rows = 6;
  cfg.top_surcharge_pa = 0.5e6;
  ms::MasonryWallSimulator sim(*brick_mat, cfg);
  sim.step(0.016);

  auto pe_scene = ms::buildMasonryWallPEScene(sim);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.wall_group != nullptr);
  assert(pe_scene.camera != nullptr);
  assert(pe_scene.brick_meshes.size() == 36);
  assert(pe_scene.wall_group->children.size() == 36);

  // Verify world matrix synchronization matches brick coordinates
  fs::Vector3 world_pos;
  pe_scene.brick_meshes[0]->getWorldPosition(world_pos);
  assert(std::abs(world_pos.x - sim.bricks()[0].x_m) < 1e-6);
  assert(std::abs(world_pos.y - sim.bricks()[0].y_m) < 1e-6);
  assert(pe_scene.brick_meshes[0]->material->color.getHex() == 0x238636u);
  assert(pe_scene.brick_meshes[0]->userData.at("safety_factor") > 4.0);

  // Verify 3D Raycaster from Progressive Engine camera picks an exact target brick mesh
  const std::size_t pick_idx = static_cast<std::size_t>(2 * cfg.cols + 3);
  fs::Vector3 pick_ndc;
  pe_scene.brick_meshes[pick_idx]->getWorldPosition(pick_ndc);
  fs::project(pick_ndc, *pe_scene.camera);
  fs::Raycaster raycaster;
  raycaster.setFromCamera(fs::Vector2(pick_ndc.x, pick_ndc.y), *pe_scene.camera);
  const auto hits = raycaster.intersectObject(*pe_scene.wall_group, true);
  assert(!hits.empty());
  assert(hits.front().object == pe_scene.brick_meshes[pick_idx].get());

  // Record initial top-center brick y, then overload & knock out bottom supports
  const std::size_t top_mid_idx = static_cast<std::size_t>(5 * cfg.cols + 3);
  const double initial_top_y = sim.bricks()[top_mid_idx].y_m;

  sim.removeSupportBrick(1, 0);
  sim.removeSupportBrick(2, 0);
  sim.removeSupportBrick(3, 0);
  sim.removeSupportBrick(4, 0);
  sim.setTopSurchargePa(24.0e6);
  for (int step = 0; step < 30; ++step) {
    sim.step(0.016);
  }
  ms::syncMasonryWallPEScene(pe_scene, sim);

  // Crushed support brick must turn grey (0x484f58), and broken mortar cracks must be visible
  const std::size_t removed_idx = static_cast<std::size_t>(0 * cfg.cols + 2);
  assert(pe_scene.brick_meshes[removed_idx]->material->color.getHex() == 0x484f58u);
  assert(pe_scene.broken_bond_lines->visible);
  assert(pe_scene.broken_bond_lines->geometry->position() != nullptr);
  assert(pe_scene.broken_bond_lines->geometry->position()->count() >= 2);

  fs::Vector3 collapsed_top_pos;
  pe_scene.brick_meshes[top_mid_idx]->getWorldPosition(collapsed_top_pos);
  assert(collapsed_top_pos.y < initial_top_y - 0.01);

  // Also verify 3D CRT beam scene graph and 3-gun RGB Color CRT with external neodymium magnet
  ms::CrtTubeSpec tube;
  const auto deflected = ms::simulateCrtElectronBeam(tube, 0.002, 0.004, 100);
  auto crt_scene = ms::buildCrtBeamPEScene(tube, deflected);
  assert(crt_scene.scene != nullptr);
  assert(crt_scene.electron_beam_line->geometry->position()->count() == deflected.trajectory.size());
  assert(crt_scene.impact_spot->visible);

  ms::CrtExternalMagnet no_mag{};
  const auto triad_pure = ms::simulateColorCrtTriad(tube, 0.0, 0.0, no_mag, 96);
  assert(triad_pure.color_misconvergence_mm < 0.1);

  ms::CrtExternalMagnet strong_mag{true, 0.04, 0.02, tube.screen_z_m + 0.015, 10.0};
  const auto triad_dist = ms::simulateColorCrtTriad(tube, 0.0, 0.0, strong_mag, 96);
  assert(triad_dist.color_misconvergence_mm > 0.15 && triad_dist.color_misconvergence_mm < 80.0);
  auto color_crt_scene = ms::buildColorCrtPEScene(tube, triad_dist, strong_mag);
  assert(color_crt_scene.scene != nullptr);

  std::printf("[PASS] Progressive Engine 3D Scene Bridge (36 brick meshes, raycast hits=%zu, crack verts=%zu, CRT beam pts=%zu, RGB magnet misconv=%.2f mm)\n",
              hits.size(),
              pe_scene.broken_bond_lines->geometry->position()->count(),
              crt_scene.electron_beam_line->geometry->position()->count(),
              triad_dist.color_misconvergence_mm);
#else
  std::printf("[SKIP] Progressive Engine submodule unavailable in this build\n");
#endif
}

}  // namespace

int main() {
  testCrtElectronOptics();
  testHpdcSolidification();
  testProgressiveEngineSceneBridge();
  return 0;
}
