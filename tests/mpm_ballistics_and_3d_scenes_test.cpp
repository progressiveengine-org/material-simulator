// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/mpm_ballistics_impact_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testContinuumMpmArmorAndGlassImpact() {
  // 1. 120mm WHA APFSDS striking sloped RHA steel plate
  ms::MpmBallisticsConfig rha_cfg;
  rha_cfg.preset = ms::BallisticImpactPreset::ApfsdsVsRha;
  rha_cfg.impact_velocity_m_s = 1650.0;
  rha_cfg.obliquity_deg = 0.0;
  rha_cfg.mode = ms::SimulationMode::RealTime;
  ms::MlsMpmBallisticsImpactSolver rha_sim(rha_cfg);
  const auto r_rha = rha_sim.step(1.8e-4);
  assert(r_rha.particle_count >= 250);
  assert(r_rha.peak_pressure_gpa > 3.0 && r_rha.peak_pressure_gpa < 250.0);
  assert(r_rha.shattered_target_particles >= 10);
  assert(r_rha.penetrator_front_x_m > 0.30);
  assert(std::isfinite(r_rha.penetrator_vx_m_s) && std::abs(r_rha.penetrator_vx_m_s) < 2600.0);

  // 2. 120mm WHA APFSDS striking composite ERA + SiC ceramic + RHA stack (25 deg)
  ms::MpmBallisticsConfig era_cfg;
  era_cfg.preset = ms::BallisticImpactPreset::ApfsdsVsChobhamEra;
  era_cfg.impact_velocity_m_s = 1650.0;
  era_cfg.obliquity_deg = 25.0;
  era_cfg.mode = ms::SimulationMode::RealTime;
  ms::MlsMpmBallisticsImpactSolver era_sim(era_cfg);
  const auto r_era = era_sim.step(1.8e-4);
  assert(r_era.era_detonated);
  assert(r_era.peak_pressure_gpa > 3.0);
  assert(r_era.shattered_target_particles >= 20);

  // 3. Brittle tempered glass block shattered via JH-2 continuum fracture
  ms::MpmBallisticsConfig glass_cfg;
  glass_cfg.preset = ms::BallisticImpactPreset::BulletVsGlass;
  glass_cfg.impact_velocity_m_s = 850.0;
  glass_cfg.obliquity_deg = 0.0;
  glass_cfg.mode = ms::SimulationMode::RealTime;
  ms::MlsMpmBallisticsImpactSolver glass_sim(glass_cfg);
  const auto r_glass = glass_sim.step(1.8e-4);
  assert(r_glass.peak_pressure_gpa > 0.5);
  assert(r_glass.shattered_target_particles >= 25);
  assert(std::isfinite(r_glass.penetrator_vx_m_s) && std::abs(r_glass.penetrator_vx_m_s) < 2000.0);

  // 4. Verify zero-copy render particle packing
  std::vector<float> buf(era_sim.particles().size() * 5, 0.0f);
  const std::size_t packed = era_sim.packParticlesForRender(buf.data(), era_sim.particles().size());
  assert(packed == era_sim.particles().size());

#if MS_HAS_PROGRESSIVE_ENGINE
  // 5. Verify new Progressive Engine 3D scenes: Continuum Impact, 500t Press, and HPDC Die
  auto bal_pe = ms::buildMpmBallisticsPEScene(era_sim);
  assert(bal_pe.scene != nullptr);
  assert(bal_pe.particle_cloud->geometry->position()->count() == era_sim.particles().size());

  const auto* brick = ms::findSeedMaterial("clay_brick_common");
  assert(brick != nullptr);
  ms::HydraulicPressConfig pcfg;
  pcfg.platen_speed_m_s = 0.05;
  ms::HydraulicPressSpecimenSolver press_sim(*brick, nullptr, pcfg);
  for (int i = 0; i < 40; ++i) press_sim.step(0.02);
  auto press_pe = ms::buildHydraulicPressPEScene(press_sim, pcfg);
  assert(press_pe.scene != nullptr);
  assert(press_pe.specimen_mesh->userData.count("force_tons") == 1);
  assert(press_pe.shard_group->children.size() == 6);
  assert(press_pe.shard_group->visible == press_sim.state().fractured_or_shattered);

  ms::HpdcProcessSpec hspec;
  const auto hres = ms::evaluateHpdcCasting(hspec);
  auto hpdc_pe = ms::buildHpdcDieCastingPEScene(hspec, hres, 0.65);
  assert(hpdc_pe.scene != nullptr);
  assert(hpdc_pe.die_mold_group->children.size() == 4);
  assert(hpdc_pe.solid_crust_group->visible);
  assert(hpdc_pe.molten_core_mesh->userData["porosity_pct"] > 0.0);
#endif

  std::printf("[PASS] 2D MLS-MPM Armor/Glass Impact & 3D Press/HPDC Scenes (RHA=%.1f GPa spall=%zu | ERA=%d SiC_shat=%zu | Glass_shat=%zu)\n",
              r_rha.peak_pressure_gpa, r_rha.spall_fragment_count,
              r_era.era_detonated ? 1 : 0, r_era.shattered_target_particles,
              r_glass.shattered_target_particles);
}

}  // namespace

int main() {
  testContinuumMpmArmorAndGlassImpact();
  return 0;
}
