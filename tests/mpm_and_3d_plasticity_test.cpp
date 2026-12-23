// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>

#include "materials/material_spec.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testTet3DJ2PlasticityAndHeating() {
  const auto* al = ms::findSeedMaterial("al_6061_t6");
  assert(al != nullptr);

  ms::Tet3DPlasticConfig cfg;
  cfg.nx = 2;
  cfg.ny = 2;
  cfg.nz = 2;
  cfg.hardening_modulus_pa = 600.0e6;
  cfg.melt_temp_k = 925.0;

  ms::Tet3DPlasticFractureSolver solver(*al, cfg);
  // Compress 5% beyond yield (pure elastic would be ~3.45 GPa!)
  const auto res = solver.compressUniaxialIncremental(-0.05, 10, 260);

  assert(res.yielded_elements == solver.elements().size());
  assert(res.mean_equiv_plastic_strain > 0.03 && res.mean_equiv_plastic_strain < 0.08);
  // Radial return mapping MUST cap Von Mises stress near hardened flow stress (~340-400 MPa)
  assert(res.mean_von_mises_pa > 300.0e6 && res.mean_von_mises_pa < 450.0e6);
  // Taylor-Quinney adiabatic heating MUST raise temperature by ~4-10 K
  assert(res.max_temperature_k > 296.0 && res.max_temperature_k < 340.0);

  std::printf("[PASS] 3D Tet4 J2 Plasticity (40 tets, q_vM=%.1f MPa, eps_p=%.4f, T_max=%.2f K)\n",
              res.mean_von_mises_pa * 1e-6, res.mean_equiv_plastic_strain, res.max_temperature_k);
}

void testMlsMpmMomentumConservationAndTaylorImpact() {
  const auto* al = ms::findSeedMaterial("al_6061_t6");
  assert(al != nullptr);

  // 1. Free-flight zero-gravity linear momentum conservation across P2G/G2P transfers
  ms::MlsMpm2DConfig free_cfg;
  free_cfg.domain_size_m = 0.20;
  free_cfg.grid_n = 40;
  free_cfg.gravity_y_m_s2 = 0.0;
  free_cfg.enable_plasticity = false;
  free_cfg.enable_spall_fracture = false;

  ms::MlsMpm2DSolver free_mpm(*al, free_cfg);
  free_mpm.addParticleBox(0.07, 0.07, 0.03, 0.03, 6, 6, 35.0, 20.0);
  const auto p0 = free_mpm.summarize();
  const auto p1 = free_mpm.step(0.00012);
  const double err_px = std::abs(p1.total_momentum_x - p0.total_momentum_x) / std::abs(p0.total_momentum_x);
  const double err_py = std::abs(p1.total_momentum_y - p0.total_momentum_y) / std::abs(p0.total_momentum_y);
  assert(err_px < 1e-6);
  assert(err_py < 1e-6);

  // 2. High-velocity 350 m/s aluminum Taylor-anvil impact -> nose mushrooming & plastic heating
  ms::MlsMpm2DConfig imp_cfg;
  imp_cfg.domain_size_m = 0.20;
  imp_cfg.grid_n = 40;
  imp_cfg.gravity_y_m_s2 = 0.0;
  imp_cfg.enable_plasticity = true;
  imp_cfg.enable_spall_fracture = true;

  ms::MlsMpm2DSolver imp_mpm(*al, imp_cfg);
  imp_mpm.addParticleBox(0.0875, 0.016, 0.025, 0.065, 6, 16, 0.0, -350.0);
  const auto s0 = imp_mpm.summarize();
  const auto s1 = imp_mpm.step(0.00018);

  assert(s1.max_plastic_strain > 0.12);
  assert(s1.mean_plastic_strain > 0.04);
  assert(s1.max_temperature_k > 305.0);
  assert(s1.bbox_width_m > s0.bbox_width_m * 1.15);   // Lateral plastic mushrooming
  assert(s1.bbox_height_m < s0.bbox_height_m * 0.96); // Axial shortening

#if MS_HAS_PROGRESSIVE_ENGINE
  auto pe_scene = ms::buildMpmParticlePEScene(imp_mpm);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.particle_cloud->geometry->position()->count() == imp_mpm.particles().size());
#endif

  std::printf("[PASS] 2D MLS-MPM APIC + J2 Taylor Impact (mom_err=%.2e, W: %.1f->%.1f mm, H: %.1f->%.1f mm, max_ep=%.3f, T=%.1f K)\n",
              std::max(err_px, err_py),
              s0.bbox_width_m * 1e3, s1.bbox_width_m * 1e3,
              s0.bbox_height_m * 1e3, s1.bbox_height_m * 1e3,
              s1.max_plastic_strain, s1.max_temperature_k);
}

}  // namespace

int main() {
  testTet3DJ2PlasticityAndHeating();
  testMlsMpmMomentumConservationAndTaylorImpact();
  return 0;
}
