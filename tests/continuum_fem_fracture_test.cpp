// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "materials/material_spec.h"
#include "physics/bending_crack_forecast.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "render/pe_scene_bridge.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/renderer.h"
#include "platform/glhost.h"
#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif
#endif

namespace {

constexpr double kPi = 3.14159265358979323846;

void testCoRotationalFrameInvariance() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel != nullptr);

  // 1. 2D large rigid rotation (45 deg and 90 deg) must produce zero spurious stress
  ms::ContinuumBeam2DConfig cfg2d;
  cfg2d.nx = 8;
  cfg2d.ny = 2;
  cfg2d.include_gravity = false;
  cfg2d.enable_fracture = false;
  ms::ContinuumFem2DSolver fem2d(*steel, cfg2d);
  fem2d.applyRigidRotation(0.25 * kPi);
  const auto s45 = fem2d.evaluateCurrentState();
  assert(s45.max_von_mises_pa < 1.0e-3);

  fem2d.applyRigidRotation(0.25 * kPi);  // Now 90 degrees total!
  const auto s90 = fem2d.evaluateCurrentState();
  assert(s90.max_von_mises_pa < 1.0e-3);

  // 2. 3D Tet4 large rigid rotation (60 deg) must produce zero spurious stress
  ms::ContinuumBlock3DConfig cfg3d;
  cfg3d.nx = 2;
  cfg3d.ny = 2;
  cfg3d.nz = 2;
  ms::ContinuumTet3DSolver tet3d(*steel, cfg3d);
  tet3d.applyRigidRotationZ(kPi / 3.0);
  const auto s3d = tet3d.evaluateCurrentState();
  assert(s3d.max_von_mises_pa < 1.0e-1);

  std::printf("[PASS] Co-Rotational Frame Invariance (2D 90deg=%.2e Pa, 3D Tet4 60deg=%.2e Pa on 205 GPa steel)\n",
              s90.max_von_mises_pa, s3d.max_von_mises_pa);
}

void testCantileverDeflectionVsTimoshenkoAnalytical() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel != nullptr);

  const double L = 1.20;
  const double h = 0.20;
  const double b = 0.50;
  const double q_pa = 80.0e3;  // 80 kPa surface load (elastic regime)

  // Analytical Timoshenko cantilever solution (exact reference)
  const ms::RectangularBeamSpec slab{L, b, h, 5.0 / 6.0};
  const auto exact = ms::forecastCantileverSlab(*steel, slab, q_pa, true);
  assert(exact.max_deflection_m > 0.0);

  // Coarse Real-Time FEM mesh (12x3 quads = 144 triangles)
  ms::ContinuumBeam2DConfig coarse_cfg;
  coarse_cfg.length_m = L;
  coarse_cfg.height_m = h;
  coarse_cfg.depth_m = b;
  coarse_cfg.nx = 12;
  coarse_cfg.ny = 3;
  coarse_cfg.plane_stress = true;
  coarse_cfg.enable_fracture = false;
  coarse_cfg.include_gravity = true;
  coarse_cfg.top_surface_pressure_pa = q_pa;
  coarse_cfg.mode = ms::SimulationMode::RealTime;

  ms::ContinuumFem2DSolver fem_coarse(*steel, coarse_cfg);
  const auto res_coarse = fem_coarse.relaxToEquilibrium(6000, 1e-4);

  // Refined High-Precision FEM mesh (24x6 quads = 576 triangles)
  ms::ContinuumBeam2DConfig fine_cfg = coarse_cfg;
  fine_cfg.nx = 24;
  fine_cfg.ny = 6;
  fine_cfg.mode = ms::SimulationMode::HighPrecision;
  ms::ContinuumFem2DSolver fem_fine(*steel, fine_cfg);
  const auto res_fine = fem_fine.relaxToEquilibrium(12000, 1e-4);

  const double err_coarse = std::abs(res_coarse.tip_deflection_m - exact.max_deflection_m) / exact.max_deflection_m;
  const double err_fine = std::abs(res_fine.tip_deflection_m - exact.max_deflection_m) / exact.max_deflection_m;

  assert(res_coarse.tip_deflection_m > 0.0);
  assert(res_fine.tip_deflection_m > 0.0);
  assert(err_coarse < 0.25);
  assert(err_fine < 0.12);
  assert(err_fine <= err_coarse + 0.01);  // Monotonic mesh convergence!

  std::printf("[PASS] FEM Cantilever Convergence vs Timoshenko (exact=%.4f mm, coarse=%.4f mm [%.1f%%], fine=%.4f mm [%.1f%%])\n",
              exact.max_deflection_m * 1e3,
              res_coarse.tip_deflection_m * 1e3, err_coarse * 100.0,
              res_fine.tip_deflection_m * 1e3, err_fine * 100.0);
}

void testGriffithCrackPropagationAndOffscreenRender() {
  const auto* concrete = ms::findSeedMaterial("concrete_c30_37");
  assert(concrete != nullptr);

  // Overloaded unreinforced concrete balcony slab (1.5 m overhang, 140 mm thick, 95 kPa load)
  ms::ContinuumBeam2DConfig cfg;
  cfg.length_m = 1.50;
  cfg.height_m = 0.14;
  cfg.depth_m = 1.00;
  cfg.nx = 18;
  cfg.ny = 4;
  cfg.plane_stress = true;
  cfg.enable_fracture = true;
  cfg.include_gravity = true;
  cfg.top_surface_pressure_pa = 95.0e3;
  cfg.mode = ms::SimulationMode::RealTime;

  ms::ContinuumFem2DSolver sim(*concrete, cfg);
  ms::ContinuumStepSummary2D last{};
  for (int frame = 0; frame < 8; ++frame) {
    last = sim.step(0.008);
  }
  assert(last.crack_initiated);
  assert(last.damaged_elements >= 4);
  assert(last.fractured_elements >= 2);
  assert(last.tip_deflection_m > 0.001);

  // Verify crack nucleated near clamped cantilever tensile root (x < 0.35 * L)
  bool root_fractured = false;
  for (const auto& el : sim.elements()) {
    if (!el.fractured) continue;
    const double cx = (sim.nodes()[el.nodes[0]].x0 + sim.nodes()[el.nodes[1]].x0 + sim.nodes()[el.nodes[2]].x0) / 3.0;
    if (cx < 0.35 * cfg.length_m) {
      root_fractured = true;
      break;
    }
  }
  assert(root_fractured);

  std::printf("[PASS] Griffith Mode-I Concrete Slab Fracture (damaged=%zu, fractured=%zu, tip=%.2f mm, root_crack=true)\n",
              last.damaged_elements, last.fractured_elements, last.tip_deflection_m * 1e3);

#if MS_HAS_PROGRESSIVE_ENGINE
  // Render at true 1:1 physical scale so the severed balcony slab & open root crack are clearly visible
  auto pe_scene = ms::buildContinuumFem2DPEScene(sim, 1.0);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.continuum_mesh->geometry->position()->count() ==
         (sim.elements().size() - last.fractured_elements) * 3);

  constexpr int kW = 640;
  constexpr int kH = 360;
  if (fs::plat::gl::createContext("ms_continuum_fem_render", kW, kH)) {
    fs::Renderer renderer;
    if (renderer.init()) {
      renderer.setSize(kW, kH);
      renderer.render(*pe_scene.scene, *pe_scene.camera);
#if defined(FS_NATIVE_GL)
      assert(glGetError() == GL_NO_ERROR);
      std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kW * kH * 4), 0);
      glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
      std::size_t lit_px = 0;
      for (std::size_t i = 0; i < rgba.size(); i += 4) {
        if (rgba[i] > 42 || rgba[i + 1] > 42 || rgba[i + 2] > 42) ++lit_px;
      }
      assert(lit_px > 400);
      const char* out_dir = std::getenv("MS_RENDER_OUT_DIR");
      if (out_dir != nullptr && out_dir[0] != '\0') {
        fs::plat::gl::savePng(std::string(out_dir) + "/pe_continuum_fem_fracture.png", kW, kH);
      }
      std::printf("[PASS] Progressive Engine Continuum FEM GLES3 Render on [%s] (%zu lit px)\n",
                  fs::plat::gl::rendererName().c_str(), lit_px);
#endif
    }
  }
#endif
}

void test3DTet4UniaxialCompressionAndPoisson() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel != nullptr);

  ms::ContinuumBlock3DConfig cfg;
  cfg.width_x_m = 0.06;
  cfg.height_y_m = 0.06;
  cfg.depth_z_m = 0.06;
  cfg.nx = 3;
  cfg.ny = 3;
  cfg.nz = 3;

  ms::ContinuumTet3DSolver tet(*steel, cfg);
  const double eps_yy = -0.002;  // 0.2% axial compression
  tet.prescribeUniaxialStrainY(eps_yy);
  const auto res = tet.relaxToEquilibrium(2500);

  const double expected_syy = steel->youngs_modulus_pa * eps_yy;  // -410 MPa
  const double stress_err = std::abs(res.mean_axial_stress_yy_pa - expected_syy) / std::abs(expected_syy);
  const double poisson_err = std::abs(res.effective_poisson_ratio - steel->poissons_ratio);

  assert(stress_err < 0.015);
  assert(poisson_err < 0.01);

  std::printf("[PASS] 3D Tet4 Uniaxial Compression (%zu tets, sigma_yy=%.1f MPa vs %.1f MPa [%.2f%%], nu=%.4f vs %.2f)\n",
              tet.elements().size(),
              res.mean_axial_stress_yy_pa * 1e-6, expected_syy * 1e-6, stress_err * 100.0,
              res.effective_poisson_ratio, steel->poissons_ratio);
}

}  // namespace

int main() {
  testCoRotationalFrameInvariance();
  testCantileverDeflectionVsTimoshenkoAnalytical();
  testGriffithCrackPropagationAndOffscreenRender();
  test3DTet4UniaxialCompressionAndPoisson();
  return 0;
}
