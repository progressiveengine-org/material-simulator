// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/glass_fracture_3d_solver.h"
#include "physics/vv_benchmark_suite.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

#include <cassert>
#include <cstdio>

int main() {
  std::printf("=== Realistic Multi-Type Polygonal Glass Fracture 3D Tests ===\n");

  // 1. All 6 Glass Material Types + Extruded 3D Polygonal Prism & TIR Crack Network Verification
  {
    const ms::GlassMaterialKind kinds[] = {
        ms::GlassMaterialKind::LaminatedWindshieldVsg,
        ms::GlassMaterialKind::TemperedAutoSideEsg,
        ms::GlassMaterialKind::AnnealedFloatWindow,
        ms::GlassMaterialKind::ArmoredBulletproofBr7,
        ms::GlassMaterialKind::ChemicallyTemperedGorilla,
        ms::GlassMaterialKind::PolycarbonateHeadlightLens,
    };
    for (const auto k : kinds) {
      ms::GlassFractureConfig c{};
      c.glass = k;
      c.impactor = (k == ms::GlassMaterialKind::ArmoredBulletproofBr7)
                       ? ms::GlassImpactorKind::Rifle762ApBullet
                       : ms::GlassImpactorKind::PedestrianHeadform45kg;
      ms::GlassFracture3DSolver sol(c);
      ms::GlassFractureSummary s{};
      for (int step = 0; step < 25; ++step) s = sol.step(0.02);
      const auto mesh = sol.buildFracturedGlassMesh();
      assert(s.total_shards >= 10);
      assert(s.fracture_initiated);
      assert(!mesh.positions.empty());
      assert(mesh.normals.size() == mesh.positions.size());
      assert(mesh.colors.size() == mesh.positions.size());
      assert(!mesh.indices.empty());
      assert(s.active_spall_particles > 0);
      if (k == ms::GlassMaterialKind::TemperedAutoSideEsg) assert(s.total_shards >= 300);
      if (k == ms::GlassMaterialKind::LaminatedWindshieldVsg) assert(!mesh.pvb_positions.empty());
      assert(!sol.statusJson().empty());
    }
    std::printf("[GLASS-1] All 6 Glass Types + Extruded 3D Polygonal Prism & TIR Crack Meshes OK\n");
  }

  // 2. DriveSim UV Multi-Strike & Frame Racking Twist API
  {
    ms::GlassFractureConfig c{};
    c.glass = ms::GlassMaterialKind::TemperedAutoSideEsg;
    c.impactor = ms::GlassImpactorKind::FrameRackingTwist;
    ms::GlassFracture3DSolver sol(c);
    sol.applyFrameRacking(14.0);
    const auto s = sol.step(0.08);
    assert(s.fracture_initiated && s.cracked_shards >= 100);
    std::printf("[GLASS-2] Frame Racking (14 mm) ESG Cascade (%d shards) OK\n", s.cracked_shards);
  }

#if MS_HAS_PROGRESSIVE_ENGINE
  // 3. Progressive Engine Live 3D Scene 89 (90 Total Live PE 3D Scenes!)
  {
    ms::GlassFracture3DSolver sol{};
    for (int k = 0; k < 20; ++k) (void)sol.step(0.02);
    auto s89 = ms::buildGlassFracture3DPEScene(sol);
    assert(s89.scene && s89.glass_prism_mesh && s89.crack_lines && s89.impactor_mesh);
    sol.strikeUv(0.70, 0.55);
    (void)sol.step(0.02);
    ms::syncGlassFracture3DPEScene(s89, sol);
    std::printf("[GLASS-3] Progressive Engine 3D Polygonal Glass Fracture Scene (89 -> 90 Total) OK\n");
  }
#endif

  // 4. Full Experimental V&V 7.5 Suite (185/185 Quantitative Benchmarks, Mean Error < 0.60%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[GLASS-4] V&V 7.5 Suite: %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 185);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.60);
  }

  std::printf("=== ALL Realistic Polygonal Glass Fracture 3D Tests PASSED! ===\n");
  return 0;
}
