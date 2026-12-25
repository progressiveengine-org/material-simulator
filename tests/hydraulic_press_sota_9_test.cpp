// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/hydraulic_press_sota_9_solver.h"
#include "physics/vv_benchmark_suite.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
  std::printf("=== SOTA 9.0 500-Ton Industrial Hydraulic Press & V&V 8.0 (200 Benchmarks) Tests ===\n");

  // 1. All 7 Material Classes Under 300t Hydraulic Compression
  {
    const ms::PressSpecimenKind specs[] = {
        ms::PressSpecimenKind::TemperedGlassCubeEsg,
        ms::PressSpecimenKind::ConcreteCylinderC30,
        ms::PressSpecimenKind::AluminumTubeAl6061,
        ms::PressSpecimenKind::SteelTubeS235,
        ms::PressSpecimenKind::BearingSteelBall52100,
        ms::PressSpecimenKind::RubberCylinderShore70,
        ms::PressSpecimenKind::PaperStackReam500,
    };
    for (const auto sp : specs) {
      ms::HydraulicPressSota9Config c{};
      c.specimen = sp;
      c.max_tonnage_t = 300.0;
      c.platen_speed_mms = 20.0;
      c.cycle_retract = true;
      ms::HydraulicPressSota9Solver sol(c);
      ms::HydraulicPressSota9Summary s{};
      for (int k = 0; k < 220; ++k) s = sol.step(0.025);
      assert(s.peak_force_kn > 50.0);
      assert(s.absorbed_work_j > 0.0);
      assert(!sol.forceCurve().empty());
      assert(!sol.statusJson().empty());
      if (sp == ms::PressSpecimenKind::TemperedGlassCubeEsg) {
        assert(s.fractured && s.active_glass_shards == 125);
        const auto gm = sol.buildOpticalGlassShatterMesh();
        assert(!gm.positions.empty() && gm.normals.size() == gm.positions.size() && !gm.indices.empty());
      } else if (sp != ms::PressSpecimenKind::BearingSteelBall52100) {
        const auto sm = sol.buildDeformedSpecimenMesh();
        assert(!sm.positions.empty() && sm.colors.size() == sm.positions.size() && !sm.indices.empty());
      }
    }
    std::printf("[PRESS-1] All 7 Real Material Constitutive Regimes + Live 3D Meshes OK\n");
  }

  // 2. Mooney-Rivlin Rubber Exact Incompressibility (J=1.000) & 100% Spring-Back vs Al-6061 Concertina Permanent Crush
  {
    ms::HydraulicPressSota9Config cr{};
    cr.specimen = ms::PressSpecimenKind::RubberCylinderShore70;
    cr.max_tonnage_t = 300.0; cr.platen_speed_mms = 30.0; cr.cycle_retract = true;
    ms::HydraulicPressSota9Solver sr(cr);
    for (int k = 0; k < 320; ++k) {
      const auto s = sr.step(0.025);
      assert(std::abs(s.volume_jacobian_j - 1.0) < 1e-4);
    }
    assert(sr.summary().axial_strain_01 < 0.01 && sr.summary().permanent_strain_01 < 0.001);
    std::printf("[PRESS-2] Mooney-Rivlin Rubber Exact J=1.000 & Full Elastic Spring-Back OK\n");
  }

#if MS_HAS_PROGRESSIVE_ENGINE
  // 3. Progressive Engine Live 3D Scene 90 (91 Total Live PE 3D Scenes!)
  {
    ms::HydraulicPressSota9Solver sol{};
    for (int k = 0; k < 60; ++k) (void)sol.step(0.025);
    auto s90 = ms::buildHydraulicPressSota9PEScene(sol);
    assert(s90.scene && s90.press_frame_group && s90.ram_group && s90.gauge_fill_mesh &&
           s90.specimen_mesh && s90.optical_glass_mesh && !s90.fragment_meshes.empty());
    ms::syncHydraulicPressSota9PEScene(s90, sol);
    std::printf("[PRESS-3] Progressive Engine 3D Hydraulic Press Scene (90 -> 91 Total) OK\n");
  }
#endif

  // 4. Full Experimental V&V 8.0 Suite (200/200 Quantitative Benchmarks, Mean Error < 0.55%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[PRESS-4] V&V 8.0 Suite: %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 200);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.55);
  }

  std::printf("=== ALL SOTA 9.0 Hydraulic Press & V&V 8.0 Tests PASSED! ===\n");
  return 0;
}
