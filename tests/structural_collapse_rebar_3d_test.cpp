// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/structural_collapse_rebar_3d_solver.h"
#include "physics/vv_benchmark_suite.h"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. All 6 structural collapse presets (incl. 9F Soviet Panel & Long 4-Entrance GDR WBS 70 Plattenbau!):
  for (int pr = 0; pr < 6; ++pr) {
    StructuralCollapseRebarConfig c{};
    c.preset = static_cast<CollapseStructurePreset>(pr);
    c.live_load_kpa = (pr == 2) ? 28.0 : ((pr == 3) ? 18.0 : 12.0);
    c.rebar_ratio_pct = 0.85;
    c.auto_knockout_corner = true;
    StructuralCollapseRebar3DSolver sol(c);
    const int n_steps = (pr == 5) ? 280 : ((pr == 4) ? 260 : 170);
    for (int k = 0; k < n_steps; ++k) (void)sol.step(1.0 / 60.0);
    const auto& s = sol.summary();
    assert(s.total_blocks >= (pr == 5 ? 400 : (pr == 4 ? 160 : 40)));
    assert(s.progressive_collapse_active);
    assert(s.failed_blocks > s.knocked_blocks + 4);
    for (const auto& b : sol.blocks()) {
      if (!b.knocked_out) {
        assert(std::isfinite(b.y) && (b.y - 0.5 * b.sy) >= -1e-4);
      }
    }
    for (const auto& fp : sol.fracturedPieces()) {
      if (fp.active) {
        assert(std::isfinite(fp.y) && (fp.y - 0.5 * fp.sy) >= -1e-4);
      }
    }
    if (pr <= 2 || pr >= 4) {
      const auto rmesh = sol.buildExposedRebarMesh();
      assert(!rmesh.positions.empty() && !rmesh.indices.empty());
    }
    if (pr == 0 || pr == 1) {
      // Facade glass windows rack & shatter into flying 6-DOF glass shards during progressive collapse!
      assert(s.total_windows == 16);
      assert(s.shattered_windows > 0 && s.active_glass_shards > 0);
      assert(s.active_rubble > 0);
    }
    if (pr == 4) {
      // 9-Story Precast Large-Panel High-Rise: 35 front windows, secondary impact slab fracture & full ~6 m drop!
      assert(s.total_windows == 35);
      assert(s.shattered_windows >= 14 && s.active_glass_shards >= 60);
      assert(s.active_rubble >= 40 && s.active_dust >= 100);
      assert(s.fractured_slab_pieces >= 12);
      assert(s.max_deflection_mm >= 3500.0);
    }
    if (pr == 5) {
      // True 1:1 Metric 11-Story 4-Entrance GDR WBS 70/11 Plattenbau (43.2m x 35.8m, 467 precast panels, 128 windows!):
      // High-energy falling panels shatter on impact into jagged polygonal fractured concrete slab chunks!
      assert(s.total_windows == 128);
      assert(s.shattered_windows >= 50 && s.active_glass_shards >= 100);
      assert(s.active_rubble >= 60 && s.active_dust >= 200);
      assert(s.fractured_slab_pieces >= 30);
      assert(s.max_deflection_mm >= 12000.0);
    }
  }

  // 2. Interactive manual click-to-knockout removes specific block & redistributes load paths
  {
    StructuralCollapseRebarConfig c{};
    c.preset = CollapseStructurePreset::BrickMasonryApartment4F;
    c.auto_knockout_corner = false;
    StructuralCollapseRebar3DSolver sol(c);
    assert(sol.knockoutBlock(0));
    assert(sol.knockoutBlock(1));
    assert(sol.knockoutBlock(2));
    assert(sol.knockoutBlock(3));
    for (int k = 0; k < 120; ++k) (void)sol.step(1.0 / 60.0);
    assert(sol.summary().knocked_blocks == 4);
    assert(sol.summary().failed_blocks > 8);
  }

  // 3. Full Experimental V&V 8.5 Suite Gate (>= 215/215 benchmarks, mean error < 0.55%)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::cout << "[V&V 8.5] Passed " << vv.passed_benchmarks << " / " << vv.total_benchmarks
              << " | Mean Err = " << vv.mean_rel_error_pct << "%\n";
    assert(vv.total_benchmarks >= 215);
    assert(vv.passed_benchmarks == vv.total_benchmarks);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 0.55);
  }

  std::cout << "[PASS] Brick-by-Brick & RC Exposed Rebar 3D Collapse 2.0 + V&V 8.5 verified!\n";
  return 0;
}
