// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for DriveSim High+ Trees vs Supersonic Blast Wave (Scene 93):
//   1. Real Kingery-Bulmash overpressure, Rankine-Hugoniot dynamic pressure & Friedlander + / - suction phases
//   2. Biomechanical graded response: near-field fibrous trunk snap (6-DOF flying upper crown),
//      wet-soil root-plate uprooting, dynamic leaf-card defoliation & thermal flash scorching
//   3. Genuine DriveSim High+ CC0 Poly Haven GLB parsing (`ph_tree_broadleaf_lod0.glb`,
//      `ph_tree_conifer_lod0.glb`, `ph_shrub_lod0.glb`) & Progressive Engine 3D Scene 93 sync!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/tree_blast_wave_3d_solver.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

int main() {
  // 1. Verify analytical Kingery-Bulmash overpressure, Rankine-Hugoniot wind pressure & Timber MOR moment
  {
    const double p_near = ms::TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(500.0, 14.0, 0.0);
    const double p_mid = ms::TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(500.0, 30.0, 0.0);
    const double p_far = ms::TreeBlastWave3DSolver::analyticalKingeryOverpressureKpa(500.0, 60.0, 0.0);
    assert(p_near > 200.0 && p_near > p_mid && p_mid > p_far && p_far > 8.0);
    const double q_near = ms::TreeBlastWave3DSolver::analyticalRankineDynamicPressureKpa(p_near);
    assert(q_near > 50.0);
    const double m_oak = ms::TreeBlastWave3DSolver::analyticalTimberMorMomentKnm(0.38, 68.0);
    assert(m_oak > 250.0 && m_oak < 500.0);
    std::printf("[TREE-BLAST-1] Kingery-Bulmash OK | p(14m)=%.1fkPa q=%.1fkPa p(30m)=%.1fkPa M_mor(oak)=%.1fkNm\n",
                p_near, q_near, p_mid, m_oak);
  }

  // 2. Verify Airburst 1 kt Mach Stem: thermal flash scorch -> positive blast snap & leaf-strip -> negative suction!
  {
    ms::TreeBlastWaveConfig cfg{};
    cfg.preset = ms::TreeBlastPreset::Airburst1KtMachStem;
    cfg.layout = ms::TreeBlastStandLayout::DriveSimMixedForest;
    cfg.tnt_yield_kg = 2500.0;
    cfg.height_of_burst_m = 14.0;
    cfg.soil_firmness = 0.88;  // Firm ground -> favors fibrous mid-trunk snapping!
    ms::TreeBlastWave3DSolver sol(cfg);

    assert(sol.trees().size() == 22u);
    ms::TreeBlastWaveSummary s{};
    for (int k = 0; k < 200; ++k) s = sol.step(0.025);  // 5.0 s full cinematic wave sweep + negative suction rebound!

    assert(s.shock_radius_m > 60.0);
    assert(s.peak_overpressure_kpa > 120.0);
    assert(s.peak_wind_ms > 120.0);
    assert(s.min_suction_wind_ms < -15.0);  // Authentic Friedlander negative suction wind reversal!
    assert(s.snapped_trees >= 2);
    // Verify genuine graded forest survival (near trees snap, mid/far trees whip & survive instead of 100% snapping!)
    assert(s.intact_trees + s.whipped_trees >= 8);
    assert(s.avg_leaf_retention_pct < 92.0);
    assert(s.avg_branch_retention_pct < 92.0);
    assert(sol.branches().size() >= 10u);
    assert(s.total_leaves_torn >= 40);
    assert(s.bark_shards >= 4 && s.wood_splinters >= 8);
    assert(sol.statusJson().find("\"bark\"") != std::string::npos);

    // Check at least one snapped tree has its 6-DOF upper crown displaced downwind!
    int flying_crowns = 0;
    int scorched_trees = 0;
    for (const auto& tr : sol.trees()) {
      if (tr.scorch > 0.15) ++scorched_trees;
      if (tr.failure == ms::TreeFailureState::SnappedMidTrunk && std::hypot(tr.upper_x - tr.x, tr.upper_z - tr.z) > 1.0) {
        ++flying_crowns;
      }
    }
    assert(scorched_trees >= 4);
    assert(flying_crowns >= 2);
    std::printf("[TREE-BLAST-2] Airburst Mach Stem OK | peakP=%.0fkPa +u=%.0fm/s -u=%.0fm/s snap=%d brn=%zu lvs=%d leaf=%.1f%% scorch=%d\n",
                s.peak_overpressure_kpa, s.peak_wind_ms, s.min_suction_wind_ms,
                s.snapped_trees, sol.branches().size(), s.total_leaves_torn,
                s.avg_leaf_retention_pct, scorched_trees);
  }

  // 3. Verify Wet Muddy Soil Root-Plate Uprooting + DriveSim Boulevard Layout + Click-to-Detonate!
  {
    ms::TreeBlastWaveConfig cfg{};
    cfg.preset = ms::TreeBlastPreset::Thermobaric10tFuelAir;
    cfg.layout = ms::TreeBlastStandLayout::DriveSimRoadsideBoulevard;
    cfg.tnt_yield_kg = 6000.0;
    cfg.height_of_burst_m = 4.0;
    cfg.soil_firmness = 0.20;  // Wet muddy soil -> whole-tree root-plate uprooting!
    ms::TreeBlastWave3DSolver sol(cfg);
    ms::TreeBlastWaveSummary s{};
    for (int k = 0; k < 110; ++k) s = sol.step(0.025);
    assert(s.uprooted_trees >= 2);
    // Interactive secondary detonation at road center
    sol.detonateAt(8.0, 0.0);
    const auto s2 = sol.step(0.02);
    assert(s2.blast_age_s < 0.05);
    sol.armIntactForest();
    assert(sol.branches().empty() && sol.lastSummary().intact_trees == 22);
    std::printf("[TREE-BLAST-3] Boulevard Uprooting & Re-Detonate OK | uprooted=%d snapped=%d pts=%d\n",
                s.uprooted_trees, s.snapped_trees, s.active_particles);
  }

  // 4. Verify Genuine DriveSim High+ CC0 GLB Loading & Progressive Engine 3D Scene 93 Sync!
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    ms::TreeBlastWaveConfig cfg{};
    cfg.preset = ms::TreeBlastPreset::Airburst1KtMachStem;
    cfg.layout = ms::TreeBlastStandLayout::DriveSimMixedForest;
    ms::TreeBlastWave3DSolver sol(cfg);
    auto pe = ms::buildTreeBlastWave3DPEScene(sol);
    assert(pe.scene != nullptr && pe.camera != nullptr);
    assert(pe.tree_units.size() == sol.trees().size());
    // All 3 genuine DriveSim High+ Poly Haven GLBs MUST parse & load from web/game_assets/!
    const int mask = ms::driveSimTreeGlbLoadedMask();
    assert(mask == 7);
    for (int k = 0; k < 45; ++k) {
      (void)sol.step(0.025);
      ms::syncTreeBlastWave3DPEScene(pe, sol);
    }
    std::printf("[TREE-BLAST-4] DriveSim High+ GLB Scene 93 OK | glb_mask=%d (3/3 GLBs) units=%zu\n",
                mask, pe.tree_units.size());
  }
#endif

  std::printf("ALL DriveSim High+ Trees vs Blast Wave 3D tests PASSED.\n");
  return 0;
}
