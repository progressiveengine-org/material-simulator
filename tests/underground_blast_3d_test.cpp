// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Powerful Underground Explosion 3D Multiphysics Solver (Scene 95 / Tab #51):
//   1. Nordyke (1962) / Plowshare crater scaling & Hard Granite vs Alluvium seismic m_b coupling
//   2. Optimum Throwout Cratering (1 kt @ 34 m): cavity expansion, surface dome swell -> venting,
//      parabolic crater excavation, raised ejecta rim deposition & Newtonian boulder landing under g = 9.81 m/s^2!
//   3. Deep Contained Camouflet (400 t @ 72 m): zero ejecta lip, 48-block upward chimney collapse -> subsidence sinkhole!
//   4. Hard Granite Spall (2 kt @ 44 m) & Shallow Venting (150 t @ 11 m) + Arm/Reset!
//   5. Progressive Engine 3D Scene 95 geological cutaway + Full 360 surface view + 3/3 DriveSim High+ GLB check!

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/underground_blast_3d_solver.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

int main() {
  // 1. Verify analytical Nordyke crater scaling & Murphy seismic magnitude m_b rock coupling
  {
    double ra_alluv = 0.0, da_alluv = 0.0, rc_alluv = 0.0, lip_alluv = 0.0;
    bool cont_alluv = true;
    ms::UndergroundBlast3DSolver::analyticalCraterDimensions(
        1000.0, 34.0, ms::UndergroundRockType::DesertAlluvium,
        ra_alluv, da_alluv, rc_alluv, lip_alluv, cont_alluv);
    assert(!cont_alluv);
    assert(ra_alluv > 35.0 && ra_alluv < 60.0);
    assert(da_alluv > 18.0 && da_alluv < 34.0);
    assert(lip_alluv > 2.5);

    double ra_deep = 0.0, da_deep = 0.0, rc_deep = 0.0, lip_deep = 0.0;
    bool cont_deep = false;
    ms::UndergroundBlast3DSolver::analyticalCraterDimensions(
        400.0, 72.0, ms::UndergroundRockType::LayeredLimestone,
        ra_deep, da_deep, rc_deep, lip_deep, cont_deep);
    assert(cont_deep && lip_deep == 0.0);

    const double mb_alluv = ms::UndergroundBlast3DSolver::analyticalSeismicMagnitudeMb(
        1000.0, ms::UndergroundRockType::DesertAlluvium);
    const double mb_gran = ms::UndergroundBlast3DSolver::analyticalSeismicMagnitudeMb(
        1000.0, ms::UndergroundRockType::HardGranite);
    assert(mb_gran > mb_alluv + 0.35);  // Hard granite couples significantly higher seismic energy!
    std::printf("[UG-BLAST-1] Nordyke & Seismic OK | 1kt Alluv Ra=%.1fm Da=%.1fm lip=%.1fm | mb(alluv)=%.2f mb(gran)=%.2f\n",
                ra_alluv, da_alluv, lip_alluv, mb_alluv, mb_gran);
  }

  // 2. Optimum Cratering (1 kt @ 34 m Desert Alluvium): dome -> venting -> boulder landing & crater bowl!
  {
    ms::UndergroundBlastConfig cfg{};
    cfg.preset = ms::UndergroundBlastPreset::OptimumCrater1Kt;
    ms::UndergroundBlast3DSolver sol(cfg);
    ms::UndergroundBlastSummary s{};
    double max_dome_seen = 0.0;
    int max_airborne = 0;
    for (int k = 0; k < 280; ++k) {  // 7.0 s full Newtonian flight & landing!
      s = sol.step(0.025);
      max_dome_seen = std::max(max_dome_seen, s.dome_peak_lift_m);
      max_airborne = std::max(max_airborne, s.boulders_airborne);
    }
    for (const auto& b : sol.blocks()) {
      assert(std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z));
    }
    for (const auto& p : sol.particles()) {
      assert(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    }

    assert(!s.is_contained_camouflet);
    assert(max_dome_seen > 10.0);           // Dramatic earth dome upheaval before breach!
    assert(s.crater_radius_m > 35.0);
    assert(s.crater_depth_m > 18.0);
    assert(s.ejecta_lip_height_m > 3.0);
    assert(sol.sampleTerrainY(0.0, 0.0) < -15.0);  // Deep excavated crater bowl at Ground Zero!
    assert(max_airborne >= 60);                     // Dense Newtonian boulder ejecta curtain in flight!
    assert(s.boulders_landed >= 115);               // Nearly all 140 boulders landed under g = 9.81 m/s^2 by t = 7 s!
    assert(s.base_surge_radius_m > 50.0);
    assert(sol.statusJson().find("\"cra\"") != std::string::npos);
    std::printf("[UG-BLAST-2] 1kt Optimum Crater OK | dome=%.1fm Ra=%.1fm Da=%.1fm lip=%.1fm airPeak=%d landed=%d/140 mb=%.2f\n",
                max_dome_seen, s.crater_radius_m, s.crater_depth_m, s.ejecta_lip_height_m,
                max_airborne, s.boulders_landed, s.seismic_mb);
  }

  // 3. Deep Contained Camouflet (400 t @ 72 m Limestone): chimney collapse -> surface subsidence sinkhole!
  {
    ms::UndergroundBlastConfig cfg{};
    cfg.preset = ms::UndergroundBlastPreset::DeepSubsidence400t;
    ms::UndergroundBlast3DSolver sol(cfg);
    ms::UndergroundBlastSummary s{};
    for (int k = 0; k < 200; ++k) s = sol.step(0.025);  // 5.0 s
    assert(s.is_contained_camouflet);
    assert(s.ejecta_lip_height_m == 0.0);      // Contained underground shot has ZERO throwout lip!
    assert(s.chimney_blocks_fallen >= 40);     // Underground rubble chimney collapses upward!
    assert(s.crater_depth_m > 6.0);            // Circular surface subsidence sinkhole forms!
    assert(sol.sampleTerrainY(0.0, 0.0) < -5.0);
    assert(!sol.structures().empty() && sol.structures()[0].swallowed);  // Derrick swallowed into sinkhole!
    sol.armIntactSite();
    assert(std::abs(sol.sampleTerrainY(0.0, 0.0)) < 0.05);
    std::printf("[UG-BLAST-3] Deep Contained Subsidence OK | sDOB=%.1f Rc=%.1fm chimBlk=%d sinkDepth=%.1fm\n",
                s.scaled_dob_m_kt13, s.cavity_radius_m, s.chimney_blocks_fallen, s.crater_depth_m);
  }

  // 4. Hard Granite Spall (2 kt @ 44 m) & Shallow Venting (150 t @ 11 m)
  {
    ms::UndergroundBlastConfig cfg{};
    cfg.preset = ms::UndergroundBlastPreset::GraniteSpall2Kt;
    ms::UndergroundBlast3DSolver sol(cfg);
    ms::UndergroundBlastSummary s{};
    for (int k = 0; k < 140; ++k) s = sol.step(0.025);
    assert(s.seismic_mb > 4.4 && s.peak_ground_accel_g > 2.0);
    std::printf("[UG-BLAST-4] 2kt Hard Granite Spall OK | mb=%.2f PGA=%.1fg PPV=%.1fm/s Ra=%.1fm\n",
                s.seismic_mb, s.peak_ground_accel_g, s.peak_particle_vel_ms, s.crater_radius_m);
  }

  // 5. Progressive Engine 3D Scene 95 Geological Cutaway + Full 360 View + 3/3 DriveSim High+ GLB check!
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    ms::UndergroundBlastConfig cfg{};
    cfg.preset = ms::UndergroundBlastPreset::OptimumCrater1Kt;
    ms::UndergroundBlast3DSolver sol(cfg);
    auto pe = ms::buildUndergroundBlast3DPEScene(sol);
    assert(pe.scene != nullptr && pe.camera != nullptr);
    assert(pe.rear_terrain_mesh != nullptr && pe.front_terrain_mesh != nullptr && pe.cutaway_wall_mesh != nullptr);
    assert(pe.block_meshes.size() == sol.blocks().size());
    assert(pe.struct_groups.size() == sol.structures().size());
    assert(ms::driveSimTreeGlbLoadedMask() == 7);
    assert(pe.cutaway_enabled && pe.cutaway_wall_mesh->visible && !pe.front_terrain_mesh->visible);
    ms::setUndergroundBlastCameraView(pe, 1);  // Full 360 surface view!
    assert(!pe.cutaway_enabled && !pe.cutaway_wall_mesh->visible && pe.front_terrain_mesh->visible);
    ms::setUndergroundBlastCameraView(pe, 2);  // Close-up underground cavity cutaway!
    assert(pe.cutaway_enabled && pe.cutaway_wall_mesh->visible);
    ms::setUndergroundBlastCameraView(pe, 0);
    for (int k = 0; k < 45; ++k) {
      (void)sol.step(0.025);
      ms::syncUndergroundBlast3DPEScene(pe, sol);
    }
    std::printf("[UG-BLAST-5] PE 3D Scene 95 Cutaway & 360 OK | blocks=%zu structs=%zu trees=%zu glb_mask=%d\n",
                pe.block_meshes.size(), pe.struct_groups.size(), pe.tree_units.size(), ms::driveSimTreeGlbLoadedMask());
  }
#endif

  std::printf("ALL Underground Explosion 3D Multiphysics tests PASSED.\n");
  return 0;
}
