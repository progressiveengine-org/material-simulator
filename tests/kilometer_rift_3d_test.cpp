// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for 1-Kilometer Earth Rift & Directional Mega-Blast 3D (Scene 96 / Tab #52):
//   1. Row-Charge 1-km Canal Excavation (Buggy/Taiga): 7 charges, ~1,000 m length, >100 m width, >30 m depth,
//      twin raised lateral ridges, highway bridge collapse, pipeline rupture & Newtonian boulder landing!
//   2. Tectonic Fault Triggering: 1 directional trigger -> bilateral 1-km zigzag rupture + permanent vertical fault scarp!
//   3. Directional Linear Shaped-Charge V-Gorge & Subterranean 1-km Karst Cavern Chain Collapse (0 ridge)!
//   4. Progressive Engine 3D Scene 96 + Longitudinal Cutaway + 4 camera views + 3/3 DriveSim High+ GLB check!

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/kilometer_rift_3d_solver.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

int main() {
  // 1. Project Buggy / Taiga Row-Charge 1-Kilometer Canal Excavation
  {
    ms::KilometerRiftConfig cfg{};
    cfg.technique = ms::RiftBlastTechnique::RowChargeCanal1Km;
    ms::KilometerRift3DSolver sol(cfg);
    assert(sol.charges().size() == 7u);

    ms::KilometerRiftSummary s{};
    for (int k = 0; k < 320; ++k) s = sol.step(0.025);  // 8.0 s full zipper & Newtonian rock landing!
    for (const auto& b : sol.bodies()) {
      assert(std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.z));
    }
    assert(s.charges_detonated == 7);
    assert(s.active_rift_length_m >= 920.0);        // True ~1 km continuous earth rift!
    assert(s.rift_max_width_m > 100.0);
    assert(s.rift_max_depth_m > 32.0);
    assert(s.lateral_ridge_height_m > 8.0);
    assert(s.excavated_volume_m3 > 2.5e6);          // > 2.5 million m^3 displaced rock/earth!
    assert(s.bridge_spans_collapsed >= 8);          // Highway bridge torn apart over the rift!
    assert(s.pipeline_ruptured);                    // Industrial oil/gas pipeline ruptured!
    assert(s.boulders_landed >= 145);               // Newtonian megaboulders landed under g = 9.81 m/s^2!
    assert(sol.sampleTerrainY(0.0, sol.riftCenterZ(0.0)) < -30.0);
    assert(sol.statusJson().find("\"volm\"") != std::string::npos);
    std::printf("[KM-RIFT-1] Row-Charge 1km Canal OK | L=%.0fm W=%.1fm D=%.1fm vol=%.2fMm3 br=%d/%d landed=%d/180 Mw=%.2f\n",
                s.active_rift_length_m, s.rift_max_width_m, s.rift_max_depth_m,
                s.excavated_volume_m3 / 1.0e6, s.bridge_spans_collapsed, s.bridge_spans_total,
                s.boulders_landed, s.seismic_mw);
  }

  // 2. Tectonic Pre-Stressed Fault Triggering: 1 trigger -> bilateral 1-km zigzag rupture + vertical scarp!
  {
    ms::KilometerRiftConfig cfg{};
    cfg.technique = ms::RiftBlastTechnique::TectonicFaultTrigger;
    ms::KilometerRift3DSolver sol(cfg);
    assert(sol.charges().size() == 1u);
    ms::KilometerRiftSummary s{};
    for (int k = 0; k < 240; ++k) s = sol.step(0.025);
    assert(s.active_rift_length_m >= 950.0);
    assert(s.fault_scarp_offset_m >= 8.0);          // Permanent vertical tectonic fault scarp!
    assert(s.seismic_mw > 5.8);                     // Stored tectonic crustal strain boosts M_w!
    const double y_south = sol.sampleTerrainY(0.0, sol.riftCenterZ(0.0) + 120.0);
    const double y_north = sol.sampleTerrainY(0.0, sol.riftCenterZ(0.0) - 120.0);
    assert(y_south - y_north > 3.5);                // Measurable tectonic elevation drop across fault!
    std::printf("[KM-RIFT-2] Tectonic Fault Unzipping OK | L=%.0fm D=%.1fm scarp=%.1fm Mw=%.2f dY=%.1fm\n",
                s.active_rift_length_m, s.rift_max_depth_m, s.fault_scarp_offset_m, s.seismic_mw, y_south - y_north);
  }

  // 3. Directional Shaped-Charge V-Gorge & Subterranean Karst Cavern Chain Collapse
  {
    ms::KilometerRiftConfig cfg_v{};
    cfg_v.technique = ms::RiftBlastTechnique::DirectionalShapedWedge;
    ms::KilometerRift3DSolver sol_v(cfg_v);
    ms::KilometerRiftSummary sv{};
    for (int k = 0; k < 200; ++k) sv = sol_v.step(0.025);
    assert(sv.active_rift_length_m >= 900.0 && sv.rift_max_depth_m > 40.0 && sv.lateral_ridge_height_m > 10.0);

    ms::KilometerRiftConfig cfg_k{};
    cfg_k.technique = ms::RiftBlastTechnique::KarstCavernCollapse;
    ms::KilometerRift3DSolver sol_k(cfg_k);
    ms::KilometerRiftSummary sk{};
    for (int k = 0; k < 220; ++k) sk = sol_k.step(0.025);
    assert(sk.active_rift_length_m >= 880.0 && sk.lateral_ridge_height_m == 0.0 && sk.rift_max_depth_m > 35.0);
    sol_k.armIntactTerrain();
    assert(sol_k.lastSummary().active_rift_length_m == 0.0);
    std::printf("[KM-RIFT-3] Shaped V-Gorge & Karst Collapse OK | V_D=%.1fm ridge=%.1fm | Karst_D=%.1fm ridge=%.1fm\n",
                sv.rift_max_depth_m, sv.lateral_ridge_height_m, sk.rift_max_depth_m, sk.lateral_ridge_height_m);
  }

  // 4. Progressive Engine 3D Scene 96 + 4 Camera Views + Cutaway + 3/3 DriveSim High+ GLB check!
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    ms::KilometerRiftConfig cfg{};
    cfg.technique = ms::RiftBlastTechnique::RowChargeCanal1Km;
    ms::KilometerRift3DSolver sol(cfg);
    auto pe = ms::buildKilometerRift3DPEScene(sol);
    assert(pe.scene != nullptr && pe.camera != nullptr);
    assert(pe.rear_terrain_mesh != nullptr && pe.front_terrain_mesh != nullptr && pe.cutaway_wall_mesh != nullptr);
    assert(pe.body_meshes.size() == sol.bodies().size() && pe.body_meshes.size() >= 220u);
    assert(ms::driveSimTreeGlbLoadedMask() == 7);
    assert(!pe.cutaway_enabled && pe.front_terrain_mesh->visible && !pe.cutaway_wall_mesh->visible);
    ms::setKilometerRiftCameraView(pe, 1);  // Longitudinal 1-km Geological Cutaway!
    assert(pe.cutaway_enabled && !pe.front_terrain_mesh->visible && pe.cutaway_wall_mesh->visible);
    ms::setKilometerRiftCameraView(pe, 2);
    ms::setKilometerRiftCameraView(pe, 3);
    ms::setKilometerRiftCameraView(pe, 0);
    for (int k = 0; k < 40; ++k) {
      (void)sol.step(0.025);
      ms::syncKilometerRift3DPEScene(pe, sol);
    }
    std::printf("[KM-RIFT-4] PE 3D Scene 96 1.2km Rift OK | bodies=%zu charges=%zu trees=%zu glb_mask=%d\n",
                pe.body_meshes.size(), pe.cavity_meshes.size(), pe.tree_units.size(), ms::driveSimTreeGlbLoadedMask());
  }
#endif

  std::printf("ALL 1-Kilometer Earth Rift & Directional Mega-Blast tests PASSED.\n");
  return 0;
}
