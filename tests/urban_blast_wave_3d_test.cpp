// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Complex Industrial & Residential Quarter vs Large East-to-West Blast Wave (Scene 94):
//   1. 15 kt Eastward Mach Stem: Steel Industrial Hall shed stripping, 26 m 8-ring smokestack break,
//      steel silo buckling, timber house collapse, 45-window E->W blowout cascade & DriveSim tree bark/splinters/branches
//   2. 50 kt Extreme Mach Wave: progressive collapse of Eastern 5-story apartment structural concrete bays
//   3. 20 t Port/Plant Blast: steep spatial attenuation gradient (East industrial damage > West residential)
//   4. Progressive Engine 3D Scene 94 + 3/3 DriveSim High+ CC0 GLB integration check!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/urban_blast_wave_3d_solver.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

int main() {
  // 1. 15 kt Eastward Mach Stem across Industrial + Residential District
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::MegaAirburst15KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    assert(sol.panels().size() >= 50u);
    assert(sol.windows().size() >= 50u);
    assert(sol.trees().size() == 16u);

    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 160; ++k) s = sol.step(0.025);  // 4.0 s full East -> West sweep + negative suction!

    assert(s.wavefront_x_m < -45.0);
    assert(s.east_peak_p_kpa > 40.0 && s.east_peak_p_kpa > s.west_peak_p_kpa);
    assert(s.peak_wind_west_ms > 70.0);
    assert(s.peak_suction_east_ms > 15.0);
    assert(s.panels_stripped >= 28);        // Industrial Hall #1 + Workshop + Timber House stripped!
    assert(s.chimney_rings_fallen >= 4);    // 26 m smokestack snaps & topples West!
    assert(s.windows_shattered >= 40);      // Apartment & factory windows blow out E -> W!
    assert(s.timber_panels_lost >= 6);      // 2-story timber house collapses!
    assert(s.torn_branches >= 4);           // DriveSim boulevard trees shed forked branches!
    assert(sol.statusJson().find("\"chim\"") != std::string::npos);

    // Verify Steel Silos dented inward on East face
    assert(!sol.silos().empty() && sol.silos()[0].dent_east > 0.25);

    std::printf("[URBAN-BLAST-1] 15kt East Mach OK | Pe=%.1fkPa Pw=%.1fkPa -u=%.0fm/s +suct=%.0fm/s panels=%d/%d chim=%d win=%d/%d brn=%d\n",
                s.east_peak_p_kpa, s.west_peak_p_kpa, s.peak_wind_west_ms, s.peak_suction_east_ms,
                s.panels_stripped, s.panels_total, s.chimney_rings_fallen,
                s.windows_shattered, s.windows_total, s.torn_branches);
  }

  // 2. 50 kt Extreme Mach Wave: progressive collapse of Eastern 5-story apartment structural concrete bays!
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::ExtremeMach50KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 130; ++k) s = sol.step(0.025);
    assert(s.east_peak_p_kpa > 95.0);
    assert(s.apt_bays_collapsed >= 4);      // Eastern residential bays collapse in 6-DOF concrete slabs!
    assert(s.trees_snapped >= 2);           // East/Center DriveSim trees snap mid-trunk!
    std::printf("[URBAN-BLAST-2] 50kt Extreme OK | Pe=%.1fkPa apt_collapsed=%d trees_snapped=%d bark=%d spl=%d\n",
                s.east_peak_p_kpa, s.apt_bays_collapsed, s.trees_snapped, s.bark_shards, s.wood_splinters);
  }

  // 3. 20 t Port/Plant Blast: steep spatial attenuation gradient (East > 3x West) + Rebuild/Arm reset!
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::PortPlantExplosion20tEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 110; ++k) s = sol.step(0.025);
    assert(s.east_peak_p_kpa > 75.0 && s.west_peak_p_kpa < 40.0);
    assert(s.panels_stripped >= 20);
    assert(s.apt_bays_collapsed == 0);      // West apartment block survives structurally, only glass blows!
    sol.armIntactDistrict();
    assert(sol.lastSummary().panels_stripped == 0 && sol.lastSummary().windows_shattered == 0);
    std::printf("[URBAN-BLAST-3] 20t Port Gradient & Arm OK | Pe=%.1fkPa Pw=%.1fkPa win=%d apt_c=%d\n",
                s.east_peak_p_kpa, s.west_peak_p_kpa, s.windows_shattered, s.apt_bays_collapsed);
  }

  // 4. Verify Progressive Engine 3D Scene 94 + 3/3 DriveSim High+ GLB loading!
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::MegaAirburst15KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    auto pe = ms::buildUrbanBlastWave3DPEScene(sol);
    assert(pe.scene != nullptr && pe.camera != nullptr);
    assert(pe.panel_meshes.size() == sol.panels().size());
    assert(pe.masonry_groups.size() == sol.masonry().size());
    assert(pe.window_meshes.size() == sol.windows().size());
    assert(ms::driveSimTreeGlbLoadedMask() == 7);
    ms::setUrbanBlastCameraView(pe, 1);
    ms::setUrbanBlastCameraView(pe, 2);
    ms::setUrbanBlastCameraView(pe, 0);
    for (int k = 0; k < 45; ++k) {
      (void)sol.step(0.025);
      ms::syncUrbanBlastWave3DPEScene(pe, sol);
    }
    std::printf("[URBAN-BLAST-4] PE 3D Scene 94 OK | panels=%zu masonry=%zu windows=%zu trees=%zu glb_mask=%d\n",
                pe.panel_meshes.size(), pe.masonry_groups.size(), pe.window_meshes.size(),
                pe.tree_units.size(), ms::driveSimTreeGlbLoadedMask());
  }
#endif

  return 0;
}
