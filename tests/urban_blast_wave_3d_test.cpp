// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Complex Industrial & Residential Quarter vs East Mega Blast Wave 2.0 (Scene 94):
//   1. 15 kt Eastward Mach Stem: 108-block Brick Workshop blowout, 72-arc Hollow 26 m Smokestack shatter,
//      steel silo buckling, rail tank car derailment, timber house tiles/rafters/planks, 55 windows & DriveSim trees!
//   2. 50 kt Extreme Mach Wave: exterior apartment walls & RC floor slabs blow out exposing inner rooms & rebar!
//   3. 20 t Port/Plant Blast: steep spatial attenuation gradient (East > 3x West) + Rebuild/Arm reset!
//   4. Progressive Engine 3D Scene 94 + 3/3 DriveSim High+ CC0 GLB integration check!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/urban_blast_wave_3d_solver.h"
#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

int main() {
  // 1. 15 kt Eastward Mach Stem across Brick Workshop, Hollow Smokestack, Steel Hall & 5F Residential Block
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::MegaAirburst15KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    assert(sol.panels().size() >= 85u);
    assert(sol.masonry().size() >= 250u);  // 72 chimney arcs + 108 workshop bricks + 86 apt/stove/plinth elements!
    assert(sol.windows().size() >= 50u);
    assert(sol.trees().size() == 16u);

    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 160; ++k) s = sol.step(0.025);

    assert(s.wavefront_x_m < -45.0);
    assert(s.east_peak_p_kpa > 40.0 && s.east_peak_p_kpa > s.west_peak_p_kpa);
    assert(s.peak_wind_west_ms > 70.0);
    assert(s.peak_suction_east_ms > 15.0);
    assert(s.panels_stripped >= 60);
    assert(s.chimney_bricks_fallen >= 36);    // Upper hollow chimney arcs shatter into flying red bricks!
    assert(s.workshop_bricks_fallen >= 30);   // Brick Workshop #2 walls blow out brick-by-brick!
    assert(s.windows_shattered >= 40);
    assert(s.timber_pieces_lost >= 20);
    assert(s.tank_car_derailed);              // Steel rail tank car derails & rolls Westward!
    assert(s.torn_branches >= 4);
    assert(!sol.silos().empty() && sol.silos()[0].dent_east > 0.25);
    assert(sol.statusJson().find("\"fbrk\"") != std::string::npos);

    std::printf("[URBAN-BLAST-1] 15kt Brick-by-Brick OK | Pe=%.1fkPa Pw=%.1fkPa chim=%d/%d wshop_brk=%d apt_p=%d tank=%d\n",
                s.east_peak_p_kpa, s.west_peak_p_kpa, s.chimney_bricks_fallen, s.chimney_bricks_total,
                s.workshop_bricks_fallen, s.apt_panels_blown, s.tank_car_derailed ? 1 : 0);
  }

  // 2. 50 kt Extreme Mach Wave: exterior precast panels & RC floor slabs collapse exposing inner rooms & rebar!
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::ExtremeMach50KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 130; ++k) s = sol.step(0.025);
    assert(s.east_peak_p_kpa > 95.0);
    assert(s.apt_panels_blown >= 20);         // Exterior apartment wall panels & balconies blown off!
    assert(s.apt_slabs_collapsed >= 4);       // Eastern RC floor slabs collapse!
    assert(s.trees_snapped >= 2);
    std::printf("[URBAN-BLAST-2] 50kt Extreme OK | Pe=%.1fkPa apt_panels=%d apt_slabs=%d fbrk=%d fcon=%d snap=%d\n",
                s.east_peak_p_kpa, s.apt_panels_blown, s.apt_slabs_collapsed,
                s.flying_bricks, s.flying_concrete, s.trees_snapped);
  }

  // 3. 20 t Port/Plant Blast: steep spatial attenuation gradient (East > 3x West) + Rebuild/Arm reset!
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::PortPlantExplosion20tEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 110; ++k) s = sol.step(0.025);
    assert(s.east_peak_p_kpa > 75.0 && s.west_peak_p_kpa < 40.0);
    assert(s.workshop_bricks_fallen >= 25);
    assert(s.apt_slabs_collapsed == 0);       // West apartment slabs survive structurally, windows shatter!
    sol.armIntactDistrict();
    assert(sol.lastSummary().masonry_broken == 0 && sol.lastSummary().windows_shattered == 0);
    std::printf("[URBAN-BLAST-3] 20t Port Gradient & Arm OK | Pe=%.1fkPa Pw=%.1fkPa wshop=%d apt_slabs=%d\n",
                s.east_peak_p_kpa, s.west_peak_p_kpa, s.workshop_bricks_fallen, s.apt_slabs_collapsed);
  }

  // 4. Verify Progressive Engine 3D Scene 94 2.0 + 3/3 DriveSim High+ GLB loading!
#if MS_HAS_PROGRESSIVE_ENGINE
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::MegaAirburst15KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    auto pe = ms::buildUrbanBlastWave3DPEScene(sol);
    assert(pe.scene != nullptr && pe.camera != nullptr && pe.tank_car_group != nullptr);
    assert(pe.panel_meshes.size() == sol.panels().size());
    assert(pe.masonry_groups.size() == sol.masonry().size());
    assert(pe.window_meshes.size() == sol.windows().size());
    assert(pe.brick_debris_meshes.size() == 140u && pe.concrete_debris_meshes.size() == 100u);
    assert(ms::driveSimTreeGlbLoadedMask() == 7);
    ms::setUrbanBlastCameraView(pe, 1);
    ms::setUrbanBlastCameraView(pe, 2);
    ms::setUrbanBlastCameraView(pe, 0);
    for (int k = 0; k < 45; ++k) {
      (void)sol.step(0.025);
      ms::syncUrbanBlastWave3DPEScene(pe, sol);
    }
    std::printf("[URBAN-BLAST-4] PE 3D Scene 94 2.0 OK | panels=%zu masonry=%zu windows=%zu trees=%zu glb_mask=%d\n",
                pe.panel_meshes.size(), pe.masonry_groups.size(), pe.window_meshes.size(),
                pe.tree_units.size(), ms::driveSimTreeGlbLoadedMask());
  }
#endif

  return 0;
}
