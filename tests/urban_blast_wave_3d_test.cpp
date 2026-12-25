// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Complex Industrial & Residential Quarter vs East Mega Blast Wave 2.0 (Scene 94):
//   1. 15 kt Eastward Mach Stem: 108-block Brick Workshop blowout, 72-arc Hollow 26 m Smokestack shatter,
//      steel silo buckling, rail tank car derailment, timber house tiles/rafters/planks, 55 windows & DriveSim trees!
//   2. 50 kt Extreme Mach Wave: exterior apartment walls & RC floor slabs blow out exposing inner rooms & rebar!
//   3. 20 t Port/Plant Blast: steep spatial attenuation gradient (East > 3x West) + Rebuild/Arm reset!
//   4. Progressive Engine 3D Scene 94 + 3/3 DriveSim High+ CC0 GLB integration check!

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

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

    // Record initial heights to verify ZERO fake upward floating on heavy masonry/bricks!
    std::vector<double> init_y(sol.masonry().size(), 0.0);
    for (std::size_t i = 0; i < sol.masonry().size(); ++i) init_y[i] = sol.masonry()[i].y;

    ms::UrbanBlastWaveSummary s{};
    double max_masonry_y_gain = 0.0;
    double fx_at_040s = 66.0;
    int wshop_failed_24s = 0, wshop_grounded_24s = 0;
    for (int k = 0; k < 160; ++k) {
      s = sol.step(0.025);
      for (std::size_t i = 0; i < sol.masonry().size(); ++i) {
        const auto& m = sol.masonry()[i];
        assert(std::isfinite(m.x) && std::isfinite(m.y) && std::isfinite(m.z));
        max_masonry_y_gain = std::max(max_masonry_y_gain, m.y - init_y[i]);
      }
      if (k == 15) fx_at_040s = s.wavefront_x_m;  // t = 0.40 s
      if (k == 95) {  // t = 2.40 s: Workshop #2 bricks must already have landed under 9.81 m/s^2 gravity!
        for (const auto& m : sol.masonry()) {
          if (m.kind == 1 && m.failed) {
            ++wshop_failed_24s;
            if (m.grounded) ++wshop_grounded_24s;
          }
        }
      }
    }
    for (const auto& p : sol.particles()) {
      assert(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    }

    assert(fx_at_040s < -55.0);                // True 1:1 physical Mach shock speed (> 400 m/s)!
    assert(max_masonry_y_gain < 0.25);         // ZERO synthetic upward brick launch!
    assert(wshop_failed_24s >= 30 && wshop_grounded_24s * 4 >= wshop_failed_24s * 3);  // >= 75% landed by 2.4 s!
    assert(s.flying_bricks == 0);              // By t = 4.0 s ZERO heavy clay bricks linger in mid-air!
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

    std::printf("[URBAN-BLAST-1] 15kt Newtonian 1:1 OK | fx(0.4s)=%.1fm maxYGain=%.2fm wshopLand=%d/%d@2.4s fbrk(4s)=%d chim=%d/%d\n",
                fx_at_040s, max_masonry_y_gain, wshop_grounded_24s, wshop_failed_24s,
                s.flying_bricks, s.chimney_bricks_fallen, s.chimney_bricks_total);
  }

  // 2. 50 kt Extreme Mach Wave: mass/inertia separation (steel sheets >> 63-ton RC floor slabs!)
  {
    ms::UrbanBlastWaveConfig cfg{};
    cfg.preset = ms::UrbanBlastPreset::ExtremeMach50KtEast;
    ms::UrbanBlastWave3DSolver sol(cfg);
    std::vector<double> init_pan_x(sol.panels().size(), 0.0);
    for (std::size_t i = 0; i < sol.panels().size(); ++i) init_pan_x[i] = sol.panels()[i].x;
    std::vector<double> init_blk_x(sol.masonry().size(), 0.0);
    for (std::size_t i = 0; i < sol.masonry().size(); ++i) init_blk_x[i] = sol.masonry()[i].x;

    ms::UrbanBlastWaveSummary s{};
    for (int k = 0; k < 130; ++k) s = sol.step(0.025);
    assert(s.east_peak_p_kpa > 95.0);
    assert(s.apt_panels_blown >= 20);         // Exterior apartment wall panels & balconies blown off!
    assert(s.apt_slabs_collapsed >= 4);       // Eastern RC floor slabs collapse!
    assert(s.trees_snapped >= 2);

    double sheet_dx_sum = 0.0, slab_dx_sum = 0.0;
    int sheet_n = 0, slab_n = 0;
    for (std::size_t i = 0; i < sol.panels().size(); ++i) {
      if (sol.panels()[i].detached && (sol.panels()[i].group == 0 || sol.panels()[i].group == 1)) {
        sheet_dx_sum += (init_pan_x[i] - sol.panels()[i].x);
        ++sheet_n;
      }
    }
    for (std::size_t i = 0; i < sol.masonry().size(); ++i) {
      if (sol.masonry()[i].failed && sol.masonry()[i].kind == 3) {
        slab_dx_sum += (init_blk_x[i] - sol.masonry()[i].x);
        ++slab_n;
      }
    }
    const double mean_sheet_dx = (sheet_n > 0) ? (sheet_dx_sum / sheet_n) : 0.0;
    const double mean_slab_dx = (slab_n > 0) ? (slab_dx_sum / slab_n) : 100.0;
    assert(mean_sheet_dx > 2.5 * std::max(0.5, mean_slab_dx));  // Light steel sheets fly >> 63-ton RC floor slabs!
    std::printf("[URBAN-BLAST-2] 50kt Inertia Separation OK | sheet_dx=%.1fm vs 63t_slab_dx=%.1fm apt_p=%d apt_s=%d snap=%d\n",
                mean_sheet_dx, mean_slab_dx, s.apt_panels_blown, s.apt_slabs_collapsed, s.trees_snapped);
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
