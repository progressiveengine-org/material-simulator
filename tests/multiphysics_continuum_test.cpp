// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "materials/material_spec.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "render/pe_scene_bridge.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/renderer.h"
#include "platform/glhost.h"
#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif
#endif

namespace {

void testOrthotropicTimberAndMoisture() {
  ms::OrthotropicTimberSpec pine_dry;
  pine_dry.moisture_content_pct = 12.0;
  pine_dry.grain_angle_deg = 0.0;
  const auto along = ms::evaluateOrthotropicTimberStress2D(pine_dry, 1e-3, 0.0, 0.0);

  ms::OrthotropicTimberSpec pine_cross = pine_dry;
  pine_cross.grain_angle_deg = 90.0;
  const auto across = ms::evaluateOrthotropicTimberStress2D(pine_cross, 1e-3, 0.0, 0.0);

  // Scots Pine C24 longitudinal-to-transverse stiffness ratio must match 11.0 / 0.37 ~ 29.73
  const double aniso_ratio = along.effective_e_x_pa / across.effective_e_x_pa;
  assert(aniso_ratio > 28.0 && aniso_ratio < 31.5);
  assert(across.tsai_wu_failure_index > along.tsai_wu_failure_index * 1.2);

  // Moisture increase (12% -> 26%) must reduce stiffness & safety factor and increase deflection
  ms::OrthotropicTimberSpec pine_wet = pine_dry;
  pine_wet.moisture_content_pct = 26.0;
  const auto joist_dry = ms::evaluateOrthotropicTimberBeam(pine_dry, 2.0, 0.05, 0.15, 1800.0);
  const auto joist_wet = ms::evaluateOrthotropicTimberBeam(pine_wet, 2.0, 0.05, 0.15, 1800.0);
  assert(joist_wet.effective_e_pa < joist_dry.effective_e_pa * 0.85);
  assert(joist_wet.max_deflection_m > joist_dry.max_deflection_m * 1.15);
  assert(joist_wet.safety_factor < joist_dry.safety_factor * 0.70);
  assert(!joist_dry.failure_predicted);

  std::printf("[PASS] Orthotropic Timber C24 (E_L/E_T=%.2fx, dry SF=%.2f / w=%.2f mm vs 26%% MC SF=%.2f / w=%.2f mm)\n",
              aniso_ratio, joist_dry.safety_factor, joist_dry.max_deflection_m * 1e3,
              joist_wet.safety_factor, joist_wet.max_deflection_m * 1e3);
}

void testHyperelasticMullinsRubber() {
  ms::HyperelasticRubberSpec tire;
  double w_max = 0.0;

  // Undeformed state lambda = 1 -> zero stress
  const auto rest = ms::evaluateMullinsRubberUniaxial(tire, 1.0, w_max);
  assert(std::abs(rest.engineering_stress_pa) < 1e-9);
  assert(std::abs(rest.mullins_eta - 1.0) < 1e-9);

  // Virgin loading up to 200% stretch (lambda = 3.0)
  double work_load = 0.0;
  double prev_lam = 1.0;
  double prev_p = 0.0;
  double load_at_2 = 0.0;
  for (int i = 1; i <= 40; ++i) {
    const double lam = 1.0 + 2.0 * (static_cast<double>(i) / 40.0);
    const auto st = ms::evaluateMullinsRubberUniaxial(tire, lam, w_max);
    assert(std::abs(st.mullins_eta - 1.0) < 1e-9);
    if (i == 20) load_at_2 = st.engineering_stress_pa;
    work_load += 0.5 * (prev_p + st.engineering_stress_pa) * (lam - prev_lam);
    prev_lam = lam;
    prev_p = st.engineering_stress_pa;
  }
  assert(prev_p > 3.5e6);

  // Cyclic unloading back to lambda = 1.0 -> Ogden-Roxburgh Mullins softening must be active!
  double work_unload = 0.0;
  double unload_at_2 = 0.0;
  for (int i = 39; i >= 0; --i) {
    const double lam = 1.0 + 2.0 * (static_cast<double>(i) / 40.0);
    const auto st = ms::evaluateMullinsRubberUniaxial(tire, lam, w_max);
    if (i == 20) {
      unload_at_2 = st.engineering_stress_pa;
      assert(st.mullins_eta < 0.85);
    }
    work_unload += 0.5 * (prev_p + st.engineering_stress_pa) * (prev_lam - lam);
    prev_lam = lam;
    prev_p = st.engineering_stress_pa;
  }
  const double hysteresis_j_m3 = work_load - work_unload;
  assert(unload_at_2 < load_at_2 * 0.85);
  assert(hysteresis_j_m3 > 1.0e5);

  // 2D tensor Neo-Hookean identity deformation F = I -> exact zero stress
  const auto p_id = ms::evaluateNeoHookeanPiola2D({1.0, 0.0, 0.0, 1.0}, tire.mu_pa, 1.0e8, 1.0);
  for (double v : p_id) assert(std::abs(v) < 1e-9);

  std::printf("[PASS] Hyperelastic Mullins Tire Rubber (load@2x=%.2f MPa vs unload@2x=%.2f MPa, hysteresis=%.2f MJ/m^3)\n",
              load_at_2 * 1e-6, unload_at_2 * 1e-6, hysteresis_j_m3 * 1e-6);
}

void testCoupledThermomechanicsLaserAndSolder() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel != nullptr);

  // 1. 1.6 kW industrial fiber laser cutting 2 mm AISI 4340 steel sheet
  ms::Thermomechanical2DConfig laser_cfg;
  laser_cfg.source_power_w = 1600.0;
  laser_cfg.source_absorptivity = 0.55;
  laser_cfg.spot_radius_m = 0.0022;
  laser_cfg.scan_speed_x_m_s = 0.012;
  laser_cfg.melt_temp_k = 1793.15;
  ms::CoupledThermomechanical2DSolver laser_sim(*steel, laser_cfg);
  const auto laser_res = laser_sim.step(1.2);
  assert(laser_res.peak_temp_k > laser_cfg.melt_temp_k);
  assert(laser_res.melt_pool_active);
  assert(laser_res.melted_cells >= 1);
  assert(laser_res.peak_thermal_stress_mpa > 1000.0);

  // 2. 60 W soldering station on PCB copper/FR-4 pad (SAC305 melting at 490.15 K, FR-4 T_g 413 K)
  ms::MaterialSpec pcb_pad = *steel;
  pcb_pad.density_kg_m3 = 4200.0;
  pcb_pad.specific_heat_j_kgk = 650.0;
  pcb_pad.thermal_conductivity_w_mk = 35.0;
  ms::Thermomechanical2DConfig solder_cfg;
  solder_cfg.width_m = 0.03;
  solder_cfg.height_m = 0.03;
  solder_cfg.thickness_m = 0.00025;
  solder_cfg.nx = 20;
  solder_cfg.ny = 20;
  solder_cfg.source_power_w = 60.0;
  solder_cfg.source_absorptivity = 0.75;
  solder_cfg.spot_radius_m = 0.0020;
  solder_cfg.beam_x_m = 0.015;
  solder_cfg.beam_y_m = 0.015;
  solder_cfg.scan_speed_x_m_s = 0.0;
  solder_cfg.melt_temp_k = 490.15;
  ms::CoupledThermomechanical2DSolver solder_sim(pcb_pad, solder_cfg);
  const auto solder_res = solder_sim.step(0.5);
  assert(solder_res.peak_temp_k > 490.15);
  assert(solder_res.melt_pool_active);
  assert(solder_res.pcb_delamination_risk);

  std::printf("[PASS] Coupled 2D Thermomechanics (Laser T_peak=%.0f K [%zu molten, %.0f MPa]; SAC305 Solder T_peak=%.0f K)\n",
              laser_res.peak_temp_k, laser_res.melted_cells, laser_res.peak_thermal_stress_mpa, solder_res.peak_temp_k);

#if MS_HAS_PROGRESSIVE_ENGINE
  auto pe_scene = ms::buildThermomechanicalPEScene(laser_sim);
  assert(pe_scene.scene != nullptr);
  assert(pe_scene.plate_mesh->geometry->position()->count() ==
         static_cast<std::size_t>(laser_cfg.nx * laser_cfg.ny * 6));

  constexpr int kW = 640;
  constexpr int kH = 360;
  if (fs::plat::gl::createContext("ms_thermal_render", kW, kH)) {
    fs::Renderer renderer;
    if (renderer.init()) {
      renderer.setSize(kW, kH);
      renderer.render(*pe_scene.scene, *pe_scene.camera);
#if defined(FS_NATIVE_GL)
      assert(glGetError() == GL_NO_ERROR);
      std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kW * kH * 4), 0);
      glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
      std::size_t hot_px = 0;
      for (std::size_t i = 0; i < rgba.size(); i += 4) {
        if (rgba[i] > 140) ++hot_px;  // Bright crimson/amber/white-hot HAZ pixels
      }
      assert(hot_px > 100);
      const char* out_dir = std::getenv("MS_RENDER_OUT_DIR");
      if (out_dir != nullptr && out_dir[0] != '\0') {
        fs::plat::gl::savePng(std::string(out_dir) + "/pe_laser_thermal_stress.png", kW, kH);
      }
      std::printf("[PASS] Progressive Engine Laser Thermal GLES3 Render on [%s] (%zu hot HAZ px)\n",
                  fs::plat::gl::rendererName().c_str(), hot_px);
#endif
    }
  }
#endif
}

}  // namespace

int main() {
  testOrthotropicTimberAndMoisture();
  testHyperelasticMullinsRubber();
  testCoupledThermomechanicsLaserAndSolder();
  return 0;
}
