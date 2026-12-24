// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Material Simulator 6.0 ("Physical Reality & Ecosystem Edition"):
//   - Track 6: 3D Automotive Powertrain Cutaway (Gearbox ISO 6336 Tooth Shear, Torsen Diff, 4-Cyl Oil Starvation)
//   - Track 7: True 3D Subtractive Voxel Billet Milling/Turning + Curled Chips, Sparks & Custom ISO G-Code
//   - Track 8: Custom Multi-Layer Armor Stack Builder & 10,000 fps Cutaway Ballistics (ERA, SiC Dwell, Spall)
//   - Track 9: Virtual ASTM/GOST Materials Testing Rig (Instron Necking, Charpy DBTT, 3-Pt Bend, Vickers HV)
//   - Track 10: Working Interactive 3D CRT TV 5.0 (Neodymium Magnet Purity Shift, 60 Hz Degauss, Vacuum Implosion)
//   - Track 14: 75/75 Experimental & Analytical V&V 4.0 Suite!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/armor_range_3d_builder.h"
#include "physics/cnc_voxel_chip_3d_solver.h"
#include "physics/interactive_crt_v5_solver.h"
#include "physics/powertrain_cutaway_3d_solver.h"
#include "physics/virtual_material_lab_solver.h"
#include "physics/vv_benchmark_suite.h"

int main() {
  // 1. Track 6: 3D Automotive Powertrain Cutaway Studio (Gearbox, Center Diff, 4-Cyl Oil Starvation)
  {
    ms::PowertrainCutawayConfig cfg{};
    cfg.mode = ms::PowertrainCutawayMode::GearboxSpurHelical;
    cfg.torque_nm = 1450.0;
    cfg.rpm = 5200.0;
    cfg.oil_health_01 = 0.14;
    ms::PowertrainCutaway3DSolver sol(cfg);
    sol.triggerClutchDumpShock();
    ms::PowertrainCutawaySummary s{};
    for (int k = 0; k < 40; ++k) s = sol.step(0.03);
    assert(s.lewis_root_mpa > 680.0);
    assert(s.hertz_contact_mpa > 1200.0);
    assert(s.sheared_teeth >= 1);
    assert(!sol.parts().empty());
    assert(sol.statusJson().find("lewis_root_mpa") != std::string::npos);

    cfg.mode = ms::PowertrainCutawayMode::EngineCranktrain4Cyl;
    cfg.rpm = 7500.0;
    cfg.oil_health_01 = 0.10;
    sol.configure(cfg);
    for (int k = 0; k < 50; ++k) s = sol.step(0.04);
    assert(s.peak_temp_c > 250.0);
    std::printf("[6.0 POWERTRAIN] OK | root=%.0f MPa hertz=%.0f MPa sheared=%d T=%.0f C\n",
                s.lewis_root_mpa, s.hertz_contact_mpa, s.sheared_teeth, s.peak_temp_c);
  }

  // 2. Track 7: 3D Subtractive Voxel Billet Milling & Turning + Chips, Titanium Sparks & Custom G-Code
  {
    ms::CncVoxelChipConfig cfg{};
    cfg.material_idx = 1;  // Ti-6Al-4V sparks
    cfg.spindle_rpm = 6200.0;
    cfg.depth_ap_mm = 3.2;
    cfg.feed_mm_min = 760.0;
    ms::CncVoxelChip3DSolver sol(cfg);
    sol.loadCustomGCode("G01 X-90 Y-30 Z-18\nG01 X90 Y-30 Z-18\nG01 X90 Y30 Z-24\nG01 X-90 Y30 Z-24\n");
    ms::CncVoxelChipSummary s{};
    for (int k = 0; k < 45; ++k) s = sol.step(0.04);
    assert(s.removed_vol_cm3 > 0.5);
    assert(s.cutting_force_n > 100.0);
    assert(s.spark_count > 0 || s.active_chips > 0);
    assert(sol.voxels().size() == 140u);
    assert(sol.statusJson().find("removed_vol_cm3") != std::string::npos);
    std::printf("[6.0 CNC VOXEL] OK | removed=%.2f cm3 Fc=%.0f N Ra=%.2f um chips=%d sparks=%d\n",
                s.removed_vol_cm3, s.cutting_force_n, s.roughness_ra_um, s.active_chips, s.spark_count);
  }

  // 3. Track 8: Custom Multi-Layer Armor Stack Builder & 10,000 fps Cutaway Ballistics Range
  {
    ms::ArmorRangeConfig cfg{};
    cfg.preset_id = 2;  // ERA + AirGap + HHA + SiC + RHA
    cfg.projectile = ms::ArmorProjectileType::Tank120DuApfsds;
    cfg.obliquity_deg = 30.0;
    ms::ArmorRange3DBuilder sol(cfg);
    ms::ArmorRangeSummary s{};
    for (int k = 0; k < 55; ++k) s = sol.step(18.0);
    assert(s.total_rha_equiv_mm > 350.0);
    assert(s.dwell_time_us > 1.0);
    assert(s.peak_pressure_gpa > 10.0);
    assert(s.spall_count > 0);
    assert(sol.statusJson().find("rha_equiv_mm") != std::string::npos);

    // Custom 3-layer stack perforation check
    sol.setCustomStack({
        {ms::ArmorLayerMaterial::BallisticGlass, 18.0},
        {ms::ArmorLayerMaterial::AirGap, 15.0},
        {ms::ArmorLayerMaterial::RhaSteel, 30.0},
    });
    for (int k = 0; k < 40; ++k) s = sol.step(18.0);
    assert(s.perforated);
    assert(s.residual_vel_m_s > 200.0);
    std::printf("[6.0 ARMOR RANGE] OK | RHAeq=%.0f mm pen=%.0f mm Pmax=%.1f GPa spall=%d (%s)\n",
                s.total_rha_equiv_mm, s.penetrated_mm, s.peak_pressure_gpa, s.spall_count, s.status.c_str());
  }

  // 4. Track 9: Virtual ASTM/GOST Materials Testing Rig (Instron, Charpy DBTT, 3-Pt Bend, Vickers)
  {
    // Instron Tensile -> Considere necking & split
    ms::VirtualTestConfig cfg{};
    cfg.test_type = ms::VirtualTestType::InstronTensile;
    cfg.material_name = "Steel S355";
    ms::VirtualMaterialLabSolver sol(cfg);
    ms::VirtualTestSummary s{};
    for (int k = 0; k < 40; ++k) s = sol.step(0.09);
    assert(s.fractured);
    assert(s.necking_ratio < 0.70);
    assert(sol.exportCalibratedMaterialJson().find("ms-calibrated-material-6.0") != std::string::npos);

    // Charpy DBTT cryogenic vs warm shelf
    cfg.test_type = ms::VirtualTestType::CharpyImpact;
    cfg.test_temp_c = -100.0;
    sol.configure(cfg);
    ms::VirtualTestSummary cold{};
    for (int k = 0; k < 20; ++k) cold = sol.step(0.15);
    cfg.test_temp_c = 120.0;
    sol.configure(cfg);
    ms::VirtualTestSummary warm{};
    for (int k = 0; k < 20; ++k) warm = sol.step(0.15);
    assert(warm.absorbed_energy_j > cold.absorbed_energy_j * 4.0);

    // 3-Point Bending + Vickers Diamond Indenter (room temperature ASTM C293 / E92)
    cfg.test_temp_c = 20.0;
    cfg.test_type = ms::VirtualTestType::ThreePointBend;
    cfg.material_name = "SiC Ceramic";
    sol.configure(cfg);
    ms::VirtualTestSummary bend{};
    for (int k = 0; k < 20; ++k) bend = sol.step(0.15);
    assert(bend.fractured);

    cfg.test_type = ms::VirtualTestType::VickersIndenter;
    cfg.material_name = "AISI 4340";
    cfg.load_param = 30.0;
    sol.configure(cfg);
    ms::VirtualTestSummary vick{};
    for (int k = 0; k < 22; ++k) vick = sol.step(0.15);
    assert(vick.vickers_hv > 300.0 && vick.vickers_diag_um > 200.0);
    std::printf("[6.0 VIRTUAL LAB] OK | Charpy cold=%.1fJ warm=%.1fJ Vickers=%.0f HV (d=%.0f um)\n",
                cold.absorbed_energy_j, warm.absorbed_energy_j, vick.vickers_hv, vick.vickers_diag_um);
  }

  // 5. Track 10: Working Interactive 3D CRT TV 5.0 (Magnet Purity Shift, 60 Hz Degauss, Vacuum Implosion)
  {
    ms::CrtV5Config cfg{};
    cfg.pattern = ms::CrtTestPattern::SmpteColorBars;
    cfg.anode_kv = 25.0;
    ms::InteractiveCrtV5Solver sol(cfg);
    const auto clean = sol.step(0.02);
    assert(clean.color_purity_error_pct < 2.0);

    sol.setMagnet(0.05, 0.02, 280.0);
    const auto mag = sol.step(0.02);
    assert(mag.color_purity_error_pct > 25.0);

    // Move magnet away and degauss -> residual magnetization drops cleanly
    sol.setMagnet(0.0, 0.0, 0.0);
    sol.triggerDegauss();
    ms::CrtV5Summary deg{};
    for (int k = 0; k < 35; ++k) deg = sol.step(0.06);
    assert(deg.residual_magnetization_mt < mag.residual_magnetization_mt * 0.25);

    sol.triggerVacuumImplosion();
    ms::CrtV5Summary imp{};
    for (int k = 0; k < 12; ++k) imp = sol.step(0.03);
    assert(imp.imploded && imp.shard_count == 48 && imp.vacuum_pa > 100000.0);
    std::printf("[6.0 CRT 5.0] OK | purity=%.1f%%->%.1f%% shards=%d status=%s\n",
                mag.color_purity_error_pct, deg.color_purity_error_pct, imp.shard_count, imp.status.c_str());
  }

  // 6. Track 14: 75/75 Published V&V 4.0 Suite!
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[V&V 4.0] %d/%d PASSED | mean_err=%.2f%% max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    assert(vv.total_benchmarks >= 75);
    assert(vv.all_passed);
  }

  std::printf("ALL Material Simulator 6.0 (Powertrain + CNC Voxel + Armor Range + Virtual ASTM Lab + CRT 5.0 + 75/75 V&V 4.0) tests PASSED.\n");
  return 0;
}
