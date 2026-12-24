// SPDX-License-Identifier: AGPL-3.0-only
// Comprehensive verification suite covering Mega-Wave #2..#10:
//   - Tet10 Contact FEM + Augmented-Lagrangian Friction
//   - Ballistics 2.0 (HEAT Shaped-Charge Jet & Gurney/Mott HE-FRAG)
//   - Multiaxial Fatigue (Fatemi-Socie), Paris-Erdogan Crack, Creep & Corrosion
//   - Thin Shells, 6-Strand Cosserat Wire Ropes & 8-Ply CFRP Hashin Laminate
//   - Relativistic Boris Cyclotron/Magnetron, 4-Stage Li-ion Thermal Runaway & PCB BGA Fatigue
//   - Industrial Manufacturing 2.0 (SLM Keyhole, Sheet Deep-Draw FLD, 5-Axis Tool Wear)
//   - Quantum Slater-Koster Tight-Binding Elastic Tensor & CALPHAD Quench/Temper Bridge
//   - Built-In 8-Benchmark Experimental V&V Proof Suite & ParaView .pvd / Tet10 / HE-FRAG Export

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "io/vtk_exporter.h"
#include "materials/material_spec.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/vv_benchmark_suite.h"

int main() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  assert(steel != nullptr);

  // 1. Unstructured 3D Tet10 Quadratic Tetrahedral Contact FEM + Coulomb Friction
  {
    ms::Tet10ContactConfig cfg{};
    cfg.preset = ms::Tet10ContactPreset::GearMeshContact;
    cfg.applied_load_n = 14000.0;
    cfg.friction_mu = 0.14;
    ms::Tet10ContactFemSolver tet(*steel, cfg);
    const auto s = tet.solve();
    std::printf("[TEST] Tet10 GearMesh   : nodes=%d tets=%d contacts=%d peak_p=%.1f MPa hertz=%.1f MPa vm=%.1f MPa\n",
                s.node_count, s.tet10_count, s.active_contacts, s.peak_hertz_pressure_mpa,
                s.analytical_hertz_mpa, s.max_von_mises_mpa);
    assert(s.converged);
    assert(s.tet10_count >= 24);
    assert(s.active_contacts >= 2);
    assert(s.peak_hertz_pressure_mpa > 1.0);
    assert(s.analytical_hertz_mpa > 600.0);

    // Verify VTK_QUADRATIC_TETRA (cell type 24) export
    const std::string vtk = ms::VtkExporter::exportTet10Contact3D(tet);
    assert(vtk.find("vtk DataFile Version 4.2") != std::string::npos);
    assert(vtk.find("\n24\n") != std::string::npos);

    // Shrink-fit shaft/hub torque capacity check
    ms::Tet10ContactConfig scfg{};
    scfg.preset = ms::Tet10ContactPreset::ShrinkFitShaftHub;
    scfg.interference_um = 55.0;
    ms::Tet10ContactFemSolver shrink(*steel, scfg);
    const auto ss = shrink.solve();
    assert(ss.converged && ss.slip_torque_capacity_nm > 1.0);
  }

  // 2. Ballistics & Armor Lab 2.0 (HEAT Jet vs ERA + 180-Fragment HE-FRAG)
  {
    ms::BallisticsV2Config heat_no_era{};
    heat_no_era.mode = ms::OrdnanceModeV2::HeatShapedCharge;
    heat_no_era.caliber_mm = 125.0;
    heat_no_era.enable_era_blocks = false;
    ms::BallisticsV2HeatHeFragSolver s_raw(heat_no_era);
    const auto r_raw = s_raw.step(10.0);

    ms::BallisticsV2Config heat_era = heat_no_era;
    heat_era.enable_era_blocks = true;
    ms::BallisticsV2HeatHeFragSolver s_era(heat_era);
    const auto r_era = s_era.step(10.0);
    std::printf("[TEST] HEAT 125mm Jet   : V_jet=%.0f m/s | raw_pen=%.1f mm | ERA_pen=%.1f mm (red=%.1f%%)\n",
                r_raw.jet_tip_vel_m_s, r_raw.rha_penetration_mm, r_era.rha_penetration_mm, r_era.era_reduction_pct);
    assert(r_raw.jet_tip_vel_m_s > 6500.0 && r_raw.jet_tip_vel_m_s < 10500.0);
    assert(r_era.rha_penetration_mm < r_raw.rha_penetration_mm);
    assert(r_era.era_reduction_pct > 15.0);

    ms::BallisticsV2Config frag_cfg{};
    frag_cfg.mode = ms::OrdnanceModeV2::HeFragWarhead;
    ms::BallisticsV2HeatHeFragSolver s_frag(frag_cfg);
    ms::BallisticsV2Summary rf{};
    for (int i = 0; i < 15; ++i) rf = s_frag.step(10.0);
    std::printf("[TEST] HE-FRAG 3D       : gurney=%.0f m/s mott=%.2f g frags=%d hit=%d perf=%d\n",
                rf.gurney_vel_m_s, rf.mott_mean_mass_g, rf.fragment_count, rf.fragments_hit, rf.fragments_perforated);
    assert(rf.fragment_count == 180);
    assert(rf.gurney_vel_m_s > 1000.0);
    const std::string fvtk = ms::VtkExporter::exportHeFrag3D(s_frag);
    assert(fvtk.find("DATASET POLYDATA") != std::string::npos);
  }

  // 3. Multiaxial Fatigue, Paris-Erdogan Crack Growth, Creep & Pitting Corrosion
  {
    ms::FatigueCreepConfig fcfg{};
    fcfg.preset = ms::FatigueCreepPreset::BridgeWeldCorrosion;
    fcfg.cyclic_stress_mpa = 240.0;
    fcfg.corrosion_years = 20.0;
    fcfg.salinity_scale = 2.0;
    ms::FatigueCreepCorrosionSolver fat(*steel, fcfg);
    const auto fs = fat.evaluate();
    std::printf("[TEST] Fatigue/Corrosion: N_tot=%.2e a_c=%.2f mm corr_loss=%.2f mm deg_SF=%.2f\n",
                fs.total_life_cycles, fs.critical_crack_mm, fs.corrosion_loss_mm, fs.degraded_sf);
    assert(fs.total_life_cycles > 100.0);
    assert(fs.critical_crack_mm > fcfg.initial_crack_mm);
    assert(fs.corrosion_loss_mm > 0.2);

    ms::FatigueCreepConfig ccfg{};
    ccfg.preset = ms::FatigueCreepPreset::TurbineBladeCreep;
    ccfg.temperature_k = 1050.0;
    ccfg.cyclic_stress_mpa = 220.0;
    ms::FatigueCreepCorrosionSolver creep(*steel, ccfg);
    const auto cs = creep.evaluate();
    assert(cs.creep_strain_rate_1_s > 0.0 && std::isfinite(cs.larson_miller_hours));
  }

  // 4. Thin Shells (Crease/Tear/Char), 6-Strand Cosserat Wire Rope & 8-Ply CFRP Laminate
  {
    ms::ShellRopeCompositeConfig scfg{};
    scfg.mode = ms::ShellRopeCompositeMode::PaperFoilCrumpleTear;
    scfg.load_n = 1800.0;
    scfg.twist_or_heat = 620.0;
    ms::ShellsRopesCompositesSolver sh(scfg);
    ms::ShellRopeCompositeSummary ss{};
    for (int i = 0; i < 20; ++i) ss = sh.step(0.03);
    assert(ss.mean_char_pct > 5.0);

    scfg.mode = ms::ShellRopeCompositeMode::CosseratWireRopeSnap;
    scfg.load_n = 140000.0;
    sh.configure(scfg);
    for (int i = 0; i < 20; ++i) ss = sh.step(0.02);
    assert(ss.rope_peak_tension_kn > 5.0);

    scfg.mode = ms::ShellRopeCompositeMode::CfrpHashinDelamination;
    scfg.load_n = 35000.0;
    sh.configure(scfg);
    ss = sh.step(0.01);
    std::printf("[TEST] CFRP 8-Ply CLT   : Hashin_f=%.2f Hashin_m=%.2f TsaiWu=%.2f Delam=%.2f failed_plies=%d\n",
                ss.max_hashin_fiber, ss.max_hashin_matrix, ss.max_tsai_wu, ss.max_delamination, ss.failed_plies);
    assert(sh.plies().size() == 8);
    assert(ss.max_hashin_fiber > 0.05 && ss.max_tsai_wu > 0.05);
  }

  // 5. Physical Devices & Electronics (Cyclotron, Magnetron, Li-ion Runaway, PCB BGA)
  {
    ms::EmDeviceConfig ecfg{};
    ecfg.mode = ms::EmDeviceMode::RelativisticCyclotron;
    ms::EmDevicesBatteryBgaSolver cyc(ecfg);
    const auto cs = cyc.step(0.01);
    assert(cs.peak_gamma > 1.0 && cs.final_energy_mev > 0.05);

    ecfg.mode = ms::EmDeviceMode::MagnetronCavity;
    ecfg.field_b_tesla = 0.25;
    ms::EmDevicesBatteryBgaSolver mag(ecfg);
    const auto ms_sum = mag.step(0.01);
    assert(ms_sum.hull_cutoff_b_tesla > 0.01);

    ecfg.mode = ms::EmDeviceMode::LiIonThermalRunaway;
    ecfg.ambient_or_abuse_k = 445.0;
    ecfg.short_resistance_ohm = 0.03;
    ms::EmDevicesBatteryBgaSolver bat(ecfg);
    ms::EmDeviceSummary bs{};
    for (int i = 0; i < 25; ++i) bs = bat.step(1.2);
    std::printf("[TEST] Li-Ion Runaway   : T_core=%.1f K P_gas=%.2f MPa vented=%d runaway=%d\n",
                bs.battery_core_temp_k, bs.battery_gas_pressure_mpa, bs.battery_vented ? 1 : 0, bs.battery_runaway ? 1 : 0);
    assert(bs.battery_core_temp_k > 470.0 && bs.battery_runaway);

    ecfg.mode = ms::EmDeviceMode::PcbBgaSolderFatigue;
    ecfg.bga_delta_t_k = 165.0;
    ecfg.bga_cycles_applied = 3000;
    ms::EmDevicesBatteryBgaSolver bga(ecfg);
    const auto bgs = bga.lastSummary();
    assert(bga.bgaBalls().size() == 25);
    assert(bgs.bga_max_dnp_mm > 3.0 && bgs.bga_min_life_cycles > 50.0);
  }

  // 6. Industrial Manufacturing 2.0 (SLM Keyhole, Sheet Deep-Draw FLD, 5-Axis Tool Wear)
  {
    ms::ManufacturingV2Config mcfg{};
    mcfg.mode = ms::ManufacturingV2Mode::SlmLaserKeyhole;
    mcfg.laser_power_w = 340.0;
    mcfg.scan_speed_mm_s = 800.0;
    ms::ManufacturingSlmFormingSolver slm(*steel, mcfg);
    const auto ss = slm.step(0.05);
    std::printf("[TEST] SLM Laser Keyhole: T=%.0f K kh=%.1f um dH/hs=%.2f warp=%.2f mm\n",
                ss.peak_melt_temp_k, ss.keyhole_depth_um, ss.normalized_enthalpy, ss.cantilever_warpage_mm);
    assert(ss.peak_melt_temp_k > 1500.0 && ss.keyhole_depth_um > 20.0 && ss.cantilever_warpage_mm > 0.02);

    mcfg.mode = ms::ManufacturingV2Mode::SheetDeepDrawFld;
    mcfg.punch_stroke_mm = 42.0;
    slm.configure(*steel, mcfg);
    const auto fs = slm.lastSummary();
    assert(fs.max_fld_ratio > 0.5 && fs.springback_deg > 0.5);

    mcfg.mode = ms::ManufacturingV2Mode::FiveAxisToolWearChip;
    slm.configure(*steel, mcfg);
    const auto ws = slm.lastSummary();
    assert(ws.taylor_life_min > 1.0 && ws.flank_wear_vb_mm > 0.04 && ws.surface_ra_um > 0.1);
  }

  // 7. Quantum Slater-Koster Elastic Tensor & CALPHAD Steel Quench -> Calibrated MaterialSpec
  {
    ms::QuantumCalphadConfig qcfg{};
    qcfg.mode = ms::QuantumCalphadMode::SlaterKosterCrystal;
    qcfg.crystal = ms::CrystalSystemSpec::BccIron;
    qcfg.applied_strain = 0.0;
    ms::QuantumDftbCalphadSolver qtb(qcfg);
    const auto qs = qtb.lastSummary();
    assert(qs.born_stable && qs.youngs_e_vrh_gpa > 195.0 && qs.youngs_e_vrh_gpa < 230.0);
    assert(qtb.buildCalibratedMaterialSpec().validateInvariants());

    qcfg.mode = ms::QuantumCalphadMode::CalphadSteelQuench;
    qcfg.carbon_wt_pct = 0.40;
    qcfg.alloy_cr_mn_pct = 2.20;
    qcfg.quench_h_w_m2k = 4200.0;
    qcfg.temper_temp_k = 300.0;
    qtb.configure(qcfg);
    const auto qh = qtb.lastSummary();
    std::printf("[TEST] CALPHAD Quench   : Ms=%.1f C surf_M=%.1f%% surf_HRC=%.1f yield=%.0f MPa\n",
                qh.ms_temp_c, qh.surface_martensite_pct, qh.surface_hrc, qh.exported_yield_mpa);
    assert(qh.surface_martensite_pct > 85.0 && qh.surface_hrc > 52.0 && qh.surface_hrc < 63.0);
    assert(qtb.buildCalibratedMaterialSpec().validateInvariants());
  }

  // 8. Built-In 8-Benchmark Experimental V&V Suite & ParaView .pvd Export
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[TEST] Experimental V&V : %d/%d PASSED | mean_err=%.2f%% max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    for (const auto& r : vv.results) {
      std::printf("  - %s %-50s sim=%.3f ref=%.3f %s (err=%.2f%% <= %.1f%%) %s\n",
                  r.id.c_str(), r.title.c_str(), r.simulated_value, r.reference_value,
                  r.unit.c_str(), r.rel_error_pct, r.tolerance_pct, r.passed ? "PASS" : "FAIL");
    }
    assert(vv.total_benchmarks >= 25);
    assert(vv.all_passed);
    const std::string md = ms::formatVvReportMarkdown(vv);
    const std::string js = ms::formatVvReportJson(vv);
    const std::string csv = ms::formatVvReportCsv(vv);
    assert(md.find("ALL PASSED") != std::string::npos);
    assert(js.find("\"all_passed\":true") != std::string::npos);
    assert(csv.find("VV-08") != std::string::npos);

    const std::string pvd = ms::VtkExporter::exportPvdManifest({{0.0, "frame_0000.vtk"}, {0.016, "frame_0001.vtk"}});
    assert(pvd.find("type=\"Collection\"") != std::string::npos);
    assert(pvd.find("frame_0001.vtk") != std::string::npos);
  }

  std::printf("ALL Mega-Wave #2..#10 (Tet10, HEAT/HE-FRAG, Fatigue, Shells/CFRP, Devices/LiIon/BGA, SLM/FLD, Quantum/CALPHAD, V&V, PVD) tests PASSED.\n");
  return 0;
}
