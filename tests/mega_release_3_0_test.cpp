// SPDX-License-Identifier: AGPL-3.0-only
// Comprehensive verification test for Material Simulator 3.0 (Tracks 2..10):
//   - Track 2: Automotive Engineering Studio (Diff Bevel, 4-Cyl Engine Block, Conrod, Control Arm)
//   - Track 3: Architecture 2.0 (3D SIMP Topology Optimization + ASCII STL, Pile Liquefaction, Seismic Pancake)
//   - Track 4: Unstructured 3D Tet4 Mesher & Custom CAD Test Bench (Presets, OBJ/STL Import, VTK Export)
//   - Track 5: Inverse Material Parameter Identification (Nelder-Mead Simplex: JC, Ballistic, Ogden)
//   - Track 7: Modal Vibroacoustics (JSON Eigenmodes) & 2.5 MHz Ultrasonic NDT Flaw Detection
//   - Track 8: Working CRT TV 2.0 (P22 RGB Raster, Magnet Distortion, 60 Hz Degauss), BLDC & Meissner
//   - Track 9: Deep Chemistry (CJ Detonation/Thermite), Galvanic Steel-in-Al, TIG Plasma & Lichtenberg Tree
//   - Track 10: Quantum 2.0 (Real-Space SCF Kohn-Sham DFT, ReaxFF Reactive MD, 3D Frank-Read DDD Hall-Petch)

#include <cassert>
#include <cmath>
#include <cstdio>
#include <string>

#include "materials/material_spec.h"
#include "physics/acoustics_modal_ndt_solver.h"
#include "physics/arch_topo_seismic_solver.h"
#include "physics/automotive_studio_solver.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/crt_v2_devices_solver.h"
#include "physics/inverse_calibration_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"

int main() {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* glass = ms::findSeedMaterial("glass_soda_lime");
  assert(steel != nullptr && glass != nullptr);

  // 1. Track 2: Automotive Engineering Studio
  {
    ms::AutomotiveStudioConfig cfg{};
    cfg.preset = ms::AutomotiveStudioPreset::DiffBevelGearbox;
    cfg.torque_or_boost = 520.0;
    cfg.rpm = 4500.0;
    cfg.oil_health = 1.0;
    ms::AutomotiveStudioSolver diff(cfg);
    const auto s1 = diff.step(0.05);
    assert(s1.hertz_contact_mpa > 400.0 && s1.peak_von_mises_mpa > 100.0);
    assert(diff.components().size() >= 5);

    cfg.preset = ms::AutomotiveStudioPreset::EngineBlockCombustion;
    cfg.oil_health = 0.2;
    ms::AutomotiveStudioSolver eng(cfg);
    const auto s2 = eng.step(0.05);
    assert(s2.peak_temp_k > 400.0 && s2.head_bolt_margin > 0.2);

    cfg.preset = ms::AutomotiveStudioPreset::ConrodCrankFatigue;
    ms::AutomotiveStudioSolver conrod(cfg);
    const auto s3 = conrod.step(0.05);
    assert(s3.fatigue_motohours > 10.0);

    cfg.preset = ms::AutomotiveStudioPreset::SuspensionControlArm;
    ms::AutomotiveStudioSolver arm(cfg);
    const auto s4 = arm.step(0.05);
    assert(s4.peak_von_mises_mpa > 50.0);
    std::printf("[TEST 3.0] Automotive Studio OK | Diff Hertz=%.1f MPa | Eng T=%.1f K | Conrod=%.0f hrs\n",
                s1.hertz_contact_mpa, s2.peak_temp_k, s3.fatigue_motohours);
  }

  // 2. Track 3: Architecture 2.0 (3D SIMP Topology + ASCII STL / Pile Liquefaction / Seismic Pancake)
  {
    ms::ArchTopoSeismicConfig cfg{};
    cfg.mode = ms::ArchTopoSeismicMode::TopologyOpt3DSimp;
    cfg.target_vol_frac = 0.42;
    ms::ArchTopoSeismicSolver topo(cfg);
    const auto s_topo = topo.step(0.1);
    assert(s_topo.topo_solid_voxels > 20 && s_topo.topo_solid_voxels < s_topo.topo_total_voxels);
    assert(s_topo.stiffness_to_mass_gain > 1.0);
    const std::string stl = topo.exportTopologyStl();
    assert(stl.find("solid ms_simp_topology_3d") != std::string::npos);
    assert(stl.find("facet normal") != std::string::npos);
    assert(stl.find("endsolid ms_simp_topology_3d") != std::string::npos);

    cfg.mode = ms::ArchTopoSeismicMode::PileSoilLiquefaction;
    cfg.seismic_pga_g = 0.65;
    ms::ArchTopoSeismicSolver pile(cfg);
    const auto s_pile = pile.step(0.1);
    assert(s_pile.pile_capacity_kn > 500.0 && s_pile.liquefaction_fs < 1.2);

    cfg.mode = ms::ArchTopoSeismicMode::SeismicPancakeCollapse;
    cfg.seismic_pga_g = 0.95;
    cfg.quake_record = 1;
    ms::ArchTopoSeismicSolver quake(cfg);
    ms::ArchTopoSeismicSummary s_q{};
    for (int k = 0; k < 60; ++k) s_q = quake.step(0.08);
    assert(s_q.max_drift_pct > 1.0);
    std::printf("[TEST 3.0] Arch 2.0 OK | SIMP solid=%d/%d (STL=%zu B) | Pile=%.0f kN | Quake drift=%.2f%%\n",
                s_topo.topo_solid_voxels, s_topo.topo_total_voxels, stl.size(),
                s_pile.pile_capacity_kn, s_q.max_drift_pct);
  }

  // 3. Track 4: Unstructured 3D Tet4 Mesher & Custom CAD Test Bench
  {
    ms::CadTetBenchConfig cfg{};
    cfg.preset = ms::CadBenchPartPreset::NotchedClevisLug;
    cfg.applied_load_n = 28000.0;
    cfg.torque_nm = 120.0;
    ms::CadTetMesherBench bench(*steel, cfg);
    const auto s = bench.solve();
    assert(s.mesh_valid && s.converged);
    assert(s.tet_count >= 120 && s.min_dihedral_deg > 10.0);
    assert(s.max_von_mises_mpa > 1.0 && s.max_disp_mm > 0.0);
    const std::string vtk = bench.exportTetVtk();
    assert(vtk.find("DATASET UNSTRUCTURED_GRID") != std::string::npos);
    assert(vtk.find("CELL_TYPES") != std::string::npos);

    // Custom OBJ triangle mesh import -> 3D tetrahedralization
    const char* obj_box =
        "v 0 0 0\nv 0.14 0 0\nv 0.14 0.06 0\nv 0 0.06 0\n"
        "v 0 0 0.05\nv 0.14 0 0.05\nv 0.14 0.06 0.05\nv 0 0.06 0.05\n"
        "f 1 2 3 4\nf 5 8 7 6\nf 1 5 6 2\nf 2 6 7 3\nf 3 7 8 4\nf 4 8 5 1\n";
    assert(bench.importStlOrObjAndMesh(obj_box));
    const auto s_obj = bench.solve();
    assert(s_obj.mesh_valid && s_obj.tet_count >= 60);
    std::printf("[TEST 3.0] CAD Tet4 Bench OK | Clevis=%d tets (vm=%.1f MPa) | Custom OBJ=%d tets\n",
                s.tet_count, s.max_von_mises_mpa, s_obj.tet_count);
  }

  // 4. Track 5: Inverse Material Parameter Identification (Nelder-Mead Simplex)
  {
    ms::InverseCalibrationConfig cfg{};
    cfg.task = ms::InverseFitTask::JohnsonCookTensileFit;
    cfg.measurement_noise_pct = 1.5;
    ms::InverseCalibrationSolver jc(cfg);
    const auto r_jc = jc.fit();
    assert(r_jc.converged && r_jc.r_squared > 0.94);

    cfg.task = ms::InverseFitTask::HighSpeedBallisticVideoFit;
    ms::InverseCalibrationSolver bal(cfg);
    const auto r_bal = bal.fit();
    assert(r_bal.converged && r_bal.r_squared > 0.92);

    cfg.task = ms::InverseFitTask::OgdenElastomerFit;
    ms::InverseCalibrationSolver og(cfg);
    const auto r_og = og.fit();
    assert(r_og.converged && r_og.r_squared > 0.92);
    std::printf("[TEST 3.0] Inverse Nelder-Mead OK | JC R2=%.5f | Bal R2=%.5f | Ogden R2=%.5f\n",
                r_jc.r_squared, r_bal.r_squared, r_og.r_squared);
  }

  // 5. Track 7: Modal Vibroacoustics & 2.5 MHz Ultrasonic NDT
  {
    ms::AcousticsNdtConfig cfg{};
    cfg.mode = ms::AcousticsNdtMode::UltrasonicPulseEchoNdt;
    cfg.flaw_depth_mm = 18.0;
    cfg.flaw_size_mm = 7.0;
    ms::AcousticsModalNdtSolver ndt(*steel, cfg);
    const auto s_ndt = ndt.evaluate();
    assert(s_ndt.longitudinal_c_m_s > 5500.0 && s_ndt.longitudinal_c_m_s < 6300.0);
    assert(s_ndt.flaw_detected && std::abs(s_ndt.detected_flaw_depth_mm - 18.0) < 2.5);
    const std::string json = ndt.modalSpectrumJson();
    assert(json.find("\"modes\":[") != std::string::npos);

    ms::AcousticsModalNdtSolver glass_mod(*glass, cfg);
    assert(glass_mod.lastSummary().quality_factor_q > 500.0);
    std::printf("[TEST 3.0] Acoustics/NDT OK | Steel cL=%.0f m/s | Flaw=%.1f mm (SNR=%.1f dB) | f1=%.1f Hz\n",
                s_ndt.longitudinal_c_m_s, s_ndt.detected_flaw_depth_mm, s_ndt.flaw_snr_db, s_ndt.fundamental_hz);
  }

  // 6. Track 8: Working CRT TV 2.0, 3-Phase BLDC Motor & YBCO Meissner Superconductor
  {
    ms::CrtV2DeviceConfig cfg{};
    cfg.mode = ms::CrtV2DeviceMode::CrtTvFullRaster;
    cfg.magnet_moment_am2 = 12.0;
    ms::CrtV2DevicesSolver crt(cfg);
    const auto s_dist = crt.step(0.1);
    assert(s_dist.rgb_misconvergence_mm > 1.5);
    cfg.magnet_moment_am2 = 0.0;
    crt.configure(cfg);
    crt.triggerDegauss();
    ms::CrtV2DeviceSummary s_deg{};
    for (int k = 0; k < 45; ++k) s_deg = crt.step(0.05);
    assert(!s_deg.degaussing_active && s_deg.residual_magnetization < 0.15);

    cfg.mode = ms::CrtV2DeviceMode::BldcMotorElectromag;
    ms::CrtV2DevicesSolver bldc(cfg);
    const auto s_m = bldc.step(0.1);
    assert(s_m.em_torque_nm > 10.0 && s_m.efficiency_pct > 75.0);

    cfg.mode = ms::CrtV2DeviceMode::SuperconductorMeissner;
    cfg.cryo_temp_k = 77.0;
    ms::CrtV2DevicesSolver sc_cold(cfg);
    assert(sc_cold.lastSummary().meissner_active && sc_cold.lastSummary().levitation_gap_mm > 4.0);
    cfg.cryo_temp_k = 105.0;
    ms::CrtV2DevicesSolver sc_warm(cfg);
    assert(!sc_warm.lastSummary().meissner_active && sc_warm.lastSummary().levitation_gap_mm == 0.0);
    std::printf("[TEST 3.0] CRT 2.0/BLDC/YBCO OK | CRT misc=%.2f mm -> Degauss OK | BLDC=%.1f Nm | YBCO gap=%.1f mm\n",
                s_dist.rgb_misconvergence_mm, s_m.em_torque_nm, sc_cold.lastSummary().levitation_gap_mm);
  }

  // 7. Track 9: Deep Chemistry (Detonation/Thermite), Galvanic Steel-in-Al, TIG Plasma & Lichtenberg Tree
  {
    ms::PlasmaChemistryConfig cfg{};
    cfg.mode = ms::PlasmaChemistryMode::DetonationThermochemistry;
    cfg.energetic_preset = 1;  // RDX
    ms::PlasmaChemistrySolver rdx(cfg);
    assert(rdx.lastSummary().cj_velocity_m_s > 8400.0 && rdx.lastSummary().cj_pressure_gpa > 30.0);

    cfg.mode = ms::PlasmaChemistryMode::GalvanicElectrochemistry;
    ms::PlasmaChemistrySolver galv(cfg);
    assert(galv.lastSummary().anode_loss_mm_yr > 0.3 && galv.lastSummary().plating_thick_um > 5.0);

    cfg.mode = ms::PlasmaChemistryMode::PlasmaArcLichtenberg;
    cfg.voltage_kv = 60.0;
    ms::PlasmaChemistrySolver plas(cfg);
    assert(plas.lastSummary().breakdown_triggered && plas.lastSummary().lichtenberg_branches >= 20);
    assert(plas.lastSummary().plasma_core_temp_k > 8000.0);
    std::printf("[TEST 3.0] Plasma/Chem OK | RDX D_CJ=%.0f m/s | Galv Al=%.2f mm/yr | Lichtenberg=%d branches\n",
                rdx.lastSummary().cj_velocity_m_s, galv.lastSummary().anode_loss_mm_yr,
                plas.lastSummary().lichtenberg_branches);
  }

  // 8. Track 10: Quantum 2.0 (Real-Space SCF Kohn-Sham DFT, ReaxFF MD, 3D Frank-Read DDD Hall-Petch)
  {
    ms::QuantumV2Config cfg{};
    cfg.mode = ms::QuantumV2Mode::KohnShamDftScf;
    cfg.atomic_z = 14;
    cfg.compression_ratio = 0.92;
    ms::QuantumDftReaxffDddSolver dft(cfg);
    assert(dft.lastSummary().scf_converged && dft.lastSummary().total_energy_ha < -100.0);
    assert(dft.lastSummary().eos_pressure_gpa > 2.0);

    cfg.mode = ms::QuantumV2Mode::ReaxFfReactiveMd;
    cfg.temperature_k = 1900.0;
    ms::QuantumDftReaxffDddSolver reax(cfg);
    ms::QuantumV2Summary s_rx{};
    for (int k = 0; k < 20; ++k) s_rx = reax.step(0.1);
    assert(s_rx.intact_bonds + s_rx.broken_bonds > 0);

    cfg.mode = ms::QuantumV2Mode::DislocationDynamics3D;
    cfg.applied_shear_mpa = 240.0;
    cfg.grain_size_um = 10.0;
    ms::QuantumDftReaxffDddSolver ddd_fine(cfg);
    ms::QuantumV2Summary s_fine{};
    for (int k = 0; k < 15; ++k) s_fine = ddd_fine.step(0.2);

    cfg.grain_size_um = 100.0;
    ms::QuantumDftReaxffDddSolver ddd_coarse(cfg);
    const auto s_coarse = ddd_coarse.step(0.2);
    assert(s_fine.hall_petch_yield_mpa > s_coarse.hall_petch_yield_mpa + 40.0);
    assert(s_fine.max_bow_nm > 1.0);
    std::printf("[TEST 3.0] Quantum 2.0 OK | KS-DFT E=%.1f Ha | Hall-Petch fine=%.1f > coarse=%.1f MPa\n",
                dft.lastSummary().total_energy_ha, s_fine.hall_petch_yield_mpa, s_coarse.hall_petch_yield_mpa);
  }

  std::printf("ALL Material Simulator 3.0 (Tracks 2..10) C++26 unit tests PASSED.\n");
  return 0;
}
