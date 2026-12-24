// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 5.0 Comprehensive Native C++26 Unit Test Suite:
// Verifies all 12 new 5.0 solvers, STEP/STL/OBJ mesher + ParaView VTU & glTF 2.0 export,
// Exact .msjob/.msreplay convergence, Ab-Initio DFT MaterialSpec export, and 50/50 V&V 3.0!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/adaptive_fem_v2_solver.h"
#include "physics/ballistics_composite_v4_solver.h"
#include "physics/building_collapse_soil_solver.h"
#include "physics/cad_step_tet_mesher.h"
#include "physics/cnc_5axis_gcode_solver.h"
#include "physics/exact_job_replay_engine.h"
#include "physics/phase_field_3d_xfem_solver.h"
#include "physics/press_multilayer_v3_solver.h"
#include "physics/quantum_dft_phonon_bio_solver.h"
#include "physics/road_pavement_v3_solver.h"
#include "physics/thermochem_cea_solver.h"
#include "physics/vv_benchmark_suite.h"
#include "physics/working_devices_v4_solver.h"

int main() {
  // 1. Adaptive 3D Nonlinear FEM 2.0 (Zienkiewicz-Zhu h-Refinement + Hertz Contact + J2 + Creep)
  {
    ms::AdaptiveFemV2Config cfg{};
    cfg.preset = ms::AdaptiveFemV2Preset::GearToothContact;
    cfg.load_kn = 65.0;
    cfg.target_error_pct = 1.5;
    cfg.temp_c = 450.0;
    ms::AdaptiveFemV2Solver fem(cfg);
    const auto s = fem.lastSummary();
    assert(s.adapt_iterations >= 2);
    assert(s.total_elements > 36 && s.refined_elements > 0);
    assert(s.peak_contact_mpa > 1000.0);
    assert(s.error_history_pct.size() >= 2 && s.error_history_pct.back() < s.error_history_pct.front());
    assert(fem.convergenceJson().find("\"zz_err\"") != std::string::npos);
  }

  // 2. True 3D Staggered Miehe Phase-Field Fracture PDE (Branching + Armor Spall + Glass Dicing)
  {
    ms::PhaseField3DConfig cfg{};
    cfg.mode = ms::PhaseField3DMode::DynamicBranchingPlate;
    cfg.load_mpa = 28.0;
    cfg.gc_j_m2 = 12.0;
    ms::PhaseField3DXfemSolver pf(cfg);
    ms::PhaseField3DSummary s{};
    for (int k = 0; k < 8; ++k) s = pf.step(8.0);
    assert(s.cracked_voxels >= 12);
    assert(s.crack_surface_cm2 > 0.5 && s.fracture_energy_j > 0.0);
    assert(s.max_damage > 0.85);
  }

  // 3. Dual-Speed Exact Offline Convergence & .msjob.json / .msreplay Engine
  {
    ms::ExactJobConfig jcfg{"adaptive_fem_v2", "steel_4340_drivetrain", 65.0, 0.5, 6, 24};
    const auto res = ms::ExactJobReplayEngine::runExactJob(jcfg);
    assert(res.target_met && res.achieved_error_pct <= 0.5);
    assert(res.replay_frames.size() == 24);
    const auto job_json = ms::ExactJobReplayEngine::exportMsJobJson(jcfg, res);
    const auto rep_json = ms::ExactJobReplayEngine::exportMsReplayJson(res);
    assert(job_json.find("msjob.v1") != std::string::npos);
    assert(rep_json.find("msreplay.v1") != std::string::npos);
    const auto parsed = ms::ExactJobReplayEngine::parseMsJobJson(job_json);
    assert(std::abs(parsed.load_param - 65.0) < 0.1);
  }

  // 4. CAD STEP-AP214 / STL / OBJ Importer + Conforming Tet Mesher + VTU & glTF 2.0 Export
  {
    ms::CadStepTetMesher cad;
    const auto s0 = cad.loadBuiltinPart("differential_carrier", 35.0, 4);
    assert(s0.is_watertight && s0.tet_elements >= 100 && s0.min_tet_quality >= 0.70);
    const std::string step_sample =
        "ISO-10303-21;\n"
        "#10=CARTESIAN_POINT('',(0.0,0.0,0.0));\n"
        "#11=CARTESIAN_POINT('',(240.0,0.0,0.0));\n"
        "#12=CARTESIAN_POINT('',(240.0,120.0,80.0));\n"
        "#13=CARTESIAN_POINT('',(0.0,120.0,80.0));\n";
    const auto s1 = cad.importCadText(step_sample, "step", 42.0);
    assert(s1.format_detected == "STEP-AP214" && s1.tet_elements >= 100);
    assert(cad.exportParaViewVtuXml().find("UnstructuredGrid") != std::string::npos);
    assert(cad.exportDeformedGltf2Json().find("\"version\":\"2.0\"") != std::string::npos);
  }

  // 5. 5-Axis ISO G-Code CNC Milling + Chatter Stability Lobe + Taylor Wear
  {
    ms::Cnc5AxisConfig cfg{};
    cfg.material_idx = 0;  // AISI 4340
    cfg.spindle_rpm = 4800.0;
    cfg.depth_ap_mm = 3.2;
    ms::Cnc5AxisGCodeSolver cnc(cfg);
    ms::Cnc5AxisSummary s{};
    for (int k = 0; k < 8; ++k) s = cnc.step(0.12);
    assert(s.parsed_moves >= 6);
    assert(s.cutting_force_n > 150.0 && s.shear_zone_temp_k > 600.0);
    assert(s.chatter_limit_ap_mm > 0.5 && s.material_removed_pct > 0.5);
  }

  // 6. 2000t Multilayer Press 3.0 (Steel+Glass+Rubber+Wood Stack + Acoustic Emission Bursts)
  {
    ms::PressV3Config cfg{};
    cfg.tonnage_limit_t = 2000.0;
    cfg.assembly_preset = 0;
    ms::PressMultilayerV3Solver press(cfg);
    ms::PressV3Summary s{};
    for (int k = 0; k < 14; ++k) s = press.step(0.05);
    assert(s.shattered_layers >= 2 && s.acoustic_bursts >= 4 && s.peak_ae_db > 85.0);
    assert(press.acousticLogJson().find("\"bursts\"") != std::string::npos);
  }

  // 7. Working Physical Devices 4.0 (ICE Cylinder+Reynolds Oil / EM Railgun / CRT 4.0 / Mini-Tokamak)
  {
    ms::WorkingDeviceV4Config ice_c{};
    ice_c.mode = ms::WorkingDeviceV4Mode::IceCylinderCranktrain;
    ice_c.drive_param = 4800.0; ice_c.load_param = 1.2;
    ms::WorkingDevicesV4Solver ice(ice_c);
    assert(ice.lastSummary().cyl_pressure_bar > 35.0 && ice.lastSummary().oil_film_hmin_um > 0.5);

    ms::WorkingDeviceV4Config em_c{};
    em_c.mode = ms::WorkingDeviceV4Mode::EmMotorRailgun;
    em_c.drive_param = 4000.0;
    ms::WorkingDevicesV4Solver em(em_c);
    assert(em.lastSummary().lorentz_force_kn > 80.0 && em.lastSummary().muzzle_vel_m_s > 900.0);

    ms::WorkingDeviceV4Config tok_c{};
    tok_c.mode = ms::WorkingDeviceV4Mode::TokamakTungstenDivertor;
    tok_c.drive_param = 5000.0; tok_c.load_param = 1.8;
    ms::WorkingDevicesV4Solver tok(tok_c);
    assert(tok.lastSummary().plasma_beta_pct > 0.5 && tok.lastSummary().tungsten_temp_k > 1500.0);
  }

  // 8. Progressive Building Collapse + Cam-Clay Soil Liquefaction + Road Pavement 3.0 Frost Heave
  {
    ms::BuildingCollapseConfig bcfg{};
    bcfg.preset = ms::BuildingCollapsePreset::SkyscraperPancake;
    bcfg.seismic_pga_g = 0.55;
    bcfg.overload_factor = 1.5;
    ms::BuildingCollapseSoilSolver bld(bcfg);
    ms::BuildingCollapseSummary bs{};
    for (int k = 0; k < 14; ++k) bs = bld.step(0.05);
    assert(bs.failed_members >= 4 && bs.pile_settlement_mm > 10.0 && bs.progressive_collapse);

    ms::RoadPavementV3Config rcfg{};
    rcfg.surface_temp_c = -15.0;
    rcfg.subgrade_moisture = 0.80;
    rcfg.geogrid_reinforced = false;
    ms::RoadPavementV3Solver rd(rcfg);
    assert(rd.lastSummary().frost_heave_mm > 15.0);
  }

  // 9. Composite Ballistics 4.0 (Tandem HEAT ERA Bypass + NIJ Level IV Body Armor BFS)
  {
    ms::BallisticsV4Config tcfg{};
    tcfg.ammo = ms::AmmoClassV4::TandemHeatAtgm;
    tcfg.armor_pack_preset = 0;
    ms::BallisticsCompositeV4Solver tand(tcfg);
    assert(tand.lastSummary().era_stripped_by_precursor && tand.lastSummary().ceramic_dwell_us > 10.0);

    ms::BallisticsV4Config ncfg{};
    ncfg.ammo = ms::AmmoClassV4::NijRifleBodyArmor;
    ncfg.armor_pack_preset = 1;
    ncfg.impact_vel_m_s = 878.0;
    ncfg.obliquity_deg = 0.0;
    ms::BallisticsCompositeV4Solver vest(ncfg);
    assert(!vest.lastSummary().perforated && vest.lastSummary().backface_bfs_mm < 44.0);
  }

  // 10. Reactive Thermochemistry (NASA CEA H2/O2 Flame + Wagner Oxidation + 3x3 Li-Ion Pack Runaway)
  {
    ms::ThermoChemCeaConfig ccfg{};
    ccfg.mode = ms::ThermoChemCeaMode::CombustionDdtCea;
    ccfg.equiv_or_temp = 1.0; ccfg.fuel_or_cell = 0.0;
    ms::ThermoChemCeaSolver cea(ccfg);
    assert(cea.lastSummary().adiabatic_flame_k > 3400.0 && cea.lastSummary().ddt_triggered);

    ms::ThermoChemCeaConfig bcfg{};
    bcfg.mode = ms::ThermoChemCeaMode::LiIonPackPropagation;
    bcfg.equiv_or_temp = 1.6;
    ms::ThermoChemCeaSolver pack(bcfg);
    ms::ThermoChemCeaSummary ps{};
    for (int k = 0; k < 20; ++k) ps = pack.step(0.08);
    assert(ps.cells_in_runaway >= 2 && ps.pack_peak_temp_k > 800.0);
  }

  // 11. Quantum 4.0 Phonon/DFT -> MaterialSpec Export + HGO Aorta + Non-Newtonian Rheology
  {
    ms::QuantumBioV4Config qcfg{};
    qcfg.mode = ms::QuantumBioV4Mode::PlaneWaveDftPhonon;
    qcfg.crystal_or_fluid = 0;  // alpha-Fe
    ms::QuantumDftPhononBioSolver qb(qcfg);
    const auto spec = qb.exportAbInitioMaterialSpec();
    assert(!spec.id.empty() && spec.youngs_modulus_pa > 190.0e9);

    qcfg.mode = ms::QuantumBioV4Mode::HgoBioSoftTissue;
    qcfg.temp_or_stretch = 1.25;
    qb.configure(qcfg);
    assert(qb.lastSummary().hgo_stress_kpa > 100.0 && qb.lastSummary().fiber_anisotropy_ratio > 2.0);
  }

  // 12. Experimental V&V 3.0 Proof Suite (ALL 50/50 Published Benchmarks PASSED!)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[V&V 3.0] %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    for (const auto& r : vv.results) {
      if (!r.passed) {
        std::printf("  [FAIL] %s: sim=%.4f vs ref=%.4f %s (err=%.2f%% > tol=%.2f%%)\n",
                    r.id.c_str(), r.simulated_value, r.reference_value, r.unit.c_str(), r.rel_error_pct, r.tolerance_pct);
      }
    }
    assert(vv.total_benchmarks == 50);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 5.0);
  }

  std::printf("ALL Material Simulator 5.0 (12 New Solvers + STEP/VTU/glTF + 50/50 V&V 3.0) tests PASSED.\n");
  return 0;
}
