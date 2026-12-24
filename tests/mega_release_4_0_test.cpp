// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 4.0 Comprehensive Native C++26 Physics, V&V 2.0 (25 Benchmarks),
// and DriveSim / BodySim Zero-Breakage Integration Bridges Test Suite.

#include <cassert>
#include <cmath>
#include <cstdio>

#include "pe_physics_mat/bodysim_bridge.h"
#include "pe_physics_mat/drivesim_bridge.h"
#include "physics/alloy_designer_chem_v2_solver.h"
#include "physics/automotive_workshop_v2_solver.h"
#include "physics/ballistics_3d_tank_solver.h"
#include "physics/civil_building_asphalt_v3_solver.h"
#include "physics/devices_xray_crt3_solver.h"
#include "physics/forming_forging_studio_solver.h"
#include "physics/fsi_leidenfrost_flutter_solver.h"
#include "physics/generative_design_vv2_solver.h"
#include "physics/machining_joining_v3_solver.h"
#include "physics/quantum_v3_radiation_solver.h"
#include "physics/soft_paper_textile_dem_solver.h"
#include "physics/unified_sandbox_sensors_solver.h"
#include "physics/vv_benchmark_suite.h"

int main() {
  // 1. Ballistics 3.0: Full 3D Tank Assembly + 6-DOF + Behind-Armor Spall Cone + STANAG Level 4
  {
    ms::TankBallisticsConfig cfg{};
    cfg.preset = ms::TankBallisticsPreset::MbtApfsdsGlacis;
    cfg.range_m = 1200.0;
    cfg.impact_yaw_deg = 12.0;
    cfg.crosswind_m_s = 10.0;
    cfg.era_enabled = false;
    ms::Ballistics3DTankSolver tank(cfg);
    ms::TankBallisticsSummary s{};
    for (int k = 0; k < 32; ++k) s = tank.step(0.08);
    assert(tank.segments().size() >= 10);
    assert(s.impact_vel_m_s > 1200.0);
    assert(s.rha_penetration_mm > 500.0);
    assert(s.wind_drift_cm > 1.0);
    assert(s.armor_perforated);
    assert(s.spall_count >= 100);
  }

  // 2. Forming & Forging Studio 2.0 (Honeycomb Plateau + Tempered Glass Shatter + HPDC 2.0)
  {
    ms::FormingStudioConfig hcfg{};
    hcfg.preset = ms::FormingSpecimenPreset::HoneycombAlCrush;
    ms::FormingForgingStudioSolver honey(hcfg);
    ms::FormingStudioSummary hs{};
    for (int k = 0; k < 12; ++k) hs = honey.step(0.05);
    assert(std::abs(hs.plateau_stress_mpa - 12.49) < 0.25);
    assert(hs.energy_absorbed_kj > 1.0);

    ms::FormingStudioConfig gcfg{};
    gcfg.preset = ms::FormingSpecimenPreset::TemperedGlassExplode;
    ms::FormingForgingStudioSolver glass(gcfg);
    ms::FormingStudioSummary gs{};
    for (int k = 0; k < 25; ++k) gs = glass.step(0.05);
    assert(gs.catastrophic_shatter && gs.shattered_cells >= 20);
  }

  // 3. Machining & Thermal Joining 3.0 (Young-Laplace SAC305 Solder + Goldak TIG Weld)
  {
    ms::MachiningJoiningConfig scfg{};
    scfg.mode = ms::MachiningJoiningMode::SolderMeniscus;
    scfg.depth_or_angle = 24.0;
    ms::MachiningJoiningV3Solver solder(scfg);
    const auto ss = solder.step(0.2);
    assert(ss.meniscus_height_mm > 2.5 && ss.meniscus_height_mm < 3.5);
    assert(ss.imc_thickness_um > 0.5);

    ms::MachiningJoiningConfig wcfg{};
    wcfg.mode = ms::MachiningJoiningMode::TigWeldDistortion;
    wcfg.power_or_speed = 900.0;
    ms::MachiningJoiningV3Solver weld(wcfg);
    const auto ws = weld.step(0.3);
    assert(ws.weld_penetration_mm > 1.5 && ws.angular_distortion_deg > 0.1);
  }

  // 4. Civil & Building Eurocode 2/5 Auto-Sizing + Asphalt Alligator Fatigue 2.0
  {
    ms::CivilAsphaltV3Config bcfg{};
    bcfg.preset = ms::CivilAsphaltV3Preset::BalconyRebarAutoSize;
    bcfg.span_or_axle_val = 2.2;
    bcfg.target_sf = 2.0;
    ms::CivilBuildingAsphaltV3Solver balc(bcfg);
    const auto bs = balc.lastSummary();
    assert(bs.code_compliant && bs.achieved_sf >= 2.0 && bs.optimal_dim_mm >= 140.0);

    ms::CivilAsphaltV3Config acfg{};
    acfg.preset = ms::CivilAsphaltV3Preset::AsphaltAlligatorV2;
    acfg.span_or_axle_val = 14.0;
    acfg.live_load_or_temp = 52.0;
    ms::CivilBuildingAsphaltV3Solver road(acfg);
    const auto rs = road.step(0.5);
    assert(rs.rut_depth_mm > 1.0 && rs.alligator_crack_pct > 5.0);
  }

  // 5. Automotive Workshop 2.0 (850 C Brake Disc Fade + Euro NCAP Accordion Crash-Box)
  {
    ms::AutoWorkshopV2Config bcfg{};
    bcfg.preset = ms::AutoWorkshopV2Preset::BrakeDiscGlow850C;
    bcfg.speed_or_torque = 250.0;
    bcfg.mass_or_decel = 1850.0;
    ms::AutomotiveWorkshopV2Solver brake(bcfg);
    ms::AutoWorkshopV2Summary bs{};
    for (int k = 0; k < 90; ++k) bs = brake.step(0.04);
    assert(bs.peak_temp_c > 700.0 && bs.peak_temp_c < 900.0);
    assert(bs.friction_mu_eff < 0.35);

    ms::AutoWorkshopV2Config ccfg{};
    ccfg.preset = ms::AutoWorkshopV2Preset::EuroNcapCrashRail;
    ccfg.speed_or_torque = 64.0;
    ms::AutomotiveWorkshopV2Solver crash(ccfg);
    ms::AutoWorkshopV2Summary cs{};
    for (int k = 0; k < 10; ++k) cs = crash.step(0.02);
    assert(cs.crush_distance_mm > 80.0 && cs.accordion_folds >= 2);
  }

  // 6. Working Devices 3.0 (Real X-Ray Radiography + CRT 3.0 Implosion + Short-Circuit Busbars)
  {
    ms::DevicesV3Config xcfg{};
    xcfg.mode = ms::DevicesV3Mode::XrayRadiographyTube;
    xcfg.kv_or_ka = 120.0;
    xcfg.target_z = 26;
    ms::DevicesXrayCrt3Solver xray(xcfg);
    const auto xs = xray.lastSummary();
    assert(xs.mu_linear_cm1 > 1.2 && xs.mu_linear_cm1 < 1.8 && xs.flaw_contrast_pct > 5.0);

    ms::DevicesV3Config bcfg{};
    bcfg.mode = ms::DevicesV3Mode::BusbarShortCircuit;
    bcfg.kv_or_ka = 50.0;
    ms::DevicesXrayCrt3Solver bus(bcfg);
    assert(bus.lastSummary().lorentz_force_kn_m > 7.5);
  }

  // 7. Soft Matter, Wet Paper Origami, 3D Kevlar Ballistic Weave & 3D Granular DEM
  {
    ms::SoftMatterDemConfig pcfg{};
    pcfg.mode = ms::SoftMatterDemMode::PaperOrigamiWetting;
    pcfg.moisture_or_vel = 95.0;
    ms::SoftPaperTextileDemSolver paper(pcfg);
    assert(paper.lastSummary().wet_tensile_mpa < 12.0);

    ms::SoftMatterDemConfig kcfg{};
    kcfg.mode = ms::SoftMatterDemMode::KevlarBallisticWeave;
    kcfg.moisture_or_vel = 365.0;
    kcfg.tension_or_mu = 20.0;
    ms::SoftPaperTextileDemSolver kevlar(kcfg);
    assert(kevlar.step(0.1).bullet_stopped);

    ms::SoftMatterDemConfig dcfg{};
    dcfg.mode = ms::SoftMatterDemMode::GranularDem3D;
    ms::SoftPaperTextileDemSolver dem(dcfg);
    assert(dem.step(0.1).grain_count >= 100 && dem.lastSummary().wall_pressure_kpa > 0.5);
  }

  // 8. Coupled 2-Way FSI, Joukowsky Water Hammer, Leidenfrost Quench & Aeroelastic Flutter
  {
    ms::FsiLeidenfrostConfig lcfg{};
    lcfg.mode = ms::FsiLeidenfrostFlutterMode::LeidenfrostQuench;
    lcfg.flow_or_temp = 900.0;
    ms::FsiLeidenfrostFlutterSolver leid(lcfg);
    const auto s0 = leid.lastSummary();
    assert(s0.boiling_regime == 2 && s0.htc_w_m2k < 1500.0);

    ms::FsiLeidenfrostConfig fcfg{};
    fcfg.mode = ms::FsiLeidenfrostFlutterMode::AeroelasticFlutter;
    fcfg.flow_or_temp = 420.0;
    ms::FsiLeidenfrostFlutterSolver flut(fcfg);
    assert(flut.step(0.2).flutter_or_washout);
  }

  // 9. Interactive CALPHAD Alloy Designer -> MaterialSpec Export + H-Embrittlement + Concrete Cure
  {
    ms::AlloyChemV2Config acfg{};
    acfg.mode = ms::AlloyChemV2Mode::AlloyDesignerCalphad;
    acfg.carbon_wt_pct = 0.45;
    acfg.cr_ni_wt_pct = 2.4;
    acfg.cooling_rate_k_s = 120.0;
    ms::AlloyDesignerChemV2Solver alloy(acfg);
    const auto spec = alloy.exportCustomMaterialSpec();
    assert(!spec.id.empty() && spec.yield_strength_pa > 800.0e6 && spec.youngs_modulus_pa > 190.0e9);
  }

  // 10. Quantum 3.0 (3D KS Orbitals + McMillan BCS Nb T_c + NRT Radiation Cascade)
  {
    ms::QuantumV3Config qcfg{};
    qcfg.mode = ms::QuantumV3Mode::Dft3DOrbitalsBands;
    qcfg.orbital_or_crystal = 2;  // Nb
    ms::QuantumV3RadiationSolver qsol(qcfg);
    assert(qsol.points().size() >= 30);
    assert(std::abs(qsol.lastSummary().bcs_tc_k - 9.25) < 0.6);

    qcfg.mode = ms::QuantumV3Mode::NeutronCascade3D;
    qcfg.pka_energy_kev = 15.0;
    qsol.configure(qcfg);
    assert(qsol.lastSummary().frenkel_pairs_nrt >= 110 && qsol.lastSummary().frenkel_pairs_nrt <= 125);
  }

  // 11. Unified Freeform 3D Sandbox + A/B Material Comparison + Virtual Sensors + Generative Pareto
  {
    ms::UnifiedSandboxSensorsSolver sbx;
    sbx.setAbMaterials("steel_4340_drivetrain", "al_6061_t6");
    sbx.setEmitter(ms::SandboxEmitterKind::HydraulicPress, 1.5);
    for (int k = 0; k < 10; ++k) (void)sbx.step(0.05);
    assert(sbx.lastSummary().sensor_samples >= 10);
    assert(sbx.exportSceneJson().find("steel_4340_drivetrain") != std::string::npos);
    assert(sbx.exportSensorsCsv().find("stress_a_mpa") != std::string::npos);

    const auto par = ms::GenerativeDesignOptimizer::optimize({45.0, 2.0, 85.0});
    assert(par.evaluated_designs >= 20 && par.pareto_count >= 1 && !par.best_material_id.empty());
  }

  // 12. Experimental V&V 2.0 Suite (25/25 Published Benchmarks ALL PASSED!)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[V&V 2.0] %d/%d PASSED | mean_err=%.2f%% | max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct, vv.max_rel_error_pct);
    for (const auto& r : vv.results) {
      if (!r.passed) {
        std::printf("  [FAIL] %s: sim=%.4f vs ref=%.4f %s (err=%.2f%% > tol=%.2f%%)\n",
                    r.id.c_str(), r.simulated_value, r.reference_value, r.unit.c_str(), r.rel_error_pct, r.tolerance_pct);
      }
    }
    assert(vv.total_benchmarks >= 25);
    assert(vv.all_passed);
    assert(vv.mean_rel_error_pct < 6.0);
  }

  // 13. Zero-Breakage DriveSim & BodySim Header-Only Integration Bridges
  {
    const auto asph = pe_mat::drivesim::evaluateAsphaltPass(115.0, 48.0, 22.0);
    const auto tire = pe_mat::drivesim::evaluateTireRubberGrip(4200.0, 0.12, 78.0, 1.2);
    const auto brk = pe_mat::drivesim::stepBrakeDiscThermal(580.0, 210000.0, 35.0, 0.1, false);
    const auto rail = pe_mat::drivesim::evaluateFrontalCrashRail(1850.0, 17.8, false);
    const auto diff = pe_mat::drivesim::evaluateDifferentialLoad(620.0, 0.92);
    assert(asph.dynamic_modulus_mpa > 400.0 && asph.rut_increment_um > 1.0);
    assert(tire.effective_mu > 0.3 && tire.effective_mu < 1.3);
    assert(brk.rotor_temp_c > 580.0 && brk.coning_mm > 0.2);
    assert(rail.crush_distance_m > 0.08 && rail.accordion_folds >= 1);
    assert(diff.safety_factor > 0.5);

    const auto musc = pe_mat::bodysim::evaluateOgdenSoftTissue(1.32, 24.0, 9.5, 380.0);
    const auto bone = pe_mat::bodysim::evaluateCorticalBone(118.0, 2.5, 1.0);
    const auto burn = pe_mat::bodysim::stepBioheatAndBurn(52.0, 0.1, 45000.0, 0.5);
    const auto xray = pe_mat::bodysim::evaluateMedicalXray(1, 2.2, 80.0);
    assert(musc.cauchy_stress_kpa > 20.0 && !musc.torn);
    assert(bone.safety_factor > 1.0 && !bone.fractured);
    assert(burn.tissue_temp_c > 51.0 && burn.burn_omega_inc > 0.0);
    assert(xray.hounsfield_hu > 500.0 && xray.transmission_01 > 0.05 && xray.transmission_01 < 0.85);
  }

  std::printf("ALL Material Simulator 4.0 (12 Solvers + 25/25 V&V 2.0 + DriveSim/BodySim Bridges) tests PASSED.\n");
  return 0;
}
