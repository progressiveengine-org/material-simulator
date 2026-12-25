// SPDX-License-Identifier: AGPL-3.0-only
// C-ABI WebAssembly / FFI bridge exposing Material Simulator C++26 core physics
// (`MasonryWallSimulator`, `HydraulicPressSpecimenSolver`, `BendingCrackForecast`)
// to Emscripten WASM and native hosts without duplicating solver math.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string_view>
#include <thread>

#include "io/vtk_exporter.h"
#include "physics/lab_curve_fitting_studio_solver.h"
#include "physics/megastructures_geomech_3d_solver.h"
#include "physics/naval_aerospace_extreme_3d_solver.h"
#include "physics/quantum_tdse_fdtd_battery_3d_solver.h"
#include "physics/sparse_fem_modal_3d_solver.h"
#include "physics/structural_codecheck_cad_3d_solver.h"
#include "physics/unified_destruction_sandbox_3d_solver.h"
#include "physics/vehicle_chassis_fatigue_3d_solver.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "pe_physics_mat/bodysim_bridge.h"
#include "pe_physics_mat/drivesim_bridge.h"
#include "physics/acoustics_modal_ndt_solver.h"
#include "physics/adaptive_exact_compare_solver.h"
#include "physics/adaptive_fem_v2_solver.h"
#include "physics/alloy_designer_chem_v2_solver.h"
#include "physics/arch_topo_seismic_solver.h"
#include "physics/architecture_3d_solver.h"
#include "physics/armor_range_3d_builder.h"
#include "physics/asphalt_frost_convoy_3d_solver.h"
#include "physics/assembly_contact_solver.h"
#include "physics/atomistic_eam_tersoff_cpfem_solver.h"
#include "physics/automotive_studio_solver.h"
#include "physics/automotive_workshop_v2_solver.h"
#include "physics/ballistics_3d_tank_solver.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/ballistics_composite_v4_solver.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/bending_crack_forecast.h"
#include "physics/blast_3d_combustion_solver.h"
#include "physics/blast_euler_fsi_solver.h"
#include "physics/bridge_mechanics_3d_solver.h"
#include "physics/building_collapse_soil_solver.h"
#include "physics/building_izba_collapse_3d_solver.h"
#include "physics/cad_drop_fracture_3d_solver.h"
#include "physics/cad_step_tet_mesher.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/civil_asphalt_blast_solver.h"
#include "physics/civil_building_asphalt_v3_solver.h"
#include "physics/cnc_5axis_gcode_solver.h"
#include "physics/cnc_contour_3d_solver.h"
#include "physics/cnc_voxel_chip_3d_solver.h"
#include "physics/cohesive_fracture_3d_solver.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/crt_v2_devices_solver.h"
#include "physics/devices_xray_crt3_solver.h"
#include "physics/drivesim_map_editor_bridge.h"
#include "physics/drivesim_roadside_impact_3d_solver.h"
#include "physics/drivesim_transit_stop_3d_solver.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/electromagnetics_fdtd_solver.h"
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/em_laser_quantum_3d_solver.h"
#include "physics/exact_job_replay_engine.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/forming_forging_studio_solver.h"
#include "physics/fsi_leidenfrost_flutter_solver.h"
#include "physics/glass_fracture_3d_solver.h"
#include "physics/generative_design_vv2_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/hydraulic_press_crash_3d_solver.h"
#include "physics/hydraulic_press_sota_9_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/interactive_crt_v5_solver.h"
#include "physics/inverse_calibration_solver.h"
#include "physics/machining_joining_v3_solver.h"
#include "physics/manufacturing_fibers_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/maxwell_3d_pic_induction_solver.h"
#include "physics/metal_tube_shell_3d_solver.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/mpm_ballistics_impact_solver.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/multiscale_cpfem_md_dft_solver.h"
#include "physics/phase_field_3d_xfem_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/powertrain_cutaway_3d_solver.h"
#include "physics/press_multilayer_v3_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "physics/soft_fiber_rope_paper_3d_solver.h"
#include "physics/tank_xray_ballistics_3d_solver.h"
#include "physics/quantum_dft_phonon_bio_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/quantum_v3_radiation_solver.h"
#include "physics/renault_ft_ballistics_5_solver.h"
#include "physics/road_pavement_v3_solver.h"
#include "physics/structural_collapse_rebar_3d_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/soft_paper_textile_dem_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/thermochem_cea_solver.h"
#include "physics/unified_multiphysics_kernel.h"
#include "physics/virtual_material_lab_solver.h"
#include "physics/unified_sandbox_sensors_solver.h"
#include "physics/vv_benchmark_suite.h"
#include "physics/working_devices_v4_solver.h"
#include "render/marching_cubes_3d.h"

namespace {
std::unique_ptr<ms::MlsMpmMetalCuttingSolver> g_mpm_cut;
ms::MpmMetalCuttingSummary g_mpm_cut_sum{};
std::unique_ptr<ms::MlsMpmBallisticsImpactSolver> g_mpm_bal;
ms::MpmBallisticsSummary g_mpm_bal_sum{};
std::unique_ptr<ms::Architecture3DSolver> g_arch3d;
ms::ArchSandbox3DSummary g_arch3d_sum{};
std::unique_ptr<ms::CncContour3DSolver> g_cnc3d;
ms::CncContour3DSummary g_cnc3d_sum{};
std::unique_ptr<ms::ImplicitFemPhaseField3DSolver> g_fem3d;
ms::ImplicitFem3DSummary g_fem3d_sum{};
std::unique_ptr<ms::MlsMpm3DContinuumSolver> g_mpm3d;
ms::Mpm3DSummary g_mpm3d_sum{};
std::unique_ptr<ms::BlastEulerFsiSolver> g_blast_fsi;
ms::BlastFsiSummary g_blast_fsi_sum{};
std::unique_ptr<ms::Maxwell3DPicInductionSolver> g_maxwell3d;
ms::Maxwell3DSummary g_maxwell3d_sum{};
std::unique_ptr<ms::AtomisticMd3DSolver> g_atom_md3d;
ms::AtomisticMd3DSummary g_atom_md3d_sum{};
std::unique_ptr<ms::FftCpfemPolycrystal3DSolver> g_cpfem3d;
ms::FftCpfem3DSummary g_cpfem3d_sum{};
ms::FidelityErrorReport g_mp_err_report{};
std::unique_ptr<ms::Fluid3DPhaseSolver> g_water3d;
ms::Fluid3DSummary g_water3d_sum{};
std::unique_ptr<ms::Blast3DCombustionSolver> g_blast3d;
ms::Blast3DSummary g_blast3d_sum{};
std::unique_ptr<ms::SceneBuilderPhysics> g_builder;
ms::BuilderStructuralSummary g_builder_sum{};
std::unique_ptr<ms::AssemblyContactSolver> g_assembly;
ms::AssemblySolveSummary g_assembly_sum{};
std::unique_ptr<ms::CohesiveFracture3DSolver> g_cohesive3d;
ms::CohesiveFracture3DSummary g_cohesive3d_sum{};
std::unique_ptr<ms::Tet10ContactFemSolver> g_tet10;
ms::Tet10ContactSummary g_tet10_sum{};
std::unique_ptr<ms::BallisticsV2HeatHeFragSolver> g_bal_v2;
ms::BallisticsV2Summary g_bal_v2_sum{};
ms::FatigueCreepSummary g_fatigue_sum{};
ms::ShellRopeCompositeSummary g_shells_sum{};
ms::EmDeviceSummary g_em_dev_sum{};
ms::ManufacturingV2Summary g_slm_sum{};
ms::QuantumCalphadSummary g_qcal_sum{};
std::string g_last_vv_json;
std::string g_last_vv_md;
std::string g_last_stl_export;
std::string g_last_modal_json;
std::string g_last_vtk_export;
std::string g_last_pareto_json;
std::string g_last_v5_buf;
std::string g_last_sandbox_json;
}  // namespace

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define MS_WASM_EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define MS_WASM_EXPORT
#endif

extern "C" {

MS_WASM_EXPORT double ms_eval_johnson_cook_mpa(
    const char* material_id,
    double eps_p,
    double eps_dot_s1,
    double temp_k) {
  if (material_id == nullptr) return -1.0;
  const auto* jc = ms::findJohnsonCook(material_id);
  if (jc == nullptr) return -1.0;
  return jc->flowStressPa(eps_p, eps_dot_s1, temp_k) * 1.0e-6;
}

MS_WASM_EXPORT double ms_eval_cantilever_crack_risk(
    const char* material_id,
    double span_m,
    double width_m,
    double thickness_m,
    double pressure_pa) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (mat == nullptr) return -1.0;
  const ms::RectangularBeamSpec slab{span_m, width_m, thickness_m, 5.0 / 6.0};
  return ms::forecastCantileverSlab(*mat, slab, pressure_pa, true).crack_risk_index;
}

MS_WASM_EXPORT double ms_eval_vacuum_holding_shear_n(
    double area_m2,
    double delta_p_pa,
    double mu_static) {
  return ms::vacuumTableMaxHoldingShearN(area_m2, delta_p_pa, mu_static);
}

MS_WASM_EXPORT double ms_eval_rha_penetration_mm(
    const char* projectile_id,
    double rha_thickness_mm,
    double range_m,
    double obliquity_deg) {
  if (projectile_id == nullptr) return -1.0;
  const auto* proj = ms::findSeedProjectile(projectile_id);
  if (proj == nullptr) return -1.0;
  std::vector<ms::ArmorLayerSpec> stack = {
      {"RHA", rha_thickness_mm * 1e-3, 7850.0, 950.0e6, false, false, false, 0.0},
  };
  return ms::evaluateTerminalImpact(*proj, stack, range_m, obliquity_deg).estimated_penetration_rha_m * 1000.0;
}

MS_WASM_EXPORT double ms_eval_gear_hertz_mpa(
    double torque_nm,
    double rpm,
    double module_mm,
    double friction_coeff) {
  const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* wf = ms::findArchardFatigue("steel_4340_drivetrain");
  if (!mat || !wf) return -1.0;
  ms::GearPairSpec gear;
  gear.module_m = module_mm * 1e-3;
  gear.input_torque_nm = torque_nm;
  gear.input_rpm = rpm;
  gear.friction_coeff = friction_coeff;
  return ms::evaluateGearPairStressWear(*mat, *wf, gear).hertz_contact_pressure_pa * 1e-6;
}

MS_WASM_EXPORT double ms_eval_crt_beta(double anode_voltage_v) {
  ms::CrtTubeSpec tube;
  tube.anode_voltage_v = anode_voltage_v;
  return ms::simulateCrtElectronBeam(tube, 0.0, 0.0, 40).relativistic_beta;
}

MS_WASM_EXPORT double ms_eval_crt_landing_x_mm(
    double anode_voltage_v,
    double yoke_by_mt) {
  ms::CrtTubeSpec tube;
  tube.anode_voltage_v = anode_voltage_v;
  return ms::simulateCrtElectronBeam(tube, 0.0, yoke_by_mt * 1e-3, 120).landing_x_m * 1000.0;
}

MS_WASM_EXPORT double ms_eval_crt_lumens(
    double anode_voltage_v,
    double cathode_temp_k,
    double yoke_bx_mt,
    double yoke_by_mt) {
  ms::CrtTubeSpec tube;
  tube.anode_voltage_v = anode_voltage_v;
  tube.cathode_temp_k = cathode_temp_k;
  return ms::simulateCrtElectronBeam(tube, yoke_bx_mt * 1e-3, yoke_by_mt * 1e-3, 120).phosphor_luminous_flux_lm;
}

MS_WASM_EXPORT double ms_eval_crt_rgb_misconvergence_mm(
    double anode_voltage_v,
    double magnet_x_m,
    double magnet_y_m,
    double magnet_moment_am2) {
  ms::CrtTubeSpec tube;
  tube.anode_voltage_v = anode_voltage_v;
  ms::CrtExternalMagnet mag;
  mag.enabled = std::abs(magnet_moment_am2) > 1e-6;
  mag.x_m = magnet_x_m;
  mag.y_m = magnet_y_m;
  mag.z_m = tube.screen_z_m + 0.015;
  mag.moment_z_am2 = magnet_moment_am2;
  return ms::simulateColorCrtTriad(tube, 0.0, 0.0, mag, 96).color_misconvergence_mm;
}

MS_WASM_EXPORT double ms_eval_hpdc_porosity_pct(
    double injection_pressure_mpa,
    double pour_temp_c,
    double mold_temp_c,
    double wall_thickness_mm) {
  ms::HpdcProcessSpec spec;
  spec.injection_pressure_pa = injection_pressure_mpa * 1e6;
  spec.pour_temp_k = pour_temp_c + 273.15;
  spec.mold_initial_temp_k = mold_temp_c + 273.15;
  spec.wall_thickness_m = wall_thickness_mm * 1e-3;
  return ms::evaluateHpdcCasting(spec).predicted_porosity_pct;
}

MS_WASM_EXPORT double ms_eval_hpdc_thermal_shock_mpa(
    double pour_temp_c,
    double mold_temp_c) {
  ms::HpdcProcessSpec spec;
  spec.pour_temp_k = pour_temp_c + 273.15;
  spec.mold_initial_temp_k = mold_temp_c + 273.15;
  return ms::evaluateHpdcCasting(spec).h13_mold_thermal_shock_mpa;
}

MS_WASM_EXPORT double ms_eval_fem2d_cantilever_tip_mm(
    const char* material_id,
    double length_m,
    double height_m,
    double top_pressure_pa,
    int high_precision) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (mat == nullptr) return -1.0;
  ms::ContinuumBeam2DConfig cfg;
  cfg.length_m = length_m;
  cfg.height_m = height_m;
  cfg.depth_m = 1.0;
  cfg.nx = high_precision ? 20 : 12;
  cfg.ny = high_precision ? 5 : 3;
  cfg.enable_fracture = false;
  cfg.top_surface_pressure_pa = top_pressure_pa;
  cfg.mode = high_precision ? ms::SimulationMode::HighPrecision : ms::SimulationMode::RealTime;
  ms::ContinuumFem2DSolver solver(*mat, cfg);
  return solver.relaxToEquilibrium(high_precision ? 6000 : 2500, 1e-4).tip_deflection_m * 1000.0;
}

MS_WASM_EXPORT double ms_eval_timber_beam_sf(
    double span_m,
    double width_m,
    double height_m,
    double load_n_m,
    double moisture_pct,
    double grain_angle_deg) {
  ms::OrthotropicTimberSpec wood;
  wood.moisture_content_pct = moisture_pct;
  wood.grain_angle_deg = grain_angle_deg;
  return ms::evaluateOrthotropicTimberBeam(wood, span_m, width_m, height_m, load_n_m).safety_factor;
}

MS_WASM_EXPORT double ms_eval_rubber_stress_mpa(
    double stretch_lambda,
    double mu_mpa,
    double w_max_j_m3) {
  ms::HyperelasticRubberSpec rubber;
  rubber.mu_pa = mu_mpa * 1e6;
  double w_max = w_max_j_m3;
  return ms::evaluateMullinsRubberUniaxial(rubber, stretch_lambda, w_max).engineering_stress_pa * 1e-6;
}

MS_WASM_EXPORT double ms_eval_laser_peak_temp_k(
    double power_w,
    double scan_speed_mm_s,
    double duration_s) {
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!steel) return -1.0;
  ms::Thermomechanical2DConfig cfg;
  cfg.source_power_w = power_w;
  cfg.scan_speed_x_m_s = scan_speed_mm_s * 1e-3;
  ms::CoupledThermomechanical2DSolver sim(*steel, cfg);
  return sim.step(duration_s).peak_temp_k;
}

MS_WASM_EXPORT double ms_eval_tet3d_plastic_temp_k(
    const char* material_id,
    double target_eps_yy) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (mat == nullptr) return -1.0;
  ms::Tet3DPlasticConfig cfg;
  cfg.nx = 2; cfg.ny = 2; cfg.nz = 2;
  ms::Tet3DPlasticFractureSolver solver(*mat, cfg);
  return solver.compressUniaxialIncremental(target_eps_yy, 8, 220).max_temperature_k;
}

MS_WASM_EXPORT double ms_eval_mpm_impact_plastic_strain(
    const char* material_id,
    double impact_speed_m_s) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (mat == nullptr) return -1.0;
  ms::MlsMpm2DConfig cfg;
  cfg.domain_size_m = 0.20;
  cfg.grid_n = 40;
  ms::MlsMpm2DSolver mpm(*mat, cfg);
  mpm.addParticleBox(0.0875, 0.016, 0.025, 0.060, 6, 14, 0.0, -std::abs(impact_speed_m_s));
  return mpm.step(0.00016).max_plastic_strain;
}

MS_WASM_EXPORT double ms_eval_rc_slab_sf(
    double span_m,
    double thickness_m,
    double rebar_diam_mm,
    double surface_load_kpa) {
  ms::RcSlabSpec spec;
  spec.span_m = span_m;
  spec.thickness_m = thickness_m;
  spec.rebar_diameter_m = rebar_diam_mm * 1e-3;
  spec.surface_load_pa = surface_load_kpa * 1e3;
  return ms::evaluateReinforcedConcreteSlab(spec).safety_factor;
}

MS_WASM_EXPORT double ms_eval_asphalt_rut_mm(
    double axle_load_kn,
    double speed_kmh,
    double temp_c,
    double cycles) {
  ms::AsphaltPavementSpec spec;
  spec.axle_load_n = axle_load_kn * 1e3;
  spec.vehicle_speed_m_s = speed_kmh / 3.6;
  spec.pavement_temp_k = temp_c + 273.15;
  spec.load_cycles = cycles;
  return ms::evaluateAsphaltPronyRutting(spec).rut_depth_mm;
}

MS_WASM_EXPORT double ms_eval_jwl_pressure_gpa(
    const char* explosive_id,
    double rel_vol_v,
    double energy_gj_m3) {
  if (explosive_id == nullptr) return -1.0;
  const auto* exp = ms::findJwlExplosive(explosive_id);
  if (exp == nullptr) return -1.0;
  return ms::evaluateJwlPressurePa(*exp, rel_vol_v, energy_gj_m3 * 1e9) * 1e-9;
}

MS_WASM_EXPORT double ms_eval_he_blast_overpressure_kpa(
    const char* explosive_id,
    double charge_kg,
    double standoff_m) {
  if (explosive_id == nullptr) return -1.0;
  const auto* exp = ms::findJwlExplosive(explosive_id);
  if (exp == nullptr) return -1.0;
  return ms::evaluateHeBlastAndMott(*exp, charge_kg, charge_kg * 2.0, 0.155, 0.014, standoff_m).incident_overpressure_pa * 1e-3;
}

MS_WASM_EXPORT double ms_eval_milling_force_n(
    const char* material_id,
    double v_c_m_s,
    double f_z_mm,
    double a_p_mm) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  const auto* jc = ms::findJohnsonCook(material_id);
  if (!mat || !jc) return -1.0;
  ms::MetalCuttingSpec spec;
  spec.cutting_speed_m_s = v_c_m_s;
  spec.feed_per_tooth_m = f_z_mm * 1e-3;
  spec.axial_depth_m = a_p_mm * 1e-3;
  return ms::evaluateMetalCutting(*mat, *jc, spec).cutting_force_n;
}

MS_WASM_EXPORT double ms_eval_milling_temp_k(
    const char* material_id,
    double v_c_m_s,
    double f_z_mm,
    double a_p_mm) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  const auto* jc = ms::findJohnsonCook(material_id);
  if (!mat || !jc) return -1.0;
  ms::MetalCuttingSpec spec;
  spec.cutting_speed_m_s = v_c_m_s;
  spec.feed_per_tooth_m = f_z_mm * 1e-3;
  spec.axial_depth_m = a_p_mm * 1e-3;
  return ms::evaluateMetalCutting(*mat, *jc, spec).tool_chip_temp_k;
}

MS_WASM_EXPORT double ms_eval_springback_deg(
    const char* material_id,
    double thick_mm,
    double radius_mm,
    double angle_deg) {
  if (material_id == nullptr) return -1.0;
  const auto* mat = ms::findSeedMaterial(material_id);
  if (!mat) return -1.0;
  ms::PressBrakeSpec spec;
  spec.sheet_thickness_m = thick_mm * 1e-3;
  spec.inside_radius_m = radius_mm * 1e-3;
  spec.target_angle_deg = angle_deg;
  return ms::evaluatePressBrakeSpringback(*mat, spec).springback_angle_deg;
}

MS_WASM_EXPORT double ms_eval_fdtd_shielding_db(double sigma_s_m) {
  ms::MaxwellFdtd2DSolver fdtd;
  fdtd.addMaterialSlab(30, 36, 4, 44, 1.0, sigma_s_m);
  return fdtd.runSteps(140, 22, 46).shielding_db;
}

MS_WASM_EXPORT double ms_eval_jiles_atherton_loss(double k_pinning, double h_max) {
  ms::JilesAthertonSpec ja;
  ja.k_pinning_a_m = k_pinning;
  return ms::evaluateJilesAthertonLoop(ja, h_max, 240).hysteresis_loss_j_m3;
}

MS_WASM_EXPORT double ms_eval_dft_debye_temp_k(
    double c11_gpa,
    double c12_gpa,
    double c44_gpa,
    double rho_kg_m3,
    double molar_mass_kg_mol) {
  ms::DftCubicCrystalSpec dft{c11_gpa, c12_gpa, c44_gpa, rho_kg_m3, molar_mass_kg_mol, 300.0};
  return ms::upscaleDftCubicTensor(dft).debye_temp_k;
}

MS_WASM_EXPORT int ms_mpm_cut_init(
    const char* material_id,
    double depth_mm,
    double rake_deg,
    double speed_m_s,
    int tool_mode) {
  if (material_id == nullptr) return 0;
  const auto* mat = ms::findSeedMaterial(material_id);
  const auto* jc = ms::findJohnsonCook(material_id);
  if (!mat || !jc) return 0;
  ms::MpmMetalCuttingConfig cfg;
  cfg.depth_of_cut_m = depth_mm * 1e-3;
  cfg.rake_angle_deg = rake_deg;
  cfg.physical_cutting_speed_m_s = speed_m_s;
  cfg.tool_mode = (tool_mode == 1)
      ? ms::CuttingToolMode::RotatingEndMill4Flute
      : ms::CuttingToolMode::LinearWedge;
  cfg.mode = ms::SimulationMode::RealTime;
  g_mpm_cut = std::make_unique<ms::MlsMpmMetalCuttingSolver>(*mat, *jc, cfg);
  g_mpm_cut_sum = ms::MpmMetalCuttingSummary{};
  g_mpm_cut_sum.tool_tip_x_m = g_mpm_cut->toolTipX();
  g_mpm_cut_sum.tool_tip_y_m = g_mpm_cut->toolTipY();
  g_mpm_cut_sum.tool_angle_rad = g_mpm_cut->toolAngleRad();
  g_mpm_cut_sum.particle_count = g_mpm_cut->particles().size();
  return static_cast<int>(g_mpm_cut->particles().size());
}

MS_WASM_EXPORT double ms_mpm_cut_step(double distance_mm) {
  if (!g_mpm_cut) return -1.0;
  g_mpm_cut_sum = g_mpm_cut->advanceCut(distance_mm * 1e-3);
  return g_mpm_cut_sum.measured_cutting_force_n;
}

MS_WASM_EXPORT double ms_mpm_cut_peak_temp_k() {
  return g_mpm_cut ? g_mpm_cut_sum.peak_temperature_k : -1.0;
}

MS_WASM_EXPORT double ms_mpm_cut_chip_height_mm() {
  return g_mpm_cut ? g_mpm_cut_sum.chip_max_height_mm : -1.0;
}

MS_WASM_EXPORT double ms_mpm_cut_tool_x_mm() {
  return g_mpm_cut ? (g_mpm_cut->toolTipX() * 1000.0) : -1.0;
}

MS_WASM_EXPORT double ms_mpm_cut_tool_angle_rad() {
  return g_mpm_cut ? g_mpm_cut->toolAngleRad() : 0.0;
}

MS_WASM_EXPORT double ms_mpm_cut_tool_radius_mm() {
  return g_mpm_cut ? (g_mpm_cut->config().tool_radius_m * 1000.0) : 0.0;
}

MS_WASM_EXPORT double ms_mpm_cut_max_chip_speed_m_s() {
  return g_mpm_cut ? g_mpm_cut_sum.max_chip_speed_m_s : 0.0;
}

MS_WASM_EXPORT int ms_mpm_cut_copy_particles(float* out_buf, int max_particles) {
  if (!g_mpm_cut || out_buf == nullptr || max_particles <= 0) return 0;
  return static_cast<int>(g_mpm_cut->packParticlesForRender(out_buf, static_cast<std::size_t>(max_particles)));
}

MS_WASM_EXPORT int ms_mpm_bal_init(
    const char* preset_id,
    double impact_vel_m_s,
    double obliquity_deg,
    double thickness_scale) {
  ms::MpmBallisticsConfig cfg;
  cfg.preset = (preset_id != nullptr)
      ? ms::parseBallisticPreset(preset_id)
      : ms::BallisticImpactPreset::ApfsdsVsChobhamEra;
  cfg.impact_velocity_m_s = impact_vel_m_s;
  cfg.obliquity_deg = obliquity_deg;
  cfg.armor_thickness_scale = thickness_scale;
  cfg.mode = ms::SimulationMode::RealTime;
  g_mpm_bal = std::make_unique<ms::MlsMpmBallisticsImpactSolver>(cfg);
  g_mpm_bal_sum = ms::MpmBallisticsSummary{};
  g_mpm_bal_sum.particle_count = g_mpm_bal->particles().size();
  g_mpm_bal_sum.penetrator_vx_m_s = impact_vel_m_s;
  return static_cast<int>(g_mpm_bal->particles().size());
}

MS_WASM_EXPORT double ms_mpm_bal_step_us(double dt_us) {
  if (!g_mpm_bal) return -1.0;
  g_mpm_bal_sum = g_mpm_bal->step(dt_us * 1.0e-6);
  return g_mpm_bal_sum.penetrator_vx_m_s;
}

MS_WASM_EXPORT double ms_mpm_bal_time_us() {
  return g_mpm_bal ? g_mpm_bal_sum.time_us : 0.0;
}

MS_WASM_EXPORT double ms_mpm_bal_peak_gpa() {
  return g_mpm_bal ? g_mpm_bal_sum.peak_pressure_gpa : 0.0;
}

MS_WASM_EXPORT int ms_mpm_bal_spall_count() {
  return g_mpm_bal ? static_cast<int>(g_mpm_bal_sum.spall_fragment_count) : 0;
}

MS_WASM_EXPORT int ms_mpm_bal_shattered_count() {
  return g_mpm_bal ? static_cast<int>(g_mpm_bal_sum.shattered_target_particles) : 0;
}

MS_WASM_EXPORT int ms_mpm_bal_flags() {
  if (!g_mpm_bal) return 0;
  int f = 0;
  if (g_mpm_bal_sum.perforated) f |= 1;
  if (g_mpm_bal_sum.ricocheted) f |= 2;
  if (g_mpm_bal_sum.era_detonated) f |= 4;
  return f;
}

MS_WASM_EXPORT int ms_mpm_bal_copy_particles(float* out_buf, int max_particles) {
  if (!g_mpm_bal || out_buf == nullptr || max_particles <= 0) return 0;
  return static_cast<int>(g_mpm_bal->packParticlesForRender(out_buf, static_cast<std::size_t>(max_particles)));
}

MS_WASM_EXPORT int ms_arch3d_init(const char* preset_id, double load_kpa, double seismic_g) {
  ms::ArchSandbox3DConfig cfg;
  cfg.preset = (preset_id != nullptr) ? ms::parseArchPreset3D(preset_id) : ms::ArchPreset3D::MultiStoryFrame;
  cfg.roof_or_deck_load_kpa = load_kpa;
  cfg.seismic_accel_m_s2 = seismic_g;
  g_arch3d = std::make_unique<ms::Architecture3DSolver>(cfg);
  g_arch3d_sum = g_arch3d->step(0.016);
  return static_cast<int>(g_arch3d->elements().size());
}

MS_WASM_EXPORT void ms_arch3d_set_loads(double load_kpa, double seismic_g) {
  if (!g_arch3d) return;
  g_arch3d->setLiveLoadKpa(load_kpa);
  g_arch3d->setSeismicAccelMS2(seismic_g);
}

MS_WASM_EXPORT int ms_arch3d_remove(int elem_id) {
  return (g_arch3d && g_arch3d->removeElement(elem_id)) ? 1 : 0;
}

MS_WASM_EXPORT double ms_arch3d_step(double dt_s) {
  if (!g_arch3d) return -1.0;
  g_arch3d_sum = g_arch3d->step(dt_s);
  return g_arch3d_sum.min_safety_factor;
}

MS_WASM_EXPORT double ms_arch3d_max_stress_mpa() {
  return g_arch3d ? g_arch3d_sum.max_stress_mpa : 0.0;
}

MS_WASM_EXPORT int ms_arch3d_failed_count() {
  return g_arch3d ? static_cast<int>(g_arch3d_sum.failed_elements) : 0;
}

MS_WASM_EXPORT int ms_arch3d_detached_count() {
  return g_arch3d ? static_cast<int>(g_arch3d_sum.detached_elements) : 0;
}

MS_WASM_EXPORT int ms_arch3d_copy_elements(float* out_buf, int max_elems) {
  if (!g_arch3d || out_buf == nullptr || max_elems <= 0) return 0;
  return static_cast<int>(g_arch3d->packElementsForRender(out_buf, static_cast<std::size_t>(max_elems)));
}

MS_WASM_EXPORT int ms_cnc3d_init(
    const char* material_id,
    const char* preset_id,
    double speed_m_min,
    double depth_mm) {
  const char* mid = (material_id != nullptr) ? material_id : "ti_6al_4v";
  const auto* mat = ms::findSeedMaterial(mid);
  const auto* jc = ms::findJohnsonCook(mid);
  if (!mat || !jc) {
    mat = ms::findSeedMaterial("ti_6al_4v");
    jc = ms::findJohnsonCook("ti_6al_4v");
  }
  if (!mat || !jc) return 0;
  ms::CncContour3DConfig cfg;
  cfg.preset = (preset_id != nullptr) ? ms::parseCncToolpathPreset(preset_id) : ms::CncToolpathPreset::PocketSpiral;
  cfg.cutting_speed_m_s = std::max(0.5, speed_m_min / 60.0);
  cfg.depth_of_cut_m = depth_mm * 1e-3;
  g_cnc3d = std::make_unique<ms::CncContour3DSolver>(*mat, *jc, cfg);
  g_cnc3d_sum = g_cnc3d->lastSummary();
  return cfg.grid_n;
}

MS_WASM_EXPORT double ms_cnc3d_step(double dt_s) {
  if (!g_cnc3d) return -1.0;
  g_cnc3d_sum = g_cnc3d->step(dt_s);
  return g_cnc3d_sum.progress_pct;
}

MS_WASM_EXPORT double ms_cnc3d_removed_cm3() {
  return g_cnc3d ? g_cnc3d_sum.removed_volume_cm3 : 0.0;
}

MS_WASM_EXPORT double ms_cnc3d_force_n() {
  return g_cnc3d ? g_cnc3d_sum.cutting_force_n : 0.0;
}

MS_WASM_EXPORT double ms_cnc3d_peak_temp_k() {
  return g_cnc3d ? g_cnc3d_sum.peak_haz_temp_k : 0.0;
}

MS_WASM_EXPORT double ms_cnc3d_chatter_index() {
  return g_cnc3d ? g_cnc3d_sum.chatter_index : 0.0;
}

MS_WASM_EXPORT double ms_cnc3d_tool_x_mm() {
  return g_cnc3d ? (g_cnc3d_sum.tool_x_m * 1000.0) : 0.0;
}

MS_WASM_EXPORT double ms_cnc3d_tool_z_mm() {
  return g_cnc3d ? (g_cnc3d_sum.tool_z_m * 1000.0) : 0.0;
}

MS_WASM_EXPORT int ms_cnc3d_copy_heightfield(float* out_buf, int max_cells) {
  if (!g_cnc3d || out_buf == nullptr || max_cells <= 0) return 0;
  return static_cast<int>(g_cnc3d->packHeightfieldForRender(out_buf, static_cast<std::size_t>(max_cells)));
}

MS_WASM_EXPORT int ms_fem3d_init(
    const char* material_id,
    const char* preset_id,
    double load_n,
    int enable_pf) {
  const char* mid = (material_id != nullptr) ? material_id : "concrete_c30_37";
  const auto* mat = ms::findSeedMaterial(mid);
  if (!mat) mat = ms::findSeedMaterial("concrete_c30_37");
  if (!mat) return 0;
  ms::ImplicitFem3DConfig cfg;
  cfg.preset = (preset_id != nullptr)
      ? ms::parseImplicitFemPreset3D(preset_id)
      : ms::ImplicitFemPreset3D::NotchedBeam3D;
  cfg.applied_load_n = std::max(100.0, load_n);
  cfg.enable_phase_field = (enable_pf != 0);
  g_fem3d = std::make_unique<ms::ImplicitFemPhaseField3DSolver>(*mat, cfg);
  g_fem3d_sum = g_fem3d->solveIncremental(1.0);
  return static_cast<int>(g_fem3d_sum.element_count);
}

MS_WASM_EXPORT int ms_fem3d_load_mesh(
    const char* material_id,
    const char* mesh_bytes,
    int byte_len,
    double load_n,
    int enable_pf) {
  if (mesh_bytes == nullptr || byte_len <= 0) return 0;
  const char* mid = (material_id != nullptr) ? material_id : "steel_4340_drivetrain";
  const auto* mat = ms::findSeedMaterial(mid);
  if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0;
  ms::ImplicitFem3DConfig cfg;
  cfg.preset = ms::ImplicitFemPreset3D::CustomStlObjMesh;
  cfg.applied_load_n = std::max(100.0, load_n);
  cfg.enable_phase_field = (enable_pf != 0);
  g_fem3d = std::make_unique<ms::ImplicitFemPhaseField3DSolver>(*mat, cfg);
  if (!g_fem3d->loadCustomStlOrObj(std::string_view(mesh_bytes, static_cast<std::size_t>(byte_len)), 10)) {
    return 0;
  }
  g_fem3d_sum = g_fem3d->solveIncremental(1.0);
  return static_cast<int>(g_fem3d_sum.element_count);
}

MS_WASM_EXPORT double ms_fem3d_max_disp_mm() {
  return g_fem3d ? g_fem3d_sum.max_displacement_mm : 0.0;
}

MS_WASM_EXPORT double ms_fem3d_max_mises_mpa() {
  return g_fem3d ? g_fem3d_sum.max_von_mises_mpa : 0.0;
}

MS_WASM_EXPORT double ms_fem3d_max_phase_field() {
  return g_fem3d ? g_fem3d_sum.max_phase_field_d : 0.0;
}

MS_WASM_EXPORT double ms_fem3d_min_sf() {
  return g_fem3d ? g_fem3d_sum.min_safety_factor : 100.0;
}

MS_WASM_EXPORT int ms_fem3d_pcg_iters() {
  return g_fem3d ? g_fem3d_sum.total_pcg_iters : 0;
}

MS_WASM_EXPORT int ms_fem3d_cracked_count() {
  return g_fem3d ? static_cast<int>(g_fem3d_sum.cracked_elements) : 0;
}

MS_WASM_EXPORT int ms_fem3d_copy_elements(float* out_buf, int max_elems, double disp_exag) {
  if (!g_fem3d || out_buf == nullptr || max_elems <= 0) return 0;
  return static_cast<int>(g_fem3d->packElementsForRender(out_buf, static_cast<std::size_t>(max_elems), disp_exag));
}

MS_WASM_EXPORT int ms_mpm3d_init(
    const char* preset_id,
    double impact_vel_m_s,
    double obliquity_deg) {
  ms::Mpm3DConfig cfg;
  cfg.preset = (preset_id != nullptr)
      ? ms::parseMpm3DPreset(preset_id)
      : ms::Mpm3DPreset::Armor3DPerforation;
  cfg.impact_velocity_m_s = std::clamp(impact_vel_m_s, 150.0, 2400.0);
  cfg.obliquity_deg = std::clamp(obliquity_deg, 0.0, 65.0);
  g_mpm3d = std::make_unique<ms::MlsMpm3DContinuumSolver>(cfg);
  g_mpm3d_sum = g_mpm3d->step(2.0e-6);
  return static_cast<int>(g_mpm3d->particles().size());
}

MS_WASM_EXPORT double ms_mpm3d_step_us(double dt_us) {
  if (!g_mpm3d) return 0.0;
  g_mpm3d_sum = g_mpm3d->step(std::max(0.5, dt_us) * 1.0e-6);
  return g_mpm3d_sum.peak_pressure_gpa;
}

MS_WASM_EXPORT double ms_mpm3d_time_us() {
  return g_mpm3d ? g_mpm3d_sum.time_us : 0.0;
}

MS_WASM_EXPORT double ms_mpm3d_peak_temp_k() {
  return g_mpm3d ? g_mpm3d_sum.peak_temperature_k : 293.15;
}

MS_WASM_EXPORT double ms_mpm3d_radial_spread_mm() {
  return g_mpm3d ? g_mpm3d_sum.max_radial_spread_mm : 0.0;
}

MS_WASM_EXPORT int ms_mpm3d_damaged_count() {
  return g_mpm3d ? static_cast<int>(g_mpm3d_sum.damaged_particles) : 0;
}

MS_WASM_EXPORT int ms_mpm3d_spall_count() {
  return g_mpm3d ? static_cast<int>(g_mpm3d_sum.spall_3d_fragments) : 0;
}

MS_WASM_EXPORT int ms_mpm3d_copy_particles(float* out_buf, int max_particles) {
  if (!g_mpm3d || out_buf == nullptr || max_particles <= 0) return 0;
  return static_cast<int>(g_mpm3d->packParticlesForRender(out_buf, static_cast<std::size_t>(max_particles)));
}

MS_WASM_EXPORT int ms_blast_fsi_init(const char* preset_id, double tnt_kg, double wall_strength) {
  ms::BlastFsiConfig cfg;
  cfg.preset = (preset_id != nullptr)
      ? ms::parseBlastFsiPreset(preset_id)
      : ms::BlastFsiPreset::UrbanBuildingBlast;
  cfg.charge_mass_tnt_kg = std::clamp(tnt_kg, 0.5, 2000.0);
  cfg.wall_strength_scale = std::clamp(wall_strength, 0.2, 5.0);
  g_blast_fsi = std::make_unique<ms::BlastEulerFsiSolver>(cfg);
  g_blast_fsi_sum = g_blast_fsi->lastSummary();
  return g_blast_fsi->nx() * g_blast_fsi->ny();
}

MS_WASM_EXPORT double ms_blast_fsi_step_ms(double dt_ms) {
  if (!g_blast_fsi) return 0.0;
  g_blast_fsi_sum = g_blast_fsi->step(std::max(0.02, dt_ms) * 1.0e-3);
  return g_blast_fsi_sum.peak_overpressure_kpa;
}

MS_WASM_EXPORT double ms_blast_fsi_time_ms() { return g_blast_fsi ? g_blast_fsi_sum.time_ms : 0.0; }
MS_WASM_EXPORT double ms_blast_fsi_max_reflected_kpa() { return g_blast_fsi ? g_blast_fsi_sum.max_reflected_kpa : 0.0; }
MS_WASM_EXPORT double ms_blast_fsi_max_mach() { return g_blast_fsi ? g_blast_fsi_sum.max_mach_number : 0.0; }
MS_WASM_EXPORT double ms_blast_fsi_peak_impulse() { return g_blast_fsi ? g_blast_fsi_sum.peak_impulse_kpa_ms : 0.0; }
MS_WASM_EXPORT int ms_blast_fsi_breached_panels() { return g_blast_fsi ? static_cast<int>(g_blast_fsi_sum.breached_panels) : 0; }
MS_WASM_EXPORT int ms_blast_fsi_nx() { return g_blast_fsi ? g_blast_fsi->nx() : 0; }
MS_WASM_EXPORT int ms_blast_fsi_ny() { return g_blast_fsi ? g_blast_fsi->ny() : 0; }

MS_WASM_EXPORT int ms_blast_fsi_copy_field(float* out_buf, int max_cells) {
  if (!g_blast_fsi || out_buf == nullptr || max_cells <= 0) return 0;
  return static_cast<int>(g_blast_fsi->packFieldForRender(out_buf, static_cast<std::size_t>(max_cells)));
}

MS_WASM_EXPORT int ms_maxwell3d_init(
    const char* preset_id,
    double current_ka,
    double freq_khz,
    double guide_bz_mt) {
  ms::Maxwell3DConfig cfg;
  cfg.preset = (preset_id != nullptr)
      ? ms::parseMaxwell3DPreset(preset_id)
      : ms::Maxwell3DPreset::InductionBilletHeating;
  cfg.drive_current_ka = std::clamp(current_ka, 1.0, 2000.0);
  cfg.frequency_khz = std::clamp(freq_khz, 1.0, 400.0);
  cfg.guide_bz_mt = std::clamp(guide_bz_mt, 0.0, 250.0);
  g_maxwell3d = std::make_unique<ms::Maxwell3DPicInductionSolver>(cfg);
  g_maxwell3d_sum = g_maxwell3d->step(4, 0.02);
  return g_maxwell3d->nx() * g_maxwell3d->ny() * g_maxwell3d->nz();
}

MS_WASM_EXPORT double ms_maxwell3d_step(int yee_steps, double macro_dt_s) {
  if (!g_maxwell3d) return 0.0;
  g_maxwell3d_sum = g_maxwell3d->step(yee_steps, macro_dt_s);
  return g_maxwell3d_sum.peak_billet_temp_k;
}

MS_WASM_EXPORT double ms_maxwell3d_max_e() { return g_maxwell3d ? g_maxwell3d_sum.max_e_field_v_m : 0.0; }
MS_WASM_EXPORT double ms_maxwell3d_max_b() { return g_maxwell3d ? g_maxwell3d_sum.max_b_field_t : 0.0; }
MS_WASM_EXPORT double ms_maxwell3d_skin_depth_mm() { return g_maxwell3d ? g_maxwell3d_sum.skin_depth_mm : 0.0; }
MS_WASM_EXPORT int ms_maxwell3d_molten_voxels() { return g_maxwell3d ? static_cast<int>(g_maxwell3d_sum.molten_voxels) : 0; }
MS_WASM_EXPORT double ms_maxwell3d_lorentz_kn() { return g_maxwell3d ? g_maxwell3d_sum.lorentz_force_kn : 0.0; }
MS_WASM_EXPORT double ms_maxwell3d_armature_v() { return g_maxwell3d ? g_maxwell3d_sum.armature_speed_m_s : 0.0; }
MS_WASM_EXPORT double ms_maxwell3d_pic_deflect_mm() { return g_maxwell3d ? g_maxwell3d_sum.pic_beam_deflection_mm : 0.0; }

MS_WASM_EXPORT int ms_maxwell3d_copy_state(float* out_buf, int max_items) {
  if (!g_maxwell3d || out_buf == nullptr || max_items <= 0) return 0;
  return static_cast<int>(g_maxwell3d->packStateForRender(out_buf, static_cast<std::size_t>(max_items)));
}

MS_WASM_EXPORT int ms_atom_md3d_init(const char* potential_id, double target_temp_k, int pre_notched) {
  ms::AtomisticMd3DConfig cfg;
  cfg.potential = (potential_id != nullptr)
      ? ms::parseAtomisticPotential(potential_id)
      : ms::AtomisticPotentialKind::EamFinnisSinclairFe;
  cfg.target_temp_k = std::clamp(target_temp_k, 50.0, 2000.0);
  cfg.pre_notched = (pre_notched != 0);
  g_atom_md3d = std::make_unique<ms::AtomisticMd3DSolver>(cfg);
  g_atom_md3d_sum = g_atom_md3d->step(8, 0.0);
  return static_cast<int>(g_atom_md3d->atoms().size());
}

MS_WASM_EXPORT double ms_atom_md3d_step(int n_steps, double strain_inc) {
  if (!g_atom_md3d) return 0.0;
  g_atom_md3d_sum = g_atom_md3d->step(n_steps, strain_inc);
  return g_atom_md3d_sum.virial_stress_xx_gpa;
}

MS_WASM_EXPORT double ms_atom_md3d_temp_k() { return g_atom_md3d ? g_atom_md3d_sum.temperature_k : 300.0; }
MS_WASM_EXPORT double ms_atom_md3d_youngs_gpa() { return g_atom_md3d ? g_atom_md3d_sum.measured_youngs_gpa : 0.0; }
MS_WASM_EXPORT double ms_atom_md3d_peak_gpa() { return g_atom_md3d ? g_atom_md3d_sum.peak_cohesive_stress_gpa : 0.0; }
MS_WASM_EXPORT double ms_atom_md3d_gc_jm2() { return g_atom_md3d ? g_atom_md3d_sum.fracture_energy_gc_j_m2 : 0.0; }
MS_WASM_EXPORT double ms_atom_md3d_strain() { return g_atom_md3d ? g_atom_md3d_sum.applied_strain_xx : 0.0; }

MS_WASM_EXPORT int ms_atom_md3d_copy_atoms(float* out_buf, int max_atoms) {
  if (!g_atom_md3d || out_buf == nullptr || max_atoms <= 0) return 0;
  return static_cast<int>(g_atom_md3d->packAtomsForRender(out_buf, static_cast<std::size_t>(max_atoms)));
}

MS_WASM_EXPORT double ms_cpfem3d_solve(const char* potential_id, double strain_xx) {
  const auto pot = (potential_id != nullptr)
      ? ms::parseAtomisticPotential(potential_id)
      : ms::AtomisticPotentialKind::EamFinnisSinclairFe;
  ms::FftCpfem3DConfig cfg;
  cfg.grid_n = 8;
  cfg.grain_count = 12;
  cfg.applied_strain_xx = std::clamp(strain_xx, 0.005, 0.12);
  if (pot == ms::AtomisticPotentialKind::EamFinnisSinclairAl) {
    cfg.c11_gpa = 107.3; cfg.c12_gpa = 60.8; cfg.c44_gpa = 28.3; cfg.crss_tau0_mpa = 108.0;
  } else if (pot == ms::AtomisticPotentialKind::EamFinnisSinclairCu) {
    cfg.c11_gpa = 168.4; cfg.c12_gpa = 121.4; cfg.c44_gpa = 75.4; cfg.crss_tau0_mpa = 78.0;
  } else if (pot == ms::AtomisticPotentialKind::TersoffCovalentSiC) {
    cfg.c11_gpa = 390.0; cfg.c12_gpa = 142.0; cfg.c44_gpa = 256.0; cfg.crss_tau0_mpa = 1250.0;
  }
  g_cpfem3d = std::make_unique<ms::FftCpfemPolycrystal3DSolver>(cfg);
  g_cpfem3d_sum = g_cpfem3d->solveHomogenization();
  return g_cpfem3d_sum.homogenized_yield_mpa;
}

MS_WASM_EXPORT double ms_cpfem3d_youngs_gpa() { return g_cpfem3d ? g_cpfem3d_sum.homogenized_youngs_gpa : 0.0; }
MS_WASM_EXPORT double ms_cpfem3d_peak_mises_mpa() { return g_cpfem3d ? g_cpfem3d_sum.peak_local_mises_mpa : 0.0; }
MS_WASM_EXPORT double ms_cpfem3d_hetero_ratio() { return g_cpfem3d ? g_cpfem3d_sum.stress_heterogeneity_ratio : 1.0; }
MS_WASM_EXPORT double ms_cpfem3d_taylor_m() { return g_cpfem3d ? g_cpfem3d_sum.effective_taylor_factor : 3.06; }
MS_WASM_EXPORT double ms_cpfem3d_fft_res() { return g_cpfem3d ? g_cpfem3d_sum.fft_equilibrium_residual : 0.0; }

MS_WASM_EXPORT int ms_cpfem3d_copy_voxels(float* out_buf, int max_voxels) {
  if (!g_cpfem3d || out_buf == nullptr || max_voxels <= 0) return 0;
  return static_cast<int>(g_cpfem3d->packVoxelsForRender(out_buf, static_cast<std::size_t>(max_voxels)));
}

MS_WASM_EXPORT double ms_multiphysics_eval_error(
    const char* material_id,
    double em_power_w,
    double mech_load_mpa) {
  const auto* mat = ms::findSeedMaterial((material_id != nullptr) ? material_id : "steel_4340_drivetrain");
  if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return -1.0;
  ms::UnifiedMultiphysicsConfig cfg;
  cfg.em_power_w = std::clamp(em_power_w, 50.0, 12000.0);
  cfg.mechanical_load_mpa = std::clamp(mech_load_mpa, 10.0, 1200.0);
  g_mp_err_report = ms::evaluateMultiphysicsErrorBounds(*mat, cfg);
  return g_mp_err_report.max_combined_error_pct;
}

MS_WASM_EXPORT double ms_multiphysics_rt_temp_k() { return g_mp_err_report.realtime_state.peak_temp_k; }
MS_WASM_EXPORT double ms_multiphysics_hp_temp_k() { return g_mp_err_report.precision_state.peak_temp_k; }
MS_WASM_EXPORT double ms_multiphysics_rich_temp_k() { return g_mp_err_report.richardson_extrapolated_temp_k; }
MS_WASM_EXPORT double ms_multiphysics_hp_mises_mpa() { return g_mp_err_report.precision_state.max_von_mises_mpa; }
MS_WASM_EXPORT double ms_multiphysics_hp_damage() { return g_mp_err_report.precision_state.max_damage; }

// --- 3D Water / Ice / Steam Hydrodynamics ---
MS_WASM_EXPORT int ms_water3d_init(const char* preset_id, double base_temp_k) {
  ms::Fluid3DConfig cfg;
  cfg.preset = (preset_id != nullptr) ? ms::parseFluid3DPreset(preset_id) : ms::Fluid3DPreset::DamBreakPillar3D;
  cfg.base_heater_temp_k = std::clamp(base_temp_k, 180.0, 650.0);
  g_water3d = std::make_unique<ms::Fluid3DPhaseSolver>(cfg);
  g_water3d_sum = g_water3d->lastSummary();
  return g_water3d_sum.particle_count;
}
MS_WASM_EXPORT double ms_water3d_step(double dt_s) {
  if (!g_water3d) return 0.0;
  g_water3d_sum = g_water3d->step(dt_s);
  return g_water3d_sum.peak_speed_m_s;
}
MS_WASM_EXPORT double ms_water3d_pier_force_n() { return g_water3d ? g_water3d_sum.obstacle_impact_force_n : 0.0; }
MS_WASM_EXPORT int ms_water3d_ice_count() { return g_water3d ? g_water3d_sum.ice_count : 0; }
MS_WASM_EXPORT int ms_water3d_steam_count() { return g_water3d ? g_water3d_sum.steam_count : 0; }
MS_WASM_EXPORT double ms_water3d_mean_temp_k() { return g_water3d ? g_water3d_sum.mean_temp_k : 293.15; }

// --- Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Combustion ---
MS_WASM_EXPORT int ms_blast3d_init(const char* preset_id, double tnt_kg, double wall_str) {
  ms::Blast3DConfig cfg;
  cfg.preset = (preset_id != nullptr) ? ms::parseBlast3DPreset(preset_id) : ms::Blast3DPreset::Urban3DDetonation;
  cfg.charge_tnt_kg = std::clamp(tnt_kg, 1.0, 5000.0);
  cfg.wall_strength_scale = std::clamp(wall_str, 0.2, 5.0);
  g_blast3d = std::make_unique<ms::Blast3DCombustionSolver>(cfg);
  g_blast3d_sum = g_blast3d->lastSummary();
  return g_blast3d_sum.cell_count;
}
MS_WASM_EXPORT double ms_blast3d_step_ms(double dt_ms) {
  if (!g_blast3d) return 0.0;
  g_blast3d_sum = g_blast3d->step(std::max(0.05, dt_ms) * 1e-3);
  return g_blast3d_sum.peak_overpressure_kpa;
}
MS_WASM_EXPORT double ms_blast3d_comb_mj() { return g_blast3d ? g_blast3d_sum.combustion_energy_mj : 0.0; }
MS_WASM_EXPORT double ms_blast3d_peak_temp_k() { return g_blast3d ? g_blast3d_sum.peak_temp_k : 293.15; }
MS_WASM_EXPORT int ms_blast3d_breached() { return g_blast3d ? g_blast3d_sum.breached_panels : 0; }

// --- 3D World Builder Structural Evaluator ---
MS_WASM_EXPORT int ms_builder_init(const char* template_id, double top_load_kpa, double seismic_g) {
  g_builder = std::make_unique<ms::SceneBuilderPhysics>();
  if (template_id != nullptr) g_builder->loadTemplate(template_id);
  g_builder->setLoads(top_load_kpa, seismic_g);
  g_builder_sum = g_builder->stepPhysics(0.016);
  return g_builder_sum.element_count;
}
MS_WASM_EXPORT double ms_builder_min_sf() { return g_builder ? g_builder_sum.min_safety_factor : 100.0; }
MS_WASM_EXPORT int ms_builder_failed() { return g_builder ? g_builder_sum.failed_count : 0; }

// --- ParaView Legacy VTK 4.2 Export ---
MS_WASM_EXPORT const char* ms_export_vtk_solver(const char* solver_id) {
  const std::string_view sid = (solver_id != nullptr) ? std::string_view(solver_id) : "fem3d";
  if (sid == "fem3d" && g_fem3d) g_last_vtk_export = ms::VtkExporter::exportFem3D(*g_fem3d);
  else if (sid == "mpm3d" && g_mpm3d) g_last_vtk_export = ms::VtkExporter::exportMpm3D(*g_mpm3d);
  else if (sid == "water3d" && g_water3d) g_last_vtk_export = ms::VtkExporter::exportFluid3D(*g_water3d);
  else if (sid == "blast3d" && g_blast3d) g_last_vtk_export = ms::VtkExporter::exportBlast3D(*g_blast3d);
  else if (sid == "builder" && g_builder) g_last_vtk_export = ms::VtkExporter::exportBuilder3D(*g_builder);
  else if (sid == "assembly" && g_assembly) g_last_vtk_export = ms::VtkExporter::exportAssembly3D(*g_assembly);
  else if (sid == "cohesive3d" && g_cohesive3d) g_last_vtk_export = ms::VtkExporter::exportCohesiveFracture3D(*g_cohesive3d);
  else if (sid == "tet10" && g_tet10) g_last_vtk_export = ms::VtkExporter::exportTet10Contact3D(*g_tet10);
  else if (sid == "he_frag" && g_bal_v2) g_last_vtk_export = ms::VtkExporter::exportHeFrag3D(*g_bal_v2);
  else g_last_vtk_export.clear();
  return g_last_vtk_export.c_str();
}

// --- Multi-Part 3D Assembly & Bolt/Weld Contact Bridge ---
MS_WASM_EXPORT int ms_assembly_init(const char* preset_id, double load_kn, double bolt_scale, double weld_scale) {
  g_assembly = std::make_unique<ms::AssemblyContactSolver>();
  if (preset_id != nullptr) g_assembly->loadPreset(preset_id);
  g_assembly->setBoltPreloadScale(bolt_scale);
  g_assembly->setWeldThroatScale(weld_scale);
  g_assembly->setPrimaryLoad(0.0, -std::clamp(load_kn, 1.0, 400.0) * 1000.0, 0.2 * load_kn * 1000.0);
  g_assembly_sum = g_assembly->evaluateContacts();
  return g_assembly_sum.joint_count;
}
MS_WASM_EXPORT double ms_assembly_min_joint_sf() { return g_assembly ? g_assembly_sum.min_joint_sf : 100.0; }
MS_WASM_EXPORT int ms_assembly_slipped_joints() { return g_assembly ? g_assembly_sum.slipped_joints : 0; }
MS_WASM_EXPORT int ms_assembly_failed_joints() { return g_assembly ? g_assembly_sum.failed_joints : 0; }
MS_WASM_EXPORT double ms_assembly_compile_fem3d_mises() {
  if (!g_assembly) return 0.0;
  auto fem = g_assembly->compileAndSolveFem3D(10, true);
  g_assembly_sum = g_assembly->lastSummary();
  if (fem) g_fem3d = std::move(fem);
  return g_assembly_sum.fem_max_mises_mpa;
}

// --- 3D Cohesive Zone / XFEM Fracture & Colliding Fragments Bridge ---
MS_WASM_EXPORT int ms_cohesive3d_init(const char* preset_id, double energy_scale, double friction_mu) {
  ms::CohesiveFracture3DConfig cfg;
  cfg.preset = (preset_id != nullptr) ? ms::parseCohesiveFracturePreset3D(preset_id) : ms::CohesiveFracturePreset3D::NotchedConcreteBeam;
  cfg.impact_energy_scale = std::clamp(energy_scale, 0.2, 3.0);
  cfg.friction_mu = std::clamp(friction_mu, 0.05, 1.2);
  g_cohesive3d = std::make_unique<ms::CohesiveFracture3DSolver>(cfg);
  g_cohesive3d_sum = g_cohesive3d->lastSummary();
  return g_cohesive3d_sum.fragment_count;
}
MS_WASM_EXPORT int ms_cohesive3d_step(double dt_s) {
  if (!g_cohesive3d) return 0;
  g_cohesive3d_sum = g_cohesive3d->step(dt_s);
  return g_cohesive3d_sum.broken_interfaces;
}
MS_WASM_EXPORT int ms_cohesive3d_detached() { return g_cohesive3d ? g_cohesive3d_sum.detached_fragments : 0; }
MS_WASM_EXPORT int ms_cohesive3d_clusters() { return g_cohesive3d ? g_cohesive3d_sum.connected_clusters : 1; }
MS_WASM_EXPORT double ms_cohesive3d_crack_area_cm2() { return g_cohesive3d ? g_cohesive3d_sum.crack_area_cm2 : 0.0; }

// --- Wave #2: Unstructured 3D Tet10 Contact FEM + Friction ---
MS_WASM_EXPORT double ms_tet10_solve(const char* preset_id, double load_n, double friction_mu) {
  const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0.0;
  ms::Tet10ContactConfig cfg{};
  cfg.preset = preset_id ? ms::parseTet10ContactPreset(preset_id) : ms::Tet10ContactPreset::GearMeshContact;
  cfg.applied_load_n = std::clamp(load_n, 500.0, 250000.0);
  cfg.friction_mu = std::clamp(friction_mu, 0.02, 0.9);
  g_tet10 = std::make_unique<ms::Tet10ContactFemSolver>(*mat, cfg);
  g_tet10_sum = g_tet10->solve();
  return g_tet10_sum.peak_hertz_pressure_mpa;
}
MS_WASM_EXPORT int ms_tet10_active_contacts() { return g_tet10_sum.active_contacts; }
MS_WASM_EXPORT double ms_tet10_max_vm_mpa() { return g_tet10_sum.max_von_mises_mpa; }

// --- Wave #3: Ballistics & Armor Lab 2.0 (HEAT Jet & HE-FRAG) ---
MS_WASM_EXPORT double ms_ballistics_v2_eval(const char* mode_id, double caliber_mm, double cone_deg, int era_on) {
  ms::BallisticsV2Config cfg{};
  cfg.mode = mode_id ? ms::parseOrdnanceModeV2(mode_id) : ms::OrdnanceModeV2::HeatShapedCharge;
  cfg.caliber_mm = std::clamp(caliber_mm, 30.0, 200.0);
  cfg.cone_half_angle_deg = std::clamp(cone_deg, 15.0, 40.0);
  cfg.enable_era_blocks = (era_on != 0);
  g_bal_v2 = std::make_unique<ms::BallisticsV2HeatHeFragSolver>(cfg);
  g_bal_v2_sum = g_bal_v2->step(12.0);
  return (cfg.mode == ms::OrdnanceModeV2::HeFragWarhead) ? g_bal_v2_sum.gurney_vel_m_s : g_bal_v2_sum.rha_penetration_mm;
}
MS_WASM_EXPORT double ms_ballistics_v2_jet_vel() { return g_bal_v2_sum.jet_tip_vel_m_s; }
MS_WASM_EXPORT int ms_ballistics_v2_frag_count() { return g_bal_v2_sum.fragment_count; }

// --- Wave #4: Multiaxial Fatigue, Paris-Erdogan Crack, Creep & Corrosion ---
MS_WASM_EXPORT double ms_fatigue_eval(const char* preset_id, double sigma_a_mpa, double temp_k, double corr_years) {
  const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0.0;
  ms::FatigueCreepConfig cfg{};
  cfg.preset = preset_id ? ms::parseFatigueCreepPreset(preset_id) : ms::FatigueCreepPreset::GearToothFatigue;
  cfg.cyclic_stress_mpa = std::clamp(sigma_a_mpa, 20.0, 800.0);
  cfg.temperature_k = std::clamp(temp_k, 250.0, 1250.0);
  cfg.corrosion_years = std::clamp(corr_years, 0.0, 60.0);
  ms::FatigueCreepCorrosionSolver sol(*mat, cfg);
  g_fatigue_sum = sol.evaluate();
  return g_fatigue_sum.total_life_cycles;
}
MS_WASM_EXPORT double ms_fatigue_crit_crack_mm() { return g_fatigue_sum.critical_crack_mm; }

// --- Wave #5: Thin Shells, Cosserat Wire Ropes & 8-Ply CFRP Laminate ---
MS_WASM_EXPORT double ms_shells_eval(const char* mode_id, double load_n, double twist_or_heat) {
  ms::ShellRopeCompositeConfig cfg{};
  cfg.mode = mode_id ? ms::parseShellRopeCompositeMode(mode_id) : ms::ShellRopeCompositeMode::CfrpHashinDelamination;
  cfg.load_n = std::clamp(load_n, 10.0, 250000.0);
  cfg.twist_or_heat = twist_or_heat;
  ms::ShellsRopesCompositesSolver sol(cfg);
  g_shells_sum = sol.step(0.05);
  return (cfg.mode == ms::ShellRopeCompositeMode::CfrpHashinDelamination)
      ? g_shells_sum.max_hashin_fiber
      : g_shells_sum.rope_peak_tension_kn;
}

// --- Wave #6: Relativistic Boris Cyclotron/Magnetron, Li-Ion Runaway & PCB BGA ---
MS_WASM_EXPORT double ms_em_device_eval(const char* mode_id, double field_b, double abuse_k) {
  ms::EmDeviceConfig cfg{};
  cfg.mode = mode_id ? ms::parseEmDeviceMode(mode_id) : ms::EmDeviceMode::RelativisticCyclotron;
  cfg.field_b_tesla = std::clamp(field_b, 0.1, 8.0);
  cfg.ambient_or_abuse_k = std::clamp(abuse_k, 290.0, 600.0);
  ms::EmDevicesBatteryBgaSolver sol(cfg);
  g_em_dev_sum = sol.step(1.5);
  if (cfg.mode == ms::EmDeviceMode::LiIonThermalRunaway) return g_em_dev_sum.battery_core_temp_k;
  if (cfg.mode == ms::EmDeviceMode::PcbBgaSolderFatigue) return g_em_dev_sum.bga_min_life_cycles;
  return g_em_dev_sum.final_energy_mev;
}

// --- Wave #7: SLM Keyhole Laser Printing, Sheet FLD & 5-Axis Tool Wear ---
MS_WASM_EXPORT double ms_slm_forming_eval(const char* mode_id, double p1, double p2) {
  const auto* mat = ms::findSeedMaterial("ti_6al_4v");
  if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0.0;
  ms::ManufacturingV2Config cfg{};
  cfg.mode = mode_id ? ms::parseManufacturingV2Mode(mode_id) : ms::ManufacturingV2Mode::SlmLaserKeyhole;
  if (cfg.mode == ms::ManufacturingV2Mode::SlmLaserKeyhole) {
    cfg.laser_power_w = std::clamp(p1, 50.0, 1500.0);
    cfg.scan_speed_mm_s = std::clamp(p2, 100.0, 3500.0);
  } else if (cfg.mode == ms::ManufacturingV2Mode::SheetDeepDrawFld) {
    cfg.punch_stroke_mm = std::clamp(p1, 5.0, 60.0);
    cfg.blank_holder_kn = std::clamp(p2, 5.0, 200.0);
  } else {
    cfg.cutting_speed_m_min = std::clamp(p1, 30.0, 500.0);
    cfg.machining_minutes = std::clamp(p2, 1.0, 180.0);
  }
  ms::ManufacturingSlmFormingSolver sol(*mat, cfg);
  g_slm_sum = sol.step(0.05);
  if (cfg.mode == ms::ManufacturingV2Mode::SheetDeepDrawFld) return g_slm_sum.max_fld_ratio;
  if (cfg.mode == ms::ManufacturingV2Mode::FiveAxisToolWearChip) return g_slm_sum.flank_wear_vb_mm;
  return g_slm_sum.keyhole_depth_um;
}

// --- Wave #9: Quantum Slater-Koster Elastic Tensor & CALPHAD Quench Bridge ---
MS_WASM_EXPORT double ms_quantum_calphad_solve(const char* mode_id, const char* crystal_id, double carbon_wt, double quench_h) {
  ms::QuantumCalphadConfig cfg{};
  cfg.mode = mode_id ? ms::parseQuantumCalphadMode(mode_id) : ms::QuantumCalphadMode::SlaterKosterCrystal;
  cfg.crystal = crystal_id ? ms::parseCrystalSystemSpec(crystal_id) : ms::CrystalSystemSpec::BccIron;
  cfg.carbon_wt_pct = std::clamp(carbon_wt, 0.15, 1.10);
  cfg.quench_h_w_m2k = std::clamp(quench_h, 50.0, 8000.0);
  ms::QuantumDftbCalphadSolver sol(cfg);
  g_qcal_sum = sol.solve();
  return (cfg.mode == ms::QuantumCalphadMode::CalphadSteelQuench)
      ? g_qcal_sum.surface_hrc
      : g_qcal_sum.youngs_e_vrh_gpa;
}

// --- Wave #10: Built-In Experimental Verification & Validation (V&V) Proof Suite ---
MS_WASM_EXPORT const char* ms_run_vv_benchmarks_json() {
  const auto suite = ms::runExperimentalVvSuite();
  g_last_vv_json = ms::formatVvReportJson(suite);
  g_last_vv_md = ms::formatVvReportMarkdown(suite);
  return g_last_vv_json.c_str();
}
MS_WASM_EXPORT const char* ms_export_vv_markdown() {
  if (g_last_vv_md.empty()) {
    const auto suite = ms::runExperimentalVvSuite();
    g_last_vv_md = ms::formatVvReportMarkdown(suite);
  }
  return g_last_vv_md.c_str();
}
MS_WASM_EXPORT int ms_vv_all_passed() {
  const auto suite = ms::runExperimentalVvSuite();
  g_last_vv_json = ms::formatVvReportJson(suite);
  g_last_vv_md = ms::formatVvReportMarkdown(suite);
  return suite.all_passed ? 1 : 0;
}

// --- Material Simulator 3.0 Bridges (#2..#10) ---
MS_WASM_EXPORT double ms_auto_studio_eval(const char* preset_id, double torque_or_boost, double rpm, double oil) {
  ms::AutomotiveStudioConfig cfg{};
  cfg.preset = preset_id ? ms::parseAutomotiveStudioPreset(preset_id) : ms::AutomotiveStudioPreset::DiffBevelGearbox;
  cfg.torque_or_boost = torque_or_boost;
  cfg.rpm = rpm;
  cfg.oil_health = oil;
  ms::AutomotiveStudioSolver sol(cfg);
  return sol.step(0.02).min_safety_factor;
}

MS_WASM_EXPORT double ms_topo_simp_eval(const char* mode_id, double vol_frac, double pga_g) {
  ms::ArchTopoSeismicConfig cfg{};
  cfg.mode = mode_id ? ms::parseArchTopoSeismicMode(mode_id) : ms::ArchTopoSeismicMode::TopologyOpt3DSimp;
  cfg.target_vol_frac = vol_frac;
  cfg.seismic_pga_g = pga_g;
  ms::ArchTopoSeismicSolver sol(cfg);
  const auto s = sol.step(0.05);
  if (cfg.mode == ms::ArchTopoSeismicMode::TopologyOpt3DSimp) {
    g_last_stl_export = sol.exportTopologyStl();
    return s.stiffness_to_mass_gain;
  }
  if (cfg.mode == ms::ArchTopoSeismicMode::PileSoilLiquefaction) return s.liquefaction_fs;
  return s.max_drift_pct;
}
MS_WASM_EXPORT const char* ms_topo_export_stl() { return g_last_stl_export.c_str(); }

MS_WASM_EXPORT double ms_cad_tet_solve(const char* preset_id, double load_n, double delta_t_k) {
  const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0.0;
  ms::CadTetBenchConfig cfg{};
  cfg.preset = preset_id ? ms::parseCadBenchPartPreset(preset_id) : ms::CadBenchPartPreset::NotchedClevisLug;
  cfg.applied_load_n = load_n;
  cfg.delta_temp_k = delta_t_k;
  ms::CadTetMesherBench bench(*mat, cfg);
  const auto s = bench.solve();
  return s.converged ? s.max_von_mises_mpa : -1.0;
}

MS_WASM_EXPORT double ms_inverse_fit_r2(const char* task_id, double noise_pct) {
  ms::InverseCalibrationConfig cfg{};
  cfg.task = task_id ? ms::parseInverseFitTask(task_id) : ms::InverseFitTask::JohnsonCookTensileFit;
  cfg.measurement_noise_pct = noise_pct;
  ms::InverseCalibrationSolver sol(cfg);
  return sol.lastSummary().r_squared;
}

MS_WASM_EXPORT double ms_acoustics_ndt_eval(const char* mat_id, double flaw_depth_mm, double flaw_size_mm) {
  const auto* mat = ms::findSeedMaterial(mat_id ? mat_id : "steel_4340_drivetrain");
  if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!mat) return 0.0;
  ms::AcousticsNdtConfig cfg{};
  cfg.flaw_depth_mm = flaw_depth_mm;
  cfg.flaw_size_mm = flaw_size_mm;
  ms::AcousticsModalNdtSolver sol(*mat, cfg);
  g_last_modal_json = sol.modalSpectrumJson();
  return sol.lastSummary().detected_flaw_depth_mm;
}
MS_WASM_EXPORT const char* ms_acoustics_modal_json() { return g_last_modal_json.c_str(); }

MS_WASM_EXPORT double ms_crt_v2_eval(const char* mode_id, double p1, double p2) {
  ms::CrtV2DeviceConfig cfg{};
  cfg.mode = mode_id ? ms::parseCrtV2DeviceMode(mode_id) : ms::CrtV2DeviceMode::CrtTvFullRaster;
  if (cfg.mode == ms::CrtV2DeviceMode::CrtTvFullRaster) {
    cfg.anode_kv = p1;
    cfg.magnet_moment_am2 = p2;
  } else if (cfg.mode == ms::CrtV2DeviceMode::BldcMotorElectromag) {
    cfg.stator_current_a = p1;
    cfg.motor_rpm = p2;
  } else {
    cfg.cryo_temp_k = p1;
    cfg.track_field_t = p2;
  }
  ms::CrtV2DevicesSolver sol(cfg);
  const auto s = sol.step(0.02);
  if (cfg.mode == ms::CrtV2DeviceMode::BldcMotorElectromag) return s.em_torque_nm;
  if (cfg.mode == ms::CrtV2DeviceMode::SuperconductorMeissner) return s.levitation_gap_mm;
  return s.rgb_misconvergence_mm;
}

MS_WASM_EXPORT double ms_plasma_chem_eval(const char* mode_id, double p1) {
  ms::PlasmaChemistryConfig cfg{};
  cfg.mode = mode_id ? ms::parsePlasmaChemistryMode(mode_id) : ms::PlasmaChemistryMode::PlasmaArcLichtenberg;
  cfg.voltage_kv = p1;
  cfg.arc_current_a = p1 * 3.5;
  cfg.salinity_mol_l = std::clamp(p1 * 0.02, 0.05, 2.5);
  ms::PlasmaChemistrySolver sol(cfg);
  const auto s = sol.lastSummary();
  if (cfg.mode == ms::PlasmaChemistryMode::DetonationThermochemistry) return s.cj_velocity_m_s;
  if (cfg.mode == ms::PlasmaChemistryMode::GalvanicElectrochemistry) return s.anode_loss_mm_yr;
  return static_cast<double>(s.lichtenberg_branches);
}

MS_WASM_EXPORT double ms_quantum_v2_eval(const char* mode_id, double p1, double p2) {
  ms::QuantumV2Config cfg{};
  cfg.mode = mode_id ? ms::parseQuantumV2Mode(mode_id) : ms::QuantumV2Mode::DislocationDynamics3D;
  if (cfg.mode == ms::QuantumV2Mode::KohnShamDftScf) {
    cfg.atomic_z = static_cast<int>(std::clamp(p1, 2.0, 26.0));
    cfg.compression_ratio = std::clamp(p2, 0.75, 1.20);
  } else if (cfg.mode == ms::QuantumV2Mode::ReaxFfReactiveMd) {
    cfg.temperature_k = std::clamp(p1, 300.0, 3000.0);
  } else {
    cfg.applied_shear_mpa = std::clamp(p1, 20.0, 600.0);
    cfg.grain_size_um = std::clamp(p2, 1.0, 400.0);
  }
  ms::QuantumDftReaxffDddSolver sol(cfg);
  const auto s = sol.step(0.12);
  if (cfg.mode == ms::QuantumV2Mode::KohnShamDftScf) return s.total_energy_ha;
  if (cfg.mode == ms::QuantumV2Mode::ReaxFfReactiveMd) return static_cast<double>(s.intact_bonds);
  return s.hall_petch_yield_mpa;
}

// --- Material Simulator 4.0 Bridges (Tracks #1..#15 -> 79/79 C++26 Bridges) ---
MS_WASM_EXPORT double ms_tank_bal3_eval(const char* preset_id, double range_m, double yaw_deg, int era_on) {
  ms::TankBallisticsConfig cfg{};
  cfg.preset = preset_id ? ms::parseTankBallisticsPreset(preset_id) : ms::TankBallisticsPreset::MbtApfsdsGlacis;
  cfg.range_m = range_m;
  cfg.impact_yaw_deg = yaw_deg;
  cfg.era_enabled = (era_on != 0);
  ms::Ballistics3DTankSolver sol(cfg);
  return sol.step(0.6).rha_penetration_mm;
}

MS_WASM_EXPORT double ms_forming2_eval(const char* preset_id, double tonnage_t, double temp_c) {
  ms::FormingStudioConfig cfg{};
  cfg.preset = preset_id ? ms::parseFormingSpecimenPreset(preset_id) : ms::FormingSpecimenPreset::HoneycombAlCrush;
  cfg.press_tonnage_limit_t = tonnage_t;
  cfg.process_temp_c = temp_c;
  ms::FormingForgingStudioSolver sol(cfg);
  const auto s = sol.step(0.25);
  return (cfg.preset == ms::FormingSpecimenPreset::HoneycombAlCrush) ? s.plateau_stress_mpa : s.force_tons;
}

MS_WASM_EXPORT double ms_machining3_eval(const char* mode_id, double power_speed, double depth_angle) {
  ms::MachiningJoiningConfig cfg{};
  cfg.mode = mode_id ? ms::parseMachiningJoiningMode(mode_id) : ms::MachiningJoiningMode::SolderMeniscus;
  cfg.power_or_speed = power_speed;
  cfg.depth_or_angle = depth_angle;
  ms::MachiningJoiningV3Solver sol(cfg);
  const auto s = sol.step(0.2);
  if (cfg.mode == ms::MachiningJoiningMode::SolderMeniscus) return s.meniscus_height_mm;
  if (cfg.mode == ms::MachiningJoiningMode::TigWeldDistortion) return s.weld_penetration_mm;
  return s.cutting_force_n;
}

MS_WASM_EXPORT double ms_civil3_eval(const char* preset_id, double span_axle, double load_temp, double target_sf) {
  ms::CivilAsphaltV3Config cfg{};
  cfg.preset = preset_id ? ms::parseCivilAsphaltV3Preset(preset_id) : ms::CivilAsphaltV3Preset::BalconyRebarAutoSize;
  cfg.span_or_axle_val = span_axle;
  cfg.live_load_or_temp = load_temp;
  cfg.target_sf = target_sf;
  ms::CivilBuildingAsphaltV3Solver sol(cfg);
  return sol.step(0.2).achieved_sf;
}

MS_WASM_EXPORT double ms_auto2_eval(const char* preset_id, double speed_trq, double mass_kg, int mat_opt) {
  ms::AutoWorkshopV2Config cfg{};
  cfg.preset = preset_id ? ms::parseAutoWorkshopV2Preset(preset_id) : ms::AutoWorkshopV2Preset::BrakeDiscGlow850C;
  cfg.speed_or_torque = speed_trq;
  cfg.mass_or_decel = mass_kg;
  cfg.material_opt = mat_opt;
  ms::AutomotiveWorkshopV2Solver sol(cfg);
  ms::AutoWorkshopV2Summary s{};
  for (int k = 0; k < 90; ++k) s = sol.step(0.04);
  return (cfg.preset == ms::AutoWorkshopV2Preset::EuroNcapCrashRail) ? s.crush_distance_mm : s.peak_temp_c;
}

MS_WASM_EXPORT double ms_devices3_eval(const char* mode_id, double kv_ka, double thick_strike, int target_z) {
  ms::DevicesV3Config cfg{};
  cfg.mode = mode_id ? ms::parseDevicesV3Mode(mode_id) : ms::DevicesV3Mode::XrayRadiographyTube;
  cfg.kv_or_ka = kv_ka;
  cfg.thick_or_strike = thick_strike;
  cfg.target_z = target_z;
  ms::DevicesXrayCrt3Solver sol(cfg);
  const auto s = sol.step(0.05);
  if (cfg.mode == ms::DevicesV3Mode::BusbarShortCircuit) return s.lorentz_force_kn_m;
  if (cfg.mode == ms::DevicesV3Mode::CrtV3VacuumImplosion) return s.shard_peak_vel_m_s;
  return s.mu_linear_cm1;
}

MS_WASM_EXPORT double ms_soft_dem_eval(const char* mode_id, double moist_vel, double tens_mu) {
  ms::SoftMatterDemConfig cfg{};
  cfg.mode = mode_id ? ms::parseSoftMatterDemMode(mode_id) : ms::SoftMatterDemMode::KevlarBallisticWeave;
  cfg.moisture_or_vel = moist_vel;
  cfg.tension_or_mu = tens_mu;
  ms::SoftPaperTextileDemSolver sol(cfg);
  ms::SoftMatterDemSummary s{};
  for (int k = 0; k < 15; ++k) s = sol.step(0.04);
  if (cfg.mode == ms::SoftMatterDemMode::PaperOrigamiWetting) return s.wet_tensile_mpa;
  if (cfg.mode == ms::SoftMatterDemMode::GranularDem3D) return s.wall_pressure_kpa;
  return s.back_face_deflect_mm;
}

MS_WASM_EXPORT double ms_fsi_leiden_eval(const char* mode_id, double flow_temp, double wall_press) {
  ms::FsiLeidenfrostConfig cfg{};
  cfg.mode = mode_id ? ms::parseFsiLeidenfrostMode(mode_id) : ms::FsiLeidenfrostFlutterMode::WaterHammerCavitation;
  cfg.flow_or_temp = flow_temp;
  cfg.wall_or_press = wall_press;
  ms::FsiLeidenfrostFlutterSolver sol(cfg);
  const auto s = sol.step(0.15);
  if (cfg.mode == ms::FsiLeidenfrostFlutterMode::WaterHammerCavitation) return s.joukowsky_dp_mpa;
  if (cfg.mode == ms::FsiLeidenfrostFlutterMode::AeroelasticFlutter) return s.flutter_crit_m_s;
  return s.htc_w_m2k;
}

MS_WASM_EXPORT double ms_alloy_design_eval(const char* mode_id, double c_wt, double cr_ni, double cool_rate) {
  ms::AlloyChemV2Config cfg{};
  cfg.mode = mode_id ? ms::parseAlloyChemV2Mode(mode_id) : ms::AlloyChemV2Mode::AlloyDesignerCalphad;
  cfg.carbon_wt_pct = c_wt;
  cfg.cr_ni_wt_pct = cr_ni;
  cfg.cooling_rate_k_s = cool_rate;
  ms::AlloyDesignerChemV2Solver sol(cfg);
  const auto s = sol.lastSummary();
  if (cfg.mode == ms::AlloyChemV2Mode::HydrogenEmbrittlement) return s.kic_degraded_mpa_rtm;
  if (cfg.mode == ms::AlloyChemV2Mode::ConcreteHydrationCure) return s.core_temp_c;
  return s.hardness_hrc;
}

MS_WASM_EXPORT double ms_quantum3_eval(const char* mode_id, int orb_crys, double pka_kev, double dpa) {
  ms::QuantumV3Config cfg{};
  cfg.mode = mode_id ? ms::parseQuantumV3Mode(mode_id) : ms::QuantumV3Mode::Dft3DOrbitalsBands;
  cfg.orbital_or_crystal = orb_crys;
  cfg.pka_energy_kev = pka_kev;
  cfg.fluence_dpa = dpa;
  ms::QuantumV3RadiationSolver sol(cfg);
  const auto s = sol.step(0.1);
  if (cfg.mode == ms::QuantumV3Mode::NeutronCascade3D) return static_cast<double>(s.frenkel_pairs_nrt);
  return s.bcs_tc_k > 0.0 ? s.bcs_tc_k : s.exported_macro_e_gpa;
}

MS_WASM_EXPORT double ms_sandbox_ab_eval(const char* mat_a, const char* mat_b, const char* emitter_id, double intensity) {
  ms::UnifiedSandboxSensorsSolver sol;
  sol.setAbMaterials(mat_a ? mat_a : "steel_4340_drivetrain", mat_b ? mat_b : "ti_6al_4v");
  sol.setEmitter(emitter_id ? ms::parseSandboxEmitterKind(emitter_id) : ms::SandboxEmitterKind::HydraulicPress, intensity);
  ms::UnifiedSandboxSummary s{};
  for (int k = 0; k < 8; ++k) s = sol.step(0.05);
  g_last_sandbox_json = sol.sensorHistoryJson();
  return s.peak_stress_a_mpa;
}
MS_WASM_EXPORT const char* ms_sandbox_sensors_json() { return g_last_sandbox_json.c_str(); }

MS_WASM_EXPORT const char* ms_pareto_opt_json(double load_kn, double min_sf, double budget_usd) {
  const auto res = ms::GenerativeDesignOptimizer::optimize({load_kn, min_sf, budget_usd});
  g_last_pareto_json = ms::GenerativeDesignOptimizer::formatParetoJson(res);
  return g_last_pareto_json.c_str();
}

// --- Material Simulator 5.0 C++26 WASM Bridges (+14 bridges -> 93 total!) ---
MS_WASM_EXPORT double ms_afem2_eval(const char* preset_id, double load_kn, double target_err, double temp_c) {
  ms::AdaptiveFemV2Config c{};
  c.preset = preset_id ? ms::parseAdaptiveFemV2Preset(preset_id) : ms::AdaptiveFemV2Preset::GearToothContact;
  c.load_kn = load_kn; c.target_error_pct = target_err; c.temp_c = temp_c;
  ms::AdaptiveFemV2Solver sol(c);
  return sol.lastSummary().peak_contact_mpa > 1.0 ? sol.lastSummary().peak_contact_mpa : sol.lastSummary().peak_von_mises_mpa;
}
MS_WASM_EXPORT double ms_pf3d_eval(const char* mode_id, double load_mpa, double gc_j_m2) {
  ms::PhaseField3DConfig c{};
  c.mode = mode_id ? ms::parsePhaseField3DMode(mode_id) : ms::PhaseField3DMode::DynamicBranchingPlate;
  c.load_mpa = load_mpa; c.gc_j_m2 = gc_j_m2;
  ms::PhaseField3DXfemSolver sol(c);
  ms::PhaseField3DSummary s{};
  for (int k = 0; k < 6; ++k) s = sol.step(8.0);
  return s.crack_surface_cm2;
}
MS_WASM_EXPORT const char* ms_exact_job_json(double load_kn, double target_err_pct) {
  ms::ExactJobConfig c{"adaptive_fem_v2", "steel_4340_drivetrain", load_kn, target_err_pct, 6, 24};
  const auto res = ms::ExactJobReplayEngine::runExactJob(c);
  g_last_v5_buf = ms::ExactJobReplayEngine::exportMsJobJson(c, res);
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_cad_step_eval(const char* part_id, double load_kn) {
  ms::CadStepTetMesher m;
  return m.loadBuiltinPart(part_id ? part_id : "differential_carrier", load_kn, 4).peak_von_mises_mpa;
}
MS_WASM_EXPORT const char* ms_cad_export_vtu(const char* part_id, double load_kn) {
  ms::CadStepTetMesher m;
  (void)m.loadBuiltinPart(part_id ? part_id : "differential_carrier", load_kn, 4);
  g_last_v5_buf = m.exportParaViewVtuXml();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT const char* ms_cad_export_gltf(const char* part_id, double load_kn) {
  ms::CadStepTetMesher m;
  (void)m.loadBuiltinPart(part_id ? part_id : "differential_carrier", load_kn, 4);
  g_last_v5_buf = m.exportDeformedGltf2Json();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_cnc5_gcode_eval(int mat_idx, double rpm, double ap_mm, double feed) {
  ms::Cnc5AxisConfig c{}; c.material_idx = mat_idx; c.spindle_rpm = rpm; c.depth_ap_mm = ap_mm; c.feed_mm_min = feed;
  ms::Cnc5AxisGCodeSolver sol(c);
  return sol.step(0.1).cutting_force_n;
}
MS_WASM_EXPORT double ms_press3_eval(double tons, int punch, int preset) {
  ms::PressV3Config c{}; c.tonnage_limit_t = tons; c.punch_profile = punch; c.assembly_preset = preset;
  ms::PressMultilayerV3Solver sol(c);
  ms::PressV3Summary s{};
  for (int k = 0; k < 14; ++k) s = sol.step(0.05);
  return s.peak_ae_db;
}
MS_WASM_EXPORT double ms_devices4_eval(const char* mode_id, double drive, double load) {
  ms::WorkingDeviceV4Config c{};
  c.mode = mode_id ? ms::parseWorkingDeviceV4Mode(mode_id) : ms::WorkingDeviceV4Mode::IceCylinderCranktrain;
  c.drive_param = drive; c.load_param = load;
  ms::WorkingDevicesV4Solver sol(c);
  const auto s = sol.lastSummary();
  if (c.mode == ms::WorkingDeviceV4Mode::EmMotorRailgun) return s.lorentz_force_kn;
  if (c.mode == ms::WorkingDeviceV4Mode::TokamakTungstenDivertor) return s.plasma_beta_pct;
  if (c.mode == ms::WorkingDeviceV4Mode::CrtV4ShadowMaskScope) return s.mask_doming_um;
  return s.cyl_pressure_bar;
}
MS_WASM_EXPORT double ms_building_collapse_eval(const char* preset_id, double pga_g, double ov, double sat) {
  ms::BuildingCollapseConfig c{};
  c.preset = preset_id ? ms::parseBuildingCollapsePreset(preset_id) : ms::BuildingCollapsePreset::SkyscraperPancake;
  c.seismic_pga_g = pga_g; c.overload_factor = ov; c.soil_saturation = sat;
  ms::BuildingCollapseSoilSolver sol(c);
  ms::BuildingCollapseSummary s{};
  for (int k = 0; k < 12; ++k) s = sol.step(0.05);
  return s.pile_settlement_mm;
}
MS_WASM_EXPORT double ms_road3_eval(int veh, double load_kn, double temp_c, double moist) {
  ms::RoadPavementV3Config c{}; c.vehicle_kind = veh; c.axle_load_kn = load_kn; c.surface_temp_c = temp_c; c.subgrade_moisture = moist;
  ms::RoadPavementV3Solver sol(c);
  return (temp_c < -1.0) ? sol.lastSummary().frost_heave_mm : sol.lastSummary().rut_depth_mm;
}
MS_WASM_EXPORT double ms_bal4_eval(const char* ammo_id, double vel, double obliq, int pack) {
  ms::BallisticsV4Config c{};
  c.ammo = ammo_id ? ms::parseAmmoClassV4(ammo_id) : ms::AmmoClassV4::TandemHeatAtgm;
  c.impact_vel_m_s = vel; c.obliquity_deg = obliq; c.armor_pack_preset = pack;
  ms::BallisticsCompositeV4Solver sol(c);
  return (pack == 1 || c.ammo == ms::AmmoClassV4::NijRifleBodyArmor) ? sol.lastSummary().backface_bfs_mm : sol.lastSummary().penetration_rha_mm;
}
MS_WASM_EXPORT double ms_thermochem_eval(const char* mode_id, double p1, double p2) {
  ms::ThermoChemCeaConfig c{};
  c.mode = mode_id ? ms::parseThermoChemCeaMode(mode_id) : ms::ThermoChemCeaMode::CombustionDdtCea;
  c.equiv_or_temp = p1; c.fuel_or_cell = p2;
  ms::ThermoChemCeaSolver sol(c);
  const auto s = sol.step(0.05);
  if (c.mode == ms::ThermoChemCeaMode::WagnerOxidationScale) return s.oxide_scale_um;
  if (c.mode == ms::ThermoChemCeaMode::LiIonPackPropagation) return s.pack_peak_temp_k;
  return s.adiabatic_flame_k;
}
MS_WASM_EXPORT double ms_quantum_bio4_eval(const char* mode_id, int idx, double param) {
  ms::QuantumBioV4Config c{};
  c.mode = mode_id ? ms::parseQuantumBioV4Mode(mode_id) : ms::QuantumBioV4Mode::PlaneWaveDftPhonon;
  c.crystal_or_fluid = idx; c.temp_or_stretch = param;
  ms::QuantumDftPhononBioSolver sol(c);
  const auto s = sol.lastSummary();
  if (c.mode == ms::QuantumBioV4Mode::HgoBioSoftTissue) return s.hgo_stress_kpa;
  if (c.mode == ms::QuantumBioV4Mode::NonNewtonianCapillary) return s.apparent_visc_pa_s;
  return s.vrh_young_gpa;
}

// --- Multi-Type 3D Bridge Structural Mechanics Bridges (+3 bridges -> 96 total!) ---
MS_WASM_EXPORT double ms_bridge3d_eval(
    const char* type_id, const char* mat_id, const char* scen_id, double span_m, double load_tons) {
  ms::BridgeMechanicsConfig c{};
  c.type = type_id ? ms::parseBridgeArchType(type_id) : ms::BridgeArchType::WarrenTruss;
  c.material = mat_id ? ms::parseBridgeMaterialKind(mat_id) : ms::BridgeMaterialKind::StructuralSteel;
  c.scenario = scen_id ? ms::parseBridgeLoadScenario(scen_id) : ms::BridgeLoadScenario::MovingConvoy;
  c.span_m = span_m;
  c.live_load_tons = load_tons;
  ms::BridgeMechanics3DSolver sol(c);
  ms::BridgeMechanicsSummary s{};
  for (int k = 0; k < 12; ++k) s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  return s.max_deflection_mm;
}
MS_WASM_EXPORT const char* ms_bridge3d_status_json(
    const char* type_id, const char* mat_id, const char* scen_id, double span_m, double load_tons) {
  (void)ms_bridge3d_eval(type_id, mat_id, scen_id, span_m, load_tons);
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_bridge3d_euler_mpa(double e_gpa, double len_m, double r_gyr_m) {
  return ms::BridgeMechanics3DSolver::analyticalEulerBucklingMpa(e_gpa, len_m, r_gyr_m, 1.0);
}

// --- Material Simulator 6.0 C++26 WASM Bridges (+14 bridges -> 110 total!) ---
MS_WASM_EXPORT double ms_bridge3d_plastic_mp_knm(double b_m, double h_m, double sigma_y_mpa) {
  return ms::BridgeMechanics3DSolver::analyticalPlasticHingeMomentKnm(b_m, h_m, sigma_y_mpa);
}
MS_WASM_EXPORT const char* ms_bridge3d_custom_json(double span_m, int add_kind) {
  ms::BridgeMechanicsConfig c{};
  c.type = ms::BridgeArchType::CustomDesigner;
  c.span_m = span_m;
  ms::BridgeMechanics3DSolver sol(c);
  if (add_kind >= 0) (void)sol.addCustomReinforcement(add_kind);
  g_last_v5_buf = sol.exportBridgeJson();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_powertrain3d_eval(const char* mode_id, double torque_nm, double rpm, double oil_01) {
  ms::PowertrainCutawayConfig c{};
  c.mode = mode_id ? ms::parsePowertrainCutawayMode(mode_id) : ms::PowertrainCutawayMode::GearboxSpurHelical;
  c.torque_nm = torque_nm; c.rpm = rpm; c.oil_health_01 = oil_01;
  ms::PowertrainCutaway3DSolver sol(c);
  ms::PowertrainCutawaySummary s{};
  for (int k = 0; k < 15; ++k) s = sol.step(0.03);
  g_last_v5_buf = sol.statusJson();
  return s.lewis_root_mpa;
}
MS_WASM_EXPORT double ms_powertrain3d_lewis_mpa(double torque_nm, double pitch_r_m, double face_w_m, double mod_m) {
  return ms::PowertrainCutaway3DSolver::analyticalIso6336LewisMpa(torque_nm, pitch_r_m, face_w_m, mod_m, 2.42);
}
MS_WASM_EXPORT double ms_cnc_voxel_eval(int mat_idx, double rpm, double ap_mm, double feed) {
  ms::CncVoxelChipConfig c{};
  c.material_idx = mat_idx; c.spindle_rpm = rpm; c.depth_ap_mm = ap_mm; c.feed_mm_min = feed;
  ms::CncVoxelChip3DSolver sol(c);
  ms::CncVoxelChipSummary s{};
  for (int k = 0; k < 20; ++k) s = sol.step(0.04);
  g_last_v5_buf = sol.statusJson();
  return s.cutting_force_n;
}
MS_WASM_EXPORT double ms_cnc_merchant_phi_deg(double fric_deg, double rake_deg) {
  return ms::CncVoxelChip3DSolver::analyticalMerchantShearAngleDeg(fric_deg, rake_deg);
}
MS_WASM_EXPORT double ms_armor_range_eval(int preset_id, const char* proj_id, double obliq_deg) {
  ms::ArmorRangeConfig c{};
  c.preset_id = preset_id;
  c.projectile = proj_id ? ms::parseArmorProjectileType(proj_id) : ms::ArmorProjectileType::Tank120DuApfsds;
  c.obliquity_deg = obliq_deg;
  ms::ArmorRange3DBuilder sol(c);
  ms::ArmorRangeSummary s{};
  for (int k = 0; k < 35; ++k) s = sol.step(18.0);
  g_last_v5_buf = sol.statusJson();
  return s.penetrated_mm;
}
MS_WASM_EXPORT double ms_armor_lanz_odermatt_mm(double l_mm, double d_mm, double rho_p, double v_m_s, double obliq_deg) {
  return ms::ArmorRange3DBuilder::analyticalLanzOdermattRhaMm(l_mm, d_mm, rho_p, v_m_s, obliq_deg, 300.0);
}
MS_WASM_EXPORT double ms_virtual_lab_eval(const char* test_id, const char* mat_name, double temp_c, double load_param) {
  ms::VirtualTestConfig c{};
  c.test_type = test_id ? ms::parseVirtualTestType(test_id) : ms::VirtualTestType::InstronTensile;
  if (mat_name && mat_name[0]) c.material_name = mat_name;
  c.test_temp_c = temp_c; c.load_param = load_param;
  ms::VirtualMaterialLabSolver sol(c);
  ms::VirtualTestSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.1);
  g_last_v5_buf = sol.statusJson();
  if (c.test_type == ms::VirtualTestType::CharpyImpact) return s.absorbed_energy_j;
  if (c.test_type == ms::VirtualTestType::VickersIndenter) return s.vickers_hv;
  return s.uts_mpa;
}
MS_WASM_EXPORT const char* ms_virtual_lab_calibrated_json(const char* test_id, const char* mat_name) {
  ms::VirtualTestConfig c{};
  c.test_type = test_id ? ms::parseVirtualTestType(test_id) : ms::VirtualTestType::InstronTensile;
  if (mat_name && mat_name[0]) c.material_name = mat_name;
  ms::VirtualMaterialLabSolver sol(c);
  g_last_v5_buf = sol.exportCalibratedMaterialJson();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_crt5_eval(const char* pattern_id, double anode_kv, double magnet_mt) {
  ms::CrtV5Config c{};
  c.pattern = pattern_id ? ms::parseCrtTestPattern(pattern_id) : ms::CrtTestPattern::SmpteColorBars;
  c.anode_kv = anode_kv; c.magnet_strength_mt = magnet_mt;
  ms::InteractiveCrtV5Solver sol(c);
  const auto s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  return s.color_purity_error_pct;
}
MS_WASM_EXPORT double ms_crt5_larmor_mm(double anode_kv, double b_mt) {
  return ms::InteractiveCrtV5Solver::analyticalLorentzRadiusMm(anode_kv, b_mt);
}
MS_WASM_EXPORT double ms_sdk_drivesim_eval(double axle_kn, double temp_c, double speed_m_s, double torque_nm, double oil_01) {
  const auto road = pe_mat::drivesim::evaluateAsphaltPass(axle_kn, temp_c, speed_m_s);
  const auto gear = pe_mat::drivesim::evaluateGearboxToothStress(torque_nm, 3400.0, oil_01, 1);
  const auto brg = pe_mat::drivesim::evaluateBridgeDeckContact(axle_kn, 14.0, 0.15, speed_m_s);
  return road.dynamic_modulus_mpa + gear.lewis_root_mpa * 0.01 + brg.dynamic_impact_factor;
}
MS_WASM_EXPORT double ms_sdk_bodysim_eval(double stretch_lam, double shear_rate, double proj_ke_j, double vest_ad) {
  const auto hgo = pe_mat::bodysim::evaluateHgoAnisotropicTissue(stretch_lam);
  const auto bld = pe_mat::bodysim::evaluateCarreauYasudaBlood(shear_rate);
  const auto babt = pe_mat::bodysim::evaluateThoracicTrauma(proj_ke_j, vest_ad, 10.0);
  return hgo.cauchy_stress_kpa + babt.backface_signature_mm + bld.apparent_viscosity_pa_s * 100.0;
}

// --- Material Simulator 7.0 C++26 WASM Bridges (+14 bridges -> 124 total!) ---
MS_WASM_EXPORT double ms_cad_drop_eval(const char* preset, const char* mat_name, double load_kn) {
  ms::CadDropConfig c{};
  c.preset = preset ? ms::parseCadPresetPart(preset) : ms::CadPresetPart::LBracket;
  if (mat_name && mat_name[0]) c.material_name = mat_name;
  c.load_kn = load_kn;
  ms::CadDropFracture3DSolver sol(c);
  ms::CadDropSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.05);
  g_last_v5_buf = sol.statusJson();
  return s.peak_von_mises_mpa;
}
MS_WASM_EXPORT int ms_cad_drop_load_stl(const char* mesh_text, const char* src_name) {
  ms::CadDropFracture3DSolver sol;
  if (!mesh_text || !sol.loadStlOrObjText(mesh_text, src_name ? src_name : "uploaded.stl")) return 0;
  g_last_v5_buf = sol.statusJson();
  return sol.summary().parsed_triangles;
}
MS_WASM_EXPORT double ms_building_izba_eval(const char* sys, const char* soil, int stories, int piles, double pga_g) {
  ms::BuildingIzbaConfig c{};
  c.system = sys ? ms::parseBuildingSystemType(sys) : ms::BuildingSystemType::TimberIzbaLogCabin;
  c.soil = soil ? ms::parseSoilProfileType(soil) : ms::SoilProfileType::SoftClay;
  c.stories = stories; c.pile_count = piles; c.seismic_pga_g = pga_g;
  ms::BuildingIzbaCollapse3DSolver sol(c);
  ms::BuildingIzbaSummary s{};
  for (int k = 0; k < 20; ++k) s = sol.step(0.05);
  g_last_v5_buf = sol.statusJson();
  return s.pile_capacity_kn;
}
MS_WASM_EXPORT double ms_building_ec7_pile_kn(const char* soil, double diam_m, double len_m) {
  return ms::BuildingIzbaCollapse3DSolver::analyticalEurocode7PileCapacityKn(
      soil ? ms::parseSoilProfileType(soil) : ms::SoilProfileType::DenseSand, diam_m, len_m);
}
MS_WASM_EXPORT double ms_press_500t_eval(const char* spec, double max_t, double speed_mm_s) {
  ms::HydraulicPress500tConfig c{};
  c.specimen = spec ? ms::parsePressSpecimenType(spec) : ms::PressSpecimenType::TemperedGlassRupert;
  c.max_force_tonnes = max_t; c.ram_speed_mm_s = speed_mm_s;
  ms::HydraulicPressCrash3DSolver sol(c);
  ms::HydraulicPress500tSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.04);
  g_last_v5_buf = sol.statusJson();
  return static_cast<double>(s.active_shards > 0 ? s.active_shards : static_cast<int>(s.force_tonnes));
}
MS_WASM_EXPORT double ms_tank_xray_eval(const char* ammo, const char* zone, double range_m, int era_on) {
  ms::TankXrayConfig c{};
  c.ammo = ammo ? ms::parseTankAmmoType(ammo) : ms::TankAmmoType::Apfsds120M829A4Du;
  c.target_zone = zone ? ms::parseTankHitZone(zone) : ms::TankHitZone::UpperGlacisUfp;
  c.range_m = range_m; c.era_enabled = (era_on != 0);
  ms::TankXrayBallistics3DSolver sol(c);
  ms::TankXraySummary s{};
  for (int k = 0; k < 50; ++k) s = sol.step(60.0);
  g_last_v5_buf = sol.statusJson();
  return s.penetration_cap_rha_mm;
}
MS_WASM_EXPORT double ms_tank_recht_ipson_vel(double v_imp, double v50) {
  return ms::TankXrayBallistics3DSolver::analyticalRechtIpsonResidualVel(v_imp, v50, 0.92, 2.0);
}
MS_WASM_EXPORT double ms_asphalt_frost_eval(const char* convoy, double temp_c, int cycles) {
  ms::AsphaltFrostConfig c{};
  c.convoy = convoy ? ms::parseHeavyConvoyType(convoy) : ms::HeavyConvoyType::HeavyLowLoader120t;
  c.pavement_temp_c = temp_c; c.freeze_thaw_cycles = cycles;
  ms::AsphaltFrostConvoy3DSolver sol(c);
  ms::AsphaltFrostSummary s{};
  for (int k = 0; k < 40; ++k) s = sol.step(0.05);
  g_last_v5_buf = sol.statusJson();
  return s.dynamic_modulus_mpa;
}
MS_WASM_EXPORT double ms_soft_body_eval(const char* scen, double load_val, double moist_pct) {
  ms::SoftBodyConfig c{};
  c.scenario = scen ? ms::parseSoftBodyScenario(scen) : ms::SoftBodyScenario::KevlarBallisticWeave;
  c.tension_or_impact = load_val; c.moisture_pct = moist_pct;
  ms::SoftFiberRopePaper3DSolver sol(c);
  ms::SoftBodySummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.05);
  g_last_v5_buf = sol.statusJson();
  return s.wave_speed_m_s;
}
MS_WASM_EXPORT double ms_em_quantum_eval(const char* mode, double drive, double load) {
  ms::EmLaserQuantumConfig c{};
  c.mode = mode ? ms::parseQuantumDeviceMode(mode) : ms::QuantumDeviceMode::ElectricMotor3D;
  c.drive_param = drive; c.load_or_field = load;
  ms::EmLaserQuantum3DSolver sol(c);
  const auto s = sol.step(0.04);
  g_last_v5_buf = sol.statusJson();
  if (c.mode == ms::QuantumDeviceMode::SuperconductorMeissner3D) return s.levitation_gap_mm;
  if (c.mode == ms::QuantumDeviceMode::MosfetSolar3D) return s.drain_current_ma;
  if (c.mode == ms::QuantumDeviceMode::LaserCutSolder3D) return s.melt_depth_mm;
  return s.rotor_rpm;
}
MS_WASM_EXPORT double ms_adaptive_exact_eval(const char* bench, double tol_pct) {
  ms::AdaptiveExactConfig c{};
  c.bench = bench ? ms::parseExactBenchmarkCase(bench) : ms::ExactBenchmarkCase::NafemsLe1EllipticMembrane;
  c.target_error_pct = tol_pct;
  ms::AdaptiveExactCompareSolver sol(c);
  g_last_v5_buf = sol.statusJson();
  return sol.summary().richardson_extrapolated;
}
MS_WASM_EXPORT const char* ms_adaptive_exact_report_md(const char* bench) {
  ms::AdaptiveExactConfig c{};
  c.bench = bench ? ms::parseExactBenchmarkCase(bench) : ms::ExactBenchmarkCase::NafemsLe1EllipticMembrane;
  ms::AdaptiveExactCompareSolver sol(c);
  g_last_v5_buf = sol.engineeringReportMarkdown();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT int ms_drivesim_map_eval(int detonate) {
  ms::DriveSimMapEditorBridge ed;
  (void)ed.addEntity(ms::MapEntityKind::BuildingBlock, 1.2, -1.2, "Concrete C40");
  if (detonate) ed.triggerMapDestruction(0.0, 0.0, 2.5);
  const auto s = ed.step(0.05);
  g_last_v5_buf = ed.statusJson();
  return s.visible_entities;
}
MS_WASM_EXPORT const char* ms_drivesim_map_fspatch_json() {
  ms::DriveSimMapEditorBridge ed;
  (void)ed.addEntity(ms::MapEntityKind::BridgeSpan, 0.0, 1.4, "S355 Bridge Steel");
  g_last_v5_buf = ed.exportFsPatchJson();
  return g_last_v5_buf.c_str();
}

// --- Material Simulator 8.0 C++26 WASM Bridges (+16 bridges -> 140 total!) ---
MS_WASM_EXPORT int ms_wasm_pthreads_enabled() {
#if defined(__EMSCRIPTEN_PTHREADS__) || !defined(__EMSCRIPTEN__)
  return 1;
#else
  return 0;
#endif
}
MS_WASM_EXPORT int ms_wasm_hardware_concurrency() {
  const unsigned int hc = std::thread::hardware_concurrency();
  return static_cast<int>(hc > 0 ? hc : 1U);
}
MS_WASM_EXPORT double ms_sparse_fem8_eval(const char* preset, const char* bc, const char* mat, double load_kn, int tet10) {
  ms::SparseFem3DConfig c{};
  c.preset = preset ? ms::parseSparseFemPreset(preset) : ms::SparseFemPartPreset::CantileverBeam;
  c.bc_mode = bc ? ms::parseSparseFemBcMode(bc) : ms::SparseFemBcMode::CantileverFixedFree;
  if (mat && mat[0]) c.material_name = mat;
  c.load_kn = load_kn; c.tet10_quadratic = (tet10 != 0);
  ms::SparseFemModal3DSolver sol(c);
  g_last_v5_buf = sol.statusJson();
  return sol.summary().max_disp_mm;
}
MS_WASM_EXPORT const char* ms_sparse_fem8_vtu(const char* preset, double load_kn) {
  ms::SparseFem3DConfig c{};
  c.preset = preset ? ms::parseSparseFemPreset(preset) : ms::SparseFemPartPreset::CantileverBeam;
  c.load_kn = load_kn;
  ms::SparseFemModal3DSolver sol(c);
  g_last_v5_buf = sol.exportParaViewVtuXml();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_destruction8_eval(const char* tool, double power) {
  ms::UnifiedDestructionConfig c{};
  c.tool = tool ? ms::parseDestructionTool(tool) : ms::DestructionToolKind::BlastChargeC4;
  c.tool_power = power;
  ms::UnifiedDestructionSandbox3DSolver sol(c);
  ms::UnifiedDestructionSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  return static_cast<double>(s.fractured_glass_shards + s.displaced_masonry_blocks);
}
MS_WASM_EXPORT double ms_codecheck8_eval(const char* elem, double span_m, double thick_mm, double load_kpa, double fck_mpa) {
  ms::StructuralCodeConfig c{};
  c.element = elem ? ms::parseStructuralCodeElement(elem) : ms::StructuralCodeElement::RcSlabPunching;
  c.span_or_height_m = span_m; c.thickness_or_depth_mm = thick_mm; c.live_load_kpa = load_kpa; c.concrete_fck_mpa = fck_mpa;
  ms::StructuralCodeCheckCad3DSolver sol(c);
  g_last_v5_buf = sol.statusJson();
  return sol.result().min_safety_factor;
}
MS_WASM_EXPORT const char* ms_codecheck8_dossier_html(const char* elem, double span_m, double thick_mm, double load_kpa) {
  ms::StructuralCodeConfig c{};
  c.element = elem ? ms::parseStructuralCodeElement(elem) : ms::StructuralCodeElement::RcSlabPunching;
  c.span_or_height_m = span_m; c.thickness_or_depth_mm = thick_mm; c.live_load_kpa = load_kpa;
  ms::StructuralCodeCheckCad3DSolver sol(c);
  g_last_v5_buf = sol.exportEngineeringDossierHtml();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT double ms_vehicle8_eval(const char* proto, const char* alloy, double speed_kmh, double mass_kg) {
  ms::VehicleChassisConfig c{};
  c.protocol = proto ? ms::parseVehicleTestProtocol(proto) : ms::VehicleTestProtocol::EuroNcapOdb64;
  c.alloy = alloy ? ms::parseChassisAlloyKind(alloy) : ms::ChassisAlloyKind::Dp600AhssSteel;
  c.impact_speed_kmh = speed_kmh; c.vehicle_mass_kg = mass_kg;
  ms::VehicleChassisFatigue3DSolver sol(c);
  ms::VehicleChassisSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.008);
  g_last_v5_buf = sol.statusJson();
  return s.crush_distance_mm;
}
MS_WASM_EXPORT double ms_megastruct8_eval(const char* scen, double wind_head, double dim_m, int mit_on) {
  ms::MegastructureConfig c{};
  c.scenario = scen ? ms::parseMegastructureScenario(scen) : ms::MegastructureScenario::SkyscraperKarmanTmd;
  c.wind_or_head_val = wind_head; c.primary_dim_m = dim_m; c.mitigation_enabled = (mit_on != 0);
  ms::MegastructuresGeomech3DSolver sol(c);
  ms::MegastructureSummary s{};
  for (int k = 0; k < 20; ++k) s = sol.step(0.04);
  g_last_v5_buf = sol.statusJson();
  return s.safety_factor;
}
MS_WASM_EXPORT double ms_navalaero8_eval(const char* scen, double p1, double p2, int adv_mat) {
  ms::NavalAeroConfig c{};
  c.scenario = scen ? ms::parseNavalAeroScenario(scen) : ms::NavalAeroScenario::SubmersibleImplosion4000m;
  c.primary_param = p1; c.wall_or_standoff = p2; c.advanced_material = (adv_mat != 0);
  ms::NavalAerospaceExtreme3DSolver sol(c);
  ms::NavalAeroSummary s{};
  for (int k = 0; k < 20; ++k) s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  return s.safety_factor;
}
MS_WASM_EXPORT double ms_quantum_tdse8_eval(const char* mode, double p1, double p2, int shield_on) {
  ms::QuantumEmBatteryConfig c{};
  c.mode = mode ? ms::parseQuantumEmBatteryMode(mode) : ms::QuantumEmBatteryMode::TdseQuantumTunneling;
  c.primary_param = p1; c.secondary_param = p2; c.shield_or_barrier = (shield_on != 0);
  ms::QuantumTdseFdtdBattery3DSolver sol(c);
  ms::QuantumEmBatterySummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  if (c.mode == ms::QuantumEmBatteryMode::LiIon18650RunawayCascade) return s.battery_peak_temp_c;
  if (c.mode == ms::QuantumEmBatteryMode::MaxwellFdtdStealthRcs) return s.stealth_rcs_dbsm;
  return s.tdse_norm_l2;
}
MS_WASM_EXPORT double ms_labfit8_eval(const char* model, double noise_pct) {
  ms::LabCurveFittingConfig c{};
  c.model = model ? ms::parseFittingModel(model) : ms::FittingConstitutiveModel::JohnsonCookPlastic;
  c.noise_pct = noise_pct;
  ms::LabCurveFittingStudioSolver sol(c);
  g_last_v5_buf = sol.statusJson();
  return sol.result().r_squared;
}
MS_WASM_EXPORT double ms_labfit8_csv(const char* model, const char* csv_text) {
  ms::LabCurveFittingConfig c{};
  c.model = model ? ms::parseFittingModel(model) : ms::FittingConstitutiveModel::JohnsonCookPlastic;
  ms::LabCurveFittingStudioSolver sol(c);
  if (csv_text && csv_text[0]) (void)sol.loadExperimentalCsv(csv_text);
  g_last_v5_buf = sol.statusJson();
  return sol.result().r_squared;
}
MS_WASM_EXPORT const char* ms_labfit8_export_lsdyna(const char* model) {
  ms::LabCurveFittingConfig c{};
  c.model = model ? ms::parseFittingModel(model) : ms::FittingConstitutiveModel::JohnsonCookPlastic;
  ms::LabCurveFittingStudioSolver sol(c);
  g_last_v5_buf = sol.exportLsDynaCard();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT const char* ms_labfit8_export_abaqus(const char* model) {
  ms::LabCurveFittingConfig c{};
  c.model = model ? ms::parseFittingModel(model) : ms::FittingConstitutiveModel::JohnsonCookPlastic;
  ms::LabCurveFittingStudioSolver sol(c);
  g_last_v5_buf = sol.exportAbaqusCard();
  return g_last_v5_buf.c_str();
}
MS_WASM_EXPORT const char* ms_last_v8_json() { return g_last_v5_buf.c_str(); }

// --- Metal Tube Shell Mechanics & DriveSim Roadside Impact WASM Bridges (+4 -> 144 total!) ---
MS_WASM_EXPORT double ms_tube9_eval(const char* mode, const char* section, const char* alloy,
                                    double d_mm, double t_mm, double load_01, double twist_ratio, double press_mpa) {
  ms::MetalTubeConfig c{};
  c.mode = mode ? ms::parseTubeLoadingMode(mode) : ms::TubeLoadingMode::PureBendingBrazierKink;
  c.section = section ? ms::parseTubeCrossSection(section) : ms::TubeCrossSection::CircularTube;
  c.alloy = alloy ? ms::parseTubeAlloyPreset(alloy) : ms::TubeAlloyPreset::SteelS235Galv;
  c.outer_diameter_mm = d_mm; c.wall_thickness_mm = t_mm;
  c.load_intensity_01 = load_01; c.twist_ratio = twist_ratio; c.internal_pressure_mpa = press_mpa;
  ms::MetalTubeShell3DSolver sol(c);
  const auto s = sol.step(1.40);
  g_last_v5_buf = sol.statusJson();
  return s.max_ovalization_pct + s.max_kink_angle_deg + s.max_twist_angle_deg + s.axial_shortening_mm;
}
MS_WASM_EXPORT const char* ms_tube9_json() { return g_last_v5_buf.c_str(); }

MS_WASM_EXPORT double ms_roadside9_eval(const char* prop, const char* foundation, const char* vehicle,
                                        double speed_kmh, double offset_m, double bumper_h_m) {
  ms::DriveSimRoadsideConfig c{};
  c.prop = prop ? ms::parseDriveSimPropKind(prop) : ms::DriveSimPropKind::SignStvo205Yield;
  c.foundation = foundation ? ms::parsePoleFoundationKind(foundation) : ms::PoleFoundationKind::RigidConcreteSocket;
  c.vehicle = vehicle ? ms::parseDriveSimVehiclePreset(vehicle) : ms::DriveSimVehiclePreset::Passat3bgSedan;
  c.impact_speed_kmh = speed_kmh; c.impact_offset_m = offset_m; c.bumper_height_m = bumper_h_m;
  ms::DriveSimRoadsideImpact3DSolver sol(c);
  ms::DriveSimRoadsideSummary s{};
  for (int k = 0; k < 45; ++k) s = sol.step(0.025);
  g_last_v5_buf = sol.statusJson();
  return s.base_kink_deg + s.torsional_twist_deg + s.bumper_dent_mm;
}
MS_WASM_EXPORT const char* ms_roadside9_json() { return g_last_v5_buf.c_str(); }

// --- DriveSim Procedural Transit Stop Destruction WASM Bridges (+2 -> 146 total!) ---
MS_WASM_EXPORT double ms_stop9_eval(const char* variant, const char* angle_mode, const char* vehicle,
                                    const char* anchor, double speed_kmh, double width_m, int esg_walls) {
  ms::DriveSimTransitStopConfig c{};
  c.variant = variant ? ms::parseTransitStopVariant(variant) : ms::TransitStopVariant::StandardBusShelter38m;
  c.angle_mode = angle_mode ? ms::parseStopImpactAngleMode(angle_mode) : ms::StopImpactAngleMode::ObliqueCorner35Deg;
  c.vehicle = vehicle ? ms::parseStopVehiclePreset(vehicle) : ms::StopVehiclePreset::Passat3bg1500kg;
  c.anchor = anchor ? ms::parseStopAnchorMount(anchor) : ms::StopAnchorMount::Baseplate4xM12Bolts;
  c.impact_speed_kmh = speed_kmh; c.shelter_width_m = width_m; c.tempered_esg_walls = (esg_walls != 0);
  ms::DriveSimTransitStop3DSolver sol(c);
  ms::DriveSimTransitStopSummary s{};
  for (int k = 0; k < 55; ++k) s = sol.step(0.025);
  g_last_v5_buf = sol.statusJson();
  return static_cast<double>(s.flying_glass_shards) + s.max_column_kink_deg + s.roof_drop_m * 100.0;
}
MS_WASM_EXPORT const char* ms_stop9_json() { return g_last_v5_buf.c_str(); }

// --- Realistic Multi-Type Polygonal Glass Fracture WASM Bridges (+2 -> 148 total!) ---
MS_WASM_EXPORT double ms_glass9_eval(const char* glass, const char* impactor, double energy_scale,
                                     double temp_c, double thick_mm, int tint_film) {
  ms::GlassFractureConfig c{};
  c.glass = glass ? ms::parseGlassMaterialKind(glass) : ms::GlassMaterialKind::LaminatedWindshieldVsg;
  c.impactor = impactor ? ms::parseGlassImpactorKind(impactor) : ms::GlassImpactorKind::PedestrianHeadform45kg;
  c.energy_scale = energy_scale; c.temperature_c = temp_c; c.thickness_mm = thick_mm; c.window_tint_film = (tint_film != 0);
  ms::GlassFracture3DSolver sol(c);
  ms::GlassFractureSummary s{};
  for (int k = 0; k < 25; ++k) s = sol.step(0.02);
  g_last_v5_buf = sol.statusJson();
  return s.total_crack_length_m + static_cast<double>(s.cracked_shards);
}
MS_WASM_EXPORT const char* ms_glass9_json() { return g_last_v5_buf.c_str(); }

// --- SOTA 9.0 500-Ton Industrial Hydraulic Press Multi-Material Lab (+2 -> 150 total WASM bridges!) ---
MS_WASM_EXPORT double ms_press9_eval(const char* specimen, double tonnage_t, double speed_mms, int cycle_retract) {
  ms::HydraulicPressSota9Config c{};
  c.specimen = specimen ? ms::parsePressSpecimenKind(specimen) : ms::PressSpecimenKind::TemperedGlassCubeEsg;
  c.max_tonnage_t = tonnage_t;
  c.platen_speed_mms = speed_mms;
  c.cycle_retract = (cycle_retract != 0);
  ms::HydraulicPressSota9Solver sol(c);
  ms::HydraulicPressSota9Summary s{};
  for (int k = 0; k < 140; ++k) s = sol.step(0.025);
  g_last_v5_buf = sol.statusJson();
  return s.peak_force_kn + static_cast<double>(s.active_glass_shards + s.active_fragments);
}
MS_WASM_EXPORT const char* ms_press9_json() { return g_last_v5_buf.c_str(); }

// --- SOTA 10.1 Wave A: Museum-Scale Renault FT-17 Ballistics 5.0 & Brick/Rebar Collapse 2.0 (+4 -> 154 WASM bridges!) ---
MS_WASM_EXPORT double ms_ft10_eval(const char* proj, const char* armor, const char* zone,
                                   double obliq_deg, double range_m, int xray_on) {
  ms::RenaultFtBallisticsConfig c{};
  c.projectile = proj ? ms::parseFtProjectileKind(proj) : ms::FtProjectileKind::Pak37mmAphe;
  c.armor = armor ? ms::parseFtArmorPackage(armor) : ms::FtArmorPackage::HistoricalRivetedFt17;
  c.zone = zone ? ms::parseFtTargetZone(zone) : ms::FtTargetZone::HullSide16mm;
  c.obliquity_deg = obliq_deg;
  c.range_m = range_m;
  c.xray_cutaway = (xray_on != 0);
  ms::RenaultFtBallistics5Solver sol(c);
  ms::RenaultFtBallisticsSummary s{};
  for (int k = 0; k < 120; ++k) s = sol.step(1.0 / 60.0);
  g_last_v5_buf = sol.statusJson();
  return s.rha_penetration_mm + s.residual_velocity_ms * 0.01;
}
MS_WASM_EXPORT const char* ms_ft10_json() { return g_last_v5_buf.c_str(); }

MS_WASM_EXPORT double ms_rebar10_eval(const char* preset, double live_kpa, double rebar_pct,
                                      double mortar_mpa, int auto_knockout) {
  ms::StructuralCollapseRebarConfig c{};
  c.preset = preset ? ms::parseCollapseStructurePreset(preset) : ms::CollapseStructurePreset::ReinforcedConcreteFrame4F;
  c.live_load_kpa = live_kpa;
  c.rebar_ratio_pct = rebar_pct;
  c.mortar_grade_mpa = mortar_mpa;
  c.auto_knockout_corner = (auto_knockout != 0);
  ms::StructuralCollapseRebar3DSolver sol(c);
  ms::StructuralCollapseRebarSummary s{};
  for (int k = 0; k < 150; ++k) s = sol.step(1.0 / 60.0);
  g_last_v5_buf = sol.statusJson();
  return static_cast<double>(s.failed_blocks + s.yielded_rebars) + s.collapsed_fraction_01 * 100.0;
}
MS_WASM_EXPORT const char* ms_rebar10_json() { return g_last_v5_buf.c_str(); }

}  // extern "C"
