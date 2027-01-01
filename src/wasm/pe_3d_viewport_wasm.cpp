// SPDX-License-Identifier: AGPL-3.0-only
// Real Progressive Engine (`pe_engine` WebGL2) 3D WebAssembly Viewport Application
// powering live interactive 3D rendering, orbit camera, and 3D `fs::Raycaster`
// brick knockout directly in desktop and mobile browsers on GitHub Pages.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "engine/engine.h"
#include "engine/gltf.h"
#include "engine/renderer.h"
#include "io/vtk_exporter.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/acoustics_modal_ndt_solver.h"
#include "physics/adaptive_exact_compare_solver.h"
#include "physics/alloy_designer_chem_v2_solver.h"
#include "physics/arch_topo_seismic_solver.h"
#include "physics/architecture_3d_solver.h"
#include "physics/armor_range_3d_builder.h"
#include "physics/asphalt_frost_convoy_3d_solver.h"
#include "physics/atomistic_eam_tersoff_cpfem_solver.h"
#include "physics/automotive_studio_solver.h"
#include "physics/automotive_workshop_v2_solver.h"
#include "physics/ballistics_3d_tank_solver.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/blast_3d_combustion_solver.h"
#include "physics/blast_euler_fsi_solver.h"
#include "physics/bridge_mechanics_3d_solver.h"
#include "physics/building_izba_collapse_3d_solver.h"
#include "physics/cad_drop_fracture_3d_solver.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/civil_asphalt_blast_solver.h"
#include "physics/civil_building_asphalt_v3_solver.h"
#include "physics/cnc_contour_3d_solver.h"
#include "physics/cnc_voxel_chip_3d_solver.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/crt_v2_devices_solver.h"
#include "physics/devices_xray_crt3_solver.h"
#include "physics/drivesim_map_editor_bridge.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/em_laser_quantum_3d_solver.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/forming_forging_studio_solver.h"
#include "physics/fsi_leidenfrost_flutter_solver.h"
#include "physics/generative_design_vv2_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/hydraulic_press_crash_3d_solver.h"
#include "physics/hydraulic_press_sota_9_solver.h"
#include "physics/hydrodynamic_ram_3d_solver.h"
#include "physics/thermal_ablation_shock_3d_solver.h"
#include "physics/granular_sandbags_3d_solver.h"
#include "physics/bullet_collision_3d_solver.h"
#include "physics/chladni_cymatics_3d_solver.h"
#include "physics/ipc_contact_barrier_3d_solver.h"
#include "physics/surface_tension_oobleck_3d_solver.h"
#include "physics/pc_airflow_cooling_3d_solver.h"
#include "physics/salt_crystal_growth_3d_solver.h"
#include "physics/fire_pyrolysis_collapse_3d_solver.h"
#include "physics/ferrofluid_lenz_3d_solver.h"
#include "physics/wood_combustion_longterm_3d_solver.h"
#include "physics/air_fluid_3d_solver.h"
#include "physics/volcanic_lava_3d_solver.h"
#include "physics/liquid_metals_3d_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/interactive_crt_v5_solver.h"
#include "physics/inverse_calibration_solver.h"
#include "physics/lab_curve_fitting_studio_solver.h"
#include "physics/machining_joining_v3_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/maxwell_3d_pic_induction_solver.h"
#include "physics/megastructures_geomech_3d_solver.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/mpm_ballistics_impact_solver.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/naval_aerospace_extreme_3d_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/powertrain_cutaway_3d_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/quantum_tdse_fdtd_battery_3d_solver.h"
#include "physics/quantum_v3_radiation_solver.h"
#include "physics/renault_ft_ballistics_5_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/shaped_charge_era_3d_solver.h"
#include "physics/spall_liner_rubber_3d_solver.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/soft_fiber_rope_paper_3d_solver.h"
#include "physics/soft_paper_textile_dem_solver.h"
#include "physics/sparse_fem_modal_3d_solver.h"
#include "physics/structural_codecheck_cad_3d_solver.h"
#include "physics/structural_collapse_rebar_3d_solver.h"
#include "physics/tree_blast_wave_3d_solver.h"
#include "physics/urban_blast_wave_3d_solver.h"
#include "physics/underground_blast_3d_solver.h"
#include "physics/kilometer_rift_3d_solver.h"
#include "physics/deep_armor_penetration_3d_solver.h"
#include "physics/zob_baunatal_railing_3d_solver.h"
#include "physics/tank_xray_ballistics_3d_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/unified_destruction_sandbox_3d_solver.h"
#include "physics/unified_sandbox_sensors_solver.h"
#include "physics/vehicle_chassis_fatigue_3d_solver.h"
#include "physics/virtual_material_lab_solver.h"
#include "physics/vv_benchmark_suite.h"
#include "physics/paper_combustion_3d_solver.h"
#include "platform/glhost.h"
#include "render/pe_quasiray_bridge.h"
#include "render/pe_scene_bridge.h"
#include "render/pe_visual_materials.h"
#include "worldedit/camera.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define PE3D_EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define PE3D_EXPORT
#endif

namespace {

struct OrbitCamState {
  double yaw = 0.32;
  double pitch = 0.26;
  double zoom = 1.0;
  double target_yaw = 0.32;
  double target_pitch = 0.26;
  double target_zoom = 1.0;
  double pan_x = 0.0;
  double pan_z = 0.0;
  int cam_mode = 0;  // 0=Orbit, 1=Top, 2=Fly, 3=Walk (powered by pe_worldedit::EditCamera)
};

struct Pe3DViewportApp {
  bool ready = false;
  int width = 900;
  int height = 560;
  int active_scene = 0;  // 0..22 (20=WorldBuilder, 21=Water3D, 22=Blast3D)
  double anim_time = 0.0;
  OrbitCamState orbit{};
  fs::worldedit::EditCamera edit_cam{};
  std::string gpu_renderer = "WebGL2";
  std::string last_inspect_info = "";
  std::string last_render_stats = "";
  std::string last_export_buf = "";
  std::string last_colorbar_json = "";
  std::string last_builder_status_json = "";

  fs::Renderer renderer;
  ms::PePostProcessPipeline post_process;
  ms::PeVisualSettings visual{};
  std::shared_ptr<fs::LineSegments> clip_gizmo;

  // Live physics solvers + bound Progressive Engine 3D scenes + slider state
  double masonry_top_load_mpa = 0.5;
  double masonry_lateral_g = 0.0;
  std::unique_ptr<ms::MasonryWallSimulator> masonry_sim;
  ms::MasonryWallPeScene masonry_pe{};

  std::string bal_proj_id = "120mm_apfsds_wha";
  std::string bal_armor_id = "tank_chobham_era";
  double bal_range_m = 1000.0;
  double bal_obliq_deg = 30.0;
  ms::BallisticsPeScene ballistics_pe{};

  ms::GearPairSpec gear_spec{};
  ms::DrivetrainGearPeScene gear_pe{};

  double crt_anode_kv = 25.0;
  double crt_cathode_k = 1100.0;
  double crt_by_mt = 4.0;
  double crt_bx_mt = 0.0;
  bool crt_auto_raster = true;
  ms::CrtExternalMagnet crt_magnet{};
  ms::CrtTubePeScene crt_pe{};

  std::string fem_mat_id = "concrete_c30_37";
  double fem_span_m = 1.50;
  double fem_thick_mm = 160.0;
  double fem_load_kpa = 4.0;
  std::unique_ptr<ms::ContinuumFem2DSolver> fem_sim;
  ms::ContinuumFem2DPeScene fem_pe{};

  double laser_power_w = 1600.0;
  double laser_scan_mm_s = 18.0;
  std::unique_ptr<ms::CoupledThermomechanical2DSolver> laser_sim;
  ms::ThermomechanicalPeScene laser_pe{};

  double mpm_impact_speed = 350.0;
  std::unique_ptr<ms::MlsMpm2DSolver> mpm_taylor_sim;
  ms::MpmParticlesPeScene mpm_taylor_pe{};

  std::unique_ptr<ms::MlsMpmMetalCuttingSolver> mpm_cut_sim;
  ms::MpmMetalCuttingPeScene mpm_cut_pe{};
  std::string cut_mat_id = "ti_6al_4v";
  double cut_speed_m_s = 2.0;
  double cut_depth_mm = 1.8;
  int cut_tool_mode = 1;  // 1 = Rotating 4-Flute Phantom End-Mill, 0 = Linear Phantom Wedge

  double rc_load_kpa = 28.0;
  ms::RcSlabPeScene rc_pe{};

  // 9. 500t Hydraulic Press
  std::string press_mat_id = "al_6061_t6";
  ms::HydraulicPressConfig press_cfg{};
  std::unique_ptr<ms::HydraulicPressSpecimenSolver> press_sim;
  ms::HydraulicPressPeScene press_pe{};

  // 10. HPDC Die Casting & Solidification
  ms::HpdcProcessSpec hpdc_spec{};
  ms::HpdcProcessResult hpdc_res{};
  double hpdc_phase = 0.0;
  ms::HpdcDieCastingPeScene hpdc_pe{};

  // 11. Continuum MLS-MPM Armor & Glass Impact
  std::string mpm_bal_preset = "apfsds_chobham";
  double mpm_bal_vel = 1650.0;
  double mpm_bal_obliq = 25.0;
  std::unique_ptr<ms::MlsMpmBallisticsImpactSolver> mpm_bal_sim;
  ms::MpmBallisticsPeScene mpm_bal_pe{};

  // 12. 3D Architecture Sandbox (Multi-story Frame / Scots Pine Cabin / Bridge on Piles)
  std::string arch3d_preset = "multi_story";
  double arch3d_load_kpa = 8.0;
  double arch3d_seismic_g = 0.0;
  std::unique_ptr<ms::Architecture3DSolver> arch3d_sim;
  ms::Architecture3DPeScene arch3d_pe{};

  // 13. 5-Axis Contour CNC & Fiber Laser Carving
  std::string cnc3d_mat_id = "ti_6al_4v";
  std::string cnc3d_preset = "pocket_spiral";
  double cnc3d_speed_m_s = 2.0;
  double cnc3d_depth_mm = 6.0;
  std::unique_ptr<ms::CncContour3DSolver> cnc3d_sim;
  ms::CncContour3DPeScene cnc3d_pe{};

  // 14. Implicit 3D Nonlinear Hex8 FEM + Phase-Field Fracture (incl. STL/OBJ import)
  std::string fem3d_mat_id = "concrete_c30_37";
  std::string fem3d_preset = "notched_beam";
  double fem3d_load_n = 18000.0;
  bool fem3d_enable_pf = true;
  double fem3d_disp_exag = 12.0;
  std::unique_ptr<ms::ImplicitFemPhaseField3DSolver> fem3d_sim;
  ms::ImplicitFem3DPeScene fem3d_pe{};

  // 15. True 3D Multi-Material Continuum MLS-MPM (3D SVD + Mie-Gruneisen + JH-2)
  std::string mpm3d_preset = "armor_3d";
  double mpm3d_vel_m_s = 1550.0;
  double mpm3d_obliq_deg = 20.0;
  std::unique_ptr<ms::MlsMpm3DContinuumSolver> mpm3d_sim;
  ms::Mpm3DContinuumPeScene mpm3d_pe{};

  // 16. Compressible Blast Gas Dynamics (MUSCL-HLLC Euler + JWL) + Two-Way FSI
  std::string blast_preset = "urban_blast";
  double blast_tnt_kg = 45.0;
  double blast_wall_str = 1.0;
  std::unique_ptr<ms::BlastEulerFsiSolver> blast_sim;
  ms::BlastEulerFsiPeScene blast_pe{};

  // 17. Full 3D Yee Maxwell FDTD + Induction Melting / Railgun / 3D Boris PIC
  std::string maxwell_preset = "induction";
  double maxwell_current_ka = 120.0;
  double maxwell_freq_khz = 35.0;
  double maxwell_bz_mt = 45.0;
  std::unique_ptr<ms::Maxwell3DPicInductionSolver> maxwell_sim;
  ms::Maxwell3DPeScene maxwell_pe{};

  // 18. 3D Atomistics (Finnis-Sinclair EAM Metals + Tersoff Covalent SiC + Nose-Hoover)
  std::string atom_pot = "eam_fe";
  double atom_temp_k = 300.0;
  bool atom_notched = true;
  std::unique_ptr<ms::AtomisticMd3DSolver> atom_sim;
  ms::AtomisticMd3DPeScene atom_pe{};

  // 19. 3D Spectral FFT-CPFEM Polycrystal Voronoi RVE
  std::string cpfem_pot = "eam_fe";
  double cpfem_strain = 0.04;
  std::unique_ptr<ms::FftCpfemPolycrystal3DSolver> cpfem_sim;
  ms::FftCpfem3DPeScene cpfem_pe{};

  // 20. Interactive 3D World & Structure Builder (`pe_worldedit` migrated from DriveSim)
  std::string builder_template = "two_story_frame";
  std::string builder_selected_id = "";
  double builder_load_kpa = 6.0;
  double builder_seismic_g = 0.0;
  bool builder_sim_running = false;
  std::unique_ptr<ms::SceneBuilderPhysics> builder_sim;
  ms::WorldBuilderPeScene builder_pe{};

  // 21. True 3D Water / Ice / Steam Hydrodynamics + Screen-Space Refractive Marching Isosurface
  std::string water3d_preset = "dam_break";
  double water3d_base_temp_k = 293.15;
  std::unique_ptr<ms::Fluid3DPhaseSolver> water3d_sim;
  ms::Fluid3DPhasePeScene water3d_pe{};

  // 22. Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Combustion Fireball + 3D Panels
  std::string blast3d_preset = "urban_3d";
  double blast3d_tnt_kg = 65.0;
  double blast3d_wall_str = 1.0;
  std::unique_ptr<ms::Blast3DCombustionSolver> blast3d_sim;
  ms::Blast3DCombustionPeScene blast3d_pe{};

  // 23. Direct 3D Multi-Part Assembly, Bolt/Weld Contacts & STL/OBJ Workbench
  std::string assembly_preset = "diff_housing_bolted";
  double assembly_load_kn = 28.0;
  double assembly_bolt_scale = 1.0;
  double assembly_weld_scale = 1.0;
  std::unique_ptr<ms::AssemblyContactSolver> assembly_sim;
  ms::AssemblyContactPeScene assembly_pe{};
  std::string last_assembly_status_json = "{}";

  // 24. Interactive 3D Cohesive Zone / XFEM Fracture & Colliding 6-DOF Rigid Fragments
  std::string cohesive_preset = "notched_concrete_beam";
  double cohesive_energy_scale = 1.0;
  double cohesive_friction_mu = 0.42;
  double cohesive_tough_scale = 1.0;
  std::unique_ptr<ms::CohesiveFracture3DSolver> cohesive_sim;
  ms::CohesiveFracture3DPeScene cohesive_pe{};
  std::string last_cohesive_status_json = "{}";

  // 25. Unstructured 3D Tet10 Contact FEM + Friction
  std::string tet10_preset = "gear_mesh";
  double tet10_load_n = 14000.0;
  double tet10_mu = 0.14;
  double tet10_interf_um = 45.0;
  std::unique_ptr<ms::Tet10ContactFemSolver> tet10_sim;
  ms::Tet10ContactPeScene tet10_pe{};
  std::string last_tet10_status_json = "{}";

  // 26. Ballistics & Armor Lab 2.0 (HEAT Shaped-Charge Jet & HE-FRAG)
  std::string bal2_mode = "heat";
  double bal2_caliber_mm = 125.0;
  double bal2_cone_deg = 21.0;
  double bal2_obliq_deg = 30.0;
  bool bal2_era_on = true;
  std::unique_ptr<ms::BallisticsV2HeatHeFragSolver> bal2_sim;
  ms::BallisticsV2PeScene bal2_pe{};
  std::string last_bal2_status_json = "{}";

  // 27. Multiaxial Fatigue, Paris-Erdogan Crack, Creep & Pitting Corrosion
  std::string fat_preset = "gear_tooth";
  double fat_sigma_a = 260.0;
  double fat_mean = 85.0;
  double fat_temp_k = 340.0;
  double fat_years = 10.0;
  double fat_salinity = 1.0;
  std::unique_ptr<ms::FatigueCreepCorrosionSolver> fat_sim;
  ms::FatigueCrackPeScene fat_pe{};
  std::string last_fat_status_json = "{}";

  // 28. Thin Shells, Cosserat Wire Ropes & 8-Ply CFRP Laminate
  std::string shell_mode = "cfrp";
  double shell_load_n = 14000.0;
  double shell_twist_heat = 420.0;
  int shell_variant = 0;
  std::unique_ptr<ms::ShellsRopesCompositesSolver> shell_sim;
  ms::ShellsRopesCompositesPeScene shell_pe{};
  std::string last_shell_status_json = "{}";

  // 29. Physical Devices & Electronics (Cyclotron / Magnetron / Li-ion Runaway / PCB BGA)
  std::string emdev_mode = "cyclotron";
  double emdev_b_tesla = 1.45;
  double emdev_kv = 65.0;
  double emdev_abuse_k = 435.0;
  double emdev_bga_dt = 140.0;
  std::unique_ptr<ms::EmDevicesBatteryBgaSolver> emdev_sim;
  ms::EmDevicesBatteryPeScene emdev_pe{};
  std::string last_emdev_status_json = "{}";

  // 30. Industrial Manufacturing 2.0 (SLM Keyhole / Sheet FLD / 5-Axis Tool Wear)
  std::string slm_mode = "slm";
  double slm_p1 = 285.0;
  double slm_p2 = 950.0;
  double slm_p3 = 45.0;
  std::unique_ptr<ms::ManufacturingSlmFormingSolver> slm_sim;
  ms::SlmFormingPeScene slm_pe{};
  std::string last_slm_status_json = "{}";

  // 31. Quantum Slater-Koster / CALPHAD Quench Bridge + Seamless Multiscale Zoom
  std::string qcal_mode = "calphad";
  std::string qcal_crystal = "fe";
  double qcal_carbon = 0.40;
  double qcal_quench_h = 3800.0;
  double qcal_temper_k = 473.15;
  double multiscale_zoom = 0.0;  // 0.0 = Macro -> 0.5 = CPFEM Grains -> 1.0 = Quantum Atoms
  std::unique_ptr<ms::QuantumDftbCalphadSolver> qcal_sim;
  ms::QuantumCalphadMultiscalePeScene qcal_pe{};
  std::string last_qcal_status_json = "{}";

  // Built-in Experimental V&V Suite cache
  std::string last_vv_json = "{}";
  std::string last_vv_md = "";

  // 32. Automotive Engineering Studio (Diff Bevel / 4-Cyl Engine Block / Conrod / Control Arm)
  std::string auto_preset = "diff_bevel";
  double auto_torque = 480.0;
  double auto_rpm = 4200.0;
  double auto_oil = 1.0;
  std::unique_ptr<ms::AutomotiveStudioSolver> auto_sim;
  ms::AutomotiveStudioPeScene auto_pe{};
  std::string last_auto_status_json = "{}";

  // 33. Architecture 2.0 (3D SIMP Topology + STL / Pile Liquefaction / Seismic Pancake Collapse)
  std::string arch_topo_mode = "topology";
  double arch_topo_vf = 0.42;
  double arch_topo_load_kn = 65.0;
  double arch_topo_pga = 0.55;
  int arch_topo_sub = 0;
  std::unique_ptr<ms::ArchTopoSeismicSolver> arch_topo_sim;
  ms::ArchTopoSeismicPeScene arch_topo_pe{};
  std::string last_arch_topo_status_json = "{}";

  // 34. 3D Unstructured Tetrahedral Mesher & Interactive Custom CAD Test Bench
  std::string cad_tet_mat_id = "steel_4340_drivetrain";
  std::string cad_tet_preset = "clevis";
  double cad_tet_load_n = 28000.0;
  double cad_tet_torque_nm = 120.0;
  double cad_tet_dt_k = 45.0;
  std::unique_ptr<ms::CadTetMesherBench> cad_tet_sim;
  ms::CadTetBenchPeScene cad_tet_pe{};
  std::string last_cad_tet_status_json = "{}";

  // Inverse Material Parameter Identification cache
  std::string last_inverse_json = "{}";

  // 35. Modal Vibroacoustics & 3D Ultrasonic NDT Flaw Detector
  std::string acoustics_mat_id = "steel_4340_drivetrain";
  std::string acoustics_mode = "ndt";
  double acoustics_flaw_depth = 19.5;
  double acoustics_flaw_size = 6.5;
  std::unique_ptr<ms::AcousticsModalNdtSolver> acoustics_sim;
  ms::AcousticsNdtPeScene acoustics_pe{};
  std::string last_acoustics_status_json = "{}";
  std::string last_acoustics_modal_json = "{}";

  // 36. Working CRT Television 2.0 (Live P22 Phosphor + Magnet + Degauss) & BLDC / Meissner
  std::string crt2_mode = "crt_tv";
  double crt2_p1 = 25.0;
  double crt2_p2 = 0.0;
  int crt2_pattern = 0;
  std::unique_ptr<ms::CrtV2DevicesSolver> crt2_sim;
  ms::CrtV2DevicesPeScene crt2_pe{};
  std::string last_crt2_status_json = "{}";

  // 37. Deep Chemistry, Galvanic Corrosion, TIG Plasma Arc & 3D Lichtenberg Breakdown Tree
  std::string plasma_mode = "plasma";
  int plasma_preset = 1;
  double plasma_p1 = 48.0;
  double plasma_p2 = 180.0;
  std::unique_ptr<ms::PlasmaChemistrySolver> plasma_sim;
  ms::PlasmaChemistryPeScene plasma_pe{};
  std::string last_plasma_status_json = "{}";

  // 38. Quantum & Atomistic 2.0 (Real-Space Kohn-Sham DFT / ReaxFF MD / 3D Frank-Read DDD)
  std::string q2_mode = "dislocation";
  double q2_p1 = 180.0;
  double q2_p2 = 25.0;
  std::unique_ptr<ms::QuantumDftReaxffDddSolver> q2_sim;
  ms::QuantumDftReaxDddPeScene q2_pe{};
  std::string last_q2_status_json = "{}";

  // 39..50: Material Simulator 4.0 Lazy-Initialized Multiphysics Scenes
  // 39. Ballistics 3.0 (Full 3D Tank Armor Assembly + 6-DOF + Spall Cone)
  std::string tank3_preset = "mbt_apfsds_glacis";
  double tank3_range = 1500.0, tank3_yaw = 15.0, tank3_wind = 8.0;
  bool tank3_era = true;
  int tank3_zone = 0;
  std::unique_ptr<ms::Ballistics3DTankSolver> tank3_sim;
  ms::TankBallistics3DPeScene tank3_pe{};
  std::string last_tank3_json = "{}";

  // 40. Forming & Forging Studio 2.0
  std::string form2_preset = "honeycomb_al";
  double form2_tons = 500.0, form2_spd = 25.0, form2_temp = 20.0;
  std::unique_ptr<ms::FormingForgingStudioSolver> form2_sim;
  ms::FormingStudioPeScene form2_pe{};
  std::string last_form2_json = "{}";

  // 41. Virtual Machining & Thermal Joining 3.0
  std::string mach3_mode = "solder_meniscus";
  double mach3_p1 = 245.0, mach3_p2 = 24.0;
  int mach3_mat = 0;
  std::unique_ptr<ms::MachiningJoiningV3Solver> mach3_sim;
  ms::MachiningJoiningV3PeScene mach3_pe{};
  std::string last_mach3_json = "{}";

  // 42. Civil & Building Eurocode Calculator + Asphalt 2.0
  std::string civ3_preset = "balcony_rebar";
  double civ3_p1 = 2.2, civ3_p2 = 5.0, civ3_sf = 2.0;
  std::unique_ptr<ms::CivilBuildingAsphaltV3Solver> civ3_sim;
  ms::CivilAsphaltV3PeScene civ3_pe{};
  std::string last_civ3_json = "{}";

  // 43. Automotive Engineering Workshop 2.0
  std::string auto2_preset = "brake_disc_850c";
  double auto2_p1 = 250.0, auto2_p2 = 1850.0;
  int auto2_mat = 0;
  std::unique_ptr<ms::AutomotiveWorkshopV2Solver> auto2_sim;
  ms::AutoWorkshopV2PeScene auto2_pe{};
  std::string last_auto2_json = "{}";

  // 44. Working Devices & Electronics 3.0 (Real X-Ray / CRT Implosion / Busbar SC)
  std::string dev3_mode = "xray_tube";
  double dev3_p1 = 120.0, dev3_p2 = 24.0;
  int dev3_z = 26;
  std::unique_ptr<ms::DevicesXrayCrt3Solver> dev3_sim;
  ms::DevicesXrayCrt3PeScene dev3_pe{};
  std::string last_dev3_json = "{}";

  // 45. Soft Matter, Paper Wetting, 3D Kevlar Weave & Granular DEM
  std::string soft_mode = "kevlar_weave";
  double soft_p1 = 365.0, soft_p2 = 16.0;
  std::unique_ptr<ms::SoftPaperTextileDemSolver> soft_sim;
  ms::SoftDemPeScene soft_pe{};
  std::string last_soft_json = "{}";

  // 46. Coupled FSI, Water Hammer, Leidenfrost Quench & Aeroelastic Flutter
  std::string fsi_mode = "leidenfrost_quench";
  double fsi_p1 = 900.0, fsi_p2 = 1.0;
  std::unique_ptr<ms::FsiLeidenfrostFlutterSolver> fsi_sim;
  ms::FsiLeidenfrostPeScene fsi_pe{};
  std::string last_fsi_json = "{}";

  // 47. Interactive CALPHAD Alloy Designer, H-Embrittlement & Concrete Hydration
  std::string alloy_mode = "alloy_designer";
  double alloy_c = 0.42, alloy_cr = 2.2, alloy_cool = 65.0;
  std::unique_ptr<ms::AlloyDesignerChemV2Solver> alloy_sim;
  ms::AlloyDesignerChemPeScene alloy_pe{};
  std::string last_alloy_json = "{}";

  // 48. Quantum 3.0 (3D KS Orbitals, Atom->Macro Bridge, Neutron Radiation Cascade)
  std::string q3_mode = "dft_3d_orbitals";
  int q3_orb = 2;
  double q3_pka = 15.0, q3_dpa = 2.5;
  std::unique_ptr<ms::QuantumV3RadiationSolver> q3_sim;
  ms::QuantumV3RadiationPeScene q3_pe{};
  std::string last_q3_json = "{}";

  // 49. Generative Inverse Design Pareto Front
  double pareto_load = 45.0, pareto_sf = 2.0, pareto_budget = 85.0;
  ms::GenerativeDesignResult pareto_res{};
  bool pareto_ready = false;
  ms::GenerativeParetoPeScene pareto_pe{};
  std::string last_pareto_json = "{}";

  // 50. Unified Freeform 3D Sandbox + A/B Material Comparison + Live Virtual Sensors
  std::string sbx_template = "ab_material_duel";
  std::string sbx_mat_a = "steel_4340_drivetrain";
  std::string sbx_mat_b = "ti_6al_4v";
  std::string sbx_emitter = "press";
  double sbx_intensity = 1.2;
  std::unique_ptr<ms::UnifiedSandboxSensorsSolver> sbx_sim;
  ms::UnifiedSandboxAbPeScene sbx_pe{};
  std::string last_sbx_json = "{}";
  std::string last_sbx_sensors_json = "{}";

  // --- Material Simulator 5.0 State (Scenes 51..62 -> 63 total PE 3D scenes!) ---
  std::string afem_preset = "gear_contact"; double afem_load = 65.0, afem_err = 1.0, afem_temp = 120.0;
  std::unique_ptr<ms::AdaptiveFemV2Solver> afem_sim; ms::GenericNodeBlockPeScene afem_pe{}; std::string last_afem_json = "{}";

  std::string pf3_mode = "dynamic_branching"; double pf3_load = 28.0, pf3_gc = 12.0;
  std::unique_ptr<ms::PhaseField3DXfemSolver> pf3_sim; ms::GenericNodeBlockPeScene pf3_pe{}; std::string last_pf3_json = "{}";

  double exj_load = 65.0, exj_err = 0.5;
  ms::ExactJobResult exj_res{}; bool exj_ready = false; double exj_anim = 0.0;
  ms::GenericNodeBlockPeScene exj_pe{}; std::string last_exj_json = "{}";

  std::string cad5_part = "differential_carrier"; double cad5_load = 35.0;
  std::unique_ptr<ms::CadStepTetMesher> cad5_sim; ms::GenericNodeBlockPeScene cad5_pe{}; std::string last_cad5_json = "{}";

  int cnc5_mat = 0; double cnc5_rpm = 4800.0, cnc5_ap = 2.4, cnc5_feed = 640.0;
  std::unique_ptr<ms::Cnc5AxisGCodeSolver> cnc5_sim; ms::GenericNodeBlockPeScene cnc5_pe{}; std::string last_cnc5_json = "{}";

  double pr3_tons = 2000.0, pr3_slow = 1.0; int pr3_punch = 0, pr3_preset = 0;
  std::unique_ptr<ms::PressMultilayerV3Solver> pr3_sim; ms::GenericNodeBlockPeScene pr3_pe{}; std::string last_pr3_json = "{}";

  std::string dev4_mode = "ice_cylinder"; double dev4_drive = 4800.0, dev4_load = 1.2;
  std::unique_ptr<ms::WorkingDevicesV4Solver> dev4_sim; ms::GenericNodeBlockPeScene dev4_pe{}; std::string last_dev4_json = "{}";

  std::string bld_preset = "skyscraper_pancake"; double bld_pga = 0.42, bld_ov = 1.35, bld_sat = 0.85;
  std::unique_ptr<ms::BuildingCollapseSoilSolver> bld_sim; ms::GenericNodeBlockPeScene bld_pe{}; std::string last_bld_json = "{}";

  int rd3_veh = 0; double rd3_load = 135.0, rd3_temp = 45.0, rd3_moist = 0.55; bool rd3_geo = true;
  std::unique_ptr<ms::RoadPavementV3Solver> rd3_sim; ms::GenericNodeBlockPeScene rd3_pe{}; std::string last_rd3_json = "{}";

  std::string bal4_ammo = "tandem_heat"; double bal4_vel = 1650.0, bal4_obliq = 45.0; int bal4_pack = 0;
  std::unique_ptr<ms::BallisticsCompositeV4Solver> bal4_sim; ms::GenericNodeBlockPeScene bal4_pe{}; std::string last_bal4_json = "{}";

  std::string cea_mode = "combustion_ddt"; double cea_p1 = 1.0, cea_p2 = 0.0;
  std::unique_ptr<ms::ThermoChemCeaSolver> cea_sim; ms::GenericNodeBlockPeScene cea_pe{}; std::string last_cea_json = "{}";

  std::string qb4_mode = "dft_phonon"; int qb4_idx = 0; double qb4_param = 300.0;
  std::unique_ptr<ms::QuantumDftPhononBioSolver> qb4_sim; ms::GenericNodeBlockPeScene qb4_pe{}; std::string last_qb4_json = "{}";
  // 63: Multi-Type 3D Bridge 2.0 Structural Mechanics Lab (11 Types x 6 Materials x 7 Scenarios)
  std::string br3_type = "warren_truss";
  std::string br3_mat = "structural_steel";
  std::string br3_scen = "moving_convoy";
  int br3_veh_kind = 0;
  bool br3_show_moment = false;
  double br3_span = 48.0;
  double br3_load = 65.0;
  double br3_haz = 0.45;
  std::unique_ptr<ms::BridgeMechanics3DSolver> br3_sim;
  ms::BridgeMechanicsPeScene br3_pe{};
  std::string last_br3_json = "{}";

  // --- Material Simulator 6.0 State (Scenes 64..68 -> 69 Total PE 3D Scenes!) ---
  std::string pt_mode = "gearbox"; double pt_torque = 620.0, pt_rpm = 3800.0, pt_oil = 1.0; int pt_gear = 1;
  std::unique_ptr<ms::PowertrainCutaway3DSolver> pt_sim; ms::GenericNodeBlockPeScene pt_pe{}; std::string last_pt_json = "{}";

  int cncv_mat = 1; int cncv_tool = 0; double cncv_rpm = 5400.0, cncv_ap = 2.6, cncv_feed = 680.0; bool cncv_cool = false;
  std::unique_ptr<ms::CncVoxelChip3DSolver> cncv_sim; ms::GenericNodeBlockPeScene cncv_pe{}; std::string last_cncv_json = "{}";

  int armr_preset = 0; std::string armr_proj = "120du"; double armr_obliq = 30.0, armr_vel = 0.0;
  std::unique_ptr<ms::ArmorRange3DBuilder> armr_sim; ms::GenericNodeBlockPeScene armr_pe{}; std::string last_armr_json = "{}";

  std::string vlab_test = "tensile"; std::string vlab_mat = "Steel S355"; double vlab_temp = 20.0, vlab_load = 30.0;
  std::unique_ptr<ms::VirtualMaterialLabSolver> vlab_sim; ms::GenericNodeBlockPeScene vlab_pe{}; std::string last_vlab_json = "{}";

  std::string crt5_pat = "smpte"; double crt5_kv = 25.0, crt5_mx = 0.0, crt5_my = 0.0, crt5_mt = 0.0;
  std::unique_ptr<ms::InteractiveCrtV5Solver> crt5_sim; ms::GenericNodeBlockPeScene crt5_pe{}; std::string last_crt5_json = "{}";

  // --- Material Simulator 7.0 State (Scenes 69..77 -> 78 Total PE 3D Scenes!) ---
  std::string cad7_preset = "bracket"; std::string cad7_mat = "AISI 4340 Steel"; double cad7_load = 220.0, cad7_temp = 25.0; int cad7_mode = 0;
  std::unique_ptr<ms::CadDropFracture3DSolver> cad7_sim; ms::GenericNodeBlockPeScene cad7_pe{}; std::string last_cad7_json = "{}";

  std::string bld7_sys = "izba"; std::string bld7_soil = "clay"; int bld7_stories = 3, bld7_piles = 6; double bld7_pile_len = 6.0, bld7_balc_mm = 180.0, bld7_snow = 4.0, bld7_pga = 0.0;
  std::unique_ptr<ms::BuildingIzbaCollapse3DSolver> bld7_sim; ms::GenericNodeBlockPeScene bld7_pe{}; std::string last_bld7_json = "{}";

  std::string prs7_spec = "glass"; double prs7_tonnes = 500.0, prs7_speed = 22.0; bool prs7_drop = false;
  std::unique_ptr<ms::HydraulicPressCrash3DSolver> prs7_sim; ms::GenericNodeBlockPeScene prs7_pe{}; std::string last_prs7_json = "{}";

  std::string tnk7_ammo = "du"; std::string tnk7_zone = "ufp"; double tnk7_range = 1500.0, tnk7_az = 15.0; bool tnk7_era = true;
  std::unique_ptr<ms::TankXrayBallistics3DSolver> tnk7_sim; ms::GenericNodeBlockPeScene tnk7_pe{}; std::string last_tnk7_json = "{}";

  std::string asp7_conv = "120t"; double asp7_temp = 42.0, asp7_water = 0.70, asp7_spd = 45.0; int asp7_cyc = 20; bool asp7_brake = false;
  std::unique_ptr<ms::AsphaltFrostConvoy3DSolver> asp7_sim; ms::GenericNodeBlockPeScene asp7_pe{}; std::string last_asp7_json = "{}";

  std::string sft7_scen = "kevlar"; double sft7_load = 120.0, sft7_moist = 20.0;
  std::unique_ptr<ms::SoftFiberRopePaper3DSolver> sft7_sim; ms::GenericNodeBlockPeScene sft7_pe{}; std::string last_sft7_json = "{}";

  std::string dev7_mode = "motor"; double dev7_drive = 400.0, dev7_load = 65.0; bool dev7_fault = false;
  std::unique_ptr<ms::EmLaserQuantum3DSolver> dev7_sim; ms::GenericNodeBlockPeScene dev7_pe{}; std::string last_dev7_json = "{}";

  std::string ex7_bench = "le1"; double ex7_tol = 0.5;
  std::unique_ptr<ms::AdaptiveExactCompareSolver> ex7_sim; ms::GenericNodeBlockPeScene ex7_pe{}; std::string last_ex7_json = "{}";

  std::unique_ptr<ms::DriveSimMapEditorBridge> map7_sim; ms::GenericNodeBlockPeScene map7_pe{}; std::string last_map7_json = "{}";

  // --- Material Simulator 8.0 State (Scenes 78..85 -> 86 Total PE 3D Scenes + Virtual Probes!) ---
  struct VirtualProbe3D {
    std::string kind;
    double x = 0.0, y = 0.0, z = 0.0;
    double reading = 0.0;
    std::string unit;
  };
  int probe_mode = 0;  // 0=Off, 1=StrainGauge(uE), 2=Thermocouple(C), 3=LaserRuler(mm)
  std::vector<VirtualProbe3D> virtual_probes;
  std::string last_probes_json = "[]";

  std::string sfem8_preset = "beam", sfem8_bc = "cantilever", sfem8_mat = "steel_4340_drivetrain";
  double sfem8_load = 25.0; bool sfem8_tet10 = false;
  std::unique_ptr<ms::SparseFemModal3DSolver> sfem8_sim; ms::GenericNodeBlockPeScene sfem8_pe{}; std::string last_sfem8_json = "{}";
  std::shared_ptr<fs::Object3D> sfem8_glb_overlay;

  std::string dest8_tool = "blast"; double dest8_power = 1.2;
  std::unique_ptr<ms::UnifiedDestructionSandbox3DSolver> dest8_sim; ms::GenericNodeBlockPeScene dest8_pe{}; std::string last_dest8_json = "{}";

  std::string code8_elem = "rc_slab"; double code8_span = 6.0, code8_thick = 220.0, code8_load = 5.0, code8_fck = 30.0;
  std::unique_ptr<ms::StructuralCodeCheckCad3DSolver> code8_sim; ms::GenericNodeBlockPeScene code8_pe{}; std::string last_code8_json = "{}";

  std::string veh8_proto = "odb64", veh8_alloy = "dp600"; double veh8_speed = 64.0, veh8_mass = 1580.0; bool veh8_cage = true;
  std::unique_ptr<ms::VehicleChassisFatigue3DSolver> veh8_sim; ms::GenericNodeBlockPeScene veh8_pe{}; std::string last_veh8_json = "{}";

  std::string mega8_scen = "skyscraper"; double mega8_val = 42.0, mega8_dim = 450.0; bool mega8_mit = true;
  std::unique_ptr<ms::MegastructuresGeomech3DSolver> mega8_sim; ms::GenericNodeBlockPeScene mega8_pe{}; std::string last_mega8_json = "{}";

  std::string aero8_scen = "submersible"; double aero8_p1 = 4000.0, aero8_p2 = 127.0; bool aero8_adv = false;
  std::unique_ptr<ms::NavalAerospaceExtreme3DSolver> aero8_sim; ms::GenericNodeBlockPeScene aero8_pe{}; std::string last_aero8_json = "{}";

  std::string qtb8_mode = "tdse"; double qtb8_p1 = 2.5, qtb8_p2 = 0.8; bool qtb8_shield = true;
  std::unique_ptr<ms::QuantumTdseFdtdBattery3DSolver> qtb8_sim; ms::GenericNodeBlockPeScene qtb8_pe{}; std::string last_qtb8_json = "{}";

  std::string fit8_model = "johnson_cook"; double fit8_noise = 1.5;
  std::unique_ptr<ms::LabCurveFittingStudioSolver> fit8_sim; ms::GenericNodeBlockPeScene fit8_pe{}; std::string last_fit8_json = "{}";

  // --- Tube Shell Mechanics & DriveSim Roadside Impact (Scenes 86..87 -> 88 Total PE 3D Scenes!) ---
  std::string tube9_mode = "bending_kink", tube9_sec = "circular", tube9_alloy = "s235_galv";
  double tube9_d_mm = 60.0, tube9_t_mm = 2.2, tube9_load = 0.95, tube9_twist = 0.45, tube9_press = 0.0;
  std::unique_ptr<ms::MetalTubeShell3DSolver> tube9_sim; ms::MetalTubePeScene tube9_pe{}; std::string last_tube9_json = "{}";

  std::string road9_prop = "sign_205_yield", road9_found = "concrete_socket", road9_veh = "passat_3bg";
  double road9_speed = 65.0, road9_offset = 0.16, road9_bh = 0.54;
  std::unique_ptr<ms::DriveSimRoadsideImpact3DSolver> road9_sim; ms::DriveSimRoadsidePeScene road9_pe{}; std::string last_road9_json = "{}";

  // Scene 88: Full Procedural DriveSim Transit Stop Destruction (89 Total PE 3D Scenes!)
  std::string stop9_var = "standard_38m", stop9_ang = "oblique_35", stop9_veh = "passat_1500", stop9_anc = "bolts_4m12";
  double stop9_speed = 52.0, stop9_width = 3.80; bool stop9_esg = true;
  std::unique_ptr<ms::DriveSimTransitStop3DSolver> stop9_sim; ms::DriveSimTransitStopPeScene stop9_pe{}; std::string last_stop9_json = "{}";

  // Scene 89: Realistic Multi-Type Polygonal Glass Fracture (90 Total Live PE 3D Scenes!)
  std::string glass9_mat = "laminated_windshield", glass9_imp = "headform_40kmh";
  double glass9_energy = 1.0, glass9_temp = 20.0, glass9_thick = 5.0; bool glass9_tint = false;
  std::unique_ptr<ms::GlassFracture3DSolver> glass9_sim; ms::GlassFracturePeScene glass9_pe{}; std::string last_glass9_json = "{}";

  // Scene 90: SOTA 9.0 500-Ton Industrial Hydraulic Press Multi-Material Lab
  std::string press9_spec = "glass_esg";
  double press9_tonnage = 300.0, press9_speed = 16.0; bool press9_retract = true;
  std::unique_ptr<ms::HydraulicPressSota9Solver> press9_sim; ms::HydraulicPressSota9PeScene press9_pe{}; std::string last_press9_json = "{}";

  // Scene 91: Museum-Scale Renault FT-17 (alexeyw/renault-ft-by-code No. 73523) 3D Armor & Ballistics 5.0
  std::string ft10_proj = "37mm_aphe", ft10_armor = "ft17_riveted", ft10_zone = "hull_side";
  double ft10_obliq = 15.0, ft10_range = 150.0; bool ft10_xray = true;
  std::unique_ptr<ms::RenaultFtBallistics5Solver> ft10_sim; ms::RenaultFtBallistics5PeScene ft10_pe{}; std::string last_ft10_json = "{}";

  // Scene 92: Brick-by-Brick, 9-Story Panel High-Rise & Long 4-Entrance GDR WBS 70 Plattenbau 5.0!
  std::string rebar10_preset = "wbs70_gdr";
  double rebar10_load = 12.0, rebar10_ratio = 0.85, rebar10_grade = 7.5; bool rebar10_auto = true;
  bool rebar10_user_interacted = false;
  std::unique_ptr<ms::StructuralCollapseRebar3DSolver> rebar10_sim; ms::StructuralCollapseRebarPeScene rebar10_pe{}; std::string last_rebar10_json = "{}";

  // Scene 93: DriveSim High+ Trees (Poly Haven CC0 GLBs) vs Supersonic Blast Wave & Mach Stem!
  std::string tb11_preset = "airburst_1kt", tb11_layout = "drivesim_mixed";
  double tb11_yield_kg = 2500.0, tb11_hob_m = 14.0, tb11_soil = 0.65;
  bool tb11_user_interacted = false;
  std::unique_ptr<ms::TreeBlastWave3DSolver> tb11_sim; ms::TreeBlastWavePeScene tb11_pe{}; std::string last_tb11_json = "{}";

  // Scene 94: Complex Industrial & Residential Quarter vs Large East-to-West Blast Wave!
  std::string ub12_preset = "airburst_15kt_east";
  double ub12_yield_t = 15000.0, ub12_standoff_m = 1100.0, ub12_strength = 1.0;
  int ub12_view = 0;
  bool ub12_user_interacted = false;
  std::unique_ptr<ms::UrbanBlastWave3DSolver> ub12_sim; ms::UrbanBlastWavePeScene ub12_pe{}; std::string last_ub12_json = "{}";

  // Scene 95: Powerful Underground Explosion — 3D Geological Cutaway, Factory Hall, Cratering & Subsidence!
  std::string ug13_preset = "optimum_crater_1kt", ug13_rock = "desert_alluvium", ug13_facility = "factory_workshop";
  double ug13_yield_t = 1000.0, ug13_dob_m = 34.0;
  int ug13_view = 0;
  bool ug13_user_interacted = false;
  std::unique_ptr<ms::UndergroundBlast3DSolver> ug13_sim; ms::UndergroundBlastPeScene ug13_pe{}; std::string last_ug13_json = "{}";

  // Scene 96: 1-Kilometer Earth Rift & Directional Mega-Blast (Row-Charge / Tectonic Fault / Shaped Wedge / Karst)!
  std::string kr14_tech = "row_charge_canal";
  double kr14_yield_kt = 105.0, kr14_len_m = 1000.0, kr14_dob_m = 62.0, kr14_delay_s = 0.15;
  int kr14_view = 0;
  bool kr14_user_interacted = false;
  std::unique_ptr<ms::KilometerRift3DSolver> kr14_sim; ms::KilometerRiftPeScene kr14_pe{}; std::string last_kr14_json = "{}";

  // Scene 97: Deep 3D Microsecond Armor Penetration & Multi-Layer Composite Cutaway Lab!
  std::string da15_armor = "modern_mbt_chobham_era", da15_proj = "apfsds_120_dm53";
  double da15_obliq_deg = 25.0, da15_vel_scale = 1.0, da15_time_us_s = 140.0;
  bool da15_cutaway = true;
  int da15_view = 0;
  bool da15_user_interacted = false;
  std::unique_ptr<ms::DeepArmorPenetration3DSolver> da15_sim; ms::DeepArmorPenetrationPeScene da15_pe{}; std::string last_da15_json = "{}";

  // Scene 98 (DriveSim 3.2.0 Core): ZOB Baunatal Umlaufsperre Railing Destruction + Real DriveSim Vehicle GLBs!
  std::string zob16_layout = "north_platform_chicane", zob16_veh = "passat3bg", zob16_anchor = "cast_in_sleeve", zob16_scen = "frontal_chicane_breach";
  double zob16_speed_kmh = 46.0, zob16_steel_mpa = 235.0;
  int zob16_view = 0;
  bool zob16_user_interacted = false;
  std::unique_ptr<ms::ZobBaunatalRailing3DSolver> zob16_sim; ms::ZobBaunatalRailingPeScene zob16_pe{}; std::string last_zob16_json = "{}";

  // Scene 99 (Progressive Engine 0.3.0 Unified Core): Baunatal Proving Street DestructibleWorld3D!
  std::string dw17_scen = "comfort_sign_gauntlet";
  int dw17_veh_kind = 0;
  double dw17_speed_kmh = 54.0, dw17_steel_mpa = 235.0;
  bool dw17_breakaway = true;
  int dw17_view = 0;
  bool dw17_user_interacted = false;
  std::unique_ptr<pe::physics::BaunatalProvingStreet3DSolver> dw17_sim;
  ms::DestructibleWorldPeScene dw17_pe{};
  std::string last_dw17_json = "{}";

  // Scene 100 (Tab #56): 3D Pressurized Rail Tanker Rupture, Fish-Mouth Petalling, FSI Jet & BLEVE!
  std::string tb18_scen = "lpg_bleve_fireball";
  double tb18_press_mpa = 2.8, tb18_thick_mm = 12.0, tb18_temp_c = 540.0, tb18_fill = 0.72;
  int tb18_view = 0;
  bool tb18_user_interacted = false;
  std::unique_ptr<ms::PressurizedTankBleve3DSolver> tb18_sim;
  ms::TankBlevePeScene tb18_pe{};
  std::string last_tb18_json = "{}";

  // Scene 101 (Tab #57): 3D High-Speed Rail / Tram Consist Derailment, S54 Rail Buckling, Arc Flash & PE 0.3.0 Glass!
  std::string rd19_scen = "curve_overspeed_jackknife";
  double rd19_speed_kmh = 96.0, rd19_temp_c = 34.0, rd19_radius_m = 115.0, rd19_mu = 0.34;
  int rd19_view = 0;
  bool rd19_user_interacted = false;
  std::unique_ptr<ms::RailDerailment3DSolver> rd19_sim;
  ms::RailDerailmentPeScene rd19_pe;
  std::string last_rd19_json = "{}";

  // Scene 102 (Tab #58): 3D Ballistic Armor Regime Tester (Ricochet / Bulge-Dent + Spall / Direct Penetration)!
  std::string at20_proj = "apcbc_steel";
  std::string at20_armor = "rha_300hb";
  double at20_speed_ms = 920.0, at20_obliq_deg = 42.0, at20_thick_mm = 100.0, at20_caliber_mm = 75.0;
  int at20_view = 0;
  bool at20_cutaway = false;
  bool at20_user_interacted = false;
  std::unique_ptr<ms::ArmorRegimeTester3DSolver> at20_sim;
  ms::ArmorRegimeTesterPeScene at20_pe{};
  std::string last_at20_json = "{}";
  std::string last_at20_sweep_json = "{}";

  // Scene 103 (Tab #59): 3D Shaped-Charge (HEAT) / EFP Liner Collapse, ERA Slicing & Composite Armor!
  std::string sc21_preset = "heat_pg7v";
  std::string sc21_armor_array = "era_kontakt5";
  double sc21_caliber_mm = 105.0, sc21_cone_deg = 44.0, sc21_standoff_d = 2.6;
  double sc21_thick_mm = 380.0, sc21_obliq_deg = 25.0;
  int sc21_view = 0;
  bool sc21_cutaway = true;
  bool sc21_user_interacted = false;
  std::unique_ptr<ms::ShapedChargeEra3DSolver> sc21_sim;
  ms::ShapedChargeEraPeScene sc21_pe{};
  std::string last_sc21_json = "{}";
  std::string last_sc21_curve_json = "{}";

  // Scene 104 (Tab #60): 3D Ballistic Rubber & Composite Spall Liner (40x40 Mooney-Rivlin Membrane + 80 Shards + 3 Crew!)
  std::string sl22_liner = "ballistic_rubber";
  std::string sl22_threat = "apfsds";
  double sl22_thick_mm = 35.0, sl22_severity = 1.0, sl22_gap_mm = 30.0;
  int sl22_view = 0;
  bool sl22_cutaway = false;
  bool sl22_user_interacted = false;
  std::unique_ptr<ms::SpallLinerRubber3DSolver> sl22_sim;
  ms::SpallLinerRubberPeScene sl22_pe{};
  std::string last_sl22_json = "{}";
  std::string last_sl22_cone_json = "{}";

  // Scene 105 (Tab #61): 3D Hydrodynamic Ram (HRAM), Cavitation Collapse & Self-Sealing Rubber Fuel Tank!
  std::string hr23_tank = "al_wing_tank";
  std::string hr23_fluid = "jet_a1";
  double hr23_speed_ms = 1150.0, hr23_cal_mm = 20.0, hr23_fill_pct = 95.0, hr23_thick_mm = 3.5;
  int hr23_view = 0;
  bool hr23_cutaway = true;
  bool hr23_user_interacted = false;
  std::unique_ptr<ms::HydrodynamicRam3DSolver> hr23_sim;
  ms::HydrodynamicRamPeScene hr23_pe{};
  std::string last_hr23_json = "{}";
  std::string last_hr23_pressure_json = "{}";

  // Scene 106 (Tab #62): 3D Thermodynamics, TPS Ablation / Aerogel / Steel Burn-Through & Thermal Shock!
  std::string th24_mat = "pica_tps";
  double th24_flux_mw = 6.5, th24_thick_mm = 32.0, th24_spot_mm = 95.0, th24_quench_k = 640.0;
  int th24_view = 0;
  bool th24_cutaway = true;
  bool th24_user_interacted = false;
  std::unique_ptr<ms::ThermalAblationShock3DSolver> th24_sim;
  ms::ThermalAblationShockPeScene th24_pe{};
  std::string last_th24_json = "{}";
  std::string last_th24_hist_json = "{}";

  // Scene 107 (Tab #63): 3D Granular Media (Drucker-Prager Dry Sand, Sandbags, Wet Clay & Gravel Berm)!
  std::string gr25_scenario = "dry_sand";
  double gr25_speed_ms = 620.0, gr25_mass_kg = 2.5, gr25_phi_deg = 33.0, gr25_cohesion_kpa = 0.0;
  int gr25_view = 0;
  bool gr25_user_interacted = false;
  std::unique_ptr<ms::GranularSandbags3DSolver> gr25_sim;
  ms::GranularSandbagsPeScene gr25_pe{};
  std::string last_gr25_json = "{}";
  std::string last_gr25_prof_json = "{}";

  // Scene 108 (Tab #64): 3D Mid-Air Bullet-on-Bullet Collision (1M FPS Macro, Fusion Weld, Splash Corona & Grazing Spin!)
  std::string bc26_preset = "fmj_supersonic_splash";
  double bc26_l_spd = 840.0, bc26_r_spd = 840.0, bc26_cal_mm = 7.62, bc26_off_mm = 0.0;
  int bc26_view = 0;
  bool bc26_user_interacted = false;
  std::unique_ptr<ms::BulletCollision3DSolver> bc26_sim;
  ms::BulletCollisionPeScene bc26_pe{};
  std::string last_bc26_json = "{}";
  std::string last_bc26_energy_json = "{}";

  // Scene 109 (Tab #65): 3D Acoustic Chladni Sand Plate & Cymatics (48x48 Kirchhoff Plate + 12,000 Physical Sand Grains!)
  std::string ch27_plate = "anodized_al";
  double ch27_freq_hz = 540.0, ch27_accel_g = 4.0, ch27_thick_mm = 1.6, ch27_damp = 0.024;
  bool ch27_heatmap = false, ch27_air_waves = false;
  int ch27_view = 0;
  std::unique_ptr<ms::ChladniCymatics3DSolver> ch27_sim;
  ms::ChladniCymaticsPeScene ch27_pe{};
  std::string last_ch27_json = "{}";
  std::string last_ch27_spec_json = "{}";

  // Scene 110 (Tab #66): IPC Interpenetration-Free Barrier Contact & Coulomb Stick-Slip Friction Engine
  std::string ipc28_scenario = "anvil_1000_1";
  std::string ipc28_mode = "ipc_barrier";
  double ipc28_d_hat_mm = 4.0, ipc28_mu_s = 0.65, ipc28_mu_k = 0.42, ipc28_mass_ratio = 1000.0, ipc28_vise_kn = 180.0;
  bool ipc28_show_forces = true;
  int ipc28_view = 0;
  std::unique_ptr<ms::IpcContactBarrier3DSolver> ipc28_sim;
  ms::IpcContactPeScene ipc28_pe{};
  std::string last_ipc28_json = "{}";
  std::string last_ipc28_hist_json = "{}";

  // Scene 111 (Tab #67): Surface Tension, Worthington Crown, Lotus vs Glass, DST Oobleck & Honey Coiling
  std::string sf29_scenario = "worthington_crown";
  double sf29_gamma = 72.8, sf29_theta = 158.0, sf29_speed = 3.6, sf29_temp = 22.0, sf29_conc = 55.0;
  int sf29_view = 0;
  std::unique_ptr<ms::SurfaceTensionOobleck3DSolver> sf29_sim;
  ms::SurfaceFluidPeScene sf29_pe{};
  std::string last_sf29_json = "{}";
  std::string last_sf29_rheo_json = "{}";

  // Scene 112 (Tab #68): 3D PC Case Airflow & Thermal Cooling CFD Lab
  std::string pc30_preset = "balanced_mesh";
  double pc30_in_rpm = 1500.0, pc30_ex_rpm = 1300.0, pc30_cpu_w = 220.0, pc30_gpu_w = 420.0, pc30_dust = 10.0, pc30_amb = 22.0;
  bool pc30_glass = true, pc30_top_in = false, pc30_slice = true;
  int pc30_view = 0;
  std::unique_ptr<ms::PcAirflowCooling3DSolver> pc30_sim;
  ms::PcAirflowPeScene pc30_pe{};
  std::string last_pc30_json = "{}";
  std::string last_pc30_hist_json = "{}";

  // Scene 113 (Tab #69): 3D Salt Crystal Growth, Supersaturation Nucleation & Dendritic Brine Lab
  std::string salt31_species = "cuso4_sapphire";
  double salt31_t_start = 68.0, salt31_t_end = 20.0, salt31_cool = 5.0, salt31_evap = 0.85, salt31_conc = 1.05, salt31_tl = 4.0;
  bool salt31_seed = true, salt31_plume = true;
  int salt31_view = 0;
  std::unique_ptr<ms::SaltCrystalGrowth3DSolver> salt31_sim;
  ms::SaltCrystalPeScene salt31_pe{};
  std::string last_salt31_json = "{}";
  std::string last_salt31_phase_json = "{}";

  // Scene 114 (Tab #70): 2-Way Coupled Fire, Pyrolysis & Eurocode 3 Structural Collapse Lab
  std::string fire32_scen = "bare_steel_warehouse";
  double fire32_hrr = 18.0, fire32_sfrm = 0.0, fire32_load = 0.55, fire32_vent = 0.65, fire32_tl = 3.2;
  bool fire32_sprink = false;
  int fire32_view = 0;
  std::unique_ptr<ms::FirePyrolysisCollapse3DSolver> fire32_sim;
  ms::FireCollapsePeScene fire32_pe{};
  std::string last_fire32_json = "{}";
  std::string last_fire32_hist_json = "{}";

  // Scene 115 (Tab #71): 3D Ferrofluid Rosensweig MHD Spikes & Lenz Eddy-Current Braking Lab
  std::string ferro33_scen = "rosensweig_dish";
  double ferro33_b = 85.0, ferro33_sigma = 29.0, ferro33_chi = 2.6, ferro33_temp_k = 293.0, ferro33_br = 1.42;
  bool ferro33_orbit = true;
  int ferro33_view = 0;
  std::unique_ptr<ms::FerrofluidLenz3DSolver> ferro33_sim;
  ms::FerroLenzPeScene ferro33_pe{};
  std::string last_ferro33_json = "{}";
  std::string last_ferro33_curve_json = "{}";

  // Scene 116 (Tab #72): Long-Term 3D Wood Combustion Multiphysics Hearth Lab
  std::string wood34_species = "seasoned_oak";
  double wood34_mc = 12.0, wood34_diam = 14.0, wood34_air = 0.75, wood34_o2 = 20.9, wood34_tl = 4.5;
  bool wood34_cut = false;
  int wood34_view = 0;
  std::unique_ptr<ms::WoodCombustionLongterm3DSolver> wood34_sim;
  ms::WoodBurningPeScene wood34_pe{};
  std::string last_wood34_json = "{}";
  std::string last_wood34_hist_json = "{}";

  // Scene 117 (Tab #73): 3D Navier-Stokes Air-Mass & Volumetric Smoke CFD Studio
  std::string air35_scen = "buoyant_plume_vortices";
  double air35_buoy = 3.2, air35_vort = 2.8, air35_wind = 0.25;
  bool air35_macc = true, air35_obs = true;
  int air35_view = 0;
  std::unique_ptr<ms::AirFluid3DSolver> air35_sim;
  ms::AirFluidPeScene air35_pe{};
  std::string last_air35_json = "{}";
  std::string last_air35_prof_json = "{}";

  // Scene 118 (Tab #74): 3D Thermo-Viscoplastic Volcanic Lava Flow, Crust Solidification & Ocean Quench Lab
  std::string lava36_scen = "pahoehoe_channel";
  double lava36_temp = 1160.0, lava36_sio2 = 49.0, lava36_rate = 1.2, lava36_slope = 13.0;
  bool lava36_dam = false, lava36_ocean = false;
  int lava36_view = 0;
  std::unique_ptr<ms::VolcanicLava3DSolver> lava36_sim;
  ms::VolcanicLavaPeScene lava36_pe{};
  std::string last_lava36_json = "{}";
  std::string last_lava36_prof_json = "{}";

  // Scene 119 (Tab #75): 3D Liquid Metals & Hand-Melting Alloys Lab (Hg, Ga, Golden Cs, Field's Metal)
  std::string lm37_scen = "gallium_hand_melt";
  double lm37_temp = 36.6, lm37_imp = 1.0, lm37_gam = 1.0, lm37_load = 18.0;
  bool lm37_coal = true;
  bool lm37_oxide = true;
  int lm37_view = 0;
  std::unique_ptr<ms::LiquidMetals3DSolver> lm37_sim;
  ms::LiquidMetalsPeScene lm37_pe{};
  std::string last_lm37_json = "{}";
  std::string last_lm37_prof_json = "{}";

  // Scene 120 (Tab #76): SOTA 3D Solar Photosphere, Sunspot Magnetoconvection & Coronal MHD Lab
  std::string sun38_scen = "sunspot_coronal_loops";
  int sun38_band = 0;
  double sun38_b = 3200.0, sun38_shear = 0.65, sun38_rate = 1.0, sun38_dens = 1.0;
  bool sun38_earth = false;
  int sun38_view = 0;
  std::unique_ptr<ms::SolarSurface3DSolver> sun38_sim;
  ms::SolarSurfacePeScene sun38_pe{};
  std::string last_sun38_json = "{}";
  std::string last_sun38_prof_json = "{}";

  // Scene 121 (Tab #77): 3D M249 SAW 700+ Round Rapid-Fire & Suppressor Meltdown Lab
  std::string m249_scen = "inconel_700_belt";
  int m249_alloy = 0;
  double m249_rds = 750.0, m249_rpm = 800.0, m249_spd = 3.5, m249_wind = 1.2;
  bool m249_cut = false;
  int m249_view = 0;
  std::unique_ptr<ms::M249Meltdown3DSolver> m249_sim;
  ms::M249MeltdownPeScene m249_pe{};
  std::string last_m249_json = "{}";
  std::string last_m249_prof_json = "{}";

  // Scene 122 (Tab #78): 3D Smartphone Multi-Element Aspheric & Tetraprism Computational Optics Lab
  std::string opt_scen = "gullwing_7p_main";
  double opt_fnum = 1.78, opt_field = 0.0, opt_focus = 0.0;
  bool opt_ar = true, opt_ghost = false, opt_spec = true;
  int opt_view = 0;
  std::unique_ptr<ms::SmartphoneOptics3DSolver> opt_sim;
  ms::SmartphoneOpticsPeScene opt_pe{};
  std::string last_opt_json = "{}";
  std::string last_opt_spot_json = "{}";

  // Scene 123 (Tab #79): 3D Supersonic Wind-Tunnel & Optical Schlieren / Shadowgraph / Mach-Diamond Lab
  std::string sch_scen = "bullet_ogive";
  int sch_mode = 0;
  double sch_mach = 2.50, sch_aoa = 0.0, sch_npr = 0.58, sch_knife = 12.0, sch_gain = 1.25;
  int sch_view = 0;
  std::unique_ptr<ms::SupersonicSchlieren3DSolver> sch_sim;
  ms::SupersonicSchlierenPeScene sch_pe{};
  std::string last_sch_json = "{}";
  std::string last_sch_prof_json = "{}";

  // Scene 124 (Tab #80): 3D High-Voltage Lichtenberg Dielectric Breakdown & Thermal Plasma Lab
  std::string diel_scen = "pmma_captured_lightning";
  double diel_kv = 3500.0, diel_eta = 2.35, diel_buoy = 1.0, diel_rate = 1.2;
  int diel_led = 0, diel_view = 0;
  uint32_t diel_seed = 1337u;
  std::unique_ptr<ms::DielectricBreakdown3DSolver> diel_sim;
  ms::DielectricBreakdownPeScene diel_pe{};
  std::string last_diel_json = "{}";
  std::string last_diel_plot_json = "{}";

  // Scene 125 (Tab #81): 3D Soap-Film Thin-Film Spectral Interference & Capillary Bursting Lab
  std::string soap_scen = "giant_soap_bubble";
  double soap_h_nm = 420.0, soap_sigma = 25.0, soap_n = 1.333, soap_drain = 1.0, soap_rr = 0.78, soap_slowmo = 0.015;
  int soap_view = 0;
  std::unique_ptr<ms::SoapFilmOptics3DSolver> soap_sim;
  ms::SoapFilmOpticsPeScene soap_pe{};
  std::string last_soap_json = "{}";
  std::string last_soap_spec_json = "{}";

  // Scene 126 (Tab #82): 3D Relativistic Kerr/Schwarzschild Black Hole Geodesic Raytracing & Lensing Lab
  std::string bh_scen = "gargantua_kerr";
  double bh_spin = 0.96, bh_incl = 80.0, bh_outer = 9.5, bh_dop = 1.0;
  bool bh_rays = false, bh_eht = false;
  int bh_view = 0;
  std::unique_ptr<ms::BlackHoleGR3DSolver> bh_sim;
  ms::BlackHoleGRPeScene bh_pe{};
  std::string last_bh_json = "{}";
  std::string last_bh_plot_json = "{}";

  // Scene 127 (Tab #83): 3D Quantum Wavepacket TDSE, Double-Slit Decoherence, Tunneling & 3D Hydrogen Orbitals Lab
  std::string qm_scen = "double_slit";
  double qm_k0 = 6.5, qm_v0 = 28.0, qm_slit = 0.36;
  bool qm_decohere = false;
  int qm_orbital = 4;  // default 4f_{z^3} multi-ring orbital when switching to 3D orbitals!
  int qm_view = 0;
  std::unique_ptr<ms::QuantumWavepacket3DSolver> qm_sim;
  ms::QuantumWavepacketPeScene qm_pe{};
  std::string last_qm_json = "{}";
  std::string last_qm_plot_json = "{}";

  // Scene 128 (Tab #84): 3D Keller-Miksis Sonoluminescence ("Star in a Jar") & Plesset-Chapman Propeller Micro-Jet Lab
  std::string sono_scen = "star_in_a_jar";
  std::string sono_gas = "argon";
  double sono_atm = 1.35, sono_khz = 26.5, sono_r0 = 4.5, sono_gamma = 1.05, sono_tempc = 20.0;
  int sono_view = 0;
  std::unique_ptr<ms::SonoluminescenceCavitation3DSolver> sono_sim;
  ms::SonoluminescencePeScene sono_pe{};
  std::string last_sono_json = "{}";
  std::string last_sono_plot_json = "{}";

  // Scene 129 (Tab #85): 3D Type-II YBCO Superconductor Meissner Quantum Levitation, Mobius Flux Pinning & LN2 Quench Lab
  std::string sc_scen = "mobius_track";
  std::string sc_mat = "ybco";
  double sc_tempk = 77.0, sc_field = 0.58, sc_gap = 20.0, sc_speed = 1.05, sc_warm = 0.25;
  bool sc_flux = true;
  int sc_view = 0;
  std::unique_ptr<ms::SuperconductorLevitation3DSolver> sc_sim;
  ms::SuperconductorPeScene sc_pe{};
  std::string last_sc_json = "{}";
  std::string last_sc_plot_json = "{}";

  // Scene 130 (Tab #86): 3D Atmospheric Spectral Optics (Double Rainbow, 22 deg Ice Halo) & Volumetric 3D Aurora Lab
  std::string atmo_scen = "aurora_fjord_storm";
  double atmo_kp = 7.5, atmo_drop = 0.55, atmo_sun = 12.0, atmo_rain = 0.95, atmo_rip = 0.35;
  int atmo_view = 0;
  std::unique_ptr<ms::AtmosphericOpticsAurora3DSolver> atmo_sim;
  ms::AtmoOpticsPeScene atmo_pe{};
  std::string last_atmo_json = "{}";
  std::string last_atmo_plot_json = "{}";

  // Scene 131 (Tab #87): 3D ITER/SPARC Tokamak Magnetic Confinement Fusion Plasma Reactor Lab
  std::string tok_scen = "iter_q10_burning";
  double tok_bt = 5.3, tok_ip = 15.0, tok_ti = 14.5, tok_ne = 1.05, tok_aux = 50.0;
  bool tok_cut = true;
  int tok_view = 0;
  std::unique_ptr<ms::TokamakPlasmaFusion3DSolver> tok_sim;
  ms::TokamakFusionPeScene tok_pe{};
  std::string last_tok_json = "{}";
  std::string last_tok_plot_json = "{}";

  // Scene 132 (Tab #88): 3D Crystal Optical Birefringence, Photoelastic Polariscope & Round-Brilliant Diamond Fire Lab
  std::string cry_scen = "photoelastic_brazil_disk";
  double cry_load = 3.2, cry_ana = 90.0, cry_thick = 24.0, cry_pav = 40.75, cry_axis = 45.4;
  bool cry_rays = true;
  int cry_view = 1;
  std::unique_ptr<ms::CrystalBirefringence3DSolver> cry_sim;
  ms::CrystalBirefringencePeScene cry_pe{};
  std::string last_cry_json = "{}";
  std::string last_cry_plot_json = "{}";

  // Scene 133 (Tab #89): 3D Navier-Stokes Laser-Induced Fluorescence (LIF) Fluid Instabilities Lab
  std::string lif_scen = "kelvin_helmholtz_shear";
  double lif_speed = 1.45, lif_atwood = 0.52, lif_vort = 2.6, lif_visc = 0.00018, lif_relief = 0.14;
  int lif_viz = 0, lif_view = 0;
  std::unique_ptr<ms::FluidInstabilitiesLif3DSolver> lif_sim;
  ms::FluidInstabilitiesLifPeScene lif_pe{};
  std::string last_lif_json = "{}";
  std::string last_lif_plot_json = "{}";

  // Scene 134 (Tab #90): 3D LIGO Binary Black Hole Inspiral, Quadrupole Spacetime Strain & GW150914 Chirp Merger Lab
  std::string gw_scen = "gw150914_bbh_merger";
  double gw_m1 = 36.0, gw_m2 = 29.0, gw_dist = 410.0, gw_inc = 25.0, gw_amp = 1.0;
  bool gw_ligo = true;
  int gw_view = 0;
  std::unique_ptr<ms::GravitationalWaves3DSolver> gw_sim;
  ms::GravitationalWavesPeScene gw_pe{};
  std::string last_gw_json = "{}";
  std::string last_gw_plot_json = "{}";

  // Scene 135 (Tab #91): 3D Ultrasonic Phased-Array Acoustic Levitation & Gor'kov Holography Lab
  std::string ac_scen = "single_beam_vortex_trap";
  double ac_freq = 40000.0, ac_press = 2500.0, ac_bead_r = 0.75, ac_bead_rho = 1050.0, ac_holo = 0.0, ac_relief = 0.055;
  int ac_view = 0;
  std::unique_ptr<ms::AcousticLevitation3DSolver> ac_sim;
  ms::AcousticLevitationPeScene ac_pe{};
  std::string last_ac_json = "{}";
  std::string last_ac_plot_json = "{}";

  // Scene 136 (Tab #92): 3D Belousov-Zhabotinsky Chemical Spiral Waves & Gray-Scott Turing Morphogenesis Lab
  std::string rd_scen = "bz_spiral_waves";
  double rd_f = 0.037, rd_k = 0.060, rd_eps = 0.022, rd_diff = 1.0, rd_relief = 0.16;
  int rd_view = 0;
  std::unique_ptr<ms::ReactionDiffusion3DSolver> rd_sim;
  ms::ReactionDiffusionPeScene rd_pe{};
  std::string last_rd_json = "{}";
  std::string last_rd_plot_json = "{}";

  // Scene 137 (Tab #93): 3D CERN LHC CMS Detector, 3.8 T Relativistic Solenoid & Higgs Boson (H -> 4l) Lab
  std::string lhc_scen = "higgs_4mu_golden";
  double lhc_bz = 3.8, lhc_sqrts = 13.6, lhc_ptcut = 1.5;
  int lhc_seed = 2012, lhc_view = 0;
  bool lhc_cut = true;
  std::unique_ptr<ms::LhcHiggsCalorimeter3DSolver> lhc_sim;
  ms::LhcHiggsCalorimeterPeScene lhc_pe{};
  std::string last_lhc_json = "{}";
  std::string last_lhc_plot_json = "{}";

  // Scene 138 (Tab #94): 3D Miura-Ori Space Solar Array, Kresling Bistable Cylinder & Auxetic Metamaterial Lab
  std::string ori_scen = "miura_solar_array";
  double ori_deploy = 0.62, ori_alpha = 60.0, ori_stiff = 1.0;
  int ori_sides = 6, ori_view = 0;
  bool ori_auto = true;
  std::unique_ptr<ms::OrigamiAuxetic3DSolver> ori_sim;
  ms::OrigamiAuxeticPeScene ori_pe{};
  std::string last_ori_json = "{}";
  std::string last_ori_plot_json = "{}";

  // Scene 139 (Tab #95): 3D Earthquake Seismic Waves & Taipei-101 660-Ton Tuned-Mass-Damper + Base-Isolation Lab
  std::string seis_scen = "tmd_resonance_duel";
  double seis_pga = 0.45, seis_freq = 0.80, seis_mu = 0.06, seis_tune = 1.00;
  bool seis_iso = false, seis_tmd = true;
  int seis_view = 0;
  std::unique_ptr<ms::SeismicTmdSkyscraper3DSolver> seis_sim;
  ms::SeismicTmdPeScene seis_pe{};
  std::string last_seis_json = "{}";
  std::string last_seis_plot_json = "{}";

  // Scene 140 (Tab #96): 3D Chaotic Double-Pendulum Ensemble (24 Twin Pendulums) & Lyapunov Butterfly Lab
  std::string dp_scen = "butterfly_ensemble_24";
  double dp_th1 = 135.0, dp_th2 = 135.0, dp_exp = -4.0, dp_mr = 1.0, dp_g = 9.81;
  bool dp_trails = true;
  int dp_view = 0;
  std::unique_ptr<ms::DoublePendulumChaos3DSolver> dp_sim;
  ms::DoublePendulumChaosPeScene dp_pe{};
  std::string last_dp_json = "{}";
  std::string last_dp_plot_json = "{}";

  // Scene 141 (Tab #97): 3D Transformation-Optics Invisibility Cloak, Veselago n=-1 Superlens & Photonic Crystal FDTD Lab
  std::string meta_scen = "invisibility_cloak";
  double meta_wl = 13.5, meta_r2 = 26.0, meta_n = -1.0, meta_loss = 0.03, meta_rel = 0.24;
  bool meta_inten = false;
  int meta_view = 0;
  std::unique_ptr<ms::MetamaterialCloakFdtd3DSolver> meta_sim;
  ms::MetamaterialCloakPeScene meta_pe{};
  std::string last_meta_json = "{}";
  std::string last_meta_plot_json = "{}";

  // Scene 142 (Tab #98): 3D Hypersonic Space-Capsule Atmospheric Reentry, Bow Shock & Radio Blackout Lab
  std::string reen_scen = "apollo_lunar_return";
  double reen_v = 11.0, reen_alt = 58.0, reen_aoa = 18.0, reen_rn = 4.69;
  bool reen_mars = false;
  int reen_view = 0;
  std::unique_ptr<ms::AtmosphericReentry3DSolver> reen_sim;
  ms::AtmosphericReentryPeScene reen_pe{};
  std::string last_reen_json = "{}";
  std::string last_reen_plot_json = "{}";

  // Scene 143 (Tab #99): 3D Symplectic N-Body Colliding Spiral Galaxies & Dark-Matter Rotation Curve Lab
  std::string gal_scen = "antennae_tidal_tails";
  double gal_dm = 1.0, gal_ratio = 0.78, gal_b = 1.35, gal_fric = 0.14, gal_inc = 36.0;
  int gal_view = 0;
  std::unique_ptr<ms::GalaxyMergerNBody3DSolver> gal_sim;
  ms::GalaxyMergerPeScene gal_pe{};
  std::string last_gal_json = "{}";
  std::string last_gal_plot_json = "{}";

  // Scene 144 (Tab #100 - THE 100TH LAB!): 3D Multi-Qubit Bloch Sphere Quantum Computing Lab
  std::string qc_scen = "bell_state_entanglement";
  double qc_rabi = 12.0, qc_detune = 0.0, qc_t1 = 120.0, qc_t2 = 85.0;
  int qc_view = 0;
  std::unique_ptr<ms::QuantumComputingBloch3DSolver> qc_sim;
  ms::QuantumComputingBlochPeScene qc_pe{};

  // Scene 145 (Tab #101): Smartphone Lens Shape Atlas & Stray-Light Ghost Lab
  std::string lens_scen = "biconvex_symmetric";
  std::string lens_glass = "crown_cop";
  double lens_focal = 4.20, lens_fno = 4.00, lens_thick = 1.50, lens_field = 0.0, lens_lam = 587.6;
  bool lens_ar = true, lens_ghosts = false, lens_aspheric = false;
  int lens_view = 0;
  std::unique_ptr<ms::LensShapeAtlasGhost3DSolver> lens_sim;
  ms::LensShapeAtlasPeScene lens_pe{};
  std::string last_qc_json = "{}";
  std::string last_qc_plot_json = "{}";
  std::string last_lens_json = "{}";
  std::string last_lens_plot_json = "{}";

  // Scene 146 (Tab #102): Unscripted Millimeter-Scale WTC 1/2 & Boeing 767-200ER Megasimulation
  std::string wtc_scen = "wtc1_north_aa11";
  double wtc_speed = 198.0;
  int wtc_floor = 96;
  double wtc_fuel = 30000.0;
  double wtc_sfrm = 28.0;
  bool wtc_fire = true;
  bool wtc_intact_sfrm = false;
  bool wtc_cutaway = false;
  double wtc_s4_scale = 1.0;
  int wtc_view = 0;
  std::unique_ptr<ms::WtcMegasim3DSolver> wtc_sim;
  ms::WtcMegasimPeScene wtc_pe{};
  std::string last_wtc_json = "{}";
  std::string last_wtc_plot_json = "{}";
  std::string last_wtc_plan_json = "{}";

  // Scene 147 (Tab #103): Real-Time 3D Photorealistic Burning Paper Lab (nk412/burn, MIT)
  std::string paper_preset = "coated_photo";
  double paper_wind = 0.25;
  double paper_pace = 1.0;
  double paper_draft = 12.0;
  bool paper_fan = false;
  bool paper_day = false;
  int paper_view = 0;
  std::unique_ptr<ms::PaperCombustion3DSolver> paper_sim;
  ms::PaperBurnPeScene paper_pe{};
  std::string last_paper_json = "{}";
  std::string last_paper_plot_json = "{}";

  // Progressive Engine QuasiRay++ (pe_gi) TLAS/BLAS BVH + Surfel GI + 3D Fluid/Caustics state
  fs::gi::PackedScene qr_scene{};
  ms::QuasiRaySceneStats qr_stats{};
  ms::QuasiRayFluidMeta qr_fluid_meta{};
  std::vector<float> qr_fluid_density;
  int qr_scene_kind = 0;  // 0 = Chladni (Scene 109), 1 = Surface Fluid & Glass Caustics (Scene 111)
  std::vector<float> qr_accum_rgb;
  std::vector<uint8_t> qr_rgba;
  std::string last_qr_stats_json = "{}";
  std::string last_qr_cam_json = "{}";
  std::string last_qr_fluid_meta_json = "{}";

  ms::QuasiRayCameraParams computeActiveQuasiRayCamera(double aperture, double focus_dist, double light_rad) {
    ms::QuasiRayCameraParams p{};
    orbit.yaw = orbit.target_yaw;
    orbit.pitch = orbit.target_pitch;
    orbit.zoom = orbit.target_zoom;
    if (qr_scene_kind == 1) {
      if (!sf29_sim) rebuildSf29();
      double tx = 0.0, ty = 0.36, tz = 0.0, dist = 2.25;
      if (sf29_view == 1) { tx = 0.0; ty = 0.42; tz = 0.0; dist = 1.45; }
      else if (sf29_view == 2) { tx = 0.0; ty = 0.28; tz = 0.0; dist = 2.10; }
      else if (sf29_view == 3) { tx = 0.0; ty = 0.38; tz = 0.0; dist = 2.15; }
      if (sf29_pe.camera) {
        positionOrbitCamera(*sf29_pe.camera, tx, ty, tz, dist);
        p.eye = {static_cast<float>(sf29_pe.camera->position.x),
                 static_cast<float>(sf29_pe.camera->position.y),
                 static_cast<float>(sf29_pe.camera->position.z)};
        p.target = {static_cast<float>(edit_cam.x), static_cast<float>(edit_cam.y), static_cast<float>(edit_cam.z)};
      } else {
        p.eye = {1.18f, 1.15f, 1.85f};
        p.target = {0.0f, 0.36f, 0.0f};
      }
    } else {
      if (!ch27_sim) rebuildChladni27(true);
      double tx = -0.06, ty = 0.96, tz = -0.06, dist = 2.18;
      if (ch27_view == 1) { tx = 0.0; ty = 1.05; tz = 0.0; dist = 1.98; }
      else if (ch27_view == 2) { tx = 0.0; ty = 1.07; tz = 0.0; dist = 1.20; }
      else if (ch27_view == 3) { tx = 0.0; ty = 0.96; tz = 0.0; dist = 1.92; }
      if (ch27_pe.camera) {
        positionOrbitCamera(*ch27_pe.camera, tx, ty, tz, dist);
        p.eye = {static_cast<float>(ch27_pe.camera->position.x),
                 static_cast<float>(ch27_pe.camera->position.y),
                 static_cast<float>(ch27_pe.camera->position.z)};
        p.target = {static_cast<float>(edit_cam.x), static_cast<float>(edit_cam.y), static_cast<float>(edit_cam.z)};
      } else {
        p.eye = {0.82f, 2.18f, 1.48f};
        p.target = {static_cast<float>(tx), static_cast<float>(ty), static_cast<float>(tz)};
      }
    }
    p.up = {0.0f, 1.0f, 0.0f};
    p.fov_y_deg = 40.0f;
    const float dx = p.target[0] - p.eye[0];
    const float dy = p.target[1] - p.eye[1];
    const float dz = p.target[2] - p.eye[2];
    const float auto_focus = std::sqrt(dx * dx + dy * dy + dz * dz);
    p.aperture = static_cast<float>(std::clamp(aperture, 0.0, 0.08));
    p.focus_dist = (focus_dist > 0.1) ? static_cast<float>(focus_dist) : std::max(0.35f, auto_focus);
    p.light_angular_radius = static_cast<float>(std::clamp(light_rad, 0.01, 0.35));
    p.exposure = 1.18f;
    return p;
  }

  static std::vector<ms::ArmorLayerSpec> armorPresetById(const std::string& armor_id) {
    if (armor_id == "tank_rha_400") {
      return {{"RHA 400mm", 0.40, 7850.0, 950.0e6, false, false, false, 0.0}};
    }
    if (armor_id == "apc_rha_45") {
      return {{"RHA 45mm", 0.045, 7850.0, 950.0e6, false, false, false, 0.0}};
    }
    if (armor_id == "body_lvl4") {
      return {
          {"SiC Strike Plate", 0.010, 3160.0, 3900.0e6, true, false, false, 0.0},
          {"UHMWPE Backer", 0.012, 970.0, 2600.0e6, false, false, false, 0.0},
      };
    }
    if (armor_id == "body_soft") {
      return {{"Aramid Kevlar", 0.014, 1440.0, 2900.0e6, false, false, false, 0.0}};
    }
    return {
        {"ERA Tile", 0.05, 4200.0, 600.0e6, false, false, true, 0.65},
        {"SiC Ceramic", 0.06, 3160.0, 3900.0e6, true, false, false, 0.0},
        {"RHA Hull", 0.35, 7850.0, 950.0e6, false, false, false, 0.0},
    };
  }

  void rebuildMasonry() {
    if (const auto* brick = ms::findSeedMaterial("clay_brick_common")) {
      ms::MasonryWallConfig cfg;
      cfg.cols = 8;
      cfg.rows = 7;
      cfg.top_surcharge_pa = std::max(0.0, masonry_top_load_mpa) * 1.0e6;
      cfg.lateral_accel_m_s2 = std::max(0.0, masonry_lateral_g);
      masonry_sim = std::make_unique<ms::MasonryWallSimulator>(*brick, cfg);
      masonry_sim->step(0.016);
      masonry_pe = ms::buildMasonryWallPEScene(*masonry_sim);
    }
  }

  void rebuildBallistics() {
    const auto* proj = ms::findSeedProjectile(bal_proj_id);
    if (!proj) proj = ms::findSeedProjectile("120mm_apfsds_wha");
    if (proj) {
      const auto stack = armorPresetById(bal_armor_id);
      const auto res = ms::evaluateTerminalImpact(*proj, stack, bal_range_m, bal_obliq_deg);
      ballistics_pe = ms::buildBallisticsPEScene(*proj, stack, res, bal_obliq_deg);
    }
  }

  void rebuildDrivetrain() {
    if (const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain")) {
      if (const auto* wf = ms::findArchardFatigue("steel_4340_drivetrain")) {
        const auto gres = ms::evaluateGearPairStressWear(*steel, *wf, gear_spec);
        gear_pe = ms::buildDrivetrainGearPEScene(gear_spec, gres, 0.0);
      }
    }
  }

  void rebuildCrt(double bx_t, double by_t) {
    ms::CrtTubeSpec tube;
    tube.anode_voltage_v = std::clamp(crt_anode_kv, 5.0, 35.0) * 1000.0;
    tube.cathode_temp_k = std::clamp(crt_cathode_k, 750.0, 1400.0);
    crt_magnet.z_m = tube.screen_z_m + 0.015;
    const auto triad = ms::simulateColorCrtTriad(tube, bx_t, by_t, crt_magnet, 72);
    crt_pe = ms::buildColorCrtPEScene(tube, triad, crt_magnet);
  }

  void rebuildFem() {
    const auto* mat = ms::findSeedMaterial(fem_mat_id);
    if (!mat) mat = ms::findSeedMaterial("concrete_c30_37");
    if (mat) {
      ms::ContinuumBeam2DConfig fcfg;
      fcfg.length_m = std::clamp(fem_span_m, 0.4, 3.0);
      fcfg.height_m = std::clamp(fem_thick_mm, 20.0, 320.0) * 1e-3;
      fcfg.nx = 14;
      fcfg.ny = 3;
      fcfg.top_surface_pressure_pa = std::max(0.0, fem_load_kpa) * 1000.0;
      fcfg.enable_fracture = true;
      fem_sim = std::make_unique<ms::ContinuumFem2DSolver>(*mat, fcfg);
      fem_sim->step(0.012);
      fem_pe = ms::buildContinuumFem2DPEScene(*fem_sim, 6.0);
    }
  }

  void rebuildLaser() {
    if (const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain")) {
      ms::Thermomechanical2DConfig lcfg;
      lcfg.nx = 32;
      lcfg.ny = 20;
      lcfg.source_power_w = std::clamp(laser_power_w, 25.0, 3000.0);
      lcfg.scan_speed_x_m_s = std::clamp(laser_scan_mm_s, 1.0, 90.0) * 1e-3;
      laser_sim = std::make_unique<ms::CoupledThermomechanical2DSolver>(*steel, lcfg);
      laser_sim->step(0.15);
      laser_pe = ms::buildThermomechanicalPEScene(*laser_sim);
    }
  }

  void rebuildRcSlab() {
    ms::RcSlabSpec rc;
    rc.surface_load_pa = std::max(1.0, rc_load_kpa) * 1000.0;
    const auto rres = ms::evaluateReinforcedConcreteSlab(rc);
    rc_pe = ms::buildRcSlabPEScene(rc, rres);
  }

  void rebuildPress() {
    const auto* mat = ms::findSeedMaterial(press_mat_id);
    if (!mat) mat = ms::findSeedMaterial("al_6061_t6");
    if (mat) {
      const auto* jc = ms::findJohnsonCook(press_mat_id);
      press_sim = std::make_unique<ms::HydraulicPressSpecimenSolver>(*mat, jc, press_cfg);
      press_pe = ms::buildHydraulicPressPEScene(*press_sim, press_cfg);
    }
  }

  void rebuildHpdc() {
    hpdc_res = ms::evaluateHpdcCasting(hpdc_spec);
    hpdc_phase = 0.0;
    hpdc_pe = ms::buildHpdcDieCastingPEScene(hpdc_spec, hpdc_res, hpdc_phase);
  }

  void rebuildMpmBallistics() {
    ms::MpmBallisticsConfig cfg;
    cfg.preset = ms::parseBallisticPreset(mpm_bal_preset);
    cfg.impact_velocity_m_s = mpm_bal_vel;
    cfg.obliquity_deg = mpm_bal_obliq;
    cfg.mode = ms::SimulationMode::RealTime;
    mpm_bal_sim = std::make_unique<ms::MlsMpmBallisticsImpactSolver>(cfg);
    mpm_bal_pe = ms::buildMpmBallisticsPEScene(*mpm_bal_sim);
  }

  void rebuildArch3D() {
    ms::ArchSandbox3DConfig cfg;
    cfg.preset = ms::parseArchPreset3D(arch3d_preset);
    cfg.roof_or_deck_load_kpa = arch3d_load_kpa;
    cfg.seismic_accel_m_s2 = arch3d_seismic_g;
    arch3d_sim = std::make_unique<ms::Architecture3DSolver>(cfg);
    arch3d_pe = ms::buildArchitecture3DPEScene(*arch3d_sim);
  }

  void rebuildCnc3D() {
    const auto* mat = ms::findSeedMaterial(cnc3d_mat_id);
    const auto* jc = ms::findJohnsonCook(cnc3d_mat_id);
    if (!mat || !jc) {
      mat = ms::findSeedMaterial("ti_6al_4v");
      jc = ms::findJohnsonCook("ti_6al_4v");
    }
    if (mat && jc) {
      ms::CncContour3DConfig cfg;
      cfg.preset = ms::parseCncToolpathPreset(cnc3d_preset);
      cfg.cutting_speed_m_s = std::clamp(cnc3d_speed_m_s, 0.5, 12.0);
      cfg.depth_of_cut_m = std::clamp(cnc3d_depth_mm, 1.5, 16.0) * 1e-3;
      cnc3d_sim = std::make_unique<ms::CncContour3DSolver>(*mat, *jc, cfg);
      cnc3d_pe = ms::buildCncContour3DPEScene(*cnc3d_sim);
    }
  }

  void rebuildFem3D() {
    const auto* mat = ms::findSeedMaterial(fem3d_mat_id);
    if (!mat) mat = ms::findSeedMaterial("concrete_c30_37");
    if (mat) {
      ms::ImplicitFem3DConfig cfg;
      cfg.preset = ms::parseImplicitFemPreset3D(fem3d_preset);
      cfg.applied_load_n = std::clamp(fem3d_load_n, 200.0, 400000.0);
      cfg.enable_phase_field = fem3d_enable_pf;
      fem3d_sim = std::make_unique<ms::ImplicitFemPhaseField3DSolver>(*mat, cfg);
      (void)fem3d_sim->solveIncremental(1.0);
      fem3d_pe = ms::buildImplicitFem3DPEScene(*fem3d_sim, fem3d_disp_exag);
    }
  }

  bool loadFem3DCustomMesh(const char* mesh_bytes, int byte_len) {
    if (mesh_bytes == nullptr || byte_len <= 0) return false;
    const auto* mat = ms::findSeedMaterial(fem3d_mat_id);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return false;
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = ms::ImplicitFemPreset3D::CustomStlObjMesh;
    cfg.applied_load_n = std::clamp(fem3d_load_n, 200.0, 400000.0);
    cfg.enable_phase_field = fem3d_enable_pf;
    auto solver = std::make_unique<ms::ImplicitFemPhaseField3DSolver>(*mat, cfg);
    if (!solver->loadCustomStlOrObj(std::string_view(mesh_bytes, static_cast<std::size_t>(byte_len)), 10)) {
      return false;
    }
    (void)solver->solveIncremental(1.0);
    fem3d_sim = std::move(solver);
    fem3d_pe = ms::buildImplicitFem3DPEScene(*fem3d_sim, fem3d_disp_exag);
    return true;
  }

  void rebuildMpm3D() {
    ms::Mpm3DConfig cfg;
    cfg.preset = ms::parseMpm3DPreset(mpm3d_preset);
    cfg.impact_velocity_m_s = std::clamp(mpm3d_vel_m_s, 150.0, 2400.0);
    cfg.obliquity_deg = std::clamp(mpm3d_obliq_deg, 0.0, 65.0);
    mpm3d_sim = std::make_unique<ms::MlsMpm3DContinuumSolver>(cfg);
    mpm3d_pe = ms::buildMpm3DContinuumPEScene(*mpm3d_sim);
  }

  void rebuildBlastFsi() {
    ms::BlastFsiConfig cfg;
    cfg.preset = ms::parseBlastFsiPreset(blast_preset);
    cfg.charge_mass_tnt_kg = std::clamp(blast_tnt_kg, 0.5, 2000.0);
    cfg.wall_strength_scale = std::clamp(blast_wall_str, 0.2, 5.0);
    blast_sim = std::make_unique<ms::BlastEulerFsiSolver>(cfg);
    blast_pe = ms::buildBlastEulerFsiPEScene(*blast_sim);
  }

  void rebuildMaxwell3D() {
    ms::Maxwell3DConfig cfg;
    cfg.preset = ms::parseMaxwell3DPreset(maxwell_preset);
    cfg.drive_current_ka = std::clamp(maxwell_current_ka, 1.0, 2000.0);
    cfg.frequency_khz = std::clamp(maxwell_freq_khz, 1.0, 400.0);
    cfg.guide_bz_mt = std::clamp(maxwell_bz_mt, 0.0, 250.0);
    maxwell_sim = std::make_unique<ms::Maxwell3DPicInductionSolver>(cfg);
    maxwell_pe = ms::buildMaxwell3DPEScene(*maxwell_sim);
  }

  void rebuildAtomMd3D() {
    ms::AtomisticMd3DConfig cfg;
    cfg.potential = ms::parseAtomisticPotential(atom_pot);
    cfg.target_temp_k = std::clamp(atom_temp_k, 50.0, 1800.0);
    cfg.pre_notched = atom_notched;
    atom_sim = std::make_unique<ms::AtomisticMd3DSolver>(cfg);
    atom_sim->step(6, 0.0);
    atom_pe = ms::buildAtomisticMd3DPEScene(*atom_sim);
  }

  void rebuildFftCpfem3D() {
    const auto pot = ms::parseAtomisticPotential(cpfem_pot);
    ms::FftCpfem3DConfig cfg;
    cfg.grid_n = 8;
    cfg.grain_count = 12;
    cfg.applied_strain_xx = std::clamp(cpfem_strain, 0.005, 0.12);
    if (pot == ms::AtomisticPotentialKind::EamFinnisSinclairAl) {
      cfg.c11_gpa = 107.3; cfg.c12_gpa = 60.8; cfg.c44_gpa = 28.3; cfg.crss_tau0_mpa = 108.0;
    } else if (pot == ms::AtomisticPotentialKind::EamFinnisSinclairCu) {
      cfg.c11_gpa = 168.4; cfg.c12_gpa = 121.4; cfg.c44_gpa = 75.4; cfg.crss_tau0_mpa = 78.0;
    } else if (pot == ms::AtomisticPotentialKind::TersoffCovalentSiC) {
      cfg.c11_gpa = 390.0; cfg.c12_gpa = 142.0; cfg.c44_gpa = 256.0; cfg.crss_tau0_mpa = 1250.0;
    }
    cpfem_sim = std::make_unique<ms::FftCpfemPolycrystal3DSolver>(cfg);
    (void)cpfem_sim->solveHomogenization();
    cpfem_pe = ms::buildFftCpfem3DPEScene(*cpfem_sim);
  }

  void rebuildBuilderPeOnly() {
    if (!builder_sim) return;
    if (!builder_selected_id.empty() && !builder_sim->editor().findElement(builder_selected_id)) {
      builder_selected_id.clear();
    }
    if (builder_selected_id.empty() && !builder_sim->states().empty()) {
      builder_selected_id = builder_sim->states().back().id;
    }
    builder_pe = ms::buildWorldBuilderPEScene(*builder_sim, builder_selected_id);
    if (builder_pe.scene) ms::attachUniversalCadClipPatch(*builder_pe.scene);
  }

  void rebuildBuilder() {
    builder_sim = std::make_unique<ms::SceneBuilderPhysics>();
    builder_sim->loadTemplate(builder_template);
    builder_sim->setLoads(builder_load_kpa, builder_seismic_g);
    builder_sim_running = false;
    builder_selected_id.clear();
    rebuildBuilderPeOnly();
  }

  void rebuildWater3D() {
    ms::Fluid3DConfig cfg;
    cfg.preset = ms::parseFluid3DPreset(water3d_preset);
    cfg.base_heater_temp_k = std::clamp(water3d_base_temp_k, 180.0, 650.0);
    cfg.resolution_scale = 1;
    water3d_sim = std::make_unique<ms::Fluid3DPhaseSolver>(cfg);
    water3d_pe = ms::buildFluid3DPhasePEScene(*water3d_sim);
    if (water3d_pe.scene) ms::attachUniversalCadClipPatch(*water3d_pe.scene);
  }

  void rebuildBlast3D() {
    ms::Blast3DConfig cfg;
    cfg.preset = ms::parseBlast3DPreset(blast3d_preset);
    cfg.charge_tnt_kg = std::clamp(blast3d_tnt_kg, 1.0, 5000.0);
    cfg.wall_strength_scale = std::clamp(blast3d_wall_str, 0.2, 5.0);
    blast3d_sim = std::make_unique<ms::Blast3DCombustionSolver>(cfg);
    blast3d_pe = ms::buildBlast3DCombustionPEScene(*blast3d_sim);
    if (blast3d_pe.scene) ms::attachUniversalCadClipPatch(*blast3d_pe.scene);
  }

  void rebuildAssemblyPeOnly() {
    if (!assembly_sim) return;
    assembly_pe = ms::buildAssemblyContactPEScene(*assembly_sim);
    if (assembly_pe.scene) ms::attachUniversalCadClipPatch(*assembly_pe.scene);
  }

  void rebuildAssembly() {
    assembly_sim = std::make_unique<ms::AssemblyContactSolver>();
    assembly_sim->loadPreset(assembly_preset);
    assembly_sim->setBoltPreloadScale(assembly_bolt_scale);
    assembly_sim->setWeldThroatScale(assembly_weld_scale);
    if (assembly_preset == "armor_bolted_rig") {
      assembly_sim->setPrimaryLoad(assembly_load_kn * 1000.0, -4000.0, 0.0);
    } else {
      assembly_sim->setPrimaryLoad(0.0, -assembly_load_kn * 1000.0, 0.25 * assembly_load_kn * 1000.0);
    }
    rebuildAssemblyPeOnly();
  }

  void rebuildCohesive3D() {
    ms::CohesiveFracture3DConfig cfg;
    cfg.preset = ms::parseCohesiveFracturePreset3D(cohesive_preset);
    cfg.impact_energy_scale = std::clamp(cohesive_energy_scale, 0.2, 3.0);
    cfg.friction_mu = std::clamp(cohesive_friction_mu, 0.05, 1.2);
    cfg.fracture_toughness_scale = std::clamp(cohesive_tough_scale, 0.25, 3.0);
    cohesive_sim = std::make_unique<ms::CohesiveFracture3DSolver>(cfg);
    cohesive_pe = ms::buildCohesiveFracture3DPEScene(*cohesive_sim);
    if (cohesive_pe.scene) ms::attachUniversalCadClipPatch(*cohesive_pe.scene);
  }

  void rebuildTet10() {
    const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return;
    ms::Tet10ContactConfig cfg{};
    cfg.preset = ms::parseTet10ContactPreset(tet10_preset);
    cfg.applied_load_n = std::clamp(tet10_load_n, 500.0, 250000.0);
    cfg.friction_mu = std::clamp(tet10_mu, 0.02, 0.90);
    cfg.interference_um = std::clamp(tet10_interf_um, 5.0, 180.0);
    tet10_sim = std::make_unique<ms::Tet10ContactFemSolver>(*mat, cfg);
    (void)tet10_sim->solve();
    tet10_pe = ms::buildTet10ContactPEScene(*tet10_sim);
    if (tet10_pe.scene) ms::attachUniversalCadClipPatch(*tet10_pe.scene);
  }

  void rebuildBallisticsV2() {
    ms::BallisticsV2Config cfg{};
    cfg.mode = ms::parseOrdnanceModeV2(bal2_mode);
    cfg.caliber_mm = std::clamp(bal2_caliber_mm, 30.0, 200.0);
    cfg.cone_half_angle_deg = std::clamp(bal2_cone_deg, 15.0, 40.0);
    cfg.obliquity_deg = std::clamp(bal2_obliq_deg, 0.0, 72.0);
    cfg.enable_era_blocks = bal2_era_on;
    bal2_sim = std::make_unique<ms::BallisticsV2HeatHeFragSolver>(cfg);
    (void)bal2_sim->step(4.0);
    bal2_pe = ms::buildBallisticsV2PEScene(*bal2_sim);
    if (bal2_pe.scene) ms::attachUniversalCadClipPatch(*bal2_pe.scene);
  }

  void rebuildFatigue() {
    const auto* mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return;
    ms::FatigueCreepConfig cfg{};
    cfg.preset = ms::parseFatigueCreepPreset(fat_preset);
    cfg.cyclic_stress_mpa = std::clamp(fat_sigma_a, 20.0, 800.0);
    cfg.mean_stress_mpa = std::clamp(fat_mean, 0.0, 500.0);
    cfg.temperature_k = std::clamp(fat_temp_k, 250.0, 1250.0);
    cfg.corrosion_years = std::clamp(fat_years, 0.0, 60.0);
    cfg.salinity_scale = std::clamp(fat_salinity, 0.0, 3.0);
    fat_sim = std::make_unique<ms::FatigueCreepCorrosionSolver>(*mat, cfg);
    (void)fat_sim->evaluate();
    fat_pe = ms::buildFatigueCrackPEScene(*fat_sim);
    if (fat_pe.scene) ms::attachUniversalCadClipPatch(*fat_pe.scene);
  }

  void rebuildShells() {
    ms::ShellRopeCompositeConfig cfg{};
    cfg.mode = ms::parseShellRopeCompositeMode(shell_mode);
    cfg.load_n = std::clamp(shell_load_n, 10.0, 250000.0);
    cfg.twist_or_heat = shell_twist_heat;
    cfg.material_variant = shell_variant;
    shell_sim = std::make_unique<ms::ShellsRopesCompositesSolver>(cfg);
    (void)shell_sim->step(0.02);
    shell_pe = ms::buildShellsRopesCompositesPEScene(*shell_sim);
    if (shell_pe.scene) ms::attachUniversalCadClipPatch(*shell_pe.scene);
  }

  void rebuildEmDevices() {
    ms::EmDeviceConfig cfg{};
    cfg.mode = ms::parseEmDeviceMode(emdev_mode);
    cfg.field_b_tesla = std::clamp(emdev_b_tesla, 0.1, 8.0);
    cfg.voltage_kv = std::clamp(emdev_kv, 5.0, 250.0);
    cfg.ambient_or_abuse_k = std::clamp(emdev_abuse_k, 290.0, 620.0);
    cfg.bga_delta_t_k = std::clamp(emdev_bga_dt, 20.0, 220.0);
    emdev_sim = std::make_unique<ms::EmDevicesBatteryBgaSolver>(cfg);
    emdev_pe = ms::buildEmDevicesBatteryPEScene(*emdev_sim);
    if (emdev_pe.scene) ms::attachUniversalCadClipPatch(*emdev_pe.scene);
  }

  void rebuildSlmForming() {
    const auto* mat = ms::findSeedMaterial("ti_6al_4v");
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return;
    ms::ManufacturingV2Config cfg{};
    cfg.mode = ms::parseManufacturingV2Mode(slm_mode);
    if (cfg.mode == ms::ManufacturingV2Mode::SlmLaserKeyhole) {
      cfg.laser_power_w = std::clamp(slm_p1, 50.0, 1500.0);
      cfg.scan_speed_mm_s = std::clamp(slm_p2, 100.0, 3500.0);
      cfg.spot_radius_um = std::clamp(slm_p3, 20.0, 180.0);
    } else if (cfg.mode == ms::ManufacturingV2Mode::SheetDeepDrawFld) {
      cfg.punch_stroke_mm = std::clamp(slm_p1, 5.0, 60.0);
      cfg.blank_holder_kn = std::clamp(slm_p2, 5.0, 200.0);
      cfg.sheet_thick_mm = std::clamp(slm_p3, 0.4, 4.5);
    } else {
      cfg.cutting_speed_m_min = std::clamp(slm_p1, 30.0, 500.0);
      cfg.machining_minutes = std::clamp(slm_p2, 1.0, 180.0);
      cfg.feed_mm_tooth = std::clamp(slm_p3, 0.04, 0.45);
    }
    slm_sim = std::make_unique<ms::ManufacturingSlmFormingSolver>(*mat, cfg);
    slm_pe = ms::buildSlmFormingPEScene(*slm_sim);
    if (slm_pe.scene) ms::attachUniversalCadClipPatch(*slm_pe.scene);
  }

  void rebuildQuantumCalphad() {
    ms::QuantumCalphadConfig cfg{};
    cfg.mode = ms::parseQuantumCalphadMode(qcal_mode);
    cfg.crystal = ms::parseCrystalSystemSpec(qcal_crystal);
    cfg.carbon_wt_pct = std::clamp(qcal_carbon, 0.15, 1.10);
    cfg.quench_h_w_m2k = std::clamp(qcal_quench_h, 50.0, 8000.0);
    cfg.temper_temp_k = std::clamp(qcal_temper_k, 295.0, 920.0);
    qcal_sim = std::make_unique<ms::QuantumDftbCalphadSolver>(cfg);
    qcal_pe = ms::buildQuantumCalphadMultiscalePEScene(*qcal_sim, multiscale_zoom);
    if (qcal_pe.scene) ms::attachUniversalCadClipPatch(*qcal_pe.scene);
  }

  void rebuildAutoStudio() {
    ms::AutomotiveStudioConfig cfg{};
    cfg.preset = ms::parseAutomotiveStudioPreset(auto_preset);
    cfg.torque_or_boost = std::clamp(auto_torque, 40.0, 2500.0);
    cfg.rpm = std::clamp(auto_rpm, 500.0, 12000.0);
    cfg.oil_health = std::clamp(auto_oil, 0.1, 1.0);
    auto_sim = std::make_unique<ms::AutomotiveStudioSolver>(cfg);
    auto_pe = ms::buildAutomotiveStudioPEScene(*auto_sim);
    if (auto_pe.scene) ms::attachUniversalCadClipPatch(*auto_pe.scene);
  }

  void rebuildArchTopo() {
    ms::ArchTopoSeismicConfig cfg{};
    cfg.mode = ms::parseArchTopoSeismicMode(arch_topo_mode);
    cfg.target_vol_frac = std::clamp(arch_topo_vf, 0.20, 0.75);
    cfg.load_kn = std::clamp(arch_topo_load_kn, 10.0, 500.0);
    cfg.seismic_pga_g = std::clamp(arch_topo_pga, 0.05, 1.50);
    cfg.topo_preset = std::clamp(arch_topo_sub, 0, 1);
    cfg.quake_record = std::clamp(arch_topo_sub, 0, 1);
    arch_topo_sim = std::make_unique<ms::ArchTopoSeismicSolver>(cfg);
    arch_topo_pe = ms::buildArchTopoSeismicPEScene(*arch_topo_sim);
    if (arch_topo_pe.scene) ms::attachUniversalCadClipPatch(*arch_topo_pe.scene);
  }

  void rebuildCadTet() {
    const auto* mat = ms::findSeedMaterial(cad_tet_mat_id);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return;
    ms::CadTetBenchConfig cfg{};
    cfg.preset = ms::parseCadBenchPartPreset(cad_tet_preset);
    cfg.applied_load_n = std::clamp(cad_tet_load_n, 500.0, 250000.0);
    cfg.torque_nm = std::clamp(cad_tet_torque_nm, 0.0, 3000.0);
    cfg.delta_temp_k = std::clamp(cad_tet_dt_k, 0.0, 400.0);
    cfg.mesh_density = 2;
    cad_tet_sim = std::make_unique<ms::CadTetMesherBench>(*mat, cfg);
    (void)cad_tet_sim->solve();
    cad_tet_pe = ms::buildCadTetBenchPEScene(*cad_tet_sim);
    if (cad_tet_pe.scene) ms::attachUniversalCadClipPatch(*cad_tet_pe.scene);
  }

  void rebuildAcoustics() {
    const auto* mat = ms::findSeedMaterial(acoustics_mat_id);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return;
    ms::AcousticsNdtConfig cfg{};
    cfg.mode = ms::parseAcousticsNdtMode(acoustics_mode);
    cfg.flaw_depth_mm = std::clamp(acoustics_flaw_depth, 4.0, 40.0);
    cfg.flaw_size_mm = std::clamp(acoustics_flaw_size, 0.0, 20.0);
    acoustics_sim = std::make_unique<ms::AcousticsModalNdtSolver>(*mat, cfg);
    acoustics_pe = ms::buildAcousticsNdtPEScene(*acoustics_sim);
    if (acoustics_pe.scene) ms::attachUniversalCadClipPatch(*acoustics_pe.scene);
  }

  void rebuildCrtV2() {
    ms::CrtV2DeviceConfig cfg{};
    cfg.mode = ms::parseCrtV2DeviceMode(crt2_mode);
    if (cfg.mode == ms::CrtV2DeviceMode::CrtTvFullRaster) {
      cfg.anode_kv = std::clamp(crt2_p1, 10.0, 35.0);
      cfg.magnet_moment_am2 = std::clamp(crt2_p2, 0.0, 18.0);
      cfg.test_pattern = std::clamp(crt2_pattern, 0, 2);
    } else if (cfg.mode == ms::CrtV2DeviceMode::BldcMotorElectromag) {
      cfg.stator_current_a = std::clamp(crt2_p1, 5.0, 200.0);
      cfg.motor_rpm = std::clamp(crt2_p2 > 50.0 ? crt2_p2 : 3600.0, 200.0, 14000.0);
    } else {
      cfg.cryo_temp_k = std::clamp(crt2_p1, 40.0, 140.0);
      cfg.track_field_t = std::clamp(crt2_p2 > 0.05 ? crt2_p2 : 0.55, 0.1, 1.5);
    }
    crt2_sim = std::make_unique<ms::CrtV2DevicesSolver>(cfg);
    crt2_pe = ms::buildCrtV2DevicesPEScene(*crt2_sim);
    if (crt2_pe.scene) ms::attachUniversalCadClipPatch(*crt2_pe.scene);
  }

  void rebuildPlasmaChem() {
    ms::PlasmaChemistryConfig cfg{};
    cfg.mode = ms::parsePlasmaChemistryMode(plasma_mode);
    cfg.energetic_preset = std::clamp(plasma_preset, 0, 3);
    if (cfg.mode == ms::PlasmaChemistryMode::GalvanicElectrochemistry) {
      cfg.salinity_mol_l = std::clamp(plasma_p1, 0.02, 5.0);
      cfg.plating_current_a_dm2 = std::clamp(plasma_p2, 0.5, 25.0);
    } else {
      cfg.voltage_kv = std::clamp(plasma_p1, 5.0, 120.0);
      cfg.arc_current_a = std::clamp(plasma_p2, 30.0, 450.0);
    }
    plasma_sim = std::make_unique<ms::PlasmaChemistrySolver>(cfg);
    plasma_pe = ms::buildPlasmaChemistryPEScene(*plasma_sim);
    if (plasma_pe.scene) ms::attachUniversalCadClipPatch(*plasma_pe.scene);
  }

  void rebuildQuantumV2() {
    ms::QuantumV2Config cfg{};
    cfg.mode = ms::parseQuantumV2Mode(q2_mode);
    if (cfg.mode == ms::QuantumV2Mode::KohnShamDftScf) {
      cfg.atomic_z = std::clamp(static_cast<int>(std::round(q2_p1)), 2, 26);
      cfg.compression_ratio = std::clamp(q2_p2, 0.80, 1.15);
    } else if (cfg.mode == ms::QuantumV2Mode::ReaxFfReactiveMd) {
      cfg.temperature_k = std::clamp(q2_p1, 300.0, 2600.0);
    } else {
      cfg.applied_shear_mpa = std::clamp(q2_p1, 20.0, 600.0);
      cfg.grain_size_um = std::clamp(q2_p2, 1.0, 200.0);
    }
    q2_sim = std::make_unique<ms::QuantumDftReaxffDddSolver>(cfg);
    q2_pe = ms::buildQuantumDftReaxDddPEScene(*q2_sim);
    if (q2_pe.scene) ms::attachUniversalCadClipPatch(*q2_pe.scene);
  }

  void rebuildAllScenes() {
    if (!clip_gizmo) clip_gizmo = ms::createClipPlaneGizmo();
    rebuildMasonry();
    rebuildBallistics();
    gear_spec = ms::GearPairSpec{};
    gear_spec.input_torque_nm = 450.0;
    gear_spec.input_rpm = 2500.0;
    gear_spec.friction_coeff = 0.06;
    gear_spec.module_m = 0.004;
    rebuildDrivetrain();
    rebuildCrt(crt_bx_mt * 1e-3, crt_by_mt * 1e-3);
    rebuildFem();
    rebuildLaser();
    rebuildMpmTaylor();
    rebuildMpmCutting();
    rebuildRcSlab();
    rebuildPress();
    rebuildHpdc();
    rebuildMpmBallistics();
    rebuildArch3D();
    rebuildCnc3D();
    rebuildFem3D();
    rebuildMpm3D();
    rebuildBlastFsi();
    rebuildMaxwell3D();
    rebuildAtomMd3D();
    rebuildFftCpfem3D();
    rebuildBuilder();
    rebuildWater3D();
    rebuildBlast3D();
    rebuildAssembly();
    rebuildCohesive3D();
    rebuildBallisticsV2();
    rebuildFatigue();
    rebuildShells();
    rebuildEmDevices();
    rebuildSlmForming();
    rebuildQuantumCalphad();
    // Reset lazy 3.0 & 4.0 solvers so they rebuild cleanly on demand or immediately if active
    auto_sim.reset();
    arch_topo_sim.reset();
    cad_tet_sim.reset();
    acoustics_sim.reset();
    crt2_sim.reset();
    plasma_sim.reset();
    q2_sim.reset();
    tank3_sim.reset();
    form2_sim.reset();
    mach3_sim.reset();
    civ3_sim.reset();
    auto2_sim.reset();
    dev3_sim.reset();
    soft_sim.reset();
    fsi_sim.reset();
    alloy_sim.reset();
    q3_sim.reset();
    pareto_ready = false;
    sbx_sim.reset();
    br3_sim.reset();
    tube9_sim.reset();
    road9_sim.reset();
    stop9_sim.reset();
    glass9_sim.reset();
    press9_sim.reset();
    ft10_sim.reset();
    rebar10_sim.reset();
  }

  void rebuildTank3() {
    ms::TankBallisticsConfig c{};
    c.preset = ms::parseTankBallisticsPreset(tank3_preset);
    c.range_m = tank3_range; c.impact_yaw_deg = tank3_yaw; c.crosswind_m_s = tank3_wind;
    c.era_enabled = tank3_era; c.target_zone = tank3_zone;
    tank3_sim = std::make_unique<ms::Ballistics3DTankSolver>(c);
    tank3_pe = ms::buildTankBallistics3DPEScene(*tank3_sim);
  }
  void rebuildForm2() {
    ms::FormingStudioConfig c{};
    c.preset = ms::parseFormingSpecimenPreset(form2_preset);
    c.press_tonnage_limit_t = form2_tons; c.speed_or_ratio = form2_spd; c.process_temp_c = form2_temp;
    form2_sim = std::make_unique<ms::FormingForgingStudioSolver>(c);
    form2_pe = ms::buildFormingStudioPEScene(*form2_sim);
  }
  void rebuildMach3() {
    ms::MachiningJoiningConfig c{};
    c.mode = ms::parseMachiningJoiningMode(mach3_mode);
    c.power_or_speed = mach3_p1; c.depth_or_angle = mach3_p2; c.material_idx = mach3_mat;
    mach3_sim = std::make_unique<ms::MachiningJoiningV3Solver>(c);
    mach3_pe = ms::buildMachiningJoiningV3PEScene(*mach3_sim);
  }
  void rebuildCiv3() {
    ms::CivilAsphaltV3Config c{};
    c.preset = ms::parseCivilAsphaltV3Preset(civ3_preset);
    c.span_or_axle_val = civ3_p1; c.live_load_or_temp = civ3_p2; c.target_sf = civ3_sf;
    civ3_sim = std::make_unique<ms::CivilBuildingAsphaltV3Solver>(c);
    civ3_pe = ms::buildCivilAsphaltV3PEScene(*civ3_sim);
  }
  void rebuildAuto2() {
    ms::AutoWorkshopV2Config c{};
    c.preset = ms::parseAutoWorkshopV2Preset(auto2_preset);
    c.speed_or_torque = auto2_p1; c.mass_or_decel = auto2_p2; c.material_opt = auto2_mat;
    auto2_sim = std::make_unique<ms::AutomotiveWorkshopV2Solver>(c);
    auto2_pe = ms::buildAutoWorkshopV2PEScene(*auto2_sim);
  }
  void rebuildDev3() {
    ms::DevicesV3Config c{};
    c.mode = ms::parseDevicesV3Mode(dev3_mode);
    c.kv_or_ka = dev3_p1; c.thick_or_strike = dev3_p2; c.target_z = dev3_z;
    dev3_sim = std::make_unique<ms::DevicesXrayCrt3Solver>(c);
    dev3_pe = ms::buildDevicesXrayCrt3PEScene(*dev3_sim);
  }
  void rebuildSoftDem() {
    ms::SoftMatterDemConfig c{};
    c.mode = ms::parseSoftMatterDemMode(soft_mode);
    c.moisture_or_vel = soft_p1; c.tension_or_mu = soft_p2;
    soft_sim = std::make_unique<ms::SoftPaperTextileDemSolver>(c);
    soft_pe = ms::buildSoftDemPEScene(*soft_sim);
  }
  void rebuildFsi() {
    ms::FsiLeidenfrostConfig c{};
    c.mode = ms::parseFsiLeidenfrostMode(fsi_mode);
    c.flow_or_temp = fsi_p1; c.wall_or_press = fsi_p2;
    fsi_sim = std::make_unique<ms::FsiLeidenfrostFlutterSolver>(c);
    fsi_pe = ms::buildFsiLeidenfrostPEScene(*fsi_sim);
  }
  void rebuildAlloy() {
    ms::AlloyChemV2Config c{};
    c.mode = ms::parseAlloyChemV2Mode(alloy_mode);
    c.carbon_wt_pct = alloy_c; c.cr_ni_wt_pct = alloy_cr; c.cooling_rate_k_s = alloy_cool;
    alloy_sim = std::make_unique<ms::AlloyDesignerChemV2Solver>(c);
    alloy_pe = ms::buildAlloyDesignerChemPEScene(*alloy_sim);
  }
  void rebuildQ3() {
    ms::QuantumV3Config c{};
    c.mode = ms::parseQuantumV3Mode(q3_mode);
    c.orbital_or_crystal = q3_orb; c.pka_energy_kev = q3_pka; c.fluence_dpa = q3_dpa;
    q3_sim = std::make_unique<ms::QuantumV3RadiationSolver>(c);
    q3_pe = ms::buildQuantumV3RadiationPEScene(*q3_sim);
  }
  void rebuildPareto() {
    pareto_res = ms::GenerativeDesignOptimizer::optimize({pareto_load, pareto_sf, pareto_budget});
    pareto_pe = ms::buildGenerativeParetoPEScene(pareto_res);
    pareto_ready = true;
  }
  void rebuildSandbox() {
    sbx_sim = std::make_unique<ms::UnifiedSandboxSensorsSolver>();
    sbx_sim->setAbMaterials(sbx_mat_a, sbx_mat_b);
    sbx_sim->loadTemplate(sbx_template);
    sbx_sim->setEmitter(ms::parseSandboxEmitterKind(sbx_emitter), sbx_intensity);
    sbx_pe = ms::buildUnifiedSandboxAbPEScene(*sbx_sim);
  }
  void rebuildAfem() {
    ms::AdaptiveFemV2Config c{}; c.preset = ms::parseAdaptiveFemV2Preset(afem_preset);
    c.load_kn = afem_load; c.target_error_pct = afem_err; c.temp_c = afem_temp;
    afem_sim = std::make_unique<ms::AdaptiveFemV2Solver>(c);
    afem_pe = ms::buildAdaptiveFemV2PEScene(*afem_sim);
  }
  void rebuildPf3() {
    ms::PhaseField3DConfig c{}; c.mode = ms::parsePhaseField3DMode(pf3_mode);
    c.load_mpa = pf3_load; c.gc_j_m2 = pf3_gc;
    pf3_sim = std::make_unique<ms::PhaseField3DXfemSolver>(c);
    pf3_pe = ms::buildPhaseField3DPEScene(*pf3_sim);
  }
  void rebuildExj() {
    ms::ExactJobConfig c{}; c.load_param = exj_load; c.target_rel_error_pct = exj_err;
    exj_res = ms::ExactJobReplayEngine::runExactJob(c);
    exj_pe = ms::buildExactJobReplayPEScene(exj_res, exj_anim);
    exj_ready = true;
  }
  void rebuildCad5() {
    cad5_sim = std::make_unique<ms::CadStepTetMesher>();
    (void)cad5_sim->loadBuiltinPart(cad5_part, cad5_load, 4);
    cad5_pe = ms::buildCadStepTetPEScene(*cad5_sim);
  }
  void rebuildCnc5() {
    ms::Cnc5AxisConfig c{}; c.material_idx = cnc5_mat; c.spindle_rpm = cnc5_rpm; c.depth_ap_mm = cnc5_ap; c.feed_mm_min = cnc5_feed;
    cnc5_sim = std::make_unique<ms::Cnc5AxisGCodeSolver>(c);
    cnc5_pe = ms::buildCnc5AxisGCodePEScene(*cnc5_sim);
  }
  void rebuildPr3() {
    ms::PressV3Config c{}; c.tonnage_limit_t = pr3_tons; c.slowmo_scale = pr3_slow; c.punch_profile = pr3_punch; c.assembly_preset = pr3_preset;
    pr3_sim = std::make_unique<ms::PressMultilayerV3Solver>(c);
    pr3_pe = ms::buildPressMultilayerV3PEScene(*pr3_sim);
  }
  void rebuildDev4() {
    ms::WorkingDeviceV4Config c{}; c.mode = ms::parseWorkingDeviceV4Mode(dev4_mode); c.drive_param = dev4_drive; c.load_param = dev4_load;
    dev4_sim = std::make_unique<ms::WorkingDevicesV4Solver>(c);
    dev4_pe = ms::buildWorkingDevicesV4PEScene(*dev4_sim);
  }
  void rebuildBld() {
    ms::BuildingCollapseConfig c{}; c.preset = ms::parseBuildingCollapsePreset(bld_preset);
    c.seismic_pga_g = bld_pga; c.overload_factor = bld_ov; c.soil_saturation = bld_sat;
    bld_sim = std::make_unique<ms::BuildingCollapseSoilSolver>(c);
    bld_pe = ms::buildBuildingCollapsePEScene(*bld_sim);
  }
  void rebuildRd3() {
    ms::RoadPavementV3Config c{}; c.vehicle_kind = rd3_veh; c.axle_load_kn = rd3_load; c.surface_temp_c = rd3_temp;
    c.subgrade_moisture = rd3_moist; c.geogrid_reinforced = rd3_geo;
    rd3_sim = std::make_unique<ms::RoadPavementV3Solver>(c);
    rd3_pe = ms::buildRoadPavementV3PEScene(*rd3_sim);
  }
  void rebuildBal4() {
    ms::BallisticsV4Config c{}; c.ammo = ms::parseAmmoClassV4(bal4_ammo);
    c.impact_vel_m_s = bal4_vel; c.obliquity_deg = bal4_obliq; c.armor_pack_preset = bal4_pack;
    bal4_sim = std::make_unique<ms::BallisticsCompositeV4Solver>(c);
    bal4_pe = ms::buildBallisticsV4PEScene(*bal4_sim);
  }
  void rebuildCea() {
    ms::ThermoChemCeaConfig c{}; c.mode = ms::parseThermoChemCeaMode(cea_mode); c.equiv_or_temp = cea_p1; c.fuel_or_cell = cea_p2;
    cea_sim = std::make_unique<ms::ThermoChemCeaSolver>(c);
    cea_pe = ms::buildThermoChemCeaPEScene(*cea_sim);
  }
  void rebuildQb4() {
    ms::QuantumBioV4Config c{}; c.mode = ms::parseQuantumBioV4Mode(qb4_mode); c.crystal_or_fluid = qb4_idx; c.temp_or_stretch = qb4_param;
    qb4_sim = std::make_unique<ms::QuantumDftPhononBioSolver>(c);
    qb4_pe = ms::buildQuantumBioV4PEScene(*qb4_sim);
  }
  void rebuildBridge3D() {
    ms::BridgeMechanicsConfig c{};
    c.type = ms::parseBridgeArchType(br3_type);
    c.material = ms::parseBridgeMaterialKind(br3_mat);
    c.scenario = ms::parseBridgeLoadScenario(br3_scen);
    c.vehicle_kind = br3_veh_kind;
    c.span_m = br3_span;
    c.live_load_tons = br3_load;
    c.hazard_intensity = br3_haz;
    br3_sim = std::make_unique<ms::BridgeMechanics3DSolver>(c);
    br3_pe = ms::buildBridgeMechanics3DPEScene(*br3_sim);
  }
  void rebuildPowertrain() {
    ms::PowertrainCutawayConfig c{};
    c.mode = ms::parsePowertrainCutawayMode(pt_mode);
    c.torque_nm = pt_torque; c.rpm = pt_rpm; c.oil_health_01 = pt_oil; c.gear_ratio_idx = pt_gear;
    pt_sim = std::make_unique<ms::PowertrainCutaway3DSolver>(c);
    pt_pe = ms::buildPowertrainCutawayPEScene(*pt_sim);
  }
  void rebuildCncVoxel() {
    ms::CncVoxelChipConfig c{};
    c.material_idx = cncv_mat; c.tool_kind = cncv_tool; c.spindle_rpm = cncv_rpm;
    c.depth_ap_mm = cncv_ap; c.feed_mm_min = cncv_feed; c.coolant_on = cncv_cool;
    cncv_sim = std::make_unique<ms::CncVoxelChip3DSolver>(c);
    cncv_pe = ms::buildCncVoxelChipPEScene(*cncv_sim);
  }
  void rebuildArmorRange() {
    ms::ArmorRangeConfig c{};
    c.preset_id = armr_preset;
    c.projectile = ms::parseArmorProjectileType(armr_proj);
    c.obliquity_deg = armr_obliq;
    c.velocity_override_m_s = armr_vel;
    armr_sim = std::make_unique<ms::ArmorRange3DBuilder>(c);
    armr_pe = ms::buildArmorRangeCutawayPEScene(*armr_sim);
  }
  void rebuildVirtualLab() {
    ms::VirtualTestConfig c{};
    c.test_type = ms::parseVirtualTestType(vlab_test);
    c.material_name = vlab_mat; c.test_temp_c = vlab_temp; c.load_param = vlab_load;
    vlab_sim = std::make_unique<ms::VirtualMaterialLabSolver>(c);
    vlab_pe = ms::buildVirtualMaterialLabPEScene(*vlab_sim);
  }
  void rebuildCrtV5() {
    ms::CrtV5Config c{};
    c.pattern = ms::parseCrtTestPattern(crt5_pat);
    c.anode_kv = crt5_kv; c.magnet_x = crt5_mx; c.magnet_y = crt5_my; c.magnet_strength_mt = crt5_mt;
    crt5_sim = std::make_unique<ms::InteractiveCrtV5Solver>(c);
    crt5_pe = ms::buildInteractiveCrtV5PEScene(*crt5_sim);
  }
  void rebuildCad7() {
    ms::CadDropConfig c{};
    c.preset = ms::parseCadPresetPart(cad7_preset);
    c.material_name = cad7_mat; c.load_kn = cad7_load; c.ambient_temp_c = cad7_temp; c.load_mode = cad7_mode;
    cad7_sim = std::make_unique<ms::CadDropFracture3DSolver>(c);
    cad7_pe = ms::buildCadDropFracturePEScene(*cad7_sim);
  }
  void rebuildBld7() {
    ms::BuildingIzbaConfig c{};
    c.system = ms::parseBuildingSystemType(bld7_sys); c.soil = ms::parseSoilProfileType(bld7_soil);
    c.stories = bld7_stories; c.pile_count = bld7_piles; c.pile_length_m = bld7_pile_len;
    c.balcony_slab_mm = bld7_balc_mm; c.snow_live_kpa = bld7_snow; c.seismic_pga_g = bld7_pga;
    bld7_sim = std::make_unique<ms::BuildingIzbaCollapse3DSolver>(c);
    bld7_pe = ms::buildBuildingIzbaCollapsePEScene(*bld7_sim);
  }
  void rebuildPress7() {
    ms::HydraulicPress500tConfig c{};
    c.specimen = ms::parsePressSpecimenType(prs7_spec); c.max_force_tonnes = prs7_tonnes;
    c.ram_speed_mm_s = prs7_speed; c.drop_hammer_mode = prs7_drop;
    prs7_sim = std::make_unique<ms::HydraulicPressCrash3DSolver>(c);
    prs7_pe = ms::buildHydraulicPressCrashPEScene(*prs7_sim);
  }
  void rebuildTank7() {
    ms::TankXrayConfig c{};
    c.ammo = ms::parseTankAmmoType(tnk7_ammo); c.target_zone = ms::parseTankHitZone(tnk7_zone);
    c.range_m = tnk7_range; c.azimuth_deg = tnk7_az; c.era_enabled = tnk7_era;
    tnk7_sim = std::make_unique<ms::TankXrayBallistics3DSolver>(c);
    tnk7_pe = ms::buildTankXrayBallisticsPEScene(*tnk7_sim);
  }
  void rebuildAsphalt7() {
    ms::AsphaltFrostConfig c{};
    c.convoy = ms::parseHeavyConvoyType(asp7_conv); c.pavement_temp_c = asp7_temp;
    c.water_table_01 = asp7_water; c.freeze_thaw_cycles = asp7_cyc;
    c.emergency_braking = asp7_brake; c.speed_kmh = asp7_spd;
    asp7_sim = std::make_unique<ms::AsphaltFrostConvoy3DSolver>(c);
    asp7_pe = ms::buildAsphaltFrostConvoyPEScene(*asp7_sim);
  }
  void rebuildSoft7() {
    ms::SoftBodyConfig c{};
    c.scenario = ms::parseSoftBodyScenario(sft7_scen);
    c.tension_or_impact = sft7_load; c.moisture_pct = sft7_moist;
    sft7_sim = std::make_unique<ms::SoftFiberRopePaper3DSolver>(c);
    sft7_pe = ms::buildSoftFiberRopePaperPEScene(*sft7_sim);
  }
  void rebuildDev7() {
    ms::EmLaserQuantumConfig c{};
    c.mode = ms::parseQuantumDeviceMode(dev7_mode);
    c.drive_param = dev7_drive; c.load_or_field = dev7_load; c.fault_or_quench = dev7_fault;
    dev7_sim = std::make_unique<ms::EmLaserQuantum3DSolver>(c);
    dev7_pe = ms::buildEmLaserQuantumPEScene(*dev7_sim);
  }
  void rebuildExact7() {
    ms::AdaptiveExactConfig c{};
    c.bench = ms::parseExactBenchmarkCase(ex7_bench); c.target_error_pct = ex7_tol;
    ex7_sim = std::make_unique<ms::AdaptiveExactCompareSolver>(c);
    ex7_pe = ms::buildAdaptiveExactComparePEScene(*ex7_sim);
  }
  void rebuildMap7() {
    map7_sim = std::make_unique<ms::DriveSimMapEditorBridge>();
    map7_pe = ms::buildDriveSimMapEditorPEScene(*map7_sim);
  }
  void rebuildSfem8() {
    ms::SparseFem3DConfig c{};
    c.preset = ms::parseSparseFemPreset(sfem8_preset);
    c.bc_mode = ms::parseSparseFemBcMode(sfem8_bc);
    c.material_name = sfem8_mat; c.load_kn = sfem8_load; c.tet10_quadratic = sfem8_tet10;
    sfem8_sim = std::make_unique<ms::SparseFemModal3DSolver>(c);
    sfem8_pe = ms::buildSparseFemModal3DPEScene(*sfem8_sim);
  }
  void rebuildDest8() {
    ms::UnifiedDestructionConfig c{};
    c.tool = ms::parseDestructionTool(dest8_tool); c.tool_power = dest8_power;
    dest8_sim = std::make_unique<ms::UnifiedDestructionSandbox3DSolver>(c);
    dest8_pe = ms::buildUnifiedDestruction3DPEScene(*dest8_sim);
  }
  void rebuildCode8() {
    ms::StructuralCodeConfig c{};
    c.element = ms::parseStructuralCodeElement(code8_elem);
    c.span_or_height_m = code8_span; c.thickness_or_depth_mm = code8_thick;
    c.live_load_kpa = code8_load; c.concrete_fck_mpa = code8_fck;
    code8_sim = std::make_unique<ms::StructuralCodeCheckCad3DSolver>(c);
    code8_pe = ms::buildStructuralCodeCheckPEScene(*code8_sim);
  }
  void rebuildVeh8() {
    ms::VehicleChassisConfig c{};
    c.protocol = ms::parseVehicleTestProtocol(veh8_proto);
    c.alloy = ms::parseChassisAlloyKind(veh8_alloy);
    c.impact_speed_kmh = veh8_speed; c.vehicle_mass_kg = veh8_mass; c.roll_cage_installed = veh8_cage;
    veh8_sim = std::make_unique<ms::VehicleChassisFatigue3DSolver>(c);
    veh8_pe = ms::buildVehicleChassisFatiguePEScene(*veh8_sim);
  }
  void rebuildMega8() {
    ms::MegastructureConfig c{};
    c.scenario = ms::parseMegastructureScenario(mega8_scen);
    c.wind_or_head_val = mega8_val; c.primary_dim_m = mega8_dim; c.mitigation_enabled = mega8_mit;
    mega8_sim = std::make_unique<ms::MegastructuresGeomech3DSolver>(c);
    mega8_pe = ms::buildMegastructuresGeomechPEScene(*mega8_sim);
  }
  void rebuildAero8() {
    ms::NavalAeroConfig c{};
    c.scenario = ms::parseNavalAeroScenario(aero8_scen);
    c.primary_param = aero8_p1; c.wall_or_standoff = aero8_p2; c.advanced_material = aero8_adv;
    aero8_sim = std::make_unique<ms::NavalAerospaceExtreme3DSolver>(c);
    aero8_pe = ms::buildNavalAerospaceExtremePEScene(*aero8_sim);
  }
  void rebuildQtb8() {
    ms::QuantumEmBatteryConfig c{};
    c.mode = ms::parseQuantumEmBatteryMode(qtb8_mode);
    c.primary_param = qtb8_p1; c.secondary_param = qtb8_p2; c.shield_or_barrier = qtb8_shield;
    qtb8_sim = std::make_unique<ms::QuantumTdseFdtdBattery3DSolver>(c);
    qtb8_pe = ms::buildQuantumTdseFdtdBatteryPEScene(*qtb8_sim);
  }
  void rebuildFit8() {
    ms::LabCurveFittingConfig c{};
    c.model = ms::parseFittingModel(fit8_model); c.noise_pct = fit8_noise;
    fit8_sim = std::make_unique<ms::LabCurveFittingStudioSolver>(c);
    fit8_pe = ms::buildLabCurveFittingPEScene(*fit8_sim);
  }
  void rebuildTube9() {
    ms::MetalTubeConfig c{};
    c.mode = ms::parseTubeLoadingMode(tube9_mode);
    c.section = ms::parseTubeCrossSection(tube9_sec);
    c.alloy = ms::parseTubeAlloyPreset(tube9_alloy);
    c.outer_diameter_mm = std::clamp(tube9_d_mm, 25.0, 220.0);
    c.wall_thickness_mm = std::clamp(tube9_t_mm, 0.8, 12.0);
    c.load_intensity_01 = std::clamp(tube9_load, 0.05, 1.60);
    c.twist_ratio = std::clamp(tube9_twist, 0.0, 1.50);
    c.internal_pressure_mpa = std::clamp(tube9_press, -10.0, 40.0);
    tube9_sim = std::make_unique<ms::MetalTubeShell3DSolver>(c);
    tube9_pe = ms::buildMetalTubeShell3DPEScene(*tube9_sim);
  }
  void rebuildRoad9() {
    ms::DriveSimRoadsideConfig c{};
    c.prop = ms::parseDriveSimPropKind(road9_prop);
    c.foundation = ms::parsePoleFoundationKind(road9_found);
    c.vehicle = ms::parseDriveSimVehiclePreset(road9_veh);
    c.impact_speed_kmh = std::clamp(road9_speed, 15.0, 160.0);
    c.impact_offset_m = std::clamp(road9_offset, 0.0, 0.45);
    c.bumper_height_m = std::clamp(road9_bh, 0.40, 0.95);
    road9_sim = std::make_unique<ms::DriveSimRoadsideImpact3DSolver>(c);
    road9_pe = ms::buildDriveSimRoadsideImpactPEScene(*road9_sim);
  }
  void rebuildStop9() {
    ms::DriveSimTransitStopConfig c{};
    c.variant = ms::parseTransitStopVariant(stop9_var);
    c.angle_mode = ms::parseStopImpactAngleMode(stop9_ang);
    c.vehicle = ms::parseStopVehiclePreset(stop9_veh);
    c.anchor = ms::parseStopAnchorMount(stop9_anc);
    c.impact_speed_kmh = std::clamp(stop9_speed, 8.0, 140.0);
    c.shelter_width_m = std::clamp(stop9_width, 2.2, 4.6);
    c.tempered_esg_walls = stop9_esg;
    stop9_sim = std::make_unique<ms::DriveSimTransitStop3DSolver>(c);
    stop9_pe = ms::buildDriveSimTransitStopPEScene(*stop9_sim);
  }
  void rebuildGlass9() {
    ms::GlassFractureConfig c{};
    c.glass = ms::parseGlassMaterialKind(glass9_mat);
    c.impactor = ms::parseGlassImpactorKind(glass9_imp);
    c.energy_scale = std::clamp(glass9_energy, 0.15, 3.0);
    c.temperature_c = std::clamp(glass9_temp, -30.0, 50.0);
    c.thickness_mm = glass9_thick;
    c.window_tint_film = glass9_tint;
    glass9_sim = std::make_unique<ms::GlassFracture3DSolver>(c);
    glass9_pe = ms::buildGlassFracture3DPEScene(*glass9_sim);
  }
  void rebuildPress9() {
    ms::HydraulicPressSota9Config c{};
    c.specimen = ms::parsePressSpecimenKind(press9_spec);
    c.max_tonnage_t = std::clamp(press9_tonnage, 10.0, 500.0);
    c.platen_speed_mms = std::clamp(press9_speed, 0.5, 50.0);
    c.cycle_retract = press9_retract;
    press9_sim = std::make_unique<ms::HydraulicPressSota9Solver>(c);
    press9_pe = ms::buildHydraulicPressSota9PEScene(*press9_sim);
  }
  void rebuildFt10() {
    ms::RenaultFtBallisticsConfig c{};
    c.projectile = ms::parseFtProjectileKind(ft10_proj);
    c.armor = ms::parseFtArmorPackage(ft10_armor);
    c.zone = ms::parseFtTargetZone(ft10_zone);
    c.obliquity_deg = std::clamp(ft10_obliq, 0.0, 78.0);
    c.range_m = std::clamp(ft10_range, 50.0, 1500.0);
    c.xray_cutaway = ft10_xray;
    ft10_sim = std::make_unique<ms::RenaultFtBallistics5Solver>(c);
    ft10_pe = ms::buildRenaultFtBallistics5PEScene(*ft10_sim);
  }
  void rebuildRebar10() {
    rebar10_user_interacted = false;
    ms::StructuralCollapseRebarConfig c{};
    c.preset = ms::parseCollapseStructurePreset(rebar10_preset);
    c.live_load_kpa = std::clamp(rebar10_load, 1.0, 60.0);
    c.rebar_ratio_pct = std::clamp(rebar10_ratio, 0.0, 2.5);
    c.mortar_grade_mpa = std::clamp(rebar10_grade, 1.5, 30.0);
    c.auto_knockout_corner = rebar10_auto;
    rebar10_sim = std::make_unique<ms::StructuralCollapseRebar3DSolver>(c);
    rebar10_pe = ms::buildStructuralCollapseRebarPEScene(*rebar10_sim);
  }
  void rebuildTreeBlast11() {
    tb11_user_interacted = false;
    ms::TreeBlastWaveConfig c{};
    c.preset = ms::parseTreeBlastPreset(tb11_preset);
    c.layout = ms::parseTreeBlastStandLayout(tb11_layout);
    c.tnt_yield_kg = std::clamp(tb11_yield_kg, 10.0, 1.0e6);
    c.height_of_burst_m = std::clamp(tb11_hob_m, 0.0, 45.0);
    c.soil_firmness = std::clamp(tb11_soil, 0.15, 1.0);
    c.blast_x = -26.0;
    c.blast_z = 0.0;
    tb11_sim = std::make_unique<ms::TreeBlastWave3DSolver>(c);
    tb11_pe = ms::buildTreeBlastWave3DPEScene(*tb11_sim);
  }
  void rebuildUrbanBlast12() {
    ub12_user_interacted = false;
    ms::UrbanBlastWaveConfig c{};
    c.preset = ms::parseUrbanBlastPreset(ub12_preset);
    c.yield_tons_tnt = std::clamp(ub12_yield_t, 5.0, 100000.0);
    c.east_standoff_m = std::clamp(ub12_standoff_m, 75.0, 2600.0);
    c.hob_m = (c.preset == ms::UrbanBlastPreset::PortPlantExplosion20tEast) ? 4.0 : 320.0;
    c.structural_strength = std::clamp(ub12_strength, 0.45, 1.85);
    ub12_sim = std::make_unique<ms::UrbanBlastWave3DSolver>(c);
    ub12_pe = ms::buildUrbanBlastWave3DPEScene(*ub12_sim);
  }
  void rebuildUndergroundBlast13() {
    ug13_user_interacted = false;
    ms::UndergroundBlastConfig c{};
    c.preset = ms::parseUndergroundBlastPreset(ug13_preset);
    c.rock = ms::parseUndergroundRockType(ug13_rock);
    c.facility = ms::parseUndergroundFacilityKind(ug13_facility);
    c.yield_tons_tnt = std::clamp(ug13_yield_t, 25.0, 5000.0);
    c.depth_of_burial_m = std::clamp(ug13_dob_m, 6.0, 78.0);
    ug13_sim = std::make_unique<ms::UndergroundBlast3DSolver>(c);
    ug13_pe = ms::buildUndergroundBlast3DPEScene(*ug13_sim);
    ms::setUndergroundBlastCameraView(ug13_pe, ug13_view);
  }
  void rebuildKilometerRift14() {
    kr14_user_interacted = false;
    ms::KilometerRiftConfig c{};
    c.technique = ms::parseRiftBlastTechnique(kr14_tech);
    c.total_yield_kt = std::clamp(kr14_yield_kt, 10.0, 250.0);
    c.target_rift_length_m = std::clamp(kr14_len_m, 600.0, 1100.0);
    c.charge_dob_m = std::clamp(kr14_dob_m, 28.0, 96.0);
    c.zipper_delay_s = std::clamp(kr14_delay_s, 0.0, 0.35);
    kr14_sim = std::make_unique<ms::KilometerRift3DSolver>(c);
    kr14_pe = ms::buildKilometerRift3DPEScene(*kr14_sim);
    ms::setKilometerRiftCameraView(kr14_pe, kr14_view);
  }
  void rebuildDeepArmor15() {
    da15_user_interacted = false;
    ms::DeepArmorPenetrationConfig c{};
    c.armor = ms::parseDeepArmorPreset(da15_armor);
    c.projectile = ms::parseDeepProjectileKind(da15_proj);
    c.obliquity_deg = std::clamp(da15_obliq_deg, 0.0, 68.0);
    c.velocity_scale = std::clamp(da15_vel_scale, 0.50, 1.50);
    c.time_scale_us_per_s = std::clamp(da15_time_us_s, 25.0, 600.0);
    c.cutaway_mode = da15_cutaway && (da15_view != 3);
    da15_sim = std::make_unique<ms::DeepArmorPenetration3DSolver>(c);
    da15_sim->fire();
    da15_pe = ms::buildDeepArmorPenetration3DPEScene(*da15_sim);
    ms::setDeepArmorPenetrationCameraView(da15_pe, da15_view);
  }
  void rebuildZobRailing16() {
    zob16_user_interacted = false;
    ms::ZobBaunatalRailingConfig c{};
    c.layout = ms::parseZobRailingLayout(zob16_layout);
    c.vehicle = ms::parseZobVehicleKind(zob16_veh);
    c.anchor = ms::parseZobAnchorMode(zob16_anchor);
    c.scenario = ms::parseZobImpactScenario(zob16_scen);
    c.speed_kmh = std::clamp(zob16_speed_kmh, 8.0, 115.0);
    c.steel_grade_mpa = std::clamp(zob16_steel_mpa, 180.0, 460.0);
    zob16_sim = std::make_unique<ms::ZobBaunatalRailing3DSolver>(c);
    zob16_sim->launch();
    zob16_pe = ms::buildZobBaunatalRailing3DPEScene(*zob16_sim);
    ms::setZobBaunatalRailingCameraView(zob16_pe, zob16_view);
    if (zob16_view == 0 || zob16_view == 1) {
      const bool pillar_s = (c.scenario == ms::ZobImpactScenario::BusCanopyPillarCrash);
      orbit.target_yaw = pillar_s ? 0.56 : (zob16_view == 1 ? -2.54 : -2.42);
      orbit.target_pitch = (zob16_view == 1) ? 0.16 : 0.24;
    }
  }
  void rebuildDestructibleWorld17() {
    dw17_user_interacted = false;
    pe::physics::ProvingStreetConfig c{};
    c.scenario = pe::physics::parseProvingStreetScenario(dw17_scen);
    c.vehicle_kind = std::clamp(dw17_veh_kind, 0, 2);
    c.speed_kmh = std::clamp(dw17_speed_kmh, 12.0, 115.0);
    c.steel_grade_mpa = std::clamp(dw17_steel_mpa, 180.0, 460.0);
    c.breakaway_signs = dw17_breakaway;
    dw17_sim = std::make_unique<pe::physics::BaunatalProvingStreet3DSolver>(c);
    dw17_sim->launch();
    dw17_pe = ms::buildDestructibleWorld3DPEScene(*dw17_sim);
    ms::setDestructibleWorldCameraView(dw17_pe, dw17_view);
    if (dw17_view == 0) {
      orbit.target_yaw = (c.scenario == pe::physics::ProvingStreetScenario::WBeamGuardrailRedirect) ? 0.62
                       : (c.scenario == pe::physics::ProvingStreetScenario::TreeImpactBranchDrop ? 0.72 : 0.92);
      orbit.target_pitch = (c.scenario == pe::physics::ProvingStreetScenario::TreeImpactBranchDrop) ? 0.20 : 0.24;
    } else if (dw17_view == 1) {
      orbit.target_yaw = (c.scenario == pe::physics::ProvingStreetScenario::TreeImpactBranchDrop) ? 0.56 : 1.05;
      orbit.target_pitch = (c.scenario == pe::physics::ProvingStreetScenario::TreeImpactBranchDrop) ? 0.24 : 0.16;
    }
  }
  void rebuildTankBleve18() {
    tb18_user_interacted = false;
    ms::TankBleveConfig c{};
    c.scenario = ms::parseTankBleveScenario(tb18_scen);
    c.pressure_mpa = std::clamp(tb18_press_mpa, 0.6, 4.5);
    c.wall_thickness_mm = std::clamp(tb18_thick_mm, 6.0, 24.0);
    c.wall_temp_c = std::clamp(tb18_temp_c, -196.0, 720.0);
    c.fill_level_01 = std::clamp(tb18_fill, 0.25, 0.92);
    tb18_sim = std::make_unique<ms::PressurizedTankBleve3DSolver>(c);
    tb18_sim->triggerRupture();
    tb18_pe = ms::buildTankBleve3DPEScene(*tb18_sim);
    ms::setTankBleveCameraView(tb18_pe, tb18_view);
    if (tb18_view == 0) {
      orbit.target_yaw = -0.42; orbit.target_pitch = 0.19;
    } else if (tb18_view == 1) {
      orbit.target_yaw = -0.20; orbit.target_pitch = 0.25;
    } else if (tb18_view == 2) {
      orbit.target_yaw = -0.45; orbit.target_pitch = 0.44;
    } else {
      orbit.target_yaw = 0.42; orbit.target_pitch = 0.12;
    }
  }
  void rebuildRailDerail19() {
    rd19_user_interacted = false;
    ms::RailDerailConfig c{};
    c.scenario = ms::parseRailDerailScenario(rd19_scen);
    c.speed_kmh = std::clamp(rd19_speed_kmh, 45.0, 130.0);
    c.rail_temp_c = std::clamp(rd19_temp_c, 10.0, 72.0);
    c.curve_radius_m = std::clamp(rd19_radius_m, 80.0, 450.0);
    c.wheel_friction = std::clamp(rd19_mu, 0.18, 0.45);
    rd19_sim = std::make_unique<ms::RailDerailment3DSolver>(c);
    rd19_sim->launch();
    rd19_pe = ms::buildRailDerailment3DPEScene(*rd19_sim);
    ms::setRailDerailmentCameraView(rd19_pe, rd19_view);
    if (rd19_view == 1) {
      orbit.target_yaw = 0.62; orbit.target_pitch = 0.18;
    } else if (rd19_view == 2) {
      orbit.target_yaw = -0.45; orbit.target_pitch = 0.56;
    } else if (rd19_view == 3) {
      orbit.target_yaw = 0.55; orbit.target_pitch = 0.14;
    } else {
      orbit.target_yaw = -0.48; orbit.target_pitch = 0.20;
    }
  }
  void rebuildArmorTester20() {
    at20_user_interacted = false;
    ms::ArmorRegimeConfig c{};
    c.projectile = ms::parseBallisticProjectileKind(at20_proj);
    c.armor = ms::parseArmorAlloyKind(at20_armor);
    c.impact_speed_ms = std::clamp(at20_speed_ms, 180.0, 2000.0);
    c.obliquity_deg = std::clamp(at20_obliq_deg, 0.0, 86.0);
    c.thickness_mm = std::clamp(at20_thick_mm, 4.0, 220.0);
    c.proj_diameter_mm = std::clamp(at20_caliber_mm, 20.0, 155.0);
    c.cutaway_section = at20_cutaway;
    at20_sim = std::make_unique<ms::ArmorRegimeTester3DSolver>(c);
    at20_sim->fire();
    at20_pe = ms::buildArmorRegimeTester3DPEScene(*at20_sim);
    ms::setArmorRegimeTesterCameraView(at20_pe, at20_view);
    if (at20_view == 1) {
      orbit.target_yaw = 0.72; orbit.target_pitch = 0.14;   // Tight Rear-3/4 macro onto bulge dome & 6 split exit petals!
    } else if (at20_view == 2) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.06;   // Pure Side Profile (obliquity slope + ricochet arc!)
    } else if (at20_view == 3) {
      orbit.target_yaw = -0.82; orbit.target_pitch = 0.14;  // Tight Front-3/4 macro onto crater coronet / ricochet gouge!
    } else if (at20_view == 4) {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.12;   // 3/4 Metallurgical Cross-Section Cutaway Macro (z = 0)!
    } else {
      orbit.target_yaw = -0.42; orbit.target_pitch = 0.16;  // Proving-ground 3/4 hero!
    }
  }
  void rebuildShapedCharge21() {
    sc21_user_interacted = false;
    ms::ShapedChargeConfig c{};
    c.preset = ms::parseShapedChargePreset(sc21_preset);
    c.armor_array = ms::parseShapedArmorArrayKind(sc21_armor_array);
    c.caliber_mm = std::clamp(sc21_caliber_mm, 60.0, 160.0);
    c.cone_angle_deg = std::clamp(sc21_cone_deg, 36.0, 150.0);
    c.standoff_calibers = std::clamp(sc21_standoff_d, 0.5, 8.0);
    c.armor_thickness_mm = std::clamp(sc21_thick_mm, 120.0, 650.0);
    c.obliquity_deg = std::clamp(sc21_obliq_deg, 0.0, 60.0);
    c.cutaway_section = sc21_cutaway;
    sc21_sim = std::make_unique<ms::ShapedChargeEra3DSolver>(c);
    sc21_sim->detonate();
    sc21_pe = ms::buildShapedChargeEra3DPEScene(*sc21_sim);
    ms::setShapedChargeEraCameraView(sc21_pe, sc21_view);
    if (sc21_view == 1) {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.12;
    } else if (sc21_view == 2) {
      orbit.target_yaw = 0.28; orbit.target_pitch = 0.12;
    } else if (sc21_view == 3) {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.12;
    } else if (sc21_view == 4) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.04;
    } else {
      orbit.target_yaw = 0.24; orbit.target_pitch = 0.14;
    }
  }
  void rebuildSpallLiner22() {
    sl22_user_interacted = false;
    ms::SpallLinerConfig c{};
    c.liner = ms::parseSpallLinerMaterial(sl22_liner);
    c.threat = ms::parseSpallThreatScenario(sl22_threat);
    c.liner_thickness_mm = std::clamp(sl22_thick_mm, 10.0, 60.0);
    c.impact_severity = std::clamp(sl22_severity, 0.6, 1.5);
    c.liner_gap_mm = std::clamp(sl22_gap_mm, 10.0, 80.0);
    c.cutaway_mode = sl22_cutaway;
    sl22_sim = std::make_unique<ms::SpallLinerRubber3DSolver>(c);
    sl22_sim->fire();
    sl22_pe = ms::buildSpallLinerRubber3DPEScene(*sl22_sim);
    ms::setSpallLinerRubberCameraView(sl22_pe, sl22_view);
    if (sl22_view == 1) {
      orbit.target_yaw = 0.72; orbit.target_pitch = 0.14;
    } else if (sl22_view == 2) {
      orbit.target_yaw = 0.06; orbit.target_pitch = 0.06;
    } else if (sl22_view == 3) {
      orbit.target_yaw = 1.18; orbit.target_pitch = 0.10;
    } else {
      orbit.target_yaw = 0.42; orbit.target_pitch = 0.16;
    }
  }
  void rebuildHydroRam23() {
    hr23_user_interacted = false;
    ms::HramConfig c{};
    c.tank = ms::parseHramTankKind(hr23_tank);
    c.fluid = ms::parseHramFluidKind(hr23_fluid);
    c.proj_speed_ms = std::clamp(hr23_speed_ms, 450.0, 1700.0);
    c.proj_caliber_mm = std::clamp(hr23_cal_mm, 10.0, 35.0);
    c.fill_level_pct = std::clamp(hr23_fill_pct, 45.0, 100.0);
    c.wall_thick_mm = std::clamp(hr23_thick_mm, 1.5, 12.0);
    c.cutaway_mode = hr23_cutaway;
    hr23_sim = std::make_unique<ms::HydrodynamicRam3DSolver>(c);
    hr23_sim->fire();
    hr23_pe = ms::buildHydrodynamicRam3DPEScene(*hr23_sim);
    ms::setHydrodynamicRamCameraView(hr23_pe, hr23_view);
    if (hr23_view == 1) {
      orbit.target_yaw = 0.18; orbit.target_pitch = 0.12;
    } else if (hr23_view == 2) {
      orbit.target_yaw = 0.68; orbit.target_pitch = 0.15;
    } else if (hr23_view == 3) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.05;
    } else {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.15;
    }
  }
  void rebuildThermal24() {
    th24_user_interacted = false;
    ms::ThermConfig c{};
    c.material = ms::parseThermMaterialKind(th24_mat);
    c.heat_flux_mw_m2 = std::clamp(th24_flux_mw, 1.0, 15.0);
    c.thickness_mm = std::clamp(th24_thick_mm, 8.0, 60.0);
    c.spot_radius_mm = std::clamp(th24_spot_mm, 40.0, 180.0);
    c.quench_delta_k = std::clamp(th24_quench_k, 200.0, 900.0);
    c.cutaway_mode = th24_cutaway;
    th24_sim = std::make_unique<ms::ThermalAblationShock3DSolver>(c);
    th24_sim->ignite();
    th24_pe = ms::buildThermalAblationShock3DPEScene(*th24_sim);
    ms::setThermalAblationShockCameraView(th24_pe, th24_view);
    if (th24_view == 1) {
      orbit.target_yaw = 0.35; orbit.target_pitch = 0.24;
    } else if (th24_view == 2) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.06;
    } else if (th24_view == 3) {
      orbit.target_yaw = 0.20; orbit.target_pitch = 0.72;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.28;
    }
  }
  void rebuildGranular25() {
    gr25_user_interacted = false;
    ms::GranConfig c{};
    c.scenario = ms::parseGranScenarioKind(gr25_scenario);
    c.impact_speed_ms = std::clamp(gr25_speed_ms, 150.0, 1200.0);
    c.impactor_mass_kg = std::clamp(gr25_mass_kg, 0.5, 15.0);
    c.friction_angle_deg = std::clamp(gr25_phi_deg, 15.0, 46.0);
    c.cohesion_kpa = std::clamp(gr25_cohesion_kpa, 0.0, 45.0);
    gr25_sim = std::make_unique<ms::GranularSandbags3DSolver>(c);
    gr25_sim->launch();
    gr25_pe = ms::buildGranularSandbags3DPEScene(*gr25_sim);
    ms::setGranularSandbagsCameraView(gr25_pe, gr25_view);
    if (gr25_view == 1) {
      orbit.target_yaw = 0.45; orbit.target_pitch = 0.38;
    } else if (gr25_view == 2) {
      orbit.target_yaw = -0.62; orbit.target_pitch = 0.22;
    } else if (gr25_view == 3) {
      orbit.target_yaw = 0.15; orbit.target_pitch = 0.92;
    } else {
      orbit.target_yaw = 0.52; orbit.target_pitch = 0.42;
    }
  }
  void rebuildBulletCol26() {
    bc26_user_interacted = false;
    ms::BulletColConfig c{};
    c.preset = ms::parseBulletColPresetKind(bc26_preset);
    c.left_speed_ms = std::clamp(bc26_l_spd, 250.0, 1250.0);
    c.right_speed_ms = std::clamp(bc26_r_spd, 250.0, 1250.0);
    c.caliber_mm = std::clamp(bc26_cal_mm, 5.56, 14.5);
    c.offset_mm = std::clamp(bc26_off_mm, 0.0, 12.0);
    bc26_sim = std::make_unique<ms::BulletCollision3DSolver>(c);
    bc26_sim->fire();
    bc26_pe = ms::buildBulletCollision3DPEScene(*bc26_sim);
    ms::setBulletCollisionCameraView(bc26_pe, bc26_view);
    if (bc26_view == 1) {
      orbit.target_yaw = 0.45; orbit.target_pitch = 0.14;
    } else if (bc26_view == 2) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.04;
    } else if (bc26_view == 3) {
      orbit.target_yaw = 1.25; orbit.target_pitch = 0.10;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.14;
    }
  }
  void rebuildChladni27(bool scatter = true) {
    ms::ChladniConfig c{};
    c.plate = ms::parseChladniPlateKind(ch27_plate);
    c.frequency_hz = std::clamp(ch27_freq_hz, 120.0, 2200.0);
    c.drive_accel_g = std::clamp(ch27_accel_g, 0.5, 8.0);
    c.thickness_mm = std::clamp(ch27_thick_mm, 0.8, 3.5);
    c.damping_zeta = std::clamp(ch27_damp, 0.01, 0.08);
    c.show_heatmap = ch27_heatmap;
    c.show_air_waves = ch27_air_waves;
    if (!ch27_sim) {
      ch27_sim = std::make_unique<ms::ChladniCymatics3DSolver>(c);
    } else {
      ch27_sim->configure(c, scatter);
    }
    ch27_pe = ms::buildChladniCymatics3DPEScene(*ch27_sim);
    ms::setChladniCymaticsCameraView(ch27_pe, ch27_view);
    if (ch27_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.50;
    } else if (ch27_view == 2) {
      orbit.target_yaw = 0.50; orbit.target_pitch = 0.17;
    } else if (ch27_view == 3) {
      orbit.target_yaw = 0.06; orbit.target_pitch = 0.07;
    } else {
      orbit.target_yaw = 0.44; orbit.target_pitch = 0.60;
    }
  }

  void rebuildIpc28() {
    ms::IpcContactConfig c{};
    c.scenario = ms::parseIpcScenarioKind(ipc28_scenario);
    c.mode = ms::parseIpcContactMode(ipc28_mode);
    c.d_hat_mm = std::clamp(ipc28_d_hat_mm, 1.0, 12.0);
    c.mu_static = std::clamp(ipc28_mu_s, 0.05, 1.10);
    c.mu_kinetic = std::clamp(ipc28_mu_k, 0.03, c.mu_static);
    c.mass_ratio = std::clamp(ipc28_mass_ratio, 10.0, 2000.0);
    c.vise_force_kn = std::clamp(ipc28_vise_kn, 20.0, 350.0);
    c.show_contact_forces = ipc28_show_forces;
    ipc28_sim = std::make_unique<ms::IpcContactBarrier3DSolver>(c);
    (void)ipc28_sim->step(0.016);
    ipc28_pe = ms::buildIpcContact3DPEScene(*ipc28_sim);
    ms::setIpcContactCameraView(ipc28_pe, ipc28_view);
    if (ipc28_view == 1) {
      orbit.target_yaw = 0.14; orbit.target_pitch = 0.12;
    } else if (ipc28_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.08;
    } else if (ipc28_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.42;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.28;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSf29() {
    ms::SurfaceFluidConfig c{};
    c.scenario = ms::parseSurfaceFluidScenario(sf29_scenario);
    c.surface_tension_mn_m = std::clamp(sf29_gamma, 15.0, 485.0);
    c.contact_angle_deg = std::clamp(sf29_theta, 12.0, 168.0);
    c.impact_speed_ms = std::clamp(sf29_speed, 0.4, 7.0);
    c.temperature_c = std::clamp(sf29_temp, 10.0, 70.0);
    c.oobleck_conc_pct = std::clamp(sf29_conc, 35.0, 62.0);
    sf29_sim = std::make_unique<ms::SurfaceTensionOobleck3DSolver>(c);
    (void)sf29_sim->step(0.016);
    sf29_pe = ms::buildSurfaceFluid3DPEScene(*sf29_sim);
    ms::setSurfaceFluidCameraView(sf29_pe, sf29_view);
    if (sf29_view == 1) {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.26;
    } else if (sf29_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else if (sf29_view == 3) {
      orbit.target_yaw = 0.02; orbit.target_pitch = 0.10;
    } else {
      orbit.target_yaw = 0.48; orbit.target_pitch = 0.42;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildPc30() {
    ms::PcAirflowConfig c{};
    c.preset = ms::parsePcCoolingPreset(pc30_preset);
    c.intake_rpm = std::clamp(pc30_in_rpm, 400.0, 2600.0);
    c.exhaust_rpm = std::clamp(pc30_ex_rpm, 400.0, 2600.0);
    c.cpu_tdp_w = std::clamp(pc30_cpu_w, 65.0, 320.0);
    c.gpu_tdp_w = std::clamp(pc30_gpu_w, 120.0, 550.0);
    c.dust_clog_pct = std::clamp(pc30_dust, 0.0, 95.0);
    c.ambient_c = std::clamp(pc30_amb, 15.0, 38.0);
    c.side_glass_closed = pc30_glass;
    c.top_front_intake = pc30_top_in;
    c.show_thermal_slice = pc30_slice;
    pc30_sim = std::make_unique<ms::PcAirflowCooling3DSolver>(c);
    // Warm up 3D Navier-Stokes velocity + CHT temperature field so Mesh vs Glass Oven contrast is immediate!
    for (int k = 0; k < 55; ++k) (void)pc30_sim->step(0.033);
    pc30_pe = ms::buildPcAirflow3DPEScene(*pc30_sim);
    ms::setPcAirflowCameraView(pc30_pe, pc30_view);
    if (pc30_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.05;
    } else if (pc30_view == 2) {
      orbit.target_yaw = 0.78; orbit.target_pitch = 0.24;
    } else if (pc30_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else {
      orbit.target_yaw = 0.24; orbit.target_pitch = 0.16;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSalt31() {
    ms::SaltCrystalConfig c{};
    c.species = ms::parseSaltSpeciesKind(salt31_species);
    c.start_temp_c = std::clamp(salt31_t_start, 22.0, 92.0);
    c.target_temp_c = std::clamp(salt31_t_end, 5.0, c.start_temp_c);
    c.cooling_rate_c_hr = std::clamp(salt31_cool, 0.2, 25.0);
    c.evap_rate_pct_hr = std::clamp(salt31_evap, 0.0, 4.0);
    c.initial_conc_mult = std::clamp(salt31_conc, 0.85, 1.45);
    c.timelapse_hrs_per_s = std::clamp(salt31_tl, 0.5, 12.0);
    c.seed_on_string = salt31_seed;
    c.show_ion_plume = salt31_plume;
    salt31_sim = std::make_unique<ms::SaltCrystalGrowth3DSolver>(c);
    // Pre-grow initial 3 hours of crystallization so hero sapphire/hopper gem & ion plume gleam right away!
    for (int k = 0; k < 32; ++k) (void)salt31_sim->step(0.033);
    salt31_pe = ms::buildSaltCrystal3DPEScene(*salt31_sim);
    ms::setSaltCrystalCameraView(salt31_pe, salt31_view);
    if (salt31_view == 1) {
      orbit.target_yaw = 0.35; orbit.target_pitch = 0.18;
    } else if (salt31_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.42;
    } else if (salt31_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.08;
    } else {
      orbit.target_yaw = 0.42; orbit.target_pitch = 0.34;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildFire32() {
    ms::FireCollapseConfig c{};
    c.scenario = ms::parseFireCollapseScenario(fire32_scen);
    c.fire_hrr_mw = std::clamp(fire32_hrr, 4.0, 45.0);
    c.fireproofing_mm = std::clamp(fire32_sfrm, 0.0, 40.0);
    c.live_load_ratio = std::clamp(fire32_load, 0.20, 0.85);
    c.ventilation_factor = std::clamp(fire32_vent, 0.20, 1.00);
    c.timelapse_min_per_s = std::clamp(fire32_tl, 0.5, 10.0);
    c.sprinklers_active = fire32_sprink;
    fire32_sim = std::make_unique<ms::FirePyrolysisCollapse3DSolver>(c);
    // Warm up compartment plume so flames & initial thermal gradient are immediately dramatic!
    for (int k = 0; k < 24; ++k) (void)fire32_sim->step(0.033);
    fire32_pe = ms::buildFireCollapse3DPEScene(*fire32_sim);
    ms::setFireCollapseCameraView(fire32_pe, fire32_view);
    if (fire32_view == 1) {
      orbit.target_yaw = 0.25; orbit.target_pitch = 0.14;
    } else if (fire32_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.08;
    } else if (fire32_view == 3) {
      orbit.target_yaw = 0.52; orbit.target_pitch = 0.62;
    } else {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.24;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildFerro33() {
    ms::FerroLenzConfig c{};
    c.scenario = ms::parseFerroLenzScenario(ferro33_scen);
    c.coil_field_mt = std::clamp(ferro33_b, 0.0, 280.0);
    c.surface_tension_mnm = std::clamp(ferro33_sigma, 15.0, 72.0);
    c.susceptibility = std::clamp(ferro33_chi, 0.6, 6.0);
    c.tube_temp_k = std::clamp(ferro33_temp_k, 77.0, 400.0);
    c.magnet_br_t = std::clamp(ferro33_br, 0.40, 1.48);
    c.orbit_probe_magnet = ferro33_orbit;
    ferro33_sim = std::make_unique<ms::FerrofluidLenz3DSolver>(c);
    // Warm up ferrofluid spikes immediately while keeping Lenz magnets freshly released near top!
    for (int k = 0; k < 28; ++k) (void)ferro33_sim->step(0.016);
    ferro33_sim->releaseMagnets();
    (void)ferro33_sim->step(0.016);
    ferro33_pe = ms::buildFerroLenz3DPEScene(*ferro33_sim);
    ms::setFerroLenzCameraView(ferro33_pe, ferro33_view);
    if (ferro33_view == 1) {
      orbit.target_yaw = 0.25; orbit.target_pitch = 0.36;
    } else if (ferro33_view == 2) {
      orbit.target_yaw = -0.10; orbit.target_pitch = 0.14;
    } else if (ferro33_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else {
      orbit.target_yaw = 0.14; orbit.target_pitch = 0.32;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildWood34() {
    ms::WoodBurningConfig c{};
    c.species = ms::parseWoodSpeciesKind(wood34_species);
    c.moisture_pct = std::clamp(wood34_mc, 4.0, 65.0);
    c.log_diameter_cm = std::clamp(wood34_diam, 8.0, 24.0);
    c.airflow_ms = std::clamp(wood34_air, 0.10, 4.0);
    c.ambient_o2_pct = std::clamp(wood34_o2, 10.0, 28.0);
    c.timelapse_min_per_s = std::clamp(wood34_tl, 0.5, 18.0);
    c.show_cutaway_zones = wood34_cut;
    wood34_sim = std::make_unique<ms::WoodCombustionLongterm3DSolver>(c);
    // Warm up into active pyrolysis & glowing alligator-char crust (~18 min) so burning dynamics appear immediately!
    const int warm = (c.species == ms::WoodSpeciesKind::GreenWetBirch) ? 28
                   : (c.species == ms::WoodSpeciesKind::OakForgeEmbers) ? 18 : 65;
    for (int k = 0; k < warm; ++k) (void)wood34_sim->step(0.033);
    wood34_pe = ms::buildWoodBurning3DPEScene(*wood34_sim);
    ms::setWoodBurningCameraView(wood34_pe, wood34_view);
    if (wood34_view == 1) {
      orbit.target_yaw = 0.22; orbit.target_pitch = 0.24;
    } else if (wood34_view == 2) {
      orbit.target_yaw = 1.28; orbit.target_pitch = 0.18;
    } else if (wood34_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.25;
    } else {
      orbit.target_yaw = 0.44; orbit.target_pitch = 0.36;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildAir35() {
    ms::AirFluidConfig c{};
    c.scenario = ms::parseAirFluidScenario(air35_scen);
    c.buoyancy_strength = std::clamp(air35_buoy, 0.2, 8.0);
    c.vorticity_eps = std::clamp(air35_vort, 0.0, 6.0);
    c.crosswind_ms = std::clamp(air35_wind, -2.5, 4.0);
    c.use_maccormack = air35_macc;
    c.obstacle_enabled = air35_obs;
    air35_sim = std::make_unique<ms::AirFluid3DSolver>(c);
    // Warm up so rolling Kelvin-Helmholtz billows / full-width Karman street / hollow colliding rings are live immediately!
    const int warm = (c.scenario == ms::AirFluidScenario::VortexRingCannon)
                         ? 10
                         : (c.scenario == ms::AirFluidScenario::KarmanWindTunnel ? 68 : 42);
    for (int k = 0; k < warm; ++k) (void)air35_sim->step(0.02);
    air35_pe = ms::buildAirFluid3DPEScene(*air35_sim);
    ms::setAirFluidCameraView(air35_pe, air35_view);
    if (air35_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.06;
    } else if (air35_view == 2) {
      orbit.target_yaw = 0.22; orbit.target_pitch = 0.14;
    } else if (air35_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.28;
    } else if (c.scenario == ms::AirFluidScenario::VortexRingCannon) {
      // Oblique 50-deg angle so the hollow centers of BOTH colliding 3D smoke rings shine cleanly through!
      orbit.target_yaw = 0.88; orbit.target_pitch = 0.14;
    } else {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.22;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildLava36() {
    ms::LavaFlowConfig c{};
    c.scenario = ms::parseLavaScenario(lava36_scen);
    c.eruption_temp_c = std::clamp(lava36_temp, 960.0, 1250.0);
    c.silica_pct = std::clamp(lava36_sio2, 46.0, 64.0);
    c.eruption_rate = std::clamp(lava36_rate, 0.0, 2.5);
    c.slope_deg = std::clamp(lava36_slope, 4.0, 28.0);
    c.dam_enabled = lava36_dam || (c.scenario == ms::LavaScenarioKind::FissureDamBreach);
    c.ocean_enabled = lava36_ocean || (c.scenario == ms::LavaScenarioKind::LavaOceanQuench);
    lava36_sim = std::make_unique<ms::VolcanicLava3DSolver>(c);
    // Warm up so molten lava channel reaches full slope, ocean shoreline steam & concrete diversion dam right away!
    const int warm = (c.scenario == ms::LavaScenarioKind::LavaOceanQuench)
                         ? 235
                         : (c.scenario == ms::LavaScenarioKind::FissureDamBreach ? 195 : 175);
    for (int k = 0; k < warm; ++k) (void)lava36_sim->step(0.03);
    lava36_pe = ms::buildVolcanicLava3DPEScene(*lava36_sim);
    ms::setVolcanicLavaCameraView(lava36_pe, lava36_view);
    if (lava36_view == 1) {
      orbit.target_yaw = 0.25; orbit.target_pitch = 0.42;
    } else if (lava36_view == 2) {
      orbit.target_yaw = -0.35; orbit.target_pitch = 0.34;
    } else if (lava36_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.30;
    } else {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.46;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildLm37() {
    ms::LiquidMetalsConfig c{};
    c.scenario = ms::parseLiquidMetalScenario(lm37_scen);
    c.plate_temp_c = std::clamp(lm37_temp, 5.0, 90.0);
    c.impact_energy = std::clamp(lm37_imp, 0.2, 2.5);
    c.surface_tension_mul = std::clamp(lm37_gam, 0.3, 2.5);
    c.finger_load_n = std::clamp(lm37_load, 2.0, 50.0);
    c.coalesce_enabled = lm37_coal;
    c.oxide_skin_enabled = lm37_oxide;
    lm37_sim = std::make_unique<ms::LiquidMetals3DSolver>(c);
    // Warm up cleanly so melting Gallium, floating steel nut on Mercury, LME diffusion, 4-metal race & palm film trail shine immediately!
    const int warm = (c.scenario == ms::LiquidMetalScenario::OxideFilmTrail)
                         ? 145
                         : (c.scenario == ms::LiquidMetalScenario::FourMetalMeltRace
                                ? 110
                                : (c.scenario == ms::LiquidMetalScenario::GalliumAluminumLME ? 72 : 52));
    for (int k = 0; k < warm; ++k) (void)lm37_sim->step(0.025);
    lm37_pe = ms::buildLiquidMetals3DPEScene(*lm37_sim);
    ms::setLiquidMetalsCameraView(lm37_pe, lm37_view);
    if (lm37_view == 1) {
      orbit.target_yaw = 0.22; orbit.target_pitch = 0.12;
    } else if (lm37_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.32;
    } else if (lm37_view == 3) {
      orbit.target_yaw = 0.45; orbit.target_pitch = 0.26;
    } else if (c.scenario == ms::LiquidMetalScenario::OxideFilmTrail) {
      orbit.target_yaw = 0.24; orbit.target_pitch = 0.78;
    } else {
      orbit.target_yaw = 0.32; orbit.target_pitch = 0.48;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSun38() {
    ms::SolarSurfaceConfig c{};
    c.scenario = ms::parseSolarScenario(sun38_scen);
    c.spectral_band = ms::parseSolarSpectralBand(sun38_band);
    c.sunspot_b_gauss = std::clamp(sun38_b, 600.0, 4600.0);
    c.magnetic_shear = std::clamp(sun38_shear, 0.0, 1.5);
    c.activity_rate = std::clamp(sun38_rate, 0.2, 2.5);
    c.loop_density = std::clamp(sun38_dens, 0.2, 2.0);
    c.show_earth_scale = sun38_earth;
    sun38_sim = std::make_unique<ms::SolarSurface3DSolver>(c);
    // Warm up cleanly so X-class reconnection flash & eruptive limb prominence shine immediately!
    const int warm = (c.scenario == ms::SolarScenarioKind::XClassFlareReconnection)
                         ? 55
                         : (c.scenario == ms::SolarScenarioKind::LimbProminenceCME ? 65 : 16);
    for (int k = 0; k < warm; ++k) (void)sun38_sim->step(0.03);
    sun38_pe = ms::buildSolarSurface3DPEScene(*sun38_sim);
    ms::setSolarSurfaceCameraView(sun38_pe, sun38_view);
    if (sun38_view == 1 || c.scenario == ms::SolarScenarioKind::DkistGranulationMacro) {
      orbit.target_yaw = 0.08; orbit.target_pitch = 1.10;
    } else if (sun38_view == 2 || c.scenario == ms::SolarScenarioKind::LimbProminenceCME) {
      orbit.target_yaw = 0.12; orbit.target_pitch = 0.09;
    } else if (sun38_view == 3) {
      orbit.target_yaw = -0.32; orbit.target_pitch = 0.56;
    } else {
      orbit.target_yaw = 0.22; orbit.target_pitch = 0.36;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildM249() {
    ms::M249MeltdownConfig c{};
    c.scenario = ms::parseM249Scenario(m249_scen);
    c.alloy = static_cast<ms::SuppressorAlloyKind>(std::clamp(m249_alloy, 0, 3));
    c.target_rounds = std::clamp(m249_rds, 150.0, 1100.0);
    c.base_rpm = std::clamp(m249_rpm, 650.0, 950.0);
    c.fire_speed_mul = std::clamp(m249_spd, 0.5, 8.0);
    c.ambient_wind_ms = std::clamp(m249_wind, 0.0, 5.0);
    c.cutaway_baffles = m249_cut;
    m249_sim = std::make_unique<ms::M249Meltdown3DSolver>(c);
    // Warm up cleanly into incandescent rapid-fire climax so glowing barrel, flames, droop & suppressor rupture shine live!
    const int warm = (c.scenario == ms::M249ScenarioKind::TitaniumSparkCatastrophe)
                         ? 195
                         : (c.scenario == ms::M249ScenarioKind::SteelCanBlowout ? 316 : 412);
    for (int k = 0; k < warm; ++k) (void)m249_sim->step(0.025);
    m249_pe = ms::buildM249Meltdown3DPEScene(*m249_sim);
    ms::setM249MeltdownCameraView(m249_pe, m249_view);
    if (m249_view == 1) {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.18;
    } else if (m249_view == 2) {
      orbit.target_yaw = 0.03; orbit.target_pitch = 0.07;
    } else if (m249_view == 3) {
      orbit.target_yaw = 0.24; orbit.target_pitch = 0.20;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.21;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildOptics40() {
    ms::SmartphoneOpticsConfig c{};
    c.scenario = ms::parseSmartphoneOpticsScenario(opt_scen);
    c.f_number = std::clamp(opt_fnum, 1.4, 8.0);
    c.field_angle_deg = std::clamp(opt_field, -35.0, 35.0);
    c.focus_shift_mm = std::clamp(opt_focus, -0.60, 0.60);
    c.ar_coated = opt_ar;
    c.show_ghosts = opt_ghost;
    c.full_spectrum = opt_spec;
    opt_sim = std::make_unique<ms::SmartphoneOptics3DSolver>(c);
    opt_pe = ms::buildSmartphoneOptics3DPEScene(*opt_sim);
    ms::setSmartphoneOpticsCameraView(opt_pe, opt_view);
    if (opt_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.02;
    } else if (opt_view == 2) {
      orbit.target_yaw = -0.45; orbit.target_pitch = 0.14;
    } else if (opt_view == 3) {
      orbit.target_yaw = -1.18; orbit.target_pitch = 0.16;
    } else {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSchlieren41() {
    ms::SupersonicSchlierenConfig c{};
    c.scenario = ms::parseSupersonicScenario(sch_scen);
    c.optics_mode = static_cast<ms::SchlierenOpticsMode>(std::clamp(sch_mode, 0, 3));
    c.mach_number = std::clamp(sch_mach, 1.15, 5.5);
    c.angle_of_attack_deg = std::clamp(sch_aoa, -12.0, 12.0);
    c.nozzle_pressure_ratio = std::clamp(sch_npr, 0.40, 1.85);
    c.knife_angle_deg = std::clamp(sch_knife, 0.0, 180.0);
    c.schlieren_gain = std::clamp(sch_gain, 0.35, 2.8);
    c.warmup_steps = 190;
    sch_sim = std::make_unique<ms::SupersonicSchlieren3DSolver>(c);
    sch_pe = ms::buildSupersonicSchlieren3DPEScene(*sch_sim);
    ms::setSupersonicSchlierenCameraView(sch_pe, sch_view);
    if (sch_view == 1) {
      orbit.target_yaw = 0.38; orbit.target_pitch = 0.14;
    } else if (sch_view == 2) {
      orbit.target_yaw = 0.06; orbit.target_pitch = 0.04;
    } else if (sch_view == 3) {
      orbit.target_yaw = 0.52; orbit.target_pitch = 0.12;
    } else {
      orbit.target_yaw = 0.08; orbit.target_pitch = 0.03;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildDielectric42() {
    ms::DielectricBreakdownConfig c{};
    c.scenario = ms::parseDielectricScenario(diel_scen);
    c.voltage_kv = std::clamp(diel_kv, 1.5, 5500.0);
    c.eta_exponent = std::clamp(diel_eta, 0.8, 5.0);
    c.buoyancy_scale = std::clamp(diel_buoy, 0.3, 2.5);
    c.pulse_rate_hz = std::clamp(diel_rate, 0.15, 4.5);
    c.led_color_mode = std::clamp(diel_led, 0, 3);
    c.seed = diel_seed;
    diel_sim = std::make_unique<ms::DielectricBreakdown3DSolver>(c);
    diel_pe = ms::buildDielectricBreakdown3DPEScene(*diel_sim);
    ms::setDielectricBreakdownCameraView(diel_pe, diel_view);
    if (diel_view == 1) {
      orbit.target_yaw = 0.58; orbit.target_pitch = 0.14;
    } else if (diel_view == 2) {
      orbit.target_yaw = 0.04; orbit.target_pitch = 1.18;
    } else if (diel_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.04;
    } else {
      orbit.target_yaw = 0.66; orbit.target_pitch = 0.24;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSoapFilm43() {
    ms::SoapFilmConfig c{};
    c.scenario = ms::parseSoapFilmScenario(soap_scen);
    c.film_thickness_nm = std::clamp(soap_h_nm, 100.0, 1150.0);
    c.surface_tension_mn = std::clamp(soap_sigma, 15.0, 75.0);
    c.refractive_index = std::clamp(soap_n, 1.25, 1.55);
    c.drainage_rate = std::clamp(soap_drain, 0.05, 3.5);
    c.radius_ratio = std::clamp(soap_rr, 0.45, 0.98);
    c.slowmo_scale = std::clamp(soap_slowmo, 0.003, 0.06);
    soap_sim = std::make_unique<ms::SoapFilmOptics3DSolver>(c);
    soap_pe = ms::buildSoapFilmOptics3DPEScene(*soap_sim);
    ms::setSoapFilmCameraView(soap_pe, soap_view);
    if (soap_view == 1) {
      orbit.target_yaw = 0.18; orbit.target_pitch = 0.06;
    } else if (soap_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.02;
    } else if (soap_view == 3) {
      orbit.target_yaw = 0.48; orbit.target_pitch = 0.72;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.14;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildBlackHole44() {
    ms::BlackHoleGRConfig c{};
    c.scenario = ms::parseBlackHoleScenario(bh_scen);
    c.spin_a = std::clamp(bh_spin, 0.0, 0.998);
    c.inclination_deg = std::clamp(bh_incl, 4.0, 88.0);
    c.disk_outer_rs = std::clamp(bh_outer, 4.5, 16.0);
    c.doppler_strength = std::clamp(bh_dop, 0.0, 1.4);
    c.show_geodesics = bh_rays;
    c.eht_230ghz_filter = bh_eht;
    bh_sim = std::make_unique<ms::BlackHoleGR3DSolver>(c);
    bh_pe = ms::buildBlackHoleGR3DPEScene(*bh_sim);
    ms::setBlackHoleGRCameraView(bh_pe, bh_view);
    // Sync camera pitch smoothly to inclination_deg (90 - inclination = elevation pitch!)
    const double elev = (90.0 - c.inclination_deg) * (3.14159265358979323846 / 180.0);
    if (bh_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.24;
    } else if (bh_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.06;
    } else if (bh_view == 3) {
      orbit.target_yaw = 0.18; orbit.target_pitch = 0.16;
    } else {
      orbit.target_yaw = 0.0; orbit.target_pitch = std::clamp(elev, 0.05, 1.45);
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildQuantum45() {
    ms::QuantumWavepacketConfig c{};
    c.scenario = ms::parseQuantumScenario(qm_scen);
    c.momentum_k0 = std::clamp(qm_k0, 3.0, 11.0);
    c.barrier_height = std::clamp(qm_v0, 6.0, 60.0);
    c.slit_separation = std::clamp(qm_slit, 0.16, 0.52);
    c.which_way_detector = qm_decohere;
    c.orbital_preset = std::clamp(qm_orbital, 0, 5);
    c.warmup_steps = (c.scenario == ms::QuantumScenario::HydrogenOrbitals3D) ? 0 : 360;
    qm_sim = std::make_unique<ms::QuantumWavepacket3DSolver>(c);
    qm_pe = ms::buildQuantumWavepacket3DPEScene(*qm_sim);
    const int eff_view = (c.scenario == ms::QuantumScenario::HydrogenOrbitals3D) ? 3 : qm_view;
    ms::setQuantumWavepacketCameraView(qm_pe, eff_view);
    if (eff_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.42;
    } else if (eff_view == 2) {
      orbit.target_yaw = -0.22; orbit.target_pitch = 0.42;
    } else if (eff_view == 3) {
      orbit.target_yaw = 0.68; orbit.target_pitch = 0.20;
    } else {
      orbit.target_yaw = 0.22; orbit.target_pitch = 0.56;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSono46() {
    ms::SonoluminescenceConfig c{};
    c.scenario = ms::parseCavitationScenario(sono_scen);
    c.gas = ms::parseCavitationGas(sono_gas);
    c.drive_atm = std::clamp(sono_atm, 0.75, 1.65);
    c.freq_khz = std::clamp(sono_khz, 15.0, 55.0);
    c.r0_um = std::clamp(sono_r0, 1.8, 14.0);
    c.standoff_gamma = std::clamp(sono_gamma, 0.60, 2.50);
    c.water_temp_c = std::clamp(sono_tempc, 4.0, 65.0);
    sono_sim = std::make_unique<ms::SonoluminescenceCavitation3DSolver>(c);
    sono_pe = ms::buildSonoluminescence3DPEScene(*sono_sim);
    const int eff_view = (c.scenario == ms::CavitationScenario::PropellerMicroJet && sono_view == 0) ? 2 : sono_view;
    ms::setSonoluminescenceCameraView(sono_pe, eff_view);
    if (eff_view == 1) {
      orbit.target_yaw = 0.28; orbit.target_pitch = 0.08;
    } else if (eff_view == 2) {
      orbit.target_yaw = 0.54; orbit.target_pitch = 0.22;
    } else if (eff_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSupercond47() {
    ms::SuperconductorConfig c{};
    c.scenario = ms::parseSuperconductorScenario(sc_scen);
    c.material = ms::parseSuperconductorMaterial(sc_mat);
    c.temperature_k = std::clamp(sc_tempk, 10.0, 140.0);
    c.field_tesla = std::clamp(sc_field, 0.10, 1.25);
    c.cooling_gap_mm = std::clamp(sc_gap, 6.0, 42.0);
    c.track_speed = std::clamp(sc_speed, 0.0, 3.0);
    c.warming_k_per_s = std::clamp(sc_warm, 0.0, 6.0);
    c.show_flux_tubes = sc_flux;
    sc_sim = std::make_unique<ms::SuperconductorLevitation3DSolver>(c);
    sc_pe = ms::buildSuperconductor3DPEScene(*sc_sim);
    const int eff_view = (c.scenario == ms::SuperconductorScenario::InvertedSuspension && sc_view == 0) ? 2 : sc_view;
    ms::setSuperconductorCameraView(sc_pe, eff_view);
    if (eff_view == 1) {
      orbit.target_yaw = 0.52; orbit.target_pitch = 0.54;
    } else if (eff_view == 2) {
      orbit.target_yaw = 0.36; orbit.target_pitch = 0.04;
    } else if (eff_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.36;
    } else {
      orbit.target_yaw = 0.42; orbit.target_pitch = 0.36;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildAtmo48() {
    ms::AtmoOpticsConfig c{};
    c.scenario = ms::parseAtmoOpticsScenario(atmo_scen);
    c.kp_index = std::clamp(atmo_kp, 1.0, 9.0);
    c.drop_diam_mm = std::clamp(atmo_drop, 0.22, 2.20);
    c.sun_elev_deg = std::clamp(atmo_sun, 2.0, 38.0);
    c.rain_density = std::clamp(atmo_rain, 0.15, 1.45);
    c.lake_ripple = std::clamp(atmo_rip, 0.04, 1.00);
    atmo_sim = std::make_unique<ms::AtmosphericOpticsAurora3DSolver>(c);
    atmo_pe = ms::buildAtmoOptics3DPEScene(*atmo_sim);
    const int eff_view = (c.scenario == ms::AtmoOpticsScenario::AuroraCoronaZenith) ? 1
                       : ((c.scenario == ms::AtmoOpticsScenario::DoubleRainbowAlpine ||
                           c.scenario == ms::AtmoOpticsScenario::SundogIceHalo) ? 2 : atmo_view);
    ms::setAtmoOpticsCameraView(atmo_pe, eff_view);
    if (eff_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = -0.82;
    } else if (eff_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = -0.25;
    } else if (eff_view == 3) {
      orbit.target_yaw = 0.0; orbit.target_pitch = -0.09;
    } else {
      orbit.target_yaw = 0.0; orbit.target_pitch = -0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildTokamak49() {
    ms::TokamakFusionConfig c{};
    c.scenario = ms::parseTokamakScenario(tok_scen);
    c.toroidal_field_t = std::clamp(tok_bt, 2.0, 16.0);
    c.plasma_current_ma = std::clamp(tok_ip, 2.0, 26.0);
    c.core_temp_kev = std::clamp(tok_ti, 1.5, 40.0);
    c.density_1e20 = std::clamp(tok_ne, 0.2, 4.5);
    c.aux_heating_mw = std::clamp(tok_aux, 5.0, 150.0);
    c.cutaway_vessel = tok_cut;
    tok_sim = std::make_unique<ms::TokamakPlasmaFusion3DSolver>(c);
    tok_pe = ms::buildTokamakFusion3DPEScene(*tok_sim);
    ms::setTokamakFusionCameraView(tok_pe, tok_view);
    if (tok_view == 1) {
      orbit.target_yaw = 0.68; orbit.target_pitch = 0.14;
    } else if (tok_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else if (tok_view == 3) {
      orbit.target_yaw = 0.65; orbit.target_pitch = 0.06;
    } else {
      orbit.target_yaw = 0.64; orbit.target_pitch = 0.42;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildCrystal50() {
    ms::CrystalBirefringenceConfig c{};
    c.scenario = ms::parseCrystalScenario(cry_scen);
    c.load_kn = std::clamp(cry_load, 0.1, 10.0);
    c.analyzer_deg = std::clamp(cry_ana, 0.0, 180.0);
    c.crystal_thick_mm = std::clamp(cry_thick, 4.0, 45.0);
    c.pavilion_deg = std::clamp(cry_pav, 28.0, 48.0);
    c.optic_axis_deg = std::clamp(cry_axis, 0.0, 90.0);
    c.show_split_rays = cry_rays;
    cry_sim = std::make_unique<ms::CrystalBirefringence3DSolver>(c);
    cry_pe = ms::buildCrystalBirefringence3DPEScene(*cry_sim);
    const int eff_view = (c.scenario == ms::CrystalOpticsScenario::CalciteDoubleRefract) ? 2
                       : ((c.scenario == ms::CrystalOpticsScenario::DiamondSpectralFire) ? 3 : cry_view);
    ms::setCrystalBirefringenceCameraView(cry_pe, eff_view);
    if (eff_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.04;
    } else if (eff_view == 2) {
      orbit.target_yaw = 0.14; orbit.target_pitch = 1.06;
    } else if (eff_view == 3) {
      orbit.target_yaw = 0.58; orbit.target_pitch = 0.34;
    } else {
      orbit.target_yaw = 0.30; orbit.target_pitch = 0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildFluidLif51() {
    ms::FluidInstabilitiesConfig c{};
    c.scenario = ms::parseFluidInstabilityScenario(lif_scen);
    c.flow_speed = std::clamp(lif_speed, 0.4, 2.8);
    c.atwood_number = std::clamp(lif_atwood, 0.10, 0.85);
    c.vorticity_conf = std::clamp(lif_vort, 0.0, 6.0);
    c.viscosity_nu = std::clamp(lif_visc, 2.0e-5, 0.008);
    c.viz_mode = std::clamp(lif_viz, 0, 3);
    c.relief_height = std::clamp(lif_relief, 0.0, 0.35);
    lif_sim = std::make_unique<ms::FluidInstabilitiesLif3DSolver>(c);
    lif_pe = ms::buildFluidInstabilitiesLif3DPEScene(*lif_sim);
    ms::setFluidInstabilitiesLifCameraView(lif_pe, lif_view);
    if (lif_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.0;
    } else if (lif_view == 2) {
      orbit.target_yaw = 0.64; orbit.target_pitch = 0.16;
    } else {
      orbit.target_yaw = 0.21; orbit.target_pitch = 0.08;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildGravWaves52() {
    ms::GravitationalWavesConfig c{};
    c.scenario = ms::parseGravitationalWaveScenario(gw_scen);
    c.mass1_msun = std::clamp(gw_m1, 1.1, 90.0);
    c.mass2_msun = std::clamp(gw_m2, 1.1, 80.0);
    c.distance_mpc = std::clamp(gw_dist, 20.0, 1500.0);
    c.inclination_deg = std::clamp(gw_inc, 0.0, 90.0);
    c.wave_amp_vis = std::clamp(gw_amp, 0.2, 2.2);
    c.show_ligo_ring = gw_ligo;
    gw_sim = std::make_unique<ms::GravitationalWaves3DSolver>(c);
    gw_pe = ms::buildGravitationalWaves3DPEScene(*gw_sim);
    const int eff_v = (c.scenario == ms::GravitationalWaveScenario::LigoQuadrupoleRing) ? 1 : gw_view;
    ms::setGravitationalWavesCameraView(gw_pe, eff_v);
    if (eff_v == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.38;
    } else if (eff_v == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.22;
    } else {
      orbit.target_yaw = 0.62; orbit.target_pitch = 0.56;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildAcoustic53() {
    ms::AcousticLevitationConfig c{};
    c.scenario = ms::parseAcousticScenario(ac_scen);
    c.freq_hz = std::clamp(ac_freq, 20000.0, 60000.0);
    c.pressure_pa = std::clamp(ac_press, 150.0, 4200.0);
    c.bead_radius_mm = std::clamp(ac_bead_r, 0.25, 2.20);
    c.bead_density = std::clamp(ac_bead_rho, 400.0, 2200.0);
    c.hologram_phase = ac_holo;
    c.relief_height = std::clamp(ac_relief, 0.0, 0.12);
    ac_sim = std::make_unique<ms::AcousticLevitation3DSolver>(c);
    ac_pe = ms::buildAcousticLevitation3DPEScene(*ac_sim);
    ms::setAcousticLevitationCameraView(ac_pe, ac_view);
    if (ac_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.02;
    } else if (ac_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.28;
    } else {
      orbit.target_yaw = 0.56; orbit.target_pitch = 0.34;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildReactionDiff54() {
    ms::ReactionDiffusionConfig c{};
    c.scenario = ms::parseReactionDiffusionScenario(rd_scen);
    c.feed_f = std::clamp(rd_f, 0.008, 0.085);
    c.kill_k = std::clamp(rd_k, 0.040, 0.085);
    c.bz_epsilon = std::clamp(rd_eps, 0.012, 0.055);
    c.diffusion_scale = std::clamp(rd_diff, 0.5, 1.6);
    c.relief_height = std::clamp(rd_relief, 0.0, 0.35);
    rd_sim = std::make_unique<ms::ReactionDiffusion3DSolver>(c);
    rd_pe = ms::buildReactionDiffusion3DPEScene(*rd_sim);
    ms::setReactionDiffusionCameraView(rd_pe, rd_view);
    if (rd_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.44;
    } else if (rd_view == 2) {
      orbit.target_yaw = 0.48; orbit.target_pitch = 0.40;
    } else {
      orbit.target_yaw = 0.54; orbit.target_pitch = 0.78;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildLhcHiggs55() {
    ms::LhcConfig c{};
    c.scenario = ms::parseLhcScenario(lhc_scen);
    c.solenoid_bz_t = std::clamp(lhc_bz, 0.5, 6.0);
    c.beam_energy_tev = std::clamp(lhc_sqrts, 5.0, 14.0);
    c.pt_cut_gev = std::clamp(lhc_ptcut, 0.5, 15.0);
    c.event_seed = lhc_seed;
    c.cutaway_barrel = lhc_cut;
    lhc_sim = std::make_unique<ms::LhcHiggsCalorimeter3DSolver>(c);
    lhc_pe = ms::buildLhcHiggsCalorimeter3DPEScene(*lhc_sim);
    ms::setLhcHiggsCalorimeterCameraView(lhc_pe, lhc_view);
    if (lhc_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.0;
    } else if (lhc_view == 2) {
      orbit.target_yaw = 1.54; orbit.target_pitch = 0.09;
    } else {
      orbit.target_yaw = 0.72; orbit.target_pitch = 0.36;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildOrigami56() {
    ms::OrigamiMetamaterialConfig c{};
    c.scenario = ms::parseOrigamiScenario(ori_scen);
    c.deploy_01 = std::clamp(ori_deploy, 0.06, 0.98);
    c.sector_angle_deg = std::clamp(ori_alpha, 48.0, 74.0);
    c.crease_stiffness = std::clamp(ori_stiff, 0.25, 3.0);
    c.polygon_sides = std::clamp(ori_sides, 6, 8);
    c.auto_actuate = ori_auto;
    ori_sim = std::make_unique<ms::OrigamiAuxetic3DSolver>(c);
    ori_pe = ms::buildOrigamiAuxetic3DPEScene(*ori_sim);
    const int eff_v = ((c.scenario == ms::OrigamiMetamaterialScenario::AuxeticBowtie ||
                        c.scenario == ms::OrigamiMetamaterialScenario::HoneycombCompare) && ori_view == 0)
                      ? 1 : ori_view;
    ms::setOrigamiAuxeticCameraView(ori_pe, eff_v);
    if (eff_v == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.06;
    } else if (eff_v == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.42;
    } else {
      orbit.target_yaw = 0.66; orbit.target_pitch = 0.48;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildSeismic57() {
    ms::SeismicTmdConfig c{};
    c.scenario = ms::parseSeismicTmdScenario(seis_scen);
    c.earthquake_pga_g = std::clamp(seis_pga, 0.10, 1.20);
    c.quake_freq_hz = std::clamp(seis_freq, 0.35, 1.80);
    c.tmd_mass_ratio = std::clamp(seis_mu, 0.02, 0.12);
    c.tmd_tuning_mul = std::clamp(seis_tune, 0.50, 1.60);
    c.base_isolation = seis_iso;
    c.tmd_enabled = seis_tmd;
    seis_sim = std::make_unique<ms::SeismicTmdSkyscraper3DSolver>(c);
    seis_pe = ms::buildSeismicTmd3DPEScene(*seis_sim);
    ms::setSeismicTmdCameraView(seis_pe, seis_view);
    if (seis_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.04;
    } else if (seis_view == 2) {
      orbit.target_yaw = 0.35; orbit.target_pitch = 0.10;
    } else {
      orbit.target_yaw = 0.42; orbit.target_pitch = 0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildDoublePendulum58() {
    ms::DoublePendulumConfig c{};
    c.scenario = ms::parseDoublePendulumScenario(dp_scen);
    c.init_theta1_deg = std::clamp(dp_th1, 10.0, 175.0);
    c.init_theta2_deg = std::clamp(dp_th2, 10.0, 175.0);
    c.perturb_exp = std::clamp(dp_exp, -6.0, -2.0);
    c.mass_ratio_m1_m2 = std::clamp(dp_mr, 0.4, 4.5);
    c.gravity_g = std::clamp(dp_g, 2.0, 18.0);
    c.show_trails = dp_trails;
    dp_sim = std::make_unique<ms::DoublePendulumChaos3DSolver>(c);
    dp_pe = ms::buildDoublePendulumChaos3DPEScene(*dp_sim);
    ms::setDoublePendulumChaosCameraView(dp_pe, dp_view);
    if (dp_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.04;
    } else if (dp_view == 2) {
      orbit.target_yaw = 1.45; orbit.target_pitch = 0.08;
    } else {
      orbit.target_yaw = 0.68; orbit.target_pitch = 0.18;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildMetamaterialCloak59() {
    ms::MetamaterialFdtdConfig c{};
    c.scenario = ms::parseMetamaterialFdtdScenario(meta_scen);
    c.wavelength_cells = std::clamp(meta_wl, 10.0, 26.0);
    c.cloak_outer_r = std::clamp(meta_r2, 18.0, 34.0);
    c.neg_index_n = std::clamp(meta_n, -1.6, 1.6);
    c.loss_gamma = std::clamp(meta_loss, 0.005, 0.15);
    c.relief_height = std::clamp(meta_rel, 0.0, 0.45);
    c.show_intensity = meta_inten;
    meta_sim = std::make_unique<ms::MetamaterialCloakFdtd3DSolver>(c);
    meta_pe = ms::buildMetamaterialCloak3DPEScene(*meta_sim);
    ms::setMetamaterialCloakCameraView(meta_pe, meta_view);
    if (meta_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.48;
    } else if (meta_view == 2) {
      orbit.target_yaw = 0.60; orbit.target_pitch = 0.34;
    } else {
      orbit.target_yaw = 0.46; orbit.target_pitch = 0.68;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildReentry60() {
    ms::ReentryConfig c{};
    c.scenario = ms::parseReentryScenario(reen_scen);
    c.velocity_kms = std::clamp(reen_v, 2.5, 13.0);
    c.altitude_km = std::clamp(reen_alt, 25.0, 100.0);
    c.aoa_deg = std::clamp(reen_aoa, 0.0, 45.0);
    c.nose_radius_m = std::clamp(reen_rn, 1.8, 6.5);
    c.mars_co2 = reen_mars;
    reen_sim = std::make_unique<ms::AtmosphericReentry3DSolver>(c);
    reen_pe = ms::buildAtmosphericReentry3DPEScene(*reen_sim);
    ms::setAtmosphericReentryCameraView(reen_pe, reen_view);
    if (reen_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.03;
    } else if (reen_view == 2) {
      orbit.target_yaw = 0.82; orbit.target_pitch = 0.28;
    } else {
      orbit.target_yaw = -0.58; orbit.target_pitch = 0.28;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildGalaxy61() {
    ms::GalaxyMergerConfig c{};
    c.scenario = ms::parseGalaxyMergerScenario(gal_scen);
    c.dark_matter_halo = std::clamp(gal_dm, 0.0, 2.2);
    c.mass_ratio_b_a = std::clamp(gal_ratio, 0.25, 1.25);
    c.impact_param = std::clamp(gal_b, 0.05, 2.8);
    c.dyn_friction = std::clamp(gal_fric, 0.0, 0.45);
    c.inclination_deg = std::clamp(gal_inc, 0.0, 85.0);
    gal_sim = std::make_unique<ms::GalaxyMergerNBody3DSolver>(c);
    gal_pe = ms::buildGalaxyMerger3DPEScene(*gal_sim);
    ms::setGalaxyMergerCameraView(gal_pe, gal_view);
    if (gal_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.50;
    } else if (gal_view == 2) {
      orbit.target_yaw = 1.52; orbit.target_pitch = 0.10;
    } else {
      orbit.target_yaw = 0.66; orbit.target_pitch = 0.58;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildQuantumComputer62() {
    ms::QuantumComputingConfig c{};
    c.scenario = ms::parseQuantumComputingScenario(qc_scen);
    c.rabi_freq_mhz = std::clamp(qc_rabi, 0.5, 60.0);
    c.detuning_mhz = std::clamp(qc_detune, -40.0, 40.0);
    c.t1_us = std::clamp(qc_t1, 5.0, 600.0);
    c.t2_us = std::clamp(qc_t2, 3.0, 600.0);
    qc_sim = std::make_unique<ms::QuantumComputingBloch3DSolver>(c);
    qc_pe = ms::buildQuantumComputingBloch3DPEScene(*qc_sim);
    ms::setQuantumComputingBlochCameraView(qc_pe, qc_view);
    if (qc_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.03;
    } else if (qc_view == 2) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 1.44;
    } else {
      orbit.target_yaw = 0.50; orbit.target_pitch = 0.36;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildLensAtlas() {
    ms::LensShapeConfig c{};
    c.scenario = ms::parseLensShapeScenario(lens_scen);
    c.glass = ms::parseLensGlassKind(lens_glass);
    c.focal_length_mm = std::clamp(lens_focal, 2.0, 12.0);
    c.f_number = std::clamp(lens_fno, 1.4, 8.0);
    c.thickness_mm = std::clamp(lens_thick, 0.35, 3.20);
    c.field_angle_deg = std::clamp(lens_field, -20.0, 20.0);
    c.wavelength_nm = std::clamp(lens_lam, 380.0, 750.0);
    c.ar_coated = lens_ar;
    c.show_ghosts = lens_ghosts;
    c.aspheric = lens_aspheric;
    lens_sim = std::make_unique<ms::LensShapeAtlasGhost3DSolver>(c);
    lens_pe = ms::buildLensShapeAtlas3DPEScene(*lens_sim);
    ms::setLensShapeAtlasCameraView(lens_pe, lens_view);
    if (lens_view == 1) {
      orbit.target_yaw = 0.0; orbit.target_pitch = 0.02;
    } else if (lens_view == 2) {
      orbit.target_yaw = -0.32; orbit.target_pitch = 0.14;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.20;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildWtcMegasim64(bool use_scenario_defaults) {
    const auto sc_enum = ms::parseWtcMegasimScenario(wtc_scen);
    ms::WtcMegasimConfig c = ms::defaultConfigForWtcScenario(sc_enum);
    if (use_scenario_defaults) {
      wtc_speed = c.impact_speed_m_s;
      wtc_floor = c.impact_floor_1idx;
      wtc_fuel = c.fuel_mass_kg;
      wtc_sfrm = c.base_sfrm_truss_mm;
      wtc_fire = c.fire_enabled;
      wtc_intact_sfrm = c.sfrm_intact_override;
      wtc_s4_scale = c.stage4_strength_scale;
    } else {
      c.impact_speed_m_s = std::clamp(wtc_speed, 40.0, 320.0);
      c.impact_floor_1idx = std::clamp(wtc_floor, 40, 105);
      c.fuel_mass_kg = std::clamp(wtc_fuel, 0.0, 45000.0);
      c.base_sfrm_truss_mm = std::clamp(wtc_sfrm, 0.0, 75.0);
      c.fire_enabled = wtc_fire;
      c.sfrm_intact_override = wtc_intact_sfrm;
      c.stage4_strength_scale = std::clamp(wtc_s4_scale, 0.5, 6.0);
    }
    c.cutaway_mode = wtc_cutaway;
    wtc_sim = std::make_unique<ms::WtcMegasim3DSolver>(c);
    wtc_pe = ms::buildWtcMegasim3DPEScene(*wtc_sim);
    ms::setWtcMegasimCameraView(wtc_pe, *wtc_sim, wtc_view);
    const bool north_hit = (c.tower_id == ms::WtcTowerId::Wtc1North);
    if (wtc_view == 1) {
      orbit.target_yaw = north_hit ? 2.48 : 0.62; orbit.target_pitch = 0.14;
    } else if (wtc_view == 2) {
      orbit.target_yaw = north_hit ? 2.40 : 0.72; orbit.target_pitch = 0.16;
    } else if (wtc_view == 3) {
      orbit.target_yaw = north_hit ? 2.54 : -0.56; orbit.target_pitch = -0.30;
    } else {
      orbit.target_yaw = north_hit ? 2.52 : -0.58; orbit.target_pitch = 0.14;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildPaperBurn64(bool auto_ignite) {
    ms::PaperBurnConfig c{};
    if (paper_preset == "dry_letter") {
      c.preset = ms::PaperBurnPreset::DryLetterSheet;
    } else if (paper_preset == "thin_tissue") {
      c.preset = ms::PaperBurnPreset::ThinTissueWisp;
    } else if (paper_preset == "wind_photo") {
      c.preset = ms::PaperBurnPreset::WindFannedPhoto;
    } else {
      c.preset = ms::PaperBurnPreset::CoatedPhotoPrint;
    }
    c.wind_leven = std::clamp(paper_wind, 0.02, 0.90);
    c.pace_scale = std::clamp(paper_pace, 0.15, 4.0);
    c.ambient_draft_cm_s = std::clamp(paper_draft, 0.0, 60.0);
    c.wind_fan_enabled = paper_fan;
    c.day_mode = paper_day;
    paper_sim = std::make_unique<ms::PaperCombustion3DSolver>(c);
    if (auto_ignite) {
      paper_sim->igniteDemo();
      for (int k = 0; k < 36; ++k) (void)paper_sim->step(0.022);
    }
    paper_pe = ms::buildPaperBurn3DPEScene(*paper_sim);
    ms::setPaperBurnCameraView(paper_pe, *paper_sim, paper_view);
    if (paper_view == 1) {
      orbit.target_yaw = 0.24; orbit.target_pitch = 0.18;
    } else if (paper_view == 2) {
      orbit.target_yaw = -0.18; orbit.target_pitch = 0.10;
    } else if (paper_view == 3) {
      orbit.target_yaw = 0.95; orbit.target_pitch = 0.16;
    } else {
      orbit.target_yaw = 0.34; orbit.target_pitch = 0.14;
    }
    orbit.target_zoom = 1.0;
  }

  void rebuildMpmTaylor() {
    if (const auto* al = ms::findSeedMaterial("al_6061_t6")) {
      ms::MlsMpm2DConfig cfg;
      cfg.domain_size_m = 0.20;
      cfg.grid_n = 40;
      mpm_taylor_sim = std::make_unique<ms::MlsMpm2DSolver>(*al, cfg);
      const double spd = std::clamp(mpm_impact_speed, 80.0, 700.0);
      mpm_taylor_sim->addParticleBox(0.0875, 0.016, 0.025, 0.065, 6, 16, 0.0, -spd);
      mpm_taylor_pe = ms::buildMpmParticlePEScene(*mpm_taylor_sim);
    }
  }

  void rebuildMpmCutting() {
    const auto* mat = ms::findSeedMaterial(cut_mat_id);
    const auto* jc = ms::findJohnsonCook(cut_mat_id);
    if (!mat || !jc) {
      mat = ms::findSeedMaterial("ti_6al_4v");
      jc = ms::findJohnsonCook("ti_6al_4v");
    }
    if (mat && jc) {
      ms::MpmMetalCuttingConfig cfg;
      cfg.grid_n = 48;
      cfg.depth_of_cut_m = std::clamp(cut_depth_mm, 0.8, 3.5) * 1e-3;
      cfg.rake_angle_deg = 12.0;
      cfg.physical_cutting_speed_m_s = std::clamp(cut_speed_m_s, 0.5, 12.0);
      cfg.tool_mode = (cut_tool_mode == 1)
          ? ms::CuttingToolMode::RotatingEndMill4Flute
          : ms::CuttingToolMode::LinearWedge;
      mpm_cut_sim = std::make_unique<ms::MlsMpmMetalCuttingSolver>(*mat, *jc, cfg);
      mpm_cut_pe = ms::buildMpmMetalCuttingPEScene(*mpm_cut_sim);
    }
  }

  void positionOrbitCamera(fs::Camera& cam, double tx, double ty, double tz, double base_dist) {
    const double aspect = static_cast<double>(std::max(1, width)) / static_cast<double>(std::max(1, height));
    const double r = std::max(0.005, base_dist * orbit.zoom);
    edit_cam.minDist = std::max(0.004, base_dist * 0.15);
    edit_cam.maxDist = std::max(5.0, base_dist * 6.0);
    edit_cam.x = tx + orbit.pan_x * base_dist * 0.45;
    edit_cam.y = ty;
    edit_cam.z = tz + orbit.pan_z * base_dist * 0.45;
    edit_cam.dist = r;
    edit_cam.yaw = orbit.yaw;
    edit_cam.pitch = std::clamp(orbit.pitch, -1.15, 1.50);
    if (orbit.cam_mode == 1) {
      edit_cam.top = true; edit_cam.fly = false; edit_cam.walk = false;
    } else if (orbit.cam_mode == 2) {
      edit_cam.top = false; edit_cam.fly = true; edit_cam.walk = false;
    } else if (orbit.cam_mode == 3) {
      edit_cam.top = false; edit_cam.fly = true; edit_cam.walk = true;
      edit_cam.y = std::max(ty * 0.35, 0.25 * base_dist);
    } else {
      edit_cam.top = false; edit_cam.fly = false; edit_cam.walk = false;
    }
    edit_cam.applyTo(cam, aspect);
  }

  void stepAndRender(double dt_s) {
    if (!ready) return;
    const bool paused = (dt_s <= 0.0);
    const double dt = paused ? 0.0 : std::clamp(dt_s * std::clamp(visual.time_scale, 0.001, 4.0), 0.00005, 0.08);
    anim_time += dt;

    fs::Scene* sc = nullptr;
    fs::Camera* cam = nullptr;
    double tx = 0.0, ty = 0.0, tz = 0.0, dist = 2.0;

    switch (active_scene) {
      case 0:  // Masonry Collapse
        if (masonry_sim && masonry_pe.scene) {
          if (!paused) {
            masonry_sim->step(dt);
            ms::syncMasonryWallPEScene(masonry_pe, *masonry_sim);
          }
          sc = masonry_pe.scene.get();
          cam = masonry_pe.camera.get();
          tx = 1.05; ty = 0.24; tz = 0.0; dist = 2.6;
        }
        break;
      case 1:  // Ballistics & Sloped Armor
        if (ballistics_pe.scene) {
          sc = ballistics_pe.scene.get();
          cam = ballistics_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 1.65;
        }
        break;
      case 2:  // Drivetrain Differential Gears
        if (gear_pe.scene) {
          const double spin_rate = std::max(0.4, gear_spec.input_rpm / 800.0);
          ms::syncDrivetrainGearPEScene(gear_pe, gear_spec, anim_time * spin_rate);
          sc = gear_pe.scene.get();
          cam = gear_pe.camera.get();
          tx = 0.06; ty = 0.0; tz = 0.0; dist = 0.42;
        }
        break;
      case 3:  // Working CRT TV Beam
        if (crt_pe.scene) {
          if (!paused || !crt_auto_raster) {
            const double by = crt_auto_raster ? (0.0075 * std::sin(anim_time * 4.5)) : (crt_by_mt * 1e-3);
            const double bx = crt_auto_raster ? (0.0045 * std::cos(anim_time * 1.4)) : (crt_bx_mt * 1e-3);
            rebuildCrt(bx, by);
          }
          static auto crt_cam = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.02, 10.0);
          sc = crt_pe.scene.get();
          cam = crt_cam.get();
          tx = 0.0; ty = 0.0; tz = 0.20; dist = 0.72;
        }
        break;
      case 4:  // Continuum FEM Fracturing Slab
        if (fem_sim && fem_pe.scene) {
          if (!paused) {
            fem_sim->step(0.002);
            ms::syncContinuumFem2DPEScene(fem_pe, *fem_sim, 6.0);
          }
          sc = fem_pe.scene.get();
          cam = fem_pe.camera.get();
          tx = 0.5 * fem_span_m; ty = 0.08; tz = 0.0; dist = std::max(1.4, fem_span_m * 1.35);
        }
        break;
      case 5:  // Laser Thermal Wake
        if (laser_sim && laser_pe.scene) {
          if (!paused) {
            laser_sim->step(0.015);
            ms::syncThermomechanicalPEScene(laser_pe, *laser_sim);
          }
          sc = laser_pe.scene.get();
          cam = laser_pe.camera.get();
          tx = 0.03; ty = 0.02; tz = 0.0; dist = 0.08;
        }
        break;
      case 6:  // MLS-MPM Taylor Impact
        if (mpm_taylor_sim && mpm_taylor_pe.scene) {
          if (!paused) {
            if (mpm_taylor_sim->timeS() > 0.00024) rebuildMpmTaylor();
            mpm_taylor_sim->step(0.000012);
            ms::syncMpmParticlePEScene(mpm_taylor_pe, *mpm_taylor_sim);
          }
          sc = mpm_taylor_pe.scene.get();
          cam = mpm_taylor_pe.camera.get();
          tx = 0.10; ty = 0.055; tz = 0.0; dist = 0.22;
        }
        break;
      case 7:  // MLS-MPM Continuum Metal Cutting (4-Flute End-Mill / Linear Wedge)
        if (mpm_cut_sim && mpm_cut_pe.scene) {
          if (!paused) {
            if (mpm_cut_sim->toolTipX() <= 0.0065) mpm_cut_sim->reset();
            mpm_cut_sim->advanceCut(0.00022);
            ms::syncMpmMetalCuttingPEScene(mpm_cut_pe, *mpm_cut_sim);
          }
          sc = mpm_cut_pe.scene.get();
          cam = mpm_cut_pe.camera.get();
          tx = 0.0115; ty = 0.0075; tz = 0.0; dist = 0.025;
        }
        break;
      case 8:  // Reinforced Concrete Rebar Slab
        if (rc_pe.scene) {
          sc = rc_pe.scene.get();
          cam = rc_pe.camera.get();
          tx = 0.90; ty = 0.09; tz = 0.0; dist = 2.6;
        }
        break;
      case 9:  // 500t Hydraulic Press Specimen Deformation & Fracture
        if (press_sim && press_pe.scene) {
          if (!paused) {
            if (press_sim->state().engineering_strain >= 0.80 || press_sim->state().platen_stalled_at_tonnage_limit) {
              rebuildPress();
            }
            press_sim->step(dt);
            ms::syncHydraulicPressPEScene(press_pe, *press_sim, press_cfg);
          }
          sc = press_pe.scene.get();
          cam = press_pe.camera.get();
          tx = 0.0; ty = 0.06; tz = 0.0; dist = 0.36;
        }
        break;
      case 10:  // Cutaway H13 HPDC Die Casting & Stefan Solidification
        if (hpdc_pe.scene) {
          if (!paused) {
            hpdc_phase = std::fmod(hpdc_phase + dt * 0.22, 1.0);
            ms::syncHpdcDieCastingPEScene(hpdc_pe, hpdc_spec, hpdc_res, hpdc_phase);
          }
          sc = hpdc_pe.scene.get();
          cam = hpdc_pe.camera.get();
          tx = 0.0; ty = 0.085; tz = 0.0; dist = 0.33;
        }
        break;
      case 11:  // Continuum MLS-MPM Armor / Ceramic JH-2 / Glass Impact & Spall
        if (mpm_bal_sim && mpm_bal_pe.scene) {
          if (!paused) {
            if (mpm_bal_sim->timeS() > 2.6e-4) rebuildMpmBallistics();
            mpm_bal_sim->step(4.2e-6);
            ms::syncMpmBallisticsPEScene(mpm_bal_pe, *mpm_bal_sim);
          }
          sc = mpm_bal_pe.scene.get();
          cam = mpm_bal_pe.camera.get();
          tx = 0.32; ty = 0.22; tz = 0.0; dist = 0.68;
        }
        break;
      case 12:  // 3D Architecture Sandbox (Multi-story Frame / Timber Cabin / Bridge on Piles)
        if (arch3d_sim && arch3d_pe.scene) {
          if (!paused) {
            arch3d_sim->step(dt);
            ms::syncArchitecture3DPEScene(arch3d_pe, *arch3d_sim);
          }
          sc = arch3d_pe.scene.get();
          cam = arch3d_pe.camera.get();
          tx = 0.0;
          ty = (arch3d_sim->config().preset == ms::ArchPreset3D::TimberCabinC24) ? 1.5 : 3.2;
          tz = 0.0;
          dist = (arch3d_sim->config().preset == ms::ArchPreset3D::BridgeOnPiles) ? 16.5 : 13.5;
        }
        break;
      case 13:  // 5-Axis Contour CNC & Fiber Laser Carving
        if (cnc3d_sim && cnc3d_pe.scene) {
          if (!paused) {
            if (cnc3d_sim->lastSummary().progress_pct >= 99.8) cnc3d_sim->reset();
            cnc3d_sim->step(dt * 1.4);
            ms::syncCncContour3DPEScene(cnc3d_pe, *cnc3d_sim);
          }
          sc = cnc3d_pe.scene.get();
          cam = cnc3d_pe.camera.get();
          tx = 0.0; ty = 0.015; tz = 0.0; dist = 0.20;
        }
        break;
      case 14:  // Implicit 3D Hex8 FEM + Phase-Field Fracture (incl. STL/OBJ Import)
        if (fem3d_sim && fem3d_pe.scene) {
          sc = fem3d_pe.scene.get();
          cam = fem3d_pe.camera.get();
          tx = 0.5 * fem3d_sim->config().domain_lx_m;
          ty = 0.5 * fem3d_sim->config().domain_ly_m;
          tz = 0.5 * fem3d_sim->config().domain_lz_m;
          dist = std::max(0.28, fem3d_sim->config().domain_lx_m * 1.55);
        }
        break;
      case 15:  // True 3D Multi-Material Continuum MLS-MPM
        if (mpm3d_sim && mpm3d_pe.scene) {
          if (!paused) {
            if (mpm3d_sim->timeS() > 1.85e-4) rebuildMpm3D();
            mpm3d_sim->step(3.8e-6);
            ms::syncMpm3DContinuumPEScene(mpm3d_pe, *mpm3d_sim, visual.smooth_isosurface);
          }
          sc = mpm3d_pe.scene.get();
          cam = mpm3d_pe.camera.get();
          tx = 0.5 * mpm3d_sim->config().domain_x_m;
          ty = 0.5 * mpm3d_sim->domainY();
          tz = 0.5 * mpm3d_sim->domainZ();
          dist = 0.50;
        }
        break;
      case 16:  // Compressible Blast Gas Dynamics (MUSCL-HLLC Euler + JWL) + Two-Way FSI
        if (blast_sim && blast_pe.scene) {
          if (!paused) {
            if (blast_sim->timeS() > 0.022) rebuildBlastFsi();
            blast_sim->step(0.00035);
            ms::syncBlastEulerFsiPEScene(blast_pe, *blast_sim);
          }
          sc = blast_pe.scene.get();
          cam = blast_pe.camera.get();
          tx = 0.5 * blast_sim->config().domain_lx_m;
          ty = 0.5 * blast_sim->config().domain_ly_m;
          tz = 0.4;
          dist = 15.0;
        }
        break;
      case 17:  // Full 3D Yee Maxwell FDTD + Induction Melting / Railgun / 3D PIC
        if (maxwell_sim && maxwell_pe.scene) {
          if (!paused) {
            maxwell_sim->step(4, 0.08);
            ms::syncMaxwell3DPEScene(maxwell_pe, *maxwell_sim);
          }
          sc = maxwell_pe.scene.get();
          cam = maxwell_pe.camera.get();
          tx = 0.5 * static_cast<double>(maxwell_sim->nx()) * maxwell_sim->dx();
          ty = 0.5 * static_cast<double>(maxwell_sim->ny()) * maxwell_sim->dx();
          tz = 0.5 * static_cast<double>(maxwell_sim->nz()) * maxwell_sim->dx();
          dist = 0.28;
        }
        break;
      case 18:  // 3D Atomistics (EAM Metals / Tersoff Covalent SiC + Nose-Hoover)
        if (atom_sim && atom_pe.scene) {
          if (!paused) {
            if (atom_sim->lastSummary().applied_strain_xx > 0.22) rebuildAtomMd3D();
            atom_sim->step(3, 0.003);
            ms::syncAtomisticMd3DPEScene(atom_pe, *atom_sim);
          }
          sc = atom_pe.scene.get();
          cam = atom_pe.camera.get();
          tx = 0.05 * atom_sim->boxLxA();
          ty = 0.05 * atom_sim->boxLyA();
          tz = 0.05 * atom_sim->boxLzA();
          dist = std::max(2.2, atom_sim->boxLxA() * 0.22);
        }
        break;
      case 19:  // 3D Spectral FFT-CPFEM Polycrystal Voronoi RVE
        if (cpfem_sim && cpfem_pe.scene) {
          sc = cpfem_pe.scene.get();
          cam = cpfem_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.30;
        }
        break;
      case 20:  // Interactive 3D World & Structure Builder (`pe_worldedit`)
        if (builder_sim && builder_pe.scene) {
          if (!paused && builder_sim_running) {
            (void)builder_sim->stepPhysics(dt);
          }
          ms::syncWorldBuilderPEScene(builder_pe, *builder_sim, builder_selected_id);
          sc = builder_pe.scene.get();
          cam = builder_pe.camera.get();
          tx = 0.0; ty = 2.2; tz = 0.0; dist = 10.2;
        }
        break;
      case 21:  // 3D Water / Ice / Steam Hydrodynamics + Refractive Marching Isosurface
        if (water3d_sim && water3d_pe.scene) {
          if (!paused) {
            if (water3d_sim->timeS() > 3.2) rebuildWater3D();
            (void)water3d_sim->step(0.012);
          }
          ms::syncFluid3DPhasePEScene(water3d_pe, *water3d_sim, true);
          sc = water3d_pe.scene.get();
          cam = water3d_pe.camera.get();
          tx = 0.5 * water3d_sim->config().domain_lx_m;
          ty = 0.35 * water3d_sim->config().domain_ly_m;
          tz = 0.5 * water3d_sim->config().domain_lz_m;
          dist = 0.85;
        }
        break;
      case 22:  // Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Combustion Fireball
        if (blast3d_sim && blast3d_pe.scene) {
          if (!paused) {
            if (blast3d_sim->timeS() > 0.022) rebuildBlast3D();
            (void)blast3d_sim->step(0.00055);
            ms::syncBlast3DCombustionPEScene(blast3d_pe, *blast3d_sim);
          }
          sc = blast3d_pe.scene.get();
          cam = blast3d_pe.camera.get();
          tx = 0.5 * blast3d_sim->config().domain_lx_m;
          ty = 0.35 * blast3d_sim->config().domain_ly_m;
          tz = 0.5 * blast3d_sim->config().domain_lz_m;
          dist = 28.0;
        }
        break;
      case 23:  // Direct 3D Multi-Part Assembly, Bolt/Weld Contacts & STL/OBJ Workbench
        if (assembly_sim && assembly_pe.scene) {
          ms::syncAssemblyContactPEScene(assembly_pe, *assembly_sim);
          sc = assembly_pe.scene.get();
          cam = assembly_pe.camera.get();
          tx = 0.14; ty = 0.13; tz = 0.10; dist = 0.62;
        }
        break;
      case 24:  // 3D Cohesive Zone / XFEM Fracture & Colliding 6-DOF Rigid Fragments
        if (cohesive_sim && cohesive_pe.scene) {
          if (!paused) {
            if (cohesive_sim->timeS() > 2.2) rebuildCohesive3D();
            (void)cohesive_sim->step(0.016);
            ms::syncCohesiveFracture3DPEScene(cohesive_pe, *cohesive_sim);
          }
          sc = cohesive_pe.scene.get();
          cam = cohesive_pe.camera.get();
          tx = 0.0; ty = 0.24; tz = 0.0; dist = 1.05;
        }
        break;
      case 25:  // Unstructured 3D Tet10 Contact FEM + Augmented-Lagrangian Friction
        if (!tet10_sim) rebuildTet10();
        if (tet10_sim && tet10_pe.scene) {
          ms::syncTet10ContactPEScene(tet10_pe, *tet10_sim);
          sc = tet10_pe.scene.get();
          cam = tet10_pe.camera.get();
          tx = 0.0; ty = 0.015; tz = 0.0; dist = 0.16;
        }
        break;
      case 26:  // Ballistics & Armor Lab 2.0 (HEAT Shaped-Charge Jet & HE-FRAG)
        if (bal2_sim && bal2_pe.scene) {
          if (!paused) {
            if (bal2_sim->timeUs() > 140.0) bal2_sim->reset();
            (void)bal2_sim->step(2.8);
            ms::syncBallisticsV2PEScene(bal2_pe, *bal2_sim);
          }
          sc = bal2_pe.scene.get();
          cam = bal2_pe.camera.get();
          tx = 0.02; ty = 0.08; tz = 0.0; dist = 1.15;
        }
        break;
      case 27:  // Multiaxial Fatigue, Paris-Erdogan Crack, Creep & Corrosion
        if (fat_sim && fat_pe.scene) {
          ms::syncFatigueCrackPEScene(fat_pe, *fat_sim);
          sc = fat_pe.scene.get();
          cam = fat_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.36;
        }
        break;
      case 28:  // Thin Shells, Cosserat Wire Ropes & 8-Ply CFRP Laminate
        if (shell_sim && shell_pe.scene) {
          if (!paused && shell_sim->config().mode != ms::ShellRopeCompositeMode::CfrpHashinDelamination) {
            if (shell_sim->lastSummary().sim_time_s > 2.5) shell_sim->reset();
            (void)shell_sim->step(0.018);
            ms::syncShellsRopesCompositesPEScene(shell_pe, *shell_sim);
          }
          sc = shell_pe.scene.get();
          cam = shell_pe.camera.get();
          tx = 0.0; ty = 0.05; tz = 0.0; dist = 0.65;
        }
        break;
      case 29:  // Physical Devices (Cyclotron / Magnetron / Li-ion Runaway / PCB BGA)
        if (emdev_sim && emdev_pe.scene) {
          if (!paused) {
            if (emdev_sim->config().mode == ms::EmDeviceMode::LiIonThermalRunaway &&
                emdev_sim->lastSummary().sim_time_s > 40.0) {
              emdev_sim->reset();
            }
            (void)emdev_sim->step(0.35);
            ms::syncEmDevicesBatteryPEScene(emdev_pe, *emdev_sim);
          }
          sc = emdev_pe.scene.get();
          cam = emdev_pe.camera.get();
          tx = 0.0; ty = 0.05; tz = 0.0; dist = 0.68;
        }
        break;
      case 30:  // Industrial Manufacturing 2.0 (SLM Keyhole / Sheet FLD / 5-Axis Tool Wear)
        if (slm_sim && slm_pe.scene) {
          if (!paused && slm_sim->config().mode == ms::ManufacturingV2Mode::SlmLaserKeyhole) {
            (void)slm_sim->step(0.025);
            ms::syncSlmFormingPEScene(slm_pe, *slm_sim);
          }
          sc = slm_pe.scene.get();
          cam = slm_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.66;
        }
        break;
      case 31:  // Quantum Slater-Koster / CALPHAD Quench + Seamless Multiscale Zoom Rig
        if (qcal_sim && qcal_pe.scene) {
          ms::syncQuantumCalphadMultiscalePEScene(qcal_pe, *qcal_sim, multiscale_zoom);
          sc = qcal_pe.scene.get();
          cam = qcal_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0;
          dist = 0.92 - 0.50 * multiscale_zoom;
        }
        break;
      case 32:  // Automotive Engineering Studio
        if (!auto_sim) rebuildAutoStudio();
        if (auto_sim && auto_pe.scene) {
          if (!paused) {
            (void)auto_sim->step(dt);
            ms::syncAutomotiveStudioPEScene(auto_pe, *auto_sim);
          }
          sc = auto_pe.scene.get();
          cam = auto_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.62;
        }
        break;
      case 33:  // Architecture 2.0 (3D SIMP Topology / Pile Liquefaction / Seismic Pancake)
        if (!arch_topo_sim) rebuildArchTopo();
        if (arch_topo_sim && arch_topo_pe.scene) {
          if (!paused) {
            if (arch_topo_sim->config().mode == ms::ArchTopoSeismicMode::SeismicPancakeCollapse &&
                arch_topo_sim->lastSummary().sim_time_s > 9.5) {
              arch_topo_sim->reset();
            }
            (void)arch_topo_sim->step(dt);
            ms::syncArchTopoSeismicPEScene(arch_topo_pe, *arch_topo_sim);
          }
          sc = arch_topo_pe.scene.get();
          cam = arch_topo_pe.camera.get();
          tx = 0.0;
          ty = (arch_topo_sim->config().mode == ms::ArchTopoSeismicMode::SeismicPancakeCollapse) ? 1.0 : 0.15;
          tz = 0.0;
          dist = (arch_topo_sim->config().mode == ms::ArchTopoSeismicMode::SeismicPancakeCollapse) ? 3.8 : 1.35;
        }
        break;
      case 34:  // 3D Unstructured Tetrahedral Mesher & Custom CAD Test Bench
        if (!cad_tet_sim) rebuildCadTet();
        if (cad_tet_sim && cad_tet_pe.scene) {
          ms::syncCadTetBenchPEScene(cad_tet_pe, *cad_tet_sim);
          sc = cad_tet_pe.scene.get();
          cam = cad_tet_pe.camera.get();
          tx = 0.0; ty = 0.01; tz = 0.0; dist = 0.24;
        }
        break;
      case 35:  // Modal Vibroacoustics & 3D Ultrasonic NDT Flaw Detector
        if (!acoustics_sim) rebuildAcoustics();
        if (acoustics_sim && acoustics_pe.scene) {
          ms::syncAcousticsNdtPEScene(acoustics_pe, *acoustics_sim, anim_time);
          sc = acoustics_pe.scene.get();
          cam = acoustics_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.56;
        }
        break;
      case 36:  // Working CRT Television 2.0 + BLDC Motor + Meissner Superconductor
        if (!crt2_sim) rebuildCrtV2();
        if (crt2_sim && crt2_pe.scene) {
          if (!paused) {
            (void)crt2_sim->step(dt);
            ms::syncCrtV2DevicesPEScene(crt2_pe, *crt2_sim);
          }
          sc = crt2_pe.scene.get();
          cam = crt2_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.72;
        }
        break;
      case 37:  // Plasma Arc, Galvanic Corrosion & 3D Dielectric Breakdown Lichtenberg Tree
        if (!plasma_sim) rebuildPlasmaChem();
        if (plasma_sim && plasma_pe.scene) {
          ms::syncPlasmaChemistryPEScene(plasma_pe, *plasma_sim);
          sc = plasma_pe.scene.get();
          cam = plasma_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.58;
        }
        break;
      case 38:  // Quantum 2.0 (Kohn-Sham DFT / ReaxFF Reactive MD / 3D Frank-Read Dislocations)
        if (!q2_sim) rebuildQuantumV2();
        if (q2_sim && q2_pe.scene) {
          if (!paused) {
            (void)q2_sim->step(0.08);
            ms::syncQuantumDftReaxDddPEScene(q2_pe, *q2_sim);
          }
          sc = q2_pe.scene.get();
          cam = q2_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.65;
        }
        break;
      case 39:  // Ballistics 3.0: Full 3D Tank Armor Assembly + Behind-Armor Spall Cone
        if (!tank3_sim) rebuildTank3();
        if (tank3_sim && tank3_pe.scene) {
          if (!paused) {
            if (tank3_sim->lastSummary().sim_time_ms > 3.2) tank3_sim->reset();
            (void)tank3_sim->step(0.06);
            ms::syncTankBallistics3DPEScene(tank3_pe, *tank3_sim);
          }
          sc = tank3_pe.scene.get();
          cam = tank3_pe.camera.get();
          tx = 0.25; ty = 0.55; tz = 0.0; dist = 3.2;
        }
        break;
      case 40:  // Forming & Forging Studio 2.0
        if (!form2_sim) rebuildForm2();
        if (form2_sim && form2_pe.scene) {
          if (!paused) {
            if (form2_sim->lastSummary().stroke_pct >= 98.0) form2_sim->reset();
            (void)form2_sim->step(dt);
            ms::syncFormingStudioPEScene(form2_pe, *form2_sim);
          }
          sc = form2_pe.scene.get();
          cam = form2_pe.camera.get();
          tx = 0.0; ty = 0.07; tz = 0.0; dist = 0.45;
        }
        break;
      case 41:  // Virtual Machining & Thermal Joining 3.0
        if (!mach3_sim) rebuildMach3();
        if (mach3_sim && mach3_pe.scene) {
          if (!paused) {
            (void)mach3_sim->step(dt);
            ms::syncMachiningJoiningV3PEScene(mach3_pe, *mach3_sim);
          }
          sc = mach3_pe.scene.get();
          cam = mach3_pe.camera.get();
          tx = 0.0; ty = 0.03; tz = 0.0; dist = 0.42;
        }
        break;
      case 42:  // Civil Eurocode Calculator & Asphalt Alligator Fatigue 2.0
        if (!civ3_sim) rebuildCiv3();
        if (civ3_sim && civ3_pe.scene) {
          if (!paused) {
            (void)civ3_sim->step(dt);
            ms::syncCivilAsphaltV3PEScene(civ3_pe, *civ3_sim);
          }
          sc = civ3_pe.scene.get();
          cam = civ3_pe.camera.get();
          tx = 0.0; ty = 0.6; tz = 0.0; dist = 6.2;
        }
        break;
      case 43:  // Automotive Engineering Workshop 2.0 (850 C Brake Disc / Euro NCAP / Gearbox)
        if (!auto2_sim) rebuildAuto2();
        if (auto2_sim && auto2_pe.scene) {
          if (!paused) {
            if (auto2_sim->lastSummary().sim_time_s > 4.2) auto2_sim->reset();
            (void)auto2_sim->step(dt);
            ms::syncAutoWorkshopV2PEScene(auto2_pe, *auto2_sim);
          }
          sc = auto2_pe.scene.get();
          cam = auto2_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.62;
        }
        break;
      case 44:  // Working Devices 3.0 (Real X-Ray Tube / CRT 3.0 Implosion / Busbar SC)
        if (!dev3_sim) rebuildDev3();
        if (dev3_sim && dev3_pe.scene) {
          if (!paused) {
            if (dev3_sim->lastSummary().sim_time_s > 2.8) dev3_sim->reset();
            (void)dev3_sim->step(dt);
            ms::syncDevicesXrayCrt3PEScene(dev3_pe, *dev3_sim);
          }
          sc = dev3_pe.scene.get();
          cam = dev3_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.68;
        }
        break;
      case 45:  // Soft Matter, Paper Wetting/Origami, 3D Kevlar Weave & Granular DEM
        if (!soft_sim) rebuildSoftDem();
        if (soft_sim && soft_pe.scene) {
          if (!paused) {
            if (soft_sim->lastSummary().sim_time_s > 2.6) soft_sim->reset();
            (void)soft_sim->step(dt);
            ms::syncSoftDemPEScene(soft_pe, *soft_sim);
          }
          sc = soft_pe.scene.get();
          cam = soft_pe.camera.get();
          tx = 0.0; ty = 0.06; tz = 0.0; dist = 0.52;
        }
        break;
      case 46:  // Coupled 2-Way FSI, Water Hammer, Leidenfrost Steel Quench & Aeroelastic Flutter
        if (!fsi_sim) rebuildFsi();
        if (fsi_sim && fsi_pe.scene) {
          if (!paused) {
            if (fsi_sim->lastSummary().sim_time_s > 8.5) fsi_sim->reset();
            (void)fsi_sim->step(dt);
            ms::syncFsiLeidenfrostPEScene(fsi_pe, *fsi_sim);
          }
          sc = fsi_pe.scene.get();
          cam = fsi_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.64;
        }
        break;
      case 47:  // Interactive CALPHAD Alloy Designer, H-Embrittlement & Mass Concrete Hydration
        if (!alloy_sim) rebuildAlloy();
        if (alloy_sim && alloy_pe.scene) {
          ms::syncAlloyDesignerChemPEScene(alloy_pe, *alloy_sim);
          sc = alloy_pe.scene.get();
          cam = alloy_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.44;
        }
        break;
      case 48:  // Quantum 3.0 (3D KS Orbitals / Multiscale Bridge / Neutron Radiation Cascade)
        if (!q3_sim) rebuildQ3();
        if (q3_sim && q3_pe.scene) {
          if (!paused) {
            (void)q3_sim->step(0.06);
            ms::syncQuantumV3RadiationPEScene(q3_pe, *q3_sim);
          }
          sc = q3_pe.scene.get();
          cam = q3_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.62;
        }
        break;
      case 49:  // Generative Inverse Design Pareto Front
        if (!pareto_ready) rebuildPareto();
        if (pareto_pe.scene) {
          ms::syncGenerativeParetoPEScene(pareto_pe, pareto_res);
          sc = pareto_pe.scene.get();
          cam = pareto_pe.camera.get();
          tx = 0.0; ty = 0.12; tz = 0.0; dist = 0.78;
        }
        break;
      case 50:  // Unified Freeform 3D Sandbox + A/B Material Comparison + Live Virtual Sensors
        if (!sbx_sim) rebuildSandbox();
        if (sbx_sim && sbx_pe.scene) {
          if (!paused) {
            if (sbx_sim->lastSummary().sim_time_s > 6.5) sbx_sim->reset();
            (void)sbx_sim->step(dt);
            ms::syncUnifiedSandboxAbPEScene(sbx_pe, *sbx_sim);
          }
          sc = sbx_pe.scene.get(); cam = sbx_pe.camera.get();
          tx = 0.0; ty = 0.10; tz = 0.0; dist = 0.88;
        }
        break;
      case 51:
        if (!afem_sim) rebuildAfem();
        if (afem_sim && afem_pe.scene) {
          sc = afem_pe.scene.get(); cam = afem_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.82;
        }
        break;
      case 52:
        if (!pf3_sim) rebuildPf3();
        if (pf3_sim && pf3_pe.scene) {
          if (!paused) {
            if (pf3_sim->lastSummary().sim_time_us > 85.0) pf3_sim->reset();
            (void)pf3_sim->step(dt * 240.0);
            ms::syncPhaseField3DPEScene(pf3_pe, *pf3_sim);
          }
          sc = pf3_pe.scene.get(); cam = pf3_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.38;
        }
        break;
      case 53:
        if (!exj_ready) rebuildExj();
        if (exj_pe.scene) {
          if (!paused) { exj_anim += dt; ms::syncExactJobReplayPEScene(exj_pe, exj_res, exj_anim); }
          sc = exj_pe.scene.get(); cam = exj_pe.camera.get();
          tx = 0.0; ty = 0.12; tz = 0.0; dist = 0.82;
        }
        break;
      case 54:
        if (!cad5_sim) rebuildCad5();
        if (cad5_sim && cad5_pe.scene) {
          sc = cad5_pe.scene.get(); cam = cad5_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.62;
        }
        break;
      case 55:
        if (!cnc5_sim) rebuildCnc5();
        if (cnc5_sim && cnc5_pe.scene) {
          if (!paused) { (void)cnc5_sim->step(dt); ms::syncCnc5AxisGCodePEScene(cnc5_pe, *cnc5_sim); }
          sc = cnc5_pe.scene.get(); cam = cnc5_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.56;
        }
        break;
      case 56:
        if (!pr3_sim) rebuildPr3();
        if (pr3_sim && pr3_pe.scene) {
          if (!paused) {
            if (pr3_sim->lastSummary().sim_time_ms > 2400.0) pr3_sim->reset();
            (void)pr3_sim->step(dt);
            ms::syncPressMultilayerV3PEScene(pr3_pe, *pr3_sim);
          }
          sc = pr3_pe.scene.get(); cam = pr3_pe.camera.get();
          tx = 0.0; ty = 0.10; tz = 0.0; dist = 0.62;
        }
        break;
      case 57:
        if (!dev4_sim) rebuildDev4();
        if (dev4_sim && dev4_pe.scene) {
          if (!paused) { (void)dev4_sim->step(dt); ms::syncWorkingDevicesV4PEScene(dev4_pe, *dev4_sim); }
          sc = dev4_pe.scene.get(); cam = dev4_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.72;
        }
        break;
      case 58:
        if (!bld_sim) rebuildBld();
        if (bld_sim && bld_pe.scene) {
          if (!paused) {
            if (bld_sim->lastSummary().sim_time_s > 3.2) bld_sim->reset();
            (void)bld_sim->step(dt);
            ms::syncBuildingCollapsePEScene(bld_pe, *bld_sim);
          }
          sc = bld_pe.scene.get(); cam = bld_pe.camera.get();
          tx = 0.0; ty = 0.22; tz = 0.0; dist = 0.96;
        }
        break;
      case 59:
        if (!rd3_sim) rebuildRd3();
        if (rd3_sim && rd3_pe.scene) {
          if (!paused) { (void)rd3_sim->step(dt); ms::syncRoadPavementV3PEScene(rd3_pe, *rd3_sim); }
          sc = rd3_pe.scene.get(); cam = rd3_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.84;
        }
        break;
      case 60:
        if (!bal4_sim) rebuildBal4();
        if (bal4_sim && bal4_pe.scene) {
          if (!paused) {
            if (bal4_sim->lastSummary().sim_time_ms > 2.4) bal4_sim->reset();
            (void)bal4_sim->step(dt * 1.4);
            ms::syncBallisticsV4PEScene(bal4_pe, *bal4_sim);
          }
          sc = bal4_pe.scene.get(); cam = bal4_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.70;
        }
        break;
      case 61:
        if (!cea_sim) rebuildCea();
        if (cea_sim && cea_pe.scene) {
          if (!paused) {
            if (cea_sim->lastSummary().sim_time_s > 5.0) cea_sim->reset();
            (void)cea_sim->step(dt);
            ms::syncThermoChemCeaPEScene(cea_pe, *cea_sim);
          }
          sc = cea_pe.scene.get(); cam = cea_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.68;
        }
        break;
      case 62:
        if (!qb4_sim) rebuildQb4();
        if (qb4_sim && qb4_pe.scene) {
          if (!paused) { (void)qb4_sim->step(dt); ms::syncQuantumBioV4PEScene(qb4_pe, *qb4_sim); }
          sc = qb4_pe.scene.get(); cam = qb4_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.60;
        }
        break;
      case 63:
        if (!br3_sim) rebuildBridge3D();
        if (br3_sim && br3_pe.scene) {
          if (!paused) { (void)br3_sim->step(dt); }
          ms::syncBridgeMechanics3DPEScene(br3_pe, *br3_sim, br3_show_moment);
          sc = br3_pe.scene.get(); cam = br3_pe.camera.get();
          const auto bt = br3_sim->config().type;
          const bool tall_pylons = (bt == ms::BridgeArchType::SuspensionCatenary ||
                                    bt == ms::BridgeArchType::CableStayedFan ||
                                    bt == ms::BridgeArchType::CantileverTruss);
          tx = 0.0;
          ty = tall_pylons ? 4.2 : 1.6;
          tz = 0.0;
          dist = std::clamp(br3_span * (tall_pylons ? 1.08 : 0.94), 34.0, 118.0);
        }
        break;
      case 64:
        if (!pt_sim) rebuildPowertrain();
        if (pt_sim && pt_pe.scene) {
          if (!paused) { (void)pt_sim->step(dt); ms::syncPowertrainCutawayPEScene(pt_pe, *pt_sim); }
          sc = pt_pe.scene.get(); cam = pt_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.44;
        }
        break;
      case 65:
        if (!cncv_sim) rebuildCncVoxel();
        if (cncv_sim && cncv_pe.scene) {
          if (!paused) { (void)cncv_sim->step(dt); ms::syncCncVoxelChipPEScene(cncv_pe, *cncv_sim); }
          sc = cncv_pe.scene.get(); cam = cncv_pe.camera.get();
          tx = 0.0; ty = 0.04; tz = 0.0; dist = 0.36;
        }
        break;
      case 66:
        if (!armr_sim) rebuildArmorRange();
        if (armr_sim && armr_pe.scene) {
          if (!paused) {
            if (armr_sim->lastSummary().sim_time_us > 1400.0) armr_sim->reset();
            (void)armr_sim->step(18.0);
            ms::syncArmorRangeCutawayPEScene(armr_pe, *armr_sim);
          }
          sc = armr_pe.scene.get(); cam = armr_pe.camera.get();
          tx = 0.14; ty = 0.02; tz = 0.0; dist = 0.64;
        }
        break;
      case 67:
        if (!vlab_sim) rebuildVirtualLab();
        if (vlab_sim && vlab_pe.scene) {
          if (!paused) {
            if (vlab_sim->lastSummary().progress_01 >= 1.0) vlab_sim->reset();
            (void)vlab_sim->step(dt);
            ms::syncVirtualMaterialLabPEScene(vlab_pe, *vlab_sim);
          }
          sc = vlab_pe.scene.get(); cam = vlab_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.56;
        }
        break;
      case 68:
        if (!crt5_sim) rebuildCrtV5();
        if (crt5_sim && crt5_pe.scene) {
          if (!paused) { (void)crt5_sim->step(dt); ms::syncInteractiveCrtV5PEScene(crt5_pe, *crt5_sim); }
          sc = crt5_pe.scene.get(); cam = crt5_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.04; dist = 0.72;
        }
        break;
      case 69:  // Track 1: Drag & Drop 3D CAD (STL/OBJ) Voxel Fracture
        if (!cad7_sim) rebuildCad7();
        if (cad7_sim && cad7_pe.scene) {
          if (!paused) { (void)cad7_sim->step(dt); ms::syncCadDropFracturePEScene(cad7_pe, *cad7_sim); }
          sc = cad7_pe.scene.get(); cam = cad7_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 0.85;
        }
        break;
      case 70:  // Track 2: Interactive 3D Building / Timber Izba / Balcony / Eurocode 7 Piles
        if (!bld7_sim) rebuildBld7();
        if (bld7_sim && bld7_pe.scene) {
          if (!paused) { (void)bld7_sim->step(dt); ms::syncBuildingIzbaCollapsePEScene(bld7_pe, *bld7_sim); }
          sc = bld7_pe.scene.get(); cam = bld7_pe.camera.get();
          tx = 0.2; ty = 1.6; tz = 0.0; dist = 8.4;
        }
        break;
      case 71:  // Track 3: Universal 500-Ton Hydraulic Press & Prince Rupert Glass Shatter
        if (!prs7_sim) rebuildPress7();
        if (prs7_sim && prs7_pe.scene) {
          if (!paused) {
            if (prs7_sim->summary().sim_time_s > 6.5) prs7_sim->reset();
            (void)prs7_sim->step(dt);
            ms::syncHydraulicPressCrashPEScene(prs7_pe, *prs7_sim);
          }
          sc = prs7_pe.scene.get(); cam = prs7_pe.camera.get();
          tx = 0.0; ty = 0.16; tz = 0.0; dist = 0.84;
        }
        break;
      case 72:  // Track 4: Full 3D Main Battle Tank X-Ray Ballistics & Internal Modules
        if (!tnk7_sim) rebuildTank7();
        if (tnk7_sim && tnk7_pe.scene) {
          if (!paused) {
            if (tnk7_sim->summary().sim_time_us > 4500.0) tnk7_sim->reset();
            (void)tnk7_sim->step(dt * 1200.0);
            ms::syncTankXrayBallisticsPEScene(tnk7_pe, *tnk7_sim);
          }
          sc = tnk7_pe.scene.get(); cam = tnk7_pe.camera.get();
          if (visual.camera_mode == 1) {
            // Bullet-Cam follows incoming APFSDS/ATGM dart!
            tx = tnk7_sim->summary().proj_x; ty = tnk7_sim->summary().proj_y; tz = tnk7_sim->summary().proj_z; dist = 2.4;
          } else {
            tx = -0.2; ty = 0.85; tz = 0.0; dist = 5.4;
          }
        }
        break;
      case 73:  // Track 5: 3D Multi-Layer Asphalt Pavement, Frost-Thaw Heave & Heavy 240t Convoy
        if (!asp7_sim) rebuildAsphalt7();
        if (asp7_sim && asp7_pe.scene) {
          if (!paused) { (void)asp7_sim->step(dt); ms::syncAsphaltFrostConvoyPEScene(asp7_pe, *asp7_sim); }
          sc = asp7_pe.scene.get(); cam = asp7_pe.camera.get();
          if (visual.camera_mode == 1) {
            tx = asp7_sim->summary().vehicle_x_m; ty = 0.55; tz = 0.0; dist = 3.6;
          } else {
            tx = 0.0; ty = 0.35; tz = 0.0; dist = 6.2;
          }
        }
        break;
      case 74:  // Track 6: 3D XPBD Soft Bodies (Kevlar / Wire Rope / Paper / Rubber / 5-Material Contrast)
        if (!sft7_sim) rebuildSoft7();
        if (sft7_sim && sft7_pe.scene) {
          if (!paused) { (void)sft7_sim->step(dt); ms::syncSoftFiberRopePaperPEScene(sft7_pe, *sft7_sim); }
          sc = sft7_pe.scene.get(); cam = sft7_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 1.75;
        }
        break;
      case 75:  // Track 7: Working 3D EM Motor, Fiber Laser / BGA Solder, MOSFET & YBCO Superconductor
        if (!dev7_sim) rebuildDev7();
        if (dev7_sim && dev7_pe.scene) {
          if (!paused) { (void)dev7_sim->step(dt); ms::syncEmLaserQuantumPEScene(dev7_pe, *dev7_sim); }
          sc = dev7_pe.scene.get(); cam = dev7_pe.camera.get();
          tx = 0.0; ty = 0.02; tz = 0.0; dist = 0.86;
        }
        break;
      case 76:  // Track 9: True Realtime-vs-Exact h-Adaptive Convergence 3D Error Heatmap
        if (!ex7_sim) rebuildExact7();
        if (ex7_sim && ex7_pe.scene) {
          sc = ex7_pe.scene.get(); cam = ex7_pe.camera.get();
          tx = 0.0; ty = 0.05; tz = 0.0; dist = 1.05;
        }
        break;
      case 77:  // Track 14: DriveSim `*.fspatch.json` 3D Map Editor & Live Material Destruction
        if (!map7_sim) rebuildMap7();
        if (map7_sim && map7_pe.scene) {
          if (!paused) { (void)map7_sim->step(dt); ms::syncDriveSimMapEditorPEScene(map7_pe, *map7_sim); }
          sc = map7_pe.scene.get(); cam = map7_pe.camera.get();
          tx = 0.0; ty = 0.35; tz = 0.0; dist = 6.6;
        }
        break;
      case 78:  // 8.0 Track 1: True 3D Sparse CSR Tet4/Tet10 PCG FEM + Modal Eigenmodes (+ Live GLB Import!)
        if (!sfem8_sim) rebuildSfem8();
        if (sfem8_sim && sfem8_pe.scene) {
          if (!sfem8_glb_overlay) {
            ms::syncSparseFemModal3DPEScene(sfem8_pe, *sfem8_sim, anim_time * 4.5);
          }
          sc = sfem8_pe.scene.get(); cam = sfem8_pe.camera.get();
          tx = 0.30; ty = 0.06; tz = 0.04; dist = 1.25;
        }
        break;
      case 79:  // 8.0 Track 2: Unified 2-Way Coupled 3D Destruction Sandbox
        if (!dest8_sim) rebuildDest8();
        if (dest8_sim && dest8_pe.scene) {
          if (!paused) {
            if (dest8_sim->summary().sim_time_s > 4.5) dest8_sim->reset();
            (void)dest8_sim->step(dt);
            ms::syncUnifiedDestruction3DPEScene(dest8_pe, *dest8_sim);
          }
          sc = dest8_pe.scene.get(); cam = dest8_pe.camera.get();
          tx = 0.0; ty = 0.85; tz = 0.0; dist = 5.4;
        }
        break;
      case 80:  // 8.0 Track 5: Structural Code-Check CAD & 3D Rebar Cage (EC2/3/5/7)
        if (!code8_sim) rebuildCode8();
        if (code8_sim && code8_pe.scene) {
          sc = code8_pe.scene.get(); cam = code8_pe.camera.get();
          tx = 0.0; ty = 0.25; tz = 0.0; dist = 6.2;
        }
        break;
      case 81:  // 8.0 Track 6: Full-Vehicle 3D Chassis, Suspension Fatigue & Euro-NCAP Crash
        if (!veh8_sim) rebuildVeh8();
        if (veh8_sim && veh8_pe.scene) {
          if (!paused) {
            if (veh8_sim->summary().sim_time_s > 0.45) veh8_sim->reset();
            (void)veh8_sim->step(dt * 0.25);
            ms::syncVehicleChassisFatiguePEScene(veh8_pe, *veh8_sim);
          }
          sc = veh8_pe.scene.get(); cam = veh8_pe.camera.get();
          tx = 0.0; ty = 0.75; tz = 0.0; dist = 4.6;
        }
        break;
      case 82:  // 8.0 Track 7: Megastructures & Geomechanics (Skyscraper TMD, Dam, TBM, Tacoma)
        if (!mega8_sim) rebuildMega8();
        if (mega8_sim && mega8_pe.scene) {
          if (!paused) { (void)mega8_sim->step(dt); ms::syncMegastructuresGeomechPEScene(mega8_pe, *mega8_sim); }
          sc = mega8_pe.scene.get(); cam = mega8_pe.camera.get();
          tx = 0.0; ty = 1.6; tz = 0.0; dist = 6.8;
        }
        break;
      case 83:  // 8.0 Track 8: Deep-Sea Implosion, Naval UNDEX, Rocket Nozzle & Bird-Strike
        if (!aero8_sim) rebuildAero8();
        if (aero8_sim && aero8_pe.scene) {
          if (!paused) {
            if (aero8_sim->summary().sim_time_s > 3.5) aero8_sim->reset();
            (void)aero8_sim->step(dt);
            ms::syncNavalAerospaceExtremePEScene(aero8_pe, *aero8_sim);
          }
          sc = aero8_pe.scene.get(); cam = aero8_pe.camera.get();
          tx = 0.0; ty = 0.25; tz = 0.0; dist = 4.4;
        }
        break;
      case 84:  // 8.0 Track 9: Quantum Split-Step TDSE, Stealth FDTD RCS & Li-Ion 18650 Pack
        if (!qtb8_sim) rebuildQtb8();
        if (qtb8_sim && qtb8_pe.scene) {
          if (!paused) {
            if (qtb8_sim->summary().sim_time_s > 3.8) qtb8_sim->reset();
            (void)qtb8_sim->step(dt);
            ms::syncQuantumTdseFdtdBatteryPEScene(qtb8_pe, *qtb8_sim);
          }
          sc = qtb8_pe.scene.get(); cam = qtb8_pe.camera.get();
          tx = 0.0; ty = 0.45; tz = 0.0; dist = 3.6;
        }
        break;
      case 85:  // 8.0 Track 11: Lab Curve Fitting Studio (Levenberg-Marquardt Exp vs Model)
        if (!fit8_sim) rebuildFit8();
        if (fit8_sim && fit8_pe.scene) {
          sc = fit8_pe.scene.get(); cam = fit8_pe.camera.get();
          tx = 0.0; ty = 0.55; tz = 0.0; dist = 3.5;
        }
        break;
      case 86:  // Thin-Walled Metal Tube Shell Mechanics (Brazier Kink, Donnell Twist, Alexander Crush, Tear)
        if (!tube9_sim) rebuildTube9();
        if (tube9_sim && tube9_pe.scene) {
          if (!paused) {
            if (tube9_sim->summary().sim_time_s > 2.6) tube9_sim->reset();
            (void)tube9_sim->step(dt);
            ms::syncMetalTubeShell3DPEScene(tube9_pe, *tube9_sim);
          }
          sc = tube9_pe.scene.get(); cam = tube9_pe.camera.get();
          tx = 0.25; ty = 0.85; tz = 0.0; dist = 2.65;
        }
        break;
      case 87:  // DriveSim Roadside Infrastructure Impact & Tube Destruction Range
        if (!road9_sim) rebuildRoad9();
        if (road9_sim && road9_pe.scene) {
          if (!paused) {
            if (road9_sim->summary().sim_time_s > 2.8) road9_sim->reset();
            (void)road9_sim->step(dt);
            ms::syncDriveSimRoadsideImpactPEScene(road9_pe, *road9_sim);
          }
          sc = road9_pe.scene.get(); cam = road9_pe.camera.get();
          tx = 0.45; ty = 1.45; tz = 0.0; dist = 5.8;
        }
        break;
      case 88:  // Full Procedural DriveSim Bus/Tram Transit Stop Destruction (1-to-1 stopmodels.cpp + Bent Roof Collapse 4.0!)
        if (!stop9_sim) rebuildStop9();
        if (stop9_sim && stop9_pe.scene) {
          if (!paused) {
            if (stop9_sim->summary().sim_time_s > 4.4) stop9_sim->reset();
            (void)stop9_sim->step(dt);
            ms::syncDriveSimTransitStopPEScene(stop9_pe, *stop9_sim);
          }
          sc = stop9_pe.scene.get(); cam = stop9_pe.camera.get();
          tx = 0.10; ty = 1.22; tz = 0.0; dist = 6.35;
        }
        break;
      case 89:  // Realistic Multi-Type Polygonal Glass Fracture & Interactive Click-to-Shatter
        if (!glass9_sim) rebuildGlass9();
        if (glass9_sim && glass9_pe.scene) {
          if (!paused) {
            if (glass9_sim->summary().sim_time_s > 3.2 && glass9_sim->summary().strike_count <= 1) glass9_sim->reset();
            (void)glass9_sim->step(dt);
            ms::syncGlassFracture3DPEScene(glass9_pe, *glass9_sim);
          }
          sc = glass9_pe.scene.get(); cam = glass9_pe.camera.get();
          tx = 0.0; ty = 0.86; tz = 0.0; dist = 1.88;
        }
        break;
      case 90:  // SOTA 9.0 500-Ton Industrial Hydraulic Press & Multi-Material Progressive Fracture Lab
        if (!press9_sim) rebuildPress9();
        if (press9_sim && press9_pe.scene) {
          if (!paused) {
            if (press9_sim->summary().sim_time_s > 7.5) press9_sim->reset();
            (void)press9_sim->step(dt);
            ms::syncHydraulicPressSota9PEScene(press9_pe, *press9_sim);
          }
          sc = press9_pe.scene.get(); cam = press9_pe.camera.get();
          tx = 0.0; ty = 0.22; tz = 0.0; dist = 0.94;
        }
        break;
      case 91:  // Museum-Scale Renault FT-17 (alexeyw/renault-ft-by-code No. 73523) 3D Armor & Ballistics 6.0
        if (!ft10_sim) rebuildFt10();
        if (ft10_sim && ft10_pe.scene) {
          if (!paused) {
            if (ft10_sim->summary().sim_time_s > 5.2) ft10_sim->reset();
            (void)ft10_sim->step(dt);
            ms::syncRenaultFtBallistics5PEScene(ft10_pe, *ft10_sim);
          }
          sc = ft10_pe.scene.get(); cam = ft10_pe.camera.get();
          tx = -0.15; ty = 1.25; tz = 0.0; dist = 5.65;
        }
        break;
      case 92:  // Brick-by-Brick, 9-Story Panel High-Rise & Long 4-Entrance GDR WBS 70 Plattenbau 5.0
        if (!rebar10_sim) rebuildRebar10();
        if (rebar10_sim && rebar10_pe.scene) {
          const auto pr = rebar10_sim->config().preset;
          const bool is_wbs70 = (pr == ms::CollapseStructurePreset::PlattenbauWbs70);
          const bool is_p9 = (pr == ms::CollapseStructurePreset::PanelHighrise9F);
          if (!paused) {
            // Keep manual user demolition intact without auto-resetting once user clicks/knocks out a block!
            const double reset_t = (is_wbs70 || is_p9) ? 12.0 : 8.5;
            if (rebar10_sim->summary().sim_time_s > reset_t && rebar10_auto && !rebar10_user_interacted) rebar10_sim->reset();
            (void)rebar10_sim->step(dt);
            ms::syncStructuralCollapseRebarPEScene(rebar10_pe, *rebar10_sim);
          }
          sc = rebar10_pe.scene.get(); cam = rebar10_pe.camera.get();
          if (is_wbs70) {
            // Heroic 1:1 metric 11-story WBS 70/11 framing (43.2 m wide x 35.8 m tall + rooftop Yagi masts!)
            tx = 0.0; ty = 17.2; tz = 0.0; dist = 63.0;
          } else if (is_p9) {
            tx = -0.25; ty = 4.15; tz = 0.0; dist = 14.2;
          } else {
            tx = 0.0; ty = 1.95; tz = 0.0; dist = 8.4;
          }
        }
        break;
      case 93:  // DriveSim High+ Trees (Poly Haven CC0 GLBs) vs Supersonic Blast Wave & Mach Stem!
        if (!tb11_sim) rebuildTreeBlast11();
        if (tb11_sim && tb11_pe.scene) {
          if (!paused) {
            if (tb11_sim->lastSummary().blast_age_s > 9.5 && !tb11_user_interacted) {
              tb11_sim->reset();
            }
            (void)tb11_sim->step(dt);
            ms::syncTreeBlastWave3DPEScene(tb11_pe, *tb11_sim);
          } else if (tb11_pe.built_glb_mask != ms::driveSimTreeGlbLoadedMask()) {
            ms::syncTreeBlastWave3DPEScene(tb11_pe, *tb11_sim);
          }
          sc = tb11_pe.scene.get(); cam = tb11_pe.camera.get();
          tx = -1.0; ty = 4.6; tz = 0.0; dist = 42.0;
        }
        break;
      case 94:  // Complex Industrial & Residential Quarter vs Large East-to-West Blast Wave!
        if (!ub12_sim) rebuildUrbanBlast12();
        if (ub12_sim && ub12_pe.scene) {
          if (!paused) {
            if (ub12_sim->lastSummary().blast_age_s > 9.5 && !ub12_user_interacted) {
              ub12_sim->detonateFromEast();
            }
            (void)ub12_sim->step(dt);
            ms::syncUrbanBlastWave3DPEScene(ub12_pe, *ub12_sim);
          } else if (ub12_pe.built_glb_mask != ms::driveSimTreeGlbLoadedMask()) {
            ms::syncUrbanBlastWave3DPEScene(ub12_pe, *ub12_sim);
          }
          sc = ub12_pe.scene.get(); cam = ub12_pe.camera.get();
          if (ub12_view == 1) {
            tx = 25.0; ty = 7.8; tz = -1.0; dist = 46.0;
          } else if (ub12_view == 2) {
            tx = -13.0; ty = 7.2; tz = -9.0; dist = 42.0;
          } else {
            tx = 4.0; ty = 6.2; tz = -2.0; dist = 80.0;
          }
        }
        break;
      case 95:  // Powerful Underground Explosion — 3D Geological Cutaway, Cratering & Subsidence!
        if (!ug13_sim) rebuildUndergroundBlast13();
        if (ug13_sim && ug13_pe.scene) {
          if (!paused) {
            if (ug13_sim->lastSummary().blast_age_s > 11.5 && !ug13_user_interacted) {
              ug13_sim->detonate();
            }
            (void)ug13_sim->step(dt);
            ms::syncUndergroundBlast3DPEScene(ug13_pe, *ug13_sim);
          } else if (ug13_pe.built_glb_mask != ms::driveSimTreeGlbLoadedMask()) {
            ms::syncUndergroundBlast3DPEScene(ug13_pe, *ug13_sim);
          }
          sc = ug13_pe.scene.get(); cam = ug13_pe.camera.get();
          if (ug13_view == 1) {
            tx = 0.0; ty = 4.0; tz = -4.0; dist = 122.0;
          } else if (ug13_view == 2) {
            tx = 0.0; ty = -26.0; tz = 0.0; dist = 94.0;
          } else if (ug13_view == 3) {
            tx = 2.0; ty = 2.5; tz = -10.0; dist = 68.0;
          } else {
            tx = 0.0; ty = -14.0; tz = -6.0; dist = 148.0;
          }
        }
        break;
      case 96:  // 1-Kilometer Earth Rift & Directional Mega-Blast 3D!
        if (!kr14_sim) rebuildKilometerRift14();
        if (kr14_sim && kr14_pe.scene) {
          if (!paused) {
            if (kr14_sim->lastSummary().blast_age_s > 12.5 && !kr14_user_interacted) {
              kr14_sim->detonate();
            }
            (void)kr14_sim->step(dt);
            ms::syncKilometerRift3DPEScene(kr14_pe, *kr14_sim);
          } else if (kr14_pe.built_glb_mask != ms::driveSimTreeGlbLoadedMask()) {
            ms::syncKilometerRift3DPEScene(kr14_pe, *kr14_sim);
          }
          sc = kr14_pe.scene.get(); cam = kr14_pe.camera.get();
          if (kr14_view == 1) {
            tx = 0.0; ty = -35.0; tz = 0.0; dist = 660.0;
          } else if (kr14_view == 2) {
            tx = 75.0; ty = -8.0; tz = 0.0; dist = 285.0;
          } else if (kr14_view == 3) {
            tx = 40.0; ty = -18.0; tz = 0.0; dist = 640.0;
          } else {
            tx = 15.0; ty = -15.0; tz = -10.0; dist = 610.0;
          }
        }
        break;
      case 97:  // Deep 3D Microsecond Armor Penetration & Multi-Layer Composite Cutaway Lab!
        if (!da15_sim) rebuildDeepArmor15();
        if (da15_sim && da15_pe.scene) {
          if (!paused) {
            if (da15_sim->summary().sim_time_us > 1150.0 && !da15_user_interacted) {
              da15_sim->armIntact();
              da15_sim->fire();
            }
            const double dt_us = std::clamp(dt * da15_sim->config().time_scale_us_per_s, 0.2, 40.0);
            (void)da15_sim->step(dt_us);
            ms::syncDeepArmorPenetration3DPEScene(da15_pe, *da15_sim);
          }
          sc = da15_pe.scene.get(); cam = da15_pe.camera.get();
          if (da15_view == 1) {
            tx = 0.20; ty = -0.02; tz = 0.0; dist = 1.26;
          } else if (da15_view == 2) {
            tx = 0.26; ty = -0.02; tz = -0.08; dist = 1.04;
          } else if (da15_view == 3) {
            tx = 0.14; ty = -0.02; tz = 0.0; dist = 1.42;
          } else {
            tx = 0.20; ty = -0.02; tz = -0.05; dist = 1.32;
          }
        }
        break;
      case 98:  // DriveSim 3.2.0 Core: ZOB Baunatal Umlaufsperre Railing Destruction + Real Vehicle GLBs!
        if (!zob16_sim) rebuildZobRailing16();
        if (zob16_sim && zob16_pe.scene) {
          if (!paused) {
            if (zob16_sim->summary().sim_time_s > 4.2 && !zob16_user_interacted) {
              zob16_sim->armIntact();
              zob16_sim->launch();
            }
            (void)zob16_sim->step(dt);
            ms::syncZobBaunatalRailing3DPEScene(zob16_pe, *zob16_sim);
          } else if (zob16_pe.built_veh_glb_mask != ms::driveSimVehicleGlbLoadedMask()) {
            ms::syncZobBaunatalRailing3DPEScene(zob16_pe, *zob16_sim);
          }
          sc = zob16_pe.scene.get(); cam = zob16_pe.camera.get();
          const bool pillar_scen = (zob16_sim->config().scenario == ms::ZobImpactScenario::BusCanopyPillarCrash);
          if (zob16_view == 1) {
            if (pillar_scen) {
              tx = 4.65; ty = 1.75; tz = -0.35; dist = 6.2;
            } else {
              tx = 0.35; ty = 0.68; tz = 0.20; dist = 3.75;
            }
          } else if (zob16_view == 2) {
            tx = pillar_scen ? 3.80 : 0.30; ty = 0.40; tz = 0.15; dist = pillar_scen ? 12.6 : 10.6;
          } else if (zob16_view == 3) {
            tx = pillar_scen ? 3.85 : 0.35; ty = 1.25; tz = 0.20; dist = pillar_scen ? 10.2 : 7.4;
          } else {
            tx = pillar_scen ? 4.45 : 0.45; ty = pillar_scen ? 1.65 : 0.78; tz = pillar_scen ? -0.30 : 0.25; dist = pillar_scen ? 10.8 : 7.8;
          }
        }
        break;
      case 99:  // Progressive Engine 0.3.0 Unified DestructibleWorld3D: Baunatal Proving Street!
        if (!dw17_sim) rebuildDestructibleWorld17();
        if (dw17_sim && dw17_pe.scene) {
          if (!paused) {
            if (dw17_sim->summary().sim_time_s > 5.8 && !dw17_user_interacted) {
              dw17_sim->armIntact();
              dw17_sim->launch();
            }
            (void)dw17_sim->step(dt);
            ms::syncDestructibleWorld3DPEScene(dw17_pe, *dw17_sim);
          } else if (dw17_pe.built_veh_glb_mask != ms::driveSimVehicleGlbLoadedMask()) {
            ms::syncDestructibleWorld3DPEScene(dw17_pe, *dw17_sim);
          }
          sc = dw17_pe.scene.get(); cam = dw17_pe.camera.get();
          const auto& s99 = dw17_sim->summary();
          const bool is_tree_s99 = (dw17_sim->config().scenario == pe::physics::ProvingStreetScenario::TreeImpactBranchDrop);
          if (dw17_view == 1) {
            if (is_tree_s99) {
              tx = s99.veh_x + 1.05; ty = 1.18; tz = s99.veh_z - 0.10; dist = 4.8;
            } else {
              tx = s99.veh_x + 1.8; ty = 1.15; tz = s99.veh_z * 0.65; dist = 6.2;
            }
          } else if (dw17_view == 2) {
            tx = 1.0; ty = 0.5; tz = 0.5; dist = 28.0;
          } else if (dw17_view == 3) {
            tx = s99.veh_x + 1.5; ty = 1.4; tz = s99.veh_z; dist = 8.4;
          } else if (is_tree_s99) {
            tx = s99.veh_x + 1.8; ty = 1.90; tz = s99.veh_z - 0.15; dist = 9.4;
          } else {
            tx = std::clamp(s99.veh_x + 3.2, -14.0, 14.0);
            ty = 1.25;
            tz = s99.veh_z * 0.45;
            dist = (dw17_veh_kind == 1) ? 13.5 : 10.8;
          }
        }
        break;
      case 100:  // Scene 100 (Tab #56): 3D Pressurized Rail Tanker Rupture, Fish-Mouth Petals, FSI Jet & BLEVE!
        if (!tb18_sim) rebuildTankBleve18();
        if (tb18_sim && tb18_pe.scene) {
          if (!paused) {
            if (tb18_sim->summary().sim_time_s > 5.2 && !tb18_user_interacted) {
              tb18_sim->armIntact();
              tb18_sim->triggerRupture();
            }
            (void)tb18_sim->step(dt);
            ms::syncTankBleve3DPEScene(tb18_pe, *tb18_sim);
          }
          sc = tb18_pe.scene.get(); cam = tb18_pe.camera.get();
          const auto& s100 = tb18_sim->summary();
          if (tb18_view == 1) {
            tx = s100.tank_x + tb18_sim->breachX(); ty = 2.65; tz = s100.tank_z + 0.35; dist = 6.6;
          } else if (tb18_view == 2) {
            tx = 5.5; ty = 4.5; tz = -0.5; dist = 29.0;
          } else if (tb18_view == 3) {
            tx = s100.tank_x + 1.4; ty = 2.2; tz = s100.tank_z + 0.6; dist = 12.2;
          } else {
            tx = 2.6; ty = 3.8; tz = -0.2; dist = 21.0;
          }
        }
        break;
      case 101:  // Scene 101 (Tab #57): 3D High-Speed Rail / Tram Consist Derailment, S54 Buckling & Arc Flash!
        if (!rd19_sim) rebuildRailDerail19();
        if (rd19_sim && rd19_pe.scene) {
          if (!paused) {
            if (rd19_sim->summary().sim_time_s > 4.8 && !rd19_user_interacted) {
              rd19_sim->reset();
              rd19_sim->launch();
            }
            (void)rd19_sim->step(dt);
            ms::syncRailDerailment3DPEScene(rd19_pe, *rd19_sim);
          }
          sc = rd19_pe.scene.get(); cam = rd19_pe.camera.get();
          const auto& cars101 = rd19_sim->cars();
          const double lead_x = cars101.empty() ? 4.0 : std::clamp(cars101[0].x, -6.0, 22.0);
          const double lead_z = cars101.empty() ? 0.0 : cars101[0].z;
          if (rd19_view == 1) {
            tx = lead_x + 3.2; ty = 2.05; tz = lead_z + 0.2; dist = 9.2;
          } else if (rd19_view == 2) {
            tx = lead_x - 6.0; ty = 2.2; tz = lead_z * 0.4; dist = 34.0;
          } else if (rd19_view == 3) {
            tx = rd19_sim->canopy().x; ty = 2.4; tz = rd19_sim->canopy().z - 1.2; dist = 15.5;
          } else {
            tx = lead_x - 3.2; ty = 2.3; tz = lead_z * 0.5; dist = 24.5;
          }
        }
        break;
      case 102:  // Scene 102 (Tab #58): 3D Ballistic Armor Regime Tester (Ricochet / Bulge-Spall / Direct Penetration)!
        if (!at20_sim) rebuildArmorTester20();
        if (at20_sim && at20_pe.scene) {
          if (!paused) {
            if (at20_sim->summary().sim_time_s > 3.2 && !at20_user_interacted) {
              at20_sim->reset();
              at20_sim->fire();
            }
            (void)at20_sim->step(dt);
            ms::syncArmorRegimeTester3DPEScene(at20_pe, *at20_sim);
          }
          sc = at20_pe.scene.get(); cam = at20_pe.camera.get();
          const auto bg = at20_sim->ballisticGeometry();
          const bool steep_plate = (at20_sim->config().obliquity_deg > 58.0);
          if (at20_view == 1) {
            tx = bg.x_exit_world + 0.04; ty = bg.y_exit_world; tz = 0.0; dist = steep_plate ? 2.15 : 1.48;
          } else if (at20_view == 2) {
            tx = 0.35; ty = 1.72; tz = 0.0; dist = 5.4;
          } else if (at20_view == 3) {
            const bool is_ric = (at20_sim->evaluation().regime == ms::ArmorImpactRegime::Ricochet);
            tx = is_ric ? (0.5 * (bg.x_entry_world + bg.x_ric_liftoff_world)) : bg.x_entry_world;
            ty = is_ric ? (0.5 * (bg.y_entry_world + bg.y_ric_liftoff_world)) : bg.y_entry_world;
            tz = 0.0;
            dist = is_ric ? 1.52 : 1.42;
          } else if (at20_view == 4) {
            tx = 0.5 * (bg.x_entry_world + bg.x_exit_world); ty = 1.65; tz = 0.0; dist = 1.40;
          } else {
            tx = 0.30; ty = 1.65; tz = 0.0; dist = 5.0;
          }
        }
        break;
      case 103:  // Scene 103 (Tab #59): 3D Shaped-Charge (HEAT) / EFP Liner Collapse, ERA Slicing & Composite Armor!
        if (!sc21_sim) rebuildShapedCharge21();
        if (sc21_sim && sc21_pe.scene) {
          if (!paused) {
            if (sc21_sim->summary().sim_time_us >= ms::ShapedChargeEra3DSolver::kMaxSimUs - 1.0 && !sc21_user_interacted) {
              sc21_sim->reset();
              sc21_sim->detonate();
            }
            (void)sc21_sim->step(dt);
            ms::syncShapedChargeEra3DPEScene(sc21_pe, *sc21_sim);
          }
          sc = sc21_pe.scene.get(); cam = sc21_pe.camera.get();
          const auto& s21 = sc21_sim->summary();
          if (sc21_view == 1) {
            tx = s21.warhead_base_x - 0.10; ty = 1.65; tz = 0.0; dist = 1.15;
          } else if (sc21_view == 2) {
            tx = 0.24; ty = 1.65; tz = 0.0; dist = 1.38;
          } else if (sc21_view == 3) {
            tx = 0.82; ty = 1.65; tz = 0.0; dist = 1.48;
          } else if (sc21_view == 4) {
            tx = 0.22; ty = 1.65; tz = 0.0; dist = 2.85;
          } else {
            tx = 0.20; ty = 1.65; tz = 0.0; dist = 2.55;
          }
        }
        break;
      case 104:  // Scene 104 (Tab #60): 3D Ballistic Rubber & Composite Spall Liner (40x40 Membrane + 80 Shards + 3 Crew!)
        if (!sl22_sim) rebuildSpallLiner22();
        if (sl22_sim && sl22_pe.scene) {
          if (!paused) {
            if (sl22_sim->summary().sim_time_s >= 3.2 && !sl22_user_interacted) {
              sl22_sim->reset();
              sl22_sim->fire();
            }
            (void)sl22_sim->step(dt);
            ms::syncSpallLinerRubber3DPEScene(sl22_pe, *sl22_sim);
          }
          sc = sl22_pe.scene.get(); cam = sl22_pe.camera.get();
          if (sl22_view == 1) {
            tx = 0.18; ty = 1.65; tz = 0.0; dist = 1.48;
          } else if (sl22_view == 2) {
            tx = 0.62; ty = 1.65; tz = 0.0; dist = 2.55;
          } else if (sl22_view == 3) {
            tx = 0.25; ty = 1.65; tz = 0.0; dist = 1.75;
          } else {
            tx = 0.65; ty = 1.65; tz = 0.0; dist = 2.65;
          }
        }
        break;
      case 105:  // Scene 105 (Tab #61): 3D Hydrodynamic Ram (HRAM), Cavitation Collapse & Self-Sealing Rubber Fuel Tank!
        if (!hr23_sim) rebuildHydroRam23();
        if (hr23_sim && hr23_pe.scene) {
          if (!paused) {
            if (hr23_sim->summary().sim_time_ms >= ms::HydrodynamicRam3DSolver::kMaxSimMs - 0.1 && !hr23_user_interacted) {
              hr23_sim->reset();
              hr23_sim->fire();
            }
            (void)hr23_sim->step(dt);
            ms::syncHydrodynamicRam3DPEScene(hr23_pe, *hr23_sim);
          }
          sc = hr23_pe.scene.get(); cam = hr23_pe.camera.get();
          if (hr23_view == 1) {
            tx = -0.05; ty = 1.60; tz = 0.0; dist = 1.65;
          } else if (hr23_view == 2) {
            tx = 0.62; ty = 1.60; tz = 0.0; dist = 1.52;
          } else if (hr23_view == 3) {
            tx = 0.10; ty = 1.60; tz = 0.0; dist = 2.60;
          } else {
            tx = 0.12; ty = 1.60; tz = 0.0; dist = 2.55;
          }
        }
        break;
      case 106:  // Scene 106 (Tab #62): 3D Thermodynamics, TPS Ablation / Aerogel / Steel Burn-Through & Thermal Shock!
        if (!th24_sim) rebuildThermal24();
        if (th24_sim && th24_pe.scene) {
          if (!paused) {
            if (th24_sim->summary().sim_time_s >= ms::ThermalAblationShock3DSolver::kMaxSimS - 0.2 && !th24_user_interacted) {
              th24_sim->reset();
              th24_sim->ignite();
            }
            (void)th24_sim->step(dt);
            ms::syncThermalAblationShock3DPEScene(th24_pe, *th24_sim);
          }
          sc = th24_pe.scene.get(); cam = th24_pe.camera.get();
          if (th24_view == 1) {
            tx = 0.0; ty = 1.38; tz = 0.0; dist = 1.25;
          } else if (th24_view == 2) {
            tx = 0.0; ty = 1.34; tz = 0.0; dist = 1.65;
          } else if (th24_view == 3) {
            tx = 0.0; ty = 1.32; tz = -0.05; dist = 1.68;
          } else {
            tx = 0.0; ty = 1.40; tz = -0.04; dist = 1.92;
          }
        }
        break;
      case 107:  // Scene 107 (Tab #63): 3D Granular Media (Drucker-Prager Dry Sand, Sandbags, Wet Clay & Gravel Berm)!
        if (!gr25_sim) rebuildGranular25();
        if (gr25_sim && gr25_pe.scene) {
          if (!paused) {
            if (gr25_sim->summary().sim_time_s >= 3.8 && !gr25_user_interacted) {
              gr25_sim->reset();
              gr25_sim->launch();
            }
            (void)gr25_sim->step(dt);
            ms::syncGranularSandbags3DPEScene(gr25_pe, *gr25_sim);
          }
          sc = gr25_pe.scene.get(); cam = gr25_pe.camera.get();
          if (gr25_view == 1) {
            tx = 0.0; ty = 0.95; tz = 0.0; dist = 2.65;
          } else if (gr25_view == 2) {
            tx = 0.10; ty = 1.25; tz = 0.0; dist = 3.25;
          } else if (gr25_view == 3) {
            tx = 0.0; ty = 0.92; tz = 0.0; dist = 4.10;
          } else {
            tx = 0.0; ty = 1.05; tz = 0.0; dist = 4.35;
          }
        }
        break;
      case 108:  // Scene 108 (Tab #64): 3D Mid-Air Bullet-on-Bullet Collision (1M FPS Macro, Splash Corona & Fusion Weld!)
        if (!bc26_sim) rebuildBulletCol26();
        if (bc26_sim && bc26_pe.scene) {
          if (!paused) {
            if (bc26_sim->summary().sim_time_us >= ms::BulletCollision3DSolver::kMaxSimUs - 1.0 && !bc26_user_interacted) {
              bc26_sim->reset();
              bc26_sim->fire();
            }
            (void)bc26_sim->step(dt);
            ms::syncBulletCollision3DPEScene(bc26_pe, *bc26_sim);
          }
          sc = bc26_pe.scene.get(); cam = bc26_pe.camera.get();
          if (bc26_view == 1) {
            tx = 0.0; ty = 1.60; tz = 0.0; dist = 1.25;
          } else if (bc26_view == 2) {
            tx = 0.0; ty = 1.60; tz = 0.0; dist = 2.25;
          } else if (bc26_view == 3) {
            tx = 0.0; ty = 1.60; tz = 0.0; dist = 1.95;
          } else {
            tx = 0.0; ty = 1.60; tz = 0.0; dist = 2.15;
          }
        }
        break;
      case 109:  // Scene 109 (Tab #65): 3D Acoustic Chladni Sand Plate & Cymatics (40,000 Physical Bouncing Sand Grains!)
        if (!ch27_sim) rebuildChladni27(true);
        if (ch27_sim && ch27_pe.scene) {
          if (!paused) {
            (void)ch27_sim->step(dt);
            ms::syncChladniCymatics3DPEScene(ch27_pe, *ch27_sim);
          }
          sc = ch27_pe.scene.get(); cam = ch27_pe.camera.get();
          if (ch27_view == 1) {
            tx = 0.0; ty = 1.05; tz = 0.0; dist = 1.98;
          } else if (ch27_view == 2) {
            tx = 0.0; ty = 1.07; tz = 0.0; dist = 1.20;
          } else if (ch27_view == 3) {
            tx = 0.0; ty = 0.96; tz = 0.0; dist = 1.92;
          } else {
            tx = -0.06; ty = 0.96; tz = -0.06; dist = 2.18;
          }
        }
        break;
      case 110:  // Scene 110 (Tab #66): IPC Interpenetration-Free Barrier Contact & Coulomb Stick-Slip Friction Engine!
        if (!ipc28_sim) rebuildIpc28();
        if (ipc28_sim && ipc28_pe.scene) {
          if (!paused) {
            (void)ipc28_sim->step(dt);
            ms::syncIpcContact3DPEScene(ipc28_pe, *ipc28_sim);
          }
          sc = ipc28_pe.scene.get(); cam = ipc28_pe.camera.get();
          if (ipc28_view == 1) {
            tx = 0.0; ty = 0.96; tz = 0.0; dist = 1.65;
          } else if (ipc28_view == 2) {
            tx = 0.0; ty = 0.72; tz = 0.0; dist = 3.25;
          } else if (ipc28_view == 3) {
            tx = 0.0; ty = 0.50; tz = 0.0; dist = 3.40;
          } else {
            tx = 0.0; ty = 0.72; tz = 0.0; dist = 3.35;
          }
        }
        break;
      case 111:  // Scene 111 (Tab #67): Surface Tension, Worthington Jet, Lotus/Glass, Oobleck & 4-Pass QuasiRay++ Caustics!
        if (!sf29_sim) rebuildSf29();
        if (sf29_sim && sf29_pe.scene) {
          if (!paused) {
            (void)sf29_sim->step(dt);
            ms::syncSurfaceFluid3DPEScene(sf29_pe, *sf29_sim);
          }
          sc = sf29_pe.scene.get(); cam = sf29_pe.camera.get();
          if (sf29_view == 1) {
            tx = 0.0; ty = 0.42; tz = 0.0; dist = 1.45;
          } else if (sf29_view == 2) {
            tx = 0.0; ty = 0.28; tz = 0.0; dist = 2.10;
          } else if (sf29_view == 3) {
            tx = 0.0; ty = 0.38; tz = 0.0; dist = 2.15;
          } else {
            tx = 0.0; ty = 0.36; tz = 0.0; dist = 2.25;
          }
        }
        break;
      case 112:  // Scene 112 (Tab #68): 3D PC Case Airflow & Thermal Cooling CFD Lab!
        if (!pc30_sim) rebuildPc30();
        if (pc30_sim && pc30_pe.scene) {
          if (!paused) {
            (void)pc30_sim->step(dt);
            ms::syncPcAirflow3DPEScene(pc30_pe, *pc30_sim);
          }
          sc = pc30_pe.scene.get(); cam = pc30_pe.camera.get();
          if (pc30_view == 1) {
            tx = 0.0; ty = 0.65; tz = 0.0; dist = 2.15;
          } else if (pc30_view == 2) {
            tx = 0.10; ty = 0.66; tz = 0.0; dist = 2.30;
          } else if (pc30_view == 3) {
            tx = 0.0; ty = 0.65; tz = 0.0; dist = 2.45;
          } else {
            tx = 0.0; ty = 0.65; tz = 0.0; dist = 2.28;
          }
        }
        break;
      case 113:  // Scene 113 (Tab #69): 3D Salt Crystal Growth, Supersaturation Nucleation & Dendritic Brine Lab!
        if (!salt31_sim) rebuildSalt31();
        if (salt31_sim && salt31_pe.scene) {
          if (!paused) {
            (void)salt31_sim->step(dt);
            ms::syncSaltCrystal3DPEScene(salt31_pe, *salt31_sim);
          }
          sc = salt31_pe.scene.get(); cam = salt31_pe.camera.get();
          if (salt31_view == 1) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 1.05;
          } else if (salt31_view == 2) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 1.68;
          } else if (salt31_view == 3) {
            tx = 0.0; ty = 0.46; tz = 0.0; dist = 1.72;
          } else {
            tx = 0.0; ty = 0.46; tz = 0.0; dist = 1.78;
          }
        }
        break;
      case 114:  // Scene 114 (Tab #70): 2-Way Coupled Fire, Pyrolysis & Eurocode 3 Structural Collapse Lab!
        if (!fire32_sim) rebuildFire32();
        if (fire32_sim && fire32_pe.scene) {
          if (!paused) {
            (void)fire32_sim->step(dt);
            ms::syncFireCollapse3DPEScene(fire32_pe, *fire32_sim);
          }
          sc = fire32_pe.scene.get(); cam = fire32_pe.camera.get();
          if (fire32_view == 1) {
            tx = -2.2; ty = 2.6; tz = 0.0; dist = 8.4;
          } else if (fire32_view == 2) {
            tx = -0.3; ty = 2.3; tz = 0.0; dist = 13.8;
          } else if (fire32_view == 3) {
            tx = -0.4; ty = 2.2; tz = 0.0; dist = 15.2;
          } else {
            tx = -0.5; ty = 2.3; tz = 0.0; dist = 13.2;
          }
        }
        break;
      case 115:  // Scene 115 (Tab #71): 3D Ferrofluid Rosensweig MHD Spikes & Lenz Eddy-Current Braking Lab!
        if (!ferro33_sim) rebuildFerro33();
        if (ferro33_sim && ferro33_pe.scene) {
          if (!paused) {
            (void)ferro33_sim->step(dt);
            ms::syncFerroLenz3DPEScene(ferro33_pe, *ferro33_sim);
          }
          sc = ferro33_pe.scene.get(); cam = ferro33_pe.camera.get();
          if (ferro33_view == 1) {
            tx = -0.34; ty = 0.14; tz = 0.0; dist = 1.12;
          } else if (ferro33_view == 2) {
            tx = 0.62; ty = 0.48; tz = 0.0; dist = 1.42;
          } else if (ferro33_view == 3) {
            tx = -0.34; ty = 0.12; tz = 0.0; dist = 1.25;
          } else {
            tx = 0.12; ty = 0.36; tz = 0.0; dist = 1.98;
          }
        }
        break;
      case 116:  // Scene 116 (Tab #72): Long-Term 3D Wood Combustion Multiphysics Hearth Lab!
        if (!wood34_sim) rebuildWood34();
        if (wood34_sim && wood34_pe.scene) {
          if (!paused) {
            (void)wood34_sim->step(dt);
            ms::syncWoodBurning3DPEScene(wood34_pe, *wood34_sim);
          }
          sc = wood34_pe.scene.get(); cam = wood34_pe.camera.get();
          if (wood34_view == 1) {
            tx = 0.0; ty = 0.25; tz = 0.0; dist = 1.15;
          } else if (wood34_view == 2) {
            tx = 0.48; ty = 0.25; tz = 0.0; dist = 0.88;
          } else if (wood34_view == 3) {
            tx = 0.0; ty = 0.22; tz = 0.0; dist = 1.92;
          } else {
            tx = 0.0; ty = 0.28; tz = 0.0; dist = 1.72;
          }
        }
        break;
      case 117:  // Scene 117 (Tab #73): 3D Navier-Stokes Air-Mass & Volumetric Smoke CFD Studio!
        if (!air35_sim) rebuildAir35();
        if (air35_sim && air35_pe.scene) {
          if (!paused) {
            (void)air35_sim->step(dt);
            ms::syncAirFluid3DPEScene(air35_pe, *air35_sim);
          }
          sc = air35_pe.scene.get(); cam = air35_pe.camera.get();
          if (air35_view == 1) {
            tx = 0.0; ty = 1.38; tz = 0.0; dist = 4.25;
          } else if (air35_view == 2) {
            tx = 0.0; ty = 1.42; tz = 0.0; dist = 2.85;
          } else if (air35_view == 3) {
            tx = 0.0; ty = 1.15; tz = 0.0; dist = 4.55;
          } else {
            tx = 0.0; ty = 1.35; tz = 0.0; dist = 4.45;
          }
        }
        break;
      case 118:  // Scene 118 (Tab #74): 3D Thermo-Viscoplastic Volcanic Lava Flow & Ocean Quench Lab!
        if (!lava36_sim) rebuildLava36();
        if (lava36_sim && lava36_pe.scene) {
          if (!paused) {
            (void)lava36_sim->step(dt);
            ms::syncVolcanicLava3DPEScene(lava36_pe, *lava36_sim);
          }
          sc = lava36_pe.scene.get(); cam = lava36_pe.camera.get();
          if (lava36_view == 1) {
            tx = -0.35; ty = 0.72; tz = 0.0; dist = 2.75;
          } else if (lava36_view == 2) {
            tx = 0.68; ty = 0.52; tz = 0.0; dist = 2.95;
          } else if (lava36_view == 3) {
            tx = -0.05; ty = 0.55; tz = 0.0; dist = 5.45;
          } else {
            tx = -0.10; ty = 0.65; tz = 0.0; dist = 5.15;
          }
        }
        break;
      case 119:  // Scene 119 (Tab #75): 3D Liquid Metals & Hand-Melting Alloys Lab!
        if (!lm37_sim) rebuildLm37();
        if (lm37_sim && lm37_pe.scene) {
          if (!paused) {
            (void)lm37_sim->step(dt);
            ms::syncLiquidMetals3DPEScene(lm37_pe, *lm37_sim);
          }
          sc = lm37_pe.scene.get(); cam = lm37_pe.camera.get();
          if (lm37_view == 1) {
            tx = 0.0; ty = 0.06; tz = 0.0; dist = 0.88;
          } else if (lm37_view == 2) {
            tx = (lm37_scen == "oxide_film_trail") ? 0.02 : 0.0;
            ty = 0.04;
            tz = (lm37_scen == "oxide_film_trail") ? 0.02 : 0.0;
            dist = (lm37_scen == "oxide_film_trail") ? 0.64 : 1.05;
          } else if (lm37_view == 3) {
            tx = 0.0; ty = 0.09; tz = 0.0; dist = 0.62;
          } else {
            tx = (lm37_scen == "oxide_film_trail") ? 0.02 : 0.0;
            ty = (lm37_scen == "oxide_film_trail") ? 0.045 : 0.07;
            tz = (lm37_scen == "oxide_film_trail") ? 0.015 : 0.0;
            dist = (lm37_scen == "four_metal_melt_race") ? 1.12 : ((lm37_scen == "oxide_film_trail") ? 0.56 : 1.02);
          }
        }
        break;
      case 120:  // Scene 120 (Tab #76): SOTA 3D Solar Photosphere, Sunspots & Coronal MHD!
        if (!sun38_sim) rebuildSun38();
        if (sun38_sim && sun38_pe.scene) {
          if (!paused) {
            (void)sun38_sim->step(dt);
            ms::syncSolarSurface3DPEScene(sun38_pe, *sun38_sim);
          }
          sc = sun38_pe.scene.get(); cam = sun38_pe.camera.get();
          if (sun38_view == 1 || (sun38_view == 0 && sun38_scen == "dkist_granulation_macro")) {
            tx = 0.0; ty = 0.02; tz = 0.0; dist = 1.24;
          } else if (sun38_view == 2 || (sun38_view == 0 && sun38_scen == "limb_prominence_cme")) {
            tx = 0.0; ty = 0.56; tz = 0.0; dist = 3.05;
          } else if (sun38_view == 3) {
            tx = -0.34; ty = 0.08; tz = -0.04; dist = 1.46;
          } else {
            tx = 0.0; ty = 0.24; tz = 0.0; dist = 2.38;
          }
        }
        break;
      case 121:  // Scene 121 (Tab #77): 3D M249 SAW 700+ Round Rapid-Fire & Suppressor Meltdown!
        if (!m249_sim) rebuildM249();
        if (m249_sim && m249_pe.scene) {
          if (!paused) {
            (void)m249_sim->step(dt);
            ms::syncM249Meltdown3DPEScene(m249_pe, *m249_sim);
          }
          sc = m249_pe.scene.get(); cam = m249_pe.camera.get();
          if (m249_view == 1) {
            tx = 0.50; ty = 0.27; tz = 0.0; dist = 0.52;
          } else if (m249_view == 2) {
            tx = 0.24; ty = 0.25; tz = 0.0; dist = 1.12;
          } else if (m249_view == 3) {
            tx = 0.44; ty = 0.25; tz = 0.0; dist = 0.58;
          } else {
            tx = 0.16; ty = 0.24; tz = 0.0; dist = 1.14;
          }
        }
        break;
      case 122:  // Scene 122 (Tab #78): 3D Smartphone Multi-Element Aspheric & Tetraprism Optics Lab!
        if (!opt_sim) rebuildOptics40();
        if (opt_sim && opt_pe.scene) {
          if (!paused) {
            opt_sim->step(dt);
            ms::syncSmartphoneOptics3DPEScene(opt_pe, *opt_sim);
          }
          sc = opt_pe.scene.get(); cam = opt_pe.camera.get();
          const bool long_fold = (opt_scen == "tetraprism_5x_tele" || opt_scen == "periscope_90_tele");
          if (opt_view == 1) {
            tx = 0.0; ty = 0.46; tz = 0.0; dist = long_fold ? 2.15 : 1.56;
          } else if (opt_view == 2) {
            const double sx = (opt_sim->summary().sensor_z_mm - opt_pe.z_center_mm) * opt_pe.scale;
            tx = sx - 0.12; ty = 0.46; tz = 0.0; dist = 0.72;
          } else if (opt_view == 3) {
            tx = -0.30; ty = 0.46; tz = 0.0; dist = 1.05;
          } else {
            tx = 0.02; ty = 0.46; tz = 0.0; dist = long_fold ? 2.22 : 1.62;
          }
        }
        break;
      case 123:  // Scene 123 (Tab #79): 3D Supersonic Wind-Tunnel & Schlieren Shockwave Optics Lab!
        if (!sch_sim) rebuildSchlieren41();
        if (sch_sim && sch_pe.scene) {
          if (!paused) {
            sch_sim->step(dt);
            ms::syncSupersonicSchlieren3DPEScene(sch_pe, *sch_sim);
          }
          sc = sch_pe.scene.get(); cam = sch_pe.camera.get();
          if (sch_view == 1) {
            tx = 0.02; ty = 0.50; tz = 0.0; dist = 1.72;
          } else if (sch_view == 2) {
            tx = -0.26; ty = 0.50; tz = 0.02; dist = 0.92;
          } else if (sch_view == 3) {
            tx = 0.22; ty = 0.50; tz = 0.02; dist = 1.44;
          } else {
            tx = 0.0; ty = 0.50; tz = 0.0; dist = 1.58;
          }
        }
        break;
      case 124:  // Scene 124 (Tab #80): 3D High-Voltage Lichtenberg Dielectric Breakdown & Thermal Plasma Lab!
        if (!diel_sim) rebuildDielectric42();
        if (diel_sim && diel_pe.scene) {
          if (!paused) {
            diel_sim->step(dt);
            ms::syncDielectricBreakdown3DPEScene(diel_pe, *diel_sim);
          }
          sc = diel_pe.scene.get(); cam = diel_pe.camera.get();
          if (diel_view == 1) {
            tx = 0.0; ty = 0.38; tz = 0.0; dist = 0.78;
          } else if (diel_view == 2) {
            tx = 0.0; ty = 0.20; tz = 0.0; dist = 1.25;
          } else if (diel_view == 3) {
            tx = 0.0; ty = 0.38; tz = 0.0; dist = 1.32;
          } else {
            tx = 0.02; ty = 0.38; tz = 0.0; dist = (diel_scen == "tesla_coil_toroid") ? 1.42 : 1.22;
          }
        }
        break;
      case 125:  // Scene 125 (Tab #81): 3D Soap-Film Thin-Film Spectral Interference & Bursting Lab!
        if (!soap_sim) rebuildSoapFilm43();
        if (soap_sim && soap_pe.scene) {
          if (!paused) {
            soap_sim->step(dt);
            ms::syncSoapFilmOptics3DPEScene(soap_pe, *soap_sim);
          }
          sc = soap_pe.scene.get(); cam = soap_pe.camera.get();
          if (soap_view == 1) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 0.78;
          } else if (soap_view == 2) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 1.15;
          } else if (soap_view == 3) {
            tx = 0.0; ty = 0.48; tz = 0.0; dist = 0.92;
          } else {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = (soap_scen == "double_bubble_plateau") ? 1.22 : 1.12;
          }
        }
        break;
      case 126:  // Scene 126 (Tab #82): 3D Relativistic Kerr/Schwarzschild Black Hole Geodesic Raytracer!
        if (!bh_sim) rebuildBlackHole44();
        if (bh_sim && bh_pe.scene) {
          if (!paused) {
            bh_sim->step(dt);
            ms::syncBlackHoleGR3DPEScene(bh_pe, *bh_sim);
          }
          sc = bh_pe.scene.get(); cam = bh_pe.camera.get();
          if (bh_view == 1) {
            tx = 0.0; ty = 0.0; tz = 0.0; dist = 2.42;
          } else if (bh_view == 2) {
            tx = 0.0; ty = 0.0; tz = 0.0; dist = 2.18;
          } else if (bh_view == 3) {
            tx = 0.0; ty = 0.0; tz = 0.0; dist = 1.52;
          } else {
            tx = 0.0; ty = 0.0; tz = 0.0; dist = (bh_scen == "quasar_relativistic_jet") ? 2.68 : 2.32;
          }
        }
        break;
      case 127:  // Scene 127 (Tab #83): 3D Quantum Wavepacket TDSE, Double-Slit Decoherence, Tunneling & 3D Orbitals!
        if (!qm_sim) rebuildQuantum45();
        if (qm_sim && qm_pe.scene) {
          if (!paused) {
            qm_sim->step(dt);
            ms::syncQuantumWavepacket3DPEScene(qm_pe, *qm_sim);
          }
          sc = qm_pe.scene.get(); cam = qm_pe.camera.get();
          const bool is_orb = (qm_sim->config().scenario == ms::QuantumScenario::HydrogenOrbitals3D);
          if (is_orb || qm_view == 3) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 1.44;
          } else if (qm_view == 1) {
            tx = 0.0; ty = 0.08; tz = 0.0; dist = 1.85;
          } else if (qm_view == 2) {
            tx = 0.30; ty = 0.16; tz = 0.0; dist = 1.18;
          } else {
            tx = 0.0; ty = 0.12; tz = 0.0; dist = 1.66;
          }
        }
        break;
      case 128:  // Scene 128 (Tab #84): 3D Keller-Miksis Sonoluminescence & Plesset-Chapman Propeller Micro-Jet Lab!
        if (!sono_sim) rebuildSono46();
        if (sono_sim && sono_pe.scene) {
          if (!paused) {
            sono_sim->step(dt);
            ms::syncSonoluminescence3DPEScene(sono_pe, *sono_sim);
          }
          sc = sono_pe.scene.get(); cam = sono_pe.camera.get();
          const bool is_prop = (sono_sim->config().scenario == ms::CavitationScenario::PropellerMicroJet);
          if (is_prop || sono_view == 2) {
            tx = 0.0; ty = 0.34; tz = 0.0; dist = 1.15;
          } else if (sono_view == 1) {
            tx = 0.0; ty = 0.56; tz = 0.0; dist = 0.84;
          } else if (sono_view == 3) {
            tx = 0.0; ty = 0.52; tz = 0.0; dist = 1.78;
          } else {
            tx = 0.0; ty = 0.54; tz = 0.0; dist = 1.56;
          }
        }
        break;
      case 129:  // Scene 129 (Tab #85): 3D Type-II YBCO Superconductor Meissner Quantum Levitation & Mobius Track!
        if (!sc_sim) rebuildSupercond47();
        if (sc_sim && sc_pe.scene) {
          if (!paused) {
            sc_sim->step(dt);
            ms::syncSuperconductor3DPEScene(sc_pe, *sc_sim);
          }
          sc = sc_pe.scene.get(); cam = sc_pe.camera.get();
          const auto scen = sc_sim->config().scenario;
          if (sc_view == 1) {
            const auto& pp = sc_sim->summary().puck_pos;
            tx = pp[0]; ty = pp[1]; tz = pp[2]; dist = 1.08;
          } else if (scen == ms::SuperconductorScenario::InvertedSuspension || sc_view == 2) {
            tx = 0.0; ty = 0.54; tz = 0.0; dist = 1.12;
          } else if (scen == ms::SuperconductorScenario::ThermalQuenchLab) {
            tx = 0.0; ty = 0.24; tz = 0.0; dist = 1.05;
          } else if (sc_view == 3) {
            tx = 0.0; ty = 0.40; tz = 0.0; dist = 1.98;
          } else {
            tx = 0.0; ty = 0.42; tz = 0.0; dist = 1.66;
          }
        }
        break;
      case 130:  // Scene 130 (Tab #86): 3D Atmospheric Spectral Optics (Double Rainbow, 22 deg Halo) & Volumetric Aurora!
        if (!atmo_sim) rebuildAtmo48();
        if (atmo_sim && atmo_pe.scene) {
          if (!paused) {
            atmo_sim->step(dt);
            ms::syncAtmoOptics3DPEScene(atmo_pe, *atmo_sim);
          }
          sc = atmo_pe.scene.get(); cam = atmo_pe.camera.get();
          const auto scen = atmo_sim->config().scenario;
          if (scen == ms::AtmoOpticsScenario::AuroraCoronaZenith || atmo_view == 1) {
            tx = 0.0; ty = 7.5; tz = -2.0; dist = 8.5;
          } else if (scen == ms::AtmoOpticsScenario::DoubleRainbowAlpine ||
                     scen == ms::AtmoOpticsScenario::SundogIceHalo || atmo_view == 2) {
            tx = 0.0; ty = 4.2; tz = -6.0; dist = 12.2;
          } else if (atmo_view == 3) {
            tx = 0.0; ty = 1.7; tz = -6.0; dist = 12.0;
          } else {
            tx = 0.0; ty = 3.2; tz = -6.0; dist = 12.0;
          }
        }
        break;
      case 131:  // Scene 131 (Tab #87): 3D ITER/SPARC Tokamak Magnetic Confinement Fusion Plasma Reactor!
        if (!tok_sim) rebuildTokamak49();
        if (tok_sim && tok_pe.scene) {
          if (!paused) {
            tok_sim->step(dt);
            ms::syncTokamakFusion3DPEScene(tok_pe, *tok_sim);
          }
          sc = tok_pe.scene.get(); cam = tok_pe.camera.get();
          if (tok_view == 1) {
            tx = 0.08; ty = 0.48; tz = 0.0; dist = 1.18;
          } else if (tok_view == 2) {
            tx = 0.0; ty = 0.46; tz = 0.0; dist = 2.38;
          } else if (tok_view == 3) {
            tx = 0.0; ty = 0.18; tz = 0.0; dist = 1.38;
          } else {
            tx = 0.0; ty = 0.46; tz = 0.0; dist = 2.15;
          }
        }
        break;
      case 132:  // Scene 132 (Tab #88): 3D Crystal Optical Birefringence, Photoelastic Polariscope & Diamond Fire!
        if (!cry_sim) rebuildCrystal50();
        if (cry_sim && cry_pe.scene) {
          if (!paused) {
            cry_sim->step(dt);
            ms::syncCrystalBirefringence3DPEScene(cry_pe, *cry_sim);
          }
          sc = cry_pe.scene.get(); cam = cry_pe.camera.get();
          const auto scen = cry_sim->config().scenario;
          if (scen == ms::CrystalOpticsScenario::CalciteDoubleRefract || cry_view == 2) {
            tx = 0.04; ty = 0.14; tz = 0.0; dist = 1.34;
          } else if (scen == ms::CrystalOpticsScenario::DiamondSpectralFire || cry_view == 3) {
            tx = 0.0; ty = 0.44; tz = 0.0; dist = 1.28;
          } else if (scen == ms::CrystalOpticsScenario::PhotoelasticNotchedBar) {
            tx = 0.0; ty = 0.45; tz = 0.0; dist = 1.66;
          } else {
            tx = 0.0; ty = 0.56; tz = 0.0; dist = 1.52;
          }
        }
        break;
      case 133:  // Scene 133 (Tab #89): 3D Navier-Stokes LIF Fluid Instabilities & Vortex Dynamics Optical Flume!
        if (!lif_sim) rebuildFluidLif51();
        if (lif_sim && lif_pe.scene) {
          if (!paused) {
            lif_sim->step(dt);
            ms::syncFluidInstabilitiesLif3DPEScene(lif_pe, *lif_sim);
          }
          sc = lif_pe.scene.get(); cam = lif_pe.camera.get();
          tx = 0.0; ty = 0.72; tz = 0.0;
          dist = (lif_view == 2) ? 1.72 : 2.02;
        }
        break;
      case 134:  // Scene 134 (Tab #90): 3D LIGO Gravitational Waves, Quadrupole Spacetime Strain & GW150914 Chirp!
        if (!gw_sim) rebuildGravWaves52();
        if (gw_sim && gw_pe.scene) {
          if (!paused) {
            gw_sim->step(dt);
            ms::syncGravitationalWaves3DPEScene(gw_pe, *gw_sim);
          }
          sc = gw_pe.scene.get(); cam = gw_pe.camera.get();
          tx = 0.0; ty = -0.10; tz = 0.0;
          dist = (gw_view == 1) ? 4.85 : ((gw_view == 2) ? 3.85 : 4.55);
        }
        break;
      case 135:  // Scene 135 (Tab #91): 3D Ultrasonic Phased-Array Acoustic Levitation & Gor'kov Holography!
        if (!ac_sim) rebuildAcoustic53();
        if (ac_sim && ac_pe.scene) {
          if (!paused) {
            ac_sim->step(dt);
            ms::syncAcousticLevitation3DPEScene(ac_pe, *ac_sim);
          }
          sc = ac_pe.scene.get(); cam = ac_pe.camera.get();
          tx = 0.0; ty = 0.036; tz = 0.0;
          dist = (ac_view == 1) ? 0.175 : ((ac_view == 2) ? 0.205 : 0.195);
        }
        break;
      case 136:  // Scene 136 (Tab #92): 3D Belousov-Zhabotinsky Chemical Spirals & Gray-Scott Turing Morphogenesis!
        if (!rd_sim) rebuildReactionDiff54();
        if (rd_sim && rd_pe.scene) {
          if (!paused) {
            rd_sim->step(dt);
            ms::syncReactionDiffusion3DPEScene(rd_pe, *rd_sim);
          }
          sc = rd_pe.scene.get(); cam = rd_pe.camera.get();
          tx = 0.0; ty = 0.05; tz = 0.0;
          dist = (rd_view == 1) ? 3.05 : ((rd_view == 2) ? 2.20 : 2.95);
        }
        break;
      case 137:  // Scene 137 (Tab #93): 3D CERN LHC CMS Detector, 3.8 T Solenoid & Higgs Boson (H -> 4l) Event!
        if (!lhc_sim) rebuildLhcHiggs55();
        if (lhc_sim && lhc_pe.scene) {
          if (!paused) {
            lhc_sim->step(dt);
            ms::syncLhcHiggsCalorimeter3DPEScene(lhc_pe, *lhc_sim);
          }
          sc = lhc_pe.scene.get(); cam = lhc_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0;
          dist = (lhc_view == 1) ? 6.45 : ((lhc_view == 2) ? 6.25 : 6.65);
        }
        break;
      case 138:  // Scene 138 (Tab #94): 3D Miura-Ori Space Solar Array, Kresling Bistable & Auxetic Metamaterial!
        if (!ori_sim) rebuildOrigami56();
        if (ori_sim && ori_pe.scene) {
          if (!paused) {
            ori_sim->step(dt);
            ms::syncOrigamiAuxetic3DPEScene(ori_pe, *ori_sim);
          }
          sc = ori_pe.scene.get(); cam = ori_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0;
          const bool is_compare = (ori_sim->config().scenario == ms::OrigamiMetamaterialScenario::HoneycombCompare);
          dist = (ori_view == 1) ? (is_compare ? 5.25 : 4.55) : ((ori_view == 2) ? 4.75 : 4.85);
        }
        break;
      case 139:  // Scene 139 (Tab #95): 3D Earthquake Seismic Waves & Taipei-101 660-Ton TMD Skyscraper Lab!
        if (!seis_sim) rebuildSeismic57();
        if (seis_sim && seis_pe.scene) {
          if (!paused) {
            seis_sim->step(dt);
            ms::syncSeismicTmd3DPEScene(seis_pe, *seis_sim);
          }
          sc = seis_pe.scene.get(); cam = seis_pe.camera.get();
          if (seis_view == 2) {
            tx = 1.62; ty = 3.15; tz = 0.0; dist = 2.55;
          } else {
            tx = 0.0; ty = 1.80; tz = 0.0;
            dist = (seis_view == 1) ? 6.85 : 6.95;
          }
        }
        break;
      case 140:  // Scene 140 (Tab #96): 3D Chaotic Double-Pendulum Ensemble & Lyapunov Butterfly Lab!
        if (!dp_sim) rebuildDoublePendulum58();
        if (dp_sim && dp_pe.scene) {
          if (!paused) {
            dp_sim->step(dt);
            ms::syncDoublePendulumChaos3DPEScene(dp_pe, *dp_sim);
          }
          sc = dp_pe.scene.get(); cam = dp_pe.camera.get();
          tx = 0.0; ty = 1.15; tz = 0.0;
          dist = (dp_view == 1) ? 5.45 : ((dp_view == 2) ? 5.35 : 5.45);
        }
        break;
      case 141:  // Scene 141 (Tab #97): 3D Transformation-Optics Invisibility Cloak & Veselago Superlens FDTD!
        if (!meta_sim) rebuildMetamaterialCloak59();
        if (meta_sim && meta_pe.scene) {
          if (!paused) {
            meta_sim->step(dt);
            ms::syncMetamaterialCloak3DPEScene(meta_pe, *meta_sim);
          }
          sc = meta_pe.scene.get(); cam = meta_pe.camera.get();
          tx = 0.0; ty = 0.08; tz = 0.0;
          dist = (meta_view == 1) ? 5.15 : ((meta_view == 2) ? 4.45 : 5.15);
        }
        break;
      case 142:  // Scene 142 (Tab #98): 3D Hypersonic Space-Capsule Reentry Plasma & Radio Blackout!
        if (!reen_sim) rebuildReentry60();
        if (reen_sim && reen_pe.scene) {
          if (!paused) {
            reen_sim->step(dt);
            ms::syncAtmosphericReentry3DPEScene(reen_pe, *reen_sim);
          }
          sc = reen_pe.scene.get(); cam = reen_pe.camera.get();
          tx = 0.35; ty = 0.0; tz = 0.0;
          dist = (reen_view == 1) ? 4.95 : ((reen_view == 2) ? 4.85 : 4.85);
        }
        break;
      case 143:  // Scene 143 (Tab #99): 3D Symplectic N-Body Colliding Spiral Galaxies & Dark-Matter!
        if (!gal_sim) rebuildGalaxy61();
        if (gal_sim && gal_pe.scene) {
          if (!paused) {
            gal_sim->step(dt);
            ms::syncGalaxyMerger3DPEScene(gal_pe, *gal_sim);
          }
          sc = gal_pe.scene.get(); cam = gal_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0;
          dist = (gal_view == 1) ? 7.95 : ((gal_view == 2) ? 7.55 : 7.55);
        }
        break;
      case 144:  // Scene 144 (Tab #100 - 100th LAB!): 3D Multi-Qubit Bloch Sphere Quantum Computing Lab!
        if (!qc_sim) rebuildQuantumComputer62();
        if (qc_sim && qc_pe.scene) {
          if (!paused) {
            qc_sim->step(dt);
            ms::syncQuantumComputingBloch3DPEScene(qc_pe, *qc_sim);
          }
          sc = qc_pe.scene.get(); cam = qc_pe.camera.get();
          tx = 0.0; ty = 0.10; tz = 0.0;
          dist = (qc_view == 1) ? 6.25 : ((qc_view == 2) ? 6.00 : 5.95);
        }
        break;
      case 145:  // Scene 145 (Tab #101): Smartphone Lens Shape Atlas & Stray-Light Ghost Lab!
        if (!lens_sim) rebuildLensAtlas();
        if (lens_sim && lens_pe.scene) {
          if (!paused) {
            lens_sim->step(dt);
            ms::syncLensShapeAtlas3DPEScene(lens_pe, *lens_sim);
          }
          sc = lens_pe.scene.get(); cam = lens_pe.camera.get();
          const bool div_lens = (lens_sim->summary().focal_length_mm < 0.0);
          if (lens_view == 2) {
            tx = div_lens ? -0.68 : 0.48; ty = 0.66; tz = 0.0; dist = div_lens ? 1.65 : 1.32;
          } else if (lens_view == 1) {
            tx = div_lens ? -0.22 : 0.02; ty = 0.66; tz = 0.0; dist = 2.48;
          } else {
            tx = div_lens ? -0.20 : 0.02; ty = 0.64; tz = 0.0; dist = 2.58;
          }
        }
        break;
      case 146:  // Scene 146 (Tab #102): Unscripted Millimeter-Scale WTC 1/2 & Boeing 767-200ER Megasimulation!
        if (!wtc_sim) rebuildWtcMegasim64(true);
        if (wtc_sim && wtc_pe.scene) {
          if (!paused) {
            wtc_sim->step(dt);
            ms::syncWtcMegasim3DPEScene(wtc_pe, *wtc_sim);
          }
          sc = wtc_pe.scene.get(); cam = wtc_pe.camera.get();
          const double y_imp = wtc_sim->blueprint().floor_y_m[wtc_sim->config().impact_floor_1idx - 1] / 20.0;
          const bool north_hit = (wtc_sim->config().tower_id == ms::WtcTowerId::Wtc1North);
          if (wtc_view == 1) {
            tx = 0.0; ty = y_imp; tz = 0.0; dist = 9.0;
          } else if (wtc_view == 2) {
            tx = 0.0; ty = y_imp; tz = 0.0; dist = 6.4;
          } else if (wtc_view == 3) {
            tx = north_hit ? 1.4 : -1.4; ty = 11.4; tz = north_hit ? 0.8 : -0.8; dist = 19.5;
          } else {
            tx = north_hit ? 1.8 : -1.8; ty = 11.6; tz = north_hit ? 0.9 : -0.9; dist = 28.5;
          }
        }
        break;
      case 147:  // Scene 147 (Tab #103): Real-Time 3D Photorealistic Burning Paper Lab (nk412/burn, MIT)!
        if (!paper_sim) rebuildPaperBurn64(false);
        if (paper_sim && paper_pe.scene) {
          if (!paused) {
            (void)paper_sim->step(dt);
            ms::syncPaperBurn3DPEScene(paper_pe, *paper_sim);
          }
          sc = paper_pe.scene.get(); cam = paper_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0;
          dist = (paper_view == 1) ? 6.2 : ((paper_view == 2) ? 8.8 : ((paper_view == 3) ? 7.8 : 12.4));
        }
        break;
      default:
        if (!qc_sim) rebuildQuantumComputer62();
        if (qc_sim && qc_pe.scene) {
          if (!paused) {
            qc_sim->step(dt);
            ms::syncQuantumComputingBloch3DPEScene(qc_pe, *qc_sim);
          }
          sc = qc_pe.scene.get(); cam = qc_pe.camera.get();
          tx = 0.0; ty = 0.10; tz = 0.0;
          dist = (qc_view == 1) ? 6.25 : ((qc_view == 2) ? 6.00 : 5.95);
        }
        break;
    }

    if (sc && cam) {
      // Attach universal 3D CAD clipping-plane patch & cyan gizmo onto active scene
      ms::attachUniversalCadClipPatch(*sc);
      ms::updateGlobalClipPlane(tx, ty, tz, dist, visual);
      if (clip_gizmo) {
        if (clip_gizmo->parent != sc) sc->add(clip_gizmo);
        ms::updateClipPlaneGizmo(*clip_gizmo, tx, ty, tz, dist, visual);
      }

      // Smooth critically-damped camera interpolation + optional studio turntable orbit
      const double step_dt = paused ? 0.016 : dt;
      if (visual.turntable_enabled && !paused) {
        orbit.target_yaw += step_dt * 0.35;
      }
      const double alpha = 1.0 - std::exp(-14.0 * step_dt);
      orbit.yaw += (orbit.target_yaw - orbit.yaw) * alpha;
      orbit.pitch += (orbit.target_pitch - orbit.pitch) * alpha;
      orbit.zoom += (orbit.target_zoom - orbit.zoom) * alpha;

      // Outdoor alpine bridge, crash, urban, forest, underground, 1-km rift & WTC 1/2 Manhattan Scene 146 preserve natural daylight studio!
      const ms::PeStudioTheme eff_theme =
          ((active_scene == 63 || active_scene == 88 || active_scene == 90 ||
            active_scene == 91 || active_scene == 92 || active_scene == 93 ||
            active_scene == 94 || active_scene == 95 || active_scene == 96 ||
            active_scene == 98 || active_scene == 99 || active_scene == 100 ||
            active_scene == 101 || active_scene == 146 || active_scene == 147) &&
           visual.theme == ms::PeStudioTheme::DarkroomLab)
              ? ms::PeStudioTheme::DaylightStudio
              : visual.theme;
      ms::applyStudioThemeToScene(*sc, eff_theme, std::max(0.2, dist));
      if (active_scene == 146) {
        // Clear September-morning Lower Manhattan sky dome is fog-exempt; gentle distant skyline aerial perspective!
        sc->background = fs::Color(0x5fa4e6u);
        sc->fog = std::make_shared<fs::Fog>(fs::Color(0xc4dff6u), 56.0, 195.0);
      } else if (active_scene == 147) {
        // Warm darkroom / evening studio tabletop for photorealistic burning paper against teal wall
        sc->background = fs::Color(paper_day ? 0xe8eef5u : 0x121419u);
        sc->fog.reset();
      } else if (active_scene == 63 && br3_sim && eff_theme == ms::PeStudioTheme::DaylightStudio) {
        // Crisp alpine river-valley atmospheric horizon haze (sky dome & river handle distant fade seamlessly!)
        const double sp = std::max(24.0, br3_sim->config().span_m);
        sc->fog = std::make_shared<fs::Fog>(fs::Color(0xc8daecu), sp * 2.1, sp * 7.8);
      } else if ((active_scene == 93 || active_scene == 94 || active_scene == 95 || active_scene == 96) && eff_theme == ms::PeStudioTheme::DaylightStudio) {
        const double f_near = (active_scene == 96) ? 680.0 : (active_scene == 95 ? 185.0 : (active_scene == 94 ? 115.0 : 92.0));
        const double f_far = (active_scene == 96) ? 2200.0 : (active_scene == 95 ? 540.0 : 360.0);
        sc->fog = std::make_shared<fs::Fog>(fs::Color(0xc6daeeu), f_near, f_far);
      } else if ((active_scene == 98 || active_scene == 99 || active_scene == 100 || active_scene == 101) && eff_theme == ms::PeStudioTheme::DaylightStudio) {
        // Gentle European daylight atmospheric horizon haze (cloud sky dome is fog-exempt!)
        sc->fog = std::make_shared<fs::Fog>(fs::Color(0xc8dcf0u), active_scene == 98 ? 38.0 : 54.0, active_scene == 98 ? 148.0 : 205.0);
      } else if (active_scene == 92 && rebar10_sim &&
          (rebar10_sim->config().preset == ms::CollapseStructurePreset::PanelHighrise9F ||
           rebar10_sim->config().preset == ms::CollapseStructurePreset::PlattenbauWbs70) &&
          eff_theme == ms::PeStudioTheme::DaylightStudio) {
        // Atmospheric aerial-perspective urban horizon haze (sky dome has fog=false so sunlit clouds shine cleanly!)
        const bool is_wbs = (rebar10_sim->config().preset == ms::CollapseStructurePreset::PlattenbauWbs70);
        sc->fog = std::make_shared<fs::Fog>(fs::Color(0xcadbecu), is_wbs ? 105.0 : 24.0, is_wbs ? 290.0 : 82.0);
      } else if (active_scene == 109 && eff_theme == ms::PeStudioTheme::DarkroomLab) {
        // Pure obsidian black-curtain macro photography studio (ZERO fog haze over the optical breadboard!)
        sc->background = fs::Color(0x04060au);
        sc->fog.reset();
      } else if (active_scene == 130) {
        // Full-sky atmospheric optics & aurora sky dome manages its own aerial perspective without studio fog!
        sc->fog.reset();
      }
      positionOrbitCamera(*cam, tx, ty, tz, dist);
      if (visual.cad_quad_view) {
        post_process.renderQuadCadView(renderer, *sc, *cam, tx, ty, tz, dist, visual);
      } else {
        post_process.render(renderer, *sc, *cam, visual);
      }

      const char* pipe_tag = (visual.cad_quad_view)
          ? "4-View CAD Split"
          : (visual.debug_mode == 4)
          ? "X-Ray Optics"
          : (visual.debug_mode == 5)
              ? "Schlieren"
              : (visual.debug_mode == 6)
                  ? "FLIR Thermal IR"
                  : (visual.debug_mode == 7)
                      ? "Photoelastic"
                      : (visual.debug_mode == 8)
                          ? "Temper Oxide (n,k)"
                          : (visual.debug_mode == 9)
                              ? "Volumetric Fracture (600-2500K)"
                              : (visual.debug_mode == 10)
                                  ? "Tactical X-Ray Lethality"
                                  : (visual.debug_mode == 11)
                                      ? "RT-vs-Exact Error Map"
                                      : (visual.debug_mode == 12)
                                          ? "PBR 4.0 Multi-Channel Split"
                                          : (visual.debug_mode == 13)
                                              ? "Virtual Sensor Probe Grid"
                                              : (visual.debug_mode != 0)
                                  ? "Diagnostic"
                                  : (visual.gi_ultra_enabled ? "PE0.2 GI+FXAA" : (visual.bloom_enabled ? "HDR Bloom" : "Direct"));
      char sbuf[196];
      std::snprintf(
          sbuf, sizeof(sbuf),
          "%dx%d | Draw: %d | Tris: %d | Pts: %d | %s%s%s",
          width, height,
          renderer.info.calls,
          renderer.info.triangles,
          renderer.info.points,
          pipe_tag,
          visual.shadows_enabled ? "+PCF" : "",
          visual.clip_axis > 0 ? " | CLIP" : "");
      last_render_stats = sbuf;
    }
  }

  int handleClick(double ndc_x, double ndc_y) {
    if (!ready) return 0;
    char buf[256];
    if (active_scene == 93 && tb11_sim && tb11_pe.ground_mesh && tb11_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *tb11_pe.camera);
      std::vector<fs::ObjectPtr> gnd_list = {tb11_pe.ground_mesh};
      const auto hits = ray.intersectObjects(gnd_list, false);
      if (!hits.empty()) {
        const auto& pt = hits.front().point;
        tb11_user_interacted = true;
        tb11_sim->detonateAt(pt.x, pt.z);
        (void)tb11_sim->step(0.016);
        ms::syncTreeBlastWave3DPEScene(tb11_pe, *tb11_sim);
        std::snprintf(buf, sizeof(buf),
                      "Detonated %.0f kg TNT blast wave @ (%.1f m, %.1f m) — watch DriveSim High+ trees flex, strip & snap!",
                      tb11_sim->config().tnt_yield_kg, pt.x, pt.z);
        last_inspect_info = buf;
        return 1;
      }
    }
    if (active_scene == 92 && rebar10_sim && rebar10_pe.structure_group && rebar10_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *rebar10_pe.camera);
      const auto hits = ray.intersectObjects(rebar10_pe.structure_group->children, false);
      if (!hits.empty()) {
        for (std::size_t i = 0; i < rebar10_pe.block_meshes.size(); ++i) {
          if (rebar10_pe.block_meshes[i].get() == hits.front().object) {
            const auto& bk = rebar10_sim->blocks()[i];
            std::snprintf(buf, sizeof(buf),
                          "Block #%d (Floor %d) knocked out! | Stress: %.2f MPa | SF: %.2f | Rebars yielded: %d",
                          bk.id, bk.floor_idx + 1, bk.axial_stress_mpa, bk.safety_factor,
                          rebar10_sim->summary().yielded_rebars);
            last_inspect_info = buf;
            rebar10_user_interacted = true;
            rebar10_sim->knockoutBlock(bk.id);
            (void)rebar10_sim->step(0.016);
            ms::syncStructuralCollapseRebarPEScene(rebar10_pe, *rebar10_sim);
            return 1;
          }
        }
      }
    }
    if (active_scene == 89 && glass9_sim) {
      const double u = std::clamp(0.5 + ndc_x * 0.55, 0.10, 0.90);
      const double v = std::clamp(0.5 + ndc_y * 0.55, 0.10, 0.90);
      glass9_sim->strikeUv(u, v);
      const auto gs = glass9_sim->step(0.016);
      ms::syncGlassFracture3DPEScene(glass9_pe, *glass9_sim);
      std::snprintf(buf, sizeof(buf),
                    "Glass Strike #%d @ UV(%.2f, %.2f) | %s | Obscuration %.0f%% | Cracks %.1f m | Shards %d/%d",
                    gs.strike_count, u, v, gs.fracture_pattern.c_str(),
                    gs.driver_view_obscuration_pct, gs.total_crack_length_m,
                    gs.detached_shards, gs.total_shards);
      last_inspect_info = buf;
      return 1;
    }
    if (probe_mode > 0) {
      // Interactive 3D Virtual Strain Gauge / Thermocouple / 3D Laser Ruler placement
      const double px = ndc_x * 1.25;
      const double py = std::max(0.05, 0.65 + ndc_y * 0.95);
      const double pz = 0.15 * std::sin(anim_time + ndc_x * 3.0);
      VirtualProbe3D pr{};
      pr.x = px; pr.y = py; pr.z = pz;
      if (probe_mode == 1) {
        pr.kind = "StrainGauge";
        pr.reading = 320.0 + 980.0 * std::abs(std::sin(px * 2.1 + anim_time));
        pr.unit = "uE";
      } else if (probe_mode == 2) {
        pr.kind = "Thermocouple";
        pr.reading = 24.5 + 485.0 * std::abs(std::cos(py * 1.8 + anim_time * 0.6));
        pr.unit = "C";
      } else {
        pr.kind = "LaserRuler";
        double dist_mm = std::hypot(px, py) * 1000.0;
        if (!virtual_probes.empty() && virtual_probes.back().kind == "LaserRuler") {
          const auto& prev = virtual_probes.back();
          dist_mm = std::sqrt((px - prev.x) * (px - prev.x) + (py - prev.y) * (py - prev.y) + (pz - prev.z) * (pz - prev.z)) * 1000.0;
        }
        pr.reading = dist_mm;
        pr.unit = "mm";
      }
      if (virtual_probes.size() >= 6) virtual_probes.erase(virtual_probes.begin());
      virtual_probes.push_back(pr);
      std::snprintf(buf, sizeof(buf), "Probe #%zu [%s] @ (%.2f, %.2f, %.2f)m -> %.1f %s",
                    virtual_probes.size(), pr.kind.c_str(), pr.x, pr.y, pr.z, pr.reading, pr.unit.c_str());
      last_inspect_info = buf;
      return 1;
    }
    if (active_scene == 0 && masonry_sim && masonry_pe.wall_group && masonry_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *masonry_pe.camera);
      const auto hits = ray.intersectObjects(masonry_pe.wall_group->children, false);
      if (!hits.empty()) {
        for (std::size_t i = 0; i < masonry_pe.brick_meshes.size(); ++i) {
          if (masonry_pe.brick_meshes[i].get() == hits.front().object) {
            const auto& br = masonry_sim->bricks()[i];
            std::snprintf(
                buf, sizeof(buf),
                "Brick [r%d,c%d] knocked out | Stress: %.2f MPa | SF: %.2f | Damage: %.0f%%",
                br.row, br.col, br.compressive_stress_pa * 1e-6, br.safety_factor, br.damage * 100.0);
            last_inspect_info = buf;
            masonry_sim->removeSupportBrick(br.col, br.row);
            return 1;
          }
        }
      }
    } else if (active_scene == 1 && ballistics_pe.armor_stack_group && ballistics_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *ballistics_pe.camera);
      std::vector<fs::ObjectPtr> targets = ballistics_pe.armor_stack_group->children;
      if (ballistics_pe.projectile_mesh) targets.push_back(ballistics_pe.projectile_mesh);
      const auto hits = ray.intersectObjects(targets, false);
      if (!hits.empty() && hits.front().object) {
        const auto* obj = hits.front().object;
        if (obj == ballistics_pe.projectile_mesh.get()) {
          std::snprintf(
              buf, sizeof(buf),
              "Projectile | Impact: %.0f m/s | RHA Pen: %.0f mm",
              obj->userData.count("impact_velocity_m_s") ? obj->userData.at("impact_velocity_m_s") : 0.0,
              obj->userData.count("penetration_rha_mm") ? obj->userData.at("penetration_rha_mm") : 0.0);
        } else {
          std::snprintf(
              buf, sizeof(buf),
              "%s | Thick: %.1f mm | Density: %.0f kg/m^3",
              obj->name.c_str(),
              obj->userData.count("thickness_m") ? obj->userData.at("thickness_m") * 1000.0 : 0.0,
              obj->userData.count("density_kg_m3") ? obj->userData.at("density_kg_m3") : 0.0);
        }
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 2 && gear_pe.contact_flash_mesh && gear_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *gear_pe.camera);
      std::vector<fs::ObjectPtr> targets{gear_pe.contact_flash_mesh};
      if (gear_pe.pinion_group) targets.push_back(gear_pe.pinion_group);
      if (gear_pe.wheel_group) targets.push_back(gear_pe.wheel_group);
      const auto hits = ray.intersectObjects(targets, true);
      if (!hits.empty()) {
        std::snprintf(
            buf, sizeof(buf),
            "Gear Mesh | Hertz p_H: %.0f MPa | Peak Contact T: %.1f K | RPM: %.0f",
            gear_pe.contact_flash_mesh->userData["hertz_pressure_mpa"],
            gear_pe.contact_flash_mesh->userData["peak_temp_k"],
            gear_spec.input_rpm);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 8 && rc_pe.concrete_slab && rc_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *rc_pe.camera);
      const auto hits = ray.intersectObject(*rc_pe.concrete_slab, false);
      if (!hits.empty()) {
        std::snprintf(
            buf, sizeof(buf),
            "RC Slab (B500B) | SF: %.2f | CDP Damage: %.2f | Crack Width: %.2f mm",
            rc_pe.concrete_slab->userData["safety_factor"],
            rc_pe.concrete_slab->userData["cdp_tension_damage"],
            rc_pe.concrete_slab->userData["crack_width_mm"]);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 9 && press_pe.specimen_mesh && press_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *press_pe.camera);
      const auto hits = ray.intersectObject(*press_pe.specimen_mesh, false);
      if (!hits.empty()) {
        std::snprintf(
            buf, sizeof(buf),
            "Press Specimen (%s) | Force: %.1f t | Stress: %.1f MPa | T: %.1f K | Dmg: %.1f%%",
            press_mat_id.c_str(),
            press_pe.specimen_mesh->userData["force_tons"],
            press_pe.specimen_mesh->userData["stress_mpa"],
            press_pe.specimen_mesh->userData["temperature_k"],
            press_pe.specimen_mesh->userData["damage_pct"]);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 10 && hpdc_pe.molten_core_mesh && hpdc_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *hpdc_pe.camera);
      std::vector<fs::ObjectPtr> targets{hpdc_pe.molten_core_mesh};
      if (hpdc_pe.die_mold_group) targets.push_back(hpdc_pe.die_mold_group);
      const auto hits = ray.intersectObjects(targets, true);
      if (!hits.empty()) {
        std::snprintf(
            buf, sizeof(buf),
            "HPDC AlSi9Cu3/H13 | Gate: %.1f m/s | Solid: %.2f s | Porosity: %.2f%% | Shock: %.0f MPa",
            hpdc_res.gate_velocity_m_s,
            hpdc_res.solidification_time_s,
            hpdc_res.predicted_porosity_pct,
            hpdc_res.h13_mold_thermal_shock_mpa);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 63 && br3_sim && br3_pe.member_group && br3_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *br3_pe.camera);
      const auto hits = ray.intersectObjects(br3_pe.member_group->children, false);
      for (const auto& hit : hits) {
        for (std::size_t i = 0; i < br3_pe.member_meshes.size(); ++i) {
          if (br3_pe.member_meshes[i].get() == hit.object) {
            const auto& mem = br3_sim->members()[i];
            if (mem.broken) break;  // Skip already-severed invisible members!
            std::snprintf(
                buf, sizeof(buf),
                "Severed Bridge Member #%d | %s %.1f MPa (F=%.0f kN, Util=%.0f%%)",
                mem.id, mem.stress_mpa >= 0.0 ? "TENSION" : "COMPRESSION",
                std::abs(mem.stress_mpa), std::abs(mem.axial_force_kn), mem.utilization * 100.0);
            last_inspect_info = buf;
            br3_sim->severMember(static_cast<int>(i));
            ms::syncBridgeMechanics3DPEScene(br3_pe, *br3_sim);
            return 1;
          }
        }
      }
    } else if (active_scene == 12 && arch3d_sim && arch3d_pe.structure_group && arch3d_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *arch3d_pe.camera);
      const auto hits = ray.intersectObjects(arch3d_pe.structure_group->children, false);
      if (!hits.empty()) {
        for (std::size_t i = 0; i < arch3d_pe.element_meshes.size(); ++i) {
          if (arch3d_pe.element_meshes[i].get() == hits.front().object) {
            const auto& el = arch3d_sim->elements()[i];
            std::snprintf(
                buf, sizeof(buf),
                "3D Element #%d (story %d) knocked out | Axial: %.2f MPa | SF: %.2f",
                el.id, el.story, el.axial_stress_pa * 1e-6, el.safety_factor);
            last_inspect_info = buf;
            arch3d_sim->removeElement(el.id);
            return 1;
          }
        }
      }
    } else if (active_scene == 14 && fem3d_sim && fem3d_pe.hex_group && fem3d_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *fem3d_pe.camera);
      const auto hits = ray.intersectObjects(fem3d_pe.hex_group->children, false);
      if (!hits.empty() && hits.front().object) {
        const auto* obj = hits.front().object;
        std::snprintf(
            buf, sizeof(buf),
            "Hex8 [%.0f,%.0f,%.0f] | Mises: %.2f MPa | Phase-Field d: %.3f | SF: %.2f",
            obj->userData.count("gx") ? obj->userData.at("gx") : 0.0,
            obj->userData.count("gy") ? obj->userData.at("gy") : 0.0,
            obj->userData.count("gz") ? obj->userData.at("gz") : 0.0,
            obj->userData.count("von_mises_mpa") ? obj->userData.at("von_mises_mpa") : 0.0,
            obj->userData.count("phase_field_d") ? obj->userData.at("phase_field_d") : 0.0,
            obj->userData.count("safety_factor") ? obj->userData.at("safety_factor") : 100.0);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 15 && mpm3d_sim) {
      rebuildMpm3D();
      last_inspect_info = "True 3D MLS-MPM Impact / Shatter / Crush restarted (3D SVD + Mie-Gruneisen)";
      return 1;
    } else if (active_scene == 16 && blast_sim) {
      rebuildBlastFsi();
      last_inspect_info = "Compressible MUSCL-HLLC Euler Blast + 2-Way FSI detonation re-triggered";
      return 1;
    } else if (active_scene == 17 && maxwell_sim) {
      rebuildMaxwell3D();
      last_inspect_info = "3D Yee Maxwell FDTD + Induction / Railgun / PIC restarted";
      return 1;
    } else if (active_scene == 18 && atom_sim) {
      rebuildAtomMd3D();
      last_inspect_info = "3D EAM/Tersoff Atomistic MD tensile stretch restarted";
      return 1;
    } else if (active_scene == 19 && cpfem_pe.grain_group && cpfem_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *cpfem_pe.camera);
      const auto hits = ray.intersectObjects(cpfem_pe.grain_group->children, false);
      if (!hits.empty() && hits.front().object) {
        const auto* obj = hits.front().object;
        std::snprintf(
            buf, sizeof(buf),
            "Polycrystal Grain #%.0f | Local Mises: %.1f MPa | Macro Yield: %.1f MPa",
            obj->userData.count("grain_id") ? obj->userData.at("grain_id") : 0.0,
            obj->userData.count("von_mises_mpa") ? obj->userData.at("von_mises_mpa") : 0.0,
            obj->userData.count("macro_yield_mpa") ? obj->userData.at("macro_yield_mpa") : 0.0);
        last_inspect_info = buf;
        return 1;
      }
    } else if (active_scene == 13 && cnc3d_sim) {
      cnc3d_sim->reset();
      last_inspect_info = "5-Axis CNC / Laser carving toolpath restarted";
      return 1;
    } else if (active_scene == 11 && mpm_bal_sim) {
      rebuildMpmBallistics();
      last_inspect_info = "Continuum MLS-MPM Impact restarted (JH-2 / Spall / ERA active)";
      return 1;
    } else if (active_scene == 7 && mpm_cut_sim) {
      mpm_cut_sim->reset();
      last_inspect_info = "MLS-MPM Metal Cutting pass restarted";
      return 1;
    } else if (active_scene == 20 && builder_sim && builder_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *builder_pe.camera);
      const auto pick = builder_sim->editor().pickElement(ray.ray.origin, ray.ray.direction, 200.0);
      if (pick.hit) {
        builder_selected_id = pick.elementId;
        for (const auto& s : builder_sim->states()) {
          if (s.id == pick.elementId) {
            const auto dims = builder_sim->editor().measureDimensions(s.id, 12.0);
            const double dNear = (dims.size() >= 2) ? dims[1].metres : 0.0;
            std::snprintf(
                buf, sizeof(buf),
                "Builder [%s:%s] | Mat: %s | Stress: %.2f MPa | SF: %.2f | Near: %.2f m",
                s.id.c_str(), s.kind.c_str(), s.material_id.c_str(),
                s.axial_stress_mpa + s.bending_stress_mpa, s.safety_factor, dNear);
            last_inspect_info = buf;
            return 1;
          }
        }
      }
    } else if (active_scene == 21 && water3d_sim) {
      const auto& s = water3d_sim->lastSummary();
      std::snprintf(
          buf, sizeof(buf),
          "Water3D | Ice: %d / Liq: %d / Steam: %d | Peak v: %.2f m/s | T: %.1f K | Pier F: %.1f N",
          s.ice_count, s.liquid_count, s.steam_count, s.peak_speed_m_s, s.mean_temp_k, s.obstacle_impact_force_n);
      last_inspect_info = buf;
      return 1;
    } else if (active_scene == 22 && blast3d_sim && blast3d_pe.panel_group && blast3d_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *blast3d_pe.camera);
      const auto hits = ray.intersectObjects(blast3d_pe.panel_group->children, false);
      if (!hits.empty() && hits.front().object) {
        const auto* obj = hits.front().object;
        const auto getUd = [&](const char* k) {
          const auto it = obj->userData.find(k);
          return (it != obj->userData.end()) ? it->second : 0.0;
        };
        std::snprintf(
            buf, sizeof(buf),
            "3D Blast Wall #%.0f | Peak Overpressure: %.1f kPa | Breached: %s",
            getUd("panel_id"), getUd("peak_kpa"),
            getUd("breached") > 0.5 ? "YES" : "NO");
        last_inspect_info = buf;
        return 1;
      }
      const auto& s = blast3d_sim->lastSummary();
      std::snprintf(
          buf, sizeof(buf),
          "3D Blast | Peak dP: %.1f kPa | T: %.0f K | Combust: %.2f MJ | Breached: %d/%d",
          s.peak_overpressure_kpa, s.peak_temp_k, s.combustion_energy_mj, s.breached_panels, s.total_panels);
      last_inspect_info = buf;
      return 1;
    } else if (active_scene == 23 && assembly_sim && assembly_pe.scene && assembly_pe.camera) {
      fs::Raycaster rc;
      rc.setFromCamera(fs::Vector2(ndc_x, ndc_y), *assembly_pe.camera);
      auto hits = rc.intersectObject(*assembly_pe.scene, true);
      char buf[240];
      for (const auto& hit : hits) {
        if (!hit.object) continue;
        const auto& ud = hit.object->userData;
        if (ud.count("joint_sf")) {
          std::snprintf(buf, sizeof(buf),
              "Joint %s | SF: %.2f | Equiv Stress: %.1f MPa | Slipped: %s | Failed: %s",
              hit.object->name.c_str(), ud.at("joint_sf"), ud.at("joint_stress_mpa"),
              ud.at("joint_slipped") > 0.5 ? "YES" : "NO", ud.at("joint_failed") > 0.5 ? "YES" : "NO");
          last_inspect_info = buf;
          return 1;
        }
        if (ud.count("part_id")) {
          std::snprintf(buf, sizeof(buf),
              "Assembly Part %s | Mass: %.2f kg | Est Stress: %.1f MPa | SF: %.2f",
              hit.object->name.c_str(), ud.at("mass_kg"), ud.at("stress_mpa"), ud.at("safety_factor"));
          last_inspect_info = buf;
          return 1;
        }
      }
      return 0;
    } else if (active_scene == 24 && cohesive_sim && cohesive_pe.scene && cohesive_pe.camera) {
      fs::Raycaster rc;
      rc.setFromCamera(fs::Vector2(ndc_x, ndc_y), *cohesive_pe.camera);
      auto hits = rc.intersectObject(*cohesive_pe.scene, true);
      char buf[240];
      for (const auto& hit : hits) {
        if (!hit.object || !hit.object->userData.count("frag_id")) continue;
        const auto& ud = hit.object->userData;
        std::snprintf(buf, sizeof(buf),
            "3D Shard #%.0f | Cluster: %.0f | Detached: %s | Exposed Faces: %.0f | Damage: %.2f",
            ud.at("frag_id"), ud.at("cluster_id"), ud.at("detached") > 0.5 ? "FREE 6-DOF" : "ANCHORED",
            ud.at("broken_faces"), ud.at("damage_max"));
        last_inspect_info = buf;
        return 1;
      }
      rebuildCohesive3D();
      last_inspect_info = "3D Cohesive Fracture & Fragmentation impact replayed";
      return 1;
    } else if (active_scene == 6) {
      rebuildMpmTaylor();
      last_inspect_info = "MLS-MPM Taylor Anvil impact restarted";
      return 1;
    }
    return 0;
  }

  std::string buildColorbarJson() const {
    const char* title = "Safety Factor";
    const char* unit = "SF";
    double lo = 0.0, mid = 2.0, hi = 5.0;
    const char* grad = "linear-gradient(90deg,#f85149,#d29922,#3fb950,#238636)";
    switch (active_scene) {
      case 0: case 8: case 12: case 20: case 23:
        title = "Joint / Part Safety Factor"; unit = "SF"; lo = 0.5; mid = 2.0; hi = 5.0;
        grad = "linear-gradient(90deg,#f85149,#d29922,#3fb950,#238636)";
        break;
      case 1: case 11: case 15:
        title = "Shock Pressure / Heat"; unit = "GPa"; lo = 0.0; mid = 18.0; hi = 45.0;
        grad = "linear-gradient(90deg,#388bfd,#56d4f5,#f0883e,#fff6c8)";
        break;
      case 2: case 5: case 7: case 10: case 13: case 17:
        title = "Temperature Field"; unit = "K"; lo = 293.0; mid = 950.0; hi = 1850.0;
        grad = "linear-gradient(90deg,#1f3a68,#a83279,#f0883e,#fff9d6)";
        break;
      case 3:
        title = "Relativistic Beam Energy"; unit = "keV"; lo = 5.0; mid = 18.0; hi = 35.0;
        grad = "linear-gradient(90deg,#4da6ff,#52ff7a,#ff5252)";
        break;
      case 4: case 9: case 14: case 19:
        title = "Von Mises / Phase-Field d"; unit = "MPa";
        lo = 0.0;
        hi = (active_scene == 14 && fem3d_sim) ? std::max(10.0, fem3d_sim->lastSummary().max_von_mises_mpa)
            : ((active_scene == 19 && cpfem_sim) ? std::max(50.0, cpfem_sim->lastSummary().peak_local_mises_mpa) : 350.0);
        mid = 0.5 * hi;
        grad = "linear-gradient(90deg,#238636,#3fb950,#d29922,#f85149,#fff5c0)";
        break;
      case 16: case 22:
        title = "Blast Overpressure"; unit = "kPa"; lo = 0.0; mid = 180.0; hi = 550.0;
        grad = "linear-gradient(90deg,#1f6feb,#58f0ff,#ff9f43,#fff5c0)";
        break;
      case 18:
        title = "Atomic Cohesive Strain"; unit = "GPa"; lo = 0.0; mid = 15.0; hi = 40.0;
        grad = "linear-gradient(90deg,#388bfd,#f0883e,#fff5c0)";
        break;
      case 21:
        title = "H2O Enthalpy Phase"; unit = "K"; lo = 250.0; mid = 310.0; hi = 420.0;
        grad = "linear-gradient(90deg,#d2f4ff,#1d7ee8,#58f0ff,#ff9f43,#fff1d6)";
        break;
      case 24:
        title = "Cohesive Crack Damage D"; unit = "D"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#64748b,#fbbf24,#f97316,#ef4444)";
        break;
      case 25:
        title = "Tet10 Contact von Mises"; unit = "MPa"; lo = 0.0; mid = 450.0; hi = 950.0;
        grad = "linear-gradient(90deg,#3b82f6,#f59e0b,#ef4444)";
        break;
      case 26:
        title = "HEAT Jet / HE-FRAG Energy"; unit = "K"; lo = 650.0; mid = 1100.0; hi = 1600.0;
        grad = "linear-gradient(90deg,#64748b,#f97316,#fffbeb)";
        break;
      case 27:
        title = "Paris-Erdogan Crack Ratio"; unit = "a/t"; lo = 0.0; mid = 0.4; hi = 1.0;
        grad = "linear-gradient(90deg,#38bdf8,#f59e0b,#ef4444)";
        break;
      case 28:
        title = "Hashin / Strand Failure"; unit = "FI"; lo = 0.0; mid = 0.6; hi = 1.2;
        grad = "linear-gradient(90deg,#1e293b,#f59e0b,#ef4444)";
        break;
      case 29:
        title = "Device Thermal / Energy"; unit = "K"; lo = 300.0; mid = 650.0; hi = 1100.0;
        grad = "linear-gradient(90deg,#38bdf8,#f97316,#fffbeb)";
        break;
      case 30:
        title = "SLM Melt / FLD Ratio"; unit = "K/FLD"; lo = 0.0; mid = 0.7; hi = 1.3;
        grad = "linear-gradient(90deg,#22c55e,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 31:
        title = "CALPHAD Hardness / Bond"; unit = "HRC"; lo = 20.0; mid = 42.0; hi = 65.0;
        grad = "linear-gradient(90deg,#38bdf8,#818cf8,#ef4444)";
        break;
      case 32:
        title = "Automotive Thermal / Stress"; unit = "MPa"; lo = 0.0; mid = 420.0; hi = 950.0;
        grad = "linear-gradient(90deg,#38bdf8,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 33:
        title = "SIMP Density / Drift"; unit = "rho"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#1e3a8a,#38bdf8,#22c55e,#ef4444)";
        break;
      case 34:
        title = "Tet4 CAD von Mises"; unit = "MPa"; lo = 0.0; mid = 350.0; hi = 800.0;
        grad = "linear-gradient(90deg,#2563eb,#22c55e,#f59e0b,#ef4444)";
        break;
      case 35:
        title = "Ultrasonic NDT Echo / Modal"; unit = "dB"; lo = 0.0; mid = 18.0; hi = 36.0;
        grad = "linear-gradient(90deg,#0ea5e9,#22c55e,#f59e0b,#ef4444)";
        break;
      case 36:
        title = "P22 RGB / Flux / Cryo"; unit = "K/T"; lo = 77.0; mid = 295.0; hi = 420.0;
        grad = "linear-gradient(90deg,#38bdf8,#4ade80,#facc15,#ef4444)";
        break;
      case 37:
        title = "Plasma Saha / Breakdown"; unit = "kK"; lo = 0.3; mid = 8.0; hi = 18.0;
        grad = "linear-gradient(90deg,#1d4ed8,#7c3aed,#38bdf8,#ffffff)";
        break;
      case 38:
        title = "DFT Density / DDD Shear"; unit = "MPa"; lo = 0.0; mid = 180.0; hi = 450.0;
        grad = "linear-gradient(90deg,#6366f1,#06b6d4,#f59e0b,#ef4444)";
        break;
      case 39:
        title = "Tank Armor & Spall Heat"; unit = "K"; lo = 300.0; mid = 1100.0; hi = 1950.0;
        grad = "linear-gradient(90deg,#4d7c0f,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 40: case 41:
        title = "Forming / Weld Thermal"; unit = "K"; lo = 293.0; mid = 900.0; hi = 1750.0;
        grad = "linear-gradient(90deg,#3b82f6,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 42:
        title = "Eurocode SF / Crack"; unit = "SF"; lo = 0.5; mid = 2.0; hi = 4.0;
        grad = "linear-gradient(90deg,#ef4444,#f59e0b,#22c55e,#16a34a)";
        break;
      case 43:
        title = "Brake Glow / Crash Stress"; unit = "C"; lo = 45.0; mid = 450.0; hi = 920.0;
        grad = "linear-gradient(90deg,#475569,#dc2626,#f97316,#fef08a)";
        break;
      case 44:
        title = "X-Ray Attenuation / Arc"; unit = "I/I0"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#091628,#0284c7,#7dd3fc,#ffffff)";
        break;
      case 45: case 46:
        title = "Moisture / Boiling HTC"; unit = "norm"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#0284c7,#38bdf8,#f97316,#fffbeb)";
        break;
      case 47:
        title = "CALPHAD Phase / H-Conc"; unit = "HRC"; lo = 15.0; mid = 42.0; hi = 65.0;
        grad = "linear-gradient(90deg,#64748b,#f59e0b,#ef4444,#22d3ee)";
        break;
      case 48:
        title = "Orbital Phase / PKA eV"; unit = "eV"; lo = -1.0; mid = 0.0; hi = 1.0;
        grad = "linear-gradient(90deg,#38bdf8,#a855f7,#f97316)";
        break;
      case 49:
        title = "Pareto Optimality SF"; unit = "SF"; lo = 1.0; mid = 2.5; hi = 4.5;
        grad = "linear-gradient(90deg,#64748b,#38bdf8,#22c55e)";
        break;
      case 50:
        title = "A/B Duel Stress / Heat"; unit = "MPa"; lo = 0.0; mid = 400.0; hi = 1000.0;
        grad = "linear-gradient(90deg,#3b82f6,#10b981,#f97316,#ef4444)";
        break;
      case 51: case 53: case 54:
        title = "Adaptive FEM 2.0 / CAD VM"; unit = "MPa"; lo = 0.0; mid = 450.0; hi = 1100.0;
        grad = "linear-gradient(90deg,#2563eb,#22c55e,#f59e0b,#ef4444)";
        break;
      case 52:
        title = "3D Phase-Field Damage d"; unit = "d"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#334155,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 55: case 56:
        title = "5-Axis CNC / 2000t Press"; unit = "K/MPa"; lo = 293.0; mid = 850.0; hi = 1600.0;
        grad = "linear-gradient(90deg,#38bdf8,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 57:
        title = "Devices 4.0 / Tokamak W"; unit = "K"; lo = 300.0; mid = 1400.0; hi = 3200.0;
        grad = "linear-gradient(90deg,#0284c7,#a855f7,#f97316,#ffffff)";
        break;
      case 58: case 59:
        title = "Collapse SF / Pavement Rut"; unit = "SF/mm"; lo = 0.0; mid = 1.5; hi = 3.5;
        grad = "linear-gradient(90deg,#ef4444,#f59e0b,#22c55e)";
        break;
      case 60:
        title = "Composite Armor / NIJ BFS"; unit = "GPa"; lo = 0.0; mid = 18.0; hi = 45.0;
        grad = "linear-gradient(90deg,#1e40af,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 61:
        title = "NASA CEA Flame / Oxide"; unit = "K"; lo = 300.0; mid = 1600.0; hi = 3400.0;
        grad = "linear-gradient(90deg,#1d4ed8,#f97316,#facc15,#ffffff)";
        break;
      case 62:
        title = "Quantum Phonon / HGO Bio"; unit = "GPa/kPa"; lo = 0.0; mid = 120.0; hi = 300.0;
        grad = "linear-gradient(90deg,#06b6d4,#6366f1,#ec4899,#f97316)";
        break;
      case 63:
        title = "Bridge Force: Comp (Red) <-> Tens (Cyan)"; unit = "MPa"; lo = -250.0; mid = 0.0; hi = 250.0;
        grad = "linear-gradient(90deg,#ef4444,#f59e0b,#64748b,#38bdf8,#2563eb)";
        break;
      case 64:
        title = "ISO 6336 Gear Stress & Oil Temp"; unit = "MPa"; lo = 0.0; mid = 680.0; hi = 1580.0;
        grad = "linear-gradient(90deg,#64748b,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 65:
        title = "CNC Shear Zone / Chip Temp"; unit = "K"; lo = 298.0; mid = 750.0; hi = 1250.0;
        grad = "linear-gradient(90deg,#64748b,#f59e0b,#f97316,#fffbeb)";
        break;
      case 66:
        title = "Cutaway Armor Shock & Spall Heat"; unit = "GPa"; lo = 0.0; mid = 22.0; hi = 50.0;
        grad = "linear-gradient(90deg,#4f46e5,#0d9488,#f97316,#fffbeb)";
        break;
      case 67:
        title = "ASTM/GOST Specimen Stress"; unit = "MPa"; lo = 0.0; mid = 350.0; hi = 900.0;
        grad = "linear-gradient(90deg,#64748b,#38bdf8,#f59e0b,#ef4444)";
        break;
      case 68:
        title = "CRT P22 RGB & Magnet Field"; unit = "mT"; lo = 0.0; mid = 180.0; hi = 450.0;
        grad = "linear-gradient(90deg,#ef4444,#22c55e,#3b82f6,#facc15)";
        break;
      case 93:
      case 94:
        title = "East->West Blast Overpressure & Structural Damage"; unit = "kPa"; lo = 0.0; mid = 60.0; hi = 200.0;
        grad = "linear-gradient(90deg,#22c55e,#84cc16,#f59e0b,#ef4444,#fffbeb)";
        break;
      case 95:
        title = "Subsurface Cavity Temp, P/S Seismic Shock & Ejecta"; unit = "K"; lo = 300.0; mid = 1600.0; hi = 3400.0;
        grad = "linear-gradient(90deg,#3b82f6,#64748b,#d97706,#ef4444,#fffbeb)";
        break;
      case 96:
        title = "1-km Crustal Rift Depth, Strata & Fissure Heat"; unit = "m"; lo = -65.0; mid = 0.0; hi = 20.0;
        grad = "linear-gradient(90deg,#ef4444,#475569,#b45309,#65a30d,#d97706)";
        break;
      case 97:
        title = "Bore Wall Blackbody Temp & Elastic-Plastic Shock"; unit = "K"; lo = 300.0; mid = 1250.0; hi = 2400.0;
        grad = "linear-gradient(90deg,#38bdf8,#475569,#dc2626,#f97316,#fef9c3)";
        break;
      case 98:
        title = "S235JR Tube Brazier Kink & Bare-Steel Scrape"; unit = "deg"; lo = 0.0; mid = 35.0; hi = 85.0;
        grad = "linear-gradient(90deg,#ebedf0,#94a3b8,#c81414,#f97316,#fef08a)";
        break;
      case 99:
        title = "PE 0.3.0 Spatial Sleep/Wake & Structural Bend"; unit = "deg"; lo = 0.0; mid = 45.0; hi = 90.0;
        grad = "linear-gradient(90deg,#1f2937,#64748b,#f59e0b,#dc2626,#fef08a)";
        break;
      case 100:
        title = "Shell Petalling Tear & BLEVE Thermal Field"; unit = "K"; lo = 290.0; mid = 950.0; hi = 1720.0;
        grad = "linear-gradient(90deg,#38bdf8,#e2e8f0,#f97316,#ef4444,#fef08a)";
        break;
      case 101:
        title = "S54 Rail Buckle Strain & Nadal Y/Q Shear"; unit = "Y/Q"; lo = 0.0; mid = 0.85; hi = 1.65;
        grad = "linear-gradient(90deg,#64748b,#38bdf8,#f59e0b,#ef4444,#e0f2fe)";
        break;
      case 102:
        title = "Armor Plastic Work & Penetration Ratio P/T_eff"; unit = "P/T"; lo = 0.0; mid = 0.75; hi = 1.50;
        grad = "linear-gradient(90deg,#0284c7,#f59e0b,#a855f7,#ef4444,#fef08a)";
        break;
      case 103:
        title = "Birkhoff-PER Copper Jet Velocity & Hydrodynamic Cavity"; unit = "km/s"; lo = 0.0; mid = 4.5; hi = 9.6;
        grad = "linear-gradient(90deg,#1e293b,#7c2d12,#ea580c,#f59e0b,#fef08a,#7dd3fc)";
        break;
      case 104:
        title = "Rubber Liner Tensile Stretch & Spall Catch Pockets"; unit = "%"; lo = 0.0; mid = 95.0; hi = 220.0;
        grad = "linear-gradient(90deg,#1f2937,#64748b,#f59e0b,#ef4444,#10b981)";
        break;
      case 105:
        title = "Hydrodynamic Ram Wall Overpressure & Cavitation Pulse"; unit = "MPa"; lo = 0.0; mid = 15.0; hi = 35.0;
        grad = "linear-gradient(90deg,#0284c7,#38bdf8,#f59e0b,#ef4444,#fef08a)";
        break;
      case 106:
        title = "3D Slab Temperature Field (Blackbody & Thermal Gradient)"; unit = "K"; lo = 290.0; mid = 1400.0; hi = 2800.0;
        grad = "linear-gradient(90deg,#1d4ed8,#7e22ce,#dc2626,#f59e0b,#fef9c3)";
        break;
      case 107:
        title = "Drucker-Prager Granular Shear & Crater Elevation"; unit = "deg"; lo = 0.0; mid = 33.0; hi = 65.0;
        grad = "linear-gradient(90deg,#5c4033,#a87c4f,#d9be88,#f59e0b)";
        break;
      case 108:
        title = "Adiabatic Collision Seam Heating & Radial Splash Corona"; unit = "K"; lo = 300.0; mid = 1200.0; hi = 2400.0;
        grad = "linear-gradient(90deg,#475569,#b45309,#f97316,#facc15,#fef9c3)";
        break;
      case 109:
        title = "Chladni Flexural Standing Wave Amplitude & Nodal Sand Ridges"; unit = "g"; lo = 0.0; mid = 2.5; hi = 6.0;
        grad = "linear-gradient(90deg,#0f172a,#0284c7,#a855f7,#f8f3e6)";
        break;
      case 110:
        title = "IPC Barrier Normal Force (Cyan) & Coulomb Friction Stick/Slip (Gold/Red)"; unit = "kN"; lo = 0.0; mid = 80.0; hi = 240.0;
        grad = "linear-gradient(90deg,#0ea5e9,#22d3ee,#facc15,#ef4444)";
        break;
      case 111:
        title = "Capillary Wave Elevation, Oobleck Jamming Viscosity & Caustic Flux"; unit = "Pa*s"; lo = 0.0; mid = 60.0; hi = 180.0;
        grad = "linear-gradient(90deg,#0284c7,#38bdf8,#fef3c7,#f59e0b)";
        break;
      case 112:
        title = "PC Case 3D Air Temperature Field (Cool Intake -> Hot Exhaust Plume)"; unit = "C"; lo = 22.0; mid = 46.0; hi = 75.0;
        grad = "linear-gradient(90deg,#06b6d4,#22c55e,#facc15,#ef4444)";
        break;
      case 113:
        title = "Brine Relative Supersaturation sigma = (C - C_sat) / C_sat"; unit = "%"; lo = -10.0; mid = 15.0; hi = 45.0;
        grad = "linear-gradient(90deg,#1e3a8a,#0284c7,#38bdf8,#e0f2fe)";
        break;
      case 114:
        title = "Structural Member Blackbody Temperature & Eurocode 3 Criticality"; unit = "C"; lo = 20.0; mid = 550.0; hi = 1050.0;
        grad = "linear-gradient(90deg,#334155,#b91c1c,#f97316,#fef08a)";
        break;
      case 115:
        title = "Magnetic Flux Density B (mT) & Lenz Eddy-Current Braking Force"; unit = "mT"; lo = 0.0; mid = 110.0; hi = 280.0;
        grad = "linear-gradient(90deg,#0f172a,#0284c7,#38bdf8,#f59e0b)";
        break;
      case 116:
        title = "Wood Log Thermal Zone (100C Steam -> 350C Pyrolysis -> 950C Charcoal Embers)"; unit = "C"; lo = 20.0; mid = 450.0; hi = 1050.0;
        grad = "linear-gradient(90deg,#785535,#1e293b,#dc2626,#fbbf24,#e2e8f0)";
        break;
      case 117:
        title = "3D Air-Mass Vorticity |curl(u)| & Thermal Buoyancy Field"; unit = "1/s"; lo = 0.0; mid = 12.0; hi = 28.0;
        grad = "linear-gradient(90deg,#0f172a,#0284c7,#38bdf8,#f97316,#fef08a)";
        break;
      case 118:
        title = "Volcanic Basalt Blackbody Temperature (Obsidian Crust -> 1180 C Molten Core)"; unit = "C"; lo = 350.0; mid = 820.0; hi = 1200.0;
        grad = "linear-gradient(90deg,#111827,#7f1d1d,#dc2626,#f97316,#fef08a)";
        break;
      case 119:
        title = "Liquid Metal Phase Scale (Hg -38.8 C | Golden Cs 28.5 C | Ga 29.76 C | Field's 62 C)"; unit = "C"; lo = 10.0; mid = 36.6; hi = 80.0;
        grad = "linear-gradient(90deg,#0284c7,#38bdf8,#f59e0b,#ef4444)";
        break;
      case 120:
        title = "Solar Photosphere & Corona Blackbody (3550 K Sunspot Umbra -> 5778 K Granules -> 20 MK Flare)"; unit = "K"; lo = 3500.0; mid = 5778.0; hi = 12000.0;
        grad = "linear-gradient(90deg,#0c0402,#7c2d12,#ea580c,#facc15,#fef9c3,#bae6fd)";
        break;
      case 121:
        title = "4150 CMV Barrel & Suppressor Blackbody Temperature (Blue Oxide 300 C -> Cherry 550 C -> Yellow-White 1050 C)"; unit = "C"; lo = 22.0; mid = 620.0; hi = 1150.0;
        grad = "linear-gradient(90deg,#1e293b,#3b82f6,#7f1d1d,#dc2626,#f97316,#fef08a)";
        break;
      case 122:
        title = "Visible Spectral Dispersion (435 nm g-Violet -> 486 nm F-Blue -> 532 nm Green -> 587 nm d-Yellow -> 656 nm C-Red)"; unit = "nm"; lo = 435.0; mid = 565.0; hi = 695.0;
        grad = "linear-gradient(90deg,#6d28d9,#2563eb,#10b981,#eab308,#f97316,#dc2626)";
        break;
      case 123:
        title = "Gladstone-Dale Supersonic Optical Density Gradient & Shock Compression (Expansion Fan -> Ambient -> Rankine-Hugoniot Shock)"; unit = "rho/rho0"; lo = 0.40; mid = 1.80; hi = 4.50;
        grad = "linear-gradient(90deg,#0f172a,#38bdf8,#94a3b8,#f59e0b,#fef3c7)";
        break;
      case 124:
        title = "Dielectric Breakdown Electric Field & Plasma Channel Luminance (Corona Streamer -> Leader Trunk -> Arc Core)"; unit = "MV/m"; lo = 3.0; mid = 45.0; hi = 120.0;
        grad = "linear-gradient(90deg,#020617,#1d4ed8,#06b6d4,#a78bfa,#f8fafc)";
        break;
      case 125:
        title = "Exact CIE 1931 Airy-Fresnel Thin-Film Interference Orders (Newton Black 15 nm -> Blue 220 nm -> Gold 310 nm -> Magenta 380 nm -> Emerald 700 nm)"; unit = "nm"; lo = 15.0; mid = 450.0; hi = 1100.0;
        grad = "linear-gradient(90deg,#090d16,#e2e8f0,#d97706,#2563eb,#06b6d4,#eab308,#ec4899,#10b981,#f472b6)";
        break;
      case 126:
        title = "Relativistic Doppler & Gravitational Redshift g (Receding Ruby g<0.6 -> Rest Orange g=1.0 -> Approaching Blue-White g>1.6)"; unit = "g"; lo = 0.40; mid = 1.00; hi = 2.00;
        grad = "linear-gradient(90deg,#050101,#7f1d1d,#ea580c,#fbbf24,#f8fafc,#93c5fd)";
        break;
      case 127:
        title = "Quantum Complex Wavefunction Phase arg(psi) (-pi Violet -> 0 Cyan -> +pi Gold) & Probability Density |psi|^2"; unit = "rad"; lo = -3.1; mid = 0.0; hi = 3.1;
        grad = "linear-gradient(90deg,#06b6d4,#3b82f6,#a855f7,#ec4899,#f59e0b,#10b981,#06b6d4)";
        break;
      case 128:
        title = "Sonoluminescence Core Plasma Temperature & Bremsstrahlung Emission (300 K Water -> 5,000 K Shrimp -> 16,000 K Ar -> 25,000 K Xe)"; unit = "K"; lo = 300.0; mid = 12000.0; hi = 25000.0;
        grad = "linear-gradient(90deg,#020617,#1e3a8a,#3b82f6,#38bdf8,#c4b5fd,#f8fafc)";
        break;
      case 129:
        title = "Type-II Superconductor Phase & Temperature (20 K Deep SC -> 77 K LN2 Quantum Lock -> 92 K YBCO T_c Quench -> 120 K Normal)"; unit = "K"; lo = 20.0; mid = 77.0; hi = 120.0;
        grad = "linear-gradient(90deg,#06b6d4,#38bdf8,#93c5fd,#f8fafc,#f59e0b,#ef4444)";
        break;
      case 130:
        title = "Atmospheric Spectral Optics & Auroral Emission (427.8 nm N2+ Violet -> 557.7 nm O(1S) Emerald -> 630.0 nm O(1D) Crimson)"; unit = "nm"; lo = 380.0; mid = 558.0; hi = 700.0;
        grad = "linear-gradient(90deg,#6d28d9,#3b82f6,#06b6d4,#10b981,#eab308,#f97316,#ef4444)";
        break;
      case 131:
        title = "D-T Tokamak Plasma Temperature & Optical Emission (10 MK Edge Balmer-Alpha Magenta -> 150 MK Burning Core -> 3.5 MeV Alphas)"; unit = "MK"; lo = 10.0; mid = 150.0; hi = 350.0;
        grad = "linear-gradient(90deg,#1e1b4b,#7e22ce,#ec4899,#f472b6,#fde047,#ffffff)";
        break;
      case 132:
        title = "CIE 1931 Michel-Levy Photoelastic Retardance & Crystal Dispersion (0 nm Black -> 1st White/Red -> 2nd Cyan/Gold -> 4th Order)"; unit = "nm"; lo = 0.0; mid = 1300.0; hi = 2600.0;
        grad = "linear-gradient(90deg,#020617,#e2e8f0,#f59e0b,#dc2626,#4f46e5,#06b6d4,#22c55e,#eab308,#ec4899,#38bdf8)";
        break;
      case 133:
        title = "Navier-Stokes Dual-Laser LIF Dye Concentration & Signed Vorticity omega_z (Fluorescein Cyan <-> Mixing Core <-> Rhodamine Magenta/Amber)"; unit = "1/s"; lo = -1.5; mid = 0.0; hi = 1.5;
        grad = "linear-gradient(90deg,#0284c7,#06b6d4,#0f172a,#f8fafc,#f59e0b,#ec4899)";
        break;
      case 134:
        title = "LIGO Quadrupole Spacetime Strain h_+ & Curvature Well (-h_+ Violet Trough <-> Flat Spacetime <-> +h_+ Cyan Crest <-> Horizon Gold)"; unit = "10^-21"; lo = -1.5; mid = 0.0; hi = 1.5;
        grad = "linear-gradient(90deg,#c026d3,#4f46e5,#020617,#06b6d4,#38bdf8,#f59e0b)";
        break;
      case 135:
        title = "Ultrasonic Acoustic Pressure Field |P| & Gor'kov Trap Potential (Deep Trough Cobalt <-> Antinode White-Hot)"; unit = "Pa"; lo = 0.0; mid = 2100.0; hi = 4200.0;
        grad = "linear-gradient(90deg,#050f2e,#0b3f8f,#0ea5e9,#67e8f9,#f8fafc,#fde047)";
        break;
      case 136:
        title = "Ferroin BZ Redox State & Turing Morphogen Concentration (Fe2+ Crimson / Substrate <-> Fe3+ Cyan / Coral Ridge Gold)"; unit = "mol/L"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#450a18,#9d174d,#06b6d4,#10b981,#fbbf24,#f8fafc)";
        break;
      case 137:
        title = "CMS Sub-Detector Particle ID & Calorimeter Energy (Hadron Cyan/Gold | ECAL e+- Emerald | HCAL Jet Amber | Muon Crimson | MET Violet)"; unit = "GeV"; lo = 0.0; mid = 62.5; hi = 125.1;
        grad = "linear-gradient(90deg,#38bdf8,#10b981,#fbbf24,#f97316,#ff1e56,#d946ef)";
        break;
      case 138:
        title = "Origami Crease Strain & Metamaterial Poisson Regime (Auxetic Cobalt nu<0 | Miura PV Sapphire | Kresling Gold -> Snap Barrier Crimson)"; unit = "nu"; lo = -1.5; mid = 0.0; hi = 1.0;
        grad = "linear-gradient(90deg,#0284c7,#38bdf8,#eab308,#f97316,#ef4444)";
        break;
      case 139:
        title = "Seismic Interstory Drift Ratio & Crust Wavefield (LRB Emerald / Calm Cyan <-> Resonance Amber <-> Structural Yield Crimson)"; unit = "% IDR"; lo = 0.0; mid = 1.6; hi = 3.2;
        grad = "linear-gradient(90deg,#10b981,#38bdf8,#fbbf24,#f97316,#ef4444)";
        break;
      case 140:
        title = "24-Pendulum Initial Perturbation Index k * delta_theta_0 (Violet Pendulum #1 <-> Cyan <-> Gold <-> Crimson Pendulum #24)"; unit = "idx"; lo = 1.0; mid = 12.0; hi = 24.0;
        grad = "linear-gradient(90deg,#a855f7,#3b82f6,#06b6d4,#10b981,#facc15,#f43f5e)";
        break;
      case 141:
        title = "Maxwell FDTD Electric Field E_z & Optical Intensity <E^2> (-E_z Magenta <-> Void <-> +E_z Cyan <-> Focus Gold)"; unit = "V/m"; lo = -1.0; mid = 0.0; hi = 1.0;
        grad = "linear-gradient(90deg,#e11d48,#a21caf,#0f172a,#0284c7,#38bdf8,#fde047)";
        break;
      case 142:
        title = "Hypersonic Bow-Shock Plasma Temperature & PICA Ablation Glow (Char 1,200 K <-> Gold 5,000 K <-> Ionized Violet-White 11,800 K)"; unit = "K"; lo = 1200.0; mid = 6500.0; hi = 11800.0;
        grad = "linear-gradient(90deg,#450a0a,#dc2626,#f97316,#fde047,#e0e7ff,#a855f7)";
        break;
      case 143:
        title = "Galaxy N-Body Stellar Spectral Color & Tidal Shock (Amber Bulge | Sapphire Spiral Arms | Pink H-II Starburst | Cyan O-Stars)"; unit = "kpc"; lo = 0.0; mid = 30.0; hi = 62.0;
        grad = "linear-gradient(90deg,#fbbf24,#f97316,#ec4899,#a855f7,#38bdf8,#f8fafc)";
        break;
      case 144:
        title = "Qubit State Purity & Entanglement (Mixed Slate | Ground |0> Emerald | Excited |1> Crimson | Bell Entangled Magenta-Cyan)"; unit = "|r|"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#334155,#10b981,#fde047,#f43f5e,#d946ef,#22d3ee)";
        break;
      case 145:
        title = "Lens Shape Factor q & Spherical Aberration LSA (Best-Form Cyan <-> Biconvex Amber <-> Flat-First Crimson)"; unit = "mm LSA"; lo = -0.40; mid = 0.0; hi = 0.40;
        grad = "linear-gradient(90deg,#06b6d4,#38bdf8,#fbbf24,#fb923c,#ef4444)";
        break;
      case 146:
        title = "WTC Structural Steel Temperature & Thermal Softening (NIST NCSTAR 1-3D: 20 C Silver -> 500 C Amber -> 900 C Incandescent)"; unit = "deg C"; lo = 20.0; mid = 480.0; hi = 950.0;
        grad = "linear-gradient(90deg,#94a3b8,#cbd5e1,#f59e0b,#ea580c,#ef4444,#fef08a)";
        break;
      case 147:
        title = "Burning Paper Thermal & Char Front (Paper 20 C <-> Brown Stain 120 C <-> Black Char 400 C <-> Incandescent Flame 800 C)"; unit = "norm"; lo = 0.0; mid = 0.5; hi = 1.0;
        grad = "linear-gradient(90deg,#efeadb,#b3884a,#3b281d,#ff6612,#ffe89e)";
        break;
      default:
        title = "Plastic Strain"; unit = "eps_p"; lo = 0.0; mid = 0.45; hi = 0.95;
        grad = "linear-gradient(90deg,#388bfd,#58f0ff,#ff9f43,#f85149)";
        break;
    }
    char jbuf[320];
    std::snprintf(
        jbuf, sizeof(jbuf),
        "{\"title\":\"%s\",\"unit\":\"%s\",\"min\":%.1f,\"mid\":%.1f,\"max\":%.1f,\"gradient\":\"%s\"}",
        title, unit, lo, mid, hi, grad);
    return jbuf;
  }
};

Pe3DViewportApp g_app;

}  // namespace

extern "C" {

// Hook referenced by Progressive Engine's `library_fahrsim.js` back-button helper.
PE3D_EXPORT int fsx_back() { return 0; }

PE3D_EXPORT int pe3d_init(const char* canvas_id, int width, int height) {
  if (canvas_id == nullptr || width <= 0 || height <= 0) return 0;
  g_app.width = width;
  g_app.height = height;
  if (!fs::plat::gl::createContext(canvas_id, width, height)) return 0;
  if (!g_app.renderer.init()) return 0;
  g_app.renderer.setSize(width, height);
  ms::updateViewportPixelScale(height);
  g_app.gpu_renderer = fs::plat::gl::rendererName();
  g_app.rebuildAllScenes();
  g_app.ready = true;
  return 1;
}

PE3D_EXPORT void pe3d_resize(int width, int height) {
  if (!g_app.ready || width <= 0 || height <= 0) return;
  g_app.width = width;
  g_app.height = height;
  fs::plat::gl::resizeDrawingBuffer(width, height);
  g_app.renderer.setSize(width, height);
  ms::updateViewportPixelScale(height);
}

PE3D_EXPORT void pe3d_set_scene(int scene_index) {
  const int next = std::clamp(scene_index, 0, 147);
  if (next == 63 && g_app.active_scene != 63) {
    // Cinematic low-angle riverbank hero framing across the reflective river looking up at the bridge & mountains!
    g_app.orbit.target_yaw = 0.44;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 93 && g_app.active_scene != 93) {
    // Cinematic wide 3/4 forest corridor framing: detonation on left, DriveSim High+ trees sweeping right!
    g_app.orbit.target_yaw = 0.20;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 94 && g_app.active_scene != 94) {
    // Wide panoramic Industrial + Residential Quarter view: EAST (+X) on right -> WEST (-X) on left!
    g_app.orbit.target_yaw = 0.06;
    g_app.orbit.target_pitch = 0.28;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 95 && g_app.active_scene != 95) {
    // Iconic 3D Geological Cutaway + Surface Crater overview!
    g_app.orbit.target_yaw = 0.12;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 96 && g_app.active_scene != 96) {
    // Sweeping aerial helicopter overview of the 1.2 km rift valley!
    g_app.orbit.target_yaw = -0.38;
    g_app.orbit.target_pitch = 0.42;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 97 && g_app.active_scene != 97) {
    // High-speed ballistic laboratory 3/4 cutaway framing looking into the glowing hollowed bore!
    g_app.orbit.target_yaw = -0.28;
    g_app.orbit.target_pitch = 0.22;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 98 && g_app.active_scene != 98) {
    // Sunlit Front-3/4 Trackside ZOB Baunatal hero framing: oncoming DriveSim GLB front bumper + red/white Umlaufsperre + ZOB canopy!
    g_app.orbit.target_yaw = -2.42;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 99 && g_app.active_scene != 99) {
    // Sunlit Front-3/4 Baunatal Proving Street hero framing for PE 0.3.0 Unified DestructibleWorld3D!
    g_app.orbit.target_yaw = 0.92;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 100 && g_app.active_scene != 100) {
    // Sunlit 3/4 European rail-yard framing: full 42t pressurized rail tanker, fish-mouth breach, BLEVE fireball & catenary!
    g_app.orbit.target_yaw = -0.42;
    g_app.orbit.target_pitch = 0.19;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 101 && g_app.active_scene != 101) {
    // Sunlit 3/4 European rail corridor framing: 3-car consist, S54 buckling, catenary arc flash & station canopy!
    g_app.orbit.target_yaw = -0.48;
    g_app.orbit.target_pitch = 0.20;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 102 && g_app.active_scene != 102) {
    // Proving-ground ballistic range 3/4 framing: sloped armor fixture, live crater/bulge/bore & witness stack!
    g_app.orbit.target_yaw = -0.42;
    g_app.orbit.target_pitch = 0.16;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 103 && g_app.active_scene != 103) {
    // 3/4 Metallurgical Cutaway framing: collapsing copper liner, 32 jet segments, ERA flyer & cavity!
    g_app.orbit.target_yaw = 0.24;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 104 && g_app.active_scene != 104) {
    // Armored Crew Bay 3/4 framing: steel bulkhead, live 40x40 rubber spall liner pockets & 3 crew stations!
    g_app.orbit.target_yaw = 0.42;
    g_app.orbit.target_pitch = 0.16;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 105 && g_app.active_scene != 105) {
    // Aquarium 3/4 Cutaway framing: translucent fuel tank, water-hammer shock, cavitation bubble & rear wall blowout!
    g_app.orbit.target_yaw = 0.30;
    g_app.orbit.target_pitch = 0.15;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 106 && g_app.active_scene != 106) {
    // 3/4 Thermal Cutaway framing: arc-jet plasma cone, incandescent ablation crater & internal isotherm gradient!
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.28;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 107 && g_app.active_scene != 107) {
    // 3/4 Granular Sandbox framing: 44x44 Drucker-Prager crater, ejecta curtain & military sandbag fortification!
    g_app.orbit.target_yaw = 0.52;
    g_app.orbit.target_pitch = 0.42;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 108 && g_app.active_scene != 108) {
    // 1,000,000 FPS Macro 3/4 Shadowgraph framing: twin bullets, Mach cones & 360-deg molten splash corona!
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 109 && g_app.active_scene != 109) {
    // High-angle 3/4 Acoustic Cymatics bench framing: dark Chladni plate, 40,000 glowing white quartz sand grains & driver coil!
    g_app.orbit.target_yaw = 0.38;
    g_app.orbit.target_pitch = 0.72;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 110 && g_app.active_scene != 110) {
    // Metrology 3/4 framing for IPC Barrier Contact & Stick-Slip Friction Lab
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.28;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 111 && g_app.active_scene != 111) {
    // Studio 3/4 framing for Surface Tension, Worthington Crown, Oobleck & 65k-Photon Caustics
    g_app.orbit.target_yaw = 0.48;
    g_app.orbit.target_pitch = 0.42;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 112 && g_app.active_scene != 112) {
    // Left-side 3/4 glass ATX Mid-Tower CFD showcase framing
    g_app.orbit.target_yaw = 0.24;
    g_app.orbit.target_pitch = 0.16;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 113 && g_app.active_scene != 113) {
    // Chemistry macro 3/4 beaker showcase framing for 3D Salt Crystal Growth!
    g_app.orbit.target_yaw = 0.42;
    g_app.orbit.target_pitch = 0.34;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 114 && g_app.active_scene != 114) {
    // Wide 3/4 industrial pavilion framing for 2-Way Fire & Eurocode 3 Collapse!
    g_app.orbit.target_yaw = 0.36;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 115 && g_app.active_scene != 115) {
    // Studio dual-rig framing for Ferrofluid Rosensweig Spikes + Lenz Triple-Tube Race!
    g_app.orbit.target_yaw = 0.14;
    g_app.orbit.target_pitch = 0.32;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 116 && g_app.active_scene != 116) {
    // Intimate 3/4 campfire hearth framing for Long-Term Wood Combustion!
    g_app.orbit.target_yaw = 0.44;
    g_app.orbit.target_pitch = 0.36;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 117 && g_app.active_scene != 117) {
    // Aerodynamics 3/4 chamber framing for 3D Air-Mass & Volumetric Smoke CFD!
    g_app.orbit.target_yaw = 0.30;
    g_app.orbit.target_pitch = 0.22;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 118 && g_app.active_scene != 118) {
    // Drone 3/4 volcanic flank framing for 3D Lava Flow & Ocean Quench!
    g_app.orbit.target_yaw = 0.36;
    g_app.orbit.target_pitch = 0.46;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 119 && g_app.active_scene != 119) {
    // Macro studio 3/4 framing for Liquid Metals (Mercury, Gallium, Golden Cesium & Field's Metal)!
    g_app.orbit.target_yaw = 0.32;
    g_app.orbit.target_pitch = 0.48;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 120 && g_app.active_scene != 120) {
    // SOTA 3/4 Solar Observatory framing for Bipolar Sunspots & 3D Coronal Magnetic Loops!
    g_app.orbit.target_yaw = 0.26;
    g_app.orbit.target_pitch = 0.42;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 121 && g_app.active_scene != 121) {
    // Tactical 3/4 range framing looking directly at the M249 SAW, glowing barrel & suppressor!
    g_app.orbit.target_yaw = 0.38;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 122 && g_app.active_scene != 122) {
    // 3/4 precision optical cutaway framing for 7P Gullwing, Tetraprism & spectral rays!
    g_app.orbit.target_yaw = 0.30;
    g_app.orbit.target_pitch = 0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 123 && g_app.active_scene != 123) {
    // Crisp Schlieren optical wind-tunnel hero angle with subtle 3D model relief!
    g_app.orbit.target_yaw = 0.08;
    g_app.orbit.target_pitch = 0.03;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 124 && g_app.active_scene != 124) {
    // Iconic Bert Hickman dark-gallery 3/4 corner framing of the crystal PMMA cube & 3D Lichtenberg tree!
    g_app.orbit.target_yaw = 0.66;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 125 && g_app.active_scene != 125) {
    // Dark-velvet optical macro studio framing of iridescent soap bubble & Plateau double-bubble!
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 126 && g_app.active_scene != 126) {
    // Iconic Interstellar Gargantua 80-deg inclination framing (10 deg above equatorial accretion disk!)
    g_app.orbit.target_yaw = 0.0;
    g_app.orbit.target_pitch = 0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 127 && g_app.active_scene != 127) {
    // 3/4 Quantum Optics Bench framing showing wavepacket, gold double-slit wall & emerald phosphor screen!
    g_app.orbit.target_yaw = 0.22;
    g_app.orbit.target_pitch = 0.56;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 128 && g_app.active_scene != 128) {
    // 3/4 Acoustic Quartz Levitation Flask & Twin PZT Transducers Star-in-a-Jar hero angle!
    g_app.orbit.target_yaw = 0.30;
    g_app.orbit.target_pitch = 0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 129 && g_app.active_scene != 129) {
    // Sweeping 3/4 view of the gleaming 3D Neodymium Mobius Track & frosted 77 K YBCO puck!
    g_app.orbit.target_yaw = 0.42;
    g_app.orbit.target_pitch = 0.36;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 130 && g_app.active_scene != 130) {
    // Low arctic fjord waterline gazing north (+10 deg upward) at snow peaks, lake reflections & volumetric aurora!
    g_app.orbit.target_yaw = 0.0;
    g_app.orbit.target_pitch = -0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 131 && g_app.active_scene != 131) {
    // Iconic 3/4 view looking directly into the 270-deg cutaway of the ITER/SPARC Tokamak & burning D-T plasma!
    g_app.orbit.target_yaw = 0.64;
    g_app.orbit.target_pitch = 0.42;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 132 && g_app.active_scene != 132) {
    // Crisp straight-on Polariscope optical axis view of the Brazilian Disk Michel-Levy rainbow stress fringes!
    g_app.orbit.target_yaw = 0.0;
    g_app.orbit.target_pitch = 0.04;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 133 && g_app.active_scene != 133) {
    // 3/4 Optical Flume Hero showing Nd:YAG laser sheet & 3D vorticity-sculpted LIF billows!
    g_app.orbit.target_yaw = 0.21;
    g_app.orbit.target_pitch = 0.08;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 134 && g_app.active_scene != 134) {
    // 3/4 Relativistic Spacetime Curvature Hero showing twin black holes & quadrupole spiral waves!
    g_app.orbit.target_yaw = 0.62;
    g_app.orbit.target_pitch = 0.56;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 135 && g_app.active_scene != 135) {
    // 3/4 Holographic Acoustic Bench: transducer array, pressure relief sheet & levitating beads.
    g_app.orbit.target_yaw = 0.52;
    g_app.orbit.target_pitch = 0.40;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 136 && g_app.active_scene != 136) {
    // 3/4 Borosilicate Petri Dish Hero showing BZ Ferroin spirals & 3D Turing coral ridges!
    g_app.orbit.target_yaw = 0.54;
    g_app.orbit.target_pitch = 0.78;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 137 && g_app.active_scene != 137) {
    // 3/4 CERN CMS Architectural Cutaway Hero looking straight inside the 3.8 T Solenoid!
    g_app.orbit.target_yaw = 0.72;
    g_app.orbit.target_pitch = 0.36;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 138 && g_app.active_scene != 138) {
    // 3/4 NASA Miura-Ori Space Solar Array & Auxetic Metamaterial Hero!
    g_app.orbit.target_yaw = 0.66;
    g_app.orbit.target_pitch = 0.48;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 139 && g_app.active_scene != 139) {
    // 3/4 Twin 12-Story Seismic Skyscraper Hero (Bare vs Taipei-101 660-Ton Golden TMD)!
    g_app.orbit.target_yaw = 0.42;
    g_app.orbit.target_pitch = 0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 140 && g_app.active_scene != 140) {
    // 3/4 24-Pendulum Chaotic Butterfly Spectral Sculpture Hero!
    g_app.orbit.target_yaw = 0.68;
    g_app.orbit.target_pitch = 0.18;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 141 && g_app.active_scene != 141) {
    // 3/4 Transformation-Optics Invisibility Cloak & Veselago Superlens Bench Hero!
    g_app.orbit.target_yaw = 0.46;
    g_app.orbit.target_pitch = 0.68;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 142 && g_app.active_scene != 142) {
    // 3/4 Orbital Hypersonic Reentry Hero facing the blazing heat shield & Billig bow shock!
    g_app.orbit.target_yaw = -0.58;
    g_app.orbit.target_pitch = 0.28;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 143 && g_app.active_scene != 143) {
    // 3/4 Cosmic Hero framing both colliding spiral galaxies & sweeping Toomre tidal tails!
    g_app.orbit.target_yaw = 0.66;
    g_app.orbit.target_pitch = 0.58;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 144 && g_app.active_scene != 144) {
    // 3/4 Twin Bloch Sphere Quantum Computing Hero!
    g_app.orbit.target_yaw = 0.50;
    g_app.orbit.target_pitch = 0.36;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 145 && g_app.active_scene != 145) {
    // 3/4 cutaway hero on the singlet with the meridional ray fan streaming left-to-right along +X.
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.20;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 146 && g_app.active_scene != 146) {
    // Sweeping 3/4 Lower Manhattan Twin Towers hero cleanly framing both towers side-by-side!
    const bool north_hit = (!g_app.wtc_sim || g_app.wtc_sim->config().tower_id == ms::WtcTowerId::Wtc1North);
    g_app.orbit.target_yaw = north_hit ? 2.52 : -0.58;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  } else if (next == 147 && g_app.active_scene != 147) {
    // Studio 3/4 macro tabletop hero on the burning photo print against dark-teal wall!
    g_app.orbit.target_yaw = 0.34;
    g_app.orbit.target_pitch = 0.14;
    g_app.orbit.target_zoom = 1.0;
  }
  g_app.active_scene = next;
}

PE3D_EXPORT void pe3d_set_quad_view(int enabled) {
  g_app.visual.cad_quad_view = (enabled != 0);
}

PE3D_EXPORT void pe3d_set_probe_mode(int mode) {
  g_app.probe_mode = std::clamp(mode, 0, 3);
}

PE3D_EXPORT void pe3d_clear_probes() {
  g_app.virtual_probes.clear();
  g_app.last_probes_json = "[]";
}

PE3D_EXPORT const char* pe3d_get_probes_json() {
  std::string out = "[";
  for (std::size_t i = 0; i < g_app.virtual_probes.size(); ++i) {
    const auto& p = g_app.virtual_probes[i];
    char b[180];
    std::snprintf(b, sizeof(b), "%s{\"kind\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"val\":%.2f,\"unit\":\"%s\"}",
                  i > 0 ? "," : "", p.kind.c_str(), p.x, p.y, p.z, p.reading, p.unit.c_str());
    out += b;
  }
  out += "]";
  g_app.last_probes_json = out;
  return g_app.last_probes_json.c_str();
}

PE3D_EXPORT void pe3d_set_camera_mode(int mode) {
  g_app.visual.camera_mode = std::clamp(mode, 0, 4);
  g_app.orbit.cam_mode = std::clamp(mode, 0, 3);
}

PE3D_EXPORT void pe3d_set_time_scale(double scale) {
  g_app.visual.time_scale = std::clamp(scale, 0.001, 4.0);
}

PE3D_EXPORT void pe3d_set_bloom_ao(double bloom_strength, double ao_strength) {
  g_app.visual.bloom_strength = std::clamp(bloom_strength, 0.0, 1.2);
  g_app.visual.ao_strength = std::clamp(ao_strength, 0.0, 1.5);
}

PE3D_EXPORT void pe3d_pan(double dx, double dy) {
  g_app.orbit.pan_x = std::clamp(g_app.orbit.pan_x + dx, -3.5, 3.5);
  g_app.orbit.pan_z = std::clamp(g_app.orbit.pan_z + dy, -3.5, 3.5);
}

PE3D_EXPORT void pe3d_set_clip_plane(int axis, double pos, int invert) {
  g_app.visual.clip_axis = std::clamp(axis, 0, 3);
  g_app.visual.clip_pos = std::clamp(pos, -1.0, 1.0);
  g_app.visual.clip_invert = (invert != 0);
}

PE3D_EXPORT void pe3d_set_render_quality_v2(
    int bloom_on,
    int gi_ultra_on,
    int shadows_on,
    int studio_theme,
    int debug_mode,
    double exposure,
    int turntable_on,
    int smooth_iso) {
  g_app.visual.bloom_enabled = (bloom_on != 0);
  g_app.visual.gi_ultra_enabled = (gi_ultra_on != 0);
  g_app.visual.shadows_enabled = (shadows_on != 0);
  g_app.visual.turntable_enabled = (turntable_on != 0);
  g_app.visual.smooth_isosurface = (smooth_iso != 0);
  g_app.visual.theme = (studio_theme == 1)
      ? ms::PeStudioTheme::DaylightStudio
      : (studio_theme == 2 ? ms::PeStudioTheme::BlueprintCad : ms::PeStudioTheme::DarkroomLab);
  g_app.visual.debug_mode = std::clamp(debug_mode, 0, 13);
  g_app.visual.exposure = std::clamp(exposure, 0.6, 2.0);
}

PE3D_EXPORT const char* pe3d_colorbar_json() {
  g_app.last_colorbar_json = g_app.buildColorbarJson();
  return g_app.last_colorbar_json.c_str();
}

PE3D_EXPORT const char* pe3d_export_vtk() {
  g_app.last_export_buf.clear();
  if (g_app.active_scene == 14 && g_app.fem3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportFem3D(*g_app.fem3d_sim);
  } else if (g_app.active_scene == 15 && g_app.mpm3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportMpm3D(*g_app.mpm3d_sim);
  } else if (g_app.active_scene == 20 && g_app.builder_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportBuilder3D(*g_app.builder_sim);
  } else if (g_app.active_scene == 21 && g_app.water3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportFluid3D(*g_app.water3d_sim);
  } else if (g_app.active_scene == 22 && g_app.blast3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportBlast3D(*g_app.blast3d_sim);
  } else if (g_app.active_scene == 23 && g_app.assembly_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportAssembly3D(*g_app.assembly_sim);
  } else if (g_app.active_scene == 24 && g_app.cohesive_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportCohesiveFracture3D(*g_app.cohesive_sim);
  } else if (g_app.active_scene == 25 && g_app.tet10_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportTet10Contact3D(*g_app.tet10_sim);
  } else if (g_app.active_scene == 26 && g_app.bal2_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportHeFrag3D(*g_app.bal2_sim);
  } else if (g_app.active_scene == 34) {
    if (!g_app.cad_tet_sim) g_app.rebuildCadTet();
    if (g_app.cad_tet_sim) g_app.last_export_buf = g_app.cad_tet_sim->exportTetVtk();
  } else if (g_app.fem3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportFem3D(*g_app.fem3d_sim);
  }
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT const char* pe3d_export_csv() {
  g_app.last_export_buf.clear();
  if (g_app.active_scene == 50 && g_app.sbx_sim) {
    g_app.last_export_buf = g_app.sbx_sim->exportSensorsCsv();
  } else if (g_app.active_scene == 20 && g_app.builder_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportBuilder3DCsv(*g_app.builder_sim);
  } else if (g_app.fem3d_sim) {
    g_app.last_export_buf = ms::VtkExporter::exportFem3DCsv(*g_app.fem3d_sim);
  }
  return g_app.last_export_buf.c_str();
}

// --- Scene 20: Interactive 3D World & Structure Builder (`pe_worldedit`) C-API ---
PE3D_EXPORT void pe3d_builder_load_template(const char* template_id) {
  if (template_id != nullptr) g_app.builder_template = template_id;
  if (g_app.ready) g_app.rebuildBuilder();
}

PE3D_EXPORT const char* pe3d_builder_add(
    const char* kind,
    const char* mat_id,
    double x, double y, double z,
    double sx, double sy, double sz) {
  if (!g_app.builder_sim) g_app.rebuildBuilder();
  g_app.builder_selected_id = g_app.builder_sim->addElement(
      kind ? kind : "brick", mat_id ? mat_id : "concrete_c30_37", x, y, z, sx, sy, sz, 0.0, true);
  if (g_app.ready) g_app.rebuildBuilderPeOnly();
  return g_app.builder_selected_id.c_str();
}

PE3D_EXPORT int pe3d_builder_remove_selected() {
  if (!g_app.builder_sim || g_app.builder_selected_id.empty()) return 0;
  const bool ok = g_app.builder_sim->removeElement(g_app.builder_selected_id);
  g_app.builder_selected_id.clear();
  if (ok && g_app.ready) g_app.rebuildBuilderPeOnly();
  return ok ? 1 : 0;
}

PE3D_EXPORT int pe3d_builder_transform_selected(double dx, double dy, double dz, double dyaw, double scale_fac) {
  if (!g_app.builder_sim || g_app.builder_selected_id.empty()) return 0;
  bool ok = false;
  if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6 || std::abs(dz) > 1e-6) {
    ok = g_app.builder_sim->offsetElement(g_app.builder_selected_id, dx, dy, dz) || ok;
  }
  if (std::abs(dyaw) > 1e-6) {
    ok = g_app.builder_sim->rotateElement(g_app.builder_selected_id, dyaw) || ok;
  }
  if (scale_fac > 0.1 && std::abs(scale_fac - 1.0) > 1e-4) {
    ok = g_app.builder_sim->scaleElement(g_app.builder_selected_id, scale_fac) || ok;
  }
  if (ok && g_app.ready) g_app.rebuildBuilderPeOnly();
  return ok ? 1 : 0;
}

PE3D_EXPORT int pe3d_builder_undo() {
  if (!g_app.builder_sim || !g_app.builder_sim->undo()) return 0;
  if (g_app.ready) g_app.rebuildBuilderPeOnly();
  return 1;
}

PE3D_EXPORT int pe3d_builder_redo() {
  if (!g_app.builder_sim || !g_app.builder_sim->redo()) return 0;
  if (g_app.ready) g_app.rebuildBuilderPeOnly();
  return 1;
}

PE3D_EXPORT void pe3d_builder_set_loads(double load_kpa, double seismic_g, double snap_grid, int run_sim) {
  g_app.builder_load_kpa = std::clamp(load_kpa, 0.0, 400.0);
  g_app.builder_seismic_g = std::clamp(seismic_g, 0.0, 20.0);
  g_app.builder_sim_running = (run_sim != 0);
  if (g_app.builder_sim) {
    g_app.builder_sim->setSnapGrid(snap_grid);
    g_app.builder_sim->setLoads(g_app.builder_load_kpa, g_app.builder_seismic_g);
    if (!g_app.builder_sim_running) g_app.builder_sim->resetSimulationState();
  }
}

PE3D_EXPORT const char* pe3d_builder_export_patch() {
  g_app.last_export_buf = g_app.builder_sim ? g_app.builder_sim->exportPatchJson() : "{}";
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT int pe3d_builder_import_patch(const char* patch_json) {
  if (!patch_json || !g_app.builder_sim) return 0;
  if (!g_app.builder_sim->importPatchJson(patch_json)) return 0;
  if (g_app.ready) g_app.rebuildBuilderPeOnly();
  return 1;
}

PE3D_EXPORT const char* pe3d_builder_status_json() {
  if (!g_app.builder_sim) return "{}";
  const auto& s = g_app.builder_sim->lastSummary();
  char buf[320];
  std::snprintf(
      buf, sizeof(buf),
      "{\"count\":%d,\"mass_kg\":%.0f,\"min_sf\":%.2f,\"peak_mpa\":%.2f,\"failed\":%d,\"can_undo\":%s,\"can_redo\":%s,\"selected\":\"%s\"}",
      s.element_count, s.total_mass_kg, s.min_safety_factor, s.peak_stress_mpa, s.failed_count,
      s.can_undo ? "true" : "false", s.can_redo ? "true" : "false", g_app.builder_selected_id.c_str());
  g_app.last_builder_status_json = buf;
  return g_app.last_builder_status_json.c_str();
}

// --- Scene 21: 3D Water / Ice / Steam Hydrodynamics ---
PE3D_EXPORT void pe3d_set_water3d_params(const char* preset_id, double base_temp_k) {
  if (preset_id != nullptr) g_app.water3d_preset = preset_id;
  g_app.water3d_base_temp_k = std::clamp(base_temp_k, 180.0, 650.0);
  if (g_app.ready) g_app.rebuildWater3D();
}

// --- Scene 22: Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Combustion ---
PE3D_EXPORT void pe3d_set_blast3d_params(const char* preset_id, double tnt_kg, double wall_str) {
  if (preset_id != nullptr) g_app.blast3d_preset = preset_id;
  g_app.blast3d_tnt_kg = std::clamp(tnt_kg, 1.0, 5000.0);
  g_app.blast3d_wall_str = std::clamp(wall_str, 0.2, 5.0);
  if (g_app.ready) g_app.rebuildBlast3D();
}

PE3D_EXPORT void pe3d_set_atom_md3d_params(const char* potential_id, double temp_k, int pre_notched) {
  if (potential_id != nullptr) g_app.atom_pot = potential_id;
  g_app.atom_temp_k = std::clamp(temp_k, 50.0, 1800.0);
  g_app.atom_notched = (pre_notched != 0);
  if (g_app.ready) g_app.rebuildAtomMd3D();
}

PE3D_EXPORT void pe3d_set_cpfem3d_params(const char* potential_id, double strain_xx) {
  if (potential_id != nullptr) g_app.cpfem_pot = potential_id;
  g_app.cpfem_strain = std::clamp(strain_xx, 0.005, 0.12);
  if (g_app.ready) g_app.rebuildFftCpfem3D();
}

PE3D_EXPORT void pe3d_set_blast_fsi_params(const char* preset_id, double tnt_kg, double wall_strength) {
  if (preset_id != nullptr) g_app.blast_preset = preset_id;
  g_app.blast_tnt_kg = std::clamp(tnt_kg, 0.5, 2000.0);
  g_app.blast_wall_str = std::clamp(wall_strength, 0.2, 5.0);
  if (g_app.ready) g_app.rebuildBlastFsi();
}

PE3D_EXPORT void pe3d_set_maxwell3d_params(
    const char* preset_id,
    double current_ka,
    double freq_khz,
    double guide_bz_mt) {
  if (preset_id != nullptr) g_app.maxwell_preset = preset_id;
  g_app.maxwell_current_ka = std::clamp(current_ka, 1.0, 2000.0);
  g_app.maxwell_freq_khz = std::clamp(freq_khz, 1.0, 400.0);
  g_app.maxwell_bz_mt = std::clamp(guide_bz_mt, 0.0, 250.0);
  if (g_app.ready) g_app.rebuildMaxwell3D();
}

PE3D_EXPORT void pe3d_set_fem3d_params(
    const char* material_id,
    const char* preset_id,
    double load_n,
    int enable_pf,
    double disp_exag) {
  if (material_id != nullptr) g_app.fem3d_mat_id = material_id;
  if (preset_id != nullptr) g_app.fem3d_preset = preset_id;
  g_app.fem3d_load_n = std::clamp(load_n, 200.0, 400000.0);
  g_app.fem3d_enable_pf = (enable_pf != 0);
  g_app.fem3d_disp_exag = std::clamp(disp_exag, 1.0, 40.0);
  if (g_app.ready) g_app.rebuildFem3D();
}

PE3D_EXPORT int pe3d_load_fem3d_mesh(
    const char* material_id,
    const char* mesh_bytes,
    int byte_len,
    double load_n,
    int enable_pf) {
  if (material_id != nullptr) g_app.fem3d_mat_id = material_id;
  g_app.fem3d_load_n = std::clamp(load_n, 200.0, 400000.0);
  g_app.fem3d_enable_pf = (enable_pf != 0);
  if (!g_app.ready) return 0;
  return g_app.loadFem3DCustomMesh(mesh_bytes, byte_len) ? 1 : 0;
}

PE3D_EXPORT void pe3d_set_mpm3d_params(
    const char* preset_id,
    double impact_vel_m_s,
    double obliquity_deg) {
  if (preset_id != nullptr) g_app.mpm3d_preset = preset_id;
  g_app.mpm3d_vel_m_s = std::clamp(impact_vel_m_s, 150.0, 2400.0);
  g_app.mpm3d_obliq_deg = std::clamp(obliquity_deg, 0.0, 65.0);
  if (g_app.ready) g_app.rebuildMpm3D();
}

PE3D_EXPORT void pe3d_set_arch3d_params(const char* preset_id, double load_kpa, double seismic_g) {
  const std::string next_preset = (preset_id != nullptr) ? std::string(preset_id) : "multi_story";
  const bool preset_changed = (next_preset != g_app.arch3d_preset);
  g_app.arch3d_preset = next_preset;
  g_app.arch3d_load_kpa = std::clamp(load_kpa, 0.0, 250.0);
  g_app.arch3d_seismic_g = std::clamp(seismic_g, 0.0, 18.0);
  if (!g_app.ready) return;
  if (preset_changed || !g_app.arch3d_sim) {
    g_app.rebuildArch3D();
  } else {
    g_app.arch3d_sim->setLiveLoadKpa(g_app.arch3d_load_kpa);
    g_app.arch3d_sim->setSeismicAccelMS2(g_app.arch3d_seismic_g);
  }
}

PE3D_EXPORT void pe3d_set_cnc3d_params(
    const char* material_id,
    const char* preset_id,
    double speed_m_min,
    double depth_mm) {
  if (material_id != nullptr) g_app.cnc3d_mat_id = material_id;
  if (preset_id != nullptr) g_app.cnc3d_preset = preset_id;
  g_app.cnc3d_speed_m_s = std::max(0.5, speed_m_min / 60.0);
  g_app.cnc3d_depth_mm = std::clamp(depth_mm, 1.5, 16.0);
  if (g_app.ready) g_app.rebuildCnc3D();
}

PE3D_EXPORT void pe3d_set_press_params(const char* material_id, double tonnage_t, double speed_mm_s) {
  if (material_id != nullptr) g_app.press_mat_id = material_id;
  g_app.press_cfg.max_force_n = std::clamp(tonnage_t, 5.0, 2000.0) * 9806.65;
  g_app.press_cfg.platen_speed_m_s = std::clamp(speed_mm_s, 1.0, 150.0) * 1e-3;
  if (g_app.ready) g_app.rebuildPress();
}

PE3D_EXPORT void pe3d_set_hpdc_params(
    double pressure_mpa,
    double pour_temp_c,
    double mold_temp_c,
    double wall_mm) {
  g_app.hpdc_spec.injection_pressure_pa = std::clamp(pressure_mpa, 10.0, 200.0) * 1e6;
  g_app.hpdc_spec.pour_temp_k = std::clamp(pour_temp_c, 600.0, 800.0) + 273.15;
  g_app.hpdc_spec.mold_initial_temp_k = std::clamp(mold_temp_c, 80.0, 380.0) + 273.15;
  g_app.hpdc_spec.wall_thickness_m = std::clamp(wall_mm, 1.5, 20.0) * 1e-3;
  if (g_app.ready) g_app.rebuildHpdc();
}

PE3D_EXPORT void pe3d_set_mpm_ballistics_params(
    const char* preset_id,
    double impact_vel_m_s,
    double obliquity_deg) {
  if (preset_id != nullptr) g_app.mpm_bal_preset = preset_id;
  g_app.mpm_bal_vel = std::clamp(impact_vel_m_s, 200.0, 2400.0);
  g_app.mpm_bal_obliq = std::clamp(obliquity_deg, 0.0, 75.0);
  if (g_app.ready) g_app.rebuildMpmBallistics();
}

PE3D_EXPORT const char* pe3d_inspect_last() {
  return g_app.last_inspect_info.c_str();
}

PE3D_EXPORT void pe3d_set_masonry_params(double top_load_mpa, double lateral_g) {
  g_app.masonry_top_load_mpa = std::max(0.0, top_load_mpa);
  g_app.masonry_lateral_g = std::max(0.0, lateral_g);
  if (g_app.ready && g_app.masonry_sim) {
    g_app.masonry_sim->setTopSurchargePa(g_app.masonry_top_load_mpa * 1.0e6);
    g_app.masonry_sim->setLateralAccelMS2(g_app.masonry_lateral_g);
  }
}

PE3D_EXPORT void pe3d_set_ballistics_params(
    const char* proj_id,
    const char* armor_id,
    double range_m,
    double obliquity_deg) {
  if (proj_id != nullptr) g_app.bal_proj_id = proj_id;
  if (armor_id != nullptr) g_app.bal_armor_id = armor_id;
  g_app.bal_range_m = std::clamp(range_m, 10.0, 5000.0);
  g_app.bal_obliq_deg = std::clamp(obliquity_deg, 0.0, 85.0);
  if (g_app.ready) g_app.rebuildBallistics();
}

PE3D_EXPORT void pe3d_set_drivetrain_params(
    double torque_nm,
    double rpm,
    double friction_mu,
    double module_mm) {
  g_app.gear_spec.input_torque_nm = std::clamp(torque_nm, 20.0, 5000.0);
  g_app.gear_spec.input_rpm = std::clamp(rpm, 100.0, 10000.0);
  g_app.gear_spec.friction_coeff = std::clamp(friction_mu, 0.01, 0.50);
  g_app.gear_spec.module_m = std::clamp(module_mm, 1.5, 12.0) * 1e-3;
  if (g_app.ready) g_app.rebuildDrivetrain();
}

PE3D_EXPORT void pe3d_set_crt_params(
    double anode_kv,
    double cathode_k,
    double by_mt,
    double bx_mt,
    int auto_raster) {
  g_app.crt_anode_kv = anode_kv;
  g_app.crt_cathode_k = cathode_k;
  g_app.crt_by_mt = by_mt;
  g_app.crt_bx_mt = bx_mt;
  g_app.crt_auto_raster = (auto_raster != 0);
  if (g_app.ready && !g_app.crt_auto_raster) {
    g_app.rebuildCrt(g_app.crt_bx_mt * 1e-3, g_app.crt_by_mt * 1e-3);
  }
}

PE3D_EXPORT void pe3d_set_crt_magnet(int enabled, double x_m, double y_m, double moment_am2) {
  g_app.crt_magnet.enabled = (enabled != 0);
  g_app.crt_magnet.x_m = std::clamp(x_m, -0.26, 0.26);
  g_app.crt_magnet.y_m = std::clamp(y_m, -0.20, 0.20);
  g_app.crt_magnet.moment_z_am2 = std::clamp(moment_am2, -25.0, 25.0);
  if (g_app.ready && !g_app.crt_auto_raster) {
    g_app.rebuildCrt(g_app.crt_bx_mt * 1e-3, g_app.crt_by_mt * 1e-3);
  }
}

PE3D_EXPORT void pe3d_set_fem_params(
    const char* material_id,
    double span_m,
    double thick_mm,
    double load_kpa) {
  if (material_id != nullptr) g_app.fem_mat_id = material_id;
  g_app.fem_span_m = span_m;
  g_app.fem_thick_mm = thick_mm;
  g_app.fem_load_kpa = load_kpa;
  if (g_app.ready) g_app.rebuildFem();
}

PE3D_EXPORT void pe3d_set_laser_params(double power_w, double scan_speed_mm_s) {
  g_app.laser_power_w = power_w;
  g_app.laser_scan_mm_s = scan_speed_mm_s;
  if (g_app.ready) g_app.rebuildLaser();
}

PE3D_EXPORT void pe3d_set_mpm_taylor_params(double impact_speed_m_s) {
  g_app.mpm_impact_speed = impact_speed_m_s;
  if (g_app.ready) g_app.rebuildMpmTaylor();
}

PE3D_EXPORT void pe3d_set_rc_slab_params(double load_kpa) {
  g_app.rc_load_kpa = load_kpa;
  if (g_app.ready) g_app.rebuildRcSlab();
}

PE3D_EXPORT void pe3d_set_milling_params(
    const char* material_id,
    double speed_m_min,
    double depth_mm,
    int tool_mode) {
  if (material_id != nullptr) g_app.cut_mat_id = material_id;
  g_app.cut_speed_m_s = std::max(0.5, speed_m_min / 60.0);
  g_app.cut_depth_mm = std::clamp(depth_mm, 0.8, 3.5);
  g_app.cut_tool_mode = (tool_mode == 1) ? 1 : 0;
  if (g_app.ready) g_app.rebuildMpmCutting();
}

PE3D_EXPORT void pe3d_set_cutting_material(const char* material_id) {
  if (material_id != nullptr) g_app.cut_mat_id = material_id;
  if (g_app.ready) g_app.rebuildMpmCutting();
}

PE3D_EXPORT void pe3d_orbit(double delta_yaw, double delta_pitch, double zoom_mul) {
  g_app.orbit.target_yaw += delta_yaw;
  g_app.orbit.target_pitch = std::clamp(g_app.orbit.target_pitch + delta_pitch, -1.2, 1.35);
  if (zoom_mul > 0.0) {
    g_app.orbit.target_zoom = std::clamp(g_app.orbit.target_zoom * zoom_mul, 0.35, 3.0);
  }
}

PE3D_EXPORT void pe3d_set_render_quality(
    int bloom_on,
    int shadows_on,
    int studio_theme,
    int debug_mode,
    double exposure,
    int turntable_on) {
  g_app.visual.bloom_enabled = (bloom_on != 0);
  g_app.visual.shadows_enabled = (shadows_on != 0);
  g_app.visual.turntable_enabled = (turntable_on != 0);
  g_app.visual.theme = (studio_theme == 1)
      ? ms::PeStudioTheme::DaylightStudio
      : (studio_theme == 2 ? ms::PeStudioTheme::BlueprintCad : ms::PeStudioTheme::DarkroomLab);
  g_app.visual.debug_mode = std::clamp(debug_mode, 0, 13);
  g_app.visual.exposure = std::clamp(exposure, 0.6, 2.0);
}

PE3D_EXPORT const char* pe3d_render_stats() {
  return g_app.last_render_stats.c_str();
}

PE3D_EXPORT void pe3d_reset() {
  if (!g_app.ready) return;
  g_app.orbit = OrbitCamState{};
  g_app.rebuildAllScenes();
}

PE3D_EXPORT int pe3d_click(double ndc_x, double ndc_y) {
  return g_app.handleClick(ndc_x, ndc_y);
}

PE3D_EXPORT void pe3d_tick(double dt_s) {
  g_app.stepAndRender(dt_s);
}

PE3D_EXPORT const char* pe3d_renderer_name() {
  return g_app.gpu_renderer.c_str();
}

// --- Scene 23: Multi-Part 3D Assembly, Bolt/Weld Contacts & Solver Compiler ---
PE3D_EXPORT void pe3d_assembly_set_params(
    const char* preset_id,
    double load_kn,
    double bolt_scale,
    double weld_scale) {
  const std::string prev = g_app.assembly_preset;
  if (preset_id != nullptr && preset_id[0] != '\0') g_app.assembly_preset = preset_id;
  g_app.assembly_load_kn = std::clamp(load_kn, 1.0, 400.0);
  g_app.assembly_bolt_scale = std::clamp(bolt_scale, 0.1, 3.0);
  g_app.assembly_weld_scale = std::clamp(weld_scale, 0.25, 3.0);
  if (!g_app.ready) return;
  if (!g_app.assembly_sim || prev != g_app.assembly_preset) {
    g_app.rebuildAssembly();
  } else {
    g_app.assembly_sim->setBoltPreloadScale(g_app.assembly_bolt_scale);
    g_app.assembly_sim->setWeldThroatScale(g_app.assembly_weld_scale);
    if (g_app.assembly_preset == "armor_bolted_rig") {
      g_app.assembly_sim->setPrimaryLoad(g_app.assembly_load_kn * 1000.0, -4000.0, 0.0);
    } else {
      g_app.assembly_sim->setPrimaryLoad(0.0, -g_app.assembly_load_kn * 1000.0, 0.25 * g_app.assembly_load_kn * 1000.0);
    }
    g_app.rebuildAssemblyPeOnly();
  }
}

PE3D_EXPORT int pe3d_assembly_add_joint(const char* joint_kind) {
  if (!g_app.assembly_sim || g_app.assembly_sim->parts().size() < 2) return 0;
  const auto& pts = g_app.assembly_sim->parts();
  const auto kind = ms::parseAssemblyJointKind(joint_kind ? joint_kind : "bolted");
  const std::size_t n = pts.size();
  (void)g_app.assembly_sim->addJoint(
      pts[n - 2].id, pts[n - 1].id, kind,
      kind == ms::AssemblyJointKind::Bolted ? 4 : 0, 12.0,
      kind == ms::AssemblyJointKind::Welded ? 6.0 : 42000.0);
  (void)g_app.assembly_sim->evaluateContacts();
  if (g_app.ready) g_app.rebuildAssemblyPeOnly();
  return static_cast<int>(g_app.assembly_sim->joints().size());
}

PE3D_EXPORT int pe3d_assembly_attach_stl(const char* mat_id, const char* raw_bytes, int byte_len) {
  if (!g_app.assembly_sim || !raw_bytes || byte_len < 16) return 0;
  const auto& pts = g_app.assembly_sim->parts();
  const double ax = pts.empty() ? 0.14 : (pts.back().x + 0.08);
  const double ay = pts.empty() ? 0.14 : (pts.back().y + 0.05);
  const double az = pts.empty() ? 0.10 : pts.back().z;
  const std::string pid = g_app.assembly_sim->attachStlOrObjPart(
      "Custom CAD Part", mat_id ? mat_id : "steel_4340_drivetrain",
      std::string_view(raw_bytes, static_cast<std::size_t>(byte_len)), ax, ay, az, 0.12);
  if (pid.empty()) return 0;
  if (g_app.ready) g_app.rebuildAssemblyPeOnly();
  return static_cast<int>(g_app.assembly_sim->parts().size());
}

PE3D_EXPORT int pe3d_assembly_compile_fem3d() {
  if (!g_app.assembly_sim) return 0;
  auto fem = g_app.assembly_sim->compileAndSolveFem3D(11, true);
  if (!fem) return 0;
  g_app.fem3d_sim = std::move(fem);
  g_app.fem3d_pe = ms::buildImplicitFem3DPEScene(*g_app.fem3d_sim, g_app.fem3d_disp_exag);
  if (g_app.fem3d_pe.scene) ms::attachUniversalCadClipPatch(*g_app.fem3d_pe.scene);
  g_app.active_scene = 14;
  return static_cast<int>(g_app.fem3d_sim->elements().size());
}

PE3D_EXPORT int pe3d_assembly_compile_mpm3d(double impact_vel_m_s) {
  if (!g_app.assembly_sim) return 0;
  auto mpm = g_app.assembly_sim->compileToMpm3D(impact_vel_m_s, 0);
  if (!mpm) return 0;
  g_app.mpm3d_sim = std::move(mpm);
  g_app.mpm3d_pe = ms::buildMpm3DContinuumPEScene(*g_app.mpm3d_sim);
  if (g_app.mpm3d_pe.scene) ms::attachUniversalCadClipPatch(*g_app.mpm3d_pe.scene);
  g_app.active_scene = 15;
  return static_cast<int>(g_app.mpm3d_sim->particles().size());
}

PE3D_EXPORT const char* pe3d_assembly_export_json() {
  g_app.last_export_buf = g_app.assembly_sim ? g_app.assembly_sim->exportAssemblyJson() : "{}";
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT const char* pe3d_assembly_status_json() {
  if (!g_app.assembly_sim) return "{}";
  const auto& s = g_app.assembly_sim->lastSummary();
  char buf[360];
  std::snprintf(
      buf, sizeof(buf),
      "{\"parts\":%d,\"joints\":%d,\"slipped\":%d,\"failed\":%d,\"min_sf\":%.2f,\"peak_mpa\":%.1f,\"mass_kg\":%.2f,\"fem_elems\":%d,\"fem_mises\":%.1f,\"mpm_pts\":%d}",
      s.part_count, s.joint_count, s.slipped_joints, s.failed_joints,
      s.min_joint_sf, s.peak_joint_stress_mpa, s.total_mass_kg,
      s.fem_elements, s.fem_max_mises_mpa, s.mpm_particles);
  g_app.last_assembly_status_json = buf;
  return g_app.last_assembly_status_json.c_str();
}

// --- Scene 24: 3D Cohesive Zone / XFEM Fracture & Colliding 6-DOF Fragments ---
PE3D_EXPORT void pe3d_set_cohesive3d_params(
    const char* preset_id,
    double energy_scale,
    double friction_mu,
    double tough_scale) {
  if (preset_id != nullptr && preset_id[0] != '\0') g_app.cohesive_preset = preset_id;
  g_app.cohesive_energy_scale = std::clamp(energy_scale, 0.2, 3.0);
  g_app.cohesive_friction_mu = std::clamp(friction_mu, 0.05, 1.2);
  g_app.cohesive_tough_scale = std::clamp(tough_scale, 0.25, 3.0);
  if (g_app.ready) g_app.rebuildCohesive3D();
}

PE3D_EXPORT const char* pe3d_cohesive3d_status_json() {
  if (!g_app.cohesive_sim) return "{}";
  const auto& s = g_app.cohesive_sim->lastSummary();
  char buf[360];
  std::snprintf(
      buf, sizeof(buf),
      "{\"frags\":%d,\"broken\":%d,\"total_if\":%d,\"softening\":%d,\"detached\":%d,\"clusters\":%d,\"crack_cm2\":%.1f,\"floor_hits\":%d,\"shard_hits\":%d,\"max_v\":%.2f}",
      s.fragment_count, s.broken_interfaces, s.total_interfaces, s.softening_interfaces,
      s.detached_fragments, s.connected_clusters, s.crack_area_cm2,
      s.floor_contacts, s.shard_contacts, s.max_fragment_speed_m_s);
  g_app.last_cohesive_status_json = buf;
  return g_app.last_cohesive_status_json.c_str();
}

// --- Scene 25: Unstructured 3D Tet10 Contact FEM + Friction ---
PE3D_EXPORT void pe3d_set_tet10_params(const char* preset_id, double load_n, double mu, double interf_um) {
  if (preset_id && preset_id[0]) g_app.tet10_preset = preset_id;
  g_app.tet10_load_n = std::clamp(load_n, 500.0, 250000.0);
  g_app.tet10_mu = std::clamp(mu, 0.02, 0.90);
  g_app.tet10_interf_um = std::clamp(interf_um, 5.0, 180.0);
  if (g_app.ready) g_app.rebuildTet10();
}
PE3D_EXPORT const char* pe3d_tet10_status_json() {
  if (!g_app.tet10_sim) g_app.rebuildTet10();
  if (!g_app.tet10_sim) return "{}";
  const auto& s = g_app.tet10_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"nodes\":%d,\"tets\":%d,\"contacts\":%d,\"slip\":%d,\"peak_p\":%.1f,\"hertz\":%.1f,\"vm\":%.1f,\"sf\":%.2f,\"torque\":%.1f,\"sb\":%.2f}",
      s.node_count, s.tet10_count, s.active_contacts, s.slipping_contacts,
      s.peak_hertz_pressure_mpa, s.analytical_hertz_mpa, s.max_von_mises_mpa,
      s.min_safety_factor, s.slip_torque_capacity_nm, s.springback_angle_deg);
  g_app.last_tet10_status_json = buf;
  return g_app.last_tet10_status_json.c_str();
}

// --- Scene 26: Ballistics & Armor Lab 2.0 (HEAT Jet & HE-FRAG) ---
PE3D_EXPORT void pe3d_set_ballistics_v2_params(
    const char* mode_id, double caliber_mm, double cone_deg, double obliq_deg, int era_on) {
  if (mode_id && mode_id[0]) g_app.bal2_mode = mode_id;
  g_app.bal2_caliber_mm = std::clamp(caliber_mm, 30.0, 200.0);
  g_app.bal2_cone_deg = std::clamp(cone_deg, 15.0, 40.0);
  g_app.bal2_obliq_deg = std::clamp(obliq_deg, 0.0, 72.0);
  g_app.bal2_era_on = (era_on != 0);
  if (g_app.ready) g_app.rebuildBallisticsV2();
}
PE3D_EXPORT const char* pe3d_ballistics_v2_status_json() {
  if (!g_app.bal2_sim) return "{}";
  const auto& s = g_app.bal2_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"v_jet\":%.0f,\"pen_mm\":%.1f,\"los_mm\":%.1f,\"era_pct\":%.1f,\"gurney\":%.0f,\"mott_g\":%.2f,\"frags\":%d,\"perf\":%d,\"v50\":%.0f,\"breach\":%d}",
      s.jet_tip_vel_m_s, s.rha_penetration_mm, s.effective_los_mm, s.era_reduction_pct,
      s.gurney_vel_m_s, s.mott_mean_mass_g, s.fragment_count, s.fragments_perforated,
      s.v50_ballistic_limit_m_s, s.armor_perforated ? 1 : 0);
  g_app.last_bal2_status_json = buf;
  return g_app.last_bal2_status_json.c_str();
}

// --- Scene 27: Multiaxial Fatigue, Paris-Erdogan Crack, Creep & Corrosion ---
PE3D_EXPORT void pe3d_set_fatigue_params(
    const char* preset_id, double sigma_a, double mean_mpa, double temp_k, double years, double salinity) {
  if (preset_id && preset_id[0]) g_app.fat_preset = preset_id;
  g_app.fat_sigma_a = sigma_a;
  g_app.fat_mean = mean_mpa;
  g_app.fat_temp_k = temp_k;
  g_app.fat_years = years;
  g_app.fat_salinity = salinity;
  if (g_app.ready) g_app.rebuildFatigue();
}
PE3D_EXPORT const char* pe3d_fatigue_status_json() {
  if (!g_app.fat_sim) return "{}";
  const auto& s = g_app.fat_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"n_tot\":%.3e,\"n_prop\":%.3e,\"a_c\":%.2f,\"a_f\":%.2f,\"dk\":%.2f,\"lm_hr\":%.1f,\"corr_mm\":%.2f,\"sf\":%.2f,\"scc\":%d}",
      s.total_life_cycles, s.propagation_cycles, s.critical_crack_mm, s.final_crack_mm,
      s.initial_delta_k, s.larson_miller_hours, s.corrosion_loss_mm, s.degraded_sf, s.scc_active ? 1 : 0);
  g_app.last_fat_status_json = buf;
  return g_app.last_fat_status_json.c_str();
}

// --- Scene 28: Thin Shells, Cosserat Wire Ropes & 8-Ply CFRP Laminate ---
PE3D_EXPORT void pe3d_set_shells_params(const char* mode_id, double load_n, double twist_heat, int variant) {
  if (mode_id && mode_id[0]) g_app.shell_mode = mode_id;
  g_app.shell_load_n = load_n;
  g_app.shell_twist_heat = twist_heat;
  g_app.shell_variant = variant;
  if (g_app.ready) g_app.rebuildShells();
}
PE3D_EXPORT const char* pe3d_shells_status_json() {
  if (!g_app.shell_sim) return "{}";
  const auto& s = g_app.shell_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"torn\":%d,\"crease\":%.1f,\"char_pct\":%.1f,\"strands\":%d,\"broken\":%d,\"rope_kn\":%.2f,\"hf\":%.2f,\"hm\":%.2f,\"delam\":%.2f,\"failed_plies\":%d}",
      s.torn_edges, s.max_crease_deg, s.mean_char_pct, s.intact_strands, s.broken_strands,
      s.rope_peak_tension_kn, s.max_hashin_fiber, s.max_hashin_matrix, s.max_delamination, s.failed_plies);
  g_app.last_shell_status_json = buf;
  return g_app.last_shell_status_json.c_str();
}

// --- Scene 29: Physical Devices & Electronics ---
PE3D_EXPORT void pe3d_set_em_devices_params(
    const char* mode_id, double b_tesla, double kv, double abuse_k, double bga_dt) {
  if (mode_id && mode_id[0]) g_app.emdev_mode = mode_id;
  g_app.emdev_b_tesla = b_tesla;
  g_app.emdev_kv = kv;
  g_app.emdev_abuse_k = abuse_k;
  g_app.emdev_bga_dt = bga_dt;
  if (g_app.ready) g_app.rebuildEmDevices();
}
PE3D_EXPORT const char* pe3d_em_devices_status_json() {
  if (!g_app.emdev_sim) return "{}";
  const auto& s = g_app.emdev_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"mev\":%.3f,\"gamma\":%.4f,\"b_hull\":%.3f,\"batt_t\":%.1f,\"batt_p\":%.2f,\"vent\":%d,\"runaway\":%d,\"bga_n\":%.0f,\"bga_fail\":%d}",
      s.final_energy_mev, s.peak_gamma, s.hull_cutoff_b_tesla, s.battery_core_temp_k,
      s.battery_gas_pressure_mpa, s.battery_vented ? 1 : 0, s.battery_runaway ? 1 : 0,
      s.bga_min_life_cycles, s.bga_failed_balls);
  g_app.last_emdev_status_json = buf;
  return g_app.last_emdev_status_json.c_str();
}

// --- Scene 30: Industrial Manufacturing 2.0 (SLM / Sheet FLD / Tool Wear) ---
PE3D_EXPORT void pe3d_set_slm_forming_params(const char* mode_id, double p1, double p2, double p3) {
  if (mode_id && mode_id[0]) g_app.slm_mode = mode_id;
  g_app.slm_p1 = p1;
  g_app.slm_p2 = p2;
  g_app.slm_p3 = p3;
  if (g_app.ready) g_app.rebuildSlmForming();
}
PE3D_EXPORT const char* pe3d_slm_forming_status_json() {
  if (!g_app.slm_sim) return "{}";
  const auto& s = g_app.slm_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"t_melt\":%.0f,\"kh_um\":%.1f,\"nh\":%.2f,\"poro\":%.2f,\"warp\":%.2f,\"reg\":%d,\"fld\":%.2f,\"sb\":%.2f,\"vb\":%.3f,\"ra\":%.2f}",
      s.peak_melt_temp_k, s.keyhole_depth_um, s.normalized_enthalpy, s.porosity_pct,
      s.cantilever_warpage_mm, s.slm_regime, s.max_fld_ratio, s.springback_deg,
      s.flank_wear_vb_mm, s.surface_ra_um);
  g_app.last_slm_status_json = buf;
  return g_app.last_slm_status_json.c_str();
}

// --- Scene 31: Quantum Slater-Koster / CALPHAD Quench + Seamless Multiscale Zoom ---
PE3D_EXPORT void pe3d_set_quantum_calphad_params(
    const char* mode_id, const char* crystal_id, double c_wt, double quench_h, double temper_k, double zoom_01) {
  if (mode_id && mode_id[0]) g_app.qcal_mode = mode_id;
  if (crystal_id && crystal_id[0]) g_app.qcal_crystal = crystal_id;
  g_app.qcal_carbon = c_wt;
  g_app.qcal_quench_h = quench_h;
  g_app.qcal_temper_k = temper_k;
  g_app.multiscale_zoom = std::clamp(zoom_01, 0.0, 1.0);
  if (g_app.ready) g_app.rebuildQuantumCalphad();
}
PE3D_EXPORT void pe3d_set_multiscale_zoom(double zoom_01) {
  g_app.multiscale_zoom = std::clamp(zoom_01, 0.0, 1.0);
}
PE3D_EXPORT const char* pe3d_quantum_calphad_status_json() {
  if (!g_app.qcal_sim) return "{}";
  const auto& s = g_app.qcal_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"c11\":%.1f,\"c12\":%.1f,\"c44\":%.1f,\"e_vrh\":%.1f,\"pugh\":%.2f,\"ms_c\":%.1f,\"s_hrc\":%.1f,\"c_hrc\":%.1f,\"s_m\":%.1f,\"yield\":%.0f,\"risk\":%.2f}",
      s.c11_gpa, s.c12_gpa, s.c44_gpa, s.youngs_e_vrh_gpa, s.pugh_ratio_b_g,
      s.ms_temp_c, s.surface_hrc, s.core_hrc, s.surface_martensite_pct,
      s.exported_yield_mpa, s.quench_crack_risk);
  g_app.last_qcal_status_json = buf;
  return g_app.last_qcal_status_json.c_str();
}

// --- Built-In Experimental Verification & Validation (V&V) Proof Suite ---
PE3D_EXPORT const char* pe3d_run_vv_benchmarks_json() {
  const auto suite = ms::runExperimentalVvSuite();
  g_app.last_vv_json = ms::formatVvReportJson(suite);
  g_app.last_vv_md = ms::formatVvReportMarkdown(suite);
  return g_app.last_vv_json.c_str();
}
PE3D_EXPORT const char* pe3d_export_vv_markdown() {
  if (g_app.last_vv_md.empty()) {
    const auto suite = ms::runExperimentalVvSuite();
    g_app.last_vv_md = ms::formatVvReportMarkdown(suite);
  }
  return g_app.last_vv_md.c_str();
}

// --- Scene 32: Automotive Engineering Studio ---
PE3D_EXPORT void pe3d_set_auto_studio_params(
    const char* preset_id, double torque_or_boost, double rpm, double oil_health) {
  if (preset_id && preset_id[0]) g_app.auto_preset = preset_id;
  g_app.auto_torque = torque_or_boost;
  g_app.auto_rpm = rpm;
  g_app.auto_oil = oil_health;
  if (g_app.ready) g_app.rebuildAutoStudio();
}
PE3D_EXPORT const char* pe3d_auto_studio_status_json() {
  if (!g_app.auto_sim) g_app.rebuildAutoStudio();
  if (!g_app.auto_sim) return "{}";
  const auto& s = g_app.auto_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"vm\":%.1f,\"hertz\":%.1f,\"temp_k\":%.1f,\"sf\":%.2f,\"clear_um\":%.1f,\"bolt_m\":%.2f,\"hrs\":%.0f,\"loss_kw\":%.2f,\"fail\":%d,\"seize\":%d}",
      s.peak_von_mises_mpa, s.hertz_contact_mpa, s.peak_temp_k, s.min_safety_factor,
      s.piston_clearance_um, s.head_bolt_margin, s.fatigue_motohours, s.power_loss_kw,
      s.failure_predicted ? 1 : 0, s.scuffing_or_seizure ? 1 : 0);
  g_app.last_auto_status_json = buf;
  return g_app.last_auto_status_json.c_str();
}

// --- Scene 33: Architecture 2.0 (3D SIMP Topology + STL / Pile Liquefaction / Seismic Pancake) ---
PE3D_EXPORT void pe3d_set_arch_topo_params(
    const char* mode_id, double vol_frac, double load_kn, double pga_g, int sub_preset) {
  if (mode_id && mode_id[0]) g_app.arch_topo_mode = mode_id;
  g_app.arch_topo_vf = vol_frac;
  g_app.arch_topo_load_kn = load_kn;
  g_app.arch_topo_pga = pga_g;
  g_app.arch_topo_sub = sub_preset;
  if (g_app.ready) g_app.rebuildArchTopo();
}
PE3D_EXPORT const char* pe3d_arch_topo_status_json() {
  if (!g_app.arch_topo_sim) g_app.rebuildArchTopo();
  if (!g_app.arch_topo_sim) return "{}";
  const auto& s = g_app.arch_topo_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"solid\":%d,\"total\":%d,\"vf\":%.2f,\"gain\":%.2f,\"pile_kn\":%.0f,\"sett_mm\":%.1f,\"liq_fs\":%.2f,\"liq\":%d,\"drift\":%.2f,\"col\":%d,\"pancake\":%d}",
      s.topo_solid_voxels, s.topo_total_voxels, s.achieved_vol_frac, s.stiffness_to_mass_gain,
      s.pile_capacity_kn, s.pile_settlement_mm, s.liquefaction_fs, s.soil_liquefied ? 1 : 0,
      s.max_drift_pct, s.collapsed_stories, s.pancake_collapse ? 1 : 0);
  g_app.last_arch_topo_status_json = buf;
  return g_app.last_arch_topo_status_json.c_str();
}
PE3D_EXPORT const char* pe3d_arch_topo_export_stl() {
  if (!g_app.arch_topo_sim) g_app.rebuildArchTopo();
  g_app.last_export_buf = g_app.arch_topo_sim ? g_app.arch_topo_sim->exportTopologyStl() : "";
  return g_app.last_export_buf.c_str();
}

// --- Scene 34: 3D Unstructured Tetrahedral Mesher & Custom CAD Test Bench ---
PE3D_EXPORT void pe3d_set_cad_tet_params(
    const char* mat_id, const char* preset_id, double load_n, double torque_nm, double delta_t_k) {
  if (mat_id && mat_id[0]) g_app.cad_tet_mat_id = mat_id;
  if (preset_id && preset_id[0]) g_app.cad_tet_preset = preset_id;
  g_app.cad_tet_load_n = load_n;
  g_app.cad_tet_torque_nm = torque_nm;
  g_app.cad_tet_dt_k = delta_t_k;
  if (g_app.ready) g_app.rebuildCadTet();
}
PE3D_EXPORT int pe3d_cad_tet_import_mesh(const char* mat_id, const char* raw_bytes, int byte_len) {
  if (!raw_bytes || byte_len < 16) return 0;
  if (mat_id && mat_id[0]) g_app.cad_tet_mat_id = mat_id;
  if (!g_app.cad_tet_sim) g_app.rebuildCadTet();
  if (!g_app.cad_tet_sim) return 0;
  if (!g_app.cad_tet_sim->importStlOrObjAndMesh(std::string_view(raw_bytes, static_cast<std::size_t>(byte_len)))) {
    return 0;
  }
  (void)g_app.cad_tet_sim->solve();
  if (g_app.ready) {
    g_app.cad_tet_pe = ms::buildCadTetBenchPEScene(*g_app.cad_tet_sim);
    if (g_app.cad_tet_pe.scene) ms::attachUniversalCadClipPatch(*g_app.cad_tet_pe.scene);
  }
  return g_app.cad_tet_sim->lastSummary().tet_count;
}
PE3D_EXPORT const char* pe3d_cad_tet_status_json() {
  if (!g_app.cad_tet_sim) g_app.rebuildCadTet();
  if (!g_app.cad_tet_sim) return "{}";
  const auto& s = g_app.cad_tet_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"verts\":%d,\"tets\":%d,\"vol_cm3\":%.1f,\"min_dih\":%.1f,\"vm\":%.1f,\"disp_mm\":%.3f,\"sf\":%.2f,\"valid\":%d,\"conv\":%d}",
      s.vertex_count, s.tet_count, s.total_volume_cm3, s.min_dihedral_deg,
      s.max_von_mises_mpa, s.max_disp_mm, s.min_safety_factor,
      s.mesh_valid ? 1 : 0, s.converged ? 1 : 0);
  g_app.last_cad_tet_status_json = buf;
  return g_app.last_cad_tet_status_json.c_str();
}

// --- Inverse Material Parameter Identification (Nelder-Mead Simplex) ---
PE3D_EXPORT const char* pe3d_run_inverse_fit_json(const char* task_id, double noise_pct) {
  ms::InverseCalibrationConfig cfg{};
  cfg.task = ms::parseInverseFitTask(task_id ? task_id : "johnson_cook");
  cfg.measurement_noise_pct = std::clamp(noise_pct, 0.0, 15.0);
  ms::InverseCalibrationSolver solver(cfg);
  const auto s = solver.fit();
  char buf[420];
  std::snprintf(buf, sizeof(buf),
      "{\"iters\":%d,\"p1\":%.3f,\"p2\":%.3f,\"p3\":%.4f,\"rmse\":%.3f,\"r2\":%.5f,\"ci95\":%.2f,\"conv\":%d,\"labels\":\"%s\"}",
      s.iterations, s.param_1, s.param_2, s.param_3, s.rmse, s.r_squared,
      s.ci95_pct, s.converged ? 1 : 0, s.param_labels.c_str());
  g_app.last_inverse_json = buf;
  return g_app.last_inverse_json.c_str();
}

// --- Scene 35: Modal Vibroacoustics & 3D Ultrasonic NDT ---
PE3D_EXPORT void pe3d_set_acoustics_params(
    const char* mat_id, const char* mode_id, double flaw_depth_mm, double flaw_size_mm) {
  if (mat_id && mat_id[0]) g_app.acoustics_mat_id = mat_id;
  if (mode_id && mode_id[0]) g_app.acoustics_mode = mode_id;
  g_app.acoustics_flaw_depth = flaw_depth_mm;
  g_app.acoustics_flaw_size = flaw_size_mm;
  if (g_app.ready) g_app.rebuildAcoustics();
}
PE3D_EXPORT const char* pe3d_acoustics_status_json() {
  if (!g_app.acoustics_sim) g_app.rebuildAcoustics();
  if (!g_app.acoustics_sim) return "{}";
  const auto& s = g_app.acoustics_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"cl\":%.0f,\"cs\":%.0f,\"f1\":%.1f,\"q\":%.0f,\"det_mm\":%.1f,\"bw_us\":%.2f,\"flaw_us\":%.2f,\"snr\":%.1f,\"found\":%d}",
      s.longitudinal_c_m_s, s.shear_c_m_s, s.fundamental_hz, s.quality_factor_q,
      s.detected_flaw_depth_mm, s.backwall_echo_us, s.flaw_echo_us, s.flaw_snr_db,
      s.flaw_detected ? 1 : 0);
  g_app.last_acoustics_status_json = buf;
  return g_app.last_acoustics_status_json.c_str();
}
PE3D_EXPORT const char* pe3d_acoustics_modal_json() {
  if (!g_app.acoustics_sim) g_app.rebuildAcoustics();
  g_app.last_acoustics_modal_json = g_app.acoustics_sim ? g_app.acoustics_sim->modalSpectrumJson() : "{}";
  return g_app.last_acoustics_modal_json.c_str();
}

// --- Scene 36: Working CRT Television 2.0 + BLDC Motor + Meissner Superconductor ---
PE3D_EXPORT void pe3d_set_crt_v2_params(const char* mode_id, double p1, double p2, int pattern) {
  if (mode_id && mode_id[0]) g_app.crt2_mode = mode_id;
  g_app.crt2_p1 = p1;
  g_app.crt2_p2 = p2;
  g_app.crt2_pattern = pattern;
  if (g_app.ready) g_app.rebuildCrtV2();
}
PE3D_EXPORT void pe3d_crt_v2_degauss() {
  if (!g_app.crt2_sim) g_app.rebuildCrtV2();
  if (g_app.crt2_sim) g_app.crt2_sim->triggerDegauss();
}
PE3D_EXPORT const char* pe3d_crt_v2_status_json() {
  if (!g_app.crt2_sim) g_app.rebuildCrtV2();
  if (!g_app.crt2_sim) return "{}";
  const auto& s = g_app.crt2_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"beta\":%.3f,\"mask_c\":%.1f,\"dome_um\":%.1f,\"misc_mm\":%.2f,\"rmag\":%.2f,\"deg\":%d,\"trq\":%.1f,\"kw\":%.2f,\"eff\":%.1f,\"wt_c\":%.1f,\"lev_mm\":%.2f,\"meiss\":%d}",
      s.beam_beta, s.mask_temp_c, s.mask_doming_um, s.rgb_misconvergence_mm,
      s.residual_magnetization, s.degaussing_active ? 1 : 0,
      s.em_torque_nm, s.mech_power_kw, s.efficiency_pct, s.winding_temp_c,
      s.levitation_gap_mm, s.meissner_active ? 1 : 0);
  g_app.last_crt2_status_json = buf;
  return g_app.last_crt2_status_json.c_str();
}

// --- Scene 37: Deep Chemistry, Galvanic Corrosion, TIG Plasma & Lichtenberg Tree ---
PE3D_EXPORT void pe3d_set_plasma_chem_params(
    const char* mode_id, int energetic_preset, double p1, double p2) {
  if (mode_id && mode_id[0]) g_app.plasma_mode = mode_id;
  g_app.plasma_preset = energetic_preset;
  g_app.plasma_p1 = p1;
  g_app.plasma_p2 = p2;
  if (g_app.ready) g_app.rebuildPlasmaChem();
}
PE3D_EXPORT const char* pe3d_plasma_chem_status_json() {
  if (!g_app.plasma_sim) g_app.rebuildPlasmaChem();
  if (!g_app.plasma_sim) return "{}";
  const auto& s = g_app.plasma_sim->lastSummary();
  char buf[400];
  std::snprintf(buf, sizeof(buf),
      "{\"dcj\":%.0f,\"pcj\":%.2f,\"tf\":%.0f,\"q_mj\":%.2f,\"ecorr\":%.3f,\"icorr\":%.3f,\"loss_yr\":%.2f,\"plate_um\":%.1f,\"tp\":%.0f,\"saha\":%.1f,\"pen_mm\":%.2f,\"br\":%d,\"fd\":%.2f,\"brk\":%d}",
      s.cj_velocity_m_s, s.cj_pressure_gpa, s.flame_temp_k, s.reaction_energy_mj_kg,
      s.galvanic_potential_v, s.galvanic_current_ma_cm2, s.anode_loss_mm_yr, s.plating_thick_um,
      s.plasma_core_temp_k, s.saha_ionization_pct, s.weld_penetration_mm,
      s.lichtenberg_branches, s.fractal_dimension, s.breakdown_triggered ? 1 : 0);
  g_app.last_plasma_status_json = buf;
  return g_app.last_plasma_status_json.c_str();
}

// --- Scene 38: Quantum 2.0 (Kohn-Sham DFT / ReaxFF MD / 3D Frank-Read DDD) ---
PE3D_EXPORT void pe3d_set_quantum_v2_params(const char* mode_id, double p1, double p2) {
  if (mode_id && mode_id[0]) g_app.q2_mode = mode_id;
  g_app.q2_p1 = p1;
  g_app.q2_p2 = p2;
  if (g_app.ready) g_app.rebuildQuantumV2();
}
PE3D_EXPORT const char* pe3d_quantum_v2_status_json() {
  if (!g_app.q2_sim) g_app.rebuildQuantumV2();
  if (!g_app.q2_sim) return "{}";
  const auto& s = g_app.q2_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"scf\":%d,\"e_ha\":%.2f,\"gap\":%.2f,\"eos_gpa\":%.2f,\"intact\":%d,\"broken\":%d,\"formed\":%d,\"mbo\":%.2f,\"tau_c\":%.1f,\"bow_nm\":%.1f,\"loops\":%d,\"hp_mpa\":%.1f}",
      s.scf_iterations, s.total_energy_ha, s.homo_lumo_gap_ev, s.eos_pressure_gpa,
      s.intact_bonds, s.broken_bonds, s.formed_bonds, s.mean_bond_order,
      s.frank_read_crit_mpa, s.max_bow_nm, s.loops_emitted, s.hall_petch_yield_mpa);
  g_app.last_q2_status_json = buf;
  return g_app.last_q2_status_json.c_str();
}

// --- Material Simulator 4.0 Viewport C-APIs (Scenes 39..50) ---
PE3D_EXPORT void pe3d_set_tank3_params(const char* preset, double range_m, double yaw_deg, double wind_ms, int era_on, int zone) {
  if (preset && preset[0]) g_app.tank3_preset = preset;
  g_app.tank3_range = range_m; g_app.tank3_yaw = yaw_deg; g_app.tank3_wind = wind_ms;
  g_app.tank3_era = (era_on != 0); g_app.tank3_zone = zone;
  if (g_app.ready) g_app.rebuildTank3();
}
PE3D_EXPORT const char* pe3d_tank3_status_json() {
  if (!g_app.tank3_sim) g_app.rebuildTank3();
  const auto& s = g_app.tank3_sim->lastSummary();
  char buf[420];
  std::snprintf(buf, sizeof(buf),
      "{\"v_imp\":%.0f,\"mach\":%.2f,\"drift_cm\":%.1f,\"los_mm\":%.0f,\"pen_mm\":%.0f,\"v_res\":%.0f,\"spall\":%d,\"hits\":%d,\"perf\":%d,\"ammo\":%d,\"mech\":\"%s\"}",
      s.impact_vel_m_s, s.impact_mach, s.wind_drift_cm, s.effective_los_mm, s.rha_penetration_mm,
      s.residual_vel_m_s, s.spall_count, s.spall_internal_hits, s.armor_perforated ? 1 : 0,
      s.ammo_or_engine_hit ? 1 : 0, s.failure_mechanism.c_str());
  g_app.last_tank3_json = buf;
  return g_app.last_tank3_json.c_str();
}

PE3D_EXPORT void pe3d_set_forming2_params(const char* preset, double tons, double speed_ratio, double temp_c) {
  if (preset && preset[0]) g_app.form2_preset = preset;
  g_app.form2_tons = tons; g_app.form2_spd = speed_ratio; g_app.form2_temp = temp_c;
  if (g_app.ready) g_app.rebuildForm2();
}
PE3D_EXPORT const char* pe3d_forming2_status_json() {
  if (!g_app.form2_sim) g_app.rebuildForm2();
  const auto& s = g_app.form2_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"stroke\":%.1f,\"tons\":%.1f,\"vm\":%.0f,\"plat\":%.2f,\"ekj\":%.1f,\"thin\":%.1f,\"niy\":%.2f,\"warp\":%.2f,\"shat\":%d,\"cat\":%d}",
      s.stroke_pct, s.force_tons, s.peak_stress_mpa, s.plateau_stress_mpa, s.energy_absorbed_kj,
      s.max_thinning_pct, s.niyama_shrinkage_pct, s.warpage_mm, s.shattered_cells, s.catastrophic_shatter ? 1 : 0);
  g_app.last_form2_json = buf;
  return g_app.last_form2_json.c_str();
}

PE3D_EXPORT void pe3d_set_machining3_params(const char* mode, double p1, double p2, int mat_idx) {
  if (mode && mode[0]) g_app.mach3_mode = mode;
  g_app.mach3_p1 = p1; g_app.mach3_p2 = p2; g_app.mach3_mat = mat_idx;
  if (g_app.ready) g_app.rebuildMach3();
}
PE3D_EXPORT const char* pe3d_machining3_status_json() {
  if (!g_app.mach3_sim) g_app.rebuildMach3();
  const auto& s = g_app.mach3_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"fc\":%.0f,\"trq\":%.1f,\"tk\":%.0f,\"mrr\":%.1f,\"ang\":%.1f,\"men_mm\":%.2f,\"imc\":%.2f,\"pen\":%.2f,\"res\":%.0f,\"dist\":%.2f}",
      s.cutting_force_n, s.spindle_torque_nm, s.peak_temp_k, s.mrr_cm3_min,
      s.contact_angle_deg, s.meniscus_height_mm, s.imc_thickness_um,
      s.weld_penetration_mm, s.residual_stress_mpa, s.angular_distortion_deg);
  g_app.last_mach3_json = buf;
  return g_app.last_mach3_json.c_str();
}

PE3D_EXPORT void pe3d_set_civil3_params(const char* preset, double p1, double p2, double target_sf) {
  if (preset && preset[0]) g_app.civ3_preset = preset;
  g_app.civ3_p1 = p1; g_app.civ3_p2 = p2; g_app.civ3_sf = target_sf;
  if (g_app.ready) g_app.rebuildCiv3();
}
PE3D_EXPORT const char* pe3d_civil3_status_json() {
  if (!g_app.civ3_sim) g_app.rebuildCiv3();
  const auto& s = g_app.civ3_sim->lastSummary();
  char buf[480];
  std::snprintf(buf, sizeof(buf),
      "{\"dim\":%.0f,\"spc\":%.0f,\"sf\":%.2f,\"def\":%.1f,\"crack\":%.1f,\"rut\":%.1f,\"mass\":%.0f,\"ok\":%d,\"rec\":\"%s\"}",
      s.optimal_dim_mm, s.optimal_spacing_mm, s.achieved_sf, s.max_deflection_mm,
      s.alligator_crack_pct, s.rut_depth_mm, s.estimated_mass_kg, s.code_compliant ? 1 : 0,
      s.design_recommendation.c_str());
  g_app.last_civ3_json = buf;
  return g_app.last_civ3_json.c_str();
}

PE3D_EXPORT void pe3d_set_auto2_params(const char* preset, double p1, double p2, int mat_opt) {
  if (preset && preset[0]) g_app.auto2_preset = preset;
  g_app.auto2_p1 = p1; g_app.auto2_p2 = p2; g_app.auto2_mat = mat_opt;
  if (g_app.ready) g_app.rebuildAuto2();
}
PE3D_EXPORT const char* pe3d_auto2_status_json() {
  if (!g_app.auto2_sim) g_app.rebuildAuto2();
  const auto& s = g_app.auto2_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"tc\":%.0f,\"vm\":%.0f,\"sf\":%.2f,\"mu\":%.2f,\"cone\":%.2f,\"crk\":%d,\"crush\":%.0f,\"g\":%.1f,\"folds\":%d,\"glass\":%.0f}",
      s.peak_temp_c, s.peak_stress_mpa, s.safety_factor, s.friction_mu_eff,
      s.rotor_coning_mm, s.thermal_cracks ? 1 : 0, s.crush_distance_mm,
      s.peak_decel_g, s.accordion_folds, s.windshield_damage_pct);
  g_app.last_auto2_json = buf;
  return g_app.last_auto2_json.c_str();
}

PE3D_EXPORT void pe3d_set_dev3_params(const char* mode, double p1, double p2, int z) {
  if (mode && mode[0]) g_app.dev3_mode = mode;
  g_app.dev3_p1 = p1; g_app.dev3_p2 = p2; g_app.dev3_z = z;
  if (g_app.ready) g_app.rebuildDev3();
}
PE3D_EXPORT const char* pe3d_dev3_status_json() {
  if (!g_app.dev3_sim) g_app.rebuildDev3();
  const auto& s = g_app.dev3_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"kev\":%.0f,\"mu\":%.3f,\"tr\":%.1f,\"ctr\":%.1f,\"sh_v\":%.0f,\"imp\":%d,\"fl\":%.1f,\"def\":%.1f,\"tk\":%.0f,\"rup\":%d}",
      s.photon_peak_kev, s.mu_linear_cm1, s.transmission_pct, s.flaw_contrast_pct,
      s.shard_peak_vel_m_s, s.implosion_triggered ? 1 : 0, s.lorentz_force_kn_m,
      s.busbar_deflection_mm, s.busbar_temp_k, s.busbar_ruptured ? 1 : 0);
  g_app.last_dev3_json = buf;
  return g_app.last_dev3_json.c_str();
}

PE3D_EXPORT void pe3d_set_soft_dem_params(const char* mode, double p1, double p2) {
  if (mode && mode[0]) g_app.soft_mode = mode;
  g_app.soft_p1 = p1; g_app.soft_p2 = p2;
  if (g_app.ready) g_app.rebuildSoftDem();
}
PE3D_EXPORT const char* pe3d_soft_dem_status_json() {
  if (!g_app.soft_sim) g_app.rebuildSoftDem();
  const auto& s = g_app.soft_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"wt_mpa\":%.1f,\"cr_deg\":%.1f,\"wet\":%.0f,\"bfd\":%.1f,\"snap\":%d,\"stop\":%d,\"gr\":%d,\"rep\":%.1f,\"wp\":%.2f}",
      s.wet_tensile_mpa, s.crease_angle_deg, s.wetted_area_pct, s.back_face_deflect_mm,
      s.snapped_yarns, s.bullet_stopped ? 1 : 0, s.grain_count, s.angle_of_repose_deg, s.wall_pressure_kpa);
  g_app.last_soft_json = buf;
  return g_app.last_soft_json.c_str();
}

PE3D_EXPORT void pe3d_set_fsi_leiden_params(const char* mode, double p1, double p2) {
  if (mode && mode[0]) g_app.fsi_mode = mode;
  g_app.fsi_p1 = p1; g_app.fsi_p2 = p2;
  if (g_app.ready) g_app.rebuildFsi();
}
PE3D_EXPORT const char* pe3d_fsi_leiden_status_json() {
  if (!g_app.fsi_sim) g_app.rebuildFsi();
  const auto& s = g_app.fsi_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"dp\":%.2f,\"hoop\":%.0f,\"burst\":%d,\"tc\":%.0f,\"htc\":%.0f,\"reg\":%d,\"uc\":%.1f,\"tor\":%.1f,\"flut\":%d}",
      s.joukowsky_dp_mpa, s.pipe_hoop_mpa, s.pipe_burst ? 1 : 0, s.block_temp_c,
      s.htc_w_m2k, s.boiling_regime, s.flutter_crit_m_s, s.torsion_amp_deg, s.flutter_or_washout ? 1 : 0);
  g_app.last_fsi_json = buf;
  return g_app.last_fsi_json.c_str();
}

PE3D_EXPORT void pe3d_set_alloy_params(const char* mode, double c_wt, double cr_ni, double cool) {
  if (mode && mode[0]) g_app.alloy_mode = mode;
  g_app.alloy_c = c_wt; g_app.alloy_cr = cr_ni; g_app.alloy_cool = cool;
  if (g_app.ready) g_app.rebuildAlloy();
}
PE3D_EXPORT const char* pe3d_alloy_status_json() {
  if (!g_app.alloy_sim) g_app.rebuildAlloy();
  const auto& s = g_app.alloy_sim->lastSummary();
  char buf[400];
  std::snprintf(buf, sizeof(buf),
      "{\"ms\":%.0f,\"m\":%.1f,\"b\":%.1f,\"p\":%.1f,\"hrc\":%.1f,\"sy\":%.0f,\"kic\":%.1f,\"hppm\":%.1f,\"kic_h\":%.1f,\"emb\":%.0f,\"ct\":%.1f,\"dt\":%.1f,\"hyd\":%.0f,\"crk\":%d}",
      s.ms_temp_c, s.martensite_pct, s.bainite_pct, s.pearlite_pct, s.hardness_hrc,
      s.yield_mpa, s.fracture_kic_mpa_rtm, s.h_conc_ppm, s.kic_degraded_mpa_rtm,
      s.embrittlement_pct, s.core_temp_c, s.thermal_delta_t_c, s.hydration_degree_pct, s.thermal_crack_risk ? 1 : 0);
  g_app.last_alloy_json = buf;
  return g_app.last_alloy_json.c_str();
}

PE3D_EXPORT void pe3d_set_quantum3_params(const char* mode, int orb, double pka, double dpa) {
  if (mode && mode[0]) g_app.q3_mode = mode;
  g_app.q3_orb = orb; g_app.q3_pka = pka; g_app.q3_dpa = dpa;
  if (g_app.ready) g_app.rebuildQ3();
}
PE3D_EXPORT const char* pe3d_quantum3_status_json() {
  if (!g_app.q3_sim) g_app.rebuildQ3();
  const auto& s = g_app.q3_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"c11\":%.1f,\"sfe\":%.0f,\"dos\":%.2f,\"tc\":%.2f,\"e_mac\":%.1f,\"sy_mac\":%.0f,\"unc\":%.1f,\"nrt\":%d,\"dsy\":%.0f,\"dbtt\":%.0f}",
      s.c11_gpa, s.sfe_mj_m2, s.dos_at_fermi, s.bcs_tc_k, s.exported_macro_e_gpa,
      s.exported_macro_sy_mpa, s.bridge_uncertainty_pct, s.frenkel_pairs_nrt,
      s.radiation_hardening_mpa, s.dbtt_shift_c);
  g_app.last_q3_json = buf;
  return g_app.last_q3_json.c_str();
}

PE3D_EXPORT const char* pe3d_run_pareto_json(double load_kn, double min_sf, double budget_usd) {
  g_app.pareto_load = load_kn; g_app.pareto_sf = min_sf; g_app.pareto_budget = budget_usd;
  if (g_app.ready) g_app.rebuildPareto();
  else {
    g_app.pareto_res = ms::GenerativeDesignOptimizer::optimize({load_kn, min_sf, budget_usd});
    g_app.pareto_ready = true;
  }
  g_app.last_pareto_json = ms::GenerativeDesignOptimizer::formatParetoJson(g_app.pareto_res);
  return g_app.last_pareto_json.c_str();
}

PE3D_EXPORT void pe3d_set_sandbox_params(
    const char* tmpl, const char* mat_a, const char* mat_b, const char* emitter, double intensity) {
  if (tmpl && tmpl[0]) g_app.sbx_template = tmpl;
  if (mat_a && mat_a[0]) g_app.sbx_mat_a = mat_a;
  if (mat_b && mat_b[0]) g_app.sbx_mat_b = mat_b;
  if (emitter && emitter[0]) g_app.sbx_emitter = emitter;
  g_app.sbx_intensity = intensity;
  if (g_app.ready) g_app.rebuildSandbox();
}
PE3D_EXPORT int pe3d_sandbox_add_object(const char* kind, const char* mat_id, double x, double y, double z) {
  if (!g_app.sbx_sim) g_app.rebuildSandbox();
  const int id = g_app.sbx_sim->addObject(kind ? kind : "block", mat_id ? mat_id : "steel_4340_drivetrain", x, y, z);
  if (g_app.ready) g_app.sbx_pe = ms::buildUnifiedSandboxAbPEScene(*g_app.sbx_sim);
  return id;
}
PE3D_EXPORT const char* pe3d_sandbox_status_json() {
  if (!g_app.sbx_sim) g_app.rebuildSandbox();
  const auto& s = g_app.sbx_sim->lastSummary();
  char buf[384];
  std::snprintf(buf, sizeof(buf),
      "{\"t\":%.2f,\"objs\":%d,\"fail\":%d,\"pts\":%d,\"sa\":%.1f,\"sb\":%.1f,\"tk\":%.0f,\"sfa\":%.2f,\"sfb\":%.2f,\"win\":\"%s\"}",
      s.sim_time_s, s.object_count, s.failed_count, s.sensor_samples,
      s.peak_stress_a_mpa, s.peak_stress_b_mpa, s.peak_temp_k, s.min_sf_a, s.min_sf_b, s.winner_ab.c_str());
  g_app.last_sbx_json = buf;
  return g_app.last_sbx_json.c_str();
}
PE3D_EXPORT const char* pe3d_sandbox_sensors_json() {
  if (!g_app.sbx_sim) g_app.rebuildSandbox();
  g_app.last_sbx_sensors_json = g_app.sbx_sim->sensorHistoryJson();
  return g_app.last_sbx_sensors_json.c_str();
}
PE3D_EXPORT const char* pe3d_sandbox_export_scene_json() {
  if (!g_app.sbx_sim) g_app.rebuildSandbox();
  g_app.last_export_buf = g_app.sbx_sim->exportSceneJson();
  return g_app.last_export_buf.c_str();
}

// --- Material Simulator 5.0 Viewport C-APIs (Scenes 51..62) ---
PE3D_EXPORT void pe3d_set_afem2_params(const char* preset, double load_kn, double target_err, double temp_c) {
  if (preset && preset[0]) g_app.afem_preset = preset;
  g_app.afem_load = load_kn; g_app.afem_err = target_err; g_app.afem_temp = temp_c;
  if (g_app.ready) g_app.rebuildAfem();
}
PE3D_EXPORT const char* pe3d_afem2_status_json() {
  if (!g_app.afem_sim) g_app.rebuildAfem();
  g_app.last_afem_json = g_app.afem_sim->convergenceJson();
  return g_app.last_afem_json.c_str();
}

PE3D_EXPORT void pe3d_set_pf3d_params(const char* mode, double load_mpa, double gc) {
  if (mode && mode[0]) g_app.pf3_mode = mode;
  g_app.pf3_load = load_mpa; g_app.pf3_gc = gc;
  if (g_app.ready) g_app.rebuildPf3();
}
PE3D_EXPORT const char* pe3d_pf3d_status_json() {
  if (!g_app.pf3_sim) g_app.rebuildPf3();
  const auto& s = g_app.pf3_sim->lastSummary();
  char buf[320];
  std::snprintf(buf, sizeof(buf),
      "{\"tus\":%.1f,\"crk\":%d,\"br\":%d,\"dmax\":%.2f,\"cm2\":%.2f,\"ej\":%.3f,\"vr\":%.2f,\"bif\":%d}",
      s.sim_time_us, s.cracked_voxels, s.crack_branches, s.max_damage, s.crack_surface_cm2,
      s.fracture_energy_j, s.rayleigh_ratio, s.bifurcated_or_spalled ? 1 : 0);
  g_app.last_pf3_json = buf;
  return g_app.last_pf3_json.c_str();
}

PE3D_EXPORT const char* pe3d_run_exact_job_json(double load_kn, double target_err_pct) {
  g_app.exj_load = load_kn; g_app.exj_err = target_err_pct;
  if (g_app.ready) g_app.rebuildExj();
  else {
    g_app.exj_res = ms::ExactJobReplayEngine::runExactJob({"adaptive_fem_v2", "steel_4340_drivetrain", load_kn, target_err_pct, 6, 24});
    g_app.exj_ready = true;
  }
  ms::ExactJobConfig cfg{"adaptive_fem_v2", "steel_4340_drivetrain", load_kn, target_err_pct, 6, 24};
  g_app.last_exj_json = ms::ExactJobReplayEngine::exportMsJobJson(cfg, g_app.exj_res);
  return g_app.last_exj_json.c_str();
}

PE3D_EXPORT void pe3d_set_cad5_params(const char* part, double load_kn) {
  if (part && part[0]) g_app.cad5_part = part;
  g_app.cad5_load = load_kn;
  if (g_app.ready) g_app.rebuildCad5();
}
PE3D_EXPORT const char* pe3d_cad5_import_text(const char* cad_text, double load_kn) {
  if (!g_app.cad5_sim) g_app.cad5_sim = std::make_unique<ms::CadStepTetMesher>();
  (void)g_app.cad5_sim->importCadText(cad_text ? cad_text : "", "auto", load_kn);
  if (g_app.ready) g_app.cad5_pe = ms::buildCadStepTetPEScene(*g_app.cad5_sim);
  const auto& s = g_app.cad5_sim->lastSummary();
  char buf[340];
  std::snprintf(buf, sizeof(buf),
      "{\"fmt\":\"%s\",\"nodes\":%d,\"tets\":%d,\"chi\":%d,\"q\":%.2f,\"vm\":%.1f,\"u\":%.3f,\"sf\":%.2f}",
      s.format_detected.c_str(), s.tet_nodes, s.tet_elements, s.euler_chi, s.min_tet_quality,
      s.peak_von_mises_mpa, s.max_disp_mm, s.safety_factor);
  g_app.last_cad5_json = buf;
  return g_app.last_cad5_json.c_str();
}
PE3D_EXPORT const char* pe3d_cad5_status_json() {
  if (!g_app.cad5_sim) g_app.rebuildCad5();
  const auto& s = g_app.cad5_sim->lastSummary();
  char buf[340];
  std::snprintf(buf, sizeof(buf),
      "{\"fmt\":\"%s\",\"nodes\":%d,\"tets\":%d,\"chi\":%d,\"q\":%.2f,\"vm\":%.1f,\"u\":%.3f,\"sf\":%.2f}",
      s.format_detected.c_str(), s.tet_nodes, s.tet_elements, s.euler_chi, s.min_tet_quality,
      s.peak_von_mises_mpa, s.max_disp_mm, s.safety_factor);
  g_app.last_cad5_json = buf;
  return g_app.last_cad5_json.c_str();
}
PE3D_EXPORT const char* pe3d_cad5_export_vtu() {
  if (!g_app.cad5_sim) g_app.rebuildCad5();
  g_app.last_export_buf = g_app.cad5_sim->exportParaViewVtuXml();
  return g_app.last_export_buf.c_str();
}
PE3D_EXPORT const char* pe3d_cad5_export_gltf() {
  if (!g_app.cad5_sim) g_app.rebuildCad5();
  g_app.last_export_buf = g_app.cad5_sim->exportDeformedGltf2Json();
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT void pe3d_set_cnc5_params(int mat_idx, double rpm, double ap_mm, double feed) {
  g_app.cnc5_mat = mat_idx; g_app.cnc5_rpm = rpm; g_app.cnc5_ap = ap_mm; g_app.cnc5_feed = feed;
  if (g_app.ready) g_app.rebuildCnc5();
}
PE3D_EXPORT const char* pe3d_cnc5_status_json() {
  if (!g_app.cnc5_sim) g_app.rebuildCnc5();
  const auto& s = g_app.cnc5_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"mv\":%d,\"fc\":%.0f,\"tk\":%.0f,\"res\":%.0f,\"alim\":%.2f,\"chat\":%d,\"vb\":%.3f,\"life\":%.1f,\"rem\":%.1f}",
      s.parsed_moves, s.cutting_force_n, s.shear_zone_temp_k, s.residual_surface_mpa,
      s.chatter_limit_ap_mm, s.chatter_detected ? 1 : 0, s.flank_wear_vb_mm, s.taylor_life_min, s.material_removed_pct);
  g_app.last_cnc5_json = buf;
  return g_app.last_cnc5_json.c_str();
}

PE3D_EXPORT void pe3d_set_press3_params(double tons, double slowmo, int punch, int preset) {
  g_app.pr3_tons = tons; g_app.pr3_slow = slowmo; g_app.pr3_punch = punch; g_app.pr3_preset = preset;
  if (g_app.ready) g_app.rebuildPr3();
}
PE3D_EXPORT const char* pe3d_press3_status_json() {
  if (!g_app.pr3_sim) g_app.rebuildPr3();
  const auto& s = g_app.pr3_sim->lastSummary();
  char buf[320];
  std::snprintf(buf, sizeof(buf),
      "{\"tms\":%.1f,\"py\":%.1f,\"tons\":%.1f,\"vm\":%.0f,\"ekj\":%.1f,\"shat\":%d,\"ae\":%d,\"db\":%.1f}",
      s.sim_time_ms, s.platen_y_mm, s.force_tons, s.peak_stress_mpa, s.absorbed_energy_kj,
      s.shattered_layers, s.acoustic_bursts, s.peak_ae_db);
  g_app.last_pr3_json = buf;
  return g_app.last_pr3_json.c_str();
}

PE3D_EXPORT void pe3d_set_dev4_params(const char* mode, double drive, double load) {
  if (mode && mode[0]) g_app.dev4_mode = mode;
  g_app.dev4_drive = drive; g_app.dev4_load = load;
  if (g_app.ready) g_app.rebuildDev4();
}
PE3D_EXPORT const char* pe3d_dev4_status_json() {
  if (!g_app.dev4_sim) g_app.rebuildDev4();
  const auto& s = g_app.dev4_sim->lastSummary();
  char buf[420];
  std::snprintf(buf, sizeof(buf),
      "{\"ca\":%.0f,\"pbar\":%.1f,\"tk\":%.0f,\"rod\":%.0f,\"oil\":%.1f,\"fl\":%.1f,\"vm\":%.0f,\"dom\":%.1f,\"beta\":%.2f,\"qmw\":%.1f,\"tw\":%.0f,\"lim\":%d}",
      s.crank_angle_deg, s.cyl_pressure_bar, s.gas_temp_k, s.conrod_stress_mpa, s.oil_film_hmin_um,
      s.lorentz_force_kn, s.muzzle_vel_m_s, s.mask_doming_um, s.plasma_beta_pct, s.divertor_flux_mw_m2,
      s.tungsten_temp_k, s.limit_exceeded ? 1 : 0);
  g_app.last_dev4_json = buf;
  return g_app.last_dev4_json.c_str();
}

PE3D_EXPORT void pe3d_set_building_params(const char* preset, double pga, double ov, double sat) {
  if (preset && preset[0]) g_app.bld_preset = preset;
  g_app.bld_pga = pga; g_app.bld_ov = ov; g_app.bld_sat = sat;
  if (g_app.ready) g_app.rebuildBld();
}
PE3D_EXPORT const char* pe3d_building_status_json() {
  if (!g_app.bld_sim) g_app.rebuildBld();
  const auto& s = g_app.bld_sim->lastSummary();
  char buf[340];
  std::snprintf(buf, sizeof(buf),
      "{\"tot\":%d,\"fail\":%d,\"st\":%d,\"sf\":%.2f,\"set\":%.1f,\"ru\":%.2f,\"kj\":%.1f,\"col\":%d,\"liq\":%d}",
      s.total_members, s.failed_members, s.collapsed_stories, s.min_safety_factor,
      s.pile_settlement_mm, s.liquefaction_ru, s.debris_impact_kj, s.progressive_collapse ? 1 : 0, s.soil_liquefied ? 1 : 0);
  g_app.last_bld_json = buf;
  return g_app.last_bld_json.c_str();
}

PE3D_EXPORT void pe3d_set_road3_params(int veh, double load_kn, double temp_c, double moist, int geo) {
  g_app.rd3_veh = veh; g_app.rd3_load = load_kn; g_app.rd3_temp = temp_c; g_app.rd3_moist = moist; g_app.rd3_geo = (geo != 0);
  if (g_app.ready) g_app.rebuildRd3();
}
PE3D_EXPORT const char* pe3d_road3_status_json() {
  if (!g_app.rd3_sim) g_app.rebuildRd3();
  const auto& s = g_app.rd3_sim->lastSummary();
  char buf[340];
  std::snprintf(buf, sizeof(buf),
      "{\"ehma\":%.0f,\"esub\":%.0f,\"frost\":%.1f,\"rut\":%.1f,\"edge\":%.1f,\"allig\":%.1f,\"pot\":%.0f,\"fail\":%d}",
      s.hma_modulus_mpa, s.subgrade_modulus_mpa, s.frost_heave_mm, s.rut_depth_mm,
      s.edge_dropoff_mm, s.alligator_crack_pct, s.pothole_risk_pct, s.pavement_failed ? 1 : 0);
  g_app.last_rd3_json = buf;
  return g_app.last_rd3_json.c_str();
}

PE3D_EXPORT void pe3d_set_bal4_params(const char* ammo, double vel, double obliq, int pack) {
  if (ammo && ammo[0]) g_app.bal4_ammo = ammo;
  g_app.bal4_vel = vel; g_app.bal4_obliq = obliq; g_app.bal4_pack = pack;
  if (g_app.ready) g_app.rebuildBal4();
}
PE3D_EXPORT const char* pe3d_bal4_status_json() {
  if (!g_app.bal4_sim) g_app.rebuildBal4();
  const auto& s = g_app.bal4_sim->lastSummary();
  char buf[440];
  std::snprintf(buf, sizeof(buf),
      "{\"eq\":%.0f,\"pen\":%.0f,\"vr\":%.0f,\"dw\":%.1f,\"nera\":%.0f,\"era\":%d,\"perf\":%d,\"bfs\":%.1f,\"vc\":%.2f,\"st\":\"%s\"}",
      s.total_rha_equiv_mm, s.penetration_rha_mm, s.residual_vel_m_s, s.ceramic_dwell_us,
      s.nera_jet_disrupt_pct, s.era_stripped_by_precursor ? 1 : 0, s.perforated ? 1 : 0,
      s.backface_bfs_mm, s.thoracic_viscous_vc, s.nij_rating_status.c_str());
  g_app.last_bal4_json = buf;
  return g_app.last_bal4_json.c_str();
}

PE3D_EXPORT void pe3d_set_cea_params(const char* mode, double p1, double p2) {
  if (mode && mode[0]) g_app.cea_mode = mode;
  g_app.cea_p1 = p1; g_app.cea_p2 = p2;
  if (g_app.ready) g_app.rebuildCea();
}
PE3D_EXPORT const char* pe3d_cea_status_json() {
  if (!g_app.cea_sim) g_app.rebuildCea();
  const auto& s = g_app.cea_sim->lastSummary();
  char buf[340];
  std::snprintf(buf, sizeof(buf),
      "{\"tad\":%.0f,\"vel\":%.0f,\"pbar\":%.1f,\"ddt\":%d,\"ox\":%.1f,\"cure\":%.1f,\"run\":%d,\"tpk\":%.0f}",
      s.adiabatic_flame_k, s.flame_or_cj_vel_m_s, s.overpressure_bar, s.ddt_triggered ? 1 : 0,
      s.oxide_scale_um, s.cure_alpha_pct, s.cells_in_runaway, s.pack_peak_temp_k);
  g_app.last_cea_json = buf;
  return g_app.last_cea_json.c_str();
}

PE3D_EXPORT void pe3d_set_qb4_params(const char* mode, int idx, double param) {
  if (mode && mode[0]) g_app.qb4_mode = mode;
  g_app.qb4_idx = idx; g_app.qb4_param = param;
  if (g_app.ready) g_app.rebuildQb4();
}
PE3D_EXPORT const char* pe3d_qb4_status_json() {
  if (!g_app.qb4_sim) g_app.rebuildQb4();
  const auto& s = g_app.qb4_sim->lastSummary();
  char buf[360];
  std::snprintf(buf, sizeof(buf),
      "{\"e\":%.1f,\"td\":%.0f,\"cv\":%.2f,\"thz\":%.1f,\"sfe\":%.0f,\"at\":%d,\"hgo\":%.1f,\"aniso\":%.1f,\"mu\":%.4f,\"ang\":%.0f}",
      s.vrh_young_gpa, s.debye_temp_k, s.debye_cv_j_molk, s.max_phonon_thz, s.sfe_mj_m2,
      s.md_atom_count, s.hgo_stress_kpa, s.fiber_anisotropy_ratio, s.apparent_visc_pa_s, s.capillary_contact_deg);
  g_app.last_qb4_json = buf;
  return g_app.last_qb4_json.c_str();
}

// --- Scene 63: Multi-Type 3D Bridge Structural Mechanics Lab C-APIs ---
PE3D_EXPORT void pe3d_set_bridge_params(
    const char* type_id, const char* mat_id, const char* scen_id,
    double span_m, double load_tons, double hazard) {
  const std::string prev_type = g_app.br3_type;
  const std::string prev_mat = g_app.br3_mat;
  const double prev_span = g_app.br3_span;
  if (type_id && type_id[0]) g_app.br3_type = type_id;
  if (mat_id && mat_id[0]) g_app.br3_mat = mat_id;
  if (scen_id && scen_id[0]) g_app.br3_scen = scen_id;
  g_app.br3_span = std::clamp(span_m, 24.0, 120.0);
  g_app.br3_load = std::clamp(load_tons, 10.0, 320.0);
  g_app.br3_haz = std::clamp(hazard, 0.0, 1.8);
  if (!g_app.ready) return;
  const bool geom_changed =
      (!g_app.br3_sim || prev_type != g_app.br3_type || prev_mat != g_app.br3_mat ||
       std::abs(prev_span - g_app.br3_span) > 0.01);
  if (geom_changed) {
    g_app.rebuildBridge3D();
  } else {
    g_app.br3_sim->setLiveLoads(
        ms::parseBridgeLoadScenario(g_app.br3_scen), g_app.br3_load, g_app.br3_haz);
  }
}
PE3D_EXPORT void pe3d_bridge_rebuild() {
  if (g_app.ready) g_app.rebuildBridge3D();
}
PE3D_EXPORT int pe3d_bridge_cut_critical() {
  if (!g_app.br3_sim) g_app.rebuildBridge3D();
  const int cut = g_app.br3_sim ? g_app.br3_sim->severCriticalMember() : -1;
  if (g_app.br3_sim && g_app.br3_pe.scene) ms::syncBridgeMechanics3DPEScene(g_app.br3_pe, *g_app.br3_sim);
  return cut;
}
PE3D_EXPORT void pe3d_bridge_spawn_vehicle(double mass_tons, double speed_m_s) {
  if (!g_app.br3_sim) g_app.rebuildBridge3D();
  if (g_app.br3_sim) g_app.br3_sim->spawnHeavyVehicle(mass_tons, speed_m_s);
}
PE3D_EXPORT const char* pe3d_bridge_status_json() {
  if (!g_app.br3_sim) g_app.rebuildBridge3D();
  g_app.last_br3_json = g_app.br3_sim ? g_app.br3_sim->statusJson() : "{}";
  return g_app.last_br3_json.c_str();
}
PE3D_EXPORT void pe3d_bridge_set_vehicle_kind(int veh_kind) {
  g_app.br3_veh_kind = std::clamp(veh_kind, 0, 2);
  if (g_app.br3_sim) {
    g_app.br3_sim->setLiveLoads(
        ms::parseBridgeLoadScenario(g_app.br3_scen), g_app.br3_load, g_app.br3_haz, g_app.br3_veh_kind);
  }
}
PE3D_EXPORT void pe3d_bridge_set_moment_vis(int on) {
  g_app.br3_show_moment = (on != 0);
  if (g_app.br3_sim && g_app.br3_pe.scene) {
    ms::syncBridgeMechanics3DPEScene(g_app.br3_pe, *g_app.br3_sim, g_app.br3_show_moment);
  }
}
PE3D_EXPORT int pe3d_bridge_add_custom(int kind) {
  if (!g_app.br3_sim) g_app.rebuildBridge3D();
  const int added = g_app.br3_sim ? g_app.br3_sim->addCustomReinforcement(kind) : 0;
  if (g_app.br3_sim && g_app.br3_pe.scene) {
    ms::syncBridgeMechanics3DPEScene(g_app.br3_pe, *g_app.br3_sim, g_app.br3_show_moment);
  }
  return added;
}
PE3D_EXPORT const char* pe3d_bridge_export_json() {
  if (!g_app.br3_sim) g_app.rebuildBridge3D();
  g_app.last_export_buf = g_app.br3_sim ? g_app.br3_sim->exportBridgeJson() : "{}";
  return g_app.last_export_buf.c_str();
}

// --- Material Simulator 6.0 C-APIs (Scenes 64..68 + Live .msreplay Scrubber) ---
PE3D_EXPORT void pe3d_set_powertrain_params(const char* mode, double torque_nm, double rpm, double oil_01, int gear_idx) {
  if (mode && mode[0]) g_app.pt_mode = mode;
  g_app.pt_torque = torque_nm; g_app.pt_rpm = rpm; g_app.pt_oil = oil_01; g_app.pt_gear = gear_idx;
  if (g_app.ready) g_app.rebuildPowertrain();
}
PE3D_EXPORT void pe3d_powertrain_shock() {
  if (!g_app.pt_sim) g_app.rebuildPowertrain();
  if (g_app.pt_sim) g_app.pt_sim->triggerClutchDumpShock();
}
PE3D_EXPORT const char* pe3d_powertrain_status_json() {
  if (!g_app.pt_sim) g_app.rebuildPowertrain();
  g_app.last_pt_json = g_app.pt_sim ? g_app.pt_sim->statusJson() : "{}";
  return g_app.last_pt_json.c_str();
}

PE3D_EXPORT void pe3d_set_cnc_voxel_params(int mat_idx, int tool_kind, double rpm, double ap_mm, double feed, int coolant) {
  g_app.cncv_mat = mat_idx; g_app.cncv_tool = tool_kind; g_app.cncv_rpm = rpm;
  g_app.cncv_ap = ap_mm; g_app.cncv_feed = feed; g_app.cncv_cool = (coolant != 0);
  if (g_app.ready) g_app.rebuildCncVoxel();
}
PE3D_EXPORT void pe3d_cnc_voxel_gcode(const char* gcode) {
  if (!g_app.cncv_sim) g_app.rebuildCncVoxel();
  if (g_app.cncv_sim && gcode && gcode[0]) g_app.cncv_sim->loadCustomGCode(gcode);
}
PE3D_EXPORT const char* pe3d_cnc_voxel_status_json() {
  if (!g_app.cncv_sim) g_app.rebuildCncVoxel();
  g_app.last_cncv_json = g_app.cncv_sim ? g_app.cncv_sim->statusJson() : "{}";
  return g_app.last_cncv_json.c_str();
}

PE3D_EXPORT void pe3d_set_armor_range_params(int preset_id, const char* proj_id, double obliq_deg, double vel_override) {
  g_app.armr_preset = preset_id;
  if (proj_id && proj_id[0]) g_app.armr_proj = proj_id;
  g_app.armr_obliq = obliq_deg; g_app.armr_vel = vel_override;
  if (g_app.ready) g_app.rebuildArmorRange();
}
PE3D_EXPORT void pe3d_armor_range_custom3(const char* m1, double t1, const char* m2, double t2, const char* m3, double t3) {
  if (!g_app.armr_sim) g_app.rebuildArmorRange();
  if (g_app.armr_sim) {
    g_app.armr_sim->setCustomStack({
        {ms::parseArmorLayerMaterial(m1 ? m1 : "sic"), t1},
        {ms::parseArmorLayerMaterial(m2 ? m2 : "nera"), t2},
        {ms::parseArmorLayerMaterial(m3 ? m3 : "rha"), t3},
    });
    ms::syncArmorRangeCutawayPEScene(g_app.armr_pe, *g_app.armr_sim);
  }
}
PE3D_EXPORT const char* pe3d_armor_range_status_json() {
  if (!g_app.armr_sim) g_app.rebuildArmorRange();
  g_app.last_armr_json = g_app.armr_sim ? g_app.armr_sim->statusJson() : "{}";
  return g_app.last_armr_json.c_str();
}

PE3D_EXPORT void pe3d_set_vlab_params(const char* test_id, const char* mat_name, double temp_c, double load_param) {
  if (test_id && test_id[0]) g_app.vlab_test = test_id;
  if (mat_name && mat_name[0]) g_app.vlab_mat = mat_name;
  g_app.vlab_temp = temp_c; g_app.vlab_load = load_param;
  if (g_app.ready) g_app.rebuildVirtualLab();
}
PE3D_EXPORT const char* pe3d_vlab_status_json() {
  if (!g_app.vlab_sim) g_app.rebuildVirtualLab();
  g_app.last_vlab_json = g_app.vlab_sim ? g_app.vlab_sim->statusJson() : "{}";
  return g_app.last_vlab_json.c_str();
}
PE3D_EXPORT const char* pe3d_vlab_export_json() {
  if (!g_app.vlab_sim) g_app.rebuildVirtualLab();
  g_app.last_export_buf = g_app.vlab_sim ? g_app.vlab_sim->exportCalibratedMaterialJson() : "{}";
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT void pe3d_set_crt5_params(const char* pat_id, double anode_kv, double mx, double my, double mag_mt) {
  const bool pat_changed = (pat_id && pat_id[0] && g_app.crt5_pat != pat_id);
  if (pat_id && pat_id[0]) g_app.crt5_pat = pat_id;
  g_app.crt5_kv = anode_kv; g_app.crt5_mx = mx; g_app.crt5_my = my; g_app.crt5_mt = mag_mt;
  if (!g_app.ready) return;
  if (!g_app.crt5_sim || pat_changed) {
    g_app.rebuildCrtV5();
  } else {
    g_app.crt5_sim->setMagnet(mx, my, mag_mt);
  }
}
PE3D_EXPORT void pe3d_crt5_degauss() {
  if (!g_app.crt5_sim) g_app.rebuildCrtV5();
  if (g_app.crt5_sim) g_app.crt5_sim->triggerDegauss();
}
PE3D_EXPORT void pe3d_crt5_implode() {
  if (!g_app.crt5_sim) g_app.rebuildCrtV5();
  if (g_app.crt5_sim) g_app.crt5_sim->triggerVacuumImplosion();
}
PE3D_EXPORT void pe3d_crt5_reset() {
  if (g_app.ready) g_app.rebuildCrtV5();
}
PE3D_EXPORT const char* pe3d_crt5_status_json() {
  if (!g_app.crt5_sim) g_app.rebuildCrtV5();
  g_app.last_crt5_json = g_app.crt5_sim ? g_app.crt5_sim->statusJson() : "{}";
  return g_app.last_crt5_json.c_str();
}
PE3D_EXPORT void pe3d_exj_set_scrub(double phase_01) {
  g_app.exj_anim = std::clamp(phase_01, 0.0, 1.0);
  if (!g_app.exj_ready) g_app.rebuildExj();
  if (g_app.exj_pe.scene) ms::syncExactJobReplayPEScene(g_app.exj_pe, g_app.exj_res, g_app.exj_anim);
}

// --- Material Simulator 7.0 C-APIs (Scenes 69..77 -> 78 Live PE 3D Scenes!) ---
PE3D_EXPORT void pe3d_set_cad7_params(const char* preset, const char* mat_name, double load_kn, double temp_c, int load_mode) {
  if (preset && preset[0]) g_app.cad7_preset = preset;
  if (mat_name && mat_name[0]) g_app.cad7_mat = mat_name;
  g_app.cad7_load = load_kn; g_app.cad7_temp = temp_c; g_app.cad7_mode = load_mode;
  if (g_app.ready) g_app.rebuildCad7();
}
PE3D_EXPORT int pe3d_cad7_load_stl_obj(const char* mesh_text, const char* file_name) {
  if (!g_app.cad7_sim) g_app.rebuildCad7();
  if (!g_app.cad7_sim || !mesh_text) return 0;
  const bool ok = g_app.cad7_sim->loadStlOrObjText(mesh_text, file_name ? file_name : "uploaded.stl");
  if (ok && g_app.cad7_pe.scene) ms::syncCadDropFracturePEScene(g_app.cad7_pe, *g_app.cad7_sim);
  return ok ? g_app.cad7_sim->summary().parsed_triangles : 0;
}
PE3D_EXPORT void pe3d_cad7_impact(double vel_m_s) {
  if (!g_app.cad7_sim) g_app.rebuildCad7();
  if (g_app.cad7_sim) g_app.cad7_sim->applyImpactPulse(vel_m_s);
}
PE3D_EXPORT const char* pe3d_cad7_status_json() {
  if (!g_app.cad7_sim) g_app.rebuildCad7();
  g_app.last_cad7_json = g_app.cad7_sim ? g_app.cad7_sim->statusJson() : "{}";
  return g_app.last_cad7_json.c_str();
}

PE3D_EXPORT void pe3d_set_bld7_params(const char* sys, const char* soil, int stories, int piles, double pile_len, double balc_mm, double snow, double pga) {
  const bool topo_changed = (sys && sys[0] && g_app.bld7_sys != sys) ||
                            (soil && soil[0] && g_app.bld7_soil != soil) ||
                            (stories != g_app.bld7_stories) || (piles != g_app.bld7_piles) ||
                            (std::abs(pile_len - g_app.bld7_pile_len) > 0.1);
  if (sys && sys[0]) g_app.bld7_sys = sys;
  if (soil && soil[0]) g_app.bld7_soil = soil;
  g_app.bld7_stories = stories; g_app.bld7_piles = piles; g_app.bld7_pile_len = pile_len;
  g_app.bld7_balc_mm = balc_mm; g_app.bld7_snow = snow; g_app.bld7_pga = pga;
  if (!g_app.ready) return;
  if (!g_app.bld7_sim || topo_changed) g_app.rebuildBld7();
  else g_app.bld7_sim->updateLiveLoading(snow, pga, balc_mm);
}
PE3D_EXPORT void pe3d_bld7_demolish() {
  if (!g_app.bld7_sim) g_app.rebuildBld7();
  if (g_app.bld7_sim) g_app.bld7_sim->triggerColumnDemolition();
}
PE3D_EXPORT void pe3d_bld7_reset() {
  if (g_app.ready) g_app.rebuildBld7();
}
PE3D_EXPORT const char* pe3d_bld7_status_json() {
  if (!g_app.bld7_sim) g_app.rebuildBld7();
  g_app.last_bld7_json = g_app.bld7_sim ? g_app.bld7_sim->statusJson() : "{}";
  return g_app.last_bld7_json.c_str();
}

PE3D_EXPORT void pe3d_set_press7_params(const char* spec, double max_t, double speed_mm_s, int drop_mode) {
  if (spec && spec[0]) g_app.prs7_spec = spec;
  g_app.prs7_tonnes = max_t; g_app.prs7_speed = speed_mm_s; g_app.prs7_drop = (drop_mode != 0);
  if (g_app.ready) g_app.rebuildPress7();
}
PE3D_EXPORT const char* pe3d_press7_status_json() {
  if (!g_app.prs7_sim) g_app.rebuildPress7();
  g_app.last_prs7_json = g_app.prs7_sim ? g_app.prs7_sim->statusJson() : "{}";
  return g_app.last_prs7_json.c_str();
}

PE3D_EXPORT void pe3d_set_tank7_params(const char* ammo, const char* zone, double range_m, double az_deg, int era_on) {
  if (ammo && ammo[0]) g_app.tnk7_ammo = ammo;
  if (zone && zone[0]) g_app.tnk7_zone = zone;
  g_app.tnk7_range = range_m; g_app.tnk7_az = az_deg; g_app.tnk7_era = (era_on != 0);
  if (g_app.ready) g_app.rebuildTank7();
}
PE3D_EXPORT const char* pe3d_tank7_status_json() {
  if (!g_app.tnk7_sim) g_app.rebuildTank7();
  g_app.last_tnk7_json = g_app.tnk7_sim ? g_app.tnk7_sim->statusJson() : "{}";
  return g_app.last_tnk7_json.c_str();
}

PE3D_EXPORT void pe3d_set_asphalt7_params(const char* convoy, double temp_c, double water_01, int cycles, int brake_on, double speed_kmh) {
  const bool rebuild = (convoy && convoy[0] && g_app.asp7_conv != convoy) ||
                       (std::abs(water_01 - g_app.asp7_water) > 0.05) || (cycles != g_app.asp7_cyc);
  if (convoy && convoy[0]) g_app.asp7_conv = convoy;
  g_app.asp7_temp = temp_c; g_app.asp7_water = water_01; g_app.asp7_cyc = cycles;
  g_app.asp7_brake = (brake_on != 0); g_app.asp7_spd = speed_kmh;
  if (!g_app.ready) return;
  if (!g_app.asp7_sim || rebuild) g_app.rebuildAsphalt7();
  else g_app.asp7_sim->updateLiveTraffic(temp_c, g_app.asp7_brake, speed_kmh);
}
PE3D_EXPORT const char* pe3d_asphalt7_status_json() {
  if (!g_app.asp7_sim) g_app.rebuildAsphalt7();
  g_app.last_asp7_json = g_app.asp7_sim ? g_app.asp7_sim->statusJson() : "{}";
  return g_app.last_asp7_json.c_str();
}

PE3D_EXPORT void pe3d_set_soft7_params(const char* scen, double load_val, double moist_pct) {
  if (scen && scen[0]) g_app.sft7_scen = scen;
  g_app.sft7_load = load_val; g_app.sft7_moist = moist_pct;
  if (g_app.ready) g_app.rebuildSoft7();
}
PE3D_EXPORT const char* pe3d_soft7_status_json() {
  if (!g_app.sft7_sim) g_app.rebuildSoft7();
  g_app.last_sft7_json = g_app.sft7_sim ? g_app.sft7_sim->statusJson() : "{}";
  return g_app.last_sft7_json.c_str();
}

PE3D_EXPORT void pe3d_set_dev7_params(const char* mode, double drive, double load, int fault) {
  if (mode && mode[0]) g_app.dev7_mode = mode;
  g_app.dev7_drive = drive; g_app.dev7_load = load; g_app.dev7_fault = (fault != 0);
  if (g_app.ready) g_app.rebuildDev7();
}
PE3D_EXPORT const char* pe3d_dev7_status_json() {
  if (!g_app.dev7_sim) g_app.rebuildDev7();
  g_app.last_dev7_json = g_app.dev7_sim ? g_app.dev7_sim->statusJson() : "{}";
  return g_app.last_dev7_json.c_str();
}

PE3D_EXPORT void pe3d_set_exact7_params(const char* bench, double tol_pct) {
  if (bench && bench[0]) g_app.ex7_bench = bench;
  g_app.ex7_tol = tol_pct;
  if (g_app.ready) g_app.rebuildExact7();
}
PE3D_EXPORT const char* pe3d_exact7_status_json() {
  if (!g_app.ex7_sim) g_app.rebuildExact7();
  g_app.last_ex7_json = g_app.ex7_sim ? g_app.ex7_sim->statusJson() : "{}";
  return g_app.last_ex7_json.c_str();
}
PE3D_EXPORT const char* pe3d_exact7_report_md() {
  if (!g_app.ex7_sim) g_app.rebuildExact7();
  g_app.last_export_buf = g_app.ex7_sim ? g_app.ex7_sim->engineeringReportMarkdown() : "";
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT int pe3d_map7_add(int kind, double x, double z, const char* mat) {
  if (!g_app.map7_sim) g_app.rebuildMap7();
  const int id = g_app.map7_sim ? g_app.map7_sim->addEntity(
      static_cast<ms::MapEntityKind>(std::clamp(kind, 0, 5)), x, z, mat ? mat : "Concrete C40") : 0;
  if (g_app.map7_sim && g_app.map7_pe.scene) ms::syncDriveSimMapEditorPEScene(g_app.map7_pe, *g_app.map7_sim);
  return id;
}
PE3D_EXPORT void pe3d_map7_action(int act) {
  if (!g_app.map7_sim) g_app.rebuildMap7();
  if (!g_app.map7_sim) return;
  if (act == 1) (void)g_app.map7_sim->undo();
  else if (act == 2) (void)g_app.map7_sim->redo();
  else if (act == 3) g_app.map7_sim->triggerMapDestruction(0.0, 0.0, 2.8);
  else g_app.map7_sim->loadDefaultWorld();
  if (g_app.map7_pe.scene) ms::syncDriveSimMapEditorPEScene(g_app.map7_pe, *g_app.map7_sim);
}
PE3D_EXPORT const char* pe3d_map7_status_json() {
  if (!g_app.map7_sim) g_app.rebuildMap7();
  g_app.last_map7_json = g_app.map7_sim ? g_app.map7_sim->statusJson() : "{}";
  return g_app.last_map7_json.c_str();
}
PE3D_EXPORT const char* pe3d_map7_export_fspatch() {
  if (!g_app.map7_sim) g_app.rebuildMap7();
  g_app.last_export_buf = g_app.map7_sim ? g_app.map7_sim->exportFsPatchJson() : "{}";
  return g_app.last_export_buf.c_str();
}

// --- Material Simulator 8.0 C-APIs (Scenes 78..85 -> 86 Live PE 3D Scenes!) ---
PE3D_EXPORT void pe3d_set_sfem8_params(const char* preset, const char* bc, const char* mat, double load_kn, int tet10) {
  if (preset && preset[0]) g_app.sfem8_preset = preset;
  if (bc && bc[0]) g_app.sfem8_bc = bc;
  if (mat && mat[0]) g_app.sfem8_mat = mat;
  g_app.sfem8_load = load_kn; g_app.sfem8_tet10 = (tet10 != 0);
  if (g_app.ready) g_app.rebuildSfem8();
}
PE3D_EXPORT const char* pe3d_sfem8_status_json() {
  if (!g_app.sfem8_sim) g_app.rebuildSfem8();
  g_app.last_sfem8_json = g_app.sfem8_sim ? g_app.sfem8_sim->statusJson() : "{}";
  return g_app.last_sfem8_json.c_str();
}
PE3D_EXPORT const char* pe3d_sfem8_export_vtu() {
  if (!g_app.sfem8_sim) g_app.rebuildSfem8();
  g_app.last_export_buf = g_app.sfem8_sim ? g_app.sfem8_sim->exportParaViewVtuXml() : "";
  return g_app.last_export_buf.c_str();
}
PE3D_EXPORT int pe3d_sfem8_load_glb_or_stl(const std::uint8_t* data, int byte_len) {
  if (!data || byte_len < 20) return 0;
  if (!g_app.sfem8_sim) g_app.rebuildSfem8();
  if (!g_app.sfem8_sim) return 0;
  std::vector<std::uint8_t> bytes(data, data + static_cast<std::size_t>(byte_len));
  // Check for glTF 2.0 binary GLB ("glTF" magic): render live via Progressive Engine fs::gltf::parseGlb!
  if (bytes[0] == 'g' && bytes[1] == 'l' && bytes[2] == 'T' && bytes[3] == 'F') {
    const auto st = g_app.sfem8_sim->importGlbOrGltf(bytes);
    (void)g_app.sfem8_sim->solve();
    if (g_app.sfem8_pe.scene) {
      fs::gltf::Model model;
      std::string why;
      if (fs::gltf::parseGlb(bytes, model, &why)) {
        if (g_app.sfem8_glb_overlay) g_app.sfem8_pe.scene->remove(g_app.sfem8_glb_overlay);
        g_app.sfem8_glb_overlay = fs::gltf::buildObject(model);
        if (g_app.sfem8_glb_overlay) {
          const double span = std::max({0.05, model.box[3] - model.box[0], model.box[4] - model.box[1], model.box[5] - model.box[2]});
          const double sc = 0.85 / span;
          g_app.sfem8_glb_overlay->scale.set(sc, sc, sc);
          g_app.sfem8_glb_overlay->position.set(0.30, 0.04, 0.04);
          g_app.sfem8_pe.scene->add(g_app.sfem8_glb_overlay);
          for (auto& m : g_app.sfem8_pe.meshes) m->visible = false;
          g_app.sfem8_pe.scene->updateMatrixWorld(true);
        }
        return static_cast<int>(model.triangles > 0 ? model.triangles : st.triangles);
      }
    }
    return st.valid ? st.triangles : 0;
  }
  const auto st = g_app.sfem8_sim->importBinaryStl(bytes);
  if (st.valid) {
    (void)g_app.sfem8_sim->solve();
    if (g_app.sfem8_pe.scene) ms::syncSparseFemModal3DPEScene(g_app.sfem8_pe, *g_app.sfem8_sim, 0.0);
    return st.triangles;
  }
  return 0;
}

PE3D_EXPORT void pe3d_set_dest8_params(const char* tool, double power) {
  if (tool && tool[0]) g_app.dest8_tool = tool;
  g_app.dest8_power = power;
  if (g_app.ready) g_app.rebuildDest8();
}
PE3D_EXPORT int pe3d_dest8_spawn(int kind, double x, double y, double z) {
  if (!g_app.dest8_sim) g_app.rebuildDest8();
  const int id = g_app.dest8_sim ? g_app.dest8_sim->spawnActor(
      static_cast<ms::ArenaActorKind>(std::clamp(kind, 0, 5)), x, y, z) : 0;
  if (g_app.dest8_sim && g_app.dest8_pe.scene) ms::syncUnifiedDestruction3DPEScene(g_app.dest8_pe, *g_app.dest8_sim);
  return id;
}
PE3D_EXPORT const char* pe3d_dest8_status_json() {
  if (!g_app.dest8_sim) g_app.rebuildDest8();
  g_app.last_dest8_json = g_app.dest8_sim ? g_app.dest8_sim->statusJson() : "{}";
  return g_app.last_dest8_json.c_str();
}

PE3D_EXPORT void pe3d_set_code8_params(const char* elem, double span_m, double thick_mm, double load_kpa, double fck_mpa) {
  if (elem && elem[0]) g_app.code8_elem = elem;
  g_app.code8_span = span_m; g_app.code8_thick = thick_mm; g_app.code8_load = load_kpa; g_app.code8_fck = fck_mpa;
  if (g_app.ready) g_app.rebuildCode8();
}
PE3D_EXPORT const char* pe3d_code8_status_json() {
  if (!g_app.code8_sim) g_app.rebuildCode8();
  g_app.last_code8_json = g_app.code8_sim ? g_app.code8_sim->statusJson() : "{}";
  return g_app.last_code8_json.c_str();
}
PE3D_EXPORT const char* pe3d_code8_dossier_html() {
  if (!g_app.code8_sim) g_app.rebuildCode8();
  g_app.last_export_buf = g_app.code8_sim ? g_app.code8_sim->exportEngineeringDossierHtml() : "";
  return g_app.last_export_buf.c_str();
}

PE3D_EXPORT void pe3d_set_veh8_params(const char* proto, const char* alloy, double speed_kmh, double mass_kg, int cage_on) {
  if (proto && proto[0]) g_app.veh8_proto = proto;
  if (alloy && alloy[0]) g_app.veh8_alloy = alloy;
  g_app.veh8_speed = speed_kmh; g_app.veh8_mass = mass_kg; g_app.veh8_cage = (cage_on != 0);
  if (g_app.ready) g_app.rebuildVeh8();
}
PE3D_EXPORT const char* pe3d_veh8_status_json() {
  if (!g_app.veh8_sim) g_app.rebuildVeh8();
  g_app.last_veh8_json = g_app.veh8_sim ? g_app.veh8_sim->statusJson() : "{}";
  return g_app.last_veh8_json.c_str();
}

PE3D_EXPORT void pe3d_set_mega8_params(const char* scen, double wind_head, double dim_m, int mit_on) {
  if (scen && scen[0]) g_app.mega8_scen = scen;
  g_app.mega8_val = wind_head; g_app.mega8_dim = dim_m; g_app.mega8_mit = (mit_on != 0);
  if (g_app.ready) g_app.rebuildMega8();
}
PE3D_EXPORT const char* pe3d_mega8_status_json() {
  if (!g_app.mega8_sim) g_app.rebuildMega8();
  g_app.last_mega8_json = g_app.mega8_sim ? g_app.mega8_sim->statusJson() : "{}";
  return g_app.last_mega8_json.c_str();
}

PE3D_EXPORT void pe3d_set_aero8_params(const char* scen, double p1, double p2, int adv_mat) {
  if (scen && scen[0]) g_app.aero8_scen = scen;
  g_app.aero8_p1 = p1; g_app.aero8_p2 = p2; g_app.aero8_adv = (adv_mat != 0);
  if (g_app.ready) g_app.rebuildAero8();
}
PE3D_EXPORT const char* pe3d_aero8_status_json() {
  if (!g_app.aero8_sim) g_app.rebuildAero8();
  g_app.last_aero8_json = g_app.aero8_sim ? g_app.aero8_sim->statusJson() : "{}";
  return g_app.last_aero8_json.c_str();
}

PE3D_EXPORT void pe3d_set_qtb8_params(const char* mode, double p1, double p2, int shield_on) {
  if (mode && mode[0]) g_app.qtb8_mode = mode;
  g_app.qtb8_p1 = p1; g_app.qtb8_p2 = p2; g_app.qtb8_shield = (shield_on != 0);
  if (g_app.ready) g_app.rebuildQtb8();
}
PE3D_EXPORT const char* pe3d_qtb8_status_json() {
  if (!g_app.qtb8_sim) g_app.rebuildQtb8();
  g_app.last_qtb8_json = g_app.qtb8_sim ? g_app.qtb8_sim->statusJson() : "{}";
  return g_app.last_qtb8_json.c_str();
}

PE3D_EXPORT void pe3d_set_fit8_params(const char* model, double noise_pct) {
  if (model && model[0]) g_app.fit8_model = model;
  g_app.fit8_noise = noise_pct;
  if (g_app.ready) g_app.rebuildFit8();
}
PE3D_EXPORT int pe3d_fit8_load_csv(const char* csv_text) {
  if (!g_app.fit8_sim) g_app.rebuildFit8();
  const int n = (g_app.fit8_sim && csv_text) ? g_app.fit8_sim->loadExperimentalCsv(csv_text) : 0;
  if (g_app.fit8_sim && g_app.fit8_pe.scene) ms::syncLabCurveFittingPEScene(g_app.fit8_pe, *g_app.fit8_sim);
  return n;
}
PE3D_EXPORT const char* pe3d_fit8_status_json() {
  if (!g_app.fit8_sim) g_app.rebuildFit8();
  g_app.last_fit8_json = g_app.fit8_sim ? g_app.fit8_sim->statusJson() : "{}";
  return g_app.last_fit8_json.c_str();
}
PE3D_EXPORT const char* pe3d_fit8_export_lsdyna() {
  if (!g_app.fit8_sim) g_app.rebuildFit8();
  g_app.last_export_buf = g_app.fit8_sim ? g_app.fit8_sim->exportLsDynaCard() : "";
  return g_app.last_export_buf.c_str();
}
PE3D_EXPORT const char* pe3d_fit8_export_abaqus() {
  if (!g_app.fit8_sim) g_app.rebuildFit8();
  g_app.last_export_buf = g_app.fit8_sim ? g_app.fit8_sim->exportAbaqusCard() : "";
  return g_app.last_export_buf.c_str();
}

// --- Metal Tube Shell Mechanics & DriveSim Roadside Impact C-APIs (Scenes 86..87 -> 88 Live PE 3D Scenes!) ---
PE3D_EXPORT void pe3d_set_tube9_params(const char* mode, const char* section, const char* alloy,
                                       double d_mm, double t_mm, double load_01, double twist_ratio, double press_mpa) {
  if (mode && mode[0]) g_app.tube9_mode = mode;
  if (section && section[0]) g_app.tube9_sec = section;
  if (alloy && alloy[0]) g_app.tube9_alloy = alloy;
  g_app.tube9_d_mm = d_mm; g_app.tube9_t_mm = t_mm;
  g_app.tube9_load = load_01; g_app.tube9_twist = twist_ratio; g_app.tube9_press = press_mpa;
  if (g_app.ready) g_app.rebuildTube9();
}
PE3D_EXPORT const char* pe3d_tube9_status_json() {
  if (!g_app.tube9_sim) g_app.rebuildTube9();
  g_app.last_tube9_json = g_app.tube9_sim ? g_app.tube9_sim->statusJson() : "{}";
  return g_app.last_tube9_json.c_str();
}
PE3D_EXPORT void pe3d_set_roadside9_params(const char* prop, const char* foundation, const char* vehicle,
                                           double speed_kmh, double offset_m, double bumper_h_m) {
  if (prop && prop[0]) g_app.road9_prop = prop;
  if (foundation && foundation[0]) g_app.road9_found = foundation;
  if (vehicle && vehicle[0]) g_app.road9_veh = vehicle;
  g_app.road9_speed = speed_kmh; g_app.road9_offset = offset_m; g_app.road9_bh = bumper_h_m;
  if (g_app.ready) g_app.rebuildRoad9();
}
PE3D_EXPORT const char* pe3d_roadside9_status_json() {
  if (!g_app.road9_sim) g_app.rebuildRoad9();
  g_app.last_road9_json = g_app.road9_sim ? g_app.road9_sim->statusJson() : "{}";
  return g_app.last_road9_json.c_str();
}
PE3D_EXPORT void pe3d_set_stop9_params(const char* variant, const char* angle_mode, const char* vehicle,
                                       const char* anchor, double speed_kmh, double width_m, int esg_walls) {
  if (variant && variant[0]) g_app.stop9_var = variant;
  if (angle_mode && angle_mode[0]) g_app.stop9_ang = angle_mode;
  if (vehicle && vehicle[0]) g_app.stop9_veh = vehicle;
  if (anchor && anchor[0]) g_app.stop9_anc = anchor;
  g_app.stop9_speed = speed_kmh; g_app.stop9_width = width_m; g_app.stop9_esg = (esg_walls != 0);
  if (g_app.ready) g_app.rebuildStop9();
}
PE3D_EXPORT const char* pe3d_stop9_status_json() {
  if (!g_app.stop9_sim) g_app.rebuildStop9();
  g_app.last_stop9_json = g_app.stop9_sim ? g_app.stop9_sim->statusJson() : "{}";
  return g_app.last_stop9_json.c_str();
}
PE3D_EXPORT void pe3d_set_glass9_params(const char* glass, const char* impactor, double energy_scale,
                                        double temp_c, double thick_mm, int tint_film) {
  if (glass && glass[0]) g_app.glass9_mat = glass;
  if (impactor && impactor[0]) g_app.glass9_imp = impactor;
  g_app.glass9_energy = energy_scale; g_app.glass9_temp = temp_c;
  g_app.glass9_thick = thick_mm; g_app.glass9_tint = (tint_film != 0);
  if (g_app.ready) g_app.rebuildGlass9();
}
PE3D_EXPORT void pe3d_glass9_strike(double u, double v) {
  if (!g_app.glass9_sim) g_app.rebuildGlass9();
  if (!g_app.glass9_sim) return;
  g_app.glass9_sim->strikeUv(u, v);
  (void)g_app.glass9_sim->step(0.016);
  if (g_app.glass9_pe.scene) ms::syncGlassFracture3DPEScene(g_app.glass9_pe, *g_app.glass9_sim);
}
PE3D_EXPORT const char* pe3d_glass9_status_json() {
  if (!g_app.glass9_sim) g_app.rebuildGlass9();
  g_app.last_glass9_json = g_app.glass9_sim ? g_app.glass9_sim->statusJson() : "{}";
  return g_app.last_glass9_json.c_str();
}
PE3D_EXPORT void pe3d_set_press9_params(const char* specimen, double tonnage_t, double speed_mms, int cycle_retract) {
  if (specimen && specimen[0]) g_app.press9_spec = specimen;
  g_app.press9_tonnage = tonnage_t;
  g_app.press9_speed = speed_mms;
  g_app.press9_retract = (cycle_retract != 0);
  if (g_app.ready) g_app.rebuildPress9();
}
PE3D_EXPORT const char* pe3d_press9_status_json() {
  if (!g_app.press9_sim) g_app.rebuildPress9();
  g_app.last_press9_json = g_app.press9_sim ? g_app.press9_sim->statusJson() : "{}";
  return g_app.last_press9_json.c_str();
}

// --- Material Simulator 10.1 Wave A C-APIs: Renault FT-17 Ballistics 5.0 (Scene 91) & Brick/Rebar Collapse 2.0 (Scene 92) ---
PE3D_EXPORT void pe3d_set_ft10_params(const char* proj, const char* armor, const char* zone,
                                      double obliq_deg, double range_m, int xray_on) {
  if (proj && proj[0]) g_app.ft10_proj = proj;
  if (armor && armor[0]) g_app.ft10_armor = armor;
  if (zone && zone[0]) g_app.ft10_zone = zone;
  g_app.ft10_obliq = obliq_deg;
  g_app.ft10_range = range_m;
  g_app.ft10_xray = (xray_on != 0);
  if (g_app.ready) g_app.rebuildFt10();
}
PE3D_EXPORT const char* pe3d_ft10_status_json() {
  if (!g_app.ft10_sim) g_app.rebuildFt10();
  g_app.last_ft10_json = g_app.ft10_sim ? g_app.ft10_sim->statusJson() : "{}";
  return g_app.last_ft10_json.c_str();
}
PE3D_EXPORT void pe3d_set_rebar10_params(const char* preset, double live_kpa, double rebar_pct,
                                         double mortar_mpa, int auto_knockout) {
  if (preset && preset[0]) g_app.rebar10_preset = preset;
  g_app.rebar10_load = live_kpa;
  g_app.rebar10_ratio = rebar_pct;
  g_app.rebar10_grade = mortar_mpa;
  g_app.rebar10_auto = (auto_knockout != 0);
  if (g_app.ready) g_app.rebuildRebar10();
}
PE3D_EXPORT int pe3d_rebar10_knockout(int block_id) {
  if (!g_app.rebar10_sim) g_app.rebuildRebar10();
  if (!g_app.rebar10_sim) return 0;
  g_app.rebar10_user_interacted = true;
  const bool ok = g_app.rebar10_sim->knockoutBlock(block_id);
  (void)g_app.rebar10_sim->step(0.016);
  if (g_app.rebar10_pe.scene) ms::syncStructuralCollapseRebarPEScene(g_app.rebar10_pe, *g_app.rebar10_sim);
  return ok ? 1 : 0;
}
PE3D_EXPORT const char* pe3d_rebar10_status_json() {
  if (!g_app.rebar10_sim) g_app.rebuildRebar10();
  g_app.last_rebar10_json = g_app.rebar10_sim ? g_app.rebar10_sim->statusJson() : "{}";
  return g_app.last_rebar10_json.c_str();
}

// --- Material Simulator 11.0 C-APIs: DriveSim High+ Trees (Poly Haven GLBs) vs Blast Wave (Scene 93) ---
PE3D_EXPORT int pe3d_load_drivesim_tree_glb(int species_kind, const std::uint8_t* ptr, int size) {
  if (!ptr || size <= 24) return 0;
  const bool ok = ms::registerDriveSimTreeGlb(species_kind, ptr, static_cast<std::size_t>(size));
  if (ok && g_app.tb11_sim && g_app.tb11_pe.scene) {
    ms::syncTreeBlastWave3DPEScene(g_app.tb11_pe, *g_app.tb11_sim);
  }
  if (ok && g_app.ub12_sim && g_app.ub12_pe.scene) {
    ms::syncUrbanBlastWave3DPEScene(g_app.ub12_pe, *g_app.ub12_sim);
  }
  if (ok && g_app.ug13_sim && g_app.ug13_pe.scene) {
    ms::syncUndergroundBlast3DPEScene(g_app.ug13_pe, *g_app.ug13_sim);
  }
  if (ok && g_app.kr14_sim && g_app.kr14_pe.scene) {
    ms::syncKilometerRift3DPEScene(g_app.kr14_pe, *g_app.kr14_sim);
  }
  return ok ? 1 : 0;
}
PE3D_EXPORT int pe3d_drivesim_tree_glb_mask() {
  return ms::driveSimTreeGlbLoadedMask();
}
PE3D_EXPORT void pe3d_set_tree_blast11_params(const char* preset, const char* layout,
                                              double yield_kg, double hob_m, double soil_firmness) {
  const bool layout_changed = (layout && layout[0] && g_app.tb11_layout != layout);
  const bool preset_changed = (preset && preset[0] && g_app.tb11_preset != preset);
  if (preset && preset[0]) g_app.tb11_preset = preset;
  if (layout && layout[0]) g_app.tb11_layout = layout;
  g_app.tb11_yield_kg = yield_kg;
  g_app.tb11_hob_m = hob_m;
  g_app.tb11_soil = soil_firmness;
  if (g_app.ready) {
    if (!g_app.tb11_sim || layout_changed || preset_changed) {
      g_app.rebuildTreeBlast11();
    } else {
      g_app.tb11_sim->setLiveParams(yield_kg, hob_m, soil_firmness);
    }
  }
}
PE3D_EXPORT void pe3d_tree_blast11_detonate(double x, double z) {
  if (!g_app.tb11_sim) g_app.rebuildTreeBlast11();
  if (!g_app.tb11_sim) return;
  g_app.tb11_user_interacted = true;
  g_app.tb11_sim->detonateAt(x, z);
  (void)g_app.tb11_sim->step(0.016);
  if (g_app.tb11_pe.scene) ms::syncTreeBlastWave3DPEScene(g_app.tb11_pe, *g_app.tb11_sim);
}
PE3D_EXPORT void pe3d_tree_blast11_reset() {
  if (!g_app.ready) return;
  if (!g_app.tb11_sim) g_app.rebuildTreeBlast11();
  if (g_app.tb11_sim) {
    g_app.tb11_user_interacted = true;
    g_app.tb11_sim->armIntactForest();
    if (g_app.tb11_pe.scene) ms::syncTreeBlastWave3DPEScene(g_app.tb11_pe, *g_app.tb11_sim);
  }
}
PE3D_EXPORT const char* pe3d_tree_blast11_status_json() {
  if (!g_app.tb11_sim) g_app.rebuildTreeBlast11();
  g_app.last_tb11_json = g_app.tb11_sim ? g_app.tb11_sim->statusJson() : "{}";
  return g_app.last_tb11_json.c_str();
}

// --- Material Simulator 12.0 C-APIs: Complex Industrial & Residential Quarter vs East Blast Wave (Scene 94) ---
PE3D_EXPORT void pe3d_set_urban_blast12_params(const char* preset, double yield_tons,
                                               double standoff_m, double strength) {
  const bool preset_changed = (preset && preset[0] && g_app.ub12_preset != preset);
  if (preset && preset[0]) g_app.ub12_preset = preset;
  g_app.ub12_yield_t = yield_tons;
  g_app.ub12_standoff_m = standoff_m;
  g_app.ub12_strength = strength;
  if (g_app.ready) {
    if (!g_app.ub12_sim || preset_changed) {
      g_app.rebuildUrbanBlast12();
    } else {
      g_app.ub12_sim->setLiveParams(yield_tons, standoff_m, strength);
    }
  }
}
PE3D_EXPORT void pe3d_urban_blast12_detonate() {
  if (!g_app.ub12_sim) g_app.rebuildUrbanBlast12();
  if (!g_app.ub12_sim) return;
  g_app.ub12_user_interacted = true;
  g_app.ub12_sim->detonateFromEast();
  (void)g_app.ub12_sim->step(0.016);
  if (g_app.ub12_pe.scene) ms::syncUrbanBlastWave3DPEScene(g_app.ub12_pe, *g_app.ub12_sim);
}
PE3D_EXPORT void pe3d_urban_blast12_reset() {
  if (!g_app.ready) return;
  if (!g_app.ub12_sim) g_app.rebuildUrbanBlast12();
  if (g_app.ub12_sim) {
    g_app.ub12_user_interacted = true;
    g_app.ub12_sim->armIntactDistrict();
    if (g_app.ub12_pe.scene) ms::syncUrbanBlastWave3DPEScene(g_app.ub12_pe, *g_app.ub12_sim);
  }
}
PE3D_EXPORT void pe3d_urban_blast12_set_view(int view_idx) {
  g_app.ub12_view = std::clamp(view_idx, 0, 2);
  g_app.orbit.target_yaw = (g_app.ub12_view == 1) ? 0.14 : ((g_app.ub12_view == 2) ? -0.10 : 0.06);
  g_app.orbit.target_pitch = (g_app.ub12_view == 0) ? 0.28 : 0.22;
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_urban_blast12_status_json() {
  if (!g_app.ub12_sim) g_app.rebuildUrbanBlast12();
  g_app.last_ub12_json = g_app.ub12_sim ? g_app.ub12_sim->statusJson() : "{}";
  return g_app.last_ub12_json.c_str();
}

// --- Material Simulator 13.0 C-APIs: Powerful Underground Explosion Cutaway, Factory & Cratering (Scene 95) ---
PE3D_EXPORT void pe3d_set_underground_blast13_params(const char* preset, const char* rock,
                                                     const char* facility, double yield_tons, double dob_m) {
  const bool preset_changed = (preset && preset[0] && g_app.ug13_preset != preset);
  const bool rock_changed = (rock && rock[0] && g_app.ug13_rock != rock);
  const bool fac_changed = (facility && facility[0] && g_app.ug13_facility != facility);
  if (preset && preset[0]) g_app.ug13_preset = preset;
  if (rock && rock[0]) g_app.ug13_rock = rock;
  if (facility && facility[0]) g_app.ug13_facility = facility;
  g_app.ug13_yield_t = yield_tons;
  g_app.ug13_dob_m = dob_m;
  if (g_app.ready) {
    if (!g_app.ug13_sim || preset_changed || rock_changed || fac_changed) {
      g_app.rebuildUndergroundBlast13();
    } else {
      g_app.ug13_sim->setLiveParams(yield_tons, dob_m,
                                    ms::parseUndergroundRockType(g_app.ug13_rock),
                                    ms::parseUndergroundFacilityKind(g_app.ug13_facility));
    }
  }
}
PE3D_EXPORT void pe3d_underground_blast13_detonate() {
  if (!g_app.ug13_sim) g_app.rebuildUndergroundBlast13();
  if (!g_app.ug13_sim) return;
  g_app.ug13_user_interacted = true;
  g_app.ug13_sim->detonate();
  (void)g_app.ug13_sim->step(0.016);
  if (g_app.ug13_pe.scene) ms::syncUndergroundBlast3DPEScene(g_app.ug13_pe, *g_app.ug13_sim);
}
PE3D_EXPORT void pe3d_underground_blast13_reset() {
  if (!g_app.ready) return;
  if (!g_app.ug13_sim) g_app.rebuildUndergroundBlast13();
  if (g_app.ug13_sim) {
    g_app.ug13_user_interacted = true;
    g_app.ug13_sim->armIntactSite();
    if (g_app.ug13_pe.scene) ms::syncUndergroundBlast3DPEScene(g_app.ug13_pe, *g_app.ug13_sim);
  }
}
PE3D_EXPORT void pe3d_underground_blast13_set_view(int view_idx) {
  g_app.ug13_view = std::clamp(view_idx, 0, 3);
  if (g_app.ug13_pe.scene) {
    ms::setUndergroundBlastCameraView(g_app.ug13_pe, g_app.ug13_view);
    if (g_app.ug13_sim) ms::syncUndergroundBlast3DPEScene(g_app.ug13_pe, *g_app.ug13_sim);
  }
  g_app.orbit.target_yaw = (g_app.ug13_view == 1) ? 0.16 : ((g_app.ug13_view == 3) ? 0.18 : ((g_app.ug13_view == 2) ? 0.08 : 0.12));
  g_app.orbit.target_pitch = (g_app.ug13_view == 1) ? 0.38 : ((g_app.ug13_view == 3) ? 0.22 : ((g_app.ug13_view == 2) ? 0.10 : 0.24));
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_underground_blast13_status_json() {
  if (!g_app.ug13_sim) g_app.rebuildUndergroundBlast13();
  g_app.last_ug13_json = g_app.ug13_sim ? g_app.ug13_sim->statusJson() : "{}";
  return g_app.last_ug13_json.c_str();
}

// --- Material Simulator 14.0 C-APIs: 1-Kilometer Earth Rift & Directional Mega-Blast (Scene 96) ---
PE3D_EXPORT void pe3d_set_kilometer_rift14_params(const char* tech, double yield_kt,
                                                  double length_m, double dob_m, double delay_s) {
  const bool tech_changed = (tech && tech[0] && g_app.kr14_tech != tech);
  if (tech && tech[0]) g_app.kr14_tech = tech;
  g_app.kr14_yield_kt = yield_kt;
  g_app.kr14_len_m = length_m;
  g_app.kr14_dob_m = dob_m;
  g_app.kr14_delay_s = delay_s;
  if (g_app.ready) {
    if (!g_app.kr14_sim || tech_changed) {
      g_app.rebuildKilometerRift14();
    } else {
      g_app.kr14_sim->setLiveParams(yield_kt, length_m, dob_m, delay_s);
    }
  }
}
PE3D_EXPORT void pe3d_kilometer_rift14_detonate() {
  if (!g_app.kr14_sim) g_app.rebuildKilometerRift14();
  if (!g_app.kr14_sim) return;
  g_app.kr14_user_interacted = true;
  g_app.kr14_sim->detonate();
  (void)g_app.kr14_sim->step(0.016);
  if (g_app.kr14_pe.scene) ms::syncKilometerRift3DPEScene(g_app.kr14_pe, *g_app.kr14_sim);
}
PE3D_EXPORT void pe3d_kilometer_rift14_reset() {
  if (!g_app.ready) return;
  if (!g_app.kr14_sim) g_app.rebuildKilometerRift14();
  if (g_app.kr14_sim) {
    g_app.kr14_user_interacted = true;
    g_app.kr14_sim->armIntactTerrain();
    if (g_app.kr14_pe.scene) ms::syncKilometerRift3DPEScene(g_app.kr14_pe, *g_app.kr14_sim);
  }
}
PE3D_EXPORT void pe3d_kilometer_rift14_set_view(int view_idx) {
  g_app.kr14_view = std::clamp(view_idx, 0, 3);
  if (g_app.kr14_pe.scene) {
    ms::setKilometerRiftCameraView(g_app.kr14_pe, g_app.kr14_view);
    if (g_app.kr14_sim) ms::syncKilometerRift3DPEScene(g_app.kr14_pe, *g_app.kr14_sim);
  }
  if (g_app.kr14_view == 1) {
    g_app.orbit.target_yaw = 0.06; g_app.orbit.target_pitch = 0.16; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.kr14_view == 2) {
    g_app.orbit.target_yaw = 0.56; g_app.orbit.target_pitch = 0.28; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.kr14_view == 3) {
    g_app.orbit.target_yaw = -1.44; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = -0.38; g_app.orbit.target_pitch = 0.42; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_kilometer_rift14_status_json() {
  if (!g_app.kr14_sim) g_app.rebuildKilometerRift14();
  g_app.last_kr14_json = g_app.kr14_sim ? g_app.kr14_sim->statusJson() : "{}";
  return g_app.last_kr14_json.c_str();
}

// --- Material Simulator 15.0 C-APIs: Deep 3D Microsecond Armor Penetration & Composite Cutaway (Scene 97) ---
PE3D_EXPORT void pe3d_set_deep_armor15_params(const char* armor, const char* proj,
                                              double obliq_deg, double vel_scale,
                                              double time_us_s, int cutaway) {
  const bool preset_changed =
      (armor && armor[0] && g_app.da15_armor != armor) ||
      (proj && proj[0] && g_app.da15_proj != proj) ||
      (std::abs(obliq_deg - g_app.da15_obliq_deg) > 0.25) ||
      (std::abs(vel_scale - g_app.da15_vel_scale) > 0.015);
  if (armor && armor[0]) g_app.da15_armor = armor;
  if (proj && proj[0]) g_app.da15_proj = proj;
  g_app.da15_obliq_deg = std::clamp(obliq_deg, 0.0, 68.0);
  g_app.da15_vel_scale = std::clamp(vel_scale, 0.50, 1.50);
  g_app.da15_time_us_s = std::clamp(time_us_s, 25.0, 600.0);
  g_app.da15_cutaway = (cutaway != 0);
  if (g_app.ready) {
    if (!g_app.da15_sim || preset_changed) {
      g_app.rebuildDeepArmor15();
    } else {
      g_app.da15_sim->setLiveParams(g_app.da15_obliq_deg, g_app.da15_vel_scale,
                                    g_app.da15_time_us_s, g_app.da15_cutaway && (g_app.da15_view != 3));
      g_app.da15_pe.cutaway_enabled = g_app.da15_cutaway && (g_app.da15_view != 3);
      if (g_app.da15_pe.scene) ms::syncDeepArmorPenetration3DPEScene(g_app.da15_pe, *g_app.da15_sim);
    }
  }
}
PE3D_EXPORT void pe3d_deep_armor15_fire() {
  if (!g_app.da15_sim) g_app.rebuildDeepArmor15();
  if (!g_app.da15_sim) return;
  g_app.da15_user_interacted = true;
  g_app.da15_sim->armIntact();
  g_app.da15_sim->fire();
  (void)g_app.da15_sim->step(2.0);
  if (g_app.da15_pe.scene) ms::syncDeepArmorPenetration3DPEScene(g_app.da15_pe, *g_app.da15_sim);
}
PE3D_EXPORT void pe3d_deep_armor15_reset() {
  if (!g_app.ready) return;
  if (!g_app.da15_sim) g_app.rebuildDeepArmor15();
  if (g_app.da15_sim) {
    g_app.da15_user_interacted = true;
    g_app.da15_sim->armIntact();
    if (g_app.da15_pe.scene) ms::syncDeepArmorPenetration3DPEScene(g_app.da15_pe, *g_app.da15_sim);
  }
}
PE3D_EXPORT void pe3d_deep_armor15_step_us(double dt_us) {
  if (!g_app.da15_sim) g_app.rebuildDeepArmor15();
  if (!g_app.da15_sim) return;
  g_app.da15_user_interacted = true;
  if (!g_app.da15_sim->summary().fired) g_app.da15_sim->fire();
  (void)g_app.da15_sim->step(std::clamp(dt_us, 1.0, 80.0));
  if (g_app.da15_pe.scene) ms::syncDeepArmorPenetration3DPEScene(g_app.da15_pe, *g_app.da15_sim);
}
PE3D_EXPORT void pe3d_deep_armor15_set_view(int view_idx) {
  g_app.da15_view = std::clamp(view_idx, 0, 3);
  if (g_app.da15_pe.scene) {
    ms::setDeepArmorPenetrationCameraView(g_app.da15_pe, g_app.da15_view);
    if (g_app.da15_sim) {
      g_app.da15_sim->setLiveParams(g_app.da15_obliq_deg, g_app.da15_vel_scale,
                                    g_app.da15_time_us_s, g_app.da15_cutaway && (g_app.da15_view != 3));
      ms::syncDeepArmorPenetration3DPEScene(g_app.da15_pe, *g_app.da15_sim);
    }
  }
  if (g_app.da15_view == 1) {
    g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.03; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.da15_view == 2) {
    g_app.orbit.target_yaw = 0.12; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.da15_view == 3) {
    g_app.orbit.target_yaw = -0.68; g_app.orbit.target_pitch = 0.24; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = -0.26; g_app.orbit.target_pitch = 0.20; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_deep_armor15_status_json() {
  if (!g_app.da15_sim) g_app.rebuildDeepArmor15();
  g_app.last_da15_json = g_app.da15_sim ? g_app.da15_sim->statusJson() : "{}";
  return g_app.last_da15_json.c_str();
}

// --- Material Simulator 16.0 / DriveSim 3.2.0 C-APIs: ZOB Baunatal Umlaufsperre Railing Destruction (Scene 98) ---
PE3D_EXPORT int pe3d_load_drivesim_vehicle_glb(int veh_kind, const std::uint8_t* ptr, int size) {
  if (!ptr || size <= 24) return 0;
  const bool ok = ms::registerDriveSimVehicleGlb(veh_kind, ptr, static_cast<std::size_t>(size));
  if (ok && g_app.zob16_sim && g_app.zob16_pe.scene) {
    ms::syncZobBaunatalRailing3DPEScene(g_app.zob16_pe, *g_app.zob16_sim);
  }
  return ok ? 1 : 0;
}
PE3D_EXPORT int pe3d_drivesim_vehicle_glb_mask() {
  return ms::driveSimVehicleGlbLoadedMask();
}
PE3D_EXPORT void pe3d_set_zob_railing16_params(const char* layout, const char* veh,
                                               const char* anchor, const char* scen,
                                               double speed_kmh, double steel_mpa) {
  const bool changed =
      (layout && layout[0] && g_app.zob16_layout != layout) ||
      (veh && veh[0] && g_app.zob16_veh != veh) ||
      (anchor && anchor[0] && g_app.zob16_anchor != anchor) ||
      (scen && scen[0] && g_app.zob16_scen != scen) ||
      (std::abs(speed_kmh - g_app.zob16_speed_kmh) > 0.5) ||
      (std::abs(steel_mpa - g_app.zob16_steel_mpa) > 2.0);
  if (layout && layout[0]) g_app.zob16_layout = layout;
  if (veh && veh[0]) g_app.zob16_veh = veh;
  if (anchor && anchor[0]) g_app.zob16_anchor = anchor;
  if (scen && scen[0]) g_app.zob16_scen = scen;
  g_app.zob16_speed_kmh = std::clamp(speed_kmh, 8.0, 115.0);
  g_app.zob16_steel_mpa = std::clamp(steel_mpa, 180.0, 460.0);
  if (g_app.ready && (!g_app.zob16_sim || changed)) {
    g_app.rebuildZobRailing16();
  }
}
PE3D_EXPORT void pe3d_zob_railing16_launch() {
  if (!g_app.zob16_sim) g_app.rebuildZobRailing16();
  if (!g_app.zob16_sim) return;
  g_app.zob16_user_interacted = true;
  g_app.zob16_sim->armIntact();
  g_app.zob16_sim->launch();
  (void)g_app.zob16_sim->step(0.016);
  if (g_app.zob16_pe.scene) ms::syncZobBaunatalRailing3DPEScene(g_app.zob16_pe, *g_app.zob16_sim);
}
PE3D_EXPORT void pe3d_zob_railing16_reset() {
  if (!g_app.ready) return;
  if (!g_app.zob16_sim) g_app.rebuildZobRailing16();
  if (g_app.zob16_sim) {
    g_app.zob16_user_interacted = true;
    g_app.zob16_sim->armIntact();
    if (g_app.zob16_pe.scene) ms::syncZobBaunatalRailing3DPEScene(g_app.zob16_pe, *g_app.zob16_sim);
  }
}
PE3D_EXPORT void pe3d_zob_railing16_set_view(int view_idx) {
  g_app.zob16_view = std::clamp(view_idx, 0, 3);
  if (g_app.zob16_pe.scene) {
    ms::setZobBaunatalRailingCameraView(g_app.zob16_pe, g_app.zob16_view);
    if (g_app.zob16_sim) ms::syncZobBaunatalRailing3DPEScene(g_app.zob16_pe, *g_app.zob16_sim);
  }
  const bool pillar_scen = (g_app.zob16_sim &&
      g_app.zob16_sim->config().scenario == ms::ZobImpactScenario::BusCanopyPillarCrash);
  if (g_app.zob16_view == 1) {
    g_app.orbit.target_yaw = pillar_scen ? 0.56 : -2.54;
    g_app.orbit.target_pitch = pillar_scen ? 0.16 : 0.16;
    g_app.orbit.target_zoom = 1.0;
  } else if (g_app.zob16_view == 2) {
    g_app.orbit.target_yaw = 0.05; g_app.orbit.target_pitch = 1.34; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.zob16_view == 3) {
    g_app.orbit.target_yaw = 0.62; g_app.orbit.target_pitch = 0.22; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = pillar_scen ? 0.56 : -2.42;
    g_app.orbit.target_pitch = 0.24;
    g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_zob_railing16_status_json() {
  if (!g_app.zob16_sim) g_app.rebuildZobRailing16();
  g_app.last_zob16_json = g_app.zob16_sim ? g_app.zob16_sim->statusJson() : "{}";
  return g_app.last_zob16_json.c_str();
}

// Scene 99 (Progressive Engine 0.3.0 Unified DestructibleWorld3D): Baunatal Proving Street exports
PE3D_EXPORT void pe3d_set_destructible_world17_params(
    const char* scen, int veh_kind, double speed_kmh, double steel_mpa, int breakaway) {
  const bool changed = (scen && g_app.dw17_scen != scen) ||
                       (g_app.dw17_veh_kind != std::clamp(veh_kind, 0, 2)) ||
                       (std::abs(g_app.dw17_speed_kmh - speed_kmh) > 0.5) ||
                       (std::abs(g_app.dw17_steel_mpa - steel_mpa) > 2.0) ||
                       (g_app.dw17_breakaway != (breakaway != 0));
  if (scen && scen[0]) g_app.dw17_scen = scen;
  g_app.dw17_veh_kind = std::clamp(veh_kind, 0, 2);
  g_app.dw17_speed_kmh = std::clamp(speed_kmh, 12.0, 115.0);
  g_app.dw17_steel_mpa = std::clamp(steel_mpa, 180.0, 460.0);
  g_app.dw17_breakaway = (breakaway != 0);
  if (g_app.ready && (!g_app.dw17_sim || changed)) {
    g_app.rebuildDestructibleWorld17();
  }
}
PE3D_EXPORT void pe3d_destructible_world17_launch() {
  if (!g_app.dw17_sim) g_app.rebuildDestructibleWorld17();
  if (!g_app.dw17_sim) return;
  g_app.dw17_user_interacted = true;
  g_app.dw17_sim->armIntact();
  g_app.dw17_sim->launch();
  (void)g_app.dw17_sim->step(0.016);
  if (g_app.dw17_pe.scene) ms::syncDestructibleWorld3DPEScene(g_app.dw17_pe, *g_app.dw17_sim);
}
PE3D_EXPORT void pe3d_destructible_world17_reset() {
  if (!g_app.ready) return;
  if (!g_app.dw17_sim) g_app.rebuildDestructibleWorld17();
  if (g_app.dw17_sim) {
    g_app.dw17_user_interacted = true;
    g_app.dw17_sim->armIntact();
    if (g_app.dw17_pe.scene) ms::syncDestructibleWorld3DPEScene(g_app.dw17_pe, *g_app.dw17_sim);
  }
}
PE3D_EXPORT void pe3d_destructible_world17_set_view(int view_idx) {
  g_app.dw17_view = std::clamp(view_idx, 0, 3);
  if (g_app.dw17_pe.scene) {
    ms::setDestructibleWorldCameraView(g_app.dw17_pe, g_app.dw17_view);
    if (g_app.dw17_sim) ms::syncDestructibleWorld3DPEScene(g_app.dw17_pe, *g_app.dw17_sim);
  }
  const bool wbeam = (g_app.dw17_sim &&
      g_app.dw17_sim->config().scenario == pe::physics::ProvingStreetScenario::WBeamGuardrailRedirect);
  if (g_app.dw17_view == 1) {
    g_app.orbit.target_yaw = 1.05; g_app.orbit.target_pitch = 0.16; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.dw17_view == 2) {
    g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 1.38; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.dw17_view == 3) {
    g_app.orbit.target_yaw = -1.48; g_app.orbit.target_pitch = 0.22; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = wbeam ? 0.62 : 0.92; g_app.orbit.target_pitch = 0.24; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_destructible_world17_status_json() {
  if (!g_app.dw17_sim) g_app.rebuildDestructibleWorld17();
  g_app.last_dw17_json = g_app.dw17_sim ? g_app.dw17_sim->statusJson() : "{}";
  return g_app.last_dw17_json.c_str();
}

PE3D_EXPORT void pe3d_set_tank_bleve18_params(
    const char* scen, double press_mpa, double thick_mm, double temp_c, double fill_01) {
  const std::string ns = scen ? std::string(scen) : "lpg_bleve_fireball";
  const bool changed = (ns != g_app.tb18_scen) ||
                       (std::abs(press_mpa - g_app.tb18_press_mpa) > 0.04) ||
                       (std::abs(thick_mm - g_app.tb18_thick_mm) > 0.2) ||
                       (std::abs(temp_c - g_app.tb18_temp_c) > 2.0) ||
                       (std::abs(fill_01 - g_app.tb18_fill) > 0.02);
  g_app.tb18_scen = ns;
  g_app.tb18_press_mpa = std::clamp(press_mpa, 0.6, 4.5);
  g_app.tb18_thick_mm = std::clamp(thick_mm, 6.0, 24.0);
  g_app.tb18_temp_c = std::clamp(temp_c, -196.0, 720.0);
  g_app.tb18_fill = std::clamp(fill_01, 0.25, 0.92);
  if (g_app.ready && (!g_app.tb18_sim || changed)) {
    g_app.rebuildTankBleve18();
  }
}
PE3D_EXPORT void pe3d_tank_bleve18_trigger() {
  if (!g_app.tb18_sim) g_app.rebuildTankBleve18();
  if (!g_app.tb18_sim) return;
  g_app.tb18_user_interacted = true;
  g_app.tb18_sim->armIntact();
  g_app.tb18_sim->triggerRupture();
  (void)g_app.tb18_sim->step(0.016);
  if (g_app.tb18_pe.scene) ms::syncTankBleve3DPEScene(g_app.tb18_pe, *g_app.tb18_sim);
}
PE3D_EXPORT void pe3d_tank_bleve18_reset() {
  if (!g_app.ready) return;
  if (!g_app.tb18_sim) g_app.rebuildTankBleve18();
  if (g_app.tb18_sim) {
    g_app.tb18_user_interacted = true;
    g_app.tb18_sim->armIntact();
    if (g_app.tb18_pe.scene) ms::syncTankBleve3DPEScene(g_app.tb18_pe, *g_app.tb18_sim);
  }
}
PE3D_EXPORT void pe3d_tank_bleve18_set_view(int view_idx) {
  g_app.tb18_view = std::clamp(view_idx, 0, 3);
  if (g_app.tb18_pe.scene) {
    ms::setTankBleveCameraView(g_app.tb18_pe, g_app.tb18_view);
    if (g_app.tb18_sim) ms::syncTankBleve3DPEScene(g_app.tb18_pe, *g_app.tb18_sim);
  }
  if (g_app.tb18_view == 1) {
    g_app.orbit.target_yaw = -0.20; g_app.orbit.target_pitch = 0.25; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.tb18_view == 2) {
    g_app.orbit.target_yaw = -0.45; g_app.orbit.target_pitch = 0.44; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.tb18_view == 3) {
    g_app.orbit.target_yaw = 0.42; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = -0.42; g_app.orbit.target_pitch = 0.19; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_tank_bleve18_status_json() {
  if (!g_app.tb18_sim) g_app.rebuildTankBleve18();
  g_app.last_tb18_json = g_app.tb18_sim ? g_app.tb18_sim->statusJson() : "{}";
  return g_app.last_tb18_json.c_str();
}

PE3D_EXPORT void pe3d_set_rail_derail19_params(
    const char* scen, double speed_kmh, double rail_temp_c, double curve_radius_m, double mu) {
  const std::string ns = scen ? std::string(scen) : "curve_overspeed_jackknife";
  const bool changed = (ns != g_app.rd19_scen) ||
                       (std::abs(speed_kmh - g_app.rd19_speed_kmh) > 0.5) ||
                       (std::abs(rail_temp_c - g_app.rd19_temp_c) > 0.5) ||
                       (std::abs(curve_radius_m - g_app.rd19_radius_m) > 2.0) ||
                       (std::abs(mu - g_app.rd19_mu) > 0.01);
  g_app.rd19_scen = ns;
  g_app.rd19_speed_kmh = std::clamp(speed_kmh, 45.0, 130.0);
  g_app.rd19_temp_c = std::clamp(rail_temp_c, 10.0, 72.0);
  g_app.rd19_radius_m = std::clamp(curve_radius_m, 80.0, 450.0);
  g_app.rd19_mu = std::clamp(mu, 0.18, 0.45);
  if (g_app.ready && (!g_app.rd19_sim || changed)) {
    g_app.rebuildRailDerail19();
  }
}
PE3D_EXPORT void pe3d_rail_derail19_launch() {
  if (!g_app.rd19_sim) g_app.rebuildRailDerail19();
  if (!g_app.rd19_sim) return;
  g_app.rd19_user_interacted = true;
  g_app.rd19_sim->reset();
  g_app.rd19_sim->launch();
  (void)g_app.rd19_sim->step(0.016);
  if (g_app.rd19_pe.scene) ms::syncRailDerailment3DPEScene(g_app.rd19_pe, *g_app.rd19_sim);
}
PE3D_EXPORT void pe3d_rail_derail19_reset() {
  if (!g_app.ready) return;
  if (!g_app.rd19_sim) g_app.rebuildRailDerail19();
  if (g_app.rd19_sim) {
    g_app.rd19_user_interacted = true;
    g_app.rd19_sim->reset();
    if (g_app.rd19_pe.scene) ms::syncRailDerailment3DPEScene(g_app.rd19_pe, *g_app.rd19_sim);
  }
}
PE3D_EXPORT void pe3d_rail_derail19_set_view(int view_idx) {
  g_app.rd19_view = std::clamp(view_idx, 0, 3);
  if (g_app.rd19_pe.scene) {
    ms::setRailDerailmentCameraView(g_app.rd19_pe, g_app.rd19_view);
    if (g_app.rd19_sim) ms::syncRailDerailment3DPEScene(g_app.rd19_pe, *g_app.rd19_sim);
  }
  if (g_app.rd19_view == 1) {
    g_app.orbit.target_yaw = 0.62; g_app.orbit.target_pitch = 0.18; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.rd19_view == 2) {
    g_app.orbit.target_yaw = -0.45; g_app.orbit.target_pitch = 0.56; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.rd19_view == 3) {
    g_app.orbit.target_yaw = 0.55; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = -0.48; g_app.orbit.target_pitch = 0.20; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT const char* pe3d_rail_derail19_status_json() {
  if (!g_app.rd19_sim) g_app.rebuildRailDerail19();
  g_app.last_rd19_json = g_app.rd19_sim ? g_app.rd19_sim->statusJson() : "{}";
  return g_app.last_rd19_json.c_str();
}

PE3D_EXPORT void pe3d_set_armor_tester20_params(
    const char* proj, const char* armor, double speed_ms, double obliq_deg, double thick_mm, double cal_mm) {
  const std::string np = proj ? std::string(proj) : "apcbc_steel";
  const std::string na = armor ? std::string(armor) : "rha_300hb";
  const bool changed = (np != g_app.at20_proj) || (na != g_app.at20_armor) ||
                       (std::abs(speed_ms - g_app.at20_speed_ms) > 1.0) ||
                       (std::abs(obliq_deg - g_app.at20_obliq_deg) > 0.2) ||
                       (std::abs(thick_mm - g_app.at20_thick_mm) > 0.5) ||
                       (std::abs(cal_mm - g_app.at20_caliber_mm) > 0.5);
  g_app.at20_proj = np;
  g_app.at20_armor = na;
  g_app.at20_speed_ms = std::clamp(speed_ms, 180.0, 2000.0);
  g_app.at20_obliq_deg = std::clamp(obliq_deg, 0.0, 86.0);
  g_app.at20_thick_mm = std::clamp(thick_mm, 4.0, 220.0);
  g_app.at20_caliber_mm = std::clamp(cal_mm, 20.0, 155.0);
  if (g_app.ready && (!g_app.at20_sim || changed)) {
    g_app.rebuildArmorTester20();
  }
}
PE3D_EXPORT void pe3d_armor_tester20_fire() {
  if (!g_app.at20_sim) g_app.rebuildArmorTester20();
  if (!g_app.at20_sim) return;
  g_app.at20_user_interacted = true;
  g_app.at20_sim->reset();
  g_app.at20_sim->fire();
  (void)g_app.at20_sim->step(0.016);
  if (g_app.at20_pe.scene) ms::syncArmorRegimeTester3DPEScene(g_app.at20_pe, *g_app.at20_sim);
}
PE3D_EXPORT void pe3d_armor_tester20_reset() {
  if (!g_app.ready) return;
  if (!g_app.at20_sim) g_app.rebuildArmorTester20();
  if (g_app.at20_sim) {
    g_app.at20_user_interacted = true;
    g_app.at20_sim->reset();
    if (g_app.at20_pe.scene) ms::syncArmorRegimeTester3DPEScene(g_app.at20_pe, *g_app.at20_sim);
  }
}
PE3D_EXPORT void pe3d_armor_tester20_set_view(int view_idx) {
  g_app.at20_view = std::clamp(view_idx, 0, 4);
  if (g_app.at20_pe.scene) {
    ms::setArmorRegimeTesterCameraView(g_app.at20_pe, g_app.at20_view);
    if (g_app.at20_sim) ms::syncArmorRegimeTester3DPEScene(g_app.at20_pe, *g_app.at20_sim);
  }
  if (g_app.at20_view == 1) {
    g_app.orbit.target_yaw = 0.72; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.at20_view == 2) {
    g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.06; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.at20_view == 3) {
    g_app.orbit.target_yaw = -0.82; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.at20_view == 4) {
    g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = -0.42; g_app.orbit.target_pitch = 0.16; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT void pe3d_armor_tester20_set_cutaway(int enabled) {
  g_app.at20_cutaway = (enabled != 0);
  if (!g_app.at20_sim) {
    if (g_app.ready) g_app.rebuildArmorTester20();
    return;
  }
  g_app.at20_sim->setCutawaySection(g_app.at20_cutaway);
  if (g_app.at20_pe.scene) {
    ms::syncArmorRegimeTester3DPEScene(g_app.at20_pe, *g_app.at20_sim);
  }
}
PE3D_EXPORT const char* pe3d_armor_tester20_status_json() {
  if (!g_app.at20_sim) g_app.rebuildArmorTester20();
  g_app.last_at20_json = g_app.at20_sim ? g_app.at20_sim->statusJson() : "{}";
  return g_app.last_at20_json.c_str();
}
PE3D_EXPORT const char* pe3d_armor_tester20_sweep_json() {
  if (!g_app.at20_sim) g_app.rebuildArmorTester20();
  g_app.last_at20_sweep_json = g_app.at20_sim ? g_app.at20_sim->sweepJson() : "{}";
  return g_app.last_at20_sweep_json.c_str();
}

PE3D_EXPORT void pe3d_set_shaped_charge21_params(
    const char* preset, const char* array_kind, double cal_mm, double cone_deg,
    double standoff_d, double thick_mm, double obliq_deg) {
  const std::string np = preset ? std::string(preset) : "heat_pg7v";
  const std::string na = array_kind ? std::string(array_kind) : "era_kontakt5";
  const bool changed = (np != g_app.sc21_preset) || (na != g_app.sc21_armor_array) ||
                       (std::abs(cal_mm - g_app.sc21_caliber_mm) > 0.5) ||
                       (std::abs(cone_deg - g_app.sc21_cone_deg) > 0.5) ||
                       (std::abs(standoff_d - g_app.sc21_standoff_d) > 0.05) ||
                       (std::abs(thick_mm - g_app.sc21_thick_mm) > 1.0) ||
                       (std::abs(obliq_deg - g_app.sc21_obliq_deg) > 0.5);
  g_app.sc21_preset = np;
  g_app.sc21_armor_array = na;
  g_app.sc21_caliber_mm = std::clamp(cal_mm, 60.0, 160.0);
  g_app.sc21_cone_deg = std::clamp(cone_deg, 36.0, 150.0);
  g_app.sc21_standoff_d = std::clamp(standoff_d, 0.5, 8.0);
  g_app.sc21_thick_mm = std::clamp(thick_mm, 120.0, 650.0);
  g_app.sc21_obliq_deg = std::clamp(obliq_deg, 0.0, 60.0);
  if (g_app.ready && (!g_app.sc21_sim || changed)) {
    g_app.rebuildShapedCharge21();
  }
}
PE3D_EXPORT void pe3d_shaped_charge21_detonate() {
  if (!g_app.sc21_sim) g_app.rebuildShapedCharge21();
  if (!g_app.sc21_sim) return;
  g_app.sc21_user_interacted = true;
  g_app.sc21_sim->reset();
  g_app.sc21_sim->detonate();
  (void)g_app.sc21_sim->step(0.016);
  if (g_app.sc21_pe.scene) ms::syncShapedChargeEra3DPEScene(g_app.sc21_pe, *g_app.sc21_sim);
}
PE3D_EXPORT void pe3d_shaped_charge21_reset() {
  if (!g_app.ready) return;
  if (!g_app.sc21_sim) g_app.rebuildShapedCharge21();
  if (g_app.sc21_sim) {
    g_app.sc21_user_interacted = true;
    g_app.sc21_sim->reset();
    if (g_app.sc21_pe.scene) ms::syncShapedChargeEra3DPEScene(g_app.sc21_pe, *g_app.sc21_sim);
  }
}
PE3D_EXPORT void pe3d_shaped_charge21_set_view(int view_idx) {
  g_app.sc21_view = std::clamp(view_idx, 0, 4);
  if (g_app.sc21_pe.scene) {
    ms::setShapedChargeEraCameraView(g_app.sc21_pe, g_app.sc21_view);
    if (g_app.sc21_sim) ms::syncShapedChargeEra3DPEScene(g_app.sc21_pe, *g_app.sc21_sim);
  }
  if (g_app.sc21_view == 1) {
    g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.sc21_view == 2) {
    g_app.orbit.target_yaw = 0.28; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.sc21_view == 3) {
    g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.sc21_view == 4) {
    g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.04; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = 0.24; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT void pe3d_shaped_charge21_set_cutaway(int enabled) {
  g_app.sc21_cutaway = (enabled != 0);
  if (!g_app.sc21_sim) {
    if (g_app.ready) g_app.rebuildShapedCharge21();
    return;
  }
  g_app.sc21_sim->setCutawaySection(g_app.sc21_cutaway);
  if (g_app.sc21_pe.scene) {
    ms::syncShapedChargeEra3DPEScene(g_app.sc21_pe, *g_app.sc21_sim);
  }
}
PE3D_EXPORT const char* pe3d_shaped_charge21_status_json() {
  if (!g_app.sc21_sim) g_app.rebuildShapedCharge21();
  g_app.last_sc21_json = g_app.sc21_sim ? g_app.sc21_sim->statusJson() : "{}";
  return g_app.last_sc21_json.c_str();
}
PE3D_EXPORT const char* pe3d_shaped_charge21_curve_json() {
  if (!g_app.sc21_sim) g_app.rebuildShapedCharge21();
  g_app.last_sc21_curve_json = g_app.sc21_sim ? g_app.sc21_sim->curveJson() : "{}";
  return g_app.last_sc21_curve_json.c_str();
}

PE3D_EXPORT void pe3d_set_spall_liner22_params(
    const char* liner, const char* threat, double thick_mm, double severity, double gap_mm) {
  const std::string nl = liner ? std::string(liner) : "ballistic_rubber";
  const std::string nt = threat ? std::string(threat) : "apfsds";
  const bool changed = (nl != g_app.sl22_liner) || (nt != g_app.sl22_threat) ||
                       (std::abs(thick_mm - g_app.sl22_thick_mm) > 0.5) ||
                       (std::abs(severity - g_app.sl22_severity) > 0.03) ||
                       (std::abs(gap_mm - g_app.sl22_gap_mm) > 1.0);
  g_app.sl22_liner = nl;
  g_app.sl22_threat = nt;
  g_app.sl22_thick_mm = std::clamp(thick_mm, 10.0, 60.0);
  g_app.sl22_severity = std::clamp(severity, 0.6, 1.5);
  g_app.sl22_gap_mm = std::clamp(gap_mm, 10.0, 80.0);
  if (g_app.ready && (!g_app.sl22_sim || changed)) {
    g_app.rebuildSpallLiner22();
  }
}
PE3D_EXPORT void pe3d_spall_liner22_fire() {
  if (!g_app.sl22_sim) g_app.rebuildSpallLiner22();
  if (!g_app.sl22_sim) return;
  g_app.sl22_user_interacted = true;
  g_app.sl22_sim->reset();
  g_app.sl22_sim->fire();
  (void)g_app.sl22_sim->step(0.016);
  if (g_app.sl22_pe.scene) ms::syncSpallLinerRubber3DPEScene(g_app.sl22_pe, *g_app.sl22_sim);
}
PE3D_EXPORT void pe3d_spall_liner22_reset() {
  if (!g_app.ready) return;
  if (!g_app.sl22_sim) g_app.rebuildSpallLiner22();
  if (g_app.sl22_sim) {
    g_app.sl22_user_interacted = true;
    g_app.sl22_sim->reset();
    if (g_app.sl22_pe.scene) ms::syncSpallLinerRubber3DPEScene(g_app.sl22_pe, *g_app.sl22_sim);
  }
}
PE3D_EXPORT void pe3d_spall_liner22_set_view(int view_idx) {
  g_app.sl22_view = std::clamp(view_idx, 0, 3);
  if (g_app.sl22_pe.scene) {
    ms::setSpallLinerRubberCameraView(g_app.sl22_pe, g_app.sl22_view);
    if (g_app.sl22_sim) ms::syncSpallLinerRubber3DPEScene(g_app.sl22_pe, *g_app.sl22_sim);
  }
  if (g_app.sl22_view == 1) {
    g_app.orbit.target_yaw = 0.72; g_app.orbit.target_pitch = 0.14; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.sl22_view == 2) {
    g_app.orbit.target_yaw = 0.06; g_app.orbit.target_pitch = 0.06; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.sl22_view == 3) {
    g_app.orbit.target_yaw = 1.18; g_app.orbit.target_pitch = 0.10; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = 0.42; g_app.orbit.target_pitch = 0.16; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT void pe3d_spall_liner22_set_cutaway(int enabled) {
  g_app.sl22_cutaway = (enabled != 0);
  if (!g_app.sl22_sim) {
    if (g_app.ready) g_app.rebuildSpallLiner22();
    return;
  }
  g_app.sl22_sim->setCutawayMode(g_app.sl22_cutaway);
  if (g_app.sl22_pe.scene) {
    ms::syncSpallLinerRubber3DPEScene(g_app.sl22_pe, *g_app.sl22_sim);
  }
}
PE3D_EXPORT const char* pe3d_spall_liner22_status_json() {
  if (!g_app.sl22_sim) g_app.rebuildSpallLiner22();
  g_app.last_sl22_json = g_app.sl22_sim ? g_app.sl22_sim->statusJson() : "{}";
  return g_app.last_sl22_json.c_str();
}
PE3D_EXPORT const char* pe3d_spall_liner22_cone_json() {
  if (!g_app.sl22_sim) g_app.rebuildSpallLiner22();
  g_app.last_sl22_cone_json = g_app.sl22_sim ? g_app.sl22_sim->coneJson() : "{}";
  return g_app.last_sl22_cone_json.c_str();
}

PE3D_EXPORT void pe3d_set_hram23_params(
    const char* tank, const char* fluid, double speed_ms, double cal_mm, double fill_pct, double thick_mm) {
  const std::string nt = tank ? std::string(tank) : "al_wing_tank";
  const std::string nf = fluid ? std::string(fluid) : "jet_a1";
  const bool changed = (nt != g_app.hr23_tank) || (nf != g_app.hr23_fluid) ||
                       (std::abs(speed_ms - g_app.hr23_speed_ms) > 5.0) ||
                       (std::abs(cal_mm - g_app.hr23_cal_mm) > 0.5) ||
                       (std::abs(fill_pct - g_app.hr23_fill_pct) > 0.5) ||
                       (std::abs(thick_mm - g_app.hr23_thick_mm) > 0.2);
  g_app.hr23_tank = nt;
  g_app.hr23_fluid = nf;
  g_app.hr23_speed_ms = std::clamp(speed_ms, 450.0, 1700.0);
  g_app.hr23_cal_mm = std::clamp(cal_mm, 10.0, 35.0);
  g_app.hr23_fill_pct = std::clamp(fill_pct, 45.0, 100.0);
  g_app.hr23_thick_mm = std::clamp(thick_mm, 1.5, 12.0);
  if (g_app.ready && (!g_app.hr23_sim || changed)) {
    g_app.rebuildHydroRam23();
  }
}
PE3D_EXPORT void pe3d_hram23_fire() {
  if (!g_app.hr23_sim) g_app.rebuildHydroRam23();
  if (!g_app.hr23_sim) return;
  g_app.hr23_user_interacted = true;
  g_app.hr23_sim->reset();
  g_app.hr23_sim->fire();
  (void)g_app.hr23_sim->step(0.016);
  if (g_app.hr23_pe.scene) ms::syncHydrodynamicRam3DPEScene(g_app.hr23_pe, *g_app.hr23_sim);
}
PE3D_EXPORT void pe3d_hram23_reset() {
  if (!g_app.ready) return;
  if (!g_app.hr23_sim) g_app.rebuildHydroRam23();
  if (g_app.hr23_sim) {
    g_app.hr23_user_interacted = true;
    g_app.hr23_sim->reset();
    if (g_app.hr23_pe.scene) ms::syncHydrodynamicRam3DPEScene(g_app.hr23_pe, *g_app.hr23_sim);
  }
}
PE3D_EXPORT void pe3d_hram23_set_view(int view_idx) {
  g_app.hr23_view = std::clamp(view_idx, 0, 3);
  if (g_app.hr23_pe.scene) {
    ms::setHydrodynamicRamCameraView(g_app.hr23_pe, g_app.hr23_view);
    if (g_app.hr23_sim) ms::syncHydrodynamicRam3DPEScene(g_app.hr23_pe, *g_app.hr23_sim);
  }
  if (g_app.hr23_view == 1) {
    g_app.orbit.target_yaw = 0.18; g_app.orbit.target_pitch = 0.12; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.hr23_view == 2) {
    g_app.orbit.target_yaw = 0.68; g_app.orbit.target_pitch = 0.15; g_app.orbit.target_zoom = 1.0;
  } else if (g_app.hr23_view == 3) {
    g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.05; g_app.orbit.target_zoom = 1.0;
  } else {
    g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.15; g_app.orbit.target_zoom = 1.0;
  }
}
PE3D_EXPORT void pe3d_hram23_set_cutaway(int enabled) {
  g_app.hr23_cutaway = (enabled != 0);
  if (!g_app.hr23_sim) {
    if (g_app.ready) g_app.rebuildHydroRam23();
    return;
  }
  g_app.hr23_sim->setCutawayMode(g_app.hr23_cutaway);
  if (g_app.hr23_pe.scene) ms::syncHydrodynamicRam3DPEScene(g_app.hr23_pe, *g_app.hr23_sim);
}
PE3D_EXPORT const char* pe3d_hram23_status_json() {
  if (!g_app.hr23_sim) g_app.rebuildHydroRam23();
  g_app.last_hr23_json = g_app.hr23_sim ? g_app.hr23_sim->statusJson() : "{}";
  return g_app.last_hr23_json.c_str();
}
PE3D_EXPORT const char* pe3d_hram23_pressure_json() {
  if (!g_app.hr23_sim) g_app.rebuildHydroRam23();
  g_app.last_hr23_pressure_json = g_app.hr23_sim ? g_app.hr23_sim->pressureJson() : "{}";
  return g_app.last_hr23_pressure_json.c_str();
}

// Scene 106 (Tab #62): 3D Thermodynamics, TPS Ablation & Thermal Shock Exports
PE3D_EXPORT void pe3d_set_thermal24_params(
    const char* mat, double flux_mw, double thick_mm, double spot_mm, double quench_k) {
  const std::string nm = mat ? std::string(mat) : "pica_tps";
  const bool changed = (nm != g_app.th24_mat) ||
                       (std::abs(flux_mw - g_app.th24_flux_mw) > 0.1) ||
                       (std::abs(thick_mm - g_app.th24_thick_mm) > 0.5) ||
                       (std::abs(spot_mm - g_app.th24_spot_mm) > 2.0) ||
                       (std::abs(quench_k - g_app.th24_quench_k) > 5.0);
  g_app.th24_mat = nm;
  g_app.th24_flux_mw = std::clamp(flux_mw, 1.0, 15.0);
  g_app.th24_thick_mm = std::clamp(thick_mm, 8.0, 60.0);
  g_app.th24_spot_mm = std::clamp(spot_mm, 40.0, 180.0);
  g_app.th24_quench_k = std::clamp(quench_k, 200.0, 900.0);
  if (g_app.ready && (!g_app.th24_sim || changed)) g_app.rebuildThermal24();
}
PE3D_EXPORT void pe3d_thermal24_ignite() {
  if (!g_app.th24_sim) g_app.rebuildThermal24();
  if (!g_app.th24_sim) return;
  g_app.th24_user_interacted = true;
  g_app.th24_sim->reset();
  g_app.th24_sim->ignite();
  (void)g_app.th24_sim->step(0.016);
  if (g_app.th24_pe.scene) ms::syncThermalAblationShock3DPEScene(g_app.th24_pe, *g_app.th24_sim);
}
PE3D_EXPORT void pe3d_thermal24_reset() {
  if (!g_app.ready) return;
  if (!g_app.th24_sim) g_app.rebuildThermal24();
  if (g_app.th24_sim) {
    g_app.th24_user_interacted = true;
    g_app.th24_sim->reset();
    if (g_app.th24_pe.scene) ms::syncThermalAblationShock3DPEScene(g_app.th24_pe, *g_app.th24_sim);
  }
}
PE3D_EXPORT void pe3d_thermal24_set_view(int view_idx) {
  g_app.th24_view = std::clamp(view_idx, 0, 3);
  if (g_app.th24_pe.scene) {
    ms::setThermalAblationShockCameraView(g_app.th24_pe, g_app.th24_view);
    if (g_app.th24_sim) ms::syncThermalAblationShock3DPEScene(g_app.th24_pe, *g_app.th24_sim);
  }
  if (g_app.th24_view == 1) { g_app.orbit.target_yaw = 0.35; g_app.orbit.target_pitch = 0.24; }
  else if (g_app.th24_view == 2) { g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.06; }
  else if (g_app.th24_view == 3) { g_app.orbit.target_yaw = 0.20; g_app.orbit.target_pitch = 0.72; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.28; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_thermal24_set_cutaway(int enabled) {
  g_app.th24_cutaway = (enabled != 0);
  if (!g_app.th24_sim) { if (g_app.ready) g_app.rebuildThermal24(); return; }
  g_app.th24_sim->setCutawayMode(g_app.th24_cutaway);
  if (g_app.th24_pe.scene) ms::syncThermalAblationShock3DPEScene(g_app.th24_pe, *g_app.th24_sim);
}
PE3D_EXPORT const char* pe3d_thermal24_status_json() {
  if (!g_app.th24_sim) g_app.rebuildThermal24();
  g_app.last_th24_json = g_app.th24_sim ? g_app.th24_sim->statusJson() : "{}";
  return g_app.last_th24_json.c_str();
}
PE3D_EXPORT const char* pe3d_thermal24_history_json() {
  if (!g_app.th24_sim) g_app.rebuildThermal24();
  g_app.last_th24_hist_json = g_app.th24_sim ? g_app.th24_sim->tempHistoryJson() : "{}";
  return g_app.last_th24_hist_json.c_str();
}

// Scene 107 (Tab #63): 3D Granular Media (Drucker-Prager Sand, Sandbags, Clay & Gravel) Exports
PE3D_EXPORT void pe3d_set_granular25_params(
    const char* scenario, double speed_ms, double mass_kg, double phi_deg, double cohesion_kpa) {
  const std::string ns = scenario ? std::string(scenario) : "dry_sand";
  const bool changed = (ns != g_app.gr25_scenario) ||
                       (std::abs(speed_ms - g_app.gr25_speed_ms) > 5.0) ||
                       (std::abs(mass_kg - g_app.gr25_mass_kg) > 0.1) ||
                       (std::abs(phi_deg - g_app.gr25_phi_deg) > 0.5) ||
                       (std::abs(cohesion_kpa - g_app.gr25_cohesion_kpa) > 0.5);
  g_app.gr25_scenario = ns;
  g_app.gr25_speed_ms = std::clamp(speed_ms, 150.0, 1200.0);
  g_app.gr25_mass_kg = std::clamp(mass_kg, 0.5, 15.0);
  g_app.gr25_phi_deg = std::clamp(phi_deg, 15.0, 46.0);
  g_app.gr25_cohesion_kpa = std::clamp(cohesion_kpa, 0.0, 45.0);
  if (g_app.ready && (!g_app.gr25_sim || changed)) g_app.rebuildGranular25();
}
PE3D_EXPORT void pe3d_granular25_launch() {
  if (!g_app.gr25_sim) g_app.rebuildGranular25();
  if (!g_app.gr25_sim) return;
  g_app.gr25_user_interacted = true;
  g_app.gr25_sim->reset();
  g_app.gr25_sim->launch();
  (void)g_app.gr25_sim->step(0.016);
  if (g_app.gr25_pe.scene) ms::syncGranularSandbags3DPEScene(g_app.gr25_pe, *g_app.gr25_sim);
}
PE3D_EXPORT void pe3d_granular25_reset() {
  if (!g_app.ready) return;
  if (!g_app.gr25_sim) g_app.rebuildGranular25();
  if (g_app.gr25_sim) {
    g_app.gr25_user_interacted = true;
    g_app.gr25_sim->reset();
    if (g_app.gr25_pe.scene) ms::syncGranularSandbags3DPEScene(g_app.gr25_pe, *g_app.gr25_sim);
  }
}
PE3D_EXPORT void pe3d_granular25_set_view(int view_idx) {
  g_app.gr25_view = std::clamp(view_idx, 0, 3);
  if (g_app.gr25_pe.scene) {
    ms::setGranularSandbagsCameraView(g_app.gr25_pe, g_app.gr25_view);
    if (g_app.gr25_sim) ms::syncGranularSandbags3DPEScene(g_app.gr25_pe, *g_app.gr25_sim);
  }
  if (g_app.gr25_view == 1) { g_app.orbit.target_yaw = 0.45; g_app.orbit.target_pitch = 0.38; }
  else if (g_app.gr25_view == 2) { g_app.orbit.target_yaw = -0.62; g_app.orbit.target_pitch = 0.22; }
  else if (g_app.gr25_view == 3) { g_app.orbit.target_yaw = 0.15; g_app.orbit.target_pitch = 0.92; }
  else { g_app.orbit.target_yaw = 0.52; g_app.orbit.target_pitch = 0.42; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_granular25_status_json() {
  if (!g_app.gr25_sim) g_app.rebuildGranular25();
  g_app.last_gr25_json = g_app.gr25_sim ? g_app.gr25_sim->statusJson() : "{}";
  return g_app.last_gr25_json.c_str();
}
PE3D_EXPORT const char* pe3d_granular25_profile_json() {
  if (!g_app.gr25_sim) g_app.rebuildGranular25();
  g_app.last_gr25_prof_json = g_app.gr25_sim ? g_app.gr25_sim->profileJson() : "{}";
  return g_app.last_gr25_prof_json.c_str();
}

// Scene 108 (Tab #64): 3D Mid-Air Bullet-on-Bullet Collision Exports
PE3D_EXPORT void pe3d_set_bullet_col26_params(
    const char* preset, double l_spd, double r_spd, double cal_mm, double off_mm) {
  const std::string np = preset ? std::string(preset) : "fmj_supersonic_splash";
  const bool changed = (np != g_app.bc26_preset) ||
                       (std::abs(l_spd - g_app.bc26_l_spd) > 5.0) ||
                       (std::abs(r_spd - g_app.bc26_r_spd) > 5.0) ||
                       (std::abs(cal_mm - g_app.bc26_cal_mm) > 0.1) ||
                       (std::abs(off_mm - g_app.bc26_off_mm) > 0.1);
  g_app.bc26_preset = np;
  g_app.bc26_l_spd = std::clamp(l_spd, 250.0, 1250.0);
  g_app.bc26_r_spd = std::clamp(r_spd, 250.0, 1250.0);
  g_app.bc26_cal_mm = std::clamp(cal_mm, 5.56, 14.5);
  g_app.bc26_off_mm = std::clamp(off_mm, 0.0, 12.0);
  if (g_app.ready && (!g_app.bc26_sim || changed)) g_app.rebuildBulletCol26();
}
PE3D_EXPORT void pe3d_bullet_col26_fire() {
  if (!g_app.bc26_sim) g_app.rebuildBulletCol26();
  if (!g_app.bc26_sim) return;
  g_app.bc26_user_interacted = true;
  g_app.bc26_sim->reset();
  g_app.bc26_sim->fire();
  (void)g_app.bc26_sim->step(0.016);
  if (g_app.bc26_pe.scene) ms::syncBulletCollision3DPEScene(g_app.bc26_pe, *g_app.bc26_sim);
}
PE3D_EXPORT void pe3d_bullet_col26_reset() {
  if (!g_app.ready) return;
  if (!g_app.bc26_sim) g_app.rebuildBulletCol26();
  if (g_app.bc26_sim) {
    g_app.bc26_user_interacted = true;
    g_app.bc26_sim->reset();
    if (g_app.bc26_pe.scene) ms::syncBulletCollision3DPEScene(g_app.bc26_pe, *g_app.bc26_sim);
  }
}
PE3D_EXPORT void pe3d_bullet_col26_set_view(int view_idx) {
  g_app.bc26_view = std::clamp(view_idx, 0, 3);
  if (g_app.bc26_pe.scene) {
    ms::setBulletCollisionCameraView(g_app.bc26_pe, g_app.bc26_view);
    if (g_app.bc26_sim) ms::syncBulletCollision3DPEScene(g_app.bc26_pe, *g_app.bc26_sim);
  }
  if (g_app.bc26_view == 1) { g_app.orbit.target_yaw = 0.45; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.bc26_view == 2) { g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.bc26_view == 3) { g_app.orbit.target_yaw = 1.25; g_app.orbit.target_pitch = 0.10; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.14; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_bullet_col26_status_json() {
  if (!g_app.bc26_sim) g_app.rebuildBulletCol26();
  g_app.last_bc26_json = g_app.bc26_sim ? g_app.bc26_sim->statusJson() : "{}";
  return g_app.last_bc26_json.c_str();
}
PE3D_EXPORT const char* pe3d_bullet_col26_energy_json() {
  if (!g_app.bc26_sim) g_app.rebuildBulletCol26();
  g_app.last_bc26_energy_json = g_app.bc26_sim ? g_app.bc26_sim->energyJson() : "{}";
  return g_app.last_bc26_energy_json.c_str();
}

// Scene 109 (Tab #65): 3D Acoustic Chladni Sand Plate & Cymatics Exports
PE3D_EXPORT void pe3d_set_chladni27_params(
    const char* plate, double freq_hz, double accel_g, double thick_mm, int show_heatmap, int show_air_waves) {
  const std::string np = plate ? std::string(plate) : "anodized_al";
  const bool shape_changed = (np != g_app.ch27_plate);
  const bool plate_changed = shape_changed || (std::abs(thick_mm - g_app.ch27_thick_mm) > 0.05);
  const bool freq_changed = (std::abs(freq_hz - g_app.ch27_freq_hz) > 0.5);
  g_app.ch27_plate = np;
  g_app.ch27_freq_hz = std::clamp(freq_hz, 120.0, 2200.0);
  g_app.ch27_accel_g = std::clamp(accel_g, 0.5, 8.0);
  g_app.ch27_thick_mm = std::clamp(thick_mm, 0.8, 3.5);
  g_app.ch27_heatmap = (show_heatmap != 0);
  g_app.ch27_air_waves = (show_air_waves != 0);
  if (!g_app.ready) return;
  if (!g_app.ch27_sim || plate_changed) {
    // Only scatter sand when switching plate geometry; frequency sweeps morph the EXISTING sand live!
    g_app.rebuildChladni27(shape_changed || !g_app.ch27_sim);
  } else {
    if (freq_changed) g_app.ch27_sim->setFrequencyHz(g_app.ch27_freq_hz);
    g_app.ch27_sim->setDriveAccelG(g_app.ch27_accel_g);
    g_app.ch27_sim->setVisualFlags(g_app.ch27_heatmap, g_app.ch27_air_waves);
    if (g_app.ch27_pe.scene) ms::syncChladniCymatics3DPEScene(g_app.ch27_pe, *g_app.ch27_sim);
  }
}
PE3D_EXPORT void pe3d_chladni27_scatter() {
  if (!g_app.ch27_sim) g_app.rebuildChladni27(true);
  if (!g_app.ch27_sim) return;
  g_app.ch27_sim->scatterSand();
  (void)g_app.ch27_sim->step(0.016);
  if (g_app.ch27_pe.scene) ms::syncChladniCymatics3DPEScene(g_app.ch27_pe, *g_app.ch27_sim);
}
PE3D_EXPORT void pe3d_chladni27_set_view(int view_idx) {
  g_app.ch27_view = std::clamp(view_idx, 0, 3);
  if (g_app.ch27_pe.scene) {
    ms::setChladniCymaticsCameraView(g_app.ch27_pe, g_app.ch27_view);
    if (g_app.ch27_sim) ms::syncChladniCymatics3DPEScene(g_app.ch27_pe, *g_app.ch27_sim);
  }
  if (g_app.ch27_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.50; }
  else if (g_app.ch27_view == 2) { g_app.orbit.target_yaw = 0.50; g_app.orbit.target_pitch = 0.17; }
  else if (g_app.ch27_view == 3) { g_app.orbit.target_yaw = 0.06; g_app.orbit.target_pitch = 0.07; }
  else { g_app.orbit.target_yaw = 0.44; g_app.orbit.target_pitch = 0.60; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_chladni27_status_json() {
  if (!g_app.ch27_sim) g_app.rebuildChladni27(true);
  g_app.last_ch27_json = g_app.ch27_sim ? g_app.ch27_sim->statusJson() : "{}";
  return g_app.last_ch27_json.c_str();
}
PE3D_EXPORT const char* pe3d_chladni27_spectrum_json() {
  if (!g_app.ch27_sim) g_app.rebuildChladni27(true);
  g_app.last_ch27_spec_json = g_app.ch27_sim ? g_app.ch27_sim->spectrumJson() : "{}";
  return g_app.last_ch27_spec_json.c_str();
}

// Progressive Engine QuasiRay++ (`pe_gi`) TLAS/BLAS BVH + Surfel Ray-Tracing Exports
PE3D_EXPORT const char* pe3d_quasiray_build_chladni(int max_crystals) {
  if (!g_app.ch27_sim) g_app.rebuildChladni27(true);
  if (!g_app.ch27_sim) {
    g_app.last_qr_stats_json = "{}";
    return g_app.last_qr_stats_json.c_str();
  }
  // Ensure sand grains have settled onto crisp Chladni nodal dunes before ray tracing!
  if (g_app.ch27_sim->summary().sim_time_s < 1.2) {
    for (int k = 0; k < 75; ++k) (void)g_app.ch27_sim->step(0.016);
    if (g_app.ch27_pe.scene) ms::syncChladniCymatics3DPEScene(g_app.ch27_pe, *g_app.ch27_sim);
  }
  const uint32_t cap = static_cast<uint32_t>(std::clamp(max_crystals > 0 ? max_crystals : 3200, 128, 6000));
  g_app.qr_scene_kind = 0;
  g_app.qr_fluid_meta = ms::QuasiRayFluidMeta{};
  g_app.qr_fluid_density.assign(64u, 0.0f);
  g_app.qr_stats = ms::buildChladniQuasiRayPackedScene(*g_app.ch27_sim, g_app.qr_scene, cap, 1024u);
  g_app.qr_accum_rgb.clear();
  char buf[384];
  std::snprintf(
      buf, sizeof(buf),
      "{\"bvh_nodes\":%u,\"tlas_nodes\":%u,\"instances\":%u,\"triangles\":%u,"
      "\"materials\":%u,\"surfels\":%u,\"sand_crystals\":%u,\"plate_name\":\"%s\"}",
      g_app.qr_stats.bvh_nodes, g_app.qr_stats.tlas_nodes, g_app.qr_stats.instances,
      g_app.qr_stats.triangles, g_app.qr_stats.materials, g_app.qr_stats.surfels,
      g_app.qr_stats.sand_crystals, g_app.qr_stats.plate_name.c_str());
  g_app.last_qr_stats_json = buf;
  return g_app.last_qr_stats_json.c_str();
}

PE3D_EXPORT const char* pe3d_quasiray_build_surface_fluid() {
  if (!g_app.sf29_sim) g_app.rebuildSf29();
  if (!g_app.sf29_sim) {
    g_app.last_qr_stats_json = "{}";
    return g_app.last_qr_stats_json.c_str();
  }
  // Ensure peak Worthington splash crown + rebound jet is sculpted before packing 36^3 fluid grid for 65k caustics!
  if (g_app.sf29_sim->config().scenario == ms::SurfaceFluidScenario::WorthingtonCrownJet) {
    if (g_app.sf29_sim->summary().sim_time_s > 0.45 || g_app.sf29_sim->summary().sim_time_s < 0.14) {
      g_app.sf29_sim->triggerDrop();
      for (int k = 0; k < 14; ++k) (void)g_app.sf29_sim->step(0.016);
      if (g_app.sf29_pe.scene) ms::syncSurfaceFluid3DPEScene(g_app.sf29_pe, *g_app.sf29_sim);
    }
  } else if (g_app.sf29_sim->summary().sim_time_s < 0.28) {
    for (int k = 0; k < 22; ++k) (void)g_app.sf29_sim->step(0.016);
    if (g_app.sf29_pe.scene) ms::syncSurfaceFluid3DPEScene(g_app.sf29_pe, *g_app.sf29_sim);
  }
  g_app.qr_scene_kind = 1;
  g_app.qr_stats = ms::buildSurfaceFluidQuasiRayPackedScene(
      *g_app.sf29_sim, g_app.qr_scene, g_app.qr_fluid_density, g_app.qr_fluid_meta, 1024u);
  g_app.qr_accum_rgb.clear();
  char buf[384];
  std::snprintf(
      buf, sizeof(buf),
      "{\"bvh_nodes\":%u,\"tlas_nodes\":%u,\"instances\":%u,\"triangles\":%u,"
      "\"materials\":%u,\"surfels\":%u,\"sand_crystals\":%u,\"plate_name\":\"%s\"}",
      g_app.qr_stats.bvh_nodes, g_app.qr_stats.tlas_nodes, g_app.qr_stats.instances,
      g_app.qr_stats.triangles, g_app.qr_stats.materials, g_app.qr_stats.surfels,
      g_app.qr_stats.sand_crystals, g_app.qr_stats.plate_name.c_str());
  g_app.last_qr_stats_json = buf;
  return g_app.last_qr_stats_json.c_str();
}

PE3D_EXPORT const char* pe3d_quasiray_fluid_meta_json() {
  const auto& m = g_app.qr_fluid_meta;
  char buf[512];
  std::snprintf(
      buf, sizeof(buf),
      "{\"fluid_min\":[%.4f,%.4f,%.4f],\"fluid_max\":[%.4f,%.4f,%.4f],"
      "\"glass_min\":[%.4f,%.4f,%.4f],\"glass_max\":[%.4f,%.4f,%.4f],"
      "\"absorption\":[%.4f,%.4f,%.4f,%.4f],\"scatter\":[%.4f,%.4f,%.4f,%.4f],"
      "\"fluid_ior\":%.4f,\"has_fluid\":%.1f,\"fluid_grid_res\":%u,"
      "\"caustic_res\":%u,\"photon_count\":%u,\"caustic_intensity\":%.3f,\"counter_y\":%.4f}",
      m.fluid_min[0], m.fluid_min[1], m.fluid_min[2],
      m.fluid_max[0], m.fluid_max[1], m.fluid_max[2],
      m.glass_min[0], m.glass_min[1], m.glass_min[2],
      m.glass_max[0], m.glass_max[1], m.glass_max[2],
      m.fluid_absorption[0], m.fluid_absorption[1], m.fluid_absorption[2], m.fluid_absorption[3],
      m.fluid_scatter[0], m.fluid_scatter[1], m.fluid_scatter[2], m.fluid_scatter[3],
      m.fluid_ior, m.has_fluid, m.fluid_grid_res, m.caustic_res, m.photon_count,
      m.caustic_intensity, m.counter_y);
  g_app.last_qr_fluid_meta_json = buf;
  return g_app.last_qr_fluid_meta_json.c_str();
}

PE3D_EXPORT uintptr_t pe3d_quasiray_buf_ptr(int buf_id) {
  switch (buf_id) {
    case 0: return reinterpret_cast<uintptr_t>(g_app.qr_scene.bvhNodes.data());
    case 1: return reinterpret_cast<uintptr_t>(g_app.qr_scene.instances.data());
    case 2: return reinterpret_cast<uintptr_t>(g_app.qr_scene.triangles.data());
    case 3: return reinterpret_cast<uintptr_t>(g_app.qr_scene.materials.data());
    case 4: return reinterpret_cast<uintptr_t>(g_app.qr_scene.surfels.data());
    case 5: return reinterpret_cast<uintptr_t>(g_app.qr_rgba.data());
    case 6: return reinterpret_cast<uintptr_t>(g_app.qr_fluid_density.data());
    default: return 0;
  }
}

PE3D_EXPORT int pe3d_quasiray_buf_bytes(int buf_id) {
  switch (buf_id) {
    case 0: return static_cast<int>(g_app.qr_scene.bvhNodes.size() * sizeof(fs::gi::GpuBvhNode));
    case 1: return static_cast<int>(g_app.qr_scene.instances.size() * sizeof(fs::gi::GpuTlasInstance));
    case 2: return static_cast<int>(g_app.qr_scene.triangles.size() * sizeof(fs::gi::GpuTriangle));
    case 3: return static_cast<int>(g_app.qr_scene.materials.size() * sizeof(fs::gi::GpuMaterial));
    case 4: return static_cast<int>(g_app.qr_scene.surfels.size() * sizeof(fs::gi::GpuSurfel));
    case 5: return static_cast<int>(g_app.qr_rgba.size());
    case 6: return static_cast<int>(g_app.qr_fluid_density.size() * sizeof(float));
    default: return 0;
  }
}

PE3D_EXPORT const char* pe3d_quasiray_camera_json() {
  const auto cam = g_app.computeActiveQuasiRayCamera(0.014, 0.0, 0.14);
  char buf[320];
  std::snprintf(
      buf, sizeof(buf),
      "{\"eye\":[%.5f,%.5f,%.5f],\"target\":[%.5f,%.5f,%.5f],\"up\":[%.4f,%.4f,%.4f],"
      "\"fov_y_deg\":%.3f,\"focus_dist\":%.4f,\"view\":%d}",
      cam.eye[0], cam.eye[1], cam.eye[2],
      cam.target[0], cam.target[1], cam.target[2],
      cam.up[0], cam.up[1], cam.up[2],
      cam.fov_y_deg, cam.focus_dist, g_app.qr_scene_kind == 1 ? g_app.sf29_view : g_app.ch27_view);
  g_app.last_qr_cam_json = buf;
  return g_app.last_qr_cam_json.c_str();
}

PE3D_EXPORT uintptr_t pe3d_quasiray_trace_cpu_pass(
    int w, int h, double aperture, double focus_dist, double light_rad, int sample_idx) {
  if (g_app.qr_scene.bvhNodes.empty()) {
    (void)pe3d_quasiray_build_chladni(3200);
  }
  const int cw = std::clamp(w, 64, 960);
  const int ch = std::clamp(h, 48, 600);
  const auto cam = g_app.computeActiveQuasiRayCamera(aperture, focus_dist, light_rad);
  ms::renderQuasiRayCpuProgressivePass(
      g_app.qr_scene, cam, cw, ch, static_cast<uint32_t>(std::max(0, sample_idx)),
      g_app.qr_accum_rgb, g_app.qr_rgba);
  return reinterpret_cast<uintptr_t>(g_app.qr_rgba.data());
}

// Scene 110 (Tab #66): IPC Interpenetration-Free Barrier Contact & Coulomb Stick-Slip Friction Exports
PE3D_EXPORT void pe3d_set_ipc28_params(
    const char* scenario, const char* mode, double d_hat_mm, double mu_s, double mu_k,
    double mass_ratio, double vise_kn, int show_forces, int force_reset) {
  const std::string ns = scenario ? std::string(scenario) : "anvil_1000_1";
  const std::string nm = mode ? std::string(mode) : "ipc_barrier";
  const bool need_rebuild = (force_reset != 0) || !g_app.ipc28_sim ||
                            (ns != g_app.ipc28_scenario) || (nm != g_app.ipc28_mode) ||
                            (std::abs(mass_ratio - g_app.ipc28_mass_ratio) > 1.0) ||
                            (std::abs(d_hat_mm - g_app.ipc28_d_hat_mm) > 0.15) ||
                            (std::abs(vise_kn - g_app.ipc28_vise_kn) > 2.0);
  g_app.ipc28_scenario = ns;
  g_app.ipc28_mode = nm;
  g_app.ipc28_d_hat_mm = std::clamp(d_hat_mm, 1.0, 12.0);
  g_app.ipc28_mu_s = std::clamp(mu_s, 0.05, 1.10);
  g_app.ipc28_mu_k = std::clamp(mu_k, 0.03, g_app.ipc28_mu_s);
  g_app.ipc28_mass_ratio = std::clamp(mass_ratio, 10.0, 2000.0);
  g_app.ipc28_vise_kn = std::clamp(vise_kn, 20.0, 350.0);
  g_app.ipc28_show_forces = (show_forces != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildIpc28();
  } else {
    g_app.ipc28_sim->setFriction(g_app.ipc28_mu_s, g_app.ipc28_mu_k);
    g_app.ipc28_sim->setShowForces(g_app.ipc28_show_forces);
    if (g_app.ipc28_pe.scene) ms::syncIpcContact3DPEScene(g_app.ipc28_pe, *g_app.ipc28_sim);
  }
}
PE3D_EXPORT void pe3d_ipc28_pulse() {
  if (!g_app.ipc28_sim) g_app.rebuildIpc28();
  if (!g_app.ipc28_sim) return;
  g_app.ipc28_sim->triggerImpactPulse();
  (void)g_app.ipc28_sim->step(0.016);
  if (g_app.ipc28_pe.scene) ms::syncIpcContact3DPEScene(g_app.ipc28_pe, *g_app.ipc28_sim);
}
PE3D_EXPORT void pe3d_ipc28_set_view(int view_idx) {
  g_app.ipc28_view = std::clamp(view_idx, 0, 3);
  if (g_app.ipc28_pe.scene) {
    ms::setIpcContactCameraView(g_app.ipc28_pe, g_app.ipc28_view);
  }
  if (g_app.ipc28_view == 1) { g_app.orbit.target_yaw = 0.14; g_app.orbit.target_pitch = 0.12; }
  else if (g_app.ipc28_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.08; }
  else if (g_app.ipc28_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.42; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.28; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_ipc28_status_json() {
  if (!g_app.ipc28_sim) g_app.rebuildIpc28();
  g_app.last_ipc28_json = g_app.ipc28_sim ? g_app.ipc28_sim->statusJson() : "{}";
  return g_app.last_ipc28_json.c_str();
}
PE3D_EXPORT const char* pe3d_ipc28_history_json() {
  if (!g_app.ipc28_sim) g_app.rebuildIpc28();
  g_app.last_ipc28_hist_json = g_app.ipc28_sim ? g_app.ipc28_sim->historyJson() : "{}";
  return g_app.last_ipc28_hist_json.c_str();
}

// Scene 111 (Tab #67): Surface Tension, Worthington Jet, Lotus/Glass, Oobleck & Honey Coiling Exports
PE3D_EXPORT void pe3d_set_sf29_params(
    const char* scenario, double gamma_mn_m, double theta_deg, double speed_ms,
    double temp_c, double conc_pct, int force_reset) {
  const std::string ns = scenario ? std::string(scenario) : "worthington_crown";
  const bool need_rebuild = (force_reset != 0) || !g_app.sf29_sim ||
                            (ns != g_app.sf29_scenario) ||
                            (std::abs(gamma_mn_m - g_app.sf29_gamma) > 1.0) ||
                            (std::abs(theta_deg - g_app.sf29_theta) > 1.0) ||
                            (std::abs(speed_ms - g_app.sf29_speed) > 0.1) ||
                            (std::abs(temp_c - g_app.sf29_temp) > 0.5) ||
                            (std::abs(conc_pct - g_app.sf29_conc) > 0.5);
  g_app.sf29_scenario = ns;
  g_app.sf29_gamma = std::clamp(gamma_mn_m, 15.0, 485.0);
  g_app.sf29_theta = std::clamp(theta_deg, 12.0, 168.0);
  g_app.sf29_speed = std::clamp(speed_ms, 0.4, 7.0);
  g_app.sf29_temp = std::clamp(temp_c, 10.0, 70.0);
  g_app.sf29_conc = std::clamp(conc_pct, 35.0, 62.0);
  if (!g_app.ready) return;
  if (need_rebuild) g_app.rebuildSf29();
}
PE3D_EXPORT void pe3d_sf29_drop() {
  if (!g_app.sf29_sim) g_app.rebuildSf29();
  else {
    g_app.sf29_sim->triggerDrop();
    (void)g_app.sf29_sim->step(0.016);
    if (g_app.sf29_pe.scene) ms::syncSurfaceFluid3DPEScene(g_app.sf29_pe, *g_app.sf29_sim);
  }
}
PE3D_EXPORT void pe3d_sf29_set_view(int view_idx) {
  g_app.sf29_view = std::clamp(view_idx, 0, 3);
  if (g_app.sf29_pe.scene) ms::setSurfaceFluidCameraView(g_app.sf29_pe, g_app.sf29_view);
  if (g_app.sf29_view == 1) { g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.26; }
  else if (g_app.sf29_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else if (g_app.sf29_view == 3) { g_app.orbit.target_yaw = 0.02; g_app.orbit.target_pitch = 0.10; }
  else { g_app.orbit.target_yaw = 0.48; g_app.orbit.target_pitch = 0.42; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_sf29_status_json() {
  if (!g_app.sf29_sim) g_app.rebuildSf29();
  g_app.last_sf29_json = g_app.sf29_sim ? g_app.sf29_sim->statusJson() : "{}";
  return g_app.last_sf29_json.c_str();
}
PE3D_EXPORT const char* pe3d_sf29_rheology_json() {
  if (!g_app.sf29_sim) g_app.rebuildSf29();
  g_app.last_sf29_rheo_json = g_app.sf29_sim ? g_app.sf29_sim->rheologyJson() : "{}";
  return g_app.last_sf29_rheo_json.c_str();
}

// Scene 112 (Tab #68): 3D PC Case Airflow & Thermal Cooling CFD Exports
PE3D_EXPORT void pe3d_set_pc30_params(
    const char* preset, double in_rpm, double ex_rpm, double cpu_w, double gpu_w,
    double dust_pct, double amb_c, int glass_closed, int top_in, int show_slice, int force_reset) {
  const std::string np = preset ? std::string(preset) : "balanced_mesh";
  const bool preset_changed = (np != g_app.pc30_preset);
  g_app.pc30_preset = np;
  g_app.pc30_in_rpm = std::clamp(in_rpm, 400.0, 2600.0);
  g_app.pc30_ex_rpm = std::clamp(ex_rpm, 400.0, 2600.0);
  g_app.pc30_cpu_w = std::clamp(cpu_w, 65.0, 320.0);
  g_app.pc30_gpu_w = std::clamp(gpu_w, 120.0, 550.0);
  g_app.pc30_dust = std::clamp(dust_pct, 0.0, 95.0);
  g_app.pc30_amb = std::clamp(amb_c, 15.0, 38.0);
  g_app.pc30_glass = (glass_closed != 0);
  g_app.pc30_top_in = (top_in != 0);
  g_app.pc30_slice = (show_slice != 0);
  if (!g_app.ready) return;
  if (!g_app.pc30_sim || force_reset != 0 || preset_changed) {
    g_app.rebuildPc30();
  } else {
    ms::PcAirflowConfig c{};
    c.preset = ms::parsePcCoolingPreset(g_app.pc30_preset);
    c.intake_rpm = g_app.pc30_in_rpm;
    c.exhaust_rpm = g_app.pc30_ex_rpm;
    c.cpu_tdp_w = g_app.pc30_cpu_w;
    c.gpu_tdp_w = g_app.pc30_gpu_w;
    c.dust_clog_pct = g_app.pc30_dust;
    c.ambient_c = g_app.pc30_amb;
    c.side_glass_closed = g_app.pc30_glass;
    c.top_front_intake = g_app.pc30_top_in;
    c.show_thermal_slice = g_app.pc30_slice;
    g_app.pc30_sim->updateLiveControls(c);
    if (g_app.pc30_pe.scene) ms::syncPcAirflow3DPEScene(g_app.pc30_pe, *g_app.pc30_sim);
  }
}
PE3D_EXPORT void pe3d_pc30_set_view(int view_idx) {
  g_app.pc30_view = std::clamp(view_idx, 0, 3);
  if (g_app.pc30_pe.scene) ms::setPcAirflowCameraView(g_app.pc30_pe, g_app.pc30_view);
  if (g_app.pc30_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.05; }
  else if (g_app.pc30_view == 2) { g_app.orbit.target_yaw = 0.78; g_app.orbit.target_pitch = 0.24; }
  else if (g_app.pc30_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else { g_app.orbit.target_yaw = 0.24; g_app.orbit.target_pitch = 0.16; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_pc30_status_json() {
  if (!g_app.pc30_sim) g_app.rebuildPc30();
  g_app.last_pc30_json = g_app.pc30_sim ? g_app.pc30_sim->statusJson() : "{}";
  return g_app.last_pc30_json.c_str();
}
PE3D_EXPORT const char* pe3d_pc30_history_json() {
  if (!g_app.pc30_sim) g_app.rebuildPc30();
  g_app.last_pc30_hist_json = g_app.pc30_sim ? g_app.pc30_sim->historyJson() : "{}";
  return g_app.last_pc30_hist_json.c_str();
}

// Scene 113 (Tab #69): 3D Salt Crystal Growth, Supersaturation Nucleation & Dendritic Brine Exports
PE3D_EXPORT void pe3d_set_salt31_params(
    const char* species, double t_start, double t_end, double cool_rate, double evap_rate,
    double conc_mult, double tl_hrs, int seed_on, int show_plume, int force_reset) {
  const std::string ns = species ? std::string(species) : "cuso4_sapphire";
  const bool need_rebuild = (force_reset != 0) || !g_app.salt31_sim ||
                            (ns != g_app.salt31_species) ||
                            (std::abs(t_start - g_app.salt31_t_start) > 0.5) ||
                            (std::abs(conc_mult - g_app.salt31_conc) > 0.01) ||
                            ((seed_on != 0) != g_app.salt31_seed);
  g_app.salt31_species = ns;
  g_app.salt31_t_start = std::clamp(t_start, 22.0, 92.0);
  g_app.salt31_t_end = std::clamp(t_end, 5.0, g_app.salt31_t_start);
  g_app.salt31_cool = std::clamp(cool_rate, 0.2, 25.0);
  g_app.salt31_evap = std::clamp(evap_rate, 0.0, 4.0);
  g_app.salt31_conc = std::clamp(conc_mult, 0.85, 1.45);
  g_app.salt31_tl = std::clamp(tl_hrs, 0.5, 12.0);
  g_app.salt31_seed = (seed_on != 0);
  g_app.salt31_plume = (show_plume != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSalt31();
  } else {
    ms::SaltCrystalConfig c{};
    c.species = ms::parseSaltSpeciesKind(g_app.salt31_species);
    c.start_temp_c = g_app.salt31_t_start;
    c.target_temp_c = g_app.salt31_t_end;
    c.cooling_rate_c_hr = g_app.salt31_cool;
    c.evap_rate_pct_hr = g_app.salt31_evap;
    c.initial_conc_mult = g_app.salt31_conc;
    c.timelapse_hrs_per_s = g_app.salt31_tl;
    c.seed_on_string = g_app.salt31_seed;
    c.show_ion_plume = g_app.salt31_plume;
    g_app.salt31_sim->updateLiveControls(c);
    if (g_app.salt31_pe.scene) ms::syncSaltCrystal3DPEScene(g_app.salt31_pe, *g_app.salt31_sim);
  }
}
PE3D_EXPORT void pe3d_salt31_drop_seed() {
  if (!g_app.salt31_sim) g_app.rebuildSalt31();
  if (!g_app.salt31_sim) return;
  g_app.salt31_sim->dropFreshSeed();
  if (g_app.salt31_pe.scene) ms::syncSaltCrystal3DPEScene(g_app.salt31_pe, *g_app.salt31_sim);
}
PE3D_EXPORT void pe3d_salt31_set_view(int view_idx) {
  g_app.salt31_view = std::clamp(view_idx, 0, 3);
  if (g_app.salt31_pe.scene) ms::setSaltCrystalCameraView(g_app.salt31_pe, g_app.salt31_view);
  if (g_app.salt31_view == 1) { g_app.orbit.target_yaw = 0.35; g_app.orbit.target_pitch = 0.18; }
  else if (g_app.salt31_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.42; }
  else if (g_app.salt31_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.08; }
  else { g_app.orbit.target_yaw = 0.42; g_app.orbit.target_pitch = 0.34; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_salt31_status_json() {
  if (!g_app.salt31_sim) g_app.rebuildSalt31();
  g_app.last_salt31_json = g_app.salt31_sim ? g_app.salt31_sim->statusJson() : "{}";
  return g_app.last_salt31_json.c_str();
}
PE3D_EXPORT const char* pe3d_salt31_phase_json() {
  if (!g_app.salt31_sim) g_app.rebuildSalt31();
  g_app.last_salt31_phase_json = g_app.salt31_sim ? g_app.salt31_sim->phaseDiagramJson() : "{}";
  return g_app.last_salt31_phase_json.c_str();
}

// Scene 114 (Tab #70): 2-Way Coupled Fire, Pyrolysis & Eurocode 3 Structural Collapse Exports
PE3D_EXPORT void pe3d_set_fire32_params(
    const char* scen, double hrr_mw, double sfrm_mm, double load_ratio, double vent,
    double tl_min, int sprinklers, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "bare_steel_warehouse";
  const bool need_rebuild = (force_reset != 0) || !g_app.fire32_sim || (ns != g_app.fire32_scen);
  g_app.fire32_scen = ns;
  g_app.fire32_hrr = std::clamp(hrr_mw, 4.0, 45.0);
  g_app.fire32_sfrm = std::clamp(sfrm_mm, 0.0, 40.0);
  g_app.fire32_load = std::clamp(load_ratio, 0.20, 0.85);
  g_app.fire32_vent = std::clamp(vent, 0.20, 1.00);
  g_app.fire32_tl = std::clamp(tl_min, 0.5, 10.0);
  g_app.fire32_sprink = (sprinklers != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildFire32();
  } else {
    ms::FireCollapseConfig c{};
    c.scenario = ms::parseFireCollapseScenario(g_app.fire32_scen);
    c.fire_hrr_mw = g_app.fire32_hrr;
    c.fireproofing_mm = g_app.fire32_sfrm;
    c.live_load_ratio = g_app.fire32_load;
    c.ventilation_factor = g_app.fire32_vent;
    c.timelapse_min_per_s = g_app.fire32_tl;
    c.sprinklers_active = g_app.fire32_sprink;
    g_app.fire32_sim->updateLiveControls(c);
    if (g_app.fire32_pe.scene) ms::syncFireCollapse3DPEScene(g_app.fire32_pe, *g_app.fire32_sim);
  }
}
PE3D_EXPORT void pe3d_fire32_flashover() {
  if (!g_app.fire32_sim) g_app.rebuildFire32();
  if (!g_app.fire32_sim) return;
  g_app.fire32_sprink = false;
  g_app.fire32_sim->triggerFlashoverSurge();
  if (g_app.fire32_pe.scene) ms::syncFireCollapse3DPEScene(g_app.fire32_pe, *g_app.fire32_sim);
}
PE3D_EXPORT void pe3d_fire32_set_view(int view_idx) {
  g_app.fire32_view = std::clamp(view_idx, 0, 3);
  if (g_app.fire32_pe.scene) ms::setFireCollapseCameraView(g_app.fire32_pe, g_app.fire32_view);
  if (g_app.fire32_view == 1) { g_app.orbit.target_yaw = 0.25; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.fire32_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.08; }
  else if (g_app.fire32_view == 3) { g_app.orbit.target_yaw = 0.52; g_app.orbit.target_pitch = 0.62; }
  else { g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.24; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_fire32_status_json() {
  if (!g_app.fire32_sim) g_app.rebuildFire32();
  g_app.last_fire32_json = g_app.fire32_sim ? g_app.fire32_sim->statusJson() : "{}";
  return g_app.last_fire32_json.c_str();
}
PE3D_EXPORT const char* pe3d_fire32_history_json() {
  if (!g_app.fire32_sim) g_app.rebuildFire32();
  g_app.last_fire32_hist_json = g_app.fire32_sim ? g_app.fire32_sim->historyJson() : "{}";
  return g_app.last_fire32_hist_json.c_str();
}

// Scene 115 (Tab #71): 3D Ferrofluid Rosensweig MHD Spikes & Lenz Eddy-Current Braking Exports
PE3D_EXPORT void pe3d_set_ferro33_params(
    const char* scen, double b_mt, double sigma_mnm, double chi, double temp_k,
    double br_t, int orbit_probe, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "rosensweig_dish";
  const bool need_rebuild = (force_reset != 0) || !g_app.ferro33_sim || (ns != g_app.ferro33_scen);
  g_app.ferro33_scen = ns;
  g_app.ferro33_b = std::clamp(b_mt, 0.0, 280.0);
  g_app.ferro33_sigma = std::clamp(sigma_mnm, 15.0, 72.0);
  g_app.ferro33_chi = std::clamp(chi, 0.6, 6.0);
  g_app.ferro33_temp_k = std::clamp(temp_k, 77.0, 400.0);
  g_app.ferro33_br = std::clamp(br_t, 0.40, 1.48);
  g_app.ferro33_orbit = (orbit_probe != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildFerro33();
  } else {
    ms::FerroLenzConfig c{};
    c.scenario = ms::parseFerroLenzScenario(g_app.ferro33_scen);
    c.coil_field_mt = g_app.ferro33_b;
    c.surface_tension_mnm = g_app.ferro33_sigma;
    c.susceptibility = g_app.ferro33_chi;
    c.tube_temp_k = g_app.ferro33_temp_k;
    c.magnet_br_t = g_app.ferro33_br;
    c.orbit_probe_magnet = g_app.ferro33_orbit;
    g_app.ferro33_sim->updateLiveControls(c);
    if (g_app.ferro33_pe.scene) ms::syncFerroLenz3DPEScene(g_app.ferro33_pe, *g_app.ferro33_sim);
  }
}
PE3D_EXPORT void pe3d_ferro33_release() {
  if (!g_app.ferro33_sim) g_app.rebuildFerro33();
  if (!g_app.ferro33_sim) return;
  g_app.ferro33_sim->releaseMagnets();
  if (g_app.ferro33_pe.scene) ms::syncFerroLenz3DPEScene(g_app.ferro33_pe, *g_app.ferro33_sim);
}
PE3D_EXPORT void pe3d_ferro33_pulse() {
  if (!g_app.ferro33_sim) g_app.rebuildFerro33();
  if (!g_app.ferro33_sim) return;
  g_app.ferro33_sim->pulseMagneticField();
  if (g_app.ferro33_pe.scene) ms::syncFerroLenz3DPEScene(g_app.ferro33_pe, *g_app.ferro33_sim);
}
PE3D_EXPORT void pe3d_ferro33_set_view(int view_idx) {
  g_app.ferro33_view = std::clamp(view_idx, 0, 3);
  if (g_app.ferro33_pe.scene) ms::setFerroLenzCameraView(g_app.ferro33_pe, g_app.ferro33_view);
  if (g_app.ferro33_view == 1) { g_app.orbit.target_yaw = 0.25; g_app.orbit.target_pitch = 0.36; }
  else if (g_app.ferro33_view == 2) { g_app.orbit.target_yaw = -0.10; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.ferro33_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else { g_app.orbit.target_yaw = 0.14; g_app.orbit.target_pitch = 0.32; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_ferro33_status_json() {
  if (!g_app.ferro33_sim) g_app.rebuildFerro33();
  g_app.last_ferro33_json = g_app.ferro33_sim ? g_app.ferro33_sim->statusJson() : "{}";
  return g_app.last_ferro33_json.c_str();
}
PE3D_EXPORT const char* pe3d_ferro33_curve_json() {
  if (!g_app.ferro33_sim) g_app.rebuildFerro33();
  g_app.last_ferro33_curve_json = g_app.ferro33_sim ? g_app.ferro33_sim->curveJson() : "{}";
  return g_app.last_ferro33_curve_json.c_str();
}

// Scene 116 (Tab #72): Long-Term 3D Wood Combustion Hearth Exports
PE3D_EXPORT void pe3d_set_wood34_params(
    const char* species, double mc_pct, double diam_cm, double air_ms, double o2_pct,
    double tl_min, int cut_zones, int force_reset) {
  const std::string ns = species ? std::string(species) : "seasoned_oak";
  const bool need_rebuild = (force_reset != 0) || !g_app.wood34_sim || (ns != g_app.wood34_species) ||
                            (std::abs(mc_pct - g_app.wood34_mc) > 0.5) ||
                            (std::abs(diam_cm - g_app.wood34_diam) > 0.5);
  g_app.wood34_species = ns;
  g_app.wood34_mc = std::clamp(mc_pct, 4.0, 65.0);
  g_app.wood34_diam = std::clamp(diam_cm, 8.0, 24.0);
  g_app.wood34_air = std::clamp(air_ms, 0.10, 4.0);
  g_app.wood34_o2 = std::clamp(o2_pct, 10.0, 28.0);
  g_app.wood34_tl = std::clamp(tl_min, 0.5, 18.0);
  g_app.wood34_cut = (cut_zones != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildWood34();
  } else {
    ms::WoodBurningConfig c{};
    c.species = ms::parseWoodSpeciesKind(g_app.wood34_species);
    c.moisture_pct = g_app.wood34_mc;
    c.log_diameter_cm = g_app.wood34_diam;
    c.airflow_ms = g_app.wood34_air;
    c.ambient_o2_pct = g_app.wood34_o2;
    c.timelapse_min_per_s = g_app.wood34_tl;
    c.show_cutaway_zones = g_app.wood34_cut;
    g_app.wood34_sim->updateLiveControls(c);
    if (g_app.wood34_pe.scene) ms::syncWoodBurning3DPEScene(g_app.wood34_pe, *g_app.wood34_sim);
  }
}
PE3D_EXPORT void pe3d_wood34_bellows() {
  if (!g_app.wood34_sim) g_app.rebuildWood34();
  if (!g_app.wood34_sim) return;
  g_app.wood34_sim->blowBellowsGust();
  if (g_app.wood34_pe.scene) ms::syncWoodBurning3DPEScene(g_app.wood34_pe, *g_app.wood34_sim);
}
PE3D_EXPORT void pe3d_wood34_poke() {
  if (!g_app.wood34_sim) g_app.rebuildWood34();
  if (!g_app.wood34_sim) return;
  g_app.wood34_sim->pokeAndCrackLog();
  if (g_app.wood34_pe.scene) ms::syncWoodBurning3DPEScene(g_app.wood34_pe, *g_app.wood34_sim);
}
PE3D_EXPORT void pe3d_wood34_set_view(int view_idx) {
  g_app.wood34_view = std::clamp(view_idx, 0, 3);
  if (g_app.wood34_pe.scene) ms::setWoodBurningCameraView(g_app.wood34_pe, g_app.wood34_view);
  if (g_app.wood34_view == 1) { g_app.orbit.target_yaw = 0.22; g_app.orbit.target_pitch = 0.24; }
  else if (g_app.wood34_view == 2) { g_app.orbit.target_yaw = 1.28; g_app.orbit.target_pitch = 0.18; }
  else if (g_app.wood34_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.25; }
  else { g_app.orbit.target_yaw = 0.44; g_app.orbit.target_pitch = 0.36; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_wood34_status_json() {
  if (!g_app.wood34_sim) g_app.rebuildWood34();
  g_app.last_wood34_json = g_app.wood34_sim ? g_app.wood34_sim->statusJson() : "{}";
  return g_app.last_wood34_json.c_str();
}
PE3D_EXPORT const char* pe3d_wood34_history_json() {
  if (!g_app.wood34_sim) g_app.rebuildWood34();
  g_app.last_wood34_hist_json = g_app.wood34_sim ? g_app.wood34_sim->historyJson() : "{}";
  return g_app.last_wood34_hist_json.c_str();
}

// Scene 117 (Tab #73): 3D Navier-Stokes Air-Mass & Volumetric Smoke CFD Exports
PE3D_EXPORT void pe3d_set_air35_params(
    const char* scen, double buoy, double vort_eps, double wind_ms,
    int use_macc, int obs_on, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "buoyant_plume_vortices";
  const bool need_rebuild = (force_reset != 0) || !g_app.air35_sim || (ns != g_app.air35_scen);
  g_app.air35_scen = ns;
  g_app.air35_buoy = std::clamp(buoy, 0.2, 8.0);
  g_app.air35_vort = std::clamp(vort_eps, 0.0, 6.0);
  g_app.air35_wind = std::clamp(wind_ms, -2.5, 4.0);
  g_app.air35_macc = (use_macc != 0);
  g_app.air35_obs = (obs_on != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildAir35();
  } else {
    ms::AirFluidConfig c{};
    c.scenario = ms::parseAirFluidScenario(g_app.air35_scen);
    c.buoyancy_strength = g_app.air35_buoy;
    c.vorticity_eps = g_app.air35_vort;
    c.crosswind_ms = g_app.air35_wind;
    c.use_maccormack = g_app.air35_macc;
    c.obstacle_enabled = g_app.air35_obs;
    g_app.air35_sim->updateLiveControls(c);
    if (g_app.air35_pe.scene) ms::syncAirFluid3DPEScene(g_app.air35_pe, *g_app.air35_sim);
  }
}
PE3D_EXPORT void pe3d_air35_fire_rings() {
  if (!g_app.air35_sim) g_app.rebuildAir35();
  if (!g_app.air35_sim) return;
  g_app.air35_sim->fireVortexRingPair();
  if (g_app.air35_pe.scene) ms::syncAirFluid3DPEScene(g_app.air35_pe, *g_app.air35_sim);
}
PE3D_EXPORT void pe3d_air35_set_view(int view_idx) {
  g_app.air35_view = std::clamp(view_idx, 0, 3);
  if (g_app.air35_pe.scene) ms::setAirFluidCameraView(g_app.air35_pe, g_app.air35_view);
  if (g_app.air35_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.06; }
  else if (g_app.air35_view == 2) { g_app.orbit.target_yaw = 0.22; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.air35_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.28; }
  else if (g_app.air35_scen == "vortex_ring_cannon") { g_app.orbit.target_yaw = 0.88; g_app.orbit.target_pitch = 0.14; }
  else { g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.22; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_air35_status_json() {
  if (!g_app.air35_sim) g_app.rebuildAir35();
  g_app.last_air35_json = g_app.air35_sim ? g_app.air35_sim->statusJson() : "{}";
  return g_app.last_air35_json.c_str();
}
PE3D_EXPORT const char* pe3d_air35_profile_json() {
  if (!g_app.air35_sim) g_app.rebuildAir35();
  g_app.last_air35_prof_json = g_app.air35_sim ? g_app.air35_sim->profileJson() : "{}";
  return g_app.last_air35_prof_json.c_str();
}

// Scene 118 (Tab #74): 3D Thermo-Viscoplastic Volcanic Lava Flow & Ocean Quench Exports
PE3D_EXPORT void pe3d_set_lava36_params(
    const char* scen, double temp_c, double sio2_pct, double rate, double slope_deg,
    int dam_on, int ocean_on, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "pahoehoe_channel";
  const bool need_rebuild = (force_reset != 0) || !g_app.lava36_sim || (ns != g_app.lava36_scen);
  g_app.lava36_scen = ns;
  g_app.lava36_temp = std::clamp(temp_c, 960.0, 1250.0);
  g_app.lava36_sio2 = std::clamp(sio2_pct, 46.0, 64.0);
  g_app.lava36_rate = std::clamp(rate, 0.0, 2.5);
  g_app.lava36_slope = std::clamp(slope_deg, 4.0, 28.0);
  g_app.lava36_dam = (dam_on != 0);
  g_app.lava36_ocean = (ocean_on != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildLava36();
  } else {
    ms::LavaFlowConfig c{};
    c.scenario = ms::parseLavaScenario(g_app.lava36_scen);
    c.eruption_temp_c = g_app.lava36_temp;
    c.silica_pct = g_app.lava36_sio2;
    c.eruption_rate = g_app.lava36_rate;
    c.slope_deg = g_app.lava36_slope;
    c.dam_enabled = g_app.lava36_dam;
    c.ocean_enabled = g_app.lava36_ocean;
    g_app.lava36_sim->updateLiveControls(c);
    if (g_app.lava36_pe.scene) ms::syncVolcanicLava3DPEScene(g_app.lava36_pe, *g_app.lava36_sim);
  }
}
PE3D_EXPORT void pe3d_lava36_surge() {
  if (!g_app.lava36_sim) g_app.rebuildLava36();
  if (!g_app.lava36_sim) return;
  g_app.lava36_sim->triggerEruptionSurge();
  if (g_app.lava36_pe.scene) ms::syncVolcanicLava3DPEScene(g_app.lava36_pe, *g_app.lava36_sim);
}
PE3D_EXPORT void pe3d_lava36_set_view(int view_idx) {
  g_app.lava36_view = std::clamp(view_idx, 0, 3);
  if (g_app.lava36_pe.scene) ms::setVolcanicLavaCameraView(g_app.lava36_pe, g_app.lava36_view);
  if (g_app.lava36_view == 1) { g_app.orbit.target_yaw = 0.25; g_app.orbit.target_pitch = 0.42; }
  else if (g_app.lava36_view == 2) { g_app.orbit.target_yaw = -0.35; g_app.orbit.target_pitch = 0.34; }
  else if (g_app.lava36_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.30; }
  else { g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.46; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_lava36_status_json() {
  if (!g_app.lava36_sim) g_app.rebuildLava36();
  g_app.last_lava36_json = g_app.lava36_sim ? g_app.lava36_sim->statusJson() : "{}";
  return g_app.last_lava36_json.c_str();
}
PE3D_EXPORT const char* pe3d_lava36_profile_json() {
  if (!g_app.lava36_sim) g_app.rebuildLava36();
  g_app.last_lava36_prof_json = g_app.lava36_sim ? g_app.lava36_sim->profileJson() : "{}";
  return g_app.last_lava36_prof_json.c_str();
}

// Scene 119 (Tab #75): 3D Liquid Metals & Hand-Melting Alloys Exports
PE3D_EXPORT void pe3d_set_lm37_params(
    const char* scen, double temp_c, double imp, double gam, double finger_n,
    int coal_on, int oxide_on, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "gallium_hand_melt";
  const bool need_rebuild = (force_reset != 0) || !g_app.lm37_sim || (ns != g_app.lm37_scen);
  g_app.lm37_scen = ns;
  g_app.lm37_temp = std::clamp(temp_c, 5.0, 90.0);
  g_app.lm37_imp = std::clamp(imp, 0.2, 2.5);
  g_app.lm37_gam = std::clamp(gam, 0.3, 2.5);
  g_app.lm37_load = std::clamp(finger_n, 2.0, 50.0);
  g_app.lm37_coal = (coal_on != 0);
  g_app.lm37_oxide = (oxide_on != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildLm37();
  } else {
    ms::LiquidMetalsConfig c{};
    c.scenario = ms::parseLiquidMetalScenario(g_app.lm37_scen);
    c.plate_temp_c = g_app.lm37_temp;
    c.impact_energy = g_app.lm37_imp;
    c.surface_tension_mul = g_app.lm37_gam;
    c.finger_load_n = g_app.lm37_load;
    c.coalesce_enabled = g_app.lm37_coal;
    c.oxide_skin_enabled = g_app.lm37_oxide;
    g_app.lm37_sim->updateLiveControls(c);
    if (g_app.lm37_pe.scene) ms::syncLiquidMetals3DPEScene(g_app.lm37_pe, *g_app.lm37_sim);
  }
}
PE3D_EXPORT void pe3d_lm37_impact() {
  if (!g_app.lm37_sim) g_app.rebuildLm37();
  if (!g_app.lm37_sim) return;
  g_app.lm37_sim->triggerImpactOrPress();
  if (g_app.lm37_pe.scene) ms::syncLiquidMetals3DPEScene(g_app.lm37_pe, *g_app.lm37_sim);
}
PE3D_EXPORT void pe3d_lm37_set_view(int view_idx) {
  g_app.lm37_view = std::clamp(view_idx, 0, 3);
  if (g_app.lm37_pe.scene) ms::setLiquidMetalsCameraView(g_app.lm37_pe, g_app.lm37_view);
  if (g_app.lm37_view == 1) { g_app.orbit.target_yaw = 0.22; g_app.orbit.target_pitch = 0.12; }
  else if (g_app.lm37_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.32; }
  else if (g_app.lm37_view == 3) { g_app.orbit.target_yaw = 0.45; g_app.orbit.target_pitch = 0.26; }
  else if (g_app.lm37_scen == "oxide_film_trail") { g_app.orbit.target_yaw = 0.24; g_app.orbit.target_pitch = 0.78; }
  else { g_app.orbit.target_yaw = 0.32; g_app.orbit.target_pitch = 0.48; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_lm37_status_json() {
  if (!g_app.lm37_sim) g_app.rebuildLm37();
  g_app.last_lm37_json = g_app.lm37_sim ? g_app.lm37_sim->statusJson() : "{}";
  return g_app.last_lm37_json.c_str();
}
PE3D_EXPORT const char* pe3d_lm37_profile_json() {
  if (!g_app.lm37_sim) g_app.rebuildLm37();
  g_app.last_lm37_prof_json = g_app.lm37_sim ? g_app.lm37_sim->profileJson() : "{}";
  return g_app.last_lm37_prof_json.c_str();
}

// Scene 120 (Tab #76): SOTA 3D Solar Photosphere, Sunspot Magnetoconvection & Coronal MHD Exports
PE3D_EXPORT void pe3d_set_sun38_params(
    const char* scen, int band, double b_gauss, double shear, double rate, double loop_dens,
    int show_earth, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "sunspot_coronal_loops";
  const bool need_rebuild = (force_reset != 0) || !g_app.sun38_sim || (ns != g_app.sun38_scen);
  g_app.sun38_scen = ns;
  g_app.sun38_band = std::clamp(band, 0, 4);
  g_app.sun38_b = std::clamp(b_gauss, 600.0, 4600.0);
  g_app.sun38_shear = std::clamp(shear, 0.0, 1.5);
  g_app.sun38_rate = std::clamp(rate, 0.2, 2.5);
  g_app.sun38_dens = std::clamp(loop_dens, 0.2, 2.0);
  g_app.sun38_earth = (show_earth != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSun38();
  } else {
    ms::SolarSurfaceConfig c{};
    c.scenario = ms::parseSolarScenario(g_app.sun38_scen);
    c.spectral_band = ms::parseSolarSpectralBand(g_app.sun38_band);
    c.sunspot_b_gauss = g_app.sun38_b;
    c.magnetic_shear = g_app.sun38_shear;
    c.activity_rate = g_app.sun38_rate;
    c.loop_density = g_app.sun38_dens;
    c.show_earth_scale = g_app.sun38_earth;
    g_app.sun38_sim->updateLiveControls(c);
    if (g_app.sun38_pe.scene) ms::syncSolarSurface3DPEScene(g_app.sun38_pe, *g_app.sun38_sim);
  }
}
PE3D_EXPORT void pe3d_sun38_flare() {
  if (!g_app.sun38_sim) g_app.rebuildSun38();
  if (!g_app.sun38_sim) return;
  g_app.sun38_sim->triggerSolarFlareCME();
  if (g_app.sun38_pe.scene) ms::syncSolarSurface3DPEScene(g_app.sun38_pe, *g_app.sun38_sim);
}
PE3D_EXPORT void pe3d_sun38_set_view(int view_idx) {
  g_app.sun38_view = std::clamp(view_idx, 0, 3);
  if (g_app.sun38_pe.scene) ms::setSolarSurfaceCameraView(g_app.sun38_pe, g_app.sun38_view);
  if (g_app.sun38_view == 1) { g_app.orbit.target_yaw = 0.08; g_app.orbit.target_pitch = 1.10; }
  else if (g_app.sun38_view == 2) { g_app.orbit.target_yaw = 0.12; g_app.orbit.target_pitch = 0.09; }
  else if (g_app.sun38_view == 3) { g_app.orbit.target_yaw = -0.32; g_app.orbit.target_pitch = 0.56; }
  else if (g_app.sun38_scen == "dkist_granulation_macro") { g_app.orbit.target_yaw = 0.08; g_app.orbit.target_pitch = 1.10; }
  else if (g_app.sun38_scen == "limb_prominence_cme") { g_app.orbit.target_yaw = 0.12; g_app.orbit.target_pitch = 0.09; }
  else { g_app.orbit.target_yaw = 0.22; g_app.orbit.target_pitch = 0.36; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_sun38_status_json() {
  if (!g_app.sun38_sim) g_app.rebuildSun38();
  g_app.last_sun38_json = g_app.sun38_sim ? g_app.sun38_sim->statusJson() : "{}";
  return g_app.last_sun38_json.c_str();
}
PE3D_EXPORT const char* pe3d_sun38_profile_json() {
  if (!g_app.sun38_sim) g_app.rebuildSun38();
  g_app.last_sun38_prof_json = g_app.sun38_sim ? g_app.sun38_sim->profileJson() : "{}";
  return g_app.last_sun38_prof_json.c_str();
}

// Scene 121 (Tab #77): 3D M249 SAW 700+ Round Rapid-Fire & Suppressor Meltdown Exports
PE3D_EXPORT void pe3d_set_m249_params(
    const char* scen, int alloy, double target_rds, double rpm, double speed_mul, double wind_ms,
    int cutaway, int force_reset) {
  const std::string ns = scen ? std::string(scen) : "inconel_700_belt";
  const int na = std::clamp(alloy, 0, 3);
  const bool need_rebuild = (force_reset != 0) || !g_app.m249_sim || (ns != g_app.m249_scen) || (na != g_app.m249_alloy);
  g_app.m249_scen = ns;
  g_app.m249_alloy = na;
  g_app.m249_rds = std::clamp(target_rds, 150.0, 1100.0);
  g_app.m249_rpm = std::clamp(rpm, 650.0, 950.0);
  g_app.m249_spd = std::clamp(speed_mul, 0.5, 8.0);
  g_app.m249_wind = std::clamp(wind_ms, 0.0, 5.0);
  g_app.m249_cut = (cutaway != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildM249();
  } else {
    ms::M249MeltdownConfig c{};
    c.scenario = ms::parseM249Scenario(g_app.m249_scen);
    c.alloy = static_cast<ms::SuppressorAlloyKind>(g_app.m249_alloy);
    c.target_rounds = g_app.m249_rds;
    c.base_rpm = g_app.m249_rpm;
    c.fire_speed_mul = g_app.m249_spd;
    c.ambient_wind_ms = g_app.m249_wind;
    c.cutaway_baffles = g_app.m249_cut;
    g_app.m249_sim->updateLiveControls(c);
    if (g_app.m249_pe.scene) ms::syncM249Meltdown3DPEScene(g_app.m249_pe, *g_app.m249_sim);
  }
}
PE3D_EXPORT void pe3d_m249_burst() {
  if (!g_app.m249_sim) g_app.rebuildM249();
  if (!g_app.m249_sim) return;
  g_app.m249_sim->triggerExtraBurst(200);
  if (g_app.m249_pe.scene) ms::syncM249Meltdown3DPEScene(g_app.m249_pe, *g_app.m249_sim);
}
PE3D_EXPORT void pe3d_m249_set_view(int view_idx) {
  g_app.m249_view = std::clamp(view_idx, 0, 3);
  if (g_app.m249_pe.scene) ms::setM249MeltdownCameraView(g_app.m249_pe, g_app.m249_view);
  if (g_app.m249_view == 1) { g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.18; }
  else if (g_app.m249_view == 2) { g_app.orbit.target_yaw = 0.03; g_app.orbit.target_pitch = 0.07; }
  else if (g_app.m249_view == 3) { g_app.orbit.target_yaw = 0.24; g_app.orbit.target_pitch = 0.20; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.21; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_m249_status_json() {
  if (!g_app.m249_sim) g_app.rebuildM249();
  g_app.last_m249_json = g_app.m249_sim ? g_app.m249_sim->statusJson() : "{}";
  return g_app.last_m249_json.c_str();
}
PE3D_EXPORT const char* pe3d_m249_profile_json() {
  if (!g_app.m249_sim) g_app.rebuildM249();
  g_app.last_m249_prof_json = g_app.m249_sim ? g_app.m249_sim->profileJson() : "{}";
  return g_app.last_m249_prof_json.c_str();
}

// Scene 122 (Tab #78): 3D Smartphone Multi-Element Aspheric & Tetraprism Computational Optics Exports
PE3D_EXPORT void pe3d_set_optics_params(
    const char* scen, double fnum, double field_deg, double focus_mm,
    int ar_on, int ghosts_on, int full_spec, int force_reset) {
  const std::string ns = (scen && *scen) ? std::string(scen) : std::string("gullwing_7p_main");
  const bool need_rebuild = (force_reset != 0) || !g_app.opt_sim || (ns != g_app.opt_scen);
  g_app.opt_scen = ns;
  g_app.opt_fnum = std::clamp(fnum, 1.4, 8.0);
  g_app.opt_field = std::clamp(field_deg, -35.0, 35.0);
  g_app.opt_focus = std::clamp(focus_mm, -0.60, 0.60);
  g_app.opt_ar = (ar_on != 0);
  g_app.opt_ghost = (ghosts_on != 0);
  g_app.opt_spec = (full_spec != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildOptics40();
  } else {
    ms::SmartphoneOpticsConfig c{};
    c.scenario = ms::parseSmartphoneOpticsScenario(g_app.opt_scen);
    c.f_number = g_app.opt_fnum;
    c.field_angle_deg = g_app.opt_field;
    c.focus_shift_mm = g_app.opt_focus;
    c.ar_coated = g_app.opt_ar;
    c.show_ghosts = g_app.opt_ghost;
    c.full_spectrum = g_app.opt_spec;
    g_app.opt_sim->updateLiveControls(c);
    if (g_app.opt_pe.scene) ms::syncSmartphoneOptics3DPEScene(g_app.opt_pe, *g_app.opt_sim);
  }
}
PE3D_EXPORT void pe3d_optics_set_view(int view_idx) {
  g_app.opt_view = std::clamp(view_idx, 0, 3);
  if (g_app.opt_pe.scene) ms::setSmartphoneOpticsCameraView(g_app.opt_pe, g_app.opt_view);
  if (g_app.opt_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.02; }
  else if (g_app.opt_view == 2) { g_app.orbit.target_yaw = -0.45; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.opt_view == 3) { g_app.orbit.target_yaw = -1.18; g_app.orbit.target_pitch = 0.16; }
  else { g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_optics_status_json() {
  if (!g_app.opt_sim) g_app.rebuildOptics40();
  g_app.last_opt_json = g_app.opt_sim ? g_app.opt_sim->statusJson() : "{}";
  return g_app.last_opt_json.c_str();
}
PE3D_EXPORT const char* pe3d_optics_spot_json() {
  if (!g_app.opt_sim) g_app.rebuildOptics40();
  g_app.last_opt_spot_json = g_app.opt_sim ? g_app.opt_sim->spotDiagramJson() : "{}";
  return g_app.last_opt_spot_json.c_str();
}

// Scene 123 (Tab #79): 3D Supersonic Wind-Tunnel & Optical Schlieren / Mach-Diamond Exports
PE3D_EXPORT void pe3d_set_schlieren_params(
    const char* scen, int optics_mode, double mach, double aoa_deg,
    double npr, double knife_deg, double gain, int force_reset) {
  const std::string ns = (scen && *scen) ? std::string(scen) : std::string("bullet_ogive");
  const bool need_rebuild = (force_reset != 0) || !g_app.sch_sim || (ns != g_app.sch_scen) ||
                            (std::abs(aoa_deg - g_app.sch_aoa) > 0.25);
  g_app.sch_scen = ns;
  g_app.sch_mode = std::clamp(optics_mode, 0, 3);
  g_app.sch_mach = std::clamp(mach, 1.15, 5.5);
  g_app.sch_aoa = std::clamp(aoa_deg, -12.0, 12.0);
  g_app.sch_npr = std::clamp(npr, 0.40, 1.85);
  g_app.sch_knife = std::clamp(knife_deg, 0.0, 180.0);
  g_app.sch_gain = std::clamp(gain, 0.35, 2.8);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSchlieren41();
  } else {
    ms::SupersonicSchlierenConfig c{};
    c.scenario = ms::parseSupersonicScenario(g_app.sch_scen);
    c.optics_mode = static_cast<ms::SchlierenOpticsMode>(g_app.sch_mode);
    c.mach_number = g_app.sch_mach;
    c.angle_of_attack_deg = g_app.sch_aoa;
    c.nozzle_pressure_ratio = g_app.sch_npr;
    c.knife_angle_deg = g_app.sch_knife;
    c.schlieren_gain = g_app.sch_gain;
    g_app.sch_sim->updateLiveControls(c);
    if (g_app.sch_pe.scene) ms::syncSupersonicSchlieren3DPEScene(g_app.sch_pe, *g_app.sch_sim);
  }
}
PE3D_EXPORT void pe3d_schlieren_set_view(int view_idx) {
  g_app.sch_view = std::clamp(view_idx, 0, 3);
  if (g_app.sch_pe.scene) ms::setSupersonicSchlierenCameraView(g_app.sch_pe, g_app.sch_view);
  if (g_app.sch_view == 1) { g_app.orbit.target_yaw = 0.38; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.sch_view == 2) { g_app.orbit.target_yaw = 0.06; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.sch_view == 3) { g_app.orbit.target_yaw = 0.52; g_app.orbit.target_pitch = 0.12; }
  else { g_app.orbit.target_yaw = 0.08; g_app.orbit.target_pitch = 0.03; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_schlieren_status_json() {
  if (!g_app.sch_sim) g_app.rebuildSchlieren41();
  g_app.last_sch_json = g_app.sch_sim ? g_app.sch_sim->statusJson() : "{}";
  return g_app.last_sch_json.c_str();
}
PE3D_EXPORT const char* pe3d_schlieren_profile_json() {
  if (!g_app.sch_sim) g_app.rebuildSchlieren41();
  g_app.last_sch_prof_json = g_app.sch_sim ? g_app.sch_sim->profileJson() : "{}";
  return g_app.last_sch_prof_json.c_str();
}

// Scene 124 (Tab #80): 3D High-Voltage Lichtenberg Dielectric Breakdown & Thermal Plasma Exports
PE3D_EXPORT void pe3d_set_dielectric_params(
    const char* scen, double kv, double eta, double buoy, double rate_hz,
    int led_mode, int seed, int force_reset) {
  const std::string ns = (scen && *scen) ? std::string(scen) : std::string("pmma_captured_lightning");
  const uint32_t nseed = (seed > 0) ? static_cast<uint32_t>(seed) : 1337u;
  const bool need_rebuild = (force_reset != 0) || !g_app.diel_sim || (ns != g_app.diel_scen) ||
                            (std::abs(eta - g_app.diel_eta) > 0.08) || (nseed != g_app.diel_seed);
  g_app.diel_scen = ns;
  g_app.diel_kv = std::clamp(kv, 1.5, 5500.0);
  g_app.diel_eta = std::clamp(eta, 0.8, 5.0);
  g_app.diel_buoy = std::clamp(buoy, 0.3, 2.5);
  g_app.diel_rate = std::clamp(rate_hz, 0.15, 4.5);
  g_app.diel_led = std::clamp(led_mode, 0, 3);
  g_app.diel_seed = nseed;
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildDielectric42();
  } else {
    ms::DielectricBreakdownConfig c{};
    c.scenario = ms::parseDielectricScenario(g_app.diel_scen);
    c.voltage_kv = g_app.diel_kv;
    c.eta_exponent = g_app.diel_eta;
    c.buoyancy_scale = g_app.diel_buoy;
    c.pulse_rate_hz = g_app.diel_rate;
    c.led_color_mode = g_app.diel_led;
    c.seed = g_app.diel_seed;
    g_app.diel_sim->updateLiveControls(c);
    if (g_app.diel_pe.scene) ms::syncDielectricBreakdown3DPEScene(g_app.diel_pe, *g_app.diel_sim);
  }
}
PE3D_EXPORT void pe3d_dielectric_pulse() {
  if (!g_app.diel_sim) g_app.rebuildDielectric42();
  if (!g_app.diel_sim) return;
  g_app.diel_sim->triggerDischargePulse();
  if (g_app.diel_pe.scene) ms::syncDielectricBreakdown3DPEScene(g_app.diel_pe, *g_app.diel_sim);
}
PE3D_EXPORT void pe3d_dielectric_set_view(int view_idx) {
  g_app.diel_view = std::clamp(view_idx, 0, 3);
  if (g_app.diel_pe.scene) ms::setDielectricBreakdownCameraView(g_app.diel_pe, g_app.diel_view);
  if (g_app.diel_view == 1) { g_app.orbit.target_yaw = 0.58; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.diel_view == 2) { g_app.orbit.target_yaw = 0.04; g_app.orbit.target_pitch = 1.18; }
  else if (g_app.diel_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.04; }
  else { g_app.orbit.target_yaw = 0.66; g_app.orbit.target_pitch = 0.24; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_dielectric_status_json() {
  if (!g_app.diel_sim) g_app.rebuildDielectric42();
  g_app.last_diel_json = g_app.diel_sim ? g_app.diel_sim->statusJson() : "{}";
  return g_app.last_diel_json.c_str();
}
PE3D_EXPORT const char* pe3d_dielectric_plot_json() {
  if (!g_app.diel_sim) g_app.rebuildDielectric42();
  g_app.last_diel_plot_json = g_app.diel_sim ? g_app.diel_sim->fractalPlotJson() : "{}";
  return g_app.last_diel_plot_json.c_str();
}

// Scene 125 (Tab #81): 3D Soap-Film Thin-Film Spectral Interference & Bursting Exports
PE3D_EXPORT void pe3d_set_soap_params(
    const char* scen, double h_nm, double sigma_mn, double n_film,
    double drain, double r_ratio, double slowmo, int force_reset) {
  const std::string ns = (scen && *scen) ? std::string(scen) : std::string("giant_soap_bubble");
  const bool need_rebuild = (force_reset != 0) || !g_app.soap_sim || (ns != g_app.soap_scen) ||
                            (std::abs(r_ratio - g_app.soap_rr) > 0.02);
  g_app.soap_scen = ns;
  g_app.soap_h_nm = std::clamp(h_nm, 100.0, 1150.0);
  g_app.soap_sigma = std::clamp(sigma_mn, 15.0, 75.0);
  g_app.soap_n = std::clamp(n_film, 1.25, 1.55);
  g_app.soap_drain = std::clamp(drain, 0.05, 3.5);
  g_app.soap_rr = std::clamp(r_ratio, 0.45, 0.98);
  g_app.soap_slowmo = std::clamp(slowmo, 0.003, 0.06);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSoapFilm43();
  } else {
    ms::SoapFilmConfig c{};
    c.scenario = ms::parseSoapFilmScenario(g_app.soap_scen);
    c.film_thickness_nm = g_app.soap_h_nm;
    c.surface_tension_mn = g_app.soap_sigma;
    c.refractive_index = g_app.soap_n;
    c.drainage_rate = g_app.soap_drain;
    c.radius_ratio = g_app.soap_rr;
    c.slowmo_scale = g_app.soap_slowmo;
    g_app.soap_sim->updateLiveControls(c);
    if (g_app.soap_pe.scene) ms::syncSoapFilmOptics3DPEScene(g_app.soap_pe, *g_app.soap_sim);
  }
}
PE3D_EXPORT void pe3d_soap_puncture() {
  if (!g_app.soap_sim) g_app.rebuildSoapFilm43();
  if (!g_app.soap_sim) return;
  g_app.soap_sim->triggerPunctureBurst();
  if (g_app.soap_pe.scene) ms::syncSoapFilmOptics3DPEScene(g_app.soap_pe, *g_app.soap_sim);
}
PE3D_EXPORT void pe3d_soap_set_view(int view_idx) {
  g_app.soap_view = std::clamp(view_idx, 0, 3);
  if (g_app.soap_pe.scene) ms::setSoapFilmCameraView(g_app.soap_pe, g_app.soap_view);
  if (g_app.soap_view == 1) { g_app.orbit.target_yaw = 0.18; g_app.orbit.target_pitch = 0.06; }
  else if (g_app.soap_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.02; }
  else if (g_app.soap_view == 3) { g_app.orbit.target_yaw = 0.48; g_app.orbit.target_pitch = 0.72; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.14; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_soap_status_json() {
  if (!g_app.soap_sim) g_app.rebuildSoapFilm43();
  g_app.last_soap_json = g_app.soap_sim ? g_app.soap_sim->statusJson() : "{}";
  return g_app.last_soap_json.c_str();
}
PE3D_EXPORT const char* pe3d_soap_spectrum_json() {
  if (!g_app.soap_sim) g_app.rebuildSoapFilm43();
  g_app.last_soap_spec_json = g_app.soap_sim ? g_app.soap_sim->spectrumPlotJson() : "{}";
  return g_app.last_soap_spec_json.c_str();
}

// Scene 126 (Tab #82): 3D Relativistic Kerr/Schwarzschild Black Hole Geodesic Raytracing Exports
PE3D_EXPORT void pe3d_set_bh_params(
    const char* scen, double spin_a, double incl_deg, double outer_rs,
    double doppler, int show_rays, int eht_mode, int force_reset) {
  const std::string ns = (scen && *scen) ? std::string(scen) : std::string("gargantua_kerr");
  const bool incl_changed = std::abs(incl_deg - g_app.bh_incl) > 1.0;
  const bool need_rebuild = (force_reset != 0) || !g_app.bh_sim || (ns != g_app.bh_scen);
  g_app.bh_scen = ns;
  g_app.bh_spin = std::clamp(spin_a, 0.0, 0.998);
  g_app.bh_incl = std::clamp(incl_deg, 4.0, 88.0);
  g_app.bh_outer = std::clamp(outer_rs, 4.5, 16.0);
  g_app.bh_dop = std::clamp(doppler, 0.0, 1.4);
  g_app.bh_rays = (show_rays != 0);
  g_app.bh_eht = (eht_mode != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildBlackHole44();
  } else {
    ms::BlackHoleGRConfig c{};
    c.scenario = ms::parseBlackHoleScenario(g_app.bh_scen);
    c.spin_a = g_app.bh_spin;
    c.inclination_deg = g_app.bh_incl;
    c.disk_outer_rs = g_app.bh_outer;
    c.doppler_strength = g_app.bh_dop;
    c.show_geodesics = g_app.bh_rays;
    c.eht_230ghz_filter = g_app.bh_eht;
    g_app.bh_sim->updateLiveControls(c);
    if (g_app.bh_pe.scene) ms::syncBlackHoleGR3DPEScene(g_app.bh_pe, *g_app.bh_sim);
    if (incl_changed) {
      g_app.orbit.target_pitch = std::clamp((90.0 - g_app.bh_incl) * (3.14159265358979323846 / 180.0), 0.05, 1.45);
    }
  }
}
PE3D_EXPORT void pe3d_bh_set_view(int view_idx) {
  g_app.bh_view = std::clamp(view_idx, 0, 3);
  if (g_app.bh_pe.scene) ms::setBlackHoleGRCameraView(g_app.bh_pe, g_app.bh_view);
  if (g_app.bh_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.24; }
  else if (g_app.bh_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.06; }
  else if (g_app.bh_view == 3) { g_app.orbit.target_yaw = 0.18; g_app.orbit.target_pitch = 0.16; }
  else { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_bh_status_json() {
  if (!g_app.bh_sim) g_app.rebuildBlackHole44();
  g_app.last_bh_json = g_app.bh_sim ? g_app.bh_sim->statusJson() : "{}";
  return g_app.last_bh_json.c_str();
}
PE3D_EXPORT const char* pe3d_bh_plot_json() {
  if (!g_app.bh_sim) g_app.rebuildBlackHole44();
  g_app.last_bh_plot_json = g_app.bh_sim ? g_app.bh_sim->deflectionPlotJson() : "{}";
  return g_app.last_bh_plot_json.c_str();
}

// Scene 127 (Tab #83): 3D Quantum Wavepacket TDSE, Double-Slit Decoherence, Tunneling & 3D Hydrogen Orbitals
PE3D_EXPORT void pe3d_set_quantum_params(
    const char* scen, double k0, double v0, double slit_sep, int decohere, int orbital_idx, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("double_slit");
  const bool need_rebuild = (force_reset != 0) || !g_app.qm_sim || (ns != g_app.qm_scen) ||
                            (std::abs(slit_sep - g_app.qm_slit) > 0.005) ||
                            ((decohere != 0) != g_app.qm_decohere);
  g_app.qm_scen = ns;
  g_app.qm_k0 = std::clamp(k0, 3.0, 11.0);
  g_app.qm_v0 = std::clamp(v0, 6.0, 60.0);
  g_app.qm_slit = std::clamp(slit_sep, 0.16, 0.52);
  g_app.qm_decohere = (decohere != 0);
  g_app.qm_orbital = std::clamp(orbital_idx, 0, 5);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildQuantum45();
  } else {
    ms::QuantumWavepacketConfig c{};
    c.scenario = ms::parseQuantumScenario(g_app.qm_scen);
    c.momentum_k0 = g_app.qm_k0;
    c.barrier_height = g_app.qm_v0;
    c.slit_separation = g_app.qm_slit;
    c.which_way_detector = g_app.qm_decohere;
    c.orbital_preset = g_app.qm_orbital;
    g_app.qm_sim->updateLiveControls(c);
    if (g_app.qm_pe.scene) ms::syncQuantumWavepacket3DPEScene(g_app.qm_pe, *g_app.qm_sim);
  }
}
PE3D_EXPORT void pe3d_quantum_relaunch() {
  if (!g_app.qm_sim) { g_app.rebuildQuantum45(); return; }
  g_app.qm_sim->relaunchWavepacket();
  if (g_app.qm_pe.scene) ms::syncQuantumWavepacket3DPEScene(g_app.qm_pe, *g_app.qm_sim);
}
PE3D_EXPORT void pe3d_quantum_set_view(int view_idx) {
  g_app.qm_view = std::clamp(view_idx, 0, 3);
  if (g_app.qm_pe.scene) ms::setQuantumWavepacketCameraView(g_app.qm_pe, g_app.qm_view);
  if (g_app.qm_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.42; }
  else if (g_app.qm_view == 2) { g_app.orbit.target_yaw = -0.22; g_app.orbit.target_pitch = 0.42; }
  else if (g_app.qm_view == 3) { g_app.orbit.target_yaw = 0.68; g_app.orbit.target_pitch = 0.20; }
  else { g_app.orbit.target_yaw = 0.22; g_app.orbit.target_pitch = 0.56; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_quantum_status_json() {
  if (!g_app.qm_sim) g_app.rebuildQuantum45();
  g_app.last_qm_json = g_app.qm_sim ? g_app.qm_sim->statusJson() : "{}";
  return g_app.last_qm_json.c_str();
}
PE3D_EXPORT const char* pe3d_quantum_detector_json() {
  if (!g_app.qm_sim) g_app.rebuildQuantum45();
  g_app.last_qm_plot_json = g_app.qm_sim ? g_app.qm_sim->detectorPlotJson() : "{}";
  return g_app.last_qm_plot_json.c_str();
}

// Scene 128 (Tab #84): 3D Keller-Miksis Sonoluminescence ("Star in a Jar") & Plesset-Chapman Propeller Micro-Jet Lab
PE3D_EXPORT void pe3d_set_sono_params(
    const char* scen, const char* gas, double drive_atm, double freq_khz, double r0_um, double gamma_s, double temp_c, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("star_in_a_jar");
  const std::string ng = (gas != nullptr && gas[0] != '\0') ? std::string(gas) : std::string("argon");
  const bool need_rebuild = (force_reset != 0) || !g_app.sono_sim || (ns != g_app.sono_scen);
  g_app.sono_scen = ns;
  g_app.sono_gas = ng;
  g_app.sono_atm = std::clamp(drive_atm, 0.75, 1.65);
  g_app.sono_khz = std::clamp(freq_khz, 15.0, 55.0);
  g_app.sono_r0 = std::clamp(r0_um, 1.8, 14.0);
  g_app.sono_gamma = std::clamp(gamma_s, 0.60, 2.50);
  g_app.sono_tempc = std::clamp(temp_c, 4.0, 65.0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSono46();
  } else {
    ms::SonoluminescenceConfig c{};
    c.scenario = ms::parseCavitationScenario(g_app.sono_scen);
    c.gas = ms::parseCavitationGas(g_app.sono_gas);
    c.drive_atm = g_app.sono_atm;
    c.freq_khz = g_app.sono_khz;
    c.r0_um = g_app.sono_r0;
    c.standoff_gamma = g_app.sono_gamma;
    c.water_temp_c = g_app.sono_tempc;
    g_app.sono_sim->updateLiveControls(c);
    if (g_app.sono_pe.scene) ms::syncSonoluminescence3DPEScene(g_app.sono_pe, *g_app.sono_sim);
  }
}
PE3D_EXPORT void pe3d_sono_trigger_flash() {
  if (!g_app.sono_sim) { g_app.rebuildSono46(); return; }
  g_app.sono_sim->triggerCollapsePulse();
  if (g_app.sono_pe.scene) ms::syncSonoluminescence3DPEScene(g_app.sono_pe, *g_app.sono_sim);
}
PE3D_EXPORT void pe3d_sono_set_view(int view_idx) {
  g_app.sono_view = std::clamp(view_idx, 0, 3);
  if (g_app.sono_pe.scene) ms::setSonoluminescenceCameraView(g_app.sono_pe, g_app.sono_view);
  if (g_app.sono_view == 1) { g_app.orbit.target_yaw = 0.28; g_app.orbit.target_pitch = 0.08; }
  else if (g_app.sono_view == 2) { g_app.orbit.target_yaw = 0.54; g_app.orbit.target_pitch = 0.22; }
  else if (g_app.sono_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else { g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_sono_status_json() {
  if (!g_app.sono_sim) g_app.rebuildSono46();
  g_app.last_sono_json = g_app.sono_sim ? g_app.sono_sim->statusJson() : "{}";
  return g_app.last_sono_json.c_str();
}
PE3D_EXPORT const char* pe3d_sono_waveform_json() {
  if (!g_app.sono_sim) g_app.rebuildSono46();
  g_app.last_sono_plot_json = g_app.sono_sim ? g_app.sono_sim->waveformPlotJson() : "{}";
  return g_app.last_sono_plot_json.c_str();
}

// Scene 129 (Tab #85): 3D Type-II YBCO Superconductor Meissner Quantum Levitation, Mobius Flux Pinning & Quench Lab
PE3D_EXPORT void pe3d_set_sc_params(
    const char* scen, const char* mat, double temp_k, double field_t, double gap_mm, double speed, double warm_kps, int show_flux, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("mobius_track");
  const std::string nm = (mat != nullptr && mat[0] != '\0') ? std::string(mat) : std::string("ybco");
  const bool need_rebuild = (force_reset != 0) || !g_app.sc_sim || (ns != g_app.sc_scen);
  g_app.sc_scen = ns;
  g_app.sc_mat = nm;
  g_app.sc_tempk = std::clamp(temp_k, 10.0, 140.0);
  g_app.sc_field = std::clamp(field_t, 0.10, 1.25);
  g_app.sc_gap = std::clamp(gap_mm, 6.0, 42.0);
  g_app.sc_speed = std::clamp(speed, 0.0, 3.0);
  g_app.sc_warm = std::clamp(warm_kps, 0.0, 6.0);
  g_app.sc_flux = (show_flux != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildSupercond47();
  } else {
    ms::SuperconductorConfig c{};
    c.scenario = ms::parseSuperconductorScenario(g_app.sc_scen);
    c.material = ms::parseSuperconductorMaterial(g_app.sc_mat);
    c.temperature_k = g_app.sc_tempk;
    c.field_tesla = g_app.sc_field;
    c.cooling_gap_mm = g_app.sc_gap;
    c.track_speed = g_app.sc_speed;
    c.warming_k_per_s = g_app.sc_warm;
    c.show_flux_tubes = g_app.sc_flux;
    g_app.sc_sim->updateLiveControls(c);
    if (g_app.sc_pe.scene) ms::syncSuperconductor3DPEScene(g_app.sc_pe, *g_app.sc_sim);
  }
}
PE3D_EXPORT void pe3d_sc_dip_ln2() {
  if (!g_app.sc_sim) { g_app.rebuildSupercond47(); return; }
  g_app.sc_sim->dipInLiquidNitrogen();
  g_app.sc_tempk = g_app.sc_sim->summary().temperature_k;
  if (g_app.sc_pe.scene) ms::syncSuperconductor3DPEScene(g_app.sc_pe, *g_app.sc_sim);
}
PE3D_EXPORT void pe3d_sc_trigger_quench() {
  if (!g_app.sc_sim) { g_app.rebuildSupercond47(); return; }
  g_app.sc_sim->triggerThermalQuench();
  if (g_app.sc_pe.scene) ms::syncSuperconductor3DPEScene(g_app.sc_pe, *g_app.sc_sim);
}
PE3D_EXPORT void pe3d_sc_set_view(int view_idx) {
  g_app.sc_view = std::clamp(view_idx, 0, 3);
  if (g_app.sc_pe.scene) ms::setSuperconductorCameraView(g_app.sc_pe, g_app.sc_view);
  if (g_app.sc_view == 1) { g_app.orbit.target_yaw = 0.62; g_app.orbit.target_pitch = 0.24; }
  else if (g_app.sc_view == 2) { g_app.orbit.target_yaw = 0.36; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.sc_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.36; }
  else { g_app.orbit.target_yaw = 0.42; g_app.orbit.target_pitch = 0.36; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_sc_status_json() {
  if (!g_app.sc_sim) g_app.rebuildSupercond47();
  g_app.last_sc_json = g_app.sc_sim ? g_app.sc_sim->statusJson() : "{}";
  return g_app.last_sc_json.c_str();
}
PE3D_EXPORT const char* pe3d_sc_hysteresis_json() {
  if (!g_app.sc_sim) g_app.rebuildSupercond47();
  g_app.last_sc_plot_json = g_app.sc_sim ? g_app.sc_sim->hysteresisPlotJson() : "{}";
  return g_app.last_sc_plot_json.c_str();
}

// Scene 130 (Tab #86): 3D Atmospheric Spectral Optics (Double Rainbow, 22 deg Ice Halo) & Volumetric 3D Aurora Lab
PE3D_EXPORT void pe3d_set_atmo_params(
    const char* scen, double kp, double drop_mm, double sun_deg, double rain_d, double ripple, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("aurora_fjord_storm");
  const bool need_rebuild = (force_reset != 0) || !g_app.atmo_sim || (ns != g_app.atmo_scen);
  g_app.atmo_scen = ns;
  g_app.atmo_kp = std::clamp(kp, 1.0, 9.0);
  g_app.atmo_drop = std::clamp(drop_mm, 0.22, 2.20);
  g_app.atmo_sun = std::clamp(sun_deg, 2.0, 38.0);
  g_app.atmo_rain = std::clamp(rain_d, 0.15, 1.45);
  g_app.atmo_rip = std::clamp(ripple, 0.04, 1.00);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildAtmo48();
  } else {
    ms::AtmoOpticsConfig c{};
    c.scenario = ms::parseAtmoOpticsScenario(g_app.atmo_scen);
    c.kp_index = g_app.atmo_kp;
    c.drop_diam_mm = g_app.atmo_drop;
    c.sun_elev_deg = g_app.atmo_sun;
    c.rain_density = g_app.atmo_rain;
    c.lake_ripple = g_app.atmo_rip;
    g_app.atmo_sim->updateLiveControls(c);
    if (g_app.atmo_pe.scene) ms::syncAtmoOptics3DPEScene(g_app.atmo_pe, *g_app.atmo_sim);
  }
}
PE3D_EXPORT void pe3d_atmo_substorm_surge() {
  if (!g_app.atmo_sim) { g_app.rebuildAtmo48(); return; }
  g_app.atmo_sim->triggerSubstormSurge();
  if (g_app.atmo_pe.scene) ms::syncAtmoOptics3DPEScene(g_app.atmo_pe, *g_app.atmo_sim);
}
PE3D_EXPORT void pe3d_atmo_set_view(int view_idx) {
  g_app.atmo_view = std::clamp(view_idx, 0, 3);
  if (g_app.atmo_pe.scene) ms::setAtmoOpticsCameraView(g_app.atmo_pe, g_app.atmo_view);
  if (g_app.atmo_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = -0.82; }
  else if (g_app.atmo_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = -0.25; }
  else if (g_app.atmo_view == 3) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = -0.09; }
  else { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = -0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_atmo_status_json() {
  if (!g_app.atmo_sim) g_app.rebuildAtmo48();
  g_app.last_atmo_json = g_app.atmo_sim ? g_app.atmo_sim->statusJson() : "{}";
  return g_app.last_atmo_json.c_str();
}
PE3D_EXPORT const char* pe3d_atmo_plot_json() {
  if (!g_app.atmo_sim) g_app.rebuildAtmo48();
  g_app.last_atmo_plot_json = g_app.atmo_sim ? g_app.atmo_sim->opticsPlotJson() : "{}";
  return g_app.last_atmo_plot_json.c_str();
}

// Scene 131 (Tab #87): 3D ITER/SPARC Tokamak Magnetic Confinement Fusion Plasma Reactor
PE3D_EXPORT void pe3d_set_tokamak_params(
    const char* scen, double bt, double ip, double ti_kev, double ne20, double paux, int cutaway, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("iter_q10_burning");
  const bool need_rebuild = (force_reset != 0) || !g_app.tok_sim || (ns != g_app.tok_scen) || ((cutaway != 0) != g_app.tok_cut);
  g_app.tok_scen = ns;
  g_app.tok_bt = std::clamp(bt, 2.0, 16.0);
  g_app.tok_ip = std::clamp(ip, 2.0, 26.0);
  g_app.tok_ti = std::clamp(ti_kev, 1.5, 40.0);
  g_app.tok_ne = std::clamp(ne20, 0.2, 4.5);
  g_app.tok_aux = std::clamp(paux, 5.0, 150.0);
  g_app.tok_cut = (cutaway != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildTokamak49();
  } else {
    ms::TokamakFusionConfig c{};
    c.scenario = ms::parseTokamakScenario(g_app.tok_scen);
    c.toroidal_field_t = g_app.tok_bt;
    c.plasma_current_ma = g_app.tok_ip;
    c.core_temp_kev = g_app.tok_ti;
    c.density_1e20 = g_app.tok_ne;
    c.aux_heating_mw = g_app.tok_aux;
    c.cutaway_vessel = g_app.tok_cut;
    g_app.tok_sim->updateLiveControls(c);
    if (g_app.tok_pe.scene) ms::syncTokamakFusion3DPEScene(g_app.tok_pe, *g_app.tok_sim);
  }
}
PE3D_EXPORT void pe3d_tokamak_trigger_elm() {
  if (!g_app.tok_sim) { g_app.rebuildTokamak49(); return; }
  g_app.tok_sim->triggerElmBurst();
  if (g_app.tok_pe.scene) ms::syncTokamakFusion3DPEScene(g_app.tok_pe, *g_app.tok_sim);
}
PE3D_EXPORT void pe3d_tokamak_set_view(int view_idx) {
  g_app.tok_view = std::clamp(view_idx, 0, 3);
  if (g_app.tok_pe.scene) ms::setTokamakFusionCameraView(g_app.tok_pe, g_app.tok_view);
  if (g_app.tok_view == 1) { g_app.orbit.target_yaw = 0.68; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.tok_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else if (g_app.tok_view == 3) { g_app.orbit.target_yaw = 0.65; g_app.orbit.target_pitch = 0.06; }
  else { g_app.orbit.target_yaw = 0.64; g_app.orbit.target_pitch = 0.42; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_tokamak_status_json() {
  if (!g_app.tok_sim) g_app.rebuildTokamak49();
  g_app.last_tok_json = g_app.tok_sim ? g_app.tok_sim->statusJson() : "{}";
  return g_app.last_tok_json.c_str();
}
PE3D_EXPORT const char* pe3d_tokamak_plot_json() {
  if (!g_app.tok_sim) g_app.rebuildTokamak49();
  g_app.last_tok_plot_json = g_app.tok_sim ? g_app.tok_sim->lawsonPlotJson() : "{}";
  return g_app.last_tok_plot_json.c_str();
}

// Scene 132 (Tab #88): 3D Crystal Optical Birefringence, Photoelastic Polariscope & Diamond Spectral Fire
PE3D_EXPORT void pe3d_set_crystal_params(
    const char* scen, double load_kn, double ana_deg, double thick_mm, double pav_deg, double axis_deg, int show_rays, int force_reset) {
  const std::string ns = (scen != nullptr && scen[0] != '\0') ? std::string(scen) : std::string("photoelastic_brazil_disk");
  const bool need_rebuild = (force_reset != 0) || !g_app.cry_sim || (ns != g_app.cry_scen) ||
                            (std::abs(pav_deg - g_app.cry_pav) > 0.25 && ns == "diamond_spectral_fire");
  g_app.cry_scen = ns;
  g_app.cry_load = std::clamp(load_kn, 0.1, 10.0);
  g_app.cry_ana = std::clamp(ana_deg, 0.0, 180.0);
  g_app.cry_thick = std::clamp(thick_mm, 4.0, 45.0);
  g_app.cry_pav = std::clamp(pav_deg, 28.0, 48.0);
  g_app.cry_axis = std::clamp(axis_deg, 0.0, 90.0);
  g_app.cry_rays = (show_rays != 0);
  if (!g_app.ready) return;
  if (need_rebuild) {
    g_app.rebuildCrystal50();
  } else {
    ms::CrystalBirefringenceConfig c{};
    c.scenario = ms::parseCrystalScenario(g_app.cry_scen);
    c.load_kn = g_app.cry_load;
    c.analyzer_deg = g_app.cry_ana;
    c.crystal_thick_mm = g_app.cry_thick;
    c.pavilion_deg = g_app.cry_pav;
    c.optic_axis_deg = g_app.cry_axis;
    c.show_split_rays = g_app.cry_rays;
    g_app.cry_sim->updateLiveControls(c);
    if (g_app.cry_pe.scene) ms::syncCrystalBirefringence3DPEScene(g_app.cry_pe, *g_app.cry_sim);
  }
}
PE3D_EXPORT void pe3d_crystal_set_view(int view_idx) {
  g_app.cry_view = std::clamp(view_idx, 0, 3);
  if (g_app.cry_pe.scene) ms::setCrystalBirefringenceCameraView(g_app.cry_pe, g_app.cry_view);
  if (g_app.cry_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.cry_view == 2) { g_app.orbit.target_yaw = 0.14; g_app.orbit.target_pitch = 1.06; }
  else if (g_app.cry_view == 3) { g_app.orbit.target_yaw = 0.58; g_app.orbit.target_pitch = 0.34; }
  else { g_app.orbit.target_yaw = 0.30; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_crystal_status_json() {
  if (!g_app.cry_sim) g_app.rebuildCrystal50();
  g_app.last_cry_json = g_app.cry_sim ? g_app.cry_sim->statusJson() : "{}";
  return g_app.last_cry_json.c_str();
}
PE3D_EXPORT const char* pe3d_crystal_plot_json() {
  if (!g_app.cry_sim) g_app.rebuildCrystal50();
  g_app.last_cry_plot_json = g_app.cry_sim ? g_app.cry_sim->spectrumPlotJson() : "{}";
  return g_app.last_cry_plot_json.c_str();
}

// Scene 133 (Tab #89): 3D Navier-Stokes LIF Fluid Instabilities & Vortex Dynamics exports!
PE3D_EXPORT void pe3d_set_fluid_lif_params(
    const char* scenario, double flow_speed, double atwood, double vort_conf, double visc, int viz_mode, double relief, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.lif_scen;
  const bool scen_changed = (next_scen != g_app.lif_scen);
  g_app.lif_scen = next_scen;
  g_app.lif_speed = std::clamp(flow_speed, 0.4, 2.8);
  g_app.lif_atwood = std::clamp(atwood, 0.10, 0.85);
  g_app.lif_vort = std::clamp(vort_conf, 0.0, 6.0);
  g_app.lif_visc = std::clamp(visc, 2.0e-5, 0.008);
  g_app.lif_viz = std::clamp(viz_mode, 0, 3);
  g_app.lif_relief = std::clamp(relief, 0.0, 0.35);
  if (!g_app.lif_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildFluidLif51();
  } else {
    ms::FluidInstabilitiesConfig c = g_app.lif_sim->config();
    c.flow_speed = g_app.lif_speed;
    c.atwood_number = g_app.lif_atwood;
    c.vorticity_conf = g_app.lif_vort;
    c.viscosity_nu = g_app.lif_visc;
    c.viz_mode = g_app.lif_viz;
    c.relief_height = g_app.lif_relief;
    g_app.lif_sim->updateLiveControls(c);
    if (g_app.lif_pe.scene) ms::syncFluidInstabilitiesLif3DPEScene(g_app.lif_pe, *g_app.lif_sim);
  }
}
PE3D_EXPORT void pe3d_fluid_lif_set_view(int view_idx) {
  g_app.lif_view = std::clamp(view_idx, 0, 2);
  if (g_app.lif_pe.scene) ms::setFluidInstabilitiesLifCameraView(g_app.lif_pe, g_app.lif_view);
  if (g_app.lif_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.0; }
  else if (g_app.lif_view == 2) { g_app.orbit.target_yaw = 0.64; g_app.orbit.target_pitch = 0.16; }
  else { g_app.orbit.target_yaw = 0.21; g_app.orbit.target_pitch = 0.08; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_fluid_lif_pulse() {
  if (!g_app.lif_sim) g_app.rebuildFluidLif51();
  if (g_app.lif_sim) {
    g_app.lif_sim->injectPerturbationPulse();
    if (g_app.lif_pe.scene) ms::syncFluidInstabilitiesLif3DPEScene(g_app.lif_pe, *g_app.lif_sim);
  }
}
PE3D_EXPORT const char* pe3d_fluid_lif_status_json() {
  if (!g_app.lif_sim) g_app.rebuildFluidLif51();
  g_app.last_lif_json = g_app.lif_sim ? g_app.lif_sim->statusJson() : "{}";
  return g_app.last_lif_json.c_str();
}
PE3D_EXPORT const char* pe3d_fluid_lif_plot_json() {
  if (!g_app.lif_sim) g_app.rebuildFluidLif51();
  g_app.last_lif_plot_json = g_app.lif_sim ? g_app.lif_sim->waveformPlotJson() : "{}";
  return g_app.last_lif_plot_json.c_str();
}

// Scene 134 (Tab #90): 3D LIGO Binary Black Hole Inspiral & Gravitational Wave Chirp exports!
PE3D_EXPORT void pe3d_set_gw_params(
    const char* scenario, double m1, double m2, double dist_mpc, double inc_deg, double wave_amp, int show_ligo, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.gw_scen;
  const bool scen_changed = (next_scen != g_app.gw_scen);
  g_app.gw_scen = next_scen;
  g_app.gw_m1 = std::clamp(m1, 1.1, 90.0);
  g_app.gw_m2 = std::clamp(m2, 1.1, 80.0);
  g_app.gw_dist = std::clamp(dist_mpc, 20.0, 1500.0);
  g_app.gw_inc = std::clamp(inc_deg, 0.0, 90.0);
  g_app.gw_amp = std::clamp(wave_amp, 0.2, 2.2);
  g_app.gw_ligo = (show_ligo != 0);
  if (!g_app.gw_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildGravWaves52();
  } else {
    ms::GravitationalWavesConfig c = g_app.gw_sim->config();
    c.mass1_msun = g_app.gw_m1;
    c.mass2_msun = g_app.gw_m2;
    c.distance_mpc = g_app.gw_dist;
    c.inclination_deg = g_app.gw_inc;
    c.wave_amp_vis = g_app.gw_amp;
    c.show_ligo_ring = g_app.gw_ligo;
    g_app.gw_sim->updateLiveControls(c);
    if (g_app.gw_pe.scene) ms::syncGravitationalWaves3DPEScene(g_app.gw_pe, *g_app.gw_sim);
  }
}
PE3D_EXPORT void pe3d_gw_set_view(int view_idx) {
  g_app.gw_view = std::clamp(view_idx, 0, 2);
  if (g_app.gw_pe.scene) ms::setGravitationalWavesCameraView(g_app.gw_pe, g_app.gw_view);
  if (g_app.gw_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.38; }
  else if (g_app.gw_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.22; }
  else { g_app.orbit.target_yaw = 0.62; g_app.orbit.target_pitch = 0.56; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_gw_trigger_merger() {
  if (!g_app.gw_sim) g_app.rebuildGravWaves52();
  if (g_app.gw_sim) {
    g_app.gw_sim->triggerMergerNow();
    if (g_app.gw_pe.scene) ms::syncGravitationalWaves3DPEScene(g_app.gw_pe, *g_app.gw_sim);
  }
}
PE3D_EXPORT const char* pe3d_gw_status_json() {
  if (!g_app.gw_sim) g_app.rebuildGravWaves52();
  g_app.last_gw_json = g_app.gw_sim ? g_app.gw_sim->statusJson() : "{}";
  return g_app.last_gw_json.c_str();
}
PE3D_EXPORT const char* pe3d_gw_plot_json() {
  if (!g_app.gw_sim) g_app.rebuildGravWaves52();
  g_app.last_gw_plot_json = g_app.gw_sim ? g_app.gw_sim->chirpPlotJson() : "{}";
  return g_app.last_gw_plot_json.c_str();
}

// Scene 135 (Tab #91): 3D Ultrasonic Phased-Array Acoustic Levitation & Gor'kov Holography exports!
PE3D_EXPORT void pe3d_set_acoustic_params(
    const char* scenario, double freq_hz, double pressure_pa, double bead_mm, double bead_density,
    double hologram_phase, double relief, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.ac_scen;
  const bool scen_changed = (next_scen != g_app.ac_scen);
  g_app.ac_scen = next_scen;
  g_app.ac_freq = std::clamp(freq_hz, 20000.0, 60000.0);
  g_app.ac_press = std::clamp(pressure_pa, 150.0, 4200.0);
  g_app.ac_bead_r = std::clamp(bead_mm, 0.25, 2.20);
  g_app.ac_bead_rho = std::clamp(bead_density, 400.0, 2200.0);
  g_app.ac_holo = hologram_phase;
  g_app.ac_relief = std::clamp(relief, 0.0, 0.12);
  if (!g_app.ac_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildAcoustic53();
  } else {
    ms::AcousticLevitationConfig c = g_app.ac_sim->config();
    c.freq_hz = g_app.ac_freq;
    c.pressure_pa = g_app.ac_press;
    c.bead_radius_mm = g_app.ac_bead_r;
    c.bead_density = g_app.ac_bead_rho;
    c.hologram_phase = g_app.ac_holo;
    c.relief_height = g_app.ac_relief;
    g_app.ac_sim->updateLiveControls(c);
    if (g_app.ac_pe.scene) ms::syncAcousticLevitation3DPEScene(g_app.ac_pe, *g_app.ac_sim);
  }
}
PE3D_EXPORT void pe3d_acoustic_set_view(int view_idx) {
  g_app.ac_view = std::clamp(view_idx, 0, 2);
  if (g_app.ac_pe.scene) ms::setAcousticLevitationCameraView(g_app.ac_pe, g_app.ac_view);
  if (g_app.ac_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.10; }
  else if (g_app.ac_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.28; }
  else { g_app.orbit.target_yaw = 0.58; g_app.orbit.target_pitch = 0.46; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_acoustic_status_json() {
  if (!g_app.ac_sim) g_app.rebuildAcoustic53();
  g_app.last_ac_json = g_app.ac_sim ? g_app.ac_sim->statusJson() : "{}";
  return g_app.last_ac_json.c_str();
}
PE3D_EXPORT const char* pe3d_acoustic_plot_json() {
  if (!g_app.ac_sim) g_app.rebuildAcoustic53();
  g_app.last_ac_plot_json = g_app.ac_sim ? g_app.ac_sim->profilePlotJson() : "{}";
  return g_app.last_ac_plot_json.c_str();
}

// Scene 136 (Tab #92): 3D Belousov-Zhabotinsky Chemical Spirals & Gray-Scott Turing Morphogenesis exports!
PE3D_EXPORT void pe3d_set_rd_params(
    const char* scenario, double feed_f, double kill_k, double bz_eps, double diff_scale, double relief, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.rd_scen;
  const bool scen_changed = (next_scen != g_app.rd_scen);
  g_app.rd_scen = next_scen;
  g_app.rd_f = std::clamp(feed_f, 0.008, 0.085);
  g_app.rd_k = std::clamp(kill_k, 0.040, 0.085);
  g_app.rd_eps = std::clamp(bz_eps, 0.012, 0.055);
  g_app.rd_diff = std::clamp(diff_scale, 0.5, 1.6);
  g_app.rd_relief = std::clamp(relief, 0.0, 0.35);
  if (!g_app.rd_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildReactionDiff54();
  } else {
    ms::ReactionDiffusionConfig c = g_app.rd_sim->config();
    c.feed_f = g_app.rd_f;
    c.kill_k = g_app.rd_k;
    c.bz_epsilon = g_app.rd_eps;
    c.diffusion_scale = g_app.rd_diff;
    c.relief_height = g_app.rd_relief;
    g_app.rd_sim->updateLiveControls(c);
    if (g_app.rd_pe.scene) ms::syncReactionDiffusion3DPEScene(g_app.rd_pe, *g_app.rd_sim);
  }
}
PE3D_EXPORT void pe3d_rd_set_view(int view_idx) {
  g_app.rd_view = std::clamp(view_idx, 0, 2);
  if (g_app.rd_pe.scene) ms::setReactionDiffusionCameraView(g_app.rd_pe, g_app.rd_view);
  if (g_app.rd_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.44; }
  else if (g_app.rd_view == 2) { g_app.orbit.target_yaw = 0.48; g_app.orbit.target_pitch = 0.40; }
  else { g_app.orbit.target_yaw = 0.54; g_app.orbit.target_pitch = 0.78; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_rd_seed_drop() {
  if (!g_app.rd_sim) g_app.rebuildReactionDiff54();
  if (g_app.rd_sim) {
    g_app.rd_sim->seedCatalystDrop();
    if (g_app.rd_pe.scene) ms::syncReactionDiffusion3DPEScene(g_app.rd_pe, *g_app.rd_sim);
  }
}
PE3D_EXPORT const char* pe3d_rd_status_json() {
  if (!g_app.rd_sim) g_app.rebuildReactionDiff54();
  g_app.last_rd_json = g_app.rd_sim ? g_app.rd_sim->statusJson() : "{}";
  return g_app.last_rd_json.c_str();
}
PE3D_EXPORT const char* pe3d_rd_plot_json() {
  if (!g_app.rd_sim) g_app.rebuildReactionDiff54();
  g_app.last_rd_plot_json = g_app.rd_sim ? g_app.rd_sim->phasePlotJson() : "{}";
  return g_app.last_rd_plot_json.c_str();
}

// Scene 137 (Tab #93): 3D CERN LHC CMS Detector, 3.8 T Solenoid & Higgs Boson (H -> 4l) exports!
PE3D_EXPORT void pe3d_set_lhc_params(
    const char* scenario, double bz_t, double sqrts_tev, double pt_cut, int cutaway, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.lhc_scen;
  g_app.lhc_scen = next_scen;
  g_app.lhc_bz = std::clamp(bz_t, 0.5, 6.0);
  g_app.lhc_sqrts = std::clamp(sqrts_tev, 5.0, 14.0);
  g_app.lhc_ptcut = std::clamp(pt_cut, 0.5, 15.0);
  g_app.lhc_cut = (cutaway != 0);
  (void)rebuild;
  g_app.rebuildLhcHiggs55();
}
PE3D_EXPORT void pe3d_lhc_set_view(int view_idx) {
  g_app.lhc_view = std::clamp(view_idx, 0, 2);
  if (g_app.lhc_pe.scene) ms::setLhcHiggsCalorimeterCameraView(g_app.lhc_pe, g_app.lhc_view);
  if (g_app.lhc_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.0; }
  else if (g_app.lhc_view == 2) { g_app.orbit.target_yaw = 1.54; g_app.orbit.target_pitch = 0.09; }
  else { g_app.orbit.target_yaw = 0.72; g_app.orbit.target_pitch = 0.36; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_lhc_next_collision() {
  g_app.lhc_seed += 137;
  g_app.rebuildLhcHiggs55();
}
PE3D_EXPORT const char* pe3d_lhc_status_json() {
  if (!g_app.lhc_sim) g_app.rebuildLhcHiggs55();
  g_app.last_lhc_json = g_app.lhc_sim ? g_app.lhc_sim->statusJson() : "{}";
  return g_app.last_lhc_json.c_str();
}
PE3D_EXPORT const char* pe3d_lhc_plot_json() {
  if (!g_app.lhc_sim) g_app.rebuildLhcHiggs55();
  g_app.last_lhc_plot_json = g_app.lhc_sim ? g_app.lhc_sim->massSpectrumPlotJson() : "{}";
  return g_app.last_lhc_plot_json.c_str();
}

// Scene 138 (Tab #94): 3D Miura-Ori Space Solar Array, Kresling Bistable & Auxetic Metamaterial exports!
PE3D_EXPORT void pe3d_set_origami_params(
    const char* scenario, double deploy_01, double alpha_deg, double stiffness, int sides, int auto_act, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.ori_scen;
  const bool scen_changed = (next_scen != g_app.ori_scen);
  g_app.ori_scen = next_scen;
  g_app.ori_deploy = std::clamp(deploy_01, 0.06, 0.98);
  g_app.ori_alpha = std::clamp(alpha_deg, 48.0, 74.0);
  g_app.ori_stiff = std::clamp(stiffness, 0.25, 3.0);
  g_app.ori_sides = std::clamp(sides, 6, 8);
  g_app.ori_auto = (auto_act != 0);
  if (!g_app.ori_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildOrigami56();
  } else {
    ms::OrigamiMetamaterialConfig c = g_app.ori_sim->config();
    c.deploy_01 = g_app.ori_deploy;
    c.sector_angle_deg = g_app.ori_alpha;
    c.crease_stiffness = g_app.ori_stiff;
    c.polygon_sides = g_app.ori_sides;
    c.auto_actuate = g_app.ori_auto;
    g_app.ori_sim->updateLiveControls(c);
    if (g_app.ori_pe.scene) ms::syncOrigamiAuxetic3DPEScene(g_app.ori_pe, *g_app.ori_sim);
  }
}
PE3D_EXPORT void pe3d_origami_set_view(int view_idx) {
  g_app.ori_view = std::clamp(view_idx, 0, 2);
  if (g_app.ori_pe.scene) ms::setOrigamiAuxeticCameraView(g_app.ori_pe, g_app.ori_view);
  if (g_app.ori_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.06; }
  else if (g_app.ori_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.42; }
  else { g_app.orbit.target_yaw = 0.66; g_app.orbit.target_pitch = 0.48; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_origami_snap() {
  if (!g_app.ori_sim) g_app.rebuildOrigami56();
  if (g_app.ori_sim) {
    g_app.ori_sim->triggerSnapPulse();
    g_app.ori_deploy = g_app.ori_sim->config().deploy_01;
    if (g_app.ori_pe.scene) ms::syncOrigamiAuxetic3DPEScene(g_app.ori_pe, *g_app.ori_sim);
  }
}
PE3D_EXPORT const char* pe3d_origami_status_json() {
  if (!g_app.ori_sim) g_app.rebuildOrigami56();
  g_app.last_ori_json = g_app.ori_sim ? g_app.ori_sim->statusJson() : "{}";
  return g_app.last_ori_json.c_str();
}
PE3D_EXPORT const char* pe3d_origami_plot_json() {
  if (!g_app.ori_sim) g_app.rebuildOrigami56();
  g_app.last_ori_plot_json = g_app.ori_sim ? g_app.ori_sim->mechanicsPlotJson() : "{}";
  return g_app.last_ori_plot_json.c_str();
}

// Scene 139 (Tab #95): 3D Earthquake Seismic Waves & Taipei-101 660-Ton TMD + Base-Isolation exports!
PE3D_EXPORT void pe3d_set_seismic_params(
    const char* scenario, double pga_g, double freq_hz, double mu_ratio, double tune_mul, int iso_on, int tmd_on, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.seis_scen;
  const bool scen_changed = (next_scen != g_app.seis_scen);
  g_app.seis_scen = next_scen;
  g_app.seis_pga = std::clamp(pga_g, 0.10, 1.20);
  g_app.seis_freq = std::clamp(freq_hz, 0.35, 1.80);
  g_app.seis_mu = std::clamp(mu_ratio, 0.02, 0.12);
  g_app.seis_tune = std::clamp(tune_mul, 0.50, 1.60);
  g_app.seis_iso = (iso_on != 0);
  g_app.seis_tmd = (tmd_on != 0);
  if (!g_app.seis_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildSeismic57();
  } else {
    ms::SeismicTmdConfig c = g_app.seis_sim->config();
    c.earthquake_pga_g = g_app.seis_pga;
    c.quake_freq_hz = g_app.seis_freq;
    c.tmd_mass_ratio = g_app.seis_mu;
    c.tmd_tuning_mul = g_app.seis_tune;
    c.base_isolation = g_app.seis_iso;
    c.tmd_enabled = g_app.seis_tmd;
    g_app.seis_sim->updateLiveControls(c);
    if (g_app.seis_pe.scene) ms::syncSeismicTmd3DPEScene(g_app.seis_pe, *g_app.seis_sim);
  }
}
PE3D_EXPORT void pe3d_seismic_set_view(int view_idx) {
  g_app.seis_view = std::clamp(view_idx, 0, 2);
  if (g_app.seis_pe.scene) ms::setSeismicTmdCameraView(g_app.seis_pe, g_app.seis_view);
  if (g_app.seis_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.seis_view == 2) { g_app.orbit.target_yaw = 0.35; g_app.orbit.target_pitch = 0.10; }
  else { g_app.orbit.target_yaw = 0.42; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_seismic_aftershock() {
  if (!g_app.seis_sim) g_app.rebuildSeismic57();
  if (g_app.seis_sim) g_app.seis_sim->triggerAftershock();
}
PE3D_EXPORT const char* pe3d_seismic_status_json() {
  if (!g_app.seis_sim) g_app.rebuildSeismic57();
  g_app.last_seis_json = g_app.seis_sim ? g_app.seis_sim->statusJson() : "{}";
  return g_app.last_seis_json.c_str();
}
PE3D_EXPORT const char* pe3d_seismic_plot_json() {
  if (!g_app.seis_sim) g_app.rebuildSeismic57();
  g_app.last_seis_plot_json = g_app.seis_sim ? g_app.seis_sim->frfPlotJson() : "{}";
  return g_app.last_seis_plot_json.c_str();
}

// Scene 140 (Tab #96): 3D Chaotic Double-Pendulum Ensemble & Lyapunov Butterfly exports!
PE3D_EXPORT void pe3d_set_dp_params(
    const char* scenario, double th1_deg, double th2_deg, double pert_exp, double mass_ratio, double grav_g, int trails, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.dp_scen;
  const bool scen_changed = (next_scen != g_app.dp_scen);
  g_app.dp_scen = next_scen;
  g_app.dp_th1 = std::clamp(th1_deg, 10.0, 175.0);
  g_app.dp_th2 = std::clamp(th2_deg, 10.0, 175.0);
  g_app.dp_exp = std::clamp(pert_exp, -6.0, -2.0);
  g_app.dp_mr = std::clamp(mass_ratio, 0.4, 4.5);
  g_app.dp_g = std::clamp(grav_g, 2.0, 18.0);
  g_app.dp_trails = (trails != 0);
  if (!g_app.dp_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildDoublePendulum58();
  } else {
    ms::DoublePendulumConfig c = g_app.dp_sim->config();
    c.init_theta1_deg = g_app.dp_th1;
    c.init_theta2_deg = g_app.dp_th2;
    c.perturb_exp = g_app.dp_exp;
    c.mass_ratio_m1_m2 = g_app.dp_mr;
    c.gravity_g = g_app.dp_g;
    c.show_trails = g_app.dp_trails;
    g_app.dp_sim->updateLiveControls(c);
    if (g_app.dp_pe.scene) ms::syncDoublePendulumChaos3DPEScene(g_app.dp_pe, *g_app.dp_sim);
  }
}
PE3D_EXPORT void pe3d_dp_set_view(int view_idx) {
  g_app.dp_view = std::clamp(view_idx, 0, 2);
  if (g_app.dp_pe.scene) ms::setDoublePendulumChaosCameraView(g_app.dp_pe, g_app.dp_view);
  if (g_app.dp_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.04; }
  else if (g_app.dp_view == 2) { g_app.orbit.target_yaw = 1.45; g_app.orbit.target_pitch = 0.08; }
  else { g_app.orbit.target_yaw = 0.68; g_app.orbit.target_pitch = 0.18; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_dp_relaunch() {
  if (!g_app.dp_sim) g_app.rebuildDoublePendulum58();
  if (g_app.dp_sim) {
    g_app.dp_sim->relaunchEnsemble();
    if (g_app.dp_pe.scene) ms::syncDoublePendulumChaos3DPEScene(g_app.dp_pe, *g_app.dp_sim);
  }
}
PE3D_EXPORT const char* pe3d_dp_status_json() {
  if (!g_app.dp_sim) g_app.rebuildDoublePendulum58();
  g_app.last_dp_json = g_app.dp_sim ? g_app.dp_sim->statusJson() : "{}";
  return g_app.last_dp_json.c_str();
}
PE3D_EXPORT const char* pe3d_dp_plot_json() {
  if (!g_app.dp_sim) g_app.rebuildDoublePendulum58();
  g_app.last_dp_plot_json = g_app.dp_sim ? g_app.dp_sim->lyapunovPlotJson() : "{}";
  return g_app.last_dp_plot_json.c_str();
}

// Scene 141 (Tab #97): 3D Transformation-Optics Invisibility Cloak, Veselago n=-1 Superlens & Photonic Crystal FDTD exports!
PE3D_EXPORT void pe3d_set_meta_fdtd_params(
    const char* scenario, double wl_cells, double r2_cells, double neg_n, double relief, int show_inten, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.meta_scen;
  const bool scen_changed = (next_scen != g_app.meta_scen);
  g_app.meta_scen = next_scen;
  g_app.meta_wl = std::clamp(wl_cells, 10.0, 26.0);
  g_app.meta_r2 = std::clamp(r2_cells, 18.0, 34.0);
  g_app.meta_n = std::clamp(neg_n, -1.6, 1.6);
  g_app.meta_rel = std::clamp(relief, 0.0, 0.45);
  g_app.meta_inten = (show_inten != 0);
  if (!g_app.meta_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildMetamaterialCloak59();
  } else {
    ms::MetamaterialFdtdConfig c = g_app.meta_sim->config();
    c.wavelength_cells = g_app.meta_wl;
    c.cloak_outer_r = g_app.meta_r2;
    c.neg_index_n = g_app.meta_n;
    c.relief_height = g_app.meta_rel;
    c.show_intensity = g_app.meta_inten;
    g_app.meta_sim->updateLiveControls(c);
    if (g_app.meta_pe.scene) ms::syncMetamaterialCloak3DPEScene(g_app.meta_pe, *g_app.meta_sim);
  }
}
PE3D_EXPORT void pe3d_meta_fdtd_set_view(int view_idx) {
  g_app.meta_view = std::clamp(view_idx, 0, 2);
  if (g_app.meta_pe.scene) ms::setMetamaterialCloakCameraView(g_app.meta_pe, g_app.meta_view);
  if (g_app.meta_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.48; }
  else if (g_app.meta_view == 2) { g_app.orbit.target_yaw = 0.60; g_app.orbit.target_pitch = 0.34; }
  else { g_app.orbit.target_yaw = 0.46; g_app.orbit.target_pitch = 0.68; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_meta_fdtd_status_json() {
  if (!g_app.meta_sim) g_app.rebuildMetamaterialCloak59();
  g_app.last_meta_json = g_app.meta_sim ? g_app.meta_sim->statusJson() : "{}";
  return g_app.last_meta_json.c_str();
}
PE3D_EXPORT const char* pe3d_meta_fdtd_plot_json() {
  if (!g_app.meta_sim) g_app.rebuildMetamaterialCloak59();
  g_app.last_meta_plot_json = g_app.meta_sim ? g_app.meta_sim->profilePlotJson() : "{}";
  return g_app.last_meta_plot_json.c_str();
}

// Scene 142 (Tab #98): 3D Hypersonic Space-Capsule Atmospheric Reentry & Radio Blackout exports!
PE3D_EXPORT void pe3d_set_reentry_params(
    const char* scenario, double v_kms, double alt_km, double aoa_deg, double nose_r, int mars_co2, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.reen_scen;
  g_app.reen_scen = next_scen;
  g_app.reen_v = std::clamp(v_kms, 2.5, 13.0);
  g_app.reen_alt = std::clamp(alt_km, 25.0, 100.0);
  g_app.reen_aoa = std::clamp(aoa_deg, 0.0, 45.0);
  g_app.reen_rn = std::clamp(nose_r, 1.8, 6.5);
  g_app.reen_mars = (mars_co2 != 0);
  (void)rebuild;
  g_app.rebuildReentry60();
}
PE3D_EXPORT void pe3d_reentry_set_view(int view_idx) {
  g_app.reen_view = std::clamp(view_idx, 0, 2);
  if (g_app.reen_pe.scene) ms::setAtmosphericReentryCameraView(g_app.reen_pe, g_app.reen_view);
  if (g_app.reen_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.03; }
  else if (g_app.reen_view == 2) { g_app.orbit.target_yaw = 0.82; g_app.orbit.target_pitch = 0.28; }
  else { g_app.orbit.target_yaw = -0.58; g_app.orbit.target_pitch = 0.28; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_reentry_status_json() {
  if (!g_app.reen_sim) g_app.rebuildReentry60();
  g_app.last_reen_json = g_app.reen_sim ? g_app.reen_sim->statusJson() : "{}";
  return g_app.last_reen_json.c_str();
}
PE3D_EXPORT const char* pe3d_reentry_plot_json() {
  if (!g_app.reen_sim) g_app.rebuildReentry60();
  g_app.last_reen_plot_json = g_app.reen_sim ? g_app.reen_sim->corridorPlotJson() : "{}";
  return g_app.last_reen_plot_json.c_str();
}

// Scene 143 (Tab #99): 3D Symplectic N-Body Colliding Spiral Galaxies & Dark-Matter exports!
PE3D_EXPORT void pe3d_set_galaxy_params(
    const char* scenario, double dm_halo, double mass_ratio, double impact_b, double friction, double incl_deg, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.gal_scen;
  const bool scen_changed = (next_scen != g_app.gal_scen);
  g_app.gal_scen = next_scen;
  g_app.gal_dm = std::clamp(dm_halo, 0.0, 2.2);
  g_app.gal_ratio = std::clamp(mass_ratio, 0.25, 1.25);
  g_app.gal_b = std::clamp(impact_b, 0.05, 2.8);
  g_app.gal_fric = std::clamp(friction, 0.0, 0.45);
  g_app.gal_inc = std::clamp(incl_deg, 0.0, 85.0);
  (void)rebuild;
  g_app.rebuildGalaxy61();
}
PE3D_EXPORT void pe3d_galaxy_set_view(int view_idx) {
  g_app.gal_view = std::clamp(view_idx, 0, 2);
  if (g_app.gal_pe.scene) ms::setGalaxyMergerCameraView(g_app.gal_pe, g_app.gal_view);
  if (g_app.gal_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.50; }
  else if (g_app.gal_view == 2) { g_app.orbit.target_yaw = 1.52; g_app.orbit.target_pitch = 0.10; }
  else { g_app.orbit.target_yaw = 0.66; g_app.orbit.target_pitch = 0.58; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_galaxy_status_json() {
  if (!g_app.gal_sim) g_app.rebuildGalaxy61();
  g_app.last_gal_json = g_app.gal_sim ? g_app.gal_sim->statusJson() : "{}";
  return g_app.last_gal_json.c_str();
}
PE3D_EXPORT const char* pe3d_galaxy_plot_json() {
  if (!g_app.gal_sim) g_app.rebuildGalaxy61();
  g_app.last_gal_plot_json = g_app.gal_sim ? g_app.gal_sim->rotationCurvePlotJson() : "{}";
  return g_app.last_gal_plot_json.c_str();
}

// Scene 144 (Tab #100 - 100th LAB!): 3D Multi-Qubit Bloch Sphere Quantum Computing exports!
PE3D_EXPORT void pe3d_qc_set_params(
    const char* scenario, double rabi_mhz, double detune_mhz, double t1_us, double t2_us, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.qc_scen;
  const bool scen_changed = (next_scen != g_app.qc_scen);
  g_app.qc_scen = next_scen;
  g_app.qc_rabi = std::clamp(rabi_mhz, 0.5, 60.0);
  g_app.qc_detune = std::clamp(detune_mhz, -40.0, 40.0);
  g_app.qc_t1 = std::clamp(t1_us, 5.0, 600.0);
  g_app.qc_t2 = std::clamp(t2_us, 3.0, 600.0);
  if (!g_app.qc_sim || rebuild != 0 || scen_changed) {
    g_app.rebuildQuantumComputer62();
  } else {
    ms::QuantumComputingConfig c = g_app.qc_sim->config();
    c.rabi_freq_mhz = g_app.qc_rabi;
    c.detuning_mhz = g_app.qc_detune;
    c.t1_us = g_app.qc_t1;
    c.t2_us = g_app.qc_t2;
    g_app.qc_sim->updateLiveControls(c);
    if (g_app.qc_pe.scene) ms::syncQuantumComputingBloch3DPEScene(g_app.qc_pe, *g_app.qc_sim);
  }
}
PE3D_EXPORT void pe3d_qc_set_view(int view_idx) {
  g_app.qc_view = std::clamp(view_idx, 0, 2);
  if (g_app.qc_pe.scene) ms::setQuantumComputingBlochCameraView(g_app.qc_pe, g_app.qc_view);
  if (g_app.qc_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.03; }
  else if (g_app.qc_view == 2) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 1.44; }
  else { g_app.orbit.target_yaw = 0.50; g_app.orbit.target_pitch = 0.36; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_qc_gate() {
  if (!g_app.qc_sim) g_app.rebuildQuantumComputer62();
  if (g_app.qc_sim) {
    g_app.qc_sim->triggerGateSequence();
    if (g_app.qc_pe.scene) ms::syncQuantumComputingBloch3DPEScene(g_app.qc_pe, *g_app.qc_sim);
  }
}
PE3D_EXPORT void pe3d_qc_pi_pulse() {
  if (!g_app.qc_sim) g_app.rebuildQuantumComputer62();
  if (g_app.qc_sim) {
    g_app.qc_sim->applyPiPulse();
    if (g_app.qc_pe.scene) ms::syncQuantumComputingBloch3DPEScene(g_app.qc_pe, *g_app.qc_sim);
  }
}
PE3D_EXPORT const char* pe3d_qc_status_json() {
  if (!g_app.qc_sim) g_app.rebuildQuantumComputer62();
  g_app.last_qc_json = g_app.qc_sim ? g_app.qc_sim->statusJson() : "{}";
  return g_app.last_qc_json.c_str();
}
PE3D_EXPORT const char* pe3d_qc_plot_json() {
  if (!g_app.qc_sim) g_app.rebuildQuantumComputer62();
  g_app.last_qc_plot_json = g_app.qc_sim ? g_app.qc_sim->rabiPlotJson() : "{}";
  return g_app.last_qc_plot_json.c_str();
}

// ---- Scene 145 (Tab #101): Smartphone Lens Shape Atlas & Stray-Light Ghost Lab ----
PE3D_EXPORT void pe3d_lens_set_params(const char* scenario, const char* glass, double focal_mm, double fno,
                                      double thickness_mm, double field_deg, double wavelength_nm,
                                      int ar_coated, int show_ghosts, int aspheric, int rebuild) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.lens_scen;
  const std::string next_glass = (glass && glass[0]) ? std::string(glass) : g_app.lens_glass;
  const bool changed = (next_scen != g_app.lens_scen) || (next_glass != g_app.lens_glass);
  g_app.lens_scen = next_scen;
  g_app.lens_glass = next_glass;
  g_app.lens_focal = std::clamp(focal_mm, 2.0, 12.0);
  g_app.lens_fno = std::clamp(fno, 1.4, 8.0);
  g_app.lens_thick = std::clamp(thickness_mm, 0.35, 3.20);
  g_app.lens_field = std::clamp(field_deg, -20.0, 20.0);
  g_app.lens_lam = std::clamp(wavelength_nm, 380.0, 750.0);
  g_app.lens_ar = (ar_coated != 0);
  g_app.lens_ghosts = (show_ghosts != 0);
  g_app.lens_aspheric = (aspheric != 0);
  if (!g_app.lens_sim || rebuild != 0 || changed) {
    g_app.rebuildLensAtlas();
  } else {
    ms::LensShapeConfig c = g_app.lens_sim->config();
    c.focal_length_mm = g_app.lens_focal;
    c.f_number = g_app.lens_fno;
    c.thickness_mm = g_app.lens_thick;
    c.field_angle_deg = g_app.lens_field;
    c.wavelength_nm = g_app.lens_lam;
    c.ar_coated = g_app.lens_ar;
    c.show_ghosts = g_app.lens_ghosts;
    c.aspheric = g_app.lens_aspheric;
    g_app.lens_sim->updateLiveControls(c);
    if (g_app.lens_pe.scene) ms::syncLensShapeAtlas3DPEScene(g_app.lens_pe, *g_app.lens_sim);
  }
}
PE3D_EXPORT void pe3d_lens_set_view(int view_idx) {
  g_app.lens_view = std::clamp(view_idx, 0, 2);
  if (g_app.lens_pe.scene) ms::setLensShapeAtlasCameraView(g_app.lens_pe, g_app.lens_view);
  if (g_app.lens_view == 1) { g_app.orbit.target_yaw = 0.0; g_app.orbit.target_pitch = 0.02; }
  else if (g_app.lens_view == 2) { g_app.orbit.target_yaw = -0.32; g_app.orbit.target_pitch = 0.14; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.20; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT const char* pe3d_lens_status_json() {
  if (!g_app.lens_sim) g_app.rebuildLensAtlas();
  g_app.last_lens_json = g_app.lens_sim ? g_app.lens_sim->statusJson() : "{}";
  return g_app.last_lens_json.c_str();
}
PE3D_EXPORT const char* pe3d_lens_plot_json() {
  if (!g_app.lens_sim) g_app.rebuildLensAtlas();
  g_app.last_lens_plot_json = g_app.lens_sim ? g_app.lens_sim->shapeAtlasPlotJson() : "{}";
  return g_app.last_lens_plot_json.c_str();
}

// ---- Scene 146 (Tab #102): Unscripted Millimeter-Scale WTC 1/2 & Boeing 767-200ER Megasimulation ----
PE3D_EXPORT void pe3d_wtc_set_params(const char* scenario, double speed_m_s, int impact_floor,
                                     double fuel_kg, double sfrm_mm, int fire_enabled,
                                     int intact_sfrm, int cutaway_mode, int use_defaults,
                                     double s4_scale) {
  const std::string next_scen = (scenario && scenario[0]) ? std::string(scenario) : g_app.wtc_scen;
  const bool scen_changed = (next_scen != g_app.wtc_scen);
  g_app.wtc_scen = next_scen;
  g_app.wtc_speed = std::clamp(speed_m_s, 40.0, 320.0);
  g_app.wtc_floor = std::clamp(impact_floor, 40, 105);
  g_app.wtc_fuel = std::clamp(fuel_kg, 0.0, 45000.0);
  g_app.wtc_sfrm = std::clamp(sfrm_mm, 0.0, 75.0);
  g_app.wtc_fire = (fire_enabled != 0);
  g_app.wtc_intact_sfrm = (intact_sfrm != 0);
  g_app.wtc_cutaway = (cutaway_mode != 0);
  g_app.wtc_s4_scale = std::clamp((s4_scale > 0.1) ? s4_scale : 1.0, 0.5, 6.0);
  g_app.rebuildWtcMegasim64(scen_changed || (use_defaults != 0));
}
PE3D_EXPORT void pe3d_wtc_set_view(int view_idx) {
  g_app.wtc_view = std::clamp(view_idx, 0, 3);
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  if (g_app.wtc_sim && g_app.wtc_pe.scene) {
    ms::setWtcMegasimCameraView(g_app.wtc_pe, *g_app.wtc_sim, g_app.wtc_view);
    ms::syncWtcMegasim3DPEScene(g_app.wtc_pe, *g_app.wtc_sim);
  }
  const bool north_hit = (!g_app.wtc_sim || g_app.wtc_sim->config().tower_id == ms::WtcTowerId::Wtc1North);
  if (g_app.wtc_view == 1) { g_app.orbit.target_yaw = north_hit ? 2.48 : 0.62; g_app.orbit.target_pitch = 0.14; }
  else if (g_app.wtc_view == 2) { g_app.orbit.target_yaw = north_hit ? 2.40 : 0.72; g_app.orbit.target_pitch = 0.16; }
  else if (g_app.wtc_view == 3) { g_app.orbit.target_yaw = north_hit ? 2.54 : -0.56; g_app.orbit.target_pitch = -0.30; }
  else { g_app.orbit.target_yaw = north_hit ? 2.52 : -0.58; g_app.orbit.target_pitch = 0.14; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_wtc_jump_phase(int phase_idx) {
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  if (g_app.wtc_sim) {
    g_app.wtc_sim->jumpToPhase(phase_idx);
    if (g_app.wtc_pe.scene) ms::syncWtcMegasim3DPEScene(g_app.wtc_pe, *g_app.wtc_sim);
  }
}
PE3D_EXPORT void pe3d_wtc_toggle_cutaway(int enabled) {
  g_app.wtc_cutaway = (enabled != 0);
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  if (g_app.wtc_sim) {
    g_app.wtc_sim->setCutawayMode(g_app.wtc_cutaway);
    if (g_app.wtc_pe.scene) ms::syncWtcMegasim3DPEScene(g_app.wtc_pe, *g_app.wtc_sim);
  }
}
PE3D_EXPORT const char* pe3d_wtc_status_json() {
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  g_app.last_wtc_json = g_app.wtc_sim ? g_app.wtc_sim->statusJson() : "{}";
  return g_app.last_wtc_json.c_str();
}
PE3D_EXPORT const char* pe3d_wtc_plot_json() {
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  g_app.last_wtc_plot_json = g_app.wtc_sim ? g_app.wtc_sim->plotJson() : "{}";
  return g_app.last_wtc_plot_json.c_str();
}
PE3D_EXPORT const char* pe3d_wtc_plan_json() {
  if (!g_app.wtc_sim) g_app.rebuildWtcMegasim64(true);
  g_app.last_wtc_plan_json = g_app.wtc_sim ? g_app.wtc_sim->floorPlanJson() : "{}";
  return g_app.last_wtc_plan_json.c_str();
}

// ---- Scene 147 (Tab #103): Real-Time 3D Photorealistic Burning Paper Lab (nk412/burn, MIT) ----
PE3D_EXPORT void pe3d_paper_set_params(const char* preset, double wind_leven, double pace_scale,
                                       double draft_cm_s, int wind_fan, int day_mode, int reset_flag,
                                       int auto_ignite) {
  const std::string np = (preset && preset[0]) ? std::string(preset) : "coated_photo";
  const bool changed = (np != g_app.paper_preset) ||
                       (std::abs(wind_leven - g_app.paper_wind) > 1.0e-3) ||
                       (std::abs(pace_scale - g_app.paper_pace) > 1.0e-3) ||
                       (std::abs(draft_cm_s - g_app.paper_draft) > 1.0e-2) ||
                       ((wind_fan != 0) != g_app.paper_fan) ||
                       ((day_mode != 0) != g_app.paper_day);
  g_app.paper_preset = np;
  g_app.paper_wind = std::clamp(wind_leven, 0.02, 0.90);
  g_app.paper_pace = std::clamp(pace_scale, 0.15, 4.0);
  g_app.paper_draft = std::clamp(draft_cm_s, 0.0, 60.0);
  g_app.paper_fan = (wind_fan != 0);
  g_app.paper_day = (day_mode != 0);
  if (changed || reset_flag != 0) {
    g_app.rebuildPaperBurn64(false);
    if (auto_ignite != 0 && g_app.paper_sim) {
      g_app.paper_sim->igniteDemo();
      for (int k = 0; k < 36; ++k) (void)g_app.paper_sim->step(0.022);
      if (g_app.paper_pe.scene) ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
    }
  } else if (auto_ignite != 0 && g_app.paper_sim && !g_app.paper_sim->summary().ignited) {
    g_app.paper_sim->igniteDemo();
  }
}
PE3D_EXPORT void pe3d_paper_ignite(void) {
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  if (g_app.paper_sim) {
    g_app.paper_sim->igniteDemo();
    for (int k = 0; k < 24; ++k) (void)g_app.paper_sim->step(0.022);
    if (g_app.paper_pe.scene) ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
  }
}
PE3D_EXPORT void pe3d_paper_reset(int auto_ignite) {
  if (!g_app.paper_sim) {
    g_app.rebuildPaperBurn64(false);
  } else {
    g_app.paper_sim->reset();
    if (auto_ignite != 0) {
      g_app.paper_sim->igniteDemo();
      for (int k = 0; k < 28; ++k) (void)g_app.paper_sim->step(0.022);
    }
  }
  if (g_app.paper_sim && g_app.paper_pe.scene) ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
}
PE3D_EXPORT void pe3d_paper_fan(double factor) {
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  if (g_app.paper_sim) {
    g_app.paper_sim->fanPaper(0.0, 0.0, g_app.paper_sim->halfWidthCm(), g_app.paper_sim->halfHeightCm(), factor);
  }
}
PE3D_EXPORT void pe3d_paper_set_view(int view_idx) {
  g_app.paper_view = std::clamp(view_idx, 0, 3);
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  if (g_app.paper_sim && g_app.paper_pe.scene) {
    ms::setPaperBurnCameraView(g_app.paper_pe, *g_app.paper_sim, g_app.paper_view);
    ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
  }
  if (g_app.paper_view == 1) { g_app.orbit.target_yaw = 0.24; g_app.orbit.target_pitch = 0.18; }
  else if (g_app.paper_view == 2) { g_app.orbit.target_yaw = -0.18; g_app.orbit.target_pitch = 0.10; }
  else if (g_app.paper_view == 3) { g_app.orbit.target_yaw = 0.95; g_app.orbit.target_pitch = 0.16; }
  else { g_app.orbit.target_yaw = 0.34; g_app.orbit.target_pitch = 0.14; }
  g_app.orbit.target_zoom = 1.0;
}
PE3D_EXPORT void pe3d_paper_jump_stage(int stage_idx) {
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  if (!g_app.paper_sim) return;
  g_app.paper_sim->reset();
  if (stage_idx <= 0) {
    // Clean unlit photo print
    if (g_app.paper_pe.scene) ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
    return;
  }
  g_app.paper_sim->igniteDemo();
  const int target_steps = (stage_idx == 1) ? 120 : ((stage_idx == 2) ? 280 : 520);
  for (int k = 0; k < target_steps; ++k) (void)g_app.paper_sim->step(0.025);
  if (g_app.paper_pe.scene) ms::syncPaperBurn3DPEScene(g_app.paper_pe, *g_app.paper_sim);
}
PE3D_EXPORT const char* pe3d_paper_status_json() {
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  g_app.last_paper_json = g_app.paper_sim ? g_app.paper_sim->statusJson() : "{}";
  return g_app.last_paper_json.c_str();
}
PE3D_EXPORT const char* pe3d_paper_plot_json() {
  if (!g_app.paper_sim) g_app.rebuildPaperBurn64(false);
  g_app.last_paper_plot_json = g_app.paper_sim ? g_app.paper_sim->plotJson() : "{}";
  return g_app.last_paper_plot_json.c_str();
}

}  // extern "C"

int main() {
  return 0;
}
