// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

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
#include "physics/blast_3d_combustion_solver.h"
#include "physics/blast_euler_fsi_solver.h"
#include "physics/bridge_mechanics_3d_solver.h"
#include "physics/building_collapse_soil_solver.h"
#include "physics/building_izba_collapse_3d_solver.h"
#include "physics/bullet_collision_3d_solver.h"
#include "physics/cad_drop_fracture_3d_solver.h"
#include "physics/cad_step_tet_mesher.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/chladni_cymatics_3d_solver.h"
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
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/em_laser_quantum_3d_solver.h"
#include "physics/exact_job_replay_engine.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/forming_forging_studio_solver.h"
#include "physics/fsi_leidenfrost_flutter_solver.h"
#include "physics/glass_fracture_3d_solver.h"
#include "physics/granular_sandbags_3d_solver.h"
#include "physics/generative_design_vv2_solver.h"
#include "physics/hpdc_solidification_solver.h"
#include "physics/hydraulic_press_crash_3d_solver.h"
#include "physics/hydraulic_press_sota_9_solver.h"
#include "physics/hydrodynamic_ram_3d_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/ipc_contact_barrier_3d_solver.h"
#include "physics/interactive_crt_v5_solver.h"
#include "physics/lab_curve_fitting_studio_solver.h"
#include "physics/m249_meltdown_3d_solver.h"
#include "physics/smartphone_optics_3d_solver.h"
#include "physics/supersonic_schlieren_3d_solver.h"
#include "physics/dielectric_breakdown_3d_solver.h"
#include "physics/soap_film_optics_3d_solver.h"
#include "physics/black_hole_gr_3d_solver.h"
#include "physics/quantum_wavepacket_3d_solver.h"
#include "physics/sonoluminescence_cavitation_3d_solver.h"
#include "physics/superconductor_levitation_3d_solver.h"
#include "physics/atmospheric_optics_aurora_3d_solver.h"
#include "physics/tokamak_plasma_fusion_3d_solver.h"
#include "physics/crystal_birefringence_3d_solver.h"
#include "physics/fluid_instabilities_lif_3d_solver.h"
#include "physics/gravitational_waves_3d_solver.h"
#include "physics/acoustic_levitation_3d_solver.h"
#include "physics/reaction_diffusion_3d_solver.h"
#include "physics/lhc_higgs_calorimeter_3d_solver.h"
#include "physics/origami_auxetic_3d_solver.h"
#include "physics/seismic_tmd_3d_solver.h"
#include "physics/double_pendulum_chaos_3d_solver.h"
#include "physics/metamaterial_cloak_fdtd_3d_solver.h"
#include "physics/atmospheric_reentry_3d_solver.h"
#include "physics/galaxy_merger_nbody_3d_solver.h"
#include "physics/lens_shape_atlas_ghost_3d_solver.h"
#include "physics/quantum_computing_bloch_3d_solver.h"
#include "physics/wtc_megasim_3d_solver.h"
#include "physics/paper_combustion_3d_solver.h"
#include "physics/machining_joining_v3_solver.h"
#include "physics/manufacturing_fibers_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/maxwell_3d_pic_induction_solver.h"
#include "physics/megastructures_geomech_3d_solver.h"
#include "physics/metal_tube_shell_3d_solver.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/mpm_ballistics_impact_solver.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/naval_aerospace_extreme_3d_solver.h"
#include "physics/phase_field_3d_xfem_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/powertrain_cutaway_3d_solver.h"
#include "physics/press_multilayer_v3_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "physics/quantum_dft_phonon_bio_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/quantum_tdse_fdtd_battery_3d_solver.h"
#include "physics/quantum_v3_radiation_solver.h"
#include "physics/renault_ft_ballistics_5_solver.h"
#include "physics/road_pavement_v3_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/solar_surface_3d_solver.h"
#include "physics/soft_fiber_rope_paper_3d_solver.h"
#include "physics/soft_paper_textile_dem_solver.h"
#include "physics/sparse_fem_modal_3d_solver.h"
#include "physics/structural_codecheck_cad_3d_solver.h"
#include "physics/structural_collapse_rebar_3d_solver.h"
#include "physics/surface_tension_oobleck_3d_solver.h"
#include "physics/pc_airflow_cooling_3d_solver.h"
#include "physics/salt_crystal_growth_3d_solver.h"
#include "physics/fire_pyrolysis_collapse_3d_solver.h"
#include "physics/ferrofluid_lenz_3d_solver.h"
#include "physics/wood_combustion_longterm_3d_solver.h"
#include "physics/air_fluid_3d_solver.h"
#include "physics/volcanic_lava_3d_solver.h"
#include "physics/liquid_metals_3d_solver.h"
#include "physics/tree_blast_wave_3d_solver.h"
#include "physics/urban_blast_wave_3d_solver.h"
#include "physics/underground_blast_3d_solver.h"
#include "physics/kilometer_rift_3d_solver.h"
#include "physics/pe_destructible_world.h"
#include "physics/pe_glass_fracture.h"
#include "physics/pressurized_tank_bleve_3d_solver.h"
#include "physics/rail_derailment_3d_solver.h"
#include "physics/armor_regime_tester_3d_solver.h"
#include "physics/shaped_charge_era_3d_solver.h"
#include "physics/spall_liner_rubber_3d_solver.h"
#include "physics/deep_armor_penetration_3d_solver.h"
#include "physics/zob_baunatal_railing_3d_solver.h"
#include "physics/tank_xray_ballistics_3d_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/thermal_ablation_shock_3d_solver.h"
#include "physics/thermochem_cea_solver.h"
#include "physics/unified_destruction_sandbox_3d_solver.h"
#include "physics/unified_sandbox_sensors_solver.h"
#include "physics/vehicle_chassis_fatigue_3d_solver.h"
#include "physics/virtual_material_lab_solver.h"
#include "physics/working_devices_v4_solver.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/engine.h"
#include "render/pe_visual_materials.h"
#endif

namespace ms {

/// Maps brick Safety Factor (SF) and crushed state to an sRGB hex color
/// matching the Material Simulator engineering telemetry ramp.
[[nodiscard]] std::uint32_t safetyFactorToHexColor(double safety_factor, bool crushed) noexcept;

#if MS_HAS_PROGRESSIVE_ENGINE

/// Adds a subtle CAD engineering floor grid and RGB XYZ axis triad to a Progressive Engine 3D scene.
void addEngineeringFloorGrid(
    fs::Scene& scene,
    double cx,
    double y_level,
    double cz,
    double half_extent,
    int divisions = 10);

/// Live 3D Progressive Engine scene graph bound to a `MasonryWallSimulator`.
struct MasonryWallPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> wall_group;
  std::shared_ptr<fs::Mesh> ground_slab;
  std::shared_ptr<fs::Camera> camera;
  std::vector<std::shared_ptr<fs::Mesh>> brick_meshes;
  std::shared_ptr<fs::LineSegments> broken_bond_lines;
};

/// Constructs a complete Progressive Engine 3D scene graph (lights, ground slab,
/// camera, per-brick meshes with shared box geometry and individual SF materials,
/// and live crack-line buffer) from a `MasonryWallSimulator` instance.
[[nodiscard]] MasonryWallPeScene buildMasonryWallPEScene(const MasonryWallSimulator& sim);

/// Synchronizes brick transforms, Safety Factor material colors, `userData`
/// telemetry, broken mortar crack segments, and world matrices in-place.
void syncMasonryWallPEScene(MasonryWallPeScene& pe_scene, const MasonryWallSimulator& sim);

/// Live 3D Progressive Engine scene graph visualizing a Cathode-Ray Tube (CRT)
/// deflection yoke, evacuated phosphor faceplate, and relativistic electron beam.
struct CrtTubePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> deflection_yoke;
  std::shared_ptr<fs::Mesh> phosphor_screen;
  std::shared_ptr<fs::Line> electron_beam_line;
  std::shared_ptr<fs::Mesh> impact_spot;
};

/// Builds a 3D Progressive Engine scene visualizing the simulated CRT electron beam.
[[nodiscard]] CrtTubePeScene buildCrtBeamPEScene(const CrtTubeSpec& tube, const CrtBeamResult& beam);

/// Builds a 3D Progressive Engine scene for a 3-gun RGB color CRT television with
/// Red/Green/Blue relativistic electron beams and optional external neodymium magnet puck.
[[nodiscard]] CrtTubePeScene buildColorCrtPEScene(
    const CrtTubeSpec& tube,
    const CrtColorTriadResult& triad,
    const CrtExternalMagnet& magnet);

/// Live 3D Progressive Engine scene graph for sloped multi-layer armor & terminal ballistics.
struct BallisticsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> armor_stack_group;
  std::shared_ptr<fs::Mesh> projectile_mesh;
  std::shared_ptr<fs::LineSegments> fragment_rays;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene showing sloped armor layers, incoming projectile,
/// and 3D spall/ricochet/dwell fragment rays.
[[nodiscard]] BallisticsPeScene buildBallisticsPEScene(
    const ProjectileSpec& proj,
    const std::vector<ArmorLayerSpec>& stack,
    const TerminalBallisticsResult& result,
    double obliquity_deg);

/// Live 3D Progressive Engine scene graph for automotive differential/gear pair & thermal contact.
struct DrivetrainGearPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> pinion_group;
  std::shared_ptr<fs::Group> wheel_group;
  std::shared_ptr<fs::Mesh> contact_flash_mesh;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene showing counter-rotating gears and the Hertzian
/// Blok flash-temperature contact zone.
[[nodiscard]] DrivetrainGearPeScene buildDrivetrainGearPEScene(
    const GearPairSpec& gear,
    const GearStressWearResult& res,
    double pinion_angle_rad = 0.0);

/// Updates 3D pinion and driven gear rotations preserving exact tooth ratio `z1 / z2`.
void syncDrivetrainGearPEScene(
    DrivetrainGearPeScene& pe_scene,
    const GearPairSpec& gear,
    double pinion_angle_rad);

/// Live 3D Progressive Engine scene graph for a deformed & fracturing 2D/3D continuum FEM mesh.
struct ContinuumFem2DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> anchor_wall;
  std::shared_ptr<fs::Mesh> continuum_mesh;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene rendering a `ContinuumFem2DSolver` triangular mesh
/// with live per-vertex stress/Safety-Factor/fracture-damage colors.
[[nodiscard]] ContinuumFem2DPeScene buildContinuumFem2DPEScene(
    const ContinuumFem2DSolver& sim,
    double displacement_exaggeration = 1.0);

/// Synchronizes deformed nodal coordinates and per-element stress/damage vertex colors in-place.
void syncContinuumFem2DPEScene(
    ContinuumFem2DPeScene& pe_scene,
    const ContinuumFem2DSolver& sim,
    double displacement_exaggeration = 1.0);

/// Live 3D Progressive Engine scene graph for coupled 2D laser/soldering thermomechanics.
struct ThermomechanicalPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> plate_mesh;
  std::shared_ptr<fs::Mesh> laser_beam_mesh;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene rendering a live thermal heatmap & laser/soldering beam.
[[nodiscard]] ThermomechanicalPeScene buildThermomechanicalPEScene(
    const CoupledThermomechanical2DSolver& sim);

/// Synchronizes per-cell iron-bow thermal colors and beam position in-place.
void syncThermomechanicalPEScene(
    ThermomechanicalPeScene& pe_scene,
    const CoupledThermomechanical2DSolver& sim);

/// Live 3D Progressive Engine scene graph for an MLS-MPM continuum particle impact cloud.
struct MpmParticlesPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> anvil_plate;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene visualizing MLS-MPM particles colored by plastic strain.
[[nodiscard]] MpmParticlesPeScene buildMpmParticlePEScene(const MlsMpm2DSolver& sim);

/// Synchronizes MLS-MPM particle coordinates and plastic-strain/spall vertex colors in-place.
void syncMpmParticlePEScene(MpmParticlesPeScene& pe_scene, const MlsMpm2DSolver& sim);

/// Live 3D Progressive Engine scene graph for a Reinforced Concrete (RC) slab with rebar cage.
struct RcSlabPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> concrete_slab;
  std::shared_ptr<fs::Group> rebar_group;
  std::shared_ptr<fs::LineSegments> crack_lines;
  std::shared_ptr<fs::Camera> camera;
};

/// Builds a 3D Progressive Engine scene showing the concrete slab, embedded B500B rebar bars,
/// and CDP flexural crack lines when the applied moment exceeds cracking moment M_cr.
[[nodiscard]] RcSlabPeScene buildRcSlabPEScene(const RcSlabSpec& spec, const RcSlabResult& res);

/// Live 3D Progressive Engine scene graph for realistic metal milling material removal
/// with a minimal phantom end-mill silhouette, glowing machined HAZ, and flying chips/sparks.
struct MillingWorkpiecePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> workpiece_mesh;
  std::shared_ptr<fs::Mesh> phantom_cutter;
  std::shared_ptr<fs::Points> chip_spark_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] MillingWorkpiecePeScene buildMillingWorkpiecePEScene(const MetalMillingWorkpieceSolver& sim);

/// Live 3D Progressive Engine scene graph for 2D continuum MLS-MPM metal cutting & serrated chip flow.
struct MpmMetalCuttingPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> vise_base;
  std::shared_ptr<fs::Group> phantom_tool_group;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] MpmMetalCuttingPeScene buildMpmMetalCuttingPEScene(const MlsMpmMetalCuttingSolver& sim);
void syncMpmMetalCuttingPEScene(MpmMetalCuttingPeScene& pe_scene, const MlsMpmMetalCuttingSolver& sim);

/// Live 3D Progressive Engine scene graph for the 500-ton Hydraulic Press & specimen fracture.
struct HydraulicPressPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> lower_anvil;
  std::shared_ptr<fs::Mesh> upper_platen;
  std::shared_ptr<fs::Mesh> upper_ram;
  std::shared_ptr<fs::Mesh> specimen_mesh;
  std::shared_ptr<fs::Group> shard_group;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] HydraulicPressPeScene buildHydraulicPressPEScene(
    const HydraulicPressSpecimenSolver& sim,
    const HydraulicPressConfig& cfg);
void syncHydraulicPressPEScene(
    HydraulicPressPeScene& pe_scene,
    const HydraulicPressSpecimenSolver& sim,
    const HydraulicPressConfig& cfg);

/// Live 3D Progressive Engine scene graph for cutaway H13 HPDC die casting & Stefan solidification.
struct HpdcDieCastingPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> die_mold_group;
  std::shared_ptr<fs::Mesh> molten_core_mesh;
  std::shared_ptr<fs::Group> solid_crust_group;
  std::shared_ptr<fs::Mesh> hot_tear_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] HpdcDieCastingPeScene buildHpdcDieCastingPEScene(
    const HpdcProcessSpec& spec,
    const HpdcProcessResult& res,
    double anim_phase = 0.6);
void syncHpdcDieCastingPEScene(
    HpdcDieCastingPeScene& pe_scene,
    const HpdcProcessSpec& spec,
    const HpdcProcessResult& res,
    double anim_phase);

/// Live 3D Progressive Engine scene graph for continuum MLS-MPM armor/glass impact & spall cloud.
struct MpmBallisticsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> fixture_group;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] MpmBallisticsPeScene buildMpmBallisticsPEScene(const MlsMpmBallisticsImpactSolver& sim);
void syncMpmBallisticsPEScene(MpmBallisticsPeScene& pe_scene, const MlsMpmBallisticsImpactSolver& sim);

/// Live 3D Progressive Engine scene graph for the 3D Architecture Sandbox
/// (multi-story frame on piles, Scots Pine C24 log cabin, or 2-span bridge on river piles).
struct Architecture3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> structure_group;
  std::shared_ptr<fs::Mesh> soil_plane;
  std::vector<std::shared_ptr<fs::Mesh>> element_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Architecture3DPeScene buildArchitecture3DPEScene(const Architecture3DSolver& sim);
void syncArchitecture3DPEScene(Architecture3DPeScene& pe_scene, const Architecture3DSolver& sim);

/// Live 3D Progressive Engine scene graph for 5-Axis Contour CNC & Fiber Laser Carving
/// (dynamic heightfield workpiece + HAZ thermal glow + minimal phantom tool + flying sparks).
struct CncContour3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> workpiece_mesh;
  std::shared_ptr<fs::Group> phantom_tool_group;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Mesh> spark_ribbons;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] CncContour3DPeScene buildCncContour3DPEScene(const CncContour3DSolver& sim);
void syncCncContour3DPEScene(CncContour3DPeScene& pe_scene, const CncContour3DSolver& sim);

/// Live 3D Progressive Engine scene graph for Implicit 3D Hex8 FEM + Phase-Field Fracture
/// (supports built-in CAD benchmarks and user-imported STL/OBJ parts with Raycaster inspection).
struct ImplicitFem3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> hex_group;
  std::vector<std::shared_ptr<fs::Mesh>> hex_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] ImplicitFem3DPeScene buildImplicitFem3DPEScene(
    const ImplicitFemPhaseField3DSolver& sim,
    double disp_exag = 8.0);
void syncImplicitFem3DPEScene(
    ImplicitFem3DPeScene& pe_scene,
    const ImplicitFemPhaseField3DSolver& sim,
    double disp_exag = 8.0);

/// Live 3D Progressive Engine scene graph for True 3D MLS-MPM Impact / Glass Shatter / Crush.
struct Mpm3DContinuumPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Mesh> isosurface_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Mpm3DContinuumPeScene buildMpm3DContinuumPEScene(const MlsMpm3DContinuumSolver& sim);
void syncMpm3DContinuumPEScene(
    Mpm3DContinuumPeScene& pe_scene,
    const MlsMpm3DContinuumSolver& sim,
    bool show_isosurface = false);

/// Live 3D Progressive Engine scene graph for Compressible Blast Gas Dynamics + Two-Way FSI
/// (3D shockwave overpressure surface + solid/breaching building panels).
struct BlastEulerFsiPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> field_mesh;
  std::shared_ptr<fs::Group> panel_group;
  std::vector<std::shared_ptr<fs::Mesh>> panel_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] BlastEulerFsiPeScene buildBlastEulerFsiPEScene(const BlastEulerFsiSolver& sim);
void syncBlastEulerFsiPEScene(BlastEulerFsiPeScene& pe_scene, const BlastEulerFsiSolver& sim);

/// Live 3D Progressive Engine scene graph for Full 3D Yee Maxwell FDTD + Induction Melting / Railgun / PIC.
struct Maxwell3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Points> state_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Maxwell3DPeScene buildMaxwell3DPEScene(const Maxwell3DPicInductionSolver& sim);
void syncMaxwell3DPEScene(Maxwell3DPeScene& pe_scene, const Maxwell3DPicInductionSolver& sim);

/// Live 3D Progressive Engine scene graph for 3D EAM/Tersoff Molecular Dynamics Lattice.
struct AtomisticMd3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Points> atom_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] AtomisticMd3DPeScene buildAtomisticMd3DPEScene(const AtomisticMd3DSolver& sim);
void syncAtomisticMd3DPEScene(AtomisticMd3DPeScene& pe_scene, const AtomisticMd3DSolver& sim);

/// Live 3D Progressive Engine scene graph for 3D Spectral FFT-CPFEM Polycrystal RVE
/// (Voronoi crystal grains colored by Mises stress concentration + 3D Raycaster grain inspection).
struct FftCpfem3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> grain_group;
  std::vector<std::shared_ptr<fs::Mesh>> voxel_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] FftCpfem3DPeScene buildFftCpfem3DPEScene(const FftCpfemPolycrystal3DSolver& sim);

/// Live 3D Progressive Engine scene graph for the Interactive 3D World & Structure Builder
/// powered by Progressive Engine's migrated `pe_worldedit` (`SceneBuilder` + `DimensionLine`).
struct WorldBuilderPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> elements_group;
  std::vector<std::shared_ptr<fs::Mesh>> element_meshes;
  std::shared_ptr<fs::LineSegments> dimension_lines;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] WorldBuilderPeScene buildWorldBuilderPEScene(
    const SceneBuilderPhysics& sim,
    const std::string& selected_id = "");
void syncWorldBuilderPEScene(
    WorldBuilderPeScene& pe_scene,
    const SceneBuilderPhysics& sim,
    const std::string& selected_id = "");

/// Live 3D Progressive Engine scene graph for 3D Water / Ice / Steam Hydrodynamics
/// featuring Screen-Space Refractive 3D Marching Isosurface + Lit 3D Sphere Particles.
struct Fluid3DPhasePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> isosurface_mesh;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Mesh> obstacle_mesh;
  std::shared_ptr<fs::Mesh> thermal_plate_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Fluid3DPhasePeScene buildFluid3DPhasePEScene(const Fluid3DPhaseSolver& sim);
void syncFluid3DPhasePEScene(
    Fluid3DPhasePeScene& pe_scene,
    const Fluid3DPhaseSolver& sim,
    bool show_isosurface = true);

/// Live 3D Progressive Engine scene graph for Full 3D MUSCL-HLLC Compressible Blast +
/// Arrhenius Combustion Fireball + 3D Breaching Building Panels + Glowing Ember Ribbons.
struct Blast3DCombustionPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> shock_isosurface_mesh;
  std::shared_ptr<fs::Mesh> ember_ribbons;
  std::shared_ptr<fs::Group> panel_group;
  std::vector<std::shared_ptr<fs::Mesh>> panel_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Blast3DCombustionPeScene buildBlast3DCombustionPEScene(const Blast3DCombustionSolver& sim);
void syncBlast3DCombustionPEScene(Blast3DCombustionPeScene& pe_scene, const Blast3DCombustionSolver& sim);

/// Live 3D Progressive Engine scene graph for Direct Multi-Part Assembly, Bolt/Weld Contact
/// & STL/OBJ Workbench (Scene 23) with glowing bolts, weld beads, supports & 3D load arrows.
struct AssemblyContactPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> parts_group;
  std::shared_ptr<fs::Group> joints_group;
  std::shared_ptr<fs::Group> loads_group;
  std::vector<std::shared_ptr<fs::Mesh>> part_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> joint_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] AssemblyContactPeScene buildAssemblyContactPEScene(const AssemblyContactSolver& sim);
void syncAssemblyContactPEScene(AssemblyContactPeScene& pe_scene, const AssemblyContactSolver& sim);

/// Live 3D Progressive Engine scene graph for 3D Cohesive Zone / XFEM Fracture & Colliding
/// 6-DOF Rigid Fragments (Scene 24) with exposed glowing crack surfaces, rigid impactor, and spark ribbons.
struct CohesiveFracture3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> frags_group;
  std::vector<std::shared_ptr<fs::Mesh>> frag_meshes;
  std::shared_ptr<fs::Mesh> impactor_mesh;
  std::shared_ptr<fs::Mesh> spark_ribbons;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] CohesiveFracture3DPeScene buildCohesiveFracture3DPEScene(const CohesiveFracture3DSolver& sim);
void syncCohesiveFracture3DPEScene(CohesiveFracture3DPeScene& pe_scene, const CohesiveFracture3DSolver& sim);

/// Scene 25: Unstructured 3D Tet10 Contact FEM (two curved contacting bodies + glowing Hertz contact patch).
struct Tet10ContactPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> elem_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> contact_markers;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] Tet10ContactPeScene buildTet10ContactPEScene(const Tet10ContactFemSolver& sim);
void syncTet10ContactPEScene(Tet10ContactPeScene& pe_scene, const Tet10ContactFemSolver& sim);

/// Scene 26: Ballistics & Armor Lab 2.0 (Birkhoff-PER Copper HEAT Jet + ERA/Composite Stack OR 180 3D HE-FRAG Shards).
struct BallisticsV2PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> layer_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> jet_meshes;
  std::shared_ptr<fs::Points> frag_points;
  std::shared_ptr<fs::Mesh> spark_ribbons;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] BallisticsV2PeScene buildBallisticsV2PEScene(const BallisticsV2HeatHeFragSolver& sim);
void syncBallisticsV2PEScene(BallisticsV2PeScene& pe_scene, const BallisticsV2HeatHeFragSolver& sim);

/// Scene 27: Multiaxial Fatigue, Paris-Erdogan 3D Crack Growth, High-T Creep & Pitting Corrosion.
struct FatigueCrackPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> specimen_mesh;
  std::shared_ptr<fs::Mesh> crack_front_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> pit_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] FatigueCrackPeScene buildFatigueCrackPEScene(const FatigueCreepCorrosionSolver& sim);
void syncFatigueCrackPEScene(FatigueCrackPeScene& pe_scene, const FatigueCreepCorrosionSolver& sim);

/// Scene 28: Thin Shells (Paper/Foil creasing/tearing/charring), 6-Strand Cosserat Wire Rope & 8-Ply CFRP Laminate.
struct ShellsRopesCompositesPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> cell_meshes;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] ShellsRopesCompositesPeScene buildShellsRopesCompositesPEScene(const ShellsRopesCompositesSolver& sim);
void syncShellsRopesCompositesPEScene(ShellsRopesCompositesPeScene& pe_scene, const ShellsRopesCompositesSolver& sim);

/// Scene 29: Physical Devices & Electronics (Relativistic Cyclotron / Magnetron / Li-ion Runaway / 5x5 BGA Solder Array).
struct EmDevicesBatteryPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> device_meshes;
  std::shared_ptr<fs::Points> beam_points;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] EmDevicesBatteryPeScene buildEmDevicesBatteryPEScene(const EmDevicesBatteryBgaSolver& sim);
void syncEmDevicesBatteryPEScene(EmDevicesBatteryPeScene& pe_scene, const EmDevicesBatteryBgaSolver& sim);

/// Scene 30: Industrial Manufacturing 2.0 (SLM Laser Keyhole Melt Pool + Thermal Tail / Deep-Draw FLD / Tool Wear).
struct SlmFormingPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> cell_meshes;
  std::shared_ptr<fs::Mesh> laser_beam_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] SlmFormingPeScene buildSlmFormingPEScene(const ManufacturingSlmFormingSolver& sim);
void syncSlmFormingPEScene(SlmFormingPeScene& pe_scene, const ManufacturingSlmFormingSolver& sim);

/// Scene 31: Quantum Slater-Koster / CALPHAD Quench Bridge + Seamless Multiscale Zoom Rig (Macro -> Part -> CPFEM -> Atoms).
struct QuantumCalphadMultiscalePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> macro_group;
  std::shared_ptr<fs::Group> grain_group;
  std::shared_ptr<fs::Group> atom_group;
  std::vector<std::shared_ptr<fs::Mesh>> shell_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> grain_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> atom_meshes;
  std::shared_ptr<fs::Camera> camera;
  double zoom_level = 0.0;  // 0.0 = Macro Bar/Part -> 0.5 = CPFEM Grains -> 1.0 = Quantum Atomic Lattice
};

[[nodiscard]] QuantumCalphadMultiscalePeScene buildQuantumCalphadMultiscalePEScene(
    const QuantumDftbCalphadSolver& sim,
    double zoom_level = 0.0);
void syncQuantumCalphadMultiscalePEScene(
    QuantumCalphadMultiscalePeScene& pe_scene,
    const QuantumDftbCalphadSolver& sim,
    double zoom_level);

/// Scene 32: Automotive Engineering Studio (Bevel Differential / 4-Cyl Engine Block / Conrod / Control Arm).
struct AutomotiveStudioPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> comp_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] AutomotiveStudioPeScene buildAutomotiveStudioPEScene(const AutomotiveStudioSolver& sim);
void syncAutomotiveStudioPEScene(AutomotiveStudioPeScene& pe_scene, const AutomotiveStudioSolver& sim);

/// Scene 33: Architecture 2.0 (3D SIMP Topology Optimizer / Pile Liquefaction / Seismic Pancake Collapse).
struct ArchTopoSeismicPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] ArchTopoSeismicPeScene buildArchTopoSeismicPEScene(const ArchTopoSeismicSolver& sim);
void syncArchTopoSeismicPEScene(ArchTopoSeismicPeScene& pe_scene, const ArchTopoSeismicSolver& sim);

/// Scene 34: 3D Unstructured Tetrahedral Mesher & Custom CAD Test Bench.
struct CadTetBenchPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> tet_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] CadTetBenchPeScene buildCadTetBenchPEScene(const CadTetMesherBench& sim);
void syncCadTetBenchPEScene(CadTetBenchPeScene& pe_scene, const CadTetMesherBench& sim);

/// Scene 35: Modal Vibroacoustics & 3D Ultrasonic NDT Pulse-Echo Flaw Detector.
struct AcousticsNdtPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> block_mesh;
  std::shared_ptr<fs::Mesh> flaw_mesh;
  std::shared_ptr<fs::Mesh> wave_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> bar_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] AcousticsNdtPeScene buildAcousticsNdtPEScene(const AcousticsModalNdtSolver& sim);
void syncAcousticsNdtPEScene(AcousticsNdtPeScene& pe_scene, const AcousticsModalNdtSolver& sim, double anim_t);

/// Scene 36: Working CRT Television 2.0 (Live P22 Phosphor Screen + 3D Magnet + Degauss) & BLDC / Meissner.
struct CrtV2DevicesPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> pixel_meshes;
  std::shared_ptr<fs::Mesh> magnet_or_rotor;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] CrtV2DevicesPeScene buildCrtV2DevicesPEScene(const CrtV2DevicesSolver& sim);
void syncCrtV2DevicesPEScene(CrtV2DevicesPeScene& pe_scene, const CrtV2DevicesSolver& sim);

/// Scene 37: Plasma Arc, Galvanic Corrosion & 3D Dielectric Breakdown Lichtenberg Fractal Tree.
struct PlasmaChemistryPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> branch_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] PlasmaChemistryPeScene buildPlasmaChemistryPEScene(const PlasmaChemistrySolver& sim);
void syncPlasmaChemistryPEScene(PlasmaChemistryPeScene& pe_scene, const PlasmaChemistrySolver& sim);

/// Scene 38: Quantum 2.0 (Real-Space Kohn-Sham DFT / ReaxFF Reactive MD / 3D Frank-Read Dislocations).
struct QuantumDftReaxDddPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> node_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] QuantumDftReaxDddPeScene buildQuantumDftReaxDddPEScene(const QuantumDftReaxffDddSolver& sim);
void syncQuantumDftReaxDddPEScene(QuantumDftReaxDddPeScene& pe_scene, const QuantumDftReaxffDddSolver& sim);

/// Scene 39: Ballistics 3.0 - Full 3D Tank/IFV Armor Assembly + Behind-Armor Spall Cone.
struct TankBallistics3DPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> seg_meshes;
  std::shared_ptr<fs::Mesh> projectile_mesh;
  std::shared_ptr<fs::Points> spall_cloud;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] TankBallistics3DPeScene buildTankBallistics3DPEScene(const Ballistics3DTankSolver& sim);
void syncTankBallistics3DPEScene(TankBallistics3DPeScene& pe_scene, const Ballistics3DTankSolver& sim);

/// Scene 40: Forming & Forging Studio 2.0 (500-2000t Press, Honeycomb, Forging, Extrusion, Thermoforming, HPDC 2.0).
struct FormingStudioPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> platen_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> cell_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] FormingStudioPeScene buildFormingStudioPEScene(const FormingForgingStudioSolver& sim);
void syncFormingStudioPEScene(FormingStudioPeScene& pe_scene, const FormingForgingStudioSolver& sim);

/// Scene 41: Virtual Machining & Thermal Joining 3.0 (Drilling, Turning, Grinding, Solder Meniscus, Goldak Weld).
struct MachiningJoiningV3PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> node_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] MachiningJoiningV3PeScene buildMachiningJoiningV3PEScene(const MachiningJoiningV3Solver& sim);
void syncMachiningJoiningV3PEScene(MachiningJoiningV3PeScene& pe_scene, const MachiningJoiningV3Solver& sim);

/// Scene 42: Civil & Building Eurocode Calculator + Heavy-Axle Asphalt Alligator Fatigue 2.0.
struct CivilAsphaltV3PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> node_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] CivilAsphaltV3PeScene buildCivilAsphaltV3PEScene(const CivilBuildingAsphaltV3Solver& sim);
void syncCivilAsphaltV3PEScene(CivilAsphaltV3PeScene& pe_scene, const CivilBuildingAsphaltV3Solver& sim);

/// Scene 43: Automotive Workshop 2.0 (850 C Brake Disc Glow, Euro NCAP Crash-Box Rail, Gearbox Clutch-Dump).
struct AutoWorkshopV2PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> node_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] AutoWorkshopV2PeScene buildAutoWorkshopV2PEScene(const AutomotiveWorkshopV2Solver& sim);
void syncAutoWorkshopV2PEScene(AutoWorkshopV2PeScene& pe_scene, const AutomotiveWorkshopV2Solver& sim);

/// Scene 44: Working Devices & Electronics 3.0 (Real X-Ray Radiography, CRT 3.0 Implosion, Busbar Short-Circuit).
struct DevicesXrayCrt3PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> elem_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] DevicesXrayCrt3PeScene buildDevicesXrayCrt3PEScene(const DevicesXrayCrt3Solver& sim);
void syncDevicesXrayCrt3PEScene(DevicesXrayCrt3PeScene& pe_scene, const DevicesXrayCrt3Solver& sim);

/// Scene 45: Soft Matter, Paper Wetting/Origami, Yarn-Level 3D Kevlar Weave & 3D Granular DEM.
struct SoftDemPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Points> particle_cloud;
  std::shared_ptr<fs::Mesh> bullet_or_wall;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] SoftDemPeScene buildSoftDemPEScene(const SoftPaperTextileDemSolver& sim);
void syncSoftDemPEScene(SoftDemPeScene& pe_scene, const SoftPaperTextileDemSolver& sim);

/// Scene 46: Coupled 2-Way FSI, Joukowsky Water Hammer, Leidenfrost Steel Quench & Aeroelastic Flutter.
struct FsiLeidenfrostPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> node_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] FsiLeidenfrostPeScene buildFsiLeidenfrostPEScene(const FsiLeidenfrostFlutterSolver& sim);
void syncFsiLeidenfrostPEScene(FsiLeidenfrostPeScene& pe_scene, const FsiLeidenfrostFlutterSolver& sim);

/// Scene 47: Interactive CALPHAD Alloy Designer, Hydrogen Embrittlement & Concrete Exothermic Hydration.
struct AlloyDesignerChemPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> cell_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] AlloyDesignerChemPeScene buildAlloyDesignerChemPEScene(const AlloyDesignerChemV2Solver& sim);
void syncAlloyDesignerChemPEScene(AlloyDesignerChemPeScene& pe_scene, const AlloyDesignerChemV2Solver& sim);

/// Scene 48: Quantum 3.0 - 3D Kohn-Sham s/p/d Orbitals, Multiscale Bridge & 3D Neutron Radiation Cascade.
struct QuantumV3RadiationPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> point_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] QuantumV3RadiationPeScene buildQuantumV3RadiationPEScene(const QuantumV3RadiationSolver& sim);
void syncQuantumV3RadiationPEScene(QuantumV3RadiationPeScene& pe_scene, const QuantumV3RadiationSolver& sim);

/// Scene 49: Generative Inverse Design Pareto Front (Mass vs Safety Factor vs Cost 3D Landscape).
struct GenerativeParetoPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> bar_meshes;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] GenerativeParetoPeScene buildGenerativeParetoPEScene(const GenerativeDesignResult& res);
void syncGenerativeParetoPEScene(GenerativeParetoPeScene& pe_scene, const GenerativeDesignResult& res);

/// Scene 50: Unified Freeform 3D Multiphysics Sandbox + Side-by-Side A/B Material Comparison Arena.
struct UnifiedSandboxAbPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> obj_meshes;
  std::shared_ptr<fs::Mesh> emitter_mesh;
  std::shared_ptr<fs::Camera> camera;
};
[[nodiscard]] UnifiedSandboxAbPeScene buildUnifiedSandboxAbPEScene(const UnifiedSandboxSensorsSolver& sim);
void syncUnifiedSandboxAbPEScene(UnifiedSandboxAbPeScene& pe_scene, const UnifiedSandboxSensorsSolver& sim);

// --- Material Simulator 5.0 3D Scenes (Scenes 51..62 -> 63 total PE 3D scenes!) ---
struct GenericNodeBlockPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::vector<std::shared_ptr<fs::Mesh>> meshes;
  std::shared_ptr<fs::Points> cloud;
  std::shared_ptr<fs::Mesh> aux_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] GenericNodeBlockPeScene buildAdaptiveFemV2PEScene(const AdaptiveFemV2Solver& sim);
void syncAdaptiveFemV2PEScene(GenericNodeBlockPeScene& pe_scene, const AdaptiveFemV2Solver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildPhaseField3DPEScene(const PhaseField3DXfemSolver& sim);
void syncPhaseField3DPEScene(GenericNodeBlockPeScene& pe_scene, const PhaseField3DXfemSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildExactJobReplayPEScene(const ExactJobResult& res, double anim_t);
void syncExactJobReplayPEScene(GenericNodeBlockPeScene& pe_scene, const ExactJobResult& res, double anim_t);

[[nodiscard]] GenericNodeBlockPeScene buildCadStepTetPEScene(const CadStepTetMesher& sim);
void syncCadStepTetPEScene(GenericNodeBlockPeScene& pe_scene, const CadStepTetMesher& sim);

[[nodiscard]] GenericNodeBlockPeScene buildCnc5AxisGCodePEScene(const Cnc5AxisGCodeSolver& sim);
void syncCnc5AxisGCodePEScene(GenericNodeBlockPeScene& pe_scene, const Cnc5AxisGCodeSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildPressMultilayerV3PEScene(const PressMultilayerV3Solver& sim);
void syncPressMultilayerV3PEScene(GenericNodeBlockPeScene& pe_scene, const PressMultilayerV3Solver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildWorkingDevicesV4PEScene(const WorkingDevicesV4Solver& sim);
void syncWorkingDevicesV4PEScene(GenericNodeBlockPeScene& pe_scene, const WorkingDevicesV4Solver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildBuildingCollapsePEScene(const BuildingCollapseSoilSolver& sim);
void syncBuildingCollapsePEScene(GenericNodeBlockPeScene& pe_scene, const BuildingCollapseSoilSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildRoadPavementV3PEScene(const RoadPavementV3Solver& sim);
void syncRoadPavementV3PEScene(GenericNodeBlockPeScene& pe_scene, const RoadPavementV3Solver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildBallisticsV4PEScene(const BallisticsCompositeV4Solver& sim);
void syncBallisticsV4PEScene(GenericNodeBlockPeScene& pe_scene, const BallisticsCompositeV4Solver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildThermoChemCeaPEScene(const ThermoChemCeaSolver& sim);
void syncThermoChemCeaPEScene(GenericNodeBlockPeScene& pe_scene, const ThermoChemCeaSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildQuantumBioV4PEScene(const QuantumDftPhononBioSolver& sim);
void syncQuantumBioV4PEScene(GenericNodeBlockPeScene& pe_scene, const QuantumDftPhononBioSolver& sim);

// --- Scene 63: Multi-Type 3D Bridge 3.0 (1:1 Metric River Gorge, Reflective Water, Profiled I-Beams, 3D Convoys) ---
struct BridgeMechanicsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> member_group;
  std::vector<std::shared_ptr<fs::Mesh>> member_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> deck_slab_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> deck_chunk_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> ripple_meshes;
  std::shared_ptr<fs::Mesh> whip_cable_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> beacon_meshes;
  std::vector<int> beacon_node_indices;
  std::vector<std::shared_ptr<fs::Mesh>> joint_gusset_meshes;
  std::vector<std::shared_ptr<fs::Group>> vehicle_groups;
  int built_vehicle_kind = -1;
  std::shared_ptr<fs::Group> cargo_barge_group;
  std::vector<std::shared_ptr<fs::Mesh>> debris_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> floe_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> moment_bars;
  std::shared_ptr<fs::Points> splash_cloud;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Mesh> water_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] BridgeMechanicsPeScene buildBridgeMechanics3DPEScene(const BridgeMechanics3DSolver& sim);
void syncBridgeMechanics3DPEScene(
    BridgeMechanicsPeScene& pe_scene,
    const BridgeMechanics3DSolver& sim,
    bool show_moment_diagram = false);

// --- Material Simulator 6.0 3D Scenes (Scenes 64..68 -> 69 total PE 3D scenes!) ---
[[nodiscard]] GenericNodeBlockPeScene buildPowertrainCutawayPEScene(const PowertrainCutaway3DSolver& sim);
void syncPowertrainCutawayPEScene(GenericNodeBlockPeScene& pe_scene, const PowertrainCutaway3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildCncVoxelChipPEScene(const CncVoxelChip3DSolver& sim);
void syncCncVoxelChipPEScene(GenericNodeBlockPeScene& pe_scene, const CncVoxelChip3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildArmorRangeCutawayPEScene(const ArmorRange3DBuilder& sim);
void syncArmorRangeCutawayPEScene(GenericNodeBlockPeScene& pe_scene, const ArmorRange3DBuilder& sim);

[[nodiscard]] GenericNodeBlockPeScene buildVirtualMaterialLabPEScene(const VirtualMaterialLabSolver& sim);
void syncVirtualMaterialLabPEScene(GenericNodeBlockPeScene& pe_scene, const VirtualMaterialLabSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildInteractiveCrtV5PEScene(const InteractiveCrtV5Solver& sim);
void syncInteractiveCrtV5PEScene(GenericNodeBlockPeScene& pe_scene, const InteractiveCrtV5Solver& sim);

// --- Material Simulator 7.0 3D Scenes (Scenes 69..77 -> 78 total live PE 3D scenes!) ---
[[nodiscard]] GenericNodeBlockPeScene buildCadDropFracturePEScene(const CadDropFracture3DSolver& sim);
void syncCadDropFracturePEScene(GenericNodeBlockPeScene& pe_scene, const CadDropFracture3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildBuildingIzbaCollapsePEScene(const BuildingIzbaCollapse3DSolver& sim);
void syncBuildingIzbaCollapsePEScene(GenericNodeBlockPeScene& pe_scene, const BuildingIzbaCollapse3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildHydraulicPressCrashPEScene(const HydraulicPressCrash3DSolver& sim);
void syncHydraulicPressCrashPEScene(GenericNodeBlockPeScene& pe_scene, const HydraulicPressCrash3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildTankXrayBallisticsPEScene(const TankXrayBallistics3DSolver& sim);
void syncTankXrayBallisticsPEScene(GenericNodeBlockPeScene& pe_scene, const TankXrayBallistics3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildAsphaltFrostConvoyPEScene(const AsphaltFrostConvoy3DSolver& sim);
void syncAsphaltFrostConvoyPEScene(GenericNodeBlockPeScene& pe_scene, const AsphaltFrostConvoy3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildSoftFiberRopePaperPEScene(const SoftFiberRopePaper3DSolver& sim);
void syncSoftFiberRopePaperPEScene(GenericNodeBlockPeScene& pe_scene, const SoftFiberRopePaper3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildEmLaserQuantumPEScene(const EmLaserQuantum3DSolver& sim);
void syncEmLaserQuantumPEScene(GenericNodeBlockPeScene& pe_scene, const EmLaserQuantum3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildAdaptiveExactComparePEScene(const AdaptiveExactCompareSolver& sim);
void syncAdaptiveExactComparePEScene(GenericNodeBlockPeScene& pe_scene, const AdaptiveExactCompareSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildDriveSimMapEditorPEScene(const DriveSimMapEditorBridge& sim);
void syncDriveSimMapEditorPEScene(GenericNodeBlockPeScene& pe_scene, const DriveSimMapEditorBridge& sim);

// --- Material Simulator 8.0 3D Scenes (Scenes 78..85 -> 86 total live PE 3D scenes!) ---
[[nodiscard]] GenericNodeBlockPeScene buildSparseFemModal3DPEScene(const SparseFemModal3DSolver& sim);
void syncSparseFemModal3DPEScene(GenericNodeBlockPeScene& pe_scene, const SparseFemModal3DSolver& sim, double modal_phase);

[[nodiscard]] GenericNodeBlockPeScene buildUnifiedDestruction3DPEScene(const UnifiedDestructionSandbox3DSolver& sim);
void syncUnifiedDestruction3DPEScene(GenericNodeBlockPeScene& pe_scene, const UnifiedDestructionSandbox3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildStructuralCodeCheckPEScene(const StructuralCodeCheckCad3DSolver& sim);
void syncStructuralCodeCheckPEScene(GenericNodeBlockPeScene& pe_scene, const StructuralCodeCheckCad3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildVehicleChassisFatiguePEScene(const VehicleChassisFatigue3DSolver& sim);
void syncVehicleChassisFatiguePEScene(GenericNodeBlockPeScene& pe_scene, const VehicleChassisFatigue3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildMegastructuresGeomechPEScene(const MegastructuresGeomech3DSolver& sim);
void syncMegastructuresGeomechPEScene(GenericNodeBlockPeScene& pe_scene, const MegastructuresGeomech3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildNavalAerospaceExtremePEScene(const NavalAerospaceExtreme3DSolver& sim);
void syncNavalAerospaceExtremePEScene(GenericNodeBlockPeScene& pe_scene, const NavalAerospaceExtreme3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildQuantumTdseFdtdBatteryPEScene(const QuantumTdseFdtdBattery3DSolver& sim);
void syncQuantumTdseFdtdBatteryPEScene(GenericNodeBlockPeScene& pe_scene, const QuantumTdseFdtdBattery3DSolver& sim);

[[nodiscard]] GenericNodeBlockPeScene buildLabCurveFittingPEScene(const LabCurveFittingStudioSolver& sim);
void syncLabCurveFittingPEScene(GenericNodeBlockPeScene& pe_scene, const LabCurveFittingStudioSolver& sim);

// --- Material Simulator 8.5 / Tube & DriveSim Roadside Destruction 3D Scenes (Scenes 86..87 -> 88 Live PE 3D Scenes!) ---
struct MetalTubePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> tube_shell_mesh;
  std::shared_ptr<fs::Mesh> base_clamp_mesh;
  std::shared_ptr<fs::Mesh> actuator_mesh;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] MetalTubePeScene buildMetalTubeShell3DPEScene(const MetalTubeShell3DSolver& sim);
void syncMetalTubeShell3DPEScene(MetalTubePeScene& pe_scene, const MetalTubeShell3DSolver& sim);

struct DriveSimRoadsidePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> pole_shell_mesh;
  std::shared_ptr<fs::Mesh> foundation_mesh;
  std::shared_ptr<fs::Group> vehicle_group;
  std::vector<std::shared_ptr<fs::Mesh>> attachment_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] DriveSimRoadsidePeScene buildDriveSimRoadsideImpactPEScene(const DriveSimRoadsideImpact3DSolver& sim);
void syncDriveSimRoadsideImpactPEScene(DriveSimRoadsidePeScene& pe_scene, const DriveSimRoadsideImpact3DSolver& sim);

// Scene 88: Full Procedural DriveSim Bus/Tram Transit Stop Destruction (1-to-1 stopmodels.cpp + carBody.cpp + Optical Glass 2.0!)
struct DriveSimTransitStopPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> world_root;
  std::shared_ptr<fs::Mesh> platform_mesh;
  std::shared_ptr<fs::Group> tactile_group;
  std::shared_ptr<fs::Group> street_3d_group;
  std::shared_ptr<fs::Group> stop_lamp_group;
  std::vector<std::shared_ptr<fs::Mesh>> column_shell_meshes;
  std::vector<std::shared_ptr<fs::Group>> baseplate_debris_groups;
  std::shared_ptr<fs::Group> roof_group;
  std::shared_ptr<fs::Mesh> roof_frame_mesh;
  std::shared_ptr<fs::Mesh> roof_glass_mesh;
  std::shared_ptr<fs::LineSegments> roof_crack_lines;
  std::shared_ptr<fs::Mesh> optical_glass_mesh;
  std::shared_ptr<fs::LineSegments> glass_crack_lines;
  std::shared_ptr<fs::Points> glass_spall_points;
  std::shared_ptr<fs::Group> citylight_group;
  std::shared_ptr<fs::Group> zeichen224_group;
  std::shared_ptr<fs::Group> timetable_group;
  std::shared_ptr<fs::Group> dfi_board_group;
  std::shared_ptr<fs::Group> litter_bin_group;
  std::vector<std::shared_ptr<fs::Mesh>> bench_slat_meshes;
  // Authentic DriveSim lofted 3D car shell (`carBody.cpp`) with live front V-crumple deformation!
  std::shared_ptr<fs::Group> vehicle_group;
  std::shared_ptr<fs::Mesh> vehicle_body_mesh;
  std::shared_ptr<fs::Mesh> vehicle_glass_mesh;
  std::shared_ptr<fs::Mesh> vehicle_bumper_mesh;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Points> steam_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] DriveSimTransitStopPeScene buildDriveSimTransitStopPEScene(const DriveSimTransitStop3DSolver& sim);
void syncDriveSimTransitStopPEScene(DriveSimTransitStopPeScene& pe_scene, const DriveSimTransitStop3DSolver& sim);

// Scene 89: Realistic Multi-Type Polygonal Glass Fracture & Crack Propagation (90 Total Live PE 3D Scenes!)
struct GlassFracturePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> frame_group;
  std::shared_ptr<fs::Mesh> backdrop_wall;
  std::shared_ptr<fs::Mesh> glass_prism_mesh;
  std::shared_ptr<fs::Mesh> pvb_membrane_mesh;
  std::shared_ptr<fs::LineSegments> crack_lines;
  std::shared_ptr<fs::Points> spall_points;
  std::shared_ptr<fs::Group> impactor_group;
  std::shared_ptr<fs::Mesh> impactor_mesh;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] GlassFracturePeScene buildGlassFracture3DPEScene(const GlassFracture3DSolver& sim);
void syncGlassFracture3DPEScene(GlassFracturePeScene& pe_scene, const GlassFracture3DSolver& sim);

// Scene 90: SOTA 9.0 500-Ton Industrial Hydraulic Press & Multi-Material Progressive Fracture Lab (91 Total PE 3D Scenes!)
struct HydraulicPressSota9PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> press_frame_group;
  std::shared_ptr<fs::Group> ram_group;
  std::shared_ptr<fs::Mesh> gauge_fill_mesh;
  std::shared_ptr<fs::Mesh> specimen_mesh;
  std::shared_ptr<fs::Mesh> optical_glass_mesh;
  std::shared_ptr<fs::LineSegments> glass_crack_lines;
  std::shared_ptr<fs::Points> glass_spall_points;
  std::vector<std::shared_ptr<fs::Mesh>> fragment_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] HydraulicPressSota9PeScene buildHydraulicPressSota9PEScene(const HydraulicPressSota9Solver& sim);
void syncHydraulicPressSota9PEScene(HydraulicPressSota9PeScene& pe_scene, const HydraulicPressSota9Solver& sim);

// Scene 91: Museum-Scale Renault FT-17 (alexeyw/renault-ft-by-code No. 73523) 3D Armor & Ballistics 6.5
struct RenaultFtBallistics5PeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> tracks_group;
  std::shared_ptr<fs::Group> hull_group;
  std::shared_ptr<fs::Group> interior_group;
  std::shared_ptr<fs::Group> turret_group;
  std::shared_ptr<fs::Mesh> ammo_rack_mesh;
  std::shared_ptr<fs::Mesh> deformed_plate_mesh;
  std::shared_ptr<fs::Mesh> exit_plate_mesh;
  std::shared_ptr<fs::Mesh> scorch_turret_ring;
  std::shared_ptr<fs::Mesh> shell_mesh;
  std::shared_ptr<fs::Mesh> tracer_beam_mesh;
  std::shared_ptr<fs::Mesh> impact_flash_mesh;
  std::shared_ptr<fs::Mesh> spark_ribbons_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> hull_shell_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> fragment_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Points> cookoff_plume;
  std::shared_ptr<fs::Points> smoke_plume;
  std::shared_ptr<fs::Points> shock_dust_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] RenaultFtBallistics5PeScene buildRenaultFtBallistics5PEScene(const RenaultFtBallistics5Solver& sim);
void syncRenaultFtBallistics5PEScene(RenaultFtBallistics5PeScene& pe_scene, const RenaultFtBallistics5Solver& sim);

// Scene 92: Brick-by-Brick & 9-Story Precast Large-Panel High-Rise 3D Collapse, Shattering Glass & Rebar 4.0
struct StructuralCollapseRebarPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> structure_group;
  std::vector<std::shared_ptr<fs::Mesh>> block_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> window_backing_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> window_pane_meshes;
  std::vector<std::shared_ptr<fs::Group>> window_frame_groups;
  std::vector<std::shared_ptr<fs::Mesh>> glass_shard_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> rubble_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> fractured_piece_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> ground_fallout_decals;
  std::vector<std::shared_ptr<fs::Mesh>> flank_scorch_decals;
  fs::ShaderPatchPtr concrete_intact_pbr_patch;
  fs::ShaderPatchPtr concrete_cracked_pbr_patch;
  std::shared_ptr<fs::Mesh> blast_flash_mesh;
  std::shared_ptr<fs::Mesh> rebar_mesh;
  std::shared_ptr<fs::Points> dust_cloud;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] StructuralCollapseRebarPeScene buildStructuralCollapseRebarPEScene(const StructuralCollapseRebar3DSolver& sim);
void syncStructuralCollapseRebarPEScene(StructuralCollapseRebarPeScene& pe_scene, const StructuralCollapseRebar3DSolver& sim);

// Scene 93: DriveSim High+ Trees (Poly Haven CC0 GLBs) vs Supersonic Friedlander Blast Wave & Mach Stem!
bool registerDriveSimTreeGlb(int species_kind, const std::uint8_t* bytes, std::size_t size);
[[nodiscard]] int driveSimTreeGlbLoadedMask();

struct TreeBlastRenderUnit {
  std::shared_ptr<fs::Group> root_group;
  std::shared_ptr<fs::Group> upper_group;       // 6-DOF flying upper crown active when SnappedMidTrunk!
  std::shared_ptr<fs::Mesh> splinter_stump;     // Jagged pale-wood fracture cone revealed on trunk snap
  std::shared_ptr<fs::Mesh> root_ball_mesh;     // Upturned soil + root-plate disk revealed on uprooting
  std::vector<DriveSimBlastTreePatchHandles> lower_handles;
  std::vector<DriveSimBlastTreePatchHandles> upper_handles;
  double model_min_y = 0.0;
  double model_height = 5.0;
  double model_cx = 0.0;
  double model_cz = 0.0;
  double scale_factor = 1.0;
};

struct TornBranchRenderUnit {
  std::shared_ptr<fs::Group> group;
  std::vector<std::shared_ptr<fs::Mesh>> foliage_cards;
};

struct TreeBlastWavePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> trees_group;
  std::shared_ptr<fs::Mesh> ground_mesh;
  std::shared_ptr<fs::Mesh> scorch_crater_mesh;
  std::shared_ptr<fs::Mesh> shockwave_shell_mesh;
  fs::UniformPtr shockwave_intensity;
  std::shared_ptr<fs::Mesh> fireball_core_mesh;
  fs::UniformPtr fireball_time;
  fs::UniformPtr fireball_heat;
  std::shared_ptr<fs::Mesh> fireball_halo_mesh;
  std::vector<TreeBlastRenderUnit> tree_units;
  std::vector<TornBranchRenderUnit> torn_branch_units;
  std::vector<std::shared_ptr<fs::Mesh>> leaf_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> splinter_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> bark_shard_meshes;
  std::shared_ptr<fs::Points> dust_smoke_cloud;
  std::shared_ptr<fs::Points> ember_cloud;
  int built_glb_mask = 0;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] TreeBlastWavePeScene buildTreeBlastWave3DPEScene(const TreeBlastWave3DSolver& sim);
void syncTreeBlastWave3DPEScene(TreeBlastWavePeScene& pe_scene, const TreeBlastWave3DSolver& sim);

/// Scene 94 (Tab #50): Complex Industrial & Residential Quarter vs Large East-to-West Blast Wave 2.0!
struct UrbanBlastWavePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> hall_frame_group;
  std::shared_ptr<fs::Group> tank_car_group;
  std::shared_ptr<fs::Group> trees_group;
  std::shared_ptr<fs::Mesh> east_mach_wall_mesh;
  fs::UniformPtr mach_wall_time;
  fs::UniformPtr mach_wall_intensity;
  std::shared_ptr<fs::Mesh> east_horizon_glow_mesh;
  fs::UniformPtr horizon_glow_time;
  fs::UniformPtr horizon_glow_heat;
  std::vector<std::shared_ptr<fs::Mesh>> panel_meshes;
  std::vector<std::shared_ptr<fs::Group>> masonry_groups;
  std::vector<std::shared_ptr<fs::Mesh>> window_meshes;
  std::vector<std::shared_ptr<fs::Group>> silo_groups;
  std::vector<std::shared_ptr<fs::Group>> pole_groups;
  std::vector<TreeBlastRenderUnit> tree_units;
  std::vector<TornBranchRenderUnit> torn_branch_units;
  std::vector<std::shared_ptr<fs::Mesh>> leaf_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> splinter_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> bark_shard_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> glass_shard_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> brick_debris_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> concrete_debris_meshes;
  std::shared_ptr<fs::Points> dust_cloud;
  std::shared_ptr<fs::Points> spark_cloud;
  int built_glb_mask = 0;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] UrbanBlastWavePeScene buildUrbanBlastWave3DPEScene(const UrbanBlastWave3DSolver& sim);
void syncUrbanBlastWave3DPEScene(UrbanBlastWavePeScene& pe_scene, const UrbanBlastWave3DSolver& sim);
void setUrbanBlastCameraView(UrbanBlastWavePeScene& pe_scene, int view_idx);

/// Scene 95 (Tab #51): Powerful Underground Explosion 3D Geological Cutaway, Crater & Subsidence Sinkhole!
struct UndergroundBlastPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> rear_terrain_mesh;
  std::shared_ptr<fs::Mesh> front_terrain_mesh;
  std::shared_ptr<fs::Mesh> cutaway_wall_mesh;
  std::shared_ptr<fs::Group> cutaway_backing_group;
  std::shared_ptr<fs::Mesh> borehole_shaft_mesh;
  std::shared_ptr<fs::Mesh> cavity_core_mesh;
  fs::UniformPtr cavity_time;
  fs::UniformPtr cavity_heat;
  std::vector<std::shared_ptr<fs::Mesh>> block_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> factory_meshes;
  std::vector<std::shared_ptr<fs::Group>> struct_groups;
  std::shared_ptr<fs::Group> trees_group;
  std::vector<TreeBlastRenderUnit> tree_units;
  std::vector<std::shared_ptr<fs::Mesh>> chip_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> leaf_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> splinter_meshes;
  std::shared_ptr<fs::Points> dust_cloud;
  std::shared_ptr<fs::Points> ember_cloud;
  bool cutaway_enabled = true;
  int view_mode = 0;  // 0=Geological Cutaway + Surface, 1=Full 360 Surface Crater, 2=Underground Cavity Close-Up
  int built_glb_mask = 0;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] UndergroundBlastPeScene buildUndergroundBlast3DPEScene(const UndergroundBlast3DSolver& sim);
void syncUndergroundBlast3DPEScene(UndergroundBlastPeScene& pe_scene, const UndergroundBlast3DSolver& sim);
void setUndergroundBlastCameraView(UndergroundBlastPeScene& pe_scene, int view_idx);

/// Scene 96 (Tab #52): 1-Kilometer Earth Rift & Directional Mega-Blast 3D (Row-Charge Canal / Tectonic Fault / Shaped Wedge / Karst)!
struct KilometerRiftPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> rear_terrain_mesh;
  std::shared_ptr<fs::Mesh> front_terrain_mesh;
  std::shared_ptr<fs::Mesh> cutaway_wall_mesh;
  std::shared_ptr<fs::Group> skirt_group;
  std::vector<std::shared_ptr<fs::Mesh>> cavity_meshes;
  std::vector<fs::UniformPtr> cavity_times;
  std::vector<fs::UniformPtr> cavity_heats;
  std::vector<std::shared_ptr<fs::Mesh>> body_meshes;
  std::shared_ptr<fs::Group> trees_group;
  std::vector<TreeBlastRenderUnit> tree_units;
  std::shared_ptr<fs::Points> dust_cloud;
  std::shared_ptr<fs::Points> fire_cloud;
  bool cutaway_enabled = false;
  int view_mode = 0;  // 0=Aerial 1.2km Overview, 1=Longitudinal 1km Geological Cutaway, 2=Bridge & Pipeline Close-Up, 3=Rim-to-Rim 1km Vista
  int built_glb_mask = 0;
  std::shared_ptr<fs::Camera> camera;
};

[[nodiscard]] KilometerRiftPeScene buildKilometerRift3DPEScene(const KilometerRift3DSolver& sim);
void syncKilometerRift3DPEScene(KilometerRiftPeScene& pe_scene, const KilometerRift3DSolver& sim);
void setKilometerRiftCameraView(KilometerRiftPeScene& pe_scene, int view_idx);

/// Scene 97: Deep 3D Microsecond Armor Penetration & Multi-Layer Composite Cutaway Lab.
struct DeepArmorPenetrationPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::vector<std::shared_ptr<fs::Mesh>> layer_meshes;
  std::shared_ptr<fs::Mesh> ceramic_cone_mesh;
  std::shared_ptr<fs::Group> clamp_group;
  std::shared_ptr<fs::Group> witness_group;
  std::vector<std::shared_ptr<fs::Mesh>> witness_mark_meshes;
  std::shared_ptr<fs::Group> proj_group;
  std::shared_ptr<fs::Mesh> proj_body_mesh;
  std::shared_ptr<fs::Mesh> proj_nose_mesh;
  std::shared_ptr<fs::Mesh> proj_band_mesh;
  std::shared_ptr<fs::Group> proj_fins_group;
  std::shared_ptr<fs::Mesh> impact_flash_mesh;
  std::shared_ptr<fs::Mesh> aphe_flash_mesh;
  std::shared_ptr<fs::Mesh> shock_ring_mesh;
  std::shared_ptr<fs::Mesh> spall_cone_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> rivet_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> debris_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  bool cutaway_enabled = true;
  int view_mode = 0;  // 0=3/4 Cutaway Hero, 1=Side Cross-Section Elevation, 2=Behind-Armor Witness View, 3=Full 360 Exterior
};

[[nodiscard]] DeepArmorPenetrationPeScene buildDeepArmorPenetration3DPEScene(const DeepArmorPenetration3DSolver& sim);
void syncDeepArmorPenetration3DPEScene(DeepArmorPenetrationPeScene& pe_scene, const DeepArmorPenetration3DSolver& sim);
void setDeepArmorPenetrationCameraView(DeepArmorPenetrationPeScene& pe_scene, int view_idx);

/// Register a real DriveSim LOD1 GLB vehicle model (`0=passat3bg_lod1.glb`, `1=bus_citaro_lod1.glb`, `2=golf4_lod1.glb`).
bool registerDriveSimVehicleGlb(int vehicle_kind, const std::uint8_t* bytes, std::size_t size);
[[nodiscard]] int driveSimVehicleGlbLoadedMask() noexcept;

/// Deformable clone of a DriveSim vehicle GLB mesh supporting live bumper/hood plastic crumple!
struct DriveSimGlbCrumpleMesh {
  std::shared_ptr<fs::Mesh> mesh;
  std::vector<float> rest_pos;
  std::size_t applied_dents = 0;
};

/// Scene 98 (DriveSim 3.2.0 Core): ZOB Baunatal Umlaufsperre Tubular Railing + Destructible Canopy Pillar + Real DriveSim LOD1 GLB.
struct ZobBaunatalRailingPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> vehicle_group;
  std::shared_ptr<fs::Group> vehicle_glb_holder;
  std::shared_ptr<fs::Group> canopy_roof_group;
  std::shared_ptr<fs::Group> blue_sign_plate_group;
  std::shared_ptr<fs::Mesh> shelter_glass_mesh;
  std::vector<DriveSimGlbCrumpleMesh> vehicle_crumple_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> tube_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> collar_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> debris_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  int built_veh_glb_mask = 0;
  int built_veh_kind = -1;
  int view_mode = 0;  // 0=3/4 ZOB Platform Hero, 1=Close-Up Kink & Pillar Fracture, 2=Top-Down Plan, 3=Bus Apron Chase
};

[[nodiscard]] ZobBaunatalRailingPeScene buildZobBaunatalRailing3DPEScene(const ZobBaunatalRailing3DSolver& sim);
void syncZobBaunatalRailing3DPEScene(ZobBaunatalRailingPeScene& pe_scene, const ZobBaunatalRailing3DSolver& sim);
void setZobBaunatalRailingCameraView(ZobBaunatalRailingPeScene& pe_scene, int view_idx);

/// Scene 99 (Progressive Engine 0.3.0 Unified Core): Baunatal Proving Street Destructible World 3D!
struct DestructibleWorldPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> vehicle_group;
  std::shared_ptr<fs::Group> vehicle_glb_holder;
  std::vector<DriveSimGlbCrumpleMesh> vehicle_crumple_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> beam_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> collar_meshes;
  std::vector<std::shared_ptr<fs::Group>> attachment_groups;
  std::vector<std::shared_ptr<fs::Mesh>> glass_meshes;
  std::vector<std::shared_ptr<fs::Group>> branch_groups;
  std::shared_ptr<fs::Mesh> windshield_crack_mesh;
  fs::TexturePtr windshield_crack_tex;
  std::vector<std::shared_ptr<fs::Mesh>> vehicle_esg_cubes;
  pe::physics::VehicleGlassRig glass_rig;
  bool glass_ws_struck = false;
  bool glass_esg_struck = false;
  double last_glass_sync_t = -1.0;
  std::vector<std::shared_ptr<fs::Mesh>> debris_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  int built_veh_glb_mask = 0;
  int built_veh_kind = -1;
  int view_mode = 0;  // 0=Front-3/4 Boulevard Follow, 1=Close-Up Action, 2=Top-Down Spatial Grid, 3=Driver Chase
};

[[nodiscard]] DestructibleWorldPeScene buildDestructibleWorld3DPEScene(
    const pe::physics::BaunatalProvingStreet3DSolver& sim);
void syncDestructibleWorld3DPEScene(DestructibleWorldPeScene& pe_scene,
                                    const pe::physics::BaunatalProvingStreet3DSolver& sim);
void setDestructibleWorldCameraView(DestructibleWorldPeScene& pe_scene, int view_idx);

/// Scene 100 (Tab #56): 3D Pressurized Rail Tanker Rupture -- Fish-Mouth Plastic Petalling,
/// Coupled 3D FSI Liquid/Vapor Jet, Rocketing Torispherical End-Cap & Rising BLEVE Fireball!
struct TankBlevePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> tank_group;
  std::shared_ptr<fs::Mesh> shell_mesh;
  std::shared_ptr<fs::Group> right_dome_group;
  std::shared_ptr<fs::Group> ram_group;
  std::shared_ptr<fs::Mesh> fireball_core_mesh;
  fs::UniformPtr fireball_time;
  fs::UniformPtr fireball_heat;
  std::shared_ptr<fs::Mesh> fireball_stem_mesh;
  fs::UniformPtr stem_time;
  fs::UniformPtr stem_heat;
  std::shared_ptr<fs::Mesh> shock_mesh;
  fs::UniformPtr shockwave_intensity;
  std::shared_ptr<fs::Mesh> jet_stream_mesh;
  std::shared_ptr<fs::Mesh> spill_pool_mesh;
  std::shared_ptr<fs::Mesh> signal_glass_mesh;
  std::vector<std::shared_ptr<fs::Group>> pole_groups;
  std::vector<std::shared_ptr<fs::Mesh>> droplet_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> glass_shard_meshes;
  std::shared_ptr<fs::Points> vapor_fog_cloud;
  std::shared_ptr<fs::Points> soot_smoke_cloud;
  std::shared_ptr<fs::Points> fire_ember_cloud;
  std::shared_ptr<fs::Points> water_spray_cloud;
  int view_mode = 0;  // 0=3/4 Rail Yard Hero, 1=Close-Up Breach & Petals, 2=Wide Blast Corridor, 3=Low Trackside Dramatic
};

[[nodiscard]] TankBlevePeScene buildTankBleve3DPEScene(const PressurizedTankBleve3DSolver& sim);
void syncTankBleve3DPEScene(TankBlevePeScene& pe_scene, const PressurizedTankBleve3DSolver& sim);
void setTankBleveCameraView(TankBlevePeScene& pe_scene, int view_idx);

/// Scene 101 (Tab #57): 3D High-Speed Rail / Tram Consist Derailment --
/// Deformable S54 Vignoles Steel Rails, B70 Concrete Sleeper Shatter, Live Catenary Snap +
/// 18,000 K Electric Arc Flash, Articulated 3-Car Jackknifing & PE 0.3.0 PVB/ESG Glass Fracture!
struct RailDerailmentPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> rail_mesh;
  std::shared_ptr<fs::Mesh> wire_mesh;
  std::vector<std::shared_ptr<fs::Group>> car_groups;
  std::vector<std::shared_ptr<fs::Group>> car_side_windows;
  std::vector<std::shared_ptr<fs::Mesh>> bellows_meshes;
  std::shared_ptr<fs::Mesh> lead_ws_mesh;
  fs::TexturePtr lead_ws_tex;
  pe::physics::GlassFractureMesh lead_ws_fracture{pe::physics::GlassPaneConfig{}};
  bool lead_ws_struck = false;
  std::vector<std::shared_ptr<fs::Mesh>> sleeper_meshes;
  std::vector<std::shared_ptr<fs::Group>> mast_groups;
  std::shared_ptr<fs::Group> canopy_group;
  std::shared_ptr<fs::Group> canopy_glass_group;
  std::shared_ptr<fs::Mesh> signal_green_mesh;
  std::shared_ptr<fs::Mesh> signal_red_mesh;
  std::shared_ptr<fs::Mesh> arc_bolt_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> ballast_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> glass_meshes;
  std::shared_ptr<fs::Points> grind_spark_cloud;
  std::shared_ptr<fs::Points> arc_spark_cloud;
  std::shared_ptr<fs::Points> ballast_dust_cloud;
  int view_mode = 0;  // 0=3/4 Derailment Hero, 1=Close-Up Bogie/S54 Rail Buckle, 2=Aerial Jackknife Corridor, 3=Trackside Canopy/Arc
};

[[nodiscard]] RailDerailmentPeScene buildRailDerailment3DPEScene(const RailDerailment3DSolver& sim);
void syncRailDerailment3DPEScene(RailDerailmentPeScene& pe_scene, const RailDerailment3DSolver& sim);
void setRailDerailmentCameraView(RailDerailmentPeScene& pe_scene, int view_idx);

/// Scene 102 (Tab #58): 3D Ballistic Armor Regime Tester --
/// Ricochet Gouging / Plastic Bulge-Dent + Rear Spall / Direct Penetration Through-Bore & Witness Stack!
struct ArmorRegimeTesterPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> plate_pivot_group;
  std::shared_ptr<fs::Group> front_trunnion_group;
  std::shared_ptr<fs::Mesh> armor_plate_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> clamp_meshes;
  std::shared_ptr<fs::Group> proj_group;
  std::shared_ptr<fs::Mesh> plug_mesh;
  std::shared_ptr<fs::Mesh> in_beam_mesh;
  std::shared_ptr<fs::Mesh> exit_beam_mesh;
  std::shared_ptr<fs::Mesh> impact_flash_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> witness_hole_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> chunk_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Points> smoke_cloud;
  int view_mode = 0;  // 0=3/4 Proving-Ground Hero, 1=Rear Bulge/Exit Petals, 2=Pure Side Profile, 3=Front Crater/Gouge Close-Up, 4=Metallurgical Cross-Section Cutaway Macro
};

[[nodiscard]] ArmorRegimeTesterPeScene buildArmorRegimeTester3DPEScene(const ArmorRegimeTester3DSolver& sim);
void syncArmorRegimeTester3DPEScene(ArmorRegimeTesterPeScene& pe_scene, const ArmorRegimeTester3DSolver& sim);
void setArmorRegimeTesterCameraView(ArmorRegimeTesterPeScene& pe_scene, int view_idx);

/// Scene 103 (Tab #59): 3D Shaped-Charge (HEAT) / EFP Liner Collapse, Jet Particulation,
/// Physical ERA Flyer-Plate Slicing & Multi-Layer Composite Armor (Chobham / NERA / Spaced)!
struct ShapedChargeEraPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> warhead_mesh;
  std::shared_ptr<fs::Group> precursor_group;
  std::shared_ptr<fs::Group> armor_pivot_group;
  std::shared_ptr<fs::Mesh> main_armor_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> clamp_meshes;
  std::shared_ptr<fs::Group> front_trunnion_group;

  // Front multi-layer protection array meshes (ERA Kontakt-5 / Chobham Ceramic / NERA / Spaced Screen)
  std::shared_ptr<fs::Group> era_group;
  std::shared_ptr<fs::Mesh> era_front_flyer;
  std::shared_ptr<fs::Mesh> era_he_layer;
  std::shared_ptr<fs::Mesh> era_rear_flyer;
  std::shared_ptr<fs::Group> chobham_group;
  std::shared_ptr<fs::Mesh> chobham_bore_mesh;
  std::shared_ptr<fs::Group> nera_group;
  std::vector<std::shared_ptr<fs::Mesh>> nera_front_plates;
  std::vector<std::shared_ptr<fs::Mesh>> nera_rear_plates;
  std::shared_ptr<fs::Group> spaced_group;
  std::shared_ptr<fs::Mesh> spaced_bore_mesh;

  // Live 3D jet segments (up to 40: 32 HEAT + 6 tandem precursor + EFP body), slow copper slug & axis laser
  std::vector<std::shared_ptr<fs::Mesh>> segment_meshes;
  std::shared_ptr<fs::Mesh> slug_mesh;
  std::shared_ptr<fs::Mesh> axis_laser_mesh;
  std::shared_ptr<fs::Mesh> era_flash_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> chunk_meshes;
  std::shared_ptr<fs::Points> spark_cloud;
  std::shared_ptr<fs::Points> smoke_cloud;
  int view_mode = 0;  // 0=Full 3/4 Cutaway Hero, 1=Liner Collapse Macro, 2=ERA/Composite Slicing Macro, 3=Cavity & Behind-Armor Macro, 4=Pure Side X-Ray Profile
};

[[nodiscard]] ShapedChargeEraPeScene buildShapedChargeEra3DPEScene(const ShapedChargeEra3DSolver& sim);
void syncShapedChargeEra3DPEScene(ShapedChargeEraPeScene& pe_scene, const ShapedChargeEra3DSolver& sim);
void setShapedChargeEraCameraView(ShapedChargeEraPeScene& pe_scene, int view_idx);

/// Scene 104 (Tab #60): 3D Ballistic Rubber & Composite Spall Liner --
/// Live 40x40 Mooney-Rivlin Membrane Catching 80 Armor Spall Fragments & Protecting 3 Crew Stations!
struct SpallLinerRubberPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> armor_bulkhead_mesh;
  std::shared_ptr<fs::Mesh> rubber_liner_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> mounting_bolts;
  std::vector<std::shared_ptr<fs::Mesh>> frag_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> crew_torso_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> crew_head_meshes;
  std::shared_ptr<fs::Mesh> crew_witness_wall;
  int view_mode = 0;  // 0=3/4 Crew Bay Hero, 1=Rubber Liner Pocket Macro, 2=Side Cone-Narrowing Profile, 3=Crew POV
};

[[nodiscard]] SpallLinerRubberPeScene buildSpallLinerRubber3DPEScene(const SpallLinerRubber3DSolver& sim);
void syncSpallLinerRubber3DPEScene(SpallLinerRubberPeScene& pe_scene, const SpallLinerRubber3DSolver& sim);
void setSpallLinerRubberCameraView(SpallLinerRubberPeScene& pe_scene, int view_idx);

/// Scene 105 (Tab #61): 3D Hydrodynamic Ram (HRAM), Rayleigh-Plesset Cavitation Collapse
/// & Self-Sealing Elastomer Fuel Tank!
struct HydrodynamicRamPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> front_wall_mesh;
  std::shared_ptr<fs::Mesh> rear_wall_mesh;
  std::shared_ptr<fs::Mesh> fluid_volume_mesh;
  std::shared_ptr<fs::Mesh> cavity_mesh;
  std::shared_ptr<fs::Mesh> shock_sphere_mesh;
  std::shared_ptr<fs::Mesh> foam_baffle_mesh;
  std::shared_ptr<fs::Mesh> proj_mesh;
  std::shared_ptr<fs::Mesh> front_seal_ring;
  std::shared_ptr<fs::Mesh> rear_seal_ring;
  std::vector<std::shared_ptr<fs::Mesh>> droplet_meshes;
  int view_mode = 0;  // 0=3/4 Cutaway Hero, 1=Cavity & Wake Macro, 2=Rear Blowout / Seal Macro, 3=Side X-Ray Profile
};

[[nodiscard]] HydrodynamicRamPeScene buildHydrodynamicRam3DPEScene(const HydrodynamicRam3DSolver& sim);
void syncHydrodynamicRam3DPEScene(HydrodynamicRamPeScene& pe_scene, const HydrodynamicRam3DSolver& sim);
void setHydrodynamicRamCameraView(HydrodynamicRamPeScene& pe_scene, int view_idx);

/// Scene 106 (Tab #62): 3D Thermodynamics, Thermal Protection Materials (TPS Ablation /
/// Aerogel / Steel Burn-Through) & Brittle Thermal Shock Fracture!
struct ThermalAblationShockPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> slab_mesh;
  std::shared_ptr<fs::Mesh> jet_cone_mesh;
  std::shared_ptr<fs::Mesh> nozzle_mesh;
  std::shared_ptr<fs::Mesh> hull_backplate_mesh;
  std::shared_ptr<fs::LineSegments> crack_lines;
  std::vector<std::shared_ptr<fs::Mesh>> particle_meshes;
  int view_mode = 0;  // 0=3/4 Thermal Cutaway Hero, 1=Crater & Plasma Macro, 2=Pure Side Isotherm Profile, 3=Top Thermal-Shock View
};

[[nodiscard]] ThermalAblationShockPeScene buildThermalAblationShock3DPEScene(const ThermalAblationShock3DSolver& sim);
void syncThermalAblationShock3DPEScene(ThermalAblationShockPeScene& pe_scene, const ThermalAblationShock3DSolver& sim);
void setThermalAblationShockCameraView(ThermalAblationShockPeScene& pe_scene, int view_idx);

/// Scene 107 (Tab #63): 3D Granular Media (Drucker-Prager Dry Sand, Military Sandbags,
/// Wet Cohesive Clay & Gravel Berm) -- Cratering, Avalanche & Ballistic Arrest!
struct GranularSandbagsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> bed_mesh;
  std::shared_ptr<fs::Mesh> impactor_mesh;
  std::shared_ptr<fs::Mesh> witness_panel_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> sandbag_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> grain_meshes;
  int view_mode = 0;  // 0=3/4 Granular Pit Hero, 1=Crater Rim & Avalanche Macro, 2=Sandbag Wall Front-3/4, 3=Top Crater Plan View
};

[[nodiscard]] GranularSandbagsPeScene buildGranularSandbags3DPEScene(const GranularSandbags3DSolver& sim);
void syncGranularSandbags3DPEScene(GranularSandbagsPeScene& pe_scene, const GranularSandbags3DSolver& sim);
void setGranularSandbagsCameraView(GranularSandbagsPeScene& pe_scene, int view_idx);

/// Scene 108 (Tab #64): 3D Mid-Air Bullet-on-Bullet Collision (1,000,000 FPS Macro Lab) --
/// Live Taylor Mushrooming, Crimean Lead Fusion Welding, 360 deg Splash Corona & Grazing Spin!
struct BulletCollisionPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> left_bullet_mesh;
  std::shared_ptr<fs::Mesh> right_bullet_mesh;
  std::shared_ptr<fs::Mesh> left_mach_cone;
  std::shared_ptr<fs::Mesh> right_mach_cone;
  std::shared_ptr<fs::Mesh> corona_disk_mesh;
  std::shared_ptr<fs::Mesh> shock_ring_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> splash_meshes;
  int view_mode = 0;  // 0=Macro 3/4 Hero, 1=Weld/Seam Ultra-Macro, 2=Side Ballistic Profile, 3=Axial Corona View
};

[[nodiscard]] BulletCollisionPeScene buildBulletCollision3DPEScene(const BulletCollision3DSolver& sim);
void syncBulletCollision3DPEScene(BulletCollisionPeScene& pe_scene, const BulletCollision3DSolver& sim);
void setBulletCollisionCameraView(BulletCollisionPeScene& pe_scene, int view_idx);

/// Scene 109 (Tab #65): 3D Acoustic Chladni Sand Plate & Cymatics (60 FPS Real-Time) --
/// Smooth Polar/Square Flexing Kirchhoff-Love Plate + 10,000 Hardware-Instanced 3D Polyhedral Quartz Crystals
/// + 30,000 Ultra-Fine Silica Micro-Grains (40,000 Total!) + 2048px Soft PCF Shadows + Live 7-Segment OLED!
struct ChladniCymaticsPeScene {
  static constexpr int kHeroCrystalCount = 10000;
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> plate_mesh;
  std::shared_ptr<fs::Mesh> air_wave_mesh;
  std::shared_ptr<fs::Mesh> center_nut_mesh;
  std::shared_ptr<fs::InstancedMesh> hero_quartz_crystals;  // 10,000 real 3D faceted tumbling quartz crystals casting shadows!
  std::shared_ptr<fs::Points> sand_points;                  // 30,000 DPI-scaled fine silica micro-grains in 1 GPU draw call!
  fs::TexturePtr oled_tex;                                  // Dynamic 256x96 7-segment cyan OLED frequency + sine-wave screen!
  double last_oled_freq_hz = -1.0;
  double last_oled_accel_g = -1.0;
  int built_plate_kind = -1;
  int view_mode = 0;  // 0=3/4 Acoustic Bench Hero, 1=Top-Down Overhead Cymatics, 2=Low Grazing Grain-Hop Macro, 3=Side Flex Profile
};

[[nodiscard]] ChladniCymaticsPeScene buildChladniCymatics3DPEScene(const ChladniCymatics3DSolver& sim);
void syncChladniCymatics3DPEScene(ChladniCymaticsPeScene& pe_scene, const ChladniCymatics3DSolver& sim);
void setChladniCymaticsCameraView(ChladniCymaticsPeScene& pe_scene, int view_idx);

/// Scene 110 (Tab #66): IPC Interpenetration-Free Barrier Contact & Coulomb Stick-Slip Friction Engine --
/// Precision Industrial Metrology Rig with 1000:1 Anvil Stack, Hydraulic Self-Fold Vise, Stick-Slip Arch & 64-Block Rubble!
struct IpcContactPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::vector<std::shared_ptr<fs::Mesh>> body_meshes;
  std::shared_ptr<fs::Mesh> vise_leadscrew_mesh;
  std::shared_ptr<fs::LineSegments> contact_force_lines;
  int built_scenario = -1;
  int view_mode = 0;  // 0=3/4 Metrology Hero, 1=Close-Up Gap Macro, 2=Front Elevation, 3=Overhead Plan
};

[[nodiscard]] IpcContactPeScene buildIpcContact3DPEScene(const IpcContactBarrier3DSolver& sim);
void syncIpcContact3DPEScene(IpcContactPeScene& pe_scene, const IpcContactBarrier3DSolver& sim);
void setIpcContactCameraView(IpcContactPeScene& pe_scene, int view_idx);

/// Scene 111 (Tab #67): Surface Tension, Worthington Splash Crown, Lotus vs Glass Wetting,
/// Non-Newtonian DST Oobleck & Arrhenius Honey Coiling + 4-Pass QuasiRay++ Photon Caustics!
struct SurfaceFluidPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> glass_tank_group;
  std::shared_ptr<fs::Group> lotus_glass_group;
  std::shared_ptr<fs::Group> honey_rig_group;
  std::shared_ptr<fs::Mesh> fluid_surface_mesh;
  std::shared_ptr<fs::Mesh> caustic_floor_mesh;
  std::shared_ptr<fs::Mesh> honey_ribbon_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> droplet_meshes;
  std::shared_ptr<fs::Mesh> steel_ball_mesh;
  int built_scenario = -1;
  int view_mode = 0;  // 0=3/4 Studio Hero, 1=Crown/Jet Macro, 2=Top-Down Caustics, 3=Side Profile
};

[[nodiscard]] SurfaceFluidPeScene buildSurfaceFluid3DPEScene(const SurfaceTensionOobleck3DSolver& sim);
void syncSurfaceFluid3DPEScene(SurfaceFluidPeScene& pe_scene, const SurfaceTensionOobleck3DSolver& sim);
void setSurfaceFluidCameraView(SurfaceFluidPeScene& pe_scene, int view_idx);

/// Scene 112 (Tab #68): 3D PC Case Airflow & Thermal Cooling CFD Lab --
/// Detailed ATX Mid-Tower Chassis, Dual-Tower CPU Cooler, Triple-Fan Flagship GPU,
/// 6 Spinning Color-Coded Case Fans, 1,600 Thermal Air Tracers, 3D Streamlines & Mid-Plane Heatmap!
struct PcAirflowPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> side_glass_mesh;
  std::shared_ptr<fs::Mesh> front_panel_mesh;
  std::shared_ptr<fs::Mesh> front_glass_mesh;
  std::shared_ptr<fs::Mesh> cpu_glow_mesh;
  std::shared_ptr<fs::Mesh> gpu_glow_mesh;
  std::shared_ptr<fs::Mesh> vrm_glow_mesh;
  std::shared_ptr<fs::Mesh> nvme_glow_mesh;
  std::vector<std::shared_ptr<fs::Group>> fan_groups;
  std::vector<std::shared_ptr<fs::Group>> fan_rotors;
  std::vector<std::shared_ptr<fs::Mesh>> fan_ring_meshes;
  std::vector<std::shared_ptr<fs::Group>> gpu_fan_rotors;
  std::shared_ptr<fs::Mesh> thermal_slice_mesh;
  std::shared_ptr<fs::LineSegments> streamline_lines;
  std::shared_ptr<fs::Points> tracer_points;
  int view_mode = 0;  // 0=Left Side 3/4 Glass Hero, 1=Pure Side Cutaway CFD, 2=Front-3/4 Mesh Intake, 3=Top-Down Thermal Plan
};

[[nodiscard]] PcAirflowPeScene buildPcAirflow3DPEScene(const PcAirflowCooling3DSolver& sim);
void syncPcAirflow3DPEScene(PcAirflowPeScene& pe_scene, const PcAirflowCooling3DSolver& sim);
void setPcAirflowCameraView(PcAirflowPeScene& pe_scene, int view_idx);

/// Scene 113 (Tab #69): 3D Salt Crystal Growth, Supersaturation Nucleation, Wulff Habit & Dendritic Brine Lab --
/// Refractive Borosilicate Beaker, Evaporating Brine Meniscus, Hotplate, Seed Thread, Crystallographic
/// Halite/Sapphire-CuSO4/Alum-Octahedron/NH4Cl-Dendrite Meshes & Rising Solutal Schlieren Ion Plume!
struct SaltCrystalPeScene {
  static constexpr int kMaxCrystalMeshes = 185;
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> brine_column_mesh;
  std::shared_ptr<fs::Mesh> meniscus_ring_mesh;
  std::shared_ptr<fs::Mesh> seed_string_mesh;
  std::shared_ptr<fs::Mesh> hotplate_led_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> crystal_meshes;
  std::shared_ptr<fs::Points> ion_plume_points;
  int built_species = -1;
  int view_mode = 0;  // 0=3/4 Beaker Lab Hero, 1=Gem Crystal Ultra-Macro, 2=Top-Down Meniscus View, 3=Side Elevation
};

[[nodiscard]] SaltCrystalPeScene buildSaltCrystal3DPEScene(const SaltCrystalGrowth3DSolver& sim);
void syncSaltCrystal3DPEScene(SaltCrystalPeScene& pe_scene, const SaltCrystalGrowth3DSolver& sim);
void setSaltCrystalCameraView(SaltCrystalPeScene& pe_scene, int view_idx);

/// Scene 114 (Tab #70): 2-Way Coupled Fire, Pyrolysis, Buoyant Smoke Plume & Eurocode 3 Collapse --
/// Articulated Multi-Segment Steel/Concrete/Timber Portal Frame, Blackbody Incandescent Thermal Glow,
/// Shatterable Glazing, Additive Fire Plume, Convective Smoke, Sprinkler Deluge & Spalling Debris!
struct FireCollapsePeScene {
  static constexpr int kMaxDebrisMeshes = 140;
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Light> fire_light;
  std::shared_ptr<fs::Mesh> burner_glow_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> member_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> glass_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> debris_meshes;
  std::shared_ptr<fs::Points> flame_points;
  std::shared_ptr<fs::Points> smoke_points;
  std::shared_ptr<fs::Points> mist_points;
  int view_mode = 0;  // 0=3/4 Fire Lab Hero, 1=Close-Up Sagging Fire Bay, 2=Elevation Cross-Section, 3=High Aerial
};

[[nodiscard]] FireCollapsePeScene buildFireCollapse3DPEScene(const FirePyrolysisCollapse3DSolver& sim);
void syncFireCollapse3DPEScene(FireCollapsePeScene& pe_scene, const FirePyrolysisCollapse3DSolver& sim);
void setFireCollapseCameraView(FireCollapsePeScene& pe_scene, int view_idx);

/// Scene 115 (Tab #71): 3D Ferrofluid Rosensweig MHD Spikes & Faraday-Lenz Eddy-Current Braking Lab --
/// Live 52x52 Glossy Obsidian Ferrofluid Spike Mesh over Copper Solenoid + Orbiting N52 Probe Magnet +
/// Side-by-Side Acrylic / Aluminum / Copper (and 77K Cryo) Triple-Tube Lenz Drop Rig with Glowing Eddy Rings!
struct FerroLenzPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> ferro_surface_mesh;
  std::shared_ptr<fs::Group> probe_magnet_group;
  std::shared_ptr<fs::Mesh> central_bolt_mesh;
  std::shared_ptr<fs::Mesh> coil_glow_ring;
  std::shared_ptr<fs::Mesh> copper_pipe_mesh;
  std::array<std::shared_ptr<fs::Group>, 3> tube_magnet_groups{};
  std::array<std::shared_ptr<fs::Mesh>, 3> eddy_ring_top{};
  std::array<std::shared_ptr<fs::Mesh>, 3> eddy_ring_bot{};
  int view_mode = 0;  // 0=Dual Lab Hero, 1=Ferrofluid Spikes Macro, 2=Lenz Triple-Tube Race, 3=Top-Down Hex Lattice
};

[[nodiscard]] FerroLenzPeScene buildFerroLenz3DPEScene(const FerrofluidLenz3DSolver& sim);
void syncFerroLenz3DPEScene(FerroLenzPeScene& pe_scene, const FerrofluidLenz3DSolver& sim);
void setFerroLenzCameraView(FerroLenzPeScene& pe_scene, int view_idx);

/// Scene 116 (Tab #72): Long-Term 3D Wood Combustion Hearth Lab --
/// Deformable Shrinking/Snapping 3D Burning Log with Alligator-Skin Glowing Cracks,
/// Concentric Radial Moisture/Pyrolysis/Char/Ash End-Caps, Stone Ring Hearth, Iron Grate,
/// Expanding Ash & Glowing Ember Bed, Flames, End-Grain Steam Jets & Crackling Sparks!
struct WoodBurningPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Light> campfire_light;
  std::shared_ptr<fs::Mesh> burning_log_mesh;
  std::shared_ptr<fs::Mesh> ash_mound_mesh;
  std::shared_ptr<fs::Mesh> ember_bed_mesh;
  std::shared_ptr<fs::Points> flame_points;
  std::shared_ptr<fs::Points> smoke_points;
  std::shared_ptr<fs::Points> spark_points;
  std::shared_ptr<fs::Mesh> smoke_volume_mesh;
  fs::TexturePtr smoke_volume_tex;
  fs::UniformPtr smoke_params_u;
  fs::UniformPtr smoke_style_u;
  int view_mode = 0;  // 0=3/4 Campfire Hearth Hero, 1=Alligator Char Macro, 2=Radial Cross-Section End-Grain, 3=Overhead Pit
};

[[nodiscard]] WoodBurningPeScene buildWoodBurning3DPEScene(const WoodCombustionLongterm3DSolver& sim);
void syncWoodBurning3DPEScene(WoodBurningPeScene& pe_scene, const WoodCombustionLongterm3DSolver& sim);
void setWoodBurningCameraView(WoodBurningPeScene& pe_scene, int view_idx);

/// Scene 117 (Tab #73): 3D Navier-Stokes Air-Mass & Volumetric Smoke CFD Studio --
/// True MAC Staggered Projection, MacCormack Advection, Fedkiw-Stam Vorticity Confinement,
/// Beer-Lambert Self-Shadowed Volumetric Smoke Plumes, 3D Velocity Streamlines, Obstacle Wakes & Vortex Rings!
struct AirFluidPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> hood_baffle_mesh;
  std::shared_ptr<fs::Mesh> cylinder_mesh;
  std::shared_ptr<fs::Group> chimney_room_group;
  std::shared_ptr<fs::Mesh> burner_pad_mesh;
  std::shared_ptr<fs::Mesh> slice_mesh;
  std::shared_ptr<fs::Mesh> smoke_volume_mesh;
  fs::TexturePtr smoke_volume_tex;
  fs::UniformPtr smoke_params_u;
  fs::UniformPtr smoke_style_u;
  std::shared_ptr<fs::Points> smoke_volume_points;
  std::shared_ptr<fs::LineSegments> streamline_lines;
  int view_mode = 0;  // 0=3/4 Wind-Lab Hero, 1=Side Cutaway Vortices, 2=Close-Up Eddies, 3=Top-Down Entrainment
};

[[nodiscard]] AirFluidPeScene buildAirFluid3DPEScene(const AirFluid3DSolver& sim);
void syncAirFluid3DPEScene(AirFluidPeScene& pe_scene, const AirFluid3DSolver& sim);
void setAirFluidCameraView(AirFluidPeScene& pe_scene, int view_idx);

/// Scene 118 (Tab #74): 3D Thermo-Viscoplastic Volcanic Lava Flow, Crust Solidification & Ocean Quench Lab --
/// Custom GLSL Blackbody Incandescence + Voronoi Basalt Cracks + Ropy Pahoehoe Folds + Glossy Obsidian Quench,
/// Deformable 3D Molten Lava Mesh, Volcanic Basalt Slope, Diversion Dam, Ocean Shoreline, Spatter Bombs,
/// and GPU GL_TEXTURE_3D Volumetric Volcanic Smoke & Hydrothermal Laze Steam Raymarcher!
struct VolcanicLavaPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Light> lava_glow_light;
  std::shared_ptr<fs::Mesh> terrain_mesh;
  std::shared_ptr<fs::Mesh> lava_mesh;
  std::shared_ptr<fs::Mesh> ocean_mesh;
  std::shared_ptr<fs::Group> dam_wall_group;
  std::shared_ptr<fs::Mesh> smoke_volume_mesh;
  fs::TexturePtr lava_state_tex;
  fs::UniformPtr lava_params_u;
  fs::UniformPtr lava_style_u;
  fs::TexturePtr smoke_volume_tex;
  fs::UniformPtr smoke_params_u;
  fs::UniformPtr smoke_style_u;
  std::shared_ptr<fs::Points> spatter_points;
  int view_mode = 0;  // 0=3/4 Drone Volcano Hero, 1=Cracking Front Macro, 2=Shore/Dam Close-Up, 3=Top-Down Thermal Map
};

[[nodiscard]] VolcanicLavaPeScene buildVolcanicLava3DPEScene(const VolcanicLava3DSolver& sim);
void syncVolcanicLava3DPEScene(VolcanicLavaPeScene& pe_scene, const VolcanicLava3DSolver& sim);
void setVolcanicLavaCameraView(VolcanicLavaPeScene& pe_scene, int view_idx);

/// Scene 119 (Tab #75): 3D Liquid Metals & Hand-Melting Alloys Lab --
/// True GPU 3D SDF Smooth-Min Metaball Raymarcher (GL_RGBA32F DataTexture) with High-Contrast Studio
/// Chrome Reflections, 1-Bounce Inter-Droplet Self-Reflections, 140-deg Non-Wetting Mercury Pillows,
/// Melting Crystalline Gallium Ingot, Golden Cesium, Floating Steel Nut & Ga+Al LME Brittle Beam!
struct LiquidMetalsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> hotplate_ring_mesh;
  std::shared_ptr<fs::Mesh> glass_dish_rim;
  std::shared_ptr<fs::Mesh> steel_nut_mesh;
  std::shared_ptr<fs::Group> lme_rig_group;
  std::shared_ptr<fs::Mesh> al_beam_left;
  std::shared_ptr<fs::Mesh> al_beam_right;
  std::shared_ptr<fs::Mesh> al_finger_probe;
  std::vector<std::shared_ptr<fs::Mesh>> al_crumb_meshes;
  std::shared_ptr<fs::Mesh> liquid_metal_sdf_mesh;
  fs::TexturePtr blob_state_tex;
  fs::TexturePtr film_trail_tex;
  fs::UniformPtr lm_params_u;
  fs::UniformPtr lm_bolt_u;
  fs::UniformPtr lm_film_u;
  fs::UniformPtr lm_oxide_u;
  int view_mode = 0;  // 0=3/4 Studio Macro Hero, 1=Low 140-deg Meniscus Angle, 2=Top-Down Coalescence, 3=Close-Up Detail
};

[[nodiscard]] LiquidMetalsPeScene buildLiquidMetals3DPEScene(const LiquidMetals3DSolver& sim);
void syncLiquidMetals3DPEScene(LiquidMetalsPeScene& pe_scene, const LiquidMetals3DSolver& sim);
void setLiquidMetalsCameraView(LiquidMetalsPeScene& pe_scene, int view_idx);

/// Scene 120 (Tab #76): SOTA 3D Solar Surface, Sunspot Magnetoconvection & Coronal MHD Lab --
/// Multi-Layer WebGL2 GPU Volumetric & Relief Raymarcher:
///   1. Curved solar photosphere with 3D relief-mapped DKIST cellular Voronoi boiling granules & MBPs
///   2. Bipolar 3200 G Sunspot Umbra (3600 K), 3D Wilson Depression (-550 km) & radial Evershed penumbra
///   3. Chromospheric spicule forest + 36 volumetric multi-strand 3D coronal magnetic loops & eruptive CME
///   4. Five real NASA SDO / DKIST spectral filters + optional true-to-scale 12,742 km Earth reference globe!
struct SolarSurfacePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> solar_volume_mesh;
  fs::TexturePtr grid_state_tex;   // 96x96 GL_RGBA32F photosphere state (T_K, Bz_G, height, flare_ribbon)
  fs::TexturePtr loop_state_tex;   // 36x2 GL_RGBA32F volumetric coronal loops & helical prominence strands
  fs::UniformPtr sun_params_u;     // (time_s, scenarioMode, spectralBand, sunCurvRadius)
  fs::UniformPtr sun_mhd_u;        // (flareIntensity, loopDensity, activityRate, showEarthScale)
  int view_mode = 0;               // 0=3/4 Orbital Hero, 1=DKIST Overhead Macro, 2=Grazing Curved Limb, 3=Sunspot Close-Up
};

[[nodiscard]] SolarSurfacePeScene buildSolarSurface3DPEScene(const SolarSurface3DSolver& sim);
void syncSolarSurface3DPEScene(SolarSurfacePeScene& pe_scene, const SolarSurface3DSolver& sim);
void setSolarSurfaceCameraView(SolarSurfacePeScene& pe_scene, int view_idx);

/// Scene 121 (Tab #77): 3D M249 SAW 700+ Round Rapid-Fire & Suppressor Meltdown Lab --
/// Detailed FN M249 SAW on Bipod with Feeding 5.56mm Brass Belt, Reciprocating Bolt, Ejecting Casings,
/// Perforated Heatshield, Burning Polymer Handguard, Cantilever-Drooping 4150 Barrel, Custom GLSL
/// Planck Blackbody + Oxide Temper Glow, Rupturing Suppressor with Cutaway Internal Baffles, Molten Sparks
/// & Native WebGL2 GL_TEXTURE_3D Volumetric Gunsmoke/Flame Plume!
struct M249MeltdownPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> gun_root;
  std::shared_ptr<fs::Mesh> bolt_handle_mesh;
  std::shared_ptr<fs::Mesh> handguard_mesh;
  std::shared_ptr<fs::Mesh> gas_tube_mesh;
  std::shared_ptr<fs::Mesh> front_sight_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> belt_cartridges;
  std::vector<std::shared_ptr<fs::Mesh>> barrel_segs;
  std::vector<std::shared_ptr<fs::Mesh>> suppressor_segs;
  std::vector<std::shared_ptr<fs::Mesh>> baffle_cones;
  std::vector<std::shared_ptr<fs::Mesh>> baffle_skirts;
  std::shared_ptr<fs::Mesh> flash_hider_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> casing_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> spark_meshes;
  std::shared_ptr<fs::Mesh> smoke_vol_mesh;
  fs::TexturePtr axial_temp_tex;
  fs::UniformPtr metal_info_u;
  fs::UniformPtr part_barrel_u;
  fs::UniformPtr part_can_u;
  fs::UniformPtr part_baffle_u;
  fs::UniformPtr part_gas_u;
  fs::TexturePtr smoke_vol_tex;
  fs::UniformPtr smoke_params_u;
  fs::UniformPtr smoke_muzzle_pos_u;
  fs::UniformPtr smoke_muzzle_dir_u;
  fs::UniformPtr smoke_rupture_pos_u;
  fs::UniformPtr smoke_fire_info_u;
  std::shared_ptr<fs::Light> thermal_light;
  std::shared_ptr<fs::Light> flash_light;
  int view_mode = 0;  // 0=3/4 Range Hero, 1=Suppressor Glow Macro, 2=Barrel Droop Side Profile, 3=Baffle Cutaway
};

[[nodiscard]] M249MeltdownPeScene buildM249Meltdown3DPEScene(const M249Meltdown3DSolver& sim);
void syncM249Meltdown3DPEScene(M249MeltdownPeScene& pe_scene, const M249Meltdown3DSolver& sim);
void setM249MeltdownCameraView(M249MeltdownPeScene& pe_scene, int view_idx);

/// Scene 122 (Tab #78): 3D Smartphone Multi-Element Aspheric & Tetraprism Computational Optics Lab --
/// Exact half-cutaway 3D even-asphere gullwing lenses (7P Main, 5x 4-Bounce Tetraprism, 120-deg Ultrawide,
/// 90-deg Periscope, Spherical Control), custom GLSL physical glass + iridescent MgF2/TiO2 AR coating shader,
/// single-draw-call batched 7-wavelength volumetric laser rays, copper VCM actuator, 6-blade iris & CMOS die!
struct SmartphoneOpticsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> barrel_group;
  std::shared_ptr<fs::Group> sensor_group;
  std::shared_ptr<fs::Mesh> stop_top_blade;
  std::shared_ptr<fs::Mesh> stop_bot_blade;
  std::shared_ptr<fs::Mesh> rays_mesh;
  std::shared_ptr<fs::Mesh> cmos_die_mesh;
  std::vector<fs::UniformPtr> glass_param_uniforms;
  fs::UniformPtr beam_time_u;
  fs::UniformPtr cmos_spot_u;
  fs::UniformPtr cmos_time_u;
  double z_center_mm = 4.5;
  double scale = 0.10;
  int view_mode = 0;  // 0=3/4 Cutaway Hero, 1=Zemax Side Profile, 2=CMOS Focus Macro, 3=Front AR Glass Hero
};

[[nodiscard]] SmartphoneOpticsPeScene buildSmartphoneOptics3DPEScene(const SmartphoneOptics3DSolver& sim);
void syncSmartphoneOptics3DPEScene(SmartphoneOpticsPeScene& pe_scene, const SmartphoneOptics3DSolver& sim);
void setSmartphoneOpticsCameraView(SmartphoneOpticsPeScene& pe_scene, int view_idx);

/// Scene 123 (Tab #79): 3D Supersonic Wind-Tunnel & Optical Schlieren / Shadowgraph / Mach-Diamond Lab --
/// Live 192x112 2nd-order MUSCL-HLLC compressible Euler solver rendered through a circular parabolic Schlieren
/// mirror optical bezel (Knife-Edge B&W, NASA Rainbow BOS, Shadowgraph Laplacian, Hypersonic Plasma Glow),
/// protruding 3D metallic test articles (7.62mm copper ogive bullet, incandescent Apollo re-entry heatshield,
/// Inconel De Laval rocket bell nozzle with volumetric Mach diamonds, swept titanium double-wedge airfoil)
/// and animated 3D supersonic Mach-cone flow ribbons!
struct SupersonicSchlierenPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> schlieren_plane;
  std::shared_ptr<fs::Mesh> plume_mesh;
  std::shared_ptr<fs::Group> model_group;
  std::shared_ptr<fs::Mesh> shock_cone_mesh;
  fs::TexturePtr schlieren_tex;
  fs::TexturePtr thermal_tex;
  fs::UniformPtr optics_params_u;   // (mode, knife_rad, gain, time)
  fs::UniformPtr flow_info_u;       // (mach, stag_k/1000, scenario_id, npr)
  fs::UniformPtr heat_params_u;     // (stag_k/1000, mach, time, scenario_id)
  std::shared_ptr<fs::Light> glow_light;
  int view_mode = 0;  // 0=Optical Schlieren Hero, 1=3/4 3D Wind-Tunnel, 2=Nose Shock Macro, 3=Plume/Wake Tail
};

[[nodiscard]] SupersonicSchlierenPeScene buildSupersonicSchlieren3DPEScene(const SupersonicSchlieren3DSolver& sim);
void syncSupersonicSchlieren3DPEScene(SupersonicSchlierenPeScene& pe_scene, const SupersonicSchlieren3DSolver& sim);
void setSupersonicSchlierenCameraView(SupersonicSchlierenPeScene& pe_scene, int view_idx);

/// Scene 124 (Tab #80): 3D High-Voltage Lichtenberg Dielectric Breakdown & Thermal Plasma Lab --
/// Real 3D Laplace DBM (nabla^2 phi = 0, P ~ |E|^eta) fractal captured lightning permanently scarred inside
/// refractive crystal PMMA acrylic, live buoyant thermal plasma Jacob's Ladder climbing diverging copper horns,
/// 500 kV Tesla coil spun-aluminum toroid streamers & dual-electrode wet-walnut Lichtenberg pyrography!
struct DielectricBreakdownPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> filament_mesh;
  std::shared_ptr<fs::Mesh> pmma_block_mesh;
  std::shared_ptr<fs::Group> rig_group;
  fs::UniformPtr arc_params_u;    // (time, progress, led_mode, scenario_id)
  fs::UniformPtr pmma_params_u;   // (time, led_mode, pulse_glow, 0)
  std::shared_ptr<fs::Light> arc_light;
  std::shared_ptr<fs::Light> led_light;
  int view_mode = 0;  // 0=3/4 Gallery Hero, 1=Macro Fractal Branches, 2=Top-Down Crystal, 3=Side Elevation
};

[[nodiscard]] DielectricBreakdownPeScene buildDielectricBreakdown3DPEScene(const DielectricBreakdown3DSolver& sim);
void syncDielectricBreakdown3DPEScene(DielectricBreakdownPeScene& pe_scene, const DielectricBreakdown3DSolver& sim);
void setDielectricBreakdownCameraView(DielectricBreakdownPeScene& pe_scene, int view_idx);

/// Scene 125 (Tab #81): 3D Soap-Film Thin-Film Spectral Interference & Capillary Bursting Lab --
/// Exact CIE 1931 (380-780 nm) multi-beam Airy-Fresnel LUT shader, live 128x128 Marangoni gravity-drainage
/// & Newton Black Film PDE, exact clipped 120-deg Plateau Double-Bubble with Young-Laplace curved septum,
/// slow-motion Taylor-Culick bursting rim with 180 micro-mist spray droplets & brass wire macro soap film!
struct SoapFilmOpticsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> soap_group;
  std::shared_ptr<fs::Mesh> mist_mesh;
  fs::TexturePtr film_tex;
  fs::TexturePtr airy_lut_tex;
  fs::UniformPtr soap_params_u;   // (time, hole_theta_rad, scenario_id, wobble_amp)
  fs::UniformPtr opt_info_u;      // (n_film, burst_active, min_h_nm/1000, mean_h_nm/1000)
  int view_mode = 0;  // 0=3/4 Studio Softbox Hero, 1=Macro Iridescent Film, 2=Plateau 120-deg Rim, 3=Top Apex NBF
};

[[nodiscard]] SoapFilmOpticsPeScene buildSoapFilmOptics3DPEScene(const SoapFilmOptics3DSolver& sim);
void syncSoapFilmOptics3DPEScene(SoapFilmOpticsPeScene& pe_scene, const SoapFilmOptics3DSolver& sim);
void setSoapFilmCameraView(SoapFilmOpticsPeScene& pe_scene, int view_idx);

/// Scene 126 (Tab #82): 3D Relativistic Kerr/Schwarzschild Black Hole Geodesic Raytracing & Lensing Lab --
/// True real-time per-pixel 3D GPU GR null-geodesic raytracer (115 adaptive symplectic steps per fragment!),
/// Doppler-beamed Novikov-Thorne accretion disk (I ~ g^4), razor-sharp n=1 Einstein photon ring,
/// Event Horizon Telescope (EHT) 230 GHz M87* radio mode, Blandford-Znajek polar synchrotron jets,
/// gravitationally lensed Milky Way starfield & optional 3D RK4 geodesic trajectory overlay!
struct BlackHoleGRPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> sky_raytracer_mesh;
  std::shared_ptr<fs::Mesh> geodesic_rays_mesh;
  fs::UniformPtr bh_params_u;   // (time, spin_a, isco_rs, disk_outer_rs)
  fs::UniformPtr bh_modes_u;    // (scenario_id, doppler_str, eht_mode, rs_world)
  int view_mode = 0;  // 0=Gargantua 80-deg Hero, 1=EHT M87* 17-deg Polar, 2=Einstein Ring Nebula, 3=Edge-On Horizon Macro
};

[[nodiscard]] BlackHoleGRPeScene buildBlackHoleGR3DPEScene(const BlackHoleGR3DSolver& sim);
void syncBlackHoleGR3DPEScene(BlackHoleGRPeScene& pe_scene, const BlackHoleGR3DSolver& sim);
void setBlackHoleGRCameraView(BlackHoleGRPeScene& pe_scene, int view_idx);

/// Scene 127 (Tab #83): 3D Quantum Wavepacket Tunneling, Double-Slit Interference & Hydrogen Orbitals Lab --
/// Live 128x128 symplectic unitary TDSE complex-phase heightfield surface (hue = arg(psi), height = |psi|^2),
/// machined gold double-slit wall + glowing emerald phosphor fringe screen + which-way laser decoherence probe,
/// translucent amber tunneling barrier & real-time 72-step 3D volumetric raymarched Hydrogen orbitals (1s..4f)!
struct QuantumWavepacketPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> wave_mesh;
  std::shared_ptr<fs::Mesh> phosphor_mesh;
  std::shared_ptr<fs::Mesh> orbital_vol_mesh;
  std::shared_ptr<fs::Group> rig_group;
  fs::TexturePtr psi_tex;
  fs::TexturePtr screen_tex;
  fs::UniformPtr qm_params_u;   // (time, scenario_id, orbital_preset, decohere_on)
  int view_mode = 0;  // 0=3/4 Quantum Optics Table Hero, 1=Top Interference Map, 2=Phosphor Screen Macro, 3=Orbital 3D
};

[[nodiscard]] QuantumWavepacketPeScene buildQuantumWavepacket3DPEScene(const QuantumWavepacket3DSolver& sim);
void syncQuantumWavepacket3DPEScene(QuantumWavepacketPeScene& pe_scene, const QuantumWavepacket3DSolver& sim);
void setQuantumWavepacketCameraView(QuantumWavepacketPeScene& pe_scene, int view_idx);

/// Scene 128 (Tab #84): 3D Keller-Miksis Sonoluminescence ("Star in a Jar") & Plesset-Chapman Propeller Micro-Jet Lab!
struct SonoluminescencePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> bubble_mesh;
  std::shared_ptr<fs::Mesh> flash_mesh;
  std::shared_ptr<fs::Mesh> shock_mesh;
  std::shared_ptr<fs::Mesh> jet_mesh;
  std::shared_ptr<fs::Mesh> blade_mesh;
  std::shared_ptr<fs::Mesh> flask_mesh;
  std::shared_ptr<fs::Group> rig_group;
  std::vector<std::shared_ptr<fs::Mesh>> cloud_bubbles;
  fs::UniformPtr sono_params_u;   // (time, r_visual, flash_lum, temp_norm)
  fs::UniformPtr sono_extra_u;    // (scenario_id, jet_progress, shock_r, pit_norm)
  fs::UniformPtr sono_color_u;    // (flash_r, flash_g, flash_b, drive_phase)
  int view_mode = 0;  // 0=Quartz Flask 3/4 Hero, 1=Star-in-a-Jar Macro, 2=Micro-Jet & Bronze Blade, 3=Top Standing Wave
};

[[nodiscard]] SonoluminescencePeScene buildSonoluminescence3DPEScene(const SonoluminescenceCavitation3DSolver& sim);
void syncSonoluminescence3DPEScene(SonoluminescencePeScene& pe_scene, const SonoluminescenceCavitation3DSolver& sim);
void setSonoluminescenceCameraView(SonoluminescencePeScene& pe_scene, int view_idx);

/// Scene 129 (Tab #85): 3D Type-II YBCO Superconductor Meissner Quantum Levitation, Mobius Flux Pinning & LN2 Quench Lab!
struct SuperconductorPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> puck_group;
  std::shared_ptr<fs::Group> flux_group;
  std::shared_ptr<fs::Group> rig_group;
  std::shared_ptr<fs::Points> mist_points;
  fs::UniformPtr sc_params_u;   // (time, jc_frac, frost_norm, field_t)
  int view_mode = 0;  // 0=3/4 Mobius Hero, 1=Macro Quantum Lock, 2=Inverted Low Angle, 3=Top Track Overview
};

[[nodiscard]] SuperconductorPeScene buildSuperconductor3DPEScene(const SuperconductorLevitation3DSolver& sim);
void syncSuperconductor3DPEScene(SuperconductorPeScene& pe_scene, const SuperconductorLevitation3DSolver& sim);
void setSuperconductorCameraView(SuperconductorPeScene& pe_scene, int view_idx);

/// Scene 130 (Tab #86): 3D Atmospheric Spectral Optics (42/51 deg Double Rainbow + Alexander's Dark Band + 22 deg Ice Halo)
/// & Real-Time Volumetric 3D Magnetospheric Aurora Borealis Curtains over Reflective Arctic Fjord Lake!
struct AtmoOpticsPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> sky_mesh;
  std::shared_ptr<fs::Mesh> lake_mesh;
  std::shared_ptr<fs::Mesh> mountain_mesh;
  fs::TexturePtr rainbow_tex;
  fs::UniformPtr atmo_params_u;  // (time, scenario_id, kp_index, sun_elev_rad)
  fs::UniformPtr atmo_opt_u;     // (rain_density, lake_ripple, red_ratio, violet_ratio)
  int view_mode = 0;  // 0=Arctic Fjord Lake Hero, 1=Zenith Auroral Corona, 2=Rainbow Panorama, 3=Low Fjord Reflection
};

[[nodiscard]] AtmoOpticsPeScene buildAtmoOptics3DPEScene(const AtmosphericOpticsAurora3DSolver& sim);
void syncAtmoOptics3DPEScene(AtmoOpticsPeScene& pe_scene, const AtmosphericOpticsAurora3DSolver& sim);
void setAtmoOpticsCameraView(AtmoOpticsPeScene& pe_scene, int view_idx);

/// Scene 131 (Tab #87): 3D ITER/SPARC Tokamak Magnetic Confinement Fusion Plasma Reactor Lab!
struct TokamakFusionPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> plasma_outer_mesh;
  std::shared_ptr<fs::Mesh> plasma_core_mesh;
  std::shared_ptr<fs::Mesh> divertor_mesh;
  std::shared_ptr<fs::Group> vessel_group;
  std::shared_ptr<fs::Points> ion_points;
  fs::UniformPtr tok_params_u;   // (time, q95, fusion_norm, kink_amp)
  fs::UniformPtr tok_extra_u;    // (elm_amp, div_heat_norm, temp_norm, scenario_id)
  int view_mode = 0;  // 0=3/4 Cutaway Reactor Hero, 1=Inside Vacuum Vessel Macro, 2=Top Helical Flux, 3=Divertor X-Point
};

[[nodiscard]] TokamakFusionPeScene buildTokamakFusion3DPEScene(const TokamakPlasmaFusion3DSolver& sim);
void syncTokamakFusion3DPEScene(TokamakFusionPeScene& pe_scene, const TokamakPlasmaFusion3DSolver& sim);
void setTokamakFusionCameraView(TokamakFusionPeScene& pe_scene, int view_idx);

/// Scene 132 (Tab #88): 3D Crystal Optical Birefringence (Calcite Double Refraction), Photoelastic Polariscope & Diamond Fire!
struct CrystalBirefringencePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> specimen_mesh;
  std::shared_ptr<fs::Group> rig_group;
  std::shared_ptr<fs::Group> rays_group;
  fs::TexturePtr levy_tex;
  fs::UniformPtr cry_params_u;   // (time, scenario_id, load_kn, analyzer_rad)
  fs::UniformPtr cry_extra_u;    // (shift_norm, malus_o, malus_e, brilliance)
  int view_mode = 0;  // 0=3/4 Optical Bench Hero, 1=Front Polariscope Axis, 2=Top-Down Calcite Double Image, 3=Diamond Crown Macro
};

[[nodiscard]] CrystalBirefringencePeScene buildCrystalBirefringence3DPEScene(const CrystalBirefringence3DSolver& sim);
void syncCrystalBirefringence3DPEScene(CrystalBirefringencePeScene& pe_scene, const CrystalBirefringence3DSolver& sim);
void setCrystalBirefringenceCameraView(CrystalBirefringencePeScene& pe_scene, int view_idx);

/// Scene 133 (Tab #89): 3D Navier-Stokes Laser-Induced Fluorescence (LIF) Fluid Instabilities & Vortex Dynamics Lab!
struct FluidInstabilitiesLifPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> fluid_mesh;
  std::shared_ptr<fs::Mesh> cyl_mesh;
  std::shared_ptr<fs::Mesh> nozzle_mesh;
  std::shared_ptr<fs::Group> rig_group;
  fs::TexturePtr fluid_tex;
  fs::UniformPtr lif_params_u;  // (time, scenario_id, viz_mode, relief_height)
  int view_mode = 0;  // 0=3/4 Optical Flume Hero, 1=Front LIF Gallery Axis, 2=Oblique Vorticity-Relief Macro
};

[[nodiscard]] FluidInstabilitiesLifPeScene buildFluidInstabilitiesLif3DPEScene(const FluidInstabilitiesLif3DSolver& sim);
void syncFluidInstabilitiesLif3DPEScene(FluidInstabilitiesLifPeScene& pe_scene, const FluidInstabilitiesLif3DSolver& sim);
void setFluidInstabilitiesLifCameraView(FluidInstabilitiesLifPeScene& pe_scene, int view_idx);

/// Scene 134 (Tab #90): 3D LIGO Binary Black Hole Inspiral, Quadrupole Spacetime Strain & GW150914 Chirp Merger Lab!
struct GravitationalWavesPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> fabric_mesh;
  std::shared_ptr<fs::Mesh> bh1_mesh;
  std::shared_ptr<fs::Mesh> bh2_mesh;
  std::shared_ptr<fs::Mesh> halo1_mesh;
  std::shared_ptr<fs::Mesh> halo2_mesh;
  std::shared_ptr<fs::Mesh> kilonova_mesh;
  std::shared_ptr<fs::Group> ligo_group;
  std::vector<std::shared_ptr<fs::Mesh>> test_masses;
  std::shared_ptr<fs::Mesh> arm_x_mesh;
  std::shared_ptr<fs::Mesh> arm_y_mesh;
  fs::UniformPtr gw_bodies_u;  // (x1, z1, x2, z2)
  fs::UniformPtr gw_wave_u;    // (orb_phase, wave_k, amp_env * vis_amp, m1_frac)
  fs::UniformPtr gw_extra_u;   // (scenario_id, kilonova_glow, strain_plus_norm, strain_cross_norm)
  int view_mode = 0;  // 0=3/4 Spacetime Hero, 1=Top-Down Quadrupole Spiral, 2=Edge-On Funnel & Ringdown
};

[[nodiscard]] GravitationalWavesPeScene buildGravitationalWaves3DPEScene(const GravitationalWaves3DSolver& sim);
void syncGravitationalWaves3DPEScene(GravitationalWavesPeScene& pe_scene, const GravitationalWaves3DSolver& sim);
void setGravitationalWavesCameraView(GravitationalWavesPeScene& pe_scene, int view_idx);

/// Scene 135 (Tab #91): 3D Ultrasonic Phased-Array Acoustic Levitation, Gor'kov Trap & Holography Lab!
struct AcousticLevitationPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> field_mesh;
  std::shared_ptr<fs::Mesh> plate_mesh;
  std::shared_ptr<fs::Group> array_group;
  std::shared_ptr<fs::Group> bead_group;
  std::vector<std::shared_ptr<fs::Mesh>> bead_meshes;
  fs::TexturePtr field_tex;
  fs::UniformPtr ac_params_u;  // (time, scenario_id, relief_scale, pressure_norm)
  int view_mode = 0;           // 0=3/4 Holographic Bench, 1=Front Field Slice, 2=Top-Down Array & Traps
};

[[nodiscard]] AcousticLevitationPeScene buildAcousticLevitation3DPEScene(const AcousticLevitation3DSolver& sim);
void syncAcousticLevitation3DPEScene(AcousticLevitationPeScene& pe_scene, const AcousticLevitation3DSolver& sim);
void setAcousticLevitationCameraView(AcousticLevitationPeScene& pe_scene, int view_idx);

/// Scene 136 (Tab #92): 3D Belousov-Zhabotinsky Chemical Spiral Waves & Gray-Scott Turing Morphogenesis Lab!
struct ReactionDiffusionPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> dish_mesh;
  std::shared_ptr<fs::Group> rig_group;
  fs::TexturePtr dish_tex;
  fs::UniformPtr rd_params_u;  // (time, scenario_id, relief_height, is_turing)
  int view_mode = 0;           // 0=3/4 Petri Dish Hero, 1=Top-Down Microscope Axis, 2=Grazing 3D Turing Coral Macro
};

[[nodiscard]] ReactionDiffusionPeScene buildReactionDiffusion3DPEScene(const ReactionDiffusion3DSolver& sim);
void syncReactionDiffusion3DPEScene(ReactionDiffusionPeScene& pe_scene, const ReactionDiffusion3DSolver& sim);
void setReactionDiffusionCameraView(ReactionDiffusionPeScene& pe_scene, int view_idx);

/// Scene 137 (Tab #93): 3D CERN LHC CMS Detector, 3.8 T Relativistic Solenoid Tracks & Higgs Boson (H -> 4l) Lab!
struct LhcHiggsCalorimeterPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> detector_group;
  std::shared_ptr<fs::Group> tracks_group;
  std::shared_ptr<fs::Group> towers_group;
  std::shared_ptr<fs::Mesh> bunch_a_mesh;
  std::shared_ptr<fs::Mesh> bunch_b_mesh;
  std::shared_ptr<fs::Mesh> vertex_flash_mesh;
  int view_mode = 0;  // 0=3/4 CMS Cutaway Hero, 1=R-Phi Transverse Beam Axis, 2=Rho-Z Side Calorimeter Profile
};

[[nodiscard]] LhcHiggsCalorimeterPeScene buildLhcHiggsCalorimeter3DPEScene(const LhcHiggsCalorimeter3DSolver& sim);
void syncLhcHiggsCalorimeter3DPEScene(LhcHiggsCalorimeterPeScene& pe_scene, const LhcHiggsCalorimeter3DSolver& sim);
void setLhcHiggsCalorimeterCameraView(LhcHiggsCalorimeterPeScene& pe_scene, int view_idx);

/// Scene 138 (Tab #94): 3D Miura-Ori Space Solar Array, Kresling Bistable Cylinder & Auxetic Metamaterial Lab!
struct OrigamiAuxeticPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> panels_mesh;
  std::shared_ptr<fs::Mesh> struts_mesh;
  std::shared_ptr<fs::Group> rig_group;
  std::shared_ptr<fs::Mesh> top_platen;
  std::shared_ptr<fs::Mesh> bot_platen;
  std::shared_ptr<fs::Mesh> twist_needle;
  std::shared_ptr<fs::Group> ref_caliper_group;
  int view_mode = 0;  // 0=3/4 Aerospace/Lab Hero, 1=Front Elevation, 2=Top-Down Expansion/Twist View
};

[[nodiscard]] OrigamiAuxeticPeScene buildOrigamiAuxetic3DPEScene(const OrigamiAuxetic3DSolver& sim);
void syncOrigamiAuxetic3DPEScene(OrigamiAuxeticPeScene& pe_scene, const OrigamiAuxetic3DSolver& sim);
void setOrigamiAuxeticCameraView(OrigamiAuxeticPeScene& pe_scene, int view_idx);

/// Scene 139 (Tab #95): 3D Earthquake Seismic Waves & Taipei-101 660-Ton Tuned-Mass-Damper (TMD) + Base-Isolation Lab!
struct SeismicTmdPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> ground_mesh;
  std::shared_ptr<fs::Mesh> frame_mesh;  // Dynamic slanted structural columns + TMD cables (1 draw call!)
  std::vector<std::shared_ptr<fs::Group>> bare_floors;
  std::vector<std::shared_ptr<fs::Group>> prot_floors;
  std::shared_ptr<fs::Group> bare_spire;
  std::shared_ptr<fs::Group> prot_spire;
  std::shared_ptr<fs::Mesh> prot_base_mat;
  std::shared_ptr<fs::Group> lrb_group;
  std::shared_ptr<fs::Mesh> tmd_sphere;
  int view_mode = 0;  // 0=3/4 Twin Towers Hero, 1=Front Elevation Sway Duel, 2=Atrium Macro (660-Ton Golden TMD)
};

[[nodiscard]] SeismicTmdPeScene buildSeismicTmd3DPEScene(const SeismicTmdSkyscraper3DSolver& sim);
void syncSeismicTmd3DPEScene(SeismicTmdPeScene& pe_scene, const SeismicTmdSkyscraper3DSolver& sim);
void setSeismicTmdCameraView(SeismicTmdPeScene& pe_scene, int view_idx);

/// Scene 140 (Tab #96): 3D Chaotic Double-Pendulum Ensemble (24 Twin Spectral Pendulums),
/// Butterfly Effect, Live Maximum Lyapunov Exponent & Glowing 3D Phase-Space Ribbon Trails Lab!
struct DoublePendulumChaosPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> rods_mesh;
  std::shared_ptr<fs::Mesh> trails_mesh;
  std::vector<std::shared_ptr<fs::Mesh>> joint_meshes;
  std::vector<std::shared_ptr<fs::Mesh>> bob_meshes;
  int view_mode = 0;  // 0=3/4 Spectral Chaos Gallery Hero, 1=Front Phase-Plane (X-Y), 2=Side Ribbon Cascade (Z-Y)
};

[[nodiscard]] DoublePendulumChaosPeScene buildDoublePendulumChaos3DPEScene(const DoublePendulumChaos3DSolver& sim);
void syncDoublePendulumChaos3DPEScene(DoublePendulumChaosPeScene& pe_scene, const DoublePendulumChaos3DSolver& sim);
void setDoublePendulumChaosCameraView(DoublePendulumChaosPeScene& pe_scene, int view_idx);

/// Scene 141 (Tab #97): 3D Transformation-Optics Invisibility Cloak, Negative-Index (n=-1) Veselago Superlens & Photonic Crystal FDTD Lab!
struct MetamaterialCloakPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> field_mesh;
  std::shared_ptr<fs::Group> hardware_group;
  fs::TexturePtr field_tex;
  fs::UniformPtr meta_params_u;  // (time, scenario_id, relief_height, show_intensity)
  int view_mode = 0;  // 0=3/4 Optical Bench Hero, 1=Top-Down Wavefront Axis, 2=Grazing 3D EM Wave Relief
};

[[nodiscard]] MetamaterialCloakPeScene buildMetamaterialCloak3DPEScene(const MetamaterialCloakFdtd3DSolver& sim);
void syncMetamaterialCloak3DPEScene(MetamaterialCloakPeScene& pe_scene, const MetamaterialCloakFdtd3DSolver& sim);
void setMetamaterialCloakCameraView(MetamaterialCloakPeScene& pe_scene, int view_idx);

/// Scene 142 (Tab #98): 3D Hypersonic Space-Capsule Atmospheric Reentry (Mach 10-36),
/// Billig Detached Bow Shock, PICA Heat-Shield Ablation & Saha Radio-Blackout Plasma Wake Lab!
struct AtmosphericReentryPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> capsule_group;
  std::shared_ptr<fs::Group> shock_group;
  std::shared_ptr<fs::Mesh> streaks_mesh;
  std::shared_ptr<fs::Mesh> shield_mesh;
  int view_mode = 0;  // 0=3/4 Orbital Reentry Hero, 1=Side Bow-Shock Standoff Profile, 2=Rear Plasma Wake View
};

[[nodiscard]] AtmosphericReentryPeScene buildAtmosphericReentry3DPEScene(const AtmosphericReentry3DSolver& sim);
void syncAtmosphericReentry3DPEScene(AtmosphericReentryPeScene& pe_scene, const AtmosphericReentry3DSolver& sim);
void setAtmosphericReentryCameraView(AtmosphericReentryPeScene& pe_scene, int view_idx);

/// Scene 143 (Tab #99): 3D Symplectic N-Body Colliding Spiral Galaxies (Toomre Antennae Tails,
/// Cartwheel Ring Starburst & Vera Rubin Dark-Matter Rotation Curve) Lab!
struct GalaxyMergerPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Points> stars_points;
  std::shared_ptr<fs::Mesh> cores_mesh;
  fs::UniformPtr gal_meta_u;  // (time, scenario_id, dm_halo, star_count)
  int view_mode = 0;          // 0=3/4 Cosmic Hero, 1=Face-On Top-Down Spiral Plane, 2=Edge-On Tidal Tail Arc
};

[[nodiscard]] GalaxyMergerPeScene buildGalaxyMerger3DPEScene(const GalaxyMergerNBody3DSolver& sim);
void syncGalaxyMerger3DPEScene(GalaxyMergerPeScene& pe_scene, const GalaxyMergerNBody3DSolver& sim);
void setGalaxyMergerCameraView(GalaxyMergerPeScene& pe_scene, int view_idx);

/// Scene 144 (Tab #100 - 100th LAB GRAND FINALE!): 3D Multi-Qubit Bloch Sphere Quantum Computing Lab
/// (Rabi flopping, Hadamard/CNOT Bell entanglement, CHSH Tsirelson violation & T1/T2 decoherence)!
struct QuantumComputingBlochPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> rig_group;
  std::shared_ptr<fs::Mesh> sphere_a;
  std::shared_ptr<fs::Mesh> sphere_b;
  std::shared_ptr<fs::Mesh> arrow_a;
  std::shared_ptr<fs::Mesh> arrow_b;
  std::shared_ptr<fs::Mesh> trails_mesh;
  std::shared_ptr<fs::Mesh> gate_panel;
  fs::UniformPtr qc_params_u;  // (time, scenario_id, concurrence, chsh)
  int view_mode = 0;  // 0=3/4 Twin Bloch Sphere Hero, 1=Front Elevation, 2=Top-Down Equator Projection
};

[[nodiscard]] QuantumComputingBlochPeScene buildQuantumComputingBloch3DPEScene(const QuantumComputingBloch3DSolver& sim);
void syncQuantumComputingBloch3DPEScene(QuantumComputingBlochPeScene& pe_scene, const QuantumComputingBloch3DSolver& sim);
void setQuantumComputingBlochCameraView(QuantumComputingBlochPeScene& pe_scene, int view_idx);

/// Scene 145 (Tab #101): Smartphone Lens Shape Atlas & Stray-Light Ghost Lab.
/// Nine classic converging & diverging singlet form factors rendered as half-cutaway crystal glass
/// (`kOpticsGlassFS`), with volumetric glowing meridional ray tubes (`kOpticsBeamFS`), live
/// iridescent Bayer CMOS sensor die (`kCmosSensorFS`), dynamic iris blades, and virtual focus /
/// Fresnel ghost paths.
struct LensShapeAtlasPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Group> rig_group;
  std::shared_ptr<fs::Mesh> lens_mesh;
  std::shared_ptr<fs::Mesh> rays_mesh;
  std::shared_ptr<fs::Mesh> ghost_mesh;
  std::shared_ptr<fs::Group> sensor_group;
  std::shared_ptr<fs::Mesh> sensor_plane;
  std::shared_ptr<fs::Mesh> virtual_focus_ring;
  std::shared_ptr<fs::Mesh> paraxial_marker;
  std::shared_ptr<fs::Mesh> marginal_marker;
  std::shared_ptr<fs::Mesh> stop_top_blade;
  std::shared_ptr<fs::Mesh> stop_bot_blade;
  fs::UniformPtr glass_tint_u;
  fs::UniformPtr glass_params_u;
  fs::UniformPtr beam_time_u;
  fs::UniformPtr cmos_spot_u;
  fs::UniformPtr cmos_time_u;
  fs::UniformPtr lens_params_u;
  double geom_cache_hash = -1.0;
  int view_mode = 0;  // 0 = 3/4 cutaway hero, 1 = side elevation, 2 = axial caustic close-up
};

[[nodiscard]] LensShapeAtlasPeScene buildLensShapeAtlas3DPEScene(const LensShapeAtlasGhost3DSolver& sim);
void syncLensShapeAtlas3DPEScene(LensShapeAtlasPeScene& pe_scene, const LensShapeAtlasGhost3DSolver& sim);
void setLensShapeAtlasCameraView(LensShapeAtlasPeScene& pe_scene, int view_idx);

/// Scene 146 (Tab #102): Unscripted Millimeter-Scale WTC 1 / WTC 2 & Boeing 767-200ER
/// 4-Stage Forensic Multiphysics Simulator (NIST NCSTAR 1-1..1-8).
struct WtcMegasimPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> sky_dome_mesh;
  std::shared_ptr<fs::Group> world_group;
  std::shared_ptr<fs::Mesh> lower_facade_mesh;
  std::shared_ptr<fs::Mesh> lower_core_mesh;
  std::shared_ptr<fs::Group> upper_block_group;
  std::shared_ptr<fs::Mesh> upper_facade_mesh;
  std::shared_ptr<fs::Mesh> upper_core_mesh;
  std::shared_ptr<fs::Mesh> aircraft_mesh;
  std::shared_ptr<fs::Mesh> debris_mesh;
  std::shared_ptr<fs::Mesh> particles_mesh;
  fs::UniformPtr plume_time_u;
  double static_cache_hash = -1.0;
  double dynamic_cache_hash = -1.0;
  int split_floor_idx = 95;
  int view_mode = 0;  // 0=Manhattan Hero, 1=Impact Macro, 2=Core & Truss X-Ray Cutaway, 3=Plaza Looking Up
};

[[nodiscard]] WtcMegasimPeScene buildWtcMegasim3DPEScene(const WtcMegasim3DSolver& sim);
void syncWtcMegasim3DPEScene(WtcMegasimPeScene& pe_scene, const WtcMegasim3DSolver& sim);
void setWtcMegasimCameraView(WtcMegasimPeScene& pe_scene, const WtcMegasim3DSolver& sim, int view_idx);

/// Scene 147 (Tab #103): Real-Time 3D Photorealistic Burning Paper Lab (adapted from nk412/burn, MIT).
/// 0.4 mm 2D burn field (conduction, wind-leaned flame climb, pyrolysis, scorch, yellow-brown stain,
/// chamfer distance holes & cracks) + 1.72 mm PBD deformable sheet (buckling, limpness, shrink, curl,
/// tearing, detached 6-DOF burning flakes) + GPU 3D volumetric flame raymarcher + folded smoke wisps +
/// ember/ash streaks + 8-block firelight!
struct PaperBurnPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Camera> camera;
  std::shared_ptr<fs::Mesh> sheet_mesh;
  std::shared_ptr<fs::Mesh> flake_mesh;
  std::shared_ptr<fs::Mesh> flame_volume_mesh;
  std::shared_ptr<fs::Mesh> wisp_mesh;
  std::shared_ptr<fs::Points> speck_points;
  fs::LightPtr fire_light;
  fs::TexturePtr burn_tex_a;      // nx x ny RGBA32F: R=T, G=F, B=C, A=S
  fs::TexturePtr burn_tex_b;      // nx x ny RGBA32F: R=Y, G=D, B=0, A=1
  fs::TexturePtr surface_tex;     // 256x256 RGBA8 procedural paper grain slope map
  fs::TexturePtr flame_vol_tex;   // 16x24x12 RGBA8 3D gas/flame volume
  fs::TexturePtr wall_light_tex;  // 64x48 RGBA8 firelight map
  fs::UniformPtr sheet_params_u;
  fs::UniformPtr flame_params_u;
  fs::UniformPtr wisp_time_u;
  fs::UniformPtr speck_time_u;
  std::size_t static_sheet_indices_size = 0;
  int view_mode = 0;  // 0=Studio Hero 3/4, 1=Macro Char & Flame Edge, 2=Holes vs Teal Wall, 3=Side Curl & Flakes
};

[[nodiscard]] PaperBurnPeScene buildPaperBurn3DPEScene(const PaperCombustion3DSolver& sim);
void syncPaperBurn3DPEScene(PaperBurnPeScene& pe_scene, const PaperCombustion3DSolver& sim);
void setPaperBurnCameraView(PaperBurnPeScene& pe_scene, const PaperCombustion3DSolver& sim, int view_idx);

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
