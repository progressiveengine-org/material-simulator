# SPDX-License-Identifier: AGPL-3.0-only
#
# Material Simulator - Real-time & high-precision multiphysics materials simulator
# built on Progressive Engine (C++26, Native + WebAssembly).

cmake_minimum_required(VERSION 3.20)
project(material-simulator VERSION 0.1.0 LANGUAGES CXX C)

if(NOT DEFINED CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 26)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(MS_TESTS "Build Material Simulator unit tests" ON)
option(MS_WITH_ENGINE "Link Progressive Engine submodule when initialized" ON)
option(MS_WASM_PE_3D "Build Progressive Engine WebGL2 3D Viewport WASM app (Emscripten)" ${EMSCRIPTEN})
option(MS_WASM_PTHREADS "Enable Emscripten pthreads + SharedArrayBuffer (matches PE fs::ThreadPool)" OFF)

set(MS_WARN -Wall -Wextra -Wpedantic -Wno-unused-parameter)

set(MS_ENGINE_AVAILABLE FALSE)
if(MS_WITH_ENGINE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/CMakeLists.txt")
  set(PE_WASM ${MS_WASM_PE_3D} CACHE BOOL "Build Progressive Engine for Emscripten WebGL2" FORCE)
  set(PE_TESTS OFF CACHE BOOL "Disable Progressive Engine tests in host build" FORCE)
  add_subdirectory(external/progressive-engine)
  set(MS_ENGINE_AVAILABLE TRUE)
endif()

set(MS_PHYSICS_SOURCES
  src/io/vtk_exporter.cpp
  src/materials/material_catalog.cpp
  src/materials/constitutive_models.cpp
  src/materials/material_registry.cpp
  src/physics/acoustics_modal_ndt_solver.cpp
  src/physics/adaptive_exact_compare_solver.cpp
  src/physics/adaptive_fem_v2_solver.cpp
  src/physics/alloy_designer_chem_v2_solver.cpp
  src/physics/arch_topo_seismic_solver.cpp
  src/physics/architecture_3d_solver.cpp
  src/physics/armor_range_3d_builder.cpp
  src/physics/asphalt_frost_convoy_3d_solver.cpp
  src/physics/assembly_contact_solver.cpp
  src/physics/atomistic_eam_tersoff_cpfem_solver.cpp
  src/physics/automotive_studio_solver.cpp
  src/physics/automotive_workshop_v2_solver.cpp
  src/physics/ballistics_3d_tank_solver.cpp
  src/physics/ballistics_composite_v4_solver.cpp
  src/physics/ballistics_v2_heat_hefrag_solver.cpp
  src/physics/bending_crack_forecast.cpp
  src/physics/blast_3d_combustion_solver.cpp
  src/physics/blast_euler_fsi_solver.cpp
  src/physics/bridge_mechanics_3d_solver.cpp
  src/physics/building_collapse_soil_solver.cpp
  src/physics/building_izba_collapse_3d_solver.cpp
  src/physics/cad_drop_fracture_3d_solver.cpp
  src/physics/cad_step_tet_mesher.cpp
  src/physics/cad_tet_mesher_bench.cpp
  src/physics/civil_asphalt_blast_solver.cpp
  src/physics/civil_building_asphalt_v3_solver.cpp
  src/physics/cnc_5axis_gcode_solver.cpp
  src/physics/cnc_contour_3d_solver.cpp
  src/physics/cnc_voxel_chip_3d_solver.cpp
  src/physics/cohesive_fracture_3d_solver.cpp
  src/physics/progressive_fracture_solver.cpp
  src/physics/ballistics_armor_solver.cpp
  src/physics/drivetrain_gear_solver.cpp
  src/physics/crt_electron_optics_solver.cpp
  src/physics/crt_v2_devices_solver.cpp
  src/physics/devices_xray_crt3_solver.cpp
  src/physics/drivesim_map_editor_bridge.cpp
  src/physics/drivesim_roadside_impact_3d_solver.cpp
  src/physics/drivesim_transit_stop_3d_solver.cpp
  src/physics/electromagnetics_fdtd_solver.cpp
  src/physics/em_devices_battery_bga_solver.cpp
  src/physics/em_laser_quantum_3d_solver.cpp
  src/physics/exact_job_replay_engine.cpp
  src/physics/fatigue_creep_corrosion_solver.cpp
  src/physics/fluid_3d_phase_solver.cpp
  src/physics/forming_forging_studio_solver.cpp
  src/physics/fsi_leidenfrost_flutter_solver.cpp
  src/physics/glass_fracture_3d_solver.cpp
  src/physics/generative_design_vv2_solver.cpp
  src/physics/hpdc_solidification_solver.cpp
  src/physics/hydraulic_press_crash_3d_solver.cpp
  src/physics/hydraulic_press_sota_9_solver.cpp
  src/physics/renault_ft_ballistics_5_solver.cpp
  src/physics/structural_collapse_rebar_3d_solver.cpp
  src/physics/tree_blast_wave_3d_solver.cpp
  src/physics/urban_blast_wave_3d_solver.cpp
  src/physics/underground_blast_3d_solver.cpp
  src/physics/kilometer_rift_3d_solver.cpp
  src/physics/deep_armor_penetration_3d_solver.cpp
  src/physics/zob_baunatal_railing_3d_solver.cpp
  src/physics/pressurized_tank_bleve_3d_solver.cpp
  src/physics/rail_derailment_3d_solver.cpp
  src/physics/armor_regime_tester_3d_solver.cpp
  src/physics/shaped_charge_era_3d_solver.cpp
  src/physics/spall_liner_rubber_3d_solver.cpp
  src/physics/hydrodynamic_ram_3d_solver.cpp
  src/physics/thermal_ablation_shock_3d_solver.cpp
  src/physics/granular_sandbags_3d_solver.cpp
  src/physics/bullet_collision_3d_solver.cpp
  src/physics/chladni_cymatics_3d_solver.cpp
  src/physics/ipc_contact_barrier_3d_solver.cpp
  src/physics/surface_tension_oobleck_3d_solver.cpp
  src/physics/pc_airflow_cooling_3d_solver.cpp
  src/physics/salt_crystal_growth_3d_solver.cpp
  src/physics/fire_pyrolysis_collapse_3d_solver.cpp
  src/physics/ferrofluid_lenz_3d_solver.cpp
  src/physics/wood_combustion_longterm_3d_solver.cpp
  src/physics/air_fluid_3d_solver.cpp
  src/physics/volcanic_lava_3d_solver.cpp
  src/physics/liquid_metals_3d_solver.cpp
  src/physics/solar_surface_3d_solver.cpp
  src/physics/m249_meltdown_3d_solver.cpp
  src/physics/smartphone_optics_3d_solver.cpp
  src/physics/supersonic_schlieren_3d_solver.cpp
  src/physics/dielectric_breakdown_3d_solver.cpp
  src/physics/soap_film_optics_3d_solver.cpp
  src/physics/black_hole_gr_3d_solver.cpp
  src/physics/quantum_wavepacket_3d_solver.cpp
  src/physics/sonoluminescence_cavitation_3d_solver.cpp
  src/physics/superconductor_levitation_3d_solver.cpp
  src/physics/atmospheric_optics_aurora_3d_solver.cpp
  src/physics/tokamak_plasma_fusion_3d_solver.cpp
  src/physics/crystal_birefringence_3d_solver.cpp
  src/physics/fluid_instabilities_lif_3d_solver.cpp
  src/physics/gravitational_waves_3d_solver.cpp
  src/physics/acoustic_levitation_3d_solver.cpp
  src/physics/reaction_diffusion_3d_solver.cpp
  src/physics/lhc_higgs_calorimeter_3d_solver.cpp
  src/physics/origami_auxetic_3d_solver.cpp
  src/physics/seismic_tmd_3d_solver.cpp
  src/physics/double_pendulum_chaos_3d_solver.cpp
  src/physics/metamaterial_cloak_fdtd_3d_solver.cpp
  src/physics/atmospheric_reentry_3d_solver.cpp
  src/physics/galaxy_merger_nbody_3d_solver.cpp
  src/physics/lens_shape_atlas_ghost_3d_solver.cpp
  src/physics/quantum_computing_bloch_3d_solver.cpp
  src/physics/wtc_structural_catalog.cpp
  src/physics/wtc_megasim_3d_solver.cpp
  src/physics/paper_combustion_3d_solver.cpp
  src/physics/implicit_fem_phase_field_3d.cpp
  src/physics/interactive_crt_v5_solver.cpp
  src/physics/inverse_calibration_solver.cpp
  src/physics/lab_curve_fitting_studio_solver.cpp
  src/physics/machining_joining_v3_solver.cpp
  src/physics/manufacturing_fibers_solver.cpp
  src/physics/manufacturing_slm_forming_solver.cpp
  src/physics/maxwell_3d_pic_induction_solver.cpp
  src/physics/megastructures_geomech_3d_solver.cpp
  src/physics/metal_tube_shell_3d_solver.cpp
  src/physics/continuum_fem_fracture_solver.cpp
  src/physics/multiphysics_continuum_extensions.cpp
  src/physics/multiscale_cpfem_md_dft_solver.cpp
  src/physics/mpm_3d_continuum_solver.cpp
  src/physics/mpm_and_3d_plasticity_solver.cpp
  src/physics/mpm_ballistics_impact_solver.cpp
  src/physics/mpm_metal_cutting_solver.cpp
  src/physics/naval_aerospace_extreme_3d_solver.cpp
  src/physics/phase_field_3d_xfem_solver.cpp
  src/physics/plasma_chemistry_solver.cpp
  src/physics/powertrain_cutaway_3d_solver.cpp
  src/physics/press_multilayer_v3_solver.cpp
  src/physics/quantum_dft_phonon_bio_solver.cpp
  src/physics/quantum_dft_reaxff_ddd_solver.cpp
  src/physics/quantum_dftb_calphad_solver.cpp
  src/physics/quantum_tdse_fdtd_battery_3d_solver.cpp
  src/physics/quantum_v3_radiation_solver.cpp
  src/physics/road_pavement_v3_solver.cpp
  src/physics/scene_builder_physics.cpp
  src/physics/shells_ropes_composites_solver.cpp
  src/physics/soft_fiber_rope_paper_3d_solver.cpp
  src/physics/soft_paper_textile_dem_solver.cpp
  src/physics/sparse_fem_modal_3d_solver.cpp
  src/physics/structural_codecheck_cad_3d_solver.cpp
  src/physics/tank_xray_ballistics_3d_solver.cpp
  src/physics/tet10_contact_fem_solver.cpp
  src/physics/thermochem_cea_solver.cpp
  src/physics/unified_destruction_sandbox_3d_solver.cpp
  src/physics/unified_multiphysics_kernel.cpp
  src/physics/unified_sandbox_sensors_solver.cpp
  src/physics/vehicle_chassis_fatigue_3d_solver.cpp
  src/physics/virtual_material_lab_solver.cpp
  src/physics/vv_benchmark_suite.cpp
  src/physics/working_devices_v4_solver.cpp
  src/render/marching_cubes_3d.cpp
  src/render/pe_scene_bridge.cpp
  src/render/pe_visual_materials.cpp
)

if(MS_WASM_PE_3D)
  set(CMAKE_CXX_EXTENSIONS ON)
  add_executable(pe_3d_viewport
    src/wasm/pe_3d_viewport_wasm.cpp
    ${MS_PHYSICS_SOURCES}
    src/render/pe_quasiray_bridge.cpp
    external/progressive-engine/src/gi/bvh.cpp
    ${PE_WASM_SOURCES}
  )
  target_include_directories(pe_3d_viewport PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
  )
  target_include_directories(pe_3d_viewport SYSTEM PRIVATE "${PE_INCLUDE_DIR}" "${PE_CONFIG_INCLUDE_DIR}")
  target_compile_definitions(pe_3d_viewport PRIVATE MS_HAS_PROGRESSIVE_ENGINE=1 MS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_compile_options(pe_3d_viewport PRIVATE -O2 -msimd128 -Wall -Wextra -Wno-unused-parameter -fwasm-exceptions -sUSE_ZLIB=1)
  set_target_properties(pe_3d_viewport PROPERTIES OUTPUT_NAME "pe_3d_viewport" SUFFIX ".js")
  target_link_options(pe_3d_viewport PRIVATE
    -O2 -msimd128 -fwasm-exceptions -sUSE_ZLIB=1
    "SHELL:-s WASM=1"
    "SHELL:-s MODULARIZE=1"
    "SHELL:-s EXPORT_NAME=createPe3DViewport"
    "SHELL:-s MIN_WEBGL_VERSION=2"
    "SHELL:-s MAX_WEBGL_VERSION=2"
    "SHELL:-s ALLOW_MEMORY_GROWTH=1"
    "SHELL:-s INITIAL_MEMORY=67108864"
    "SHELL:-s STACK_SIZE=2097152"
    "SHELL:-s ENVIRONMENT=web"
    "SHELL:-s EXIT_RUNTIME=0"
    "SHELL:-s EXPORTED_FUNCTIONS=['_main','_malloc','_free']"
    "SHELL:-s EXPORTED_RUNTIME_METHODS=['ccall','cwrap','UTF8ToString','stringToUTF8','lengthBytesUTF8','HEAPU8','HEAPF32','HEAPF64','HEAP32']"
    "SHELL:-s EXPORT_EXCEPTION_HANDLING_HELPERS=1"
    "SHELL:-s ASSERTIONS=0"
  )
  if(MS_WASM_PTHREADS)
    target_compile_options(pe_3d_viewport PRIVATE -pthread)
    target_link_options(pe_3d_viewport PRIVATE
      -pthread
      "SHELL:-s PTHREAD_POOL_SIZE=4"
      "SHELL:-s PTHREAD_POOL_SIZE_STRICT=0"
      "SHELL:-s ENVIRONMENT=web,worker"
    )
  endif()
  foreach(lib IN LISTS PE_WASM_JS_LIBS)
    target_link_options(pe_3d_viewport PRIVATE "SHELL:--js-library ${lib}")
  endforeach()
  set_property(TARGET pe_3d_viewport APPEND PROPERTY LINK_DEPENDS ${PE_WASM_JS_LIBS})
  return()
endif()

add_library(ms_core STATIC
  ${MS_PHYSICS_SOURCES}
  src/wasm/ms_wasm_api.cpp
)
target_include_directories(ms_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)
target_compile_definitions(ms_core PUBLIC MS_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(ms_core PRIVATE ${MS_WARN})

# Clean additive CMake target for downstream Progressive Engine simulators
# (driving-simulator.cpp, body-simulator, and custom multiphysics apps).
add_library(pe_physics_mat ALIAS ms_core)

find_package(Threads REQUIRED)
target_link_libraries(ms_core PUBLIC Threads::Threads)

if(MS_ENGINE_AVAILABLE AND TARGET pe_engine)
  target_sources(ms_core PRIVATE
    src/render/pe_quasiray_bridge.cpp
    "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src/gi/bvh.cpp")
  target_include_directories(ms_core SYSTEM PUBLIC "${PE_INCLUDE_DIR}" "${PE_CONFIG_INCLUDE_DIR}")
  if(APPLE)
    target_link_libraries(ms_core PUBLIC ${PE_LAYERS})
  else()
    string(REPLACE ";" "," ms_pe_group "${PE_LAYERS}")
    target_link_libraries(ms_core PUBLIC "$<LINK_GROUP:RESCAN,${ms_pe_group}>")
  endif()
  target_compile_definitions(ms_core PUBLIC MS_HAS_PROGRESSIVE_ENGINE=1)
else()
  target_sources(ms_core PRIVATE
    src/render/pe_quasiray_bridge.cpp
    "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src/gi/bvh.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src/core/threadpool.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src/physics/pe_destructible_world.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src/physics/pe_glass_fracture.cpp")
  target_include_directories(ms_core SYSTEM PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/src")
  target_compile_definitions(ms_core PUBLIC MS_HAS_PROGRESSIVE_ENGINE=0)
endif()

# Native Multi-Threaded High-Precision Offline CLI (`ms_cli`) with optional OpenMP
find_package(OpenMP QUIET)
add_executable(ms_cli src/cli/ms_cli_main.cpp)
target_link_libraries(ms_cli PRIVATE pe_physics_mat)
target_compile_options(ms_cli PRIVATE ${MS_WARN})
if(OpenMP_CXX_FOUND)
  target_link_libraries(ms_cli PRIVATE OpenMP::OpenMP_CXX)
endif()

if(MS_TESTS)
  enable_testing()
  foreach(t
      material_invariants_test
      constitutive_models_test
      progressive_fracture_test
      ballistics_drivetrain_test
      crt_hpdc_pe_scene_test
      pe_offscreen_render_and_registry_test
      continuum_fem_fracture_test
      multiphysics_continuum_test
      mpm_and_3d_plasticity_test
      civil_asphalt_blast_test
      pe_physics_mat_facade_test
      manufacturing_fibers_test
      electromagnetics_fdtd_test
      multiscale_cpfem_md_dft_test
      mpm_metal_cutting_test
      mpm_ballistics_and_3d_scenes_test
      architecture_3d_and_cnc_contour_test
      implicit_fem3d_and_mpm3d_test
      blast_fsi_and_maxwell3d_test
      atomistic_cpfem_multiphysics_test
      visual_rendering_pipeline_test
      world_builder_water3d_blast3d_cli_test
      assembly_and_cohesive3d_test
      mega_wave_2_to_10_test
      mega_release_3_0_test
      mega_release_4_0_test
      mega_release_5_0_test
      bridge_mechanics_3d_test
      mega_release_6_0_test
      ecosystem_downstream_integration_test
      mega_release_7_0_test
      mega_release_8_0_test
      tube_and_roadside_destruction_test
      drivesim_transit_stop_test
      glass_fracture_3d_test
      hydraulic_press_sota_9_test
      renault_ft_ballistics_5_test
      structural_collapse_rebar_3d_test
      tree_blast_wave_3d_test
      urban_blast_wave_3d_test
      underground_blast_3d_test
      kilometer_rift_3d_test
      deep_armor_penetration_3d_test
      zob_baunatal_railing_3d_test
      pe_destructible_world_test
      pressurized_tank_bleve_3d_test
      rail_derailment_3d_test
      armor_regime_tester_3d_test
      shaped_charge_era_3d_test
      spall_liner_rubber_3d_test
      hydrodynamic_ram_3d_test
      thermal_ablation_shock_3d_test
      granular_sandbags_3d_test
      bullet_collision_3d_test
      chladni_cymatics_3d_test
      quasiray_gi_bridge_test
      ipc_contact_barrier_3d_test
      surface_tension_oobleck_3d_test
      pc_airflow_cooling_3d_test
      salt_crystal_growth_3d_test
      fire_pyrolysis_collapse_3d_test
      ferrofluid_lenz_3d_test
      wood_combustion_longterm_3d_test
      air_fluid_3d_test
      paper_combustion_3d_test
      volcanic_lava_3d_test
      liquid_metals_3d_test
      solar_surface_3d_test
      m249_meltdown_3d_test
      smartphone_optics_3d_test
      supersonic_schlieren_3d_test
      dielectric_breakdown_3d_test
      soap_film_optics_3d_test
      black_hole_gr_3d_test
      quantum_wavepacket_3d_test
      sonoluminescence_cavitation_3d_test
      superconductor_levitation_3d_test
      atmospheric_optics_aurora_3d_test
      tokamak_plasma_fusion_3d_test
      crystal_birefringence_3d_test
      fluid_instabilities_lif_3d_test
      gravitational_waves_3d_test
      acoustic_levitation_3d_test
      reaction_diffusion_3d_test
      lhc_higgs_calorimeter_3d_test
      origami_auxetic_3d_test
      seismic_tmd_3d_test
      double_pendulum_chaos_3d_test
      metamaterial_cloak_fdtd_3d_test
      atmospheric_reentry_3d_test
      galaxy_merger_nbody_3d_test
      lens_shape_atlas_ghost_3d_test
      quantum_computing_bloch_3d_test
      wtc_megasim_3d_test)
    add_executable(ms_${t} tests/${t}.cpp)
    target_link_libraries(ms_${t} PRIVATE pe_physics_mat)
    target_compile_options(ms_${t} PRIVATE ${MS_WARN})
    add_test(NAME ms_${t} COMMAND ms_${t})
  endforeach()
endif()
