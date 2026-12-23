# SPDX-License-Identifier: AGPL-3.0-only
#
# Material Simulator - Real-time & high-precision multiphysics materials simulator
# built on Progressive Engine (C++26, Native + WebAssembly).

cmake_minimum_required(VERSION 3.20)
project(material-simulator VERSION 0.1.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 26)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(MS_TESTS "Build Material Simulator unit tests" ON)
option(MS_WITH_ENGINE "Link Progressive Engine submodule when initialized" ON)

set(MS_WARN -Wall -Wextra -Wpedantic -Wno-unused-parameter)

set(MS_ENGINE_AVAILABLE FALSE)
if(MS_WITH_ENGINE AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/progressive-engine/CMakeLists.txt")
  set(PE_TESTS OFF CACHE BOOL "Disable Progressive Engine tests in host build" FORCE)
  add_subdirectory(external/progressive-engine)
  set(MS_ENGINE_AVAILABLE TRUE)
endif()

add_library(ms_core STATIC
  src/materials/material_catalog.cpp
  src/materials/constitutive_models.cpp
  src/materials/material_registry.cpp
  src/physics/bending_crack_forecast.cpp
  src/physics/civil_asphalt_blast_solver.cpp
  src/physics/progressive_fracture_solver.cpp
  src/physics/ballistics_armor_solver.cpp
  src/physics/drivetrain_gear_solver.cpp
  src/physics/crt_electron_optics_solver.cpp
  src/physics/electromagnetics_fdtd_solver.cpp
  src/physics/hpdc_solidification_solver.cpp
  src/physics/manufacturing_fibers_solver.cpp
  src/physics/continuum_fem_fracture_solver.cpp
  src/physics/multiphysics_continuum_extensions.cpp
  src/physics/multiscale_cpfem_md_dft_solver.cpp
  src/physics/mpm_and_3d_plasticity_solver.cpp
  src/render/pe_scene_bridge.cpp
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
  target_include_directories(ms_core SYSTEM PUBLIC "${PE_INCLUDE_DIR}")
  if(APPLE)
    target_link_libraries(ms_core PUBLIC ${PE_LAYERS})
  else()
    string(REPLACE ";" "," ms_pe_group "${PE_LAYERS}")
    target_link_libraries(ms_core PUBLIC "$<LINK_GROUP:RESCAN,${ms_pe_group}>")
  endif()
  target_compile_definitions(ms_core PUBLIC MS_HAS_PROGRESSIVE_ENGINE=1)
else()
  target_compile_definitions(ms_core PUBLIC MS_HAS_PROGRESSIVE_ENGINE=0)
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
      multiscale_cpfem_md_dft_test)
    add_executable(ms_${t} tests/${t}.cpp)
    target_link_libraries(ms_${t} PRIVATE pe_physics_mat)
    target_compile_options(ms_${t} PRIVATE ${MS_WARN})
    add_test(NAME ms_${t} COMMAND ms_${t})
  endforeach()
endif()
