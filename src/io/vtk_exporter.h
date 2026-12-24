// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <string>
#include <utility>
#include <vector>

#include "physics/assembly_contact_solver.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/blast_3d_combustion_solver.h"
#include "physics/cohesive_fracture_3d_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/tet10_contact_fem_solver.h"

namespace ms {

/// Exports ParaView-compatible Legacy VTK 4.2 ASCII datasets directly from live C++26 solvers
/// (shared between Browser WASM one-click export and Native High-Precision Offline CLI `ms_cli`).
class VtkExporter {
 public:
  /// Exports 3D Implicit Hex8 FEM + Phase-Field Fracture mesh (`DATASET UNSTRUCTURED_GRID`, VTK_HEXAHEDRON=12).
  [[nodiscard]] static std::string exportFem3D(const ImplicitFemPhaseField3DSolver& solver);

  /// Exports 3D Multi-Material MLS-MPM continuum particles (`DATASET POLYDATA` + velocity/T/strain/damage).
  [[nodiscard]] static std::string exportMpm3D(const MlsMpm3DContinuumSolver& solver);

  /// Exports 3D Water / Ice / Steam hydrodynamics particles (`DATASET POLYDATA` + phase/T/P/velocity).
  [[nodiscard]] static std::string exportFluid3D(const Fluid3DPhaseSolver& solver);

  /// Exports 3D Compressible MUSCL-HLLC Blast + Arrhenius Combustion volume (`DATASET STRUCTURED_POINTS`).
  [[nodiscard]] static std::string exportBlast3D(const Blast3DCombustionSolver& solver);

  /// Exports custom 3D World Builder elements (`DATASET UNSTRUCTURED_GRID` boxes + SF/stress).
  [[nodiscard]] static std::string exportBuilder3D(const SceneBuilderPhysics& builder);

  /// Exports Multi-Part 3D Assembly & Bolt/Weld Contact model (`DATASET UNSTRUCTURED_GRID`).
  [[nodiscard]] static std::string exportAssembly3D(const AssemblyContactSolver& assembly);

  /// Exports 3D Cohesive Fracture & Colliding 6-DOF Rigid Fragments (`DATASET UNSTRUCTURED_GRID`).
  [[nodiscard]] static std::string exportCohesiveFracture3D(const CohesiveFracture3DSolver& solver);

  /// Exports Unstructured 3D Tet10 Quadratic Tetrahedral Contact FEM (`VTK_QUADRATIC_TETRA = 24`).
  [[nodiscard]] static std::string exportTet10Contact3D(const Tet10ContactFemSolver& solver);

  /// Exports 3D HE-FRAG 180-shard cloud (`DATASET POLYDATA`) with mass, velocity & perforation flag.
  [[nodiscard]] static std::string exportHeFrag3D(const BallisticsV2HeatHeFragSolver& solver);

  /// Generates a ParaView `.pvd` XML time-series collection linking multiple `.vtk` frames.
  [[nodiscard]] static std::string exportPvdManifest(
      const std::vector<std::pair<double, std::string>>& frames);

  /// Exports tabular CSV telemetry summary for spreadsheets / Python post-processing.
  [[nodiscard]] static std::string exportFem3DCsv(const ImplicitFemPhaseField3DSolver& solver);
  [[nodiscard]] static std::string exportBuilder3DCsv(const SceneBuilderPhysics& builder);
};

}  // namespace ms
