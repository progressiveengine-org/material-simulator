// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

/// 2D node in the co-rotational triangular continuum finite element mesh.
struct FemNode2D {
  double x0 = 0.0;
  double y0 = 0.0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double fx_ext = 0.0;
  double fy_ext = 0.0;
  double mass = 0.0;
  bool fixed_x = false;
  bool fixed_y = false;
};

/// 2D Constant-Strain Triangle (CST) element with co-rotational polar decomposition
/// and Bažant crack-band Griffith energy-regularized continuum fracture damage.
struct FemTriElement2D {
  std::array<std::size_t, 3> nodes{0, 0, 0};
  // Precomputed inverse rest edge matrix Dm^{-1} (row-major 2x2)
  std::array<double, 4> dm_inv{1.0, 0.0, 0.0, 1.0};
  double rest_area_m2 = 0.0;
  double rest_volume_m3 = 0.0;
  double char_length_m = 0.0;  // Crack-band width h_e = sqrt(2 * A_0)

  // Live continuum state & fracture telemetry
  double max_principal_stress_pa = 0.0;
  double min_principal_stress_pa = 0.0;
  double von_mises_stress_pa = 0.0;
  double safety_factor = 100.0;
  double kappa_max = 0.0;      // Irreversible peak equivalent tensile strain
  double damage = 0.0;         // Continuum damage D in [0, 1]
  bool fractured = false;      // True when D >= 0.99 (full tensile rupture)
};

struct ContinuumBeam2DConfig {
  double length_m = 1.50;
  double height_m = 0.16;
  double depth_m = 1.00;
  int nx = 16;                 // Quads along length (crossed-quad -> 4 triangles per quad)
  int ny = 4;                  // Quads along thickness
  bool plane_stress = true;    // True for thin beams/slabs; false for plane strain
  bool enable_fracture = true;
  bool include_gravity = true;
  double top_surface_pressure_pa = 0.0;  // Downward distributed pressure on top edge [Pa]
  SimulationMode mode = SimulationMode::RealTime;
};

struct ContinuumStepSummary2D {
  double time_s = 0.0;
  int substeps_executed = 0;
  double tip_deflection_m = 0.0;       // Mean vertical displacement at x = L (downward positive)
  double max_von_mises_pa = 0.0;
  double max_principal_tensile_pa = 0.0;
  double min_safety_factor = 100.0;
  double kinetic_energy_j = 0.0;
  double max_nodal_residual_n = 0.0;
  std::size_t damaged_elements = 0;
  std::size_t fractured_elements = 0;
  bool crack_initiated = false;
  bool through_thickness_rupture = false;
};

/// Dual-mode 2D Co-Rotational Triangular FEM + Bažant-Griffith Energy Fracture Solver.
/// Uses crossed-quad triangulation to eliminate directional shear-locking bias,
/// exact closed-form 2D polar decomposition (frame-invariant under large rotations),
/// tension-compression spectral stress split, and automatic CFL substepping.
class ContinuumFem2DSolver {
 public:
  ContinuumFem2DSolver(const MaterialSpec& mat, const ContinuumBeam2DConfig& cfg);

  /// Applies a uniform rigid-body rotation [rad] about the origin to all current nodal
  /// positions (useful for validating exact co-rotational frame invariance).
  void applyRigidRotation(double angle_rad) noexcept;

  /// Updates top downward distributed pressure [Pa] dynamically during simulation.
  void setTopSurfacePressurePa(double pressure_pa) noexcept;

  /// Advances explicit/semi-implicit CFL-substepped continuum mechanics by `dt_s` seconds.
  ContinuumStepSummary2D step(double dt_s);

  /// Converges the continuum mesh to static equilibrium via kinetic-damping dynamic
  /// relaxation (useful for High-Precision static deflection & safety-factor analysis).
  ContinuumStepSummary2D relaxToEquilibrium(int max_steps = 4000, double residual_tol_rel = 1e-4);

  /// Recomputes element stresses/strains/damage at current nodal positions without moving nodes.
  ContinuumStepSummary2D evaluateCurrentState();

  [[nodiscard]] const ContinuumBeam2DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<FemNode2D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<FemTriElement2D>& elements() const noexcept { return elements_; }

 private:
  void buildCrossedQuadCantileverMesh();
  void rebuildExternalLoads();
  void computeInternalForces(std::vector<double>& fx_int, std::vector<double>& fy_int, bool update_damage);
  [[nodiscard]] double computeStableSubstepDt() const noexcept;
  [[nodiscard]] ContinuumStepSummary2D summarize(
      int substeps,
      const std::vector<double>& fx_int,
      const std::vector<double>& fy_int) const noexcept;

  MaterialSpec mat_;
  ContinuumBeam2DConfig cfg_;
  double mu_pa_ = 0.0;
  double lambda_eff_pa_ = 0.0;
  double min_altitude_m_ = 1e-3;
  double time_s_ = 0.0;
  std::vector<FemNode2D> nodes_;
  std::vector<FemTriElement2D> elements_;
  std::vector<std::size_t> top_edge_nodes_;
  std::vector<std::size_t> tip_edge_nodes_;
};

/// 3D node in a tetrahedral (`Tet4`) co-rotational continuum mesh.
struct FemNode3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double mass = 0.0;
  bool fixed_x = false;
  bool fixed_y = false;
  bool fixed_z = false;
};

/// 3D 4-node linear tetrahedron with exact 3D polar decomposition (F = R * S).
struct FemTetElement3D {
  std::array<std::size_t, 4> nodes{0, 0, 0, 0};
  std::array<double, 9> dm_inv{};   // Row-major 3x3 Dm^{-1}
  std::array<double, 4> q_rot{0.0, 0.0, 0.0, 1.0};  // Warm-started quaternion (x,y,z,w)
  double rest_volume_m3 = 0.0;
  double von_mises_stress_pa = 0.0;
  double axial_stress_yy_pa = 0.0;
};

struct ContinuumBlock3DConfig {
  double width_x_m = 0.06;
  double height_y_m = 0.06;
  double depth_z_m = 0.06;
  int nx = 3;
  int ny = 3;
  int nz = 3;
  SimulationMode mode = SimulationMode::HighPrecision;
};

struct ContinuumSummary3D {
  double mean_axial_stress_yy_pa = 0.0;
  double max_von_mises_pa = 0.0;
  double lateral_strain_xx = 0.0;
  double lateral_strain_zz = 0.0;
  double effective_poisson_ratio = 0.0;
  double max_nodal_residual_n = 0.0;
};

/// 3D Co-Rotational `Tet4` Continuum Elasticity Solver with 5-tet conformal cube
/// decomposition and Müller (2016) quaternion polar decomposition for exact 3D
/// large-rotation invariance.
class ContinuumTet3DSolver {
 public:
  ContinuumTet3DSolver(const MaterialSpec& mat, const ContinuumBlock3DConfig& cfg);

  /// Applies a rigid 3D rotation around the Z axis to validate 3D frame invariance.
  void applyRigidRotationZ(double angle_rad) noexcept;

  /// Prescribes uniaxial vertical engineering strain `eps_yy` (negative = compression)
  /// on the top face (y = H) while leaving lateral X/Z faces traction-free so Poisson
  /// lateral expansion develops naturally.
  void prescribeUniaxialStrainY(double eps_yy) noexcept;

  /// Evaluates current stresses and nodal internal forces without updating positions.
  ContinuumSummary3D evaluateCurrentState();

  /// Converges free 3D degrees of freedom to static equilibrium via kinetic-damping
  /// dynamic relaxation.
  ContinuumSummary3D relaxToEquilibrium(int max_steps = 2500);

  [[nodiscard]] const std::vector<FemNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<FemTetElement3D>& elements() const noexcept { return elements_; }

 private:
  void buildConformal5TetMesh();
  void computeInternalForces(std::vector<double>& fx, std::vector<double>& fy, std::vector<double>& fz);
  [[nodiscard]] double computeStableSubstepDt() const noexcept;
  [[nodiscard]] ContinuumSummary3D summarize(
      const std::vector<double>& fx,
      const std::vector<double>& fy,
      const std::vector<double>& fz) const noexcept;

  MaterialSpec mat_;
  ContinuumBlock3DConfig cfg_;
  double mu_pa_ = 0.0;
  double lambda_pa_ = 0.0;
  double min_edge_m_ = 1e-3;
  double prescribed_eps_yy_ = 0.0;
  std::vector<FemNode3D> nodes_;
  std::vector<FemTetElement3D> elements_;
};

}  // namespace ms
