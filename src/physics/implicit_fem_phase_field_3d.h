// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

/// Compressed Sparse Row (CSR) symmetric positive-definite linear operator
/// with Jacobi-preconditioned Conjugate Gradient (PCG) solver for implicit 3D FEM.
struct CsrMatrix {
  int n = 0;
  std::vector<int> row_ptr;
  std::vector<int> col_idx;
  std::vector<double> values;

  void matVec(const std::vector<double>& x, std::vector<double>& y) const;
  [[nodiscard]] std::vector<double> diagonal() const;
};

struct PcgSolveResult {
  int iterations = 0;
  double relative_residual = 0.0;
  bool converged = false;
};

/// Solves `A * x = b` for SPD `CsrMatrix` using Jacobi-preconditioned Conjugate Gradient.
[[nodiscard]] PcgSolveResult solveCsrPcg(
    const CsrMatrix& A,
    const std::vector<double>& b,
    std::vector<double>& x,
    int max_iters = 600,
    double rel_tol = 1.0e-7);

/// Built-in 3D CAD benchmark geometries for implicit Hex8 + Phase-Field fracture.
enum class ImplicitFemPreset3D : std::uint8_t {
  CantileverBeam3D = 0,       // Unnotched 3D benchmark beam (Euler-Bernoulli/Timoshenko verification)
  NotchedBeam3D = 1,          // 3D Single-Edge Notched Beam (SENB mode-I phase-field crack growth)
  DifferentialGearTooth3D = 2,// 3D involute gear tooth + root fillet under pitch-line tangential load
  LBracket3D = 3,             // Classic 3D L-bracket with re-entrant 90-deg corner crack initiation
  CustomStlObjMesh = 4,       // User-imported ASCII/Binary STL or Wavefront OBJ voxelized to Hex8
};

struct ImplicitFemNode3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double ux = 0.0, uy = 0.0, uz = 0.0;
  double phase_field_d = 0.0;  // Variational fracture phase-field d in [0=intact, 1=cracked]
  bool fixed_x = false;
  bool fixed_y = false;
  bool fixed_z = false;
};

struct FemHex8Element {
  std::array<int, 8> nodes{};  // Local Hex8 ordering: bottom (-z) CCW, then top (+z) CCW
  int gx = 0, gy = 0, gz = 0;
  double stiffness_scale = 1.0;      // Per-element E / E_ref ratio for multi-material assemblies
  double history_psi_plus_pa = 0.0;  // Irreversible Miehe/Amor tensile crack driving energy H [J/m^3]
  double phase_field_d = 0.0;        // Element mean phase-field damage [0, 1]
  double von_mises_pa = 0.0;         // Element centroid von Mises equivalent stress [Pa]
  double principal_max_pa = 0.0;     // Peak tensile stress estimate [Pa]
  double safety_factor = 100.0;
};

struct ImplicitFem3DConfig {
  ImplicitFemPreset3D preset = ImplicitFemPreset3D::NotchedBeam3D;
  double domain_lx_m = 0.24;
  double domain_ly_m = 0.08;
  double domain_lz_m = 0.06;
  int nx = 12;
  int ny = 5;
  int nz = 4;
  double applied_load_n = 18000.0;        // Total downward/tangential force on loaded face [N]
  double phase_field_length_scale_m = 0.0;// <= 0 auto-sets l_0 = 2.0 * dx
  int load_steps = 6;                     // Incremental staggered Newton/Phase-Field load steps
  int staggered_iters_per_step = 3;       // Alternating Elasticity <-> Phase-Field iterations
  bool enable_phase_field = true;
  SimulationMode mode = SimulationMode::RealTime;
};

struct ImplicitFem3DSummary {
  std::size_t node_count = 0;
  std::size_t element_count = 0;
  int total_pcg_iters = 0;
  double last_elastic_residual = 0.0;
  double last_phase_field_residual = 0.0;
  double max_displacement_mm = 0.0;
  double max_von_mises_mpa = 0.0;
  double max_phase_field_d = 0.0;
  double min_safety_factor = 100.0;
  std::size_t cracked_elements = 0;  // Elements with phase-field d >= 0.5
  bool converged = false;
};

/// Implicit 3D Nonlinear Hex8 Finite Element + Variational Phase-Field Fracture (Miehe/Amor AT2)
/// Solver with Sparse CSR PCG linear algebra and ASCII/Binary STL & Wavefront OBJ voxelizer.
class ImplicitFemPhaseField3DSolver {
 public:
  ImplicitFemPhaseField3DSolver(const MaterialSpec& mat, const ImplicitFem3DConfig& cfg = {});

  /// Parses an ASCII/Binary `.STL` or Wavefront `.OBJ` string and voxelizes it into a
  /// connected 3D `Hex8` finite element mesh, clamping `-X` and loading `+X`.
  bool loadCustomStlOrObj(std::string_view raw_mesh_data, int target_nx = 12);

  /// Loads a multi-material 3D assembly voxel grid with per-voxel stiffness ratios,
  /// explicit fixed support nodes, and an arbitrary 3D force vector `(fx, fy, fz)`.
  bool loadFromAssemblyVoxels(
      const std::vector<std::uint8_t>& active_mask,
      const std::vector<double>& stiffness_scale_mask,
      int nx, int ny, int nz,
      double x0, double y0, double z0,
      double lx, double ly, double lz,
      const std::vector<std::array<double, 6>>& support_aabbs,
      const std::vector<std::array<double, 6>>& load_aabbs,
      const std::array<double, 3>& total_force_n);

  /// Runs staggered implicit elasticity + Miehe AT2 phase-field fracture load stepping.
  ImplicitFem3DSummary solveIncremental(double load_scale = 1.0);

  /// Packs up to `max_elems` element centroids + dimensions + Mises MPa + phase-field d (8 floats/elem):
  /// `[cx, cy, cz, hx, hy, hz, mises_mpa, phase_field_d]` for zero-copy WASM rendering.
  [[nodiscard]] std::size_t packElementsForRender(
      float* out_buf,
      std::size_t max_elems,
      double disp_exag = 8.0) const noexcept;

  [[nodiscard]] const ImplicitFem3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<ImplicitFemNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<FemHex8Element>& elements() const noexcept { return elems_; }
  [[nodiscard]] double hx() const noexcept { return hx_; }
  [[nodiscard]] double hy() const noexcept { return hy_; }
  [[nodiscard]] double hz() const noexcept { return hz_; }
  [[nodiscard]] const ImplicitFem3DSummary& lastSummary() const noexcept { return last_summary_; }

 private:
  void buildPresetVoxelMask(std::vector<std::uint8_t>& active_mask);
  void buildMeshFromVoxelMask(const std::vector<std::uint8_t>& active_mask, int nx, int ny, int nz,
                              double x0, double y0, double z0, double lx, double ly, double lz);
  void precomputeReferenceHex8Matrices();
  void assembleAndSolveElasticity(double load_factor, int& io_iters, double& out_res, bool& out_ok);
  void updateElementStrainsAndHistory();
  void assembleAndSolvePhaseField(int& io_iters, double& out_res, bool& out_ok);

  MaterialSpec mat_;
  ImplicitFem3DConfig cfg_;

  double hx_ = 0.02, hy_ = 0.02, hz_ = 0.02;
  double lambda_pa_ = 0.0;
  double mu_pa_ = 0.0;
  double bulk_k_pa_ = 0.0;
  double gc_j_m2_ = 140.0;
  double l0_m_ = 0.04;

  // Precomputed 24x24 elasticity stiffness and 8x8 phase-field Laplacian/mass matrices
  std::array<double, 24 * 24> ke_ref_{};
  std::array<double, 8 * 8> l_pf_ref_{};
  std::array<double, 8 * 8> m_pf_ref_{};
  std::array<double, 8> rhs_pf_ref_{};
  // Precomputed centroid B-matrix gradients (dN/dx, dN/dy, dN/dz) for fast strain evaluation
  std::array<double, 8> dndx_c_{};
  std::array<double, 8> dndy_c_{};
  std::array<double, 8> dndz_c_{};

  std::vector<ImplicitFemNode3D> nodes_;
  std::vector<FemHex8Element> elems_;
  std::vector<int> loaded_nodes_;
  std::array<double, 3> custom_force_n_{0.0, 0.0, 0.0};
  bool use_custom_force_vec_ = false;
  ImplicitFem3DSummary last_summary_{};
};

[[nodiscard]] ImplicitFemPreset3D parseImplicitFemPreset3D(std::string_view preset_id) noexcept;

}  // namespace ms
