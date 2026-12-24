// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SparseFemBcMode : std::uint8_t {
  CantileverFixedFree = 0,
  SimplySupportedBeam = 1,
  ClampedClampedPlate = 2,
  TorqueTwistShaft = 3,
  PressureFaceBracket = 4,
};

enum class SparseFemPartPreset : std::uint8_t {
  CantileverBeam = 0,
  NotchedClevis = 1,
  SteppedGearShaft = 2,
  BridgeDeckSegment = 3,
  CustomImportedMesh = 4,
};

struct SparseFem3DConfig {
  SparseFemPartPreset preset = SparseFemPartPreset::CantileverBeam;
  SparseFemBcMode bc_mode = SparseFemBcMode::CantileverFixedFree;
  std::string material_name = "steel_4340_drivetrain";
  double young_gpa = 205.0;
  double poisson = 0.29;
  double density_kg_m3 = 7850.0;
  double yield_mpa = 792.0;
  double length_x_m = 0.60;
  double height_y_m = 0.12;
  double width_z_m = 0.08;
  double load_kn = 25.0;
  int nx = 6;
  int ny = 2;
  int nz = 2;
  bool tet10_quadratic = false;
  int pcg_max_iters = 600;
  double pcg_tol = 1e-7;
};

struct SparseFemNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double ux = 0.0, uy = 0.0, uz = 0.0;
  double mode1_x = 0.0, mode1_y = 0.0, mode1_z = 0.0;
  double von_mises_mpa = 0.0;
  bool fixed = false;
};

struct SparseFemTet4 {
  std::array<int, 4> n{0, 1, 2, 3};
  double volume_m3 = 0.0;
  double von_mises_mpa = 0.0;
  double sigma_1_mpa = 0.0;
  double sigma_3_mpa = 0.0;
  double safety_factor = 10.0;
};

struct ImportedMeshStats {
  std::string format = "preset";
  int triangles = 0;
  int vertices = 0;
  double bbox_x_m = 0.60;
  double bbox_y_m = 0.12;
  double bbox_z_m = 0.08;
  bool valid = true;
};

struct SparseFem3DSummary {
  int node_count = 0;
  int tet_count = 0;
  int active_dofs = 0;
  int nnz_csr = 0;
  int pcg_iterations = 0;
  double pcg_residual = 0.0;
  bool converged = false;
  double max_disp_mm = 0.0;
  double analytical_tip_mm = 0.0;
  double max_von_mises_mpa = 0.0;
  double min_safety_factor = 10.0;
  double strain_energy_j = 0.0;
  std::array<double, 4> modal_freq_hz{0.0, 0.0, 0.0, 0.0};
  double analytical_f1_hz = 0.0;
  std::string import_format = "preset";
  std::string status = "CONVERGED";
};

[[nodiscard]] SparseFemPartPreset parseSparseFemPreset(std::string_view name) noexcept;
[[nodiscard]] SparseFemBcMode parseSparseFemBcMode(std::string_view name) noexcept;

/// True 3D Sparse CSR Tet4/Tet10 Linear Elastic Finite Element & Modal Eigenvalue Solver:
///   - Parses Binary STL, ASCII STL, and glTF 2.0 / GLB binary meshes
///   - Assembles true global Sparse CSR stiffness matrix K (3*N x 3*N) via B^T D B V_e
///   - Solves K * u = f via Jacobi-Preconditioned Conjugate Gradient (PCG)
///   - Computes first 4 natural modal frequencies (K * phi = omega^2 * M * phi) via inverse iteration
///   - Exports ParaView XML UnstructuredGrid (.vtu) with displacements, stresses, and eigenmodes
class SparseFemModal3DSolver {
 public:
  explicit SparseFemModal3DSolver(const SparseFem3DConfig& cfg = {});

  [[nodiscard]] ImportedMeshStats importBinaryStl(const std::vector<std::uint8_t>& bytes);
  [[nodiscard]] ImportedMeshStats importAsciiStl(std::string_view text);
  [[nodiscard]] ImportedMeshStats importGlbOrGltf(const std::vector<std::uint8_t>& bytes);
  [[nodiscard]] SparseFem3DSummary solve();

  [[nodiscard]] std::string exportParaViewVtuXml() const;
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const SparseFem3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<SparseFemNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<SparseFemTet4>& tets() const noexcept { return tets_; }
  [[nodiscard]] const SparseFem3DSummary& summary() const noexcept { return summary_; }

  [[nodiscard]] static double analyticalCantileverTipMm(
      double load_n, double length_m, double e_pa, double width_m, double height_m) noexcept;
  [[nodiscard]] static double analyticalCantileverF1Hz(
      double length_m, double e_pa, double rho, double height_m) noexcept;

 private:
  void buildTetMeshFromBounds();
  void assembleSparseCsr();
  void applyBoundaryConditionsAndLoad();
  bool solvePcg(const std::vector<double>& rhs, std::vector<double>& x_out, int& out_iters, double& out_res) const;
  void computeModalEigenvalues();
  void recoverElementStresses();

  SparseFem3DConfig cfg_{};
  ImportedMeshStats import_stats_{};
  std::vector<SparseFemNode3D> nodes_;
  std::vector<SparseFemTet4> tets_;
  std::vector<int> csr_row_ptr_;
  std::vector<int> csr_col_idx_;
  std::vector<double> csr_vals_;
  std::vector<double> diag_k_;
  std::vector<double> lumped_mass_;
  std::vector<double> rhs_f_;
  std::vector<uint8_t> dof_fixed_;
  std::vector<double> u_vec_;
  SparseFem3DSummary summary_{};
};

}  // namespace ms
