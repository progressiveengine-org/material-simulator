// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class CadBenchPartPreset : std::uint8_t {
  NotchedClevisLug = 0,  // Clevis mounting lug with bore hole & fillet stress concentrator
  CraneHoistHook = 1,    // Curved crane hoist hook with inner intrados tension peak
  BearingHousing = 2,    // Flanged cylindrical bearing pillow block under radial shaft load
  TurbineRotorDisk = 3,  // Centrifugal high-RPM rotor disk with hub bore hoop stress
  CustomStlObjPart = 4,  // User-imported ASCII/Binary STL or OBJ tetrahedralized in 3D
};

struct MeshVertex3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double ux = 0.0, uy = 0.0, uz = 0.0;
  bool clamped = false;
  bool loaded = false;
};

struct MeshTet4Element {
  std::array<int, 4> nodes{};
  double volume_m3 = 0.0;
  double min_dihedral_deg = 30.0;
  double von_mises_mpa = 0.0;
  double safety_factor = 10.0;
};

struct CadTetBenchConfig {
  CadBenchPartPreset preset = CadBenchPartPreset::NotchedClevisLug;
  double applied_load_n = 28000.0;
  double torque_nm = 120.0;
  double delta_temp_k = 45.0;  // Uniform thermal mismatch / soak rise [K]
  int mesh_density = 2;        // 1 = coarse fast, 2 = balanced, 3 = refined near bores/fillets
};

struct CadTetBenchSummary {
  int vertex_count = 0;
  int tet_count = 0;
  int clamped_nodes = 0;
  int loaded_nodes = 0;
  double total_volume_cm3 = 0.0;
  double min_dihedral_deg = 0.0;
  double max_von_mises_mpa = 0.0;
  double max_disp_mm = 0.0;
  double min_safety_factor = 100.0;
  bool mesh_valid = false;
  bool converged = false;
};

[[nodiscard]] CadBenchPartPreset parseCadBenchPartPreset(std::string_view name) noexcept;

/// 3D Unstructured Tetrahedral Mesher & Interactive Custom CAD Test Bench:
///   - Converts built-in precision CAD geometries or user-uploaded `.STL`/`.OBJ` triangle meshes
///     into positive-Jacobian 3D tetrahedral meshes with local bore/fillet grading.
///   - Attaches clamps, 3D force/torque vectors & thermal loads and solves 3D linear elasticity
///     via sparse CSR Jacobi-PCG, exporting ParaView `.vtk` (`VTK_TETRA = 10`).
class CadTetMesherBench {
 public:
  explicit CadTetMesherBench(const MaterialSpec& mat, const CadTetBenchConfig& cfg = {});

  bool importStlOrObjAndMesh(std::string_view raw_mesh_data);
  [[nodiscard]] CadTetBenchSummary solve();
  [[nodiscard]] std::string exportTetVtk() const;

  [[nodiscard]] const CadTetBenchConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<MeshVertex3D>& vertices() const noexcept { return verts_; }
  [[nodiscard]] const std::vector<MeshTet4Element>& tets() const noexcept { return tets_; }
  [[nodiscard]] const CadTetBenchSummary& lastSummary() const noexcept { return summary_; }

 private:
  void generatePresetTetMesh();
  void tetrahedralizeMaskedGrid(
      const std::vector<std::uint8_t>& active,
      int nx, int ny, int nz,
      double x0, double y0, double z0,
      double lx, double ly, double lz,
      bool refine_center_bore);

  MaterialSpec mat_;
  CadTetBenchConfig cfg_;
  std::vector<MeshVertex3D> verts_;
  std::vector<MeshTet4Element> tets_;
  CadTetBenchSummary summary_{};
};

}  // namespace ms
