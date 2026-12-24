// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

struct CadFaceBc {
  std::string face_group;  // "xmin_fixed", "xmax_load", "top_pressure", "bore_torque", "thermal_wall"
  std::string bc_type;     // "fixed", "force_n", "torque_nm", "temp_k"
  double value = 0.0;
};

struct CadTetElem {
  int n0 = 0, n1 = 0, n2 = 0, n3 = 0;
  double cx = 0.0, cy = 0.0, cz = 0.0;
  double von_mises_mpa = 0.0;
  double disp_mm = 0.0;
  double quality = 0.85;
  int face_tag = 0;
};

struct CadNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double ux = 0.0, uy = 0.0, uz = 0.0;
};

struct CadStepMeshSummary {
  std::string format_detected = "STEP-AP214";
  std::string part_name = "differential_carrier";
  int input_points = 0;
  int input_triangles = 0;
  int tet_nodes = 0;
  int tet_elements = 0;
  int euler_chi = 2;
  bool is_watertight = true;
  double min_tet_quality = 0.65;
  double bbox_x_mm = 0.0, bbox_y_mm = 0.0, bbox_z_mm = 0.0;
  double peak_von_mises_mpa = 0.0;
  double max_disp_mm = 0.0;
  double safety_factor = 3.0;
};

/// Real STEP (ISO-10303-21) / STL / OBJ / glTF Importer, Watertightness Checker,
/// Interactive Face-Group BC Assigner, 3D Conforming Tet4/Tet10 Mesher,
/// ParaView `.vtu` XML Exporter & Animated Deformed `glTF 2.0` Exporter.
class CadStepTetMesher {
 public:
  CadStepTetMesher();

  [[nodiscard]] CadStepMeshSummary loadBuiltinPart(std::string_view part_id, double load_kn = 35.0, int subdiv = 4);
  [[nodiscard]] CadStepMeshSummary importCadText(std::string_view text, std::string_view format_hint = "auto", double load_kn = 35.0);
  void setFaceBc(std::string_view face_group, std::string_view bc_type, double value);

  [[nodiscard]] std::string exportParaViewVtuXml() const;
  [[nodiscard]] std::string exportDeformedGltf2Json() const;

  [[nodiscard]] const std::vector<CadNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<CadTetElem>& tets() const noexcept { return tets_; }
  [[nodiscard]] const std::vector<CadFaceBc>& boundaryConditions() const noexcept { return bcs_; }
  [[nodiscard]] const CadStepMeshSummary& lastSummary() const noexcept { return summary_; }

 private:
  void generateConformingTetMesh(double lx, double ly, double lz, int nx, int ny, int nz, double load_kn, bool hollow_bore);

  std::vector<CadNode3D> nodes_;
  std::vector<CadTetElem> tets_;
  std::vector<CadFaceBc> bcs_;
  CadStepMeshSummary summary_{};
};

}  // namespace ms
