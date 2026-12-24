// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator 7.0 — Track 1: Drag & Drop 3D CAD (ASCII/Binary STL & OBJ)
// Automatic Voxel/Tet Discretization, Stress Concentration, Progressive Fracture & 6-DOF Debris
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class CadPresetPart : std::uint8_t {
  LBracket = 0,
  TurbineImpeller = 1,
  DiffCarrier = 2,
  TrussNode = 3,
  CustomUploaded = 4,
};

struct CadVoxelCell3D {
  int id = 0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double rx = 0.0;
  double ry = 0.0;
  double rz = 0.0;
  double half_size = 0.04;
  double stress_mpa = 0.0;
  double temp_c = 25.0;
  double damage_01 = 0.0;
  bool fixed_support = false;
  bool detached = false;
};

struct CadDropConfig {
  CadPresetPart preset = CadPresetPart::LBracket;
  std::string material_name = "AISI 4340 Steel";
  double load_kn = 180.0;
  double impact_vel_m_s = 0.0;
  double ambient_temp_c = 25.0;
  int load_mode = 0;  // 0=Bending/Cantilever, 1=Compression, 2=Impact Drop, 3=Thermal Shock
};

struct CadDropSummary {
  double sim_time_s = 0.0;
  int parsed_triangles = 0;
  int voxel_count = 0;
  int cracked_voxels = 0;
  int detached_fragments = 0;
  double peak_von_mises_mpa = 0.0;
  double yield_mpa = 792.0;
  double safety_factor = 4.0;
  double max_disp_mm = 0.0;
  double modal_freq_hz = 640.0;
  double fracture_impulse = 0.0;
  double volume_cm3 = 0.0;
  double mass_kg = 0.0;
  bool fractured = false;
  std::string mesh_source = "L-Bracket (Built-in CAD)";
  std::string status = "ELASTIC";
};

class CadDropFracture3DSolver {
 public:
  explicit CadDropFracture3DSolver(const CadDropConfig& cfg = {});

  void configure(const CadDropConfig& cfg);
  void reset();

  /// Parses an ASCII STL or Wavefront OBJ mesh string, normalizes its bounding box,
  /// and voxelizes its 3D volume into active continuum cells (up to 160 cells).
  bool loadStlOrObjText(std::string_view mesh_text, std::string_view source_name = "Uploaded CAD");

  void applyImpactPulse(double vel_m_s);
  CadDropSummary step(double dt_s);

  [[nodiscard]] const CadDropConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const CadDropSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<CadVoxelCell3D>& voxels() const noexcept { return voxels_; }
  [[nodiscard]] std::string statusJson() const;

  /// Exact NAFEMS/Euler analytical cantilever modal fundamental frequency [Hz] for a solid prism.
  [[nodiscard]] static double analyticalCantileverFreqHz(
      double youngs_gpa, double density_kg_m3, double thickness_m, double length_m) noexcept;

 private:
  void loadMaterialParams();
  void buildPresetVoxels();
  void voxelizeTriangles(const std::vector<std::array<double, 3>>& tri_verts);

  CadDropConfig cfg_{};
  CadDropSummary summary_{};
  std::vector<CadVoxelCell3D> voxels_;
  std::vector<std::array<double, 3>> custom_tri_verts_;
  std::string custom_name_;
  double youngs_gpa_ = 205.0;
  double density_kg_m3_ = 7850.0;
  double yield_mpa_ = 792.0;
  double uts_mpa_ = 1110.0;
  double frac_strain_ = 0.16;
  double kt_factor_ = 1.65;
  double time_s_ = 0.0;
  double impact_boost_ = 0.0;
};

[[nodiscard]] CadPresetPart parseCadPresetPart(std::string_view name) noexcept;

}  // namespace ms
