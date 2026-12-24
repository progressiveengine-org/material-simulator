// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/mpm_3d_continuum_solver.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "worldedit/scene_builder.h"
#endif

namespace ms {

enum class AssemblyJointKind : std::uint8_t {
  Bolted = 0,            // VDI 2230 preloaded bolt group (slip + bearing + shear/tensile fracture)
  Welded = 1,            // Eurocode 3 / AWS D1.1 fillet/butt weld seam throat stress check
  AdhesiveMortar = 2,    // Mohr-Coulomb cohesive/adhesive bond + tensile debonding
  FrictionalContact = 3, // Unilateral Signorini compression + Coulomb slip contact
};

struct AssemblyPart {
  std::string id;
  std::string name;
  std::string kind = "plate";
  std::string material_id = "steel_4340_drivetrain";
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.20, sy = 0.06, sz = 0.12;
  double yaw_deg = 0.0;
  bool is_custom_mesh = false;
  std::vector<std::array<double, 9>> custom_tris;  // Optional STL/OBJ triangles normalized into part box
  std::uint32_t color_hex = 0x64748bu;

  // Evaluated telemetry
  double mass_kg = 0.0;
  double peak_stress_mpa = 0.0;
  double safety_factor = 10.0;
  bool grounded = false;
};

struct AssemblyJoint {
  std::string id;
  std::string part_a;
  std::string part_b;
  AssemblyJointKind kind = AssemblyJointKind::Bolted;
  double cx = 0.0, cy = 0.0, cz = 0.0;  // Contact / seam centroid [m]

  // Bolted (VDI 2230) parameters
  int bolt_count = 4;
  double bolt_diameter_mm = 12.0;
  double bolt_preload_n = 42000.0;     // Per-bolt clamping preload F_M [N]
  double bolt_uts_mpa = 1040.0;        // ISO 898-1 Class 10.9 default
  double friction_mu = 0.25;

  // Welded (Eurocode 3 / AWS D1.1) parameters
  double weld_throat_mm = 6.0;
  double weld_length_m = 0.14;
  double weld_filler_fu_mpa = 490.0;   // E70XX filler metal UTS [MPa]

  // Evaluated joint forces & safety factors
  double shear_force_n = 0.0;
  double normal_force_n = 0.0;         // > 0 tension, < 0 compression
  double moment_nm = 0.0;
  double equiv_stress_mpa = 0.0;
  double slip_safety_factor = 10.0;
  double strength_safety_factor = 10.0;
  bool slipped = false;
  bool failed = false;
};

struct AssemblySupport {
  std::string part_id;
  std::string face = "-x";  // "-x", "+x", "-y", "+y", "-z", "+z", "all"
  bool fixed_x = true;
  bool fixed_y = true;
  bool fixed_z = true;
};

struct AssemblyLoad {
  std::string part_id;
  double px = 0.0, py = 0.0, pz = 0.0;
  double fx_n = 0.0, fy_n = -18000.0, fz_n = 0.0;
};

struct AssemblySolveSummary {
  int part_count = 0;
  int joint_count = 0;
  int slipped_joints = 0;
  int failed_joints = 0;
  double total_mass_kg = 0.0;
  double min_joint_sf = 100.0;
  double peak_joint_stress_mpa = 0.0;
  double fem_max_mises_mpa = 0.0;
  double fem_min_sf = 100.0;
  double fem_max_disp_mm = 0.0;
  double fem_max_phase_d = 0.0;
  int fem_elements = 0;
  int mpm_particles = 0;
  double mpm_peak_gpa = 0.0;
  bool fem_compiled = false;
};

/// Direct 3D Multi-Part Assembly, Bolt/Weld Contact & Solver Compiler built on `pe_worldedit`.
/// Supports custom `.STL`/`.OBJ` attachments, VDI 2230 bolted joints, Eurocode 3 fillet welds,
/// explicit supports & 3D force vectors, one-click compilation into `ImplicitFemPhaseField3DSolver`
/// or `MlsMpm3DContinuumSolver`, and portable `*.msasm.json` export for native `ms_cli`.
class AssemblyContactSolver {
 public:
  AssemblyContactSolver();

  /// Loads one of the built-in multi-part engineering assemblies:
  ///   `"diff_housing_bolted"`, `"welded_bracket_stl"`, `"armor_bolted_rig"`, `"portal_frame_welded"`.
  void loadPreset(std::string_view preset_name);

  /// Adds a primitive part (syncing with `pe_worldedit` when Progressive Engine is linked).
  std::string addPart(
      const std::string& name,
      const std::string& kind,
      const std::string& material_id,
      double x, double y, double z,
      double sx, double sy, double sz,
      double yaw_deg = 0.0);

  /// Imports an ASCII/Binary `.STL` or Wavefront `.OBJ` mesh as an assembly part positioned at `(x,y,z)`.
  std::string attachStlOrObjPart(
      const std::string& name,
      const std::string& material_id,
      std::string_view raw_mesh_data,
      double x, double y, double z,
      double target_extent_m = 0.16);

  /// Adds a mechanical joint (`Bolted`, `Welded`, `AdhesiveMortar`, `FrictionalContact`) between two parts.
  std::string addJoint(
      const std::string& part_a,
      const std::string& part_b,
      AssemblyJointKind kind,
      int bolt_count = 4,
      double bolt_d_mm = 12.0,
      double preload_or_throat = 42000.0);

  void setPrimaryLoad(double fx_n, double fy_n, double fz_n);
  void setBoltPreloadScale(double scale);
  void setWeldThroatScale(double scale);

  /// Evaluates 3D static equilibrium, VDI 2230 bolt slip/shear/tension, and Eurocode 3 weld throat stress.
  [[nodiscard]] AssemblySolveSummary evaluateContacts();

  /// Compiles the entire multi-part assembly (primitives + custom STL/OBJ + bolt/weld stiffness + supports + 3D loads)
  /// directly into a live `ImplicitFemPhaseField3DSolver` and runs staggered implicit 3D Hex8 FEM + Phase-Field Fracture.
  [[nodiscard]] std::unique_ptr<ImplicitFemPhaseField3DSolver> compileAndSolveFem3D(
      int target_nx = 12,
      bool enable_phase_field = true);

  /// Compiles the multi-part assembly into multi-material 3D MLS-MPM continuum particles + incoming WHA impactor.
  [[nodiscard]] std::unique_ptr<MlsMpm3DContinuumSolver> compileToMpm3D(
      double impact_vel_m_s = 1250.0,
      int steps_to_advance = 0);

  /// Portable `*.msasm.json` serialization (shared between Web UI and native `ms_cli --assembly`).
  [[nodiscard]] std::string exportAssemblyJson() const;
  bool importAssemblyJson(std::string_view json_text, std::string* err = nullptr);

  [[nodiscard]] const std::vector<AssemblyPart>& parts() const noexcept { return parts_; }
  [[nodiscard]] const std::vector<AssemblyJoint>& joints() const noexcept { return joints_; }
  [[nodiscard]] const std::vector<AssemblySupport>& supports() const noexcept { return supports_; }
  [[nodiscard]] const std::vector<AssemblyLoad>& loads() const noexcept { return loads_; }
  [[nodiscard]] const AssemblySolveSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] const std::string& activePreset() const noexcept { return active_preset_; }

 private:
  void syncEditorMirror();
  const AssemblyPart* findPart(const std::string& id) const noexcept;

  std::string active_preset_ = "diff_housing_bolted";
  int next_part_num_ = 1;
  int next_joint_num_ = 1;
  double bolt_preload_scale_ = 1.0;
  double weld_throat_scale_ = 1.0;

  std::vector<AssemblyPart> parts_;
  std::vector<AssemblyJoint> joints_;
  std::vector<AssemblySupport> supports_;
  std::vector<AssemblyLoad> loads_;
  AssemblySolveSummary summary_{};

#if MS_HAS_PROGRESSIVE_ENGINE
  fs::worldedit::SceneBuilder editor_mirror_{"assembly_workbench", "pe-worldedit-asm"};
#endif
};

[[nodiscard]] AssemblyJointKind parseAssemblyJointKind(std::string_view name) noexcept;
[[nodiscard]] std::string_view jointKindName(AssemblyJointKind kind) noexcept;

}  // namespace ms
