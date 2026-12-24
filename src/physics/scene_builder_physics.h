// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "worldedit/camera.h"
#include "worldedit/scene_builder.h"
#endif

namespace ms {

/// Engineering structural telemetry evaluated for each custom element in the 3D World Builder.
struct BuilderElementState {
  std::string id;
  std::string kind;
  std::string name;
  std::string material_id;
  double x = 0.0, y = 0.5, z = 0.0;
  double sx = 1.0, sy = 1.0, sz = 1.0;
  double yaw_deg = 0.0;
  std::string group_name;
  std::uint32_t color_hex = 0x94a3b8u;

  // Live structural & collapse state
  double mass_kg = 0.0;
  double axial_stress_mpa = 0.0;
  double bending_stress_mpa = 0.0;
  double safety_factor = 10.0;
  bool grounded = false;
  bool failed = false;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double sim_x = 0.0, sim_y = 0.5, sim_z = 0.0;
  double tilt_rad = 0.0;
};

struct BuilderStructuralSummary {
  int element_count = 0;
  int grounded_count = 0;
  int failed_count = 0;
  double total_mass_kg = 0.0;
  double min_safety_factor = 100.0;
  double peak_stress_mpa = 0.0;
  double collapse_pct = 0.0;
  bool can_undo = false;
  bool can_redo = false;
  double snap_grid_m = 0.5;
};

/// Interactive 3D World & Structure Builder coupled to Progressive Engine's migrated `pe_worldedit`
/// (`fs::worldedit::SceneBuilder`, `EditCamera`, `SnapSettings`, `EditSession`, `*.fspatch.json`)
/// with real-time 3D structural load-path, Safety Factor, and progressive collapse simulation.
class SceneBuilderPhysics {
 public:
  SceneBuilderPhysics();

  /// Loads one of the built-in editable 3D architectural / armor templates:
  ///   `"two_story_frame"`, `"brick_arch"`, `"armor_test_rig"`, `"bridge_pier"`.
  void loadTemplate(std::string_view preset_name);

  /// Adds a new element using the active `SnapSettings` and returns its assigned ID.
  std::string addElement(
      const std::string& kind,
      const std::string& material_id,
      double x,
      double y,
      double z,
      double sx,
      double sy,
      double sz,
      double yaw_deg = 0.0,
      bool apply_snap = true);

  bool removeElement(const std::string& id);
  bool offsetElement(const std::string& id, double dx, double dy, double dz);
  bool rotateElement(const std::string& id, double delta_yaw_deg);
  bool scaleElement(const std::string& id, double factor);
  bool assignGroup(const std::vector<std::string>& ids, const std::string& group_name);

  bool undo();
  bool redo();
  void setSnapGrid(double grid_m);
  void setLoads(double top_load_kpa, double seismic_accel_m_s2);

  /// Runs one physics step of 3D load-path transfer, failure check, and collapse kinematics.
  [[nodiscard]] BuilderStructuralSummary stepPhysics(double dt_s);

  /// Resets dynamic collapse offsets back to the edited blueprint geometry.
  void resetSimulationState();

  /// Exports / imports DriveSim-compatible `*.fspatch.json` scene blueprints.
  [[nodiscard]] std::string exportPatchJson() const;
  bool importPatchJson(std::string_view json_text, std::string* err = nullptr);

  [[nodiscard]] const std::vector<BuilderElementState>& states() const noexcept { return states_; }
  [[nodiscard]] const BuilderStructuralSummary& lastSummary() const noexcept { return summary_; }

#if MS_HAS_PROGRESSIVE_ENGINE
  [[nodiscard]] fs::worldedit::SceneBuilder& editor() noexcept { return builder_; }
  [[nodiscard]] const fs::worldedit::SceneBuilder& editor() const noexcept { return builder_; }
#endif

 private:
  void syncStatesFromBlueprint();
  void evaluateStaticLoadPaths();

  double top_load_kpa_ = 6.0;
  double seismic_g_ = 0.0;
  double snap_grid_m_ = 0.5;
  std::vector<BuilderElementState> states_;
  BuilderStructuralSummary summary_{};

#if MS_HAS_PROGRESSIVE_ENGINE
  fs::worldedit::SceneBuilder builder_{"material_lab", "pe-worldedit-1"};
#else
  int next_id_ = 1;
  std::vector<std::vector<BuilderElementState>> history_;
  std::size_t cursor_ = 0;
  void pushFallbackSnapshot();
#endif
};

}  // namespace ms
