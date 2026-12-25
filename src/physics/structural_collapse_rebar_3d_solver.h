// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "physics/metal_tube_shell_3d_solver.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

/// Structural archetypes for brick-by-brick & reinforced-concrete progressive collapse analysis.
enum class CollapseStructurePreset : std::uint8_t {
  BrickMasonryApartment4F = 0,   // 4-story red-clay brick building + concrete floor slabs + lintels (click any brick!)
  ReinforcedConcreteFrame4F = 1, // 4-story C30/37 RC frame with exposed B500B steel rebar cages bending on collapse!
  CantileverBalconySlab = 2,     // Anchored concrete balcony slab + top tension rebar -> root hinge failure & break-off
  TimberIzbaLogHouse = 3,        // Traditional Russian notched-log izba + gable roof rafters under heavy snow load
  PanelHighrise9F = 4,           // 9-story Soviet/post-Soviet precast large-panel high-rise (P-44 / II-49 progressive collapse!)
  PlattenbauWbs70 = 5,           // Long 4-entrance 6-story East German GDR WBS 70 Plattenbau (V-shaped center collapse!)
};

enum class StructuralBlockRole : std::uint8_t {
  Generic = 0,
  LoadWall = 1,
  FloorSlab = 2,
  FacadePanel = 3,
  Balcony = 4,
  RoofParapet = 5,
  Penthouse = 6,
  InteriorWall = 7,
};

struct StructuralCollapseRebarConfig {
  CollapseStructurePreset preset = CollapseStructurePreset::ReinforcedConcreteFrame4F;
  double live_load_kpa = 8.0;     // [1 .. 60 kPa] floor/balcony/roof live or snow load
  double rebar_ratio_pct = 0.85;  // [0.0 .. 2.5 %] internal B500B steel reinforcement ratio
  double mortar_grade_mpa = 7.5;  // [1.5 .. 30 MPa] mortar/concrete compressive strength
  bool auto_knockout_corner = true;  // Automatically remove a critical ground-floor pier at t = 0.45 s if user hasn't clicked
};

struct StructuralBlock3D {
  int id = 0;
  int floor_idx = 0;
  int bay_idx = 0;
  bool is_column = false;
  bool is_slab = false;
  bool is_timber = false;
  StructuralBlockRole role = StructuralBlockRole::Generic;
  std::uint32_t tint_hex = 0;
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.4, sy = 0.4, sz = 0.4;
  double mass_kg = 40.0;
  double axial_stress_mpa = 0.0;
  double shear_stress_mpa = 0.0;
  double safety_factor = 4.0;
  double damage_01 = 0.0;
  double collapse_delay_s = 0.0;
  bool pending_collapse = false;
  bool knocked_out = false;
  bool collapsed = false;
  bool shattered_on_impact = false;
  bool rebar_tethered = false;
};

struct RebarRod3D {
  int block_a = -1;
  int block_b = -1;
  double ax = 0.0, ay = 0.0, az = 0.0;
  double bx = 0.0, by = 0.0, bz = 0.0;
  double rest_len_m = 0.5;
  double strain_01 = 0.0;
  bool yielded = false;
  bool snapped = false;
};

struct CollapseDustParticle3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double age_s = 0.0;
  bool active = false;
};

struct CollapseRubbleChunk3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.14, sy = 0.11, sz = 0.13;
  std::uint32_t color_hex = 0x8b929au;
  bool active = false;
};

/// Secondary jagged polygonal fractured concrete slab fragment spawned when falling panels shatter on impact!
struct FracturedSlabPiece3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 1.4, sy = 1.2, sz = 0.28;
  int floor_idx = 0;
  std::uint32_t color_hex = 0xb8b3aau;
  std::uint8_t variant = 0;  // 0..3 irregular jagged fracture slab geometry variants with exposed rebar wires
  bool active = false;
};

struct BuildingWindowPane3D {
  int floor_idx = 0;
  int bay_idx = 0;
  int col_left_id = -1;
  int col_right_id = -1;
  int slab_top_id = -1;
  int panel_below_id = -1;
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 1.12, sy = 0.56, sz = 0.024;
  double outward_nz = 1.0;
  double racking_drift_01 = 0.0;
  bool is_lit = false;
  bool is_stairwell = false;
  bool shattered = false;
};

struct WindowGlassShard3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double sx = 0.11, sy = 0.08, sz = 0.012;
  bool active = false;
};

struct StructuralCollapseRebarSummary {
  double sim_time_s = 0.0;
  int total_blocks = 0;
  int intact_blocks = 0;
  int failed_blocks = 0;
  int knocked_blocks = 0;
  int total_rebars = 0;
  int yielded_rebars = 0;
  int snapped_rebars = 0;
  int total_windows = 0;
  int shattered_windows = 0;
  int active_glass_shards = 0;
  int active_rubble = 0;
  int fractured_slab_pieces = 0;
  int active_dust = 0;
  double min_safety_factor = 4.0;
  double max_stress_mpa = 0.0;
  double total_weight_kn = 0.0;
  double max_deflection_mm = 0.0;
  double collapsed_fraction_01 = 0.0;
  double blast_flash_01 = 0.0;
  double blast_x = -2.28;
  double blast_y = 1.25;
  double blast_z = 0.85;
  bool progressive_collapse_active = false;
  std::string regime = "STABLE";
};

[[nodiscard]] CollapseStructurePreset parseCollapseStructurePreset(std::string_view name) noexcept;

/// SOTA 10.1 Brick-by-Brick 3D Structural Collapse & Reinforced Concrete Rebar Solver.
/// Performs top-down per-block gravity/shear/flexure load-path redistribution, computes individual
/// Safety Factors (SF) for every brick/column/slab, supports interactive click-to-knockout of any
/// structural element, simulates plastically bending & snapping exposed B500B steel rebar cages,
/// and enforces strict zero-floor-penetration debris stacking with volumetric dust plumes.
class StructuralCollapseRebar3DSolver {
 public:
  explicit StructuralCollapseRebar3DSolver(const StructuralCollapseRebarConfig& cfg = {});

  void reset();
  void setConfig(const StructuralCollapseRebarConfig& cfg);
  bool knockoutBlock(int block_id);
  [[nodiscard]] StructuralCollapseRebarSummary step(double dt_s);

  /// Live 3D deformed B500B steel reinforcement rods bending between separating concrete blocks!
  [[nodiscard]] TubeShellMeshData buildExposedRebarMesh() const;
  [[nodiscard]] std::string statusJson() const;

  // Analytical structural reference formulas for Experimental V&V 8.5 (VV-209 .. VV-215)
  [[nodiscard]] static double analyticalCantileverRootMomentKnm(double q_kpa, double width_m, double span_m) noexcept;
  [[nodiscard]] static double analyticalRcFlexuralCapacityKnm(double b_m, double d_m, double rho_01, double fy_mpa, double fc_mpa) noexcept;
  [[nodiscard]] static double analyticalColumnSafetyFactor(double fc_mpa, double area_m2, double axial_load_kn) noexcept;

  [[nodiscard]] const StructuralCollapseRebarConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const StructuralCollapseRebarSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<StructuralBlock3D>& blocks() const noexcept { return blocks_; }
  [[nodiscard]] const std::vector<RebarRod3D>& rebars() const noexcept { return rebars_; }
  [[nodiscard]] const std::vector<CollapseDustParticle3D>& dust() const noexcept { return dust_; }
  [[nodiscard]] const std::vector<CollapseRubbleChunk3D>& rubble() const noexcept { return rubble_; }
  [[nodiscard]] const std::vector<FracturedSlabPiece3D>& fracturedPieces() const noexcept { return fractured_pieces_; }
  [[nodiscard]] const std::vector<BuildingWindowPane3D>& windows() const noexcept { return windows_; }
  [[nodiscard]] const std::vector<WindowGlassShard3D>& glassShards() const noexcept { return glass_shards_; }

 private:
  void buildStructure();
  void solveLoadPaths();
  void emitDustBurst(double x, double y, double z, int count);
  void emitRubbleSpall(double x, double y, double z, std::uint32_t color_hex, int count);
  void shatterSlabOnImpact(StructuralBlock3D& blk, double impact_y);
  void shatterWindow(BuildingWindowPane3D& win);

  StructuralCollapseRebarConfig cfg_{};
  StructuralCollapseRebarSummary summary_{};
  std::vector<StructuralBlock3D> blocks_;
  std::vector<RebarRod3D> rebars_;
  std::vector<CollapseDustParticle3D> dust_;
  std::vector<CollapseRubbleChunk3D> rubble_;
  std::vector<FracturedSlabPiece3D> fractured_pieces_;
  std::vector<BuildingWindowPane3D> windows_;
  std::vector<WindowGlassShard3D> glass_shards_;

  double time_s_ = 0.0;
  bool auto_triggered_ = false;
};

}  // namespace ms
