// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

enum class ArchPreset3D : std::uint8_t {
  MultiStoryFrame = 0,  // 3-story RC/masonry frame on driven soil foundation piles
  TimberCabinC24 = 1,   // Scots Pine C24 orthotropic log cabin + pitched roof under snow load
  BridgeOnPiles = 2,    // 2-span bridge deck resting on concrete piers and river piles
};

enum class ArchElementKind : std::uint8_t {
  FoundationPile = 0,
  ColumnOrPier = 1,
  FloorOrBridgeSlab = 2,
  TimberLogWall = 3,
  RoofRafter = 4,
};

/// Single structural 3D element (pile, column, pier, slab, log wall, or rafter)
/// participating in 3D load-path redistribution, buckling/crushing, and pancake collapse.
struct ArchElement3D {
  int id = 0;
  int story = 0;  // -1 = foundation pile, 0..N = superstructure level
  ArchElementKind kind = ArchElementKind::ColumnOrPier;
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.3, sy = 0.3, sz = 0.3;  // Full dimensions [m]
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rx = 0.0, ry = 0.0, rz = 0.0;  // Euler tilt angles during collapse [rad]
  double wrx = 0.0, wrz = 0.0;          // Angular tilt velocities [rad/s]
  double mass_kg = 0.0;
  double strength_pa = 30.0e6;          // Compressive/bearing/bending capacity [Pa]
  double youngs_pa = 30.0e9;
  double axial_stress_pa = 0.0;
  double safety_factor = 100.0;
  double damage = 0.0;
  bool grounded = false;
  bool failed = false;
  bool detached = false;
  std::vector<int> support_ids;         // Elements directly supporting this element from below
};

struct ArchSandbox3DConfig {
  ArchPreset3D preset = ArchPreset3D::MultiStoryFrame;
  double roof_or_deck_load_kpa = 8.0;   // Live floor/snow/traffic load [kPa]
  double seismic_accel_m_s2 = 0.0;      // Lateral earthquake ground acceleration [m/s^2]
  double soil_bearing_kpa = 220.0;      // Foundation soil ultimate shaft/tip capacity [kPa]
  SimulationMode mode = SimulationMode::RealTime;
};

struct ArchSandbox3DSummary {
  std::size_t total_elements = 0;
  std::size_t failed_elements = 0;
  std::size_t detached_elements = 0;
  double min_safety_factor = 100.0;
  double max_stress_mpa = 0.0;
  double mean_settlement_m = 0.0;
  bool progressive_collapse_active = false;
};

/// 3D Architecture Sandbox & Progressive Collapse Engine.
/// Evaluates vertical load transfer, Terzaghi pile bearing capacity, Euler column buckling,
/// seismic lateral shear, and dynamic 3D pancake collapse with impact amplification.
class Architecture3DSolver {
 public:
  explicit Architecture3DSolver(const ArchSandbox3DConfig& cfg = {});

  void reset();
  void configure(const ArchSandbox3DConfig& cfg);
  void setLiveLoadKpa(double load_kpa) noexcept { cfg_.roof_or_deck_load_kpa = load_kpa; }
  void setSeismicAccelMS2(double accel_m_s2) noexcept { cfg_.seismic_accel_m_s2 = accel_m_s2; }

  /// Removes/blasts a structural column, pile, pier, or wall by index to trigger redistribution.
  bool removeElement(int element_id);

  /// Advances 3D load redistribution, failure cascade, and rigid-body debris collapse.
  ArchSandbox3DSummary step(double dt_s);

  /// Packs up to `max_elems` elements into 8 floats each:
  /// `[x, y, z, sx, sy, sz, sf, flags(failed=1|detached=2)]` for zero-copy WASM rendering.
  [[nodiscard]] std::size_t packElementsForRender(float* out_buf, std::size_t max_elems) const noexcept;

  [[nodiscard]] const ArchSandbox3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ArchElement3D>& elements() const noexcept { return elems_; }

 private:
  void buildMultiStoryFrame();
  void buildTimberCabin();
  void buildBridgeOnPiles();
  void computeStaticLoadPathsAndFailure(double dt_s);

  ArchSandbox3DConfig cfg_;
  std::vector<ArchElement3D> elems_;
  std::vector<double> initial_y_;
};

[[nodiscard]] ArchPreset3D parseArchPreset3D(std::string_view preset_id) noexcept;

}  // namespace ms
