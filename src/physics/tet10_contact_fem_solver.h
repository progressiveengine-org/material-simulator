// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

#include "materials/material_spec.h"

namespace ms {

enum class Tet10ContactPreset : std::uint8_t {
  GearMeshContact = 0,     // 3D involute pinion tooth meshing against driven gear tooth (Hertz + root bending)
  BearingRollerRace = 1,   // 3D steel bearing roller pressing onto curved inner raceway (subsurface shear max)
  ShrinkFitShaftHub = 2,   // 3D interference shrink-fit hub & shaft (radial contact pressure + slip torque)
  SheetVDieStamping = 3,   // 3D V-die punch stamping sheet blank (contact friction + outer fiber bending + springback)
};

struct TetNode3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double ux = 0.0, uy = 0.0, uz = 0.0;
  int body_id = 0;         // 0 = Body A (driver/punch/shaft), 1 = Body B (driven/race/hub/die)
  bool fixed_x = false;
  bool fixed_y = false;
  bool fixed_z = false;
  bool is_midside = false; // Quadratic Tet10 mid-edge node flag
};

/// Unstructured 10-node quadratic Tetrahedral element (`Tet10`: 4 corners + 6 mid-edge nodes)
/// with exact 4-point Hammer Gauss quadrature and smooth curved-boundary mapping.
struct Tet10Element {
  std::array<int, 10> nodes{};  // 0..3 corners, 4..9 edge midpoints (0-1, 1-2, 2-0, 0-3, 1-3, 2-3)
  int body_id = 0;
  double volume_m3 = 0.0;
  double von_mises_pa = 0.0;
  double max_shear_pa = 0.0;
  double hydrostatic_pa = 0.0;
  double safety_factor = 100.0;
};

/// Augmented-Lagrangian body-to-body 3D contact pair with Signorini gap and Coulomb stick-slip friction.
struct ContactPair3D {
  int node_a = 0;
  int node_b = 0;
  std::array<double, 3> normal{0.0, -1.0, 0.0};  // From Body B toward Body A
  double initial_gap_m = 0.0;
  double current_gap_m = 0.0;
  double lambda_n_pa = 0.0;         // Augmented Lagrangian normal contact multiplier [Pa]
  double contact_pressure_pa = 0.0; // Unilateral p_n >= 0
  double tangential_shear_pa = 0.0; // Coulomb |tau| <= mu * p_n
  double effective_area_m2 = 1.0e-5;
  bool active = false;
  bool slipping = false;
};

struct Tet10ContactConfig {
  Tet10ContactPreset preset = Tet10ContactPreset::GearMeshContact;
  double applied_load_n = 14000.0;  // Applied tooth / radial / punch load [N]
  double friction_mu = 0.14;        // Coulomb interface friction coefficient
  double interference_um = 45.0;    // Radial interference for ShrinkFitShaftHub [um]
  int al_outer_iters = 6;           // Augmented Lagrangian Uzawa outer iterations
};

struct Tet10ContactSummary {
  int node_count = 0;
  int tet10_count = 0;
  int active_contacts = 0;
  int slipping_contacts = 0;
  int total_pcg_iters = 0;
  double peak_hertz_pressure_mpa = 0.0;
  double analytical_hertz_mpa = 0.0;
  double max_von_mises_mpa = 0.0;
  double max_subsurface_shear_mpa = 0.0;
  double max_displacement_mm = 0.0;
  double min_safety_factor = 100.0;
  double slip_torque_capacity_nm = 0.0;
  double springback_angle_deg = 0.0;
  bool converged = false;
};

[[nodiscard]] Tet10ContactPreset parseTet10ContactPreset(std::string_view name) noexcept;

/// Unstructured 3D Quadratic Tetrahedral (`Tet10`) Finite Element Solver coupled with
/// Augmented-Lagrangian Unilateral Body-to-Body Contact and Coulomb Friction.
/// Solves real meshing gear teeth, rolling bearings, shrink-fit hubs, and V-die stamping.
class Tet10ContactFemSolver {
 public:
  explicit Tet10ContactFemSolver(const MaterialSpec& mat, const Tet10ContactConfig& cfg = {});

  /// Generates smooth unstructured Tet10 mesh for both contacting bodies and solves
  /// coupled elasticity + Augmented-Lagrangian contact iterations.
  [[nodiscard]] Tet10ContactSummary solve();

  [[nodiscard]] const Tet10ContactConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<TetNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<Tet10Element>& elements() const noexcept { return elems_; }
  [[nodiscard]] const std::vector<ContactPair3D>& contacts() const noexcept { return contacts_; }
  [[nodiscard]] const Tet10ContactSummary& lastSummary() const noexcept { return summary_; }

 private:
  void buildTwoBodyTet10Meshes();
  void buildContactPairs();
  void solveLinearElasticContactStep(int& total_pcg_iters);
  void evaluateElementStresses();

  MaterialSpec mat_;
  Tet10ContactConfig cfg_;
  double lambda_pa_ = 0.0;
  double mu_pa_ = 0.0;
  double penalty_kn_ = 1.0e13;

  std::vector<TetNode3D> nodes_;
  std::vector<Tet10Element> elems_;
  std::vector<ContactPair3D> contacts_;
  std::vector<int> loaded_nodes_;
  std::array<double, 3> load_dir_{0.0, -1.0, 0.0};
  Tet10ContactSummary summary_{};
};

}  // namespace ms
