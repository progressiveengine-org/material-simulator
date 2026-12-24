// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class CohesiveFracturePreset3D : std::uint8_t {
  NotchedConcreteBeam = 0,  // 3D drop-weight fracture of notched concrete beam into falling rubble
  TemperedGlassShatter = 1, // 3D striker shattering clamped tempered glass pane into spinning shards
  CeramicTileSpall = 2,     // 3D SiC ceramic tile impact with energetic rear spallation
  CastLugOverloadSnap = 3,  // 3D steel/cast-iron mounting lug tearing under heavy shear/bending
};

/// 6-DOF 3D polyhedral solid fragment cell participating in cohesive bonding & rigid contact.
struct CohesiveFragment3D {
  int id = 0;
  int gx = 0, gy = 0, gz = 0;
  double sx = 0.05, sy = 0.05, sz = 0.05;  // Oriented box extents [m]
  double mass_kg = 0.25;
  std::array<double, 3> inv_inertia{1.0, 1.0, 1.0};
  double bounding_radius = 0.04;

  // Dynamic 6-DOF pose & velocities
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  std::array<double, 4> quat{0.0, 0.0, 0.0, 1.0};  // (qx, qy, qz, qw)
  double wx = 0.0, wy = 0.0, wz = 0.0;

  bool anchored = false;
  bool detached = false;           // True once BFS finds no intact cohesive path to any anchored support
  int cluster_id = 0;              // Connected component ID among intact cohesive bonds
  int broken_face_count = 0;       // Count of newly exposed fracture surfaces on this fragment
  double peak_stress_mpa = 0.0;
  double damage_max = 0.0;
};

/// Bilinear Mixed-Mode (Ortiz-Pandolfi / Benzeggagh-Kenane) 3D Cohesive Zone Interface
/// bonding two adjacent 3D solid cells across a shared internal face until complete split (`D = 1`).
struct CohesiveInterface3D {
  int cell_a = 0;
  int cell_b = 0;
  std::array<double, 3> local_ra{};  // Contact point offset in cell A body frame [m]
  std::array<double, 3> local_rb{};  // Contact point offset in cell B body frame [m]
  std::array<double, 3> normal_a{};  // Outward unit normal in cell A body frame
  double face_area_m2 = 0.0025;
  double tensile_strength_pa = 3.5e6;
  double shear_cohesion_pa = 6.0e6;
  double gc_mode1_j_m2 = 120.0;
  double gc_mode2_j_m2 = 260.0;
  double stiffness_pa_m = 8.0e10;

  // Live CZM state
  double damage = 0.0;               // Irreversible scalar damage D in [0=intact, 1=physically split]
  double opening_mm = 0.0;
  double traction_mpa = 0.0;
  bool broken = false;
};

/// Rigid 3D steel impactor sphere driving dynamic cohesive crack propagation.
struct CohesiveImpactor3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double radius = 0.045;
  double mass_kg = 4.5;
  bool active = true;
};

struct CohesiveCrackSpark3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double life = 0.0;  // [0..1]
};

struct CohesiveFracture3DConfig {
  CohesiveFracturePreset3D preset = CohesiveFracturePreset3D::NotchedConcreteBeam;
  double impact_energy_scale = 1.0;  // Scales striker impact velocity / drop energy [0.2 .. 3.0]
  double friction_mu = 0.42;         // Coulomb contact friction between shards and floor
  double restitution = 0.28;         // Impact restitution coefficient
  double fracture_toughness_scale = 1.0;
};

struct CohesiveFracture3DSummary {
  double sim_time_s = 0.0;
  int fragment_count = 0;
  int total_interfaces = 0;
  int softening_interfaces = 0;  // 0.05 < D < 1.0 (active crack process zone)
  int broken_interfaces = 0;     // Physically split faces (D >= 1.0)
  int detached_fragments = 0;    // Free-falling/tumbling separated 3D shards
  int connected_clusters = 1;    // Distinct physical rigid pieces (1 = intact, >1 = shattered!)
  int floor_contacts = 0;
  int shard_contacts = 0;
  double crack_area_cm2 = 0.0;   // Total newly created 3D fracture surface area [cm^2]
  double kinetic_energy_j = 0.0;
  double max_fragment_speed_m_s = 0.0;
};

[[nodiscard]] CohesiveFracturePreset3D parseCohesiveFracturePreset3D(std::string_view name) noexcept;

/// True 3D Cohesive Zone / XFEM Solid Fracture & Dynamic 6-DOF Fragmentation Solver
/// featuring mixed-mode bilinear traction-separation interfaces, physical crack splitting into
/// independent 6-DOF tumbling rigid bodies, OBB-to-floor corner contact + Coulomb friction,
/// and shard-to-shard 3D impulse collisions.
class CohesiveFracture3DSolver {
 public:
  explicit CohesiveFracture3DSolver(const CohesiveFracture3DConfig& cfg = {});

  void configure(const CohesiveFracture3DConfig& cfg);
  void reset();
  [[nodiscard]] CohesiveFracture3DSummary step(double dt_s);

  [[nodiscard]] const CohesiveFracture3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<CohesiveFragment3D>& fragments() const noexcept { return frags_; }
  [[nodiscard]] const std::vector<CohesiveInterface3D>& interfaces() const noexcept { return ifaces_; }
  [[nodiscard]] const CohesiveImpactor3D& impactor() const noexcept { return impactor_; }
  [[nodiscard]] const std::vector<CohesiveCrackSpark3D>& sparks() const noexcept { return sparks_; }
  [[nodiscard]] const CohesiveFracture3DSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] double floorY() const noexcept { return floor_y_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }

 private:
  void stepSub(double dt);
  void updateConnectedClusters();
  void refreshSummary();

  CohesiveFracture3DConfig cfg_;
  double time_s_ = 0.0;
  double floor_y_ = 0.0;
  int last_floor_contacts_ = 0;
  int last_shard_contacts_ = 0;

  std::vector<CohesiveFragment3D> frags_;
  std::vector<CohesiveInterface3D> ifaces_;
  CohesiveImpactor3D impactor_{};
  std::vector<CohesiveCrackSpark3D> sparks_;
  CohesiveFracture3DSummary summary_{};
};

}  // namespace ms
