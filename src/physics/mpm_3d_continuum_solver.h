// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"

namespace ms {

/// Exact 3x3 Singular Value Decomposition F = U * diag(sigma) * V^T
/// with guaranteed right-handed rotations det(U) = det(V) = +1.
struct Svd3x3Result {
  std::array<double, 9> U{};      // 3x3 row-major orthogonal matrix, det(U) = +1
  std::array<double, 3> sigma{};  // Signed singular values (sigma[0] >= sigma[1] >= |sigma[2]|)
  std::array<double, 9> V{};      // 3x3 row-major orthogonal matrix, det(V) = +1
};

[[nodiscard]] Svd3x3Result computeSvd3x3(const std::array<double, 9>& F) noexcept;

enum class Mpm3DPhase : std::uint8_t {
  PenetratorWha = 0,  // Tungsten Heavy Alloy (Mie-Gruneisen + J2 Johnson-Cook)
  RhaSteel = 1,       // Rolled Homogeneous Armor steel (Mie-Gruneisen + J2 + spall)
  CeramicSiC = 2,     // Silicon Carbide ceramic (3D JH-2 brittle comminution)
  TemperedGlass = 3,  // Brittle glass pane (3D JH-2 low-tensile shatter & shards)
  Aluminum6061 = 4,   // Ductile Al 6061-T6 (Taylor anvil 3D mushrooming & heating)
};

enum class Mpm3DPreset : std::uint8_t {
  Armor3DPerforation = 0,  // 3D WHA rod perforating sloped 3D RHA+SiC plate with 3D spall cone
  Glass3DShatter = 1,      // 3D projectile shattering 3D tempered glass pane into 3D shard burst
  Taylor3DCrush = 2,       // 3D Al 6061-T6 cylinder striking rigid anvil (3D mushrooming)
};

struct Mpm3DParticle {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double mass = 0.0;
  double vol0 = 0.0;
  std::array<double, 9> F{1, 0, 0, 0, 1, 0, 0, 0, 1};  // 3x3 elastic deformation gradient
  std::array<double, 9> C{0, 0, 0, 0, 0, 0, 0, 0, 0};  // 3x3 APIC affine velocity matrix
  double equiv_plastic_strain = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double damage = 0.0;
  double pressure_pa = 0.0;
  Mpm3DPhase phase = Mpm3DPhase::RhaSteel;
  bool clamped = false;
};

struct Mpm3DConfig {
  double domain_x_m = 0.40;
  int grid_nx = 24;
  int grid_ny = 18;
  int grid_nz = 18;
  Mpm3DPreset preset = Mpm3DPreset::Armor3DPerforation;
  double impact_velocity_m_s = 1550.0;
  double obliquity_deg = 20.0;
  SimulationMode mode = SimulationMode::RealTime;
};

struct Mpm3DSummary {
  double time_us = 0.0;
  double peak_pressure_gpa = 0.0;
  double peak_temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double max_plastic_strain = 0.0;
  double max_radial_spread_mm = 0.0;  // 3D lateral radial spread (Y-Z plane) of fragments/mushroom
  std::size_t damaged_particles = 0;
  std::size_t spall_3d_fragments = 0;
  std::size_t particle_count = 0;
  int substeps_executed = 0;
};

/// True 3D Multi-Material Continuum APIC MLS-MPM Solver
/// featuring exact 3x3 SVD, 3D Mie-Gruneisen shock EOS, 3D J2 Johnson-Cook thermal plasticity,
/// and 3D Johnson-Holmquist-2 (JH-2) brittle fracture & fragmentation.
class MlsMpm3DContinuumSolver {
 public:
  explicit MlsMpm3DContinuumSolver(const Mpm3DConfig& cfg = {});

  void configure(const Mpm3DConfig& cfg);
  void reset();
  /// Replaces particle set with custom multi-material particles compiled from a 3D assembly.
  void loadCustomParticles(std::vector<Mpm3DParticle> custom_particles, double domain_x_m);
  Mpm3DSummary step(double dt_s);

  /// Packs up to `max_particles` into `[x, y, z, phase_f, dmg_or_heat]` (5 floats/particle).
  [[nodiscard]] std::size_t packParticlesForRender(float* out_buf, std::size_t max_particles) const noexcept;

  [[nodiscard]] const Mpm3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<Mpm3DParticle>& particles() const noexcept { return particles_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }
  [[nodiscard]] double domainY() const noexcept { return domain_y_m_; }
  [[nodiscard]] double domainZ() const noexcept { return domain_z_m_; }

 private:
  struct Phase3DProps {
    double rho = 7850.0;
    double mu = 79.0e9;
    double lambda = 110.0e9;
    double c0 = 4570.0;      // Mie-Gruneisen bulk sound speed [m/s]
    double s_hug = 1.49;     // Linear Hugoniot slope Us = c0 + s * up
    double gamma0 = 1.93;    // Gruneisen gamma
    double yield_pa = 950.0e6;
    double tensile_cutoff_pa = 1150.0e6;
    double cp = 475.0;
    double t_melt_k = 1793.0;
    double eps_f = 0.65;
    bool brittle_jh2 = false;
    double jh2_p_hel = 11.7e9;
    double jh2_a = 0.96;
    double jh2_b = 0.35;
    double jh2_n = 0.65;
    double jh2_m = 1.0;
  };

  void stepSingle(double dt);
  [[nodiscard]] double computeStableDt() const noexcept;
  [[nodiscard]] Mpm3DSummary summarize(int substeps) const noexcept;
  [[nodiscard]] static Phase3DProps phaseProps(Mpm3DPhase ph) noexcept;

  Mpm3DConfig cfg_;
  double dx_m_ = 0.016;
  double inv_dx_ = 62.5;
  double domain_y_m_ = 0.30;
  double domain_z_m_ = 0.30;
  double time_s_ = 0.0;
  double peak_pressure_gpa_ = 0.0;
  double target_back_x_ = 0.24;
  double init_v0_ = 1550.0;

  std::vector<Mpm3DParticle> particles_;
  std::vector<double> grid_mass_;
  std::vector<double> grid_vx_;
  std::vector<double> grid_vy_;
  std::vector<double> grid_vz_;
};

[[nodiscard]] Mpm3DPreset parseMpm3DPreset(std::string_view preset_id) noexcept;

}  // namespace ms
