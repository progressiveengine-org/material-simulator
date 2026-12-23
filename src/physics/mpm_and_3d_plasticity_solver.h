// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

// ============================================================================
// 1. 3D Tetrahedral (Tet4) J2 Plasticity, Adiabatic Heating & Fracture Solver
// ============================================================================

struct PlasticTetNode3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double mass = 0.0;
  bool fixed_x = false;
  bool fixed_y = false;
  bool fixed_z = false;
};

struct PlasticTetElement3D {
  std::array<std::size_t, 4> nodes{0, 0, 0, 0};
  std::array<double, 9> dm_inv{};
  std::array<double, 4> q_rot{0.0, 0.0, 0.0, 1.0};
  // Deviatoric symmetric plastic strain (xx, yy, zz, xy, xz, yz)
  std::array<double, 6> eps_p{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double rest_volume_m3 = 0.0;
  double equiv_plastic_strain = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double von_mises_stress_pa = 0.0;
  double damage = 0.0;
  bool fractured = false;
};

struct Tet3DPlasticConfig {
  double width_x_m = 0.06;
  double height_y_m = 0.06;
  double depth_z_m = 0.06;
  int nx = 2;
  int ny = 2;
  int nz = 2;
  double hardening_modulus_pa = 600.0e6;  // Isotropic linear plastic hardening H [Pa]
  double melt_temp_k = 925.0;             // Melting temperature for thermal softening [K]
  double fracture_plastic_strain = 0.35;  // Ductile fracture threshold strain [-]
  double taylor_quinney_beta = 0.90;      // Fraction of plastic work converted to heat
  double floor_friction = 0.25;           // Rigid floor Coulomb friction coefficient
  SimulationMode mode = SimulationMode::RealTime;
};

struct Tet3DPlasticSummary {
  double mean_von_mises_pa = 0.0;
  double max_von_mises_pa = 0.0;
  double mean_equiv_plastic_strain = 0.0;
  double max_temperature_k = PhysicalInvariants::kDefaultAmbientK;
  std::size_t yielded_elements = 0;
  std::size_t fractured_elements = 0;
};

/// 3D Co-Rotational `Tet4` J2 Von Mises Plasticity Solver with exact radial return
/// mapping, isotropic hardening, Taylor-Quinney adiabatic heating, continuum ductile
/// fracture, and rigid platen/floor contact.
class Tet3DPlasticFractureSolver {
 public:
  Tet3DPlasticFractureSolver(const MaterialSpec& mat, const Tet3DPlasticConfig& cfg);

  /// Applies incremental uniaxial platen compression to total engineering strain `target_eps_yy`
  /// (negative = compression) across `n_increments` smooth loading stages so J2 radial
  /// return mapping tracks exact plastic work and adiabatic heating.
  Tet3DPlasticSummary compressUniaxialIncremental(double target_eps_yy, int n_increments = 10, int relax_iters_per_inc = 350);

  [[nodiscard]] const std::vector<PlasticTetNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const std::vector<PlasticTetElement3D>& elements() const noexcept { return elements_; }

 private:
  void buildConformal5TetMesh();
  void computeInternalForces(std::vector<double>& fx, std::vector<double>& fy, std::vector<double>& fz, bool update_plastic);
  [[nodiscard]] double computeStableSubstepDt() const noexcept;
  [[nodiscard]] Tet3DPlasticSummary summarize() const noexcept;

  MaterialSpec mat_;
  Tet3DPlasticConfig cfg_;
  double mu_pa_ = 0.0;
  double lambda_pa_ = 0.0;
  double bulk_k_pa_ = 0.0;
  double min_edge_m_ = 1e-3;
  std::vector<PlasticTetNode3D> nodes_;
  std::vector<PlasticTetElement3D> elements_;
};

// ============================================================================
// 2. 2D MLS-MPM (Moving Least Squares Material Point Method + APIC + J2 Plasticity)
// ============================================================================

struct MpmParticle2D {
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double mass = 0.0;
  double vol0 = 0.0;
  std::array<double, 4> F{1.0, 0.0, 0.0, 1.0};  // Deformation gradient (row-major 2x2)
  std::array<double, 4> C{0.0, 0.0, 0.0, 0.0};  // APIC affine velocity matrix
  double equiv_plastic_strain = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  bool fractured = false;
};

struct MlsMpm2DConfig {
  double domain_size_m = 0.20;        // Square Eulerian grid extent [m]
  int grid_n = 48;                    // Eulerian grid cells per axis
  double gravity_y_m_s2 = 0.0;        // Gravity [m/s^2] (0 for pure impact/momentum tests)
  double hardening_modulus_pa = 450.0e6;
  double taylor_quinney_beta = 0.90;
  bool enable_plasticity = true;
  bool enable_spall_fracture = true;
  SimulationMode mode = SimulationMode::RealTime;
};

struct MlsMpm2DSummary {
  double time_s = 0.0;
  int substeps_executed = 0;
  std::size_t particle_count = 0;
  double total_momentum_x = 0.0;
  double total_momentum_y = 0.0;
  double mean_plastic_strain = 0.0;
  double max_plastic_strain = 0.0;
  double max_temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double bbox_width_m = 0.0;
  double bbox_height_m = 0.0;
  std::size_t fractured_particles = 0;
};

/// 2D Moving Least Squares Material Point Method (Hu et al., SIGGRAPH 2018) with
/// APIC affine momentum transfer, exact 2D Hencky logarithmic SVD J2 plasticity,
/// Taylor-Quinney adiabatic heating, and tensile spallation fracture.
class MlsMpm2DSolver {
 public:
  MlsMpm2DSolver(const MaterialSpec& mat, const MlsMpm2DConfig& cfg);

  /// Seeds a uniform rectangular continuum body of particles with initial velocity `(vx0, vy0)`.
  void addParticleBox(
      double x_min_m,
      double y_min_m,
      double width_m,
      double height_m,
      int nx_particles,
      int ny_particles,
      double vx0_m_s,
      double vy0_m_s);

  /// Advances explicit CFL-stable MLS-MPM steps over `dt_s` seconds.
  MlsMpm2DSummary step(double dt_s);

  [[nodiscard]] MlsMpm2DSummary summarize(int substeps = 0) const noexcept;
  [[nodiscard]] const MlsMpm2DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<MpmParticle2D>& particles() const noexcept { return particles_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }

 private:
  [[nodiscard]] double computeStableSubstepDt() const noexcept;
  void stepSingle(double dt);

  MaterialSpec mat_;
  MlsMpm2DConfig cfg_;
  double mu_pa_ = 0.0;
  double lambda_pa_ = 0.0;
  double bulk_k_pa_ = 0.0;
  double dx_m_ = 0.004;
  double inv_dx_ = 250.0;
  double time_s_ = 0.0;

  std::vector<MpmParticle2D> particles_;
  std::vector<double> grid_mass_;
  std::vector<double> grid_vx_;
  std::vector<double> grid_vy_;
};

}  // namespace ms
