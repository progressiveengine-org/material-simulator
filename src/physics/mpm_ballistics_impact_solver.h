// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "core/invariants.h"
#include "materials/material_spec.h"

namespace ms {

/// Material phase inside the 2D multi-material continuum MLS-MPM ballistic impact solver.
enum class BallisticPhase : std::uint8_t {
  Penetrator = 0,     // Tungsten Heavy Alloy (WHA) long rod or steel/WC AP core
  RhaSteel = 1,       // Rolled Homogeneous Armor (ductile J2 + spall)
  CeramicSiC = 2,     // Silicon Carbide armor ceramic (JH-2 pressure-dependent fracture)
  TemperedGlass = 3,  // Brittle glass block (JH-2 tensile shatter & radial/shard cloud)
  EraExplosive = 4,   // Explosive Reactive Armor flyer plate (shock-triggered disruption)
  BackerUhmwpe = 5,   // High-elongation UHMWPE / aramid spall liner & catcher
};

/// Pre-configured high-velocity ballistic & brittle-fracture impact scenarios.
enum class BallisticImpactPreset : std::uint8_t {
  ApfsdsVsRha = 0,         // 120mm WHA APFSDS vs sloped RHA plate (perforation / ricochet)
  ApfsdsVsChobhamEra = 1,  // 120mm WHA APFSDS vs ERA + SiC ceramic + RHA composite armor
  BulletVsGlass = 2,       // High-velocity projectile shattering tempered/soda-lime glass
  ApVsBodyArmorLvl4 = 3,   // 7.62mm AP core vs SiC ceramic strike plate + UHMWPE backer
};

/// Continuum material point for ballistic impact, ceramic dwell, glass shatter, and spall.
struct MpmBallisticParticle {
  double x = 0.0, y = 0.0;
  double vx = 0.0, vy = 0.0;
  double mass = 0.0;
  double vol0 = 0.0;
  std::array<double, 4> F{1.0, 0.0, 0.0, 1.0};  // 2x2 elastic deformation gradient
  std::array<double, 4> C{0.0, 0.0, 0.0, 0.0};  // APIC affine velocity matrix
  double equiv_plastic_strain = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double damage = 0.0;       // Continuum ductile or JH-2 brittle comminution damage [0, 1]
  double pressure_pa = 0.0;  // Instantaneous hydrostatic pressure (+compression, -tension)
  BallisticPhase phase = BallisticPhase::RhaSteel;
  bool clamped = false;      // Top/bottom armor mounting fixture boundary
};

struct MpmBallisticsConfig {
  double domain_width_m = 0.64;
  double domain_height_m = 0.44;
  int grid_nx = 64;
  int grid_ny = 44;
  BallisticImpactPreset preset = BallisticImpactPreset::ApfsdsVsChobhamEra;
  double impact_velocity_m_s = 1650.0;  // Initial horizontal velocity of penetrator [m/s]
  double obliquity_deg = 25.0;          // Target armor inclination from vertical [0..75 deg]
  double armor_thickness_scale = 1.0;   // Multiplier on baseline armor stack thickness [0.5..1.8]
  SimulationMode mode = SimulationMode::RealTime;
};

struct MpmBallisticsSummary {
  double time_us = 0.0;
  double penetrator_vx_m_s = 0.0;
  double penetrator_vy_m_s = 0.0;
  double penetrator_front_x_m = 0.0;
  double target_back_x_m = 0.0;
  double peak_pressure_gpa = 0.0;
  double peak_temperature_k = PhysicalInvariants::kDefaultAmbientK;
  std::size_t shattered_target_particles = 0;  // Brittle JH-2 / ductile damaged armor particles
  std::size_t spall_fragment_count = 0;        // Behind-armor high-speed spall/shard particles
  std::size_t particle_count = 0;
  bool era_detonated = false;
  bool perforated = false;
  bool ricocheted = false;
  int substeps_executed = 0;
};

/// 2D Multi-Material Continuum APIC MLS-MPM Ballistic Impact Solver.
/// Models tungsten rod erosion, ERA shock-triggered disruption, JH-2 ceramic/glass brittle
/// comminution, sloped armor ricochet, and behind-armor spall fragment clouds.
class MlsMpmBallisticsImpactSolver {
 public:
  explicit MlsMpmBallisticsImpactSolver(const MpmBallisticsConfig& cfg = {});

  /// Rebuilds penetrator & sloped multi-layer armor/glass target particles.
  void reset();

  /// Updates scenario parameters and rebuilds the continuum impact setup.
  void configure(const MpmBallisticsConfig& cfg);

  /// Advances the ballistic impact simulation by `dt_s` [s] (typically 5e-6 .. 250e-6 s).
  MpmBallisticsSummary step(double dt_s);

  /// Packs up to `max_particles` into `[x_m, y_m, phase_f, dmg_or_heat, speed_norm]` (5 floats/particle).
  [[nodiscard]] std::size_t packParticlesForRender(float* out_buf, std::size_t max_particles) const noexcept;

  [[nodiscard]] const MpmBallisticsConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<MpmBallisticParticle>& particles() const noexcept { return particles_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }
  [[nodiscard]] double targetCenterX() const noexcept { return target_cx_; }
  [[nodiscard]] double targetCenterY() const noexcept { return target_cy_; }
  [[nodiscard]] double targetBackX() const noexcept { return target_back_x_; }

 private:
  struct PhaseMaterial {
    double rho = 7850.0;
    double mu = 79.0e9;
    double lambda = 110.0e9;
    double yield_pa = 950.0e6;
    double tensile_cutoff_pa = 1200.0e6;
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

  void addSlopedLayer(
      double local_x0,
      double local_x1,
      double plate_height,
      double spacing,
      BallisticPhase phase);
  void stepSingle(double dt);
  [[nodiscard]] double computeStableDt() const noexcept;
  [[nodiscard]] MpmBallisticsSummary summarize(int substeps) const noexcept;
  [[nodiscard]] static PhaseMaterial phaseProps(BallisticPhase phase) noexcept;

  MpmBallisticsConfig cfg_;
  double dx_m_ = 0.01;
  double inv_dx_ = 100.0;
  double time_s_ = 0.0;
  double target_cx_ = 0.31;
  double target_cy_ = 0.22;
  double target_back_x_ = 0.36;
  double peak_pressure_gpa_ = 0.0;
  double init_penetrator_vx_ = 1650.0;
  bool era_detonated_ = false;
  double era_detonation_time_s_ = -1.0;

  std::vector<MpmBallisticParticle> particles_;
  std::vector<double> grid_mass_;
  std::vector<double> grid_vx_;
  std::vector<double> grid_vy_;
};

/// Maps preset string identifiers (`apfsds_rha`, `apfsds_chobham`, `bullet_glass`, `ap_lvl4`) to enum.
[[nodiscard]] BallisticImpactPreset parseBallisticPreset(std::string_view preset_id) noexcept;

}  // namespace ms
