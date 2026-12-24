// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class Fluid3DPreset : std::uint8_t {
  DamBreakPillar3D = 0,     // 3D dam-break wave slamming into a rigid concrete pier obstacle
  BoilingFreezePhase3D = 1, // Coupled enthalpy phase transition: Ice (<273K) <-> Water <-> Steam (>373K)
  CrownSplash3D = 2,        // Surface-tension droplet & jet impact crown splash
};

enum class FluidPhaseState : std::uint8_t {
  IceSolid = 0,
  LiquidWater = 1,
  SteamVapor = 2,
};

struct Fluid3DParticle {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double density_kg_m3 = 1000.0;
  double pressure_pa = 0.0;
  double temperature_k = 293.15;
  double enthalpy_j_kg = 4.184e5;  // Reference H=0 at 273.15 K solid ice
  double ice_fraction = 0.0;       // 1.0 = solid ice
  double vapor_fraction = 0.0;     // 1.0 = steam vapor
  FluidPhaseState phase = FluidPhaseState::LiquidWater;
};

struct Fluid3DConfig {
  Fluid3DPreset preset = Fluid3DPreset::DamBreakPillar3D;
  double domain_lx_m = 0.60;
  double domain_ly_m = 0.45;
  double domain_lz_m = 0.40;
  double rest_density_kg_m3 = 1000.0;
  double viscosity_pa_s = 0.0012;
  double surface_tension_n_m = 0.0728;  // Water-air at 293 K
  double base_heater_temp_k = 293.15;   // > 380 K boils water; < 260 K freezes water
  double smoothing_h_m = 0.048;
  int resolution_scale = 1;             // 1=RT (~450-650 pts), 2=HP (~1800+ pts), 3=Ultra
};

struct Fluid3DSummary {
  double sim_time_s = 0.0;
  int particle_count = 0;
  int ice_count = 0;
  int liquid_count = 0;
  int steam_count = 0;
  double peak_speed_m_s = 0.0;
  double peak_pressure_kpa = 0.0;
  double mean_temp_k = 293.15;
  double max_temp_k = 293.15;
  double min_temp_k = 293.15;
  double obstacle_impact_force_n = 0.0;
};

[[nodiscard]] Fluid3DPreset parseFluid3DPreset(std::string_view name) noexcept;

/// True 3D Weakly-Compressible SPH/FLIP Hydrodynamics Solver with Tait EOS,
/// spatial cell-list acceleration, cohesion surface tension, rigid obstacle FSI force
/// integration, and latent-heat enthalpy phase change (Ice <-> Water <-> Steam).
class Fluid3DPhaseSolver {
 public:
  explicit Fluid3DPhaseSolver(const Fluid3DConfig& cfg = {});

  void reset();
  [[nodiscard]] Fluid3DSummary step(double dt_s);

  [[nodiscard]] const Fluid3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<Fluid3DParticle>& particles() const noexcept { return particles_; }
  [[nodiscard]] const Fluid3DSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }

  // Solid obstacle bounding box (for DamBreakPillar3D rendering & contact)
  [[nodiscard]] bool hasObstacle() const noexcept { return cfg_.preset == Fluid3DPreset::DamBreakPillar3D; }
  [[nodiscard]] std::array<double, 3> obstacleMin() const noexcept { return obs_min_; }
  [[nodiscard]] std::array<double, 3> obstacleMax() const noexcept { return obs_max_; }

 private:
  void updatePhaseFromEnthalpy(Fluid3DParticle& p) const noexcept;
  void refreshSummary(double obs_force_n);

  Fluid3DConfig cfg_{};
  double time_s_ = 0.0;
  double particle_mass_kg_ = 0.005;
  std::array<double, 3> obs_min_{0.34, 0.0, 0.14};
  std::array<double, 3> obs_max_{0.44, 0.28, 0.26};
  std::vector<Fluid3DParticle> particles_;
  Fluid3DSummary summary_{};
};

}  // namespace ms
