// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 118 (Tab #74): 3D Thermo-Viscoplastic Volcanic Lava Flow, Crust Solidification & Ocean Quench Lab
//
// Governing Multiphysics:
//   1. Non-Newtonian Bingham-Arrhenius Lava Rheology on 64x48 Volcanic Terrain Grid:
//        eta(T, phi) = eta_0 * exp(B_visc * (1/T_K - 1/T_ref)) * (1 - phi/phi_max)^(-2.5)
//        tau_y(T)    = Bingham yield stress from crystal fraction phi(T) (Einstein-Roscoe solidification!)
//        Lubrication flux: q = - (rho * g * h^3 / (3 * eta_eff)) * max(0, 1 - tau_y / |tau|) * grad(z_b + h)
//        -> Naturally forms solidified dark basaltic levees along channel margins & stalls when cooled!
//   2. Dual-Layer Thermal Energy Balance (Molten Core T_core + Radiating Crust T_surf + Crust Thickness delta_c):
//        - Stefan-Boltzmann thermal radiation: q_rad = eps * sigma * (T_surf^4 - T_amb^4)
//        - Convective air cooling + latent heat of basalt crystallization (L_f = 350 kJ/kg)
//        - Strain-rate crustal tearing: high surface shear / divergence rips dark basalt crust open,
//          exposing incandescent 1150 C molten magma veins & glowing advancing flow fronts!
//   3. Hydrothermal Ocean Quench (Lava-Water Contact):
//        - Leidenfrost film-boiling heat flux (h_water >> h_air) quenches molten basalt into glassy black
//          pillow obsidian while blasting massive white laze steam plumes into embedded 3D Navier-Stokes CFD!
//   4. Coupled Embedded 3D AirFluid3DSolver (20x22x16) driving true GPU GL_TEXTURE_3D volumetric volcanic smoke & steam!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "physics/air_fluid_3d_solver.h"

namespace ms {

enum class LavaScenarioKind : std::uint8_t {
  PahoehoeChannel = 0,    // 1160 C fluid Hawaiian basalt flowing down volcanic channel with ropy crust & glowing cracks!
  AaViscousBreakout = 1,  // 1040 C silica-rich viscous 'A'a lobe with thick dark clinker crust & glowing breakout front!
  LavaOceanQuench = 2,    // 1160 C basalt cascading into ocean -> instant obsidian pillow quench & massive 3D white steam!
  FissureDamBreach = 3,   // Volcanic fissure eruption piling up against concrete diversion dam until overtopping!
};

struct LavaFlowConfig {
  LavaScenarioKind scenario = LavaScenarioKind::PahoehoeChannel;
  double eruption_temp_c = 1160.0;  // Magma vent temperature (980..1240 C)
  double silica_pct = 49.0;         // SiO2 wt% (47% fluid basalt -> 62% viscous andesite!)
  double eruption_rate = 1.0;       // Relative magma vent discharge rate (0 = shut off -> watch lava solidify!)
  double slope_deg = 13.0;          // Volcanic flank inclination angle (deg)
  double ambient_cool = 1.0;        // Radiative/convective cooling multiplier
  bool dam_enabled = false;         // Concrete diversion barrier wall across channel
  bool ocean_enabled = false;       // Ocean shoreline at lower end (hydrothermal quench + steam!)
};

struct LavaSpatter3D {
  float x = 0, y = 0, z = 0;
  float vx = 0, vy = 0, vz = 0;
  float temp_c = 1150.0f;
  float life = 0.0f;
  float max_life = 1.2f;
};

struct LavaFlowSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Hawaiian Basalt Pahoehoe Channel (1160 C, Ropy Crust & Glowing Cracks)";
  std::string flow_regime = "ACTIVE PAHOEHOE CHANNEL WITH RADIATING CRUST & LEVEES";
  std::string outcome = "MOLTEN 1160 C CORE TEARING DARK RADIATED BASALT CRUST INTO INCANDESCENT VEINS!";

  double peak_temp_c = 1160.0;
  double mean_crust_temp_c = 780.0;
  double mean_crust_mm = 0.0;
  double max_depth_m = 0.0;
  double front_advance_m = 0.0;
  double peak_speed_ms = 0.0;
  double eff_viscosity_pas = 120.0;
  double total_volume_m3 = 0.0;
  double radiative_power_mw = 0.0;
  double steam_flux_kgs = 0.0;
  double obsidian_area_m2 = 0.0;
  double crack_fraction_pct = 0.0;
  double dam_pileup_m = 0.0;
  bool dam_overtopped = false;
  bool flow_stalled = false;
};

struct LavaMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<std::uint32_t> indices;
};

[[nodiscard]] LavaScenarioKind parseLavaScenario(std::string_view name) noexcept;

class VolcanicLava3DSolver {
 public:
  static constexpr int kNx = 64;
  static constexpr int kNz = 48;
  static constexpr double kDomainX = 4.6;  // Down-slope length (-2.3 .. +2.3 m)
  static constexpr double kDomainZ = 3.4;  // Cross-slope width (-1.7 .. +1.7 m)
  static constexpr int kSpatterCount = 220;

  explicit VolcanicLava3DSolver(const LavaFlowConfig& cfg = {});

  void reset(const LavaFlowConfig& cfg);
  void updateLiveControls(const LavaFlowConfig& cfg);
  void triggerEruptionSurge();

  [[nodiscard]] LavaFlowSummary step(double dt_s);

  [[nodiscard]] const LavaFlowConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const LavaFlowSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<float>& terrainY() const noexcept { return bed_; }
  [[nodiscard]] const std::vector<float>& lavaDepth() const noexcept { return h_; }
  [[nodiscard]] const std::vector<float>& coreTempC() const noexcept { return t_core_; }
  [[nodiscard]] const std::vector<float>& surfTempC() const noexcept { return t_surf_; }
  [[nodiscard]] const std::vector<float>& crustThickM() const noexcept { return crust_; }
  [[nodiscard]] const std::vector<float>& crackOpen() const noexcept { return crack_; }
  [[nodiscard]] const std::vector<float>& flowSpeed() const noexcept { return speed_; }
  [[nodiscard]] const std::vector<std::uint8_t>& obstacleMask() const noexcept { return obs_; }
  [[nodiscard]] const std::vector<LavaSpatter3D>& spatter() const noexcept { return spatter_; }
  [[nodiscard]] const AirFluid3DSolver& airCfd() const noexcept { return air_cfd_; }
  [[nodiscard]] double waterLevelY() const noexcept { return water_y_; }
  [[nodiscard]] double shoreX() const noexcept { return shore_x_; }

  [[nodiscard]] LavaMeshData buildTerrainMesh() const;
  [[nodiscard]] LavaMeshData buildLavaSurfaceMesh() const;
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  inline std::size_t idx(int i, int k) const noexcept {
    return static_cast<std::size_t>(k * kNx + i);
  }
  inline double cellX(int i) const noexcept {
    return -0.5 * kDomainX + (static_cast<double>(i) + 0.5) * dx_;
  }
  inline double cellZ(int k) const noexcept {
    return -0.5 * kDomainZ + (static_cast<double>(k) + 0.5) * dz_;
  }

  void buildTerrainAndObstacles();
  double effectiveViscosityPaS(double temp_c) const noexcept;
  double binghamYieldPa(double temp_c) const noexcept;
  void stepRheologyAndHeat(double dt);
  void stepSpatterAndCfd(double dt);
  void updateSummary();

  LavaFlowConfig cfg_{};
  LavaFlowSummary summary_{};
  double dx_ = kDomainX / kNx;
  double dz_ = kDomainZ / kNz;
  double water_y_ = 0.24;
  double shore_x_ = 0.85;

  std::vector<float> bed_;
  std::vector<float> h_, h_next_;
  std::vector<float> t_core_, t_core_next_;
  std::vector<float> t_surf_;
  std::vector<float> crust_;
  std::vector<float> crack_;
  std::vector<float> speed_;
  std::vector<float> flow_u_, flow_w_;
  std::vector<std::uint8_t> obs_;

  std::vector<LavaSpatter3D> spatter_;
  AirFluid3DSolver air_cfd_;

  double sim_time_s_ = 0.0;
  double surge_timer_s_ = 0.0;
  double steam_flux_kgs_ = 0.0;
  double rad_power_mw_ = 0.0;
  std::uint32_t rng_ = 0x1A7A9911u;
};

}  // namespace ms
