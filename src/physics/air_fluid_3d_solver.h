// SPDX-License-Identifier: AGPL-3.0-only
//
// Core Reusable Engine Module & Scene 117 (Tab #73):
// True 3D Eulerian Incompressible Navier-Stokes Air-Mass & Volumetric Smoke CFD Solver
//
// Governing Fluid Dynamics:
//   1. Incompressible 3D Navier-Stokes Equations on Collocated Staggered-Flux Grid (up to 32x36x24):
//        du/dt + (u . grad) u = - (1/rho) grad(p) + nu lap(u) + f_buoy + f_vorticity
//        div(u) = 0   (enforced via Red-Black SOR Poisson pressure projection!)
//   2. 2nd-Order MacCormack / BFECC Advection with Min/Max Monotonic Limiter:
//        - Eliminates heavy 1st-order Semi-Lagrangian smearing so crisp vortex rings & smoke tendrils survive!
//   3. Fedkiw-Stam-Jensen (SIGGRAPH 2001) 3D Vorticity Confinement:
//        omega = curl(u),  N = grad(|omega|) / (|grad(|omega|)| + eps),  f_conf = eps_conf * dx * (N x omega)
//        - Restores rolling Kelvin-Helmholtz mushroom billows & turbulent eddies!
//   4. Boussinesq Thermal Buoyancy & Cold Floor Entrainment + Smoke Weight:
//        f_y = beta_T * (T - T_amb) - alpha_s * rho_smoke
//   5. Exact 3D Beer-Lambert Directional Light Transmittance + Internal Fire Scatter:
//        - Marches light rays across the live 3D density grid for genuine bright sunlit crests & dark shadowed undersides!
//   6. Reusable Embedded Mode (e.g., drives Scene 116 Wood Combustion real smoke, steam & ember advection!).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class AirFluidScenario : std::uint8_t {
  BuoyantPlumeVortices = 0,  // Thermal plume + overhead splitter hood -> rolling Kelvin-Helmholtz billows & floor entrainment!
  KarmanWindTunnel = 1,      // Crosswind past heated cylinder obstacle -> shedding 3D von Karman vortex street!
  VortexRingCannon = 2,      // Twin colliding 3D toroidal smoke vortex rings -> stretching & secondary instability!
  RoomDraftChimney = 3,      // Heated room with open window + stove + chimney flue -> full convective air-mass circulation!
};

struct AirFluidConfig {
  AirFluidScenario scenario = AirFluidScenario::BuoyantPlumeVortices;
  int nx = 28;
  int ny = 32;
  int nz = 20;
  double domain_w = 2.6;          // World X span (m)
  double domain_h = 2.9;          // World Y span (m)
  double domain_d = 1.9;          // World Z span (m)
  double buoyancy_strength = 3.2; // Boussinesq thermal lift coefficient
  double vorticity_eps = 2.6;     // Fedkiw-Stam vorticity confinement strength [0 = laminar, 2.5-5 = turbulent billows!]
  double crosswind_ms = 0.25;     // Ambient horizontal crosswind / wind-tunnel inflow speed (m/s)
  double viscosity = 0.0008;      // Kinematic air diffusion
  double smoke_dissipation = 0.992;
  bool use_maccormack = true;     // 2nd-order MacCormack advection vs 1st-order Semi-Lagrangian
  bool obstacle_enabled = true;   // Solid cylinder / hood / chimney walls obstructing 3D air flow
};

struct VolumetricSmokePuff3D {
  float x = 0, y = 0, z = 0;
  float r = 0.5f, g = 0.5f, b = 0.5f;  // Exact Beer-Lambert self-shadowed + fire-scattered RGB!
  float density = 0.0f;
  float age_s = 0.0f;
  float max_age_s = 2.6f;
  bool is_steam = false;
};

struct AirFluidSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "3D Buoyant Thermal Smoke Plume (Navier-Stokes + Vorticity Confinement)";
  std::string flow_regime = "TURBULENT KELVIN-HELMHOLTZ ROLLING BILLOWS";
  std::string outcome = "DIV-FREE 3D AIR MASSES: INWARD FLOOR ENTRAINMENT & ROLLING VORTICES ACTIVE!";

  double peak_speed_ms = 0.0;
  double peak_vorticity_s = 0.0;
  double mean_enstrophy = 0.0;
  double pre_proj_div_rms = 0.0;
  double post_proj_div_rms = 0.0;
  double div_reduction_pct = 0.0;
  double floor_entrainment_ms = 0.0;  // Negative radial speed rushing inward along floor into fire base!
  double peak_temp_c = 22.0;
  double total_smoke_mass = 0.0;
  double wake_oscillation_ms = 0.0;
  int active_puffs = 0;
  int streamline_verts = 0;
};

[[nodiscard]] AirFluidScenario parseAirFluidScenario(std::string_view name) noexcept;

class AirFluid3DSolver {
 public:
  static constexpr int kMaxPuffs = 1600;
  static constexpr int kStreamlineCount = 44;
  static constexpr int kStreamlineSteps = 18;

  explicit AirFluid3DSolver(const AirFluidConfig& cfg = {});

  void reset(const AirFluidConfig& cfg);
  void updateLiveControls(const AirFluidConfig& cfg);
  void fireVortexRingPair();
  void injectThermalSmokeSource(double wx, double wy, double wz, double radius_m,
                                double temp_add_c, double smoke_add,
                                double vx_add = 0.0, double vy_add = 0.0, double vz_add = 0.0);
  void clearObstacles();
  void addBoxObstacle(double cx, double cy, double cz, double hx, double hy, double hz);
  void addCylinderObstacle(double cx, double cz, double radius_m, double y_min, double y_max);
  void addHorizontalZCylinderObstacle(double cx, double cy, double radius_m, double z_min, double z_max);

  [[nodiscard]] AirFluidSummary step(double dt_s, bool auto_scenario_sources = true);

  void sampleVelocityAndFields(double wx, double wy, double wz,
                               double& out_u, double& out_v, double& out_w,
                               double& out_temp, double& out_dens, double& out_light) const noexcept;

  [[nodiscard]] const AirFluidConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const AirFluidSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<VolumetricSmokePuff3D>& puffs() const noexcept { return puffs_; }
  [[nodiscard]] const std::vector<float>& streamlinePositions() const noexcept { return stream_pos_; }
  [[nodiscard]] const std::vector<float>& streamlineColors() const noexcept { return stream_col_; }
  [[nodiscard]] const std::vector<float>& densityGrid() const noexcept { return dens_; }
  [[nodiscard]] const std::vector<float>& tempGrid() const noexcept { return temp_; }
  [[nodiscard]] const std::vector<float>& lightGrid() const noexcept { return light_; }
  [[nodiscard]] const std::vector<float>& vortMagGrid() const noexcept { return vort_mag_; }
  [[nodiscard]] const std::vector<std::uint8_t>& solidGrid() const noexcept { return solid_; }
  [[nodiscard]] double simTimeS() const noexcept { return sim_time_s_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  inline std::size_t idx(int i, int j, int k) const noexcept {
    return static_cast<std::size_t>((k * ny_ + j) * nx_ + i);
  }
  inline double cellX(int i) const noexcept { return -0.5 * cfg_.domain_w + (static_cast<double>(i) + 0.5) * dx_; }
  inline double cellY(int j) const noexcept { return (static_cast<double>(j) + 0.5) * dy_; }
  inline double cellZ(int k) const noexcept { return -0.5 * cfg_.domain_d + (static_cast<double>(k) + 0.5) * dz_; }

  float sampleGridTrilinear(const std::vector<float>& f, double fx, double fy, double fz) const noexcept;
  void advectField(const std::vector<float>& src, std::vector<float>& dst, double dt, double dissipation, bool clamp_positive);
  void applyVorticityConfinement(double dt);
  void projectIncompressible();
  void enforceBoundaries();
  void computeBeerLambertLighting();
  void buildScenarioObstacles();
  void applyScenarioSources(double dt);
  void stepVolumetricPuffs(double dt, bool spawn_scenario);
  void rebuildStreamlines();
  void updateSummary();

  AirFluidConfig cfg_{};
  AirFluidSummary summary_{};
  int nx_ = 30, ny_ = 34, nz_ = 22;
  double dx_ = 0.08, dy_ = 0.08, dz_ = 0.08;

  std::vector<float> u_, v_, w_, u_tmp_, v_tmp_, w_tmp_, aux_a_, aux_b_;
  std::vector<float> temp_, temp_tmp_, dens_, dens_tmp_;
  std::vector<float> p_, p_prev_, p_tmp_, div_, wx_, wy_, wz_, vort_mag_, light_;
  std::vector<std::uint8_t> solid_;

  std::vector<VolumetricSmokePuff3D> puffs_;
  std::vector<float> stream_pos_;
  std::vector<float> stream_col_;

  double sim_time_s_ = 0.0;
  double pre_div_rms_ = 0.0;
  double post_div_rms_ = 0.0;
  double ring_timer_s_ = 0.0;
  std::uint32_t rng_ = 0xA17F101Du;
};

}  // namespace ms
