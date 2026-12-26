// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 111 (Tab #67): Surface Tension, Droplets, Contact-Angle Wetting (Lotus vs Glass),
// Worthington Splash Crown & Rebound Jet, Non-Newtonian Shear-Thickening Oobleck (DST),
// Viscoelastic Honey Rope-Coiling + Live 48x48x48 3D Fluid Grid for 4-Pass QuasiRay++ Photon Caustics!
//
// Governing Physics:
//   1. Young-Laplace Capillary Pressure: Delta_p = gamma * kappa, capillary length l_c = sqrt(gamma / (rho*g))
//   2. Dimensionless Numbers: Weber We = rho*v^2*D/gamma, Ohnesorge Oh = mu/sqrt(rho*gamma*D)
//   3. Young-Dupre Wetting & Superhydrophobic Rebound:
//      theta_c = 158 deg (Lotus leaf -> elastic capillary bounce!) vs theta_c = 18 deg (Glass -> flat wetting!)
//   4. 48x48 Capillary-Gravity Surface Wave PDE:
//      d^2(eta)/dt^2 = c_g^2 * laplacian(eta) - (gamma/rho) * biharmonic(eta) - 2*nu_eff*d(eta)/dt
//   5. Discontinuous Shear-Thickening (DST) Oobleck Rheology (Cross/Wyart-Cates):
//      eta(gamma_dot) = eta_0 + (eta_inf - eta_0) / (1 + (gamma_c / gamma_dot)^n)
//      Rebounds fast steel ball impacts (eta -> 180 Pa*s) and lets slow loads sink (eta -> 0.15 Pa*s)!
//   6. Arrhenius Viscoelastic Honey Coiling:
//      eta(T) = eta_ref * exp((Ea/R) * (1/T - 1/T_ref)), buckling helical liquid rope!
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SurfaceFluidScenario : std::uint8_t {
  WorthingtonCrownJet = 0,   // Crystal water droplet into refractive glass tank -> splash crown + Worthington jet + caustics!
  LotusVsGlassWetting = 1,   // Side-by-side superhydrophobic Lotus leaf (158 deg rebound) vs hydrophilic glass (18 deg spread)!
  OobleckShearThicken = 2,   // Chrome steel ball slamming into DST 55% cornstarch Oobleck (bounces at high v, sinks at rest)!
  HoneyRopeCoiling = 3,      // Golden Arrhenius viscoelastic honey pouring onto stone plinth -> helical liquid rope coiling!
};

struct SurfaceFluidConfig {
  SurfaceFluidScenario scenario = SurfaceFluidScenario::WorthingtonCrownJet;
  double surface_tension_mn_m = 72.8;  // gamma [15 .. 485 mN/m] (water=72.8, soap=25, mercury=485)
  double contact_angle_deg = 158.0;    // Lotus leaf equilibrium contact angle theta_c [12 .. 168 deg]
  double impact_speed_ms = 3.4;        // Droplet / steel ball impact speed [0.4 .. 7.0 m/s]
  double temperature_c = 22.0;         // Fluid temperature [10 .. 70 C] (governs Arrhenius honey viscosity!)
  double oobleck_conc_pct = 55.0;      // Cornstarch volume fraction [35 .. 62 %] (DST jamming threshold!)
};

struct FluidDroplet3D {
  double x = 0.0, y = 0.5, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double radius_m = 0.04;
  double squash_y = 1.0;     // Oblate/prolate capillary harmonic oscillation ratio (Y_2^0)
  double spread_xz = 1.0;
  double temp_c = 22.0;
  bool is_steel_ball = false;
  bool active = true;
};

struct FluidSurfaceMeshData {
  std::vector<float> positions;
  std::vector<float> normals;
  std::vector<float> uvs;
  std::vector<float> colors;
  std::vector<std::uint32_t> indices;
};

struct SurfaceFluidSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Worthington Splash Crown & Rebound Jet (Borosilicate Glass Tank)";
  std::string regime_label = "CAPILLARY-GRAVITY CROWN + WORTHINGTON JET";
  std::string outcome = "CRYSTAL SPLASH CROWN & PHOTON CAUSTICS ACTIVE";

  double weber_number = 0.0;
  double ohnesorge_number = 0.0;
  double capillary_length_mm = 2.71;
  double effective_viscosity_pas = 0.001;
  double peak_shear_rate_s = 0.0;
  double peak_jet_height_cm = 0.0;
  double crown_radius_cm = 0.0;
  double lotus_rebound_cm = 0.0;
  double glass_wetting_diam_cm = 0.0;
  double ball_depth_cm = 0.0;
  double coil_freq_hz = 0.0;
  bool oobleck_jammed = false;
  int satellite_droplets = 0;
};

// Reusable physical fluid constitutive primitives
[[nodiscard]] double capillaryLengthMm(double gamma_mn_m, double rho_kg_m3) noexcept;
[[nodiscard]] double oobleckViscosityPaS(double shear_rate_s, double conc_pct) noexcept;
[[nodiscard]] double honeyArrheniusViscosityPaS(double temp_c) noexcept;
[[nodiscard]] SurfaceFluidScenario parseSurfaceFluidScenario(std::string_view name) noexcept;

class SurfaceTensionOobleck3DSolver {
 public:
  static constexpr int kGridN = 48;         // 48x48 free-surface capillary-gravity heightfield mesh
  static constexpr int kVoxelRes = 36;      // 36x36x36 live 3D fluidDensity grid for QuasiRay++ WebGPU Pass 2 & 3!
  static constexpr double kTankHalfW = 0.62;
  static constexpr double kTankHeight = 0.72;
  static constexpr double kRestWaterY = 0.34;

  explicit SurfaceTensionOobleck3DSolver(const SurfaceFluidConfig& cfg = {});

  void reset(const SurfaceFluidConfig& cfg);
  void triggerDrop();
  [[nodiscard]] SurfaceFluidSummary step(double dt_s);

  [[nodiscard]] const SurfaceFluidConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SurfaceFluidSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<FluidDroplet3D>& droplets() const noexcept { return droplets_; }
  [[nodiscard]] const std::vector<std::array<float, 4>>& honeyCoilNodes() const noexcept { return coil_nodes_; }

  // Live 3D meshes for WebGL2 viewport
  [[nodiscard]] FluidSurfaceMeshData buildFluidSurfaceMesh() const;
  [[nodiscard]] FluidSurfaceMeshData buildHoneyRibbonMesh() const;
  [[nodiscard]] FluidSurfaceMeshData buildCausticPatternMesh() const;

  // Live 3D fluidDensity volume [kVoxelRes^3] in world AABB [min..max] for QuasiRay++ WebGPU Pass 2 & 3!
  void buildQuasiRayFluidDensityGrid(
      std::vector<float>& out_density,
      std::array<float, 3>& out_min,
      std::array<float, 3>& out_max) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string rheologyJson() const;

 private:
  void stepWorthington(double dt);
  void stepLotusVsGlass(double dt);
  void stepOobleck(double dt);
  void stepHoneyCoiling(double dt);
  void stepSurfaceWavePde(double dt, double gamma_n_m, double rho, double visc_pas);
  void updateSummary();

  SurfaceFluidConfig cfg_{};
  SurfaceFluidSummary summary_{};

  std::vector<double> eta_;       // 48x48 height displacement from rest level (m)
  std::vector<double> eta_vel_;   // 48x48 vertical surface velocity (m/s)
  std::vector<double> jam_field_; // 48x48 local Oobleck hydrocluster jamming intensity [0..1]
  std::vector<FluidDroplet3D> droplets_;
  std::vector<std::array<float, 4>> coil_nodes_;  // (x, y, z, radius) along pouring honey rope

  double time_s_ = 0.0;
  double impact_time_s_ = -1.0;
  double peak_jet_m_ = 0.0;
  double crown_rad_m_ = 0.0;
  double lotus_peak_y_m_ = 0.0;
  double glass_diam_m_ = 0.08;
  double ball_depth_m_ = 0.0;
  double eff_visc_pas_ = 0.001;
  double peak_shear_s_ = 0.0;
  bool ball_impacted_ = false;
  bool oobleck_jammed_ = false;
  std::uint32_t rng_ = 0x71C3A529u;
};

}  // namespace ms
