#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class FluidInstabilityScenario : int {
  KelvinHelmholtzShear = 0,   // Counter-flowing dual-dye shear layer curling into glowing Cat's-Eye KH billows!
  RayleighTaylorPlume = 1,    // Heavy-over-light Boussinesq gravity instability (Atwood number A) -> mushroom plumes!
  VonKarmanVortexStreet = 2,  // Cylinder wake alternating counter-rotating vortices with live Strouhal St = f*D/U!
  SubmergedTurbulentJet = 3,  // High-momentum fluorescent nozzle jet rolling into paired vortex rings & entrainment!
};

struct FluidInstabilitiesConfig {
  FluidInstabilityScenario scenario = FluidInstabilityScenario::KelvinHelmholtzShear;
  double flow_speed = 1.45;       // Characteristic inflow / shear velocity U_0 (0.4 .. 2.8 m/s)
  double atwood_number = 0.52;    // Rayleigh-Taylor density contrast A = (rho2-rho1)/(rho2+rho1) (0.10 .. 0.85)
  double vorticity_conf = 2.6;    // Vorticity confinement strength epsilon (0.0 .. 6.0)
  double viscosity_nu = 0.00018;  // Kinematic viscosity nu (controls Reynolds number Re = U*D/nu!)
  int viz_mode = 0;               // 0=Dual-Laser LIF, 1=PIV Signed Vorticity, 2=Velocity Glow, 3=Schlieren Gradient
  double relief_height = 0.14;    // 3D vorticity-sculpted fluid relief amplitude
};

struct FluidInstabilitiesSummary {
  double sim_time = 0.0;
  double reynolds_number = 320.0;
  double strouhal_number = 0.21;
  double shedding_freq_hz = 1.6;
  double max_vorticity = 0.0;
  double enstrophy = 0.0;
  double kinetic_energy = 0.0;
  double mixing_index = 0.0;      // 0..1 interfacial mixing fraction 4*a*(1-a)
  double max_divergence = 0.0;    // Post-projection incompressibility residual
  double wake_v_rms = 0.0;        // Downstream transverse velocity RMS (vortex street amplitude!)
  int total_steps = 0;
  bool all_finite = true;
};

[[nodiscard]] FluidInstabilityScenario parseFluidInstabilityScenario(const std::string& name);
[[nodiscard]] std::string fluidInstabilityScenarioName(FluidInstabilityScenario s);

/// Scene 133 (Tab #89): Pure C++26 Real-Time 2D/3D Incompressible Navier-Stokes CFD Lab
/// with Monotone MacCormack (BFECC) Advection, Vorticity Confinement, Boussinesq Buoyancy,
/// Red-Black SOR Pressure Projection & Dual-Dye Laser-Induced Fluorescence (LIF) Optics!
class FluidInstabilitiesLif3DSolver {
 public:
  static constexpr int kNx = 160;
  static constexpr int kNy = 96;
  static constexpr int kHistoryLen = 96;

  explicit FluidInstabilitiesLif3DSolver(const FluidInstabilitiesConfig& cfg = {});

  void reset(const FluidInstabilitiesConfig& cfg, int warmup_steps = -1);
  void updateLiveControls(const FluidInstabilitiesConfig& cfg);
  void injectPerturbationPulse();
  void step(double dt_frame);

  [[nodiscard]] const FluidInstabilitiesConfig& config() const { return cfg_; }
  [[nodiscard]] const FluidInstabilitiesSummary& summary() const { return summary_; }
  // 160x96 GL_RGBA32F live fluid field: R=dye_a (cyan), G=dye_b (amber/magenta), B=signed omega_z, A=speed (or -1 if solid!)
  [[nodiscard]] const std::vector<float>& fieldTexRGBA() const { return field_rgba_; }
  [[nodiscard]] bool isSolidCell(int x, int y) const;
  [[nodiscard]] double velocityMagAt(int x, int y) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string waveformPlotJson() const;

 private:
  void stepSubstep(double dt);
  void applyBoundariesAndSources(double dt);
  void advectMacCormack(const std::vector<float>& src, std::vector<float>& dst,
                        const std::vector<float>& vel_u, const std::vector<float>& vel_v, double dt);
  void advectSemiLagrangian(const std::vector<float>& src, std::vector<float>& dst,
                            const std::vector<float>& vel_u, const std::vector<float>& vel_v, double dt);
  float sampleBilinear(const std::vector<float>& f, float fx, float fy) const;
  void projectIncompressible();
  void rebuildFieldTextureAndMetrics();

  FluidInstabilitiesConfig cfg_{};
  FluidInstabilitiesSummary summary_{};
  bool periodic_x_ = true;

  std::vector<float> u_, v_, u_old_, v_old_, tmp1_, tmp2_;
  std::vector<float> dye_a_, dye_b_, dye_old_;
  std::vector<float> div_, p_, omega_;
  std::vector<std::uint8_t> solid_;
  std::vector<float> field_rgba_;

  std::vector<double> wake_v_hist_;
  std::vector<double> enstrophy_hist_;
};

}  // namespace ms
