#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class TokamakScenario : int {
  IterQ10Burning = 0,   // ITER 5.3 T, 15 MA, 150 MK D-T Burning Plasma (Q = 10, 500 MW fusion power!)
  SparcHts12T = 1,      // Compact High-Field 12.2 T REBCO HTS SPARC Tokamak (extreme B^2/2mu0 = 59 MPa!)
  ElmEdgeBurst = 2,     // H-mode Edge-Localized Mode (ELM) pedestal filament eruption striking tungsten divertor!
  KinkDisruption = 3,   // Low-q95 (< 2.0) Kruskal-Shafranov kink instability & thermal quench disruption!
};

struct TokamakFusionConfig {
  TokamakScenario scenario = TokamakScenario::IterQ10Burning;
  double toroidal_field_t = 5.3;    // Toroidal magnetic field B_t on axis (2.5 .. 14.0 T)
  double plasma_current_ma = 15.0;  // Toroidal plasma current I_p (4.0 .. 22.0 MA)
  double core_temp_kev = 14.5;      // Core D-T ion temperature T_i (2.0 .. 32.0 keV; 1 keV = 11.6 MK!)
  double density_1e20 = 1.05;       // Core electron/ion density n_e (0.3 .. 3.5 x 10^20 m^-3)
  double aux_heating_mw = 50.0;     // External NBI + ECRH auxiliary heating power P_aux (10.0 .. 120.0 MW)
  bool cutaway_vessel = true;       // 270-deg cutaway of vacuum vessel & TF magnets to view burning plasma!
};

struct FusionIonParticle {
  double phi = 0.0;      // Toroidal angle (rad)
  double theta = 0.0;    // Poloidal angle (rad)
  double rho = 0.5;      // Normalized minor flux radius [0.15 .. 0.96]
  double v_par = 1.0;    // Parallel guiding-center velocity along helical B-field
  bool is_alpha = false; // 3.5 MeV fusion alpha particle (gold) vs D-T fuel ion (magenta-cyan)
  float x = 0.0f, y = 0.0f, z = 0.0f;
};

struct TokamakFusionSummary {
  double sim_time = 0.0;
  double major_r_m = 6.2;            // Major torus radius R_0 (m)
  double minor_a_m = 2.0;            // Minor plasma radius a (m)
  double elongation_k = 1.70;        // D-shape vertical elongation kappa
  double triangularity_d = 0.33;     // D-shape triangularity delta
  double core_temp_mk = 168.0;       // Core ion temperature (million Kelvin)
  double reactivity_m3s = 0.0;       // Exact Bosch-Hale D-T fusion reactivity <sigma*v> (m^3/s)
  double fusion_power_mw = 500.0;    // Total D-T fusion power P_fus (MW: 80% 14.1 MeV neutrons + 20% 3.5 MeV alphas)
  double alpha_heating_mw = 100.0;   // Self-heating 3.5 MeV alpha power P_alpha = 0.2 * P_fus (MW)
  double fusion_gain_q = 10.0;       // Fusion energy gain Q = P_fus / P_aux
  double triple_product = 0.0;       // Lawson triple product n * T * tau_E (x 10^21 keV*s/m^3; ignition ~ 3.0!)
  double tau_e_sec = 3.7;            // IPB98(y,2) energy confinement time tau_E (s)
  double q95_safety = 3.1;           // Edge MHD safety factor q_95 (must stay > 2.0 to avoid Kruskal-Shafranov kink!)
  double mag_pressure_mpa = 11.2;    // Magnetic confinement pressure B^2 / (2 * mu_0) (MPa)
  double divertor_heat_mw_m2 = 9.5;  // Peak tungsten divertor strike-point heat flux (MW/m^2; limit ~ 15 MW/m^2)
  double greenwald_frac = 0.85;      // Density fraction n / n_GW (Greenwald limit = 1.0)
  bool kink_disrupting = false;      // True when q_95 < 2.0 or KinkDisruption mode active!
  bool elm_burst_active = false;
  bool ignited = false;              // True when Q >= 10 / Lawson triple product approaches ignition!
  bool all_finite = true;
};

/// Exact Bosch-Hale (1992, Nuclear Fusion) D-T fusion reactivity <sigma*v>(T_keV) in m^3/s!
[[nodiscard]] double evalBoschHaleDTReactivity(double temp_kev);
/// Exact Miller Grad-Shafranov D-shaped flux surface point (R, Z) in meters
void evalMillerFluxSurface(
    double R0, double a, double kappa, double delta, double rho, double theta, double& out_R, double& out_Z);
[[nodiscard]] TokamakScenario parseTokamakScenario(const std::string& name);
[[nodiscard]] std::string tokamakScenarioName(TokamakScenario s);

/// Scene 131 (Tab #87): Pure C++26 ITER/SPARC Tokamak Magnetic Confinement Fusion Plasma Lab!
/// Exact Bosch-Hale D-T Reactivity, Lawson Triple Product n*T*tau_E, Grad-Shafranov D-Shaped Equilibrium,
/// Edge Safety Factor q_95 Kink Stability & Helical 3D Guiding-Center Fusion Alpha Particle Orbits!
class TokamakPlasmaFusion3DSolver {
 public:
  static constexpr int kParticleCount = 180;

  explicit TokamakPlasmaFusion3DSolver(const TokamakFusionConfig& cfg = {});

  void reset(const TokamakFusionConfig& cfg);
  void updateLiveControls(const TokamakFusionConfig& cfg);
  void triggerElmBurst();
  void step(double dt_frame);

  [[nodiscard]] const TokamakFusionConfig& config() const { return cfg_; }
  [[nodiscard]] const TokamakFusionSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<FusionIonParticle>& particles() const { return particles_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string lawsonPlotJson() const;

 private:
  void updateEquilibriumAndFusion();
  void updateParticlePositions();

  TokamakFusionConfig cfg_{};
  TokamakFusionSummary summary_{};
  std::vector<FusionIonParticle> particles_;
  double elm_pulse_ = 0.0;
  std::uint32_t rng_ = 0xF0510AA5u;

  double nextRand01();
};

}  // namespace ms
