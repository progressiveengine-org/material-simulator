#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class ReentryScenario : int {
  ApolloLunarReturn = 0,   // Apollo CM Mach 36 (11.0 km/s, 58 km): 11,800 K violet-white bow shock, TOTAL S/Ka blackout!
  CrewDragonLeo = 1,       // SpaceX Crew Dragon PICA-X Mach 25 (7.6 km/s, 62 km): S-band blackout, Ka-band clear!
  MarsPerseveranceEdl = 2, // NASA Mars 2020 CO2 70-deg Aeroshell (5.6 km/s, 38 km): crimson-magenta CO2 shock plasma!
  HighAltEntryClear = 3,   // High-altitude entry interface (92 km, 3.2 km/s): faint plasma, radio communications CLEAR!
};

struct ReentryConfig {
  ReentryScenario scenario = ReentryScenario::ApolloLunarReturn;
  double velocity_kms = 11.0;      // Hypersonic entry velocity V_inf (2.5 .. 13.0 km/s)
  double altitude_km = 58.0;       // Atmospheric altitude h (25.0 .. 100.0 km)
  double aoa_deg = 18.0;           // Capsule trim angle of attack alpha (0.0 .. 45.0 deg)
  double nose_radius_m = 4.69;     // Blunt heat-shield curvature radius R_n (1.8 .. 6.5 m)
  bool mars_co2 = false;           // Earth N2/O2 vs Martian CO2 atmosphere
};

struct PlasmaStreamStreak3D {
  std::array<float, 3> head{};
  std::array<float, 3> tail{};
  std::array<float, 3> rgb{};
  float radius = 0.018f;
};

struct ReentrySummary {
  double sim_time = 0.0;
  double mach_number = 36.1;
  double density_kg_m3 = 0.0;
  double standoff_m = 0.67;          // Exact Billig (1967) detached bow shock standoff Delta (m)
  double q_conv_mw_m2 = 2.17;        // Exact Sutton-Graves (1971) stagnation convective heat flux (MW/m^2)
  double q_rad_mw_m2 = 0.0;          // Tauber-Sutton shock-layer radiative heat flux (MW/m^2)
  double q_total_mw_m2 = 2.17;
  double t_shock_k = 11800.0;        // Real-gas dissociated shock-layer temperature (K)
  double t_shield_k = 2650.0;        // Radiative-equilibrium PICA/AVCOAT heat-shield surface temp (K)
  double ablation_mm_s = 0.0;        // Pyrolytic char recession rate (mm/s)
  double decel_g = 0.0;              // Aerodynamic deceleration load (g)
  double electron_density_m3 = 0.0;  // Saha peak electron number density n_e (m^-3)
  double plasma_freq_ghz = 0.0;      // Electron plasma cutoff frequency f_p = 8.98*sqrt(n_e) (GHz)
  bool s_band_blackout = true;       // f_p > 2.2 GHz
  bool ka_band_blackout = true;      // f_p > 32.0 GHz
  bool all_finite = true;
};

/// Exact Billig (1967) hypersonic detached bow-shock standoff ratio Delta / R_n = 0.143 * exp(3.24 / M^2).
[[nodiscard]] double evalBilligStandoffRatio(double mach);

/// Exact NASA Sutton-Graves (1971) stagnation convective heat flux [MW/m^2].
[[nodiscard]] double evalSuttonGravesHeatFluxMW(double rho_kg_m3, double nose_r_m, double v_ms, bool mars_co2);

/// Exact electron plasma cutoff frequency f_p [GHz] = 8.98e-9 * sqrt(n_e [m^-3]).
[[nodiscard]] double evalPlasmaCutoffFreqGHz(double n_e_m3);

[[nodiscard]] ReentryScenario parseReentryScenario(const std::string& name);
[[nodiscard]] std::string reentryScenarioName(ReentryScenario s);

/// Scene 142 (Tab #98): Pure C++26 Hypersonic Space-Capsule Atmospheric Reentry (Mach 10-36),
/// Billig Detached Bow Shock, NASA Sutton-Graves PICA Ablation & Saha Radio-Blackout Plasma Wake Lab!
class AtmosphericReentry3DSolver {
 public:
  static constexpr int kStreamParticles = 140;

  explicit AtmosphericReentry3DSolver(const ReentryConfig& cfg = {});

  void reset(const ReentryConfig& cfg);
  void updateLiveControls(const ReentryConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const ReentryConfig& config() const { return cfg_; }
  [[nodiscard]] const ReentrySummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<PlasmaStreamStreak3D>& streaks() const { return streaks_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string corridorPlotJson() const;

 private:
  struct Particle {
    double s = 0.0;       // 0..1 parametric position from stagnation cap -> shoulder -> wake
    double phi = 0.0;     // Azimuthal angle around capsule
    double r_off = 0.0;   // Radial layer offset in shock sheath
    double speed = 1.0;
    bool is_spark = false;
  };

  void computeAerothermodynamics();
  void rebuildStreaks();

  ReentryConfig cfg_{};
  ReentrySummary summary_{};
  std::vector<Particle> parts_;
  std::vector<PlasmaStreamStreak3D> streaks_;
};

}  // namespace ms
