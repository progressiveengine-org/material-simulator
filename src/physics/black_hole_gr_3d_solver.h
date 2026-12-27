#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class BlackHoleScenario : int {
  GargantuaKerr = 0,         // Extremal Kerr a*=0.998, Doppler-beamed Novikov-Thorne disk & photon ring!
  EhtM87Radio = 1,           // Event Horizon Telescope M87* 230 GHz synchrotron radio crescent (6.5e9 Msun!)
  SchwarzschildEinstein = 2, // Pure a*=0 Schwarzschild gravitational lensing of Milky Way & Einstein rings!
  QuasarBlandfordZnajek = 3, // Supermassive Kerr quasar launching twin relativistic polar synchrotron jets!
};

struct BlackHoleGRConfig {
  BlackHoleScenario scenario = BlackHoleScenario::GargantuaKerr;
  double spin_a = 0.95;            // Dimensionless Kerr spin parameter a* = Jc / (GM^2) in [0.0 .. 0.998]
  double mass_solar = 6.5e9;       // Black hole mass in solar masses (e.g. 4.3e6 Sgr A*, 6.5e9 M87*, 1e8 Gargantua)
  double inclination_deg = 80.0;   // Observer viewing angle from spin axis (5 .. 88 deg; 80=Gargantua, 17=M87*)
  double disk_outer_rs = 9.5;      // Outer accretion disk radius in Schwarzschild radii r_s (4.5 .. 16.0)
  double doppler_strength = 1.0;   // Relativistic Doppler beaming g^4 toggle/strength (0.0 .. 1.4)
  bool show_geodesics = false;     // Overlay 3D RK4 curved null-geodesic photon trajectories around horizon!
  bool eht_230ghz_filter = false;  // Apply authentic 230 GHz EHT radio palette & VLBI angular blur
};

struct GeodesicPhotonRay {
  double impact_b_rs = 3.0;
  double deflection_deg = 0.0;
  double min_r_rs = 3.0;
  bool captured = false;
  std::vector<std::array<float, 3>> points;
};

struct BlackHoleGRSummary {
  double sim_time_s = 0.0;
  double spin_a = 0.95;
  double horizon_r_rs = 0.656;       // Kerr outer event horizon r_+ / r_s = 0.5*(1 + sqrt(1 - a*^2))
  double isco_r_rs = 0.969;          // Bardeen-Press-Teukolsky prograde Kerr ISCO radius r_ISCO / r_s
  double photon_sphere_rs = 1.50;    // Equatorial prograde photon orbit r_ph / r_s
  double shadow_radius_rs = 2.598;   // Critical shadow impact parameter b_crit / r_s (= 3*sqrt(3)/2 for a=0)
  double schwarzschild_km = 0.0;     // Physical r_s = 2GM / c^2 (km)
  double max_doppler_g = 1.0;        // Peak approaching relativistic blueshift factor g_max
  double min_doppler_g = 1.0;        // Minimum receding relativistic redshift factor g_min
  double disk_peak_temp_k = 8500.0;  // Effective Novikov-Thorne inner disk temperature (K)
  double shadow_uas = 42.0;          // Apparent angular shadow diameter (micro-arcseconds at M87 distance)
  int rays_captured = 0;
  int rays_lensed = 0;
  bool all_finite = true;
};

/// Exact analytical General Relativity reference functions (units G = c = 1, r_s = 2M)
[[nodiscard]] double evalKerrHorizonOverRs(double spin_a);
[[nodiscard]] double evalKerrIscoOverRs(double spin_a);
[[nodiscard]] double evalKerrProgradePhotonOrbitOverRs(double spin_a);
[[nodiscard]] double evalEinsteinWeakDeflectionDeg(double impact_b_rs);
[[nodiscard]] double evalNovikovThorneTempNorm(double r_rs, double r_isco_rs);
[[nodiscard]] BlackHoleScenario parseBlackHoleScenario(const std::string& name);
[[nodiscard]] std::string blackHoleScenarioName(BlackHoleScenario s);

/// Scene 126 (Tab #82): Pure C++26 General Relativity Kerr/Schwarzschild Null Geodesic RK4 Integrator,
/// Bardeen-Press-Teukolsky ISCO, Novikov-Thorne Accretion Disk & Relativistic Doppler Beaming Solver!
class BlackHoleGR3DSolver {
 public:
  explicit BlackHoleGR3DSolver(const BlackHoleGRConfig& cfg = {});

  void reset(const BlackHoleGRConfig& cfg);
  void updateLiveControls(const BlackHoleGRConfig& cfg);
  void step(double dt);

  [[nodiscard]] const BlackHoleGRConfig& config() const { return cfg_; }
  [[nodiscard]] const BlackHoleGRSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<GeodesicPhotonRay>& geodesicRays() const { return rays_; }

  /// Integrate a single exact Schwarzschild/Kerr equatorial null geodesic at impact parameter b (in r_s)
  [[nodiscard]] GeodesicPhotonRay traceNullGeodesic(double impact_b_rs, double z_offset = 0.0) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string deflectionPlotJson() const;

 private:
  void recomputeRelativisticMetricsAndRays();

  BlackHoleGRConfig cfg_{};
  BlackHoleGRSummary summary_{};
  std::vector<GeodesicPhotonRay> rays_;
};

}  // namespace ms
