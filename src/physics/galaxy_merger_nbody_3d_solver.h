#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class GalaxyMergerScenario : int {
  AntennaeTidalTails = 0,   // Toomre & Toomre (1972) NGC 4038/4039 Antennae prograde grazing tidal tails & bridge!
  MilkyWayAndromeda = 1,    // Milkomeda major merger with Chandrasekhar dynamical friction -> starburst elliptical!
  CartwheelRingGalaxy = 2,  // Bullseye vertical plunge launching an expanding radial starburst density ring!
  VeraRubinDarkMatter = 3,  // Isolated grand-design spiral contrasting flat Dark-Matter halo vs Keplerian v(r)!
};

struct GalaxyMergerConfig {
  GalaxyMergerScenario scenario = GalaxyMergerScenario::AntennaeTidalTails;
  double dark_matter_halo = 1.0;   // Dark-matter halo mass multiplier (0.0 = pure Keplerian, 1.0 = flat NFW curve, 2.0 = heavy)
  double mass_ratio_b_a = 0.78;    // Companion-to-primary galaxy mass ratio M_B / M_A (0.25 .. 1.25)
  double impact_param = 1.35;      // Orbital impact parameter / pericenter offset (0.1 .. 2.8)
  double dyn_friction = 0.14;      // Chandrasekhar dark-matter dynamical friction drag (0.0 .. 0.45)
  double inclination_deg = 36.0;   // Relative disk tilt inclination (0 .. 85 deg)
};

struct GalaxyStar3D {
  std::array<float, 3> pos{};
  std::array<float, 3> vel{};
  std::array<float, 3> rgb{};
  int galaxy_id = 0;  // 0 = Primary Galaxy A, 1 = Companion Galaxy B
  float radius_init = 1.0f;
};

struct GalaxyMergerSummary {
  double sim_time_myr = 0.0;       // Elapsed cosmic time (Myr, 1 sim unit = 100 Myr)
  double core_separation_kpc = 0.0;
  double min_separation_kpc = 0.0;
  double outer_v_kms = 225.0;      // Outer-disk rotation velocity at r = 15 kpc (km/s)
  double kepler_v_kms = 135.0;     // Reference baryonic-only Keplerian velocity at r = 15 kpc (km/s)
  double tidal_tail_extent_kpc = 0.0;  // 95th-percentile radial extent of ejected tidal tails!
  double starburst_rate_msun_yr = 0.0; // Tidally triggered star formation rate (M_sun / yr)
  double binary_energy_drift = 0.0;    // Core orbital energy conservation error (at friction = 0)
  int star_count = 0;
  int escaped_tidal_stars = 0;
  bool merged = false;
  bool all_finite = true;
};

/// Exact circular orbital speed v_c(r) with Plummer baryonic bulge + pseudo-isothermal/NFW dark-matter halo!
[[nodiscard]] double evalGalaxyCircularSpeed(double r, double m_bulge, double m_halo, double r_scale, double eps);

[[nodiscard]] GalaxyMergerScenario parseGalaxyMergerScenario(const std::string& name);
[[nodiscard]] std::string galaxyMergerScenarioName(GalaxyMergerScenario s);

/// Scene 143 (Tab #99): Pure C++26 Symplectic Velocity-Verlet N-Body Colliding Spiral Galaxies,
/// Toomre Antennae Tidal Tails, Cartwheel Starburst Ring & Vera Rubin Dark-Matter Rotation Curve Lab!
class GalaxyMergerNBody3DSolver {
 public:
  static constexpr int kStarsA = 1800;
  static constexpr int kStarsB = 1400;

  explicit GalaxyMergerNBody3DSolver(const GalaxyMergerConfig& cfg = {});

  void reset(const GalaxyMergerConfig& cfg, int warmup_frames = -1);
  void updateLiveControls(const GalaxyMergerConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const GalaxyMergerConfig& config() const { return cfg_; }
  [[nodiscard]] const GalaxyMergerSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<GalaxyStar3D>& stars() const { return stars_; }
  [[nodiscard]] const std::array<double, 3>& corePosA() const { return rA_; }
  [[nodiscard]] const std::array<double, 3>& corePosB() const { return rB_; }
  [[nodiscard]] bool hasCompanion() const { return has_companion_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string rotationCurvePlotJson() const;

 private:
  void seedGalaxyDisk(int gal_id, int count, const std::array<double, 3>& cpos, const std::array<double, 3>& cvel,
                      double m_bulge, double m_halo, double r_max, double tilt_x, double tilt_z, bool retrograde);
  std::array<double, 3> evalAccelOnStar(const std::array<double, 3>& p) const;
  void stepSymplecticSubstep(double dt);
  void updateMetrics();

  GalaxyMergerConfig cfg_{};
  GalaxyMergerSummary summary_{};
  std::vector<GalaxyStar3D> stars_;

  std::array<double, 3> rA_{}, vA_{}, rB_{}, vB_{};
  double m_bulge_a_ = 6.5, m_halo_a_ = 9.0;
  double m_bulge_b_ = 5.0, m_halo_b_ = 7.0;
  double r_halo_scale_ = 1.15;
  double softening_ = 0.24;
  double init_core_energy_ = 0.0;
  bool has_companion_ = true;
};

}  // namespace ms
