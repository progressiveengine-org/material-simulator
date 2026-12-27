#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class SeismicTmdScenario : int {
  TmdResonanceDuel = 0,   // Mw 7.4 resonant earthquake: Bare Tower vs Taipei-101 660-ton Golden TMD (-70% drift!)
  BaseIsolationLrb = 1,   // Lead-Rubber Bearing (LRB) Base Isolation (T_iso = 3.0 s -> -95% interstory shear!)
  CombinedSuperTower = 2, // Mw 9.0 Tohoku Megathrust: Base Isolation + 660-ton Golden TMD super-damped tower!
  DetunedTmdWarning = 3,  // Mistuned TMD (0.55x frequency ratio) showing resonance failure vs Den Hartog optimum!
};

struct SeismicTmdConfig {
  SeismicTmdScenario scenario = SeismicTmdScenario::TmdResonanceDuel;
  double earthquake_pga_g = 0.45;    // Peak ground acceleration in g (0.10 .. 1.20 g)
  double quake_freq_hz = 0.80;       // Dominant seismic excitation frequency (0.35 .. 1.80 Hz; f1 = 0.80 Hz!)
  double tmd_mass_ratio = 0.06;      // TMD mass ratio mu = m_tmd / M1* (0.02 .. 0.12)
  double tmd_tuning_mul = 1.00;      // Multiplier on Den Hartog f_opt (0.50 .. 1.60; 1.0 = optimal!)
  bool base_isolation = false;       // Enable elastomeric Lead-Rubber Bearing (LRB) base isolation on right tower
  bool tmd_enabled = true;           // Enable 660-ton golden roof pendulum TMD on right tower
};

struct SeismicTmdSummary {
  double sim_time = 0.0;
  double ground_accel_g = 0.0;
  double ground_disp_m = 0.0;
  double bare_roof_m = 0.0;          // Instantaneous unprotected left-tower roof displacement (m)
  double prot_roof_m = 0.0;          // Instantaneous protected right-tower structural roof drift (m)
  double bare_peak_roof_m = 0.0;     // Peak unprotected roof drift (m)
  double prot_peak_roof_m = 0.0;     // Peak protected structural roof drift (m)
  double drift_reduction_pct = 0.0;  // % reduction in peak structural drift achieved by protection!
  double bare_max_idr_pct = 0.0;     // Peak unprotected interstory drift ratio (%)
  double prot_max_idr_pct = 0.0;     // Peak protected interstory drift ratio (%)
  double tmd_stroke_m = 0.0;         // Instantaneous golden pendulum stroke relative to roof (m)
  double tmd_peak_stroke_m = 0.0;    // Peak golden pendulum stroke (m)
  double base_iso_disp_m = 0.0;      // Instantaneous LRB base-isolator shear displacement (m)
  double natural_freq_hz = 0.80;     // Exact 12-story 1st-mode fundamental frequency f1 (Hz)
  double den_hartog_fopt = 0.943;    // Exact Den Hartog optimal frequency ratio 1 / (1 + mu)
  double den_hartog_zopt = 0.146;    // Exact Den Hartog optimal damping ratio sqrt(3*mu / (8*(1+mu)))
  bool all_finite = true;
};

/// Exact Den Hartog (1956) optimal frequency ratio f_opt = 1 / (1 + mu) and damping zeta_opt = sqrt(3*mu / (8*(1+mu))).
[[nodiscard]] std::array<double, 2> evalDenHartogOptimum(double mu_ratio);

/// Exact analytical 2-DOF Frequency Response Function |H(g)| for unprotected vs TMD-damped skyscraper!
[[nodiscard]] std::array<double, 2> evalSeismicFrfMagnitudes(
    double g_ratio, double zeta_s, double mu_ratio, double f_tune, double zeta_t);

[[nodiscard]] SeismicTmdScenario parseSeismicTmdScenario(const std::string& name);
[[nodiscard]] std::string seismicTmdScenarioName(SeismicTmdScenario s);

/// Scene 139 (Tab #95): Pure C++26 Symplectic Newmark-beta 12-Story MDOF Structural Dynamics,
/// Den Hartog 660-Ton Tuned-Mass-Damper (TMD), LRB Base Isolation & 3D Seismic Wavefield Lab!
class SeismicTmdSkyscraper3DSolver {
 public:
  static constexpr int kStories = 12;

  explicit SeismicTmdSkyscraper3DSolver(const SeismicTmdConfig& cfg = {});

  void reset(const SeismicTmdConfig& cfg);
  void updateLiveControls(const SeismicTmdConfig& cfg);
  void triggerAftershock();
  void step(double dt_frame);

  [[nodiscard]] const SeismicTmdConfig& config() const { return cfg_; }
  [[nodiscard]] const SeismicTmdSummary& summary() const { return summary_; }
  [[nodiscard]] const std::array<double, kStories>& bareFloorsX() const { return bare_x_; }
  [[nodiscard]] const std::array<double, kStories>& protFloorsX() const { return prot_x_; }
  [[nodiscard]] const std::array<double, kStories>& bareStoryStress01() const { return bare_stress_; }
  [[nodiscard]] const std::array<double, kStories>& protStoryStress01() const { return prot_stress_; }
  [[nodiscard]] double protBaseX() const { return prot_base_x_; }
  [[nodiscard]] double tmdWorldRelX() const { return tmd_x_; }
  [[nodiscard]] double seismicSurfaceY(double wx, double wz) const;

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string frfPlotJson() const;

 private:
  struct ChainState {
    int n = 0;
    std::vector<double> m, k_below, c_below;
    std::vector<double> x, v, a;
  };

  void initChains();
  void stepNewmarkChain(ChainState& ch, double dt, double ag_ms2);
  double evalGroundAccelMs2(double t) const;

  SeismicTmdConfig cfg_{};
  SeismicTmdSummary summary_{};
  ChainState bare_chain_{};
  ChainState prot_chain_{};

  std::array<double, kStories> bare_x_{};
  std::array<double, kStories> prot_x_{};
  std::array<double, kStories> bare_stress_{};
  std::array<double, kStories> prot_stress_{};
  double prot_base_x_ = 0.0;
  double tmd_x_ = 0.0;
  double k_story_ = 1602.11;
  double w1_rad_s_ = 5.02655;
  double m_modal1_ = 6.275;
  double aftershock_t0_ = -100.0;
};

}  // namespace ms
