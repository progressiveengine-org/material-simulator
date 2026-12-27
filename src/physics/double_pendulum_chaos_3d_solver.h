#pragma once

#include <array>
#include <string>
#include <vector>

namespace ms {

enum class DoublePendulumScenario : int {
  ButterflyEnsemble24 = 0,  // 24 twin chaotic pendulums (135/135 deg, delta=1e-4 rad) -> rainbow chaos explosion!
  HighEnergyFlip = 1,       // Ultra-high-energy over-the-top somersaulting regime (166/158 deg, rapid flips!)
  RegularKamTorus = 2,      // Low-energy integrable KAM-torus motion (32/28 deg) -> permanently synchronized!
  AsymmetricMassWhip = 3,   // Heavy upper bob (m1=3 kg) + light whip tip (m2=0.6 kg) -> high-speed chaotic whip!
};

struct DoublePendulumConfig {
  DoublePendulumScenario scenario = DoublePendulumScenario::ButterflyEnsemble24;
  double init_theta1_deg = 135.0;  // Initial upper arm release angle (10 .. 175 deg)
  double init_theta2_deg = 135.0;  // Initial lower arm release angle (10 .. 175 deg)
  double perturb_exp = -4.0;       // Log10 initial butterfly perturbation delta_theta0 (-6.0 .. -2.0 -> 1e-6 .. 1e-2 rad)
  double mass_ratio_m1_m2 = 1.0;   // Mass ratio m1 / m2 (0.4 .. 4.5)
  double gravity_g = 9.81;         // Gravity acceleration (2.0 .. 18.0 m/s^2)
  bool show_trails = true;         // Render glowing 3D volumetric spectral ribbon trails!
};

struct PendulumMemberState {
  double th1 = 0.0, w1 = 0.0;
  double th2 = 0.0, w2 = 0.0;
  double z_pos = 0.0;
  std::array<float, 3> pivot{};
  std::array<float, 3> joint1{};
  std::array<float, 3> bob2{};
  std::array<float, 3> rgb{};
  std::vector<std::array<float, 3>> trail;  // Circular/FIFO 3D ribbon history of bob2!
};

struct DoublePendulumSummary {
  double sim_time = 0.0;
  double initial_energy_j = 0.0;
  double current_energy_j = 0.0;
  double energy_drift_j = 0.0;     // Exact RK4 mechanical energy conservation error |E(t) - E(0)|!
  double angular_spread_rad = 0.0; // RMS phase-space separation across the 24-pendulum ensemble (rad)
  double lyapunov_est = 0.0;       // Estimated maximal Lyapunov exponent lambda_1 (1/s)
  double lyapunov_time_s = 0.0;    // Horizon predictability time T_L = 1 / lambda_1 (s)
  double peak_tip_speed_ms = 0.0;  // Highest chaotic lower-bob velocity (m/s)
  int ensemble_size = 24;
  int total_flips = 0;             // Count of full 360-deg chaotic somersaults across ensemble!
  bool is_chaotic = true;
  bool all_finite = true;
};

/// Exact double-pendulum Lagrangian total mechanical energy E = T + V [J].
[[nodiscard]] double evalDoublePendulumEnergy(
    double th1, double w1, double th2, double w2, double m1, double m2, double L1, double L2, double g);

[[nodiscard]] DoublePendulumScenario parseDoublePendulumScenario(const std::string& name);
[[nodiscard]] std::string doublePendulumScenarioName(DoublePendulumScenario s);

/// Scene 140 (Tab #96): Pure C++26 Symplectic RK4 24-Pendulum Chaotic Ensemble, Butterfly Effect,
/// Live Maximum Lyapunov Exponent (lambda_1) & Glowing 3D Spectral Phase-Space Ribbon Lab!
class DoublePendulumChaos3DSolver {
 public:
  static constexpr int kEnsemble = 24;
  static constexpr int kMaxTrail = 54;

  explicit DoublePendulumChaos3DSolver(const DoublePendulumConfig& cfg = {});

  void reset(const DoublePendulumConfig& cfg);
  void updateLiveControls(const DoublePendulumConfig& cfg);
  void relaunchEnsemble();
  void step(double dt_frame);

  [[nodiscard]] const DoublePendulumConfig& config() const { return cfg_; }
  [[nodiscard]] const DoublePendulumSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<PendulumMemberState>& members() const { return members_; }
  [[nodiscard]] const std::vector<std::array<double, 2>>& divergenceHistory() const { return div_hist_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string lyapunovPlotJson() const;

 private:
  void stepRk4Member(PendulumMemberState& m, double dt);
  void updateKinematics(PendulumMemberState& m);

  DoublePendulumConfig cfg_{};
  DoublePendulumSummary summary_{};
  std::vector<PendulumMemberState> members_;
  std::vector<std::array<double, 2>> div_hist_;  // (time_s, log10(spread_rad))
  double m1_ = 1.0, m2_ = 1.0, l1_ = 0.95, l2_ = 0.95;
  double d0_rad_ = 1.0e-4;
  double last_hist_t_ = -1.0;
  double last_trail_t_ = -1.0;
};

}  // namespace ms
