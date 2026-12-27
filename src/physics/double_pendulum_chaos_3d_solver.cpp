#include "physics/double_pendulum_chaos_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

std::array<float, 3> spectralRainbowRgb(double t01) {
  // Rich perceptual spectral gradient: violet -> royal blue -> cyan -> emerald -> gold -> coral crimson!
  const double u = std::clamp(t01, 0.0, 1.0);
  const double h = 285.0 * (1.0 - u);  // 285 deg (violet) down to 0 deg (crimson)
  const double c = 0.92;
  const double x = c * (1.0 - std::abs(std::fmod(h / 60.0, 2.0) - 1.0));
  double r = 0.0, g = 0.0, b = 0.0;
  if (h < 60.0)       { r = c; g = x; b = 0.0; }
  else if (h < 120.0) { r = x; g = c; b = 0.0; }
  else if (h < 180.0) { r = 0.0; g = c; b = x; }
  else if (h < 240.0) { r = 0.0; g = x; b = c; }
  else if (h < 300.0) { r = x; g = 0.0; b = c; }
  else                { r = c; g = 0.0; b = x; }
  return {static_cast<float>(0.08 + r), static_cast<float>(0.08 + g), static_cast<float>(0.08 + b)};
}

std::array<double, 4> evalDeriv(
    const std::array<double, 4>& y, double m1, double m2, double L1, double L2, double g) {
  const double th1 = y[0], w1 = y[1], th2 = y[2], w2 = y[3];
  const double d = th2 - th1;
  const double sd = std::sin(d);
  const double cd = std::cos(d);
  const double M = m1 + m2;
  const double den1 = std::max(1.0e-8, M * L1 - m2 * L1 * cd * cd);
  const double den2 = (L2 / L1) * den1;

  const double dw1 =
      (m2 * L1 * w1 * w1 * sd * cd + m2 * g * std::sin(th2) * cd + m2 * L2 * w2 * w2 * sd - M * g * std::sin(th1)) / den1;
  const double dw2 =
      (-m2 * L2 * w2 * w2 * sd * cd + M * (g * std::sin(th1) * cd - L1 * w1 * w1 * sd - g * std::sin(th2))) / den2;
  return {w1, dw1, w2, dw2};
}
}  // namespace

double evalDoublePendulumEnergy(
    double th1, double w1, double th2, double w2, double m1, double m2, double L1, double L2, double g) {
  const double v1_sq = (L1 * w1) * (L1 * w1);
  const double v2_sq = v1_sq + (L2 * w2) * (L2 * w2) + 2.0 * L1 * L2 * w1 * w2 * std::cos(th1 - th2);
  const double T = 0.5 * m1 * v1_sq + 0.5 * m2 * v2_sq;
  const double V = -(m1 + m2) * g * L1 * std::cos(th1) - m2 * g * L2 * std::cos(th2);
  return T + V;
}

DoublePendulumScenario parseDoublePendulumScenario(const std::string& name) {
  if (name == "high_energy_flip" || name == "flip") return DoublePendulumScenario::HighEnergyFlip;
  if (name == "regular_kam_torus" || name == "regular") return DoublePendulumScenario::RegularKamTorus;
  if (name == "asymmetric_mass_whip" || name == "whip") return DoublePendulumScenario::AsymmetricMassWhip;
  return DoublePendulumScenario::ButterflyEnsemble24;
}

std::string doublePendulumScenarioName(DoublePendulumScenario s) {
  switch (s) {
    case DoublePendulumScenario::ButterflyEnsemble24: return "butterfly_ensemble_24";
    case DoublePendulumScenario::HighEnergyFlip: return "high_energy_flip";
    case DoublePendulumScenario::RegularKamTorus: return "regular_kam_torus";
    case DoublePendulumScenario::AsymmetricMassWhip: return "asymmetric_mass_whip";
  }
  return "butterfly_ensemble_24";
}

DoublePendulumChaos3DSolver::DoublePendulumChaos3DSolver(const DoublePendulumConfig& cfg) {
  reset(cfg);
}

void DoublePendulumChaos3DSolver::reset(const DoublePendulumConfig& cfg) {
  cfg_ = cfg;
  cfg_.init_theta1_deg = std::clamp(cfg_.init_theta1_deg, 10.0, 175.0);
  cfg_.init_theta2_deg = std::clamp(cfg_.init_theta2_deg, 10.0, 175.0);
  cfg_.perturb_exp = std::clamp(cfg_.perturb_exp, -6.0, -2.0);
  cfg_.mass_ratio_m1_m2 = std::clamp(cfg_.mass_ratio_m1_m2, 0.4, 4.5);
  cfg_.gravity_g = std::clamp(cfg_.gravity_g, 2.0, 18.0);

  m2_ = 1.0;
  m1_ = cfg_.mass_ratio_m1_m2;
  l1_ = (cfg_.scenario == DoublePendulumScenario::AsymmetricMassWhip) ? 1.08 : 0.94;
  l2_ = (cfg_.scenario == DoublePendulumScenario::AsymmetricMassWhip) ? 0.78 : 0.94;
  d0_rad_ = std::pow(10.0, cfg_.perturb_exp);

  summary_ = DoublePendulumSummary{};
  summary_.ensemble_size = kEnsemble;
  div_hist_.clear();
  members_.clear();
  members_.resize(kEnsemble);
  last_hist_t_ = -1.0;
  last_trail_t_ = -1.0;

  const double th1_0 = cfg_.init_theta1_deg * kDeg2Rad;
  const double th2_0 = cfg_.init_theta2_deg * kDeg2Rad;
  for (int k = 0; k < kEnsemble; ++k) {
    auto& m = members_[static_cast<std::size_t>(k)];
    const double frac = static_cast<double>(k) / static_cast<double>(kEnsemble - 1);
    m.th1 = th1_0;
    m.w1 = 0.0;
    // Tiny butterfly perturbation spanning 0 .. d0_rad across the 24 twin pendulums!
    m.th2 = th2_0 + frac * d0_rad_;
    m.w2 = 0.0;
    m.z_pos = -1.48 + 2.96 * frac;
    m.rgb = spectralRainbowRgb(frac);
    m.trail.clear();
    m.trail.reserve(kMaxTrail + 1);
    updateKinematics(m);
  }
  summary_.initial_energy_j = evalDoublePendulumEnergy(
      members_[0].th1, members_[0].w1, members_[0].th2, members_[0].w2, m1_, m2_, l1_, l2_, cfg_.gravity_g);
  summary_.current_energy_j = summary_.initial_energy_j;
  div_hist_.push_back({0.0, std::log10(std::max(1.0e-7, d0_rad_ * 0.29))});

  // Warm up cleanly into the breathtaking rainbow butterfly divergence moment (or crisp KAM wave)!
  const int warm_frames = (cfg_.scenario == DoublePendulumScenario::RegularKamTorus) ? 80
                        : (cfg_.scenario == DoublePendulumScenario::HighEnergyFlip ? 245 : 220);
  for (int i = 0; i < warm_frames; ++i) {
    step(1.0 / 30.0);
  }
}

void DoublePendulumChaos3DSolver::updateLiveControls(const DoublePendulumConfig& cfg) {
  cfg_.show_trails = cfg.show_trails;
  const bool need_reset =
      (std::abs(cfg.init_theta1_deg - cfg_.init_theta1_deg) > 0.2) ||
      (std::abs(cfg.init_theta2_deg - cfg_.init_theta2_deg) > 0.2) ||
      (std::abs(cfg.perturb_exp - cfg_.perturb_exp) > 0.05) ||
      (std::abs(cfg.mass_ratio_m1_m2 - cfg_.mass_ratio_m1_m2) > 0.05) ||
      (std::abs(cfg.gravity_g - cfg_.gravity_g) > 0.1);
  if (need_reset) {
    reset(cfg);
  }
}

void DoublePendulumChaos3DSolver::relaunchEnsemble() {
  reset(cfg_);
}

void DoublePendulumChaos3DSolver::updateKinematics(PendulumMemberState& m) {
  const float x0 = 0.0f;
  const float y0 = 1.65f;  // Overhead precision steel pivot axle height!
  const float z = static_cast<float>(m.z_pos);
  const float x1 = x0 + static_cast<float>(l1_ * std::sin(m.th1));
  const float y1 = y0 - static_cast<float>(l1_ * std::cos(m.th1));
  const float x2 = x1 + static_cast<float>(l2_ * std::sin(m.th2));
  const float y2 = y1 - static_cast<float>(l2_ * std::cos(m.th2));
  m.pivot = {x0, y0, z};
  m.joint1 = {x1, y1, z};
  m.bob2 = {x2, y2, z};
}

void DoublePendulumChaos3DSolver::stepRk4Member(PendulumMemberState& m, double dt) {
  const std::array<double, 4> y = {m.th1, m.w1, m.th2, m.w2};
  const auto k1 = evalDeriv(y, m1_, m2_, l1_, l2_, cfg_.gravity_g);
  std::array<double, 4> y2{}, y3{}, y4{};
  for (int i = 0; i < 4; ++i) y2[i] = y[i] + 0.5 * dt * k1[i];
  const auto k2 = evalDeriv(y2, m1_, m2_, l1_, l2_, cfg_.gravity_g);
  for (int i = 0; i < 4; ++i) y3[i] = y[i] + 0.5 * dt * k2[i];
  const auto k3 = evalDeriv(y3, m1_, m2_, l1_, l2_, cfg_.gravity_g);
  for (int i = 0; i < 4; ++i) y4[i] = y[i] + dt * k3[i];
  const auto k4 = evalDeriv(y4, m1_, m2_, l1_, l2_, cfg_.gravity_g);

  m.th1 += (dt / 6.0) * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]);
  m.w1  += (dt / 6.0) * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]);
  m.th2 += (dt / 6.0) * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]);
  m.w2  += (dt / 6.0) * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]);
}

void DoublePendulumChaos3DSolver::step(double dt_frame) {
  const double dt_clamped = std::clamp(dt_frame, 1.0e-4, 0.035);
  constexpr int kSub = 10;
  const double dt = dt_clamped / static_cast<double>(kSub);

  for (int s = 0; s < kSub; ++s) {
    for (auto& m : members_) {
      stepRk4Member(m, dt);
    }
    summary_.sim_time += dt;
  }

  const bool push_trail = (summary_.sim_time - last_trail_t_ >= 0.024);
  if (push_trail) last_trail_t_ = summary_.sim_time;

  double max_v = 0.0;
  int flips = 0;
  double mean_th1 = 0.0, mean_th2 = 0.0;
  for (auto& m : members_) {
    updateKinematics(m);
    if (push_trail) {
      m.trail.push_back(m.bob2);
      if (static_cast<int>(m.trail.size()) > kMaxTrail) {
        m.trail.erase(m.trail.begin());
      }
    }
    const double vx = l1_ * m.w1 * std::cos(m.th1) + l2_ * m.w2 * std::cos(m.th2);
    const double vy = l1_ * m.w1 * std::sin(m.th1) + l2_ * m.w2 * std::sin(m.th2);
    max_v = std::max(max_v, std::sqrt(vx * vx + vy * vy));
    flips += static_cast<int>(std::floor(std::abs(m.th2) / (2.0 * kPi)));
    mean_th1 += m.th1;
    mean_th2 += m.th2;
  }
  mean_th1 /= static_cast<double>(kEnsemble);
  mean_th2 /= static_cast<double>(kEnsemble);

  double var_sum = 0.0;
  for (const auto& m : members_) {
    const double d1 = m.th1 - mean_th1;
    const double d2 = m.th2 - mean_th2;
    var_sum += d1 * d1 + d2 * d2;
  }
  const double spread = std::sqrt(var_sum / static_cast<double>(kEnsemble));
  const double init_rms = std::max(1.0e-7, d0_rad_ * 0.288675);

  // Measure Lyapunov exponent lambda_1 cleanly before full saturation (spread < 2.2 rad)
  if (summary_.sim_time > 0.4 && spread < 2.4) {
    const double lam = std::log(std::max(spread, init_rms) / init_rms) / summary_.sim_time;
    summary_.lyapunov_est = std::max(0.0, lam);
  }
  summary_.lyapunov_time_s = (summary_.lyapunov_est > 0.05) ? (1.0 / summary_.lyapunov_est) : 99.9;
  summary_.angular_spread_rad = spread;
  summary_.peak_tip_speed_ms = std::max(summary_.peak_tip_speed_ms, max_v);
  summary_.total_flips = flips;
  summary_.is_chaotic = (spread > 0.08 || summary_.lyapunov_est > 0.25);

  summary_.current_energy_j = evalDoublePendulumEnergy(
      members_[0].th1, members_[0].w1, members_[0].th2, members_[0].w2, m1_, m2_, l1_, l2_, cfg_.gravity_g);
  summary_.energy_drift_j = std::max(summary_.energy_drift_j, std::abs(summary_.current_energy_j - summary_.initial_energy_j));
  summary_.all_finite = std::isfinite(summary_.current_energy_j) && std::isfinite(spread);

  if (summary_.sim_time - last_hist_t_ >= 0.14) {
    last_hist_t_ = summary_.sim_time;
    div_hist_.push_back({summary_.sim_time, std::log10(std::max(1.0e-7, spread))});
    if (div_hist_.size() > 96) div_hist_.erase(div_hist_.begin());
  }
}

std::string DoublePendulumChaos3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"sim_time\":%.2f,\"energy_j\":%.3f,\"energy_drift\":%.2e,"
      "\"spread_rad\":%.4f,\"lyapunov\":%.3f,\"t_lyap\":%.2f,\"peak_v\":%.2f,"
      "\"ensemble\":%d,\"flips\":%d,\"d0_exp\":%.1f,\"chaotic\":%s,\"all_finite\":%s}",
      doublePendulumScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time, summary_.current_energy_j, summary_.energy_drift_j,
      summary_.angular_spread_rad, summary_.lyapunov_est, summary_.lyapunov_time_s,
      summary_.peak_tip_speed_ms, summary_.ensemble_size, summary_.total_flips,
      cfg_.perturb_exp, summary_.is_chaotic ? "true" : "false",
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string DoublePendulumChaos3DSolver::lyapunovPlotJson() const {
  std::ostringstream os;
  os << "{\"lyapunov\":" << summary_.lyapunov_est << ",\"d0_exp\":" << cfg_.perturb_exp << ",\"pts\":[";
  for (std::size_t i = 0; i < div_hist_.size(); ++i) {
    if (i > 0) os << ",";
    os << "{\"t\":" << div_hist_[i][0] << ",\"logd\":" << div_hist_[i][1] << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
