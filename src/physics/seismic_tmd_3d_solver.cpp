#include "physics/seismic_tmd_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
constexpr double kStoryHeightM = 4.0;  // 4.0 m per floor -> 48 m 12-story building module
constexpr double kBareZeta1 = 0.020;   // 2% structural Rayleigh damping on 1st mode

// Exact O(N) Thomas algorithm for strictly symmetric diagonally-dominant tridiagonal system!
void solveTridiagonal(
    const std::vector<double>& sub,
    const std::vector<double>& diag,
    const std::vector<double>& sup,
    const std::vector<double>& rhs,
    std::vector<double>& sol) {
  const int n = static_cast<int>(diag.size());
  sol.assign(static_cast<std::size_t>(n), 0.0);
  if (n == 0) return;
  std::vector<double> c_prime(static_cast<std::size_t>(n), 0.0);
  std::vector<double> d_prime(static_cast<std::size_t>(n), 0.0);
  double denom = diag[0];
  c_prime[0] = (n > 1) ? (sup[0] / denom) : 0.0;
  d_prime[0] = rhs[0] / denom;
  for (int i = 1; i < n; ++i) {
    denom = diag[static_cast<std::size_t>(i)] - sub[static_cast<std::size_t>(i)] * c_prime[static_cast<std::size_t>(i - 1)];
    if (std::abs(denom) < 1.0e-12) denom = (denom >= 0.0 ? 1.0e-12 : -1.0e-12);
    c_prime[static_cast<std::size_t>(i)] = (i + 1 < n) ? (sup[static_cast<std::size_t>(i)] / denom) : 0.0;
    d_prime[static_cast<std::size_t>(i)] =
        (rhs[static_cast<std::size_t>(i)] - sub[static_cast<std::size_t>(i)] * d_prime[static_cast<std::size_t>(i - 1)]) / denom;
  }
  sol[static_cast<std::size_t>(n - 1)] = d_prime[static_cast<std::size_t>(n - 1)];
  for (int i = n - 2; i >= 0; --i) {
    sol[static_cast<std::size_t>(i)] =
        d_prime[static_cast<std::size_t>(i)] - c_prime[static_cast<std::size_t>(i)] * sol[static_cast<std::size_t>(i + 1)];
  }
}
}  // namespace

std::array<double, 2> evalDenHartogOptimum(double mu_ratio) {
  const double mu = std::clamp(mu_ratio, 0.005, 0.25);
  const double f_opt = 1.0 / (1.0 + mu);
  const double z_opt = std::sqrt((3.0 * mu) / (8.0 * (1.0 + mu)));
  return {f_opt, z_opt};
}

std::array<double, 2> evalSeismicFrfMagnitudes(
    double g_ratio, double zeta_s, double mu_ratio, double f_tune, double zeta_t) {
  const double g = std::max(0.05, g_ratio);
  const double g2 = g * g;
  const double f2 = f_tune * f_tune;
  const double bare = 1.0 / std::sqrt(std::pow(1.0 - g2, 2.0) + std::pow(2.0 * zeta_s * g, 2.0));

  const double num = std::pow(f2 - g2, 2.0) + std::pow(2.0 * zeta_t * f_tune * g, 2.0);
  const double re_d = (1.0 - g2) * (f2 - g2) - mu_ratio * f2 * g2 - 4.0 * zeta_s * zeta_t * f_tune * g2;
  const double im_d = 2.0 * zeta_t * f_tune * g * (1.0 - g2 - mu_ratio * g2) + 2.0 * zeta_s * g * (f2 - g2);
  const double tmd = std::sqrt(num / std::max(1.0e-12, re_d * re_d + im_d * im_d));
  return {bare, tmd};
}

SeismicTmdScenario parseSeismicTmdScenario(const std::string& name) {
  if (name == "base_isolation_lrb" || name == "isolation") return SeismicTmdScenario::BaseIsolationLrb;
  if (name == "combined_super_tower" || name == "combined") return SeismicTmdScenario::CombinedSuperTower;
  if (name == "detuned_tmd_warning" || name == "detuned") return SeismicTmdScenario::DetunedTmdWarning;
  return SeismicTmdScenario::TmdResonanceDuel;
}

std::string seismicTmdScenarioName(SeismicTmdScenario s) {
  switch (s) {
    case SeismicTmdScenario::TmdResonanceDuel: return "tmd_resonance_duel";
    case SeismicTmdScenario::BaseIsolationLrb: return "base_isolation_lrb";
    case SeismicTmdScenario::CombinedSuperTower: return "combined_super_tower";
    case SeismicTmdScenario::DetunedTmdWarning: return "detuned_tmd_warning";
  }
  return "tmd_resonance_duel";
}

SeismicTmdSkyscraper3DSolver::SeismicTmdSkyscraper3DSolver(const SeismicTmdConfig& cfg) {
  reset(cfg);
}

void SeismicTmdSkyscraper3DSolver::reset(const SeismicTmdConfig& cfg) {
  cfg_ = cfg;
  cfg_.earthquake_pga_g = std::clamp(cfg_.earthquake_pga_g, 0.10, 1.20);
  cfg_.quake_freq_hz = std::clamp(cfg_.quake_freq_hz, 0.35, 1.80);
  cfg_.tmd_mass_ratio = std::clamp(cfg_.tmd_mass_ratio, 0.02, 0.12);
  cfg_.tmd_tuning_mul = std::clamp(cfg_.tmd_tuning_mul, 0.50, 1.60);

  // Enforce scenario flags cleanly
  if (cfg_.scenario == SeismicTmdScenario::TmdResonanceDuel) {
    cfg_.tmd_enabled = true;
    cfg_.base_isolation = false;
  } else if (cfg_.scenario == SeismicTmdScenario::BaseIsolationLrb) {
    cfg_.tmd_enabled = false;
    cfg_.base_isolation = true;
  } else if (cfg_.scenario == SeismicTmdScenario::CombinedSuperTower) {
    cfg_.tmd_enabled = true;
    cfg_.base_isolation = true;
  } else if (cfg_.scenario == SeismicTmdScenario::DetunedTmdWarning) {
    cfg_.tmd_enabled = true;
    cfg_.base_isolation = false;
    if (std::abs(cfg_.tmd_tuning_mul - 1.0) < 0.05) cfg_.tmd_tuning_mul = 0.55;
  }

  summary_ = SeismicTmdSummary{};
  aftershock_t0_ = -100.0;
  initChains();

  // Warm up 6.5 s of earthquake shaking so resonance contrast & TMD phase-lag shine immediately on Frame 1!
  for (int i = 0; i < 195; ++i) {
    step(1.0 / 30.0);
  }
}

void SeismicTmdSkyscraper3DSolver::updateLiveControls(const SeismicTmdConfig& cfg) {
  cfg_.earthquake_pga_g = std::clamp(cfg.earthquake_pga_g, 0.10, 1.20);
  cfg_.quake_freq_hz = std::clamp(cfg.quake_freq_hz, 0.35, 1.80);
  const bool rebuild_mats =
      (std::abs(cfg.tmd_mass_ratio - cfg_.tmd_mass_ratio) > 1.0e-4) ||
      (std::abs(cfg.tmd_tuning_mul - cfg_.tmd_tuning_mul) > 1.0e-4) ||
      (cfg.base_isolation != cfg_.base_isolation) ||
      (cfg.tmd_enabled != cfg_.tmd_enabled);
  cfg_.tmd_mass_ratio = std::clamp(cfg.tmd_mass_ratio, 0.02, 0.12);
  cfg_.tmd_tuning_mul = std::clamp(cfg.tmd_tuning_mul, 0.50, 1.60);
  cfg_.base_isolation = cfg.base_isolation;
  cfg_.tmd_enabled = cfg.tmd_enabled;
  if (rebuild_mats) {
    reset(cfg_);
  }
}

void SeismicTmdSkyscraper3DSolver::triggerAftershock() {
  aftershock_t0_ = summary_.sim_time;
}

void SeismicTmdSkyscraper3DSolver::initChains() {
  // Exact 12-story shear building with analytical fundamental mode f1 = 0.80 Hz (T1 = 1.25 s)
  const double f1 = 0.80;
  w1_rad_s_ = 2.0 * kPi * f1;
  const double sin1 = std::sin(kPi / (2.0 * (2.0 * kStories + 1.0)));
  k_story_ = std::pow(w1_rad_s_ / (2.0 * sin1), 2.0);
  const double c_story = (2.0 * kBareZeta1 / w1_rad_s_) * k_story_;

  // Exact analytical 1st-mode generalized mass M1* = sum sin^2((2j-1)pi / (2(2N+1))) / sin^2(...)
  double num_m = 0.0;
  const double top_mode = std::sin((2.0 * kStories - 1.0) * kPi / (2.0 * (2.0 * kStories + 1.0)));
  for (int j = 1; j <= kStories; ++j) {
    const double phi_j = std::sin((2.0 * j - 1.0) * kPi / (2.0 * (2.0 * kStories + 1.0))) / top_mode;
    num_m += phi_j * phi_j;
  }
  m_modal1_ = num_m;  // ~ 6.275 out of 12.0 floor masses

  const auto dh = evalDenHartogOptimum(cfg_.tmd_mass_ratio);
  summary_.natural_freq_hz = f1;
  summary_.den_hartog_fopt = dh[0];
  summary_.den_hartog_zopt = dh[1];

  // 1. Bare Unprotected 12-DOF Tower
  bare_chain_.n = kStories;
  bare_chain_.m.assign(kStories, 1.0);
  bare_chain_.k_below.assign(kStories, k_story_);
  bare_chain_.c_below.assign(kStories, c_story);
  bare_chain_.x.assign(kStories, 0.0);
  bare_chain_.v.assign(kStories, 0.0);
  bare_chain_.a.assign(kStories, 0.0);

  // 2. Protected Tower: [optional Base Isolator DOF 0] + 12 floors + [optional Roof TMD DOF]
  const int off = cfg_.base_isolation ? 1 : 0;
  const int n_prot = kStories + off + (cfg_.tmd_enabled ? 1 : 0);
  prot_chain_.n = n_prot;
  prot_chain_.m.assign(static_cast<std::size_t>(n_prot), 1.0);
  prot_chain_.k_below.assign(static_cast<std::size_t>(n_prot), k_story_);
  prot_chain_.c_below.assign(static_cast<std::size_t>(n_prot), c_story);
  prot_chain_.x.assign(static_cast<std::size_t>(n_prot), 0.0);
  prot_chain_.v.assign(static_cast<std::size_t>(n_prot), 0.0);
  prot_chain_.a.assign(static_cast<std::size_t>(n_prot), 0.0);

  if (cfg_.base_isolation) {
    const double m_base = 1.5;
    const double m_total = static_cast<double>(kStories) + m_base;
    const double w_iso = 2.0 * kPi / 3.0;  // Long-period Lead-Rubber Bearing T_iso = 3.0 s!
    prot_chain_.m[0] = m_base;
    prot_chain_.k_below[0] = m_total * w_iso * w_iso;
    prot_chain_.c_below[0] = 2.0 * 0.14 * m_total * w_iso;
  }
  if (cfg_.tmd_enabled) {
    const int ti = off + kStories;
    const double m_tmd = cfg_.tmd_mass_ratio * m_modal1_;
    const double w_tmd = cfg_.tmd_tuning_mul * dh[0] * w1_rad_s_;
    prot_chain_.m[static_cast<std::size_t>(ti)] = m_tmd;
    prot_chain_.k_below[static_cast<std::size_t>(ti)] = m_tmd * w_tmd * w_tmd;
    prot_chain_.c_below[static_cast<std::size_t>(ti)] = 2.0 * dh[1] * m_tmd * w_tmd;
  }
}

double SeismicTmdSkyscraper3DSolver::evalGroundAccelMs2(double t) const {
  const double pga_ms2 = cfg_.earthquake_pga_g * kGravity;
  const double w = 2.0 * kPi * cfg_.quake_freq_hz;
  // Continuous realistic strong-motion envelope (gentle ramp + subtle modulation + aftershock burst!)
  const double ramp = std::min(1.0, t / 1.4);
  const double mod = 0.78 + 0.22 * std::sin(0.35 * t);
  const double dt_as = t - aftershock_t0_;
  const double aftershock = (dt_as >= 0.0 && dt_as < 5.0)
                                ? (0.75 * std::exp(-0.55 * dt_as) * std::sin(w * dt_as))
                                : 0.0;
  const double sig = 0.78 * std::sin(w * t) + 0.18 * std::sin(1.42 * w * t + 0.8) + 0.08 * std::cos(2.35 * w * t);
  return pga_ms2 * ramp * (mod * sig + aftershock);
}

void SeismicTmdSkyscraper3DSolver::stepNewmarkChain(ChainState& ch, double dt, double ag_ms2) {
  const int n = ch.n;
  if (n <= 0) return;
  constexpr double beta = 0.25;
  constexpr double gamma = 0.50;
  const double a0 = 1.0 / (beta * dt * dt);
  const double a1 = gamma / (beta * dt);
  const double a2 = 1.0 / (beta * dt);
  const double a3 = 1.0 / (2.0 * beta) - 1.0;
  const double a4 = gamma / beta - 1.0;
  const double a5 = dt * (gamma / (2.0 * beta) - 1.0);

  std::vector<double> sub(static_cast<std::size_t>(n), 0.0);
  std::vector<double> diag(static_cast<std::size_t>(n), 0.0);
  std::vector<double> sup(static_cast<std::size_t>(n), 0.0);
  std::vector<double> rhs(static_cast<std::size_t>(n), 0.0);

  // Assemble exact tridiagonal Keff = K + a0*M + a1*C and effective RHS!
  for (int i = 0; i < n; ++i) {
    const std::size_t ui = static_cast<std::size_t>(i);
    const double k_lo = ch.k_below[ui];
    const double c_lo = ch.c_below[ui];
    const double k_hi = (i + 1 < n) ? ch.k_below[ui + 1] : 0.0;
    const double c_hi = (i + 1 < n) ? ch.c_below[ui + 1] : 0.0;

    diag[ui] = (k_lo + k_hi) + a0 * ch.m[ui] + a1 * (c_lo + c_hi);
    if (i > 0) sub[ui] = -(k_lo + a1 * c_lo);
    if (i + 1 < n) sup[ui] = -(k_hi + a1 * c_hi);

    const double q_m = a0 * ch.x[ui] + a2 * ch.v[ui] + a3 * ch.a[ui];
    const double q_c = a1 * ch.x[ui] + a4 * ch.v[ui] + a5 * ch.a[ui];
    double c_term = (c_lo + c_hi) * q_c;
    if (i > 0) {
      const double q_c_prev = a1 * ch.x[ui - 1] + a4 * ch.v[ui - 1] + a5 * ch.a[ui - 1];
      c_term -= c_lo * q_c_prev;
    }
    if (i + 1 < n) {
      const double q_c_next = a1 * ch.x[ui + 1] + a4 * ch.v[ui + 1] + a5 * ch.a[ui + 1];
      c_term -= c_hi * q_c_next;
    }
    rhs[ui] = -ch.m[ui] * ag_ms2 + ch.m[ui] * q_m + c_term;
  }

  std::vector<double> xn;
  solveTridiagonal(sub, diag, sup, rhs, xn);
  for (int i = 0; i < n; ++i) {
    const std::size_t ui = static_cast<std::size_t>(i);
    const double an = a0 * (xn[ui] - ch.x[ui]) - a2 * ch.v[ui] - a3 * ch.a[ui];
    const double vn = ch.v[ui] + dt * ((1.0 - gamma) * ch.a[ui] + gamma * an);
    ch.x[ui] = xn[ui];
    ch.v[ui] = vn;
    ch.a[ui] = an;
  }
}

void SeismicTmdSkyscraper3DSolver::step(double dt_frame) {
  const double dt_clamped = std::clamp(dt_frame, 1.0e-4, 0.04);
  constexpr int kSub = 4;
  const double dt = dt_clamped / static_cast<double>(kSub);

  double ag = 0.0;
  for (int s = 0; s < kSub; ++s) {
    summary_.sim_time += dt;
    ag = evalGroundAccelMs2(summary_.sim_time);
    stepNewmarkChain(bare_chain_, dt, ag);
    stepNewmarkChain(prot_chain_, dt, ag);
  }

  const int off = cfg_.base_isolation ? 1 : 0;
  prot_base_x_ = cfg_.base_isolation ? prot_chain_.x[0] : 0.0;

  double bare_idr_now = 0.0;
  double prot_idr_now = 0.0;
  for (int i = 0; i < kStories; ++i) {
    const std::size_t ui = static_cast<std::size_t>(i);
    bare_x_[ui] = bare_chain_.x[ui];
    prot_x_[ui] = prot_chain_.x[static_cast<std::size_t>(off + i)];

    const double b_prev = (i == 0) ? 0.0 : bare_x_[ui - 1];
    const double p_prev = (i == 0) ? prot_base_x_ : prot_x_[ui - 1];
    const double b_idr = 100.0 * std::abs(bare_x_[ui] - b_prev) / kStoryHeightM;
    const double p_idr = 100.0 * std::abs(prot_x_[ui] - p_prev) / kStoryHeightM;
    bare_idr_now = std::max(bare_idr_now, b_idr);
    prot_idr_now = std::max(prot_idr_now, p_idr);
    // Normalize interstory drift ratio 0..3.5% -> 0..1 structural shear stress colormap!
    bare_stress_[ui] = std::clamp(b_idr / 3.2, 0.0, 1.0);
    prot_stress_[ui] = std::clamp(p_idr / 3.2, 0.0, 1.0);
  }

  const double bare_roof = bare_x_[kStories - 1];
  const double prot_roof_rel = prot_x_[kStories - 1] - prot_base_x_;
  if (cfg_.tmd_enabled) {
    tmd_x_ = prot_chain_.x[static_cast<std::size_t>(off + kStories)];
    summary_.tmd_stroke_m = tmd_x_ - prot_x_[kStories - 1];
    summary_.tmd_peak_stroke_m = std::max(summary_.tmd_peak_stroke_m, std::abs(summary_.tmd_stroke_m));
  } else {
    tmd_x_ = prot_x_[kStories - 1];
    summary_.tmd_stroke_m = 0.0;
  }

  const double w = 2.0 * kPi * cfg_.quake_freq_hz;
  summary_.ground_accel_g = ag / kGravity;
  summary_.ground_disp_m = -(ag / std::max(1.0, w * w));
  summary_.bare_roof_m = bare_roof;
  summary_.prot_roof_m = prot_roof_rel;
  summary_.bare_peak_roof_m = std::max(summary_.bare_peak_roof_m, std::abs(bare_roof));
  summary_.prot_peak_roof_m = std::max(summary_.prot_peak_roof_m, std::abs(prot_roof_rel));
  summary_.bare_max_idr_pct = std::max(summary_.bare_max_idr_pct, bare_idr_now);
  summary_.prot_max_idr_pct = std::max(summary_.prot_max_idr_pct, prot_idr_now);
  summary_.base_iso_disp_m = prot_base_x_;

  if (summary_.bare_peak_roof_m > 1.0e-5) {
    summary_.drift_reduction_pct =
        100.0 * (1.0 - summary_.prot_peak_roof_m / summary_.bare_peak_roof_m);
  }
  summary_.all_finite = std::isfinite(bare_roof) && std::isfinite(prot_roof_rel) && std::isfinite(summary_.tmd_stroke_m);
}

double SeismicTmdSkyscraper3DSolver::seismicSurfaceY(double wx, double wz) const {
  // Propagating P-wave (fast, low-amp) + Rayleigh surface wave (dominant retrograde crest) across urban basin!
  const double amp = 0.13 * std::clamp(cfg_.earthquake_pga_g / 0.45, 0.35, 2.2);
  const double k_r = 1.85;
  const double w = 2.0 * kPi * cfg_.quake_freq_hz;
  const double rayleigh = std::sin(k_r * wx - w * summary_.sim_time + 0.18 * wz);
  const double p_wave = 0.32 * std::sin(3.2 * wx - 1.75 * w * summary_.sim_time);
  // Attenuate slightly at outer edges so ground slab sits cleanly on studio base
  const double env = std::exp(-0.045 * (wx * wx * 0.35 + wz * wz * 0.55));
  return amp * env * (rayleigh + p_wave);
}

std::string SeismicTmdSkyscraper3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"sim_time\":%.3f,\"pga_g\":%.2f,\"freq_hz\":%.2f,"
      "\"ground_g\":%.2f,\"bare_roof\":%.3f,\"prot_roof\":%.3f,"
      "\"bare_peak\":%.3f,\"prot_peak\":%.3f,\"reduction_pct\":%.1f,"
      "\"bare_idr\":%.2f,\"prot_idr\":%.2f,\"tmd_stroke\":%.2f,\"tmd_peak\":%.2f,"
      "\"iso_disp\":%.3f,\"f1\":%.2f,\"f_opt\":%.3f,\"z_opt\":%.3f,"
      "\"tmd_on\":%s,\"iso_on\":%s,\"all_finite\":%s}",
      seismicTmdScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time, cfg_.earthquake_pga_g, cfg_.quake_freq_hz,
      summary_.ground_accel_g, summary_.bare_roof_m, summary_.prot_roof_m,
      summary_.bare_peak_roof_m, summary_.prot_peak_roof_m, summary_.drift_reduction_pct,
      summary_.bare_max_idr_pct, summary_.prot_max_idr_pct,
      summary_.tmd_stroke_m, summary_.tmd_peak_stroke_m,
      summary_.base_iso_disp_m, summary_.natural_freq_hz,
      summary_.den_hartog_fopt, summary_.den_hartog_zopt,
      cfg_.tmd_enabled ? "true" : "false",
      cfg_.base_isolation ? "true" : "false",
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string SeismicTmdSkyscraper3DSolver::frfPlotJson() const {
  const auto dh = evalDenHartogOptimum(cfg_.tmd_mass_ratio);
  const double f_tune = cfg_.tmd_tuning_mul * dh[0];
  std::ostringstream os;
  os << "{\"cur_g\":" << (cfg_.quake_freq_hz / summary_.natural_freq_hz) << ",\"samples\":[";
  constexpr int kN = 48;
  for (int i = 0; i <= kN; ++i) {
    const double g = 0.25 + 1.55 * (static_cast<double>(i) / static_cast<double>(kN));
    const auto mags = evalSeismicFrfMagnitudes(g, kBareZeta1, cfg_.tmd_mass_ratio, f_tune, dh[1]);
    double prot_mag = mags[1];
    if (cfg_.base_isolation) {
      // Base isolation shifts structural mode down to g_iso = f_iso / f1 = 0.333 / 0.80 = 0.417!
      const double g_iso = g / 0.417;
      prot_mag = 1.0 / std::sqrt(std::pow(1.0 - g_iso * g_iso, 2.0) + std::pow(2.0 * 0.14 * g_iso, 2.0));
      prot_mag = std::min(prot_mag, mags[1]);
    }
    if (i > 0) os << ",";
    os << "{\"g\":" << g << ",\"bare\":" << std::min(28.0, mags[0]) << ",\"prot\":" << std::min(28.0, prot_mag) << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
