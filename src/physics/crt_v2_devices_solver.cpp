// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/crt_v2_devices_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

std::array<double, 3> sampleTestPattern(int pattern, double u, double v) {
  if (pattern == 1) {
    // Crisp high-contrast checkerboard for landing distortion verification
    const int cx = static_cast<int>(u * 8.0);
    const int cy = static_cast<int>(v * 6.0);
    const bool white = ((cx + cy) % 2) == 0;
    return white ? std::array<double, 3>{0.95, 0.96, 0.98} : std::array<double, 3>{0.06, 0.08, 0.14};
  }
  if (pattern == 2) {
    // Precision convergence crosshatch grid
    const double gx = std::abs(std::fmod(u * 6.0 + 0.08, 1.0) - 0.08);
    const double gy = std::abs(std::fmod(v * 5.0 + 0.08, 1.0) - 0.08);
    const bool line = (gx < 0.09 || gy < 0.11);
    return line ? std::array<double, 3>{0.95, 0.98, 1.0} : std::array<double, 3>{0.04, 0.06, 0.10};
  }
  // Classic SMPTE 7-stripe broadcast color bars: White, Yellow, Cyan, Green, Magenta, Red, Blue
  static constexpr double kBars[7][3] = {
      {0.92, 0.92, 0.92},
      {0.92, 0.88, 0.14},
      {0.14, 0.88, 0.92},
      {0.18, 0.86, 0.24},
      {0.88, 0.22, 0.86},
      {0.92, 0.20, 0.18},
      {0.18, 0.30, 0.94},
  };
  const int idx = std::clamp(static_cast<int>(u * 7.0), 0, 6);
  return {kBars[idx][0], kBars[idx][1], kBars[idx][2]};
}
}  // namespace

CrtV2DeviceMode parseCrtV2DeviceMode(std::string_view name) noexcept {
  if (name == "bldc" || name == "motor" || name == "BldcMotorElectromag") {
    return CrtV2DeviceMode::BldcMotorElectromag;
  }
  if (name == "superconductor" || name == "meissner" || name == "SuperconductorMeissner") {
    return CrtV2DeviceMode::SuperconductorMeissner;
  }
  return CrtV2DeviceMode::CrtTvFullRaster;
}

CrtV2DevicesSolver::CrtV2DevicesSolver(const CrtV2DeviceConfig& cfg) : cfg_(cfg) {
  screen_.resize(static_cast<std::size_t>(sw_ * sh_));
  for (int iy = 0; iy < sh_; ++iy) {
    for (int ix = 0; ix < sw_; ++ix) {
      auto& px = screen_[static_cast<std::size_t>(iy * sw_ + ix)];
      px.ix = ix;
      px.iy = iy;
    }
  }
  (void)step(0.02);
}

void CrtV2DevicesSolver::configure(const CrtV2DeviceConfig& cfg) {
  cfg_ = cfg;
  (void)step(0.02);
}

void CrtV2DevicesSolver::triggerDegauss() {
  degauss_timer_s_ = 1.8;  // Classic 1.8-second decaying 60 Hz AC degauss coil envelope!
}

void CrtV2DevicesSolver::updateCrtRaster(double dt_s) {
  const double kv = clampVal(cfg_.anode_kv, 8.0, 36.0);
  // Relativistic electron velocity beta = v / c = sqrt(1 - 1 / (1 + eV/mc^2)^2)
  const double gamma = 1.0 + (kv * 1000.0) / 510998.95;
  const double beta = std::sqrt(std::max(0.0, 1.0 - 1.0 / (gamma * gamma)));

  // External Neodymium magnet induces residual shadow-mask magnetization; degauss coil erases it!
  const double ext_m = clampVal(cfg_.magnet_moment_am2, 0.0, 25.0);
  if (ext_m > 0.5) {
    residual_mag_ = std::max(residual_mag_, ext_m * 0.45);
  }
  double degauss_shake = 0.0;
  if (degauss_timer_s_ > 0.0) {
    degauss_timer_s_ = std::max(0.0, degauss_timer_s_ - dt_s);
    const double env = degauss_timer_s_ / 1.8;
    degauss_shake = 0.28 * env * std::sin(2.0 * kPi * 12.0 * time_s_);
    residual_mag_ *= std::exp(-3.2 * dt_s);
  }

  // Shadow-mask beam heating & thermal doming (Invar 36 vs Steel mask)
  const double mask_temp_c = 28.0 + kv * 1.45;
  const double doming_um = (mask_temp_c - 22.0) * 0.65;
  const double eff_mag = ext_m + residual_mag_;
  const double mx = clampVal(cfg_.magnet_x_norm, -1.0, 1.0) * 0.5 + 0.5;

  double max_misconv_mm = 0.0;
  for (int iy = 0; iy < sh_; ++iy) {
    for (int ix = 0; ix < sw_; ++ix) {
      const double u = (static_cast<double>(ix) + 0.5) / static_cast<double>(sw_);
      const double v = (static_cast<double>(iy) + 0.5) / static_cast<double>(sh_);

      // Local dipole Lorentz deflection rotates R, G, B beams across shadow-mask phosphor triads!
      const double dist2 = (u - mx) * (u - mx) + (v - 0.5) * (v - 0.5) + 0.04;
      const double b_local = (eff_mag * 0.012) / dist2;
      const double shift_u = clampVal(b_local * 0.045 + degauss_shake * (v - 0.5), -0.35, 0.35);
      const double purity_rot = clampVal(b_local * 0.65, 0.0, 3.14);
      max_misconv_mm = std::max(max_misconv_mm, std::abs(shift_u) * 320.0);

      // Sample RGB channels with physical spatial misconvergence & phosphor triad color shift
      const auto c_r = sampleTestPattern(cfg_.test_pattern, clampVal(u + shift_u * 1.25, 0.0, 0.999), v);
      const auto c_g = sampleTestPattern(cfg_.test_pattern, clampVal(u + shift_u * 0.40, 0.0, 0.999), v);
      const auto c_b = sampleTestPattern(cfg_.test_pattern, clampVal(u - shift_u * 1.15, 0.0, 0.999), v);

      double r_out = c_r[0] * std::cos(purity_rot * 0.5) + c_b[2] * std::sin(purity_rot * 0.5);
      double g_out = c_g[1] * std::cos(purity_rot * 0.4) + c_r[0] * std::sin(purity_rot * 0.4);
      double b_out = c_b[2] * std::cos(purity_rot * 0.5) + c_g[1] * std::sin(purity_rot * 0.5);

      auto& px = screen_[static_cast<std::size_t>(iy * sw_ + ix)];
      // P22 phosphor exponential persistence blend
      const double persist = 0.35;
      px.r = clampVal(persist * px.r + (1.0 - persist) * std::abs(r_out), 0.0, 1.0);
      px.g = clampVal(persist * px.g + (1.0 - persist) * std::abs(g_out), 0.0, 1.0);
      px.b = clampVal(persist * px.b + (1.0 - persist) * std::abs(b_out), 0.0, 1.0);
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.beam_beta = beta;
  summary_.mask_temp_c = mask_temp_c;
  summary_.mask_doming_um = doming_um;
  summary_.rgb_misconvergence_mm = max_misconv_mm;
  summary_.residual_magnetization = residual_mag_;
  summary_.degaussing_active = (degauss_timer_s_ > 0.01);
}

void CrtV2DevicesSolver::evaluateBldc(double dt_s) {
  const double I_rms = clampVal(cfg_.stator_current_a, 2.0, 320.0);
  const double rpm = clampVal(cfg_.motor_rpm, 100.0, 18000.0);
  const double omega = rpm * (2.0 * kPi / 60.0);
  rotor_angle_ += std::min(12.0, omega * 0.02) * dt_s;

  // 8-pole NdFeB PMSM/BLDC motor: K_t = 0.62 Nm/A (with magnetic saturation above 180 A)
  const double sat = 1.0 / (1.0 + 0.0018 * std::max(0.0, I_rms - 120.0));
  const double torque_nm = 0.62 * I_rms * sat;
  const double p_mech_w = torque_nm * omega;

  // Copper I^2 R loss + Steinmetz lamination iron hysteresis & eddy-current loss
  const double r_phase = 0.048;
  const double p_cu = 3.0 * I_rms * I_rms * r_phase;
  const double f_elec = (rpm / 60.0) * 4.0;
  const double p_iron = 0.065 * f_elec + 0.00045 * f_elec * f_elec;
  const double eff = (p_mech_w / std::max(1.0, p_mech_w + p_cu + p_iron)) * 100.0;
  const double t_wind_c = clampVal(28.0 + (p_cu + 0.4 * p_iron) * 0.14, 28.0, 240.0);

  summary_.sim_time_s = time_s_;
  summary_.em_torque_nm = torque_nm;
  summary_.mech_power_kw = p_mech_w * 1.0e-3;
  summary_.efficiency_pct = eff;
  summary_.winding_temp_c = t_wind_c;
}

void CrtV2DevicesSolver::evaluateSuperconductor() {
  // YBCO (YBa2Cu3O7-x) high-Tc superconductor: T_c = 92.0 K, two-fluid superfluid fraction n_s = 1 - (T/Tc)^4
  constexpr double kTc = 92.0;
  const double T = clampVal(cfg_.cryo_temp_k, 4.0, 140.0);
  const double B = clampVal(cfg_.track_field_t, 0.05, 2.0);
  const bool sc = (T < kTc);
  const double ns = sc ? std::max(0.0, 1.0 - std::pow(T / kTc, 4.0)) : 0.0;
  // Meissner diamagnetic levitation equilibrium gap scales with B^2 * n_s
  const double gap_mm = sc ? clampVal(18.5 * ns * (B / 0.55) * (B / 0.55), 0.5, 42.0) : 0.0;

  summary_.sim_time_s = time_s_;
  summary_.superconducting_frac = ns;
  summary_.levitation_gap_mm = gap_mm;
  summary_.meissner_active = sc;
}

CrtV2DeviceSummary CrtV2DevicesSolver::step(double dt_s) {
  const double dt = clampVal(dt_s, 0.002, 0.05);
  time_s_ += dt;
  if (cfg_.mode == CrtV2DeviceMode::CrtTvFullRaster) {
    updateCrtRaster(dt);
  } else if (cfg_.mode == CrtV2DeviceMode::BldcMotorElectromag) {
    evaluateBldc(dt);
  } else {
    evaluateSuperconductor();
  }
  return summary_;
}

}  // namespace ms
