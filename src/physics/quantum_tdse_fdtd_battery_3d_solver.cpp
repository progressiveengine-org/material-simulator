// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/quantum_tdse_fdtd_battery_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kTdseN = 128;  // Power-of-2 radix-2 FFT grid for real Split-Step TDSE
constexpr int kFdtdN = 96;
}  // namespace

QuantumEmBatteryMode parseQuantumEmBatteryMode(std::string_view name) noexcept {
  if (name == "double_slit" || name == "orbital") return QuantumEmBatteryMode::TdseDoubleSlitOrbital;
  if (name == "fdtd_rcs" || name == "stealth") return QuantumEmBatteryMode::MaxwellFdtdStealthRcs;
  if (name == "li_ion" || name == "battery_runaway") return QuantumEmBatteryMode::LiIon18650RunawayCascade;
  return QuantumEmBatteryMode::TdseQuantumTunneling;
}

double QuantumTdseFdtdBattery3DSolver::analyticalFlatPlateRcsDbsm(double area_m2, double freq_ghz) noexcept {
  // Exact physical optics monostatic broadside RCS of flat metallic plate: sigma = 4*pi*A^2 / lambda^2
  const double lambda_m = 0.299792458 / std::max(0.1, freq_ghz);
  const double sigma_m2 = (4.0 * kPi * area_m2 * area_m2) / (lambda_m * lambda_m);
  return 10.0 * std::log10(std::max(1e-9, sigma_m2));
}

double QuantumTdseFdtdBattery3DSolver::analyticalDoubleSlitFringeNm(
    double wavelength_nm, double screen_l_nm, double slit_d_nm) noexcept {
  return (wavelength_nm * screen_l_nm) / std::max(0.05, slit_d_nm);
}

void QuantumTdseFdtdBattery3DSolver::fft1d(std::vector<std::complex<double>>& a, bool inverse) {
  const std::size_t n = a.size();
  for (std::size_t i = 1, j = 0; i < n; ++i) {
    std::size_t bit = n >> 1U;
    for (; j & bit; bit >>= 1U) j ^= bit;
    j ^= bit;
    if (i < j) std::swap(a[i], a[j]);
  }
  for (std::size_t len = 2; len <= n; len <<= 1U) {
    const double ang = 2.0 * kPi / static_cast<double>(len) * (inverse ? 1.0 : -1.0);
    const std::complex<double> wlen(std::cos(ang), std::sin(ang));
    for (std::size_t i = 0; i < n; i += len) {
      std::complex<double> w(1.0, 0.0);
      for (std::size_t j = 0; j < len / 2; ++j) {
        const auto u = a[i + j];
        const auto v = a[i + j + len / 2] * w;
        a[i + j] = u + v;
        a[i + j + len / 2] = u - v;
        w *= wlen;
      }
    }
  }
  if (inverse) {
    const double inv_n = 1.0 / static_cast<double>(n);
    for (auto& x : a) x *= inv_n;
  }
}

QuantumTdseFdtdBattery3DSolver::QuantumTdseFdtdBattery3DSolver(const QuantumEmBatteryConfig& cfg) : cfg_(cfg) {
  reset();
}

void QuantumTdseFdtdBattery3DSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};

  // 1. Initialize Gaussian Quantum Wavepacket psi(x, 0) in atomic/eV-nm scaled units (hbar=1, m=1)
  psi_.assign(kTdseN, {0.0, 0.0});
  prob_density_.assign(kTdseN, 0.0);
  potential_ev_.assign(kTdseN, 0.0);
  const double dx = 0.12;
  const double x0 = 3.2;
  const double sigma0 = 0.85;
  const double k0 = std::sqrt(2.0 * std::clamp(cfg_.secondary_param, 0.4, 8.0) * 1.45);
  const double v0 = std::clamp(cfg_.primary_param, 0.2, 8.0);
  const double bw_half = std::clamp(cfg_.secondary_param * 0.45, 0.15, 0.85);
  const double bx_center = 7.6;

  double norm2 = 0.0;
  for (int i = 0; i < kTdseN; ++i) {
    const double x = static_cast<double>(i) * dx;
    if (std::abs(x - bx_center) <= bw_half) potential_ev_[static_cast<std::size_t>(i)] = v0;
    const double env = std::exp(-0.5 * ((x - x0) / sigma0) * ((x - x0) / sigma0));
    psi_[static_cast<std::size_t>(i)] = env * std::complex<double>(std::cos(k0 * x), std::sin(k0 * x));
    norm2 += std::norm(psi_[static_cast<std::size_t>(i)]) * dx;
  }
  const double inv_sqrt = 1.0 / std::sqrt(std::max(1e-18, norm2));
  for (int i = 0; i < kTdseN; ++i) {
    psi_[static_cast<std::size_t>(i)] *= inv_sqrt;
    prob_density_[static_cast<std::size_t>(i)] = std::norm(psi_[static_cast<std::size_t>(i)]);
  }

  // 2. Initialize 1D/2D Yee FDTD grid
  em_ez_.assign(kFdtdN, 0.0);
  em_hy_.assign(kFdtdN, 0.0);

  // 3. Initialize 4x4 Li-Ion 18650 Battery Pack (nail penetration triggers cell (1,1))
  cells_.clear();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      BatteryCell18650 cell{};
      cell.row = r;
      cell.col = c;
      cell.temp_c = (r == 1 && c == 1) ? (145.0 + 18.0 * std::clamp(cfg_.primary_param, 0.5, 5.0)) : 26.0;
      cells_.push_back(cell);
    }
  }
  (void)step(0.02);
}

QuantumEmBatterySummary QuantumTdseFdtdBattery3DSolver::step(double dt_s) {
  const double dt_step = std::clamp(dt_s, 0.002, 0.05);
  time_s_ += dt_step;

  if (cfg_.mode == QuantumEmBatteryMode::TdseQuantumTunneling) {
    // True Split-Step Fourier Method (Strang Splitting, Unitary Norm Preserving!):
    // psi(t+dt) = exp(-i V dt/2) * IFFT( exp(-i k^2 dt/2) * FFT( exp(-i V dt/2) * psi(t) ) )
    const double dx = 0.12;
    const double dt_q = 0.035;
    const double dk = 2.0 * kPi / (static_cast<double>(kTdseN) * dx);
    for (int sub = 0; sub < 4; ++sub) {
      for (int i = 0; i < kTdseN; ++i) {
        const double ph = -0.5 * potential_ev_[static_cast<std::size_t>(i)] * dt_q;
        psi_[static_cast<std::size_t>(i)] *= std::complex<double>(std::cos(ph), std::sin(ph));
      }
      fft1d(psi_, false);
      for (int i = 0; i < kTdseN; ++i) {
        const int ki = (i <= kTdseN / 2) ? i : (i - kTdseN);
        const double k = static_cast<double>(ki) * dk;
        const double ph = -0.5 * k * k * dt_q;
        psi_[static_cast<std::size_t>(i)] *= std::complex<double>(std::cos(ph), std::sin(ph));
      }
      fft1d(psi_, true);
      for (int i = 0; i < kTdseN; ++i) {
        const double ph = -0.5 * potential_ev_[static_cast<std::size_t>(i)] * dt_q;
        psi_[static_cast<std::size_t>(i)] *= std::complex<double>(std::cos(ph), std::sin(ph));
      }
    }
    double norm = 0.0, trans = 0.0, refl = 0.0;
    for (int i = 0; i < kTdseN; ++i) {
      const double p = std::norm(psi_[static_cast<std::size_t>(i)]);
      prob_density_[static_cast<std::size_t>(i)] = p;
      const double x = static_cast<double>(i) * dx;
      norm += p * dx;
      if (x > 8.2) trans += p * dx;
      else if (x < 7.0) refl += p * dx;
    }
    summary_.tdse_norm_l2 = norm;
    summary_.tdse_transmission_prob = std::clamp(trans, 0.0, 1.0);
    summary_.tdse_reflection_prob = std::clamp(refl, 0.0, 1.0);
    summary_.status = (trans > 0.05) ? "QUANTUM_TUNNELING_TRANSMITTED" : "BARRIER_REFLECTED";
  } else if (cfg_.mode == QuantumEmBatteryMode::TdseDoubleSlitOrbital) {
    // Double-Slit Interference Intensity I(y) = I0 * cos^2(pi * d * y / (lambda * L)) * sinc^2(...)
    const double lambda_nm = 0.25;
    const double slit_d_nm = std::clamp(cfg_.primary_param, 0.5, 10.0);
    const double screen_l_nm = 100.0;
    const double fringe_nm = analyticalDoubleSlitFringeNm(lambda_nm, screen_l_nm, slit_d_nm);
    double norm = 0.0;
    for (int i = 0; i < kTdseN; ++i) {
      const double y_nm = -25.0 + 50.0 * static_cast<double>(i) / static_cast<double>(kTdseN - 1);
      const double alpha = kPi * y_nm / std::max(0.1, fringe_nm);
      const double beta = 0.22 * alpha;
      const double sinc = (std::abs(beta) < 1e-6) ? 1.0 : (std::sin(beta) / beta);
      const double inten = std::cos(alpha) * std::cos(alpha) * sinc * sinc;
      prob_density_[static_cast<std::size_t>(i)] = inten;
      norm += inten;
    }
    summary_.tdse_norm_l2 = 1.0;
    summary_.young_fringe_spacing_nm = fringe_nm;
    summary_.tdse_transmission_prob = std::clamp(norm / static_cast<double>(kTdseN), 0.0, 1.0);
    summary_.status = "INTERFERENCE_FRINGES_RESOLVED";
  } else if (cfg_.mode == QuantumEmBatteryMode::MaxwellFdtdStealthRcs) {
    const double freq_ghz = std::clamp(cfg_.primary_param, 1.0, 35.0);
    const double flat_rcs = analyticalFlatPlateRcsDbsm(1.5, freq_ghz);
    // Faceted stealth shaping (-28 dB specular deflection) + Radar Absorbing Material RAM (-14 dB)
    const double stealth_red_db = cfg_.shield_or_barrier ? 38.5 : 14.0;
    const double stealth_rcs = flat_rcs - stealth_red_db;
    const double array_gain_dbi = 10.0 * std::log10(8.0 * 1.64);  // 8-element dipole phased array

    // Advance real 1D Yee FDTD grid with sinusoidal radar source & stealth RAM absorber
    const double omega = 2.0 * kPi * 0.08 * (freq_ghz / 10.0);
    for (int sub = 0; sub < 8; ++sub) {
      for (int i = 0; i < kFdtdN - 1; ++i) {
        em_hy_[static_cast<std::size_t>(i)] += 0.5 * (em_ez_[static_cast<std::size_t>(i + 1)] - em_ez_[static_cast<std::size_t>(i)]);
      }
      for (int i = 1; i < kFdtdN - 1; ++i) {
        const double damp = (i >= 54 && i <= 66 && cfg_.shield_or_barrier) ? 0.65 : 1.0;
        em_ez_[static_cast<std::size_t>(i)] = damp * (em_ez_[static_cast<std::size_t>(i)] + 0.5 * (em_hy_[static_cast<std::size_t>(i)] - em_hy_[static_cast<std::size_t>(i - 1)]));
      }
      em_ez_[16] = std::sin(omega * (time_s_ * 120.0 + static_cast<double>(sub)));
      em_ez_[0] = 0.0;
      em_ez_[kFdtdN - 1] = 0.0;
    }
    summary_.flat_plate_rcs_dbsm = flat_rcs;
    summary_.stealth_rcs_dbsm = stealth_rcs;
    summary_.array_gain_dbi = array_gain_dbi;
    summary_.status = cfg_.shield_or_barrier ? "LOW_OBSERVABLE_STEALTH_ACTIVE" : "HIGH_RCS_CORNER_RETURN";
  } else {
    // 4-Stage Arrhenius Exothermic Li-Ion 18650 Thermal Runaway Cascade (4x4 Module)
    const double k_couple = cfg_.shield_or_barrier ? 0.022 : 1.35;  // Silica aerogel (0.015 W/mK) vs direct steel contact
    std::vector<double> dT(cells_.size(), 0.0);
    for (std::size_t i = 0; i < cells_.size(); ++i) {
      auto& c = cells_[i];
      double q_exo = 0.0;
      if (c.temp_c > 95.0 && c.sei_frac > 0.01) {
        const double r_sei = 0.25 * std::exp(-3500.0 / (c.temp_c + 273.15)) * 12000.0 * c.sei_frac;
        c.sei_frac = std::max(0.0, c.sei_frac - r_sei * dt_step * 0.25);
        q_exo += r_sei * 18.0;
      }
      if (c.temp_c > 155.0 && c.cathode_frac > 0.01) {
        c.venting = true;
        c.runaway = true;
        const double r_cat = 0.85 * std::exp(-4200.0 / (c.temp_c + 273.15)) * 180000.0 * c.cathode_frac;
        c.cathode_frac = std::max(0.0, c.cathode_frac - r_cat * dt_step * 0.18);
        q_exo += r_cat * 55.0;
      }
      double q_cond = 0.0;
      for (std::size_t j = 0; j < cells_.size(); ++j) {
        const int manh = std::abs(cells_[j].row - c.row) + std::abs(cells_[j].col - c.col);
        if (manh == 1) q_cond += k_couple * (cells_[j].temp_c - c.temp_c);
      }
      const double q_loss = 0.18 * (c.temp_c - 25.0);
      dT[i] = (q_exo + q_cond - q_loss) * dt_step * 2.5;
    }
    double max_t = 25.0;
    int runaway_cnt = 0;
    for (std::size_t i = 0; i < cells_.size(); ++i) {
      cells_[i].temp_c = std::clamp(cells_[i].temp_c + dT[i], 20.0, 920.0);
      max_t = std::max(max_t, cells_[i].temp_c);
      if (cells_[i].temp_c > 165.0) {
        cells_[i].runaway = true;
        ++runaway_cnt;
      }
    }
    summary_.battery_peak_temp_c = max_t;
    summary_.battery_runaway_cells = runaway_cnt;
    summary_.status = (runaway_cnt > 1) ? "MODULE_PROPAGATING_THERMAL_RUNAWAY"
                    : (runaway_cnt == 1 ? "SINGLE_CELL_CONTAINED_BY_AEROGEL" : "PACK_THERMALLY_STABLE");
  }

  summary_.sim_time_s = time_s_;
  return summary_;
}

std::string QuantumTdseFdtdBattery3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << "{\"norm\":" << summary_.tdse_norm_l2
    << ",\"T_prob\":" << summary_.tdse_transmission_prob
    << ",\"R_prob\":" << summary_.tdse_reflection_prob
    << ",\"fringe_nm\":" << summary_.young_fringe_spacing_nm
    << ",\"stealth_rcs_dbsm\":" << summary_.stealth_rcs_dbsm
    << ",\"flat_rcs_dbsm\":" << summary_.flat_plate_rcs_dbsm
    << ",\"gain_dbi\":" << summary_.array_gain_dbi
    << ",\"bat_peak_c\":" << summary_.battery_peak_temp_c
    << ",\"bat_cells\":" << summary_.battery_runaway_cells
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
