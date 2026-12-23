// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/electromagnetics_fdtd_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

namespace {

constexpr double kC0 = 299792458.0;
constexpr double kMu0 = 4.0 * std::numbers::pi * 1.0e-7;
constexpr double kEps0 = 1.0 / (kMu0 * kC0 * kC0);

double langevin(double x) noexcept {
  if (std::abs(x) < 1e-4) {
    return (x / 3.0) - (x * x * x / 45.0);
  }
  return (1.0 / std::tanh(x)) - (1.0 / x);
}

double langevinDeriv(double x) noexcept {
  if (std::abs(x) < 1e-4) {
    return (1.0 / 3.0) - (x * x / 15.0);
  }
  const double sh = std::sinh(std::clamp(x, -80.0, 80.0));
  return (1.0 / (x * x)) - (1.0 / (sh * sh));
}

}  // namespace

// ============================================================================
// 1. 2D TMz Maxwell FDTD Yee-Grid Solver
// ============================================================================

MaxwellFdtd2DSolver::MaxwellFdtd2DSolver(const MaxwellFdtd2DConfig& cfg) : cfg_(cfg) {
  cfg_.nx = std::clamp(cfg_.nx, 24, 160);
  cfg_.ny = std::clamp(cfg_.ny, 24, 160);
  cfg_.dx_m = std::max(1e-5, cfg_.dx_m);

  // 2D Courant-Friedrichs-Lewy stability condition: dt <= dx / (c0 * sqrt(2))
  dt_s_ = 0.95 * cfg_.dx_m / (kC0 * std::numbers::sqrt2);

  const std::size_t n = static_cast<std::size_t>(cfg_.nx * cfg_.ny);
  ez_.assign(n, 0.0);
  hx_.assign(n, 0.0);
  hy_.assign(n, 0.0);
  eps_r_.assign(n, 1.0);
  sigma_.assign(n, 0.0);
  joule_w_m3_.assign(n, 0.0);

  ez_left_prev_.assign(static_cast<std::size_t>(cfg_.ny), 0.0);
  ez_right_prev_.assign(static_cast<std::size_t>(cfg_.ny), 0.0);
  ez_bot_prev_.assign(static_cast<std::size_t>(cfg_.nx), 0.0);
  ez_top_prev_.assign(static_cast<std::size_t>(cfg_.nx), 0.0);
}

void MaxwellFdtd2DSolver::addMaterialSlab(
    int ix0, int ix1, int iy0, int iy1, double eps_r, double sigma_s_m) {
  const int x0 = std::clamp(ix0, 1, cfg_.nx - 2);
  const int x1 = std::clamp(ix1, x0, cfg_.nx - 1);
  const int y0 = std::clamp(iy0, 1, cfg_.ny - 2);
  const int y1 = std::clamp(iy1, y0, cfg_.ny - 1);
  for (int iy = y0; iy < y1; ++iy) {
    for (int ix = x0; ix < x1; ++ix) {
      const std::size_t id = static_cast<std::size_t>(iy * cfg_.nx + ix);
      eps_r_[id] = std::max(1.0, eps_r);
      sigma_[id] = std::max(0.0, sigma_s_m);
    }
  }
}

MaxwellFdtd2DSummary MaxwellFdtd2DSolver::runSteps(
    int num_steps,
    int probe_before_ix,
    int probe_behind_ix) {
  const int nx = cfg_.nx;
  const int ny = cfg_.ny;
  const double dx = cfg_.dx_m;
  const double ch = dt_s_ / (kMu0 * dx);
  const double mur_c = (kC0 * dt_s_ - dx) / (kC0 * dt_s_ + dx);
  const double cell_area = dx * dx;

  const int sx = std::clamp(cfg_.source_ix, 2, nx - 3);
  const int sy = std::clamp(cfg_.source_iy, 2, ny - 3);
  const int pb_x = std::clamp(probe_before_ix, 1, nx - 2);
  const int pa_x = std::clamp(probe_behind_ix, 1, nx - 2);

  double sum_sq_before = 0.0;
  double sum_sq_behind = 0.0;
  int probe_samples = 0;

  for (int s = 0; s < std::max(1, num_steps); ++s) {
    // 1. Update magnetic field H_x, H_y (Faraday's law curl(E) = -mu0 * dH/dt)
    for (int iy = 0; iy < ny - 1; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t id = static_cast<std::size_t>(iy * nx + ix);
        const std::size_t id_up = static_cast<std::size_t>((iy + 1) * nx + ix);
        hx_[id] -= ch * (ez_[id_up] - ez_[id]);
      }
    }
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx - 1; ++ix) {
        const std::size_t id = static_cast<std::size_t>(iy * nx + ix);
        const std::size_t id_rt = static_cast<std::size_t>(iy * nx + (ix + 1));
        hy_[id] += ch * (ez_[id_rt] - ez_[id]);
      }
    }

    // Save near-boundary E_z for 1st-order Mur ABC
    for (int iy = 0; iy < ny; ++iy) {
      ez_left_prev_[static_cast<std::size_t>(iy)] = ez_[static_cast<std::size_t>(iy * nx + 1)];
      ez_right_prev_[static_cast<std::size_t>(iy)] = ez_[static_cast<std::size_t>(iy * nx + (nx - 2))];
    }
    for (int ix = 0; ix < nx; ++ix) {
      ez_bot_prev_[static_cast<std::size_t>(ix)] = ez_[static_cast<std::size_t>(1 * nx + ix)];
      ez_top_prev_[static_cast<std::size_t>(ix)] = ez_[static_cast<std::size_t>((ny - 2) * nx + ix)];
    }

    // 2. Update electric field E_z (Ampere-Maxwell with semi-implicit eddy conductivity sigma*E_z)
    for (int iy = 1; iy < ny - 1; ++iy) {
      for (int ix = 1; ix < nx - 1; ++ix) {
        const std::size_t id = static_cast<std::size_t>(iy * nx + ix);
        const double eps = kEps0 * eps_r_[id];
        const double sig = sigma_[id];
        const double loss = (sig * dt_s_) / (2.0 * eps);
        const double ca = (1.0 - loss) / (1.0 + loss);
        const double cb = (dt_s_ / (eps * dx)) / (1.0 + loss);

        const double dhy_dx = hy_[id] - hy_[static_cast<std::size_t>(iy * nx + (ix - 1))];
        const double dhx_dy = hx_[id] - hx_[static_cast<std::size_t>((iy - 1) * nx + ix)];
        const double ez_new = ca * ez_[id] + cb * (dhy_dx - dhx_dy);
        ez_[id] = ez_new;
        const double p_j = sig * ez_new * ez_new;
        joule_w_m3_[id] = p_j;
        cumulative_joule_j_m_ += p_j * cell_area * dt_s_;
      }
    }

    // 3. Soft continuous-wave / ramped sinusoidal source
    const double t_now = static_cast<double>(step_count_) * dt_s_;
    const double ramp = std::min(1.0, static_cast<double>(step_count_) / 15.0);
    const double src = cfg_.source_amp_v_m * ramp * std::sin(2.0 * std::numbers::pi * cfg_.source_freq_hz * t_now);
    ez_[static_cast<std::size_t>(sy * nx + sx)] += src;

    // 4. First-order Mur Absorbing Boundary Conditions on all 4 outer faces
    for (int iy = 0; iy < ny; ++iy) {
      const std::size_t i_l0 = static_cast<std::size_t>(iy * nx + 0);
      const std::size_t i_l1 = static_cast<std::size_t>(iy * nx + 1);
      ez_[i_l0] = ez_left_prev_[static_cast<std::size_t>(iy)] + mur_c * (ez_[i_l1] - ez_[i_l0]);

      const std::size_t i_r0 = static_cast<std::size_t>(iy * nx + (nx - 1));
      const std::size_t i_r1 = static_cast<std::size_t>(iy * nx + (nx - 2));
      ez_[i_r0] = ez_right_prev_[static_cast<std::size_t>(iy)] + mur_c * (ez_[i_r1] - ez_[i_r0]);
    }
    for (int ix = 0; ix < nx; ++ix) {
      const std::size_t i_b0 = static_cast<std::size_t>(0 * nx + ix);
      const std::size_t i_b1 = static_cast<std::size_t>(1 * nx + ix);
      ez_[i_b0] = ez_bot_prev_[static_cast<std::size_t>(ix)] + mur_c * (ez_[i_b1] - ez_[i_b0]);

      const std::size_t i_t0 = static_cast<std::size_t>((ny - 1) * nx + ix);
      const std::size_t i_t1 = static_cast<std::size_t>((ny - 2) * nx + ix);
      ez_[i_t0] = ez_top_prev_[static_cast<std::size_t>(ix)] + mur_c * (ez_[i_t1] - ez_[i_t0]);
    }

    if (s >= num_steps / 3) {
      const double eb = ez_[static_cast<std::size_t>(sy * nx + pb_x)];
      const double ea = ez_[static_cast<std::size_t>(sy * nx + pa_x)];
      sum_sq_before += eb * eb;
      sum_sq_behind += ea * ea;
      ++probe_samples;
    }

    ++step_count_;
    time_s_ += dt_s_;
  }

  MaxwellFdtd2DSummary out{};
  out.time_ns = time_s_ * 1.0e9;
  out.steps_executed = step_count_;
  out.cumulative_joule_heat_j_m = cumulative_joule_j_m_;
  for (std::size_t i = 0; i < ez_.size(); ++i) {
    out.peak_ez_v_m = std::max(out.peak_ez_v_m, std::abs(ez_[i]));
    const double u_e = 0.5 * kEps0 * eps_r_[i] * ez_[i] * ez_[i];
    const double u_h = 0.5 * kMu0 * (hx_[i] * hx_[i] + hy_[i] * hy_[i]);
    out.total_em_energy_j_m += (u_e + u_h) * cell_area;
  }
  if (probe_samples > 0) {
    out.probe_before_rms_v_m = std::sqrt(sum_sq_before / static_cast<double>(probe_samples));
    out.probe_behind_rms_v_m = std::sqrt(sum_sq_behind / static_cast<double>(probe_samples));
    if (out.probe_before_rms_v_m > 1e-9) {
      out.shielding_db = 20.0 * std::log10(out.probe_before_rms_v_m / std::max(1e-9, out.probe_behind_rms_v_m));
    }
  }
  return out;
}

double computeSkinDepthM(
    double freq_hz,
    double conductivity_s_m,
    double rel_permeability) noexcept {
  const double omega = 2.0 * std::numbers::pi * std::max(1.0, freq_hz);
  const double mu = kMu0 * std::max(1.0, rel_permeability);
  const double sig = std::max(1e-6, conductivity_s_m);
  return std::sqrt(2.0 / (omega * mu * sig));
}

// ============================================================================
// 2. Jiles-Atherton Ferromagnetic Hysteresis Model
// ============================================================================

JilesAthertonResult evaluateJilesAthertonLoop(
    const JilesAthertonSpec& spec,
    double h_max_a_m,
    int steps_per_half_cycle) {
  JilesAthertonResult out{};
  const double h_peak = std::max(100.0, h_max_a_m);
  const int n_half = std::clamp(steps_per_half_cycle, 80, 2000);
  const double ms = std::max(1e3, spec.m_sat_a_m);
  const double a = std::max(10.0, spec.a_domain_a_m);
  const double alpha = std::clamp(spec.alpha, 0.0, 0.01);
  const double k_pin = std::max(5.0, spec.k_pinning_a_m);
  const double c_rev = std::clamp(spec.c_reversibility, 0.0, 0.95);

  double h = 0.0;
  double m = 0.0;

  auto advanceH = [&](double dh) {
    const double delta = (dh >= 0.0) ? 1.0 : -1.0;
    const double h_e = h + alpha * m;
    const double m_an = ms * langevin(h_e / a);
    const double dm_an_dhe = (ms / a) * langevinDeriv(h_e / a);
    const double diff = m_an - m;

    double dm_irr_dhe = 0.0;
    if (delta * diff > 0.0) {
      const double denom_mag = std::max(0.25 * k_pin, k_pin - delta * alpha * diff);
      dm_irr_dhe = (delta * diff) / denom_mag;
    }
    const double num = c_rev * dm_an_dhe + (1.0 - c_rev) * dm_irr_dhe;
    const double den = std::max(0.15, 1.0 - alpha * c_rev * dm_an_dhe);
    const double dm_dh = num / den;

    h += dh;
    m = std::clamp(m + dm_dh * dh, -ms, ms);
  };

  // 1. Initial virgin magnetization curve: 0 -> +H_max
  const double dh_init = h_peak / static_cast<double>(n_half / 2);
  for (int i = 0; i < n_half / 2; ++i) advanceH(dh_init);
  out.b_sat_tesla = kMu0 * (h + m);

  // 2. Descending major branch (+H_max -> -H_max) & ascending major branch (-H_max -> +H_max)
  const double dh_desc = (-2.0 * h_peak) / static_cast<double>(n_half);
  const double dh_asc = (2.0 * h_peak) / static_cast<double>(n_half);
  const int sample_stride = std::max(1, n_half / 60);

  double area_hd_b = 0.0;
  double prev_b = kMu0 * (h + m);
  double prev_h = h;
  bool found_br = false;
  bool found_hc = false;

  auto recordBranch = [&](double dh, bool descending) {
    for (int i = 0; i < n_half; ++i) {
      advanceH(dh);
      const double cur_b = kMu0 * (h + m);
      area_hd_b += 0.5 * (prev_h + h) * (cur_b - prev_b);

      if (descending && !found_br && prev_h >= 0.0 && h <= 0.0) {
        const double frac = prev_h / std::max(1e-9, prev_h - h);
        out.remanence_br_tesla = prev_b + frac * (cur_b - prev_b);
        found_br = true;
      }
      if (descending && !found_hc && prev_b >= 0.0 && cur_b <= 0.0) {
        const double frac = prev_b / std::max(1e-9, prev_b - cur_b);
        out.coercivity_hc_a_m = std::abs(prev_h + frac * (h - prev_h));
        found_hc = true;
      }
      if (i % sample_stride == 0) {
        out.loop.push_back(BhLoopPoint{h, cur_b});
      }
      prev_b = cur_b;
      prev_h = h;
    }
  };

  out.loop.reserve(130);
  out.loop.push_back(BhLoopPoint{h, prev_b});
  recordBranch(dh_desc, true);
  recordBranch(dh_asc, false);

  out.hysteresis_loss_j_m3 = std::abs(area_hd_b);
  return out;
}

}  // namespace ms
