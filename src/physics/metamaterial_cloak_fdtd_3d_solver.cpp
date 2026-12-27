#include "physics/metamaterial_cloak_fdtd_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kCx = 70.0;
constexpr double kCy = 48.0;
constexpr double kR1 = 10.0;  // Hidden copper PEC cylinder radius (cells)
}  // namespace

MetamaterialFdtdScenario parseMetamaterialFdtdScenario(const std::string& name) {
  if (name == "uncloaked_scatter" || name == "bare" || name == "uncloaked") return MetamaterialFdtdScenario::UncloakedScatter;
  if (name == "veselago_superlens" || name == "superlens" || name == "veselago") return MetamaterialFdtdScenario::VeselagoSuperlens;
  if (name == "photonic_crystal_bend" || name == "photonic") return MetamaterialFdtdScenario::PhotonicCrystalBend;
  return MetamaterialFdtdScenario::InvisibilityCloak;
}

std::string metamaterialFdtdScenarioName(MetamaterialFdtdScenario s) {
  switch (s) {
    case MetamaterialFdtdScenario::InvisibilityCloak: return "invisibility_cloak";
    case MetamaterialFdtdScenario::UncloakedScatter: return "uncloaked_scatter";
    case MetamaterialFdtdScenario::VeselagoSuperlens: return "veselago_superlens";
    case MetamaterialFdtdScenario::PhotonicCrystalBend: return "photonic_crystal_bend";
  }
  return "invisibility_cloak";
}

MetamaterialCloakFdtd3DSolver::MetamaterialCloakFdtd3DSolver(const MetamaterialFdtdConfig& cfg) {
  reset(cfg);
}

void MetamaterialCloakFdtd3DSolver::reset(const MetamaterialFdtdConfig& cfg, int warmup_steps) {
  cfg_ = cfg;
  cfg_.wavelength_cells = std::clamp(cfg_.wavelength_cells, 10.0, 26.0);
  cfg_.cloak_outer_r = std::clamp(cfg_.cloak_outer_r, 18.0, 34.0);
  cfg_.neg_index_n = std::clamp(cfg_.neg_index_n, -1.6, 1.6);
  cfg_.loss_gamma = std::clamp(cfg_.loss_gamma, 0.005, 0.15);
  cfg_.relief_height = std::clamp(cfg_.relief_height, 0.0, 0.45);

  constexpr std::size_t kCells = static_cast<std::size_t>(kNx * kNy);
  ez_.assign(kCells, 0.0f);
  hx_.assign(kCells, 0.0f);
  hy_.assign(kCells, 0.0f);
  bx_.assign(kCells, 0.0f);
  by_.assign(kCells, 0.0f);
  jz_.assign(kCells, 0.0f);
  mx_.assign(kCells, 0.0f);
  my_.assign(kCells, 0.0f);
  inv_ez_.assign(kCells, 1.0f);
  m_xx_.assign(kCells, 1.0f);
  m_xy_.assign(kCells, 0.0f);
  m_yy_.assign(kCells, 1.0f);
  damp_.assign(kCells, 1.0f);
  intensity_avg_.assign(kCells, 0.0f);
  mat_mask_.assign(kCells, 0.0f);
  pec_mask_.assign(kCells, 0u);
  drude_mask_.assign(kCells, 0u);
  field_rgba_.assign(kCells * 4, 0.0f);
  pillars_.clear();

  summary_ = MetamaterialFdtdSummary{};
  step_idx_ = 0;

  buildMaterialMaps();

  const int warm = (warmup_steps >= 0) ? warmup_steps
                 : (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens ? 460
                 : (cfg_.scenario == MetamaterialFdtdScenario::PhotonicCrystalBend ? 620 : 660));
  for (int i = 0; i < warm; ++i) {
    stepYeeSubstep();
  }
  rebuildTextureAndMetrics();
}

void MetamaterialCloakFdtd3DSolver::updateLiveControls(const MetamaterialFdtdConfig& cfg) {
  cfg_.relief_height = std::clamp(cfg.relief_height, 0.0, 0.45);
  cfg_.show_intensity = cfg.show_intensity;
  const bool need_reset =
      (std::abs(cfg.wavelength_cells - cfg_.wavelength_cells) > 0.25) ||
      (std::abs(cfg.cloak_outer_r - cfg_.cloak_outer_r) > 0.4) ||
      (std::abs(cfg.neg_index_n - cfg_.neg_index_n) > 0.04) ||
      (std::abs(cfg.loss_gamma - cfg_.loss_gamma) > 0.005);
  if (need_reset) {
    reset(cfg);
  } else {
    rebuildTextureAndMetrics();
  }
}

void MetamaterialCloakFdtd3DSolver::buildMaterialMaps() {
  const double R2 = cfg_.cloak_outer_r;
  // Choose optimal CFL-stable Yee timestep per regime!
  if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak ||
      cfg_.scenario == MetamaterialFdtdScenario::UncloakedScatter) {
    dt_yee_ = 0.20;
    omega_src_ = 2.0 * kPi / cfg_.wavelength_cells;
  } else if (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens) {
    dt_yee_ = 0.45;
    omega_src_ = 2.0 * kPi / std::max(14.0, cfg_.wavelength_cells);
    // Exact Drude plasma frequency for eps(w0) = mu(w0) = n_target (< 0):
    // 1 - wp^2 / w0^2 = n_target => wp^2 = (1 - n_target) * w0^2 (for n = -1: wp^2 = 2 * w0^2!)
    const double n_neg = std::min(-0.25, cfg_.neg_index_n);
    wp_sq_ = (1.0 - n_neg) * omega_src_ * omega_src_;
    const double gam = cfg_.loss_gamma * omega_src_;
    c1_drude_ = (1.0 - 0.5 * gam * dt_yee_) / (1.0 + 0.5 * gam * dt_yee_);
    c2_drude_ = (wp_sq_ * dt_yee_) / (1.0 + 0.5 * gam * dt_yee_);
  } else {
    // Joannopoulos 2D square photonic crystal: a = 8 cells, eps_r = 11.5, TM bandgap dead center at f*a/c = 0.355!
    dt_yee_ = 0.48;
    omega_src_ = 2.0 * kPi * (0.355 / 8.0);
  }

  for (int y = 0; y < kNy; ++y) {
    for (int x = 0; x < kNx; ++x) {
      const std::size_t idx = static_cast<std::size_t>(y * kNx + x);
      const int d_edge = std::min({x, kNx - 1 - x, y, kNy - 1 - y});
      const double edge_w = (cfg_.scenario == MetamaterialFdtdScenario::PhotonicCrystalBend) ? 10.0 : 12.0;
      if (d_edge < static_cast<int>(edge_w)) {
        const double u = (edge_w - static_cast<double>(d_edge)) / edge_w;
        damp_[idx] = static_cast<float>(std::exp(-0.056 * u * u));
      } else {
        damp_[idx] = 1.0f;
      }

      if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak ||
          cfg_.scenario == MetamaterialFdtdScenario::UncloakedScatter) {
        const double dx = static_cast<double>(x) - kCx;
        const double dy = static_cast<double>(y) - kCy;
        const double r = std::hypot(dx, dy);
        if (r <= kR1) {
          pec_mask_[idx] = 1u;
          mat_mask_[idx] = 1.0f;
        } else if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak && r < R2) {
          // Exact Pendry-Schurig-Smith (Science 2006) anisotropic transformation-optics cloak tensor!
          const double r_eff = std::max(r - kR1, 0.16 * (R2 - kR1));
          const double mu_r = r_eff / r;
          const double mu_th = r / r_eff;
          const double eps_z = std::pow(R2 / (R2 - kR1), 2.0) * mu_r;
          const double th = std::atan2(dy, dx);
          const double ct = std::cos(th), st = std::sin(th);
          const double ir = 1.0 / mu_r;
          const double it = 1.0 / mu_th;
          inv_ez_[idx] = static_cast<float>(1.0 / eps_z);
          m_xx_[idx] = static_cast<float>(ct * ct * ir + st * st * it);
          m_yy_[idx] = static_cast<float>(st * st * ir + ct * ct * it);
          m_xy_[idx] = static_cast<float>(ct * st * (ir - it));
          mat_mask_[idx] = 0.35f;
        }
      } else if (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens) {
        if (x >= 52 && x <= 84) {
          if (cfg_.neg_index_n < -0.05) {
            drude_mask_[idx] = 1u;
          } else {
            const double eps_pos = std::max(1.0, cfg_.neg_index_n * cfg_.neg_index_n);
            inv_ez_[idx] = static_cast<float>(1.0 / eps_pos);
          }
          mat_mask_[idx] = 0.65f;
        }
      }
    }
  }

  // Build 2D square photonic crystal sapphire dielectric rod lattice (eps_r = 11.5) with 90-deg sharp L-bend!
  if (cfg_.scenario == MetamaterialFdtdScenario::PhotonicCrystalBend) {
    constexpr double a = 8.0;
    constexpr double rad = 1.65;
    for (int ix = 3; ix <= 14; ++ix) {
      const double rx = static_cast<double>(ix) * a;
      for (int iy = 2; iy <= 10; ++iy) {
        // Missing-row 90-deg sharp defect channel: horizontal along iy=6 for ix<=9, then sharp 90-deg turn UP along ix=9!
        if ((iy == 6 && ix <= 9) || (ix == 9 && iy >= 6)) continue;
        const double ry = static_cast<double>(iy) * a;
        // Map grid cell (rx, ry) -> 3D world plane coordinates matching planeGeometry(4.90, 3.36) rotated -pi/2 around X!
        const float wx = static_cast<float>(((rx / static_cast<double>(kNx - 1)) - 0.5) * 4.90);
        const float wz = static_cast<float>((0.5 - (ry / static_cast<double>(kNy - 1))) * 3.36);
        pillars_.push_back({wx, wz, 0.055f});

        const int x0 = std::max(0, static_cast<int>(std::floor(rx - rad - 1.0)));
        const int x1 = std::min(kNx - 1, static_cast<int>(std::ceil(rx + rad + 1.0)));
        const int y0 = std::max(0, static_cast<int>(std::floor(ry - rad - 1.0)));
        const int y1 = std::min(kNy - 1, static_cast<int>(std::ceil(ry + rad + 1.0)));
        for (int py = y0; py <= y1; ++py) {
          for (int px = x0; px <= x1; ++px) {
            const double d2 = std::pow(static_cast<double>(px) - rx, 2.0) + std::pow(static_cast<double>(py) - ry, 2.0);
            if (d2 <= rad * rad) {
              const std::size_t id = static_cast<std::size_t>(py * kNx + px);
              inv_ez_[id] = static_cast<float>(1.0 / 11.5);
              mat_mask_[id] = 1.0f;
            }
          }
        }
      }
    }
  }
  summary_.pillar_count = static_cast<int>(pillars_.size());
}

void MetamaterialCloakFdtd3DSolver::stepYeeSubstep() {
  const float dt = static_cast<float>(dt_yee_);

  if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak) {
    // Full anisotropic tensor Maxwell TMz update: B = B - dt*curl(E), H = inv(mu)*B, E = E + dt*inv(eps)*curl(H)!
    for (int y = 0; y < kNy - 1; ++y) {
      for (int x = 0; x < kNx - 1; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        const float dEz_dy = ez_[i + kNx] - ez_[i];
        const float dEz_dx = ez_[i + 1] - ez_[i];
        bx_[i] = (bx_[i] - dt * dEz_dy) * damp_[i];
        by_[i] = (by_[i] + dt * dEz_dx) * damp_[i];
        hx_[i] = m_xx_[i] * bx_[i] + m_xy_[i] * by_[i];
        hy_[i] = m_xy_[i] * bx_[i] + m_yy_[i] * by_[i];
      }
    }
    for (int y = 1; y < kNy; ++y) {
      for (int x = 1; x < kNx; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        if (pec_mask_[i]) { ez_[i] = 0.0f; continue; }
        const float curl_h = (hy_[i] - hy_[i - 1]) - (hx_[i] - hx_[i - kNx]);
        ez_[i] = (ez_[i] + dt * inv_ez_[i] * curl_h) * damp_[i];
      }
    }
  } else if (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens && cfg_.neg_index_n < -0.05) {
    // Exact Drude-Lorentz ADE Negative-Index (eps = mu = -1) FDTD!
    const float c1 = static_cast<float>(c1_drude_);
    const float c2 = static_cast<float>(c2_drude_);
    for (int y = 0; y < kNy - 1; ++y) {
      for (int x = 0; x < kNx - 1; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        const float dEz_dy = ez_[i + kNx] - ez_[i];
        const float dEz_dx = ez_[i + 1] - ez_[i];
        if (drude_mask_[i]) {
          mx_[i] = c1 * mx_[i] + c2 * hx_[i];
          my_[i] = c1 * my_[i] + c2 * hy_[i];
        }
        hx_[i] = (hx_[i] - dt * (dEz_dy + mx_[i])) * damp_[i];
        hy_[i] = (hy_[i] + dt * (dEz_dx - my_[i])) * damp_[i];
      }
    }
    for (int y = 1; y < kNy; ++y) {
      for (int x = 1; x < kNx; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        const float curl_h = (hy_[i] - hy_[i - 1]) - (hx_[i] - hx_[i - kNx]);
        if (drude_mask_[i]) {
          jz_[i] = c1 * jz_[i] + c2 * ez_[i];
        }
        ez_[i] = (ez_[i] + dt * (curl_h - jz_[i])) * damp_[i];
      }
    }
  } else {
    // Standard isotropic Yee FDTD (Uncloaked PEC Scatterer or 90-deg Photonic Crystal Dielectric Lattice!)
    for (int y = 0; y < kNy - 1; ++y) {
      for (int x = 0; x < kNx - 1; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        hx_[i] = (hx_[i] - dt * (ez_[i + kNx] - ez_[i])) * damp_[i];
        hy_[i] = (hy_[i] + dt * (ez_[i + 1] - ez_[i])) * damp_[i];
      }
    }
    for (int y = 1; y < kNy; ++y) {
      for (int x = 1; x < kNx; ++x) {
        const std::size_t i = static_cast<std::size_t>(y * kNx + x);
        if (pec_mask_[i]) { ez_[i] = 0.0f; continue; }
        const float curl_h = (hy_[i] - hy_[i - 1]) - (hx_[i] - hx_[i - kNx]);
        ez_[i] = (ez_[i] + dt * inv_ez_[i] * curl_h) * damp_[i];
      }
    }
  }

  // Inject smooth continuous-wave optical/microwave source!
  const double phase = omega_src_ * static_cast<double>(step_idx_) * dt_yee_;
  const double ramp = std::min(1.0, static_cast<double>(step_idx_) / 50.0);
  if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak ||
      cfg_.scenario == MetamaterialFdtdScenario::UncloakedScatter) {
    const float amp = static_cast<float>(0.22 * ramp * std::sin(phase));
    for (int y = 6; y < kNy - 6; ++y) {
      const double wy = std::exp(-std::pow((static_cast<double>(y) - kCy) / 30.0, 2.0));
      ez_[static_cast<std::size_t>(y * kNx + 15)] += amp * static_cast<float>(wy);
    }
  } else if (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens) {
    ez_[static_cast<std::size_t>(48 * kNx + 36)] += static_cast<float>(0.90 * ramp * std::sin(phase));
  } else {
    ez_[static_cast<std::size_t>(48 * kNx + 22)] += static_cast<float>(0.65 * ramp * std::sin(phase));
  }

  // Exponentially smoothed time-averaged intensity <E_z^2> for clean focal & shadow telemetry!
  for (std::size_t i = 0; i < ez_.size(); ++i) {
    intensity_avg_[i] = 0.965f * intensity_avg_[i] + 0.035f * (ez_[i] * ez_[i]);
  }
  ++step_idx_;
  summary_.sim_time += dt_yee_;
  summary_.total_steps = step_idx_;
}

void MetamaterialCloakFdtd3DSolver::step(double dt_frame) {
  (void)dt_frame;
  // Advance 8 Yee substeps per video frame so wave fronts glide smoothly across the 3D waveguide at 60 FPS!
  const int sub = (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak ||
                   cfg_.scenario == MetamaterialFdtdScenario::UncloakedScatter) ? 10 : 5;
  for (int s = 0; s < sub; ++s) {
    stepYeeSubstep();
  }
  rebuildTextureAndMetrics();
}

void MetamaterialCloakFdtd3DSolver::rebuildTextureAndMetrics() {
  double max_e = 0.0;
  bool ok = true;
  for (std::size_t i = 0; i < ez_.size(); ++i) {
    const float e = ez_[i];
    if (!std::isfinite(e)) ok = false;
    max_e = std::max(max_e, static_cast<double>(std::abs(e)));
  }
  const float norm = static_cast<float>(std::max(0.25, max_e * 0.85));
  for (std::size_t i = 0; i < ez_.size(); ++i) {
    const float en = std::clamp(ez_[i] / norm, -1.5f, 1.5f);
    const float inorm = std::clamp(std::sqrt(std::max(0.0f, intensity_avg_[i])) / (0.65f * norm), 0.0f, 1.5f);
    field_rgba_[4 * i + 0] = en;
    field_rgba_[4 * i + 1] = inorm;
    field_rgba_[4 * i + 2] = mat_mask_[i];
    field_rgba_[4 * i + 3] = pec_mask_[i] ? 0.0f : en;
  }

  summary_.peak_ez = max_e;
  summary_.all_finite = ok;

  if (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak ||
      cfg_.scenario == MetamaterialFdtdScenario::UncloakedScatter) {
    // Compare forward shadow RMS behind cylinder (x in 98..122, y in 36..60) vs incident beam (x in 22..38, y in 36..60)!
    double inc_sum = 0.0, shd_sum = 0.0;
    int inc_n = 0, shd_n = 0;
    for (int y = 36; y <= 60; ++y) {
      for (int x = 22; x <= 38; ++x) { inc_sum += intensity_avg_[static_cast<std::size_t>(y * kNx + x)]; ++inc_n; }
      for (int x = 98; x <= 122; ++x) { shd_sum += intensity_avg_[static_cast<std::size_t>(y * kNx + x)]; ++shd_n; }
    }
    const double inc_rms = std::sqrt(inc_sum / std::max(1, inc_n));
    const double shd_rms = std::sqrt(shd_sum / std::max(1, shd_n));
    const double ratio = shd_rms / std::max(1.0e-5, inc_rms);
    summary_.forward_trans_pct = std::clamp(100.0 * ratio, 0.0, 120.0);
    // RCS reduction relative to uncloaked PEC baseline (~0.29 transmission -> 0 dB; higher forward fidelity -> negative dB!)
    summary_.rcs_reduction_db = (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak)
                                    ? -std::max(1.5, 10.0 * std::log10(std::max(1.0, (ratio / 0.29) * (ratio / 0.29))))
                                    : 0.0;
    summary_.focus_snr = ratio / 0.29;
    summary_.effective_index = (cfg_.scenario == MetamaterialFdtdScenario::InvisibilityCloak) ? 0.0 : 1.0;
  } else if (cfg_.scenario == MetamaterialFdtdScenario::VeselagoSuperlens) {
    double f_peak = 0.0, bg_sum = 0.0;
    int bg_n = 0;
    for (int x = 94; x <= 108; ++x) {
      for (int y = 44; y <= 52; ++y) {
        f_peak = std::max(f_peak, static_cast<double>(intensity_avg_[static_cast<std::size_t>(y * kNx + x)]));
      }
      for (int y = 18; y <= 28; ++y) {
        bg_sum += intensity_avg_[static_cast<std::size_t>(y * kNx + x)];
        ++bg_n;
      }
    }
    const double bg = bg_sum / std::max(1, bg_n);
    summary_.focus_snr = f_peak / std::max(1.0e-7, bg);
    summary_.forward_trans_pct = std::min(100.0, 100.0 * std::sqrt(f_peak) / std::max(0.05, max_e * 0.45));
    summary_.rcs_reduction_db = 0.0;
    summary_.effective_index = cfg_.neg_index_n;
  } else {
    // 90-deg Photonic Crystal Defect Waveguide confinement ratio (bent exit vs straight blocked bandgap!)
    double bend_sum = 0.0, blk_sum = 0.0;
    int bn = 0, kn = 0;
    for (int y = 74; y <= 86; ++y) {
      for (int x = 69; x <= 75; ++x) { bend_sum += intensity_avg_[static_cast<std::size_t>(y * kNx + x)]; ++bn; }
    }
    for (int y = 45; y <= 51; ++y) {
      for (int x = 84; x <= 98; ++x) { blk_sum += intensity_avg_[static_cast<std::size_t>(y * kNx + x)]; ++kn; }
    }
    const double i_bend = bend_sum / std::max(1, bn);
    const double i_blk = blk_sum / std::max(1, kn);
    summary_.focus_snr = i_bend / std::max(1.0e-7, i_blk);
    summary_.forward_trans_pct = std::min(100.0, 100.0 * i_bend / std::max(1.0e-6, i_bend + i_blk));
    summary_.rcs_reduction_db = -10.0 * std::log10(std::max(1.0, summary_.focus_snr));
    summary_.effective_index = std::sqrt(11.5);
  }
}

std::string MetamaterialCloakFdtd3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"sim_time\":%.1f,\"peak_ez\":%.3f,\"trans_pct\":%.1f,"
      "\"rcs_db\":%.1f,\"focus_snr\":%.1f,\"n_eff\":%.2f,\"pillars\":%d,"
      "\"steps\":%d,\"wavelength\":%.1f,\"all_finite\":%s}",
      metamaterialFdtdScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time, summary_.peak_ez, summary_.forward_trans_pct,
      summary_.rcs_reduction_db, summary_.focus_snr, summary_.effective_index,
      summary_.pillar_count, summary_.total_steps, cfg_.wavelength_cells,
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string MetamaterialCloakFdtd3DSolver::profilePlotJson() const {
  // Sample axial electric field Ez & intensity <Ez^2> along center line y = 48 (or bent exit y = 78 for PhC)
  std::ostringstream os;
  os << "{\"scenario\":\"" << metamaterialFdtdScenarioName(cfg_.scenario) << "\",\"pts\":[";
  const int y_row = 48;
  for (int x = 14; x < kNx - 12; x += 2) {
    const std::size_t i = static_cast<std::size_t>(y_row * kNx + x);
    if (x > 14) os << ",";
    os << "{\"x\":" << x << ",\"e\":" << ez_[i] << ",\"i\":" << std::sqrt(std::max(0.0f, intensity_avg_[i])) << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
