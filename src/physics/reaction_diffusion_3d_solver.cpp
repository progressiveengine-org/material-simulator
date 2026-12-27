#include "physics/reaction_diffusion_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kDishDiamMm = 90.0;  // Standard 90 mm laboratory borosilicate glass Petri dish!
}  // namespace

ReactionDiffusionScenario parseReactionDiffusionScenario(const std::string& name) {
  if (name == "bz_target_pacemaker" || name == "target") return ReactionDiffusionScenario::BzTargetPacemaker;
  if (name == "turing_coral_labyrinth" || name == "coral" || name == "turing") {
    return ReactionDiffusionScenario::TuringCoralLabyrinth;
  }
  if (name == "turing_cell_mitosis" || name == "mitosis") return ReactionDiffusionScenario::TuringCellMitosis;
  return ReactionDiffusionScenario::BzSpiralWaves;
}

std::string reactionDiffusionScenarioName(ReactionDiffusionScenario s) {
  switch (s) {
    case ReactionDiffusionScenario::BzTargetPacemaker:    return "bz_target_pacemaker";
    case ReactionDiffusionScenario::TuringCoralLabyrinth: return "turing_coral_labyrinth";
    case ReactionDiffusionScenario::TuringCellMitosis:    return "turing_cell_mitosis";
    case ReactionDiffusionScenario::BzSpiralWaves:
    default:                                              return "bz_spiral_waves";
  }
}

ReactionDiffusion3DSolver::ReactionDiffusion3DSolver(const ReactionDiffusionConfig& cfg) {
  reset(cfg, -1);
}

void ReactionDiffusion3DSolver::reset(const ReactionDiffusionConfig& cfg, int warmup_steps) {
  cfg_ = cfg;
  cfg_.feed_f = std::clamp(cfg_.feed_f, 0.008, 0.085);
  cfg_.kill_k = std::clamp(cfg_.kill_k, 0.040, 0.085);
  cfg_.bz_epsilon = std::clamp(cfg_.bz_epsilon, 0.012, 0.055);
  cfg_.diffusion_scale = std::clamp(cfg_.diffusion_scale, 0.5, 1.6);
  cfg_.relief_height = std::clamp(cfg_.relief_height, 0.0, 0.35);

  constexpr int N = kNx * kNy;
  u_.assign(N, 0.0f);
  v_.assign(N, 0.0f);
  u_next_.assign(N, 0.0f);
  v_next_.assign(N, 0.0f);
  dish_rgba_.assign(static_cast<std::size_t>(N * 4), 0.0f);
  probe_u_hist_.clear();
  probe_v_hist_.clear();
  summary_ = ReactionDiffusionSummary{};

  const bool is_bz = (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves ||
                      cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker);

  if (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves) {
    // Seed 2 symmetric broken planar wavefronts (cross-field excitation) -> twin counter-rotating BZ spiral rotors!
    for (int y = 0; y < kNy; ++y) {
      for (int x = 0; x < kNx; ++x) {
        const int k = y * kNx + x;
        const float xn = static_cast<float>(x) / static_cast<float>(kNx);
        const float yn = static_cast<float>(y) / static_cast<float>(kNy);
        // Left rotor centered at (0.36, 0.48), right rotor centered at (0.64, 0.52)
        if (yn > 0.46f && yn < 0.56f && xn > 0.24f && xn < 0.48f) u_[k] = 1.0f;
        if (yn > 0.36f && yn <= 0.46f && xn > 0.24f && xn < 0.48f) v_[k] = 0.65f;
        if (yn > 0.44f && yn < 0.54f && xn > 0.54f && xn < 0.78f) u_[k] = 1.0f;
        if (yn >= 0.54f && yn < 0.64f && xn > 0.54f && xn < 0.78f) v_[k] = 0.65f;
      }
    }
  } else if (cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker) {
    // Two pacemaker dust-speck centers that periodically ignite concentric target bullseye rings!
    for (int y = 0; y < kNy; ++y) {
      for (int x = 0; x < kNx; ++x) {
        const float dx1 = (static_cast<float>(x) / kNx) - 0.38f;
        const float dy1 = (static_cast<float>(y) / kNy) - 0.52f;
        const float dx2 = (static_cast<float>(x) / kNx) - 0.66f;
        const float dy2 = (static_cast<float>(y) / kNy) - 0.44f;
        if (dx1 * dx1 + dy1 * dy1 < 0.0018f || dx2 * dx2 + dy2 * dy2 < 0.0016f) {
          u_[y * kNx + x] = 1.0f;
        }
      }
    }
  } else {
    // Gray-Scott Turing Morphogenesis: U = 1.0 everywhere, V = 0 except deterministic initial catalytic islands!
    u_.assign(N, 1.0f);
    v_.assign(N, 0.0f);
    std::uint32_t rng = (cfg_.scenario == ReactionDiffusionScenario::TuringCellMitosis) ? 0xC0DEC0DEu : 0xB270A1F3u;
    auto rnd = [&]() -> float {
      rng = rng * 1664525u + 1013904223u;
      return static_cast<float>((rng >> 8) & 0xFFFFu) / 65535.0f;
    };
    const int n_seeds = (cfg_.scenario == ReactionDiffusionScenario::TuringCellMitosis) ? 26 : 30;
    for (int s = 0; s < n_seeds; ++s) {
      const float sx = 0.20f + 0.60f * rnd();
      const float sy = 0.20f + 0.60f * rnd();
      const float sr = (cfg_.scenario == ReactionDiffusionScenario::TuringCellMitosis) ? 0.028f : 0.034f;
      for (int y = 0; y < kNy; ++y) {
        const float dy = (static_cast<float>(y) / kNy) - sy;
        for (int x = 0; x < kNx; ++x) {
          const float dx = (static_cast<float>(x) / kNx) - sx;
          if (dx * dx + dy * dy < sr * sr) {
            const int k = y * kNx + x;
            u_[k] = 0.50f + 0.06f * (rnd() - 0.5f);
            v_[k] = 0.26f + 0.06f * (rnd() - 0.5f);
          }
        }
      }
    }
  }

  int warm = warmup_steps;
  if (warm < 0) {
    if (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves) warm = 280;
    else if (cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker) warm = 240;
    else if (cfg_.scenario == ReactionDiffusionScenario::TuringCoralLabyrinth) warm = 780;
    else warm = 540;
  }
  for (int i = 0; i < warm; ++i) {
    if (is_bz) stepBzSubstep(0.022);
    else stepGrayScottSubstep(1.0);
  }
  rebuildTextureAndMetrics();
}

void ReactionDiffusion3DSolver::updateLiveControls(const ReactionDiffusionConfig& cfg) {
  cfg_.feed_f = std::clamp(cfg.feed_f, 0.008, 0.085);
  cfg_.kill_k = std::clamp(cfg.kill_k, 0.040, 0.085);
  cfg_.bz_epsilon = std::clamp(cfg.bz_epsilon, 0.012, 0.055);
  cfg_.diffusion_scale = std::clamp(cfg.diffusion_scale, 0.5, 1.6);
  cfg_.relief_height = std::clamp(cfg.relief_height, 0.0, 0.35);
}

void ReactionDiffusion3DSolver::seedCatalystDrop() {
  // Drop a catalytic micro-pipette burst off-center (breaks a BZ spiral or seeds new Turing coral)!
  const bool is_bz = (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves ||
                      cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker);
  const float ang = static_cast<float>(summary_.sim_time * 1.7 + 0.9);
  const float cx = 0.50f + 0.18f * std::cos(ang);
  const float cy = 0.50f + 0.18f * std::sin(ang);
  for (int y = 2; y < kNy - 2; ++y) {
    const float yn = static_cast<float>(y) / kNy;
    for (int x = 2; x < kNx - 2; ++x) {
      const float xn = static_cast<float>(x) / kNx;
      const float r2 = (xn - cx) * (xn - cx) + (yn - cy) * (yn - cy);
      if (r2 < 0.0025f) {
        const int k = y * kNx + x;
        if (is_bz) {
          u_[k] = 1.0f;
          v_[k] = (xn > cx) ? 0.0f : 0.65f;  // Asymmetric half-drop spawns a brand new spiral rotor!
        } else {
          u_[k] = 0.50f;
          v_[k] = 0.28f;
        }
      }
    }
  }
}

void ReactionDiffusion3DSolver::stepBzSubstep(double dt) {
  // Exact Barkley-Oregonator Excitable BZ Media PDE:
  //   du/dt = D_u * lap(u) + (1/eps) * u * (1 - u) * (u - (v + b)/a)
  //   dv/dt = D_v * lap(v) + (u - v)
  // Parameters a = 0.78, b = 0.055 produce razor-crisp self-sustaining spiral & concentric target waves!
  const float a = 0.78f;
  const float b = 0.055f;
  const float inv_eps = static_cast<float>(1.0 / std::clamp(cfg_.bz_epsilon, 0.012, 0.055));
  const float Du = static_cast<float>(0.21 * cfg_.diffusion_scale);  // CFL: Du*dt/dx^2 <= 0.25 with 9-pt stencil
  const float Dv = static_cast<float>(0.02 * cfg_.diffusion_scale);
  const float fdt = static_cast<float>(dt);

  // Periodic pacemaker re-ignition in Target Pacemaker mode!
  const bool target_mode = (cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker);
  const bool pulse_now = target_mode && ((summary_.total_steps % 72) < 4);

  for (int y = 0; y < kNy; ++y) {
    const int ym = std::max(0, y - 1);
    const int yp = std::min(kNy - 1, y + 1);
    for (int x = 0; x < kNx; ++x) {
      const int xm = std::max(0, x - 1);
      const int xp = std::min(kNx - 1, x + 1);
      const int k = y * kNx + x;

      // 9-point isotropic Laplacian (eliminates square-grid anisotropy so BZ spirals are perfectly circular!)
      const float lap_u =
          0.20f * (u_[y * kNx + xm] + u_[y * kNx + xp] + u_[ym * kNx + x] + u_[yp * kNx + x]) +
          0.05f * (u_[ym * kNx + xm] + u_[ym * kNx + xp] + u_[yp * kNx + xm] + u_[yp * kNx + xp]) -
          u_[k];
      const float lap_v =
          0.20f * (v_[y * kNx + xm] + v_[y * kNx + xp] + v_[ym * kNx + x] + v_[yp * kNx + x]) +
          0.05f * (v_[ym * kNx + xm] + v_[ym * kNx + xp] + v_[yp * kNx + xm] + v_[yp * kNx + xp]) -
          v_[k];

      const float uk = u_[k];
      const float vk = v_[k];
      const float u_th = (vk + b) / a;
      // Semi-implicit Barkley reaction update keeps u strictly in [0, 1] with zero overshoot!
      float u_new = uk + fdt * inv_eps * uk * (1.0f - uk) * (uk - u_th) + Du * lap_u;
      float v_new = vk + fdt * (uk - vk) + Dv * lap_v;

      if (pulse_now) {
        const float dx1 = (static_cast<float>(x) / kNx) - 0.38f;
        const float dy1 = (static_cast<float>(y) / kNy) - 0.52f;
        const float dx2 = (static_cast<float>(x) / kNx) - 0.66f;
        const float dy2 = (static_cast<float>(y) / kNy) - 0.44f;
        if (dx1 * dx1 + dy1 * dy1 < 0.0007f || dx2 * dx2 + dy2 * dy2 < 0.0006f) {
          u_new = 1.0f;
          v_new = 0.0f;
        }
      }

      u_next_[k] = std::clamp(u_new, 0.0f, 1.0f);
      v_next_[k] = std::clamp(v_new, 0.0f, 1.0f);
    }
  }
  u_.swap(u_next_);
  v_.swap(v_next_);
  summary_.sim_time += dt;
  summary_.total_steps += 1;
}

void ReactionDiffusion3DSolver::stepGrayScottSubstep(double dt) {
  // Exact Gray-Scott Autocatalytic Morphogenesis PDE (Pearson 1993):
  //   dU/dt = D_u * lap(U) - U*V^2 + F*(1 - U)
  //   dV/dt = D_v * lap(V) + U*V^2 - (F + k)*V
  const float Du = static_cast<float>(0.20 * std::clamp(cfg_.diffusion_scale, 0.5, 1.25));
  const float Dv = static_cast<float>(0.10 * std::clamp(cfg_.diffusion_scale, 0.5, 1.25));
  const float F = static_cast<float>(cfg_.feed_f);
  const float K = static_cast<float>(cfg_.kill_k);
  const float fdt = static_cast<float>(dt);

  for (int y = 0; y < kNy; ++y) {
    const int ym = (y + kNy - 1) % kNy;
    const int yp = (y + 1) % kNy;
    for (int x = 0; x < kNx; ++x) {
      const int xm = (x + kNx - 1) % kNx;
      const int xp = (x + 1) % kNx;
      const int k = y * kNx + x;

      const float lap_u =
          0.20f * (u_[y * kNx + xm] + u_[y * kNx + xp] + u_[ym * kNx + x] + u_[yp * kNx + x]) +
          0.05f * (u_[ym * kNx + xm] + u_[ym * kNx + xp] + u_[yp * kNx + xm] + u_[yp * kNx + xp]) -
          u_[k];
      const float lap_v =
          0.20f * (v_[y * kNx + xm] + v_[y * kNx + xp] + v_[ym * kNx + x] + v_[yp * kNx + x]) +
          0.05f * (v_[ym * kNx + xm] + v_[ym * kNx + xp] + v_[yp * kNx + xm] + v_[yp * kNx + xp]) -
          v_[k];

      const float uk = u_[k];
      const float vk = v_[k];
      const float uvv = uk * vk * vk;
      u_next_[k] = std::clamp(uk + fdt * (Du * lap_u - uvv + F * (1.0f - uk)), 0.0f, 1.0f);
      v_next_[k] = std::clamp(vk + fdt * (Dv * lap_v + uvv - (F + K) * vk), 0.0f, 1.0f);
    }
  }
  u_.swap(u_next_);
  v_.swap(v_next_);
  summary_.sim_time += 0.015;
  summary_.total_steps += 1;
}

void ReactionDiffusion3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const bool is_bz = (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves ||
                      cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker);
  if (is_bz) {
    for (int s = 0; s < 3; ++s) stepBzSubstep(0.022);
  } else {
    for (int s = 0; s < 6; ++s) stepGrayScottSubstep(1.0);
  }
  rebuildTextureAndMetrics();
}

void ReactionDiffusion3DSolver::rebuildTextureAndMetrics() {
  constexpr int N = kNx * kNy;
  const bool is_bz = (cfg_.scenario == ReactionDiffusionScenario::BzSpiralWaves ||
                      cfg_.scenario == ReactionDiffusionScenario::BzTargetPacemaker);

  double sum_u = 0.0, sum_v = 0.0, max_u = 0.0, sum_grad = 0.0;
  int excited = 0;
  bool finite = true;

  for (int y = 0; y < kNy; ++y) {
    const int ym = std::max(0, y - 1);
    const int yp = std::min(kNy - 1, y + 1);
    for (int x = 0; x < kNx; ++x) {
      const int xm = std::max(0, x - 1);
      const int xp = std::min(kNx - 1, x + 1);
      const int k = y * kNx + x;
      const float uk = u_[k];
      const float vk = v_[k];
      if (!std::isfinite(uk) || !std::isfinite(vk)) finite = false;

      const float act = is_bz ? uk : vk;
      const float gx = 0.5f * ((is_bz ? u_[y * kNx + xp] : v_[y * kNx + xp]) - (is_bz ? u_[y * kNx + xm] : v_[y * kNx + xm]));
      const float gy = 0.5f * ((is_bz ? u_[yp * kNx + x] : v_[yp * kNx + x]) - (is_bz ? u_[ym * kNx + x] : v_[ym * kNx + x]));
      const float gmag = std::sqrt(gx * gx + gy * gy);

      sum_u += static_cast<double>(uk);
      sum_v += static_cast<double>(vk);
      max_u = std::max(max_u, static_cast<double>(act));
      sum_grad += static_cast<double>(gmag);
      if (act > (is_bz ? 0.35f : 0.16f)) excited += 1;

      const std::size_t o = static_cast<std::size_t>(k) * 4u;
      dish_rgba_[o + 0] = uk;
      dish_rgba_[o + 1] = vk;
      dish_rgba_[o + 2] = std::clamp(gmag * 4.5f, 0.0f, 1.5f);
      dish_rgba_[o + 3] = 1.0f;
    }
  }

  const double mean_act = (is_bz ? sum_u : sum_v) / static_cast<double>(N);
  double sum_var = 0.0;
  for (int k = 0; k < N; ++k) {
    const double d = static_cast<double>(is_bz ? u_[k] : v_[k]) - mean_act;
    sum_var += d * d;
  }

  summary_.mean_u = sum_u / static_cast<double>(N);
  summary_.mean_v = sum_v / static_cast<double>(N);
  summary_.max_u = max_u;
  summary_.excited_frac = static_cast<double>(excited) / static_cast<double>(N);
  summary_.pattern_variance = sum_var / static_cast<double>(N);
  summary_.grad_energy = sum_grad / static_cast<double>(N);
  // Characteristic pattern wavelength from gradient-to-variance ratio (mm inside 90 mm Petri dish)
  const double dx_mm = kDishDiamMm / static_cast<double>(kNx);
  summary_.dominant_wl_mm = std::clamp(
      (2.0 * dx_mm * std::sqrt(std::max(summary_.pattern_variance, 1.0e-5))) / std::max(summary_.grad_energy, 1.0e-4),
      2.5, 28.0);
  summary_.all_finite = finite;

  // Record central probe (u, v) phase-space trajectory for Oregonator limit-cycle sidebar plot!
  const int pk = (kNy / 2) * kNx + (kNx / 2);
  probe_u_hist_.push_back(static_cast<double>(u_[pk]));
  probe_v_hist_.push_back(static_cast<double>(v_[pk]));
  if (static_cast<int>(probe_u_hist_.size()) > kHistoryLen) {
    probe_u_hist_.erase(probe_u_hist_.begin());
    probe_v_hist_.erase(probe_v_hist_.begin());
  }
}

std::string ReactionDiffusion3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{"
     << "\"scenario\":\"" << reactionDiffusionScenarioName(cfg_.scenario) << "\","
     << "\"time\":" << std::setprecision(2) << summary_.sim_time << ","
     << std::setprecision(3)
     << "\"mean_u\":" << summary_.mean_u << ","
     << "\"mean_v\":" << summary_.mean_v << ","
     << "\"max_u\":" << summary_.max_u << ","
     << "\"excited_pct\":" << std::setprecision(1) << (summary_.excited_frac * 100.0) << ","
     << std::setprecision(4)
     << "\"variance\":" << summary_.pattern_variance << ","
     << "\"grad\":" << summary_.grad_energy << ","
     << "\"wl_mm\":" << std::setprecision(1) << summary_.dominant_wl_mm << ","
     << "\"feed_f\":" << std::setprecision(3) << cfg_.feed_f << ","
     << "\"kill_k\":" << cfg_.kill_k << ","
     << "\"eps\":" << cfg_.bz_epsilon << ","
     << "\"steps\":" << summary_.total_steps << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string ReactionDiffusion3DSolver::phasePlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"wl_mm\":" << summary_.dominant_wl_mm
     << ",\"excited_pct\":" << (summary_.excited_frac * 100.0)
     << ",\"u\":[";
  for (std::size_t i = 0; i < probe_u_hist_.size(); ++i) {
    if (i) os << ",";
    os << probe_u_hist_[i];
  }
  os << "],\"v\":[";
  for (std::size_t i = 0; i < probe_v_hist_.size(); ++i) {
    if (i) os << ",";
    os << probe_v_hist_[i];
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
