#include "physics/quantum_wavepacket_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

// Exact 1D rectangular barrier transmission T(E, V0, a) in natural units hbar = m = 1!
double evalExactSquareBarrierTransmission(double energy, double v0, double width) {
  if (energy <= 1.0e-6) return 0.0;
  if (v0 <= 1.0e-6) return 1.0;
  if (std::abs(energy - v0) < 1.0e-5) {
    const double g = 0.5 * v0 * width * width;
    return 1.0 / (1.0 + g);
  }
  if (energy < v0) {
    const double kappa = std::sqrt(2.0 * (v0 - energy));
    const double sh = std::sinh(std::min(kappa * width, 25.0));
    const double denom = 1.0 + (v0 * v0 * sh * sh) / (4.0 * energy * (v0 - energy));
    return 1.0 / std::max(denom, 1.0);
  } else {
    const double k2 = std::sqrt(2.0 * (energy - v0));
    const double sn = std::sin(k2 * width);
    const double denom = 1.0 + (v0 * v0 * sn * sn) / (4.0 * energy * (energy - v0));
    return 1.0 / std::max(denom, 1.0);
  }
}

// Exact analytical real Hydrogen atomic orbitals psi_{nlm}(x,y,z) in Bohr radii (a_0 = 1)
double evalHydrogenOrbitalPsi(int preset_idx, double x, double y, double z) {
  const double r = std::sqrt(x * x + y * y + z * z) + 1.0e-6;
  const double inv_r = 1.0 / r;
  const double ct = y * inv_r;  // Y-axis as quantization axis for 3D upright presentation!
  const double xn = x * inv_r, zn = z * inv_r;
  switch (std::clamp(preset_idx, 0, 5)) {
    case 0:  // 1s: R_10 ~ exp(-r)
      return std::exp(-r);
    case 1:  // 2p_z (upright along Y): R_21 * Y_10 ~ r * exp(-r/2) * cos(theta)
      return 0.5 * r * std::exp(-0.5 * r) * ct;
    case 2:  // 3d_{z^2}: R_32 * Y_20 ~ r^2 * exp(-r/3) * (3*cos^2(theta) - 1)
      return 0.08 * r * r * std::exp(-r / 3.0) * (3.0 * ct * ct - 1.0);
    case 3:  // 3d_{xz} (4-lobe cloverleaf!): R_32 * Y_21 ~ r^2 * exp(-r/3) * cos(theta)*sin(theta)*cos(phi)
      return 0.16 * r * r * std::exp(-r / 3.0) * ct * xn;
    case 4:  // 4f_{z^3} (iconic multi-ring atomic orbital!): r^3 * exp(-r/4) * (5*cos^3 - 3*cos)
      return 0.015 * r * r * r * std::exp(-0.25 * r) * (5.0 * ct * ct * ct - 3.0 * ct);
    case 5:  // 4f_{xyz} (8-lobe cubic octupole!): r^3 * exp(-r/4) * x*y*z / r^3
    default:
      return 0.045 * std::exp(-0.25 * r) * (x * y * z);
  }
}

QuantumScenario parseQuantumScenario(const std::string& name) {
  if (name == "barrier_tunneling" || name == "tunneling") return QuantumScenario::BarrierTunneling;
  if (name == "hydrogen_orbitals_3d" || name == "hydrogen_orbitals" || name == "orbitals") return QuantumScenario::HydrogenOrbitals3D;
  if (name == "harmonic_coherent_2d" || name == "harmonic_coherent" || name == "harmonic") return QuantumScenario::HarmonicCoherent2D;
  return QuantumScenario::DoubleSlitInterference;
}

std::string quantumScenarioName(QuantumScenario s) {
  switch (s) {
    case QuantumScenario::BarrierTunneling:       return "barrier_tunneling";
    case QuantumScenario::HydrogenOrbitals3D:     return "hydrogen_orbitals_3d";
    case QuantumScenario::HarmonicCoherent2D:     return "harmonic_coherent_2d";
    case QuantumScenario::DoubleSlitInterference:
    default:                                      return "double_slit_interference";
  }
}

QuantumWavepacket3DSolver::QuantumWavepacket3DSolver(const QuantumWavepacketConfig& cfg) {
  reset(cfg);
}

void QuantumWavepacket3DSolver::reset(const QuantumWavepacketConfig& cfg) {
  cfg_ = cfg;
  cfg_.momentum_k0 = std::clamp(cfg_.momentum_k0, 2.5, 11.5);
  cfg_.barrier_height = std::clamp(cfg_.barrier_height, 4.0, 65.0);
  cfg_.slit_separation = std::clamp(cfg_.slit_separation, 0.16, 0.52);
  cfg_.orbital_preset = std::clamp(cfg_.orbital_preset, 0, 5);

  summary_ = QuantumWavepacketSummary{};
  const std::size_t N = static_cast<std::size_t>(kGridW * kGridH);
  psi_r_.assign(N, 0.0f);
  psi_i_.assign(N, 0.0f);
  psi_i_prev_.assign(N, 0.0f);
  pot_.assign(N, 0.0f);
  damp_.assign(N, 1.0f);
  psi_rgba_.assign(N * 4u, 0.0f);
  screen_hits_.assign(kGridH, 0.0f);

  buildPotential();
  initializeWavepacket();

  // Warmup symplectic steps so the live wavepacket is mid-diffraction / mid-tunneling on frame 0!
  if (cfg_.scenario != QuantumScenario::HydrogenOrbitals3D) {
    const int warm = std::clamp(cfg_.warmup_steps, 0, 600);
    const double dt_sub = 0.36 * dx_ * dx_;  // Strictly below Visscher CFL stability bound (0.45*dx^2 at V=1800)!
    for (int s = 0; s < warm; ++s) {
      advanceTdseStep(dt_sub);
    }
  }
  rebuildFieldTextureAndSummary();
}

void QuantumWavepacket3DSolver::updateLiveControls(const QuantumWavepacketConfig& cfg) {
  const bool need_reset =
      (cfg.scenario != cfg_.scenario) ||
      (std::abs(cfg.momentum_k0 - cfg_.momentum_k0) > 0.15) ||
      (std::abs(cfg.barrier_height - cfg_.barrier_height) > 0.5) ||
      (std::abs(cfg.slit_separation - cfg_.slit_separation) > 0.01) ||
      (cfg.which_way_detector != cfg_.which_way_detector);
  cfg_.orbital_preset = std::clamp(cfg.orbital_preset, 0, 5);
  if (need_reset) {
    reset(cfg);
  } else {
    rebuildFieldTextureAndSummary();
  }
}

void QuantumWavepacket3DSolver::relaunchWavepacket() {
  screen_hits_.assign(kGridH, 0.0f);
  summary_.sim_time = 0.0;
  initializeWavepacket();
  rebuildFieldTextureAndSummary();
}

void QuantumWavepacket3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  if (cfg_.scenario == QuantumScenario::HydrogenOrbitals3D) {
    summary_.sim_time += std::min(dt_frame, 0.05);
    rebuildFieldTextureAndSummary();
    return;
  }
  const double dt_sub = 0.36 * dx_ * dx_;
  const int substeps = 10;
  for (int k = 0; k < substeps; ++k) {
    advanceTdseStep(dt_sub);
  }
  // Auto-relaunch gracefully after packet crosses phosphor screen in continuous showcase!
  if (cfg_.scenario != QuantumScenario::HarmonicCoherent2D && summary_.sim_time > 0.072) {
    summary_.sim_time = 0.0;
    initializeWavepacket();
  }
  rebuildFieldTextureAndSummary();
}

void QuantumWavepacket3DSolver::buildPotential() {
  for (int j = 0; j < kGridH; ++j) {
    const double y = -1.0 + (j + 0.5) * dx_;
    for (int i = 0; i < kGridW; ++i) {
      const double x = -1.0 + (i + 0.5) * dx_;
      const int idx = j * kGridW + i;
      double V = 0.0;
      if (cfg_.scenario == QuantumScenario::DoubleSlitInterference) {
        // Impermeable double-slit wall at x in [-0.045 .. +0.045] with two open slits at y = +/- sep/2!
        if (std::abs(x) <= 0.042) {
          const double half_sep = 0.5 * cfg_.slit_separation;
          const double slit_half_w = 0.048;
          const bool in_top = (std::abs(y - half_sep) <= slit_half_w);
          const bool in_bot = (std::abs(y + half_sep) <= slit_half_w);
          if (!in_top && !in_bot) {
            V = 1800.0;
          } else if (cfg_.which_way_detector && in_bot) {
            // Which-way slit measurement blocks/decoheres the lower slit pathway (collapses interference!)
            V = 1800.0;
          }
        }
      } else if (cfg_.scenario == QuantumScenario::BarrierTunneling) {
        // Clean finite classically-forbidden quantum potential barrier at x in [-0.04 .. +0.04] (width d = 0.08)!
        // Scaled by 16.0x so V0=28 -> V_eff=448 > E_kin(~372), yielding vivid sub-barrier evanescent tunneling!
        if (std::abs(x) <= 0.04) {
          V = cfg_.barrier_height * 16.0;
        }
      } else if (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) {
        // Isotropic 2D Quantum Harmonic Oscillator parabolic potential well V(r) = 0.5 * omega^2 * r^2!
        const double omega = 22.0;
        V = 0.5 * omega * omega * (x * x + y * y);
      }
      pot_[idx] = static_cast<float>(V);

      // Gentle outer-margin absorbing sponge (active only in outermost 6 cells for open scattering scenarios)
      double d_edge = 1.0;
      if (cfg_.scenario != QuantumScenario::HarmonicCoherent2D) {
        const int margin = std::min({i, j, kGridW - 1 - i, kGridH - 1 - j});
        if (margin < 6) {
          const double s = static_cast<double>(6 - margin) / 6.0;
          d_edge = std::exp(-0.045 * s * s);
        }
      }
      damp_[idx] = static_cast<float>(d_edge);
    }
  }
}

void QuantumWavepacket3DSolver::initializeWavepacket() {
  const double k0 = cfg_.momentum_k0 * 4.4;  // Scaled to domain [-1..+1] so 5-7 crisp de Broglie fringes fit!
  const double x0 = (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) ? -0.34 : -0.44;
  const double y0 = (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) ? +0.16 : 0.0;
  const double sig_x = (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) ? 0.15 : 0.13;
  const double sig_y = (cfg_.scenario == QuantumScenario::DoubleSlitInterference) ? 0.40 : 0.22;
  const double dt_half = 0.18 * dx_ * dx_;  // Exact half-step of dt_sub = 0.36 * dx^2!
  const double ky0 = (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) ? -10.5 : 0.0;
  const double kx0 = (cfg_.scenario == QuantumScenario::HarmonicCoherent2D) ? 9.5 : k0;

  double norm_sum = 0.0;
  for (int j = 0; j < kGridH; ++j) {
    const double y = -1.0 + (j + 0.5) * dx_;
    for (int i = 0; i < kGridW; ++i) {
      const double x = -1.0 + (i + 0.5) * dx_;
      const int idx = j * kGridW + i;
      const double env = std::exp(-0.5 * (((x - x0) * (x - x0)) / (sig_x * sig_x) +
                                          ((y - y0) * (y - y0)) / (sig_y * sig_y)));
      const double phase0 = kx0 * (x - x0) + ky0 * (y - y0);
      // Stagger Im(psi) forward by +dt/2 via free-particle phase shift -E*dt/2 for exact Visscher initialization!
      const double E_free = 0.5 * (kx0 * kx0 + ky0 * ky0);
      const double re = env * std::cos(phase0);
      const double im_p = env * std::sin(phase0 - E_free * dt_half);
      const double im_m = env * std::sin(phase0 + E_free * dt_half);
      psi_r_[idx] = static_cast<float>(re);
      psi_i_[idx] = static_cast<float>(im_p);
      psi_i_prev_[idx] = static_cast<float>(im_m);
      norm_sum += (re * re + im_p * im_m) * dx_ * dx_;
    }
  }
  const float inv_s = static_cast<float>(1.0 / std::sqrt(std::max(norm_sum, 1.0e-12)));
  for (int idx = 0; idx < kGridW * kGridH; ++idx) {
    psi_r_[idx] *= inv_s;
    psi_i_[idx] *= inv_s;
    psi_i_prev_[idx] *= inv_s;
  }
  init_norm_ = 1.0;
}

void QuantumWavepacket3DSolver::advanceTdseStep(double dt) {
  // Visscher (1991) Explicit Staggered Symplectic Leapfrog for 2D TDSE (hbar = m = 1):
  //   psi_r(t + dt) = psi_r(t) + dt * [ -0.5 * Laplacian(psi_i(t+dt/2)) + V * psi_i(t+dt/2) ]
  //   psi_i(t + 3dt/2) = psi_i(t + dt/2) - dt * [ -0.5 * Laplacian(psi_r(t+dt)) + V * psi_r(t+dt) ]
  // Strictly symplectic & probability-conserving (within O(dt^2)) when dt < dx^2 / (2 + 0.5*V_max*dx^2)!
  const float inv_dx2 = static_cast<float>(1.0 / (dx_ * dx_));
  const float dtf = static_cast<float>(dt);

  // 1. Update Re(psi) using Im(psi)
  for (int j = 1; j < kGridH - 1; ++j) {
    const int row = j * kGridW;
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = row + i;
      const float lap_i = (psi_i_[idx - 1] + psi_i_[idx + 1] + psi_i_[idx - kGridW] + psi_i_[idx + kGridW] - 4.0f * psi_i_[idx]) * inv_dx2;
      const float Hi = -0.5f * lap_i + pot_[idx] * psi_i_[idx];
      psi_r_[idx] = (psi_r_[idx] + dtf * Hi) * damp_[idx];
    }
  }

  // Save previous Im(psi) before stepping Im(psi) so probability density = R^2 + I_prev * I_curr is exact!
  psi_i_prev_ = psi_i_;

  // 2. Update Im(psi) using updated Re(psi)
  for (int j = 1; j < kGridH - 1; ++j) {
    const int row = j * kGridW;
    for (int i = 1; i < kGridW - 1; ++i) {
      const int idx = row + i;
      const float lap_r = (psi_r_[idx - 1] + psi_r_[idx + 1] + psi_r_[idx - kGridW] + psi_r_[idx + kGridW] - 4.0f * psi_r_[idx]) * inv_dx2;
      const float Hr = -0.5f * lap_r + pot_[idx] * psi_r_[idx];
      psi_i_[idx] = (psi_i_[idx] - dtf * Hr) * damp_[idx];
    }
  }

  // Accumulate electron detection probability along phosphor screen at x = +0.72 (col ~ 110)!
  const int det_i = static_cast<int>(0.86 * (kGridW - 1));
  for (int j = 1; j < kGridH - 1; ++j) {
    const int idx = j * kGridW + det_i;
    const float dens = std::max(0.0f, psi_r_[idx] * psi_r_[idx] + psi_i_prev_[idx] * psi_i_[idx]);
    screen_hits_[j] += dens * dtf * 14.0f;
  }

  summary_.sim_time += dt;
}

void QuantumWavepacket3DSolver::rebuildFieldTextureAndSummary() {
  double norm_tot = 0.0;
  double prob_trans = 0.0;
  double prob_refl = 0.0;
  bool finite = true;
  float max_dens = 1.0e-5f;

  for (int idx = 0; idx < kGridW * kGridH; ++idx) {
    const float re = psi_r_[idx];
    const float im = 0.5f * (psi_i_[idx] + psi_i_prev_[idx]);
    const float dens = std::max(0.0f, re * re + psi_i_prev_[idx] * psi_i_[idx]);
    if (!std::isfinite(re) || !std::isfinite(im) || !std::isfinite(dens)) finite = false;
    max_dens = std::max(max_dens, dens);
    const int i = idx % kGridW;
    const double x = -1.0 + (i + 0.5) * dx_;
    const double dA = dx_ * dx_;
    norm_tot += dens * dA;
    if (x > 0.08) prob_trans += dens * dA;
    else if (x < -0.08) prob_refl += dens * dA;
  }

  const float inv_max = 1.0f / std::max(max_dens, 0.25f);
  for (int idx = 0; idx < kGridW * kGridH; ++idx) {
    const float re = psi_r_[idx];
    const float im = 0.5f * (psi_i_[idx] + psi_i_prev_[idx]);
    const float dens = std::max(0.0f, re * re + psi_i_prev_[idx] * psi_i_[idx]);
    const std::size_t off = static_cast<std::size_t>(idx) * 4u;
    psi_rgba_[off + 0] = std::clamp(dens * inv_max, 0.0f, 1.5f);
    psi_rgba_[off + 1] = re * std::sqrt(inv_max);
    psi_rgba_[off + 2] = im * std::sqrt(inv_max);
    psi_rgba_[off + 3] = std::clamp(pot_[idx] / 60.0f, 0.0f, 1.0f);
  }

  // Compute Michelson fringe visibility (I_max - I_min)/(I_max + I_min) on phosphor screen central band!
  float s_max = 0.0f;
  for (int j = kGridH / 4; j < (3 * kGridH) / 4; ++j) s_max = std::max(s_max, screen_hits_[j]);
  // Look for dark interference troughs right between bright fringes near center
  float s_trough = s_max;
  int peak_idx = kGridH / 2;
  for (int j = kGridH / 3; j < (2 * kGridH) / 3; ++j) {
    if (screen_hits_[j] >= s_max * 0.99f) peak_idx = j;
  }
  for (int j = std::max(kGridH / 5, peak_idx - 16); j <= std::min((4 * kGridH) / 5, peak_idx + 16); ++j) {
    s_trough = std::min(s_trough, screen_hits_[j]);
  }
  const double vis = (s_max > 1.0e-5f) ? static_cast<double>((s_max - s_trough) / (s_max + s_trough + 1.0e-6f)) : 0.0;

  const double k_eff = cfg_.momentum_k0 * 4.4;
  const double E_kin = 0.5 * k_eff * k_eff;
  const double V_eff = cfg_.barrier_height * 16.0;
  summary_.total_norm = norm_tot;
  summary_.kinetic_energy = E_kin;
  summary_.barrier_v0 = V_eff;
  summary_.transmitted_prob = prob_trans;
  summary_.reflected_prob = prob_refl;
  summary_.fringe_visibility = std::clamp(vis, 0.0, 1.0);
  summary_.wkb_theory_t = evalExactSquareBarrierTransmission(E_kin, V_eff, 0.08);
  summary_.decoherence_on = cfg_.which_way_detector;
  summary_.all_finite = finite;

  static const int kNLM[6][3] = {{1,0,0}, {2,1,0}, {3,2,0}, {3,2,1}, {4,3,0}, {4,3,2}};
  const int op = std::clamp(cfg_.orbital_preset, 0, 5);
  summary_.orbital_n = kNLM[op][0];
  summary_.orbital_l = kNLM[op][1];
  summary_.orbital_m = kNLM[op][2];
}

std::string QuantumWavepacket3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{"
     << "\"scenario\":\"" << quantumScenarioName(cfg_.scenario) << "\","
     << "\"norm\":" << summary_.total_norm << ","
     << "\"energy\":" << summary_.kinetic_energy << ","
     << "\"v0\":" << summary_.barrier_v0 << ","
     << "\"trans_pct\":" << (summary_.transmitted_prob * 100.0) << ","
     << "\"refl_pct\":" << (summary_.reflected_prob * 100.0) << ","
     << "\"wkb_pct\":" << (summary_.wkb_theory_t * 100.0) << ","
     << "\"vis\":" << summary_.fringe_visibility << ","
     << "\"decohere\":" << (summary_.decoherence_on ? "true" : "false") << ","
     << "\"n\":" << summary_.orbital_n << ","
     << "\"l\":" << summary_.orbital_l << ","
     << "\"m\":" << summary_.orbital_m << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string QuantumWavepacket3DSolver::detectorPlotJson() const {
  float mx = 1.0e-5f;
  for (float v : screen_hits_) mx = std::max(mx, v);
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"vis\":" << summary_.fringe_visibility << ",\"bins\":[";
  for (int k = 0; k < 48; ++k) {
    const int j = std::clamp((k * (kGridH - 1)) / 47, 0, kGridH - 1);
    if (k) os << ",";
    os << (screen_hits_[j] / mx);
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
