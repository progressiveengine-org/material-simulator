// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/chladni_cymatics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiC = 3.14159265358979323846;
}  // namespace

ChladniPlateKind parseChladniPlateKind(std::string_view name) noexcept {
  if (name == "brass_circle" || name == "brass" || name == "circle") return ChladniPlateKind::BrassCircular;
  if (name == "spring_steel" || name == "steel") return ChladniPlateKind::SpringSteelSquare;
  if (name == "violin_spruce" || name == "violin" || name == "wood") return ChladniPlateKind::ViolinSpruceBody;
  return ChladniPlateKind::AnodizedAlSquare;
}

ChladniCymatics3DSolver::ChladniCymatics3DSolver(const ChladniConfig& cfg) {
  configure(cfg, true);
}

double ChladniCymatics3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

ChladniCymatics3DSolver::PlateMatProps ChladniCymatics3DSolver::plateMatProps() const noexcept {
  if (cfg_.plate == ChladniPlateKind::BrassCircular) return {110.0, 8530.0, 0.34, 1.5};
  if (cfg_.plate == ChladniPlateKind::SpringSteelSquare) return {205.0, 7850.0, 0.29, 1.8};
  if (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) return {12.5, 450.0, 0.36, 2.8};
  return {69.0, 2700.0, 0.33, 1.6};  // Black-anodized Al 6061
}

bool ChladniCymatics3DSolver::isInsidePlate(double nx, double nz) const noexcept {
  // nx, nz in [-1.0, +1.0]
  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    return (nx * nx + nz * nz) <= 0.985;
  }
  if (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) {
    // Authentic violin soundboard silhouette: lower bout (nz > 0), pinched C-bout waist (nz ~ 0), upper bout (nz < 0)
    if (std::abs(nz) > 0.96) return false;
    double half_w = 0.72;
    if (nz > 0.15) {
      // Wide lower bout
      const double u = (nz - 0.45) / 0.52;
      half_w = 0.80 * std::sqrt(std::max(0.0, 1.0 - u * u));
    } else if (nz < -0.15) {
      // Upper bout
      const double u = (nz + 0.50) / 0.46;
      half_w = 0.66 * std::sqrt(std::max(0.0, 1.0 - u * u));
    } else {
      // Pinched C-bout acoustic waist
      const double w = std::abs(nz) / 0.15;
      half_w = 0.42 + 0.24 * w * w;
    }
    return std::abs(nx) <= std::max(0.10, half_w);
  }
  return (std::abs(nx) <= 1.0 && std::abs(nz) <= 1.0);
}

double ChladniCymatics3DSolver::besselJ(int m, double x) noexcept {
  // Fast convergent power-series / Hankel asymptotic Bessel J_m(x) for circular Chladni modes!
  const double ax = std::abs(x);
  if (ax < 1e-8) return (m == 0) ? 1.0 : 0.0;
  if (ax > 11.5) {
    const double phase = ax - 0.5 * static_cast<double>(m) * kPiC - 0.25 * kPiC;
    return std::sqrt(2.0 / (kPiC * ax)) * std::cos(phase);
  }
  double term = 1.0;
  for (int k = 1; k <= m; ++k) term *= (0.5 * ax) / static_cast<double>(k);
  double sum = term;
  const double neg_x2_4 = -0.25 * ax * ax;
  for (int k = 1; k <= 24; ++k) {
    term *= neg_x2_4 / static_cast<double>(k * (k + m));
    sum += term;
    if (std::abs(term) < 1e-10) break;
  }
  return sum;
}

void ChladniCymatics3DSolver::rebuildModeBank() {
  modes_.clear();
  const auto mp = plateMatProps();
  const double L_m = 0.32;  // 320 mm real bench plate
  const double h_m = cfg_.thickness_mm * 1e-3;
  const double D = (mp.young_gpa * 1e9) * h_m * h_m * h_m / (12.0 * (1.0 - mp.poisson * mp.poisson));
  const double c_flex = std::sqrt(D / (mp.rho * h_m));
  summary_.flexural_rigidity_nm = D;
  summary_.plate_wave_speed_ms = c_flex / L_m;

  // Material & thickness frequency scaling relative to reference 1.6 mm Al 6061 plate
  const double ref_D = 69.0e9 * std::pow(0.0016, 3.0) / (12.0 * (1.0 - 0.33 * 0.33));
  const double ref_c = std::sqrt(ref_D / (2700.0 * 0.0016));
  const double f_scale = std::clamp(c_flex / ref_c, 0.45, 2.6);

  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    // Exact free-edge circular plate Bessel eigenmodes (m nodal diameters, n nodal circles)
    const struct { int m; int n; double f_ref; } circ_modes[] = {
        {2, 1, 235.0}, {0, 1, 330.0}, {3, 1, 465.0}, {1, 2, 595.0},
        {4, 1, 780.0}, {0, 2, 915.0}, {2, 2, 1085.0}, {5, 1, 1210.0},
        {3, 2, 1410.0}, {6, 1, 1620.0}, {4, 2, 1840.0}, {1, 3, 2060.0},
    };
    for (const auto& cm : circ_modes) {
      modes_.push_back({cm.m, cm.n, 1, cm.f_ref * f_scale, 0.0});
    }
  } else {
    // Classic Waller / Chladni free-edge square & violin soundboard eigenmodes!
    const struct { int m; int n; int s; double f_ref; } sq_modes[] = {
        {2, 0, -1, 165.0},  // Pure X-diagonal cross
        {2, 0, +1, 260.0},  // Classic Chladni diamond / cross
        {2, 1, +1, 345.0},  // Pinwheel symmetry
        {3, 1, -1, 455.0},  // Crisp 4-lobe star
        {3, 1, +1, 540.0},  // Ornate Chladni flower rosette!
        {3, 2, -1, 685.0},  // Interlocking ribbons
        {4, 0, +1, 790.0},  // Double concentric square ring
        {4, 1, +1, 910.0},  // Cathedral window lattice
        {4, 2, -1, 1040.0}, // High-order crystal labyrinth!
        {5, 1, +1, 1185.0}, // Fine 8-fold floral crystal
        {4, 3, +1, 1345.0}, // Intricate checkerboard braid
        {5, 2, -1, 1495.0}, // Complex acoustic mandala
        {5, 3, +1, 1680.0}, // Micro-crystal Chladni matrix
        {6, 2, +1, 1895.0}, // Ultra-fine high-frequency grid
        {6, 3, -1, 2090.0}, // 2 kHz filigree network
    };
    for (const auto& sm : sq_modes) {
      modes_.push_back({sm.m, sm.n, sm.s, sm.f_ref * f_scale, 0.0});
    }
  }
}

double ChladniCymatics3DSolver::evalModeShape(const ChladniModeInfo& mode, double nx, double nz) const noexcept {
  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    // Exact cylindrical Bessel function J_m(k_{m,n} * r) * cos(m * theta)!
    const double r = std::hypot(nx, nz);
    const double th = std::atan2(nz, nx);
    // Free-edge radial wave number approximation k_{m,n} = pi*(n + 0.5*m - 0.18)
    const double k_mn = kPiC * (static_cast<double>(mode.n) + 0.48 * static_cast<double>(mode.m) - 0.14);
    const double radial = besselJ(mode.m, k_mn * r);
    const double angular = (mode.m == 0) ? 1.0 : std::cos(static_cast<double>(mode.m) * th);
    return radial * angular;
  }
  // Free-edge square / violin plate Waller-Chladni standing mode phi_{m,n}(u, v) on u, v in [0, 1]
  const double u = 0.5 * (nx + 1.0);
  const double v = 0.5 * (nz + 1.0);
  const double m = static_cast<double>(mode.m);
  const double n = static_cast<double>(mode.n);
  const double term1 = std::cos(m * kPiC * u) * std::cos(n * kPiC * v);
  const double term2 = std::cos(n * kPiC * u) * std::cos(m * kPiC * v);
  return 0.5 * (term1 + static_cast<double>(mode.sym_sign) * term2);
}

void ChladniCymatics3DSolver::recomputeStandingWaveField() {
  const double f = cfg_.frequency_hz;
  const double zeta = cfg_.damping_zeta;

  // Evaluate Lorentzian frequency response H_k(f) for every physical plate eigenmode!
  double max_resp = 0.0;
  int dom_idx = 0;
  double resp_sum = 0.0;
  for (std::size_t k = 0; k < modes_.size(); ++k) {
    const double fk = modes_[k].freq_hz;
    const double det = (fk * fk - f * f) / std::max(1.0, fk * fk);
    const double damp = 2.0 * zeta * (f / std::max(1.0, fk));
    const double h_mag = 1.0 / std::sqrt(det * det + damp * damp);
    modes_[k].response = h_mag;
    resp_sum += h_mag;
    if (h_mag > max_resp) {
      max_resp = h_mag;
      dom_idx = static_cast<int>(k);
    }
  }
  if (!modes_.empty()) {
    const auto& dm = modes_[static_cast<std::size_t>(dom_idx)];
    summary_.nearest_eigen_hz = dm.freq_hz;
    summary_.resonance_q_gain = std::clamp(max_resp / 12.0, 0.25, 3.5);
    char lbl[48];
    if (cfg_.plate == ChladniPlateKind::BrassCircular) {
      std::snprintf(lbl, sizeof(lbl), "Bessel J_%d(r) n=%d (%.0f Hz)", dm.m, dm.n, dm.freq_hz);
    } else {
      std::snprintf(lbl, sizeof(lbl), "Mode (%d,%d)%c (%.0f Hz)", dm.m, dm.n, dm.sym_sign > 0 ? '+' : '-', dm.freq_hz);
    }
    summary_.dominant_mode_label = lbl;
  }

  // Superimpose the top resonant modes onto the 48x48 plate grid & normalize RMS envelope A(x,z) in [0, 1]!
  const std::size_t nn = static_cast<std::size_t>(kPlateN * kPlateN);
  wave_phi_.assign(nn, 0.0f);
  wave_amp_.assign(nn, 0.0f);
  grad_x_.assign(nn, 0.0f);
  grad_z_.assign(nn, 0.0f);
  inside_mask_.assign(nn, 0u);

  double max_abs_phi = 1e-6;
  for (int ix = 0; ix < kPlateN; ++ix) {
    const double nx = -1.0 + 2.0 * static_cast<double>(ix) / static_cast<double>(kPlateN - 1);
    for (int iz = 0; iz < kPlateN; ++iz) {
      const double nz = -1.0 + 2.0 * static_cast<double>(iz) / static_cast<double>(kPlateN - 1);
      const int id = ix * kPlateN + iz;
      if (!isInsidePlate(nx, nz)) continue;
      inside_mask_[id] = 1u;

      double val = 0.0;
      for (const auto& m : modes_) {
        if (m.response < max_resp * 0.12) continue;  // Only significant resonant contributors!
        const double w = (m.response * m.response) / std::max(1e-6, max_resp * max_resp);
        val += w * evalModeShape(m, nx, nz);
      }
      wave_phi_[id] = static_cast<float>(val);
      if (std::abs(val) > max_abs_phi) max_abs_phi = std::abs(val);
    }
  }
  const float inv_max = static_cast<float>(1.0 / max_abs_phi);
  for (std::size_t i = 0; i < nn; ++i) {
    wave_phi_[i] *= inv_max;
    wave_amp_[i] = std::abs(wave_phi_[i]);
  }

  // Precompute spatial gradient (dA/dx, dA/dz) on the 48x48 plate for instant O(1) grain drift!
  const float inv_2dn = static_cast<float>(kPlateN - 1) * 0.25f;
  for (int ix = 1; ix < kPlateN - 1; ++ix) {
    for (int iz = 1; iz < kPlateN - 1; ++iz) {
      const int id = ix * kPlateN + iz;
      if (!inside_mask_[id]) continue;
      grad_x_[id] = (wave_amp_[(ix + 1) * kPlateN + iz] - wave_amp_[(ix - 1) * kPlateN + iz]) * inv_2dn;
      grad_z_[id] = (wave_amp_[ix * kPlateN + (iz + 1)] - wave_amp_[ix * kPlateN + (iz - 1)]) * inv_2dn;
    }
  }
  (void)resp_sum;
}

void ChladniCymatics3DSolver::configure(const ChladniConfig& cfg, bool scatter_sand) {
  const bool shape_changed = (cfg.plate != cfg_.plate);
  cfg_ = cfg;
  cfg_.frequency_hz = std::clamp(cfg_.frequency_hz, 120.0, 2200.0);
  cfg_.drive_accel_g = std::clamp(cfg_.drive_accel_g, 0.5, 8.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 0.8, 3.5);
  cfg_.damping_zeta = std::clamp(cfg_.damping_zeta, 0.01, 0.08);

  summary_.plate_name = (cfg_.plate == ChladniPlateKind::BrassCircular)     ? "Polished C260 Brass Circular Disc"
                      : (cfg_.plate == ChladniPlateKind::SpringSteelSquare) ? "Blue Spring Steel Square Plate"
                      : (cfg_.plate == ChladniPlateKind::ViolinSpruceBody)  ? "Sitka Spruce Violin Soundboard"
                                                                            : "Black Anodized Al 6061 Square";
  summary_.frequency_hz = cfg_.frequency_hz;
  rebuildModeBank();
  recomputeStandingWaveField();
  if (scatter_sand || shape_changed || grains_.empty()) {
    scatterSand();
  }
}

void ChladniCymatics3DSolver::setFrequencyHz(double freq_hz) {
  cfg_.frequency_hz = std::clamp(freq_hz, 120.0, 2200.0);
  summary_.frequency_hz = cfg_.frequency_hz;
  recomputeStandingWaveField();
  // Wake up settled grains whose new local vibration now exceeds the Faraday threshold!
  for (auto& g : grains_) g.settled = 0u;
}

void ChladniCymatics3DSolver::setDriveAccelG(double accel_g) {
  cfg_.drive_accel_g = std::clamp(accel_g, 0.5, 8.0);
}

void ChladniCymatics3DSolver::scatterSand() {
  time_s_ = 0.0;
  phase_rad_ = 0.0;
  rng_ = 0xC41AD411u;
  grains_.clear();
  grains_.reserve(kGrainCount);
  pile_count_.assign(static_cast<std::size_t>(kHashN * kHashN), 0u);

  const double half_s = 0.5 * kPlateSpanM * 0.96;
  int attempts = 0;
  while (static_cast<int>(grains_.size()) < kGrainCount && attempts < kGrainCount * 5) {
    ++attempts;
    const double nx = -0.96 + 1.92 * nextRand();
    const double nz = -0.96 + 1.92 * nextRand();
    if (!isInsidePlate(nx, nz)) continue;
    ChladniGrain3D g{};
    g.x = static_cast<float>(nx * half_s);
    g.z = static_cast<float>(nz * half_s);
    g.y = static_cast<float>(kPlateY + 0.008 + 0.018 * nextRand());
    g.vx = g.vy = g.vz = 0.0f;
    g.shade = static_cast<float>(0.84 + 0.16 * nextRand());
    g.hop_energy = 0.5f;
    g.active = 1u;
    g.settled = 0u;
    grains_.push_back(g);
  }
  summary_.total_grains = static_cast<int>(grains_.size());
}

ChladniSummary ChladniCymatics3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.025);
  if (dt <= 0.0) return summary_;

  time_s_ += dt;
  // Visual slow-motion flexural plate phase (clearly visible breathing oscillation at ~4.5 Hz visual)
  phase_rad_ += dt * (18.0 + 0.012 * cfg_.frequency_hz);
  summary_.sim_time_s = time_s_;

  const double half_s = 0.5 * kPlateSpanM;
  const float inv_half = static_cast<float>(1.0 / half_s);
  const float sin_ph = static_cast<float>(std::sin(phase_rad_));
  const float vis_plate_amp_m = static_cast<float>(0.014 * std::clamp(cfg_.drive_accel_g / 3.8, 0.2, 2.0) *
                                                   std::clamp(summary_.resonance_q_gain, 0.45, 1.55));
  summary_.peak_plate_disp_mm = vis_plate_amp_m * 1000.0;

  // Rebuild O(N) 64x64 spatial-hash grain pileup density map for realistic 3D nodal sand dunes!
  std::fill(pile_count_.begin(), pile_count_.end(), static_cast<std::uint16_t>(0u));
  for (const auto& g : grains_) {
    if (!g.active) continue;
    const int hx = std::clamp(static_cast<int>((g.x * inv_half + 1.0f) * 0.5f * static_cast<float>(kHashN - 1)), 0, kHashN - 1);
    const int hz = std::clamp(static_cast<int>((g.z * inv_half + 1.0f) * 0.5f * static_cast<float>(kHashN - 1)), 0, kHashN - 1);
    pile_count_[static_cast<std::size_t>(hx * kHashN + hz)]++;
  }

  // Advance all 12,000 individual 3D physical quartz sand grains (2 ballistic substeps per frame!)
  constexpr int kSub = 2;
  const float sub_dt = static_cast<float>(dt / static_cast<double>(kSub));
  const float drive_gain = static_cast<float>(std::clamp(cfg_.drive_accel_g / 3.2, 0.25, 2.4) *
                                              std::clamp(summary_.resonance_q_gain, 0.55, 1.65));
  const float node_thresh = 0.085f / std::max(0.45f, std::sqrt(drive_gain));

  int n_settled = 0, n_air = 0, n_in_node = 0;
  double amp_sum = 0.0;
  std::uint32_t lrng = rng_;
  auto fastRand = [&lrng]() noexcept -> float {
    lrng = lrng * 1664525u + 1013904223u;
    return static_cast<float>((lrng >> 9) & 0x7FFFFFu) * (1.0f / 8388608.0f);
  };

  for (auto& g : grains_) {
    if (!g.active) continue;

    for (int s = 0; s < kSub; ++s) {
      // Normalized plate coords nx, nz in [-1, 1]
      const float nx = std::clamp(g.x * inv_half, -0.985f, 0.985f);
      const float nz = std::clamp(g.z * inv_half, -0.985f, 0.985f);
      const int ix = std::clamp(static_cast<int>((nx + 1.0f) * 0.5f * static_cast<float>(kPlateN - 1)), 0, kPlateN - 1);
      const int iz = std::clamp(static_cast<int>((nz + 1.0f) * 0.5f * static_cast<float>(kPlateN - 1)), 0, kPlateN - 1);
      const int pid = ix * kPlateN + iz;

      const float amp = wave_amp_[pid];
      const float phi = wave_phi_[pid];
      const int hx = std::clamp(static_cast<int>((nx + 1.0f) * 0.5f * static_cast<float>(kHashN - 1)), 0, kHashN - 1);
      const int hz = std::clamp(static_cast<int>((nz + 1.0f) * 0.5f * static_cast<float>(kHashN - 1)), 0, kHashN - 1);
      const int pcnt = static_cast<int>(pile_count_[static_cast<std::size_t>(hx * kHashN + hz)]);
      const float pile_h = std::min(0.028f, static_cast<float>(pcnt) * 0.0014f);
      const float surf_y = static_cast<float>(kPlateY) + 0.008f + vis_plate_amp_m * phi * sin_ph + pile_h;

      // Gravity in 3D ballistic flight
      g.vy -= 9.81f * sub_dt;
      g.x += g.vx * sub_dt;
      g.y += g.vy * sub_dt;
      g.z += g.vz * sub_dt;

      // Keep grains cleanly bounded inside the plate edge lip (raised micro-bezel)
      const float nx2 = g.x * inv_half;
      const float nz2 = g.z * inv_half;
      if (!isInsidePlate(static_cast<double>(nx2), static_cast<double>(nz2))) {
        g.x *= 0.975f;
        g.z *= 0.975f;
        g.vx *= -0.35f;
        g.vz *= -0.35f;
      }

      // Plate surface contact: Faraday/Chladni acoustic launch vs nodal settling!
      if (g.y <= surf_y) {
        g.y = surf_y;
        const float gamma_local = amp * drive_gain;
        if (gamma_local > node_thresh) {
          // Antinode bounce: plate launches grain into 3D ballistic hop & kicks down -grad(A) toward nodal trenches!
          const float r1 = fastRand();
          const float r2 = fastRand() - 0.5f;
          const float r3 = fastRand() - 0.5f;
          const float hop_v = std::min(0.76f, (0.20f + 0.44f * gamma_local) * (0.55f + 0.85f * r1));
          g.vy = hop_v;
          // Flexural slope-gradient Chladni drift (-grad A) + micro-roughness scatter (calibrated to land inside nodal trenches!)
          const float drift_k = 0.14f * drive_gain;
          const float jitter = (0.10f + 0.24f * gamma_local);
          g.vx = std::clamp(g.vx * 0.28f - grad_x_[pid] * drift_k + r2 * jitter, -0.95f, 0.95f);
          g.vz = std::clamp(g.vz * 0.28f - grad_z_[pid] * drift_k + r3 * jitter, -0.95f, 0.95f);
          g.hop_energy = std::min(1.0f, gamma_local * 0.95f);
          g.settled = 0u;
        } else {
          // Nodal quiet trench: friction arrests grain & spatial-hash pileup nudges over-tall ridges into crisp 3D dunes!
          g.vy = 0.0f;
          g.vx *= 0.52f;
          g.vz *= 0.52f;
          if (pcnt > 9) {
            g.vx += (fastRand() - 0.5f) * 0.14f;
            g.vz += (fastRand() - 0.5f) * 0.14f;
          }
          g.hop_energy *= 0.72f;
          g.settled = 1u;
        }
      }
    }

    // Telemetry statistics on final substep
    const float nx = std::clamp(g.x * inv_half, -0.985f, 0.985f);
    const float nz = std::clamp(g.z * inv_half, -0.985f, 0.985f);
    const int ix = std::clamp(static_cast<int>((nx + 1.0f) * 0.5f * static_cast<float>(kPlateN - 1)), 0, kPlateN - 1);
    const int iz = std::clamp(static_cast<int>((nz + 1.0f) * 0.5f * static_cast<float>(kPlateN - 1)), 0, kPlateN - 1);
    const float amp = wave_amp_[ix * kPlateN + iz];
    amp_sum += static_cast<double>(amp);
    if (amp < 0.22f) ++n_in_node;
    if (g.settled) ++n_settled;
    else ++n_air;
  }
  rng_ = lrng;

  std::uint16_t max_pile = 0;
  for (std::uint16_t pc : pile_count_) if (pc > max_pile) max_pile = pc;

  const int tot = std::max(1, static_cast<int>(grains_.size()));
  summary_.total_grains = tot;
  summary_.grains_settled = n_settled;
  summary_.grains_airborne = n_air;
  summary_.nodal_concentration_pct = 100.0 * static_cast<double>(n_in_node) / static_cast<double>(tot);
  summary_.mean_grain_amp_norm = amp_sum / static_cast<double>(tot);
  summary_.max_ridge_height_mm = std::min(12.0, static_cast<double>(max_pile) * 0.42);

  if (summary_.nodal_concentration_pct >= 74.0) {
    summary_.outcome = "CRISP CHLADNI EIGENMODE LOCKED! 12,000 SAND GRAINS PILED ALONG NODAL LINES";
  } else if (summary_.nodal_concentration_pct >= 52.0) {
    summary_.outcome = "SAND GRAINS BOUNCING OFF ANTINODES & ORGANIZING INTO CHLADNI GEOMETRY...";
  } else {
    summary_.outcome = "ACOUSTIC STANDING WAVE EXCITING 12,000 PHYSICAL SAND GRAINS IN 3D!";
  }
  return summary_;
}

ChladniMeshData ChladniCymatics3DSolver::buildPlateMesh() const {
  // Live 48x48 flexing 3D Chladni metal/wood plate mesh (masked cleanly to Square / Circle / Violin outline!)
  ChladniMeshData out{};
  const double half_s = 0.5 * kPlateSpanM;
  const double dx = kPlateSpanM / static_cast<double>(kPlateN - 1);
  const float sin_ph = static_cast<float>(std::sin(phase_rad_));
  const float vis_amp = static_cast<float>(0.014 * std::clamp(cfg_.drive_accel_g / 3.8, 0.2, 2.0) *
                                           std::clamp(summary_.resonance_q_gain, 0.45, 1.55));
  const float plate_thick = 0.014f;

  // Base plate material albedo (matte charcoal aluminum / gold brass / steel blue / spruce wood!)
  float br = 0.085f, bg = 0.095f, bb = 0.115f;
  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    br = 0.44f; bg = 0.34f; bb = 0.11f;  // Deep satin acoustic brass (high contrast with snow-white sand!)
  } else if (cfg_.plate == ChladniPlateKind::SpringSteelSquare) {
    br = 0.12f; bg = 0.15f; bb = 0.20f;  // Blued spring steel
  } else if (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) {
    br = 0.36f; bg = 0.21f; bb = 0.10f;  // Varnished violin spruce
  }

  auto emitFace = [&](bool is_top) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int ix = 0; ix < kPlateN; ++ix) {
      const double wx = -half_s + static_cast<double>(ix) * dx;
      for (int iz = 0; iz < kPlateN; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        const int id = ix * kPlateN + iz;
        const float dy = vis_amp * wave_phi_[id] * sin_ph;
        const float py = static_cast<float>(kPlateY) + dy + (is_top ? 0.5f * plate_thick : -0.5f * plate_thick);
        out.positions.push_back(static_cast<float>(wx));
        out.positions.push_back(py);
        out.positions.push_back(static_cast<float>(wz));
        out.normals.push_back(0.0f); out.normals.push_back(is_top ? +1.0f : -1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kPlateN - 1));
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kPlateN - 1));

        float cr = br, cg = bg, cb = bb;
        if (cfg_.show_heatmap && is_top) {
          // Live standing-wave phase & amplitude visualizer (cyan positive crest / magenta negative trough / black node!)
          const float v = wave_phi_[id] * sin_ph;
          const float a = wave_amp_[id];
          if (v >= 0.0f) {
            cr = br + 0.06f * a; cg = bg + 0.42f * a; cb = bb + 0.62f * a;
          } else {
            cr = br + 0.62f * a; cg = bg + 0.18f * a; cb = bb + 0.42f * a;
          }
        }
        out.colors.push_back(std::min(1.0f, cr));
        out.colors.push_back(std::min(1.0f, cg));
        out.colors.push_back(std::min(1.0f, cb));
      }
    }
    const std::uint32_t st = static_cast<std::uint32_t>(kPlateN);
    for (int ix = 0; ix < kPlateN - 1; ++ix) {
      for (int iz = 0; iz < kPlateN - 1; ++iz) {
        const int i0 = ix * kPlateN + iz;
        if (!inside_mask_[i0] || !inside_mask_[i0 + 1] || !inside_mask_[i0 + kPlateN] || !inside_mask_[i0 + kPlateN + 1]) continue;
        const std::uint32_t a = base + static_cast<std::uint32_t>(i0);
        const std::uint32_t b = a + 1u, c = a + st, d = c + 1u;
        if (is_top) {
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        }
      }
    }
  };
  emitFace(true);
  emitFace(false);
  return out;
}

ChladniMeshData ChladniCymatics3DSolver::buildAcousticAirWaveMesh() const {
  // Translucent 3D acoustic pressure wave wavefront floating above the vibrating Chladni plate!
  ChladniMeshData out{};
  if (!cfg_.show_air_waves) return out;
  constexpr int kW = 24;
  const double half_s = 0.5 * kPlateSpanM * 0.92;
  const double dx = (2.0 * half_s) / static_cast<double>(kW - 1);
  const float base_y = static_cast<float>(kPlateY + 0.32);

  for (int ix = 0; ix < kW; ++ix) {
    const double wx = -half_s + static_cast<double>(ix) * dx;
    const int pix = std::clamp(static_cast<int>((static_cast<double>(ix) / (kW - 1)) * (kPlateN - 1)), 0, kPlateN - 1);
    for (int iz = 0; iz < kW; ++iz) {
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const int piz = std::clamp(static_cast<int>((static_cast<double>(iz) / (kW - 1)) * (kPlateN - 1)), 0, kPlateN - 1);
      const float phi = wave_phi_[pix * kPlateN + piz];
      const float wave_p = phi * static_cast<float>(std::sin(phase_rad_ - 1.4));
      out.positions.push_back(static_cast<float>(wx));
      out.positions.push_back(base_y + 0.085f * wave_p);
      out.positions.push_back(static_cast<float>(wz));
      out.normals.push_back(0.0f); out.normals.push_back(+1.0f); out.normals.push_back(0.0f);
      out.uvs.push_back(static_cast<float>(ix) / static_cast<float>(kW - 1));
      out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kW - 1));
      const float a = std::abs(wave_p);
      out.colors.push_back(wave_p >= 0.0f ? 0.20f : 0.85f * a);
      out.colors.push_back(0.68f * a + 0.15f);
      out.colors.push_back(wave_p >= 0.0f ? 0.98f : 0.65f);
    }
  }
  const std::uint32_t st = static_cast<std::uint32_t>(kW);
  for (int ix = 0; ix < kW - 1; ++ix) {
    for (int iz = 0; iz < kW - 1; ++iz) {
      const int pix = std::clamp(static_cast<int>(((ix + 0.5) / (kW - 1)) * (kPlateN - 1)), 0, kPlateN - 1);
      const int piz = std::clamp(static_cast<int>(((iz + 0.5) / (kW - 1)) * (kPlateN - 1)), 0, kPlateN - 1);
      if (!inside_mask_[pix * kPlateN + piz]) continue;
      const std::uint32_t a = static_cast<std::uint32_t>(ix) * st + static_cast<std::uint32_t>(iz);
      const std::uint32_t b = a + 1u, c = a + st, d = c + 1u;
      out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
      out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
    }
  }
  return out;
}

std::string ChladniCymatics3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_s\":" << std::setprecision(2) << summary_.sim_time_s << ","
     << std::setprecision(1)
     << "\"plate_name\":\"" << summary_.plate_name << "\","
     << "\"dominant_mode_label\":\"" << summary_.dominant_mode_label << "\","
     << "\"frequency_hz\":" << summary_.frequency_hz << ","
     << "\"nearest_eigen_hz\":" << summary_.nearest_eigen_hz << ","
     << "\"resonance_q_gain\":" << std::setprecision(2) << summary_.resonance_q_gain << ","
     << std::setprecision(1)
     << "\"flexural_rigidity_nm\":" << summary_.flexural_rigidity_nm << ","
     << "\"plate_wave_speed_ms\":" << summary_.plate_wave_speed_ms << ","
     << "\"peak_plate_disp_mm\":" << summary_.peak_plate_disp_mm << ","
     << "\"total_grains\":" << summary_.total_grains << ","
     << "\"grains_settled\":" << summary_.grains_settled << ","
     << "\"grains_airborne\":" << summary_.grains_airborne << ","
     << "\"nodal_concentration_pct\":" << summary_.nodal_concentration_pct << ","
     << "\"mean_grain_amp_norm\":" << std::setprecision(3) << summary_.mean_grain_amp_norm << ","
     << std::setprecision(1)
     << "\"max_ridge_height_mm\":" << summary_.max_ridge_height_mm << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string ChladniCymatics3DSolver::spectrumJson() const {
  // Returns 64-point Lorentzian frequency response curve |H(f)| from 120..2200 Hz + eigenmode peaks!
  std::ostringstream os;
  os << std::fixed << std::setprecision(2) << "{\"cur_hz\":" << cfg_.frequency_hz << ",\"curve\":[";
  constexpr int kBins = 64;
  for (int i = 0; i < kBins; ++i) {
    const double f = 120.0 + (2080.0 * static_cast<double>(i)) / static_cast<double>(kBins - 1);
    double peak = 0.0;
    for (const auto& m : modes_) {
      const double fk = m.freq_hz;
      const double det = (fk * fk - f * f) / std::max(1.0, fk * fk);
      const double damp = 2.0 * cfg_.damping_zeta * (f / std::max(1.0, fk));
      peak = std::max(peak, 1.0 / std::sqrt(det * det + damp * damp));
    }
    if (i) os << ",";
    os << "[" << std::setprecision(0) << f << "," << std::setprecision(2) << std::min(1.0, peak / 24.0) << "]";
  }
  os << "],\"peaks\":[";
  for (std::size_t k = 0; k < modes_.size(); ++k) {
    if (k) os << ",";
    os << std::setprecision(0) << modes_[k].freq_hz;
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
