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

double ChladniCymatics3DSolver::violinHalfWidthAtZ(double nz) noexcept {
  // Smooth C-infinity Stradivarius violin soundboard contour on nz in [-0.952, +0.952]:
  // Wide lower bout (nz > 0), pinched C-bout waist (nz ~ 0), classic narrower upper bout (nz < 0).
  const double az = std::abs(nz) / 0.952;
  if (az >= 1.0) return 0.0;
  const double cap = std::sqrt(std::max(0.0, 1.0 - az * az));
  const double lower = 0.88 * std::exp(-std::pow((nz - 0.46) / 0.40, 2.0));
  const double upper = 0.74 * std::exp(-std::pow((nz + 0.46) / 0.36, 2.0));
  return (lower + upper) * cap;
}

bool ChladniCymatics3DSolver::isInsidePlate(double nx, double nz) const noexcept {
  // nx, nz in [-1.0, +1.0]
  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    return (nx * nx + nz * nz) <= 0.985;
  }
  if (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) {
    return std::abs(nx) <= violinHalfWidthAtZ(nz);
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
    // Exact free-edge circular C260 brass disc (D = 261 mm classic PASCO Chladni disc -> (320/261)^2 = 1.496x):
    // Aligns Bessel J_4(r) n=1 starburst squarely onto 780 Hz at h = 1.5 mm while keeping linear thickness scaling!
    const double brass_f_scale = f_scale * 1.4959;
    const struct { int m; int n; double f_ref; } circ_modes[] = {
        {2, 1, 235.0}, {0, 1, 330.0}, {3, 1, 465.0}, {1, 2, 595.0},
        {4, 1, 780.0}, {0, 2, 915.0}, {2, 2, 1085.0}, {5, 1, 1210.0},
        {3, 2, 1410.0}, {6, 1, 1620.0}, {4, 2, 1840.0}, {1, 3, 2060.0},
    };
    for (const auto& cm : circ_modes) {
      modes_.push_back({cm.m, cm.n, 1, cm.f_ref * brass_f_scale, 0.0});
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
    g.rot_x = static_cast<float>(6.2831853 * nextRand());
    g.rot_y = static_cast<float>(6.2831853 * nextRand());
    g.shade = static_cast<float>(0.84 + 0.16 * nextRand());
    const double mroll = nextRand();
    g.mineral = (mroll < 0.80) ? 0u : (mroll < 0.94 ? 1u : 2u);
    g.dune_height_norm = static_cast<float>(0.35 + 0.50 * nextRand());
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
  const float vis_plate_amp_m = static_cast<float>(0.0085 * std::clamp(cfg_.drive_accel_g / 3.8, 0.2, 2.0) *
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

  // Advance all 26,000 individual 3D physical quartz micro-grains (2 ballistic substeps per frame!)
  constexpr int kSub = 2;
  const float sub_dt = static_cast<float>(dt / static_cast<double>(kSub));
  const float drive_gain = static_cast<float>(std::clamp(cfg_.drive_accel_g / 3.2, 0.25, 2.4) *
                                              std::clamp(summary_.resonance_q_gain, 0.55, 1.65));
  const float node_thresh = 0.076f / std::max(0.45f, std::sqrt(drive_gain));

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
      // Distribute grains through the physical 3D depth of each nodal sand ridge so sunlit crests & shaded flanks appear!
      const float ridge_top = std::min(0.025f, static_cast<float>(pcnt) * 0.00056f);
      const float layer_frac = std::clamp(g.dune_height_norm, 0.0f, 1.0f);
      const float pile_h = ridge_top * (0.14f + 0.86f * layer_frac);
      const float surf_y = static_cast<float>(kPlateY) + 0.008f + vis_plate_amp_m * phi * sin_ph + pile_h;

      // Gravity + physical 3D tumbling while hopping through air
      g.vy -= 9.81f * sub_dt;
      g.x += g.vx * sub_dt;
      g.y += g.vy * sub_dt;
      g.z += g.vz * sub_dt;
      if (!g.settled) {
        g.rot_x += sub_dt * (5.5f + 14.0f * g.hop_energy);
        g.rot_y += sub_dt * (4.2f + 11.0f * g.hop_energy);
      }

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
          const float hop_v = std::min(0.72f, (0.18f + 0.40f * gamma_local) * (0.55f + 0.85f * r1));
          g.vy = hop_v;
          // Flexural slope-gradient Chladni drift (-grad A) + fine micro-roughness scatter into razor-sharp nodal lines!
          const float drift_k = 0.165f * drive_gain;
          const float jitter = (0.075f + 0.19f * gamma_local);
          g.vx = std::clamp(g.vx * 0.26f - grad_x_[pid] * drift_k + r2 * jitter, -0.95f, 0.95f);
          g.vz = std::clamp(g.vz * 0.26f - grad_z_[pid] * drift_k + r3 * jitter, -0.95f, 0.95f);
          g.hop_energy = std::min(1.0f, gamma_local * 0.95f);
          g.settled = 0u;
        } else {
          // Nodal quiet trench: friction arrests grain & spatial-hash pileup nudges over-tall ridges into crisp 3D dunes!
          g.vy = 0.0f;
          g.vx *= 0.48f;
          g.vz *= 0.48f;
          if (pcnt > 26) {
            g.vx += (fastRand() - 0.5f) * 0.12f;
            g.vz += (fastRand() - 0.5f) * 0.12f;
          }
          g.dune_height_norm = std::clamp(0.15f + 0.85f * std::min(1.0f, static_cast<float>(pcnt) / 28.0f) *
                                              (0.30f + 0.70f * g.shade), 0.10f, 1.0f);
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
  summary_.max_ridge_height_mm = std::min(12.0, static_cast<double>(max_pile) * 0.28);

  if (summary_.nodal_concentration_pct >= 74.0) {
    summary_.outcome = "CRISP CHLADNI EIGENMODE LOCKED! 40,000 SAND GRAINS PILED ALONG NODAL LINES";
  } else if (summary_.nodal_concentration_pct >= 52.0) {
    summary_.outcome = "SAND GRAINS BOUNCING OFF ANTINODES & ORGANIZING INTO CHLADNI GEOMETRY...";
  } else {
    summary_.outcome = "ACOUSTIC STANDING WAVE EXCITING 40,000 PHYSICAL SAND GRAINS IN 3D!";
  }
  return summary_;
}

float ChladniCymatics3DSolver::sampleWavePhi(double nx, double nz) const noexcept {
  const double fx = std::clamp((nx + 1.0) * 0.5 * static_cast<double>(kPlateN - 1), 0.0, static_cast<double>(kPlateN - 1));
  const double fz = std::clamp((nz + 1.0) * 0.5 * static_cast<double>(kPlateN - 1), 0.0, static_cast<double>(kPlateN - 1));
  const int ix0 = std::min(kPlateN - 2, static_cast<int>(fx));
  const int iz0 = std::min(kPlateN - 2, static_cast<int>(fz));
  const float tx = static_cast<float>(fx - static_cast<double>(ix0));
  const float tz = static_cast<float>(fz - static_cast<double>(iz0));
  const float p00 = wave_phi_[ix0 * kPlateN + iz0];
  const float p01 = wave_phi_[ix0 * kPlateN + (iz0 + 1)];
  const float p10 = wave_phi_[(ix0 + 1) * kPlateN + iz0];
  const float p11 = wave_phi_[(ix0 + 1) * kPlateN + (iz0 + 1)];
  return (p00 * (1.0f - tz) + p01 * tz) * (1.0f - tx) + (p10 * (1.0f - tz) + p11 * tz) * tx;
}

float ChladniCymatics3DSolver::sampleSandContactAo(double nx, double nz) const noexcept {
  // Smooth 3x3 spatial-hash sand contact-AO + directional lee-side soft dune micro-shadowing!
  // Casts silky, zero-acne soft studio shadows away from the warm raking key softbox (+0.80, +0.60)!
  if (pile_count_.size() != static_cast<std::size_t>(kHashN * kHashN)) return 1.0f;
  auto sampleSmoothPile = [&](double sx, double sz) -> float {
    const int hx = std::clamp(static_cast<int>((sx + 1.0) * 0.5 * static_cast<double>(kHashN - 1)), 0, kHashN - 1);
    const int hz = std::clamp(static_cast<int>((sz + 1.0) * 0.5 * static_cast<double>(kHashN - 1)), 0, kHashN - 1);
    float sum = 0.0f;
    float wsum = 0.0f;
    for (int dx = -1; dx <= 1; ++dx) {
      const int x = hx + dx;
      if (x < 0 || x >= kHashN) continue;
      for (int dz = -1; dz <= 1; ++dz) {
        const int z = hz + dz;
        if (z < 0 || z >= kHashN) continue;
        const float w = (dx == 0 && dz == 0) ? 2.5f : ((dx == 0 || dz == 0) ? 1.2f : 0.6f);
        sum += w * static_cast<float>(pile_count_[static_cast<std::size_t>(x * kHashN + z)]);
        wsum += w;
      }
    }
    return (wsum > 0.0f) ? (sum / wsum) : 0.0f;
  };
  const float p_here = sampleSmoothPile(nx, nz);
  // Sample upwind toward key softbox (+X, +Z) so tall nodal ridges cast soft lee-side shadows onto the metal plate!
  const float p_up1 = sampleSmoothPile(nx + 0.028, nz + 0.021);
  const float p_up2 = sampleSmoothPile(nx + 0.058, nz + 0.044);
  const float ao_local = 0.42f * std::clamp(p_here / 20.0f, 0.0f, 1.0f);
  const float dir_sh = 0.34f * std::clamp((0.65f * p_up1 + 0.35f * p_up2) / 22.0f, 0.0f, 1.0f);
  return std::clamp(1.0f - std::min(0.62f, ao_local + dir_sh * (1.0f - 0.5f * ao_local)), 0.36f, 1.0f);
}

ChladniMeshData ChladniCymatics3DSolver::buildPlateMesh() const {
  // Live photorealistic flexing 3D Chladni metal/wood plate mesh:
  // - Smooth polar disc (26x96) + chamfered brass rim for BrassCircular (ZERO staircase edges!)
  // - Smooth C-infinity Stradivarius contour (24x96) + curved maple ribs + purfling inlay for ViolinSpruceBody!
  // - Crisp 48x48 CNC-milled square plate + bare metallic chamfered bevel + solid sidewalls for Al & Spring Steel!
  // - Real-time sand contact-AO darkening baked beneath every nodal dune ridge!
  ChladniMeshData out{};
  const double half_s = 0.5 * kPlateSpanM;
  const float sin_ph = static_cast<float>(std::sin(phase_rad_));
  const float vis_amp = static_cast<float>(0.0085 * std::clamp(cfg_.drive_accel_g / 3.8, 0.2, 2.0) *
                                           std::clamp(summary_.resonance_q_gain, 0.45, 1.55));
  const float plate_thick = (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) ? 0.022f : 0.016f;

  // Base plate material albedo & machined metallic bevel edge tint (calibrated for maximum snow-quartz sand contrast!)
  float br = 0.032f, bg = 0.036f, bb = 0.044f;          // Velvet obsidian black-anodized Al 6061
  float edge_r = 0.62f, edge_g = 0.67f, edge_b = 0.73f; // Bright CNC-chamfered bare 6061 aluminum rim glint!
  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    br = 0.34f; bg = 0.22f; bb = 0.052f;                // Rich burnished spun C260 acoustic gold-bronze brass
    edge_r = 0.76f; edge_g = 0.56f; edge_b = 0.16f;     // Gleaming machined brass chamfer rim!
  } else if (cfg_.plate == ChladniPlateKind::SpringSteelSquare) {
    br = 0.085f; bg = 0.115f; bb = 0.175f;              // Deep blued tempered spring steel
    edge_r = 0.56f; edge_g = 0.64f; edge_b = 0.74f;
  } else if (cfg_.plate == ChladniPlateKind::ViolinSpruceBody) {
    br = 0.38f; bg = 0.21f; bb = 0.085f;                // Warm amber varnished Sitka spruce
    edge_r = 0.22f; edge_g = 0.11f; edge_b = 0.045f;    // Dark flamed maple violin ribs
  }

  auto shadeTopColor = [&](double nx, double nz, float phi, bool is_purfling, float& cr, float& cg, float& cb) {
    const float ao = sampleSandContactAo(nx, nz);
    cr = br * ao;
    cg = bg * ao;
    cb = bb * ao;
    if (is_purfling) {
      // Classic luthier ebony-maple-ebony purfling border inlaid near violin soundboard edge!
      cr *= 0.22f; cg *= 0.20f; cb *= 0.18f;
    }
    if (cfg_.show_heatmap) {
      const float v = phi * sin_ph;
      const float a = std::abs(phi);
      if (v >= 0.0f) {
        cr = cr + 0.06f * a; cg = cg + 0.42f * a; cb = cb + 0.62f * a;
      } else {
        cr = cr + 0.62f * a; cg = cg + 0.18f * a; cb = cb + 0.42f * a;
      }
    }
    cr = std::min(1.0f, cr);
    cg = std::min(1.0f, cg);
    cb = std::min(1.0f, cb);
  };

  auto pushVert = [&](float x, float y, float z, float nx_v, float ny_v, float nz_v,
                      float u, float v, float r, float g, float b) {
    out.positions.push_back(x); out.positions.push_back(y); out.positions.push_back(z);
    out.normals.push_back(nx_v); out.normals.push_back(ny_v); out.normals.push_back(nz_v);
    out.uvs.push_back(u); out.uvs.push_back(v);
    out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
  };

  if (cfg_.plate == ChladniPlateKind::BrassCircular || cfg_.plate == ChladniPlateKind::ViolinSpruceBody) {
    // Smooth polar / parametric contour mesh + machined chamfered vertical metallic/maple rim!
    const bool is_circle = (cfg_.plate == ChladniPlateKind::BrassCircular);
    constexpr int kRad = 24;
    constexpr int kAng = 96;
    auto boundaryNorm = [&](double th, double& out_nx, double& out_nz) {
      if (is_circle) {
        out_nx = 0.992 * std::cos(th);
        out_nz = 0.992 * std::sin(th);
      } else {
        out_nz = 0.952 * std::cos(th);
        const double hw = violinHalfWidthAtZ(out_nz);
        out_nx = (std::sin(th) >= 0.0 ? -1.0 : +1.0) * hw;
      }
    };

    auto emitPolarFace = [&](bool is_top) {
      const std::uint32_t center_idx = static_cast<std::uint32_t>(out.positions.size() / 3u);
      const float phi0 = sampleWavePhi(0.0, 0.0);
      const float y0 = static_cast<float>(kPlateY) + vis_amp * phi0 * sin_ph + (is_top ? 0.5f * plate_thick : -0.5f * plate_thick);
      float cr0 = br, cg0 = bg, cb0 = bb;
      if (is_top) shadeTopColor(0.0, 0.0, phi0, false, cr0, cg0, cb0);
      pushVert(0.0f, y0, 0.0f, 0.0f, is_top ? +1.0f : -1.0f, 0.0f, 0.5f, 0.5f, cr0, cg0, cb0);

      const std::uint32_t ring_base = center_idx + 1u;
      for (int ir = 1; ir <= kRad; ++ir) {
        const double rf = static_cast<double>(ir) / static_cast<double>(kRad);
        const bool is_purf = (!is_circle && is_top && ir == kRad - 1);
        for (int ia = 0; ia < kAng; ++ia) {
          const double th = (2.0 * kPiC * static_cast<double>(ia)) / static_cast<double>(kAng);
          double bnx = 0.0, bnz = 0.0;
          boundaryNorm(th, bnx, bnz);
          const double nx = bnx * rf;
          const double nz = bnz * rf;
          const float phi = sampleWavePhi(nx, nz);
          const float dy = vis_amp * phi * sin_ph;
          const float py = static_cast<float>(kPlateY) + dy + (is_top ? 0.5f * plate_thick : -0.5f * plate_thick);
          float cr = br, cg = bg, cb = bb;
          if (is_top) {
            shadeTopColor(nx, nz, phi, is_purf, cr, cg, cb);
            if (ir == kRad && is_circle) {
              // Subtle machined bright-brass outer chamfer glint
              cr = std::min(1.0f, cr * 0.55f + edge_r * 0.45f);
              cg = std::min(1.0f, cg * 0.55f + edge_g * 0.45f);
              cb = std::min(1.0f, cb * 0.55f + edge_b * 0.45f);
            }
          }
          pushVert(static_cast<float>(nx * half_s), py, static_cast<float>(nz * half_s),
                   0.0f, is_top ? +1.0f : -1.0f, 0.0f,
                   static_cast<float>(0.5 + 0.5 * nx), static_cast<float>(0.5 + 0.5 * nz),
                   cr, cg, cb);
        }
      }
      // Inner fan around center
      for (int ia = 0; ia < kAng; ++ia) {
        const std::uint32_t a = ring_base + static_cast<std::uint32_t>(ia);
        const std::uint32_t b = ring_base + static_cast<std::uint32_t>((ia + 1) % kAng);
        if (is_top) {
          out.indices.push_back(center_idx); out.indices.push_back(b); out.indices.push_back(a);
        } else {
          out.indices.push_back(center_idx); out.indices.push_back(a); out.indices.push_back(b);
        }
      }
      // Concentric quads
      for (int ir = 1; ir < kRad; ++ir) {
        const std::uint32_t r0 = ring_base + static_cast<std::uint32_t>((ir - 1) * kAng);
        const std::uint32_t r1 = ring_base + static_cast<std::uint32_t>(ir * kAng);
        for (int ia = 0; ia < kAng; ++ia) {
          const int ia1 = (ia + 1) % kAng;
          const std::uint32_t a = r0 + static_cast<std::uint32_t>(ia);
          const std::uint32_t b = r0 + static_cast<std::uint32_t>(ia1);
          const std::uint32_t c = r1 + static_cast<std::uint32_t>(ia);
          const std::uint32_t d = r1 + static_cast<std::uint32_t>(ia1);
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
    emitPolarFace(true);
    emitPolarFace(false);

    // Solid 3-ring chamfered cylindrical/contour rim sidewall (catches crisp studio specular rim light!)
    const std::uint32_t rim_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const float bevel_h = 0.0028f;
    for (int ia = 0; ia <= kAng; ++ia) {
      const double th = (2.0 * kPiC * static_cast<double>(ia % kAng)) / static_cast<double>(kAng);
      double bnx = 0.0, bnz = 0.0;
      boundaryNorm(th, bnx, bnz);
      const float phi = sampleWavePhi(bnx, bnz);
      const float dy = vis_amp * phi * sin_ph;
      const float y_top = static_cast<float>(kPlateY) + dy + 0.5f * plate_thick;
      const float y_bot = static_cast<float>(kPlateY) + dy - 0.5f * plate_thick;
      const float wx_in = static_cast<float>(bnx * half_s);
      const float wz_in = static_cast<float>(bnz * half_s);
      const float wx_out = static_cast<float>(bnx * half_s * 1.006);
      const float wz_out = static_cast<float>(bnz * half_s * 1.006);
      const float rlen = std::max(1e-4f, std::hypot(wx_in, wz_in));
      const float onx = wx_in / rlen, onz = wz_in / rlen;
      const float u_rim = static_cast<float>(ia) / static_cast<float>(kAng);
      // 0: top inner bevel edge, 1: upper bevel shoulder, 2: bottom edge
      pushVert(wx_in, y_top, wz_in, onx * 0.5f, 0.86f, onz * 0.5f, u_rim, 0.0f, edge_r, edge_g, edge_b);
      pushVert(wx_out, y_top - bevel_h, wz_out, onx, 0.15f, onz, u_rim, 0.25f, edge_r * 0.90f, edge_g * 0.90f, edge_b * 0.90f);
      pushVert(wx_out, y_bot, wz_out, onx, -0.10f, onz, u_rim, 1.0f, edge_r * 0.62f, edge_g * 0.62f, edge_b * 0.62f);
    }
    for (int ia = 0; ia < kAng; ++ia) {
      const std::uint32_t c0 = rim_base + static_cast<std::uint32_t>(ia * 3);
      const std::uint32_t c1 = rim_base + static_cast<std::uint32_t>((ia + 1) * 3);
      // Top bevel band
      out.indices.push_back(c0); out.indices.push_back(c1); out.indices.push_back(c1 + 1u);
      out.indices.push_back(c0); out.indices.push_back(c1 + 1u); out.indices.push_back(c0 + 1u);
      // Main vertical metallic sidewall
      out.indices.push_back(c0 + 1u); out.indices.push_back(c1 + 1u); out.indices.push_back(c1 + 2u);
      out.indices.push_back(c0 + 1u); out.indices.push_back(c1 + 2u); out.indices.push_back(c0 + 2u);
    }
    return out;
  }

  // Square Plates (Black Anodized Al 6061 & Blued Spring Steel): 48x48 flexing faces + CNC chamfered sidewalls!
  const double dx = kPlateSpanM / static_cast<double>(kPlateN - 1);
  auto emitSquareFace = [&](bool is_top) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int ix = 0; ix < kPlateN; ++ix) {
      const double wx = -half_s + static_cast<double>(ix) * dx;
      const double nx = -1.0 + 2.0 * static_cast<double>(ix) / static_cast<double>(kPlateN - 1);
      for (int iz = 0; iz < kPlateN; ++iz) {
        const double wz = -half_s + static_cast<double>(iz) * dx;
        const double nz = -1.0 + 2.0 * static_cast<double>(iz) / static_cast<double>(kPlateN - 1);
        const int id = ix * kPlateN + iz;
        const float dy = vis_amp * wave_phi_[id] * sin_ph;
        const float py = static_cast<float>(kPlateY) + dy + (is_top ? 0.5f * plate_thick : -0.5f * plate_thick);
        float cr = br, cg = bg, cb = bb;
        if (is_top) {
          shadeTopColor(nx, nz, wave_phi_[id], false, cr, cg, cb);
          // Crisp CNC-machined 1-ring hairline chamfer highlight around the perimeter of black anodized aluminum!
          if (ix == 0 || ix == kPlateN - 1 || iz == 0 || iz == kPlateN - 1) {
            cr = cr * 0.50f + edge_r * 0.50f;
            cg = cg * 0.50f + edge_g * 0.50f;
            cb = cb * 0.50f + edge_b * 0.50f;
          }
        }
        pushVert(static_cast<float>(wx), py, static_cast<float>(wz),
                 0.0f, is_top ? +1.0f : -1.0f, 0.0f,
                 static_cast<float>(ix) / static_cast<float>(kPlateN - 1),
                 static_cast<float>(iz) / static_cast<float>(kPlateN - 1),
                 cr, cg, cb);
      }
    }
    const std::uint32_t st = static_cast<std::uint32_t>(kPlateN);
    for (int ix = 0; ix < kPlateN - 1; ++ix) {
      for (int iz = 0; iz < kPlateN - 1; ++iz) {
        const std::uint32_t a = base + static_cast<std::uint32_t>(ix * kPlateN + iz);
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
  emitSquareFace(true);
  emitSquareFace(false);

  // Stitch all 4 machined vertical metallic sidewalls around the square plate perimeter!
  auto emitSideEdge = [&](int edge_id) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const float enx = (edge_id == 0) ? -1.0f : (edge_id == 1 ? +1.0f : 0.0f);
    const float enz = (edge_id == 2) ? -1.0f : (edge_id == 3 ? +1.0f : 0.0f);
    for (int k = 0; k < kPlateN; ++k) {
      const int ix = (edge_id == 0) ? 0 : (edge_id == 1 ? kPlateN - 1 : k);
      const int iz = (edge_id == 2) ? 0 : (edge_id == 3 ? kPlateN - 1 : k);
      const double wx = -half_s + static_cast<double>(ix) * dx;
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const float dy = vis_amp * wave_phi_[ix * kPlateN + iz] * sin_ph;
      const float y_top = static_cast<float>(kPlateY) + dy + 0.5f * plate_thick;
      const float y_bot = static_cast<float>(kPlateY) + dy - 0.5f * plate_thick;
      const float u = static_cast<float>(k) / static_cast<float>(kPlateN - 1);
      pushVert(static_cast<float>(wx), y_top, static_cast<float>(wz), enx, 0.15f, enz, u, 0.0f, edge_r, edge_g, edge_b);
      pushVert(static_cast<float>(wx), y_bot, static_cast<float>(wz), enx, -0.10f, enz, u, 1.0f, edge_r * 0.65f, edge_g * 0.65f, edge_b * 0.65f);
    }
    const bool flip = (edge_id == 1 || edge_id == 2);
    for (int k = 0; k < kPlateN - 1; ++k) {
      const std::uint32_t a = base + static_cast<std::uint32_t>(k * 2);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + 2u;
      const std::uint32_t d = a + 3u;
      if (!flip) {
        out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
      } else {
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
      }
    }
  };
  for (int e = 0; e < 4; ++e) emitSideEdge(e);
  return out;
}

ChladniMeshData ChladniCymatics3DSolver::buildAcousticAirWaveMesh() const {
  // Optional delicate 3D Schlieren acoustic pressure wavefront hovering above the vibrating Chladni plate!
  ChladniMeshData out{};
  if (!cfg_.show_air_waves) return out;
  const double half_s = 0.5 * kPlateSpanM * 0.94;
  const float base_y = static_cast<float>(kPlateY + 0.36);

  if (cfg_.plate == ChladniPlateKind::BrassCircular) {
    // Smooth polar circular Schlieren wave surface (zero staircase perimeter!)
    constexpr int kR = 16;
    constexpr int kA = 64;
    auto pushW = [&](double nx, double nz) {
      const float phi = sampleWavePhi(nx, nz);
      const float wp = phi * static_cast<float>(std::sin(phase_rad_ - 1.4));
      out.positions.push_back(static_cast<float>(nx * half_s));
      out.positions.push_back(base_y + 0.080f * wp);
      out.positions.push_back(static_cast<float>(nz * half_s));
      out.normals.push_back(0.0f); out.normals.push_back(+1.0f); out.normals.push_back(0.0f);
      out.uvs.push_back(static_cast<float>(0.5 + 0.5 * nx));
      out.uvs.push_back(static_cast<float>(0.5 + 0.5 * nz));
      const float a = std::abs(wp);
      out.colors.push_back(wp >= 0.0f ? 0.22f : 0.85f * a);
      out.colors.push_back(0.68f * a + 0.14f);
      out.colors.push_back(wp >= 0.0f ? 0.96f : 0.65f);
    };
    pushW(0.0, 0.0);
    for (int ir = 1; ir <= kR; ++ir) {
      const double r = static_cast<double>(ir) / static_cast<double>(kR);
      for (int ia = 0; ia < kA; ++ia) {
        const double th = (2.0 * kPiC * static_cast<double>(ia)) / static_cast<double>(kA);
        pushW(r * std::cos(th), r * std::sin(th));
      }
    }
    for (int ia = 0; ia < kA; ++ia) {
      out.indices.push_back(0u);
      out.indices.push_back(1u + static_cast<std::uint32_t>((ia + 1) % kA));
      out.indices.push_back(1u + static_cast<std::uint32_t>(ia));
    }
    for (int ir = 1; ir < kR; ++ir) {
      const std::uint32_t r0 = 1u + static_cast<std::uint32_t>((ir - 1) * kA);
      const std::uint32_t r1 = 1u + static_cast<std::uint32_t>(ir * kA);
      for (int ia = 0; ia < kA; ++ia) {
        const std::uint32_t u0 = static_cast<std::uint32_t>(ia);
        const std::uint32_t u1 = static_cast<std::uint32_t>((ia + 1) % kA);
        out.indices.push_back(r0 + u0); out.indices.push_back(r0 + u1); out.indices.push_back(r1 + u1);
        out.indices.push_back(r0 + u0); out.indices.push_back(r1 + u1); out.indices.push_back(r1 + u0);
      }
    }
    return out;
  }

  constexpr int kW = 28;
  const double dx = (2.0 * half_s) / static_cast<double>(kW - 1);
  for (int ix = 0; ix < kW; ++ix) {
    const double wx = -half_s + static_cast<double>(ix) * dx;
    const double nx = -0.94 + 1.88 * static_cast<double>(ix) / static_cast<double>(kW - 1);
    for (int iz = 0; iz < kW; ++iz) {
      const double wz = -half_s + static_cast<double>(iz) * dx;
      const double nz = -0.94 + 1.88 * static_cast<double>(iz) / static_cast<double>(kW - 1);
      const float phi = sampleWavePhi(nx, nz);
      const float wave_p = phi * static_cast<float>(std::sin(phase_rad_ - 1.4));
      out.positions.push_back(static_cast<float>(wx));
      out.positions.push_back(base_y + 0.080f * wave_p);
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
      const double nx = -0.94 + 1.88 * (static_cast<double>(ix) + 0.5) / static_cast<double>(kW - 1);
      const double nz = -0.94 + 1.88 * (static_cast<double>(iz) + 0.5) / static_cast<double>(kW - 1);
      if (!isInsidePlate(nx, nz)) continue;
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
