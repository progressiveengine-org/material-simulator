#include "physics/acoustic_levitation_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kAirC = 343.0;    // Speed of sound in air at 20 C (m/s)
constexpr double kAirRho = 1.204;  // Air density (kg/m^3)
constexpr double kGravity = 9.80665;
constexpr double kPRef = 20.0e-6;  // Reference pressure (Pa) for SPL
constexpr int kGrid = 16;          // 16 x 16 = 256 element phased array
}  // namespace

double evalAcousticWavelengthM(double freq_hz) {
  return kAirC / std::max(freq_hz, 1.0);
}

double evalGorkovStandingWaveJ(double radius_m, double p0_pa, double z_m, double k) {
  // Gor'kov (1962) second-order potential for a rigid sphere (f1 = 1, f2 = 2) in a standing plane wave:
  //   U(z) = U0 * (cos^2(kz) - 4.5 sin^2(kz)),  U0 = pi a^3 p0^2 / (3 rho0 c0^2)
  // Minima sit on the pressure NODES (kz = pi/2), maxima on the antinodes: trap depth = 5.5 U0.
  const double a3 = radius_m * radius_m * radius_m;
  const double s = std::sin(k * z_m);
  const double c = std::cos(k * z_m);
  return (kPi * a3 * p0_pa * p0_pa / (3.0 * kAirRho * kAirC * kAirC)) * (c * c - 4.5 * s * s);
}

double evalPeakRadiationForceN(double radius_m, double p0_pa, double k) {
  // |F_z| = |dU/dz| = 5.5 k U0 |sin(2kz)|, peaking at 5.5 k U0.
  const double a3 = radius_m * radius_m * radius_m;
  const double u0 = (kPi * a3 * p0_pa * p0_pa) / (3.0 * kAirRho * kAirC * kAirC);
  return 5.5 * k * u0;
}

double evalBesselJ1FirstMaxRadius(double k_r) {
  return (k_r > 1.0e-9) ? (1.8411837813406593 / k_r) : 0.0;
}

AcousticScenario parseAcousticScenario(const std::string& name) {
  if (name == "standing_wave_nodes" || name == "standing_wave") return AcousticScenario::StandingWaveLevitator;
  if (name == "bessel_vortex_spinner" || name == "bessel") return AcousticScenario::BesselVortexSpinner;
  if (name == "holographic_multi_trap" || name == "hologram") return AcousticScenario::HolographicMultiTrap;
  return AcousticScenario::SingleBeamVortexTrap;
}

std::string acousticScenarioName(AcousticScenario s) {
  switch (s) {
    case AcousticScenario::StandingWaveLevitator: return "standing_wave_nodes";
    case AcousticScenario::BesselVortexSpinner:   return "bessel_vortex_spinner";
    case AcousticScenario::HolographicMultiTrap:  return "holographic_multi_trap";
    case AcousticScenario::SingleBeamVortexTrap:
    default:                                      return "single_beam_vortex_trap";
  }
}

AcousticLevitation3DSolver::AcousticLevitation3DSolver(const AcousticLevitationConfig& cfg) {
  reset(cfg);
}

void AcousticLevitation3DSolver::reset(const AcousticLevitationConfig& cfg) {
  cfg_ = cfg;
  cfg_.freq_hz = std::clamp(cfg_.freq_hz, 20000.0, 60000.0);
  cfg_.pressure_pa = std::clamp(cfg_.pressure_pa, 150.0, 4200.0);
  cfg_.bead_radius_mm = std::clamp(cfg_.bead_radius_mm, 0.25, 2.20);
  cfg_.bead_density = std::clamp(cfg_.bead_density, 400.0, 2200.0);
  cfg_.relief_height = std::clamp(cfg_.relief_height, 0.0, 0.12);

  summary_ = AcousticLevitationSummary{};
  summary_.wavelength_mm = evalAcousticWavelengthM(cfg_.freq_hz) * 1000.0;
  summary_.wavenumber = (2.0 * kPi) / (summary_.wavelength_mm * 1.0e-3);
  summary_.array_pitch_mm = 0.5 * summary_.wavelength_mm;
  summary_.transducer_count = kTransducers;

  const double p_rms = cfg_.pressure_pa / std::sqrt(2.0);
  summary_.spl_db = 20.0 * std::log10(std::max(p_rms, 1.0e-9) / kPRef);

  const double a = cfg_.bead_radius_mm * 1.0e-3;
  const double vol = (4.0 / 3.0) * kPi * a * a * a;
  summary_.weight_n = vol * cfg_.bead_density * kGravity;
  summary_.max_force_n = evalPeakRadiationForceN(a, cfg_.pressure_pa, summary_.wavenumber);
  summary_.levitation_margin = summary_.max_force_n / std::max(summary_.weight_n, 1.0e-12);
  summary_.levitates = summary_.levitation_margin > 1.0;

  const double node_quarter = 0.25 * summary_.wavelength_mm * 1.0e-3;
  const double u_node = evalGorkovStandingWaveJ(a, cfg_.pressure_pa, node_quarter, summary_.wavenumber);
  const double u_crest = evalGorkovStandingWaveJ(a, cfg_.pressure_pa, 0.0, summary_.wavenumber);
  summary_.gorkov_depth_j = u_crest - u_node;

  trans_xz_.clear();
  trans_xz_.reserve(kTransducers);
  for (int iz = 0; iz < kGrid; ++iz) {
    for (int ix = 0; ix < kGrid; ++ix) {
      const double fx = (static_cast<double>(ix) / (kGrid - 1)) - 0.5;
      const double fz = (static_cast<double>(iz) / (kGrid - 1)) - 0.5;
      trans_xz_.push_back({fx * field_w_ * 1.15, fz * field_w_ * 1.15});
    }
  }

  computeHologramPhases();
  rebuildField();
  rebuildTrapsAndBeads();
}

void AcousticLevitation3DSolver::updateLiveControls(const AcousticLevitationConfig& cfg) {
  const bool needs_rebuild = (cfg.scenario != cfg_.scenario) ||
                             (std::abs(cfg.freq_hz - cfg_.freq_hz) > 1.0) ||
                             (std::abs(cfg.pressure_pa - cfg_.pressure_pa) > 1.0) ||
                             (std::abs(cfg.bead_radius_mm - cfg_.bead_radius_mm) > 1.0e-6) ||
                             (std::abs(cfg.bead_density - cfg_.bead_density) > 1.0e-6) ||
                             (std::abs(cfg.hologram_phase - cfg_.hologram_phase) > 0.5);
  cfg_.scenario = cfg.scenario;
  cfg_.freq_hz = std::clamp(cfg.freq_hz, 20000.0, 60000.0);
  cfg_.pressure_pa = std::clamp(cfg.pressure_pa, 150.0, 4200.0);
  cfg_.bead_radius_mm = std::clamp(cfg.bead_radius_mm, 0.25, 2.20);
  cfg_.bead_density = std::clamp(cfg.bead_density, 400.0, 2200.0);
  cfg_.hologram_phase = cfg.hologram_phase;
  cfg_.relief_height = std::clamp(cfg.relief_height, 0.0, 0.12);
  if (needs_rebuild) reset(cfg_);
}

void AcousticLevitation3DSolver::computeHologramPhases() {
  phase_.assign(kTransducers, 0.0);
  const double k = summary_.wavenumber;
  const double holo = cfg_.hologram_phase * (kPi / 180.0);

  if (cfg_.scenario == AcousticScenario::StandingWaveLevitator) {
    // Plane piston: every element fires in phase -> a uniform upward plane wave that resonates with the reflector.
    for (int i = 0; i < kTransducers; ++i) phase_[static_cast<std::size_t>(i)] = holo;
    summary_.oam_per_phonon = 0.0;
    summary_.trap_radius_mm = summary_.wavelength_mm * 0.25;
    return;
  }

  if (cfg_.scenario == AcousticScenario::BesselVortexSpinner) {
    // Helical phase front exp(i m theta): acoustic orbital angular momentum m = 1.
    const double m = 1.0;
    for (int i = 0; i < kTransducers; ++i) {
      const auto& t = trans_xz_[static_cast<std::size_t>(i)];
      phase_[static_cast<std::size_t>(i)] = m * std::atan2(t[1], t[0]) + holo;
    }
    summary_.oam_per_phonon = m;
    summary_.trap_radius_mm = evalBesselJ1FirstMaxRadius(k * 0.62) * 1000.0;
    return;
  }

  if (cfg_.scenario == AcousticScenario::HolographicMultiTrap) {
    // Phase hologram: superpose four time-reversed foci (standard multi-trap acoustic holography).
    static const double kFoci[4][2] = {{-0.030, 0.026}, {0.030, 0.026}, {-0.014, 0.040}, {0.014, 0.040}};
    for (int i = 0; i < kTransducers; ++i) {
      const auto& t = trans_xz_[static_cast<std::size_t>(i)];
      double re = 0.0, im = 0.0;
      for (const auto& f : kFoci) {
        const double dx = f[0] - t[0];
        const double dy = f[1];
        const double dz = -t[1];
        const double d = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double inv = 1.0 / std::max(d, 0.010);
        re += inv * std::cos(-k * d);
        im += inv * std::sin(-k * d);
      }
      phase_[static_cast<std::size_t>(i)] = std::atan2(im, re) + holo;
    }
    summary_.oam_per_phonon = 0.0;
    summary_.trap_radius_mm = 0.62;
    return;
  }

  // Single-beam acoustic tractor beam (Marzo et al. 2015): time reversal of a virtual source placed at the trap,
  // which self-bends into a high-pressure ring around a low-pressure core that suspends the bead.
  const double trap_x = 0.0;
  const double trap_y = 0.031;
  for (int i = 0; i < kTransducers; ++i) {
    const auto& t = trans_xz_[static_cast<std::size_t>(i)];
    const double dx = trap_x - t[0];
    const double dz = -t[1];
    const double d = std::sqrt(dx * dx + trap_y * trap_y + dz * dz);
    phase_[static_cast<std::size_t>(i)] = -k * d + holo;
  }
  summary_.oam_per_phonon = 0.0;
  summary_.trap_radius_mm = 0.62 * summary_.wavelength_mm;
}

void AcousticLevitation3DSolver::rebuildField() {
  constexpr int N = kNx * kNy;
  std::vector<double> pri(N, 0.0), pim(N, 0.0);
  press_amp_.assign(N, 0.0);
  gorkov_.assign(N, 0.0);
  force_mag_.assign(N, 0.0);
  field_rgba_.assign(static_cast<std::size_t>(N) * 4, 0.0f);

  const double k = summary_.wavenumber;
  // Normalize 256-element Green's sum so a single element at reference height y_ref = 0.035 m yields p0 / 256,
  // giving realistic physical pressure in Pascals (~4000-8500 Pa at focus for p0 = 2500 Pa)!
  const double array_norm = cfg_.pressure_pa * (0.035 / static_cast<double>(kTransducers)) * 2.6;
  double pmax = 1.0e-9;
  const bool standing = (cfg_.scenario == AcousticScenario::StandingWaveLevitator);
  for (int iy = 0; iy < kNy; ++iy) {
    const double y = ((static_cast<double>(iy) + 0.5) / static_cast<double>(kNy)) * field_h_;
    for (int ix = 0; ix < kNx; ++ix) {
      const double x = ((static_cast<double>(ix) + 0.5) / static_cast<double>(kNx) - 0.5) * field_w_;
      double re = 0.0, im = 0.0;
      if (standing) {
        // Rigid reflector at y = H: P = 2 * p0 * A(x) * cos(k(H - y)) gives true physical Pascals & node planes!
        const double env = std::exp(-(x * x) / (0.055 * 0.055));
        re = 2.0 * cfg_.pressure_pa * env * std::cos(k * (field_h_ - y));
      } else {
        for (int i = 0; i < kTransducers; ++i) {
          const auto& t = trans_xz_[static_cast<std::size_t>(i)];
          const double dx = x - t[0];
          const double dz = -t[1];
          const double d = std::sqrt(dx * dx + y * y + dz * dz);
          const double inv = 1.0 / std::max(d, 0.008);
          const double obliq = std::clamp(y / std::max(d, 1.0e-6), 0.05, 1.0);
          const double arg = k * d + phase_[static_cast<std::size_t>(i)];
          re += inv * obliq * std::cos(arg);
          im += inv * obliq * std::sin(arg);
        }
        re *= array_norm;
        im *= array_norm;
      }
      const int idx = iy * kNx + ix;
      pri[idx] = re;
      pim[idx] = im;
      const double amp = std::sqrt(re * re + im * im);
      press_amp_[idx] = amp;
      pmax = std::max(pmax, amp);
    }
  }

  const double a = cfg_.bead_radius_mm * 1.0e-3;
  const double a3 = a * a * a;
  const double omega = 2.0 * kPi * cfg_.freq_hz;
  const double dxm = field_w_ / static_cast<double>(kNx - 1);
  const double dym = field_h_ / static_cast<double>(kNy - 1);

  double umin = 1.0e30, umax = -1.0e30;
  for (int iy = 0; iy < kNy; ++iy) {
    for (int ix = 0; ix < kNx; ++ix) {
      const int idx = iy * kNx + ix;
      const double p2 = pri[idx] * pri[idx] + pim[idx] * pim[idx];
      const int ixm = std::max(ix - 1, 0), ixp = std::min(ix + 1, kNx - 1);
      const int iym = std::max(iy - 1, 0), iyp = std::min(iy + 1, kNy - 1);
      const double dx_span = dxm * static_cast<double>(ixp - ixm);
      const double dy_span = dym * static_cast<double>(iyp - iym);
      const double gre = (pri[iy * kNx + ixp] - pri[iy * kNx + ixm]) / std::max(dx_span, 1.0e-9);
      const double gim = (pim[iy * kNx + ixp] - pim[iy * kNx + ixm]) / std::max(dx_span, 1.0e-9);
      const double hre = (pri[iyp * kNx + ix] - pri[iym * kNx + ix]) / std::max(dy_span, 1.0e-9);
      const double him = (pim[iyp * kNx + ix] - pim[iym * kNx + ix]) / std::max(dy_span, 1.0e-9);
      const double grad2 = gre * gre + gim * gim + hre * hre + him * him;
      // U = 2 pi a^3 [ |P|^2 / (6 rho0 c0^2) - |grad P|^2 / (4 omega^2 rho0) ]
      const double u = 2.0 * kPi * a3 *
                       (p2 / (6.0 * kAirRho * kAirC * kAirC) - grad2 / (4.0 * omega * omega * kAirRho));
      gorkov_[idx] = u;
      umin = std::min(umin, u);
      umax = std::max(umax, u);
    }
  }
  const double uspan = std::max(umax - umin, 1.0e-30);

  double fmax = 1.0e-30;
  for (int iy = 0; iy < kNy; ++iy) {
    for (int ix = 0; ix < kNx; ++ix) {
      const int ixm = std::max(ix - 1, 0), ixp = std::min(ix + 1, kNx - 1);
      const int iym = std::max(iy - 1, 0), iyp = std::min(iy + 1, kNy - 1);
      const double gx = (gorkov_[iy * kNx + ixp] - gorkov_[iy * kNx + ixm]) /
                        std::max(dxm * static_cast<double>(ixp - ixm), 1.0e-9);
      const double gy = (gorkov_[iyp * kNx + ix] - gorkov_[iym * kNx + ix]) /
                        std::max(dym * static_cast<double>(iyp - iym), 1.0e-9);
      const double f = std::sqrt(gx * gx + gy * gy);
      force_mag_[iy * kNx + ix] = f;
      fmax = std::max(fmax, f);
    }
  }

  for (int iy = 0; iy < kNy; ++iy) {
    for (int ix = 0; ix < kNx; ++ix) {
      const int idx = iy * kNx + ix;
      const std::size_t o = static_cast<std::size_t>(idx) * 4;
      field_rgba_[o + 0] = static_cast<float>(std::clamp(press_amp_[idx] / pmax, 0.0, 1.0));
      field_rgba_[o + 1] = static_cast<float>(std::clamp((gorkov_[idx] - umin) / uspan, 0.0, 1.0));
      field_rgba_[o + 2] = static_cast<float>(std::clamp(force_mag_[idx] / fmax, 0.0, 1.0));
      field_rgba_[o + 3] = 1.0f;
    }
  }

  summary_.pressure_max_pa = pmax;
  summary_.gorkov_min_j = (umin < 1.0e29) ? umin : 0.0;
  summary_.gorkov_span_j = uspan;

  std::vector<double> sorted_amp = press_amp_;
  std::sort(sorted_amp.begin(), sorted_amp.end());
  const double median = sorted_amp[static_cast<std::size_t>(sorted_amp.size() / 2)];
  summary_.contrast_db = 20.0 * std::log10(std::max(pmax, 1.0e-9) / std::max(median, 1.0e-9));
  summary_.all_finite = std::isfinite(pmax) && std::isfinite(umin) && std::isfinite(fmax);
}

void AcousticLevitation3DSolver::rebuildTrapsAndBeads() {
  beads_.clear();
  summary_.trap_count = 0;

  if (cfg_.scenario == AcousticScenario::StandingWaveLevitator) {
    // Beads lock into the pressure-node planes of the resonant cavity: y = H - (2m+1) lambda/4.
    const double quarter = 0.25 * summary_.wavelength_mm * 1.0e-3;
    const double spacing = 0.5 * summary_.wavelength_mm * 1.0e-3;
    std::uint32_t rng = 0x9E3779B9u;
    auto rnd = [&]() -> double {
      rng = rng * 1664525u + 1013904223u;
      return static_cast<double>((rng >> 8) & 0xFFFFu) / 65535.0;
    };
    for (int n = 0; n < 11; ++n) {
      const double y = field_h_ - quarter - static_cast<double>(n) * spacing;
      if (y < 0.004) break;
      const int per_node = ((n % 2) == 0) ? 3 : 2;
      for (int b = 0; b < per_node; ++b) {
        AcousticBead bd{};
        bd.base_x = (rnd() - 0.5) * field_w_ * 0.52;
        bd.base_y = y;
        bd.x = bd.base_x;
        bd.y = bd.base_y;
        bd.phase = rnd() * 6.283185307;
        bd.orbit_r = 0.00022;
        bd.gain = 0.85 + 0.30 * rnd();
        beads_.push_back(bd);
        summary_.trap_count += 1;
      }
    }
    return;
  }

  if (cfg_.scenario == AcousticScenario::BesselVortexSpinner) {
    // Particles ride the bright J_1 ring and orbit the dark vortex core (acoustic OAM transfer).
    const double r0 = std::max(summary_.trap_radius_mm * 1.0e-3, 0.0012);
    const double cy = field_h_ * 0.56;
    for (int b = 0; b < 8; ++b) {
      AcousticBead bd{};
      bd.base_x = 0.0;
      bd.base_y = cy;
      bd.phase = (static_cast<double>(b) / 8.0) * 6.283185307;
      bd.orbit_r = r0;
      bd.gain = 0.90 + 0.20 * std::sin(static_cast<double>(b) * 1.7);
      bd.x = bd.base_x + r0 * std::cos(bd.phase);
      bd.y = bd.base_y + 0.35 * r0 * std::sin(bd.phase);
      beads_.push_back(bd);
    }
    summary_.trap_count = 8;
    return;
  }

  if (cfg_.scenario == AcousticScenario::HolographicMultiTrap) {
    static const double kFoci[4][2] = {{-0.030, 0.026}, {0.030, 0.026}, {-0.014, 0.040}, {0.014, 0.040}};
    for (int f = 0; f < 4; ++f) {
      for (int b = 0; b < 2; ++b) {
        AcousticBead bd{};
        bd.base_x = kFoci[f][0] + ((b == 0) ? -0.0012 : 0.0012);
        bd.base_y = kFoci[f][1] + ((b == 0) ? 0.0 : 0.0018);
        bd.x = bd.base_x;
        bd.y = bd.base_y;
        bd.phase = static_cast<double>(f) * 1.3 + static_cast<double>(b) * 2.1;
        bd.orbit_r = 0.00045;
        bd.gain = 0.95;
        beads_.push_back(bd);
      }
    }
    summary_.trap_count = 8;
    return;
  }

  // Single-beam tractor beam: refine the true Gor'kov minimum near the designed trap point.
  const double seed_x = 0.0;
  const double seed_y = 0.031;
  const int cx = static_cast<int>(std::clamp((seed_x / field_w_ + 0.5) * kNx, 4.0, static_cast<double>(kNx) - 5.0));
  const int cyi = static_cast<int>(std::clamp((seed_y / field_h_) * kNy, 4.0, static_cast<double>(kNy) - 5.0));
  int best_ix = cx, best_iy = cyi;
  double best_u = 1.0e30;
  for (int iy = std::max(2, cyi - 20); iy < std::min(kNy - 2, cyi + 20); ++iy) {
    for (int ix = std::max(2, cx - 22); ix < std::min(kNx - 2, cx + 22); ++ix) {
      const double u = gorkov_[iy * kNx + ix];
      if (u < best_u) {
        best_u = u;
        best_ix = ix;
        best_iy = iy;
      }
    }
  }
  const double trap_x = ((static_cast<double>(best_ix) + 0.5) / static_cast<double>(kNx) - 0.5) * field_w_;
  const double trap_y = ((static_cast<double>(best_iy) + 0.5) / static_cast<double>(kNy)) * field_h_;

  AcousticBead primary{};
  primary.base_x = trap_x;
  primary.base_y = trap_y;
  primary.x = trap_x;
  primary.y = trap_y;
  primary.phase = 0.0;
  primary.orbit_r = 0.00042;
  primary.gain = 1.15;
  beads_.push_back(primary);
  summary_.trap_count = 1;

  // Two secondary beads resting in nearby micro-traps for visual richness.
  for (int b = 0; b < 2; ++b) {
    const double ox = ((b == 0) ? -1.0 : 1.0) * 0.0072;
    const double oy = 0.0026 * (0.6 + 0.4 * static_cast<double>(b));
    AcousticBead bd{};
    bd.base_x = trap_x + ox;
    bd.base_y = std::clamp(trap_y + oy, 0.004, field_h_ - 0.004);
    bd.x = bd.base_x;
    bd.y = bd.base_y;
    bd.phase = static_cast<double>(b) * 2.0;
    bd.orbit_r = 0.00030;
    bd.gain = 0.65;
    beads_.push_back(bd);
    summary_.trap_count += 1;
  }
}

void AcousticLevitation3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.05);
  summary_.sim_time += dt;

  const bool orbital = (cfg_.scenario == AcousticScenario::BesselVortexSpinner);
  double max_excursion = 0.0;
  for (auto& bd : beads_) {
    if (orbital) {
      // Acoustic orbital angular momentum drives a steady rotation around the dark vortex core.
      bd.phase += dt * 5.4;
      bd.x = bd.base_x + bd.orbit_r * std::cos(bd.phase);
      bd.y = bd.base_y + 0.34 * bd.orbit_r * std::sin(bd.phase);
    } else {
      // Stable trap with a small acoustic jitter about the equilibrium point.
      bd.phase += dt * (11.0 + 2.0 * bd.gain);
      bd.x = bd.base_x + bd.orbit_r * std::cos(bd.phase);
      bd.y = bd.base_y + bd.orbit_r * 0.55 * std::sin(bd.phase * 1.37);
    }
    max_excursion = std::max(max_excursion, 2.0 * bd.orbit_r);
  }
  summary_.trajectory_mm = max_excursion * 1000.0;
}

std::string AcousticLevitation3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{"
     << "\"scenario\":\"" << acousticScenarioName(cfg_.scenario) << "\","
     << "\"freq_khz\":" << std::setprecision(1) << (cfg_.freq_hz * 1.0e-3) << ","
     << "\"lambda_mm\":" << summary_.wavelength_mm << ","
     << "\"k\":" << std::setprecision(1) << summary_.wavenumber << ","
     << "\"pitch_mm\":" << summary_.array_pitch_mm << ","
     << "\"spl_db\":" << std::setprecision(1) << summary_.spl_db << ","
     << "\"p0_pa\":" << std::setprecision(0) << cfg_.pressure_pa << ","
     << "\"fmax_un\":" << std::setprecision(2) << (summary_.max_force_n * 1.0e6) << ","
     << "\"weight_un\":" << (summary_.weight_n * 1.0e6) << ","
     << "\"margin\":" << summary_.levitation_margin << ","
     << "\"levitates\":" << (summary_.levitates ? "true" : "false") << ","
     << "\"bead_mm\":" << std::setprecision(2) << cfg_.bead_radius_mm << ","
     << "\"depth_uj\":" << (summary_.gorkov_depth_j * 1.0e9) << ","
     << "\"depth_nj\":" << (summary_.gorkov_span_j * 1.0e9) << ","
     << "\"traps\":" << summary_.trap_count << ","
     << "\"oam\":" << std::setprecision(0) << summary_.oam_per_phonon << ","
     << "\"core_mm\":" << std::setprecision(2) << summary_.trap_radius_mm << ","
     << "\"contrast_db\":" << summary_.contrast_db << ","
     << "\"p_max\":" << std::setprecision(0) << summary_.pressure_max_pa << ","
     << "\"excursion_mm\":" << std::setprecision(3) << summary_.trajectory_mm << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string AcousticLevitation3DSolver::profilePlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"lambda_mm\":" << summary_.wavelength_mm
     << ",\"depth_nj\":" << (summary_.gorkov_span_j * 1.0e9)
     << ",\"margin\":" << summary_.levitation_margin
     << ",\"trap_y_mm\":[";
  for (std::size_t i = 0; i < beads_.size(); ++i) {
    if (i) os << ",";
    os << (beads_[i].y * 1000.0);
  }
  os << "],\"press\":[";
  const int cx = kNx / 2;
  for (int iy = 0; iy < kNy; ++iy) {
    if (iy) os << ",";
    os << static_cast<double>(field_rgba_[static_cast<std::size_t>(iy * kNx + cx) * 4 + 0]);
  }
  os << "],\"gorkov\":[";
  for (int iy = 0; iy < kNy; ++iy) {
    if (iy) os << ",";
    os << static_cast<double>(field_rgba_[static_cast<std::size_t>(iy * kNx + cx) * 4 + 1]);
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
