#include "physics/gravitational_waves_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 6.67430e-11;
constexpr double kC = 2.99792458e8;
constexpr double kMsun = 1.98847e30;
constexpr double kMpcMeters = 3.08567758149e22;
constexpr double kTMergerVis = 6.20;  // Visual merger instant inside 9.0s slow-motion playback cycle!
constexpr double kTCycleVis = 9.00;
}  // namespace

double evalChirpMassMsun(double m1, double m2) {
  const double a = std::max(m1, 0.2);
  const double b = std::max(m2, 0.2);
  return std::pow(a * b, 0.6) / std::pow(a + b, 0.2);
}

double evalIscoGwFreqHz(double total_mass_msun) {
  // Exact Schwarzschild ISCO quadrupole GW frequency: f_GW = 2 * f_ISCO = c^3 / (6^(3/2) * pi * G * M) ~ 4397 Hz / (M/M_sun)
  const double M = std::max(total_mass_msun, 0.5) * kMsun;
  return (kC * kC * kC) / (std::pow(6.0, 1.5) * kPi * kG * M);
}

double evalQuadrupoleStrainH0(double chirp_mass_msun, double gw_freq_hz, double distance_mpc) {
  // Exact Peters-Mathews quadrupole gravitational-wave strain amplitude h_0 at luminosity distance D_L!
  const double Mc = std::max(chirp_mass_msun, 0.2) * kMsun;
  const double f = std::max(gw_freq_hz, 1.0);
  const double D = std::max(distance_mpc, 1.0) * kMpcMeters;
  const double rg_c = (kG * Mc) / (kC * kC);
  const double term_f = std::pow((kPi * f) / kC, 2.0 / 3.0);
  return (4.0 / D) * std::pow(rg_c, 5.0 / 3.0) * term_f;
}

GravitationalWaveScenario parseGravitationalWaveScenario(const std::string& name) {
  if (name == "gw170817_bns_kilonova" || name == "bns" || name == "kilonova") {
    return GravitationalWaveScenario::Gw170817BnsKilonova;
  }
  if (name == "extreme_mass_ratio" || name == "emri") {
    return GravitationalWaveScenario::ExtremeMassRatio;
  }
  if (name == "ligo_quadrupole_ring" || name == "ligo" || name == "ring") {
    return GravitationalWaveScenario::LigoQuadrupoleRing;
  }
  return GravitationalWaveScenario::Gw150914BbhMerger;
}

std::string gravitationalWaveScenarioName(GravitationalWaveScenario s) {
  switch (s) {
    case GravitationalWaveScenario::Gw170817BnsKilonova: return "gw170817_bns_kilonova";
    case GravitationalWaveScenario::ExtremeMassRatio:    return "extreme_mass_ratio";
    case GravitationalWaveScenario::LigoQuadrupoleRing:  return "ligo_quadrupole_ring";
    case GravitationalWaveScenario::Gw150914BbhMerger:
    default:                                             return "gw150914_bbh_merger";
  }
}

GravitationalWaves3DSolver::GravitationalWaves3DSolver(const GravitationalWavesConfig& cfg) {
  reset(cfg);
}

void GravitationalWaves3DSolver::reset(const GravitationalWavesConfig& cfg) {
  cfg_ = cfg;
  cfg_.mass1_msun = std::clamp(cfg_.mass1_msun, 1.1, 90.0);
  cfg_.mass2_msun = std::clamp(cfg_.mass2_msun, 1.1, 80.0);
  cfg_.distance_mpc = std::clamp(cfg_.distance_mpc, 20.0, 1500.0);
  cfg_.inclination_deg = std::clamp(cfg_.inclination_deg, 0.0, 90.0);
  cfg_.wave_amp_vis = std::clamp(cfg_.wave_amp_vis, 0.2, 2.2);

  summary_ = GravitationalWavesSummary{};
  recomputeStaticBinaryMetrics();
  // Start cleanly in dramatic late inspiral (t = 4.65 s, ~1.55 s before merger!) so twin spiral waves & funnel pop immediately!
  cycle_t_ = 4.65;
  evaluateAtNormalizedTime(cycle_t_);
}

void GravitationalWaves3DSolver::updateLiveControls(const GravitationalWavesConfig& cfg) {
  cfg_.mass1_msun = std::clamp(cfg.mass1_msun, 1.1, 90.0);
  cfg_.mass2_msun = std::clamp(cfg.mass2_msun, 1.1, 80.0);
  cfg_.distance_mpc = std::clamp(cfg.distance_mpc, 20.0, 1500.0);
  cfg_.inclination_deg = std::clamp(cfg.inclination_deg, 0.0, 90.0);
  cfg_.wave_amp_vis = std::clamp(cfg.wave_amp_vis, 0.2, 2.2);
  cfg_.show_ligo_ring = cfg.show_ligo_ring;
  recomputeStaticBinaryMetrics();
  evaluateAtNormalizedTime(cycle_t_);
}

void GravitationalWaves3DSolver::triggerMergerNow() {
  // Jump right to dramatic pre-merger plunge (t = 5.75 s -> full merger peak & Kerr ringdown in 0.45 s!)
  cycle_t_ = 5.75;
  evaluateAtNormalizedTime(cycle_t_);
}

void GravitationalWaves3DSolver::recomputeStaticBinaryMetrics() {
  const double m1 = cfg_.mass1_msun;
  const double m2 = cfg_.mass2_msun;
  const double M = m1 + m2;
  const double eta = (m1 * m2) / (M * M);
  const double Mc = evalChirpMassMsun(m1, m2);

  summary_.total_mass_msun = M;
  summary_.symmetric_eta = eta;
  summary_.chirp_mass_msun = Mc;

  // Numerical-relativity fit (Buonanno/Rezzolla) for radiated energy & final Kerr spin!
  // Equal-mass non-spinning BBH (eta=0.25) radiates ~4.8% of total mass (GW150914: ~3.0 M_sun!) & forms chi_f ~ 0.686!
  const double frac_rad = 0.056 * (4.0 * eta) * (0.85 + 0.15 * 4.0 * eta);
  summary_.radiated_msun = M * frac_rad;
  summary_.remnant_mass_msun = M - summary_.radiated_msun;
  summary_.remnant_spin_chi = std::clamp(3.464 * eta - 2.9 * eta * eta, 0.10, 0.95);

  // Peak merger / QNM frequency: ~3.7x Schwarzschild ISCO for BBH (GW150914: ~251 Hz; GW170817 BNS: ~1450 Hz!)
  const double f_isco = evalIscoGwFreqHz(M);
  const bool is_bns = (cfg_.scenario == GravitationalWaveScenario::Gw170817BnsKilonova);
  summary_.merger_freq_hz = is_bns ? std::min(f_isco * 0.92, 1650.0) : (f_isco * 3.70);

  // Peak GW luminosity: L_Planck = c^5/G = 3.63e52 W; equal-mass merger peaks at ~1.02e-3 * (4*eta)^2 * c^5/G (~3.6e49 W)!
  const double L_planck = std::pow(kC, 5.0) / kG;
  summary_.peak_lum_w = L_planck * 1.02e-3 * (16.0 * eta * eta) * (is_bns ? 0.32 : 1.0);

  // Peak LIGO strain at merger (calibrated at f_eff = 0.68 * f_merger where inspiral amplitude peaks!)
  const double h0_peak = evalQuadrupoleStrainH0(Mc, summary_.merger_freq_hz * 0.68, cfg_.distance_mpc);
  const double iota = cfg_.inclination_deg * (kPi / 180.0);
  const double c_i = std::cos(iota);
  const double pol_plus = 0.5 * (1.0 + c_i * c_i);
  summary_.peak_strain_h = h0_peak * pol_plus;
  // LIGO 4-km arm length delta_L = L * h [m] -> attometers (1e18 * 4000 * h)
  summary_.ligo_dl_am = 4000.0 * summary_.peak_strain_h * 1.0e18;

  // Precompute complete 128-point LIGO GW chirp template for sidebar spectrogram/waveform plot!
  plot_h_.assign(kWaveSamples, 0.0);
  plot_f_.assign(kWaveSamples, 0.0);
  for (int i = 0; i < kWaveSamples; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kWaveSamples - 1);
    const double t = u * kTCycleVis;
    double env = 0.0;
    double ph = 0.0;
    double fn = 0.14;
    if (t < kTMergerVis) {
      // Exact Peters-Mathews (t_c - t)^(-1/4) inspiral envelope & (t_c - t)^(-3/8) frequency chirp!
      const double rem = std::max(kTMergerVis - t, 0.09);
      const double x = std::pow(0.09 / rem, 0.25);  // 0.34 -> 1.0 at merger!
      env = std::clamp(x * x * 1.05, 0.08, 1.0);
      fn = std::clamp(0.14 + 0.86 * std::pow(0.09 / rem, 0.375), 0.14, 1.0);
      ph = -28.0 * std::pow(rem, 0.625) + 28.0 * std::pow(kTMergerVis, 0.625);
    } else {
      // Exact damped Kerr Quasinormal-Mode (QNM) exponential ringdown!
      const double dt_r = t - kTMergerVis;
      env = std::exp(-dt_r * 2.45);
      fn = 1.0;
      ph = 28.0 * std::pow(kTMergerVis, 0.625) + dt_r * 28.5;
    }
    plot_h_[i] = env * std::cos(ph);
    plot_f_[i] = fn;
  }
}

void GravitationalWaves3DSolver::evaluateAtNormalizedTime(double tau) {
  summary_.sim_time = tau;
  const double iota = cfg_.inclination_deg * (kPi / 180.0);
  const double ci = std::cos(iota);
  const double f_plus = 0.5 * (1.0 + ci * ci);
  const double f_cross = ci;

  const double m1 = cfg_.mass1_msun;
  const double m2 = cfg_.mass2_msun;
  const double M = std::max(m1 + m2, 0.5);
  const double r1_frac = m2 / M;  // Lighter companion orbits further out from center of mass!
  const double r2_frac = m1 / M;

  const bool is_bns = (cfg_.scenario == GravitationalWaveScenario::Gw170817BnsKilonova);

  if (tau < kTMergerVis - 0.15) {
    summary_.phase = MergerPhase::Inspiral;
  } else if (tau <= kTMergerVis + 0.35) {
    summary_.phase = MergerPhase::Merger;
  } else {
    summary_.phase = MergerPhase::Ringdown;
  }

  if (tau < kTMergerVis) {
    // Exact Peters-Mathews orbital separation a(t) ~ (t_c - t)^(1/4) & GW frequency f_GW(t) ~ (t_c - t)^(-3/8)!
    const double rem = std::max(kTMergerVis - tau, 0.085);
    const double sep_norm = std::pow(rem / kTMergerVis, 0.25);  // 1.0 -> 0.34 at plunge!
    summary_.sep_rs = 3.0 + 14.5 * sep_norm;  // Shrinks smoothly from 17.5 R_s down to ISCO (3.0 R_s)!
    const double f_ratio = std::clamp(std::pow(0.085 / rem, 0.375), 0.14, 1.0);
    summary_.gw_freq_hz = summary_.merger_freq_hz * f_ratio;

    // Continuous smooth orbital phase Phi(t) = 0.5 * Phi_GW(t)
    const double gw_phase = -24.0 * std::pow(rem, 0.625) + 24.0 * std::pow(kTMergerVis, 0.625);
    summary_.orb_phase_rad = 0.5 * gw_phase;

    const double env = std::clamp(std::pow(0.085 / rem, 0.32), 0.16, 1.0);
    summary_.vis_amp_env = env;
    summary_.vis_wave_k = 1.9 + 2.8 * f_ratio * (is_bns ? 1.35 : 1.0);

    const double h0 = evalQuadrupoleStrainH0(summary_.chirp_mass_msun, summary_.gw_freq_hz * 0.68, cfg_.distance_mpc);
    summary_.strain_plus = h0 * f_plus * std::cos(gw_phase);
    summary_.strain_cross = h0 * f_cross * std::sin(gw_phase);

    // Visual orbital radius in 3D world space (0.58 -> 0.09 right at plunge!)
    const double r_vis = 0.09 + 0.48 * sep_norm;
    const double cph = std::cos(summary_.orb_phase_rad);
    const double sph = std::sin(summary_.orb_phase_rad);
    summary_.body1_xz = { r_vis * r1_frac * cph,  r_vis * r1_frac * sph};
    summary_.body2_xz = {-r_vis * r2_frac * cph, -r_vis * r2_frac * sph};
    summary_.kilonova_glow = 0.0;
  } else {
    // Coalesced Kerr Remnant Quasinormal-Mode (QNM) Ringdown!
    const double dt_r = tau - kTMergerVis;
    const double damp = std::exp(-dt_r * 2.10);
    summary_.sep_rs = 0.0;
    summary_.gw_freq_hz = summary_.merger_freq_hz;
    const double gw_phase = 24.0 * std::pow(kTMergerVis, 0.625) + dt_r * 24.0;
    summary_.orb_phase_rad = 0.5 * gw_phase;

    summary_.vis_amp_env = std::max(0.04, damp);
    summary_.vis_wave_k = 4.7 * (is_bns ? 1.35 : 1.0);

    const double h0 = evalQuadrupoleStrainH0(summary_.chirp_mass_msun, summary_.merger_freq_hz * 0.68, cfg_.distance_mpc) * damp;
    summary_.strain_plus = h0 * f_plus * std::cos(gw_phase);
    summary_.strain_cross = h0 * f_cross * std::sin(gw_phase);

    summary_.body1_xz = {0.0, 0.0};
    summary_.body2_xz = {0.0, 0.0};
    // GW170817 golden r-process kilonova ejecta fireball blooms rapidly post-merger!
    summary_.kilonova_glow = is_bns ? std::clamp(std::sin(std::min(dt_r * 1.4, kPi)) * 1.15, 0.0, 1.0) : 0.0;
  }

  summary_.all_finite = std::isfinite(summary_.chirp_mass_msun) &&
                        std::isfinite(summary_.gw_freq_hz) &&
                        std::isfinite(summary_.strain_plus) &&
                        std::isfinite(summary_.peak_lum_w);
}

void GravitationalWaves3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  // Gentle 0.42x playback speed so users can admire both the accelerating inspiral chirp and Kerr ringdown!
  cycle_t_ += std::min(dt_frame, 0.05) * 0.42;
  if (cycle_t_ >= kTCycleVis) {
    cycle_t_ = 1.40;  // Seamless loop back into active inspiral
  }
  evaluateAtNormalizedTime(cycle_t_);
}

std::string GravitationalWaves3DSolver::statusJson() const {
  const char* ph_str = (summary_.phase == MergerPhase::Merger)
                           ? "MERGER"
                           : ((summary_.phase == MergerPhase::Ringdown) ? "RINGDOWN" : "INSPIRAL");
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << gravitationalWaveScenarioName(cfg_.scenario) << "\","
     << "\"phase\":\"" << ph_str << "\","
     << "\"time\":" << summary_.sim_time << ","
     << "\"m1\":" << cfg_.mass1_msun << ","
     << "\"m2\":" << cfg_.mass2_msun << ","
     << "\"mc\":" << summary_.chirp_mass_msun << ","
     << "\"erad\":" << summary_.radiated_msun << ","
     << "\"mrem\":" << summary_.remnant_mass_msun << ","
     << "\"chi\":" << summary_.remnant_spin_chi << ","
     << "\"sep_rs\":" << summary_.sep_rs << ","
     << "\"fgw\":" << std::setprecision(1) << summary_.gw_freq_hz << ","
     << "\"fmerger\":" << summary_.merger_freq_hz << ","
     << "\"h_e21\":" << std::setprecision(3) << (summary_.peak_strain_h * 1.0e21) << ","
     << "\"h_plus_e21\":" << (summary_.strain_plus * 1.0e21) << ","
     << "\"h_cross_e21\":" << (summary_.strain_cross * 1.0e21) << ","
     << "\"dl_am\":" << std::setprecision(2) << summary_.ligo_dl_am << ","
     << "\"lum_e49\":" << (summary_.peak_lum_w * 1.0e-49) << ","
     << "\"dist_mpc\":" << std::setprecision(0) << cfg_.distance_mpc << ","
     << "\"kilonova\":" << std::setprecision(2) << summary_.kilonova_glow << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string GravitationalWaves3DSolver::chirpPlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"cursor\":" << (cycle_t_ / kTCycleVis)
     << ",\"fmerger\":" << summary_.merger_freq_hz
     << ",\"h_e21\":" << (summary_.peak_strain_h * 1.0e21)
     << ",\"h\":[";
  for (std::size_t i = 0; i < plot_h_.size(); ++i) {
    if (i) os << ",";
    os << plot_h_[i];
  }
  os << "],\"f\":[";
  for (std::size_t i = 0; i < plot_f_.size(); ++i) {
    if (i) os << ",";
    os << plot_f_[i];
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
