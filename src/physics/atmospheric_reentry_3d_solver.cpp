#include "physics/atmospheric_reentry_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kSigmaSB = 5.670374419e-8;  // Stefan-Boltzmann constant W/(m^2 K^4)

double evalAtmoDensity(double alt_km, bool mars_co2) {
  const double h = std::clamp(alt_km, 15.0, 120.0);
  return mars_co2 ? (0.020 * std::exp(-h / 10.8)) : (1.225 * std::exp(-h / 7.25));
}

std::array<float, 3> plasmaTempColor(double temp_k, bool mars_co2, bool is_spark) {
  if (is_spark) {
    // Incandescent pyrolyzed PICA carbon ember streak (white-gold -> fiery orange -> crimson)
    const float u = static_cast<float>(std::clamp((temp_k - 1400.0) / 2200.0, 0.0, 1.0));
    return {1.0f, 0.35f + 0.58f * u, 0.08f + 0.55f * u * u};
  }
  const float u = static_cast<float>(std::clamp((temp_k - 2800.0) / 8500.0, 0.0, 1.0));
  if (mars_co2) {
    // Ionized Martian CO2 shock plasma: deep ruby -> electric magenta-rose -> blinding pink-white!
    return {0.85f + 0.15f * u, 0.14f + 0.62f * u * u, 0.42f + 0.54f * u};
  }
  // Earth N2/O2 hypersonic plasma: fiery amber-crimson -> blazing gold-orange -> ionized violet-white!
  if (u < 0.45f) {
    const float t = u / 0.45f;
    return {0.95f, 0.24f + 0.44f * t, 0.08f + 0.18f * t};
  }
  const float t = (u - 0.45f) / 0.55f;
  return {0.95f - 0.12f * t, 0.68f + 0.28f * t, 0.26f + 0.74f * t};
}
}  // namespace

double evalBilligStandoffRatio(double mach) {
  const double m = std::max(1.25, mach);
  return 0.143 * std::exp(3.24 / (m * m));
}

double evalSuttonGravesHeatFluxMW(double rho_kg_m3, double nose_r_m, double v_ms, bool mars_co2) {
  const double k_sg = mars_co2 ? 1.898e-4 : 1.7415e-4;
  const double rn = std::max(0.25, nose_r_m);
  const double rho = std::max(1.0e-12, rho_kg_m3);
  return k_sg * std::sqrt(rho / rn) * (v_ms * v_ms * v_ms) * 1.0e-6;
}

double evalPlasmaCutoffFreqGHz(double n_e_m3) {
  return 8.98e-9 * std::sqrt(std::max(0.0, n_e_m3));
}

ReentryScenario parseReentryScenario(const std::string& name) {
  if (name == "crew_dragon_leo" || name == "dragon") return ReentryScenario::CrewDragonLeo;
  if (name == "mars_perseverance_edl" || name == "mars") return ReentryScenario::MarsPerseveranceEdl;
  if (name == "high_alt_entry_clear" || name == "clear") return ReentryScenario::HighAltEntryClear;
  return ReentryScenario::ApolloLunarReturn;
}

std::string reentryScenarioName(ReentryScenario s) {
  switch (s) {
    case ReentryScenario::ApolloLunarReturn: return "apollo_lunar_return";
    case ReentryScenario::CrewDragonLeo: return "crew_dragon_leo";
    case ReentryScenario::MarsPerseveranceEdl: return "mars_perseverance_edl";
    case ReentryScenario::HighAltEntryClear: return "high_alt_entry_clear";
  }
  return "apollo_lunar_return";
}

AtmosphericReentry3DSolver::AtmosphericReentry3DSolver(const ReentryConfig& cfg) {
  reset(cfg);
}

void AtmosphericReentry3DSolver::reset(const ReentryConfig& cfg) {
  cfg_ = cfg;
  cfg_.velocity_kms = std::clamp(cfg_.velocity_kms, 2.5, 13.0);
  cfg_.altitude_km = std::clamp(cfg_.altitude_km, 25.0, 100.0);
  cfg_.aoa_deg = std::clamp(cfg_.aoa_deg, 0.0, 45.0);
  cfg_.nose_radius_m = std::clamp(cfg_.nose_radius_m, 1.8, 6.5);
  if (cfg_.scenario == ReentryScenario::MarsPerseveranceEdl) cfg_.mars_co2 = true;

  summary_ = ReentrySummary{};
  parts_.clear();
  parts_.reserve(kStreamParticles);
  for (int i = 0; i < kStreamParticles; ++i) {
    // Deterministic quasi-random Fibonacci distribution around the stagnation cap & wake!
    const double fi = static_cast<double>(i);
    Particle p{};
    p.s = std::fmod(fi * 0.61803398875, 1.0);
    p.phi = std::fmod(fi * 2.3999632297, 2.0 * kPi);
    p.r_off = 0.05 + 0.34 * std::fmod(fi * 0.38196601125, 1.0);
    p.speed = 0.65 + 0.70 * std::fmod(fi * 0.7548776662, 1.0);
    p.is_spark = (i % 4 == 0);
    parts_.push_back(p);
  }
  computeAerothermodynamics();
  rebuildStreaks();
}

void AtmosphericReentry3DSolver::updateLiveControls(const ReentryConfig& cfg) {
  cfg_.velocity_kms = std::clamp(cfg.velocity_kms, 2.5, 13.0);
  cfg_.altitude_km = std::clamp(cfg.altitude_km, 25.0, 100.0);
  cfg_.aoa_deg = std::clamp(cfg.aoa_deg, 0.0, 45.0);
  cfg_.nose_radius_m = std::clamp(cfg.nose_radius_m, 1.8, 6.5);
  cfg_.mars_co2 = cfg.mars_co2;
  computeAerothermodynamics();
  rebuildStreaks();
}

void AtmosphericReentry3DSolver::computeAerothermodynamics() {
  const double v_ms = cfg_.velocity_kms * 1000.0;
  const double rho = evalAtmoDensity(cfg_.altitude_km, cfg_.mars_co2);
  const double a_snd = cfg_.mars_co2 ? 225.0 : 305.0;
  const double mach = v_ms / a_snd;

  const double standoff = evalBilligStandoffRatio(mach) * cfg_.nose_radius_m;
  const double q_conv = evalSuttonGravesHeatFluxMW(rho, cfg_.nose_radius_m, v_ms, cfg_.mars_co2);
  // Tauber-Sutton radiative heating activates strongly above ~9.0 km/s (Apollo lunar return!)
  const double v_excess = std::max(0.0, cfg_.velocity_kms - 8.2);
  const double q_rad = (cfg_.mars_co2 ? 0.12 : 0.38) * std::pow(rho / 4.0e-4, 1.15) *
                       std::pow(cfg_.nose_radius_m / 4.5, 0.5) * std::pow(v_excess, 3.2);
  const double q_tot = q_conv + q_rad;

  // Real-gas dissociated air / CO2 stagnation shock temperature
  const double t_shock = 240.0 + 960.0 * cfg_.velocity_kms * (1.0 + 0.025 * std::max(0.0, cfg_.velocity_kms - 7.0));
  // Radiative-equilibrium PICA/AVCOAT heat-shield surface temperature (emissivity eps = 0.85)
  const double t_shield = std::clamp(std::pow((q_tot * 1.0e6) / (0.85 * kSigmaSB), 0.25), 320.0, 3450.0);
  // Pyrolytic char ablation recession rate (mm/s) above 1,500 K PICA pyrolysis onset
  const double abl_mm_s = std::max(0.0, (q_tot - 0.18) * 0.42);
  // Aerodynamic deceleration (C_D ~ 1.35, ballistic beta ~ 380 kg/m^2)
  const double decel_g = (0.5 * rho * v_ms * v_ms) / (380.0 * 9.80665);

  // Calibrated Saha electron number density in air/CO2 shock layer -> plasma cutoff frequency f_p (GHz)!
  const double n_tot = rho / 4.8e-26;
  constexpr double kIonEv = 9.26;
  constexpr double kEvOverKb = 11604.518;
  const double alpha = std::clamp(
      std::sqrt((1.2e22 / std::max(1.0e15, n_tot)) * std::exp(-kIonEv * kEvOverKb / std::max(400.0, t_shock))),
      0.0, 0.25);
  const double n_e = alpha * n_tot;
  const double fp_ghz = evalPlasmaCutoffFreqGHz(n_e);

  summary_.mach_number = mach;
  summary_.density_kg_m3 = rho;
  summary_.standoff_m = standoff;
  summary_.q_conv_mw_m2 = q_conv;
  summary_.q_rad_mw_m2 = q_rad;
  summary_.q_total_mw_m2 = q_tot;
  summary_.t_shock_k = t_shock;
  summary_.t_shield_k = t_shield;
  summary_.ablation_mm_s = abl_mm_s;
  summary_.decel_g = decel_g;
  summary_.electron_density_m3 = n_e;
  summary_.plasma_freq_ghz = fp_ghz;
  summary_.s_band_blackout = (fp_ghz > 2.2);
  summary_.ka_band_blackout = (fp_ghz > 32.0);
  summary_.all_finite = std::isfinite(q_tot) && std::isfinite(fp_ghz) && std::isfinite(standoff);
}

void AtmosphericReentry3DSolver::rebuildStreaks() {
  streaks_.clear();
  streaks_.reserve(parts_.size());

  // Capsule faces -X (into oncoming hypersonic wind flowing from -X toward +X wake!)
  // Heat shield nose sits at x = -0.82; trailing ionized plasma wake sweeps cleanly out to x = +3.2!
  const double intensity = std::clamp((summary_.t_shock_k - 2200.0) / 8000.0, 0.12, 1.15);
  const double aoa_rad = cfg_.aoa_deg * (kPi / 180.0);

  auto evalStreamPos = [&](const Particle& p, double s_val) -> std::array<float, 3> {
    const double s = std::clamp(s_val, 0.0, 1.0);
    // Curved axisymmetric Billig shock-sheath streamline wrapping around blunt nose and fanning into turbulent wake!
    const double x = -1.06 + 4.35 * s * s + 0.55 * s;
    const double r_base = 0.22 + 0.92 * std::pow(s, 0.42) + p.r_off * (0.45 + 1.35 * s);
    // Subtle vortex swirl & turbulence in far wake
    const double swirl = p.phi + 0.38 * s * (p.is_spark ? -1.0 : 1.0);
    const double y_wake_lift = std::sin(aoa_rad) * 0.72 * s * s;
    const double y = r_base * std::cos(swirl) + y_wake_lift;
    const double z = r_base * std::sin(swirl);
    return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
  };

  for (const auto& p : parts_) {
    const double len_s = p.is_spark ? 0.075 : 0.115;
    const auto head = evalStreamPos(p, p.s);
    const auto tail = evalStreamPos(p, std::max(0.0, p.s - len_s));
    const double local_temp = summary_.t_shock_k * (1.0 - 0.62 * p.s);
    auto rgb = plasmaTempColor(local_temp, cfg_.mars_co2, p.is_spark);
    const float fade = static_cast<float>(intensity * (1.0 - 0.58 * p.s));
    rgb[0] *= fade;
    rgb[1] *= fade;
    rgb[2] *= fade;
    const float rad = p.is_spark ? 0.015f : 0.024f;
    streaks_.push_back({head, tail, rgb, rad});
  }
}

void AtmosphericReentry3DSolver::step(double dt_frame) {
  const double dt = std::clamp(dt_frame, 1.0e-4, 0.04);
  summary_.sim_time += dt;
  const double v_scale = std::clamp(cfg_.velocity_kms / 8.0, 0.4, 1.8);
  for (auto& p : parts_) {
    p.s += dt * 0.95 * p.speed * v_scale;
    if (p.s > 1.0) p.s -= 1.0;
  }
  rebuildStreaks();
}

std::string AtmosphericReentry3DSolver::statusJson() const {
  char buf[1024];
  std::snprintf(
      buf, sizeof(buf),
      "{\"scenario\":\"%s\",\"sim_time\":%.2f,\"mach\":%.1f,\"v_kms\":%.1f,\"alt_km\":%.1f,"
      "\"aoa\":%.1f,\"standoff_m\":%.3f,\"q_conv\":%.2f,\"q_rad\":%.2f,\"q_tot\":%.2f,"
      "\"t_shock\":%.0f,\"t_shield\":%.0f,\"ablation\":%.2f,\"decel_g\":%.1f,"
      "\"fp_ghz\":%.2f,\"s_blk\":%s,\"ka_blk\":%s,\"mars\":%s,\"all_finite\":%s}",
      reentryScenarioName(cfg_.scenario).c_str(),
      summary_.sim_time, summary_.mach_number, cfg_.velocity_kms, cfg_.altitude_km,
      cfg_.aoa_deg, summary_.standoff_m, summary_.q_conv_mw_m2, summary_.q_rad_mw_m2,
      summary_.q_total_mw_m2, summary_.t_shock_k, summary_.t_shield_k,
      summary_.ablation_mm_s, summary_.decel_g, summary_.plasma_freq_ghz,
      summary_.s_band_blackout ? "true" : "false",
      summary_.ka_band_blackout ? "true" : "false",
      cfg_.mars_co2 ? "true" : "false",
      summary_.all_finite ? "true" : "false");
  return std::string(buf);
}

std::string AtmosphericReentry3DSolver::corridorPlotJson() const {
  // Altitude (30..95 km) vs Sutton-Graves heat flux & Saha plasma cutoff frequency f_p (GHz)!
  std::ostringstream os;
  os << "{\"cur_alt\":" << cfg_.altitude_km << ",\"cur_fp\":" << summary_.plasma_freq_ghz << ",\"pts\":[";
  constexpr int kN = 32;
  const double v_ms = cfg_.velocity_kms * 1000.0;
  const double t_shock = summary_.t_shock_k;
  for (int i = 0; i <= kN; ++i) {
    const double alt = 28.0 + 70.0 * (static_cast<double>(i) / static_cast<double>(kN));
    const double rho = evalAtmoDensity(alt, cfg_.mars_co2);
    const double q = evalSuttonGravesHeatFluxMW(rho, cfg_.nose_radius_m, v_ms, cfg_.mars_co2);
    const double n_tot = rho / 4.8e-26;
    const double alpha = std::clamp(
        std::sqrt((1.2e22 / std::max(1.0e15, n_tot)) * std::exp(-9.26 * 11604.518 / std::max(400.0, t_shock))),
        0.0, 0.25);
    const double fp = evalPlasmaCutoffFreqGHz(alpha * n_tot);
    if (i > 0) os << ",";
    os << "{\"alt\":" << alt << ",\"q\":" << q << ",\"fp\":" << fp << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
