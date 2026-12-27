#include "physics/sonoluminescence_cavitation_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kAtmPa = 101325.0;
constexpr double kWaterRho = 998.2;      // kg/m^3
constexpr double kWaterSound = 1481.0;   // m/s
constexpr double kBronzeRho = 7600.0;    // Nickel-Aluminum Bronze (NAB) marine propeller alloy
constexpr double kBronzeSound = 4200.0;  // m/s longitudinal wave speed in NAB bronze
constexpr double kBronzeYieldMPa = 275.0;
}  // namespace

double evalRayleighCollapseTimeSec(double r_max_m, double rho_kgm3, double p_inf_pa) {
  if (r_max_m <= 0.0 || rho_kgm3 <= 0.0 || p_inf_pa <= 0.0) return 0.0;
  return 0.91468 * r_max_m * std::sqrt(rho_kgm3 / p_inf_pa);
}

double evalPlessetChapmanJetVelocity(double standoff_gamma, double delta_p_pa, double rho_kgm3) {
  if (delta_p_pa <= 0.0 || rho_kgm3 <= 0.0) return 0.0;
  const double g = std::clamp(standoff_gamma, 0.55, 3.0);
  // Empirical fit to Plesset-Chapman (1971) & Blake-Gibson boundary-integral jet velocity scaling:
  // Yields authentic 110-175 m/s marine propeller cavitation micro-jets near gamma_s ~ 0.8-1.2!
  const double xi = 9.2 * std::exp(-0.28 * (g - 0.85) * (g - 0.85)) + 2.2 / (g + 0.35);
  return xi * std::sqrt(delta_p_pa / rho_kgm3);
}

double evalWaterHammerStressMPa(double jet_vel_ms, double rho_l, double c_l, double rho_s, double c_s) {
  if (jet_vel_ms <= 0.0) return 0.0;
  const double z_l = rho_l * c_l;
  const double z_s = rho_s * c_s;
  // Acoustic-impedance-matched liquid-solid water-hammer pressure (Pa -> MPa), plus shock-focusing factor ~1.35
  const double p_pa = 1.35 * (z_l * z_s / std::max(z_l + z_s, 1.0)) * jet_vel_ms;
  return p_pa * 1.0e-6;
}

CavitationScenario parseCavitationScenario(const std::string& name) {
  if (name == "propeller_microjet" || name == "microjet") return CavitationScenario::PropellerMicroJet;
  if (name == "pistol_shrimp_snap" || name == "shrimp") return CavitationScenario::PistolShrimpSnap;
  if (name == "ultrasonic_bath" || name == "multibubble") return CavitationScenario::UltrasonicBath;
  return CavitationScenario::StarInAJar;
}

std::string cavitationScenarioName(CavitationScenario s) {
  switch (s) {
    case CavitationScenario::PropellerMicroJet: return "propeller_microjet";
    case CavitationScenario::PistolShrimpSnap:  return "pistol_shrimp_snap";
    case CavitationScenario::UltrasonicBath:    return "ultrasonic_bath";
    case CavitationScenario::StarInAJar:
    default:                                    return "star_in_a_jar";
  }
}

CavitationGas parseCavitationGas(const std::string& name) {
  if (name == "xenon" || name == "xe") return CavitationGas::Xenon;
  if (name == "nitrogen" || name == "air" || name == "n2") return CavitationGas::Nitrogen;
  return CavitationGas::Argon;
}

std::string cavitationGasName(CavitationGas g) {
  switch (g) {
    case CavitationGas::Xenon:    return "xenon";
    case CavitationGas::Nitrogen: return "nitrogen";
    case CavitationGas::Argon:
    default:                      return "argon";
  }
}

SonoluminescenceCavitation3DSolver::SonoluminescenceCavitation3DSolver(const SonoluminescenceConfig& cfg) {
  reset(cfg);
}

void SonoluminescenceCavitation3DSolver::reset(const SonoluminescenceConfig& cfg) {
  cfg_ = cfg;
  cfg_.drive_atm = std::clamp(cfg_.drive_atm, 0.75, 1.65);
  cfg_.freq_khz = std::clamp(cfg_.freq_khz, 15.0, 55.0);
  cfg_.r0_um = std::clamp(cfg_.r0_um, 1.8, 14.0);
  cfg_.standoff_gamma = std::clamp(cfg_.standoff_gamma, 0.60, 2.50);
  cfg_.water_temp_c = std::clamp(cfg_.water_temp_c, 4.0, 65.0);
  cfg_.playback_speed = std::clamp(cfg_.playback_speed, 0.15, 3.0);

  summary_ = SonoluminescenceSummary{};
  summary_.bronze_yield_mpa = kBronzeYieldMPa;
  integrateAcousticCycle();

  // Start showcase RIGHT AT the iconic collapse-flash / micro-jet piercing moment so frame 0 is pure drama!
  if (cfg_.scenario == CavitationScenario::PropellerMicroJet) {
    summary_.cycle_phase = std::fmod(collapse_phase_ - 0.018 + 1.0, 1.0);
    summary_.pit_count = 3;
    summary_.pit_depth_um = std::max(0.0, (summary_.water_hammer_mpa - kBronzeYieldMPa) * 0.14);
  } else {
    summary_.cycle_phase = std::fmod(collapse_phase_ + 0.004, 1.0);
  }
  last_phase_ = summary_.cycle_phase;
  syncCurrentPhaseState();
}

void SonoluminescenceCavitation3DSolver::updateLiveControls(const SonoluminescenceConfig& cfg) {
  const bool need_reint =
      (cfg.scenario != cfg_.scenario) ||
      (cfg.gas != cfg_.gas) ||
      (std::abs(cfg.drive_atm - cfg_.drive_atm) > 0.005) ||
      (std::abs(cfg.freq_khz - cfg_.freq_khz) > 0.1) ||
      (std::abs(cfg.r0_um - cfg_.r0_um) > 0.05) ||
      (std::abs(cfg.standoff_gamma - cfg_.standoff_gamma) > 0.01) ||
      (std::abs(cfg.water_temp_c - cfg_.water_temp_c) > 0.5);
  cfg_.playback_speed = std::clamp(cfg.playback_speed, 0.15, 3.0);
  if (need_reint) {
    const double keep_phase = summary_.cycle_phase;
    const int keep_pits = summary_.pit_count;
    const double keep_depth = summary_.pit_depth_um;
    reset(cfg);
    if (cfg.scenario == cfg_.scenario) {
      summary_.cycle_phase = keep_phase;
      if (cfg_.scenario == CavitationScenario::PropellerMicroJet) {
        summary_.pit_count = keep_pits;
        summary_.pit_depth_um = keep_depth;
      }
      syncCurrentPhaseState();
    }
  }
}

void SonoluminescenceCavitation3DSolver::triggerCollapsePulse() {
  // Snap playback just before peak implosion so the user immediately witnesses the violent collapse & flash!
  summary_.cycle_phase = std::fmod(collapse_phase_ - 0.065 + 1.0, 1.0);
  last_phase_ = summary_.cycle_phase;
  syncCurrentPhaseState();
}

void SonoluminescenceCavitation3DSolver::integrateAcousticCycle() {
  // Real SI physical parameters of degassed water at cfg_.water_temp_c
  const double T0 = 273.15 + cfg_.water_temp_c;
  const double p_vap = 610.94 * std::exp(17.625 * cfg_.water_temp_c / (cfg_.water_temp_c + 243.04));
  const double sigma = 0.0756 - 0.000148 * cfg_.water_temp_c;  // Water surface tension (N/m)
  const double mu = 0.00179 * std::exp(-0.028 * cfg_.water_temp_c);  // Dynamic viscosity (Pa*s)
  const double R0 = cfg_.r0_um * 1.0e-6;
  const double P0 = kAtmPa;
  const double Pa = cfg_.drive_atm * kAtmPa;
  const double omega = 2.0 * kPi * (cfg_.freq_khz * 1000.0);
  const double T_period = 1.0 / (cfg_.freq_khz * 1000.0);

  // Noble gas vs diatomic polytropic properties + Van der Waals hard-core excluded radius h = R0 / b_vdw
  double gamma_ad = 1.667;
  double b_vdw = 8.86;
  double gas_heat_factor = 1.0;
  if (cfg_.gas == CavitationGas::Xenon) {
    gamma_ad = 1.667;
    b_vdw = 8.40;
    gas_heat_factor = 1.24;  // Lower thermal conductivity traps more heat -> brighter SBSL!
  } else if (cfg_.gas == CavitationGas::Nitrogen) {
    gamma_ad = 1.40;
    b_vdw = 8.54;
    gas_heat_factor = 0.72;  // Diatomic rotational/vibrational + endothermic N2/O2 dissociation cools core!
  }

  // Scenario-specific acoustic forcing overrides for physical realism
  double eff_Pa = Pa;
  if (cfg_.scenario == CavitationScenario::PistolShrimpSnap) {
    eff_Pa = std::max(Pa, 1.42 * kAtmPa);
  }

  const double h_core = R0 / b_vdw;
  const double h3 = h_core * h_core * h_core;
  const double R0_3 = R0 * R0 * R0;
  const double Pg0 = P0 + (2.0 * sigma / R0) - p_vap;

  // Keller-Miksis acceleration function a(R, Rdot, t)
  auto evalKellerMiksis = [&](double R, double Rd, double t, double& out_T_core, double& out_Pg) -> double {
    const double R_safe = std::max(R, h_core * 1.045);
    const double R3 = R_safe * R_safe * R_safe;
    const double vol_ratio = std::max((R0_3 - h3) / std::max(R3 - h3, 1.0e-28), 1.0e-4);

    // Smooth Pe-dependent effective polytropic exponent: isothermal (~1.05) when expanding slowly -> adiabatic (gamma) at collapse!
    const double collapse_speed = std::abs(Rd);
    const double ad_blend = std::clamp((collapse_speed - 8.0) / 55.0, 0.0, 1.0);
    const double kappa = 1.04 + (gamma_ad - 1.04) * ad_blend;
    const double Pg_raw = Pg0 * std::pow(vol_ratio, kappa);
    const double Pg = std::min(Pg_raw, 3.5e9);  // Softened physical Van der Waals shock-radiated peak pressure ceiling!

    // Core temperature with Van der Waals compression + endothermic water-vapor safety valve above 10,000 K
    const double T_raw = T0 * std::pow(vol_ratio, std::max(kappa - 1.0, 0.02)) * gas_heat_factor;
    const double vapor_damp = 1.0 + 0.018 * (p_vap / 2338.0);
    double T_eff = T0 + (T_raw - T0) / vapor_damp;
    if (T_eff > 9500.0) {
      // Endothermic H2O/gas ionization & dissociation softens unbounded temperature spikes cleanly into 12k-28k K!
      T_eff = 9500.0 + 18500.0 * std::tanh((T_eff - 9500.0) / 28000.0);
    }
    if (cfg_.scenario == CavitationScenario::PistolShrimpSnap) {
      // Shrimpoluminescence peaks around 4,500-5,500 K (Lohse et al. Nature 2001!)
      T_eff = std::min(T_eff, 5400.0);
    }
    out_T_core = T_eff;
    out_Pg = Pg;

    // Liquid pressure at bubble wall p_B and time derivative d(p_B - P_ac)/dt
    const double p_ac = -eff_Pa * std::sin(omega * t);  // Negative in first half-cycle -> expands bubble first!
    const double dp_ac_dt = -eff_Pa * omega * std::cos(omega * t);
    const double p_wall = Pg + p_vap - (2.0 * sigma / R_safe) - (4.0 * mu * Rd / R_safe);
    const double dPg_dt = -3.0 * kappa * Pg * (R_safe * R_safe * Rd) / std::max(R3 - h3, 1.0e-28);
    const double dp_wall_dt = dPg_dt + (2.0 * sigma * Rd) / (R_safe * R_safe);

    const double mach = std::clamp(Rd / kWaterSound, -0.78, 0.78);
    const double lhs_coeff = std::max((1.0 - mach) * R_safe, 0.15 * R_safe);
    const double rhs =
        (1.0 + mach) * (p_wall - P0 - p_ac) / kWaterRho +
        (R_safe / (kWaterRho * kWaterSound)) * (dp_wall_dt - dp_ac_dt) -
        1.5 * (1.0 - mach / 3.0) * Rd * Rd;
    return rhs / lhs_coeff;
  };

  // Run 2 full cycles (cycle 1 warms into periodic attractor; cycle 2 records the crisp 256-bin waveform!)
  double R = R0;
  double Rd = 0.0;
  double t = 0.0;

  // Dense trace storage for cycle 2
  std::vector<double> tr_ph, tr_r, tr_rd, tr_T, tr_P;
  tr_ph.reserve(4096);
  tr_r.reserve(4096);
  tr_rd.reserve(4096);
  tr_T.reserve(4096);
  tr_P.reserve(4096);

  double r_max = R0, r_min = R0, max_T = T0, max_abs_rd = 0.0;
  double min_r_phase = 0.62;
  bool finite = true;

  const double t_end = 2.0 * T_period;
  int guard = 0;
  while (t < t_end && guard < 24000) {
    ++guard;
    // Adaptive timestep shrinks down to ~15 ps near violent collapse & rebounds for rock-solid RK4 accuracy!
    const double r_frac = std::clamp(R / R0, 0.06, 12.0);
    const double dt_dyn = 0.09 * R / std::max(std::abs(Rd), 1.0);
    double dt = std::min((T_period / 820.0) * std::min(1.0, r_frac * 0.85), dt_dyn);
    dt = std::clamp(dt, T_period * 4.0e-7, T_period / 460.0);
    if (t + dt > t_end) dt = t_end - t;

    double T_c = T0, Pg_c = Pg0;
    const double k1_r = Rd;
    const double k1_v = evalKellerMiksis(R, Rd, t, T_c, Pg_c);

    double T_tmp = T0, P_tmp = Pg0;
    const double r2 = std::max(R + 0.5 * dt * k1_r, h_core * 1.045);
    const double v2 = Rd + 0.5 * dt * k1_v;
    const double k2_r = v2;
    const double k2_v = evalKellerMiksis(r2, v2, t + 0.5 * dt, T_tmp, P_tmp);

    const double r3 = std::max(R + 0.5 * dt * k2_r, h_core * 1.045);
    const double v3 = Rd + 0.5 * dt * k2_v;
    const double k3_r = v3;
    const double k3_v = evalKellerMiksis(r3, v3, t + 0.5 * dt, T_tmp, P_tmp);

    const double r4 = std::max(R + dt * k3_r, h_core * 1.045);
    const double v4 = Rd + dt * k3_v;
    const double k4_r = v4;
    const double k4_v = evalKellerMiksis(r4, v4, t + dt, T_tmp, P_tmp);

    R += (dt / 6.0) * (k1_r + 2.0 * k2_r + 2.0 * k3_r + k4_r);
    Rd += (dt / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v);
    if (R <= h_core * 1.05) {
      R = h_core * 1.05;
      if (Rd < 0.0) Rd = -0.35 * Rd;  // Elastic hard-core bounce safety floor
    }
    Rd = std::clamp(Rd, -4200.0, 4200.0);
    t += dt;

    if (!std::isfinite(R) || !std::isfinite(Rd) || !std::isfinite(T_c)) {
      finite = false;
      R = R0; Rd = 0.0;
      break;
    }

    if (t >= T_period) {
      const double ph = std::clamp((t - T_period) / T_period, 0.0, 1.0);
      tr_ph.push_back(ph);
      tr_r.push_back(R);
      tr_rd.push_back(Rd);
      tr_T.push_back(T_c);
      tr_P.push_back(Pg_c);
      if (R > r_max) r_max = R;
      if (R < r_min) { r_min = R; min_r_phase = ph; }
      if (T_c > max_T) max_T = T_c;
      if (std::abs(Rd) > max_abs_rd) max_abs_rd = std::abs(Rd);
    }
  }

  collapse_phase_ = min_r_phase;

  // Resample dense adaptive Keller-Miksis trace onto 256 uniform cycle bins (preserving exact collapse spike peak!)
  waveform_.assign(kWaveSamples, KellerMiksisSample{});
  std::size_t cursor = 0;
  for (int i = 0; i < kWaveSamples; ++i) {
    const double ph = static_cast<double>(i) / static_cast<double>(kWaveSamples);
    while (cursor + 1 < tr_ph.size() && tr_ph[cursor + 1] < ph) ++cursor;

    // Look inside the narrow bin [ph, ph + dph] to capture the true sub-nanosecond peak temperature!
    const double ph_next = static_cast<double>(i + 1) / static_cast<double>(kWaveSamples);
    double r_bin = (cursor < tr_r.size()) ? tr_r[cursor] : R0;
    double rd_bin = (cursor < tr_rd.size()) ? tr_rd[cursor] : 0.0;
    double T_bin = (cursor < tr_T.size()) ? tr_T[cursor] : T0;
    double P_bin = (cursor < tr_P.size()) ? tr_P[cursor] : P0;
    for (std::size_t j = cursor; j < tr_ph.size() && tr_ph[j] <= ph_next; ++j) {
      if (tr_T[j] > T_bin) {
        T_bin = tr_T[j];
        r_bin = tr_r[j];
        rd_bin = tr_rd[j];
        P_bin = tr_P[j];
      }
    }

    // Optical thermal Bremsstrahlung flash intensity (blinding above ~4,000 K; scaled smoothly around collapse phase!)
    const double dp_coll = std::fmod(ph - collapse_phase_ + 1.0, 1.0);
    const double T_lum = std::clamp((T_bin - 3200.0) / 14000.0, 0.0, 1.0);
    // Slight visual persistence (~0.025 phase afterglow) so the picosecond flash is clearly legible at 60 FPS!
    const double peak_lum_scale = std::clamp((max_T - 3500.0) / 13500.0, 0.0, 1.0);
    const double afterglow = peak_lum_scale * std::exp(-dp_coll * 34.0) * (dp_coll < 0.25 ? 1.0 : 0.0);
    const double flash = std::clamp(std::max(T_lum, afterglow), 0.0, 1.0);

    // Expanding spherical acoustic shockwave emitted right at collapse_phase_!
    const double shock_r = (dp_coll < 0.34 && peak_lum_scale > 0.12) ? (dp_coll / 0.34) : 0.0;

    waveform_[i] = KellerMiksisSample{
        ph,
        r_bin / R0,
        r_bin * 1.0e6,
        rd_bin,
        T_bin,
        P_bin / kAtmPa,
        flash,
        shock_r,
    };
  }

  // Analytical Rayleigh collapse time & Plesset-Chapman asymmetric micro-jet metrics
  summary_.r_max_um = r_max * 1.0e6;
  summary_.r_min_um = r_min * 1.0e6;
  summary_.compression_ratio = r_max / std::max(r_min, 1.0e-9);
  summary_.peak_temp_k = max_T;
  summary_.peak_collapse_mach = max_abs_rd / kWaterSound;
  summary_.rayleigh_time_us = evalRayleighCollapseTimeSec(r_max, kWaterRho, P0 + eff_Pa * 0.5) * 1.0e6;
  summary_.flash_width_ps = std::clamp(260.0 / std::max(summary_.peak_collapse_mach, 0.35), 35.0, 450.0);

  // Micro-jet speed scales with driving pressure difference & standoff parameter gamma_s!
  const double dP_jet = std::max(P0 + eff_Pa - p_vap, 0.5 * kAtmPa);
  summary_.microjet_vel_ms = evalPlessetChapmanJetVelocity(cfg_.standoff_gamma, dP_jet, kWaterRho);
  summary_.water_hammer_mpa = evalWaterHammerStressMPa(
      summary_.microjet_vel_ms, kWaterRho, kWaterSound, kBronzeRho, kBronzeSound);

  // Radiated acoustic shock sound pressure level (dB re 1 uPa @ 1 cm)
  const double p_shock_pa = std::max(100.0, kWaterRho * kWaterSound * max_abs_rd * (r_min / 0.01) * 4.5);
  summary_.shock_db = std::clamp(20.0 * std::log10(p_shock_pa / 1.0e-6) +
                                     (cfg_.scenario == CavitationScenario::PistolShrimpSnap ? 24.0 : 12.0),
                                 120.0, 224.0);
  summary_.all_finite = finite;
}

KellerMiksisSample SonoluminescenceCavitation3DSolver::sampleAtPhase(double phase01) const {
  if (waveform_.empty()) return KellerMiksisSample{};
  double p = std::fmod(phase01, 1.0);
  if (p < 0.0) p += 1.0;
  const double fidx = p * static_cast<double>(waveform_.size());
  const int i0 = static_cast<int>(std::floor(fidx)) % static_cast<int>(waveform_.size());
  const int i1 = (i0 + 1) % static_cast<int>(waveform_.size());
  const double a = fidx - std::floor(fidx);
  const auto& s0 = waveform_[i0];
  const auto& s1 = waveform_[i1];
  KellerMiksisSample out{};
  out.phase = p;
  out.r_norm = s0.r_norm + a * (s1.r_norm - s0.r_norm);
  out.r_um = s0.r_um + a * (s1.r_um - s0.r_um);
  out.rdot_ms = s0.rdot_ms + a * (s1.rdot_ms - s0.rdot_ms);
  out.temp_k = s0.temp_k + a * (s1.temp_k - s0.temp_k);
  out.pressure_atm = s0.pressure_atm + a * (s1.pressure_atm - s0.pressure_atm);
  out.flash_lum = std::max(s0.flash_lum, s1.flash_lum) * (1.0 - 0.15 * a) + s1.flash_lum * 0.15 * a;
  out.shock_r = (s1.shock_r >= s0.shock_r) ? (s0.shock_r + a * (s1.shock_r - s0.shock_r)) : s1.shock_r;
  return out;
}

void SonoluminescenceCavitation3DSolver::syncCurrentPhaseState() {
  const auto s = sampleAtPhase(summary_.cycle_phase);
  summary_.current_r_um = s.r_um;
  summary_.current_rdot_ms = s.rdot_ms;
  summary_.current_temp_k = s.temp_k;
  summary_.current_flash = s.flash_lum;
  summary_.current_shock_r = s.shock_r;
}

void SonoluminescenceCavitation3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.05);
  summary_.sim_time += dt;

  // Adaptive slow-motion time-warp: slows down 3.5x right around the dramatic picosecond collapse & flash!
  const double dist_coll = std::abs(std::fmod(summary_.cycle_phase - collapse_phase_ + 1.5, 1.0) - 0.5);
  const double slow_warp = 0.28 + 0.72 * std::clamp(dist_coll / 0.10, 0.0, 1.0);
  const double dph = dt * 0.24 * cfg_.playback_speed * slow_warp;
  const double prev = summary_.cycle_phase;
  summary_.cycle_phase = std::fmod(summary_.cycle_phase + dph, 1.0);

  // Detect each crossing of collapse_phase_ -> accumulate plastic cavitation pitting on bronze propeller blade!
  const bool crossed = (prev < collapse_phase_ && summary_.cycle_phase >= collapse_phase_) ||
                       (prev > summary_.cycle_phase && (collapse_phase_ >= prev || collapse_phase_ <= summary_.cycle_phase));
  if (crossed && cfg_.scenario == CavitationScenario::PropellerMicroJet &&
      summary_.water_hammer_mpa > kBronzeYieldMPa) {
    ++summary_.pit_count;
    const double excess = summary_.water_hammer_mpa - kBronzeYieldMPa;
    summary_.pit_depth_um = std::min(850.0, summary_.pit_depth_um + excess * 0.055);
  }
  last_phase_ = prev;
  syncCurrentPhaseState();
}

std::string SonoluminescenceCavitation3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << cavitationScenarioName(cfg_.scenario) << "\","
     << "\"gas\":\"" << cavitationGasName(cfg_.gas) << "\","
     << "\"phase\":" << summary_.cycle_phase << ","
     << "\"r_um\":" << summary_.current_r_um << ","
     << "\"r_max_um\":" << summary_.r_max_um << ","
     << "\"r_min_um\":" << summary_.r_min_um << ","
     << "\"comp_ratio\":" << summary_.compression_ratio << ","
     << "\"temp_k\":" << summary_.current_temp_k << ","
     << "\"peak_temp_k\":" << summary_.peak_temp_k << ","
     << "\"mach\":" << summary_.peak_collapse_mach << ","
     << "\"rayleigh_us\":" << summary_.rayleigh_time_us << ","
     << "\"fwhm_ps\":" << summary_.flash_width_ps << ","
     << "\"flash\":" << summary_.current_flash << ","
     << "\"jet_ms\":" << summary_.microjet_vel_ms << ","
     << "\"hammer_mpa\":" << summary_.water_hammer_mpa << ","
     << "\"yield_mpa\":" << summary_.bronze_yield_mpa << ","
     << "\"pit_um\":" << summary_.pit_depth_um << ","
     << "\"pits\":" << summary_.pit_count << ","
     << "\"shock_db\":" << summary_.shock_db << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string SonoluminescenceCavitation3DSolver::waveformPlotJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"phase\":" << summary_.cycle_phase
     << ",\"coll_ph\":" << collapse_phase_
     << ",\"r_max\":" << summary_.r_max_um
     << ",\"peak_t\":" << summary_.peak_temp_k
     << ",\"pts\":[";
  const int n_out = 64;
  for (int i = 0; i < n_out; ++i) {
    const double ph = static_cast<double>(i) / static_cast<double>(n_out - 1);
    const auto s = sampleAtPhase(ph);
    if (i) os << ",";
    os << "[" << (s.r_um / std::max(summary_.r_max_um, 1.0))
       << "," << std::clamp(s.temp_k / std::max(summary_.peak_temp_k, 1000.0), 0.0, 1.0)
       << "," << s.flash_lum << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
