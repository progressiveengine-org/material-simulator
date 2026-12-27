#include "physics/tokamak_plasma_fusion_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMu0 = 4.0e-7 * kPi;
constexpr double kFusionEnergyDT_J = 17.589e6 * 1.602176634e-19;  // 17.59 MeV per D-T fusion reaction!
}  // namespace

// Exact Bosch & Hale (1992, Nuclear Fusion 32, 611) D(T,n)4He reactivity parameterization in m^3/s!
double evalBoschHaleDTReactivity(double temp_kev) {
  if (temp_kev <= 0.2) return 0.0;
  const double T = std::clamp(temp_kev, 0.2, 100.0);
  const double BG = 34.3827;
  const double mrc2 = 1124656.0;
  const double C1 = 1.17302e-9;
  const double C2 = 1.51361e-2;
  const double C3 = 7.51886e-2;
  const double C4 = 4.60643e-3;
  const double C5 = 1.35000e-2;
  const double C6 = -1.06750e-4;
  const double C7 = 1.36600e-5;

  const double num = T * (C2 + T * (C4 + T * C6));
  const double den = 1.0 + T * (C3 + T * (C5 + T * C7));
  const double theta = T / std::max(1.0 - num / std::max(den, 1.0e-9), 1.0e-4);
  const double xi = std::cbrt((BG * BG) / (4.0 * theta));
  // Result in cm^3/s -> multiply by 1e-6 for SI m^3/s!
  const double sv_cm3s = C1 * theta * std::sqrt(xi / (mrc2 * T * T * T)) * std::exp(-3.0 * xi);
  return std::max(0.0, sv_cm3s * 1.0e-6);
}

void evalMillerFluxSurface(
    double R0, double a, double kappa, double delta, double rho, double theta, double& out_R, double& out_Z) {
  const double r = a * rho;
  // Shafranov outward radial shift of inner magnetic axis!
  const double shafranov = 0.08 * a * (1.0 - rho * rho);
  out_R = R0 + shafranov + r * std::cos(theta + delta * std::sin(theta));
  out_Z = kappa * r * std::sin(theta);
}

TokamakScenario parseTokamakScenario(const std::string& name) {
  if (name == "sparc_hts_12t" || name == "sparc") return TokamakScenario::SparcHts12T;
  if (name == "elm_edge_burst" || name == "elm") return TokamakScenario::ElmEdgeBurst;
  if (name == "kink_disruption" || name == "disruption") return TokamakScenario::KinkDisruption;
  return TokamakScenario::IterQ10Burning;
}

std::string tokamakScenarioName(TokamakScenario s) {
  switch (s) {
    case TokamakScenario::SparcHts12T:    return "sparc_hts_12t";
    case TokamakScenario::ElmEdgeBurst:   return "elm_edge_burst";
    case TokamakScenario::KinkDisruption: return "kink_disruption";
    case TokamakScenario::IterQ10Burning:
    default:                              return "iter_q10_burning";
  }
}

TokamakPlasmaFusion3DSolver::TokamakPlasmaFusion3DSolver(const TokamakFusionConfig& cfg) {
  reset(cfg);
}

double TokamakPlasmaFusion3DSolver::nextRand01() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0x00FFFFFFu) / 16777216.0;
}

void TokamakPlasmaFusion3DSolver::reset(const TokamakFusionConfig& cfg) {
  cfg_ = cfg;
  cfg_.toroidal_field_t = std::clamp(cfg_.toroidal_field_t, 2.0, 16.0);
  cfg_.plasma_current_ma = std::clamp(cfg_.plasma_current_ma, 2.0, 26.0);
  cfg_.core_temp_kev = std::clamp(cfg_.core_temp_kev, 1.5, 40.0);
  cfg_.density_1e20 = std::clamp(cfg_.density_1e20, 0.2, 4.5);
  cfg_.aux_heating_mw = std::clamp(cfg_.aux_heating_mw, 5.0, 150.0);

  summary_ = TokamakFusionSummary{};
  elm_pulse_ = (cfg_.scenario == TokamakScenario::ElmEdgeBurst) ? 1.0 : 0.0;
  updateEquilibriumAndFusion();

  particles_.assign(kParticleCount, FusionIonParticle{});
  for (int i = 0; i < kParticleCount; ++i) {
    auto& p = particles_[i];
    p.phi = nextRand01() * 2.0 * kPi;
    p.theta = nextRand01() * 2.0 * kPi;
    p.rho = 0.20 + 0.78 * std::sqrt(nextRand01());
    p.is_alpha = (i % 3 == 0);  // 1/3 blazing 3.5 MeV fusion alpha particles!
    p.v_par = (p.is_alpha ? 1.85 : 1.05) * (0.75 + 0.5 * nextRand01());
  }
  updateParticlePositions();
}

void TokamakPlasmaFusion3DSolver::updateLiveControls(const TokamakFusionConfig& cfg) {
  const bool scen_changed = (cfg.scenario != cfg_.scenario);
  cfg_ = cfg;
  cfg_.toroidal_field_t = std::clamp(cfg_.toroidal_field_t, 2.0, 16.0);
  cfg_.plasma_current_ma = std::clamp(cfg_.plasma_current_ma, 2.0, 26.0);
  cfg_.core_temp_kev = std::clamp(cfg_.core_temp_kev, 1.5, 40.0);
  cfg_.density_1e20 = std::clamp(cfg_.density_1e20, 0.2, 4.5);
  cfg_.aux_heating_mw = std::clamp(cfg_.aux_heating_mw, 5.0, 150.0);
  if (scen_changed) {
    reset(cfg_);
    return;
  }
  updateEquilibriumAndFusion();
  updateParticlePositions();
}

void TokamakPlasmaFusion3DSolver::triggerElmBurst() {
  elm_pulse_ = 1.4;
  updateEquilibriumAndFusion();
}

void TokamakPlasmaFusion3DSolver::updateEquilibriumAndFusion() {
  // Machine geometry: ITER (R0=6.2m, a=2.0m) vs compact high-field SPARC HTS (R0=1.85m, a=0.57m)!
  const bool is_sparc = (cfg_.scenario == TokamakScenario::SparcHts12T);
  const double R0 = is_sparc ? 1.85 : 6.20;
  const double a = is_sparc ? 0.57 : 2.00;
  const double kappa = is_sparc ? 1.75 : 1.70;
  const double delta = is_sparc ? 0.54 : 0.33;
  const double eps = a / R0;

  // Cylindrical + shaped Grad-Shafranov edge safety factor q_95:
  // q_95 ~ (5 * a^2 * B_t / (R0 * I_p)) * ((1 + kappa^2*(1 + 2*delta^2))/2) * (1.17 - 0.65*eps)/(1 - eps^2)^2
  const double shape_f = 0.5 * (1.0 + kappa * kappa * (1.0 + 2.0 * delta * delta)) *
                         ((1.17 - 0.65 * eps) / std::pow(1.0 - eps * eps, 2.0));
  const double q95 = (5.0 * a * a * cfg_.toroidal_field_t / std::max(R0 * cfg_.plasma_current_ma, 0.1)) * shape_f;
  const bool kink = (q95 < 2.0) || (cfg_.scenario == TokamakScenario::KinkDisruption);

  // Magnetic confinement pressure B^2 / (2 * mu_0) in MPa
  const double p_mag_mpa = (cfg_.toroidal_field_t * cfg_.toroidal_field_t) / (2.0 * kMu0) * 1.0e-6;

  // Greenwald density limit n_GW = I_p[MA] / (pi * a^2) (in 10^20 m^-3)
  const double n_gw = cfg_.plasma_current_ma / (kPi * a * a);
  const double gw_frac = cfg_.density_1e20 / std::max(n_gw, 0.05);

  // Volume-integrated Bosch-Hale D-T fusion power P_fus = 0.25 * n^2 * <sigma*v>(T_eff) * E_DT * V_plasma!
  const double vol_m3 = 2.0 * kPi * kPi * R0 * a * a * kappa;  // ~830 m^3 ITER, ~21 m^3 SPARC
  // Effective profile-averaged reactivity (parabolic T & n profiles reduce core peak by ~0.34x, disruption quenches!)
  const double eff_T = kink ? (cfg_.core_temp_kev * 0.22) : cfg_.core_temp_kev;
  const double sv = evalBoschHaleDTReactivity(eff_T);
  const double n_si = cfg_.density_1e20 * 1.0e20;
  const double p_fus_w = 0.25 * n_si * n_si * sv * kFusionEnergyDT_J * vol_m3 * 0.36;
  const double p_fus_mw = p_fus_w * 1.0e-6;
  const double p_alpha_mw = 0.20 * p_fus_mw;
  const double q_gain = p_fus_mw / std::max(cfg_.aux_heating_mw, 1.0);

  // IPB98(y,2) H-mode energy confinement time scaling tau_E (seconds)!
  const double p_loss_mw = std::max(cfg_.aux_heating_mw + p_alpha_mw, 5.0);
  double tau_e = 0.0562 * std::pow(cfg_.plasma_current_ma, 0.93) * std::pow(cfg_.toroidal_field_t, 0.15) *
                 std::pow(p_loss_mw, -0.69) * std::pow(cfg_.density_1e20 * 10.0, 0.41) *
                 std::pow(2.5, 0.19) * std::pow(R0, 1.97) * std::pow(eps, 0.58) * std::pow(kappa, 0.78);
  if (kink) tau_e *= 0.12;
  else if (elm_pulse_ > 0.2) tau_e *= 0.85;
  tau_e = std::clamp(tau_e, 0.04, 12.0);

  // Lawson triple product n * T_i * tau_E (units of 10^21 keV * s / m^3; D-T ignition ~ 3.0!)
  const double triple_e21 = (cfg_.density_1e20 * 0.1) * eff_T * tau_e;

  // Divertor tungsten strike-point heat load (MW/m^2): spikes sharply during ELM bursts or high P_loss!
  const double div_area = 2.0 * kPi * R0 * 0.38;
  const double elm_mult = 1.0 + 1.45 * std::clamp(elm_pulse_, 0.0, 1.5);
  const double div_flux = ((p_loss_mw * 0.48) / std::max(div_area, 1.0)) * elm_mult;

  summary_.major_r_m = R0;
  summary_.minor_a_m = a;
  summary_.elongation_k = kappa;
  summary_.triangularity_d = delta;
  summary_.core_temp_mk = eff_T * 11.6045;
  summary_.reactivity_m3s = sv;
  summary_.fusion_power_mw = p_fus_mw;
  summary_.alpha_heating_mw = p_alpha_mw;
  summary_.fusion_gain_q = q_gain;
  summary_.triple_product = triple_e21;
  summary_.tau_e_sec = tau_e;
  summary_.q95_safety = q95;
  summary_.mag_pressure_mpa = p_mag_mpa;
  summary_.divertor_heat_mw_m2 = div_flux;
  summary_.greenwald_frac = gw_frac;
  summary_.kink_disrupting = kink;
  summary_.elm_burst_active = (elm_pulse_ > 0.25);
  summary_.ignited = (!kink && q_gain >= 10.0);
  summary_.all_finite = std::isfinite(p_fus_mw) && std::isfinite(q95) && std::isfinite(triple_e21);
}

void TokamakPlasmaFusion3DSolver::updateParticlePositions() {
  // Map machine (R0, a) into normalized 3D visual torus (R_vis = 0.62 m, a_vis = 0.22 m)
  const double R_vis = 0.62;
  const double a_vis = 0.22;
  const double kink_amp = summary_.kink_disrupting ? 0.055 : (summary_.elm_burst_active ? 0.025 : 0.0);
  for (auto& p : particles_) {
    double R = 0.0, Z = 0.0;
    evalMillerFluxSurface(R_vis, a_vis, summary_.elongation_k, summary_.triangularity_d, p.rho, p.theta, R, Z);
    // Helical m=2, n=1 kink perturbation when q_95 < 2!
    if (kink_amp > 0.0) {
      const double pert = kink_amp * std::sin(2.0 * p.theta - p.phi + summary_.sim_time * 8.0);
      R += pert;
      Z += pert * 0.85;
    }
    p.x = static_cast<float>(R * std::cos(p.phi));
    p.y = static_cast<float>(0.48 + Z);
    p.z = static_cast<float>(R * std::sin(p.phi));
  }
}

void TokamakPlasmaFusion3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.05);
  summary_.sim_time += dt;

  if (cfg_.scenario == TokamakScenario::ElmEdgeBurst) {
    // Periodic H-mode Type-I ELM pedestal crashes every ~2.2 s!
    elm_pulse_ = 0.25 + 0.95 * std::pow(0.5 + 0.5 * std::sin(summary_.sim_time * 2.8), 6.0);
  } else if (elm_pulse_ > 0.0) {
    elm_pulse_ = std::max(0.0, elm_pulse_ - 0.55 * dt);
  }
  updateEquilibriumAndFusion();

  // Advance guiding-center ion & 3.5 MeV alpha orbits along twisted helical magnetic field lines (dtheta/dphi = 1/q(rho))!
  const double q_edge = std::max(summary_.q95_safety, 1.15);
  for (auto& p : particles_) {
    const double q_loc = 1.02 + (q_edge - 1.02) * p.rho * p.rho;
    const double dphi = p.v_par * 1.45 * dt;
    p.phi = std::fmod(p.phi + dphi, 2.0 * kPi);
    p.theta = std::fmod(p.theta + dphi / q_loc, 2.0 * kPi);
  }
  updateParticlePositions();
}

std::string TokamakPlasmaFusion3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << tokamakScenarioName(cfg_.scenario) << "\","
     << "\"r0_m\":" << summary_.major_r_m << ","
     << "\"temp_mk\":" << summary_.core_temp_mk << ","
     << "\"temp_kev\":" << cfg_.core_temp_kev << ","
     << "\"pfus_mw\":" << summary_.fusion_power_mw << ","
     << "\"palpha_mw\":" << summary_.alpha_heating_mw << ","
     << "\"q_gain\":" << summary_.fusion_gain_q << ","
     << "\"triple\":" << summary_.triple_product << ","
     << "\"tau_e\":" << summary_.tau_e_sec << ","
     << "\"q95\":" << summary_.q95_safety << ","
     << "\"pmag_mpa\":" << summary_.mag_pressure_mpa << ","
     << "\"div_mw\":" << summary_.divertor_heat_mw_m2 << ","
     << "\"gw_frac\":" << summary_.greenwald_frac << ","
     << "\"kink\":" << (summary_.kink_disrupting ? "true" : "false") << ","
     << "\"elm\":" << (summary_.elm_burst_active ? "true" : "false") << ","
     << "\"ignited\":" << (summary_.ignited ? "true" : "false") << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string TokamakPlasmaFusion3DSolver::lawsonPlotJson() const {
  // Exact Bosch-Hale D-T reactivity curve <sigma*v>(T) across T = 2 .. 60 keV + live operating point dot!
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"t_cur\":" << cfg_.core_temp_kev
     << ",\"q_gain\":" << summary_.fusion_gain_q
     << ",\"triple\":" << summary_.triple_product
     << ",\"pts\":[";
  const double sv_peak = evalBoschHaleDTReactivity(64.0);
  const int n = 40;
  for (int i = 0; i < n; ++i) {
    const double t_kev = 2.0 + (static_cast<double>(i) / static_cast<double>(n - 1)) * 58.0;
    const double sv_n = evalBoschHaleDTReactivity(t_kev) / std::max(sv_peak, 1.0e-30);
    // Lawson ignition threshold curve n*T*tau_E ~ T / <sigma*v>(T) (normalized U-curve with minimum at ~14-20 keV!)
    const double law_raw = (t_kev * t_kev) / std::max(evalBoschHaleDTReactivity(t_kev) * 1.0e22, 1.0e-6);
    const double law_n = std::clamp(18.0 / std::max(law_raw, 1.0), 0.0, 1.0);
    if (i) os << ",";
    os << "[" << t_kev << "," << sv_n << "," << law_n << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
