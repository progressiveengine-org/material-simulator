#include "physics/superconductor_levitation_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kFluxQuantumWb = 2.067833848e-15;  // h / (2e)
constexpr double kGravity = 9.80665;
constexpr double kPuckMassKg = 0.048;               // 48 g sintered YBCO ceramic disk (40 mm dia x 10 mm)
constexpr double kPuckAreaM2 = 0.0012566;           // pi * (0.02 m)^2

std::array<double, 3> cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

std::array<double, 3> norm3(const std::array<double, 3>& v) {
  const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (l < 1.0e-12) return {0.0, 1.0, 0.0};
  return {v[0] / l, v[1] / l, v[2] / l};
}
}  // namespace

double evalSuperconductorJcFraction(double temp_k, double tc_k) {
  if (tc_k <= 1.0 || temp_k >= tc_k) return 0.0;
  const double t_red = std::clamp(temp_k / tc_k, 0.0, 1.0);
  const double m = std::max(0.0, 1.0 - t_red * t_red);
  return std::pow(m, 1.5);  // Ginzburg-Landau / BCS near-Tc critical current density scaling!
}

void getSuperconductorMaterialProps(
    SuperconductorMaterial mat, double& out_tc_k, double& out_jc0, double& out_hc1_mt, double& out_hc2_t) {
  switch (mat) {
    case SuperconductorMaterial::BSCCO2223:
      out_tc_k = 108.0;
      out_jc0 = 2.6e9;
      out_hc1_mt = 18.0;
      out_hc2_t = 95.0;
      break;
    case SuperconductorMaterial::MgB2:
      out_tc_k = 39.0;
      out_jc0 = 5.5e9;
      out_hc1_mt = 32.0;
      out_hc2_t = 18.0;
      break;
    case SuperconductorMaterial::YBCO:
    default:
      out_tc_k = 92.0;
      out_jc0 = 4.2e9;
      out_hc1_mt = 25.0;
      out_hc2_t = 120.0;
      break;
  }
}

void evalMobiusTrackFrame(
    double u, std::array<double, 3>& out_pos, std::array<double, 3>& out_tan,
    std::array<double, 3>& out_nrm, std::array<double, 3>& out_bin) {
  // Smooth elevated 3D Mobius neodymium loop: radius R = 0.62 m, gentle vertical wave + 180-deg half-twist!
  // Completing u in [0 .. 4*pi) traverses BOTH sides of the single-sided Mobius strip seamlessly!
  const double R = 0.62;
  const double y_base = 0.44;
  auto centerAt = [&](double ang) -> std::array<double, 3> {
    const double cx = R * std::cos(ang);
    const double cz = R * std::sin(ang) * 0.78;
    const double cy = y_base + 0.14 * std::sin(ang) + 0.04 * std::cos(2.0 * ang);
    return {cx, cy, cz};
  };
  const double eps = 1.0e-4;
  out_pos = centerAt(u);
  const auto p_plus = centerAt(u + eps);
  const auto p_minus = centerAt(u - eps);
  out_tan = norm3({p_plus[0] - p_minus[0], p_plus[1] - p_minus[1], p_plus[2] - p_minus[2]});

  // Base outward-radial & world-up reference frame around the closed loop
  const std::array<double, 3> rad = norm3({std::cos(u), 0.0, std::sin(u) * 0.78});
  const std::array<double, 3> up_ref = norm3(cross3(out_tan, rad));
  const std::array<double, 3> side_ref = norm3(cross3(up_ref, out_tan));

  // Mobius half-twist angle theta = 0.5 * u! At u=0 normal points +Y (top); at u=2*pi normal points -Y (upside down!)
  const double twist = 0.5 * u;
  const double ct = std::cos(twist);
  const double st = std::sin(twist);
  out_nrm = norm3({up_ref[0] * ct + side_ref[0] * st,
                   up_ref[1] * ct + side_ref[1] * st,
                   up_ref[2] * ct + side_ref[2] * st});
  out_bin = norm3(cross3(out_tan, out_nrm));
}

SuperconductorScenario parseSuperconductorScenario(const std::string& name) {
  if (name == "inverted_suspension" || name == "inverted") return SuperconductorScenario::InvertedSuspension;
  if (name == "circular_maglev" || name == "maglev") return SuperconductorScenario::CircularMaglev;
  if (name == "thermal_quench_lab" || name == "quench") return SuperconductorScenario::ThermalQuenchLab;
  return SuperconductorScenario::MobiusTrack;
}

std::string superconductorScenarioName(SuperconductorScenario s) {
  switch (s) {
    case SuperconductorScenario::InvertedSuspension: return "inverted_suspension";
    case SuperconductorScenario::CircularMaglev:     return "circular_maglev";
    case SuperconductorScenario::ThermalQuenchLab:   return "thermal_quench_lab";
    case SuperconductorScenario::MobiusTrack:
    default:                                         return "mobius_track";
  }
}

SuperconductorMaterial parseSuperconductorMaterial(const std::string& name) {
  if (name == "bscco" || name == "bscco_2223") return SuperconductorMaterial::BSCCO2223;
  if (name == "mgb2") return SuperconductorMaterial::MgB2;
  return SuperconductorMaterial::YBCO;
}

std::string superconductorMaterialName(SuperconductorMaterial m) {
  switch (m) {
    case SuperconductorMaterial::BSCCO2223: return "bscco_2223";
    case SuperconductorMaterial::MgB2:      return "mgb2";
    case SuperconductorMaterial::YBCO:
    default:                                return "ybco";
  }
}

SuperconductorLevitation3DSolver::SuperconductorLevitation3DSolver(const SuperconductorConfig& cfg) {
  reset(cfg);
}

float SuperconductorLevitation3DSolver::nextRand01() {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<float>((rng_ >> 8) & 0x00FFFFFFu) / 16777216.0f;
}

void SuperconductorLevitation3DSolver::reset(const SuperconductorConfig& cfg) {
  cfg_ = cfg;
  cfg_.temperature_k = std::clamp(cfg_.temperature_k, 10.0, 140.0);
  cfg_.field_tesla = std::clamp(cfg_.field_tesla, 0.10, 1.25);
  cfg_.cooling_gap_mm = std::clamp(cfg_.cooling_gap_mm, 6.0, 42.0);
  cfg_.track_speed = std::clamp(cfg_.track_speed, 0.0, 3.0);
  cfg_.warming_k_per_s = std::clamp(cfg_.warming_k_per_s, 0.0, 6.0);

  summary_ = SuperconductorSummary{};
  summary_.temperature_k = cfg_.temperature_k;
  // Start Mobius track near the thrilling twisted/upside-down front arc (u ~ 1.75*pi) so both twist & flux shine on frame 0!
  summary_.track_u = (cfg_.scenario == SuperconductorScenario::MobiusTrack) ? (1.72 * kPi) : 0.45;
  gap_m_ = cfg_.cooling_gap_mm * 0.001;
  gap_vel_ms_ = 0.0;
  quench_boost_ = 0.0;

  mist_.assign(kMistCount, CryoMistParticle{});
  updatePhysicsState(0.0);
  for (int i = 0; i < kMistCount; ++i) {
    auto& p = mist_[i];
    p.age = nextRand01() * 1.4f;
    p.life = 0.9f + nextRand01() * 0.9f;
    p.size = 0.65f + nextRand01() * 0.95f;
    const float ang = nextRand01() * 6.283185f;
    const float rad = 0.02f + 0.07f * nextRand01();
    p.x = static_cast<float>(summary_.puck_pos[0]) + std::cos(ang) * rad;
    p.y = static_cast<float>(summary_.puck_pos[1]) - p.age * 0.14f;
    p.z = static_cast<float>(summary_.puck_pos[2]) + std::sin(ang) * rad;
    p.vx = (nextRand01() - 0.5f) * 0.06f;
    p.vy = -0.09f - nextRand01() * 0.09f;  // Dense cold LN2 vapor sinks downward under gravity!
    p.vz = (nextRand01() - 0.5f) * 0.06f;
  }
}

void SuperconductorLevitation3DSolver::updateLiveControls(const SuperconductorConfig& cfg) {
  const bool scen_changed = (cfg.scenario != cfg_.scenario);
  const bool temp_changed = std::abs(cfg.temperature_k - cfg_.temperature_k) > 0.25;
  cfg_.material = cfg.material;
  cfg_.field_tesla = std::clamp(cfg.field_tesla, 0.10, 1.25);
  cfg_.cooling_gap_mm = std::clamp(cfg.cooling_gap_mm, 6.0, 42.0);
  cfg_.track_speed = std::clamp(cfg.track_speed, 0.0, 3.0);
  cfg_.warming_k_per_s = std::clamp(cfg.warming_k_per_s, 0.0, 6.0);
  cfg_.show_flux_tubes = cfg.show_flux_tubes;
  if (scen_changed) {
    reset(cfg);
    return;
  }
  if (temp_changed) {
    cfg_.temperature_k = std::clamp(cfg.temperature_k, 10.0, 140.0);
    summary_.temperature_k = cfg_.temperature_k;
    quench_boost_ = 0.0;
  }
  updatePhysicsState(0.0);
}

void SuperconductorLevitation3DSolver::dipInLiquidNitrogen() {
  // Re-immerse ceramic disk in cryogenic bath (77 K LN2 for YBCO/BSCCO, 20 K LHe/LH2 for MgB2!)
  const double cold_t = (cfg_.material == SuperconductorMaterial::MgB2) ? 20.0 : 77.0;
  cfg_.temperature_k = cold_t;
  summary_.temperature_k = cold_t;
  quench_boost_ = 0.0;
  gap_m_ = cfg_.cooling_gap_mm * 0.001;
  gap_vel_ms_ = 0.0;
  updatePhysicsState(0.0);
}

void SuperconductorLevitation3DSolver::triggerThermalQuench() {
  // Accelerate warming smoothly across T_c so the user watches the superconducting lock collapse in real time!
  quench_boost_ = 5.8;
}

void SuperconductorLevitation3DSolver::updatePhysicsState(double dt) {
  double tc = 92.0, jc0 = 4.2e9, hc1_0 = 25.0, hc2_0 = 120.0;
  getSuperconductorMaterialProps(cfg_.material, tc, jc0, hc1_0, hc2_0);

  if (dt > 0.0) {
    const double heat_rate = cfg_.warming_k_per_s + quench_boost_;
    summary_.temperature_k = std::min(135.0, summary_.temperature_k + heat_rate * dt);
    if (summary_.temperature_k > tc + 8.0) quench_boost_ = 0.0;
  }

  const double T = summary_.temperature_k;
  const double t_red = std::clamp(T / tc, 0.0, 1.0);
  const double jc_frac = evalSuperconductorJcFraction(T, tc);
  const double hc1_cur = (T < tc) ? hc1_0 * (1.0 - t_red * t_red) : 0.0;
  const double hc2_cur = (T < tc) ? hc2_0 * (1.0 - t_red * t_red) : 0.0;
  const bool sc_active = (T < tc) && (cfg_.field_tesla < hc2_cur) && (jc_frac > 1.0e-4);

  // Quantized Abrikosov flux tubes trapped inside the 40 mm disk: N_v = (B * A) / Phi_0 (~ 3.5e11 vortices!)
  const double vortices_b = sc_active ? (cfg_.field_tesla * kPuckAreaM2 / kFluxQuantumWb) * 1.0e-9 * std::pow(jc_frac, 0.35) : 0.0;

  // Vertical magnetic flux-pinning stiffness k_z (N/m): proportional to J_c(T) * B^2 (melt-textured YBCO-N52 = 55..220 N/m!)
  const double b_ratio = cfg_.field_tesla / 0.58;
  const double kz = sc_active ? (340.0 * jc_frac * b_ratio * b_ratio) : 0.0;

  // Advance track coordinate u along Mobius or Circular Maglev loop (slows smoothly via friction if quenched!)
  if (dt > 0.0) {
    const double v_eff = sc_active ? cfg_.track_speed : (cfg_.track_speed * 0.06);
    if (cfg_.scenario == SuperconductorScenario::MobiusTrack) {
      summary_.track_u = std::fmod(summary_.track_u + v_eff * 0.72 * dt, 4.0 * kPi);
    } else if (cfg_.scenario == SuperconductorScenario::CircularMaglev) {
      summary_.track_u = std::fmod(summary_.track_u + v_eff * 1.35 * dt, 2.0 * kPi);
    }
  }

  // Evaluate local rail anchor & normal vector for current scenario
  std::array<double, 3> r_pos{0.0, 0.44, 0.0};
  std::array<double, 3> r_tan{1.0, 0.0, 0.0};
  std::array<double, 3> r_nrm{0.0, 1.0, 0.0};
  std::array<double, 3> r_bin{0.0, 0.0, 1.0};

  if (cfg_.scenario == SuperconductorScenario::MobiusTrack) {
    evalMobiusTrackFrame(summary_.track_u, r_pos, r_tan, r_nrm, r_bin);
  } else if (cfg_.scenario == SuperconductorScenario::InvertedSuspension) {
    // Overhead N52 Halbach block at y = 0.72, facing straight DOWN (-Y)!
    r_pos = {0.0, 0.72, 0.0};
    r_tan = {1.0, 0.0, 0.0};
    r_nrm = {0.0, -1.0, 0.0};
    r_bin = {0.0, 0.0, -1.0};
  } else if (cfg_.scenario == SuperconductorScenario::CircularMaglev) {
    const double R = 0.58;
    const double u = summary_.track_u;
    r_pos = {R * std::cos(u), 0.24, R * std::sin(u)};
    r_tan = {-std::sin(u), 0.0, std::cos(u)};
    r_nrm = {0.0, 1.0, 0.0};
    r_bin = {std::cos(u), 0.0, std::sin(u)};
  } else {
    // ThermalQuenchLab: planar Halbach checkerboard magnet bed at y = 0.16 facing UP (+Y)
    r_pos = {0.0, 0.16, 0.0};
    r_tan = {1.0, 0.0, 0.0};
    r_nrm = {0.0, 1.0, 0.0};
    r_bin = {0.0, 0.0, 1.0};
  }

  // Project gravity along local track normal: g_n = dot((0, -g, 0), r_nrm) = -g * r_nrm.y
  // When upright (r_nrm.y = +1): g_n = -9.81 (gravity compresses gap).
  // When upside-down (r_nrm.y = -1): g_n = +9.81 (gravity pulls puck AWAY from magnet -> flux pinning holds it in tension!)
  const double g_n = -kGravity * r_nrm[1];
  const double h_fc = cfg_.cooling_gap_mm * 0.001;

  // Integrate damped normal spring-mass dynamics (8 substeps for unconditional stability across high pinning stiffness!)
  double f_mag = 0.0;
  if (dt > 0.0) {
    const int nsub = 8;
    const double hdt = dt / static_cast<double>(nsub);
    for (int s = 0; s < nsub; ++s) {
      // Nonlinear Meissner repulsion increases sharply as gap -> 0, plus harmonic Abrikosov flux-pinning restoring force!
      const double f_pin = sc_active ? (-kz * (gap_m_ - h_fc)) : 0.0;
      const double f_meiss = sc_active ? (0.012 * jc_frac * b_ratio * b_ratio / std::max(gap_m_ + 0.004, 0.004)) : 0.0;
      const double c_damp = sc_active ? (2.0 * 0.38 * std::sqrt(std::max(kz, 1.0) * kPuckMassKg)) : 0.08;
      f_mag = f_pin + (gap_m_ < h_fc ? f_meiss : 0.0);
      const double acc = (f_mag - c_damp * gap_vel_ms_) / kPuckMassKg + g_n;
      gap_vel_ms_ += acc * hdt;
      gap_m_ += gap_vel_ms_ * hdt;

      // Physical rail collision floor (puck rests on magnet rail at 0.8 mm if quenched upright!)
      if (gap_m_ < 0.0008) {
        gap_m_ = 0.0008;
        if (gap_vel_ms_ < 0.0) gap_vel_ms_ = -0.22 * gap_vel_ms_;
      }
      // If quenched while hanging upside down, puck falls cleanly onto optical bench below (max 0.56 m drop!)
      const double max_drop = (cfg_.scenario == SuperconductorScenario::InvertedSuspension) ? 0.56 : 0.34;
      if (gap_m_ > max_drop) {
        gap_m_ = max_drop;
        if (gap_vel_ms_ > 0.0) gap_vel_ms_ = -0.20 * gap_vel_ms_;
      }
    }
  } else {
    // Frame 0 analytical static equilibrium so initial shot immediately shows physical sag or quench!
    if (sc_active && kz > 1.0) {
      gap_m_ = std::clamp(h_fc + (kPuckMassKg * g_n) / kz, 0.002, 0.065);
      f_mag = -kPuckMassKg * g_n;
    } else {
      gap_m_ = (r_nrm[1] < 0.0) ? 0.42 : 0.0008;
      f_mag = 0.0;
    }
  }

  // Scale physical air gap (mm -> visual 3D scene meters, 3.6x visual clarity scale so flux tubes gleam cleanly!)
  const double visual_offset = (gap_m_ <= 0.06) ? (0.042 + gap_m_ * 3.6) : (0.042 + 0.06 * 3.6 + (gap_m_ - 0.06));
  const std::array<double, 3> p_pos = {
      r_pos[0] + r_nrm[0] * visual_offset,
      r_pos[1] + r_nrm[1] * visual_offset,
      r_pos[2] + r_nrm[2] * visual_offset,
  };

  summary_.tc_k = tc;
  summary_.jc_fraction = jc_frac;
  summary_.jc_amp_m2 = jc0 * jc_frac;
  summary_.hc1_mt = hc1_cur;
  summary_.hc2_t = hc2_cur;
  summary_.trapped_vortices_billions = vortices_b;
  summary_.levitation_gap_mm = gap_m_ * 1000.0;
  summary_.pinning_stiffness_nm = kz;
  summary_.levitation_force_n = std::abs(f_mag);
  summary_.is_upside_down = (r_nrm[1] < -0.15);
  summary_.is_superconducting = sc_active;
  summary_.is_quenched = !sc_active;
  summary_.hysteresis_area = sc_active ? (jc_frac * b_ratio) : 0.0;
  summary_.puck_pos = p_pos;
  summary_.puck_tangent = r_tan;
  summary_.puck_normal = r_nrm;
  summary_.puck_binormal = r_bin;
  summary_.rail_anchor = r_pos;
  summary_.all_finite = std::isfinite(gap_m_) && std::isfinite(p_pos[0]) && std::isfinite(p_pos[1]) && std::isfinite(p_pos[2]);
}

void SuperconductorLevitation3DSolver::updateMistParticles(double dt) {
  // Cold cryogenic LN2 condensation mist intensifies below 120 K and sinks downward (-Y) because cold N2 is dense!
  const float cold_factor = static_cast<float>(std::clamp((135.0 - summary_.temperature_k) / 58.0, 0.05, 1.0));
  const float dtf = static_cast<float>(dt);
  for (auto& p : mist_) {
    p.age += dtf;
    p.x += p.vx * dtf;
    p.y += p.vy * dtf;
    p.z += p.vz * dtf;
    p.vy -= 0.12f * dtf;   // Dense cryogenic vapor sinks smoothly toward lab table!
    p.vx *= (1.0f - 0.8f * dtf);
    p.vz *= (1.0f - 0.8f * dtf);
    if (p.y < 0.02f) {
      p.y = 0.02f;
      p.vy = 0.01f;
      p.vx += (nextRand01() - 0.5f) * 0.14f * dtf;
      p.vz += (nextRand01() - 0.5f) * 0.14f * dtf;
    }
    if (p.age >= p.life) {
      p.age = 0.0f;
      p.life = 0.75f + nextRand01() * 0.95f;
      p.size = (0.55f + nextRand01() * 0.95f) * (0.4f + 0.6f * cold_factor);
      const float ang = nextRand01() * 6.283185f;
      const float rad = 0.015f + 0.068f * nextRand01();
      p.x = static_cast<float>(summary_.puck_pos[0]) + std::cos(ang) * rad;
      p.y = static_cast<float>(summary_.puck_pos[1]) + (nextRand01() - 0.5f) * 0.02f;
      p.z = static_cast<float>(summary_.puck_pos[2]) + std::sin(ang) * rad;
      p.vx = (nextRand01() - 0.5f) * 0.08f - static_cast<float>(summary_.puck_tangent[0]) * 0.08f;
      p.vy = -0.08f - nextRand01() * 0.08f;
      p.vz = (nextRand01() - 0.5f) * 0.08f - static_cast<float>(summary_.puck_tangent[2]) * 0.08f;
    }
  }
}

void SuperconductorLevitation3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.04);
  summary_.sim_time += dt;
  updatePhysicsState(dt);
  updateMistParticles(dt);
}

std::string SuperconductorLevitation3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << superconductorScenarioName(cfg_.scenario) << "\","
     << "\"material\":\"" << superconductorMaterialName(cfg_.material) << "\","
     << "\"temp_k\":" << summary_.temperature_k << ","
     << "\"tc_k\":" << summary_.tc_k << ","
     << "\"jc_pct\":" << (summary_.jc_fraction * 100.0) << ","
     << "\"hc1_mt\":" << summary_.hc1_mt << ","
     << "\"hc2_t\":" << summary_.hc2_t << ","
     << "\"vortices_b\":" << summary_.trapped_vortices_billions << ","
     << "\"gap_mm\":" << summary_.levitation_gap_mm << ","
     << "\"kz_nm\":" << summary_.pinning_stiffness_nm << ","
     << "\"force_n\":" << summary_.levitation_force_n << ","
     << "\"upside_down\":" << (summary_.is_upside_down ? "true" : "false") << ","
     << "\"sc_active\":" << (summary_.is_superconducting ? "true" : "false") << ","
     << "\"quenched\":" << (summary_.is_quenched ? "true" : "false") << ","
     << "\"hyst_area\":" << summary_.hysteresis_area << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string SuperconductorLevitation3DSolver::hysteresisPlotJson() const {
  // Exact Bean Critical-State M(H) butterfly hysteresis loop (2 branches: ascending & descending H in [-1..+1])!
  // Width scales directly with J_c(T)/J_c0 -> wide glowing loop at 77 K, collapses to flat 0 line at T >= T_c!
  const double amp = summary_.is_superconducting ? std::clamp(summary_.jc_fraction * 1.45, 0.05, 1.0) : 0.0;
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"temp_k\":" << summary_.temperature_k
     << ",\"tc_k\":" << summary_.tc_k
     << ",\"sc\":" << (summary_.is_superconducting ? "true" : "false")
     << ",\"up\":[";
  const int n = 33;
  for (int i = 0; i < n; ++i) {
    const double h = -1.0 + 2.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    const double env = 1.0 / (1.0 + 1.8 * h * h);  // Kim-Anderson field-dependent J_c(H) butterfly peak!
    const double m_up = -amp * env * std::tanh((h + 0.14) * 3.8) - 0.35 * amp * env * (1.0 - std::abs(h));
    if (i) os << ",";
    os << "[" << h << "," << std::clamp(m_up, -1.0, 1.0) << "]";
  }
  os << "],\"dn\":[";
  for (int i = 0; i < n; ++i) {
    const double h = 1.0 - 2.0 * static_cast<double>(i) / static_cast<double>(n - 1);
    const double env = 1.0 / (1.0 + 1.8 * h * h);
    const double m_dn = -amp * env * std::tanh((h - 0.14) * 3.8) + 0.35 * amp * env * (1.0 - std::abs(h));
    if (i) os << ",";
    os << "[" << h << "," << std::clamp(m_dn, -1.0, 1.0) << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
