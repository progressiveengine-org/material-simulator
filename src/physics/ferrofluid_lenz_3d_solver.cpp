// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ferrofluid_lenz_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMu0 = 4.0 * kPi * 1.0e-7;  // H/m
constexpr double kG = 9.80665;
constexpr double kFerroRho = 1210.0;         // EFH1 hydrocarbon carrier ferrofluid density (kg/m^3)
constexpr double kFerroMsKaM = 35.0;         // Saturation magnetization M_s = 35 kA/m (440 Gauss)

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

}  // namespace

double ferrofluidCriticalFieldMt(double rho_kg_m3, double sigma_n_m, double chi_0) noexcept {
  // Cowley-Rosensweig 1967 normal-field instability threshold:
  //   M_c^2 = (2 / mu_0) * (1 + 1 / chi_0) * sqrt(rho * g * sigma)
  //   B_c   = mu_0 * (1 + 1 / chi_0) * M_c  (in mT -> * 1000)
  const double chi = std::max(0.25, chi_0);
  const double m_c2 = (2.0 / kMu0) * (1.0 + 1.0 / chi) * std::sqrt(std::max(1e-6, rho_kg_m3 * kG * sigma_n_m));
  const double m_c = std::sqrt(m_c2);
  const double b_c_tesla = kMu0 * (1.0 + 1.0 / chi) * m_c;
  return b_c_tesla * 1000.0;
}

double ferrofluidCriticalWavelengthMm(double rho_kg_m3, double sigma_n_m) noexcept {
  const double k_c = std::sqrt(std::max(1e-6, rho_kg_m3 * kG / std::max(1e-4, sigma_n_m)));
  return (2.0 * kPi / k_c) * 1000.0;
}

double langevinMagnetization(double h_ka_m, double ms_ka_m, double chi_0) noexcept {
  if (h_ka_m <= 1e-6 || ms_ka_m <= 1e-6) return 0.0;
  // Low-field slope dM/dH = chi_0 = ms * alpha / 3 => alpha = 3 * chi_0 / ms
  const double x = (3.0 * chi_0 / ms_ka_m) * h_ka_m;
  if (x < 0.05) return ms_ka_m * (x / 3.0 - (x * x * x) / 45.0);
  return ms_ka_m * (1.0 / std::tanh(x) - 1.0 / x);
}

double copperConductivityAtTemp(double temp_k) noexcept {
  // Pure OFHC Copper conductivity: 5.96e7 S/m at 293 K, rises to ~4.6e8 S/m (7.8x!) at 77 K LN2!
  const double t = clampD(temp_k, 70.0, 500.0);
  if (t >= 200.0) {
    return 5.96e7 / (1.0 + 0.00393 * (t - 293.15));
  }
  // Cryogenic Bloch-Gruneisen steep conductivity rise down to 77 K!
  const double f = clampD((200.0 - t) / (200.0 - 77.0), 0.0, 1.0);
  const double s200 = 5.96e7 / (1.0 + 0.00393 * (200.0 - 293.15));
  const double s77 = 5.96e7 * 7.8;
  return s200 * std::pow(s77 / s200, f);
}

double lenzTubeDragCoeff(double sigma_s_m, double magnet_br_t, double tube_radius_m, double wall_m) noexcept {
  if (sigma_s_m <= 1.0) return 0.0;
  // Cylindrical N52 magnet dipole moment m = (B_r / mu_0) * V_mag (V_mag = 4.0 cm^3 for 42g NdFeB!)
  const double vol_m3 = 4.0e-6;
  const double dipole_m = (magnet_br_t / kMu0) * vol_m3;
  // Exact analytical cylindrical conducting-pipe Lenz drag coefficient c = F / v:
  //   c = (45 * pi / 1024) * mu_0^2 * m^2 * sigma * h_wall / a^4
  return (45.0 * kPi / 1024.0) * (kMu0 * kMu0) * (dipole_m * dipole_m) * sigma_s_m * wall_m /
         std::pow(std::max(0.008, tube_radius_m), 4.0);
}

FerroLenzScenario parseFerroLenzScenario(std::string_view name) noexcept {
  if (name == "lenz_triple_tube" || name == "lenz") return FerroLenzScenario::LenzTripleTubeDrop;
  if (name == "ferro_bolt_hedgehog" || name == "hedgehog") return FerroLenzScenario::FerroBoltHedgehog;
  if (name == "cryo_copper_lenz" || name == "cryo") return FerroLenzScenario::CryoCopper77KLenz;
  return FerroLenzScenario::RosensweigDish;
}

FerrofluidLenz3DSolver::FerrofluidLenz3DSolver(const FerroLenzConfig& cfg) {
  reset(cfg);
}

void FerrofluidLenz3DSolver::reset(const FerroLenzConfig& cfg) {
  cfg_ = cfg;
  cfg_.coil_field_mt = clampD(cfg_.coil_field_mt, 0.0, 280.0);
  cfg_.surface_tension_mnm = clampD(cfg_.surface_tension_mnm, 15.0, 72.0);
  cfg_.susceptibility = clampD(cfg_.susceptibility, 0.6, 6.0);
  cfg_.tube_temp_k = clampD(cfg_.tube_temp_k, 77.0, 400.0);
  cfg_.magnet_br_t = clampD(cfg_.magnet_br_t, 0.40, 1.48);

  sim_time_s_ = 0.0;
  eff_b_mt_ = cfg_.coil_field_mt;
  pulse_boost_mt_ = 0.0;
  peak_spike_mm_ = 0.0;
  active_spikes_ = 0;

  height_field_.assign(static_cast<std::size_t>(kGridN * kGridN), 0.0f);
  vel_field_.assign(static_cast<std::size_t>(kGridN * kGridN), 0.0f);

  releaseMagnets();
  updateSummary();
}

void FerrofluidLenz3DSolver::updateLiveControls(const FerroLenzConfig& cfg) {
  cfg_.coil_field_mt = clampD(cfg.coil_field_mt, 0.0, 280.0);
  cfg_.surface_tension_mnm = clampD(cfg.surface_tension_mnm, 15.0, 72.0);
  cfg_.susceptibility = clampD(cfg.susceptibility, 0.6, 6.0);
  cfg_.tube_temp_k = clampD(cfg.tube_temp_k, 77.0, 400.0);
  cfg_.magnet_br_t = clampD(cfg.magnet_br_t, 0.40, 1.48);
  cfg_.orbit_probe_magnet = cfg.orbit_probe_magnet;
}

void FerrofluidLenz3DSolver::releaseMagnets() {
  const double sig_cu = copperConductivityAtTemp(cfg_.tube_temp_k);
  const double sig_al = 2.50e7 * (sig_cu / 5.96e7);
  magnets_[0] = {"Acrylic Glass (Control)", 0.0, kTubeHeightM - 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, false};
  magnets_[1] = {"Aluminum 6061-T6 Pipe", sig_al, kTubeHeightM - 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, false};
  magnets_[2] = {cfg_.tube_temp_k <= 110.0 ? "Cryo 77K Copper Pipe" : "OFHC Pure Copper Pipe",
                 sig_cu, kTubeHeightM - 0.04, 0.0, 0.0, 0.0, 0.0, 0.0, false};
}

void FerrofluidLenz3DSolver::pulseMagneticField() {
  pulse_boost_mt_ = 140.0;
}

FerroLenzSummary FerrofluidLenz3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 1e-4, 0.025);
  sim_time_s_ += dt;

  // Decay magnetic pulse boost smoothly
  if (pulse_boost_mt_ > 0.1) {
    pulse_boost_mt_ *= std::exp(-2.2 * dt);
  } else {
    pulse_boost_mt_ = 0.0;
  }
  eff_b_mt_ = clampD(cfg_.coil_field_mt + pulse_boost_mt_, 0.0, 340.0);

  // Update orbiting N52 probe magnet trajectory above ferrofluid dish
  const double orb_a = sim_time_s_ * (cfg_.orbit_probe_magnet ? 1.15 : 0.0);
  if (cfg_.scenario == FerroLenzScenario::FerroBoltHedgehog) {
    probe_pos_ = {0.0f, 0.46f + 0.04f * static_cast<float>(std::sin(sim_time_s_ * 1.8)), 0.0f};
  } else {
    probe_pos_ = {static_cast<float>(0.18 * std::cos(orb_a)),
                  0.24f + 0.03f * static_cast<float>(std::sin(sim_time_s_ * 2.1)),
                  static_cast<float>(0.18 * std::sin(orb_a))};
  }

  // 1. Update 3D Ferrofluid Rosensweig Hexagonal Spike Surface (52x52 damped wave relaxation -> target MHD equilibrium!)
  const double sigma_nm = cfg_.surface_tension_mnm * 0.001;
  const double bc_mt = ferrofluidCriticalFieldMt(kFerroRho, sigma_nm, cfg_.susceptibility);
  const double lambda_mm = ferrofluidCriticalWavelengthMm(kFerroRho, sigma_nm);
  // Map real mm capillary wavelength onto studio dish visual wavenumber (5..9 hexagonal rings across 0.84 m dish!)
  const double k_vis = (2.0 * kPi) / clampD(lambda_mm * 0.0115, 0.065, 0.175);

  double max_h_m = 0.0;
  int spikes_above = 0;

  for (int j = 0; j < kGridN; ++j) {
    const double v = (static_cast<double>(j) / (kGridN - 1) - 0.5) * 2.0;
    const double z = v * kDishRadiusM;
    for (int i = 0; i < kGridN; ++i) {
      const double u = (static_cast<double>(i) / (kGridN - 1) - 0.5) * 2.0;
      const double x = u * kDishRadiusM;
      const double r = std::hypot(x, z);
      const std::size_t idx = static_cast<std::size_t>(j * kGridN + i);

      if (r > kDishRadiusM * 0.985) {
        height_field_[idx] = 0.0f;
        vel_field_[idx] = 0.0f;
        continue;
      }

      // Local dipole + solenoid magnetic field B(x, z)
      const double r_coil = r / kDishRadiusM;
      const double b_sol = eff_b_mt_ * std::exp(-1.15 * r_coil * r_coil);
      const double dx_p = x - static_cast<double>(probe_pos_[0]);
      const double dz_p = z - static_cast<double>(probe_pos_[2]);
      const double d_probe2 = dx_p * dx_p + dz_p * dz_p + 0.025;
      const double b_probe = (cfg_.scenario == FerroLenzScenario::RosensweigDish)
                                 ? (cfg_.magnet_br_t * 3.8 / (d_probe2 * std::sqrt(d_probe2)) * 0.012)
                                 : 0.0;
      const double b_local = b_sol + b_probe;

      // Smooth parabolic dome bulge under magnetic body force + sharp hexagonal Rosensweig cones above B_c!
      const double dish_fade = clampD(1.0 - std::pow(r / (kDishRadiusM * 0.96), 4.0), 0.0, 1.0);
      double target_h = 0.024 * clampD(b_local / 160.0, 0.0, 1.4) * dish_fade;
      if (cfg_.scenario == FerroLenzScenario::FerroBoltHedgehog) {
        // Dramatic magnetized central spire cone climbing up the bolt!
        target_h += 0.24 * std::exp(-(r * r) / (0.13 * 0.13)) * clampD(b_local / 70.0, 0.15, 1.35);
      }

      if (b_local > bc_mt) {
        const double excess = (b_local - bc_mt) / std::max(4.0, bc_mt);
        // True 3-wave hexagonal reciprocal lattice (60-degree Rosensweig pattern!)
        const double px = x - static_cast<double>(probe_pos_[0]) * 0.18;
        const double pz = z - static_cast<double>(probe_pos_[2]) * 0.18;
        const double w1 = std::cos(k_vis * px);
        const double w2 = std::cos(k_vis * (-0.5 * px + 0.8660254 * pz));
        const double w3 = std::cos(k_vis * (-0.5 * px - 0.8660254 * pz));
        const double hex_raw = clampD((w1 + w2 + w3 + 1.5) / 4.5, 0.0, 1.0);
        // Sharpen into pointed conical Rosensweig peaks (power 3.2!)
        const double cone = std::pow(hex_raw, 3.2);
        const double amp = 0.072 * std::pow(clampD(excess, 0.0, 12.0), 0.46) * dish_fade;
        target_h += amp * cone;
      }

      // 2nd-order underdamped magnetic-capillary relaxation (gives lively liquid wobble on B-field changes!)
      const double omega2 = 95.0;
      const double damp = 12.5;
      const double acc = omega2 * (target_h - static_cast<double>(height_field_[idx])) - damp * static_cast<double>(vel_field_[idx]);
      vel_field_[idx] += static_cast<float>(acc * dt);
      height_field_[idx] = static_cast<float>(std::max(0.0, static_cast<double>(height_field_[idx]) + static_cast<double>(vel_field_[idx]) * dt));

      if (height_field_[idx] > max_h_m) max_h_m = height_field_[idx];
      if (height_field_[idx] > 0.055f) ++spikes_above;
    }
  }
  peak_spike_mm_ = max_h_m * 150.0;  // Studio display -> realistic mm ferrofluid spike height (0..22 mm)
  active_spikes_ = std::max(0, spikes_above / 6);

  // 2. Step Faraday-Lenz Eddy-Current Drop Magnets in All 3 Vertical Pipes (Acrylic, Aluminum, Copper)!
  const double sig_cu = copperConductivityAtTemp(cfg_.tube_temp_k);
  const double sig_al = 2.50e7 * (sig_cu / 5.96e7);
  magnets_[0].sigma_s_m = 0.0;
  magnets_[1].sigma_s_m = sig_al;
  magnets_[2].sigma_s_m = sig_cu;

  constexpr double kPipeRadiusM = 0.0215;  // 43 mm OD conducting copper/Al/acrylic lab pipe
  constexpr double kWallThickM = 0.0020;   // 2.0 mm conducting wall thickness
  const int substeps = 16;
  const double sdt = dt / static_cast<double>(substeps);

  for (auto& mag : magnets_) {
    if (mag.landed) continue;
    const double c_lenz = lenzTubeDragCoeff(mag.sigma_s_m, cfg_.magnet_br_t, kPipeRadiusM, kWallThickM);
    for (int s = 0; s < substeps; ++s) {
      // Exact semi-implicit exponential integrator for stiff cryogenic Lenz drag: m*dv/dt = -m*g - c*v!
      const double inv_m = 1.0 / kMagnetMassKg;
      const double gamma = c_lenz * inv_m;
      if (gamma > 1e-4) {
        const double v_term = -kG / gamma;
        mag.vy_ms = v_term + (mag.vy_ms - v_term) * std::exp(-gamma * sdt);
      } else {
        mag.vy_ms -= kG * sdt;
      }
      mag.y_m += mag.vy_ms * sdt;
      mag.drop_time_s += sdt;
      mag.lenz_force_n = c_lenz * std::abs(mag.vy_ms);
      mag.joule_power_w = mag.lenz_force_n * std::abs(mag.vy_ms);
      // Local copper/aluminum ring Joule heating (C_ring ~ 2.2 J/K)
      mag.tube_temp_rise_k += (mag.joule_power_w / 2.2) * sdt;
      if (mag.y_m <= 0.035) {
        mag.y_m = 0.035;
        mag.vy_ms = 0.0;
        mag.lenz_force_n = 0.0;
        mag.joule_power_w = 0.0;
        mag.landed = true;
        break;
      }
    }
  }

  updateSummary();
  return summary_;
}

FerroMeshData FerrofluidLenz3DSolver::buildFerrofluidSurfaceMesh() const {
  FerroMeshData out{};
  const int n = kGridN;
  const std::size_t nv = static_cast<std::size_t>(n * n);
  out.positions.resize(nv * 3u, 0.0f);
  out.normals.resize(nv * 3u, 0.0f);

  const float step_m = static_cast<float>(2.0 * kDishRadiusM / (n - 1));
  for (int j = 0; j < n; ++j) {
    const float z = -static_cast<float>(kDishRadiusM) + static_cast<float>(j) * step_m;
    for (int i = 0; i < n; ++i) {
      const float x = -static_cast<float>(kDishRadiusM) + static_cast<float>(i) * step_m;
      const std::size_t idx = static_cast<std::size_t>(j * n + i);
      const float h = height_field_[idx];
      // Subtle radial lean of tall spikes toward orbiting probe magnet flux lines!
      const float lean_x = (cfg_.scenario == FerroLenzScenario::RosensweigDish)
                               ? (probe_pos_[0] - x) * h * 0.35f : 0.0f;
      const float lean_z = (cfg_.scenario == FerroLenzScenario::RosensweigDish)
                               ? (probe_pos_[2] - z) * h * 0.35f : 0.0f;
      out.positions[idx * 3u + 0u] = x + lean_x;
      out.positions[idx * 3u + 1u] = 0.052f + h;
      out.positions[idx * 3u + 2u] = z + lean_z;

      const int il = std::max(0, i - 1), ir = std::min(n - 1, i + 1);
      const int jd = std::max(0, j - 1), ju = std::min(n - 1, j + 1);
      const float dhdx = (height_field_[static_cast<std::size_t>(j * n + ir)] -
                          height_field_[static_cast<std::size_t>(j * n + il)]) / (2.0f * step_m);
      const float dhdz = (height_field_[static_cast<std::size_t>(ju * n + i)] -
                          height_field_[static_cast<std::size_t>(jd * n + i)]) / (2.0f * step_m);
      const float len = std::sqrt(dhdx * dhdx + 1.0f + dhdz * dhdz);
      out.normals[idx * 3u + 0u] = -dhdx / len;
      out.normals[idx * 3u + 1u] = 1.0f / len;
      out.normals[idx * 3u + 2u] = -dhdz / len;
    }
  }

  out.indices.reserve(static_cast<std::size_t>((n - 1) * (n - 1) * 6));
  for (int j = 0; j < n - 1; ++j) {
    for (int i = 0; i < n - 1; ++i) {
      const float cx = -static_cast<float>(kDishRadiusM) + (static_cast<float>(i) + 0.5f) * step_m;
      const float cz = -static_cast<float>(kDishRadiusM) + (static_cast<float>(j) + 0.5f) * step_m;
      if (std::hypot(cx, cz) > static_cast<float>(kDishRadiusM) * 0.99f) continue;
      const std::uint32_t a = static_cast<std::uint32_t>(j * n + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(n);
      const std::uint32_t d = c + 1u;
      out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(b);
      out.indices.push_back(b); out.indices.push_back(c); out.indices.push_back(d);
    }
  }
  return out;
}

void FerrofluidLenz3DSolver::updateSummary() {
  const double sigma_nm = cfg_.surface_tension_mnm * 0.001;
  const double bc_mt = ferrofluidCriticalFieldMt(kFerroRho, sigma_nm, cfg_.susceptibility);
  const double h_ka_m = (eff_b_mt_ * 0.001) / kMu0 * 0.001;  // kA/m
  const double sig_cu = copperConductivityAtTemp(cfg_.tube_temp_k);
  const double c_cu = lenzTubeDragCoeff(sig_cu, cfg_.magnet_br_t, 0.0215, 0.0020);

  summary_.sim_time_s = sim_time_s_;
  summary_.applied_b_mt = eff_b_mt_;
  summary_.critical_bc_mt = bc_mt;
  summary_.wavelength_mm = ferrofluidCriticalWavelengthMm(kFerroRho, sigma_nm);
  summary_.peak_spike_mm = peak_spike_mm_;
  summary_.magnetization_ka_m = langevinMagnetization(h_ka_m, kFerroMsKaM, cfg_.susceptibility);
  summary_.active_spikes = active_spikes_;
  summary_.supercritical = (eff_b_mt_ > bc_mt);

  summary_.acrylic_fall_s = magnets_[0].drop_time_s;
  summary_.aluminum_fall_s = magnets_[1].drop_time_s;
  summary_.copper_fall_s = magnets_[2].drop_time_s;
  summary_.copper_vterm_ms = (c_cu > 1e-4) ? (kMagnetMassKg * kG / c_cu) : 9.8;
  summary_.peak_lenz_force_n = std::max(magnets_[1].lenz_force_n, magnets_[2].lenz_force_n);
  summary_.peak_eddy_power_w = std::max(magnets_[1].joule_power_w, magnets_[2].joule_power_w);
  summary_.copper_sigma_ms_m = sig_cu * 1.0e-6;

  if (cfg_.scenario == FerroLenzScenario::RosensweigDish) {
    summary_.scenario_name = "Ferrofluid Rosensweig MHD Spikes Dish (EFH1 + Orbiting N52 Probe)";
  } else if (cfg_.scenario == FerroLenzScenario::LenzTripleTubeDrop) {
    summary_.scenario_name = "Lenz Eddy-Current Braking Race (Acrylic vs Aluminum vs Copper Pipe)";
  } else if (cfg_.scenario == FerroLenzScenario::FerroBoltHedgehog) {
    summary_.scenario_name = "Magnetized Steel Bolt Ferrofluid Hedgehog Spire Sculpture";
  } else {
    summary_.scenario_name = "Cryogenic 77K LN2 Copper Pipe Lenz Super-Braking (7.8x sigma_Cu!)";
  }

  if (cfg_.scenario == FerroLenzScenario::LenzTripleTubeDrop ||
      cfg_.scenario == FerroLenzScenario::CryoCopper77KLenz) {
    summary_.regime_label = (cfg_.tube_temp_k <= 110.0) ? "77K CRYO-COPPER ULTRA-SLOW LENZ BRAKE"
                                                        : "FARADAY-LENZ EDDY-CURRENT BRAKING";
    summary_.outcome = "N52 MAGNET FLOATS IN SLOW MOTION INSIDE COPPER PIPE VIA INDUCED EDDY CURRENTS!";
  } else if (summary_.supercritical) {
    summary_.regime_label = "SUPERCRITICAL ROSENSWEIG MHD SPIKES (B > B_c)";
    summary_.outcome = "COWLEY-ROSENSWEIG INSTABILITY -- GLOSSY HEXAGONAL SPIKES LOCKED TO FLUX!";
  } else {
    summary_.regime_label = "SUBCRITICAL MIRROR-FLAT FERROFLUID (B < B_c)";
    summary_.outcome = "RAISE MAGNETIC FIELD ABOVE B_c TO TRIGGER ROSENSWEIG SPIKE BIFURCATION!";
  }
}

std::string FerrofluidLenz3DSolver::statusJson() const {
  char buf[896];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"regime_label\":\"%s\",\"outcome\":\"%s\","
      "\"applied_b_mt\":%.1f,\"critical_bc_mt\":%.1f,\"wavelength_mm\":%.1f,\"peak_spike_mm\":%.1f,"
      "\"magnetization_ka_m\":%.1f,\"active_spikes\":%d,\"supercritical\":%s,"
      "\"acrylic_fall_s\":%.2f,\"aluminum_fall_s\":%.2f,\"copper_fall_s\":%.2f,"
      "\"copper_vterm_ms\":%.3f,\"peak_lenz_force_n\":%.3f,\"peak_eddy_power_w\":%.3f,\"copper_sigma_ms_m\":%.1f}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.regime_label.c_str(),
      summary_.outcome.c_str(), summary_.applied_b_mt, summary_.critical_bc_mt,
      summary_.wavelength_mm, summary_.peak_spike_mm, summary_.magnetization_ka_m,
      summary_.active_spikes, summary_.supercritical ? "true" : "false",
      summary_.acrylic_fall_s, summary_.aluminum_fall_s, summary_.copper_fall_s,
      summary_.copper_vterm_ms, summary_.peak_lenz_force_n, summary_.peak_eddy_power_w,
      summary_.copper_sigma_ms_m);
  return std::string(buf);
}

std::string FerrofluidLenz3DSolver::curveJson() const {
  const double sigma_nm = cfg_.surface_tension_mnm * 0.001;
  const double bc = ferrofluidCriticalFieldMt(kFerroRho, sigma_nm, cfg_.susceptibility);
  std::string out = "{\"b_grid\":[";
  for (int i = 0; i <= 20; ++i) {
    if (i) out.push_back(',');
    char b[20]; std::snprintf(b, sizeof(b), "%d", i * 14); out += b;
  }
  out += "],\"h_mm\":[";
  for (int i = 0; i <= 20; ++i) {
    if (i) out.push_back(',');
    const double bm = i * 14.0;
    const double h = (bm > bc) ? (16.0 * std::pow((bm - bc) / std::max(4.0, bc), 0.46)) : 0.0;
    char b[20]; std::snprintf(b, sizeof(b), "%.2f", std::min(28.0, h)); out += b;
  }
  char tail[128];
  std::snprintf(tail, sizeof(tail), "],\"bc\":%.2f,\"cur_b\":%.1f,\"cur_h\":%.2f,\"v_cu\":%.3f}",
                bc, eff_b_mt_, peak_spike_mm_, summary_.copper_vterm_ms);
  out += tail;
  return out;
}

}  // namespace ms
