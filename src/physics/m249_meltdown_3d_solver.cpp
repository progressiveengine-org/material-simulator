// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/m249_meltdown_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kSigmaSB = 5.670374419e-8;  // Stefan-Boltzmann constant (W/m^2/K^4)
constexpr double kTAmbC = 22.0;

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float clampF(float v, float lo, float hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

// High-temperature yield strength curves (MPa) calibrated to MIL-B-11595E 4150 CMV, Inconel 718, 17-4PH & Ti-6Al-4V!
double barrel4150YieldMpa(double temp_c) noexcept {
  if (temp_c <= 200.0) return 960.0;
  if (temp_c <= 500.0) return 960.0 - (temp_c - 200.0) * 1.05;           // 960 -> 645 MPa
  if (temp_c <= 727.0) return 645.0 - (temp_c - 500.0) * 2.02;           // Sharp drop approaching A_c1 (727 C): 645 -> 186 MPa
  if (temp_c <= 950.0) return std::max(45.0, 186.0 - (temp_c - 727.0) * 0.62);  // Austenitic softening: 186 -> 48 MPa!
  return 42.0;
}

double barrel4150YoungGpa(double temp_c) noexcept {
  return clampD(205.0 * (1.0 - 0.00028 * std::max(0.0, temp_c - 20.0) -
                         0.38 * std::max(0.0, (temp_c - 520.0) / 450.0)),
                48.0, 205.0);
}

double suppressorAlloyYieldMpa(SuppressorAlloyKind a, double temp_c) noexcept {
  if (a == SuppressorAlloyKind::Inconel718) {
    // Superalloy retains massive strength up to ~680 C, then softens steeply past 800-1000 C!
    if (temp_c <= 620.0) return 1030.0 - 0.30 * std::max(0.0, temp_c - 20.0);
    if (temp_c <= 850.0) return 850.0 - (temp_c - 620.0) * 2.25;         // 850 -> 332 MPa
    return std::max(55.0, 332.0 - (temp_c - 850.0) * 1.15);              // 332 -> 102 MPa at 1050 C
  }
  if (a == SuppressorAlloyKind::Stainless174PH) {
    // Precipitation-hardened stainless over-ages and collapses above 560 C!
    if (temp_c <= 420.0) return 1040.0 - 0.48 * std::max(0.0, temp_c - 20.0);
    if (temp_c <= 700.0) return 848.0 - (temp_c - 420.0) * 2.38;         // 848 -> 182 MPa
    return std::max(38.0, 182.0 - (temp_c - 700.0) * 0.65);
  }
  if (a == SuppressorAlloyKind::Titanium6Al4V) {
    // Ti-6Al-4V loses creep strength fast above 500 C + exothermic oxidation above 720 C!
    if (temp_c <= 380.0) return 880.0 - 0.55 * std::max(0.0, temp_c - 20.0);
    if (temp_c <= 680.0) return 682.0 - (temp_c - 380.0) * 1.88;         // 682 -> 118 MPa
    return std::max(28.0, 118.0 - (temp_c - 680.0) * 0.45);
  }
  return 960.0;
}

double suppressorThermalMassMul(SuppressorAlloyKind a) noexcept {
  // Specific heat * density ratio relative to Inconel 718 (Ti-6Al-4V has ~38% lower volumetric heat capacity -> heats FAST!)
  if (a == SuppressorAlloyKind::Titanium6Al4V) return 0.64;
  if (a == SuppressorAlloyKind::Stainless174PH) return 0.92;
  return 1.00;
}

double suppressorConductivityWmk(SuppressorAlloyKind a) noexcept {
  if (a == SuppressorAlloyKind::Titanium6Al4V) return 7.2;   // Poor conductivity concentrates extreme blast-baffle hotspot!
  if (a == SuppressorAlloyKind::Stainless174PH) return 18.0;
  return 14.5;  // Inconel 718
}

}  // namespace

M249ScenarioKind parseM249Scenario(std::string_view name) noexcept {
  if (name == "steel_can_blowout" || name == "steel") return M249ScenarioKind::SteelCanBlowout;
  if (name == "titanium_spark_catastrophe" || name == "titanium") return M249ScenarioKind::TitaniumSparkCatastrophe;
  if (name == "bare_unsuppressed_ref" || name == "bare") return M249ScenarioKind::BareUnsuppressedRef;
  return M249ScenarioKind::Inconel700Belt;
}

SuppressorAlloyKind defaultAlloyForScenario(M249ScenarioKind s) noexcept {
  if (s == M249ScenarioKind::SteelCanBlowout) return SuppressorAlloyKind::Stainless174PH;
  if (s == M249ScenarioKind::TitaniumSparkCatastrophe) return SuppressorAlloyKind::Titanium6Al4V;
  if (s == M249ScenarioKind::BareUnsuppressedRef) return SuppressorAlloyKind::NoneBareMuzzle;
  return SuppressorAlloyKind::Inconel718;
}

M249Meltdown3DSolver::M249Meltdown3DSolver(const M249MeltdownConfig& cfg) {
  reset(cfg);
}

void M249Meltdown3DSolver::reset(const M249MeltdownConfig& cfg) {
  cfg_ = cfg;
  cfg_.target_rounds = clampD(cfg_.target_rounds, 150.0, 1100.0);
  cfg_.base_rpm = clampD(cfg_.base_rpm, 650.0, 950.0);
  cfg_.fire_speed_mul = clampD(cfg_.fire_speed_mul, 0.5, 8.0);
  cfg_.ambient_wind_ms = clampD(cfg_.ambient_wind_ms, 0.0, 5.0);

  sim_time_s_ = 0.0;
  shot_accum_ = 0.0;
  rounds_fired_ = 0;
  gas_tube_temp_c_ = kTAmbC;
  handguard_temp_c_ = kTAmbC;
  handguard_char_ = 0.0;
  creep_droop_tip_m_ = 0.0;
  baffle_erosion_ = 0.0;
  muzzle_flash_ = 0.0;
  recoil_kick_ = 0.0;
  bolt_phase_ = 0.0;
  belt_phase_ = 0.0;
  suppressor_ruptured_ = false;
  rupture_round_ = 0;
  gas_tube_failed_ = false;
  gas_fail_round_ = 0;
  baffle_strike_ = false;
  next_spark_ = 0;
  next_casing_ = 0;
  rng_ = 0x2495A771u;

  node_temp_c_.assign(kAxialNodes, kTAmbC);
  node_creep_bulge_.assign(kAxialNodes, 0.0);
  node_damage_.assign(kAxialNodes, 0.0);
  node_droop_m_.assign(kAxialNodes, 0.0);
  axial_rgba32f_.assign(kAxialNodes * 4, 0.0f);

  sparks_.assign(kMaxSparks, M249SparkParticle3D{});
  casings_.assign(kMaxCasings, M249BrassCasing3D{});
  const std::size_t n_smoke = static_cast<std::size_t>(kSmokeNx * kSmokeNy * kSmokeNz);
  smoke_dens_.assign(n_smoke, 0.0f);
  smoke_heat_.assign(n_smoke, 0.0f);
  smoke_rgba3d_.assign(n_smoke * 4u, 0u);

  updateSummary();
}

void M249Meltdown3DSolver::updateLiveControls(const M249MeltdownConfig& cfg) {
  cfg_.target_rounds = clampD(cfg_.target_rounds, 150.0, 1100.0);
  cfg_.base_rpm = clampD(cfg_.base_rpm, 650.0, 950.0);
  cfg_.fire_speed_mul = clampD(cfg_.fire_speed_mul, 0.5, 8.0);
  cfg_.ambient_wind_ms = clampD(cfg_.ambient_wind_ms, 0.0, 5.0);
  cfg_.cutaway_baffles = cfg.cutaway_baffles;
}

void M249Meltdown3DSolver::triggerExtraBurst(int extra_rounds) {
  cfg_.target_rounds = clampD(static_cast<double>(rounds_fired_ + std::max(50, extra_rounds)), 150.0, 1200.0);
}

void M249Meltdown3DSolver::applyShotEnergy() {
  ++rounds_fired_;
  const bool has_can = (cfg_.alloy != SuppressorAlloyKind::NoneBareMuzzle);
  // Suppressor traps superheated propellant gas -> +28% barrel bore heating (until tube ruptures and vents pressure!)
  const double backp_mul = (has_can && !suppressor_ruptured_) ? 1.28 : (has_can ? 1.08 : 1.00);

  // 1. Deposit 5.56x45mm M855 convective bore heating across 4150 CMV barrel nodes 0..29 (calibrated ~1.2-1.7 C/rd at throat!)
  for (int i = 0; i < kBarrelNodes; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kBarrelNodes - 1);
    const double throat = 0.94 * std::exp(-std::pow((u - 0.12) / 0.19, 2.0));
    const double gas_port = 0.36 * std::exp(-std::pow((u - 0.60) / 0.10, 2.0));
    const double muzzle_trap = (has_can && !suppressor_ruptured_) ? (0.32 * std::exp(-std::pow((u - 0.96) / 0.16, 2.0))) : 0.0;
    const double dT = (0.48 + throat + gas_port + muzzle_trap) * backp_mul;
    node_temp_c_[i] = std::min(1180.0, node_temp_c_[i] + dT);
  }

  // 2. Gas cylinder / piston under the barrel absorbs superheated 55,000 PSI tapped gas (+42% when suppressed!)
  const double gas_dT = (has_can && !suppressor_ruptured_) ? 1.54 : 0.96;
  gas_tube_temp_c_ = std::min(1140.0, gas_tube_temp_c_ + gas_dT);

  // 3. Suppressor blast chamber & 6 internal baffles (nodes 30..47) absorb fierce unburnt-powder jet impingement!
  if (has_can) {
    const double inv_mass = 1.0 / suppressorThermalMassMul(cfg_.alloy);
    const double vent_mul = suppressor_ruptured_ ? 0.50 : 1.0;
    for (int i = kBarrelNodes; i < kAxialNodes; ++i) {
      const double w = static_cast<double>(i - kBarrelNodes) / static_cast<double>(kAxialNodes - kBarrelNodes - 1);
      const double blast = 1.18 * std::exp(-std::pow((w - 0.24) / 0.22, 2.0));
      const double baffle_stack = 0.72 * (1.0 - 0.28 * w);
      const double ti_exo = (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V && node_temp_c_[i] > 680.0)
                                ? (0.0052 * (node_temp_c_[i] - 680.0))
                                : 0.0;
      const double dT = (blast + baffle_stack) * inv_mass * vent_mul + ti_exo;
      node_temp_c_[i] = std::min(1360.0, node_temp_c_[i] + dT);
    }

    // Internal blast pressure hoop stress (MPa) vs alloy high-temperature yield strength -> radial creep & blowout!
    const double t_blast = std::max(node_temp_c_[33], node_temp_c_[34]);
    const double sy = suppressorAlloyYieldMpa(cfg_.alloy, t_blast);
    // Peak blast-chamber dynamic hoop stress (~220 MPa normal, rises to 310 MPa if barrel droop causes baffle grazing!)
    const double droop_mm = std::abs(node_droop_m_[kBarrelNodes - 1]) * 1000.0;
    if (droop_mm > 9.5 && !baffle_strike_) {
      baffle_strike_ = true;
    }
    const double hoop_mpa = (suppressor_ruptured_ ? 45.0 : 215.0) + (baffle_strike_ ? 135.0 : 0.0);
    // Baffle aperture erosion accelerates dramatically once alloy softens below 380 MPa!
    const double erode_rate = 0.00028 + 0.0038 * std::pow(clampD(hoop_mpa / std::max(25.0, sy), 0.0, 3.0), 2.4);
    baffle_erosion_ = clampD(baffle_erosion_ + erode_rate, 0.0, 1.0);

    for (int i = kBarrelNodes; i < kAxialNodes; ++i) {
      const double si = suppressorAlloyYieldMpa(cfg_.alloy, node_temp_c_[i]);
      const double ratio = hoop_mpa / std::max(25.0, si);
      if (ratio > 0.58) {
        const double creep_inc = 0.000018 * std::pow(ratio - 0.55, 2.2);
        node_creep_bulge_[i] = std::min(0.011, node_creep_bulge_[i] + creep_inc);
        node_damage_[i] = clampD(node_damage_[i] + 0.0085 * std::pow(ratio - 0.55, 2.0), 0.0, 1.0);
      }
    }

    // Catastrophic suppressor tube rupture / blowout when damage at blast zone crosses 1.0!
    if (!suppressor_ruptured_ && (node_damage_[33] >= 0.99 || node_damage_[34] >= 0.99)) {
      suppressor_ruptured_ = true;
      rupture_round_ = rounds_fired_;
      // Burst of glowing molten baffle fragments & sparks!
      for (int k = 0; k < 28; ++k) {
        auto& sp = sparks_[static_cast<std::size_t>(next_spark_ % kMaxSparks)];
        ++next_spark_;
        sp.active = true;
        sp.x = 0.54f + static_cast<float>((nextRand01(rng_) - 0.5) * 0.06);
        sp.y = 0.255f + static_cast<float>(node_droop_m_[kBarrelNodes - 1]);
        sp.z = 0.0f;
        const double ang = nextRand01(rng_) * 6.28318;
        const double r_spd = 1.6 + nextRand01(rng_) * 2.8;
        sp.vx = static_cast<float>(0.8 + nextRand01(rng_) * 2.2);
        sp.vy = static_cast<float>(std::sin(ang) * r_spd + 0.8);
        sp.vz = static_cast<float>(std::cos(ang) * r_spd);
        sp.life = 0.55f + static_cast<float>(nextRand01(rng_) * 0.65);
        sp.temp_c = (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V) ? 1650.0f : 1180.0f;
        sp.is_titanium = (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V);
      }
    }
  }

  // Gas cylinder burn-through check (thin wall fails above ~1045 C during extreme extended 800+ round abuse)
  if (!gas_tube_failed_ && gas_tube_temp_c_ > 1045.0 && rounds_fired_ > 780) {
    gas_tube_failed_ = true;
    gas_fail_round_ = rounds_fired_;
  }

  // Visual firing transients: muzzle flash, bolt kick, brass casing ejection & spark stream!
  muzzle_flash_ = 1.0;
  recoil_kick_ = 0.008;
  belt_phase_ += 1.0;

  // Spawn spinning ejected 5.56mm brass casing flying right-downward from ejection port (x ~ -0.14, y ~ 0.24, z ~ +0.04)
  {
    auto& c = casings_[static_cast<std::size_t>(next_casing_ % kMaxCasings)];
    ++next_casing_;
    c.active = true;
    c.x = -0.14f + static_cast<float>((nextRand01(rng_) - 0.5) * 0.015);
    c.y = 0.235f;
    c.z = 0.042f;
    c.vx = static_cast<float>(-0.35 + (nextRand01(rng_) - 0.5) * 0.28);
    c.vy = static_cast<float>(0.42 + nextRand01(rng_) * 0.35);
    c.vz = static_cast<float>(0.75 + nextRand01(rng_) * 0.55);
    c.rx = static_cast<float>(nextRand01(rng_) * 6.28);
    c.ry = static_cast<float>(nextRand01(rng_) * 6.28);
    c.rz = static_cast<float>(nextRand01(rng_) * 6.28);
    c.age = 0.0f;
  }

  // Spawn glowing muzzle / baffle-erosion sparks (intense white sparks for Ti-6Al-4V, orange sparks for hot steel/Inconel!)
  const double peak_can = has_can ? node_temp_c_[34] : node_temp_c_[28];
  const bool emit_sparks = (peak_can > 420.0) || suppressor_ruptured_ || (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V && peak_can > 280.0);
  if (emit_sparks) {
    const int n_sp = suppressor_ruptured_ ? 4 : ((cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V && peak_can > 520.0) ? 4 : 2);
    for (int k = 0; k < n_sp; ++k) {
      auto& sp = sparks_[static_cast<std::size_t>(next_spark_ % kMaxSparks)];
      ++next_spark_;
      sp.active = true;
      const bool from_crack = suppressor_ruptured_ && (k % 2 == 0);
      sp.x = from_crack ? 0.54f : (has_can ? 0.65f : 0.47f);
      sp.y = 0.255f + static_cast<float>(node_droop_m_[kAxialNodes - 1]);
      sp.z = 0.0f;
      if (from_crack) {
        const double ang = (nextRand01(rng_) - 0.5) * 3.14;
        sp.vx = static_cast<float>(0.5 + nextRand01(rng_) * 1.4);
        sp.vy = static_cast<float>(0.9 + nextRand01(rng_) * 1.9);
        sp.vz = static_cast<float>(std::sin(ang) * 2.1);
      } else {
        sp.vx = static_cast<float>(2.4 + nextRand01(rng_) * 2.6);
        sp.vy = static_cast<float>((nextRand01(rng_) - 0.45) * 0.95);
        sp.vz = static_cast<float>((nextRand01(rng_) - 0.5) * 0.95);
      }
      sp.life = 0.30f + static_cast<float>(nextRand01(rng_) * 0.48);
      sp.temp_c = (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V) ? 1600.0f : static_cast<float>(peak_can + 220.0);
      sp.is_titanium = (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V);
    }
  }
}

void M249Meltdown3DSolver::stepThermalAndCreep(double dt_phys) {
  const bool has_can = (cfg_.alloy != SuppressorAlloyKind::NoneBareMuzzle);
  // 1. Axial 1D Heat Conduction + Stefan-Boltzmann Thermal Radiation + Natural/Wind Convection across 48 nodes!
  std::array<double, kAxialNodes> next_t{};
  const double dx_b = 0.465 / static_cast<double>(kBarrelNodes);
  const double dx_s = 0.175 / static_cast<double>(kAxialNodes - kBarrelNodes);
  const double alpha_4150 = 1.05e-5;  // Thermal diffusivity of 4150 CMV steel (m^2/s)
  const double alpha_can = suppressorConductivityWmk(cfg_.alloy) / (8200.0 * 440.0 * suppressorThermalMassMul(cfg_.alloy));

  for (int i = 0; i < kAxialNodes; ++i) {
    const double ti = node_temp_c_[i];
    const double t_left = (i > 0) ? node_temp_c_[i - 1] : (0.75 * ti + 0.25 * kTAmbC);
    const double t_right = (i + 1 < kAxialNodes) ? node_temp_c_[i + 1] : ti;
    const bool in_can = (i >= kBarrelNodes);
    const double dx = in_can ? dx_s : dx_b;
    const double alpha = in_can ? alpha_can : alpha_4150;
    const double cond = alpha * (t_left - 2.0 * ti + t_right) / (dx * dx);

    // Radiative (eps * sigma * T^4) + convective cooling (suppressed barrel inside heatshield cools slower!)
    const double tk = ti + 273.15;
    const double tambk = kTAmbC + 273.15;
    const double eps = in_can ? 0.78 : 0.72;
    const double rad_loss = eps * kSigmaSB * (std::pow(tk, 4.0) - std::pow(tambk, 4.0));
    const double h_conv = (14.0 + 6.5 * cfg_.ambient_wind_ms) * (in_can ? 1.1 : 0.85);
    const double conv_loss = h_conv * (ti - kTAmbC);
    // Surface-area-to-heat-capacity factor (1 / (rho * cp * thickness_eff))
    const double thick_eff = in_can ? (0.0042 * suppressorThermalMassMul(cfg_.alloy)) : 0.0058;
    const double inv_cap = 1.0 / (7850.0 * 475.0 * thick_eff);

    double t_new = ti + (cond - (rad_loss + conv_loss) * inv_cap) * dt_phys;
    if (!has_can && in_can) t_new = kTAmbC;
    next_t[static_cast<std::size_t>(i)] = clampD(t_new, kTAmbC, 1400.0);
  }
  for (int i = 0; i < kAxialNodes; ++i) node_temp_c_[i] = next_t[static_cast<std::size_t>(i)];

  // 2. Gas tube cooling + Polymer handguard radiative/conductive heating (from hot barrel & glowing gas cylinder!)
  const double t_mid_barrel = 0.5 * (node_temp_c_[10] + node_temp_c_[16]);
  const double tk_g = gas_tube_temp_c_ + 273.15;
  const double gas_cool = (0.76 * kSigmaSB * (std::pow(tk_g, 4.0) - std::pow(kTAmbC + 273.15, 4.0)) + 20.0 * (gas_tube_temp_c_ - kTAmbC)) / (7850.0 * 475.0 * 0.0022);
  gas_tube_temp_c_ = clampD(gas_tube_temp_c_ - gas_cool * dt_phys, kTAmbC, 1250.0);

  const double hg_drive = 0.55 * t_mid_barrel + 0.45 * gas_tube_temp_c_;
  const double hg_flux = 0.048 * (hg_drive - handguard_temp_c_) - 0.012 * (handguard_temp_c_ - kTAmbC);
  handguard_temp_c_ = clampD(handguard_temp_c_ + hg_flux * dt_phys, kTAmbC, 720.0);
  if (handguard_temp_c_ > 340.0) {
    handguard_char_ = clampD(handguard_char_ + 0.045 * ((handguard_temp_c_ - 340.0) / 180.0) * dt_phys, 0.0, 1.0);
  }

  // 3. Cantilever 4150 CMV Barrel Elastic + Thermal Creep Droop (gravity + cantilevered 580 g suppressor nose weight!)
  double t_hot_avg = 0.0;
  for (int i = 4; i < 24; ++i) t_hot_avg += node_temp_c_[i];
  t_hot_avg /= 20.0;
  const double E_gpa = barrel4150YoungGpa(t_hot_avg);
  const double sy_b = barrel4150YieldMpa(t_hot_avg);
  const double nose_load_mul = has_can ? 2.45 : 1.0;  // Heavy suppressor doubles cantilever bending moment at barrel root!
  // Elastic sag (tiny when cold, ~1-2 mm when hot) + permanent Norton power-law thermal creep once barrel crosses 580 C!
  const double elastic_tip_m = 0.00055 * nose_load_mul * (205.0 / std::max(45.0, E_gpa));
  if (t_hot_avg > 540.0) {
    const double soft = clampD((t_hot_avg - 540.0) / 260.0, 0.0, 2.5);
    const double creep_rate = 0.00018 * nose_load_mul * soft * soft * (960.0 / std::max(55.0, sy_b));
    creep_droop_tip_m_ = std::min(0.030, creep_droop_tip_m_ + creep_rate * dt_phys);
  }
  const double total_tip_m = elastic_tip_m + creep_droop_tip_m_;

  // Distribute realistic cantilever deflection curve y(x) = -delta * (x/L)^2.15 along barrel & rigid tangent along suppressor!
  for (int i = 0; i < kAxialNodes; ++i) {
    if (i < kBarrelNodes) {
      const double u = static_cast<double>(i) / static_cast<double>(kBarrelNodes - 1);
      node_droop_m_[i] = -total_tip_m * std::pow(u, 2.15);
    } else {
      // Suppressor extends rigidly along the drooped muzzle slope!
      const double slope = -2.15 * total_tip_m / 0.465;
      const double s_ext = (static_cast<double>(i - (kBarrelNodes - 1)) / static_cast<double>(kAxialNodes - kBarrelNodes)) * 0.175;
      node_droop_m_[i] = -total_tip_m + slope * s_ext;
    }
  }

  // Pack 48x1 GL_RGBA32F state texture for GPU blackbody & oxidation shader!
  for (int i = 0; i < kAxialNodes; ++i) {
    const std::size_t o = static_cast<std::size_t>(i) * 4u;
    axial_rgba32f_[o + 0u] = static_cast<float>(node_temp_c_[i]);
    axial_rgba32f_[o + 1u] = static_cast<float>(node_creep_bulge_[i] * 1000.0);  // mm
    axial_rgba32f_[o + 2u] = static_cast<float>(node_damage_[i]);
    axial_rgba32f_[o + 3u] = static_cast<float>(node_droop_m_[i]);
  }
}

void M249Meltdown3DSolver::stepParticlesAndSmoke(double dt_vis) {
  const float fdt = static_cast<float>(dt_vis);
  muzzle_flash_ = std::max(0.0, muzzle_flash_ - 14.0 * dt_vis);
  recoil_kick_ *= std::exp(-28.0 * dt_vis);

  // Step flying molten sparks & titanium slag
  for (auto& sp : sparks_) {
    if (!sp.active) continue;
    sp.life -= fdt;
    if (sp.life <= 0.0f) { sp.active = false; continue; }
    sp.vy -= 9.81f * fdt;
    sp.vx *= (1.0f - 0.8f * fdt);
    sp.vz *= (1.0f - 0.8f * fdt);
    sp.x += sp.vx * fdt; sp.y += sp.vy * fdt; sp.z += sp.vz * fdt;
    if (sp.y < 0.008f) {
      sp.y = 0.008f;
      sp.vy = -sp.vy * 0.35f;
      sp.vx *= 0.65f; sp.vz *= 0.65f;
    }
  }

  // Step spinning ejected 5.56mm brass casings landing on the range bench (y = 0.008)
  for (auto& c : casings_) {
    if (!c.active) continue;
    c.age += fdt;
    if (c.age > 3.5f) { c.active = false; continue; }
    if (c.y > 0.009f || c.vy > 0.02f) {
      c.vy -= 9.81f * fdt;
      c.x += c.vx * fdt; c.y += c.vy * fdt; c.z += c.vz * fdt;
      c.rx += 18.0f * fdt; c.ry += 12.0f * fdt;
      if (c.y <= 0.009f) {
        c.y = 0.009f;
        if (std::abs(c.vy) > 0.18f) {
          c.vy = -c.vy * 0.32f;
          c.vx *= 0.55f; c.vz *= 0.55f;
        } else {
          c.vy = 0.0f; c.vx = 0.0f; c.vz = 0.0f;
        }
      }
    }
  }

  // Advect 3D volumetric gunsmoke + glowing handguard fire + suppressor smoke plume (24x20x16 GPU GL_TEXTURE_3D!)
  // Volume box maps x in [-0.15..+0.88], y in [0.16..0.72], z in [-0.30..+0.30]
  const int nx = kSmokeNx, ny = kSmokeNy, nz = kSmokeNz;
  std::vector<float> next_d(smoke_dens_.size(), 0.0f);
  std::vector<float> next_h(smoke_heat_.size(), 0.0f);

  auto idx3 = [](int x, int y, int z) noexcept -> std::size_t {
    return static_cast<std::size_t>((z * kSmokeNy + y) * kSmokeNx + x);
  };

  const double wind_vx = 0.16 * cfg_.ambient_wind_ms;
  const double rise_vy = 0.68;
  for (int z = 0; z < nz; ++z) {
    for (int y = 0; y < ny; ++y) {
      for (int x = 0; x < nx; ++x) {
        const float swirl = 0.12f * std::sin(static_cast<float>(sim_time_s_ * 3.2 + y * 0.7 + x * 0.4));
        const float sx = clampF(static_cast<float>(x) - static_cast<float>(wind_vx * dt_vis * 18.0), 0.0f, static_cast<float>(nx - 1));
        const float sy = clampF(static_cast<float>(y) - static_cast<float>(rise_vy * dt_vis * 24.0), 0.0f, static_cast<float>(ny - 1));
        const float sz = clampF(static_cast<float>(z) - swirl, 0.0f, static_cast<float>(nz - 1));
        const int x0 = static_cast<int>(sx), y0 = static_cast<int>(sy), z0 = static_cast<int>(sz);
        const int x1 = std::min(nx - 1, x0 + 1), y1 = std::min(ny - 1, y0 + 1), z1 = std::min(nz - 1, z0 + 1);
        const float fx = sx - x0, fy = sy - y0, fz = sz - z0;

        auto sample3 = [&](const std::vector<float>& f) {
          const float c000 = f[idx3(x0, y0, z0)], c100 = f[idx3(x1, y0, z0)];
          const float c010 = f[idx3(x0, y1, z0)], c110 = f[idx3(x1, y1, z0)];
          const float c001 = f[idx3(x0, y0, z1)], c101 = f[idx3(x1, y0, z1)];
          const float c011 = f[idx3(x0, y1, z1)], c111 = f[idx3(x1, y1, z1)];
          const float c00 = c000 + (c100 - c000) * fx, c10 = c010 + (c110 - c010) * fx;
          const float c01 = c001 + (c101 - c001) * fx, c11 = c011 + (c111 - c011) * fx;
          const float c0 = c00 + (c10 - c00) * fy, c1 = c01 + (c11 - c01) * fy;
          return c0 + (c1 - c0) * fz;
        };

        const std::size_t id = idx3(x, y, z);
        next_d[id] = sample3(smoke_dens_) * static_cast<float>(std::exp(-0.85 * dt_vis));
        next_h[id] = sample3(smoke_heat_) * static_cast<float>(std::exp(-2.8 * dt_vis));
      }
    }
  }

  // Inject realistic smoke & open flames from:
  //   1. Burning polymer handguard (x ~ 0.14..0.28 -> ix 7..10, y ~ 0.25 -> iy 3..4)
  //   2. Glowing barrel heatshield & gas block (ix 11..15)
  //   3. Superheated suppressor & rupture blowout / muzzle propellant gas (ix 16..21)!
  auto inject = [&](int cx, int cy, int cz, float dens, float heat) {
    for (int dz = -1; dz <= 1; ++dz) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int xx = cx + dx, yy = cy + dy, zz = cz + dz;
          if (xx < 1 || xx >= nx - 1 || yy < 1 || yy >= ny - 1 || zz < 1 || zz >= nz - 1) continue;
          const float w = 1.0f / (1.0f + 0.65f * static_cast<float>(dx * dx + dy * dy + dz * dz));
          const std::size_t id = idx3(xx, yy, zz);
          next_d[id] = clampF(next_d[id] + dens * w, 0.0f, 1.0f);
          next_h[id] = clampF(next_h[id] + heat * w, 0.0f, 1.0f);
        }
      }
    }
  };

  const int midZ = nz / 2;
  if (handguard_temp_c_ > 220.0) {
    const float hg_s = static_cast<float>(clampD((handguard_temp_c_ - 220.0) / 260.0, 0.0, 1.0));
    const float hg_flame = (handguard_temp_c_ > 375.0) ? static_cast<float>(clampD((handguard_temp_c_ - 375.0) / 140.0, 0.0, 1.0)) : 0.0f;
    inject(8, 3, midZ, 0.35f * hg_s, 0.72f * hg_flame);
    inject(10, 3, midZ, 0.32f * hg_s, 0.65f * hg_flame);
  }
  const double b_peak = node_temp_c_[15];
  if (b_peak > 320.0) {
    const float bs = static_cast<float>(clampD((b_peak - 320.0) / 480.0, 0.0, 1.0));
    inject(13, 4, midZ, 0.24f * bs, 0.25f * bs);
  }
  const bool has_can = (cfg_.alloy != SuppressorAlloyKind::NoneBareMuzzle);
  const double can_t = has_can ? node_temp_c_[34] : node_temp_c_[28];
  if (can_t > 240.0 || muzzle_flash_ > 0.1) {
    const float cs = static_cast<float>(clampD((can_t - 220.0) / 550.0, 0.12, 1.0));
    const float ch = suppressor_ruptured_ ? 0.92f : static_cast<float>(clampD((can_t - 620.0) / 420.0, 0.0, 0.65) + 0.35 * muzzle_flash_);
    inject(has_can ? 18 : 16, 4, midZ, 0.38f * cs, ch * 0.75f);
    if (suppressor_ruptured_) {
      inject(17, 5, midZ, 0.55f, 0.98f);
    }
  }

  smoke_dens_.swap(next_d);
  smoke_heat_.swap(next_h);

  // Pack RGBA8 3D volume texture: R=smokeDensity, G=flameHeat, B=sootDarkness, A=255
  for (std::size_t i = 0; i < smoke_dens_.size(); ++i) {
    const float d = clampF(smoke_dens_[i], 0.0f, 1.0f);
    const float h = clampF(smoke_heat_[i], 0.0f, 1.0f);
    // Burning polymer handguard makes darker oily soot; gunsmoke is grey-white!
    const float soot = clampF(0.28f + 0.58f * static_cast<float>(handguard_char_), 0.0f, 1.0f);
    smoke_rgba3d_[i * 4u + 0u] = static_cast<std::uint8_t>(d * 255.0f);
    smoke_rgba3d_[i * 4u + 1u] = static_cast<std::uint8_t>(h * 255.0f);
    smoke_rgba3d_[i * 4u + 2u] = static_cast<std::uint8_t>(soot * 255.0f);
    smoke_rgba3d_[i * 4u + 3u] = 255u;
  }
}

M249MeltdownSummary M249Meltdown3DSolver::step(double dt_s) {
  const double dt_vis = clampD(dt_s, 1e-4, 0.035);
  const double dt_phys = dt_vis * cfg_.fire_speed_mul;
  sim_time_s_ += dt_phys;

  const bool has_can = (cfg_.alloy != SuppressorAlloyKind::NoneBareMuzzle);
  // Suppressor backpressure accelerates M249 cyclic rate from 800 RPM -> ~905 RPM until gas tube fails!
  const double eff_rpm = cfg_.base_rpm * ((has_can && !suppressor_ruptured_) ? 1.13 : 1.0) * (gas_tube_failed_ ? 0.0 : 1.0);
  const bool can_fire = (rounds_fired_ < static_cast<int>(cfg_.target_rounds)) && !gas_tube_failed_;

  if (can_fire && eff_rpm > 1.0) {
    const double rps = eff_rpm / 60.0;
    shot_accum_ += rps * dt_phys;
    bolt_phase_ += rps * dt_vis * 6.28318;
    int shots_this_step = 0;
    while (shot_accum_ >= 1.0 && rounds_fired_ < static_cast<int>(cfg_.target_rounds) && !gas_tube_failed_ && shots_this_step < 12) {
      shot_accum_ -= 1.0;
      applyShotEnergy();
      ++shots_this_step;
    }
  }

  stepThermalAndCreep(dt_phys);
  stepParticlesAndSmoke(dt_vis);
  updateSummary();
  return summary_;
}

void M249Meltdown3DSolver::updateSummary() {
  const bool has_can = (cfg_.alloy != SuppressorAlloyKind::NoneBareMuzzle);
  double b_peak = kTAmbC, can_peak = kTAmbC, max_bulge = 0.0;
  for (int i = 0; i < kBarrelNodes; ++i) b_peak = std::max(b_peak, node_temp_c_[i]);
  for (int i = kBarrelNodes; i < kAxialNodes; ++i) {
    can_peak = std::max(can_peak, node_temp_c_[i]);
    max_bulge = std::max(max_bulge, node_creep_bulge_[i] * 1000.0);
  }

  const double sy_b = barrel4150YieldMpa(b_peak);
  const double sy_c = has_can ? suppressorAlloyYieldMpa(cfg_.alloy, can_peak) : 960.0;
  const double droop_mm = std::abs(node_droop_m_[kBarrelNodes - 1]) * 1000.0;
  const double eff_rpm = cfg_.base_rpm * ((has_can && !suppressor_ruptured_) ? 1.13 : 1.0) * (gas_tube_failed_ ? 0.0 : 1.0);

  // Accuracy dispersion: 2.5 MOA cold -> balloons past 18 MOA when throat softens & baffles erode/strike!
  const double moa = 2.5 + 0.012 * std::pow(std::max(0.0, b_peak - 380.0), 1.25) + droop_mm * 0.95 + (baffle_strike_ ? 14.0 : 0.0);
  // Open-bolt cook-off countdown if a round stops in the glowing chamber (>210 C nitrocellulose threshold)
  const double ch_t = node_temp_c_[2];
  const double cook_s = (ch_t < 210.0) ? 999.0 : clampD(140.0 * std::exp(-(ch_t - 210.0) / 115.0), 0.6, 180.0);

  summary_.sim_time_s = sim_time_s_;
  summary_.rounds_fired = rounds_fired_;
  summary_.target_rounds = static_cast<int>(cfg_.target_rounds);
  summary_.effective_rpm = eff_rpm;
  summary_.firing_active = (rounds_fired_ < summary_.target_rounds) && !gas_tube_failed_;
  summary_.chamber_temp_c = ch_t;
  summary_.barrel_peak_temp_c = b_peak;
  summary_.gas_tube_temp_c = gas_tube_temp_c_;
  summary_.suppressor_peak_temp_c = has_can ? can_peak : b_peak;
  summary_.handguard_temp_c = handguard_temp_c_;
  summary_.handguard_burning = (handguard_temp_c_ > 375.0);
  summary_.barrel_yield_mpa = sy_b;
  summary_.barrel_yield_pct = (sy_b / 960.0) * 100.0;
  summary_.suppressor_yield_mpa = sy_c;
  summary_.suppressor_hoop_mpa = has_can ? (suppressor_ruptured_ ? 45.0 : (215.0 + (baffle_strike_ ? 135.0 : 0.0))) : 0.0;
  summary_.barrel_droop_mm = droop_mm;
  summary_.tube_bulge_mm = max_bulge;
  summary_.baffle_erosion_pct = baffle_erosion_ * 100.0;
  summary_.dispersion_moa = moa;
  summary_.cookoff_time_s = cook_s;
  summary_.suppressor_ruptured = suppressor_ruptured_;
  summary_.rupture_round = rupture_round_;
  summary_.gas_tube_failed = gas_tube_failed_;
  summary_.gas_fail_round = gas_fail_round_;
  summary_.baffle_strike = baffle_strike_;

  if (cfg_.alloy == SuppressorAlloyKind::Inconel718) summary_.alloy_name = "Inconel 718 Superalloy (Full-Auto Rated)";
  else if (cfg_.alloy == SuppressorAlloyKind::Stainless174PH) summary_.alloy_name = "17-4PH Stainless Steel (Rifle Can)";
  else if (cfg_.alloy == SuppressorAlloyKind::Titanium6Al4V) summary_.alloy_name = "Ti-6Al-4V Titanium (Lightweight / Pyrophoric)";
  else summary_.alloy_name = "None (Bare M249 Flash Hider Control)";

  if (cfg_.scenario == M249ScenarioKind::SteelCanBlowout) {
    summary_.scenario_name = "M249 SAW + 17-4PH Stainless Suppressor: Thermal Tube Split & Blowout";
  } else if (cfg_.scenario == M249ScenarioKind::TitaniumSparkCatastrophe) {
    summary_.scenario_name = "M249 SAW + Ti-6Al-4V Titanium Suppressor: Pyrophoric Spark Meltdown";
  } else if (cfg_.scenario == M249ScenarioKind::BareUnsuppressedRef) {
    summary_.scenario_name = "M249 SAW Bare Flash Hider (Control): 750 Rounds Without Suppressor Heat Trap";
  } else {
    summary_.scenario_name = "M249 SAW + Inconel 718 Suppressor: 750-Round Continuous Belt Meltdown";
  }

  if (suppressor_ruptured_) {
    summary_.failure_stage = "CATASTROPHIC SUPPRESSOR RUPTURE & BAFFLE MELTDOWN!";
    summary_.outcome = "SUPPRESSOR WALL FAILED ABOVE THERMAL YIELD -> TUBE SPLIT, RADIAL FIRE JETS & MOLTEN SPARKS!";
  } else if (gas_tube_failed_) {
    summary_.failure_stage = "GAS CYLINDER BURN-THROUGH — ACTION STOPPED!";
    summary_.outcome = "SUPERHEATED GAS CYLINDER (>1035 C) VENTED PRESSURE -> M249 CYCLING HALTED!";
  } else if (b_peak > 727.0) {
    summary_.failure_stage = "4150 STEEL PAST A_c1 (727 C) — WHITE-ORANGE GLOW & CREEP BARREL DROOP!";
    summary_.outcome = "BARREL SOFTENED -80%, HANDGUARD AFLAME, MUZZLE DROOPING UNDER WHITE-HOT SUPPRESSOR!";
  } else if (summary_.handguard_burning) {
    summary_.failure_stage = "CHERRY-ORANGE INCANDESCENCE & POLYMER HANDGUARD IGNITION!";
    summary_.outcome = "HANDGUARD MELTING & BURNING (>380 C) WHILE SUPPRESSOR BAFFLES GLOW BRIGHT ORANGE!";
  } else if (can_peak > 500.0 || b_peak > 500.0) {
    summary_.failure_stage = "VISIBLE CHERRY-RED INCANDESCENCE (>520 C)";
    summary_.outcome = "BLAST BAFFLE & GAS TUBE GLOWING CHERRY RED — THERMAL SOFTENING ACCELERATING!";
  } else {
    summary_.failure_stage = "RAPID HEATING & BLUE-VIOLET OXIDE TEMPERING";
    summary_.outcome = "BELT FEEDING AT HIGH CYCLIC RATE — WATCH HEAT-TINT OXIDE SHIFT INTO RED-HOT GLOW!";
  }
}

std::string M249Meltdown3DSolver::statusJson() const {
  char buf[1400];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"alloy_name\":\"%s\","
      "\"failure_stage\":\"%s\",\"outcome\":\"%s\","
      "\"rounds_fired\":%d,\"target_rounds\":%d,\"effective_rpm\":%.0f,\"firing_active\":%s,"
      "\"chamber_temp_c\":%.0f,\"barrel_peak_temp_c\":%.0f,\"gas_tube_temp_c\":%.0f,"
      "\"suppressor_peak_temp_c\":%.0f,\"handguard_temp_c\":%.0f,\"handguard_burning\":%s,"
      "\"barrel_yield_mpa\":%.0f,\"barrel_yield_pct\":%.1f,\"suppressor_yield_mpa\":%.0f,"
      "\"barrel_droop_mm\":%.1f,\"tube_bulge_mm\":%.1f,\"baffle_erosion_pct\":%.1f,"
      "\"dispersion_moa\":%.1f,\"cookoff_time_s\":%.1f,"
      "\"suppressor_ruptured\":%s,\"rupture_round\":%d,\"gas_tube_failed\":%s,\"baffle_strike\":%s}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.alloy_name.c_str(),
      summary_.failure_stage.c_str(), summary_.outcome.c_str(),
      summary_.rounds_fired, summary_.target_rounds, summary_.effective_rpm,
      summary_.firing_active ? "true" : "false",
      summary_.chamber_temp_c, summary_.barrel_peak_temp_c, summary_.gas_tube_temp_c,
      summary_.suppressor_peak_temp_c, summary_.handguard_temp_c,
      summary_.handguard_burning ? "true" : "false",
      summary_.barrel_yield_mpa, summary_.barrel_yield_pct, summary_.suppressor_yield_mpa,
      summary_.barrel_droop_mm, summary_.tube_bulge_mm, summary_.baffle_erosion_pct,
      summary_.dispersion_moa, summary_.cookoff_time_s,
      summary_.suppressor_ruptured ? "true" : "false", summary_.rupture_round,
      summary_.gas_tube_failed ? "true" : "false", summary_.baffle_strike ? "true" : "false");
  return std::string(buf);
}

std::string M249Meltdown3DSolver::profileJson() const {
  // 24-point axial thermal profile along M249 barrel (0..465 mm) + suppressor (465..640 mm)!
  std::string out = "{\"temps\":[";
  for (int i = 0; i < kAxialNodes; i += 2) {
    if (i > 0) out.push_back(',');
    char b[24];
    std::snprintf(b, sizeof(b), "%.0f", node_temp_c_[static_cast<std::size_t>(i)]);
    out += b;
  }
  char tail[128];
  std::snprintf(tail, sizeof(tail), "],\"rounds\":%d,\"droop_mm\":%.1f,\"ruptured\":%s}",
                summary_.rounds_fired, summary_.barrel_droop_mm,
                summary_.suppressor_ruptured ? "true" : "false");
  out += tail;
  return out;
}

}  // namespace ms
