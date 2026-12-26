// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pressurized_tank_bleve_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {

constexpr double kPiT = 3.14159265358979323846;
constexpr double kGravT = 9.81;

}  // namespace

TankBleveScenario parseTankBleveScenario(std::string_view name) noexcept {
  if (name == "hydro_water_hammer" || name == "water" || name == "hydro") {
    return TankBleveScenario::HydroWaterHammer;
  }
  if (name == "cryo_ln2_boiloff" || name == "cryo" || name == "ln2") {
    return TankBleveScenario::CryoLn2Boiloff;
  }
  if (name == "crude_oil_puncture" || name == "crude" || name == "oil") {
    return TankBleveScenario::CrudeOilPuncture;
  }
  return TankBleveScenario::LpgBleveFireball;
}

double PressurizedTankBleve3DSolver::analyticalHoopStressMpa(
    double p_mpa, double r_m, double t_mm) noexcept {
  const double t_m = std::max(0.002, t_mm * 1e-3);
  return std::max(0.0, p_mpa) * r_m / t_m;
}

double PressurizedTankBleve3DSolver::analyticalFoliasFactor(
    double half_crack_m, double r_m, double t_mm) noexcept {
  const double t_m = std::max(0.002, t_mm * 1e-3);
  const double lam = std::max(0.0, half_crack_m) / std::sqrt(std::max(1e-4, r_m * t_m));
  return std::sqrt(1.0 + 0.52 * lam * lam);
}

double PressurizedTankBleve3DSolver::analyticalSteelYieldFactor(double temp_c) noexcept {
  // EN 1993-1-2 carbon steel elevated-temperature yield retention k_y(T)
  if (temp_c <= 400.0) return 1.0;
  if (temp_c <= 500.0) return 1.0 - 0.22 * ((temp_c - 400.0) / 100.0);
  if (temp_c <= 600.0) return 0.78 - 0.31 * ((temp_c - 500.0) / 100.0);
  if (temp_c <= 700.0) return 0.47 - 0.24 * ((temp_c - 600.0) / 100.0);
  return std::max(0.11, 0.23 - 0.12 * ((temp_c - 700.0) / 100.0));
}

PressurizedTankBleve3DSolver::PressurizedTankBleve3DSolver(const TankBleveConfig& cfg) {
  configure(cfg);
}

void PressurizedTankBleve3DSolver::configure(const TankBleveConfig& cfg) {
  cfg_ = cfg;
  cfg_.pressure_mpa = std::clamp(cfg_.pressure_mpa, 0.6, 4.5);
  cfg_.wall_thickness_mm = std::clamp(cfg_.wall_thickness_mm, 6.0, 24.0);
  cfg_.wall_temp_c = std::clamp(cfg_.wall_temp_c, -196.0, 720.0);
  cfg_.fill_level_01 = std::clamp(cfg_.fill_level_01, 0.25, 0.92);
  cfg_.steel_yield_mpa = std::clamp(cfg_.steel_yield_mpa, 235.0, 500.0);
  armIntact();
}

double PressurizedTankBleve3DSolver::nextRand() noexcept {
  rng_ ^= rng_ << 13u;
  rng_ ^= rng_ >> 17u;
  rng_ ^= rng_ << 5u;
  return static_cast<double>(rng_ & 0x00FFFFFFu) / static_cast<double>(0x01000000u);
}

void PressurizedTankBleve3DSolver::armIntact() {
  time_s_ = 0.0;
  fireball_age_s_ = 0.0;
  emit_accum_ = 0.0;
  rng_ = 0xB1E7E100u + static_cast<std::uint32_t>(cfg_.scenario) * 7919u;
  particles_.clear();
  particles_.reserve(640);

  // 4 trackside steel catenary masts lining the rail yard
  poles_.clear();
  const double px_list[4] = {-9.5, -2.0, +6.5, +14.5};
  const double pz_list[4] = {-3.9, -3.9, -3.9, +3.9};
  for (int i = 0; i < 4; ++i) {
    TracksidePoleState p{};
    p.x = px_list[i];
    p.z = pz_list[i];
    p.height_m = 6.2;
    poles_.push_back(p);
  }

  breach_x_ = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 0.65 : 0.20;
  // Angle around tank axis (0 = +Z front flank facing viewer, pi/2 = top crown +Y):
  // LPG 0.72 rad (upper front shoulder exposing glowing fish-mouth lips beneath rising fireball),
  // Cryo LN2 0.48 rad (front-upper flank shooting dense cold vapor out & down onto tracks),
  // Hydro / Crude 0.24 rad (front side projecting coherent parabolic liquid jet onto apron).
  breach_theta_ = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 0.72
                : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 0.48
                                                                         : 0.24;
  breach_dent_m_ = 0.0;
  crack_half_len_m_ = 0.0;
  petal_open_rad_ = 0.0;

  const double vol_m3 = kPiT * kRadiusM * kRadiusM * kBarrelLenM * cfg_.fill_level_01;
  const double rho = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 510.0
                   : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 807.0
                   : (cfg_.scenario == TankBleveScenario::CrudeOilPuncture) ? 870.0
                                                                            : 1000.0;
  initial_fluid_kg_ = vol_m3 * rho;
  remaining_fluid_kg_ = initial_fluid_kg_;

  tank_vx_ = tank_vy_ = tank_vz_ = 0.0;
  tank_vroll_ = tank_vpitch_ = tank_vyaw_ = 0.0;
  dome_vx_ = dome_vy_ = dome_vz_ = 0.0;
  dome_wx_ = dome_wy_ = dome_wz_ = 0.0;

  summary_ = {};
  summary_.pressure_mpa = cfg_.pressure_mpa;
  summary_.initial_pressure_mpa = cfg_.pressure_mpa;
  summary_.hoop_stress_mpa = analyticalHoopStressMpa(cfg_.pressure_mpa, kRadiusM, cfg_.wall_thickness_mm);
  summary_.effective_yield_mpa = cfg_.steel_yield_mpa * analyticalSteelYieldFactor(cfg_.wall_temp_c);
  summary_.peak_temp_k = (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)
                             ? 77.0
                             : std::max(293.0, cfg_.wall_temp_c + 273.15);
  summary_.dome_x = 0.5 * kBarrelLenM;
  summary_.dome_y = kAxisRestYM;
  summary_.dome_z = 0.0;
  summary_.ram_active = (cfg_.scenario == TankBleveScenario::CrudeOilPuncture);
  summary_.ram_x = breach_x_;
  summary_.ram_z = 5.4;
  ram_vz_ = summary_.ram_active ? -11.5 : 0.0;
  summary_.outcome = "PRESSURIZED VESSEL ARMED";
}

void PressurizedTankBleve3DSolver::triggerRupture() {
  if (summary_.ruptured || time_s_ > 0.1) armIntact();
  summary_.triggered = true;
  summary_.outcome = (cfg_.scenario == TankBleveScenario::CrudeOilPuncture)
                         ? "COUPLER RAM APPROACHING HULL"
                         : "CRACK INITIATING ON SHELL";
}

void PressurizedTankBleve3DSolver::spawnBleveFireballBurst(int count) {
  for (int i = 0; i < count && particles_.size() < 640u; ++i) {
    const double u = nextRand() * 2.0 * kPiT;
    const double v = (nextRand() - 0.25) * kPiT;
    const double r = 0.6 + 2.2 * nextRand();
    const bool is_soot = (i % 3 != 0);  // Dense billowing soot skirt + bright core embers
    TankFluidParticle3D p{};
    p.x = summary_.tank_x + breach_x_ + std::cos(u) * std::cos(v) * r;
    p.y = summary_.fireball_center_y_m + (is_soot ? 1.4 : 0.4) + std::sin(v) * r * 0.9;
    p.z = summary_.tank_z + std::sin(u) * std::cos(v) * r;
    const double spd = is_soot ? (4.5 + 8.5 * nextRand()) : (6.5 + 13.0 * nextRand());
    p.vx = std::cos(u) * std::cos(v) * spd;
    p.vy = (is_soot ? 6.2 : 5.4) + std::abs(std::sin(v)) * spd * 0.75;
    p.vz = std::sin(u) * std::cos(v) * spd;
    p.radius_m = is_soot ? (0.85 + 0.85 * nextRand()) : (0.28 + 0.35 * nextRand());
    p.temp_k = is_soot ? 580.0 : (1520.0 + 340.0 * nextRand());
    p.max_age_s = is_soot ? 4.2 : 2.8;
    p.kind = is_soot ? 3 : 2;
    p.color_hex = is_soot ? 0x1f2937u : ((i % 2 == 0) ? 0xfef08au : 0xf97316u);
    p.active = true;
    particles_.push_back(p);
  }
}

void PressurizedTankBleve3DSolver::spawnSignalGlassShards() {
  for (int i = 0; i < 28 && particles_.size() < 640u; ++i) {
    TankFluidParticle3D p{};
    // Signal cabin (Stellwerk) sits at x = +9.2, y = 2.2, z = -5.6 (glass facade at z = -4.35 facing tracks)
    p.x = 9.2 + (nextRand() - 0.5) * 3.0;
    p.y = 2.2 + (nextRand() - 0.35) * 1.3;
    p.z = -4.35 + (nextRand() - 0.5) * 0.3;
    p.vx = 3.2 + 4.8 * nextRand();
    p.vy = 1.4 + 3.2 * nextRand();
    p.vz = -4.5 - 5.0 * nextRand();
    p.radius_m = 0.11 + 0.08 * nextRand();
    p.temp_k = 293.0;
    p.max_age_s = 4.5;
    p.kind = 4;
    p.color_hex = 0xdbeafeu;
    p.active = true;
    particles_.push_back(p);
  }
}

void PressurizedTankBleve3DSolver::spawnFluidPlume(double dt_s) {
  if (!summary_.ruptured || summary_.pressure_mpa < 0.06) return;
  const double rate = (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) ? 260.0
                    : (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 160.0
                                                                             : 220.0;
  emit_accum_ += rate * dt_s;
  const int n_spawn = std::min(22, static_cast<int>(emit_accum_));
  emit_accum_ -= static_cast<double>(n_spawn);

  // Breach outward normal in tank frame (rotated by tank roll)
  const double th = breach_theta_ + summary_.tank_roll_rad;
  const double ny = std::sin(th);
  const double nz = std::cos(th);
  const double bx = summary_.tank_x + breach_x_;
  const double by = kAxisRestYM + summary_.tank_y + kRadiusM * ny;
  const double bz = summary_.tank_z + kRadiusM * nz;

  for (int i = 0; i < n_spawn; ++i) {
    TankFluidParticle3D* slot = nullptr;
    if (particles_.size() < 640u) {
      particles_.push_back(TankFluidParticle3D{});
      slot = &particles_.back();
    } else {
      for (auto& p : particles_) {
        if (!p.active) { slot = &p; break; }
      }
    }
    if (!slot) break;

    TankFluidParticle3D p{};
    const double ax_off = (nextRand() - 0.5) * std::min(4.6, 1.8 * crack_half_len_m_);
    p.x = bx + ax_off;
    p.y = by + (nextRand() - 0.5) * 0.25;
    p.z = bz + (nextRand() - 0.5) * 0.25;

    if (cfg_.scenario == TankBleveScenario::HydroWaterHammer) {
      // High-speed aerated water droplets + fine impact spray mist
      const bool is_mist = (i % 3 == 0);
      const double v_base = std::clamp(summary_.jet_velocity_ms * (is_mist ? 0.30 : 0.44), 5.0, 22.0);
      const double spread = is_mist ? 0.38 : 0.14;
      p.vx = (nextRand() - 0.5) * v_base * spread * 1.4;
      p.vy = (ny * 0.65 + 0.12) * v_base + (nextRand() - 0.5) * v_base * spread;
      p.vz = std::max(0.45, nz) * v_base + (nextRand() - 0.5) * v_base * spread;
      p.kind = is_mist ? 1 : 0;
      p.radius_m = is_mist ? (0.35 + 0.30 * nextRand()) : (0.04 + 0.03 * nextRand());
      p.color_hex = is_mist ? 0xe0f2feu : ((i % 2 == 0) ? 0x7dd3fcu : 0x0284c7u);
      p.max_age_s = is_mist ? 1.8 : 2.2;
    } else if (cfg_.scenario == TankBleveScenario::CrudeOilPuncture) {
      const double v_base = std::clamp(summary_.jet_velocity_ms * 0.36, 4.0, 16.0);
      p.vx = (nextRand() - 0.5) * v_base * 0.35;
      p.vy = (ny * 0.55 + 0.10) * v_base + (nextRand() - 0.5) * v_base * 0.24;
      p.vz = std::max(0.45, nz) * v_base + (nextRand() - 0.5) * v_base * 0.24;
      p.kind = 0;
      p.radius_m = 0.045 + 0.035 * nextRand();
      p.color_hex = (i % 3 == 0) ? 0x292524u : 0x111113u;
      p.max_age_s = 2.6;
    } else if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
      // Dense -196 C LN2 cold vapor (3.8x denser than air): flashes out sideways/downward & hugs ground!
      const double v_base = std::clamp(summary_.jet_velocity_ms * 0.26, 4.0, 12.5);
      p.vx = (nextRand() - 0.5) * v_base * 1.15;
      p.vy = (nextRand() - 0.62) * v_base * 0.55;  // Rapid downward plunge
      p.vz = (0.55 + 0.65 * nextRand()) * v_base * ((i % 4 == 0) ? -0.6 : 1.0);
      p.kind = 1;
      p.radius_m = 0.42 + 0.38 * nextRand();
      p.temp_k = 80.0;
      p.color_hex = (i % 2 == 0) ? 0xf0f9ffu : 0xdbeafeu;
      p.max_age_s = 4.6;
    } else {
      // LPG BLEVE: early flashing white vapor -> rising soot & glowing embers ABOVE breach (leaving breach clear!)
      if (!summary_.bleve_ignited) {
        const double v_base = std::clamp(summary_.jet_velocity_ms * 0.36, 5.0, 18.0);
        p.vx = (nextRand() - 0.5) * v_base * 0.7;
        p.vy = (0.6 + 0.4 * nextRand()) * v_base;
        p.vz = (nextRand() - 0.5) * v_base * 0.7;
        p.kind = 1;
        p.radius_m = 0.40 + 0.35 * nextRand();
        p.color_hex = 0xf8fafcu;
        p.max_age_s = 1.8;
      } else {
        const bool soot = (i % 2 == 0);
        p.x = summary_.tank_x + breach_x_ + (nextRand() - 0.5) * 3.8;
        p.y = summary_.fireball_center_y_m + (soot ? 1.2 : -0.8) + (nextRand() - 0.5) * 2.2;
        p.z = summary_.tank_z + (nextRand() - 0.5) * 3.8;
        p.vx = (nextRand() - 0.5) * 7.0;
        p.vy = (soot ? 5.2 : 6.8) + 3.5 * nextRand();
        p.vz = (nextRand() - 0.5) * 7.0;
        p.kind = soot ? 3 : 2;
        p.radius_m = soot ? (0.75 + 0.65 * nextRand()) : (0.24 + 0.25 * nextRand());
        p.temp_k = soot ? 560.0 : (1480.0 + 340.0 * nextRand());
        p.color_hex = soot ? 0x1f2937u : ((i % 3 == 0) ? 0xfef08au : 0xf97316u);
        p.max_age_s = soot ? 3.8 : 2.0;
      }
    }
    p.active = true;
    *slot = p;
  }

  // Emit dense white flashing vapor wake streaming behind the rocketing torispherical steel end-cap dome!
  if (summary_.dome_detached && summary_.dome_speed_ms > 3.5) {
    for (int k = 0; k < 2 && particles_.size() < 640u; ++k) {
      TankFluidParticle3D vp{};
      vp.x = summary_.dome_x - 0.45 - 0.3 * k;
      vp.y = summary_.dome_y + (nextRand() - 0.5) * 0.55;
      vp.z = summary_.dome_z + (nextRand() - 0.5) * 0.55;
      vp.vx = -2.2 + (nextRand() - 0.5) * 2.5;
      vp.vy = 1.0 + 1.8 * nextRand();
      vp.vz = (nextRand() - 0.5) * 2.4;
      vp.radius_m = 0.45 + 0.30 * nextRand();
      vp.kind = 1;
      vp.color_hex = 0xf1f5f9u;
      vp.max_age_s = 2.4;
      vp.active = true;
      particles_.push_back(vp);
    }
  }
}

TankBleveSummary PressurizedTankBleve3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.035);
  if (!summary_.triggered || dt <= 0.0) return summary_;

  time_s_ += dt;
  summary_.sim_time_s = time_s_;

  // 1. Trigger rupture either via approaching steel coupler ram or instantaneous thermal/overpressure crack!
  if (!summary_.ruptured) {
    if (cfg_.scenario == TankBleveScenario::CrudeOilPuncture) {
      summary_.ram_z += ram_vz_ * dt;
      if (summary_.ram_z <= kRadiusM + 0.18) {
        breach_dent_m_ = 0.26;
        ram_vz_ = +3.2;  // Rebound coupler carriage slightly off torn tank hull
        summary_.ruptured = true;
        crack_half_len_m_ = 0.28;
        summary_.outcome = "CRUDE TANKER PUNCTURED -> PETALLING & GUSHER";
      }
    } else if (time_s_ >= 0.12) {
      summary_.ruptured = true;
      crack_half_len_m_ = 0.22;
      summary_.outcome = (cfg_.scenario == TankBleveScenario::LpgBleveFireball)
                             ? "AXIAL FISH-MOUTH TEAR -> LPG FLASH BOIL-OFF"
                             : ((cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)
                                    ? "CRYO -196 C BRITTLE CLEAVAGE -> DENSE LN2 FOG"
                                    : "HIGH-PRESSURE SHELL RUPTURE -> 3D WATER JET");
    }
  } else if (cfg_.scenario == TankBleveScenario::CrudeOilPuncture && summary_.ram_z < 3.4) {
    summary_.ram_z += ram_vz_ * dt;
    ram_vz_ *= std::exp(-2.8 * dt);
  }

  // 2. Dynamic Longitudinal Crack Unzipping & Thin-Shell "Fish-Mouth" Plastic Petalling
  if (summary_.ruptured) {
    const double rho = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 510.0
                     : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 807.0
                     : (cfg_.scenario == TankBleveScenario::CrudeOilPuncture) ? 870.0
                                                                              : 1000.0;
    const double max_half_len = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 3.85
                              : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 4.15
                              : (cfg_.scenario == TankBleveScenario::HydroWaterHammer) ? 2.45
                                                                                       : 1.75;
    // Brittle cryo cleavage unzips fastest (~320 m/s), ductile steel tearing ~120-210 m/s (visualized smoothly)
    const double v_crack_vis = (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 11.5
                             : (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 9.8
                             : (cfg_.scenario == TankBleveScenario::HydroWaterHammer) ? 6.8
                                                                                      : 4.8;
    if (crack_half_len_m_ < max_half_len && summary_.pressure_mpa > 0.25) {
      const double p_drive = std::clamp(summary_.pressure_mpa / 1.4, 0.35, 2.0);
      crack_half_len_m_ = std::min(max_half_len, crack_half_len_m_ + v_crack_vis * p_drive * dt);
    }

    const double target_petal = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 2.25
                              : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 1.95
                              : (cfg_.scenario == TankBleveScenario::HydroWaterHammer) ? 1.48
                                                                                       : 1.15;
    const double p_push = std::clamp(summary_.pressure_mpa / 1.2, 0.25, 2.2);
    petal_open_rad_ += (target_petal - petal_open_rad_) * std::min(1.0, 4.5 * p_push * dt);

    summary_.crack_length_m = 2.0 * crack_half_len_m_;
    summary_.petal_open_deg = petal_open_rad_ * (180.0 / kPiT);
    summary_.folias_factor = analyticalFoliasFactor(crack_half_len_m_, kRadiusM, cfg_.wall_thickness_mm);
    summary_.hoop_stress_mpa = analyticalHoopStressMpa(summary_.pressure_mpa, kRadiusM, cfg_.wall_thickness_mm);
    summary_.stress_intensity_k1 = summary_.hoop_stress_mpa * std::sqrt(kPiT * std::max(0.05, crack_half_len_m_)) *
                                   summary_.folias_factor;

    // 3. Compressible / Hydraulic Outflow (Bernoulli + Two-Phase Flashing) & Vessel Depressurization
    const double dp_pa = std::max(0.0, summary_.pressure_mpa * 1e6);
    const double cd = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 0.72 : 0.64;
    const double v_jet = cd * std::sqrt(2.0 * dp_pa / rho);
    const double breach_area_m2 = std::min(5.2, 2.0 * crack_half_len_m_ * (0.28 + 0.58 * petal_open_rad_));
    const double mdot = rho * breach_area_m2 * v_jet * 0.28;
    const double dm = std::min(remaining_fluid_kg_, mdot * dt);
    remaining_fluid_kg_ = std::max(0.0, remaining_fluid_kg_ - dm);

    summary_.jet_velocity_ms = v_jet;
    summary_.mass_flow_kg_s = mdot;
    summary_.spilled_mass_kg = initial_fluid_kg_ - remaining_fluid_kg_;
    if (cfg_.scenario == TankBleveScenario::HydroWaterHammer ||
        cfg_.scenario == TankBleveScenario::CrudeOilPuncture) {
      summary_.spill_pool_radius_m = std::clamp(std::sqrt(summary_.spilled_mass_kg / (rho * 0.045 * kPiT)), 0.0, 9.5);
    } else if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
      summary_.spill_pool_radius_m = std::clamp(std::sqrt(summary_.spilled_mass_kg / 140.0), 0.0, 12.0);
    }

    // Blowdown pressure decay (polytropic + flashing sustain in LPG BLEVE)
    const double blow_tau = (cfg_.scenario == TankBleveScenario::LpgBleveFireball) ? 0.78
                          : (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff)   ? 1.35
                                                                                   : 1.65;
    summary_.pressure_mpa = std::max(0.0, summary_.pressure_mpa * std::exp(-dt / blow_tau));

    // Newton's 3rd Law Jet Recoil Thrust F = mdot * v_jet + dp * A_eff -> rocks/tips 42t tank car!
    const double f_thrust_n = std::min(1.6e6, mdot * v_jet * 0.18 + dp_pa * breach_area_m2 * 0.16);
    summary_.recoil_thrust_kn = f_thrust_n * 1e-3;
    const double th = breach_theta_ + summary_.tank_roll_rad;
    const double ny = std::sin(th);
    const double nz = std::cos(th);
    const double m_tank = 42000.0;
    // Recoil acts opposite to jet normal (-ny, -nz)
    tank_vz_ += (-nz * f_thrust_n / m_tank) * dt * 2.8;
    tank_vy_ += (-ny * f_thrust_n / m_tank) * dt * 0.5;
    // Lateral breach above bogie pivot creates strong overturning roll torque!
    const double roll_torque = -nz * f_thrust_n * 1.45;
    tank_vroll_ += (roll_torque / 68000.0) * dt * 1.85;

    // 4. LPG BLEVE Ignition, Rising Mushroom Fireball, Rocketing Torispherical End-Cap & Blast Wave!
    if (cfg_.scenario == TankBleveScenario::LpgBleveFireball) {
      if (!summary_.dome_detached && time_s_ >= 0.28 && cfg_.pressure_mpa >= 1.6) {
        summary_.dome_detached = true;
        dome_vx_ = 16.5 + 4.2 * (cfg_.pressure_mpa - 2.0);
        dome_vy_ = 6.2;
        dome_vz_ = -0.8;
        dome_wx_ = 3.2; dome_wy_ = -4.8; dome_wz_ = -7.6;
        tank_vx_ -= 3.8;  // Axial rocket recoil kicking the tanker backward along the rails!
        tank_vpitch_ += 0.30;
      }
      if (!summary_.bleve_ignited && time_s_ >= 0.34) {
        summary_.bleve_ignited = true;
        summary_.peak_temp_k = 1720.0;
        summary_.peak_overpressure_kpa = 68.0 * (cfg_.pressure_mpa / 2.8);
        summary_.fireball_center_y_m = 5.4;
        spawnBleveFireballBurst(110);
        summary_.outcome = "BLEVE FIREBALL IGNITED + END-CAP ROCKETED!";
      }
      if (summary_.bleve_ignited) {
        fireball_age_s_ += dt;
        const double d_max = 9.2 * std::cbrt(std::max(0.25, cfg_.fill_level_01));
        const double growth = 1.0 - std::exp(-fireball_age_s_ * 2.8);
        const double fade = std::exp(-std::max(0.0, fireball_age_s_ - 2.8) * 0.48);
        summary_.fireball_radius_m = std::max(0.6, 0.5 * d_max * growth * (0.50 + 0.50 * fade));
        // Buoyant mushroom cap rises cleanly above the tanker, leaving the glowing fish-mouth tear unobstructed!
        summary_.fireball_center_y_m = 5.4 + fireball_age_s_ * 4.4;
        summary_.thermal_flux_kw_m2 = 295.0 * growth * fade;
        summary_.shock_radius_m += 42.0 * dt;  // Fast expanding Fresnel atmospheric condensation shell
        if (summary_.shock_radius_m > 10.2 && !summary_.signal_glass_shattered) {
          summary_.signal_glass_shattered = true;
          spawnSignalGlassShards();
        }
      }
    } else if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
      summary_.shock_radius_m += 26.0 * dt;
      summary_.peak_overpressure_kpa = 28.0 * (cfg_.pressure_mpa / 1.8);
      if (summary_.shock_radius_m > 10.5 && !summary_.signal_glass_shattered) {
        summary_.signal_glass_shattered = true;
        spawnSignalGlassShards();
      }
    }

    spawnFluidPlume(dt);
  }

  // 5. Integrate 6-DOF Tank Car Bogie Suspension & Rail-Edge Overturning Roll
  {
    const double damp_lin = std::exp(-2.4 * dt);
    tank_vx_ *= damp_lin;
    tank_vz_ *= damp_lin;
    summary_.tank_x = std::clamp(summary_.tank_x + tank_vx_ * dt, -3.5, 2.5);
    summary_.tank_z = std::clamp(summary_.tank_z + tank_vz_ * dt, -2.6, 2.6);

    // If lateral roll exceeds tipping threshold (0.30 rad), tank pivots onto far rail/ballast; else spring!
    if (std::abs(summary_.tank_roll_rad) < 0.30) {
      tank_vroll_ += (-16.0 * summary_.tank_roll_rad - 4.2 * tank_vroll_) * dt;
    } else {
      tank_vroll_ *= std::exp(-3.2 * dt);
    }
    summary_.tank_roll_rad = std::clamp(summary_.tank_roll_rad + tank_vroll_ * dt, -0.58, 0.58);
    tank_vpitch_ += (-24.0 * summary_.tank_pitch_rad - 6.0 * tank_vpitch_) * dt;
    summary_.tank_pitch_rad = std::clamp(summary_.tank_pitch_rad + tank_vpitch_ * dt, -0.22, 0.22);

    // Geometric rail-edge overturning lift (0.72 m half-gauge) so far wheels stay on rail & near wheels lift visibly!
    const double rail_lift_y = 0.72 * std::sin(std::abs(summary_.tank_roll_rad));
    tank_vy_ += (-38.0 * (summary_.tank_y - rail_lift_y) - 7.5 * tank_vy_) * dt;
    summary_.tank_y = std::clamp(summary_.tank_y + tank_vy_ * dt, rail_lift_y - 0.10, rail_lift_y + 0.38);
  }

  // 6. Integrate Rocketing Torispherical Steel End-Cap Dome (ballistic flight + ground bounce!)
  if (summary_.dome_detached) {
    dome_vy_ -= kGravT * dt;
    const double d_drag = std::exp(-0.18 * dt);
    dome_vx_ *= d_drag; dome_vz_ *= d_drag;
    summary_.dome_x += dome_vx_ * dt;
    summary_.dome_y += dome_vy_ * dt;
    summary_.dome_z += dome_vz_ * dt;
    summary_.dome_rx += dome_wx_ * dt;
    summary_.dome_ry += dome_wy_ * dt;
    summary_.dome_rz += dome_wz_ * dt;
    if (summary_.dome_y < 0.85) {
      summary_.dome_y = 0.85;
      if (dome_vy_ < 0.0) dome_vy_ = -dome_vy_ * 0.28;
      dome_vx_ *= 0.65; dome_vz_ *= 0.65;
      dome_wx_ *= 0.60; dome_wy_ *= 0.60; dome_wz_ *= 0.60;
    }
    summary_.dome_speed_ms = std::hypot(dome_vx_, std::hypot(dome_vy_, dome_vz_));
  } else {
    summary_.dome_x = summary_.tank_x + 0.5 * kBarrelLenM;
    summary_.dome_y = kAxisRestYM + summary_.tank_y;
    summary_.dome_z = summary_.tank_z;
  }

  // 7. Trackside Steel Catenary Pole Blast Wave & Permanent Plastic Hinge Bending
  double max_pb = 0.0;
  for (auto& pole : poles_) {
    const double dx = pole.x - (summary_.tank_x + breach_x_);
    const double dz = pole.z - summary_.tank_z;
    const double dist = std::hypot(dx, dz);
    if (summary_.shock_radius_m > dist && summary_.shock_radius_m < dist + 4.5 && summary_.peak_overpressure_kpa > 15.0) {
      const double imp = (summary_.peak_overpressure_kpa / std::max(3.2, dist)) * 1.65 * dt;
      pole.vbx += (dx / std::max(0.5, dist)) * imp;
      pole.vbz += (dz / std::max(0.5, dist)) * imp;
    }
    if (summary_.dome_detached && std::hypot(summary_.dome_x - pole.x, summary_.dome_z - pole.z) < 2.8) {
      pole.vbx += 7.5 * dt;
    }
    // Elastic-plastic steel H-beam base hinge: yields permanently above 0.08 rad!
    const double ex = pole.bend_x_rad - pole.plastic_bend_x_rad;
    const double ez = pole.bend_z_rad - pole.plastic_bend_z_rad;
    pole.vbx += (-16.0 * ex - 4.4 * pole.vbx) * dt;
    pole.vbz += (-16.0 * ez - 4.4 * pole.vbz) * dt;
    pole.bend_x_rad = std::clamp(pole.bend_x_rad + pole.vbx * dt, -0.68, 0.68);
    pole.bend_z_rad = std::clamp(pole.bend_z_rad + pole.vbz * dt, -0.68, 0.68);
    if (std::abs(pole.bend_x_rad - pole.plastic_bend_x_rad) > 0.08) {
      pole.plastic_bend_x_rad += (pole.bend_x_rad - pole.plastic_bend_x_rad) * 0.48;
    }
    if (std::abs(pole.bend_z_rad - pole.plastic_bend_z_rad) > 0.08) {
      pole.plastic_bend_z_rad += (pole.bend_z_rad - pole.plastic_bend_z_rad) * 0.48;
    }
    max_pb = std::max(max_pb, std::hypot(pole.bend_x_rad, pole.bend_z_rad) * (180.0 / kPiT));
  }
  summary_.max_pole_bend_deg = max_pb;

  // 8. Integrate 3D FSI Liquid Jet, Heavy Ground-Hugging Cryo Fog, Rising BLEVE Smoke & Shattered Glass
  int n_act = 0;
  for (auto& p : particles_) {
    if (!p.active) continue;
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) { p.active = false; continue; }

    if (p.kind == 0 || p.kind == 4) {
      // Liquid jet droplets & glass shards: full gravity + realistic air drag + ground splash
      const double spd = std::hypot(p.vx, std::hypot(p.vy, p.vz));
      const double damp = 1.0 / (1.0 + 0.14 * spd * dt);
      p.vx *= damp;
      p.vy = p.vy * damp - kGravT * dt;
      p.vz *= damp;
    } else if (p.kind == 1) {
      if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
        // Cryogenic LN2 (-196 C, 4.6 kg/m^3 = 3.8x heavier than air): plunges rapidly & hugs the rail yard!
        const double damp = std::exp(-2.8 * dt);
        p.vx *= damp; p.vz *= damp;
        p.vy = p.vy * damp - 11.2 * dt;
        p.radius_m = std::min(1.45, p.radius_m + 0.35 * dt);
      } else if (cfg_.scenario == TankBleveScenario::HydroWaterHammer) {
        // Aerated water spray mist settles gently toward apron
        const double damp = std::exp(-2.0 * dt);
        p.vx *= damp; p.vz *= damp;
        p.vy = p.vy * damp - 4.8 * dt;
      } else {
        // Flashing LPG vapor & rocketing dome contrail
        const double damp = std::exp(-1.4 * dt);
        p.vx *= damp; p.vz *= damp;
        p.vy = p.vy * damp + 1.6 * dt;
        p.radius_m = std::min(1.35, p.radius_m + 0.35 * dt);
      }
    } else {
      // BLEVE fireball embers & rolling soot mushroom: strong thermal buoyancy lift!
      const double damp = std::exp(-1.15 * dt);
      p.vx *= damp; p.vz *= damp;
      const double buoy = (p.kind == 2) ? 7.2 : 4.8;
      p.vy = p.vy * damp + buoy * dt;
      p.radius_m = std::min(1.85, p.radius_m + 0.45 * dt);
      p.temp_k = std::max(380.0, p.temp_k - 320.0 * dt);
    }

    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
    const double gy = (p.kind == 1 && cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) ? 0.38 : 0.08;
    if (p.y < gy) {
      p.y = gy;
      if (p.kind == 1 && cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
        // Heavy cryogenic nitrogen blanket slumps horizontally outward across ballast & concrete apron!
        p.vy = 0.0;
        const double dx = p.x - (summary_.tank_x + breach_x_);
        const double dz = p.z - summary_.tank_z;
        const double r = std::max(0.4, std::hypot(dx, dz));
        p.vx += (dx / r) * 5.2 * dt;
        p.vz += (dz / r) * 5.8 * dt;
      } else if (p.kind == 1) {
        p.vy = 0.0;
        p.vx *= 0.85; p.vz *= 0.85;
      } else {
        p.vy = std::abs(p.vy) * 0.18;
        p.vx *= 0.55; p.vz *= 0.55;
      }
    }
    n_act += 1;
  }
  summary_.active_particles = n_act;
  return summary_;
}

TankShellMeshData PressurizedTankBleve3DSolver::buildShellMesh() const {
  TankShellMeshData out{};
  const int nv_total = (kNu + 1) * (kNv + 1);
  out.positions.reserve(static_cast<std::size_t>(nv_total) * 3u);
  out.normals.reserve(static_cast<std::size_t>(nv_total) * 3u);
  out.colors.reserve(static_cast<std::size_t>(nv_total) * 3u);
  out.indices.reserve(static_cast<std::size_t>(kNu * kNv) * 6u);

  // Base industrial rail tanker livery color per scenario
  float base_r = 0.88f, base_g = 0.90f, base_b = 0.93f;  // Classic European white/silver LPG tanker
  if (cfg_.scenario == TankBleveScenario::HydroWaterHammer) {
    base_r = 0.22f; base_g = 0.48f; base_b = 0.72f;      // Industrial cobalt-blue hydro vessel
  } else if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
    base_r = 0.84f; base_g = 0.91f; base_b = 0.96f;      // Stainless cryogenic vacuum tanker
  } else if (cfg_.scenario == TankBleveScenario::CrudeOilPuncture) {
    base_r = 0.24f; base_g = 0.26f; base_b = 0.29f;      // Heavy charcoal-black rail crude tanker
  }

  for (int iu = 0; iu <= kNu; ++iu) {
    const double u = static_cast<double>(iu) / static_cast<double>(kNu);
    const double x = (u - 0.5) * kBarrelLenM;
    const double dx = std::abs(x - breach_x_);
    // Axial opening bell profile along the longitudinal crack [-a .. +a]
    double crack_prof = 0.0;
    if (crack_half_len_m_ > 0.05 && dx < crack_half_len_m_) {
      const double f = dx / crack_half_len_m_;
      crack_prof = std::cos(0.5 * kPiT * f);
      crack_prof = crack_prof * crack_prof;
    }

    for (int iv = 0; iv <= kNv; ++iv) {
      // Circumferential parameter v in [0, 1] starts AND ends right at `breach_theta_` so the cylinder
      // splits cleanly open along the breach meridian with ZERO stretched triangles across the hole!
      const double v = static_cast<double>(iv) / static_cast<double>(kNv);
      const double theta0 = breach_theta_ + v * 2.0 * kPiT;
      const double dist_to_seam = std::min(v, 1.0 - v) * 2.0 * kPiT;  // [0 .. pi]
      const double seam_side = (v < 0.5) ? +1.0 : -1.0;

      double r_loc = kRadiusM;
      double th_loc = theta0;
      double plastic_heat = 0.0;

      // Outward-curling "Fish-Mouth" Plastic Petalling along the split shell lips!
      if (crack_prof > 1e-4 && dist_to_seam < 1.35) {
        const double flap = std::clamp(1.0 - dist_to_seam / 1.35, 0.0, 1.0);
        const double flap2 = flap * flap;
        const double peel = crack_prof * petal_open_rad_ * flap2;
        // Curl lip outward radially AND fold tangentially away from the breach centerline!
        th_loc += seam_side * peel * 0.62;
        r_loc += kRadiusM * (0.48 * peel * (0.4 + 0.6 * flap));
        plastic_heat = std::clamp(crack_prof * flap * (petal_open_rad_ / 1.4), 0.0, 1.0);
      }

      // Localized inward plastic dent around coupler ram impact in CrudeOilPuncture mode
      if (breach_dent_m_ > 0.0 && dx < 1.35 && dist_to_seam < 0.95) {
        const double dent_w = std::exp(-(dx * dx) / 0.55) * std::exp(-(dist_to_seam * dist_to_seam) / 0.25);
        r_loc -= breach_dent_m_ * dent_w * (1.0 - 0.65 * crack_prof);
      }

      const double cy = r_loc * std::sin(th_loc);
      const double cz = r_loc * std::cos(th_loc);
      out.positions.push_back(static_cast<float>(x));
      out.positions.push_back(static_cast<float>(cy));
      out.positions.push_back(static_cast<float>(cz));

      const double nx = 0.0;
      const double ny = std::sin(th_loc);
      const double nz = std::cos(th_loc);
      out.normals.push_back(static_cast<float>(nx));
      out.normals.push_back(static_cast<float>(ny));
      out.normals.push_back(static_cast<float>(nz));

      // European hazard orange band along barrel equator + hot thinned plastic tear glow / cryo frost!
      float cr = base_r, cg = base_g, cb = base_b;
      const bool on_stripe = (std::abs(std::sin(theta0)) < 0.22);
      if (on_stripe && cfg_.scenario == TankBleveScenario::LpgBleveFireball) {
        cr = 0.94f; cg = 0.42f; cb = 0.08f;  // ADR orange LPG hazard band!
      } else if (on_stripe && cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
        cr = 0.14f; cg = 0.58f; cb = 0.85f;  // Cryo blue hazard band
      }
      if (plastic_heat > 0.05) {
        const float ph = static_cast<float>(plastic_heat);
        if (cfg_.scenario == TankBleveScenario::LpgBleveFireball) {
          // Glowing red-orange 600 C thinned crown tear lips!
          cr = cr * (1.0f - ph) + 1.00f * ph;
          cg = cg * (1.0f - ph) + 0.32f * ph;
          cb = cb * (1.0f - ph) + 0.06f * ph;
        } else if (cfg_.scenario == TankBleveScenario::CryoLn2Boiloff) {
          // Brittle ice-frosted silver fracture lip
          cr = cr * (1.0f - ph) + 0.72f * ph;
          cg = cg * (1.0f - ph) + 0.88f * ph;
          cb = cb * (1.0f - ph) + 1.00f * ph;
        } else {
          // Bare shiny torn steel + plastic necking yield band
          cr = cr * (1.0f - ph) + 0.78f * ph;
          cg = cg * (1.0f - ph) + 0.72f * ph;
          cb = cb * (1.0f - ph) + 0.68f * ph;
        }
      }
      out.colors.push_back(cr);
      out.colors.push_back(cg);
      out.colors.push_back(cb);
    }
  }

  for (int iu = 0; iu < kNu; ++iu) {
    for (int iv = 0; iv < kNv; ++iv) {
      const std::uint32_t a = static_cast<std::uint32_t>(iu * (kNv + 1) + iv);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNv + 1);
      const std::uint32_t d = c + 1u;
      out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
      out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
    }
  }
  return out;
}

std::string PressurizedTankBleve3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2)
     << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"pressure_mpa\":" << summary_.pressure_mpa << ","
     << "\"initial_pressure_mpa\":" << summary_.initial_pressure_mpa << ","
     << "\"hoop_stress_mpa\":" << summary_.hoop_stress_mpa << ","
     << "\"effective_yield_mpa\":" << summary_.effective_yield_mpa << ","
     << "\"folias_factor\":" << summary_.folias_factor << ","
     << "\"crack_length_m\":" << summary_.crack_length_m << ","
     << "\"petal_open_deg\":" << summary_.petal_open_deg << ","
     << "\"jet_velocity_ms\":" << summary_.jet_velocity_ms << ","
     << "\"recoil_thrust_kn\":" << summary_.recoil_thrust_kn << ","
     << "\"spilled_mass_kg\":" << summary_.spilled_mass_kg << ","
     << "\"fireball_radius_m\":" << summary_.fireball_radius_m << ","
     << "\"peak_temp_k\":" << summary_.peak_temp_k << ","
     << "\"thermal_flux_kw_m2\":" << summary_.thermal_flux_kw_m2 << ","
     << "\"shock_radius_m\":" << summary_.shock_radius_m << ","
     << "\"peak_overpressure_kpa\":" << summary_.peak_overpressure_kpa << ","
     << "\"tank_roll_deg\":" << (summary_.tank_roll_rad * (180.0 / kPiT)) << ","
     << "\"dome_detached\":" << (summary_.dome_detached ? "true" : "false") << ","
     << "\"dome_speed_ms\":" << summary_.dome_speed_ms << ","
     << "\"signal_glass_shattered\":" << (summary_.signal_glass_shattered ? "true" : "false") << ","
     << "\"max_pole_bend_deg\":" << summary_.max_pole_bend_deg << ","
     << "\"active_particles\":" << summary_.active_particles << ","
     << "\"ruptured\":" << (summary_.ruptured ? "true" : "false") << ","
     << "\"bleve_ignited\":" << (summary_.bleve_ignited ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

}  // namespace ms
