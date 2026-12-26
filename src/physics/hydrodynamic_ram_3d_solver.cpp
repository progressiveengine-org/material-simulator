// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/hydrodynamic_ram_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiH = 3.14159265358979323846;
}  // namespace

HramTankKind parseHramTankKind(std::string_view name) noexcept {
  if (name == "steel_fuel_drum" || name == "steel") return HramTankKind::SteelFuelDrum;
  if (name == "self_sealing_rubber" || name == "rubber" || name == "self_seal") return HramTankKind::SelfSealingRubber;
  if (name == "foam_baffled_tank" || name == "foam") return HramTankKind::FoamBaffledTank;
  return HramTankKind::AlWingTank;
}

HramFluidKind parseHramFluidKind(std::string_view name) noexcept {
  if (name == "water") return HramFluidKind::Water;
  if (name == "diesel") return HramFluidKind::Diesel;
  return HramFluidKind::JetA1Fuel;
}

HydrodynamicRam3DSolver::HydrodynamicRam3DSolver(const HramConfig& cfg) {
  configure(cfg);
}

double HydrodynamicRam3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>((rng_ >> 8) & 0xFFFFFFu) / 16777216.0;
}

HydrodynamicRam3DSolver::FluidProps HydrodynamicRam3DSolver::fluidProps() const noexcept {
  if (cfg_.fluid == HramFluidKind::Water) return {998.0, 1482.0, 2.19};
  if (cfg_.fluid == HramFluidKind::Diesel) return {840.0, 1310.0, 1.44};
  return {804.0, 1250.0, 1.26};  // Jet-A1 aviation fuel
}

HydrodynamicRam3DSolver::TankProps HydrodynamicRam3DSolver::tankProps() const noexcept {
  TankProps p{};
  const double th_ratio = std::clamp(cfg_.wall_thick_mm / 3.5, 0.45, 3.4);
  if (cfg_.tank == HramTankKind::AlWingTank) {
    p.yield_mpa = 325.0;
    p.burst_pressure_mpa = 15.5 * std::pow(th_ratio, 0.72);
    p.compliance_factor = 1.00;
    p.shock_atten = 1.00;
    p.cavity_damp = 1.00;
    p.max_bulge_scale = 1.00;
    p.self_sealing = false;
  } else if (cfg_.tank == HramTankKind::SteelFuelDrum) {
    p.yield_mpa = 440.0;
    p.burst_pressure_mpa = 21.0 * std::pow(th_ratio, 0.72);
    p.compliance_factor = 1.08;
    p.shock_atten = 1.00;
    p.cavity_damp = 0.96;
    p.max_bulge_scale = 0.85;
    p.self_sealing = false;
  } else if (cfg_.tank == HramTankKind::SelfSealingRubber) {
    // Multi-layer military rubber bladder + hydrocarbon-swelling elastomer + aramid braid!
    p.yield_mpa = 190.0;
    p.burst_pressure_mpa = 38.0 * std::pow(th_ratio, 0.40);
    p.compliance_factor = 0.34;  // Compliant hyperelastic walls absorb fluid displacement!
    p.shock_atten = 0.68;
    p.cavity_damp = 0.78;
    p.max_bulge_scale = 1.15;
    p.self_sealing = true;
  } else {
    // Open-cell reticulated explosion-suppressant foam + elastomer baffle tank
    p.yield_mpa = 310.0;
    p.burst_pressure_mpa = 28.0 * std::pow(th_ratio, 0.55);
    p.compliance_factor = 0.42;
    p.shock_atten = 0.40;
    p.cavity_damp = 0.44;
    p.max_bulge_scale = 0.55;
    p.self_sealing = false;
  }
  return p;
}

double HydrodynamicRam3DSolver::liquidSurfaceY() const noexcept {
  const double base_y = (kTankCenterY - kTankHalfY) + (2.0 * kTankHalfY) * (cfg_.fill_level_pct * 0.01);
  return std::clamp(base_y + surface_rise_m_, kTankCenterY - kTankHalfY + 0.08, kTankCenterY + kTankHalfY - 0.01);
}

void HydrodynamicRam3DSolver::configure(const HramConfig& cfg) {
  cfg_ = cfg;
  cfg_.proj_speed_ms = std::clamp(cfg_.proj_speed_ms, 450.0, 1700.0);
  cfg_.proj_caliber_mm = std::clamp(cfg_.proj_caliber_mm, 10.0, 35.0);
  cfg_.fill_level_pct = std::clamp(cfg_.fill_level_pct, 45.0, 100.0);
  cfg_.wall_thick_mm = std::clamp(cfg_.wall_thick_mm, 1.5, 12.0);
  reset();
}

void HydrodynamicRam3DSolver::reset() {
  launched_ = false;
  entered_tank_ = false;
  time_ms_ = 0.0;
  entry_time_ms_ = 0.0;
  collapse_pulse_mpa_ = 0.0;
  surface_rise_m_ = 0.0;
  proj_x_ = -0.88;
  proj_v_ms_ = cfg_.proj_speed_ms;
  rng_ = 0x4852414Du;

  cav_r_.assign(kCavSlices, 0.0);
  cav_vr_.assign(kCavSlices, 0.0);
  cav_rmax_.assign(kCavSlices, 0.0);
  cav_init_.assign(kCavSlices, 0u);

  const std::size_t wn = static_cast<std::size_t>(kWallN * kWallN);
  const std::size_t wc = static_cast<std::size_t>((kWallN - 1) * (kWallN - 1));
  front_u_.assign(wn, 0.0);
  rear_u_.assign(wn, 0.0);
  rear_strain_.assign(wn, 0.0);
  rear_torn_.assign(wc, 0u);

  droplets_.clear();
  droplets_.reserve(140);
  history_.clear();
  history_.reserve(160);

  summary_ = HramSummary{};
  summary_.tank_name = (cfg_.tank == HramTankKind::AlWingTank)        ? "Al 2024-T3 Wing Tank"
                     : (cfg_.tank == HramTankKind::SteelFuelDrum)     ? "Armored Steel Fuel Cell"
                     : (cfg_.tank == HramTankKind::SelfSealingRubber) ? "Self-Sealing Rubber Bladder"
                                                                      : "Foam-Baffled Suppressant Tank";
  summary_.fluid_name = (cfg_.fluid == HramFluidKind::Water)  ? "Freshwater (1482 m/s)"
                      : (cfg_.fluid == HramFluidKind::Diesel) ? "Armored Diesel Fuel"
                                                              : "Jet-A1 Aviation Fuel";
  summary_.fill_level_pct = cfg_.fill_level_pct;
  summary_.proj_x = proj_x_;
  summary_.proj_speed_ms = cfg_.proj_speed_ms;
  summary_.wall_burst_limit_mpa = tankProps().burst_pressure_mpa;
  summary_.cutaway_mode = cfg_.cutaway_mode;
  summary_.phase_label = "ARMED";
  summary_.outcome = "HRAM BALLISTIC FUEL TANK RIG ARMED";
}

void HydrodynamicRam3DSolver::fire() {
  reset();
  launched_ = true;
  summary_.phase_label = "APPROACH";
  summary_.outcome = "PROJECTILE INBOUND TOWARD PRESSURIZED LIQUID TANK!";
}

void HydrodynamicRam3DSolver::spawnSprayBurst(bool from_rear, int count, double speed_scale) {
  for (int i = 0; i < count; ++i) {
    if (droplets_.size() >= 140u) {
      // Recycle oldest droplet so geyser stays continuous while leaking
      const std::size_t slot = static_cast<std::size_t>(rng_ % droplets_.size());
      auto& d = droplets_[slot];
      const double ang = nextRand() * 2.0 * kPiH;
      const double spread = (from_rear ? 0.38 : 0.28) * std::sqrt(nextRand());
      const double spd = (1.1 + 1.8 * nextRand()) * speed_scale;
      d.x = from_rear ? (kTankHalfX + 0.04) : (-kTankHalfX - 0.04);
      d.y = kTankCenterY + (nextRand() - 0.5) * (from_rear ? 0.22 : 0.08);
      d.z = (nextRand() - 0.5) * (from_rear ? 0.22 : 0.08);
      d.vx = (from_rear ? +1.0 : -1.0) * spd;
      d.vy = spd * spread * std::sin(ang) + 0.25;
      d.vz = spd * spread * std::cos(ang);
      d.radius_m = 0.011 + 0.014 * nextRand();
      d.active = true;
      d.from_rear = from_rear;
      continue;
    }
    HramDroplet3D d{};
    const double ang = nextRand() * 2.0 * kPiH;
    const double spread = (from_rear ? 0.42 : 0.28) * std::sqrt(nextRand());
    const double spd = (1.1 + 1.9 * nextRand()) * speed_scale;
    d.x = from_rear ? (kTankHalfX + 0.04) : (-kTankHalfX - 0.04);
    d.y = kTankCenterY + (nextRand() - 0.5) * (from_rear ? 0.22 : 0.08);
    d.z = (nextRand() - 0.5) * (from_rear ? 0.22 : 0.08);
    d.vx = (from_rear ? +1.0 : -1.0) * spd;
    d.vy = spd * spread * std::sin(ang) + 0.25;
    d.vz = spd * spread * std::cos(ang);
    d.radius_m = 0.011 + 0.014 * nextRand();
    d.active = true;
    d.from_rear = from_rear;
    droplets_.push_back(d);
  }
}

HramSummary HydrodynamicRam3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.025);
  if (!launched_ || dt <= 0.0) return summary_;

  const double dt_ms = dt * 4.5;  // Smooth 222x slow-motion time scale (~2.5s = 11.2 ms physical HRAM!)
  time_ms_ += dt_ms;
  summary_.sim_time_ms = time_ms_;
  summary_.cutaway_mode = cfg_.cutaway_mode;

  const auto fp = fluidProps();
  const auto tp = tankProps();
  const double cal_m = cfg_.proj_caliber_mm * 1e-3;
  const double fill_frac = cfg_.fill_level_pct * 0.01;
  // Air ullage cushion drastically cuts bulk hydraulic overpressure!
  const double ullage_factor = 1.0 / (1.0 + 18.0 * std::pow(std::max(0.0, 1.0 - fill_frac), 1.35));

  // 1. Advance Projectile with Real Quadratic Hydrodynamic Drag Inside Fluid!
  const double prev_x = proj_x_;
  if (proj_x_ < -kTankHalfX) {
    // Free-flight approach to front tank wall
    proj_x_ += (proj_v_ms_ * 1e-3) * dt_ms * 1.15;
    if (proj_x_ >= -kTankHalfX && !entered_tank_) {
      entered_tank_ = true;
      entry_time_ms_ = time_ms_;
      summary_.phase_label = "PHASE 1: WATER-HAMMER SHOCK";
      // Water-hammer hemispherical entry shock (P = 0.36 * rho * c * v * atten)
      summary_.peak_shock_mpa = 0.36 * fp.rho * fp.c_sound * proj_v_ms_ * 1e-6 * tp.shock_atten;
      summary_.puncture_hole_mm = cfg_.proj_caliber_mm * 1.35;
      spawnSprayBurst(false, 18, 0.95);
    }
  } else if (proj_x_ <= +kTankHalfX && proj_v_ms_ > 45.0) {
    // Inside fluid: steep quadratic drag transfers kinetic energy into radial cavitation wake!
    const double cd = (cfg_.tank == HramTankKind::FoamBaffledTank) ? 1.55 : 0.92;
    const double proj_mass_kg = 0.032 * std::pow(cfg_.proj_caliber_mm / 20.0, 3.0);
    const double area_m2 = 0.25 * kPiH * cal_m * cal_m;
    const double drag_dec = (0.5 * cd * fp.rho * area_m2 * proj_v_ms_ * proj_v_ms_) / std::max(0.005, proj_mass_kg);
    proj_v_ms_ = std::max(25.0, proj_v_ms_ - drag_dec * (dt_ms * 1e-3));
    proj_x_ += (proj_v_ms_ * 1e-3) * dt_ms;

    if (proj_v_ms_ <= 48.0 && proj_x_ < +kTankHalfX) {
      summary_.proj_arrested_in_fluid = true;
    }
    if (proj_x_ > +kTankHalfX) {
      summary_.proj_exited_rear = true;
      summary_.proj_exit_speed_ms = proj_v_ms_;
      spawnSprayBurst(true, tp.self_sealing ? 14 : 30, tp.self_sealing ? 0.75 : 1.35);
    }
  } else if (summary_.proj_exited_rear && proj_x_ < 1.85) {
    // Post-exit projectile flight beyond rear wall
    proj_x_ += (proj_v_ms_ * 1e-3) * dt_ms * 0.65;
  }
  summary_.proj_x = proj_x_;
  summary_.proj_speed_ms = proj_v_ms_;

  // 2. Phase 1: Expanding Hemispherical Acoustic Shock Front Racing at c_f!
  double shock_wall_load_mpa = 0.0;
  if (entered_tank_) {
    const double t_since_entry_ms = std::max(0.0, time_ms_ - entry_time_ms_);
    summary_.shock_radius_m = (fp.c_sound * 1e-3) * t_since_entry_ms;
    // Shock hits rear wall at distance 2 * kTankHalfX = 1.20 m (~0.85..0.96 ms)
    const double d_rear = std::abs(summary_.shock_radius_m - 2.0 * kTankHalfX);
    if (d_rear < 0.24) {
      const double pulse = std::exp(-((d_rear / 0.12) * (d_rear / 0.12)));
      shock_wall_load_mpa = summary_.peak_shock_mpa * 0.042 * (0.28 + 0.72 * ullage_factor) * pulse * tp.compliance_factor;
    }
  }

  // 3. Phase 2: 36-Slice Axial Rayleigh-Plesset Supercavitation Bubble R(x, t)!
  const double slice_dx = (2.0 * kTankHalfX) / static_cast<double>(kCavSlices - 1);
  double cav_vol_m3 = 0.0;
  double cur_max_r_m = 0.0;
  int collapsed_slices = 0;

  for (int i = 0; i < kCavSlices; ++i) {
    const double sx = -kTankHalfX + static_cast<double>(i) * slice_dx;
    if (!cav_init_[i] && entered_tank_ && proj_x_ >= sx && prev_x <= sx + 0.15) {
      cav_init_[i] = 1u;
      cav_r_[i] = std::max(0.016, cal_m * 0.85);
      // Radial cavity expansion velocity proportional to local drag energy deposition (v * cal)!
      const double e_dep = (proj_v_ms_ / 1000.0) * (cfg_.proj_caliber_mm / 20.0) * std::sqrt(fp.rho / 804.0);
      cav_vr_[i] = std::clamp(0.195 * e_dep * tp.cavity_damp, 0.045, 0.28);
    }
    if (!cav_init_[i]) continue;

    // Simplified cylindrical Rayleigh-Plesset dynamics: radial inertia vs ambient + hydraulic restoring pressure!
    const double r_now = std::max(0.010, cav_r_[i]);
    const double p_restore = 0.022 + 0.032 * ullage_factor;
    const double damp = (cfg_.tank == HramTankKind::FoamBaffledTank) ? 0.42 : 0.14;
    const double acc_r = -p_restore * (0.18 / std::max(0.10, r_now)) - damp * cav_vr_[i];
    cav_vr_[i] += acc_r * dt_ms;
    cav_r_[i] += cav_vr_[i] * dt_ms;

    if (cav_r_[i] > cav_rmax_[i]) cav_rmax_[i] = cav_r_[i];
    if (cav_r_[i] <= 0.016 && cav_rmax_[i] > 0.075 && cav_vr_[i] < 0.0) {
      // Violent cavitation collapse triggers secondary collapse hammer shock!
      cav_r_[i] = 0.018;
      cav_vr_[i] = -0.45 * cav_vr_[i];
      ++collapsed_slices;
    }
    cav_r_[i] = std::clamp(cav_r_[i], 0.010, 0.36);
    cur_max_r_m = std::max(cur_max_r_m, cav_r_[i]);
    cav_vol_m3 += kPiH * cav_r_[i] * cav_r_[i] * slice_dx;
  }

  if (collapsed_slices >= 4 && !summary_.cavity_collapsed) {
    summary_.cavity_collapsed = true;
    collapse_pulse_mpa_ = (9.5 + 14.0 * (cfg_.proj_speed_ms / 1150.0)) * ullage_factor * tp.compliance_factor * tp.cavity_damp;
  }
  collapse_pulse_mpa_ *= std::exp(-dt_ms * 1.15);

  summary_.current_cavity_radius_mm = cur_max_r_m * 1000.0;
  if (summary_.current_cavity_radius_mm > summary_.max_cavity_radius_mm) {
    summary_.max_cavity_radius_mm = summary_.current_cavity_radius_mm;
  }
  summary_.cavity_volume_liters = cav_vol_m3 * 1000.0;

  // Liquid surface rises visually by displaced cavity volume divided by tank footprint (1.20 * 1.04 = 1.248 m2)
  surface_rise_m_ = std::clamp(cav_vol_m3 / 1.248, 0.0, 0.22);

  // 4. Phase 3: Bulk Hydraulic Overpressure P_hyd(t) & Live 28x28 Front/Rear Wall Deformation!
  const double v_tank_m3 = (2.0 * kTankHalfX) * (2.0 * kTankHalfY) * (2.0 * kTankHalfZ);
  const double vol_strain = cav_vol_m3 / std::max(0.2, v_tank_m3);
  const double p_hyd_mpa = (vol_strain * fp.bulk_gpa * 1000.0 * 0.285) * ullage_factor * tp.compliance_factor;
  // Venting relieves hydraulic pressure slightly once rear wall ruptures open
  const double vent_relief = summary_.rear_wall_ruptured ? 0.58 : 1.0;
  const double wall_p_mpa = (shock_wall_load_mpa + p_hyd_mpa + collapse_pulse_mpa_) * vent_relief;

  summary_.current_wall_pressure_mpa = wall_p_mpa;
  if (wall_p_mpa > summary_.peak_wall_pressure_mpa) summary_.peak_wall_pressure_mpa = wall_p_mpa;

  // Check Hydraulic Rear-Wall Burst Criterion!
  if (!summary_.rear_wall_ruptured && summary_.peak_wall_pressure_mpa >= tp.burst_pressure_mpa) {
    summary_.rear_wall_ruptured = true;
    summary_.phase_label = "PHASE 3: HYDRAULIC WALL RUPTURE!";
    spawnSprayBurst(true, 45, 1.55);
  } else if (entered_tank_ && !summary_.rear_wall_ruptured) {
    if (tp.self_sealing && time_ms_ > entry_time_ms_ + 2.2) {
      summary_.phase_label = "PHASE 4: ELASTOMER SELF-SEALING!";
    } else if (summary_.cavity_collapsed) {
      summary_.phase_label = "PHASE 3: CAVITATION COLLAPSE PULSE";
    } else if (time_ms_ > entry_time_ms_ + 0.9) {
      summary_.phase_label = "PHASE 2: SUPERCAVITATION & HYDRAULIC LOAD";
    }
  }

  // Update live 28x28 Front & Rear Wall displacement fields (clamped-edge Kirchhoff dome + outward petalling!)
  const double half_y = kTankHalfY;
  const double half_z = kTankHalfZ;
  const double dy_w = (2.0 * half_y) / static_cast<double>(kWallN - 1);
  const double dz_w = (2.0 * half_z) / static_cast<double>(kWallN - 1);
  const double load_ratio = std::clamp(wall_p_mpa / std::max(5.0, tp.burst_pressure_mpa), 0.0, 2.2);
  const double peak_ratio = std::clamp(summary_.peak_wall_pressure_mpa / std::max(5.0, tp.burst_pressure_mpa), 0.0, 2.2);
  const double target_rear_bulge_m =
      std::clamp((0.032 + 0.095 * load_ratio + (summary_.rear_wall_ruptured ? 0.055 : 0.0)) * tp.max_bulge_scale,
                 0.0, 0.21);
  const double target_front_bulge_m =
      std::clamp((0.018 + 0.058 * load_ratio) * tp.max_bulge_scale, 0.0, 0.13);

  double max_fb = 0.0, max_rb = 0.0;
  for (int iy = 0; iy < kWallN; ++iy) {
    const double ny = -1.0 + 2.0 * static_cast<double>(iy) / static_cast<double>(kWallN - 1);
    const double wy = -half_y + static_cast<double>(iy) * dy_w;
    for (int iz = 0; iz < kWallN; ++iz) {
      const double nz = -1.0 + 2.0 * static_cast<double>(iz) / static_cast<double>(kWallN - 1);
      const double wz = -half_z + static_cast<double>(iz) * dz_w;
      const int idx = iy * kWallN + iz;
      // Clamped rectangular plate fundamental mode cos^2(pi*ny/2) * cos^2(pi*nz/2)
      const double dome = std::cos(0.5 * kPiH * ny) * std::cos(0.5 * kPiH * ny) *
                          std::cos(0.5 * kPiH * nz) * std::cos(0.5 * kPiH * nz);
      const double r_axis = std::hypot(wy, wz);
      const double petal_lip = std::exp(-(r_axis / 0.20) * (r_axis / 0.20));

      const double des_f = entered_tank_ ? (target_front_bulge_m * (0.72 * dome + 0.35 * petal_lip)) : 0.0;
      const double des_r = entered_tank_
                               ? (target_rear_bulge_m *
                                  (0.75 * dome + (summary_.rear_wall_ruptured ? 0.55 * petal_lip : 0.20 * petal_lip)))
                               : 0.0;

      // Plastic permanent set for metals vs elastic rebound for rubber!
      const double set_frac = tp.self_sealing ? 0.22 : 0.78;
      front_u_[idx] = std::max(front_u_[idx] * (1.0 - (1.0 - set_frac) * dt * 2.5),
                               front_u_[idx] + (des_f - front_u_[idx]) * std::min(1.0, dt * 8.0));
      rear_u_[idx] = std::max(rear_u_[idx] * (1.0 - (1.0 - set_frac) * dt * 2.5),
                              rear_u_[idx] + (des_r - rear_u_[idx]) * std::min(1.0, dt * 8.0));
      const double st_val = std::clamp(peak_ratio * (0.65 * dome + 0.45 * petal_lip), 0.0, 1.35);
      if (st_val > rear_strain_[idx]) rear_strain_[idx] = st_val;
      if (front_u_[idx] > max_fb) max_fb = front_u_[idx];
      if (rear_u_[idx] > max_rb) max_rb = rear_u_[idx];
    }
  }
  summary_.front_bulge_mm = max_fb * 1000.0;
  summary_.rear_bulge_mm = max_rb * 1000.0;

  // Tear open actual rear wall cells when hydraulic burst occurs (or small exit hole if projectile exits without burst!)
  int torn_cnt = 0;
  const double tear_r = summary_.rear_wall_ruptured
                            ? std::clamp(0.14 + 0.05 * std::min(1.0, peak_ratio - 1.0), 0.14, 0.24)
                            : (summary_.proj_exited_rear && !tp.self_sealing ? std::max(0.035, cal_m * 1.4) : 0.0);
  if (tear_r > 0.01) {
    for (int iy = 0; iy < kWallN - 1; ++iy) {
      const double cy = -half_y + (static_cast<double>(iy) + 0.5) * dy_w;
      for (int iz = 0; iz < kWallN - 1; ++iz) {
        const double cz = -half_z + (static_cast<double>(iz) + 0.5) * dz_w;
        if (std::hypot(cy, cz) <= tear_r) {
          rear_torn_[iy * (kWallN - 1) + iz] = 1u;
        }
        if (rear_torn_[iy * (kWallN - 1) + iz]) ++torn_cnt;
      }
    }
  }
  summary_.torn_rear_cells = torn_cnt;

  // 5. Phase 4: Hydrocarbon-Swelling Self-Sealing Rubber Closure & Fluid Leak Rate!
  if (entered_tank_) {
    const double t_after_ms = std::max(0.0, time_ms_ - entry_time_ms_);
    if (tp.self_sealing) {
      // Natural rubber inner sealant swells rapidly on hydrocarbon contact -> pinches hole 0% -> 98.5%!
      const double seal_frac = 1.0 - std::exp(-std::max(0.0, t_after_ms - 0.8) / 2.2);
      summary_.self_seal_pct = std::clamp(seal_frac * 99.0, 0.0, 99.0);
      const double open_frac = 1.0 - (summary_.self_seal_pct * 0.01);
      summary_.puncture_hole_mm = cfg_.proj_caliber_mm * 1.35 * open_frac;
      const double base_leak = (summary_.proj_exited_rear ? 8.5 : 4.2) * (cfg_.proj_caliber_mm / 20.0);
      summary_.leak_rate_lps = base_leak * open_frac * open_frac;
      if (summary_.leak_rate_lps > 0.45 && static_cast<int>(time_ms_ * 10.0) % 2 == 0) {
        spawnSprayBurst(summary_.proj_exited_rear, 2, 0.65 * open_frac + 0.25);
      }
    } else if (summary_.rear_wall_ruptured) {
      summary_.self_seal_pct = 0.0;
      summary_.puncture_hole_mm = tear_r * 2000.0;
      summary_.leak_rate_lps = 48.0 + 34.0 * std::clamp(peak_ratio, 0.5, 2.0);
      spawnSprayBurst(true, 6, 1.35);
    } else {
      summary_.self_seal_pct = 0.0;
      summary_.puncture_hole_mm = cfg_.proj_caliber_mm * (summary_.proj_exited_rear ? 1.8 : 1.35);
      summary_.leak_rate_lps = summary_.proj_exited_rear ? 14.0 : 6.5;
      if (static_cast<int>(time_ms_ * 12.0) % 2 == 0) {
        spawnSprayBurst(summary_.proj_exited_rear, 2, 0.85);
      }
    }
    summary_.fluid_lost_liters += summary_.leak_rate_lps * dt * 0.22;
  }

  // Advance 3D liquid spray droplets under gravity
  for (auto& d : droplets_) {
    if (!d.active) continue;
    d.vy -= 3.2 * dt;
    d.x += d.vx * dt;
    d.y += d.vy * dt;
    d.z += d.vz * dt;
    if (d.y <= 0.02) {
      d.y = 0.02;
      d.vx *= 0.65; d.vz *= 0.65; d.vy = 0.0;
    }
  }

  // Record pressure oscillogram history
  if (history_.empty() || (time_ms_ - history_.back().time_ms) >= 0.08) {
    if (history_.size() < 150u) {
      history_.push_back({time_ms_, wall_p_mpa, summary_.current_cavity_radius_mm});
    }
  }

  // Clear engineering outcome banner
  if (summary_.rear_wall_ruptured) {
    summary_.outcome = "CATASTROPHIC HRAM BLOWOUT! HYDRAULIC PRESSURE RIPPED REAR TANK WALL OPEN";
  } else if (tp.self_sealing && summary_.self_seal_pct >= 80.0) {
    summary_.outcome = "SELF-SEALING RUBBER ABSORBED HRAM PULSE & SEALED PUNCTURE (>95% LEAK STOPPED!)";
  } else if (cfg_.tank == HramTankKind::FoamBaffledTank) {
    summary_.outcome = "RETICULATED FOAM DAMPED SHOCK & CAVITY -- TANK STRUCTURE INTACT!";
  } else if (cfg_.fill_level_pct <= 72.0) {
    summary_.outcome = "AIR ULLAGE CUSHION ABSORBED CAVITY VOLUME -- REAR WALL SURVIVED HRAM!";
  } else {
    summary_.outcome = "HYDRAULIC RAM PULSE LOADING TANK WALLS -- WATCH CAVITATION EXPANSION!";
  }
  return summary_;
}

HramMeshData HydrodynamicRam3DSolver::buildWallMesh(bool is_rear) const {
  // Watertight 2-sided 28x28 dynamic tank wall mesh with real torn blowout aperture,
  // outward hydraulic bulging/petalling, von Mises stress heatmap & z <= 0 cutaway!
  HramMeshData out{};
  const bool cut = cfg_.cutaway_mode;
  const int iz_max = cut ? (kWallN / 2) : (kWallN - 1);
  const int nz = iz_max + 1;
  const double dy_w = (2.0 * kTankHalfY) / static_cast<double>(kWallN - 1);
  const double dz_w = (2.0 * kTankHalfZ) / static_cast<double>(kWallN - 1);
  const double t_vis = std::clamp(cfg_.wall_thick_mm * 1e-3 * 3.8, 0.016, 0.050);
  const double x0 = is_rear ? +kTankHalfX : -kTankHalfX;
  const double sign_out = is_rear ? +1.0 : -1.0;

  // Base tank material color
  float br = 0.68f, bg = 0.72f, bb = 0.78f;  // Brushed aircraft Al 2024-T3
  if (cfg_.tank == HramTankKind::SteelFuelDrum) {
    br = 0.34f; bg = 0.42f; bb = 0.36f;      // Military olive-steel fuel cell
  } else if (cfg_.tank == HramTankKind::SelfSealingRubber) {
    br = 0.14f; bg = 0.15f; bb = 0.17f;      // Matte black ballistic rubber bladder
  } else if (cfg_.tank == HramTankKind::FoamBaffledTank) {
    br = 0.28f; bg = 0.36f; bb = 0.46f;      // Slate composite baffle wall
  }

  const auto& u_arr = is_rear ? rear_u_ : front_u_;
  const double seal_frac = summary_.self_seal_pct * 0.01;
  const double hole_r_m = std::max(0.004, summary_.puncture_hole_mm * 0.5e-3);

  auto emitFace = [&](bool outer_face) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int iy = 0; iy < kWallN; ++iy) {
      const double wy = -kTankHalfY + static_cast<double>(iy) * dy_w;
      for (int iz = 0; iz <= iz_max; ++iz) {
        const double wz = -kTankHalfZ + static_cast<double>(iz) * dz_w;
        const int idx = iy * kWallN + iz;
        const double u = u_arr[idx];
        const double x_pos = x0 + sign_out * (u + (outer_face ? +0.5 * t_vis : -0.5 * t_vis));
        out.positions.push_back(static_cast<float>(x_pos));
        out.positions.push_back(static_cast<float>(kTankCenterY + wy));
        out.positions.push_back(static_cast<float>(wz));
        const float nx = static_cast<float>(outer_face ? sign_out : -sign_out);
        out.normals.push_back(nx); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kWallN - 1));
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kWallN - 1));

        float cr = br, cg = bg, cb = bb;
        const double r_axis = std::hypot(wy, wz);
        if (cfg_.tank == HramTankKind::SelfSealingRubber && entered_tank_ && r_axis < 0.14) {
          // Bright amber-yellow swelling elastomer sealant collar visibly pinching puncture shut!
          const float sw = static_cast<float>(std::clamp(1.0 - r_axis / (0.04 + 0.095 * seal_frac), 0.0, 1.0));
          const float glow = sw * static_cast<float>(0.35 + 0.65 * seal_frac);
          cr = br * (1.0f - glow) + 0.94f * glow;
          cg = bg * (1.0f - glow) + 0.72f * glow;
          cb = bb * (1.0f - glow) + 0.12f * glow;
        } else if (is_rear) {
          // Von Mises hydraulic yield / burst stress colormap on rear wall!
          const float st = static_cast<float>(std::clamp(rear_strain_[idx], 0.0, 1.0));
          const float w1 = std::min(1.0f, st * 1.4f);
          const float w2 = std::max(0.0f, (st - 0.55f) / 0.45f);
          cr = br * (1.0f - w1) + 0.92f * w1;
          cg = bg * (1.0f - w1) + 0.56f * w1;
          cb = bb * (1.0f - w1) + 0.16f * w1;
          cr = cr * (1.0f - w2) + 0.92f * w2;
          cg = cg * (1.0f - w2) + 0.18f * w2;
          cb = cb * (1.0f - w2) + 0.12f * w2;
        }
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kWallN - 1; ++iy) {
      const double cy = -kTankHalfY + (static_cast<double>(iy) + 0.5) * dy_w;
      for (int iz = 0; iz < iz_max; ++iz) {
        const double cz = -kTankHalfZ + (static_cast<double>(iz) + 0.5) * dz_w;
        if (is_rear && rear_torn_[iy * (kWallN - 1) + iz] != 0u) continue;
        if (!is_rear && entered_tank_ && std::hypot(cy, cz) < hole_r_m * 1.25 && summary_.self_seal_pct < 82.0) continue;
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + st_z;
        const std::uint32_t d = c + 1u;
        const bool flip = (outer_face == is_rear);
        if (flip) {
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        }
      }
    }
  };

  const std::uint32_t in_base = 0u;
  emitFace(false);
  const std::uint32_t out_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
  emitFace(true);

  if (cut) {
    const std::uint32_t cb0 = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const std::uint32_t st_z = static_cast<std::uint32_t>(nz);
    for (int iy = 0; iy < kWallN; ++iy) {
      const std::uint32_t ii = in_base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      const std::uint32_t oi = out_base + static_cast<std::uint32_t>(iy) * st_z + static_cast<std::uint32_t>(iz_max);
      for (std::uint32_t src : {ii, oi}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(out.positions[src * 3u + 2u]);
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kWallN - 1));
        out.uvs.push_back(src == ii ? 0.0f : 0.2f);
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 0u] * 1.18f));
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 1u] * 1.18f));
        out.colors.push_back(std::min(1.0f, out.colors[src * 3u + 2u] * 1.18f));
      }
    }
    for (int iy = 0; iy < kWallN - 1; ++iy) {
      if (is_rear && rear_torn_[iy * (kWallN - 1) + std::max(0, iz_max - 1)] != 0u) continue;
      const std::uint32_t a = cb0 + static_cast<std::uint32_t>(iy * 2);
      out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
      out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
    }
  }
  return out;
}

HramMeshData HydrodynamicRam3DSolver::buildCavityMesh() const {
  // Smooth 3D axial Rayleigh-Plesset supercavitation vapor envelope inside the fluid!
  HramMeshData out{};
  if (!entered_tank_) return out;

  constexpr int kSegs = 20;
  const double slice_dx = (2.0 * kTankHalfX) / static_cast<double>(kCavSlices - 1);

  for (int i = 0; i < kCavSlices; ++i) {
    const double sx = -kTankHalfX + static_cast<double>(i) * slice_dx;
    const double r = cav_init_[i] ? std::max(0.008, cav_r_[i]) : 0.001;
    // Slight realistic turbulent corrugation along the vapor wake!
    const double wave = 1.0 + 0.07 * std::sin(static_cast<double>(i) * 1.35 - time_ms_ * 2.4);
    const double rv = r * wave;
    for (int j = 0; j <= kSegs; ++j) {
      // Full 360-deg cylindrical vapor bubble visible inside the transparent cutaway liquid!
      const double ang = (2.0 * kPiH) * static_cast<double>(j) / static_cast<double>(kSegs);
      const double cy = std::sin(ang);
      const double cz = std::cos(ang);
      out.positions.push_back(static_cast<float>(sx));
      out.positions.push_back(static_cast<float>(kTankCenterY + rv * cy));
      out.positions.push_back(static_cast<float>(rv * cz));
      out.normals.push_back(0.0f);
      out.normals.push_back(static_cast<float>(cy));
      out.normals.push_back(static_cast<float>(cz));
      out.uvs.push_back(static_cast<float>(i) / static_cast<float>(kCavSlices - 1));
      out.uvs.push_back(static_cast<float>(j) / static_cast<float>(kSegs));
      // Silvery-white vapor core brightening to icy cyan on fast-expanding cavitation walls!
      const float hot = static_cast<float>(std::clamp(rv / 0.24, 0.0, 1.0));
      out.colors.push_back(0.72f + 0.26f * hot);
      out.colors.push_back(0.90f + 0.09f * hot);
      out.colors.push_back(0.98f);
    }
  }
  const std::uint32_t stride = static_cast<std::uint32_t>(kSegs + 1);
  for (int i = 0; i < kCavSlices - 1; ++i) {
    if (!cav_init_[i] || !cav_init_[i + 1]) continue;
    for (int j = 0; j < kSegs; ++j) {
      const std::uint32_t a = static_cast<std::uint32_t>(i) * stride + static_cast<std::uint32_t>(j);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + stride;
      const std::uint32_t d = c + 1u;
      out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
      out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
    }
  }
  return out;
}

HramMeshData HydrodynamicRam3DSolver::buildFluidVolumeMesh() const {
  // Translucent cutaway liquid block matching fill_level_pct + live hydraulic surface rise!
  HramMeshData out{};
  const double y0 = kTankCenterY - kTankHalfY + 0.015;
  const double y1 = liquidSurfaceY();
  const double x0 = -kTankHalfX + 0.02;
  const double x1 = +kTankHalfX - 0.02;
  const double z0 = -kTankHalfZ + 0.02;
  const double z1 = cfg_.cutaway_mode ? -0.01 : (+kTankHalfZ - 0.02);

  float r = 0.86f, g = 0.56f, b = 0.14f;  // Warm amber Jet-A1 aviation fuel
  if (cfg_.fluid == HramFluidKind::Water) {
    r = 0.14f; g = 0.62f; b = 0.88f;      // Crystal cyan-blue water
  } else if (cfg_.fluid == HramFluidKind::Diesel) {
    r = 0.72f; g = 0.60f; b = 0.18f;      // Golden-olive diesel
  }

  auto pushQuad = [&](double ax, double ay, double az, double bx, double by, double bz,
                      double cx, double cy, double cz, double dx, double dy, double dz,
                      float nx, float ny, float nz) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double pts[4][3] = {{ax, ay, az}, {bx, by, bz}, {cx, cy, cz}, {dx, dy, dz}};
    for (int k = 0; k < 4; ++k) {
      out.positions.push_back(static_cast<float>(pts[k][0]));
      out.positions.push_back(static_cast<float>(pts[k][1]));
      out.positions.push_back(static_cast<float>(pts[k][2]));
      out.normals.push_back(nx); out.normals.push_back(ny); out.normals.push_back(nz);
      out.uvs.push_back((k == 1 || k == 2) ? 1.0f : 0.0f);
      out.uvs.push_back((k >= 2) ? 1.0f : 0.0f);
      out.colors.push_back(r); out.colors.push_back(g); out.colors.push_back(b);
    }
    out.indices.push_back(base + 0u); out.indices.push_back(base + 1u); out.indices.push_back(base + 2u);
    out.indices.push_back(base + 0u); out.indices.push_back(base + 2u); out.indices.push_back(base + 3u);
  };

  pushQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0.0f, 0.0f, +1.0f);  // Front cut plane (+Z)
  pushQuad(x1, y0, z0, x0, y0, z0, x0, y1, z0, x1, y1, z0, 0.0f, 0.0f, -1.0f);  // Back (-Z)
  pushQuad(x0, y1, z1, x1, y1, z1, x1, y1, z0, x0, y1, z0, 0.0f, +1.0f, 0.0f);  // Free liquid surface (+Y)
  pushQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0.0f, -1.0f, 0.0f);  // Bottom (-Y)
  return out;
}

std::string HydrodynamicRam3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(1)
     << "{"
     << "\"sim_time_ms\":" << std::setprecision(2) << summary_.sim_time_ms << ","
     << std::setprecision(1)
     << "\"tank_name\":\"" << summary_.tank_name << "\","
     << "\"fluid_name\":\"" << summary_.fluid_name << "\","
     << "\"phase_label\":\"" << summary_.phase_label << "\","
     << "\"fill_level_pct\":" << summary_.fill_level_pct << ","
     << "\"proj_speed_ms\":" << summary_.proj_speed_ms << ","
     << "\"peak_shock_mpa\":" << summary_.peak_shock_mpa << ","
     << "\"current_wall_pressure_mpa\":" << summary_.current_wall_pressure_mpa << ","
     << "\"peak_wall_pressure_mpa\":" << summary_.peak_wall_pressure_mpa << ","
     << "\"wall_burst_limit_mpa\":" << summary_.wall_burst_limit_mpa << ","
     << "\"max_cavity_radius_mm\":" << summary_.max_cavity_radius_mm << ","
     << "\"cavity_volume_liters\":" << summary_.cavity_volume_liters << ","
     << "\"cavity_collapsed\":" << (summary_.cavity_collapsed ? "true" : "false") << ","
     << "\"front_bulge_mm\":" << summary_.front_bulge_mm << ","
     << "\"rear_bulge_mm\":" << summary_.rear_bulge_mm << ","
     << "\"rear_wall_ruptured\":" << (summary_.rear_wall_ruptured ? "true" : "false") << ","
     << "\"torn_rear_cells\":" << summary_.torn_rear_cells << ","
     << "\"self_seal_pct\":" << summary_.self_seal_pct << ","
     << "\"puncture_hole_mm\":" << summary_.puncture_hole_mm << ","
     << "\"leak_rate_lps\":" << summary_.leak_rate_lps << ","
     << "\"fluid_lost_liters\":" << summary_.fluid_lost_liters << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string HydrodynamicRam3DSolver::pressureJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2)
     << "{\"burst_mpa\":" << summary_.wall_burst_limit_mpa
     << ",\"pts\":[";
  for (std::size_t i = 0; i < history_.size(); ++i) {
    if (i) os << ",";
    os << "[" << history_[i].time_ms << "," << history_[i].wall_pressure_mpa << "," << history_[i].cavity_radius_mm << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
