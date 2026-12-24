// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/hydraulic_press_crash_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

PressSpecimenType parsePressSpecimenType(std::string_view name) noexcept {
  if (name == "paper") return PressSpecimenType::PaperReamStack;
  if (name == "brick") return PressSpecimenType::BrickMasonryStack;
  if (name == "bearing" || name == "52100") return PressSpecimenType::BearingSteel52100;
  if (name == "rubber") return PressSpecimenType::RubberElastomerBlock;
  if (name == "timber" || name == "wood") return PressSpecimenType::TimberOakBlock;
  if (name == "cfrp" || name == "composite") return PressSpecimenType::CfrpCompositeTube;
  if (name == "honeycomb") return PressSpecimenType::AlHoneycombCore;
  if (name == "can" || name == "yoshimura") return PressSpecimenType::YoshimuraThinCan;
  return PressSpecimenType::TemperedGlassRupert;
}

double HydraulicPressCrash3DSolver::analyticalCylinderBucklingMpa(
    double youngs_gpa, double poisson, double wall_mm, double radius_mm) noexcept {
  const double e_mpa = std::max(10.0, youngs_gpa * 1000.0);
  const double nu = std::clamp(poisson, 0.05, 0.49);
  const double t = std::max(0.05, wall_mm);
  const double r = std::max(1.0, radius_mm);
  return (e_mpa / std::sqrt(3.0 * (1.0 - nu * nu))) * (t / r);
}

HydraulicPressCrash3DSolver::HydraulicPressCrash3DSolver(const HydraulicPress500tConfig& cfg) {
  configure(cfg);
}

void HydraulicPressCrash3DSolver::loadSpecimenProps() {
  switch (cfg_.specimen) {
    case PressSpecimenType::TemperedGlassRupert:
      summary_.specimen_name = "Tempered Glass (Prince Rupert)";
      youngs_gpa_ = 72.0; crit_stress_mpa_ = 420.0; area_mm2_ = 3200.0;
      density_kg_m3_ = 2500.0; cp_j_kgk_ = 840.0; crit_strain_ = 0.065;
      brittle_explosion_ = true; summary_.modal_freq_hz = 2850.0;
      break;
    case PressSpecimenType::PaperReamStack:
      summary_.specimen_name = "500-Sheet Paper Ream";
      youngs_gpa_ = 2.4; crit_stress_mpa_ = 165.0; area_mm2_ = 14000.0;
      density_kg_m3_ = 820.0; cp_j_kgk_ = 1340.0; crit_strain_ = 0.42;
      brittle_explosion_ = true; summary_.modal_freq_hz = 420.0;
      break;
    case PressSpecimenType::BrickMasonryStack:
      summary_.specimen_name = "Clay Brick Stack";
      youngs_gpa_ = 16.0; crit_stress_mpa_ = 38.0; area_mm2_ = 16000.0;
      density_kg_m3_ = 1920.0; cp_j_kgk_ = 840.0; crit_strain_ = 0.09;
      brittle_explosion_ = true; summary_.modal_freq_hz = 740.0;
      break;
    case PressSpecimenType::BearingSteel52100:
      summary_.specimen_name = "AISI 52100 Ball Bearing";
      youngs_gpa_ = 210.0; crit_stress_mpa_ = 2450.0; area_mm2_ = 1600.0;
      density_kg_m3_ = 7810.0; cp_j_kgk_ = 475.0; crit_strain_ = 0.14;
      brittle_explosion_ = true; summary_.modal_freq_hz = 3400.0;
      break;
    case PressSpecimenType::RubberElastomerBlock:
      summary_.specimen_name = "Vulcanized Rubber Block";
      youngs_gpa_ = 0.08; crit_stress_mpa_ = 32.0; area_mm2_ = 9000.0;
      density_kg_m3_ = 1150.0; cp_j_kgk_ = 1900.0; crit_strain_ = 0.68;
      brittle_explosion_ = false; summary_.modal_freq_hz = 120.0;
      break;
    case PressSpecimenType::TimberOakBlock:
      summary_.specimen_name = "Seasoned Oak Block";
      youngs_gpa_ = 12.5; crit_stress_mpa_ = 58.0; area_mm2_ = 10000.0;
      density_kg_m3_ = 720.0; cp_j_kgk_ = 1760.0; crit_strain_ = 0.18;
      brittle_explosion_ = true; summary_.modal_freq_hz = 520.0;
      break;
    case PressSpecimenType::CfrpCompositeTube:
      summary_.specimen_name = "CFRP Crash Tube";
      youngs_gpa_ = 140.0; crit_stress_mpa_ = 310.0; area_mm2_ = 1800.0;
      density_kg_m3_ = 1580.0; cp_j_kgk_ = 1020.0; crit_strain_ = 0.25;
      brittle_explosion_ = true; summary_.modal_freq_hz = 1640.0;
      break;
    case PressSpecimenType::AlHoneycombCore:
      summary_.specimen_name = "Al 5052 Honeycomb Core";
      youngs_gpa_ = 3.2; crit_stress_mpa_ = 14.0; area_mm2_ = 12000.0;
      density_kg_m3_ = 130.0; cp_j_kgk_ = 900.0; crit_strain_ = 0.72;
      brittle_explosion_ = false; summary_.modal_freq_hz = 610.0;
      break;
    case PressSpecimenType::YoshimuraThinCan:
      summary_.specimen_name = "Thin Al Cylinder (Yoshimura)";
      youngs_gpa_ = 69.0; crit_stress_mpa_ = analyticalCylinderBucklingMpa(69.0, 0.33, 0.22, 33.0) * 0.45;
      area_mm2_ = 45.0; density_kg_m3_ = 2700.0; cp_j_kgk_ = 897.0; crit_strain_ = 0.12;
      brittle_explosion_ = false; summary_.modal_freq_hz = 1280.0;
      break;
  }
}

void HydraulicPressCrash3DSolver::configure(const HydraulicPress500tConfig& cfg) {
  cfg_ = cfg;
  cfg_.max_force_tonnes = std::clamp(cfg_.max_force_tonnes, 5.0, 500.0);
  cfg_.ram_speed_mm_s = std::clamp(cfg_.ram_speed_mm_s, 1.0, 250.0);
  reset();
}

void HydraulicPressCrash3DSolver::reset() {
  time_s_ = 0.0;
  exploded_ = false;
  fragments_.clear();
  summary_ = {};
  loadSpecimenProps();
}

void HydraulicPressCrash3DSolver::spawnExplosionShards(int count, double radial_speed) {
  fragments_.clear();
  fragments_.reserve(static_cast<std::size_t>(count));
  constexpr double kPi = 3.14159265358979323846;
  for (int i = 0; i < count; ++i) {
    const double phi = (static_cast<double>(i) * 2.3999632297);  // golden angle distribution
    const double ring = 0.04 + 0.14 * (static_cast<double>(i % 7) / 6.0);
    const double elev = (static_cast<double>((i * 13) % 11) / 10.0 - 0.3) * 0.16;
    PressFragment3D f{};
    f.x = ring * std::cos(phi);
    f.y = 0.08 + std::max(0.0, elev);
    f.z = ring * std::sin(phi);
    const double spd = radial_speed * (0.65 + 0.7 * (static_cast<double>((i * 7) % 10) / 9.0));
    f.vx = spd * std::cos(phi);
    f.vy = 0.8 + 1.8 * std::sin(static_cast<double>(i) * kPi / 7.0);
    f.vz = spd * std::sin(phi);
    f.size = (count >= 80) ? 0.022 : 0.036;
    f.temp_c = summary_.peak_temp_c;
    f.active = true;
    fragments_.push_back(f);
  }
}

HydraulicPress500tSummary HydraulicPressCrash3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.06);
  time_s_ += dt;
  const double speed = cfg_.drop_hammer_mode ? (cfg_.ram_speed_mm_s * 5.5) : cfg_.ram_speed_mm_s;
  const double specimen_h_mm = 120.0;
  const double max_stroke_mm = specimen_h_mm * 0.82;
  const double prev_stroke = summary_.ram_stroke_mm;
  const double stroke = std::min(max_stroke_mm, time_s_ * speed);
  const double eps = stroke / specimen_h_mm;
  const double max_force_kn = cfg_.max_force_tonnes * 9.80665;

  double stress_mpa = 0.0;
  double impulse = 0.0;

  if (!exploded_) {
    if (cfg_.specimen == PressSpecimenType::RubberElastomerBlock) {
      // Nonlinear Ogden stiffening
      const double lam = std::max(0.25, 1.0 - eps);
      stress_mpa = 8.5 * (1.0 / (lam * lam) - lam);
    } else if (cfg_.specimen == PressSpecimenType::AlHoneycombCore) {
      stress_mpa = (eps < 0.08) ? (crit_stress_mpa_ * eps / 0.08)
                                : (crit_stress_mpa_ * (1.0 + 0.45 * std::pow(std::max(0.0, eps - 0.55) / 0.25, 2.0)));
    } else {
      stress_mpa = std::min(crit_stress_mpa_ * 1.12, youngs_gpa_ * 1000.0 * eps * 0.085 + crit_stress_mpa_ * (eps / crit_strain_));
    }
    const double req_force_kn = stress_mpa * area_mm2_ * 1.0e-3;
    const double clamped_force_kn = std::min(max_force_kn, req_force_kn);
    stress_mpa = (clamped_force_kn * 1.0e3) / area_mm2_;

    if (brittle_explosion_ && (eps >= crit_strain_ || stress_mpa >= crit_stress_mpa_)) {
      exploded_ = true;
      impulse = 1.0;
      const int n_shards = (cfg_.specimen == PressSpecimenType::TemperedGlassRupert) ? 96 : 48;
      const double v_rad = (cfg_.specimen == PressSpecimenType::TemperedGlassRupert ||
                            cfg_.specimen == PressSpecimenType::BearingSteel52100) ? 7.8 : 3.2;
      spawnExplosionShards(n_shards, v_rad);
    }
    summary_.force_kn = clamped_force_kn;
    // Adiabatic plastic work heating (Taylor-Quinney beta = 0.90)
    const double d_work_j = clamped_force_kn * std::max(0.0, stroke - prev_stroke);
    summary_.absorbed_energy_kj += d_work_j * 1.0e-3;
    const double spec_mass = std::max(0.05, (area_mm2_ * 1.0e-6) * (specimen_h_mm * 1.0e-3) * density_kg_m3_);
    summary_.peak_temp_c = std::min(950.0, summary_.peak_temp_c + (0.85 * d_work_j) / (spec_mass * cp_j_kgk_));
  } else {
    // Post-explosion residual debris crunch
    summary_.force_kn = max_force_kn * 0.06 * (1.0 - 0.5 * std::min(1.0, eps));
    stress_mpa = (summary_.force_kn * 1.0e3) / area_mm2_;
    for (auto& f : fragments_) {
      if (!f.active) continue;
      f.vy -= 9.81 * dt;
      f.x += f.vx * dt;
      f.y += f.vy * dt;
      f.z += f.vz * dt;
      f.rx += 7.5 * dt;
      f.ry += 5.4 * dt;
      if (f.y < 0.02) {
        f.y = 0.02;
        f.vy = -f.vy * 0.32;
        f.vx *= 0.80;
        f.vz *= 0.80;
      }
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.ram_stroke_mm = stroke;
  summary_.compression_01 = std::clamp(eps, 0.0, 0.85);
  summary_.force_tonnes = summary_.force_kn / 9.80665;
  summary_.stress_mpa = stress_mpa;
  summary_.radial_bulge_ratio = 1.0 / std::sqrt(std::max(0.18, 1.0 - summary_.compression_01));
  summary_.active_shards = static_cast<int>(fragments_.size());
  summary_.fracture_impulse = impulse;
  summary_.shattered_or_crushed = exploded_ || (summary_.compression_01 > 0.45);
  if (exploded_) {
    summary_.status = (cfg_.specimen == PressSpecimenType::TemperedGlassRupert)
        ? "SUPERSONIC TEMPERED GLASS SHATTER (96 SHARDS)"
        : "CATASTROPHIC BRITTLE EXPLOSION UNDER PRESS";
  } else if (summary_.compression_01 > 0.45) {
    summary_.status = "SEVERE PLASTIC CRUSHING / FOLDING";
  } else {
    summary_.status = "HYDRAULIC COMPRESSION LOADING";
  }
  return summary_;
}

std::string HydraulicPressCrash3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"specimen\":\"%s\",\"stroke_mm\":%.1f,\"compression_01\":%.3f,\"force_kn\":%.1f,"
      "\"force_tonnes\":%.1f,\"stress_mpa\":%.1f,\"bulge\":%.2f,\"peak_temp_c\":%.1f,"
      "\"energy_kj\":%.2f,\"shards\":%d,\"modal_freq_hz\":%.1f,\"fracture_impulse\":%.3f,"
      "\"shattered\":%s,\"status\":\"%s\"}",
      summary_.specimen_name.c_str(),
      summary_.ram_stroke_mm,
      summary_.compression_01,
      summary_.force_kn,
      summary_.force_tonnes,
      summary_.stress_mpa,
      summary_.radial_bulge_ratio,
      summary_.peak_temp_c,
      summary_.absorbed_energy_kj,
      summary_.active_shards,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.shattered_or_crushed ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
