// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/armor_regime_tester_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {

constexpr double kPiA = 3.14159265358979323846;
constexpr double kGravA = 9.81;

struct ProjProps {
  double rho_kg_m3;
  double ld_ratio;
  double nose_bite_bonus_deg;  // Capped APCBC & sharp WHA rods resist ricochet better than blunt slugs
  double yield_mpa;
  bool long_rod;
};

struct AlloyProps {
  double rho_kg_m3;
  double yield_mpa;
  double bhn;
  double spall_brittleness;  // Higher -> wider rear Hopkinson spall window before perforation
};

ProjProps getProjProps(BallisticProjectileKind k) noexcept {
  switch (k) {
    case BallisticProjectileKind::ApfsdsTungsten:
      return {17600.0, 18.0, 8.5, 1350.0, true};
    case BallisticProjectileKind::ApcrSubcaliber:
      return {14800.0, 5.2, 1.5, 1650.0, false};
    case BallisticProjectileKind::AutoCannon30mm:
      return {16800.0, 8.5, 5.0, 1280.0, true};
    case BallisticProjectileKind::ApcbcSteel:
    default:
      return {7850.0, 3.6, 3.5, 1180.0, false};
  }
}

AlloyProps getAlloyProps(ArmorAlloyKind k) noexcept {
  switch (k) {
    case ArmorAlloyKind::Ar500HighHard:
      return {7850.0, 1420.0, 500.0, 1.38};
    case ArmorAlloyKind::Ti6Al4V:
      return {4430.0, 1020.0, 330.0, 0.92};
    case ArmorAlloyKind::Al7075T6:
      return {2810.0, 505.0, 150.0, 0.78};
    case ArmorAlloyKind::Rha300Hb:
    default:
      return {7850.0, 950.0, 300.0, 1.00};
  }
}

/// Core semi-empirical penetration depth P_0 [mm] along line-of-sight using:
/// - Lanz-Odermatt (2000) for high-L/D eroding tungsten rods (APFSDS / APDS),
/// - De Marre / Forrestal-Warren rigid/deforming cavity expansion for APCBC & APCR!
double computeRawPenetrationMm(const ArmorRegimeConfig& cfg, double v_ms, double theta_rad) noexcept {
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);
  const double d_mm = std::clamp(cfg.proj_diameter_mm, 18.0, 130.0);
  const double l_mm = d_mm * pp.ld_ratio;
  const double cos_th = std::max(0.12, std::cos(theta_rad));

  if (pp.long_rod) {
    // Lanz-Odermatt (2000) long-rod equation:
    // P / L = a * (rho_p / rho_t)^0.5 * (cos(theta))^m * exp(-c * R_t / (rho_p * v^2))
    const double rho_ratio = std::sqrt(pp.rho_kg_m3 / ap.rho_kg_m3);
    const double v_km_s = std::max(0.05, v_ms * 1e-3);
    // Target dynamic resistance parameter R_t ~ 2.4 * sigma_y (GPa) scaled by BHN
    const double rt_gpa = (2.25 * ap.yield_mpa * 1e-3) * std::pow(ap.bhn / 300.0, 0.14);
    const double a_coef = 0.96 * (1.0 + 0.08 * std::log(std::max(2.0, pp.ld_ratio / 6.0)));
    const double dyn_p_gpa = 0.5 * (pp.rho_kg_m3 * 1e-3) * v_km_s * v_km_s;  // GPa
    const double exp_term = std::exp(-std::min(18.0, 1.65 * rt_gpa / std::max(0.02, dyn_p_gpa)));
    // Oblique hydrodynamic efficiency drops with cos(theta)^0.22 along LOS
    const double p_los = l_mm * a_coef * rho_ratio * std::pow(cos_th, 0.22) * exp_term;
    return std::max(0.0, p_los);
  } else {
    // De Marre / Forrestal-Warren rigid-to-semi-hydrodynamic full-caliber & APCR penetration:
    // Scales as D * (rho_p / rho_t)^0.48 * (v / v_ref)^1.42 * (950 / sigma_y)^0.52 * cos(theta)^0.35
    const double rho_f = std::pow(pp.rho_kg_m3 / ap.rho_kg_m3, 0.48);
    const double sig_f = std::pow(950.0 / std::max(200.0, ap.yield_mpa), 0.52);
    const double v_ref = 780.0;
    const double ld_f = std::pow(pp.ld_ratio / 3.6, 0.55);
    const double p_los = 1.68 * d_mm * ld_f * rho_f * sig_f *
                         std::pow(std::max(0.0, v_ms) / v_ref, 1.42) * std::pow(cos_th, 0.32);
    return std::max(0.0, p_los);
  }
}

/// Rosenberg-Dekel / Tate-Alekseevskii critical ricochet obliquity angle theta_crit [deg]!
/// Depends physically on impact velocity v0, projectile L/D & density, armor hardness, and plate thickness-to-caliber ratio T/D.
double computeCriticalRicochetDeg(const ArmorRegimeConfig& cfg, double v_ms) noexcept {
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);
  const double d_mm = std::clamp(cfg.proj_diameter_mm, 18.0, 130.0);
  const double td = std::clamp(cfg.thickness_mm / d_mm, 0.25, 4.5);

  // Overmatch (thin plate vs large caliber, T/D < 0.8) dramatically suppresses ricochet ("3-caliber overmatch rule"!)
  const double overmatch_bonus = (td < 0.9) ? (12.0 * (0.9 - td)) : (-2.5 * std::min(1.8, td - 0.9));

  // Higher dynamic pressure (rho_p * v^2) vs armor flow stress lets the nose gouge & bite deeper at steeper angles
  const double dyn_gpa = 0.5 * (pp.rho_kg_m3 * 1e-3) * (v_ms * 1e-3) * (v_ms * 1e-3);
  const double rt_gpa = std::max(0.5, 2.2 * ap.yield_mpa * 1e-3);
  const double bite_ratio = dyn_gpa / rt_gpa;
  // Base ricochet angle scales smoothly from ~50 deg (slow blunt impact on hard steel) to ~79 deg (hypervelocity WHA rod)
  const double vel_term = 17.5 * std::tanh(0.45 * std::log(std::max(0.12, bite_ratio * 2.2)));
  const double hard_pen = (ap.bhn - 300.0) * 0.018;  // Harder AR500 promotes ricochet slightly more than ductile Al/RHA
  const double crit = 59.5 + pp.nose_bite_bonus_deg + vel_term + overmatch_bonus - hard_pen;
  return std::clamp(crit, 44.0, 81.5);
}

}  // namespace

BallisticProjectileKind parseBallisticProjectileKind(std::string_view name) noexcept {
  if (name == "apfsds_tungsten" || name == "apfsds" || name == "wha") {
    return BallisticProjectileKind::ApfsdsTungsten;
  }
  if (name == "apcr_subcaliber" || name == "apcr") {
    return BallisticProjectileKind::ApcrSubcaliber;
  }
  if (name == "autocannon_30mm" || name == "30mm" || name == "apds") {
    return BallisticProjectileKind::AutoCannon30mm;
  }
  return BallisticProjectileKind::ApcbcSteel;
}

ArmorAlloyKind parseArmorAlloyKind(std::string_view name) noexcept {
  if (name == "ar500_high_hard" || name == "ar500" || name == "hha") {
    return ArmorAlloyKind::Ar500HighHard;
  }
  if (name == "ti6al4v" || name == "titanium" || name == "ti") {
    return ArmorAlloyKind::Ti6Al4V;
  }
  if (name == "al7075_t6" || name == "aluminum" || name == "al") {
    return ArmorAlloyKind::Al7075T6;
  }
  return ArmorAlloyKind::Rha300Hb;
}

const char* armorImpactRegimeCode(ArmorImpactRegime r) noexcept {
  switch (r) {
    case ArmorImpactRegime::Ricochet:          return "RICOCHET";
    case ArmorImpactRegime::BulgeDent:         return "BULGE_DENT";
    case ArmorImpactRegime::BulgeWithSpall:    return "BULGE_SPALL";
    case ArmorImpactRegime::DirectPenetration: return "DIRECT_PENETRATION";
  }
  return "BULGE_DENT";
}

RegimePointEval ArmorRegimeTester3DSolver::evaluatePoint(const ArmorRegimeConfig& cfg) noexcept {
  RegimePointEval out{};
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);

  const double v0 = std::clamp(cfg.impact_speed_ms, 150.0, 2200.0);
  const double th_deg = std::clamp(cfg.obliquity_deg, 0.0, 84.0);
  const double th_rad = th_deg * (kPiA / 180.0);
  const double t_mm = std::clamp(cfg.thickness_mm, 12.0, 240.0);
  const double d_m = std::clamp(cfg.proj_diameter_mm, 18.0, 130.0) * 1e-3;
  const double l_m = d_m * pp.ld_ratio;
  const double mass_kg = pp.rho_kg_m3 * (0.25 * kPiA * d_m * d_m * l_m) * (pp.long_rod ? 0.92 : 0.74);

  out.kinetic_energy_mj = 0.5 * mass_kg * v0 * v0 * 1e-6;
  out.effective_los_mm = t_mm / std::max(0.10, std::cos(th_rad));
  out.ricochet_crit_deg = computeCriticalRicochetDeg(cfg, v0);

  // Solve ballistic limit v50 via 22-step bisection where P_los(v50, theta) == effective_los_mm!
  double lo = 80.0, hi = 3600.0;
  for (int it = 0; it < 22; ++it) {
    const double mid = 0.5 * (lo + hi);
    if (computeRawPenetrationMm(cfg, mid, th_rad) >= out.effective_los_mm) {
      hi = mid;
    } else {
      lo = mid;
    }
  }
  out.v50_ballistic_limit_ms = 0.5 * (lo + hi);

  // Spall threshold (Hopkinson tensile stress-wave scabbing): typically 68-82% of v50 depending on armor brittleness
  const double spall_frac = std::clamp(0.78 / std::sqrt(ap.spall_brittleness), 0.58, 0.86);
  out.v_spall_threshold_ms = out.v50_ballistic_limit_ms * spall_frac;
  out.v_bulge_threshold_ms = out.v50_ballistic_limit_ms * 0.28;

  const double p_raw = computeRawPenetrationMm(cfg, v0, th_rad);
  out.depth_ratio = p_raw / std::max(1.0, out.effective_los_mm);

  // Classify exact physical impact regime!
  if (th_deg >= out.ricochet_crit_deg) {
    out.regime = ArmorImpactRegime::Ricochet;
    // Oblique gouge scoop depth (shallow sliding trench along front face)
    const double excess = std::clamp((th_deg - out.ricochet_crit_deg) / 18.0, 0.0, 1.0);
    out.max_penetration_mm = std::min(t_mm * 0.34, p_raw * 0.24 * (1.0 - 0.55 * excess));
    out.gouge_length_mm = std::clamp(d_m * 1e3 * (2.8 + 3.2 * std::sin(th_rad)), 60.0, 460.0);
    out.rear_bulge_mm = std::max(0.0, (out.max_penetration_mm / t_mm) * 8.0);
    // Sliding energy loss ~22-45% during gouging & tip deflection
    const double keep_v = std::clamp(0.56 + 0.34 * excess, 0.52, 0.90);
    out.residual_speed_ms = v0 * keep_v;
    // Reflected glide exit angle slightly shallower than specular (plastic gouge lift)
    out.ricochet_exit_deg = std::clamp(90.0 - th_deg * 0.76, 8.0, 42.0);
  } else if (v0 >= out.v50_ballistic_limit_ms) {
    out.regime = ArmorImpactRegime::DirectPenetration;
    out.max_penetration_mm = p_raw;
    // Recht-Ipson (1963) residual velocity law: v_r = a * (v0^p - v50^p)^(1/p), p = 2.0
    const double a_ri = pp.long_rod ? 0.94 : 0.86;
    const double v_diff = std::max(0.0, v0 * v0 - out.v50_ballistic_limit_ms * out.v50_ballistic_limit_ms);
    out.residual_speed_ms = a_ri * std::sqrt(v_diff);
    out.rear_bulge_mm = std::clamp(t_mm * 0.42, 12.0, 72.0);  // Curled rear exit petalling height
    out.gouge_length_mm = d_m * 1e3 / std::max(0.25, std::cos(th_rad));
  } else if (v0 >= out.v_spall_threshold_ms) {
    out.regime = ArmorImpactRegime::BulgeWithSpall;
    out.max_penetration_mm = std::min(out.effective_los_mm * 0.93, p_raw);
    const double frac = std::clamp(out.depth_ratio, 0.55, 0.96);
    out.rear_bulge_mm = std::clamp(t_mm * (0.28 + 0.44 * frac), 14.0, 88.0);
    out.residual_speed_ms = 0.0;  // Core arrested inside plate; spall scabs eject from rear!
    out.gouge_length_mm = d_m * 1e3 * (1.2 + 0.8 * std::sin(th_rad));
  } else {
    out.regime = ArmorImpactRegime::BulgeDent;
    out.max_penetration_mm = std::min(out.effective_los_mm * 0.72, p_raw);
    const double frac = std::clamp(out.depth_ratio, 0.05, 0.78);
    out.rear_bulge_mm = std::clamp(t_mm * 0.48 * frac * frac, 1.5, 58.0);
    out.residual_speed_ms = 0.0;
    out.gouge_length_mm = d_m * 1e3 * (1.0 + 0.6 * std::sin(th_rad));
  }
  return out;
}

RegimeSweepResult ArmorRegimeTester3DSolver::computeRegimeSweep() const {
  RegimeSweepResult res{};
  res.cells.reserve(static_cast<std::size_t>(RegimeSweepResult::kNv * RegimeSweepResult::kNa));
  ArmorRegimeConfig probe = cfg_;
  for (int ia = 0; ia < RegimeSweepResult::kNa; ++ia) {
    const double ang = res.a_min_deg + (res.a_max_deg - res.a_min_deg) *
                                           (static_cast<double>(ia) / static_cast<double>(RegimeSweepResult::kNa - 1));
    probe.obliquity_deg = ang;
    for (int iv = 0; iv < RegimeSweepResult::kNv; ++iv) {
      const double spd = res.v_min_ms + (res.v_max_ms - res.v_min_ms) *
                                            (static_cast<double>(iv) / static_cast<double>(RegimeSweepResult::kNv - 1));
      probe.impact_speed_ms = spd;
      const auto ev = evaluatePoint(probe);
      res.cells.push_back(RegimeSweepCell{spd, ang, ev.regime});
      if (ev.regime == ArmorImpactRegime::Ricochet) ++res.count_ricochet;
      else if (ev.regime == ArmorImpactRegime::BulgeDent) ++res.count_bulge;
      else if (ev.regime == ArmorImpactRegime::BulgeWithSpall) ++res.count_spall;
      else ++res.count_penetration;
    }
  }
  return res;
}

ArmorRegimeTester3DSolver::ArmorRegimeTester3DSolver(const ArmorRegimeConfig& cfg) {
  configure(cfg);
}

void ArmorRegimeTester3DSolver::configure(const ArmorRegimeConfig& cfg) {
  cfg_ = cfg;
  cfg_.impact_speed_ms = std::clamp(cfg_.impact_speed_ms, 200.0, 2000.0);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 82.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 15.0, 220.0);
  cfg_.proj_diameter_mm = std::clamp(cfg_.proj_diameter_mm, 20.0, 125.0);
  reset();
}

double ArmorRegimeTester3DSolver::nextRand() noexcept {
  rng_ ^= rng_ << 13u;
  rng_ ^= rng_ >> 17u;
  rng_ ^= rng_ << 5u;
  return static_cast<double>(rng_ & 0x00FFFFFFu) / static_cast<double>(0x01000000u);
}

void ArmorRegimeTester3DSolver::reset() {
  time_s_ = 0.0;
  impact_time_s_ = -1.0;
  rng_ = 0xA8908E57u + static_cast<std::uint32_t>(cfg_.projectile) * 4099u +
         static_cast<std::uint32_t>(cfg_.armor) * 1301u;
  particles_.clear();
  particles_.reserve(640);

  eval_ = evaluatePoint(cfg_);
  const ProjProps pp = getProjProps(cfg_.projectile);
  const double d_m = cfg_.proj_diameter_mm * 1e-3;
  const double l_m = std::clamp(d_m * pp.ld_ratio, 0.20, 0.72);
  const double r_m = std::clamp(0.5 * d_m, 0.015, 0.068);

  summary_ = {};
  summary_.predicted_regime = eval_.regime;
  summary_.impact_speed_ms = cfg_.impact_speed_ms;
  summary_.current_speed_ms = cfg_.impact_speed_ms;
  summary_.obliquity_deg = cfg_.obliquity_deg;
  summary_.thickness_mm = cfg_.thickness_mm;
  summary_.effective_los_mm = eval_.effective_los_mm;
  summary_.v50_ms = eval_.v50_ballistic_limit_ms;
  summary_.ricochet_crit_deg = eval_.ricochet_crit_deg;
  summary_.v_spall_ms = eval_.v_spall_threshold_ms;
  summary_.max_penetration_mm = eval_.max_penetration_mm;
  summary_.rear_bulge_mm = eval_.rear_bulge_mm;
  summary_.residual_speed_ms = eval_.residual_speed_ms;
  summary_.kinetic_energy_mj = eval_.kinetic_energy_mj;
  summary_.regime_code = armorImpactRegimeCode(eval_.regime);

  summary_.proj_x = -3.4;
  summary_.proj_y = kPlateCenterY;
  summary_.proj_z = 0.0;
  summary_.proj_vx = cfg_.impact_speed_ms * vis_speed_scale_;
  summary_.proj_vy = 0.0;
  summary_.proj_vz = 0.0;
  summary_.proj_pitch_rad = 0.0;
  summary_.proj_yaw_rad = 0.0;
  summary_.proj_len_m = l_m;
  summary_.proj_rad_m = r_m;
  summary_.proj_visible = true;
  summary_.outcome = "ARMOR REGIME TESTER ARMED";
}

void ArmorRegimeTester3DSolver::fire() {
  if (time_s_ > 0.04 || summary_.impacted) reset();
  summary_.launched = true;
  summary_.outcome = "PROJECTILE IN FLIGHT TO SLOPED ARMOR";
}

void ArmorRegimeTester3DSolver::spawnImpactBurst(bool rear_side, int n_sparks, int n_chunks, int n_smoke) {
  auto allocSlot = [&]() -> BallisticDebris3D* {
    if (particles_.size() < 640u) {
      particles_.push_back(BallisticDebris3D{});
      return &particles_.back();
    }
    for (auto& p : particles_) {
      if (!p.active) return &p;
    }
    return nullptr;
  };
  const double th = cfg_.obliquity_deg * (kPiA / 180.0);
  const double t_m = cfg_.thickness_mm * 1e-3;
  // Front strike point sits near (0, kPlateCenterY, 0); rear exit sits behind sloped plate along +X!
  const double bx = rear_side ? (0.5 * t_m / std::max(0.25, std::cos(th)) + 0.08) : (-0.06);
  const double by = kPlateCenterY + (rear_side ? 0.0 : (0.04 * std::sin(th)));

  for (int i = 0; i < n_sparks; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    BallisticDebris3D p{};
    p.x = bx + (nextRand() - 0.5) * 0.12;
    p.y = by + (nextRand() - 0.5) * 0.12;
    p.z = (nextRand() - 0.5) * 0.12;
    if (rear_side) {
      const double spd = 5.5 + 10.5 * nextRand();
      const double ang = (nextRand() - 0.5) * 0.92;
      const double az = (nextRand() - 0.5) * 0.92;
      p.vx = spd * std::cos(ang) * std::cos(az);
      p.vy = spd * std::sin(ang);
      p.vz = spd * std::sin(az);
    } else if (eval_.regime == ArmorImpactRegime::Ricochet) {
      // Sparks spray steeply upward along the sloped armor face (+Y and +X)!
      const double spd = 5.0 + 11.0 * nextRand();
      const double slope_ang = 0.5 * kPiA - th;
      const double spread = (nextRand() - 0.5) * 0.55;
      p.vx = spd * std::cos(slope_ang + spread);
      p.vy = spd * std::sin(slope_ang + spread) + 1.5;
      p.vz = (nextRand() - 0.5) * 4.5;
    } else {
      // Back-splash conical front crater spark crown (-X + radial)!
      const double spd = 4.0 + 9.0 * nextRand();
      const double az = nextRand() * 2.0 * kPiA;
      p.vx = -spd * (0.45 + 0.55 * nextRand());
      p.vy = std::sin(az) * spd * 0.72 + 1.2;
      p.vz = std::cos(az) * spd * 0.72;
    }
    p.scale = 0.06 + 0.06 * nextRand();
    p.max_age_s = 0.65 + 0.55 * nextRand();
    p.kind = (i % 4 == 0) ? 3 : 0;
    p.color_hex = (i % 3 == 0) ? 0xfef9c3u : ((i % 2 == 0) ? 0xfb923cu : 0xef4444u);
    p.active = true;
    *slot = p;
  }

  for (int i = 0; i < n_chunks; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    BallisticDebris3D p{};
    p.x = bx + (nextRand() - 0.5) * 0.14;
    p.y = by + (nextRand() - 0.5) * 0.14;
    p.z = (nextRand() - 0.5) * 0.14;
    const double spd = rear_side ? (4.5 + 8.5 * nextRand()) : (2.5 + 5.5 * nextRand());
    p.vx = rear_side ? spd : (-spd * 0.65);
    p.vy = (nextRand() - 0.35) * spd * 0.65;
    p.vz = (nextRand() - 0.5) * spd * 0.65;
    p.rx = nextRand() * 6.28; p.ry = nextRand() * 6.28; p.rz = nextRand() * 6.28;
    p.scale = 0.032 + 0.042 * nextRand();
    p.max_age_s = 2.4;
    p.kind = 1;
    p.color_hex = (i % 2 == 0) ? 0x64748bu : 0xf97316u;
    p.active = true;
    *slot = p;
  }

  for (int i = 0; i < n_smoke; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    BallisticDebris3D p{};
    p.x = bx + (nextRand() - 0.5) * 0.25;
    p.y = by + (nextRand() - 0.5) * 0.25;
    p.z = (nextRand() - 0.5) * 0.25;
    p.vx = (rear_side ? +1.8 : -1.2) + (nextRand() - 0.5) * 1.8;
    p.vy = 0.8 + 1.8 * nextRand();
    p.vz = (nextRand() - 0.5) * 1.8;
    p.scale = 0.28 + 0.35 * nextRand();
    p.max_age_s = 2.6;
    p.kind = 2;
    p.color_hex = 0x6b7280u;
    p.active = true;
    *slot = p;
  }
}

ArmorRegimeSummary ArmorRegimeTester3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0, 0.030);
  if (!summary_.launched || dt <= 0.0) return summary_;

  time_s_ += dt;
  summary_.sim_time_s = time_s_;
  summary_.flash_intensity *= std::exp(-6.5 * dt);

  const double th = cfg_.obliquity_deg * (kPiA / 180.0);
  const double t_m = cfg_.thickness_mm * 1e-3;
  const double half_los_m = 0.5 * t_m / std::max(0.22, std::cos(th));

  // 1. Flight to Target Impact Plane
  if (!summary_.impacted) {
    summary_.proj_x += summary_.proj_vx * dt;
    if (summary_.proj_x + 0.5 * summary_.proj_len_m >= -half_los_m) {
      summary_.impacted = true;
      impact_time_s_ = time_s_;
      summary_.flash_intensity = 1.65;
      spawnImpactBurst(false, 90, 18, 16);

      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        // Deflect projectile steeply upward parallel to the sloped armor surface!
        const double v_exit_vis = std::max(2.6, eval_.residual_speed_ms * vis_speed_scale_);
        const double exit_rad = std::clamp(0.5 * kPiA - th * 0.84, 0.14, 1.05);
        summary_.proj_vx = v_exit_vis * std::cos(exit_rad);
        summary_.proj_vy = v_exit_vis * std::sin(exit_rad);
        summary_.proj_vz = 0.25;
        summary_.proj_pitch_rad = exit_rad;
        summary_.current_speed_ms = eval_.residual_speed_ms;
        summary_.outcome = "RICOCHET! OBLIQUE GOUGE SCAR & UPWARD DEFLECTION";
      } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
        // Punch through! Spawn glowing rear-exit spall cone & sheared armor plug!
        const double v_res_vis = std::max(2.2, eval_.residual_speed_ms * vis_speed_scale_);
        summary_.proj_vx = v_res_vis;
        summary_.proj_vy = -0.08 * v_res_vis * std::sin(th);
        summary_.proj_len_m *= 0.62;  // Hydrodynamic rod erosion during penetration!
        summary_.current_speed_ms = eval_.residual_speed_ms;

        summary_.plug_active = true;
        summary_.plug_x = half_los_m + 0.10;
        summary_.plug_y = kPlateCenterY;
        summary_.plug_z = 0.0;
        plug_vx_ = v_res_vis * 1.18 + 1.4;
        plug_vy_ = 0.45;
        plug_vz_ = 0.35;
        plug_wx_ = 8.0; plug_wy_ = -11.0; plug_wz_ = 6.5;
        spawnImpactBurst(true, 115, 36, 22);
        summary_.outcome = "DIRECT PENETRATION! THROUGH-BORE, REAR PETALS & PLUG";
      } else if (eval_.regime == ArmorImpactRegime::BulgeWithSpall) {
        // Projectile arrests inside armor; rear surface bulges heavily & launches Hopkinson spall scabs!
        summary_.proj_vx = 0.35;
        summary_.proj_vy = 0.0;
        summary_.proj_len_m *= 0.72;  // Mushroomed nose embedded in crater
        summary_.current_speed_ms = 0.0;
        summary_.plug_active = true;  // Rear spall scab detaches!
        summary_.plug_x = half_los_m + 0.12;
        summary_.plug_y = kPlateCenterY;
        summary_.plug_z = 0.0;
        plug_vx_ = 4.8;
        plug_vy_ = 0.35;
        plug_vz_ = -0.25;
        plug_wx_ = 12.0; plug_wy_ = 7.0; plug_wz_ = -9.0;
        spawnImpactBurst(true, 55, 28, 12);
        summary_.outcome = "BULGE + REAR SPALL! CORE ARRESTED, HOPKINSON SCABS EJECTED";
      } else {
        // Plastic Bulge / Dent without perforation or spall
        summary_.proj_vx = 0.20;
        summary_.proj_vy = 0.0;
        summary_.proj_len_m *= 0.78;
        summary_.current_speed_ms = 0.0;
        summary_.outcome = "BULGE / DENT ONLY! ARMOR DEFEATED PROJECTILE";
      }
    }
  } else {
    const double post_t = time_s_ - impact_time_s_;
    summary_.progress_01 = std::clamp(post_t / 0.22, 0.0, 1.0);

    if (eval_.regime == ArmorImpactRegime::Ricochet) {
      // Skid upward off the sloped front face under gentle gravity + tumbling pitch
      summary_.proj_vy -= kGravA * 0.18 * dt;
      summary_.proj_x += summary_.proj_vx * dt;
      summary_.proj_y += summary_.proj_vy * dt;
      summary_.proj_z += summary_.proj_vz * dt;
      summary_.proj_pitch_rad += 3.2 * dt;
      if (post_t < 0.18) spawnImpactBurst(false, 8, 1, 1);
    } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
      // Residual core & plug race across witness aluminum plates at x = +1.4, +2.0, +2.6 m!
      summary_.proj_x += summary_.proj_vx * dt;
      summary_.proj_y += summary_.proj_vy * dt;
      summary_.proj_z += summary_.proj_vz * dt;
      summary_.proj_vx *= std::exp(-0.45 * dt);
      summary_.current_speed_ms = std::max(0.0, eval_.residual_speed_ms * std::exp(-0.45 * post_t));

      const double wx[3] = {1.4, 2.0, 2.6};
      int pierced = 0;
      const double lead_x = std::max(summary_.proj_x, summary_.plug_x);
      for (int wi = 0; wi < 3; ++wi) {
        if (lead_x >= wx[wi] && (eval_.residual_speed_ms > 140.0 * (wi + 1))) {
          pierced = wi + 1;
        }
      }
      if (pierced > summary_.witness_plates_pierced) {
        summary_.witness_plates_pierced = pierced;
        spawnImpactBurst(true, 18, 6, 4);
      }
    } else {
      // BulgeDent / BulgeWithSpall: projectile decelerates cleanly to dead-stop embedded in front crater!
      summary_.proj_vx *= std::exp(-12.0 * dt);
      summary_.proj_x = std::min(summary_.proj_x + summary_.proj_vx * dt,
                                 -half_los_m + (eval_.max_penetration_mm * 1e-3) * 0.45);
      if (eval_.regime == ArmorImpactRegime::BulgeWithSpall && summary_.plug_x >= 1.4 &&
          summary_.witness_plates_pierced < 1) {
        summary_.witness_plates_pierced = 1;  // Rear Hopkinson spall dents/perforates 1st witness screen!
      }
    }

    // Integrate detached sheared armor plug / rear spall scab
    if (summary_.plug_active) {
      plug_vy_ -= kGravA * 0.25 * dt;
      summary_.plug_x += plug_vx_ * dt;
      summary_.plug_y += plug_vy_ * dt;
      summary_.plug_z += plug_vz_ * dt;
      summary_.plug_rx += plug_wx_ * dt;
      summary_.plug_ry += plug_wy_ * dt;
      summary_.plug_rz += plug_wz_ * dt;
      if (summary_.plug_y < 0.08) {
        summary_.plug_y = 0.08;
        plug_vy_ = -plug_vy_ * 0.25;
        plug_vx_ *= 0.6;
      }
    }
  }

  // 2. Integrate Sparks, Armor Spall Chunks & Smoke Plume
  int n_act = 0;
  for (auto& p : particles_) {
    if (!p.active) continue;
    p.age_s += dt;
    if (p.age_s >= p.max_age_s) { p.active = false; continue; }
    if (p.kind == 2) {
      const double damp = std::exp(-1.8 * dt);
      p.vx *= damp; p.vz *= damp;
      p.vy = p.vy * damp + 0.85 * dt;
      p.scale = std::min(1.6, p.scale + 0.45 * dt);
    } else {
      const double damp = (p.kind == 0 || p.kind == 3) ? std::exp(-1.5 * dt) : std::exp(-0.35 * dt);
      p.vx *= damp;
      p.vy = p.vy * damp - kGravA * 0.48 * dt;
      p.vz *= damp;
      p.rx += 7.0 * dt; p.ry += 5.5 * dt; p.rz += 6.5 * dt;
    }
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
    if (p.y < 0.04) {
      p.y = 0.04;
      p.vy = std::abs(p.vy) * 0.35;
      p.vx *= 0.65; p.vz *= 0.65;
    }
    ++n_act;
  }
  summary_.active_particles = n_act;
  return summary_;
}

ArmorPlateMeshData ArmorRegimeTester3DSolver::buildDeformedArmorPlateMesh() const {
  // Dual-face solid 3D sloped armor plate mesh in PLATE-LOCAL coordinates:
  // Local X = through-thickness normal (-T/2 = front face, +T/2 = rear face)
  // Local Y = vertical along plate slope [-H/2 .. +H/2]
  // Local Z = lateral width [-W/2 .. +W/2]
  ArmorPlateMeshData out{};
  const double half_w = 0.5 * kPlateWidthM;
  const double half_h = 0.5 * kPlateHeightM;
  // Exaggerate visual thickness slightly only for very thin 15 mm plates so rear bulge stays crystal clear
  const double t_vis = std::clamp(cfg_.thickness_mm * 1e-3, 0.045, 0.24);
  const double half_t = 0.5 * t_vis;
  const double prog = summary_.impacted ? summary_.progress_01 : 0.0;
  const double d_hole = std::clamp(cfg_.proj_diameter_mm * 1e-3 * 1.18, 0.055, 0.16);
  const double r_hole = 0.5 * d_hole;
  const bool perforated = (eval_.regime == ArmorImpactRegime::DirectPenetration) && (prog > 0.35);

  // Base armor alloy RGB color
  float base_r = 0.34f, base_g = 0.39f, base_b = 0.35f;  // Classic olive-steel RHA 300 HB
  if (cfg_.armor == ArmorAlloyKind::Ar500HighHard) {
    base_r = 0.28f; base_g = 0.31f; base_b = 0.36f;      // Dark blue-grey quenched AR500
  } else if (cfg_.armor == ArmorAlloyKind::Ti6Al4V) {
    base_r = 0.54f; base_g = 0.55f; base_b = 0.59f;      // Satin aerospace titanium
  } else if (cfg_.armor == ArmorAlloyKind::Al7075T6) {
    base_r = 0.72f; base_g = 0.76f; base_b = 0.80f;      // Bright brushed Al 7075-T6
  }

  auto evalFace = [&](bool is_rear, double ly, double lz, double& out_x, float& heat) {
    const double r = std::hypot(ly, lz);
    double dx = 0.0;
    heat = 0.0f;

    if (prog > 1e-3) {
      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        // Elongated upward-sliding gouge trench along +Y on FRONT face; REAR face stays smooth!
        const double gouge_l = std::clamp(eval_.gouge_length_mm * 1e-3 * 1.35, 0.18, 0.56);
        if (!is_rear) {
          const double along = std::clamp((ly + 0.06) / gouge_l, 0.0, 1.0);
          const double in_len = (ly >= -0.08 && ly <= gouge_l) ? std::sin(kPiA * along) : 0.0;
          const double w_g = r_hole * 1.25;
          const double trench = in_len * std::exp(-(lz * lz) / (w_g * w_g));
          const double ridge = in_len * std::exp(-std::pow((std::abs(lz) - w_g * 1.45) / (w_g * 0.6), 2.0));
          // Trench indents inward (+X) into front face; displaced lip ridges push outward (-X)!
          dx = prog * (0.048 * trench - 0.022 * ridge);
          heat = static_cast<float>(std::clamp(prog * (1.15 * trench + 0.55 * ridge), 0.0, 1.0));
        } else {
          // Subtle minor elastic/plastic bump on rear face
          dx = prog * 0.008 * std::exp(-(r * r) / (r_hole * r_hole * 3.0));
        }
      } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
        // Forged entry coronet lip on front face + dramatic curled rear-face exit petals around punched bore!
        const double r_norm = r / std::max(0.03, r_hole);
        if (!is_rear) {
          const double lip = std::exp(-std::pow((r_norm - 1.32) / 0.52, 2.0));
          const double bore_dip = std::exp(-(r_norm * r_norm) / 0.72);
          dx = prog * (-0.068 * lip + 0.09 * bore_dip);
          heat = static_cast<float>(std::clamp(prog * (1.25 * lip + bore_dip), 0.0, 1.0));
        } else {
          const double az = std::atan2(lz, ly);
          const double petal_mod = 0.78 + 0.36 * std::cos(5.0 * az + 0.4);
          const double petal = petal_mod * std::exp(-std::pow((r_norm - 1.38) / 0.62, 2.0));
          dx = prog * (+0.135 * petal);  // Rear exit petals burst outward (+X)!
          heat = static_cast<float>(std::clamp(prog * (1.20 * petal), 0.0, 1.0));
        }
      } else {
        // BULGE / DENT or BULGE + REAR SPALL: deep conical front crater + prominent rear plastic bulge dome!
        const double r_norm = r / std::max(0.03, r_hole);
        const double bulge_m = std::clamp(eval_.rear_bulge_mm * 1e-3 * 1.95, 0.035, 0.19);
        if (!is_rear) {
          const double depth_m = std::clamp(eval_.max_penetration_mm * 1e-3 * 0.75, 0.04, t_vis * 0.82);
          const double crater = std::exp(-(r_norm * r_norm) / 1.15);
          const double lip = std::exp(-std::pow((r_norm - 1.55) / 0.55, 2.0));
          dx = prog * (+depth_m * crater - 0.055 * lip);
          heat = static_cast<float>(std::clamp(prog * (1.15 * crater + 0.75 * lip), 0.0, 1.0));
        } else {
          // Smooth pronounced plastic hemispherical bulge pushed out of the rear armor face (+X)!
          const double dome = std::exp(-(r_norm * r_norm) / 4.2);
          const double spall_crater = (eval_.regime == ArmorImpactRegime::BulgeWithSpall)
                                          ? (-0.032 * std::exp(-(r_norm * r_norm) / 1.1))
                                          : 0.0;
          dx = prog * (bulge_m * dome + spall_crater);
          heat = static_cast<float>(std::clamp(prog * (0.95 * dome), 0.0, 1.0));
        }
      }
    }
    out_x = (is_rear ? +half_t : -half_t) + dx;
  };

  auto addSurface = [&](bool is_rear) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int iy = 0; iy <= kGridN; ++iy) {
      const double ly = -half_h + kPlateHeightM * (static_cast<double>(iy) / static_cast<double>(kGridN));
      for (int iz = 0; iz <= kGridN; ++iz) {
        const double lz = -half_w + kPlateWidthM * (static_cast<double>(iz) / static_cast<double>(kGridN));
        double lx = 0.0;
        float heat = 0.0f;
        evalFace(is_rear, ly, lz, lx, heat);
        out.positions.push_back(static_cast<float>(lx));
        out.positions.push_back(static_cast<float>(ly));
        out.positions.push_back(static_cast<float>(lz));
        out.normals.push_back(is_rear ? +1.0f : -1.0f);
        out.normals.push_back(0.0f);
        out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(iz) / static_cast<float>(kGridN));
        out.uvs.push_back(static_cast<float>(iy) / static_cast<float>(kGridN));
        // Incandescent forged plastic-work orange-yellow glow on hot crater / gouge / bulge peak!
        const float cr = base_r * (1.0f - heat) + 1.00f * heat;
        const float cg = base_g * (1.0f - heat) + (0.42f + 0.30f * heat) * heat;
        const float cb = base_b * (1.0f - heat) + 0.08f * heat;
        out.colors.push_back(cr);
        out.colors.push_back(cg);
        out.colors.push_back(cb);
      }
    }
    for (int iy = 0; iy < kGridN; ++iy) {
      for (int iz = 0; iz < kGridN; ++iz) {
        if (perforated) {
          const double cy = -half_h + kPlateHeightM * ((static_cast<double>(iy) + 0.5) / static_cast<double>(kGridN));
          const double cz = -half_w + kPlateWidthM * ((static_cast<double>(iz) + 0.5) / static_cast<double>(kGridN));
          if (std::hypot(cy, cz) < r_hole * 1.05) continue;  // Clean physical daylight through-bore hole!
        }
        const std::uint32_t a = base + static_cast<std::uint32_t>(iy * (kGridN + 1) + iz);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + static_cast<std::uint32_t>(kGridN + 1);
        const std::uint32_t d = c + 1u;
        if (is_rear) {
          out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
        } else {
          out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
          out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
        }
      }
    }
  };

  addSurface(false);  // Front impact face
  addSurface(true);   // Rear bulge / exit face

  // Stitch the 4 machined steel perimeter edge walls so the plate is a true solid slab of thickness T!
  auto addEdgeQuad = [&](double y0, double z0, double y1, double z1, float ny, float nz) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double pts[4][3] = {
        {-half_t, y0, z0}, {+half_t, y0, z0},
        {+half_t, y1, z1}, {-half_t, y1, z1},
    };
    for (int k = 0; k < 4; ++k) {
      out.positions.push_back(static_cast<float>(pts[k][0]));
      out.positions.push_back(static_cast<float>(pts[k][1]));
      out.positions.push_back(static_cast<float>(pts[k][2]));
      out.normals.push_back(0.0f); out.normals.push_back(ny); out.normals.push_back(nz);
      out.uvs.push_back((k == 1 || k == 2) ? 0.15f : 0.0f);
      out.uvs.push_back((k >= 2) ? 1.0f : 0.0f);
      out.colors.push_back(base_r * 1.12f);
      out.colors.push_back(base_g * 1.12f);
      out.colors.push_back(base_b * 1.12f);
    }
    out.indices.push_back(base); out.indices.push_back(base + 1u); out.indices.push_back(base + 2u);
    out.indices.push_back(base); out.indices.push_back(base + 2u); out.indices.push_back(base + 3u);
  };
  addEdgeQuad(+half_h, -half_w, +half_h, +half_w, +1.0f, 0.0f);
  addEdgeQuad(-half_h, +half_w, -half_h, -half_w, -1.0f, 0.0f);
  addEdgeQuad(-half_h, +half_w, +half_h, +half_w, 0.0f, +1.0f);
  addEdgeQuad(+half_h, -half_w, -half_h, -half_w, 0.0f, -1.0f);

  return out;
}

std::string ArmorRegimeTester3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2)
     << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"regime_code\":\"" << summary_.regime_code << "\","
     << "\"impact_speed_ms\":" << summary_.impact_speed_ms << ","
     << "\"current_speed_ms\":" << summary_.current_speed_ms << ","
     << "\"obliquity_deg\":" << summary_.obliquity_deg << ","
     << "\"thickness_mm\":" << summary_.thickness_mm << ","
     << "\"effective_los_mm\":" << summary_.effective_los_mm << ","
     << "\"v50_ms\":" << summary_.v50_ms << ","
     << "\"ricochet_crit_deg\":" << summary_.ricochet_crit_deg << ","
     << "\"v_spall_ms\":" << summary_.v_spall_ms << ","
     << "\"max_penetration_mm\":" << summary_.max_penetration_mm << ","
     << "\"rear_bulge_mm\":" << summary_.rear_bulge_mm << ","
     << "\"residual_speed_ms\":" << summary_.residual_speed_ms << ","
     << "\"kinetic_energy_mj\":" << summary_.kinetic_energy_mj << ","
     << "\"witness_plates_pierced\":" << summary_.witness_plates_pierced << ","
     << "\"active_particles\":" << summary_.active_particles << ","
     << "\"impacted\":" << (summary_.impacted ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

std::string ArmorRegimeTester3DSolver::sweepJson() const {
  const auto sw = computeRegimeSweep();
  std::ostringstream os;
  os << "{\"nv\":" << RegimeSweepResult::kNv
     << ",\"na\":" << RegimeSweepResult::kNa
     << ",\"v_min\":" << sw.v_min_ms
     << ",\"v_max\":" << sw.v_max_ms
     << ",\"a_min\":" << sw.a_min_deg
     << ",\"a_max\":" << sw.a_max_deg
     << ",\"cur_v\":" << cfg_.impact_speed_ms
     << ",\"cur_a\":" << cfg_.obliquity_deg
     << ",\"ric_deg\":" << eval_.ricochet_crit_deg
     << ",\"v50\":" << eval_.v50_ballistic_limit_ms
     << ",\"c_ric\":" << sw.count_ricochet
     << ",\"c_bul\":" << sw.count_bulge
     << ",\"c_spl\":" << sw.count_spall
     << ",\"c_pen\":" << sw.count_penetration
     << ",\"grid\":\"";
  // Compact 432-char string: 'R'=Ricochet, 'B'=BulgeDent, 'S'=BulgeWithSpall, 'P'=DirectPenetration
  for (const auto& cell : sw.cells) {
    os << (cell.regime == ArmorImpactRegime::Ricochet          ? 'R'
         : cell.regime == ArmorImpactRegime::BulgeDent         ? 'B'
         : cell.regime == ArmorImpactRegime::BulgeWithSpall    ? 'S'
                                                               : 'P');
  }
  os << "\"}";
  return os.str();
}

}  // namespace ms
