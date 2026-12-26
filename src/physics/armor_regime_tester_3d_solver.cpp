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
  double nose_bite_bonus_deg;
  double yield_mpa;
  double shatter_proneness;  // > 1.0 for brittle tungsten-carbide APCR / high-carbon uncapped shells
  bool long_rod;
};

struct AlloyProps {
  double rho_kg_m3;
  double yield_mpa;
  double bhn;
  double spall_brittleness;
};

ProjProps getProjProps(BallisticProjectileKind k) noexcept {
  switch (k) {
    case BallisticProjectileKind::ApfsdsTungsten:
      return {17600.0, 18.0, 8.5, 1350.0, 0.25, true};
    case BallisticProjectileKind::ApcrSubcaliber:
      return {14800.0, 5.2, 1.5, 1650.0, 1.55, false};  // High-hardness WC core -> classic Shatter Gap on AR500!
    case BallisticProjectileKind::AutoCannon30mm:
      return {16800.0, 8.5, 5.0, 1280.0, 0.45, true};
    case BallisticProjectileKind::Heavy152mmAphe:
      return {7850.0, 3.2, 5.5, 1080.0, 0.72, false};   // 43 kg heavy large-caliber shell -> massive D/T overmatch!
    case BallisticProjectileKind::ApcbcSteel:
    default:
      return {7850.0, 3.6, 3.5, 1180.0, 0.92, false};
  }
}

AlloyProps getAlloyProps(ArmorAlloyKind k) noexcept {
  switch (k) {
    case ArmorAlloyKind::Ar500HighHard:
      return {7850.0, 1420.0, 500.0, 1.42};
    case ArmorAlloyKind::Ti6Al4V:
      return {4430.0, 1020.0, 330.0, 0.92};
    case ArmorAlloyKind::Al7075T6:
      return {2810.0, 505.0, 150.0, 0.78};
    case ArmorAlloyKind::Rha300Hb:
    default:
      return {7850.0, 950.0, 300.0, 1.00};
  }
}

/// Core semi-empirical penetration depth P_0 [mm] along line-of-sight with Thin-Plate Overmatch Membrane Tearing!
double computeRawPenetrationMm(const ArmorRegimeConfig& cfg, double v_ms, double theta_rad) noexcept {
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);
  const double d_mm = std::clamp(cfg.proj_diameter_mm, 18.0, 160.0);
  const double t_mm = std::clamp(cfg.thickness_mm, 4.0, 240.0);
  const double l_mm = d_mm * pp.ld_ratio;
  const double cos_th = std::max(0.07, std::cos(theta_rad));
  const double dt_ratio = d_mm / t_mm;

  // Thin-plate overmatch boost: when D/T >= 3, plate bending stiffness (propto T^3) collapses and the heavy shell
  // tears/punches an adiabatic plug much more easily than semi-infinite cavity expansion predicts!
  const double overmatch_eff = (dt_ratio > 2.2) ? (1.0 + 0.16 * std::log(dt_ratio / 2.2)) : 1.0;

  if (pp.long_rod) {
    const double rho_ratio = std::sqrt(pp.rho_kg_m3 / ap.rho_kg_m3);
    const double v_km_s = std::max(0.05, v_ms * 1e-3);
    const double rt_gpa = (2.25 * ap.yield_mpa * 1e-3) * std::pow(ap.bhn / 300.0, 0.14);
    const double a_coef = 0.96 * (1.0 + 0.08 * std::log(std::max(2.0, pp.ld_ratio / 6.0)));
    const double dyn_p_gpa = 0.5 * (pp.rho_kg_m3 * 1e-3) * v_km_s * v_km_s;
    const double exp_term = std::exp(-std::min(18.0, 1.65 * rt_gpa / std::max(0.02, dyn_p_gpa)));
    return std::max(0.0, l_mm * a_coef * rho_ratio * std::pow(cos_th, 0.22) * exp_term * overmatch_eff);
  } else {
    const double rho_f = std::pow(pp.rho_kg_m3 / ap.rho_kg_m3, 0.48);
    const double sig_f = std::pow(950.0 / std::max(200.0, ap.yield_mpa), 0.52);
    const double v_ref = 780.0;
    const double ld_f = std::pow(pp.ld_ratio / 3.6, 0.55);
    // At high D/T overmatch, heavy shell normalizes the thin plate instead of riding along the steep slope!
    const double cos_exp = (dt_ratio > 3.5) ? 0.12 : 0.32;
    return std::max(0.0, 1.68 * d_mm * ld_f * rho_f * sig_f *
                             std::pow(std::max(0.0, v_ms) / v_ref, 1.42) *
                             std::pow(cos_th, cos_exp) * overmatch_eff);
  }
}

/// Rosenberg-Dekel / Tate-Alekseevskii + True 3-Caliber / 10-Caliber Overmatch Critical Ricochet Angle [deg]!
double computeCriticalRicochetDeg(const ArmorRegimeConfig& cfg, double v_ms) noexcept {
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);
  const double d_mm = std::clamp(cfg.proj_diameter_mm, 18.0, 160.0);
  const double t_mm = std::clamp(cfg.thickness_mm, 4.0, 240.0);
  const double dt_ratio = d_mm / t_mm;  // D / T (> 3 = classic 3-caliber overmatch!)

  // True physical overmatch law:
  //   - T/D >= 1 (D/T <= 1): thick plate supports full oblique deflection.
  //   - D/T = 3..20 (giant shell vs thin sheet): thin plate bends out of the way (stiffness ~ T^3),
  //     suppressing ricochet all the way up to 81-85.5 deg!
  double overmatch_bonus = 0.0;
  if (dt_ratio > 1.2) {
    overmatch_bonus = std::min(23.5, 9.2 * std::log(dt_ratio / 1.2));
  } else {
    overmatch_bonus = -2.2 * std::min(1.6, (1.0 / std::max(0.2, dt_ratio)) - 1.0);
  }

  const double dyn_gpa = 0.5 * (pp.rho_kg_m3 * 1e-3) * (v_ms * 1e-3) * (v_ms * 1e-3);
  const double rt_gpa = std::max(0.5, 2.2 * ap.yield_mpa * 1e-3);
  const double bite_ratio = dyn_gpa / rt_gpa;
  const double vel_term = 16.5 * std::tanh(0.45 * std::log(std::max(0.12, bite_ratio * 2.2)));
  const double hard_pen = (ap.bhn - 300.0) * 0.018;
  const double crit = 59.0 + pp.nose_bite_bonus_deg + vel_term + overmatch_bonus - hard_pen;
  return std::clamp(crit, 44.0, 85.5);
}

/// Checks the classic High-Hardness Armor "Shatter Gap" window (e.g., brittle WC APCR / high-speed APCBC vs AR500 500 HB)!
bool isInsideShatterGap(const ArmorRegimeConfig& cfg, double v_ms, double th_deg, double v50_ms) noexcept {
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);
  if (ap.bhn < 430.0 || pp.shatter_proneness < 0.85) return false;
  const double dt_ratio = cfg.proj_diameter_mm / std::max(4.0, cfg.thickness_mm);
  // Shatter gap requires substantial plate resistance (not paper-thin D/T > 3.5!) and oblique shock loading
  if (dt_ratio > 3.2 || th_deg < 12.0) return false;
  // Shock-induced core fracture opens above v_shat_lo (~960-1080 m/s for APCR on 500 HB)
  // and closes above v_shat_hi (~1420-1520 m/s when hydrodynamic momentum overpowers fragmentation!)
  const double v_shat_lo = std::max(v50_ms * 1.15, 1460.0 / pp.shatter_proneness - th_deg * 1.8);
  const double v_shat_hi = std::max(v_shat_lo + 260.0, 1460.0 + (ap.bhn - 450.0) * 1.1);
  return (v_ms >= v_shat_lo && v_ms <= v_shat_hi);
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
  if (name == "heavy_152mm_aphe" || name == "152mm" || name == "heavy") {
    return BallisticProjectileKind::Heavy152mmAphe;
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
    case ArmorImpactRegime::ShatterGap:        return "SHATTER_GAP";
    case ArmorImpactRegime::OvermatchTear:     return "OVERMATCH_TEAR";
    case ArmorImpactRegime::DirectPenetration: return "DIRECT_PENETRATION";
  }
  return "BULGE_DENT";
}

RegimePointEval ArmorRegimeTester3DSolver::evaluatePoint(const ArmorRegimeConfig& cfg) noexcept {
  RegimePointEval out{};
  const ProjProps pp = getProjProps(cfg.projectile);
  const AlloyProps ap = getAlloyProps(cfg.armor);

  const double v0 = std::clamp(cfg.impact_speed_ms, 150.0, 2200.0);
  const double th_deg = std::clamp(cfg.obliquity_deg, 0.0, 86.0);
  const double th_rad = th_deg * (kPiA / 180.0);
  const double t_mm = std::clamp(cfg.thickness_mm, 4.0, 240.0);
  const double d_mm = std::clamp(cfg.proj_diameter_mm, 18.0, 160.0);
  const double d_m = d_mm * 1e-3;
  const double l_m = d_m * pp.ld_ratio;
  const double mass_kg = pp.rho_kg_m3 * (0.25 * kPiA * d_m * d_m * l_m) * (pp.long_rod ? 0.92 : 0.74);

  out.overmatch_dt_ratio = d_mm / t_mm;
  out.kinetic_energy_mj = 0.5 * mass_kg * v0 * v0 * 1e-6;

  // Under severe caliber overmatch (D/T >= 3), thin plate bends/normalizes toward projectile axis,
  // reducing effective geometric LOS path compared to a rigid semi-infinite sloped block!
  const double rigid_los = t_mm / std::max(0.07, std::cos(th_rad));
  const double norm_relax = (out.overmatch_dt_ratio > 2.5)
                                ? (1.0 / (1.0 + 0.24 * std::log(out.overmatch_dt_ratio / 2.5) * std::sin(th_rad)))
                                : 1.0;
  out.effective_los_mm = rigid_los * norm_relax;
  out.ricochet_crit_deg = computeCriticalRicochetDeg(cfg, v0);

  // Solve ballistic limit v50 via 22-step bisection where P_los(v50, theta) == effective_los_mm!
  double lo = 60.0, hi = 3600.0;
  for (int it = 0; it < 22; ++it) {
    const double mid = 0.5 * (lo + hi);
    if (computeRawPenetrationMm(cfg, mid, th_rad) >= out.effective_los_mm) {
      hi = mid;
    } else {
      lo = mid;
    }
  }
  out.v50_ballistic_limit_ms = 0.5 * (lo + hi);

  const double spall_frac = std::clamp(0.78 / std::sqrt(ap.spall_brittleness), 0.58, 0.86);
  out.v_spall_threshold_ms = out.v50_ballistic_limit_ms * spall_frac;
  out.v_bulge_threshold_ms = out.v50_ballistic_limit_ms * 0.26;

  const double p_raw = computeRawPenetrationMm(cfg, v0, th_rad);
  out.depth_ratio = p_raw / std::max(1.0, out.effective_los_mm);

  // Global thin-plate membrane bending deflection ("dishing"): scales sharply with impulse & inverse plate stiffness!
  const double thin_flex = std::clamp(out.overmatch_dt_ratio / 2.4, 0.0, 6.0);
  const double impulse_fac = std::clamp(std::sqrt(out.kinetic_energy_mj) * 18.0, 2.0, 55.0);
  out.global_dish_mm = std::clamp(thin_flex * impulse_fac * (0.45 + 0.55 * std::cos(th_rad)), 0.0, 145.0);

  // Classify exact physical impact regime across ALL 6 regimes!
  if (th_deg >= out.ricochet_crit_deg) {
    out.regime = ArmorImpactRegime::Ricochet;
    const double excess = std::clamp((th_deg - out.ricochet_crit_deg) / 14.0, 0.0, 1.0);
    out.max_penetration_mm = std::min(t_mm * 0.42, p_raw * 0.24 * (1.0 - 0.55 * excess));
    out.gouge_length_mm = std::clamp(d_mm * (2.6 + 3.0 * std::sin(th_rad)), 60.0, 580.0);
    out.rear_bulge_mm = std::max(0.0, (out.max_penetration_mm / t_mm) * 9.0 + out.global_dish_mm * 0.35);
    const double keep_v = std::clamp(0.56 + 0.34 * excess, 0.52, 0.90);
    out.residual_speed_ms = v0 * keep_v;
    out.ricochet_exit_deg = std::clamp(90.0 - th_deg * 0.78, 6.0, 42.0);
  } else if (v0 >= out.v50_ballistic_limit_ms && isInsideShatterGap(cfg, v0, th_deg, out.v50_ballistic_limit_ms)) {
    // Classic High-Hardness Armor SHATTER GAP: brittle projectile shatters on front face, failing to penetrate!
    out.regime = ArmorImpactRegime::ShatterGap;
    out.proj_shattered = true;
    out.max_penetration_mm = std::min(out.effective_los_mm * 0.58, t_mm * 0.65);
    out.rear_bulge_mm = std::clamp(t_mm * 0.34 + out.global_dish_mm * 0.3, 8.0, 52.0);
    out.residual_speed_ms = 0.0;
    out.gouge_length_mm = d_mm * 1.65;
  } else if (v0 >= out.v50_ballistic_limit_ms && out.overmatch_dt_ratio >= 3.0 && th_deg >= 54.0) {
    // Extreme Caliber Overmatch ("Can-Opener" Thin-Sheet Slot Rip at steep angles where thick armor would ricochet!)
    out.regime = ArmorImpactRegime::OvermatchTear;
    out.max_penetration_mm = p_raw;
    const double v_diff = std::max(0.0, v0 * v0 - out.v50_ballistic_limit_ms * out.v50_ballistic_limit_ms);
    out.residual_speed_ms = 0.88 * std::sqrt(v_diff);
    out.rear_bulge_mm = std::clamp(t_mm * 1.4 + out.global_dish_mm * 0.75, 22.0, 125.0);
    out.gouge_length_mm = std::clamp(d_mm * (1.8 + 2.4 * std::sin(th_rad)), 140.0, 620.0);
    out.ricochet_exit_deg = std::clamp((th_deg - 48.0) * 0.42, 4.0, 22.0);  // Slight upward deflection while ripping through!
  } else if (v0 >= out.v50_ballistic_limit_ms) {
    out.regime = ArmorImpactRegime::DirectPenetration;
    out.max_penetration_mm = p_raw;
    const double a_ri = pp.long_rod ? 0.94 : 0.86;
    const double v_diff = std::max(0.0, v0 * v0 - out.v50_ballistic_limit_ms * out.v50_ballistic_limit_ms);
    out.residual_speed_ms = a_ri * std::sqrt(v_diff);
    out.rear_bulge_mm = std::clamp(t_mm * 0.45 + out.global_dish_mm * 0.5, 12.0, 92.0);
    out.gouge_length_mm = d_mm / std::max(0.25, std::cos(th_rad));
  } else if (v0 >= out.v_spall_threshold_ms) {
    out.regime = ArmorImpactRegime::BulgeWithSpall;
    out.max_penetration_mm = std::min(out.effective_los_mm * 0.93, p_raw);
    const double frac = std::clamp(out.depth_ratio, 0.55, 0.96);
    out.rear_bulge_mm = std::clamp(t_mm * (0.28 + 0.44 * frac) + out.global_dish_mm * 0.55, 14.0, 115.0);
    out.residual_speed_ms = 0.0;
    out.gouge_length_mm = d_mm * (1.2 + 0.8 * std::sin(th_rad));
  } else {
    out.regime = ArmorImpactRegime::BulgeDent;
    out.max_penetration_mm = std::min(out.effective_los_mm * 0.72, p_raw);
    const double frac = std::clamp(out.depth_ratio, 0.05, 0.78);
    out.rear_bulge_mm = std::clamp(t_mm * 0.48 * frac * frac + out.global_dish_mm * 0.50, 2.0, 95.0);
    out.residual_speed_ms = 0.0;
    out.gouge_length_mm = d_mm * (1.0 + 0.6 * std::sin(th_rad));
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
      else if (ev.regime == ArmorImpactRegime::ShatterGap) ++res.count_shatter;
      else if (ev.regime == ArmorImpactRegime::OvermatchTear) ++res.count_overmatch;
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
  cfg_.impact_speed_ms = std::clamp(cfg_.impact_speed_ms, 180.0, 2000.0);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 86.0);
  cfg_.thickness_mm = std::clamp(cfg_.thickness_mm, 4.0, 220.0);
  cfg_.proj_diameter_mm = std::clamp(cfg_.proj_diameter_mm, 20.0, 155.0);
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
  const double l_m = std::clamp(d_m * pp.ld_ratio, 0.22, 0.78);
  const double r_m = std::clamp(0.5 * d_m, 0.014, 0.085);

  summary_ = {};
  summary_.predicted_regime = eval_.regime;
  summary_.impact_speed_ms = cfg_.impact_speed_ms;
  summary_.current_speed_ms = cfg_.impact_speed_ms;
  summary_.obliquity_deg = cfg_.obliquity_deg;
  summary_.thickness_mm = cfg_.thickness_mm;
  summary_.proj_diameter_mm = cfg_.proj_diameter_mm;
  summary_.overmatch_dt_ratio = eval_.overmatch_dt_ratio;
  summary_.effective_los_mm = eval_.effective_los_mm;
  summary_.v50_ms = eval_.v50_ballistic_limit_ms;
  summary_.ricochet_crit_deg = eval_.ricochet_crit_deg;
  summary_.v_spall_ms = eval_.v_spall_threshold_ms;
  summary_.max_penetration_mm = eval_.max_penetration_mm;
  summary_.rear_bulge_mm = eval_.rear_bulge_mm;
  summary_.global_dish_mm = eval_.global_dish_mm;
  summary_.residual_speed_ms = eval_.residual_speed_ms;
  summary_.kinetic_energy_mj = eval_.kinetic_energy_mj;
  summary_.regime_code = armorImpactRegimeCode(eval_.regime);

  summary_.proj_x = -3.4;
  summary_.proj_y = kPlateCenterY;
  summary_.proj_z = 0.0;
  // Clamp minimum visual flight speed so even slow 240 m/s 152mm shells reach the target within ~1.0 s!
  summary_.proj_vx = std::max(3.4, cfg_.impact_speed_ms * vis_speed_scale_);
  summary_.proj_vy = 0.0;
  summary_.proj_vz = 0.0;
  summary_.proj_pitch_rad = 0.0;
  summary_.proj_yaw_rad = 0.0;
  summary_.proj_len_m = l_m;
  summary_.proj_rad_m = r_m;
  summary_.proj_visible = true;
  summary_.proj_shattered = false;
  summary_.outcome = "ARMOR REGIME TESTER ARMED";
}

void ArmorRegimeTester3DSolver::fire() {
  if (time_s_ > 0.04 || summary_.impacted) reset();
  summary_.launched = true;
  summary_.outcome = "PROJECTILE IN FLIGHT TO SLOPED ARMOR";
}

ArmorBallisticGeometry ArmorRegimeTester3DSolver::ballisticGeometry() const noexcept {
  ArmorBallisticGeometry g{};
  const double th = cfg_.obliquity_deg * (kPiA / 180.0);
  const double ct = std::cos(th);
  const double st = std::sin(th);
  g.t_vis = std::clamp(cfg_.thickness_mm * 1e-3, 0.014, 0.24);
  g.half_t = 0.5 * g.t_vis;

  // Plate rotates by -th around Z: world_x = lx*cos(th) + ly*sin(th), world_y = y0 - lx*sin(th) + ly*cos(th).
  // Exact horizontal ray world_y == kPlateCenterY intersects front face (lx = -half_t) at ly = -half_t * tan(th)
  // and rear face (lx = +half_t) at ly = +half_t * tan(th)!
  const double y_raw = g.half_t * std::tan(th);
  const double y_off = std::clamp(y_raw, 0.0, 0.44);
  g.y_entry_local = -y_off;
  g.y_exit_local = +y_off;

  g.x_entry_world = (-g.half_t) * ct + g.y_entry_local * st;
  g.y_entry_world = kPlateCenterY - (-g.half_t) * st + g.y_entry_local * ct;
  g.x_exit_world = (+g.half_t) * ct + g.y_exit_local * st;
  g.y_exit_world = kPlateCenterY - (+g.half_t) * st + g.y_exit_local * ct;

  // Ricochet sliding gouge begins strictly at y_entry_local and ploughs upward (+local_Y) along front face!
  const double max_len = std::max(0.18, 0.66 - g.y_entry_local);
  g.ric_gouge_len = std::clamp(eval_.gouge_length_mm * 1e-3 * 1.45, 0.20, std::min(0.54, max_len));
  const double ly_lift = g.y_entry_local + g.ric_gouge_len * 0.88;
  g.x_ric_liftoff_world = (-g.half_t) * ct + ly_lift * st;
  g.y_ric_liftoff_world = kPlateCenterY - (-g.half_t) * st + ly_lift * ct;

  // Plate upward tangent angle above +X is (pi/2 - th); deflected shell always lifts cleanly ABOVE plate face!
  const double plate_slope_rad = std::max(0.04, 0.5 * kPiA - th);
  g.ric_exit_rad = std::clamp(plate_slope_rad + 0.14 + 0.12 * ct, plate_slope_rad + 0.09, 1.12);
  return g;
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
  const auto g = ballisticGeometry();
  const double bx = rear_side ? (g.x_exit_world + 0.06) : (g.x_entry_world - 0.03);
  const double by = rear_side ? g.y_exit_world : g.y_entry_world;

  for (int i = 0; i < n_sparks; ++i) {
    auto* slot = allocSlot();
    if (!slot) break;
    BallisticDebris3D p{};
    p.x = bx + (nextRand() - 0.5) * 0.14;
    p.y = by + (nextRand() - 0.5) * 0.14;
    p.z = (nextRand() - 0.5) * 0.14;
    if (rear_side) {
      const double spd = 5.5 + 10.5 * nextRand();
      const double ang = (nextRand() - 0.5) * 0.92;
      const double az = (nextRand() - 0.5) * 0.92;
      p.vx = spd * std::cos(ang) * std::cos(az);
      p.vy = spd * std::sin(ang);
      p.vz = spd * std::sin(az);
    } else if (eval_.regime == ArmorImpactRegime::Ricochet) {
      const double spd = 5.0 + 11.0 * nextRand();
      const double slope_ang = 0.5 * kPiA - th;
      const double spread = (nextRand() - 0.5) * 0.55;
      p.vx = spd * std::cos(slope_ang + spread);
      p.vy = spd * std::sin(slope_ang + spread) + 1.5;
      p.vz = (nextRand() - 0.5) * 4.5;
    } else {
      const double spd = 4.5 + 10.0 * nextRand();
      const double az = nextRand() * 2.0 * kPiA;
      p.vx = -spd * (0.35 + 0.55 * nextRand());
      p.vy = std::sin(az) * spd * 0.85 + 1.2;
      p.vz = std::cos(az) * spd * 0.85;
    }
    p.scale = 0.055 + 0.055 * nextRand();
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
    p.x = bx + (nextRand() - 0.5) * 0.16;
    p.y = by + (nextRand() - 0.5) * 0.16;
    p.z = (nextRand() - 0.5) * 0.16;
    if (eval_.regime == ArmorImpactRegime::ShatterGap && !rear_side) {
      // Shattered brittle tungsten-carbide / steel projectile fragments splash radially off the hard AR500 front face!
      const double spd = 4.2 + 8.5 * nextRand();
      const double az = nextRand() * 2.0 * kPiA;
      p.vx = -spd * (0.28 + 0.45 * nextRand());
      p.vy = std::sin(az) * spd * 0.92 + 1.5;
      p.vz = std::cos(az) * spd * 0.92;
      p.scale = 0.036 + 0.048 * nextRand();
    } else {
      const double spd = rear_side ? (4.5 + 8.5 * nextRand()) : (2.5 + 5.5 * nextRand());
      p.vx = rear_side ? spd : (-spd * 0.65);
      p.vy = (nextRand() - 0.35) * spd * 0.65;
      p.vz = (nextRand() - 0.5) * spd * 0.65;
      p.scale = 0.032 + 0.048 * nextRand();
    }
    p.rx = nextRand() * 6.28; p.ry = nextRand() * 6.28; p.rz = nextRand() * 6.28;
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
  summary_.flash_intensity *= std::exp(-24.0 * dt);

  const double th = cfg_.obliquity_deg * (kPiA / 180.0);
  const auto g = ballisticGeometry();

  if (!summary_.impacted) {
    summary_.proj_x += summary_.proj_vx * dt;
    summary_.proj_y = g.y_entry_world;
    if (summary_.proj_x + 0.5 * summary_.proj_len_m >= g.x_entry_world) {
      summary_.impacted = true;
      impact_time_s_ = time_s_;
      summary_.flash_intensity = 1.65;
      spawnImpactBurst(false, 95, 22, 16);

      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        const double v_exit_vis = std::max(2.6, eval_.residual_speed_ms * vis_speed_scale_);
        const double exit_rad = g.ric_exit_rad;
        summary_.proj_x = g.x_ric_liftoff_world;
        summary_.proj_y = g.y_ric_liftoff_world;
        summary_.proj_vx = v_exit_vis * std::cos(exit_rad);
        summary_.proj_vy = v_exit_vis * std::sin(exit_rad);
        summary_.proj_vz = 0.08;
        summary_.proj_pitch_rad = exit_rad;
        summary_.current_speed_ms = eval_.residual_speed_ms;
        summary_.outcome = "RICOCHET! OBLIQUE GOUGE SCAR & UPWARD DEFLECTION";
      } else if (eval_.regime == ArmorImpactRegime::ShatterGap) {
        // Projectile core SHATTERS violently on the high-hardness AR500 front face!
        summary_.proj_visible = false;
        summary_.proj_shattered = true;
        summary_.current_speed_ms = 0.0;
        spawnImpactBurst(false, 120, 42, 20);
        summary_.outcome = "SHATTER GAP! BRITTLE CORE SHATTERED ON AR500 500 HB";
      } else if (eval_.regime == ArmorImpactRegime::OvermatchTear) {
        // Massive heavy caliber rips a jagged "can-opener" slot straight through the thin sloped armor!
        const double v_res_vis = std::max(2.8, eval_.residual_speed_ms * vis_speed_scale_);
        const double defl_rad = eval_.ricochet_exit_deg * (kPiA / 180.0);
        summary_.proj_vx = v_res_vis * std::cos(defl_rad);
        summary_.proj_vy = v_res_vis * std::sin(defl_rad);
        summary_.proj_pitch_rad = defl_rad * 0.7;
        summary_.current_speed_ms = eval_.residual_speed_ms;
        summary_.plug_active = true;
        summary_.plug_x = g.x_exit_world + 0.12;
        summary_.plug_y = g.y_exit_world + 0.04;
        summary_.plug_z = 0.0;
        plug_vx_ = v_res_vis * 1.10 + 1.2;
        plug_vy_ = 0.85;
        plug_vz_ = 0.35;
        plug_wx_ = 9.0; plug_wy_ = -10.0; plug_wz_ = 7.5;
        spawnImpactBurst(true, 120, 40, 22);
        summary_.outcome = "OVERMATCH CAN-OPENER RIP! THIN ARMOR TORN OPEN AT STEEP ANGLE";
      } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
        const double v_res_vis = std::max(2.6, eval_.residual_speed_ms * vis_speed_scale_);
        summary_.proj_vx = v_res_vis;
        summary_.proj_vy = 0.0;
        summary_.proj_len_m *= 0.66;
        summary_.current_speed_ms = eval_.residual_speed_ms;

        summary_.plug_active = true;
        summary_.plug_x = g.x_exit_world + 0.10;
        summary_.plug_y = g.y_exit_world;
        summary_.plug_z = 0.0;
        plug_vx_ = v_res_vis * 1.15 + 1.4;
        plug_vy_ = 0.45;
        plug_vz_ = 0.35;
        plug_wx_ = 8.0; plug_wy_ = -11.0; plug_wz_ = 6.5;
        spawnImpactBurst(true, 115, 36, 22);
        summary_.outcome = "DIRECT PENETRATION! THROUGH-BORE, REAR PETALS & PLUG";
      } else if (eval_.regime == ArmorImpactRegime::BulgeWithSpall) {
        summary_.proj_vx = 0.35;
        summary_.proj_vy = 0.0;
        summary_.proj_len_m *= 0.74;
        summary_.current_speed_ms = 0.0;
        summary_.plug_active = true;
        summary_.plug_x = g.x_exit_world + 0.10;
        summary_.plug_y = g.y_exit_world;
        summary_.plug_z = 0.0;
        plug_vx_ = 4.8;
        plug_vy_ = 0.35;
        plug_vz_ = -0.25;
        plug_wx_ = 12.0; plug_wy_ = 7.0; plug_wz_ = -9.0;
        spawnImpactBurst(true, 55, 28, 12);
        summary_.outcome = "BULGE + REAR SPALL! CORE ARRESTED, HOPKINSON SCABS EJECTED";
      } else {
        summary_.proj_vx = 0.20;
        summary_.proj_vy = 0.0;
        summary_.proj_len_m *= 0.80;
        summary_.current_speed_ms = 0.0;
        summary_.outcome = "BULGE / DENT ONLY! ARMOR DEFEATED PROJECTILE";
      }
    }
  } else {
    const double post_t = time_s_ - impact_time_s_;
    summary_.progress_01 = std::clamp(post_t / 0.22, 0.0, 1.0);

    if (eval_.regime == ArmorImpactRegime::Ricochet) {
      summary_.proj_vy -= kGravA * 0.18 * dt;
      summary_.proj_x += summary_.proj_vx * dt;
      summary_.proj_y += summary_.proj_vy * dt;
      summary_.proj_z += summary_.proj_vz * dt;
      summary_.proj_pitch_rad += 2.6 * dt;
      if (post_t < 0.18) spawnImpactBurst(false, 8, 1, 1);
    } else if (eval_.regime == ArmorImpactRegime::DirectPenetration ||
               eval_.regime == ArmorImpactRegime::OvermatchTear) {
      summary_.proj_x += summary_.proj_vx * dt;
      summary_.proj_y += summary_.proj_vy * dt;
      summary_.proj_z += summary_.proj_vz * dt;
      summary_.proj_vx *= std::exp(-0.42 * dt);
      summary_.current_speed_ms = std::max(0.0, eval_.residual_speed_ms * std::exp(-0.42 * post_t));

      const double wx[3] = {2.2, 2.8, 3.4};
      int pierced = 0;
      const double lead_x = std::max(summary_.proj_x, summary_.plug_x);
      for (int wi = 0; wi < 3; ++wi) {
        if (lead_x >= wx[wi] && (eval_.residual_speed_ms > 110.0 * (wi + 1))) {
          pierced = wi + 1;
        }
      }
      if (pierced > summary_.witness_plates_pierced) {
        summary_.witness_plates_pierced = pierced;
        spawnImpactBurst(true, 18, 6, 4);
      }
    } else if (eval_.regime == ArmorImpactRegime::ShatterGap) {
      // Shattered fragments already flying off front face; zero witness damage!
    } else {
      summary_.proj_vx *= std::exp(-12.0 * dt);
      summary_.proj_x = std::min(summary_.proj_x + summary_.proj_vx * dt,
                                 g.x_entry_world - 0.5 * summary_.proj_len_m + (eval_.max_penetration_mm * 1e-3) * 0.45);
      if (eval_.regime == ArmorImpactRegime::BulgeWithSpall && summary_.plug_x >= 2.2 &&
          summary_.witness_plates_pierced < 1) {
        summary_.witness_plates_pierced = 1;
      }
    }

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
  // High-resolution Watertight Concentric Polar-to-Square 3D Solid Armor Plate Mesh:
  //   - 48 circumferential sectors x 22 cubic-clustered radial rings (~4-6 mm detail around crater/bore!)
  //   - Smooth solid cylindrical/elliptical through-bore tunnel wall with adiabatic shear striations
  //   - 6 separate fractured thick 3D rear exit petals curling outward with real radial V-cracks
  //   - Thin-plate global membrane buckling + 2 torn can-opener side flaps + rolled steel tongue (OvermatchTear)
  //   - Optional live half-plate metallurgical cross-section cutaway (z <= 0) with solid machined cut-plane!
  //   - Physically authentic steel metallurgy: weathered RHA/AR500 + black carbon soot halo +
  //     iridescent blue-violet 300 C temper HAZ + gleaming bare sheared steel + cooling cherry-orange shear glow!
  ArmorPlateMeshData out{};
  const auto g = ballisticGeometry();
  const double half_w = 0.5 * kPlateWidthM;
  const double half_h = 0.5 * kPlateHeightM;
  const double t_vis = g.t_vis;
  const double half_t = g.half_t;
  const double prog = summary_.impacted ? summary_.progress_01 : 0.0;
  const double post_t = summary_.impacted ? std::max(0.0, time_s_ - impact_time_s_) : 0.0;
  // Incandescent adiabatic shear glow cools realistically from cherry-orange -> deep red -> tempered/bare steel!
  const double cool_glow = std::clamp(std::exp(-post_t * 0.65), 0.12, 0.88);

  const double d_hole = std::clamp(cfg_.proj_diameter_mm * 1e-3 * 1.34, 0.066, 0.235);
  const double r_hole = 0.5 * d_hole;
  const double th_rad = cfg_.obliquity_deg * (kPiA / 180.0);
  const bool perforated = ((eval_.regime == ArmorImpactRegime::DirectPenetration) ||
                           (eval_.regime == ArmorImpactRegime::OvermatchTear)) && (prog > 0.25);
  const bool is_slot_rip = (eval_.regime == ArmorImpactRegime::OvermatchTear);
  // Exact oblique cylinder-plane intersection ellipse semi-major stretch = 1 / cos(theta) along plate +Y!
  const double slot_stretch = is_slot_rip
                                  ? std::clamp(1.65 + 1.50 * std::sin(th_rad), 1.9, 3.2)
                                  : std::clamp(1.0 / std::max(0.36, std::cos(th_rad)), 1.0, 2.75);
  const double r_in = perforated ? (r_hole * std::clamp(prog * 1.15, 0.18, 1.0)) : 0.002;

  // Exact ray-aligned deformation centers in plate-local Y:
  //   Front face entry crater / ricochet gouge start = g.y_entry_local (-half_t * tan(theta))
  //   Rear face bore exit = g.y_exit_local (+half_t * tan(theta)), bulge/spall dome = 0.80 * g.y_exit_local
  const double y_front_hit = g.y_entry_local;
  const double y_rear_hit = (eval_.regime == ArmorImpactRegime::DirectPenetration ||
                             eval_.regime == ArmorImpactRegime::OvermatchTear)
                                ? g.y_exit_local
                                : (g.y_exit_local * 0.80);
  // Cluster polar mesh rings tightly around the impact center (or midpoint of ricochet gouge trench!)
  const double y_front_polar = (eval_.regime == ArmorImpactRegime::Ricochet)
                                   ? std::clamp(y_front_hit + 0.45 * g.ric_gouge_len, -0.45, +0.45)
                                   : y_front_hit;
  const double y_rear_polar = y_rear_hit;

  // Base armor alloy RGB (dark weathered matte mill-scale steel so sheared edges, cracks & HAZ pop naturally!)
  float base_r = 0.19f, base_g = 0.22f, base_b = 0.20f;  // Dark olive-graphite mill-scale RHA 300 HB
  if (cfg_.armor == ArmorAlloyKind::Ar500HighHard) {
    base_r = 0.15f; base_g = 0.18f; base_b = 0.22f;      // Dark quenched steel AR500 500 HB
  } else if (cfg_.armor == ArmorAlloyKind::Ti6Al4V) {
    base_r = 0.36f; base_g = 0.37f; base_b = 0.41f;      // Satin dark titanium
  } else if (cfg_.armor == ArmorAlloyKind::Al7075T6) {
    base_r = 0.48f; base_g = 0.51f; base_b = 0.55f;      // Anodized armor aluminum 7075-T6
  }

  // Global thin-plate membrane dishing + structural wrinkle ripples when D/T >= 3
  const double dish_m = prog * std::clamp(eval_.global_dish_mm * 1e-3 * 1.40, 0.0, 0.18);
  const bool cut = cfg_.cutaway_section;
  // In cutaway mode, expose the z <= 0 half-plate (angle phi in [pi/2 .. 3*pi/2] where z = sin(phi)*r <= 0!)
  // Wait: let's define ly = r * cos(phi), lz = r * sin(phi):
  //   phi = 0 -> +Y (top), phi = pi/2 -> +Z (near viewer), phi = pi -> -Y (bottom), phi = 3*pi/2 -> -Z (far)!
  // So z <= 0 corresponds cleanly to phi in [pi .. 2*pi] (or [-pi .. 0]), slicing straight along z = 0 from -Y to +Y!
  const int n_th = cut ? (kNTheta / 2) : kNTheta;
  const double phi_start = cut ? kPiA : 0.0;
  const double phi_span = cut ? kPiA : (2.0 * kPiA);

  // Convex polar-to-square map centered at exact ray-intersection y_center (y_front_polar / y_rear_polar),
  // converging identically to the exact outer square perimeter at s = 1 so Section 2 perimeter & Section 5 cutaway are 100% seamless!
  auto polarToYZ = [&](double s, double phi, double y_center, double& ly, double& lz) {
    const double cp = std::cos(phi);
    const double sp = std::sin(phi);
    const double r_edge0 = half_w / std::max(0.001, std::max(std::abs(cp), std::abs(sp)));
    const double y_edge = r_edge0 * cp;
    const double z_edge = r_edge0 * sp;
    // Inner oblique ellipse at s = 0 centered exactly at (y_center, 0)
    const double a_in = r_in * slot_stretch;
    const double b_in = r_in;
    const double y_in = y_center + a_in * cp;
    const double z_in = b_in * sp;
    // Cubic radial clustering packs rings tightly (4-6 mm) right around the entry/exit bore & crater lip!
    const double ws = 0.16 * s + 0.84 * std::pow(s, 2.35);
    ly = y_in * (1.0 - ws) + y_edge * ws;
    lz = z_in * (1.0 - ws) + z_edge * ws;
    ly = std::clamp(ly, -half_h, +half_h);
    lz = std::clamp(lz, -half_w, +half_w);
    if (cut && std::abs(lz) < 1e-4) lz = 0.0;
  };

  // Authentic metallurgical surface color mapper:
  //   soot_w   -> matte dark carbonized blast/friction scorch ring
  //   temper_w -> iridescent blue-violet / straw 300 C heat-affected zone ring
  //   bare_w   -> gleaming bright freshly-sheared bare silver steel
  //   glow_w   -> hot cherry-red / molten orange adiabatic shear glow (cools with time!)
  auto evalMetallurgyColor = [&](float soot_w, float temper_w, float bare_w, float glow_w,
                                 float& cr, float& cg, float& cb) {
    cr = base_r; cg = base_g; cb = base_b;
    // 1. Matte velvety-black impact soot / radial fracture-crack darkening
    const float sw = std::clamp(soot_w, 0.0f, 0.92f);
    cr = cr * (1.0f - sw) + 0.025f * sw;
    cg = cg * (1.0f - sw) + 0.025f * sw;
    cb = cb * (1.0f - sw) + 0.032f * sw;
    // 2. Iridescent steel temper-color HAZ ring (bronze-straw -> deep cobalt/violet ~270-330 C!)
    const float tw = std::clamp(temper_w, 0.0f, 0.85f);
    cr = cr * (1.0f - tw) + 0.24f * tw;
    cg = cg * (1.0f - tw) + 0.22f * tw;
    cb = cb * (1.0f - tw) + 0.54f * tw;
    // 3. Freshly sheared bare steel fracture edge (controlled mid-bright silver -- never clips to pure white!)
    const float bw = std::clamp(bare_w, 0.0f, 0.92f);
    cr = cr * (1.0f - bw) + 0.64f * bw;
    cg = cg * (1.0f - bw) + 0.68f * bw;
    cb = cb * (1.0f - bw) + 0.73f * bw;
    // 4. Adiabatic shear deep cherry-red -> glowing orange heat tint (never blows out to white!)
    const float gw = std::clamp(glow_w * static_cast<float>(cool_glow), 0.0f, 0.92f);
    if (gw > 0.02f) {
      cr = cr * (1.0f - gw) + 0.94f * gw;
      cg = cg * (1.0f - gw) + (0.18f + 0.30f * gw) * gw;
      cb = cb * (1.0f - gw) + 0.04f * gw;
    }
  };

  // For piercing / bulging regimes, plastic flow & coronet/bulge displacement follow the projectile's
  // flight axis (+cos(theta), +sin(theta)) in plate-local coords so world_y stays strictly invariant (0.0 mm drift!),
  // keeping the through-bore tunnel & 6 exit petals 100% coaxial with the horizontal trajectory at EVERY angle!
  const bool displace_along_ray = (eval_.regime != ArmorImpactRegime::Ricochet);
  const double disp_cos = displace_along_ray ? std::cos(th_rad) : 1.0;
  const double disp_sin = displace_along_ray ? std::sin(th_rad) : 0.0;

  auto evalFace = [&](bool is_rear, double ly0, double lz, double& out_x, double& out_y,
                      float& cr, float& cg, float& cb) {
    // Evaluate all craters, lips, bulges & gouges relative to exact ray-plane intersection y_hit!
    const double y_hit = is_rear ? y_rear_hit : y_front_hit;
    const double ly_rel = ly0 - y_hit;
    const double r = std::hypot(ly_rel, lz);
    const double phi = std::atan2(lz, ly_rel);
    // Clamped-edge global membrane bowing + thin-plate radial buckle creases!
    const double bow_mode = std::cos(kPiA * std::clamp(ly0 / kPlateHeightM, -0.5, 0.5)) *
                            std::cos(kPiA * std::clamp(lz / kPlateWidthM, -0.5, 0.5));
    const double buckle_wrinkle =
        (eval_.overmatch_dt_ratio > 3.5 && prog > 0.1)
            ? (0.026 * prog * (std::sin(6.0 * phi) + 0.45 * std::cos(10.0 * phi + 0.5)) * bow_mode * (1.0 - bow_mode))
            : 0.0;
    double d_ax = dish_m * bow_mode * bow_mode + buckle_wrinkle;
    float soot_w = 0.0f, temper_w = 0.0f, bare_w = 0.0f, glow_w = 0.0f;

    if (prog > 1e-3) {
      const double r_ell = std::hypot(ly_rel / slot_stretch, lz);
      const double r_norm = r_ell / std::max(0.022, r_hole);
      // Oblique impact pushes more forged coronet metal uphill (+local_Y, cos(phi) > 0) along sliding path!
      const double oblique_asym = 1.0 + 0.34 * std::sin(th_rad) * std::cos(phi);

      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        // Gouge starts strictly at ly == y_front_hit (exact incoming ray touch point!) and ploughs uphill to +ric_gouge_len!
        const double gouge_l = g.ric_gouge_len;
        const double w_g = std::max(0.032, r_hole * 1.05);
        const double u_along = ly_rel / std::max(0.10, gouge_l);
        const double in_len = (u_along >= -0.06 && u_along <= 1.02)
                                  ? std::pow(std::sin(kPiA * std::clamp((u_along + 0.06) / 1.08, 0.0, 1.0)), 0.72)
                                  : 0.0;
        if (!is_rear) {
          // Deep U-shaped machined sliding scoop furrow + rolled-over metallic prow & side ridges!
          const double trench = in_len * std::exp(-(lz * lz) / (w_g * w_g * 0.72));
          const double ridge = in_len * std::exp(-std::pow((std::abs(lz) - w_g * 1.25) / (w_g * 0.42), 2.0));
          const double prow = std::exp(-std::pow((ly_rel - gouge_l * 0.90) / (w_g * 0.72), 2.0)) *
                              std::exp(-(lz * lz) / (w_g * w_g * 1.75));
          const double depth = std::clamp(eval_.max_penetration_mm * 1e-3 * 1.6, 0.024, t_vis * 0.58);
          d_ax += prog * (depth * trench - 0.036 * ridge - 0.048 * prow);
          bare_w = static_cast<float>(prog * (0.94 * trench + 0.72 * ridge + 0.65 * prow));
          glow_w = static_cast<float>(prog * (0.85 * trench + 0.45 * prow));
          temper_w = static_cast<float>(prog * 0.88 * ridge);
          soot_w = static_cast<float>(prog * 0.85 * in_len *
                                      std::exp(-std::pow((std::abs(lz) - w_g * 1.95) / (w_g * 0.85), 2.0)));
        } else {
          // Subtle back-face plastic ripple directly beneath grazing gouge
          d_ax += prog * 0.012 * in_len * std::exp(-(lz * lz) / (w_g * w_g * 2.5));
          temper_w = static_cast<float>(prog * 0.35 * in_len * std::exp(-(lz * lz) / (w_g * w_g * 2.0)));
        }
      } else if (eval_.regime == ArmorImpactRegime::OvermatchTear) {
        // Giant shell vs thin sheet: deep folded entry rim + violent outward-curling torn slot lips!
        const double rim = std::exp(-std::pow((r_norm - 1.18) / 0.38, 2.0));
        const double lip_mod = (0.75 + 0.38 * std::cos(4.0 * phi + 0.3)) * oblique_asym;
        const double soot_ring = std::exp(-std::pow((r_norm - 2.15) / 0.72, 2.0));
        const double haz_ring = std::exp(-std::pow((r_norm - 1.62) / 0.35, 2.0));
        if (!is_rear) {
          d_ax += prog * (+0.075 * rim * lip_mod);
        } else {
          d_ax += prog * (+0.115 * rim * lip_mod);
        }
        bare_w = static_cast<float>(prog * 0.90 * rim);
        glow_w = static_cast<float>(prog * 0.85 * rim);
        temper_w = static_cast<float>(prog * 0.82 * haz_ring);
        soot_w = static_cast<float>(prog * 0.75 * soot_ring);
      } else if (eval_.regime == ArmorImpactRegime::ShatterGap) {
        // Wide multi-pit front splash crater from shattered brittle APCR core + blackened scorch halo!
        const double r_sp = r / std::max(0.032, r_hole * 1.65);
        const double pits = 1.0 + 0.24 * std::cos(7.0 * phi + 0.5) * std::sin(r_sp * 4.2);
        if (!is_rear) {
          const double crater = std::exp(-(r_sp * r_sp) / 1.15) * pits;
          const double rim = std::exp(-std::pow((r_sp - 1.25) / 0.34, 2.0)) * oblique_asym;
          const double soot = std::exp(-std::pow((r_sp - 1.95) / 0.65, 2.0));
          d_ax += prog * (0.036 * crater - 0.026 * rim);
          bare_w = static_cast<float>(prog * (0.85 * crater + 0.72 * rim));
          glow_w = static_cast<float>(prog * 0.75 * crater);
          temper_w = static_cast<float>(prog * 0.75 * rim);
          soot_w = static_cast<float>(prog * 0.82 * soot);
        } else {
          const double dome = std::exp(-(r_sp * r_sp) / 3.0);
          d_ax += prog * (0.042 * dome);
          temper_w = static_cast<float>(prog * 0.55 * dome);
        }
      } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
        // Forged upturned front coronet lip + rear exit shoulder displaced strictly along world projectile flight axis!
        const double rim = std::exp(-std::pow((r_norm - 1.16) / 0.34, 2.0));
        const double crown_ruffle = (0.84 + 0.24 * std::cos(6.0 * phi + 0.4) + 0.10 * std::sin(11.0 * phi)) * oblique_asym;
        const double haz = std::exp(-std::pow((r_norm - 1.60) / 0.36, 2.0));
        const double soot = std::exp(-std::pow((r_norm - 2.25) / 0.78, 2.0));
        if (!is_rear) {
          // Rolled-back upturned forged entry lip (-world_X) + subtle inward shear bevel right at bore mouth
          const double bevel = std::exp(-std::pow((r_norm - 0.96) / 0.16, 2.0));
          d_ax += prog * (-0.068 * rim * crown_ruffle + 0.024 * bevel);
          bare_w = static_cast<float>(prog * (0.90 * rim + 0.94 * bevel));
          glow_w = static_cast<float>(prog * (0.82 * bevel + 0.48 * rim));
          temper_w = static_cast<float>(prog * 0.88 * haz);
          soot_w = static_cast<float>(prog * 0.88 * soot);
        } else {
          // Rear plastic dome shoulder + radial stress cracks around the ray-aligned exit bore!
          const double shoulder = std::exp(-std::pow((r_norm - 1.28) / 0.62, 2.0));
          const double rad_crack = std::pow(std::max(0.0, std::cos(6.0 * phi)), 12.0) *
                                   std::exp(-std::pow((r_norm - 1.45) / 0.55, 2.0));
          d_ax += prog * (+0.082 * shoulder * crown_ruffle - 0.010 * rad_crack);
          bare_w = static_cast<float>(prog * 0.85 * rim);
          glow_w = static_cast<float>(prog * 0.72 * rim);
          temper_w = static_cast<float>(prog * 0.85 * haz);
          soot_w = static_cast<float>(prog * std::max(0.68 * soot, 0.90 * rad_crack));
        }
      } else {
        // BULGE_DENT or BULGE_SPALL:
        // Front: deep forged cavity at y_front_hit + coronet lip; Rear: wide plastic dome + star cracks + stepped spall!
        const double r_c = r / std::max(0.036, r_hole * 1.18);
        const double bulge_m = std::clamp(eval_.rear_bulge_mm * 1e-3 * 2.15, 0.048, 0.215);
        const double depth_m = std::clamp(eval_.max_penetration_mm * 1e-3 * 0.88, 0.040, t_vis * 0.88);
        const double haz = std::exp(-std::pow((r_c - 1.85) / 0.48, 2.0));
        const double soot = std::exp(-std::pow((r_c - 2.55) / 0.82, 2.0));
        if (!is_rear) {
          const double cavity = std::exp(-(r_c * r_c) / 1.05);
          const double coronet = (0.82 + 0.24 * std::cos(5.0 * phi)) * oblique_asym *
                                 std::exp(-std::pow((r_c - 1.38) / 0.36, 2.0));
          d_ax += prog * (+depth_m * cavity - 0.064 * coronet);
          bare_w = static_cast<float>(prog * (0.94 * cavity + 0.86 * coronet));
          glow_w = static_cast<float>(prog * (0.84 * cavity + 0.42 * coronet));
          temper_w = static_cast<float>(prog * 0.88 * haz);
          soot_w = static_cast<float>(prog * 0.88 * soot);
        } else {
          const double dome = std::exp(-(r_c * r_c) / 4.8);
          const double star_crack = std::pow(std::max(0.0, std::cos(5.0 * phi + 0.35)), 14.0) *
                                    std::exp(-std::pow((r_c - 1.35) / 0.85, 2.0));
          double spall_step = 0.0;
          float spall_bare = 0.0f;
          if (eval_.regime == ArmorImpactRegime::BulgeWithSpall) {
            const double scab_r = 1.48 * (1.0 + 0.20 * std::cos(5.0 * phi + 0.7) + 0.11 * std::sin(9.0 * phi));
            const double in_scab = 1.0 / (1.0 + std::exp((r_c - scab_r) * 9.5));
            const double cryst_rough = 0.007 * (std::sin(13.0 * phi + r_c * 14.0) * std::cos(7.0 * phi - r_c * 9.0));
            spall_step = (-std::min(t_vis * 0.36, 0.038) + cryst_rough) * in_scab;
            spall_bare = static_cast<float>(0.92 * in_scab);
          }
          d_ax += prog * (bulge_m * dome + spall_step - 0.012 * star_crack);
          bare_w = std::max(spall_bare, static_cast<float>(prog * 0.28 * dome));
          glow_w = static_cast<float>(prog * (0.38 * dome + 0.42 * spall_bare));
          temper_w = static_cast<float>(prog * 0.88 * dome * (1.0 - 0.6 * spall_bare));
          soot_w = static_cast<float>(prog * std::max(0.58 * soot, 0.92 * star_crack));
        }
      }
    }

    // Apply displacement along projectile flight vector (cos(th), sin(th)) so world_y is strictly invariant!
    // Clamp peripheral edge vertices (bow_mode == 0) automatically to the square boundary.
    const double edge_taper = std::clamp(1.0 - std::pow(std::max(std::abs(ly0) / half_h, std::abs(lz) / half_w), 6.0), 0.0, 1.0);
    out_x = (is_rear ? +half_t : -half_t) + d_ax * disp_cos;
    out_y = ly0 + d_ax * disp_sin * edge_taper;
    evalMetallurgyColor(soot_w, temper_w, bare_w, glow_w, cr, cg, cb);
  };

  // 1. Build Front & Rear Polar-to-Square Skins (preserving exact vertex grid for stitching tunnel & cutaway!)
  const std::uint32_t front_base = 0u;
  const std::uint32_t stride_th = static_cast<std::uint32_t>(n_th + 1);
  const std::uint32_t verts_per_face = static_cast<std::uint32_t>((kNRad + 1) * (n_th + 1));
  const std::uint32_t rear_base = verts_per_face;
  out.positions.reserve(static_cast<std::size_t>(verts_per_face * 2u + 2400u) * 3u);
  out.normals.reserve(out.positions.capacity());
  out.uvs.reserve(static_cast<std::size_t>(verts_per_face * 2u + 2400u) * 2u);
  out.colors.reserve(out.positions.capacity());

  auto emitFace = [&](bool is_rear) {
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    const double y_polar = is_rear ? y_rear_polar : y_front_polar;
    for (int ir = 0; ir <= kNRad; ++ir) {
      const double s = static_cast<double>(ir) / static_cast<double>(kNRad);
      for (int it = 0; it <= n_th; ++it) {
        const double phi = phi_start + phi_span * (static_cast<double>(it) / static_cast<double>(n_th));
        double ly0 = 0.0, lz = 0.0, lx = 0.0, ly = 0.0;
        polarToYZ(s, phi, y_polar, ly0, lz);
        float cr = 0.3f, cg = 0.3f, cb = 0.3f;
        evalFace(is_rear, ly0, lz, lx, ly, cr, cg, cb);
        out.positions.push_back(static_cast<float>(lx));
        out.positions.push_back(static_cast<float>(ly));
        out.positions.push_back(static_cast<float>(lz));
        out.normals.push_back(is_rear ? +1.0f : -1.0f);
        out.normals.push_back(0.0f);
        out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>((lz + half_w) / kPlateWidthM));
        out.uvs.push_back(static_cast<float>((ly0 + half_h) / kPlateHeightM));
        out.colors.push_back(cr);
        out.colors.push_back(cg);
        out.colors.push_back(cb);
      }
    }
    for (int ir = 0; ir < kNRad; ++ir) {
      for (int it = 0; it < n_th; ++it) {
        const std::uint32_t a = base + static_cast<std::uint32_t>(ir) * stride_th + static_cast<std::uint32_t>(it);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + stride_th;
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

  emitFace(false);
  emitFace(true);

  // 2. Stitch Outer Perimeter Solid Thickness Wall (ir = kNRad connecting front face to rear face!)
  {
    const std::uint32_t edge_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int it = 0; it <= n_th; ++it) {
      const std::uint32_t fi = front_base + static_cast<std::uint32_t>(kNRad) * stride_th + static_cast<std::uint32_t>(it);
      const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(kNRad) * stride_th + static_cast<std::uint32_t>(it);
      for (std::uint32_t src : {fi, ri}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(out.positions[src * 3u + 2u]);
        out.normals.push_back(0.0f); out.normals.push_back(1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(it) / static_cast<float>(n_th));
        out.uvs.push_back(src == fi ? 0.0f : 0.2f);
        out.colors.push_back(base_r * 1.15f);
        out.colors.push_back(base_g * 1.15f);
        out.colors.push_back(base_b * 1.15f);
      }
    }
    for (int it = 0; it < n_th; ++it) {
      const std::uint32_t a = edge_base + static_cast<std::uint32_t>(it * 2);
      out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
      out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
    }
  }

  // 3. Solid Grooved Interior Through-Bore Tunnel Wall (100% strictly coaxial with world horizontal projectile ray!)
  if (perforated) {
    constexpr int kNTun = 8;
    const double up_x = -std::sin(th_rad);  // World +Y axis expressed in plate-local coordinates!
    const double up_y = +std::cos(th_rad);
    const std::uint32_t tun_base = static_cast<std::uint32_t>(out.positions.size() / 3u);
    for (int ia = 0; ia <= kNTun; ++ia) {
      const double u = static_cast<double>(ia) / static_cast<double>(kNTun);
      // Symmetrical hourglass adiabatic shear choke strictly perpendicular to horizontal world trajectory!
      const double pinch = 1.0 - 0.11 * std::sin(kPiA * u);
      for (int it = 0; it <= n_th; ++it) {
        const std::uint32_t fi = front_base + static_cast<std::uint32_t>(it);
        const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(it);
        const double fx = out.positions[fi * 3u + 0u], fy = out.positions[fi * 3u + 1u], fz = out.positions[fi * 3u + 2u];
        const double rx = out.positions[ri * 3u + 0u], ry = out.positions[ri * 3u + 1u], rz = out.positions[ri * 3u + 2u];
        const double bx = fx + (rx - fx) * u;
        const double by = fy + (ry - fy) * u;
        const double bz = fz + (rz - fz) * u;
        // Exact vertical offset from the world horizontal ray (world_y - kPlateCenterY == bx*up_x + by*up_y!)
        const double h_world_y = bx * up_x + by * up_y;
        const double shrink = (1.0 - pinch) * h_world_y;
        const double px = bx - shrink * up_x;
        const double py = by - shrink * up_y;
        const double pz = bz * pinch;
        out.positions.push_back(static_cast<float>(px));
        out.positions.push_back(static_cast<float>(py));
        out.positions.push_back(static_cast<float>(pz));
        out.normals.push_back(0.0f); out.normals.push_back(-1.0f); out.normals.push_back(0.0f);
        out.uvs.push_back(static_cast<float>(it) / static_cast<float>(n_th));
        out.uvs.push_back(static_cast<float>(u));
        // Grooved bright sheared steel + incandescent glowing throat inside the punched bore!
        float cr = 0.0f, cg = 0.0f, cb = 0.0f;
        const float groove = 0.72f + 0.25f * static_cast<float>(std::sin(u * 25.0));
        evalMetallurgyColor(0.0f, 0.25f, groove, 0.92f * static_cast<float>(std::sin(kPiA * u) + 0.25), cr, cg, cb);
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
    }
    for (int ia = 0; ia < kNTun; ++ia) {
      for (int it = 0; it < n_th; ++it) {
        const std::uint32_t a = tun_base + static_cast<std::uint32_t>(ia) * stride_th + static_cast<std::uint32_t>(it);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + stride_th;
        const std::uint32_t d = c + 1u;
        out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
        out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
      }
    }

    // 4. Separate Watertight Thick Curled 3D Torn Steel Exit Petals with Real Open Radial V-Cracks!
    //    (6 starburst petals in DirectPenetration; 4 wide curled-back torn flaps in OvermatchTear!)
    const int n_petals = is_slot_rip ? 4 : 6;
    const double petal_thick = std::clamp(t_vis * 0.48, 0.012, 0.038);
    const double petal_len = std::clamp(r_hole * (is_slot_rip ? 2.40 : 1.85) * prog, 0.055, 0.27);
    for (int pi = 0; pi < n_petals; ++pi) {
      const double phi_c = (static_cast<double>(pi) + 0.5) * (2.0 * kPiA / static_cast<double>(n_petals));
      // Symmetry guarantees cut plane z = 0 passes cleanly through the radial V-crack between petals!
      if (cut && std::sin(phi_c) > 0.0) continue;
      const double half_ang = (kPiA / static_cast<double>(n_petals)) * (is_slot_rip ? 0.78 : 0.74);
      constexpr int kPL = 6;
      constexpr int kPW = 4;
      const double curl_max = (is_slot_rip ? 1.85 : 1.48) * prog;  // Curled outward 85-106 deg!

      // Evaluate solid petal surface vertex 100% coaxial with world horizontal projectile exit trajectory!
      // In plate-local frame, world +X = (cos(th_rad), sin(th_rad), 0) and world +Y = (-sin(th_rad), cos(th_rad), 0).
      const double ax_x = std::cos(th_rad);
      const double ax_y = std::sin(th_rad);
      auto evalPetalPos = [&](int side, int il, int iw, double& px, double& py, double& pz,
                              double& out_v, double& out_uw) {
        const double v = static_cast<double>(il) / static_cast<double>(kPL);
        const double uw = (static_cast<double>(iw) / static_cast<double>(kPW)) * 2.0 - 1.0;
        const double w_taper = 1.0 - 0.36 * v * v;
        const double phi = phi_c + uw * half_ang * w_taper;
        const double cp = std::cos(phi);
        const double sp = std::sin(phi);
        // Anchor petal root seamlessly onto the displaced ray-aligned rear exit bore ellipse!
        const double ry_in = y_rear_hit + r_in * slot_stretch * cp;
        const double rz0 = r_in * sp;
        double rx0 = +half_t, ry0 = ry_in;
        float rcr = 0.5f, rcg = 0.5f, rcb = 0.5f;
        evalFace(true, ry_in, rz0, rx0, ry0, rcr, rcg, rcb);
        // Ragged torn tip undulation
        const double tip_jag = (il == kPL) ? (0.010 * std::cos(uw * 4.5 + static_cast<double>(pi))) : 0.0;
        const double cur_len = petal_len * v + tip_jag;
        const double ang_curl = curl_max * v * v;
        const double thick_off = (side == 0) ? 0.0 : -petal_thick * (1.0 - 0.42 * v);
        // Orthonormal basis around world projectile flight axis: axial = (ax_x, ax_y, 0), radial(phi) = (-ax_y*cp, ax_x*cp, sp)
        const double axial_d = cur_len * std::cos(ang_curl) + thick_off * std::sin(ang_curl);
        const double radial_d = cur_len * std::sin(ang_curl) - thick_off * std::cos(ang_curl);
        px = rx0 + axial_d * ax_x + radial_d * (-ax_y * cp);
        py = ry0 + axial_d * ax_y + radial_d * (ax_x * cp);
        pz = rz0 + radial_d * sp;
        if (cut && pz > -0.001) pz = -0.001;
        out_v = v;
        out_uw = uw;
      };

      std::uint32_t side_base[2] = {0u, 0u};
      const std::uint32_t pw_s = static_cast<std::uint32_t>(kPW + 1);
      for (int side = 0; side < 2; ++side) {
        side_base[side] = static_cast<std::uint32_t>(out.positions.size() / 3u);
        for (int il = 0; il <= kPL; ++il) {
          for (int iw = 0; iw <= kPW; ++iw) {
            double px = 0.0, py = 0.0, pz = 0.0, v = 0.0, uw = 0.0;
            evalPetalPos(side, il, iw, px, py, pz, v, uw);
            out.positions.push_back(static_cast<float>(px));
            out.positions.push_back(static_cast<float>(py));
            out.positions.push_back(static_cast<float>(pz));
            out.normals.push_back(1.0f); out.normals.push_back(0.0f); out.normals.push_back(0.0f);
            out.uvs.push_back(static_cast<float>(iw) / static_cast<float>(kPW));
            out.uvs.push_back(static_cast<float>(v));
            float cr = 0.0f, cg = 0.0f, cb = 0.0f;
            const float edge_bare = static_cast<float>(std::max(v * 0.85, std::abs(uw) * 0.90));
            const float skin_bare = (side == 0) ? (0.85f * edge_bare + 0.18f) : (0.55f * edge_bare);
            evalMetallurgyColor(side == 1 ? 0.25f * static_cast<float>(1.0 - v) : 0.0f,
                                0.42f * static_cast<float>(1.0 - 0.6 * v), skin_bare,
                                (side == 0 ? 0.82f : 0.48f) * static_cast<float>(1.0 - 0.65 * v), cr, cg, cb);
            out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
          }
        }
        for (int il = 0; il < kPL; ++il) {
          for (int iw = 0; iw < kPW; ++iw) {
            const std::uint32_t a = side_base[side] + static_cast<std::uint32_t>(il) * pw_s + static_cast<std::uint32_t>(iw);
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + pw_s;
            const std::uint32_t d = c + 1u;
            if (side == 0) {
              out.indices.push_back(a); out.indices.push_back(c); out.indices.push_back(d);
              out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(b);
            } else {
              out.indices.push_back(a); out.indices.push_back(d); out.indices.push_back(c);
              out.indices.push_back(a); out.indices.push_back(b); out.indices.push_back(d);
            }
          }
        }
      }

      // Stitch gleaming bare freshly-fractured thickness walls on left tear edge, right tear edge & ragged tip!
      auto emitTearWallStrip = [&](int count, auto getPair, bool flip_winding) {
        const std::uint32_t wb = static_cast<std::uint32_t>(out.positions.size() / 3u);
        for (int k = 0; k <= count; ++k) {
          std::uint32_t i0 = 0u, i1 = 0u;
          getPair(k, i0, i1);
          const float frac = static_cast<float>(k) / static_cast<float>(count);
          for (std::uint32_t src : {i0, i1}) {
            out.positions.push_back(out.positions[src * 3u + 0u]);
            out.positions.push_back(out.positions[src * 3u + 1u]);
            out.positions.push_back(out.positions[src * 3u + 2u]);
            out.normals.push_back(0.0f); out.normals.push_back(1.0f); out.normals.push_back(0.0f);
            out.uvs.push_back(frac);
            out.uvs.push_back(src == i0 ? 0.0f : 0.15f);
            float cr = 0.0f, cg = 0.0f, cb = 0.0f;
            evalMetallurgyColor(0.0f, 0.15f, 0.94f, 0.55f * (1.0f - 0.5f * frac), cr, cg, cb);
            out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
          }
        }
        for (int k = 0; k < count; ++k) {
          const std::uint32_t a = wb + static_cast<std::uint32_t>(k * 2);
          if (!flip_winding) {
            out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
            out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
          } else {
            out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
            out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
          }
        }
      };
      emitTearWallStrip(kPL, [&](int il, std::uint32_t& i0, std::uint32_t& i1) {
        i0 = side_base[0] + static_cast<std::uint32_t>(il) * pw_s;
        i1 = side_base[1] + static_cast<std::uint32_t>(il) * pw_s;
      }, false);
      emitTearWallStrip(kPL, [&](int il, std::uint32_t& i0, std::uint32_t& i1) {
        i0 = side_base[0] + static_cast<std::uint32_t>(il) * pw_s + static_cast<std::uint32_t>(kPW);
        i1 = side_base[1] + static_cast<std::uint32_t>(il) * pw_s + static_cast<std::uint32_t>(kPW);
      }, true);
      emitTearWallStrip(kPW, [&](int iw, std::uint32_t& i0, std::uint32_t& i1) {
        i0 = side_base[0] + static_cast<std::uint32_t>(kPL) * pw_s + static_cast<std::uint32_t>(iw);
        i1 = side_base[1] + static_cast<std::uint32_t>(kPL) * pw_s + static_cast<std::uint32_t>(iw);
      }, true);
    }
  }

  // 5. Solid Machined Half-Plate Cross-Section Cut-Plane Wall (z = 0, facing +Z camera when cutaway_section == true!)
  if (cut) {
    // Two radial cut rays: ray 0 = it == 0 (phi = pi, -Y half) and ray 1 = it == n_th (phi = 2*pi, +Y half)
    for (int ray = 0; ray < 2; ++ray) {
      const std::uint32_t it_col = (ray == 0) ? 0u : static_cast<std::uint32_t>(n_th);
      const std::uint32_t cbase = static_cast<std::uint32_t>(out.positions.size() / 3u);
      for (int ir = 0; ir <= kNRad; ++ir) {
        const std::uint32_t fi = front_base + static_cast<std::uint32_t>(ir) * stride_th + it_col;
        const std::uint32_t ri = rear_base + static_cast<std::uint32_t>(ir) * stride_th + it_col;
        const double s = static_cast<double>(ir) / static_cast<double>(kNRad);
        const float shear_heat = static_cast<float>(prog * std::exp(-s * 4.8));
        for (std::uint32_t src : {fi, ri}) {
          out.positions.push_back(out.positions[src * 3u + 0u]);
          out.positions.push_back(out.positions[src * 3u + 1u]);
          out.positions.push_back(0.0f);
          out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
          out.uvs.push_back(static_cast<float>(s));
          out.uvs.push_back(src == fi ? 0.0f : 0.25f);
          // Ground brushed gunmetal-steel interior revealing wall thinning + blue HAZ + cherry adiabatic shear band!
          const float haz_band = static_cast<float>(prog * std::exp(-std::pow((s - 0.22) / 0.12, 2.0)));
          float cr = 0.0f, cg = 0.0f, cb = 0.0f;
          evalMetallurgyColor(0.0f, 0.72f * haz_band, 0.36f, 0.90f * shear_heat, cr, cg, cb);
          out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
        }
      }
      for (int ir = 0; ir < kNRad; ++ir) {
        const std::uint32_t a = cbase + static_cast<std::uint32_t>(ir * 2);
        // Winding strictly ensures +Z outward normal facing the cross-section camera!
        if (ray == 0) {
          out.indices.push_back(a); out.indices.push_back(a + 2u); out.indices.push_back(a + 3u);
          out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 1u);
        } else {
          out.indices.push_back(a); out.indices.push_back(a + 1u); out.indices.push_back(a + 3u);
          out.indices.push_back(a); out.indices.push_back(a + 3u); out.indices.push_back(a + 2u);
        }
      }
    }
    // Bridge the 4 mm center strip at r = r_in seamlessly when not perforated (solid bulge / dent / ricochet slice!)
    if (!perforated) {
      const std::uint32_t mbase = static_cast<std::uint32_t>(out.positions.size() / 3u);
      const std::uint32_t f0 = front_base;
      const std::uint32_t r0 = rear_base;
      const std::uint32_t f1 = front_base + static_cast<std::uint32_t>(n_th);
      const std::uint32_t r1 = rear_base + static_cast<std::uint32_t>(n_th);
      for (std::uint32_t src : {f0, r0, f1, r1}) {
        out.positions.push_back(out.positions[src * 3u + 0u]);
        out.positions.push_back(out.positions[src * 3u + 1u]);
        out.positions.push_back(0.0f);
        out.normals.push_back(0.0f); out.normals.push_back(0.0f); out.normals.push_back(+1.0f);
        out.uvs.push_back(0.0f); out.uvs.push_back((src == f0 || src == f1) ? 0.0f : 0.25f);
        float cr = 0.0f, cg = 0.0f, cb = 0.0f;
        evalMetallurgyColor(0.0f, 0.45f * static_cast<float>(prog), 0.38f, 0.92f * static_cast<float>(prog), cr, cg, cb);
        out.colors.push_back(cr); out.colors.push_back(cg); out.colors.push_back(cb);
      }
      out.indices.push_back(mbase + 0u); out.indices.push_back(mbase + 1u); out.indices.push_back(mbase + 3u);
      out.indices.push_back(mbase + 0u); out.indices.push_back(mbase + 3u); out.indices.push_back(mbase + 2u);
    }
  }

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
     << "\"proj_diameter_mm\":" << summary_.proj_diameter_mm << ","
     << "\"overmatch_dt_ratio\":" << summary_.overmatch_dt_ratio << ","
     << "\"effective_los_mm\":" << summary_.effective_los_mm << ","
     << "\"v50_ms\":" << summary_.v50_ms << ","
     << "\"ricochet_crit_deg\":" << summary_.ricochet_crit_deg << ","
     << "\"v_spall_ms\":" << summary_.v_spall_ms << ","
     << "\"max_penetration_mm\":" << summary_.max_penetration_mm << ","
     << "\"rear_bulge_mm\":" << summary_.rear_bulge_mm << ","
     << "\"global_dish_mm\":" << summary_.global_dish_mm << ","
     << "\"residual_speed_ms\":" << summary_.residual_speed_ms << ","
     << "\"kinetic_energy_mj\":" << summary_.kinetic_energy_mj << ","
     << "\"proj_shattered\":" << (summary_.proj_shattered ? "true" : "false") << ","
     << "\"witness_plates_pierced\":" << summary_.witness_plates_pierced << ","
     << "\"active_particles\":" << summary_.active_particles << ","
     << "\"impacted\":" << (summary_.impacted ? "true" : "false") << ","
     << "\"cutaway_section\":" << (cfg_.cutaway_section ? "true" : "false") << ","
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
     << ",\"dt\":" << eval_.overmatch_dt_ratio
     << ",\"c_ric\":" << sw.count_ricochet
     << ",\"c_bul\":" << sw.count_bulge
     << ",\"c_spl\":" << sw.count_spall
     << ",\"c_sht\":" << sw.count_shatter
     << ",\"c_ovm\":" << sw.count_overmatch
     << ",\"c_pen\":" << sw.count_penetration
     << ",\"grid\":\"";
  // Compact 432-char string: R=Ricochet, B=BulgeDent, S=Spall, H=ShatterGap, O=OvermatchTear, P=Penetration
  for (const auto& cell : sw.cells) {
    os << (cell.regime == ArmorImpactRegime::Ricochet          ? 'R'
         : cell.regime == ArmorImpactRegime::BulgeDent         ? 'B'
         : cell.regime == ArmorImpactRegime::BulgeWithSpall    ? 'S'
         : cell.regime == ArmorImpactRegime::ShatterGap        ? 'H'
         : cell.regime == ArmorImpactRegime::OvermatchTear     ? 'O'
                                                               : 'P');
  }
  os << "\"}";
  return os.str();
}

}  // namespace ms
