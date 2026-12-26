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
  const double bx = rear_side ? (0.5 * t_m / std::max(0.22, std::cos(th)) + 0.08) : (-0.06);
  const double by = kPlateCenterY + (rear_side ? 0.0 : (0.04 * std::sin(th)));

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
  summary_.flash_intensity *= std::exp(-6.5 * dt);

  const double th = cfg_.obliquity_deg * (kPiA / 180.0);
  const double t_m = cfg_.thickness_mm * 1e-3;
  const double half_los_m = std::min(0.45, 0.5 * t_m / std::max(0.18, std::cos(th)));

  if (!summary_.impacted) {
    summary_.proj_x += summary_.proj_vx * dt;
    if (summary_.proj_x + 0.5 * summary_.proj_len_m >= -half_los_m) {
      summary_.impacted = true;
      impact_time_s_ = time_s_;
      summary_.flash_intensity = 1.65;
      spawnImpactBurst(false, 95, 22, 16);

      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        const double v_exit_vis = std::max(2.6, eval_.residual_speed_ms * vis_speed_scale_);
        const double exit_rad = std::clamp(0.5 * kPiA - th * 0.84, 0.14, 1.05);
        summary_.proj_vx = v_exit_vis * std::cos(exit_rad);
        summary_.proj_vy = v_exit_vis * std::sin(exit_rad);
        summary_.proj_vz = 0.22;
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
        summary_.plug_x = half_los_m + 0.14;
        summary_.plug_y = kPlateCenterY + 0.08;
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
        summary_.proj_vy = -0.06 * v_res_vis * std::sin(th);
        summary_.proj_len_m *= 0.66;
        summary_.current_speed_ms = eval_.residual_speed_ms;

        summary_.plug_active = true;
        summary_.plug_x = half_los_m + 0.12;
        summary_.plug_y = kPlateCenterY;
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
      summary_.proj_pitch_rad += 3.2 * dt;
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
                                 -half_los_m + (eval_.max_penetration_mm * 1e-3) * 0.45);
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
  ArmorPlateMeshData out{};
  const double half_w = 0.5 * kPlateWidthM;
  const double half_h = 0.5 * kPlateHeightM;
  // True thin-plate visual thickness down to 14 mm so 152mm vs 8mm visibly showcases giant-shell overmatch!
  const double t_vis = std::clamp(cfg_.thickness_mm * 1e-3, 0.014, 0.24);
  const double half_t = 0.5 * t_vis;
  const double prog = summary_.impacted ? summary_.progress_01 : 0.0;
  const double d_hole = std::clamp(cfg_.proj_diameter_mm * 1e-3 * 1.18, 0.055, 0.21);
  const double r_hole = 0.5 * d_hole;
  const bool perforated = ((eval_.regime == ArmorImpactRegime::DirectPenetration) ||
                           (eval_.regime == ArmorImpactRegime::OvermatchTear)) && (prog > 0.32);
  const bool is_slot_rip = (eval_.regime == ArmorImpactRegime::OvermatchTear);
  const double slot_len = std::clamp(eval_.gouge_length_mm * 1e-3 * 1.15, 0.24, 0.62);

  float base_r = 0.34f, base_g = 0.39f, base_b = 0.35f;
  if (cfg_.armor == ArmorAlloyKind::Ar500HighHard) {
    base_r = 0.28f; base_g = 0.31f; base_b = 0.36f;
  } else if (cfg_.armor == ArmorAlloyKind::Ti6Al4V) {
    base_r = 0.54f; base_g = 0.55f; base_b = 0.59f;
  } else if (cfg_.armor == ArmorAlloyKind::Al7075T6) {
    base_r = 0.72f; base_g = 0.76f; base_b = 0.80f;
  }

  // Global thin-plate membrane dishing amplitude [m] (huge bowing when heavy shell hits thin sheet!)
  const double dish_m = prog * std::clamp(eval_.global_dish_mm * 1e-3 * 1.35, 0.0, 0.18);

  auto evalFace = [&](bool is_rear, double ly, double lz, double& out_x, float& heat) {
    const double r = std::hypot(ly, lz);
    // Clamped-edge membrane bowing mode across the full thin armor sheet!
    const double bow_mode = std::cos(kPiA * std::clamp(ly / kPlateHeightM, -0.5, 0.5)) *
                            std::cos(kPiA * std::clamp(lz / kPlateWidthM, -0.5, 0.5));
    double dx = dish_m * bow_mode * bow_mode;
    heat = 0.0f;

    if (prog > 1e-3) {
      if (eval_.regime == ArmorImpactRegime::Ricochet) {
        const double gouge_l = std::clamp(eval_.gouge_length_mm * 1e-3 * 1.35, 0.18, 0.58);
        if (!is_rear) {
          const double along = std::clamp((ly + 0.08) / gouge_l, 0.0, 1.0);
          const double in_len = (ly >= -0.08 && ly <= gouge_l) ? std::sin(kPiA * along) : 0.0;
          const double w_g = r_hole * 1.25;
          const double trench = in_len * std::exp(-(lz * lz) / (w_g * w_g));
          const double ridge = in_len * std::exp(-std::pow((std::abs(lz) - w_g * 1.45) / (w_g * 0.6), 2.0));
          dx += prog * (0.048 * trench - 0.022 * ridge);
          heat = static_cast<float>(std::clamp(prog * (1.15 * trench + 0.55 * ridge), 0.0, 1.0));
        } else {
          dx += prog * 0.012 * std::exp(-(r * r) / (r_hole * r_hole * 3.0));
        }
      } else if (eval_.regime == ArmorImpactRegime::OvermatchTear) {
        // Dramatic "Can-Opener" elongated slot rip along +Y with curling torn steel flaps on BOTH sides!
        const double along = std::clamp((ly + 0.10) / slot_len, 0.0, 1.0);
        const double in_len = (ly >= -0.10 && ly <= slot_len) ? std::sin(kPiA * along) : 0.0;
        const double w_s = r_hole * 1.15;
        const double flap = in_len * std::exp(-std::pow((std::abs(lz) - w_s * 1.35) / (w_s * 0.65), 2.0));
        dx += prog * (is_rear ? (+0.165 * flap) : (+0.095 * flap));
        heat = static_cast<float>(std::clamp(prog * (1.25 * flap + 0.45 * bow_mode * bow_mode), 0.0, 1.0));
      } else if (eval_.regime == ArmorImpactRegime::ShatterGap) {
        // Wide shallow splash crater on front AR500 face from shattered core + moderate rear bulge!
        const double r_norm = r / std::max(0.035, r_hole * 1.55);
        if (!is_rear) {
          const double splash = std::exp(-(r_norm * r_norm) / 1.45);
          const double rim = std::exp(-std::pow((r_norm - 1.45) / 0.45, 2.0));
          dx += prog * (0.032 * splash - 0.025 * rim);
          heat = static_cast<float>(std::clamp(prog * (1.15 * splash + 0.70 * rim), 0.0, 1.0));
        } else {
          const double dome = std::exp(-(r_norm * r_norm) / 3.5);
          dx += prog * (0.048 * dome);
          heat = static_cast<float>(std::clamp(prog * (0.65 * dome), 0.0, 1.0));
        }
      } else if (eval_.regime == ArmorImpactRegime::DirectPenetration) {
        const double r_norm = r / std::max(0.03, r_hole);
        if (!is_rear) {
          const double lip = std::exp(-std::pow((r_norm - 1.32) / 0.52, 2.0));
          const double bore_dip = std::exp(-(r_norm * r_norm) / 0.72);
          dx += prog * (-0.068 * lip + 0.09 * bore_dip);
          heat = static_cast<float>(std::clamp(prog * (1.25 * lip + bore_dip), 0.0, 1.0));
        } else {
          const double az = std::atan2(lz, ly);
          const double petal_mod = 0.78 + 0.36 * std::cos(5.0 * az + 0.4);
          const double petal = petal_mod * std::exp(-std::pow((r_norm - 1.38) / 0.62, 2.0));
          dx += prog * (+0.145 * petal);
          heat = static_cast<float>(std::clamp(prog * (1.20 * petal), 0.0, 1.0));
        }
      } else {
        const double r_norm = r / std::max(0.03, r_hole);
        const double bulge_m = std::clamp(eval_.rear_bulge_mm * 1e-3 * 1.95, 0.035, 0.19);
        if (!is_rear) {
          const double depth_m = std::clamp(eval_.max_penetration_mm * 1e-3 * 0.75, 0.03, t_vis * 0.85);
          const double crater = std::exp(-(r_norm * r_norm) / 1.15);
          const double lip = std::exp(-std::pow((r_norm - 1.55) / 0.55, 2.0));
          dx += prog * (+depth_m * crater - 0.055 * lip);
          heat = static_cast<float>(std::clamp(prog * (1.15 * crater + 0.75 * lip), 0.0, 1.0));
        } else {
          const double dome = std::exp(-(r_norm * r_norm) / 4.2);
          const double spall_crater = (eval_.regime == ArmorImpactRegime::BulgeWithSpall)
                                          ? (-0.032 * std::exp(-(r_norm * r_norm) / 1.1))
                                          : 0.0;
          dx += prog * (bulge_m * dome + spall_crater);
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
          if (is_slot_rip) {
            // Elongated "can-opener" daylight tear slot along plate slope!
            if (cy >= -0.06 && cy <= slot_len * 0.92 && std::abs(cz) < r_hole * 1.12) continue;
          } else {
            if (std::hypot(cy, cz) < r_hole * 1.05) continue;
          }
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

  addSurface(false);
  addSurface(true);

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
