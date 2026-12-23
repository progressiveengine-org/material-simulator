// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ballistics_armor_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace ms {

namespace {

constexpr double kAirDensityISA = 1.225;       // kg/m^3 at sea level
constexpr double kSoundSpeedAirMS = 340.29;    // m/s at 15 C
constexpr double kDegToRad = std::numbers::pi / 180.0;

/// Smooth empirical Mach drag multiplier peaking across transonic wave drag (M ~ 1.05).
double machDragMultiplier(double mach) noexcept {
  if (mach < 0.75) return 1.0;
  if (mach < 1.15) {
    const double u = (mach - 0.75) / 0.40;
    return 1.0 + 1.35 * std::sin(0.5 * std::numbers::pi * u);
  }
  return 1.25 + 1.10 / std::sqrt(mach);
}

constexpr std::array<ProjectileSpec, 7> kSeedProjectiles = {{
    {
        "9x19_fmj",
        "9x19mm Parabellum FMJ (Lead Core)",
        ProjectileType::SmallArmsFMJ,
        0.009, 0.015, 0.0080, 11340.0, 360.0, 0.28, 0.0, 0.0,
        "SAAMI/NIJ-0101.06:9mm-FMJ",
    },
    {
        "762x51_m993_ap",
        "7.62x51mm M993 AP (Tungsten Carbide Core)",
        ProjectileType::ArmorPiercingCore,
        0.0056, 0.026, 0.0082, 15200.0, 910.0, 0.24, 0.0, 0.0,
        "NIJ-Level-IV/M993-WC-AP",
    },
    {
        "127x99_m2_ap",
        "12.7x99mm (.50 BMG) M2 AP (Hardened Steel Core)",
        ProjectileType::ArmorPiercingCore,
        0.0108, 0.048, 0.0459, 7850.0, 890.0, 0.23, 0.0, 0.0,
        "MIL-C-1318:50BMG-M2AP",
    },
    {
        "30x173_apds",
        "30mm APDS-T (Tungsten Heavy Alloy)",
        ProjectileType::APFSDSLongRod,
        0.016, 0.095, 0.230, 17600.0, 1385.0, 0.19, 0.0, 0.0,
        "STANAG-4569:30mm-APDS",
    },
    {
        "120mm_apfsds_wha",
        "120mm APFSDS Long Rod (WHA L/D=28)",
        ProjectileType::APFSDSLongRod,
        0.024, 0.672, 4.60, 17600.0, 1680.0, 0.14, 0.0, 0.0,
        "LanzOdermatt2000:120mm-WHA-APFSDS",
    },
    {
        "120mm_heat_mp",
        "120mm HEAT Shaped Charge (Copper Liner)",
        ProjectileType::HEATShapedCharge,
        0.105, 0.420, 13.5, 8930.0, 1140.0, 0.30, 1.80, 2700.0,
        "WaltersZukas:ShapedCharge-CuJet",
    },
    {
        "155mm_he_m107",
        "155mm High-Explosive Fragmentation Shell",
        ProjectileType::HighExplosiveFrag,
        0.155, 0.605, 43.2, 7850.0, 827.0, 0.27, 6.86, 2440.0,
        "CarlucciJacobson/Mott:155mm-M107-HE",
    },
}};

}  // namespace

ExteriorBallisticsPoint simulateExteriorBallistics(
    const ProjectileSpec& proj,
    double target_range_m,
    double dt_s) noexcept {
  const double range_goal = std::max(0.0, target_range_m);
  const double dt = std::clamp(dt_s, 1e-4, 0.02);
  const double area = 0.25 * std::numbers::pi * proj.caliber_m * proj.caliber_m;
  const double mass = std::max(1e-5, proj.mass_kg);

  double x = 0.0;
  double y = 0.0;
  double vx = std::max(1.0, proj.muzzle_velocity_m_s);
  double vy = 0.0;
  double t = 0.0;

  // Max 30 seconds flight guard
  while (x < range_goal && t < 30.0 && vx > 15.0) {
    const double v = std::hypot(vx, vy);
    const double mach = v / kSoundSpeedAirMS;
    const double cd = proj.drag_coeff_subsonic * machDragMultiplier(mach);
    const double drag_acc = (0.5 * kAirDensityISA * v * v * cd * area) / mass;
    const double ax = -drag_acc * (vx / v);
    const double ay = -PhysicalInvariants::kDefaultGravityMS2 - drag_acc * (vy / v);

    // Semi-implicit Euler step
    vx += ax * dt;
    vy += ay * dt;
    x += vx * dt;
    y += vy * dt;
    t += dt;
  }

  const double v_final = std::hypot(vx, vy);
  return ExteriorBallisticsPoint{
      .range_m = std::min(x, range_goal),
      .flight_time_s = t,
      .velocity_m_s = v_final,
      .drop_m = -y,
      .kinetic_energy_j = 0.5 * mass * v_final * v_final,
  };
}

TerminalBallisticsResult evaluateTerminalImpact(
    const ProjectileSpec& proj,
    const std::vector<ArmorLayerSpec>& armor_stack,
    double range_m,
    double obliquity_deg) noexcept {
  const double obliq = std::clamp(obliquity_deg, 0.0, 82.0);
  const double cos_theta = std::max(0.12, std::cos(obliq * kDegToRad));
  const auto ext = simulateExteriorBallistics(proj, range_m);
  const double v_imp = ext.velocity_m_s;

  // Aggregate effective RHA-equivalent Line-Of-Sight thickness of armor stack
  double total_los_m = 0.0;
  double rha_equiv_los_m = 0.0;
  bool has_ceramic = false;
  double era_multiplier = 1.0;

  constexpr double kRhaDensity = 7850.0;
  constexpr double kRhaStrength = 950.0e6;

  for (const auto& layer : armor_stack) {
    if (layer.thickness_m <= 0.0) continue;
    const double los = layer.thickness_m / cos_theta;
    total_los_m += los;
    if (layer.is_air_gap) {
      // Spaced gap reduces HEAT jet coherence moderately
      if (proj.type == ProjectileType::HEATShapedCharge) {
        rha_equiv_los_m += 0.12 * los;
      }
      continue;
    }
    if (layer.is_era) {
      const double eff = std::clamp(layer.era_efficiency, 0.0, 0.85);
      if (proj.type == ProjectileType::HEATShapedCharge) {
        era_multiplier *= (1.0 - eff);
      } else if (proj.type == ProjectileType::APFSDSLongRod) {
        era_multiplier *= (1.0 - 0.35 * eff);
      }
      rha_equiv_los_m += 0.15 * los;
      continue;
    }
    // Mass-and-strength scaling relative to RHA baseline
    const double density_factor = std::sqrt(std::max(0.05, layer.density_kg_m3 / kRhaDensity));
    const double strength_factor = std::sqrt(std::max(0.05, layer.strength_pa / kRhaStrength));
    double mass_eff = density_factor * strength_factor;
    if (layer.is_ceramic) {
      has_ceramic = true;
      // High-hardness SiC/B4C/Al2O3 strike faces defeat AP cores via dwell/shatter
      mass_eff *= (proj.type == ProjectileType::APFSDSLongRod) ? 1.35 : 1.85;
    }
    rha_equiv_los_m += los * mass_eff;
  }

  // Critical ricochet check (kinetic penetrators at extreme obliquity; APFSDS resists up to ~78 deg)
  const double crit_ricochet_deg =
      (proj.type == ProjectileType::APFSDSLongRod) ? 78.0 :
      (proj.type == ProjectileType::HEATShapedCharge) ? 80.0 :
      (proj.type == ProjectileType::ArmorPiercingCore) ? 72.0 : 65.0;
  const bool ricochet = (obliq >= crit_ricochet_deg) && (proj.type != ProjectileType::HighExplosiveFrag);

  // Compute baseline penetration capacity in RHA meters
  double pen_rha_m = 0.0;
  double v50 = 1e6;

  if (!ricochet) {
    if (proj.type == ProjectileType::APFSDSLongRod) {
      // Lanz-Odermatt (2000) long-rod perforation equation calibrated to WHA/DU vs RHA:
      // P / L = a_perf * (1 / tanh(0.283 + 0.0656 * L/D)) * sqrt(rho_p / rho_t) * exp(-c / v^2)
      // where c ~ 9.2e5 (m/s)^2 for WHA (17,600 kg/m^3) against 950 MPa RHA (~650-720 mm for 120mm L=672mm @ 1.6 km/s).
      const double ld = std::max(4.0, proj.length_m / std::max(1e-4, proj.caliber_m));
      const double ld_factor = 1.0 / std::tanh(0.283 + 0.0656 * ld);
      const double rho_ratio = std::sqrt(proj.core_density_kg_m3 / kRhaDensity);
      const double c_term = 9.2e5 * (kRhaStrength / 950.0e6) * (17600.0 / std::max(4000.0, proj.core_density_kg_m3));
      const double coeff = 0.994 * ld_factor * rho_ratio * era_multiplier;
      const double p_over_l = coeff * std::exp(-c_term / (v_imp * v_imp));
      pen_rha_m = std::max(0.0, proj.length_m * p_over_l);
      const double target_ratio = rha_equiv_los_m / std::max(1e-5, proj.length_m * coeff);
      v50 = (target_ratio > 0.0 && target_ratio < 0.99) ? std::sqrt(-c_term / std::log(target_ratio)) : (v_imp * 3.0);
    } else if (proj.type == ProjectileType::HEATShapedCharge) {
      // Hydrodynamic copper jet penetration: P ~ 4.5..6.5 * cone_diameter * era_multiplier
      pen_rha_m = 5.5 * proj.caliber_m * era_multiplier;
      v50 = 0.0;  // Chemical energy independent of impact velocity
    } else if (proj.type == ProjectileType::HighExplosiveFrag) {
      // Blast + case penetration (minimal steel perforation vs primary fragmentation)
      pen_rha_m = 0.035 * std::cbrt(std::max(0.01, proj.he_filler_mass_kg));
      v50 = 1500.0;
    } else {
      // De Marre / Recht-Ipson kinetic AP & FMJ penetration against RHA
      // E_k / d^3 scaling calibrated against 7.62 M993 (~18mm RHA @ 100m) & .50 M2 AP (~22mm RHA @ 100m)
      const double core_bonus = (proj.type == ProjectileType::ArmorPiercingCore) ? 1.45 : 0.62;
      const double d_mm = proj.caliber_m * 1000.0;
      const double pen_mm = core_bonus * 0.0022 * std::pow(ext.kinetic_energy_j, 0.72) / std::pow(d_mm, 1.08);
      pen_rha_m = std::max(0.0, pen_mm * 1e-3);
      if (pen_rha_m > 1e-6 && rha_equiv_los_m > 0.0) {
        v50 = v_imp * std::pow(rha_equiv_los_m / pen_rha_m, 1.0 / 1.44);
      } else {
        v50 = 0.0;
      }
    }
  }

  const bool perforated = !ricochet && (pen_rha_m > rha_equiv_los_m);
  double v_res = 0.0;
  if (perforated) {
    if (proj.type == ProjectileType::HEATShapedCharge) {
      v_res = 4500.0 * std::sqrt(std::max(0.0, 1.0 - rha_equiv_los_m / std::max(1e-5, pen_rha_m)));
    } else {
      // Recht-Ipson residual velocity: v_r = a * sqrt(v^2 - v50^2)
      v_res = 0.92 * std::sqrt(std::max(0.0, v_imp * v_imp - v50 * v50));
    }
  }

  // Mott fragmentation statistics for HE shells or behind-armor spall fragments
  double frag_count = 0.0;
  double mean_frag_kg = 0.0;
  double spall_angle = 0.0;
  if (proj.type == ProjectileType::HighExplosiveFrag && proj.he_filler_mass_kg > 0.0) {
    const double case_mass = std::max(0.1, proj.mass_kg - proj.he_filler_mass_kg);
    // Empirical Mott characteristic fragment mass scale M_k for cast/forged artillery steel
    const double wall_mm = 14.0;
    const double d_in = proj.caliber_m * 39.37;
    const double m_k_kg = 0.00045 * std::pow(wall_mm * 0.03937, 0.8) * std::pow(d_in, 0.5);
    mean_frag_kg = std::max(0.001, m_k_kg);
    frag_count = case_mass / (2.0 * mean_frag_kg);
    spall_angle = 180.0;
  } else if (perforated) {
    spall_angle = (proj.type == ProjectileType::HEATShapedCharge) ? 28.0 : (18.0 + 0.25 * obliq);
    frag_count = std::clamp(12.0 + 1800.0 * total_los_m, 10.0, 260.0);
    mean_frag_kg = 0.004;
  }

  return TerminalBallisticsResult{
      .impact_velocity_m_s = v_imp,
      .impact_energy_j = ext.kinetic_energy_j,
      .obliquity_deg = obliq,
      .line_of_sight_thickness_m = total_los_m,
      .estimated_penetration_rha_m = pen_rha_m,
      .ballistic_limit_v50_m_s = v50,
      .residual_velocity_m_s = v_res,
      .spall_cone_half_angle_deg = spall_angle,
      .expected_fragment_count = frag_count,
      .mott_mean_frag_mass_kg = mean_frag_kg,
      .ricocheted = ricochet,
      .perforated = perforated,
      .ceramic_dwell_active = has_ceramic && !perforated && !ricochet,
  };
}

const ProjectileSpec* seedProjectileCatalog(std::size_t& out_count) noexcept {
  out_count = kSeedProjectiles.size();
  return kSeedProjectiles.data();
}

const ProjectileSpec* findSeedProjectile(std::string_view id) noexcept {
  for (const auto& p : kSeedProjectiles) {
    if (p.id == id) return &p;
  }
  return nullptr;
}

}  // namespace ms
