// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/bending_crack_forecast.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace ms {

namespace {

double computeGriffithStress(const MaterialSpec& mat, double flaw_m) noexcept {
  if (!mat.validateInvariants() || flaw_m <= 0.0) {
    return mat.ultimate_tensile_pa;
  }
  // Plane-strain Mode-I fracture toughness: K_Ic = sqrt(E * G_c / (1 - nu^2))
  // Edge-crack geometry factor Y = 1.12 -> sigma_c = K_Ic / (Y * sqrt(pi * a))
  const double e_prime = mat.youngs_modulus_pa / (1.0 - mat.poissons_ratio * mat.poissons_ratio);
  const double k_ic = std::sqrt(e_prime * mat.fracture_energy_j_m2);
  const double sigma_g = k_ic / (1.12 * std::sqrt(std::numbers::pi * flaw_m));
  return std::min(sigma_g, mat.ultimate_tensile_pa);
}

double computeEulerBuckling(const MaterialSpec& mat, const RectangularBeamSpec& beam) noexcept {
  const double I = (beam.width_m * beam.thickness_m * beam.thickness_m * beam.thickness_m) / 12.0;
  return (std::numbers::pi * std::numbers::pi * mat.youngs_modulus_pa * I) / (beam.span_m * beam.span_m);
}

}  // namespace

BendingCrackForecast forecastThreePointBending(
    const MaterialSpec& mat,
    const RectangularBeamSpec& beam,
    double force_n,
    double initial_flaw_m) noexcept {
  const double L = std::max(1e-6, beam.span_m);
  const double b = std::max(1e-6, beam.width_m);
  const double h = std::max(1e-6, beam.thickness_m);
  const double ks = (beam.shear_factor > 0.0) ? beam.shear_factor : (5.0 / 6.0);
  const double F = std::max(0.0, force_n);

  const double A = b * h;
  const double I = (b * h * h * h) / 12.0;
  const double G = mat.shearModulusPa();

  // Euler-Bernoulli bending deflection + Timoshenko transverse shear deflection
  const double w_bend = (F * L * L * L) / (48.0 * mat.youngs_modulus_pa * I);
  const double w_shear = (F * L) / (4.0 * ks * G * A);
  const double max_w = w_bend + w_shear;

  // M_max = F * L / 4 -> sigma_max = M_max * (h/2) / I = 3 F L / (2 b h^2)
  const double sigma_max = (1.5 * F * L) / (b * h * h);
  const double tau_max = 1.5 * (0.5 * F) / A;

  const double griffith_sigma = computeGriffithStress(mat, initial_flaw_m);
  const double sf_yield = (sigma_max > 0.0) ? (mat.yield_strength_pa / sigma_max) : std::numeric_limits<double>::infinity();
  const double sf_crack = (sigma_max > 0.0) ? (griffith_sigma / sigma_max) : std::numeric_limits<double>::infinity();
  const double crack_risk = (griffith_sigma > 0.0) ? (sigma_max / griffith_sigma) : 0.0;

  return BendingCrackForecast{
      .max_deflection_m = max_w,
      .max_bending_stress_pa = sigma_max,
      .max_shear_stress_pa = tau_max,
      .safety_factor_yield = sf_yield,
      .safety_factor_crack = sf_crack,
      .crack_risk_index = crack_risk,
      .euler_buckling_load_n = computeEulerBuckling(mat, beam),
      .griffith_critical_stress_pa = griffith_sigma,
      .crack_predicted = (crack_risk >= 1.0),
  };
}

BendingCrackForecast forecastCantileverSlab(
    const MaterialSpec& mat,
    const RectangularBeamSpec& slab,
    double surface_pressure_pa,
    bool include_self_weight,
    double initial_flaw_m) noexcept {
  const double L = std::max(1e-6, slab.span_m);
  const double b = std::max(1e-6, slab.width_m);
  const double h = std::max(1e-6, slab.thickness_m);
  const double ks = (slab.shear_factor > 0.0) ? slab.shear_factor : (5.0 / 6.0);

  const double self_p = include_self_weight ? (mat.density_kg_m3 * PhysicalInvariants::kDefaultGravityMS2 * h) : 0.0;
  const double total_p = std::max(0.0, surface_pressure_pa + self_p);
  const double q = total_p * b;  // line load [N/m]

  const double A = b * h;
  const double I = (b * h * h * h) / 12.0;
  const double G = mat.shearModulusPa();

  // Cantilever uniform load: w_tip = q L^4 / (8 E I) + q L^2 / (2 ks G A)
  const double w_bend = (q * L * L * L * L) / (8.0 * mat.youngs_modulus_pa * I);
  const double w_shear = (q * L * L) / (2.0 * ks * G * A);
  const double max_w = w_bend + w_shear;

  // Root bending moment M_root = q L^2 / 2 -> sigma_max = 3 q L^2 / (b h^2)
  const double sigma_max = (3.0 * q * L * L) / (b * h * h);
  const double tau_max = 1.5 * (q * L) / A;

  const double griffith_sigma = computeGriffithStress(mat, initial_flaw_m);
  const double sf_yield = (sigma_max > 0.0) ? (mat.yield_strength_pa / sigma_max) : std::numeric_limits<double>::infinity();
  const double sf_crack = (sigma_max > 0.0) ? (griffith_sigma / sigma_max) : std::numeric_limits<double>::infinity();
  const double crack_risk = (griffith_sigma > 0.0) ? (sigma_max / griffith_sigma) : 0.0;

  return BendingCrackForecast{
      .max_deflection_m = max_w,
      .max_bending_stress_pa = sigma_max,
      .max_shear_stress_pa = tau_max,
      .safety_factor_yield = sf_yield,
      .safety_factor_crack = sf_crack,
      .crack_risk_index = crack_risk,
      .euler_buckling_load_n = computeEulerBuckling(mat, slab),
      .griffith_critical_stress_pa = griffith_sigma,
      .crack_predicted = (crack_risk >= 1.0),
  };
}

double vacuumTableMaxHoldingShearN(double area_m2, double delta_p_pa, double mu_static) noexcept {
  if (area_m2 <= 0.0 || delta_p_pa <= 0.0 || mu_static <= 0.0) {
    return 0.0;
  }
  const double clamped_dp = std::min(delta_p_pa, 101325.0);
  return area_m2 * clamped_dp * mu_static;
}

}  // namespace ms
