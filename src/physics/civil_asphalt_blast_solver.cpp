// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/civil_asphalt_blast_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "core/invariants.h"

namespace ms {

namespace {

constexpr std::array<JwlExplosiveSpec, 3> kSeedExplosives = {{
    {
        "tnt",
        "Cast TNT (Trinitrotoluene)",
        1630.0, 6930.0, 21.0e9,
        373.77e9, 3.7471e9, 4.15, 0.90, 0.35, 6.0e9,
        2440.0, 1.00,
    },
    {
        "comp_b",
        "Composition B (60% RDX / 40% TNT)",
        1717.0, 7980.0, 29.5e9,
        524.23e9, 7.678e9, 4.20, 1.10, 0.34, 8.5e9,
        2710.0, 1.33,
    },
    {
        "c4",
        "Composition C-4 (91% RDX)",
        1601.0, 8193.0, 28.0e9,
        609.77e9, 12.95e9, 4.50, 1.40, 0.25, 9.0e9,
        2800.0, 1.37,
    },
}};

constexpr std::array<TillotsonSpec, 2> kSeedTillotson = {{
    {
        "al_6061_t6",
        2700.0, 0.50, 1.63, 75.2e9, 65.0e9, 5.0e6, 3.0e6, 15.0e6, 5.0, 5.0,
    },
    {
        "steel_rha_mil_a_12560",
        7850.0, 0.50, 1.50, 127.9e9, 105.0e9, 9.5e6, 2.44e6, 10.2e6, 5.0, 5.0,
    },
}};

}  // namespace

// ============================================================================
// 1. Reinforced Concrete Slab with Rebar & Concrete Damaged Plasticity (CDP)
// ============================================================================

RcSlabResult evaluateReinforcedConcreteSlab(const RcSlabSpec& spec) noexcept {
  RcSlabResult out{};
  const double L = std::max(0.1, spec.span_m);
  const double b = std::max(0.1, spec.width_m);
  const double h = std::max(0.05, spec.thickness_m);
  const double d_bar = std::max(0.004, spec.rebar_diameter_m);
  const double spacing = std::max(0.04, spec.rebar_spacing_m);
  const double cover = std::clamp(spec.cover_m, 0.01, 0.4 * h);
  const double d = std::max(0.02, h - cover - 0.5 * d_bar);

  const double f_ck = std::max(10.0e6, spec.f_ck_pa);
  const double f_ctm = std::max(0.5e6, spec.f_ctm_pa);
  const double e_c = std::max(5.0e9, spec.e_c_pa);
  const double f_yk = std::max(150.0e6, spec.f_yk_pa);
  const double e_s = std::max(50.0e9, spec.e_s_pa);

  // Total steel reinforcement area across strip width b
  const double n_bars = b / spacing;
  const double a_s = n_bars * (0.25 * std::numbers::pi * d_bar * d_bar);
  const double rho_l = a_s / (b * d);
  out.rebar_area_m2 = a_s;

  // Self-weight of reinforced concrete (2500 kg/m^3) + imposed surface load
  const double self_weight_pa = 2500.0 * PhysicalInvariants::kDefaultGravityMS2 * h;
  const double q_line = (std::max(0.0, spec.surface_load_pa) + self_weight_pa) * b;

  out.applied_moment_nm = spec.is_cantilever ? (0.5 * q_line * L * L) : (q_line * L * L / 8.0);
  out.applied_shear_n = spec.is_cantilever ? (q_line * L) : (0.5 * q_line * L);

  // Gross uncracked concrete cracking moment M_cr
  out.cracking_moment_nm = f_ctm * (b * h * h / 6.0);
  out.cracked = out.applied_moment_nm > out.cracking_moment_nm;

  // Eurocode 2 rectangular compression block & balanced strain limit (eps_cu = 0.0035)
  const double eps_cu = 0.0035;
  const double eps_yd = f_yk / e_s;
  const double x_bal = d * (eps_cu / (eps_cu + eps_yd));
  const double x_uncapped = (a_s * f_yk) / (0.80 * b * f_ck);
  const double x_ult = std::min(x_uncapped, x_bal);
  out.ductile_rebar_yield = (x_uncapped <= x_bal);

  const double z_ult = std::max(0.1 * d, d - 0.40 * x_ult);
  if (out.ductile_rebar_yield) {
    out.ultimate_moment_nm = a_s * f_yk * z_ult;
  } else {
    // Over-reinforced concrete compression crushing governs before steel yields
    out.ultimate_moment_nm = 0.80 * b * x_bal * f_ck * (d - 0.40 * x_bal);
  }

  // Cracked-section elastic service analysis & Concrete Damaged Plasticity (CDP) variables
  const double alpha_e = e_s / e_c;
  const double ar = alpha_e * rho_l;
  const double x_cr = d * (-ar + std::sqrt(ar * ar + 2.0 * ar));
  const double z_cr = std::max(0.2 * d, d - x_cr / 3.0);

  double sigma_c_serv = 0.0;
  if (out.cracked) {
    out.rebar_stress_pa = out.applied_moment_nm / std::max(1e-9, a_s * z_cr);
    sigma_c_serv = (2.0 * out.applied_moment_nm) / std::max(1e-9, b * x_cr * z_cr);
    const double crack_ratio = out.applied_moment_nm / std::max(1.0, out.cracking_moment_nm);
    out.cdp_tension_damage = std::clamp(1.0 - std::exp(-1.8 * (crack_ratio - 1.0)), 0.0, 0.95);

    // EC2 7.3.4 stabilized flexural crack width w_k
    const double rho_peff = std::max(0.002, a_s / (b * std::min(2.5 * (h - d), (h - x_cr) / 3.0)));
    const double s_rmax = 3.4 * cover + (0.425 * 0.8 * 0.5 * d_bar) / rho_peff;
    const double eps_sm_cm = std::max(
        0.6 * out.rebar_stress_pa / e_s,
        (out.rebar_stress_pa - (0.4 * f_ctm / rho_peff) * (1.0 + alpha_e * rho_peff)) / e_s);
    out.crack_width_mm = std::max(0.0, 1000.0 * s_rmax * eps_sm_cm);
  } else {
    const double i_gross = b * h * h * h / 12.0;
    out.rebar_stress_pa = alpha_e * out.applied_moment_nm * std::max(0.0, d - 0.5 * h) / i_gross;
    sigma_c_serv = (6.0 * out.applied_moment_nm) / (b * h * h);
    out.cdp_tension_damage = 0.0;
    out.crack_width_mm = 0.0;
  }

  // Concrete compression damage ramps smoothly above 0.4 * f_ck linear elastic threshold
  const double comp_ratio = sigma_c_serv / f_ck;
  if (comp_ratio > 0.4) {
    out.cdp_compression_damage = std::clamp(1.0 - std::exp(-2.2 * (comp_ratio - 0.4)), 0.0, 0.95);
  }

  // Eurocode 2 6.2.2 concrete shear resistance without shear reinforcement V_rdc
  const double k_size = std::min(2.0, 1.0 + std::sqrt(0.20 / d));
  const double f_ck_mpa = f_ck * 1e-6;
  const double v_min_mpa = 0.035 * std::pow(k_size, 1.5) * std::sqrt(f_ck_mpa);
  const double v_main_mpa = 0.12 * k_size * std::cbrt(100.0 * std::min(0.02, rho_l) * f_ck_mpa);
  out.shear_capacity_n = std::max(v_min_mpa, v_main_mpa) * 1.0e6 * b * d;

  out.safety_factor_flexure = out.ultimate_moment_nm / std::max(1.0, out.applied_moment_nm);
  out.safety_factor_shear = out.shear_capacity_n / std::max(1.0, out.applied_shear_n);
  out.safety_factor = std::min(out.safety_factor_flexure, out.safety_factor_shear);
  out.collapsed = (out.safety_factor < 1.0);
  return out;
}

// ============================================================================
// 2. Viscoelastic-Viscoplastic Asphalt Pavement Rutting (Prony + WLF)
// ============================================================================

AsphaltRuttingResult evaluateAsphaltPronyRutting(const AsphaltPavementSpec& spec) noexcept {
  AsphaltRuttingResult out{};

  // Williams-Landel-Ferry (WLF) time-temperature shift factor a_T
  const double dt_k = spec.pavement_temp_k - spec.t_ref_k;
  const double denom = std::max(10.0, spec.wlf_c2_k + dt_k);
  const double log10_at = std::clamp((-spec.wlf_c1 * dt_k) / denom, -5.0, 6.0);
  out.wlf_shift_factor = std::pow(10.0, log10_at);

  const double a_tire = std::max(0.04, spec.tire_contact_radius_m);
  const double speed = std::max(0.5, spec.vehicle_speed_m_s);
  out.loading_pulse_s = (2.0 * a_tire) / speed;
  out.reduced_time_s = out.loading_pulse_s / std::max(1e-12, out.wlf_shift_factor);

  // Evaluate Generalized Maxwell Prony series E(t_red)
  double e_eff = std::max(10.0e6, spec.e_inf_pa);
  for (const auto& term : spec.prony_terms) {
    if (term.modulus_pa > 0.0 && term.tau_ref_s > 0.0) {
      e_eff += term.modulus_pa * std::exp(-out.reduced_time_s / term.tau_ref_s);
    }
  }
  out.effective_modulus_pa = e_eff;

  // Dual wheel half-axle load over circular tire contact footprint
  const double wheel_load_n = 0.5 * std::max(1000.0, spec.axle_load_n);
  const double contact_area = std::numbers::pi * a_tire * a_tire;
  out.tire_contact_pressure_pa = wheel_load_n / contact_area;

  // Boussinesq vertical stress & resilient strain at asphalt mid-depth z = h / 2
  const double h = std::max(0.03, spec.hma_thickness_m);
  const double z = 0.5 * h;
  const double bouss_factor = 1.0 - std::pow(1.0 / (1.0 + (a_tire / z) * (a_tire / z)), 1.5);
  const double sigma_z = out.tire_contact_pressure_pa * bouss_factor;
  out.resilient_strain = sigma_z / e_eff;

  // FHWA MEPDG / Kaloush-Witczak viscoplastic permanent rutting accumulation
  const double temp_c = std::max(5.0, spec.pavement_temp_k - 273.15);
  const double cycles = std::max(1.0, spec.load_cycles);
  const double pressure_amp = 1.0 + 0.35 * (out.tire_contact_pressure_pa / 700.0e3);
  const double eps_p_ratio =
      std::pow(10.0, -3.35412) * std::pow(temp_c, 1.5606) * std::pow(cycles, 0.4791) * pressure_amp * 0.85;
  out.rut_depth_mm = (h * out.resilient_strain * eps_p_ratio) * 1000.0;
  out.rutting_failed = (out.rut_depth_mm >= 12.5);

  // Bottom-up Asphalt Institute tensile fatigue cracking life N_f
  const double e_sub = std::max(10.0e6, spec.subgrade_modulus_pa);
  const double eps_t = std::max(1e-7, (0.65 * sigma_z) / std::max(e_eff, e_sub));
  const double n_f = 0.0796 * std::pow(eps_t, -3.291) * std::pow(e_eff * 1e-6, -0.854);
  out.fatigue_damage_index = cycles / std::max(1.0, n_f);
  out.fatigue_cracked = (out.fatigue_damage_index >= 1.0);
  return out;
}

// ============================================================================
// 3. Shock Equations of State (JWL & Tillotson) + Mott Fragmentation & Blast
// ============================================================================

const JwlExplosiveSpec* seedJwlExplosiveCatalog(std::size_t& out_count) noexcept {
  out_count = kSeedExplosives.size();
  return kSeedExplosives.data();
}

const JwlExplosiveSpec* findJwlExplosive(std::string_view id) noexcept {
  for (const auto& e : kSeedExplosives) {
    if (e.id == id) return &e;
  }
  return nullptr;
}

const TillotsonSpec* findTillotsonMaterial(std::string_view id) noexcept {
  for (const auto& m : kSeedTillotson) {
    if (m.id == id) return &m;
  }
  return nullptr;
}

double evaluateJwlPressurePa(
    const JwlExplosiveSpec& spec,
    double rel_vol_v,
    double internal_energy_j_m3) noexcept {
  const double v = std::max(0.15, rel_vol_v);
  const double e = std::max(0.0, internal_energy_j_m3);
  const double term1 = spec.a_pa * (1.0 - spec.omega / (spec.r1 * v)) * std::exp(-spec.r1 * v);
  const double term2 = spec.b_pa * (1.0 - spec.omega / (spec.r2 * v)) * std::exp(-spec.r2 * v);
  const double term3 = (spec.omega * e) / v;
  return std::max(0.0, term1 + term2 + term3);
}

double evaluateTillotsonPressurePa(
    const TillotsonSpec& spec,
    double density_kg_m3,
    double specific_energy_j_kg) noexcept {
  const double rho = std::max(1e-3, density_kg_m3);
  const double e = std::max(0.0, specific_energy_j_kg);
  const double eta = rho / std::max(1.0, spec.rho0_kg_m3);
  const double mu = eta - 1.0;

  const double e_denom = (e / std::max(1.0, spec.e0_j_kg * eta * eta)) + 1.0;
  const double p_compressed =
      (spec.a + spec.b / e_denom) * rho * e + spec.a_bulk_pa * mu + spec.b_quad_pa * mu * mu;

  if (eta >= 1.0 || e <= spec.e_s_j_kg) {
    return p_compressed;
  }

  const double inv_eta_m1 = (1.0 / eta) - 1.0;
  const double exp_alpha = std::exp(-spec.alpha * inv_eta_m1 * inv_eta_m1);
  const double exp_beta = std::exp(-spec.beta * inv_eta_m1);
  const double p_expanded =
      spec.a * rho * e + ((spec.b * rho * e) / e_denom + spec.a_bulk_pa * mu * exp_beta) * exp_alpha;

  if (e >= spec.e_s_prime_j_kg) {
    return p_expanded;
  }

  const double blend = (e - spec.e_s_j_kg) / std::max(1.0, spec.e_s_prime_j_kg - spec.e_s_j_kg);
  return (1.0 - blend) * p_compressed + blend * p_expanded;
}

HeBlastMottResult evaluateHeBlastAndMott(
    const JwlExplosiveSpec& explosive,
    double charge_mass_kg,
    double casing_mass_kg,
    double shell_caliber_m,
    double wall_thickness_m,
    double standoff_m) noexcept {
  HeBlastMottResult out{};
  const double c_mass = std::max(0.01, charge_mass_kg);
  const double m_case = std::max(0.01, casing_mass_kg);

  // Cylindrical Gurney formula: v_0 = sqrt(2E) / sqrt(M / C + 0.5)
  out.gurney_frag_velocity_m_s = explosive.gurney_v_m_s / std::sqrt((m_case / c_mass) + 0.5);

  // Mott characteristic fragment mass scale M_k and exponential cumulative count N(>m)
  const double d_in = std::max(0.5, shell_caliber_m * 39.3701);
  const double t_in = std::max(0.05, wall_thickness_m * 39.3701);
  out.mott_char_mass_kg = std::max(5e-4, 0.00045 * std::pow(t_in, 0.8) * std::pow(d_in, 0.5));
  out.total_fragment_count = m_case / (2.0 * out.mott_char_mass_kg);
  out.fragments_above_1g = out.total_fragment_count * std::exp(-std::sqrt(0.001 / out.mott_char_mass_kg));

  // Hopkinson-Cranz scaled standoff distance Z = R / W_TNT^(1/3)
  const double w_tnt_kg = c_mass * std::max(0.1, explosive.tnt_re_factor);
  const double r = std::max(0.2, standoff_m);
  const double z = r / std::cbrt(w_tnt_kg);
  out.scaled_distance_z = z;

  // Kinney-Graham (1985) free-air peak incident overpressure P_s [Pa]
  constexpr double kPAtm = PhysicalInvariants::kStandardAtmospherePa;
  const double num = 808.0 * (1.0 + (z / 4.5) * (z / 4.5));
  const double den = std::sqrt(1.0 + (z / 0.048) * (z / 0.048)) *
                     std::sqrt(1.0 + (z / 0.32) * (z / 0.32)) *
                     std::sqrt(1.0 + (z / 1.35) * (z / 1.35));
  const double p_s = kPAtm * (num / std::max(1e-9, den));
  out.incident_overpressure_pa = p_s;

  // Rankine-Hugoniot normal shock reflection on rigid surface (gamma = 1.4 air)
  out.reflected_overpressure_pa = 2.0 * p_s * ((7.0 * kPAtm + 4.0 * p_s) / (7.0 * kPAtm + p_s));
  return out;
}

}  // namespace ms
