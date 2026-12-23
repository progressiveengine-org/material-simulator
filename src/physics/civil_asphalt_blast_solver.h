// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <string_view>

namespace ms {

// ============================================================================
// 1. Reinforced Concrete (RC) Slab with Rebar & Concrete Damaged Plasticity
// ============================================================================

struct RcSlabSpec {
  double span_m = 1.80;            // Cantilever overhang or simple span L [m]
  double width_m = 1.00;           // Strip width b [m]
  double thickness_m = 0.18;       // Total slab thickness h [m]
  double cover_m = 0.030;          // Concrete cover to rebar outer surface [m]
  double rebar_diameter_m = 0.012; // Ribbed steel bar diameter d_s [m]
  double rebar_spacing_m = 0.150;  // Center-to-center bar spacing [m]
  double f_ck_pa = 30.0e6;         // Characteristic concrete cylinder strength [Pa]
  double f_ctm_pa = 2.9e6;         // Mean concrete tensile strength [Pa]
  double e_c_pa = 33.0e9;          // Secant concrete modulus E_cm [Pa]
  double f_yk_pa = 500.0e6;        // Rebar yield strength (B500B) [Pa]
  double e_s_pa = 200.0e9;         // Rebar elastic modulus [Pa]
  double surface_load_pa = 5000.0; // Imposed live surface load [Pa]
  bool is_cantilever = true;       // True = balcony cantilever; false = simply supported
};

struct RcSlabResult {
  double applied_moment_nm = 0.0;      // Design/applied bending moment M_ed [N*m]
  double cracking_moment_nm = 0.0;     // First-crack tension moment M_cr [N*m]
  double ultimate_moment_nm = 0.0;     // Reinforced ultimate capacity M_rd [N*m]
  double applied_shear_n = 0.0;        // Applied shear V_ed [N]
  double shear_capacity_n = 0.0;       // EC2 concrete shear capacity V_rdc [N]
  double rebar_area_m2 = 0.0;          // Total tension steel area A_s [m^2]
  double rebar_stress_pa = 0.0;        // Service steel stress sigma_s [Pa]
  double crack_width_mm = 0.0;         // EC2 stabilized flexural crack width w_k [mm]
  double cdp_tension_damage = 0.0;     // Concrete Damaged Plasticity d_t in [0, 0.95]
  double cdp_compression_damage = 0.0; // Concrete Damaged Plasticity d_c in [0, 0.95]
  double safety_factor_flexure = 0.0;
  double safety_factor_shear = 0.0;
  double safety_factor = 0.0;
  bool cracked = false;
  bool ductile_rebar_yield = true;     // True if under-reinforced (ductile warning)
  bool collapsed = false;
};

/// Evaluates a reinforced concrete slab with Eurocode 2 / Concrete Damaged Plasticity
/// sectional equilibrium, rebar yielding, stabilized crack width, and shear capacity.
[[nodiscard]] RcSlabResult evaluateReinforcedConcreteSlab(const RcSlabSpec& spec) noexcept;

// ============================================================================
// 2. Viscoelastic-Viscoplastic Asphalt Pavement Rutting (DriveSim-Ready)
// ============================================================================

struct PronyTerm {
  double modulus_pa = 0.0;   // Branch stiffness E_i [Pa]
  double tau_ref_s = 1.0;    // Relaxation time tau_i at T_ref [s]
};

struct AsphaltPavementSpec {
  double e_inf_pa = 180.0e6;  // Long-term aggregate skeleton modulus [Pa]
  std::array<PronyTerm, 4> prony_terms{{
      {1800.0e6, 0.002},
      {2400.0e6, 0.025},
      {2100.0e6, 0.350},
      {1200.0e6, 8.000},
  }};
  double wlf_c1 = 19.0;               // Williams-Landel-Ferry constant C1 [-]
  double wlf_c2_k = 92.0;             // Williams-Landel-Ferry constant C2 [K]
  double t_ref_k = 293.15;            // Reference temperature (20 C) [K]
  double hma_thickness_m = 0.14;      // Hot-mix asphalt layer thickness [m]
  double subgrade_modulus_pa = 80.0e6;// Subgrade resilient modulus [Pa]
  double tire_contact_radius_m = 0.15;// Circular wheel contact patch radius [m]
  double axle_load_n = 100000.0;      // Full axle vertical load (100 kN = 10 t) [N]
  double vehicle_speed_m_s = 15.0;    // Rolling tire speed v [m/s]
  double pavement_temp_k = 313.15;    // Asphalt operating temperature [K]
  double load_cycles = 100000.0;      // Cumulative heavy axle passes N [-]
};

struct AsphaltRuttingResult {
  double wlf_shift_factor = 1.0;       // a_T shift factor [-]
  double loading_pulse_s = 0.0;        // Contact duration 2*a / v [s]
  double reduced_time_s = 0.0;         // t_red = t_pulse / a_T [s]
  double effective_modulus_pa = 0.0;   // Viscoelastic Prony modulus E(t_red) [Pa]
  double tire_contact_pressure_pa = 0.0;
  double resilient_strain = 0.0;       // Mid-depth vertical elastic strain [-]
  double rut_depth_mm = 0.0;           // Viscoplastic permanent rut depth [mm]
  double fatigue_damage_index = 0.0;   // Cumulative Miner bottom-up fatigue D [-]
  bool rutting_failed = false;         // True if rut_depth_mm >= 12.5 mm (FHWA limit)
  bool fatigue_cracked = false;        // True if fatigue_damage_index >= 1.0
};

/// Evaluates Generalized Maxwell Prony-series viscoelastic asphalt stiffness with WLF
/// temperature-time superposition, MEPDG viscoplastic rut depth, and bottom-up fatigue.
[[nodiscard]] AsphaltRuttingResult evaluateAsphaltPronyRutting(const AsphaltPavementSpec& spec) noexcept;

// ============================================================================
// 3. Shock Equations of State (JWL & Tillotson) + Mott Fragmentation & Blast
// ============================================================================

struct JwlExplosiveSpec {
  std::string_view id;
  std::string_view display_name;
  double rho0_kg_m3;     // Initial unreacted explosive density [kg/m^3]
  double d_cj_m_s;       // Chapman-Jouguet detonation velocity [m/s]
  double p_cj_pa;        // Chapman-Jouguet detonation pressure [Pa]
  double a_pa;           // JWL parameter A [Pa]
  double b_pa;           // JWL parameter B [Pa]
  double r1;             // JWL exponent R1 [-]
  double r2;             // JWL exponent R2 [-]
  double omega;          // Gruneisen coefficient omega [-]
  double e0_j_m3;        // Initial detonation energy per reference volume E0 [J/m^3]
  double gurney_v_m_s;   // Gurney characteristic velocity sqrt(2E) [m/s]
  double tnt_re_factor;  // TNT blast equivalence factor [-]
};

struct TillotsonSpec {
  std::string_view id;
  double rho0_kg_m3;     // Reference solid density [kg/m^3]
  double a;              // Asymptotic Gruneisen parameter a [-]
  double b;              // Low-energy Gruneisen increment b [-]
  double a_bulk_pa;      // Linear bulk modulus A [Pa]
  double b_quad_pa;      // Quadratic compression parameter B [Pa]
  double e0_j_kg;        // Reference specific energy E0 [J/kg]
  double e_s_j_kg;       // Incipient vaporization specific energy E_s [J/kg]
  double e_s_prime_j_kg; // Complete vaporization specific energy E_s' [J/kg]
  double alpha;          // Expanded pressure attenuation alpha [-]
  double beta;           // Expanded stiffness attenuation beta [-]
};

struct HeBlastMottResult {
  double gurney_frag_velocity_m_s = 0.0; // Initial cylindrical casing velocity [m/s]
  double mott_char_mass_kg = 0.0;        // Characteristic Mott fragment mass M_k [kg]
  double total_fragment_count = 0.0;     // Expected fragments N_0 = M / (2*M_k) [-]
  double fragments_above_1g = 0.0;       // Fragments heavier than 1 gram [-]
  double scaled_distance_z = 0.0;        // Hopkinson-Cranz Z = R / W^(1/3) [m/kg^(1/3)]
  double incident_overpressure_pa = 0.0; // Kinney-Graham free-air peak overpressure P_s [Pa]
  double reflected_overpressure_pa = 0.0;// Normal Rankine-Hugoniot reflected P_r [Pa]
};

[[nodiscard]] const JwlExplosiveSpec* seedJwlExplosiveCatalog(std::size_t& out_count) noexcept;
[[nodiscard]] const JwlExplosiveSpec* findJwlExplosive(std::string_view id) noexcept;
[[nodiscard]] const TillotsonSpec* findTillotsonMaterial(std::string_view id) noexcept;

/// Evaluates Jones-Wilkins-Lee (JWL) detonation product pressure P(V, E) [Pa],
/// where `rel_vol_v = rho0 / rho` and `internal_energy_j_m3` is energy per reference volume.
[[nodiscard]] double evaluateJwlPressurePa(
    const JwlExplosiveSpec& spec,
    double rel_vol_v,
    double internal_energy_j_m3) noexcept;

/// Evaluates Tillotson hypervelocity shock/expansion EOS pressure P(rho, E) [Pa]
/// smoothly across compressed solid, mixed liquid-vapor, and hot vaporized regimes.
[[nodiscard]] double evaluateTillotsonPressurePa(
    const TillotsonSpec& spec,
    double density_kg_m3,
    double specific_energy_j_kg) noexcept;

/// Evaluates cylindrical HE warhead Gurney fragment velocity, Mott mass distribution,
/// and Kinney-Graham / Rankine-Hugoniot blast overpressures at standoff `standoff_m`.
[[nodiscard]] HeBlastMottResult evaluateHeBlastAndMott(
    const JwlExplosiveSpec& explosive,
    double charge_mass_kg,
    double casing_mass_kg,
    double shell_caliber_m,
    double wall_thickness_m,
    double standoff_m) noexcept;

}  // namespace ms
