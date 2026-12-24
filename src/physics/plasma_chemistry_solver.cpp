// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/plasma_chemistry_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

double hashSigned(int seed) {
  const double s = std::sin(static_cast<double>(seed) * 91.3458) * 47453.5453;
  return (s - std::floor(s)) * 2.0 - 1.0;
}
}  // namespace

PlasmaChemistryMode parsePlasmaChemistryMode(std::string_view name) noexcept {
  if (name == "detonation" || name == "thermite" || name == "DetonationThermochemistry") {
    return PlasmaChemistryMode::DetonationThermochemistry;
  }
  if (name == "galvanic" || name == "electrochemistry" || name == "GalvanicElectrochemistry") {
    return PlasmaChemistryMode::GalvanicElectrochemistry;
  }
  return PlasmaChemistryMode::PlasmaArcLichtenberg;
}

PlasmaChemistrySolver::PlasmaChemistrySolver(const PlasmaChemistryConfig& cfg) : cfg_(cfg) {
  (void)evaluate();
}

void PlasmaChemistrySolver::configure(const PlasmaChemistryConfig& cfg) {
  cfg_ = cfg;
  (void)evaluate();
}

void PlasmaChemistrySolver::growLichtenbergTree3D() {
  branches_.clear();
  const double kv = clampVal(cfg_.voltage_kv, 5.0, 180.0);
  const int max_gen = (kv >= 30.0) ? 5 : 3;
  // Seed top HV electrode puncture at (0, 0.14, 0) growing downward & radially inside PMMA acrylic block
  struct Tip {
    double x, y, z, dx, dy, dz;
    int gen;
  };
  std::vector<Tip> tips;
  tips.push_back({0.0, 0.14, 0.0, 0.0, -1.0, 0.0, 0});

  int rng = 17;
  for (int g = 0; g < max_gen && branches_.size() < 95; ++g) {
    std::vector<Tip> next_tips;
    const double seg_len = 0.052 * std::pow(0.76, static_cast<double>(g));
    const double rad = 0.0065 * std::pow(0.72, static_cast<double>(g));
    for (const auto& t : tips) {
      const int n_split = (g == 0) ? 3 : ((g < 3) ? 2 : 2);
      for (int k = 0; k < n_split; ++k) {
        ++rng;
        const double jx = hashSigned(rng * 3 + k) * 0.85;
        const double jy = -0.55 - 0.35 * std::abs(hashSigned(rng * 5 + k));
        const double jz = hashSigned(rng * 7 + k) * 0.85;
        double vx = t.dx * 0.55 + jx;
        double vy = t.dy * 0.55 + jy;
        double vz = t.dz * 0.55 + jz;
        const double len = std::max(1e-6, std::sqrt(vx * vx + vy * vy + vz * vz));
        vx /= len; vy /= len; vz /= len;

        LichtenbergBranch3D br{};
        br.x0 = t.x; br.y0 = t.y; br.z0 = t.z;
        br.x1 = t.x + vx * seg_len;
        br.y1 = t.y + vy * seg_len;
        br.z1 = t.z + vz * seg_len;
        br.radius = rad;
        br.generation = g;
        branches_.push_back(br);
        if (branches_.size() >= 95) break;
        next_tips.push_back({br.x1, br.y1, br.z1, vx, vy, vz, g + 1});
      }
      if (branches_.size() >= 95) break;
    }
    tips = std::move(next_tips);
  }
}

PlasmaChemistrySummary PlasmaChemistrySolver::evaluate() {
  summary_ = {};

  // 1. Chapman-Jouguet Detonation & Thermite Thermochemistry (Cooper / Dobratz LLNL Explosive Handbook)
  struct EnergeticData {
    double rho;      // kg/m^3
    double q_mj_kg;  // Specific heat of reaction [MJ/kg]
    double gamma_cj; // Polytropic exponent of detonation products
    double t_flame;  // Equilibrium flame/CJ temperature [K]
    bool is_det;
  };
  static constexpr EnergeticData kEnergetics[4] = {
      {1630.0, 4.52, 2.75, 3450.0, true},   // TNT
      {1800.0, 5.78, 2.85, 4280.0, true},   // RDX
      {1890.0, 6.18, 2.92, 4460.0, true},   // HMX
      {4180.0, 3.98, 1.35, 3135.0, false},  // Thermite (Fe2O3 + 2Al -> 2Fe + Al2O3, molten iron!)
  };
  const int eid = std::clamp(cfg_.energetic_preset, 0, 3);
  const auto& en = kEnergetics[eid];
  if (en.is_det) {
    // Exact Chapman-Jouguet hydrodynamic relation: D_CJ = sqrt(2*(gamma^2 - 1)*Q), P_CJ = rho*D^2/(gamma+1)
    const double d_cj = std::sqrt(2.0 * (en.gamma_cj * en.gamma_cj - 1.0) * (en.q_mj_kg * 1.0e6));
    const double p_cj_gpa = (en.rho * d_cj * d_cj / (en.gamma_cj + 1.0)) * 1.0e-9;
    summary_.cj_velocity_m_s = d_cj;
    summary_.cj_pressure_gpa = p_cj_gpa;
  } else {
    summary_.cj_velocity_m_s = 12.0;  // Deflagrating thermite burn wave
    summary_.cj_pressure_gpa = 0.0002;
  }
  summary_.flame_temp_k = en.t_flame;
  summary_.reaction_energy_mj_kg = en.q_mj_kg;

  // 2. Butler-Volmer Galvanic Bimetallic Corrosion (AISI 4340 Steel Bolt in Al 6061-T6 Block)
  // Standard potentials vs SHE: Al (-1.66 V, passive in neutral water ~ -0.78 V), Steel (-0.44 V)
  const double sal = clampVal(cfg_.salinity_mol_l, 0.01, 3.0);
  const double e_al = -0.82 - 0.04 * std::log10(sal / 0.6);
  const double e_fe = -0.44;
  // Mixed potential E_corr between Al anode and Steel cathode (Tafel slope b ~ 0.12 V/dec)
  const double e_corr = 0.62 * e_al + 0.38 * e_fe;
  const double eta_a = std::max(0.02, e_corr - e_al);
  const double i0_ma_cm2 = 0.012 * std::sqrt(sal / 0.6);
  const double i_galv_ma_cm2 = clampVal(i0_ma_cm2 * std::exp(eta_a / 0.052), 0.005, 12.0);
  // Faraday's law corrosion rate for Al (M = 26.98 g/mol, z = 3, rho = 2.70 g/cm^3):
  //   CR [mm/yr] = 3.27 * i_corr [mA/cm^2] * (M / z) / rho
  const double cr_al_mm_yr = 3.27 * i_galv_ma_cm2 * (26.98 / 3.0) / 2.70;

  // Faraday electroplating thickness (Nickel: M = 58.69, z = 2, rho = 8.91 g/cm^3, efficiency = 96%)
  const double j_ma_cm2 = clampVal(cfg_.plating_current_a_dm2 * 10.0, 1.0, 200.0);
  const double t_s = clampVal(cfg_.exposure_hours, 0.1, 8760.0) * 3600.0;
  // delta [cm] = (J [A/cm^2] * t * M) / (z * F * rho)
  const double plate_um = 0.96 * ((j_ma_cm2 * 1.0e-3) * t_s * 58.69) / (2.0 * 96485.33 * 8.91) * 1.0e4;

  summary_.galvanic_potential_v = e_corr;
  summary_.galvanic_current_ma_cm2 = i_galv_ma_cm2;
  summary_.anode_loss_mm_yr = cr_al_mm_yr;
  summary_.plating_thick_um = clampVal(plate_um, 0.1, 5000.0);

  // 3. TIG Welding Plasma Arc (Saha Argon ionization) & 3D Dielectric Breakdown Lichtenberg Tree
  const double I_arc = clampVal(cfg_.arc_current_a, 20.0, 500.0);
  const double T_arc = clampVal(7800.0 + 36.0 * I_arc, 8000.0, 22000.0);
  // Argon first ionization energy E_i = 15.76 eV -> Saha ionization fraction proxy
  const double saha_ratio = 2.4e4 * std::pow(T_arc / 10000.0, 2.5) * std::exp(-182880.0 / T_arc);
  const double alpha_ion = std::sqrt(saha_ratio / (1.0 + saha_ratio)) * 100.0;
  const double weld_pen_mm = clampVal(0.028 * I_arc * std::sqrt(1.0 + 0.01 * alpha_ion), 0.8, 16.0);

  growLichtenbergTree3D();
  summary_.plasma_core_temp_k = T_arc;
  summary_.saha_ionization_pct = clampVal(alpha_ion, 0.1, 99.8);
  summary_.weld_penetration_mm = weld_pen_mm;
  summary_.lichtenberg_branches = static_cast<int>(branches_.size());
  summary_.fractal_dimension = 1.68 + 0.002 * std::min(100.0, cfg_.voltage_kv);
  summary_.breakdown_triggered = (cfg_.voltage_kv >= 22.0);
  return summary_;
}

}  // namespace ms
