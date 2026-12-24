// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/metal_tube_shell_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

inline void hsvStressColor(double stress01, double damage01, std::uint32_t base_hex,
                           float& r, float& g, float& b) noexcept {
  const double br = static_cast<double>((base_hex >> 16) & 0xffu) / 255.0;
  const double bg = static_cast<double>((base_hex >> 8) & 0xffu) / 255.0;
  const double bb = static_cast<double>(base_hex & 0xffu) / 255.0;
  const double s = std::clamp(stress01, 0.0, 1.0);
  const double d = std::clamp(damage01, 0.0, 1.0);
  // Metallic alloy base blending smoothly into amber/orange plastic yield and incandescent red/yellow tear crest
  double hr = br, hg = bg, hb = bb;
  if (s < 0.35) {
    const double u = s / 0.35;
    hr = br * (1.0 - 0.15 * u) + 0.18 * u;
    hg = bg * (1.0 - 0.10 * u) + 0.56 * u;
    hb = bb * (1.0 - 0.15 * u) + 0.92 * u;
  } else if (s < 0.72) {
    const double u = (s - 0.35) / 0.37;
    hr = 0.25 + 0.72 * u;
    hg = 0.65 + 0.22 * u - 0.25 * u * u;
    hb = 0.85 * (1.0 - u) + 0.12 * u;
  } else {
    const double u = (s - 0.72) / 0.28;
    hr = 0.97 + 0.03 * u;
    hg = 0.62 * (1.0 - u) + 0.14 * u;
    hb = 0.12 * (1.0 - u) + 0.04 * u;
  }
  // Highlight torn lip with hot plastic work glow
  if (d > 0.75) {
    const double g0 = (d - 0.75) / 0.25;
    hr = std::min(1.0, hr + 0.25 * g0);
    hg = std::min(1.0, hg + 0.38 * g0);
    hb = std::min(1.0, hb + 0.10 * g0);
  }
  r = static_cast<float>(std::clamp(hr, 0.0, 1.0));
  g = static_cast<float>(std::clamp(hg, 0.0, 1.0));
  b = static_cast<float>(std::clamp(hb, 0.0, 1.0));
}
}  // namespace

TubeLoadingMode parseTubeLoadingMode(std::string_view name) noexcept {
  if (name == "torsion_twist" || name == "torsion") return TubeLoadingMode::TorsionDonnellHelicalTwist;
  if (name == "combined_bend_twist" || name == "combined") return TubeLoadingMode::CombinedBendTwistAxial;
  if (name == "axial_crush" || name == "crush") return TubeLoadingMode::AxialCrushConcertinaDiamond;
  if (name == "lateral_dent" || name == "dent") return TubeLoadingMode::TransverseDentImpact;
  if (name == "hydro_pressure_bend" || name == "hydro") return TubeLoadingMode::PressurizedHydroBend;
  if (name == "ductile_tear_snap" || name == "tear" || name == "snap") return TubeLoadingMode::CompleteDuctileTearSnap;
  return TubeLoadingMode::PureBendingBrazierKink;
}

TubeCrossSection parseTubeCrossSection(std::string_view name) noexcept {
  if (name == "square_shs" || name == "square" || name == "shs") return TubeCrossSection::SquareHollowShs;
  if (name == "octagonal_tapered" || name == "octagonal" || name == "mast") return TubeCrossSection::OctagonalTaperedMast;
  return TubeCrossSection::CircularTube;
}

TubeAlloyPreset parseTubeAlloyPreset(std::string_view name) noexcept {
  if (name == "s355") return TubeAlloyPreset::SteelS355Struct;
  if (name == "4130_chromoly" || name == "chromoly") return TubeAlloyPreset::Steel4130Chromoly;
  if (name == "al_6061_t6" || name == "aluminum") return TubeAlloyPreset::Al6061T6;
  if (name == "copper" || name == "cu") return TubeAlloyPreset::CopperCuDhp;
  if (name == "ti_grade9" || name == "titanium") return TubeAlloyPreset::TitaniumGrade9;
  if (name == "ss_304l" || name == "stainless") return TubeAlloyPreset::Stainless304L;
  if (name == "brass") return TubeAlloyPreset::BrassC260;
  return TubeAlloyPreset::SteelS235Galv;
}

TubeAlloyProps tubeAlloyProps(TubeAlloyPreset preset) noexcept {
  switch (preset) {
    case TubeAlloyPreset::SteelS355Struct:
      return {"s355", "S355JR Structural Steel", 210.0, 0.30, 355.0, 510.0, 7850.0, 0.28, 0.18, 0x7c8794u};
    case TubeAlloyPreset::Steel4130Chromoly:
      return {"4130_chromoly", "4130 Chromoly Roll-Cage", 205.0, 0.29, 460.0, 670.0, 7850.0, 0.24, 0.16, 0x627286u};
    case TubeAlloyPreset::Al6061T6:
      return {"al_6061_t6", "Al 6061-T6 Extruded Tube", 69.0, 0.33, 276.0, 310.0, 2700.0, 0.15, 0.10, 0xc2ccd6u};
    case TubeAlloyPreset::CopperCuDhp:
      return {"copper", "Copper Cu-DHP Plumbing", 117.0, 0.34, 140.0, 250.0, 8960.0, 0.45, 0.28, 0xc87448u};
    case TubeAlloyPreset::TitaniumGrade9:
      return {"ti_grade9", "Ti-3Al-2.5V Grade 9", 105.0, 0.34, 585.0, 690.0, 4480.0, 0.18, 0.12, 0x8b95a5u};
    case TubeAlloyPreset::Stainless304L:
      return {"ss_304l", "Stainless 304L Exhaust", 193.0, 0.29, 215.0, 520.0, 7930.0, 0.48, 0.32, 0xb8c4ceu};
    case TubeAlloyPreset::BrassC260:
      return {"brass", "Cartridge Brass C260", 110.0, 0.34, 160.0, 340.0, 8530.0, 0.42, 0.26, 0xc9a84cu};
    case TubeAlloyPreset::SteelS235Galv:
    default:
      return {"s235_galv", "S235 Galvanized Steel", 210.0, 0.30, 235.0, 380.0, 7850.0, 0.34, 0.21, 0x9aa4aeu};
  }
}

double MetalTubeShell3DSolver::analyticalBrazierCriticalMomentKnm(double E_gpa, double nu, double D_mm, double t_mm) noexcept {
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  const double R = std::max(t, 0.5 * (D_mm * 1e-3 - t));
  const double E = E_gpa * 1e9;
  const double m_nm = (2.0 * std::sqrt(2.0) / 9.0) * (kPi * E * R * t * t) / std::sqrt(std::max(0.1, 1.0 - nu * nu));
  return m_nm * 1e-3;
}

double MetalTubeShell3DSolver::analyticalPlasticMomentKnm(double sy_mpa, double D_mm, double t_mm) noexcept {
  const double Do = std::max(4.0e-3, D_mm * 1e-3);
  const double t = std::clamp(t_mm * 1e-3, 0.2e-3, 0.45 * Do);
  const double Di = Do - 2.0 * t;
  // Exact plastic section modulus Z_p = (Do^3 - Di^3) / 6
  const double zp = (Do * Do * Do - Di * Di * Di) / 6.0;
  return (sy_mpa * 1e6 * zp) * 1e-3;
}

double MetalTubeShell3DSolver::analyticalDonnellTorsionTauMpa(double E_gpa, double nu, double D_mm, double t_mm, double L_m) noexcept {
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  const double R = std::max(t, 0.5 * (D_mm * 1e-3 - t));
  const double L = std::max(0.1, L_m);
  const double E_mpa = E_gpa * 1e3;
  // Donnell (1933) intermediate-length simply supported circular shell torsional buckling stress
  const double tau_cr = (0.747 * E_mpa / std::pow(std::max(0.1, 1.0 - nu * nu), 0.625))
                        * std::pow(t / R, 1.25) * std::sqrt(R / L);
  return tau_cr;
}

double MetalTubeShell3DSolver::analyticalPlasticTorqueKnm(double sy_mpa, double D_mm, double t_mm) noexcept {
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  const double R = std::max(t, 0.5 * (D_mm * 1e-3 - t));
  const double tau_y = (sy_mpa * 1e6) / std::sqrt(3.0);
  // Thin-walled closed tube plastic torque T_p = 2 * pi * R^2 * t * tau_y
  return (2.0 * kPi * R * R * t * tau_y) * 1e-3;
}

double MetalTubeShell3DSolver::analyticalAlexanderCrushForceKn(double sy_mpa, double D_mm, double t_mm) noexcept {
  const double D = std::max(4.0e-3, D_mm * 1e-3);
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  // Alexander (1960) classical axisymmetric concertina mean crush load P_m = 6.0 * sigma_0 * t * sqrt(D * t)
  return (6.0 * (sy_mpa * 1e6) * t * std::sqrt(D * t)) * 1e-3;
}

double MetalTubeShell3DSolver::analyticalAlexanderHalfWaveMm(double D_mm, double t_mm) noexcept {
  const double t = std::max(0.2, t_mm);
  const double R = std::max(t, 0.5 * (D_mm - t));
  // Alexander (1960) plastic hinge half-wavelength H = 1.905 * sqrt(R * t)
  return 1.905 * std::sqrt(R * t);
}

double MetalTubeShell3DSolver::analyticalWierzbickiDentForceKn(double sy_mpa, double D_mm, double t_mm, double dent_mm) noexcept {
  const double D = std::max(4.0e-3, D_mm * 1e-3);
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  const double R = 0.5 * (D - t);
  const double delta = std::max(0.0, dent_mm * 1e-3);
  const double m0 = 0.25 * (sy_mpa * 1e6) * t * t;
  // Wierzbicki & Suh (1988) lateral wedge indentation resistance of a thin-walled tube
  const double p_n = 16.0 * m0 * std::sqrt((kPi / 3.0) * (delta / std::max(1e-4, R))) * (1.0 + 0.45 * delta / D);
  return p_n * 1e-3;
}

double MetalTubeShell3DSolver::analyticalVacuumCollapseMpa(double E_gpa, double nu, double D_mm, double t_mm) noexcept {
  const double t = std::max(0.2e-3, t_mm * 1e-3);
  const double R = std::max(t, 0.5 * (D_mm * 1e-3 - t));
  const double E_mpa = E_gpa * 1e3;
  // Timoshenko long thin-walled tube external pressure elastic collapse P_cr = E/(4*(1-nu^2)) * (t/R)^3
  return (E_mpa / (4.0 * std::max(0.1, 1.0 - nu * nu))) * std::pow(t / R, 3.0);
}

MetalTubeShell3DSolver::MetalTubeShell3DSolver(const MetalTubeConfig& cfg) : cfg_(cfg) {
  reset();
}

void MetalTubeShell3DSolver::setConfig(const MetalTubeConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void MetalTubeShell3DSolver::reset() {
  time_s_ = 0.0;
  progress_01_ = 0.0;
  recomputeState(0.0);
}

MetalTubeSummary MetalTubeShell3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 2.0);
  time_s_ += dt;
  // Smooth monotonic ramp up to full configured load over ~1.4 seconds
  progress_01_ = std::min(1.0, time_s_ / 1.40);
  recomputeState(progress_01_);
  return summary_;
}

void MetalTubeShell3DSolver::recomputeState(double progress_01) {
  const TubeAlloyProps mat = tubeAlloyProps(cfg_.alloy);
  const double D_mm = std::clamp(cfg_.outer_diameter_mm, 25.0, 220.0);
  const double t_raw = std::clamp(cfg_.wall_thickness_mm, 0.8, 12.0);
  const double corr = std::clamp(cfg_.corrosion_loss_01, 0.0, 0.65);
  const double t_mm = std::max(0.45, t_raw * (1.0 - corr));
  const double L_m = std::clamp(cfg_.length_m, 0.60, 7.20);
  const double D_m = D_mm * 1e-3;
  const double t_m = t_mm * 1e-3;
  const double R_m = 0.5 * (D_m - t_m);
  const double d_over_t = D_mm / t_mm;
  const double load = std::clamp(cfg_.load_intensity_01, 0.05, 1.60) * std::clamp(progress_01, 0.0, 1.0);
  const double twist_mix = std::clamp(cfg_.twist_ratio, 0.0, 1.5);
  const double sec_k = (cfg_.section == TubeCrossSection::SquareHollowShs) ? 1.18
                     : (cfg_.section == TubeCrossSection::OctagonalTaperedMast ? 1.05 : 1.0);

  // Analytical characteristic capacities
  const double m_brazier = analyticalBrazierCriticalMomentKnm(mat.youngs_gpa, mat.poisson, D_mm, t_mm) * sec_k;
  const double m_plastic = analyticalPlasticMomentKnm(mat.yield_mpa, D_mm, t_mm) * sec_k;
  const double tau_donnell = analyticalDonnellTorsionTauMpa(mat.youngs_gpa, mat.poisson, D_mm, t_mm, L_m);
  const double t_plastic = analyticalPlasticTorqueKnm(mat.yield_mpa, D_mm, t_mm) * sec_k;
  const double p_alex = analyticalAlexanderCrushForceKn(mat.yield_mpa, D_mm, t_mm) * sec_k;
  const double p_vac_cr = analyticalVacuumCollapseMpa(mat.youngs_gpa, mat.poisson, D_mm, t_mm);

  // Internal pressure effect on Brazier ovalization (hydroforming stiffens; vacuum weakens)
  const double p_int = std::clamp(cfg_.internal_pressure_mpa, -10.0, 40.0);
  double press_stab = 1.0;
  if (cfg_.mode == TubeLoadingMode::PressurizedHydroBend || std::abs(p_int) > 1e-4) {
    if (p_int >= 0.0) {
      press_stab = 1.0 + 0.045 * p_int * std::clamp(d_over_t / 30.0, 0.4, 3.0);
    } else {
      const double vac_ratio = std::clamp((-p_int) / std::max(0.05, p_vac_cr), 0.0, 0.92);
      press_stab = std::max(0.18, 1.0 - 0.82 * vac_ratio);
    }
  }

  const double m_eff_cap = std::min(m_plastic, m_brazier * press_stab * 0.92);
  const double tau_y = mat.yield_mpa / std::sqrt(3.0);
  const double t_buck_knm = t_plastic * std::min(1.0, tau_donnell / std::max(1.0, tau_y));

  // Mode-driven deformation kinematics
  double bend_deg = 0.0;
  double twist_deg = 0.0;
  double dent_mm = 0.0;
  double crush_mm = 0.0;
  double oval_01 = 0.0;
  double wrinkle_m = 0.0;
  double m_peak = 0.0;
  double m_res = 0.0;
  double t_peak = 0.0;
  double vm_mpa = 0.0;
  double eps_p = 0.0;
  double damage_01 = 0.0;
  double energy_kj = 0.0;
  int lobes = 0;
  bool kinked = false;
  bool torn = false;
  std::string bmode = "ELASTIC";

  const double slenderness_fac = std::clamp((d_over_t - 10.0) / 35.0, 0.15, 2.2);

  switch (cfg_.mode) {
    case TubeLoadingMode::PureBendingBrazierKink: {
      bend_deg = 78.0 * load;
      const double bend_rad = bend_deg * kPi / 180.0;
      const double kappa = bend_rad / std::max(0.35, L_m);
      const double kappa_cr = (std::sqrt(2.0) / 3.0) * (t_m / (R_m * R_m * std::sqrt(1.0 - mat.poisson * mat.poisson))) * press_stab;
      const double kr = kappa / std::max(1e-4, kappa_cr);
      oval_01 = std::clamp(0.09 * kr * kr * slenderness_fac, 0.0, 0.64);
      kinked = (kr > 0.72) || (oval_01 > 0.16);
      wrinkle_m = kinked ? (R_m * 0.22 * std::clamp((kr - 0.60) * slenderness_fac, 0.0, 1.3)) : 0.0;
      m_peak = m_eff_cap * std::min(1.05, 0.92 * std::tanh(1.6 * kr) + 0.12 * std::min(1.0, kr));
      m_res = kinked ? m_peak * std::max(0.28, 1.0 - 0.62 * oval_01) : m_peak;
      eps_p = std::max(0.0, 0.42 * bend_rad * (R_m / std::max(0.08, 0.24 * L_m)) * (1.0 + 1.8 * oval_01) - 0.002);
      vm_mpa = std::min(mat.uts_mpa * 1.12, mat.yield_mpa * (0.25 + 0.75 * std::min(1.0, kr)) + (mat.uts_mpa - mat.yield_mpa) * std::pow(std::min(1.0, eps_p / mat.fracture_strain), mat.hardening_n));
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain), 0.0, 1.25);
      torn = (damage_01 >= 1.0);
      energy_kj = 0.5 * (m_peak + m_res) * bend_rad;
      lobes = kinked ? 2 : 0;
      bmode = torn ? "BRAZIER_KINK_TEAR" : (kinked ? "BRAZIER_LOCAL_KINK" : "ELASTIC_OVALIZATION");
      break;
    }
    case TubeLoadingMode::TorsionDonnellHelicalTwist: {
      twist_deg = 125.0 * load;
      const double phi = twist_deg * kPi / 180.0;
      const double gamma = (R_m * phi) / std::max(0.35, L_m);
      const double G_mpa = (mat.youngs_gpa * 1e3) / (2.0 * (1.0 + mat.poisson));
      const double tau_el = G_mpa * gamma;
      const double tr = tau_el / std::max(5.0, std::min(tau_donnell, tau_y));
      kinked = (tr > 0.92);
      lobes = std::clamp(static_cast<int>(std::round(2.3 * std::pow(d_over_t * 0.5, 0.25))), 3, 7);
      wrinkle_m = kinked ? (R_m * 0.20 * std::clamp((tr - 0.85) * 0.75, 0.0, 1.2)) : 0.0;
      oval_01 = std::clamp(0.18 * (tr - 0.85), 0.0, 0.32);
      t_peak = std::min(t_plastic, t_buck_knm * 1.08) * std::min(1.0, std::tanh(1.4 * tr));
      m_peak = 0.0;
      m_res = 0.0;
      eps_p = std::max(0.0, (gamma / std::sqrt(3.0)) * (1.0 + 1.4 * std::max(0.0, tr - 0.9)) - 0.002);
      vm_mpa = std::min(mat.uts_mpa * 1.08, std::sqrt(3.0) * std::min(tau_y * 1.35, tau_el));
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain * 0.88), 0.0, 1.25);
      torn = (damage_01 >= 1.0);
      energy_kj = t_peak * phi * 0.72;
      bmode = torn ? "HELICAL_45DEG_TEAR" : (kinked ? "DONNELL_HELICAL_BUCKLE" : "ST_VENANT_TORSION");
      break;
    }
    case TubeLoadingMode::CombinedBendTwistAxial: {
      bend_deg = 64.0 * load;
      twist_deg = 85.0 * load * std::clamp(twist_mix + 0.35, 0.3, 1.5);
      crush_mm = 110.0 * load;
      const double bend_rad = bend_deg * kPi / 180.0;
      const double phi = twist_deg * kPi / 180.0;
      const double m_rat = std::min(1.2, bend_rad * 1.35);
      const double t_rat = std::min(1.2, phi * 0.75);
      const double n_rat = std::min(0.65, (crush_mm * 1e-3) / (0.28 * L_m));
      const double interact = std::sqrt(m_rat * m_rat + t_rat * t_rat + n_rat * n_rat);
      oval_01 = std::clamp(0.24 * interact * slenderness_fac, 0.0, 0.62);
      kinked = (interact > 0.75);
      lobes = std::clamp(static_cast<int>(std::round(2.0 * std::pow(d_over_t * 0.5, 0.25))), 3, 6);
      wrinkle_m = kinked ? (R_m * 0.26 * std::clamp(interact - 0.65, 0.0, 1.2)) : 0.0;
      m_peak = m_eff_cap * std::min(1.0, m_rat / std::max(1.0, interact));
      m_res = m_peak * std::max(0.25, 1.0 - 0.65 * oval_01);
      t_peak = std::min(t_plastic, t_buck_knm * 1.05) * std::min(1.0, t_rat / std::max(1.0, interact));
      eps_p = std::max(0.0, 0.30 * interact * (1.0 + oval_01) - 0.002);
      vm_mpa = std::min(mat.uts_mpa * 1.15, mat.yield_mpa * std::min(1.0, interact) + (mat.uts_mpa - mat.yield_mpa) * std::min(1.0, eps_p / mat.fracture_strain));
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain * 0.90), 0.0, 1.30);
      torn = (damage_01 >= 1.0);
      energy_kj = 0.5 * (m_peak + m_res) * bend_rad + 0.65 * t_peak * phi + p_alex * (crush_mm * 1e-3) * 0.35;
      bmode = torn ? "COMBINED_HELICAL_SNAP" : (kinked ? "COUPLED_MTN_HELICAL_KINK" : "COUPLED_YIELD");
      break;
    }
    case TubeLoadingMode::AxialCrushConcertinaDiamond: {
      const double max_stroke = 0.52 * L_m * 1e3;
      crush_mm = max_stroke * std::min(1.0, load * 0.92);
      const double h_wave_mm = analyticalAlexanderHalfWaveMm(D_mm, t_mm);
      const int n_folds = std::max(1, static_cast<int>(std::floor(crush_mm / std::max(8.0, 1.7 * h_wave_mm))));
      const bool diamond = (d_over_t >= 32.0);
      lobes = diamond ? (d_over_t >= 55.0 ? 4 : 3) : 0;
      kinked = (crush_mm > 0.45 * h_wave_mm);
      wrinkle_m = kinked ? (R_m * (diamond ? 0.30 : 0.34) * std::min(1.0, load * 1.25)) : 0.0;
      oval_01 = diamond ? std::clamp(0.18 * load, 0.0, 0.25) : 0.0;
      m_peak = 0.0;
      m_res = 0.0;
      eps_p = std::clamp(0.55 * (crush_mm / std::max(100.0, L_m * 1e3)) * (1.0 + 0.08 * n_folds), 0.0, 0.72);
      vm_mpa = std::min(mat.uts_mpa * 1.10, mat.yield_mpa + (mat.uts_mpa - mat.yield_mpa) * std::min(1.0, eps_p / mat.fracture_strain));
      damage_01 = std::clamp(eps_p / std::max(0.12, mat.fracture_strain * 1.35), 0.0, 0.98);
      torn = false;  // Progressive folding absorbs crash energy without snapping
      energy_kj = p_alex * (crush_mm * 1e-3) * (diamond ? 0.86 : 1.0);
      bmode = diamond ? "DIAMOND_POLYGONAL_LOBES" : "ALEXANDER_CONCERTINA_RINGS";
      break;
    }
    case TubeLoadingMode::TransverseDentImpact: {
      dent_mm = std::clamp(D_mm * 0.58 * load, 0.0, D_mm * 0.72);
      const double dent_rat = dent_mm / D_mm;
      const double res_fac = std::max(0.18, 1.0 - 1.35 * std::pow(dent_rat, 0.85));
      bend_deg = 52.0 * std::pow(std::min(1.3, load), 1.25);
      oval_01 = std::clamp(0.85 * dent_rat, 0.0, 0.68);
      kinked = (dent_rat > 0.12);
      wrinkle_m = R_m * 0.24 * dent_rat;
      m_peak = m_plastic * res_fac;
      m_res = m_peak * std::max(0.25, 1.0 - 0.55 * dent_rat);
      eps_p = std::clamp(0.62 * dent_rat + 0.18 * (bend_deg * kPi / 180.0), 0.0, 0.90);
      vm_mpa = std::min(mat.uts_mpa * 1.12, mat.yield_mpa + (mat.uts_mpa - mat.yield_mpa) * std::min(1.0, eps_p / mat.fracture_strain));
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain * 1.05), 0.0, 1.20);
      torn = (damage_01 >= 1.0);
      const double p_dent = analyticalWierzbickiDentForceKn(mat.yield_mpa, D_mm, t_mm, dent_mm);
      energy_kj = 0.65 * p_dent * (dent_mm * 1e-3) + 0.5 * m_peak * (bend_deg * kPi / 180.0);
      lobes = 2;
      bmode = torn ? "DENT_HINGE_FRACTURE" : "WIERZBICKI_DENT_HINGE";
      break;
    }
    case TubeLoadingMode::PressurizedHydroBend: {
      bend_deg = 68.0 * load;
      const double bend_rad = bend_deg * kPi / 180.0;
      const double kappa = bend_rad / std::max(0.35, L_m);
      const double kappa_cr = (std::sqrt(2.0) / 3.0) * (t_m / (R_m * R_m * std::sqrt(1.0 - mat.poisson * mat.poisson))) * press_stab;
      const double kr = kappa / std::max(1e-4, kappa_cr);
      oval_01 = std::clamp((0.10 * kr * kr * slenderness_fac) / std::max(0.2, press_stab), 0.0, 0.72);
      kinked = (p_int < -0.4 * p_vac_cr) || (oval_01 > 0.18);
      wrinkle_m = kinked ? (R_m * 0.25 * std::clamp(oval_01 * 2.2, 0.0, 1.3)) : (R_m * 0.03 * load);
      m_peak = m_eff_cap * std::min(1.12, std::tanh(1.5 * kr));
      m_res = kinked ? m_peak * std::max(0.22, 1.0 - 0.70 * oval_01) : m_peak * 0.96;
      const double hoop_mpa = std::abs(p_int) * R_m / t_m;
      eps_p = std::clamp(0.26 * bend_rad * (1.0 + 1.4 * oval_01), 0.0, 0.85);
      vm_mpa = std::min(mat.uts_mpa * 1.15, std::hypot(mat.yield_mpa * std::min(1.0, kr), hoop_mpa));
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain), 0.0, 1.20);
      torn = (damage_01 >= 1.0);
      energy_kj = 0.5 * (m_peak + m_res) * bend_rad;
      lobes = (p_int < 0.0) ? 2 : 0;
      bmode = (p_int < -0.3 * p_vac_cr) ? "VACUUM_OVAL_IMPLOSION"
            : (p_int > 2.0 ? "HYDRO_PRESSURE_STABILIZED" : "BRAZIER_LOCAL_KINK");
      break;
    }
    case TubeLoadingMode::CompleteDuctileTearSnap: {
      bend_deg = 92.0 * load;
      twist_deg = 60.0 * load * std::clamp(twist_mix + 0.4, 0.3, 1.5);
      dent_mm = D_mm * 0.28 * load;
      const double bend_rad = bend_deg * kPi / 180.0;
      oval_01 = std::clamp(0.42 * load * slenderness_fac, 0.0, 0.68);
      kinked = (load > 0.35);
      wrinkle_m = R_m * 0.28 * std::min(1.2, load);
      m_peak = m_eff_cap;
      eps_p = std::clamp(0.58 * load * (1.0 + 0.8 * oval_01), 0.0, 1.20);
      damage_01 = std::clamp(eps_p / std::max(0.08, mat.fracture_strain * 0.78), 0.0, 1.45);
      torn = (damage_01 >= 1.0);
      m_res = torn ? 0.0 : m_peak * std::max(0.15, 1.0 - 0.80 * damage_01);
      t_peak = t_plastic * 0.65 * std::min(1.0, load);
      vm_mpa = mat.uts_mpa * (torn ? 1.05 : std::clamp(0.4 + 0.65 * load, 0.0, 1.05));
      energy_kj = 0.55 * m_peak * bend_rad + 0.35 * t_peak * (twist_deg * kPi / 180.0);
      lobes = 3;
      bmode = torn ? "COMPLETE_DUCTILE_TEAR_SNAP" : "NECKING_KINK_CREST";
      break;
    }
  }

  // Generate 2D M(kappa) and T(phi) reference curves (20 points) for engineering plots
  mk_curve_.clear();
  tf_curve_.clear();
  for (int i = 0; i <= 20; ++i) {
    const double u = static_cast<double>(i) / 20.0;
    const double ang_deg = u * 90.0;
    const double m_val = (u < 0.32) ? (m_eff_cap * (u / 0.32))
                       : (m_eff_cap * std::max(0.18, 1.0 - 0.74 * std::pow((u - 0.32) / 0.68, 1.25) / std::max(0.25, press_stab)));
    mk_curve_.push_back({ang_deg, m_val});
    const double tw_deg = u * 130.0;
    const double t_val = (u < 0.35) ? (t_buck_knm * (u / 0.35))
                       : (t_buck_knm * std::max(0.32, 1.0 - 0.56 * ((u - 0.35) / 0.65)));
    tf_curve_.push_back({tw_deg, t_val});
  }

  // Build 32-ring 3D centerline kinematics with localized plastic hinge, helical twist, dent & fracture split
  constexpr int kRings = 32;
  rings_.resize(kRings);
  const double hinge_s = std::clamp(cfg_.dent_height_frac, 0.15, 0.85);
  const double bend_rad_tot = bend_deg * kPi / 180.0;
  const double twist_rad_tot = twist_deg * kPi / 180.0;
  const double eff_len = std::max(0.22 * L_m, L_m - crush_mm * 1e-3);
  const double ds = eff_len / static_cast<double>(kRings - 1);
  const double top_ratio = std::clamp(cfg_.top_diameter_ratio, 0.55, 1.0);

  double cur_x = 0.0, cur_y = 0.0, cur_z = 0.0;
  double cum_theta = 0.0;
  double cum_psi = 0.0;  // Out-of-plane twist-coupled deflection
  for (int i = 0; i < kRings; ++i) {
    const double s = static_cast<double>(i) / static_cast<double>(kRings - 1);
    const double d_hinge = s - hinge_s;
    const double gauss_hinge = std::exp(-(d_hinge * d_hinge) / (kinked ? 0.012 : 0.065));
    // Curvature concentrates sharply into the plastic Brazier kink hinge once buckled
    const double w_kink = kinked ? (0.15 + 0.85 * gauss_hinge) : 1.0;
    const double dtheta = (bend_rad_tot / static_cast<double>(kRings - 1)) * w_kink * (kinked ? 2.55 : 1.0);
    if (i > 0) {
      cum_theta = std::min(bend_rad_tot * 1.15, cum_theta + dtheta);
      if (cfg_.mode == TubeLoadingMode::CombinedBendTwistAxial || cfg_.mode == TubeLoadingMode::CompleteDuctileTearSnap) {
        cum_psi = std::min(0.42, cum_psi + dtheta * 0.22 * twist_mix);
      }
      const double tx = std::sin(cum_theta) * std::cos(cum_psi);
      const double ty = std::cos(cum_theta);
      const double tz = std::sin(cum_theta) * std::sin(cum_psi);
      cur_x += tx * ds;
      cur_y += ty * ds;
      cur_z += tz * ds;
    }

    // Separate the upper half cleanly across the fracture crest once ductile tearing completes!
    const bool upper_sep = torn && (s > hinge_s + 0.02);
    double sep_x = 0.0, sep_y = 0.0, sep_z = 0.0;
    if (upper_sep) {
      const double tear_excess = std::clamp((damage_01 - 1.0) * 2.2 + 0.14, 0.12, 0.45);
      sep_x = tear_excess * 0.28;
      sep_y = tear_excess * 0.14;
      sep_z = tear_excess * 0.08;
    }

    const double tx = std::sin(cum_theta) * std::cos(cum_psi);
    const double ty = std::cos(cum_theta);
    const double tz = std::sin(cum_theta) * std::sin(cum_psi);
    // Construct smooth orthonormal frame (T, N, B)
    double nx = std::cos(cum_theta) * std::cos(cum_psi);
    double ny = -std::sin(cum_theta);
    double nz = std::cos(cum_theta) * std::sin(cum_psi);
    const double nl = std::max(1e-6, std::sqrt(nx * nx + ny * ny + nz * nz));
    nx /= nl; ny /= nl; nz /= nl;
    const double bx = ty * nz - tz * ny;
    const double by = tz * nx - tx * nz;
    const double bz = tx * ny - ty * nx;

    TubeRingKinematics rk{};
    rk.s_frac = s;
    rk.cx = cur_x + sep_x;
    rk.cy = cur_y + sep_y;
    rk.cz = cur_z + sep_z;
    rk.tx = tx; rk.ty = ty; rk.tz = tz;
    rk.nx = nx; rk.ny = ny; rk.nz = nz;
    rk.bx = bx; rk.by = by; rk.bz = bz;
    rk.radius_m = R_m * (1.0 - (1.0 - top_ratio) * s);
    rk.ovalization_01 = oval_01 * (cfg_.mode == TubeLoadingMode::AxialCrushConcertinaDiamond ? 0.65 : (0.18 + 0.82 * gauss_hinge));
    rk.twist_rad = twist_rad_tot * (kinked ? (0.35 * s + 0.65 * (0.5 + 0.5 * std::tanh((s - hinge_s) * 8.0))) : s);
    rk.dent_depth_m = (dent_mm * 1e-3) * std::exp(-(d_hinge * d_hinge) / 0.010);
    rk.wrinkle_amp_m = wrinkle_m * ((cfg_.mode == TubeLoadingMode::AxialCrushConcertinaDiamond ||
                                     cfg_.mode == TubeLoadingMode::TorsionDonnellHelicalTwist)
                                        ? (0.45 + 0.55 * std::sin(kPi * s))
                                        : gauss_hinge);
    const double local_stress = (cfg_.mode == TubeLoadingMode::TorsionDonnellHelicalTwist ||
                                 cfg_.mode == TubeLoadingMode::AxialCrushConcertinaDiamond)
                                    ? (0.45 + 0.55 * std::sin(kPi * s))
                                    : (0.20 + 0.80 * gauss_hinge);
    rk.stress_ratio_01 = std::clamp((vm_mpa / std::max(1.0, mat.uts_mpa)) * local_stress, 0.0, 1.0);
    rk.plastic_strain = eps_p * local_stress;
    rk.damage_01 = damage_01 * (0.15 + 0.85 * gauss_hinge);
    rk.detached_upper = upper_sep;
    rings_[static_cast<std::size_t>(i)] = rk;
  }

  summary_.sim_time_s = time_s_;
  summary_.d_over_t = d_over_t;
  summary_.brazier_critical_moment_knm = m_brazier;
  summary_.plastic_moment_mp_knm = m_plastic;
  summary_.peak_bending_moment_knm = m_peak;
  summary_.residual_moment_knm = m_res;
  summary_.donnell_critical_tau_mpa = tau_donnell;
  summary_.peak_torque_knm = t_peak;
  summary_.alexander_crush_force_kn = p_alex;
  summary_.wierzbicki_dent_force_kn = analyticalWierzbickiDentForceKn(mat.yield_mpa, D_mm, t_mm, std::max(1.0, dent_mm));
  summary_.max_ovalization_pct = oval_01 * 100.0;
  summary_.max_kink_angle_deg = bend_deg;
  summary_.max_twist_angle_deg = twist_deg;
  summary_.max_dent_depth_mm = dent_mm;
  summary_.axial_shortening_mm = crush_mm;
  summary_.peak_von_mises_mpa = vm_mpa;
  summary_.peak_plastic_strain = eps_p;
  summary_.ductile_damage_01 = std::min(1.0, damage_01);
  summary_.energy_absorbed_kj = energy_kj;
  summary_.buckle_lobe_count = lobes;
  summary_.buckled_kink = kinked;
  summary_.fractured_split = torn;
  summary_.buckle_mode = bmode;
  summary_.status = torn ? "TUBE_TORN_SPLIT" : (kinked ? bmode : "ELASTIC_SAFE");
}

TubeShellMeshData MetalTubeShell3DSolver::buildDeformedShellMesh(int n_axial, int n_circ) const {
  TubeShellMeshData mesh{};
  const int na = std::clamp(n_axial, 8, 64);
  const int nc = std::clamp(n_circ, 8, 48);
  mesh.n_axial = na;
  mesh.n_circ = nc;
  if (rings_.empty()) return mesh;

  const TubeAlloyProps mat = tubeAlloyProps(cfg_.alloy);
  const double hinge_s = std::clamp(cfg_.dent_height_frac, 0.15, 0.85);
  mesh.split_s_frac = summary_.fractured_split ? hinge_s : -1.0;

  mesh.positions.reserve(static_cast<std::size_t>(na * nc * 3));
  mesh.colors.reserve(static_cast<std::size_t>(na * nc * 3));
  mesh.indices.reserve(static_cast<std::size_t>((na - 1) * nc * 6));

  const int src_n = static_cast<int>(rings_.size());
  for (int i = 0; i < na; ++i) {
    const double s = static_cast<double>(i) / static_cast<double>(na - 1);
    const double fidx = s * static_cast<double>(src_n - 1);
    const int i0 = std::clamp(static_cast<int>(std::floor(fidx)), 0, src_n - 1);
    const int i1 = std::clamp(i0 + 1, 0, src_n - 1);
    const double alpha = fidx - static_cast<double>(i0);
    const auto& r0 = rings_[static_cast<std::size_t>(i0)];
    const auto& r1 = rings_[static_cast<std::size_t>(i1)];
    const bool pick1 = (r0.detached_upper != r1.detached_upper);
    const auto lerp = [&](double a, double b) { return pick1 ? (alpha > 0.5 ? b : a) : (a + (b - a) * alpha); };

    const double cx = lerp(r0.cx, r1.cx);
    const double cy = lerp(r0.cy, r1.cy);
    const double cz = lerp(r0.cz, r1.cz);
    const double tx = lerp(r0.tx, r1.tx);
    const double ty = lerp(r0.ty, r1.ty);
    const double tz = lerp(r0.tz, r1.tz);
    const double nx = lerp(r0.nx, r1.nx);
    const double ny = lerp(r0.ny, r1.ny);
    const double nz = lerp(r0.nz, r1.nz);
    const double bx = lerp(r0.bx, r1.bx);
    const double by = lerp(r0.by, r1.by);
    const double bz = lerp(r0.bz, r1.bz);
    const double rad = lerp(r0.radius_m, r1.radius_m);
    const double oval = lerp(r0.ovalization_01, r1.ovalization_01);
    const double tw = lerp(r0.twist_rad, r1.twist_rad);
    const double dent = lerp(r0.dent_depth_m, r1.dent_depth_m);
    const double wrk = lerp(r0.wrinkle_amp_m, r1.wrinkle_amp_m);
    const double sr = lerp(r0.stress_ratio_01, r1.stress_ratio_01);
    const double dmg = lerp(r0.damage_01, r1.damage_01);

    for (int j = 0; j < nc; ++j) {
      const double theta0 = (2.0 * kPi * static_cast<double>(j)) / static_cast<double>(nc);
      const double theta = theta0 + tw;
      double c = std::cos(theta);
      double sn = std::sin(theta);

      // Cross-section superellipse shaping (Circular / Square SHS / Octagonal Mast)
      double shape_r = rad;
      if (cfg_.section == TubeCrossSection::SquareHollowShs) {
        const double p = 6.0;
        const double norm = std::pow(std::pow(std::abs(c), p) + std::pow(std::abs(sn), p), 1.0 / p);
        shape_r = (rad * 0.92) / std::max(0.65, norm);
      } else if (cfg_.section == TubeCrossSection::OctagonalTaperedMast) {
        const double oct = std::cos(kPi / 8.0) / std::max(0.75, std::cos(std::fmod(theta0 + kPi / 8.0, kPi / 4.0) - kPi / 8.0));
        shape_r = rad * (0.94 + 0.06 * oct);
      }

      // 1. Brazier ovalization: flatten along bending plane N (c), bulge along transverse B (sn)
      double rx = shape_r * (1.0 - oval) * c;
      double rz = shape_r * (1.0 + 0.82 * oval) * sn;

      // 2. Shell buckling wrinkles (concertina rings / diamond lobes / Donnell 45-deg helix / Brazier compression crease)
      double radial_w = 0.0;
      if (cfg_.mode == TubeLoadingMode::AxialCrushConcertinaDiamond) {
        const double fold_phase = s * 10.0 * kPi;
        if (summary_.buckle_lobe_count >= 3) {
          const int m = summary_.buckle_lobe_count;
          radial_w = wrk * std::sin(fold_phase) * std::cos(static_cast<double>(m) * theta0 + 0.5 * fold_phase);
        } else {
          radial_w = wrk * std::sin(fold_phase);
        }
      } else if (cfg_.mode == TubeLoadingMode::TorsionDonnellHelicalTwist ||
                 cfg_.mode == TubeLoadingMode::CombinedBendTwistAxial) {
        const int n_h = std::max(3, summary_.buckle_lobe_count);
        radial_w = wrk * std::sin(static_cast<double>(n_h) * theta0 - s * 14.0);
      } else {
        // Sharp compression-side Brazier kink fold on inner bend radius (c > 0)
        const double comp_side = std::max(0.0, c);
        radial_w = -wrk * comp_side * comp_side * std::cos((s - hinge_s) * 28.0);
      }

      // 3. Wierzbicki-Suh local bumper/wedge dent pushing inward along -N (c < 0 impact face)
      double dent_in = 0.0;
      if (dent > 1e-5 && c < 0.0) {
        const double face = (-c);
        dent_in = dent * face * face;
      }

      const double dr_fac = std::max(0.25, 1.0 + (radial_w - dent_in) / std::max(0.005, shape_r));
      rx *= dr_fac;
      rz *= dr_fac;

      // 4. Jagged fracture lip offset right at the split seam when completely torn
      double axial_jag = 0.0;
      if (summary_.fractured_split && std::abs(s - hinge_s) < 0.07) {
        axial_jag = 0.022 * std::sin(5.0 * theta0 + 1.3) * (s > hinge_s ? 1.0 : -1.0);
      }

      const double px = cx + nx * rx + bx * rz + tx * axial_jag;
      const double py = cy + ny * rx + by * rz + ty * axial_jag;
      const double pz = cz + nz * rx + bz * rz + tz * axial_jag;
      mesh.positions.push_back(static_cast<float>(px));
      mesh.positions.push_back(static_cast<float>(py));
      mesh.positions.push_back(static_cast<float>(pz));

      // Circumferential stress intensification (higher at outer bend fiber + dent + wrinkle ridges)
      const double local_s = std::clamp(sr * (0.58 + 0.42 * std::abs(c)) + std::abs(radial_w) / std::max(0.005, rad) * 0.45 + (dent_in / std::max(0.005, rad)) * 0.65, 0.0, 1.0);
      float cr = 0.6f, cg = 0.6f, cb = 0.6f;
      hsvStressColor(local_s, dmg, mat.base_hex, cr, cg, cb);
      mesh.colors.push_back(cr);
      mesh.colors.push_back(cg);
      mesh.colors.push_back(cb);
    }
  }

  // Build quad-strip triangle indices, skipping the open fracture seam ring when torn in two!
  for (int i = 0; i < na - 1; ++i) {
    const double s0 = static_cast<double>(i) / static_cast<double>(na - 1);
    const double s1 = static_cast<double>(i + 1) / static_cast<double>(na - 1);
    if (summary_.fractured_split && s0 <= hinge_s + 0.02 && s1 > hinge_s + 0.02) {
      continue;  // Physical tear gap separating the two jagged hollow halves!
    }
    const std::uint32_t row0 = static_cast<std::uint32_t>(i * nc);
    const std::uint32_t row1 = static_cast<std::uint32_t>((i + 1) * nc);
    for (int j = 0; j < nc; ++j) {
      const std::uint32_t jn = static_cast<std::uint32_t>((j + 1) % nc);
      const std::uint32_t a = row0 + static_cast<std::uint32_t>(j);
      const std::uint32_t b = row0 + jn;
      const std::uint32_t c = row1 + static_cast<std::uint32_t>(j);
      const std::uint32_t d = row1 + jn;
      mesh.indices.push_back(a); mesh.indices.push_back(c); mesh.indices.push_back(b);
      mesh.indices.push_back(b); mesh.indices.push_back(c); mesh.indices.push_back(d);
    }
  }
  return mesh;
}

std::string MetalTubeShell3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(3)
    << "{\"t\":" << summary_.sim_time_s
    << ",\"d_over_t\":" << summary_.d_over_t
    << ",\"m_brazier_knm\":" << summary_.brazier_critical_moment_knm
    << ",\"m_plastic_knm\":" << summary_.plastic_moment_mp_knm
    << ",\"m_peak_knm\":" << summary_.peak_bending_moment_knm
    << ",\"m_res_knm\":" << summary_.residual_moment_knm
    << ",\"tau_donnell_mpa\":" << summary_.donnell_critical_tau_mpa
    << ",\"torque_knm\":" << summary_.peak_torque_knm
    << ",\"alex_kn\":" << summary_.alexander_crush_force_kn
    << ",\"dent_kn\":" << summary_.wierzbicki_dent_force_kn
    << ",\"oval_pct\":" << summary_.max_ovalization_pct
    << ",\"kink_deg\":" << summary_.max_kink_angle_deg
    << ",\"twist_deg\":" << summary_.max_twist_angle_deg
    << ",\"dent_mm\":" << summary_.max_dent_depth_mm
    << ",\"crush_mm\":" << summary_.axial_shortening_mm
    << ",\"vm_mpa\":" << summary_.peak_von_mises_mpa
    << ",\"eps_p\":" << summary_.peak_plastic_strain
    << ",\"damage\":" << summary_.ductile_damage_01
    << ",\"energy_kj\":" << summary_.energy_absorbed_kj
    << ",\"lobes\":" << summary_.buckle_lobe_count
    << ",\"kinked\":" << (summary_.buckled_kink ? "true" : "false")
    << ",\"torn\":" << (summary_.fractured_split ? "true" : "false")
    << ",\"buckle_mode\":\"" << summary_.buckle_mode << "\""
    << ",\"status\":\"" << summary_.status << "\",\"mk\":[";
  for (std::size_t i = 0; i < mk_curve_.size(); ++i) {
    if (i > 0) o << ",";
    o << "[" << mk_curve_[i].x << "," << mk_curve_[i].y << "]";
  }
  o << "],\"tf\":[";
  for (std::size_t i = 0; i < tf_curve_.size(); ++i) {
    if (i > 0) o << ",";
    o << "[" << tf_curve_[i].x << "," << tf_curve_[i].y << "]";
  }
  o << "]}";
  return o.str();
}

}  // namespace ms
