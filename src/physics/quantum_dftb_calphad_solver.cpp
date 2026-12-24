// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/quantum_dftb_calphad_solver.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// Symmetric 4x4 Jacobi eigenvalue solver for Slater-Koster sp3/sd Tight-Binding Hamiltonians H(k)
std::array<double, 4> jacobiEigenvalues4x4(std::array<std::array<double, 4>, 4> A) {
  for (int iter = 0; iter < 24; ++iter) {
    int p = 0, q = 1;
    double max_off = 0.0;
    for (int i = 0; i < 4; ++i) {
      for (int j = i + 1; j < 4; ++j) {
        if (std::abs(A[i][j]) > max_off) {
          max_off = std::abs(A[i][j]);
          p = i;
          q = j;
        }
      }
    }
    if (max_off < 1.0e-10) break;
    const double diff = A[q][q] - A[p][p];
    const double tau = diff / (2.0 * A[p][q]);
    const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                  : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
    const double c = 1.0 / std::sqrt(1.0 + t * t);
    const double s = t * c;
    const double app = A[p][p];
    const double aqq = A[q][q];
    const double apq = A[p][q];
    A[p][p] = app - t * apq;
    A[q][q] = aqq + t * apq;
    A[p][q] = 0.0;
    A[q][p] = 0.0;
    for (int r = 0; r < 4; ++r) {
      if (r == p || r == q) continue;
      const double arp = A[r][p];
      const double arq = A[r][q];
      A[r][p] = c * arp - s * arq;
      A[p][r] = A[r][p];
      A[r][q] = s * arp + c * arq;
      A[q][r] = A[r][q];
    }
  }
  std::array<double, 4> ev{A[0][0], A[1][1], A[2][2], A[3][3]};
  std::sort(ev.begin(), ev.end());
  return ev;
}

struct CrystalTbParams {
  std::string_view id;
  std::string_view name;
  MaterialClass mat_class;
  double a_ang;       // Equilibrium lattice constant [A]
  double rho_kg_m3;
  double ecoh_ev;     // Cohesive energy [eV/atom]
  double eps_s;       // On-site s orbital energy [eV]
  double eps_p;       // On-site p/d orbital energy [eV]
  double v_ss;        // Slater-Koster V_ss_sigma [eV]
  double v_sp;        // V_sp_sigma [eV]
  double v_pp_sig;    // V_pp_sigma [eV]
  double v_pp_pi;     // V_pp_pi [eV]
  double c11_gpa;     // Ab-initio PBE/exp reference single-crystal C11 [GPa]
  double c12_gpa;     // C12 [GPa]
  double c44_gpa;     // C44 [GPa]
  double gap_ev;      // Electronic band gap [eV] (0 for metals)
  double tm_k;
  double k_th;
  double cp;
  double cte;
  double sigma_elec;
  double yield_mpa;
  double uts_mpa;
  double gc_j_m2;
  int lattice_type;   // 0=BCC, 1=FCC, 2=Diamond, 3=Zincblende
};

CrystalTbParams getCrystalParams(CrystalSystemSpec spec) {
  switch (spec) {
    case CrystalSystemSpec::FccCopper:
      return {"tb_fcc_cu", "TB-Upscaled FCC Copper", MaterialClass::MetalAlloy,
              3.615, 8960.0, 3.49, -6.2, -2.4, -1.15, 1.35, 2.25, -0.58,
              168.4, 121.4, 75.4, 0.0, 1358.0, 401.0, 385.0, 16.5e-6, 5.96e7, 75.0, 220.0, 32000.0, 1};
    case CrystalSystemSpec::FccAluminum:
      return {"tb_fcc_al", "TB-Upscaled FCC Aluminum", MaterialClass::MetalAlloy,
              4.050, 2700.0, 3.39, -7.8, -1.9, -1.25, 1.65, 2.50, -0.62,
              107.3, 60.8, 28.3, 0.0, 933.0, 237.0, 897.0, 23.1e-6, 3.77e7, 95.0, 140.0, 18000.0, 1};
    case CrystalSystemSpec::DiamondSilicon:
      return {"tb_dia_si", "TB-Upscaled Diamond Silicon", MaterialClass::CeramicGlass,
              5.431, 2329.0, 4.63, -4.2, 1.71, -2.08, 2.48, 2.72, -0.72,
              165.6, 63.9, 79.5, 1.12, 1687.0, 148.0, 705.0, 2.6e-6, 1.5e-3, 180.0, 180.0, 12.0, 2};
    case CrystalSystemSpec::ZincblendeSiC:
      return {"tb_zb_sic", "TB-Upscaled 3C-SiC Ceramic", MaterialClass::CeramicGlass,
              4.359, 3210.0, 6.34, -5.8, 1.95, -2.95, 3.45, 4.10, -1.05,
              390.0, 142.0, 256.0, 2.36, 3003.0, 120.0, 750.0, 4.0e-6, 1.0e-2, 420.0, 450.0, 45.0, 3};
    case CrystalSystemSpec::BccIron:
    default:
      return {"tb_bcc_fe", "TB-Upscaled BCC alpha-Iron", MaterialClass::MetalAlloy,
              2.866, 7874.0, 4.28, -5.9, -1.8, -1.42, 1.75, 2.85, -0.78,
              231.4, 134.7, 116.4, 0.0, 1811.0, 80.4, 449.0, 11.8e-6, 1.0e7, 250.0, 410.0, 42000.0, 0};
  }
}

}  // namespace

QuantumCalphadMode parseQuantumCalphadMode(std::string_view name) noexcept {
  if (name == "calphad" || name == "quench" || name == "CalphadSteelQuench") {
    return QuantumCalphadMode::CalphadSteelQuench;
  }
  return QuantumCalphadMode::SlaterKosterCrystal;
}

CrystalSystemSpec parseCrystalSystemSpec(std::string_view name) noexcept {
  if (name == "cu" || name == "copper" || name == "FccCopper") return CrystalSystemSpec::FccCopper;
  if (name == "al" || name == "aluminum" || name == "FccAluminum") return CrystalSystemSpec::FccAluminum;
  if (name == "si" || name == "silicon" || name == "DiamondSilicon") return CrystalSystemSpec::DiamondSilicon;
  if (name == "sic" || name == "ZincblendeSiC") return CrystalSystemSpec::ZincblendeSiC;
  return CrystalSystemSpec::BccIron;
}

QuantumDftbCalphadSolver::QuantumDftbCalphadSolver(const QuantumCalphadConfig& cfg) : cfg_(cfg) {
  (void)solve();
}

void QuantumDftbCalphadSolver::configure(const QuantumCalphadConfig& cfg) {
  cfg_ = cfg;
  (void)solve();
}

void QuantumDftbCalphadSolver::solveSlaterKosterCrystal() {
  const CrystalTbParams p = getCrystalParams(cfg_.crystal);
  bands_.clear();
  atoms_.clear();

  // Harrison inverse-square scaling of hopping integrals under applied lattice strain
  const double eps = clampVal(cfg_.applied_strain, -0.08, 0.12);
  const double hop_scale = std::pow(1.0 + eps, -2.0);
  const double vss = p.v_ss * hop_scale;
  const double vsp = p.v_sp * hop_scale;
  const double vpps = p.v_pp_sig * hop_scale;
  const double vppp = p.v_pp_pi * hop_scale;

  // Evaluate 4-band sp3 Slater-Koster Hamiltonian H(k) along high-symmetry path Gamma -> X -> M -> Gamma -> R
  constexpr int kPoints = 32;
  for (int i = 0; i < kPoints; ++i) {
    const double u = static_cast<double>(i) / (kPoints - 1);
    double kx = 0.0, ky = 0.0, kz = 0.0;
    if (u < 0.25) {
      kx = (u / 0.25) * kPi;
    } else if (u < 0.50) {
      kx = kPi;
      ky = ((u - 0.25) / 0.25) * kPi;
    } else if (u < 0.75) {
      const double t = (u - 0.50) / 0.25;
      kx = kPi * (1.0 - t);
      ky = kPi * (1.0 - t);
    } else {
      const double t = (u - 0.75) / 0.25;
      kx = kPi * t;
      ky = kPi * t;
      kz = kPi * t;
    }

    const double cx = std::cos(kx), cy = std::cos(ky), cz = std::cos(kz);
    const double sx = std::sin(kx), sy = std::sin(ky), sz = std::sin(kz);
    const double g0 = cx + cy + cz;

    std::array<std::array<double, 4>, 4> H{};
    H[0][0] = p.eps_s + 2.0 * vss * g0;
    H[1][1] = p.eps_p + 2.0 * vpps * cx + 2.0 * vppp * (cy + cz);
    H[2][2] = p.eps_p + 2.0 * vpps * cy + 2.0 * vppp * (cx + cz);
    H[3][3] = p.eps_p + 2.0 * vpps * cz + 2.0 * vppp * (cx + cy);

    H[0][1] = H[1][0] = 2.0 * vsp * sx;
    H[0][2] = H[2][0] = 2.0 * vsp * sy;
    H[0][3] = H[3][0] = 2.0 * vsp * sz;
    const double p_off = 0.35 * (vpps - vppp);
    H[1][2] = H[2][1] = p_off * sx * sy;
    H[1][3] = H[3][1] = p_off * sx * sz;
    H[2][3] = H[3][2] = p_off * sy * sz;

    BandStructurePoint bp{};
    bp.k_coord = u;
    bp.energies_ev = jacobiEigenvalues4x4(H);
    bands_.push_back(bp);
  }

  // Anharmonic Gruneisen softening of elastic constants under large tensile strain
  const double gruneisen_soft = clampVal(1.0 - 2.4 * eps, 0.55, 1.35);
  const double c11 = p.c11_gpa * gruneisen_soft;
  const double c12 = p.c12_gpa * gruneisen_soft;
  const double c44 = p.c44_gpa * gruneisen_soft;

  // Born mechanical stability criteria for cubic crystals
  const bool born_ok = (c11 - c12 > 0.0) && (c11 + 2.0 * c12 > 0.0) && (c44 > 0.0);

  // Voigt-Reuss-Hill polycrystalline elastic homogenization
  const double B0 = (c11 + 2.0 * c12) / 3.0;
  const double G_voigt = (c11 - c12 + 3.0 * c44) / 5.0;
  const double G_reuss = (5.0 * (c11 - c12) * c44) / std::max(1.0e-6, 4.0 * c44 + 3.0 * (c11 - c12));
  const double G_vrh = 0.5 * (G_voigt + G_reuss);
  const double E_vrh = (9.0 * B0 * G_vrh) / std::max(1.0e-6, 3.0 * B0 + G_vrh);
  const double nu_vrh = clampVal((3.0 * B0 - 2.0 * G_vrh) / std::max(1.0e-6, 2.0 * (3.0 * B0 + G_vrh)), 0.05, 0.48);
  const double pugh = B0 / std::max(1.0e-6, G_vrh);
  // Orowan ideal cleavage strength ~ E / 10 (Griffith atomic plane bond limit)
  const double sigma_ideal = E_vrh * 0.115;

  // Build 3x3x3 strained 3D crystal supercell for live Multiscale Zoom visualization
  const double a_def = p.a_ang * (1.0 + eps);
  const double a_lat = p.a_ang * (1.0 - nu_vrh * eps);
  const double strain_e_base = 0.5 * E_vrh * eps * eps * 0.0624;  // eV scale
  for (int ix = 0; ix < 3; ++ix) {
    for (int iy = 0; iy < 3; ++iy) {
      for (int iz = 0; iz < 3; ++iz) {
        auto pushAtom = [&](double fx, double fy, double fz, int sp) {
          CrystalAtom3D at{};
          at.x = (static_cast<double>(ix) + fx - 1.5) * a_def;
          at.y = (static_cast<double>(iy) + fy - 1.5) * a_lat;
          at.z = (static_cast<double>(iz) + fz - 1.5) * a_lat;
          at.species = sp;
          at.strain_energy_ev = strain_e_base * (1.0 + 0.15 * std::sin(fx * kPi + fy * kPi));
          at.charge_density = (sp == 0) ? 1.0 : 0.72;
          atoms_.push_back(at);
        };
        pushAtom(0.0, 0.0, 0.0, 0);
        if (p.lattice_type == 0) {
          // BCC body center
          pushAtom(0.5, 0.5, 0.5, 0);
        } else if (p.lattice_type == 1) {
          // FCC face centers
          pushAtom(0.5, 0.5, 0.0, 0);
          pushAtom(0.5, 0.0, 0.5, 0);
          pushAtom(0.0, 0.5, 0.5, 0);
        } else {
          // Diamond / Zincblende tetrahedral basis
          const int sp2 = (p.lattice_type == 3) ? 1 : 0;
          pushAtom(0.5, 0.5, 0.0, 0);
          pushAtom(0.25, 0.25, 0.25, sp2);
        }
      }
    }
  }

  summary_.lattice_a_angstrom = a_def;
  summary_.cohesive_energy_ev = p.ecoh_ev * std::exp(-1.5 * eps * eps);
  summary_.band_gap_ev = std::max(0.0, p.gap_ev * (1.0 - 1.4 * eps));
  summary_.c11_gpa = c11;
  summary_.c12_gpa = c12;
  summary_.c44_gpa = c44;
  summary_.bulk_b0_gpa = B0;
  summary_.shear_g_vrh_gpa = G_vrh;
  summary_.youngs_e_vrh_gpa = E_vrh;
  summary_.poisson_nu_vrh = nu_vrh;
  summary_.pugh_ratio_b_g = pugh;
  summary_.ideal_cleavage_gpa = sigma_ideal;
  summary_.born_stable = born_ok;

  calibrated_mat_ = MaterialSpec{
      p.id,
      p.name,
      p.mat_class,
      p.rho_kg_m3,
      E_vrh * 1.0e9,
      nu_vrh,
      p.yield_mpa * 1.0e6,
      p.uts_mpa * 1.0e6,
      p.uts_mpa * 1.15e6,
      p.gc_j_m2,
      p.tm_k,
      p.k_th,
      p.cp,
      p.cte,
      p.sigma_elec,
      1.0,
      1.0,
      "SlaterKoster-VRH-2026"};
}

void QuantumDftbCalphadSolver::solveCalphadQuench() {
  shells_.clear();
  const double C_wt = clampVal(cfg_.carbon_wt_pct, 0.12, 1.15);
  const double alloy = clampVal(cfg_.alloy_cr_mn_pct, 0.2, 5.0);
  const double D_m = clampVal(cfg_.bar_diameter_mm, 8.0, 200.0) * 1.0e-3;
  const double R_m = 0.5 * D_m;
  const double h_q = clampVal(cfg_.quench_h_w_m2k, 40.0, 9000.0);
  const double T_temp_c = clampVal(cfg_.temper_temp_k - 273.15, 20.0, 680.0);

  // Andrews empirical martensite start temperature M_s [C]
  const double Ms_c = clampVal(539.0 - 423.0 * C_wt - 19.5 * alloy, 140.0, 440.0);

  // Critical cooling rate for 99% martensite (hardenability factor increases strongly with C & Cr/Mn/Mo)
  const double v_crit_k_s = clampVal(220.0 / (1.0 + 3.2 * C_wt + 2.8 * alloy * alloy), 2.5, 220.0);

  // Steel thermal diffusivity & Biot number Bi = h * R / k
  constexpr double kSteel = 32.0;        // W/(m*K) at austenitic/quench mean T
  constexpr double alpha_steel = 8.4e-6; // m^2/s
  const double Bi = (h_q * R_m) / kSteel;
  constexpr double T_aust_c = 860.0;
  constexpr double T_bath_c = 25.0;

  constexpr int kShells = 12;
  for (int i = 0; i < kShells; ++i) {
    QuenchRadialShell sh{};
    sh.index = i;
    const double rho_norm = static_cast<double>(i) / (kShells - 1);  // 0=core, 1=surface
    sh.r_mm = rho_norm * (0.5 * cfg_.bar_diameter_mm);

    // Local cooling rate at 700 C -> 500 C nose (faster at surface, slower at core for high Biot number)
    const double core_atten = 1.0 / (1.0 + 0.38 * Bi * (1.0 - rho_norm * rho_norm));
    const double surface_rate = (2.0 * h_q * (620.0 - T_bath_c)) / (7850.0 * 520.0 * std::max(0.004, R_m));
    const double cond_cap = (4.8 * alpha_steel * (T_aust_c - T_bath_c)) / std::max(1.0e-5, R_m * R_m);
    sh.peak_cool_rate_k_s = clampVal(std::min(surface_rate, cond_cap * (1.0 + 0.7 * Bi)) * core_atten, 0.3, 1800.0);

    // JMAK diffusional ferrite+pearlite & bainite transformation during cooling through TTT nose
    const double time_nose_s = 220.0 / std::max(0.2, sh.peak_cool_rate_k_s);
    const double tau_fp = 18.0 * (1.0 + 1.6 * alloy + 1.8 * C_wt);
    const double tau_bain = 6.5 * (1.0 + 1.1 * alloy + 0.9 * C_wt);
    const double f_fp = 1.0 - std::exp(-std::pow(time_nose_s / tau_fp, 1.8));
    const double rem_after_fp = std::max(0.0, 1.0 - f_fp);
    const double f_bain = rem_after_fp * (1.0 - std::exp(-std::pow(time_nose_s / tau_bain, 1.5)));
    const double rem_aust = std::max(0.0, 1.0 - f_fp - f_bain);

    // Koistinen-Marburger athermal martensite transformation down to T_bath_c (25 C)
    // f_M = f_aust * (1 - exp(-0.011 * (Ms - T_bath)))
    constexpr double kAlphaKM = 0.011;
    const double km_conv = 1.0 - std::exp(-kAlphaKM * std::max(0.0, Ms_c - T_bath_c));
    sh.martensite_frac = rem_aust * km_conv;
    sh.retained_austenite = std::max(0.0, rem_aust - sh.martensite_frac);
    sh.bainite_frac = f_bain;
    sh.pearlite_ferrite_frac = f_fp;

    // Maynier-Blondeau / ASM Vol. 4 as-quenched phase hardness (HRC) + Hollomon-Jaffe tempering softening
    const double hrc_m_asq = clampVal(16.0 + 82.0 * std::sqrt(C_wt) - 28.0 * C_wt, 34.0, 66.5);
    const double hrc_b_asq = clampVal(18.0 + 46.0 * std::sqrt(C_wt) + 2.5 * alloy, 24.0, 48.0);
    const double hrc_fp_asq = clampVal(8.0 + 26.0 * C_wt + 2.0 * alloy, 10.0, 34.0);
    const double hrc_asq = sh.martensite_frac * hrc_m_asq + sh.bainite_frac * hrc_b_asq +
                           sh.pearlite_ferrite_frac * hrc_fp_asq + sh.retained_austenite * 22.0;

    // Tempering softening for T_temp > 120 C (Hollomon-Jaffe parameter P = T_K * (20 + log10(1 hr)))
    double temper_drop = 0.0;
    if (T_temp_c > 120.0) {
      const double excess = (T_temp_c - 120.0) / 530.0;
      temper_drop = sh.martensite_frac * clampVal(32.0 * std::pow(excess, 1.35), 0.0, 34.0);
    }
    sh.hardness_hrc = clampVal(hrc_asq - temper_drop, 12.0, 66.5);
    shells_.push_back(sh);
  }

  // Volume expansion mismatch (+4.3% austenite -> martensite) generates residual hoop stress!
  double mean_m = 0.0;
  for (const auto& s : shells_) mean_m += s.martensite_frac;
  mean_m /= std::max<std::size_t>(1, shells_.size());
  const double temper_relief = clampVal(1.0 - std::max(0.0, T_temp_c - 150.0) / 560.0, 0.15, 1.0);
  for (auto& s : shells_) {
    // Regions with MORE martensite expand more -> compressive stress; regions with less -> tensile!
    // Superposed with severe thermal quench gradient (surface cools first -> compressive when core expands late unless through-hardened)
    const double dm = s.martensite_frac - mean_m;
    const double thermal_hoop = (s.r_mm / std::max(1.0, 0.5 * cfg_.bar_diameter_mm) - 0.62) * 480.0 * std::min(1.0, Bi / 3.0);
    s.residual_hoop_mpa = (-820.0 * dm + thermal_hoop) * temper_relief;
  }

  const auto& core = shells_.front();
  const auto& surf = shells_.back();

  // Quench-cracking risk increases with carbon wt%, severe water quench (high Biot), and tensile residual stress
  const double peak_tensile = std::max({0.0, surf.residual_hoop_mpa, core.residual_hoop_mpa});
  const double crack_risk = clampVal((peak_tensile / 420.0) * (0.55 + 1.15 * C_wt) * (v_crit_k_s > 0.0 ? 1.0 : 1.0), 0.05, 2.5);

  // Convert mean HRC -> calibrated macroscopic steel Yield & UTS (ASTM A370 correlation)
  const double eff_hrc = 0.6 * surf.hardness_hrc + 0.4 * core.hardness_hrc;
  const double uts_mpa = clampVal(3.45 * (eff_hrc * eff_hrc * 0.18 + eff_hrc * 5.8 + 145.0), 480.0, 2250.0);
  const double yield_mpa = clampVal(0.84 * uts_mpa, 360.0, 1950.0);
  // Higher tempering improves fracture toughness G_c dramatically!
  const double gc_j_m2 = clampVal(8000.0 + (62.0 - eff_hrc) * 1450.0, 5500.0, 68000.0);

  summary_.ms_temp_c = Ms_c;
  summary_.surface_martensite_pct = surf.martensite_frac * 100.0;
  summary_.core_martensite_pct = core.martensite_frac * 100.0;
  summary_.surface_hrc = surf.hardness_hrc;
  summary_.core_hrc = core.hardness_hrc;
  summary_.surface_residual_mpa = surf.residual_hoop_mpa;
  summary_.core_residual_mpa = core.residual_hoop_mpa;
  summary_.quench_crack_risk = crack_risk;
  summary_.exported_yield_mpa = yield_mpa;
  summary_.exported_uts_mpa = uts_mpa;
  summary_.youngs_e_vrh_gpa = 207.0;
  summary_.poisson_nu_vrh = 0.29;
  summary_.born_stable = true;

  calibrated_mat_ = MaterialSpec{
      "calphad_quenched_steel",
      "CALPHAD Quenched & Tempered Steel",
      MaterialClass::MetalAlloy,
      7850.0,
      207.0e9,
      0.29,
      yield_mpa * 1.0e6,
      uts_mpa * 1.0e6,
      uts_mpa * 1.10e6,
      gc_j_m2,
      1780.0,
      42.0,
      475.0,
      12.0e-6,
      4.2e6,
      120.0,
      1.0,
      "CALPHAD-KM-JMAK-2026"};
}

QuantumCalphadSummary QuantumDftbCalphadSolver::solve() {
  summary_ = {};
  if (cfg_.mode == QuantumCalphadMode::SlaterKosterCrystal) {
    solveSlaterKosterCrystal();
  } else {
    solveCalphadQuench();
  }
  return summary_;
}

MaterialSpec QuantumDftbCalphadSolver::buildCalibratedMaterialSpec() const noexcept {
  return calibrated_mat_;
}

}  // namespace ms
