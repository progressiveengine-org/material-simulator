// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/multiscale_cpfem_md_dft_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace ms {

namespace {

struct SlipSystem {
  std::array<double, 3> n;  // Unit slip plane normal {111}
  std::array<double, 3> s;  // Unit slip direction <110>
};

// Exact 12 FCC {111}<110> crystallographic slip systems
std::array<SlipSystem, 12> buildFccSlipSystems() noexcept {
  constexpr double kInvSqrt3 = 0.5773502691896258;
  constexpr double kInvSqrt2 = 0.7071067811865476;
  const std::array<std::array<double, 3>, 4> planes{{
      { kInvSqrt3,  kInvSqrt3,  kInvSqrt3},
      {-kInvSqrt3,  kInvSqrt3,  kInvSqrt3},
      { kInvSqrt3, -kInvSqrt3,  kInvSqrt3},
      { kInvSqrt3,  kInvSqrt3, -kInvSqrt3},
  }};
  const std::array<std::array<double, 3>, 6> dirs{{
      { kInvSqrt2, -kInvSqrt2,  0.0},
      { kInvSqrt2,  0.0, -kInvSqrt2},
      { 0.0,  kInvSqrt2, -kInvSqrt2},
      { kInvSqrt2,  kInvSqrt2,  0.0},
      { kInvSqrt2,  0.0,  kInvSqrt2},
      { 0.0,  kInvSqrt2,  kInvSqrt2},
  }};
  std::array<SlipSystem, 12> out{};
  std::size_t idx = 0;
  for (const auto& p : planes) {
    for (const auto& d : dirs) {
      const double dot = p[0] * d[0] + p[1] * d[1] + p[2] * d[2];
      if (std::abs(dot) < 1e-6 && idx < 12) {
        out[idx++] = SlipSystem{p, d};
      }
    }
  }
  return out;
}

std::array<double, 9> eulerZxzToMat3(double phi1, double Phi, double phi2) noexcept {
  const double c1 = std::cos(phi1), s1 = std::sin(phi1);
  const double cP = std::cos(Phi),  sP = std::sin(Phi);
  const double c2 = std::cos(phi2), s2 = std::sin(phi2);
  return {
      c1 * c2 - s1 * s2 * cP,  s1 * c2 + c1 * s2 * cP,  s2 * sP,
     -c1 * s2 - s1 * c2 * cP, -s1 * s2 + c1 * c2 * cP,  c2 * sP,
      s1 * sP,                -c1 * sP,                 cP,
  };
}

}  // namespace

// ============================================================================
// 1. Crystal Plasticity FEM (CPFEM) FCC Polycrystal Homogenization
// ============================================================================

CpfemPolycrystalResult evaluateCpfemPolycrystal(const CpfemPolycrystalSpec& spec) noexcept {
  CpfemPolycrystalResult out{};
  const int n_grains = std::clamp(spec.num_grains, 4, 128);
  const auto slips = buildFccSlipSystems();
  const double g0 = std::max(1.0e6, spec.crss_init_pa);
  const double g_sat = std::max(g0, spec.crss_sat_pa);
  const double h0 = std::max(0.0, spec.h0_hardening_pa);
  const double m_inv = 1.0 / std::clamp(spec.rate_sensitivity_m, 0.01, 0.25);
  const double eps_tot = std::max(0.002, spec.target_strain);
  const int n_steps = 40;
  const double d_eps = eps_tot / static_cast<double>(n_steps);
  const double dt = d_eps / std::max(1e-6, spec.strain_rate_s1);

  double sum_m_taylor = 0.0;
  double sum_yield = 0.0;
  double sum_final_sig = 0.0;
  double sum_slip = 0.0;
  double sum_crss = 0.0;

  // Deterministic quasi-random Fibonacci-sphere SO(3) grain orientation sampling
  constexpr double kGolden = 1.6180339887498949;
  for (int g = 0; g < n_grains; ++g) {
    const double u = (static_cast<double>(g) + 0.5) / static_cast<double>(n_grains);
    const double phi1 = 2.0 * std::numbers::pi * std::fmod(static_cast<double>(g) * kGolden, 1.0);
    const double Phi = std::acos(std::clamp(1.0 - 2.0 * u, -1.0, 1.0));
    const double phi2 = 2.0 * std::numbers::pi * std::fmod(static_cast<double>(g) * 0.7548776662, 1.0);
    const auto Q = eulerZxzToMat3(phi1, Phi, phi2);

    // Uniaxial tensile loading direction t = Q^T * e_z in crystal coordinates
    const std::array<double, 3> t_crys{Q[6], Q[7], Q[8]};

    // Compute Schmid factor m_alpha = (t . s) * (t . n) on all 12 FCC slip systems
    std::array<double, 12> schmid{};
    double max_schmid = 0.0;
    for (std::size_t a = 0; a < 12; ++a) {
      const double ts = t_crys[0] * slips[a].s[0] + t_crys[1] * slips[a].s[1] + t_crys[2] * slips[a].s[2];
      const double tn = t_crys[0] * slips[a].n[0] + t_crys[1] * slips[a].n[1] + t_crys[2] * slips[a].n[2];
      schmid[a] = ts * tn;
      max_schmid = std::max(max_schmid, std::abs(schmid[a]));
    }

    // Taylor multi-slip constraint factor (~1 / max_schmid scaled for 5-independent-system compatibility)
    const double m_grain = std::clamp(1.24 / std::max(0.28, max_schmid), 2.25, 3.67);
    sum_m_taylor += m_grain;

    double crss = g0;
    double accum_slip = 0.0;
    double sigma_yield_g = m_grain * g0;
    double sigma_g = 0.0;

    for (int st = 1; st <= n_steps; ++st) {
      const double eps = static_cast<double>(st) * d_eps;
      const double sig_el = spec.youngs_pa * eps;
      const double sig_flow = m_grain * crss * std::pow(std::max(1.0, spec.strain_rate_s1 / spec.gamma_dot0_s1), 1.0 / m_inv);
      sigma_g = std::min(sig_el, sig_flow);

      if (sig_el >= sig_flow) {
        // Multi-slip plastic shear increment distributed across active slip systems
        const double d_gamma = m_grain * d_eps;
        accum_slip += d_gamma;
        // Voce-Asaro slip resistance hardening: dg = h0 * (1 - crss / g_sat) * d_gamma
        const double dg = h0 * std::max(0.0, 1.0 - crss / g_sat) * d_gamma;
        crss = std::min(g_sat, crss + dg);
      }
      if (st == 2) {
        sigma_yield_g = sigma_g;
      }
    }
    (void)dt;
    sum_yield += sigma_yield_g;
    sum_final_sig += sigma_g;
    sum_slip += accum_slip;
    sum_crss += crss;
  }

  const double inv_n = 1.0 / static_cast<double>(n_grains);
  out.taylor_factor_m = sum_m_taylor * inv_n;
  out.yield_stress_pa = sum_yield * inv_n;
  out.final_flow_stress_pa = sum_final_sig * inv_n;
  out.mean_accumulated_slip = sum_slip * inv_n;
  out.mean_crss_final_pa = sum_crss * inv_n;
  return out;
}

// ============================================================================
// 2. Classical Molecular Dynamics (MD) Velocity-Verlet Atomic Crystal Lattice
// ============================================================================

namespace {

constexpr double kLjSigma = 1.0;
constexpr double kLjEps = 1.0;
constexpr double kLjReq = 1.122462048309373;  // 2^(1/6) * sigma
constexpr double kLjRcut = 2.50;
constexpr double kBondBreakR = 1.38 * kLjReq;

// Shifted-force Lennard-Jones pair potential (C^1 continuous at r_cut -> exact NVE conservation)
void ljShiftedForce(double r2, double& u_pair, double& f_over_r) noexcept {
  constexpr double rc2 = kLjRcut * kLjRcut;
  if (r2 >= rc2 || r2 < 0.25) {
    u_pair = 0.0;
    f_over_r = 0.0;
    return;
  }
  const double r = std::sqrt(r2);
  const double inv_r2 = (kLjSigma * kLjSigma) / r2;
  const double inv_r6 = inv_r2 * inv_r2 * inv_r2;
  const double u_raw = 4.0 * kLjEps * (inv_r6 * inv_r6 - inv_r6);
  const double f_raw_mag = 24.0 * kLjEps * (2.0 * inv_r6 * inv_r6 - inv_r6) / r;

  constexpr double inv_rc2 = (kLjSigma * kLjSigma) / rc2;
  constexpr double inv_rc6 = inv_rc2 * inv_rc2 * inv_rc2;
  constexpr double u_rc = 4.0 * kLjEps * (inv_rc6 * inv_rc6 - inv_rc6);
  constexpr double f_rc = 24.0 * kLjEps * (2.0 * inv_rc6 * inv_rc6 - inv_rc6) / kLjRcut;

  u_pair = u_raw - u_rc + f_rc * (r - kLjRcut);
  f_over_r = (f_raw_mag - f_rc) / r;
}

}  // namespace

MolecularDynamicsLatticeSolver::MolecularDynamicsLatticeSolver(int nx, int ny, bool with_central_notch) {
  const int cols = std::clamp(nx, 4, 24);
  const int rows = std::clamp(ny, 4, 16);
  const double a = kLjReq;
  const double dy = a * 0.8660254037844386;

  init_length_ = static_cast<double>(cols - 1) * a;
  init_height_ = static_cast<double>(rows - 1) * dy;

  for (int r = 0; r < rows; ++r) {
    const double x_shift = (r % 2 == 1) ? (0.5 * a) : 0.0;
    for (int c = 0; c < cols; ++c) {
      // Optional 2-atom surface micro-notch on top center to seed Mode-I atomic cleavage
      if (with_central_notch && r >= rows - 2 && c == cols / 2) continue;
      MdAtom2D at{};
      at.x = static_cast<double>(c) * a + x_shift;
      at.y = static_cast<double>(r) * dy;
      at.pinned_left = (c == 0);
      at.pulled_right = (c == cols - 1);
      atoms_.push_back(at);
    }
  }
  double pe = 0.0, vir = 0.0;
  computePairForces(pe, vir, initial_bonds_);
}

void MolecularDynamicsLatticeSolver::computePairForces(
    double& out_pe,
    double& out_virial_xx,
    std::size_t& out_bonds) noexcept {
  out_pe = 0.0;
  out_virial_xx = 0.0;
  out_bonds = 0;
  for (auto& a : atoms_) {
    a.fx = 0.0;
    a.fy = 0.0;
  }
  const std::size_t n = atoms_.size();
  for (std::size_t i = 0; i < n; ++i) {
    for (std::size_t j = i + 1; j < n; ++j) {
      const double dx = atoms_[j].x - atoms_[i].x;
      const double dy = atoms_[j].y - atoms_[i].y;
      const double r2 = dx * dx + dy * dy;
      if (r2 < kBondBreakR * kBondBreakR) {
        ++out_bonds;
      }
      double u = 0.0, f_over_r = 0.0;
      ljShiftedForce(r2, u, f_over_r);
      out_pe += u;
      const double fx = f_over_r * dx;
      const double fy = f_over_r * dy;
      // Repulsive f_over_r > 0 pushes j away from i (+dx) and i away from j (-dx)
      atoms_[i].fx -= fx;
      atoms_[i].fy -= fy;
      atoms_[j].fx += fx;
      atoms_[j].fy += fy;
      // Atomic tensile Virial contribution: +dx * (-fx) where attractive fx < 0 gives positive tension
      out_virial_xx += -dx * fx;
    }
  }
}

MdLatticeSummary MolecularDynamicsLatticeSolver::runNveRelaxation(
    int steps, double dt, double init_temp) {
  // Initialize zero-net-momentum thermal velocities deterministically
  const double v_scale = std::sqrt(std::max(0.0, init_temp));
  double sum_vx = 0.0, sum_vy = 0.0;
  for (std::size_t i = 0; i < atoms_.size(); ++i) {
    atoms_[i].vx = v_scale * std::sin(1.7 * static_cast<double>(i + 1));
    atoms_[i].vy = v_scale * std::cos(2.3 * static_cast<double>(i + 1));
    sum_vx += atoms_[i].vx;
    sum_vy += atoms_[i].vy;
  }
  const double inv_n = 1.0 / std::max(1.0, static_cast<double>(atoms_.size()));
  for (auto& a : atoms_) {
    a.vx -= sum_vx * inv_n;
    a.vy -= sum_vy * inv_n;
  }

  double pe = 0.0, vir_xx = 0.0;
  std::size_t bonds = 0;
  computePairForces(pe, vir_xx, bonds);
  double ke0 = 0.0;
  for (const auto& a : atoms_) ke0 += 0.5 * (a.vx * a.vx + a.vy * a.vy);
  const double e0 = ke0 + pe;

  for (int s = 0; s < std::max(1, steps); ++s) {
    // Symplectic Velocity-Verlet step: half-kick -> drift -> force -> half-kick
    for (auto& a : atoms_) {
      a.vx += 0.5 * a.fx * dt;
      a.vy += 0.5 * a.fy * dt;
      a.x += a.vx * dt;
      a.y += a.vy * dt;
    }
    computePairForces(pe, vir_xx, bonds);
    for (auto& a : atoms_) {
      a.vx += 0.5 * a.fx * dt;
      a.vy += 0.5 * a.fy * dt;
    }
    ++step_count_;
  }

  double ke = 0.0;
  for (const auto& a : atoms_) ke += 0.5 * (a.vx * a.vx + a.vy * a.vy);
  MdLatticeSummary sum{};
  sum.step_count = step_count_;
  sum.initial_total_energy = e0;
  sum.kinetic_energy = ke;
  sum.potential_energy = pe;
  sum.total_energy = ke + pe;
  sum.virial_stress_xx = vir_xx / std::max(1.0, init_length_ * init_height_);
  sum.intact_bonds = bonds;
  sum.broken_bonds = (initial_bonds_ > bonds) ? (initial_bonds_ - bonds) : 0;
  return sum;
}

MdLatticeSummary MolecularDynamicsLatticeSolver::stretchToFracture(
    double max_strain, int increments, int relax_steps) {
  const int incs = std::max(1, increments);
  const double d_eps = max_strain / static_cast<double>(incs);
  const double dt = 0.006;

  double pe = 0.0, vir_xx = 0.0;
  std::size_t bonds = 0;
  double peak_stress = 0.0;
  bool cracked = false;

  for (int inc = 1; inc <= incs; ++inc) {
    current_strain_ = static_cast<double>(inc) * d_eps;
    const double dx_step = d_eps * init_length_;
    for (auto& a : atoms_) {
      if (a.pulled_right) {
        a.x += dx_step;
      } else if (!a.pinned_left) {
        // Affine predictor keeps loading quasi-static
        a.x += dx_step * (a.x / std::max(1.0, init_length_ * (1.0 + current_strain_ - d_eps)));
      }
      a.vx = 0.0;
      a.vy = 0.0;
    }
    computePairForces(pe, vir_xx, bonds);
    for (int s = 0; s < std::max(5, relax_steps); ++s) {
      for (auto& a : atoms_) {
        if (a.pinned_left || a.pulled_right) continue;
        a.vx = 0.88 * a.vx + a.fx * dt;
        a.vy = 0.88 * a.vy + a.fy * dt;
        a.x += a.vx * dt;
        a.y += a.vy * dt;
      }
      computePairForces(pe, vir_xx, bonds);
      ++step_count_;
    }
    const double stress_xx = vir_xx / std::max(1.0, init_length_ * init_height_ * (1.0 + current_strain_));
    peak_stress = std::max(peak_stress, stress_xx);
    if (bonds + 4 < initial_bonds_ && stress_xx < 0.75 * peak_stress) {
      cracked = true;
    }
  }

  double ke = 0.0;
  for (const auto& a : atoms_) ke += 0.5 * (a.vx * a.vx + a.vy * a.vy);
  MdLatticeSummary sum{};
  sum.step_count = step_count_;
  sum.kinetic_energy = ke;
  sum.potential_energy = pe;
  sum.total_energy = ke + pe;
  sum.virial_stress_xx = vir_xx / std::max(1.0, init_length_ * init_height_ * (1.0 + current_strain_));
  sum.applied_strain = current_strain_;
  sum.intact_bonds = bonds;
  sum.broken_bonds = (initial_bonds_ > bonds) ? (initial_bonds_ - bonds) : 0;
  sum.nanocrack_nucleated = cracked || (sum.broken_bonds >= 5);
  return sum;
}

// ============================================================================
// 3. Ab-Initio DFT Cubic Stiffness -> Continuum VRH & Quantum Debye Phonons
// ============================================================================

DftUpscaledContinuumResult upscaleDftCubicTensor(const DftCubicCrystalSpec& spec) noexcept {
  DftUpscaledContinuumResult out{};
  const double c11 = spec.c11_gpa;
  const double c12 = spec.c12_gpa;
  const double c44 = spec.c44_gpa;

  // Exact Born mechanical stability criteria for cubic crystals
  out.born_stable = ((c11 - c12) > 0.0) && ((c11 + 2.0 * c12) > 0.0) && (c44 > 0.0);
  if (!out.born_stable) return out;

  // Voigt-Reuss-Hill (VRH) polycrystalline homogenization
  const double k_vrh = (c11 + 2.0 * c12) / 3.0;
  const double g_v = (c11 - c12 + 3.0 * c44) / 5.0;
  const double g_r = (5.0 * (c11 - c12) * c44) / (4.0 * c44 + 3.0 * (c11 - c12));
  const double g_vrh = 0.5 * (g_v + g_r);

  out.bulk_modulus_vrh_gpa = k_vrh;
  out.shear_modulus_vrh_gpa = g_vrh;
  out.youngs_modulus_vrh_gpa = (9.0 * k_vrh * g_vrh) / (3.0 * k_vrh + g_vrh);
  out.poissons_ratio_vrh = (3.0 * k_vrh - 2.0 * g_vrh) / (2.0 * (3.0 * k_vrh + g_vrh));
  out.zener_anisotropy = (2.0 * c44) / (c11 - c12);
  out.pugh_ductility_ratio = k_vrh / g_vrh;

  // Longitudinal, transverse, and Debye mean acoustic wave velocities
  const double rho = std::max(100.0, spec.density_kg_m3);
  const double k_pa = k_vrh * 1.0e9;
  const double g_pa = g_vrh * 1.0e9;
  out.v_longitudinal_m_s = std::sqrt((k_pa + (4.0 / 3.0) * g_pa) / rho);
  out.v_transverse_m_s = std::sqrt(g_pa / rho);
  const double v_m = std::pow(
      (1.0 / 3.0) * (2.0 / std::pow(out.v_transverse_m_s, 3) + 1.0 / std::pow(out.v_longitudinal_m_s, 3)),
      -1.0 / 3.0);

  // CODATA 2022 constants for acoustic Debye temperature Theta_D
  constexpr double kPlanck = 6.62607015e-34;
  constexpr double kBoltzmann = 1.380649e-23;
  constexpr double kAvogadro = 6.02214076e23;
  constexpr double kGasR = 8.31446261815324;
  const double m_mol = std::max(1e-3, spec.molar_mass_kg_mol);
  const double n_density = (rho / m_mol) * kAvogadro;  // atoms / m^3
  out.debye_temp_k = (kPlanck / kBoltzmann) * std::cbrt((3.0 * n_density) / (4.0 * std::numbers::pi)) * v_m;

  // Quantum Debye phonon molar heat capacity C_v(T) via composite Simpson quadrature
  const double T = std::max(1.0, spec.temperature_k);
  const double x_d = std::min(80.0, out.debye_temp_k / T);
  constexpr int kN = 80;
  const double h = x_d / static_cast<double>(kN);
  double integral = 0.0;
  for (int i = 1; i <= kN; ++i) {
    const double x = static_cast<double>(i) * h;
    double val = 0.0;
    if (x < 60.0) {
      const double ex = std::exp(x);
      const double em1 = ex - 1.0;
      val = (x * x * x * x * ex) / (em1 * em1);
    }
    const double w = (i == kN) ? 1.0 : ((i % 2 == 1) ? 4.0 : 2.0);
    integral += w * val;
  }
  integral *= (h / 3.0);
  out.cv_molar_j_molk = 9.0 * kGasR * std::pow(T / out.debye_temp_k, 3) * integral;
  out.cp_mass_j_kgk = out.cv_molar_j_molk / m_mol;
  return out;
}

}  // namespace ms
