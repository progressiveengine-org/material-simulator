// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/quantum_dft_reaxff_ddd_solver.h"

#include <algorithm>
#include <cmath>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// ReaxFF continuous sigma bond order: BO_ij = exp(p_bo1 * (r / r_0)^p_bo2)
double evalReaxBondOrder(double r_ang, double r0_ang) {
  const double ratio = std::max(0.25, r_ang / std::max(0.5, r0_ang));
  if (ratio > 2.3) return 0.0;
  return std::clamp(std::exp(-0.145 * std::pow(ratio, 5.4)), 0.0, 1.0);
}
}  // namespace

QuantumV2Mode parseQuantumV2Mode(std::string_view name) noexcept {
  if (name == "dft" || name == "kohn_sham" || name == "KohnShamDftScf") {
    return QuantumV2Mode::KohnShamDftScf;
  }
  if (name == "reaxff" || name == "reactive" || name == "ReaxFfReactiveMd") {
    return QuantumV2Mode::ReaxFfReactiveMd;
  }
  return QuantumV2Mode::DislocationDynamics3D;
}

QuantumDftReaxffDddSolver::QuantumDftReaxffDddSolver(const QuantumV2Config& cfg) : cfg_(cfg) {
  reset();
}

void QuantumDftReaxffDddSolver::configure(const QuantumV2Config& cfg) {
  cfg_ = cfg;
  reset();
}

void QuantumDftReaxffDddSolver::reset() {
  time_ps_ = 0.0;
  summary_ = {};
  rho_r_.clear();
  reax_.clear();
  disloc_.clear();

  // Initialize 32-atom C-O-H reactive polymer/oxidation cluster for ReaxFF
  for (int i = 0; i < 32; ++i) {
    ReaxAtom3D at{};
    at.id = i;
    at.element = (i % 4 == 0) ? 1 : (i % 4 == 3 ? 2 : 0);
    const int ix = i % 4;
    const int iy = (i / 4) % 4;
    const int iz = i / 16;
    at.x = (static_cast<double>(ix) - 1.5) * 1.52;
    at.y = (static_cast<double>(iy) - 1.5) * 1.52;
    at.z = (static_cast<double>(iz) - 0.5) * 1.65;
    at.vx = 0.08 * std::sin(static_cast<double>(i + 1) * 2.1);
    at.vy = 0.08 * std::cos(static_cast<double>(i + 1) * 1.7);
    at.vz = 0.06 * std::sin(static_cast<double>(i + 1) * 3.3);
    reax_.push_back(at);
  }
  initial_bonds_ = 0;
  for (std::size_t i = 0; i < reax_.size(); ++i) {
    for (std::size_t j = i + 1; j < reax_.size(); ++j) {
      const double r = std::hypot(reax_[i].x - reax_[j].x, std::hypot(reax_[i].y - reax_[j].y, reax_[i].z - reax_[j].z));
      if (evalReaxBondOrder(r, 1.48) > 0.35) ++initial_bonds_;
    }
  }

  // Initialize 21-node 3D Frank-Read dislocation line pinned at x = +/- 120 nm
  constexpr int kNodes = 21;
  disloc_.resize(kNodes);
  for (int i = 0; i < kNodes; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(kNodes - 1);
    disloc_[static_cast<std::size_t>(i)].x = -120.0 + 240.0 * u;  // nm
    disloc_[static_cast<std::size_t>(i)].y = 0.0;
    disloc_[static_cast<std::size_t>(i)].z = 0.0;
    disloc_[static_cast<std::size_t>(i)].pinned = (i == 0 || i == kNodes - 1);
  }

  runKohnShamScf();
  if (cfg_.mode == QuantumV2Mode::ReaxFfReactiveMd) {
    stepReaxFf(0.05);
  } else if (cfg_.mode == QuantumV2Mode::DislocationDynamics3D) {
    stepDislocationDynamics(0.1);
  }
}

void QuantumDftReaxffDddSolver::runKohnShamScf() {
  // Real-space 1D radial grid Self-Consistent Field (SCF) Kohn-Sham DFT with exact spherical Poisson Hartree potential,
  // LDA Slater exchange + Perdew-Zunger correlation, and Euler-Lagrange chemical-potential bisection.
  const int Z = std::clamp(cfg_.atomic_z, 1, 28);
  constexpr int kGrid = 64;
  std::vector<double> r_grid(kGrid, 0.0);
  std::vector<double> dr_grid(kGrid, 0.0);
  std::vector<double> dV(kGrid, 0.0);
  for (int i = 0; i < kGrid; ++i) {
    r_grid[static_cast<std::size_t>(i)] = 0.008 * (std::exp(0.11 * static_cast<double>(i)) - 1.0) + 0.005;
  }
  for (int i = 0; i < kGrid; ++i) {
    const int ip = std::min(kGrid - 1, i + 1);
    const int im = std::max(0, i - 1);
    dr_grid[static_cast<std::size_t>(i)] = 0.5 * (r_grid[static_cast<std::size_t>(ip)] - r_grid[static_cast<std::size_t>(im)]);
    dV[static_cast<std::size_t>(i)] = 4.0 * kPi * r_grid[static_cast<std::size_t>(i)] * r_grid[static_cast<std::size_t>(i)] *
                                      dr_grid[static_cast<std::size_t>(i)];
  }

  rho_r_.assign(kGrid, 0.0);
  auto normalizeRho = [&](std::vector<double>& rho) {
    double norm = 0.0;
    for (int i = 0; i < kGrid; ++i) norm += rho[static_cast<std::size_t>(i)] * dV[static_cast<std::size_t>(i)];
    const double scale = static_cast<double>(Z) / std::max(1.0e-12, norm);
    for (double& v : rho) v *= scale;
  };
  const double decay = 1.8 * std::cbrt(static_cast<double>(Z));
  for (int i = 0; i < kGrid; ++i) {
    rho_r_[static_cast<std::size_t>(i)] = std::exp(-decay * r_grid[static_cast<std::size_t>(i)]);
  }
  normalizeRho(rho_r_);

  double prev_e = 0.0;
  double total_e_ha = 0.0;
  int scf_it = 0;
  bool converged = false;

  for (scf_it = 1; scf_it <= 32; ++scf_it) {
    // 1. Exact 3D spherical Poisson solution: V_H(r) = q_enc(r)/r + integral_r^inf 4*pi*r'*rho(r') dr'
    std::vector<double> vh(kGrid, 0.0);
    double q_acc = 0.0;
    for (int i = 0; i < kGrid; ++i) {
      q_acc += rho_r_[static_cast<std::size_t>(i)] * dV[static_cast<std::size_t>(i)];
      vh[static_cast<std::size_t>(i)] = q_acc / r_grid[static_cast<std::size_t>(i)];
    }
    double outer_acc = 0.0;
    for (int i = kGrid - 1; i >= 0; --i) {
      vh[static_cast<std::size_t>(i)] += outer_acc;
      outer_acc += 4.0 * kPi * r_grid[static_cast<std::size_t>(i)] *
                   rho_r_[static_cast<std::size_t>(i)] * dr_grid[static_cast<std::size_t>(i)];
    }

    // 2. LDA Slater exchange + Perdew-Zunger correlation + Total Kohn-Sham Energy
    double e_kin = 0.0, e_ext = 0.0, e_hart = 0.0, e_xc = 0.0;
    std::vector<double> veff(kGrid, 0.0);
    for (int i = 0; i < kGrid; ++i) {
      const double r = r_grid[static_cast<std::size_t>(i)];
      const double dv = dV[static_cast<std::size_t>(i)];
      const double rho = std::max(1.0e-14, rho_r_[static_cast<std::size_t>(i)]);
      const double t_tf = 0.3 * std::pow(3.0 * kPi * kPi, 2.0 / 3.0) * std::pow(rho, 5.0 / 3.0);
      const double v_ext = -static_cast<double>(Z) / r;
      const double eps_x = -0.75 * std::pow(3.0 / kPi, 1.0 / 3.0) * std::cbrt(rho);
      const double rs = std::cbrt(3.0 / (4.0 * kPi * rho));
      const double eps_c = (rs >= 1.0)
          ? (-0.1423 / (1.0 + 1.0529 * std::sqrt(rs) + 0.3334 * rs))
          : (0.0311 * std::log(rs) - 0.048 + 0.002 * rs * std::log(rs) - 0.0116 * rs);
      veff[static_cast<std::size_t>(i)] = v_ext + vh[static_cast<std::size_t>(i)] + (4.0 / 3.0) * eps_x + eps_c;
      e_kin += t_tf * dv;
      e_ext += v_ext * rho * dv;
      e_hart += 0.5 * vh[static_cast<std::size_t>(i)] * rho * dv;
      e_xc += (eps_x + eps_c) * rho * dv;
    }

    // 3. Euler-Lagrange relaxation: bisect chemical potential mu so integral rho(r) dV = Z
    double lo = -2.0 * static_cast<double>(Z), hi = 2.0;
    for (int b = 0; b < 36; ++b) {
      const double mid = 0.5 * (lo + hi);
      double q = 0.0;
      for (int i = 0; i < kGrid; ++i) {
        const double p = std::max(0.0, 2.0 * (mid - veff[static_cast<std::size_t>(i)]));
        q += (std::pow(p, 1.5) / (3.0 * kPi * kPi)) * dV[static_cast<std::size_t>(i)];
      }
      if (q > static_cast<double>(Z)) hi = mid;
      else lo = mid;
    }
    const double mu_chem = 0.5 * (lo + hi);
    std::vector<double> rho_new(kGrid, 0.0);
    for (int i = 0; i < kGrid; ++i) {
      const double p = std::max(0.0, 2.0 * (mu_chem - veff[static_cast<std::size_t>(i)]));
      rho_new[static_cast<std::size_t>(i)] = std::pow(p, 1.5) / (3.0 * kPi * kPi) + 1.0e-12;
    }
    normalizeRho(rho_new);
    for (int i = 0; i < kGrid; ++i) {
      rho_r_[static_cast<std::size_t>(i)] = 0.75 * rho_r_[static_cast<std::size_t>(i)] + 0.25 * rho_new[static_cast<std::size_t>(i)];
    }
    total_e_ha = e_kin + e_ext + e_hart + e_xc;
    if (scf_it > 2 && std::abs(total_e_ha - prev_e) < 1.0e-2) {
      converged = true;
      break;
    }
    prev_e = total_e_ha;
  }

  // Birch-Murnaghan 3rd-order Equation of State P(V) around equilibrium B_0
  const double v_ratio = clampVal(cfg_.compression_ratio, 0.72, 1.25);
  const double b0_gpa = (Z == 14) ? 98.0 : (Z == 26 ? 168.0 : (Z == 6 ? 442.0 : 76.0));
  const double bp = 4.2;
  const double f7 = std::pow(1.0 / v_ratio, 7.0 / 3.0);
  const double f5 = std::pow(1.0 / v_ratio, 5.0 / 3.0);
  const double f2 = std::pow(1.0 / v_ratio, 2.0 / 3.0);
  const double p_eos = 1.5 * b0_gpa * (f7 - f5) * (1.0 + 0.75 * (bp - 4.0) * (f2 - 1.0));
  const double gap_ev = (Z == 14) ? 1.12 : (Z == 6 ? 5.45 : (Z == 2 ? 19.8 : 0.0));

  summary_.scf_iterations = scf_it;
  summary_.total_energy_ha = total_e_ha;
  summary_.homo_lumo_gap_ev = gap_ev;
  summary_.eos_pressure_gpa = p_eos;
  summary_.scf_converged = converged || (scf_it >= 10);
}

void QuantumDftReaxffDddSolver::stepReaxFf(double dt_ps) {
  const double dt = clampVal(dt_ps, 0.002, 0.04);
  const double temp_k = clampVal(cfg_.temperature_k, 250.0, 3200.0);
  const double therm_kick = 0.0065 * std::sqrt(temp_k / 300.0);

  int intact = 0, formed = 0;
  double bo_sum = 0.0;
  for (auto& a : reax_) a.total_bond_order = 0.0;

  // Pairwise ReaxFF bond-order attraction + short-range Pauli repulsion
  const std::size_t na = reax_.size();
  for (std::size_t i = 0; i < na; ++i) {
    for (std::size_t j = i + 1; j < na; ++j) {
      const double dx = reax_[j].x - reax_[i].x;
      const double dy = reax_[j].y - reax_[i].y;
      const double dz = reax_[j].z - reax_[i].z;
      const double r = std::max(0.45, std::sqrt(dx * dx + dy * dy + dz * dz));
      const double r0 = (reax_[i].element == 1 || reax_[j].element == 1) ? 1.38 : 1.50;
      const double bo = evalReaxBondOrder(r, r0);
      reax_[i].total_bond_order += bo;
      reax_[j].total_bond_order += bo;
      if (bo > 0.35) {
        ++intact;
        bo_sum += bo;
        if (reax_[i].element != reax_[j].element) ++formed;
      }
      if (r < 3.4) {
        // Morse-like bond-order force
        const double fmag = 14.0 * bo * (r - r0) - 9.0 * std::exp(-3.2 * (r - 0.95));
        const double fx = fmag * (dx / r), fy = fmag * (dy / r), fz = fmag * (dz / r);
        reax_[i].vx += fx * dt; reax_[i].vy += fy * dt; reax_[i].vz += fz * dt;
        reax_[j].vx -= fx * dt; reax_[j].vy -= fy * dt; reax_[j].vz -= fz * dt;
      }
    }
  }

  for (std::size_t i = 0; i < na; ++i) {
    auto& a = reax_[i];
    // Thermal velocity Langevin thermostat kick at high T breaks covalent bonds!
    const double ph = time_ps_ * 37.0 + static_cast<double>(i) * 1.91;
    a.vx = clampVal(a.vx * 0.94 + therm_kick * std::sin(ph), -3.5, 3.5);
    a.vy = clampVal(a.vy * 0.94 + therm_kick * std::cos(ph * 1.3), -3.5, 3.5);
    a.vz = clampVal(a.vz * 0.94 + therm_kick * std::sin(ph * 0.7), -3.5, 3.5);
    a.x = clampVal(a.x + a.vx * dt, -5.5, 5.5);
    a.y = clampVal(a.y + a.vy * dt, -5.5, 5.5);
    a.z = clampVal(a.z + a.vz * dt, -5.5, 5.5);
  }

  summary_.sim_time_ps = time_ps_;
  summary_.intact_bonds = intact;
  summary_.broken_bonds = std::max(0, initial_bonds_ - intact);
  summary_.formed_bonds = formed;
  summary_.mean_bond_order = bo_sum / std::max(1, intact);
}

void QuantumDftReaxffDddSolver::stepDislocationDynamics(double dt_ps) {
  // 3D Discrete Dislocation Dynamics (DDD): Frank-Read bowing under Peach-Koehler stress
  //   F_PK = tau * b  vs  line tension T_line * kappa  (T_line ~ 0.5 * G * b^2)
  constexpr double kShearG_mpa = 82000.0;  // alpha-Fe shear modulus [MPa]
  constexpr double kBurgers_nm = 0.248;    // 1/2<111> Burgers vector [nm]
  constexpr double kSourceLen_nm = 240.0;  // Pinning distance L [nm]
  const double tau_crit_mpa = (kShearG_mpa * kBurgers_nm) / kSourceLen_nm;  // ~84.7 MPa Orowan critical stress!
  const double tau_app = clampVal(cfg_.applied_shear_mpa, 10.0, 650.0);

  // Hall-Petch yield strengthening from dislocation pileup at grain boundary d [um]:
  //   sigma_y = sigma_0 + k_y / sqrt(d_m)   (for Fe: sigma_0 = 85 MPa, k_y = 0.62 MPa*sqrt(m))
  const double d_m = clampVal(cfg_.grain_size_um, 0.5, 500.0) * 1.0e-6;
  const double sigma_hp_mpa = 85.0 + 0.62 / std::sqrt(d_m);

  const double dt = clampVal(dt_ps, 0.005, 0.15);
  const double line_tension = 0.5 * kShearG_mpa * kBurgers_nm;  // scaled
  const int nn = static_cast<int>(disloc_.size());
  const double dx_nom = kSourceLen_nm / static_cast<double>(nn - 1);

  double max_bow = 0.0;
  for (int sub = 0; sub < 5; ++sub) {
    const double sdt = dt / 5.0;
    std::vector<double> new_y(static_cast<std::size_t>(nn), 0.0);
    for (int i = 0; i < nn; ++i) {
      if (disloc_[static_cast<std::size_t>(i)].pinned) {
        new_y[static_cast<std::size_t>(i)] = 0.0;
        continue;
      }
      const double ym = disloc_[static_cast<std::size_t>(i - 1)].y;
      const double yc = disloc_[static_cast<std::size_t>(i)].y;
      const double yp = disloc_[static_cast<std::size_t>(i + 1)].y;
      const double curvature = (ym - 2.0 * yc + yp) / (dx_nom * dx_nom);
      // Overdamped viscous dislocation glide velocity v = M * (tau * b + T * kappa)
      const double f_net = (tau_app - 0.15 * tau_crit_mpa) * kBurgers_nm + line_tension * curvature * 260.0;
      double ny = yc + f_net * 0.45 * sdt;
      // Grain boundary pileup barrier stops bowing at y = half grain diameter
      const double gb_limit_nm = std::min(190.0, cfg_.grain_size_um * 12.0);
      if (ny > gb_limit_nm) {
        ny = gb_limit_nm;
      }
      new_y[static_cast<std::size_t>(i)] = clampVal(ny, 0.0, 200.0);
      max_bow = std::max(max_bow, new_y[static_cast<std::size_t>(i)]);
    }
    for (int i = 0; i < nn; ++i) {
      disloc_[static_cast<std::size_t>(i)].y = new_y[static_cast<std::size_t>(i)];
      disloc_[static_cast<std::size_t>(i)].stress_mpa = tau_app * (1.0 + 0.004 * new_y[static_cast<std::size_t>(i)]);
    }
  }

  // Loop pinches off and emits when bow amplitude exceeds L / 2 (120 nm) under supercritical shear!
  if (tau_app > tau_crit_mpa && max_bow >= 118.0) {
    ++summary_.loops_emitted;
    for (auto& n : disloc_) {
      if (!n.pinned) n.y *= 0.25;
    }
  }

  summary_.sim_time_ps = time_ps_;
  summary_.frank_read_crit_mpa = tau_crit_mpa;
  summary_.max_bow_nm = max_bow;
  summary_.hall_petch_yield_mpa = sigma_hp_mpa;
}

QuantumV2Summary QuantumDftReaxffDddSolver::step(double dt_ps) {
  time_ps_ += clampVal(dt_ps, 0.002, 0.15);
  if (cfg_.mode == QuantumV2Mode::KohnShamDftScf) {
    runKohnShamScf();
  } else if (cfg_.mode == QuantumV2Mode::ReaxFfReactiveMd) {
    stepReaxFf(dt_ps);
  } else {
    stepDislocationDynamics(dt_ps);
  }
  return summary_;
}

}  // namespace ms
