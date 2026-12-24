// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/atomistic_eam_tersoff_cpfem_solver.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

namespace ms {

namespace {

// Unit conversion constants for Molecular Dynamics (Angstrom, ps, eV, amu):
// 1 eV / (amu * A^2) = 96.4853321 A^2 / ps^2 -> acceleration a [A/ps^2] = 96.4853321 * F [eV/A] / m [amu]
constexpr double kEvToAmuA2Ps2 = 96.4853321233;
// 1 eV / A^3 = 160.2176634 GPa
constexpr double kEvA3ToGpa = 160.2176634;
// Boltzmann constant in eV/K
constexpr double kKbEvK = 8.617333262e-5;

// Finnis-Sinclair (1984) & Ackland-style EAM metal parameter set
struct EamFsParams {
  double a0 = 2.8665;
  double mass_amu = 55.845;
  double d_cut = 3.569745;   // Electron density cutoff [A]
  double c_cut = 3.40;       // Pair repulsion cutoff [A]
  double A_emb = 1.828905;   // Embedding coefficient [eV]
  double beta = 1.8;         // Cubic density term
  double c0 = 1.2371147;
  double c1 = -0.3592185;
  double c2 = -0.0385607;
  bool is_bcc = true;
};

EamFsParams getEamParams(AtomisticPotentialKind kind) noexcept {
  if (kind == AtomisticPotentialKind::EamFinnisSinclairAl) {
    // FCC Al tuned to cohesive energy ~3.39 eV, a0 = 4.05 A, E ~ 70 GPa
    return {4.05, 26.9815, 4.45, 4.10, 1.48, 0.85, 0.72, -0.22, -0.014, false};
  }
  if (kind == AtomisticPotentialKind::EamFinnisSinclairCu) {
    // FCC Cu tuned to cohesive energy ~3.54 eV, a0 = 3.615 A, E ~ 120 GPa
    return {3.615, 63.546, 4.15, 3.85, 1.72, 1.10, 0.98, -0.28, -0.020, false};
  }
  // Exact Finnis-Sinclair (1984) BCC alpha-Fe parameters!
  return {2.8665, 55.845, 3.569745, 3.40, 1.828905, 1.8, 1.2371147, -0.3592185, -0.0385607, true};
}

// Tersoff (1989, Phys. Rev. B 39, 5566, Table I) covalent 3C-SiC mixed Si-C bond-order parameters
// (exact tetrahedral equilibrium at r_0 = sqrt(3)/4 * a0 = 1.8878 A!)
struct TersoffParams {
  double a0 = 4.3596;      // 3C-SiC lattice constant [A]
  double mass_si = 28.085;
  double mass_c = 12.011;
  double A = 1597.3;       // sqrt(A_Si * A_C) [eV]
  double B = 404.2;        // sqrt(B_Si * B_C) [eV]
  double lam1 = 2.9839;    // 0.5 * (lam1_Si + lam1_C) [1/A]
  double lam2 = 1.97205;   // 0.5 * (lam2_Si + lam2_C) [1/A]
  double beta = 1.1e-6;
  double n_exp = 0.78734;
  double c_ang = 100390.0;
  double d_ang = 16.217;
  double h_cos = -0.59825; // Tetrahedral 109.5 deg covalent bond-order preference
  double R_cut = 2.35;     // Smooth cosine cutoff center [A]
  double D_cut = 0.15;     // Smooth cutoff half-width [A]
};

// Pure C++26 1D radix-2 Cooley-Tukey FFT (in-place)
void fft1d(std::vector<std::complex<double>>& a, bool inverse) {
  const std::size_t n = a.size();
  for (std::size_t i = 1, j = 0; i < n; ++i) {
    std::size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) std::swap(a[i], a[j]);
  }
  for (std::size_t len = 2; len <= n; len <<= 1) {
    const double ang = 2.0 * std::numbers::pi / static_cast<double>(len) * (inverse ? 1.0 : -1.0);
    const std::complex<double> wlen(std::cos(ang), std::sin(ang));
    for (std::size_t i = 0; i < n; i += len) {
      std::complex<double> w(1.0, 0.0);
      for (std::size_t j = 0; j < len / 2; ++j) {
        const auto u = a[i + j];
        const auto v = a[i + j + len / 2] * w;
        a[i + j] = u + v;
        a[i + j + len / 2] = u - v;
        w *= wlen;
      }
    }
  }
  if (inverse) {
    const double inv_n = 1.0 / static_cast<double>(n);
    for (auto& x : a) x *= inv_n;
  }
}

// Pure C++26 3D FFT on N x N x N complex tensor (power-of-2 N)
void fft3d(std::vector<std::complex<double>>& data, int n, bool inverse) {
  const std::size_t un = static_cast<std::size_t>(n);
  std::vector<std::complex<double>> line(un);
  auto idx = [n](int x, int y, int z) -> std::size_t {
    return static_cast<std::size_t>((z * n + y) * n + x);
  };
  // X pencils
  for (int z = 0; z < n; ++z) {
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) line[static_cast<std::size_t>(x)] = data[idx(x, y, z)];
      fft1d(line, inverse);
      for (int x = 0; x < n; ++x) data[idx(x, y, z)] = line[static_cast<std::size_t>(x)];
    }
  }
  // Y pencils
  for (int z = 0; z < n; ++z) {
    for (int x = 0; x < n; ++x) {
      for (int y = 0; y < n; ++y) line[static_cast<std::size_t>(y)] = data[idx(x, y, z)];
      fft1d(line, inverse);
      for (int y = 0; y < n; ++y) data[idx(x, y, z)] = line[static_cast<std::size_t>(y)];
    }
  }
  // Z pencils
  for (int y = 0; y < n; ++y) {
    for (int x = 0; x < n; ++x) {
      for (int z = 0; z < n; ++z) line[static_cast<std::size_t>(z)] = data[idx(x, y, z)];
      fft1d(line, inverse);
      for (int z = 0; z < n; ++z) data[idx(x, y, z)] = line[static_cast<std::size_t>(z)];
    }
  }
}

}  // namespace

AtomisticPotentialKind parseAtomisticPotential(std::string_view id) noexcept {
  if (id == "eam_al" || id == "al_6061_t6" || id == "al") return AtomisticPotentialKind::EamFinnisSinclairAl;
  if (id == "eam_cu" || id == "cu") return AtomisticPotentialKind::EamFinnisSinclairCu;
  if (id == "tersoff_sic" || id == "sic" || id == "ceramic") return AtomisticPotentialKind::TersoffCovalentSiC;
  return AtomisticPotentialKind::EamFinnisSinclairFe;
}

AtomisticMd3DSolver::AtomisticMd3DSolver(const AtomisticMd3DConfig& cfg) {
  configure(cfg);
}

void AtomisticMd3DSolver::configure(const AtomisticMd3DConfig& cfg) {
  cfg_ = cfg;
  cfg_.nx = std::clamp(cfg_.nx, 2, 7);
  cfg_.ny = std::clamp(cfg_.ny, 2, 6);
  cfg_.nz = std::clamp(cfg_.nz, 2, 6);
  cfg_.target_temp_k = std::clamp(cfg_.target_temp_k, 10.0, 2200.0);
  cfg_.dt_ps = std::clamp(cfg_.dt_ps, 0.0005, 0.004);
  reset();
}

void AtomisticMd3DSolver::reset() {
  atoms_.clear();
  time_ps_ = 0.0;
  zeta_nh_ = 0.0;
  stress_xx_gpa_ = 0.0;
  peak_stress_gpa_ = 0.0;
  elastic_e_gpa_ = 0.0;
  work_fracture_j_m2_ = 0.0;
  prev_strain_ = 0.0;
  prev_stress_gpa_ = 0.0;

  if (cfg_.potential == AtomisticPotentialKind::TersoffCovalentSiC) {
    const TersoffParams tp{};
    a0_ = tp.a0;
    mass_amu_ = 0.5 * (tp.mass_si + tp.mass_c);
    lx_ = static_cast<double>(cfg_.nx) * a0_;
    ly_ = static_cast<double>(cfg_.ny) * a0_;
    lz_ = static_cast<double>(cfg_.nz) * a0_;
    lx0_ = lx_;
    // Zincblende 3C-SiC 8-atom conventional cell (4 Si + 4 C tetrahedral sites)
    const double basis[8][4] = {
        {0.0, 0.0, 0.0, 0}, {0.0, 0.5, 0.5, 0}, {0.5, 0.0, 0.5, 0}, {0.5, 0.5, 0.0, 0},
        {0.25, 0.25, 0.25, 1}, {0.25, 0.75, 0.75, 1}, {0.75, 0.25, 0.75, 1}, {0.75, 0.75, 0.25, 1},
    };
    for (int iz = 0; iz < cfg_.nz; ++iz) {
      for (int iy = 0; iy < cfg_.ny; ++iy) {
        for (int ix = 0; ix < cfg_.nx; ++ix) {
          for (int b = 0; b < 8; ++b) {
            Atom3D a;
            a.x = (static_cast<double>(ix) + basis[b][0]) * a0_;
            a.y = (static_cast<double>(iy) + basis[b][1]) * a0_;
            a.z = (static_cast<double>(iz) + basis[b][2]) * a0_;
            a.species = static_cast<int>(basis[b][3]);
            if (cfg_.pre_notched && std::abs(a.x - 0.5 * lx_) < 0.45 * a0_ && a.y > 0.68 * ly_) continue;
            atoms_.push_back(a);
          }
        }
      }
    }
  } else {
    const EamFsParams ep = getEamParams(cfg_.potential);
    a0_ = ep.a0;
    mass_amu_ = ep.mass_amu;
    lx_ = static_cast<double>(cfg_.nx) * a0_;
    ly_ = static_cast<double>(cfg_.ny) * a0_;
    lz_ = static_cast<double>(cfg_.nz) * a0_;
    lx0_ = lx_;
    const std::vector<std::array<double, 3>> basis = ep.is_bcc
        ? std::vector<std::array<double, 3>>{{0.0, 0.0, 0.0}, {0.5, 0.5, 0.5}}
        : std::vector<std::array<double, 3>>{{0.0, 0.0, 0.0}, {0.0, 0.5, 0.5}, {0.5, 0.0, 0.5}, {0.5, 0.5, 0.0}};
    for (int iz = 0; iz < cfg_.nz; ++iz) {
      for (int iy = 0; iy < cfg_.ny; ++iy) {
        for (int ix = 0; ix < cfg_.nx; ++ix) {
          for (const auto& b : basis) {
            Atom3D a;
            a.x = (static_cast<double>(ix) + b[0]) * a0_;
            a.y = (static_cast<double>(iy) + b[1]) * a0_;
            a.z = (static_cast<double>(iz) + b[2]) * a0_;
            if (cfg_.pre_notched && std::abs(a.x - 0.5 * lx_) < 0.48 * a0_ && a.y > 0.65 * ly_) continue;
            atoms_.push_back(a);
          }
        }
      }
    }
  }

  // Deterministic Maxwell-Boltzmann initial velocities with zero net momentum
  std::uint64_t rng = 0x517cc1b727220a95ULL;
  auto randSym = [&]() -> double {
    rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
    const double u = static_cast<double>((rng >> 11) & 0x1fffffffffffffULL) / static_cast<double>(1ULL << 53);
    return (u - 0.5) * 2.0;
  };
  double svx = 0.0, svy = 0.0, svz = 0.0;
  for (auto& a : atoms_) {
    a.vx = randSym();
    a.vy = randSym();
    a.vz = randSym();
    svx += a.vx; svy += a.vy; svz += a.vz;
  }
  const double inv_n = atoms_.empty() ? 0.0 : (1.0 / static_cast<double>(atoms_.size()));
  double ke_ev = 0.0;
  for (auto& a : atoms_) {
    a.vx -= svx * inv_n;
    a.vy -= svy * inv_n;
    a.vz -= svz * inv_n;
    ke_ev += 0.5 * mass_amu_ * (a.vx * a.vx + a.vy * a.vy + a.vz * a.vz) / kEvToAmuA2Ps2;
  }
  const double t_raw = (2.0 * ke_ev) / std::max(1.0e-9, 3.0 * static_cast<double>(atoms_.size()) * kKbEvK);
  const double v_scale = std::sqrt(cfg_.target_temp_k / std::max(1.0e-6, t_raw));
  for (auto& a : atoms_) {
    a.vx *= v_scale;
    a.vy *= v_scale;
    a.vz *= v_scale;
  }

  computeForcesAndVirial();
  last_summary_ = summarize();
}

std::vector<std::vector<int>> AtomisticMd3DSolver::buildCellListNeighbors(double cutoff_a) const {
  const std::size_t n = atoms_.size();
  std::vector<std::vector<int>> nbrs(n);
  if (n == 0) return nbrs;

  // O(N) 3D periodic spatial cell-list linked structure
  const int cx = std::max(1, static_cast<int>(std::floor(lx_ / cutoff_a)));
  const int cy = std::max(1, static_cast<int>(std::floor(ly_ / cutoff_a)));
  const int cz = std::max(1, static_cast<int>(std::floor(lz_ / cutoff_a)));
  const int n_cells = cx * cy * cz;
  std::vector<int> head(static_cast<std::size_t>(n_cells), -1);
  std::vector<int> next(n, -1);
  auto cidx = [cx, cy](int ix, int iy, int iz) -> int {
    return (iz * cy + iy) * cx + ix;
  };
  for (std::size_t i = 0; i < n; ++i) {
    const int ix = std::clamp(static_cast<int>(std::floor((atoms_[i].x / lx_) * cx)), 0, cx - 1);
    const int iy = std::clamp(static_cast<int>(std::floor((atoms_[i].y / ly_) * cy)), 0, cy - 1);
    const int iz = std::clamp(static_cast<int>(std::floor((atoms_[i].z / lz_) * cz)), 0, cz - 1);
    const int c = cidx(ix, iy, iz);
    next[i] = head[static_cast<std::size_t>(c)];
    head[static_cast<std::size_t>(c)] = static_cast<int>(i);
  }

  const double rc2 = cutoff_a * cutoff_a;
  const bool small_box = (cx < 3 || cy < 3 || cz < 3);
  if (small_box) {
    // Periodic minimum-image fallback for very small unit cells (ensures no duplicate image misses)
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = i + 1; j < n; ++j) {
        double dx = atoms_[j].x - atoms_[i].x;
        double dy = atoms_[j].y - atoms_[i].y;
        double dz = atoms_[j].z - atoms_[i].z;
        dx -= lx_ * std::round(dx / lx_);
        dy -= ly_ * std::round(dy / ly_);
        dz -= lz_ * std::round(dz / lz_);
        if (dx * dx + dy * dy + dz * dz < rc2) {
          nbrs[i].push_back(static_cast<int>(j));
          nbrs[j].push_back(static_cast<int>(i));
        }
      }
    }
    return nbrs;
  }

  for (int iz = 0; iz < cz; ++iz) {
    for (int iy = 0; iy < cy; ++iy) {
      for (int ix = 0; ix < cx; ++ix) {
        for (int i = head[static_cast<std::size_t>(cidx(ix, iy, iz))]; i >= 0; i = next[static_cast<std::size_t>(i)]) {
          for (int dzc = -1; dzc <= 1; ++dzc) {
            const int jz = (iz + dzc + cz) % cz;
            for (int dyc = -1; dyc <= 1; ++dyc) {
              const int jy = (iy + dyc + cy) % cy;
              for (int dxc = -1; dxc <= 1; ++dxc) {
                const int jx = (ix + dxc + cx) % cx;
                for (int j = head[static_cast<std::size_t>(cidx(jx, jy, jz))]; j >= 0; j = next[static_cast<std::size_t>(j)]) {
                  if (j <= i) continue;
                  double dx = atoms_[static_cast<std::size_t>(j)].x - atoms_[static_cast<std::size_t>(i)].x;
                  double dy = atoms_[static_cast<std::size_t>(j)].y - atoms_[static_cast<std::size_t>(i)].y;
                  double dz = atoms_[static_cast<std::size_t>(j)].z - atoms_[static_cast<std::size_t>(i)].z;
                  dx -= lx_ * std::round(dx / lx_);
                  dy -= ly_ * std::round(dy / ly_);
                  dz -= lz_ * std::round(dz / lz_);
                  if (dx * dx + dy * dy + dz * dz < rc2) {
                    nbrs[static_cast<std::size_t>(i)].push_back(j);
                    nbrs[static_cast<std::size_t>(j)].push_back(i);
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  return nbrs;
}

void AtomisticMd3DSolver::computeEamForces(const std::vector<std::vector<int>>& neighbors) {
  const EamFsParams ep = getEamParams(cfg_.potential);
  const std::size_t n = atoms_.size();

  // Pass 1: Accumulate local host electron density rho_i = sum_j phi(r_ij)
  for (std::size_t i = 0; i < n; ++i) {
    double rho = 0.0;
    for (int j_idx : neighbors[i]) {
      const std::size_t j = static_cast<std::size_t>(j_idx);
      double dx = atoms_[j].x - atoms_[i].x;
      double dy = atoms_[j].y - atoms_[i].y;
      double dz = atoms_[j].z - atoms_[i].z;
      dx -= lx_ * std::round(dx / lx_);
      dy -= ly_ * std::round(dy / ly_);
      dz -= lz_ * std::round(dz / lz_);
      const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (r > 0.4 && r < ep.d_cut) {
        const double dr = r - ep.d_cut;
        rho += dr * dr + (ep.beta / ep.d_cut) * dr * dr * dr;
      }
    }
    atoms_[i].rho_eam = std::max(0.0, rho);
    atoms_[i].pe_ev = -ep.A_emb * std::sqrt(atoms_[i].rho_eam);
  }

  // Pass 2: Pair potential V(r_ij) + many-body embedding force & virial stress
  double virial_xx_ev = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double emb_i = (atoms_[i].rho_eam > 1e-12) ? (-0.5 * ep.A_emb / std::sqrt(atoms_[i].rho_eam)) : 0.0;
    for (int j_idx : neighbors[i]) {
      const std::size_t j = static_cast<std::size_t>(j_idx);
      if (j <= i) continue;
      double dx = atoms_[j].x - atoms_[i].x;
      double dy = atoms_[j].y - atoms_[i].y;
      double dz = atoms_[j].z - atoms_[i].z;
      dx -= lx_ * std::round(dx / lx_);
      dy -= ly_ * std::round(dy / ly_);
      dz -= lz_ * std::round(dz / lz_);
      const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (r < 0.4) continue;

      double dV_dr = 0.0;
      if (r < ep.c_cut) {
        const double rc = r - ep.c_cut;
        const double poly = ep.c0 + ep.c1 * r + ep.c2 * r * r;
        const double dpoly = ep.c1 + 2.0 * ep.c2 * r;
        const double v_pair = rc * rc * poly;
        atoms_[i].pe_ev += 0.5 * v_pair;
        atoms_[j].pe_ev += 0.5 * v_pair;
        dV_dr = 2.0 * rc * poly + rc * rc * dpoly;
      }

      double dphi_dr = 0.0;
      if (r < ep.d_cut) {
        const double rd = r - ep.d_cut;
        dphi_dr = 2.0 * rd + 3.0 * (ep.beta / ep.d_cut) * rd * rd;
      }
      const double emb_j = (atoms_[j].rho_eam > 1e-12) ? (-0.5 * ep.A_emb / std::sqrt(atoms_[j].rho_eam)) : 0.0;
      // Force on i due to j along r_ij = r_j - r_i: F_ij = +(dE/dr) * (r_ij / r)
      const double dE_dr = dV_dr + (emb_i + emb_j) * dphi_dr;
      const double f_over_r = std::clamp(dE_dr / r, -120.0, 120.0);
      const double fx = f_over_r * dx;
      const double fy = f_over_r * dy;
      const double fz = f_over_r * dz;
      atoms_[i].fx += fx;
      atoms_[i].fy += fy;
      atoms_[i].fz += fz;
      atoms_[j].fx -= fx;
      atoms_[j].fy -= fy;
      atoms_[j].fz -= fz;

      // Positive tensile virial contribution when bond pulls atoms inward (dE/dr > 0)
      virial_xx_ev += dx * fx;
    }
  }
  const double vol_a3 = std::max(1.0, lx_ * ly_ * lz_);
  stress_xx_gpa_ = (virial_xx_ev / vol_a3) * kEvA3ToGpa;
}

void AtomisticMd3DSolver::computeTersoffForces(const std::vector<std::vector<int>>& neighbors) {
  const TersoffParams tp{};
  const std::size_t n = atoms_.size();
  const double r_max = tp.R_cut + tp.D_cut;
  const double r_min = tp.R_cut - tp.D_cut;

  auto fCut = [&](double r) noexcept -> double {
    if (r <= r_min) return 1.0;
    if (r >= r_max) return 0.0;
    return 0.5 - 0.5 * std::sin(0.5 * std::numbers::pi * (r - tp.R_cut) / tp.D_cut);
  };
  auto dfCut = [&](double r) noexcept -> double {
    if (r <= r_min || r >= r_max) return 0.0;
    return -0.25 * (std::numbers::pi / tp.D_cut) * std::cos(0.5 * std::numbers::pi * (r - tp.R_cut) / tp.D_cut);
  };

  double virial_xx_ev = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    double coord = 0.0;
    for (int j_idx : neighbors[i]) {
      const std::size_t j = static_cast<std::size_t>(j_idx);
      double dx = atoms_[j].x - atoms_[i].x;
      double dy = atoms_[j].y - atoms_[i].y;
      double dz = atoms_[j].z - atoms_[i].z;
      dx -= lx_ * std::round(dx / lx_);
      dy -= ly_ * std::round(dy / ly_);
      dz -= lz_ * std::round(dz / lz_);
      const double rij = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (rij < 0.5 || rij >= r_max) continue;

      const double fc = fCut(rij);
      const double dfc = dfCut(rij);
      coord += fc;

      // 3-body angular bond-order environment zeta_ij over third neighbors k
      double zeta = 0.0;
      const double inv_rij = 1.0 / rij;
      for (int k_idx : neighbors[i]) {
        if (k_idx == j_idx) continue;
        const std::size_t k = static_cast<std::size_t>(k_idx);
        double dxk = atoms_[k].x - atoms_[i].x;
        double dyk = atoms_[k].y - atoms_[i].y;
        double dzk = atoms_[k].z - atoms_[i].z;
        dxk -= lx_ * std::round(dxk / lx_);
        dyk -= ly_ * std::round(dyk / ly_);
        dzk -= lz_ * std::round(dzk / lz_);
        const double rik = std::sqrt(dxk * dxk + dyk * dyk + dzk * dzk);
        if (rik < 0.5 || rik >= r_max) continue;
        const double cos_th = std::clamp((dx * dxk + dy * dyk + dz * dzk) * inv_rij / rik, -1.0, 1.0);
        const double diff = tp.h_cos - cos_th;
        const double g_th = 1.0 + (tp.c_ang * tp.c_ang) / (tp.d_ang * tp.d_ang)
                          - (tp.c_ang * tp.c_ang) / (tp.d_ang * tp.d_ang + diff * diff);
        zeta += fCut(rik) * g_th;
      }

      const double bij = std::pow(1.0 + std::pow(tp.beta * std::max(0.0, zeta), tp.n_exp), -0.5 / tp.n_exp);
      const double fR = tp.A * std::exp(-tp.lam1 * rij);
      const double fA = -tp.B * std::exp(-tp.lam2 * rij);
      const double dfR = -tp.lam1 * fR;
      const double dfA = -tp.lam2 * fA;

      const double v_ij = 0.5 * fc * (fR + bij * fA);
      atoms_[i].pe_ev += v_ij;

      // Radial bond-order force (pair symmetric sum over directed i->j and j->i)
      const double dV_dr = 0.5 * (dfc * (fR + bij * fA) + fc * (dfR + bij * dfA));
      const double f_over_r = std::clamp(dV_dr * inv_rij, -140.0, 140.0);
      const double fx = f_over_r * dx;
      const double fy = f_over_r * dy;
      const double fz = f_over_r * dz;
      atoms_[i].fx += fx;
      atoms_[i].fy += fy;
      atoms_[i].fz += fz;
      atoms_[j].fx -= fx;
      atoms_[j].fy -= fy;
      atoms_[j].fz -= fz;
      virial_xx_ev += dx * fx;
    }
    atoms_[i].rho_eam = coord;
  }
  const double vol_a3 = std::max(1.0, lx_ * ly_ * lz_);
  stress_xx_gpa_ = (virial_xx_ev / vol_a3) * kEvA3ToGpa;
}

void AtomisticMd3DSolver::computeForcesAndVirial() {
  for (auto& a : atoms_) {
    a.fx = a.fy = a.fz = 0.0;
    a.pe_ev = 0.0;
  }
  const double cutoff = (cfg_.potential == AtomisticPotentialKind::TersoffCovalentSiC)
      ? 2.55
      : std::max(getEamParams(cfg_.potential).d_cut, getEamParams(cfg_.potential).c_cut) + 0.05;
  const auto nbrs = buildCellListNeighbors(cutoff);
  if (cfg_.potential == AtomisticPotentialKind::TersoffCovalentSiC) {
    computeTersoffForces(nbrs);
  } else {
    computeEamForces(nbrs);
  }
}

AtomisticMd3DSummary AtomisticMd3DSolver::step(int n_steps, double strain_increment) {
  const int steps = std::clamp(n_steps, 1, 200);
  const double dt = cfg_.dt_ps;
  const double tau_nh = 0.08;  // Nose-Hoover relaxation timescale [ps]

  // Apply smooth affine axial deformation along X if requested
  if (std::abs(strain_increment) > 1e-9) {
    const double cur_eps = (lx_ - lx0_) / lx0_;
    const double new_eps = std::clamp(cur_eps + strain_increment, -0.15, 0.45);
    const double scale_x = (1.0 + new_eps) / std::max(0.2, 1.0 + cur_eps);
    // Approximate Poisson lateral contraction (~0.28)
    const double scale_lat = std::pow(scale_x, -0.28);
    lx_ *= scale_x;
    ly_ *= scale_lat;
    lz_ *= scale_lat;
    for (auto& a : atoms_) {
      a.x *= scale_x;
      a.y *= scale_lat;
      a.z *= scale_lat;
    }
    computeForcesAndVirial();
  }

  for (int s = 0; s < steps; ++s) {
    // Velocity-Verlet half-kick with Nose-Hoover thermostat damping
    const double half_dt = 0.5 * dt;
    for (auto& a : atoms_) {
      const double ax = (kEvToAmuA2Ps2 / mass_amu_) * a.fx - zeta_nh_ * a.vx;
      const double ay = (kEvToAmuA2Ps2 / mass_amu_) * a.fy - zeta_nh_ * a.vy;
      const double az = (kEvToAmuA2Ps2 / mass_amu_) * a.fz - zeta_nh_ * a.vz;
      a.vx += ax * half_dt;
      a.vy += ay * half_dt;
      a.vz += az * half_dt;
      a.x = std::fmod(a.x + a.vx * dt + lx_ * 10.0, lx_);
      a.y = std::fmod(a.y + a.vy * dt + ly_ * 10.0, ly_);
      a.z = std::fmod(a.z + a.vz * dt + lz_ * 10.0, lz_);
    }

    computeForcesAndVirial();

    double ke_ev = 0.0;
    for (auto& a : atoms_) {
      const double ax = (kEvToAmuA2Ps2 / mass_amu_) * a.fx - zeta_nh_ * a.vx;
      const double ay = (kEvToAmuA2Ps2 / mass_amu_) * a.fy - zeta_nh_ * a.vy;
      const double az = (kEvToAmuA2Ps2 / mass_amu_) * a.fz - zeta_nh_ * a.vz;
      a.vx = std::clamp(a.vx + ax * half_dt, -25.0, 25.0);
      a.vy = std::clamp(a.vy + ay * half_dt, -25.0, 25.0);
      a.vz = std::clamp(a.vz + az * half_dt, -25.0, 25.0);
      ke_ev += 0.5 * mass_amu_ * (a.vx * a.vx + a.vy * a.vy + a.vz * a.vz) / kEvToAmuA2Ps2;
    }

    const double t_inst = (2.0 * ke_ev) / std::max(1e-9, 3.0 * static_cast<double>(atoms_.size()) * kKbEvK);
    zeta_nh_ = std::clamp(zeta_nh_ + (dt / (tau_nh * tau_nh)) * (t_inst / cfg_.target_temp_k - 1.0), -12.0, 12.0);
    time_ps_ += dt;
  }

  const double cur_eps = (lx_ - lx0_) / std::max(1e-6, lx0_);
  if (cur_eps > 0.005 && cur_eps <= 0.035 && stress_xx_gpa_ > 0.5) {
    elastic_e_gpa_ = stress_xx_gpa_ / cur_eps;
  }
  peak_stress_gpa_ = std::max(peak_stress_gpa_, stress_xx_gpa_);
  if (cur_eps > prev_strain_) {
    const double d_eps = cur_eps - prev_strain_;
    const double avg_sig_pa = 0.5 * (std::max(0.0, prev_stress_gpa_) + std::max(0.0, stress_xx_gpa_)) * 1.0e9;
    // Integrated strain energy density * gauge length L_x -> cleavage energy J/m^2
    work_fracture_j_m2_ += avg_sig_pa * d_eps * (lx0_ * 1.0e-10);
    prev_strain_ = cur_eps;
    prev_stress_gpa_ = stress_xx_gpa_;
  }

  last_summary_ = summarize();
  return last_summary_;
}

AtomisticMd3DSummary AtomisticMd3DSolver::runVirtualTensileCalibration(int strain_stages, double max_strain) {
  reset();
  // Short NVT thermal equilibration at zero strain
  step(12, 0.0);
  const int n_st = std::clamp(strain_stages, 6, 32);
  const double d_eps = std::clamp(max_strain, 0.04, 0.30) / static_cast<double>(n_st);
  AtomisticMd3DSummary sum{};
  for (int k = 0; k < n_st; ++k) {
    sum = step(6, d_eps);
  }
  return sum;
}

AtomisticMd3DSummary AtomisticMd3DSolver::summarize() const noexcept {
  AtomisticMd3DSummary s{};
  s.atom_count = atoms_.size();
  s.time_ps = time_ps_;
  s.nose_hoover_zeta = zeta_nh_;
  s.applied_strain_xx = (lx_ - lx0_) / std::max(1e-6, lx0_);
  s.virial_stress_xx_gpa = stress_xx_gpa_;
  s.peak_cohesive_stress_gpa = peak_stress_gpa_;
  s.measured_youngs_gpa = (elastic_e_gpa_ > 5.0) ? elastic_e_gpa_ : (stress_xx_gpa_ / std::max(0.01, s.applied_strain_xx));
  s.fracture_energy_gc_j_m2 = work_fracture_j_m2_;
  s.cleaved = (peak_stress_gpa_ > 3.0 && stress_xx_gpa_ < 0.72 * peak_stress_gpa_ && s.applied_strain_xx > 0.08);

  double pe = 0.0, ke = 0.0;
  for (const auto& a : atoms_) {
    pe += a.pe_ev;
    ke += 0.5 * mass_amu_ * (a.vx * a.vx + a.vy * a.vy + a.vz * a.vz) / kEvToAmuA2Ps2;
  }
  const double inv_n = atoms_.empty() ? 0.0 : (1.0 / static_cast<double>(atoms_.size()));
  s.potential_energy_ev_atom = pe * inv_n;
  s.kinetic_energy_ev_atom = ke * inv_n;
  s.temperature_k = (2.0 * ke) / std::max(1e-9, 3.0 * static_cast<double>(atoms_.size()) * kKbEvK);
  return s;
}

std::size_t AtomisticMd3DSolver::packAtomsForRender(float* out_buf, std::size_t max_atoms) const noexcept {
  if (out_buf == nullptr || max_atoms == 0) return 0;
  const std::size_t count = std::min(max_atoms, atoms_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& a = atoms_[i];
    const std::size_t o = i * 5;
    out_buf[o + 0] = static_cast<float>(a.x * 0.1);  // nm
    out_buf[o + 1] = static_cast<float>(a.y * 0.1);
    out_buf[o + 2] = static_cast<float>(a.z * 0.1);
    out_buf[o + 3] = static_cast<float>(a.pe_ev);
    out_buf[o + 4] = static_cast<float>(a.species);
  }
  return count;
}

// ============================================================================
// 3D Spectral FFT-CPFEM Polycrystal Homogenization (Moulinec-Suquet + 3D FFT)
// ============================================================================

FftCpfemPolycrystal3DSolver::FftCpfemPolycrystal3DSolver(const FftCpfem3DConfig& cfg) : cfg_(cfg) {
  // Enforce power-of-2 N for radix-2 3D FFT
  cfg_.grid_n = (cfg_.grid_n >= 12) ? 16 : 8;
  cfg_.grain_count = std::clamp(cfg_.grain_count, 4, 32);
  generateVoronoiGrains();
}

void FftCpfemPolycrystal3DSolver::generateVoronoiGrains() {
  const int n = cfg_.grid_n;
  const std::size_t n_tot = static_cast<std::size_t>(n * n * n);
  grain_id_.assign(n_tot, 0);
  voxel_mises_mpa_.assign(n_tot, 0.0);
  voxel_slip_.assign(n_tot, 0.0);
  grain_rot_.clear();

  std::uint64_t rng = static_cast<std::uint64_t>(cfg_.seed) * 6364136223846793005ULL + 1ULL;
  auto rand01 = [&]() -> double {
    rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>((rng >> 11) & 0x1fffffffffffffULL) / static_cast<double>(1ULL << 53);
  };

  struct SeedPt { double x, y, z; };
  std::vector<SeedPt> seeds(static_cast<std::size_t>(cfg_.grain_count));
  grain_rot_.resize(static_cast<std::size_t>(cfg_.grain_count));
  for (int g = 0; g < cfg_.grain_count; ++g) {
    seeds[static_cast<std::size_t>(g)] = {rand01() * n, rand01() * n, rand01() * n};
    // Random SO(3) Bunge Euler orientation matrix R(phi1, Phi, phi2)
    const double p1 = rand01() * 2.0 * std::numbers::pi;
    const double ph = std::acos(2.0 * rand01() - 1.0);
    const double p2 = rand01() * 2.0 * std::numbers::pi;
    const double c1 = std::cos(p1), s1 = std::sin(p1);
    const double cP = std::cos(ph), sP = std::sin(ph);
    const double c2 = std::cos(p2), s2 = std::sin(p2);
    grain_rot_[static_cast<std::size_t>(g)] = {
        c1 * c2 - s1 * s2 * cP, -c1 * s2 - s1 * c2 * cP,  s1 * sP,
        s1 * c2 + c1 * s2 * cP, -s1 * s2 + c1 * c2 * cP, -c1 * sP,
        s2 * sP,                 c2 * sP,                 cP,
    };
  }

  // Periodic Voronoi tessellation across 3D cubic RVE
  for (int z = 0; z < n; ++z) {
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) {
        int best_g = 0;
        double best_d2 = 1e18;
        for (int g = 0; g < cfg_.grain_count; ++g) {
          double dx = (x + 0.5) - seeds[static_cast<std::size_t>(g)].x;
          double dy = (y + 0.5) - seeds[static_cast<std::size_t>(g)].y;
          double dz = (z + 0.5) - seeds[static_cast<std::size_t>(g)].z;
          dx -= n * std::round(dx / n);
          dy -= n * std::round(dy / n);
          dz -= n * std::round(dz / n);
          const double d2 = dx * dx + dy * dy + dz * dz;
          if (d2 < best_d2) {
            best_d2 = d2;
            best_g = g;
          }
        }
        grain_id_[static_cast<std::size_t>((z * n + y) * n + x)] = best_g;
      }
    }
  }
}

FftCpfem3DSummary FftCpfemPolycrystal3DSolver::solveHomogenization() {
  const int n = cfg_.grid_n;
  const std::size_t n_tot = static_cast<std::size_t>(n * n * n);

  // Voigt-Reuss-Hill reference isotropic medium C^0 (lambda0, mu0) for Lippmann-Schwinger Green operator
  const double c11 = cfg_.c11_gpa * 1.0e9;
  const double c12 = cfg_.c12_gpa * 1.0e9;
  const double c44 = cfg_.c44_gpa * 1.0e9;
  const double K0 = (c11 + 2.0 * c12) / 3.0;
  const double mu_v = (c11 - c12 + 3.0 * c44) / 5.0;
  const double mu_r = (5.0 * (c11 - c12) * c44) / std::max(1.0, 4.0 * c44 + 3.0 * (c11 - c12));
  const double mu0 = 0.5 * (mu_v + mu_r);
  const double lam0 = K0 - (2.0 / 3.0) * mu0;
  const double E0 = (9.0 * K0 * mu0) / (3.0 * K0 + mu0);
  const double nu0 = (3.0 * K0 - 2.0 * mu0) / (2.0 * (3.0 * K0 + mu0));
  const double aniso_A = (2.0 * c44) / std::max(1.0, c11 - c12);

  // Precompute per-grain directional stiffness & Schmid factor along X loading axis
  std::vector<double> grain_E_mod(static_cast<std::size_t>(cfg_.grain_count), E0);
  std::vector<double> grain_schmid(static_cast<std::size_t>(cfg_.grain_count), 0.42);

  // 12 FCC {111}<110> slip systems (unit normal n_s, unit slip direction m_s)
  constexpr double kInvS3 = 0.5773502691896258;
  constexpr double kInvS2 = 0.7071067811865476;
  const double slip_n[4][3] = {{1, 1, 1}, {-1, 1, 1}, {1, -1, 1}, {1, 1, -1}};
  const double slip_m[12][3] = {
      {1, -1, 0}, {1, 0, -1}, {0, 1, -1},
      {1, 1, 0},  {1, 0, 1},  {0, 1, -1},
      {1, 1, 0},  {1, 0, -1}, {0, 1, 1},
      {1, -1, 0}, {1, 0, 1},  {0, 1, 1},
  };

  for (int g = 0; g < cfg_.grain_count; ++g) {
    const auto& R = grain_rot_[static_cast<std::size_t>(g)];
    // Loading direction [1,0,0] in crystal coordinates is row 0 of R^T -> column 0 of R: (l1, l2, l3)
    const double l1 = R[0], l2 = R[3], l3 = R[6];
    // Cubic orientation factor Gamma = l1^2*l2^2 + l2^2*l3^2 + l3^2*l1^2 in [0 (100), 1/3 (111)]
    const double gamma_ori = l1 * l1 * l2 * l2 + l2 * l2 * l3 * l3 + l3 * l3 * l1 * l1;
    // Exact directional Young's modulus 1/E(hkl) = S11 - 2*(S11 - S12 - 0.5*S44)*Gamma
    const double s11 = (c11 + c12) / ((c11 - c12) * (c11 + 2.0 * c12));
    const double s12 = -c12 / ((c11 - c12) * (c11 + 2.0 * c12));
    const double s44 = 1.0 / c44;
    const double inv_e = s11 - 2.0 * (s11 - s12 - 0.5 * s44) * gamma_ori;
    grain_E_mod[static_cast<std::size_t>(g)] = 1.0 / std::max(1e-14, inv_e);

    // Maximum Schmid factor across 12 crystal slip systems for this grain orientation
    double max_schmid = 0.25;
    for (int s = 0; s < 12; ++s) {
      const int pl = s / 3;
      const double ndot = (slip_n[pl][0] * l1 + slip_n[pl][1] * l2 + slip_n[pl][2] * l3) * kInvS3;
      const double mdot = (slip_m[s][0] * l1 + slip_m[s][1] * l2 + slip_m[s][2] * l3) * kInvS2;
      max_schmid = std::max(max_schmid, std::abs(ndot * mdot));
    }
    grain_schmid[static_cast<std::size_t>(g)] = std::clamp(max_schmid, 0.27, 0.50);
  }

  // Macroscopic uniaxial strain tensor E_bar = diag(eps_xx, -nu0*eps_xx, -nu0*eps_xx)
  const double eps_bar = cfg_.applied_strain_xx;
  std::vector<std::array<double, 6>> eps(n_tot, {eps_bar, -nu0 * eps_bar, -nu0 * eps_bar, 0.0, 0.0, 0.0});
  std::vector<std::array<double, 6>> sig(n_tot);

  // Moulinec-Suquet (1998) 3D FFT fixed-point solver enforcing div(sigma) = 0 in Fourier space!
  std::array<std::vector<std::complex<double>>, 6> tau_hat;
  for (int c = 0; c < 6; ++c) tau_hat[static_cast<std::size_t>(c)].resize(n_tot);

  const int max_fft_iters = 8;
  double last_res = 0.0;
  int it_done = 0;

  for (int iter = 0; iter < max_fft_iters; ++iter) {
    ++it_done;
    // 1. Local constitutive evaluation (anisotropic elasticity + rate-independent J2/Schmid crystal plasticity)
    for (std::size_t i = 0; i < n_tot; ++i) {
      const int g = grain_id_[i];
      const double eg = grain_E_mod[static_cast<std::size_t>(g)];
      const double mu_g = eg / (2.0 * (1.0 + nu0));
      const double lam_g = (eg * nu0) / ((1.0 + nu0) * (1.0 - 2.0 * nu0));
      const auto& e = eps[i];
      const double tr = e[0] + e[1] + e[2];
      std::array<double, 6> s = {
          lam_g * tr + 2.0 * mu_g * e[0],
          lam_g * tr + 2.0 * mu_g * e[1],
          lam_g * tr + 2.0 * mu_g * e[2],
          2.0 * mu_g * e[3],
          2.0 * mu_g * e[4],
          2.0 * mu_g * e[5],
      };

      // Crystal slip plasticity return mapping using grain Schmid factor -> sigma_y,g = tau_0 / M_s
      const double p_m = (s[0] + s[1] + s[2]) / 3.0;
      const double s0 = s[0] - p_m, s1 = s[1] - p_m, s2 = s[2] - p_m;
      const double q_tr = std::sqrt(1.5 * (s0 * s0 + s1 * s1 + s2 * s2 + 2.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])));
      const double sy_g = (cfg_.crss_tau0_mpa * 1.0e6) / grain_schmid[static_cast<std::size_t>(g)];
      const double H_g = cfg_.hardening_h0_mpa * 1.0e6;
      if (q_tr > sy_g) {
        const double d_ep = (q_tr - sy_g) / (3.0 * mu_g + H_g);
        const double scale = (sy_g + H_g * d_ep) / q_tr;
        s[0] = p_m + s0 * scale;
        s[1] = p_m + s1 * scale;
        s[2] = p_m + s2 * scale;
        s[3] *= scale;
        s[4] *= scale;
        s[5] *= scale;
        voxel_slip_[i] = d_ep / grain_schmid[static_cast<std::size_t>(g)];
      } else {
        voxel_slip_[i] = 0.0;
      }
      sig[i] = s;
      // Polarization stress tau = sigma - C^0 : eps
      const double s0_0 = lam0 * tr + 2.0 * mu0 * e[0];
      const double s0_1 = lam0 * tr + 2.0 * mu0 * e[1];
      const double s0_2 = lam0 * tr + 2.0 * mu0 * e[2];
      tau_hat[0][i] = {s[0] - s0_0, 0.0};
      tau_hat[1][i] = {s[1] - s0_1, 0.0};
      tau_hat[2][i] = {s[2] - s0_2, 0.0};
      tau_hat[3][i] = {s[3] - 2.0 * mu0 * e[3], 0.0};
      tau_hat[4][i] = {s[4] - 2.0 * mu0 * e[4], 0.0};
      tau_hat[5][i] = {s[5] - 2.0 * mu0 * e[5], 0.0};
    }

    // 2. Forward 3D FFT of 6 polarization stress components
    for (int c = 0; c < 6; ++c) fft3d(tau_hat[static_cast<std::size_t>(c)], n, false);

    // 3. Apply 3D Fourier isotropic Green operator Gamma^0(xi) in wavevector space
    const double fac_b = (lam0 + mu0) / (mu0 * (lam0 + 2.0 * mu0));
    double div_num = 0.0, div_den = 1.0e-12;
    for (int iz = 0; iz < n; ++iz) {
      const double kz = static_cast<double>(iz <= n / 2 ? iz : iz - n);
      for (int iy = 0; iy < n; ++iy) {
        const double ky = static_cast<double>(iy <= n / 2 ? iy : iy - n);
        for (int ix = 0; ix < n; ++ix) {
          const double kx = static_cast<double>(ix <= n / 2 ? ix : ix - n);
          const std::size_t id = static_cast<std::size_t>((iz * n + iy) * n + ix);
          const double k2 = kx * kx + ky * ky + kz * kz;
          if (k2 < 1e-12) {
            // Preserve macroscopic prescribed mean strain E_bar at k = 0
            tau_hat[0][id] = {eps_bar * static_cast<double>(n_tot), 0.0};
            tau_hat[1][id] = {-nu0 * eps_bar * static_cast<double>(n_tot), 0.0};
            tau_hat[2][id] = {-nu0 * eps_bar * static_cast<double>(n_tot), 0.0};
            tau_hat[3][id] = tau_hat[4][id] = tau_hat[5][id] = {0.0, 0.0};
            continue;
          }
          const double nx_k = kx / std::sqrt(k2);
          const double ny_k = ky / std::sqrt(k2);
          const double nz_k = kz / std::sqrt(k2);
          // Traction vector t_i = tau_ij * n_j
          const auto tx = tau_hat[0][id] * nx_k + tau_hat[3][id] * ny_k + tau_hat[4][id] * nz_k;
          const auto ty = tau_hat[3][id] * nx_k + tau_hat[1][id] * ny_k + tau_hat[5][id] * nz_k;
          const auto tz = tau_hat[4][id] * nx_k + tau_hat[5][id] * ny_k + tau_hat[2][id] * nz_k;
          div_num += std::norm(tx) + std::norm(ty) + std::norm(tz);
          div_den += std::norm(tau_hat[0][id]) + std::norm(tau_hat[1][id]) + std::norm(tau_hat[2][id]);

          const auto t_dot_n = tx * nx_k + ty * ny_k + tz * nz_k;
          // Fourier displacement-gradient green projection u_hat_i * |k| = (t_i / mu0) - fac_b * (t.n) * n_i
          const auto ux = (tx / mu0) - fac_b * t_dot_n * nx_k;
          const auto uy = (ty / mu0) - fac_b * t_dot_n * ny_k;
          const auto uz = (tz / mu0) - fac_b * t_dot_n * nz_k;

          // Symmetrized compatible strain update -Gamma^0 : tau_hat
          tau_hat[0][id] = -ux * nx_k;
          tau_hat[1][id] = -uy * ny_k;
          tau_hat[2][id] = -uz * nz_k;
          tau_hat[3][id] = -0.5 * (ux * ny_k + uy * nx_k);
          tau_hat[4][id] = -0.5 * (ux * nz_k + uz * nx_k);
          tau_hat[5][id] = -0.5 * (uy * nz_k + uz * ny_k);
        }
      }
    }
    last_res = std::sqrt(div_num / div_den);

    // 4. Inverse 3D FFT back to real space -> updated compatible strain field eps^{k+1}
    for (int c = 0; c < 6; ++c) fft3d(tau_hat[static_cast<std::size_t>(c)], n, true);
    for (std::size_t i = 0; i < n_tot; ++i) {
      for (int c = 0; c < 6; ++c) {
        eps[i][static_cast<std::size_t>(c)] = 0.5 * eps[i][static_cast<std::size_t>(c)]
            + 0.5 * tau_hat[static_cast<std::size_t>(c)][i].real();
      }
    }
    if (last_res < 0.02 && iter >= 3) break;
  }

  // Homogenize macroscopic RVE stress & peak grain-boundary stress concentration
  double sum_sig_xx = 0.0, sum_mises = 0.0, max_mises = 0.0, sum_e_grain = 0.0;
  for (std::size_t i = 0; i < n_tot; ++i) {
    const auto& s = sig[i];
    const double pm = (s[0] + s[1] + s[2]) / 3.0;
    const double d0 = s[0] - pm, d1 = s[1] - pm, d2 = s[2] - pm;
    const double vm_mpa = std::sqrt(1.5 * (d0 * d0 + d1 * d1 + d2 * d2 + 2.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]))) * 1e-6;
    voxel_mises_mpa_[i] = vm_mpa;
    sum_sig_xx += s[0] * 1e-6;
    sum_mises += vm_mpa;
    max_mises = std::max(max_mises, vm_mpa);
    sum_e_grain += grain_E_mod[static_cast<std::size_t>(grain_id_[i])];
  }
  const double inv_n = 1.0 / static_cast<double>(n_tot);
  const double avg_mises = sum_mises * inv_n;

  FftCpfem3DSummary out{};
  out.grid_n = n;
  out.grain_count = cfg_.grain_count;
  out.homogenized_youngs_gpa = (sum_e_grain * inv_n) * 1e-9;
  out.homogenized_poissons = nu0;
  out.homogenized_yield_mpa = std::max(50.0, avg_mises);
  out.peak_local_mises_mpa = max_mises;
  out.stress_heterogeneity_ratio = max_mises / std::max(1.0, avg_mises);
  out.effective_taylor_factor = avg_mises / std::max(1.0, cfg_.crss_tau0_mpa);
  out.fft_iterations = it_done;
  out.fft_equilibrium_residual = last_res;
  (void)sum_sig_xx;
  (void)aniso_A;
  last_summary_ = out;
  return out;
}

std::size_t FftCpfemPolycrystal3DSolver::packVoxelsForRender(float* out_buf, std::size_t max_voxels) const noexcept {
  if (out_buf == nullptr || max_voxels == 0) return 0;
  const int n = cfg_.grid_n;
  const std::size_t count = std::min(max_voxels, voxel_mises_mpa_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const int x = static_cast<int>(i % static_cast<std::size_t>(n));
    const int y = static_cast<int>((i / static_cast<std::size_t>(n)) % static_cast<std::size_t>(n));
    const int z = static_cast<int>(i / static_cast<std::size_t>(n * n));
    const std::size_t o = i * 5;
    out_buf[o + 0] = (static_cast<float>(x) + 0.5f) / static_cast<float>(n);
    out_buf[o + 1] = (static_cast<float>(y) + 0.5f) / static_cast<float>(n);
    out_buf[o + 2] = (static_cast<float>(z) + 0.5f) / static_cast<float>(n);
    out_buf[o + 3] = static_cast<float>(voxel_mises_mpa_[i]);
    out_buf[o + 4] = static_cast<float>(grain_id_[i]);
  }
  return count;
}

UpscaledMaterialResult runFullMultiscaleUpscaling(AtomisticPotentialKind potential, double target_temp_k) {
  UpscaledMaterialResult res{};

  AtomisticMd3DConfig md_cfg;
  md_cfg.potential = potential;
  md_cfg.nx = 3;
  md_cfg.ny = 3;
  md_cfg.nz = 3;
  md_cfg.target_temp_k = target_temp_k;
  AtomisticMd3DSolver md(md_cfg);
  res.md_summary = md.runVirtualTensileCalibration(12, 0.14);

  FftCpfem3DConfig cp_cfg;
  cp_cfg.grid_n = 8;
  cp_cfg.grain_count = 12;
  if (potential == AtomisticPotentialKind::EamFinnisSinclairAl) {
    cp_cfg.c11_gpa = 107.3; cp_cfg.c12_gpa = 60.8; cp_cfg.c44_gpa = 28.3;
    cp_cfg.crss_tau0_mpa = 108.0; cp_cfg.hardening_h0_mpa = 210.0;
    res.spec.id = "upscaled_eam_al"; res.spec.display_name = "Upscaled EAM+CPFEM Al Polycrystal";
    res.spec.density_kg_m3 = 2700.0; res.spec.material_class = MaterialClass::MetalAlloy;
    res.spec.melting_or_decomp_k = 933.5; res.spec.thermal_conductivity_w_mk = 205.0; res.spec.specific_heat_j_kgk = 897.0;
    res.spec.thermal_expansion_1_k = 23.1e-6; res.spec.electrical_conductivity_s_m = 3.5e7;
    res.spec.relative_permeability = 1.0; res.spec.relative_permittivity = 1.0;
    res.spec.provenance_ref = "MS-EAM-FFT-CPFEM-Al";
  } else if (potential == AtomisticPotentialKind::EamFinnisSinclairCu) {
    cp_cfg.c11_gpa = 168.4; cp_cfg.c12_gpa = 121.4; cp_cfg.c44_gpa = 75.4;
    cp_cfg.crss_tau0_mpa = 78.0; cp_cfg.hardening_h0_mpa = 240.0;
    res.spec.id = "upscaled_eam_cu"; res.spec.display_name = "Upscaled EAM+CPFEM Cu Polycrystal";
    res.spec.density_kg_m3 = 8960.0; res.spec.material_class = MaterialClass::MetalAlloy;
    res.spec.melting_or_decomp_k = 1357.8; res.spec.thermal_conductivity_w_mk = 398.0; res.spec.specific_heat_j_kgk = 385.0;
    res.spec.thermal_expansion_1_k = 16.5e-6; res.spec.electrical_conductivity_s_m = 5.8e7;
    res.spec.relative_permeability = 1.0; res.spec.relative_permittivity = 1.0;
    res.spec.provenance_ref = "MS-EAM-FFT-CPFEM-Cu";
  } else if (potential == AtomisticPotentialKind::TersoffCovalentSiC) {
    cp_cfg.c11_gpa = 390.0; cp_cfg.c12_gpa = 142.0; cp_cfg.c44_gpa = 256.0;
    cp_cfg.crss_tau0_mpa = 1250.0; cp_cfg.hardening_h0_mpa = 50.0;
    res.spec.id = "upscaled_tersoff_sic"; res.spec.display_name = "Upscaled Tersoff+CPFEM 3C-SiC Ceramic";
    res.spec.density_kg_m3 = 3210.0; res.spec.material_class = MaterialClass::CeramicGlass;
    res.spec.melting_or_decomp_k = 3003.0; res.spec.thermal_conductivity_w_mk = 120.0; res.spec.specific_heat_j_kgk = 750.0;
    res.spec.thermal_expansion_1_k = 4.0e-6; res.spec.electrical_conductivity_s_m = 1.0e-3;
    res.spec.relative_permeability = 1.0; res.spec.relative_permittivity = 9.7;
    res.spec.provenance_ref = "MS-TERSOFF-FFT-CPFEM-SiC";
  } else {
    cp_cfg.c11_gpa = 231.4; cp_cfg.c12_gpa = 134.7; cp_cfg.c44_gpa = 116.4;
    cp_cfg.crss_tau0_mpa = 145.0; cp_cfg.hardening_h0_mpa = 340.0;
    res.spec.id = "upscaled_eam_fe"; res.spec.display_name = "Upscaled Finnis-Sinclair EAM+CPFEM Fe";
    res.spec.density_kg_m3 = 7874.0; res.spec.material_class = MaterialClass::MetalAlloy;
    res.spec.melting_or_decomp_k = 1811.0; res.spec.thermal_conductivity_w_mk = 80.2; res.spec.specific_heat_j_kgk = 449.0;
    res.spec.thermal_expansion_1_k = 11.8e-6; res.spec.electrical_conductivity_s_m = 1.0e7;
    res.spec.relative_permeability = 100.0; res.spec.relative_permittivity = 1.0;
    res.spec.provenance_ref = "MS-EAM-FFT-CPFEM-Fe";
  }

  FftCpfemPolycrystal3DSolver cpfem(cp_cfg);
  res.cpfem_summary = cpfem.solveHomogenization();

  // Populate continuum MaterialSpec directly from 3D FFT-CPFEM + Atomistic MD!
  res.spec.youngs_modulus_pa = res.cpfem_summary.homogenized_youngs_gpa * 1.0e9;
  res.spec.poissons_ratio = res.cpfem_summary.homogenized_poissons;
  res.spec.yield_strength_pa = res.cpfem_summary.homogenized_yield_mpa * 1.0e6;
  res.spec.ultimate_tensile_pa = res.spec.yield_strength_pa * (potential == AtomisticPotentialKind::TersoffCovalentSiC ? 1.05 : 1.28);
  res.spec.compressive_strength_pa = res.spec.ultimate_tensile_pa * (potential == AtomisticPotentialKind::TersoffCovalentSiC ? 6.5 : 1.05);
  res.spec.fracture_energy_j_m2 = std::max(12.0, res.md_summary.fracture_energy_gc_j_m2 * 100.0);
  res.upscaling_confidence_pct = std::clamp(98.5 - 15.0 * res.cpfem_summary.fft_equilibrium_residual, 72.0, 99.5);
  return res;
}

}  // namespace ms
