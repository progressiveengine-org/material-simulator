// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/mpm_3d_continuum_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

Mpm3DPreset parseMpm3DPreset(std::string_view preset_id) noexcept {
  if (preset_id == "glass_3d" || preset_id == "glass") return Mpm3DPreset::Glass3DShatter;
  if (preset_id == "taylor_3d" || preset_id == "crush") return Mpm3DPreset::Taylor3DCrush;
  return Mpm3DPreset::Armor3DPerforation;
}

namespace {

inline double det3x3(const std::array<double, 9>& M) noexcept {
  return M[0] * (M[4] * M[8] - M[5] * M[7]) -
         M[1] * (M[3] * M[8] - M[5] * M[6]) +
         M[2] * (M[3] * M[7] - M[4] * M[6]);
}

inline std::array<double, 9> matMul3(const std::array<double, 9>& A, const std::array<double, 9>& B) noexcept {
  std::array<double, 9> C{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      C[static_cast<std::size_t>(r * 3 + c)] =
          A[static_cast<std::size_t>(r * 3 + 0)] * B[static_cast<std::size_t>(0 * 3 + c)] +
          A[static_cast<std::size_t>(r * 3 + 1)] * B[static_cast<std::size_t>(1 * 3 + c)] +
          A[static_cast<std::size_t>(r * 3 + 2)] * B[static_cast<std::size_t>(2 * 3 + c)];
    }
  }
  return C;
}

}  // namespace

Svd3x3Result computeSvd3x3(const std::array<double, 9>& F) noexcept {
  // 1. Symmetric Gram matrix S = F^T * F
  double S[3][3]{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      S[i][j] = F[0 * 3 + i] * F[0 * 3 + j] +
                F[1 * 3 + i] * F[1 * 3 + j] +
                F[2 * 3 + i] * F[2 * 3 + j];
    }
  }

  // 2. Cyclic Jacobi eigendecomposition of symmetric 3x3 S = V * diag(lambda) * V^T
  double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  constexpr int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
  for (int sweep = 0; sweep < 8; ++sweep) {
    for (int pid = 0; pid < 3; ++pid) {
      const int p = pairs[pid][0];
      const int q = pairs[pid][1];
      const double spq = S[p][q];
      if (std::abs(spq) < 1e-15) continue;
      const double tau = (S[q][q] - S[p][p]) / (2.0 * spq);
      const double t = (tau >= 0.0)
          ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
          : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
      const double c = 1.0 / std::sqrt(1.0 + t * t);
      const double s = t * c;

      const double spp = S[p][p], sqq = S[q][q];
      S[p][p] = spp - t * spq;
      S[q][q] = sqq + t * spq;
      S[p][q] = S[q][p] = 0.0;
      const int r = 3 - p - q;
      const double srp = S[r][p], srq = S[r][q];
      S[r][p] = S[p][r] = c * srp - s * srq;
      S[r][q] = S[q][r] = s * srp + c * srq;

      for (int k = 0; k < 3; ++k) {
        const double vkp = V[k][p], vkq = V[k][q];
        V[k][p] = c * vkp - s * vkq;
        V[k][q] = s * vkp + c * vkq;
      }
    }
  }

  // 3. Sort descending by singular value and enforce det(V) = +1
  int ord[3] = {0, 1, 2};
  if (S[ord[0]][ord[0]] < S[ord[1]][ord[1]]) std::swap(ord[0], ord[1]);
  if (S[ord[1]][ord[1]] < S[ord[2]][ord[2]]) std::swap(ord[1], ord[2]);
  if (S[ord[0]][ord[0]] < S[ord[1]][ord[1]]) std::swap(ord[0], ord[1]);

  Svd3x3Result out{};
  for (int j = 0; j < 3; ++j) {
    out.sigma[static_cast<std::size_t>(j)] = std::sqrt(std::max(0.0, S[ord[j]][ord[j]]));
    for (int i = 0; i < 3; ++i) {
      out.V[static_cast<std::size_t>(i * 3 + j)] = V[i][ord[j]];
    }
  }
  if (det3x3(out.V) < 0.0) {
    out.V[2] = -out.V[2];
    out.V[5] = -out.V[5];
    out.V[8] = -out.V[8];
  }

  // 4. Construct right-handed U from B = F * V with Gram-Schmidt orthogonalization
  const auto B = matMul3(F, out.V);
  auto colNorm = [&](int c) {
    return std::sqrt(B[c] * B[c] + B[3 + c] * B[3 + c] + B[6 + c] * B[6 + c]);
  };
  double u0[3] = {1, 0, 0}, u1[3] = {0, 1, 0}, u2[3] = {0, 0, 1};
  const double n0 = colNorm(0);
  if (n0 > 1e-12) {
    u0[0] = B[0] / n0; u0[1] = B[3] / n0; u0[2] = B[6] / n0;
  }
  // Orthogonalize u1 against u0
  const double dot01 = B[1] * u0[0] + B[4] * u0[1] + B[7] * u0[2];
  double t1[3] = {B[1] - dot01 * u0[0], B[4] - dot01 * u0[1], B[7] - dot01 * u0[2]};
  double n1 = std::sqrt(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]);
  if (n1 > 1e-12) {
    u1[0] = t1[0] / n1; u1[1] = t1[1] / n1; u1[2] = t1[2] / n1;
  } else {
    // Pick arbitrary orthogonal axis to u0
    double ax[3] = {0, 0, 0};
    if (std::abs(u0[0]) < 0.9) ax[0] = 1.0; else ax[1] = 1.0;
    const double d = ax[0] * u0[0] + ax[1] * u0[1] + ax[2] * u0[2];
    t1[0] = ax[0] - d * u0[0]; t1[1] = ax[1] - d * u0[1]; t1[2] = ax[2] - d * u0[2];
    n1 = std::max(1e-12, std::sqrt(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]));
    u1[0] = t1[0] / n1; u1[1] = t1[1] / n1; u1[2] = t1[2] / n1;
  }
  // Right-handed u2 = u0 x u1 guarantees det(U) = +1
  u2[0] = u0[1] * u1[2] - u0[2] * u1[1];
  u2[1] = u0[2] * u1[0] - u0[0] * u1[2];
  u2[2] = u0[0] * u1[1] - u0[1] * u1[0];

  out.U = {u0[0], u1[0], u2[0],
           u0[1], u1[1], u2[1],
           u0[2], u1[2], u2[2]};
  if (det3x3(F) < 0.0) {
    out.sigma[2] = -out.sigma[2];
  }
  return out;
}

MlsMpm3DContinuumSolver::Phase3DProps MlsMpm3DContinuumSolver::phaseProps(Mpm3DPhase ph) noexcept {
  Phase3DProps p{};
  auto setLame = [&](double E, double nu) {
    p.mu = E / (2.0 * (1.0 + nu));
    p.lambda = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  };
  switch (ph) {
    case Mpm3DPhase::PenetratorWha:
      p.rho = 17600.0;
      setLame(340.0e9, 0.28);
      p.c0 = 4030.0; p.s_hug = 1.24; p.gamma0 = 1.54;
      p.yield_pa = 1350.0e6; p.tensile_cutoff_pa = 1500.0e6;
      p.cp = 134.0; p.t_melt_k = 1750.0; p.eps_f = 0.85;
      break;
    case Mpm3DPhase::RhaSteel:
      p.rho = 7850.0;
      setLame(205.0e9, 0.29);
      p.c0 = 4570.0; p.s_hug = 1.49; p.gamma0 = 1.93;
      p.yield_pa = 950.0e6; p.tensile_cutoff_pa = 1150.0e6;
      p.cp = 475.0; p.t_melt_k = 1793.0; p.eps_f = 0.62;
      break;
    case Mpm3DPhase::CeramicSiC:
      p.rho = 3160.0;
      setLame(380.0e9, 0.16);
      p.c0 = 8000.0; p.s_hug = 1.15; p.gamma0 = 1.10;
      p.yield_pa = 3900.0e6; p.tensile_cutoff_pa = 370.0e6;
      p.cp = 750.0; p.t_melt_k = 2800.0; p.eps_f = 0.08;
      p.brittle_jh2 = true;
      p.jh2_p_hel = 11.7e9; p.jh2_a = 0.96; p.jh2_b = 0.35; p.jh2_n = 0.65; p.jh2_m = 1.0;
      break;
    case Mpm3DPhase::TemperedGlass:
      p.rho = 2500.0;
      setLame(72.0e9, 0.22);
      p.c0 = 4500.0; p.s_hug = 1.20; p.gamma0 = 0.85;
      p.yield_pa = 950.0e6; p.tensile_cutoff_pa = 65.0e6;
      p.cp = 840.0; p.t_melt_k = 1200.0; p.eps_f = 0.035;
      p.brittle_jh2 = true;
      p.jh2_p_hel = 5.95e9; p.jh2_a = 0.93; p.jh2_b = 0.088; p.jh2_n = 0.77; p.jh2_m = 0.35;
      break;
    case Mpm3DPhase::Aluminum6061:
      p.rho = 2700.0;
      setLame(68.9e9, 0.33);
      p.c0 = 5350.0; p.s_hug = 1.34; p.gamma0 = 2.00;
      p.yield_pa = 324.0e6; p.tensile_cutoff_pa = 350.0e6;
      p.cp = 896.0; p.t_melt_k = 925.0; p.eps_f = 0.75;
      break;
  }
  return p;
}

MlsMpm3DContinuumSolver::MlsMpm3DContinuumSolver(const Mpm3DConfig& cfg) : cfg_(cfg) {
  configure(cfg);
}

void MlsMpm3DContinuumSolver::configure(const Mpm3DConfig& cfg) {
  cfg_ = cfg;
  cfg_.grid_nx = std::clamp(cfg_.grid_nx, 18, 40);
  cfg_.grid_ny = std::clamp(cfg_.grid_ny, 14, 32);
  cfg_.grid_nz = std::clamp(cfg_.grid_nz, 14, 32);
  cfg_.obliquity_deg = std::clamp(cfg_.obliquity_deg, 0.0, 65.0);
  cfg_.impact_velocity_m_s = std::clamp(cfg_.impact_velocity_m_s, 150.0, 2400.0);

  dx_m_ = cfg_.domain_x_m / static_cast<double>(cfg_.grid_nx);
  inv_dx_ = 1.0 / dx_m_;
  domain_y_m_ = dx_m_ * static_cast<double>(cfg_.grid_ny);
  domain_z_m_ = dx_m_ * static_cast<double>(cfg_.grid_nz);

  const std::size_t gsize = static_cast<std::size_t>(cfg_.grid_nx * cfg_.grid_ny * cfg_.grid_nz);
  grid_mass_.assign(gsize, 0.0);
  grid_vx_.assign(gsize, 0.0);
  grid_vy_.assign(gsize, 0.0);
  grid_vz_.assign(gsize, 0.0);
  reset();
}

void MlsMpm3DContinuumSolver::loadCustomParticles(std::vector<Mpm3DParticle> custom_particles, double domain_x_m) {
  cfg_.domain_x_m = std::clamp(domain_x_m, 0.15, 20.0);
  dx_m_ = cfg_.domain_x_m / static_cast<double>(cfg_.grid_nx);
  inv_dx_ = 1.0 / dx_m_;
  domain_y_m_ = dx_m_ * static_cast<double>(cfg_.grid_ny);
  domain_z_m_ = dx_m_ * static_cast<double>(cfg_.grid_nz);
  const std::size_t gsize = static_cast<std::size_t>(cfg_.grid_nx * cfg_.grid_ny * cfg_.grid_nz);
  grid_mass_.assign(gsize, 0.0);
  grid_vx_.assign(gsize, 0.0);
  grid_vy_.assign(gsize, 0.0);
  grid_vz_.assign(gsize, 0.0);
  particles_ = std::move(custom_particles);
  time_s_ = 0.0;
  peak_pressure_gpa_ = 0.0;
  target_back_x_ = 0.65 * cfg_.domain_x_m;
  init_v0_ = std::max(100.0, cfg_.impact_velocity_m_s);
}

void MlsMpm3DContinuumSolver::reset() {
  particles_.clear();
  time_s_ = 0.0;
  peak_pressure_gpa_ = 0.0;

  const double cx = 0.50 * cfg_.domain_x_m;
  const double cy = 0.50 * domain_y_m_;
  const double cz = 0.50 * domain_z_m_;
  target_back_x_ = cx;
  const double sp = (cfg_.mode == SimulationMode::HighPrecision) ? (0.58 * dx_m_) : (0.72 * dx_m_);

  auto addBlock = [&](double x0, double x1, double y0, double y1, double z0, double z1,
                      double vx, double vy, double vz, Mpm3DPhase ph, double rot_z_rad, bool clamp_rim) {
    const int nx = std::max(2, static_cast<int>(std::round((x1 - x0) / sp)));
    const int ny = std::max(2, static_cast<int>(std::round((y1 - y0) / sp)));
    const int nz = std::max(2, static_cast<int>(std::round((z1 - z0) / sp)));
    const double sx = (x1 - x0) / static_cast<double>(nx);
    const double sy = (y1 - y0) / static_cast<double>(ny);
    const double sz = (z1 - z0) / static_cast<double>(nz);
    const double vol = sx * sy * sz;
    const double rho = phaseProps(ph).rho;
    const double cs = std::cos(rot_z_rad);
    const double sn = std::sin(rot_z_rad);
    const double bx_mid = 0.5 * (x0 + x1);
    const double by_mid = 0.5 * (y0 + y1);

    for (int iz = 0; iz < nz; ++iz) {
      const double lz = z0 + (static_cast<double>(iz) + 0.5) * sz;
      for (int iy = 0; iy < ny; ++iy) {
        const double ly_raw = y0 + (static_cast<double>(iy) + 0.5) * sy;
        const bool rim = clamp_rim && (std::abs(ly_raw - by_mid) > 0.42 * (y1 - y0) ||
                                       std::abs(lz - cz) > 0.42 * (z1 - z0));
        for (int ix = 0; ix < nx; ++ix) {
          const double lx_raw = x0 + (static_cast<double>(ix) + 0.5) * sx;
          const double dxr = lx_raw - bx_mid;
          const double dyr = ly_raw - by_mid;
          const double wx = bx_mid + dxr * cs + dyr * sn;
          const double wy = by_mid - dxr * sn + dyr * cs;
          if (wx < 2.2 * dx_m_ || wx > static_cast<double>(cfg_.grid_nx - 3.2) * dx_m_) continue;
          if (wy < 2.2 * dx_m_ || wy > static_cast<double>(cfg_.grid_ny - 3.2) * dx_m_) continue;
          if (lz < 2.2 * dx_m_ || lz > static_cast<double>(cfg_.grid_nz - 3.2) * dx_m_) continue;
          Mpm3DParticle p{};
          p.x = wx; p.y = wy; p.z = lz;
          p.vx = vx; p.vy = vy; p.vz = vz;
          p.mass = vol * rho;
          p.vol0 = vol;
          p.phase = ph;
          p.clamped = rim;
          particles_.push_back(p);
          if (ph != Mpm3DPhase::PenetratorWha && std::abs(dyr) < 0.03 && std::abs(lz - cz) < 0.03) {
            target_back_x_ = std::max(target_back_x_, wx);
          }
        }
      }
    }
  };

  constexpr double kDeg = std::numbers::pi / 180.0;
  const double theta = cfg_.obliquity_deg * kDeg;

  if (cfg_.preset == Mpm3DPreset::Armor3DPerforation) {
    init_v0_ = cfg_.impact_velocity_m_s;
    // 3D Composite SiC Ceramic + RHA Steel target plate rotated by obliquity_deg
    const double h = 0.14;
    addBlock(cx - 0.028, cx - 0.008, cy - 0.5 * h, cy + 0.5 * h, cz - 0.5 * h, cz + 0.5 * h,
             0.0, 0.0, 0.0, Mpm3DPhase::CeramicSiC, theta, true);
    addBlock(cx - 0.008, cx + 0.026, cy - 0.5 * h, cy + 0.5 * h, cz - 0.5 * h, cz + 0.5 * h,
             0.0, 0.0, 0.0, Mpm3DPhase::RhaSteel, theta, true);
    // 3D Tungsten Heavy Alloy APFSDS penetrator rod flying along +X
    addBlock(cx - 0.125, cx - 0.042, cy - 0.011, cy + 0.011, cz - 0.011, cz + 0.011,
             init_v0_, 0.0, 0.0, Mpm3DPhase::PenetratorWha, 0.0, false);
  } else if (cfg_.preset == Mpm3DPreset::Glass3DShatter) {
    init_v0_ = std::min(cfg_.impact_velocity_m_s, 1050.0);
    const double h = 0.15;
    addBlock(cx - 0.024, cx + 0.024, cy - 0.5 * h, cy + 0.5 * h, cz - 0.5 * h, cz + 0.5 * h,
             0.0, 0.0, 0.0, Mpm3DPhase::TemperedGlass, theta, true);
    addBlock(cx - 0.095, cx - 0.045, cy - 0.013, cy + 0.013, cz - 0.013, cz + 0.013,
             init_v0_, 0.0, 0.0, Mpm3DPhase::PenetratorWha, 0.0, false);
  } else {
    // 3D Taylor Anvil Impact: Al 6061-T6 3D bar striking rigid -X anvil wall at x = 2.5*dx
    init_v0_ = std::min(cfg_.impact_velocity_m_s, 650.0);
    const double x_wall = 2.6 * dx_m_;
    addBlock(x_wall + 0.006, x_wall + 0.115, cy - 0.024, cy + 0.024, cz - 0.024, cz + 0.024,
             -init_v0_, 0.0, 0.0, Mpm3DPhase::Aluminum6061, 0.0, false);
  }
}

double MlsMpm3DContinuumSolver::computeStableDt() const noexcept {
  const double c_max = 11500.0 + init_v0_;
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.22 : 0.30;
  return cfl * dx_m_ / std::max(1000.0, c_max);
}

void MlsMpm3DContinuumSolver::stepSingle(double dt) {
  const int nx = cfg_.grid_nx, ny = cfg_.grid_ny, nz = cfg_.grid_nz;
  std::fill(grid_mass_.begin(), grid_mass_.end(), 0.0);
  std::fill(grid_vx_.begin(), grid_vx_.end(), 0.0);
  std::fill(grid_vy_.begin(), grid_vy_.end(), 0.0);
  std::fill(grid_vz_.begin(), grid_vz_.end(), 0.0);

  const double d_inv = 4.0 * inv_dx_ * inv_dx_;

  // 1. P2G: Exact 3x3 SVD -> 3D Mie-Gruneisen Shock EOS + 3D J2/JH-2 -> 27-node B-spline stencil
  for (auto& p : particles_) {
    const Phase3DProps pm = phaseProps(p.phase);

    // Update F_new = (I + dt * C) * F
    std::array<double, 9> A{};
    for (int i = 0; i < 9; ++i) A[static_cast<std::size_t>(i)] = dt * p.C[static_cast<std::size_t>(i)];
    A[0] += 1.0; A[4] += 1.0; A[8] += 1.0;
    const auto F_trial = matMul3(A, p.F);

    auto svd = computeSvd3x3(F_trial);
    double s0 = std::clamp(svd.sigma[0], 0.35, 2.8);
    double s1 = std::clamp(svd.sigma[1], 0.35, 2.8);
    double s2 = std::clamp(std::abs(svd.sigma[2]), 0.35, 2.8);

    double e0 = std::log(s0), e1 = std::log(s1), e2 = std::log(s2);
    const double em = (e0 + e1 + e2) / 3.0;
    const double d0 = e0 - em, d1 = e1 - em, d2 = e2 - em;
    const double dev_norm = std::sqrt(d0 * d0 + d1 * d1 + d2 * d2);

    const double J = std::clamp(s0 * s1 * s2, 0.25, 4.0);
    // True 3D Mie-Gruneisen Shock EOS under compression (J < 1); linear bulk tension for J >= 1
    double pressure = 0.0;
    if (J < 1.0) {
      const double mu_v = std::min(0.45, (1.0 / J) - 1.0);
      const double denom = std::max(0.25, 1.0 - (pm.s_hug - 1.0) * mu_v);
      pressure = (pm.rho * pm.c0 * pm.c0 * mu_v * (1.0 + (1.0 - 0.5 * pm.gamma0) * mu_v)) / (denom * denom);
    } else {
      const double bulk_k = pm.lambda + (2.0 / 3.0) * pm.mu;
      pressure = -bulk_k * std::log(J);
    }
    p.pressure_pa = pressure;
    peak_pressure_gpa_ = std::max(peak_pressure_gpa_, std::max(0.0, pressure) * 1.0e-9);

    double flow_y = pm.yield_pa;
    if (pm.brittle_jh2) {
      const double p_star = std::max(0.0, pressure / pm.jh2_p_hel);
      const double t_star = pm.tensile_cutoff_pa / pm.jh2_p_hel;
      const double s_int = pm.jh2_a * std::pow(p_star + t_star, pm.jh2_n);
      const double s_frc = pm.jh2_b * std::pow(std::max(1e-5, p_star), pm.jh2_m);
      flow_y = std::max(15.0e6, ((1.0 - p.damage) * s_int + p.damage * s_frc) * pm.yield_pa);
      if (pressure < -pm.tensile_cutoff_pa) {
        p.damage = std::min(1.0, p.damage + 0.55);
      }
    } else {
      const double t_star = std::clamp(
          (p.temperature_k - PhysicalInvariants::kDefaultAmbientK) /
              std::max(100.0, pm.t_melt_k - PhysicalInvariants::kDefaultAmbientK),
          0.0, 0.95);
      flow_y = std::max(30.0e6, pm.yield_pa * (1.0 - t_star) * (1.0 - 0.78 * p.damage));
      if (pressure < -pm.tensile_cutoff_pa) {
        p.damage = std::min(1.0, p.damage + 0.30);
      }
    }

    // Exact 3D J2 radial return in logarithmic strain space: 2*mu*||dev|| <= sqrt(2/3)*flow_y
    if (dev_norm > 1e-12) {
      constexpr double kSqrt2Over3 = 0.816496580927726;
      const double yield_dev = (kSqrt2Over3 * flow_y) / (2.0 * pm.mu);
      if (dev_norm > yield_dev) {
        const double d_ep = (dev_norm - yield_dev) * kSqrt2Over3;
        const double ratio = yield_dev / dev_norm;
        e0 = em + d0 * ratio;
        e1 = em + d1 * ratio;
        e2 = em + d2 * ratio;
        s0 = std::exp(e0); s1 = std::exp(e1); s2 = std::exp(e2);
        p.equiv_plastic_strain += d_ep;
        const double dT = (0.90 * flow_y * d_ep) / std::max(1e5, pm.rho * pm.cp);
        p.temperature_k = std::min(pm.t_melt_k - 10.0, p.temperature_k + dT);
        p.damage = std::min(1.0, p.damage + d_ep / std::max(0.015, pm.eps_f));
      }
    }

    // Reconstruct F = U * diag(s) * V^T
    std::array<double, 9> US{};
    for (int r = 0; r < 3; ++r) {
      US[static_cast<std::size_t>(r * 3 + 0)] = svd.U[static_cast<std::size_t>(r * 3 + 0)] * s0;
      US[static_cast<std::size_t>(r * 3 + 1)] = svd.U[static_cast<std::size_t>(r * 3 + 1)] * s1;
      US[static_cast<std::size_t>(r * 3 + 2)] = svd.U[static_cast<std::size_t>(r * 3 + 2)] * s2;
    }
    const std::array<double, 9> VT{svd.V[0], svd.V[3], svd.V[6], svd.V[1], svd.V[4], svd.V[7], svd.V[2], svd.V[5], svd.V[8]};
    p.F = matMul3(US, VT);

    // Principal Kirchhoff stress: tau_i = -J * P_MG + 2 * mu * dev_eps_i (degraded by damage)
    const double deg = 1.0 - (pm.brittle_jh2 ? 0.92 : 0.85) * p.damage;
    double p_eff = pressure;
    if (p.damage > 0.65 && p_eff < 0.0) p_eff *= 0.02;  // Fractured rubble carries compression only
    const double tau_p[3] = {
        -J * p_eff + 2.0 * pm.mu * (e0 - em) * deg,
        -J * p_eff + 2.0 * pm.mu * (e1 - em) * deg,
        -J * p_eff + 2.0 * pm.mu * (e2 - em) * deg,
    };
    // Rotate tau = U * diag(tau_p) * U^T
    std::array<double, 9> tau{};
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        tau[static_cast<std::size_t>(r * 3 + c)] =
            svd.U[static_cast<std::size_t>(r * 3 + 0)] * tau_p[0] * svd.U[static_cast<std::size_t>(c * 3 + 0)] +
            svd.U[static_cast<std::size_t>(r * 3 + 1)] * tau_p[1] * svd.U[static_cast<std::size_t>(c * 3 + 1)] +
            svd.U[static_cast<std::size_t>(r * 3 + 2)] * tau_p[2] * svd.U[static_cast<std::size_t>(c * 3 + 2)];
      }
    }

    const double s_fac = -dt * d_inv * p.vol0;
    std::array<double, 9> aff{};
    for (int i = 0; i < 9; ++i) {
      aff[static_cast<std::size_t>(i)] = s_fac * tau[static_cast<std::size_t>(i)] + p.mass * p.C[static_cast<std::size_t>(i)];
    }

    const double gx = p.x * inv_dx_, gy = p.y * inv_dx_, gz = p.z * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, nx - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, ny - 4);
    const int bz = std::clamp(static_cast<int>(std::floor(gz - 0.5)), 1, nz - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);
    const double fz = std::clamp(gz - static_cast<double>(bz), 0.5, 1.5);

    const double wx[3] = {0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const double wy[3] = {0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};
    const double wz[3] = {0.5 * (1.5 - fz) * (1.5 - fz), 0.75 - (fz - 1.0) * (fz - 1.0), 0.5 * (fz - 0.5) * (fz - 0.5)};

    const double pvx = p.clamped ? 0.0 : p.vx;
    const double pvy = p.clamped ? 0.0 : p.vy;
    const double pvz = p.clamped ? 0.0 : p.vz;

    for (int dk = 0; dk < 3; ++dk) {
      const double dpz = (static_cast<double>(dk) - fz) * dx_m_;
      for (int dj = 0; dj < 3; ++dj) {
        const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
        const double wyz = wy[dj] * wz[dk];
        for (int di = 0; di < 3; ++di) {
          const double dpx = (static_cast<double>(di) - fx) * dx_m_;
          const double w = wx[di] * wyz;
          const std::size_t gid = static_cast<std::size_t>(((bz + dk) * ny + (by + dj)) * nx + (bx + di));
          grid_mass_[gid] += w * p.mass;
          grid_vx_[gid] += w * (p.mass * pvx + aff[0] * dpx + aff[1] * dpy + aff[2] * dpz);
          grid_vy_[gid] += w * (p.mass * pvy + aff[3] * dpx + aff[4] * dpy + aff[5] * dpz);
          grid_vz_[gid] += w * (p.mass * pvz + aff[6] * dpx + aff[7] * dpy + aff[8] * dpz);
        }
      }
    }
  }

  // 2. Grid velocity normalization & rigid wall/anvil BCs
  const double v_cap = std::max(2400.0, init_v0_ * 1.8);
  const bool taylor_anvil = (cfg_.preset == Mpm3DPreset::Taylor3DCrush);
  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t gid = static_cast<std::size_t>((iz * ny + iy) * nx + ix);
        const double gm = grid_mass_[gid];
        if (gm <= 1e-12) continue;
        double vx = std::clamp(grid_vx_[gid] / gm, -v_cap, v_cap);
        double vy = std::clamp(grid_vy_[gid] / gm, -v_cap, v_cap);
        double vz = std::clamp(grid_vz_[gid] / gm, -v_cap, v_cap);
        if (ix <= (taylor_anvil ? 2 : 1) && vx < 0.0) {
          vx = 0.0;
          if (taylor_anvil) { vy *= 0.85; vz *= 0.85; }
        }
        if (ix >= nx - 3 && vx > 0.0) vx = 0.0;
        if (iy <= 1 && vy < 0.0) vy = 0.0;
        if (iy >= ny - 3 && vy > 0.0) vy = 0.0;
        if (iz <= 1 && vz < 0.0) vz = 0.0;
        if (iz >= nz - 3 && vz > 0.0) vz = 0.0;
        grid_vx_[gid] = vx;
        grid_vy_[gid] = vy;
        grid_vz_[gid] = vz;
      }
    }
  }

  // 3. G2P: Gather 3D velocity & 3x3 APIC C and advect within strict B-spline bounds
  const double min_p = 2.0 * dx_m_;
  const double max_px = static_cast<double>(nx - 3) * dx_m_;
  const double max_py = static_cast<double>(ny - 3) * dx_m_;
  const double max_pz = static_cast<double>(nz - 3) * dx_m_;

  for (auto& p : particles_) {
    if (p.clamped) {
      p.vx = p.vy = p.vz = 0.0;
      p.C.fill(0.0);
      continue;
    }
    const double gx = p.x * inv_dx_, gy = p.y * inv_dx_, gz = p.z * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, nx - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, ny - 4);
    const int bz = std::clamp(static_cast<int>(std::floor(gz - 0.5)), 1, nz - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);
    const double fz = std::clamp(gz - static_cast<double>(bz), 0.5, 1.5);

    const double wx[3] = {0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const double wy[3] = {0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};
    const double wz[3] = {0.5 * (1.5 - fz) * (1.5 - fz), 0.75 - (fz - 1.0) * (fz - 1.0), 0.5 * (fz - 0.5) * (fz - 0.5)};

    double nvx = 0.0, nvy = 0.0, nvz = 0.0;
    std::array<double, 9> newC{};
    for (int dk = 0; dk < 3; ++dk) {
      const double dpz = (static_cast<double>(dk) - fz) * dx_m_;
      for (int dj = 0; dj < 3; ++dj) {
        const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
        const double wyz = wy[dj] * wz[dk];
        for (int di = 0; di < 3; ++di) {
          const double dpx = (static_cast<double>(di) - fx) * dx_m_;
          const double w = wx[di] * wyz;
          const std::size_t gid = static_cast<std::size_t>(((bz + dk) * ny + (by + dj)) * nx + (bx + di));
          const double gvx = grid_vx_[gid], gvy = grid_vy_[gid], gvz = grid_vz_[gid];
          nvx += w * gvx; nvy += w * gvy; nvz += w * gvz;
          newC[0] += w * gvx * dpx; newC[1] += w * gvx * dpy; newC[2] += w * gvx * dpz;
          newC[3] += w * gvy * dpx; newC[4] += w * gvy * dpy; newC[5] += w * gvy * dpz;
          newC[6] += w * gvz * dpx; newC[7] += w * gvz * dpy; newC[8] += w * gvz * dpz;
        }
      }
    }
    p.vx = std::clamp(nvx, -v_cap, v_cap);
    p.vy = std::clamp(nvy, -v_cap, v_cap);
    p.vz = std::clamp(nvz, -v_cap, v_cap);
    for (int i = 0; i < 9; ++i) p.C[static_cast<std::size_t>(i)] = d_inv * newC[static_cast<std::size_t>(i)];
    p.x = std::clamp(p.x + dt * p.vx, min_p, max_px);
    p.y = std::clamp(p.y + dt * p.vy, min_p, max_py);
    p.z = std::clamp(p.z + dt * p.vz, min_p, max_pz);
  }
  time_s_ += dt;
}

Mpm3DSummary MlsMpm3DContinuumSolver::step(double dt_s) {
  const double total_dt = std::clamp(dt_s, 1e-7, 4.0e-4);
  const double dt_stable = computeStableDt();
  const int substeps = std::max(1, static_cast<int>(std::ceil(total_dt / dt_stable)));
  const double sdt = total_dt / static_cast<double>(substeps);
  for (int s = 0; s < substeps; ++s) {
    stepSingle(sdt);
  }
  return summarize(substeps);
}

std::size_t MlsMpm3DContinuumSolver::packParticlesForRender(
    float* out_buf,
    std::size_t max_particles) const noexcept {
  if (out_buf == nullptr || max_particles == 0) return 0;
  const std::size_t count = std::min(max_particles, particles_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& p = particles_[i];
    const std::size_t o = i * 5;
    out_buf[o + 0] = static_cast<float>(p.x);
    out_buf[o + 1] = static_cast<float>(p.y);
    out_buf[o + 2] = static_cast<float>(p.z);
    out_buf[o + 3] = static_cast<float>(static_cast<int>(p.phase));
    const double heat = std::clamp((p.temperature_k - PhysicalInvariants::kDefaultAmbientK) / 900.0, 0.0, 1.0);
    out_buf[o + 4] = static_cast<float>(std::max(p.damage, heat));
  }
  return count;
}

Mpm3DSummary MlsMpm3DContinuumSolver::summarize(int substeps) const noexcept {
  Mpm3DSummary out{};
  out.time_us = time_s_ * 1.0e6;
  out.peak_pressure_gpa = peak_pressure_gpa_;
  out.particle_count = particles_.size();
  out.substeps_executed = substeps;

  const double cy = 0.50 * domain_y_m_;
  const double cz = 0.50 * domain_z_m_;
  for (const auto& p : particles_) {
    out.peak_temperature_k = std::max(out.peak_temperature_k, p.temperature_k);
    out.max_plastic_strain = std::max(out.max_plastic_strain, p.equiv_plastic_strain);
    const double rad = std::hypot(p.y - cy, p.z - cz) * 1000.0;
    out.max_radial_spread_mm = std::max(out.max_radial_spread_mm, rad);
    if (p.damage >= 0.40) ++out.damaged_particles;
    if (p.phase != Mpm3DPhase::PenetratorWha && p.x > target_back_x_ + 0.006 && p.vx > 30.0) {
      ++out.spall_3d_fragments;
    }
  }
  return out;
}

}  // namespace ms
