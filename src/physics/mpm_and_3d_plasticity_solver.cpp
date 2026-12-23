// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/mpm_and_3d_plasticity_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ms {

namespace {

std::array<double, 9> mat3Mul(const std::array<double, 9>& a, const std::array<double, 9>& b) noexcept {
  std::array<double, 9> c{};
  for (int r = 0; r < 3; ++r) {
    for (int col = 0; col < 3; ++col) {
      c[r * 3 + col] = a[r * 3 + 0] * b[0 * 3 + col] +
                       a[r * 3 + 1] * b[1 * 3 + col] +
                       a[r * 3 + 2] * b[2 * 3 + col];
    }
  }
  return c;
}

std::array<double, 9> mat3Transpose(const std::array<double, 9>& a) noexcept {
  return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]};
}

double mat3Det(const std::array<double, 9>& m) noexcept {
  return m[0] * (m[4] * m[8] - m[5] * m[7]) -
         m[1] * (m[3] * m[8] - m[5] * m[6]) +
         m[2] * (m[3] * m[7] - m[4] * m[6]);
}

bool mat3Inverse(const std::array<double, 9>& m, std::array<double, 9>& inv) noexcept {
  const double det = mat3Det(m);
  if (std::abs(det) < 1e-24) return false;
  const double inv_det = 1.0 / det;
  inv[0] = (m[4] * m[8] - m[5] * m[7]) * inv_det;
  inv[1] = (m[2] * m[7] - m[1] * m[8]) * inv_det;
  inv[2] = (m[1] * m[5] - m[2] * m[4]) * inv_det;
  inv[3] = (m[5] * m[6] - m[3] * m[8]) * inv_det;
  inv[4] = (m[0] * m[8] - m[2] * m[6]) * inv_det;
  inv[5] = (m[2] * m[3] - m[0] * m[5]) * inv_det;
  inv[6] = (m[3] * m[7] - m[4] * m[6]) * inv_det;
  inv[7] = (m[1] * m[6] - m[0] * m[7]) * inv_det;
  inv[8] = (m[0] * m[4] - m[1] * m[3]) * inv_det;
  return true;
}

std::array<double, 9> quatToMat3(const std::array<double, 4>& q) noexcept {
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double xx = x * x, yy = y * y, zz = z * z;
  const double xy = x * y, xz = x * z, yz = y * z;
  const double wx = w * x, wy = w * y, wz = w * z;
  return {
      1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
      2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
      2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy),
  };
}

std::array<double, 4> quatMul(const std::array<double, 4>& a, const std::array<double, 4>& b) noexcept {
  return {
      a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
      a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
      a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
      a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  };
}

std::array<double, 9> extractRotation3D(const std::array<double, 9>& F, std::array<double, 4>& q, int max_iters = 16) noexcept {
  for (int iter = 0; iter < max_iters; ++iter) {
    const auto R = quatToMat3(q);
    const double cx = (R[3] * F[6] - R[6] * F[3]) + (R[4] * F[7] - R[7] * F[4]) + (R[5] * F[8] - R[8] * F[5]);
    const double cy = (R[6] * F[0] - R[0] * F[6]) + (R[7] * F[1] - R[1] * F[7]) + (R[8] * F[2] - R[2] * F[8]);
    const double cz = (R[0] * F[3] - R[3] * F[0]) + (R[1] * F[4] - R[4] * F[1]) + (R[2] * F[5] - R[5] * F[2]);
    const double denom = std::abs(
        R[0] * F[0] + R[3] * F[3] + R[6] * F[6] +
        R[1] * F[1] + R[4] * F[4] + R[7] * F[7] +
        R[2] * F[2] + R[5] * F[5] + R[8] * F[8]) + 1e-12;
    const double ox = cx / denom, oy = cy / denom, oz = cz / denom;
    const double w = std::sqrt(ox * ox + oy * oy + oz * oz);
    if (w < 1e-12) return R;
    const double s = std::sin(0.5 * w) / w;
    q = quatMul({ox * s, oy * s, oz * s, std::cos(0.5 * w)}, q);
    const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (qn > 0.0) { q[0] /= qn; q[1] /= qn; q[2] /= qn; q[3] /= qn; }
  }
  return quatToMat3(q);
}

}  // namespace

// ============================================================================
// 1. 3D Tet4 J2 Plasticity, Adiabatic Heating & Fracture Solver
// ============================================================================

Tet3DPlasticFractureSolver::Tet3DPlasticFractureSolver(const MaterialSpec& mat, const Tet3DPlasticConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  const double E = std::max(1.0e5, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.0, 0.48);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  bulk_k_pa_ = lambda_pa_ + (2.0 / 3.0) * mu_pa_;
  buildConformal5TetMesh();
}

void Tet3DPlasticFractureSolver::buildConformal5TetMesh() {
  nodes_.clear();
  elements_.clear();

  const int nx = std::max(1, cfg_.nx);
  const int ny = std::max(1, cfg_.ny);
  const int nz = std::max(1, cfg_.nz);
  const double dx = cfg_.width_x_m / static_cast<double>(nx);
  const double dy = cfg_.height_y_m / static_cast<double>(ny);
  const double dz = cfg_.depth_z_m / static_cast<double>(nz);
  min_edge_m_ = std::min({dx, dy, dz});

  const auto idx = [nx, ny](int ix, int iy, int iz) -> std::size_t {
    return static_cast<std::size_t>((iz * (ny + 1) + iy) * (nx + 1) + ix);
  };

  nodes_.reserve(static_cast<std::size_t>((nx + 1) * (ny + 1) * (nz + 1)));
  for (int iz = 0; iz <= nz; ++iz) {
    for (int iy = 0; iy <= ny; ++iy) {
      for (int ix = 0; ix <= nx; ++ix) {
        PlasticTetNode3D nd{};
        nd.x0 = static_cast<double>(ix) * dx;
        nd.y0 = static_cast<double>(iy) * dy;
        nd.z0 = static_cast<double>(iz) * dz;
        nd.x = nd.x0; nd.y = nd.y0; nd.z = nd.z0;
        if (iy == 0) {
          nd.fixed_y = true;
          if (ix == 0 && iz == 0) { nd.fixed_x = true; nd.fixed_z = true; }
          else if (ix == nx && iz == 0) { nd.fixed_z = true; }
        }
        nodes_.push_back(nd);
      }
    }
  }

  auto addTet = [&](std::size_t i0, std::size_t i1, std::size_t i2, std::size_t i3) {
    const auto& a = nodes_[i0];
    const auto& b = nodes_[i1];
    const auto& c = nodes_[i2];
    const auto& d = nodes_[i3];
    std::array<double, 9> dm{
        b.x0 - a.x0, c.x0 - a.x0, d.x0 - a.x0,
        b.y0 - a.y0, c.y0 - a.y0, d.y0 - a.y0,
        b.z0 - a.z0, c.z0 - a.z0, d.z0 - a.z0,
    };
    double det = mat3Det(dm);
    if (det < 0.0) {
      std::swap(i2, i3);
      const auto& c2 = nodes_[i2];
      const auto& d2 = nodes_[i3];
      dm = {
          b.x0 - a.x0, c2.x0 - a.x0, d2.x0 - a.x0,
          b.y0 - a.y0, c2.y0 - a.y0, d2.y0 - a.y0,
          b.z0 - a.z0, c2.z0 - a.z0, d2.z0 - a.z0,
      };
      det = mat3Det(dm);
    }
    if (det <= 1e-21) return;
    PlasticTetElement3D tet{};
    tet.nodes = {i0, i1, i2, i3};
    if (!mat3Inverse(dm, tet.dm_inv)) return;
    tet.rest_volume_m3 = det / 6.0;
    const double m = tet.rest_volume_m3 * std::max(1.0, mat_.density_kg_m3);
    for (const std::size_t ni : tet.nodes) nodes_[ni].mass += 0.25 * m;
    elements_.push_back(tet);
  };

  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t v000 = idx(ix, iy, iz);
        const std::size_t v100 = idx(ix + 1, iy, iz);
        const std::size_t v010 = idx(ix, iy + 1, iz);
        const std::size_t v110 = idx(ix + 1, iy + 1, iz);
        const std::size_t v001 = idx(ix, iy, iz + 1);
        const std::size_t v101 = idx(ix + 1, iy, iz + 1);
        const std::size_t v011 = idx(ix, iy + 1, iz + 1);
        const std::size_t v111 = idx(ix + 1, iy + 1, iz + 1);
        if (((ix + iy + iz) & 1) == 0) {
          addTet(v000, v100, v110, v101);
          addTet(v000, v110, v010, v011);
          addTet(v000, v001, v101, v011);
          addTet(v111, v110, v101, v011);
          addTet(v000, v110, v101, v011);
        } else {
          addTet(v100, v110, v010, v111);
          addTet(v000, v100, v010, v001);
          addTet(v100, v101, v001, v111);
          addTet(v010, v001, v011, v111);
          addTet(v100, v010, v001, v111);
        }
      }
    }
  }
}

double Tet3DPlasticFractureSolver::computeStableSubstepDt() const noexcept {
  const double c_wave = std::sqrt((lambda_pa_ + 2.0 * mu_pa_) / std::max(1.0, mat_.density_kg_m3));
  return 0.25 * std::max(1e-5, min_edge_m_) / std::max(1.0, c_wave);
}

void Tet3DPlasticFractureSolver::computeInternalForces(
    std::vector<double>& fx,
    std::vector<double>& fy,
    std::vector<double>& fz,
    bool update_plastic) {
  fx.assign(nodes_.size(), 0.0);
  fy.assign(nodes_.size(), 0.0);
  fz.assign(nodes_.size(), 0.0);

  const double sy0 = std::max(1.0e5, mat_.yield_strength_pa);
  const double H_iso = std::max(0.0, cfg_.hardening_modulus_pa);
  const double rho_cp = std::max(1000.0, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double t_amb = PhysicalInvariants::kDefaultAmbientK;
  const double t_melt = std::max(t_amb + 100.0, cfg_.melt_temp_k);

  for (auto& tet : elements_) {
    const auto& n0 = nodes_[tet.nodes[0]];
    const auto& n1 = nodes_[tet.nodes[1]];
    const auto& n2 = nodes_[tet.nodes[2]];
    const auto& n3 = nodes_[tet.nodes[3]];

    const std::array<double, 9> ds{
        n1.x - n0.x, n2.x - n0.x, n3.x - n0.x,
        n1.y - n0.y, n2.y - n0.y, n3.y - n0.y,
        n1.z - n0.z, n2.z - n0.z, n3.z - n0.z,
    };
    const auto F = mat3Mul(ds, tet.dm_inv);
    const auto R = extractRotation3D(F, tet.q_rot, 18);
    const auto S = mat3Mul(mat3Transpose(R), F);

    // Total co-rotational strain
    const double exx = S[0] - 1.0;
    const double eyy = S[4] - 1.0;
    const double ezz = S[8] - 1.0;
    const double exy = 0.5 * (S[1] + S[3]);
    const double exz = 0.5 * (S[2] + S[6]);
    const double eyz = 0.5 * (S[5] + S[7]);

    // Volumetric / deviatoric elastic trial split
    const double tr = exx + eyy + ezz;
    const double em = tr / 3.0;
    const double dev_xx = (exx - em) - tet.eps_p[0];
    const double dev_yy = (eyy - em) - tet.eps_p[1];
    const double dev_zz = (ezz - em) - tet.eps_p[2];
    const double dev_xy = exy - tet.eps_p[3];
    const double dev_xz = exz - tet.eps_p[4];
    const double dev_yz = eyz - tet.eps_p[5];

    double sxx = 2.0 * mu_pa_ * dev_xx;
    double syy = 2.0 * mu_pa_ * dev_yy;
    double szz = 2.0 * mu_pa_ * dev_zz;
    double sxy = 2.0 * mu_pa_ * dev_xy;
    double sxz = 2.0 * mu_pa_ * dev_xz;
    double syz = 2.0 * mu_pa_ * dev_yz;

    const double s_norm2 = sxx * sxx + syy * syy + szz * szz + 2.0 * (sxy * sxy + sxz * sxz + syz * syz);
    const double q_tr = std::sqrt(std::max(0.0, 1.5 * s_norm2));

    const double t_star = std::clamp((tet.temperature_k - t_amb) / (t_melt - t_amb), 0.0, 0.90);
    const double flow_y = (sy0 + H_iso * tet.equiv_plastic_strain) * (1.0 - t_star);

    double q_final = q_tr;
    if (q_tr > flow_y && q_tr > 1.0) {
      const double d_gamma = (q_tr - flow_y) / (3.0 * mu_pa_ + H_iso);
      const double scale = std::max(0.0, 1.0 - (3.0 * mu_pa_ * d_gamma) / q_tr);
      if (update_plastic) {
        const double p_fac = 1.5 * d_gamma / q_tr;
        tet.eps_p[0] += p_fac * sxx;
        tet.eps_p[1] += p_fac * syy;
        tet.eps_p[2] += p_fac * szz;
        tet.eps_p[3] += p_fac * sxy;
        tet.eps_p[4] += p_fac * sxz;
        tet.eps_p[5] += p_fac * syz;
        tet.equiv_plastic_strain += d_gamma;
        const double dT = (cfg_.taylor_quinney_beta * flow_y * d_gamma) / rho_cp;
        tet.temperature_k = std::min(t_melt, tet.temperature_k + dT);
        tet.damage = std::min(1.0, tet.damage + d_gamma / std::max(0.02, cfg_.fracture_plastic_strain));
        if (tet.damage >= 0.99) tet.fractured = true;
      }
      sxx *= scale; syy *= scale; szz *= scale;
      sxy *= scale; sxz *= scale; syz *= scale;
      q_final = q_tr * scale;
    }

    const double deg = tet.fractured ? 0.02 : (1.0 - 0.85 * tet.damage * tet.damage);
    const double p_hyd = bulk_k_pa_ * tr;
    const double p_eff = (p_hyd > 0.0) ? (deg * p_hyd) : p_hyd;
    tet.von_mises_stress_pa = deg * q_final;

    const std::array<double, 9> sigma_local{
        deg * sxx + p_eff, deg * sxy,         deg * sxz,
        deg * sxy,         deg * syy + p_eff, deg * syz,
        deg * sxz,         deg * syz,         deg * szz + p_eff,
    };
    const auto P = mat3Mul(R, sigma_local);
    const auto H = mat3Mul(P, mat3Transpose(tet.dm_inv));
    const double sv = -tet.rest_volume_m3;

    const double f1x = sv * H[0], f2x = sv * H[1], f3x = sv * H[2];
    const double f1y = sv * H[3], f2y = sv * H[4], f3y = sv * H[5];
    const double f1z = sv * H[6], f2z = sv * H[7], f3z = sv * H[8];

    fx[tet.nodes[1]] += f1x; fy[tet.nodes[1]] += f1y; fz[tet.nodes[1]] += f1z;
    fx[tet.nodes[2]] += f2x; fy[tet.nodes[2]] += f2y; fz[tet.nodes[2]] += f2z;
    fx[tet.nodes[3]] += f3x; fy[tet.nodes[3]] += f3y; fz[tet.nodes[3]] += f3z;
    fx[tet.nodes[0]] -= (f1x + f2x + f3x);
    fy[tet.nodes[0]] -= (f1y + f2y + f3y);
    fz[tet.nodes[0]] -= (f1z + f2z + f3z);
  }
}

Tet3DPlasticSummary Tet3DPlasticFractureSolver::compressUniaxialIncremental(
    double target_eps_yy,
    int n_increments,
    int relax_iters_per_inc) {
  const int incs = std::max(1, n_increments);
  const double sdt = computeStableSubstepDt();
  std::vector<double> fx, fy, fz;

  for (int inc = 1; inc <= incs; ++inc) {
    const double cur_eps = target_eps_yy * (static_cast<double>(inc) / static_cast<double>(incs));
    const double target_top_y = cfg_.height_y_m * (1.0 + cur_eps);

    // Move top platen and give linear interior vertical predictor
    for (auto& nd : nodes_) {
      if (std::abs(nd.y0 - cfg_.height_y_m) < 1e-9) {
        nd.y = target_top_y;
        nd.fixed_y = true;
      } else if (!nd.fixed_y) {
        nd.y = nd.y0 * (1.0 + cur_eps);
      }
      nd.vx = 0.0; nd.vy = 0.0; nd.vz = 0.0;
    }

    // Relax lateral & interior degrees of freedom to elasto-plastic equilibrium
    double prev_ke = 0.0;
    for (int s = 0; s < relax_iters_per_inc; ++s) {
      computeInternalForces(fx, fy, fz, false);
      double ke = 0.0;
      for (std::size_t i = 0; i < nodes_.size(); ++i) {
        auto& nd = nodes_[i];
        if (nd.mass <= 0.0) continue;
        if (!nd.fixed_x) { nd.vx += (fx[i] / nd.mass) * sdt; nd.x += nd.vx * sdt; }
        if (!nd.fixed_y) { nd.vy += (fy[i] / nd.mass) * sdt; nd.y += nd.vy * sdt; }
        if (!nd.fixed_z) { nd.vz += (fz[i] / nd.mass) * sdt; nd.z += nd.vz * sdt; }
        // Rigid floor contact constraint y >= 0
        if (nd.y < 0.0) {
          nd.y = 0.0;
          if (nd.vy < 0.0) nd.vy = 0.0;
          nd.vx *= (1.0 - cfg_.floor_friction);
          nd.vz *= (1.0 - cfg_.floor_friction);
        }
        ke += 0.5 * nd.mass * (nd.vx * nd.vx + nd.vy * nd.vy + nd.vz * nd.vz);
      }
      if (ke < prev_ke && s > 3) {
        for (auto& nd : nodes_) { nd.vx = 0.0; nd.vy = 0.0; nd.vz = 0.0; }
        prev_ke = 0.0;
      } else {
        prev_ke = ke;
      }
    }
    // Commit radial return-mapping plastic strain & adiabatic heating for this converged load increment
    computeInternalForces(fx, fy, fz, true);
  }
  return summarize();
}

Tet3DPlasticSummary Tet3DPlasticFractureSolver::summarize() const noexcept {
  Tet3DPlasticSummary out{};
  double sum_vm = 0.0;
  double sum_ep = 0.0;
  for (const auto& tet : elements_) {
    sum_vm += tet.von_mises_stress_pa;
    sum_ep += tet.equiv_plastic_strain;
    out.max_von_mises_pa = std::max(out.max_von_mises_pa, tet.von_mises_stress_pa);
    out.max_temperature_k = std::max(out.max_temperature_k, tet.temperature_k);
    if (tet.equiv_plastic_strain > 1e-4) ++out.yielded_elements;
    if (tet.fractured) ++out.fractured_elements;
  }
  if (!elements_.empty()) {
    out.mean_von_mises_pa = sum_vm / static_cast<double>(elements_.size());
    out.mean_equiv_plastic_strain = sum_ep / static_cast<double>(elements_.size());
  }
  return out;
}

// ============================================================================
// 2. 2D MLS-MPM (Moving Least Squares Material Point Method + APIC + J2)
// ============================================================================

MlsMpm2DSolver::MlsMpm2DSolver(const MaterialSpec& mat, const MlsMpm2DConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.grid_n = std::clamp(cfg_.grid_n, 16, 160);
  dx_m_ = cfg_.domain_size_m / static_cast<double>(cfg_.grid_n);
  inv_dx_ = 1.0 / dx_m_;

  const double E = std::max(1.0e5, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.0, 0.48);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  bulk_k_pa_ = lambda_pa_ + (2.0 / 3.0) * mu_pa_;

  const std::size_t gsize = static_cast<std::size_t>(cfg_.grid_n * cfg_.grid_n);
  grid_mass_.assign(gsize, 0.0);
  grid_vx_.assign(gsize, 0.0);
  grid_vy_.assign(gsize, 0.0);
}

void MlsMpm2DSolver::addParticleBox(
    double x_min_m,
    double y_min_m,
    double width_m,
    double height_m,
    int nx_particles,
    int ny_particles,
    double vx0_m_s,
    double vy0_m_s) {
  const int nx = std::max(1, nx_particles);
  const int ny = std::max(1, ny_particles);
  const double px = width_m / static_cast<double>(nx);
  const double py = height_m / static_cast<double>(ny);
  const double vol0 = px * py;  // Unit out-of-plane depth [m^3/m]
  const double mass = vol0 * std::max(1.0, mat_.density_kg_m3);

  particles_.reserve(particles_.size() + static_cast<std::size_t>(nx * ny));
  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      MpmParticle2D p{};
      p.x = x_min_m + (static_cast<double>(ix) + 0.5) * px;
      p.y = y_min_m + (static_cast<double>(iy) + 0.5) * py;
      p.vx = vx0_m_s;
      p.vy = vy0_m_s;
      p.mass = mass;
      p.vol0 = vol0;
      particles_.push_back(p);
    }
  }
}

double MlsMpm2DSolver::computeStableSubstepDt() const noexcept {
  const double c_wave = std::sqrt((lambda_pa_ + 2.0 * mu_pa_) / std::max(1.0, mat_.density_kg_m3));
  double max_v = 1.0;
  for (const auto& p : particles_) {
    max_v = std::max(max_v, std::hypot(p.vx, p.vy));
  }
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.18 : 0.25;
  return cfl * dx_m_ / std::max(c_wave + max_v, 1.0);
}

void MlsMpm2DSolver::stepSingle(double dt) {
  const int n = cfg_.grid_n;
  std::fill(grid_mass_.begin(), grid_mass_.end(), 0.0);
  std::fill(grid_vx_.begin(), grid_vx_.end(), 0.0);
  std::fill(grid_vy_.begin(), grid_vy_.end(), 0.0);

  const double sy0 = std::max(1.0e5, mat_.yield_strength_pa);
  const double sut = std::max(1.0e5, mat_.ultimate_tensile_pa);
  const double H_iso = std::max(0.0, cfg_.hardening_modulus_pa);
  const double rho_cp = std::max(1000.0, mat_.density_kg_m3 * mat_.specific_heat_j_kgk);
  const double d_inv = 4.0 * inv_dx_ * inv_dx_;

  // 1. P2G: Update F, exact 2D SVD Hencky J2 plasticity, Kirchhoff stress -> grid momentum
  for (auto& p : particles_) {
    // F^{n+1} = (I + dt * C) * F^n
    const double a00 = 1.0 + dt * p.C[0], a01 = dt * p.C[1];
    const double a10 = dt * p.C[2],       a11 = 1.0 + dt * p.C[3];
    const double f00 = a00 * p.F[0] + a01 * p.F[2];
    const double f01 = a00 * p.F[1] + a01 * p.F[3];
    const double f10 = a10 * p.F[0] + a11 * p.F[2];
    const double f11 = a10 * p.F[1] + a11 * p.F[3];

    // Exact 2D polar decomposition F = R * S
    const double r_a = f00 + f11;
    const double r_b = f10 - f01;
    const double r_n = std::hypot(r_a, r_b);
    const double rc = (r_n > 1e-12) ? (r_a / r_n) : 1.0;
    const double rs = (r_n > 1e-12) ? (r_b / r_n) : 0.0;

    // Symmetric stretch S = R^T * F
    const double s00 = rc * f00 + rs * f10;
    const double s11 = -rs * f01 + rc * f11;
    const double s01 = 0.5 * ((rc * f01 + rs * f11) + (-rs * f00 + rc * f10));

    // Exact 2x2 symmetric eigendecomposition S = Q * diag(sig1, sig2) * Q^T -> SVD F = U * Sigma * V^T
    const double mid = 0.5 * (s00 + s11);
    const double diff = 0.5 * (s00 - s11);
    const double rad = std::hypot(diff, s01);
    double sig1 = std::clamp(mid + rad, 0.15, 5.0);
    double sig2 = std::clamp(mid - rad, 0.15, 5.0);

    const double phi = (rad > 1e-12) ? (0.5 * std::atan2(s01, diff)) : 0.0;
    const double qc = std::cos(phi);
    const double qs = std::sin(phi);

    // U = R * Q (rotation by theta_R + phi)
    const double uc = rc * qc - rs * qs;
    const double us = rs * qc + rc * qs;

    // Logarithmic Hencky strain & Von Mises return mapping
    double eps1 = std::log(sig1);
    double eps2 = std::log(sig2);
    const double eps_m = 0.5 * (eps1 + eps2);
    const double dev1 = eps1 - eps_m;
    const double dev2 = eps2 - eps_m;
    const double dev_norm = std::hypot(dev1, dev2);

    if (cfg_.enable_plasticity && dev_norm > 1e-12) {
      const double flow_y = sy0 + H_iso * p.equiv_plastic_strain;
      const double yield_dev = flow_y / (2.0 * mu_pa_ * std::sqrt(2.0));
      if (dev_norm > yield_dev) {
        const double d_ep = dev_norm - yield_dev;
        const double ratio = yield_dev / dev_norm;
        eps1 = eps_m + dev1 * ratio;
        eps2 = eps_m + dev2 * ratio;
        sig1 = std::exp(eps1);
        sig2 = std::exp(eps2);
        p.equiv_plastic_strain += d_ep;
        p.temperature_k += (cfg_.taylor_quinney_beta * flow_y * d_ep) / rho_cp;
      }
    }

    // Reconstruct plastic-projected elastic deformation gradient F = U * diag(sig1, sig2) * Q^T
    p.F = {
        uc * sig1 * qc + (-us) * sig2 * (-qs),
        uc * sig1 * qs + (-us) * sig2 * qc,
        us * sig1 * qc + uc * sig2 * (-qs),
        us * sig1 * qs + uc * sig2 * qc,
    };

    // Tensile spallation check under volumetric expansion
    const double tr_eps = eps1 + eps2;
    if (cfg_.enable_spall_fracture && (bulk_k_pa_ * tr_eps) > sut) {
      p.fractured = true;
    }

    // Principal Kirchhoff stresses tau_a = 2*mu*eps_a + lambda*tr(eps)
    double tau1 = 2.0 * mu_pa_ * eps1 + lambda_pa_ * tr_eps;
    double tau2 = 2.0 * mu_pa_ * eps2 + lambda_pa_ * tr_eps;
    if (p.fractured) {
      if (tau1 > 0.0) tau1 = 0.0;
      if (tau2 > 0.0) tau2 = 0.0;
    }

    // Rotate Kirchhoff stress tau = U * diag(tau1, tau2) * U^T
    const double t00 = uc * uc * tau1 + us * us * tau2;
    const double t11 = us * us * tau1 + uc * uc * tau2;
    const double t01 = uc * us * (tau1 - tau2);

    // Fused MLS-MPM affine matrix: A = -dt * 4 * inv_dx^2 * V0 * tau + m * C
    const double s_fac = -dt * d_inv * p.vol0;
    const double aff00 = s_fac * t00 + p.mass * p.C[0];
    const double aff01 = s_fac * t01 + p.mass * p.C[1];
    const double aff10 = s_fac * t01 + p.mass * p.C[2];
    const double aff11 = s_fac * t11 + p.mass * p.C[3];

    const double gx = p.x * inv_dx_;
    const double gy = p.y * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, n - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, n - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * n + (bx + di));
        grid_mass_[gid] += w * p.mass;
        grid_vx_[gid] += w * (p.mass * p.vx + aff00 * dpx + aff01 * dpy);
        grid_vy_[gid] += w * (p.mass * p.vy + aff10 * dpx + aff11 * dpy);
      }
    }
  }

  // 2. Grid velocity update + rigid domain anvil boundary conditions
  for (int iy = 0; iy < n; ++iy) {
    for (int ix = 0; ix < n; ++ix) {
      const std::size_t gid = static_cast<std::size_t>(iy * n + ix);
      const double gm = grid_mass_[gid];
      if (gm <= 1e-18) continue;
      double vx = grid_vx_[gid] / gm;
      double vy = grid_vy_[gid] / gm + dt * cfg_.gravity_y_m_s2;

      if (ix < 2 && vx < 0.0) vx = 0.0;
      if (ix > n - 3 && vx > 0.0) vx = 0.0;
      if (iy < 2 && vy < 0.0) vy = 0.0;
      if (iy > n - 3 && vy > 0.0) vy = 0.0;

      grid_vx_[gid] = vx;
      grid_vy_[gid] = vy;
    }
  }

  // 3. G2P: Gather velocity, APIC affine matrix C, and advect particles
  // Keep gx, gy inside [2.0, n - 3.0] so quadratic B-spline weights stay strictly non-negative.
  const double min_pos = 2.0 * dx_m_;
  const double max_pos = static_cast<double>(n - 3) * dx_m_;
  for (auto& p : particles_) {
    const double gx = p.x * inv_dx_;
    const double gy = p.y * inv_dx_;
    const int bx = std::clamp(static_cast<int>(std::floor(gx - 0.5)), 1, n - 4);
    const int by = std::clamp(static_cast<int>(std::floor(gy - 0.5)), 1, n - 4);
    const double fx = std::clamp(gx - static_cast<double>(bx), 0.5, 1.5);
    const double fy = std::clamp(gy - static_cast<double>(by), 0.5, 1.5);

    const std::array<double, 3> wx{0.5 * (1.5 - fx) * (1.5 - fx), 0.75 - (fx - 1.0) * (fx - 1.0), 0.5 * (fx - 0.5) * (fx - 0.5)};
    const std::array<double, 3> wy{0.5 * (1.5 - fy) * (1.5 - fy), 0.75 - (fy - 1.0) * (fy - 1.0), 0.5 * (fy - 0.5) * (fy - 0.5)};

    double nvx = 0.0, nvy = 0.0;
    double c00 = 0.0, c01 = 0.0, c10 = 0.0, c11 = 0.0;
    for (int dj = 0; dj < 3; ++dj) {
      const double dpy = (static_cast<double>(dj) - fy) * dx_m_;
      for (int di = 0; di < 3; ++di) {
        const double dpx = (static_cast<double>(di) - fx) * dx_m_;
        const double w = wx[static_cast<std::size_t>(di)] * wy[static_cast<std::size_t>(dj)];
        const std::size_t gid = static_cast<std::size_t>((by + dj) * n + (bx + di));
        const double gvx = grid_vx_[gid];
        const double gvy = grid_vy_[gid];
        nvx += w * gvx;
        nvy += w * gvy;
        c00 += w * gvx * dpx;
        c01 += w * gvx * dpy;
        c10 += w * gvy * dpx;
        c11 += w * gvy * dpy;
      }
    }
    p.vx = nvx;
    p.vy = nvy;
    p.C = {d_inv * c00, d_inv * c01, d_inv * c10, d_inv * c11};
    p.x = std::clamp(p.x + dt * p.vx, min_pos, max_pos);
    p.y = std::clamp(p.y + dt * p.vy, min_pos, max_pos);
  }
  time_s_ += dt;
}

MlsMpm2DSummary MlsMpm2DSolver::step(double dt_s) {
  const double dt_stable = computeStableSubstepDt();
  const int substeps = std::max(1, static_cast<int>(std::ceil(dt_s / dt_stable)));
  const double sdt = dt_s / static_cast<double>(substeps);
  for (int s = 0; s < substeps; ++s) {
    stepSingle(sdt);
  }
  return summarize(substeps);
}

MlsMpm2DSummary MlsMpm2DSolver::summarize(int substeps) const noexcept {
  MlsMpm2DSummary out{};
  out.time_s = time_s_;
  out.substeps_executed = substeps;
  out.particle_count = particles_.size();
  if (particles_.empty()) return out;

  double x_min = 1e9, x_max = -1e9, y_min = 1e9, y_max = -1e9;
  double sum_ep = 0.0;
  for (const auto& p : particles_) {
    out.total_momentum_x += p.mass * p.vx;
    out.total_momentum_y += p.mass * p.vy;
    sum_ep += p.equiv_plastic_strain;
    out.max_plastic_strain = std::max(out.max_plastic_strain, p.equiv_plastic_strain);
    out.max_temperature_k = std::max(out.max_temperature_k, p.temperature_k);
    if (p.fractured) ++out.fractured_particles;
    x_min = std::min(x_min, p.x);
    x_max = std::max(x_max, p.x);
    y_min = std::min(y_min, p.y);
    y_max = std::max(y_max, p.y);
  }
  out.mean_plastic_strain = sum_ep / static_cast<double>(particles_.size());
  out.bbox_width_m = std::max(0.0, x_max - x_min);
  out.bbox_height_m = std::max(0.0, y_max - y_min);
  return out;
}

}  // namespace ms
