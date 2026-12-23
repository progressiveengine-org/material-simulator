// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/continuum_fem_fracture_solver.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ms {

namespace {

constexpr double kGravity = 9.80665;
constexpr double kPi = 3.14159265358979323846;

// Row-major 3x3 matrix multiplication C = A * B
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
  return {a[0], a[3], a[6],
          a[1], a[4], a[7],
          a[2], a[5], a[8]};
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

/// Müller et al. (2016) iterative quaternion polar decomposition: extracts nearest
/// proper rotation matrix R in SO(3) from 3x3 deformation gradient F.
std::array<double, 9> extractRotation3D(const std::array<double, 9>& F, std::array<double, 4>& q, int max_iters = 20) noexcept {
  for (int iter = 0; iter < max_iters; ++iter) {
    const auto R = quatToMat3(q);
    // Column vectors of R and F
    const double r0x = R[0], r0y = R[3], r0z = R[6];
    const double r1x = R[1], r1y = R[4], r1z = R[7];
    const double r2x = R[2], r2y = R[5], r2z = R[8];
    const double f0x = F[0], f0y = F[3], f0z = F[6];
    const double f1x = F[1], f1y = F[4], f1z = F[7];
    const double f2x = F[2], f2y = F[5], f2z = F[8];

    // omega = (r0 x f0 + r1 x f1 + r2 x f2) / (|r0.f0 + r1.f1 + r2.f2| + eps)
    const double cx = (r0y * f0z - r0z * f0y) + (r1y * f1z - r1z * f1y) + (r2y * f2z - r2z * f2y);
    const double cy = (r0z * f0x - r0x * f0z) + (r1z * f1x - r1x * f1z) + (r2z * f2x - r2x * f2z);
    const double cz = (r0x * f0y - r0y * f0x) + (r1x * f1y - r1y * f1x) + (r2x * f2y - r2y * f2x);
    const double denom = std::abs(
        (r0x * f0x + r0y * f0y + r0z * f0z) +
        (r1x * f1x + r1y * f1y + r1z * f1z) +
        (r2x * f2x + r2y * f2y + r2z * f2z)) + 1e-12;
    const double ox = cx / denom;
    const double oy = cy / denom;
    const double oz = cz / denom;
    const double w_norm = std::sqrt(ox * ox + oy * oy + oz * oz);
    if (w_norm < 1e-12) {
      return R;
    }
    const double half_a = 0.5 * w_norm;
    const double s = std::sin(half_a) / w_norm;
    const std::array<double, 4> dq{ox * s, oy * s, oz * s, std::cos(half_a)};
    q = quatMul(dq, q);
    const double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (qn > 0.0) {
      q[0] /= qn; q[1] /= qn; q[2] /= qn; q[3] /= qn;
    }
  }
  return quatToMat3(q);
}

}  // namespace

// ============================================================================
// 2D Co-Rotational Triangular FEM + Bažant-Griffith Energy Fracture Solver
// ============================================================================

ContinuumFem2DSolver::ContinuumFem2DSolver(const MaterialSpec& mat, const ContinuumBeam2DConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  const double E = std::max(1.0e5, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.0, 0.48);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  if (cfg_.plane_stress) {
    lambda_eff_pa_ = (E * nu) / (1.0 - nu * nu);
  } else {
    lambda_eff_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  }
  buildCrossedQuadCantileverMesh();
  rebuildExternalLoads();
}

void ContinuumFem2DSolver::buildCrossedQuadCantileverMesh() {
  nodes_.clear();
  elements_.clear();
  top_edge_nodes_.clear();
  tip_edge_nodes_.clear();

  const int nx = std::max(2, cfg_.nx);
  const int ny = std::max(2, cfg_.ny);
  const double dx = cfg_.length_m / static_cast<double>(nx);
  const double dy = cfg_.height_m / static_cast<double>(ny);

  // Corner grid nodes: (ny + 1) * (nx + 1)
  const auto gridIdx = [nx](int ix, int iy) -> std::size_t {
    return static_cast<std::size_t>(iy * (nx + 1) + ix);
  };

  nodes_.reserve(static_cast<std::size_t>((nx + 1) * (ny + 1) + nx * ny));
  for (int iy = 0; iy <= ny; ++iy) {
    for (int ix = 0; ix <= nx; ++ix) {
      FemNode2D nd{};
      nd.x0 = static_cast<double>(ix) * dx;
      nd.y0 = static_cast<double>(iy) * dy;
      nd.x = nd.x0;
      nd.y = nd.y0;
      // Clamped cantilever root at x = 0
      if (ix == 0) {
        nd.fixed_x = true;
        nd.fixed_y = true;
      }
      const std::size_t id = nodes_.size();
      nodes_.push_back(nd);
      if (iy == ny) top_edge_nodes_.push_back(id);
      if (ix == nx) tip_edge_nodes_.push_back(id);
    }
  }

  // Crossed-quad center nodes + 4 counter-clockwise triangles per quad
  min_altitude_m_ = std::numeric_limits<double>::max();
  elements_.reserve(static_cast<std::size_t>(nx * ny * 4));

  auto addTri = [&](std::size_t i0, std::size_t i1, std::size_t i2) {
    const auto& a = nodes_[i0];
    const auto& b = nodes_[i1];
    const auto& c = nodes_[i2];
    const double dm00 = b.x0 - a.x0;
    const double dm01 = c.x0 - a.x0;
    const double dm10 = b.y0 - a.y0;
    const double dm11 = c.y0 - a.y0;
    const double det = dm00 * dm11 - dm01 * dm10;
    if (det <= 1e-18) return;

    FemTriElement2D el{};
    el.nodes = {i0, i1, i2};
    el.dm_inv = {dm11 / det, -dm01 / det, -dm10 / det, dm00 / det};
    el.rest_area_m2 = 0.5 * det;
    el.rest_volume_m3 = el.rest_area_m2 * std::max(1e-4, cfg_.depth_m);
    el.char_length_m = std::sqrt(2.0 * el.rest_area_m2);

    // Minimum altitude for strict CFL timestep bound
    const double e0 = std::hypot(b.x0 - a.x0, b.y0 - a.y0);
    const double e1 = std::hypot(c.x0 - b.x0, c.y0 - b.y0);
    const double e2 = std::hypot(a.x0 - c.x0, a.y0 - c.y0);
    const double max_edge = std::max({e0, e1, e2, 1e-9});
    min_altitude_m_ = std::min(min_altitude_m_, (2.0 * el.rest_area_m2) / max_edge);

    const double tri_mass = el.rest_volume_m3 * std::max(1.0, mat_.density_kg_m3);
    nodes_[i0].mass += tri_mass / 3.0;
    nodes_[i1].mass += tri_mass / 3.0;
    nodes_[i2].mass += tri_mass / 3.0;
    elements_.push_back(el);
  };

  for (int iy = 0; iy < ny; ++iy) {
    for (int ix = 0; ix < nx; ++ix) {
      const std::size_t n00 = gridIdx(ix, iy);
      const std::size_t n10 = gridIdx(ix + 1, iy);
      const std::size_t n11 = gridIdx(ix + 1, iy + 1);
      const std::size_t n01 = gridIdx(ix, iy + 1);

      FemNode2D center{};
      center.x0 = (static_cast<double>(ix) + 0.5) * dx;
      center.y0 = (static_cast<double>(iy) + 0.5) * dy;
      center.x = center.x0;
      center.y = center.y0;
      const std::size_t nc = nodes_.size();
      nodes_.push_back(center);

      // 4 counter-clockwise triangles meeting at quad center
      addTri(n00, n10, nc);
      addTri(n10, n11, nc);
      addTri(n11, n01, nc);
      addTri(n01, n00, nc);
    }
  }
}

void ContinuumFem2DSolver::rebuildExternalLoads() {
  for (auto& nd : nodes_) {
    nd.fx_ext = 0.0;
    nd.fy_ext = cfg_.include_gravity ? (-nd.mass * kGravity) : 0.0;
  }
  if (cfg_.top_surface_pressure_pa != 0.0 && top_edge_nodes_.size() >= 2) {
    const double dx = cfg_.length_m / static_cast<double>(top_edge_nodes_.size() - 1);
    const double seg_force = cfg_.top_surface_pressure_pa * dx * cfg_.depth_m;
    for (std::size_t k = 0; k + 1 < top_edge_nodes_.size(); ++k) {
      nodes_[top_edge_nodes_[k]].fy_ext -= 0.5 * seg_force;
      nodes_[top_edge_nodes_[k + 1]].fy_ext -= 0.5 * seg_force;
    }
  }
}

void ContinuumFem2DSolver::setTopSurfacePressurePa(double pressure_pa) noexcept {
  cfg_.top_surface_pressure_pa = pressure_pa;
  rebuildExternalLoads();
}

void ContinuumFem2DSolver::applyRigidRotation(double angle_rad) noexcept {
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  for (auto& nd : nodes_) {
    const double x = nd.x;
    const double y = nd.y;
    nd.x = c * x - s * y;
    nd.y = s * x + c * y;
  }
}

double ContinuumFem2DSolver::computeStableSubstepDt() const noexcept {
  const double c_wave = std::sqrt((lambda_eff_pa_ + 2.0 * mu_pa_) / std::max(1.0, mat_.density_kg_m3));
  const double cfl = (cfg_.mode == SimulationMode::HighPrecision) ? 0.25 : 0.35;
  return cfl * std::max(1e-5, min_altitude_m_) / std::max(1.0, c_wave);
}

void ContinuumFem2DSolver::computeInternalForces(
    std::vector<double>& fx_int,
    std::vector<double>& fy_int,
    bool update_damage) {
  fx_int.assign(nodes_.size(), 0.0);
  fy_int.assign(nodes_.size(), 0.0);

  const double E = std::max(1.0e5, mat_.youngs_modulus_pa);
  const double sut = std::max(1.0e4, mat_.ultimate_tensile_pa);
  const double gc = std::max(0.5, mat_.fracture_energy_j_m2);

  for (auto& el : elements_) {
    const auto& n0 = nodes_[el.nodes[0]];
    const auto& n1 = nodes_[el.nodes[1]];
    const auto& n2 = nodes_[el.nodes[2]];

    // Current edge matrix Ds
    const double ds00 = n1.x - n0.x;
    const double ds01 = n2.x - n0.x;
    const double ds10 = n1.y - n0.y;
    const double ds11 = n2.y - n0.y;

    // Deformation gradient F = Ds * Dm^{-1}
    const auto& dmi = el.dm_inv;
    const double f00 = ds00 * dmi[0] + ds01 * dmi[2];
    const double f01 = ds00 * dmi[1] + ds01 * dmi[3];
    const double f10 = ds10 * dmi[0] + ds11 * dmi[2];
    const double f11 = ds10 * dmi[1] + ds11 * dmi[3];

    // Exact closed-form 2D polar decomposition F = R * S (det(R) = +1)
    const double a_rot = f00 + f11;
    const double b_rot = f10 - f01;
    const double norm = std::hypot(a_rot, b_rot);
    const double rc = (norm > 1e-12) ? (a_rot / norm) : 1.0;
    const double rs = (norm > 1e-12) ? (b_rot / norm) : 0.0;

    // Co-rotational stretch S = R^T * F, symmetric small strain eps = 0.5*(S + S^T) - I
    const double s00 = rc * f00 + rs * f10;
    const double s01 = rc * f01 + rs * f11;
    const double s10 = -rs * f00 + rc * f10;
    const double s11 = -rs * f01 + rc * f11;

    const double exx = s00 - 1.0;
    const double eyy = s11 - 1.0;
    const double exy = 0.5 * (s01 + s10);
    const double tr = exx + eyy;

    // Undamaged co-rotational stress tensor
    const double sxx0 = 2.0 * mu_pa_ * exx + lambda_eff_pa_ * tr;
    const double syy0 = 2.0 * mu_pa_ * eyy + lambda_eff_pa_ * tr;
    const double sxy0 = 2.0 * mu_pa_ * exy;

    // Spectral decomposition into exact 2D principal stresses (sigma_1 >= sigma_2)
    const double mid = 0.5 * (sxx0 + syy0);
    const double diff = 0.5 * (sxx0 - syy0);
    const double rad = std::hypot(diff, sxy0);
    const double sig1 = mid + rad;
    const double sig2 = mid - rad;

    // Bažant crack-band regularized Griffith Mode-I cohesive damage evolution
    const double eps0 = sut / E;
    const double eps_f = std::max(1.25 * eps0, (2.0 * gc) / (sut * std::max(1e-4, el.char_length_m)));
    if (cfg_.enable_fracture && update_damage && sig1 > 0.0) {
      const double kappa = sig1 / E;
      if (kappa > el.kappa_max) {
        el.kappa_max = kappa;
        if (el.kappa_max > eps0) {
          const double d_new = (eps_f * (el.kappa_max - eps0)) /
                               (el.kappa_max * std::max(1e-12, eps_f - eps0));
          el.damage = std::clamp(std::max(el.damage, d_new), 0.0, 1.0);
          if (el.damage >= 0.99) {
            el.damage = 1.0;
            el.fractured = true;
          }
        }
      }
    }

    // Spectral tension-compression split: degrade tensile principal stresses by (1 - D)^2
    const double deg = (1.0 - el.damage) * (1.0 - el.damage) + 1.0e-5;
    const double sig1_eff = (sig1 > 0.0) ? (deg * sig1) : sig1;
    const double sig2_eff = (sig2 > 0.0) ? (deg * sig2) : sig2;

    double sxx_eff = sxx0;
    double syy_eff = syy0;
    double sxy_eff = sxy0;
    if (el.damage > 0.0) {
      if (rad > 1e-9) {
        const double phi = 0.5 * std::atan2(sxy0, diff);
        const double cp = std::cos(phi);
        const double sp = std::sin(phi);
        sxx_eff = sig1_eff * cp * cp + sig2_eff * sp * sp;
        syy_eff = sig1_eff * sp * sp + sig2_eff * cp * cp;
        sxy_eff = (sig1_eff - sig2_eff) * cp * sp;
      } else {
        sxx_eff = sig1_eff;
        syy_eff = sig2_eff;
        sxy_eff = 0.0;
      }
    }

    el.max_principal_stress_pa = sig1_eff;
    el.min_principal_stress_pa = sig2_eff;
    el.von_mises_stress_pa = std::sqrt(std::max(
        0.0,
        sig1_eff * sig1_eff - sig1_eff * sig2_eff + sig2_eff * sig2_eff));
    const double sf_t = (sig1 > 1.0) ? (sut / sig1) : 100.0;
    const double sf_c = (sig2 < -1.0) ? (mat_.compressive_strength_pa / (-sig2)) : 100.0;
    el.safety_factor = el.fractured ? 0.0 : std::min(100.0, std::min(sf_t, sf_c));

    // Rotate co-rotational stress back to world space: P = R * sigma_eff
    const double p00 = rc * sxx_eff - rs * sxy_eff;
    const double p01 = rc * sxy_eff - rs * syy_eff;
    const double p10 = rs * sxx_eff + rc * sxy_eff;
    const double p11 = rs * sxy_eff + rc * syy_eff;

    // Nodal internal forces: H = -V0 * P * Dm^{-T}
    const double v0 = el.rest_volume_m3;
    const double f1x = -v0 * (p00 * dmi[0] + p01 * dmi[1]);
    const double f1y = -v0 * (p10 * dmi[0] + p11 * dmi[1]);
    const double f2x = -v0 * (p00 * dmi[2] + p01 * dmi[3]);
    const double f2y = -v0 * (p10 * dmi[2] + p11 * dmi[3]);

    fx_int[el.nodes[1]] += f1x;
    fy_int[el.nodes[1]] += f1y;
    fx_int[el.nodes[2]] += f2x;
    fy_int[el.nodes[2]] += f2y;
    fx_int[el.nodes[0]] -= (f1x + f2x);
    fy_int[el.nodes[0]] -= (f1y + f2y);
  }
}

ContinuumStepSummary2D ContinuumFem2DSolver::summarize(
    int substeps,
    const std::vector<double>& fx_int,
    const std::vector<double>& fy_int) const noexcept {
  ContinuumStepSummary2D s{};
  s.time_s = time_s_;
  s.substeps_executed = substeps;

  double tip_dy_sum = 0.0;
  for (const std::size_t idx : tip_edge_nodes_) {
    tip_dy_sum += (nodes_[idx].y0 - nodes_[idx].y);  // Downward deflection positive
  }
  if (!tip_edge_nodes_.empty()) {
    s.tip_deflection_m = tip_dy_sum / static_cast<double>(tip_edge_nodes_.size());
  }

  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    const auto& nd = nodes_[i];
    s.kinetic_energy_j += 0.5 * nd.mass * (nd.vx * nd.vx + nd.vy * nd.vy);
    const double rx = nd.fixed_x ? 0.0 : (nd.fx_ext + fx_int[i]);
    const double ry = nd.fixed_y ? 0.0 : (nd.fy_ext + fy_int[i]);
    s.max_nodal_residual_n = std::max(s.max_nodal_residual_n, std::hypot(rx, ry));
  }

  for (const auto& el : elements_) {
    s.max_von_mises_pa = std::max(s.max_von_mises_pa, el.von_mises_stress_pa);
    s.max_principal_tensile_pa = std::max(s.max_principal_tensile_pa, el.max_principal_stress_pa);
    s.min_safety_factor = std::min(s.min_safety_factor, el.safety_factor);
    if (el.damage > 0.05) ++s.damaged_elements;
    if (el.fractured) ++s.fractured_elements;
  }
  s.crack_initiated = (s.damaged_elements > 0);
  s.through_thickness_rupture = (s.fractured_elements >= static_cast<std::size_t>(std::max(2, cfg_.ny)));
  return s;
}

ContinuumStepSummary2D ContinuumFem2DSolver::evaluateCurrentState() {
  std::vector<double> fx_int, fy_int;
  computeInternalForces(fx_int, fy_int, false);
  return summarize(0, fx_int, fy_int);
}

ContinuumStepSummary2D ContinuumFem2DSolver::step(double dt_s) {
  const double dt_stable = computeStableSubstepDt();
  // Always honor strict CFL stability (sdt <= dt_stable) so explicit waves never diverge
  const int substeps = std::max(1, static_cast<int>(std::ceil(dt_s / dt_stable)));
  const double sdt = dt_s / static_cast<double>(substeps);
  // Subtle physical mass-proportional damping prevents ringing while preserving dynamic collapse
  const double damp = std::exp(-((cfg_.mode == SimulationMode::HighPrecision) ? 4.0 : 10.0) * sdt);

  std::vector<double> fx_int, fy_int;
  for (int sub = 0; sub < substeps; ++sub) {
    computeInternalForces(fx_int, fy_int, true);
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& nd = nodes_[i];
      if (nd.mass <= 0.0) continue;
      if (!nd.fixed_x) {
        nd.vx = (nd.vx + ((nd.fx_ext + fx_int[i]) / nd.mass) * sdt) * damp;
        nd.x += nd.vx * sdt;
      } else {
        nd.vx = 0.0;
      }
      if (!nd.fixed_y) {
        nd.vy = (nd.vy + ((nd.fy_ext + fy_int[i]) / nd.mass) * sdt) * damp;
        nd.y += nd.vy * sdt;
      } else {
        nd.vy = 0.0;
      }
    }
    time_s_ += sdt;
  }
  computeInternalForces(fx_int, fy_int, false);
  return summarize(substeps, fx_int, fy_int);
}

ContinuumStepSummary2D ContinuumFem2DSolver::relaxToEquilibrium(int max_steps, double residual_tol_rel) {
  const double sdt = computeStableSubstepDt();
  double ext_force_norm = 0.0;
  for (const auto& nd : nodes_) {
    if (!nd.fixed_x) ext_force_norm = std::max(ext_force_norm, std::abs(nd.fx_ext));
    if (!nd.fixed_y) ext_force_norm = std::max(ext_force_norm, std::abs(nd.fy_ext));
  }
  const double abs_tol = std::max(1e-6, residual_tol_rel * std::max(1.0, ext_force_norm));

  std::vector<double> fx_int, fy_int;
  double prev_ke = 0.0;
  int executed = 0;

  for (int s = 0; s < max_steps; ++s) {
    ++executed;
    computeInternalForces(fx_int, fy_int, true);

    double ke = 0.0;
    double max_res = 0.0;
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& nd = nodes_[i];
      if (nd.mass <= 0.0) continue;
      const double rx = nd.fixed_x ? 0.0 : (nd.fx_ext + fx_int[i]);
      const double ry = nd.fixed_y ? 0.0 : (nd.fy_ext + fy_int[i]);
      max_res = std::max(max_res, std::hypot(rx, ry));
      if (!nd.fixed_x) {
        nd.vx += (rx / nd.mass) * sdt;
        nd.x += nd.vx * sdt;
      }
      if (!nd.fixed_y) {
        nd.vy += (ry / nd.mass) * sdt;
        nd.y += nd.vy * sdt;
      }
      ke += 0.5 * nd.mass * (nd.vx * nd.vx + nd.vy * nd.vy);
    }
    time_s_ += sdt;

    // Cundall kinetic damping: zero velocities when kinetic energy passes a local peak
    if (ke < prev_ke && s > 4) {
      for (auto& nd : nodes_) {
        nd.vx = 0.0;
        nd.vy = 0.0;
      }
      prev_ke = 0.0;
    } else {
      prev_ke = ke;
    }

    if (s > 15 && max_res < abs_tol) {
      break;
    }
  }
  computeInternalForces(fx_int, fy_int, false);
  return summarize(executed, fx_int, fy_int);
}

// ============================================================================
// 3D Co-Rotational Tet4 Continuum Elasticity Solver
// ============================================================================

ContinuumTet3DSolver::ContinuumTet3DSolver(const MaterialSpec& mat, const ContinuumBlock3DConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  const double E = std::max(1.0e5, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.0, 0.48);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  buildConformal5TetMesh();
}

void ContinuumTet3DSolver::buildConformal5TetMesh() {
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
        FemNode3D nd{};
        nd.x0 = static_cast<double>(ix) * dx;
        nd.y0 = static_cast<double>(iy) * dy;
        nd.z0 = static_cast<double>(iz) * dz;
        nd.x = nd.x0;
        nd.y = nd.y0;
        nd.z = nd.z0;
        // Roller bottom at y = 0; pin single origin corner to prevent rigid drift
        if (iy == 0) {
          nd.fixed_y = true;
          if (ix == 0 && iz == 0) {
            nd.fixed_x = true;
            nd.fixed_z = true;
          } else if (ix == nx && iz == 0) {
            nd.fixed_z = true;
          }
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

    FemTetElement3D tet{};
    tet.nodes = {i0, i1, i2, i3};
    if (!mat3Inverse(dm, tet.dm_inv)) return;
    tet.rest_volume_m3 = det / 6.0;
    const double tet_mass = tet.rest_volume_m3 * std::max(1.0, mat_.density_kg_m3);
    for (const std::size_t ni : tet.nodes) nodes_[ni].mass += 0.25 * tet_mass;
    elements_.push_back(tet);
  };

  // Conformal alternating 5-tetrahedron decomposition of every hex cell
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

void ContinuumTet3DSolver::applyRigidRotationZ(double angle_rad) noexcept {
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  for (auto& nd : nodes_) {
    const double x = nd.x;
    const double y = nd.y;
    nd.x = c * x - s * y;
    nd.y = s * x + c * y;
  }
}

void ContinuumTet3DSolver::prescribeUniaxialStrainY(double eps_yy) noexcept {
  prescribed_eps_yy_ = eps_yy;
  const double target_top_y = cfg_.height_y_m * (1.0 + eps_yy);
  for (auto& nd : nodes_) {
    if (std::abs(nd.y0 - cfg_.height_y_m) < 1e-9) {
      nd.y = target_top_y;
      nd.fixed_y = true;
    } else if (!nd.fixed_y) {
      // Smooth linear initial guess for rapid static convergence
      nd.y = nd.y0 * (1.0 + eps_yy);
    }
  }
}

double ContinuumTet3DSolver::computeStableSubstepDt() const noexcept {
  const double c_wave = std::sqrt((lambda_pa_ + 2.0 * mu_pa_) / std::max(1.0, mat_.density_kg_m3));
  return 0.25 * std::max(1e-5, min_edge_m_) / std::max(1.0, c_wave);
}

void ContinuumTet3DSolver::computeInternalForces(
    std::vector<double>& fx,
    std::vector<double>& fy,
    std::vector<double>& fz) {
  fx.assign(nodes_.size(), 0.0);
  fy.assign(nodes_.size(), 0.0);
  fz.assign(nodes_.size(), 0.0);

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
    const auto R = extractRotation3D(F, tet.q_rot, 24);
    const auto RT = mat3Transpose(R);
    const auto S = mat3Mul(RT, F);

    // Co-rotational small strain eps = 0.5*(S + S^T) - I
    const double exx = S[0] - 1.0;
    const double eyy = S[4] - 1.0;
    const double ezz = S[8] - 1.0;
    const double exy = 0.5 * (S[1] + S[3]);
    const double exz = 0.5 * (S[2] + S[6]);
    const double eyz = 0.5 * (S[5] + S[7]);
    const double tr = exx + eyy + ezz;

    const double sxx = 2.0 * mu_pa_ * exx + lambda_pa_ * tr;
    const double syy = 2.0 * mu_pa_ * eyy + lambda_pa_ * tr;
    const double szz = 2.0 * mu_pa_ * ezz + lambda_pa_ * tr;
    const double sxy = 2.0 * mu_pa_ * exy;
    const double sxz = 2.0 * mu_pa_ * exz;
    const double syz = 2.0 * mu_pa_ * eyz;

    const double d0 = sxx - syy;
    const double d1 = syy - szz;
    const double d2 = szz - sxx;
    tet.von_mises_stress_pa = std::sqrt(std::max(0.0, 0.5 * (d0 * d0 + d1 * d1 + d2 * d2) + 3.0 * (sxy * sxy + syz * syz + sxz * sxz)));
    tet.axial_stress_yy_pa = syy;

    const std::array<double, 9> sigma_local{
        sxx, sxy, sxz,
        sxy, syy, syz,
        sxz, syz, szz,
    };
    const auto P = mat3Mul(R, sigma_local);
    const auto H = mat3Mul(P, mat3Transpose(tet.dm_inv));
    const double s_vol = -tet.rest_volume_m3;

    const double f1x = s_vol * H[0], f2x = s_vol * H[1], f3x = s_vol * H[2];
    const double f1y = s_vol * H[3], f2y = s_vol * H[4], f3y = s_vol * H[5];
    const double f1z = s_vol * H[6], f2z = s_vol * H[7], f3z = s_vol * H[8];

    fx[tet.nodes[1]] += f1x; fy[tet.nodes[1]] += f1y; fz[tet.nodes[1]] += f1z;
    fx[tet.nodes[2]] += f2x; fy[tet.nodes[2]] += f2y; fz[tet.nodes[2]] += f2z;
    fx[tet.nodes[3]] += f3x; fy[tet.nodes[3]] += f3y; fz[tet.nodes[3]] += f3z;
    fx[tet.nodes[0]] -= (f1x + f2x + f3x);
    fy[tet.nodes[0]] -= (f1y + f2y + f3y);
    fz[tet.nodes[0]] -= (f1z + f2z + f3z);
  }
}

ContinuumSummary3D ContinuumTet3DSolver::summarize(
    const std::vector<double>& fx,
    const std::vector<double>& fy,
    const std::vector<double>& fz) const noexcept {
  ContinuumSummary3D out{};
  double sum_syy = 0.0;
  for (const auto& tet : elements_) {
    sum_syy += tet.axial_stress_yy_pa;
    out.max_von_mises_pa = std::max(out.max_von_mises_pa, tet.von_mises_stress_pa);
  }
  if (!elements_.empty()) {
    out.mean_axial_stress_yy_pa = sum_syy / static_cast<double>(elements_.size());
  }

  double x_min = 1e9, x_max = -1e9, z_min = 1e9, z_max = -1e9;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    const auto& nd = nodes_[i];
    x_min = std::min(x_min, nd.x);
    x_max = std::max(x_max, nd.x);
    z_min = std::min(z_min, nd.z);
    z_max = std::max(z_max, nd.z);
    const double rx = nd.fixed_x ? 0.0 : fx[i];
    const double ry = nd.fixed_y ? 0.0 : fy[i];
    const double rz = nd.fixed_z ? 0.0 : fz[i];
    out.max_nodal_residual_n = std::max(out.max_nodal_residual_n, std::sqrt(rx * rx + ry * ry + rz * rz));
  }
  out.lateral_strain_xx = ((x_max - x_min) - cfg_.width_x_m) / std::max(1e-9, cfg_.width_x_m);
  out.lateral_strain_zz = ((z_max - z_min) - cfg_.depth_z_m) / std::max(1e-9, cfg_.depth_z_m);
  if (std::abs(prescribed_eps_yy_) > 1e-12) {
    out.effective_poisson_ratio = -0.5 * (out.lateral_strain_xx + out.lateral_strain_zz) / prescribed_eps_yy_;
  }
  return out;
}

ContinuumSummary3D ContinuumTet3DSolver::evaluateCurrentState() {
  std::vector<double> fx, fy, fz;
  computeInternalForces(fx, fy, fz);
  return summarize(fx, fy, fz);
}

ContinuumSummary3D ContinuumTet3DSolver::relaxToEquilibrium(int max_steps) {
  const double sdt = computeStableSubstepDt();
  std::vector<double> fx, fy, fz;
  double prev_ke = 0.0;

  for (int s = 0; s < max_steps; ++s) {
    computeInternalForces(fx, fy, fz);
    double ke = 0.0;
    double max_res = 0.0;
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& nd = nodes_[i];
      if (nd.mass <= 0.0) continue;
      const double rx = nd.fixed_x ? 0.0 : fx[i];
      const double ry = nd.fixed_y ? 0.0 : fy[i];
      const double rz = nd.fixed_z ? 0.0 : fz[i];
      max_res = std::max(max_res, std::sqrt(rx * rx + ry * ry + rz * rz));
      if (!nd.fixed_x) { nd.vx += (rx / nd.mass) * sdt; nd.x += nd.vx * sdt; }
      if (!nd.fixed_y) { nd.vy += (ry / nd.mass) * sdt; nd.y += nd.vy * sdt; }
      if (!nd.fixed_z) { nd.vz += (rz / nd.mass) * sdt; nd.z += nd.vz * sdt; }
      ke += 0.5 * nd.mass * (nd.vx * nd.vx + nd.vy * nd.vy + nd.vz * nd.vz);
    }
    if (ke < prev_ke && s > 4) {
      for (auto& nd : nodes_) { nd.vx = 0.0; nd.vy = 0.0; nd.vz = 0.0; }
      prev_ke = 0.0;
    } else {
      prev_ke = ke;
    }
    if (s > 12 && max_res < 1e-3) break;
  }
  computeInternalForces(fx, fy, fz);
  return summarize(fx, fy, fz);
}

}  // namespace ms
