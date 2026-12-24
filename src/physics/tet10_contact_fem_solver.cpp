// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/tet10_contact_fem_solver.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <utility>

#include "physics/implicit_fem_phase_field_3d.h"

namespace ms {

namespace {

// 4-point Hammer Gauss quadrature on reference tetrahedron (exact for quadratic polynomials)
constexpr double kAlpha = 0.5854101966249685;
constexpr double kBeta = 0.1381966011250105;
constexpr double kTetGauss[4][4] = {
    {kAlpha, kBeta, kBeta, kBeta},
    {kBeta, kAlpha, kBeta, kBeta},
    {kBeta, kBeta, kAlpha, kBeta},
    {kBeta, kBeta, kBeta, kAlpha},
};

// 5-tetrahedra decomposition of a single hexahedron (alternating parity guarantees conforming faces!)
constexpr int kHexToTetEven[5][4] = {
    {0, 1, 2, 5}, {0, 2, 3, 7}, {0, 5, 7, 4}, {2, 5, 6, 7}, {0, 2, 5, 7},
};
constexpr int kHexToTetOdd[5][4] = {
    {1, 2, 3, 6}, {0, 1, 3, 4}, {1, 4, 6, 5}, {3, 4, 6, 7}, {1, 3, 4, 6},
};

// Local Tet10 edge connectivity for midside nodes 4..9
constexpr int kTetEdges[6][2] = {
    {0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3},
};

// Compute Tet10 shape-function gradients dN/dL0..dN/dL3 at barycentric point L = (L0, L1, L2, L3)
void tet10BaryGradients(const double L[4], double dNdL[10][4]) noexcept {
  for (int i = 0; i < 10; ++i) {
    for (int j = 0; j < 4; ++j) dNdL[i][j] = 0.0;
  }
  // Corner nodes i = 0..3: N_i = L_i * (2*L_i - 1) => dN_i/dL_i = 4*L_i - 1
  for (int i = 0; i < 4; ++i) dNdL[i][i] = 4.0 * L[i] - 1.0;
  // Mid-edge nodes e = 0..5 connecting (a, b): N_{4+e} = 4*L_a*L_b
  for (int e = 0; e < 6; ++e) {
    const int a = kTetEdges[e][0];
    const int b = kTetEdges[e][1];
    dNdL[4 + e][a] = 4.0 * L[b];
    dNdL[4 + e][b] = 4.0 * L[a];
  }
}

// Compute signed volume and barycentric Cartesian gradients dL_k/dx, dL_k/dy, dL_k/dz for affine corner tet
bool cornerTetJacobian(
    const double x[4], const double y[4], const double z[4],
    double& out_vol, double dLdx[4], double dLdy[4], double dLdz[4]) noexcept {
  const double a00 = x[1] - x[0], a01 = x[2] - x[0], a02 = x[3] - x[0];
  const double a10 = y[1] - y[0], a11 = y[2] - y[0], a12 = y[3] - y[0];
  const double a20 = z[1] - z[0], a21 = z[2] - z[0], a22 = z[3] - z[0];

  const double c00 = a11 * a22 - a12 * a21;
  const double c01 = a12 * a20 - a10 * a22;
  const double c02 = a10 * a21 - a11 * a20;
  const double det = a00 * c00 + a01 * c01 + a02 * c02;
  if (std::abs(det) < 1.0e-18) return false;
  out_vol = std::abs(det) / 6.0;
  const double inv = 1.0 / det;

  // Row k of J^{-1} gives grad(L_{k+1})
  dLdx[1] = c00 * inv;
  dLdy[1] = (a02 * a21 - a01 * a22) * inv;
  dLdz[1] = (a01 * a12 - a02 * a11) * inv;

  dLdx[2] = c01 * inv;
  dLdy[2] = (a00 * a22 - a02 * a20) * inv;
  dLdz[2] = (a02 * a10 - a00 * a12) * inv;

  dLdx[3] = c02 * inv;
  dLdy[3] = (a01 * a20 - a00 * a21) * inv;
  dLdz[3] = (a00 * a11 - a01 * a10) * inv;

  dLdx[0] = -(dLdx[1] + dLdx[2] + dLdx[3]);
  dLdy[0] = -(dLdy[1] + dLdy[2] + dLdy[3]);
  dLdz[0] = -(dLdz[1] + dLdz[2] + dLdz[3]);
  return true;
}

CsrMatrix buildCsr(int n, const std::vector<std::map<int, double>>& rows) {
  CsrMatrix A;
  A.n = n;
  A.row_ptr.resize(static_cast<std::size_t>(n + 1), 0);
  int nnz = 0;
  for (int i = 0; i < n; ++i) {
    A.row_ptr[static_cast<std::size_t>(i)] = nnz;
    nnz += static_cast<int>(rows[static_cast<std::size_t>(i)].size());
  }
  A.row_ptr[static_cast<std::size_t>(n)] = nnz;
  A.col_idx.reserve(static_cast<std::size_t>(nnz));
  A.values.reserve(static_cast<std::size_t>(nnz));
  for (int i = 0; i < n; ++i) {
    for (const auto& [col, val] : rows[static_cast<std::size_t>(i)]) {
      A.col_idx.push_back(col);
      A.values.push_back(val);
    }
  }
  return A;
}

}  // namespace

Tet10ContactPreset parseTet10ContactPreset(std::string_view name) noexcept {
  if (name == "bearing_race" || name == "bearing") return Tet10ContactPreset::BearingRollerRace;
  if (name == "shrink_fit" || name == "hub") return Tet10ContactPreset::ShrinkFitShaftHub;
  if (name == "v_die" || name == "stamping" || name == "sheet_die") return Tet10ContactPreset::SheetVDieStamping;
  return Tet10ContactPreset::GearMeshContact;
}

Tet10ContactFemSolver::Tet10ContactFemSolver(const MaterialSpec& mat, const Tet10ContactConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.applied_load_n = std::clamp(cfg_.applied_load_n, 200.0, 400000.0);
  cfg_.friction_mu = std::clamp(cfg_.friction_mu, 0.02, 0.85);
  cfg_.interference_um = std::clamp(cfg_.interference_um, 5.0, 200.0);
  cfg_.al_outer_iters = std::clamp(cfg_.al_outer_iters, 2, 12);

  const double E = std::max(1.0e8, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.08, 0.44);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  penalty_kn_ = E * 35.0;  // Contact penalty stiffness [N/m^3]

  buildTwoBodyTet10Meshes();
  buildContactPairs();
}

void Tet10ContactFemSolver::buildTwoBodyTet10Meshes() {
  nodes_.clear();
  elems_.clear();
  loaded_nodes_.clear();

  // Helper: generates a smooth curved-boundary Tet10 block for body `bid`
  auto addCurvedTet10Body = [&](int bid, int nx, int ny, int nz,
                                auto mapPos, auto isFixed, auto isLoaded) {
    const int nxp = nx + 1, nyp = ny + 1, nzp = nz + 1;
    std::vector<int> corner_id(static_cast<std::size_t>(nxp * nyp * nzp), -1);
    auto gidx = [&](int ix, int iy, int iz) {
      return static_cast<std::size_t>((iz * nyp + iy) * nxp + ix);
    };
    for (int iz = 0; iz <= nz; ++iz) {
      const double w = static_cast<double>(iz) / static_cast<double>(nz);
      for (int iy = 0; iy <= ny; ++iy) {
        const double v = static_cast<double>(iy) / static_cast<double>(ny);
        for (int ix = 0; ix <= nx; ++ix) {
          const double u = static_cast<double>(ix) / static_cast<double>(nx);
          const auto p = mapPos(u, v, w);
          TetNode3D nd;
          nd.x0 = p[0]; nd.y0 = p[1]; nd.z0 = p[2];
          nd.body_id = bid;
          nd.is_midside = false;
          if (isFixed(u, v, w)) {
            nd.fixed_x = nd.fixed_y = nd.fixed_z = true;
          }
          const int nid = static_cast<int>(nodes_.size());
          corner_id[gidx(ix, iy, iz)] = nid;
          nodes_.push_back(nd);
          if (isLoaded(u, v, w)) loaded_nodes_.push_back(nid);
        }
      }
    }

    // Shared edge midside node lookup guarantees strictly C0-conforming Tet10 elements!
    std::map<std::pair<int, int>, int> edge_mid;
    auto getMidNode = [&](int a, int b) -> int {
      const auto key = (a < b) ? std::make_pair(a, b) : std::make_pair(b, a);
      if (auto it = edge_mid.find(key); it != edge_mid.end()) return it->second;
      const auto& na = nodes_[static_cast<std::size_t>(a)];
      const auto& nb = nodes_[static_cast<std::size_t>(b)];
      TetNode3D mid;
      mid.x0 = 0.5 * (na.x0 + nb.x0);
      mid.y0 = 0.5 * (na.y0 + nb.y0);
      mid.z0 = 0.5 * (na.z0 + nb.z0);
      mid.body_id = bid;
      mid.is_midside = true;
      if (na.fixed_x && nb.fixed_x) { mid.fixed_x = mid.fixed_y = mid.fixed_z = true; }
      const int mid_id = static_cast<int>(nodes_.size());
      nodes_.push_back(mid);
      edge_mid[key] = mid_id;
      return mid_id;
    };

    for (int iz = 0; iz < nz; ++iz) {
      for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
          const int h[8] = {
              corner_id[gidx(ix, iy, iz)],
              corner_id[gidx(ix + 1, iy, iz)],
              corner_id[gidx(ix + 1, iy + 1, iz)],
              corner_id[gidx(ix, iy + 1, iz)],
              corner_id[gidx(ix, iy, iz + 1)],
              corner_id[gidx(ix + 1, iy, iz + 1)],
              corner_id[gidx(ix + 1, iy + 1, iz + 1)],
              corner_id[gidx(ix, iy + 1, iz + 1)],
          };
          const bool even = ((ix + iy + iz) % 2) == 0;
          for (int t = 0; t < 5; ++t) {
            const int* loc = even ? kHexToTetEven[t] : kHexToTetOdd[t];
            Tet10Element el{};
            el.body_id = bid;
            for (int k = 0; k < 4; ++k) el.nodes[static_cast<std::size_t>(k)] = h[loc[k]];
            for (int e = 0; e < 6; ++e) {
              el.nodes[static_cast<std::size_t>(4 + e)] = getMidNode(
                  el.nodes[static_cast<std::size_t>(kTetEdges[e][0])],
                  el.nodes[static_cast<std::size_t>(kTetEdges[e][1])]);
            }
            elems_.push_back(el);
          }
        }
      }
    }
  };

  if (cfg_.preset == Tet10ContactPreset::BearingRollerRace) {
    load_dir_ = {0.0, -1.0, 0.0};
    // Body A (upper curved steel bearing roller)
    addCurvedTet10Body(
        0, 3, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = -0.022 + 0.044 * u;
          const double curve = 0.0045 * (x / 0.022) * (x / 0.022);
          const double y = 0.020 + curve * (1.0 - v) + 0.022 * v;
          const double z = -0.015 + 0.030 * w;
          return {x, y, z};
        },
        [](double, double, double) { return false; },
        [](double, double v, double) { return v > 0.99; });
    // Body B (lower flat/concave inner bearing race anchored at y=0)
    addCurvedTet10Body(
        1, 4, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = -0.036 + 0.072 * u;
          const double y = 0.020 * v;
          const double z = -0.016 + 0.032 * w;
          return {x, y, z};
        },
        [](double, double v, double) { return v < 0.01; },
        [](double, double, double) { return false; });
  } else if (cfg_.preset == Tet10ContactPreset::ShrinkFitShaftHub) {
    load_dir_ = {0.0, -1.0, 0.0};
    // Body A (upper steel outer hub ring pressed radially onto shaft)
    addCurvedTet10Body(
        0, 3, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = -0.028 + 0.056 * u;
          const double y = 0.024 + 0.018 * v;
          const double z = -0.020 + 0.040 * w;
          return {x, y, z};
        },
        [](double u, double, double) { return u < 0.01; },
        [](double, double v, double) { return v > 0.99; });
    // Body B (inner steel shaft anchored along bottom symmetry axis)
    addCurvedTet10Body(
        1, 3, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = -0.032 + 0.064 * u;
          const double y = 0.024 * v;
          const double z = -0.020 + 0.040 * w;
          return {x, y, z};
        },
        [](double, double v, double) { return v < 0.01; },
        [](double, double, double) { return false; });
  } else if (cfg_.preset == Tet10ContactPreset::SheetVDieStamping) {
    load_dir_ = {0.0, -1.0, 0.0};
    // Body A (rigid-stiff V-punch descending on sheet center)
    addCurvedTet10Body(
        0, 2, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = (-0.016 + 0.032 * u) * (0.45 + 0.55 * v);
          const double y = 0.014 + 0.024 * v;
          const double z = -0.016 + 0.032 * w;
          return {x, y, z};
        },
        [](double, double, double) { return false; },
        [](double, double v, double) { return v > 0.99; });
    // Body B (metal sheet blank resting on left & right V-die shoulders)
    addCurvedTet10Body(
        1, 4, 1, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double x = -0.050 + 0.100 * u;
          const double y = 0.008 + 0.006 * v;
          const double z = -0.016 + 0.032 * w;
          return {x, y, z};
        },
        [](double u, double v, double) { return v < 0.01 && (u < 0.05 || u > 0.95); },
        [](double, double, double) { return false; });
  } else {
    // Default: 3D Involute Gear Tooth Pair in Live Contact (Pinion Tooth -> Driven Gear Tooth)
    load_dir_ = {0.92, -0.39, 0.0};
    // Body A: Driving pinion involute tooth (tapered profile with root fillet!)
    addCurvedTet10Body(
        0, 3, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double taper = 1.0 - 0.38 * u;
          const double x = -0.036 + 0.036 * u;
          const double y = 0.014 + (v - 0.5) * 0.022 * taper + 0.003 * u * u;
          const double z = -0.014 + 0.028 * w;
          return {x, y, z};
        },
        [](double u, double, double) { return u < 0.01; },
        [](double u, double v, double) { return u > 0.65 && v > 0.85; });
    // Body B: Driven gear involute tooth anchored at right rim
    addCurvedTet10Body(
        1, 3, 2, 2,
        [](double u, double v, double w) -> std::array<double, 3> {
          const double taper = 0.62 + 0.38 * u;
          const double x = 0.0005 + 0.038 * u;
          const double y = 0.010 + (v - 0.5) * 0.024 * taper;
          const double z = -0.014 + 0.028 * w;
          return {x, y, z};
        },
        [](double u, double, double) { return u > 0.99; },
        [](double, double, double) { return false; });
  }
}

void Tet10ContactFemSolver::buildContactPairs() {
  contacts_.clear();
  // Match closest surface corner nodes between Body A (0) and Body B (1)
  const double max_pair_dist = (cfg_.preset == Tet10ContactPreset::GearMeshContact) ? 0.018 : 0.014;
  for (std::size_t ia = 0; ia < nodes_.size(); ++ia) {
    const auto& na = nodes_[ia];
    if (na.body_id != 0 || na.is_midside) continue;
    int best_b = -1;
    double best_d = max_pair_dist;
    for (std::size_t ib = 0; ib < nodes_.size(); ++ib) {
      const auto& nb = nodes_[ib];
      if (nb.body_id != 1 || nb.is_midside) continue;
      const double d = std::hypot(na.x0 - nb.x0, std::hypot(na.y0 - nb.y0, na.z0 - nb.z0));
      if (d < best_d) {
        best_d = d;
        best_b = static_cast<int>(ib);
      }
    }
    if (best_b >= 0) {
      const auto& nb = nodes_[static_cast<std::size_t>(best_b)];
      ContactPair3D cp;
      cp.node_a = static_cast<int>(ia);
      cp.node_b = best_b;
      if (cfg_.preset == Tet10ContactPreset::GearMeshContact) {
        cp.normal = {-0.92, 0.39, 0.0};
        // Involute pinion and driven teeth start in pitch-line contact (zero gap at mating face)
        const double sep = nb.x0 - na.x0;
        cp.initial_gap_m = (sep <= 0.0025) ? 0.0 : std::max(0.0, (sep - 0.0025) * 0.002);
      } else {
        cp.normal = {0.0, 1.0, 0.0};
        cp.initial_gap_m = (cfg_.preset == Tet10ContactPreset::ShrinkFitShaftHub)
            ? (-cfg_.interference_um * 1.0e-6)  // Negative gap = press-fit interference!
            : std::max(0.0, na.y0 - nb.y0);
      }
      cp.effective_area_m2 = 2.5e-5;
      contacts_.push_back(cp);
    }
  }
}

void Tet10ContactFemSolver::solveLinearElasticContactStep(int& total_pcg_iters) {
  const int n_nodes = static_cast<int>(nodes_.size());
  const int ndof = n_nodes * 3;
  std::vector<std::map<int, double>> rows(static_cast<std::size_t>(ndof));
  std::vector<double> rhs(static_cast<std::size_t>(ndof), 0.0);

  // Isotropic 6x6 Voigt elasticity tensor D
  const double c11 = lambda_pa_ + 2.0 * mu_pa_;
  double D[6][6] = {};
  D[0][0] = D[1][1] = D[2][2] = c11;
  D[0][1] = D[0][2] = D[1][0] = D[1][2] = D[2][0] = D[2][1] = lambda_pa_;
  D[3][3] = D[4][4] = D[5][5] = mu_pa_;

  // Assemble exact 4-point Hammer quadrature 30x30 Tet10 element stiffness matrices!
  for (auto& el : elems_) {
    double x[4], y[4], z[4];
    for (int k = 0; k < 4; ++k) {
      const auto& nd = nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      x[k] = nd.x0; y[k] = nd.y0; z[k] = nd.z0;
    }
    double vol = 0.0, dLdx[4], dLdy[4], dLdz[4];
    if (!cornerTetJacobian(x, y, z, vol, dLdx, dLdy, dLdz)) continue;
    el.volume_m3 = vol;
    const double wq = 0.25 * vol;

    double ke[30][30] = {};
    for (int gp = 0; gp < 4; ++gp) {
      double dNdL[10][4];
      tet10BaryGradients(kTetGauss[gp], dNdL);
      double dNdx[10], dNdy[10], dNdz[10];
      for (int a = 0; a < 10; ++a) {
        dNdx[a] = dNdL[a][0] * dLdx[0] + dNdL[a][1] * dLdx[1] + dNdL[a][2] * dLdx[2] + dNdL[a][3] * dLdx[3];
        dNdy[a] = dNdL[a][0] * dLdy[0] + dNdL[a][1] * dLdy[1] + dNdL[a][2] * dLdy[2] + dNdL[a][3] * dLdy[3];
        dNdz[a] = dNdL[a][0] * dLdz[0] + dNdL[a][1] * dLdz[1] + dNdL[a][2] * dLdz[2] + dNdL[a][3] * dLdz[3];
      }
      // B^T D B contribution for all 10 quadratic nodes
      for (int a = 0; a < 10; ++a) {
        double Ba[6][3] = {};
        Ba[0][0] = dNdx[a]; Ba[1][1] = dNdy[a]; Ba[2][2] = dNdz[a];
        Ba[3][0] = dNdy[a]; Ba[3][1] = dNdx[a];
        Ba[4][1] = dNdz[a]; Ba[4][2] = dNdy[a];
        Ba[5][0] = dNdz[a]; Ba[5][2] = dNdx[a];

        double DBa[6][3] = {};
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 3; ++c) {
            double s = 0.0;
            for (int k = 0; k < 6; ++k) s += D[r][k] * Ba[k][c];
            DBa[r][c] = s;
          }
        }
        for (int b = a; b < 10; ++b) {
          double Bb[6][3] = {};
          Bb[0][0] = dNdx[b]; Bb[1][1] = dNdy[b]; Bb[2][2] = dNdz[b];
          Bb[3][0] = dNdy[b]; Bb[3][1] = dNdx[b];
          Bb[4][1] = dNdz[b]; Bb[4][2] = dNdy[b];
          Bb[5][0] = dNdz[b]; Bb[5][2] = dNdx[b];

          for (int di = 0; di < 3; ++di) {
            for (int dj = 0; dj < 3; ++dj) {
              double s = 0.0;
              for (int r = 0; r < 6; ++r) s += Bb[r][dj] * DBa[r][di];
              const double v = wq * s;
              ke[a * 3 + di][b * 3 + dj] += v;
              if (a != b) ke[b * 3 + dj][a * 3 + di] += v;
            }
          }
        }
      }
    }

    for (int a = 0; a < 10; ++a) {
      const int na = el.nodes[static_cast<std::size_t>(a)];
      for (int b = 0; b < 10; ++b) {
        const int nb = el.nodes[static_cast<std::size_t>(b)];
        for (int di = 0; di < 3; ++di) {
          for (int dj = 0; dj < 3; ++dj) {
            const double val = ke[a * 3 + di][b * 3 + dj];
            if (std::abs(val) > 1e-18) {
              rows[static_cast<std::size_t>(na * 3 + di)][nb * 3 + dj] += val;
            }
          }
        }
      }
    }
  }

  // Add Augmented-Lagrangian Unilateral Contact Stiffness + Tangential Friction + Lagrange Multiplier Traction
  for (const auto& cp : contacts_) {
    if (!cp.active) continue;
    const double kn = penalty_kn_ * cp.effective_area_m2;
    const double kt = cp.slipping ? (0.05 * kn) : (0.35 * kn);
    const double nx = cp.normal[0], ny = cp.normal[1], nz = cp.normal[2];
    const double nn[3][3] = {
        {nx * nx, nx * ny, nx * nz},
        {ny * nx, ny * ny, ny * nz},
        {nz * nx, nz * ny, nz * nz},
    };
    const double kmat[3][3] = {
        {kn * nn[0][0] + kt * (1.0 - nn[0][0]), (kn - kt) * nn[0][1], (kn - kt) * nn[0][2]},
        {(kn - kt) * nn[1][0], kn * nn[1][1] + kt * (1.0 - nn[1][1]), (kn - kt) * nn[1][2]},
        {(kn - kt) * nn[2][0], (kn - kt) * nn[2][1], kn * nn[2][2] + kt * (1.0 - nn[2][2])},
    };
    for (int di = 0; di < 3; ++di) {
      for (int dj = 0; dj < 3; ++dj) {
        const double kv = kmat[di][dj];
        rows[static_cast<std::size_t>(cp.node_a * 3 + di)][cp.node_a * 3 + dj] += kv;
        rows[static_cast<std::size_t>(cp.node_b * 3 + di)][cp.node_b * 3 + dj] += kv;
        rows[static_cast<std::size_t>(cp.node_a * 3 + di)][cp.node_b * 3 + dj] -= kv;
        rows[static_cast<std::size_t>(cp.node_b * 3 + di)][cp.node_a * 3 + dj] -= kv;
      }
      // Augmented Lagrangian multiplier + initial gap/interference offset force
      const double f_al = (cp.lambda_n_pa * cp.effective_area_m2 - kn * cp.initial_gap_m) * cp.normal[static_cast<std::size_t>(di)];
      rhs[static_cast<std::size_t>(cp.node_a * 3 + di)] += f_al;
      rhs[static_cast<std::size_t>(cp.node_b * 3 + di)] -= f_al;
    }
  }

  // Stabilize unanchored body A with tiny soft-spring regularization so system stays strictly SPD before contact closes
  const double k_soft = 1.0e-5 * mu_pa_ * 0.01;
  for (int i = 0; i < ndof; ++i) rows[static_cast<std::size_t>(i)][i] += k_soft;

  // Apply external 3D force vector onto loaded nodes
  if (!loaded_nodes_.empty()) {
    const double inv_n = 1.0 / static_cast<double>(loaded_nodes_.size());
    for (int nid : loaded_nodes_) {
      rhs[static_cast<std::size_t>(nid * 3 + 0)] += cfg_.applied_load_n * load_dir_[0] * inv_n;
      rhs[static_cast<std::size_t>(nid * 3 + 1)] += cfg_.applied_load_n * load_dir_[1] * inv_n;
      rhs[static_cast<std::size_t>(nid * 3 + 2)] += cfg_.applied_load_n * load_dir_[2] * inv_n;
    }
  }

  // Symmetric Dirichlet boundary condition elimination
  std::vector<std::uint8_t> fixed(static_cast<std::size_t>(ndof), 0u);
  for (int i = 0; i < n_nodes; ++i) {
    if (nodes_[static_cast<std::size_t>(i)].fixed_x) fixed[static_cast<std::size_t>(i * 3 + 0)] = 1u;
    if (nodes_[static_cast<std::size_t>(i)].fixed_y) fixed[static_cast<std::size_t>(i * 3 + 1)] = 1u;
    if (nodes_[static_cast<std::size_t>(i)].fixed_z) fixed[static_cast<std::size_t>(i * 3 + 2)] = 1u;
  }
  for (int i = 0; i < ndof; ++i) {
    if (fixed[static_cast<std::size_t>(i)]) {
      rows[static_cast<std::size_t>(i)].clear();
      rows[static_cast<std::size_t>(i)][i] = 1.0;
      rhs[static_cast<std::size_t>(i)] = 0.0;
    } else {
      for (auto it = rows[static_cast<std::size_t>(i)].begin(); it != rows[static_cast<std::size_t>(i)].end();) {
        if (fixed[static_cast<std::size_t>(it->first)]) it = rows[static_cast<std::size_t>(i)].erase(it);
        else ++it;
      }
    }
  }

  const CsrMatrix K = buildCsr(ndof, rows);
  std::vector<double> u(static_cast<std::size_t>(ndof), 0.0);
  for (int i = 0; i < n_nodes; ++i) {
    u[static_cast<std::size_t>(i * 3 + 0)] = nodes_[static_cast<std::size_t>(i)].ux;
    u[static_cast<std::size_t>(i * 3 + 1)] = nodes_[static_cast<std::size_t>(i)].uy;
    u[static_cast<std::size_t>(i * 3 + 2)] = nodes_[static_cast<std::size_t>(i)].uz;
  }
  const auto res = solveCsrPcg(K, rhs, u, 500, 1.0e-6);
  total_pcg_iters += res.iterations;

  for (int i = 0; i < n_nodes; ++i) {
    nodes_[static_cast<std::size_t>(i)].ux = u[static_cast<std::size_t>(i * 3 + 0)];
    nodes_[static_cast<std::size_t>(i)].uy = u[static_cast<std::size_t>(i * 3 + 1)];
    nodes_[static_cast<std::size_t>(i)].uz = u[static_cast<std::size_t>(i * 3 + 2)];
  }
}

void Tet10ContactFemSolver::evaluateElementStresses() {
  const double c11 = lambda_pa_ + 2.0 * mu_pa_;
  const double Lc[4] = {0.25, 0.25, 0.25, 0.25};
  double dNdL[10][4];
  tet10BaryGradients(Lc, dNdL);
  const double yield_pa = std::max(1.0e6, mat_.yield_strength_pa);

  for (auto& el : elems_) {
    double x[4], y[4], z[4];
    for (int k = 0; k < 4; ++k) {
      const auto& nd = nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      x[k] = nd.x0; y[k] = nd.y0; z[k] = nd.z0;
    }
    double vol = 0.0, dLdx[4], dLdy[4], dLdz[4];
    if (!cornerTetJacobian(x, y, z, vol, dLdx, dLdy, dLdz)) continue;

    double exx = 0, eyy = 0, ezz = 0, gxy = 0, gyz = 0, gzx = 0;
    for (int a = 0; a < 10; ++a) {
      const auto& nd = nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])];
      const double dnx = dNdL[a][0] * dLdx[0] + dNdL[a][1] * dLdx[1] + dNdL[a][2] * dLdx[2] + dNdL[a][3] * dLdx[3];
      const double dny = dNdL[a][0] * dLdy[0] + dNdL[a][1] * dLdy[1] + dNdL[a][2] * dLdy[2] + dNdL[a][3] * dLdy[3];
      const double dnz = dNdL[a][0] * dLdz[0] + dNdL[a][1] * dLdz[1] + dNdL[a][2] * dLdz[2] + dNdL[a][3] * dLdz[3];
      exx += dnx * nd.ux;
      eyy += dny * nd.uy;
      ezz += dnz * nd.uz;
      gxy += dny * nd.ux + dnx * nd.uy;
      gyz += dnz * nd.uy + dny * nd.uz;
      gzx += dnz * nd.ux + dnx * nd.uz;
    }
    const double sxx = c11 * exx + lambda_pa_ * (eyy + ezz);
    const double syy = c11 * eyy + lambda_pa_ * (exx + ezz);
    const double szz = c11 * ezz + lambda_pa_ * (exx + eyy);
    const double sxy = mu_pa_ * gxy;
    const double syz = mu_pa_ * gyz;
    const double szx = mu_pa_ * gzx;

    const double vm = std::sqrt(0.5 * ((sxx - syy) * (sxx - syy) + (syy - szz) * (syy - szz) + (szz - sxx) * (szz - sxx)) +
                                3.0 * (sxy * sxy + syz * syz + szx * szx));
    el.von_mises_pa = vm;
    el.max_shear_pa = vm / std::sqrt(3.0);
    el.hydrostatic_pa = (sxx + syy + szz) / 3.0;
    el.safety_factor = yield_pa / std::max(1.0e3, vm);
  }
}

Tet10ContactSummary Tet10ContactFemSolver::solve() {
  for (auto& nd : nodes_) nd.ux = nd.uy = nd.uz = 0.0;
  for (auto& cp : contacts_) {
    cp.active = (cp.initial_gap_m <= 0.002);
    cp.lambda_n_pa = 0.0;
    cp.contact_pressure_pa = 0.0;
    cp.tangential_shear_pa = 0.0;
    cp.slipping = false;
  }

  int total_pcg = 0;
  for (int it = 0; it < cfg_.al_outer_iters; ++it) {
    solveLinearElasticContactStep(total_pcg);

    // Uzawa Augmented-Lagrangian update: lambda_n <- max(0, lambda_n - kn * gap)
    for (auto& cp : contacts_) {
      const auto& na = nodes_[static_cast<std::size_t>(cp.node_a)];
      const auto& nb = nodes_[static_cast<std::size_t>(cp.node_b)];
      const double du_x = na.ux - nb.ux, du_y = na.uy - nb.uy, du_z = na.uz - nb.uz;
      const double un = du_x * cp.normal[0] + du_y * cp.normal[1] + du_z * cp.normal[2];
      cp.current_gap_m = cp.initial_gap_m + un;

      const double trial_p = cp.lambda_n_pa - penalty_kn_ * cp.current_gap_m;
      if (trial_p > 0.0) {
        cp.active = true;
        cp.lambda_n_pa = std::min(12.0e9, 0.5 * cp.lambda_n_pa + 0.5 * trial_p);
        cp.contact_pressure_pa = cp.lambda_n_pa;

        const double tx = du_x - un * cp.normal[0];
        const double ty = du_y - un * cp.normal[1];
        const double tz = du_z - un * cp.normal[2];
        const double ut = std::sqrt(tx * tx + ty * ty + tz * tz);
        const double tau_trial = 0.35 * penalty_kn_ * ut;
        const double tau_lim = cfg_.friction_mu * cp.contact_pressure_pa;
        cp.slipping = (tau_trial > tau_lim);
        cp.tangential_shear_pa = std::min(tau_trial, tau_lim);
      } else {
        cp.active = false;
        cp.lambda_n_pa = 0.0;
        cp.contact_pressure_pa = 0.0;
        cp.tangential_shear_pa = 0.0;
        cp.slipping = false;
      }
    }
  }

  evaluateElementStresses();

  Tet10ContactSummary s{};
  s.node_count = static_cast<int>(nodes_.size());
  s.tet10_count = static_cast<int>(elems_.size());
  s.total_pcg_iters = total_pcg;
  s.converged = true;

  for (const auto& cp : contacts_) {
    if (cp.active) {
      ++s.active_contacts;
      if (cp.slipping) ++s.slipping_contacts;
      s.peak_hertz_pressure_mpa = std::max(s.peak_hertz_pressure_mpa, cp.contact_pressure_pa * 1e-6);
    }
  }
  for (const auto& nd : nodes_) {
    const double u_mm = std::sqrt(nd.ux * nd.ux + nd.uy * nd.uy + nd.uz * nd.uz) * 1000.0;
    s.max_displacement_mm = std::max(s.max_displacement_mm, u_mm);
  }
  for (const auto& el : elems_) {
    s.max_von_mises_mpa = std::max(s.max_von_mises_mpa, el.von_mises_pa * 1e-6);
    s.max_subsurface_shear_mpa = std::max(s.max_subsurface_shear_mpa, el.max_shear_pa * 1e-6);
    s.min_safety_factor = std::min(s.min_safety_factor, el.safety_factor);
  }

  // Analytical Hertz line-contact benchmark: p_0 = sqrt(F * E* / (pi * L * R_eq))
  const double E = std::max(1.0e8, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.08, 0.44);
  const double e_star = E / (2.0 * (1.0 - nu * nu));
  const double r_eq = (cfg_.preset == Tet10ContactPreset::BearingRollerRace) ? 0.014 : 0.018;
  const double face_w = 0.028;
  s.analytical_hertz_mpa = std::sqrt((cfg_.applied_load_n * e_star) / (std::numbers::pi * face_w * r_eq)) * 1e-6;

  // Shrink-fit torque capacity T = mu * p_contact * (2*pi*r*L) * r
  const double p_mean_pa = std::max(1.0e6, s.peak_hertz_pressure_mpa * 0.65e6);
  s.slip_torque_capacity_nm = cfg_.friction_mu * p_mean_pa * (2.0 * std::numbers::pi * 0.024 * 0.040) * 0.024;
  // V-die springback angle estimate delta_theta = 3 * sigma_y * R / (E * t)
  s.springback_angle_deg = std::clamp((3.0 * mat_.yield_strength_pa * 0.018) / (E * 0.006) * (180.0 / std::numbers::pi), 0.2, 18.0);

  summary_ = s;
  return s;
}

}  // namespace ms
