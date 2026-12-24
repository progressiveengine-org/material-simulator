// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/implicit_fem_phase_field_3d.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <sstream>

namespace ms {

void CsrMatrix::matVec(const std::vector<double>& x, std::vector<double>& y) const {
  y.assign(static_cast<std::size_t>(n), 0.0);
  for (int i = 0; i < n; ++i) {
    double sum = 0.0;
    const int r0 = row_ptr[static_cast<std::size_t>(i)];
    const int r1 = row_ptr[static_cast<std::size_t>(i + 1)];
    for (int k = r0; k < r1; ++k) {
      sum += values[static_cast<std::size_t>(k)] * x[static_cast<std::size_t>(col_idx[static_cast<std::size_t>(k)])];
    }
    y[static_cast<std::size_t>(i)] = sum;
  }
}

std::vector<double> CsrMatrix::diagonal() const {
  std::vector<double> d(static_cast<std::size_t>(n), 1.0);
  for (int i = 0; i < n; ++i) {
    const int r0 = row_ptr[static_cast<std::size_t>(i)];
    const int r1 = row_ptr[static_cast<std::size_t>(i + 1)];
    for (int k = r0; k < r1; ++k) {
      if (col_idx[static_cast<std::size_t>(k)] == i) {
        d[static_cast<std::size_t>(i)] = values[static_cast<std::size_t>(k)];
        break;
      }
    }
  }
  return d;
}

PcgSolveResult solveCsrPcg(
    const CsrMatrix& A,
    const std::vector<double>& b,
    std::vector<double>& x,
    int max_iters,
    double rel_tol) {
  PcgSolveResult out{};
  const int n = A.n;
  if (n <= 0 || static_cast<int>(b.size()) != n) return out;
  if (static_cast<int>(x.size()) != n) x.assign(static_cast<std::size_t>(n), 0.0);

  auto dot = [&](const std::vector<double>& u, const std::vector<double>& v) {
    double s = 0.0;
    for (int i = 0; i < n; ++i) s += u[static_cast<std::size_t>(i)] * v[static_cast<std::size_t>(i)];
    return s;
  };

  const double b_norm = std::sqrt(std::max(0.0, dot(b, b)));
  if (b_norm < 1e-18) {
    x.assign(static_cast<std::size_t>(n), 0.0);
    out.converged = true;
    out.relative_residual = 0.0;
    return out;
  }

  const auto diag = A.diagonal();
  std::vector<double> inv_d(static_cast<std::size_t>(n), 1.0);
  for (int i = 0; i < n; ++i) {
    const double di = diag[static_cast<std::size_t>(i)];
    inv_d[static_cast<std::size_t>(i)] = (std::abs(di) > 1e-24) ? (1.0 / di) : 1.0;
  }

  std::vector<double> r(static_cast<std::size_t>(n), 0.0);
  std::vector<double> z(static_cast<std::size_t>(n), 0.0);
  std::vector<double> p(static_cast<std::size_t>(n), 0.0);
  std::vector<double> Ap(static_cast<std::size_t>(n), 0.0);

  A.matVec(x, Ap);
  for (int i = 0; i < n; ++i) {
    r[static_cast<std::size_t>(i)] = b[static_cast<std::size_t>(i)] - Ap[static_cast<std::size_t>(i)];
    z[static_cast<std::size_t>(i)] = inv_d[static_cast<std::size_t>(i)] * r[static_cast<std::size_t>(i)];
    p[static_cast<std::size_t>(i)] = z[static_cast<std::size_t>(i)];
  }

  double rz_old = dot(r, z);
  for (int iter = 0; iter < max_iters; ++iter) {
    const double r_norm = std::sqrt(std::max(0.0, dot(r, r)));
    out.relative_residual = r_norm / b_norm;
    out.iterations = iter;
    if (out.relative_residual <= rel_tol) {
      out.converged = true;
      return out;
    }

    A.matVec(p, Ap);
    const double pAp = dot(p, Ap);
    if (std::abs(pAp) < 1e-30) break;
    const double alpha = rz_old / pAp;

    for (int i = 0; i < n; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      x[idx] += alpha * p[idx];
      r[idx] -= alpha * Ap[idx];
      z[idx] = inv_d[idx] * r[idx];
    }

    const double rz_new = dot(r, z);
    if (std::abs(rz_old) < 1e-30) break;
    const double beta = rz_new / rz_old;
    for (int i = 0; i < n; ++i) {
      const std::size_t idx = static_cast<std::size_t>(i);
      p[idx] = z[idx] + beta * p[idx];
    }
    rz_old = rz_new;
  }

  const double r_final = std::sqrt(std::max(0.0, dot(r, r)));
  out.relative_residual = r_final / b_norm;
  out.iterations = max_iters;
  out.converged = (out.relative_residual <= rel_tol * 10.0);
  return out;
}

ImplicitFemPreset3D parseImplicitFemPreset3D(std::string_view preset_id) noexcept {
  if (preset_id == "cantilever" || preset_id == "cantilever_3d") return ImplicitFemPreset3D::CantileverBeam3D;
  if (preset_id == "gear_tooth" || preset_id == "diff_tooth") return ImplicitFemPreset3D::DifferentialGearTooth3D;
  if (preset_id == "l_bracket" || preset_id == "bracket") return ImplicitFemPreset3D::LBracket3D;
  if (preset_id == "custom_stl" || preset_id == "stl") return ImplicitFemPreset3D::CustomStlObjMesh;
  return ImplicitFemPreset3D::NotchedBeam3D;
}

namespace {

constexpr int kHexXi[8] = {-1, 1, 1, -1, -1, 1, 1, -1};
constexpr int kHexEt[8] = {-1, -1, 1, 1, -1, -1, 1, 1};
constexpr int kHexZe[8] = {-1, -1, -1, -1, 1, 1, 1, 1};

struct Tri3 {
  std::array<double, 3> a, b, c;
};

CsrMatrix buildCsrFromRows(int n, const std::vector<std::map<int, double>>& rows) {
  CsrMatrix mat{};
  mat.n = n;
  mat.row_ptr.resize(static_cast<std::size_t>(n + 1), 0);
  std::size_t nnz = 0;
  for (int i = 0; i < n; ++i) {
    nnz += rows[static_cast<std::size_t>(i)].size();
    mat.row_ptr[static_cast<std::size_t>(i + 1)] = static_cast<int>(nnz);
  }
  mat.col_idx.reserve(nnz);
  mat.values.reserve(nnz);
  for (int i = 0; i < n; ++i) {
    for (const auto& [col, val] : rows[static_cast<std::size_t>(i)]) {
      mat.col_idx.push_back(col);
      mat.values.push_back(val);
    }
  }
  return mat;
}

// Moller-Trumbore ray (+Z direction) vs triangle intersection for STL/OBJ voxelization
bool rayZHitsTriangle(double px, double py, const Tri3& t, double& out_z) noexcept {
  const double e1x = t.b[0] - t.a[0], e1y = t.b[1] - t.a[1], e1z = t.b[2] - t.a[2];
  const double e2x = t.c[0] - t.a[0], e2y = t.c[1] - t.a[1], e2z = t.c[2] - t.a[2];
  // Ray direction d = (0, 0, 1) -> h = d x e2 = (-e2y, e2x, 0)
  const double det = -e1x * e2y + e1y * e2x;
  if (std::abs(det) < 1e-14) return false;
  const double inv_det = 1.0 / det;
  const double sx = px - t.a[0];
  const double sy = py - t.a[1];
  const double u = (-sx * e2y + sy * e2x) * inv_det;
  if (u < 0.0 || u > 1.0) return false;
  const double v = (sx * e1y - sy * e1x) * inv_det;
  if (v < 0.0 || u + v > 1.0) return false;
  out_z = t.a[2] + u * e1z + v * e2z;
  return true;
}

}  // namespace

ImplicitFemPhaseField3DSolver::ImplicitFemPhaseField3DSolver(
    const MaterialSpec& mat,
    const ImplicitFem3DConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  cfg_.nx = std::clamp(cfg_.nx, 4, 24);
  cfg_.ny = std::clamp(cfg_.ny, 2, 16);
  cfg_.nz = std::clamp(cfg_.nz, 2, 14);
  cfg_.load_steps = std::clamp(cfg_.load_steps, 1, 20);
  cfg_.staggered_iters_per_step = std::clamp(cfg_.staggered_iters_per_step, 1, 8);

  const double E = std::max(1.0e7, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.05, 0.45);
  mu_pa_ = E / (2.0 * (1.0 + nu));
  lambda_pa_ = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  bulk_k_pa_ = lambda_pa_ + (2.0 / 3.0) * mu_pa_;
  gc_j_m2_ = std::max(5.0, mat_.fracture_energy_j_m2);

  std::vector<std::uint8_t> mask;
  buildPresetVoxelMask(mask);
  buildMeshFromVoxelMask(mask, cfg_.nx, cfg_.ny, cfg_.nz,
                         0.0, 0.0, 0.0, cfg_.domain_lx_m, cfg_.domain_ly_m, cfg_.domain_lz_m);
}

void ImplicitFemPhaseField3DSolver::buildPresetVoxelMask(std::vector<std::uint8_t>& mask) {
  const int nx = cfg_.nx, ny = cfg_.ny, nz = cfg_.nz;
  mask.assign(static_cast<std::size_t>(nx * ny * nz), 1u);
  auto idx = [&](int x, int y, int z) { return static_cast<std::size_t>((z * ny + y) * nx + x); };

  if (cfg_.preset == ImplicitFemPreset3D::NotchedBeam3D) {
    // Sharp top edge notch near x = 0.25 * nx to trigger classic mode-I phase-field crack!
    const int notch_x = std::max(1, nx / 4);
    const int notch_y0 = std::max(1, ny - std::max(1, ny / 3));
    for (int z = 0; z < nz; ++z) {
      for (int y = notch_y0; y < ny; ++y) {
        mask[idx(notch_x, y, z)] = 0u;
      }
    }
  } else if (cfg_.preset == ImplicitFemPreset3D::DifferentialGearTooth3D) {
    // Tapered involute gear tooth rising from solid rim base (x < 0.28*nx) toward tip
    for (int z = 0; z < nz; ++z) {
      for (int y = 0; y < ny; ++y) {
        for (int x = 0; x < nx; ++x) {
          const double fx = static_cast<double>(x) / static_cast<double>(std::max(1, nx - 1));
          const double fy = static_cast<double>(y) / static_cast<double>(std::max(1, ny - 1));
          // Taper top and bottom flanks past root fillet
          if (fx > 0.25) {
            const double half_w = 0.50 - 0.26 * (fx - 0.25) / 0.75;
            if (std::abs(fy - 0.5) > half_w) mask[idx(x, y, z)] = 0u;
          }
        }
      }
    }
  } else if (cfg_.preset == ImplicitFemPreset3D::LBracket3D) {
    // Classic L-bracket: remove upper-right quadrant creating a 90-deg re-entrant corner!
    const int cut_x = std::max(2, nx / 2);
    const int cut_y = std::max(2, ny / 2);
    for (int z = 0; z < nz; ++z) {
      for (int y = cut_y; y < ny; ++y) {
        for (int x = cut_x; x < nx; ++x) {
          mask[idx(x, y, z)] = 0u;
        }
      }
    }
  }
}

void ImplicitFemPhaseField3DSolver::buildMeshFromVoxelMask(
    const std::vector<std::uint8_t>& active_mask,
    int nx, int ny, int nz,
    double x0, double y0, double z0,
    double lx, double ly, double lz) {
  nodes_.clear();
  elems_.clear();
  loaded_nodes_.clear();

  hx_ = lx / static_cast<double>(std::max(1, nx));
  hy_ = ly / static_cast<double>(std::max(1, ny));
  hz_ = lz / static_cast<double>(std::max(1, nz));
  l0_m_ = (cfg_.phase_field_length_scale_m > 0.0)
      ? cfg_.phase_field_length_scale_m
      : (2.0 * std::max({hx_, hy_, hz_}));

  const int nxp = nx + 1, nyp = ny + 1, nzp = nz + 1;
  std::vector<int> grid_to_node(static_cast<std::size_t>(nxp * nyp * nzp), -1);
  auto gidx = [&](int ix, int iy, int iz) {
    return static_cast<std::size_t>((iz * nyp + iy) * nxp + ix);
  };
  auto getOrAddNode = [&](int ix, int iy, int iz) -> int {
    const std::size_t id = gidx(ix, iy, iz);
    if (grid_to_node[id] >= 0) return grid_to_node[id];
    ImplicitFemNode3D nd{};
    nd.x0 = x0 + static_cast<double>(ix) * hx_;
    nd.y0 = y0 + static_cast<double>(iy) * hy_;
    nd.z0 = z0 + static_cast<double>(iz) * hz_;
    const int nid = static_cast<int>(nodes_.size());
    nodes_.push_back(nd);
    grid_to_node[id] = nid;
    return nid;
  };

  int min_active_x = nx;
  int max_active_x = 0;
  for (int gz = 0; gz < nz; ++gz) {
    for (int gy = 0; gy < ny; ++gy) {
      for (int gx = 0; gx < nx; ++gx) {
        if (!active_mask[static_cast<std::size_t>((gz * ny + gy) * nx + gx)]) continue;
        min_active_x = std::min(min_active_x, gx);
        max_active_x = std::max(max_active_x, gx);
        FemHex8Element el{};
        el.gx = gx;
        el.gy = gy;
        el.gz = gz;
        el.nodes = {
            getOrAddNode(gx, gy, gz),
            getOrAddNode(gx + 1, gy, gz),
            getOrAddNode(gx + 1, gy + 1, gz),
            getOrAddNode(gx, gy + 1, gz),
            getOrAddNode(gx, gy, gz + 1),
            getOrAddNode(gx + 1, gy, gz + 1),
            getOrAddNode(gx + 1, gy + 1, gz + 1),
            getOrAddNode(gx, gy + 1, gz + 1),
        };
        elems_.push_back(el);
      }
    }
  }

  // Clamp minimum-X face (Dirichlet u = 0) and apply downward shear/bending load on maximum-X face
  const double clamp_x = x0 + (static_cast<double>(min_active_x) + 0.15) * hx_;
  const double load_x = x0 + (static_cast<double>(max_active_x) + 0.85) * hx_;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].x0 <= clamp_x) {
      nodes_[i].fixed_x = true;
      nodes_[i].fixed_y = true;
      nodes_[i].fixed_z = true;
    } else if (nodes_[i].x0 >= load_x) {
      loaded_nodes_.push_back(static_cast<int>(i));
    }
  }

  precomputeReferenceHex8Matrices();
}

void ImplicitFemPhaseField3DSolver::precomputeReferenceHex8Matrices() {
  ke_ref_.fill(0.0);
  l_pf_ref_.fill(0.0);
  m_pf_ref_.fill(0.0);
  rhs_pf_ref_.fill(0.0);

  // Isotropic 6x6 Voigt elasticity tensor D (xx, yy, zz, xy, yz, zx)
  const double lam = lambda_pa_;
  const double mu = mu_pa_;
  const double c11 = lam + 2.0 * mu;
  double D[6][6] = {};
  D[0][0] = D[1][1] = D[2][2] = c11;
  D[0][1] = D[0][2] = D[1][0] = D[1][2] = D[2][0] = D[2][1] = lam;
  D[3][3] = D[4][4] = D[5][5] = mu;

  const double detJ = 0.125 * hx_ * hy_ * hz_;
  const double inv_jx = 2.0 / hx_;
  const double inv_jy = 2.0 / hy_;
  const double inv_jz = 2.0 / hz_;

  // Centroid shape-function derivatives at (0, 0, 0)
  for (int a = 0; a < 8; ++a) {
    dndx_c_[static_cast<std::size_t>(a)] = 0.125 * kHexXi[a] * inv_jx;
    dndy_c_[static_cast<std::size_t>(a)] = 0.125 * kHexEt[a] * inv_jy;
    dndz_c_[static_cast<std::size_t>(a)] = 0.125 * kHexZe[a] * inv_jz;
  }

  // Exact 2x2x2 Gauss-Legendre quadrature points (+/- 1/sqrt(3))
  constexpr double gp[2] = {-0.57735026918962576, 0.57735026918962576};
  for (int iz = 0; iz < 2; ++iz) {
    for (int iy = 0; iy < 2; ++iy) {
      for (int ix = 0; ix < 2; ++ix) {
        const double xi = gp[ix], et = gp[iy], ze = gp[iz];
        double N[8], dNdx[8], dNdy[8], dNdz[8];
        for (int a = 0; a < 8; ++a) {
          const double ax = 1.0 + kHexXi[a] * xi;
          const double ay = 1.0 + kHexEt[a] * et;
          const double az = 1.0 + kHexZe[a] * ze;
          N[a] = 0.125 * ax * ay * az;
          dNdx[a] = 0.125 * kHexXi[a] * ay * az * inv_jx;
          dNdy[a] = 0.125 * ax * kHexEt[a] * az * inv_jy;
          dNdz[a] = 0.125 * ax * ay * kHexZe[a] * inv_jz;
        }

        // Assemble 6x24 strain-displacement matrix B
        double B[6][24] = {};
        for (int a = 0; a < 8; ++a) {
          const int c = a * 3;
          B[0][c + 0] = dNdx[a];
          B[1][c + 1] = dNdy[a];
          B[2][c + 2] = dNdz[a];
          B[3][c + 0] = dNdy[a]; B[3][c + 1] = dNdx[a];
          B[4][c + 1] = dNdz[a]; B[4][c + 2] = dNdy[a];
          B[5][c + 0] = dNdz[a]; B[5][c + 2] = dNdx[a];
        }

        // DB = D * B (6x24), then Ke += B^T * DB * detJ
        double DB[6][24] = {};
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 24; ++c) {
            double s = 0.0;
            for (int k = 0; k < 6; ++k) s += D[r][k] * B[k][c];
            DB[r][c] = s;
          }
        }
        for (int i = 0; i < 24; ++i) {
          for (int j = 0; j < 24; ++j) {
            double s = 0.0;
            for (int k = 0; k < 6; ++k) s += B[k][i] * DB[k][j];
            ke_ref_[static_cast<std::size_t>(i * 24 + j)] += s * detJ;
          }
        }

        // Scalar Phase-Field Laplacian L_pf, Mass M_pf, and RHS weight
        for (int a = 0; a < 8; ++a) {
          rhs_pf_ref_[static_cast<std::size_t>(a)] += N[a] * detJ;
          for (int b = 0; b < 8; ++b) {
            const double grad_dot = dNdx[a] * dNdx[b] + dNdy[a] * dNdy[b] + dNdz[a] * dNdz[b];
            l_pf_ref_[static_cast<std::size_t>(a * 8 + b)] += grad_dot * detJ;
            m_pf_ref_[static_cast<std::size_t>(a * 8 + b)] += N[a] * N[b] * detJ;
          }
        }
      }
    }
  }
}

bool ImplicitFemPhaseField3DSolver::loadCustomStlOrObj(std::string_view raw_mesh_data, int target_nx) {
  if (raw_mesh_data.size() < 24) return false;
  std::vector<Tri3> tris;

  // Detect Binary STL vs ASCII STL vs Wavefront OBJ
  bool parsed_binary_stl = false;
  if (raw_mesh_data.size() >= 84 && raw_mesh_data.substr(0, 5) != "solid") {
    std::uint32_t tri_count = 0;
    std::memcpy(&tri_count, raw_mesh_data.data() + 80, sizeof(std::uint32_t));
    if (tri_count > 0 && tri_count < 200000 &&
        raw_mesh_data.size() >= 84 + static_cast<std::size_t>(tri_count) * 50) {
      tris.reserve(tri_count);
      for (std::uint32_t t = 0; t < tri_count; ++t) {
        const char* p = raw_mesh_data.data() + 84 + static_cast<std::size_t>(t) * 50 + 12;
        float v[9];
        std::memcpy(v, p, sizeof(v));
        tris.push_back({{v[0], v[1], v[2]}, {v[3], v[4], v[5]}, {v[6], v[7], v[8]}});
      }
      parsed_binary_stl = true;
    }
  }

  if (!parsed_binary_stl) {
    std::istringstream iss{std::string(raw_mesh_data)};
    std::string line;
    std::vector<std::array<double, 3>> obj_verts;
    std::vector<std::array<double, 3>> stl_tri;
    while (std::getline(iss, line)) {
      std::istringstream ls(line);
      std::string tok;
      if (!(ls >> tok)) continue;
      if (tok == "v") {
        double x = 0, y = 0, z = 0;
        if (ls >> x >> y >> z) obj_verts.push_back({x, y, z});
      } else if (tok == "f") {
        std::vector<int> fidx;
        std::string vtok;
        while (ls >> vtok) {
          const auto slash = vtok.find('/');
          char* endp = nullptr;
          const long id = std::strtol(vtok.substr(0, slash).c_str(), &endp, 10);
          if (endp == nullptr || *endp != '\0' || id == 0) continue;
          const int resolved = (id > 0) ? static_cast<int>(id - 1) : (static_cast<int>(obj_verts.size()) + static_cast<int>(id));
          if (resolved >= 0 && resolved < static_cast<int>(obj_verts.size())) fidx.push_back(resolved);
        }
        for (std::size_t k = 1; k + 1 < fidx.size(); ++k) {
          tris.push_back({obj_verts[static_cast<std::size_t>(fidx[0])],
                          obj_verts[static_cast<std::size_t>(fidx[k])],
                          obj_verts[static_cast<std::size_t>(fidx[k + 1])]});
        }
      } else if (tok == "vertex") {
        double x = 0, y = 0, z = 0;
        if (ls >> x >> y >> z) {
          stl_tri.push_back({x, y, z});
          if (stl_tri.size() == 3) {
            tris.push_back({stl_tri[0], stl_tri[1], stl_tri[2]});
            stl_tri.clear();
          }
        }
      }
    }
  }

  if (tris.empty()) return false;

  // Compute bounding box & scale longest axis to 0.24 m physical CAD inspection scale
  double min_x = 1e30, min_y = 1e30, min_z = 1e30;
  double max_x = -1e30, max_y = -1e30, max_z = -1e30;
  for (const auto& t : tris) {
    for (const auto& v : {t.a, t.b, t.c}) {
      min_x = std::min(min_x, v[0]); max_x = std::max(max_x, v[0]);
      min_y = std::min(min_y, v[1]); max_y = std::max(max_y, v[1]);
      min_z = std::min(min_z, v[2]); max_z = std::max(max_z, v[2]);
    }
  }
  const double raw_lx = std::max(1e-6, max_x - min_x);
  const double raw_ly = std::max(1e-6, max_y - min_y);
  const double raw_lz = std::max(1e-6, max_z - min_z);
  const double raw_max = std::max({raw_lx, raw_ly, raw_lz});
  const double scale = 0.24 / raw_max;
  for (auto& t : tris) {
    for (auto* v : {&t.a, &t.b, &t.c}) {
      (*v)[0] = ((*v)[0] - min_x) * scale;
      (*v)[1] = ((*v)[1] - min_y) * scale;
      (*v)[2] = ((*v)[2] - min_z) * scale;
    }
  }

  const double lx = std::max(0.03, raw_lx * scale);
  const double ly = std::max(0.03, raw_ly * scale);
  const double lz = std::max(0.03, raw_lz * scale);
  const int nx = std::clamp(target_nx, 6, 18);
  const double h = lx / static_cast<double>(nx);
  const int ny = std::clamp(static_cast<int>(std::round(ly / h)), 3, 14);
  const int nz = std::clamp(static_cast<int>(std::round(lz / h)), 3, 12);

  std::vector<std::uint8_t> mask(static_cast<std::size_t>(nx * ny * nz), 0u);
  auto midx = [&](int ix, int iy, int iz) { return static_cast<std::size_t>((iz * ny + iy) * nx + ix); };

  // 1. Parity ray-cast interior fill along Z
  const double dx = lx / static_cast<double>(nx);
  const double dy = ly / static_cast<double>(ny);
  const double dz = lz / static_cast<double>(nz);
  std::vector<double> z_hits;
  for (int iy = 0; iy < ny; ++iy) {
    const double py = (static_cast<double>(iy) + 0.5) * dy;
    for (int ix = 0; ix < nx; ++ix) {
      const double px = (static_cast<double>(ix) + 0.5) * dx;
      z_hits.clear();
      for (const auto& t : tris) {
        double zh = 0.0;
        if (rayZHitsTriangle(px, py, t, zh)) z_hits.push_back(zh);
      }
      std::sort(z_hits.begin(), z_hits.end());
      for (int iz = 0; iz < nz; ++iz) {
        const double pz = (static_cast<double>(iz) + 0.5) * dz;
        std::size_t crossings = 0;
        for (double zh : z_hits) {
          if (zh > pz) ++crossings;
        }
        if ((crossings % 2) == 1) mask[midx(ix, iy, iz)] = 1u;
      }
    }
  }

  // 2. Surface rasterization guarantee so thin/open CAD shells still voxelize cleanly
  std::size_t active_count = 0;
  for (auto b : mask) active_count += b;
  if (active_count < 4) {
    for (const auto& t : tris) {
      for (const auto& v : {t.a, t.b, t.c}) {
        const int ix = std::clamp(static_cast<int>(v[0] / dx), 0, nx - 1);
        const int iy = std::clamp(static_cast<int>(v[1] / dy), 0, ny - 1);
        const int iz = std::clamp(static_cast<int>(v[2] / dz), 0, nz - 1);
        mask[midx(ix, iy, iz)] = 1u;
      }
    }
  }

  cfg_.preset = ImplicitFemPreset3D::CustomStlObjMesh;
  cfg_.nx = nx; cfg_.ny = ny; cfg_.nz = nz;
  cfg_.domain_lx_m = lx; cfg_.domain_ly_m = ly; cfg_.domain_lz_m = lz;
  use_custom_force_vec_ = false;
  buildMeshFromVoxelMask(mask, nx, ny, nz, 0.0, 0.0, 0.0, lx, ly, lz);
  return !elems_.empty();
}

bool ImplicitFemPhaseField3DSolver::loadFromAssemblyVoxels(
    const std::vector<std::uint8_t>& active_mask,
    const std::vector<double>& stiffness_scale_mask,
    int nx, int ny, int nz,
    double x0, double y0, double z0,
    double lx, double ly, double lz,
    const std::vector<std::array<double, 6>>& support_aabbs,
    const std::vector<std::array<double, 6>>& load_aabbs,
    const std::array<double, 3>& total_force_n) {
  if (nx < 2 || ny < 2 || nz < 2) return false;
  const std::size_t expected = static_cast<std::size_t>(nx * ny * nz);
  if (active_mask.size() != expected) return false;

  cfg_.preset = ImplicitFemPreset3D::CustomStlObjMesh;
  cfg_.nx = nx; cfg_.ny = ny; cfg_.nz = nz;
  cfg_.domain_lx_m = std::max(1e-3, lx);
  cfg_.domain_ly_m = std::max(1e-3, ly);
  cfg_.domain_lz_m = std::max(1e-3, lz);
  buildMeshFromVoxelMask(active_mask, nx, ny, nz, x0, y0, z0, cfg_.domain_lx_m, cfg_.domain_ly_m, cfg_.domain_lz_m);
  if (elems_.empty()) return false;

  // Assign per-element stiffness ratio E_part / E_ref from multi-material assembly
  if (stiffness_scale_mask.size() == expected) {
    for (auto& el : elems_) {
      const std::size_t vid = static_cast<std::size_t>((el.gz * ny + el.gy) * nx + el.gx);
      el.stiffness_scale = std::clamp(stiffness_scale_mask[vid], 0.02, 12.0);
    }
  }

  // Override default supports when custom assembly support boxes are provided
  if (!support_aabbs.empty()) {
    int custom_fixed = 0;
    for (auto& nd : nodes_) {
      nd.fixed_x = nd.fixed_y = nd.fixed_z = false;
      for (const auto& box : support_aabbs) {
        if (nd.x0 >= box[0] && nd.x0 <= box[3] &&
            nd.y0 >= box[1] && nd.y0 <= box[4] &&
            nd.z0 >= box[2] && nd.z0 <= box[5]) {
          nd.fixed_x = nd.fixed_y = nd.fixed_z = true;
          ++custom_fixed;
          break;
        }
      }
    }
    if (custom_fixed < 3) {
      // Fallback: anchor minimum-Y base layer so linear system stays strictly SPD
      double min_y = nodes_[0].y0;
      for (const auto& nd : nodes_) min_y = std::min(min_y, nd.y0);
      for (auto& nd : nodes_) {
        if (nd.y0 <= min_y + 0.25 * hy_) {
          nd.fixed_x = nd.fixed_y = nd.fixed_z = true;
        }
      }
    }
  }

  // Override loaded nodes when custom assembly load regions are provided
  if (!load_aabbs.empty()) {
    std::vector<int> custom_loaded;
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      const auto& nd = nodes_[i];
      if (nd.fixed_x && nd.fixed_y && nd.fixed_z) continue;
      for (const auto& box : load_aabbs) {
        if (nd.x0 >= box[0] && nd.x0 <= box[3] &&
            nd.y0 >= box[1] && nd.y0 <= box[4] &&
            nd.z0 >= box[2] && nd.z0 <= box[5]) {
          custom_loaded.push_back(static_cast<int>(i));
          break;
        }
      }
    }
    if (!custom_loaded.empty()) {
      loaded_nodes_ = std::move(custom_loaded);
    }
  }

  custom_force_n_ = total_force_n;
  use_custom_force_vec_ = true;
  cfg_.applied_load_n = std::sqrt(
      total_force_n[0] * total_force_n[0] +
      total_force_n[1] * total_force_n[1] +
      total_force_n[2] * total_force_n[2]);
  return true;
}

void ImplicitFemPhaseField3DSolver::assembleAndSolveElasticity(
    double load_factor,
    int& io_iters,
    double& out_res,
    bool& out_ok) {
  const int n_nodes = static_cast<int>(nodes_.size());
  const int ndof = n_nodes * 3;
  std::vector<std::map<int, double>> rows(static_cast<std::size_t>(ndof));
  std::vector<double> rhs(static_cast<std::size_t>(ndof), 0.0);

  // Assemble global degraded stiffness K(d) = sum_e scale_e * ((1 - d_e)^2 + k_res) * Ke_ref
  for (const auto& el : elems_) {
    const double one_minus_d = std::clamp(1.0 - el.phase_field_d, 0.0, 1.0);
    const double g_deg = el.stiffness_scale * (one_minus_d * one_minus_d + 1.0e-4);
    for (int a = 0; a < 8; ++a) {
      const int na = el.nodes[static_cast<std::size_t>(a)];
      for (int b = 0; b < 8; ++b) {
        const int nb = el.nodes[static_cast<std::size_t>(b)];
        for (int di = 0; di < 3; ++di) {
          const int gi = na * 3 + di;
          for (int dj = 0; dj < 3; ++dj) {
            const int gj = nb * 3 + dj;
            const double val = g_deg * ke_ref_[static_cast<std::size_t>((a * 3 + di) * 24 + (b * 3 + dj))];
            rows[static_cast<std::size_t>(gi)][gj] += val;
          }
        }
      }
    }
  }

  // Distribute applied force vector evenly across loaded face nodes
  if (!loaded_nodes_.empty()) {
    const double inv_n = 1.0 / static_cast<double>(loaded_nodes_.size());
    if (use_custom_force_vec_) {
      const double fx = custom_force_n_[0] * load_factor * inv_n;
      const double fy = custom_force_n_[1] * load_factor * inv_n;
      const double fz = custom_force_n_[2] * load_factor * inv_n;
      for (int nid : loaded_nodes_) {
        rhs[static_cast<std::size_t>(nid * 3 + 0)] += fx;
        rhs[static_cast<std::size_t>(nid * 3 + 1)] += fy;
        rhs[static_cast<std::size_t>(nid * 3 + 2)] += fz;
      }
    } else {
      const double f_per_node = -(cfg_.applied_load_n * load_factor) * inv_n;
      for (int nid : loaded_nodes_) {
        rhs[static_cast<std::size_t>(nid * 3 + 1)] += f_per_node;
      }
    }
  }

  // Symmetric Dirichlet boundary condition elimination (u_fixed = 0)
  std::vector<std::uint8_t> fixed_dof(static_cast<std::size_t>(ndof), 0u);
  for (int i = 0; i < n_nodes; ++i) {
    const auto& nd = nodes_[static_cast<std::size_t>(i)];
    if (nd.fixed_x) fixed_dof[static_cast<std::size_t>(i * 3 + 0)] = 1u;
    if (nd.fixed_y) fixed_dof[static_cast<std::size_t>(i * 3 + 1)] = 1u;
    if (nd.fixed_z) fixed_dof[static_cast<std::size_t>(i * 3 + 2)] = 1u;
  }
  for (int i = 0; i < ndof; ++i) {
    if (fixed_dof[static_cast<std::size_t>(i)]) {
      rows[static_cast<std::size_t>(i)].clear();
      rows[static_cast<std::size_t>(i)][i] = 1.0;
      rhs[static_cast<std::size_t>(i)] = 0.0;
    } else {
      for (auto it = rows[static_cast<std::size_t>(i)].begin(); it != rows[static_cast<std::size_t>(i)].end();) {
        if (fixed_dof[static_cast<std::size_t>(it->first)]) {
          it = rows[static_cast<std::size_t>(i)].erase(it);
        } else {
          ++it;
        }
      }
    }
  }

  const CsrMatrix K = buildCsrFromRows(ndof, rows);
  std::vector<double> u(static_cast<std::size_t>(ndof), 0.0);
  for (int i = 0; i < n_nodes; ++i) {
    u[static_cast<std::size_t>(i * 3 + 0)] = nodes_[static_cast<std::size_t>(i)].ux;
    u[static_cast<std::size_t>(i * 3 + 1)] = nodes_[static_cast<std::size_t>(i)].uy;
    u[static_cast<std::size_t>(i * 3 + 2)] = nodes_[static_cast<std::size_t>(i)].uz;
  }

  const auto pcg = solveCsrPcg(K, rhs, u, (cfg_.mode == SimulationMode::HighPrecision) ? 1200 : 600, 1.0e-7);
  io_iters += pcg.iterations;
  out_res = pcg.relative_residual;
  out_ok = pcg.converged;

  for (int i = 0; i < n_nodes; ++i) {
    nodes_[static_cast<std::size_t>(i)].ux = u[static_cast<std::size_t>(i * 3 + 0)];
    nodes_[static_cast<std::size_t>(i)].uy = u[static_cast<std::size_t>(i * 3 + 1)];
    nodes_[static_cast<std::size_t>(i)].uz = u[static_cast<std::size_t>(i * 3 + 2)];
  }
}

void ImplicitFemPhaseField3DSolver::updateElementStrainsAndHistory() {
  const double strength = std::max(1.0e6, mat_.ultimate_tensile_pa);
  for (auto& el : elems_) {
    double exx = 0.0, eyy = 0.0, ezz = 0.0;
    double gxy = 0.0, gyz = 0.0, gzx = 0.0;
    for (int a = 0; a < 8; ++a) {
      const auto& nd = nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])];
      const double dx = dndx_c_[static_cast<std::size_t>(a)];
      const double dy = dndy_c_[static_cast<std::size_t>(a)];
      const double dz = dndz_c_[static_cast<std::size_t>(a)];
      exx += dx * nd.ux;
      eyy += dy * nd.uy;
      ezz += dz * nd.uz;
      gxy += dy * nd.ux + dx * nd.uy;
      gyz += dz * nd.uy + dy * nd.uz;
      gzx += dz * nd.ux + dx * nd.uz;
    }

    const double tr = exx + eyy + ezz;
    const double tr_pos = std::max(0.0, tr);
    const double dxx = exx - tr / 3.0;
    const double dyy = eyy - tr / 3.0;
    const double dzz = ezz - tr / 3.0;
    const double exy = 0.5 * gxy, eyz = 0.5 * gyz, ezx = 0.5 * gzx;
    const double dev_norm2 = dxx * dxx + dyy * dyy + dzz * dzz + 2.0 * (exy * exy + eyz * eyz + ezx * ezx);

    // Amor-Miehe tension-compression volumetric/deviatoric strain energy split psi^+
    const double psi_plus = 0.5 * bulk_k_pa_ * tr_pos * tr_pos + mu_pa_ * dev_norm2;
    el.history_psi_plus_pa = std::max(el.history_psi_plus_pa, psi_plus);

    // Degraded Cauchy stress & von Mises equivalent stress
    const double one_minus_d = std::clamp(1.0 - el.phase_field_d, 0.0, 1.0);
    const double g_deg = one_minus_d * one_minus_d + 1.0e-4;
    const double sxx = g_deg * (lambda_pa_ * tr + 2.0 * mu_pa_ * exx);
    const double syy = g_deg * (lambda_pa_ * tr + 2.0 * mu_pa_ * eyy);
    const double szz = g_deg * (lambda_pa_ * tr + 2.0 * mu_pa_ * ezz);
    const double sxy = g_deg * mu_pa_ * gxy;
    const double syz = g_deg * mu_pa_ * gyz;
    const double szx = g_deg * mu_pa_ * gzx;

    const double vm2 = 0.5 * ((sxx - syy) * (sxx - syy) + (syy - szz) * (syy - szz) + (szz - sxx) * (szz - sxx)) +
                       3.0 * (sxy * sxy + syz * syz + szx * szx);
    el.von_mises_pa = std::sqrt(std::max(0.0, vm2));
    el.principal_max_pa = std::max({sxx, syy, szz}) + std::sqrt(sxy * sxy + syz * syz + szx * szx);
    el.safety_factor = (el.von_mises_pa > 1.0) ? (strength / el.von_mises_pa) : 100.0;
  }
}

void ImplicitFemPhaseField3DSolver::assembleAndSolvePhaseField(
    int& io_iters,
    double& out_res,
    bool& out_ok) {
  const int n_nodes = static_cast<int>(nodes_.size());
  std::vector<std::map<int, double>> rows(static_cast<std::size_t>(n_nodes));
  std::vector<double> rhs(static_cast<std::size_t>(n_nodes), 0.0);

  // Miehe AT2 variational phase-field PDE: (Gc/l0 + 2*H) * d - Gc*l0 * Laplacian(d) = 2*H
  const double c_mass_base = gc_j_m2_ / std::max(1e-5, l0_m_);
  const double c_diff = gc_j_m2_ * l0_m_;

  for (const auto& el : elems_) {
    const double two_h = 2.0 * el.history_psi_plus_pa;
    const double c_mass = c_mass_base + two_h;
    for (int a = 0; a < 8; ++a) {
      const int na = el.nodes[static_cast<std::size_t>(a)];
      rhs[static_cast<std::size_t>(na)] += two_h * rhs_pf_ref_[static_cast<std::size_t>(a)];
      for (int b = 0; b < 8; ++b) {
        const int nb = el.nodes[static_cast<std::size_t>(b)];
        const double val = c_mass * m_pf_ref_[static_cast<std::size_t>(a * 8 + b)] +
                           c_diff * l_pf_ref_[static_cast<std::size_t>(a * 8 + b)];
        rows[static_cast<std::size_t>(na)][nb] += val;
      }
    }
  }

  const CsrMatrix A_pf = buildCsrFromRows(n_nodes, rows);
  std::vector<double> d(static_cast<std::size_t>(n_nodes), 0.0);
  for (int i = 0; i < n_nodes; ++i) d[static_cast<std::size_t>(i)] = nodes_[static_cast<std::size_t>(i)].phase_field_d;

  const auto pcg = solveCsrPcg(A_pf, rhs, d, 350, 1.0e-7);
  io_iters += pcg.iterations;
  out_res = pcg.relative_residual;
  out_ok = pcg.converged;

  for (int i = 0; i < n_nodes; ++i) {
    nodes_[static_cast<std::size_t>(i)].phase_field_d = std::clamp(d[static_cast<std::size_t>(i)], 0.0, 1.0);
  }
  for (auto& el : elems_) {
    double sum_d = 0.0;
    for (int a = 0; a < 8; ++a) sum_d += nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])].phase_field_d;
    el.phase_field_d = std::clamp(0.125 * sum_d, 0.0, 1.0);
  }
}

ImplicitFem3DSummary ImplicitFemPhaseField3DSolver::solveIncremental(double load_scale) {
  // Reset solution state for clean incremental load ramping
  for (auto& nd : nodes_) {
    nd.ux = nd.uy = nd.uz = 0.0;
    nd.phase_field_d = 0.0;
  }
  for (auto& el : elems_) {
    el.history_psi_plus_pa = 0.0;
    el.phase_field_d = 0.0;
    el.von_mises_pa = 0.0;
    el.safety_factor = 100.0;
  }

  ImplicitFem3DSummary sum{};
  sum.node_count = nodes_.size();
  sum.element_count = elems_.size();
  if (elems_.empty()) return sum;

  const int steps = cfg_.enable_phase_field ? cfg_.load_steps : 1;
  const int stag_iters = cfg_.enable_phase_field ? cfg_.staggered_iters_per_step : 1;
  bool all_ok = true;

  for (int s = 1; s <= steps; ++s) {
    const double lf = load_scale * (static_cast<double>(s) / static_cast<double>(steps));
    for (int k = 0; k < stag_iters; ++k) {
      bool ok_e = false;
      assembleAndSolveElasticity(lf, sum.total_pcg_iters, sum.last_elastic_residual, ok_e);
      all_ok = all_ok && ok_e;
      updateElementStrainsAndHistory();
      if (cfg_.enable_phase_field) {
        bool ok_p = false;
        assembleAndSolvePhaseField(sum.total_pcg_iters, sum.last_phase_field_residual, ok_p);
        all_ok = all_ok && ok_p;
      }
    }
  }
  updateElementStrainsAndHistory();

  for (const auto& nd : nodes_) {
    const double umag = std::sqrt(nd.ux * nd.ux + nd.uy * nd.uy + nd.uz * nd.uz) * 1000.0;
    sum.max_displacement_mm = std::max(sum.max_displacement_mm, umag);
    sum.max_phase_field_d = std::max(sum.max_phase_field_d, nd.phase_field_d);
  }
  for (const auto& el : elems_) {
    sum.max_von_mises_mpa = std::max(sum.max_von_mises_mpa, el.von_mises_pa * 1e-6);
    sum.min_safety_factor = std::min(sum.min_safety_factor, el.safety_factor);
    if (el.phase_field_d >= 0.5) ++sum.cracked_elements;
  }
  sum.converged = all_ok;
  last_summary_ = sum;
  return sum;
}

std::size_t ImplicitFemPhaseField3DSolver::packElementsForRender(
    float* out_buf,
    std::size_t max_elems,
    double disp_exag) const noexcept {
  if (out_buf == nullptr || max_elems == 0) return 0;
  const std::size_t count = std::min(max_elems, elems_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& el = elems_[i];
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (int a = 0; a < 8; ++a) {
      const auto& nd = nodes_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])];
      cx += nd.x0 + nd.ux * disp_exag;
      cy += nd.y0 + nd.uy * disp_exag;
      cz += nd.z0 + nd.uz * disp_exag;
    }
    const std::size_t o = i * 8;
    out_buf[o + 0] = static_cast<float>(0.125 * cx);
    out_buf[o + 1] = static_cast<float>(0.125 * cy);
    out_buf[o + 2] = static_cast<float>(0.125 * cz);
    out_buf[o + 3] = static_cast<float>(hx_);
    out_buf[o + 4] = static_cast<float>(hy_);
    out_buf[o + 5] = static_cast<float>(hz_);
    out_buf[o + 6] = static_cast<float>(el.von_mises_pa * 1e-6);
    out_buf[o + 7] = static_cast<float>(el.phase_field_d);
  }
  return count;
}

}  // namespace ms
