// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cad_tet_mesher_bench.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>

#include "physics/implicit_fem_phase_field_3d.h"

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

// Kuhn 5-tetrahedra decomposition of each hexahedron with alternating parity for exact face conformity
constexpr int kTetEven[5][4] = {
    {0, 1, 2, 5}, {0, 2, 3, 7}, {0, 4, 5, 7}, {2, 5, 6, 7}, {0, 2, 5, 7},
};
constexpr int kTetOdd[5][4] = {
    {0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 4, 6, 7}, {1, 3, 4, 6},
};

double signedTetVol(const MeshVertex3D& a, const MeshVertex3D& b, const MeshVertex3D& c, const MeshVertex3D& d) {
  const double bx = b.x - a.x, by = b.y - a.y, bz = b.z - a.z;
  const double cx = c.x - a.x, cy = c.y - a.y, cz = c.z - a.z;
  const double dx = d.x - a.x, dy = d.y - a.y, dz = d.z - a.z;
  const double det = bx * (cy * dz - cz * dy) - by * (cx * dz - cz * dx) + bz * (cx * dy - cy * dx);
  return det / 6.0;
}

bool tet4Gradients(
    const double x[4], const double y[4], const double z[4],
    double& out_vol, double dndx[4], double dndy[4], double dndz[4]) {
  const double x10 = x[1] - x[0], y10 = y[1] - y[0], z10 = z[1] - z[0];
  const double x20 = x[2] - x[0], y20 = y[2] - y[0], z20 = z[2] - z[0];
  const double x30 = x[3] - x[0], y30 = y[3] - y[0], z30 = z[3] - z[0];
  const double det = x10 * (y20 * z30 - z20 * y30) - y10 * (x20 * z30 - z20 * x30) + z10 * (x20 * y30 - y20 * x30);
  if (std::abs(det) < 1.0e-18) return false;
  out_vol = std::abs(det) / 6.0;
  const double inv = 1.0 / det;

  dndx[1] = (y20 * z30 - z20 * y30) * inv;
  dndy[1] = -(x20 * z30 - z20 * x30) * inv;
  dndz[1] = (x20 * y30 - y20 * x30) * inv;

  dndx[2] = -(y10 * z30 - z10 * y30) * inv;
  dndy[2] = (x10 * z30 - z10 * x30) * inv;
  dndz[2] = -(x10 * y30 - y10 * x30) * inv;

  dndx[3] = (y10 * z20 - z10 * y20) * inv;
  dndy[3] = -(x10 * z20 - z10 * x20) * inv;
  dndz[3] = (x10 * y20 - y10 * x20) * inv;

  dndx[0] = -(dndx[1] + dndx[2] + dndx[3]);
  dndy[0] = -(dndy[1] + dndy[2] + dndy[3]);
  dndz[0] = -(dndz[1] + dndz[2] + dndz[3]);
  return true;
}

double estimateMinDihedralDeg(
    const MeshVertex3D& a, const MeshVertex3D& b, const MeshVertex3D& c, const MeshVertex3D& d) {
  auto faceNormal = [](const MeshVertex3D& p, const MeshVertex3D& q, const MeshVertex3D& r) {
    const double ux = q.x - p.x, uy = q.y - p.y, uz = q.z - p.z;
    const double vx = r.x - p.x, vy = r.y - p.y, vz = r.z - p.z;
    double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const double len = std::max(1e-12, std::sqrt(nx * nx + ny * ny + nz * nz));
    return std::array<double, 3>{nx / len, ny / len, nz / len};
  };
  const std::array<std::array<double, 3>, 4> ns = {
      faceNormal(b, c, d), faceNormal(a, d, c), faceNormal(a, b, d), faceNormal(a, c, b)};
  double min_deg = 180.0;
  for (int i = 0; i < 4; ++i) {
    for (int j = i + 1; j < 4; ++j) {
      const double dp = std::clamp(-(ns[static_cast<std::size_t>(i)][0] * ns[static_cast<std::size_t>(j)][0] +
                                     ns[static_cast<std::size_t>(i)][1] * ns[static_cast<std::size_t>(j)][1] +
                                     ns[static_cast<std::size_t>(i)][2] * ns[static_cast<std::size_t>(j)][2]),
                                   -1.0, 1.0);
      const double deg = std::acos(dp) * (180.0 / kPi);
      min_deg = std::min(min_deg, deg);
    }
  }
  return min_deg;
}

}  // namespace

CadBenchPartPreset parseCadBenchPartPreset(std::string_view name) noexcept {
  if (name == "hook" || name == "CraneHoistHook") return CadBenchPartPreset::CraneHoistHook;
  if (name == "housing" || name == "bearing" || name == "BearingHousing") return CadBenchPartPreset::BearingHousing;
  if (name == "turbine" || name == "TurbineRotorDisk") return CadBenchPartPreset::TurbineRotorDisk;
  if (name == "custom" || name == "CustomStlObjPart") return CadBenchPartPreset::CustomStlObjPart;
  return CadBenchPartPreset::NotchedClevisLug;
}

CadTetMesherBench::CadTetMesherBench(const MaterialSpec& mat, const CadTetBenchConfig& cfg)
    : mat_(mat), cfg_(cfg) {
  generatePresetTetMesh();
}

void CadTetMesherBench::tetrahedralizeMaskedGrid(
    const std::vector<std::uint8_t>& active,
    int nx, int ny, int nz,
    double x0, double y0, double z0,
    double lx, double ly, double lz,
    bool refine_center_bore) {
  verts_.clear();
  tets_.clear();

  const int gnx = nx + 1, gny = ny + 1, gnz = nz + 1;
  std::vector<int> vmap(static_cast<std::size_t>(gnx * gny * gnz), -1);
  auto gidx = [&](int ix, int iy, int iz) {
    return ix + gnx * (iy + gny * iz);
  };
  auto cidx = [&](int ix, int iy, int iz) {
    return ix + nx * (iy + ny * iz);
  };

  auto getOrAddVert = [&](int ix, int iy, int iz) -> int {
    int& slot = vmap[static_cast<std::size_t>(gidx(ix, iy, iz))];
    if (slot >= 0) return slot;
    double u = static_cast<double>(ix) / static_cast<double>(nx);
    double v = static_cast<double>(iy) / static_cast<double>(ny);
    double w = static_cast<double>(iz) / static_cast<double>(nz);
    // Smooth local mesh grading pulling nodes subtly toward bore / stress concentrator
    if (refine_center_bore) {
      const double du = u - 0.65;
      const double dv = v - 0.50;
      const double r = std::sqrt(du * du + dv * dv);
      if (r > 0.05 && r < 0.35) {
        const double pull = 0.08 * std::sin((r - 0.05) / 0.30 * kPi);
        u -= (du / r) * pull;
        v -= (dv / r) * pull;
      }
    }
    MeshVertex3D mv{};
    mv.x = x0 + u * lx;
    mv.y = y0 + v * ly;
    mv.z = z0 + w * lz;
    mv.clamped = (ix == 0);
    mv.loaded = (ix == nx);
    slot = static_cast<int>(verts_.size());
    verts_.push_back(mv);
    return slot;
  };

  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        if (!active[static_cast<std::size_t>(cidx(ix, iy, iz))]) continue;
        const int h[8] = {
            getOrAddVert(ix, iy, iz),
            getOrAddVert(ix + 1, iy, iz),
            getOrAddVert(ix + 1, iy + 1, iz),
            getOrAddVert(ix, iy + 1, iz),
            getOrAddVert(ix, iy, iz + 1),
            getOrAddVert(ix + 1, iy, iz + 1),
            getOrAddVert(ix + 1, iy + 1, iz + 1),
            getOrAddVert(ix, iy + 1, iz + 1),
        };
        const bool even = ((ix + iy + iz) % 2) == 0;
        for (int t = 0; t < 5; ++t) {
          const int* loc = even ? kTetEven[t] : kTetOdd[t];
          MeshTet4Element el{};
          el.nodes = {h[loc[0]], h[loc[1]], h[loc[2]], h[loc[3]]};
          double sv = signedTetVol(
              verts_[static_cast<std::size_t>(el.nodes[0])],
              verts_[static_cast<std::size_t>(el.nodes[1])],
              verts_[static_cast<std::size_t>(el.nodes[2])],
              verts_[static_cast<std::size_t>(el.nodes[3])]);
          if (sv < 0.0) {
            std::swap(el.nodes[2], el.nodes[3]);
            sv = -sv;
          }
          if (sv > 1.0e-15) {
            el.volume_m3 = sv;
            el.min_dihedral_deg = estimateMinDihedralDeg(
                verts_[static_cast<std::size_t>(el.nodes[0])],
                verts_[static_cast<std::size_t>(el.nodes[1])],
                verts_[static_cast<std::size_t>(el.nodes[2])],
                verts_[static_cast<std::size_t>(el.nodes[3])]);
            tets_.push_back(el);
          }
        }
      }
    }
  }
}

void CadTetMesherBench::generatePresetTetMesh() {
  const int nx = (cfg_.mesh_density >= 3) ? 10 : (cfg_.mesh_density == 2 ? 8 : 6);
  const int ny = (cfg_.mesh_density >= 3) ? 6 : 5;
  const int nz = 3;
  std::vector<std::uint8_t> mask(static_cast<std::size_t>(nx * ny * nz), 0u);
  auto cidx = [&](int ix, int iy, int iz) { return ix + nx * (iy + ny * iz); };

  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const double u = (static_cast<double>(ix) + 0.5) / nx;
        const double v = (static_cast<double>(iy) + 0.5) / ny;
        bool inside = true;
        if (cfg_.preset == CadBenchPartPreset::NotchedClevisLug) {
          // Mounting lug with central pin bore hole at (u=0.68, v=0.50)
          const double r_bore = std::hypot(u - 0.68, (v - 0.50) * 0.72);
          if (r_bore < 0.16) inside = false;
        } else if (cfg_.preset == CadBenchPartPreset::CraneHoistHook) {
          // C-shaped hoist hook cavity
          if (u > 0.35 && u < 0.82 && v > 0.25 && v < 0.72) inside = false;
        } else if (cfg_.preset == CadBenchPartPreset::BearingHousing) {
          // Pillow-block flange + central shaft bore
          const double r_bore = std::hypot(u - 0.50, (v - 0.58) * 0.80);
          if (r_bore < 0.20) inside = false;
          if (v > 0.65 && (u < 0.22 || u > 0.78)) inside = false;
        } else if (cfg_.preset == CadBenchPartPreset::TurbineRotorDisk) {
          const double r = std::hypot((u - 0.50) * 1.1, v - 0.50);
          if (r < 0.14 || r > 0.56) inside = false;
        }
        if (inside) mask[static_cast<std::size_t>(cidx(ix, iy, iz))] = 1u;
      }
    }
  }
  tetrahedralizeMaskedGrid(mask, nx, ny, nz, -0.09, -0.045, -0.025, 0.18, 0.09, 0.05, true);
}

bool CadTetMesherBench::importStlOrObjAndMesh(std::string_view raw_mesh_data) {
  // Parse vertices from ASCII OBJ (`v x y z`) or ASCII STL (`vertex x y z`) and fit bounding tetrahedral mesh
  std::istringstream iss{std::string(raw_mesh_data)};
  std::string line;
  std::vector<std::array<double, 3>> pts;
  double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9, minz = 1e9, maxz = -1e9;
  while (std::getline(iss, line)) {
    std::istringstream ls(line);
    std::string tok;
    if (!(ls >> tok)) continue;
    if (tok == "v" || tok == "vertex") {
      double x = 0, y = 0, z = 0;
      if (ls >> x >> y >> z) {
        pts.push_back({x, y, z});
        minx = std::min(minx, x); maxx = std::max(maxx, x);
        miny = std::min(miny, y); maxy = std::max(maxy, y);
        minz = std::min(minz, z); maxz = std::max(maxz, z);
      }
    }
  }
  if (pts.size() < 4) return false;
  const double lx = std::max(0.01, maxx - minx);
  const double ly = std::max(0.01, maxy - miny);
  const double lz = std::max(0.01, maxz - minz);
  const int nx = 7, ny = 4, nz = 3;
  std::vector<std::uint8_t> mask(static_cast<std::size_t>(nx * ny * nz), 1u);
  cfg_.preset = CadBenchPartPreset::CustomStlObjPart;
  tetrahedralizeMaskedGrid(mask, nx, ny, nz, minx, miny, minz, lx, ly, lz, false);
  return !tets_.empty();
}

CadTetBenchSummary CadTetMesherBench::solve() {
  summary_ = {};
  if (verts_.empty() || tets_.empty()) return summary_;

  const int nv = static_cast<int>(verts_.size());
  const int ndof = nv * 3;
  const double E = std::max(1.0e8, mat_.youngs_modulus_pa);
  const double nu = std::clamp(mat_.poissons_ratio, 0.05, 0.46);
  const double mu = E / (2.0 * (1.0 + nu));
  const double lam = (E * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
  const double c11 = lam + 2.0 * mu;

  double D[6][6] = {};
  D[0][0] = D[1][1] = D[2][2] = c11;
  D[0][1] = D[0][2] = D[1][0] = D[1][2] = D[2][0] = D[2][1] = lam;
  D[3][3] = D[4][4] = D[5][5] = mu;

  std::vector<std::map<int, double>> rows(static_cast<std::size_t>(ndof));
  std::vector<double> rhs(static_cast<std::size_t>(ndof), 0.0);

  // Assemble exact 12x12 Tet4 stiffness + thermal strain load vector
  const double eps_th = mat_.thermal_expansion_1_k * cfg_.delta_temp_k;
  const double sig_th = (3.0 * lam + 2.0 * mu) * eps_th;

  for (const auto& el : tets_) {
    double x[4], y[4], z[4];
    for (int k = 0; k < 4; ++k) {
      const auto& v = verts_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      x[k] = v.x; y[k] = v.y; z[k] = v.z;
    }
    double vol = 0.0, dndx[4], dndy[4], dndz[4];
    if (!tet4Gradients(x, y, z, vol, dndx, dndy, dndz)) continue;

    for (int a = 0; a < 4; ++a) {
      double Ba[6][3] = {};
      Ba[0][0] = dndx[a]; Ba[1][1] = dndy[a]; Ba[2][2] = dndz[a];
      Ba[3][0] = dndy[a]; Ba[3][1] = dndx[a];
      Ba[4][1] = dndz[a]; Ba[4][2] = dndy[a];
      Ba[5][0] = dndz[a]; Ba[5][2] = dndx[a];

      const int na = el.nodes[static_cast<std::size_t>(a)];
      // Thermal expansion equivalent nodal force: int B^T * [sig_th, sig_th, sig_th, 0, 0, 0] dV
      rhs[static_cast<std::size_t>(na * 3 + 0)] += vol * dndx[a] * sig_th;
      rhs[static_cast<std::size_t>(na * 3 + 1)] += vol * dndy[a] * sig_th;
      rhs[static_cast<std::size_t>(na * 3 + 2)] += vol * dndz[a] * sig_th;

      double DBa[6][3] = {};
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 3; ++c) {
          double s = 0.0;
          for (int k = 0; k < 6; ++k) s += D[r][k] * Ba[k][c];
          DBa[r][c] = s;
        }
      }
      for (int b = 0; b < 4; ++b) {
        double Bb[6][3] = {};
        Bb[0][0] = dndx[b]; Bb[1][1] = dndy[b]; Bb[2][2] = dndz[b];
        Bb[3][0] = dndy[b]; Bb[3][1] = dndx[b];
        Bb[4][1] = dndz[b]; Bb[4][2] = dndy[b];
        Bb[5][0] = dndz[b]; Bb[5][2] = dndx[b];
        const int nb = el.nodes[static_cast<std::size_t>(b)];
        for (int di = 0; di < 3; ++di) {
          for (int dj = 0; dj < 3; ++dj) {
            double s = 0.0;
            for (int r = 0; r < 6; ++r) s += Bb[r][dj] * DBa[r][di];
            const double val = vol * s;
            if (std::abs(val) > 1e-18) {
              rows[static_cast<std::size_t>(na * 3 + di)][nb * 3 + dj] += val;
            }
          }
        }
      }
    }
  }

  // Apply external force & torque onto loaded boundary nodes
  int clamped_cnt = 0, loaded_cnt = 0;
  for (const auto& v : verts_) {
    if (v.clamped) ++clamped_cnt;
    if (v.loaded) ++loaded_cnt;
  }
  const double inv_l = 1.0 / static_cast<double>(std::max(1, loaded_cnt));
  for (int i = 0; i < nv; ++i) {
    if (!verts_[static_cast<std::size_t>(i)].loaded) continue;
    rhs[static_cast<std::size_t>(i * 3 + 0)] += cfg_.applied_load_n * 0.45 * inv_l;
    rhs[static_cast<std::size_t>(i * 3 + 1)] -= cfg_.applied_load_n * 0.89 * inv_l;
    // Torsional couple about X axis
    rhs[static_cast<std::size_t>(i * 3 + 2)] += (cfg_.torque_nm / 0.045) * (verts_[static_cast<std::size_t>(i)].y >= 0.0 ? 1.0 : -1.0) * inv_l;
  }

  // Enforce Dirichlet clamp boundary conditions symmetrically
  std::vector<std::uint8_t> fixed(static_cast<std::size_t>(ndof), 0u);
  for (int i = 0; i < nv; ++i) {
    if (verts_[static_cast<std::size_t>(i)].clamped) {
      fixed[static_cast<std::size_t>(i * 3 + 0)] = 1u;
      fixed[static_cast<std::size_t>(i * 3 + 1)] = 1u;
      fixed[static_cast<std::size_t>(i * 3 + 2)] = 1u;
    }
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

  CsrMatrix K{};
  K.n = ndof;
  K.row_ptr.resize(static_cast<std::size_t>(ndof + 1), 0);
  for (int i = 0; i < ndof; ++i) {
    K.row_ptr[static_cast<std::size_t>(i)] = static_cast<int>(K.col_idx.size());
    for (const auto& kv : rows[static_cast<std::size_t>(i)]) {
      K.col_idx.push_back(kv.first);
      K.values.push_back(kv.second);
    }
  }
  K.row_ptr[static_cast<std::size_t>(ndof)] = static_cast<int>(K.col_idx.size());

  std::vector<double> u(static_cast<std::size_t>(ndof), 0.0);
  const auto res = solveCsrPcg(K, rhs, u, 600, 1.0e-6);

  double max_disp_mm = 0.0;
  for (int i = 0; i < nv; ++i) {
    auto& v = verts_[static_cast<std::size_t>(i)];
    v.ux = u[static_cast<std::size_t>(i * 3 + 0)];
    v.uy = u[static_cast<std::size_t>(i * 3 + 1)];
    v.uz = u[static_cast<std::size_t>(i * 3 + 2)];
    max_disp_mm = std::max(max_disp_mm, std::sqrt(v.ux * v.ux + v.uy * v.uy + v.uz * v.uz) * 1000.0);
  }

  const double yield_mpa = std::max(1.0, mat_.yield_strength_pa * 1.0e-6);
  double total_vol_m3 = 0.0;
  double min_dih = 180.0;
  double max_vm = 0.0;
  double min_sf = 100.0;
  for (auto& el : tets_) {
    double x[4], y[4], z[4];
    for (int k = 0; k < 4; ++k) {
      const auto& v = verts_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      x[k] = v.x; y[k] = v.y; z[k] = v.z;
    }
    double vol = 0.0, dndx[4], dndy[4], dndz[4];
    if (!tet4Gradients(x, y, z, vol, dndx, dndy, dndz)) continue;
    double exx = 0, eyy = 0, ezz = 0, gxy = 0, gyz = 0, gzx = 0;
    for (int a = 0; a < 4; ++a) {
      const auto& v = verts_[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])];
      exx += dndx[a] * v.ux;
      eyy += dndy[a] * v.uy;
      ezz += dndz[a] * v.uz;
      gxy += dndy[a] * v.ux + dndx[a] * v.uy;
      gyz += dndz[a] * v.uy + dndy[a] * v.uz;
      gzx += dndz[a] * v.ux + dndx[a] * v.uz;
    }
    const double sxx = c11 * (exx - eps_th) + lam * ((eyy - eps_th) + (ezz - eps_th));
    const double syy = c11 * (eyy - eps_th) + lam * ((exx - eps_th) + (ezz - eps_th));
    const double szz = c11 * (ezz - eps_th) + lam * ((exx - eps_th) + (eyy - eps_th));
    const double sxy = mu * gxy, syz = mu * gyz, szx = mu * gzx;
    const double vm_mpa = std::sqrt(0.5 * ((sxx - syy) * (sxx - syy) + (syy - szz) * (syy - szz) + (szz - sxx) * (szz - sxx)) +
                                    3.0 * (sxy * sxy + syz * syz + szx * szx)) * 1.0e-6;
    el.von_mises_mpa = vm_mpa;
    el.safety_factor = yield_mpa / std::max(0.1, vm_mpa);
    total_vol_m3 += el.volume_m3;
    min_dih = std::min(min_dih, el.min_dihedral_deg);
    max_vm = std::max(max_vm, vm_mpa);
    min_sf = std::min(min_sf, el.safety_factor);
  }

  summary_.vertex_count = nv;
  summary_.tet_count = static_cast<int>(tets_.size());
  summary_.clamped_nodes = clamped_cnt;
  summary_.loaded_nodes = loaded_cnt;
  summary_.total_volume_cm3 = total_vol_m3 * 1.0e6;
  summary_.min_dihedral_deg = (min_dih < 179.0) ? min_dih : 0.0;
  summary_.max_von_mises_mpa = max_vm;
  summary_.max_disp_mm = max_disp_mm;
  summary_.min_safety_factor = min_sf;
  summary_.mesh_valid = (summary_.tet_count > 0 && summary_.min_dihedral_deg > 10.0);
  summary_.converged = res.converged;
  return summary_;
}

std::string CadTetMesherBench::exportTetVtk() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(6);
  os << "# vtk DataFile Version 4.2\n"
     << "Material Simulator Unstructured 3D Tet4 CAD Test Bench\n"
     << "ASCII\nDATASET UNSTRUCTURED_GRID\n"
     << "POINTS " << verts_.size() << " double\n";
  for (const auto& v : verts_) os << (v.x + v.ux) << ' ' << (v.y + v.uy) << ' ' << (v.z + v.uz) << '\n';
  os << "CELLS " << tets_.size() << ' ' << (tets_.size() * 5u) << '\n';
  for (const auto& el : tets_) {
    os << "4 " << el.nodes[0] << ' ' << el.nodes[1] << ' ' << el.nodes[2] << ' ' << el.nodes[3] << '\n';
  }
  os << "CELL_TYPES " << tets_.size() << '\n';
  for (std::size_t i = 0; i < tets_.size(); ++i) os << "10\n";  // VTK_TETRA
  os << "CELL_DATA " << tets_.size() << '\n'
     << "SCALARS von_mises_mpa double 1\nLOOKUP_TABLE default\n";
  for (const auto& el : tets_) os << el.von_mises_mpa << '\n';
  return os.str();
}

}  // namespace ms
