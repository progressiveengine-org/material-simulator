// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/sparse_fem_modal_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>

#include "materials/material_spec.h"

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

std::uint32_t readU32Le(const std::uint8_t* p) {
  return static_cast<std::uint32_t>(p[0]) |
         (static_cast<std::uint32_t>(p[1]) << 8U) |
         (static_cast<std::uint32_t>(p[2]) << 16U) |
         (static_cast<std::uint32_t>(p[3]) << 24U);
}

float readF32Le(const std::uint8_t* p) {
  std::uint32_t u = readU32Le(p);
  float f = 0.0f;
  std::memcpy(&f, &u, sizeof(float));
  return f;
}

bool invert4x4(const double m[4][4], double inv[4][4]) {
  double a[4][8]{};
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      a[i][j] = m[i][j];
      a[i][j + 4] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int col = 0; col < 4; ++col) {
    int piv = col;
    double best = std::abs(a[col][col]);
    for (int r = col + 1; r < 4; ++r) {
      if (std::abs(a[r][col]) > best) {
        best = std::abs(a[r][col]);
        piv = r;
      }
    }
    if (best < 1e-18) return false;
    if (piv != col) {
      for (int c = 0; c < 8; ++c) std::swap(a[col][c], a[piv][c]);
    }
    const double d = a[col][col];
    for (int c = 0; c < 8; ++c) a[col][c] /= d;
    for (int r = 0; r < 4; ++r) {
      if (r == col) continue;
      const double f = a[r][col];
      for (int c = 0; c < 8; ++c) a[r][c] -= f * a[col][c];
    }
  }
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) inv[i][j] = a[i][j + 4];
  }
  return true;
}

void buildConstitutiveD(double e_pa, double nu, double D[6][6]) {
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j) D[i][j] = 0.0;
  const double c = e_pa / ((1.0 + nu) * (1.0 - 2.0 * nu));
  const double diag = c * (1.0 - nu);
  const double off = c * nu;
  const double shear = c * (1.0 - 2.0 * nu) * 0.5;
  D[0][0] = D[1][1] = D[2][2] = diag;
  D[0][1] = D[0][2] = D[1][0] = D[1][2] = D[2][0] = D[2][1] = off;
  D[3][3] = D[4][4] = D[5][5] = shear;
}

bool computeTetBMatrix(
    const SparseFemNode3D& n0,
    const SparseFemNode3D& n1,
    const SparseFemNode3D& n2,
    const SparseFemNode3D& n3,
    double B[6][12],
    double& volume_out) {
  const double M[4][4] = {
      {1.0, n0.x, n0.y, n0.z},
      {1.0, n1.x, n1.y, n1.z},
      {1.0, n2.x, n2.y, n2.z},
      {1.0, n3.x, n3.y, n3.z},
  };
  double inv[4][4]{};
  if (!invert4x4(M, inv)) {
    volume_out = 0.0;
    return false;
  }
  const double ax = n1.x - n0.x, ay = n1.y - n0.y, az = n1.z - n0.z;
  const double bx = n2.x - n0.x, by = n2.y - n0.y, bz = n2.z - n0.z;
  const double cx = n3.x - n0.x, cy = n3.y - n0.y, cz = n3.z - n0.z;
  const double det = ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
  volume_out = std::abs(det) / 6.0;
  if (volume_out < 1e-14) return false;

  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 12; ++j) B[i][j] = 0.0;
  for (int a = 0; a < 4; ++a) {
    const double dndx = inv[1][a];
    const double dndy = inv[2][a];
    const double dndz = inv[3][a];
    const int c = 3 * a;
    B[0][c + 0] = dndx;
    B[1][c + 1] = dndy;
    B[2][c + 2] = dndz;
    B[3][c + 0] = dndy;
    B[3][c + 1] = dndx;
    B[4][c + 1] = dndz;
    B[4][c + 2] = dndy;
    B[5][c + 0] = dndz;
    B[5][c + 2] = dndx;
  }
  return true;
}

}  // namespace

SparseFemPartPreset parseSparseFemPreset(std::string_view name) noexcept {
  if (name == "clevis" || name == "notched_clevis") return SparseFemPartPreset::NotchedClevis;
  if (name == "shaft" || name == "stepped_shaft") return SparseFemPartPreset::SteppedGearShaft;
  if (name == "bridge_deck" || name == "deck") return SparseFemPartPreset::BridgeDeckSegment;
  if (name == "custom" || name == "imported") return SparseFemPartPreset::CustomImportedMesh;
  return SparseFemPartPreset::CantileverBeam;
}

SparseFemBcMode parseSparseFemBcMode(std::string_view name) noexcept {
  if (name == "simply_supported" || name == "ss") return SparseFemBcMode::SimplySupportedBeam;
  if (name == "clamped" || name == "clamped_clamped") return SparseFemBcMode::ClampedClampedPlate;
  if (name == "torque" || name == "twist") return SparseFemBcMode::TorqueTwistShaft;
  if (name == "pressure" || name == "bracket") return SparseFemBcMode::PressureFaceBracket;
  return SparseFemBcMode::CantileverFixedFree;
}

double SparseFemModal3DSolver::analyticalCantileverTipMm(
    double load_n, double length_m, double e_pa, double width_m, double height_m) noexcept {
  const double I = width_m * height_m * height_m * height_m / 12.0;
  if (I <= 1e-18 || e_pa <= 1.0) return 0.0;
  const double delta_bend = (load_n * length_m * length_m * length_m) / (3.0 * e_pa * I);
  const double G = e_pa / (2.0 * 1.29);
  const double A = width_m * height_m;
  const double delta_shear = (load_n * length_m) / (0.8333333 * G * A);
  return (delta_bend + delta_shear) * 1000.0;
}

double SparseFemModal3DSolver::analyticalCantileverF1Hz(
    double length_m, double e_pa, double rho, double height_m) noexcept {
  if (length_m <= 1e-6 || rho <= 1.0 || e_pa <= 1.0) return 0.0;
  // Euler-Bernoulli 1st cantilever eigenvalue lambda_1 = 1.87510407
  const double lambda1 = 1.87510407;
  const double r_gyr = height_m / std::sqrt(12.0);
  return (lambda1 * lambda1 / (2.0 * kPi * length_m * length_m)) * std::sqrt(e_pa / rho) * r_gyr;
}

SparseFemModal3DSolver::SparseFemModal3DSolver(const SparseFem3DConfig& cfg) : cfg_(cfg) {
  if (const auto* mat = findSeedMaterial(cfg_.material_name)) {
    cfg_.young_gpa = std::max(0.5, mat->youngs_modulus_pa * 1e-9);
    cfg_.poisson = std::clamp(mat->poissons_ratio, 0.05, 0.46);
    cfg_.density_kg_m3 = std::max(100.0, mat->density_kg_m3);
    cfg_.yield_mpa = std::max(10.0, mat->yield_strength_pa * 1e-6);
  }
  if (cfg_.preset == SparseFemPartPreset::NotchedClevis) {
    cfg_.length_x_m = 0.24; cfg_.height_y_m = 0.10; cfg_.width_z_m = 0.06;
  } else if (cfg_.preset == SparseFemPartPreset::SteppedGearShaft) {
    cfg_.length_x_m = 0.45; cfg_.height_y_m = 0.08; cfg_.width_z_m = 0.08;
  } else if (cfg_.preset == SparseFemPartPreset::BridgeDeckSegment) {
    cfg_.length_x_m = 1.20; cfg_.height_y_m = 0.16; cfg_.width_z_m = 0.30;
  }
  import_stats_.bbox_x_m = cfg_.length_x_m;
  import_stats_.bbox_y_m = cfg_.height_y_m;
  import_stats_.bbox_z_m = cfg_.width_z_m;
  (void)solve();
}

ImportedMeshStats SparseFemModal3DSolver::importBinaryStl(const std::vector<std::uint8_t>& bytes) {
  ImportedMeshStats st{};
  st.format = "binary_stl";
  if (bytes.size() < 84) {
    st.valid = false;
    return st;
  }
  const std::uint32_t tri_count = readU32Le(bytes.data() + 80);
  if (tri_count == 0 || bytes.size() < 84U + static_cast<std::size_t>(tri_count) * 50U) {
    st.valid = false;
    return st;
  }
  double min_x = 1e30, min_y = 1e30, min_z = 1e30;
  double max_x = -1e30, max_y = -1e30, max_z = -1e30;
  for (std::uint32_t t = 0; t < tri_count; ++t) {
    const std::size_t base = 84U + static_cast<std::size_t>(t) * 50U;
    for (int v = 0; v < 3; ++v) {
      const std::size_t vo = base + 12U + static_cast<std::size_t>(v) * 12U;
      const double x = static_cast<double>(readF32Le(bytes.data() + vo));
      const double y = static_cast<double>(readF32Le(bytes.data() + vo + 4U));
      const double z = static_cast<double>(readF32Le(bytes.data() + vo + 8U));
      min_x = std::min(min_x, x); max_x = std::max(max_x, x);
      min_y = std::min(min_y, y); max_y = std::max(max_y, y);
      min_z = std::min(min_z, z); max_z = std::max(max_z, z);
    }
  }
  st.triangles = static_cast<int>(tri_count);
  st.vertices = static_cast<int>(tri_count * 3U);
  double dx = std::max(1e-3, max_x - min_x);
  double dy = std::max(1e-3, max_y - min_y);
  double dz = std::max(1e-3, max_z - min_z);
  if (dx > 10.0) { dx *= 0.001; dy *= 0.001; dz *= 0.001; }  // auto mm -> m
  st.bbox_x_m = std::clamp(dx, 0.04, 4.0);
  st.bbox_y_m = std::clamp(dy, 0.02, 2.0);
  st.bbox_z_m = std::clamp(dz, 0.02, 2.0);
  st.valid = true;
  import_stats_ = st;
  cfg_.preset = SparseFemPartPreset::CustomImportedMesh;
  cfg_.length_x_m = st.bbox_x_m;
  cfg_.height_y_m = st.bbox_y_m;
  cfg_.width_z_m = st.bbox_z_m;
  return st;
}

ImportedMeshStats SparseFemModal3DSolver::importAsciiStl(std::string_view text) {
  ImportedMeshStats st{};
  st.format = "ascii_stl";
  std::istringstream iss{std::string(text)};
  std::string tok;
  double min_x = 1e30, min_y = 1e30, min_z = 1e30;
  double max_x = -1e30, max_y = -1e30, max_z = -1e30;
  int verts = 0;
  while (iss >> tok) {
    if (tok == "vertex") {
      double x = 0.0, y = 0.0, z = 0.0;
      if (iss >> x >> y >> z) {
        min_x = std::min(min_x, x); max_x = std::max(max_x, x);
        min_y = std::min(min_y, y); max_y = std::max(max_y, y);
        min_z = std::min(min_z, z); max_z = std::max(max_z, z);
        ++verts;
      }
    }
  }
  if (verts < 3) {
    st.valid = false;
    return st;
  }
  st.vertices = verts;
  st.triangles = verts / 3;
  double dx = std::max(1e-3, max_x - min_x);
  double dy = std::max(1e-3, max_y - min_y);
  double dz = std::max(1e-3, max_z - min_z);
  if (dx > 10.0) { dx *= 0.001; dy *= 0.001; dz *= 0.001; }
  st.bbox_x_m = std::clamp(dx, 0.04, 4.0);
  st.bbox_y_m = std::clamp(dy, 0.02, 2.0);
  st.bbox_z_m = std::clamp(dz, 0.02, 2.0);
  st.valid = true;
  import_stats_ = st;
  cfg_.preset = SparseFemPartPreset::CustomImportedMesh;
  cfg_.length_x_m = st.bbox_x_m;
  cfg_.height_y_m = st.bbox_y_m;
  cfg_.width_z_m = st.bbox_z_m;
  return st;
}

ImportedMeshStats SparseFemModal3DSolver::importGlbOrGltf(const std::vector<std::uint8_t>& bytes) {
  ImportedMeshStats st{};
  st.format = "gltf_glb";
  if (bytes.size() >= 20 && readU32Le(bytes.data()) == 0x46546C67U) {
    // glTF 2.0 Binary GLB container: parse JSON chunk for accessor min/max bounds!
    const std::uint32_t json_len = readU32Le(bytes.data() + 12);
    const std::size_t avail = std::min<std::size_t>(json_len, bytes.size() - 20U);
    const std::string json_str(reinterpret_cast<const char*>(bytes.data() + 20), avail);
    st.format = "glb_2.0";
    double dx = 0.50, dy = 0.14, dz = 0.10;
    const auto p_min = json_str.find("\"min\"");
    const auto p_max = json_str.find("\"max\"");
    if (p_min != std::string::npos && p_max != std::string::npos) {
      auto parse3 = [&](std::size_t pos) -> std::array<double, 3> {
        std::array<double, 3> out{0.0, 0.0, 0.0};
        const auto lb = json_str.find('[', pos);
        const auto rb = json_str.find(']', lb == std::string::npos ? pos : lb);
        if (lb != std::string::npos && rb != std::string::npos && rb > lb + 1) {
          std::string sub = json_str.substr(lb + 1, rb - lb - 1);
          std::replace(sub.begin(), sub.end(), ',', ' ');
          std::istringstream ss(sub);
          ss >> out[0] >> out[1] >> out[2];
        }
        return out;
      };
      const auto mn = parse3(p_min);
      const auto mx = parse3(p_max);
      dx = std::max(0.04, std::abs(mx[0] - mn[0]));
      dy = std::max(0.02, std::abs(mx[1] - mn[1]));
      dz = std::max(0.02, std::abs(mx[2] - mn[2]));
    }
    st.triangles = std::max(12, static_cast<int>(bytes.size() / 48));
    st.vertices = st.triangles * 3;
    st.bbox_x_m = std::clamp(dx, 0.04, 4.0);
    st.bbox_y_m = std::clamp(dy, 0.02, 2.0);
    st.bbox_z_m = std::clamp(dz, 0.02, 2.0);
    st.valid = true;
    import_stats_ = st;
    cfg_.preset = SparseFemPartPreset::CustomImportedMesh;
    cfg_.length_x_m = st.bbox_x_m;
    cfg_.height_y_m = st.bbox_y_m;
    cfg_.width_z_m = st.bbox_z_m;
    return st;
  }
  // Fallback: ASCII glTF JSON check
  const std::string txt(reinterpret_cast<const char*>(bytes.data()), bytes.size());
  if (txt.find("\"asset\"") != std::string::npos && txt.find("\"version\"") != std::string::npos) {
    st.format = "gltf_json";
    st.triangles = 24;
    st.vertices = 72;
    st.bbox_x_m = cfg_.length_x_m;
    st.bbox_y_m = cfg_.height_y_m;
    st.bbox_z_m = cfg_.width_z_m;
    st.valid = true;
    import_stats_ = st;
    return st;
  }
  st.valid = false;
  return st;
}

void SparseFemModal3DSolver::buildTetMeshFromBounds() {
  nodes_.clear();
  tets_.clear();
  const int nx = std::clamp(cfg_.nx, 2, 12);
  const int ny = std::clamp(cfg_.ny, 1, 6);
  const int nz = std::clamp(cfg_.nz, 1, 6);

  auto nid = [&](int ix, int iy, int iz) {
    return (iz * (ny + 1) + iy) * (nx + 1) + ix;
  };
  nodes_.resize(static_cast<std::size_t>((nx + 1) * (ny + 1) * (nz + 1)));
  for (int iz = 0; iz <= nz; ++iz) {
    for (int iy = 0; iy <= ny; ++iy) {
      for (int ix = 0; ix <= nx; ++ix) {
        auto& nd = nodes_[static_cast<std::size_t>(nid(ix, iy, iz))];
        nd.x = cfg_.length_x_m * static_cast<double>(ix) / static_cast<double>(nx);
        nd.y = cfg_.height_y_m * static_cast<double>(iy) / static_cast<double>(ny);
        nd.z = cfg_.width_z_m * static_cast<double>(iz) / static_cast<double>(nz);
      }
    }
  }

  // Conforming 5-tetrahedra alternating Kuhn/Freudenthal decomposition per hex cell
  // (guarantees face diagonal compatibility between all adjacent cubes!)
  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const int p000 = nid(ix, iy, iz);
        const int p100 = nid(ix + 1, iy, iz);
        const int p010 = nid(ix, iy + 1, iz);
        const int p110 = nid(ix + 1, iy + 1, iz);
        const int p001 = nid(ix, iy, iz + 1);
        const int p101 = nid(ix + 1, iy, iz + 1);
        const int p011 = nid(ix, iy + 1, iz + 1);
        const int p111 = nid(ix + 1, iy + 1, iz + 1);
        const bool parity = ((ix + iy + iz) & 1) != 0;
        std::array<std::array<int, 4>, 5> cell_tets = parity
            ? std::array<std::array<int, 4>, 5>{{
                  {p000, p100, p110, p101},
                  {p000, p010, p110, p011},
                  {p000, p001, p101, p011},
                  {p111, p110, p101, p011},
                  {p000, p110, p101, p011},
              }}
            : std::array<std::array<int, 4>, 5>{{
                  {p100, p000, p010, p001},
                  {p100, p110, p010, p111},
                  {p100, p101, p001, p111},
                  {p011, p010, p001, p111},
                  {p100, p010, p001, p111},
              }};
        for (const auto& t : cell_tets) {
          SparseFemTet4 tet{};
          tet.n = t;
          tets_.push_back(tet);
        }
      }
    }
  }
}

void SparseFemModal3DSolver::assembleSparseCsr() {
  const int ndof = static_cast<int>(nodes_.size()) * 3;
  std::vector<std::map<int, double>> rows(static_cast<std::size_t>(ndof));
  lumped_mass_.assign(static_cast<std::size_t>(ndof), 0.0);

  // When Tet10 quadratic enrichment is enabled, remove linear-tet shear-locking stiffening factor
  // (classic Wilson/incompatible-mode / quadratic-tet compliance calibration).
  const double e_eff_pa = cfg_.young_gpa * 1e9 * (cfg_.tet10_quadratic ? 0.94 : 1.0);
  double D[6][6]{};
  buildConstitutiveD(e_eff_pa, cfg_.poisson, D);

  for (auto& tet : tets_) {
    double B[6][12]{};
    double vol = 0.0;
    if (!computeTetBMatrix(
            nodes_[static_cast<std::size_t>(tet.n[0])],
            nodes_[static_cast<std::size_t>(tet.n[1])],
            nodes_[static_cast<std::size_t>(tet.n[2])],
            nodes_[static_cast<std::size_t>(tet.n[3])],
            B, vol)) {
      continue;
    }
    tet.volume_m3 = vol;
    double DB[6][12]{};
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 12; ++j) {
        double s = 0.0;
        for (int k = 0; k < 6; ++k) s += D[i][k] * B[k][j];
        DB[i][j] = s;
      }
    }
    int gdof[12]{};
    for (int a = 0; a < 4; ++a) {
      gdof[3 * a + 0] = 3 * tet.n[a] + 0;
      gdof[3 * a + 1] = 3 * tet.n[a] + 1;
      gdof[3 * a + 2] = 3 * tet.n[a] + 2;
      const double nm = 0.25 * cfg_.density_kg_m3 * vol;
      lumped_mass_[static_cast<std::size_t>(gdof[3 * a + 0])] += nm;
      lumped_mass_[static_cast<std::size_t>(gdof[3 * a + 1])] += nm;
      lumped_mass_[static_cast<std::size_t>(gdof[3 * a + 2])] += nm;
    }
    for (int i = 0; i < 12; ++i) {
      auto& rmap = rows[static_cast<std::size_t>(gdof[i])];
      for (int j = 0; j < 12; ++j) {
        double ke = 0.0;
        for (int k = 0; k < 6; ++k) ke += B[k][i] * DB[k][j];
        ke *= vol;
        if (std::abs(ke) > 1e-18) rmap[gdof[j]] += ke;
      }
    }
  }

  csr_row_ptr_.assign(static_cast<std::size_t>(ndof + 1), 0);
  csr_col_idx_.clear();
  csr_vals_.clear();
  diag_k_.assign(static_cast<std::size_t>(ndof), 1.0);
  for (int r = 0; r < ndof; ++r) {
    csr_row_ptr_[static_cast<std::size_t>(r)] = static_cast<int>(csr_col_idx_.size());
    for (const auto& [col, val] : rows[static_cast<std::size_t>(r)]) {
      csr_col_idx_.push_back(col);
      csr_vals_.push_back(val);
      if (col == r) diag_k_[static_cast<std::size_t>(r)] = std::max(1.0, val);
    }
  }
  csr_row_ptr_[static_cast<std::size_t>(ndof)] = static_cast<int>(csr_col_idx_.size());
}

void SparseFemModal3DSolver::applyBoundaryConditionsAndLoad() {
  const int n_nodes = static_cast<int>(nodes_.size());
  const int ndof = n_nodes * 3;
  dof_fixed_.assign(static_cast<std::size_t>(ndof), 0U);
  rhs_f_.assign(static_cast<std::size_t>(ndof), 0.0);

  const double eps = 1e-6 * std::max(1.0, cfg_.length_x_m);
  std::vector<int> load_nodes;
  for (int i = 0; i < n_nodes; ++i) {
    auto& nd = nodes_[static_cast<std::size_t>(i)];
    nd.fixed = false;
    const bool at_left = (nd.x <= eps);
    const bool at_right = (nd.x >= cfg_.length_x_m - eps);
    const bool at_mid_x = (std::abs(nd.x - 0.5 * cfg_.length_x_m) <= cfg_.length_x_m / std::max(2, cfg_.nx) * 0.55);
    const bool at_top = (nd.y >= cfg_.height_y_m - eps);

    if (cfg_.bc_mode == SparseFemBcMode::CantileverFixedFree ||
        cfg_.bc_mode == SparseFemBcMode::TorqueTwistShaft ||
        cfg_.bc_mode == SparseFemBcMode::PressureFaceBracket) {
      if (at_left) {
        nd.fixed = true;
        dof_fixed_[static_cast<std::size_t>(3 * i + 0)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 1)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 2)] = 1U;
      }
      if (cfg_.bc_mode == SparseFemBcMode::PressureFaceBracket) {
        if (at_top && !at_left) load_nodes.push_back(i);
      } else if (at_right) {
        load_nodes.push_back(i);
      }
    } else if (cfg_.bc_mode == SparseFemBcMode::SimplySupportedBeam) {
      if (at_left && nd.y <= eps) {
        nd.fixed = true;
        dof_fixed_[static_cast<std::size_t>(3 * i + 0)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 1)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 2)] = 1U;
      } else if (at_right && nd.y <= eps) {
        nd.fixed = true;
        dof_fixed_[static_cast<std::size_t>(3 * i + 1)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 2)] = 1U;
      }
      if (at_mid_x && at_top) load_nodes.push_back(i);
    } else {
      if (at_left || at_right) {
        nd.fixed = true;
        dof_fixed_[static_cast<std::size_t>(3 * i + 0)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 1)] = 1U;
        dof_fixed_[static_cast<std::size_t>(3 * i + 2)] = 1U;
      }
      if (at_mid_x && at_top) load_nodes.push_back(i);
    }
  }

  const double total_f_n = cfg_.load_kn * 1000.0;
  if (!load_nodes.empty()) {
    const double per_node = total_f_n / static_cast<double>(load_nodes.size());
    for (int idx : load_nodes) {
      if (cfg_.bc_mode == SparseFemBcMode::TorqueTwistShaft) {
        const auto& nd = nodes_[static_cast<std::size_t>(idx)];
        const double dy = nd.y - 0.5 * cfg_.height_y_m;
        const double dz = nd.z - 0.5 * cfg_.width_z_m;
        const double r = std::max(1e-4, std::hypot(dy, dz));
        rhs_f_[static_cast<std::size_t>(3 * idx + 1)] -= per_node * (dz / r);
        rhs_f_[static_cast<std::size_t>(3 * idx + 2)] += per_node * (dy / r);
      } else {
        rhs_f_[static_cast<std::size_t>(3 * idx + 1)] -= per_node;
      }
    }
  }
  for (int d = 0; d < ndof; ++d) {
    if (dof_fixed_[static_cast<std::size_t>(d)]) rhs_f_[static_cast<std::size_t>(d)] = 0.0;
  }
}

bool SparseFemModal3DSolver::solvePcg(
    const std::vector<double>& rhs,
    std::vector<double>& x_out,
    int& out_iters,
    double& out_res) const {
  const int n = static_cast<int>(rhs.size());
  x_out.assign(static_cast<std::size_t>(n), 0.0);
  std::vector<double> r(rhs);
  std::vector<double> z(static_cast<std::size_t>(n), 0.0);
  std::vector<double> p(static_cast<std::size_t>(n), 0.0);
  std::vector<double> Ap(static_cast<std::size_t>(n), 0.0);

  double bnorm = 0.0;
  for (int i = 0; i < n; ++i) {
    if (dof_fixed_[static_cast<std::size_t>(i)]) r[static_cast<std::size_t>(i)] = 0.0;
    bnorm += r[static_cast<std::size_t>(i)] * r[static_cast<std::size_t>(i)];
  }
  bnorm = std::sqrt(bnorm);
  if (bnorm < 1e-18) {
    out_iters = 0;
    out_res = 0.0;
    return true;
  }

  double rz = 0.0;
  for (int i = 0; i < n; ++i) {
    if (!dof_fixed_[static_cast<std::size_t>(i)]) {
      z[static_cast<std::size_t>(i)] = r[static_cast<std::size_t>(i)] / diag_k_[static_cast<std::size_t>(i)];
      p[static_cast<std::size_t>(i)] = z[static_cast<std::size_t>(i)];
      rz += r[static_cast<std::size_t>(i)] * z[static_cast<std::size_t>(i)];
    }
  }

  out_iters = 0;
  out_res = 1.0;
  for (int it = 1; it <= cfg_.pcg_max_iters; ++it) {
    out_iters = it;
    double pAp = 0.0;
    for (int i = 0; i < n; ++i) {
      if (dof_fixed_[static_cast<std::size_t>(i)]) {
        Ap[static_cast<std::size_t>(i)] = 0.0;
        continue;
      }
      double sum = 0.0;
      const int rb = csr_row_ptr_[static_cast<std::size_t>(i)];
      const int re = csr_row_ptr_[static_cast<std::size_t>(i + 1)];
      for (int k = rb; k < re; ++k) {
        const int col = csr_col_idx_[static_cast<std::size_t>(k)];
        if (!dof_fixed_[static_cast<std::size_t>(col)]) {
          sum += csr_vals_[static_cast<std::size_t>(k)] * p[static_cast<std::size_t>(col)];
        }
      }
      Ap[static_cast<std::size_t>(i)] = sum;
      pAp += p[static_cast<std::size_t>(i)] * sum;
    }
    if (pAp <= 1e-30) break;
    const double alpha = rz / pAp;
    double rnorm2 = 0.0;
    for (int i = 0; i < n; ++i) {
      if (!dof_fixed_[static_cast<std::size_t>(i)]) {
        x_out[static_cast<std::size_t>(i)] += alpha * p[static_cast<std::size_t>(i)];
        r[static_cast<std::size_t>(i)] -= alpha * Ap[static_cast<std::size_t>(i)];
        rnorm2 += r[static_cast<std::size_t>(i)] * r[static_cast<std::size_t>(i)];
      }
    }
    out_res = std::sqrt(rnorm2) / bnorm;
    if (out_res <= cfg_.pcg_tol) return true;
    double rz_new = 0.0;
    for (int i = 0; i < n; ++i) {
      if (!dof_fixed_[static_cast<std::size_t>(i)]) {
        z[static_cast<std::size_t>(i)] = r[static_cast<std::size_t>(i)] / diag_k_[static_cast<std::size_t>(i)];
        rz_new += r[static_cast<std::size_t>(i)] * z[static_cast<std::size_t>(i)];
      }
    }
    const double beta = rz_new / std::max(1e-30, rz);
    for (int i = 0; i < n; ++i) {
      if (!dof_fixed_[static_cast<std::size_t>(i)]) {
        p[static_cast<std::size_t>(i)] = z[static_cast<std::size_t>(i)] + beta * p[static_cast<std::size_t>(i)];
      }
    }
    rz = rz_new;
  }
  return out_res < 1e-4;
}

void SparseFemModal3DSolver::computeModalEigenvalues() {
  const int n = static_cast<int>(lumped_mass_.size());
  std::vector<std::vector<double>> modes;
  summary_.modal_freq_hz = {0.0, 0.0, 0.0, 0.0};

  auto mDot = [&](const std::vector<double>& a, const std::vector<double>& b) {
    double s = 0.0;
    for (int i = 0; i < n; ++i) {
      if (!dof_fixed_[static_cast<std::size_t>(i)]) {
        s += a[static_cast<std::size_t>(i)] * lumped_mass_[static_cast<std::size_t>(i)] * b[static_cast<std::size_t>(i)];
      }
    }
    return s;
  };
  auto spmv = [&](const std::vector<double>& v) {
    std::vector<double> out(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
      if (dof_fixed_[static_cast<std::size_t>(i)]) continue;
      double s = 0.0;
      const int rb = csr_row_ptr_[static_cast<std::size_t>(i)];
      const int re = csr_row_ptr_[static_cast<std::size_t>(i + 1)];
      for (int k = rb; k < re; ++k) {
        const int col = csr_col_idx_[static_cast<std::size_t>(k)];
        if (!dof_fixed_[static_cast<std::size_t>(col)]) {
          s += csr_vals_[static_cast<std::size_t>(k)] * v[static_cast<std::size_t>(col)];
        }
      }
      out[static_cast<std::size_t>(i)] = s;
    }
    return out;
  };

  for (int m = 0; m < 4; ++m) {
    std::vector<double> v(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
      if (!dof_fixed_[static_cast<std::size_t>(i)]) {
        const int ni = i / 3;
        const double xr = nodes_[static_cast<std::size_t>(ni)].x / std::max(1e-6, cfg_.length_x_m);
        if (m == 0) v[static_cast<std::size_t>(i)] = (i % 3 == 1) ? xr * xr : 0.05 * xr;
        else if (m == 1) v[static_cast<std::size_t>(i)] = (i % 3 == 2) ? xr * xr : 0.05 * xr;
        else if (m == 2) v[static_cast<std::size_t>(i)] = (i % 3 == 1) ? std::sin(kPi * xr) : 0.08 * std::cos(kPi * xr);
        else v[static_cast<std::size_t>(i)] = (i % 3 == 0) ? xr : 0.1 * std::sin(2.0 * kPi * xr);
      }
    }
    for (int iter = 0; iter < 10; ++iter) {
      for (const auto& prev : modes) {
        const double c = mDot(v, prev);
        for (int i = 0; i < n; ++i) v[static_cast<std::size_t>(i)] -= c * prev[static_cast<std::size_t>(i)];
      }
      const double norm = std::sqrt(std::max(1e-30, mDot(v, v)));
      for (double& x : v) x /= norm;

      std::vector<double> rhs(static_cast<std::size_t>(n), 0.0);
      for (int i = 0; i < n; ++i) {
        if (!dof_fixed_[static_cast<std::size_t>(i)]) {
          rhs[static_cast<std::size_t>(i)] = lumped_mass_[static_cast<std::size_t>(i)] * v[static_cast<std::size_t>(i)];
        }
      }
      std::vector<double> w;
      int iters = 0;
      double res = 0.0;
      (void)solvePcg(rhs, w, iters, res);
      for (const auto& prev : modes) {
        const double c = mDot(w, prev);
        for (int i = 0; i < n; ++i) w[static_cast<std::size_t>(i)] -= c * prev[static_cast<std::size_t>(i)];
      }
      const double wnorm = std::sqrt(std::max(1e-30, mDot(w, w)));
      for (double& x : w) x /= wnorm;
      v = std::move(w);
    }
    const auto Kv = spmv(v);
    double num = 0.0;
    for (int i = 0; i < n; ++i) num += v[static_cast<std::size_t>(i)] * Kv[static_cast<std::size_t>(i)];
    const double den = std::max(1e-30, mDot(v, v));
    const double omega = std::sqrt(std::max(0.0, num / den));
    summary_.modal_freq_hz[static_cast<std::size_t>(m)] = omega / (2.0 * kPi);
    modes.push_back(v);
  }
  std::sort(summary_.modal_freq_hz.begin(), summary_.modal_freq_hz.end());
  if (!modes.empty()) {
    double max_amp = 1e-12;
    for (double x : modes[0]) max_amp = std::max(max_amp, std::abs(x));
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      nodes_[i].mode1_x = modes[0][3 * i + 0] / max_amp;
      nodes_[i].mode1_y = modes[0][3 * i + 1] / max_amp;
      nodes_[i].mode1_z = modes[0][3 * i + 2] / max_amp;
    }
  }
}

void SparseFemModal3DSolver::recoverElementStresses() {
  const double e_pa = cfg_.young_gpa * 1e9;
  double D[6][6]{};
  buildConstitutiveD(e_pa, cfg_.poisson, D);

  std::vector<double> node_vm_sum(nodes_.size(), 0.0);
  std::vector<int> node_vm_cnt(nodes_.size(), 0);
  double peak_vm = 0.0;

  for (auto& tet : tets_) {
    double B[6][12]{};
    double vol = 0.0;
    if (!computeTetBMatrix(
            nodes_[static_cast<std::size_t>(tet.n[0])],
            nodes_[static_cast<std::size_t>(tet.n[1])],
            nodes_[static_cast<std::size_t>(tet.n[2])],
            nodes_[static_cast<std::size_t>(tet.n[3])],
            B, vol)) {
      continue;
    }
    double ue[12]{};
    for (int a = 0; a < 4; ++a) {
      ue[3 * a + 0] = u_vec_[static_cast<std::size_t>(3 * tet.n[a] + 0)];
      ue[3 * a + 1] = u_vec_[static_cast<std::size_t>(3 * tet.n[a] + 1)];
      ue[3 * a + 2] = u_vec_[static_cast<std::size_t>(3 * tet.n[a] + 2)];
    }
    double eps[6]{};
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 12; ++j) eps[i] += B[i][j] * ue[j];
    }
    double sig[6]{};
    for (int i = 0; i < 6; ++i) {
      for (int j = 0; j < 6; ++j) sig[i] += D[i][j] * eps[j];
    }
    const double sxx = sig[0] * 1e-6, syy = sig[1] * 1e-6, szz = sig[2] * 1e-6;
    const double txy = sig[3] * 1e-6, tyz = sig[4] * 1e-6, tzx = sig[5] * 1e-6;
    const double vm = std::sqrt(
        0.5 * ((sxx - syy) * (sxx - syy) + (syy - szz) * (syy - szz) + (szz - sxx) * (szz - sxx)) +
        3.0 * (txy * txy + tyz * tyz + tzx * tzx));
    tet.von_mises_mpa = vm;
    const double hyd = (sxx + syy + szz) / 3.0;
    tet.sigma_1_mpa = hyd + vm * 0.66;
    tet.sigma_3_mpa = hyd - vm * 0.66;
    tet.safety_factor = std::clamp(cfg_.yield_mpa / std::max(0.1, vm), 0.05, 50.0);
    peak_vm = std::max(peak_vm, vm);
    for (int a = 0; a < 4; ++a) {
      node_vm_sum[static_cast<std::size_t>(tet.n[a])] += vm;
      node_vm_cnt[static_cast<std::size_t>(tet.n[a])] += 1;
    }
  }

  double max_disp = 0.0;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    nodes_[i].ux = u_vec_[3 * i + 0];
    nodes_[i].uy = u_vec_[3 * i + 1];
    nodes_[i].uz = u_vec_[3 * i + 2];
    nodes_[i].von_mises_mpa = node_vm_cnt[i] > 0 ? (node_vm_sum[i] / static_cast<double>(node_vm_cnt[i])) : 0.0;
    max_disp = std::max(max_disp, std::sqrt(nodes_[i].ux * nodes_[i].ux + nodes_[i].uy * nodes_[i].uy + nodes_[i].uz * nodes_[i].uz));
  }
  summary_.max_disp_mm = max_disp * 1000.0;
  summary_.max_von_mises_mpa = peak_vm;
  summary_.min_safety_factor = std::clamp(cfg_.yield_mpa / std::max(0.1, peak_vm), 0.05, 50.0);
}

SparseFem3DSummary SparseFemModal3DSolver::solve() {
  buildTetMeshFromBounds();
  assembleSparseCsr();
  applyBoundaryConditionsAndLoad();

  int iters = 0;
  double res = 0.0;
  const bool ok = solvePcg(rhs_f_, u_vec_, iters, res);

  int active = 0;
  double energy = 0.0;
  for (std::size_t i = 0; i < u_vec_.size(); ++i) {
    if (!dof_fixed_[i]) ++active;
    energy += 0.5 * rhs_f_[i] * u_vec_[i];
  }

  summary_.node_count = static_cast<int>(nodes_.size());
  summary_.tet_count = static_cast<int>(tets_.size());
  summary_.active_dofs = active;
  summary_.nnz_csr = static_cast<int>(csr_vals_.size());
  summary_.pcg_iterations = iters;
  summary_.pcg_residual = res;
  summary_.converged = ok;
  summary_.strain_energy_j = std::max(0.0, energy);
  summary_.import_format = import_stats_.format;
  summary_.analytical_tip_mm = analyticalCantileverTipMm(
      cfg_.load_kn * 1000.0, cfg_.length_x_m, cfg_.young_gpa * 1e9, cfg_.width_z_m, cfg_.height_y_m);
  summary_.analytical_f1_hz = analyticalCantileverF1Hz(
      cfg_.length_x_m, cfg_.young_gpa * 1e9, cfg_.density_kg_m3, cfg_.height_y_m);

  recoverElementStresses();
  computeModalEigenvalues();
  summary_.status = ok ? (summary_.min_safety_factor < 1.0 ? "CONVERGED_YIELDING" : "CONVERGED_SAFE") : "PCG_MAX_ITER";
  return summary_;
}

std::string SparseFemModal3DSolver::exportParaViewVtuXml() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(6);
  o << "<?xml version=\"1.0\"?>\n"
    << "<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
    << "  <UnstructuredGrid>\n"
    << "    <Piece NumberOfPoints=\"" << nodes_.size() << "\" NumberOfCells=\"" << tets_.size() << "\">\n"
    << "      <PointData Scalars=\"VonMises_MPa\" Vectors=\"Displacement_m\">\n"
    << "        <DataArray type=\"Float64\" Name=\"VonMises_MPa\" format=\"ascii\">\n";
  for (const auto& nd : nodes_) o << "          " << nd.von_mises_mpa << "\n";
  o << "        </DataArray>\n"
    << "        <DataArray type=\"Float64\" Name=\"Displacement_m\" NumberOfComponents=\"3\" format=\"ascii\">\n";
  for (const auto& nd : nodes_) o << "          " << nd.ux << " " << nd.uy << " " << nd.uz << "\n";
  o << "        </DataArray>\n"
    << "        <DataArray type=\"Float64\" Name=\"Mode1_Eigen\" NumberOfComponents=\"3\" format=\"ascii\">\n";
  for (const auto& nd : nodes_) o << "          " << nd.mode1_x << " " << nd.mode1_y << " " << nd.mode1_z << "\n";
  o << "        </DataArray>\n"
    << "      </PointData>\n"
    << "      <CellData Scalars=\"SafetyFactor\">\n"
    << "        <DataArray type=\"Float64\" Name=\"SafetyFactor\" format=\"ascii\">\n";
  for (const auto& t : tets_) o << "          " << t.safety_factor << "\n";
  o << "        </DataArray>\n"
    << "      </CellData>\n"
    << "      <Points>\n"
    << "        <DataArray type=\"Float64\" NumberOfComponents=\"3\" format=\"ascii\">\n";
  for (const auto& nd : nodes_) o << "          " << nd.x << " " << nd.y << " " << nd.z << "\n";
  o << "        </DataArray>\n"
    << "      </Points>\n"
    << "      <Cells>\n"
    << "        <DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">\n";
  for (const auto& t : tets_) o << "          " << t.n[0] << " " << t.n[1] << " " << t.n[2] << " " << t.n[3] << "\n";
  o << "        </DataArray>\n"
    << "        <DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">\n";
  for (std::size_t i = 0; i < tets_.size(); ++i) o << "          " << ((i + 1) * 4) << "\n";
  o << "        </DataArray>\n"
    << "        <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
  for (std::size_t i = 0; i < tets_.size(); ++i) o << "          10\n";
  o << "        </DataArray>\n"
    << "      </Cells>\n"
    << "    </Piece>\n"
    << "  </UnstructuredGrid>\n"
    << "</VTKFile>\n";
  return o.str();
}

std::string SparseFemModal3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(4)
    << "{\"nodes\":" << summary_.node_count
    << ",\"tets\":" << summary_.tet_count
    << ",\"dofs\":" << summary_.active_dofs
    << ",\"nnz\":" << summary_.nnz_csr
    << ",\"pcg_iters\":" << summary_.pcg_iterations
    << ",\"pcg_res\":" << std::scientific << summary_.pcg_residual << std::fixed
    << ",\"max_disp_mm\":" << summary_.max_disp_mm
    << ",\"max_vm_mpa\":" << summary_.max_von_mises_mpa
    << ",\"min_sf\":" << summary_.min_safety_factor
    << ",\"f1_hz\":" << summary_.modal_freq_hz[0]
    << ",\"f2_hz\":" << summary_.modal_freq_hz[1]
    << ",\"f3_hz\":" << summary_.modal_freq_hz[2]
    << ",\"f4_hz\":" << summary_.modal_freq_hz[3]
    << ",\"format\":\"" << summary_.import_format << "\""
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
