// SPDX-License-Identifier: AGPL-3.0-only
#include "render/marching_cubes_3d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ms {

namespace {

inline int idx3(int ix, int iy, int iz, int nx, int ny) noexcept {
  return ix + nx * (iy + ny * iz);
}

struct GridVertex {
  float x, y, z;
  float nx, ny, nz;
  float r, g, b;
  float val;
};

inline GridVertex lerpVertex(const GridVertex& a, const GridVertex& b, float iso) noexcept {
  const float denom = b.val - a.val;
  const float t = (std::abs(denom) > 1e-7f) ? std::clamp((iso - a.val) / denom, 0.0f, 1.0f) : 0.5f;
  GridVertex out;
  out.x = a.x + (b.x - a.x) * t;
  out.y = a.y + (b.y - a.y) * t;
  out.z = a.z + (b.z - a.z) * t;
  float gx = a.nx + (b.nx - a.nx) * t;
  float gy = a.ny + (b.ny - a.ny) * t;
  float gz = a.nz + (b.nz - a.nz) * t;
  const float gl = std::sqrt(gx * gx + gy * gy + gz * gz);
  if (gl > 1e-6f) {
    gx /= gl;
    gy /= gl;
    gz /= gl;
  } else {
    gx = 0.0f;
    gy = 1.0f;
    gz = 0.0f;
  }
  out.nx = gx;
  out.ny = gy;
  out.nz = gz;
  out.r = a.r + (b.r - a.r) * t;
  out.g = a.g + (b.g - a.g) * t;
  out.b = a.b + (b.b - a.b) * t;
  out.val = iso;
  return out;
}

inline void emitTriangleOriented(
    IsosurfaceMesh3D& out,
    const GridVertex& a,
    const GridVertex& b,
    const GridVertex& c) {
  // Orient winding to agree with averaged outward gradient normal
  const float e1x = b.x - a.x, e1y = b.y - a.y, e1z = b.z - a.z;
  const float e2x = c.x - a.x, e2y = c.y - a.y, e2z = c.z - a.z;
  const float fnx = e1y * e2z - e1z * e2y;
  const float fny = e1z * e2x - e1x * e2z;
  const float fnz = e1x * e2y - e1y * e2x;
  const float avgNx = a.nx + b.nx + c.nx;
  const float avgNy = a.ny + b.ny + c.ny;
  const float avgNz = a.nz + b.nz + c.nz;
  const bool flip = (fnx * avgNx + fny * avgNy + fnz * avgNz) < 0.0f;

  const GridVertex* tri[3] = {&a, flip ? &c : &b, flip ? &b : &c};
  for (const GridVertex* v : tri) {
    out.positions.push_back(v->x);
    out.positions.push_back(v->y);
    out.positions.push_back(v->z);
    out.normals.push_back(v->nx);
    out.normals.push_back(v->ny);
    out.normals.push_back(v->nz);
    out.colors.push_back(v->r);
    out.colors.push_back(v->g);
    out.colors.push_back(v->b);
  }
  ++out.triangle_count;
  out.vertex_count += 3;
}

// Exact watertight Marching Tetrahedra polygonizer (all 16 bitmask cases via symmetry).
void polygonizeTet(
    IsosurfaceMesh3D& out,
    const GridVertex v[4],
    float iso) {
  int inIdx[4];
  int outIdx[4];
  int nIn = 0;
  int nOut = 0;
  for (int i = 0; i < 4; ++i) {
    if (v[i].val >= iso) {
      inIdx[nIn++] = i;
    } else {
      outIdx[nOut++] = i;
    }
  }
  if (nIn == 0 || nIn == 4) return;

  if (nIn == 1) {
    const auto p0 = lerpVertex(v[inIdx[0]], v[outIdx[0]], iso);
    const auto p1 = lerpVertex(v[inIdx[0]], v[outIdx[1]], iso);
    const auto p2 = lerpVertex(v[inIdx[0]], v[outIdx[2]], iso);
    emitTriangleOriented(out, p0, p1, p2);
  } else if (nIn == 3) {
    const auto p0 = lerpVertex(v[outIdx[0]], v[inIdx[0]], iso);
    const auto p1 = lerpVertex(v[outIdx[0]], v[inIdx[1]], iso);
    const auto p2 = lerpVertex(v[outIdx[0]], v[inIdx[2]], iso);
    emitTriangleOriented(out, p0, p1, p2);
  } else {
    // nIn == 2, nOut == 2 -> quad split cleanly into 2 triangles
    const auto p00 = lerpVertex(v[inIdx[0]], v[outIdx[0]], iso);
    const auto p01 = lerpVertex(v[inIdx[0]], v[outIdx[1]], iso);
    const auto p10 = lerpVertex(v[inIdx[1]], v[outIdx[0]], iso);
    const auto p11 = lerpVertex(v[inIdx[1]], v[outIdx[1]], iso);
    emitTriangleOriented(out, p00, p01, p11);
    emitTriangleOriented(out, p00, p11, p10);
  }
}

}  // namespace

IsosurfaceMesh3D MarchingIsosurface3D::extractFromParticles(
    const std::vector<std::array<double, 3>>& positions,
    const std::vector<std::array<double, 3>>& colors,
    const std::array<double, 3>& domain_min,
    const std::array<double, 3>& domain_max,
    int nx,
    int ny,
    int nz,
    double splat_radius,
    double iso_level) {
  nx = std::clamp(nx, 6, 48);
  ny = std::clamp(ny, 6, 48);
  nz = std::clamp(nz, 6, 48);
  const std::size_t nTot = static_cast<std::size_t>(nx * ny * nz);
  std::vector<float> field(nTot, 0.0f);
  std::vector<float> rgb(nTot * 3u, 0.0f);
  if (positions.empty()) return {};

  const double lx = std::max(1e-6, domain_max[0] - domain_min[0]);
  const double ly = std::max(1e-6, domain_max[1] - domain_min[1]);
  const double lz = std::max(1e-6, domain_max[2] - domain_min[2]);
  const double dx = lx / static_cast<double>(nx - 1);
  const double dy = ly / static_cast<double>(ny - 1);
  const double dz = lz / static_cast<double>(nz - 1);
  const double rad = std::max(std::max(dx, std::max(dy, dz)) * 1.15, splat_radius);
  const double invRad2 = 1.0 / (rad * rad);
  const int rx = std::max(1, static_cast<int>(std::ceil(rad / dx)));
  const int ry = std::max(1, static_cast<int>(std::ceil(rad / dy)));
  const int rz = std::max(1, static_cast<int>(std::ceil(rad / dz)));

  for (std::size_t p = 0; p < positions.size(); ++p) {
    const double px = positions[p][0];
    const double py = positions[p][1];
    const double pz = positions[p][2];
    const float cr = (p < colors.size()) ? static_cast<float>(colors[p][0]) : 0.25f;
    const float cg = (p < colors.size()) ? static_cast<float>(colors[p][1]) : 0.65f;
    const float cb = (p < colors.size()) ? static_cast<float>(colors[p][2]) : 0.95f;

    const int cx = static_cast<int>(std::floor((px - domain_min[0]) / dx));
    const int cy = static_cast<int>(std::floor((py - domain_min[1]) / dy));
    const int cz = static_cast<int>(std::floor((pz - domain_min[2]) / dz));

    const int x0 = std::max(1, cx - rx);
    const int x1 = std::min(nx - 2, cx + rx);
    const int y0 = std::max(1, cy - ry);
    const int y1 = std::min(ny - 2, cy + ry);
    const int z0 = std::max(1, cz - rz);
    const int z1 = std::min(nz - 2, cz + rz);

    for (int iz = z0; iz <= z1; ++iz) {
      const double wz = domain_min[2] + static_cast<double>(iz) * dz - pz;
      for (int iy = y0; iy <= y1; ++iy) {
        const double wy = domain_min[1] + static_cast<double>(iy) * dy - py;
        for (int ix = x0; ix <= x1; ++ix) {
          const double wx = domain_min[0] + static_cast<double>(ix) * dx - px;
          const double q2 = (wx * wx + wy * wy + wz * wz) * invRad2;
          if (q2 >= 1.0) continue;
          const float u = static_cast<float>(1.0 - q2);
          const float w = u * u * u;  // Smooth C2 Poly6 metaball kernel
          const std::size_t id = static_cast<std::size_t>(idx3(ix, iy, iz, nx, ny));
          field[id] += w;
          rgb[id * 3u + 0u] += w * cr;
          rgb[id * 3u + 1u] += w * cg;
          rgb[id * 3u + 2u] += w * cb;
        }
      }
    }
  }

  // Normalize accumulated RGB colors by voxel weight
  for (std::size_t i = 0; i < nTot; ++i) {
    if (field[i] > 1e-6f) {
      const float inv = 1.0f / field[i];
      rgb[i * 3u + 0u] = std::clamp(rgb[i * 3u + 0u] * inv, 0.0f, 1.0f);
      rgb[i * 3u + 1u] = std::clamp(rgb[i * 3u + 1u] * inv, 0.0f, 1.0f);
      rgb[i * 3u + 2u] = std::clamp(rgb[i * 3u + 2u] * inv, 0.0f, 1.0f);
    } else {
      rgb[i * 3u + 0u] = 0.25f;
      rgb[i * 3u + 1u] = 0.65f;
      rgb[i * 3u + 2u] = 0.95f;
    }
  }

  return extractFromField(field, rgb, nx, ny, nz, domain_min, domain_max, static_cast<float>(iso_level));
}

IsosurfaceMesh3D MarchingIsosurface3D::extractFromField(
    const std::vector<float>& field,
    const std::vector<float>& rgb,
    int nx,
    int ny,
    int nz,
    const std::array<double, 3>& domain_min,
    const std::array<double, 3>& domain_max,
    float iso_level) {
  IsosurfaceMesh3D out;
  if (nx < 3 || ny < 3 || nz < 3) return out;
  const std::size_t nTot = static_cast<std::size_t>(nx * ny * nz);
  if (field.size() < nTot) return out;
  const bool hasRgb = (rgb.size() >= nTot * 3u);

  const float dx = static_cast<float>((domain_max[0] - domain_min[0]) / static_cast<double>(nx - 1));
  const float dy = static_cast<float>((domain_max[1] - domain_min[1]) / static_cast<double>(ny - 1));
  const float dz = static_cast<float>((domain_max[2] - domain_min[2]) / static_cast<double>(nz - 1));
  const float x0 = static_cast<float>(domain_min[0]);
  const float y0 = static_cast<float>(domain_min[1]);
  const float z0 = static_cast<float>(domain_min[2]);

  // Precompute smooth outward field-gradient normals: N = -grad(phi) / |grad(phi)|
  std::vector<float> grad(nTot * 3u, 0.0f);
  for (int iz = 0; iz < nz; ++iz) {
    const int zm = std::max(0, iz - 1);
    const int zp = std::min(nz - 1, iz + 1);
    for (int iy = 0; iy < ny; ++iy) {
      const int ym = std::max(0, iy - 1);
      const int yp = std::min(ny - 1, iy + 1);
      for (int ix = 0; ix < nx; ++ix) {
        const int xm = std::max(0, ix - 1);
        const int xp = std::min(nx - 1, ix + 1);
        float gx = -(field[static_cast<std::size_t>(idx3(xp, iy, iz, nx, ny))] -
                     field[static_cast<std::size_t>(idx3(xm, iy, iz, nx, ny))]);
        float gy = -(field[static_cast<std::size_t>(idx3(ix, yp, iz, nx, ny))] -
                     field[static_cast<std::size_t>(idx3(ix, ym, iz, nx, ny))]);
        float gz = -(field[static_cast<std::size_t>(idx3(ix, iy, zp, nx, ny))] -
                     field[static_cast<std::size_t>(idx3(ix, iy, zm, nx, ny))]);
        const float len = std::sqrt(gx * gx + gy * gy + gz * gz);
        if (len > 1e-6f) {
          gx /= len;
          gy /= len;
          gz /= len;
        } else {
          gx = 0.0f;
          gy = 1.0f;
          gz = 0.0f;
        }
        const std::size_t id = static_cast<std::size_t>(idx3(ix, iy, iz, nx, ny));
        grad[id * 3u + 0u] = gx;
        grad[id * 3u + 1u] = gy;
        grad[id * 3u + 2u] = gz;
      }
    }
  }

  // Canonical Kuhn 6-tetrahedra decomposition sharing the (0 -> 7) cube diagonal
  static constexpr int kTets[6][4] = {
      {0, 5, 1, 6},
      {0, 1, 2, 6},
      {0, 2, 3, 6},
      {0, 3, 7, 6},
      {0, 7, 4, 6},
      {0, 4, 5, 6},
  };
  static constexpr int kCornerOff[8][3] = {
      {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
      {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
  };

  out.positions.reserve(nTot * 6u);
  out.normals.reserve(nTot * 6u);
  out.colors.reserve(nTot * 6u);

  for (int iz = 0; iz < nz - 1; ++iz) {
    for (int iy = 0; iy < ny - 1; ++iy) {
      for (int ix = 0; ix < nx - 1; ++ix) {
        GridVertex c[8];
        int inside = 0;
        for (int k = 0; k < 8; ++k) {
          const int cx = ix + kCornerOff[k][0];
          const int cy = iy + kCornerOff[k][1];
          const int cz = iz + kCornerOff[k][2];
          const std::size_t id = static_cast<std::size_t>(idx3(cx, cy, cz, nx, ny));
          const float val = field[id];
          if (val >= iso_level) ++inside;
          c[k] = {
              x0 + static_cast<float>(cx) * dx,
              y0 + static_cast<float>(cy) * dy,
              z0 + static_cast<float>(cz) * dz,
              grad[id * 3u + 0u],
              grad[id * 3u + 1u],
              grad[id * 3u + 2u],
              hasRgb ? rgb[id * 3u + 0u] : 0.30f,
              hasRgb ? rgb[id * 3u + 1u] : 0.72f,
              hasRgb ? rgb[id * 3u + 2u] : 0.96f,
              val,
          };
        }
        if (inside == 0 || inside == 8) continue;

        for (const auto& t : kTets) {
          GridVertex tv[4] = {c[t[0]], c[t[1]], c[t[2]], c[t[3]]};
          polygonizeTet(out, tv, iso_level);
        }
      }
    }
  }

  return out;
}

#if MS_HAS_PROGRESSIVE_ENGINE
fs::GeometryPtr MarchingIsosurface3D::toPeBufferGeometry(const IsosurfaceMesh3D& mesh) {
  auto g = fs::make<fs::BufferGeometry>();
  updatePeBufferGeometry(*g, mesh);
  return g;
}

void MarchingIsosurface3D::updatePeBufferGeometry(fs::BufferGeometry& geom, const IsosurfaceMesh3D& mesh) {
  if (mesh.positions.empty()) {
    // Provide a single tiny degenerate triangle so WebGL2 draw calls remain valid with zero warnings
    std::vector<float> zeroPos(9, 0.0f);
    std::vector<float> zeroNrm{0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f};
    std::vector<float> zeroCol(9, 0.5f);
    geom.setAttribute("position", fs::attr(std::move(zeroPos), 3));
    geom.setAttribute("normal", fs::attr(std::move(zeroNrm), 3));
    geom.setAttribute("color", fs::attr(std::move(zeroCol), 3));
  } else {
    geom.setAttribute("position", fs::attr(mesh.positions, 3));
    geom.setAttribute("normal", fs::attr(mesh.normals, 3));
    geom.setAttribute("color", fs::attr(mesh.colors, 3));
  }
  geom.computeBoundingSphere();
}
#endif

}  // namespace ms
