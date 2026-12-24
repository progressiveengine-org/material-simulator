// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/engine.h"
#endif

namespace ms {

/// Extracted watertight 3D isosurface mesh (flat triangle list with smooth gradient normals & RGB).
struct IsosurfaceMesh3D {
  std::vector<float> positions;  // 3 floats per vertex
  std::vector<float> normals;    // 3 floats per vertex (unit outward gradient normal)
  std::vector<float> colors;     // 3 floats per vertex (linear/sRGB interpolated)
  std::size_t triangle_count = 0;
  std::size_t vertex_count = 0;
};

/// Watertight 3D Marching Tetrahedra (6-tet cube decomposition) isosurface extractor.
/// Converts 3D MLS-MPM continuum particles, 3D water/ice/steam particles, or volumetric
/// density grids into smooth, hole-free Phong/refractive 3D triangle meshes in real time.
class MarchingIsosurface3D {
 public:
  /// Splats 3D particles (`x,y,z` + `r,g,b`) onto a regular 3D density grid, applies a
  /// 1-pass smoothing kernel, and extracts the smooth isosurface at `iso_level`.
  [[nodiscard]] static IsosurfaceMesh3D extractFromParticles(
      const std::vector<std::array<double, 3>>& positions,
      const std::vector<std::array<double, 3>>& colors,
      const std::array<double, 3>& domain_min,
      const std::array<double, 3>& domain_max,
      int nx,
      int ny,
      int nz,
      double splat_radius,
      double iso_level = 0.35);

  /// Extracts a smooth watertight isosurface directly from a scalar 3D grid `field[ix + nx*(iy + ny*iz)]`
  /// and optional per-voxel RGB array (`rgb.size() == field.size() * 3`).
  [[nodiscard]] static IsosurfaceMesh3D extractFromField(
      const std::vector<float>& field,
      const std::vector<float>& rgb,
      int nx,
      int ny,
      int nz,
      const std::array<double, 3>& domain_min,
      const std::array<double, 3>& domain_max,
      float iso_level);

#if MS_HAS_PROGRESSIVE_ENGINE
  /// Uploads an extracted `IsosurfaceMesh3D` directly into a Progressive Engine `BufferGeometry`.
  [[nodiscard]] static fs::GeometryPtr toPeBufferGeometry(const IsosurfaceMesh3D& mesh);

  /// Updates an existing `BufferGeometry` in-place (reusing vertex arrays when non-empty).
  static void updatePeBufferGeometry(fs::BufferGeometry& geom, const IsosurfaceMesh3D& mesh);
#endif
};

}  // namespace ms
