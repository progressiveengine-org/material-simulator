// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "physics/crt_electron_optics_solver.h"
#include "physics/progressive_fracture_solver.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/engine.h"
#endif

namespace ms {

/// Maps brick Safety Factor (SF) and crushed state to an sRGB hex color
/// matching the Material Simulator engineering telemetry ramp.
[[nodiscard]] std::uint32_t safetyFactorToHexColor(double safety_factor, bool crushed) noexcept;

#if MS_HAS_PROGRESSIVE_ENGINE

/// Live 3D Progressive Engine scene graph bound to a `MasonryWallSimulator`.
struct MasonryWallPeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Group> wall_group;
  std::shared_ptr<fs::Mesh> ground_slab;
  std::shared_ptr<fs::Camera> camera;
  std::vector<std::shared_ptr<fs::Mesh>> brick_meshes;
  std::shared_ptr<fs::LineSegments> broken_bond_lines;
};

/// Constructs a complete Progressive Engine 3D scene graph (lights, ground slab,
/// camera, per-brick meshes with shared box geometry and individual SF materials,
/// and live crack-line buffer) from a `MasonryWallSimulator` instance.
[[nodiscard]] MasonryWallPeScene buildMasonryWallPEScene(const MasonryWallSimulator& sim);

/// Synchronizes brick transforms, Safety Factor material colors, `userData`
/// telemetry, broken mortar crack segments, and world matrices in-place.
void syncMasonryWallPEScene(MasonryWallPeScene& pe_scene, const MasonryWallSimulator& sim);

/// Live 3D Progressive Engine scene graph visualizing a Cathode-Ray Tube (CRT)
/// deflection yoke, evacuated phosphor faceplate, and relativistic electron beam.
struct CrtTubePeScene {
  std::shared_ptr<fs::Scene> scene;
  std::shared_ptr<fs::Mesh> deflection_yoke;
  std::shared_ptr<fs::Mesh> phosphor_screen;
  std::shared_ptr<fs::Line> electron_beam_line;
  std::shared_ptr<fs::Mesh> impact_spot;
};

/// Builds a 3D Progressive Engine scene visualizing the simulated CRT electron beam.
[[nodiscard]] CrtTubePeScene buildCrtBeamPEScene(const CrtTubeSpec& tube, const CrtBeamResult& beam);

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
