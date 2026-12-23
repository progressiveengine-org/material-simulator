// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_scene_bridge.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/geometries.h"
#endif

namespace ms {

std::uint32_t safetyFactorToHexColor(double safety_factor, bool crushed) noexcept {
  if (crushed) return 0x484f58u;
  if (safety_factor <= 1.0) return 0xf85149u;
  if (safety_factor <= 2.0) return 0xd29922u;
  if (safety_factor <= 4.0) return 0x3fb950u;
  return 0x238636u;
}

#if MS_HAS_PROGRESSIVE_ENGINE

MasonryWallPeScene buildMasonryWallPEScene(const MasonryWallSimulator& sim) {
  MasonryWallPeScene out{};
  const auto& cfg = sim.config();
  const auto& bricks = sim.bricks();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_masonry_scene";
  out.scene->background = fs::Color(0x0d1117);

  // Studio-style dual lighting for crisp stress-color readability
  auto hemi = fs::hemisphereLight(fs::Color(0xdbe8ff), fs::Color(0x28303b), 0.75);
  auto sun = fs::directionalLight(fs::Color(0xffffff), 1.10);
  sun->position.set(3.5, 5.5, 4.0);
  sun->castShadow = true;
  out.scene->add(hemi);
  out.scene->add(sun);

  const double wall_w = static_cast<double>(cfg.cols) * cfg.brick_length_m;
  const double wall_h = static_cast<double>(cfg.rows) * cfg.brick_height_m;
  const double wall_cx = 0.5 * wall_w + 0.25 * cfg.brick_length_m;
  const double wall_cy = 0.5 * wall_h;

  // Ground foundation slab directly beneath y = 0
  auto ground_geo = fs::boxGeometry(wall_w + 1.5, 0.12, cfg.brick_depth_m + 1.2);
  auto ground_mat = fs::lambert({.color = fs::Color(0x21262d), .name = "foundation_slab"});
  out.ground_slab = fs::make<fs::Mesh>(ground_geo, ground_mat);
  out.ground_slab->name = "foundation_slab";
  out.ground_slab->position.set(wall_cx, -0.06, 0.0);
  out.ground_slab->receiveShadow = true;
  out.scene->add(out.ground_slab);

  // Shared unit brick geometry for all masonry elements
  auto brick_geo = fs::boxGeometry(
      std::max(0.01, cfg.brick_length_m * 0.97),
      std::max(0.01, cfg.brick_height_m * 0.94),
      std::max(0.01, cfg.brick_depth_m));

  out.wall_group = fs::make<fs::Group>();
  out.wall_group->name = "masonry_wall_group";
  out.brick_meshes.reserve(bricks.size());

  for (const auto& b : bricks) {
    const auto hex = safetyFactorToHexColor(b.safety_factor, b.crushed);
    auto mat = fs::lambert({.color = fs::Color(hex)});
    auto mesh = fs::make<fs::Mesh>(brick_geo, mat);
    mesh->name = "brick_r" + std::to_string(b.row) + "_c" + std::to_string(b.col);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.wall_group->add(mesh);
    out.brick_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.wall_group);

  // Live 3D crack segments highlighting ruptured mortar joints
  auto crack_geo = fs::make<fs::BufferGeometry>();
  auto crack_mat = fs::lineBasic({.color = fs::Color(0xff7b72), .name = "broken_mortar_cracks"});
  out.broken_bond_lines = fs::make<fs::LineSegments>(crack_geo, crack_mat);
  out.broken_bond_lines->name = "broken_mortar_cracks";
  out.scene->add(out.broken_bond_lines);

  // Perspective camera framed squarely on the masonry wall for rendering & raycasting
  const double dist = std::max(1.8, std::max(wall_w, wall_h) * 1.45);
  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.05, 100.0);
  out.camera->position.set(wall_cx, wall_cy, dist);
  out.camera->lookAt(wall_cx, wall_cy, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMasonryWallPEScene(out, sim);
  return out;
}

void syncMasonryWallPEScene(MasonryWallPeScene& pe_scene, const MasonryWallSimulator& sim) {
  const auto& bricks = sim.bricks();
  const auto& bonds = sim.bonds();
  const std::size_t count = std::min(pe_scene.brick_meshes.size(), bricks.size());

  for (std::size_t i = 0; i < count; ++i) {
    const auto& b = bricks[i];
    auto& mesh = pe_scene.brick_meshes[i];
    mesh->position.set(b.x_m, b.y_m, 0.0);

    const auto hex = safetyFactorToHexColor(b.safety_factor, b.crushed);
    if (mesh->material) {
      mesh->material->color.setHex(static_cast<double>(hex));
    }
    mesh->userData["safety_factor"] = b.safety_factor;
    mesh->userData["compressive_stress_mpa"] = b.compressive_stress_pa * 1.0e-6;
    mesh->userData["damage"] = b.damage;
    mesh->userData["crushed"] = b.crushed ? 1.0 : 0.0;
  }

  // Update 3D broken mortar bond crack segments slightly in front of the wall face
  if (pe_scene.broken_bond_lines && pe_scene.broken_bond_lines->geometry) {
    const double z_crack = 0.5 * sim.config().brick_depth_m + 0.004;
    std::vector<float> coords;
    coords.reserve(bonds.size() * 6);
    for (const auto& bond : bonds) {
      if (!bond.broken) continue;
      if (bond.brick_a >= bricks.size() || bond.brick_b >= bricks.size()) continue;
      const auto& a = bricks[bond.brick_a];
      const auto& b = bricks[bond.brick_b];
      coords.push_back(static_cast<float>(a.x_m));
      coords.push_back(static_cast<float>(a.y_m));
      coords.push_back(static_cast<float>(z_crack));
      coords.push_back(static_cast<float>(b.x_m));
      coords.push_back(static_cast<float>(b.y_m));
      coords.push_back(static_cast<float>(z_crack));
    }
    const bool has_cracks = !coords.empty();
    auto pos_attr = fs::attr(std::move(coords), 3);
    pos_attr->setDynamic();
    pe_scene.broken_bond_lines->geometry->setAttribute("position", std::move(pos_attr));
    pe_scene.broken_bond_lines->visible = has_cracks;
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

CrtTubePeScene buildCrtBeamPEScene(const CrtTubeSpec& tube, const CrtBeamResult& beam) {
  CrtTubePeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_crt_scene";
  out.scene->background = fs::Color(0x06090f);

  auto light = fs::ambientLight(fs::Color(0xffffff), 0.9);
  out.scene->add(light);

  // Magnetic deflection yoke collar around z in [yoke_start_z, yoke_start_z + yoke_length]
  auto yoke_geo = fs::boxGeometry(0.08, 0.08, std::max(0.01, tube.yoke_length_m));
  auto yoke_mat = fs::lambert({.color = fs::Color(0xb87333), .name = "crt_copper_yoke"});
  out.deflection_yoke = fs::make<fs::Mesh>(yoke_geo, yoke_mat);
  out.deflection_yoke->name = "crt_deflection_yoke";
  out.deflection_yoke->position.set(0.0, 0.0, tube.yoke_start_z_m + 0.5 * tube.yoke_length_m);
  out.scene->add(out.deflection_yoke);

  // P22 phosphor glass faceplate at z = screen_z_m
  auto screen_geo = fs::boxGeometry(
      2.0 * tube.screen_half_width_m,
      2.0 * tube.screen_half_height_m,
      std::max(0.002, tube.faceplate_thickness_m));
  auto screen_mat = fs::lambert({.color = fs::Color(0x16241d), .name = "crt_p22_phosphor_screen"});
  out.phosphor_screen = fs::make<fs::Mesh>(screen_geo, screen_mat);
  out.phosphor_screen->name = "crt_phosphor_screen";
  out.phosphor_screen->position.set(0.0, 0.0, tube.screen_z_m + 0.5 * tube.faceplate_thickness_m);
  out.phosphor_screen->userData["vacuum_faceplate_stress_mpa"] = beam.vacuum_faceplate_stress_mpa;
  out.scene->add(out.phosphor_screen);

  // 3D relativistic electron beam trajectory line
  std::vector<fs::Vector3> traj_pts;
  traj_pts.reserve(beam.trajectory.size());
  for (const auto& pt : beam.trajectory) {
    traj_pts.emplace_back(pt.x_m, pt.y_m, pt.z_m);
  }
  auto beam_geo = fs::make<fs::BufferGeometry>();
  beam_geo->setFromPoints(traj_pts);
  auto beam_mat = fs::lineBasic({.color = fs::Color(0x58f0ff), .name = "crt_electron_beam"});
  out.electron_beam_line = fs::make<fs::Line>(beam_geo, beam_mat);
  out.electron_beam_line->name = "crt_electron_beam";
  out.electron_beam_line->userData["relativistic_beta"] = beam.relativistic_beta;
  out.electron_beam_line->userData["beam_power_w"] = beam.beam_power_w;
  out.electron_beam_line->userData["luminous_flux_lm"] = beam.phosphor_luminous_flux_lm;
  out.scene->add(out.electron_beam_line);

  // Glowing phosphor impact spot
  auto spot_geo = fs::boxGeometry(0.012, 0.012, 0.004);
  auto spot_mat = fs::basic({.color = fs::Color(beam.hit_phosphor_screen ? 0x6dff8c : 0xf85149)});
  out.impact_spot = fs::make<fs::Mesh>(spot_geo, spot_mat);
  out.impact_spot->name = "crt_phosphor_spot";
  out.impact_spot->position.set(beam.landing_x_m, beam.landing_y_m, tube.screen_z_m - 0.002);
  out.impact_spot->visible = beam.hit_phosphor_screen;
  out.scene->add(out.impact_spot);

  out.scene->updateMatrixWorld(true);
  return out;
}

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
