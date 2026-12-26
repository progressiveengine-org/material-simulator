// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_scene_bridge.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <string>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/geometries.h"
#include "engine/gltf.h"
#include "render/marching_cubes_3d.h"
#include "render/pe_visual_materials.h"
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

void addEngineeringFloorGrid(
    fs::Scene& scene,
    double cx,
    double y_level,
    double cz,
    double half_extent,
    int divisions) {
  const int n = std::clamp(divisions, 2, 40);
  const double ext = std::max(1e-4, half_extent);
  const double step = (2.0 * ext) / static_cast<double>(n);

  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>((n + 1) * 2 + 3) * 6);
  col.reserve(static_cast<std::size_t>((n + 1) * 2 + 3) * 6);

  auto pushSeg = [&](double x0, double y0, double z0, double x1, double y1, double z1, const fs::Color& c) {
    pos.push_back(static_cast<float>(x0));
    pos.push_back(static_cast<float>(y0));
    pos.push_back(static_cast<float>(z0));
    pos.push_back(static_cast<float>(x1));
    pos.push_back(static_cast<float>(y1));
    pos.push_back(static_cast<float>(z1));
    for (int k = 0; k < 2; ++k) {
      col.push_back(static_cast<float>(c.r));
      col.push_back(static_cast<float>(c.g));
      col.push_back(static_cast<float>(c.b));
    }
  };

  const fs::Color grid_minor(0x1f2836u);
  const fs::Color grid_major(0x324156u);
  for (int i = 0; i <= n; ++i) {
    const double d = -ext + static_cast<double>(i) * step;
    const bool center = (i * 2 == n);
    const fs::Color& c = center ? grid_major : grid_minor;
    pushSeg(cx - ext, y_level, cz + d, cx + ext, y_level, cz + d, c);
    pushSeg(cx + d, y_level, cz - ext, cx + d, y_level, cz + ext, c);
  }

  // RGB XYZ Engineering Axis Triad anchored at front-left floor corner
  const double ax_len = ext * 0.24;
  const double ax_x = cx - ext;
  const double ax_y = y_level + ext * 0.004;
  const double ax_z = cz + ext;
  pushSeg(ax_x, ax_y, ax_z, ax_x + ax_len, ax_y, ax_z, fs::Color(0xf85149u));  // +X Red
  pushSeg(ax_x, ax_y, ax_z, ax_x, ax_y + ax_len, ax_z, fs::Color(0x3fb950u));  // +Y Green
  pushSeg(ax_x, ax_y, ax_z, ax_x, ax_y, ax_z - ax_len, fs::Color(0x58a6ffu));  // -Z Blue (depth)

  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  auto mat = fs::lineBasic({.vertexColors = true, .name = "engineering_floor_grid"});
  auto lines = fs::make<fs::LineSegments>(geo, mat);
  lines->name = "engineering_floor_grid";
  scene.add(lines);

  // Subtle dark anodized laboratory bench floor beneath grid to catch real-time PCF shadows
  auto floor_geo = fs::planeGeometry(2.0 * ext, 2.0 * ext);
  fs::MaterialParams fmp{};
  fmp.color = fs::Color(0x161d27u);
  fmp.map = proceduralLabFloorTexture();
  fmp.shininess = 28.0;
  fmp.specular = fs::Color(0x283648u);
  fmp.name = "studio_lab_floor";
  auto floor_mesh = fs::make<fs::Mesh>(floor_geo, fs::phong(fmp));
  floor_mesh->name = "studio_lab_floor";
  floor_mesh->rotation.x = -1.5707963267948966;
  floor_mesh->position.set(cx, y_level - std::max(0.0005, ext * 0.002), cz);
  floor_mesh->receiveShadow = true;
  scene.add(floor_mesh);
}

MasonryWallPeScene buildMasonryWallPEScene(const MasonryWallSimulator& sim) {
  MasonryWallPeScene out{};
  const auto& cfg = sim.config();
  const auto& bricks = sim.bricks();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_masonry_scene";
  out.scene->background = fs::Color(0x0d1117);

  const double wall_w = static_cast<double>(cfg.cols) * cfg.brick_length_m;
  const double wall_h = static_cast<double>(cfg.rows) * cfg.brick_height_m;
  const double wall_cx = 0.5 * wall_w + 0.25 * cfg.brick_length_m;
  const double wall_cy = 0.5 * wall_h;

  // 3-point engineering studio lighting with fitted PCF shadow frustum
  setupStudioLightingRig(*out.scene, wall_cx, wall_cy, 0.0, std::max(wall_w, wall_h) * 0.85, true);

  // Ground foundation slab directly beneath y = 0
  auto ground_geo = fs::boxGeometry(wall_w + 1.5, 0.12, cfg.brick_depth_m + 1.2);
  fs::MaterialParams gmp{};
  gmp.color = fs::Color(0x2c3440u);
  gmp.map = proceduralConcreteMasonryTexture();
  gmp.name = "foundation_slab";
  auto ground_mat = fs::lambert(gmp);
  out.ground_slab = fs::make<fs::Mesh>(ground_geo, ground_mat);
  out.ground_slab->name = "foundation_slab";
  out.ground_slab->position.set(wall_cx, -0.06, 0.0);
  out.ground_slab->receiveShadow = true;
  out.scene->add(out.ground_slab);
  addEngineeringFloorGrid(*out.scene, wall_cx, -0.001, 0.0, std::max(1.4, 0.85 * wall_w), 12);

  // Shared unit brick geometry for all masonry elements
  auto brick_geo = fs::boxGeometry(
      std::max(0.01, cfg.brick_length_m * 0.97),
      std::max(0.01, cfg.brick_height_m * 0.94),
      std::max(0.01, cfg.brick_depth_m));

  out.wall_group = fs::make<fs::Group>();
  out.wall_group->name = "masonry_wall_group";
  out.brick_meshes.reserve(bricks.size());

  auto brick_tex = proceduralConcreteMasonryTexture();
  for (const auto& b : bricks) {
    const auto hex = safetyFactorToHexColor(b.safety_factor, b.crushed);
    fs::MaterialParams bmp{};
    bmp.color = fs::Color(hex);
    bmp.map = brick_tex;
    bmp.shininess = 18.0;
    auto mat = fs::phong(bmp);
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
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.5 * tube.screen_z_m, 0.36, 10);

  out.scene->updateMatrixWorld(true);
  return out;
}

CrtTubePeScene buildColorCrtPEScene(
    const CrtTubeSpec& tube,
    const CrtColorTriadResult& triad,
    const CrtExternalMagnet& magnet) {
  CrtTubePeScene out = buildCrtBeamPEScene(tube, triad.green);
  if (out.electron_beam_line && out.electron_beam_line->material) {
    out.electron_beam_line->material->color.setHex(0x52ff7au);  // Green center gun
  }

  auto addBeam = [&](const CrtBeamResult& b, std::uint32_t hex, const char* nm) {
    std::vector<fs::Vector3> pts;
    pts.reserve(b.trajectory.size());
    for (const auto& pt : b.trajectory) pts.emplace_back(pt.x_m, pt.y_m, pt.z_m);
    auto geo = fs::make<fs::BufferGeometry>();
    geo->setFromPoints(pts);
    auto line = fs::make<fs::Line>(geo, fs::lineBasic({.color = fs::Color(hex), .name = nm}));
    line->name = nm;
    out.scene->add(line);

    if (b.hit_phosphor_screen) {
      auto sp = fs::make<fs::Mesh>(fs::boxGeometry(0.011, 0.011, 0.004), fs::basic({.color = fs::Color(hex)}));
      sp->position.set(b.landing_x_m, b.landing_y_m, tube.screen_z_m - 0.0025);
      out.scene->add(sp);
    }
  };
  addBeam(triad.red, 0xff5252u, "crt_red_gun_beam");
  addBeam(triad.blue, 0x4da6ffu, "crt_blue_gun_beam");

  if (magnet.enabled) {
    // 3D two-pole Neodymium magnet puck (Red N / Blue S) hovering in front of CRT faceplate
    auto n_pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.022, 0.014, 18), fs::phong({.color = fs::Color(0xe53935u), .shininess = 70.0}));
    n_pole->rotation.x = 1.5707963267948966;
    n_pole->position.set(magnet.x_m, magnet.y_m, magnet.z_m + 0.010);
    auto s_pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.022, 0.014, 18), fs::phong({.color = fs::Color(0x1e88e5u), .shininess = 70.0}));
    s_pole->rotation.x = 1.5707963267948966;
    s_pole->position.set(magnet.x_m, magnet.y_m, magnet.z_m + 0.024);
    out.scene->add(n_pole);
    out.scene->add(s_pole);
  }

  out.scene->updateMatrixWorld(true);
  return out;
}

BallisticsPeScene buildBallisticsPEScene(
    const ProjectileSpec& proj,
    const std::vector<ArmorLayerSpec>& stack,
    const TerminalBallisticsResult& result,
    double obliquity_deg) {
  BallisticsPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_ballistics_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.0, 0.0, 0.95, true);

  // Sloped multi-layer armor stack rotated by obliquity_deg around Z
  out.armor_stack_group = fs::make<fs::Group>();
  out.armor_stack_group->name = "armor_stack_group";
  constexpr double kPi = 3.14159265358979323846;
  out.armor_stack_group->rotation.z = obliquity_deg * (kPi / 180.0);

  double total_thick = 0.0;
  for (const auto& ly : stack) total_thick += std::max(0.005, ly.thickness_m);
  double x_cursor = -0.5 * total_thick;
  const double plate_h = 0.65;
  const double plate_d = 0.65;
  auto metal_tex = proceduralBrushedMetalTexture();

  for (std::size_t i = 0; i < stack.size(); ++i) {
    const auto& ly = stack[i];
    const double t = std::max(0.005, ly.thickness_m);
    std::uint32_t hex = 0x526476u;  // Brushed RHA steel default
    if (ly.is_era) hex = 0xb57b14u;
    else if (ly.is_ceramic) hex = 0x388bfdu;
    else if (ly.is_air_gap) hex = 0x1b222cu;
    else if (ly.density_kg_m3 < 2000.0) hex = 0x2ea043u;

    auto geo = fs::boxGeometry(t * 0.96, plate_h, plate_d);
    fs::MaterialParams amp{};
    amp.color = fs::Color(hex);
    amp.map = metal_tex;
    amp.specular = fs::Color(0x8fa8c2u);
    amp.shininess = ly.is_ceramic ? 95.0 : 58.0;
    amp.name = std::string(ly.name);
    auto mat = fs::phong(amp);
    if (!ly.is_air_gap && !ly.is_ceramic) {
      mat->patch = createMetallicIblBumpPatch(0.82, 0.28, 0.42);
      mat->side = fs::Side::Double;
    }
    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = "armor_layer_" + std::to_string(i);
    mesh->position.set(x_cursor + 0.5 * t, 0.0, 0.0);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    mesh->userData["thickness_m"] = ly.thickness_m;
    mesh->userData["density_kg_m3"] = ly.density_kg_m3;
    out.armor_stack_group->add(mesh);
    x_cursor += t;
  }
  out.scene->add(out.armor_stack_group);

  // Incoming projectile rod/shell aligned along +X axis
  const double vis_r = std::max(0.012, 0.5 * proj.caliber_m);
  const double vis_l = std::max(0.06, proj.length_m);
  auto proj_geo = fs::cylinderGeometry(vis_r * 0.65, vis_r, vis_l, 16);
  auto proj_mat = fs::phong({.color = fs::Color(0xf0883e), .shininess = 70.0, .name = "projectile"});
  out.projectile_mesh = fs::make<fs::Mesh>(proj_geo, proj_mat);
  out.projectile_mesh->name = "projectile_mesh";
  out.projectile_mesh->rotation.z = -0.5 * kPi;
  out.projectile_mesh->position.set(-0.5 * total_thick - 0.5 * vis_l - 0.08, 0.0, 0.0);
  out.projectile_mesh->userData["impact_velocity_m_s"] = result.impact_velocity_m_s;
  out.projectile_mesh->userData["penetration_rha_mm"] = result.estimated_penetration_rha_m * 1000.0;
  out.scene->add(out.projectile_mesh);

  // 3D terminal fragment / spall cone / ricochet rays
  std::vector<float> ray_coords;
  const double impact_x = -0.5 * total_thick;
  const double exit_x = 0.5 * total_thick;
  if (result.ricocheted) {
    const double rad = obliquity_deg * (kPi / 180.0);
    ray_coords = {
        static_cast<float>(impact_x), 0.0f, 0.0f,
        static_cast<float>(impact_x + 0.55 * std::cos(-2.0 * rad)),
        static_cast<float>(0.45 * std::abs(std::sin(rad)) + 0.15),
        0.0f,
    };
  } else if (result.perforated) {
    const int n_rays = 16;
    ray_coords.reserve(static_cast<std::size_t>(n_rays) * 6);
    const double cone_half = 0.28;
    for (int k = 0; k < n_rays; ++k) {
      const double phi = (static_cast<double>(k) / static_cast<double>(n_rays)) * 2.0 * kPi;
      const double r_spread = cone_half * (0.45 + 0.55 * static_cast<double>((k % 3) + 1) / 3.0);
      const double len = 0.55;
      ray_coords.push_back(static_cast<float>(exit_x));
      ray_coords.push_back(0.0f);
      ray_coords.push_back(0.0f);
      ray_coords.push_back(static_cast<float>(exit_x + len));
      ray_coords.push_back(static_cast<float>(len * std::tan(r_spread) * std::cos(phi)));
      ray_coords.push_back(static_cast<float>(len * std::tan(r_spread) * std::sin(phi)));
    }
  } else {
    // Stopped / ceramic dwell ejecta cone backward
    const int n_rays = 10;
    ray_coords.reserve(static_cast<std::size_t>(n_rays) * 6);
    for (int k = 0; k < n_rays; ++k) {
      const double phi = (static_cast<double>(k) / static_cast<double>(n_rays)) * 2.0 * kPi;
      const double len = 0.24;
      ray_coords.push_back(static_cast<float>(impact_x));
      ray_coords.push_back(0.0f);
      ray_coords.push_back(0.0f);
      ray_coords.push_back(static_cast<float>(impact_x - len));
      ray_coords.push_back(static_cast<float>(0.14 * std::cos(phi)));
      ray_coords.push_back(static_cast<float>(0.14 * std::sin(phi)));
    }
  }

  auto rays_geo = fs::make<fs::BufferGeometry>();
  rays_geo->setAttribute("position", fs::attr(std::move(ray_coords), 3));
  const std::uint32_t ray_hex = result.perforated ? 0xff7b72u : (result.ricocheted ? 0xe3b341u : 0x79c0ffu);
  out.fragment_rays = fs::make<fs::LineSegments>(rays_geo, fs::lineBasic({.color = fs::Color(ray_hex)}));
  out.fragment_rays->name = "terminal_fragment_rays";
  out.scene->add(out.fragment_rays);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.35, 0.0, 0.90, 10);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.05, 50.0);
  out.camera->position.set(0.10, 0.32, 1.85);
  out.camera->lookAt(0.05, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  out.scene->updateMatrixWorld(true);
  return out;
}

DrivetrainGearPeScene buildDrivetrainGearPEScene(
    const GearPairSpec& gear,
    const GearStressWearResult& res,
    double pinion_angle_rad) {
  DrivetrainGearPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_drivetrain_scene";
  out.scene->background = fs::Color(0x0c1118);

  constexpr double kPi = 3.14159265358979323846;
  const double cos_beta = std::cos(gear.helix_angle_deg * kPi / 180.0);
  const double m_t = gear.module_m / std::max(0.5, cos_beta);
  const double r1 = 0.5 * m_t * static_cast<double>(std::max(6, gear.teeth_pinion));
  const double r2 = 0.5 * m_t * static_cast<double>(std::max(6, gear.teeth_gear));
  const double face_w = std::max(0.01, gear.face_width_m);

  setupStudioLightingRig(*out.scene, 0.5 * (r2 - r1), 0.0, 0.0, std::max(0.24, (r1 + r2) * 1.4), true);
  auto steel_tex = proceduralBrushedMetalTexture();

  auto buildGearWheel = [&](int teeth, double pitch_r, std::uint32_t hex, const std::string& label) {
    auto grp = fs::make<fs::Group>();
    grp->name = label;
    auto body_geo = fs::cylinderGeometry(pitch_r * 0.90, pitch_r * 0.90, face_w, 28);
    fs::MaterialParams gmp{};
    gmp.color = fs::Color(hex);
    gmp.map = steel_tex;
    gmp.specular = fs::Color(0xaec4dcu);
    gmp.shininess = 96.0;
    auto body_mat = fs::phong(gmp);
    body_mat->patch = createMetallicIblBumpPatch(0.88, 0.20, 0.36);
    body_mat->side = fs::Side::Double;
    auto body = fs::make<fs::Mesh>(body_geo, body_mat);
    body->rotation.x = 0.5 * kPi;
    body->castShadow = true;
    body->receiveShadow = true;
    grp->add(body);

    const int n_teeth = std::clamp(teeth, 6, 80);
    auto tooth_geo = fs::boxGeometry(1.7 * gear.module_m, 1.3 * gear.module_m, face_w * 0.96);
    for (int i = 0; i < n_teeth; ++i) {
      const double a = (static_cast<double>(i) / static_cast<double>(n_teeth)) * 2.0 * kPi;
      auto tooth = fs::make<fs::Mesh>(tooth_geo, body_mat);
      tooth->position.set(pitch_r * std::cos(a), pitch_r * std::sin(a), 0.0);
      tooth->rotation.z = a;
      tooth->castShadow = true;
      grp->add(tooth);
    }
    return grp;
  };

  const std::uint32_t pinion_hex = res.root_fracture_risk ? 0xc93c37u : 0x586675u;
  out.pinion_group = buildGearWheel(gear.teeth_pinion, r1, pinion_hex, "pinion_gear");
  out.pinion_group->position.set(-r1, 0.0, 0.0);
  out.scene->add(out.pinion_group);

  out.wheel_group = buildGearWheel(gear.teeth_gear, r2, 0x3b4654u, "driven_ring_gear");
  out.wheel_group->position.set(r2, 0.0, 0.0);
  out.scene->add(out.wheel_group);

  // Glowing Hertzian contact & Blok flash-temperature indicator sphere at pitch point (0, 0, 0)
  const std::uint32_t flash_hex = res.scuffing_risk ? 0xff453au : (res.blok_flash_temp_rise_k > 60.0 ? 0xf0883eu : 0x3fb950u);
  auto flash_geo = fs::sphereGeometry(std::max(0.008, 2.2 * gear.module_m), 16, 12);
  auto flash_mat = fs::basic({.color = fs::Color(flash_hex), .name = "hertz_flash_zone"});
  out.contact_flash_mesh = fs::make<fs::Mesh>(flash_geo, flash_mat);
  out.contact_flash_mesh->name = "hertz_flash_zone";
  out.contact_flash_mesh->position.set(0.0, 0.0, 0.5 * face_w + 0.004);
  out.contact_flash_mesh->userData["hertz_pressure_mpa"] = res.hertz_contact_pressure_pa * 1e-6;
  out.contact_flash_mesh->userData["peak_temp_k"] = res.peak_contact_temp_k;
  out.scene->add(out.contact_flash_mesh);
  addEngineeringFloorGrid(*out.scene, 0.5 * (r2 - r1), -std::max(r1, r2) - 0.025, 0.0, std::max(0.24, (r1 + r2) * 1.4), 10);

  const double span = (r1 + r2) * 2.2;
  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(0.5 * (r2 - r1), 0.04, std::max(0.28, span * 1.35));
  out.camera->lookAt(0.5 * (r2 - r1), 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncDrivetrainGearPEScene(out, gear, pinion_angle_rad);
  return out;
}

void syncDrivetrainGearPEScene(
    DrivetrainGearPeScene& pe_scene,
    const GearPairSpec& gear,
    double pinion_angle_rad) {
  const double ratio = static_cast<double>(std::max(1, gear.teeth_pinion)) /
                       static_cast<double>(std::max(1, gear.teeth_gear));
  if (pe_scene.pinion_group) {
    pe_scene.pinion_group->rotation.z = pinion_angle_rad;
  }
  if (pe_scene.wheel_group) {
    pe_scene.wheel_group->rotation.z = -pinion_angle_rad * ratio;
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

ContinuumFem2DPeScene buildContinuumFem2DPEScene(
    const ContinuumFem2DSolver& sim,
    double displacement_exaggeration) {
  ContinuumFem2DPeScene out{};
  const auto& cfg = sim.config();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_continuum_fem_scene";
  out.scene->background = fs::Color(0x0c1118);

  out.scene->add(fs::hemisphereLight(fs::Color(0xe6f0ff), fs::Color(0x28323e), 0.85));
  auto sun = fs::directionalLight(fs::Color(0xffffff), 1.0);
  sun->position.set(1.2, 1.8, 2.5);
  out.scene->add(sun);

  // Clamped support wall behind x = 0
  auto wall_geo = fs::boxGeometry(0.18, cfg.height_m * 3.2, std::max(0.12, cfg.depth_m * 0.25));
  auto wall_mat = fs::lambert({.color = fs::Color(0x30363d), .name = "cantilever_anchor_wall"});
  out.anchor_wall = fs::make<fs::Mesh>(wall_geo, wall_mat);
  out.anchor_wall->name = "cantilever_anchor_wall";
  out.anchor_wall->position.set(-0.09, 0.5 * cfg.height_m, 0.0);
  out.scene->add(out.anchor_wall);

  // Dynamic vertex-colored continuum FEM mesh
  auto mesh_geo = fs::make<fs::BufferGeometry>();
  auto mesh_mat = fs::basic({.vertexColors = true, .side = fs::Side::Double, .name = "continuum_fem_stress_mat"});
  out.continuum_mesh = fs::make<fs::Mesh>(mesh_geo, mesh_mat);
  out.continuum_mesh->name = "continuum_fem_mesh";
  out.scene->add(out.continuum_mesh);
  addEngineeringFloorGrid(*out.scene, 0.45 * cfg.length_m, -0.25 * cfg.length_m, 0.0, std::max(0.9, 0.85 * cfg.length_m), 10);

  const double cx = 0.45 * cfg.length_m;
  const double cy = 0.45 * cfg.height_m;
  const double dist = std::max(1.2, cfg.length_m * 1.45);
  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.02, 50.0);
  out.camera->position.set(cx, cy, dist);
  out.camera->lookAt(cx, cy, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncContinuumFem2DPEScene(out, sim, displacement_exaggeration);
  return out;
}

void syncContinuumFem2DPEScene(
    ContinuumFem2DPeScene& pe_scene,
    const ContinuumFem2DSolver& sim,
    double displacement_exaggeration) {
  if (!pe_scene.continuum_mesh || !pe_scene.continuum_mesh->geometry) return;
  const auto& nodes = sim.nodes();
  const auto& elems = sim.elements();
  const double exag = std::max(1.0, displacement_exaggeration);

  std::vector<float> pos;
  std::vector<float> norm;
  std::vector<float> col;
  pos.reserve(elems.size() * 9);
  norm.reserve(elems.size() * 9);
  col.reserve(elems.size() * 9);

  for (const auto& el : elems) {
    // Physically open the crack by omitting completely severed (D >= 0.99) elements
    if (el.fractured) continue;
    // Map element fracture damage & Safety Factor to linear sRGB vertex color
    std::uint32_t hex = safetyFactorToHexColor(el.safety_factor, false);
    if (el.damage > 0.15) {
      hex = 0xf85149u;  // Active cohesive crack process zone
    }
    const fs::Color c(hex);
    for (int v = 0; v < 3; ++v) {
      const auto& nd = nodes[el.nodes[static_cast<std::size_t>(v)]];
      const double vx = nd.x0 + (nd.x - nd.x0) * exag;
      const double vy = nd.y0 + (nd.y - nd.y0) * exag;
      pos.push_back(static_cast<float>(vx));
      pos.push_back(static_cast<float>(vy));
      pos.push_back(0.02f);
      norm.push_back(0.0f);
      norm.push_back(0.0f);
      norm.push_back(1.0f);
      col.push_back(static_cast<float>(c.r));
      col.push_back(static_cast<float>(c.g));
      col.push_back(static_cast<float>(c.b));
    }
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto norm_attr = fs::attr(std::move(norm), 3);
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();

  pe_scene.continuum_mesh->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.continuum_mesh->geometry->setAttribute("normal", std::move(norm_attr));
  pe_scene.continuum_mesh->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

namespace {

fs::Color thermalPaletteColor(double temp_k, double ambient_k, double melt_k) noexcept {
  const double denom = std::max(50.0, melt_k - ambient_k);
  const double u = std::clamp((temp_k - ambient_k) / denom, 0.0, 1.2);
  // Iron-bow thermal palette: slate -> purple-blue -> crimson -> amber -> white-hot melt pool
  if (u >= 1.0) {
    return fs::Color(0xfff6d6u);
  }
  if (u < 0.25) {
    const double t = u / 0.25;
    return fs::Color(0x161b26u).lerp(fs::Color(0x284b9au), t);
  }
  if (u < 0.55) {
    const double t = (u - 0.25) / 0.30;
    return fs::Color(0x284b9au).lerp(fs::Color(0xd9383au), t);
  }
  const double t = (u - 0.55) / 0.45;
  return fs::Color(0xd9383au).lerp(fs::Color(0xffc83du), t);
}

}  // namespace

ThermomechanicalPeScene buildThermomechanicalPEScene(const CoupledThermomechanical2DSolver& sim) {
  ThermomechanicalPeScene out{};
  const auto& cfg = sim.config();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_thermomechanical_scene";
  out.scene->background = fs::Color(0x090d14);

  out.scene->add(fs::ambientLight(fs::Color(0xffffff), 1.0));

  auto plate_geo = fs::make<fs::BufferGeometry>();
  auto plate_mat = fs::basic({.vertexColors = true, .side = fs::Side::Double, .name = "thermal_plate_mat"});
  out.plate_mesh = fs::make<fs::Mesh>(plate_geo, plate_mat);
  out.plate_mesh->name = "thermal_plate_mesh";
  out.scene->add(out.plate_mesh);

  // Glowing focused laser / soldering energy beam striking the plate surface
  const double beam_h = std::max(0.025, 0.6 * cfg.width_m);
  auto beam_geo = fs::cylinderGeometry(cfg.spot_radius_m * 0.45, cfg.spot_radius_m * 0.9, beam_h, 14);
  auto beam_mat = fs::basic({.color = fs::Color(0x58f0ff), .name = "focused_laser_beam"});
  out.laser_beam_mesh = fs::make<fs::Mesh>(beam_geo, beam_mat);
  out.laser_beam_mesh->name = "focused_laser_beam";
  out.laser_beam_mesh->rotation.x = 0.5 * 3.14159265358979323846;
  out.scene->add(out.laser_beam_mesh);
  addEngineeringFloorGrid(*out.scene, 0.5 * cfg.width_m, -0.002, 0.0, std::max(0.04, 0.85 * cfg.width_m), 10);

  const double cx = 0.5 * cfg.width_m;
  const double cy = 0.5 * cfg.height_m;
  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.002, 5.0);
  out.camera->position.set(cx, cy - 0.55 * cfg.height_m, std::max(0.06, cfg.width_m * 1.25));
  out.camera->lookAt(cx, cy, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncThermomechanicalPEScene(out, sim);
  return out;
}

void syncThermomechanicalPEScene(
    ThermomechanicalPeScene& pe_scene,
    const CoupledThermomechanical2DSolver& sim) {
  if (!pe_scene.plate_mesh || !pe_scene.plate_mesh->geometry) return;
  const auto& cfg = sim.config();
  const auto& temps = sim.temperaturesK();
  const int nx = cfg.nx;
  const int ny = cfg.ny;
  const double dx = cfg.width_m / static_cast<double>(nx);
  const double dy = cfg.height_m / static_cast<double>(ny);

  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(nx * ny) * 18);
  col.reserve(static_cast<std::size_t>(nx * ny) * 18);

  auto pushTri = [&](double x0, double y0, double x1, double y1, double x2, double y2, const fs::Color& c) {
    pos.push_back(static_cast<float>(x0)); pos.push_back(static_cast<float>(y0)); pos.push_back(0.0f);
    pos.push_back(static_cast<float>(x1)); pos.push_back(static_cast<float>(y1)); pos.push_back(0.0f);
    pos.push_back(static_cast<float>(x2)); pos.push_back(static_cast<float>(y2)); pos.push_back(0.0f);
    for (int k = 0; k < 3; ++k) {
      col.push_back(static_cast<float>(c.r));
      col.push_back(static_cast<float>(c.g));
      col.push_back(static_cast<float>(c.b));
    }
  };

  for (int iy = 0; iy < ny; ++iy) {
    const double y0 = static_cast<double>(iy) * dy;
    const double y1 = y0 + dy;
    for (int ix = 0; ix < nx; ++ix) {
      const double x0 = static_cast<double>(ix) * dx;
      const double x1 = x0 + dx;
      const std::size_t id = static_cast<std::size_t>(iy * nx + ix);
      const fs::Color c = thermalPaletteColor(temps[id], cfg.ambient_temp_k, cfg.melt_temp_k);
      pushTri(x0, y0, x1, y0, x1, y1, c);
      pushTri(x0, y0, x1, y1, x0, y1, c);
    }
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.plate_mesh->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.plate_mesh->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.laser_beam_mesh) {
    const double beam_h = std::max(0.025, 0.6 * cfg.width_m);
    pe_scene.laser_beam_mesh->position.set(cfg.beam_x_m, cfg.beam_y_m, 0.5 * beam_h);
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

MpmParticlesPeScene buildMpmParticlePEScene(const MlsMpm2DSolver& sim) {
  MpmParticlesPeScene out{};
  const double dom = sim.config().domain_size_m;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_mpm_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::ambientLight(fs::Color(0xffffff), 1.0));

  // Rigid brushed-steel anvil floor plate at domain bottom
  auto anvil_geo = fs::boxGeometry(dom, 0.008, 0.06);
  fs::MaterialParams amp{};
  amp.color = fs::Color(0x3a4350u);
  amp.map = proceduralBrushedMetalTexture();
  amp.shininess = 70.0;
  amp.name = "mpm_rigid_anvil";
  auto anvil_mat = fs::phong(amp);
  out.anvil_plate = fs::make<fs::Mesh>(anvil_geo, anvil_mat);
  out.anvil_plate->position.set(0.5 * dom, 0.006, 0.0);
  out.anvil_plate->receiveShadow = true;
  out.scene->add(out.anvil_plate);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(9.5, 1.35, "mpm_plastic_particles");
  out.particle_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.particle_cloud->name = "mpm_particle_cloud";
  out.scene->add(out.particle_cloud);
  addEngineeringFloorGrid(*out.scene, 0.5 * dom, 0.001, 0.0, 0.65 * dom, 10);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.5 * dom, 0.32 * dom, dom * 1.15);
  out.camera->lookAt(0.5 * dom, 0.28 * dom, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMpmParticlePEScene(out, sim);
  return out;
}

void syncMpmParticlePEScene(MpmParticlesPeScene& pe_scene, const MlsMpm2DSolver& sim) {
  if (!pe_scene.particle_cloud || !pe_scene.particle_cloud->geometry) return;
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(pts.size() * 3);
  col.reserve(pts.size() * 3);

  for (const auto& p : pts) {
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(0.0f);
    fs::Color c(0x58a6ffu);
    if (p.fractured) {
      c = fs::Color(0xff453au);
    } else if (p.equiv_plastic_strain > 0.01) {
      const double u = std::clamp(p.equiv_plastic_strain / 0.35, 0.0, 1.0);
      c = fs::Color(0x58a6ffu).lerp(fs::Color(0xff9f43u), u);
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.particle_cloud->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

RcSlabPeScene buildRcSlabPEScene(const RcSlabSpec& spec, const RcSlabResult& res) {
  RcSlabPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_rc_slab_scene";
  out.scene->background = fs::Color(0x0b1018);

  out.scene->add(fs::hemisphereLight(fs::Color(0xe6f0ff), fs::Color(0x28303b), 0.75));
  auto sun = fs::directionalLight(fs::Color(0xffffff), 1.05);
  sun->position.set(2.5, 4.0, 3.0);
  out.scene->add(sun);

  const double L = std::max(0.2, spec.span_m);
  const double b = std::max(0.2, spec.width_m);
  const double h = std::max(0.06, spec.thickness_m);

  // Concrete slab colored by safety factor / CDP tension damage
  const std::uint32_t slab_hex = res.collapsed ? 0xf85149u : (res.cracked ? 0xd29922u : 0x8b949eu);
  auto slab_geo = fs::boxGeometry(L, h, b);
  auto slab_mat = fs::lambert({.color = fs::Color(slab_hex), .name = "rc_concrete_slab"});
  out.concrete_slab = fs::make<fs::Mesh>(slab_geo, slab_mat);
  out.concrete_slab->position.set(0.5 * L, 0.5 * h, 0.0);
  out.concrete_slab->userData["safety_factor"] = res.safety_factor;
  out.concrete_slab->userData["cdp_tension_damage"] = res.cdp_tension_damage;
  out.concrete_slab->userData["crack_width_mm"] = res.crack_width_mm;
  out.scene->add(out.concrete_slab);

  // Tension-zone B500B steel rebar longitudinal bars (top zone for cantilever, bottom for simple span)
  out.rebar_group = fs::make<fs::Group>();
  out.rebar_group->name = "rc_rebar_cage";
  const int n_bars = std::max(2, static_cast<int>(std::round(b / std::max(0.05, spec.rebar_spacing_m))));
  const double bar_r = std::max(0.003, 0.5 * spec.rebar_diameter_m);
  const double bar_y = spec.is_cantilever
      ? std::max(0.02, h - spec.cover_m - bar_r)
      : std::min(h - 0.02, spec.cover_m + bar_r);
  auto bar_geo = fs::cylinderGeometry(bar_r, bar_r, L * 0.96, 10);
  auto bar_mat = fs::phong({.color = fs::Color(0xc9d1d9u), .shininess = 60.0, .name = "b500b_rebar"});
  constexpr double kHalfPi = 1.5707963267948966;

  for (int i = 0; i < n_bars; ++i) {
    const double u = (n_bars > 1) ? (static_cast<double>(i) / static_cast<double>(n_bars - 1)) : 0.5;
    const double z_pos = -0.45 * b + u * (0.90 * b);
    auto bar = fs::make<fs::Mesh>(bar_geo, bar_mat);
    bar->name = "rebar_" + std::to_string(i);
    bar->rotation.z = kHalfPi;
    bar->position.set(0.5 * L, bar_y, z_pos);
    out.rebar_group->add(bar);
  }
  out.scene->add(out.rebar_group);

  // Flexural crack lines near cantilever root (or midspan) when M_ed > M_cr
  auto crack_geo = fs::make<fs::BufferGeometry>();
  std::vector<float> coords;
  if (res.cracked) {
    const int n_cracks = 4;
    for (int k = 0; k < n_cracks; ++k) {
      const float x_c = static_cast<float>(spec.is_cantilever ? (0.06 * L + k * 0.08 * L) : (0.35 * L + k * 0.10 * L));
      const float y_top = static_cast<float>(h + 0.003);
      const float y_bot = static_cast<float>(std::max(0.0, h * (1.0 - 0.65 * res.cdp_tension_damage)));
      const float z_face = static_cast<float>(0.5 * b + 0.003);
      coords.push_back(x_c); coords.push_back(y_top); coords.push_back(z_face);
      coords.push_back(x_c); coords.push_back(y_bot); coords.push_back(z_face);
    }
  }
  auto pos_attr = fs::attr(std::move(coords), 3);
  crack_geo->setAttribute("position", std::move(pos_attr));
  auto crack_mat = fs::lineBasic({.color = fs::Color(0xff7b72u), .name = "rc_cdp_cracks"});
  out.crack_lines = fs::make<fs::LineSegments>(crack_geo, crack_mat);
  out.crack_lines->visible = res.cracked;
  out.scene->add(out.crack_lines);
  addEngineeringFloorGrid(*out.scene, 0.5 * L, -0.04, 0.0, std::max(1.2, 0.85 * L), 10);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.05, 50.0);
  out.camera->position.set(0.5 * L, 0.65 * L, std::max(1.8, L * 1.4));
  out.camera->lookAt(0.5 * L, 0.5 * h, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  out.scene->updateMatrixWorld(true);
  return out;
}

MillingWorkpiecePeScene buildMillingWorkpiecePEScene(const MetalMillingWorkpieceSolver& sim) {
  MillingWorkpiecePeScene out{};
  const double W = sim.widthM();
  const double H = sim.initialHeightM();
  const auto& heights = sim.surfaceHeightsM();
  const auto& temps = sim.surfaceTempsK();
  const std::size_t n = heights.size();
  const double dx = W / static_cast<double>(std::max<std::size_t>(1, n));

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_milling_workpiece_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::hemisphereLight(fs::Color(0xe6f0ff), fs::Color(0x28303b), 0.85));
  auto key = fs::directionalLight(fs::Color(0xffffff), 1.10);
  key->position.set(0.10, 0.12, 0.14);
  out.scene->add(key);

  // Machined metal billet extruded profile colored by surface cutting heat
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(n * 18);
  col.reserve(n * 18);
  for (std::size_t i = 0; i < n; ++i) {
    const float x0 = static_cast<float>(static_cast<double>(i) * dx);
    const float x1 = static_cast<float>(static_cast<double>(i + 1) * dx);
    const float y1 = static_cast<float>(heights[i]);
    const fs::Color c = thermalPaletteColor(temps[i], PhysicalInvariants::kDefaultAmbientK, 1200.0);
    const float verts[6][3] = {
        {x0, 0.0f, 0.0f}, {x1, 0.0f, 0.0f}, {x1, y1, 0.0f},
        {x0, 0.0f, 0.0f}, {x1, y1, 0.0f}, {x0, y1, 0.0f},
    };
    for (int v = 0; v < 6; ++v) {
      pos.push_back(verts[v][0]); pos.push_back(verts[v][1]); pos.push_back(verts[v][2]);
      col.push_back(static_cast<float>(c.r)); col.push_back(static_cast<float>(c.g)); col.push_back(static_cast<float>(c.b));
    }
  }
  auto wp_geo = fs::make<fs::BufferGeometry>();
  wp_geo->setAttribute("position", fs::attr(std::move(pos), 3));
  wp_geo->setAttribute("color", fs::attr(std::move(col), 3));
  auto wp_mat = fs::basic({.vertexColors = true, .side = fs::Side::Double, .name = "machined_metal_billet"});
  out.workpiece_mesh = fs::make<fs::Mesh>(wp_geo, wp_mat);
  out.scene->add(out.workpiece_mesh);

  // Minimal phantom end-mill flute silhouette (no machine frame modeled)
  const double tool_h = 0.028;
  auto tool_geo = fs::cylinderGeometry(sim.toolRadiusM(), sim.toolRadiusM(), tool_h, 16);
  auto tool_mat = fs::phong({.color = fs::Color(0x58f0ffu), .shininess = 80.0, .name = "phantom_end_mill"});
  out.phantom_cutter = fs::make<fs::Mesh>(tool_geo, tool_mat);
  out.phantom_cutter->position.set(sim.toolX(), sim.toolBottomY() + 0.5 * tool_h, 0.0);
  out.scene->add(out.phantom_cutter);

  // Glowing curling chips and pyrophoric sparks cloud
  std::vector<float> cpos;
  std::vector<float> ccol;
  for (const auto& ch : sim.chips()) {
    cpos.push_back(static_cast<float>(ch.x_m));
    cpos.push_back(static_cast<float>(ch.y_m));
    cpos.push_back(0.002f);
    const fs::Color cc = ch.is_spark ? fs::Color(0xfff4b8u) : thermalPaletteColor(ch.temperature_k, 293.15, 1100.0);
    ccol.push_back(static_cast<float>(cc.r));
    ccol.push_back(static_cast<float>(cc.g));
    ccol.push_back(static_cast<float>(cc.b));
  }
  auto cgeo = fs::make<fs::BufferGeometry>();
  cgeo->setAttribute("position", fs::attr(std::move(cpos), 3));
  cgeo->setAttribute("color", fs::attr(std::move(ccol), 3));
  auto cmat = fs::pointsMaterial({.vertexColors = true, .name = "milling_chips_sparks"});
  cmat->size = 5.0;
  cmat->sizeAttenuation = false;
  out.chip_spark_cloud = fs::make<fs::Points>(cgeo, cmat);
  out.scene->add(out.chip_spark_cloud);

  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.005, 5.0);
  out.camera->position.set(0.5 * W, 0.65 * H, W * 1.15);
  out.camera->lookAt(0.5 * W, 0.55 * H, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  out.scene->updateMatrixWorld(true);
  return out;
}

MpmMetalCuttingPeScene buildMpmMetalCuttingPEScene(const MlsMpmMetalCuttingSolver& sim) {
  MpmMetalCuttingPeScene out{};
  const double dom = sim.config().domain_size_m;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_mpm_cutting_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::hemisphereLight(fs::Color(0xdbe8ff), fs::Color(0x202830), 0.85));
  auto sun = fs::directionalLight(fs::Color(0xffffff), 1.10);
  sun->position.set(dom, dom * 1.4, dom * 1.2);
  out.scene->add(sun);

  // Vise clamping fixture slab beneath workpiece
  auto vise_geo = fs::boxGeometry(dom * 0.72, 0.0018, 0.008);
  auto vise_mat = fs::lambert({.color = fs::Color(0x2d333b), .name = "cutting_vise_base"});
  out.vise_base = fs::make<fs::Mesh>(vise_geo, vise_mat);
  out.vise_base->position.set(0.0105, sim.billetBottomY() - 0.0010, 0.0);
  out.scene->add(out.vise_base);
  addEngineeringFloorGrid(*out.scene, 0.011, sim.billetBottomY() - 0.0020, 0.0, 0.012, 12);

  // Minimal translucent phantom cutting tool silhouette (ZERO CNC machine frame modeled!)
  out.phantom_tool_group = fs::make<fs::Group>();
  out.phantom_tool_group->name = "phantom_cutting_tool_group";
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDeg = kPi / 180.0;

  auto hub_mat = fs::phong({
      .color = fs::Color(0x58f0ffu),
      .transparent = true,
      .opacity = 0.42,
      .shininess = 90.0,
      .name = "phantom_tool_hub",
  });
  auto flute_mat = fs::phong({
      .color = fs::Color(0xa6f6ffu),
      .transparent = true,
      .opacity = 0.72,
      .shininess = 110.0,
      .name = "phantom_flute_blade",
  });

  if (sim.config().tool_mode == CuttingToolMode::RotatingEndMill4Flute) {
    const double r_outer = sim.config().tool_radius_m;
    const double r_core = 0.48 * r_outer;
    const double depth_z = 0.0052;
    auto core_geo = fs::cylinderGeometry(r_core, r_core, depth_z, 20);
    auto core_mesh = fs::make<fs::Mesh>(core_geo, hub_mat);
    core_mesh->name = "phantom_endmill_core";
    core_mesh->rotation.x = 0.5 * kPi;
    out.phantom_tool_group->add(core_mesh);

    const int n_flutes = std::max(2, sim.config().flute_count);
    const double blade_len = std::max(0.0006, r_outer - 0.35 * r_outer);
    const double blade_thick = std::max(0.00035, 0.22 * r_outer);
    auto blade_geo = fs::boxGeometry(blade_len, blade_thick, depth_z * 1.04);
    for (int f = 0; f < n_flutes; ++f) {
      const double a = (static_cast<double>(f) / static_cast<double>(n_flutes)) * 2.0 * kPi;
      const double r_mid = 0.35 * r_outer + 0.5 * blade_len;
      auto blade = fs::make<fs::Mesh>(blade_geo, flute_mat);
      blade->name = "phantom_flute_" + std::to_string(f);
      blade->position.set(r_mid * std::cos(a), r_mid * std::sin(a), 0.0);
      blade->rotation.z = a + 0.16;
      out.phantom_tool_group->add(blade);
    }
  } else {
    auto wedge_geo = fs::boxGeometry(0.0046, 0.0075, 0.0044);
    auto wedge = fs::make<fs::Mesh>(wedge_geo, hub_mat);
    wedge->name = "phantom_cutting_wedge";
    wedge->rotation.z = -sim.config().rake_angle_deg * kDeg;
    out.phantom_tool_group->add(wedge);
  }
  out.scene->add(out.phantom_tool_group);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(10.5, 1.85, "mpm_cutting_chips");
  out.particle_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.scene->add(out.particle_cloud);

  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.001, 2.0);
  out.camera->position.set(0.0115, 0.0085, 0.025);
  out.camera->lookAt(0.0115, 0.0070, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMpmMetalCuttingPEScene(out, sim);
  return out;
}

void syncMpmMetalCuttingPEScene(MpmMetalCuttingPeScene& pe_scene, const MlsMpmMetalCuttingSolver& sim) {
  if (!pe_scene.particle_cloud || !pe_scene.particle_cloud->geometry) return;
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(pts.size() * 3);
  col.reserve(pts.size() * 3);

  for (const auto& p : pts) {
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(0.0f);
    fs::Color c = thermalPaletteColor(p.temperature_k, PhysicalInvariants::kDefaultAmbientK, 1150.0);
    if (p.is_spark) {
      c = fs::Color(0xfff5c0u);
    } else if (p.equiv_plastic_strain < 0.05) {
      c = fs::Color(0x8b9db0u);
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.particle_cloud->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.phantom_tool_group) {
    if (sim.config().tool_mode == CuttingToolMode::RotatingEndMill4Flute) {
      pe_scene.phantom_tool_group->position.set(sim.toolCenterX(), sim.toolCenterY(), 0.0);
      pe_scene.phantom_tool_group->rotation.z = sim.toolAngleRad();
    } else {
      pe_scene.phantom_tool_group->position.set(sim.toolTipX() + 0.0028, sim.toolTipY() + 0.0036, 0.0);
      pe_scene.phantom_tool_group->rotation.z = 0.0;
    }
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

HydraulicPressPeScene buildHydraulicPressPEScene(
    const HydraulicPressSpecimenSolver& sim,
    const HydraulicPressConfig& cfg) {
  HydraulicPressPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_press_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.06, 0.0, 0.28, true);

  addEngineeringFloorGrid(*out.scene, 0.0, -0.028, 0.0, 0.24, 12);

  // Heavy lower brushed-steel anvil block resting below y = 0
  auto metal_tex = proceduralBrushedMetalTexture();
  auto anvil_geo = fs::boxGeometry(0.18, 0.028, 0.18);
  fs::MaterialParams avp{};
  avp.color = fs::Color(0x3b4450u);
  avp.map = metal_tex;
  avp.specular = fs::Color(0x90a8c0u);
  avp.shininess = 72.0;
  avp.name = "press_lower_anvil";
  auto anvil_mat = fs::phong(avp);
  out.lower_anvil = fs::make<fs::Mesh>(anvil_geo, anvil_mat);
  out.lower_anvil->name = "press_lower_anvil";
  out.lower_anvil->position.set(0.0, -0.014, 0.0);
  out.lower_anvil->castShadow = true;
  out.lower_anvil->receiveShadow = true;
  out.scene->add(out.lower_anvil);

  // Upper moving hydraulic platen + cylinder ram
  auto platen_geo = fs::boxGeometry(0.18, 0.026, 0.18);
  fs::MaterialParams plp{};
  plp.color = fs::Color(0x525c68u);
  plp.map = metal_tex;
  plp.specular = fs::Color(0xa0b6ccu);
  plp.shininess = 80.0;
  plp.name = "press_upper_platen";
  auto platen_mat = fs::phong(plp);
  out.upper_platen = fs::make<fs::Mesh>(platen_geo, platen_mat);
  out.upper_platen->name = "press_upper_platen";
  out.upper_platen->castShadow = true;
  out.upper_platen->receiveShadow = true;
  out.scene->add(out.upper_platen);

  auto ram_geo = fs::cylinderGeometry(0.036, 0.036, 0.16, 24);
  fs::MaterialParams rmp{};
  rmp.color = fs::Color(0x96a4b4u);
  rmp.map = metal_tex;
  rmp.specular = fs::Color(0xe6f0ffu);
  rmp.shininess = 120.0;
  rmp.name = "press_hydraulic_ram";
  auto ram_mat = fs::phong(rmp);
  out.upper_ram = fs::make<fs::Mesh>(ram_geo, ram_mat);
  out.upper_ram->name = "press_hydraulic_ram";
  out.upper_ram->castShadow = true;
  out.scene->add(out.upper_ram);

  // Cylindrical material specimen scaled dynamically in syncHydraulicPressPEScene
  auto spec_geo = fs::cylinderGeometry(cfg.specimen_radius_m, cfg.specimen_radius_m, cfg.specimen_height_m, 32);
  fs::MaterialParams spp{};
  spp.color = fs::Color(0x6ea8feu);
  spp.map = metal_tex;
  spp.specular = fs::Color(0xc8dcf0u);
  spp.shininess = 90.0;
  spp.name = "press_specimen";
  auto spec_mat = fs::phong(spp);
  out.specimen_mesh = fs::make<fs::Mesh>(spec_geo, spec_mat);
  out.specimen_mesh->name = "press_specimen";
  out.specimen_mesh->castShadow = true;
  out.specimen_mesh->receiveShadow = true;
  out.scene->add(out.specimen_mesh);

  // Brittle shatter fragments group (visible when specimen fractures/shatters)
  out.shard_group = fs::make<fs::Group>();
  out.shard_group->name = "press_shatter_shards";
  auto shard_geo = fs::boxGeometry(cfg.specimen_radius_m * 0.65, cfg.specimen_height_m * 0.42, cfg.specimen_radius_m * 0.55);
  auto shard_mat = fs::lambert({.color = fs::Color(0xf85149u), .name = "press_shard_mat"});
  for (int i = 0; i < 6; ++i) {
    auto shard = fs::make<fs::Mesh>(shard_geo, shard_mat);
    shard->name = "press_shard_" + std::to_string(i);
    out.shard_group->add(shard);
  }
  out.shard_group->visible = false;
  out.scene->add(out.shard_group);

  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.01, 10.0);
  out.camera->position.set(0.18, 0.14, 0.34);
  out.camera->lookAt(0.0, 0.055, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncHydraulicPressPEScene(out, sim, cfg);
  return out;
}

void syncHydraulicPressPEScene(
    HydraulicPressPeScene& pe_scene,
    const HydraulicPressSpecimenSolver& sim,
    const HydraulicPressConfig& cfg) {
  const auto& st = sim.state();
  const double h0 = std::max(1e-3, cfg.specimen_height_m);
  const double r0 = std::max(1e-3, cfg.specimen_radius_m);
  const double h_cur = std::max(0.008, h0 - st.platen_displacement_m);
  const double r_scale = std::clamp(st.current_radius_m / r0, 0.8, 3.2);
  const double h_scale = std::clamp(h_cur / h0, 0.08, 1.0);

  if (pe_scene.specimen_mesh) {
    pe_scene.specimen_mesh->scale.set(r_scale, h_scale, r_scale);
    pe_scene.specimen_mesh->position.set(0.0, 0.5 * h_cur, 0.0);
    if (pe_scene.specimen_mesh->material) {
      if (st.fractured_or_shattered) {
        pe_scene.specimen_mesh->material->color.setHex(0x6e7681u);
      } else {
        const fs::Color c = thermalPaletteColor(st.temperature_k, cfg.ambient_temp_k, cfg.ambient_temp_k + 450.0);
        pe_scene.specimen_mesh->material->color = (st.temperature_k > cfg.ambient_temp_k + 15.0)
            ? c
            : fs::Color(0x58a6ffu);
      }
    }
    pe_scene.specimen_mesh->userData["force_tons"] = st.platen_force_n / 9806.65;
    pe_scene.specimen_mesh->userData["stress_mpa"] = st.true_stress_pa * 1e-6;
    pe_scene.specimen_mesh->userData["temperature_k"] = st.temperature_k;
    pe_scene.specimen_mesh->userData["damage_pct"] = st.damage * 100.0;
  }

  if (pe_scene.upper_platen) {
    pe_scene.upper_platen->position.set(0.0, h_cur + 0.013, 0.0);
  }
  if (pe_scene.upper_ram) {
    pe_scene.upper_ram->position.set(0.0, h_cur + 0.026 + 0.08, 0.0);
  }
  if (pe_scene.shard_group) {
    pe_scene.shard_group->visible = st.fractured_or_shattered;
    if (st.fractured_or_shattered) {
      constexpr double kTwoPi = 6.283185307179586;
      const double spread = r0 * (1.25 + 1.8 * st.engineering_strain);
      for (std::size_t i = 0; i < pe_scene.shard_group->children.size(); ++i) {
        const double ang = (static_cast<double>(i) / 6.0) * kTwoPi;
        auto& ch = pe_scene.shard_group->children[i];
        ch->position.set(spread * std::cos(ang), 0.35 * h_cur, spread * std::sin(ang));
        ch->rotation.y = ang;
        ch->rotation.z = 0.35;
      }
    }
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

HpdcDieCastingPeScene buildHpdcDieCastingPEScene(
    const HpdcProcessSpec& spec,
    const HpdcProcessResult& res,
    double anim_phase) {
  HpdcDieCastingPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_hpdc_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.085, 0.0, 0.25, true);

  addEngineeringFloorGrid(*out.scene, 0.0, -0.005, 0.0, 0.22, 12);

  // Cutaway brushed H13 steel mold cavity (left, right, back, bottom walls)
  out.die_mold_group = fs::make<fs::Group>();
  out.die_mold_group->name = "h13_steel_die";
  const std::uint32_t die_hex = (res.h13_mold_thermal_shock_mpa > 900.0) ? 0x7c3e3eu : 0x45505cu;
  fs::MaterialParams dmp{};
  dmp.color = fs::Color(die_hex);
  dmp.map = proceduralBrushedMetalTexture();
  dmp.specular = fs::Color(0x9cb4ccu);
  dmp.shininess = 78.0;
  dmp.name = "h13_die_mat";
  auto die_mat = fs::phong(dmp);

  const double cw = 0.11;
  const double ch = 0.14;
  const double cd = 0.055;
  const double wt = 0.022;

  auto addWall = [&](const std::string& nm, double sx, double sy, double sz, double px, double py, double pz) {
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(sx, sy, sz), die_mat);
    m->name = nm;
    m->position.set(px, py, pz);
    m->castShadow = true;
    m->receiveShadow = true;
    m->userData["h13_thermal_shock_mpa"] = res.h13_mold_thermal_shock_mpa;
    m->userData["porosity_pct"] = res.predicted_porosity_pct;
    out.die_mold_group->add(m);
  };
  addWall("die_bottom", cw + 2 * wt, wt, cd + wt, 0.0, 0.5 * wt, 0.0);
  addWall("die_left", wt, ch, cd + wt, -0.5 * cw - 0.5 * wt, wt + 0.5 * ch, 0.0);
  addWall("die_right", wt, ch, cd + wt, 0.5 * cw + 0.5 * wt, wt + 0.5 * ch, 0.0);
  addWall("die_back", cw, ch, wt, 0.0, wt + 0.5 * ch, -0.5 * cd);
  out.scene->add(out.die_mold_group);

  // Glowing HDR molten AlSi9Cu3 liquid metal core inside cavity (triggers real optical HDR Bloom!)
  auto melt_geo = fs::boxGeometry(cw * 0.96, ch * 0.96, cd * 0.85);
  fs::MaterialParams mmp{};
  mmp.color = fs::Color(0xff9838u);
  mmp.emissive = fs::Color(0xff5e14u);
  mmp.emissiveIntensity = 1.15;
  mmp.shininess = 90.0;
  mmp.name = "alsi9cu3_melt";
  auto melt_mat = fs::phong(mmp);
  out.molten_core_mesh = fs::make<fs::Mesh>(melt_geo, melt_mat);
  out.molten_core_mesh->name = "alsi9cu3_molten_core";
  out.scene->add(out.molten_core_mesh);

  // Stefan-Chvorinov inward-growing solidified aluminum crust shells (left/right/bottom/top)
  out.solid_crust_group = fs::make<fs::Group>();
  out.solid_crust_group->name = "solidified_aluminum_crust";
  auto crust_mat = fs::phong({.color = fs::Color(0xb8c5d4u), .shininess = 75.0, .name = "solid_al_crust"});
  auto c_left = fs::make<fs::Mesh>(fs::boxGeometry(0.5 * cw, ch * 0.96, cd * 0.90), crust_mat);
  auto c_right = fs::make<fs::Mesh>(fs::boxGeometry(0.5 * cw, ch * 0.96, cd * 0.90), crust_mat);
  c_left->name = "solid_crust_left";
  c_right->name = "solid_crust_right";
  out.solid_crust_group->add(c_left);
  out.solid_crust_group->add(c_right);
  out.scene->add(out.solid_crust_group);

  // Hot-tearing mushy-zone centerline fissure indicator
  auto tear_geo = fs::boxGeometry(0.008, ch * 0.58, cd * 0.96);
  auto tear_mat = fs::basic({.color = fs::Color(0xff453au), .name = "hot_tear_crack"});
  out.hot_tear_mesh = fs::make<fs::Mesh>(tear_geo, tear_mat);
  out.hot_tear_mesh->name = "hpdc_hot_tear_zone";
  out.hot_tear_mesh->position.set(0.0, wt + 0.5 * ch, 0.003);
  out.scene->add(out.hot_tear_mesh);

  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.01, 10.0);
  out.camera->position.set(0.14, 0.14, 0.30);
  out.camera->lookAt(0.0, 0.085, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncHpdcDieCastingPEScene(out, spec, res, anim_phase);
  return out;
}

void syncHpdcDieCastingPEScene(
    HpdcDieCastingPeScene& pe_scene,
    const HpdcProcessSpec& spec,
    const HpdcProcessResult& res,
    double anim_phase) {
  const double phase = std::clamp(anim_phase, 0.0, 1.0);
  const double fill = std::min(1.0, phase / 0.34);
  const double solid = (phase > 0.34) ? std::min(1.0, (phase - 0.34) / 0.66) : 0.0;
  const double cw = 0.11;
  const double ch = 0.14;
  const double wt = 0.022;

  if (pe_scene.molten_core_mesh) {
    const double h_frac = std::max(0.02, fill);
    const double w_frac = std::max(0.04, 1.0 - 0.92 * solid);
    pe_scene.molten_core_mesh->scale.set(w_frac, h_frac, 1.0);
    pe_scene.molten_core_mesh->position.set(0.0, wt + 0.5 * ch * 0.96 * h_frac, 0.0);
    pe_scene.molten_core_mesh->visible = (solid < 0.98);
    pe_scene.molten_core_mesh->userData["gate_vel_m_s"] = res.gate_velocity_m_s;
    pe_scene.molten_core_mesh->userData["solid_time_s"] = res.solidification_time_s;
    pe_scene.molten_core_mesh->userData["porosity_pct"] = res.predicted_porosity_pct;
    pe_scene.molten_core_mesh->userData["wall_mm"] = spec.wall_thickness_m * 1000.0;
  }

  if (pe_scene.solid_crust_group && pe_scene.solid_crust_group->children.size() >= 2) {
    const bool show_crust = (solid > 0.02);
    pe_scene.solid_crust_group->visible = show_crust;
    if (show_crust) {
      const double sx = std::max(0.04, solid);
      const double half_w = 0.5 * cw * sx;
      auto& left = pe_scene.solid_crust_group->children[0];
      auto& right = pe_scene.solid_crust_group->children[1];
      left->scale.set(sx, 1.0, 1.0);
      left->position.set(-0.5 * cw + 0.5 * half_w, wt + 0.5 * ch, 0.001);
      right->scale.set(sx, 1.0, 1.0);
      right->position.set(0.5 * cw - 0.5 * half_w, wt + 0.5 * ch, 0.001);
    }
  }

  if (pe_scene.hot_tear_mesh) {
    pe_scene.hot_tear_mesh->visible = (res.hot_tearing_predicted && solid > 0.45);
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

MpmBallisticsPeScene buildMpmBallisticsPEScene(const MlsMpmBallisticsImpactSolver& sim) {
  MpmBallisticsPeScene out{};
  const auto& cfg = sim.config();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_mpm_ballistics_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::hemisphereLight(fs::Color(0xe6f0ff), fs::Color(0x1f2630), 0.9));

  addEngineeringFloorGrid(*out.scene, 0.5 * cfg.domain_width_m, 0.04, 0.0, 0.34, 12);

  // Subtle steel clamping mounts holding top and bottom of armor target
  out.fixture_group = fs::make<fs::Group>();
  out.fixture_group->name = "armor_fixture_mounts";
  auto clamp_mat = fs::lambert({.color = fs::Color(0x30363du), .name = "armor_clamp"});
  auto clamp_geo = fs::boxGeometry(0.14, 0.018, 0.04);
  auto bot_clamp = fs::make<fs::Mesh>(clamp_geo, clamp_mat);
  bot_clamp->position.set(sim.targetCenterX(), sim.targetCenterY() - 0.14, 0.0);
  auto top_clamp = fs::make<fs::Mesh>(clamp_geo, clamp_mat);
  top_clamp->position.set(sim.targetCenterX(), sim.targetCenterY() + 0.14, 0.0);
  out.fixture_group->add(bot_clamp);
  out.fixture_group->add(top_clamp);
  out.scene->add(out.fixture_group);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(9.5, 1.80, "mpm_ballistics_particles");
  out.particle_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.particle_cloud->name = "mpm_ballistics_cloud";
  out.scene->add(out.particle_cloud);

  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.01, 10.0);
  out.camera->position.set(0.5 * cfg.domain_width_m, 0.5 * cfg.domain_height_m + 0.04, 0.68);
  out.camera->lookAt(0.5 * cfg.domain_width_m, 0.5 * cfg.domain_height_m, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMpmBallisticsPEScene(out, sim);
  return out;
}

void syncMpmBallisticsPEScene(MpmBallisticsPeScene& pe_scene, const MlsMpmBallisticsImpactSolver& sim) {
  if (!pe_scene.particle_cloud || !pe_scene.particle_cloud->geometry) return;
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(pts.size() * 3);
  col.reserve(pts.size() * 3);

  for (const auto& p : pts) {
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(0.0f);

    fs::Color c(0x8b949eu);
    const double heat = std::clamp((p.temperature_k - PhysicalInvariants::kDefaultAmbientK) / 1100.0, 0.0, 1.0);
    switch (p.phase) {
      case BallisticPhase::Penetrator:
        c = fs::Color(0xf0883eu).lerp(fs::Color(0xfff6c8u), heat);
        break;
      case BallisticPhase::RhaSteel:
        c = (p.damage > 0.55)
            ? fs::Color(0xff7b72u).lerp(fs::Color(0xffe082u), heat)
            : fs::Color(0x526273u).lerp(fs::Color(0xd29922u), p.damage);
        break;
      case BallisticPhase::CeramicSiC:
        c = fs::Color(0x388bfdu).lerp(fs::Color(0xd2f4ffu), p.damage);
        break;
      case BallisticPhase::TemperedGlass:
        c = fs::Color(0x56d4f5u).lerp(fs::Color(0xffffffu), std::min(1.0, p.damage * 1.4));
        break;
      case BallisticPhase::EraExplosive:
        c = fs::Color(0xb07d18u).lerp(fs::Color(0xfff08au), std::max(heat, p.damage));
        break;
      case BallisticPhase::BackerUhmwpe:
        c = fs::Color(0x2ea043u).lerp(fs::Color(0xf0883eu), p.damage);
        break;
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.particle_cloud->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

Architecture3DPeScene buildArchitecture3DPEScene(const Architecture3DSolver& sim) {
  Architecture3DPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_arch3d_scene";
  out.scene->background = fs::Color(0x0b1018);

  const double grid_ext = (sim.config().preset == ArchPreset3D::BridgeOnPiles) ? 9.5 : 5.5;
  setupStudioLightingRig(*out.scene, 0.0, 2.8, 0.0, grid_ext * 1.15, true);
  addEngineeringFloorGrid(*out.scene, 0.0, 0.002, 0.0, grid_ext, 14);

  // Translucent ground/soil datum plane at y = 0 so underground foundation piles stay visible!
  auto soil_geo = fs::boxGeometry(grid_ext * 2.0, 0.04, grid_ext * 2.0);
  auto soil_mat = fs::lambert({
      .color = fs::Color(0x22303cu),
      .transparent = true,
      .opacity = 0.26,
      .name = "soil_datum_plane",
  });
  out.soil_plane = fs::make<fs::Mesh>(soil_geo, soil_mat);
  out.soil_plane->name = "soil_datum_plane";
  out.soil_plane->position.set(0.0, -0.02, 0.0);
  out.soil_plane->receiveShadow = true;
  out.scene->add(out.soil_plane);

  out.structure_group = fs::make<fs::Group>();
  out.structure_group->name = "architecture_3d_group";
  const auto& elems = sim.elements();
  out.element_meshes.reserve(elems.size());
  auto conc_tex = proceduralConcreteMasonryTexture();
  auto wood_tex = proceduralTimberGrainTexture();

  for (const auto& e : elems) {
    auto geo = fs::boxGeometry(std::max(0.05, e.sx), std::max(0.05, e.sy), std::max(0.05, e.sz));
    const bool is_wood = (e.kind == ArchElementKind::TimberLogWall || e.kind == ArchElementKind::RoofRafter);
    fs::MaterialParams emp{};
    emp.color = fs::Color(0x3fb950u);
    emp.map = is_wood ? wood_tex : conc_tex;
    emp.shininess = is_wood ? 16.0 : 24.0;
    auto mat = fs::phong(emp);
    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = "arch_elem_" + std::to_string(e.id);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.structure_group->add(mesh);
    out.element_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.structure_group);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.1, 120.0);
  const double cam_dist = (sim.config().preset == ArchPreset3D::BridgeOnPiles) ? 16.5 : 12.5;
  out.camera->position.set(cam_dist * 0.6, 5.2, cam_dist * 0.85);
  out.camera->lookAt(0.0, 2.6, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncArchitecture3DPEScene(out, sim);
  return out;
}

void syncArchitecture3DPEScene(Architecture3DPeScene& pe_scene, const Architecture3DSolver& sim) {
  const auto& elems = sim.elements();
  const std::size_t count = std::min(pe_scene.element_meshes.size(), elems.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& e = elems[i];
    auto& mesh = pe_scene.element_meshes[i];
    mesh->position.set(e.x, e.y, e.z);
    mesh->rotation.set(e.rx, e.ry, e.rz);

    std::uint32_t hex = safetyFactorToHexColor(e.safety_factor, e.failed);
    if (!e.failed && e.safety_factor > 2.2) {
      if (e.kind == ArchElementKind::TimberLogWall || e.kind == ArchElementKind::RoofRafter) {
        hex = 0x9c6f44u;  // Natural Scots Pine C24 tone when structurally safe
      } else if (e.kind == ArchElementKind::FoundationPile) {
        hex = 0x4b6a88u;  // Driven steel/concrete foundation pile tone when safe
      }
    }
    if (mesh->material) {
      mesh->material->color.setHex(static_cast<double>(hex));
    }
    mesh->userData["element_id"] = static_cast<double>(e.id);
    mesh->userData["story"] = static_cast<double>(e.story);
    mesh->userData["stress_mpa"] = e.axial_stress_pa * 1e-6;
    mesh->userData["safety_factor"] = e.safety_factor;
    mesh->userData["damage_pct"] = e.damage * 100.0;
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

CncContour3DPeScene buildCncContour3DPEScene(const CncContour3DSolver& sim) {
  CncContour3DPeScene out{};
  const auto& cfg = sim.config();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_cnc_contour_scene";
  out.scene->background = fs::Color(0x090d14);

  setupStudioLightingRig(*out.scene, 0.0, 0.015, 0.0, 0.14, true);

  addEngineeringFloorGrid(*out.scene, 0.0, -0.001, 0.0, 0.095, 12);

  auto wp_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams wmp{};
  wmp.vertexColors = true;
  wmp.side = fs::Side::Double;
  wmp.specular = fs::Color(0x90aecau);
  wmp.shininess = 85.0;
  wmp.name = "cnc_workpiece_heightfield";
  auto wp_mat = fs::phong(wmp);
  out.workpiece_mesh = fs::make<fs::Mesh>(wp_geo, wp_mat);
  out.workpiece_mesh->name = "cnc_carved_billet";
  out.workpiece_mesh->castShadow = true;
  out.workpiece_mesh->receiveShadow = true;
  out.scene->add(out.workpiece_mesh);

  // Minimal 5-axis translucent phantom tool (4-flute end-mill OR focused fiber laser — ZERO CNC frame!)
  out.phantom_tool_group = fs::make<fs::Group>();
  out.phantom_tool_group->name = "phantom_5axis_tool";
  const bool is_laser = (cfg.preset == CncToolpathPreset::LaserStarCutout);
  const double tool_h = 0.045;
  if (is_laser) {
    auto beam_geo = fs::cylinderGeometry(cfg.tool_radius_m * 0.25, cfg.tool_radius_m * 0.40, tool_h * 1.4, 14);
    auto beam_mat = fs::basic({
        .color = fs::Color(0x66f5ffu),
        .transparent = true,
        .opacity = 0.78,
        .name = "phantom_fiber_laser",
    });
    auto beam = fs::make<fs::Mesh>(beam_geo, beam_mat);
    beam->position.set(0.0, 0.7 * tool_h, 0.0);
    out.phantom_tool_group->add(beam);
  } else {
    auto core_mat = fs::phong({
        .color = fs::Color(0x58f0ffu),
        .transparent = true,
        .opacity = 0.42,
        .shininess = 90.0,
        .name = "phantom_5axis_core",
    });
    auto flute_mat = fs::phong({
        .color = fs::Color(0xa6f6ffu),
        .transparent = true,
        .opacity = 0.72,
        .shininess = 110.0,
        .name = "phantom_5axis_flute",
    });
    const double r = cfg.tool_radius_m;
    auto core = fs::make<fs::Mesh>(fs::cylinderGeometry(0.48 * r, 0.48 * r, tool_h, 16), core_mat);
    core->position.set(0.0, 0.5 * tool_h, 0.0);
    out.phantom_tool_group->add(core);

    auto blade_geo = fs::boxGeometry(0.65 * r, tool_h * 0.88, 0.24 * r);
    constexpr double kHalfPi = 1.5707963267948966;
    for (int f = 0; f < 4; ++f) {
      const double a = static_cast<double>(f) * kHalfPi;
      auto fl = fs::make<fs::Mesh>(blade_geo, flute_mat);
      fl->position.set(0.68 * r * std::cos(a), 0.44 * tool_h, 0.68 * r * std::sin(a));
      fl->rotation.y = -a;
      out.phantom_tool_group->add(fl);
    }
  }
  out.scene->add(out.phantom_tool_group);

  auto sp_geo = fs::make<fs::BufferGeometry>();
  auto sp_mat = createLitSphereParticlesMaterial(8.5, 2.2, "cnc_sparks");
  out.spark_cloud = fs::make<fs::Points>(sp_geo, sp_mat);
  out.spark_cloud->name = "cnc_sparks_cloud";
  out.scene->add(out.spark_cloud);

  auto rib_geo = fs::make<fs::BufferGeometry>();
  auto rib_mat = createSparkRibbonMaterial("cnc_spark_ribbons");
  out.spark_ribbons = fs::make<fs::Mesh>(rib_geo, rib_mat);
  out.spark_ribbons->name = "cnc_spark_ribbons";
  out.scene->add(out.spark_ribbons);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 5.0);
  out.camera->position.set(0.11, 0.13, 0.15);
  out.camera->lookAt(0.0, 0.015, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncCncContour3DPEScene(out, sim);
  return out;
}

void syncCncContour3DPEScene(CncContour3DPeScene& pe_scene, const CncContour3DSolver& sim) {
  if (!pe_scene.workpiece_mesh || !pe_scene.workpiece_mesh->geometry) return;
  const auto& cfg = sim.config();
  const auto& heights = sim.heightsM();
  const auto& temps = sim.tempsK();
  const int n = cfg.grid_n;
  const double dx = cfg.billet_size_x_m / static_cast<double>(n);
  const double dz = cfg.billet_size_z_m / static_cast<double>(n);
  const double h0 = std::max(1e-4, cfg.billet_height_m);

  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(n * n) * 18);
  col.reserve(static_cast<std::size_t>(n * n) * 18);

  auto pushQuad = [&](double x0, double y0, double z0, double x1, double y1, double z1,
                      double x2, double y2, double z2, double x3, double y3, double z3, const fs::Color& c) {
    const float v[6][3] = {
        {static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z0)},
        {static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(z1)},
        {static_cast<float>(x2), static_cast<float>(y2), static_cast<float>(z2)},
        {static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z0)},
        {static_cast<float>(x2), static_cast<float>(y2), static_cast<float>(z2)},
        {static_cast<float>(x3), static_cast<float>(y3), static_cast<float>(z3)},
    };
    for (int k = 0; k < 6; ++k) {
      pos.push_back(v[k][0]);
      pos.push_back(v[k][1]);
      pos.push_back(v[k][2]);
      col.push_back(static_cast<float>(c.r));
      col.push_back(static_cast<float>(c.g));
      col.push_back(static_cast<float>(c.b));
    }
  };

  for (int iz = 0; iz < n; ++iz) {
    const double z0 = -0.5 * cfg.billet_size_z_m + static_cast<double>(iz) * dz;
    const double z1 = z0 + dz;
    for (int ix = 0; ix < n; ++ix) {
      const double x0 = -0.5 * cfg.billet_size_x_m + static_cast<double>(ix) * dx;
      const double x1 = x0 + dx;
      const std::size_t id = static_cast<std::size_t>(iz * n + ix);
      const double y = heights[id];
      const double tk = temps[id];
      const double depth_shade = 0.55 + 0.45 * std::clamp(y / h0, 0.0, 1.0);

      fs::Color c(0x7c8b9cu);
      if (tk > PhysicalInvariants::kDefaultAmbientK + 25.0) {
        c = thermalPaletteColor(tk, PhysicalInvariants::kDefaultAmbientK, 1300.0);
      } else {
        c.r *= depth_shade;
        c.g *= depth_shade;
        c.b *= depth_shade;
      }
      pushQuad(x0, y, z0, x1, y, z0, x1, y, z1, x0, y, z1, c);

      // Outer billet skirt walls for solid 3D machined block silhouette
      const fs::Color side_c(0x45505cu);
      if (iz == 0) pushQuad(x0, 0.0, z0, x1, 0.0, z0, x1, y, z0, x0, y, z0, side_c);
      if (iz == n - 1) pushQuad(x0, 0.0, z1, x1, 0.0, z1, x1, y, z1, x0, y, z1, side_c);
      if (ix == 0) pushQuad(x0, 0.0, z0, x0, 0.0, z1, x0, y, z1, x0, y, z0, side_c);
      if (ix == n - 1) pushQuad(x1, 0.0, z0, x1, 0.0, z1, x1, y, z1, x1, y, z0, side_c);
    }
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.workpiece_mesh->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.workpiece_mesh->geometry->setAttribute("color", std::move(col_attr));
  pe_scene.workpiece_mesh->geometry->computeVertexNormals();

  const auto& sum = sim.lastSummary();
  if (pe_scene.phantom_tool_group) {
    pe_scene.phantom_tool_group->position.set(sum.tool_x_m, sum.tool_y_m, sum.tool_z_m);
    pe_scene.phantom_tool_group->rotation.set(sum.tool_tilt_x_rad, sum.spindle_angle_rad, sum.tool_tilt_z_rad);
  }

  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    const auto& sps = sim.sparks();
    std::vector<float> spos;
    std::vector<float> scol;
    spos.reserve(sps.size() * 3);
    scol.reserve(sps.size() * 3);
    for (const auto& sp : sps) {
      spos.push_back(static_cast<float>(sp.x));
      spos.push_back(static_cast<float>(sp.y));
      spos.push_back(static_cast<float>(sp.z));
      const fs::Color cc = sp.is_spark ? fs::Color(0xfff4b8u) : thermalPaletteColor(sp.temperature_k, 293.15, 1150.0);
      scol.push_back(static_cast<float>(cc.r));
      scol.push_back(static_cast<float>(cc.g));
      scol.push_back(static_cast<float>(cc.b));
    }
    auto sp_pos = fs::attr(std::move(spos), 3);
    sp_pos->setDynamic();
    auto sp_col = fs::attr(std::move(scol), 3);
    sp_col->setDynamic();
    pe_scene.spark_cloud->geometry->setAttribute("position", std::move(sp_pos));
    pe_scene.spark_cloud->geometry->setAttribute("color", std::move(sp_col));
    pe_scene.spark_cloud->visible = !sps.empty();

    if (pe_scene.spark_ribbons) {
      std::vector<std::array<double, 3>> rpos, rvel, rcol;
      rpos.reserve(sps.size());
      rvel.reserve(sps.size());
      rcol.reserve(sps.size());
      for (const auto& sp : sps) {
        rpos.push_back({sp.x, sp.y, sp.z});
        rvel.push_back({sp.vx, sp.vy, sp.vz});
        const fs::Color cc = sp.is_spark ? fs::Color(0xfff4b8u) : thermalPaletteColor(sp.temperature_k, 293.15, 1150.0);
        rcol.push_back({cc.r, cc.g, cc.b});
      }
      pe_scene.spark_ribbons->geometry = buildMotionSparkRibbonGeometry(rpos, rvel, rcol, 0.0014, 0.009);
      pe_scene.spark_ribbons->visible = !sps.empty();
    }
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

ImplicitFem3DPeScene buildImplicitFem3DPEScene(
    const ImplicitFemPhaseField3DSolver& sim,
    double disp_exag) {
  ImplicitFem3DPeScene out{};
  const auto& cfg = sim.config();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_implicit_fem3d_scene";
  out.scene->background = fs::Color(0x0b1018);

  const double cx = 0.5 * cfg.domain_lx_m;
  const double cy = 0.5 * cfg.domain_ly_m;
  const double cz = 0.5 * cfg.domain_lz_m;
  setupStudioLightingRig(*out.scene, cx, cy, cz, std::max(0.22, cfg.domain_lx_m), true);
  addEngineeringFloorGrid(*out.scene, cx, -0.02, cz, std::max(0.18, 0.85 * cfg.domain_lx_m), 12);

  out.hex_group = fs::make<fs::Group>();
  out.hex_group->name = "implicit_fem3d_hex_group";
  const auto& elems = sim.elements();
  out.hex_meshes.reserve(elems.size());

  auto hex_geo = fs::boxGeometry(
      std::max(0.002, sim.hx() * 0.94),
      std::max(0.002, sim.hy() * 0.94),
      std::max(0.002, sim.hz() * 0.94));
  auto hex_tex = (sim.material().material_class == MaterialClass::MetalAlloy)
      ? proceduralBrushedMetalTexture()
      : proceduralConcreteMasonryTexture();

  for (std::size_t i = 0; i < elems.size(); ++i) {
    fs::MaterialParams hmp{};
    hmp.color = fs::Color(0x2ea043u);
    hmp.map = hex_tex;
    hmp.shininess = 46.0;
    auto mat = fs::phong(hmp);
    auto mesh = fs::make<fs::Mesh>(hex_geo, mat);
    mesh->name = "hex8_" + std::to_string(i);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.hex_group->add(mesh);
    out.hex_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.hex_group);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(cx + 0.14, cy + 0.11, cz + std::max(0.28, cfg.domain_lx_m * 1.45));
  out.camera->lookAt(cx, cy, cz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncImplicitFem3DPEScene(out, sim, disp_exag);
  return out;
}

void syncImplicitFem3DPEScene(
    ImplicitFem3DPeScene& pe_scene,
    const ImplicitFemPhaseField3DSolver& sim,
    double disp_exag) {
  const auto& nodes = sim.nodes();
  const auto& elems = sim.elements();
  const std::size_t count = std::min(pe_scene.hex_meshes.size(), elems.size());

  const double maxVisDisp = 0.28 * std::max(0.05, sim.config().domain_lx_m);
  double maxRawDisp = 0.0;
  for (const auto& nd : nodes) {
    maxRawDisp = std::max(maxRawDisp, std::sqrt(nd.ux * nd.ux + nd.uy * nd.uy + nd.uz * nd.uz));
  }
  const double effExag = (maxRawDisp * disp_exag > maxVisDisp && maxRawDisp > 1e-12)
      ? (maxVisDisp / maxRawDisp)
      : disp_exag;

  for (std::size_t i = 0; i < count; ++i) {
    const auto& el = elems[i];
    auto& mesh = pe_scene.hex_meshes[i];
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (int a = 0; a < 8; ++a) {
      const auto& nd = nodes[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(a)])];
      cx += nd.x0 + nd.ux * effExag;
      cy += nd.y0 + nd.uy * effExag;
      cz += nd.z0 + nd.uz * effExag;
    }
    mesh->position.set(0.125 * cx, 0.125 * cy, 0.125 * cz);

    // Highlight propagating 3D Phase-Field crack surface in glowing white-crimson; intact elements by SF
    fs::Color c(safetyFactorToHexColor(el.safety_factor, false));
    if (el.phase_field_d > 0.15) {
      const double u = std::clamp((el.phase_field_d - 0.15) / 0.75, 0.0, 1.0);
      c = fs::Color(0xf85149u).lerp(fs::Color(0xfff5c0u), u);
    }
    if (mesh->material) {
      mesh->material->color = c;
      if (el.phase_field_d > 0.25) {
        mesh->material->emissive = fs::Color(0xff453au).lerp(fs::Color(0xfff5c0u), std::clamp((el.phase_field_d - 0.25) / 0.70, 0.0, 1.0));
        mesh->material->emissiveIntensity = 0.85 * el.phase_field_d;
      } else {
        mesh->material->emissive.setHex(0x000000u);
        mesh->material->emissiveIntensity = 0.0;
      }
    }
    mesh->userData["von_mises_mpa"] = el.von_mises_pa * 1e-6;
    mesh->userData["phase_field_d"] = el.phase_field_d;
    mesh->userData["safety_factor"] = el.safety_factor;
    mesh->userData["gx"] = static_cast<double>(el.gx);
    mesh->userData["gy"] = static_cast<double>(el.gy);
    mesh->userData["gz"] = static_cast<double>(el.gz);
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

Mpm3DContinuumPeScene buildMpm3DContinuumPEScene(const MlsMpm3DContinuumSolver& sim) {
  Mpm3DContinuumPeScene out{};
  const double cx = 0.5 * sim.config().domain_x_m;
  const double cy = 0.5 * sim.domainY();
  const double cz = 0.5 * sim.domainZ();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_mpm3d_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::ambientLight(fs::Color(0xffffff), 1.0));

  addEngineeringFloorGrid(*out.scene, cx, 0.02, cz, std::max(0.20, 0.65 * sim.config().domain_x_m), 12);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(9.5, 1.85, "mpm3d_particles");
  out.particle_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.particle_cloud->name = "mpm3d_particle_cloud";
  out.scene->add(out.particle_cloud);

  auto iso_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialPtr iso_mat;
  if (sim.config().preset == Mpm3DPreset::Glass3DShatter) {
    iso_mat = createRefractiveGlassWaterMaterial(false, 1.52, 0.55, 0.88, 1.0, "mpm3d_refractive_glass");
  } else {
    fs::MaterialParams imp{};
    imp.vertexColors = true;
    imp.specular = fs::Color(0xaec8e6u);
    imp.shininess = 88.0;
    imp.side = fs::Side::Double;
    imp.name = "mpm3d_isosurface_metal";
    iso_mat = fs::phong(imp);
    iso_mat->patch = createMetallicIblBumpPatch(0.75, 0.25, 0.30);
  }
  out.isosurface_mesh = fs::make<fs::Mesh>(iso_geo, iso_mat);
  out.isosurface_mesh->name = "mpm3d_isosurface_mesh";
  out.isosurface_mesh->visible = false;
  out.scene->add(out.isosurface_mesh);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.01, 10.0);
  out.camera->position.set(cx + 0.16, cy + 0.12, cz + 0.44);
  out.camera->lookAt(cx, cy, cz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMpm3DContinuumPEScene(out, sim, false);
  return out;
}

void syncMpm3DContinuumPEScene(
    Mpm3DContinuumPeScene& pe_scene,
    const MlsMpm3DContinuumSolver& sim,
    bool show_isosurface) {
  if (!pe_scene.particle_cloud || !pe_scene.particle_cloud->geometry) return;
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  std::vector<std::array<double, 3>> isoPos;
  std::vector<std::array<double, 3>> isoCol;
  pos.reserve(pts.size() * 3);
  col.reserve(pts.size() * 3);
  if (show_isosurface) {
    isoPos.reserve(pts.size());
    isoCol.reserve(pts.size());
  }

  for (const auto& p : pts) {
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(static_cast<float>(p.z));

    const double heat = std::clamp((p.temperature_k - PhysicalInvariants::kDefaultAmbientK) / 900.0, 0.0, 1.0);
    fs::Color c(0x8b949eu);
    switch (p.phase) {
      case Mpm3DPhase::PenetratorWha:
        c = fs::Color(0xf0883eu).lerp(fs::Color(0xfff6c8u), heat);
        break;
      case Mpm3DPhase::RhaSteel:
        c = (p.damage > 0.45)
            ? fs::Color(0xff7b72u).lerp(fs::Color(0xffe082u), heat)
            : fs::Color(0x526273u).lerp(fs::Color(0xd29922u), p.damage);
        break;
      case Mpm3DPhase::CeramicSiC:
        c = fs::Color(0x388bfdu).lerp(fs::Color(0xd2f4ffu), p.damage);
        break;
      case Mpm3DPhase::TemperedGlass:
        c = fs::Color(0x56d4f5u).lerp(fs::Color(0xffffffu), std::min(1.0, p.damage * 1.4));
        break;
      case Mpm3DPhase::Aluminum6061:
        c = fs::Color(0x58a6ffu).lerp(fs::Color(0xff9f43u), std::clamp(p.equiv_plastic_strain / 0.45, 0.0, 1.0));
        break;
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
    if (show_isosurface) {
      isoPos.push_back({p.x, p.y, p.z});
      isoCol.push_back({c.r, c.g, c.b});
    }
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.particle_cloud->geometry->setAttribute("color", std::move(col_attr));
  pe_scene.particle_cloud->visible = !show_isosurface;

  if (pe_scene.isosurface_mesh && pe_scene.isosurface_mesh->geometry) {
    pe_scene.isosurface_mesh->visible = show_isosurface;
    if (show_isosurface) {
      const auto mesh = MarchingIsosurface3D::extractFromParticles(
          isoPos, isoCol,
          {0.0, 0.0, 0.0},
          {sim.config().domain_x_m, sim.domainY(), sim.domainZ()},
          18, 14, 14, 0.028, 0.28);
      MarchingIsosurface3D::updatePeBufferGeometry(*pe_scene.isosurface_mesh->geometry, mesh);
    }
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

BlastEulerFsiPeScene buildBlastEulerFsiPEScene(const BlastEulerFsiSolver& sim) {
  BlastEulerFsiPeScene out{};
  const auto& cfg = sim.config();
  const double cx = 0.5 * cfg.domain_lx_m;
  const double cy = 0.5 * cfg.domain_ly_m;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_blast_fsi_scene";
  out.scene->background = fs::Color(0x090d14);

  setupStudioLightingRig(*out.scene, cx, cy, 0.5, std::max(6.0, 0.75 * cfg.domain_lx_m), true);

  addEngineeringFloorGrid(*out.scene, cx, -0.02, 0.0, std::max(5.0, 0.65 * cfg.domain_lx_m), 14);

  auto field_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams fmp{};
  fmp.vertexColors = true;
  fmp.side = fs::Side::Double;
  fmp.specular = fs::Color(0x88c8ffu);
  fmp.shininess = 62.0;
  fmp.name = "blast_overpressure_surface";
  auto field_mat = fs::phong(fmp);
  out.field_mesh = fs::make<fs::Mesh>(field_geo, field_mat);
  out.field_mesh->name = "blast_overpressure_surface";
  out.scene->add(out.field_mesh);

  out.panel_group = fs::make<fs::Group>();
  out.panel_group->name = "blast_fsi_panels";
  auto panel_tex = proceduralConcreteMasonryTexture();
  for (const auto& pan : sim.panels()) {
    const double pw = std::max(0.25, static_cast<double>(pan.ix1 - pan.ix0) * sim.dx());
    const double ph = std::max(0.30, static_cast<double>(pan.iy1 - pan.iy0) * sim.dy());
    auto pgeo = fs::boxGeometry(pw, ph, 1.4);
    fs::MaterialParams pmp{};
    pmp.color = fs::Color(0x526273u);
    pmp.map = panel_tex;
    pmp.shininess = 24.0;
    auto pmat = fs::phong(pmp);
    auto mesh = fs::make<fs::Mesh>(pgeo, pmat);
    mesh->name = "fsi_panel_" + std::to_string(pan.id);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.panel_group->add(mesh);
    out.panel_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.panel_group);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.1, 100.0);
  out.camera->position.set(cx, cy + 1.8, std::max(12.0, cfg.domain_lx_m * 1.05));
  out.camera->lookAt(cx, cy, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncBlastEulerFsiPEScene(out, sim);
  return out;
}

void syncBlastEulerFsiPEScene(BlastEulerFsiPeScene& pe_scene, const BlastEulerFsiSolver& sim) {
  if (!pe_scene.field_mesh || !pe_scene.field_mesh->geometry) return;
  const int nx = sim.nx();
  const int ny = sim.ny();
  const double dx = sim.dx();
  const double dy = sim.dy();

  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(nx * ny) * 18);
  col.reserve(static_cast<std::size_t>(nx * ny) * 18);

  for (int iy = 0; iy < ny; ++iy) {
    const double y0 = static_cast<double>(iy) * dy;
    const double y1 = y0 + dy;
    for (int ix = 0; ix < nx; ++ix) {
      const double x0 = static_cast<double>(ix) * dx;
      const double x1 = x0 + dx;
      const bool is_solid = sim.isSolidCell(ix, iy);
      double z_off = 0.0;
      fs::Color c(0x111923u);
      if (is_solid) {
        c = fs::Color(0x3a4552u);
        z_off = 0.25;
      } else {
        const double over_kpa = std::max(0.0, (sim.cellPressurePa(ix, iy) - 101325.0) * 1e-3);
        const double u = std::clamp(std::log1p(over_kpa / 35.0) / 3.8, 0.0, 1.0);
        z_off = u * 1.35;  // Relief height shows crisp 3D shock wave & Mach Stem ridge!
        if (u < 0.05) {
          c = fs::Color(0x0f1621u);
        } else if (u < 0.45) {
          c = fs::Color(0x1f6febu).lerp(fs::Color(0x58f0ffu), (u - 0.05) / 0.40);
        } else if (u < 0.80) {
          c = fs::Color(0x58f0ffu).lerp(fs::Color(0xff9f43u), (u - 0.45) / 0.35);
        } else {
          c = fs::Color(0xff7b72u).lerp(fs::Color(0xfff5c0u), (u - 0.80) / 0.20);
        }
      }
      const float verts[6][3] = {
          {static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z_off)},
          {static_cast<float>(x1), static_cast<float>(y0), static_cast<float>(z_off)},
          {static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(z_off)},
          {static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z_off)},
          {static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(z_off)},
          {static_cast<float>(x0), static_cast<float>(y1), static_cast<float>(z_off)},
      };
      for (int k = 0; k < 6; ++k) {
        pos.push_back(verts[k][0]);
        pos.push_back(verts[k][1]);
        pos.push_back(verts[k][2]);
        col.push_back(static_cast<float>(c.r));
        col.push_back(static_cast<float>(c.g));
        col.push_back(static_cast<float>(c.b));
      }
    }
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.field_mesh->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.field_mesh->geometry->setAttribute("color", std::move(col_attr));
  pe_scene.field_mesh->geometry->computeVertexNormals();

  const auto& panels = sim.panels();
  const std::size_t np = std::min(panels.size(), pe_scene.panel_meshes.size());
  for (std::size_t i = 0; i < np; ++i) {
    const auto& pan = panels[i];
    auto& mesh = pe_scene.panel_meshes[i];
    const double px = 0.5 * static_cast<double>(pan.ix0 + pan.ix1) * dx + pan.displacement_m * 12.0;
    const double py = 0.5 * static_cast<double>(pan.iy0 + pan.iy1) * dy;
    mesh->position.set(px, py, 0.72);
    mesh->rotation.z = pan.breached ? -0.45 : (-pan.damage * 0.14);
    mesh->visible = !pan.breached;
    if (mesh->material) {
      mesh->material->color = fs::Color(0x526273u).lerp(fs::Color(0xf85149u), pan.damage);
    }
    mesh->userData["panel_id"] = static_cast<double>(pan.id);
    mesh->userData["peak_kpa"] = pan.peak_pressure_pa * 1e-3;
    mesh->userData["impulse_kpa_ms"] = pan.impulse_pa_s;
    mesh->userData["damage_pct"] = pan.damage * 100.0;
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

Maxwell3DPeScene buildMaxwell3DPEScene(const Maxwell3DPicInductionSolver& sim) {
  Maxwell3DPeScene out{};
  const double lx = static_cast<double>(sim.nx()) * sim.dx();
  const double ly = static_cast<double>(sim.ny()) * sim.dx();
  const double lz = static_cast<double>(sim.nz()) * sim.dx();

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_maxwell3d_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::ambientLight(fs::Color(0xffffff), 1.0));

  addEngineeringFloorGrid(*out.scene, 0.5 * lx, 0.005, 0.5 * lz, std::max(0.10, 0.75 * lx), 12);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(11.0, 2.0, "maxwell3d_state_cloud");
  out.state_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.state_cloud->name = "maxwell3d_state_cloud";
  out.scene->add(out.state_cloud);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.5 * lx + 0.08, 0.5 * ly + 0.07, 0.5 * lz + 0.24);
  out.camera->lookAt(0.5 * lx, 0.5 * ly, 0.5 * lz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMaxwell3DPEScene(out, sim);
  return out;
}

void syncMaxwell3DPEScene(Maxwell3DPeScene& pe_scene, const Maxwell3DPicInductionSolver& sim) {
  if (!pe_scene.state_cloud || !pe_scene.state_cloud->geometry) return;
  const std::size_t max_items = 4096;
  std::vector<float> buf(max_items * 5, 0.0f);
  const std::size_t n = sim.packStateForRender(buf.data(), max_items);

  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(n * 3);
  col.reserve(n * 3);

  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t o = i * 5;
    pos.push_back(buf[o + 0]);
    pos.push_back(buf[o + 1]);
    pos.push_back(buf[o + 2]);

    const double scalar = static_cast<double>(buf[o + 3]);
    const int kind = static_cast<int>(std::round(buf[o + 4]));
    fs::Color c(0x8b949eu);
    if (kind == 0) {
      // Conductive billet / railgun armature colored by thermal ramp up to molten white-yellow
      const double tk = PhysicalInvariants::kDefaultAmbientK + scalar * (sim.config().billet_melt_k - PhysicalInvariants::kDefaultAmbientK);
      c = thermalPaletteColor(tk, PhysicalInvariants::kDefaultAmbientK, sim.config().billet_melt_k);
      if (scalar >= 1.0) c = fs::Color(0xfff9d6u);
    } else if (kind == 1) {
      // Copper induction coil turns / twin copper railgun rails
      c = fs::Color(0xd97a38u);
    } else {
      // 3D relativistic PIC electron bunch (bright electric cyan)
      c = fs::Color(0x58f0ffu);
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.state_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.state_cloud->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

AtomisticMd3DPeScene buildAtomisticMd3DPEScene(const AtomisticMd3DSolver& sim) {
  AtomisticMd3DPeScene out{};
  const double lx = sim.boxLxA() * 0.1;  // nm
  const double ly = sim.boxLyA() * 0.1;
  const double lz = sim.boxLzA() * 0.1;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_atomistic_md3d_scene";
  out.scene->background = fs::Color(0x090d14);
  out.scene->add(fs::ambientLight(fs::Color(0xffffff), 1.0));

  addEngineeringFloorGrid(*out.scene, 0.5 * lx, -0.05, 0.5 * lz, std::max(0.8, 0.85 * lx), 10);

  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(13.0, 1.55, "atomistic_eam_tersoff_cloud");
  out.atom_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.atom_cloud->name = "atomistic_md3d_cloud";
  out.scene->add(out.atom_cloud);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.02, 40.0);
  out.camera->position.set(0.5 * lx + 1.1, 0.5 * ly + 0.85, 0.5 * lz + std::max(2.2, lx * 1.9));
  out.camera->lookAt(0.5 * lx, 0.5 * ly, 0.5 * lz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAtomisticMd3DPEScene(out, sim);
  return out;
}

void syncAtomisticMd3DPEScene(AtomisticMd3DPeScene& pe_scene, const AtomisticMd3DSolver& sim) {
  if (!pe_scene.atom_cloud || !pe_scene.atom_cloud->geometry) return;
  const auto& atoms = sim.atoms();
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(atoms.size() * 3);
  col.reserve(atoms.size() * 3);

  for (const auto& a : atoms) {
    pos.push_back(static_cast<float>(a.x * 0.1));
    pos.push_back(static_cast<float>(a.y * 0.1));
    pos.push_back(static_cast<float>(a.z * 0.1));

    // Highlight strained/cleaving high-potential atoms in bright gold-crimson vs bonded cyan-blue
    const double e_strain = std::clamp((a.pe_ev + 4.0) / 2.2, 0.0, 1.0);
    fs::Color c = (a.species == 1)
        ? fs::Color(0xf0883eu).lerp(fs::Color(0xfff5c0u), e_strain)
        : fs::Color(0x388bfdu).lerp(fs::Color(0xff7b72u), e_strain);
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }

  auto pos_attr = fs::attr(std::move(pos), 3);
  pos_attr->setDynamic();
  auto col_attr = fs::attr(std::move(col), 3);
  col_attr->setDynamic();
  pe_scene.atom_cloud->geometry->setAttribute("position", std::move(pos_attr));
  pe_scene.atom_cloud->geometry->setAttribute("color", std::move(col_attr));

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

FftCpfem3DPeScene buildFftCpfem3DPEScene(const FftCpfemPolycrystal3DSolver& sim) {
  FftCpfem3DPeScene out{};
  const int n = sim.config().grid_n;
  const double pitch = 0.14 / static_cast<double>(n);

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_fft_cpfem3d_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.0, 0.0, 0.24, true);

  addEngineeringFloorGrid(*out.scene, 0.0, -0.09, 0.0, 0.22, 10);

  out.grain_group = fs::make<fs::Group>();
  out.grain_group->name = "fft_cpfem_voronoi_rve";
  auto vox_geo = fs::boxGeometry(pitch * 0.94, pitch * 0.94, pitch * 0.94);
  auto grain_tex = proceduralBrushedMetalTexture();

  const auto& gids = sim.grainIds();
  const auto& mises = sim.voxelMisesMpa();
  const double peak_m = std::max(1.0, sim.lastSummary().peak_local_mises_mpa);
  const double avg_m = std::max(1.0, sim.lastSummary().homogenized_yield_mpa);

  // Render outer shell of the 3D polycrystal cube (plus cutaway quadrant to reveal interior grain boundaries!)
  for (int z = 0; z < n; ++z) {
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) {
        const bool cut_corner = (x >= n / 2 && y >= n / 2 && z >= n / 2);
        if (cut_corner) continue;
        const bool on_shell = (x == 0 || x == n - 1 || y == 0 || y == n - 1 || z == 0 || z == n - 1 ||
                               (x == n / 2 - 1 && y >= n / 2 && z >= n / 2) ||
                               (y == n / 2 - 1 && x >= n / 2 && z >= n / 2) ||
                               (z == n / 2 - 1 && x >= n / 2 && y >= n / 2));
        if (!on_shell) continue;

        const std::size_t id = static_cast<std::size_t>((z * n + y) * n + x);
        const int g = gids[id];
        const double vm = mises[id];
        const double hot = std::clamp((vm - 0.75 * avg_m) / std::max(20.0, peak_m - 0.75 * avg_m), 0.0, 1.0);
        // Distinct crystal grain hue blended with local grain-boundary Mises hotspot
        const std::uint32_t grain_pal[6] = {0x388bfdu, 0x2ea043u, 0x8957e5u, 0x1f6febu, 0x2f81f7u, 0x3fb950u};
        fs::Color base_c(grain_pal[static_cast<std::size_t>(g % 6)]);
        const fs::Color c = base_c.lerp(fs::Color(0xff7b72u), hot * 0.80);

        fs::MaterialParams gmp{};
        gmp.color = c;
        gmp.map = grain_tex;
        gmp.specular = fs::Color(0x98b4d0u);
        gmp.shininess = 74.0;
        auto mat = fs::phong(gmp);
        auto mesh = fs::make<fs::Mesh>(vox_geo, mat);
        mesh->name = "cpfem_grain_" + std::to_string(g);
        mesh->castShadow = true;
        mesh->receiveShadow = true;
        mesh->position.set(
            (static_cast<double>(x) + 0.5 - 0.5 * n) * pitch,
            (static_cast<double>(y) + 0.5 - 0.5 * n) * pitch,
            (static_cast<double>(z) + 0.5 - 0.5 * n) * pitch);
        mesh->userData["grain_id"] = static_cast<double>(g);
        mesh->userData["von_mises_mpa"] = vm;
        mesh->userData["macro_yield_mpa"] = avg_m;
        out.grain_group->add(mesh);
        out.voxel_meshes.push_back(std::move(mesh));
      }
    }
  }
  out.scene->add(out.grain_group);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.18, 0.14, 0.24);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  out.scene->updateMatrixWorld(true);
  return out;
}

// ============================================================================
// Scene 20: Interactive 3D World & Structure Builder (`pe_worldedit`)
// ============================================================================

WorldBuilderPeScene buildWorldBuilderPEScene(
    const SceneBuilderPhysics& sim,
    const std::string& selected_id) {
  WorldBuilderPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_world_builder_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 2.4, 0.0, 8.5, true);
  addEngineeringFloorGrid(*out.scene, 0.0, 0.002, 0.0, 6.5, 13);

  out.elements_group = fs::make<fs::Group>();
  out.elements_group->name = "world_builder_elements";

  auto conc_tex = proceduralConcreteMasonryTexture();
  auto wood_tex = proceduralTimberGrainTexture();
  auto metal_tex = proceduralBrushedMetalTexture();

  for (const auto& st : sim.states()) {
    auto geo = fs::boxGeometry(std::max(0.05, st.sx), std::max(0.05, st.sy), std::max(0.05, st.sz));
    fs::MaterialPtr mat;
    if (st.kind == "glass") {
      mat = createRefractiveGlassWaterMaterial(false, 1.52, 0.62, 0.90, 1.0, "builder_glass_panel");
    } else {
      fs::MaterialParams mp{};
      mp.color = fs::Color(st.color_hex);
      const bool is_wood = (st.material_id.find("pine") != std::string::npos || st.kind == "timber");
      const bool is_metal = (st.material_id.find("steel") != std::string::npos || st.kind == "armor_plate");
      mp.map = is_wood ? wood_tex : (is_metal ? metal_tex : conc_tex);
      mp.shininess = is_metal ? 84.0 : (is_wood ? 18.0 : 28.0);
      if (is_metal) mp.specular = fs::Color(0xa6c0dau);
      mat = fs::phong(mp);
      if (is_metal) {
        mat->patch = createMetallicIblBumpPatch(0.84, 0.24, 0.36);
        mat->side = fs::Side::Double;
      }
    }
    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = st.id;
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.elements_group->add(mesh);
    out.element_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.elements_group);

  // Live cyan dimension measurement lines migrated from DriveSim `editor/tools/dimension`
  auto dim_geo = fs::make<fs::BufferGeometry>();
  auto dim_mat = fs::lineBasic({.color = fs::Color(0x38f0ffu), .name = "worldedit_dimension_lines"});
  out.dimension_lines = fs::make<fs::LineSegments>(dim_geo, dim_mat);
  out.dimension_lines->name = "worldedit_dimension_lines";
  out.scene->add(out.dimension_lines);

  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.05, 160.0);
  out.camera->position.set(6.5, 5.2, 8.2);
  out.camera->lookAt(0.0, 2.2, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncWorldBuilderPEScene(out, sim, selected_id);
  return out;
}

void syncWorldBuilderPEScene(
    WorldBuilderPeScene& pe_scene,
    const SceneBuilderPhysics& sim,
    const std::string& selected_id) {
  const auto& states = sim.states();
  const std::size_t n = std::min(states.size(), pe_scene.element_meshes.size());
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

  for (std::size_t i = 0; i < n; ++i) {
    const auto& s = states[i];
    auto& mesh = pe_scene.element_meshes[i];
    mesh->position.set(s.sim_x, s.sim_y, s.sim_z);
    mesh->rotation.set(s.tilt_rad * 0.4, s.yaw_deg * kDegToRad, s.tilt_rad);

    if (mesh->material && mesh->material->type == fs::MaterialType::Phong) {
      std::uint32_t hex = (s.safety_factor < 2.2 || s.failed)
          ? safetyFactorToHexColor(s.safety_factor, s.failed)
          : s.color_hex;
      mesh->material->color.setHex(static_cast<double>(hex));
      if (!selected_id.empty() && s.id == selected_id) {
        mesh->material->emissive.setHex(0x28b8ffu);
        mesh->material->emissiveIntensity = 0.55;
      } else {
        mesh->material->emissive.setHex(0x000000u);
        mesh->material->emissiveIntensity = 0.0;
      }
    }
    mesh->userData["safety_factor"] = s.safety_factor;
    mesh->userData["axial_mpa"] = s.axial_stress_mpa;
    mesh->userData["bending_mpa"] = s.bending_stress_mpa;
    mesh->userData["mass_kg"] = s.mass_kg;
    mesh->userData["failed"] = s.failed ? 1.0 : 0.0;
  }

  // Update DriveSim-migrated live 3D engineering dimension lines for selected element
  if (pe_scene.dimension_lines && pe_scene.dimension_lines->geometry) {
    std::vector<float> pts;
    const std::string targetId = !selected_id.empty()
        ? selected_id
        : (!states.empty() ? states.back().id : std::string{});
    if (!targetId.empty()) {
      const auto dims = sim.editor().measureDimensions(targetId, 12.0);
      pts.reserve(dims.size() * 6u);
      for (const auto& d : dims) {
        pts.push_back(static_cast<float>(d.x1));
        pts.push_back(static_cast<float>(d.y1));
        pts.push_back(static_cast<float>(d.z1));
        pts.push_back(static_cast<float>(d.x2));
        pts.push_back(static_cast<float>(d.y2));
        pts.push_back(static_cast<float>(d.z2));
      }
    }
    const bool hasDims = !pts.empty();
    if (!hasDims) pts.assign(6, 0.0f);
    pe_scene.dimension_lines->geometry->setAttribute("position", fs::attr(std::move(pts), 3));
    pe_scene.dimension_lines->visible = hasDims;
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

// ============================================================================
// Scene 21: 3D Water / Ice / Steam Hydrodynamics + Refractive Marching Isosurface
// ============================================================================

Fluid3DPhasePeScene buildFluid3DPhasePEScene(const Fluid3DPhaseSolver& sim) {
  Fluid3DPhasePeScene out{};
  const auto& cfg = sim.config();
  const double cx = 0.5 * cfg.domain_lx_m;
  const double cy = 0.5 * cfg.domain_ly_m;
  const double cz = 0.5 * cfg.domain_lz_m;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_fluid3d_phase_scene";
  out.scene->background = fs::Color(0x0a111c);

  setupStudioLightingRig(*out.scene, cx, cy, cz, 0.65, true);
  addEngineeringFloorGrid(*out.scene, cx, -0.004, cz, 0.52, 12);

  // Heated or cryogenic thermal base plate underneath the tank
  auto plate_geo = fs::boxGeometry(cfg.domain_lx_m, 0.016, cfg.domain_lz_m);
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0x2a3544u);
  pmp.map = proceduralBrushedMetalTexture();
  pmp.shininess = 72.0;
  auto plate_mat = fs::phong(pmp);
  if (cfg.base_heater_temp_k > 365.0) {
    plate_mat->emissive.setHex(0xff521bu);
    plate_mat->emissiveIntensity = 1.25;
  } else if (cfg.base_heater_temp_k < 268.0) {
    plate_mat->emissive.setHex(0x4fc3f7u);
    plate_mat->emissiveIntensity = 0.65;
  }
  out.thermal_plate_mesh = fs::make<fs::Mesh>(plate_geo, plate_mat);
  out.thermal_plate_mesh->name = "fluid_thermal_base_plate";
  out.thermal_plate_mesh->position.set(cx, -0.008, cz);
  out.thermal_plate_mesh->receiveShadow = true;
  out.scene->add(out.thermal_plate_mesh);

  // Subtle wireframe glass aquarium tank boundaries
  std::vector<float> boxPts;
  auto seg = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
    boxPts.insert(boxPts.end(), {
        static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z0),
        static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(z1)});
  };
  const double lx = cfg.domain_lx_m, ly = cfg.domain_ly_m, lz = cfg.domain_lz_m;
  seg(0, 0, 0, lx, 0, 0); seg(lx, 0, 0, lx, 0, lz); seg(lx, 0, lz, 0, 0, lz); seg(0, 0, lz, 0, 0, 0);
  seg(0, ly, 0, lx, ly, 0); seg(lx, ly, 0, lx, ly, lz); seg(lx, ly, lz, 0, ly, lz); seg(0, ly, lz, 0, ly, 0);
  seg(0, 0, 0, 0, ly, 0); seg(lx, 0, 0, lx, ly, 0); seg(lx, 0, lz, lx, ly, lz); seg(0, 0, lz, 0, ly, lz);
  auto tank_geo = fs::make<fs::BufferGeometry>();
  tank_geo->setAttribute("position", fs::attr(std::move(boxPts), 3));
  auto tank_lines = fs::make<fs::LineSegments>(tank_geo, fs::lineBasic({.color = fs::Color(0x4b6a88u)}));
  tank_lines->name = "fluid_tank_frame";
  out.scene->add(tank_lines);

  // Rigid concrete pier obstacle (for DamBreakPillar3D)
  if (sim.hasObstacle()) {
    const auto mn = sim.obstacleMin();
    const auto mx = sim.obstacleMax();
    auto obs_geo = fs::boxGeometry(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]);
    fs::MaterialParams omp{};
    omp.color = fs::Color(0x8e99a6u);
    omp.map = proceduralConcreteMasonryTexture();
    omp.shininess = 22.0;
    out.obstacle_mesh = fs::make<fs::Mesh>(obs_geo, fs::phong(omp));
    out.obstacle_mesh->name = "dam_break_concrete_pier";
    out.obstacle_mesh->position.set(0.5 * (mn[0] + mx[0]), 0.5 * (mn[1] + mx[1]), 0.5 * (mn[2] + mx[2]));
    out.obstacle_mesh->castShadow = true;
    out.obstacle_mesh->receiveShadow = true;
    out.scene->add(out.obstacle_mesh);
  }

  // Smooth watertight 3D Marching Isosurface shaded with Screen-Space Refraction + Fresnel + Caustics!
  auto iso_geo = fs::make<fs::BufferGeometry>();
  auto iso_mat = createRefractiveGlassWaterMaterial(true, 1.333, 0.30, 0.78, 1.0, "water3d_refractive_surface");
  out.isosurface_mesh = fs::make<fs::Mesh>(iso_geo, iso_mat);
  out.isosurface_mesh->name = "water3d_isosurface";
  out.isosurface_mesh->renderOrder = 2;
  out.scene->add(out.isosurface_mesh);

  // Lit 3D Sphere particle cloud (shows individual ice crystals, water droplets, & rising steam bubbles)
  auto pts_geo = fs::make<fs::BufferGeometry>();
  auto pts_mat = createLitSphereParticlesMaterial(11.0, 1.25, "water3d_phase_particles");
  out.particle_cloud = fs::make<fs::Points>(pts_geo, pts_mat);
  out.particle_cloud->name = "water3d_particle_cloud";
  out.scene->add(out.particle_cloud);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(cx + 0.38, cy + 0.34, cz + 0.68);
  out.camera->lookAt(cx, cy * 0.8, cz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncFluid3DPhasePEScene(out, sim, true);
  return out;
}

void syncFluid3DPhasePEScene(
    Fluid3DPhasePeScene& pe_scene,
    const Fluid3DPhaseSolver& sim,
    bool show_isosurface) {
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  std::vector<std::array<double, 3>> isoPos;
  std::vector<std::array<double, 3>> isoCol;
  pos.reserve(pts.size() * 3u);
  col.reserve(pts.size() * 3u);
  if (show_isosurface) {
    isoPos.reserve(pts.size());
    isoCol.reserve(pts.size());
  }

  for (const auto& p : pts) {
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(static_cast<float>(p.z));

    fs::Color c(0x2898f8u);
    if (p.phase == FluidPhaseState::IceSolid) {
      c = fs::Color(0xd2f4ffu);  // Crystalline frosty cyan-white ice
    } else if (p.phase == FluidPhaseState::SteamVapor) {
      c = fs::Color(0xfff1d6u);  // Glowing hot rising steam plume
    } else {
      const double spd = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
      const double foam = std::clamp(spd / 3.2, 0.0, 1.0);
      const double hot = std::clamp((p.temperature_k - 300.0) / 73.0, 0.0, 1.0);
      c = fs::Color(0x1d7ee8u).lerp(fs::Color(0x88e8ffu), foam * 0.72);
      if (hot > 0.05) c = c.lerp(fs::Color(0xff9f43u), hot * 0.45);
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
    if (show_isosurface && p.phase != FluidPhaseState::SteamVapor) {
      isoPos.push_back({p.x, p.y, p.z});
      isoCol.push_back({c.r, c.g, c.b});
    }
  }

  if (pe_scene.particle_cloud && pe_scene.particle_cloud->geometry) {
    auto pos_attr = fs::attr(std::move(pos), 3);
    pos_attr->setDynamic();
    auto col_attr = fs::attr(std::move(col), 3);
    col_attr->setDynamic();
    pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pos_attr));
    pe_scene.particle_cloud->geometry->setAttribute("color", std::move(col_attr));
    // Show particles when isosurface off OR when steam vapor droplets are rising
    pe_scene.particle_cloud->visible = (!show_isosurface) || (sim.lastSummary().steam_count > 0);
  }

  if (pe_scene.isosurface_mesh && pe_scene.isosurface_mesh->geometry) {
    pe_scene.isosurface_mesh->visible = show_isosurface && !isoPos.empty();
    if (pe_scene.isosurface_mesh->visible) {
      const auto& cfg = sim.config();
      const auto mesh = MarchingIsosurface3D::extractFromParticles(
          isoPos, isoCol,
          {0.0, 0.0, 0.0},
          {cfg.domain_lx_m, cfg.domain_ly_m, cfg.domain_lz_m},
          18, 14, 14, cfg.smoothing_h_m * 1.15, 0.30);
      MarchingIsosurface3D::updatePeBufferGeometry(*pe_scene.isosurface_mesh->geometry, mesh);
    }
  }

  if (pe_scene.obstacle_mesh) {
    pe_scene.obstacle_mesh->userData["impact_force_n"] = sim.lastSummary().obstacle_impact_force_n;
    pe_scene.obstacle_mesh->userData["peak_pressure_kpa"] = sim.lastSummary().peak_pressure_kpa;
  }
  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

// ============================================================================
// Scene 22: Full 3D MUSCL-HLLC Compressible Blast + Arrhenius Combustion Fireball
// ============================================================================

Blast3DCombustionPeScene buildBlast3DCombustionPEScene(const Blast3DCombustionSolver& sim) {
  Blast3DCombustionPeScene out{};
  const auto& cfg = sim.config();
  const double cx = 0.5 * cfg.domain_lx_m;
  const double cy = 0.38 * cfg.domain_ly_m;
  const double cz = 0.5 * cfg.domain_lz_m;

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_blast3d_combustion_scene";
  out.scene->background = fs::Color(0x090d14);

  setupStudioLightingRig(*out.scene, cx, cy, cz, std::max(cfg.domain_lx_m, cfg.domain_lz_m) * 0.65, true);
  addEngineeringFloorGrid(*out.scene, cx, -0.02, cz, 0.58 * cfg.domain_lx_m, 14);

  // 3D volumetric shockfront + combustion fireball extracted via 3D Marching Isosurface
  auto iso_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams smp{};
  smp.vertexColors = true;
  smp.transparent = true;
  smp.opacity = 0.68;
  smp.side = fs::Side::Double;
  smp.emissive = fs::Color(0xff6b2bu);
  smp.emissiveIntensity = 0.55;
  smp.shininess = 42.0;
  smp.name = "blast3d_shock_fireball_iso";
  auto iso_mat = fs::phong(smp);
  out.shock_isosurface_mesh = fs::make<fs::Mesh>(iso_geo, iso_mat);
  out.shock_isosurface_mesh->name = "blast3d_shock_isosurface";
  out.scene->add(out.shock_isosurface_mesh);

  // Glowing 3D velocity-stretched combustion ember ribbons
  auto emb_geo = fs::make<fs::BufferGeometry>();
  auto emb_mat = createSparkRibbonMaterial("blast3d_ember_ribbons");
  out.ember_ribbons = fs::make<fs::Mesh>(emb_geo, emb_mat);
  out.ember_ribbons->name = "blast3d_ember_ribbons";
  out.scene->add(out.ember_ribbons);

  // 3D textured breaching concrete building wall & roof panels
  out.panel_group = fs::make<fs::Group>();
  out.panel_group->name = "blast3d_building_panels";
  auto conc_tex = proceduralConcreteMasonryTexture();
  for (const auto& p : sim.panels()) {
    auto pgeo = fs::boxGeometry(p.sx, p.sy, p.sz);
    fs::MaterialParams pmp{};
    pmp.color = fs::Color(0x6c7a89u);
    pmp.map = conc_tex;
    pmp.shininess = 22.0;
    auto mesh = fs::make<fs::Mesh>(pgeo, fs::phong(pmp));
    mesh->name = "blast3d_panel_" + std::to_string(p.id);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.panel_group->add(mesh);
    out.panel_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.panel_group);

  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.1, 200.0);
  out.camera->position.set(cx + 12.5, cy + 10.5, cz + 23.0);
  out.camera->lookAt(cx, cy, cz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncBlast3DCombustionPEScene(out, sim);
  return out;
}

void syncBlast3DCombustionPEScene(Blast3DCombustionPeScene& pe_scene, const Blast3DCombustionSolver& sim) {
  const auto& cfg = sim.config();
  const int nx = cfg.nx, ny = cfg.ny, nz = cfg.nz;
  const std::size_t nTot = static_cast<std::size_t>(nx * ny * nz);

  // Build normalized scalar shock+thermal intensity field for smooth 3D isosurface extraction
  std::vector<float> field(nTot, 0.0f);
  std::vector<float> rgb(nTot * 3u, 0.0f);
  for (int iz = 0; iz < nz; ++iz) {
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) {
        const std::size_t id = static_cast<std::size_t>(ix + nx * (iy + ny * iz));
        const double dp_kpa = std::max(0.0, (sim.cellPressurePa(ix, iy, iz) - 101325.0) * 1e-3);
        const double tk = sim.cellTemperatureK(ix, iy, iz);
        const double pNorm = std::clamp(std::log1p(dp_kpa / 18.0) / 3.4, 0.0, 1.0);
        const double tNorm = std::clamp((tk - 340.0) / 2200.0, 0.0, 1.0);
        field[id] = static_cast<float>(std::max(pNorm, tNorm));

        fs::Color c = (tNorm > 0.25)
            ? fs::Color(0xff5222u).lerp(fs::Color(0xfff7c8u), std::clamp(tNorm, 0.0, 1.0))
            : fs::Color(0x38bdf8u).lerp(fs::Color(0xff9f43u), pNorm);
        rgb[id * 3u + 0u] = static_cast<float>(c.r);
        rgb[id * 3u + 1u] = static_cast<float>(c.g);
        rgb[id * 3u + 2u] = static_cast<float>(c.b);
      }
    }
  }

  if (pe_scene.shock_isosurface_mesh && pe_scene.shock_isosurface_mesh->geometry) {
    const auto iso = MarchingIsosurface3D::extractFromField(
        field, rgb, nx, ny, nz,
        {0.0, 0.0, 0.0},
        {cfg.domain_lx_m, cfg.domain_ly_m, cfg.domain_lz_m},
        0.36f);
    MarchingIsosurface3D::updatePeBufferGeometry(*pe_scene.shock_isosurface_mesh->geometry, iso);
  }

  if (pe_scene.ember_ribbons) {
    const auto& embs = sim.embers();
    std::vector<std::array<double, 3>> rpos, rvel, rcol;
    rpos.reserve(embs.size());
    rvel.reserve(embs.size());
    rcol.reserve(embs.size());
    for (const auto& e : embs) {
      rpos.push_back({e.x, e.y, e.z});
      rvel.push_back({e.vx, e.vy, e.vz});
      const double hot = std::clamp((e.temp_k - 600.0) / 2000.0, 0.0, 1.0);
      const fs::Color cc = fs::Color(0xff6b2bu).lerp(fs::Color(0xfff6c0u), hot);
      rcol.push_back({cc.r, cc.g, cc.b});
    }
    pe_scene.ember_ribbons->geometry = buildMotionSparkRibbonGeometry(rpos, rvel, rcol, 0.09, 0.0045);
  }

  const auto& panels = sim.panels();
  const std::size_t np = std::min(panels.size(), pe_scene.panel_meshes.size());
  for (std::size_t i = 0; i < np; ++i) {
    const auto& p = panels[i];
    auto& mesh = pe_scene.panel_meshes[i];
    mesh->position.set(p.cx, p.cy, p.cz);
    mesh->rotation.set(p.rot_rad * 0.4, p.rot_rad * 0.3, -p.rot_rad);
    if (mesh->material) {
      const double dmg = std::clamp((p.peak_pressure_pa - 101325.0) / std::max(1000.0, p.breach_overpressure_pa), 0.0, 1.0);
      mesh->material->color = fs::Color(0x6c7a89u).lerp(fs::Color(0xf85149u), dmg);
    }
    mesh->userData["panel_id"] = static_cast<double>(p.id);
    mesh->userData["peak_kpa"] = (p.peak_pressure_pa - 101325.0) * 1e-3;
    mesh->userData["breached"] = p.breached ? 1.0 : 0.0;
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

AssemblyContactPeScene buildAssemblyContactPEScene(const AssemblyContactSolver& sim) {
  AssemblyContactPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_assembly_contact_scene";
  out.scene->background = fs::Color(0x0b1018);

  double cx = 0.14, cy = 0.12, cz = 0.10;
  double span = 0.34;
  if (!sim.parts().empty()) {
    double minx = 1e30, miny = 1e30, minz = 1e30;
    double maxx = -1e30, maxy = -1e30, maxz = -1e30;
    for (const auto& p : sim.parts()) {
      minx = std::min(minx, p.x - 0.5 * p.sx);
      miny = std::min(miny, p.y - 0.5 * p.sy);
      minz = std::min(minz, p.z - 0.5 * p.sz);
      maxx = std::max(maxx, p.x + 0.5 * p.sx);
      maxy = std::max(maxy, p.y + 0.5 * p.sy);
      maxz = std::max(maxz, p.z + 0.5 * p.sz);
    }
    cx = 0.5 * (minx + maxx);
    cy = 0.5 * (miny + maxy);
    cz = 0.5 * (minz + maxz);
    span = std::max({0.25, maxx - minx, maxy - miny, maxz - minz});
  }

  setupStudioLightingRig(*out.scene, cx, cy, cz, span * 1.4, true);
  addEngineeringFloorGrid(*out.scene, cx, -0.01, cz, span * 0.95, 12);

  out.parts_group = fs::make<fs::Group>();
  out.parts_group->name = "assembly_parts_group";
  out.joints_group = fs::make<fs::Group>();
  out.joints_group->name = "assembly_joints_group";
  out.loads_group = fs::make<fs::Group>();
  out.loads_group->name = "assembly_loads_group";

  auto metal_tex = proceduralBrushedMetalTexture();
  auto conc_tex = proceduralConcreteMasonryTexture();

  for (const auto& p : sim.parts()) {
    std::shared_ptr<fs::BufferGeometry> geo;
    if (p.is_custom_mesh && !p.custom_tris.empty()) {
      geo = fs::make<fs::BufferGeometry>();
      std::vector<float> pos;
      std::vector<float> nrm;
      pos.reserve(p.custom_tris.size() * 9u);
      nrm.reserve(p.custom_tris.size() * 9u);
      for (const auto& t : p.custom_tris) {
        const double ux = t[3] - t[0], uy = t[4] - t[1], uz = t[5] - t[2];
        const double vx = t[6] - t[0], vy = t[7] - t[1], vz = t[8] - t[2];
        double nx = uy * vz - uz * vy;
        double ny = uz * vx - ux * vz;
        double nz = ux * vy - uy * vx;
        const double nl = std::max(1e-9, std::sqrt(nx * nx + ny * ny + nz * nz));
        nx /= nl; ny /= nl; nz /= nl;
        for (int k = 0; k < 3; ++k) {
          pos.push_back(static_cast<float>(t[static_cast<std::size_t>(k * 3 + 0)] - p.x));
          pos.push_back(static_cast<float>(t[static_cast<std::size_t>(k * 3 + 1)] - p.y));
          pos.push_back(static_cast<float>(t[static_cast<std::size_t>(k * 3 + 2)] - p.z));
          nrm.push_back(static_cast<float>(nx));
          nrm.push_back(static_cast<float>(ny));
          nrm.push_back(static_cast<float>(nz));
        }
      }
      geo->setAttribute("position", fs::attr(std::move(pos), 3));
      geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
    } else {
      geo = fs::boxGeometry(p.sx, p.sy, p.sz);
    }

    fs::MaterialPtr mat;
    if (p.kind == "glass" || p.material_id.find("glass") != std::string::npos) {
      const std::string gname = "asm_glass_" + p.id;
      mat = createRefractiveGlassWaterMaterial(false, 1.52, 0.55, 0.90, 1.0, gname.c_str());
    } else {
      fs::MaterialParams mp{};
      mp.color = fs::Color(p.color_hex);
      const bool is_metal = (p.material_id.find("steel") != std::string::npos ||
                             p.material_id.find("al_") != std::string::npos);
      mp.map = is_metal ? metal_tex : conc_tex;
      mp.shininess = is_metal ? 92.0 : 28.0;
      mp.specular = fs::Color(is_metal ? 0xb8d4f0u : 0x475569u);
      mp.name = "asm_part_" + p.id;
      mat = fs::phong(mp);
      if (is_metal) {
        mat->patch = createMetallicIblBumpPatch(0.75, 0.28, 0.25);
      }
    }

    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = "asm_part_" + p.id;
    mesh->position.set(p.x, p.y, p.z);
    mesh->rotation.y = p.yaw_deg * (3.14159265358979323846 / 180.0);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.parts_group->add(mesh);
    out.part_meshes.push_back(std::move(mesh));
  }

  // Visual Bolt Clusters, Glowing Weld Seams, and Contact Pads
  for (const auto& j : sim.joints()) {
    std::shared_ptr<fs::BufferGeometry> jgeo;
    if (j.kind == AssemblyJointKind::Bolted) {
      const double r = std::clamp(j.bolt_diameter_mm * 0.0008, 0.006, 0.022);
      jgeo = fs::cylinderGeometry(r, r, std::max(0.03, r * 3.5), 10);
    } else if (j.kind == AssemblyJointKind::Welded) {
      const double t = std::clamp(j.weld_throat_mm * 0.0014, 0.008, 0.024);
      jgeo = fs::boxGeometry(t, t, std::max(0.05, j.weld_length_m * 0.85));
    } else {
      jgeo = fs::boxGeometry(0.012, 0.08, 0.08);
    }
    fs::MaterialParams jmp{};
    jmp.color = fs::Color(j.kind == AssemblyJointKind::Bolted ? 0xf59e0bu : 0xf97316u);
    jmp.emissive = fs::Color(0xff7b29u);
    jmp.emissiveIntensity = (j.kind == AssemblyJointKind::Welded) ? 0.45 : 0.18;
    jmp.shininess = 110.0;
    jmp.name = "asm_joint_" + j.id;
    auto jmesh = fs::make<fs::Mesh>(jgeo, fs::phong(jmp));
    jmesh->name = "asm_joint_" + j.id;
    jmesh->position.set(j.cx, j.cy, j.cz);
    if (j.kind == AssemblyJointKind::Bolted) {
      jmesh->rotation.z = 1.5707963;
    }
    out.joints_group->add(jmesh);
    out.joint_meshes.push_back(std::move(jmesh));
  }

  // Visual Cyan Support Anchors & Red 3D Load Force Arrows
  for (const auto& s : sim.supports()) {
    for (const auto& p : sim.parts()) {
      if (p.id != s.part_id) continue;
      auto sgeo = fs::boxGeometry(0.016, p.sy * 0.85, p.sz * 0.85);
      fs::MaterialParams smp{};
      smp.color = fs::Color(0x38bdf8u);
      smp.emissive = fs::Color(0x0284c7u);
      smp.emissiveIntensity = 0.40;
      auto smesh = fs::make<fs::Mesh>(sgeo, fs::phong(smp));
      double sx = p.x, sy = p.y, sz = p.z;
      if (s.face == "-x") sx = p.x - 0.5 * p.sx - 0.009;
      else if (s.face == "+x") sx = p.x + 0.5 * p.sx + 0.009;
      else if (s.face == "-y") { sy = p.y - 0.5 * p.sy - 0.009; smesh->geometry = fs::boxGeometry(p.sx * 0.9, 0.014, p.sz * 0.9); }
      smesh->position.set(sx, sy, sz);
      out.loads_group->add(smesh);
    }
  }
  for (const auto& ld : sim.loads()) {
    const double fm = std::sqrt(ld.fx_n * ld.fx_n + ld.fy_n * ld.fy_n + ld.fz_n * ld.fz_n);
    if (fm < 1.0) continue;
    const double len = std::clamp(0.07 + fm * 1.2e-6, 0.07, 0.16);
    fs::MaterialParams amp{};
    amp.color = fs::Color(0xf85149u);
    amp.emissive = fs::Color(0xf85149u);
    amp.emissiveIntensity = 0.65;
    auto shaft = fs::make<fs::Mesh>(fs::cylinderGeometry(0.006, 0.006, len, 8), fs::phong(amp));
    const double dx = ld.fx_n / fm, dy = ld.fy_n / fm, dz = ld.fz_n / fm;
    shaft->position.set(ld.px - dx * 0.55 * len, ld.py - dy * 0.55 * len, ld.pz - dz * 0.55 * len);
    if (std::abs(dx) > std::abs(dy)) shaft->rotation.z = 1.5707963;
    out.loads_group->add(shaft);
  }

  out.scene->add(out.parts_group);
  out.scene->add(out.joints_group);
  out.scene->add(out.loads_group);

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 20.0);
  out.camera->position.set(cx + span * 0.85, cy + span * 0.68, cz + span * 1.55);
  out.camera->lookAt(cx, cy, cz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAssemblyContactPEScene(out, sim);
  return out;
}

void syncAssemblyContactPEScene(AssemblyContactPeScene& pe_scene, const AssemblyContactSolver& sim) {
  const auto& parts = sim.parts();
  const std::size_t np = std::min(parts.size(), pe_scene.part_meshes.size());
  for (std::size_t i = 0; i < np; ++i) {
    const auto& p = parts[i];
    auto& m = pe_scene.part_meshes[i];
    m->userData["part_id"] = static_cast<double>(i + 1);
    m->userData["safety_factor"] = p.safety_factor;
    m->userData["stress_mpa"] = p.peak_stress_mpa;
    m->userData["mass_kg"] = p.mass_kg;
  }

  const auto& joints = sim.joints();
  const std::size_t nj = std::min(joints.size(), pe_scene.joint_meshes.size());
  for (std::size_t i = 0; i < nj; ++i) {
    const auto& j = joints[i];
    auto& jm = pe_scene.joint_meshes[i];
    const double eff_sf = std::min(j.slip_safety_factor, j.strength_safety_factor);
    if (jm->material) {
      if (j.failed) {
        jm->material->color = fs::Color(0xf85149u);
        jm->material->emissive = fs::Color(0xff2d20u);
        jm->material->emissiveIntensity = 0.95;
      } else if (j.slipped || eff_sf < 1.35) {
        jm->material->color = fs::Color(0xf59e0bu);
        jm->material->emissive = fs::Color(0xd97706u);
        jm->material->emissiveIntensity = 0.65;
      } else {
        jm->material->color = fs::Color(j.kind == AssemblyJointKind::Bolted ? 0x3fb950u : 0xfb923cu);
        jm->material->emissive = fs::Color(j.kind == AssemblyJointKind::Bolted ? 0x16a34au : 0xea580cu);
        jm->material->emissiveIntensity = 0.35;
      }
    }
    jm->userData["joint_sf"] = eff_sf;
    jm->userData["joint_stress_mpa"] = j.equiv_stress_mpa;
    jm->userData["joint_slipped"] = j.slipped ? 1.0 : 0.0;
    jm->userData["joint_failed"] = j.failed ? 1.0 : 0.0;
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

CohesiveFracture3DPeScene buildCohesiveFracture3DPEScene(const CohesiveFracture3DSolver& sim) {
  CohesiveFracture3DPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_cohesive_fracture3d_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.32, 0.0, 1.0, true);
  addEngineeringFloorGrid(*out.scene, 0.0, sim.floorY() - 0.002, 0.0, 0.65, 14);

  out.frags_group = fs::make<fs::Group>();
  out.frags_group->name = "cohesive_fragments_group";

  const bool is_glass = (sim.config().preset == CohesiveFracturePreset3D::TemperedGlassShatter);
  const bool is_ceramic = (sim.config().preset == CohesiveFracturePreset3D::CeramicTileSpall);
  const bool is_metal = (sim.config().preset == CohesiveFracturePreset3D::CastLugOverloadSnap);
  auto tex = is_metal ? proceduralBrushedMetalTexture() : proceduralConcreteMasonryTexture();

  for (const auto& f : sim.fragments()) {
    auto fgeo = fs::boxGeometry(f.sx, f.sy, f.sz);
    fs::MaterialPtr mat;
    if (is_glass) {
      const std::string gname = "czm_glass_" + std::to_string(f.id);
      mat = createRefractiveGlassWaterMaterial(false, 1.52, 0.62, 0.90, 1.0, gname.c_str());
    } else {
      fs::MaterialParams mp{};
      mp.color = fs::Color(is_ceramic ? 0x3b495bu : (is_metal ? 0x6b7c8fu : 0x9ca3afu));
      mp.map = tex;
      mp.shininess = is_metal ? 84.0 : 24.0;
      mp.name = "czm_frag_" + std::to_string(f.id);
      mat = fs::phong(mp);
      if (is_metal) {
        mat->patch = createMetallicIblBumpPatch(0.75, 0.25, 0.30);
      }
    }
    auto mesh = fs::make<fs::Mesh>(fgeo, mat);
    mesh->name = "czm_frag_" + std::to_string(f.id);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.frags_group->add(mesh);
    out.frag_meshes.push_back(std::move(mesh));
  }
  out.scene->add(out.frags_group);

  // Rigid metallic steel impactor sphere
  auto imp_geo = fs::sphereGeometry(sim.impactor().radius, 20, 14);
  fs::MaterialParams imp_mp{};
  imp_mp.color = fs::Color(0xd97706u);
  imp_mp.specular = fs::Color(0xfff3d1u);
  imp_mp.shininess = 120.0;
  imp_mp.name = "czm_steel_impactor";
  auto imp_mat = fs::phong(imp_mp);
  imp_mat->patch = createMetallicIblBumpPatch(0.95, 0.16, 0.12);
  out.impactor_mesh = fs::make<fs::Mesh>(imp_geo, imp_mat);
  out.impactor_mesh->name = "czm_impactor";
  out.impactor_mesh->castShadow = true;
  out.scene->add(out.impactor_mesh);

  // Velocity-stretched 3D fracture crack-tip sparks
  auto spk_geo = fs::make<fs::BufferGeometry>();
  out.spark_ribbons = fs::make<fs::Mesh>(spk_geo, createSparkRibbonMaterial("czm_crack_sparks"));
  out.spark_ribbons->name = "czm_crack_sparks";
  out.scene->add(out.spark_ribbons);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(0.55, 0.56, 0.88);
  out.camera->lookAt(0.0, 0.24, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncCohesiveFracture3DPEScene(out, sim);
  return out;
}

void syncCohesiveFracture3DPEScene(CohesiveFracture3DPeScene& pe_scene, const CohesiveFracture3DSolver& sim) {
  const auto& frags = sim.fragments();
  const std::size_t n = std::min(frags.size(), pe_scene.frag_meshes.size());
  const bool is_glass = (sim.config().preset == CohesiveFracturePreset3D::TemperedGlassShatter);
  const bool is_ceramic = (sim.config().preset == CohesiveFracturePreset3D::CeramicTileSpall);
  const bool is_metal = (sim.config().preset == CohesiveFracturePreset3D::CastLugOverloadSnap);
  const fs::Color intact_col(is_glass ? 0x9be7ffu : (is_ceramic ? 0x475569u : (is_metal ? 0x73859au : 0x9ba3afu)));

  for (std::size_t i = 0; i < n; ++i) {
    const auto& f = frags[i];
    auto& m = pe_scene.frag_meshes[i];
    m->position.set(f.x, f.y, f.z);
    m->quaternion = fs::Quaternion(f.quat[0], f.quat[1], f.quat[2], f.quat[3]);

    if (m->material) {
      if (f.broken_face_count > 0) {
        // Freshly fractured shard shows distinct warm-amber/crimson exposed fracture highlight
        const double frac_u = std::clamp(static_cast<double>(f.broken_face_count) / 4.0, 0.25, 1.0);
        m->material->color = fs::Color(intact_col).lerp(fs::Color(f.detached ? 0xf97316u : 0xef4444u), 0.55 * frac_u);
        m->material->emissive = fs::Color(0xff5222u);
        m->material->emissiveIntensity = f.detached ? 0.18 : 0.42 * frac_u;
      } else if (f.damage_max > 0.08) {
        // Active cohesive process zone glowing ahead of crack tip
        m->material->color = fs::Color(intact_col).lerp(fs::Color(0xfbbf24u), f.damage_max);
        m->material->emissive = fs::Color(0xf59e0bu);
        m->material->emissiveIntensity = 0.55 * f.damage_max;
      } else {
        m->material->color = f.anchored ? fs::Color(0x38bdf8u).lerp(intact_col, 0.55) : intact_col;
        m->material->emissive.setHex(0x000000u);
        m->material->emissiveIntensity = 0.0;
      }
    }
    m->userData["frag_id"] = static_cast<double>(f.id);
    m->userData["cluster_id"] = static_cast<double>(f.cluster_id);
    m->userData["detached"] = f.detached ? 1.0 : 0.0;
    m->userData["broken_faces"] = static_cast<double>(f.broken_face_count);
    m->userData["damage_max"] = f.damage_max;
  }

  if (pe_scene.impactor_mesh) {
    pe_scene.impactor_mesh->position.set(sim.impactor().x, sim.impactor().y, sim.impactor().z);
  }

  if (pe_scene.spark_ribbons) {
    std::vector<std::array<double, 3>> rpos, rvel, rcol;
    for (const auto& sp : sim.sparks()) {
      if (sp.life <= 0.02) continue;
      rpos.push_back({sp.x, sp.y, sp.z});
      rvel.push_back({sp.vx, sp.vy, sp.vz});
      rcol.push_back({1.0, 0.65 + 0.30 * sp.life, 0.25 + 0.55 * sp.life});
    }
    pe_scene.spark_ribbons->geometry = buildMotionSparkRibbonGeometry(rpos, rvel, rcol, 0.008, 0.015);
  }

  if (pe_scene.scene) {
    pe_scene.scene->updateMatrixWorld(true);
  }
}

// ============================================================================
// Scene 25: Unstructured 3D Tet10 Contact FEM + Augmented-Lagrangian Friction
// ============================================================================
Tet10ContactPeScene buildTet10ContactPEScene(const Tet10ContactFemSolver& sim) {
  Tet10ContactPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_tet10_contact_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.02, 0.0, 0.22, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.045, 0.0, 0.14, 14);

  const auto& nodes = sim.nodes();
  const auto& elems = sim.elements();
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr_patch = createPbrClearcoatSssPatch(0.55, 0.72, 0.0, 0.22);

  for (std::size_t i = 0; i < elems.size(); ++i) {
    const auto& el = elems[i];
    double cx = 0.0, cy = 0.0, cz = 0.0;
    double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9, minz = 1e9, maxz = -1e9;
    for (int k = 0; k < 4; ++k) {
      const auto& nd = nodes[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      cx += nd.x0; cy += nd.y0; cz += nd.z0;
      minx = std::min(minx, nd.x0); maxx = std::max(maxx, nd.x0);
      miny = std::min(miny, nd.y0); maxy = std::max(maxy, nd.y0);
      minz = std::min(minz, nd.z0); maxz = std::max(maxz, nd.z0);
    }
    const double sx = std::max(0.004, (maxx - minx) * 0.72);
    const double sy = std::max(0.004, (maxy - miny) * 0.72);
    const double sz = std::max(0.004, (maxz - minz) * 0.72);
    auto geo = fs::boxGeometry(sx, sy, sz);
    fs::MaterialParams mp{};
    mp.color = fs::Color(el.body_id == 0 ? 0x60a5fau : 0x94a3b8u);
    mp.map = metal_tex;
    mp.shininess = 96.0;
    mp.name = "tet10_el_" + std::to_string(i);
    auto mat = fs::phong(mp);
    mat->patch = pbr_patch;
    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = "tet10_elem_" + std::to_string(i);
    mesh->position.set(0.25 * cx, 0.25 * cy, 0.25 * cz);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.scene->add(mesh);
    out.elem_meshes.push_back(std::move(mesh));
  }

  for (std::size_t i = 0; i < sim.contacts().size(); ++i) {
    auto cgeo = fs::sphereGeometry(0.0026, 12, 8);
    fs::MaterialParams cmp{};
    cmp.color = fs::Color(0xfbbf24u);
    cmp.emissive = fs::Color(0xf97316u);
    cmp.emissiveIntensity = 0.85;
    cmp.name = "tet10_cp_" + std::to_string(i);
    auto cmat = fs::phong(cmp);
    auto cm = fs::make<fs::Mesh>(cgeo, cmat);
    cm->name = "tet10_contact_" + std::to_string(i);
    out.scene->add(cm);
    out.contact_markers.push_back(std::move(cm));
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.002, 10.0);
  out.camera->position.set(0.09, 0.08, 0.14);
  out.camera->lookAt(0.0, 0.015, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncTet10ContactPEScene(out, sim);
  return out;
}

void syncTet10ContactPEScene(Tet10ContactPeScene& pe_scene, const Tet10ContactFemSolver& sim) {
  const auto& nodes = sim.nodes();
  const auto& elems = sim.elements();
  const double max_vm = std::max(10.0, sim.lastSummary().max_von_mises_mpa);
  const std::size_t ne = std::min(elems.size(), pe_scene.elem_meshes.size());

  for (std::size_t i = 0; i < ne; ++i) {
    const auto& el = elems[i];
    auto& m = pe_scene.elem_meshes[i];
    double cx = 0.0, cy = 0.0, cz = 0.0;
    for (int k = 0; k < 4; ++k) {
      const auto& nd = nodes[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      cx += nd.x0 + std::clamp(nd.ux * 18.0, -0.012, 0.012);
      cy += nd.y0 + std::clamp(nd.uy * 18.0, -0.012, 0.012);
      cz += nd.z0 + std::clamp(nd.uz * 18.0, -0.012, 0.012);
    }
    m->position.set(0.25 * cx, 0.25 * cy, 0.25 * cz);
    const double u = std::clamp((el.von_mises_pa * 1e-6) / max_vm, 0.0, 1.0);
    if (m->material) {
      const fs::Color base(el.body_id == 0 ? 0x3b82f6u : 0x64748bu);
      const fs::Color hot = (u > 0.65) ? fs::Color(0xef4444u) : fs::Color(0xf59e0bu);
      m->material->color = fs::Color(base).lerp(hot, std::pow(u, 0.72));
      m->material->emissive = fs::Color(0xf97316u);
      m->material->emissiveIntensity = (u > 0.55) ? (u - 0.55) * 0.85 : 0.0;
    }
    m->userData["von_mises_mpa"] = el.von_mises_pa * 1e-6;
    m->userData["safety_factor"] = el.safety_factor;
    m->userData["body_id"] = static_cast<double>(el.body_id);
  }

  const auto& cps = sim.contacts();
  const std::size_t nc = std::min(cps.size(), pe_scene.contact_markers.size());
  for (std::size_t i = 0; i < nc; ++i) {
    const auto& cp = cps[i];
    auto& cm = pe_scene.contact_markers[i];
    const auto& na = nodes[static_cast<std::size_t>(cp.node_a)];
    const auto& nb = nodes[static_cast<std::size_t>(cp.node_b)];
    cm->visible = cp.active;
    cm->position.set(0.5 * (na.x0 + nb.x0), 0.5 * (na.y0 + nb.y0), 0.5 * (na.z0 + nb.z0));
    const double s = std::clamp(0.7 + (cp.contact_pressure_pa * 1e-6) / 300.0, 0.7, 2.2);
    cm->scale.set(s, s, s);
    if (cm->material) {
      cm->material->color = fs::Color(cp.slipping ? 0xef4444u : 0xfbbf24u);
      cm->material->emissive = fs::Color(cp.slipping ? 0xff2200u : 0xf59e0bu);
      cm->material->emissiveIntensity = cp.active ? 1.15 : 0.0;
    }
    cm->userData["contact_pressure_mpa"] = cp.contact_pressure_pa * 1e-6;
    cm->userData["slipping"] = cp.slipping ? 1.0 : 0.0;
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 26: Ballistics & Armor Lab 2.0 (HEAT Shaped-Charge Jet + HE-FRAG)
// ============================================================================
BallisticsV2PeScene buildBallisticsV2PEScene(const BallisticsV2HeatHeFragSolver& sim) {
  BallisticsV2PeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_ballistics_v2_scene";
  out.scene->background = fs::Color(0x090e16);

  setupStudioLightingRig(*out.scene, 0.0, 0.12, 0.0, 1.4, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.35, 0.0, 0.95, 16);

  auto pbr_ceramic = createPbrClearcoatSssPatch(0.75, 0.20, 0.35, 0.16);
  auto pbr_metal = createPbrClearcoatSssPatch(0.45, 0.78, 0.0, 0.24);
  const double obliq_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);

  double x_cursor = 0.05;
  for (std::size_t i = 0; i < sim.layers().size(); ++i) {
    const auto& ly = sim.layers()[i];
    const double t_m = std::max(0.014, ly.thickness_mm * 0.0012);
    auto geo = fs::boxGeometry(t_m, 0.44, 0.44);
    fs::MaterialParams mp{};
    mp.color = fs::Color(ly.is_era ? 0x65a30du : (ly.is_ceramic ? 0x38bdf8u : 0x64748bu));
    mp.shininess = ly.is_ceramic ? 110.0 : 75.0;
    mp.transparent = ly.is_air_gap;
    mp.opacity = ly.is_air_gap ? 0.18 : 1.0;
    mp.name = "armor_v2_layer_" + std::to_string(i);
    auto mat = fs::phong(mp);
    mat->patch = ly.is_ceramic ? pbr_ceramic : pbr_metal;
    auto mesh = fs::make<fs::Mesh>(geo, mat);
    mesh->name = ly.name;
    mesh->position.set(x_cursor + 0.5 * t_m, 0.08, 0.0);
    mesh->rotation.set(0.0, 0.0, -obliq_rad * 0.5);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    mesh->userData["thickness_mm"] = ly.thickness_mm;
    mesh->userData["is_era"] = ly.is_era ? 1.0 : 0.0;
    out.scene->add(mesh);
    out.layer_meshes.push_back(std::move(mesh));
    x_cursor += t_m + 0.012;
  }

  for (std::size_t i = 0; i < sim.jetSegments().size(); ++i) {
    auto jgeo = fs::cylinderGeometry(0.007, 0.009, 0.018, 10);
    fs::MaterialParams jmp{};
    jmp.color = fs::Color(0xf97316u);
    jmp.emissive = fs::Color(0xff6b00u);
    jmp.emissiveIntensity = 1.35;
    jmp.name = "heat_jet_seg_" + std::to_string(i);
    auto jm = fs::make<fs::Mesh>(jgeo, fs::phong(jmp));
    jm->rotation.set(0.0, 0.0, 1.5707963);
    out.scene->add(jm);
    out.jet_meshes.push_back(std::move(jm));
  }

  auto pgeo = fs::make<fs::BufferGeometry>();
  auto pmat = createLitSphereParticlesMaterial(11.0, 1.8, "he_frag_shards_pts");
  out.frag_points = fs::make<fs::Points>(pgeo, pmat);
  out.frag_points->name = "he_frag_shards";
  out.scene->add(out.frag_points);

  auto sgeo = fs::make<fs::BufferGeometry>();
  out.spark_ribbons = fs::make<fs::Mesh>(sgeo, createSparkRibbonMaterial("ballistics_v2_sparks"));
  out.scene->add(out.spark_ribbons);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(0.15, 0.42, 1.15);
  out.camera->lookAt(0.02, 0.08, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncBallisticsV2PEScene(out, sim);
  return out;
}

void syncBallisticsV2PEScene(BallisticsV2PeScene& pe_scene, const BallisticsV2HeatHeFragSolver& sim) {
  const bool is_hefrag = (sim.config().mode == OrdnanceModeV2::HeFragWarhead);
  const auto& jet = sim.jetSegments();
  const std::size_t nj = std::min(jet.size(), pe_scene.jet_meshes.size());
  std::vector<std::array<double, 3>> rpos, rvel, rcol;

  for (std::size_t i = 0; i < nj; ++i) {
    auto& jm = pe_scene.jet_meshes[i];
    const auto& seg = jet[i];
    jm->visible = (!is_hefrag) && (!seg.eroded);
    jm->position.set(std::clamp(seg.x, -0.75, 0.85), seg.y + 0.08, seg.z);
    const double tnorm = std::clamp((seg.temperature_k - 650.0) / 800.0, 0.0, 1.0);
    if (jm->material) {
      jm->material->color = fs::Color(0xd97706u).lerp(fs::Color(0xfffbebu), tnorm);
      jm->material->emissive = fs::Color(0xff5500u).lerp(fs::Color(0xffe066u), tnorm);
      jm->material->emissiveIntensity = 0.8 + 1.1 * tnorm;
    }
    if (!is_hefrag && (i % 3 == 0) && !seg.eroded) {
      rpos.push_back({std::clamp(seg.x, -0.75, 0.85), seg.y + 0.08, seg.z});
      rvel.push_back({seg.vx * 0.0005, (i % 2 == 0 ? 0.3 : -0.3), 0.15});
      rcol.push_back({1.0, 0.72 + 0.25 * tnorm, 0.25 + 0.55 * tnorm});
    }
  }

  if (pe_scene.frag_points) {
    pe_scene.frag_points->visible = is_hefrag;
    if (is_hefrag) {
      std::vector<float> pos, col;
      const auto& frags = sim.fragments();
      pos.reserve(frags.size() * 3);
      col.reserve(frags.size() * 3);
      for (const auto& f : frags) {
        const float fx = static_cast<float>(std::clamp(f.x, -0.85, 0.95));
        const float fy = static_cast<float>(std::clamp(f.y, -0.32, 0.75));
        const float fz = static_cast<float>(std::clamp(f.z, -0.75, 0.75));
        pos.push_back(fx); pos.push_back(fy); pos.push_back(fz);
        if (f.perforated) {
          col.push_back(1.0f); col.push_back(0.92f); col.push_back(0.45f);
        } else if (f.hit_target) {
          col.push_back(0.98f); col.push_back(0.32f); col.push_back(0.18f);
        } else {
          col.push_back(0.96f); col.push_back(0.62f); col.push_back(0.20f);
        }
        if ((f.id % 4) == 0) {
          rpos.push_back({fx, fy, fz});
          rvel.push_back({f.vx * 0.002, f.vy * 0.002, f.vz * 0.002});
          rcol.push_back({1.0, 0.58, 0.18});
        }
      }
      auto g = fs::make<fs::BufferGeometry>();
      g->setAttribute("position", fs::attr(std::move(pos), 3));
      g->setAttribute("color", fs::attr(std::move(col), 3));
      pe_scene.frag_points->geometry = g;
    }
  }

  if (pe_scene.spark_ribbons) {
    pe_scene.spark_ribbons->geometry = buildMotionSparkRibbonGeometry(rpos, rvel, rcol, 0.006, 0.025);
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 27: Multiaxial Fatigue, Paris-Erdogan Crack Growth, Creep & Corrosion
// ============================================================================
FatigueCrackPeScene buildFatigueCrackPEScene(const FatigueCreepCorrosionSolver& sim) {
  FatigueCrackPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_fatigue_crack_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.45, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.08, 0.0, 0.35, 14);

  auto spec_geo = fs::boxGeometry(0.26, 0.09, 0.08);
  fs::MaterialParams smp{};
  smp.color = fs::Color(0x64748bu);
  smp.map = proceduralBrushedMetalTexture();
  smp.shininess = 96.0;
  smp.name = "fatigue_specimen_steel";
  auto smat = fs::phong(smp);
  smat->patch = createPbrClearcoatSssPatch(0.50, 0.80, 0.0, 0.24);
  out.specimen_mesh = fs::make<fs::Mesh>(spec_geo, smat);
  out.specimen_mesh->name = "fatigue_specimen";
  out.specimen_mesh->position.set(0.0, 0.02, 0.0);
  out.specimen_mesh->castShadow = true;
  out.specimen_mesh->receiveShadow = true;
  out.scene->add(out.specimen_mesh);

  auto cgeo = fs::boxGeometry(0.007, 0.04, 0.084);
  fs::MaterialParams cmp{};
  cmp.color = fs::Color(0xef4444u);
  cmp.emissive = fs::Color(0xff3b1fu);
  cmp.emissiveIntensity = 1.45;
  cmp.name = "paris_crack_front";
  out.crack_front_mesh = fs::make<fs::Mesh>(cgeo, fs::phong(cmp));
  out.crack_front_mesh->name = "paris_crack_front";
  out.scene->add(out.crack_front_mesh);

  for (int i = 0; i < 16; ++i) {
    auto pgeo = fs::sphereGeometry(0.0045, 10, 8);
    fs::MaterialParams pmp{};
    pmp.color = fs::Color(0xb45309u);
    pmp.emissive = fs::Color(0x7c2d12u);
    pmp.emissiveIntensity = 0.45;
    pmp.name = "corr_pit_" + std::to_string(i);
    auto pm = fs::make<fs::Mesh>(pgeo, fs::phong(pmp));
    const double u = (static_cast<double>(i % 4) - 1.5) * 0.055;
    const double v = (static_cast<double>(i / 4) - 1.5) * 0.018;
    pm->position.set(u, 0.065, v);
    out.scene->add(pm);
    out.pit_meshes.push_back(std::move(pm));
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.22, 0.16, 0.28);
  out.camera->lookAt(0.0, 0.02, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncFatigueCrackPEScene(out, sim);
  return out;
}

void syncFatigueCrackPEScene(FatigueCrackPeScene& pe_scene, const FatigueCreepCorrosionSolver& sim) {
  const auto& sum = sim.lastSummary();
  const double thick = std::max(1.0, sim.config().section_thick_mm);
  const double ratio = std::clamp(sum.final_crack_mm / thick, 0.04, 0.95);
  if (pe_scene.crack_front_mesh) {
    pe_scene.crack_front_mesh->scale.set(1.0 + 0.8 * ratio, std::max(0.2, ratio * 2.1), 1.0);
    pe_scene.crack_front_mesh->position.set(0.0, 0.065 - 0.042 * ratio, 0.0);
    if (pe_scene.crack_front_mesh->material) {
      pe_scene.crack_front_mesh->material->emissiveIntensity = sum.fracture_predicted ? 2.0 : (0.6 + 1.0 * ratio);
    }
    pe_scene.crack_front_mesh->userData["final_crack_mm"] = sum.final_crack_mm;
    pe_scene.crack_front_mesh->userData["total_life_cycles"] = sum.total_life_cycles;
    pe_scene.crack_front_mesh->userData["degraded_sf"] = sum.degraded_sf;
  }
  if (pe_scene.specimen_mesh && pe_scene.specimen_mesh->material) {
    const double t_heat = std::clamp((sim.config().temperature_k - 450.0) / 700.0, 0.0, 1.0);
    pe_scene.specimen_mesh->material->color = fs::Color(0x64748bu).lerp(fs::Color(0xd97706u), t_heat * 0.75);
    pe_scene.specimen_mesh->material->emissive = fs::Color(0xea580cu);
    pe_scene.specimen_mesh->material->emissiveIntensity = t_heat * 0.85;
  }
  const double pit_scale = std::clamp(sum.corrosion_loss_mm * 0.8, 0.0, 2.4);
  for (auto& pm : pe_scene.pit_meshes) {
    pm->visible = (sim.config().salinity_scale > 0.05 && sim.config().corrosion_years > 0.1);
    pm->scale.set(0.4 + pit_scale, 0.4 + pit_scale, 0.4 + pit_scale);
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 28: Thin Shells, 6-Strand Cosserat Wire Rope & 8-Ply CFRP Laminate
// ============================================================================
ShellsRopesCompositesPeScene buildShellsRopesCompositesPEScene(const ShellsRopesCompositesSolver& sim) {
  ShellsRopesCompositesPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_shells_ropes_cfrp_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.55, 14);

  auto pbr_cfrp = createPbrClearcoatSssPatch(0.80, 0.88, 0.12, 0.16);
  auto pbr_paper = createPbrClearcoatSssPatch(0.10, 0.15, 0.45, 0.55);

  if (sim.config().mode == ShellRopeCompositeMode::PaperFoilCrumpleTear) {
    for (std::size_t i = 0; i < sim.shellNodes().size(); ++i) {
      auto geo = fs::boxGeometry(0.036, 0.004, 0.036);
      fs::MaterialParams mp{};
      mp.color = fs::Color(sim.config().material_variant == 1 ? 0xcbd5e1u : 0xe7d8c1u);
      mp.shininess = sim.config().material_variant == 1 ? 110.0 : 18.0;
      mp.name = "shell_tile_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = (sim.config().material_variant == 1) ? pbr_cfrp : pbr_paper;
      auto m = fs::make<fs::Mesh>(geo, mat);
      m->castShadow = true;
      out.scene->add(m);
      out.cell_meshes.push_back(std::move(m));
    }
  } else if (sim.config().mode == ShellRopeCompositeMode::CosseratWireRopeSnap) {
    for (std::size_t i = 0; i < sim.ropeNodes().size(); ++i) {
      auto geo = fs::cylinderGeometry(0.014, 0.014, 0.036, 12);
      fs::MaterialParams mp{};
      mp.color = fs::Color(sim.config().material_variant == 1 ? 0xeab308u : 0x94a3b8u);
      mp.shininess = 96.0;
      mp.name = "rope_seg_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_cfrp;
      auto m = fs::make<fs::Mesh>(geo, mat);
      m->rotation.set(0.0, 0.0, 1.5707963);
      m->castShadow = true;
      out.scene->add(m);
      out.cell_meshes.push_back(std::move(m));
    }
  } else {
    for (std::size_t i = 0; i < sim.plies().size(); ++i) {
      auto geo = fs::boxGeometry(0.36, 0.012, 0.24);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x1e293bu);
      mp.shininess = 120.0;
      mp.name = "cfrp_ply_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_cfrp;
      auto m = fs::make<fs::Mesh>(geo, mat);
      m->castShadow = true;
      out.scene->add(m);
      out.cell_meshes.push_back(std::move(m));
    }
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.35, 0.34, 0.56);
  out.camera->lookAt(0.0, 0.05, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncShellsRopesCompositesPEScene(out, sim);
  return out;
}

void syncShellsRopesCompositesPEScene(ShellsRopesCompositesPeScene& pe_scene, const ShellsRopesCompositesSolver& sim) {
  if (sim.config().mode == ShellRopeCompositeMode::PaperFoilCrumpleTear) {
    const auto& nodes = sim.shellNodes();
    const std::size_t n = std::min(nodes.size(), pe_scene.cell_meshes.size());
    const fs::Color base(sim.config().material_variant == 1 ? 0xcbd5e1u : 0xe7d8c1u);
    for (std::size_t i = 0; i < n; ++i) {
      const auto& nd = nodes[i];
      auto& m = pe_scene.cell_meshes[i];
      m->position.set(nd.x, nd.y + 0.05, nd.z);
      m->rotation.set(nd.plastic_crease * 0.45, 0.0, nd.plastic_crease * 0.35);
      if (m->material) {
        fs::Color col = fs::Color(base).lerp(fs::Color(0x1c1917u), nd.char_fraction);
        if (nd.torn) col = fs::Color(0xf97316u);
        m->material->color = col;
        m->material->emissive = fs::Color(nd.char_fraction > 0.3 ? 0xff4500u : 0x000000u);
        m->material->emissiveIntensity = nd.char_fraction > 0.3 ? 0.9 * nd.char_fraction : 0.0;
      }
    }
  } else if (sim.config().mode == ShellRopeCompositeMode::CosseratWireRopeSnap) {
    const auto& nodes = sim.ropeNodes();
    const std::size_t n = std::min(nodes.size(), pe_scene.cell_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& rn = nodes[i];
      auto& m = pe_scene.cell_meshes[i];
      m->position.set(rn.x * 0.65, rn.y * 0.65 + 0.08, rn.z * 0.65);
      m->rotation.set(rn.twist_rad, 0.0, 1.5707963);
      const double s_rad = std::max(0.35, static_cast<double>(rn.intact_strands) / 6.0);
      m->scale.set(s_rad, 1.0, s_rad);
      if (m->material) {
        const double dmg = 1.0 - s_rad;
        m->material->color = fs::Color(rn.snapped ? 0xef4444u : 0x94a3b8u).lerp(fs::Color(0xf97316u), dmg);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = rn.snapped ? 1.3 : (0.7 * dmg);
      }
    }
  } else {
    const auto& plies = sim.plies();
    const std::size_t n = std::min(plies.size(), pe_scene.cell_meshes.size());
    double y_acc = -0.06;
    for (std::size_t i = 0; i < n; ++i) {
      const auto& pl = plies[i];
      auto& m = pe_scene.cell_meshes[i];
      const double delam_gap = (pl.delamination > 0.7) ? 0.018 * std::min(2.0, pl.delamination) : 0.002;
      y_acc += 0.015 + delam_gap;
      m->position.set(0.0, y_acc, 0.0);
      m->rotation.set(0.0, pl.angle_deg * (3.14159265358979323846 / 180.0) * 0.25, 0.0);
      if (m->material) {
        const double fi = std::clamp(std::max({pl.hashin_fiber, pl.hashin_matrix, pl.delamination}), 0.0, 1.5);
        const fs::Color ok_col((i % 2 == 0) ? 0x1e293bu : 0x334155u);
        const fs::Color fail_col = (pl.hashin_fiber >= 1.0) ? fs::Color(0xef4444u) : fs::Color(0xf59e0bu);
        m->material->color = fs::Color(ok_col).lerp(fail_col, std::clamp(fi * 0.85, 0.0, 1.0));
        m->material->emissive = fs::Color(0xef4444u);
        m->material->emissiveIntensity = (fi >= 0.85) ? std::min(1.3, (fi - 0.85) * 1.4) : 0.0;
      }
      m->userData["ply_angle_deg"] = pl.angle_deg;
      m->userData["hashin_fiber"] = pl.hashin_fiber;
      m->userData["delamination"] = pl.delamination;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 29: Physical Devices (Cyclotron / Magnetron / Li-ion Runaway / BGA)
// ============================================================================
EmDevicesBatteryPeScene buildEmDevicesBatteryPEScene(const EmDevicesBatteryBgaSolver& sim) {
  EmDevicesBatteryPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_em_devices_battery_scene";
  out.scene->background = fs::Color(0x090d16);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.58, 14);
  auto pbr_copper = createPbrClearcoatSssPatch(0.70, 0.82, 0.0, 0.18);

  if (sim.config().mode == EmDeviceMode::RelativisticCyclotron ||
      sim.config().mode == EmDeviceMode::MagnetronCavity) {
    // Two copper Dee chambers or Magnetron anode ring
    for (int side = -1; side <= 1; side += 2) {
      auto dgeo = fs::boxGeometry(0.24, 0.06, 0.42);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0xb45309u);
      mp.shininess = 115.0;
      mp.transparent = true;
      mp.opacity = 0.42;
      mp.name = "em_dee_" + std::to_string(side);
      auto mat = fs::phong(mp);
      mat->patch = pbr_copper;
      auto dm = fs::make<fs::Mesh>(dgeo, mat);
      dm->position.set(side * 0.15, 0.06, 0.0);
      out.scene->add(dm);
      out.device_meshes.push_back(std::move(dm));
    }
    auto pgeo = fs::make<fs::BufferGeometry>();
    out.beam_points = fs::make<fs::Points>(pgeo, createLitSphereParticlesMaterial(11.5, 2.1, "boris_beam_pts"));
    out.scene->add(out.beam_points);
  } else if (sim.config().mode == EmDeviceMode::LiIonThermalRunaway) {
    for (std::size_t i = 0; i < sim.batteryNodes().size(); ++i) {
      auto bgeo = fs::boxGeometry(0.085, 0.042, 0.052);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x38bdf8u);
      mp.shininess = 72.0;
      mp.name = "liion_node_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_copper;
      auto bm = fs::make<fs::Mesh>(bgeo, mat);
      bm->castShadow = true;
      out.scene->add(bm);
      out.device_meshes.push_back(std::move(bm));
    }
    // Vent flame plume cylinder at +X cap
    auto vgeo = fs::cylinderGeometry(0.015, 0.055, 0.24, 14);
    fs::MaterialParams vmp{};
    vmp.color = fs::Color(0xff7a18u);
    vmp.emissive = fs::Color(0xff4500u);
    vmp.emissiveIntensity = 1.9;
    vmp.transparent = true;
    vmp.opacity = 0.82;
    auto vm = fs::make<fs::Mesh>(vgeo, fs::phong(vmp));
    vm->rotation.set(0.0, 0.0, -1.5707963);
    vm->position.set(0.38, 0.06, 0.0);
    vm->visible = false;
    out.scene->add(vm);
    out.device_meshes.push_back(std::move(vm));
  } else {
    // PCB FR-4 substrate + translucent Silicon BGA Die + 25 SAC305 solder balls
    fs::MaterialParams pcb_mp{};
    pcb_mp.color = fs::Color(0x166534u);
    pcb_mp.shininess = 48.0;
    auto pcb = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.018, 0.42), fs::phong(pcb_mp));
    pcb->position.set(0.0, -0.02, 0.0);
    out.scene->add(pcb);
    fs::MaterialParams die_mp{};
    die_mp.color = fs::Color(0x1e293bu);
    die_mp.shininess = 110.0;
    die_mp.transparent = true;
    die_mp.opacity = 0.42;
    auto die_mat = fs::phong(die_mp);
    die_mat->patch = pbr_copper;
    auto die = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.024, 0.32), die_mat);
    die->position.set(0.0, 0.065, 0.0);
    out.scene->add(die);
    for (std::size_t i = 0; i < sim.bgaBalls().size(); ++i) {
      auto sgeo = fs::sphereGeometry(0.022, 16, 12);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0xcbd5e1u);
      mp.shininess = 128.0;
      mp.name = "bga_ball_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_copper;
      auto sm = fs::make<fs::Mesh>(sgeo, mat);
      out.scene->add(sm);
      out.device_meshes.push_back(std::move(sm));
    }
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.38, 0.38, 0.56);
  out.camera->lookAt(0.0, 0.05, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncEmDevicesBatteryPEScene(out, sim);
  return out;
}

void syncEmDevicesBatteryPEScene(EmDevicesBatteryPeScene& pe_scene, const EmDevicesBatteryBgaSolver& sim) {
  if (sim.config().mode == EmDeviceMode::RelativisticCyclotron ||
      sim.config().mode == EmDeviceMode::MagnetronCavity) {
    if (pe_scene.beam_points) {
      const auto& tr = sim.trail();
      const double scale = (sim.config().mode == EmDeviceMode::MagnetronCavity) ? 14.0 : 0.72;
      std::vector<float> pos, col;
      pos.reserve(tr.size() * 3);
      col.reserve(tr.size() * 3);
      for (std::size_t i = 0; i < tr.size(); ++i) {
        const auto& pt = tr[i];
        const float u = static_cast<float>(i) / std::max(1.0f, static_cast<float>(tr.size() - 1));
        pos.push_back(static_cast<float>(pt.x * scale));
        pos.push_back(static_cast<float>(0.06 + pt.z * scale));
        pos.push_back(static_cast<float>(pt.y * scale));
        col.push_back(0.18f + 0.82f * u);
        col.push_back(0.88f - 0.45f * u);
        col.push_back(1.0f - 0.35f * u);
      }
      auto g = fs::make<fs::BufferGeometry>();
      g->setAttribute("position", fs::attr(std::move(pos), 3));
      g->setAttribute("color", fs::attr(std::move(col), 3));
      pe_scene.beam_points->geometry = g;
    }
  } else if (sim.config().mode == EmDeviceMode::LiIonThermalRunaway) {
    const auto& nodes = sim.batteryNodes();
    const std::size_t n = std::min(nodes.size(), pe_scene.device_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& bn = nodes[i];
      auto& m = pe_scene.device_meshes[i];
      const double swell = 1.0 + bn.swelling_mm * 0.14;
      m->position.set(bn.x * 7.5, bn.y * 7.5 * swell + 0.06, bn.z * 7.5 * swell);
      const double t_u = std::clamp((bn.temperature_k - 320.0) / 700.0, 0.0, 1.0);
      if (m->material) {
        m->material->color = fs::Color(0x38bdf8u).lerp(fs::Color(0xef4444u), t_u);
        m->material->emissive = fs::Color(0xff5500u).lerp(fs::Color(0xfffbebu), std::max(0.0, t_u - 0.5) * 2.0);
        m->material->emissiveIntensity = t_u * 1.8;
      }
      m->userData["temp_k"] = bn.temperature_k;
    }
    if (pe_scene.device_meshes.size() > nodes.size()) {
      auto& plume = pe_scene.device_meshes.back();
      plume->visible = sim.lastSummary().battery_vented;
    }
  } else {
    const auto& balls = sim.bgaBalls();
    const std::size_t n = std::min(balls.size(), pe_scene.device_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& b = balls[i];
      auto& m = pe_scene.device_meshes[i];
      m->position.set(b.x_mm * 0.052, 0.022, b.y_mm * 0.052);
      if (m->material) {
        m->material->color = fs::Color(0xcbd5e1u).lerp(fs::Color(0xef4444u), b.crack_ratio);
        m->material->emissive = fs::Color(b.failed ? 0xff1e00u : 0xf59e0bu);
        m->material->emissiveIntensity = b.crack_ratio * 1.5;
      }
      m->userData["dnp_mm"] = b.dnp_mm;
      m->userData["crack_ratio"] = b.crack_ratio;
      m->userData["cycles_to_fail"] = b.cycles_to_fail;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 30: Industrial Manufacturing 2.0 (SLM Keyhole / Sheet FLD / Tool Wear)
// ============================================================================
SlmFormingPeScene buildSlmFormingPEScene(const ManufacturingSlmFormingSolver& sim) {
  SlmFormingPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_slm_forming_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.18, 0.0, 0.55, 14);
  auto pbr_metal = createPbrClearcoatSssPatch(0.55, 0.82, 0.0, 0.22);

  if (sim.config().mode == ManufacturingV2Mode::SlmLaserKeyhole) {
    for (std::size_t i = 0; i < sim.slmGrid().size(); ++i) {
      auto geo = fs::boxGeometry(0.030, 0.022, 0.028);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x64748bu);
      mp.shininess = 90.0;
      mp.name = "slm_cell_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_metal;
      auto m = fs::make<fs::Mesh>(geo, mat);
      out.scene->add(m);
      out.cell_meshes.push_back(std::move(m));
    }
    auto bgeo = fs::cylinderGeometry(0.008, 0.015, 0.34, 14);
    fs::MaterialParams bmp{};
    bmp.color = fs::Color(0x38bdf8u);
    bmp.emissive = fs::Color(0x7dd3fcu);
    bmp.emissiveIntensity = 2.0;
    bmp.transparent = true;
    bmp.opacity = 0.78;
    out.laser_beam_mesh = fs::make<fs::Mesh>(bgeo, fs::phong(bmp));
    out.scene->add(out.laser_beam_mesh);
  } else if (sim.config().mode == ManufacturingV2Mode::SheetDeepDrawFld) {
    for (std::size_t i = 0; i < sim.sheetGrid().size(); ++i) {
      auto geo = fs::boxGeometry(0.034, 0.007, 0.034);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x22c55eu);
      mp.shininess = 96.0;
      mp.name = "fld_node_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_metal;
      auto m = fs::make<fs::Mesh>(geo, mat);
      out.scene->add(m);
      out.cell_meshes.push_back(std::move(m));
    }
  } else {
    // 5-Axis Tool Wear + Workpiece Block + Glowing Flank Wear Band
    fs::MaterialParams wp_mp{};
    wp_mp.color = fs::Color(0x64748bu);
    wp_mp.shininess = 85.0;
    auto wp = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.12, 0.24), fs::phong(wp_mp));
    wp->position.set(0.0, -0.02, 0.0);
    out.scene->add(wp);
    out.cell_meshes.push_back(std::move(wp));
    fs::MaterialParams t_mp{};
    t_mp.color = fs::Color(0xf59e0bu);
    t_mp.shininess = 128.0;
    auto tool_mat = fs::phong(t_mp);
    tool_mat->patch = pbr_metal;
    auto tool = fs::make<fs::Mesh>(fs::cylinderGeometry(0.036, 0.036, 0.24, 18), tool_mat);
    tool->position.set(0.0, 0.14, 0.0);
    out.scene->add(tool);
    out.cell_meshes.push_back(std::move(tool));
    fs::MaterialParams w_mp{};
    w_mp.color = fs::Color(0xef4444u);
    w_mp.emissive = fs::Color(0xff3b1fu);
    w_mp.emissiveIntensity = 1.6;
    auto wear = fs::make<fs::Mesh>(fs::cylinderGeometry(0.039, 0.039, 0.03, 18), fs::phong(w_mp));
    wear->position.set(0.0, 0.04, 0.0);
    out.scene->add(wear);
    out.cell_meshes.push_back(std::move(wear));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.38, 0.36, 0.56);
  out.camera->lookAt(0.0, 0.04, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncSlmFormingPEScene(out, sim);
  return out;
}

void syncSlmFormingPEScene(SlmFormingPeScene& pe_scene, const ManufacturingSlmFormingSolver& sim) {
  if (sim.config().mode == ManufacturingV2Mode::SlmLaserKeyhole) {
    const auto& g = sim.slmGrid();
    const std::size_t n = std::min(g.size(), pe_scene.cell_meshes.size());
    const double tm = std::max(900.0, sim.material().melting_or_decomp_k);
    for (std::size_t i = 0; i < n; ++i) {
      const auto& nd = g[i];
      auto& m = pe_scene.cell_meshes[i];
      const double depression = nd.melt_depth_um * 0.00004;
      m->position.set(nd.x_mm * 0.125, nd.z_warp_mm * 0.04 - depression, nd.y_mm * 0.125);
      const double t_u = std::clamp((nd.temperature_k - 450.0) / (tm * 1.15 - 450.0), 0.0, 1.0);
      if (m->material) {
        m->material->color = fs::Color(nd.melted ? 0x94a3b8u : 0x475569u).lerp(fs::Color(0xf97316u), t_u);
        m->material->emissive = fs::Color(0xff5500u).lerp(fs::Color(0xfffbebu), std::max(0.0, t_u - 0.55) * 2.2);
        m->material->emissiveIntensity = t_u * 2.1;
      }
      m->userData["temp_k"] = nd.temperature_k;
      m->userData["residual_mpa"] = nd.residual_stress_mpa;
    }
    if (pe_scene.laser_beam_mesh) {
      pe_scene.laser_beam_mesh->position.set(sim.laserXmm() * 0.125, 0.17, 0.0);
    }
  } else if (sim.config().mode == ManufacturingV2Mode::SheetDeepDrawFld) {
    const auto& g = sim.sheetGrid();
    const std::size_t n = std::min(g.size(), pe_scene.cell_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& nd = g[i];
      auto& m = pe_scene.cell_meshes[i];
      m->position.set(nd.x_mm * 0.0032, nd.z_mm * 0.0032 + 0.09, nd.y_mm * 0.0032);
      if (m->material) {
        const double u = std::clamp(nd.fld_ratio, 0.0, 1.3);
        const fs::Color col = (u >= 0.98)
            ? fs::Color(0xef4444u)
            : fs::Color(0x22c55eu).lerp(fs::Color(0xf59e0bu), std::clamp(u, 0.0, 1.0));
        m->material->color = col;
        m->material->emissive = fs::Color(0xef4444u);
        m->material->emissiveIntensity = (u >= 0.92) ? 1.2 : 0.0;
      }
      m->userData["fld_ratio"] = nd.fld_ratio;
    }
  } else if (pe_scene.cell_meshes.size() >= 3) {
    const double vb = sim.lastSummary().flank_wear_vb_mm;
    pe_scene.cell_meshes[2]->scale.set(1.0, std::clamp(0.4 + vb * 4.5, 0.4, 3.2), 1.0);
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 31: Quantum Slater-Koster / CALPHAD Quench + Seamless Multiscale Zoom
// ============================================================================
QuantumCalphadMultiscalePeScene buildQuantumCalphadMultiscalePEScene(
    const QuantumDftbCalphadSolver& sim,
    double zoom_level) {
  QuantumCalphadMultiscalePeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_quantum_calphad_multiscale_scene";
  out.scene->background = fs::Color(0x080c14);
  out.zoom_level = std::clamp(zoom_level, 0.0, 1.0);

  setupStudioLightingRig(*out.scene, 0.0, 0.0, 0.0, 1.2, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.34, 0.0, 0.85, 16);

  auto pbr_steel = createPbrClearcoatSssPatch(0.75, 0.85, 0.05, 0.18);
  auto pbr_atom = createPbrClearcoatSssPatch(0.90, 0.15, 0.55, 0.12);

  // Layer 1: Macro Engineering Steel Bar (12 Concentric CALPHAD Quench Shells)
  out.macro_group = fs::make<fs::Group>();
  out.macro_group->name = "multiscale_macro_layer";
  for (int i = 0; i < 12; ++i) {
    const double r = 0.025 + static_cast<double>(i) * 0.022;
    auto geo = fs::cylinderGeometry(r, r, 0.36 - 0.014 * i, 24);
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 105.0;
    mp.name = "calphad_shell_" + std::to_string(i);
    auto mat = fs::phong(mp);
    mat->patch = pbr_steel;
    auto m = fs::make<fs::Mesh>(geo, mat);
    m->rotation.set(1.5707963, 0.0, 0.0);
    out.macro_group->add(m);
    out.shell_meshes.push_back(std::move(m));
  }
  out.scene->add(out.macro_group);

  // Layer 2: Mesoscale 3x3x3 CPFEM Polycrystal Grains
  out.grain_group = fs::make<fs::Group>();
  out.grain_group->name = "multiscale_cpfem_grain_layer";
  for (int ix = -1; ix <= 1; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      for (int iz = -1; iz <= 1; ++iz) {
        const int gid = (ix + 1) * 9 + (iy + 1) * 3 + (iz + 1);
        auto geo = fs::boxGeometry(0.088, 0.088, 0.088);
        const std::uint32_t palette[6] = {0x38bdf8u, 0x818cf8u, 0x34d399u, 0xfbbf24u, 0xf472b6u, 0x60a5fau};
        fs::MaterialParams mp{};
        mp.color = fs::Color(palette[gid % 6]);
        mp.shininess = 88.0;
        mp.name = "ms_grain_" + std::to_string(gid);
        auto mat = fs::phong(mp);
        mat->patch = pbr_steel;
        auto m = fs::make<fs::Mesh>(geo, mat);
        m->position.set(ix * 0.098, iy * 0.098, iz * 0.098);
        m->rotation.set(0.18 * ix, 0.24 * iy, 0.15 * iz);
        out.grain_group->add(m);
        out.grain_meshes.push_back(std::move(m));
      }
    }
  }
  out.scene->add(out.grain_group);

  // Layer 3: Quantum / Atomistic 3D Slater-Koster Crystal Supercell
  out.atom_group = fs::make<fs::Group>();
  out.atom_group->name = "multiscale_quantum_atom_layer";
  const std::size_t n_atoms = std::max<std::size_t>(27, sim.atoms().size());
  for (std::size_t i = 0; i < n_atoms; ++i) {
    auto geo = fs::sphereGeometry(0.022, 14, 10);
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.emissive = fs::Color(0x0284c7u);
    mp.emissiveIntensity = 0.55;
    mp.shininess = 128.0;
    mp.name = "tb_atom_" + std::to_string(i);
    auto mat = fs::phong(mp);
    mat->patch = pbr_atom;
    auto m = fs::make<fs::Mesh>(geo, mat);
    out.atom_group->add(m);
    out.atom_meshes.push_back(std::move(m));
  }
  out.scene->add(out.atom_group);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.005, 15.0);
  out.camera->position.set(0.55, 0.42, 0.78);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncQuantumCalphadMultiscalePEScene(out, sim, zoom_level);
  return out;
}

void syncQuantumCalphadMultiscalePEScene(
    QuantumCalphadMultiscalePeScene& pe_scene,
    const QuantumDftbCalphadSolver& sim,
    double zoom_level) {
  const double z = std::clamp(zoom_level, 0.0, 1.0);
  pe_scene.zoom_level = z;

  // Seamless 3-tier multiscale layer transition:
  //   z in [0.00..0.38]: Macro CALPHAD Quenched Steel Bar / Coupon
  //   z in [0.32..0.72]: Mesoscale CPFEM Polycrystal Grains
  //   z in [0.64..1.00]: Quantum Slater-Koster 3D Atomic Crystal Lattice
  const bool show_macro = (z < 0.42);
  const bool show_grain = (z >= 0.30 && z < 0.72);
  const bool show_atom = (z >= 0.62) || (sim.config().mode == QuantumCalphadMode::SlaterKosterCrystal && z < 0.01);

  if (pe_scene.macro_group) {
    pe_scene.macro_group->visible = show_macro && !(sim.config().mode == QuantumCalphadMode::SlaterKosterCrystal && z < 0.01);
  }
  if (pe_scene.grain_group) {
    pe_scene.grain_group->visible = show_grain;
  }
  if (pe_scene.atom_group) {
    pe_scene.atom_group->visible = show_atom;
  }

  // Update Macro CALPHAD Quench Shells by Martensite / HRC profile
  const auto& shells = sim.quenchShells();
  for (std::size_t i = 0; i < pe_scene.shell_meshes.size(); ++i) {
    auto& m = pe_scene.shell_meshes[i];
    if (i < shells.size()) {
      const auto& sh = shells[i];
      const double hrc_u = std::clamp((sh.hardness_hrc - 20.0) / 45.0, 0.0, 1.0);
      if (m->material) {
        m->material->color = fs::Color(0x38bdf8u).lerp(fs::Color(0xef4444u), hrc_u);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = 0.25 + 0.65 * hrc_u;
      }
      m->userData["hardness_hrc"] = sh.hardness_hrc;
      m->userData["martensite_pct"] = sh.martensite_frac * 100.0;
      m->userData["residual_hoop_mpa"] = sh.residual_hoop_mpa;
    }
  }

  // Update Quantum Slater-Koster 3D Atomic Lattice
  const auto& atoms = sim.atoms();
  for (std::size_t i = 0; i < pe_scene.atom_meshes.size(); ++i) {
    auto& m = pe_scene.atom_meshes[i];
    if (i < atoms.size()) {
      m->visible = true;
      const auto& at = atoms[i];
      m->position.set(at.x * 0.042, at.y * 0.042, at.z * 0.042);
      if (m->material) {
        m->material->color = fs::Color(at.species == 1 ? 0xf59e0bu : 0x38bdf8u);
        m->material->emissive = fs::Color(at.species == 1 ? 0xd97706u : 0x0ea5e9u);
        m->material->emissiveIntensity = 0.45 + std::min(1.0, at.strain_energy_ev * 12.0);
      }
      m->userData["species"] = static_cast<double>(at.species);
      m->userData["strain_energy_ev"] = at.strain_energy_ev;
    } else if (atoms.empty() && i < 27) {
      // Fallback 3x3x3 alpha-Fe BCC preview when in CALPHAD mode and zoomed all the way to Atomistic!
      m->visible = true;
      const int ix = static_cast<int>(i / 9) - 1;
      const int iy = static_cast<int>((i / 3) % 3) - 1;
      const int iz = static_cast<int>(i % 3) - 1;
      m->position.set(ix * 0.11, iy * 0.11, iz * 0.11);
    } else {
      m->visible = false;
    }
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 32: Automotive Engineering Studio (Diff / 4-Cyl Block / Conrod / Arm)
// ============================================================================
AutomotiveStudioPeScene buildAutomotiveStudioPEScene(const AutomotiveStudioSolver& sim) {
  AutomotiveStudioPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_automotive_studio_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.65, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.18, 0.0, 0.45, 14);
  auto pbr_steel = createPbrClearcoatSssPatch(0.65, 0.85, 0.0, 0.20);
  auto tex = proceduralBrushedMetalTexture();

  for (const auto& c : sim.components()) {
    fs::GeometryPtr geo;
    if (c.role == 1 && sim.config().preset == AutomotiveStudioPreset::DiffBevelGearbox) {
      geo = fs::cylinderGeometry(c.sx * 0.52, c.sx * 0.68, c.sz, 16);
    } else if (c.role == 1 && sim.config().preset == AutomotiveStudioPreset::EngineBlockCombustion) {
      geo = fs::cylinderGeometry(c.sx * 0.5, c.sx * 0.5, c.sy, 18);
    } else if (c.role == 2) {
      geo = fs::cylinderGeometry(c.sx * 0.5, c.sx * 0.5, c.sy, 12);
    } else {
      geo = fs::boxGeometry(c.sx, c.sy, c.sz);
    }
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x64748bu);
    mp.map = tex;
    mp.shininess = 105.0;
    if (c.role == 0 && sim.config().preset == AutomotiveStudioPreset::EngineBlockCombustion) {
      mp.transparent = true;
      mp.opacity = 0.45;
    }
    mp.name = "auto_comp_" + std::to_string(c.id);
    auto mat = fs::phong(mp);
    mat->patch = pbr_steel;
    auto m = fs::make<fs::Mesh>(geo, mat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.comp_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.005, 15.0);
  out.camera->position.set(0.36, 0.28, 0.48);
  out.camera->lookAt(0.0, 0.02, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAutomotiveStudioPEScene(out, sim);
  return out;
}

void syncAutomotiveStudioPEScene(AutomotiveStudioPeScene& pe_scene, const AutomotiveStudioSolver& sim) {
  const auto& comps = sim.components();
  const std::size_t n = std::min(comps.size(), pe_scene.comp_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = comps[i];
    auto& m = pe_scene.comp_meshes[i];
    m->position.set(c.x, c.y, c.z);
    if (c.role == 1 && sim.config().preset == AutomotiveStudioPreset::DiffBevelGearbox) {
      m->rotation.set(0.0, sim.crankAngleRad() * (i % 2 == 0 ? 1.0 : -1.0), (i % 2 == 0) ? 0.0 : 1.5707963);
    }
    const double t_u = std::clamp((c.temp_k - 360.0) / 380.0, 0.0, 1.0);
    const double s_u = std::clamp(c.stress_mpa / 750.0, 0.0, 1.0);
    if (m->material) {
      const fs::Color base(c.role == 2 ? 0x38bdf8u : 0x7c8da1u);
      m->material->color = fs::Color(base).lerp(fs::Color(c.critical ? 0xef4444u : 0xf59e0bu), std::max(t_u, s_u));
      m->material->emissive = fs::Color(0xff4d18u);
      m->material->emissiveIntensity = c.critical ? 1.35 : (t_u * 0.9);
    }
    m->userData["stress_mpa"] = c.stress_mpa;
    m->userData["temp_k"] = c.temp_k;
    m->userData["safety_factor"] = c.safety_factor;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 33: Architecture 2.0 (3D SIMP Topology / Pile Liquefaction / Seismic)
// ============================================================================
ArchTopoSeismicPeScene buildArchTopoSeismicPEScene(const ArchTopoSeismicSolver& sim) {
  ArchTopoSeismicPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_arch_topo_seismic_scene";
  out.scene->background = fs::Color(0x0b1018);

  const bool is_seismic = (sim.config().mode == ArchTopoSeismicMode::SeismicPancakeCollapse);
  const bool is_pile = (sim.config().mode == ArchTopoSeismicMode::PileSoilLiquefaction);
  setupStudioLightingRig(*out.scene, 0.0, is_seismic ? 8.0 : 0.12, 0.0, is_seismic ? 22.0 : 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, is_seismic ? 0.0 : -0.18, 0.0, is_seismic ? 14.0 : 0.55, 16);
  auto pbr_struct = createPbrClearcoatSssPatch(0.45, 0.65, 0.08, 0.26);

  if (sim.config().mode == ArchTopoSeismicMode::TopologyOpt3DSimp) {
    for (std::size_t i = 0; i < sim.topoVoxels().size(); ++i) {
      auto geo = fs::boxGeometry(0.038, 0.042, 0.042);
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x38bdf8u);
      mp.shininess = 90.0;
      mp.name = "topo_vox_" + std::to_string(i);
      auto mat = fs::phong(mp);
      mat->patch = pbr_struct;
      auto m = fs::make<fs::Mesh>(geo, mat);
      m->castShadow = true;
      out.scene->add(m);
      out.meshes.push_back(std::move(m));
    }
  } else if (is_pile) {
    // 3 translucent layered soil strata (clay, liquefiable sand, dense rock) + reinforced concrete pile
    const std::uint32_t cols[3] = {0x78350fu, 0xca8a04u, 0x475569u};
    for (int s = 0; s < 3; ++s) {
      fs::MaterialParams mp{};
      mp.color = fs::Color(cols[s]);
      mp.transparent = true;
      mp.opacity = 0.42;
      mp.shininess = 24.0;
      auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.54, 0.14, 0.42), fs::phong(mp));
      m->position.set(0.0, 0.14 - s * 0.145, 0.0);
      out.scene->add(m);
      out.meshes.push_back(std::move(m));
    }
    fs::MaterialParams pmp{};
    pmp.color = fs::Color(0x94a3b8u);
    pmp.shininess = 60.0;
    auto pile = fs::make<fs::Mesh>(fs::cylinderGeometry(0.042, 0.042, 0.44, 18), fs::phong(pmp));
    pile->position.set(0.0, 0.02, 0.0);
    out.scene->add(pile);
    out.meshes.push_back(std::move(pile));
  } else {
    // 6-story RC building slabs for El Centro / Kobe seismic pancake collapse
    auto conc_tex = proceduralConcreteMasonryTexture();
    for (std::size_t i = 0; i < sim.slabs().size(); ++i) {
      fs::MaterialParams mp{};
      mp.color = fs::Color(0x94a3b8u);
      mp.map = conc_tex;
      mp.shininess = 32.0;
      auto m = fs::make<fs::Mesh>(fs::boxGeometry(6.8, 0.42, 5.2), fs::phong(mp));
      m->castShadow = true;
      m->receiveShadow = true;
      out.scene->add(m);
      out.meshes.push_back(std::move(m));
    }
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 120.0);
  if (is_seismic) {
    out.camera->position.set(16.0, 12.0, 22.0);
    out.camera->lookAt(0.0, 8.0, 0.0);
  } else {
    out.camera->position.set(0.45, 0.34, 0.62);
    out.camera->lookAt(0.0, 0.08, 0.0);
  }
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncArchTopoSeismicPEScene(out, sim);
  return out;
}

void syncArchTopoSeismicPEScene(ArchTopoSeismicPeScene& pe_scene, const ArchTopoSeismicSolver& sim) {
  if (sim.config().mode == ArchTopoSeismicMode::TopologyOpt3DSimp) {
    const auto& vox = sim.topoVoxels();
    const std::size_t n = std::min(vox.size(), pe_scene.meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& vx = vox[i];
      auto& m = pe_scene.meshes[i];
      m->visible = (vx.density >= 0.45);
      m->position.set(vx.x, vx.y, vx.z);
      const double sc = std::clamp(vx.density, 0.5, 1.0);
      m->scale.set(sc, sc, sc);
      if (m->material) {
        const double u = std::clamp((vx.density - 0.45) / 0.55, 0.0, 1.0);
        m->material->color = fs::Color(0x0ea5e9u).lerp(fs::Color(0xf97316u), std::clamp(vx.strain_energy * 0.25, 0.0, 1.0));
        m->material->emissive = fs::Color(0x0284c7u).lerp(fs::Color(0xf97316u), u);
        m->material->emissiveIntensity = 0.25 + 0.45 * u;
      }
    }
  } else if (sim.config().mode == ArchTopoSeismicMode::PileSoilLiquefaction && pe_scene.meshes.size() >= 4) {
    // Highlight liquefied middle sand stratum in glowing cyan-amber & drop pile by settlement
    const bool liq = sim.lastSummary().soil_liquefied;
    if (pe_scene.meshes[1]->material) {
      pe_scene.meshes[1]->material->color = fs::Color(liq ? 0x06b6d4u : 0xca8a04u);
      pe_scene.meshes[1]->material->emissive = fs::Color(liq ? 0x0891b2u : 0x000000u);
      pe_scene.meshes[1]->material->emissiveIntensity = liq ? 0.85 : 0.0;
    }
    const double settle = std::clamp(sim.lastSummary().pile_settlement_mm * 0.0005, 0.0, 0.14);
    pe_scene.meshes[3]->position.set(0.0, 0.02 - settle, 0.0);
  } else {
    const auto& slabs = sim.slabs();
    const std::size_t n = std::min(slabs.size(), pe_scene.meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& sl = slabs[i];
      auto& m = pe_scene.meshes[i];
      m->position.set(sl.x, sl.y, sl.z);
      m->rotation.set(0.0, 0.0, sl.tilt_rad);
      if (m->material) {
        m->material->color = fs::Color(sl.collapsed ? 0xef4444u : 0x94a3b8u);
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = sl.collapsed ? 0.65 : 0.0;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 34: 3D Unstructured Tetrahedral Mesher & Custom CAD Test Bench
// ============================================================================
CadTetBenchPeScene buildCadTetBenchPEScene(const CadTetMesherBench& sim) {
  CadTetBenchPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_cad_tet_bench_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.0, 0.0, 0.35, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.07, 0.0, 0.25, 14);
  auto pbr = createPbrClearcoatSssPatch(0.55, 0.72, 0.0, 0.22);

  const auto& verts = sim.vertices();
  const auto& tets = sim.tets();
  const std::size_t stride = std::max<std::size_t>(1, tets.size() / 220);
  for (std::size_t i = 0; i < tets.size(); i += stride) {
    const auto& el = tets[i];
    double cx = 0, cy = 0, cz = 0;
    for (int k = 0; k < 4; ++k) {
      const auto& v = verts[static_cast<std::size_t>(el.nodes[static_cast<std::size_t>(k)])];
      cx += v.x; cy += v.y; cz += v.z;
    }
    const double sz = std::clamp(std::cbrt(el.volume_m3 * 6.0) * 0.85, 0.008, 0.030);
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 90.0;
    mp.name = "cad_tet_" + std::to_string(i);
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(sz, sz, sz), mat);
    m->position.set(0.25 * cx, 0.25 * cy, 0.25 * cz);
    m->castShadow = true;
    out.scene->add(m);
    out.tet_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.18, 0.14, 0.26);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncCadTetBenchPEScene(out, sim);
  return out;
}

void syncCadTetBenchPEScene(CadTetBenchPeScene& pe_scene, const CadTetMesherBench& sim) {
  const auto& tets = sim.tets();
  const double max_vm = std::max(5.0, sim.lastSummary().max_von_mises_mpa);
  const std::size_t stride = std::max<std::size_t>(1, tets.size() / 220);
  std::size_t mi = 0;
  for (std::size_t i = 0; i < tets.size() && mi < pe_scene.tet_meshes.size(); i += stride, ++mi) {
    const auto& el = tets[i];
    auto& m = pe_scene.tet_meshes[mi];
    const double u = std::clamp(el.von_mises_mpa / max_vm, 0.0, 1.0);
    if (m->material) {
      m->material->color = fs::Color(0x3b82f6u).lerp(fs::Color(u > 0.65 ? 0xef4444u : 0xf59e0bu), u);
      m->material->emissive = fs::Color(0xf97316u);
      m->material->emissiveIntensity = (u > 0.55) ? (u - 0.55) * 1.1 : 0.0;
    }
    m->userData["von_mises_mpa"] = el.von_mises_mpa;
    m->userData["safety_factor"] = el.safety_factor;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 35: Modal Vibroacoustics & 3D Ultrasonic Pulse-Echo NDT Flaw Detector
// ============================================================================
AcousticsNdtPeScene buildAcousticsNdtPEScene(const AcousticsModalNdtSolver& sim) {
  AcousticsNdtPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_acoustics_ndt_scene";
  out.scene->background = fs::Color(0x090d16);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.65, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.14, 0.0, 0.45, 14);

  // Translucent inspected steel weld block so internal flaw & ultrasonic wavefront shine clearly
  fs::MaterialParams bmp{};
  bmp.color = fs::Color(0x475569u);
  bmp.transparent = true;
  bmp.opacity = 0.38;
  bmp.shininess = 96.0;
  auto bmat = fs::phong(bmp);
  bmat->patch = createPbrClearcoatSssPatch(0.65, 0.40, 0.25, 0.20);
  out.block_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.14, 0.16), bmat);
  out.block_mesh->position.set(0.0, 0.02, 0.0);
  out.scene->add(out.block_mesh);

  // Glowing hidden internal crack/void flaw inside weld block
  fs::MaterialParams fmp{};
  fmp.color = fs::Color(0xef4444u);
  fmp.emissive = fs::Color(0xff2d20u);
  fmp.emissiveIntensity = 1.6;
  out.flaw_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.022, 16, 12), fs::phong(fmp));
  out.scene->add(out.flaw_mesh);

  // Pulsing cyan ultrasonic compressional wavefront disk propagating vertically through block
  fs::MaterialParams wmp{};
  wmp.color = fs::Color(0x38bdf8u);
  wmp.emissive = fs::Color(0x0ea5e9u);
  wmp.emissiveIntensity = 1.8;
  wmp.transparent = true;
  wmp.opacity = 0.72;
  out.wave_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.055, 0.055, 0.008, 22), fs::phong(wmp));
  out.scene->add(out.wave_mesh);

  // 8 modal harmonic spectrum bars behind the block
  for (int i = 0; i < 8; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x22d3eeu);
    mp.emissive = fs::Color(0x06b6d4u);
    mp.emissiveIntensity = 0.85;
    auto bar = fs::make<fs::Mesh>(fs::boxGeometry(0.022, 0.08, 0.022), fs::phong(mp));
    bar->position.set((static_cast<double>(i) - 3.5) * 0.036, 0.0, -0.14);
    out.scene->add(bar);
    out.bar_meshes.push_back(std::move(bar));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.005, 12.0);
  out.camera->position.set(0.28, 0.22, 0.42);
  out.camera->lookAt(0.0, 0.02, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAcousticsNdtPEScene(out, sim, 0.0);
  return out;
}

void syncAcousticsNdtPEScene(AcousticsNdtPeScene& pe_scene, const AcousticsModalNdtSolver& sim, double anim_t) {
  const double thick_mm = std::max(10.0, sim.config().specimen_thick_m * 1000.0);
  const double frac = std::clamp(sim.config().flaw_depth_mm / thick_mm, 0.1, 0.9);
  if (pe_scene.flaw_mesh) {
    pe_scene.flaw_mesh->visible = sim.lastSummary().flaw_detected;
    pe_scene.flaw_mesh->position.set(0.0, 0.09 - 0.14 * frac, 0.0);
    const double s = std::clamp(sim.config().flaw_size_mm / 6.0, 0.35, 2.2);
    pe_scene.flaw_mesh->scale.set(s * 1.4, s * 0.55, s * 1.2);
  }
  if (pe_scene.wave_mesh) {
    // Ping-pong pulse-echo wave bouncing off the hidden flaw!
    const double cycle = std::fmod(anim_t * 1.25, 2.0);
    const double u = (cycle < 1.0) ? cycle : (2.0 - cycle);
    pe_scene.wave_mesh->position.set(0.0, 0.09 - 0.14 * frac * u, 0.0);
  }
  const auto& modes = sim.modes();
  for (std::size_t i = 0; i < std::min(modes.size(), pe_scene.bar_meshes.size()); ++i) {
    const double osc = 0.55 + 0.45 * std::abs(std::sin(anim_t * (2.5 + 1.2 * static_cast<double>(i))));
    const double h = std::max(0.15, modes[i].amplitude * 1.8 * osc);
    pe_scene.bar_meshes[i]->scale.set(1.0, h, 1.0);
    pe_scene.bar_meshes[i]->position.set((static_cast<double>(i) - 3.5) * 0.036, -0.05 + 0.04 * h, -0.14);
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 36: Working CRT Television 2.0 + BLDC Motor + Meissner Superconductor
// ============================================================================
CrtV2DevicesPeScene buildCrtV2DevicesPEScene(const CrtV2DevicesSolver& sim) {
  CrtV2DevicesPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_crt_v2_devices_scene";
  out.scene->background = fs::Color(0x080b12);

  setupStudioLightingRig(*out.scene, 0.0, 0.06, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.20, 0.0, 0.60, 14);
  auto pbr = createPbrClearcoatSssPatch(0.75, 0.45, 0.20, 0.18);

  if (sim.config().mode == CrtV2DeviceMode::CrtTvFullRaster) {
    // CRT glass funnel & bezel behind the live 16x12 P22 phosphor pixel matrix
    fs::MaterialParams gmp{};
    gmp.color = fs::Color(0x1e293bu);
    gmp.shininess = 110.0;
    gmp.transparent = true;
    gmp.opacity = 0.55;
    auto funnel = fs::make<fs::Mesh>(fs::cylinderGeometry(0.05, 0.24, 0.34, 24), fs::phong(gmp));
    funnel->rotation.set(1.5707963, 0.0, 0.0);
    funnel->position.set(0.0, 0.08, -0.20);
    out.scene->add(funnel);

    // 16 x 12 live glowing P22 phosphor raster screen
    const int sw = sim.screenW(), sh = sim.screenH();
    for (int iy = 0; iy < sh; ++iy) {
      for (int ix = 0; ix < sw; ++ix) {
        fs::MaterialParams pmp{};
        pmp.color = fs::Color(0xffffffu);
        pmp.emissive = fs::Color(0xffffffu);
        pmp.emissiveIntensity = 1.25;
        auto px = fs::make<fs::Mesh>(fs::boxGeometry(0.025, 0.022, 0.008), fs::phong(pmp));
        const double x = (static_cast<double>(ix) / (sw - 1) - 0.5) * 0.42;
        const double y = (static_cast<double>(iy) / (sh - 1) - 0.5) * 0.28 + 0.08;
        px->position.set(x, y, -0.02);
        out.scene->add(px);
        out.pixel_meshes.push_back(std::move(px));
      }
    }
    // Interactive 3D Neodymium Magnet hovering in front of CRT screen!
    fs::MaterialParams mmp{};
    mmp.color = fs::Color(0xef4444u);
    mmp.emissive = fs::Color(0xdc2626u);
    mmp.emissiveIntensity = 0.55;
    mmp.shininess = 120.0;
    auto mmat = fs::phong(mmp);
    mmat->patch = pbr;
    out.magnet_or_rotor = fs::make<fs::Mesh>(fs::cylinderGeometry(0.032, 0.032, 0.045, 20), mmat);
    out.magnet_or_rotor->rotation.set(1.5707963, 0.0, 0.0);
    out.scene->add(out.magnet_or_rotor);
  } else if (sim.config().mode == CrtV2DeviceMode::BldcMotorElectromag) {
    // 8 stator coils + spinning permanent-magnet rotor
    for (int k = 0; k < 8; ++k) {
      const double a = static_cast<double>(k) * (3.14159265358979323846 / 4.0);
      fs::MaterialParams cmp{};
      cmp.color = fs::Color(0xd97706u);
      cmp.emissive = fs::Color(0xb45309u);
      cmp.emissiveIntensity = 0.45;
      auto cm = fs::make<fs::Mesh>(fs::boxGeometry(0.048, 0.048, 0.14), fs::phong(cmp));
      cm->position.set(0.16 * std::cos(a), 0.16 * std::sin(a) + 0.06, 0.0);
      out.scene->add(cm);
      out.pixel_meshes.push_back(std::move(cm));
    }
    fs::MaterialParams rmp{};
    rmp.color = fs::Color(0x38bdf8u);
    rmp.shininess = 120.0;
    auto rmat = fs::phong(rmp);
    rmat->patch = pbr;
    out.magnet_or_rotor = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.07, 0.16), rmat);
    out.magnet_or_rotor->position.set(0.0, 0.06, 0.0);
    out.scene->add(out.magnet_or_rotor);
  } else {
    // Halbach NdFeB magnetic track + levitating cryo YBCO superconductor puck!
    fs::MaterialParams tmp{};
    tmp.color = fs::Color(0xef4444u);
    tmp.shininess = 90.0;
    auto track = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.036, 0.20), fs::phong(tmp));
    track->position.set(0.0, -0.04, 0.0);
    out.scene->add(track);
    fs::MaterialParams smp{};
    smp.color = fs::Color(0x38bdf8u);
    smp.emissive = fs::Color(0x0284c7u);
    smp.emissiveIntensity = 0.95;
    smp.shininess = 125.0;
    auto smat = fs::phong(smp);
    smat->patch = pbr;
    out.magnet_or_rotor = fs::make<fs::Mesh>(fs::cylinderGeometry(0.075, 0.075, 0.036, 24), smat);
    out.scene->add(out.magnet_or_rotor);
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.26, 0.22, 0.62);
  out.camera->lookAt(0.0, 0.06, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncCrtV2DevicesPEScene(out, sim);
  return out;
}

void syncCrtV2DevicesPEScene(CrtV2DevicesPeScene& pe_scene, const CrtV2DevicesSolver& sim) {
  if (sim.config().mode == CrtV2DeviceMode::CrtTvFullRaster) {
    const auto& scr = sim.screen();
    const std::size_t n = std::min(scr.size(), pe_scene.pixel_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      const auto& p = scr[i];
      auto& m = pe_scene.pixel_meshes[i];
      if (m->material) {
        m->material->color.setRGB(p.r, p.g, p.b);
        m->material->emissive.setRGB(p.r, p.g, p.b);
        m->material->emissiveIntensity = 1.25;
      }
    }
    if (pe_scene.magnet_or_rotor) {
      pe_scene.magnet_or_rotor->visible = (sim.config().magnet_moment_am2 > 0.25);
      pe_scene.magnet_or_rotor->position.set(sim.config().magnet_x_norm * 0.18, 0.08, 0.09);
    }
  } else if (sim.config().mode == CrtV2DeviceMode::BldcMotorElectromag) {
    if (pe_scene.magnet_or_rotor) {
      pe_scene.magnet_or_rotor->rotation.set(0.0, 0.0, sim.rotorAngleRad());
    }
  } else if (pe_scene.magnet_or_rotor) {
    const double gap = sim.lastSummary().levitation_gap_mm * 0.004;
    pe_scene.magnet_or_rotor->position.set(0.0, -0.002 + gap, 0.0);
    if (pe_scene.magnet_or_rotor->material) {
      const double sc = sim.lastSummary().superconducting_frac;
      pe_scene.magnet_or_rotor->material->emissiveIntensity = 0.2 + 1.1 * sc;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 37: Plasma Arc, Galvanic Corrosion & 3D Lichtenberg Lightning Tree
// ============================================================================
PlasmaChemistryPeScene buildPlasmaChemistryPEScene(const PlasmaChemistrySolver& sim) {
  PlasmaChemistryPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_plasma_chemistry_scene";
  out.scene->background = fs::Color(0x070a12);

  setupStudioLightingRig(*out.scene, 0.0, 0.02, 0.0, 0.72, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.50, 14);

  // Translucent refractive PMMA acrylic dielectric block enclosing the 3D Lichtenberg fractal lightning tree!
  fs::MaterialParams amp{};
  amp.color = fs::Color(0x1e3a5fu);
  amp.transparent = true;
  amp.opacity = 0.26;
  amp.shininess = 128.0;
  auto block = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.30, 0.36), fs::phong(amp));
  block->position.set(0.0, 0.0, 0.0);
  out.scene->add(block);

  for (std::size_t i = 0; i < sim.branches().size(); ++i) {
    const auto& br = sim.branches()[i];
    const double dx = br.x1 - br.x0, dy = br.y1 - br.y0, dz = br.z1 - br.z0;
    const double len = std::max(0.004, std::sqrt(dx * dx + dy * dy + dz * dz));
    fs::MaterialParams bmp{};
    bmp.color = fs::Color(br.generation == 0 ? 0xffffffu : 0x38bdf8u);
    bmp.emissive = fs::Color(br.generation <= 1 ? 0x7dd3fcu : 0x818cf8u);
    bmp.emissiveIntensity = 2.1 - 0.22 * static_cast<double>(br.generation);
    auto m = fs::make<fs::Mesh>(fs::cylinderGeometry(br.radius * 0.75, br.radius, len, 8), fs::phong(bmp));
    m->position.set(0.5 * (br.x0 + br.x1), 0.5 * (br.y0 + br.y1), 0.5 * (br.z0 + br.z1));
    m->rotation.set(std::atan2(dz, -dy) * 0.65, 0.0, std::atan2(dx, -dy) * 0.65);
    out.scene->add(m);
    out.branch_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.34, 0.24, 0.52);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  return out;
}

void syncPlasmaChemistryPEScene(PlasmaChemistryPeScene& pe_scene, const PlasmaChemistrySolver& sim) {
  const bool trig = sim.lastSummary().breakdown_triggered;
  for (auto& m : pe_scene.branch_meshes) {
    if (m->material) {
      m->material->emissiveIntensity = trig ? 2.0 : 0.45;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 38: Quantum 2.0 (Kohn-Sham DFT / ReaxFF Reactive MD / 3D Frank-Read DDD)
// ============================================================================
QuantumDftReaxDddPeScene buildQuantumDftReaxDddPEScene(const QuantumDftReaxffDddSolver& sim) {
  QuantumDftReaxDddPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_quantum_v2_scene";
  out.scene->background = fs::Color(0x070b14);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.78, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.20, 0.0, 0.55, 14);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.25, 0.55, 0.14);

  if (sim.config().mode == QuantumV2Mode::DislocationDynamics3D) {
    // Translucent crystal slip plane & grain-boundary barrier wall
    fs::MaterialParams gb_mp{};
    gb_mp.color = fs::Color(0x818cf8u);
    gb_mp.transparent = true;
    gb_mp.opacity = 0.28;
    auto gb = fs::make<fs::Mesh>(fs::boxGeometry(0.56, 0.24, 0.012), fs::phong(gb_mp));
    gb->position.set(0.0, 0.05, -0.22);
    out.scene->add(gb);

    for (std::size_t i = 0; i < sim.dislocationLine().size(); ++i) {
      fs::MaterialParams dmp{};
      const bool pin = sim.dislocationLine()[i].pinned;
      dmp.color = fs::Color(pin ? 0xf59e0bu : 0x38bdf8u);
      dmp.emissive = fs::Color(pin ? 0xd97706u : 0x0ea5e9u);
      dmp.emissiveIntensity = pin ? 1.4 : 1.9;
      auto m = fs::make<fs::Mesh>(fs::sphereGeometry(pin ? 0.022 : 0.016, 14, 10), fs::phong(dmp));
      out.scene->add(m);
      out.node_meshes.push_back(std::move(m));
    }
  } else if (sim.config().mode == QuantumV2Mode::ReaxFfReactiveMd) {
    for (std::size_t i = 0; i < sim.reaxAtoms().size(); ++i) {
      const int el = sim.reaxAtoms()[i].element;
      fs::MaterialParams amp{};
      amp.color = fs::Color(el == 1 ? 0xef4444u : (el == 2 ? 0xe2e8f0u : 0x38bdf8u));
      amp.emissive = fs::Color(el == 1 ? 0xdc2626u : 0x0284c7u);
      amp.emissiveIntensity = 0.75;
      amp.shininess = 125.0;
      auto mat = fs::phong(amp);
      mat->patch = pbr;
      auto m = fs::make<fs::Mesh>(fs::sphereGeometry(el == 2 ? 0.020 : 0.030, 14, 10), mat);
      out.scene->add(m);
      out.node_meshes.push_back(std::move(m));
    }
  } else {
    // Real-Space Kohn-Sham DFT concentric electron-density probability shells rho(r)
    for (int s = 0; s < 10; ++s) {
      const double r = 0.03 + static_cast<double>(s) * 0.026;
      fs::MaterialParams omp{};
      omp.color = fs::Color(s < 3 ? 0xfbbf24u : 0x38bdf8u);
      omp.emissive = fs::Color(s < 3 ? 0xf59e0bu : 0x0ea5e9u);
      omp.emissiveIntensity = 1.4 - 0.10 * s;
      omp.transparent = true;
      omp.opacity = std::max(0.14, 0.75 - 0.065 * s);
      auto m = fs::make<fs::Mesh>(fs::sphereGeometry(r, 20, 14), fs::phong(omp));
      m->position.set(0.0, 0.06, 0.0);
      out.scene->add(m);
      out.node_meshes.push_back(std::move(m));
    }
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.32, 0.34, 0.56);
  out.camera->lookAt(0.0, 0.04, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncQuantumDftReaxDddPEScene(out, sim);
  return out;
}

void syncQuantumDftReaxDddPEScene(QuantumDftReaxDddPeScene& pe_scene, const QuantumDftReaxffDddSolver& sim) {
  if (sim.config().mode == QuantumV2Mode::DislocationDynamics3D) {
    const auto& line = sim.dislocationLine();
    const std::size_t n = std::min(line.size(), pe_scene.node_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      pe_scene.node_meshes[i]->position.set(line[i].x * 0.0022, 0.04, -line[i].y * 0.0018);
    }
  } else if (sim.config().mode == QuantumV2Mode::ReaxFfReactiveMd) {
    const auto& atoms = sim.reaxAtoms();
    const std::size_t n = std::min(atoms.size(), pe_scene.node_meshes.size());
    for (std::size_t i = 0; i < n; ++i) {
      pe_scene.node_meshes[i]->position.set(atoms[i].x * 0.065, atoms[i].y * 0.065 + 0.05, atoms[i].z * 0.065);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 39: Ballistics 3.0 - Full 3D Tank/IFV Armor Assembly + Spall Cone
// ============================================================================
TankBallistics3DPeScene buildTankBallistics3DPEScene(const Ballistics3DTankSolver& sim) {
  TankBallistics3DPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_tank_ballistics_3d_scene";
  out.scene->background = fs::Color(0x0a0e16);

  setupStudioLightingRig(*out.scene, 0.2, 0.55, 0.0, 2.8, true);
  addEngineeringFloorGrid(*out.scene, 0.2, 0.0, 0.0, 2.4, 16);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.78, 0.34, 0.12, 0.24);

  for (const auto& seg : sim.segments()) {
    fs::MaterialParams mp{};
    if (seg.role == 1) {
      mp.color = fs::Color(0x4d7c0fu);  // Olive ERA blocks
    } else if (seg.role == 2) {
      mp.color = fs::Color(0xf59e0bu);  // Internal ammunition rack
      mp.emissive = fs::Color(0xd97706u);
      mp.emissiveIntensity = 0.25;
    } else if (seg.role == 3) {
      mp.color = fs::Color(0x64748bu);  // Engine/bulkhead
    } else {
      mp.color = fs::Color(0x3f4e45u);  // Sloped RHA/composite hull & turret
      mp.transparent = true;
      mp.opacity = 0.78;  // Slightly see-through so behind-armor spall cone & ammo rack are visible
    }
    mp.map = metal_tex;
    mp.shininess = 88.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto mesh = fs::make<fs::Mesh>(fs::boxGeometry(seg.sx, seg.sy, seg.sz), mat);
    mesh->name = "tank_seg_" + seg.name;
    mesh->position.set(seg.x, seg.y, seg.z);
    if (seg.obliquity_deg > 10.0 && seg.role == 0) {
      mesh->rotation.z = -seg.obliquity_deg * (3.14159265358979323846 / 180.0) * 0.45;
    }
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    out.scene->add(mesh);
    out.seg_meshes.push_back(std::move(mesh));
  }

  // Incoming WHA long-rod / HEAT warhead projectile
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xfbbf24u);
  pmp.emissive = fs::Color(0xf97316u);
  pmp.emissiveIntensity = 1.65;
  pmp.shininess = 120.0;
  out.projectile_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.036, 0.48, 12), fs::phong(pmp));
  out.projectile_mesh->rotation.z = 1.5707963;
  out.projectile_mesh->name = "tank_projectile_rod";
  out.scene->add(out.projectile_mesh);

  // Behind-armor incandescent 3D spall cone particle cloud
  auto sp_geo = fs::make<fs::BufferGeometry>();
  auto sp_mat = createLitSphereParticlesMaterial(9.5, 1.85, "tank_spall_cone_pts");
  out.spall_cloud = fs::make<fs::Points>(sp_geo, sp_mat);
  out.spall_cloud->name = "tank_spall_cone";
  out.scene->add(out.spall_cloud);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.02, 40.0);
  out.camera->position.set(-1.6, 1.55, 2.75);
  out.camera->lookAt(0.25, 0.55, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncTankBallistics3DPEScene(out, sim);
  return out;
}

void syncTankBallistics3DPEScene(TankBallistics3DPeScene& pe_scene, const Ballistics3DTankSolver& sim) {
  const auto& segs = sim.segments();
  const std::size_t ns = std::min(segs.size(), pe_scene.seg_meshes.size());
  for (std::size_t i = 0; i < ns; ++i) {
    const auto& s = segs[i];
    auto& m = pe_scene.seg_meshes[i];
    if (m->material) {
      if (s.breached) {
        m->material->color = fs::Color(0xef4444u);
        m->material->emissive = fs::Color(0xff3b1fu);
        m->material->emissiveIntensity = (s.role == 2) ? 1.85 : 0.95;
      } else if (s.hit) {
        m->material->color = fs::Color(0xf59e0bu);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = 0.65;
      }
    }
    m->userData["rha_mm"] = s.rha_equiv_mm;
    m->userData["breached"] = s.breached ? 1.0 : 0.0;
  }
  if (pe_scene.projectile_mesh) {
    pe_scene.projectile_mesh->position.set(sim.projectileX(), sim.projectileY(), sim.projectileZ());
    pe_scene.projectile_mesh->visible = !sim.lastSummary().rod_shattered;
  }
  if (pe_scene.spall_cloud && pe_scene.spall_cloud->geometry) {
    const auto& sp = sim.spall();
    std::vector<float> pos;
    std::vector<float> col;
    pos.reserve(std::max<std::size_t>(1, sp.size()) * 3u);
    col.reserve(std::max<std::size_t>(1, sp.size()) * 3u);
    for (const auto& f : sp) {
      pos.push_back(static_cast<float>(f.x));
      pos.push_back(static_cast<float>(f.y));
      pos.push_back(static_cast<float>(f.z));
      const double hot = std::clamp((f.temp_k - 600.0) / 1400.0, 0.0, 1.0);
      const fs::Color c = fs::Color(0xf97316u).lerp(fs::Color(0xfffbebu), hot);
      col.push_back(static_cast<float>(c.r));
      col.push_back(static_cast<float>(c.g));
      col.push_back(static_cast<float>(c.b));
    }
    if (pos.empty()) {
      pos.assign(3, 0.0f);
      col.assign(3, 0.0f);
    }
    auto pa = fs::attr(std::move(pos), 3);
    pa->setDynamic();
    auto ca = fs::attr(std::move(col), 3);
    ca->setDynamic();
    pe_scene.spall_cloud->geometry->setAttribute("position", std::move(pa));
    pe_scene.spall_cloud->geometry->setAttribute("color", std::move(ca));
    pe_scene.spall_cloud->visible = !sp.empty();
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 40: Forming, Forging, Extrusion & Vacuum Thermoforming 2.0 Studio
// ============================================================================
FormingStudioPeScene buildFormingStudioPEScene(const FormingForgingStudioSolver& sim) {
  FormingStudioPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_forming_studio_scene";
  out.scene->background = fs::Color(0x0b1018);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.55, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.005, 0.0, 0.35, 12);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.82, 0.35, 0.15, 0.22);

  // Lower hydraulic anvil + upper moving platen
  fs::MaterialParams amp{};
  amp.color = fs::Color(0x334155u);
  amp.map = metal_tex;
  amp.shininess = 90.0;
  auto anvil = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 0.025, 0.24), fs::phong(amp));
  anvil->position.set(0.0, -0.0125, 0.0);
  anvil->receiveShadow = true;
  out.scene->add(anvil);

  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xd97706u);
  pmp.map = metal_tex;
  pmp.shininess = 110.0;
  auto pmat = fs::phong(pmp);
  pmat->patch = pbr;
  out.platen_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.26, 0.032, 0.22), pmat);
  out.platen_mesh->castShadow = true;
  out.scene->add(out.platen_mesh);

  const bool is_glass = (sim.config().preset == FormingSpecimenPreset::TemperedGlassExplode);
  for (std::size_t i = 0; i < sim.cells().size(); ++i) {
    const auto& c = sim.cells()[i];
    fs::MaterialParams cmp{};
    cmp.color = fs::Color(is_glass ? 0x9be7ffu : 0x94a3b8u);
    cmp.shininess = is_glass ? 128.0 : 84.0;
    cmp.transparent = is_glass;
    cmp.opacity = is_glass ? 0.72 : 1.0;
    auto mat = fs::phong(cmp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(c.sx, c.sy, c.sz), mat);
    m->castShadow = true;
    out.scene->add(m);
    out.cell_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.26, 0.22, 0.36);
  out.camera->lookAt(0.0, 0.07, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncFormingStudioPEScene(out, sim);
  return out;
}

void syncFormingStudioPEScene(FormingStudioPeScene& pe_scene, const FormingForgingStudioSolver& sim) {
  if (pe_scene.platen_mesh) {
    pe_scene.platen_mesh->position.set(0.0, sim.platenY() + 0.016, 0.0);
  }
  const auto& cells = sim.cells();
  const std::size_t n = std::min(cells.size(), pe_scene.cell_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.cell_meshes[i];
    m->position.set(c.x, c.y, c.z);
    if (m->material) {
      const double hot = std::clamp((c.temp_k - 350.0) / 1000.0, 0.0, 1.0);
      const double dmg = std::clamp(c.damage, 0.0, 1.0);
      fs::Color col = fs::Color(0x60a5fau).lerp(fs::Color(0xf97316u), std::max(hot, dmg));
      if (c.detached) col = fs::Color(0xef4444u);
      m->material->color = col;
      m->material->emissive = fs::Color(0xff521bu);
      m->material->emissiveIntensity = std::max(hot * 1.45, dmg * 0.75);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 41: Virtual Machining & Thermal Joining 3.0 (Drilling/Turning/Solder/Weld)
// ============================================================================
MachiningJoiningV3PeScene buildMachiningJoiningV3PEScene(const MachiningJoiningV3Solver& sim) {
  MachiningJoiningV3PeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_machining_joining_v3_scene";
  out.scene->background = fs::Color(0x090d15);

  setupStudioLightingRig(*out.scene, 0.0, 0.05, 0.0, 0.55, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.05, 0.0, 0.35, 14);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.28, 0.15, 0.22);

  for (const auto& nd : sim.nodes()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(nd.kind == 2 ? 0xe2e8f0u : (nd.kind == 1 ? 0xfbbf24u : 0x64748bu));
    mp.shininess = 110.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(nd.sx, nd.sy, nd.sz), mat);
    m->castShadow = true;
    out.scene->add(m);
    out.node_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.005, 10.0);
  out.camera->position.set(0.24, 0.22, 0.34);
  out.camera->lookAt(0.0, 0.03, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncMachiningJoiningV3PEScene(out, sim);
  return out;
}

void syncMachiningJoiningV3PEScene(MachiningJoiningV3PeScene& pe_scene, const MachiningJoiningV3Solver& sim) {
  const auto& nodes = sim.nodes();
  const std::size_t n = std::min(nodes.size(), pe_scene.node_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nodes[i];
    auto& m = pe_scene.node_meshes[i];
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material) {
      const double hot = std::clamp((nd.temp_k - 360.0) / 1350.0, 0.0, 1.0);
      if (nd.kind == 1) {
        m->material->color = fs::Color(0xfef08au);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = 1.9;
      } else if (nd.kind == 2) {
        m->material->color = fs::Color(0xcbd5e1u).lerp(fs::Color(0xffedd5u), hot);
        m->material->emissive = fs::Color(0xff6b2bu);
        m->material->emissiveIntensity = 0.45 + 1.35 * hot;
      } else {
        m->material->color = fs::Color(0x64748bu).lerp(fs::Color(0xef4444u), hot);
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = hot * 1.1;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 42: Civil & Building Eurocode Calculator + Heavy-Axle Asphalt 2.0
// ============================================================================
CivilAsphaltV3PeScene buildCivilAsphaltV3PEScene(const CivilBuildingAsphaltV3Solver& sim) {
  CivilAsphaltV3PeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_civil_asphalt_v3_scene";
  out.scene->background = fs::Color(0x0b111c);

  setupStudioLightingRig(*out.scene, 0.0, 1.0, 0.0, 5.5, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.05, 0.0, 4.5, 16);
  auto conc_tex = proceduralConcreteMasonryTexture();

  for (const auto& nd : sim.nodes()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(nd.role == 1 ? 0x38bdf8u : (nd.role == 2 ? 0xf59e0bu : 0x64748bu));
    mp.map = conc_tex;
    mp.shininess = 28.0;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(nd.sx, nd.sy, nd.sz), fs::phong(mp));
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.node_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.05, 80.0);
  out.camera->position.set(3.8, 3.1, 5.2);
  out.camera->lookAt(0.0, 0.6, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncCivilAsphaltV3PEScene(out, sim);
  return out;
}

void syncCivilAsphaltV3PEScene(CivilAsphaltV3PeScene& pe_scene, const CivilBuildingAsphaltV3Solver& sim) {
  const auto& nodes = sim.nodes();
  const std::size_t n = std::min(nodes.size(), pe_scene.node_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nodes[i];
    auto& m = pe_scene.node_meshes[i];
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material) {
      if (nd.role == 2) {
        m->material->color = fs::Color(0xf59e0bu);
      } else if (nd.failed || nd.crack_damage > 0.65) {
        m->material->color = fs::Color(0xef4444u);
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = 0.65;
      } else if (nd.crack_damage > 0.25) {
        m->material->color = fs::Color(0xf59e0bu);
      } else {
        m->material->color = fs::Color(safetyFactorToHexColor(nd.safety_factor, false));
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 43: Automotive Workshop 2.0 (850 C Brake Disc / Euro NCAP / Gearbox)
// ============================================================================
AutoWorkshopV2PeScene buildAutoWorkshopV2PEScene(const AutomotiveWorkshopV2Solver& sim) {
  AutoWorkshopV2PeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_auto_workshop_v2_scene";
  out.scene->background = fs::Color(0x090c14);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.60, 14);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.30, 0.15, 0.20);

  for (const auto& nd : sim.nodes()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(nd.role == 1 ? 0xdc2626u : (nd.role == 2 ? 0x334155u : 0x94a3b8u));
    mp.map = metal_tex;
    mp.shininess = 105.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(nd.sx, nd.sy, nd.sz), mat);
    m->castShadow = true;
    out.scene->add(m);
    out.node_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.36, 0.24, 0.56);
  out.camera->lookAt(0.0, 0.02, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAutoWorkshopV2PEScene(out, sim);
  return out;
}

void syncAutoWorkshopV2PEScene(AutoWorkshopV2PeScene& pe_scene, const AutomotiveWorkshopV2Solver& sim) {
  const auto& nodes = sim.nodes();
  const std::size_t n = std::min(nodes.size(), pe_scene.node_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nodes[i];
    auto& m = pe_scene.node_meshes[i];
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material) {
      const double hot = std::clamp((nd.temp_k - 520.0) / 620.0, 0.0, 1.0);
      if (nd.role == 0) {
        m->material->color = fs::Color(0x64748bu).lerp(fs::Color(0xff5a1fu), std::max(hot, nd.damage));
        m->material->emissive = fs::Color(0xff3b00u).lerp(fs::Color(0xffd166u), hot);
        m->material->emissiveIntensity = hot * 2.15 + nd.damage * 0.45;
      } else if (nd.role == 1 && sim.config().preset == AutoWorkshopV2Preset::EuroNcapCrashRail) {
        m->material->color = fs::Color(0x38bdf8u).lerp(fs::Color(0xfef08au), nd.damage);
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 44: Working Devices & Electronics 3.0 (X-Ray / CRT Implosion / Busbar)
// ============================================================================
DevicesXrayCrt3PeScene buildDevicesXrayCrt3PEScene(const DevicesXrayCrt3Solver& sim) {
  DevicesXrayCrt3PeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_devices_v3_scene";
  out.scene->background = fs::Color(0x070b12);

  setupStudioLightingRig(*out.scene, 0.0, 0.05, 0.0, 0.90, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.65, 14);

  for (const auto& el : sim.elements()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(el.role == 2 ? 0xfbbf24u : (el.role == 1 ? 0xef4444u : 0x38bdf8u));
    mp.emissive = fs::Color(el.role == 1 ? 0xf97316u : 0x0284c7u);
    mp.emissiveIntensity = 0.75;
    mp.shininess = 96.0;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(el.sx, el.sy, el.sz), fs::phong(mp));
    out.scene->add(m);
    out.elem_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.32, 0.24, 0.62);
  out.camera->lookAt(0.0, 0.04, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncDevicesXrayCrt3PEScene(out, sim);
  return out;
}

void syncDevicesXrayCrt3PEScene(DevicesXrayCrt3PeScene& pe_scene, const DevicesXrayCrt3Solver& sim) {
  const auto& elems = sim.elements();
  const std::size_t n = std::min(elems.size(), pe_scene.elem_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& el = elems[i];
    auto& m = pe_scene.elem_meshes[i];
    m->position.set(el.x, el.y, el.z);
    if (m->material) {
      const double u = std::clamp(el.intensity, 0.0, 1.0);
      if (sim.config().mode == DevicesV3Mode::XrayRadiographyTube && el.role == 0) {
        m->material->color = fs::Color(0x091628u).lerp(fs::Color(0x7dd3fcu), u);
        m->material->emissive = fs::Color(0x38bdf8u);
        m->material->emissiveIntensity = 0.25 + 1.55 * u;
      } else {
        m->material->color = fs::Color(0x38bdf8u).lerp(fs::Color(0xff5a1fu), u);
        m->material->emissive = fs::Color(0xff6b2bu);
        m->material->emissiveIntensity = 0.35 + 1.45 * u;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 45: Soft Matter, Paper Wetting/Origami, 3D Kevlar Weave & Granular DEM
// ============================================================================
SoftDemPeScene buildSoftDemPEScene(const SoftPaperTextileDemSolver& sim) {
  SoftDemPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_soft_dem_scene";
  out.scene->background = fs::Color(0x0a0f18);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.65, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.02, 0.0, 0.45, 14);

  auto pgeo = fs::make<fs::BufferGeometry>();
  out.particle_cloud = fs::make<fs::Points>(pgeo, createLitSphereParticlesMaterial(11.5, 0.85, "soft_dem_pts"));
  out.scene->add(out.particle_cloud);

  fs::MaterialParams bmp{};
  bmp.color = fs::Color(0xf59e0bu);
  bmp.emissive = fs::Color(0xd97706u);
  bmp.emissiveIntensity = 0.75;
  out.bullet_or_wall = fs::make<fs::Mesh>(fs::sphereGeometry(0.022, 16, 12), fs::phong(bmp));
  out.scene->add(out.bullet_or_wall);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.005, 12.0);
  out.camera->position.set(0.30, 0.24, 0.44);
  out.camera->lookAt(0.0, 0.06, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncSoftDemPEScene(out, sim);
  return out;
}

void syncSoftDemPEScene(SoftDemPeScene& pe_scene, const SoftPaperTextileDemSolver& sim) {
  const auto& pts = sim.particles();
  std::vector<float> pos;
  std::vector<float> col;
  pos.reserve(std::max<std::size_t>(1, pts.size()) * 3u);
  col.reserve(std::max<std::size_t>(1, pts.size()) * 3u);
  bool found_special = false;
  for (const auto& p : pts) {
    if (p.kind == 1 && pe_scene.bullet_or_wall && !found_special) {
      pe_scene.bullet_or_wall->position.set(p.x, p.y, p.z);
      pe_scene.bullet_or_wall->visible = true;
      found_special = true;
      continue;
    }
    pos.push_back(static_cast<float>(p.x));
    pos.push_back(static_cast<float>(p.y));
    pos.push_back(static_cast<float>(p.z));
    fs::Color c(0xd4a373u);
    if (sim.config().mode == SoftMatterDemMode::PaperOrigamiWetting) {
      c = fs::Color(0xf8fafcu).lerp(fs::Color(0x38bdf8u), std::clamp(p.stress_or_wet, 0.0, 1.0));
    } else if (sim.config().mode == SoftMatterDemMode::KevlarBallisticWeave) {
      c = p.broken ? fs::Color(0xef4444u)
                   : fs::Color(0xfacc15u).lerp(fs::Color(0xf97316u), std::clamp(p.stress_or_wet, 0.0, 1.0));
    } else {
      c = fs::Color(0xe2c799u).lerp(fs::Color(0x926239u), std::clamp(p.stress_or_wet, 0.0, 1.0));
    }
    col.push_back(static_cast<float>(c.r));
    col.push_back(static_cast<float>(c.g));
    col.push_back(static_cast<float>(c.b));
  }
  if (!found_special && pe_scene.bullet_or_wall) pe_scene.bullet_or_wall->visible = false;
  if (pos.empty()) {
    pos.assign(3, 0.0f);
    col.assign(3, 0.0f);
  }
  if (pe_scene.particle_cloud && pe_scene.particle_cloud->geometry) {
    auto pa = fs::attr(std::move(pos), 3);
    pa->setDynamic();
    auto ca = fs::attr(std::move(col), 3);
    ca->setDynamic();
    pe_scene.particle_cloud->geometry->setAttribute("position", std::move(pa));
    pe_scene.particle_cloud->geometry->setAttribute("color", std::move(ca));
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 46: Coupled FSI, Joukowsky Water Hammer, Leidenfrost Quench & Flutter
// ============================================================================
FsiLeidenfrostPeScene buildFsiLeidenfrostPEScene(const FsiLeidenfrostFlutterSolver& sim) {
  FsiLeidenfrostPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_fsi_leidenfrost_scene";
  out.scene->background = fs::Color(0x08101c);

  setupStudioLightingRig(*out.scene, 0.0, 0.08, 0.0, 0.90, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.14, 0.0, 0.65, 14);

  for (const auto& nd : sim.nodes()) {
    fs::MaterialParams mp{};
    if (nd.role == 0) {
      mp.color = fs::Color(0x0284c7u);
      mp.transparent = true;
      mp.opacity = 0.42;
    } else if (nd.role == 2) {
      mp.color = fs::Color(0xe0f2feu);
      mp.emissive = fs::Color(0x7dd3fcu);
      mp.emissiveIntensity = 0.85;
      mp.transparent = true;
      mp.opacity = 0.72;
    } else {
      mp.color = fs::Color(0x94a3b8u);
      mp.shininess = 96.0;
    }
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(nd.sx, nd.sy, nd.sz), fs::phong(mp));
    out.scene->add(m);
    out.node_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.36, 0.28, 0.56);
  out.camera->lookAt(0.0, 0.04, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncFsiLeidenfrostPEScene(out, sim);
  return out;
}

void syncFsiLeidenfrostPEScene(FsiLeidenfrostPeScene& pe_scene, const FsiLeidenfrostFlutterSolver& sim) {
  const auto& nodes = sim.nodes();
  const std::size_t n = std::min(nodes.size(), pe_scene.node_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nodes[i];
    auto& m = pe_scene.node_meshes[i];
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material && nd.role == 1) {
      const double hot = std::clamp((nd.field_val - 200.0) / 800.0, 0.0, 1.0);
      m->material->color = fs::Color(0x64748bu).lerp(fs::Color(0xff521bu), hot);
      m->material->emissive = fs::Color(0xff4500u);
      m->material->emissiveIntensity = hot * 1.9;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 47: Interactive CALPHAD Alloy Designer, H-Embrittlement & Concrete Cure
// ============================================================================
AlloyDesignerChemPeScene buildAlloyDesignerChemPEScene(const AlloyDesignerChemV2Solver& sim) {
  AlloyDesignerChemPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_alloy_designer_scene";
  out.scene->background = fs::Color(0x090e17);

  setupStudioLightingRig(*out.scene, 0.0, 0.04, 0.0, 0.65, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.14, 0.0, 0.45, 14);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.25, 0.20, 0.18);

  for (const auto& c : sim.cells()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 105.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(c.sx, c.sy, c.sz), mat);
    m->position.set(c.x, c.y, c.z);
    m->castShadow = true;
    out.scene->add(m);
    out.cell_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 12.0);
  out.camera->position.set(0.28, 0.24, 0.38);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncAlloyDesignerChemPEScene(out, sim);
  return out;
}

void syncAlloyDesignerChemPEScene(AlloyDesignerChemPeScene& pe_scene, const AlloyDesignerChemV2Solver& sim) {
  const auto& cells = sim.cells();
  const std::size_t n = std::min(cells.size(), pe_scene.cell_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.cell_meshes[i];
    m->position.set(c.x, c.y, c.z);
    if (m->material) {
      if (c.phase_id == 2) {
        m->material->color = fs::Color(0xef4444u);  // Hard Martensite / hot concrete core
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = 0.65;
      } else if (c.phase_id == 1) {
        m->material->color = fs::Color(0xf59e0bu);  // Bainite / transitional
        m->material->emissive = fs::Color(0xb45309u);
        m->material->emissiveIntensity = 0.30;
      } else if (c.phase_id == 3) {
        m->material->color = fs::Color(0x22d3eeu);  // H-enriched crack tip
        m->material->emissive = fs::Color(0x06b6d4u);
        m->material->emissiveIntensity = 1.25;
      } else {
        m->material->color = fs::Color(0x64748bu);  // Ferrite / Pearlite / cool shell
        m->material->emissive.setHex(0x000000u);
        m->material->emissiveIntensity = 0.0;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 48: Quantum 3.0 - 3D KS Orbitals, Atom->Macro Bridge & Neutron Cascade
// ============================================================================
QuantumV3RadiationPeScene buildQuantumV3RadiationPEScene(const QuantumV3RadiationSolver& sim) {
  QuantumV3RadiationPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_quantum_v3_scene";
  out.scene->background = fs::Color(0x060a13);

  setupStudioLightingRig(*out.scene, 0.0, 0.02, 0.0, 0.85, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.24, 0.0, 0.55, 14);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.22, 0.45, 0.14);

  for (const auto& p : sim.points()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(p.state == 0 ? 0x38bdf8u : (p.state == 1 ? 0xf97316u : 0xa855f7u));
    mp.emissive = fs::Color(p.state == 0 ? 0x0ea5e9u : (p.state == 1 ? 0xea580cu : 0x9333eau));
    mp.emissiveIntensity = 1.35;
    mp.shininess = 120.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::sphereGeometry(p.r, 12, 8), mat);
    m->position.set(p.x, p.y, p.z);
    out.scene->add(m);
    out.point_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.36, 0.30, 0.54);
  out.camera->lookAt(0.0, 0.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncQuantumV3RadiationPEScene(out, sim);
  return out;
}

void syncQuantumV3RadiationPEScene(QuantumV3RadiationPeScene& pe_scene, const QuantumV3RadiationSolver& sim) {
  const auto& pts = sim.points();
  const std::size_t n = std::min(pts.size(), pe_scene.point_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& p = pts[i];
    auto& m = pe_scene.point_meshes[i];
    m->position.set(p.x, p.y, p.z);
    if (m->material) {
      if (p.state == 0) {
        m->material->color = fs::Color(0x38bdf8u);
        m->material->emissive = fs::Color(0x0284c7u);
      } else if (p.state == 1) {
        m->material->color = fs::Color(0xf97316u);
        m->material->emissive = fs::Color(0xea580cu);
      } else {
        m->material->color = fs::Color(0xc084fcu);
        m->material->emissive = fs::Color(0x9333eau);
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 49: Generative Inverse Design Pareto Front (Mass vs SF vs Cost)
// ============================================================================
GenerativeParetoPeScene buildGenerativeParetoPEScene(const GenerativeDesignResult& res) {
  GenerativeParetoPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_generative_pareto_scene";
  out.scene->background = fs::Color(0x080d16);

  setupStudioLightingRig(*out.scene, 0.0, 0.14, 0.0, 0.90, true);
  addEngineeringFloorGrid(*out.scene, 0.0, 0.0, 0.0, 0.65, 14);
  auto pbr = createPbrClearcoatSssPatch(0.80, 0.30, 0.20, 0.18);

  const std::size_t n = res.candidates.size();
  for (std::size_t i = 0; i < n; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 100.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.036, 0.12, 0.036), mat);
    m->castShadow = true;
    out.scene->add(m);
    out.bar_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 15.0);
  out.camera->position.set(0.45, 0.38, 0.62);
  out.camera->lookAt(0.0, 0.12, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncGenerativeParetoPEScene(out, res);
  return out;
}

void syncGenerativeParetoPEScene(GenerativeParetoPeScene& pe_scene, const GenerativeDesignResult& res) {
  const std::size_t n = std::min(res.candidates.size(), pe_scene.bar_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = res.candidates[i];
    auto& m = pe_scene.bar_meshes[i];
    const double x = std::clamp((c.mass_kg - 6.0) * 0.038, -0.35, 0.35);
    const double z = std::clamp((c.cost_usd - 55.0) * 0.0045, -0.30, 0.30);
    const double h = std::clamp(c.safety_factor * 0.075, 0.04, 0.32);
    m->scale.set(1.0, h / 0.12, 1.0);
    m->position.set(x, 0.5 * h, z);
    if (m->material) {
      if (c.pareto_optimal && c.meets_constraints) {
        m->material->color = fs::Color(0x22c55eu);
        m->material->emissive = fs::Color(0x16a34au);
        m->material->emissiveIntensity = 1.25;
      } else if (c.meets_constraints) {
        m->material->color = fs::Color(0x38bdf8u);
        m->material->emissive = fs::Color(0x0284c7u);
        m->material->emissiveIntensity = 0.45;
      } else {
        m->material->color = fs::Color(0x64748bu);
        m->material->emissive.setHex(0x000000u);
        m->material->emissiveIntensity = 0.0;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 50: Unified 3D Multiphysics Sandbox + Side-by-Side A/B Material Arena
// ============================================================================
UnifiedSandboxAbPeScene buildUnifiedSandboxAbPEScene(const UnifiedSandboxSensorsSolver& sim) {
  UnifiedSandboxAbPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "material_simulator_unified_sandbox_ab_scene";
  out.scene->background = fs::Color(0x090e18);

  setupStudioLightingRig(*out.scene, 0.0, 0.12, 0.0, 1.0, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.02, 0.0, 0.65, 16);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.84, 0.30, 0.18, 0.22);

  // Glowing central A/B split divider line on the floor
  fs::MaterialParams dmp{};
  dmp.color = fs::Color(0x38bdf8u);
  dmp.emissive = fs::Color(0x0ea5e9u);
  dmp.emissiveIntensity = 1.15;
  auto divider = fs::make<fs::Mesh>(fs::boxGeometry(0.008, 0.004, 0.72), fs::phong(dmp));
  divider->position.set(0.0, -0.015, 0.0);
  out.scene->add(divider);

  // Overhead active physics emitter head (Press / Cannon / Laser / Blast / Magnet)
  fs::MaterialParams emp{};
  emp.color = fs::Color(0xf97316u);
  emp.emissive = fs::Color(0xea580cu);
  emp.emissiveIntensity = 1.45;
  out.emitter_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.56, 0.036, 0.14), fs::phong(emp));
  out.emitter_mesh->position.set(0.0, 0.34, 0.0);
  out.scene->add(out.emitter_mesh);

  for (const auto& o : sim.objects()) {
    fs::MaterialParams omp{};
    omp.color = fs::Color(o.side_ab == 1 ? 0x3b82f6u : (o.side_ab == 2 ? 0x10b981u : 0x94a3b8u));
    omp.map = metal_tex;
    omp.shininess = 98.0;
    auto mat = fs::phong(omp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(o.sx, o.sy, o.sz), mat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.obj_meshes.push_back(std::move(m));
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 18.0);
  out.camera->position.set(0.0, 0.36, 0.84);
  out.camera->lookAt(0.0, 0.10, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  syncUnifiedSandboxAbPEScene(out, sim);
  return out;
}

void syncUnifiedSandboxAbPEScene(UnifiedSandboxAbPeScene& pe_scene, const UnifiedSandboxSensorsSolver& sim) {
  const auto& objs = sim.objects();
  const std::size_t n = std::min(objs.size(), pe_scene.obj_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& o = objs[i];
    auto& m = pe_scene.obj_meshes[i];
    m->position.set(o.x, o.y, o.z);
    if (m->material) {
      const double hot = std::clamp((o.temp_k - 360.0) / 900.0, 0.0, 1.0);
      const fs::Color base(o.side_ab == 1 ? 0x3b82f6u : (o.side_ab == 2 ? 0x10b981u : 0x94a3b8u));
      if (o.failed) {
        m->material->color = fs::Color(0xef4444u);
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = 1.15;
      } else {
        m->material->color = fs::Color(base).lerp(fs::Color(0xf97316u), std::max(hot, o.damage));
        m->material->emissive = fs::Color(0xff521bu);
        m->material->emissiveIntensity = std::max(hot * 1.45, o.damage * 0.75);
      }
    }
    m->userData["stress_mpa"] = o.stress_mpa;
    m->userData["safety_factor"] = o.safety_factor;
    m->userData["side_ab"] = static_cast<double>(o.side_ab);
  }
  if (pe_scene.emitter_mesh) {
    const double em_y = (sim.emitter() == SandboxEmitterKind::HydraulicPress)
        ? std::max(0.16, 0.34 - sim.lastSummary().sim_time_s * 0.06)
        : 0.34;
    pe_scene.emitter_mesh->position.set(0.0, em_y, 0.0);
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Material Simulator 5.0 3D Scenes (Scenes 51..62 -> 63 total PE 3D scenes!)
// ============================================================================
namespace {
GenericNodeBlockPeScene makeStudioBaseScene(const char* name, double cx, double cy, double cz, double lx, double ly, double lz) {
  GenericNodeBlockPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = name;
  out.scene->background = fs::Color(0x0b1018u);
  setupStudioLightingRig(*out.scene, lx, ly, lz, 0.9, true);
  addEngineeringFloorGrid(*out.scene, 0.0, -0.22, 0.0, 0.65, 14);
  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(cx, cy, cz);
  out.camera->lookAt(lx, ly, lz);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  return out;
}
}  // namespace

// Scene 51: 3D Adaptive Nonlinear FEM 2.0 (Zienkiewicz-Zhu h-Refinement + Hertz Contact)
GenericNodeBlockPeScene buildAdaptiveFemV2PEScene(const AdaptiveFemV2Solver& sim) {
  auto out = makeStudioBaseScene("ms_adaptive_fem_v2_scene", 0.0, 0.34, 0.78, 0.0, 0.04, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.75, 0.40, 0.12, 0.24);
  for (const auto& c : sim.cells()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x3b82f6u);
    mp.shininess = 96.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(c.sx * 0.94, c.sy * 0.94, c.sz * 0.94), mat);
    m->castShadow = true; m->receiveShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncAdaptiveFemV2PEScene(out, sim);
  return out;
}

void syncAdaptiveFemV2PEScene(GenericNodeBlockPeScene& pe_scene, const AdaptiveFemV2Solver& sim) {
  const auto& cells = sim.cells();
  const double peak = std::max(50.0, sim.lastSummary().peak_von_mises_mpa);
  const std::size_t n = std::min(cells.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(c.x + c.dx * 3.0, c.y + c.dy * 3.0, c.z + c.dz * 3.0);
    if (m->material) {
      const double u = std::clamp(c.von_mises_mpa / peak, 0.0, 1.0);
      m->material->color = fs::Color(0x2563ebu).lerp(fs::Color(0xef4444u), u);
      m->material->emissive = fs::Color(c.refine_level > 0 ? 0xf59e0bu : 0x38bdf8u);
      m->material->emissiveIntensity = (c.refine_level > 0 ? 0.35 : 0.08) + u * 0.85;
    }
    m->userData["von_mises_mpa"] = c.von_mises_mpa;
    m->userData["zz_error_pct"] = c.zz_error_pct;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 52: True 3D Miehe Phase-Field Fracture PDE (Crack Branching / Spall / Rebar / Glass Dicing)
GenericNodeBlockPeScene buildPhaseField3DPEScene(const PhaseField3DXfemSolver& sim) {
  auto out = makeStudioBaseScene("ms_phase_field_3d_scene", 0.0, 0.14, 0.36, 0.0, 0.0, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.25, 0.22, 0.18);
  const std::size_t cap = std::min<std::size_t>(sim.voxels().size(), 180);
  for (std::size_t i = 0; i < cap; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 90.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.011, 0.011, 0.014), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncPhaseField3DPEScene(out, sim);
  return out;
}

void syncPhaseField3DPEScene(GenericNodeBlockPeScene& pe_scene, const PhaseField3DXfemSolver& sim) {
  const auto& vox = sim.voxels();
  // Render front z-slice & highest-damage crack core voxels cleanly
  std::size_t mi = 0;
  for (std::size_t i = 0; i < vox.size() && mi < pe_scene.meshes.size(); ++i) {
    if (vox[i].z < -0.008 && vox[i].d < 0.45) continue;
    const auto& v = vox[i];
    auto& m = pe_scene.meshes[mi++];
    m->visible = true;
    m->position.set(v.x + v.ux, v.y + v.uy, v.z);
    if (m->material) {
      m->material->color = fs::Color(0x1e3a8au).lerp(fs::Color(0xf97316u), std::clamp(v.d, 0.0, 1.0));
      m->material->emissive = fs::Color(v.d > 0.55 ? 0xff4500u : 0x0ea5e9u);
      m->material->emissiveIntensity = (v.d > 0.55) ? (0.85 + v.d * 1.1) : 0.12;
    }
    m->userData["damage"] = v.d;
  }
  while (mi < pe_scene.meshes.size()) pe_scene.meshes[mi++]->visible = false;
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 53: Exact Offline Convergence & Replay 3D Visualizer
GenericNodeBlockPeScene buildExactJobReplayPEScene(const ExactJobResult& res, double anim_t) {
  auto out = makeStudioBaseScene("ms_exact_job_replay_scene", 0.0, 0.34, 0.80, 0.0, 0.12, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.75, 0.35, 0.15, 0.22);
  const std::size_t n_bars = std::max<std::size_t>(6, res.convergence_errors_pct.size());
  for (std::size_t i = 0; i < n_bars; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x22c55eu);
    mp.shininess = 92.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.068, 0.20, 0.08), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncExactJobReplayPEScene(out, res, anim_t);
  return out;
}

void syncExactJobReplayPEScene(GenericNodeBlockPeScene& pe_scene, const ExactJobResult& res, double anim_t) {
  const std::size_t n = std::min(res.convergence_errors_pct.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    auto& m = pe_scene.meshes[i];
    const double err = res.convergence_errors_pct[i];
    const double h = std::clamp(0.15 + std::log10(1.0 + err * 8.0) * 0.9, 0.15, 1.8);
    const double pulse = 1.0 + 0.04 * std::sin(anim_t * 3.0 + static_cast<double>(i));
    m->position.set(-0.24 + static_cast<double>(i) * 0.095, -0.12 + 0.10 * h, 0.0);
    m->scale.set(1.0, h * pulse, 1.0);
    if (m->material) {
      const bool met = (err <= res.target_error_pct);
      m->material->color = fs::Color(met ? 0x10b981u : 0xf59e0bu);
      m->material->emissive = fs::Color(met ? 0x059669u : 0xd97706u);
      m->material->emissiveIntensity = met ? 0.95 : 0.45;
    }
    m->userData["rel_error_pct"] = err;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 54: CAD STEP-AP214 / STL / OBJ Conforming Tet Mesher & Face BC Studio
GenericNodeBlockPeScene buildCadStepTetPEScene(const CadStepTetMesher& sim) {
  auto out = makeStudioBaseScene("ms_cad_step_tet_scene", 0.34, 0.26, 0.56, 0.0, 0.0, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.78, 0.50, 0.10, 0.22);
  const std::size_t step_n = std::max<std::size_t>(1, sim.tets().size() / 120);
  for (std::size_t i = 0; i < sim.tets().size() && out.meshes.size() < 120; i += step_n) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 98.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.046, 0.042, 0.046), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncCadStepTetPEScene(out, sim);
  return out;
}

void syncCadStepTetPEScene(GenericNodeBlockPeScene& pe_scene, const CadStepTetMesher& sim) {
  const auto& tets = sim.tets();
  const double peak = std::max(50.0, sim.lastSummary().peak_von_mises_mpa);
  const std::size_t step_n = std::max<std::size_t>(1, tets.size() / std::max<std::size_t>(1, pe_scene.meshes.size()));
  std::size_t mi = 0;
  for (std::size_t i = 0; i < tets.size() && mi < pe_scene.meshes.size(); i += step_n) {
    const auto& t = tets[i];
    auto& m = pe_scene.meshes[mi++];
    m->position.set(t.cx, t.cy - t.disp_mm * 0.0025, t.cz);
    if (m->material) {
      const double u = std::clamp(t.von_mises_mpa / peak, 0.0, 1.0);
      m->material->color = (t.face_tag == 1) ? fs::Color(0x6366f1u)
                         : ((t.face_tag == 2) ? fs::Color(0xf97316u) : fs::Color(0x22c55eu).lerp(fs::Color(0xef4444u), u));
      m->material->emissive = fs::Color(t.face_tag == 2 ? 0xea580cu : 0xef4444u);
      m->material->emissiveIntensity = (t.face_tag == 2 ? 0.9 : u * 0.8);
    }
    m->userData["von_mises_mpa"] = t.von_mises_mpa;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 55: 5-Axis ISO G-Code CNC Billet Removal + Tilting Phantom Tool + Chips/Sparks
GenericNodeBlockPeScene buildCnc5AxisGCodePEScene(const Cnc5AxisGCodeSolver& sim) {
  auto out = makeStudioBaseScene("ms_cnc_5axis_gcode_scene", 0.34, 0.28, 0.48, 0.0, 0.04, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.85, 0.65, 0.05, 0.18);
  for (std::size_t i = 0; i < sim.voxels().size(); ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x94a3b8u);
    mp.shininess = 110.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.021, 0.080, 0.021), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Minimal translucent phantom 5-axis end-mill silhouette (never a bulky machine)
  fs::MaterialParams tmp{};
  tmp.color = fs::Color(0x38bdf8u);
  tmp.emissive = fs::Color(0x0ea5e9u);
  tmp.emissiveIntensity = 1.2;
  tmp.transparent = true;
  tmp.opacity = 0.52;
  out.aux_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.011, 0.011, 0.14, 14), fs::phong(tmp));
  out.scene->add(out.aux_mesh);

  auto pgeo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams pmp{};
  pmp.vertexColors = true;
  auto pmat = fs::pointsMaterial(pmp);
  pmat->size = 6.5;
  pmat->sizeAttenuation = false;
  out.cloud = fs::make<fs::Points>(pgeo, pmat);
  out.scene->add(out.cloud);

  syncCnc5AxisGCodePEScene(out, sim);
  return out;
}

void syncCnc5AxisGCodePEScene(GenericNodeBlockPeScene& pe_scene, const Cnc5AxisGCodeSolver& sim) {
  const auto& vox = sim.voxels();
  const std::size_t n = std::min(vox.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& v = vox[i];
    auto& m = pe_scene.meshes[i];
    const double sy = std::max(0.15, v.height / 0.080);
    m->scale.set(1.0, sy, 1.0);
    m->position.set(v.x, v.height * 0.5 - 0.04, v.z);
    if (m->material) {
      const double hot = std::clamp((v.temp_k - 320.0) / 900.0, 0.0, 1.0);
      m->material->color = fs::Color(0x94a3b8u).lerp(fs::Color(0xf97316u), hot);
      m->material->emissive = fs::Color(0xff5500u);
      m->material->emissiveIntensity = hot * 1.9;
    }
  }
  if (pe_scene.aux_mesh) {
    const auto& s = sim.lastSummary();
    pe_scene.aux_mesh->position.set(s.tool_x, s.tool_y + 0.04, s.tool_z);
    pe_scene.aux_mesh->rotation.set(s.tool_tilt_a_deg * 0.017453, 0.0, s.tool_tilt_b_deg * 0.017453);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& ch : sim.chips()) {
      pos.push_back(static_cast<float>(ch.x));
      pos.push_back(static_cast<float>(ch.y));
      pos.push_back(static_cast<float>(ch.z));
      col.push_back(1.0f);
      col.push_back(ch.is_spark ? 0.92f : 0.45f);
      col.push_back(ch.is_spark ? 0.35f : 0.08f);
    }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 56: 2000-Ton Multilayer Press 3.0 + Acoustic Emission + Shaped Die
GenericNodeBlockPeScene buildPressMultilayerV3PEScene(const PressMultilayerV3Solver& sim) {
  auto out = makeStudioBaseScene("ms_press_multilayer_v3_scene", 0.38, 0.26, 0.56, 0.0, 0.10, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.80, 0.40, 0.22, 0.22);
  const std::uint32_t kCols[7] = {0x64748bu, 0x38bdf8u, 0x1e293bu, 0xd97706u, 0x9ca3afu, 0x34d399u, 0x94a3b8u};
  for (const auto& b : sim.blocks()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(kCols[static_cast<int>(b.mat) % 7]);
    mp.shininess = (b.mat == PressLayerMaterial::TemperedGlass) ? 140.0 : 85.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(b.sx, b.sy, b.sz), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xef4444u);
  pmp.emissive = fs::Color(0x991b1bu);
  pmp.emissiveIntensity = 0.65;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 0.04, 0.28), fs::phong(pmp));
  out.scene->add(out.aux_mesh);

  syncPressMultilayerV3PEScene(out, sim);
  return out;
}

void syncPressMultilayerV3PEScene(GenericNodeBlockPeScene& pe_scene, const PressMultilayerV3Solver& sim) {
  const auto& blks = sim.blocks();
  const std::size_t n = std::min(blks.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& b = blks[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(b.x, b.y, b.z);
    m->scale.set(b.sx / 0.052, b.sy / 0.048, b.sz / 0.052);
    if (m->material) {
      m->material->emissive = fs::Color(b.shattered ? 0xff4500u : 0x38bdf8u);
      m->material->emissiveIntensity = b.shattered ? 1.35 : (b.damage * 0.7);
    }
  }
  if (pe_scene.aux_mesh) {
    pe_scene.aux_mesh->position.set(0.0, sim.lastSummary().platen_y_mm * 0.001 + 0.025, 0.0);
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 57: Working Physical Devices 4.0 (ICE Cylinder / EM Railgun / CRT 4.0 / Mini-Tokamak)
GenericNodeBlockPeScene buildWorkingDevicesV4PEScene(const WorkingDevicesV4Solver& sim) {
  auto out = makeStudioBaseScene("ms_working_devices_v4_scene", 0.42, 0.28, 0.68, 0.0, 0.04, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.84, 0.45, 0.20, 0.20);
  for (const auto& p : sim.parts()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(p.role == 1 ? 0x38bdf8u : (p.role == 2 ? 0xf97316u : 0x64748bu));
    mp.shininess = 100.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(p.sx, p.sy, p.sz), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncWorkingDevicesV4PEScene(out, sim);
  return out;
}

void syncWorkingDevicesV4PEScene(GenericNodeBlockPeScene& pe_scene, const WorkingDevicesV4Solver& sim) {
  const auto& pts = sim.parts();
  const std::size_t n = std::min(pts.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& p = pts[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(p.x, p.y, p.z);
    if (m->material) {
      const double hot = std::clamp((p.temp_k - 400.0) / 2400.0, 0.0, 1.0);
      m->material->color = fs::Color(p.role == 1 ? 0x38bdf8u : 0x64748bu).lerp(fs::Color(0xfbbf24u), hot);
      m->material->emissive = fs::Color(p.role == 2 ? 0xff5500u : 0x38bdf8u);
      m->material->emissiveIntensity = (p.role == 2 ? 0.65 : 0.20) + hot * 1.65;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 58: Progressive Building Collapse + Cam-Clay Soil Piles & Liquefaction
GenericNodeBlockPeScene buildBuildingCollapsePEScene(const BuildingCollapseSoilSolver& sim) {
  auto out = makeStudioBaseScene("ms_building_collapse_scene", 0.62, 0.46, 0.92, 0.0, 0.24, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.45, 0.20, 0.05, 0.42);
  for (const auto& mem : sim.members()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(mem.kind == 2 ? 0x78716cu : 0x22c55eu);
    mp.shininess = 48.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(mem.sx, mem.sy, mem.sz), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncBuildingCollapsePEScene(out, sim);
  return out;
}

void syncBuildingCollapsePEScene(GenericNodeBlockPeScene& pe_scene, const BuildingCollapseSoilSolver& sim) {
  const auto& mems = sim.members();
  const std::size_t n = std::min(mems.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& mem = mems[i];
    auto& m = pe_scene.meshes[i];
    m->visible = !mem.knocked_out;
    m->position.set(mem.x, mem.y, mem.z);
    if (m->material) {
      m->material->color = fs::Color(safetyFactorToHexColor(mem.safety_factor, mem.collapsed));
      m->material->emissive = fs::Color(mem.collapsed ? 0xdc2626u : 0x000000u);
      m->material->emissiveIntensity = mem.collapsed ? 0.95 : 0.0;
    }
    m->userData["safety_factor"] = mem.safety_factor;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 59: Multi-Layer Road Pavement 3.0 + Frost Heave + Moving Heavy Trailer / Tank
GenericNodeBlockPeScene buildRoadPavementV3PEScene(const RoadPavementV3Solver& sim) {
  auto out = makeStudioBaseScene("ms_road_pavement_v3_scene", 0.54, 0.34, 0.78, 0.0, 0.02, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.45, 0.20, 0.05, 0.55);
  const std::uint32_t kCols[5] = {0x334155u, 0x92400eu, 0x22c55eu, 0x78350fu, 0xf59e0bu};
  for (const auto& c : sim.cells()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(kCols[std::clamp(c.layer, 0, 4)]);
    mp.shininess = 45.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(c.sx, c.sy, c.sz), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncRoadPavementV3PEScene(out, sim);
  return out;
}

void syncRoadPavementV3PEScene(GenericNodeBlockPeScene& pe_scene, const RoadPavementV3Solver& sim) {
  const auto& cells = sim.cells();
  const std::size_t n = std::min(cells.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(c.x, c.y, c.z);
    if (m->material && c.layer == 0) {
      m->material->color = fs::Color(0x334155u).lerp(fs::Color(0xef4444u), std::clamp(c.crack_damage, 0.0, 1.0));
      m->material->emissive = fs::Color(0xdc2626u);
      m->material->emissiveIntensity = c.crack_damage * 0.9;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 60: Composite Ballistics 4.0 (ERA + JH-2 Ceramic + NERA + RHA + UHMWPE + 3D Spall/Mott Cloud)
GenericNodeBlockPeScene buildBallisticsV4PEScene(const BallisticsCompositeV4Solver& sim) {
  auto out = makeStudioBaseScene("ms_ballistics_v4_scene", 0.36, 0.24, 0.66, 0.0, 0.04, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.80, 0.55, 0.12, 0.20);
  const std::uint32_t kLCols[8] = {0x475569u, 0x334155u, 0xe2e8f0u, 0x10b981u, 0x65a30du, 0xfacc15u, 0x94a3b8u, 0x9ca3afu};
  for (const auto& ly : sim.layers()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(kLCols[static_cast<int>(ly.mat) % 8]);
    mp.shininess = 95.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    const double th = std::clamp(ly.thickness_mm * 0.00055, 0.014, 0.075);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(th, 0.32, 0.32), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Incoming APFSDS rod / Tandem HEAT jet
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xf97316u);
  pmp.emissive = fs::Color(0xff5500u);
  pmp.emissiveIntensity = 1.8;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.022, 0.022), fs::phong(pmp));
  out.scene->add(out.aux_mesh);

  auto pgeo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams fmp{};
  fmp.vertexColors = true;
  auto fmat = fs::pointsMaterial(fmp);
  fmat->size = 7.0;
  fmat->sizeAttenuation = false;
  out.cloud = fs::make<fs::Points>(pgeo, fmat);
  out.scene->add(out.cloud);

  syncBallisticsV4PEScene(out, sim);
  return out;
}

void syncBallisticsV4PEScene(GenericNodeBlockPeScene& pe_scene, const BallisticsCompositeV4Solver& sim) {
  const auto& lys = sim.layers();
  const std::size_t n = std::min(lys.size(), pe_scene.meshes.size());
  double x_cur = -0.12;
  for (std::size_t i = 0; i < n; ++i) {
    const auto& ly = lys[i];
    auto& m = pe_scene.meshes[i];
    const double th = std::clamp(ly.thickness_mm * 0.00055, 0.014, 0.075);
    m->position.set(x_cur + th * 0.5, 0.04, 0.0);
    m->rotation.set(0.0, 0.0, -sim.config().obliquity_deg * 0.008);
    x_cur += th + 0.014 + ly.bulge_mm * 0.0004;
    if (m->material) {
      m->material->emissive = fs::Color(0xef4444u);
      m->material->emissiveIntensity = ly.damage_01 * 1.4;
    }
  }
  if (pe_scene.aux_mesh) {
    const double px = -0.26 + std::min(0.42, sim.lastSummary().sim_time_ms * 0.25);
    pe_scene.aux_mesh->position.set(px, 0.04, 0.0);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& f : sim.fragments()) {
      pos.push_back(static_cast<float>(f.x));
      pos.push_back(static_cast<float>(f.y + 0.04));
      pos.push_back(static_cast<float>(f.z));
      col.push_back(1.0f);
      col.push_back(f.ricocheted ? 0.85f : 0.35f);
      col.push_back(f.ricocheted ? 0.25f : 0.08f);
    }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 61: Reactive Thermochemistry (NASA CEA DDT / Wagner Oxidation / Epoxy Cure / Li-Ion Pack)
GenericNodeBlockPeScene buildThermoChemCeaPEScene(const ThermoChemCeaSolver& sim) {
  auto out = makeStudioBaseScene("ms_thermochem_cea_scene", 0.36, 0.28, 0.64, 0.0, 0.02, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.75, 0.30, 0.25, 0.24);
  for (const auto& c : sim.cells()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.shininess = 90.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(c.sx, c.sy, c.sz), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncThermoChemCeaPEScene(out, sim);
  return out;
}

void syncThermoChemCeaPEScene(GenericNodeBlockPeScene& pe_scene, const ThermoChemCeaSolver& sim) {
  const auto& cells = sim.cells();
  const std::size_t n = std::min(cells.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(c.x, c.y, c.z);
    if (m->material) {
      const double hot = std::clamp((c.temp_k - 310.0) / 1200.0, 0.0, 1.0);
      m->material->color = fs::Color(0x0ea5e9u).lerp(fs::Color(0xf97316u), std::max(hot, c.progress_01));
      m->material->emissive = fs::Color(c.state == 2 ? 0xff2200u : 0xf59e0bu);
      m->material->emissiveIntensity = hot * 1.85 + (c.state == 2 ? 0.65 : 0.0);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 62: Quantum 4.0 Phonon Dispersion / 10k-Atom MD / HGO Collagen Tissue / Non-Newtonian Droplet
GenericNodeBlockPeScene buildQuantumBioV4PEScene(const QuantumDftPhononBioSolver& sim) {
  auto out = makeStudioBaseScene("ms_quantum_bio_v4_scene", 0.34, 0.28, 0.56, 0.0, 0.02, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.88, 0.25, 0.45, 0.16);
  for (const auto& nd : sim.nodes()) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(nd.kind == 1 ? 0xf59e0bu : (nd.kind == 2 ? 0xec4899u : 0x38bdf8u));
    mp.shininess = 115.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::sphereGeometry(std::max(0.012, nd.sx * 0.62), 12, 10), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncQuantumBioV4PEScene(out, sim);
  return out;
}

void syncQuantumBioV4PEScene(GenericNodeBlockPeScene& pe_scene, const QuantumDftPhononBioSolver& sim) {
  const auto& nds = sim.nodes();
  const std::size_t n = std::min(nds.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nds[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material) {
      m->material->color = fs::Color(nd.kind == 1 ? 0xf59e0bu : (nd.kind == 2 ? 0xec4899u : 0x38bdf8u));
      m->material->emissive = m->material->color;
      m->material->emissiveIntensity = 0.45 + (nd.kind > 0 ? 0.75 : 0.15);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

namespace {
// Forward declarations of shared helpers (defined in same unnamed namespace below)
std::shared_ptr<fs::Group> buildAlphaCardTreeGroup(
    double x, double z, double scale,
    const fs::MaterialPtr& bark_mat,
    const fs::MaterialPtr& leaf_card_mat);
void uploadTubeShellGeometry(fs::BufferGeometry& geo, const TubeShellMeshData& data);

// Tiled 2-lane asphalt approach highway slab with crisp 6 m repeating dashed lane markings along X!
std::shared_ptr<fs::BufferGeometry> buildApproachHighwayGeometry(double len_x, double thick_y, double width_z) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  const double hx = 0.5 * len_x, hy = 0.5 * thick_y, hz = 0.5 * width_z;
  const double u_rep = std::max(1.0, len_x / 6.0);
  auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz,
                     double u0, double v0, double u1, double v1) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
    const float fu[4] = {static_cast<float>(u0), static_cast<float>(u1), static_cast<float>(u1), static_cast<float>(u0)};
    const float fv[4] = {static_cast<float>(v0), static_cast<float>(v0), static_cast<float>(v1), static_cast<float>(v1)};
    for (int i = 0; i < 4; ++i) {
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
      nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
      uvs.push_back(fu[i]); uvs.push_back(fv[i]);
    }
    idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
    idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
  };
  addFace({{{-hx,  hy,  hz}, { hx,  hy,  hz}, { hx,  hy, -hz}, {-hx,  hy, -hz}}}, 0.0,  1.0, 0.0, 0.0, 0.0, u_rep, 1.0);
  addFace({{{-hx, -hy, -hz}, { hx, -hy, -hz}, { hx, -hy,  hz}, {-hx, -hy,  hz}}}, 0.0, -1.0, 0.0, 0.02, 0.02, 0.06, 0.06);
  addFace({{{-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}}}, 0.0,  0.0, 1.0, 0.02, 0.02, 0.06, 0.06);
  addFace({{{ hx, -hy, -hz}, {-hx, -hy, -hz}, {-hx,  hy, -hz}, { hx,  hy, -hz}}}, 0.0,  0.0,-1.0, 0.02, 0.02, 0.06, 0.06);
  addFace({{{ hx, -hy,  hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, { hx,  hy,  hz}}}, 1.0,  0.0, 0.0, 0.02, 0.02, 0.06, 0.06);
  addFace({{{-hx, -hy, -hz}, {-hx, -hy,  hz}, {-hx,  hy,  hz}, {-hx,  hy, -hz}}},-1.0,  0.0, 0.0, 0.02, 0.02, 0.06, 0.06);
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Unit-length (Z in [-0.5, +0.5]) Profiled Structural Steel I-Beam Geometry (top flange + bottom flange + recessed web!)
std::shared_ptr<fs::BufferGeometry> buildBridgeIBeamGeometry(double w, double h) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  auto addBox = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
    auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz) {
      const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
      const float fu[4] = {0.0f, 1.0f, 1.0f, 0.0f};
      const float fv[4] = {0.0f, 0.0f, 1.0f, 1.0f};
      for (int i = 0; i < 4; ++i) {
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
        nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
        uvs.push_back(fu[i]); uvs.push_back(fv[i]);
      }
      idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
      idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
    };
    addFace({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, 0.0, 0.0, 1.0);
    addFace({{{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}}, 0.0, 0.0, -1.0);
    addFace({{{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}}, 1.0, 0.0, 0.0);
    addFace({{{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}}, -1.0, 0.0, 0.0);
    addFace({{{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}}, 0.0, 1.0, 0.0);
    addFace({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, 0.0, -1.0, 0.0);
  };
  const double hx = 0.5 * w, hy = 0.5 * h;
  const double ft = 0.22 * h;
  const double wt = 0.34 * w;
  addBox(-hx,  hy - ft, -0.5,  hx,  hy,      0.5);  // Top flange
  addBox(-hx, -hy,      -0.5,  hx, -hy + ft, 0.5);  // Bottom flange
  addBox(-0.5 * wt, -hy + ft, -0.5, 0.5 * wt, hy - ft, 0.5);  // Recessed structural web
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Unit-length (Z in [-0.5, +0.5]) Cylindrical Multi-Strand Bridge Cable / Hanger Geometry!
std::shared_ptr<fs::BufferGeometry> buildBridgeCableZGeometry(double radius, int segs = 10) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  for (int i = 0; i <= segs; ++i) {
    const double u = static_cast<double>(i) / static_cast<double>(segs);
    const double a = u * 6.283185307179586;
    const double ca = std::cos(a), sa = std::sin(a);
    pos.push_back(static_cast<float>(radius * ca)); pos.push_back(static_cast<float>(radius * sa)); pos.push_back(-0.5f);
    nrm.push_back(static_cast<float>(ca)); nrm.push_back(static_cast<float>(sa)); nrm.push_back(0.0f);
    uvs.push_back(static_cast<float>(u)); uvs.push_back(0.0f);
    pos.push_back(static_cast<float>(radius * ca)); pos.push_back(static_cast<float>(radius * sa)); pos.push_back(0.5f);
    nrm.push_back(static_cast<float>(ca)); nrm.push_back(static_cast<float>(sa)); nrm.push_back(0.0f);
    uvs.push_back(static_cast<float>(u)); uvs.push_back(1.0f);
  }
  for (int i = 0; i < segs; ++i) {
    const std::uint32_t b = static_cast<std::uint32_t>(i * 2);
    idx.push_back(b + 0); idx.push_back(b + 2); idx.push_back(b + 3);
    idx.push_back(b + 0); idx.push_back(b + 3); idx.push_back(b + 1);
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Unit-length (X in [-0.5, +0.5]) Paved 2-Lane Bridge Roadway Deck Segment + Concrete Sidewalks & Steel Guardrails!
std::shared_ptr<fs::BufferGeometry> buildBridgeRoadwaySegmentGeometry(double deck_w) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  auto addBoxUv = [&](double x0, double y0, double z0, double x1, double y1, double z1, bool top_road) {
    auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz,
                       double u0, double v0, double u1, double v1) {
      const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
      const float fu[4] = {static_cast<float>(u0), static_cast<float>(u1), static_cast<float>(u1), static_cast<float>(u0)};
      const float fv[4] = {static_cast<float>(v0), static_cast<float>(v0), static_cast<float>(v1), static_cast<float>(v1)};
      for (int i = 0; i < 4; ++i) {
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
        nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
        uvs.push_back(fu[i]); uvs.push_back(fv[i]);
      }
      idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
      idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
    };
    const double su0 = top_road ? 0.0 : 0.02, su1 = top_road ? 1.0 : 0.06;
    const double sv0 = top_road ? 0.0 : 0.02, sv1 = top_road ? 1.0 : 0.06;
    addFace({{{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}}, 0.0, 1.0, 0.0, su0, sv0, su1, sv1);
    addFace({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, 0.0, -1.0, 0.0, 0.02, 0.02, 0.06, 0.06);
    addFace({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, 0.0, 0.0, 1.0, 0.02, 0.02, 0.06, 0.06);
    addFace({{{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}}, 0.0, 0.0, -1.0, 0.02, 0.02, 0.06, 0.06);
    addFace({{{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}}, 1.0, 0.0, 0.0, 0.02, 0.02, 0.06, 0.06);
    addFace({{{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}}, -1.0, 0.0, 0.0, 0.02, 0.02, 0.06, 0.06);
  };
  const double hz = 0.5 * deck_w;
  // Main reinforced concrete + asphalt deck slab (top at y = +0.16, underside at y = -0.34)
  addBoxUv(-0.5, -0.34, -hz, 0.5, 0.16, hz, true);
  // Side raised concrete curb parapets + steel W-beam crash barriers
  for (double sz : {-1.0, 1.0}) {
    const double zc = sz * (hz - 0.16);
    addBoxUv(-0.5, 0.16, zc - 0.16, 0.5, 0.42, zc + 0.16, false);
    addBoxUv(-0.5, 0.72, zc - 0.08, 0.5, 0.94, zc + 0.08, false);
    for (double px : {-0.34, 0.0, 0.34}) {
      addBoxUv(px - 0.03, 0.40, zc - 0.06, px + 0.03, 1.02, zc + 0.06, false);
    }
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Shared Exact Alpine River Gorge Heightfield (so terrain cliffs & riverbank trees align to 0.00 m!)
double riverGorgeHeightAt(double x, double z, double halfL, double water_y, double floor_y) {
  const double bend = 16.0 * std::sin(z * 0.011) * std::clamp((std::abs(z) - 24.0) / 90.0, 0.0, 1.0);
  const double dx = std::abs(x - bend);
  const double bank_edge = halfL - 1.5;
  double h = floor_y;
  if (dx > bank_edge - 9.0) {
    const double t = std::clamp((dx - (bank_edge - 9.0)) / 10.5, 0.0, 1.0);
    const double st = t * t * (3.0 - 2.0 * t);
    h = floor_y + (0.0 - floor_y) * st;
  }
  const double road_clear = std::clamp((std::abs(z) - 5.8) / 8.5, 0.0, 1.0);
  if (dx > bank_edge) {
    const double cliff_rise = std::clamp((dx - bank_edge) / 68.0, 0.0, 1.0);
    const double ridge = 24.0 * std::pow(cliff_rise, 1.25) * road_clear;
    const double crag = (3.4 * std::sin(x * 0.055 + z * 0.042) + 2.2 * std::cos(x * 0.11 - z * 0.085) +
                         1.2 * std::sin(x * 0.23 + z * 0.19)) * road_clear;
    h += ridge + crag;
  }
  if (z < -68.0) {
    const double far_t = std::clamp((-z - 68.0) / 110.0, 0.0, 1.0);
    const double valley_notch = std::clamp((dx - 12.0) / 28.0, 0.22, 1.0);
    const double peak = (52.0 * far_t * far_t) * valley_notch *
                        (0.65 + 0.35 * std::sin(x * 0.032 + 0.7) * std::cos(z * 0.025));
    h = std::max(h, water_y + peak - 1.5);
  }
  return h;
}

// Sculpted 3D Alpine River Gorge Cliffs, Riverbed & Distant Mountain Skyline with Slope-Driven Biome Vertex Colors!
std::shared_ptr<fs::BufferGeometry> buildRiverGorgeTerrainGeometry(double halfL, double water_y, double floor_y) {
  std::vector<float> pos, nrm, uvs, cols;
  std::vector<std::uint32_t> idx;
  constexpr int kNx = 58;
  constexpr int kNz = 44;
  const double xMax = std::max(180.0, halfL * 5.2);
  const double zMax = std::max(190.0, halfL * 5.6);

  for (int iz = 0; iz <= kNz; ++iz) {
    const double vz = static_cast<double>(iz) / static_cast<double>(kNz);
    const double z = -zMax + vz * (2.0 * zMax);
    for (int ix = 0; ix <= kNx; ++ix) {
      const double ux = static_cast<double>(ix) / static_cast<double>(kNx);
      const double sx = (ux * 2.0 - 1.0);
      const double x = xMax * (0.42 * sx + 0.58 * sx * sx * sx);
      const double y = riverGorgeHeightAt(x, z, halfL, water_y, floor_y);
      const double hx_p = riverGorgeHeightAt(x + 1.5, z, halfL, water_y, floor_y);
      const double hx_m = riverGorgeHeightAt(x - 1.5, z, halfL, water_y, floor_y);
      const double hz_p = riverGorgeHeightAt(x, z + 1.5, halfL, water_y, floor_y);
      const double hz_m = riverGorgeHeightAt(x, z - 1.5, halfL, water_y, floor_y);
      double nx = -(hx_p - hx_m) / 3.0, ny = 1.0, nz = -(hz_p - hz_m) / 3.0;
      const double nl = std::max(1e-6, std::sqrt(nx * nx + ny * ny + nz * nz));
      nx /= nl; ny /= nl; nz /= nl;

      // Slope & elevation driven alpine biome coloring (wet riverbed -> shore granite -> cliff crags -> pine meadow -> peaks!)
      const double var = 0.5 + 0.5 * std::sin(x * 0.09 + z * 0.07) * std::cos(x * 0.04 - z * 0.06);
      double cr = 0.54, cg = 0.52, cb = 0.48;  // Warm weathered alpine granite rock
      const double meadow_w = std::clamp((ny - 0.80) / 0.16, 0.0, 1.0) * std::clamp((y - water_y - 2.2) / 3.5, 0.0, 1.0);
      // Muted European alpine pine-moss meadow (desaturated natural olive-sage!)
      const double mr = 0.30 + 0.07 * var, mg = 0.39 + 0.07 * var, mb = 0.24 + 0.04 * var;
      cr = cr * (1.0 - meadow_w) + mr * meadow_w;
      cg = cg * (1.0 - meadow_w) + mg * meadow_w;
      cb = cb * (1.0 - meadow_w) + mb * meadow_w;
      // Wet darkened shoreline rocks & submerged riverbed slate
      const double wet_w = std::clamp(1.0 - (y - (water_y - 0.5)) / 2.4, 0.0, 1.0);
      cr = cr * (1.0 - wet_w * 0.45) + 0.16 * (wet_w * 0.45);
      cg = cg * (1.0 - wet_w * 0.45) + 0.19 * (wet_w * 0.45);
      cb = cb * (1.0 - wet_w * 0.45) + 0.18 * (wet_w * 0.45);
      // Cool sunlit alpine limestone on high distant mountain peaks (y > 22 m)
      const double peak_w = std::clamp((y - 22.0) / 26.0, 0.0, 1.0);
      cr = cr * (1.0 - peak_w * 0.65) + 0.66 * (peak_w * 0.65);
      cg = cg * (1.0 - peak_w * 0.65) + 0.69 * (peak_w * 0.65);
      cb = cb * (1.0 - peak_w * 0.65) + 0.72 * (peak_w * 0.65);

      pos.push_back(static_cast<float>(x)); pos.push_back(static_cast<float>(y)); pos.push_back(static_cast<float>(z));
      nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
      uvs.push_back(static_cast<float>(x * 0.032)); uvs.push_back(static_cast<float>(z * 0.032 + y * 0.024));
      cols.push_back(static_cast<float>(cr)); cols.push_back(static_cast<float>(cg)); cols.push_back(static_cast<float>(cb));
    }
  }
  for (int iz = 0; iz < kNz; ++iz) {
    for (int ix = 0; ix < kNx; ++ix) {
      const std::uint32_t a = static_cast<std::uint32_t>(iz * (kNx + 1) + ix);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNx + 1);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(c); idx.push_back(b);
      idx.push_back(b); idx.push_back(c); idx.push_back(d);
    }
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setAttribute("color", fs::attr(std::move(cols), 3));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Detailed 1:1 Metric 3D Bridge Convoy Vehicles (65t Tracked MBT, 80t Articulated Semi-Truck, 240t Heavy Freight Train!)
std::shared_ptr<fs::Group> buildDetailedBridgeVehicleGroup(int vehicle_kind, int unit_index) {
  auto grp = fs::make<fs::Group>();
  auto gloss_pbr = createArchitecturalPbrPatch(0.0, 0.14, 0.08, 0.84, 0.0);
  auto metal_pbr = createMetallicIblBumpPatch(0.72, 0.34, 0.20);

  fs::MaterialParams tire_p{};
  tire_p.color = fs::Color(0x1c2026u);
  tire_p.shininess = 16.0;
  auto tire_mat = fs::phong(tire_p);

  fs::MaterialParams glass_p{};
  glass_p.color = fs::Color(0x142230u);
  glass_p.specular = fs::Color(0xe6f2ffu);
  glass_p.shininess = 220.0;
  auto glass_mat = fs::phong(glass_p);
  glass_mat->patch = gloss_pbr;

  fs::MaterialParams hl_p{};
  hl_p.color = fs::Color(0xfffbebu);
  hl_p.emissive = fs::Color(0xfef08au);
  hl_p.emissiveIntensity = 1.8;
  auto hl_mat = fs::phong(hl_p);

  if (vehicle_kind == 0) {
    // 65t Tracked Main Battle Tank (Leopard 2A6 / M1A2 1:1 metric proportions: 6.4 m hull, 3.5 m wide!)
    fs::MaterialParams arm_p{};
    arm_p.color = fs::Color(unit_index == 0 ? 0x556248u : 0x4b5842u);
    arm_p.map = proceduralBrushedMetalTexture();
    arm_p.shininess = 42.0;
    auto arm_mat = fs::phong(arm_p);
    arm_mat->patch = metal_pbr;

    auto hull = fs::make<fs::Mesh>(fs::boxGeometry(6.2, 1.05, 3.35), arm_mat);
    hull->position.set(0.0, 0.72, 0.0);
    hull->castShadow = true; hull->receiveShadow = true;
    grp->add(hull);

    // Armored side skirts & heavy steel tracks
    for (double sz : {-1.45, 1.45}) {
      auto trk = fs::make<fs::Mesh>(fs::boxGeometry(6.0, 0.78, 0.62), tire_mat);
      trk->position.set(0.0, 0.39, sz);
      trk->castShadow = true;
      grp->add(trk);
      auto skirt = fs::make<fs::Mesh>(fs::boxGeometry(6.1, 0.42, 0.14), arm_mat);
      skirt->position.set(0.0, 0.78, sz + (sz > 0 ? 0.28 : -0.28));
      grp->add(skirt);
    }
    // Wedge composite turret + bustle rack + 120mm L/55 smoothbore main gun barrel!
    auto turret = fs::make<fs::Mesh>(fs::boxGeometry(3.4, 0.82, 2.55), arm_mat);
    turret->position.set(-0.25, 1.62, 0.0);
    turret->castShadow = true;
    grp->add(turret);
    auto cupola = fs::make<fs::Mesh>(fs::cylinderGeometry(0.38, 0.42, 0.28, 10), arm_mat);
    cupola->position.set(-0.85, 2.15, 0.55);
    grp->add(cupola);
    auto gun = fs::make<fs::Mesh>(fs::cylinderGeometry(0.11, 0.14, 5.2, 10), arm_mat);
    gun->rotation.z = 1.5707963267948966;
    gun->position.set(3.4, 1.68, 0.0);
    gun->castShadow = true;
    grp->add(gun);
    auto evac = fs::make<fs::Mesh>(fs::cylinderGeometry(0.18, 0.18, 0.72, 10), arm_mat);
    evac->rotation.z = 1.5707963267948966;
    evac->position.set(2.9, 1.68, 0.0);
    grp->add(evac);
    for (double sz : {-1.15, 1.15}) {
      auto hl = fs::make<fs::Mesh>(fs::boxGeometry(0.12, 0.18, 0.24), hl_mat);
      hl->position.set(3.12, 0.95, sz);
      grp->add(hl);
    }
  } else if (vehicle_kind == 1) {
    // 80t Articulated Heavy Semi-Truck (unit 0 = Tractor Cab, unit 1+ = Loaded Steel Flatbed Trailer!)
    if (unit_index == 0) {
      fs::MaterialParams cab_p{};
      cab_p.color = fs::Color(0xb92b27u);
      cab_p.specular = fs::Color(0xffffffu);
      cab_p.shininess = 140.0;
      auto cab_mat = fs::phong(cab_p);
      cab_mat->patch = gloss_pbr;

      auto chassis = fs::make<fs::Mesh>(fs::boxGeometry(6.0, 0.52, 2.35), tire_mat);
      chassis->position.set(0.0, 0.72, 0.0);
      grp->add(chassis);
      auto cab = fs::make<fs::Mesh>(fs::boxGeometry(2.7, 2.45, 2.52), cab_mat);
      cab->position.set(1.55, 2.05, 0.0);
      cab->castShadow = true;
      grp->add(cab);
      auto wind = fs::make<fs::Mesh>(fs::boxGeometry(0.12, 0.95, 2.28), glass_mat);
      wind->position.set(2.90, 2.45, 0.0);
      grp->add(wind);
      for (double sz : {-0.95, 0.95}) {
        auto hl = fs::make<fs::Mesh>(fs::boxGeometry(0.10, 0.22, 0.36), hl_mat);
        hl->position.set(2.92, 1.18, sz);
        grp->add(hl);
      }
    } else {
      fs::MaterialParams tr_p{};
      tr_p.color = fs::Color(0x334155u);
      tr_p.shininess = 55.0;
      auto tr_mat = fs::phong(tr_p);
      tr_mat->patch = metal_pbr;
      auto bed = fs::make<fs::Mesh>(fs::boxGeometry(6.6, 0.42, 2.58), tr_mat);
      bed->position.set(0.0, 1.05, 0.0);
      bed->castShadow = true;
      grp->add(bed);
      // Heavy industrial steel container / bridge girder cargo load!
      fs::MaterialParams cg_p{};
      cg_p.color = fs::Color(0x28547eu);
      cg_p.map = proceduralBrushedMetalTexture();
      cg_p.shininess = 48.0;
      auto cargo = fs::make<fs::Mesh>(fs::boxGeometry(5.8, 2.15, 2.42), fs::phong(cg_p));
      cargo->position.set(0.0, 2.32, 0.0);
      cargo->castShadow = true;
      grp->add(cargo);
    }
    auto wgeo = fs::cylinderGeometry(0.52, 0.52, 0.36, 12);
    for (double wx : {-2.1, -0.7, 1.9}) {
      for (double wz : {-1.18, 1.18}) {
        auto wh = fs::make<fs::Mesh>(wgeo, tire_mat);
        wh->rotation.x = 1.5707963267948966;
        wh->position.set(wx, 0.52, wz);
        grp->add(wh);
      }
    }
  } else {
    // 240t 4-Car Heavy Freight Train (unit 0 = Diesel Locomotive, units 1..3 = Heavy Industrial Railcars!)
    fs::MaterialParams body_p{};
    body_p.color = fs::Color(unit_index == 0 ? 0x1e4a7au : (unit_index % 2 == 1 ? 0x8f3a2bu : 0x525d6au));
    body_p.map = proceduralBrushedMetalTexture();
    body_p.shininess = 75.0;
    auto body_mat = fs::phong(body_p);
    body_mat->patch = (unit_index == 0) ? gloss_pbr : metal_pbr;

    auto frame = fs::make<fs::Mesh>(fs::boxGeometry(6.7, 0.45, 2.95), tire_mat);
    frame->position.set(0.0, 0.78, 0.0);
    grp->add(frame);
    auto body = fs::make<fs::Mesh>(fs::boxGeometry(6.5, unit_index == 0 ? 2.75 : 2.45, 2.88), body_mat);
    body->position.set(0.0, unit_index == 0 ? 2.35 : 2.18, 0.0);
    body->castShadow = true;
    grp->add(body);
    if (unit_index == 0) {
      auto stripe = fs::make<fs::Mesh>(fs::boxGeometry(6.56, 0.34, 2.92), hl_mat);
      stripe->position.set(0.0, 1.55, 0.0);
      grp->add(stripe);
      auto wind = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 0.88, 2.45), glass_mat);
      wind->position.set(3.26, 2.85, 0.0);
      grp->add(wind);
    }
    auto wgeo = fs::cylinderGeometry(0.46, 0.46, 0.26, 10);
    for (double wx : {-2.4, -1.4, 1.4, 2.4}) {
      for (double wz : {-0.95, 0.95}) {
        auto wh = fs::make<fs::Mesh>(wgeo, tire_mat);
        wh->rotation.x = 1.5707963267948966;
        wh->position.set(wx, 0.46, wz);
        grp->add(wh);
      }
    }
  }
  return grp;
}

// Detailed 1:1 Metric 24 m Steel River Cargo Barge (cargo hold, wheelhouse, radar mast & nav lights!)
std::shared_ptr<fs::Group> buildRiverCargoBargeGroup() {
  auto grp = fs::make<fs::Group>();
  fs::MaterialParams hull_p{};
  hull_p.color = fs::Color(0x28323cu);
  hull_p.map = proceduralBrushedMetalTexture();
  hull_p.shininess = 48.0;
  auto hull_mat = fs::phong(hull_p);
  fs::MaterialParams red_p{};
  red_p.color = fs::Color(0x8e2c24u);
  red_p.shininess = 32.0;
  auto red_mat = fs::phong(red_p);
  fs::MaterialParams cab_p{};
  cab_p.color = fs::Color(0xe6e8ecu);
  cab_p.shininess = 68.0;
  auto cab_mat = fs::phong(cab_p);
  fs::MaterialParams gravel_p{};
  gravel_p.color = fs::Color(0x7c786eu);
  gravel_p.map = proceduralConcreteMasonryTexture();
  auto gravel_mat = fs::phong(gravel_p);
  fs::MaterialParams glass_p{};
  glass_p.color = fs::Color(0x162838u);
  glass_p.shininess = 180.0;
  auto glass_mat = fs::phong(glass_p);

  auto lower = fs::make<fs::Mesh>(fs::boxGeometry(6.4, 1.6, 22.0), red_mat);
  lower->position.set(0.0, 0.2, 0.0);
  grp->add(lower);
  auto upper = fs::make<fs::Mesh>(fs::boxGeometry(6.6, 1.5, 22.4), hull_mat);
  upper->position.set(0.0, 1.6, 0.0);
  upper->castShadow = true;
  grp->add(upper);
  // Crushed-stone aggregate cargo heaped inside the steel barge hold
  auto cargo = fs::make<fs::Mesh>(fs::boxGeometry(5.2, 1.4, 13.5), gravel_mat);
  cargo->position.set(0.0, 2.55, 2.4);
  cargo->castShadow = true;
  grp->add(cargo);
  // White steel rear wheelhouse cabin + bridge windows + radar mast + port/starboard nav beacons
  auto cabin = fs::make<fs::Mesh>(fs::boxGeometry(4.6, 3.2, 4.2), cab_mat);
  cabin->position.set(0.0, 3.8, -7.8);
  cabin->castShadow = true;
  grp->add(cabin);
  auto wind = fs::make<fs::Mesh>(fs::boxGeometry(4.72, 0.95, 2.8), glass_mat);
  wind->position.set(0.0, 4.45, -7.1);
  grp->add(wind);
  auto mast = fs::make<fs::Mesh>(fs::cylinderGeometry(0.10, 0.14, 4.0, 8), cab_mat);
  mast->position.set(0.0, 6.8, -7.8);
  grp->add(mast);
  for (int side : {-1, 1}) {
    fs::MaterialParams np{};
    np.color = fs::Color(side < 0 ? 0xff3b30u : 0x34d399u);
    np.emissive = np.color;
    np.emissiveIntensity = 2.0;
    auto nav = fs::make<fs::Mesh>(fs::sphereGeometry(0.24, 8, 6), fs::phong(np));
    nav->position.set(side * 2.45, 5.2, -7.4);
    grp->add(nav);
  }
  return grp;
}

// Compute realistic painted civil-engineering material base color for each BridgeArchType x BridgeMaterialKind!
std::uint32_t bridgeBaseMaterialColor(BridgeArchType bt, BridgeMaterialKind mk, BridgeMemberRole role) {
  if (role == BridgeMemberRole::TensionCable || role == BridgeMemberRole::HangerStay) {
    return (bt == BridgeArchType::SuspensionCatenary) ? 0xc0523au : 0xd2d9e2u;
  }
  if (role == BridgeMemberRole::PylonPier) {
    if (bt == BridgeArchType::SuspensionCatenary) return 0xb43e2bu;  // Golden Gate International Orange!
    if (mk == BridgeMaterialKind::StoneMasonry) return 0x9c9588u;
    return 0xc6c2b8u;  // Architectural cast reinforced concrete river piers & cable-stayed pylons!
  }
  switch (mk) {
    case BridgeMaterialKind::StructuralSteel:
      if (bt == BridgeArchType::SuspensionCatenary || bt == BridgeArchType::CantileverTruss) return 0xb43e2bu;
      return (role == BridgeMemberRole::ArchRib || role == BridgeMemberRole::TopChord) ? 0x526374u : 0x627282u;
    case BridgeMaterialKind::ReinforcedConcrete: return 0xbeb9b0u;
    case BridgeMaterialKind::GlulamTimber:       return 0xb47b46u;
    case BridgeMaterialKind::StoneMasonry:       return 0xa0988au;
    case BridgeMaterialKind::CastIron:           return 0x424a54u;
    case BridgeMaterialKind::CfrpComposite:      return 0x303842u;
  }
  return 0x627282u;
}
}  // namespace

// Scene 63: Multi-Type 3D Bridge 3.0 — True 1:1 Metric Alpine River-Gorge Photorealistic Structural Lab!
BridgeMechanicsPeScene buildBridgeMechanics3DPEScene(const BridgeMechanics3DSolver& sim) {
  BridgeMechanicsPeScene out{};
  const auto& cfg = sim.config();
  const double span = std::max(24.0, cfg.span_m);
  const double halfL = 0.5 * span;
  const double water_y = (cfg.type == BridgeArchType::FloatingPontoon) ? -0.35 : -5.5;
  const double floor_y = -11.5;

  // 1. Dedicated 1:1 Metric Outdoor Alpine River-Gorge Rig (synchronized golden-hour sun + PE 0.2 GI + 2048px PCF!)
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_bridges_3d_alpine_gorge_scene";
  out.scene->background = fs::Color(0xc8daecu);
  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.35, 920.0);
  out.camera->position.set(halfL * 0.85, 9.5, span * 0.88);
  out.camera->lookAt(0.0, 2.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  auto hemi = fs::hemisphereLight(fs::Color(0xaed4fcu), fs::Color(0x525c48u), 0.72);
  out.scene->add(hemi);

  // Synchronized Golden-Hour Key Sun (+X, +Y, +Z matching PE 0.2 GI sunDir (0.49, 0.73, 0.48)!)
  auto sun = fs::directionalLight(fs::Color(0xffebc8u), 1.62);
  sun->position.set(span * 1.25, span * 1.38, span * 1.18);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(0.0, 1.5, 0.0);
  out.scene->add(sun->target);
  sun->castShadow = true;
  sun->shadow.mapSize.set(2048, 2048);
  sun->shadow.bias = -0.0005;
  sun->shadow.normalBias = 0.08;
  const double sh_r = std::max(38.0, halfL * 1.65);
  sun->shadow.camera = fs::orthographicCamera(-sh_r, sh_r, sh_r * 0.85, -sh_r * 0.85, 2.0, span * 5.2);
  out.scene->add(sun);

  auto rim = fs::directionalLight(fs::Color(0x7eb8f4u), 0.42);
  rim->position.set(-span * 1.1, span * 0.65, -span * 0.9);
  rim->target = sun->target;
  out.scene->add(rim);

  // Procedural Atmospheric Rayleigh Daylight Cloud Sky Dome (R = 460 m, fog-exempt!)
  fs::MaterialParams sky_p{};
  sky_p.color = fs::Color(0xffffffu);
  sky_p.map = proceduralDaylightCloudSkyTexture();
  sky_p.side = fs::Side::Double;
  sky_p.depthWrite = false;
  sky_p.fog = false;
  auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(460.0, 32, 18), fs::basic(sky_p));
  sky_dome->position.set(0.0, 12.0, 0.0);
  out.scene->add(sky_dome);

  // 2. Sculpted 3D Rocky Canyon Cliffs, Riverbed & Distant Alpine Mountain Ridge Skyline (slope-blended biomes!)
  auto cliff_pbr = createArchitecturalPbrPatch(0.32, 0.90, 0.22, 0.04, 0.0);
  fs::MaterialParams cliff_mp{};
  cliff_mp.color = fs::Color(0xffffffu);
  cliff_mp.vertexColors = true;
  cliff_mp.map = proceduralCanyonCliffRockTexture();
  cliff_mp.shininess = 6.0;
  auto cliff_mat = fs::phong(cliff_mp);
  cliff_mat->patch = cliff_pbr;
  auto gorge_mesh = fs::make<fs::Mesh>(buildRiverGorgeTerrainGeometry(halfL, water_y, floor_y), cliff_mat);
  gorge_mesh->receiveShadow = true;
  out.scene->add(gorge_mesh);

  // 3. Massive Reinforced-Concrete Bridge Abutments, Sloped Wing Walls & 160m Paved Approach Highways!
  auto conc_pbr = createArchitecturalPbrPatch(0.45, 0.84, 0.42, 0.08, 0.0);
  auto conc_tex = proceduralConcreteMasonryTexture();
  fs::MaterialParams abut_mp{};
  abut_mp.color = fs::Color(0xb8b5acu);
  abut_mp.map = conc_tex;
  abut_mp.shininess = 18.0;
  auto abut_mat = fs::phong(abut_mp);
  abut_mat->patch = conc_pbr;

  auto road_tex = proceduralBridgeRoadwayDeckTexture();
  fs::MaterialParams app_mp{};
  app_mp.color = fs::Color(0xffffffu);
  app_mp.map = road_tex;
  app_mp.shininess = 14.0;
  auto app_mat = fs::phong(app_mp);
  app_mat->patch = createArchitecturalPbrPatch(0.32, 0.86, 0.16, 0.14, 0.0);

  for (int side : {-1, 1}) {
    const double sx = static_cast<double>(side);
    // Main concrete abutment pier wall & bearing seat
    auto abut = fs::make<fs::Mesh>(fs::boxGeometry(5.8, 12.2, 8.8), abut_mat);
    abut->position.set(sx * (halfL + 2.8), -6.2, 0.0);
    abut->castShadow = true; abut->receiveShadow = true;
    out.scene->add(abut);
    // Concrete wing retaining walls flanking approach road
    for (double wz : {-4.1, 4.1}) {
      auto wing = fs::make<fs::Mesh>(fs::boxGeometry(12.0, 5.2, 0.9), abut_mat);
      wing->position.set(sx * (halfL + 8.5), -2.4, wz);
      wing->castShadow = true; wing->receiveShadow = true;
      out.scene->add(wing);
    }
    // Continuous 160 m paved 2-lane approach highway extending cleanly over both cliffs with tiled lane markings!
    auto app_road = fs::make<fs::Mesh>(buildApproachHighwayGeometry(160.0, 0.50, 6.6), app_mat);
    app_road->position.set(sx * (halfL + 80.0), -0.09, 0.0);
    app_road->receiveShadow = true;
    out.scene->add(app_road);
    // Steel approach highway guardrails
    for (double gz : {-3.15, 3.15}) {
      auto gr = fs::make<fs::Mesh>(fs::boxGeometry(48.0, 0.34, 0.16), abut_mat);
      gr->position.set(sx * (halfL + 24.0), 0.72, gz);
      out.scene->add(gr);
    }
    // Suspension Bridge Massive Concrete Bedrock Cable Anchorage Monoliths (Verankerungsbloecke!)
    if (cfg.type == BridgeArchType::SuspensionCatenary) {
      for (double az : {-3.2, 3.2}) {
        auto anc = fs::make<fs::Mesh>(fs::boxGeometry(4.8, 3.4, 2.4), abut_mat);
        anc->position.set(sx * (halfL + 4.4), -0.6, az);
        anc->castShadow = true; anc->receiveShadow = true;
        out.scene->add(anc);
      }
    }
  }

  // 3b. Heavy Concrete Waterline River-Pier Cutwater Caissons (Strompfeiler) & Red Aviation Pylon Beacons!
  {
    std::vector<double> pier_xs;
    for (const auto& nd : sim.nodes()) {
      if (!nd.is_pier_base) continue;
      bool dup = false;
      for (double px : pier_xs) if (std::abs(px - nd.x0) < 1.5) dup = true;
      if (!dup) pier_xs.push_back(nd.x0);
    }
    for (double px : pier_xs) {
      // Submerged + waterline concrete caisson footing splitting the river current!
      auto cais = fs::make<fs::Mesh>(fs::boxGeometry(3.6, 8.2, 9.8), abut_mat);
      cais->position.set(px, water_y - 2.6, 0.0);
      cais->castShadow = true; cais->receiveShadow = true;
      out.scene->add(cais);
      // Pointed upstream & downstream ice-breaker cutwater prows
      for (double cz : {-5.2, 5.2}) {
        auto prow = fs::make<fs::Mesh>(fs::cylinderGeometry(1.75, 2.05, 8.0, 4), abut_mat);
        prow->rotation.y = 0.785398;
        prow->position.set(px, water_y - 2.6, cz);
        prow->castShadow = true;
        out.scene->add(prow);
      }
    }
    // Red Aviation Obstruction Beacons (HDR Bloom) atop tall suspension/cable-stayed pylons (y > 9.5 m)!
    fs::MaterialParams bcn_p{};
    bcn_p.color = fs::Color(0xff3b30u);
    bcn_p.emissive = fs::Color(0xff1e14u);
    bcn_p.emissiveIntensity = 3.2;
    auto bcn_mat = fs::phong(bcn_p);
    const auto& all_nds = sim.nodes();
    for (std::size_t ni = 0; ni < all_nds.size(); ++ni) {
      const auto& nd = all_nds[ni];
      if (nd.y0 > 9.5 && std::abs(nd.z0) > 2.0) {
        bool is_top = true;
        for (const auto& oth : all_nds) {
          if (std::abs(oth.x0 - nd.x0) < 0.8 && std::abs(oth.z0 - nd.z0) < 0.8 && oth.y0 > nd.y0 + 0.5) {
            is_top = false; break;
          }
        }
        if (is_top) {
          auto bm = fs::make<fs::Mesh>(fs::sphereGeometry(0.36, 10, 8), bcn_mat);
          bm->position.set(nd.x0, nd.y0 + 0.55, nd.z0);
          out.scene->add(bm);
          out.beacon_meshes.push_back(std::move(bm));
          out.beacon_node_indices.push_back(static_cast<int>(ni));
        }
      }
    }
    // Warm Bridge Approach Streetlamps framing both riverbanks!
    fs::MaterialParams lpole_p{};
    lpole_p.color = fs::Color(0x475569u);
    lpole_p.shininess = 80.0;
    auto lpole_mat = fs::phong(lpole_p);
    fs::MaterialParams bulb_p{};
    bulb_p.color = fs::Color(0xfff3d1u);
    bulb_p.emissive = fs::Color(0xfbbf24u);
    bulb_p.emissiveIntensity = 2.4;
    auto bulb_mat = fs::phong(bulb_p);
    for (int side : {-1, 1}) {
      for (double off : {2.2, 16.0}) {
        const double lx = static_cast<double>(side) * (halfL + off);
        for (double lz : {-3.55, 3.55}) {
          auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.08, 0.12, 6.2, 8), lpole_mat);
          pole->position.set(lx, 3.1, lz);
          out.scene->add(pole);
          auto lamp = fs::make<fs::Mesh>(fs::boxGeometry(0.45, 0.16, 0.72), bulb_mat);
          lamp->position.set(lx, 6.2, lz * 0.82);
          out.scene->add(lamp);
        }
      }
    }
  }

  // 4. 32 Lush 10-16 m Tall Alpha-Cutout Leafy Alpine Trees Grounded Flush on BOTH Left & Right Canyon Slopes!
  fs::MaterialParams trk_p{};
  trk_p.color = fs::Color(0x6d5d4eu);
  trk_p.map = proceduralTimberGrainTexture();
  auto trk_mat = fs::phong(trk_p);
  fs::MaterialParams leaf_p{};
  leaf_p.color = fs::Color(0xc8d4bcu);  // Restrained natural alpine forest tone (never neon green!)
  leaf_p.map = proceduralTreeFoliageCardTexture();
  leaf_p.alphaTest = 0.45;
  leaf_p.side = fs::Side::Double;
  leaf_p.shininess = 8.0;
  auto leaf_mat = fs::phong(leaf_p);

  const double tree_off[16][3] = {
      { 4.5,  10.0, 4.1}, {10.5,  14.5, 4.7}, {18.0,  10.5, 4.0}, {25.5,  19.5, 5.1},
      { 5.5, -10.5, 4.3}, {12.5, -15.0, 4.9}, {20.5, -10.0, 4.2}, {29.5, -21.0, 5.3},
      { 8.0,  24.0, 4.5}, {17.0,  28.5, 4.8}, {14.0, -27.5, 4.6}, {24.0, -34.0, 5.1},
      { 3.5, -21.5, 3.8}, { 4.0,  19.0, 3.9}, {34.0,  12.0, 5.4}, {36.0, -14.0, 5.2},
  };
  for (int side : {-1, 1}) {
    for (int ti = 0; ti < 16; ++ti) {
      const double tx = static_cast<double>(side) * (halfL + tree_off[ti][0]);
      const double tz = tree_off[ti][1];
      const double ts = tree_off[ti][2];
      const double gy = riverGorgeHeightAt(tx, tz, halfL, water_y, floor_y);
      auto grp = buildAlphaCardTreeGroup(tx, tz, ts, trk_mat, leaf_mat);
      grp->position.y = gy - 0.45;  // Strictly grounded flush into cliff soil (zero floating trunks!)
      out.scene->add(grp);
    }
  }

  // 5. Photorealistic Animated Flowing Fresnel River Water (440 m x 440 m seamless river valley!)
  const double flow_spd = (cfg.scenario == BridgeLoadScenario::FloodIceScour) ? 2.4 : 1.0;
  out.water_mesh = fs::make<fs::Mesh>(
      fs::planeGeometry(440.0, 440.0),
      createRealisticRiverWaterMaterial(halfL, flow_spd, "bridge_alpine_river_water"));
  out.water_mesh->rotation.x = -1.5707963267948966;
  out.water_mesh->position.set(0.0, water_y, 0.0);
  out.scene->add(out.water_mesh);

  // 6. Real Deforming Segmented Paved Asphalt Roadway Deck Slabs + Sidewalks + Guardrails!
  auto deck_seg_geo = buildBridgeRoadwaySegmentGeometry(6.4);
  int max_col = 0;
  for (const auto& nd : sim.nodes()) if (nd.is_deck) max_col = std::max(max_col, nd.span_col);
  for (int c = 0; c < max_col; ++c) {
    auto dm = fs::make<fs::Mesh>(deck_seg_geo, app_mat);
    dm->castShadow = true;
    dm->receiveShadow = true;
    out.scene->add(dm);
    out.deck_slab_meshes.push_back(std::move(dm));
  }

  // 6b. Pool of 28 Falling 6-DOF Fractured Paved Asphalt Roadway Deck Slabs (plunging into the river on span break!)
  for (int dci = 0; dci < 28; ++dci) {
    auto dcm = fs::make<fs::Mesh>(deck_seg_geo, app_mat);
    dcm->castShadow = true;
    dcm->receiveShadow = true;
    dcm->visible = false;
    out.scene->add(dcm);
    out.deck_chunk_meshes.push_back(std::move(dcm));
  }

  // 6c. Pool of 32 Expanding Concentric White-Water River Impact Ripple Rings!
  auto rip_geo = fs::planeGeometry(2.0, 2.0);
  auto rip_tex = proceduralWaterRippleRingTexture();
  for (int ri = 0; ri < 32; ++ri) {
    fs::MaterialParams rmp{};
    rmp.color = fs::Color(0xffffffu);
    rmp.map = rip_tex;
    rmp.transparent = true;
    rmp.opacity = 0.0;
    rmp.depthWrite = false;
    rmp.polygonOffset = true;
    rmp.polygonOffsetFactor = -2.0;
    rmp.polygonOffsetUnits = -2.0;
    auto rm = fs::make<fs::Mesh>(rip_geo, fs::basic(rmp));
    rm->rotation.x = -1.5707963267948966;
    rm->visible = false;
    out.scene->add(rm);
    out.ripple_meshes.push_back(std::move(rm));
  }

  // 6d. Dynamic Multi-Segment Tubular 3D Mesh for Violently Whipping Snapped Steel Cables!
  {
    auto wgeo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams wmp{};
    wmp.vertexColors = true;
    wmp.side = fs::Side::Double;
    wmp.specular = fs::Color(0xf8fafcu);
    wmp.shininess = 140.0;
    out.whip_cable_mesh = fs::make<fs::Mesh>(wgeo, fs::phong(wmp));
    out.whip_cable_mesh->castShadow = true;
    out.whip_cable_mesh->visible = false;
    out.scene->add(out.whip_cable_mesh);
  }

  // 7. Profiled 1:1 Metric Structural Bridge Members (I-Beams, Cylindrical Steel Cables, Tapered Piers!)
  out.member_group = fs::make<fs::Group>();
  out.scene->add(out.member_group);

  auto steel_tex = proceduralBrushedMetalTexture();
  auto wood_tex = proceduralTimberGrainTexture();
  auto cfrp_tex = proceduralCarbonFiberTexture();
  auto metal_pbr = createMetallicIblBumpPatch(0.74, 0.30, 0.24);
  const bool is_metallic = (cfg.material == BridgeMaterialKind::StructuralSteel ||
                            cfg.material == BridgeMaterialKind::CastIron);

  auto ibeam_deck = buildBridgeIBeamGeometry(0.68, 0.78);
  auto ibeam_chord = buildBridgeIBeamGeometry(0.56, 0.64);
  auto ibeam_web = buildBridgeIBeamGeometry(0.38, 0.44);
  auto ibeam_brace = buildBridgeIBeamGeometry(0.28, 0.30);
  auto cable_main = buildBridgeCableZGeometry(0.26, 10);
  auto cable_stay = buildBridgeCableZGeometry(0.14, 8);
  auto pier_geo = fs::boxGeometry(1.45, 1.45, 1.0);
  auto pontoon_geo = fs::boxGeometry(1.95, 1.55, 1.0);
  auto stone_arch_geo = fs::boxGeometry(1.05, 1.15, 1.0);

  for (const auto& mem : sim.members()) {
    std::shared_ptr<fs::BufferGeometry> geo = ibeam_web;
    if (mem.role == BridgeMemberRole::TensionCable) geo = cable_main;
    else if (mem.role == BridgeMemberRole::HangerStay) geo = cable_stay;
    else if (mem.role == BridgeMemberRole::PylonPier) geo = pier_geo;
    else if (mem.role == BridgeMemberRole::PontoonFloat) geo = pontoon_geo;
    else if (mem.role == BridgeMemberRole::ArchRib) {
      geo = (cfg.material == BridgeMaterialKind::StoneMasonry) ? stone_arch_geo : ibeam_deck;
    } else if (mem.role == BridgeMemberRole::DeckGirder) geo = ibeam_deck;
    else if (mem.role == BridgeMemberRole::TopChord) geo = ibeam_chord;
    else if (mem.role == BridgeMemberRole::LateralBrace) geo = ibeam_brace;

    fs::MaterialParams mp{};
    mp.color = fs::Color(bridgeBaseMaterialColor(cfg.type, cfg.material, mem.role));
    if (cfg.material == BridgeMaterialKind::GlulamTimber) mp.map = wood_tex;
    else if (cfg.material == BridgeMaterialKind::CfrpComposite) mp.map = cfrp_tex;
    else if (cfg.material == BridgeMaterialKind::ReinforcedConcrete ||
             cfg.material == BridgeMaterialKind::StoneMasonry ||
             mem.role == BridgeMemberRole::PylonPier) mp.map = conc_tex;
    else mp.map = steel_tex;
    mp.shininess = is_metallic ? 96.0 : 28.0;
    auto mat = fs::phong(mp);
    mat->patch = (is_metallic && mem.role != BridgeMemberRole::PylonPier) ? metal_pbr : conc_pbr;
    auto m = fs::make<fs::Mesh>(geo, mat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.member_group->add(m);
    out.member_meshes.push_back(std::move(m));
  }

  // 7b. Bolted Steel / Concrete Structural Joint Gusset Plates at Every Truss/Arch Node!
  auto gusset_geo = fs::boxGeometry(0.76, 0.76, 0.76);
  fs::MaterialParams gmp{};
  gmp.color = fs::Color(bridgeBaseMaterialColor(cfg.type, cfg.material, BridgeMemberRole::TopChord));
  gmp.map = is_metallic ? steel_tex : conc_tex;
  gmp.shininess = is_metallic ? 88.0 : 22.0;
  auto gmat = fs::phong(gmp);
  gmat->patch = is_metallic ? metal_pbr : conc_pbr;
  for (std::size_t ni = 0; ni < sim.nodes().size(); ++ni) {
    auto gm = fs::make<fs::Mesh>(gusset_geo, gmat);
    gm->castShadow = true;
    out.scene->add(gm);
    out.joint_gusset_meshes.push_back(std::move(gm));
  }

  // 8. Detailed 1:1 Metric 3D Articulated Convoys (65t MBT, 80t Semi-Truck, or 240t 4-Car Freight Train!)
  out.built_vehicle_kind = cfg.vehicle_kind;
  for (int vi = 0; vi < 6; ++vi) {
    auto vg = buildDetailedBridgeVehicleGroup(cfg.vehicle_kind, vi);
    vg->visible = false;
    out.scene->add(vg);
    out.vehicle_groups.push_back(std::move(vg));
  }

  // 8b. 24 m Steel River Cargo Barge (active visually during ShipPierImpact scenario!)
  out.cargo_barge_group = buildRiverCargoBargeGroup();
  out.cargo_barge_group->visible = false;
  out.scene->add(out.cargo_barge_group);

  // 9. Pool of 112 Real 6-DOF Tumbling Fractured Profiled Steel I-Beams / Concrete Debris!
  fs::MaterialParams dmp{};
  dmp.color = fs::Color(bridgeBaseMaterialColor(cfg.type, cfg.material, BridgeMemberRole::DeckGirder));
  dmp.map = is_metallic ? steel_tex : conc_tex;
  dmp.shininess = is_metallic ? 84.0 : 20.0;
  auto deb_mat = fs::phong(dmp);
  deb_mat->patch = is_metallic ? metal_pbr : conc_pbr;
  for (int di = 0; di < 112; ++di) {
    auto dm = fs::make<fs::Mesh>(ibeam_chord, deb_mat);
    dm->castShadow = true;
    dm->visible = false;
    out.scene->add(dm);
    out.debris_meshes.push_back(std::move(dm));
  }

  // 10. Pool of 12 Floating River Ice Floes & Timber Flood Logs (2-Way FSI FloodIceScour)
  for (int fi = 0; fi < 12; ++fi) {
    const bool is_log = (fi % 2 == 1);
    fs::MaterialParams fmp{};
    fmp.color = fs::Color(is_log ? 0x7c4e2au : 0xdff2fcu);
    fmp.map = is_log ? wood_tex : conc_tex;
    fmp.shininess = is_log ? 18.0 : 95.0;
    auto fm = fs::make<fs::Mesh>(
        is_log ? fs::cylinderGeometry(0.42, 0.38, 4.6, 8) : fs::boxGeometry(3.2, 0.45, 2.4),
        fs::phong(fmp));
    if (is_log) fm->rotation.z = 1.5707963267948966;
    fm->castShadow = true;
    fm->visible = false;
    out.scene->add(fm);
    out.floe_meshes.push_back(std::move(fm));
  }

  // 11. Pool of 24 Glowing 3D Timoshenko Bending Moment M(x) Diagram Bars (1:1 metric!)
  for (int mi = 0; mi < 24; ++mi) {
    fs::MaterialParams mmp{};
    mmp.color = fs::Color(0xd946efu);
    mmp.emissive = fs::Color(0xc026d3u);
    mmp.emissiveIntensity = 0.85;
    mmp.transparent = true;
    mmp.opacity = 0.72;
    auto mm = fs::make<fs::Mesh>(fs::boxGeometry(0.85, 1.0, 0.85), fs::phong(mmp));
    mm->visible = false;
    out.scene->add(mm);
    out.moment_bars.push_back(std::move(mm));
  }

  // 12. Depth-Soft Volumetric White-Water Geyser & Concrete Dust Plume + Incandescent Steel Fracture Sparks!
  auto sp_geo = fs::make<fs::BufferGeometry>();
  out.splash_cloud = fs::make<fs::Points>(
      sp_geo, createVolumetricPlumeMaterial(118.0, false, "bridge_water_dust_plume"));
  out.splash_cloud->visible = false;
  out.scene->add(out.splash_cloud);

  auto sk_geo = fs::make<fs::BufferGeometry>();
  out.spark_cloud = fs::make<fs::Points>(
      sk_geo, createLitSphereParticlesMaterial(11.0, 1.85, "bridge_steel_sparks"));
  out.spark_cloud->visible = false;
  out.scene->add(out.spark_cloud);

  syncBridgeMechanics3DPEScene(out, sim, false);
  return out;
}

void syncBridgeMechanics3DPEScene(
    BridgeMechanicsPeScene& pe_scene,
    const BridgeMechanics3DSolver& sim,
    bool show_moment_diagram) {
  const auto& cfg = sim.config();
  const auto& nds = sim.nodes();
  const auto& mems = sim.members();

  // Dynamically grow member_meshes if user added custom reinforcements in Designer mode!
  if (mems.size() > pe_scene.member_meshes.size() && pe_scene.member_group) {
    auto pbr = createMetallicIblBumpPatch(0.74, 0.30, 0.24);
    auto ibeam = buildBridgeIBeamGeometry(0.46, 0.54);
    for (std::size_t i = pe_scene.member_meshes.size(); i < mems.size(); ++i) {
      fs::MaterialParams mp{};
      mp.color = fs::Color(bridgeBaseMaterialColor(cfg.type, cfg.material, mems[i].role));
      mp.map = proceduralBrushedMetalTexture();
      mp.shininess = 92.0;
      auto mat = fs::phong(mp);
      mat->patch = pbr;
      auto m = fs::make<fs::Mesh>(ibeam, mat);
      m->castShadow = true;
      pe_scene.member_group->add(m);
      pe_scene.member_meshes.push_back(std::move(m));
    }
  }

  // Rebuild 3D vehicle meshes live if user switched vehicle class (MBT <-> Semi-Truck <-> 4-Car Freight Train)!
  if (pe_scene.scene && pe_scene.built_vehicle_kind != cfg.vehicle_kind) {
    for (auto& old_v : pe_scene.vehicle_groups) {
      if (old_v) pe_scene.scene->remove(old_v);
    }
    pe_scene.vehicle_groups.clear();
    pe_scene.built_vehicle_kind = cfg.vehicle_kind;
    for (int vi = 0; vi < 6; ++vi) {
      auto vg = buildDetailedBridgeVehicleGroup(cfg.vehicle_kind, vi);
      vg->visible = false;
      pe_scene.scene->add(vg);
      pe_scene.vehicle_groups.push_back(std::move(vg));
    }
  }

  // Track which nodes still belong to at least one intact member (so gussets hide cleanly when severed!)
  std::vector<bool> node_alive(nds.size(), false);

  const std::size_t n = std::min(mems.size(), pe_scene.member_meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& mem = mems[i];
    auto& m = pe_scene.member_meshes[i];
    if (mem.broken) {
      m->visible = false;
      continue;
    }
    m->visible = true;
    node_alive[static_cast<std::size_t>(mem.node_a)] = true;
    node_alive[static_cast<std::size_t>(mem.node_b)] = true;

    const auto& na = nds[static_cast<std::size_t>(mem.node_a)];
    const auto& nb = nds[static_cast<std::size_t>(mem.node_b)];
    const double dx = nb.x - na.x, dy = nb.y - na.y, dz = nb.z - na.z;
    const double seg_len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (seg_len < 1.0e-4) {
      m->visible = false;
      continue;
    }

    m->position.set(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y), 0.5 * (na.z + nb.z));
    m->scale.set(1.0, 1.0, seg_len);
    if (std::hypot(dx, dz) < 1.0e-4) {
      m->quaternion.set(0.70710678, 0.0, 0.0, 0.70710678);
    } else {
      m->lookAt(nb.x, nb.y, nb.z);
    }

    if (m->material) {
      const double u = std::clamp(mem.utilization, 0.0, 1.0);
      fs::Color base_c(bridgeBaseMaterialColor(cfg.type, cfg.material, mem.role));
      if (mem.plastic_hinge) {
        if (show_moment_diagram) {
          // Engineering bending-moment overlay highlights active plastic hinges M >= M_p
          m->material->color = fs::Color(0xe879f9u);
          m->material->emissive = fs::Color(0xc026d3u);
          m->material->emissiveIntensity = 0.85;
        } else {
          // Photorealistic PBR daylight mode: stressed burnt-crimson / scorched metallic yield (zero neon pink!)
          m->material->color = base_c.lerp(fs::Color(0xb91c1cu), 0.68);
          m->material->emissive = fs::Color(0x7c2d12u);
          m->material->emissiveIntensity = 0.22;
        }
      } else if (mem.buckled) {
        if (show_moment_diagram) {
          m->material->color = fs::Color(0xfef08au);
          m->material->emissive = fs::Color(0xf59e0bu);
          m->material->emissiveIntensity = 0.95;
        } else {
          m->material->color = base_c.lerp(fs::Color(0xd97706u), 0.62);
          m->material->emissive = fs::Color(0x78350fu);
          m->material->emissiveIntensity = 0.22;
        }
      } else if (u > 0.35 && mem.stress_mpa > 0.35) {
        // Realistic painted steel/concrete smoothly shifts to vivid tension cyan only under real engineering load!
        const double blend = std::clamp((u - 0.35) / 0.65, 0.0, 1.0);
        m->material->color = base_c.lerp(fs::Color(0x28b4f0u), blend * 0.85);
        m->material->emissive = fs::Color(0x0284c7u);
        m->material->emissiveIntensity = blend * 0.55;
      } else if (u > 0.35 && mem.stress_mpa < -0.35) {
        // Realistic painted steel/concrete smoothly shifts to vivid compression crimson under high load!
        const double blend = std::clamp((u - 0.35) / 0.65, 0.0, 1.0);
        m->material->color = base_c.lerp(fs::Color(0xe53935u), blend * 0.88);
        m->material->emissive = fs::Color(0xdc2626u);
        m->material->emissiveIntensity = blend * 0.62;
      } else {
        // Photorealistic painted bridge steel / weathered concrete / granite / timber (ZERO radioactive neon!)
        m->material->color = base_c;
        m->material->emissive = fs::Color(0x000000u);
        m->material->emissiveIntensity = 0.0;
      }
    }
  }

  // Sync structural joint gusset plates at intact nodes
  const std::size_t ng = std::min(nds.size(), pe_scene.joint_gusset_meshes.size());
  for (std::size_t ni = 0; ni < ng; ++ni) {
    auto& gm = pe_scene.joint_gusset_meshes[ni];
    if (!gm) continue;
    if (!node_alive[ni]) {
      gm->visible = false;
      continue;
    }
    gm->visible = true;
    gm->position.set(nds[ni].x, nds[ni].y, nds[ni].z);
  }

  // Sync dynamic pylon aviation obstruction beacons live (move & hide with collapsing towers — zero floating dots!)
  const double wy_bcn = sim.lastSummary().water_level_y;
  const std::size_t nbcn = std::min(pe_scene.beacon_meshes.size(), pe_scene.beacon_node_indices.size());
  for (std::size_t bi = 0; bi < nbcn; ++bi) {
    auto& bm = pe_scene.beacon_meshes[bi];
    const int ni = pe_scene.beacon_node_indices[bi];
    if (!bm || ni < 0 || ni >= static_cast<int>(nds.size())) continue;
    const auto& nd = nds[static_cast<std::size_t>(ni)];
    const bool intact_above_water = node_alive[static_cast<std::size_t>(ni)] && (nd.y > wy_bcn + 0.5);
    bm->visible = intact_above_water;
    if (intact_above_water) {
      bm->position.set(nd.x, nd.y + 0.55, nd.z);
    }
  }

  // Sync Real Deforming Paved Asphalt Roadway Deck Segments (strictly tied to intact DeckGirders!)
  const std::size_t n_decks = pe_scene.deck_slab_meshes.size();
  for (std::size_t ci = 0; ci < n_decks; ++ci) {
    auto& dm = pe_scene.deck_slab_meshes[ci];
    if (!dm) continue;
    int left_m = -1, right_m = -1;
    for (int mi = 0; mi < static_cast<int>(mems.size()); ++mi) {
      const auto& mem = mems[static_cast<std::size_t>(mi)];
      if (mem.broken || mem.role != BridgeMemberRole::DeckGirder) continue;
      const auto& na = nds[static_cast<std::size_t>(mem.node_a)];
      const auto& nb = nds[static_cast<std::size_t>(mem.node_b)];
      const int c_lo = std::min(na.span_col, nb.span_col);
      const int c_hi = std::max(na.span_col, nb.span_col);
      if (c_lo == static_cast<int>(ci) && c_hi == static_cast<int>(ci + 1)) {
        if (0.5 * (na.z0 + nb.z0) < 0.0) left_m = mi;
        else right_m = mi;
      }
    }
    if (left_m < 0 && right_m < 0) {
      dm->visible = false;
      continue;
    }
    const auto& ml = mems[static_cast<std::size_t>(left_m >= 0 ? left_m : right_m)];
    const auto& mr = mems[static_cast<std::size_t>(right_m >= 0 ? right_m : left_m)];
    const auto& la = nds[static_cast<std::size_t>(ml.node_a)];
    const auto& lb = nds[static_cast<std::size_t>(ml.node_b)];
    const auto& ra = nds[static_cast<std::size_t>(mr.node_a)];
    const auto& rb = nds[static_cast<std::size_t>(mr.node_b)];
    const double cx = 0.25 * (la.x + lb.x + ra.x + rb.x);
    const double cy = 0.25 * (la.y + lb.y + ra.y + rb.y);
    const double cz = 0.25 * (la.z + lb.z + ra.z + rb.z);
    const double x_start = 0.5 * ((la.span_col < lb.span_col ? la.x : lb.x) + (ra.span_col < rb.span_col ? ra.x : rb.x));
    const double x_end = 0.5 * ((la.span_col > lb.span_col ? la.x : lb.x) + (ra.span_col > rb.span_col ? ra.x : rb.x));
    const double y_start = 0.5 * ((la.span_col < lb.span_col ? la.y : lb.y) + (ra.span_col < rb.span_col ? ra.y : rb.y));
    const double y_end = 0.5 * ((la.span_col > lb.span_col ? la.y : lb.y) + (ra.span_col > rb.span_col ? ra.y : rb.y));
    const double y_left = 0.5 * (la.y + lb.y);
    const double y_right = 0.5 * (ra.y + rb.y);
    const double bay_len = std::max(0.5, std::hypot(x_end - x_start, y_end - y_start));
    const double pitch = std::atan2(y_end - y_start, std::max(0.1, x_end - x_start));
    const double roll = std::atan2(y_right - y_left, 6.4);
    dm->visible = true;
    dm->position.set(cx, cy, cz);
    dm->rotation.set(roll, 0.0, pitch);
    dm->scale.set(bay_len + 0.08, 1.0, 1.0);
  }

  // Sync dynamic river water elevation (rises visibly during FloodIceScour!)
  if (pe_scene.water_mesh) {
    pe_scene.water_mesh->position.y = sim.lastSummary().water_level_y;
  }

  // Sync Real Physical 24 m Steel River Cargo Barge during ShipPierImpact scenario!
  if (pe_scene.cargo_barge_group) {
    if (sim.bargeActive()) {
      pe_scene.cargo_barge_group->visible = true;
      pe_scene.cargo_barge_group->position.set(sim.bargeX(), sim.lastSummary().water_level_y - 0.15, sim.bargeZ());
      pe_scene.cargo_barge_group->rotation.set(0.0, sim.bargeYaw(), 0.0);
    } else {
      pe_scene.cargo_barge_group->visible = false;
    }
  }

  // Sync Falling 6-DOF Broken Asphalt Roadway Deck Slabs!
  const auto& dchunks = sim.deckChunks();
  for (std::size_t dci = 0; dci < pe_scene.deck_chunk_meshes.size(); ++dci) {
    auto& dcm = pe_scene.deck_chunk_meshes[dci];
    if (!dcm) continue;
    if (dci < dchunks.size()) {
      const auto& dc = dchunks[dci];
      dcm->visible = true;
      dcm->position.set(dc.x, dc.y, dc.z);
      dcm->rotation.set(dc.rx, dc.ry, dc.rz);
      dcm->scale.set(std::max(0.8, dc.len_m), 1.0, 1.0);
    } else {
      dcm->visible = false;
    }
  }

  // Sync Expanding Concentric White-Water River Impact Ripple Rings!
  const auto& rips = sim.waterRipples();
  const double wy_rip = sim.lastSummary().water_level_y + 0.09;
  for (std::size_t ri = 0; ri < pe_scene.ripple_meshes.size(); ++ri) {
    auto& rm = pe_scene.ripple_meshes[ri];
    if (!rm) continue;
    if (ri < rips.size()) {
      const auto& rp = rips[ri];
      rm->visible = true;
      rm->position.set(rp.x, wy_rip, rp.z);
      rm->scale.set(rp.radius_m, rp.radius_m, 1.0);
      if (rm->material) {
        const double fade = std::clamp(1.0 - rp.age_s / std::max(0.1, rp.max_age_s), 0.0, 1.0);
        rm->material->opacity = std::clamp(fade * 0.90, 0.0, 0.90);
      }
    } else {
      rm->visible = false;
    }
  }

  // Sync Violently Whipping Snapped Steel Cables (smooth tubular 3D ropes!)
  if (pe_scene.whip_cable_mesh && pe_scene.whip_cable_mesh->geometry) {
    const auto wmesh = sim.buildWhippingCablesMesh();
    if (!wmesh.positions.empty() && !wmesh.indices.empty()) {
      uploadTubeShellGeometry(*pe_scene.whip_cable_mesh->geometry, wmesh);
      pe_scene.whip_cable_mesh->visible = true;
    } else {
      pe_scene.whip_cable_mesh->visible = false;
    }
  }

  // Sync Detailed 1:1 Metric 3D Articulated Vehicles!
  const auto& vehs = sim.vehicles();
  for (std::size_t vi = 0; vi < pe_scene.vehicle_groups.size(); ++vi) {
    auto& vg = pe_scene.vehicle_groups[vi];
    if (!vg) continue;
    if (vi < vehs.size()) {
      const auto& v = vehs[vi];
      vg->visible = true;
      vg->position.set(v.x, v.y - 0.54, v.z);
      vg->rotation.set(0.0, 0.0, v.pitch_rad);
    } else {
      vg->visible = false;
    }
  }

  // Sync Real 6-DOF Tumbling Fractured Profiled Steel I-Beams / Debris!
  const auto& deb = sim.debris();
  for (std::size_t di = 0; di < pe_scene.debris_meshes.size(); ++di) {
    auto& dm = pe_scene.debris_meshes[di];
    if (!dm) continue;
    if (di < deb.size()) {
      const auto& d = deb[di];
      dm->visible = true;
      dm->position.set(d.x, d.y, d.z);
      dm->rotation.set(d.rx, d.ry, d.rz);
      dm->scale.set(1.0, 1.0, std::max(0.6, d.len_m));
    } else {
      dm->visible = false;
    }
  }

  // Sync Floating River Ice Floes & Timber Flood Logs!
  const auto& floes = sim.riverFloes();
  for (std::size_t fi = 0; fi < pe_scene.floe_meshes.size(); ++fi) {
    auto& fm = pe_scene.floe_meshes[fi];
    if (!fm) continue;
    if (fi < floes.size() && cfg.scenario == BridgeLoadScenario::FloodIceScour) {
      const auto& f = floes[fi];
      fm->visible = true;
      fm->position.set(f.x, f.y + 0.08, f.z);
    } else {
      fm->visible = false;
    }
  }

  // Sync Optional Glowing 3D Timoshenko Bending Moment M(x) Diagram Bars (1:1 metric!)
  std::size_t mb_idx = 0;
  for (const auto& mem : mems) {
    if (!show_moment_diagram || mb_idx >= pe_scene.moment_bars.size()) break;
    if (mem.broken || mem.role != BridgeMemberRole::DeckGirder) continue;
    const auto& na = nds[static_cast<std::size_t>(mem.node_a)];
    const auto& nb = nds[static_cast<std::size_t>(mem.node_b)];
    const double h_bar = std::clamp(std::abs(mem.moment_knm) * 0.0022, 0.30, 7.5);
    auto& mm = pe_scene.moment_bars[mb_idx++];
    mm->visible = true;
    mm->position.set(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y) + 1.2 + 0.5 * h_bar, 0.5 * (na.z + nb.z));
    mm->scale.set(1.0, h_bar, 1.0);
    if (mm->material) {
      mm->material->color = fs::Color(mem.plastic_hinge ? 0xef4444u : (mem.moment_knm >= 0.0 ? 0xd946efu : 0x38bdf8u));
      mm->material->emissive = mm->material->color;
    }
  }
  for (; mb_idx < pe_scene.moment_bars.size(); ++mb_idx) {
    if (pe_scene.moment_bars[mb_idx]) pe_scene.moment_bars[mb_idx]->visible = false;
  }

  // Sync Depth-Soft Volumetric Water Geysers + Concrete Dust Plume AND Incandescent Steel Fracture Sparks!
  std::vector<float> wp, wc, sp_p, sp_c;
  for (const auto& sp : sim.splashes()) {
    const float fade = static_cast<float>(std::clamp(1.0 - sp.life_s / std::max(0.1, sp.max_life_s), 0.25, 1.0));
    if (sp.kind == 1) {
      sp_p.push_back(static_cast<float>(sp.x)); sp_p.push_back(static_cast<float>(sp.y)); sp_p.push_back(static_cast<float>(sp.z));
      sp_c.push_back(1.00f * fade); sp_c.push_back(0.76f * fade); sp_c.push_back(0.24f * fade);
    } else {
      wp.push_back(static_cast<float>(sp.x)); wp.push_back(static_cast<float>(sp.y)); wp.push_back(static_cast<float>(sp.z));
      if (sp.kind == 0) {
        // Sparkling sunlit white-water geyser spray!
        wc.push_back(0.90f * fade); wc.push_back(0.96f * fade); wc.push_back(1.00f * fade);
      } else {
        // Warm-grey concrete/masonry demolition dust!
        wc.push_back(0.84f * fade); wc.push_back(0.81f * fade); wc.push_back(0.76f * fade);
      }
    }
  }
  if (pe_scene.splash_cloud && pe_scene.splash_cloud->geometry) {
    if (!wp.empty()) {
      pe_scene.splash_cloud->geometry->setAttribute("position", fs::attr(std::move(wp), 3));
      pe_scene.splash_cloud->geometry->setAttribute("color", fs::attr(std::move(wc), 3));
      pe_scene.splash_cloud->geometry->computeBoundingSphere();
      pe_scene.splash_cloud->visible = true;
    } else {
      pe_scene.splash_cloud->visible = false;
    }
  }
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    if (!sp_p.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp_p), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sp_c), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Material Simulator 6.0 Progressive Engine 3D Scenes (Scenes 64..68 -> 69 Total!)
// ============================================================================

// Scene 64: Interactive 3D Automotive Powertrain Cutaway Studio
GenericNodeBlockPeScene buildPowertrainCutawayPEScene(const PowertrainCutaway3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_powertrain_cutaway_64", 0.24, 0.18, 0.44, 0.0, 0.0, 0.0);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createMetallicIblBumpPatch(0.88, 0.20, 0.28);
  for (int i = 0; i < 96; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x94a3b8u);
    mp.map = metal_tex;
    mp.shininess = 110.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), mat);
    m->visible = false;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncPowertrainCutawayPEScene(out, sim);
  return out;
}

void syncPowertrainCutawayPEScene(GenericNodeBlockPeScene& pe_scene, const PowertrainCutaway3DSolver& sim) {
  const auto& pts = sim.parts();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < pts.size()) {
      const auto& p = pts[i];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->scale.set(std::max(0.005, p.sx), std::max(0.005, p.sy), std::max(0.005, p.sz));
      m->rotation.set(p.rx, p.ry, p.rz);
      if (m->material) {
        const double hot = std::clamp((p.temp_c - 85.0) / 360.0, 0.0, 1.0);
        const double str = std::clamp(p.stress_mpa / 1200.0, 0.0, 1.0);
        if (p.kind == 4 || p.broken) {
          m->material->color = fs::Color(0xf97316u);
          m->material->emissive = fs::Color(0xef4444u);
          m->material->emissiveIntensity = 1.1;
        } else if (p.kind == 3) {
          m->material->color = fs::Color(0xcbd5e1u).lerp(fs::Color(0xf59e0bu), hot);
          m->material->emissive = fs::Color(0xea580cu);
          m->material->emissiveIntensity = hot * 1.25;
        } else {
          m->material->color = fs::Color(p.kind == 1 ? 0x64748bu : 0x94a3b8u).lerp(fs::Color(0xef4444u), std::max(hot, str));
          m->material->emissive = fs::Color(0xf97316u);
          m->material->emissiveIntensity = std::max(hot, str * 0.7) * 1.2;
        }
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 65: True 3D Subtractive Voxel Billet Milling & Turning + Curled Chips & Sparks
GenericNodeBlockPeScene buildCncVoxelChipPEScene(const CncVoxelChip3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_cnc_voxel_chip_65", 0.24, 0.22, 0.34, 0.0, 0.04, 0.0);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createMetallicIblBumpPatch(0.85, 0.24, 0.30);
  for (std::size_t i = 0; i < sim.voxels().size(); ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x94a3b8u);
    mp.map = metal_tex;
    mp.shininess = 98.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.0182, 1.0, 0.0176), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Minimal translucent phantom cutter (strictly NO heavy machine housing!)
  fs::MaterialParams tmp{};
  tmp.color = fs::Color(0x38bdf8u);
  tmp.emissive = fs::Color(0x0284c7u);
  tmp.emissiveIntensity = 0.75;
  tmp.transparent = true;
  tmp.opacity = 0.62;
  out.aux_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.008, 0.008, 0.075, 16), fs::phong(tmp));
  out.scene->add(out.aux_mesh);

  auto cg = fs::make<fs::BufferGeometry>();
  cg->setAttribute("position", fs::attr(std::vector<float>{0.0f, 0.06f, 0.0f}, 3));
  cg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.8f, 0.2f}, 3));
  out.cloud = fs::make<fs::Points>(cg, createLitSphereParticlesMaterial(9.0, 1.8, "cnc_voxel_chips"));
  out.scene->add(out.cloud);

  syncCncVoxelChipPEScene(out, sim);
  return out;
}

void syncCncVoxelChipPEScene(GenericNodeBlockPeScene& pe_scene, const CncVoxelChip3DSolver& sim) {
  const auto& vox = sim.voxels();
  const std::size_t n = std::min(vox.size(), pe_scene.meshes.size());
  const std::uint32_t base_hex = (sim.config().material_idx == 1) ? 0x94a3b8u
      : (sim.config().material_idx == 2 ? 0xdbeafeu : (sim.config().material_idx == 3 ? 0xb45309u : 0x64748bu));
  for (std::size_t i = 0; i < n; ++i) {
    const auto& v = vox[i];
    auto& m = pe_scene.meshes[i];
    const double h = std::max(0.004, v.height_m);
    m->position.set(v.x, 0.5 * h, v.z);
    m->scale.set(1.0, h, 1.0);
    if (m->material) {
      const double hot = std::clamp((v.temp_k - 305.0) / 700.0, 0.0, 1.0);
      m->material->color = fs::Color(base_hex).lerp(fs::Color(0xf97316u), hot);
      m->material->emissive = fs::Color(0xff5a1fu);
      m->material->emissiveIntensity = hot * 1.45;
    }
  }
  if (pe_scene.aux_mesh) {
    const auto& s = sim.lastSummary();
    pe_scene.aux_mesh->position.set(s.tool_x_m, s.tool_y_m + 0.036, s.tool_z_m);
    pe_scene.aux_mesh->rotation.set(0.0, s.sim_time_s * 24.0, s.tool_tilt_rad);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& c : sim.chips()) {
      pos.push_back(static_cast<float>(c.x));
      pos.push_back(static_cast<float>(c.y));
      pos.push_back(static_cast<float>(c.z));
      if (c.is_spark) {
        col.push_back(1.0f); col.push_back(0.92f); col.push_back(0.45f);
      } else {
        col.push_back(0.95f); col.push_back(0.55f); col.push_back(0.18f);
      }
    }
    if (pos.empty()) { pos = {0.0f, 0.06f, 0.0f}; col = {1.0f, 0.7f, 0.2f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 66: Custom Multi-Layer Armor Stack Builder & 10,000 fps Cutaway Ballistics Range
GenericNodeBlockPeScene buildArmorRangeCutawayPEScene(const ArmorRange3DBuilder& sim) {
  auto out = makeStudioBaseScene("ms_armor_range_cutaway_66", 0.28, 0.22, 0.62, 0.14, 0.02, 0.0);
  auto pbr = createPbrClearcoatSssPatch(0.75, 0.35, 0.25, 0.22);
  for (int i = 0; i < 6; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x64748bu);
    mp.shininess = 90.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 0.28, 0.22), mat);
    m->visible = false;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Penetrator rod / shaped charge jet mesh
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xfacc15u);
  pmp.emissive = fs::Color(0xf97316u);
  pmp.emissiveIntensity = 1.25;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 0.024, 0.024), fs::phong(pmp));
  out.scene->add(out.aux_mesh);

  auto sg = fs::make<fs::BufferGeometry>();
  sg->setAttribute("position", fs::attr(std::vector<float>{0.0f, 0.0f, 0.0f}, 3));
  sg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.7f, 0.2f}, 3));
  out.cloud = fs::make<fs::Points>(sg, createLitSphereParticlesMaterial(9.5, 1.9, "armor_range_spall"));
  out.scene->add(out.cloud);

  syncArmorRangeCutawayPEScene(out, sim);
  return out;
}

void syncArmorRangeCutawayPEScene(GenericNodeBlockPeScene& pe_scene, const ArmorRange3DBuilder& sim) {
  const auto& lys = sim.layers();
  const double obliq_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < lys.size()) {
      const auto& ly = lys[i];
      const bool is_air = (ly.material == ArmorLayerMaterial::AirGap);
      m->visible = !is_air;
      m->position.set(ly.x0_m + 0.5 * ly.thickness_m, 0.02, 0.0);
      m->scale.set(std::max(0.008, ly.thickness_m), 1.0, 1.0);
      m->rotation.set(0.0, 0.0, -obliq_rad * 0.45);
      if (m->material) {
        std::uint32_t hex = 0x4d7c0fu;
        switch (ly.material) {
          case ArmorLayerMaterial::RhaSteel: hex = 0x4d7c0fu; break;
          case ArmorLayerMaterial::HhaSteel: hex = 0x64748bu; break;
          case ArmorLayerMaterial::SicCeramic: hex = 0x7c3aedu; break;
          case ArmorLayerMaterial::B4cCeramic: hex = 0x4f46e5u; break;
          case ArmorLayerMaterial::NeraSandwich: hex = 0x0d9488u; break;
          case ArmorLayerMaterial::EraExplosive: hex = 0xd97706u; break;
          case ArmorLayerMaterial::Ti6Al4V: hex = 0x94a3b8u; break;
          case ArmorLayerMaterial::UhmwpeDyneema: hex = 0xe2e8f0u; break;
          case ArmorLayerMaterial::BallisticGlass: hex = 0x38bdf8u; break;
          case ArmorLayerMaterial::UhpcConcrete: hex = 0x9ca3afu; break;
          default: hex = 0x334155u; break;
        }
        m->material->color = fs::Color(hex).lerp(fs::Color(0xef4444u), ly.damage_01 * 0.75);
        m->material->emissive = fs::Color(ly.era_detonated ? 0xff4500u : 0xf97316u);
        m->material->emissiveIntensity = ly.damage_01 * 1.4 + (ly.era_detonated ? 0.9 : 0.0);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.aux_mesh) {
    const auto& s = sim.lastSummary();
    const double vis_len = std::clamp(s.proj_len_m * 0.55, 0.03, 0.30);
    pe_scene.aux_mesh->scale.set(vis_len, 1.0, 1.0);
    pe_scene.aux_mesh->position.set(s.proj_x_m - 0.5 * vis_len, 0.02, 0.0);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& sh : sim.shards()) {
      pos.push_back(static_cast<float>(sh.x));
      pos.push_back(static_cast<float>(sh.y + 0.02));
      pos.push_back(static_cast<float>(sh.z));
      if (sh.kind == 0) { col.push_back(0.76f); col.push_back(0.65f); col.push_back(0.98f); }
      else if (sh.kind == 3) { col.push_back(1.0f); col.push_back(0.45f); col.push_back(0.10f); }
      else { col.push_back(1.0f); col.push_back(0.86f); col.push_back(0.32f); }
    }
    if (pos.empty()) { pos = {-0.15f, 0.02f, 0.0f}; col = {1.0f, 0.85f, 0.3f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 67: Virtual ASTM/GOST Materials Testing Rig (Instron / Charpy / 3-Pt Bend / Vickers)
GenericNodeBlockPeScene buildVirtualMaterialLabPEScene(const VirtualMaterialLabSolver& sim) {
  auto out = makeStudioBaseScene("ms_virtual_material_lab_67", 0.24, 0.16, 0.54, 0.0, 0.0, 0.0);
  auto pbr = createMetallicIblBumpPatch(0.82, 0.22, 0.24);
  for (int i = 0; i < 16; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x94a3b8u);
    mp.shininess = 100.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), mat);
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Moving actuator / Charpy pendulum hammer / Vickers diamond pyramid indenter
  fs::MaterialParams amp{};
  amp.color = fs::Color(0x38bdf8u);
  amp.emissive = fs::Color(0x0284c7u);
  amp.emissiveIntensity = 0.55;
  amp.shininess = 120.0;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.055, 0.045, 0.055), fs::phong(amp));
  out.scene->add(out.aux_mesh);

  syncVirtualMaterialLabPEScene(out, sim);
  return out;
}

void syncVirtualMaterialLabPEScene(GenericNodeBlockPeScene& pe_scene, const VirtualMaterialLabSolver& sim) {
  const auto& sls = sim.slices();
  const std::size_t n = std::min(sls.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& sl = sls[i];
    auto& m = pe_scene.meshes[i];
    m->position.set(sl.x, sl.y, sl.z);
    m->scale.set(std::max(0.008, sl.rx * 2.0), std::max(0.008, sl.ry * 1.4), std::max(0.008, sl.rz * 2.0));
    if (m->material) {
      const double u = std::clamp(sl.stress_mpa / std::max(50.0, sim.lastSummary().uts_mpa), 0.0, 1.0);
      m->material->color = fs::Color(0x64748bu).lerp(fs::Color(sl.separated ? 0xef4444u : 0xf59e0bu), u);
      m->material->emissive = fs::Color(sl.separated ? 0xdc2626u : 0xf97316u);
      m->material->emissiveIntensity = sl.separated ? 0.85 : u * 0.95;
    }
  }
  if (pe_scene.aux_mesh) {
    const auto& s = sim.lastSummary();
    if (sim.config().test_type == VirtualTestType::CharpyImpact) {
      const double r = 0.22;
      pe_scene.aux_mesh->position.set(0.0, 0.22 - r * std::cos(s.pendulum_angle_rad), r * std::sin(s.pendulum_angle_rad));
      pe_scene.aux_mesh->rotation.set(s.pendulum_angle_rad, 0.0, 0.0);
    } else if (sim.config().test_type == VirtualTestType::InstronTensile) {
      pe_scene.aux_mesh->position.set(0.0, 0.17 + s.progress_01 * 0.06, 0.0);
      pe_scene.aux_mesh->rotation.set(0.0, 0.0, 0.0);
    } else if (sim.config().test_type == VirtualTestType::ThreePointBend) {
      pe_scene.aux_mesh->position.set(0.0, 0.075 - s.progress_01 * 0.075, 0.0);
      pe_scene.aux_mesh->rotation.set(0.0, 0.0, 0.0);
    } else {
      pe_scene.aux_mesh->position.set(0.0, 0.055 - s.progress_01 * 0.045, 0.0);
      pe_scene.aux_mesh->rotation.set(0.785, 0.785, 0.0);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 68: Working Interactive 3D CRT TV 5.0 (Magnet + 60 Hz Degauss + Vacuum Implosion)
GenericNodeBlockPeScene buildInteractiveCrtV5PEScene(const InteractiveCrtV5Solver& sim) {
  auto out = makeStudioBaseScene("ms_interactive_crt_v5_68", 0.34, 0.18, 0.72, 0.0, 0.0, 0.04);
  // 16x12 = 192 glowing RGB phosphor screen tiles
  for (int i = 0; i < 192; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x22c55eu);
    mp.emissive = fs::Color(0x22c55eu);
    mp.emissiveIntensity = 0.85;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.024, 0.023, 0.008), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // External draggable Neodymium N52 Magnet cylinder
  fs::MaterialParams mag_mp{};
  mag_mp.color = fs::Color(0xef4444u);
  mag_mp.emissive = fs::Color(0xdc2626u);
  mag_mp.emissiveIntensity = 0.75;
  out.aux_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.022, 0.045, 16), fs::phong(mag_mp));
  out.aux_mesh->rotation.x = 1.5707963;
  out.scene->add(out.aux_mesh);

  // Relativistic RGB electron beam rays + Vacuum implosion glass shards cloud
  auto bg = fs::make<fs::BufferGeometry>();
  bg->setAttribute("position", fs::attr(std::vector<float>{0.0f, 0.0f, 0.0f}, 3));
  bg->setAttribute("color", fs::attr(std::vector<float>{0.3f, 0.9f, 1.0f}, 3));
  out.cloud = fs::make<fs::Points>(bg, createLitSphereParticlesMaterial(9.0, 1.8, "crt5_beams_shards"));
  out.scene->add(out.cloud);

  syncInteractiveCrtV5PEScene(out, sim);
  return out;
}

void syncInteractiveCrtV5PEScene(GenericNodeBlockPeScene& pe_scene, const InteractiveCrtV5Solver& sim) {
  const auto& grid = sim.phosphorGrid();
  const std::size_t n = std::min(grid.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& cell = grid[i];
    auto& m = pe_scene.meshes[i];
    m->visible = !sim.lastSummary().imploded;
    m->position.set(cell.x, cell.y, cell.z);
    if (m->material) {
      m->material->color = fs::Color(cell.r, cell.g, cell.b);
      m->material->emissive = fs::Color(cell.r, cell.g, cell.b);
      m->material->emissiveIntensity = 0.95;
    }
  }
  if (pe_scene.aux_mesh) {
    const bool mag_on = (sim.config().magnet_strength_mt > 1.0);
    pe_scene.aux_mesh->visible = mag_on;
    pe_scene.aux_mesh->position.set(sim.config().magnet_x, sim.config().magnet_y, 0.28);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    if (!sim.lastSummary().imploded) {
      for (const auto& ray : sim.beams()) {
        const float r = (ray.gun == 0) ? 1.0f : 0.15f;
        const float g = (ray.gun == 1) ? 1.0f : 0.15f;
        const float b = (ray.gun == 2) ? 1.0f : 0.20f;
        for (const auto& pt : ray.points) {
          pos.push_back(static_cast<float>(pt[0]));
          pos.push_back(static_cast<float>(pt[1]));
          pos.push_back(static_cast<float>(pt[2]));
          col.push_back(r); col.push_back(g); col.push_back(b);
        }
      }
    } else {
      for (const auto& sh : sim.shards()) {
        pos.push_back(static_cast<float>(sh.x));
        pos.push_back(static_cast<float>(sh.y));
        pos.push_back(static_cast<float>(sh.z));
        col.push_back(0.62f); col.push_back(0.90f); col.push_back(1.00f);
      }
    }
    if (pos.empty()) { pos = {0.0f, 0.0f, 0.0f}; col = {0.4f, 0.9f, 1.0f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Material Simulator 7.0 3D Scenes (Scenes 69..77 -> 78 total PE 3D scenes!)
// ============================================================================

// Scene 69: Drag & Drop 3D CAD (STL/OBJ) Automatic Voxel Discretization & 6-DOF Fracture
GenericNodeBlockPeScene buildCadDropFracturePEScene(const CadDropFracture3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_cad_drop_fracture_69", 0.56, 0.36, 0.68, 0.0, 0.0, 0.0);
  auto tex = proceduralMilledMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.55, 0.65, 0.0, 0.24);
  for (int i = 0; i < 160; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x64748bu);
    mp.map = tex;
    mp.shininess = 95.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), mat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncCadDropFracturePEScene(out, sim);
  return out;
}

void syncCadDropFracturePEScene(GenericNodeBlockPeScene& pe_scene, const CadDropFracture3DSolver& sim) {
  const auto& vox = sim.voxels();
  const double sy = std::max(50.0, sim.summary().yield_mpa);
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < vox.size()) {
      const auto& v = vox[i];
      m->visible = true;
      m->position.set(v.x, v.y, v.z);
      m->rotation.set(v.rx, v.ry, v.rz);
      const double sz = std::max(0.015, v.half_size * 1.92);
      m->scale.set(sz, sz, sz);
      if (m->material) {
        const double u = std::clamp(v.stress_mpa / sy, 0.0, 1.2);
        const fs::Color base = v.fixed_support ? fs::Color(0x38bdf8u) : fs::Color(0x64748bu);
        m->material->color = fs::Color(base).lerp(fs::Color(v.detached ? 0xef4444u : 0xf59e0bu), std::min(1.0, u));
        m->material->emissive = fs::Color(v.detached ? 0xdc2626u : 0xf97316u);
        m->material->emissiveIntensity = v.detached ? 0.95 : (v.damage_01 * 0.90);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 70: Interactive 3D Building, Timber Izba Log Cabin, RC Cantilever Balcony & Eurocode 7 Piles
GenericNodeBlockPeScene buildBuildingIzbaCollapsePEScene(const BuildingIzbaCollapse3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_building_izba_collapse_70", 5.8, 4.4, 7.6, 0.2, 1.6, 0.0);
  auto conc_tex = proceduralConcreteMasonryTexture();
  auto wood_tex = proceduralTimberGrainTexture();
  // Translucent soil layer below y = 0.0 showing embedded Eurocode 7 piles
  fs::MaterialParams soil_mp{};
  soil_mp.color = fs::Color(0x4a3b2cu);
  soil_mp.transparent = true;
  soil_mp.opacity = 0.42;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(8.5, 2.2, 5.2), fs::phong(soil_mp));
  out.aux_mesh->position.set(0.0, -1.12, 0.0);
  out.scene->add(out.aux_mesh);

  for (int i = 0; i < 96; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x94a3b8u);
    mp.map = (sim.config().system == BuildingSystemType::TimberIzbaLogCabin) ? wood_tex : conc_tex;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(mp));
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncBuildingIzbaCollapsePEScene(out, sim);
  return out;
}

void syncBuildingIzbaCollapsePEScene(GenericNodeBlockPeScene& pe_scene, const BuildingIzbaCollapse3DSolver& sim) {
  const auto& blks = sim.blocks();
  const bool is_wood = (sim.config().system == BuildingSystemType::TimberIzbaLogCabin);
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < blks.size() && !blks[i].removed_by_user) {
      const auto& b = blks[i];
      m->visible = true;
      m->position.set(b.x, b.y, b.z);
      m->rotation.set(b.rx, b.ry, b.rz);
      m->scale.set(std::max(0.05, b.sx), std::max(0.05, b.sy), std::max(0.05, b.sz));
      if (m->material) {
        const std::uint32_t sf_col = safetyFactorToHexColor(b.safety_factor, b.collapsed);
        const fs::Color base = (b.kind == 0) ? fs::Color(0x38bdf8u)
            : (is_wood ? fs::Color(0xb45309u) : (b.kind == 2 ? fs::Color(0x94a3b8u) : fs::Color(0xc2410cu)));
        m->material->color = fs::Color(base).lerp(fs::Color(sf_col), b.collapsed ? 0.92 : 0.45);
        m->material->emissive = fs::Color(b.collapsed ? 0xef4444u : 0xf59e0bu);
        m->material->emissiveIntensity = b.collapsed ? 0.85 : (b.damage_01 * 0.75);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 71: Universal 500-Ton Hydraulic Press & Crash Chamber (Prince Rupert Glass / 96 Shards!)
GenericNodeBlockPeScene buildHydraulicPressCrashPEScene(const HydraulicPressCrash3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_hydraulic_press_500t_71", 0.56, 0.34, 0.72, 0.0, 0.14, 0.0);
  auto metal_tex = proceduralBrushedMetalTexture();
  auto pbr = createPbrClearcoatSssPatch(0.70, 0.75, 0.0, 0.20);

  // [0]=Heavy Steel Anvil, [1]=Left Column, [2]=Right Column, [3]=Upper Press Crown, [4]=Moving 500t Hydraulic Ram, [5]=Specimen
  auto addPart = [&](double sx, double sy, double sz, std::uint32_t hex) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(hex);
    mp.map = metal_tex;
    mp.shininess = 110.0;
    auto mat = fs::phong(mp);
    mat->patch = pbr;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(sx, sy, sz), mat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  };
  addPart(0.52, 0.06, 0.36, 0x334155u);  // Anvil base
  addPart(0.05, 0.52, 0.05, 0x475569u);  // Left column
  addPart(0.05, 0.52, 0.05, 0x475569u);  // Right column
  addPart(0.54, 0.07, 0.32, 0x1e293bu);  // Crown
  addPart(0.24, 0.06, 0.24, 0xf59e0bu);  // Moving hydraulic ram platen
  addPart(0.16, 0.14, 0.16, 0x38bdf8u);  // Crushable specimen

  out.meshes[0]->position.set(0.0, -0.03, 0.0);
  out.meshes[1]->position.set(-0.22, 0.23, 0.0);
  out.meshes[2]->position.set(0.22, 0.23, 0.0);
  out.meshes[3]->position.set(0.0, 0.48, 0.0);

  auto bg = fs::make<fs::BufferGeometry>();
  bg->setAttribute("position", fs::attr(std::vector<float>{0.0f, 0.08f, 0.0f}, 3));
  bg->setAttribute("color", fs::attr(std::vector<float>{0.5f, 0.9f, 1.0f}, 3));
  out.cloud = fs::make<fs::Points>(bg, createLitSphereParticlesMaterial(11.0, 1.75, "press_explosion_shards"));
  out.scene->add(out.cloud);

  syncHydraulicPressCrashPEScene(out, sim);
  return out;
}

void syncHydraulicPressCrashPEScene(GenericNodeBlockPeScene& pe_scene, const HydraulicPressCrash3DSolver& sim) {
  const auto& s = sim.summary();
  const double spec_h = std::max(0.025, 0.14 * (1.0 - s.compression_01));
  if (pe_scene.meshes.size() >= 6) {
    pe_scene.meshes[4]->position.set(0.0, spec_h + 0.03, 0.0);
    auto& sp = pe_scene.meshes[5];
    sp->visible = (s.active_shards == 0);
    sp->position.set(0.0, spec_h * 0.5, 0.0);
    sp->scale.set(s.radial_bulge_ratio, std::max(0.18, 1.0 - s.compression_01), s.radial_bulge_ratio);
    if (sp->material) {
      const double hot = std::clamp((s.peak_temp_c - 40.0) / 380.0, 0.0, 1.0);
      sp->material->color = fs::Color(0x38bdf8u).lerp(fs::Color(0xef4444u), std::max(hot, s.compression_01));
      sp->material->emissive = fs::Color(0xff5518u);
      sp->material->emissiveIntensity = hot * 1.25;
    }
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& f : sim.fragments()) {
      if (!f.active) continue;
      pos.push_back(static_cast<float>(f.x));
      pos.push_back(static_cast<float>(f.y));
      pos.push_back(static_cast<float>(f.z));
      const bool glass = (sim.config().specimen == PressSpecimenType::TemperedGlassRupert);
      col.push_back(glass ? 0.55f : 1.0f);
      col.push_back(glass ? 0.92f : 0.48f);
      col.push_back(glass ? 1.00f : 0.14f);
    }
    if (pos.empty()) { pos = {0.0f, -5.0f, 0.0f}; col = {0.0f, 0.0f, 0.0f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 72: Full 3D Main Battle Tank X-Ray Ballistics & Internal Module Lethality
GenericNodeBlockPeScene buildTankXrayBallisticsPEScene(const TankXrayBallistics3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_tank_xray_ballistics_72", -3.8, 2.3, 4.4, -0.2, 0.85, 0.0);
  auto carbon_tex = proceduralCarbonFiberTexture();
  for (int i = 0; i < 18; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x334155u);
    mp.map = carbon_tex;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Incoming APFSDS / ATGM dart
  fs::MaterialParams pmp{};
  pmp.color = fs::Color(0xfacc15u);
  pmp.emissive = fs::Color(0xff6b00u);
  pmp.emissiveIntensity = 1.6;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.45, 0.06, 0.06), fs::phong(pmp));
  out.scene->add(out.aux_mesh);

  auto bg = fs::make<fs::BufferGeometry>();
  bg->setAttribute("position", fs::attr(std::vector<float>{0.0f, -5.0f, 0.0f}, 3));
  bg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.45f, 0.1f}, 3));
  out.cloud = fs::make<fs::Points>(bg, createLitSphereParticlesMaterial(11.0, 2.1, "tank_spall_rays"));
  out.scene->add(out.cloud);

  syncTankXrayBallisticsPEScene(out, sim);
  return out;
}

void syncTankXrayBallisticsPEScene(GenericNodeBlockPeScene& pe_scene, const TankXrayBallistics3DSolver& sim) {
  const auto& mods = sim.modules();
  const auto& s = sim.summary();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < mods.size()) {
      const auto& md = mods[i];
      m->visible = true;
      const double lift = (md.name.find("Turret") != std::string::npos) ? s.turret_lift_m : 0.0;
      m->position.set(md.x, md.y + lift, md.z);
      m->scale.set(md.sx, md.sy, md.sz);
      if (m->material) {
        if (md.kind == 0) {
          // Translucent X-Ray outer armor shell so internal modules shine through!
          m->material->transparent = true;
          m->material->opacity = 0.28;
          m->material->color = fs::Color(0x38bdf8u);
          m->material->emissive = fs::Color(0x0284c7u);
          m->material->emissiveIntensity = 0.25;
        } else if (md.kind == 5) {
          m->material->transparent = false;
          m->material->opacity = 1.0;
          m->material->color = fs::Color(md.destroyed ? 0xef4444u : 0x22c55eu);
          m->material->emissive = fs::Color(0xff5500u);
          m->material->emissiveIntensity = md.destroyed ? 1.4 : 0.1;
        } else {
          m->material->transparent = false;
          m->material->opacity = 1.0;
          const std::uint32_t base = (md.kind == 1) ? 0xf59e0bu : (md.kind == 2 ? 0x60a5fau : (md.kind == 3 ? 0x10b981u : 0xc084fcu));
          m->material->color = fs::Color(md.hit ? 0xef4444u : base);
          m->material->emissive = fs::Color(md.destroyed ? 0xff2200u : base);
          m->material->emissiveIntensity = md.destroyed ? 1.75 : (md.hit ? 1.15 : 0.45);
        }
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.aux_mesh) {
    pe_scene.aux_mesh->position.set(s.proj_x, s.proj_y, s.proj_z);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& sp : sim.spallRays()) {
      if (!sp.active) continue;
      pos.push_back(static_cast<float>(sp.x));
      pos.push_back(static_cast<float>(sp.y));
      pos.push_back(static_cast<float>(sp.z));
      const float h = static_cast<float>(std::clamp((sp.temp_k - 600.0) / 1400.0, 0.0, 1.0));
      col.push_back(1.0f); col.push_back(0.25f + 0.65f * h); col.push_back(0.08f + 0.35f * h);
    }
    if (pos.empty()) { pos = {0.0f, -5.0f, 0.0f}; col = {0.0f, 0.0f, 0.0f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 73: 3D Multi-Layer Asphalt Pavement, Frost-Thaw Heave & Heavy 240t Convoy
GenericNodeBlockPeScene buildAsphaltFrostConvoyPEScene(const AsphaltFrostConvoy3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_asphalt_frost_convoy_73", 4.2, 2.8, 5.2, 0.0, 0.35, 0.0);
  auto asp_tex = proceduralAsphaltAggregateTexture();

  // Sub-layers cutaway (Crushed stone base + Sand subbase + Water-saturated subgrade soil)
  auto addSubLayer = [&](double y, double sy, std::uint32_t hex) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(hex);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(9.2, sy, 3.1), fs::phong(mp));
    m->position.set(0.0, y, 0.0);
    out.scene->add(m);
  };
  addSubLayer(-0.18, 0.22, 0x64748bu);  // Crushed stone base
  addSubLayer(-0.42, 0.26, 0xb45309u);  // Sand subbase
  addSubLayer(-0.72, 0.34, 0x3f2e21u);  // Saturated subgrade clay

  // 96 deformable asphalt surface tiles
  for (int i = 0; i < 96; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x334155u);
    mp.map = asp_tex;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.54, 0.10, 0.48), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  // Heavy convoy tractor/hauler body
  fs::MaterialParams vmp{};
  vmp.color = fs::Color(0xf59e0bu);
  vmp.emissive = fs::Color(0xd97706u);
  vmp.emissiveIntensity = 0.25;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(2.3, 0.92, 1.85), fs::phong(vmp));
  out.scene->add(out.aux_mesh);

  auto bg = fs::make<fs::BufferGeometry>();
  bg->setAttribute("position", fs::attr(std::vector<float>{0.0f, -5.0f, 0.0f}, 3));
  bg->setAttribute("color", fs::attr(std::vector<float>{0.8f, 0.5f, 0.2f}, 3));
  out.cloud = fs::make<fs::Points>(bg, createLitSphereParticlesMaterial(9.0, 1.2, "asphalt_spall_chips"));
  out.scene->add(out.cloud);

  syncAsphaltFrostConvoyPEScene(out, sim);
  return out;
}

void syncAsphaltFrostConvoyPEScene(GenericNodeBlockPeScene& pe_scene, const AsphaltFrostConvoy3DSolver& sim) {
  const auto& tiles = sim.tiles();
  const std::size_t n = std::min(tiles.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& t = tiles[i];
    auto& m = pe_scene.meshes[i];
    const double dy = (t.frost_heave_mm - t.rut_depth_mm) * 0.0022;
    m->position.set(t.x, dy, t.z);
    if (m->material) {
      const fs::Color cold_or_base = (t.temp_c < 0.0) ? fs::Color(0x60a5fau) : fs::Color(0x334155u);
      m->material->color = fs::Color(cold_or_base).lerp(
          fs::Color(t.pothole_spalled ? 0xef4444u : 0xf59e0bu), t.alligator_damage_01);
      m->material->emissive = fs::Color(0xdc2626u);
      m->material->emissiveIntensity = t.pothole_spalled ? 0.85 : (t.alligator_damage_01 * 0.35);
    }
  }
  if (pe_scene.aux_mesh) {
    pe_scene.aux_mesh->position.set(sim.summary().vehicle_x_m, 0.56, 0.0);
  }
  if (pe_scene.cloud) {
    std::vector<float> pos, col;
    for (const auto& ch : sim.chips()) {
      if (!ch.active) continue;
      pos.push_back(static_cast<float>(ch.x));
      pos.push_back(static_cast<float>(ch.y));
      pos.push_back(static_cast<float>(ch.z));
      col.push_back(0.95f); col.push_back(0.55f); col.push_back(0.20f);
    }
    if (pos.empty()) { pos = {0.0f, -5.0f, 0.0f}; col = {0.0f, 0.0f, 0.0f}; }
    auto g = fs::make<fs::BufferGeometry>();
    g->setAttribute("position", fs::attr(std::move(pos), 3));
    g->setAttribute("color", fs::attr(std::move(col), 3));
    pe_scene.cloud->geometry = g;
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 74: 3D XPBD Soft Bodies (Kevlar Weave / 7-Strand Wire Rope Snap / Paper Tear / Rubber / 5-Material Contrast)
GenericNodeBlockPeScene buildSoftFiberRopePaperPEScene(const SoftFiberRopePaper3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_soft_fiber_rope_paper_74", 1.15, 0.72, 1.48, 0.0, 0.0, 0.0);
  auto weave = proceduralCarbonFiberTexture();
  for (int i = 0; i < 100; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0xfacc15u);
    mp.map = weave;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.065, 0.065, 0.04), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncSoftFiberRopePaperPEScene(out, sim);
  return out;
}

void syncSoftFiberRopePaperPEScene(GenericNodeBlockPeScene& pe_scene, const SoftFiberRopePaper3DSolver& sim) {
  const auto& nds = sim.nodes();
  static constexpr std::uint32_t kMatPalette[7] = {
      0x38bdf8u, 0x334155u, 0xf8fafcu, 0x94a3b8u, 0xfacc15u, 0x22c55eu, 0xf97316u};
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < nds.size()) {
      const auto& n = nds[i];
      m->visible = true;
      m->position.set(n.x, n.y, n.z);
      if (m->material) {
        const fs::Color base(kMatPalette[std::clamp(n.group, 0, 6)]);
        const double u = std::clamp(n.stress_mpa / 1200.0, 0.0, 1.0);
        m->material->color = fs::Color(base).lerp(fs::Color(n.torn ? 0xef4444u : 0xf97316u), n.torn ? 0.92 : u * 0.65);
        m->material->emissive = fs::Color(n.torn ? 0xdc2626u : 0xf59e0bu);
        m->material->emissiveIntensity = n.torn ? 1.15 : (u * 0.6);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 75: Working 3D Electrophysical & Quantum Devices (Motor / Laser / MOSFET / YBCO Meissner)
GenericNodeBlockPeScene buildEmLaserQuantumPEScene(const EmLaserQuantum3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_em_laser_quantum_75", 0.56, 0.36, 0.72, 0.0, 0.02, 0.0);
  // Central device body / magnet track / silicon substrate
  fs::MaterialParams bmp{};
  bmp.color = fs::Color(0x1e293bu);
  bmp.map = proceduralBrushedMetalTexture();
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.08, 0.42), fs::phong(bmp));
  out.aux_mesh->position.set(0.0, -0.14, 0.0);
  out.scene->add(out.aux_mesh);

  for (int i = 0; i < 64; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.emissive = fs::Color(0x0ea5e9u);
    mp.emissiveIntensity = 0.85;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.036, 0.036, 0.036), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncEmLaserQuantumPEScene(out, sim);
  return out;
}

void syncEmLaserQuantumPEScene(GenericNodeBlockPeScene& pe_scene, const EmLaserQuantum3DSolver& sim) {
  const auto& nds = sim.nodes();
  const std::size_t n = std::min(nds.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nds[i];
    auto& m = pe_scene.meshes[i];
    m->visible = true;
    m->position.set(nd.x, nd.y, nd.z);
    if (m->material) {
      const double hot = std::clamp((nd.temp_k - 350.0) / 1400.0, 0.0, 1.0);
      const fs::Color col = (nd.kind == 0) ? fs::Color(0x64748bu).lerp(fs::Color(0xff4d18u), hot)
                          : (nd.kind == 1 ? fs::Color(0x38bdf8u).lerp(fs::Color(0xfacc15u), nd.intensity)
                                          : fs::Color(0x22c55eu).lerp(fs::Color(0xc084fcu), nd.intensity));
      m->material->color = col;
      m->material->emissive = col;
      m->material->emissiveIntensity = 0.45 + 1.15 * std::max(hot, nd.intensity);
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 76: Side-by-Side Realtime vs Exact h-Adaptive Mesh Convergence 3D Heatmap
GenericNodeBlockPeScene buildAdaptiveExactComparePEScene(const AdaptiveExactCompareSolver& sim) {
  auto out = makeStudioBaseScene("ms_adaptive_exact_compare_76", 0.65, 0.42, 0.92, 0.0, 0.05, 0.0);
  for (int i = 0; i < 48; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x22c55eu);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.095, 0.075, 0.08), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncAdaptiveExactComparePEScene(out, sim);
  return out;
}

void syncAdaptiveExactComparePEScene(GenericNodeBlockPeScene& pe_scene, const AdaptiveExactCompareSolver& sim) {
  const auto& cells = sim.cells();
  const std::size_t n = std::min(cells.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& c = cells[i];
    auto& m = pe_scene.meshes[i];
    const double u = std::clamp(c.local_error_pct / 10.0, 0.0, 1.0);
    m->visible = true;
    m->position.set(c.x, c.y, u * 0.16);
    m->scale.set(1.0, 1.0, 0.5 + 2.2 * u);
    if (m->material) {
      m->material->color = fs::Color(0x0ea5e9u).lerp(fs::Color(0xef4444u), u);
      m->material->emissive = fs::Color(0xf97316u);
      m->material->emissiveIntensity = 0.20 + 0.95 * u;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 77: DriveSim `*.fspatch.json` 3D Map Editor & Coupled Material Destruction
GenericNodeBlockPeScene buildDriveSimMapEditorPEScene(const DriveSimMapEditorBridge& sim) {
  auto out = makeStudioBaseScene("ms_drivesim_map_editor_77", 4.6, 3.6, 5.8, 0.0, 0.35, 0.0);
  auto asp_tex = proceduralAsphaltAggregateTexture();
  for (int i = 0; i < 64; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x64748bu);
    mp.map = asp_tex;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(mp));
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncDriveSimMapEditorPEScene(out, sim);
  return out;
}

void syncDriveSimMapEditorPEScene(GenericNodeBlockPeScene& pe_scene, const DriveSimMapEditorBridge& sim) {
  const auto& ents = sim.entities();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < ents.size() && !ents[i].hidden) {
      const auto& e = ents[i];
      m->visible = true;
      m->position.set(e.x, e.y, e.z);
      m->scale.set(std::max(0.1, e.sx), std::max(0.06, e.sy), std::max(0.1, e.sz));
      if (m->material) {
        std::uint32_t base = 0x334155u;
        if (e.kind == MapEntityKind::BridgeSpan) base = 0x38bdf8u;
        else if (e.kind == MapEntityKind::BuildingBlock) base = 0xc2410cu;
        else if (e.kind == MapEntityKind::TerrainTile) base = (e.material.find("Water") != std::string::npos) ? 0x0284c7u : 0x365314u;
        else if (e.kind == MapEntityKind::TreeProp) base = 0x16a34au;
        else if (e.kind == MapEntityKind::TrafficObject) base = 0xfacc15u;
        m->material->color = fs::Color(base).lerp(fs::Color(0xef4444u), e.damage_01);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = e.destroyed ? 1.1 : (e.damage_01 * 0.5);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// --- Material Simulator 8.0 Live 3D Progressive Engine Scenes (78..85 -> 86 Total!) ---

// Scene 78: True 3D Sparse CSR Tet4/Tet10 FEM + Modal Eigenmode Visualization
GenericNodeBlockPeScene buildSparseFemModal3DPEScene(const SparseFemModal3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_sparse_fem_modal_78", 0.95, 0.55, 1.15, 0.30, 0.06, 0.04);
  auto milled = proceduralMilledMetalTexture();
  const std::size_t n = std::min<std::size_t>(sim.nodes().size(), 96);
  for (std::size_t i = 0; i < n; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.map = milled;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.055, 0.045, 0.045), fs::phong(mp));
    m->castShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncSparseFemModal3DPEScene(out, sim, 0.0);
  return out;
}

void syncSparseFemModal3DPEScene(GenericNodeBlockPeScene& pe_scene, const SparseFemModal3DSolver& sim, double modal_phase) {
  const auto& nds = sim.nodes();
  const double peak_vm = std::max(10.0, sim.summary().max_von_mises_mpa);
  const double s_amp = 0.045 * std::sin(modal_phase);
  const std::size_t n = std::min(nds.size(), pe_scene.meshes.size());
  for (std::size_t i = 0; i < n; ++i) {
    const auto& nd = nds[i];
    auto& m = pe_scene.meshes[i];
    m->visible = true;
    m->position.set(nd.x + nd.ux * 25.0 + nd.mode1_x * s_amp,
                    nd.y + nd.uy * 25.0 + nd.mode1_y * s_amp,
                    nd.z + nd.uz * 25.0 + nd.mode1_z * s_amp);
    if (m->material) {
      const double u = std::clamp(nd.von_mises_mpa / peak_vm, 0.0, 1.0);
      m->material->color = nd.fixed ? fs::Color(0x94a3b8u) : fs::Color(0x0ea5e9u).lerp(fs::Color(0xef4444u), u);
      m->material->emissive = fs::Color(0xf97316u);
      m->material->emissiveIntensity = 0.15 + 0.85 * u;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 79: Unified 2-Way Coupled 3D Destruction Sandbox ("Everything Breaks Everything")
GenericNodeBlockPeScene buildUnifiedDestruction3DPEScene(const UnifiedDestructionSandbox3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_unified_destruction_79", 3.6, 2.4, 4.6, 0.0, 0.85, 0.0);
  auto glass_tex = proceduralGlassMicrocrackTexture();
  auto brick_tex = proceduralConcreteMasonryTexture();
  auto wet_tex = proceduralWetIceReflectionTexture();
  for (int i = 0; i < 110; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.map = (i < 20) ? glass_tex : ((i < 38) ? brick_tex : wet_tex);
    mp.transparent = (i < 20);
    mp.opacity = (i < 20) ? 0.72 : 1.0;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(mp));
    m->castShadow = true;
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncUnifiedDestruction3DPEScene(out, sim);
  return out;
}

void syncUnifiedDestruction3DPEScene(GenericNodeBlockPeScene& pe_scene, const UnifiedDestructionSandbox3DSolver& sim) {
  const auto& acts = sim.actors();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < acts.size()) {
      const auto& a = acts[i];
      m->visible = true;
      m->position.set(a.x, a.y, a.z);
      m->scale.set(a.sx, a.sy, a.sz);
      if (m->material) {
        std::uint32_t col = 0x94a3b8u;
        if (a.kind == ArenaActorKind::TemperedGlassShard) col = a.fractured ? 0x7dd3fcu : 0xbae6fdu;
        else if (a.kind == ArenaActorKind::BrickMasonryBlock) col = 0xb45309u;
        else if (a.kind == ArenaActorKind::TimberIzbaLog) col = 0xa16207u;
        else if (a.kind == ArenaActorKind::SteelIBeam) col = 0x64748bu;
        else if (a.kind == ArenaActorKind::XpbdRubberNode) col = 0x22c55eu;
        else if (a.kind == ArenaActorKind::SphWaterParticle) col = 0x0284c7u;
        else if (a.kind == ArenaActorKind::DestructorImpactor) col = 0xf59e0bu;
        m->material->color = fs::Color(col).lerp(fs::Color(0xef4444u), a.damage * 0.65);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = a.fractured ? 0.65 : 0.08;
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 80: Structural Engineering Code-Check CAD & 3D Rebar Cage (EC2/EC3/EC5/EC7)
GenericNodeBlockPeScene buildStructuralCodeCheckPEScene(const StructuralCodeCheckCad3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_structural_codecheck_80", 4.5, 2.2, 5.2, 0.0, 0.35, 0.0);
  fs::MaterialParams cmp{};
  cmp.color = fs::Color(0x94a3b8u);
  cmp.map = proceduralRebarConcreteTexture();
  cmp.transparent = true;
  cmp.opacity = 0.42;
  out.aux_mesh = fs::make<fs::Mesh>(fs::boxGeometry(6.0, 0.28, 2.0), fs::phong(cmp));
  out.aux_mesh->position.set(0.0, 0.14, 0.0);
  out.scene->add(out.aux_mesh);

  for (int i = 0; i < 40; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0xf97316u);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 0.03, 0.03), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncStructuralCodeCheckPEScene(out, sim);
  return out;
}

void syncStructuralCodeCheckPEScene(GenericNodeBlockPeScene& pe_scene, const StructuralCodeCheckCad3DSolver& sim) {
  const auto& bars = sim.rebarCage();
  const bool pass = sim.result().code_passed;
  if (pe_scene.aux_mesh && pe_scene.aux_mesh->material) {
    pe_scene.aux_mesh->material->color = fs::Color(pass ? 0x38bdf8u : 0xef4444u);
  }
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < bars.size()) {
      const auto& b = bars[i];
      m->visible = true;
      m->position.set(0.5 * (b.x0 + b.x1), 0.5 * (b.y0 + b.y1), 0.5 * (b.z0 + b.z1));
      const double lx = std::max(0.025, std::abs(b.x1 - b.x0));
      const double ly = std::max(0.025, std::abs(b.y1 - b.y0));
      const double lz = std::max(0.025, std::abs(b.z1 - b.z0));
      m->scale.set(lx, ly, lz);
      if (m->material) {
        m->material->color = fs::Color(b.is_stirrup ? 0xfacc15u : (pass ? 0x22c55eu : 0xef4444u));
        m->material->emissive = m->material->color;
        m->material->emissiveIntensity = 0.35;
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 81: Full-Vehicle 3D Chassis Subframe, Suspension Fatigue & Euro-NCAP Crash
GenericNodeBlockPeScene buildVehicleChassisFatiguePEScene(const VehicleChassisFatigue3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_vehicle_chassis_81", 3.6, 2.0, 4.2, 0.0, 0.75, 0.0);
  auto metal = proceduralBrushedMetalTexture();
  for (int i = 0; i < 28; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.map = metal;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncVehicleChassisFatiguePEScene(out, sim);
  return out;
}

void syncVehicleChassisFatiguePEScene(GenericNodeBlockPeScene& pe_scene, const VehicleChassisFatigue3DSolver& sim) {
  const auto& mems = sim.members();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < mems.size()) {
      const auto& mb = mems[i];
      m->visible = true;
      m->position.set(0.5 * (mb.x0 + mb.x1), 0.5 * (mb.y0 + mb.y1), 0.5 * (mb.z0 + mb.z1));
      m->scale.set(std::max(0.08, std::abs(mb.x1 - mb.x0)),
                   std::max(0.08, std::abs(mb.y1 - mb.y0)),
                   std::max(0.08, std::abs(mb.z1 - mb.z0)));
      if (m->material) {
        const double u = std::clamp(mb.stress_mpa / 650.0, 0.0, 1.0);
        m->material->color = mb.buckled ? fs::Color(0xef4444u) : fs::Color(0x38bdf8u).lerp(fs::Color(0xf97316u), u);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = mb.buckled ? 0.95 : (0.15 + 0.45 * u);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 82: Full-Scale Megastructures & Geomechanics (Skyscraper TMD, Arch Dam, TBM, Tacoma Flutter)
GenericNodeBlockPeScene buildMegastructuresGeomechPEScene(const MegastructuresGeomech3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_megastructures_82", 5.2, 3.4, 6.4, 0.0, 1.6, 0.0);
  auto conc = proceduralConcreteMasonryTexture();
  for (int i = 0; i < 60; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x64748bu);
    mp.map = conc;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.24, 0.42), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncMegastructuresGeomechPEScene(out, sim);
  return out;
}

void syncMegastructuresGeomechPEScene(GenericNodeBlockPeScene& pe_scene, const MegastructuresGeomech3DSolver& sim) {
  const auto& nds = sim.nodes();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < nds.size()) {
      const auto& nd = nds[i];
      m->visible = true;
      m->position.set(nd.x + nd.dx, nd.y + nd.dy, nd.z + nd.dz);
      if (m->material) {
        const double u = std::clamp(nd.stress_or_grad / 100.0, 0.0, 1.0);
        m->material->color = nd.damaged ? fs::Color(0xef4444u) : fs::Color(0x38bdf8u).lerp(fs::Color(0xf59e0bu), u);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = nd.damaged ? 0.95 : (0.12 + 0.45 * u);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 83: Deep-Sea Implosion, Naval UNDEX, Rocket Nozzle Regen Plume & Turbofan Bird-Strike
GenericNodeBlockPeScene buildNavalAerospaceExtremePEScene(const NavalAerospaceExtreme3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_naval_aerospace_83", 3.4, 2.1, 4.2, 0.0, 0.25, 0.0);
  auto cfrp = proceduralCarbonFiberTexture();
  for (int i = 0; i < 40; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    mp.map = cfrp;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.24, 0.24), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncNavalAerospaceExtremePEScene(out, sim);
  return out;
}

void syncNavalAerospaceExtremePEScene(GenericNodeBlockPeScene& pe_scene, const NavalAerospaceExtreme3DSolver& sim) {
  const auto& els = sim.elements();
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < els.size()) {
      const auto& e = els[i];
      m->visible = true;
      m->position.set(e.x, e.y, e.z);
      if (m->material) {
        m->material->color = e.ruptured ? fs::Color(0xff4d18u) : fs::Color(0x0ea5e9u).lerp(fs::Color(0xfacc15u), e.field_01);
        m->material->emissive = m->material->color;
        m->material->emissiveIntensity = e.ruptured ? 1.15 : (0.25 + 0.65 * e.field_01);
      }
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 84: Quantum Split-Step TDSE, 3D FDTD Stealth RCS & 4x4 Li-Ion 18650 Thermal Runaway Pack
GenericNodeBlockPeScene buildQuantumTdseFdtdBatteryPEScene(const QuantumTdseFdtdBattery3DSolver& sim) {
  auto out = makeStudioBaseScene("ms_quantum_tdse_bat_84", 2.8, 1.8, 3.4, 0.0, 0.45, 0.0);
  for (int i = 0; i < 64; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x38bdf8u);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.11, 0.28, 0.11), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncQuantumTdseFdtdBatteryPEScene(out, sim);
  return out;
}

void syncQuantumTdseFdtdBatteryPEScene(GenericNodeBlockPeScene& pe_scene, const QuantumTdseFdtdBattery3DSolver& sim) {
  const auto mode = sim.config().mode;
  if (mode == QuantumEmBatteryMode::LiIon18650RunawayCascade) {
    const auto& cells = sim.batteryCells();
    for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
      auto& m = pe_scene.meshes[i];
      if (i < cells.size()) {
        const auto& c = cells[i];
        m->visible = true;
        m->position.set(-0.6 + 0.4 * c.col, 0.35, -0.6 + 0.4 * c.row);
        m->scale.set(1.8, 2.2, 1.8);
        if (m->material) {
          const double h = std::clamp((c.temp_c - 25.0) / 600.0, 0.0, 1.0);
          m->material->color = fs::Color(0x22c55eu).lerp(fs::Color(0xff3b18u), h);
          m->material->emissive = fs::Color(0xff6b00u);
          m->material->emissiveIntensity = c.runaway ? 1.45 : (0.15 + 0.8 * h);
        }
      } else {
        m->visible = false;
      }
    }
  } else {
    const auto& vals = (mode == QuantumEmBatteryMode::MaxwellFdtdStealthRcs) ? sim.emFieldEz() : sim.probDensity();
    const std::size_t n = std::min<std::size_t>(pe_scene.meshes.size(), vals.size());
    for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
      auto& m = pe_scene.meshes[i];
      if (i < n) {
        const std::size_t src = (i * vals.size()) / n;
        const double v = vals[src];
        m->visible = true;
        const double x = -2.2 + 4.4 * static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, n - 1));
        const double h = std::clamp(std::abs(v) * 2.4, 0.06, 2.4);
        m->position.set(x, 0.15 + 0.45 * h, 0.0);
        m->scale.set(0.65, h * 3.0, 0.85);
        if (m->material) {
          const double u = std::clamp(std::abs(v) * 1.8, 0.0, 1.0);
          m->material->color = fs::Color(0x0ea5e9u).lerp(fs::Color(0xc084fcu), u);
          m->material->emissive = m->material->color;
          m->material->emissiveIntensity = 0.35 + 1.05 * u;
        }
      } else {
        m->visible = false;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 85: Lab Material Curve Calibration (Levenberg-Marquardt Exp vs Fitted 3D Surface)
GenericNodeBlockPeScene buildLabCurveFittingPEScene(const LabCurveFittingStudioSolver& sim) {
  auto out = makeStudioBaseScene("ms_lab_curve_fitting_85", 2.6, 1.6, 3.2, 0.0, 0.45, 0.0);
  for (int i = 0; i < 40; ++i) {
    fs::MaterialParams mp{};
    mp.color = fs::Color((i < 20) ? 0xfacc15u : 0x38bdf8u);
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(0.11, 0.11, 0.11), fs::phong(mp));
    out.scene->add(m);
    out.meshes.push_back(std::move(m));
  }
  syncLabCurveFittingPEScene(out, sim);
  return out;
}

void syncLabCurveFittingPEScene(GenericNodeBlockPeScene& pe_scene, const LabCurveFittingStudioSolver& sim) {
  const auto& pts = sim.points();
  double max_y = 1.0;
  for (const auto& p : pts) max_y = std::max(max_y, std::max(std::abs(p.y_exp), std::abs(p.y_model)));
  const std::size_t half = std::min<std::size_t>(20, pts.size());
  for (std::size_t i = 0; i < pe_scene.meshes.size(); ++i) {
    auto& m = pe_scene.meshes[i];
    if (i < half) {
      const double x = -1.6 + 3.2 * static_cast<double>(i) / static_cast<double>(std::max<std::size_t>(1, half - 1));
      const double y = 0.12 + 1.35 * (pts[i].y_exp / max_y);
      m->visible = true;
      m->position.set(x, y, -0.18);
    } else if (i >= 20 && (i - 20) < half) {
      const std::size_t k = i - 20;
      const double x = -1.6 + 3.2 * static_cast<double>(k) / static_cast<double>(std::max<std::size_t>(1, half - 1));
      const double y = 0.12 + 1.35 * (pts[k].y_model / max_y);
      m->visible = true;
      m->position.set(x, y, 0.18);
    } else {
      m->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

namespace {
void uploadTubeShellGeometry(fs::BufferGeometry& geo, const TubeShellMeshData& data) {
  if (data.positions.empty() || data.indices.empty()) return;
  std::vector<float> pos = data.positions;
  std::vector<float> col = data.colors;
  geo.setAttribute("position", fs::attr(std::move(pos), 3));
  geo.setAttribute("color", fs::attr(std::move(col), 3));
  geo.setIndex(data.indices);
  geo.computeVertexNormals();
  geo.computeBoundingSphere();
}
}  // namespace

// Scene 86: Thin-Walled Metal Tube Shell Mechanics (Real Deformable 32x24 Tubular Shell Mesh!)
MetalTubePeScene buildMetalTubeShell3DPEScene(const MetalTubeShell3DSolver& sim) {
  auto base = makeStudioBaseScene("ms_metal_tube_shell_86", 1.85, 1.35, 2.45, 0.25, 0.85, 0.0);
  MetalTubePeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;

  // Heavy industrial base clamp jaws holding bottom of tube at y = 0
  fs::MaterialParams cmp{};
  cmp.color = fs::Color(0x334155u);
  cmp.shininess = 48.0;
  cmp.specular = fs::Color(0x94a3b8u);
  out.base_clamp_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.46, 0.14, 0.46), fs::phong(cmp));
  out.base_clamp_mesh->position.set(0.0, 0.07, 0.0);
  out.base_clamp_mesh->castShadow = true;
  out.base_clamp_mesh->receiveShadow = true;
  out.scene->add(out.base_clamp_mesh);

  // Deformable double-sided thin-walled metallic shell mesh (shows hollow inside when torn open!)
  auto shell_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams smp{};
  smp.vertexColors = true;
  smp.side = fs::Side::Double;
  smp.specular = fs::Color(0xe2e8f0u);
  smp.shininess = 104.0;
  smp.name = "deformable_metal_tube_shell";
  out.tube_shell_mesh = fs::make<fs::Mesh>(shell_geo, fs::phong(smp));
  out.tube_shell_mesh->castShadow = true;
  out.tube_shell_mesh->receiveShadow = true;
  out.scene->add(out.tube_shell_mesh);

  // Active hydraulic loading actuator / lateral wedge indenter / axial platen
  fs::MaterialParams amp{};
  amp.color = fs::Color(0xf59e0bu);
  amp.emissive = fs::Color(0x92400eu);
  amp.emissiveIntensity = 0.35;
  amp.shininess = 72.0;
  out.actuator_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.10, 0.32), fs::phong(amp));
  out.actuator_mesh->castShadow = true;
  out.scene->add(out.actuator_mesh);

  // Glowing tear-crest ductile fracture sparks
  auto spark_geo = fs::make<fs::BufferGeometry>();
  std::vector<float> sp(24 * 3, 0.0f);
  std::vector<float> sc(24 * 3, 1.0f);
  spark_geo->setAttribute("position", fs::attr(std::move(sp), 3));
  spark_geo->setAttribute("color", fs::attr(std::move(sc), 3));
  fs::MaterialParams pmp{};
  pmp.vertexColors = true;
  auto pmat = fs::pointsMaterial(pmp);
  pmat->size = 7.5;
  pmat->sizeAttenuation = false;
  out.spark_cloud = fs::make<fs::Points>(spark_geo, pmat);
  out.spark_cloud->visible = false;
  out.scene->add(out.spark_cloud);

  syncMetalTubeShell3DPEScene(out, sim);
  return out;
}

void syncMetalTubeShell3DPEScene(MetalTubePeScene& pe_scene, const MetalTubeShell3DSolver& sim) {
  if (!pe_scene.tube_shell_mesh || !pe_scene.tube_shell_mesh->geometry) return;
  const auto data = sim.buildDeformedShellMesh(32, 24);
  uploadTubeShellGeometry(*pe_scene.tube_shell_mesh->geometry, data);

  const auto& rings = sim.rings();
  const auto& cfg = sim.config();
  const auto& sum = sim.summary();
  if (pe_scene.actuator_mesh && !rings.empty()) {
    if (cfg.mode == TubeLoadingMode::TransverseDentImpact) {
      const std::size_t mid = static_cast<std::size_t>(std::clamp(cfg.dent_height_frac, 0.15, 0.85) * static_cast<double>(rings.size() - 1));
      const auto& mr = rings[mid];
      pe_scene.actuator_mesh->scale.set(1.2, 0.7, 0.9);
      pe_scene.actuator_mesh->position.set(mr.cx - mr.radius_m - 0.14 + mr.dent_depth_m * 0.65, mr.cy, mr.cz);
      pe_scene.actuator_mesh->rotation.set(0.0, 0.0, 0.0);
    } else if (cfg.mode == TubeLoadingMode::AxialCrushConcertinaDiamond) {
      const auto& top = rings.back();
      pe_scene.actuator_mesh->scale.set(1.6, 1.0, 1.6);
      pe_scene.actuator_mesh->position.set(top.cx, top.cy + 0.06, top.cz);
      pe_scene.actuator_mesh->rotation.set(0.0, 0.0, 0.0);
    } else {
      const auto& top = rings.back();
      pe_scene.actuator_mesh->scale.set(0.85, 0.75, 0.85);
      pe_scene.actuator_mesh->position.set(top.cx, top.cy + 0.04, top.cz);
      pe_scene.actuator_mesh->rotation.set(0.0, top.twist_rad, -sum.max_kink_angle_deg * 3.14159265 / 180.0);
    }
  }

  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry && !rings.empty()) {
    pe_scene.spark_cloud->visible = sum.fractured_split;
    if (sum.fractured_split) {
      const std::size_t mid = static_cast<std::size_t>(std::clamp(cfg.dent_height_frac, 0.15, 0.85) * static_cast<double>(rings.size() - 1));
      const auto& mr = rings[mid];
      std::vector<float> sp;
      std::vector<float> sc;
      sp.reserve(24 * 3);
      sc.reserve(24 * 3);
      for (int k = 0; k < 24; ++k) {
        const double ang = 6.2831853 * static_cast<double>(k) / 24.0 + sum.sim_time_s * 3.0;
        const double rad = 0.06 + 0.24 * std::fmod(sum.sim_time_s * 1.9 + 0.13 * static_cast<double>(k), 1.0);
        sp.push_back(static_cast<float>(mr.cx + rad * std::cos(ang)));
        sp.push_back(static_cast<float>(mr.cy + 0.12 * std::sin(ang * 2.0) + 0.08 * rad));
        sp.push_back(static_cast<float>(mr.cz + rad * std::sin(ang)));
        sc.push_back(1.0f);
        sc.push_back(static_cast<float>(0.55 + 0.40 * (k % 2)));
        sc.push_back(0.18f);
      }
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 87: DriveSim Roadside Infrastructure Impact & Tube Destruction Range
DriveSimRoadsidePeScene buildDriveSimRoadsideImpactPEScene(const DriveSimRoadsideImpact3DSolver& sim) {
  auto base = makeStudioBaseScene("ms_drivesim_roadside_87", 3.6, 2.3, 5.2, 0.35, 1.35, 0.0);
  DriveSimRoadsidePeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;

  // DriveSim asphalt road deck + white shoulder line + granite curb
  {
    fs::MaterialParams rp{};
    rp.color = fs::Color(0x272d36u);
    rp.shininess = 18.0;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(12.0, 0.06, 4.6), fs::phong(rp));
    road->position.set(1.2, -0.02, 0.0);
    road->receiveShadow = true;
    out.scene->add(road);

    fs::MaterialParams lp{};
    lp.color = fs::Color(0xe2e8f0u);
    auto stripe = fs::make<fs::Mesh>(fs::boxGeometry(11.5, 0.07, 0.14), fs::phong(lp));
    stripe->position.set(1.2, -0.01, -0.85);
    out.scene->add(stripe);

    fs::MaterialParams kp{};
    kp.color = fs::Color(0x64748bu);
    auto curb = fs::make<fs::Mesh>(fs::boxGeometry(12.0, 0.14, 0.32), fs::phong(kp));
    curb->position.set(1.2, 0.04, 1.55);
    out.scene->add(curb);
  }

  // Foundation base collar at (0, 0, 0)
  fs::MaterialParams fmp{};
  fmp.color = fs::Color(0x94a3b8u);
  out.foundation_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.18, 0.22, 0.16, 12), fs::phong(fmp));
  out.foundation_mesh->position.set(0.0, 0.08, 0.0);
  out.foundation_mesh->castShadow = true;
  out.scene->add(out.foundation_mesh);

  // Deformable double-sided tubular pole mesh from DriveSimRoadsideImpact3DSolver
  auto pole_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams pmp{};
  pmp.vertexColors = true;
  pmp.side = fs::Side::Double;
  pmp.specular = fs::Color(0xf1f5f9u);
  pmp.shininess = 96.0;
  out.pole_shell_mesh = fs::make<fs::Mesh>(pole_geo, fs::phong(pmp));
  out.pole_shell_mesh->castShadow = true;
  out.pole_shell_mesh->receiveShadow = true;
  out.scene->add(out.pole_shell_mesh);

  // Detailed 3D DriveSim Vehicle Assembly (chassis + cabin + steel bumper + glowing headlights + wheels)
  out.vehicle_group = fs::make<fs::Group>();
  {
    fs::MaterialParams body_m{};
    body_m.color = fs::Color(0x1d4ed8u);
    body_m.shininess = 85.0;
    body_m.specular = fs::Color(0xbfdbfeu);
    auto chassis = fs::make<fs::Mesh>(fs::boxGeometry(2.30, 0.68, 1.62), fs::phong(body_m));
    chassis->position.set(0.0, 0.56, 0.0);
    chassis->castShadow = true;
    out.vehicle_group->add(chassis);

    fs::MaterialParams cab_m{};
    cab_m.color = fs::Color(0x93c5fdu);
    cab_m.transparent = true;
    cab_m.opacity = 0.65;
    cab_m.shininess = 110.0;
    auto cabin = fs::make<fs::Mesh>(fs::boxGeometry(1.15, 0.52, 1.44), fs::phong(cab_m));
    cabin->position.set(-0.22, 1.12, 0.0);
    out.vehicle_group->add(cabin);

    fs::MaterialParams bmp_m{};
    bmp_m.color = fs::Color(0x1e293bu);
    auto bumper = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.28, 1.68), fs::phong(bmp_m));
    bumper->position.set(1.16, 0.44, 0.0);
    out.vehicle_group->add(bumper);

    fs::MaterialParams hl_m{};
    hl_m.color = fs::Color(0xfef08au);
    hl_m.emissive = fs::Color(0xfde047u);
    hl_m.emissiveIntensity = 1.1;
    for (double zs : {-0.58, 0.58}) {
      auto hl = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.14, 0.24), fs::phong(hl_m));
      hl->position.set(1.18, 0.68, zs);
      out.vehicle_group->add(hl);
    }

    fs::MaterialParams wh_m{};
    wh_m.color = fs::Color(0x0f172au);
    for (double xs : {-0.72, 0.72}) {
      for (double zs : {-0.80, 0.80}) {
        auto wh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.32, 0.32, 0.22, 14), fs::phong(wh_m));
        wh->rotation.x = 1.5707963;
        wh->position.set(xs, 0.32, zs);
        out.vehicle_group->add(wh);
      }
    }
  }
  out.scene->add(out.vehicle_group);

  // Pool of 24 dynamic 3D roadside attachment / sign-plate / Voronoi tempered-glass debris meshes
  for (int i = 0; i < 24; ++i) {
    fs::MaterialParams am{};
    am.color = fs::Color(0xdc2626u);
    am.shininess = 75.0;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(am));
    m->castShadow = true;
    m->visible = false;
    out.scene->add(m);
    out.attachment_meshes.push_back(std::move(m));
  }

  // Electrical short-circuit arc sparks for snapped traffic lights & street lamps
  auto sp_geo = fs::make<fs::BufferGeometry>();
  std::vector<float> sp(24 * 3, 0.0f);
  std::vector<float> sc(24 * 3, 1.0f);
  sp_geo->setAttribute("position", fs::attr(std::move(sp), 3));
  sp_geo->setAttribute("color", fs::attr(std::move(sc), 3));
  fs::MaterialParams spm{};
  spm.vertexColors = true;
  auto smat = fs::pointsMaterial(spm);
  smat->size = 8.5;
  smat->sizeAttenuation = false;
  out.spark_cloud = fs::make<fs::Points>(sp_geo, smat);
  out.spark_cloud->visible = false;
  out.scene->add(out.spark_cloud);

  syncDriveSimRoadsideImpactPEScene(out, sim);
  return out;
}

void syncDriveSimRoadsideImpactPEScene(DriveSimRoadsidePeScene& pe_scene, const DriveSimRoadsideImpact3DSolver& sim) {
  if (!pe_scene.pole_shell_mesh || !pe_scene.pole_shell_mesh->geometry) return;
  const auto data = sim.buildDeformedPoleMesh(30, 20);
  uploadTubeShellGeometry(*pe_scene.pole_shell_mesh->geometry, data);

  const auto& cfg = sim.config();
  const auto& sum = sim.summary();

  if (pe_scene.foundation_mesh && pe_scene.foundation_mesh->material) {
    if (cfg.foundation == PoleFoundationKind::En12767BreakawaySleeve) {
      pe_scene.foundation_mesh->material->color = fs::Color(0xeab308u);
    } else if (cfg.foundation == PoleFoundationKind::CorrodedRustedBase) {
      pe_scene.foundation_mesh->material->color = fs::Color(0x9a3412u);
    } else if (cfg.foundation == PoleFoundationKind::FlangeAnchorBolts4M20) {
      pe_scene.foundation_mesh->material->color = fs::Color(0x475569u);
    } else {
      pe_scene.foundation_mesh->material->color = fs::Color(0x94a3b8u);
    }
  }

  if (pe_scene.vehicle_group) {
    const double vscale = (cfg.vehicle == DriveSimVehiclePreset::ActrosHeavyTruck) ? 1.48
                        : (cfg.vehicle == DriveSimVehiclePreset::VwT4SuvVan ? 1.18 : 1.0);
    pe_scene.vehicle_group->scale.set(vscale, vscale, vscale);
    pe_scene.vehicle_group->position.set(sum.vehicle_x_m, 0.0, cfg.impact_offset_m);
  }

  const auto& pieces = sim.attachments();
  for (std::size_t i = 0; i < pe_scene.attachment_meshes.size(); ++i) {
    auto& m = pe_scene.attachment_meshes[i];
    if (i < pieces.size()) {
      const auto& p = pieces[i];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.sx, p.sy, p.sz);
      if (m->material) {
        m->material->color = fs::Color(p.color_hex);
        m->material->transparent = p.is_glass_shard;
        m->material->opacity = p.is_glass_shard ? 0.72 : 1.0;
        const bool is_led = (p.color_hex == 0xef4444u || p.color_hex == 0xf59e0bu ||
                             p.color_hex == 0x22c55eu || p.color_hex == 0xfef08au);
        m->material->emissive = fs::Color(is_led ? p.color_hex : 0x000000u);
        m->material->emissiveIntensity = is_led ? (p.detached ? 0.35 : 0.95) : 0.0;
      }
    } else {
      m->visible = false;
    }
  }

  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    pe_scene.spark_cloud->visible = (sum.active_sparks > 0);
    if (sum.active_sparks > 0) {
      std::vector<float> sp;
      std::vector<float> sc;
      sp.reserve(24 * 3);
      sc.reserve(24 * 3);
      for (int k = 0; k < 24; ++k) {
        const double ang = 6.2831853 * static_cast<double>(k) / 24.0 + sum.sim_time_s * 5.0;
        const double r = 0.08 + 0.55 * std::fmod(sum.sim_time_s * 2.4 + 0.11 * static_cast<double>(k), 1.0);
        sp.push_back(static_cast<float>(0.15 + r * std::cos(ang)));
        sp.push_back(static_cast<float>(0.18 + 0.45 * std::abs(std::sin(ang * 1.7))));
        sp.push_back(static_cast<float>(r * std::sin(ang)));
        sc.push_back((k % 3 == 0) ? 0.55f : 1.0f);
        sc.push_back((k % 3 == 0) ? 0.85f : 0.78f);
        sc.push_back((k % 3 == 0) ? 1.0f : 0.22f);
      }
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

namespace {
// 1-to-1 port of DriveSim `src/render/carBody.cpp` lofted cross-section car body shell
// with live front-end V-shaped crumple indentation & hood buckling ridge on column impact!
void buildDriveSimLoftedCarMeshes(fs::BufferGeometry& paint_geo,
                                  fs::BufferGeometry& glass_geo,
                                  StopVehiclePreset preset,
                                  double crush_01,
                                  double impact_lat_m) {
  const bool is_van = (preset == StopVehiclePreset::VwT4Van2400kg);
  const bool is_bus = (preset == StopVehiclePreset::CitaroBus14000kg);
  const bool is_truck = (preset == StopVehiclePreset::ActrosTruck18000kg);

  // Dimensions in DriveSim local space: +Z is FORWARD nose (matching DriveSimTransitStop3DSolver heading!)
  const double hw = is_bus || is_truck ? 1.24 : (is_van ? 0.94 : 0.88);
  const double L = is_bus ? 8.20 : (is_truck ? 6.60 : (is_van ? 4.78 : 4.56));
  const double H = is_bus ? 2.95 : (is_truck ? 2.85 : (is_van ? 1.92 : 1.44));
  const double wb = is_bus ? 4.80 : (is_truck ? 3.90 : (is_van ? 2.92 : 2.68));
  const double wrad = is_bus || is_truck ? 0.48 : (is_van ? 0.35 : 0.33);
  const double Ra = wrad + 0.07;

  const double zF = 0.5 * L;   // Front bumper (+Z forward!)
  const double zR = -0.5 * L;  // Rear bumper (-Z)
  const double zAF = 0.5 * wb;
  const double zAR = -0.5 * wb;

  struct CarSec { double z, w, yb, ym, ybelt, wr, yr, yc; };
  auto noCab = [](double z, double w, double yb, double top, double crown = 0.03) -> CarSec {
    return {z, w, yb, yb + (top - yb) * 0.56, top - 0.015, w * 0.86, top, top + crown};
  };
  auto cab = [&](double z, double wr, double yr, double yc, double ybelt) -> CarSec {
    return {z, hw, 0.20, is_van ? 0.72 : 0.62, ybelt, wr, yr, yc};
  };

  std::vector<CarSec> keys;
  const double belt = H * (is_bus || is_truck ? 0.48 : (is_van ? 0.55 : 0.64));
  double zCowl = zAF - 0.34, zRoofF = zCowl - 0.82, zRoofR = zAR + 0.08, zTailTop = zR + 0.52;
  if (is_van) {
    zCowl = zAF - 0.08; zRoofF = zCowl - 0.62; zRoofR = zR + 0.24; zTailTop = zR + 0.12;
    keys = {
        noCab(zR, hw * 0.94, 0.28, belt + 0.04, 0.01),
        cab(zRoofR, hw * 0.84, H - 0.06, H - 0.01, belt),
        cab(zRoofF, hw * 0.85, H - 0.05, H, belt),
        noCab(zCowl, hw, 0.22, belt - 0.02, 0.03),
        noCab(zAF, hw, 0.22, 0.98, 0.03),
        noCab(zF - 0.20, hw * 0.96, 0.22, 0.92, 0.02),
        noCab(zF, hw * 0.90, 0.32, 0.82, 0.01),
    };
  } else if (is_bus || is_truck) {
    zCowl = zF - 0.22; zRoofF = zF - 0.36; zRoofR = zR + 0.18; zTailTop = zR + 0.08;
    keys = {
        noCab(zR, hw * 0.96, 0.36, belt, 0.01),
        cab(zRoofR, hw * 0.94, H - 0.08, H, belt),
        cab(zRoofF, hw * 0.94, H - 0.08, H, belt),
        noCab(zF, hw * 0.94, 0.36, belt - 0.04, 0.01),
    };
  } else {
    // Classic German VW Passat 3BG / Audi A4 saloon silhouette (exact carshapes.cpp ratios!)
    keys = {
        noCab(zR, hw * 0.87, 0.31, belt - 0.02, 0.01),
        noCab(zR + 0.12, hw * 0.94, 0.24, belt + 0.04, 0.02),
        noCab(zTailTop, hw * 0.985, 0.21, belt + 0.05, 0.02),
        cab(zRoofR, hw * 0.72, H - 0.065, H - 0.018, belt + 0.02),
        cab(0.5 * (zRoofF + zRoofR), hw * 0.74, H - 0.042, H, belt),
        cab(zRoofF, hw * 0.74, H - 0.052, H - 0.006, belt),
        noCab(zCowl, hw, 0.20, belt - 0.035, 0.03),
        noCab(zAF, hw, 0.20, 0.85, 0.035),
        noCab(zF - 0.38, hw * 0.985, 0.19, 0.79, 0.025),
        noCab(zF - 0.10, hw * 0.93, 0.21, 0.73, 0.018),
        noCab(zF, hw * 0.88, 0.29, 0.67, 0.01),
    };
  }
  const double zB = 0.5 * (zRoofF + zRoofR);

  auto lerpSec = [](const CarSec& a, const CarSec& b, double t) -> CarSec {
    const double s = t * t * (3.0 - 2.0 * t);
    auto m = [](double p, double q, double u) { return p + (q - p) * u; };
    return {m(a.z, b.z, t), m(a.w, b.w, s), m(a.yb, b.yb, s), m(a.ym, b.ym, s),
            m(a.ybelt, b.ybelt, t), m(a.wr, b.wr, t), m(a.yr, b.yr, t), m(a.yc, b.yc, t)};
  };
  auto sectionAt = [&](double z) -> CarSec {
    std::size_t i = 1;
    while (i + 1 < keys.size() && keys[i].z < z) ++i;
    const auto& a = keys[i - 1];
    const auto& b = keys[i];
    const double t = std::clamp((z - a.z) / std::max(1e-6, b.z - a.z), 0.0, 1.0);
    CarSec r = lerpSec(a, b, t);
    r.z = z;
    return r;
  };
  auto profileOf = [&](const CarSec& s) -> std::array<std::array<double, 3>, 7> {
    double arch = 0.0;
    for (const double za : {zAF, zAR}) {
      const double dz = s.z - za;
      if (std::abs(dz) < Ra) arch = std::max(arch, wrad * 0.93 + std::sqrt(Ra * Ra - dz * dz) - 0.02);
    }
    const double low = std::max(s.yb, arch);
    const double rocker = std::max(s.yb + 0.13, arch);
    const double ym = std::max(s.ym, rocker + 0.02);
    return {{{0.0, s.yb, s.z},
             {s.w * 0.80, low, s.z},
             {s.w * 0.985, rocker, s.z},
             {s.w, ym, s.z},
             {s.w * 0.975, std::max(s.ybelt, ym + 0.02), s.z},
             {s.wr, s.yr, s.z},
             {0.0, s.yc, s.z}}};
  };

  // Sample dense Z stations (including wheel arch rims & pillar stations)
  std::vector<double> zs;
  for (const auto& k : keys) zs.push_back(k.z);
  for (const double za : {zAF, zAR}) {
    for (const double f : {-1.0, -0.78, -0.45, 0.0, 0.45, 0.78, 1.0}) zs.push_back(za + f * Ra);
  }
  zs.push_back(zB - 0.045); zs.push_back(zB + 0.045);
  std::sort(zs.begin(), zs.end());
  std::vector<CarSec> stations;
  for (double z : zs) {
    if (z < zR - 1e-5 || z > zF + 1e-5) continue;
    if (!stations.empty() && z - stations.back().z < 0.025) continue;
    stations.push_back(sectionAt(z));
  }

  // Apply realistic V-shaped front hood crumple & hood tenting buckling ridge at impact_lat_m!
  auto deformVert = [&](std::array<double, 3> p) -> std::array<double, 3> {
    if (crush_01 <= 0.01) return p;
    const double z_start = zCowl + 0.05;
    if (p[2] > z_start) {
      const double u = std::clamp((p[2] - z_start) / std::max(0.2, zF - z_start), 0.0, 1.0);
      const double lat_w = std::exp(-std::pow((p[0] - impact_lat_m) / 0.58, 2.0));
      // Push nose backward along -Z into a V-notch around the 70x70 SHS column!
      const double push_z = crush_01 * (0.42 * u * u) * (0.45 + 0.75 * lat_w);
      p[2] -= push_z;
      // Hood buckles upward into a realistic crumpled V-ridge midway along the bonnet!
      if (p[1] > 0.55) {
        const double ridge = std::sin(u * 3.14159265) * crush_01 * 0.14 * (0.5 + 0.6 * lat_w);
        p[1] += ridge;
      }
      // Subtle fender flare outward as metal compresses longitudinally
      p[0] += (p[0] >= 0.0 ? 1.0 : -1.0) * crush_01 * 0.045 * u * u;
    }
    return p;
  };

  std::vector<float> p_pos, g_pos;
  auto pushQuad = [](std::vector<float>& dst, const std::array<double, 3>& a, const std::array<double, 3>& b,
                     const std::array<double, 3>& c, const std::array<double, 3>& d, bool flip) {
    auto addV = [&](const std::array<double, 3>& q) {
      dst.push_back(static_cast<float>(q[0]));
      dst.push_back(static_cast<float>(q[1]));
      dst.push_back(static_cast<float>(q[2]));
    };
    if (flip) {
      addV(a); addV(c); addV(b);
      addV(a); addV(d); addV(c);
    } else {
      addV(a); addV(b); addV(c);
      addV(a); addV(c); addV(d);
    }
  };

  for (std::size_t i = 0; i + 1 < stations.size(); ++i) {
    const auto A = profileOf(stations[i]);
    const auto B = profileOf(stations[i + 1]);
    const double zm = 0.5 * (stations[i].z + stations[i + 1].z);
    const bool inCab = (zm > zTailTop + 0.01 && zm < zCowl - 0.01);
    const bool underRoof = (zm > zRoofR - 0.01 && zm < zRoofF + 0.01);
    for (int k = 0; k < 6; ++k) {
      bool glazed = false;
      if (k == 4 && inCab) {
        const bool pB = std::abs(zm - zB) < 0.055;
        const bool pC = zm < zRoofR + 0.18;
        const bool pA = zm > zRoofF - 0.02;
        if (!pA && !pB && !pC) glazed = true;
      } else if (k == 5 && inCab && !underRoof) {
        glazed = true;  // Raked front windshield & rear window!
      }
      auto& dst = glazed ? g_pos : p_pos;
      for (const int side : {1, -1}) {
        auto mir = [side](std::array<double, 3> q) { q[0] *= static_cast<double>(side); return q; };
        const auto a0 = deformVert(mir(A[static_cast<std::size_t>(k)]));
        const auto a1 = deformVert(mir(A[static_cast<std::size_t>(k + 1)]));
        const auto b0 = deformVert(mir(B[static_cast<std::size_t>(k)]));
        const auto b1 = deformVert(mir(B[static_cast<std::size_t>(k + 1)]));
        pushQuad(dst, a0, a1, b1, b0, side < 0);
      }
    }
  }
  // Cap nose (+Z) and tail (-Z) cleanly
  for (const bool is_front : {true, false}) {
    const auto& s = is_front ? stations.back() : stations.front();
    const auto P = profileOf(s);
    const std::array<double, 3> cen = deformVert({0.0, 0.5 * (s.yb + s.yc), s.z});
    for (int k = 0; k < 6; ++k) {
      for (const int side : {1, -1}) {
        auto mir = [side](std::array<double, 3> q) { q[0] *= static_cast<double>(side); return q; };
        const auto p0 = deformVert(mir(P[static_cast<std::size_t>(k)]));
        const auto p1 = deformVert(mir(P[static_cast<std::size_t>(k + 1)]));
        const bool flip = is_front ? (side < 0) : (side > 0);
        auto addV = [&](const std::array<double, 3>& q) {
          p_pos.push_back(static_cast<float>(q[0]));
          p_pos.push_back(static_cast<float>(q[1]));
          p_pos.push_back(static_cast<float>(q[2]));
        };
        if (flip) { addV(cen); addV(p1); addV(p0); }
        else      { addV(cen); addV(p0); addV(p1); }
      }
    }
  }

  paint_geo.setAttribute("position", fs::attr(std::move(p_pos), 3));
  paint_geo.computeVertexNormals();
  paint_geo.computeBoundingSphere();

  glass_geo.setAttribute("position", fs::attr(std::move(g_pos), 3));
  glass_geo.computeVertexNormals();
  glass_geo.computeBoundingSphere();
}
}  // namespace

// Scene 88: Full Procedural DriveSim Bus/Tram Transit Stop Destruction (1-to-1 stopmodels.cpp + carBody.cpp + Optical Glass 2.0!)
DriveSimTransitStopPeScene buildDriveSimTransitStopPEScene(const DriveSimTransitStop3DSolver& sim) {
  auto base = makeStudioBaseScene("ms_drivesim_transit_stop_88", 3.6, 2.15, 4.9, 0.0, 1.15, 0.0);
  DriveSimTransitStopPeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;
  // Bright natural daylight European street sky so glass, automotive clearcoat & concrete look genuinely real!
  out.scene->background = fs::Color(0x98bddfu);
  out.scene->fog = fs::make<fs::Fog>(fs::Color(0xb8d2e8u), 16.0, 48.0);

  const auto& sum = sim.summary();
  const auto& cfg = sim.config();
  const double W = sum.shelter_width_m;
  const double hw = 0.5 * W;
  const double kh = sum.kerb_height_m;
  const bool has_shelter = (cfg.variant != TransitStopVariant::SimplePoleBenchStop);

  // Rotate DriveSim world so the default +Z camera sits on the front-right sidewalk at a HERO FRONT-3/4 CRASH ANGLE:
  // viewing the car's sculpted front nose, glowing headlamps, V-crumpled hood, detached bumper, rising white radiator steam,
  // plastically bent/twisted steel roof frame draped over the car, all 5 buckled columns & 384 sparkling ESG shards face-on!
  out.world_root = fs::make<fs::Group>();
  out.world_root->rotation.y = -0.48;
  out.scene->add(out.world_root);

  auto metal_anthracite = []() {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x3a3f44u);  // Exact stopmodels.cpp ANTHRACITE
    mp.specular = fs::Color(0xcbd5e1u);
    mp.shininess = 90.0;
    auto m = fs::phong(mp);
    m->patch = createMetallicIblBumpPatch(0.75, 0.28, 0.16);
    return m;
  }();

  // 1. REAL 3D GERMAN URBAN STREET ARCHITECTURE across the tram street (z = -12.4 m, facing +Z toward the stop & camera!)
  // Placed cleanly across the carriageway so 360-deg camera orbiting NEVER clips into a building wall, while sunlit
  // European facades & recessed windows refract vividly behind the tram rails & shattered glass!
  out.street_3d_group = fs::make<fs::Group>();
  {
    struct BldgSpec { double x, z, w, h, d; std::uint32_t wall_hex, roof_hex; };
    const BldgSpec bldgs[] = {
        {-7.6, -12.6, 5.8, 7.6, 4.4, 0xd8cbb8u, 0x9b4d3au},
        {-1.4, -13.0, 6.2, 8.8, 4.6, 0xcbd3dcu, 0x4b5563u},
        { 5.2, -12.4, 5.8, 7.2, 4.4, 0xd2b6a4u, 0x8f4635u},
    };
    fs::MaterialParams win_glass{};
    win_glass.color = fs::Color(0x24364au);
    win_glass.specular = fs::Color(0xe2e8f0u);
    win_glass.shininess = 140.0;
    auto wmat = fs::phong(win_glass);
    fs::MaterialParams trim_w{};
    trim_w.color = fs::Color(0xf1f5f9u);
    auto tmat = fs::phong(trim_w);
    fs::MaterialParams plinth_p{};
    plinth_p.color = fs::Color(0x646c74u);
    auto plmat = fs::phong(plinth_p);

    for (const auto& b : bldgs) {
      fs::MaterialParams wm{};
      wm.color = fs::Color(b.wall_hex);
      wm.shininess = 12.0;
      auto wall = fs::make<fs::Mesh>(fs::boxGeometry(b.w, b.h, b.d), fs::phong(wm));
      wall->position.set(b.x, 0.5 * b.h, b.z);
      wall->receiveShadow = true;
      out.street_3d_group->add(wall);

      // Stone ground-floor plinth & cornice trim
      auto plinth = fs::make<fs::Mesh>(fs::boxGeometry(b.w + 0.08, 0.9, b.d + 0.08), plmat);
      plinth->position.set(b.x, 0.45, b.z);
      out.street_3d_group->add(plinth);

      fs::MaterialParams rm{};
      rm.color = fs::Color(b.roof_hex);
      auto roof = fs::make<fs::Mesh>(fs::boxGeometry(b.w + 0.30, 0.65, b.d + 0.30), fs::phong(rm));
      roof->position.set(b.x, b.h + 0.30, b.z);
      out.street_3d_group->add(roof);

      // Real 3D framed windows on front facade (+Z side facing the tram street & shelter!)
      const double fz = b.z + 0.5 * b.d + 0.03;
      for (double wy = 1.8; wy < b.h - 0.8; wy += 1.65) {
        for (double wx = b.x - 0.36 * b.w; wx <= b.x + 0.36 * b.w + 0.01; wx += 1.25) {
          auto frame = fs::make<fs::Mesh>(fs::boxGeometry(0.86, 1.12, 0.08), tmat);
          frame->position.set(wx, wy, fz);
          out.street_3d_group->add(frame);
          auto pane = fs::make<fs::Mesh>(fs::boxGeometry(0.74, 1.00, 0.095), wmat);
          pane->position.set(wx, wy, fz + 0.008);
          out.street_3d_group->add(pane);
        }
      }
    }

    // Far-side concrete sidewalk strip along the opposite building fronts
    fs::MaterialParams far_sw{};
    far_sw.color = fs::Color(0xb6b4acu);
    auto fsw = fs::make<fs::Mesh>(fs::boxGeometry(26.0, 0.16, 4.2), fs::phong(far_sw));
    fsw->position.set(0.0, 0.08, -9.8);
    fsw->receiveShadow = true;
    out.street_3d_group->add(fsw);

    // 4 natural multi-cluster European urban street trees flanking the far sidewalk & stop edges!
    fs::MaterialParams trunk_p{};
    trunk_p.color = fs::Color(0x523c2eu);
    trunk_p.shininess = 8.0;
    auto trunk_mat = fs::phong(trunk_p);
    fs::MaterialParams leaf_dark{}; leaf_dark.color = fs::Color(0x2f5129u); leaf_dark.shininess = 8.0;
    fs::MaterialParams leaf_mid{};  leaf_mid.color  = fs::Color(0x3f6936u); leaf_mid.shininess = 10.0;
    fs::MaterialParams leaf_lit{};  leaf_lit.color  = fs::Color(0x527f42u); leaf_lit.shininess = 10.0;
    auto ld_mat = fs::phong(leaf_dark), lm_mat = fs::phong(leaf_mid), ll_mat = fs::phong(leaf_lit);
    const std::array<std::array<double, 2>, 4> tree_pts = {{{-6.2, -8.2}, {-0.6, -8.6}, {4.8, -8.2}, {-5.8, 2.8}}};
    for (std::size_t ti = 0; ti < tree_pts.size(); ++ti) {
      const double tx = tree_pts[ti][0], tz = tree_pts[ti][1];
      auto trunk = fs::make<fs::Mesh>(fs::cylinderGeometry(0.10, 0.16, 2.55, 8), trunk_mat);
      trunk->position.set(tx, kh + 1.275, tz);
      trunk->castShadow = true;
      out.street_3d_group->add(trunk);
      // Angled boughs extending out from upper trunk
      for (int b = 0; b < 3; ++b) {
        const double ang = static_cast<double>(b) * 2.094 + static_cast<double>(ti) * 0.7;
        auto br = fs::make<fs::Mesh>(fs::cylinderGeometry(0.038, 0.068, 1.05, 6), trunk_mat);
        br->position.set(tx + std::cos(ang) * 0.34, kh + 2.35, tz + std::sin(ang) * 0.34);
        br->rotation.z = -std::cos(ang) * 0.62;
        br->rotation.x =  std::sin(ang) * 0.62;
        out.street_3d_group->add(br);
      }
      // 6 overlapping irregular flattened low-poly foliage clusters (zero lollipop spheres!)
      struct Cluster { double ox, oy, oz, sx, sy, sz; int shade; };
      const Cluster clusters[] = {
          { 0.00, 2.85,  0.00, 1.15, 0.72, 1.05, 0},
          { 0.58, 2.68, -0.32, 0.85, 0.62, 0.78, 1},
          {-0.62, 2.74,  0.26, 0.88, 0.64, 0.82, 0},
          { 0.18, 3.38, -0.18, 0.82, 0.58, 0.76, 2},
          {-0.28, 3.22, -0.45, 0.76, 0.55, 0.72, 1},
          { 0.42, 3.12,  0.44, 0.74, 0.54, 0.78, 2},
      };
      for (const auto& cl : clusters) {
        auto m = fs::make<fs::Mesh>(fs::sphereGeometry(0.82, 6, 5),
                                    cl.shade == 0 ? ld_mat : (cl.shade == 1 ? lm_mat : ll_mat));
        m->scale.set(cl.sx, cl.sy, cl.sz);
        m->position.set(tx + cl.ox, kh + cl.oy, tz + cl.oz);
        m->rotation.set(0.3 * static_cast<double>(ti), 0.7 * cl.ox, 0.4 * cl.oz);
        m->castShadow = true;
        out.street_3d_group->add(m);
      }
    }
  }
  out.world_root->add(out.street_3d_group);

  // 2. Asphalt carriageway, steel tram rails, emergency tire skid marks, granite kerb & 4-ribbed tactile paving!
  {
    fs::MaterialParams ap{};
    ap.color = fs::Color(0x3b424cu);
    ap.map = proceduralAsphaltAggregateTexture();
    ap.shininess = 18.0;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(22.0, 0.08, 14.0), fs::phong(ap));
    road->position.set(0.0, -0.04, -6.5);
    road->receiveShadow = true;
    out.world_root->add(road);

    // Steel grooved tram rails embedded in the street right in front of the Kassel stop!
    fs::MaterialParams rail_p{};
    rail_p.color = fs::Color(0x94a3b8u);
    rail_p.specular = fs::Color(0xffffffu);
    rail_p.shininess = 140.0;
    auto rail_mat = fs::phong(rail_p);
    for (double rz : {-2.55, -3.985}) {  // Standard 1435 mm tram gauge!
      auto rail = fs::make<fs::Mesh>(fs::boxGeometry(22.0, 0.025, 0.06), rail_mat);
      rail->position.set(0.0, 0.005, rz);
      out.world_root->add(rail);
    }

    // Dual black rubber emergency skid marks leading directly from carriageway onto the stop kerb!
    fs::MaterialParams skid_p{};
    skid_p.color = fs::Color(0x111317u);
    skid_p.transparent = true;
    skid_p.opacity = 0.62;
    auto skid_mat = fs::phong(skid_p);
    for (double loff : {-0.78, 0.78}) {
      auto skid = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.012, 3.8), skid_mat);
      skid->rotation.y = (cfg.angle_mode == StopImpactAngleMode::HeadOnFrontBay) ? 0.0 : 0.61;
      skid->position.set((cfg.angle_mode == StopImpactAngleMode::HeadOnFrontBay ? 0.88 : -2.35) + loff * 0.82, 0.004, -3.55 - loff * 0.45);
      out.world_root->add(skid);
    }

    // Elevated concrete bus (0.16m) / tram (0.24m) sidewalk platform + crisp lighter granite kerbstone edge!
    fs::MaterialParams pm{};
    pm.color = fs::Color(0xb0afa8u);
    pm.map = proceduralConcreteMasonryTexture();
    pm.shininess = 16.0;
    out.platform_mesh = fs::make<fs::Mesh>(fs::boxGeometry(20.0, 1.0, 8.2), fs::phong(pm));
    out.platform_mesh->receiveShadow = true;
    out.world_root->add(out.platform_mesh);

    fs::MaterialParams kedge{};
    kedge.color = fs::Color(0xd2d1ca);
    auto kerb_lip = fs::make<fs::Mesh>(fs::boxGeometry(20.0, kh + 0.01, 0.16), fs::phong(kedge));
    kerb_lip->position.set(0.0, 0.5 * kh, -1.325);
    kerb_lip->receiveShadow = true;
    out.world_root->add(kerb_lip);

    // Exact stopmodels.cpp `tactileShape()`: 4 white longitudinal ribs on 0.30 m deep slab along the kerb!
    out.tactile_group = fs::make<fs::Group>();
    fs::MaterialParams tbase{};
    tbase.color = fs::Color(0xdedcd4u);
    auto slab = fs::make<fs::Mesh>(fs::boxGeometry(6.8, 0.015, 0.30), fs::phong(tbase));
    slab->position.set(0.0, 0.0075, 0.0);
    out.tactile_group->add(slab);
    fs::MaterialParams trib{};
    trib.color = fs::Color(0xf7f6f0u);
    for (int i = 0; i < 4; ++i) {
      const double rz = -0.105 + static_cast<double>(i) * 0.07;
      auto rib = fs::make<fs::Mesh>(fs::boxGeometry(6.8, 0.015, 0.024), fs::phong(trib));
      rib->position.set(0.0, 0.0225, rz);
      out.tactile_group->add(rib);
    }
    out.world_root->add(out.tactile_group);
  }

  // 3. DriveSim 4.2 m Stop Street Lamp (`stopmodels.cpp stopLampPost()`) behind waiting area!
  out.stop_lamp_group = fs::make<fs::Group>();
  {
    fs::MaterialParams lm_base{};
    lm_base.color = fs::Color(0x2a2e31u);
    fs::MaterialParams lm_pole{};
    lm_pole.color = fs::Color(0x50565cu);
    lm_pole.shininess = 90.0;
    auto plinth = fs::make<fs::Mesh>(fs::cylinderGeometry(0.10, 0.10, 0.14, 12), fs::phong(lm_base));
    plinth->position.set(0.0, 0.07, 0.0);
    out.stop_lamp_group->add(plinth);
    auto shaft = fs::make<fs::Mesh>(fs::cylinderGeometry(0.045, 0.06, 4.06, 12), fs::phong(lm_pole));
    shaft->position.set(0.0, 2.17, 0.0);
    shaft->castShadow = true;
    out.stop_lamp_group->add(shaft);
    auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.06, 0.80), fs::phong(lm_pole));
    arm->position.set(0.0, 4.19, -0.35);
    out.stop_lamp_group->add(arm);
    auto head = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.10, 0.50), fs::phong(lm_base));
    head->position.set(0.0, 4.15, -0.70);
    out.stop_lamp_group->add(head);
    fs::MaterialParams lglass{};
    lglass.color = fs::Color(0xfffbebu);
    lglass.emissive = fs::Color(0xfef3c7u);
    lglass.emissiveIntensity = 0.85;
    auto lens = fs::make<fs::Mesh>(fs::boxGeometry(0.26, 0.03, 0.42), fs::phong(lglass));
    lens->position.set(0.0, 4.085, -0.70);
    out.stop_lamp_group->add(lens);
    out.stop_lamp_group->position.set(-hw - 1.55, kh, 1.35);
  }
  out.world_root->add(out.stop_lamp_group);

  // 4. Pool of 8 live plastically deforming 3D tubular / 70x70 SHS steel column shells + torn baseplate & concrete rubble pools!
  {
    fs::MaterialParams bp_steel{}; bp_steel.color = fs::Color(0x333940u); bp_steel.shininess = 90.0;
    auto bp_mat = fs::phong(bp_steel);
    fs::MaterialParams bolt_m{}; bolt_m.color = fs::Color(0xdbe2e9u); bolt_m.shininess = 140.0;
    auto b_mat = fs::phong(bolt_m);
    fs::MaterialParams conc_a{}; conc_a.color = fs::Color(0x9b9a92u); conc_a.shininess = 12.0;
    fs::MaterialParams conc_b{}; conc_b.color = fs::Color(0xb6b4acu); conc_b.shininess = 12.0;
    auto ca_mat = fs::phong(conc_a), cb_mat = fs::phong(conc_b);

    for (int i = 0; i < 8; ++i) {
      auto geo = fs::make<fs::BufferGeometry>();
      fs::MaterialParams cmp{};
      cmp.vertexColors = true;
      cmp.side = fs::Side::Double;
      cmp.specular = fs::Color(0xe2e8f0u);
      cmp.shininess = 98.0;
      auto m = fs::make<fs::Mesh>(geo, fs::phong(cmp));
      m->castShadow = true;
      m->visible = false;
      out.world_root->add(m);
      out.column_shell_meshes.push_back(std::move(m));

      // Torn 4xM12 anchor baseplate + shattered concrete footing chunks revealed when column buckles/shears!
      auto bg = fs::make<fs::Group>();
      auto plate = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.018, 0.18), bp_mat);
      plate->position.set(0.0, 0.012, 0.0);
      plate->rotation.set(0.14, 0.25 * static_cast<double>(i), -0.18);
      bg->add(plate);
      for (double bx : {-0.062, 0.062}) {
        for (double bz : {-0.062, 0.062}) {
          auto bolt = fs::make<fs::Mesh>(fs::cylinderGeometry(0.008, 0.008, 0.036, 6), b_mat);
          bolt->position.set(bx, 0.022, bz);
          bolt->rotation.z = 0.28;
          bg->add(bolt);
        }
      }
      for (int c = 0; c < 5; ++c) {
        const double a = static_cast<double>(c) * 1.256 + 0.4 * static_cast<double>(i);
        const double r = 0.12 + 0.09 * static_cast<double>(c % 3);
        auto chunk = fs::make<fs::Mesh>(
            fs::boxGeometry(0.06 + 0.025 * (c % 2), 0.035 + 0.015 * (c % 3), 0.055 + 0.02 * ((c + 1) % 2)),
            (c % 2 == 0) ? ca_mat : cb_mat);
        chunk->position.set(std::cos(a) * r, 0.022, std::sin(a) * r);
        chunk->rotation.set(0.4 * c, a, 0.3 * c);
        chunk->castShadow = true;
        bg->add(chunk);
      }
      bg->visible = false;
      out.world_root->add(bg);
      out.baseplate_debris_groups.push_back(std::move(bg));
    }
  }

  // 5. LIVE PLASTICALLY DEFORMABLE Roof Frame + Purlins + Bent Lower/Upper Rails + Warped Spiderweb-Cracked VSG Roof Glass!
  out.roof_group = fs::make<fs::Group>();
  {
    auto rf_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams rfm{};
    rfm.vertexColors = true;
    rfm.side = fs::Side::Double;
    rfm.specular = fs::Color(0xe2e8f0u);
    rfm.shininess = 96.0;
    auto rf_mat = fs::phong(rfm);
    rf_mat->patch = createMetallicIblBumpPatch(0.75, 0.28, 0.16);
    out.roof_frame_mesh = fs::make<fs::Mesh>(rf_geo, rf_mat);
    out.roof_frame_mesh->castShadow = true;
    out.roof_group->add(out.roof_frame_mesh);

    auto rg_geo = fs::make<fs::BufferGeometry>();
    auto rg_mat = createFracturedGlassOpticalMaterial(1.52, 0.84, 0.96, 0.94, 0.70, "drivesim_stop_roof_vsg");
    out.roof_glass_mesh = fs::make<fs::Mesh>(rg_geo, rg_mat);
    out.roof_group->add(out.roof_glass_mesh);

    auto rc_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams rcm{};
    rcm.vertexColors = true;
    rcm.transparent = true;
    rcm.opacity = 0.92;
    rcm.depthWrite = false;
    out.roof_crack_lines = fs::make<fs::LineSegments>(rc_geo, fs::lineBasic(rcm));
    out.roof_group->add(out.roof_crack_lines);
  }
  out.world_root->add(out.roof_group);

  // 6. Exact stopmodels.cpp Citylight Illuminated Poster Box (Kassel Tram Map inside + Landscape outside!)
  out.citylight_group = fs::make<fs::Group>();
  if (has_shelter) {
    const double cw = 1.28, ch = 2.06, cd = 0.13, b = 0.05;
    auto c_top = fs::make<fs::Mesh>(fs::boxGeometry(cd, 0.04, cw), metal_anthracite);
    c_top->position.set(0.0, 0.5 * ch + 0.02, 0.0);
    out.citylight_group->add(c_top);
    auto c_bot = fs::make<fs::Mesh>(fs::boxGeometry(cd, 0.04, cw), metal_anthracite);
    c_bot->position.set(0.0, -0.5 * ch - 0.02, 0.0);
    out.citylight_group->add(c_bot);
    for (double sz : {-1.0, 1.0}) {
      auto c_side = fs::make<fs::Mesh>(fs::boxGeometry(cd, ch, 0.04), metal_anthracite);
      c_side->position.set(0.0, 0.0, sz * (0.5 * cw + 0.02));
      out.citylight_group->add(c_side);
      auto leg = fs::make<fs::Mesh>(fs::boxGeometry(0.06, 0.14, 0.06), metal_anthracite);
      leg->position.set(0.0, -0.5 * ch - 0.09, sz * (0.5 * cw - 0.15));
      out.citylight_group->add(leg);
    }
    fs::MaterialParams map_p{};
    map_p.map = proceduralKasselTransitPosterTexture();
    map_p.color = fs::Color(0xf4f4f0u);
    map_p.emissive = fs::Color(0x526478u);
    map_p.emissiveIntensity = 0.35;
    auto inner_poster = fs::make<fs::Mesh>(fs::planeGeometry(cw - 2.0 * b, ch - 2.0 * b), fs::phong(map_p));
    inner_poster->rotation.y = 1.5707963267948966;
    inner_poster->position.set(0.5 * cd + 0.002, 0.0, 0.0);
    out.citylight_group->add(inner_poster);

    fs::MaterialParams land_p{};
    land_p.map = proceduralKasselLandscapePosterTexture();
    land_p.color = fs::Color(0xf4f4f0u);
    land_p.emissive = fs::Color(0x475569u);
    land_p.emissiveIntensity = 0.30;
    auto outer_poster = fs::make<fs::Mesh>(fs::planeGeometry(cw - 2.0 * b, ch - 2.0 * b), fs::phong(land_p));
    outer_poster->rotation.y = -1.5707963267948966;
    outer_poster->position.set(-0.5 * cd - 0.002, 0.0, 0.0);
    out.citylight_group->add(outer_poster);

    auto core = fs::make<fs::Mesh>(fs::boxGeometry(cd - 0.012, ch - 0.04, cw - 0.04), metal_anthracite);
    out.citylight_group->add(core);
  }
  out.world_root->add(out.citylight_group);

  // 7. Exact stopmodels.cpp `sign224()` German Zeichen 224 "Haltestelle" (Yellow disc + Green ring + 3D Green H!)
  out.zeichen224_group = fs::make<fs::Group>();
  {
    const double R = 0.225;
    fs::MaterialParams yel{}; yel.color = fs::Color(0xf0c900u); yel.emissive = fs::Color(0x423600u); yel.emissiveIntensity = 0.28;
    fs::MaterialParams grn{}; grn.color = fs::Color(0x008754u); grn.emissive = fs::Color(0x00291au); grn.emissiveIntensity = 0.20;
    fs::MaterialParams wht{}; wht.color = fs::Color(0xf8fafcu);
    auto disc_y = fs::make<fs::Mesh>(fs::cylinderGeometry(R, R, 0.026, 32), fs::phong(yel));
    disc_y->rotation.x = 1.5707963267948966; disc_y->castShadow = true;
    out.zeichen224_group->add(disc_y);
    auto ring_g = fs::make<fs::Mesh>(fs::cylinderGeometry(0.92 * R, 0.92 * R, 0.030, 32), fs::phong(grn));
    ring_g->rotation.x = 1.5707963267948966;
    out.zeichen224_group->add(ring_g);
    auto inner_y = fs::make<fs::Mesh>(fs::cylinderGeometry(0.70 * R, 0.70 * R, 0.033, 32), fs::phong(yel));
    inner_y->rotation.x = 1.5707963267948966;
    out.zeichen224_group->add(inner_y);

    const double stem_w = 0.157 * R, stem_h = 1.035 * R, bar_h = 0.139 * R, stem_x = 0.29 * R;
    for (double sx : {-1.0, 1.0}) {
      auto stem = fs::make<fs::Mesh>(fs::boxGeometry(stem_w, stem_h, 0.038), fs::phong(grn));
      stem->position.set(sx * stem_x, 0.0, 0.0);
      out.zeichen224_group->add(stem);
    }
    auto hbar = fs::make<fs::Mesh>(fs::boxGeometry(2.0 * stem_x, bar_h, 0.038), fs::phong(grn));
    out.zeichen224_group->add(hbar);

    auto sym_plate = fs::make<fs::Mesh>(fs::boxGeometry(0.46, 0.19, 0.022), fs::phong(wht));
    sym_plate->position.set(0.0, -0.355, 0.0);
    out.zeichen224_group->add(sym_plate);
    auto name_plate = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.19, 0.022), fs::phong(wht));
    name_plate->position.set(0.0, -0.58, 0.0);
    out.zeichen224_group->add(name_plate);
    auto name_bar = fs::make<fs::Mesh>(fs::boxGeometry(0.54, 0.055, 0.026), fs::phong(grn));
    name_bar->position.set(0.0, -0.58, 0.0);
    out.zeichen224_group->add(name_bar);
  }
  out.world_root->add(out.zeichen224_group);

  // 8. Timetable Case
  out.timetable_group = fs::make<fs::Group>();
  {
    auto frame = fs::make<fs::Mesh>(fs::boxGeometry(0.44, 0.60, 0.065), metal_anthracite);
    frame->castShadow = true;
    out.timetable_group->add(frame);
    fs::MaterialParams sheet_p{}; sheet_p.color = fs::Color(0xf8fafcu);
    auto sheet = fs::make<fs::Mesh>(fs::boxGeometry(0.38, 0.54, 0.070), fs::phong(sheet_p));
    out.timetable_group->add(sheet);
  }
  out.world_root->add(out.timetable_group);

  // 9. Exact stopmodels.cpp DFI Amber LED Departure Board
  out.dfi_board_group = fs::make<fs::Group>();
  {
    auto body = fs::make<fs::Mesh>(fs::boxGeometry(1.00, 0.42, 0.14), metal_anthracite);
    body->castShadow = true;
    out.dfi_board_group->add(body);
    auto cap = fs::make<fs::Mesh>(fs::boxGeometry(1.06, 0.028, 0.22), metal_anthracite);
    cap->position.set(0.0, 0.224, 0.0);
    out.dfi_board_group->add(cap);

    fs::MaterialParams led_p{};
    led_p.map = proceduralDfiDepartureLedTexture();
    led_p.color = fs::Color(0xffffffu);
    led_p.emissive = fs::Color(0xf59e0bu);
    led_p.emissiveIntensity = 0.85;
    auto led_mat = fs::phong(led_p);
    auto scr_f = fs::make<fs::Mesh>(fs::planeGeometry(0.92, 0.34), led_mat);
    scr_f->rotation.y = 3.14159265358979323846;
    scr_f->position.set(0.0, 0.0, -0.072);
    out.dfi_board_group->add(scr_f);
    auto scr_b = fs::make<fs::Mesh>(fs::planeGeometry(0.92, 0.34), led_mat);
    scr_b->position.set(0.0, 0.0, 0.072);
    out.dfi_board_group->add(scr_b);
  }
  out.world_root->add(out.dfi_board_group);

  // 10. Exact stopmodels.cpp Cylindrical Green Litter Bin
  out.litter_bin_group = fs::make<fs::Group>();
  {
    fs::MaterialParams b_dark{}; b_dark.color = fs::Color(0x2a2e31u);
    fs::MaterialParams b_green{}; b_green.color = fs::Color(0x46524bu); b_green.shininess = 50.0;
    fs::MaterialParams b_hole{}; b_hole.color = fs::Color(0x0b0c0eu);
    auto foot = fs::make<fs::Mesh>(fs::cylinderGeometry(0.16, 0.17, 0.05, 14), fs::phong(b_dark));
    foot->position.set(0.0, -0.41, 0.0);
    out.litter_bin_group->add(foot);
    auto drum = fs::make<fs::Mesh>(fs::cylinderGeometry(0.225, 0.205, 0.79, 16), fs::phong(b_green));
    drum->position.set(0.0, 0.01, 0.0); drum->castShadow = true;
    out.litter_bin_group->add(drum);
    auto rim = fs::make<fs::Mesh>(fs::cylinderGeometry(0.235, 0.235, 0.035, 16), fs::phong(b_dark));
    rim->position.set(0.0, 0.42, 0.0);
    out.litter_bin_group->add(rim);
    auto dome = fs::make<fs::Mesh>(fs::sphereGeometry(0.235, 16, 8), fs::phong(b_dark));
    dome->scale.set(1.0, 0.32, 1.0); dome->position.set(0.0, 0.44, 0.0);
    out.litter_bin_group->add(dome);
    auto slot = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.10, 0.05), fs::phong(b_hole));
    slot->position.set(0.0, 0.30, -0.215);
    out.litter_bin_group->add(slot);
  }
  out.world_root->add(out.litter_bin_group);

  // 11. Built-in / Standalone Wooden Bench Slats (steel brackets are dynamically bent inside buildDeformedRoofFrameMesh!)
  {
    fs::MaterialParams wm{};
    wm.color = fs::Color(0x8d6239u);
    wm.map = proceduralTimberGrainTexture();
    wm.shininess = 24.0;
    auto wood_mat = fs::phong(wm);
    for (int s = 0; s < 3; ++s) {
      auto slat = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), wood_mat);
      slat->castShadow = true;
      out.world_root->add(slat);
      out.bench_slat_meshes.push_back(std::move(slat));
    }
  }

  // 12. OPTICAL GLASS 2.0: Crystal-Clear Screen-Space Refractive 384-Prism Voronoi ESG Shelter Glazing + Spall Mist!
  {
    auto glass_geo = fs::make<fs::BufferGeometry>();
    auto glass_mat = createFracturedGlassOpticalMaterial(1.52, 0.88, 0.98, 0.95, 0.72, "drivesim_stop_optical_esg");
    out.optical_glass_mesh = fs::make<fs::Mesh>(glass_geo, glass_mat);
    out.world_root->add(out.optical_glass_mesh);

    auto crack_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams cm{};
    cm.vertexColors = true;
    cm.transparent = true;
    cm.opacity = 0.88;
    cm.depthWrite = false;
    out.glass_crack_lines = fs::make<fs::LineSegments>(crack_geo, fs::lineBasic(cm));
    out.world_root->add(out.glass_crack_lines);

    auto spall_geo = fs::make<fs::BufferGeometry>();
    auto spall_mat = createLitSphereParticlesMaterial(3.8, 1.35, "drivesim_stop_glass_spall");
    out.glass_spall_points = fs::make<fs::Points>(spall_geo, spall_mat);
    out.glass_spall_points->visible = false;
    out.world_root->add(out.glass_spall_points);
  }

  // 13. AUTHENTIC DRIVESIM LOFTED 3D CAR BODY (`carBody.cpp` port with wheel arches, raked glass, mirrors, lamps & live V-crumple!)
  out.vehicle_group = fs::make<fs::Group>();
  {
    const std::uint32_t body_hex = (cfg.vehicle == StopVehiclePreset::CitaroBus14000kg) ? 0xd99b16u
                                 : (cfg.vehicle == StopVehiclePreset::ActrosTruck18000kg ? 0xb91c1cu
                                 : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 0xdce3ebu : 0x1e3a5fu));  // Metallic dark navy Passat!
    fs::MaterialParams bm{};
    bm.color = fs::Color(body_hex);
    bm.specular = fs::Color(0xf1f5f9u);
    bm.shininess = 145.0;
    auto paint_mat = fs::phong(bm);
    paint_mat->patch = createPbrClearcoatSssPatch(0.92, 0.12, 0.04, 0.14);

    auto body_geo = fs::make<fs::BufferGeometry>();
    auto glass_geo = fs::make<fs::BufferGeometry>();
    buildDriveSimLoftedCarMeshes(*body_geo, *glass_geo, cfg.vehicle, 0.0, 0.0);

    out.vehicle_body_mesh = fs::make<fs::Mesh>(body_geo, paint_mat);
    out.vehicle_body_mesh->castShadow = true;
    out.vehicle_group->add(out.vehicle_body_mesh);

    fs::MaterialParams gm{};
    gm.color = fs::Color(0x1b2838u);
    gm.specular = fs::Color(0xffffffu);
    gm.shininess = 180.0;
    gm.transparent = true;
    gm.opacity = 0.72;
    gm.side = fs::Side::Double;
    out.vehicle_glass_mesh = fs::make<fs::Mesh>(glass_geo, fs::phong(gm));
    out.vehicle_group->add(out.vehicle_glass_mesh);

    const bool is_bus_or_truck = (cfg.vehicle == StopVehiclePreset::CitaroBus14000kg || cfg.vehicle == StopVehiclePreset::ActrosTruck18000kg);
    const double car_hw = is_bus_or_truck ? 1.24 : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 0.94 : 0.88);
    const double car_hl = (cfg.vehicle == StopVehiclePreset::CitaroBus14000kg) ? 4.10
                        : (cfg.vehicle == StopVehiclePreset::ActrosTruck18000kg ? 3.30
                        : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 2.39 : 2.28));
    const double wb_h = (cfg.vehicle == StopVehiclePreset::CitaroBus14000kg) ? 2.40
                      : (cfg.vehicle == StopVehiclePreset::ActrosTruck18000kg ? 1.95
                      : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 1.46 : 1.34));
    const double wrad = is_bus_or_truck ? 0.48 : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 0.35 : 0.33);

    // Detachable Front Bumper + Radiator Grille + German License Plate (`KS • DS 26`)
    fs::MaterialParams trim_p{};
    trim_p.color = fs::Color(0x16191fu);
    trim_p.shininess = 36.0;
    out.vehicle_bumper_mesh = fs::make<fs::Mesh>(fs::boxGeometry(car_hw * 1.88, 0.22, 0.16), fs::phong(trim_p));
    out.vehicle_bumper_mesh->position.set(0.0, 0.36, car_hl - 0.02);
    out.vehicle_bumper_mesh->castShadow = true;
    out.vehicle_group->add(out.vehicle_bumper_mesh);

    auto grille = fs::make<fs::Mesh>(fs::boxGeometry(car_hw * 0.72, 0.14, 0.06), fs::phong(trim_p));
    grille->position.set(0.0, is_bus_or_truck ? 0.85 : 0.58, car_hl - 0.01);
    out.vehicle_group->add(grille);

    fs::MaterialParams plate_m{}; plate_m.color = fs::Color(0xf8fafcu);
    auto plate_f = fs::make<fs::Mesh>(fs::boxGeometry(0.46, 0.10, 0.03), fs::phong(plate_m));
    plate_f->position.set(0.0, 0.42, car_hl + 0.02);
    out.vehicle_group->add(plate_f);

    // Crisp Headlamps, Red Tail Lamps & Side Mirrors
    fs::MaterialParams hl{}; hl.color = fs::Color(0xfefce8u); hl.emissive = fs::Color(0xfde68au); hl.emissiveIntensity = 1.65;
    fs::MaterialParams tl{}; tl.color = fs::Color(0xdc2626u); tl.emissive = fs::Color(0xb91c1cu); tl.emissiveIntensity = 1.20;
    for (double xs : {-1.0, 1.0}) {
      auto lamp = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.12, 0.06), fs::phong(hl));
      lamp->position.set(xs * (car_hw * 0.66), is_bus_or_truck ? 0.88 : 0.60, car_hl - 0.03);
      out.vehicle_group->add(lamp);
      auto tail = fs::make<fs::Mesh>(fs::boxGeometry(0.34, 0.13, 0.06), fs::phong(tl));
      tail->position.set(xs * (car_hw * 0.66), is_bus_or_truck ? 0.92 : 0.72, -car_hl + 0.02);
      out.vehicle_group->add(tail);
      // Wing mirrors
      auto mir = fs::make<fs::Mesh>(fs::boxGeometry(0.16, 0.09, 0.11), paint_mat);
      mir->position.set(xs * (car_hw + 0.06), is_bus_or_truck ? 1.65 : 0.94, wb_h - 0.52);
      out.vehicle_group->add(mir);
    }

    // 4 Rubber Tires + Multi-Tone Alloy Wheel Rims recessed cleanly inside wheel arches!
    fs::MaterialParams wm{}; wm.color = fs::Color(0x14171cu); wm.shininess = 20.0;
    fs::MaterialParams rim_m{}; rim_m.color = fs::Color(0xdbe2e9u); rim_m.shininess = 155.0;
    for (double xs : {-1.0, 1.0}) {
      for (double zs : {-wb_h, wb_h}) {
        auto wh = fs::make<fs::Mesh>(fs::cylinderGeometry(wrad, wrad, 0.22, 18), fs::phong(wm));
        wh->rotation.z = 1.5707963;
        wh->position.set(xs * (car_hw - 0.08), wrad, zs);
        wh->castShadow = true;
        out.vehicle_group->add(wh);
        auto rim = fs::make<fs::Mesh>(fs::cylinderGeometry(wrad * 0.62, wrad * 0.62, 0.236, 14), fs::phong(rim_m));
        rim->rotation.z = 1.5707963;
        rim->position.set(xs * (car_hw - 0.08), wrad, zs);
        out.vehicle_group->add(rim);
      }
    }
  }
  out.world_root->add(out.vehicle_group);

  // 14. Glowing Steel-Impact Sparks + Volumetric White Radiator Steam Plume!
  auto sp_geo = fs::make<fs::BufferGeometry>();
  auto sp_mat = createLitSphereParticlesMaterial(5.5, 2.2, "drivesim_stop_sparks");
  out.spark_cloud = fs::make<fs::Points>(sp_geo, sp_mat);
  out.spark_cloud->visible = false;
  out.world_root->add(out.spark_cloud);

  auto st_geo = fs::make<fs::BufferGeometry>();
  auto st_mat = createVolumetricPlumeMaterial(26.0, false, "drivesim_radiator_steam");
  out.steam_cloud = fs::make<fs::Points>(st_geo, st_mat);
  out.steam_cloud->visible = false;
  out.world_root->add(out.steam_cloud);

  syncDriveSimTransitStopPEScene(out, sim);
  return out;
}

void syncDriveSimTransitStopPEScene(DriveSimTransitStopPeScene& pe_scene, const DriveSimTransitStop3DSolver& sim) {
  const auto& sum = sim.summary();
  const auto& cfg = sim.config();
  const double kh = sum.kerb_height_m;

  if (pe_scene.platform_mesh) {
    pe_scene.platform_mesh->scale.set(1.0, kh, 1.0);
    pe_scene.platform_mesh->position.set(0.0, 0.5 * kh, 2.78);
  }
  if (pe_scene.tactile_group) {
    pe_scene.tactile_group->position.set(0.0, kh, -1.08);
  }

  // Update every live plastically deforming 3D column / pole shell mesh + torn anchor baseplates & concrete debris!
  const auto& cols = sim.columns();
  for (std::size_t i = 0; i < pe_scene.column_shell_meshes.size(); ++i) {
    auto& m = pe_scene.column_shell_meshes[i];
    if (i < cols.size() && m && m->geometry) {
      const auto data = sim.buildDeformedColumnMesh(i, 18, 12);
      uploadTubeShellGeometry(*m->geometry, data);
      m->visible = true;
    } else if (m) {
      m->visible = false;
    }
    if (i < pe_scene.baseplate_debris_groups.size() && pe_scene.baseplate_debris_groups[i]) {
      auto& bg = pe_scene.baseplate_debris_groups[i];
      if (i < cols.size() && (cols[i].sheared_base || cols[i].kink_deg > 24.0)) {
        bg->visible = true;
        bg->position.set(cols[i].base_x, kh, cols[i].base_z);
      } else {
        bg->visible = false;
      }
    }
  }

  // Live Plastically Bent/Twisted/V-Kinked Anthracite Roof Frame + Warped Spiderweb-Cracked VSG Roof Canopy!
  const auto& rf = sim.roof();
  if (pe_scene.roof_group) {
    const bool has_roof = (rf.mass_kg > 1.0);
    pe_scene.roof_group->visible = has_roof;
    if (has_roof) {
      if (pe_scene.roof_frame_mesh && pe_scene.roof_frame_mesh->geometry) {
        const auto rf_data = sim.buildDeformedRoofFrameMesh();
        if (!rf_data.positions.empty() && !rf_data.indices.empty()) {
          uploadTubeShellGeometry(*pe_scene.roof_frame_mesh->geometry, rf_data);
          pe_scene.roof_frame_mesh->visible = true;
        } else {
          pe_scene.roof_frame_mesh->visible = false;
        }
      }
      const auto rg_data = sim.buildDeformedRoofGlassMesh();
      if (pe_scene.roof_glass_mesh && pe_scene.roof_glass_mesh->geometry) {
        if (!rg_data.positions.empty() && !rg_data.indices.empty()) {
          auto& geo = *pe_scene.roof_glass_mesh->geometry;
          std::vector<float> pos = rg_data.positions;
          std::vector<float> nrm = rg_data.normals;
          std::vector<float> col = rg_data.colors;
          geo.setAttribute("position", fs::attr(std::move(pos), 3));
          geo.setAttribute("normal", fs::attr(std::move(nrm), 3));
          geo.setAttribute("color", fs::attr(std::move(col), 3));
          geo.setIndex(rg_data.indices);
          geo.computeBoundingSphere();
          pe_scene.roof_glass_mesh->visible = true;
        } else {
          pe_scene.roof_glass_mesh->visible = false;
        }
      }
      if (pe_scene.roof_crack_lines && pe_scene.roof_crack_lines->geometry) {
        if (!rg_data.crack_line_pos.empty()) {
          std::vector<float> lp = rg_data.crack_line_pos;
          std::vector<float> lc = rg_data.crack_line_col;
          pe_scene.roof_crack_lines->geometry->setAttribute("position", fs::attr(std::move(lp), 3));
          pe_scene.roof_crack_lines->geometry->setAttribute("color", fs::attr(std::move(lc), 3));
          pe_scene.roof_crack_lines->geometry->computeBoundingSphere();
          pe_scene.roof_crack_lines->visible = true;
        } else {
          pe_scene.roof_crack_lines->visible = false;
        }
      }
    }
  }

  // Sync authentic 1-to-1 stopmodels.cpp dynamic 6-DOF furniture assemblies
  if (pe_scene.citylight_group) pe_scene.citylight_group->visible = false;
  if (pe_scene.zeichen224_group) pe_scene.zeichen224_group->visible = false;
  if (pe_scene.timetable_group) pe_scene.timetable_group->visible = false;
  if (pe_scene.dfi_board_group) pe_scene.dfi_board_group->visible = false;
  if (pe_scene.litter_bin_group) pe_scene.litter_bin_group->visible = false;
  for (auto& sl : pe_scene.bench_slat_meshes) if (sl) sl->visible = false;

  std::size_t slat_idx = 0;
  for (const auto& d : sim.debris()) {
    if (!d.active || d.is_glass_shard) continue;
    if (d.label == "citylight_poster_box" && pe_scene.citylight_group) {
      pe_scene.citylight_group->visible = true;
      pe_scene.citylight_group->position.set(d.x, d.y, d.z);
      pe_scene.citylight_group->rotation.set(d.rx, d.ry, d.rz);
    } else if (d.label == "zeichen_224_h_disk" && pe_scene.zeichen224_group) {
      pe_scene.zeichen224_group->visible = true;
      pe_scene.zeichen224_group->position.set(d.x, d.y, d.z);
      pe_scene.zeichen224_group->rotation.set(d.rx, d.ry, d.rz);
    } else if (d.label == "timetable_case" && pe_scene.timetable_group) {
      pe_scene.timetable_group->visible = true;
      pe_scene.timetable_group->position.set(d.x, d.y, d.z);
      pe_scene.timetable_group->rotation.set(d.rx, d.ry, d.rz);
    } else if (d.label == "dfi_amber_led_housing" && pe_scene.dfi_board_group) {
      pe_scene.dfi_board_group->visible = true;
      pe_scene.dfi_board_group->position.set(d.x, d.y, d.z);
      pe_scene.dfi_board_group->rotation.set(d.rx, d.ry, d.rz);
    } else if (d.label == "steel_litter_bin" && pe_scene.litter_bin_group) {
      pe_scene.litter_bin_group->visible = true;
      pe_scene.litter_bin_group->position.set(d.x, d.y, d.z);
      pe_scene.litter_bin_group->rotation.set(d.rx, d.ry, d.rz);
    } else if (d.label == "bench_wood_slat" && slat_idx < pe_scene.bench_slat_meshes.size()) {
      auto& sl = pe_scene.bench_slat_meshes[slat_idx++];
      if (sl) {
        sl->visible = true;
        sl->position.set(d.x, d.y, d.z);
        sl->rotation.set(d.rx, d.ry, d.rz);
        sl->scale.set(d.sx, d.sy, d.sz);
      }
    }
  }

  // Sync live 384-Prism Crystal-Clear Optical Glass 2.0 Voronoi Mesh + Crack Web + Glass Powder Spall Mist!
  const auto gdata = sim.buildOpticalStopGlassMesh();
  if (pe_scene.optical_glass_mesh && pe_scene.optical_glass_mesh->geometry) {
    if (!gdata.positions.empty() && !gdata.indices.empty()) {
      pe_scene.optical_glass_mesh->visible = true;
      auto& geo = *pe_scene.optical_glass_mesh->geometry;
      std::vector<float> pos = gdata.positions;
      std::vector<float> nrm = gdata.normals;
      std::vector<float> col = gdata.colors;
      geo.setAttribute("position", fs::attr(std::move(pos), 3));
      geo.setAttribute("normal", fs::attr(std::move(nrm), 3));
      geo.setAttribute("color", fs::attr(std::move(col), 3));
      geo.setIndex(gdata.indices);
      geo.computeBoundingSphere();
    } else {
      pe_scene.optical_glass_mesh->visible = false;
    }
  }
  if (pe_scene.glass_crack_lines && pe_scene.glass_crack_lines->geometry) {
    if (!gdata.crack_line_pos.empty()) {
      pe_scene.glass_crack_lines->visible = true;
      std::vector<float> lp = gdata.crack_line_pos;
      std::vector<float> lc = gdata.crack_line_col;
      pe_scene.glass_crack_lines->geometry->setAttribute("position", fs::attr(std::move(lp), 3));
      pe_scene.glass_crack_lines->geometry->setAttribute("color", fs::attr(std::move(lc), 3));
      pe_scene.glass_crack_lines->geometry->computeBoundingSphere();
    } else {
      pe_scene.glass_crack_lines->visible = false;
    }
  }
  if (pe_scene.glass_spall_points && pe_scene.glass_spall_points->geometry) {
    if (!gdata.spall_positions.empty()) {
      pe_scene.glass_spall_points->visible = true;
      std::vector<float> sp = gdata.spall_positions;
      std::vector<float> sc = gdata.spall_colors;
      pe_scene.glass_spall_points->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.glass_spall_points->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
      pe_scene.glass_spall_points->geometry->computeBoundingSphere();
    } else {
      pe_scene.glass_spall_points->visible = false;
    }
  }

  // Sync Authentic DriveSim Lofted Car Pose (with Suspension Pitch/Roll/Yaw) + Live V-Crumple Nose Mesh!
  if (pe_scene.vehicle_group) {
    pe_scene.vehicle_group->position.set(sum.vehicle_x_m, sum.vehicle_y_m, sum.vehicle_z_m);
    pe_scene.vehicle_group->rotation.set(sum.vehicle_pitch_rad, sum.vehicle_yaw_rad, sum.vehicle_roll_rad);
    if (pe_scene.vehicle_body_mesh && pe_scene.vehicle_body_mesh->geometry &&
        pe_scene.vehicle_glass_mesh && pe_scene.vehicle_glass_mesh->geometry) {
      buildDriveSimLoftedCarMeshes(*pe_scene.vehicle_body_mesh->geometry,
                                   *pe_scene.vehicle_glass_mesh->geometry,
                                   cfg.vehicle, sum.hood_crush_01, sum.hood_impact_lat_m);
    }
    if (pe_scene.vehicle_glass_mesh && pe_scene.vehicle_glass_mesh->material) {
      pe_scene.vehicle_glass_mesh->material->color = fs::Color(sum.windshield_cracked ? 0xdbeafeu : 0x1b2838u);
      pe_scene.vehicle_glass_mesh->material->opacity = sum.windshield_cracked ? 0.88 : 0.72;
    }
    if (pe_scene.vehicle_bumper_mesh) {
      const double car_hl = (cfg.vehicle == StopVehiclePreset::CitaroBus14000kg) ? 4.10
                          : (cfg.vehicle == StopVehiclePreset::ActrosTruck18000kg ? 3.30
                          : (cfg.vehicle == StopVehiclePreset::VwT4Van2400kg ? 2.39 : 2.28));
      if (sum.bumper_detached) {
        pe_scene.vehicle_bumper_mesh->position.set(sum.hood_impact_lat_m * 0.25, 0.20, car_hl + 0.07);
        pe_scene.vehicle_bumper_mesh->rotation.set(0.22, -0.22 * sum.hood_crush_01, 0.14);
      } else {
        pe_scene.vehicle_bumper_mesh->position.set(0.0, 0.36, car_hl - 0.02);
        pe_scene.vehicle_bumper_mesh->rotation.set(0.0, 0.0, 0.0);
      }
    }
  }

  // Steel-Impact Sparks + Volumetric White Radiator Steam Plume!
  const double nose_x = sum.vehicle_x_m + std::sin(sum.vehicle_yaw_rad) * 1.95;
  const double nose_z = sum.vehicle_z_m + std::cos(sum.vehicle_yaw_rad) * 1.95;
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    pe_scene.spark_cloud->visible = (sum.active_sparks > 0);
    if (sum.active_sparks > 0) {
      const int nsp = sum.active_sparks;
      std::vector<float> sp, sc;
      sp.reserve(static_cast<std::size_t>(nsp) * 3);
      sc.reserve(static_cast<std::size_t>(nsp) * 3);
      for (int k = 0; k < nsp; ++k) {
        const double ang = 6.2831853 * static_cast<double>(k) / static_cast<double>(nsp) + sum.sim_time_s * 6.5;
        const double r = 0.10 + 0.85 * std::fmod(sum.sim_time_s * 3.1 + 0.17 * static_cast<double>(k), 1.0);
        sp.push_back(static_cast<float>(nose_x + r * std::cos(ang)));
        sp.push_back(static_cast<float>(kh + 0.35 + 0.78 * std::abs(std::sin(ang * 2.1))));
        sp.push_back(static_cast<float>(nose_z + r * std::sin(ang)));
        const bool elec = (sum.dfi_board_knocked && (k % 3 == 0));
        sc.push_back(elec ? 0.65f : 1.0f);
        sc.push_back(elec ? 0.92f : 0.78f);
        sc.push_back(elec ? 1.0f : 0.18f);
      }
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
    }
  }
  if (pe_scene.steam_cloud && pe_scene.steam_cloud->geometry) {
    const bool show_steam = (sum.hood_crush_01 > 0.12);
    pe_scene.steam_cloud->visible = show_steam;
    if (show_steam) {
      constexpr int kSteam = 36;
      std::vector<float> stp, stc;
      stp.reserve(kSteam * 3);
      stc.reserve(kSteam * 3);
      for (int k = 0; k < kSteam; ++k) {
        const double phase = std::fmod(sum.sim_time_s * 0.9 + static_cast<double>(k) / static_cast<double>(kSteam), 1.0);
        const double ang = static_cast<double>(k) * 2.39996;
        const double rad = 0.12 + 0.55 * phase;
        stp.push_back(static_cast<float>(nose_x + rad * std::cos(ang) - 0.15 * phase));
        stp.push_back(static_cast<float>(kh + 0.72 + 1.45 * phase));
        stp.push_back(static_cast<float>(nose_z + rad * std::sin(ang)));
        const float lum = static_cast<float>(0.82 - 0.25 * phase);
        stc.push_back(lum); stc.push_back(lum * 1.02f); stc.push_back(lum * 1.05f);
      }
      pe_scene.steam_cloud->geometry->setAttribute("position", fs::attr(std::move(stp), 3));
      pe_scene.steam_cloud->geometry->setAttribute("color", fs::attr(std::move(stc), 3));
      pe_scene.steam_cloud->geometry->computeBoundingSphere();
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 89: Realistic Multi-Type Polygonal Glass Fracture & TIR Crack Propagation (90 Total Live PE 3D Scenes!)
GlassFracturePeScene buildGlassFracture3DPEScene(const GlassFracture3DSolver& sim) {
  auto base = makeStudioBaseScene("ms_glass_fracture_89", 0.36, 0.98, -1.78, 0.0, 0.88, 0.0);
  GlassFracturePeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;

  const auto& cfg = sim.config();
  const double W = std::clamp(cfg.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg.height_m, 0.3, 2.5);
  const double cy = 0.88;
  const double bar = 0.052;
  const bool is_auto_windshield = (cfg.glass == GlassMaterialKind::LaminatedWindshieldVsg ||
                                   cfg.glass == GlassMaterialKind::ArmoredBulletproofBr7);
  const double cz_edge = (cfg.glass == GlassMaterialKind::LaminatedWindshieldVsg)
                             ? -std::clamp(cfg.crown_depth_m, 0.0, 0.16)
                             : 0.0;

  // 1. High-Contrast Euro-NCAP / DriveSim Calibration Test-Bay Backdrop Wall behind the glass (-Z side)!
  // Enables true real-time Screen-Space Refraction & optical distortion visibility through every 3D glass shard!
  {
    fs::MaterialParams bm{};
    bm.map = proceduralCrashTestWallTexture();
    bm.color = fs::Color(0xeef4fcu);
    bm.emissive = fs::Color(0x4a5b72u);
    bm.emissiveIntensity = 0.55;
    bm.shininess = 18.0;
    bm.side = fs::Side::Front;
    bm.name = "glass_test_bay_backdrop";
    out.backdrop_wall = fs::make<fs::Mesh>(fs::planeGeometry(5.6, 3.2), fs::phong(bm));
    out.backdrop_wall->position.set(0.0, 1.38, -1.65);
    out.backdrop_wall->rotation.y = 0.0;  // Face toward +Z default orbit camera!
    out.backdrop_wall->receiveShadow = true;
    out.scene->add(out.backdrop_wall);

    // Contrasting yellow/black calibration witness poles placed directly behind the glass (z = -0.68 m)
    fs::MaterialParams ymat{};
    ymat.color = fs::Color(0xfacc15u);
    ymat.shininess = 55.0;
    auto pole_y = fs::phong(ymat);
    fs::MaterialParams bmat{};
    bmat.color = fs::Color(0x111827u);
    bmat.shininess = 40.0;
    auto pole_b = fs::phong(bmat);
    for (double px : {-0.48, 0.48}) {
      for (int seg = 0; seg < 6; ++seg) {
        auto cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(0.024, 0.024, 0.24, 12), (seg % 2 == 0) ? pole_y : pole_b);
        cyl->position.set(px, 0.12 + static_cast<double>(seg) * 0.24, -0.68);
        cyl->castShadow = true;
        out.scene->add(cyl);
      }
    }
  }

  // 2. Detailed Automotive A-Pillar / Architectural Glazing Frame + Rubber Gasket + Test Stand
  out.frame_group = fs::make<fs::Group>();
  {
    fs::MaterialParams fm{};
    fm.color = fs::Color(is_auto_windshield ? 0x263140u : 0x526071u);
    fm.specular = fs::Color(0xcbd5e1u);
    fm.shininess = 96.0;
    auto metal_mat = fs::phong(fm);
    metal_mat->patch = createMetallicIblBumpPatch(0.82, 0.24, 0.22);

    fs::MaterialParams gask_p{};
    gask_p.color = fs::Color(0x0b0f16u);
    gask_p.shininess = 18.0;
    auto gasket_mat = fs::phong(gask_p);

    // Top & bottom curved/straight structural header beams + inner rubber seal
    auto top = fs::make<fs::Mesh>(fs::boxGeometry(W + 2.0 * bar, bar, 0.075), metal_mat);
    top->position.set(0.0, cy + 0.5 * H + 0.5 * bar, 0.55 * cz_edge);
    top->castShadow = true;
    out.frame_group->add(top);

    auto top_seal = fs::make<fs::Mesh>(fs::boxGeometry(W + 0.02, 0.018, 0.045), gasket_mat);
    top_seal->position.set(0.0, cy + 0.5 * H + 0.004, 0.55 * cz_edge);
    out.frame_group->add(top_seal);

    auto bot = fs::make<fs::Mesh>(fs::boxGeometry(W + 2.0 * bar, bar * 1.15, 0.095), metal_mat);
    bot->position.set(0.0, cy - 0.5 * H - 0.55 * bar, 0.55 * cz_edge);
    bot->castShadow = true;
    out.frame_group->add(bot);

    auto bot_seal = fs::make<fs::Mesh>(fs::boxGeometry(W + 0.02, 0.020, 0.050), gasket_mat);
    bot_seal->position.set(0.0, cy - 0.5 * H - 0.005, 0.55 * cz_edge);
    out.frame_group->add(bot_seal);

    // Automotive cowl / dashboard sill beneath windshield for authentic DriveSim car context!
    if (is_auto_windshield) {
      auto cowl = fs::make<fs::Mesh>(fs::boxGeometry(W + 0.20, 0.09, 0.34), gasket_mat);
      cowl->position.set(0.0, cy - 0.5 * H - 0.085, cz_edge - 0.10);
      cowl->receiveShadow = true;
      out.frame_group->add(cowl);
    }

    for (double sx : {-1.0, 1.0}) {
      auto pillar = fs::make<fs::Mesh>(fs::boxGeometry(bar, H + 2.0 * bar, 0.085), metal_mat);
      pillar->position.set(sx * (0.5 * W + 0.5 * bar), cy, cz_edge);
      pillar->castShadow = true;
      out.frame_group->add(pillar);

      auto side_seal = fs::make<fs::Mesh>(fs::boxGeometry(0.018, H + 0.01, 0.048), gasket_mat);
      side_seal->position.set(sx * (0.5 * W + 0.004), cy, cz_edge);
      out.frame_group->add(side_seal);

      // Heavy laboratory pedestal stanchion + floor foot plate
      const double leg_h = std::max(0.12, cy - 0.5 * H - 0.04);
      auto leg = fs::make<fs::Mesh>(fs::boxGeometry(0.068, leg_h, 0.13), metal_mat);
      leg->position.set(sx * (0.5 * W + 0.5 * bar), 0.5 * leg_h, cz_edge);
      leg->castShadow = true;
      out.frame_group->add(leg);

      auto foot = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.026, 0.34), metal_mat);
      foot->position.set(sx * (0.5 * W + 0.5 * bar), 0.013, cz_edge);
      foot->receiveShadow = true;
      out.frame_group->add(foot);
    }
  }
  out.scene->add(out.frame_group);

  // 3. Physically-Based Dielectric Optical 3D Fractured Glass Mesh (Refraction + Dispersion + Fresnel + TIR Bevels!)
  auto glass_geo = fs::make<fs::BufferGeometry>();
  double ior = 1.52, tr = 0.88, tg = 0.97, tb = 0.94, eg = 0.58;
  if (cfg.glass == GlassMaterialKind::ArmoredBulletproofBr7) {
    ior = 1.54; tr = 0.70; tg = 0.92; tb = 0.84; eg = 0.92;  // Thick greenish multi-layer ballistic glass!
  } else if (cfg.glass == GlassMaterialKind::PolycarbonateHeadlightLens) {
    ior = 1.585; tr = 0.96; tg = 0.98; tb = 1.00; eg = 0.08;
  } else if (cfg.glass == GlassMaterialKind::ChemicallyTemperedGorilla) {
    ior = 1.51; tr = 0.86; tg = 0.94; tb = 1.00; eg = 0.30;
  } else if (cfg.glass == GlassMaterialKind::AnnealedFloatWindow) {
    ior = 1.52; tr = 0.90; tg = 0.98; tb = 0.95; eg = 0.65;
  }
  auto glass_mat = createFracturedGlassOpticalMaterial(ior, tr, tg, tb, eg, "polygonal_fracturing_glass");
  out.glass_prism_mesh = fs::make<fs::Mesh>(glass_geo, glass_mat);
  out.glass_prism_mesh->position.set(0.0, cy, 0.0);
  out.glass_prism_mesh->castShadow = false;
  out.scene->add(out.glass_prism_mesh);

  // 4. Stretched / Torn PVB Polymer Interlayer Membrane (for VSG Windshield & Tinted ESG!)
  auto pvb_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams pvb_p{};
  pvb_p.color = fs::Color(0xdbeafeu);
  pvb_p.specular = fs::Color(0xffffffu);
  pvb_p.shininess = 90.0;
  pvb_p.transparent = true;
  pvb_p.opacity = 0.22;
  pvb_p.depthWrite = false;
  pvb_p.side = fs::Side::Double;
  pvb_p.name = "glass_pvb_interlayer";
  out.pvb_membrane_mesh = fs::make<fs::Mesh>(pvb_geo, fs::phong(pvb_p));
  out.pvb_membrane_mesh->position.set(0.0, cy, 0.0);
  out.pvb_membrane_mesh->visible = false;
  out.scene->add(out.pvb_membrane_mesh);

  // 5. Dual-Ply Parallax Luminous Silver-White Total Internal Reflection (TIR) Crack Network Lines!
  auto crack_geo = fs::make<fs::BufferGeometry>();
  fs::MaterialParams cm{};
  cm.vertexColors = true;
  cm.transparent = true;
  cm.opacity = 0.92;
  cm.depthWrite = false;
  cm.name = "glass_tir_cracks";
  auto crack_mat = fs::lineBasic(cm);
  out.crack_lines = fs::make<fs::LineSegments>(crack_geo, crack_mat);
  out.crack_lines->position.set(0.0, cy, 0.0);
  out.scene->add(out.crack_lines);

  // 6. Ballistic Glass-Powder & Sparkling Micro-Splinter Spall Cloud (High-Speed Camera Mist!)
  auto spall_geo = fs::make<fs::BufferGeometry>();
  auto spall_mat = createLitSphereParticlesMaterial(4.5, 1.35, "glass_spall_mist");
  out.spall_points = fs::make<fs::Points>(spall_geo, spall_mat);
  out.spall_points->position.set(0.0, cy, 0.0);
  out.spall_points->visible = false;
  out.scene->add(out.spall_points);

  // 7. Realistic 3D Impactor Assembly (distinct physical geometry per impactor type!)
  out.impactor_group = fs::make<fs::Group>();
  {
    fs::MaterialParams im{};
    im.shininess = 110.0;
    if (cfg.impactor == GlassImpactorKind::PedestrianHeadform45kg) {
      // Euro-NCAP 4.5 kg instrumented aluminum + vinyl pedestrian headform with yellow/black sensor band!
      im.color = fs::Color(0xd97706u);
      im.specular = fs::Color(0xfef3c7u);
      auto head = fs::make<fs::Mesh>(fs::sphereGeometry(0.082, 20, 16), fs::phong(im));
      head->castShadow = true;
      out.impactor_mesh = head;
      out.impactor_group->add(head);

      fs::MaterialParams band_p{};
      band_p.color = fs::Color(0x1e293bu);
      band_p.specular = fs::Color(0x94a3b8u);
      band_p.shininess = 130.0;
      auto band = fs::make<fs::Mesh>(fs::cylinderGeometry(0.084, 0.084, 0.024, 20), fs::phong(band_p));
      band->rotation.x = 1.5707963267948966;
      out.impactor_group->add(band);
    } else if (cfg.impactor == GlassImpactorKind::CeramicSparkPlugTip) {
      // Glazed white Al2O3 ceramic spark plug shard with steel hex body!
      im.color = fs::Color(0xf8fafcu);
      im.specular = fs::Color(0xffffffu);
      auto tip = fs::make<fs::Mesh>(fs::coneGeometry(0.016, 0.048, 8), fs::phong(im));
      tip->rotation.x = 1.5707963267948966;
      tip->position.set(0.0, 0.0, 0.014);
      out.impactor_mesh = tip;
      out.impactor_group->add(tip);

      fs::MaterialParams hex_p{};
      hex_p.color = fs::Color(0x64748bu);
      hex_p.shininess = 140.0;
      auto base_hex = fs::make<fs::Mesh>(fs::cylinderGeometry(0.018, 0.018, 0.032, 6), fs::phong(hex_p));
      base_hex->rotation.x = 1.5707963267948966;
      base_hex->position.set(0.0, 0.0, -0.022);
      out.impactor_group->add(base_hex);
    } else if (cfg.impactor == GlassImpactorKind::Rifle762ApBullet) {
      // Brass-copper 7.62x51 AP bullet with black hardened steel armor-piercing tip!
      im.color = fs::Color(0xd97706u);
      im.specular = fs::Color(0xfde68au);
      auto jacket = fs::make<fs::Mesh>(fs::cylinderGeometry(0.014, 0.014, 0.046, 12), fs::phong(im));
      jacket->rotation.x = 1.5707963267948966;
      out.impactor_mesh = jacket;
      out.impactor_group->add(jacket);

      fs::MaterialParams ap_p{};
      ap_p.color = fs::Color(0x111827u);
      ap_p.specular = fs::Color(0x94a3b8u);
      ap_p.shininess = 160.0;
      auto nose = fs::make<fs::Mesh>(fs::coneGeometry(0.014, 0.034, 12), fs::phong(ap_p));
      nose->rotation.x = 1.5707963267948966;
      nose->position.set(0.0, 0.0, 0.040);
      out.impactor_group->add(nose);
    } else if (cfg.impactor == GlassImpactorKind::HeavySteelPoleCorner) {
      // Heavy industrial steel crash pole with hazard-yellow collar!
      im.color = fs::Color(0x475569u);
      im.specular = fs::Color(0xcbd5e1u);
      auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.055, 0.055, 0.42, 16), fs::phong(im));
      pole->rotation.x = 1.5707963267948966;
      pole->castShadow = true;
      out.impactor_mesh = pole;
      out.impactor_group->add(pole);

      fs::MaterialParams haz_p{};
      haz_p.color = fs::Color(0xfacc15u);
      auto ring = fs::make<fs::Mesh>(fs::cylinderGeometry(0.057, 0.057, 0.07, 16), fs::phong(haz_p));
      ring->rotation.x = 1.5707963267948966;
      ring->position.set(0.0, 0.0, 0.14);
      out.impactor_group->add(ring);
    } else {
      // Angular crushed highway granite gravel stone
      im.color = fs::Color(0x94a3b8u);
      im.flatShading = true;
      im.shininess = 28.0;
      auto rock = fs::make<fs::Mesh>(fs::sphereGeometry(0.028, 7, 5), fs::phong(im));
      rock->scale.set(1.25, 0.85, 1.05);
      rock->castShadow = true;
      out.impactor_mesh = rock;
      out.impactor_group->add(rock);
    }
  }
  out.scene->add(out.impactor_group);

  syncGlassFracture3DPEScene(out, sim);
  return out;
}

void syncGlassFracture3DPEScene(GlassFracturePeScene& pe_scene, const GlassFracture3DSolver& sim) {
  const auto data = sim.buildFracturedGlassMesh();
  if (pe_scene.glass_prism_mesh && pe_scene.glass_prism_mesh->geometry && !data.positions.empty() && !data.indices.empty()) {
    auto& geo = *pe_scene.glass_prism_mesh->geometry;
    std::vector<float> pos = data.positions;
    std::vector<float> nrm = data.normals;
    std::vector<float> col = data.colors;
    geo.setAttribute("position", fs::attr(std::move(pos), 3));
    if (nrm.size() == data.positions.size()) {
      geo.setAttribute("normal", fs::attr(std::move(nrm), 3));
    } else {
      geo.computeVertexNormals();
    }
    geo.setAttribute("color", fs::attr(std::move(col), 3));
    geo.setIndex(data.indices);
    geo.computeBoundingSphere();
  }
  if (pe_scene.pvb_membrane_mesh && pe_scene.pvb_membrane_mesh->geometry) {
    if (!data.pvb_positions.empty() && !data.pvb_indices.empty()) {
      pe_scene.pvb_membrane_mesh->visible = true;
      auto& pgeo = *pe_scene.pvb_membrane_mesh->geometry;
      std::vector<float> pp = data.pvb_positions;
      std::vector<float> pn = data.pvb_normals;
      pgeo.setAttribute("position", fs::attr(std::move(pp), 3));
      pgeo.setAttribute("normal", fs::attr(std::move(pn), 3));
      pgeo.setIndex(data.pvb_indices);
      pgeo.computeBoundingSphere();
    } else {
      pe_scene.pvb_membrane_mesh->visible = false;
    }
  }
  if (pe_scene.crack_lines && pe_scene.crack_lines->geometry) {
    if (!data.crack_line_pos.empty()) {
      pe_scene.crack_lines->visible = true;
      std::vector<float> lp = data.crack_line_pos;
      std::vector<float> lc = data.crack_line_col;
      pe_scene.crack_lines->geometry->setAttribute("position", fs::attr(std::move(lp), 3));
      pe_scene.crack_lines->geometry->setAttribute("color", fs::attr(std::move(lc), 3));
      pe_scene.crack_lines->geometry->computeBoundingSphere();
    } else {
      pe_scene.crack_lines->visible = false;
    }
  }
  if (pe_scene.spall_points && pe_scene.spall_points->geometry) {
    if (!data.spall_positions.empty()) {
      pe_scene.spall_points->visible = true;
      std::vector<float> sp = data.spall_positions;
      std::vector<float> sc = data.spall_colors;
      pe_scene.spall_points->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.spall_points->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
      pe_scene.spall_points->geometry->computeBoundingSphere();
    } else {
      pe_scene.spall_points->visible = false;
    }
  }
  if (pe_scene.impactor_group) {
    const auto& cfg = sim.config();
    const auto& sum = sim.summary();
    const bool hide_imp = (cfg.impactor == GlassImpactorKind::FrameRackingTwist);
    pe_scene.impactor_group->visible = !hide_imp;
    if (!hide_imp) {
      const double W = std::clamp(cfg.width_m, 0.4, 3.0);
      const double H = std::clamp(cfg.height_m, 0.3, 2.5);
      const double hx = (std::clamp(cfg.impact_u, 0.08, 0.92) - 0.5) * W;
      const double hy = 0.88 + (std::clamp(cfg.impact_v, 0.08, 0.92) - 0.5) * H;
      pe_scene.impactor_group->position.set(hx, hy, sum.impactor_z_m);
      // Spin gravel stone / spark plug naturally during flight
      if (cfg.impactor == GlassImpactorKind::HighwayGravelStone || cfg.impactor == GlassImpactorKind::CeramicSparkPlugTip) {
        pe_scene.impactor_group->rotation.z = sum.sim_time_s * 11.0;
      }
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// Scene 90: SOTA 9.0 500-Ton Industrial Hydraulic Press & Multi-Material Progressive Fracture Lab (91 Total Live PE 3D Scenes!)
HydraulicPressSota9PeScene buildHydraulicPressSota9PEScene(const HydraulicPressSota9Solver& sim) {
  auto base = makeStudioBaseScene("ms_hydraulic_press_sota_90", 0.34, 0.30, 0.72, 0.0, 0.14, 0.0);
  HydraulicPressSota9PeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;
  out.scene->background = fs::Color(0xdce5eeu);

  // 1. High-Contrast Industrial Material Testing Lab Calibration Wall behind the press (enables true Optical Glass 2.0 refraction!)
  {
    fs::MaterialParams bm{};
    bm.map = proceduralCrashTestWallTexture();
    bm.color = fs::Color(0xf1f5f9u);
    bm.emissive = fs::Color(0x64748bu);
    bm.emissiveIntensity = 0.42;
    bm.shininess = 16.0;
    auto wall = fs::make<fs::Mesh>(fs::planeGeometry(2.4, 1.5), fs::phong(bm));
    wall->position.set(0.0, 0.45, -0.58);
    wall->receiveShadow = true;
    out.scene->add(wall);

    // Concrete workshop floor slab below base bolster
    fs::MaterialParams fl{};
    fl.color = fs::Color(0x9ea5aeu);
    fl.map = proceduralConcreteMasonryTexture();
    fl.shininess = 14.0;
    auto floor = fs::make<fs::Mesh>(fs::boxGeometry(3.2, 0.04, 2.8), fs::phong(fl));
    floor->position.set(0.0, -0.10, 0.0);
    floor->receiveShadow = true;
    out.scene->add(floor);
  }

  // 2. Industrial 4-Column 500-Ton Hydraulic Press Frame (Cast-iron blue-steel base/crown, 4 chrome tie-rods, hazard-red cylinder)
  out.press_frame_group = fs::make<fs::Group>();
  {
    fs::MaterialParams body_p{};
    body_p.color = fs::Color(0x233346u);
    body_p.specular = fs::Color(0xcbd5e1u);
    body_p.shininess = 85.0;
    auto body_mat = fs::phong(body_p);
    body_mat->patch = createMetallicIblBumpPatch(0.75, 0.30, 0.18);

    fs::MaterialParams red_p{};
    red_p.color = fs::Color(0xb91c1cu);
    red_p.specular = fs::Color(0xfecacau);
    red_p.shininess = 135.0;
    auto red_mat = fs::phong(red_p);
    red_mat->patch = createPbrClearcoatSssPatch(0.92, 0.14, 0.04, 0.10);

    fs::MaterialParams chrome_p{};
    chrome_p.color = fs::Color(0xe2e8f0u);
    chrome_p.specular = fs::Color(0xffffffu);
    chrome_p.shininess = 185.0;
    auto chrome_mat = fs::phong(chrome_p);
    chrome_mat->patch = createMetallicIblBumpPatch(0.95, 0.10, 0.08);

    fs::MaterialParams steel_p{};
    steel_p.color = fs::Color(0x7c8794u);
    steel_p.specular = fs::Color(0xf8fafcu);
    steel_p.shininess = 150.0;
    auto platen_mat = fs::phong(steel_p);
    platen_mat->patch = createMetallicIblBumpPatch(0.88, 0.18, 0.14);

    // Heavy cast-iron base bolster (top sits below y = -0.025 so machined anvil top is strictly y = 0.000!)
    auto base_blk = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.055, 0.54), body_mat);
    base_blk->position.set(0.0, -0.0525, 0.0);
    base_blk->receiveShadow = true;
    base_blk->castShadow = true;
    out.press_frame_group->add(base_blk);

    // Hardened ground tool-steel lower compression anvil pad (top surface strictly at y = 0.000 m!)
    auto anvil = fs::make<fs::Mesh>(fs::cylinderGeometry(0.145, 0.155, 0.025, 32), platen_mat);
    anvil->position.set(0.0, -0.0125, 0.0);
    anvil->receiveShadow = true;
    out.press_frame_group->add(anvil);

    // Concentric machined alignment ring on lower platen
    fs::MaterialParams ring_p{}; ring_p.color = fs::Color(0xfacc15u); ring_p.shininess = 45.0;
    auto haz_front = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.012, 0.014), fs::phong(ring_p));
    haz_front->position.set(0.0, -0.028, 0.272);
    out.press_frame_group->add(haz_front);

    // 4 Mirror-Polished Chrome Tie-Columns + Hex Nuts (open-throat daylight height = 0.54 m for 100% specimen visibility!)
    for (double sx : {-0.24, 0.24}) {
      for (double sz : {-0.19, 0.19}) {
        auto rod = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.022, 0.56, 16), chrome_mat);
        rod->position.set(sx, 0.255, sz);
        rod->castShadow = true;
        out.press_frame_group->add(rod);
        for (double ny : {-0.016, 0.525}) {
          auto nut = fs::make<fs::Mesh>(fs::cylinderGeometry(0.034, 0.034, 0.022, 6), platen_mat);
          nut->position.set(sx, ny, sz);
          out.press_frame_group->add(nut);
        }
      }
    }

    // Upper Crown Crosshead + Hazard-Red 500t Hydraulic Main Cylinder
    auto crown = fs::make<fs::Mesh>(fs::boxGeometry(0.66, 0.075, 0.52), body_mat);
    crown->position.set(0.0, 0.485, 0.0);
    crown->castShadow = true;
    out.press_frame_group->add(crown);

    auto cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(0.105, 0.105, 0.24, 24), red_mat);
    cyl->position.set(0.0, 0.64, 0.0);
    cyl->castShadow = true;
    out.press_frame_group->add(cyl);

    // Live Pressure Gauge Housing & Dynamic Fill Bar cleanly beside Front-Right Tie-Column!
    fs::MaterialParams gbox{}; gbox.color = fs::Color(0x0f172au);
    auto housing = fs::make<fs::Mesh>(fs::boxGeometry(0.036, 0.22, 0.024), fs::phong(gbox));
    housing->position.set(0.355, 0.18, 0.19);
    out.press_frame_group->add(housing);

    fs::MaterialParams gfill{}; gfill.color = fs::Color(0x22c55eu); gfill.emissive = fs::Color(0x16a34au); gfill.emissiveIntensity = 0.85;
    out.gauge_fill_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.022, 0.19, 0.028), fs::phong(gfill));
    out.gauge_fill_mesh->position.set(0.355, 0.09, 0.19);
    out.press_frame_group->add(out.gauge_fill_mesh);

    // 3. Moving Open-Throat Hydraulic Ram Assembly (cylindrical tool-steel punch keeps crushed specimen 100% visible!)
    out.ram_group = fs::make<fs::Group>();
    auto upper_platen = fs::make<fs::Mesh>(fs::cylinderGeometry(0.132, 0.132, 0.032, 32), platen_mat);
    upper_platen->position.set(0.0, 0.016, 0.0);
    upper_platen->castShadow = true;
    out.ram_group->add(upper_platen);

    auto punch_neck = fs::make<fs::Mesh>(fs::cylinderGeometry(0.072, 0.082, 0.11, 24), platen_mat);
    punch_neck->position.set(0.0, 0.085, 0.0);
    punch_neck->castShadow = true;
    out.ram_group->add(punch_neck);

    auto slide_plate = fs::make<fs::Mesh>(fs::boxGeometry(0.54, 0.044, 0.44), body_mat);
    slide_plate->position.set(0.0, 0.160, 0.0);
    slide_plate->castShadow = true;
    out.ram_group->add(slide_plate);

    auto piston = fs::make<fs::Mesh>(fs::cylinderGeometry(0.062, 0.062, 0.36, 22), chrome_mat);
    piston->position.set(0.0, 0.355, 0.0);
    piston->castShadow = true;
    out.ram_group->add(piston);
    out.scene->add(out.ram_group);
  }
  out.scene->add(out.press_frame_group);

  // 4. Live Deformable 3D Specimen Mesh (Concertina Al/Steel Tube, Mooney-Rivlin J=1 Rubber, C30 Concrete, 52100 Ball, Paper Ream)
  {
    auto sp_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams smp{};
    smp.vertexColors = true;
    smp.side = fs::Side::Double;
    smp.specular = fs::Color(0xf1f5f9u);
    smp.shininess = 108.0;
    auto sp_mat = fs::phong(smp);
    out.specimen_mesh = fs::make<fs::Mesh>(sp_geo, sp_mat);
    out.specimen_mesh->castShadow = true;
    out.specimen_mesh->receiveShadow = true;
    out.scene->add(out.specimen_mesh);
  }

  // 5. Optical Glass 2.0 Screen-Space Refractive Tempered ESG Glass Block & 125 Exploding Voronoi Prisms + Spall Mist!
  {
    auto g_geo = fs::make<fs::BufferGeometry>();
    auto g_mat = createFracturedGlassOpticalMaterial(1.52, 0.88, 0.98, 0.95, 0.72, "press9_optical_esg");
    out.optical_glass_mesh = fs::make<fs::Mesh>(g_geo, g_mat);
    out.scene->add(out.optical_glass_mesh);

    auto c_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams cm{};
    cm.vertexColors = true; cm.transparent = true; cm.opacity = 0.92; cm.depthWrite = false;
    out.glass_crack_lines = fs::make<fs::LineSegments>(c_geo, fs::lineBasic(cm));
    out.scene->add(out.glass_crack_lines);

    auto sp_geo = fs::make<fs::BufferGeometry>();
    auto sp_mat = createLitSphereParticlesMaterial(4.0, 1.35, "press9_glass_spall");
    out.glass_spall_points = fs::make<fs::Points>(sp_geo, sp_mat);
    out.glass_spall_points->visible = false;
    out.scene->add(out.glass_spall_points);
  }

  // 6. Pool of 72 6-DOF Flying Rubble / Steel Shrapnel / Delaminated Paper Fragments + Incandescent Fracture Sparks!
  for (int i = 0; i < 72; ++i) {
    fs::MaterialParams fm{};
    fm.color = fs::Color(0x9ca3afu);
    fm.flatShading = true;
    fm.shininess = 48.0;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 1.0, 1.0), fs::phong(fm));
    m->castShadow = true;
    m->visible = false;
    out.scene->add(m);
    out.fragment_meshes.push_back(std::move(m));
  }
  {
    auto spk_geo = fs::make<fs::BufferGeometry>();
    auto spk_mat = createLitSphereParticlesMaterial(5.8, 2.4, "press9_fracture_sparks");
    out.spark_cloud = fs::make<fs::Points>(spk_geo, spk_mat);
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);
  }

  syncHydraulicPressSota9PEScene(out, sim);
  return out;
}

void syncHydraulicPressSota9PEScene(HydraulicPressSota9PeScene& pe_scene, const HydraulicPressSota9Solver& sim) {
  const auto& sum = sim.summary();
  const auto& cfg = sim.config();

  // 1. Move upper hydraulic platen strictly to platen_y_m (zero gap / zero clipping!)
  if (pe_scene.ram_group) {
    pe_scene.ram_group->position.set(0.0, sum.platen_y_m, 0.0);
  }

  // 2. Live Hydraulic Tonnage Pressure Gauge Bar (uses peak-hold glow right after explosive shatter!)
  if (pe_scene.gauge_fill_mesh) {
    const double show_kn = (sum.force_kn > 1.0) ? sum.force_kn : (sum.fractured ? sum.peak_force_kn * 0.85 : 0.0);
    const double frac = std::clamp(show_kn / std::max(50.0, cfg.max_tonnage_t * 9.81), 0.04, 1.0);
    pe_scene.gauge_fill_mesh->scale.set(1.0, frac, 1.0);
    pe_scene.gauge_fill_mesh->position.set(0.355, 0.085 + 0.095 * frac, 0.19);
    if (pe_scene.gauge_fill_mesh->material) {
      const std::uint32_t gcol = (frac > 0.80) ? 0xef4444u : (frac > 0.45 ? 0xf59e0bu : 0x22c55eu);
      pe_scene.gauge_fill_mesh->material->color = fs::Color(gcol);
      pe_scene.gauge_fill_mesh->material->emissive = fs::Color(gcol);
    }
  }

  // 3. Deformable solid specimen mesh
  const auto smesh = sim.buildDeformedSpecimenMesh();
  if (pe_scene.specimen_mesh && pe_scene.specimen_mesh->geometry) {
    if (!smesh.positions.empty() && !smesh.indices.empty()) {
      uploadTubeShellGeometry(*pe_scene.specimen_mesh->geometry, smesh);
      pe_scene.specimen_mesh->visible = true;
    } else {
      pe_scene.specimen_mesh->visible = false;
    }
  }

  // 4. Optical Glass 2.0 Tempered ESG Glass Cube & 125 Exploding Voronoi Prisms
  const auto gmesh = sim.buildOpticalGlassShatterMesh();
  if (pe_scene.optical_glass_mesh && pe_scene.optical_glass_mesh->geometry) {
    if (!gmesh.positions.empty() && !gmesh.indices.empty()) {
      auto& geo = *pe_scene.optical_glass_mesh->geometry;
      std::vector<float> pos = gmesh.positions;
      std::vector<float> nrm = gmesh.normals;
      std::vector<float> col = gmesh.colors;
      geo.setAttribute("position", fs::attr(std::move(pos), 3));
      geo.setAttribute("normal", fs::attr(std::move(nrm), 3));
      geo.setAttribute("color", fs::attr(std::move(col), 3));
      geo.setIndex(gmesh.indices);
      geo.computeBoundingSphere();
      pe_scene.optical_glass_mesh->visible = true;
    } else {
      pe_scene.optical_glass_mesh->visible = false;
    }
  }
  if (pe_scene.glass_crack_lines && pe_scene.glass_crack_lines->geometry) {
    if (!gmesh.crack_line_pos.empty()) {
      std::vector<float> lp = gmesh.crack_line_pos;
      std::vector<float> lc = gmesh.crack_line_col;
      pe_scene.glass_crack_lines->geometry->setAttribute("position", fs::attr(std::move(lp), 3));
      pe_scene.glass_crack_lines->geometry->setAttribute("color", fs::attr(std::move(lc), 3));
      pe_scene.glass_crack_lines->geometry->computeBoundingSphere();
      pe_scene.glass_crack_lines->visible = true;
    } else {
      pe_scene.glass_crack_lines->visible = false;
    }
  }
  if (pe_scene.glass_spall_points && pe_scene.glass_spall_points->geometry) {
    if (!gmesh.spall_positions.empty()) {
      std::vector<float> sp = gmesh.spall_positions;
      std::vector<float> sc = gmesh.spall_colors;
      pe_scene.glass_spall_points->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.glass_spall_points->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
      pe_scene.glass_spall_points->geometry->computeBoundingSphere();
      pe_scene.glass_spall_points->visible = true;
    } else {
      pe_scene.glass_spall_points->visible = false;
    }
  }

  // 5. Sync 6-DOF Flying Concrete Rubble / Hardened Steel Shrapnel / Paper Wedges + Incandescent Sparks
  std::size_t fidx = 0;
  std::vector<float> spk_p, spk_c;
  for (const auto& fr : sim.fragments()) {
    if (!fr.active) continue;
    if (fr.is_spark) {
      spk_p.push_back(static_cast<float>(fr.x));
      spk_p.push_back(static_cast<float>(fr.y));
      spk_p.push_back(static_cast<float>(fr.z));
      spk_c.push_back(1.0f);
      spk_c.push_back(0.82f);
      spk_c.push_back(0.28f);
    } else if (fidx < pe_scene.fragment_meshes.size()) {
      auto& m = pe_scene.fragment_meshes[fidx++];
      if (m) {
        m->visible = true;
        m->position.set(fr.x, fr.y, fr.z);
        m->rotation.set(fr.rx, fr.ry, fr.rz);
        m->scale.set(fr.sx, fr.sy, fr.sz);
        if (m->material) m->material->color = fs::Color(fr.color_hex);
      }
    }
  }
  for (; fidx < pe_scene.fragment_meshes.size(); ++fidx) {
    if (pe_scene.fragment_meshes[fidx]) pe_scene.fragment_meshes[fidx]->visible = false;
  }
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    if (!spk_p.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(spk_p), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(spk_c), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

namespace {

// Builds exact faceted museum-measured Renault FT-17 No. 73523 armored hull mesh
// (coordinates directly from alexeyw/renault-ft-by-code/src/tank.py mapped Blender(-Y fwd,+Z up) -> PE(+Z fwd,+Y up))!
fs::GeometryPtr buildRenaultFtMuseumHullGeometry() {
  std::vector<float> pos, uv;
  std::vector<std::uint32_t> idx;

  // Map Blender (x_bl, y_bl, z_bl) -> PE (x_pe = x_bl, y_pe = z_bl, z_pe = -y_bl)
  auto pushTri = [&](std::array<double, 3> a, std::array<double, 3> b, std::array<double, 3> c) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
    for (const auto& p : {a, b, c}) {
      const double px = p[0], py = p[2], pz = -p[1];
      pos.push_back(static_cast<float>(px));
      pos.push_back(static_cast<float>(py));
      pos.push_back(static_cast<float>(pz));
      // Tri-planar box projection UV for crisp WWI 3-tone camouflage across sloped plates
      uv.push_back(static_cast<float>((pz + px * 0.45) * 0.45 + 0.5));
      uv.push_back(static_cast<float>(py * 0.62 + 0.1));
    }
    idx.push_back(base);
    idx.push_back(base + 1);
    idx.push_back(base + 2);
  };
  auto pushPoly = [&](const std::vector<std::array<double, 3>>& pts, bool flip) {
    for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
      if (!flip) pushTri(pts[0], pts[i], pts[i + 1]);
      else pushTri(pts[0], pts[i + 1], pts[i]);
    }
  };

  constexpr double W = 0.461, ZT = 1.438, BOT = 0.45, Y2 = 0.242;
  const std::array<double, 3> A{W, 1.134, ZT}, B{W, 1.423, 1.305};
  const std::array<double, 3> CT{0.19, 1.935, 1.205}, CB{0.2456, 1.83, 0.465};
  const std::array<double, 3> HT{0.244, -0.819, ZT}, HB{0.239, -0.912, 1.169};
  const std::array<double, 3> BT{0.455, -0.553, ZT}, BB{0.455, -0.673, 1.178};
  const std::array<double, 3> GL{0.286, -1.520, 0.940};
  const std::array<double, 3> NT{0.281, -1.546, 0.932}, NB{0.177, -1.726, 0.589}, NL{0.24, -1.633, 0.43};

  const std::array<double, 3> a15{W, Y2, ZT}, a0 = A, a1 = B;
  const std::array<double, 3> a2{W, 1.423, BOT}, a7{W, BB[1], BOT}, fb{GL[0], GL[1], BOT};
  const std::array<double, 3> a5{W, BT[1], ZT}, a6{W, BB[1], BB[2]};

  struct RoofSec { double y, w, z, m, zm, zc; };
  const RoofSec roof[4] = {
      {Y2, W, ZT, 0.24, 1.545, 1.585},
      {1.134, W, ZT, 0.24, 1.540, 1.572},
      {1.423, W, 1.305, 0.23, 1.425, 1.440},
      {CT[1], CT[0], CT[2], 0.11, 1.216, 1.222},
  };

  auto mir = [](std::array<double, 3> p, double s) -> std::array<double, 3> { return {p[0] * s, p[1], p[2]}; };

  for (double s : {1.0, -1.0}) {
    const bool fl = (s < 0.0);
    auto M = [&](std::initializer_list<std::array<double, 3>> l) {
      std::vector<std::array<double, 3>> v;
      for (const auto& p : l) v.push_back(mir(p, s));
      return v;
    };
    // Armored side flank, rear stern cheek, driver cheek, glacis side & nose side
    pushPoly(M({a5, a15, a0, a1, a2, a7, a6}), fl);
    pushPoly(M({a1, CT, CB, a2}), fl);
    pushPoly(M({a5, a6, HB, HT}), fl);
    pushPoly(M({a6, GL, HB}), fl);
    pushPoly(M({a6, a7, fb, GL}), fl);
    pushPoly(M({GL, fb, NL, NB, NT}), fl);

    // Gabled sloping engine deck roof panels (ROOF[0..3])
    for (int i = 0; i < 3; ++i) {
      const auto& r0 = roof[i];
      const auto& r1 = roof[i + 1];
      pushPoly(M({{r0.w, r0.y, r0.z}, {r0.m, r0.y, r0.zm}, {r1.m, r1.y, r1.zm}, {r1.w, r1.y, r1.z}}), fl);
      pushPoly(M({{r0.m, r0.y, r0.zm}, {0.0, r0.y, r0.zc}, {0.0, r1.y, r1.zc}, {r1.m, r1.y, r1.zm}}), fl);
    }
    // Engine deck front bulkhead & stern transom
    pushPoly(M({{roof[0].w, roof[0].y, roof[0].z}, {roof[0].m, roof[0].y, roof[0].zm}, {0.0, roof[0].y, roof[0].zc}, {0.0, roof[0].y, roof[0].z}}), fl);
    pushPoly(M({{roof[3].w, roof[3].y, roof[3].z}, {roof[3].m, roof[3].y, roof[3].zm}, {0.0, roof[3].y, roof[3].zc}, {0.0, CB[1], CB[2]}, CB}), fl);

    // Belly floor plates & flat turret deck
    pushPoly(M({a2, CB, {0.0, CB[1], CB[2]}, {0.0, 1.423, BOT}}), fl);
    pushPoly(M({a7, a2, {0.0, 1.423, BOT}, {0.0, BB[1], BOT}}), fl);
    pushPoly(M({fb, a7, {0.0, BB[1], BOT}, {0.0, GL[1], BOT}}), fl);
    pushPoly(M({NL, fb, {0.0, GL[1], BOT}, {0.0, NL[1], NL[2]}}), fl);
    pushPoly(M({HT, a5, a15, {0.0, Y2, ZT}, {0.0, HT[1], ZT}}), fl);
  }
  // Centerline front armored nose & visor glacis plates
  pushPoly({HT, HB, mir(HB, -1.0), mir(HT, -1.0)}, false);
  pushPoly({HB, GL, mir(GL, -1.0), mir(HB, -1.0)}, false);
  pushPoly({GL, NT, mir(NT, -1.0), mir(GL, -1.0)}, false);
  pushPoly({NT, NB, mir(NB, -1.0), mir(NT, -1.0)}, false);
  pushPoly({NB, NL, mir(NL, -1.0), mir(NB, -1.0)}, false);

  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("uv", fs::attr(std::move(uv), 2));
  geo->setIndex(idx);
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
  return geo;
}

// Builds ONE unified continuous closed-loop steel track belt mesh with 42 grouser cleats wrapping
// cleanly around the front idler (z=+1.42,y=0.44,R=0.39), 9 road wheels (y=0.02), rear sprocket (z=-1.42,y=0.50,R=0.32),
// and sloped upper return run! (1 draw call for all 42 track shoes per side!)
fs::GeometryPtr buildRenaultFtClosedTrackGeometry() {
  std::vector<std::array<double, 2>> loop;
  // 1. Front idler wrap (bottom -> front -> top, z = +1.42, y = 0.44, R = 0.40)
  for (int i = 0; i <= 9; ++i) {
    const double ang = -1.52 + (3.08 * static_cast<double>(i) / 9.0);
    loop.push_back({1.42 + 0.405 * std::cos(ang), 0.44 + 0.405 * std::sin(ang)});
  }
  // 2. Sloped upper return run from front idler top to rear sprocket top
  for (int i = 1; i <= 10; ++i) {
    const double t = static_cast<double>(i) / 11.0;
    const double z = 1.38 + (-1.38 - 1.38) * t;
    const double y = 0.855 + (0.83 - 0.855) * t + 0.022 * std::sin(t * 3.14159265);
    loop.push_back({z, y});
  }
  // 3. Rear drive sprocket wrap (top -> rear -> bottom, z = -1.42, y = 0.50, R = 0.33)
  for (int i = 0; i <= 8; ++i) {
    const double ang = 1.54 + (3.12 * static_cast<double>(i) / 8.0);
    loop.push_back({-1.42 + 0.335 * std::cos(ang), 0.50 + 0.335 * std::sin(ang)});
  }
  // 4. Flat ground-contact lower track run along y = 0.028
  for (int i = 1; i <= 11; ++i) {
    const double t = static_cast<double>(i) / 12.0;
    const double z = -1.36 + (1.36 - (-1.36)) * t;
    const double y = (t < 0.10 || t > 0.90) ? 0.055 : 0.026;
    loop.push_back({z, y});
  }

  std::vector<float> pos, uv;
  std::vector<std::uint32_t> idx;
  auto addShoeBox = [&](double cy, double cz, double ny, double nz, double ty, double tz,
                        double hw, double hl, double ht) {
    // 8 corners of a track shoe pad oriented along tangent (tz, ty) and outward normal (nz, ny)
    const std::uint32_t b = static_cast<std::uint32_t>(pos.size() / 3);
    for (int sx : {-1, 1}) {
      for (int sl : {-1, 1}) {
        for (int st : {-1, 1}) {
          const double px = sx * hw;
          const double py = cy + sl * hl * ty + st * ht * ny;
          const double pz = cz + sl * hl * tz + st * ht * nz;
          pos.push_back(static_cast<float>(px));
          pos.push_back(static_cast<float>(py));
          pos.push_back(static_cast<float>(pz));
          uv.push_back(static_cast<float>(sx > 0 ? 1.0 : 0.0));
          uv.push_back(static_cast<float>(sl > 0 ? 1.0 : 0.0));
        }
      }
    }
    const std::uint32_t q[6][4] = {
        {0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {1, 5, 7, 3}, {0, 2, 6, 4}};
    for (const auto& f : q) {
      idx.push_back(b + f[0]); idx.push_back(b + f[1]); idx.push_back(b + f[2]);
      idx.push_back(b + f[0]); idx.push_back(b + f[2]); idx.push_back(b + f[3]);
    }
  };

  const std::size_t n = loop.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto& p0 = loop[i];
    const auto& p1 = loop[(i + 1) % n];
    const double cz = 0.5 * (p0[0] + p1[0]);
    const double cy = 0.5 * (p0[1] + p1[1]);
    const double dz = p1[0] - p0[0];
    const double dy = p1[1] - p0[1];
    const double len = std::max(0.02, std::hypot(dz, dy));
    const double tz = dz / len, ty = dy / len;
    // Outward normal pointing away from track loop center (0, 0.45)
    double nz = ty, ny = -tz;
    if (nz * cz + ny * (cy - 0.45) < 0.0) { nz = -nz; ny = -ny; }
    // Main flat cast-steel track shoe plate (34 cm wide) + raised grouser traction cleat!
    addShoeBox(cy, cz, ny, nz, ty, tz, 0.172, len * 0.44, 0.018);
    addShoeBox(cy + ny * 0.022, cz + nz * 0.022, ny, nz, ty, tz, 0.165, len * 0.14, 0.011);
  }

  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("uv", fs::attr(std::move(uv), 2));
  geo->setIndex(idx);
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
  return geo;
}

}  // namespace

// Scene 91: Museum-Scale Renault FT-17 (alexeyw/renault-ft-by-code No. 73523) 3D Armor & Ballistics 6.0
RenaultFtBallistics5PeScene buildRenaultFtBallistics5PEScene(const RenaultFtBallistics5Solver& sim) {
  // Wider cinematic 3/4 proving-ground camera so full tank + trench tail + flying turret stay cleanly in frame!
  auto base = makeStudioBaseScene("ms_renault_ft_ballistics_91", 4.15, 2.15, 3.65, 0.0, 1.20, 0.0);
  RenaultFtBallistics5PeScene out{};
  out.scene = base.scene;
  out.camera = base.camera;
  out.scene->background = fs::Color(0xcbdbeeu);

  const auto& cfg = sim.config();

  // 1. Open Military Proving-Ground Earth Terrain + Earthen Berm Backstop + Ballistic Calibration Board
  {
    fs::MaterialParams gp{};
    gp.color = fs::Color(0xc9c2b2u);
    gp.map = proceduralProvingGroundEarthTexture();
    gp.shininess = 8.0;
    auto ground = fs::make<fs::Mesh>(fs::boxGeometry(24.0, 0.08, 24.0), fs::phong(gp));
    ground->position.set(0.0, -0.036, 0.0);  // Top at +4 mm cleanly covers studio CAD grid lines!
    ground->receiveShadow = true;
    out.scene->add(ground);

    // Sloped earthen artillery backstop berm behind tank (replaces floating lab wall!)
    fs::MaterialParams berm_p{};
    berm_p.color = fs::Color(0x9a8f7au);
    berm_p.map = proceduralProvingGroundEarthTexture();
    berm_p.shininess = 6.0;
    auto berm = fs::make<fs::Mesh>(fs::boxGeometry(2.6, 2.2, 14.0), fs::phong(berm_p));
    berm->position.set(-4.8, 0.72, 0.0);
    berm->rotation.z = -0.38;
    berm->receiveShadow = true;
    out.scene->add(berm);

    // Compact ballistic range calibration witness board set beside berm
    fs::MaterialParams wp{};
    wp.color = fs::Color(0xdbe2eau);
    wp.map = proceduralCrashTestWallTexture();
    wp.shininess = 12.0;
    auto board = fs::make<fs::Mesh>(fs::boxGeometry(0.10, 2.1, 3.6), fs::phong(wp));
    board->position.set(-3.1, 1.05, -0.2);
    board->receiveShadow = true;
    out.scene->add(board);
  }

  // Authentic French WWI 3-Tone Camouflage & Weathered Steel Materials (alexeyw/renault-ft-by-code palette)
  auto camo_tex = proceduralFrenchWwiCamoTexture();

  fs::MaterialParams hull_p{};
  hull_p.color = fs::Color(0xd8d5ccu);  // White-tinted so French WWI 3-tone camo texture shines authentically!
  hull_p.map = camo_tex;
  hull_p.specular = fs::Color(0x9ca3afu);
  hull_p.shininess = 46.0;
  hull_p.side = fs::Side::Double;
  if (cfg.xray_cutaway) {
    hull_p.transparent = true;
    hull_p.opacity = 0.44;
    hull_p.depthWrite = false;
  }
  auto hull_mat = fs::phong(hull_p);
  if (!cfg.xray_cutaway) {
    hull_mat->patch = createMetallicIblBumpPatch(0.45, 0.48, 0.22);
  }

  fs::MaterialParams tur_p{};
  tur_p.color = fs::Color(0xd4d2c8u);
  tur_p.map = camo_tex;
  tur_p.specular = fs::Color(0xb8c0c8u);
  tur_p.shininess = 58.0;
  tur_p.side = fs::Side::Double;
  auto turret_mat = fs::phong(tur_p);
  turret_mat->patch = createMetallicIblBumpPatch(0.55, 0.42, 0.24);

  fs::MaterialParams frame_p{};
  frame_p.color = fs::Color(0x524937u);  // Mud-dusted olive/brown track frames
  frame_p.map = proceduralBrushedMetalTexture();
  frame_p.shininess = 34.0;
  auto frame_mat = fs::phong(frame_p);

  fs::MaterialParams dark_steel_p{};
  dark_steel_p.color = fs::Color(0x2f2b26u);  // PAL['steel_dark']
  dark_steel_p.specular = fs::Color(0x94a3b8u);
  dark_steel_p.shininess = 88.0;
  auto dark_steel_mat = fs::phong(dark_steel_p);

  fs::MaterialParams track_steel_p{};
  track_steel_p.color = fs::Color(0x463f35u);  // PAL['steel_brown'] muddy cast-manganese track shoes
  track_steel_p.specular = fs::Color(0xa8a29eu);
  track_steel_p.shininess = 72.0;
  track_steel_p.flatShading = true;
  auto track_steel_mat = fs::phong(track_steel_p);

  fs::MaterialParams worn_steel_p{};
  worn_steel_p.color = fs::Color(0x8a8680u);  // PAL['steel_worn']
  worn_steel_p.specular = fs::Color(0xe2e8f0u);
  worn_steel_p.shininess = 125.0;
  auto worn_steel_mat = fs::phong(worn_steel_p);

  fs::MaterialParams wood_hub_p{};
  wood_hub_p.color = fs::Color(0x6d5033u);  // Historic wooden-core steel-rimmed FT-17 front idler!
  wood_hub_p.map = proceduralTimberGrainTexture();
  wood_hub_p.shininess = 22.0;
  auto wood_hub_mat = fs::phong(wood_hub_p);

  fs::MaterialParams gun_p{};
  gun_p.color = fs::Color(0x45402fu);  // PAL['gun']
  gun_p.specular = fs::Color(0xdbe2e9u);
  gun_p.shininess = 115.0;
  auto gun_mat = fs::phong(gun_p);

  fs::MaterialParams rust_muff_p{};
  rust_muff_p.color = fs::Color(0x5e3620u);  // PAL['rust'] heat-oxidized exhaust muffler
  rust_muff_p.shininess = 32.0;
  auto rust_muff_mat = fs::phong(rust_muff_p);

  // 2. Exact Museum-Measured Faceted Renault FT-17 Armored Hull + Muffler + Curved Trench Tail + Closed Tracks!
  out.hull_group = fs::make<fs::Group>();
  {
    // Single exact museum-measured faceted hull shell (all sloped glacis, driver hood & gabled engine deck!)
    auto hull_mesh = fs::make<fs::Mesh>(buildRenaultFtMuseumHullGeometry(), hull_mat);
    hull_mesh->castShadow = !cfg.xray_cutaway;
    hull_mesh->receiveShadow = true;
    out.hull_group->add(hull_mesh);
    out.hull_shell_meshes.push_back(hull_mesh);

    // Driver's armored visor doors + dark viewing slit on upper front hood
    auto visor_frame = fs::make<fs::Mesh>(fs::boxGeometry(0.46, 0.24, 0.04), frame_mat);
    visor_frame->position.set(0.0, 1.30, 0.87);
    visor_frame->rotation.x = 0.34;
    out.hull_group->add(visor_frame);
    auto visor_slit = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.026, 0.05), dark_steel_mat);
    visor_slit->position.set(0.0, 1.32, 0.88);
    visor_slit->rotation.x = 0.34;
    out.hull_group->add(visor_slit);

    // Turret Ring Bearing Race (visible open ring when Berliet turret pops off!)
    auto race = fs::make<fs::Mesh>(fs::cylinderGeometry(0.505, 0.515, 0.032, 24), dark_steel_mat);
    race->position.set(0.0, 1.448, 0.254);
    out.hull_group->add(race);

    // Authentic Heat-Rusted Left-Flank Exhaust Muffler (x = -0.568, y = 1.222, z = -0.789..-1.472, r = 0.073)
    auto muff = fs::make<fs::Mesh>(fs::cylinderGeometry(0.073, 0.073, 0.68, 16), rust_muff_mat);
    muff->rotation.x = 1.5707963267948966;
    muff->position.set(-0.568, 1.222, -1.13);
    muff->castShadow = true;
    out.hull_group->add(muff);
    auto tailpipe = fs::make<fs::Mesh>(fs::cylinderGeometry(0.020, 0.020, 0.24, 10), dark_steel_mat);
    tailpipe->rotation.x = 1.32;
    tailpipe->position.set(-0.568, 1.20, -1.56);
    out.hull_group->add(tailpipe);

    // Iconic Curved Renault FT-17 Trench-Crossing Tail Skid (SKID profile z = -1.925..-2.76, y = 0.432..1.108)
    for (double sx : {-0.20, 0.20}) {
      auto upper_strut = fs::make<fs::Mesh>(fs::boxGeometry(0.042, 0.055, 0.94), frame_mat);
      upper_strut->position.set(sx, 1.06, -2.34);
      upper_strut->rotation.x = 0.16;
      upper_strut->castShadow = true;
      out.hull_group->add(upper_strut);

      auto lower_skid = fs::make<fs::Mesh>(fs::boxGeometry(0.046, 0.055, 1.05), dark_steel_mat);
      lower_skid->position.set(sx, 0.72, -2.35);
      lower_skid->rotation.x = -0.66;
      lower_skid->castShadow = true;
      out.hull_group->add(lower_skid);

      auto mid_brace = fs::make<fs::Mesh>(fs::boxGeometry(0.032, 0.34, 0.036), frame_mat);
      mid_brace->position.set(sx, 0.88, -2.34);
      out.hull_group->add(mid_brace);
    }
    auto skid_plate = fs::make<fs::Mesh>(fs::boxGeometry(0.45, 0.032, 0.96), worn_steel_mat);
    skid_plate->position.set(0.0, 0.71, -2.36);
    skid_plate->rotation.x = -0.66;
    skid_plate->castShadow = true;
    out.hull_group->add(skid_plate);

    // Authentic 1918 Rivet Rows along both vertical hull flanks (shared BufferGeometry)
    auto shared_rivet_geo = fs::boxGeometry(0.018, 0.018, 0.018);
    for (double side : {-0.466, 0.466}) {
      for (int iz = 0; iz < 8; ++iz) {
        const double rz = -1.10 + static_cast<double>(iz) * 0.24;
        for (double ry : {0.52, 1.38}) {
          auto riv = fs::make<fs::Mesh>(shared_rivet_geo, worn_steel_mat);
          riv->position.set(side, ry, rz);
          out.hull_group->add(riv);
        }
      }
    }

    // Optional Add-On Armor Packages (Composite SiC Voronoi Tiles OR Angled Kontakt-5 ERA Bricks!)
    if (cfg.armor == FtArmorPackage::CompositeSicCeramicRha) {
      fs::MaterialParams sic_p{};
      sic_p.color = fs::Color(0x1e293bu);
      sic_p.specular = fs::Color(0x94a3b8u);
      sic_p.shininess = 130.0;
      auto sic_mat = fs::phong(sic_p);
      auto tile_geo = fs::boxGeometry(0.034, 0.145, 0.145);
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 6; ++c) {
          auto tile = fs::make<fs::Mesh>(tile_geo, sic_mat);
          tile->position.set(0.484, 0.76 + r * 0.16, -0.35 + c * 0.16);
          out.hull_group->add(tile);
        }
      }
    } else if (cfg.armor == FtArmorPackage::ModernEraNeraSandwich) {
      fs::MaterialParams era_p{};
      era_p.color = fs::Color(0x365314u);
      era_p.specular = fs::Color(0xa3e635u);
      era_p.shininess = 68.0;
      auto era_mat = fs::phong(era_p);
      auto era_geo = fs::boxGeometry(0.068, 0.24, 0.20);
      for (int c = 0; c < 5; ++c) {
        auto brick = fs::make<fs::Mesh>(era_geo, era_mat);
        brick->position.set(0.504, 0.98, -0.32 + c * 0.22);
        brick->rotation.z = -0.18;
        out.hull_group->add(brick);
      }
    }

    // Twin Museum-Grade Track Suspension Bogies kept planted in tracks_group while sprung hull_group rocks on coil springs!
    out.tracks_group = fs::make<fs::Group>();
    auto shared_track_loop_geo = buildRenaultFtClosedTrackGeometry();
    auto shared_idler_rim_geo = fs::cylinderGeometry(0.382, 0.382, 0.22, 22);
    auto shared_idler_hub_geo = fs::cylinderGeometry(0.11, 0.11, 0.27, 14);
    auto shared_spoke_geo = fs::boxGeometry(0.045, 0.70, 0.24);
    auto shared_sprocket_geo = fs::cylinderGeometry(0.305, 0.305, 0.24, 16);
    auto shared_roadwheel_geo = fs::cylinderGeometry(0.105, 0.105, 0.24, 10);
    auto shared_roller_geo = fs::cylinderGeometry(0.065, 0.065, 0.22, 10);

    for (double tx : {-0.72, 0.72}) {
      // Unified closed-loop 42-shoe grouser steel track wrapping both wheels & upper/lower runs!
      auto track_loop = fs::make<fs::Mesh>(shared_track_loop_geo, track_steel_mat);
      track_loop->position.set(tx, 0.0, 0.0);
      track_loop->castShadow = true;
      track_loop->receiveShadow = true;
      out.tracks_group->add(track_loop);

      // Sloped upper armored track girder beam + suspension spring housing
      auto girder = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.22, 2.52), frame_mat);
      girder->position.set(tx, 0.62, -0.02);
      girder->castShadow = true;
      out.tracks_group->add(girder);

      auto lower_beam = fs::make<fs::Mesh>(fs::boxGeometry(0.26, 0.14, 2.15), frame_mat);
      lower_beam->position.set(tx, 0.28, -0.04);
      out.tracks_group->add(lower_beam);

      // Heavy helical coil-spring tensioner cylinder on upper track frame
      auto spring_cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(0.068, 0.068, 0.42, 12), dark_steel_mat);
      spring_cyl->rotation.x = 1.5707963267948966;
      spring_cyl->position.set(tx, 0.66, 0.65);
      out.tracks_group->add(spring_cyl);

      // Authentic Wooden-Core + Steel-Rimmed Spoked Front Idler Wheel (z = +1.42, y = 0.44, R = 0.383)
      auto idler_core = fs::make<fs::Mesh>(shared_idler_rim_geo, wood_hub_mat);
      idler_core->rotation.z = 1.5707963267948966;
      idler_core->position.set(tx, 0.44, 1.42);
      idler_core->castShadow = true;
      out.tracks_group->add(idler_core);

      auto idler_hub = fs::make<fs::Mesh>(shared_idler_hub_geo, dark_steel_mat);
      idler_hub->rotation.z = 1.5707963267948966;
      idler_hub->position.set(tx, 0.44, 1.42);
      out.tracks_group->add(idler_hub);

      // 4 Diametral Steel Spokes (= 8 radial spokes visible on outer face of front idler!)
      for (int sp = 0; sp < 4; ++sp) {
        auto spoke = fs::make<fs::Mesh>(shared_spoke_geo, worn_steel_mat);
        spoke->position.set(tx, 0.44, 1.42);
        spoke->rotation.x = static_cast<double>(sp) * 0.78539816;
        out.tracks_group->add(spoke);
      }

      // Rear Toothed Drive Sprocket (z = -1.42, y = 0.50, R = 0.305)
      auto sprocket = fs::make<fs::Mesh>(shared_sprocket_geo, dark_steel_mat);
      sprocket->rotation.z = 1.5707963267948966;
      sprocket->position.set(tx, 0.50, -1.42);
      sprocket->castShadow = true;
      out.tracks_group->add(sprocket);

      // 9 Lower Road Wheels + 6 Upper Return Rollers
      for (int w = 0; w < 9; ++w) {
        auto rw = fs::make<fs::Mesh>(shared_roadwheel_geo, dark_steel_mat);
        rw->rotation.z = 1.5707963267948966;
        rw->position.set(tx, 0.155, -1.04 + static_cast<double>(w) * 0.255);
        out.tracks_group->add(rw);
      }
      for (int r = 0; r < 6; ++r) {
        auto rr = fs::make<fs::Mesh>(shared_roller_geo, worn_steel_mat);
        rr->rotation.z = 1.5707963267948966;
        rr->position.set(tx, 0.795, -0.95 + static_cast<double>(r) * 0.38);
        out.tracks_group->add(rr);
      }
    }
    out.scene->add(out.tracks_group);
  }
  out.scene->add(out.hull_group);

  // 3. Detailed Internal X-Ray Cutaway Layout (4-Cyl Engine, Copper Radiator/Fuel Tank, 12x 37mm Brass Shells, Driver Controls!)
  out.interior_group = fs::make<fs::Group>();
  {
    // 4-Cylinder Renault 18CV Inline Engine Block + 4 Individual Cylinder Heads + Flywheel + Radiator
    fs::MaterialParams eng_p{}; eng_p.color = fs::Color(0x526071u); eng_p.shininess = 95.0;
    auto eng_mat = fs::phong(eng_p);
    auto crankcase = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.30, 0.68), eng_mat);
    crankcase->position.set(0.0, 0.66, -0.84);
    out.interior_group->add(crankcase);
    auto cyl_geo = fs::cylinderGeometry(0.062, 0.062, 0.22, 10);
    for (int c = 0; c < 4; ++c) {
      auto cyl = fs::make<fs::Mesh>(cyl_geo, worn_steel_mat);
      cyl->position.set(0.0, 0.90, -0.60 - static_cast<double>(c) * 0.155);
      out.interior_group->add(cyl);
    }
    fs::MaterialParams rad_p{}; rad_p.color = fs::Color(0x9a3412u); rad_p.shininess = 78.0;
    auto rad = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.44, 0.10), fs::phong(rad_p));
    rad->position.set(0.0, 0.84, -1.32);
    out.interior_group->add(rad);

    // Cylindrical Copper Fuel Tank
    fs::MaterialParams fuel_p{}; fuel_p.color = fs::Color(0xb45309u); fuel_p.shininess = 88.0;
    auto fuel = fs::make<fs::Mesh>(fs::cylinderGeometry(0.18, 0.18, 0.44, 14), fs::phong(fuel_p));
    fuel->rotation.z = 1.5707963267948966;
    fuel->position.set(0.0, 0.72, -0.32);
    out.interior_group->add(fuel);

    // 37 mm Brass Ammunition Rack + 12 Individual Visible Brass Cartridges beneath Turret Ring!
    fs::MaterialParams ammo_p{};
    ammo_p.color = fs::Color(0xeab308u);
    ammo_p.emissive = fs::Color(0x713f12u);
    ammo_p.emissiveIntensity = 0.25;
    ammo_p.shininess = 145.0;
    auto ammo_mat = fs::phong(ammo_p);
    out.ammo_rack_mesh = fs::make<fs::Mesh>(fs::boxGeometry(0.38, 0.26, 0.30), ammo_mat);
    out.ammo_rack_mesh->position.set(0.0, 0.68, 0.16);
    out.interior_group->add(out.ammo_rack_mesh);
    auto shell_geo = fs::cylinderGeometry(0.018, 0.020, 0.19, 8);
    for (int r = 0; r < 2; ++r) {
      for (int c = 0; c < 6; ++c) {
        auto cart = fs::make<fs::Mesh>(shell_geo, ammo_mat);
        cart->position.set(-0.14 + c * 0.056, 0.88, 0.08 + r * 0.14);
        out.interior_group->add(cart);
      }
    }

    // Driver Leather Seat + Twin Clutch Steering Levers
    fs::MaterialParams seat_p{}; seat_p.color = fs::Color(0x78350fu); seat_p.shininess = 26.0;
    auto seat = fs::make<fs::Mesh>(fs::boxGeometry(0.38, 0.14, 0.34), fs::phong(seat_p));
    seat->position.set(0.0, 0.62, 0.72);
    out.interior_group->add(seat);
    for (double lx : {-0.14, 0.14}) {
      auto lev = fs::make<fs::Mesh>(fs::cylinderGeometry(0.012, 0.012, 0.44, 6), dark_steel_mat);
      lev->position.set(lx, 0.84, 1.04);
      lev->rotation.x = 0.22;
      out.interior_group->add(lev);
    }
  }
  // Attach interior directly inside sprung hull_group so engine/ammo rock faithfully with suspension!
  out.hull_group->add(out.interior_group);

  // 4. Museum Cast Berliet/Girod Conical Turret + Mushroom Cupola w/ 4 Sight Slits + Puteaux SA 18 37 mm Cannon!
  out.turret_group = fs::make<fs::Group>();
  out.turret_group->position.set(0.0, 1.452, 0.254);
  {
    auto t_ring = fs::make<fs::Mesh>(fs::cylinderGeometry(0.495, 0.510, 0.045, 24), dark_steel_mat);
    t_ring->position.set(0.0, 0.02, 0.0);
    out.turret_group->add(t_ring);

    auto t_base = fs::make<fs::Mesh>(fs::cylinderGeometry(0.460, 0.518, 0.46, 26), turret_mat);
    t_base->position.set(0.0, 0.25, 0.0);
    t_base->castShadow = true;
    out.turret_group->add(t_base);

    auto t_dome = fs::make<fs::Mesh>(fs::cylinderGeometry(0.355, 0.460, 0.13, 26), turret_mat);
    t_dome->position.set(0.0, 0.545, 0.0);
    t_dome->castShadow = true;
    out.turret_group->add(t_dome);

    // Commander's Mushroom Cupola (neck + wide overhanging dome cap + 4 dark viewing slits!)
    auto cup_neck = fs::make<fs::Mesh>(fs::cylinderGeometry(0.194, 0.215, 0.12, 20), turret_mat);
    cup_neck->position.set(0.10, 0.65, -0.132);
    cup_neck->castShadow = true;
    out.turret_group->add(cup_neck);

    auto cup_cap = fs::make<fs::Mesh>(fs::cylinderGeometry(0.15, 0.240, 0.095, 20), turret_mat);
    cup_cap->position.set(0.10, 0.745, -0.132);
    cup_cap->castShadow = true;
    out.turret_group->add(cup_cap);

    auto slit_geo = fs::boxGeometry(0.068, 0.018, 0.018);
    for (int k = 0; k < 4; ++k) {
      const double ang = static_cast<double>(k) * 1.5707963268;
      auto slit = fs::make<fs::Mesh>(slit_geo, dark_steel_mat);
      slit->position.set(0.10 + 0.198 * std::sin(ang), 0.66, -0.132 + 0.198 * std::cos(ang));
      slit->rotation.y = ang;
      out.turret_group->add(slit);
    }

    // Rear Curved Turret Access Hatch with Twin Hinges
    auto rear_door = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.38, 0.045), turret_mat);
    rear_door->position.set(0.04, 0.26, -0.49);
    rear_door->rotation.x = 0.11;
    out.turret_group->add(rear_door);

    // Semi-Cylindrical Armored Gun Mantlet + Puteaux SA 18 37 mm Barrel + Recoil Recuperator!
    auto mantlet = fs::make<fs::Mesh>(fs::cylinderGeometry(0.125, 0.125, 0.24, 14), dark_steel_mat);
    mantlet->rotation.z = 1.5707963267948966;
    mantlet->position.set(-0.08, 0.265, 0.45);
    out.turret_group->add(mantlet);

    auto recoil_cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(0.048, 0.052, 0.26, 12), gun_mat);
    recoil_cyl->rotation.x = 1.5707963267948966;
    recoil_cyl->position.set(-0.08, 0.225, 0.56);
    out.turret_group->add(recoil_cyl);

    auto barrel = fs::make<fs::Mesh>(fs::cylinderGeometry(0.025, 0.042, 0.72, 16), gun_mat);
    barrel->rotation.x = 1.5707963267948966;
    barrel->position.set(-0.08, 0.265, 0.78);
    barrel->castShadow = true;
    out.turret_group->add(barrel);
  }
  out.scene->add(out.turret_group);

  // 5. Live 24x24 Deformable Entry Plate + 16x16 Far-Side Exit Petaling Plate + Turret Ring Soot Scorch Decal!
  {
    auto pgeo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams pmp{};
    pmp.vertexColors = true;
    pmp.side = fs::Side::Double;
    pmp.specular = fs::Color(0xf8fafcu);
    pmp.shininess = 115.0;
    out.deformed_plate_mesh = fs::make<fs::Mesh>(pgeo, fs::phong(pmp));
    out.deformed_plate_mesh->castShadow = true;
    out.hull_group->add(out.deformed_plate_mesh);

    auto egeo = fs::make<fs::BufferGeometry>();
    out.exit_plate_mesh = fs::make<fs::Mesh>(egeo, fs::phong(pmp));
    out.exit_plate_mesh->visible = false;
    out.hull_group->add(out.exit_plate_mesh);

    // Progressive Thermal Soot / Scorch Decal Halo around Open Turret Ring (radial alpha-masked blast rays!)
    fs::MaterialParams sc_p{};
    sc_p.color = fs::Color(0xffffffu);
    sc_p.map = proceduralScorchSootDecalTexture();
    sc_p.transparent = true;
    sc_p.opacity = 0.0;
    sc_p.depthWrite = false;
    sc_p.side = fs::Side::Double;
    out.scorch_turret_ring = fs::make<fs::Mesh>(fs::planeGeometry(1.42, 1.42), fs::phong(sc_p));
    out.scorch_turret_ring->rotation.x = -1.5707963267948966;
    out.scorch_turret_ring->position.set(0.0, 1.464, 0.254);
    out.scorch_turret_ring->visible = false;
    out.hull_group->add(out.scorch_turret_ring);
  }

  // 6. Incoming / Perforating / Ricocheting Anti-Armor Projectile + Glowing Tracer Tail + Impact Flash!
  {
    fs::MaterialParams sp{};
    sp.color = fs::Color(0xfacc15u);
    sp.emissive = fs::Color(0xf97316u);
    sp.emissiveIntensity = 1.15;
    sp.shininess = 160.0;
    const double pr = (cfg.projectile == FtProjectileKind::Apfsds120mmDm53) ? 0.022 : 0.036;
    const double pl = (cfg.projectile == FtProjectileKind::Apfsds120mmDm53) ? 0.44 : 0.26;
    out.shell_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(pr * 0.42, pr, pl, 12), fs::phong(sp));
    out.shell_mesh->rotation.z = 1.5707963267948966;
    out.shell_mesh->castShadow = true;
    out.scene->add(out.shell_mesh);

    fs::MaterialParams tr_p{};
    tr_p.color = fs::Color(0xfef08au);
    tr_p.emissive = fs::Color(0xf97316u);
    tr_p.emissiveIntensity = 2.2;
    tr_p.transparent = true;
    tr_p.opacity = 0.72;
    tr_p.depthWrite = false;
    out.tracer_beam_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.008, 0.026, 0.95, 8), fs::phong(tr_p));
    out.tracer_beam_mesh->visible = false;
    out.scene->add(out.tracer_beam_mesh);

    fs::MaterialParams fl_p{};
    fl_p.color = fs::Color(0xfffbebu);
    fl_p.emissive = fs::Color(0xfbbf24u);
    fl_p.emissiveIntensity = 3.2;
    fl_p.transparent = true;
    fl_p.opacity = 0.85;
    fl_p.depthWrite = false;
    out.impact_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.28, 12, 10), fs::phong(fl_p));
    out.impact_flash_mesh->visible = false;
    out.scene->add(out.impact_flash_mesh);
  }

  // 7. Pool of 48 Flying Rivets, SiC Voronoi Ceramic Shards, ERA Flyer Plates & Armor Fragments (shared geometry!)
  auto shared_frag_geo = fs::boxGeometry(1.0, 1.0, 1.0);
  for (int i = 0; i < 48; ++i) {
    fs::MaterialParams fm{};
    fm.color = fs::Color(0x94a3b8u);
    fm.flatShading = true;
    fm.shininess = 75.0;
    auto m = fs::make<fs::Mesh>(shared_frag_geo, fs::phong(fm));
    m->visible = false;
    out.scene->add(m);
    out.fragment_meshes.push_back(std::move(m));
  }

  // 8. Velocity-Stretched 3D HDR Spark Ribbons + Point Sparks + Dual-Layer Fire & Dark Oil Smoke Plume!
  {
    out.spark_ribbons_mesh = fs::make<fs::Mesh>(fs::make<fs::BufferGeometry>(), createSparkRibbonMaterial("ft10_spall_ribbons"));
    out.spark_ribbons_mesh->visible = false;
    out.scene->add(out.spark_ribbons_mesh);

    auto spk_geo = fs::make<fs::BufferGeometry>();
    out.spark_cloud = fs::make<fs::Points>(spk_geo, createLitSphereParticlesMaterial(6.5, 2.8, "ft10_spall_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);

    auto pl_geo = fs::make<fs::BufferGeometry>();
    out.cookoff_plume = fs::make<fs::Points>(pl_geo, createVolumetricPlumeMaterial(54.0, true, "ft10_cookoff_fire"));
    out.cookoff_plume->visible = false;
    out.scene->add(out.cookoff_plume);

    auto sm_geo = fs::make<fs::BufferGeometry>();
    out.smoke_plume = fs::make<fs::Points>(sm_geo, createVolumetricPlumeMaterial(76.0, false, "ft10_cookoff_smoke"));
    out.smoke_plume->visible = false;
    out.scene->add(out.smoke_plume);

    auto sd_geo = fs::make<fs::BufferGeometry>();
    out.shock_dust_cloud = fs::make<fs::Points>(sd_geo, createVolumetricPlumeMaterial(48.0, false, "ft10_ground_shock_dust"));
    out.shock_dust_cloud->visible = false;
    out.scene->add(out.shock_dust_cloud);
  }

  syncRenaultFtBallistics5PEScene(out, sim);
  return out;
}

void syncRenaultFtBallistics5PEScene(RenaultFtBallistics5PeScene& pe_scene, const RenaultFtBallistics5Solver& sim) {
  const auto& sum = sim.summary();

  // 0. Animate 3-DOF Sprung Hull Rocking & Suspension Heave on Impact / Cook-Off (tracks stay planted on ground!)
  if (pe_scene.hull_group) {
    pe_scene.hull_group->position.set(0.0, sum.hull_heave_m, 0.0);
    pe_scene.hull_group->rotation.set(sum.hull_pitch_rad, 0.0, sum.hull_roll_rad);
  }

  // 1. Live 24x24 Deformable Struck Armor Plate + 16x16 Far-Side Exit Petaling Plate + Scorch Decal
  const auto pmesh = sim.buildDeformedTargetPlateMesh();
  if (pe_scene.deformed_plate_mesh && pe_scene.deformed_plate_mesh->geometry && !pmesh.positions.empty()) {
    uploadTubeShellGeometry(*pe_scene.deformed_plate_mesh->geometry, pmesh);
  }
  if (pe_scene.exit_plate_mesh && pe_scene.exit_plate_mesh->geometry) {
    if (sum.exit_perforated) {
      const auto emesh = sim.buildExitPetalingPlateMesh();
      if (!emesh.positions.empty()) {
        uploadTubeShellGeometry(*pe_scene.exit_plate_mesh->geometry, emesh);
        pe_scene.exit_plate_mesh->visible = true;
      }
    } else {
      pe_scene.exit_plate_mesh->visible = false;
    }
  }
  if (pe_scene.scorch_turret_ring && pe_scene.scorch_turret_ring->material) {
    if (sum.scorch_intensity_01 > 0.04 && sum.ammo_cookoff) {
      pe_scene.scorch_turret_ring->visible = true;
      pe_scene.scorch_turret_ring->material->opacity = sum.scorch_intensity_01 * 0.86;
    } else {
      pe_scene.scorch_turret_ring->visible = false;
    }
  }

  // 2. Animate Cast Berliet Turret (rides sprung hull until cook-off; then blasts upward & laterally clear!)
  if (pe_scene.turret_group) {
    const double base_y = sum.turret_popped ? 1.452 : (1.452 + sum.hull_heave_m);
    pe_scene.turret_group->position.set(
        sum.turret_x_offset_m,
        base_y + sum.turret_y_offset_m,
        0.254 + sum.turret_z_offset_m);
    pe_scene.turret_group->rotation.set(
        sum.turret_popped ? sum.turret_pitch_rad : sum.hull_pitch_rad,
        0.0,
        sum.turret_popped ? sum.turret_roll_rad : sum.hull_roll_rad);
  }

  // 3. Ammo Rack Glow + Dual-Layer Cook-Off Fire Jet & Rising Black Cordite/Oil Smoke Column!
  if (pe_scene.ammo_rack_mesh && pe_scene.ammo_rack_mesh->material) {
    if (sum.ammo_cookoff) {
      pe_scene.ammo_rack_mesh->material->color = fs::Color(0xfef08au);
      pe_scene.ammo_rack_mesh->material->emissive = fs::Color(0xf97316u);
      pe_scene.ammo_rack_mesh->material->emissiveIntensity = 1.85;
    } else {
      pe_scene.ammo_rack_mesh->material->color = fs::Color(0xeab308u);
      pe_scene.ammo_rack_mesh->material->emissive = fs::Color(0x713f12u);
      pe_scene.ammo_rack_mesh->material->emissiveIntensity = 0.25;
    }
  }
  if (pe_scene.cookoff_plume && pe_scene.cookoff_plume->geometry) {
    if (sum.ammo_cookoff) {
      std::vector<float> pp, pc, sp, sc;
      for (int k = 0; k < 52; ++k) {
        const double phase = std::fmod(sum.sim_time_s * 2.2 + static_cast<double>(k) * 0.073, 1.0);
        const double ang = static_cast<double>(k) * 2.39996 + sum.sim_time_s * 1.6;
        const double rad = 0.03 + 0.24 * phase;
        pp.push_back(static_cast<float>(std::cos(ang) * rad));
        pp.push_back(static_cast<float>(1.24 + phase * 1.25));
        pp.push_back(static_cast<float>(0.24 + std::sin(ang) * rad));
        const float heat = static_cast<float>(1.0 - phase * 0.68);
        pc.push_back(0.55f + 0.45f * heat);
        pc.push_back(0.24f + 0.60f * heat * heat);
        pc.push_back(0.08f);
      }
      // Dense billowing dark charcoal-grey cordite & diesel smoke rising above the flame column!
      for (int k = 0; k < 46; ++k) {
        const double phase = std::fmod(sum.sim_time_s * 0.90 + static_cast<double>(k) * 0.068, 1.0);
        const double ang = static_cast<double>(k) * 2.39996 - sum.sim_time_s * 0.55;
        const double rad = 0.16 + 0.78 * phase;
        sp.push_back(static_cast<float>(std::cos(ang) * rad - 0.40 * phase));
        sp.push_back(static_cast<float>(1.78 + phase * 2.65));
        sp.push_back(static_cast<float>(0.24 + std::sin(ang) * rad));
        const float shade = static_cast<float>(0.12 + 0.14 * phase);
        sc.push_back(shade);
        sc.push_back(shade * 0.96f);
        sc.push_back(shade * 0.92f);
      }
      pe_scene.cookoff_plume->geometry->setAttribute("position", fs::attr(std::move(pp), 3));
      pe_scene.cookoff_plume->geometry->setAttribute("color", fs::attr(std::move(pc), 3));
      pe_scene.cookoff_plume->geometry->computeBoundingSphere();
      pe_scene.cookoff_plume->visible = true;
      if (pe_scene.smoke_plume && pe_scene.smoke_plume->geometry) {
        pe_scene.smoke_plume->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
        pe_scene.smoke_plume->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
        pe_scene.smoke_plume->geometry->computeBoundingSphere();
        pe_scene.smoke_plume->visible = true;
      }
    } else {
      pe_scene.cookoff_plume->visible = false;
      if (pe_scene.smoke_plume) pe_scene.smoke_plume->visible = false;
    }
  }

  // 4. Projectile position, Glowing Volumetric Tracer Beam & Brief Plasma Impact / Cook-Off Flash!
  if (pe_scene.shell_mesh) {
    pe_scene.shell_mesh->position.set(sum.shell_x, sum.shell_y, sum.shell_z);
    const double spd = std::hypot(sum.shell_vx, std::hypot(sum.shell_vy, sum.shell_vz));
    if (spd > 0.2) {
      pe_scene.shell_mesh->rotation.y = std::atan2(-sum.shell_vz, sum.shell_vx);
      pe_scene.shell_mesh->rotation.z = 1.5707963267948966 - std::atan2(sum.shell_vy, std::hypot(sum.shell_vx, sum.shell_vz));
    }
    pe_scene.shell_mesh->visible = (!sum.impacted || sum.ricocheted || sum.perforated || sum.sim_time_s < 1.8);
    if (pe_scene.tracer_beam_mesh) {
      if (spd > 2.5 && (!sum.impacted || sum.ricocheted)) {
        const double inv = 1.0 / spd;
        pe_scene.tracer_beam_mesh->visible = true;
        pe_scene.tracer_beam_mesh->position.set(
            sum.shell_x - sum.shell_vx * inv * 0.52,
            sum.shell_y - sum.shell_vy * inv * 0.52,
            sum.shell_z - sum.shell_vz * inv * 0.52);
        pe_scene.tracer_beam_mesh->rotation.y = pe_scene.shell_mesh->rotation.y;
        pe_scene.tracer_beam_mesh->rotation.z = pe_scene.shell_mesh->rotation.z;
      } else {
        pe_scene.tracer_beam_mesh->visible = false;
      }
    }
  }
  if (pe_scene.impact_flash_mesh && pe_scene.impact_flash_mesh->material) {
    if (sum.flash_intensity_01 > 0.04) {
      pe_scene.impact_flash_mesh->visible = true;
      const double sc = 0.45 + 1.65 * sum.flash_intensity_01;
      pe_scene.impact_flash_mesh->scale.set(sc, sc, sc);
      if (sum.ammo_cookoff && sum.turret_y_offset_m > 0.05) {
        pe_scene.impact_flash_mesh->position.set(0.0, 1.52, 0.25);
      } else {
        pe_scene.impact_flash_mesh->position.set(sim.hitX(), sim.hitY(), sim.hitZ());
      }
      pe_scene.impact_flash_mesh->material->opacity = std::clamp(sum.flash_intensity_01 * 0.90, 0.0, 0.90);
    } else {
      pe_scene.impact_flash_mesh->visible = false;
    }
  }
  // Sync Expanding Ground Shock-Dust Wave Beneath Tracks!
  if (pe_scene.shock_dust_cloud && pe_scene.shock_dust_cloud->geometry) {
    std::vector<float> sdp, sdc;
    for (const auto& d : sim.shockDust()) {
      if (!d.active) continue;
      sdp.push_back(static_cast<float>(d.x));
      sdp.push_back(static_cast<float>(d.y));
      sdp.push_back(static_cast<float>(d.z));
      const float fade = static_cast<float>(std::clamp(1.0 - d.age_s / 4.5, 0.22, 0.85));
      sdc.push_back(0.76f * fade);
      sdc.push_back(0.71f * fade);
      sdc.push_back(0.61f * fade);
    }
    if (!sdp.empty()) {
      pe_scene.shock_dust_cloud->geometry->setAttribute("position", fs::attr(std::move(sdp), 3));
      pe_scene.shock_dust_cloud->geometry->setAttribute("color", fs::attr(std::move(sdc), 3));
      pe_scene.shock_dust_cloud->geometry->computeBoundingSphere();
      pe_scene.shock_dust_cloud->visible = true;
    } else {
      pe_scene.shock_dust_cloud->visible = false;
    }
  }

  // 5. Sync 6-DOF Popped Rivets, Shattered SiC Ceramic Tiles, ERA Flyer Plates & Velocity-Stretched Spall Streaks!
  std::size_t fidx = 0;
  std::vector<float> spk_p, spk_c;
  std::vector<std::array<double, 3>> r_pos, r_vel, r_col;
  for (const auto& f : sim.fragments()) {
    if (!f.active) continue;
    if (f.is_hot_spark) {
      spk_p.push_back(static_cast<float>(f.x));
      spk_p.push_back(static_cast<float>(f.y));
      spk_p.push_back(static_cast<float>(f.z));
      spk_c.push_back(1.0f);
      spk_c.push_back(0.76f);
      spk_c.push_back(0.22f);
      r_pos.push_back({f.x, f.y, f.z});
      r_vel.push_back({f.vx, f.vy, f.vz});
      r_col.push_back({1.0, 0.72, 0.20});
    } else if (fidx < pe_scene.fragment_meshes.size()) {
      auto& m = pe_scene.fragment_meshes[fidx++];
      if (m) {
        m->visible = true;
        m->position.set(f.x, f.y, f.z);
        m->rotation.set(f.rx, f.ry, f.rz);
        m->scale.set(f.sx, f.sy, f.sz);
        if (m->material) m->material->color = fs::Color(f.color_hex);
      }
    }
  }
  for (; fidx < pe_scene.fragment_meshes.size(); ++fidx) {
    if (pe_scene.fragment_meshes[fidx]) pe_scene.fragment_meshes[fidx]->visible = false;
  }
  if (pe_scene.spark_ribbons_mesh) {
    if (!r_pos.empty()) {
      pe_scene.spark_ribbons_mesh->geometry = buildMotionSparkRibbonGeometry(r_pos, r_vel, r_col, 0.011, 0.032);
      pe_scene.spark_ribbons_mesh->visible = true;
    } else {
      pe_scene.spark_ribbons_mesh->visible = false;
    }
  }
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    if (!spk_p.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(spk_p), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(spk_c), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

namespace {
// Helper to append an axis-aligned box with clean per-face normals and either monolithic panel-projected UVs
// (so bitumen Fugen seams appear strictly on the 3.60 m x 2.80 m slab perimeter!) or interior concrete UVs!
void appendTexturedSubBox(
    std::vector<float>& pos, std::vector<float>& nrm, std::vector<float>& uvs, std::vector<std::uint32_t>& idx,
    double x0, double y0, double z0, double x1, double y1, double z1,
    double panel_w = 0.0, double panel_h = 0.0) {
  auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz,
                     double u0, double v0, double u1, double v1) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
    const float fu[4] = {static_cast<float>(u0), static_cast<float>(u1), static_cast<float>(u1), static_cast<float>(u0)};
    const float fv[4] = {static_cast<float>(v0), static_cast<float>(v0), static_cast<float>(v1), static_cast<float>(v1)};
    for (int i = 0; i < 4; ++i) {
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
      nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
      uvs.push_back(fu[i]); uvs.push_back(fv[i]);
    }
    idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
    idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
  };
  double fu0 = 0.14, fv0 = 0.14, fu1 = 0.86, fv1 = 0.86;
  if (panel_w > 0.1 && panel_h > 0.1) {
    // Seamless monolithic UV projection across the entire 3.60 m x 2.80 m precast panel face!
    fu0 = std::clamp((x0 + 0.5 * panel_w) / panel_w, 0.0, 1.0);
    fu1 = std::clamp((x1 + 0.5 * panel_w) / panel_w, 0.0, 1.0);
    fv0 = std::clamp((y0 + 0.5 * panel_h) / panel_h, 0.0, 1.0);
    fv1 = std::clamp((y1 + 0.5 * panel_h) / panel_h, 0.0, 1.0);
  }
  addFace({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, 0.0, 0.0, 1.0, fu0, fv0, fu1, fv1);
  addFace({{{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}}, 0.0, 0.0, -1.0, fu0, fv0, fu1, fv1);
  // Reveal jambs, top/bottom edges & sills sample interior concrete UV band (zero fake black border lines!)
  addFace({{{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}}, 1.0, 0.0, 0.0, 0.16, 0.16, 0.84, 0.84);
  addFace({{{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}}, -1.0, 0.0, 0.0, 0.16, 0.16, 0.84, 0.84);
  addFace({{{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}}, 0.0, 1.0, 0.0, 0.16, 0.16, 0.84, 0.84);
  addFace({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, 0.0, -1.0, 0.0, 0.16, 0.16, 0.84, 0.84);
}

// Real 1:1 Metric Punched-Window WBS 70 Precast Concrete Facade Wall Panel (3.56 m x 2.76 m x 0.28 m):
// Solid left/right piers, lower spandrel apron, upper concrete lintel, protruding window sill & REAL hollow opening!
std::shared_ptr<fs::BufferGeometry> buildPunchedWbs70FacadePanelGeometry(
    double w, double h, double t, double win_w, double win_h, double sill_h, bool add_sill_ledge) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  const double hx = 0.5 * w, hy = 0.5 * h, hz = 0.5 * t;
  const double wy0 = -hy + sill_h;
  const double wy1 = wy0 + win_h;
  const double wx0 = -0.5 * win_w;
  const double wx1 =  0.5 * win_w;
  // 1. Lower solid concrete spandrel apron (Bruestung) — monolithic panel-projected UVs!
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, -hy, -hz, hx, wy0, hz, w, h);
  // 2. Upper solid concrete lintel header (Sturz)
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, wy1, -hz, hx, hy, hz, w, h);
  // 3. Left & right full-thickness solid concrete wall piers flanking the punched opening
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, wy0, -hz, wx0, wy1, hz, w, h);
  appendTexturedSubBox(pos, nrm, uvs, idx, wx1, wy0, -hz, hx, wy1, hz, w, h);
  // 4. Protruding precast exterior concrete window sill ledge (Fensterbank) casting sharp shadow beneath window!
  if (add_sill_ledge) {
    appendTexturedSubBox(pos, nrm, uvs, idx, wx0 - 0.06, wy0 - 0.08, -hz, wx1 + 0.06, wy0 + 0.02, hz + 0.08);
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Real 1:1 Metric WBS 70/11 Precast Loggia & Balcony Assembly (3.56 m x 2.76 m x 1.38 m):
// Punched rear balcony wall + cantilevered floor slab + concrete balustrade with drainage slot + side divider walls!
std::shared_ptr<fs::BufferGeometry> buildRealWbs70LoggiaPanelGeometry(double w, double h, double d) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  const double hx = 0.5 * w, hy = 0.5 * h, hz = 0.5 * d;
  // 1. Rear punched precast balcony wall (z = -hz .. -hz + 0.28, flush with neighboring facade walls!)
  const double wz0 = -hz, wz1 = -hz + 0.28;
  const double wy0 = -hy + 0.90, wy1 = wy0 + 1.38;
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, -hy, wz0, hx, wy0, wz1, w, h);
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, wy1, wz0, hx, hy, wz1, w, h);
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, wy0, wz0, -1.04, wy1, wz1, w, h);
  appendTexturedSubBox(pos, nrm, uvs, idx,  1.04, wy0, wz0,  hx, wy1, wz1, w, h);
  // 2. Cantilevered concrete balcony floor deck slab (0.18 m thick, projects 1.10 m forward!)
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, -hy, wz1, hx, -hy + 0.18, hz);
  // 3. Front precast concrete balustrade screen (Bruestung) with signature WBS 70 bottom drainage gap + top coping!
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, -hy + 0.28, hz - 0.14, hx, -hy + 1.10, hz, w, h);
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx - 0.02, -hy + 1.10, hz - 0.17, hx + 0.02, -hy + 1.18, hz + 0.03);
  // 4. Flanking concrete privacy side divider panels
  appendTexturedSubBox(pos, nrm, uvs, idx, -hx, -hy + 0.18, wz1, -hx + 0.16, hy, hz - 0.14);
  appendTexturedSubBox(pos, nrm, uvs, idx,  hx - 0.16, -hy + 0.18, wz1, hx, hy, hz - 0.14);
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// 3-Panel Precast Concrete Side Gable Wall (0.22 m x 2.62 m x 10.44 m -> 3 real 3.48 m vertical precast slab joints!)
std::shared_ptr<fs::BufferGeometry> buildWbs70GableWallGeometry(double t, double h, double depth) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  const double hx = 0.5 * t, hy = 0.5 * h, hz = 0.5 * depth;
  auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz,
                     double u0, double v0, double u1, double v1) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
    const float fu[4] = {static_cast<float>(u0), static_cast<float>(u1), static_cast<float>(u1), static_cast<float>(u0)};
    const float fv[4] = {static_cast<float>(v0), static_cast<float>(v0), static_cast<float>(v1), static_cast<float>(v1)};
    for (int i = 0; i < 4; ++i) {
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
      pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
      nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
      uvs.push_back(fu[i]); uvs.push_back(fv[i]);
    }
    idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
    idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
  };
  // +X / -X exterior gable faces tile 3 exact 3.48 m panels horizontally per story!
  addFace({{{ hx, -hy,  hz}, { hx, -hy, -hz}, { hx,  hy, -hz}, { hx,  hy,  hz}}},  1.0, 0.0, 0.0, 0.0, 0.0, 3.0, 1.0);
  addFace({{{-hx, -hy, -hz}, {-hx, -hy,  hz}, {-hx,  hy,  hz}, {-hx,  hy, -hz}}}, -1.0, 0.0, 0.0, 0.0, 0.0, 3.0, 1.0);
  addFace({{{-hx, -hy,  hz}, { hx, -hy,  hz}, { hx,  hy,  hz}, {-hx,  hy,  hz}}},  0.0, 0.0, 1.0, 0.15, 0.0, 0.85, 1.0);
  addFace({{{ hx, -hy, -hz}, {-hx, -hy, -hz}, {-hx,  hy, -hz}, { hx,  hy, -hz}}},  0.0, 0.0, -1.0, 0.15, 0.0, 0.85, 1.0);
  addFace({{{-hx,  hy,  hz}, { hx,  hy,  hz}, { hx,  hy, -hz}, {-hx,  hy, -hz}}},  0.0, 1.0, 0.0, 0.15, 0.15, 0.85, 0.85);
  addFace({{{-hx, -hy, -hz}, { hx, -hy, -hz}, { hx, -hy,  hz}, {-hx, -hy,  hz}}},  0.0, -1.0, 0.0, 0.15, 0.15, 0.85, 0.85);
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// 4 Distinct Irregular Jagged Polygonal Fractured Concrete Slab VBOs (normalized [-0.5, +0.5])
// with rough zig-zag broken edges & protruding bent steel rebar stub fins along the fracture line!
std::shared_ptr<fs::BufferGeometry> buildJaggedConcreteFractureGeometry(int variant) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;

  // Convex/star-shaped jagged 2D concrete fracture silhouettes (CCW in XY, extruded across Z in [-0.5, +0.5])
  std::vector<std::array<double, 2>> poly;
  if (variant == 0) {
    // Diagonal cracked triangular concrete slab chunk with zig-zag split edge
    poly = {{-0.50, -0.48}, {0.48, -0.48}, {0.50, -0.10}, {0.18, 0.08}, {-0.08, 0.34}, {-0.38, 0.48}, {-0.50, 0.22}};
  } else if (variant == 1) {
    // Torn concrete window-corner pier chunk (ragged L-break silhouette)
    poly = {{-0.48, -0.50}, {0.46, -0.44}, {0.44, -0.02}, {0.06, 0.04}, {0.02, 0.48}, {-0.38, 0.50}, {-0.50, 0.14}};
  } else if (variant == 2) {
    // Stepped cracked floor-slab wedge with jagged fracture teeth
    poly = {{-0.50, -0.36}, {-0.06, -0.50}, {0.48, -0.30}, {0.50, 0.18}, {0.16, 0.46}, {-0.26, 0.44}, {-0.48, 0.12}};
  } else {
    // Asymmetric shattered concrete corner block
    poly = {{-0.46, -0.48}, {0.34, -0.50}, {0.50, -0.04}, {0.28, 0.44}, {-0.18, 0.50}, {-0.50, 0.18}};
  }

  const std::size_t nv = poly.size();
  double cx = 0.0, cy = 0.0;
  for (const auto& pt : poly) { cx += pt[0]; cy += pt[1]; }
  cx /= static_cast<double>(nv);
  cy /= static_cast<double>(nv);

  auto pushV = [&](double x, double y, double z, double nx, double ny, double nz, double u, double v) {
    pos.push_back(static_cast<float>(x)); pos.push_back(static_cast<float>(y)); pos.push_back(static_cast<float>(z));
    nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
    uvs.push_back(static_cast<float>(u)); uvs.push_back(static_cast<float>(v));
  };

  // Front (+Z) & Back (-Z) ragged fractured faces (interior concrete UV band 0.16..0.84)
  const std::uint32_t cf = static_cast<std::uint32_t>(pos.size() / 3);
  pushV(cx, cy, 0.5, 0.0, 0.0, 1.0, 0.5, 0.5);
  for (std::size_t i = 0; i < nv; ++i) {
    pushV(poly[i][0], poly[i][1], 0.5, 0.0, 0.0, 1.0, 0.5 + poly[i][0] * 0.68, 0.5 + poly[i][1] * 0.68);
  }
  for (std::size_t i = 0; i < nv; ++i) {
    const std::size_t ni = (i + 1) % nv;
    idx.push_back(cf); idx.push_back(cf + 1u + static_cast<std::uint32_t>(i)); idx.push_back(cf + 1u + static_cast<std::uint32_t>(ni));
  }

  const std::uint32_t cb = static_cast<std::uint32_t>(pos.size() / 3);
  pushV(cx, cy, -0.5, 0.0, 0.0, -1.0, 0.5, 0.5);
  for (std::size_t i = 0; i < nv; ++i) {
    pushV(poly[i][0], poly[i][1], -0.5, 0.0, 0.0, -1.0, 0.5 + poly[i][0] * 0.68, 0.5 + poly[i][1] * 0.68);
  }
  for (std::size_t i = 0; i < nv; ++i) {
    const std::size_t ni = (i + 1) % nv;
    idx.push_back(cb); idx.push_back(cb + 1u + static_cast<std::uint32_t>(ni)); idx.push_back(cb + 1u + static_cast<std::uint32_t>(i));
  }

  // Rough fractured perimeter side walls
  for (std::size_t i = 0; i < nv; ++i) {
    const std::size_t ni = (i + 1) % nv;
    const double x0 = poly[i][0], y0 = poly[i][1];
    const double x1 = poly[ni][0], y1 = poly[ni][1];
    double nx = y1 - y0, ny = -(x1 - x0);
    const double nl = std::max(1e-6, std::hypot(nx, ny));
    nx /= nl; ny /= nl;
    const std::uint32_t b = static_cast<std::uint32_t>(pos.size() / 3);
    pushV(x0, y0, -0.5, nx, ny, 0.0, 0.22, 0.22);
    pushV(x1, y1, -0.5, nx, ny, 0.0, 0.78, 0.22);
    pushV(x1, y1,  0.5, nx, ny, 0.0, 0.78, 0.78);
    pushV(x0, y0,  0.5, nx, ny, 0.0, 0.22, 0.78);
    idx.push_back(b + 0); idx.push_back(b + 1); idx.push_back(b + 2);
    idx.push_back(b + 0); idx.push_back(b + 2); idx.push_back(b + 3);
  }

  // Two protruding torn steel rebar stubs sticking cleanly out of the jagged fracture face!
  appendTexturedSubBox(pos, nrm, uvs, idx, 0.16, 0.02, -0.06, 0.62, 0.08, 0.06);
  appendTexturedSubBox(pos, nrm, uvs, idx, -0.05, 0.24, -0.06, 0.36, 0.30, 0.06);

  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Composite Precast Concrete Balcony / Loggia Geometry (for 9-story P-44 preset)
// Built into ONE single BufferGeometry so all 16 high-rise balconies share 1 GPU VBO with crisp recessed depth!
std::shared_ptr<fs::BufferGeometry> buildPrecastBalconyGeometry(double sx, double sy, double sz) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;

  auto addBox = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
    auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz) {
      const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
      const float fu[4] = {0.0f, 1.0f, 1.0f, 0.0f};
      const float fv[4] = {0.0f, 0.0f, 1.0f, 1.0f};
      for (int i = 0; i < 4; ++i) {
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
        nrm.push_back(static_cast<float>(nx));
        nrm.push_back(static_cast<float>(ny));
        nrm.push_back(static_cast<float>(nz));
        uvs.push_back(fu[i]);
        uvs.push_back(fv[i]);
      }
      idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
      idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
    };
    addFace({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, 0.0, 0.0, 1.0);   // +Z front
    addFace({{{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}}, 0.0, 0.0, -1.0);  // -Z back
    addFace({{{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}}, 1.0, 0.0, 0.0);   // +X right
    addFace({{{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}}, -1.0, 0.0, 0.0);  // -X left
    addFace({{{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}}, 0.0, 1.0, 0.0);   // +Y top
    addFace({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, 0.0, -1.0, 0.0);  // -Y bottom
  };

  const double hx = 0.5 * sx, hy = 0.5 * sy, hz = 0.5 * sz;
  const double deck_t = 0.08;
  const double wall_t = 0.075;
  const double cap_h = 0.045;
  // 1. Cantilevered bottom concrete deck slab
  addBox(-hx, -hy, -hz, hx, -hy + deck_t, hz);
  // 2. Front precast concrete parapet screen
  addBox(-hx, -hy + deck_t, hz - wall_t, hx, hy - cap_h, hz);
  // 3. Left & right privacy concrete side cheeks
  addBox(-hx, -hy + deck_t, -hz, -hx + wall_t, hy - cap_h, hz - wall_t);
  addBox(hx - wall_t, -hy + deck_t, -hz, hx, hy - cap_h, hz - wall_t);
  // 4. Projecting top parapet railing lip
  addBox(-hx - 0.015, hy - cap_h, hz - wall_t - 0.015, hx + 0.015, hy, hz + 0.015);

  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Merged 1-Draw-Call Architectural Window Sash Frame Geometry (perimeter + 3-pane mullions/fortochka or stairwell bars)
std::shared_ptr<fs::BufferGeometry> buildMergedWindowSashGeometry(double sx, double sy, bool is_stairwell) {
  std::vector<float> pos, nrm, uvs;
  std::vector<std::uint32_t> idx;
  auto addBox = [&](double cx, double cy, double cz, double bx, double by, double bz) {
    const double x0 = cx - 0.5 * bx, x1 = cx + 0.5 * bx;
    const double y0 = cy - 0.5 * by, y1 = cy + 0.5 * by;
    const double z0 = cz - 0.5 * bz, z1 = cz + 0.5 * bz;
    auto addFace = [&](const std::array<std::array<double, 3>, 4>& pts, double nx, double ny, double nz) {
      const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
      for (int i = 0; i < 4; ++i) {
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][0]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][1]));
        pos.push_back(static_cast<float>(pts[static_cast<std::size_t>(i)][2]));
        nrm.push_back(static_cast<float>(nx)); nrm.push_back(static_cast<float>(ny)); nrm.push_back(static_cast<float>(nz));
        uvs.push_back(0.5f); uvs.push_back(0.5f);
      }
      idx.push_back(base + 0); idx.push_back(base + 1); idx.push_back(base + 2);
      idx.push_back(base + 0); idx.push_back(base + 2); idx.push_back(base + 3);
    };
    addFace({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, 0.0, 0.0, 1.0);
    addFace({{{x1, y0, z0}, {x0, y0, z0}, {x0, y1, z0}, {x1, y1, z0}}}, 0.0, 0.0, -1.0);
    addFace({{{x1, y0, z1}, {x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}}}, 1.0, 0.0, 0.0);
    addFace({{{x0, y0, z0}, {x0, y0, z1}, {x0, y1, z1}, {x0, y1, z0}}}, -1.0, 0.0, 0.0);
    addFace({{{x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0}, {x0, y1, z0}}}, 0.0, 1.0, 0.0);
    addFace({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, 0.0, -1.0, 0.0);
  };
  const double t = 0.032;
  addBox(0.0, -0.5 * sy, 0.0, sx + 0.05, t, 0.068);  // Sill
  addBox(0.0,  0.5 * sy, 0.0, sx + 0.05, t, 0.060);  // Head
  addBox(-0.5 * sx, 0.0, 0.0, t, sy + 0.02, 0.052);  // Left jamb
  addBox( 0.5 * sx, 0.0, 0.0, t, sy + 0.02, 0.052);  // Right jamb
  if (is_stairwell) {
    addBox(0.0, -0.17 * sy, 0.0, sx, 0.024, 0.046);
    addBox(0.0,  0.17 * sy, 0.0, sx, 0.024, 0.046);
  } else {
    // Classic 3-pane GDR WBS 70 / Soviet casement sash with top-right ventilation transom
    addBox(-0.17 * sx, 0.0, 0.0, 0.026, sy, 0.048);
    addBox( 0.17 * sx, 0.0, 0.0, 0.026, sy, 0.048);
    addBox( 0.34 * sx, 0.16 * sy, 0.0, 0.32 * sx, 0.024, 0.048);
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(idx);
  geo->computeBoundingSphere();
  return geo;
}

// Botanical Multi-Branch Courtyard Tree using Alpha-Cutout Intersecting Leafy Branch Cards (zero sphere balloons!)
std::shared_ptr<fs::Group> buildAlphaCardTreeGroup(
    double x, double z, double scale,
    const fs::MaterialPtr& bark_mat,
    const fs::MaterialPtr& leaf_card_mat) {
  auto grp = fs::make<fs::Group>();
  grp->position.set(x, 0.0, z);
  grp->scale.set(scale, scale, scale);

  auto trunk = fs::make<fs::Mesh>(fs::cylinderGeometry(0.055, 0.105, 1.65, 8), bark_mat);
  trunk->position.set(0.0, 0.82, 0.0);
  trunk->castShadow = true;
  grp->add(trunk);

  const double limbs[3][5] = {
      { 0.15, 1.55,  0.09,  0.22, -0.34},
      {-0.17, 1.48,  0.07,  0.18,  0.38},
      { 0.02, 1.60, -0.14, -0.30,  0.06},
  };
  for (int i = 0; i < 3; ++i) {
    auto lb = fs::make<fs::Mesh>(fs::cylinderGeometry(0.024, 0.048, 0.82, 6), bark_mat);
    lb->position.set(limbs[i][0], limbs[i][1], limbs[i][2]);
    lb->rotation.x = limbs[i][3];
    lb->rotation.z = limbs[i][4];
    lb->castShadow = true;
    grp->add(lb);
  }

  // 7 intersecting alpha-cutout leafy crown cards (airy organic silhouette & crisp leafy shadows!)
  auto card_geo = fs::planeGeometry(1.75, 1.85);
  const double cards[7][6] = {
      { 0.00, 2.28,  0.00, 0.00, 0.00,  0.00},
      { 0.00, 2.28,  0.00, 0.00, 1.05,  0.04},
      { 0.00, 2.28,  0.00, 0.00, 2.09, -0.04},
      { 0.28, 1.95,  0.22, 0.28, 0.52,  0.12},
      {-0.30, 1.98, -0.18, -0.24, 1.57, -0.10},
      { 0.08, 2.75,  0.06, 0.42, 0.78,  0.08},
      {-0.10, 2.68, -0.08, -0.38, 2.35, -0.08},
  };
  for (int i = 0; i < 7; ++i) {
    auto cm = fs::make<fs::Mesh>(card_geo, leaf_card_mat);
    cm->position.set(cards[i][0], cards[i][1], cards[i][2]);
    cm->rotation.set(cards[i][3], cards[i][4], cards[i][5]);
    const double s = (i < 3) ? 1.0 : ((i < 5) ? 0.78 : 0.68);
    cm->scale.set(s, s, s);
    cm->castShadow = true;
    cm->receiveShadow = true;
    grp->add(cm);
  }
  return grp;
}

// Detailed Metallic Parked Courtyard Car (configurable scale so 1:1 metric WBS 70 uses real ~4.1 m cars!)
std::shared_ptr<fs::Group> buildParkedCourtyardCarGroup(
    double x, double z, double yaw_rad, std::uint32_t paint_hex, double scale = 1.0) {
  auto grp = fs::make<fs::Group>();
  grp->position.set(x, 0.0, z);
  grp->rotation.y = yaw_rad;
  grp->scale.set(scale, scale, scale);

  fs::MaterialParams body_p{};
  body_p.color = fs::Color(paint_hex);
  body_p.specular = fs::Color(0xf8fafcu);
  body_p.shininess = 135.0;
  auto body_mat = fs::phong(body_p);
  body_mat->patch = createArchitecturalPbrPatch(0.0, 0.12, 0.08, 0.88, 0.0);

  fs::MaterialParams glass_p{};
  glass_p.color = fs::Color(0x162230u);
  glass_p.specular = fs::Color(0xe2f1ffu);
  glass_p.shininess = 210.0;
  auto glass_mat = fs::phong(glass_p);
  glass_mat->patch = createArchitecturalPbrPatch(0.0, 0.06, 0.05, 0.92, 0.0);

  fs::MaterialParams tire_p{};
  tire_p.color = fs::Color(0x1e2228u);
  tire_p.shininess = 18.0;
  auto tire_mat = fs::phong(tire_p);

  fs::MaterialParams trim_p{};
  trim_p.color = fs::Color(0xdbe2eau);
  trim_p.shininess = 110.0;
  auto rim_mat = fs::phong(trim_p);

  // Lower chassis & fenders (1:3.25 scale matching 9-story building: ~1.36 m long x 0.54 m wide x 0.44 m tall!)
  auto lower = fs::make<fs::Mesh>(fs::boxGeometry(0.54, 0.21, 1.36), body_mat);
  lower->position.set(0.0, 0.19, 0.0);
  lower->castShadow = true;
  lower->receiveShadow = true;
  grp->add(lower);

  // Greenhouse cabin & roof
  auto cabin = fs::make<fs::Mesh>(fs::boxGeometry(0.47, 0.17, 0.72), body_mat);
  cabin->position.set(0.0, 0.37, -0.04);
  cabin->castShadow = true;
  grp->add(cabin);

  // Windshield, rear glass & side window strip
  auto wstrip = fs::make<fs::Mesh>(fs::boxGeometry(0.49, 0.13, 0.64), glass_mat);
  wstrip->position.set(0.0, 0.365, -0.04);
  grp->add(wstrip);
  auto wfront = fs::make<fs::Mesh>(fs::boxGeometry(0.44, 0.13, 0.75), glass_mat);
  wfront->position.set(0.0, 0.365, -0.04);
  grp->add(wfront);

  // 4 Tires + Alloy Hubs
  auto tgeo = fs::cylinderGeometry(0.105, 0.105, 0.07, 12);
  auto hgeo = fs::cylinderGeometry(0.058, 0.058, 0.076, 10);
  const double wpos[4][2] = {{-0.26, 0.42}, {0.26, 0.42}, {-0.26, -0.42}, {0.26, -0.42}};
  for (int wi = 0; wi < 4; ++wi) {
    auto wh = fs::make<fs::Mesh>(tgeo, tire_mat);
    wh->rotation.z = 1.5707963267948966;
    wh->position.set(wpos[wi][0], 0.105, wpos[wi][1]);
    wh->castShadow = true;
    grp->add(wh);
    auto hub = fs::make<fs::Mesh>(hgeo, rim_mat);
    hub->rotation.z = 1.5707963267948966;
    hub->position.set(wpos[wi][0], 0.105, wpos[wi][1]);
    grp->add(hub);
  }
  return grp;
}
}  // namespace

// Scene 92: Brick-by-Brick, 9-Story Panel High-Rise & Long 4-Entrance GDR WBS 70 Plattenbau 5.0!
StructuralCollapseRebarPeScene buildStructuralCollapseRebarPEScene(const StructuralCollapseRebar3DSolver& sim) {
  const auto& cfg = sim.config();
  const bool is_panel_9f = (cfg.preset == CollapseStructurePreset::PanelHighrise9F);
  const bool is_wbs70 = (cfg.preset == CollapseStructurePreset::PlattenbauWbs70);
  const bool is_urban_panel = (is_panel_9f || is_wbs70);
  StructuralCollapseRebarPeScene out{};
  if (is_urban_panel) {
    // Dedicated Outdoor Architectural Rig: far = 680 m (1:1 metric WBS 70/11!) & 2048px PCF sun shadows!
    out.scene = fs::make<fs::Scene>();
    out.scene->name = is_wbs70 ? "ms_plattenbau_wbs70_11f_scene" : "ms_panel_highrise_9f_scene";
    out.scene->background = fs::Color(0xc8daecu);
    out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, is_wbs70 ? 0.40 : 0.15, is_wbs70 ? 680.0 : 260.0);
    if (is_wbs70) {
      out.camera->position.set(18.0, 19.0, 60.0);
      out.camera->lookAt(0.0, 17.2, 0.0);
    } else {
      out.camera->position.set(6.8, 4.4, 12.6);
      out.camera->lookAt(-0.25, 4.25, 0.0);
    }
    out.camera->updateProjectionMatrix();
    out.camera->updateMatrixWorld(true);

    // Sky-to-earth natural daylight hemisphere bounce
    auto hemi = fs::hemisphereLight(fs::Color(0xb8d8fau), fs::Color(0x6e6254u), 0.72);
    out.scene->add(hemi);

    // Golden-Afternoon Front-Left Raking Key Sun (-X, +Y, +Z):
    // Carves deep shadows inside every 0.28 m punched window reveal & illuminates sliced-open apartment rooms!
    auto sun = fs::directionalLight(fs::Color(0xfff1d6u), 1.48);
    sun->position.set(is_wbs70 ? -46.0 : -14.0, is_wbs70 ? 58.0 : 19.5, is_wbs70 ? 52.0 : 18.0);
    sun->target = fs::make<fs::Object3D>();
    sun->target->position.set(0.0, is_wbs70 ? 15.0 : 3.8, 0.0);
    out.scene->add(sun->target);
    sun->castShadow = true;
    sun->shadow.mapSize.set(2048, 2048);
    sun->shadow.bias = -0.0005;
    sun->shadow.normalBias = is_wbs70 ? 0.09 : 0.035;
    const double sh_x = is_wbs70 ? 44.0 : 14.0;
    const double sh_y = is_wbs70 ? 36.0 : 14.0;
    sun->shadow.camera = fs::orthographicCamera(-sh_x, sh_x, sh_y, -sh_y, 2.0, is_wbs70 ? 220.0 : 74.0);
    out.scene->add(sun);

    // Cool sky opposite rim light for clean balcony & rubble depth separation
    auto rim = fs::directionalLight(fs::Color(0x8bc0f4u), 0.44);
    rim->position.set(is_wbs70 ? 50.0 : 18.0, is_wbs70 ? 32.0 : 11.5, is_wbs70 ? -36.0 : -12.0);
    rim->target = sun->target;
    out.scene->add(rim);

    // Procedural Atmospheric Daylight Cloud Sky Dome (fog-exempt, 1:1 metric radius = 340 m for WBS 70/11!)
    fs::MaterialParams sky_p{};
    sky_p.color = fs::Color(0xffffffu);
    sky_p.map = proceduralDaylightCloudSkyTexture();
    sky_p.side = fs::Side::Double;
    sky_p.depthWrite = false;
    sky_p.fog = false;
    auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(is_wbs70 ? 340.0 : 125.0, 32, 18), fs::basic(sky_p));
    sky_dome->position.set(0.0, is_wbs70 ? 15.0 : 4.0, 0.0);
    out.scene->add(sky_dome);
  } else {
    auto base = makeStudioBaseScene("ms_rebar_collapse_92", 5.8, 4.0, 6.8, 0.0, 2.0, 0.0);
    out.scene = base.scene;
    out.camera = base.camera;
    out.scene->background = fs::Color(0xcfdff0u);
  }

  // 1. Urban Courtyard / True 1:1 Metric GDR Boulevard Environment OR Engineering Testing Yard Pad
  if (is_wbs70) {
    auto asphalt_pbr_patch = createArchitecturalPbrPatch(0.48, 0.86, 0.20, 0.16, 0.0);
    // True 1:1 Metric 480x480 m East German Urban Boulevard (43.2 m x 35.8 m 11-Story WBS 70/11 Plattenbau!)
    fs::MaterialParams asph_p{};
    asph_p.color = fs::Color(0x9ca4aeu);
    asph_p.map = proceduralCourtyardAsphaltTexture();
    asph_p.shininess = 12.0;
    auto road_mat = fs::phong(asph_p);
    road_mat->patch = asphalt_pbr_patch;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(480.0, 0.20, 480.0), road_mat);
    road->position.set(0.0, -0.09, 0.0);
    road->receiveShadow = true;
    out.scene->add(road);

    // Continuous 54 m concrete pedestrian promenade (Gehwegplatten) running along all 4 entrances
    fs::MaterialParams sw_p{};
    sw_p.color = fs::Color(0xc2c8d0u);
    sw_p.map = proceduralConcreteMasonryTexture();
    sw_p.shininess = 16.0;
    auto sw_mat = fs::phong(sw_p);
    sw_mat->patch = asphalt_pbr_patch;
    auto sidewalk = fs::make<fs::Mesh>(fs::boxGeometry(54.0, 0.16, 17.5), sw_mat);
    sidewalk->position.set(0.0, 0.08, 2.2);
    sidewalk->receiveShadow = true;
    out.scene->add(sidewalk);

    fs::MaterialParams curb_p{};
    curb_p.color = fs::Color(0xd4d8deu);
    curb_p.shininess = 16.0;
    auto curb_front = fs::make<fs::Mesh>(fs::boxGeometry(54.3, 0.24, 0.36), fs::phong(curb_p));
    curb_front->position.set(0.0, 0.12, 11.0);
    curb_front->castShadow = true;
    curb_front->receiveShadow = true;
    out.scene->add(curb_front);

    // Organic urban grass lawns flanking left, right & foreground across the 8.5 m residential street
    fs::MaterialParams grass_p{};
    grass_p.color = fs::Color(0xdce6d4u);
    grass_p.map = proceduralUrbanLawnGrassTexture();
    grass_p.shininess = 6.0;
    for (double gx : {-40.0, 40.0}) {
      auto lawn = fs::make<fs::Mesh>(fs::boxGeometry(26.0, 0.16, 56.0), fs::phong(grass_p));
      lawn->position.set(gx, 0.08, 4.0);
      lawn->receiveShadow = true;
      out.scene->add(lawn);
      auto lcurb = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.24, 56.0), fs::phong(curb_p));
      lcurb->position.set(gx > 0 ? gx - 13.0 : gx + 13.0, 0.12, 4.0);
      lcurb->receiveShadow = true;
      out.scene->add(lcurb);
    }
    auto fg_lawn = fs::make<fs::Mesh>(fs::boxGeometry(86.0, 0.16, 24.0), fs::phong(grass_p));
    fg_lawn->position.set(0.0, 0.08, 31.5);
    fg_lawn->receiveShadow = true;
    out.scene->add(fg_lawn);
    auto fg_curb = fs::make<fs::Mesh>(fs::boxGeometry(86.0, 0.24, 0.36), fs::phong(curb_p));
    fg_curb->position.set(0.0, 0.12, 19.6);
    fg_curb->receiveShadow = true;
    out.scene->add(fg_curb);

    // Continuous 43.6 m x 1.40 m Concrete Basement Plinth (Sockel) + 8 Recessed Cellar Vents (Kellerfenster)
    fs::MaterialParams pl_p{};
    pl_p.color = fs::Color(0x6e7680u);
    pl_p.map = proceduralConcreteMasonryTexture();
    pl_p.shininess = 14.0;
    auto plinth = fs::make<fs::Mesh>(fs::boxGeometry(43.6, 1.40, 11.0), fs::phong(pl_p));
    plinth->position.set(0.0, 0.70, 0.0);
    plinth->castShadow = true;
    plinth->receiveShadow = true;
    out.scene->add(plinth);

    fs::MaterialParams vent_p{};
    vent_p.color = fs::Color(0x1c232bu);
    auto vent_mat = fs::phong(vent_p);
    for (int b = 0; b < 12; ++b) {
      if (b == 1 || b == 4 || b == 7 || b == 10) continue;
      const double vx = -21.60 + (static_cast<double>(b) + 0.5) * 3.60;
      auto bwin = fs::make<fs::Mesh>(fs::boxGeometry(1.75, 0.52, 0.14), vent_mat);
      bwin->position.set(vx, 0.82, 5.52);
      out.scene->add(bwin);
    }

    // 4 Real 1:1 Metric GDR WBS 70/11 Entrance Portals (Eingaenge 1..4: Concrete Canopy Vordach, Steps, Lobby Door!)
    fs::MaterialParams door_p{};
    door_p.color = fs::Color(0x243340u);
    door_p.specular = fs::Color(0xa6c4dcu);
    door_p.shininess = 85.0;
    auto door_mat = fs::phong(door_p);
    fs::MaterialParams accent_p{};
    accent_p.color = fs::Color(0xb8a894u);
    accent_p.map = proceduralConcreteMasonryTexture();
    accent_p.shininess = 20.0;
    auto accent_mat = fs::phong(accent_p);
    for (int st_b : {1, 4, 7, 10}) {
      const double ex = -21.60 + (static_cast<double>(st_b) + 0.5) * 3.60;
      auto edoor = fs::make<fs::Mesh>(fs::boxGeometry(2.10, 2.40, 0.18), door_mat);
      edoor->position.set(ex, 2.55, 5.34);
      out.scene->add(edoor);
      auto estep = fs::make<fs::Mesh>(fs::boxGeometry(3.60, 0.90, 2.20), fs::phong(pl_p));
      estep->position.set(ex, 0.45, 6.55);
      estep->castShadow = true;
      estep->receiveShadow = true;
      out.scene->add(estep);
      if (st_b == 1 || st_b == 10) {
        auto canopy = fs::make<fs::Mesh>(fs::boxGeometry(3.90, 0.28, 2.40), accent_mat);
        canopy->position.set(ex, 4.02, 6.60);
        canopy->castShadow = true;
        canopy->receiveShadow = true;
        out.scene->add(canopy);
        for (double dx : {-1.55, 1.55}) {
          auto pil = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 3.10, 0.14), vent_mat);
          pil->position.set(ex + dx, 2.45, 7.55);
          out.scene->add(pil);
        }
      }
    }

    // Rooftop GDR Yagi TV Antenna Masts atop Standing Outer Flank Elevator Penthouses (y = 35.8..40.5 m!)
    fs::MaterialParams mast_p{};
    mast_p.color = fs::Color(0x475569u);
    mast_p.shininess = 90.0;
    auto mast_mat = fs::phong(mast_p);
    for (int st_b : {1, 10}) {
      const double ax = -21.60 + (static_cast<double>(st_b) + 0.5) * 3.60;
      auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.06, 0.09, 4.4, 8), mast_mat);
      pole->position.set(ax, 38.0, -0.80);
      out.scene->add(pole);
      for (double ay : {38.9, 39.7}) {
        auto cross = fs::make<fs::Mesh>(fs::boxGeometry(2.1, 0.06, 0.06), mast_mat);
        cross->position.set(ax, ay, -0.80);
        out.scene->add(cross);
      }
    }

    // Real 1:1 Metric 12-14 m Tall Alpha-Cutout Leafy Birch/Linden Trees (reach 4th-5th floor just like Berlin-Marzahn!)
    fs::MaterialParams trk_p{};
    trk_p.color = fs::Color(0x7c7064u);
    trk_p.map = proceduralTimberGrainTexture();
    auto trk_mat = fs::phong(trk_p);
    fs::MaterialParams leaf_p{};
    leaf_p.color = fs::Color(0xffffffu);
    leaf_p.map = proceduralTreeFoliageCardTexture();
    leaf_p.alphaTest = 0.45;
    leaf_p.side = fs::Side::Double;
    leaf_p.shininess = 8.0;
    auto leaf_card_mat = fs::phong(leaf_p);

    out.scene->add(buildAlphaCardTreeGroup(-29.5,  11.5, 4.1, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup( 29.5,  11.0, 3.9, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup(-32.5,  -8.5, 4.4, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup( 32.5,  -9.0, 4.3, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup(-23.0,  24.5, 3.6, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup( 24.0,  25.0, 3.8, trk_mat, leaf_card_mat));

    // 4 Real 1:1 Metric (~4.1 m long) Parked GDR / European Cars Along Boulevard Curb (scale = 3.0 -> exact real cars!)
    out.scene->add(buildParkedCourtyardCarGroup(-20.5, 13.8, 1.56, 0x7aaac6u, 2.85));  // Pastel sky-blue Trabant 601
    out.scene->add(buildParkedCourtyardCarGroup(-14.8, 13.8, 1.58, 0xcab48au, 3.05));  // Warm beige Wartburg 353
    out.scene->add(buildParkedCourtyardCarGroup( 15.2, 13.8, 1.57, 0x26415eu, 3.10));  // Dark-navy sedan
    out.scene->add(buildParkedCourtyardCarGroup( 21.0, 13.8, 1.55, 0xbec7d2u, 3.00));  // Silver hatchback

    // 4 Real 8.5 m Tall East German Concrete Streetlamps (Peitschenleuchten) & Courtyard Benches Along Promenade
    fs::MaterialParams bench_p{};
    bench_p.color = fs::Color(0x7c5334u);
    bench_p.map = proceduralTimberGrainTexture();
    auto bench_mat = fs::phong(bench_p);
    for (double lx : {-24.5, -12.0, 12.0, 24.5}) {
      auto lpole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.11, 0.19, 8.6, 8), fs::phong(pl_p));
      lpole->position.set(lx, 4.3, 11.4);
      lpole->castShadow = true;
      out.scene->add(lpole);
      auto larm = fs::make<fs::Mesh>(fs::boxGeometry(1.65, 0.10, 0.10), mast_mat);
      larm->position.set(lx, 8.55, 12.1);
      larm->rotation.y = 1.5707963;
      out.scene->add(larm);
    }
    for (double bx : {-13.5, 13.5}) {
      auto bench = fs::make<fs::Mesh>(fs::boxGeometry(1.95, 0.16, 0.58), bench_mat);
      bench->position.set(bx, 0.56, 8.8);
      bench->castShadow = true;
      out.scene->add(bench);
    }

    // 12 Real 1:1 Metric Neighboring 6-Story & 11-Story GDR WBS 70 Microdistrict Horizon Blocks!
    fs::MaterialParams bg_p{};
    bg_p.color = fs::Color(0xc4cedau);
    bg_p.map = proceduralDistantBlockFacadeTexture();
    bg_p.shininess = 6.0;
    auto bg_mat = fs::phong(bg_p);
    const double sky_blk[12][6] = {
        {-88.0, 12.0, -45.0, 38.0, 24.0, 10.8},
        {-48.0, 16.5, -62.0, 42.0, 33.0, 10.8},
        { -6.0, 17.0, -72.0, 44.0, 34.0, 10.8},
        { 38.0, 13.0, -64.0, 40.0, 26.0, 10.8},
        { 82.0, 16.5, -48.0, 42.0, 33.0, 10.8},
        {-76.0, 11.0,   6.0, 10.8, 22.0, 40.0},
        { 76.0, 12.0,   8.0, 10.8, 24.0, 42.0},
        {-66.0, 17.5, -98.0, 46.0, 35.0, 11.0},
        {-16.0, 14.0, -108.0, 46.0, 28.0, 11.0},
        { 34.0, 17.5, -102.0, 44.0, 35.0, 11.0},
        { 86.0, 16.0, -88.0, 42.0, 32.0, 11.0},
        {-96.0, 15.0, -78.0, 40.0, 30.0, 11.0},
    };
    for (int bi = 0; bi < 12; ++bi) {
      auto sb = fs::make<fs::Mesh>(fs::boxGeometry(sky_blk[bi][3], sky_blk[bi][4], sky_blk[bi][5]), bg_mat);
      sb->position.set(sky_blk[bi][0], sky_blk[bi][1], sky_blk[bi][2]);
      out.scene->add(sb);
    }
  } else if (is_panel_9f) {
    // Wide 160x160 m Seamless Urban Ground & Courtyard Asphalt (extends cleanly into atmospheric horizon haze!)
    fs::MaterialParams asph_p{};
    asph_p.color = fs::Color(0x9ca4aeu);
    asph_p.map = proceduralCourtyardAsphaltTexture();
    asph_p.shininess = 10.0;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(160.0, 0.08, 160.0), fs::phong(asph_p));
    road->position.set(0.0, -0.036, 0.0);
    road->receiveShadow = true;
    out.scene->add(road);

    // Raised concrete courtyard sidewalk apron & beveled curbstone border (bordyur!) around the 9-story building
    fs::MaterialParams sw_p{};
    sw_p.color = fs::Color(0xc0c6ceu);
    sw_p.map = proceduralConcreteMasonryTexture();
    sw_p.shininess = 14.0;
    auto sidewalk = fs::make<fs::Mesh>(fs::boxGeometry(8.8, 0.06, 5.2), fs::phong(sw_p));
    sidewalk->position.set(0.0, 0.03, 0.45);
    sidewalk->receiveShadow = true;
    out.scene->add(sidewalk);

    fs::MaterialParams curb_p{};
    curb_p.color = fs::Color(0xd2d6dcu);
    curb_p.shininess = 16.0;
    auto curb_front = fs::make<fs::Mesh>(fs::boxGeometry(8.92, 0.09, 0.14), fs::phong(curb_p));
    curb_front->position.set(0.0, 0.045, 3.05);
    curb_front->castShadow = true;
    curb_front->receiveShadow = true;
    out.scene->add(curb_front);

    // Organic urban courtyard grass lawn strips (zero polka dots!) framed by concrete curbstones
    fs::MaterialParams grass_p{};
    grass_p.color = fs::Color(0xdce6d4u);
    grass_p.map = proceduralUrbanLawnGrassTexture();
    grass_p.shininess = 6.0;
    for (double gx : {-8.4, 8.4}) {
      auto lawn = fs::make<fs::Mesh>(fs::boxGeometry(7.6, 0.06, 16.0), fs::phong(grass_p));
      lawn->position.set(gx, 0.03, 1.2);
      lawn->receiveShadow = true;
      out.scene->add(lawn);
      auto lcurb = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 0.09, 16.0), fs::phong(curb_p));
      lcurb->position.set(gx > 0 ? gx - 3.8 : gx + 3.8, 0.045, 1.2);
      lcurb->receiveShadow = true;
      out.scene->add(lcurb);
    }

    // Concrete foundation plinth (tsokol) under Floors 1..9 with dark recessed basement ventilation windows!
    fs::MaterialParams pl_p{};
    pl_p.color = fs::Color(0x747c86u);
    pl_p.map = proceduralConcreteMasonryTexture();
    pl_p.shininess = 14.0;
    auto plinth = fs::make<fs::Mesh>(fs::boxGeometry(6.32, 0.36, 2.74), fs::phong(pl_p));
    plinth->position.set(0.0, 0.18, 0.0);
    plinth->castShadow = true;
    plinth->receiveShadow = true;
    out.scene->add(plinth);
    fs::MaterialParams vent_p{};
    vent_p.color = fs::Color(0x1f262eu);
    auto vent_mat = fs::phong(vent_p);
    for (double vx : {-2.28, -0.76, 2.28}) {
      auto bwin = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.16, 0.06), vent_mat);
      bwin->position.set(vx, 0.21, 1.37);
      out.scene->add(bwin);
    }

    // Iconic Entrance Stairwell Porch (Pod'ezd), Steel Door, Concrete Steps, Canopy & Courtyard Bench!
    fs::MaterialParams door_p{};
    door_p.color = fs::Color(0x2b3945u);
    door_p.specular = fs::Color(0x94a3b8u);
    door_p.shininess = 68.0;
    auto edoor = fs::make<fs::Mesh>(fs::boxGeometry(0.76, 0.62, 0.08), fs::phong(door_p));
    edoor->position.set(0.76, 0.67, 1.31);
    out.scene->add(edoor);
    auto estep = fs::make<fs::Mesh>(fs::boxGeometry(1.36, 0.28, 0.62), fs::phong(pl_p));
    estep->position.set(0.76, 0.14, 1.66);
    estep->castShadow = true;
    estep->receiveShadow = true;
    out.scene->add(estep);
    auto canopy = fs::make<fs::Mesh>(fs::boxGeometry(1.48, 0.10, 0.78), fs::phong(sw_p));
    canopy->position.set(0.76, 1.12, 1.68);
    canopy->castShadow = true;
    canopy->receiveShadow = true;
    out.scene->add(canopy);
    for (double cx : {0.16, 1.36}) {
      auto pillar = fs::make<fs::Mesh>(fs::boxGeometry(0.06, 0.96, 0.06), vent_mat);
      pillar->position.set(cx, 0.64, 1.98);
      out.scene->add(pillar);
    }
    // Courtyard wooden bench beside entrance
    fs::MaterialParams bench_p{};
    bench_p.color = fs::Color(0x7c5334u);
    bench_p.map = proceduralTimberGrainTexture();
    auto bench = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.06, 0.22), fs::phong(bench_p));
    bench->position.set(2.15, 0.22, 2.38);
    bench->castShadow = true;
    out.scene->add(bench);

    // Rooftop Metallic TV / Radio Antenna Mast mounted atop Elevator Machine Room Penthouse!
    fs::MaterialParams mast_p{};
    mast_p.color = fs::Color(0x475569u);
    mast_p.shininess = 90.0;
    auto mast_mat = fs::phong(mast_p);
    auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.032, 1.35, 8), mast_mat);
    pole->position.set(0.76, 9.85, -0.18);
    out.scene->add(pole);
    for (double ay : {10.12, 10.36}) {
      auto cross = fs::make<fs::Mesh>(fs::boxGeometry(0.68, 0.022, 0.022), mast_mat);
      cross->position.set(0.76, ay, -0.18);
      out.scene->add(cross);
    }

    // Botanical Alpha-Cutout Leafy Courtyard Trees (Birch / Poplar) + 2 Metallic Parked Cars + Streetlamp!
    fs::MaterialParams trk_p{};
    trk_p.color = fs::Color(0x6e5e4fu);
    trk_p.map = proceduralTimberGrainTexture();
    auto trk_mat = fs::phong(trk_p);
    fs::MaterialParams leaf_p{};
    leaf_p.color = fs::Color(0xffffffu);
    leaf_p.map = proceduralTreeFoliageCardTexture();
    leaf_p.alphaTest = 0.45;
    leaf_p.side = fs::Side::Double;
    leaf_p.shininess = 8.0;
    auto leaf_card_mat = fs::phong(leaf_p);

    out.scene->add(buildAlphaCardTreeGroup(5.7, 3.1, 1.05, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup(-6.4, 4.2, 1.15, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup(7.2, -3.5, 1.25, trk_mat, leaf_card_mat));
    out.scene->add(buildAlphaCardTreeGroup(-8.2, -4.0, 1.10, trk_mat, leaf_card_mat));

    // 2 Parked Metallic Courtyard Cars beside the right curb (anchoring true 28-meter 9-story architectural scale!)
    out.scene->add(buildParkedCourtyardCarGroup(3.6, 3.85, 1.57, 0x26415eu));  // Dark-navy sedan
    out.scene->add(buildParkedCourtyardCarGroup(1.8, 3.85, 1.54, 0xbec7d2u));  // Silver hatchback

    // Courtyard concrete streetlamp pole + lantern hood
    auto lpole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.045, 0.072, 2.75, 8), fs::phong(pl_p));
    lpole->position.set(4.55, 1.38, 3.15);
    lpole->castShadow = true;
    out.scene->add(lpole);
    auto larm = fs::make<fs::Mesh>(fs::boxGeometry(0.55, 0.04, 0.04), mast_mat);
    larm->position.set(4.28, 2.72, 3.15);
    larm->rotation.z = -0.18;
    out.scene->add(larm);

    // 10 Distant Neighboring Soviet Microdistrict 5-Story & 9-Story Panel Apartment Blocks (now 100% visible in fog!)
    fs::MaterialParams bg_p{};
    bg_p.color = fs::Color(0xc2ccd8u);
    bg_p.map = proceduralDistantBlockFacadeTexture();
    bg_p.shininess = 6.0;
    auto bg_mat = fs::phong(bg_p);
    const double sky_blk[10][6] = {
        {-24.0, 4.4, -14.0, 8.2, 8.8, 3.2},
        {-15.5, 4.6, -21.0, 7.6, 9.2, 3.2},
        { -6.5, 5.2, -25.0, 8.0, 10.4, 3.2},
        {  4.5, 4.4, -24.0, 7.4, 8.8, 3.2},
        { 14.5, 3.2, -19.5, 7.2, 6.4, 3.2},
        { 22.5, 4.8, -12.5, 7.6, 9.6, 3.2},
        {-22.0, 3.0,   1.5, 3.4, 6.0, 8.4},
        { 21.0, 3.4,   2.0, 3.4, 6.8, 8.6},
        {-12.0, 5.8, -34.0, 9.0, 11.6, 3.4},
        {  9.0, 5.5, -35.0, 8.8, 11.0, 3.4},
    };
    for (int bi = 0; bi < 10; ++bi) {
      auto sb = fs::make<fs::Mesh>(fs::boxGeometry(sky_blk[bi][3], sky_blk[bi][4], sky_blk[bi][5]), bg_mat);
      sb->position.set(sky_blk[bi][0], sky_blk[bi][1], sky_blk[bi][2]);
      out.scene->add(sb);
    }
  } else {
    // Structural Testing Yard Concrete Pad + Architectural Foundation Plinth strictly at y = 0.000
    fs::MaterialParams gp{};
    gp.color = fs::Color(0xa6aeb8u);
    gp.map = proceduralConcreteMasonryTexture();
    gp.shininess = 14.0;
    auto pad = fs::make<fs::Mesh>(fs::boxGeometry(18.0, 0.08, 18.0), fs::phong(gp));
    pad->position.set(0.0, -0.04, 0.0);
    pad->receiveShadow = true;
    out.scene->add(pad);
    addEngineeringFloorGrid(*out.scene, 0.0, 0.002, 0.0, 6.5, 13);

    fs::MaterialParams cp{};
    cp.color = fs::Color(0x7c8590u);
    cp.map = proceduralConcreteMasonryTexture();
    auto curb = fs::make<fs::Mesh>(fs::boxGeometry(4.2, 0.04, 2.6), fs::phong(cp));
    curb->position.set(0.0, -0.015, 0.0);
    curb->receiveShadow = true;
    out.scene->add(curb);
  }

  // 2. Per-Block 3D Structure Meshes (1-to-1 with sim.blocks() for interactive PE Raycaster click-to-knockout!)
  out.structure_group = fs::make<fs::Group>();
  auto conc_tex = proceduralConcreteMasonryTexture();
  auto rebar_conc_tex = proceduralRebarConcreteTexture();
  auto brick_tex = proceduralRedClayBrickTexture();
  auto wood_tex = proceduralTimberGrainTexture();
  auto panel_tex = proceduralPrecastPanelTexture();
  auto gdr_tex = proceduralGdrPlattenbauTexture();
  auto room_tex = is_wbs70 ? proceduralGdrInteriorRoomTexture() : proceduralInteriorRoomWallTexture();
  // Shared Per-Pixel Architectural PBR Micro-Relief & Crevice AO ShaderPatches (1 compiled GPU program!)
  if (is_urban_panel) {
    out.concrete_intact_pbr_patch = createArchitecturalPbrPatch(0.68, 0.84, 0.50, 0.12, 0.0);
    out.concrete_cracked_pbr_patch = createArchitecturalPbrPatch(0.86, 0.88, 0.58, 0.08, 0.92);
  }
  auto interior_pbr_patch = is_urban_panel ? createArchitecturalPbrPatch(0.28, 0.90, 0.42, 0.04, 0.16)
                                           : fs::ShaderPatchPtr{};
  // Real 1:1 metric 3D punched-opening WBS 70/11 precast concrete panels (shared GPU VBOs!)
  auto wbs_punched_apt_geo = is_wbs70 ? buildPunchedWbs70FacadePanelGeometry(3.56, 2.76, 0.28, 2.08, 1.38, 0.91, true)
                                      : std::shared_ptr<fs::BufferGeometry>{};
  auto wbs_punched_stw_geo = is_wbs70 ? buildPunchedWbs70FacadePanelGeometry(3.56, 2.76, 0.28, 1.28, 2.24, 0.26, false)
                                      : std::shared_ptr<fs::BufferGeometry>{};
  auto wbs_loggia_geo = is_wbs70 ? buildRealWbs70LoggiaPanelGeometry(3.56, 2.76, 1.38)
                                 : std::shared_ptr<fs::BufferGeometry>{};
  auto wbs_gable_geo = is_wbs70 ? buildWbs70GableWallGeometry(0.22, 2.62, 10.44)
                                : std::shared_ptr<fs::BufferGeometry>{};
  auto p9_balcony_geo = is_panel_9f ? buildPrecastBalconyGeometry(1.36, 0.44, 0.56)
                                    : std::shared_ptr<fs::BufferGeometry>{};

  const auto& blks = sim.blocks();
  out.block_meshes.reserve(blks.size());
  for (const auto& b : blks) {
    const bool is_red_brick =
        (cfg.preset == CollapseStructurePreset::BrickMasonryApartment4F && !b.is_slab) ||
        (cfg.preset == CollapseStructurePreset::CantileverBalconySlab && !b.is_slab);
    fs::MaterialParams mp{};
    if (is_urban_panel) {
      if (b.role == StructuralBlockRole::InteriorWall) {
        mp.map = room_tex;
        mp.color = fs::Color(b.tint_hex != 0 ? b.tint_hex : 0xdcd5c8u);
        mp.shininess = 14.0;
      } else if (b.role == StructuralBlockRole::FloorSlab) {
        mp.map = rebar_conc_tex;
        mp.color = fs::Color(0xbac3ceu);
        mp.shininess = 22.0;
      } else {
        mp.map = is_wbs70 ? gdr_tex : panel_tex;
        mp.color = fs::Color(b.tint_hex != 0 ? b.tint_hex : 0xded9cfu);
        mp.shininess = 24.0;
      }
    } else if (b.is_timber) {
      mp.map = wood_tex;
      mp.color = fs::Color(b.is_slab ? 0xe5eef8u : 0xc68e52u);  // Snow-dusted roof vs warm pine logs!
      mp.shininess = 22.0;
    } else if (is_red_brick) {
      mp.map = brick_tex;
      mp.color = fs::Color(0xdcd8d4u);
      mp.shininess = 18.0;
    } else {
      mp.map = b.is_slab ? rebar_conc_tex : conc_tex;
      mp.color = fs::Color(b.is_slab ? 0xc2cbd6u : 0xa3adbau);
      mp.shininess = 30.0;
    }
    std::shared_ptr<fs::BufferGeometry> geo;
    if (is_wbs70 && b.role == StructuralBlockRole::Balcony && wbs_loggia_geo) {
      geo = wbs_loggia_geo;
    } else if (is_wbs70 && b.role == StructuralBlockRole::LoadWall && wbs_gable_geo) {
      geo = wbs_gable_geo;
    } else if (is_wbs70 && b.role == StructuralBlockRole::FacadePanel && b.z0 > 2.0 && b.sy > 2.0) {
      const bool is_stw = (b.bay_idx == 1 || b.bay_idx == 4 || b.bay_idx == 7 || b.bay_idx == 10);
      geo = is_stw ? wbs_punched_stw_geo : wbs_punched_apt_geo;
    } else if (is_panel_9f && b.role == StructuralBlockRole::Balcony && p9_balcony_geo) {
      geo = p9_balcony_geo;
    } else {
      geo = fs::boxGeometry(b.sx, b.sy, b.sz);
    }
    auto bmat = fs::phong(mp);
    if (is_urban_panel) {
      bmat->patch = (b.role == StructuralBlockRole::InteriorWall) ? interior_pbr_patch : out.concrete_intact_pbr_patch;
    }
    auto m = fs::make<fs::Mesh>(std::move(geo), bmat);
    m->castShadow = true;
    m->receiveShadow = true;
    out.structure_group->add(m);
    out.block_meshes.push_back(std::move(m));
  }
  out.scene->add(out.structure_group);

  // 2b. Architectural Multi-Pane Facade Windows (128 Deeply Recessed 1-Draw-Call Glazing Units Inside Punched Panels!)
  {
    if (is_wbs70) {
      // Crisp 1-draw-call glazing units with baked white 3-pane WBS 70 PVC mullions + real physical sky Fresnel PBR!
      auto win_pbr_patch = createArchitecturalPbrPatch(0.0, 0.08, 0.22, 0.78, 0.0);
      fs::MaterialParams wd_p{};
      wd_p.color = fs::Color(0xffffffu);
      wd_p.map = proceduralWindowSkyReflectionTexture(false, false);
      wd_p.specular = fs::Color(0xffffffu);
      wd_p.shininess = 240.0;
      auto win_dark_mat = fs::phong(wd_p);
      win_dark_mat->patch = win_pbr_patch;

      fs::MaterialParams wl_p{};
      wl_p.color = fs::Color(0xffffffu);
      wl_p.map = proceduralWindowSkyReflectionTexture(true, false);
      wl_p.emissive = fs::Color(0xf59e0bu);
      wl_p.emissiveIntensity = 0.22;  // Realistic subtle daytime lamp glow (not flat neon yellow!)
      wl_p.specular = fs::Color(0xffffffu);
      wl_p.shininess = 220.0;
      auto win_lit_mat = fs::phong(wl_p);
      win_lit_mat->patch = win_pbr_patch;

      fs::MaterialParams gb_p{};
      gb_p.color = fs::Color(0xffffffu);
      gb_p.map = proceduralWindowSkyReflectionTexture(false, true);
      gb_p.specular = fs::Color(0xe2f1ffu);
      gb_p.shininess = 180.0;
      auto win_gb_mat = fs::phong(gb_p);
      win_gb_mat->patch = createArchitecturalPbrPatch(0.35, 0.24, 0.25, 0.45, 0.0);

      auto apt_pane_geo = fs::boxGeometry(2.08, 1.38, 0.05);
      auto stw_pane_geo = fs::boxGeometry(1.28, 2.24, 0.05);

      for (const auto& w : sim.windows()) {
        auto pmat = w.is_stairwell ? win_gb_mat : (w.is_lit ? win_lit_mat : win_dark_mat);
        auto pane = fs::make<fs::Mesh>(w.is_stairwell ? stw_pane_geo : apt_pane_geo, pmat);
        pane->position.set(w.x, w.y, w.z);
        out.scene->add(pane);
        out.window_pane_meshes.push_back(std::move(pane));
      }
    } else {
      fs::MaterialParams win_p{};
      win_p.color = fs::Color(is_panel_9f ? 0x4b7da0u : 0x9bd6f0u);
      win_p.specular = fs::Color(0xffffffu);
      win_p.emissive = fs::Color(0x162e48u);
      win_p.emissiveIntensity = is_panel_9f ? 0.14 : 0.18;
      win_p.shininess = 240.0;
      win_p.transparent = true;
      win_p.opacity = is_panel_9f ? 0.34 : 0.52;
      win_p.depthWrite = false;
      win_p.side = fs::Side::Double;
      auto win_mat = fs::phong(win_p);

      fs::MaterialParams stw_p = win_p;
      stw_p.color = fs::Color(0x88a8bau);
      stw_p.opacity = 0.52;
      auto stairwell_mat = fs::phong(stw_p);

      fs::MaterialParams fr_p{};
      fr_p.color = fs::Color(is_panel_9f ? 0xeef1f4u : 0x28313cu);
      fr_p.shininess = 48.0;
      auto frame_mat = fs::phong(fr_p);

      fs::MaterialParams dark_bk_p{};
      dark_bk_p.color = fs::Color(0x101822u);
      dark_bk_p.shininess = 4.0;
      auto dark_bk_mat = fs::phong(dark_bk_p);

      fs::MaterialParams lit_bk_p{};
      lit_bk_p.color = fs::Color(0xffdfa0u);
      lit_bk_p.emissive = fs::Color(0xf59e0bu);
      lit_bk_p.emissiveIntensity = 0.78;
      lit_bk_p.shininess = 8.0;
      auto lit_bk_mat = fs::phong(lit_bk_p);

      fs::MaterialParams stair_bk_p{};
      stair_bk_p.color = fs::Color(0x52606eu);
      auto stair_bk_mat = fs::phong(stair_bk_p);

      for (const auto& w : sim.windows()) {
        if (is_panel_9f) {
          auto bmat = w.is_lit ? lit_bk_mat : (w.is_stairwell ? stair_bk_mat : dark_bk_mat);
          auto bk = fs::make<fs::Mesh>(fs::boxGeometry(w.sx * 0.96, w.sy * 0.94, 0.016), bmat);
          bk->position.set(w.x, w.y, w.z - 0.032);
          out.scene->add(bk);
          out.window_backing_meshes.push_back(std::move(bk));
        }
        auto pane = fs::make<fs::Mesh>(fs::boxGeometry(w.sx, w.sy, w.sz), w.is_stairwell ? stairwell_mat : win_mat);
        pane->position.set(w.x, w.y, w.z);
        out.scene->add(pane);
        out.window_pane_meshes.push_back(std::move(pane));

        auto sash = fs::make<fs::Group>();
        sash->position.set(w.x, w.y, w.z + 0.008);
        auto smesh = fs::make<fs::Mesh>(buildMergedWindowSashGeometry(w.sx, w.sy, w.is_stairwell), frame_mat);
        sash->add(smesh);
        out.scene->add(sash);
        out.window_frame_groups.push_back(std::move(sash));
      }
    }

    // Pool of 168 Sparkling 6-DOF Shattered Facade Glass Dagger Shards (shared geometry!)
    auto shard_geo = fs::boxGeometry(1.0, 1.0, 1.0);
    fs::MaterialParams sh_p{};
    sh_p.color = fs::Color(0xc8f0fcu);
    sh_p.specular = fs::Color(0xffffffu);
    sh_p.emissive = fs::Color(0x38bdf8u);
    sh_p.emissiveIntensity = 0.25;
    sh_p.shininess = 195.0;
    sh_p.transparent = true;
    sh_p.opacity = 0.80;
    sh_p.flatShading = true;
    auto shard_mat = fs::phong(sh_p);
    for (int i = 0; i < 168; ++i) {
      auto sm = fs::make<fs::Mesh>(shard_geo, shard_mat);
      sm->visible = false;
      out.scene->add(sm);
      out.glass_shard_meshes.push_back(std::move(sm));
    }
  }

  // 3. Pool of 152 6-DOF Fractured Concrete & Brick Rubble Chunks Forming Conical Collapse Debris Piles!
  auto shared_rubble_geo = fs::boxGeometry(1.0, 1.0, 1.0);
  for (int i = 0; i < 152; ++i) {
    fs::MaterialParams rm{};
    rm.color = fs::Color(0x88919cu);
    rm.flatShading = true;
    rm.shininess = 18.0;
    auto rmat = fs::phong(rm);
    if (is_urban_panel) rmat->patch = out.concrete_cracked_pbr_patch;
    auto m = fs::make<fs::Mesh>(shared_rubble_geo, rmat);
    m->visible = false;
    out.scene->add(m);
    out.rubble_meshes.push_back(std::move(m));
  }

  // 3a. Pool of 192 Jagged Polygonal Fractured Concrete Slab Pieces (with protruding bent rebar wires!)
  if (is_urban_panel) {
    std::array<std::shared_ptr<fs::BufferGeometry>, 4> jagged_geos = {
        buildJaggedConcreteFractureGeometry(0),
        buildJaggedConcreteFractureGeometry(1),
        buildJaggedConcreteFractureGeometry(2),
        buildJaggedConcreteFractureGeometry(3),
    };
    const int n_frac_pool = is_wbs70 ? 192 : 96;
    out.fractured_piece_meshes.reserve(static_cast<std::size_t>(n_frac_pool));
    for (int i = 0; i < n_frac_pool; ++i) {
      fs::MaterialParams fm{};
      fm.color = fs::Color(0xbab5acu);
      fm.map = is_wbs70 ? gdr_tex : panel_tex;
      fm.shininess = 16.0;
      auto fmat = fs::phong(fm);
      fmat->patch = out.concrete_cracked_pbr_patch;
      auto m = fs::make<fs::Mesh>(jagged_geos[static_cast<std::size_t>(i % 4)], fmat);
      m->castShadow = true;
      m->receiveShadow = true;
      m->visible = false;
      out.scene->add(m);
      out.fractured_piece_meshes.push_back(std::move(m));
    }

    // Persistent Flush Ground Demolition Fallout, Concrete Dust Apron, Blast Scorch & Cracked Asphalt Decals!
    fs::MaterialParams dec_p{};
    dec_p.color = fs::Color(0xffffffu);
    dec_p.map = proceduralDemolitionFalloutDecalTexture();
    dec_p.transparent = true;
    dec_p.opacity = 0.0;
    dec_p.depthWrite = false;
    dec_p.polygonOffset = true;
    dec_p.polygonOffsetFactor = -2.0;
    dec_p.polygonOffsetUnits = -2.0;
    dec_p.shininess = 6.0;
    if (is_wbs70) {
      // Flush promenade concrete fallout decal (y = 0.172) + flush asphalt boulevard dust/crack decal (y = 0.025)!
      auto d_sw = fs::make<fs::Mesh>(fs::planeGeometry(34.0, 9.6), fs::phong(dec_p));
      d_sw->rotation.x = -1.5707963267948966;
      d_sw->position.set(0.0, 0.172, 6.1);
      d_sw->receiveShadow = true;
      d_sw->visible = false;
      out.scene->add(d_sw);
      out.ground_fallout_decals.push_back(std::move(d_sw));

      auto d_rd = fs::make<fs::Mesh>(fs::planeGeometry(36.0, 9.2), fs::phong(dec_p));
      d_rd->rotation.x = -1.5707963267948966;
      d_rd->position.set(0.0, 0.026, 15.2);
      d_rd->receiveShadow = true;
      d_rd->visible = false;
      out.scene->add(d_rd);
      out.ground_fallout_decals.push_back(std::move(d_rd));
    } else {
      auto d_p9 = fs::make<fs::Mesh>(fs::planeGeometry(7.2, 5.8), fs::phong(dec_p));
      d_p9->rotation.x = -1.5707963267948966;
      d_p9->position.set(-1.9, 0.072, 1.4);
      d_p9->receiveShadow = true;
      d_p9->visible = false;
      out.scene->add(d_p9);
      out.ground_fallout_decals.push_back(std::move(d_p9));
    }

    // Persistent Lower-Flank Blast Soot & Dust-Wash Decals on Surviving WBS 70/11 Entrance 1 & 4 Cut Walls!
    if (is_wbs70) {
      fs::MaterialParams sc_p{};
      sc_p.color = fs::Color(0xffffffu);
      sc_p.map = proceduralScorchSootDecalTexture();
      sc_p.transparent = true;
      sc_p.opacity = 0.0;
      sc_p.depthWrite = false;
      sc_p.side = fs::Side::Double;
      sc_p.polygonOffset = true;
      sc_p.polygonOffsetFactor = -2.0;
      sc_p.polygonOffsetUnits = -2.0;
      auto sc_geo = fs::planeGeometry(9.6, 8.8);
      for (double sx_pos : {-10.66, 10.66}) {
        auto sm = fs::make<fs::Mesh>(sc_geo, fs::phong(sc_p));
        sm->rotation.y = (sx_pos < 0.0) ? 1.5707963267948966 : -1.5707963267948966;
        sm->position.set(sx_pos, 5.4, 0.4);
        sm->visible = false;
        out.scene->add(sm);
        out.flank_scorch_decals.push_back(std::move(sm));
      }
    }
  }

  // 3b. Localized Gas-Blast / Demolition Flash Sphere (1:1 metric blast radius on WBS 70/11!)
  {
    fs::MaterialParams bp{};
    bp.color = fs::Color(0xfffbebu);
    bp.emissive = fs::Color(0xf97316u);
    bp.emissiveIntensity = 3.2;
    bp.transparent = true;
    bp.opacity = 0.0;
    bp.depthWrite = false;
    out.blast_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(is_wbs70 ? 4.2 : 1.05, 14, 10), fs::phong(bp));
    out.blast_flash_mesh->visible = false;
    out.scene->add(out.blast_flash_mesh);
  }

  // 4. Live Plastically Bending & Snapped 3-Bar B500B Steel Rebar Cage Bundles sticking out of broken concrete!
  {
    auto rgeo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams rp{};
    rp.vertexColors = true;
    rp.side = fs::Side::Double;
    rp.specular = fs::Color(0xe2e8f0u);
    rp.shininess = 155.0;
    out.rebar_mesh = fs::make<fs::Mesh>(rgeo, fs::phong(rp));
    out.rebar_mesh->castShadow = true;
    out.scene->add(out.rebar_mesh);
  }

  // 5. Dense Billowing fBM Base-Surge Concrete & Masonry Dust Cloud (scaled heroically for 1:1 metric 11-story demolition!)
  {
    auto dgeo = fs::make<fs::BufferGeometry>();
    out.dust_cloud = fs::make<fs::Points>(
        dgeo, createVolumetricPlumeMaterial(is_wbs70 ? 148.0 : (is_panel_9f ? 88.0 : 54.0), false, "rebar10_dust_plume"));
    out.dust_cloud->visible = false;
    out.scene->add(out.dust_cloud);
  }

  syncStructuralCollapseRebarPEScene(out, sim);
  return out;
}

void syncStructuralCollapseRebarPEScene(StructuralCollapseRebarPeScene& pe_scene, const StructuralCollapseRebar3DSolver& sim) {
  const auto& blks = sim.blocks();
  const auto& cfg = sim.config();
  const std::size_t n = std::min(blks.size(), pe_scene.block_meshes.size());

  for (std::size_t i = 0; i < n; ++i) {
    const auto& b = blks[i];
    auto& m = pe_scene.block_meshes[i];
    if (!m) continue;
    if (b.knocked_out || b.shattered_on_impact) {
      m->visible = false;
      continue;
    }
    m->visible = true;
    m->position.set(b.x, b.y, b.z);
    m->rotation.set(b.rx, b.ry, b.rz);
    if (m->material) {
      std::uint32_t col = 0xa3adbau;
      const bool is_urban_p = (cfg.preset == CollapseStructurePreset::PanelHighrise9F ||
                               cfg.preset == CollapseStructurePreset::PlattenbauWbs70);
      const bool is_red_brick =
          (cfg.preset == CollapseStructurePreset::BrickMasonryApartment4F && !b.is_slab) ||
          (cfg.preset == CollapseStructurePreset::CantileverBalconySlab && !b.is_slab);
      if (is_urban_p) {
        const std::uint32_t base_col = (b.tint_hex != 0) ? b.tint_hex : 0xe2ddd4u;
        if (b.collapsed) {
          // Keep warm sunlit fractured concrete contrast & switch to live cracked-concrete PBR relief!
          col = (b.role == StructuralBlockRole::InteriorWall) ? 0xc2b9acu : 0xbab5acu;
          if (b.role != StructuralBlockRole::InteriorWall && pe_scene.concrete_cracked_pbr_patch) {
            m->material->patch = pe_scene.concrete_cracked_pbr_patch;
          }
        } else if (b.pending_collapse) {
          col = 0xe8ba62u;  // Subtle warm stress crack flash right before joint shear
          if (b.role != StructuralBlockRole::InteriorWall && pe_scene.concrete_cracked_pbr_patch) {
            m->material->patch = pe_scene.concrete_cracked_pbr_patch;
          }
        } else {
          col = base_col;
          if (b.role != StructuralBlockRole::InteriorWall && pe_scene.concrete_intact_pbr_patch) {
            m->material->patch = pe_scene.concrete_intact_pbr_patch;
          }
        }
      } else if (b.is_timber) {
        if (b.is_slab) col = b.collapsed ? 0xc2ccd6u : 0xe5eef8u;  // Snow-covered roof rafters
        else col = b.collapsed ? 0x8a5b2eu : (b.safety_factor < 1.35 ? 0xd97706u : 0xc89254u);
      } else if (is_red_brick) {
        // Tint lightly so brick-and-mortar texture remains razor-sharp while showing live SF overload!
        col = b.collapsed ? 0xa38e86u : (b.safety_factor < 1.25 ? 0xf87171u : (b.safety_factor < 1.85 ? 0xfb923cu : 0xe2dcd8u));
      } else {
        // Architectural C30/37 concrete tinted cleanly by live Safety Factor (SF) load path!
        if (b.collapsed) {
          col = 0x7d8590u;
        } else if (b.safety_factor < 1.25) {
          col = 0xf87171u;  // Imminent crushing alert
        } else if (b.safety_factor < 1.80) {
          col = 0xfbbf24u;  // Redistributed overload warning
        } else {
          col = b.is_slab ? 0xc4cdd8u : 0xa3adbau;
        }
      }
      m->material->color = fs::Color(col);
    }
  }

  // Sync Intact vs Shattered Facade Windows (with interior room backings!) + 144 Sparkling Flying 6-DOF Glass Shards!
  const auto& wins = sim.windows();
  const std::size_t nw = std::min(wins.size(), pe_scene.window_pane_meshes.size());
  for (std::size_t i = 0; i < nw; ++i) {
    const bool intact = !wins[i].shattered;
    if (pe_scene.window_pane_meshes[i]) pe_scene.window_pane_meshes[i]->visible = intact;
    if (i < pe_scene.window_backing_meshes.size() && pe_scene.window_backing_meshes[i]) {
      pe_scene.window_backing_meshes[i]->visible = intact;
    }
    if (i < pe_scene.window_frame_groups.size() && pe_scene.window_frame_groups[i]) {
      pe_scene.window_frame_groups[i]->visible = intact;
    }
  }
  // Sync Localized Blast Flash Sphere (brief dramatic blowout flash at t = 0.45..0.75 s!)
  if (pe_scene.blast_flash_mesh && pe_scene.blast_flash_mesh->material) {
    const auto& sum = sim.summary();
    if (sum.blast_flash_01 > 0.04) {
      pe_scene.blast_flash_mesh->visible = true;
      const double sc = 0.65 + 1.55 * sum.blast_flash_01;
      pe_scene.blast_flash_mesh->position.set(sum.blast_x, sum.blast_y, sum.blast_z);
      pe_scene.blast_flash_mesh->scale.set(sc, sc, sc);
      pe_scene.blast_flash_mesh->material->opacity = std::clamp(sum.blast_flash_01 * 0.92, 0.0, 0.92);
    } else {
      pe_scene.blast_flash_mesh->visible = false;
    }
  }
  std::size_t gidx = 0;
  for (const auto& sh : sim.glassShards()) {
    if (!sh.active || gidx >= pe_scene.glass_shard_meshes.size()) continue;
    auto& gm = pe_scene.glass_shard_meshes[gidx++];
    if (gm) {
      gm->visible = true;
      gm->position.set(sh.x, sh.y, sh.z);
      gm->rotation.set(sh.rx, sh.ry, sh.rz);
      gm->scale.set(sh.sx, sh.sy, sh.sz);
    }
  }
  for (; gidx < pe_scene.glass_shard_meshes.size(); ++gidx) {
    if (pe_scene.glass_shard_meshes[gidx]) pe_scene.glass_shard_meshes[gidx]->visible = false;
  }

  // Sync 6-DOF Fractured Concrete/Brick Rubble Chunks
  std::size_t ridx = 0;
  for (const auto& c : sim.rubble()) {
    if (!c.active || ridx >= pe_scene.rubble_meshes.size()) continue;
    auto& rm = pe_scene.rubble_meshes[ridx++];
    if (rm) {
      rm->visible = true;
      rm->position.set(c.x, c.y, c.z);
      rm->rotation.set(c.rx, c.ry, c.rz);
      rm->scale.set(c.sx, c.sy, c.sz);
      if (rm->material) rm->material->color = fs::Color(c.color_hex);
    }
  }
  for (; ridx < pe_scene.rubble_meshes.size(); ++ridx) {
    if (pe_scene.rubble_meshes[ridx]) pe_scene.rubble_meshes[ridx]->visible = false;
  }

  // Sync Secondary Jagged Polygonal Fractured Concrete Slab Pieces (with protruding bent rebar wires!)
  std::size_t fidx = 0;
  for (const auto& fp : sim.fracturedPieces()) {
    if (!fp.active || fidx >= pe_scene.fractured_piece_meshes.size()) continue;
    auto& fm = pe_scene.fractured_piece_meshes[fidx++];
    if (fm) {
      fm->visible = true;
      fm->position.set(fp.x, fp.y, fp.z);
      fm->rotation.set(fp.rx, fp.ry, fp.rz);
      fm->scale.set(fp.sx, fp.sy, fp.sz);
      if (fm->material) fm->material->color = fs::Color(fp.color_hex);
    }
  }
  for (; fidx < pe_scene.fractured_piece_meshes.size(); ++fidx) {
    if (pe_scene.fractured_piece_meshes[fidx]) pe_scene.fractured_piece_meshes[fidx]->visible = false;
  }

  // Sync Persistent Ground Demolition Fallout, Blast Scorch & Cracked-Sidewalk Decals!
  {
    const auto& sum = sim.summary();
    const double dmg_prog = std::clamp(sum.collapsed_fraction_01 * 2.8, 0.0, 1.0);
    for (auto& dm : pe_scene.ground_fallout_decals) {
      if (!dm || !dm->material) continue;
      if (dmg_prog > 0.02) {
        dm->visible = true;
        const double dsc = 0.56 + 0.48 * dmg_prog;
        dm->scale.set(dsc, dsc, 1.0);
        dm->material->opacity = std::clamp(0.18 + 0.70 * dmg_prog, 0.0, 0.86);
      } else {
        dm->visible = false;
      }
    }
    for (auto& sm : pe_scene.flank_scorch_decals) {
      if (!sm || !sm->material) continue;
      if (dmg_prog > 0.08) {
        sm->visible = true;
        sm->material->opacity = std::clamp(0.68 * dmg_prog, 0.0, 0.68);
      } else {
        sm->visible = false;
      }
    }
  }

  // Sync Exposed Bent 3-Bar B500B Steel Rebar Cage Mesh
  const auto rmesh = sim.buildExposedRebarMesh();
  if (pe_scene.rebar_mesh && pe_scene.rebar_mesh->geometry) {
    if (!rmesh.positions.empty() && !rmesh.indices.empty()) {
      uploadTubeShellGeometry(*pe_scene.rebar_mesh->geometry, rmesh);
      pe_scene.rebar_mesh->visible = true;
    } else {
      pe_scene.rebar_mesh->visible = false;
    }
  }

  // Sync Dense Multi-Tone Sunlit Pyroclastic Concrete & Masonry Dust Plume!
  if (pe_scene.dust_cloud && pe_scene.dust_cloud->geometry) {
    std::vector<float> dp, dc;
    const bool is_wbs70_d = (cfg.preset == CollapseStructurePreset::PlattenbauWbs70);
    const bool is_urban_p = (cfg.preset == CollapseStructurePreset::PanelHighrise9F || is_wbs70_d);
    const double d_inv_sc = is_wbs70_d ? (1.0 / 2.8) : 1.0;
    const double max_age = is_urban_p ? 9.0 : 6.0;
    const auto& sum = sim.summary();
    for (const auto& d : sim.dust()) {
      if (!d.active) continue;
      dp.push_back(static_cast<float>(d.x));
      dp.push_back(static_cast<float>(d.y));
      dp.push_back(static_cast<float>(d.z));
      const float fade = static_cast<float>(std::clamp(1.0 - d.age_s / max_age, 0.34, 0.96));
      if (is_urban_p) {
        // Directional sunlit top & outer billow scattering vs shadowed dense concrete core + brief blast amber glow!
        const float sun_lit = static_cast<float>(std::clamp(
            0.56 + (0.065 * d.y + 0.055 * d.z - 0.03 * d.x) * d_inv_sc, 0.50, 0.98));
        const float blast_g = static_cast<float>(
            sum.blast_flash_01 * std::exp(-0.35 * d_inv_sc * std::hypot(d.x - sum.blast_x, d.y - sum.blast_y)));
        dc.push_back(std::min(1.0f, (0.90f * sun_lit + 0.35f * blast_g) * fade));
        dc.push_back(std::min(1.0f, (0.86f * sun_lit + 0.16f * blast_g) * fade));
        dc.push_back(std::min(1.0f, (0.80f * sun_lit) * fade));
      } else {
        dc.push_back(0.84f * fade);
        dc.push_back(0.81f * fade);
        dc.push_back(0.76f * fade);
      }
    }
    if (!dp.empty()) {
      pe_scene.dust_cloud->geometry->setAttribute("position", fs::attr(std::move(dp), 3));
      pe_scene.dust_cloud->geometry->setAttribute("color", fs::attr(std::move(dc), 3));
      pe_scene.dust_cloud->geometry->computeBoundingSphere();
      pe_scene.dust_cloud->visible = true;
    } else {
      pe_scene.dust_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 93: DriveSim High+ Trees (Poly Haven CC0 GLBs) vs Supersonic Blast Wave
// ============================================================================
namespace {

struct DriveSimTreePartProto {
  fs::GeometryPtr full_geo;
  fs::GeometryPtr mid_geo;
  fs::MaterialPtr base_mat;
  bool is_foliage = false;
  bool is_branch = false;
};

struct DriveSimTreeSpeciesProto {
  bool loaded = false;
  double min_y = 0.0;
  double max_y = 5.0;
  double cx = 0.0;
  double cz = 0.0;
  std::vector<DriveSimTreePartProto> parts;
};

std::array<DriveSimTreeSpeciesProto, 3>& driveSimTreeCache() {
  static std::array<DriveSimTreeSpeciesProto, 3> cache{};
  return cache;
}

// DriveSim treemodels.cpp spherical canopy normal smoothing (65% outward radial + 0.35 upward)
fs::GeometryPtr blendDriveSimCrownNormals(const fs::BufferGeometry& src, const fs::Vector3& crown_center) {
  auto g = src.clone();
  const auto pos = g->getAttribute("position");
  if (!pos || pos->count() == 0) return g;
  if (!g->getAttribute("normal")) g->computeVertexNormals();
  const auto nor = g->getAttribute("normal");
  if (!nor || nor->count() != pos->count()) return g;

  std::vector<float> blended(pos->count() * 3u);
  for (std::size_t i = 0; i < pos->count(); ++i) {
    double rx = pos->getX(i) - crown_center.x;
    double ry = pos->getY(i) - crown_center.y;
    double rz = pos->getZ(i) - crown_center.z;
    const double rl = std::max(1.0e-5, std::sqrt(rx * rx + ry * ry + rz * rz));
    rx /= rl; ry = ry / rl + 0.35; rz /= rl;
    const double rl2 = std::max(1.0e-5, std::sqrt(rx * rx + ry * ry + rz * rz));
    rx /= rl2; ry /= rl2; rz /= rl2;

    double nx = nor->getX(i), ny = nor->getY(i), nz = nor->getZ(i);
    const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nl > 1.0e-5) { nx /= nl; ny /= nl; nz /= nl; }
    else { nx = rx; ny = ry; nz = rz; }

    nx = nx * 0.35 + rx * 0.65;
    ny = ny * 0.35 + ry * 0.65;
    nz = nz * 0.35 + rz * 0.65;
    const double ol = std::max(1.0e-5, std::sqrt(nx * nx + ny * ny + nz * nz));
    blended[i * 3u + 0u] = static_cast<float>(nx / ol);
    blended[i * 3u + 1u] = static_cast<float>(ny / ol);
    blended[i * 3u + 2u] = static_cast<float>(nz / ol);
  }
  g->setAttribute("normal", fs::attr(std::move(blended), 3));
  g->computeBoundingSphere();
  return g;
}

// DriveSim treemodels.cpp quad-growing foliage decimation for outer background trees & shrubs (keeps crown lush on iGPU!)
fs::GeometryPtr thinDriveSimFoliage(const fs::BufferGeometry& g, double keep) {
  const auto pos = g.getAttribute("position");
  const auto nor = g.getAttribute("normal");
  const auto uv = g.getAttribute("uv");
  auto out = fs::make<fs::BufferGeometry>();
  if (!pos || pos->count() == 0) return out;
  const std::size_t tris = g.index ? (g.index->count() / 3u) : (pos->count() / 3u);
  if (keep >= 0.99 || tris < 64u) return g.clone();
  const auto corner = [&](std::size_t k) -> std::size_t {
    return g.index ? static_cast<std::size_t>(g.index->getX(k)) : k;
  };
  const double grow = std::min(2.2, 1.0 / std::sqrt(std::max(0.12, keep)));
  std::vector<float> p, n, t;
  p.reserve(static_cast<std::size_t>(static_cast<double>(tris) * keep * 9.5));

  for (std::size_t tri = 0; tri + 1 < tris; tri += 2) {
    const double h = std::sin(static_cast<double>(tri / 2u) * 12.9898 + 78.233) * 43758.5453;
    if ((h - std::floor(h)) >= keep) continue;
    double cx = 0.0, cy = 0.0, cz = 0.0;
    int nc = 0;
    for (std::size_t dt = 0; dt < 2; ++dt) {
      for (std::size_t c = 0; c < 3; ++c) {
        const std::size_t v = corner((tri + dt) * 3u + c);
        if (v < pos->count()) {
          cx += pos->getX(v); cy += pos->getY(v); cz += pos->getZ(v); ++nc;
        }
      }
    }
    if (nc == 0) continue;
    cx /= nc; cy /= nc; cz /= nc;
    for (std::size_t dt = 0; dt < 2; ++dt) {
      for (std::size_t c = 0; c < 3; ++c) {
        const std::size_t v = corner((tri + dt) * 3u + c);
        if (v >= pos->count()) continue;
        p.push_back(static_cast<float>(cx + (pos->getX(v) - cx) * grow));
        p.push_back(static_cast<float>(cy + (pos->getY(v) - cy) * grow));
        p.push_back(static_cast<float>(cz + (pos->getZ(v) - cz) * grow));
        if (nor && v < nor->count()) {
          n.push_back(static_cast<float>(nor->getX(v)));
          n.push_back(static_cast<float>(nor->getY(v)));
          n.push_back(static_cast<float>(nor->getZ(v)));
        }
        if (uv && v < uv->count()) {
          t.push_back(static_cast<float>(uv->getX(v)));
          t.push_back(static_cast<float>(uv->getY(v)));
        }
      }
    }
  }
  const std::size_t nv = p.size() / 3u;
  out->setAttribute("position", fs::attr(std::move(p), 3));
  if (n.size() == nv * 3u) out->setAttribute("normal", fs::attr(std::move(n), 3));
  else out->computeVertexNormals();
  if (t.size() == nv * 2u && nv > 0) out->setAttribute("uv", fs::attr(std::move(t), 2));
  out->computeBoundingSphere();
  return out;
}

#ifndef __EMSCRIPTEN__
void ensureNativeDriveSimTreeGlbsLoaded() {
  static bool attempted = false;
  if (attempted) return;
  attempted = true;
  const char* files[3] = {
      "web/game_assets/ph_tree_broadleaf_lod0.glb",
      "web/game_assets/ph_tree_conifer_lod0.glb",
      "web/game_assets/ph_shrub_lod0.glb",
  };
  std::vector<std::string> prefixes = {""};
#ifdef MS_SOURCE_DIR
  prefixes.push_back(std::string(MS_SOURCE_DIR) + "/");
#endif
  prefixes.push_back("../");
  prefixes.push_back("../../");
  for (int k = 0; k < 3; ++k) {
    if (driveSimTreeCache()[static_cast<std::size_t>(k)].loaded) continue;
    for (const auto& pre : prefixes) {
      std::ifstream in(pre + files[k], std::ios::binary | std::ios::ate);
      if (!in.is_open()) continue;
      const std::streamsize sz = in.tellg();
      if (sz <= 20 || sz > 24 * 1024 * 1024) continue;
      in.seekg(0, std::ios::beg);
      std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
      if (in.read(reinterpret_cast<char*>(buf.data()), sz)) {
        if (registerDriveSimTreeGlb(k, buf.data(), buf.size())) break;
      }
    }
  }
}
#endif

// Sunlit rolling European grassland terrain (flat test corridor in center, soft hills near horizon!)
std::shared_ptr<fs::BufferGeometry> buildEuropeanBlastTerrainGeometry() {
  constexpr int kNx = 84;
  constexpr int kNz = 84;
  constexpr double kHalf = 220.0;
  std::vector<float> pos, col, uvs;
  std::vector<std::uint32_t> idx;
  pos.reserve(static_cast<std::size_t>((kNx + 1) * (kNz + 1) * 3));
  col.reserve(static_cast<std::size_t>((kNx + 1) * (kNz + 1) * 3));
  uvs.reserve(static_cast<std::size_t>((kNx + 1) * (kNz + 1) * 2));

  for (int iz = 0; iz <= kNz; ++iz) {
    const double vz = static_cast<double>(iz) / static_cast<double>(kNz);
    const double z = (vz * 2.0 - 1.0) * kHalf;
    for (int ix = 0; ix <= kNx; ++ix) {
      const double vx = static_cast<double>(ix) / static_cast<double>(kNx);
      const double x = (vx * 2.0 - 1.0) * kHalf;
      const double r = std::hypot(x, z);
      // Keep central 52 m test stand strictly flat at y = 0 so every tree trunk & road sits flush!
      const double hill_blend = std::clamp((r - 56.0) / 80.0, 0.0, 1.0);
      const double hb2 = hill_blend * hill_blend * (3.0 - 2.0 * hill_blend);
      const double hills = (11.5 * std::sin(x * 0.022 + 0.6) * std::cos(z * 0.020 - 0.3) +
                            6.5 * std::sin(x * 0.048 - z * 0.036) + 9.0) * hb2;
      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(hills));
      pos.push_back(static_cast<float>(z));
      uvs.push_back(static_cast<float>(vx * 28.0));
      uvs.push_back(static_cast<float>(vz * 28.0));

      // Natural European meadow palette: olive-green grass, subtle dry earth patches, atmospheric blue-green distant hills
      const double patch = 0.5 + 0.5 * std::sin(x * 0.09 + std::cos(z * 0.08) * 1.4) * std::cos(z * 0.11 - x * 0.05);
      const double dist_t = std::clamp((r - 90.0) / 130.0, 0.0, 1.0);
      double cr = (0.31 + 0.09 * patch) * (1.0 - 0.28 * dist_t) + 0.18 * dist_t;
      double cg = (0.41 + 0.07 * patch) * (1.0 - 0.20 * dist_t) + 0.24 * dist_t;
      double cb = (0.21 + 0.05 * patch) * (1.0 - 0.12 * dist_t) + 0.22 * dist_t;
      col.push_back(static_cast<float>(std::clamp(cr, 0.0, 1.0)));
      col.push_back(static_cast<float>(std::clamp(cg, 0.0, 1.0)));
      col.push_back(static_cast<float>(std::clamp(cb, 0.0, 1.0)));
    }
  }
  for (int iz = 0; iz < kNz; ++iz) {
    for (int ix = 0; ix < kNx; ++ix) {
      const std::uint32_t a = static_cast<std::uint32_t>(iz * (kNx + 1) + ix);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNx + 1);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(c); idx.push_back(b);
      idx.push_back(b); idx.push_back(c); idx.push_back(d);
    }
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(std::move(idx));
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
  return geo;
}

// Shared helper: populate or hot-swap DriveSim High+ CC0 GLB tree render units inside any trees_group (Scenes 93 & 94)!
void populateDriveSimBlastTreeList(fs::Group& trees_group,
                                   std::vector<TreeBlastRenderUnit>& tree_units,
                                   int& built_glb_mask,
                                   const std::vector<BlastTreeInstance3D>& trs) {
  for (auto& u : tree_units) {
    if (u.root_group) trees_group.remove(u.root_group);
    if (u.upper_group) trees_group.remove(u.upper_group);
    if (u.splinter_stump) trees_group.remove(u.splinter_stump);
    if (u.root_ball_mesh) trees_group.remove(u.root_ball_mesh);
  }
  tree_units.clear();

  auto bark_tex = proceduralTimberGrainTexture();
  auto leaf_tex = proceduralTreeFoliageCardTexture();

  fs::MaterialParams sp_p{};
  sp_p.color = fs::Color(0xdcc296u);  // Fresh pale torn sapwood at splintered trunk snap!
  sp_p.map = bark_tex;
  sp_p.shininess = 14.0;
  auto splinter_mat = fs::phong(sp_p);

  fs::MaterialParams rb_p{};
  rb_p.color = fs::Color(0x4b3b2cu);  // Dark overturned forest soil + tangled roots disk
  rb_p.map = proceduralConcreteMasonryTexture();
  rb_p.shininess = 6.0;
  auto rootball_mat = fs::phong(rb_p);

  auto stump_geo = fs::cylinderGeometry(0.18, 0.42, 0.95, 7);
  auto root_geo = fs::cylinderGeometry(1.45, 1.15, 0.55, 10);

  const auto& cache = driveSimTreeCache();
  built_glb_mask = driveSimTreeGlbLoadedMask();

  for (std::size_t ti = 0; ti < trs.size(); ++ti) {
    const auto& tr = trs[ti];
    const int sp_idx = std::clamp(static_cast<int>(tr.species), 0, 2);
    const auto& proto = cache[static_cast<std::size_t>(sp_idx)];
    const bool use_mid_lod = (ti >= 10u || tr.species == TreeSpeciesKind::Shrub);

    TreeBlastRenderUnit unit{};
    unit.root_group = fs::make<fs::Group>();
    unit.upper_group = fs::make<fs::Group>();
    unit.upper_group->visible = false;

    if (proto.loaded && !proto.parts.empty()) {
      unit.model_min_y = proto.min_y;
      unit.model_height = std::max(0.5, proto.max_y - proto.min_y);
      unit.model_cx = proto.cx;
      unit.model_cz = proto.cz;
      unit.scale_factor = tr.height_m / unit.model_height;

      for (const auto& part : proto.parts) {
        const auto& geo = (use_mid_lod && part.mid_geo) ? part.mid_geo : part.full_geo;
        // Standing / Stump instance mesh with independent per-tree GPU blast uniforms!
        auto lmat = part.base_mat->clone();
        auto lhand = createDriveSimBlastTreePatch(part.is_foliage, part.is_branch);
        lmat->patch = lhand.patch;
        auto lm = fs::make<fs::Mesh>(geo, lmat);
        lm->position.set(-proto.cx, -proto.min_y, -proto.cz);
        lm->castShadow = !part.is_foliage;  // Matches DriveSim High/iGPU: opaque trunks cast crisp PCF shadows!
        lm->receiveShadow = !part.is_foliage;
        unit.root_group->add(lm);
        unit.lower_handles.push_back(std::move(lhand));

        // Paired 6-DOF flying upper trunk+crown mesh (ONLY drawn when this tree snaps!)
        if (tr.species != TreeSpeciesKind::Shrub) {
          auto umat = part.base_mat->clone();
          auto uhand = createDriveSimBlastTreePatch(part.is_foliage, part.is_branch);
          umat->patch = uhand.patch;
          auto um = fs::make<fs::Mesh>(geo, umat);
          um->position.set(-proto.cx, -proto.min_y, -proto.cz);
          um->castShadow = !part.is_foliage;
          um->receiveShadow = !part.is_foliage;
          unit.upper_group->add(um);
          unit.upper_handles.push_back(std::move(uhand));
        }
      }
    } else {
      // High-detail procedural fallback (instantly hot-swapped to real DriveSim High+ GLBs once fetched!)
      unit.model_min_y = 0.0;
      unit.model_height = 5.0;
      unit.scale_factor = tr.height_m / 5.0;
      fs::MaterialParams bp{};
      bp.color = fs::Color(0x6c5744u);
      bp.map = bark_tex;
      bp.shininess = 12.0;
      auto bmat = fs::phong(bp);
      auto bhand = createDriveSimBlastTreePatch(false);
      bmat->patch = bhand.patch;
      auto trunk_m = fs::make<fs::Mesh>(fs::cylinderGeometry(0.10, 0.22, 3.2, 8), bmat);
      trunk_m->position.set(0.0, 1.6, 0.0);
      trunk_m->castShadow = true;
      unit.root_group->add(trunk_m);
      unit.lower_handles.push_back(std::move(bhand));

      fs::MaterialParams fp{};
      fp.color = fs::Color(tr.species == TreeSpeciesKind::Conifer ? 0x628058u : 0x7b985cu);
      fp.map = leaf_tex;
      fp.alphaTest = 0.45;
      fp.side = fs::Side::Double;
      fp.shininess = 8.0;
      auto fmat = fs::phong(fp);
      auto fhand = createDriveSimBlastTreePatch(true);
      fmat->patch = fhand.patch;
      auto cr_m = fs::make<fs::Mesh>(
          tr.species == TreeSpeciesKind::Conifer ? fs::cylinderGeometry(0.15, 1.45, 3.9, 8) : fs::sphereGeometry(1.55, 10, 8),
          fmat);
      cr_m->position.set(0.0, tr.species == TreeSpeciesKind::Shrub ? 1.5 : 3.3, 0.0);
      unit.root_group->add(cr_m);
      unit.lower_handles.push_back(std::move(fhand));
    }

    unit.root_group->scale.set(unit.scale_factor, unit.scale_factor, unit.scale_factor);
    unit.root_group->position.set(tr.x, 0.0, tr.z);
    unit.upper_group->scale.set(unit.scale_factor, unit.scale_factor, unit.scale_factor);
    trees_group.add(unit.root_group);
    trees_group.add(unit.upper_group);

    unit.splinter_stump = fs::make<fs::Mesh>(stump_geo, splinter_mat);
    unit.splinter_stump->visible = false;
    unit.splinter_stump->castShadow = true;
    trees_group.add(unit.splinter_stump);

    unit.root_ball_mesh = fs::make<fs::Mesh>(root_geo, rootball_mat);
    unit.root_ball_mesh->visible = false;
    unit.root_ball_mesh->castShadow = true;
    trees_group.add(unit.root_ball_mesh);

    tree_units.push_back(std::move(unit));
  }
}

void populateDriveSimBlastTreeUnits(TreeBlastWavePeScene& out, const TreeBlastWave3DSolver& sim) {
  if (!out.trees_group) return;
  populateDriveSimBlastTreeList(*out.trees_group, out.tree_units, out.built_glb_mask, sim.trees());
}

// Helper: build a pool of crooked 3-twig forked torn 3D branches (shared by Scenes 93 & 94!)
void buildTornBranchPool(fs::Scene& scene,
                         std::vector<TornBranchRenderUnit>& pool,
                         int count,
                         const fs::TexturePtr& torn_leaf_tex) {
  fs::MaterialParams tbark_p{};
  tbark_p.color = fs::Color(0x614c3au);
  tbark_p.map = proceduralTimberGrainTexture();
  tbark_p.shininess = 10.0;
  auto tbark_mat = fs::phong(tbark_p);
  fs::MaterialParams tsap_p{};
  tsap_p.color = fs::Color(0xe4cea2u);
  tsap_p.map = proceduralTimberGrainTexture();
  tsap_p.shininess = 12.0;
  auto tsap_mat = fs::phong(tsap_p);
  auto main_bough_geo = fs::cylinderGeometry(0.024, 0.056, 0.78, 6);
  auto upper_bough_geo = fs::cylinderGeometry(0.011, 0.026, 0.56, 5);
  auto sub_twig_geo = fs::cylinderGeometry(0.008, 0.022, 0.56, 5);
  auto butt_splint_geo = fs::cylinderGeometry(0.056, 0.024, 0.16, 6);
  auto branch_leaf_geo = fs::planeGeometry(0.64, 0.64);
  const double tw_spec[3][6] = {
      { 0.19, 0.14,  0.08,  0.22,  0.3, -0.68},
      {-0.18, 0.28, -0.10, -0.26,  2.1,  0.72},
      { 0.04, 0.44, -0.17, -0.62, -1.2, -0.24},
  };
  const double lpos[4][3] = {{0.24, 0.36, 0.12}, {-0.26, 0.44, -0.12}, {0.10, 0.64, -0.14}, {-0.08, 0.26, 0.20}};
  for (int bi = 0; bi < count; ++bi) {
    TornBranchRenderUnit bru{};
    bru.group = fs::make<fs::Group>();
    bru.group->visible = false;
    auto stem = fs::make<fs::Mesh>(main_bough_geo, tbark_mat);
    stem->position.set(0.0, -0.08, 0.0);
    stem->castShadow = true;
    bru.group->add(stem);
    auto upper = fs::make<fs::Mesh>(upper_bough_geo, tbark_mat);
    upper->position.set(0.08, 0.50, 0.04);
    upper->rotation.set(0.14, 0.0, -0.30);
    upper->castShadow = true;
    bru.group->add(upper);
    auto butt = fs::make<fs::Mesh>(butt_splint_geo, tsap_mat);
    butt->position.set(0.0, -0.52, 0.0);
    bru.group->add(butt);
    for (int tw = 0; tw < 3; ++tw) {
      auto twig = fs::make<fs::Mesh>(sub_twig_geo, tbark_mat);
      twig->position.set(tw_spec[tw][0], tw_spec[tw][1], tw_spec[tw][2]);
      twig->rotation.set(tw_spec[tw][3], tw_spec[tw][4], tw_spec[tw][5]);
      twig->castShadow = true;
      bru.group->add(twig);
    }
    fs::MaterialParams bl_p{};
    bl_p.color = fs::Color(0xeaf4d2u);
    bl_p.emissive = fs::Color(0x2e4218u);
    bl_p.emissiveIntensity = 0.34;
    bl_p.map = torn_leaf_tex;
    bl_p.alphaTest = 0.40;
    bl_p.side = fs::Side::Double;
    bl_p.shininess = 6.0;
    bl_p.specular = fs::Color(0x10140cu);
    auto bl_mat = fs::phong(bl_p);
    for (int lc = 0; lc < 4; ++lc) {
      auto card = fs::make<fs::Mesh>(branch_leaf_geo, bl_mat);
      card->position.set(lpos[lc][0], lpos[lc][1], lpos[lc][2]);
      card->rotation.set(0.45 * lc, 1.15 * lc, 0.35 * lc);
      bru.group->add(card);
      bru.foliage_cards.push_back(std::move(card));
    }
    scene.add(bru.group);
    pool.push_back(std::move(bru));
  }
}

}  // namespace

bool registerDriveSimTreeGlb(int species_kind, const std::uint8_t* bytes, std::size_t size) {
  if (species_kind < 0 || species_kind > 2 || !bytes || size < 24u) return false;
  fs::Bytes raw(bytes, bytes + size);
  if (!fs::gltf::isGlb(raw)) return false;

  fs::gltf::Model model{};
  std::string why;
  if (!fs::gltf::parseGlb(raw, model, &why)) return false;

  // Build DriveSim High+ prototype meshes with Phong materials so RE_Direct_MsDsFoliage SSS wrap applies cleanly!
  auto maker = [](const fs::MaterialParams& plain, const fs::gltf::Material& of) -> fs::MaterialPtr {
    fs::MaterialParams mp = plain;
    const bool is_fol = (of.alphaMode == "MASK" || mp.alphaTest > 0.0);
    if (is_fol) {
      mp.alphaTest = 0.45;
      mp.transparent = false;
      mp.depthWrite = true;
      mp.side = fs::Side::Double;
      mp.shininess = 6.0;
      mp.specular = fs::Color(0x10140cu);
    } else {
      mp.shininess = 14.0;
      mp.specular = fs::Color(0x181612u);
    }
    return fs::phong(mp);
  };

  auto root = fs::gltf::buildObject(model, maker);
  if (!root) return false;
  root->updateMatrixWorld(true);

  std::vector<std::shared_ptr<fs::Mesh>> meshes;
  root->traverse([&](fs::Object3D& obj) {
    if (obj.type == fs::ObjectType::Mesh) {
      auto& mm = static_cast<fs::Mesh&>(obj);
      if (mm.geometry && mm.material) {
        meshes.push_back(std::static_pointer_cast<fs::Mesh>(obj.shared_from_this()));
      }
    }
  });
  if (meshes.empty()) return false;

  double x0 = 1e18, y0 = 1e18, z0 = 1e18, x1 = -1e18, y1 = -1e18, z1 = -1e18;
  double fx0 = 1e18, fy0 = 1e18, fz0 = 1e18, fx1 = -1e18, fy1 = -1e18, fz1 = -1e18;
  bool has_fol_box = false;
  for (const auto& mm : meshes) {
    const auto pos = mm->geometry->getAttribute("position");
    if (!pos) continue;
    const bool is_fol = (mm->material->alphaTest > 0.0 || mm->material->transparent);
    for (std::size_t i = 0; i < pos->count(); ++i) {
      const double px = pos->getX(i), py = pos->getY(i), pz = pos->getZ(i);
      x0 = std::min(x0, px); x1 = std::max(x1, px);
      y0 = std::min(y0, py); y1 = std::max(y1, py);
      z0 = std::min(z0, pz); z1 = std::max(z1, pz);
      if (is_fol) {
        fx0 = std::min(fx0, px); fx1 = std::max(fx1, px);
        fy0 = std::min(fy0, py); fy1 = std::max(fy1, py);
        fz0 = std::min(fz0, pz); fz1 = std::max(fz1, pz);
        has_fol_box = true;
      }
    }
  }
  if (!(y1 > y0)) return false;

  const fs::Vector3 crown_center = has_fol_box
      ? fs::Vector3(0.5 * (fx0 + fx1), fy0 + 0.45 * (fy1 - fy0), 0.5 * (fz0 + fz1))
      : fs::Vector3(0.5 * (x0 + x1), y0 + 0.55 * (y1 - y0), 0.5 * (z0 + z1));

  DriveSimTreeSpeciesProto proto{};
  proto.loaded = true;
  proto.min_y = y0;
  proto.max_y = y1;
  // Center trunk collar XZ from lowest 15% of opaque bark vertices (so bend/uproot pivots right at the root!)
  double bx_sum = 0.0, bz_sum = 0.0;
  int b_cnt = 0;
  const double base_cut_y = y0 + 0.15 * (y1 - y0);
  for (const auto& mm : meshes) {
    const bool is_fol = (mm->material->alphaTest > 0.0 || mm->material->transparent);
    if (is_fol) continue;
    const auto pos = mm->geometry->getAttribute("position");
    if (!pos) continue;
    for (std::size_t i = 0; i < pos->count(); ++i) {
      if (pos->getY(i) <= base_cut_y) {
        bx_sum += pos->getX(i);
        bz_sum += pos->getZ(i);
        ++b_cnt;
      }
    }
  }
  proto.cx = (b_cnt > 0) ? (bx_sum / static_cast<double>(b_cnt)) : (0.5 * (x0 + x1));
  proto.cz = (b_cnt > 0) ? (bz_sum / static_cast<double>(b_cnt)) : (0.5 * (z0 + z1));
  for (const auto& mm : meshes) {
    const bool is_fol = (mm->material->alphaTest > 0.0 || mm->material->transparent);
    const std::string& mname = mm->material->name;
    const bool is_br = !is_fol && (mname.find("branch") != std::string::npos ||
                                   mname.find("Branch") != std::string::npos ||
                                   species_kind == 1);
    DriveSimTreePartProto pp{};
    pp.is_foliage = is_fol;
    pp.is_branch = is_br;
    pp.full_geo = is_fol ? blendDriveSimCrownNormals(*mm->geometry, crown_center) : mm->geometry;
    pp.mid_geo = is_fol ? thinDriveSimFoliage(*pp.full_geo, species_kind == 2 ? 0.30 : 0.42) : pp.full_geo;
    pp.base_mat = mm->material;
    proto.parts.push_back(std::move(pp));
  }

  driveSimTreeCache()[static_cast<std::size_t>(species_kind)] = std::move(proto);
  return true;
}

int driveSimTreeGlbLoadedMask() {
  const auto& cache = driveSimTreeCache();
  int mask = 0;
  for (int k = 0; k < 3; ++k) {
    if (cache[static_cast<std::size_t>(k)].loaded) mask |= (1 << k);
  }
  return mask;
}

TreeBlastWavePeScene buildTreeBlastWave3DPEScene(const TreeBlastWave3DSolver& sim) {
#ifndef __EMSCRIPTEN__
  ensureNativeDriveSimTreeGlbsLoaded();
#endif
  TreeBlastWavePeScene out{};
  const auto& cfg = sim.config();

  // 1. Dedicated 1:1 Sunlit European Forest / DriveSim Boulevard Outdoor Rig (PE 0.2 GI + 2048px PCF!)
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_drivesim_tree_blast_wave_93";
  out.scene->background = fs::Color(0xc4d8ecu);
  out.camera = fs::perspectiveCamera(38.0, 16.0 / 9.0, 0.4, 920.0);
  out.camera->position.set(14.0, 12.5, 46.0);
  out.camera->lookAt(0.0, 5.2, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  out.scene->add(fs::hemisphereLight(fs::Color(0xc8e0f6u), fs::Color(0x556442u), 0.78));

  auto sun = fs::directionalLight(fs::Color(0xffecd0u), 1.68);
  sun->position.set(54.0, 78.0, 50.0);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(0.0, 3.0, 0.0);
  out.scene->add(sun->target);
  sun->castShadow = true;
  sun->shadow.mapSize.set(2048, 2048);
  sun->shadow.bias = -0.0005;
  sun->shadow.normalBias = 0.08;
  sun->shadow.camera = fs::orthographicCamera(-62.0, 62.0, 52.0, -52.0, 4.0, 220.0);
  out.scene->add(sun);

  auto rim = fs::directionalLight(fs::Color(0x88b8f0u), 0.40);
  rim->position.set(-48.0, 32.0, -42.0);
  rim->target = sun->target;
  out.scene->add(rim);

  // Daylight atmospheric sky dome (fog-exempt)
  fs::MaterialParams sky_p{};
  sky_p.color = fs::Color(0xffffffu);
  sky_p.map = proceduralDaylightCloudSkyTexture();
  sky_p.side = fs::Side::Double;
  sky_p.depthWrite = false;
  sky_p.fog = false;
  auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(460.0, 32, 18), fs::basic(sky_p));
  sky_dome->position.set(0.0, 14.0, 0.0);
  out.scene->add(sky_dome);

  // 2. Expansive Sunlit European Meadow Terrain (+ Optional DriveSim 2-Lane Asphalt Boulevard & Streetlamps!)
  fs::MaterialParams gnd_p{};
  gnd_p.color = fs::Color(0xffffffu);
  gnd_p.vertexColors = true;
  gnd_p.map = proceduralConcreteMasonryTexture();
  gnd_p.shininess = 8.0;
  auto gnd_mat = fs::phong(gnd_p);
  gnd_mat->patch = createArchitecturalPbrPatch(0.28, 0.92, 0.14, 0.02, 0.0);
  out.ground_mesh = fs::make<fs::Mesh>(buildEuropeanBlastTerrainGeometry(), gnd_mat);
  out.ground_mesh->receiveShadow = true;
  out.ground_mesh->name = "blast_forest_ground";
  out.scene->add(out.ground_mesh);

  if (cfg.layout == TreeBlastStandLayout::DriveSimRoadsideBoulevard) {
    fs::MaterialParams rd_p{};
    rd_p.color = fs::Color(0xffffffu);
    rd_p.map = proceduralBridgeRoadwayDeckTexture();
    rd_p.shininess = 14.0;
    auto rd_mat = fs::phong(rd_p);
    rd_mat->patch = createArchitecturalPbrPatch(0.32, 0.86, 0.16, 0.14, 0.0);
    auto road = fs::make<fs::Mesh>(buildApproachHighwayGeometry(148.0, 0.24, 8.6), rd_mat);
    road->position.set(6.0, -0.02, 0.0);
    road->receiveShadow = true;
    out.scene->add(road);

    fs::MaterialParams sw_p{};
    sw_p.color = fs::Color(0xa8a69eu);
    sw_p.map = proceduralConcreteMasonryTexture();
    auto sw_mat = fs::phong(sw_p);
    for (double sz : {-5.2, 5.2}) {
      auto walk = fs::make<fs::Mesh>(fs::boxGeometry(148.0, 0.22, 1.8), sw_mat);
      walk->position.set(6.0, 0.04, sz);
      walk->receiveShadow = true;
      out.scene->add(walk);
    }
    fs::MaterialParams lp_p{};
    lp_p.color = fs::Color(0x475569u);
    lp_p.shininess = 75.0;
    auto lp_mat = fs::phong(lp_p);
    fs::MaterialParams lb_p{};
    lb_p.color = fs::Color(0xfff5d6u);
    lb_p.emissive = fs::Color(0xfbbf24u);
    lb_p.emissiveIntensity = 2.0;
    auto lb_mat = fs::phong(lb_p);
    for (double lx : {-12.0, 2.0, 16.0, 30.0}) {
      for (double lz : {-5.8, 5.8}) {
        auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.08, 0.12, 7.2, 8), lp_mat);
        pole->position.set(lx, 3.6, lz);
        pole->castShadow = true;
        out.scene->add(pole);
        auto head = fs::make<fs::Mesh>(fs::boxGeometry(0.45, 0.16, 0.85), lb_mat);
        head->position.set(lx, 7.2, lz * 0.86);
        out.scene->add(head);
      }
    }
  }

  // 3. Ground Blast Scorch Crater Decal
  fs::MaterialParams cr_p{};
  cr_p.color = fs::Color(0x28211bu);
  cr_p.map = proceduralDemolitionFalloutDecalTexture();
  cr_p.transparent = true;
  cr_p.opacity = 0.0;
  cr_p.depthWrite = false;
  cr_p.polygonOffset = true;
  cr_p.polygonOffsetFactor = -2.0;
  cr_p.polygonOffsetUnits = -2.0;
  out.scorch_crater_mesh = fs::make<fs::Mesh>(fs::planeGeometry(2.0, 2.0), fs::basic(cr_p));
  out.scorch_crater_mesh->rotation.x = -1.5707963267948966;
  out.scorch_crater_mesh->position.set(cfg.blast_x, 0.08, cfg.blast_z);
  out.scorch_crater_mesh->visible = false;
  out.scene->add(out.scorch_crater_mesh);

  // 4. Genuine DriveSim High+ Trees & Shrubs Group (auto-loads GLB & hot-swaps seamlessly in WASM!)
  out.trees_group = fs::make<fs::Group>();
  out.scene->add(out.trees_group);
  populateDriveSimBlastTreeUnits(out, sim);

  // 5. Translucent Hemispherical Mach Shockwave Compression Shell + Boiling Cauliflower Volumetric Blast Fireball!
  out.shockwave_shell_mesh = fs::make<fs::Mesh>(
      fs::sphereGeometry(1.0, 44, 24),
      createBlastShockwaveShellMaterial(out.shockwave_intensity, "drivesim_tree_blast_shock_shell"));
  out.shockwave_shell_mesh->position.set(cfg.blast_x, 0.0, cfg.blast_z);
  out.shockwave_shell_mesh->visible = false;
  out.scene->add(out.shockwave_shell_mesh);

  out.fireball_core_mesh = fs::make<fs::Mesh>(
      fs::sphereGeometry(1.0, 36, 26),
      createVolumetricBlastFireballMaterial(out.fireball_time, out.fireball_heat, "drivesim_tree_blast_fireball"));
  out.fireball_core_mesh->visible = false;
  out.scene->add(out.fireball_core_mesh);

  // 6. Pool of 64 6-DOF Slender Crooked Forked 3D Torn Branches (tapered elbow bough + 3 twigs + sapwood collar + sunlit leaves!),
  //    360 3D Fluttering Sunlit Serrated Torn Leaf Sprigs & 48 Pale-Wood Splinters!
  auto torn_leaf_tex = proceduralTornLeafClusterTexture();
  auto leaf_quad = fs::planeGeometry(0.78, 0.78);
  fs::MaterialParams tbark_p{};
  tbark_p.color = fs::Color(0x614c3au);
  tbark_p.map = proceduralTimberGrainTexture();
  tbark_p.shininess = 10.0;
  auto tbark_mat = fs::phong(tbark_p);
  fs::MaterialParams tsap_p{};
  tsap_p.color = fs::Color(0xe4cea2u);  // Fresh pale torn sapwood collar at sheared base of branch!
  tsap_p.map = proceduralTimberGrainTexture();
  tsap_p.shininess = 12.0;
  auto tsap_mat = fs::phong(tsap_p);
  auto main_bough_geo = fs::cylinderGeometry(0.024, 0.056, 0.78, 6);
  auto upper_bough_geo = fs::cylinderGeometry(0.011, 0.026, 0.56, 5);
  auto sub_twig_geo = fs::cylinderGeometry(0.008, 0.022, 0.56, 5);
  auto butt_splint_geo = fs::cylinderGeometry(0.056, 0.024, 0.16, 6);
  auto branch_leaf_geo = fs::planeGeometry(0.64, 0.64);

  for (int bi = 0; bi < 64; ++bi) {
    TornBranchRenderUnit bru{};
    bru.group = fs::make<fs::Group>();
    bru.group->visible = false;
    auto stem = fs::make<fs::Mesh>(main_bough_geo, tbark_mat);
    stem->position.set(0.0, -0.08, 0.0);
    stem->castShadow = true;
    bru.group->add(stem);
    // Natural elbow-crooked upper bough continuation
    auto upper = fs::make<fs::Mesh>(upper_bough_geo, tbark_mat);
    upper->position.set(0.08, 0.50, 0.04);
    upper->rotation.set(0.14, 0.0, -0.30);
    upper->castShadow = true;
    bru.group->add(upper);
    auto butt = fs::make<fs::Mesh>(butt_splint_geo, tsap_mat);
    butt->position.set(0.0, -0.52, 0.0);
    bru.group->add(butt);
    // Three slender spreading forked twigs fanning out organically
    const double tw_spec[3][6] = {
        { 0.19, 0.14,  0.08,  0.22,  0.3, -0.68},
        {-0.18, 0.28, -0.10, -0.26,  2.1,  0.72},
        { 0.04, 0.44, -0.17, -0.62, -1.2, -0.24},
    };
    for (int tw = 0; tw < 3; ++tw) {
      auto twig = fs::make<fs::Mesh>(sub_twig_geo, tbark_mat);
      twig->position.set(tw_spec[tw][0], tw_spec[tw][1], tw_spec[tw][2]);
      twig->rotation.set(tw_spec[tw][3], tw_spec[tw][4], tw_spec[tw][5]);
      twig->castShadow = true;
      bru.group->add(twig);
    }
    // 4 crossed sunlit translucent foliage leaf sprigs attached along branch tips (strip bare in flight!)
    fs::MaterialParams bl_p{};
    bl_p.color = fs::Color(0xeaf4d2u);
    bl_p.emissive = fs::Color(0x2e4218u);
    bl_p.emissiveIntensity = 0.34;
    bl_p.map = torn_leaf_tex;
    bl_p.alphaTest = 0.40;
    bl_p.side = fs::Side::Double;
    bl_p.shininess = 6.0;
    bl_p.specular = fs::Color(0x10140cu);
    auto bl_mat = fs::phong(bl_p);
    const double lpos[4][3] = {{0.24, 0.36, 0.12}, {-0.26, 0.44, -0.12}, {0.10, 0.64, -0.14}, {-0.08, 0.26, 0.20}};
    for (int lc = 0; lc < 4; ++lc) {
      auto card = fs::make<fs::Mesh>(branch_leaf_geo, bl_mat);
      card->position.set(lpos[lc][0], lpos[lc][1], lpos[lc][2]);
      card->rotation.set(0.45 * lc, 1.15 * lc, 0.35 * lc);
      bru.group->add(card);
      bru.foliage_cards.push_back(std::move(card));
    }
    out.scene->add(bru.group);
    out.torn_branch_units.push_back(std::move(bru));
  }

  for (int i = 0; i < 360; ++i) {
    fs::MaterialParams lmp{};
    lmp.color = fs::Color((i % 3 == 0) ? 0xe4f0c8u : ((i % 3 == 1) ? 0xf2f8d8u : 0xcce0a4u));
    lmp.emissive = fs::Color(0x2c4018u);
    lmp.emissiveIntensity = 0.32;
    lmp.map = torn_leaf_tex;
    lmp.alphaTest = 0.40;
    lmp.side = fs::Side::Double;
    lmp.shininess = 6.0;
    lmp.specular = fs::Color(0x10140cu);
    auto lm = fs::make<fs::Mesh>(leaf_quad, fs::phong(lmp));
    lm->visible = false;
    out.scene->add(lm);
    out.leaf_meshes.push_back(std::move(lm));
  }

  // 96 Varied Pale-Wood Fibrous Splinters + 64 Curved Dark Ripped Outer Bark Slabs!
  auto spl_geo = fs::boxGeometry(0.11, 1.25, 0.07);
  fs::MaterialParams spl_mp{};
  spl_mp.color = fs::Color(0xe6cc9cu);
  spl_mp.map = proceduralTimberGrainTexture();
  spl_mp.shininess = 12.0;
  auto spl_mat = fs::phong(spl_mp);
  for (int i = 0; i < 96; ++i) {
    auto sm = fs::make<fs::Mesh>(spl_geo, spl_mat);
    sm->castShadow = true;
    sm->visible = false;
    out.scene->add(sm);
    out.splinter_meshes.push_back(std::move(sm));
  }

  auto bark_geo = fs::boxGeometry(0.24, 0.72, 0.055);
  fs::MaterialParams bk_mp{};
  bk_mp.color = fs::Color(0x463526u);  // Dark weathered oak/spruce outer bark slab
  bk_mp.map = proceduralTimberGrainTexture();
  bk_mp.shininess = 6.0;
  auto bk_mat = fs::phong(bk_mp);
  for (int i = 0; i < 64; ++i) {
    auto bm = fs::make<fs::Mesh>(bark_geo, bk_mat);
    bm->castShadow = true;
    bm->visible = false;
    out.scene->add(bm);
    out.bark_shard_meshes.push_back(std::move(bm));
  }

  // 7. Depth-Soft Volumetric Blast Dust Skirt, Thermal Canopy Smoke & Fireball Ember Plumes!
  auto dust_geo = fs::make<fs::BufferGeometry>();
  out.dust_smoke_cloud = fs::make<fs::Points>(dust_geo, createVolumetricPlumeMaterial(56.0, false, "tree_blast_dust_smoke"));
  out.dust_smoke_cloud->visible = false;
  out.scene->add(out.dust_smoke_cloud);

  auto emb_geo = fs::make<fs::BufferGeometry>();
  out.ember_cloud = fs::make<fs::Points>(emb_geo, createVolumetricPlumeMaterial(42.0, true, "tree_blast_fire_embers"));
  out.ember_cloud->visible = false;
  out.scene->add(out.ember_cloud);

  syncTreeBlastWave3DPEScene(out, sim);
  return out;
}

void syncTreeBlastWave3DPEScene(TreeBlastWavePeScene& pe_scene, const TreeBlastWave3DSolver& sim) {
  // Seamless hot-swap if real DriveSim High+ GLB bytes finished loading asynchronously in WASM!
  if (pe_scene.built_glb_mask != driveSimTreeGlbLoadedMask() ||
      pe_scene.tree_units.size() != sim.trees().size()) {
    populateDriveSimBlastTreeUnits(pe_scene, sim);
  }

  const auto& cfg = sim.config();
  const auto& sum = sim.lastSummary();
  const auto& trs = sim.trees();

  // 1. Sync every DriveSim High+ tree & shrub: GPU cantilever bending, crown whip, snap split, leaf-strip & uproot!
  const std::size_t nt = std::min(trs.size(), pe_scene.tree_units.size());
  for (std::size_t i = 0; i < nt; ++i) {
    const auto& tr = trs[i];
    auto& unit = pe_scene.tree_units[i];
    const double cy = std::cos(tr.yaw_rad * 0.5);
    const double sy = std::sin(tr.yaw_rad * 0.5);
    // Transform world blast direction into local tree space (accounting for yaw_rad around Y!)
    const double loc_dx = tr.blast_dir_x * std::cos(tr.yaw_rad) - tr.blast_dir_z * std::sin(tr.yaw_rad);
    const double loc_dz = tr.blast_dir_x * std::sin(tr.yaw_rad) + tr.blast_dir_z * std::cos(tr.yaw_rad);
    const double inv_h = 1.0 / std::max(0.5, unit.model_height);

    // Standing / Uprooting root transform (exact quaternion q_uproot * q_yaw around horizontal perpendicular axis!)
    const double ut = (tr.failure == TreeFailureState::UprootedRootPlate) ? tr.uproot_rad : 0.0;
    const double ct = std::cos(ut * 0.5);
    const double st = std::sin(ut * 0.5);
    unit.root_group->position.set(tr.x, (ut > 0.05) ? (0.35 * std::sin(ut)) : 0.0, tr.z);
    unit.root_group->quaternion.set(
        st * (tr.blast_dir_z * cy + tr.blast_dir_x * sy),
        ct * sy,
        st * (tr.blast_dir_z * sy - tr.blast_dir_x * cy),
        ct * cy);

    const double snap_h = (tr.failure == TreeFailureState::SnappedMidTrunk) ? tr.snap_height_norm : -1.0;
    for (auto& h : unit.lower_handles) {
      h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, tr.bend_rad, tr.crown_whip_rad);
      h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp, sum.sim_time_s);
      h.u_blast_c->value = fs::Vector4(snap_h, 0.0, tr.leaf_keep, tr.scorch);
      if (h.u_blast_d) {
        h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
      }
    }

    // Paired 6-DOF Flying Upper Crown when SnappedMidTrunk!
    if (tr.failure == TreeFailureState::SnappedMidTrunk && unit.upper_group) {
      unit.upper_group->visible = true;
      unit.upper_group->position.set(tr.upper_x, tr.upper_y, tr.upper_z);
      unit.upper_group->rotation.set(tr.upper_rx, tr.yaw_rad + tr.upper_ry, tr.upper_rz);
      for (auto& h : unit.upper_handles) {
        h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, 0.15 * tr.crown_whip_rad, 0.0);
        h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp * 0.7, sum.sim_time_s);
        h.u_blast_c->value = fs::Vector4(snap_h, 1.0, tr.leaf_keep, tr.scorch);
        if (h.u_blast_d) {
          h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
        }
      }
      if (unit.splinter_stump) {
        unit.splinter_stump->visible = true;
        const double sy_pos = tr.height_m * tr.snap_height_norm;
        unit.splinter_stump->position.set(
            tr.x + tr.blast_dir_x * std::sin(tr.bend_rad) * sy_pos * 0.35,
            sy_pos - 0.18,
            tr.z + tr.blast_dir_z * std::sin(tr.bend_rad) * sy_pos * 0.35);
        const double rs = std::clamp(tr.trunk_diam_m * 1.45, 0.35, 1.15);
        unit.splinter_stump->scale.set(rs, 1.0, rs);
      }
    } else {
      if (unit.upper_group) unit.upper_group->visible = false;
      if (unit.splinter_stump) unit.splinter_stump->visible = false;
    }

    // Upturned 3D Root-Ball Soil Disk when UprootedRootPlate!
    if (unit.root_ball_mesh) {
      if (tr.failure == TreeFailureState::UprootedRootPlate && tr.uproot_rad > 0.12) {
        unit.root_ball_mesh->visible = true;
        unit.root_ball_mesh->position.set(
            tr.x - tr.blast_dir_x * 0.55 * std::sin(tr.uproot_rad),
            0.75 * std::sin(tr.uproot_rad),
            tr.z - tr.blast_dir_z * 0.55 * std::sin(tr.uproot_rad));
        unit.root_ball_mesh->quaternion.set(
            st * tr.blast_dir_z, 0.0, -st * tr.blast_dir_x, ct);
      } else {
        unit.root_ball_mesh->visible = false;
      }
    }
  }

  // 2. Sync Ground Blast Crater Scorch Decal
  if (pe_scene.scorch_crater_mesh && pe_scene.scorch_crater_mesh->material) {
    if (sum.blast_age_s > 0.02) {
      const double cr = std::clamp(3.0 + std::cbrt(cfg.tnt_yield_kg) * 0.72 * std::min(1.0, sum.blast_age_s * 3.5), 3.0, 22.0);
      pe_scene.scorch_crater_mesh->visible = true;
      pe_scene.scorch_crater_mesh->position.set(cfg.blast_x, 0.08, cfg.blast_z);
      pe_scene.scorch_crater_mesh->scale.set(cr, cr, 1.0);
      pe_scene.scorch_crater_mesh->material->opacity = std::clamp(0.84 * std::min(1.0, sum.blast_age_s * 4.0), 0.0, 0.84);
    } else {
      pe_scene.scorch_crater_mesh->visible = false;
    }
  }

  // 3. Sync Expanding Translucent Hemispherical Mach Shockwave Compression Shell!
  if (pe_scene.shockwave_shell_mesh && pe_scene.shockwave_intensity) {
    const double rs = sum.shock_radius_m;
    const double inten = std::clamp((1.0 - (rs - 4.0) / 88.0) * 1.15, 0.0, 1.0);
    if (rs > 1.3 && rs < 92.0 && inten > 0.02) {
      pe_scene.shockwave_shell_mesh->visible = true;
      pe_scene.shockwave_shell_mesh->position.set(cfg.blast_x, 0.0, cfg.blast_z);
      pe_scene.shockwave_shell_mesh->scale.set(rs, rs * 0.82, rs);
      pe_scene.shockwave_intensity->value = inten;
    } else {
      pe_scene.shockwave_shell_mesh->visible = false;
    }
  }

  // 4. Sync Volumetric Boiling Cauliflower Blast Fireball (incandescent plasma crevices -> soot-crusted smoke!)
  if (pe_scene.fireball_core_mesh && pe_scene.fireball_time && pe_scene.fireball_heat) {
    if (sum.fireball_radius_m > 0.4 && sum.blast_age_s < 6.5) {
      const double fr = sum.fireball_radius_m;
      pe_scene.fireball_core_mesh->visible = true;
      pe_scene.fireball_core_mesh->position.set(cfg.blast_x, sum.fireball_y_m, cfg.blast_z);
      pe_scene.fireball_core_mesh->scale.set(fr * 1.08, fr * 0.96, fr * 1.08);
      pe_scene.fireball_time->value = sum.blast_age_s;
      pe_scene.fireball_heat->value = std::clamp(sum.fireball_intensity * 1.15, 0.0, 1.25);
    } else {
      pe_scene.fireball_core_mesh->visible = false;
    }
  }

  // 5. Sync 64 6-DOF Forked Sheared Branches (with dynamically stripping attached foliage cards!)
  const auto& brs = sim.branches();
  for (std::size_t bi = 0; bi < pe_scene.torn_branch_units.size(); ++bi) {
    auto& bru = pe_scene.torn_branch_units[bi];
    if (!bru.group) continue;
    if (bi < brs.size()) {
      const auto& br = brs[bi];
      bru.group->visible = true;
      bru.group->position.set(br.x, br.y, br.z);
      bru.group->rotation.set(br.rx, br.ry, br.rz);
      const double ls = std::clamp(br.length_m, 1.1, 3.4);
      const double rs = std::clamp(br.radius_m / 0.085, 0.65, 1.35);
      // Decouple radial thickness from length so torn limbs stay realistically slender & crooked!
      bru.group->scale.set(rs * 0.95, ls, rs * 0.95);
      const std::size_t keep_cards = static_cast<std::size_t>(std::round(br.leaf_frac * static_cast<double>(bru.foliage_cards.size())));
      for (std::size_t ci = 0; ci < bru.foliage_cards.size(); ++ci) {
        auto& card = bru.foliage_cards[ci];
        if (!card) continue;
        card->visible = (ci < keep_cards);
        if (ci == 0 && card->material) {
          fs::Color fc(br.species == TreeSpeciesKind::Conifer ? 0xb8d49au : 0xeef6d4u);
          fs::Color fe(br.species == TreeSpeciesKind::Conifer ? 0x203214u : 0x2e4218u);
          if (br.scorch > 0.05) {
            const double st = std::clamp(br.scorch * 0.80, 0.0, 0.80);
            fc.lerp(fs::Color(0xb27a46u), st);
            fe.lerp(fs::Color(0x1c120au), st);
          }
          card->material->color = fc;
          card->material->emissive = fe;
          card->material->emissiveIntensity = 0.34;
        }
      }
    } else {
      bru.group->visible = false;
    }
  }

  // 6. Sync 360 Sunlit Torn Leaf Sprigs, 96 Pale Wood Splinters, 64 Dark Bark Slabs & Dust/Smoke/Ember Clouds!
  const auto& pts = sim.particles();
  std::size_t leaf_i = 0, spl_i = 0, bark_i = 0;
  std::vector<float> dp, dc, ep, ec;
  for (const auto& p : pts) {
    if (p.kind == 0) {
      if (leaf_i < pe_scene.leaf_meshes.size()) {
        auto& lm = pe_scene.leaf_meshes[leaf_i++];
        lm->visible = true;
        lm->position.set(p.x, p.y, p.z);
        lm->rotation.set(p.rx, p.ry, p.rz);
        const double lsc = p.scale * 1.48;
        lm->scale.set(lsc * 1.15, lsc * 0.88, lsc);
        if (lm->material) {
          fs::Color lc((leaf_i % 3 == 0) ? 0xe4f0c8u : ((leaf_i % 3 == 1) ? 0xf2f8d8u : 0xcce0a4u));
          fs::Color le(0x2e4218u);
          if (p.scorch > 0.05) {
            const double st = std::clamp(p.scorch * 0.82, 0.0, 0.82);
            lc.lerp(fs::Color(0xb47b46u), st);
            le.lerp(fs::Color(0x1c120au), st);
          }
          lm->material->color = lc;
          lm->material->emissive = le;
          lm->material->emissiveIntensity = 0.32;
        }
      }
    } else if (p.kind == 1) {
      if (spl_i < pe_scene.splinter_meshes.size()) {
        auto& sm = pe_scene.splinter_meshes[spl_i++];
        sm->visible = true;
        sm->position.set(p.x, p.y, p.z);
        sm->rotation.set(p.rx, p.ry, p.rz);
        sm->scale.set(p.scale * 0.85, p.scale * 1.75, p.scale * 0.85);
      }
    } else if (p.kind == 4) {
      if (bark_i < pe_scene.bark_shard_meshes.size()) {
        auto& bm = pe_scene.bark_shard_meshes[bark_i++];
        bm->visible = true;
        bm->position.set(p.x, p.y, p.z);
        bm->rotation.set(p.rx, p.ry, p.rz);
        bm->scale.set(p.scale * 1.15, p.scale * 1.35, p.scale);
      }
    } else if (p.kind == 2) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.12, 0.92));
      dp.push_back(static_cast<float>(p.x));
      dp.push_back(static_cast<float>(p.y));
      dp.push_back(static_cast<float>(p.z));
      // Warm earthy German soil/dust skirt & pyrolysis haze (blends naturally over meadow & asphalt)
      dc.push_back(0.64f * fade);
      dc.push_back(0.56f * fade);
      dc.push_back(0.44f * fade);
    } else if (p.kind == 3) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.08, 0.98));
      ep.push_back(static_cast<float>(p.x));
      ep.push_back(static_cast<float>(p.y));
      ep.push_back(static_cast<float>(p.z));
      ec.push_back(1.00f * fade);
      ec.push_back(0.56f * fade);
      ec.push_back(0.18f * fade);
    }
  }
  for (; leaf_i < pe_scene.leaf_meshes.size(); ++leaf_i) pe_scene.leaf_meshes[leaf_i]->visible = false;
  for (; spl_i < pe_scene.splinter_meshes.size(); ++spl_i) pe_scene.splinter_meshes[spl_i]->visible = false;
  for (; bark_i < pe_scene.bark_shard_meshes.size(); ++bark_i) pe_scene.bark_shard_meshes[bark_i]->visible = false;

  if (pe_scene.dust_smoke_cloud && pe_scene.dust_smoke_cloud->geometry) {
    if (!dp.empty()) {
      pe_scene.dust_smoke_cloud->geometry->setAttribute("position", fs::attr(std::move(dp), 3));
      pe_scene.dust_smoke_cloud->geometry->setAttribute("color", fs::attr(std::move(dc), 3));
      pe_scene.dust_smoke_cloud->geometry->computeBoundingSphere();
      pe_scene.dust_smoke_cloud->visible = true;
    } else {
      pe_scene.dust_smoke_cloud->visible = false;
    }
  }
  if (pe_scene.ember_cloud && pe_scene.ember_cloud->geometry) {
    if (!ep.empty()) {
      pe_scene.ember_cloud->geometry->setAttribute("position", fs::attr(std::move(ep), 3));
      pe_scene.ember_cloud->geometry->setAttribute("color", fs::attr(std::move(ec), 3));
      pe_scene.ember_cloud->geometry->computeBoundingSphere();
      pe_scene.ember_cloud->visible = true;
    } else {
      pe_scene.ember_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// =================================================================================================
// SCENE 94 (Tab #50): COMPLEX INDUSTRIAL & RESIDENTIAL QUARTER vs EAST-TO-WEST MEGA BLAST WAVE 2.0
//   True brick-by-brick & panel-by-panel fracture:
//   - 108 staggered 6-DOF brick blocks of Brick Workshop #2 (exposing interior lathes & trusses!)
//   - 72 hollow-core 12x6 brick-masonry arc segments of 26 m Smokestack (dark soot flue inside!)
//   - 5-Story Residential Block: real inner RC columns, wallpapered interior rooms & exposed steel rebar
//     clad in 66 individual exterior wall panels, piers, balconies, floor slabs & 45 framed windows!
//   - 2-Story Timber House: 12-brick masonry stove chimney + 42 individual roof tiles, rafters & planks!
//   - Steel Industrial Hall #1 (triangulated trusses + yellow bridge crane cab + 34 crumpling sheets)
//     + Heavy Steel Rail Tank Car derailing on the Eastern spur!
//   - Open 4-leg HV Lattice Pylon + 16 DriveSim High+ GLB Trees + 140 flying bricks + 100 concrete chunks!
// =================================================================================================
void setUrbanBlastCameraView(UrbanBlastWavePeScene& pe_scene, int view_idx) {
  if (!pe_scene.camera) return;
  if (view_idx == 1) {
    // Close-up: Brick Workshop #2 brick blowout, 26 m Hollow Smokestack, Steel Hall #1 & Rail Tank Car
    pe_scene.camera->position.set(22.0, 15.5, 36.0);
    pe_scene.camera->lookAt(23.0, 6.8, 6.0);
  } else if (view_idx == 2) {
    // Close-up: 5-Story Residential Block (exposed rooms & rebar!), Timber House & DriveSim Trees
    pe_scene.camera->position.set(-8.0, 14.5, 29.0);
    pe_scene.camera->lookAt(-14.0, 7.2, -9.0);
  } else {
    // Panoramic East (+X right) -> West (-X left) overview of the entire industrial & residential quarter
    pe_scene.camera->position.set(6.0, 27.0, 60.0);
    pe_scene.camera->lookAt(4.0, 6.2, -2.0);
  }
  pe_scene.camera->updateMatrixWorld(true);
}

UrbanBlastWavePeScene buildUrbanBlastWave3DPEScene(const UrbanBlastWave3DSolver& sim) {
#ifndef __EMSCRIPTEN__
  ensureNativeDriveSimTreeGlbsLoaded();
#endif
  UrbanBlastWavePeScene out{};

  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_urban_east_blast_wave_94";
  out.scene->background = fs::Color(0xa6c4dfu);
  out.scene->fog = fs::make<fs::Fog>(fs::Color(0xbcd0e2u), 108.0, 340.0);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.4, 560.0);
  setUrbanBlastCameraView(out, 0);
  out.camera->updateProjectionMatrix();

  out.scene->add(fs::hemisphereLight(fs::Color(0xcce2f6u), fs::Color(0x555c4au), 0.78));
  auto sun = fs::directionalLight(fs::Color(0xffecd0u), 1.68);
  sun->position.set(64.0, 88.0, 56.0);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(4.0, 4.0, 0.0);
  out.scene->add(sun->target);
  sun->castShadow = true;
  sun->shadow.mapSize.set(2048, 2048);
  sun->shadow.bias = -0.00045;
  sun->shadow.normalBias = 0.08;
  sun->shadow.camera = fs::orthographicCamera(-74.0, 74.0, 62.0, -62.0, 4.0, 240.0);
  out.scene->add(sun);

  auto rim = fs::directionalLight(fs::Color(0x88b8f0u), 0.38);
  rim->position.set(-54.0, 34.0, -46.0);
  rim->target = sun->target;
  out.scene->add(rim);

  // Daylight Cloud Sky Dome (fog-exempt)
  fs::MaterialParams skyp{};
  skyp.map = proceduralDaylightCloudSkyTexture();
  skyp.color = fs::Color(0xffffffu);
  skyp.side = fs::Side::Double;
  skyp.depthWrite = false;
  skyp.fog = false;
  auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(380.0, 28, 16), fs::basic(skyp));
  sky_dome->position.set(0.0, 16.0, 0.0);
  out.scene->add(sky_dome);

  // Distant Rolling Horizon Hills & Industrial City Skyline Silhouettes (eliminates empty flat horizon!)
  fs::MaterialParams hill_p{};
  hill_p.color = fs::Color(0x6b7c68u);
  hill_p.shininess = 4.0;
  auto hill_mat = fs::phong(hill_p);
  const double hills[8][5] = {
      {-105.0, -78.0, 52.0, 16.0, 34.0}, {-35.0, -96.0, 62.0, 19.0, 38.0},
      {  42.0, -92.0, 58.0, 17.0, 36.0}, {112.0, -72.0, 48.0, 15.0, 32.0},
      {-115.0,  12.0, 36.0, 14.0, 56.0}, {122.0,  30.0, 38.0, 13.0, 52.0},
      { -55.0,  96.0, 60.0, 15.0, 34.0}, { 38.0,  98.0, 58.0, 14.0, 36.0},
  };
  for (int hi = 0; hi < 8; ++hi) {
    auto hm = fs::make<fs::Mesh>(fs::sphereGeometry(1.0, 14, 10), hill_mat);
    hm->position.set(hills[hi][0], -2.5, hills[hi][1]);
    hm->scale.set(hills[hi][2], hills[hi][3], hills[hi][4]);
    out.scene->add(hm);
  }
  fs::MaterialParams dist_b_p{};
  dist_b_p.color = fs::Color(0x88949eu);
  dist_b_p.map = proceduralDistantBlockFacadeTexture();
  dist_b_p.shininess = 6.0;
  auto dist_b_mat = fs::phong(dist_b_p);
  const double dist_blocks[6][5] = {
      {-68.0, -56.0, 22.0, 18.0, 11.0}, {-28.0, -64.0, 26.0, 22.0, 12.0},
      { 14.0, -62.0, 20.0, 14.0, 10.0}, { 56.0, -58.0, 24.0, 16.0, 12.0},
      {-76.0, -24.0, 16.0, 15.0, 18.0}, { 72.0, -34.0, 18.0, 12.0, 14.0},
  };
  for (int di = 0; di < 6; ++di) {
    auto db = fs::make<fs::Mesh>(fs::boxGeometry(dist_blocks[di][2], dist_blocks[di][3], dist_blocks[di][4]), dist_b_mat);
    db->position.set(dist_blocks[di][0], dist_blocks[di][3] * 0.5, dist_blocks[di][1]);
    out.scene->add(db);
  }

  // Ground Meadow + PBR Concrete Industrial Apron + 2-Lane German Boulevard + Gravel Shoulder + Rail Spur
  fs::MaterialParams gp{};
  gp.color = fs::Color(0x84916au);
  gp.map = proceduralUrbanLawnGrassTexture();
  gp.shininess = 5.0;
  auto ground = fs::make<fs::Mesh>(fs::boxGeometry(260.0, 0.5, 220.0), fs::phong(gp));
  ground->position.set(0.0, -0.25, 0.0);
  ground->receiveShadow = true;
  out.scene->add(ground);

  fs::MaterialParams apron_p{};
  apron_p.color = fs::Color(0x8c8d8au);
  apron_p.map = proceduralConcreteMasonryTexture();
  apron_p.shininess = 10.0;
  auto apron_mat = fs::phong(apron_p);
  apron_mat->patch = createArchitecturalPbrPatch(0.35, 0.88, 0.25, 0.06, 0.0);
  auto ind_apron = fs::make<fs::Mesh>(fs::boxGeometry(46.0, 0.08, 62.0), apron_mat);
  ind_apron->position.set(27.0, 0.02, 2.0);
  ind_apron->receiveShadow = true;
  out.scene->add(ind_apron);

  // Residential courtyard paved apron under 5-story apartment block
  auto res_apron = fs::make<fs::Mesh>(fs::boxGeometry(36.0, 0.07, 20.0), apron_mat);
  res_apron->position.set(-18.0, 0.015, -14.5);
  res_apron->receiveShadow = true;
  out.scene->add(res_apron);

  fs::MaterialParams rdp{};
  rdp.color = fs::Color(0x50545au);
  rdp.map = proceduralBridgeRoadwayDeckTexture();
  rdp.shininess = 14.0;
  auto road_mat = fs::phong(rdp);
  road_mat->patch = createArchitecturalPbrPatch(0.32, 0.85, 0.20, 0.08, 0.0);
  auto road = fs::make<fs::Mesh>(fs::boxGeometry(180.0, 0.09, 7.6), road_mat);
  road->position.set(0.0, 0.04, 0.0);
  road->receiveShadow = true;
  out.scene->add(road);

  for (int si = 0; si < 2; ++si) {
    auto sw = fs::make<fs::Mesh>(fs::boxGeometry(180.0, 0.14, 1.8), apron_mat);
    sw->position.set(0.0, 0.07, si == 0 ? -4.7 : 4.7);
    sw->receiveShadow = true;
    out.scene->add(sw);
  }
  // Industrial Rail Spur (2 steel rails + timber sleepers along z = -22.7)
  fs::MaterialParams rail_p{};
  rail_p.color = fs::Color(0x525860u);
  rail_p.shininess = 42.0;
  auto rail_mat = fs::phong(rail_p);
  fs::MaterialParams slp_p{};
  slp_p.color = fs::Color(0x4c3c2eu);
  slp_p.map = proceduralTimberGrainTexture();
  auto slp_mat = fs::phong(slp_p);
  for (int ri = 0; ri < 2; ++ri) {
    auto rl = fs::make<fs::Mesh>(fs::boxGeometry(66.0, 0.12, 0.12), rail_mat);
    rl->position.set(34.0, 0.10, -23.4 + ri * 1.435);
    out.scene->add(rl);
  }
  for (int sl = 0; sl < 34; ++sl) {
    auto tie = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.09, 2.35), slp_mat);
    tie->position.set(3.0 + sl * 1.85, 0.055, -22.68);
    out.scene->add(tie);
  }

  // Shared PBR architectural materials (brick variants, concrete, steel, rebar, rooms!)
  fs::MaterialParams steel_p{};
  steel_p.color = fs::Color(0x3a4652u);
  steel_p.map = proceduralBrushedMetalTexture();
  steel_p.shininess = 34.0;
  auto steel_mat = fs::phong(steel_p);

  fs::MaterialParams crane_p{};
  crane_p.color = fs::Color(0xe8a81cu);
  crane_p.shininess = 28.0;
  auto crane_mat = fs::phong(crane_p);

  fs::MaterialParams rebar_p{};
  rebar_p.color = fs::Color(0x5a4134u);  // Rusty deformed reinforcing steel bars!
  rebar_p.shininess = 26.0;
  auto rebar_mat = fs::phong(rebar_p);

  // 3 subtle fired-clay brick shades + Mikkelsen micro-relief so staggered masonry reads brick-by-brick!
  const std::uint32_t brick_hex[3] = {0x9c4c34u, 0x8b412cu, 0x7c3a28u};
  fs::MaterialPtr brick_mats[3];
  for (int bi = 0; bi < 3; ++bi) {
    fs::MaterialParams bp{};
    bp.color = fs::Color(brick_hex[bi]);
    bp.map = proceduralRedClayBrickTexture();
    bp.shininess = 8.0;
    auto bm = fs::phong(bp);
    bm->patch = createArchitecturalPbrPatch(0.55, 0.90, 0.40, 0.05, 0.10);
    brick_mats[bi] = std::move(bm);
  }

  // 1. STEEL INDUSTRIAL HALL #1 TRIANGULATED TRUSS PORTAL FRAME + YELLOW BRIDGE CRANE & OPERATOR CAB
  out.hall_frame_group = fs::make<fs::Group>();
  out.hall_frame_group->position.set(28.0, 0.0, -14.0);
  for (int fx = 0; fx <= 6; ++fx) {
    const double lx = -12.0 + fx * 4.0;
    auto col_s = fs::make<fs::Mesh>(fs::boxGeometry(0.38, 9.0, 0.42), steel_mat);
    col_s->position.set(lx, 4.5, 6.9);
    col_s->castShadow = true;
    out.hall_frame_group->add(col_s);
    auto col_n = fs::make<fs::Mesh>(fs::boxGeometry(0.38, 9.0, 0.42), steel_mat);
    col_n->position.set(lx, 4.5, -6.9);
    col_n->castShadow = true;
    out.hall_frame_group->add(col_n);
    // Horizontal lower truss chord + pitched upper roof truss chords + central king post!
    auto bot_ch = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.26, 13.8), steel_mat);
    bot_ch->position.set(lx, 8.75, 0.0);
    out.hall_frame_group->add(bot_ch);
    auto king = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 1.65, 0.22), steel_mat);
    king->position.set(lx, 9.55, 0.0);
    out.hall_frame_group->add(king);
    auto tr_s = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 0.32, 7.2), steel_mat);
    tr_s->position.set(lx, 9.55, 3.45);
    tr_s->rotation.set(0.22, 0.0, 0.0);
    out.hall_frame_group->add(tr_s);
    auto tr_n = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 0.32, 7.2), steel_mat);
    tr_n->position.set(lx, 9.55, -3.45);
    tr_n->rotation.set(-0.22, 0.0, 0.0);
    out.hall_frame_group->add(tr_n);
  }
  for (int si = 0; si < 2; ++si) {
    auto rw = fs::make<fs::Mesh>(fs::boxGeometry(24.4, 0.45, 0.36), steel_mat);
    rw->position.set(0.0, 6.8, si == 0 ? 6.5 : -6.5);
    out.hall_frame_group->add(rw);
  }
  auto crane_girder = fs::make<fs::Mesh>(fs::boxGeometry(1.15, 0.88, 13.0), crane_mat);
  crane_girder->position.set(2.5, 7.35, 0.0);
  crane_girder->castShadow = true;
  out.hall_frame_group->add(crane_girder);
  auto crane_cab = fs::make<fs::Mesh>(fs::boxGeometry(1.45, 1.55, 1.35), crane_mat);
  crane_cab->position.set(2.5, 6.15, 4.8);
  out.hall_frame_group->add(crane_cab);
  auto crane_hoist = fs::make<fs::Mesh>(fs::boxGeometry(1.4, 0.9, 1.6), steel_mat);
  crane_hoist->position.set(2.5, 6.65, -1.2);
  out.hall_frame_group->add(crane_hoist);
  out.scene->add(out.hall_frame_group);

  // 1B. HEAVY STEEL RAIL TANK CAR ON THE EASTERN RAIL SPUR (derails & rolls onto its side!)
  out.tank_car_group = fs::make<fs::Group>();
  const auto& tc = sim.tankCar();
  out.tank_car_group->position.set(tc.x, tc.y, tc.z);
  fs::MaterialParams tc_p{};
  tc_p.color = fs::Color(0x2e353cu);  // Dark industrial oil/chemical tank car steel
  tc_p.map = proceduralBrushedMetalTexture();
  tc_p.shininess = 48.0;
  auto tc_mat = fs::phong(tc_p);
  fs::MaterialParams tc_band_p{};
  tc_band_p.color = fs::Color(0xd8dcdcu);  // Crisp white industrial hazard stripe
  tc_band_p.shininess = 30.0;
  auto tc_band_mat = fs::phong(tc_band_p);
  auto tc_cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(1.42, 1.42, 9.4, 16), tc_mat);
  tc_cyl->rotation.set(0.0, 0.0, 0.5 * 3.14159265358979323846);
  tc_cyl->position.set(0.0, 0.55, 0.0);
  tc_cyl->castShadow = true;
  out.tank_car_group->add(tc_cyl);
  auto tc_band = fs::make<fs::Mesh>(fs::cylinderGeometry(1.44, 1.44, 1.4, 16), tc_band_mat);
  tc_band->rotation.set(0.0, 0.0, 0.5 * 3.14159265358979323846);
  tc_band->position.set(0.0, 0.55, 0.0);
  out.tank_car_group->add(tc_band);
  auto tc_dome = fs::make<fs::Mesh>(fs::cylinderGeometry(0.55, 0.58, 0.55, 10), tc_mat);
  tc_dome->position.set(0.0, 2.05, 0.0);
  out.tank_car_group->add(tc_dome);
  auto tc_frame = fs::make<fs::Mesh>(fs::boxGeometry(10.4, 0.36, 2.45), steel_mat);
  tc_frame->position.set(0.0, -0.92, 0.0);
  tc_frame->castShadow = true;
  out.tank_car_group->add(tc_frame);
  for (int bg = -1; bg <= 1; bg += 2) {
    auto bogie = fs::make<fs::Mesh>(fs::boxGeometry(2.1, 0.65, 2.25), steel_mat);
    bogie->position.set(bg * 3.4, -1.35, 0.0);
    out.tank_car_group->add(bogie);
  }
  out.scene->add(out.tank_car_group);

  // 2. DARK SOOT-LINED INNER FLUE OF 26 m HOLLOW SMOKESTACK (lower 3 surviving tiers, visible when upper tiers shatter!)
  fs::MaterialParams flue_p{};
  flue_p.color = fs::Color(0x161414u);
  flue_p.shininess = 4.0;
  auto flue_mat = fs::phong(flue_p);
  auto flue_core = fs::make<fs::Mesh>(fs::cylinderGeometry(1.06, 1.24, 6.4, 12), flue_mat);
  flue_core->position.set(22.0, 3.2, 12.5);
  out.scene->add(flue_core);

  // 3. INTERIOR MACHINERY & STEEL ROOF TRUSSES INSIDE BRICK WORKSHOP #2 (NO solid brick box — walls are 108 6-DOF bricks!)
  auto ws_floor = fs::make<fs::Mesh>(fs::boxGeometry(15.8, 0.16, 9.8), apron_mat);
  ws_floor->position.set(18.0, 0.08, 23.0);
  ws_floor->receiveShadow = true;
  out.scene->add(ws_floor);
  fs::MaterialParams mach_p{};
  mach_p.color = fs::Color(0x3a5860u);  // Industrial machinery teal-grey steel
  mach_p.shininess = 28.0;
  auto mach_mat = fs::phong(mach_p);
  for (int mi = 0; mi < 3; ++mi) {
    auto lathe = fs::make<fs::Mesh>(fs::boxGeometry(3.2, 1.8, 1.6), mach_mat);
    lathe->position.set(13.5 + mi * 4.4, 0.98, 23.2);
    lathe->castShadow = true;
    out.scene->add(lathe);
    auto tr = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.28, 9.6), steel_mat);
    tr->position.set(13.0 + mi * 4.8, 6.15, 23.0);
    out.scene->add(tr);
  }

  // 4. INNER TIMBER STUD FRAME OF 2-STORY SUBURBAN HOUSE (revealed when planks/tiles/rafters rip off!)
  fs::MaterialParams stud_p{};
  stud_p.color = fs::Color(0x9a754eu);
  stud_p.map = proceduralTimberGrainTexture();
  stud_p.shininess = 8.0;
  auto stud_mat = fs::phong(stud_p);
  for (int sx = 0; sx < 3; ++sx) {
    for (int sz = 0; sz < 2; ++sz) {
      auto post = fs::make<fs::Mesh>(fs::boxGeometry(0.26, 6.1, 0.26), stud_mat);
      post->position.set(-8.6 + sx * 5.6, 3.05, 12.3 + sz * 8.4);
      post->castShadow = true;
      out.scene->add(post);
    }
  }
  auto house_floor = fs::make<fs::Mesh>(fs::boxGeometry(11.6, 0.24, 8.6), stud_mat);
  house_floor->position.set(-3.0, 3.15, 16.5);
  out.scene->add(house_floor);

  // 5. PERSISTENT INNER RC SKELETON, WALLPAPERED INTERIOR ROOMS & EXPOSED REBAR OF 5-STORY APARTMENT BLOCK!
  //    NO monolithic cubes! When exterior panels/balconies/slabs blow off, you look straight into real rooms!
  fs::MaterialParams rc_col_p{};
  rc_col_p.color = fs::Color(0xa8a49cu);
  rc_col_p.map = proceduralConcreteMasonryTexture();
  rc_col_p.shininess = 10.0;
  auto rc_col_mat = fs::phong(rc_col_p);
  rc_col_mat->patch = createArchitecturalPbrPatch(0.45, 0.88, 0.35, 0.06, 0.15);

  fs::MaterialParams room_p{};
  room_p.color = fs::Color(0xd2cabcu);
  room_p.map = proceduralGdrInteriorRoomTexture();
  room_p.shininess = 6.0;
  auto room_mat = fs::phong(room_p);

  // Back North wall & West end-wall (keep enclosed background depth behind rooms!)
  auto apt_north = fs::make<fs::Mesh>(fs::boxGeometry(28.0, 15.8, 0.30), rc_col_mat);
  apt_north->position.set(-18.0, 7.9, -20.85);
  apt_north->castShadow = true;
  apt_north->receiveShadow = true;
  out.scene->add(apt_north);
  auto apt_west = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 15.8, 11.9), rc_col_mat);
  apt_west->position.set(-31.85, 7.9, -15.0);
  apt_west->castShadow = true;
  out.scene->add(apt_west);
  auto apt_base = fs::make<fs::Mesh>(fs::boxGeometry(28.4, 0.45, 12.2), rc_col_mat);
  apt_base->position.set(-18.0, 0.22, -15.0);
  out.scene->add(apt_base);

  // 5 RC structural column lines + interior wallpapered cross-partition walls between sections + exposed steel rebar!
  for (int ci = 0; ci <= 4; ++ci) {
    const double cx = -31.8 + ci * 6.95;
    for (int zi = 0; zi < 2; ++zi) {
      auto col = fs::make<fs::Mesh>(fs::boxGeometry(0.48, 15.9, 0.48), rc_col_mat);
      col->position.set(cx, 7.95, zi == 0 ? -9.25 : -20.5);
      col->castShadow = true;
      out.scene->add(col);
    }
    if (ci >= 1 && ci <= 3) {
      // Interior transverse partition wall dividing apartments (textured with real GDR room interior!)
      auto pwall = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 15.6, 11.2), room_mat);
      pwall->position.set(cx, 7.8, -15.0);
      pwall->receiveShadow = true;
      out.scene->add(pwall);
    }
  }
  // Longitudinal interior corridor wall (creates realistic room depth behind South windows!)
  auto corr_wall = fs::make<fs::Mesh>(fs::boxGeometry(27.4, 15.6, 0.22), room_mat);
  corr_wall->position.set(-18.0, 7.8, -15.6);
  corr_wall->receiveShadow = true;
  out.scene->add(corr_wall);

  // Exposed bent steel rebar stubs along the East column line & floor joints (revealed when East panels rip off!)
  for (int fl = 0; fl < 5; ++fl) {
    const double ry = fl * 3.16 + 3.04;
    for (int rb = 0; rb < 4; ++rb) {
      auto rod = fs::make<fs::Mesh>(fs::cylinderGeometry(0.03, 0.03, 1.35, 5), rebar_mat);
      rod->position.set(-4.15, ry + 0.05 * (rb % 2), -10.5 - rb * 2.8);
      rod->rotation.set(0.18 * (rb - 1.5), 0.0, 1.38 + 0.14 * rb);
      out.scene->add(rod);
    }
  }

  // 6. 92 DETACHABLE 6-DOF SHEETS, TILES, PLANKS, RAFTERS & PARAPETS
  fs::MaterialParams sheet_wall_p{};
  sheet_wall_p.color = fs::Color(0x6e8092u);
  sheet_wall_p.map = proceduralBrushedMetalTexture();
  sheet_wall_p.shininess = 30.0;
  auto sheet_wall_mat = fs::phong(sheet_wall_p);

  fs::MaterialParams sheet_roof_p{};
  sheet_roof_p.color = fs::Color(0x566470u);
  sheet_roof_p.map = proceduralBrushedMetalTexture();
  sheet_roof_p.shininess = 24.0;
  auto sheet_roof_mat = fs::phong(sheet_roof_p);

  fs::MaterialParams timber_wall_p{};
  timber_wall_p.color = fs::Color(0xd2bf98u);
  timber_wall_p.map = proceduralTimberGrainTexture();
  timber_wall_p.shininess = 8.0;
  auto timber_wall_mat = fs::phong(timber_wall_p);

  fs::MaterialParams timber_roof_p{};
  timber_roof_p.color = fs::Color(0x9a4632u);
  timber_roof_p.map = proceduralRedClayBrickTexture();
  timber_roof_p.shininess = 10.0;
  auto timber_roof_mat = fs::phong(timber_roof_p);

  fs::MaterialParams parapet_p{};
  parapet_p.color = fs::Color(0xaba79eu);
  parapet_p.map = proceduralPrecastPanelTexture();
  parapet_p.shininess = 10.0;
  auto parapet_mat = fs::phong(parapet_p);

  for (const auto& pan : sim.panels()) {
    fs::MaterialPtr mat = sheet_wall_mat;
    if (pan.group == 1 || pan.group == 2) mat = sheet_roof_mat;
    else if (pan.group == 3) mat = timber_wall_mat;
    else if (pan.group == 4) mat = timber_roof_mat;
    else if (pan.group == 5) mat = parapet_mat;
    else if (pan.group == 6) mat = stud_mat;
    auto m = fs::make<fs::Mesh>(fs::boxGeometry(pan.hx * 2.0, pan.hy * 2.0, pan.hz * 2.0), mat);
    m->position.set(pan.x, pan.y, pan.z);
    m->rotation.set(pan.rx, pan.ry, pan.rz);
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.panel_meshes.push_back(std::move(m));
  }

  // 7. ALL ~284 INDIVIDUAL 6-DOF BRICK BLOCKS, HOLLOW CHIMNEY ARCS, PRECAST PANELS, BALCONIES & SLABS!
  fs::MaterialParams chim_red_p{};
  chim_red_p.color = fs::Color(0xb63b28u);
  chim_red_p.map = proceduralRedClayBrickTexture();
  chim_red_p.shininess = 8.0;
  auto chim_red_mat = fs::phong(chim_red_p);
  chim_red_mat->patch = createArchitecturalPbrPatch(0.50, 0.88, 0.35, 0.05, 0.08);

  fs::MaterialParams chim_wht_p{};
  chim_wht_p.color = fs::Color(0xd8d5ceu);
  chim_wht_p.map = proceduralConcreteMasonryTexture();
  chim_wht_p.shininess = 8.0;
  auto chim_wht_mat = fs::phong(chim_wht_p);

  fs::MaterialParams apt_p{};
  apt_p.color = fs::Color(0xcbc4b4u);
  apt_p.map = proceduralGdrPlattenbauTexture();
  apt_p.shininess = 10.0;
  auto apt_mat = fs::phong(apt_p);
  apt_mat->patch = createArchitecturalPbrPatch(0.48, 0.86, 0.35, 0.06, 0.08);

  fs::MaterialParams balc_p{};
  balc_p.color = fs::Color(0xa6a39cu);
  balc_p.map = proceduralConcreteMasonryTexture();
  balc_p.shininess = 8.0;
  auto balc_mat = fs::phong(balc_p);

  for (const auto& blk : sim.masonry()) {
    auto grp = fs::make<fs::Group>();
    grp->position.set(blk.x, blk.y, blk.z);
    grp->rotation.set(blk.rx, blk.ry, blk.rz);
    if (blk.kind == 0) {
      // Individual hollow-core smokestack curved brick arc segment!
      auto mat = (blk.variant == 1) ? chim_red_mat : ((blk.variant == 2) ? chim_wht_mat : brick_mats[blk.section % 3]);
      auto seg = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, blk.hy * 2.0, blk.hz * 2.0), mat);
      seg->castShadow = true;
      seg->receiveShadow = true;
      grp->add(seg);
    } else if (blk.kind == 1 || blk.kind == 5 || blk.kind == 6) {
      // Staggered red-brick masonry wall block (Workshop #2 / Timber stove chimney / Hall plinth)
      auto bm = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, blk.hy * 2.0, blk.hz * 2.0), brick_mats[blk.variant % 3]);
      bm->castShadow = true;
      bm->receiveShadow = true;
      grp->add(bm);
    } else if (blk.kind == 2) {
      // Individual precast exterior apartment wall panel / spandrel / window pier / East gable panel!
      auto pm = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, blk.hy * 2.0, blk.hz * 2.0), apt_mat);
      pm->castShadow = true;
      pm->receiveShadow = true;
      grp->add(pm);
    } else if (blk.kind == 3) {
      // Individual reinforced concrete floor/ceiling slab + exposed steel rebar edge stubs!
      auto sm = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, blk.hy * 2.0, blk.hz * 2.0), rc_col_mat);
      sm->castShadow = true;
      sm->receiveShadow = true;
      grp->add(sm);
    } else {
      // Cantilevered concrete balcony slab + dark metal railing!
      auto bm = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, blk.hy * 2.0, blk.hz * 2.0), balc_mat);
      bm->castShadow = true;
      grp->add(bm);
      auto rail = fs::make<fs::Mesh>(fs::boxGeometry(blk.hx * 2.0, 0.92, 0.08), steel_mat);
      rail->position.set(0.0, 0.50, blk.hz - 0.05);
      grp->add(rail);
    }
    out.scene->add(grp);
    out.masonry_groups.push_back(std::move(grp));
  }

  // 8. 55 INDIVIDUAL ARCHITECTURAL GLASS WINDOWS (vanish cleanly on shatter revealing real rooms inside!)
  fs::MaterialParams win_p{};
  win_p.color = fs::Color(0x88bcdcu);
  win_p.map = proceduralWindowSkyReflectionTexture(false, false);
  win_p.shininess = 90.0;
  win_p.specular = fs::Color(0xd8f0ffu);
  auto win_mat = fs::phong(win_p);

  for (const auto& w : sim.windows()) {
    auto pane = fs::make<fs::Mesh>(fs::planeGeometry(w.w, w.h), win_mat);
    const double n_off = (w.normal_x > 0.5) ? 0.14 : 0.0;
    const double z_off = (w.normal_x == 0.0) ? ((w.building == 2) ? -0.14 : 0.14) : 0.0;
    pane->position.set(w.x + n_off, w.y, w.z + z_off);
    pane->rotation.set(0.0, w.yaw_rad + (w.building == 2 ? 3.14159 : 0.0), 0.0);
    out.scene->add(pane);
    out.window_meshes.push_back(std::move(pane));
  }

  // 9. 2 TALL STEEL CHEMICAL SILOS (PBR brushed metal + welded seam rings)
  fs::MaterialParams silo_p{};
  silo_p.color = fs::Color(0xb6bec6u);
  silo_p.map = proceduralBrushedMetalTexture();
  silo_p.shininess = 55.0;
  silo_p.specular = fs::Color(0xdce6f0u);
  auto silo_mat = fs::phong(silo_p);
  silo_mat->patch = createArchitecturalPbrPatch(0.28, 0.45, 0.18, 0.24, 0.0);
  for (const auto& s : sim.silos()) {
    auto sg = fs::make<fs::Group>();
    sg->position.set(s.x, 0.0, s.z);
    auto body = fs::make<fs::Mesh>(fs::cylinderGeometry(s.radius_m, s.radius_m, s.height_m, 18), silo_mat);
    body->position.set(0.0, s.height_m * 0.5, 0.0);
    body->castShadow = true;
    body->receiveShadow = true;
    sg->add(body);
    auto dome = fs::make<fs::Mesh>(fs::sphereGeometry(s.radius_m * 0.98, 16, 8), silo_mat);
    dome->position.set(0.0, s.height_m, 0.0);
    dome->scale.set(1.0, 0.36, 1.0);
    sg->add(dome);
    out.scene->add(sg);
    out.silo_groups.push_back(std::move(sg));
  }

  // 10. OPEN 4-LEG STEEL LATTICE HV TRANSMISSION PYLON & 8 STREETLAMPS
  fs::MaterialParams ins_p{};
  ins_p.color = fs::Color(0xdce6f0u);
  ins_p.shininess = 60.0;
  auto ins_mat = fs::phong(ins_p);
  for (const auto& pl : sim.poles()) {
    auto pg = fs::make<fs::Group>();
    pg->position.set(pl.x, 0.0, pl.z);
    if (pl.kind == 0) {
      const double h = pl.height_m;
      const double leg_dx[4] = {-1.0, 1.0, -1.0, 1.0};
      const double leg_dz[4] = {-1.0, -1.0, 1.0, 1.0};
      for (int li = 0; li < 4; ++li) {
        auto leg = fs::make<fs::Mesh>(fs::boxGeometry(0.18, h * 1.01, 0.18), steel_mat);
        leg->position.set(leg_dx[li] * 0.95, h * 0.5, leg_dz[li] * 0.95);
        leg->rotation.set(-leg_dz[li] * 0.075, 0.0, leg_dx[li] * 0.075);
        leg->castShadow = true;
        pg->add(leg);
      }
      for (int tier = 1; tier <= 5; ++tier) {
        const double ty = h * (0.16 * tier);
        const double w = 2.9 - 0.38 * tier;
        auto h1 = fs::make<fs::Mesh>(fs::boxGeometry(w, 0.12, 0.12), steel_mat);
        h1->position.set(0.0, ty,  w * 0.5); pg->add(h1);
        auto h2 = fs::make<fs::Mesh>(fs::boxGeometry(w, 0.12, 0.12), steel_mat);
        h2->position.set(0.0, ty, -w * 0.5); pg->add(h2);
        auto h3 = fs::make<fs::Mesh>(fs::boxGeometry(0.12, 0.12, w), steel_mat);
        h3->position.set( w * 0.5, ty, 0.0); pg->add(h3);
        auto h4 = fs::make<fs::Mesh>(fs::boxGeometry(0.12, 0.12, w), steel_mat);
        h4->position.set(-w * 0.5, ty, 0.0); pg->add(h4);
      }
      for (int ca = 0; ca < 2; ++ca) {
        const double arm_len = 8.4 - ca * 1.8;
        const double arm_y = h * (0.72 + ca * 0.18);
        auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.34, arm_len), steel_mat);
        arm->position.set(0.0, arm_y, 0.0);
        arm->castShadow = true;
        pg->add(arm);
        for (int sgn = -1; sgn <= 1; sgn += 2) {
          auto ins = fs::make<fs::Mesh>(fs::cylinderGeometry(0.14, 0.14, 1.05, 6), ins_mat);
          ins->position.set(0.0, arm_y - 0.65, sgn * (arm_len * 0.46));
          pg->add(ins);
        }
      }
    } else {
      auto shaft = fs::make<fs::Mesh>(fs::cylinderGeometry(0.06, 0.11, pl.height_m, 6), steel_mat);
      shaft->position.set(0.0, pl.height_m * 0.5, 0.0);
      shaft->castShadow = true;
      pg->add(shaft);
      auto head = fs::make<fs::Mesh>(fs::boxGeometry(0.35, 0.16, 1.15), crane_mat);
      head->position.set(0.0, pl.height_m, pl.z < 0.0 ? 0.50 : -0.50);
      pg->add(head);
    }
    out.scene->add(pg);
    out.pole_groups.push_back(std::move(pg));
  }

  // 11. 16 GENUINE DRIVESIM HIGH+ CC0 GLB TREES
  out.trees_group = fs::make<fs::Group>();
  out.scene->add(out.trees_group);
  populateDriveSimBlastTreeList(*out.trees_group, out.tree_units, out.built_glb_mask, sim.trees());

  // 12. ADVANCING EAST -> WEST MACH WAVEFRONT WALL + SOFT ATMOSPHERIC EAST HORIZON FLASH & SMOKE VEIL!
  out.east_mach_wall_mesh = fs::make<fs::Mesh>(
      fs::planeGeometry(94.0, 42.0, 26, 12),
      createEastMachWallMaterial(out.mach_wall_time, out.mach_wall_intensity, "urban_east_mach_wall"));
  out.east_mach_wall_mesh->rotation.set(0.0, 0.5 * 3.14159265358979323846, 0.0);
  out.east_mach_wall_mesh->position.set(66.0, 21.0, 0.0);
  out.east_mach_wall_mesh->visible = false;
  out.scene->add(out.east_mach_wall_mesh);

  out.east_horizon_glow_mesh = fs::make<fs::Mesh>(
      fs::planeGeometry(160.0, 82.0, 8, 6),
      createEastHorizonAtmosphereMaterial(out.horizon_glow_time, out.horizon_glow_heat, "urban_east_horizon_veil"));
  out.east_horizon_glow_mesh->rotation.set(0.0, -0.45 * 3.14159265358979323846, 0.0);
  out.east_horizon_glow_mesh->position.set(92.0, 34.0, -18.0);
  out.east_horizon_glow_mesh->visible = false;
  out.scene->add(out.east_horizon_glow_mesh);

  // 13. DEBRIS POOLS: 140 Individual Flying Red Bricks + 100 Concrete Rubble Chunks + 40 Branches
  //     + 200 Sunlit Leaves + 64 Wood Splinters + 48 Dark Bark Slabs + 140 Glittering Glass Shards!
  auto torn_leaf_tex = proceduralTornLeafClusterTexture();
  buildTornBranchPool(*out.scene, out.torn_branch_units, 40, torn_leaf_tex);

  auto brick_geo = fs::boxGeometry(0.42, 0.22, 0.24);
  for (int i = 0; i < 140; ++i) {
    auto bm = fs::make<fs::Mesh>(brick_geo, brick_mats[i % 3]);
    bm->visible = false;
    bm->castShadow = true;
    out.scene->add(bm);
    out.brick_debris_meshes.push_back(std::move(bm));
  }

  auto conc_geo = fs::boxGeometry(0.48, 0.34, 0.38);
  for (int i = 0; i < 100; ++i) {
    auto cm = fs::make<fs::Mesh>(conc_geo, (i % 2 == 0) ? rc_col_mat : balc_mat);
    cm->visible = false;
    cm->castShadow = true;
    out.scene->add(cm);
    out.concrete_debris_meshes.push_back(std::move(cm));
  }

  auto leaf_quad = fs::planeGeometry(0.76, 0.76);
  for (int i = 0; i < 200; ++i) {
    fs::MaterialParams lmp{};
    lmp.color = fs::Color((i % 3 == 0) ? 0xe4f0c8u : ((i % 3 == 1) ? 0xf2f8d8u : 0xcce0a4u));
    lmp.emissive = fs::Color(0x2c4018u);
    lmp.emissiveIntensity = 0.32;
    lmp.map = torn_leaf_tex;
    lmp.alphaTest = 0.40;
    lmp.side = fs::Side::Double;
    lmp.shininess = 6.0;
    lmp.specular = fs::Color(0x10140cu);
    auto lm = fs::make<fs::Mesh>(leaf_quad, fs::phong(lmp));
    lm->visible = false;
    out.scene->add(lm);
    out.leaf_meshes.push_back(std::move(lm));
  }

  auto spl_geo = fs::boxGeometry(0.11, 1.22, 0.07);
  fs::MaterialParams spl_p{};
  spl_p.color = fs::Color(0xe6cc9cu);
  spl_p.map = proceduralTimberGrainTexture();
  spl_p.shininess = 12.0;
  auto spl_mat = fs::phong(spl_p);
  for (int i = 0; i < 64; ++i) {
    auto sm = fs::make<fs::Mesh>(spl_geo, spl_mat);
    sm->visible = false;
    out.scene->add(sm);
    out.splinter_meshes.push_back(std::move(sm));
  }

  auto bark_geo = fs::boxGeometry(0.24, 0.72, 0.055);
  fs::MaterialParams bk_p{};
  bk_p.color = fs::Color(0x463526u);
  bk_p.map = proceduralTimberGrainTexture();
  bk_p.shininess = 6.0;
  auto bk_mat = fs::phong(bk_p);
  for (int i = 0; i < 48; ++i) {
    auto bm = fs::make<fs::Mesh>(bark_geo, bk_mat);
    bm->visible = false;
    out.scene->add(bm);
    out.bark_shard_meshes.push_back(std::move(bm));
  }

  auto gls_geo = fs::planeGeometry(0.46, 0.34);
  fs::MaterialParams gls_p{};
  gls_p.color = fs::Color(0xd8f2ffu);
  gls_p.emissive = fs::Color(0x5288aau);
  gls_p.emissiveIntensity = 0.45;
  gls_p.side = fs::Side::Double;
  gls_p.shininess = 110.0;
  auto gls_mat = fs::phong(gls_p);
  for (int i = 0; i < 140; ++i) {
    auto gm = fs::make<fs::Mesh>(gls_geo, gls_mat);
    gm->visible = false;
    out.scene->add(gm);
    out.glass_shard_meshes.push_back(std::move(gm));
  }

  auto d_geo = fs::make<fs::BufferGeometry>();
  d_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -50.0f, 0.0f}, 3));
  d_geo->setAttribute("color", fs::attr(std::vector<float>{0.65f, 0.58f, 0.48f}, 3));
  out.dust_cloud = fs::make<fs::Points>(d_geo, createVolumetricPlumeMaterial(64.0, false, "urban_blast_dust"));
  out.dust_cloud->visible = false;
  out.scene->add(out.dust_cloud);

  auto s_geo = fs::make<fs::BufferGeometry>();
  s_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -50.0f, 0.0f}, 3));
  s_geo->setAttribute("color", fs::attr(std::vector<float>{0.75f, 0.90f, 1.0f}, 3));
  out.spark_cloud = fs::make<fs::Points>(s_geo, createVolumetricPlumeMaterial(16.0, true, "urban_pylon_sparks"));
  out.spark_cloud->visible = false;
  out.scene->add(out.spark_cloud);

  syncUrbanBlastWave3DPEScene(out, sim);
  return out;
}

void syncUrbanBlastWave3DPEScene(UrbanBlastWavePeScene& pe_scene, const UrbanBlastWave3DSolver& sim) {
  const auto& sum = sim.lastSummary();
  const int cur_mask = driveSimTreeGlbLoadedMask();
  if (cur_mask != pe_scene.built_glb_mask || pe_scene.tree_units.size() != sim.trees().size()) {
    if (pe_scene.trees_group) {
      populateDriveSimBlastTreeList(*pe_scene.trees_group, pe_scene.tree_units, pe_scene.built_glb_mask, sim.trees());
    }
  }

  if (pe_scene.east_mach_wall_mesh) {
    const bool active = (sum.blast_phase >= 1 && sum.wavefront_x_m > -72.0 && sum.wavefront_x_m < 68.0);
    pe_scene.east_mach_wall_mesh->visible = active;
    if (active) {
      pe_scene.east_mach_wall_mesh->position.set(sum.wavefront_x_m, 21.0, 0.0);
      if (pe_scene.mach_wall_time) pe_scene.mach_wall_time->value = sum.sim_time_s;
      if (pe_scene.mach_wall_intensity) {
        const double fade = std::clamp((sum.wavefront_x_m + 72.0) / 36.0, 0.12, 1.0);
        pe_scene.mach_wall_intensity->value = 0.86 * fade;
      }
    }
  }
  if (pe_scene.east_horizon_glow_mesh) {
    const bool glow_vis = (sum.blast_phase >= 1 && sum.blast_age_s < 7.5);
    pe_scene.east_horizon_glow_mesh->visible = glow_vis;
    if (glow_vis) {
      if (pe_scene.horizon_glow_time) pe_scene.horizon_glow_time->value = sum.sim_time_s;
      if (pe_scene.horizon_glow_heat) {
        pe_scene.horizon_glow_heat->value = std::clamp(1.25 - sum.blast_age_s * 0.22, 0.16, 1.25);
      }
    }
  }

  if (pe_scene.hall_frame_group) {
    pe_scene.hall_frame_group->rotation.set(0.0, 0.0, sum.hall_frame_sway_rad);
  }
  if (pe_scene.tank_car_group) {
    const auto& tc = sim.tankCar();
    pe_scene.tank_car_group->position.set(tc.x, tc.y, tc.z);
    pe_scene.tank_car_group->rotation.set(tc.roll_rad, tc.yaw_rad, 0.0);
  }

  const auto& pans = sim.panels();
  for (std::size_t i = 0; i < pe_scene.panel_meshes.size() && i < pans.size(); ++i) {
    auto& m = pe_scene.panel_meshes[i];
    if (!m) continue;
    m->position.set(pans[i].x, pans[i].y, pans[i].z);
    m->rotation.set(pans[i].rx, pans[i].ry, pans[i].rz);
    // Corrugated steel panels visually crumple/buckle once ripped loose!
    if (pans[i].detached && (pans[i].group == 0 || pans[i].group == 1)) {
      const double cr = pans[i].crumple;
      m->scale.set(1.0 - 0.18 * cr, 1.0 - 0.12 * cr, 1.0 + 0.35 * cr);
    } else {
      m->scale.set(1.0, 1.0, 1.0);
    }
  }

  const auto& blks = sim.masonry();
  for (std::size_t i = 0; i < pe_scene.masonry_groups.size() && i < blks.size(); ++i) {
    auto& g = pe_scene.masonry_groups[i];
    if (!g) continue;
    g->position.set(blks[i].x, blks[i].y, blks[i].z);
    g->rotation.set(blks[i].rx, blks[i].ry, blks[i].rz);
  }

  const auto& wins = sim.windows();
  for (std::size_t i = 0; i < pe_scene.window_meshes.size() && i < wins.size(); ++i) {
    if (pe_scene.window_meshes[i]) pe_scene.window_meshes[i]->visible = !wins[i].shattered;
  }

  const auto& silos = sim.silos();
  for (std::size_t i = 0; i < pe_scene.silo_groups.size() && i < silos.size(); ++i) {
    auto& sg = pe_scene.silo_groups[i];
    if (!sg) continue;
    sg->position.set(silos[i].x - 0.55 * silos[i].dent_east, 0.0, silos[i].z);
    sg->scale.set(1.0 - 0.34 * silos[i].dent_east, 1.0, 1.0 + 0.14 * silos[i].dent_east);
    sg->rotation.set(0.0, 0.0, silos[i].tilt_west_rad);
  }

  const auto& pls = sim.poles();
  for (std::size_t i = 0; i < pe_scene.pole_groups.size() && i < pls.size(); ++i) {
    if (pe_scene.pole_groups[i]) pe_scene.pole_groups[i]->rotation.set(0.0, 0.0, pls[i].bend_rad);
  }

  const auto& trs = sim.trees();
  for (std::size_t i = 0; i < pe_scene.tree_units.size() && i < trs.size(); ++i) {
    auto& unit = pe_scene.tree_units[i];
    const auto& tr = trs[i];
    const double cy = std::cos(tr.yaw_rad), sy = std::sin(tr.yaw_rad);
    const double loc_dx = tr.blast_dir_x * cy - tr.blast_dir_z * sy;
    const double loc_dz = tr.blast_dir_x * sy + tr.blast_dir_z * cy;
    const double inv_h = 1.0 / std::max(0.5, unit.model_height);
    const double snap_h = (tr.failure == TreeFailureState::SnappedMidTrunk) ? tr.snap_height_norm : -1.0;

    unit.root_group->position.set(tr.x, 0.0, tr.z);
    unit.root_group->rotation.set(0.0, tr.yaw_rad, 0.0);
    for (auto& h : unit.lower_handles) {
      h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, tr.bend_rad, tr.crown_whip_rad);
      h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp, sum.sim_time_s);
      h.u_blast_c->value = fs::Vector4(snap_h, 0.0, tr.leaf_keep, tr.scorch);
      if (h.u_blast_d) h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
    }
    if (tr.failure == TreeFailureState::SnappedMidTrunk && !unit.upper_handles.empty()) {
      unit.upper_group->visible = true;
      unit.upper_group->position.set(tr.upper_x, tr.upper_y, tr.upper_z);
      unit.upper_group->rotation.set(tr.upper_rx, tr.yaw_rad + tr.upper_ry, tr.upper_rz);
      for (auto& h : unit.upper_handles) {
        h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, 0.15 * tr.crown_whip_rad, 0.0);
        h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp * 0.7, sum.sim_time_s);
        h.u_blast_c->value = fs::Vector4(snap_h, 1.0, tr.leaf_keep, tr.scorch);
        if (h.u_blast_d) h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
      }
      if (unit.splinter_stump) {
        unit.splinter_stump->visible = true;
        unit.splinter_stump->position.set(tr.x, tr.height_m * tr.snap_height_norm, tr.z);
        const double sc = std::clamp(tr.trunk_diam_m / 0.45, 0.55, 1.35);
        unit.splinter_stump->scale.set(sc, sc, sc);
      }
    } else {
      unit.upper_group->visible = false;
      if (unit.splinter_stump) unit.splinter_stump->visible = false;
    }
  }

  const auto& brs = sim.branches();
  for (std::size_t bi = 0; bi < pe_scene.torn_branch_units.size(); ++bi) {
    auto& bru = pe_scene.torn_branch_units[bi];
    if (!bru.group) continue;
    if (bi < brs.size()) {
      const auto& br = brs[bi];
      bru.group->visible = true;
      bru.group->position.set(br.x, br.y, br.z);
      bru.group->rotation.set(br.rx, br.ry, br.rz);
      const double ls = std::clamp(br.length_m, 1.1, 3.2);
      const double rs = std::clamp(br.radius_m / 0.085, 0.65, 1.30);
      bru.group->scale.set(rs * 0.95, ls, rs * 0.95);
      const std::size_t keep_cards = static_cast<std::size_t>(std::round(br.leaf_frac * static_cast<double>(bru.foliage_cards.size())));
      for (std::size_t ci = 0; ci < bru.foliage_cards.size(); ++ci) {
        if (bru.foliage_cards[ci]) bru.foliage_cards[ci]->visible = (ci < keep_cards);
      }
    } else {
      bru.group->visible = false;
    }
  }

  const auto& pts = sim.particles();
  std::size_t li = 0, si = 0, bi = 0, gi = 0, brki = 0, coni = 0;
  std::vector<float> dp, dc, sp, sc;
  for (const auto& p : pts) {
    if (p.kind == 0 && li < pe_scene.leaf_meshes.size()) {
      auto& m = pe_scene.leaf_meshes[li++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      const double lsc = p.scale * 1.48;
      m->scale.set(lsc * 1.15, lsc * 0.88, lsc);
    } else if (p.kind == 1 && si < pe_scene.splinter_meshes.size()) {
      auto& m = pe_scene.splinter_meshes[si++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 0.85, p.scale * 1.75, p.scale * 0.85);
    } else if (p.kind == 4 && bi < pe_scene.bark_shard_meshes.size()) {
      auto& m = pe_scene.bark_shard_meshes[bi++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 1.15, p.scale * 1.35, p.scale);
    } else if (p.kind == 3 && gi < pe_scene.glass_shard_meshes.size()) {
      auto& m = pe_scene.glass_shard_meshes[gi++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 1.4, p.scale * 1.4, p.scale);
    } else if (p.kind == 6 && brki < pe_scene.brick_debris_meshes.size()) {
      auto& m = pe_scene.brick_debris_meshes[brki++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 1.1, p.scale * 0.9, p.scale);
    } else if (p.kind == 7 && coni < pe_scene.concrete_debris_meshes.size()) {
      auto& m = pe_scene.concrete_debris_meshes[coni++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 1.25, p.scale * 0.95, p.scale * 1.15);
    } else if (p.kind == 2) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.14, 0.88));
      dp.push_back(static_cast<float>(p.x));
      dp.push_back(static_cast<float>(p.y));
      dp.push_back(static_cast<float>(p.z));
      if (p.dust_mat == 1) {
        // Warm terracotta red-brick pulverization dust!
        dc.push_back(0.68f * fade);
        dc.push_back(0.38f * fade);
        dc.push_back(0.27f * fade);
      } else if (p.dust_mat == 2) {
        // Pale grey-beige reinforced concrete pulverization dust!
        dc.push_back(0.68f * fade);
        dc.push_back(0.66f * fade);
        dc.push_back(0.61f * fade);
      } else {
        // Warm earthy tan Mach ground-skirt dust!
        dc.push_back(0.62f * fade);
        dc.push_back(0.54f * fade);
        dc.push_back(0.42f * fade);
      }
    } else if (p.kind == 5) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.10, 1.0));
      sp.push_back(static_cast<float>(p.x));
      sp.push_back(static_cast<float>(p.y));
      sp.push_back(static_cast<float>(p.z));
      sc.push_back(0.70f * fade);
      sc.push_back(0.92f * fade);
      sc.push_back(1.00f * fade);
    }
  }
  for (; li < pe_scene.leaf_meshes.size(); ++li) pe_scene.leaf_meshes[li]->visible = false;
  for (; si < pe_scene.splinter_meshes.size(); ++si) pe_scene.splinter_meshes[si]->visible = false;
  for (; bi < pe_scene.bark_shard_meshes.size(); ++bi) pe_scene.bark_shard_meshes[bi]->visible = false;
  for (; gi < pe_scene.glass_shard_meshes.size(); ++gi) pe_scene.glass_shard_meshes[gi]->visible = false;
  for (; brki < pe_scene.brick_debris_meshes.size(); ++brki) pe_scene.brick_debris_meshes[brki]->visible = false;
  for (; coni < pe_scene.concrete_debris_meshes.size(); ++coni) pe_scene.concrete_debris_meshes[coni]->visible = false;

  if (pe_scene.dust_cloud && pe_scene.dust_cloud->geometry) {
    if (!dp.empty()) {
      pe_scene.dust_cloud->geometry->setAttribute("position", fs::attr(std::move(dp), 3));
      pe_scene.dust_cloud->geometry->setAttribute("color", fs::attr(std::move(dc), 3));
      pe_scene.dust_cloud->geometry->computeBoundingSphere();
      pe_scene.dust_cloud->visible = true;
    } else {
      pe_scene.dust_cloud->visible = false;
    }
  }
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    if (!sp.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sc), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// =================================================================================================
// Scene 95 (Tab #51): Powerful Underground Explosion — 3D Geological Cutaway, Cratering & Subsidence!
//   - Dynamic 56x56 split terrain heightfield (rear z<=0 always visible; front z>=0 in Full 360 View!)
//   - Live 56x30 vertical geological cutaway wall on z=0 (4 folded strata, recessed molten cavity,
//     crushed/fractured halos, chimney shaft, live propagating compressive P-wave & shear S-wave rings!)
//   - Volumetric incandescent molten cavity core + vertical emplacement shaft + drilling derrick
//   - 188 faceted 6-DOF Newtonian rock boulders, spall bedrock slabs & underground chimney blocks
//   - 2 concrete instrumentation bunkers, 4 seismic masts, 14 DriveSim High+ GLB trees, radial base surge!
// =================================================================================================
namespace {

std::shared_ptr<fs::BufferGeometry> makeFacetedRockBoulderGeometry(int seed) {
  auto geo = fs::sphereGeometry(1.0, 7, 5);
  const auto pos_attr = geo->getAttribute("position");
  if (pos_attr && pos_attr->count() > 0) {
    const std::size_t nv = pos_attr->count();
    std::vector<float> out_pos(nv * 3u);
    for (std::size_t i = 0; i < nv; ++i) {
      const float vx = static_cast<float>(pos_attr->getX(i));
      const float vy = static_cast<float>(pos_attr->getY(i));
      const float vz = static_cast<float>(pos_attr->getZ(i));
      // Deterministic rock facet cragginess keyed by direction (preserves closed watertight seam!)
      const float n1 = std::sin(vx * 3.7f + static_cast<float>(seed) * 1.13f) *
                       std::cos(vy * 4.3f - vz * 2.9f);
      const float n2 = std::cos(vz * 5.1f + vx * 3.1f + static_cast<float>(seed) * 0.71f);
      const float r = 0.84f + 0.19f * n1 + 0.11f * n2;
      out_pos[i * 3u + 0u] = vx * r;
      out_pos[i * 3u + 1u] = vy * r;
      out_pos[i * 3u + 2u] = vz * r;
    }
    geo->setAttribute("position", fs::attr(std::move(out_pos), 3));
    geo->computeVertexNormals();
    geo->computeBoundingSphere();
  }
  return geo;
}

void buildTerrainHalfGridGeometry(const std::shared_ptr<fs::BufferGeometry>& geo,
                                  const UndergroundBlast3DSolver& sim,
                                  bool rear_half) {
  constexpr int N = UndergroundBlast3DSolver::kGridN;
  const int iz_start = rear_half ? 0 : (N / 2 - 1);
  const int iz_end = rear_half ? (N / 2 - 1) : (N - 1);
  const int nz = iz_end - iz_start + 1;
  const double half = UndergroundBlast3DSolver::kHalfExtentM;
  const double step_m = (2.0 * half) / static_cast<double>(N - 1);
  const auto& hg = sim.terrainHeightGrid();
  const auto& dep = sim.ejectaDepositGrid();
  const auto& sum = sim.lastSummary();
  const auto rock = sim.config().rock;

  // Base undisturbed steppe biome palette by geology
  float br = 0.44f, bg = 0.47f, bb = 0.34f;
  float er = 0.62f, eg = 0.48f, eb = 0.34f;  // Overturned ejecta blanket color
  float cr = 0.34f, cg = 0.27f, cb = 0.22f;  // Crushed inner crater floor color
  if (rock == UndergroundRockType::HardGranite) {
    br = 0.43f; bg = 0.45f; bb = 0.38f;
    er = 0.50f; eg = 0.49f; eb = 0.47f;
    cr = 0.26f; cg = 0.26f; cb = 0.27f;
  } else if (rock == UndergroundRockType::LayeredLimestone) {
    br = 0.50f; bg = 0.49f; bb = 0.39f;
    er = 0.68f; eg = 0.64f; eb = 0.55f;
    cr = 0.40f; cg = 0.37f; cb = 0.32f;
  } else if (rock == UndergroundRockType::WetClay) {
    br = 0.36f; bg = 0.44f; bb = 0.28f;
    er = 0.44f; eg = 0.34f; eb = 0.24f;
    cr = 0.22f; cg = 0.18f; cb = 0.14f;
  }

  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(N * nz * 3));
  nrm.reserve(static_cast<std::size_t>(N * nz * 3));
  col.reserve(static_cast<std::size_t>(N * nz * 3));

  const double ra = std::max(8.0, sum.crater_radius_m > 1.0 ? sum.crater_radius_m : 32.0);
  for (int j = 0; j < nz; ++j) {
    const int iz = iz_start + j;
    // Clamp the cutaway seam row cleanly to z = 0.0 so terrain meets the cutaway wall with ZERO seam gap!
    const double z = ((rear_half && iz == iz_end) || (!rear_half && iz == iz_start))
                         ? 0.0
                         : (-half + static_cast<double>(iz) * step_m);
    for (int ix = 0; ix < N; ++ix) {
      const double x = -half + static_cast<double>(ix) * step_m;
      const double y = hg[static_cast<std::size_t>(iz * N + ix)];
      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(y));
      pos.push_back(static_cast<float>(z));

      // Central-difference smooth terrain normal
      const int ix0 = std::max(0, ix - 1), ix1 = std::min(N - 1, ix + 1);
      const int iz0 = std::max(0, iz - 1), iz1 = std::min(N - 1, iz + 1);
      const double dx_h = (hg[static_cast<std::size_t>(iz * N + ix1)] - hg[static_cast<std::size_t>(iz * N + ix0)]) /
                          std::max(0.5, static_cast<double>(ix1 - ix0) * step_m);
      const double dz_h = (hg[static_cast<std::size_t>(iz1 * N + ix)] - hg[static_cast<std::size_t>(iz0 * N + ix)]) /
                          std::max(0.5, static_cast<double>(iz1 - iz0) * step_m);
      const double len = std::sqrt(dx_h * dx_h + 1.0 + dz_h * dz_h);
      nrm.push_back(static_cast<float>(-dx_h / len));
      nrm.push_back(static_cast<float>(1.0 / len));
      nrm.push_back(static_cast<float>(-dz_h / len));

      // Blend steppe -> overturned ejecta rim -> crushed inner crater floor + seismic wave shimmer
      const double r = std::hypot(x, z);
      const float tex_n = 0.05f * std::sin(static_cast<float>(x) * 0.29f + static_cast<float>(z) * 0.23f) +
                          0.03f * std::cos(static_cast<float>(x) * 0.71f - static_cast<float>(z) * 0.57f);
      float mr = br + tex_n, mg = bg + tex_n, mb = bb + tex_n * 0.8f;

      const double d_eject = dep[static_cast<std::size_t>(iz * N + ix)];
      const float ej_blend = static_cast<float>(std::clamp(
          d_eject * 0.75 + ((sum.crater_radius_m > 3.0 && !sum.is_contained_camouflet && r > ra * 0.85 && r < ra * 1.85)
                                ? (0.78 * std::exp(-std::pow((r - ra * 1.15) / (ra * 0.42), 2.0)))
                                : 0.0),
          0.0, 1.0));
      mr = mr * (1.0f - ej_blend) + er * ej_blend;
      mg = mg * (1.0f - ej_blend) + eg * ej_blend;
      mb = mb * (1.0f - ej_blend) + eb * ej_blend;

      if (sum.crater_depth_m > 0.5 && r < ra * 1.05) {
        const float bowl_w = static_cast<float>(std::clamp(1.0 - (r / (ra * 1.05)) * (r / (ra * 1.05)), 0.0, 1.0));
        mr = mr * (1.0f - bowl_w) + cr * bowl_w;
        mg = mg * (1.0f - bowl_w) + cg * bowl_w;
        mb = mb * (1.0f - bowl_w) + cb * bowl_w;
        // Subtle glowing hot vitrified crater bottom right after venting
        if (!sum.is_contained_camouflet && sum.blast_age_s < 4.5 && r < ra * 0.32) {
          const float glow = static_cast<float>((1.0 - r / (ra * 0.32)) * std::exp(-sum.blast_age_s * 0.55) * 0.55);
          mr = std::min(1.0f, mr + glow * 0.95f);
          mg = std::min(1.0f, mg + glow * 0.38f);
          mb = std::min(1.0f, mb + glow * 0.08f);
        }
      }

      // Live Rayleigh seismic surface ripple tint ring!
      if (sum.blast_phase >= 1 && sum.rayleigh_radius_m > 6.0 && sum.blast_age_s < 4.0) {
        const double dr = std::abs(r - sum.rayleigh_radius_m);
        if (dr < 5.5) {
          const float sw = static_cast<float>((1.0 - dr / 5.5) * std::exp(-sum.blast_age_s * 0.55) * 0.32);
          mr = std::min(1.0f, mr + sw * 0.65f);
          mg = std::min(1.0f, mg + sw * 0.55f);
          mb = std::min(1.0f, mb + sw * 0.35f);
        }
      }

      col.push_back(std::clamp(mr, 0.04f, 1.0f));
      col.push_back(std::clamp(mg, 0.04f, 1.0f));
      col.push_back(std::clamp(mb, 0.04f, 1.0f));
    }
  }

  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  if (!geo->index) {
    std::vector<std::uint32_t> idx;
    idx.reserve(static_cast<std::size_t>((N - 1) * (nz - 1) * 6));
    for (int j = 0; j < nz - 1; ++j) {
      for (int i = 0; i < N - 1; ++i) {
        const std::uint32_t a = static_cast<std::uint32_t>(j * N + i);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = static_cast<std::uint32_t>((j + 1) * N + i);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(c); idx.push_back(b);
        idx.push_back(b); idx.push_back(c); idx.push_back(d);
      }
    }
    geo->setIndex(std::move(idx));
  }
  geo->computeBoundingSphere();
}

void buildGeologicalCutawayWallGeometry(const std::shared_ptr<fs::BufferGeometry>& geo,
                                        const UndergroundBlast3DSolver& sim) {
  constexpr int Nx = UndergroundBlast3DSolver::kGridN;
  constexpr int Ny = 30;
  const double half = UndergroundBlast3DSolver::kHalfExtentM;
  const double bot_y = -UndergroundBlast3DSolver::kCutDepthM;
  const double step_x = (2.0 * half) / static_cast<double>(Nx - 1);
  const auto& sum = sim.lastSummary();
  const double dob = sum.depth_of_burial_m;
  const double rc = sum.cavity_radius_m;
  const double rp = sum.p_wave_radius_m;
  const double rs = sum.s_wave_radius_m;
  const auto rock = sim.config().rock;

  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(Nx * Ny * 3));
  nrm.reserve(static_cast<std::size_t>(Nx * Ny * 3));
  col.reserve(static_cast<std::size_t>(Nx * Ny * 3));

  for (int iy = 0; iy < Ny; ++iy) {
    const double vy_frac = static_cast<double>(iy) / static_cast<double>(Ny - 1);  // 0=bottom, 1=surface!
    for (int ix = 0; ix < Nx; ++ix) {
      const double x = -half + static_cast<double>(ix) * step_x;
      const double surf_y = sim.sampleTerrainY(x, 0.0);
      const double y = bot_y + vy_frac * (surf_y - bot_y);

      const double dx = x;
      const double dy = y + dob;
      const double r_gz = std::hypot(dx, dy);

      // Physically recess the cutaway wall inward inside the glowing vaporized cavity & rubble chimney!
      double z = 0.0;
      if (rc > 0.5 && r_gz < rc * 1.05) {
        const double u = r_gz / std::max(0.5, rc * 1.05);
        z = -std::min(14.0, rc * 0.78 * std::sqrt(std::max(0.0, 1.0 - u * u)));
      }
      // Recess vertical chimney shaft in deep contained camouflet!
      const bool in_chimney = (sum.is_contained_camouflet && sum.chimney_blocks_fallen > 0 &&
                               std::abs(x) < sum.cavity_max_radius_m * 0.88 &&
                               y > -dob && y < sum.chimney_top_y_m + 3.0);
      if (in_chimney) {
        const double cu = std::abs(x) / std::max(1.0, sum.cavity_max_radius_m * 0.88);
        z = std::min(z, -6.5 * std::sqrt(std::max(0.0, 1.0 - cu * cu)));
      }
      // Recess subsurface RC utility tunnel chamber in FactoryAndSubTunnel mode (x in [18, 36], y in [-21, -15])!
      const bool in_tunnel = (sim.config().facility == UndergroundFacilityKind::FactoryAndSubTunnel &&
                              x > 18.0 && x < 35.6 && y > -21.2 && y < -14.8);
      if (in_tunnel) {
        z = std::min(z, -4.6);
      }

      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(y));
      pos.push_back(static_cast<float>(z));
      nrm.push_back(0.0f);
      nrm.push_back(0.0f);
      nrm.push_back(1.0f);

      // 4 Realistic Folded Geological Strata (Topsoil -> Sandstone -> Fractured Limestone -> Crystalline Granite!)
      const double fold = 2.6 * std::sin(x * 0.042 + 0.4) + 1.1 * std::cos(x * 0.095);
      const double yf = y + fold;
      const float bed_band = 0.045f * std::sin(static_cast<float>(yf) * 1.65f) +
                             0.030f * std::cos(static_cast<float>(x) * 0.35f + static_cast<float>(yf) * 0.62f);

      float cr = 0.40f, cg = 0.34f, cb = 0.25f;
      if (yf > -6.5) {
        // Layer 1: Topsoil & weathered clay-alluvium
        cr = 0.46f; cg = 0.36f; cb = 0.24f;
      } else if (yf > -23.0) {
        // Layer 2: Ochre / terracotta sedimentary sandstone
        cr = (rock == UndergroundRockType::HardGranite) ? 0.48f : 0.62f;
        cg = (rock == UndergroundRockType::HardGranite) ? 0.44f : 0.45f;
        cb = (rock == UndergroundRockType::HardGranite) ? 0.39f : 0.29f;
      } else if (yf > -44.0) {
        // Layer 3: Banded pale grey-beige fractured limestone / siltstone
        cr = (rock == UndergroundRockType::HardGranite) ? 0.38f : 0.54f;
        cg = (rock == UndergroundRockType::HardGranite) ? 0.39f : 0.52f;
        cb = (rock == UndergroundRockType::HardGranite) ? 0.41f : 0.46f;
      } else {
        // Layer 4: Deep crystalline granite bedrock
        cr = 0.30f; cg = 0.31f; cb = 0.34f;
      }
      cr += bed_band; cg += bed_band; cb += bed_band * 0.85f;

      // Crushed & radial fracture zones around the underground detonation cavity!
      if (rc > 0.5) {
        if (r_gz < rc * 1.08) {
          // Glowing vitrified molten cavity liner (incandescent orange-red cooling over time!)
          const float melt_t = static_cast<float>(std::clamp((sum.cavity_temp_k - 350.0) / 2800.0, 0.08, 1.0));
          const float wall_f = static_cast<float>(std::clamp(1.0 - r_gz / std::max(0.5, rc * 1.08), 0.15, 1.0));
          cr = 0.18f + 0.82f * melt_t * (0.45f + 0.55f * wall_f);
          cg = 0.07f + 0.48f * melt_t * wall_f;
          cb = 0.04f + 0.14f * melt_t * wall_f * wall_f;
        } else if (r_gz < rc * 2.2) {
          // Pulverized crushed rock zone (dark shattered rock halo)
          const float k = static_cast<float>(1.0 - (r_gz - rc * 1.08) / (rc * 1.12));
          cr *= (1.0f - 0.52f * k);
          cg *= (1.0f - 0.55f * k);
          cb *= (1.0f - 0.55f * k);
        } else if (r_gz < rc * 3.5) {
          // Radial tensile crack zone (crisp dark fracture rays!)
          const double ang = std::atan2(dy, dx);
          const float ray = static_cast<float>(std::pow(std::max(0.0, std::cos(ang * 14.0)), 6.0));
          const float k = static_cast<float>(1.0 - (r_gz - rc * 2.2) / (rc * 1.3)) * ray;
          cr *= (1.0f - 0.42f * k);
          cg *= (1.0f - 0.42f * k);
          cb *= (1.0f - 0.42f * k);
        }
      }
      if (in_chimney || in_tunnel) {
        cr *= 0.42f; cg *= 0.40f; cb *= 0.38f;
      }

      // Live propagating Compressive P-Wave (amber-white shock ring!) & Shear S-Wave (cyan-blue ring!)
      if (sum.blast_phase >= 1 && sum.blast_age_s < 4.2) {
        const float fade = static_cast<float>(std::exp(-sum.blast_age_s * 0.55));
        const double dp = std::abs(r_gz - rp);
        if (rp > 2.0 && dp < 4.2) {
          const float pw = static_cast<float>(1.0 - dp / 4.2) * fade;
          cr = std::min(1.0f, cr + pw * 0.85f);
          cg = std::min(1.0f, cg + pw * 0.52f);
          cb = std::min(1.0f, cb + pw * 0.14f);
        }
        const double ds = std::abs(r_gz - rs);
        if (rs > 2.0 && ds < 3.6) {
          const float sw = static_cast<float>(1.0 - ds / 3.6) * fade;
          cr = std::min(1.0f, cr + sw * 0.14f);
          cg = std::min(1.0f, cg + sw * 0.55f);
          cb = std::min(1.0f, cb + sw * 0.88f);
        }
      }

      col.push_back(std::clamp(cr, 0.03f, 1.0f));
      col.push_back(std::clamp(cg, 0.03f, 1.0f));
      col.push_back(std::clamp(cb, 0.03f, 1.0f));
    }
  }

  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  if (!geo->index) {
    std::vector<std::uint32_t> idx;
    idx.reserve(static_cast<std::size_t>((Nx - 1) * (Ny - 1) * 6));
    for (int j = 0; j < Ny - 1; ++j) {
      for (int i = 0; i < Nx - 1; ++i) {
        const std::uint32_t a = static_cast<std::uint32_t>(j * Nx + i);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = static_cast<std::uint32_t>((j + 1) * Nx + i);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(b); idx.push_back(c);
        idx.push_back(b); idx.push_back(d); idx.push_back(c);
      }
    }
    geo->setIndex(std::move(idx));
  }
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
}

}  // namespace

void setUndergroundBlastCameraView(UndergroundBlastPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
  pe_scene.cutaway_enabled = (pe_scene.view_mode != 1);
  if (pe_scene.front_terrain_mesh) pe_scene.front_terrain_mesh->visible = !pe_scene.cutaway_enabled;
  if (pe_scene.cutaway_wall_mesh) pe_scene.cutaway_wall_mesh->visible = pe_scene.cutaway_enabled;
  if (pe_scene.cutaway_backing_group) pe_scene.cutaway_backing_group->visible = pe_scene.cutaway_enabled;
  if (pe_scene.borehole_shaft_mesh) pe_scene.borehole_shaft_mesh->visible = pe_scene.cutaway_enabled;
  if (!pe_scene.camera) return;
  if (pe_scene.view_mode == 1) {
    // Full 360-degree surface crater & boulder ejecta panorama!
    pe_scene.camera->position.set(16.0, 44.0, 106.0);
    pe_scene.camera->lookAt(0.0, 4.0, -4.0);
  } else if (pe_scene.view_mode == 2) {
    // Close-up underground cavity, geological strata & chimney collapse cutaway!
    pe_scene.camera->position.set(8.0, -14.0, 88.0);
    pe_scene.camera->lookAt(0.0, -26.0, 0.0);
  } else if (pe_scene.view_mode == 3) {
    // Close-up on the Industrial Factory Hall, 22 m Boiler Smokestack, Yellow Crane & Crater Foundation!
    pe_scene.camera->position.set(14.0, 19.0, 56.0);
    pe_scene.camera->lookAt(2.0, 2.5, -10.0);
  } else {
    // Default View 0: Iconic 3D Geological Cutaway + Surface Factory/Crater/Dome combined!
    pe_scene.camera->position.set(14.0, 26.0, 134.0);
    pe_scene.camera->lookAt(0.0, -14.0, -6.0);
  }
  pe_scene.camera->updateMatrixWorld(true);
}

UndergroundBlastPeScene buildUndergroundBlast3DPEScene(const UndergroundBlast3DSolver& sim) {
#ifndef __EMSCRIPTEN__
  ensureNativeDriveSimTreeGlbsLoaded();
#endif
  UndergroundBlastPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_underground_blast_95";
  out.scene->background = fs::Color(0xa6c4dfu);
  out.scene->fog = fs::make<fs::Fog>(fs::Color(0xc2d5e6u), 165.0, 520.0);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.5, 760.0);
  setUndergroundBlastCameraView(out, 0);
  out.camera->updateProjectionMatrix();

  out.scene->add(fs::hemisphereLight(fs::Color(0xd2e6f8u), fs::Color(0x524c42u), 0.80));
  auto sun = fs::directionalLight(fs::Color(0xfff0d4u), 1.65);
  sun->position.set(78.0, 118.0, 84.0);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(0.0, -6.0, -10.0);
  out.scene->add(sun->target);
  sun->castShadow = true;
  sun->shadow.mapSize.set(2048, 2048);
  sun->shadow.bias = -0.00045;
  sun->shadow.normalBias = 0.12;
  sun->shadow.camera = fs::orthographicCamera(-98.0, 98.0, 98.0, -98.0, 4.0, 360.0);
  out.scene->add(sun);

  auto rim = fs::directionalLight(fs::Color(0x88b4e6u), 0.36);
  rim->position.set(-72.0, 42.0, -62.0);
  rim->target = sun->target;
  out.scene->add(rim);

  // Daylight Cloud Sky Dome (fog-exempt) + Distant Desert/Steppe Mesas
  fs::MaterialParams skyp{};
  skyp.map = proceduralDaylightCloudSkyTexture();
  skyp.color = fs::Color(0xffffffu);
  skyp.side = fs::Side::Double;
  skyp.depthWrite = false;
  skyp.fog = false;
  auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(520.0, 28, 16), fs::basic(skyp));
  sky_dome->position.set(0.0, 18.0, 0.0);
  out.scene->add(sky_dome);

  // Subtle hazy distant desert ridge silhouettes far on the horizon (never encroaching on the cutaway block!)
  fs::MaterialParams mesa_p{};
  mesa_p.color = fs::Color(0x98a4aau);
  mesa_p.shininess = 2.0;
  auto mesa_mat = fs::phong(mesa_p);
  const double mesas[6][5] = {
      {-240.0, -250.0, 95.0, 14.0, 38.0}, {-70.0, -285.0, 115.0, 16.0, 42.0},
      {  95.0, -275.0, 105.0, 15.0, 40.0}, {245.0, -235.0, 90.0, 13.0, 36.0},
      {-275.0,  -95.0, 44.0, 11.0, 88.0}, {275.0,  -90.0, 46.0, 12.0, 88.0},
  };
  for (int mi = 0; mi < 6; ++mi) {
    auto mm = fs::make<fs::Mesh>(fs::cylinderGeometry(0.68, 1.0, 1.0, 10), mesa_mat);
    mm->position.set(mesas[mi][0], mesas[mi][3] * 0.42 - 2.0, mesas[mi][1]);
    mm->scale.set(mesas[mi][2], mesas[mi][3], mesas[mi][4]);
    out.scene->add(mm);
  }

  // 1. Dynamic Split Terrain Meshes (rear z<=0 always visible; front z>=0 toggled in View 1 Full 360)
  fs::MaterialParams terr_p{};
  terr_p.vertexColors = true;
  terr_p.shininess = 6.0;
  terr_p.side = fs::Side::Double;
  auto terr_mat = fs::phong(terr_p);

  auto rear_geo = fs::make<fs::BufferGeometry>();
  buildTerrainHalfGridGeometry(rear_geo, sim, true);
  out.rear_terrain_mesh = fs::make<fs::Mesh>(rear_geo, terr_mat);
  out.rear_terrain_mesh->receiveShadow = true;
  out.scene->add(out.rear_terrain_mesh);

  auto front_geo = fs::make<fs::BufferGeometry>();
  buildTerrainHalfGridGeometry(front_geo, sim, false);
  out.front_terrain_mesh = fs::make<fs::Mesh>(front_geo, terr_mat);
  out.front_terrain_mesh->receiveShadow = true;
  out.front_terrain_mesh->visible = !out.cutaway_enabled;
  out.scene->add(out.front_terrain_mesh);

  // 2. Dynamic Vertical Geological Cutaway Cross-Section Wall (z = 0) + Solid Dark Earth Side/Bottom Skirts
  fs::MaterialParams cut_p{};
  cut_p.vertexColors = true;
  cut_p.shininess = 8.0;
  cut_p.side = fs::Side::Double;
  auto cut_mat = fs::phong(cut_p);
  auto cut_geo = fs::make<fs::BufferGeometry>();
  buildGeologicalCutawayWallGeometry(cut_geo, sim);
  out.cutaway_wall_mesh = fs::make<fs::Mesh>(cut_geo, cut_mat);
  out.cutaway_wall_mesh->receiveShadow = true;
  out.cutaway_wall_mesh->visible = out.cutaway_enabled;
  out.scene->add(out.cutaway_wall_mesh);

  // Hollow 4-wall bedrock outer enclosure (Left, Right, Back, Bottom — ZERO top lid & ZERO z=0 front blocker!)
  // so the 22.5 m deep excavated crater bowl, recessed incandescent molten cavity & 48 chimney blocks stay 100% unobstructed!
  out.cutaway_backing_group = fs::make<fs::Group>();
  fs::MaterialParams side_strata_p{};
  side_strata_p.color = fs::Color(0x524c44u);
  side_strata_p.map = proceduralConcreteMasonryTexture();
  side_strata_p.shininess = 5.0;
  auto side_mat = fs::phong(side_strata_p);
  fs::MaterialParams bot_p{};
  bot_p.color = fs::Color(0x303135u);
  bot_p.shininess = 4.0;
  auto bot_mat = fs::phong(bot_p);

  const double H = UndergroundBlast3DSolver::kHalfExtentM;
  const double D = UndergroundBlast3DSolver::kCutDepthM;
  auto left_wall = fs::make<fs::Mesh>(fs::boxGeometry(0.6, D, H), side_mat);
  left_wall->position.set(-H - 0.3, -D * 0.5, -H * 0.5);
  out.cutaway_backing_group->add(left_wall);
  auto right_wall = fs::make<fs::Mesh>(fs::boxGeometry(0.6, D, H), side_mat);
  right_wall->position.set(H + 0.3, -D * 0.5, -H * 0.5);
  out.cutaway_backing_group->add(right_wall);
  auto back_wall = fs::make<fs::Mesh>(fs::boxGeometry(H * 2.0 + 0.6, D, 0.6), side_mat);
  back_wall->position.set(0.0, -D * 0.5, -H - 0.3);
  out.cutaway_backing_group->add(back_wall);
  auto bottom_slab = fs::make<fs::Mesh>(fs::boxGeometry(H * 2.0 + 0.6, 0.8, H + 0.6), bot_mat);
  bottom_slab->position.set(0.0, -D - 0.4, -H * 0.5);
  out.cutaway_backing_group->add(bottom_slab);
  out.cutaway_backing_group->visible = out.cutaway_enabled;
  out.scene->add(out.cutaway_backing_group);

  // 3. Steel-Cased Vertical Emplacement Borehole Shaft & Incandescent Molten Underground Cavity Core!
  fs::MaterialParams sh_p{};
  sh_p.color = fs::Color(0x6c757du);
  sh_p.map = proceduralBrushedMetalTexture();
  sh_p.shininess = 32.0;
  out.borehole_shaft_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.65, 0.65, 1.0, 10), fs::phong(sh_p));
  out.borehole_shaft_mesh->position.set(0.0, -20.0, -0.3);
  out.borehole_shaft_mesh->visible = out.cutaway_enabled;
  out.scene->add(out.borehole_shaft_mesh);

  out.cavity_core_mesh = fs::make<fs::Mesh>(
      fs::sphereGeometry(1.0, 32, 22),
      createVolumetricBlastFireballMaterial(out.cavity_time, out.cavity_heat, "underground_molten_cavity"));
  out.cavity_core_mesh->visible = false;
  out.scene->add(out.cavity_core_mesh);

  // 4. 188 Faceted 6-DOF Rock Boulders, Spall Bedrock Slabs & Chimney Collapse Blocks!
  std::vector<std::shared_ptr<fs::BufferGeometry>> rock_geos;
  for (int g = 0; g < 6; ++g) rock_geos.push_back(makeFacetedRockBoulderGeometry(g * 17 + 5));

  fs::MaterialParams rmat_p[5]{};
  rmat_p[0].color = fs::Color(0x6b563eu); rmat_p[0].shininess = 5.0;   // Topsoil/alluvium clod
  rmat_p[1].color = fs::Color(0x9a704au); rmat_p[1].shininess = 7.0;   // Sandstone block
  rmat_p[2].color = fs::Color(0x8e8a7eu); rmat_p[2].shininess = 10.0;  // Fractured limestone
  rmat_p[3].color = fs::Color(0x52555bu); rmat_p[3].shininess = 14.0;  // Crystalline granite
  rmat_p[4].color = fs::Color(0x5c4134u); rmat_p[4].emissive = fs::Color(0xff5a18u);
  rmat_p[4].emissiveIntensity = 0.65; rmat_p[4].shininess = 10.0;      // Hot glowing cavity-arch rock!
  std::shared_ptr<fs::Material> rock_mats[5];
  for (int m = 0; m < 5; ++m) {
    rmat_p[m].map = proceduralConcreteMasonryTexture();
    rock_mats[m] = fs::phong(rmat_p[m]);
  }

  for (const auto& blk : sim.blocks()) {
    const int mat_idx = (blk.heat > 0.25) ? 4 : std::clamp(blk.stratum, 0, 3);
    auto mesh = fs::make<fs::Mesh>(rock_geos[static_cast<std::size_t>(blk.id % 6)], rock_mats[mat_idx]);
    mesh->scale.set(blk.hx, blk.hy, blk.hz);
    mesh->castShadow = true;
    mesh->receiveShadow = true;
    mesh->visible = blk.active;
    out.scene->add(mesh);
    out.block_meshes.push_back(std::move(mesh));
  }

  // 5. Surface Test-Site Structures: Steel Drilling Derrick + 2 Reinforced Concrete Bunkers + 4 Seismic Masts
  fs::MaterialParams steel_p{};
  steel_p.color = fs::Color(0x454e56u);
  steel_p.map = proceduralBrushedMetalTexture();
  steel_p.shininess = 36.0;
  auto steel_mat = fs::phong(steel_p);

  fs::MaterialParams derrick_red_p{};
  derrick_red_p.color = fs::Color(0xb83828u);
  derrick_red_p.shininess = 24.0;
  auto derrick_red_mat = fs::phong(derrick_red_p);

  fs::MaterialParams conc_p{};
  conc_p.color = fs::Color(0x9a978eu);
  conc_p.map = proceduralConcreteMasonryTexture();
  conc_p.shininess = 10.0;
  auto conc_mat = fs::phong(conc_p);
  conc_mat->patch = createArchitecturalPbrPatch(0.40, 0.88, 0.30, 0.06, 0.12);

  fs::MaterialParams yellow_p{};
  yellow_p.color = fs::Color(0xe6b422u);
  yellow_p.shininess = 28.0;
  auto yellow_mat = fs::phong(yellow_p);

  for (const auto& st : sim.structures()) {
    auto grp = fs::make<fs::Group>();
    if (st.kind == 0) {
      // Steel Emplacement Drilling Derrick / Headframe (H = 19.5 m over Ground Zero!)
      auto pad = fs::make<fs::Mesh>(fs::boxGeometry(7.2, 0.6, 7.2), conc_mat);
      pad->position.set(0.0, 0.3, 0.0);
      grp->add(pad);
      const double legs[4][2] = {{-2.4, -2.4}, {2.4, -2.4}, {-2.4, 2.4}, {2.4, 2.4}};
      for (int li = 0; li < 4; ++li) {
        auto leg = fs::make<fs::Mesh>(fs::cylinderGeometry(0.14, 0.24, 18.8, 6), steel_mat);
        leg->position.set(legs[li][0] * 0.65, 9.4, legs[li][1] * 0.65);
        leg->rotation.set(legs[li][1] > 0 ? -0.09 : 0.09, 0.0, legs[li][0] > 0 ? 0.09 : -0.09);
        leg->castShadow = true;
        grp->add(leg);
      }
      for (int lv = 1; lv <= 4; ++lv) {
        const double ly = lv * 4.2;
        const double hw = 2.4 - lv * 0.32;
        auto ring = fs::make<fs::Mesh>(fs::boxGeometry(hw * 2.0, 0.22, hw * 2.0), (lv == 4) ? derrick_red_mat : steel_mat);
        ring->position.set(0.0, ly, 0.0);
        grp->add(ring);
      }
      auto crown = fs::make<fs::Mesh>(fs::boxGeometry(2.2, 1.4, 2.2), derrick_red_mat);
      crown->position.set(0.0, 18.8, 0.0);
      grp->add(crown);
      auto shed = fs::make<fs::Mesh>(fs::boxGeometry(3.4, 2.6, 2.8), yellow_mat);
      shed->position.set(3.2, 1.6, 0.0);
      grp->add(shed);
    } else if (st.kind == 1) {
      // Heavy Reinforced Concrete Instrumentation Bunker with blast-deflector parapet & dish!
      auto body = fs::make<fs::Mesh>(fs::boxGeometry(8.6, 3.6, 6.4), conc_mat);
      body->position.set(0.0, 1.8, 0.0);
      body->castShadow = true;
      body->receiveShadow = true;
      grp->add(body);
      auto roof = fs::make<fs::Mesh>(fs::boxGeometry(9.4, 0.75, 7.0), conc_mat);
      roof->position.set(0.0, 3.9, 0.0);
      roof->castShadow = true;
      grp->add(roof);
      auto mast = fs::make<fs::Mesh>(fs::cylinderGeometry(0.10, 0.14, 4.2, 6), steel_mat);
      mast->position.set(2.4, 6.0, 0.0);
      grp->add(mast);
      auto sensor = fs::make<fs::Mesh>(fs::boxGeometry(1.1, 0.9, 0.6), yellow_mat);
      sensor->position.set(2.4, 7.6, 0.0);
      grp->add(sensor);
    } else {
      // Steel Seismic Telemetry Mast with yellow accelerometer enclosure!
      auto base = fs::make<fs::Mesh>(fs::boxGeometry(1.8, 0.5, 1.8), conc_mat);
      base->position.set(0.0, 0.25, 0.0);
      grp->add(base);
      auto pole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.12, 0.20, 9.4, 6), steel_mat);
      pole->position.set(0.0, 4.8, 0.0);
      pole->castShadow = true;
      grp->add(pole);
      auto box = fs::make<fs::Mesh>(fs::boxGeometry(0.95, 0.95, 0.75), yellow_mat);
      box->position.set(0.0, 7.8, 0.0);
      grp->add(box);
    }
    grp->position.set(st.x, st.y, st.z);
    out.scene->add(grp);
    out.struct_groups.push_back(std::move(grp));
  }

  // 5b. Build ALL 6-DOF Industrial Factory Hall, Boiler Smokestack, Bridge Crane, Machinery & Subsurface Tunnel Meshes!
  fs::MaterialParams brick_a_p{};
  brick_a_p.color = fs::Color(0x9a4b38u);
  brick_a_p.map = proceduralRedClayBrickTexture();
  brick_a_p.shininess = 8.0;
  auto brick_a_mat = fs::phong(brick_a_p);
  brick_a_mat->patch = createArchitecturalPbrPatch(0.45, 0.90, 0.35, 0.05, 0.14);

  fs::MaterialParams brick_b_p{};
  brick_b_p.color = fs::Color(0x883f2eu);
  brick_b_p.map = proceduralRedClayBrickTexture();
  brick_b_p.shininess = 8.0;
  auto brick_b_mat = fs::phong(brick_b_p);

  fs::MaterialParams white_band_p{};
  white_band_p.color = fs::Color(0xdcd8d0u);
  white_band_p.map = proceduralConcreteMasonryTexture();
  white_band_p.shininess = 10.0;
  auto white_band_mat = fs::phong(white_band_p);

  fs::MaterialParams sheet_p{};
  sheet_p.color = fs::Color(0x6d7f90u);
  sheet_p.map = proceduralBrushedMetalTexture();
  sheet_p.shininess = 28.0;
  sheet_p.side = fs::Side::Double;
  auto sheet_mat = fs::phong(sheet_p);

  fs::MaterialParams sheet_frieze_p{};
  sheet_frieze_p.color = fs::Color(0x556470u);
  sheet_frieze_p.map = proceduralBrushedMetalTexture();
  sheet_frieze_p.shininess = 22.0;
  sheet_frieze_p.side = fs::Side::Double;
  auto sheet_frieze_mat = fs::phong(sheet_frieze_p);

  fs::MaterialParams mach_p{};
  mach_p.color = fs::Color(0x3a6f54u);
  mach_p.map = proceduralBrushedMetalTexture();
  mach_p.shininess = 32.0;
  auto mach_mat = fs::phong(mach_p);

  fs::MaterialParams win_p{};
  win_p.color = fs::Color(0x7cb8d8u);
  win_p.emissive = fs::Color(0x284e68u);
  win_p.emissiveIntensity = 0.25;
  win_p.transparent = true;
  win_p.opacity = 0.52;
  win_p.shininess = 90.0;
  win_p.side = fs::Side::Double;
  auto win_mat = fs::phong(win_p);

  fs::MaterialParams tun_p{};
  tun_p.color = fs::Color(0x7c7a74u);
  tun_p.map = proceduralConcreteMasonryTexture();
  tun_p.shininess = 8.0;
  auto tun_mat = fs::phong(tun_p);

  for (const auto& fp : sim.factoryPieces()) {
    std::shared_ptr<fs::Material> mat = conc_mat;
    if (fp.kind == 0) mat = conc_mat;
    else if (fp.kind == 1) mat = (fp.variant == 0) ? brick_a_mat : brick_b_mat;
    else if (fp.kind == 2) mat = steel_mat;
    else if (fp.kind == 3) mat = (fp.variant == 0) ? sheet_mat : sheet_frieze_mat;
    else if (fp.kind == 4) mat = (fp.variant == 1) ? yellow_mat : mach_mat;
    else if (fp.kind == 5) mat = (fp.variant == 1) ? white_band_mat : ((fp.variant == 2) ? derrick_red_mat : brick_a_mat);
    else if (fp.kind == 6) mat = win_mat;
    else if (fp.kind == 7) mat = tun_mat;

    auto mesh = fs::make<fs::Mesh>(fs::boxGeometry(fp.hx * 2.0, fp.hy * 2.0, fp.hz * 2.0), mat);
    mesh->position.set(fp.x, fp.y, fp.z);
    mesh->rotation.set(fp.rx, fp.ry, fp.rz);
    mesh->castShadow = (fp.kind != 6 && fp.kind != 7);
    mesh->receiveShadow = true;
    out.scene->add(mesh);
    out.factory_meshes.push_back(std::move(mesh));
  }

  // 6. 14 Genuine DriveSim High+ CC0 GLB Trees on the surrounding steppe!
  out.trees_group = fs::make<fs::Group>();
  out.scene->add(out.trees_group);
  populateDriveSimBlastTreeList(*out.trees_group, out.tree_units, out.built_glb_mask, sim.trees());

  // 7. Pools for Rock Chips, Torn Leaf Sprigs, Wood Splinters & Volumetric Base-Surge Dust / Molten Embers!
  for (int i = 0; i < 80; ++i) {
    auto cm = fs::make<fs::Mesh>(rock_geos[static_cast<std::size_t>(i % 6)], rock_mats[i % 4]);
    cm->visible = false;
    out.scene->add(cm);
    out.chip_meshes.push_back(std::move(cm));
  }
  auto torn_leaf_tex = proceduralTornLeafClusterTexture();
  auto leaf_quad = fs::planeGeometry(0.76, 0.76);
  for (int i = 0; i < 64; ++i) {
    fs::MaterialParams lmp{};
    lmp.map = torn_leaf_tex;
    lmp.color = fs::Color((i % 3 == 0) ? 0x92ba56u : 0x6f9940u);
    lmp.emissive = fs::Color(0x3a521cu);
    lmp.emissiveIntensity = 0.28;
    lmp.transparent = true;
    lmp.alphaTest = 0.16;
    lmp.side = fs::Side::Double;
    lmp.shininess = 12.0;
    auto lm = fs::make<fs::Mesh>(leaf_quad, fs::phong(lmp));
    lm->visible = false;
    out.scene->add(lm);
    out.leaf_meshes.push_back(std::move(lm));
  }
  auto spl_geo = fs::boxGeometry(0.11, 1.20, 0.07);
  fs::MaterialParams spl_p{};
  spl_p.color = fs::Color(0xe4cb9au);
  spl_p.map = proceduralTimberGrainTexture();
  spl_p.shininess = 10.0;
  auto spl_mat = fs::phong(spl_p);
  for (int i = 0; i < 40; ++i) {
    auto sm = fs::make<fs::Mesh>(spl_geo, spl_mat);
    sm->visible = false;
    out.scene->add(sm);
    out.splinter_meshes.push_back(std::move(sm));
  }

  auto d_geo = fs::make<fs::BufferGeometry>();
  d_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -120.0f, 0.0f}, 3));
  d_geo->setAttribute("color", fs::attr(std::vector<float>{0.62f, 0.52f, 0.40f}, 3));
  out.dust_cloud = fs::make<fs::Points>(d_geo, createVolumetricPlumeMaterial(92.0, false, "underground_base_surge"));
  out.dust_cloud->visible = false;
  out.scene->add(out.dust_cloud);

  auto e_geo = fs::make<fs::BufferGeometry>();
  e_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -120.0f, 0.0f}, 3));
  e_geo->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.62f, 0.18f}, 3));
  out.ember_cloud = fs::make<fs::Points>(e_geo, createVolumetricPlumeMaterial(26.0, true, "underground_molten_embers"));
  out.ember_cloud->visible = false;
  out.scene->add(out.ember_cloud);

  syncUndergroundBlast3DPEScene(out, sim);
  return out;
}

void syncUndergroundBlast3DPEScene(UndergroundBlastPeScene& pe_scene, const UndergroundBlast3DSolver& sim) {
  const auto& sum = sim.lastSummary();
  const int cur_mask = driveSimTreeGlbLoadedMask();
  if (cur_mask != pe_scene.built_glb_mask || pe_scene.tree_units.size() != sim.trees().size()) {
    if (pe_scene.trees_group) {
      populateDriveSimBlastTreeList(*pe_scene.trees_group, pe_scene.tree_units, pe_scene.built_glb_mask, sim.trees());
    }
  }

  // 1. Update Dynamic Deforming Terrain Heightfields & Live Geological Cutaway Wall!
  if (pe_scene.rear_terrain_mesh && pe_scene.rear_terrain_mesh->geometry) {
    buildTerrainHalfGridGeometry(pe_scene.rear_terrain_mesh->geometry, sim, true);
  }
  if (pe_scene.front_terrain_mesh && pe_scene.front_terrain_mesh->geometry) {
    pe_scene.front_terrain_mesh->visible = !pe_scene.cutaway_enabled;
    if (!pe_scene.cutaway_enabled) {
      buildTerrainHalfGridGeometry(pe_scene.front_terrain_mesh->geometry, sim, false);
    }
  }
  if (pe_scene.cutaway_wall_mesh && pe_scene.cutaway_wall_mesh->geometry) {
    pe_scene.cutaway_wall_mesh->visible = pe_scene.cutaway_enabled;
    if (pe_scene.cutaway_enabled) {
      buildGeologicalCutawayWallGeometry(pe_scene.cutaway_wall_mesh->geometry, sim);
    }
  }
  if (pe_scene.cutaway_backing_group) pe_scene.cutaway_backing_group->visible = pe_scene.cutaway_enabled;

  // 2. Sync Vertical Emplacement Borehole Shaft & Glowing Underground Molten Cavity Core!
  if (pe_scene.borehole_shaft_mesh) {
    const double top_y = sim.sampleTerrainY(0.0, 0.0);
    const double bot_y = -sum.depth_of_burial_m + sum.cavity_radius_m * 0.85;
    const double len = std::max(0.0, top_y - bot_y);
    const bool show_shaft = pe_scene.cutaway_enabled && (len > 1.5) && (sum.crater_depth_m < sum.depth_of_burial_m * 0.72);
    pe_scene.borehole_shaft_mesh->visible = show_shaft;
    if (show_shaft) {
      pe_scene.borehole_shaft_mesh->position.set(0.0, 0.5 * (top_y + bot_y), -0.35);
      pe_scene.borehole_shaft_mesh->scale.set(1.0, len, 1.0);
    }
  }
  if (pe_scene.cavity_core_mesh) {
    const bool show_cav = (sum.blast_phase >= 1 && sum.cavity_radius_m > 0.6 && pe_scene.cutaway_enabled);
    pe_scene.cavity_core_mesh->visible = show_cav;
    if (show_cav) {
      const double r_vis = sum.cavity_radius_m * 0.90;
      pe_scene.cavity_core_mesh->position.set(0.0, -sum.depth_of_burial_m, -r_vis * 0.22);
      pe_scene.cavity_core_mesh->scale.set(r_vis, r_vis * 0.92, r_vis * 0.55);
      if (pe_scene.cavity_time) pe_scene.cavity_time->value = sum.sim_time_s;
      if (pe_scene.cavity_heat) {
        pe_scene.cavity_heat->value = std::clamp((sum.cavity_temp_k - 320.0) / 2200.0, 0.22, 1.45);
      }
    }
  }

  // 3. Sync ALL 188 Faceted 6-DOF Rock Boulders, Spall Slabs & Underground Chimney Blocks!
  const auto& blks = sim.blocks();
  for (std::size_t i = 0; i < pe_scene.block_meshes.size() && i < blks.size(); ++i) {
    auto& m = pe_scene.block_meshes[i];
    if (!m) continue;
    const auto& b = blks[i];
    const bool hide_front_in_cutaway = (pe_scene.cutaway_enabled && b.kind != 2 && b.z > 2.5 && b.y < 1.5 && b.grounded);
    m->visible = b.active && !hide_front_in_cutaway;
    if (m->visible) {
      m->position.set(b.x, b.y, b.z);
      m->rotation.set(b.rx, b.ry, b.rz);
    }
  }

  // 3b. Sync ALL 6-DOF Industrial Factory Hall, Boiler Smokestack, Crane, Machinery & Subsurface Tunnel Pieces!
  const auto& fps = sim.factoryPieces();
  for (std::size_t i = 0; i < pe_scene.factory_meshes.size() && i < fps.size(); ++i) {
    auto& m = pe_scene.factory_meshes[i];
    if (!m) continue;
    const auto& fp = fps[i];
    if (fp.kind == 6 && fp.detached) {
      m->visible = false;
      continue;
    }
    if (fp.kind == 7) {
      m->visible = pe_scene.cutaway_enabled;
    } else {
      const bool hide_front = (pe_scene.cutaway_enabled && fp.z > 2.5 && fp.y < 1.5 && fp.grounded);
      m->visible = !hide_front;
    }
    if (m->visible) {
      m->position.set(fp.x, fp.y, fp.z);
      m->rotation.set(fp.rx, fp.ry, fp.rz);
    }
  }

  // 4. Sync Surface Drilling Derrick, Concrete Bunkers & Seismic Masts!
  const auto& sts = sim.structures();
  for (std::size_t i = 0; i < pe_scene.struct_groups.size() && i < sts.size(); ++i) {
    auto& g = pe_scene.struct_groups[i];
    if (!g) continue;
    g->position.set(sts[i].x, sts[i].y, sts[i].z);
    g->rotation.set(sts[i].rx, sts[i].ry, sts[i].rz);
  }

  // 5. Sync 14 Genuine DriveSim High+ GLB Trees grounded strictly on the live terrain surface!
  const auto& trs = sim.trees();
  for (std::size_t i = 0; i < pe_scene.tree_units.size() && i < trs.size(); ++i) {
    auto& unit = pe_scene.tree_units[i];
    const auto& tr = trs[i];
    const double ty = sim.sampleTerrainY(tr.x, tr.z);
    const double cy = std::cos(tr.yaw_rad), sy = std::sin(tr.yaw_rad);
    const double loc_dx = tr.blast_dir_x * cy - tr.blast_dir_z * sy;
    const double loc_dz = tr.blast_dir_x * sy + tr.blast_dir_z * cy;
    const double inv_h = 1.0 / std::max(0.5, unit.model_height);
    const double snap_h = (tr.failure == TreeFailureState::SnappedMidTrunk) ? tr.snap_height_norm : -1.0;

    unit.root_group->position.set(tr.x, ty, tr.z);
    unit.root_group->rotation.set(0.0, tr.yaw_rad, 0.0);
    for (auto& h : unit.lower_handles) {
      h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, tr.bend_rad, tr.crown_whip_rad);
      h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp, sum.sim_time_s);
      h.u_blast_c->value = fs::Vector4(snap_h, 0.0, tr.leaf_keep, tr.scorch);
      if (h.u_blast_d) h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
    }
    if (tr.failure == TreeFailureState::SnappedMidTrunk && !unit.upper_handles.empty()) {
      unit.upper_group->visible = true;
      unit.upper_group->position.set(tr.upper_x, tr.upper_y, tr.upper_z);
      unit.upper_group->rotation.set(tr.upper_rx, tr.yaw_rad + tr.upper_ry, tr.upper_rz);
      for (auto& h : unit.upper_handles) {
        h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, 0.15 * tr.crown_whip_rad, 0.0);
        h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp * 0.7, sum.sim_time_s);
        h.u_blast_c->value = fs::Vector4(snap_h, 1.0, tr.leaf_keep, tr.scorch);
        if (h.u_blast_d) h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
      }
      if (unit.splinter_stump) {
        unit.splinter_stump->visible = true;
        unit.splinter_stump->position.set(tr.x, ty + tr.height_m * tr.snap_height_norm, tr.z);
      }
    } else {
      unit.upper_group->visible = false;
      if (unit.splinter_stump) unit.splinter_stump->visible = false;
    }
  }

  // 6. Sync Rock Chips, Leaves, Splinters, Volumetric Base-Surge Dust & Molten Embers!
  const auto& pts = sim.particles();
  std::size_t ci = 0, li = 0, si = 0;
  std::vector<float> dp, dc, ep, ec;
  const auto rock = sim.config().rock;
  for (const auto& p : pts) {
    if (p.kind == 3 && ci < pe_scene.chip_meshes.size()) {
      auto& m = pe_scene.chip_meshes[ci++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 0.42, p.scale * 0.34, p.scale * 0.38);
    } else if (p.kind == 4 && li < pe_scene.leaf_meshes.size()) {
      auto& m = pe_scene.leaf_meshes[li++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 1.4, p.scale * 1.1, p.scale * 1.2);
    } else if (p.kind == 5 && si < pe_scene.splinter_meshes.size()) {
      auto& m = pe_scene.splinter_meshes[si++];
      m->visible = true;
      m->position.set(p.x, p.y, p.z);
      m->rotation.set(p.rx, p.ry, p.rz);
      m->scale.set(p.scale * 0.85, p.scale * 1.65, p.scale * 0.85);
    } else if (p.kind == 0 || p.kind == 1) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.14, 0.90));
      dp.push_back(static_cast<float>(p.x));
      dp.push_back(static_cast<float>(p.y));
      dp.push_back(static_cast<float>(p.z));
      const float ht = static_cast<float>(std::clamp(p.heat, 0.0, 1.0));
      float r0 = (rock == UndergroundRockType::HardGranite) ? 0.56f : 0.66f;
      float g0 = (rock == UndergroundRockType::HardGranite) ? 0.55f : 0.54f;
      float b0 = (rock == UndergroundRockType::HardGranite) ? 0.53f : 0.42f;
      dc.push_back(std::min(1.0f, (r0 + 0.42f * ht) * fade));
      dc.push_back(std::min(1.0f, (g0 + 0.16f * ht) * fade));
      dc.push_back(std::min(1.0f, (b0 - 0.10f * ht) * fade));
    } else if (p.kind == 2) {
      const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.15, 1.0));
      ep.push_back(static_cast<float>(p.x));
      ep.push_back(static_cast<float>(p.y));
      ep.push_back(static_cast<float>(p.z));
      ec.push_back(1.00f * fade);
      ec.push_back(0.58f * fade);
      ec.push_back(0.14f * fade);
    }
  }
  for (; ci < pe_scene.chip_meshes.size(); ++ci) pe_scene.chip_meshes[ci]->visible = false;
  for (; li < pe_scene.leaf_meshes.size(); ++li) pe_scene.leaf_meshes[li]->visible = false;
  for (; si < pe_scene.splinter_meshes.size(); ++si) pe_scene.splinter_meshes[si]->visible = false;

  if (pe_scene.dust_cloud && pe_scene.dust_cloud->geometry) {
    if (!dp.empty()) {
      pe_scene.dust_cloud->geometry->setAttribute("position", fs::attr(std::move(dp), 3));
      pe_scene.dust_cloud->geometry->setAttribute("color", fs::attr(std::move(dc), 3));
      pe_scene.dust_cloud->geometry->computeBoundingSphere();
      pe_scene.dust_cloud->visible = true;
    } else {
      pe_scene.dust_cloud->visible = false;
    }
  }
  if (pe_scene.ember_cloud && pe_scene.ember_cloud->geometry) {
    if (!ep.empty()) {
      pe_scene.ember_cloud->geometry->setAttribute("position", fs::attr(std::move(ep), 3));
      pe_scene.ember_cloud->geometry->setAttribute("color", fs::attr(std::move(ec), 3));
      pe_scene.ember_cloud->geometry->computeBoundingSphere();
      pe_scene.ember_cloud->visible = true;
    } else {
      pe_scene.ember_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// =================================================================================================
// Scene 96 (Tab #52): 1-Kilometer Earth Rift & Directional Mega-Blast 3D!
//   - 1,200 m x 480 m x 128 m stretched-Z crustal block (high resolution right along the 1 km chasm!)
//   - 4 real geophysical rift techniques: Buggy/Taiga Row-Charge Canal, Tectonic Fault Unzipping + Scarp,
//     Directional Linear Shaped-Charge V-Gorge, and Subterranean 1-km Karst Cavern Chain Collapse!
//   - Multi-Span Steel Truss Highway Bridge (18 elements), Oil/Gas Pipeline (12 elements + rupture fire!),
//     Brick Industrial Depot, 8 HV Power Pylons, 180 Faceted Megaboulders & 20 DriveSim High+ GLB Trees!
// =================================================================================================
namespace {

void buildKilometerRiftTerrainHalfGeometry(const std::shared_ptr<fs::BufferGeometry>& geo,
                                           const KilometerRift3DSolver& sim,
                                           bool rear_half) {
  constexpr int Nx = KilometerRift3DSolver::kNx;
  constexpr int Nz = KilometerRift3DSolver::kNz;
  const int iz_start = rear_half ? 0 : (Nz / 2 - 1);
  const int iz_end = rear_half ? (Nz / 2 - 1) : (Nz - 1);
  const int nz = iz_end - iz_start + 1;
  const auto& hg = sim.terrainHeightGrid();
  const auto& sum = sim.lastSummary();
  const auto tech = sim.config().technique;

  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(Nx * nz * 3));
  nrm.reserve(static_cast<std::size_t>(Nx * nz * 3));
  col.reserve(static_cast<std::size_t>(Nx * nz * 3));

  for (int j = 0; j < nz; ++j) {
    const int iz = iz_start + j;
    const double z = ((rear_half && iz == iz_end) || (!rear_half && iz == iz_start))
                         ? 0.0
                         : KilometerRift3DSolver::gridZAt(iz);
    for (int ix = 0; ix < Nx; ++ix) {
      const double x = KilometerRift3DSolver::gridXAt(ix);
      const double y = hg[static_cast<std::size_t>(iz * Nx + ix)];
      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(y));
      pos.push_back(static_cast<float>(z));

      const int ix0 = std::max(0, ix - 1), ix1 = std::min(Nx - 1, ix + 1);
      const int iz0 = std::max(0, iz - 1), iz1 = std::min(Nz - 1, iz + 1);
      const double dx_m = std::max(1.0, KilometerRift3DSolver::gridXAt(ix1) - KilometerRift3DSolver::gridXAt(ix0));
      const double dz_m = std::max(1.0, KilometerRift3DSolver::gridZAt(iz1) - KilometerRift3DSolver::gridZAt(iz0));
      const double dhx = (hg[static_cast<std::size_t>(iz * Nx + ix1)] - hg[static_cast<std::size_t>(iz * Nx + ix0)]) / dx_m;
      const double dhz = (hg[static_cast<std::size_t>(iz1 * Nx + ix)] - hg[static_cast<std::size_t>(iz0 * Nx + ix)]) / dz_m;
      const double ln = std::sqrt(dhx * dhx + 1.0 + dhz * dhz);
      nrm.push_back(static_cast<float>(-dhx / ln));
      nrm.push_back(static_cast<float>(1.0 / ln));
      nrm.push_back(static_cast<float>(-dhz / ln));

      // Natural highland steppe + dark asphalt highway strip at x = +115 m + exposed canyon rock strata!
      const float tex_n = 0.04f * std::sin(static_cast<float>(x) * 0.042f + static_cast<float>(z) * 0.055f) +
                          0.03f * std::cos(static_cast<float>(x) * 0.11f - static_cast<float>(z) * 0.09f);
      float cr = 0.42f + tex_n, cg = 0.48f + tex_n, cb = 0.32f + tex_n * 0.7f;

      // North-South Asphalt Highway Strip leading onto the Steel Truss Bridge at x = +115 m!
      if (std::abs(x - 115.0) < 8.5 && y > -4.0) {
        const float road_w = (std::abs(x - 115.0) < 1.2) ? 0.85f : 0.0f;
        cr = 0.24f + road_w * 0.55f;
        cg = 0.25f + road_w * 0.55f;
        cb = 0.27f + road_w * 0.45f;
      }

      const double cz = sim.riftCenterZ(x);
      const double adz = std::abs(z - cz);
      const double pr = sim.riftProgressAtX(x);
      const double half_w = std::max(28.0, sum.rift_max_width_m * 0.52);

      // Overturned terracotta/rock ejecta blanket on the twin parallel lateral ridges!
      if (pr > 0.05 && sum.lateral_ridge_height_m > 0.5 && adz > half_w * 0.82 && adz < half_w * 2.35) {
        const float ej = static_cast<float>(pr * std::exp(-std::pow((adz - half_w * 1.25) / (half_w * 0.58), 2.0)));
        const float er = (tech == RiftBlastTechnique::DirectionalShapedWedge) ? 0.52f : 0.64f;
        const float eg = (tech == RiftBlastTechnique::DirectionalShapedWedge) ? 0.50f : 0.49f;
        const float eb = (tech == RiftBlastTechnique::DirectionalShapedWedge) ? 0.48f : 0.35f;
        cr = cr * (1.0f - ej) + er * ej;
        cg = cg * (1.0f - ej) + eg * ej;
        cb = cb * (1.0f - ej) + eb * ej;
      }

      // Exposed Stratified Rock Canyon Walls & Glowing Fresh Rift Floor!
      if (pr > 0.08 && y < -4.5) {
        if (y > -16.0) {
          // Warm ochre sandstone upper canyon wall
          cr = 0.62f + tex_n; cg = 0.45f + tex_n; cb = 0.29f + tex_n;
        } else if (y > -34.0) {
          // Pale banded limestone cliff face
          cr = 0.53f + tex_n; cg = 0.51f + tex_n; cb = 0.45f + tex_n;
        } else {
          // Deep dark fractured granite chasm floor
          cr = 0.25f + tex_n; cg = 0.26f + tex_n; cb = 0.29f + tex_n;
        }
        // Glowing incandescent fissure throat right along fresh rift bottom (non-Karst techniques)!
        if (tech != RiftBlastTechnique::KarstCavernCollapse && adz < half_w * 0.38 && sum.blast_age_s < 6.0) {
          const float glow = static_cast<float>(std::clamp(1.0 - adz / (half_w * 0.38), 0.0, 1.0) *
                                                std::exp(-sum.blast_age_s * 0.38) * 0.85);
          cr = std::min(1.0f, cr + glow * 0.95f);
          cg = std::min(1.0f, cg + glow * 0.36f);
          cb = std::min(1.0f, cb + glow * 0.06f);
        }
      }

      col.push_back(std::clamp(cr, 0.04f, 1.0f));
      col.push_back(std::clamp(cg, 0.04f, 1.0f));
      col.push_back(std::clamp(cb, 0.04f, 1.0f));
    }
  }

  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  if (!geo->index) {
    std::vector<std::uint32_t> idx;
    idx.reserve(static_cast<std::size_t>((Nx - 1) * (nz - 1) * 6));
    for (int j = 0; j < nz - 1; ++j) {
      for (int i = 0; i < Nx - 1; ++i) {
        const std::uint32_t a = static_cast<std::uint32_t>(j * Nx + i);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = static_cast<std::uint32_t>((j + 1) * Nx + i);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(c); idx.push_back(b);
        idx.push_back(b); idx.push_back(c); idx.push_back(d);
      }
    }
    geo->setIndex(std::move(idx));
  }
  geo->computeBoundingSphere();
}

void buildKilometerRiftCutawayWallGeometry(const std::shared_ptr<fs::BufferGeometry>& geo,
                                           const KilometerRift3DSolver& sim) {
  constexpr int Nx = KilometerRift3DSolver::kNx;
  constexpr int Ny = 24;
  const double bot_y = -KilometerRift3DSolver::kCutDepthM;
  const auto& sum = sim.lastSummary();
  const auto& chgs = sim.charges();
  const auto tech = sim.config().technique;

  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<float> col;
  pos.reserve(static_cast<std::size_t>(Nx * Ny * 3));
  nrm.reserve(static_cast<std::size_t>(Nx * Ny * 3));
  col.reserve(static_cast<std::size_t>(Nx * Ny * 3));

  for (int iy = 0; iy < Ny; ++iy) {
    const double vf = static_cast<double>(iy) / static_cast<double>(Ny - 1);
    for (int ix = 0; ix < Nx; ++ix) {
      const double x = KilometerRift3DSolver::gridXAt(ix);
      const double surf_y = sim.sampleTerrainY(x, 0.0);
      const double y = bot_y + vf * (surf_y - bot_y);

      double z = 0.0;
      float melt_w = 0.0f;
      float crush_w = 0.0f;
      float p_ring = 0.0f;
      for (const auto& ch : chgs) {
        if (!ch.detonated) continue;
        const double r = std::hypot(x - ch.x, y - ch.y);
        if (r < ch.cavity_r_m * 1.15) {
          const double u = r / std::max(1.0, ch.cavity_r_m * 1.15);
          z = std::min(z, -std::min(22.0, ch.cavity_r_m * 0.72 * std::sqrt(std::max(0.0, 1.0 - u * u))));
          melt_w = std::max(melt_w, static_cast<float>((1.0 - u) * std::clamp((ch.temp_k - 350.0) / 2600.0, 0.12, 1.0)));
        } else if (r < ch.cavity_r_m * 2.4) {
          crush_w = std::max(crush_w, static_cast<float>(1.0 - (r - ch.cavity_r_m * 1.15) / (ch.cavity_r_m * 1.25)));
        }
        const double r_p = (sum.blast_age_s - ch.detonate_t_s) * 260.0;
        if (r_p > 5.0 && std::abs(r - r_p) < 14.0 && sum.blast_age_s < 5.0) {
          p_ring = std::max(p_ring, static_cast<float>((1.0 - std::abs(r - r_p) / 14.0) * std::exp(-sum.blast_age_s * 0.45)));
        }
      }
      // Recess horizontal limestone cavern gallery in Karst Collapse mode!
      if (tech == RiftBlastTechnique::KarstCavernCollapse && std::abs(x) < sum.target_rift_length_m * 0.5 &&
          y > -72.0 && y < -46.0) {
        z = std::min(z, -16.0);
        crush_w = std::max(crush_w, 0.65f);
      }

      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(y));
      pos.push_back(static_cast<float>(z));
      nrm.push_back(0.0f); nrm.push_back(0.0f); nrm.push_back(1.0f);

      const double fold = 5.5 * std::sin(x * 0.0085 + 0.3) + 2.2 * std::cos(x * 0.022);
      const double yf = y + fold;
      const float band = 0.04f * std::sin(static_cast<float>(yf) * 0.9f);
      float cr = 0.44f, cg = 0.35f, cb = 0.24f;
      if (yf > -12.0) { cr = 0.46f; cg = 0.37f; cb = 0.25f; }
      else if (yf > -38.0) { cr = 0.62f; cg = 0.45f; cb = 0.29f; }
      else if (yf > -76.0) { cr = 0.53f; cg = 0.51f; cb = 0.45f; }
      else { cr = 0.29f; cg = 0.30f; cb = 0.34f; }
      cr += band; cg += band; cb += band;

      if (crush_w > 0.01f) {
        cr *= (1.0f - 0.52f * crush_w);
        cg *= (1.0f - 0.54f * crush_w);
        cb *= (1.0f - 0.54f * crush_w);
      }
      if (melt_w > 0.01f) {
        cr = std::min(1.0f, cr * 0.3f + 1.00f * melt_w);
        cg = std::min(1.0f, cg * 0.2f + 0.52f * melt_w);
        cb = std::min(1.0f, cb * 0.1f + 0.12f * melt_w);
      }
      if (p_ring > 0.01f) {
        cr = std::min(1.0f, cr + 0.78f * p_ring);
        cg = std::min(1.0f, cg + 0.48f * p_ring);
        cb = std::min(1.0f, cb + 0.14f * p_ring);
      }

      col.push_back(std::clamp(cr, 0.03f, 1.0f));
      col.push_back(std::clamp(cg, 0.03f, 1.0f));
      col.push_back(std::clamp(cb, 0.03f, 1.0f));
    }
  }

  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  if (!geo->index) {
    std::vector<std::uint32_t> idx;
    idx.reserve(static_cast<std::size_t>((Nx - 1) * (Ny - 1) * 6));
    for (int j = 0; j < Ny - 1; ++j) {
      for (int i = 0; i < Nx - 1; ++i) {
        const std::uint32_t a = static_cast<std::uint32_t>(j * Nx + i);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = static_cast<std::uint32_t>((j + 1) * Nx + i);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(b); idx.push_back(c);
        idx.push_back(b); idx.push_back(d); idx.push_back(c);
      }
    }
    geo->setIndex(std::move(idx));
  }
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
}

}  // namespace

void setKilometerRiftCameraView(KilometerRiftPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
  pe_scene.cutaway_enabled = (pe_scene.view_mode == 1);
  if (pe_scene.front_terrain_mesh) pe_scene.front_terrain_mesh->visible = !pe_scene.cutaway_enabled;
  if (pe_scene.cutaway_wall_mesh) pe_scene.cutaway_wall_mesh->visible = pe_scene.cutaway_enabled;
  if (!pe_scene.camera) return;
  if (pe_scene.view_mode == 1) {
    // Longitudinal 1-km Geological Cutaway along z = 0 showing all 7 buried charges / crustal fault!
    pe_scene.camera->position.set(40.0, 95.0, 620.0);
    pe_scene.camera->lookAt(0.0, -35.0, 0.0);
  } else if (pe_scene.view_mode == 2) {
    // Close-Up: Multi-Span Steel Truss Highway Bridge & Pipeline Tearing Apart Over Opening Rift!
    pe_scene.camera->position.set(245.0, 72.0, 195.0);
    pe_scene.camera->lookAt(75.0, -8.0, 0.0);
  } else if (pe_scene.view_mode == 3) {
    // Dramatic Low-Angle Rim-to-Rim Canyon Vista Looking Straight Down the Full 1-Kilometer Chasm!
    pe_scene.camera->position.set(-595.0, 62.0, 68.0);
    pe_scene.camera->lookAt(80.0, -18.0, 0.0);
  } else {
    // Default View 0: Sweeping Aerial Helicopter Overview of the Full 1.2 km Rift Valley!
    pe_scene.camera->position.set(-220.0, 235.0, 490.0);
    pe_scene.camera->lookAt(15.0, -15.0, -10.0);
  }
  pe_scene.camera->updateMatrixWorld(true);
}

KilometerRiftPeScene buildKilometerRift3DPEScene(const KilometerRift3DSolver& sim) {
#ifndef __EMSCRIPTEN__
  ensureNativeDriveSimTreeGlbsLoaded();
#endif
  KilometerRiftPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_kilometer_rift_96";
  out.scene->background = fs::Color(0xa6c4dfu);
  out.scene->fog = fs::make<fs::Fog>(fs::Color(0xc2d5e6u), 620.0, 2100.0);

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 1.5, 3200.0);
  setKilometerRiftCameraView(out, 0);
  out.camera->updateProjectionMatrix();

  out.scene->add(fs::hemisphereLight(fs::Color(0xd2e6f8u), fs::Color(0x524c42u), 0.82));
  auto sun = fs::directionalLight(fs::Color(0xfff0d4u), 1.65);
  sun->position.set(360.0, 480.0, 320.0);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(0.0, -10.0, 0.0);
  out.scene->add(sun->target);
  sun->castShadow = true;
  sun->shadow.mapSize.set(2048, 2048);
  sun->shadow.bias = -0.0005;
  sun->shadow.normalBias = 0.4;
  sun->shadow.camera = fs::orthographicCamera(-620.0, 620.0, 320.0, -320.0, 20.0, 1400.0);
  out.scene->add(sun);

  auto rim = fs::directionalLight(fs::Color(0x88b4e6u), 0.36);
  rim->position.set(-340.0, 180.0, -280.0);
  rim->target = sun->target;
  out.scene->add(rim);

  // Daylight Cloud Sky Dome (fog-exempt) + Distant Mountain Range Horizon!
  fs::MaterialParams skyp{};
  skyp.map = proceduralDaylightCloudSkyTexture();
  skyp.color = fs::Color(0xffffffu);
  skyp.side = fs::Side::Double;
  skyp.depthWrite = false;
  skyp.fog = false;
  auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(2200.0, 28, 16), fs::basic(skyp));
  sky_dome->position.set(0.0, 60.0, 0.0);
  out.scene->add(sky_dome);

  fs::MaterialParams mtn_p{};
  mtn_p.color = fs::Color(0x8fa0acu);
  mtn_p.shininess = 2.0;
  auto mtn_mat = fs::phong(mtn_p);
  const double mtns[6][5] = {
      {-850.0, -760.0, 320.0, 75.0, 180.0}, {-180.0, -840.0, 380.0, 88.0, 190.0},
      { 520.0, -790.0, 340.0, 80.0, 180.0}, {-940.0, -180.0, 220.0, 62.0, 310.0},
      { 960.0, -140.0, 230.0, 66.0, 310.0}, {   0.0,  860.0, 420.0, 72.0, 180.0},
  };
  for (int mi = 0; mi < 6; ++mi) {
    auto mm = fs::make<fs::Mesh>(fs::cylinderGeometry(0.45, 1.0, 1.0, 9), mtn_mat);
    mm->position.set(mtns[mi][0], mtns[mi][3] * 0.42 - 12.0, mtns[mi][1]);
    mm->scale.set(mtns[mi][2], mtns[mi][3], mtns[mi][4]);
    out.scene->add(mm);
  }

  // 1. Dynamic 1,200 m x 480 m Split Terrain Meshes + Longitudinal Cutaway Wall!
  fs::MaterialParams terr_p{};
  terr_p.vertexColors = true;
  terr_p.shininess = 6.0;
  terr_p.side = fs::Side::Double;
  auto terr_mat = fs::phong(terr_p);

  auto rear_geo = fs::make<fs::BufferGeometry>();
  buildKilometerRiftTerrainHalfGeometry(rear_geo, sim, true);
  out.rear_terrain_mesh = fs::make<fs::Mesh>(rear_geo, terr_mat);
  out.rear_terrain_mesh->receiveShadow = true;
  out.scene->add(out.rear_terrain_mesh);

  auto front_geo = fs::make<fs::BufferGeometry>();
  buildKilometerRiftTerrainHalfGeometry(front_geo, sim, false);
  out.front_terrain_mesh = fs::make<fs::Mesh>(front_geo, terr_mat);
  out.front_terrain_mesh->receiveShadow = true;
  out.front_terrain_mesh->visible = !out.cutaway_enabled;
  out.scene->add(out.front_terrain_mesh);

  fs::MaterialParams cut_p{};
  cut_p.vertexColors = true;
  cut_p.shininess = 8.0;
  cut_p.side = fs::Side::Double;
  auto cut_geo = fs::make<fs::BufferGeometry>();
  buildKilometerRiftCutawayWallGeometry(cut_geo, sim);
  out.cutaway_wall_mesh = fs::make<fs::Mesh>(cut_geo, fs::phong(cut_p));
  out.cutaway_wall_mesh->visible = out.cutaway_enabled;
  out.scene->add(out.cutaway_wall_mesh);

  // Outer perimeter rock skirts (Left/Right/Back/Front/Bottom — hollow interior so 60 m canyon stays 100% unobstructed!)
  out.skirt_group = fs::make<fs::Group>();
  fs::MaterialParams sk_p{};
  sk_p.color = fs::Color(0x524c44u);
  sk_p.map = proceduralConcreteMasonryTexture();
  sk_p.shininess = 4.0;
  auto sk_mat = fs::phong(sk_p);
  const double HX = KilometerRift3DSolver::kHalfX;
  const double HZ = KilometerRift3DSolver::kHalfZ;
  const double D = KilometerRift3DSolver::kCutDepthM;
  auto lw = fs::make<fs::Mesh>(fs::boxGeometry(2.0, D, HZ), sk_mat);
  lw->position.set(-HX - 1.0, -D * 0.5, -HZ * 0.5);
  out.skirt_group->add(lw);
  auto rw = fs::make<fs::Mesh>(fs::boxGeometry(2.0, D, HZ), sk_mat);
  rw->position.set(HX + 1.0, -D * 0.5, -HZ * 0.5);
  out.skirt_group->add(rw);
  auto bw = fs::make<fs::Mesh>(fs::boxGeometry(HX * 2.0, D, 2.0), sk_mat);
  bw->position.set(0.0, -D * 0.5, -HZ - 1.0);
  out.skirt_group->add(bw);
  auto bot = fs::make<fs::Mesh>(fs::boxGeometry(HX * 2.0, 2.0, HZ), sk_mat);
  bot->position.set(0.0, -D - 1.0, -HZ * 0.5);
  out.skirt_group->add(bot);
  out.scene->add(out.skirt_group);

  // 2. Boiling Incandescent Subsurface Cavity Cores (visible along z=0 in View 1 Longitudinal Cutaway!)
  for (std::size_t ci = 0; ci < sim.charges().size(); ++ci) {
    fs::UniformPtr ut, uh;
    auto cm = fs::make<fs::Mesh>(
        fs::sphereGeometry(1.0, 24, 16),
        createVolumetricBlastFireballMaterial(ut, uh, "km_rift_cavity"));
    cm->visible = false;
    out.scene->add(cm);
    out.cavity_meshes.push_back(std::move(cm));
    out.cavity_times.push_back(std::move(ut));
    out.cavity_heats.push_back(std::move(uh));
  }

  // 3. All 6-DOF Megaboulders, Steel Truss Highway Bridge, Oil/Gas Pipeline, Brick Depot & HV Pylons!
  std::vector<std::shared_ptr<fs::BufferGeometry>> rock_geos;
  for (int g = 0; g < 6; ++g) rock_geos.push_back(makeFacetedRockBoulderGeometry(g * 23 + 9));

  fs::MaterialParams rm[4]{};
  rm[0].color = fs::Color(0x6d5840u); rm[1].color = fs::Color(0x9a704au);
  rm[2].color = fs::Color(0x888479u); rm[3].color = fs::Color(0x4e5258u);
  std::shared_ptr<fs::Material> rock_mats[4];
  for (int m = 0; m < 4; ++m) {
    rm[m].map = proceduralConcreteMasonryTexture();
    rm[m].shininess = 8.0;
    rock_mats[m] = fs::phong(rm[m]);
  }

  fs::MaterialParams br_steel_p{};
  br_steel_p.color = fs::Color(0xc44834u);  // Iconic rust-red steel highway truss bridge!
  br_steel_p.map = proceduralBrushedMetalTexture();
  br_steel_p.shininess = 30.0;
  auto br_steel_mat = fs::phong(br_steel_p);

  fs::MaterialParams pier_p{};
  pier_p.color = fs::Color(0x9d9a92u);
  pier_p.map = proceduralConcreteMasonryTexture();
  pier_p.shininess = 10.0;
  auto pier_mat = fs::phong(pier_p);

  fs::MaterialParams pipe_p{};
  pipe_p.color = fs::Color(0xdca928u);  // High-visibility industrial yellow steel gas/oil pipeline!
  pipe_p.map = proceduralBrushedMetalTexture();
  pipe_p.shininess = 42.0;
  auto pipe_mat = fs::phong(pipe_p);

  fs::MaterialParams brick_p{};
  brick_p.color = fs::Color(0x984a36u);
  brick_p.map = proceduralRedClayBrickTexture();
  brick_p.shininess = 8.0;
  auto brick_mat = fs::phong(brick_p);

  fs::MaterialParams roof_p{};
  roof_p.color = fs::Color(0x627382u);
  roof_p.map = proceduralBrushedMetalTexture();
  roof_p.shininess = 26.0;
  roof_p.side = fs::Side::Double;
  auto roof_mat = fs::phong(roof_p);

  fs::MaterialParams pylon_p{};
  pylon_p.color = fs::Color(0x4a545eu);
  pylon_p.map = proceduralBrushedMetalTexture();
  pylon_p.shininess = 34.0;
  auto pylon_mat = fs::phong(pylon_p);

  for (const auto& b : sim.bodies()) {
    std::shared_ptr<fs::Mesh> m;
    if (b.kind == 0 || b.kind == 1) {
      m = fs::make<fs::Mesh>(rock_geos[static_cast<std::size_t>(b.id % 6)], rock_mats[b.variant % 4]);
      m->scale.set(b.hx, b.hy, b.hz);
    } else if (b.kind == 2) {
      m = fs::make<fs::Mesh>(fs::boxGeometry(b.hx * 2.0, b.hy * 2.0, b.hz * 2.0), br_steel_mat);
    } else if (b.kind == 3) {
      m = fs::make<fs::Mesh>(fs::boxGeometry(b.hx * 2.0, b.hy * 2.0, b.hz * 2.0), pier_mat);
    } else if (b.kind == 4) {
      m = fs::make<fs::Mesh>(fs::cylinderGeometry(b.hx, b.hx, b.hz * 2.0, 10), pipe_mat);
      m->rotation.set(0.5 * 3.14159265358979323846, 0.0, 0.0);
    } else if (b.kind == 5) {
      m = fs::make<fs::Mesh>(fs::boxGeometry(b.hx * 2.0, b.hy * 2.0, b.hz * 2.0), brick_mat);
    } else if (b.kind == 6) {
      m = fs::make<fs::Mesh>(fs::boxGeometry(b.hx * 2.0, b.hy * 2.0, b.hz * 2.0), roof_mat);
    } else {
      m = fs::make<fs::Mesh>(fs::cylinderGeometry(b.hx * 0.35, b.hx, b.hy * 2.0, 4), pylon_mat);
    }
    m->position.set(b.x, b.y, b.z);
    m->castShadow = true;
    m->receiveShadow = true;
    m->visible = b.active;
    out.scene->add(m);
    out.body_meshes.push_back(std::move(m));
  }

  // 4. 20 Genuine DriveSim High+ CC0 GLB Trees on the surrounding 1.2 km highland valley!
  out.trees_group = fs::make<fs::Group>();
  out.scene->add(out.trees_group);
  populateDriveSimBlastTreeList(*out.trees_group, out.tree_units, out.built_glb_mask, sim.trees());

  // 5. Kilometer-Scale Volumetric Dust Curtains & Incandescent Gas Jets / Pipeline Fire!
  auto d_geo = fs::make<fs::BufferGeometry>();
  d_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -200.0f, 0.0f}, 3));
  d_geo->setAttribute("color", fs::attr(std::vector<float>{0.64f, 0.54f, 0.42f}, 3));
  out.dust_cloud = fs::make<fs::Points>(d_geo, createVolumetricPlumeMaterial(116.0, false, "km_rift_dust"));
  out.dust_cloud->visible = false;
  out.scene->add(out.dust_cloud);

  auto f_geo = fs::make<fs::BufferGeometry>();
  f_geo->setAttribute("position", fs::attr(std::vector<float>{0.0f, -200.0f, 0.0f}, 3));
  f_geo->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.58f, 0.16f}, 3));
  out.fire_cloud = fs::make<fs::Points>(f_geo, createVolumetricPlumeMaterial(64.0, true, "km_rift_fire"));
  out.fire_cloud->visible = false;
  out.scene->add(out.fire_cloud);

  syncKilometerRift3DPEScene(out, sim);
  return out;
}

void syncKilometerRift3DPEScene(KilometerRiftPeScene& pe_scene, const KilometerRift3DSolver& sim) {
  const auto& sum = sim.lastSummary();
  const int cur_mask = driveSimTreeGlbLoadedMask();
  if (cur_mask != pe_scene.built_glb_mask || pe_scene.tree_units.size() != sim.trees().size()) {
    if (pe_scene.trees_group) {
      populateDriveSimBlastTreeList(*pe_scene.trees_group, pe_scene.tree_units, pe_scene.built_glb_mask, sim.trees());
    }
  }

  if (pe_scene.rear_terrain_mesh && pe_scene.rear_terrain_mesh->geometry) {
    buildKilometerRiftTerrainHalfGeometry(pe_scene.rear_terrain_mesh->geometry, sim, true);
  }
  if (pe_scene.front_terrain_mesh && pe_scene.front_terrain_mesh->geometry) {
    pe_scene.front_terrain_mesh->visible = !pe_scene.cutaway_enabled;
    if (!pe_scene.cutaway_enabled) {
      buildKilometerRiftTerrainHalfGeometry(pe_scene.front_terrain_mesh->geometry, sim, false);
    }
  }
  if (pe_scene.cutaway_wall_mesh && pe_scene.cutaway_wall_mesh->geometry) {
    pe_scene.cutaway_wall_mesh->visible = pe_scene.cutaway_enabled;
    if (pe_scene.cutaway_enabled) {
      buildKilometerRiftCutawayWallGeometry(pe_scene.cutaway_wall_mesh->geometry, sim);
    }
  }

  const auto& chgs = sim.charges();
  for (std::size_t ci = 0; ci < pe_scene.cavity_meshes.size() && ci < chgs.size(); ++ci) {
    auto& cm = pe_scene.cavity_meshes[ci];
    if (!cm) continue;
    const bool vis = pe_scene.cutaway_enabled && chgs[ci].detonated && chgs[ci].cavity_r_m > 1.0 &&
                     sim.config().technique != RiftBlastTechnique::KarstCavernCollapse;
    cm->visible = vis;
    if (vis) {
      const double rv = chgs[ci].cavity_r_m * 0.92;
      cm->position.set(chgs[ci].x, chgs[ci].y, -rv * 0.25);
      cm->scale.set(rv, rv * 0.90, rv * 0.55);
      if (ci < pe_scene.cavity_times.size() && pe_scene.cavity_times[ci]) pe_scene.cavity_times[ci]->value = sum.sim_time_s;
      if (ci < pe_scene.cavity_heats.size() && pe_scene.cavity_heats[ci]) {
        pe_scene.cavity_heats[ci]->value = std::clamp((chgs[ci].temp_k - 320.0) / 2200.0, 0.20, 1.45);
      }
    }
  }

  const auto& bs = sim.bodies();
  for (std::size_t i = 0; i < pe_scene.body_meshes.size() && i < bs.size(); ++i) {
    auto& m = pe_scene.body_meshes[i];
    if (!m) continue;
    const auto& b = bs[i];
    const bool hide_front = (pe_scene.cutaway_enabled && b.z > 4.0);
    m->visible = b.active && !hide_front;
    if (m->visible) {
      m->position.set(b.x, b.y, b.z);
      if (b.kind == 4) {
        m->rotation.set(0.5 * 3.14159265358979323846 + b.rx, b.ry, b.rz);
      } else {
        m->rotation.set(b.rx, b.ry, b.rz);
      }
    }
  }

  const auto& trs = sim.trees();
  for (std::size_t i = 0; i < pe_scene.tree_units.size() && i < trs.size(); ++i) {
    auto& unit = pe_scene.tree_units[i];
    const auto& tr = trs[i];
    const bool hide_front = (pe_scene.cutaway_enabled && tr.z > 4.0);
    unit.root_group->visible = !hide_front;
    if (hide_front) continue;
    const double ty = sim.sampleTerrainY(tr.x, tr.z);
    const double cy = std::cos(tr.yaw_rad), sy = std::sin(tr.yaw_rad);
    const double loc_dx = tr.blast_dir_x * cy - tr.blast_dir_z * sy;
    const double loc_dz = tr.blast_dir_x * sy + tr.blast_dir_z * cy;
    const double inv_h = 1.0 / std::max(0.5, unit.model_height);
    const double snap_h = (tr.failure == TreeFailureState::SnappedMidTrunk) ? tr.snap_height_norm : -1.0;

    unit.root_group->position.set(tr.x, ty, tr.z);
    unit.root_group->rotation.set(0.0, tr.yaw_rad, 0.0);
    for (auto& h : unit.lower_handles) {
      h.u_blast_a->value = fs::Vector4(loc_dx, loc_dz, tr.bend_rad, tr.crown_whip_rad);
      h.u_blast_b->value = fs::Vector4(unit.model_min_y, inv_h, tr.flutter_amp, sum.sim_time_s);
      h.u_blast_c->value = fs::Vector4(snap_h, 0.0, tr.leaf_keep, tr.scorch);
      if (h.u_blast_d) h.u_blast_d->value = fs::Vector4(tr.branch_keep, 1.0, unit.model_cx, unit.model_cz);
    }
    if (tr.failure == TreeFailureState::SnappedMidTrunk && !unit.upper_handles.empty()) {
      unit.upper_group->visible = true;
      unit.upper_group->position.set(tr.upper_x, tr.upper_y, tr.upper_z);
      unit.upper_group->rotation.set(tr.upper_rx, tr.yaw_rad + tr.upper_ry, tr.upper_rz);
    } else {
      unit.upper_group->visible = false;
    }
  }

  const auto& pts = sim.particles();
  std::vector<float> dp, dc, fp, fc;
  for (const auto& p : pts) {
    const float fade = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.2, p.max_age_s), 0.14, 0.92));
    if (p.kind == 0 || p.kind == 1) {
      dp.push_back(static_cast<float>(p.x));
      dp.push_back(static_cast<float>(p.y));
      dp.push_back(static_cast<float>(p.z));
      const float ht = static_cast<float>(std::clamp(p.heat, 0.0, 1.0));
      dc.push_back(std::min(1.0f, (0.64f + 0.36f * ht) * fade));
      dc.push_back(std::min(1.0f, (0.54f + 0.18f * ht) * fade));
      dc.push_back(std::min(1.0f, (0.42f - 0.14f * ht) * fade));
    } else {
      fp.push_back(static_cast<float>(p.x));
      fp.push_back(static_cast<float>(p.y));
      fp.push_back(static_cast<float>(p.z));
      fc.push_back(1.00f * fade);
      fc.push_back(0.56f * fade);
      fc.push_back(0.14f * fade);
    }
  }
  if (pe_scene.dust_cloud && pe_scene.dust_cloud->geometry) {
    if (!dp.empty()) {
      pe_scene.dust_cloud->geometry->setAttribute("position", fs::attr(std::move(dp), 3));
      pe_scene.dust_cloud->geometry->setAttribute("color", fs::attr(std::move(dc), 3));
      pe_scene.dust_cloud->geometry->computeBoundingSphere();
      pe_scene.dust_cloud->visible = true;
    } else {
      pe_scene.dust_cloud->visible = false;
    }
  }
  if (pe_scene.fire_cloud && pe_scene.fire_cloud->geometry) {
    if (!fp.empty()) {
      pe_scene.fire_cloud->geometry->setAttribute("position", fs::attr(std::move(fp), 3));
      pe_scene.fire_cloud->geometry->setAttribute("color", fs::attr(std::move(fc), 3));
      pe_scene.fire_cloud->geometry->computeBoundingSphere();
      pe_scene.fire_cloud->visible = true;
    } else {
      pe_scene.fire_cloud->visible = false;
    }
  }
  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 97: Deep 3D Microsecond Armor Penetration & Multi-Layer Cutaway Lab
// ============================================================================
namespace {

void deepArmorBaseRgb(DeepArmorLayerMat mat, double u_frac, double v_m, float& r, float& g, float& b) noexcept {
  // Subtle micro-machined grain / multi-ply internal cross-section texture!
  const float grain = 0.025f * std::sin(static_cast<float>(v_m * 145.0 + u_frac * 28.0));
  switch (mat) {
    case DeepArmorLayerMat::RhaSteel: {
      // Classic rolled homogeneous armor steel (gunmetal-slate with subtle rolling bands)
      const float band = 0.03f * std::sin(static_cast<float>(u_frac * 18.0));
      r = 0.42f + band + grain;
      g = 0.46f + band + grain;
      b = 0.51f + band + grain;
      break;
    }
    case DeepArmorLayerMat::HhaSteel: {
      // High-Hardness Faceplate (brighter cold quenched blue-silver steel)
      r = 0.56f + grain;
      g = 0.61f + grain;
      b = 0.68f + grain;
      break;
    }
    case DeepArmorLayerMat::SicCeramic: {
      // Sintered Silicon Carbide hexagonal/square ceramic tile seams visible on cutaway!
      const double tile_pos = std::fmod(std::abs(v_m + 1.0), 0.095);
      const bool seam = (tile_pos < 0.005 || tile_pos > 0.090);
      r = seam ? 0.10f : (0.20f + grain);
      g = seam ? 0.11f : (0.23f + grain);
      b = seam ? 0.14f : (0.28f + grain);
      break;
    }
    case DeepArmorLayerMat::B4cCeramic: {
      // Ultra-hard Boron Carbide (dark glossy graphite-indigo ceramic)
      r = 0.16f + grain;
      g = 0.18f + grain;
      b = 0.25f + grain;
      break;
    }
    case DeepArmorLayerMat::NeraSandwich: {
      // Iconic Chobham/NERA alternating thin steel plates + dark-teal rubber elastomer interlayers!
      const int ply = static_cast<int>(std::floor(u_frac * 5.0));
      const bool is_elastomer = (ply % 2 == 1);
      if (is_elastomer) {
        r = 0.11f; g = 0.24f; b = 0.26f;
      } else {
        r = 0.50f + grain; g = 0.54f + grain; b = 0.58f + grain;
      }
      break;
    }
    case DeepArmorLayerMat::EraExplosive: {
      // Kontakt-5 ERA cassette: outer olive-steel flyer + yellow-amber PBX explosive core + rear steel!
      if (u_frac > 0.26 && u_frac < 0.74) {
        r = 0.84f; g = 0.62f; b = 0.16f;  // Energetic PBX explosive slab visible on cutaway edge!
      } else {
        r = 0.30f + grain; g = 0.37f + grain; b = 0.22f + grain;  // Military olive-drab flyer steel
      }
      break;
    }
    case DeepArmorLayerMat::UhmwpeDyneema: {
      // Laminated white-ivory Dyneema polyethylene unidirectional plies
      const float ply_s = 0.04f * std::sin(static_cast<float>(u_frac * 52.0));
      r = 0.85f + ply_s; g = 0.87f + ply_s; b = 0.89f + ply_s;
      break;
    }
    case DeepArmorLayerMat::KevlarSpallLiner: {
      // Woven golden-aramid spall liner
      const float weave = 0.05f * std::sin(static_cast<float>(v_m * 180.0));
      r = 0.78f + weave; g = 0.64f + weave; b = 0.26f + weave;
      break;
    }
    case DeepArmorLayerMat::BallisticClay: {
      // Translucent amber-ochre Roma Plastilina / ballistic gelatin witness block
      r = 0.82f + grain; g = 0.62f + grain; b = 0.32f + grain;
      break;
    }
    default:
      r = 0.45f; g = 0.48f; b = 0.52f;
      break;
  }
}

void applyBlackbodyThermalColor(double temp_k, float& r, float& g, float& b) noexcept {
  if (temp_k <= 380.0) return;
  const float ht = static_cast<float>(std::clamp((temp_k - 380.0) / 1850.0, 0.0, 1.0));
  // 400K->750K dark cherry -> 1100K bright red-orange -> 1600K molten yellow-orange -> 2200K blinding white-gold!
  float tr = 0.0f, tg = 0.0f, tb = 0.0f;
  if (ht < 0.35f) {
    const float k = ht / 0.35f;
    tr = 0.42f + 0.56f * k;
    tg = 0.08f + 0.14f * k;
    tb = 0.03f;
  } else if (ht < 0.72f) {
    const float k = (ht - 0.35f) / 0.37f;
    tr = 1.00f;
    tg = 0.22f + 0.56f * k;
    tb = 0.04f + 0.14f * k;
  } else {
    const float k = (ht - 0.72f) / 0.28f;
    tr = 1.00f;
    tg = 0.78f + 0.22f * k;
    tb = 0.18f + 0.78f * k;
  }
  const float blend = std::clamp(ht * 1.45f, 0.0f, 1.0f);
  r = r * (1.0f - blend) + tr * blend;
  g = g * (1.0f - blend) + tg * blend;
  b = b * (1.0f - blend) + tb * blend;
}

void buildDeepArmorLayerGeometry(const std::shared_ptr<fs::BufferGeometry>& geo,
                                 const DeepArmorPenetration3DSolver& sim,
                                 std::size_t layer_idx,
                                 bool is_cutaway) {
  const auto& layers = sim.layers();
  if (layer_idx >= layers.size()) return;
  const auto& ly = layers[layer_idx];
  const auto& slices = ly.slices;
  const int nu = static_cast<int>(slices.size());
  if (nu < 2) return;

  constexpr int nv_cut = 41;
  constexpr int nv_face = 25;
  constexpr int nw_face = 21;
  const double hy = sim.plateHalfHeightM();
  const double wz = sim.plateHalfDepthM();
  const double w_min = -wz;
  const double w_max = is_cutaway ? 0.0 : wz;
  const bool is_ceramic =
      (ly.material == DeepArmorLayerMat::SicCeramic || ly.material == DeepArmorLayerMat::B4cCeramic);
  const bool is_nera = (ly.material == DeepArmorLayerMat::NeraSandwich);

  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<float> col;
  std::vector<std::uint32_t> idx;
  pos.reserve(6500);
  nrm.reserve(6500);
  col.reserve(6500);
  idx.reserve(12000);

  auto pushVert = [&](double u, double v, double w, float cr, float cg, float cb) -> std::uint32_t {
    double wx = 0.0, wy = 0.0, wz_out = 0.0;
    sim.plateLocalToWorld(u, v, w, wx, wy, wz_out);
    const std::uint32_t id = static_cast<std::uint32_t>(pos.size() / 3);
    pos.push_back(static_cast<float>(wx));
    pos.push_back(static_cast<float>(wy));
    pos.push_back(static_cast<float>(wz_out));
    nrm.push_back(0.0f);
    nrm.push_back(0.0f);
    nrm.push_back(1.0f);
    col.push_back(std::clamp(cr, 0.02f, 1.0f));
    col.push_back(std::clamp(cg, 0.02f, 1.0f));
    col.push_back(std::clamp(cb, 0.02f, 1.0f));
    return id;
  };

  // 1. Cutaway (+w = 0) or Right Exterior (+w = +W_z) Cross-Section Face (Nu x Nv_cut)
  // In cutaway mode, carves a true 3D hollowed semicircular penetration tunnel into -w with blackbody glow!
  const std::uint32_t cut_base = static_cast<std::uint32_t>(pos.size() / 3);
  for (int j = 0; j < nv_cut; ++j) {
    const double vf = -1.0 + 2.0 * static_cast<double>(j) / static_cast<double>(nv_cut - 1);
    const double v = vf * hy;
    for (int i = 0; i < nu; ++i) {
      const auto& sl = slices[static_cast<std::size_t>(i)];
      const double uf = static_cast<double>(i) / static_cast<double>(nu - 1);
      double u = ly.u0_m + sl.u_local_m;
      double w = w_max;
      const double dv = std::abs(v - sl.center_v_m);

      float cr = 0.5f, cg = 0.5f, cb = 0.5f;
      deepArmorBaseRgb(ly.material, uf, v, cr, cg, cb);

      // Sculpt entry rolled-back lip (-u) and exit back-face plastic dome / BFS (+u)
      if (i == 0 && ly.entry_lip_m > 0.001 && sl.radius_m > 0.002) {
        const double rim_d = std::abs(dv - sl.radius_m * 1.15);
        const double lip_w = std::exp(-(rim_d * rim_d) / std::max(1e-5, sl.radius_m * sl.radius_m * 0.55));
        u -= ly.entry_lip_m * lip_w;
      }
      if (i == nu - 1 && ly.exit_bulge_m > 0.001) {
        const double bulge_r = std::max(0.055, sl.radius_m * 2.4);
        const double dome_w = std::exp(-(dv * dv) / (bulge_r * bulge_r));
        u += ly.exit_bulge_m * dome_w;
      }
      // NERA bulging steel-elastomer sandwich plates visibly bow outward along the channel!
      if (is_nera && ly.nera_bulge_m > 0.002 && dv < 0.14) {
        const double bow = std::sin(uf * 3.14159265358979323846) * std::exp(-(dv * dv) / (0.08 * 0.08));
        u += ((uf < 0.5) ? -1.0 : 1.0) * ly.nera_bulge_m * 0.55 * bow;
      }

      if (is_cutaway) {
        // Real 3D semicircular hollowed bore recess into -w!
        if (sl.radius_m > 0.002 && dv < sl.radius_m * 1.02) {
          const double q = std::min(1.0, dv / std::max(0.002, sl.radius_m));
          w = -std::min(wz * 0.85, sl.radius_m * std::sqrt(std::max(0.0, 1.0 - q * q)));
          // Incandescent blackbody molten shear layer inside the carved tunnel!
          const double rim_hot = sl.wall_temp_k * (0.86 + 0.14 * (1.0 - q));
          applyBlackbodyThermalColor(rim_hot, cr, cg, cb);
        } else if (sl.radius_m > 0.002 && dv < sl.radius_m * 2.1) {
          // Heat-affected zone (HAZ) tempering / scorched halo right around the bore wall!
          const double haz = 1.0 - (dv - sl.radius_m) / std::max(0.005, sl.radius_m * 1.1);
          const double t_haz = 293.0 + (sl.wall_temp_k - 293.0) * 0.42 * haz * haz;
          applyBlackbodyThermalColor(t_haz, cr, cg, cb);
        }

        // Visible 65 deg Hertzian ceramic comminution fracture cone inside SiC/B4C!
        if (is_ceramic && ly.ceramic_cone_r_m > 0.008) {
          const double cone_r_here = std::max(0.014, ly.ceramic_cone_r_m * (0.28 + 0.72 * uf));
          if (dv < cone_r_here && dv >= sl.radius_m) {
            const float crack = 0.5f + 0.5f * std::sin(static_cast<float>(v * 210.0 + u * 260.0));
            const float cf = static_cast<float>(1.0 - dv / cone_r_here);
            cr = cr * (1.0f - 0.55f * cf) + 0.62f * cf * crack * (1.0f - 0.5f * cf);
            cg = cg * (1.0f - 0.55f * cf) + 0.74f * cf * crack * (1.0f - 0.5f * cf);
            cb = cb * (1.0f - 0.40f * cf) + 0.92f * cf * crack;
          }
        }

        // Live propagating elastic-plastic P-wave / tensile stress contour across the cutaway face!
        if (sl.stress_01 > 0.04) {
          const double rad_falloff = std::exp(-(dv * dv) / (0.20 * 0.20));
          const float sw = static_cast<float>(sl.stress_01 * rad_falloff);
          // Luminous cyan-blue compression/tension wave highlight (contrasts vividly with hot orange bore!)
          cr = std::min(1.0f, cr + 0.14f * sw);
          cg = std::min(1.0f, cg + 0.58f * sw);
          cb = std::min(1.0f, cb + 0.85f * sw);
        }
      }

      pushVert(u, v, w, cr, cg, cb);
    }
  }
  for (int j = 0; j < nv_cut - 1; ++j) {
    for (int i = 0; i < nu - 1; ++i) {
      const std::uint32_t a = cut_base + static_cast<std::uint32_t>(j * nu + i);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(nu);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(b); idx.push_back(d);
      idx.push_back(a); idx.push_back(d); idx.push_back(c);
    }
  }

  // 2. Front Impact Face (u = u0, outward normal -e_u) with REAL open circular crater hole + raised jagged petals!
  const auto& sl_front = slices.front();
  const std::uint32_t front_base = static_cast<std::uint32_t>(pos.size() / 3);
  for (int k = 0; k < nw_face; ++k) {
    const double wf = static_cast<double>(k) / static_cast<double>(nw_face - 1);
    const double w = w_min + wf * (w_max - w_min);
    for (int j = 0; j < nv_face; ++j) {
      const double vf = -1.0 + 2.0 * static_cast<double>(j) / static_cast<double>(nv_face - 1);
      const double v = vf * hy;
      const double dv = v - sl_front.center_v_m;
      const double r = std::hypot(dv, w);
      double u = ly.u0_m;
      float cr = 0.5f, cg = 0.5f, cb = 0.5f;
      deepArmorBaseRgb(ly.material, 0.0, v, cr, cg, cb);

      if (sl_front.radius_m > 0.002) {
        if (r < sl_front.radius_m * 2.2) {
          const double ang = std::atan2(dv, w);
          const double petal_mod = 0.72 + 0.38 * std::cos(6.0 * ang);
          const double rim = std::abs(r - sl_front.radius_m * 1.15);
          const double lip_w = std::exp(-(rim * rim) / std::max(1e-5, sl_front.radius_m * sl_front.radius_m * 0.45));
          u -= ly.entry_lip_m * petal_mod * lip_w;
          const double t_lip = 293.0 + (sl_front.wall_temp_k - 293.0) * std::clamp(lip_w * 0.95, 0.0, 1.0);
          applyBlackbodyThermalColor(t_lip, cr, cg, cb);
        }
      }
      pushVert(u, v, w, cr, cg, cb);
    }
  }
  for (int k = 0; k < nw_face - 1; ++k) {
    const double w_mid = w_min + (static_cast<double>(k) + 0.5) / static_cast<double>(nw_face - 1) * (w_max - w_min);
    for (int j = 0; j < nv_face - 1; ++j) {
      const double v_mid = (-1.0 + 2.0 * (static_cast<double>(j) + 0.5) / static_cast<double>(nv_face - 1)) * hy;
      // Leave the circular entry hole genuinely OPEN so you can look straight into the hollowed 3D bore!
      if (sl_front.radius_m > 0.004 && std::hypot(v_mid - sl_front.center_v_m, w_mid) < sl_front.radius_m * 0.90) {
        continue;
      }
      const std::uint32_t a = front_base + static_cast<std::uint32_t>(k * nv_face + j);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(nv_face);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(c); idx.push_back(d);
      idx.push_back(a); idx.push_back(d); idx.push_back(b);
    }
  }

  // 3. Rear Exit Face (u = u1, outward normal +e_u) with back-face plastic dome / BFS + open exit petaling!
  const auto& sl_back = slices.back();
  const double u_back = ly.u0_m + ly.thickness_m;
  const std::uint32_t back_base = static_cast<std::uint32_t>(pos.size() / 3);
  for (int k = 0; k < nw_face; ++k) {
    const double wf = static_cast<double>(k) / static_cast<double>(nw_face - 1);
    const double w = w_min + wf * (w_max - w_min);
    for (int j = 0; j < nv_face; ++j) {
      const double vf = -1.0 + 2.0 * static_cast<double>(j) / static_cast<double>(nv_face - 1);
      const double v = vf * hy;
      const double dv = v - sl_back.center_v_m;
      const double r = std::hypot(dv, w);
      double u = u_back;
      float cr = 0.5f, cg = 0.5f, cb = 0.5f;
      deepArmorBaseRgb(ly.material, 1.0, v, cr, cg, cb);

      if (ly.exit_bulge_m > 0.001) {
        const double bulge_r = std::max(0.055, sl_back.radius_m * 2.4);
        const double dome_w = std::exp(-(r * r) / (bulge_r * bulge_r));
        const double ang = std::atan2(dv, w);
        const double petal = ly.perforated ? (0.75 + 0.42 * std::cos(5.0 * ang)) : 1.0;
        u += ly.exit_bulge_m * dome_w * petal;
      }
      if (sl_back.radius_m > 0.002 && r < sl_back.radius_m * 2.2) {
        const double rim_w = std::clamp(1.0 - std::abs(r - sl_back.radius_m) / std::max(0.008, sl_back.radius_m * 1.2), 0.0, 1.0);
        const double t_lip = 293.0 + (sl_back.wall_temp_k - 293.0) * rim_w;
        applyBlackbodyThermalColor(t_lip, cr, cg, cb);
      }
      pushVert(u, v, w, cr, cg, cb);
    }
  }
  for (int k = 0; k < nw_face - 1; ++k) {
    const double w_mid = w_min + (static_cast<double>(k) + 0.5) / static_cast<double>(nw_face - 1) * (w_max - w_min);
    for (int j = 0; j < nv_face - 1; ++j) {
      const double v_mid = (-1.0 + 2.0 * (static_cast<double>(j) + 0.5) / static_cast<double>(nv_face - 1)) * hy;
      if (sl_back.radius_m > 0.004 && std::hypot(v_mid - sl_back.center_v_m, w_mid) < sl_back.radius_m * 0.90) {
        continue;
      }
      const std::uint32_t a = back_base + static_cast<std::uint32_t>(k * nv_face + j);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(nv_face);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(b); idx.push_back(d);
      idx.push_back(a); idx.push_back(d); idx.push_back(c);
    }
  }

  // 4. Watertight Top (+v), Bottom (-v), and Back (-w) Exterior Faces
  float tr = 0.5f, tg = 0.5f, tb = 0.5f;
  deepArmorBaseRgb(ly.material, 0.5, 0.25, tr, tg, tb);
  const double u0 = ly.u0_m;
  const double u1 = u_back;

  auto addQuad = [&](double uA, double vA, double wA,
                     double uB, double vB, double wB,
                     double uC, double vC, double wC,
                     double uD, double vD, double wD, float shade) {
    const std::uint32_t a = pushVert(uA, vA, wA, tr * shade, tg * shade, tb * shade);
    const std::uint32_t b = pushVert(uB, vB, wB, tr * shade, tg * shade, tb * shade);
    const std::uint32_t c = pushVert(uC, vC, wC, tr * shade, tg * shade, tb * shade);
    const std::uint32_t d = pushVert(uD, vD, wD, tr * shade, tg * shade, tb * shade);
    idx.push_back(a); idx.push_back(b); idx.push_back(c);
    idx.push_back(a); idx.push_back(c); idx.push_back(d);
  };
  // Top cap (+e_v)
  addQuad(u0, hy, w_min, u0, hy, w_max, u1, hy, w_max, u1, hy, w_min, 1.05f);
  // Bottom cap (-e_v)
  addQuad(u0, -hy, w_min, u1, -hy, w_min, u1, -hy, w_max, u0, -hy, w_max, 0.78f);
  // Back wall (-e_w)
  addQuad(u0, -hy, w_min, u0, hy, w_min, u1, hy, w_min, u1, -hy, w_min, 0.88f);

  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setAttribute("color", fs::attr(std::move(col), 3));
  geo->setIndex(std::move(idx));
  geo->computeVertexNormals();
  geo->computeBoundingSphere();
}

}  // namespace

void setDeepArmorPenetrationCameraView(DeepArmorPenetrationPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
  pe_scene.cutaway_enabled = (pe_scene.view_mode != 3);
}

DeepArmorPenetrationPeScene buildDeepArmorPenetration3DPEScene(const DeepArmorPenetration3DSolver& sim) {
  DeepArmorPenetrationPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_deep_armor_penetration_97";
  out.scene->background = fs::Color(0x0b1018u);
  setupStudioLightingRig(*out.scene, 0.20, -0.02, -0.04, 1.45, true);
  // Place subtle calibration grid FLUSH with top of ballistic bench (y = -0.457 m) - zero mid-air clipping!
  addEngineeringFloorGrid(*out.scene, 0.22, -0.457, 0.0, 1.35, 22);
  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.01, 20.0);
  out.camera->position.set(-0.18, 0.26, 1.28);
  out.camera->lookAt(0.20, -0.02, -0.04);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);
  out.cutaway_enabled = sim.config().cutaway_mode;

  // 1. Proving-Ground Concrete Ballistic Test Bench + Metric Distance Scale Ticks (-0.5m .. +1.0m)
  {
    fs::MaterialParams fp{};
    fp.color = fs::Color(0x2a313cu);
    fp.map = proceduralBrushedMetalTexture();
    fp.shininess = 28.0;
    auto bench = fs::make<fs::Mesh>(fs::boxGeometry(2.60, 0.08, 1.45), fs::phong(fp));
    bench->position.set(0.25, -0.50, 0.0);
    bench->receiveShadow = true;
    out.scene->add(bench);

    // High-contrast yellow/black 10 cm calibration ruler strip along front edge of test bench!
    fs::MaterialParams y_p{};
    y_p.color = fs::Color(0xfacc15u);
    y_p.emissive = fs::Color(0xca8a04u);
    y_p.emissiveIntensity = 0.28;
    auto y_mat = fs::phong(y_p);
    fs::MaterialParams blk_p{};
    blk_p.color = fs::Color(0x0f172au);
    auto blk_mat = fs::phong(blk_p);
    auto tick_geo = fs::boxGeometry(0.098, 0.008, 0.048);
    for (int i = 0; i < 16; ++i) {
      auto tk = fs::make<fs::Mesh>(tick_geo, (i % 2 == 0) ? y_mat : blk_mat);
      tk->position.set(-0.50 + i * 0.10, -0.456, 0.36);
      out.scene->add(tk);
    }
  }

  // 2. Heavy Bolted Steel Proving-Ground Armor Clamp Fixture (tilted to match obliquity!)
  out.clamp_group = fs::make<fs::Group>();
  {
    fs::MaterialParams cp{};
    cp.color = fs::Color(0x334155u);
    cp.specular = fs::Color(0x94a3b8u);
    cp.shininess = 78.0;
    auto clamp_mat = fs::phong(cp);

    const double u_tot = std::max(0.04, sim.summary().total_stack_thickness_mm * 1e-3);
    const double u_mid = 0.5 * u_tot;
    const double hy = sim.plateHalfHeightM();
    const double wz = sim.plateHalfDepthM();
    const double ob_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);

    // Tilted top & bottom clamp jaws gripping the armor stack along z <= 0 (cutaway-friendly!)
    auto jaws = fs::make<fs::Group>();
    jaws->rotation.z = -ob_rad;
    for (double sy : {-(hy + 0.024), +(hy + 0.024)}) {
      auto jaw = fs::make<fs::Mesh>(fs::boxGeometry(u_tot + 0.06, 0.046, wz + 0.04), clamp_mat);
      jaw->position.set(u_mid, sy, -0.5 * wz);
      jaw->castShadow = true;
      jaw->receiveShadow = true;
      jaws->add(jaw);
    }
    // Rear vertical steel tie-bar connecting top & bottom jaws at back edge z = -wz
    auto back_tie = fs::make<fs::Mesh>(fs::boxGeometry(u_tot + 0.05, hy * 2.0 + 0.09, 0.036), clamp_mat);
    back_tie->position.set(u_mid, 0.0, -(wz + 0.018));
    jaws->add(back_tie);
    out.clamp_group->add(jaws);

    // Heavy floor mounting pedestal anchoring clamp cleanly to test bench at y = -0.46 m
    auto ped = fs::make<fs::Mesh>(fs::boxGeometry(u_tot + 0.16, 0.09, wz + 0.08), clamp_mat);
    ped->position.set(u_mid * std::cos(ob_rad), -0.415, -0.5 * wz);
    ped->castShadow = true;
    ped->receiveShadow = true;
    out.clamp_group->add(ped);
    out.scene->add(out.clamp_group);
  }

  // 3. Dynamic Sculpted 3D Cutaway Multi-Layer Armor Meshes (one per non-AirGap layer!)
  const auto& layers = sim.layers();
  for (std::size_t i = 0; i < layers.size(); ++i) {
    if (layers[i].material == DeepArmorLayerMat::AirGap) {
      out.layer_meshes.push_back(nullptr);
      continue;
    }
    fs::MaterialParams lp{};
    lp.vertexColors = true;
    lp.color = fs::Color(0xffffffu);
    lp.specular = fs::Color(0xcbd5e1u);
    lp.shininess = (layers[i].material == DeepArmorLayerMat::BallisticClay) ? 45.0 : 84.0;
    lp.side = fs::Side::Double;
    if (layers[i].material == DeepArmorLayerMat::BallisticClay) {
      lp.transparent = true;
      lp.opacity = 0.78;
    }
    auto geo = fs::make<fs::BufferGeometry>();
    auto m = fs::make<fs::Mesh>(geo, fs::phong(lp));
    m->castShadow = true;
    m->receiveShadow = true;
    out.scene->add(m);
    out.layer_meshes.push_back(std::move(m));
  }

  // 4. Translucent 65 deg Hertzian Ceramic Fracture Cone Highlight
  {
    fs::MaterialParams ccp{};
    ccp.color = fs::Color(0x60a5fau);
    ccp.emissive = fs::Color(0x3b82f6u);
    ccp.emissiveIntensity = 0.75;
    ccp.transparent = true;
    ccp.opacity = 0.34;
    ccp.depthWrite = false;
    ccp.side = fs::Side::Double;
    out.ceramic_cone_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.18, 1.0, 1.0, 20), fs::phong(ccp));
    out.ceramic_cone_mesh->visible = false;
    out.scene->add(out.ceramic_cone_mesh);
  }

  // 5. Rear Brushed-Steel Ballistic Witness Plate + Grid Bars + 96 Live Glowing Impact Scar Marks!
  out.witness_group = fs::make<fs::Group>();
  {
    fs::MaterialParams wp{};
    wp.color = fs::Color(0x94a3b8u);
    wp.map = proceduralBrushedMetalTexture();
    wp.specular = fs::Color(0xe2e8f0u);
    wp.shininess = 96.0;
    auto plate = fs::make<fs::Mesh>(fs::boxGeometry(0.022, 0.84, 0.64), fs::phong(wp));
    plate->position.set(0.0, -0.02, -0.14);
    plate->castShadow = true;
    plate->receiveShadow = true;
    out.witness_group->add(plate);

    // Witness plate calibration grid bars (subtle dark etched lines every 16 cm)
    fs::MaterialParams gp{};
    gp.color = fs::Color(0x334155u);
    auto grid_mat = fs::phong(gp);
    for (int gi = -2; gi <= 2; ++gi) {
      auto hbar = fs::make<fs::Mesh>(fs::boxGeometry(0.026, 0.005, 0.62), grid_mat);
      hbar->position.set(0.0, gi * 0.16, -0.14);
      out.witness_group->add(hbar);
      auto vbar = fs::make<fs::Mesh>(fs::boxGeometry(0.026, 0.82, 0.005), grid_mat);
      vbar->position.set(0.0, -0.02, -0.14 + gi * 0.14);
      out.witness_group->add(vbar);
    }

    // Twin steel A-frame foot brackets bolting witness plate to bench
    fs::MaterialParams fp{};
    fp.color = fs::Color(0x1e293bu);
    auto foot_mat = fs::phong(fp);
    for (double fz : {-0.40, +0.12}) {
      auto foot = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.04, 0.06), foot_mat);
      foot->position.set(0.05, -0.44, fz);
      out.witness_group->add(foot);
    }
    out.witness_group->position.set(sim.summary().witness_x_m, 0.0, 0.0);
    out.scene->add(out.witness_group);

    // 96 Pooled Glowing Impact Scar Marks directly on front face of witness plate!
    auto mark_geo = fs::cylinderGeometry(1.0, 1.0, 0.008, 12);
    for (int i = 0; i < 96; ++i) {
      fs::MaterialParams mp{};
      mp.color = fs::Color(0xf97316u);
      mp.emissive = fs::Color(0xfef08au);
      mp.emissiveIntensity = 1.6;
      auto mk = fs::make<fs::Mesh>(mark_geo, fs::phong(mp));
      mk->rotation.z = 1.5707963267948966;
      mk->visible = false;
      out.scene->add(mk);
      out.witness_mark_meshes.push_back(std::move(mk));
    }
  }

  // 6. Multi-Part 3D Projectile Assembly (Rod / Copper HEAT Jet / APHE / APCBC / HE-FRAG / 7.62 AP)
  out.proj_group = fs::make<fs::Group>();
  {
    const auto pk = sim.config().projectile;
    const bool is_heat = (pk == DeepProjectileKind::Heat105Shaped);
    const bool is_apfsds = (pk == DeepProjectileKind::Apfsds120Dm53);
    const double d = std::max(0.012, sim.summary().proj_diam_mm * 1e-3);
    const double r = 0.5 * d;

    fs::MaterialParams bp{};
    bp.color = fs::Color(is_heat ? 0xf59e0bu : (is_apfsds ? 0x334155u : 0x475569u));
    bp.specular = fs::Color(0xf8fafcu);
    bp.shininess = 130.0;
    if (is_heat) {
      bp.emissive = fs::Color(0xf97316u);
      bp.emissiveIntensity = 1.35;
    }
    out.proj_body_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(r, r * (is_heat ? 0.45 : 1.0), 1.0, 18), fs::phong(bp));
    out.proj_body_mesh->rotation.z = -1.5707963267948966;
    out.proj_body_mesh->castShadow = true;
    out.proj_group->add(out.proj_body_mesh);

    // Incandescent nose cone (mushrooms & glows blinding white-gold during penetration!)
    fs::MaterialParams np{};
    np.color = fs::Color(is_heat ? 0xfef9c3u : 0x94a3b8u);
    np.emissive = fs::Color(is_heat ? 0x38bdf8u : 0xf97316u);
    np.emissiveIntensity = is_heat ? 1.85 : 0.35;
    np.shininess = 140.0;
    const double nose_len = std::clamp(d * 1.4, 0.022, 0.095);
    out.proj_nose_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.0015, r * 1.02, nose_len, 18), fs::phong(np));
    out.proj_nose_mesh->rotation.z = -1.5707963267948966;
    out.proj_nose_mesh->position.set(-0.5 * nose_len, 0.0, 0.0);
    out.proj_group->add(out.proj_nose_mesh);

    // Copper driving band (authentic brass/copper ring on full-bore shells!)
    fs::MaterialParams cp{};
    cp.color = fs::Color(0xd97706u);
    cp.specular = fs::Color(0xfde68au);
    cp.shininess = 120.0;
    out.proj_band_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(r * 1.08, r * 1.08, std::max(0.012, d * 0.28), 18), fs::phong(cp));
    out.proj_band_mesh->rotation.z = -1.5707963267948966;
    out.proj_band_mesh->visible = !is_apfsds && !is_heat;
    out.proj_group->add(out.proj_band_mesh);

    // 4 Cruciform Tail Stabilizer Fins (APFSDS tungsten dart & HEAT fin stabilizer!)
    out.proj_fins_group = fs::make<fs::Group>();
    fs::MaterialParams finp{};
    finp.color = fs::Color(0x64748bu);
    finp.specular = fs::Color(0xe2e8f0u);
    finp.shininess = 100.0;
    auto fin_mat = fs::phong(finp);
    auto fin_geo = fs::boxGeometry(0.078, r * 3.8, 0.004);
    for (int fi = 0; fi < 4; ++fi) {
      auto fin = fs::make<fs::Mesh>(fin_geo, fin_mat);
      fin->rotation.x = static_cast<double>(fi) * (3.14159265358979323846 * 0.25);
      out.proj_fins_group->add(fin);
    }
    out.proj_fins_group->visible = is_apfsds || is_heat;
    out.proj_group->add(out.proj_fins_group);

    out.scene->add(out.proj_group);
  }

  // 7. Blazing Impact / ERA Flash Core, APHE Internal Detonation Fireball, & Shock Ring
  {
    fs::MaterialParams flp{};
    flp.color = fs::Color(0xfef08au);
    flp.emissive = fs::Color(0xf97316u);
    flp.emissiveIntensity = 2.4;
    flp.transparent = true;
    flp.opacity = 0.82;
    flp.depthWrite = false;
    out.impact_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.08, 16, 12), fs::phong(flp));
    out.impact_flash_mesh->visible = false;
    out.scene->add(out.impact_flash_mesh);

    fs::MaterialParams ap{};
    ap.color = fs::Color(0xfef9c3u);
    ap.emissive = fs::Color(0xf97316u);
    ap.emissiveIntensity = 2.2;
    ap.transparent = true;
    ap.opacity = 0.42;
    ap.depthWrite = false;
    out.aphe_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.068, 16, 12), fs::phong(ap));
    out.aphe_flash_mesh->visible = false;
    out.scene->add(out.aphe_flash_mesh);

    fs::MaterialParams srp{};
    srp.color = fs::Color(0x38bdf8u);
    srp.emissive = fs::Color(0x0ea5e9u);
    srp.emissiveIntensity = 1.6;
    srp.transparent = true;
    srp.opacity = 0.35;
    srp.depthWrite = false;
    srp.side = fs::Side::Double;
    out.shock_ring_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(1.0, 1.0, 0.012, 24), fs::phong(srp));
    out.shock_ring_mesh->rotation.z = 1.5707963267948966;
    out.shock_ring_mesh->visible = false;
    out.scene->add(out.shock_ring_mesh);

    // Luminous incandescent behind-armor spall plume cone bridging exit bore to witness bulkhead!
    fs::MaterialParams scp{};
    scp.color = fs::Color(0xf97316u);
    scp.emissive = fs::Color(0xfef08au);
    scp.emissiveIntensity = 1.25;
    scp.transparent = true;
    scp.opacity = 0.14;
    scp.depthWrite = false;
    scp.side = fs::Side::Double;
    out.spall_cone_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.014, 0.125, 1.0, 20), fs::phong(scp));
    out.spall_cone_mesh->rotation.z = 1.5707963267948966;
    out.spall_cone_mesh->visible = false;
    out.scene->add(out.spall_cone_mesh);
  }

  // 8. 24 Individual 3D Domed Forged Steel Rivets (Renault FT-17 Preset!)
  {
    auto rv_geo = fs::cylinderGeometry(0.0085, 0.0115, 0.014, 10);
    fs::MaterialParams rp{};
    rp.color = fs::Color(0xdbe2e9u);
    rp.specular = fs::Color(0xffffffu);
    rp.shininess = 120.0;
    auto rv_mat = fs::phong(rp);
    for (int i = 0; i < 24; ++i) {
      auto rv = fs::make<fs::Mesh>(rv_geo, rv_mat);
      rv->rotation.z = 1.5707963267948966;
      rv->visible = false;
      out.scene->add(rv);
      out.rivet_meshes.push_back(std::move(rv));
    }
  }

  // 9. 200 Pooled 3D Tumbling Rigid Debris Meshes (Shear Plug, ERA Plates, Ceramic Shards, Spall Splinters)
  {
    auto box_geo = fs::boxGeometry(1.0, 1.0, 1.0);
    for (int i = 0; i < 200; ++i) {
      fs::MaterialParams dp{};
      dp.color = fs::Color(0xf97316u);
      dp.specular = fs::Color(0xfef08au);
      dp.shininess = 86.0;
      auto dm = fs::make<fs::Mesh>(box_geo, fs::phong(dp));
      dm->visible = false;
      dm->castShadow = true;
      out.scene->add(dm);
      out.debris_meshes.push_back(std::move(dm));
    }
  }

  // 10. 220 Incandescent Molten Sparks & Plasma Spray Particles
  {
    auto sg = fs::make<fs::BufferGeometry>();
    sg->setAttribute("position", fs::attr(std::vector<float>{0.0f, -10.0f, 0.0f}, 3));
    sg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.82f, 0.25f}, 3));
    out.spark_cloud = fs::make<fs::Points>(sg, createLitSphereParticlesMaterial(7.8, 1.85, "deep_armor_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);
  }

  syncDeepArmorPenetration3DPEScene(out, sim);
  return out;
}

void syncDeepArmorPenetration3DPEScene(DeepArmorPenetrationPeScene& pe_scene, const DeepArmorPenetration3DSolver& sim) {
  const auto& sum = sim.summary();
  const auto& layers = sim.layers();
  const bool is_cut = pe_scene.cutaway_enabled && sim.config().cutaway_mode;

  // 1. Rebuild sculpted 3D cutaway/full armor layer meshes with live bore, lips, ceramic cone & stress waves!
  for (std::size_t i = 0; i < layers.size() && i < pe_scene.layer_meshes.size(); ++i) {
    auto& m = pe_scene.layer_meshes[i];
    if (!m || !m->geometry) continue;
    buildDeepArmorLayerGeometry(m->geometry, sim, i, is_cut);
  }

  // 2. Sync translucent 65 deg Hertzian ceramic comminution cone highlight
  if (pe_scene.ceramic_cone_mesh) {
    bool found_cone = false;
    for (const auto& ly : layers) {
      if ((ly.material == DeepArmorLayerMat::SicCeramic || ly.material == DeepArmorLayerMat::B4cCeramic) &&
          ly.ceramic_cone_r_m > 0.010) {
        double cx = 0.0, cy = 0.0, cz = 0.0;
        sim.plateLocalToWorld(ly.u0_m + 0.5 * ly.thickness_m, 0.0, is_cut ? -0.025 : 0.0, cx, cy, cz);
        pe_scene.ceramic_cone_mesh->visible = true;
        pe_scene.ceramic_cone_mesh->position.set(cx, cy, cz);
        const double ob_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);
        pe_scene.ceramic_cone_mesh->rotation.set(0.0, 0.0, -ob_rad + 1.5707963267948966);
        pe_scene.ceramic_cone_mesh->scale.set(ly.ceramic_cone_r_m, ly.thickness_m * 0.96, ly.ceramic_cone_r_m * (is_cut ? 0.52 : 0.95));
        found_cone = true;
        break;
      }
    }
    if (!found_cone) pe_scene.ceramic_cone_mesh->visible = false;
  }

  // 3. Sync multi-part eroding projectile / stretching HEAT jet
  if (pe_scene.proj_group) {
    const double cur_len = std::max(0.0, sum.proj_len_current_mm * 1e-3);
    const bool show_proj = (cur_len > 0.008) && !sum.aphe_detonated;
    pe_scene.proj_group->visible = show_proj;
    if (show_proj) {
      const double ang = std::atan2(sum.proj_dir_y, sum.proj_dir_x);
      pe_scene.proj_group->position.set(sum.proj_tip_x_m, sum.proj_tip_y_m, is_cut ? -0.003 : 0.0);
      pe_scene.proj_group->rotation.set(0.0, 0.0, ang);
      const double nose_len = std::clamp(sum.proj_diam_mm * 1e-3 * 1.4, 0.022, 0.095);
      const double body_len = std::max(0.015, cur_len - nose_len * 0.5);
      if (pe_scene.proj_body_mesh) {
        pe_scene.proj_body_mesh->scale.set(1.0, body_len, 1.0);
        pe_scene.proj_body_mesh->position.set(-nose_len * 0.5 - 0.5 * body_len, 0.0, 0.0);
      }
      if (pe_scene.proj_band_mesh && pe_scene.proj_band_mesh->visible) {
        pe_scene.proj_band_mesh->position.set(-nose_len * 0.5 - body_len * 0.78, 0.0, 0.0);
      }
      if (pe_scene.proj_fins_group && pe_scene.proj_fins_group->visible) {
        pe_scene.proj_fins_group->position.set(-nose_len * 0.5 - body_len + 0.036, 0.0, 0.0);
      }
      if (pe_scene.proj_nose_mesh && pe_scene.proj_nose_mesh->material) {
        const double glow = sum.impacted ? std::clamp((sum.peak_temp_k - 400.0) / 1400.0, 0.6, 2.2) : 0.25;
        pe_scene.proj_nose_mesh->material->emissiveIntensity = glow;
      }
    }
  }

  // 4. Sync impact / ERA detonation flash & APHE internal bursting fireball & shock ring
  if (pe_scene.impact_flash_mesh) {
    const bool vis = sum.flash_intensity_01 > 0.05;
    pe_scene.impact_flash_mesh->visible = vis;
    if (vis) {
      const double s = (sum.era_detonated ? 2.4 : 1.45) * (0.35 + 0.85 * sum.flash_intensity_01);
      pe_scene.impact_flash_mesh->position.set(0.0, 0.0, is_cut ? 0.02 : 0.0);
      pe_scene.impact_flash_mesh->scale.set(s, s, s * (is_cut ? 0.6 : 1.0));
      if (pe_scene.impact_flash_mesh->material) {
        pe_scene.impact_flash_mesh->material->opacity = std::clamp(sum.flash_intensity_01 * 0.88, 0.0, 0.90);
      }
    }
  }
  if (pe_scene.aphe_flash_mesh) {
    const bool vis = sum.aphe_flash_01 > 0.08;
    pe_scene.aphe_flash_mesh->visible = vis;
    if (vis) {
      const double s = 0.55 + 1.15 * (1.0 - sum.aphe_flash_01 * 0.45);
      pe_scene.aphe_flash_mesh->position.set(sum.aphe_burst_x_m, sum.aphe_burst_y_m, is_cut ? -0.02 : 0.0);
      pe_scene.aphe_flash_mesh->scale.set(s, s, s);
      if (pe_scene.aphe_flash_mesh->material) {
        pe_scene.aphe_flash_mesh->material->opacity = std::clamp(sum.aphe_flash_01 * 0.44, 0.0, 0.46);
      }
    }
  }
  if (pe_scene.shock_ring_mesh) {
    const bool vis = sum.impacted && sum.shock_front_u_m > 0.004 && sum.sim_time_us < 260.0;
    pe_scene.shock_ring_mesh->visible = vis;
    if (vis) {
      double sx = 0.0, sy = 0.0, sz = 0.0;
      sim.plateLocalToWorld(sum.shock_front_u_m, 0.0, is_cut ? -0.02 : 0.0, sx, sy, sz);
      const double ob_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);
      const double rad = std::clamp(0.05 + sum.shock_front_u_m * 0.85, 0.05, 0.30);
      pe_scene.shock_ring_mesh->position.set(sx, sy, sz);
      pe_scene.shock_ring_mesh->rotation.set(0.0, 0.0, -ob_rad + 1.5707963267948966);
      pe_scene.shock_ring_mesh->scale.set(rad, 1.0, rad * (is_cut ? 0.5 : 1.0));
      if (pe_scene.shock_ring_mesh->material) {
        pe_scene.shock_ring_mesh->material->opacity = std::clamp(0.45 * std::exp(-sum.sim_time_us / 130.0), 0.04, 0.45);
      }
    }
  }
  if (pe_scene.spall_cone_mesh) {
    const bool show_cone = (sum.perforated || sum.hesh_spall_triggered) && (sum.spall_fragments > 10);
    pe_scene.spall_cone_mesh->visible = show_cone;
    if (show_cone) {
      double exit_v = 0.0;
      if (!layers.empty() && !layers.back().slices.empty()) {
        exit_v = layers.back().slices.back().center_v_m;
      }
      double bx = 0.0, by = 0.0, bz = 0.0;
      sim.plateLocalToWorld(sum.total_stack_thickness_mm * 1e-3, exit_v, is_cut ? -0.015 : 0.0, bx, by, bz);
      const double gap = std::max(0.08, sum.witness_x_m - bx - 0.015);
      const double cone_len = std::clamp(gap * 0.92, 0.08, 0.34);
      pe_scene.spall_cone_mesh->position.set(bx + 0.5 * cone_len, by, bz);
      pe_scene.spall_cone_mesh->scale.set(1.0, cone_len, is_cut ? 0.52 : 1.0);
      if (pe_scene.spall_cone_mesh->material) {
        pe_scene.spall_cone_mesh->material->opacity = std::clamp(0.15 * std::exp(-std::max(0.0, sum.sim_time_us - 240.0) / 520.0), 0.04, 0.15);
      }
    }
  }

  // 5. Sync Rear Steel Witness Plate position & 96 live glowing impact scars!
  if (pe_scene.witness_group) {
    pe_scene.witness_group->position.set(sum.witness_x_m, 0.0, 0.0);
  }
  const auto& marks = sim.witnessMarks();
  for (std::size_t i = 0; i < pe_scene.witness_mark_meshes.size(); ++i) {
    auto& mk = pe_scene.witness_mark_meshes[i];
    if (!mk) continue;
    if (i < marks.size()) {
      const auto& wm = marks[i];
      mk->visible = true;
      mk->position.set(sum.witness_x_m - 0.014, wm.y, wm.z);
      mk->scale.set(wm.radius_m * 1.45, 1.0, wm.radius_m * 1.45);
      if (mk->material) {
        const std::uint32_t c_hex = (wm.kind == 1) ? 0x38bdf8u : ((wm.kind == 2) ? 0xfef08au : 0xf97316u);
        mk->material->color = fs::Color(c_hex);
        mk->material->emissive = fs::Color(wm.kind == 1 ? 0x0ea5e9u : 0xef4444u);
        mk->material->emissiveIntensity = 0.45 + 1.8 * wm.heat_01;
      }
    } else {
      mk->visible = false;
    }
  }

  // 6. Sync 24 Individual Renault FT-17 Forged Steel Rivets (seated or flying across crew compartment!)
  const auto& rivets = sim.rivets();
  for (std::size_t i = 0; i < pe_scene.rivet_meshes.size(); ++i) {
    auto& rm = pe_scene.rivet_meshes[i];
    if (!rm) continue;
    if (i < rivets.size()) {
      const auto& rv = rivets[i];
      const bool hide_front = is_cut && !rv.sheared && (rv.w_local_m > 0.01);
      rm->visible = !hide_front;
      if (rm->visible) {
        rm->position.set(rv.x, rv.y, rv.z);
        if (rv.sheared) {
          rm->rotation.set(rv.rx, rv.ry, rv.rz);
        } else {
          const double ob_rad = sim.config().obliquity_deg * (3.14159265358979323846 / 180.0);
          rm->rotation.set(0.0, 0.0, -ob_rad + 1.5707963267948966);
        }
      }
    } else {
      rm->visible = false;
    }
  }

  // 7. Sync 200 Pooled 3D Tumbling Rigid Debris Meshes
  const auto& deb = sim.debris();
  for (std::size_t i = 0; i < pe_scene.debris_meshes.size(); ++i) {
    auto& dm = pe_scene.debris_meshes[i];
    if (!dm) continue;
    if (i < deb.size() && deb[i].active) {
      const auto& d = deb[i];
      dm->visible = true;
      dm->position.set(d.x, d.y, d.z);
      dm->rotation.set(d.rx, d.ry, d.rz);
      dm->scale.set(d.sx * 1.25, d.sy * 1.25, d.sz * 1.25);
      if (dm->material) {
        dm->material->color = fs::Color(d.color_hex);
        const double heat = std::clamp((d.temp_k - 550.0) / 1400.0, 0.0, 1.0);
        dm->material->emissive = fs::Color(d.temp_k > 1450.0 ? 0xfef08au : 0xf97316u);
        dm->material->emissiveIntensity = (d.kind == 1) ? 0.10 : (heat * 1.65);
      }
    } else {
      dm->visible = false;
    }
  }

  // 8. Sync 220 Incandescent Sparks & Molten Spray Particles
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    std::vector<float> sp_pos, sp_col;
    for (const auto& sp : sim.sparks()) {
      if (!sp.active) continue;
      sp_pos.push_back(static_cast<float>(sp.x));
      sp_pos.push_back(static_cast<float>(sp.y));
      sp_pos.push_back(static_cast<float>(sp.z));
      const float fade = static_cast<float>(std::clamp(1.0 - sp.age_us / std::max(10.0, sp.life_us), 0.15, 1.0));
      const float hot = static_cast<float>(std::clamp((sp.temp_k - 600.0) / 1600.0, 0.0, 1.0));
      sp_col.push_back(1.0f * fade);
      sp_col.push_back((0.36f + 0.60f * hot) * fade);
      sp_col.push_back((0.06f + 0.58f * hot * hot) * fade);
    }
    if (!sp_pos.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp_pos), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sp_col), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 98 (DriveSim 3.2.0 Core): ZOB Baunatal Umlaufsperre Railing Destruction
// with Genuine DriveSim Vehicle GLBs (Passat 3BG / Bus Citaro / Golf IV)
// ============================================================================
namespace {

struct DriveSimVehicleProto {
  bool loaded = false;
  double min_y = 0.0;
  std::vector<std::shared_ptr<fs::Mesh>> meshes;
};

std::array<DriveSimVehicleProto, 3>& driveSimVehicleCache() {
  static std::array<DriveSimVehicleProto, 3> cache{};
  return cache;
}

#if !defined(__EMSCRIPTEN__)
void ensureNativeDriveSimVehicleGlbsLoaded() {
  static bool attempted = false;
  if (attempted) return;
  attempted = true;
  const char* files[3] = {
      "web/game_assets/passat3bg_lod1.glb",
      "web/game_assets/bus_citaro_lod1.glb",
      "web/game_assets/golf4_lod1.glb",
  };
  std::vector<std::string> prefixes = {""};
#ifdef MS_SOURCE_DIR
  prefixes.push_back(std::string(MS_SOURCE_DIR) + "/");
#endif
  prefixes.push_back("../");
  prefixes.push_back("../../");
  for (int k = 0; k < 3; ++k) {
    if (driveSimVehicleCache()[static_cast<std::size_t>(k)].loaded) continue;
    for (const auto& pre : prefixes) {
      std::ifstream in(pre + files[k], std::ios::binary | std::ios::ate);
      if (!in.is_open()) continue;
      const std::streamsize sz = in.tellg();
      if (sz <= 24 || sz > 16 * 1024 * 1024) continue;
      in.seekg(0, std::ios::beg);
      std::vector<std::uint8_t> buf(static_cast<std::size_t>(sz));
      if (in.read(reinterpret_cast<char*>(buf.data()), sz)) {
        if (registerDriveSimVehicleGlb(k, buf.data(), buf.size())) break;
      }
    }
  }
}
#endif

void populateDriveSimVehicleHolder(ZobBaunatalRailingPeScene& pe_scene,
                                   const ZobBaunatalRailing3DSolver& sim) {
  if (!pe_scene.vehicle_glb_holder) return;
  // Clear previous children
  auto old_children = pe_scene.vehicle_glb_holder->children;
  for (const auto& ch : old_children) {
    pe_scene.vehicle_glb_holder->remove(ch);
  }
  pe_scene.vehicle_crumple_meshes.clear();

  const int vk = static_cast<int>(sim.config().vehicle);
  pe_scene.built_veh_kind = vk;
  pe_scene.built_veh_glb_mask = driveSimVehicleGlbLoadedMask();

  const auto& proto = driveSimVehicleCache()[static_cast<std::size_t>(std::clamp(vk, 0, 2))];
  if (proto.loaded && !proto.meshes.empty()) {
    // Clone genuine DriveSim GLB meshes with dedicated writable vertex position buffers for live bumper crumple!
    for (const auto& src_m : proto.meshes) {
      if (!src_m || !src_m->geometry || !src_m->material) continue;
      const auto src_pos = src_m->geometry->getAttribute("position");
      if (!src_pos || src_pos->count() == 0) continue;

      auto g_clone = fs::make<fs::BufferGeometry>();
      std::vector<float> p_copy;
      p_copy.reserve(src_pos->count() * 3);
      for (std::size_t i = 0; i < src_pos->count(); ++i) {
        p_copy.push_back(static_cast<float>(src_pos->getX(i)));
        p_copy.push_back(static_cast<float>(src_pos->getY(i)));
        p_copy.push_back(static_cast<float>(src_pos->getZ(i)));
      }
      DriveSimGlbCrumpleMesh cm{};
      cm.rest_pos = p_copy;
      g_clone->setAttribute("position", fs::attr(std::move(p_copy), 3));
      if (const auto src_nrm = src_m->geometry->getAttribute("normal")) {
        std::vector<float> n_copy;
        n_copy.reserve(src_nrm->count() * 3);
        for (std::size_t i = 0; i < src_nrm->count(); ++i) {
          n_copy.push_back(static_cast<float>(src_nrm->getX(i)));
          n_copy.push_back(static_cast<float>(src_nrm->getY(i)));
          n_copy.push_back(static_cast<float>(src_nrm->getZ(i)));
        }
        g_clone->setAttribute("normal", fs::attr(std::move(n_copy), 3));
      }
      if (const auto src_uv = src_m->geometry->getAttribute("uv")) {
        std::vector<float> u_copy;
        u_copy.reserve(src_uv->count() * 2);
        for (std::size_t i = 0; i < src_uv->count(); ++i) {
          u_copy.push_back(static_cast<float>(src_uv->getX(i)));
          u_copy.push_back(static_cast<float>(src_uv->getY(i)));
        }
        g_clone->setAttribute("uv", fs::attr(std::move(u_copy), 2));
      }
      if (src_m->geometry->index) {
        std::vector<std::uint32_t> i_copy;
        const auto& idx_attr = src_m->geometry->index;
        i_copy.reserve(idx_attr->count());
        for (std::size_t i = 0; i < idx_attr->count(); ++i) {
          i_copy.push_back(static_cast<std::uint32_t>(idx_attr->getX(i)));
        }
        g_clone->setIndex(std::move(i_copy));
      }
      g_clone->computeBoundingSphere();

      auto m_clone = fs::make<fs::Mesh>(g_clone, src_m->material);
      m_clone->position.set(0.0, -proto.min_y, 0.0);
      m_clone->castShadow = true;
      m_clone->receiveShadow = true;
      pe_scene.vehicle_glb_holder->add(m_clone);
      cm.mesh = std::move(m_clone);
      pe_scene.vehicle_crumple_meshes.push_back(std::move(cm));
    }
    return;
  }

  // Crisp fallback vehicle while GLB finishes downloading (auto-swapped the instant GLB registers!)
  const auto& sum = sim.summary();
  const bool is_bus = (sim.config().vehicle == ZobVehicleKind::BusCitaro);
  fs::MaterialParams bp{};
  bp.color = fs::Color(is_bus ? 0xe8edf2u : 0x2563ebu);
  bp.specular = fs::Color(0xe2e8f0u);
  bp.shininess = 96.0;
  auto body = fs::make<fs::Mesh>(
      fs::boxGeometry(sum.veh_half_w * 2.0, is_bus ? 2.75 : 0.72, sum.veh_half_l * 2.0), fs::phong(bp));
  body->position.set(0.0, is_bus ? 1.62 : 0.62, 0.0);
  body->castShadow = true;
  pe_scene.vehicle_glb_holder->add(body);
  if (!is_bus) {
    fs::MaterialParams cp{};
    cp.color = fs::Color(0x1e293bu);
    cp.shininess = 120.0;
    auto cab = fs::make<fs::Mesh>(fs::boxGeometry(sum.veh_half_w * 1.72, 0.58, sum.veh_half_l * 0.96), fs::phong(cp));
    cab->position.set(0.0, 1.24, 0.22);
    cab->castShadow = true;
    pe_scene.vehicle_glb_holder->add(cab);
  }
}

void orientCylinderYToDir(fs::Mesh& mesh, double ux, double uy, double uz) noexcept {
  // Exact closed-form unit quaternion rotating +Y = (0, 1, 0) onto unit vector (ux, uy, uz)
  if (uy < -0.9999) {
    mesh.quaternion.set(1.0, 0.0, 0.0, 0.0);
    return;
  }
  const double qx = uz;
  const double qy = 0.0;
  const double qz = -ux;
  const double qw = 1.0 + uy;
  const double ql = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (ql > 1e-8) {
    mesh.quaternion.set(qx / ql, qy / ql, qz / ql, qw / ql);
  } else {
    mesh.quaternion.set(0.0, 0.0, 0.0, 1.0);
  }
}

}  // namespace

bool registerDriveSimVehicleGlb(int vehicle_kind, const std::uint8_t* bytes, std::size_t size) {
  if (vehicle_kind < 0 || vehicle_kind > 2 || !bytes || size < 24u) return false;
  fs::Bytes raw(bytes, bytes + size);
  if (!fs::gltf::isGlb(raw)) return false;

  fs::gltf::Model model{};
  std::string why;
  if (!fs::gltf::parseGlb(raw, model, &why)) return false;

  auto maker = [](const fs::MaterialParams& plain, const fs::gltf::Material& of) -> fs::MaterialPtr {
    fs::MaterialParams mp = plain;
    // DriveSim vehicle GLBs mark body panels & paint doubleSided: true -- preserve DoubleSide so roof/flanks never backface-cull!
    mp.side = fs::Side::Double;
    mp.shininess = (of.alphaMode == "BLEND" || mp.transparent) ? 140.0 : 86.0;
    mp.specular = fs::Color(0xdbe2e9u);
    if (of.alphaMode == "BLEND" || mp.transparent) {
      mp.transparent = true;
      mp.depthWrite = false;
      mp.opacity = std::clamp(mp.opacity, 0.25, 0.85);
    }
    return fs::phong(mp);
  };

  auto root = fs::gltf::buildObject(model, maker);
  if (!root) return false;
  root->updateMatrixWorld(true);

  std::vector<std::shared_ptr<fs::Mesh>> raw_meshes;
  root->traverse([&](fs::Object3D& obj) {
    if (obj.type == fs::ObjectType::Mesh) {
      auto& mm = static_cast<fs::Mesh&>(obj);
      if (mm.geometry && mm.material) {
        raw_meshes.push_back(std::static_pointer_cast<fs::Mesh>(obj.shared_from_this()));
      }
    }
  });
  if (raw_meshes.empty()) return false;

  // Bake each hierarchical LOD1 node's matrixWorld into vehicle-root coordinates and batch by material
  // so 392-node DriveSim LOD1 vehicles render with smooth round tires in ~45-80 draw calls!
  struct MatBatch {
    fs::MaterialPtr mat;
    std::vector<float> pos;
    std::vector<float> nrm;
    std::vector<float> uv;
    std::vector<std::uint32_t> idx;
    bool has_uv = false;
  };
  std::vector<MatBatch> batches;
  double min_y = 1e18;

  for (const auto& mm : raw_meshes) {
    const auto pos = mm->geometry->getAttribute("position");
    if (!pos || pos->count() == 0) continue;
    const auto nrm = mm->geometry->getAttribute("normal");
    const auto uv = mm->geometry->getAttribute("uv");

    MatBatch* b = nullptr;
    for (auto& existing : batches) {
      if (existing.mat.get() == mm->material.get()) {
        b = &existing;
        break;
      }
    }
    if (!b) {
      batches.push_back(MatBatch{});
      b = &batches.back();
      b->mat = mm->material;
    }

    const std::uint32_t base_v = static_cast<std::uint32_t>(b->pos.size() / 3);
    const std::size_t nv = pos->count();
    if (uv && uv->count() == nv) b->has_uv = true;

    const auto& mw = mm->matrixWorld;
    // Check 3x3 determinant to preserve clean outward shading on mirrored L/R Blender nodes
    const auto& e = mw.elements;
    const double det3 = e[0] * (e[5] * e[10] - e[9] * e[6]) -
                        e[4] * (e[1] * e[10] - e[9] * e[2]) +
                        e[8] * (e[1] * e[6] - e[5] * e[2]);
    const bool flip_wind = (det3 < 0.0);

    for (std::size_t i = 0; i < nv; ++i) {
      fs::Vector3 p(pos->getX(i), pos->getY(i), pos->getZ(i));
      p.applyMatrix4(mw);
      b->pos.push_back(static_cast<float>(p.x));
      b->pos.push_back(static_cast<float>(p.y));
      b->pos.push_back(static_cast<float>(p.z));
      if (std::isfinite(p.y)) min_y = std::min(min_y, p.y);

      if (nrm && nrm->count() == nv) {
        fs::Vector3 n(nrm->getX(i), nrm->getY(i), nrm->getZ(i));
        n.transformDirection(mw);
        if (flip_wind) {
          n.x = -n.x; n.y = -n.y; n.z = -n.z;
        }
        b->nrm.push_back(static_cast<float>(n.x));
        b->nrm.push_back(static_cast<float>(n.y));
        b->nrm.push_back(static_cast<float>(n.z));
      } else {
        b->nrm.push_back(0.0f);
        b->nrm.push_back(1.0f);
        b->nrm.push_back(0.0f);
      }

      if (uv && uv->count() == nv) {
        b->uv.push_back(static_cast<float>(uv->getX(i)));
        b->uv.push_back(static_cast<float>(uv->getY(i)));
      } else {
        b->uv.push_back(0.0f);
        b->uv.push_back(0.0f);
      }
    }

    if (mm->geometry->index) {
      const auto& ia = mm->geometry->index;
      const std::size_t ni = ia->count();
      for (std::size_t k = 0; k + 2 < ni; k += 3) {
        const std::uint32_t i0 = base_v + static_cast<std::uint32_t>(ia->getX(k + 0));
        const std::uint32_t i1 = base_v + static_cast<std::uint32_t>(ia->getX(k + 1));
        const std::uint32_t i2 = base_v + static_cast<std::uint32_t>(ia->getX(k + 2));
        b->idx.push_back(i0);
        b->idx.push_back(flip_wind ? i2 : i1);
        b->idx.push_back(flip_wind ? i1 : i2);
      }
    } else {
      for (std::size_t k = 0; k + 2 < nv; k += 3) {
        const std::uint32_t i0 = base_v + static_cast<std::uint32_t>(k + 0);
        const std::uint32_t i1 = base_v + static_cast<std::uint32_t>(k + 1);
        const std::uint32_t i2 = base_v + static_cast<std::uint32_t>(k + 2);
        b->idx.push_back(i0);
        b->idx.push_back(flip_wind ? i2 : i1);
        b->idx.push_back(flip_wind ? i1 : i2);
      }
    }
  }

  std::vector<std::shared_ptr<fs::Mesh>> merged_meshes;
  merged_meshes.reserve(batches.size());
  for (auto& b : batches) {
    if (b.pos.empty() || b.idx.empty()) continue;
    auto geo = fs::make<fs::BufferGeometry>();
    geo->setAttribute("position", fs::attr(std::move(b.pos), 3));
    geo->setAttribute("normal", fs::attr(std::move(b.nrm), 3));
    if (b.has_uv) geo->setAttribute("uv", fs::attr(std::move(b.uv), 2));
    geo->setIndex(std::move(b.idx));
    geo->computeBoundingSphere();
    merged_meshes.push_back(fs::make<fs::Mesh>(std::move(geo), b.mat));
  }
  if (merged_meshes.empty()) return false;
  if (!std::isfinite(min_y) || min_y > 1e8) min_y = 0.0;
  min_y = std::clamp(min_y, -0.08, 0.08);

  DriveSimVehicleProto proto{};
  proto.loaded = true;
  proto.min_y = min_y;
  proto.meshes = std::move(merged_meshes);
  driveSimVehicleCache()[static_cast<std::size_t>(vehicle_kind)] = std::move(proto);
  return true;
}

int driveSimVehicleGlbLoadedMask() noexcept {
  const auto& c = driveSimVehicleCache();
  return (c[0].loaded ? 1 : 0) | (c[1].loaded ? 2 : 0) | (c[2].loaded ? 4 : 0);
}

void setZobBaunatalRailingCameraView(ZobBaunatalRailingPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
}

ZobBaunatalRailingPeScene buildZobBaunatalRailing3DPEScene(const ZobBaunatalRailing3DSolver& sim) {
#if !defined(__EMSCRIPTEN__)
  ensureNativeDriveSimVehicleGlbsLoaded();
#endif
  ZobBaunatalRailingPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_zob_baunatal_railing_98";
  out.scene->background = fs::Color(0x9bc4ebu);  // Sunlit Baunatal daytime sky!
  setupStudioLightingRig(*out.scene, 0.2, 0.8, 0.0, 12.0, true);
  // Crisp sunlit Rayleigh daylight cloud sky dome (fog-exempt, R = 165 m)
  {
    fs::MaterialParams sky_p{};
    sky_p.color = fs::Color(0xffffffu);
    sky_p.map = proceduralDaylightCloudSkyTexture();
    sky_p.side = fs::Side::Double;
    sky_p.depthWrite = false;
    sky_p.fog = false;
    auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(165.0, 32, 18), fs::basic(sky_p));
    sky_dome->position.set(0.0, 8.0, 0.0);
    out.scene->add(sky_dome);
  }
  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.05, 360.0);
  out.camera->position.set(-5.2, 2.7, -5.8);
  out.camera->lookAt(0.45, 0.78, 0.25);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  const double py = sim.platformY();  // +0.18 m ZOB platform elevation

  // 1. Authentic ZOB Baunatal Environment: Asphalt Bus Apron, Raised Platform Slabs, Kasseler Sonderbord & KVG Tramway!
  {
    // Surrounding Baunatal plaza / grass verge base
    fs::MaterialParams gp{};
    gp.color = fs::Color(0x6c8252u);
    gp.map = proceduralUrbanLawnGrassTexture();
    gp.shininess = 8.0;
    auto ground = fs::make<fs::Mesh>(fs::boxGeometry(110.0, 0.20, 110.0), fs::phong(gp));
    ground->position.set(0.0, -0.14, 0.0);
    ground->receiveShadow = true;
    out.scene->add(ground);

    // Bus Bay Asphalt Road Apron (z in [+2.55, +15.0])
    fs::MaterialParams ap{};
    ap.color = fs::Color(0x4b5058u);
    ap.map = proceduralAsphaltAggregateTexture();
    ap.shininess = 14.0;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(44.0, 0.08, 13.0), fs::phong(ap));
    road->position.set(0.0, -0.04, 9.0);
    road->receiveShadow = true;
    out.scene->add(road);

    // Crisp white dashed bus bay guide stripes on asphalt
    fs::MaterialParams wp{};
    wp.color = fs::Color(0xe5e7ebu);
    auto w_mat = fs::phong(wp);
    for (int i = -4; i <= 4; ++i) {
      auto dash = fs::make<fs::Mesh>(fs::boxGeometry(1.6, 0.008, 0.12), w_mat);
      dash->position.set(i * 3.2, 0.004, 6.4);
      out.scene->add(dash);
    }

    // Raised ZOB Baunatal Concrete Platform Deck (y = +0.18 m, z in [-2.20, +2.60], wide enough for Canopy Pillar #1)
    fs::MaterialParams plp{};
    plp.color = fs::Color(0xc8c5bcu);
    plp.map = proceduralConcreteMasonryTexture();
    plp.shininess = 16.0;
    auto plat = fs::make<fs::Mesh>(fs::boxGeometry(22.4, py + 0.04, 4.80), fs::phong(plp));
    plat->position.set(2.2, 0.5 * py - 0.02, 0.20);
    plat->receiveShadow = true;
    out.scene->add(plat);

    // Iconic Pale-Grey Kasseler Sonderbord Bus & Tram Boarding Curbs (along z = +2.55 and z = -2.18)
    fs::MaterialParams kbp{};
    kbp.color = fs::Color(0xdad8d1u);
    kbp.shininess = 22.0;
    auto kb_mat = fs::phong(kbp);
    for (double kz : {-2.16, +2.56}) {
      auto curb = fs::make<fs::Mesh>(fs::boxGeometry(22.6, py + 0.02, 0.24), kb_mat);
      curb->position.set(2.2, 0.5 * py, kz);
      curb->receiveShadow = true;
      out.scene->add(curb);
    }

    // Bright White Tactile Blindenleitstreifen strip parallel to tramway platform edge!
    auto tactile = fs::make<fs::Mesh>(fs::boxGeometry(21.8, 0.008, 0.30), w_mat);
    tactile->position.set(2.2, py + 0.005, -1.68);
    out.scene->add(tactile);

    // KVG Double-Rail Tramway Trackbed (z in [-7.6, -2.20]): Warm Granite Ballast + Sleepers + 4 Bright Steel Rails!
    fs::MaterialParams balp{};
    balp.color = fs::Color(0x887966u);
    balp.map = proceduralProvingGroundEarthTexture();
    balp.shininess = 6.0;
    auto ballast = fs::make<fs::Mesh>(fs::boxGeometry(44.0, 0.08, 5.8), fs::phong(balp));
    ballast->position.set(0.0, -0.05, -5.0);
    ballast->receiveShadow = true;
    out.scene->add(ballast);

    // Dark Rubber STRAIL Pedestrian Tram Crossing Panels aligned with the Umlaufsperre chicane!
    fs::MaterialParams strp{};
    strp.color = fs::Color(0x282c32u);
    strp.shininess = 18.0;
    auto strail = fs::make<fs::Mesh>(fs::boxGeometry(4.2, 0.06, 5.4), fs::phong(strp));
    strail->position.set(0.0, -0.015, -4.9);
    strail->receiveShadow = true;
    out.scene->add(strail);

    // Dark creosote tram sleepers + 4 gleaming bright steel Rillenschiene rails (2 tracks x 1.435 m gauge)
    fs::MaterialParams slp{};
    slp.color = fs::Color(0x3a322bu);
    auto sl_mat = fs::phong(slp);
    auto sl_geo = fs::boxGeometry(0.24, 0.05, 2.15);
    for (int ti = 0; ti < 2; ++ti) {
      const double track_cz = (ti == 0) ? -3.45 : -6.15;
      for (int si = -16; si <= 16; ++si) {
        const double sx = si * 0.72;
        if (std::abs(sx) < 2.2) continue;  // Covered by STRAIL crossing panels!
        auto sl = fs::make<fs::Mesh>(sl_geo, sl_mat);
        sl->position.set(sx, -0.015, track_cz);
        out.scene->add(sl);
      }
      fs::MaterialParams railp{};
      railp.color = fs::Color(0xcbd5e1u);
      railp.specular = fs::Color(0xffffffu);
      railp.shininess = 140.0;
      auto rail_mat = fs::phong(railp);
      for (double dz_r : {-0.7175, +0.7175}) {
        auto rail = fs::make<fs::Mesh>(fs::boxGeometry(44.0, 0.045, 0.065), rail_mat);
        rail->position.set(0.0, 0.018, track_cz + dz_r);
        out.scene->add(rail);
      }
    }

    // Dynamic Destructible ZOB Baunatal East Canopy Roof Assembly (coupled to the 2 live deforming DB703 pillars!)
    fs::MaterialParams anthp{};
    anthp.color = fs::Color(0x2d333bu);  // DB703 Anthracite Steel
    anthp.specular = fs::Color(0x94a3b8u);
    anthp.shininess = 85.0;
    auto anth_mat = fs::phong(anthp);

    fs::MaterialParams galvp{};
    galvp.color = fs::Color(0xbfc6ceu);  // Galvanized Trapezoidal Roof & Arch Tube
    galvp.specular = fs::Color(0xf8fafcu);
    galvp.shininess = 110.0;
    auto galv_mat = fs::phong(galvp);

    out.canopy_roof_group = fs::make<fs::Group>();
    // Longitudinal DB703 steel spine girder spanning Pillar #0 (-2.75) to Pillar #1 (+2.75) + 1.85 m West cantilever!
    auto spine = fs::make<fs::Mesh>(fs::boxGeometry(8.9, 0.20, 0.24), anth_mat);
    spine->position.set(-0.35, -0.06, 0.0);
    spine->castShadow = true;
    out.canopy_roof_group->add(spine);
    // Tapered steel cantilever cross-arms (Quertraeger) over both twin columns
    for (double qx : {-2.75, +2.75}) {
      auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.16, 3.05), anth_mat);
      arm->position.set(qx, -0.04, 0.0);
      arm->castShadow = true;
      out.canopy_roof_group->add(arm);
    }
    // Galvanized trapezoidal roof deck (9.4 x 3.16 m)
    auto roof = fs::make<fs::Mesh>(fs::boxGeometry(9.4, 0.13, 3.16), galv_mat);
    roof->position.set(-0.25, +0.06, 0.0);
    roof->castShadow = true;
    roof->receiveShadow = true;
    out.canopy_roof_group->add(roof);

    // Iconic ZOB Baunatal Circular Yellow/Green (H) Stop Drum Sign hanging dynamically from West canopy overhang!
    auto h_arm = fs::make<fs::Mesh>(fs::boxGeometry(0.95, 0.08, 0.08), anth_mat);
    h_arm->position.set(-3.35, -0.34, 0.0);
    out.canopy_roof_group->add(h_arm);
    fs::MaterialParams hgp{};
    hgp.color = fs::Color(0x15803du);
    auto hg_mat = fs::phong(hgp);
    auto h_rim = fs::make<fs::Mesh>(fs::cylinderGeometry(0.35, 0.35, 0.12, 24), hg_mat);
    h_rim->rotation.x = 1.5707963267948966;
    h_rim->position.set(-3.75, -0.34, 0.0);
    out.canopy_roof_group->add(h_rim);
    fs::MaterialParams hp{};
    hp.color = fs::Color(0xfacc15u);
    hp.specular = fs::Color(0xfef9c3u);
    hp.shininess = 90.0;
    auto h_drum = fs::make<fs::Mesh>(fs::cylinderGeometry(0.29, 0.29, 0.132, 24), fs::phong(hp));
    h_drum->rotation.x = 1.5707963267948966;
    h_drum->position.set(-3.75, -0.34, 0.0);
    out.canopy_roof_group->add(h_drum);
    for (double hx : {-0.10, +0.10}) {
      auto h_leg = fs::make<fs::Mesh>(fs::boxGeometry(0.062, 0.30, 0.148), hg_mat);
      h_leg->position.set(-3.75 + hx, -0.34, 0.0);
      out.canopy_roof_group->add(h_leg);
    }
    auto h_cross = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.062, 0.148), hg_mat);
    h_cross->position.set(-3.75, -0.34, 0.0);
    out.canopy_roof_group->add(h_cross);
    out.scene->add(out.canopy_roof_group);

    // Shattering ESG Tempered Glass Shelter Windscreen Panel inside the West ZOB Canopy bay (x = 5.2..7.1)!
    fs::MaterialParams glp{};
    glp.color = fs::Color(0x7dd3fcu);
    glp.specular = fs::Color(0xffffffu);
    glp.shininess = 180.0;
    glp.transparent = true;
    glp.opacity = 0.34;
    glp.depthWrite = false;
    glp.side = fs::Side::Double;
    out.shelter_glass_mesh = fs::make<fs::Mesh>(fs::boxGeometry(2.05, 2.20, 0.022), fs::phong(glp));
    out.shelter_glass_mesh->position.set(6.15, py + 1.32, -0.35);
    out.scene->add(out.shelter_glass_mesh);

    // Dynamic Royal-Blue ZOB Pedestrian Crossing Sign Plate tracking its live deforming galvanized tube post!
    out.blue_sign_plate_group = fs::make<fs::Group>();
    fs::MaterialParams blup{};
    blup.color = fs::Color(0x1d4ed8u);
    blup.specular = fs::Color(0x93c5fdu);
    blup.shininess = 76.0;
    auto blue_sign = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 0.36, 0.024), fs::phong(blup));
    blue_sign->position.set(0.0, -0.14, 0.0);
    out.blue_sign_plate_group->add(blue_sign);
    auto sign_border = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.045, 0.030), w_mat);
    sign_border->position.set(0.0, -0.08, 0.0);
    out.blue_sign_plate_group->add(sign_border);
    auto sign_fig = fs::make<fs::Mesh>(fs::boxGeometry(0.075, 0.15, 0.030), w_mat);
    sign_fig->position.set(0.0, -0.20, 0.0);
    out.blue_sign_plate_group->add(sign_fig);
    out.scene->add(out.blue_sign_plate_group);
  }

  // 2. Real DriveSim Vehicle GLB Container (Passat 3BG / Bus Citaro / Golf IV with live bumper crumple!)
  out.vehicle_group = fs::make<fs::Group>();
  out.vehicle_glb_holder = fs::make<fs::Group>();
  out.vehicle_group->add(out.vehicle_glb_holder);
  out.scene->add(out.vehicle_group);
  populateDriveSimVehicleHolder(out, sim);

  // 3. Individual 3D Tubular Steel Umlaufsperre Segments + Destructible DB703 Canopy Pillars & Crossing Sign Pole!
  {
    auto cyl_geo = fs::cylinderGeometry(1.0, 1.0, 1.0, 12);
    auto col_geo = fs::boxGeometry(1.92, 1.0, 1.92);
    const auto& tubes = sim.tubes();
    out.tube_meshes.reserve(tubes.size());
    for (const auto& seg : tubes) {
      fs::MaterialParams mp{};
      const std::uint32_t hex = (seg.color_band == 3) ? 0x2d333bu
                              : (seg.color_band == 1) ? 0xc81414u
                              : (seg.color_band == 2) ? 0x94a3b8u
                                                      : 0xebedf0u;
      mp.color = fs::Color(hex);
      mp.specular = fs::Color(seg.color_band == 3 ? 0x94a3b8u : 0xf8fafcu);
      mp.shininess = (seg.color_band == 2) ? 115.0 : 84.0;
      auto m = fs::make<fs::Mesh>(seg.is_canopy_pillar ? col_geo : cyl_geo, fs::phong(mp));
      m->castShadow = true;
      m->receiveShadow = true;
      out.scene->add(m);
      out.tube_meshes.push_back(std::move(m));
    }

    // Dark charcoal concrete foundation base collars seated on the ZOB platform at every anchor post & canopy pillar!
    auto collar_geo = fs::cylinderGeometry(0.046, 0.052, 0.042, 12);
    auto plinth_geo = fs::boxGeometry(0.42, 0.08, 0.42);
    for (const auto& nd : sim.nodes()) {
      if (!nd.is_anchor) continue;
      fs::MaterialParams cp{};
      cp.color = fs::Color(0x1f2937u);
      cp.shininess = 48.0;
      auto cm = fs::make<fs::Mesh>(nd.is_canopy_pillar ? plinth_geo : collar_geo, fs::phong(cp));
      cm->position.set(nd.x0, nd.y0 + (nd.is_canopy_pillar ? 0.04 : 0.018), nd.z0);
      out.scene->add(cm);
      out.collar_meshes.push_back(std::move(cm));
    }
  }

  // 4. Pooled Concrete Spall Chunks, Sheared M12 Anchor Bolts & Glittering ESG Glass Shards (180 rigid meshes)
  {
    auto box_geo = fs::boxGeometry(1.0, 1.0, 1.0);
    for (int i = 0; i < 180; ++i) {
      fs::MaterialParams dp{};
      dp.color = fs::Color(0x9ca3afu);
      dp.shininess = 42.0;
      auto dm = fs::make<fs::Mesh>(box_geo, fs::phong(dp));
      dm->visible = false;
      dm->castShadow = true;
      out.scene->add(dm);
      out.debris_meshes.push_back(std::move(dm));
    }
  }

  // 5. Incandescent Steel-on-Steel Scraping & Weld-Snap Sparks (180 glowing particles)
  {
    auto sg = fs::make<fs::BufferGeometry>();
    sg->setAttribute("position", fs::attr(std::vector<float>{0.0f, -10.0f, 0.0f}, 3));
    sg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.85f, 0.30f}, 3));
    out.spark_cloud = fs::make<fs::Points>(sg, createLitSphereParticlesMaterial(8.2, 1.9, "zob_railing_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);
  }

  syncZobBaunatalRailing3DPEScene(out, sim);
  return out;
}

void syncZobBaunatalRailing3DPEScene(ZobBaunatalRailingPeScene& pe_scene, const ZobBaunatalRailing3DSolver& sim) {
  const auto& sum = sim.summary();
  const int cur_mask = driveSimVehicleGlbLoadedMask();
  const int cur_vk = static_cast<int>(sim.config().vehicle);
  if (cur_mask != pe_scene.built_veh_glb_mask || cur_vk != pe_scene.built_veh_kind) {
    populateDriveSimVehicleHolder(pe_scene, sim);
  }

  // 1. Sync Real DriveSim GLB Vehicle Transform & Live Bumper/Hood Plastic Crumple!
  if (pe_scene.vehicle_group) {
    pe_scene.vehicle_group->position.set(sum.veh_x, sum.veh_y + sum.veh_heave_m, sum.veh_z);
    // DriveSim GLB forward is -Z -> compose intrinsic YXZ quaternion (q_yaw * q_pitch * q_roll)
    // so terrain pitch & suspension roll always rotate about the vehicle's exact local right & forward axes!
    const double yaw = -1.5707963267948966 - sum.veh_heading_rad;
    const double cy = std::cos(0.5 * yaw), sy = std::sin(0.5 * yaw);
    const double cp = std::cos(0.5 * sum.veh_pitch_rad), sp = std::sin(0.5 * sum.veh_pitch_rad);
    const double cr = std::cos(0.5 * sum.veh_roll_rad), sr = std::sin(0.5 * sum.veh_roll_rad);
    // q_y = (0, sy, 0, cy), q_x = (sp, 0, 0, cp), q_z = (0, 0, sr, cr) -> q = q_y * q_x * q_z
    const double qx = cy * sp * cr + sy * cp * sr;
    const double qy = sy * cp * cr - cy * sp * sr;
    const double qz = cy * cp * sr - sy * sp * cr;
    const double qw = cy * cp * cr + sy * sp * sr;
    pe_scene.vehicle_group->quaternion.set(qx, qy, qz, qw);
  }

  // Apply live bumper/fender/hood plastic vertex crumple ONLY on front crush zone ahead of front wheels!
  const auto& dents = sim.vehicleDents();
  const std::size_t dent_sig = dents.size() * 1000u + static_cast<std::size_t>(std::round(sum.max_veh_dent_mm));
  const bool is_bus_v = (sim.config().vehicle == ZobVehicleKind::BusCitaro);
  const float wheel_z_guard = is_bus_v ? -4.25f : -static_cast<float>(sum.veh_half_l - 0.56);
  for (auto& cm : pe_scene.vehicle_crumple_meshes) {
    if (!cm.mesh || !cm.mesh->geometry || cm.rest_pos.empty()) continue;
    if (dent_sig == cm.applied_dents) continue;
    cm.applied_dents = dent_sig;

    std::vector<float> cur = cm.rest_pos;
    if (!dents.empty()) {
      const std::size_t nv = cur.size() / 3;
      for (std::size_t i = 0; i < nv; ++i) {
        float& vx = cur[i * 3 + 0];
        float& vy = cur[i * 3 + 1];
        float& vz = cur[i * 3 + 2];
        // Strictly protect round LOD1 tires, rims & wheel wells (only deform front crush zone ahead of front axle!)
        if (vy < 0.24f || vz > wheel_z_guard) continue;
        for (const auto& d : dents) {
          const double dx = static_cast<double>(vx) - d.local_x;
          const double dy = static_cast<double>(vy) - d.local_y;
          const double dz = static_cast<double>(vz) - d.local_z;
          const double r2 = dx * dx + dy * dy + dz * dz;
          const double rad2 = d.radius_m * d.radius_m;
          if (r2 < rad2 * 2.2) {
            const double w = std::exp(-r2 / std::max(0.02, rad2));
            // Push front bumper/hood inward along +Z (toward rear) & slightly upward (hood V-tent crease!)
            vz += static_cast<float>(d.depth_m * w);
            if (!is_bus_v && vy > 0.72f) vy += static_cast<float>(d.depth_m * 0.28 * w);
          }
        }
      }
    }
    cm.mesh->geometry->setAttribute("position", fs::attr(std::move(cur), 3));
    cm.mesh->geometry->computeVertexNormals();
  }

  // 2. Sync Deforming 3D ZOB Umlaufsperre Tubular Steel Segments (with Brazier Ovalization & Paint Scrape!)
  const auto& nodes = sim.nodes();
  const auto& tubes = sim.tubes();
  for (std::size_t i = 0; i < tubes.size() && i < pe_scene.tube_meshes.size(); ++i) {
    auto& m = pe_scene.tube_meshes[i];
    if (!m) continue;
    const auto& seg = tubes[i];
    if (seg.broken) {
      m->visible = false;
      continue;
    }
    const auto& na = nodes[static_cast<std::size_t>(seg.a)];
    const auto& nb = nodes[static_cast<std::size_t>(seg.b)];
    const double dx = nb.x - na.x;
    const double dy = nb.y - na.y;
    const double dz = nb.z - na.z;
    const double len = std::hypot(dx, std::hypot(dy, dz));
    if (len < 1e-4) {
      m->visible = false;
      continue;
    }
    m->visible = true;
    m->position.set(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y), 0.5 * (na.z + nb.z));
    orientCylinderYToDir(*m, dx / len, dy / len, dz / len);
    // True visual Brazier ovalization: flattens circular cross-section at plastic kink hinges!
    const double ov = std::clamp(seg.ovalization_01, 0.0, 1.0);
    const double rx = seg.radius_m * (1.0 + 0.44 * ov);
    const double rz = seg.radius_m * (1.0 - 0.38 * ov);
    m->scale.set(rx, len * 1.03, rz);

    if (m->material) {
      const std::uint32_t base_hex = (seg.color_band == 3) ? 0x2d333bu
                                   : (seg.color_band == 1) ? 0xc81414u
                                   : (seg.color_band == 2) ? 0x94a3b8u
                                                           : 0xebedf0u;
      // Blend toward bright scratched bare galvanized steel where bumper scrapes paint off!
      const double sc = std::clamp(seg.paint_scrape_01 * 0.72 + ov * 0.25, 0.0, 0.85);
      m->material->color = fs::Color(base_hex).lerp(fs::Color(0x8b95a5u), sc);
    }
  }

  // 2b. Sync Dynamic Collapsing ZOB Baunatal Canopy Roof + (H) Drum + ESG Shelter Glass + Blue Sign Plate!
  const auto& can = sim.canopyState();
  if (pe_scene.canopy_roof_group) {
    pe_scene.canopy_roof_group->position.set(can.roof_cx, can.roof_cy, can.roof_cz);
    const double cy = std::cos(0.5 * can.roof_yaw_y), sy = std::sin(0.5 * can.roof_yaw_y);
    const double cp = std::cos(0.5 * can.roof_pitch_x), sp = std::sin(0.5 * can.roof_pitch_x);
    const double cr = std::cos(0.5 * can.roof_roll_z), sr = std::sin(0.5 * can.roof_roll_z);
    pe_scene.canopy_roof_group->quaternion.set(
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * cp * cr + sy * sp * sr);
  }
  if (pe_scene.shelter_glass_mesh) {
    pe_scene.shelter_glass_mesh->visible = !sum.shelter_glass_shattered;
  }
  if (pe_scene.blue_sign_plate_group) {
    pe_scene.blue_sign_plate_group->position.set(can.sign_x, can.sign_y, can.sign_z);
    if (can.sign_dir_y < -0.9999) {
      pe_scene.blue_sign_plate_group->quaternion.set(1.0, 0.0, 0.0, 0.0);
    } else {
      const double qx = can.sign_dir_z;
      const double qz = -can.sign_dir_x;
      const double qw = 1.0 + can.sign_dir_y;
      const double ql = std::sqrt(qx * qx + qz * qz + qw * qw);
      if (ql > 1e-8) pe_scene.blue_sign_plate_group->quaternion.set(qx / ql, 0.0, qz / ql, qw / ql);
    }
  }

  // 3. Sync Concrete Foundation Base Collars (turn chipped grey when concrete spalls!)
  std::size_t ci = 0;
  for (const auto& nd : nodes) {
    if (!nd.is_anchor) continue;
    if (ci < pe_scene.collar_meshes.size() && pe_scene.collar_meshes[ci]) {
      auto& cm = pe_scene.collar_meshes[ci];
      if (nd.anchor_broken) {
        cm->position.set(nd.x, nd.y, nd.z);
        if (cm->material) cm->material->color = fs::Color(0x64748bu);
      } else {
        cm->position.set(nd.x0, nd.y0 + (nd.is_canopy_pillar ? 0.04 : 0.018), nd.z0);
        if (cm->material) {
          cm->material->color = fs::Color(nd.concrete_spall_01 > 0.1 ? 0x6b7280u : 0x1f2937u);
        }
      }
    }
    ++ci;
  }

  // 4. Sync Concrete Spall Chunks & Sheared M12 Anchor Bolts
  const auto& deb = sim.debris();
  for (std::size_t i = 0; i < pe_scene.debris_meshes.size(); ++i) {
    auto& dm = pe_scene.debris_meshes[i];
    if (!dm) continue;
    if (i < deb.size() && deb[i].active) {
      const auto& d = deb[i];
      dm->visible = true;
      dm->position.set(d.x, d.y, d.z);
      dm->rotation.set(d.rx, d.ry, d.rz);
      dm->scale.set(d.sx, d.sy, d.sz);
      if (dm->material) dm->material->color = fs::Color(d.color_hex);
    } else {
      dm->visible = false;
    }
  }

  // 5. Sync Steel-on-Steel Scraping & Weld-Snap Sparks
  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    std::vector<float> sp_pos, sp_col;
    for (const auto& sp : sim.sparks()) {
      if (!sp.active) continue;
      sp_pos.push_back(static_cast<float>(sp.x));
      sp_pos.push_back(static_cast<float>(sp.y));
      sp_pos.push_back(static_cast<float>(sp.z));
      const float fade = static_cast<float>(std::clamp(1.0 - sp.age_s / std::max(0.05, sp.max_age_s), 0.18, 1.0));
      sp_col.push_back(1.0f * fade);
      sp_col.push_back(0.76f * fade);
      sp_col.push_back(0.22f * fade);
    }
    if (!sp_pos.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp_pos), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sp_col), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// =================================================================================================
// Scene 99 (Progressive Engine 0.3.0 Unified Core): Baunatal Proving Street Destructible World 3D!
// =================================================================================================
namespace {

void populateUnifiedVehicleHolder(DestructibleWorldPeScene& pe_scene,
                                  const pe::physics::BaunatalProvingStreet3DSolver& sim) {
  if (!pe_scene.vehicle_glb_holder) return;
  auto old_children = pe_scene.vehicle_glb_holder->children;
  for (const auto& ch : old_children) pe_scene.vehicle_glb_holder->remove(ch);
  pe_scene.vehicle_crumple_meshes.clear();

  const int vk = std::clamp(sim.config().vehicle_kind, 0, 2);
  pe_scene.built_veh_kind = vk;
  pe_scene.built_veh_glb_mask = driveSimVehicleGlbLoadedMask();

  const auto& proto = driveSimVehicleCache()[static_cast<std::size_t>(vk)];
  if (proto.loaded && !proto.meshes.empty()) {
    for (const auto& src_m : proto.meshes) {
      if (!src_m || !src_m->geometry || !src_m->material) continue;
      const auto src_pos = src_m->geometry->getAttribute("position");
      if (!src_pos || src_pos->count() == 0) continue;

      auto g_clone = fs::make<fs::BufferGeometry>();
      std::vector<float> p_copy;
      p_copy.reserve(src_pos->count() * 3);
      for (std::size_t i = 0; i < src_pos->count(); ++i) {
        p_copy.push_back(static_cast<float>(src_pos->getX(i)));
        p_copy.push_back(static_cast<float>(src_pos->getY(i)));
        p_copy.push_back(static_cast<float>(src_pos->getZ(i)));
      }
      DriveSimGlbCrumpleMesh cm{};
      cm.rest_pos = p_copy;
      g_clone->setAttribute("position", fs::attr(std::move(p_copy), 3));
      if (const auto src_nrm = src_m->geometry->getAttribute("normal")) {
        std::vector<float> n_copy;
        n_copy.reserve(src_nrm->count() * 3);
        for (std::size_t i = 0; i < src_nrm->count(); ++i) {
          n_copy.push_back(static_cast<float>(src_nrm->getX(i)));
          n_copy.push_back(static_cast<float>(src_nrm->getY(i)));
          n_copy.push_back(static_cast<float>(src_nrm->getZ(i)));
        }
        g_clone->setAttribute("normal", fs::attr(std::move(n_copy), 3));
      }
      if (const auto src_uv = src_m->geometry->getAttribute("uv")) {
        std::vector<float> u_copy;
        u_copy.reserve(src_uv->count() * 2);
        for (std::size_t i = 0; i < src_uv->count(); ++i) {
          u_copy.push_back(static_cast<float>(src_uv->getX(i)));
          u_copy.push_back(static_cast<float>(src_uv->getY(i)));
        }
        g_clone->setAttribute("uv", fs::attr(std::move(u_copy), 2));
      }
      if (src_m->geometry->index) {
        std::vector<std::uint32_t> i_copy;
        const auto& idx_attr = src_m->geometry->index;
        i_copy.reserve(idx_attr->count());
        for (std::size_t i = 0; i < idx_attr->count(); ++i) {
          i_copy.push_back(static_cast<std::uint32_t>(idx_attr->getX(i)));
        }
        g_clone->setIndex(std::move(i_copy));
      }
      g_clone->computeBoundingSphere();

      auto m_clone = fs::make<fs::Mesh>(g_clone, src_m->material);
      m_clone->position.set(0.0, -proto.min_y, 0.0);
      m_clone->castShadow = true;
      m_clone->receiveShadow = true;
      pe_scene.vehicle_glb_holder->add(m_clone);
      cm.mesh = std::move(m_clone);
      pe_scene.vehicle_crumple_meshes.push_back(std::move(cm));
    }
    return;
  }

  const auto& sum = sim.summary();
  const bool is_bus = (vk == 1);
  fs::MaterialParams bp{};
  bp.color = fs::Color(is_bus ? 0xe8edf2u : 0x2563ebu);
  bp.shininess = 92.0;
  auto body = fs::make<fs::Mesh>(
      fs::boxGeometry(sum.veh_half_w * 2.0, is_bus ? 2.75 : 0.72, sum.veh_half_l * 2.0), fs::phong(bp));
  body->position.set(0.0, is_bus ? 1.62 : 0.62, 0.0);
  body->castShadow = true;
  pe_scene.vehicle_glb_holder->add(body);
}

}  // namespace

void setDestructibleWorldCameraView(DestructibleWorldPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
}

DestructibleWorldPeScene buildDestructibleWorld3DPEScene(
    const pe::physics::BaunatalProvingStreet3DSolver& sim) {
#if !defined(__EMSCRIPTEN__)
  ensureNativeDriveSimVehicleGlbsLoaded();
#endif
  DestructibleWorldPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_pe030_destructible_world_99";
  out.scene->background = fs::Color(0x9bc4ebu);
  setupStudioLightingRig(*out.scene, 0.0, 1.5, 0.0, 26.0, true);
  {
    fs::MaterialParams sky_p{};
    sky_p.color = fs::Color(0xffffffu);
    sky_p.map = proceduralDaylightCloudSkyTexture();
    sky_p.side = fs::Side::Double;
    sky_p.depthWrite = false;
    sky_p.fog = false;
    auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(210.0, 32, 18), fs::basic(sky_p));
    sky_dome->position.set(0.0, 10.0, 0.0);
    out.scene->add(sky_dome);
  }
  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.08, 420.0);
  out.camera->position.set(-8.0, 4.2, 9.5);
  out.camera->lookAt(0.0, 1.0, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  // 1. Sunlit Baunatal Proving Boulevard: Urban Grass Verge, 2-Lane Asphalt Road, Sidewalks & Crosswalk!
  {
    fs::MaterialParams gp{};
    gp.color = fs::Color(0x6d8452u);
    gp.map = proceduralUrbanLawnGrassTexture();
    gp.shininess = 8.0;
    auto ground = fs::make<fs::Mesh>(fs::boxGeometry(160.0, 0.24, 140.0), fs::phong(gp));
    ground->position.set(4.0, -0.14, 0.0);
    ground->receiveShadow = true;
    out.scene->add(ground);

    // 2-lane German asphalt boulevard (86 m long x 6.4 m wide, z in [-3.2 .. +3.2])
    fs::MaterialParams ap{};
    ap.color = fs::Color(0x474c54u);
    ap.map = proceduralAsphaltAggregateTexture();
    ap.shininess = 14.0;
    auto road = fs::make<fs::Mesh>(fs::boxGeometry(90.0, 0.06, 6.4), fs::phong(ap));
    road->position.set(4.0, -0.03, 0.0);
    road->receiveShadow = true;
    out.scene->add(road);

    // Concrete sidewalks + crisp pale-grey Kasseler curbs on both sides (z = +2.6..+6.2 & z = -6.0..-3.6)
    fs::MaterialParams sp{};
    sp.color = fs::Color(0xc5c2b9u);
    sp.map = proceduralConcreteMasonryTexture();
    sp.shininess = 16.0;
    auto sw_mat = fs::phong(sp);
    auto sw_south = fs::make<fs::Mesh>(fs::boxGeometry(90.0, 0.06, 4.2), sw_mat);
    sw_south->position.set(4.0, -0.02, +4.4);
    sw_south->receiveShadow = true;
    out.scene->add(sw_south);

    auto sw_north = fs::make<fs::Mesh>(fs::boxGeometry(90.0, 0.06, 2.8), sw_mat);
    sw_north->position.set(4.0, -0.02, -4.8);
    sw_north->receiveShadow = true;
    out.scene->add(sw_north);

    // Crisp dashed lane centerline + German pedestrian crosswalk zebra stripes at Ampel (x = -2.5)
    fs::MaterialParams wp{};
    wp.color = fs::Color(0xf1f5f9u);
    auto w_mat = fs::phong(wp);
    for (int i = -11; i <= 12; ++i) {
      auto dash = fs::make<fs::Mesh>(fs::boxGeometry(1.9, 0.008, 0.13), w_mat);
      dash->position.set(i * 3.6, 0.004, -0.45);
      out.scene->add(dash);
    }
    for (int zi = -3; zi <= 2; ++zi) {
      auto zebra = fs::make<fs::Mesh>(fs::boxGeometry(2.6, 0.009, 0.44), w_mat);
      zebra->position.set(-1.1, 0.005, zi * 0.90 + 0.10);
      out.scene->add(zebra);
    }
  }

  // 2. Real DriveSim LOD1 Vehicle Impactor (Smooth Round Wheels + Live Front Bumper Crumple + PVB Windshield Spiderweb!)
  out.vehicle_group = fs::make<fs::Group>();
  out.vehicle_glb_holder = fs::make<fs::Group>();
  out.vehicle_group->add(out.vehicle_glb_holder);
  // Conformal 14x8 Curved PVB Laminated Windshield Mesh backed by live PE 0.3.0 GlassFractureMesh (512x256 RGBA8 + 3D PVB Bow!)
  {
    const bool is_bus = (sim.config().vehicle_kind == 1);
    out.glass_rig.configureVehicle(is_bus,
                                   is_bus ? 1.28 : 0.94,
                                   is_bus ? 6.08 : 2.35,
                                   is_bus ? 3.06 : 1.48,
                                   512, 256);
    std::vector<std::uint8_t> init_rgba(512u * 256u * 4u, 0u);
    out.windshield_crack_tex = fs::dataTexture(std::move(init_rgba), 512, 256, fs::PixelFormat::RGBA);
    out.windshield_crack_tex->name = "pe030_pvb_windshield_fracture";
    out.windshield_crack_tex->srgb = true;
    out.windshield_crack_tex->wrapS = fs::Wrapping::ClampToEdge;
    out.windshield_crack_tex->wrapT = fs::Wrapping::ClampToEdge;
    out.windshield_crack_tex->minFilter = fs::Filter::Linear;
    out.windshield_crack_tex->magFilter = fs::Filter::Linear;
    out.windshield_crack_tex->generateMipmaps = false;
    out.windshield_crack_tex->flipY = false;
    out.windshield_crack_tex->needsUpdate();

    constexpr int kNu = 14;
    constexpr int kNv = 8;
    std::vector<float> pos;
    std::vector<float> nrm;
    std::vector<float> uvs;
    std::vector<std::uint32_t> idx;
    pos.reserve(static_cast<std::size_t>((kNu + 1) * (kNv + 1) * 3));
    nrm.reserve(static_cast<std::size_t>((kNu + 1) * (kNv + 1) * 3));
    uvs.reserve(static_cast<std::size_t>((kNu + 1) * (kNv + 1) * 2));
    const double w = is_bus ? 2.24 : 1.32;
    const double h = is_bus ? 1.46 : 0.76;
    const double crown = is_bus ? 0.04 : 0.075;
    for (int j = 0; j <= kNv; ++j) {
      const double v = static_cast<double>(j) / static_cast<double>(kNv);
      for (int i = 0; i <= kNu; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(kNu);
        const double lx = (u - 0.5) * w;
        const double ly = (v - 0.5) * h;
        const double lz = -crown * (1.0 - 4.0 * (u - 0.5) * (u - 0.5)) - 0.022;
        pos.push_back(static_cast<float>(lx));
        pos.push_back(static_cast<float>(ly));
        pos.push_back(static_cast<float>(lz));
        nrm.push_back(0.0f); nrm.push_back(0.0f); nrm.push_back(-1.0f);
        uvs.push_back(static_cast<float>(u));
        uvs.push_back(static_cast<float>(v));
      }
    }
    for (int j = 0; j < kNv; ++j) {
      for (int i = 0; i < kNu; ++i) {
        const std::uint32_t a = static_cast<std::uint32_t>(j * (kNu + 1) + i);
        const std::uint32_t b = a + 1u;
        const std::uint32_t c = a + static_cast<std::uint32_t>(kNu + 1);
        const std::uint32_t d = c + 1u;
        idx.push_back(a); idx.push_back(b); idx.push_back(d);
        idx.push_back(a); idx.push_back(d); idx.push_back(c);
      }
    }
    auto geo = fs::make<fs::BufferGeometry>();
    geo->setAttribute("position", fs::attr(std::move(pos), 3));
    geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
    geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
    geo->setIndex(std::move(idx));
    geo->computeVertexNormals();

    fs::MaterialParams crp{};
    crp.color = fs::Color(0xffffffu);
    crp.emissive = fs::Color(0xdbeafeu);
    crp.emissiveIntensity = 0.38;
    crp.map = out.windshield_crack_tex;
    crp.transparent = true;
    crp.opacity = 0.96;
    crp.depthWrite = false;
    crp.side = fs::Side::Double;
    out.windshield_crack_mesh = fs::make<fs::Mesh>(geo, fs::phong(crp));
    if (is_bus) {
      out.windshield_crack_mesh->position.set(0.0, 1.98, -5.94);
      out.windshield_crack_mesh->rotation.x = +0.10;
    } else {
      out.windshield_crack_mesh->position.set(0.0, 1.18, -0.71);
      out.windshield_crack_mesh->rotation.x = +0.92;
    }
    out.windshield_crack_mesh->visible = false;
    out.vehicle_group->add(out.windshield_crack_mesh);

    // Pool of 160 tumbling 3D TemperedESG safety-glass cubes spawned by PE 0.3.0 VehicleGlassRig on side-door shatter!
    auto cube_geo = fs::boxGeometry(0.018, 0.014, 0.018);
    fs::MaterialParams esgp{};
    esgp.color = fs::Color(0xdcfce7u);
    esgp.emissive = fs::Color(0x93c5fdu);
    esgp.emissiveIntensity = 0.35;
    esgp.shininess = 120.0;
    esgp.transparent = true;
    esgp.opacity = 0.88;
    auto esg_mat = fs::phong(esgp);
    for (int ci = 0; ci < 160; ++ci) {
      auto cm = fs::make<fs::Mesh>(cube_geo, esg_mat);
      cm->visible = false;
      out.scene->add(cm);
      out.vehicle_esg_cubes.push_back(std::move(cm));
    }
  }
  out.scene->add(out.vehicle_group);
  populateUnifiedVehicleHolder(out, sim);

  // 3. All Unified DestructibleWorld3D Structural Beams, Posts, W-Beam Ribbons & DB703 Canopy Columns!
  const auto& world = sim.world();
  {
    auto cyl_geo = fs::cylinderGeometry(1.0, 1.0, 1.0, 10);
    auto box_geo = fs::boxGeometry(1.0, 1.0, 1.0);
    const auto& beams = world.beams();
    out.beam_meshes.reserve(beams.size());
    for (const auto& seg : beams) {
      fs::MaterialParams mp{};
      mp.color = fs::Color(seg.color_hex);
      mp.specular = fs::Color(0xf1f5f9u);
      mp.shininess = seg.is_box_profile ? 95.0 : 86.0;
      auto m = fs::make<fs::Mesh>(seg.is_box_profile ? box_geo : cyl_geo, fs::phong(mp));
      m->castShadow = true;
      m->receiveShadow = true;
      out.scene->add(m);
      out.beam_meshes.push_back(std::move(m));
    }

    // Spatial-Sleep Visual Base Collars (dark charcoal = SleepingIntact, amber = AwakeSimulating, grey = Damaged)
    auto col_geo = fs::cylinderGeometry(0.065, 0.075, 0.045, 10);
    auto plinth_geo = fs::boxGeometry(0.44, 0.08, 0.44);
    for (const auto& nd : world.nodes()) {
      if (!nd.is_anchor) continue;
      fs::MaterialParams cp{};
      cp.color = fs::Color(0x1f2937u);
      cp.shininess = 45.0;
      auto cm = fs::make<fs::Mesh>(nd.is_heavy_column ? plinth_geo : col_geo, fs::phong(cp));
      cm->position.set(nd.x0, nd.y0 + (nd.is_heavy_column ? 0.04 : 0.02), nd.z0);
      out.scene->add(cm);
      out.collar_meshes.push_back(std::move(cm));
    }
  }

  // 4. Unified Attachments: StVO Signs (205/274/350), 3-Aspect Ampel Signal Heads, Streetlamps & ZOB Canopy Roofs + ESG Glass!
  {
    fs::MaterialParams anthp{}; anthp.color = fs::Color(0x2d333bu); anthp.shininess = 84.0;
    auto anth_mat = fs::phong(anthp);
    fs::MaterialParams galvp{}; galvp.color = fs::Color(0xc5cdd6u); galvp.shininess = 110.0;
    auto galv_mat = fs::phong(galvp);
    fs::MaterialParams redp{}; redp.color = fs::Color(0xdc2626u); redp.shininess = 80.0;
    auto red_mat = fs::phong(redp);
    fs::MaterialParams whtp{}; whtp.color = fs::Color(0xf8fafcu); whtp.shininess = 85.0;
    auto wht_mat = fs::phong(whtp);
    fs::MaterialParams blup{}; blup.color = fs::Color(0x1d4ed8u); blup.shininess = 78.0;
    auto blu_mat = fs::phong(blup);
    fs::MaterialParams ylp{}; ylp.color = fs::Color(0xfacc15u); ylp.shininess = 90.0;
    auto yl_mat = fs::phong(ylp);
    fs::MaterialParams grnp{}; grnp.color = fs::Color(0x15803du);
    auto grn_mat = fs::phong(grnp);

    for (const auto& att : world.attachments()) {
      auto grp = fs::make<fs::Group>();
      if (att.is_canopy_roof) {
        auto spine = fs::make<fs::Mesh>(fs::boxGeometry(8.9, 0.20, 0.24), anth_mat);
        spine->position.set(-0.35, -0.06, 0.0);
        grp->add(spine);
        for (double qx : {-2.75, +2.75}) {
          auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.16, 3.05), anth_mat);
          arm->position.set(qx, -0.04, 0.0);
          grp->add(arm);
        }
        auto roof = fs::make<fs::Mesh>(fs::boxGeometry(9.4, 0.13, 3.16), galv_mat);
        roof->position.set(-0.25, +0.06, 0.0);
        roof->castShadow = true;
        grp->add(roof);
        // Iconic yellow/green ZOB (H) Haltestelle drum
        auto h_arm = fs::make<fs::Mesh>(fs::boxGeometry(0.95, 0.08, 0.08), anth_mat);
        h_arm->position.set(-3.35, -0.34, 0.0);
        grp->add(h_arm);
        auto h_rim = fs::make<fs::Mesh>(fs::cylinderGeometry(0.35, 0.35, 0.12, 20), grn_mat);
        h_rim->rotation.x = 1.5707963267948966;
        h_rim->position.set(-3.75, -0.34, 0.0);
        grp->add(h_rim);
        auto h_face = fs::make<fs::Mesh>(fs::cylinderGeometry(0.29, 0.29, 0.132, 20), yl_mat);
        h_face->rotation.x = 1.5707963267948966;
        h_face->position.set(-3.75, -0.34, 0.0);
        grp->add(h_face);
        for (double hx : {-0.10, +0.10}) {
          auto hl = fs::make<fs::Mesh>(fs::boxGeometry(0.062, 0.30, 0.148), grn_mat);
          hl->position.set(-3.75 + hx, -0.34, 0.0);
          grp->add(hl);
        }
        auto hc = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.062, 0.148), grn_mat);
        hc->position.set(-3.75, -0.34, 0.0);
        grp->add(hc);
      } else if (att.style == pe::physics::SignPlateStyle::YieldTriangle205) {
        auto tri_r = fs::make<fs::Mesh>(fs::cylinderGeometry(0.42, 0.42, 0.022, 3), red_mat);
        tri_r->rotation.set(1.5707963267948966, 0.0, 3.141592653589793);
        tri_r->position.set(0.0, -0.18, 0.03);
        grp->add(tri_r);
        auto tri_w = fs::make<fs::Mesh>(fs::cylinderGeometry(0.30, 0.30, 0.028, 3), wht_mat);
        tri_w->rotation.set(1.5707963267948966, 0.0, 3.141592653589793);
        tri_w->position.set(0.0, -0.18, 0.03);
        grp->add(tri_w);
      } else if (att.style == pe::physics::SignPlateStyle::SpeedCircle274) {
        auto rim = fs::make<fs::Mesh>(fs::cylinderGeometry(0.33, 0.33, 0.022, 20), red_mat);
        rim->rotation.x = 1.5707963267948966;
        rim->position.set(0.0, -0.18, 0.03);
        grp->add(rim);
        auto disc = fs::make<fs::Mesh>(fs::cylinderGeometry(0.24, 0.24, 0.028, 20), wht_mat);
        disc->rotation.x = 1.5707963267948966;
        disc->position.set(0.0, -0.18, 0.03);
        grp->add(disc);
      } else if (att.style == pe::physics::SignPlateStyle::CrossingBlue350) {
        auto sq = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 0.42, 0.024), blu_mat);
        sq->position.set(0.0, -0.18, 0.03);
        grp->add(sq);
        auto sym = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.20, 0.030), wht_mat);
        sym->position.set(0.0, -0.18, 0.03);
        grp->add(sym);
      } else if (att.style == pe::physics::SignPlateStyle::TrafficLightHead) {
        auto box = fs::make<fs::Mesh>(fs::boxGeometry(0.30, 0.92, 0.28), anth_mat);
        box->position.set(0.0, -0.32, 0.16);
        box->castShadow = true;
        grp->add(box);
        const std::uint32_t lamp_cols[3] = {0xef4444u, 0xf59e0bu, 0x22c55eu};
        for (int li = 0; li < 3; ++li) {
          fs::MaterialParams lp{};
          lp.color = fs::Color(lamp_cols[li]);
          lp.emissive = fs::Color(lamp_cols[li]);
          lp.emissiveIntensity = (li == 0) ? 1.4 : 0.35;
          auto lens = fs::make<fs::Mesh>(fs::cylinderGeometry(0.095, 0.095, 0.04, 14), fs::phong(lp));
          lens->rotation.x = 1.5707963267948966;
          lens->position.set(0.0, -0.05 - li * 0.27, 0.30);
          grp->add(lens);
        }
      } else if (att.style == pe::physics::SignPlateStyle::StreetLampHead) {
        auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.08, 1.35), galv_mat);
        arm->position.set(0.0, 0.0, 0.65);
        grp->add(arm);
        fs::MaterialParams lmp{};
        lmp.color = fs::Color(0xfef9c3u);
        lmp.emissive = fs::Color(0xfef08au);
        lmp.emissiveIntensity = 1.1;
        auto lamp = fs::make<fs::Mesh>(fs::boxGeometry(0.24, 0.10, 0.42), fs::phong(lmp));
        lamp->position.set(0.0, -0.04, 1.25);
        grp->add(lamp);
      } else if (att.style == pe::physics::SignPlateStyle::TreeCanopyCrown) {
        // Authentic European deciduous boulevard tree (Tilia/Acer): forked dark-bark scaffold limbs + 26 ruffled matte faceted leaf clusters!
        fs::MaterialParams bkp{}; bkp.color = fs::Color(0x4a3423u); bkp.shininess = 4.0;
        auto bk_mat = fs::phong(bkp);
        const std::uint32_t leaf_hex[5] = {0x264b1fu, 0x325e26u, 0x3f712du, 0x4c8234u, 0x62943du};
        fs::MaterialPtr l_mats[5];
        for (int li = 0; li < 5; ++li) {
          fs::MaterialParams lp{}; lp.color = fs::Color(leaf_hex[li]); lp.shininess = 3.0;
          l_mats[li] = fs::phong(lp);
        }
        const double r = att.crown_radius_m;
        auto leaf_geo = fs::sphereGeometry(1.0, 5, 4);  // Faceted organic ruffled foliage cluster (NO smooth Playmobil balls!)
        // 7 visible forked dark-bark wooden limbs radiating from trunk top into the airy crown!
        for (int bi = 0; bi < 7; ++bi) {
          const double ba = static_cast<double>(bi) * (6.283185307179586 / 7.0) + 0.25;
          const double elev = (bi % 2 == 0) ? 0.68 : 0.45;
          const double blen = r * (0.85 + 0.22 * (bi % 3));
          auto bough = fs::make<fs::Mesh>(fs::cylinderGeometry(0.028, 0.068, blen, 6), bk_mat);
          bough->position.set(std::cos(ba) * blen * 0.34, blen * 0.36 + (bi % 2) * 0.28, std::sin(ba) * blen * 0.34);
          bough->rotation.set(std::sin(ba) * elev, ba * 0.3, -std::cos(ba) * elev);
          bough->castShadow = true;
          grp->add(bough);
        }
        // 26 staggered ruffled multi-tone matte leaf clusters forming an airy asymmetric deciduous crown!
        for (int ci = 0; ci < 26; ++ci) {
          const double phi = static_cast<double>(ci) * 2.399963229728653;  // Golden angle
          const double tier = static_cast<double>(ci) / 25.0;              // 0=lower outer skirt, 1=sunlit crown apex
          const double rad = r * (0.98 * std::sin(0.32 + tier * 2.45) + 0.14 * std::cos(phi * 3.0));
          const double hy = r * (0.28 + tier * 1.48 + 0.14 * std::sin(phi * 2.0));
          const double sr = r * (0.29 + 0.12 * std::sin(phi * 1.7 + tier * 4.0));
          auto lf = fs::make<fs::Mesh>(leaf_geo, l_mats[(ci + (tier > 0.65 ? 2 : 0)) % 5]);
          lf->position.set(std::cos(phi) * rad, hy, std::sin(phi) * rad);
          lf->rotation.set(phi * 0.7, phi, tier * 1.9);
          lf->scale.set(sr * 1.32, sr * 0.62, sr * 1.12);
          lf->castShadow = true;
          grp->add(lf);
        }
      }
      out.scene->add(grp);
      out.attachment_groups.push_back(std::move(grp));

      if (att.has_glass_pane) {
        fs::MaterialParams glp{};
        glp.color = fs::Color(0x7dd3fcu);
        glp.specular = fs::Color(0xffffffu);
        glp.shininess = 180.0;
        glp.transparent = true;
        glp.opacity = 0.34;
        glp.depthWrite = false;
        glp.side = fs::Side::Double;
        auto gm = fs::make<fs::Mesh>(fs::boxGeometry(att.glass_w, att.glass_h, 0.022), fs::phong(glp));
        gm->position.set(att.glass_cx, att.glass_cy, att.glass_cz);
        out.scene->add(gm);
        out.glass_meshes.push_back(std::move(gm));
      } else {
        out.glass_meshes.push_back(nullptr);
      }
    }
  }

  // 5. Pooled Tumbling 3D Leafy Tree Branches (36 groups) + Concrete/Glass/Leaf/Bark Debris (220 meshes)
  {
    fs::MaterialParams bkp{}; bkp.color = fs::Color(0x4a3423u); bkp.shininess = 4.0;
    auto bk_mat = fs::phong(bkp);
    fs::MaterialParams lfp{}; lfp.color = fs::Color(0x3a6c2au); lfp.shininess = 3.0;
    auto lf_mat = fs::phong(lfp);
    fs::MaterialParams lfp2{}; lfp2.color = fs::Color(0x528837u); lfp2.shininess = 3.0;
    auto lf_mat2 = fs::phong(lfp2);
    auto b_cyl = fs::cylinderGeometry(0.65, 1.0, 1.0, 6);
    auto lf_sph = fs::sphereGeometry(1.0, 5, 4);  // Faceted matte leaf tufts
    for (int i = 0; i < 36; ++i) {
      auto bg = fs::make<fs::Group>();
      auto stick = fs::make<fs::Mesh>(b_cyl, bk_mat);
      stick->rotation.z = 1.5707963267948966;
      stick->castShadow = true;
      bg->add(stick);
      auto twig1 = fs::make<fs::Mesh>(b_cyl, bk_mat);
      twig1->position.set(0.14, 0.12, 0.05);
      twig1->rotation.set(0.25, 0.15, 0.88);
      twig1->scale.set(0.018, 0.44, 0.018);
      bg->add(twig1);
      auto twig2 = fs::make<fs::Mesh>(b_cyl, bk_mat);
      twig2->position.set(-0.14, 0.07, -0.06);
      twig2->rotation.set(-0.35, -0.20, -0.95);
      twig2->scale.set(0.016, 0.36, 0.016);
      bg->add(twig2);
      const double tufts[5][4] = {
          {0.34, 0.06, 0.02, 0.22},
          {0.22, 0.22, 0.08, 0.18},
          {0.02, 0.08, -0.07, 0.19},
          {-0.24, 0.11, -0.10, 0.17},
          {0.44, 0.14, -0.04, 0.15},
      };
      for (int ti = 0; ti < 5; ++ti) {
        auto fol = fs::make<fs::Mesh>(lf_sph, (ti % 2 == 0) ? lf_mat : lf_mat2);
        fol->position.set(tufts[ti][0], tufts[ti][1], tufts[ti][2]);
        fol->rotation.set(ti * 0.8, ti * 1.3, ti * 0.5);
        fol->scale.set(tufts[ti][3] * 1.25, tufts[ti][3] * 0.52, tufts[ti][3] * 1.05);
        fol->castShadow = true;
        bg->add(fol);
      }
      bg->visible = false;
      out.scene->add(bg);
      out.branch_groups.push_back(std::move(bg));
    }

    auto box_geo = fs::boxGeometry(1.0, 1.0, 1.0);
    for (int i = 0; i < 220; ++i) {
      fs::MaterialParams dp{};
      dp.color = fs::Color(0x9ca3afu);
      dp.shininess = 44.0;
      auto dm = fs::make<fs::Mesh>(box_geo, fs::phong(dp));
      dm->visible = false;
      dm->castShadow = true;
      out.scene->add(dm);
      out.debris_meshes.push_back(std::move(dm));
    }
  }

  // 6. Incandescent Steel-on-Steel & Breakaway Sparks
  {
    auto sg = fs::make<fs::BufferGeometry>();
    sg->setAttribute("position", fs::attr(std::vector<float>{0.0f, -10.0f, 0.0f}, 3));
    sg->setAttribute("color", fs::attr(std::vector<float>{1.0f, 0.85f, 0.30f}, 3));
    out.spark_cloud = fs::make<fs::Points>(sg, createLitSphereParticlesMaterial(8.2, 1.9, "pe030_world_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);
  }

  syncDestructibleWorld3DPEScene(out, sim);
  return out;
}

void syncDestructibleWorld3DPEScene(DestructibleWorldPeScene& pe_scene,
                                    const pe::physics::BaunatalProvingStreet3DSolver& sim) {
  const auto& sum = sim.summary();
  const int cur_mask = driveSimVehicleGlbLoadedMask();
  const int cur_vk = sim.config().vehicle_kind;
  if (cur_mask != pe_scene.built_veh_glb_mask || cur_vk != pe_scene.built_veh_kind) {
    populateUnifiedVehicleHolder(pe_scene, sim);
  }

  // 1. Sync Real DriveSim LOD1 Vehicle Pose & Wheel-Guarded Live Bumper Crumple!
  if (pe_scene.vehicle_group) {
    pe_scene.vehicle_group->position.set(sum.veh_x, sum.veh_y + sum.veh_heave_m, sum.veh_z);
    const double yaw = -1.5707963267948966 - sum.veh_heading_rad;
    const double cy = std::cos(0.5 * yaw), sy = std::sin(0.5 * yaw);
    const double cp = std::cos(0.5 * sum.veh_pitch_rad), sp = std::sin(0.5 * sum.veh_pitch_rad);
    const double cr = std::cos(0.5 * sum.veh_roll_rad), sr = std::sin(0.5 * sum.veh_roll_rad);
    pe_scene.vehicle_group->quaternion.set(
        cy * sp * cr + sy * cp * sr,
        sy * cp * cr - cy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        cy * cp * cr + sy * sp * sr);
  }
  // Live PE 0.3.0 VehicleGlassRig: dynamic LaminatedPVB RGBA8 spiderweb + 3D PVB bow + TemperedESG door cubes!
  if (pe_scene.windshield_crack_mesh && pe_scene.windshield_crack_tex) {
    const bool is_bus_ws = (cur_vk == 1);
    if (is_bus_ws) {
      pe_scene.windshield_crack_mesh->position.set(0.0, 1.98, -5.94);
      pe_scene.windshield_crack_mesh->rotation.x = +0.10;
    } else {
      pe_scene.windshield_crack_mesh->position.set(0.0, 1.18, -0.71);
      pe_scene.windshield_crack_mesh->rotation.x = +0.92;
    }
    if (sum.sim_time_s < 0.04 || (!sum.impacted && pe_scene.glass_ws_struck)) {
      pe_scene.glass_rig.configureVehicle(is_bus_ws,
                                          is_bus_ws ? 1.28 : 0.94,
                                          is_bus_ws ? 6.08 : 2.35,
                                          is_bus_ws ? 3.06 : 1.48,
                                          512, 256);
      pe_scene.glass_ws_struck = false;
      pe_scene.glass_esg_struck = false;
      pe_scene.last_glass_sync_t = sum.sim_time_s;
    }
    std::vector<pe::physics::GlassAudioEvent> g_aud;
    if (sum.windshield_crack_01 > 0.12 && !pe_scene.glass_ws_struck) {
      pe_scene.glass_ws_struck = true;
      auto& ws = pe_scene.glass_rig.pane(pe::physics::VehiclePaneId::Windshield);
      const double e1 = 165.0 + sum.peak_impact_kn * 0.9;
      ws.strikeUv(0.42, 0.44, e1, 0.065, sum.veh_vx, 0.0, sum.veh_vz, &g_aud, 0);
      if (sum.world_stats.canopies_damaged > 0 || sum.peak_impact_kn > 320.0) {
        ws.strikeUv(0.60, 0.56, 480.0, 0.085, sum.veh_vx, 0.0, sum.veh_vz, &g_aud, 0);
      }
    }
    if (sum.side_glass_shattered && !pe_scene.glass_esg_struck) {
      pe_scene.glass_esg_struck = true;
      pe_scene.glass_rig.applyJBeamDisplacements(0.015, 0.018, 0.020, 0.025, 0.025, 0.0, 0.0, 0.0,
                                                 sum.veh_vx, 0.0, sum.veh_vz, g_aud);
    }
    const double dt_g = (pe_scene.last_glass_sync_t >= 0.0)
                            ? std::clamp(sum.sim_time_s - pe_scene.last_glass_sync_t, 0.0, 0.035)
                            : 0.0;
    pe_scene.last_glass_sync_t = sum.sim_time_s;
    if (dt_g > 0.0) pe_scene.glass_rig.step(dt_g, 0.0);

    auto& ws = pe_scene.glass_rig.pane(pe::physics::VehiclePaneId::Windshield);
    pe_scene.windshield_crack_mesh->visible = ws.cracked();
    if (ws.textureDirty() && pe_scene.windshield_crack_tex->data) {
      const auto& src = ws.rgba8Texture();
      auto& dst = *pe_scene.windshield_crack_tex->data;
      if (dst.size() == src.size()) {
        for (std::size_t i = 0; i < src.size(); i += 4u) {
          const std::uint8_t cr = src[i + 0u];
          const double gnx = (static_cast<double>(src[i + 1u]) - 128.0) / 128.0;
          const double gny = (static_cast<double>(src[i + 2u]) - 128.0) / 128.0;
          const std::uint8_t hole_a = src[i + 3u];
          const double glint = std::clamp(0.76 + 0.34 * std::abs(gnx - gny), 0.70, 1.0);
          if (hole_a < 110u) {
            // Torn PVB aperture shows dark interior cutout with jagged frosted rim
            dst[i + 0u] = 28u; dst[i + 1u] = 36u; dst[i + 2u] = 48u; dst[i + 3u] = 220u;
          } else {
            dst[i + 0u] = static_cast<std::uint8_t>(std::min(255.0, 236.0 * glint));
            dst[i + 1u] = static_cast<std::uint8_t>(std::min(255.0, 246.0 * glint));
            dst[i + 2u] = 255u;
            dst[i + 3u] = static_cast<std::uint8_t>(std::min(255, static_cast<int>(cr) * 5 / 4));
          }
        }
        pe_scene.windshield_crack_tex->needsUpdate();
      }
      // Deform the 14x8 conformal windshield mesh vertices using live 3D PVB membrane bow (`displacePoint`)!
      constexpr int kNu = 14;
      constexpr int kNv = 8;
      const double w = is_bus_ws ? 2.24 : 1.32;
      const double h = is_bus_ws ? 1.46 : 0.76;
      const double crown = is_bus_ws ? 0.04 : 0.075;
      std::vector<float> pos;
      pos.reserve(static_cast<std::size_t>((kNu + 1) * (kNv + 1) * 3));
      for (int j = 0; j <= kNv; ++j) {
        const double v = static_cast<double>(j) / static_cast<double>(kNv);
        for (int i = 0; i <= kNu; ++i) {
          const double u = static_cast<double>(i) / static_cast<double>(kNu);
          const double lx = (u - 0.5) * w;
          const double ly = (v - 0.5) * h;
          const double bow = ws.displacePoint(u, v);
          const double lz = -crown * (1.0 - 4.0 * (u - 0.5) * (u - 0.5)) + bow - 0.022;
          pos.push_back(static_cast<float>(lx));
          pos.push_back(static_cast<float>(ly));
          pos.push_back(static_cast<float>(lz));
        }
      }
      if (pe_scene.windshield_crack_mesh->geometry) {
        pe_scene.windshield_crack_mesh->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
        pe_scene.windshield_crack_mesh->geometry->computeVertexNormals();
      }
      ws.clearTextureDirty();
    }

    // Sync tumbling 3D TemperedESG door glass cubes into world coordinates!
    const double ch = std::cos(sum.veh_heading_rad), sh = std::sin(sum.veh_heading_rad);
    const double rx_v = -sh, rz_v = ch;
    std::size_t ci = 0;
    const pe::physics::VehiclePaneId esg_panes[2] = {
        pe::physics::VehiclePaneId::DoorFL, pe::physics::VehiclePaneId::DoorFR};
    for (auto pid : esg_panes) {
      const auto& cubes = pe_scene.glass_rig.pane(pid).cubes();
      for (const auto& c : cubes) {
        if (ci >= pe_scene.vehicle_esg_cubes.size()) break;
        if (!c.active) continue;
        auto& cm = pe_scene.vehicle_esg_cubes[ci++];
        if (!cm) continue;
        const double wx = sum.veh_x + c.px * rx_v - c.pz * ch;
        const double wy = std::max(0.02, c.py);
        const double wz = sum.veh_z + c.px * rz_v - c.pz * sh;
        cm->visible = true;
        cm->position.set(wx, wy, wz);
        cm->rotation.set(c.rx, c.ry, c.rz);
      }
    }
    for (; ci < pe_scene.vehicle_esg_cubes.size(); ++ci) {
      if (pe_scene.vehicle_esg_cubes[ci]) pe_scene.vehicle_esg_cubes[ci]->visible = false;
    }
  }

  const auto& dents = sim.vehicleDents();
  const std::size_t dent_sig = dents.size() * 1000u + static_cast<std::size_t>(std::round(sum.max_veh_dent_mm));
  const bool is_bus_v = (cur_vk == 1);
  const float wheel_z_guard = is_bus_v ? -4.25f : -static_cast<float>(sum.veh_half_l - 0.56);
  for (auto& cm : pe_scene.vehicle_crumple_meshes) {
    if (!cm.mesh || !cm.mesh->geometry || cm.rest_pos.empty()) continue;
    if (dent_sig == cm.applied_dents) continue;
    cm.applied_dents = dent_sig;
    std::vector<float> cur = cm.rest_pos;
    if (!dents.empty()) {
      const std::size_t nv = cur.size() / 3;
      for (std::size_t i = 0; i < nv; ++i) {
        float& vx = cur[i * 3 + 0];
        float& vy = cur[i * 3 + 1];
        float& vz = cur[i * 3 + 2];
        if (vy < 0.24f || vz > wheel_z_guard) continue;
        for (const auto& d : dents) {
          const double dx = static_cast<double>(vx) - d.local_x;
          const double dy = static_cast<double>(vy) - d.local_y;
          const double dz = static_cast<double>(vz) - d.local_z;
          const double r2 = dx * dx + dy * dy + dz * dz;
          const double rad2 = d.radius_m * d.radius_m;
          if (r2 < rad2 * 2.2) {
            const double w = std::exp(-r2 / std::max(0.02, rad2));
            vz += static_cast<float>(d.depth_m * w);
            if (!is_bus_v && vy > 0.72f) vy += static_cast<float>(d.depth_m * 0.28 * w);
          }
        }
      }
    }
    cm.mesh->geometry->setAttribute("position", fs::attr(std::move(cur), 3));
    cm.mesh->geometry->computeVertexNormals();
  }

  // 2. Sync All Unified Structural Beams (Signs, Ampels, Guardrail W-Beams, ZOB Railings & DB703 Pillars!)
  const auto& world = sim.world();
  const auto& nodes = world.nodes();
  const auto& beams = world.beams();
  const auto& objects = world.objects();
  for (std::size_t i = 0; i < beams.size() && i < pe_scene.beam_meshes.size(); ++i) {
    auto& m = pe_scene.beam_meshes[i];
    if (!m) continue;
    const auto& seg = beams[i];
    if (seg.broken) { m->visible = false; continue; }
    const auto& na = nodes[static_cast<std::size_t>(seg.a)];
    const auto& nb = nodes[static_cast<std::size_t>(seg.b)];
    const double dx = nb.x - na.x, dy = nb.y - na.y, dz = nb.z - na.z;
    const double len = std::hypot(dx, std::hypot(dy, dz));
    if (len < 1e-4) { m->visible = false; continue; }
    m->visible = true;
    m->position.set(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y), 0.5 * (na.z + nb.z));
    orientCylinderYToDir(*m, dx / len, dy / len, dz / len);
    const double ov = std::clamp(seg.ovalization_01, 0.0, 1.0);
    const double rx = seg.radius_m * seg.width_scale * (1.0 + 0.35 * ov);
    const double rz = seg.radius_m * seg.depth_scale * (1.0 - 0.30 * ov);
    m->scale.set(rx, len * 1.03, rz);
    if (m->material) {
      const double sc = std::clamp(seg.paint_scrape_01 * 0.70 + ov * 0.22, 0.0, 0.85);
      m->material->color = fs::Color(seg.color_hex).lerp(fs::Color(0x94a3b8u), sc);
    }
  }

  // 3. Sync Base Collars (live visual sleep/wake indicator: dark = sleeping intact, orange = awake!)
  std::size_t ci = 0;
  for (const auto& nd : nodes) {
    if (!nd.is_anchor) continue;
    if (ci < pe_scene.collar_meshes.size() && pe_scene.collar_meshes[ci]) {
      auto& cm = pe_scene.collar_meshes[ci];
      if (nd.anchor_broken) {
        cm->position.set(nd.x, nd.y, nd.z);
      } else {
        cm->position.set(nd.x0, nd.y0 + (nd.is_heavy_column ? 0.04 : 0.02), nd.z0);
      }
      if (cm->material && nd.object_id >= 0 && static_cast<std::size_t>(nd.object_id) < objects.size()) {
        const auto st = objects[static_cast<std::size_t>(nd.object_id)].sleep_state;
        const std::uint32_t col_hex = (st == pe::physics::ObjectSleepState::AwakeSimulating)
                                          ? 0xf59e0bu
                                          : (st == pe::physics::ObjectSleepState::SleepingDamaged ? 0x64748bu : 0x1f2937u);
        cm->material->color = fs::Color(col_hex);
      }
    }
    ++ci;
  }

  // 4. Sync Attachments (StVO Plates, Ampel Signal Heads, Streetlamps, ZOB Canopy Roofs & ESG Glass!)
  const auto& atts = world.attachments();
  for (std::size_t i = 0; i < atts.size() && i < pe_scene.attachment_groups.size(); ++i) {
    auto& grp = pe_scene.attachment_groups[i];
    const auto& att = atts[i];
    if (grp) {
      grp->visible = !att.detached;
      grp->position.set(att.x, att.y, att.z);
      if (att.is_canopy_roof) {
        const double cy = std::cos(0.5 * att.yaw_rad), sy = std::sin(0.5 * att.yaw_rad);
        const double cp = std::cos(0.5 * att.pitch_rad), sp = std::sin(0.5 * att.pitch_rad);
        const double cr = std::cos(0.5 * att.roll_rad), sr = std::sin(0.5 * att.roll_rad);
        grp->quaternion.set(
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * cp * cr + sy * sp * sr);
      } else {
        // Align attachment +Y to pole direction, then apply yaw around pole axis!
        double tqx = 0.0, tqy = 0.0, tqz = 0.0, tqw = 1.0;
        if (att.dir_y < -0.9999) {
          tqx = 1.0; tqw = 0.0;
        } else {
          tqx = att.dir_z; tqz = -att.dir_x; tqw = 1.0 + att.dir_y;
          const double ql = std::sqrt(tqx * tqx + tqz * tqz + tqw * tqw);
          if (ql > 1e-8) { tqx /= ql; tqz /= ql; tqw /= ql; }
        }
        const double hy = 0.5 * att.yaw_rad;
        const double cy = std::cos(hy), sy = std::sin(hy);
        // q = q_tilt * q_yaw
        grp->quaternion.set(
            tqx * cy + tqz * sy,
            tqw * sy,
            tqz * cy - tqx * sy,
            tqw * cy);
      }
    }
    if (i < pe_scene.glass_meshes.size() && pe_scene.glass_meshes[i]) {
      pe_scene.glass_meshes[i]->visible = !att.glass_shattered;
    }
  }

  // 5. Sync Tumbling 3D Leafy Tree Branches + Debris & Sparks
  const auto& brs = world.fallingBranches();
  for (std::size_t i = 0; i < pe_scene.branch_groups.size(); ++i) {
    auto& bg = pe_scene.branch_groups[i];
    if (!bg) continue;
    if (i < brs.size() && brs[i].active) {
      const auto& br = brs[i];
      bg->visible = true;
      bg->position.set(br.x, br.y, br.z);
      bg->rotation.set(br.rx, br.ry, br.rz);
      bg->scale.set(br.length_m, br.length_m, br.length_m);
      if (!bg->children.empty()) {
        bg->children[0]->scale.set(br.radius_m / std::max(0.2, br.length_m), 1.0, br.radius_m / std::max(0.2, br.length_m));
      }
    } else {
      bg->visible = false;
    }
  }

  const auto& deb = world.debris();
  for (std::size_t i = 0; i < pe_scene.debris_meshes.size(); ++i) {
    auto& dm = pe_scene.debris_meshes[i];
    if (!dm) continue;
    if (i < deb.size() && deb[i].active) {
      const auto& d = deb[i];
      dm->visible = true;
      dm->position.set(d.x, d.y, d.z);
      dm->rotation.set(d.rx, d.ry, d.rz);
      dm->scale.set(d.sx, d.sy, d.sz);
      if (dm->material) dm->material->color = fs::Color(d.color_hex);
    } else {
      dm->visible = false;
    }
  }

  if (pe_scene.spark_cloud && pe_scene.spark_cloud->geometry) {
    std::vector<float> sp_pos, sp_col;
    for (const auto& sp : world.sparks()) {
      if (!sp.active) continue;
      sp_pos.push_back(static_cast<float>(sp.x));
      sp_pos.push_back(static_cast<float>(sp.y));
      sp_pos.push_back(static_cast<float>(sp.z));
      const float fade = static_cast<float>(std::clamp(1.0 - sp.age_s / std::max(0.05, sp.max_age_s), 0.18, 1.0));
      sp_col.push_back(1.0f * fade);
      sp_col.push_back(0.76f * fade);
      sp_col.push_back(0.22f * fade);
    }
    if (!sp_pos.empty()) {
      pe_scene.spark_cloud->geometry->setAttribute("position", fs::attr(std::move(sp_pos), 3));
      pe_scene.spark_cloud->geometry->setAttribute("color", fs::attr(std::move(sp_col), 3));
      pe_scene.spark_cloud->geometry->computeBoundingSphere();
      pe_scene.spark_cloud->visible = true;
    } else {
      pe_scene.spark_cloud->visible = false;
    }
  }

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 100 (Tab #56): 3D Pressurized Rail Tanker Rupture --
// Thin-Shell "Fish-Mouth" Plastic Petalling, Coherent 3D FSI Hydraulic Jet,
// Dense Ground-Hugging Cryo Fog, Rocketing Dome & Volumetric BLEVE Fireball!
// ============================================================================

namespace {

std::shared_ptr<fs::BufferGeometry> createOrganicSpillPoolGeometry() {
  constexpr int kSeg = 36;
  std::vector<float> pos;
  std::vector<float> nrm;
  std::vector<std::uint32_t> idx;
  pos.reserve((kSeg + 2) * 3);
  nrm.reserve((kSeg + 2) * 3);
  idx.reserve(kSeg * 3);
  pos.push_back(0.0f); pos.push_back(0.0f); pos.push_back(0.0f);
  nrm.push_back(0.0f); nrm.push_back(1.0f); nrm.push_back(0.0f);
  for (int i = 0; i <= kSeg; ++i) {
    const double a = static_cast<double>(i) * (6.283185307179586 / static_cast<double>(kSeg));
    // Multi-harmonic organic puddle shoreline (irregular liquid drainage lobes, never a geometric circle!)
    const double r = 0.86 + 0.16 * std::sin(3.0 * a + 0.4) + 0.11 * std::cos(5.0 * a - 0.9) +
                     0.07 * std::sin(7.0 * a + 1.7);
    const double px = r * std::cos(a) * 1.28;
    const double pz = r * std::sin(a) * 0.72;
    pos.push_back(static_cast<float>(px));
    pos.push_back(0.0f);
    pos.push_back(static_cast<float>(pz));
    nrm.push_back(0.0f);
    nrm.push_back(1.0f);
    nrm.push_back(0.0f);
  }
  for (int i = 0; i < kSeg; ++i) {
    idx.push_back(0u);
    idx.push_back(static_cast<std::uint32_t>(i + 2));
    idx.push_back(static_cast<std::uint32_t>(i + 1));
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("normal", fs::attr(std::move(nrm), 3));
  geo->setIndex(std::move(idx));
  return geo;
}

void updateParabolicHydraulicJetGeometry(fs::BufferGeometry& geo,
                                         const PressurizedTankBleve3DSolver& sim) {
  const auto& s = sim.summary();
  constexpr int kNs = 22;  // Steps along parabolic trajectory
  constexpr int kNr = 12;  // Circumferential tube segments
  const double th = sim.breachTheta() + s.tank_roll_rad;
  const double ny = std::sin(th);
  const double nz = std::cos(th);
  const double x0 = s.tank_x + sim.breachX();
  const double y0 = PressurizedTankBleve3DSolver::kAxisRestYM + s.tank_y + PressurizedTankBleve3DSolver::kRadiusM * ny;
  const double z0 = s.tank_z + PressurizedTankBleve3DSolver::kRadiusM * nz;

  const double v_exit = std::clamp(s.jet_velocity_ms * 0.36, 3.8, 16.5);
  const double vy0 = (ny * 0.48 + 0.14) * v_exit;
  const double vz0 = std::max(0.55, nz) * v_exit;
  const double g = 9.81;
  // Exact ballistic flight time until jet stream strikes concrete drainage apron (y = 0.08 m)
  const double disc = std::max(0.01, vy0 * vy0 + 2.0 * g * std::max(0.1, y0 - 0.08));
  const double t_hit = std::clamp((vy0 + std::sqrt(disc)) / g, 0.18, 1.35);

  const double base_w = std::clamp(0.28 + 0.38 * sim.crackHalfLenM(), 0.25, 1.05);
  const double base_h = std::clamp(0.12 + 0.16 * sim.petalOpenRad(), 0.10, 0.34);
  const bool is_oil = (sim.config().scenario == TankBleveScenario::CrudeOilPuncture);

  std::vector<float> pos;
  std::vector<float> col;
  std::vector<std::uint32_t> idx;
  pos.reserve(static_cast<std::size_t>((kNs + 1) * (kNr + 1)) * 3u);
  col.reserve(static_cast<std::size_t>((kNs + 1) * (kNr + 1)) * 3u);
  idx.reserve(static_cast<std::size_t>(kNs * kNr) * 6u);

  for (int is = 0; is <= kNs; ++is) {
    const double u = static_cast<double>(is) / static_cast<double>(kNs);
    const double t = u * t_hit;
    const double cx = x0;
    const double cy = std::max(0.06, y0 + vy0 * t - 0.5 * g * t * t);
    const double cz = z0 + vz0 * t;

    // Local tangent along parabola (0, ty, tz) & binormal (0, -tz, ty)
    const double ty_raw = vy0 - g * t;
    const double tz_raw = vz0;
    const double tlen = std::max(0.1, std::hypot(ty_raw, tz_raw));
    const double by_vec = -tz_raw / tlen;
    const double bz_vec = ty_raw / tlen;

    // Coherent core near breach -> widens into aerated foaming hydraulic fan approaching impact!
    const double flare = 1.0 + 1.35 * u * u;
    const double rx = base_w * (0.42 + 0.72 * u);
    const double ry = base_h * flare;
    const double wave = 0.08 * std::sin(u * 14.0 - s.sim_time_s * 18.0);

    // Water transitions from deep cerulean translucent core -> frothy aerated white-cyan impact fan
    const float cr = is_oil ? (0.09f + 0.04f * static_cast<float>(u))
                            : (0.14f + 0.76f * static_cast<float>(u * u));
    const float cg = is_oil ? (0.08f + 0.04f * static_cast<float>(u))
                            : (0.58f + 0.36f * static_cast<float>(u));
    const float cb = is_oil ? (0.09f + 0.04f * static_cast<float>(u))
                            : (0.86f + 0.13f * static_cast<float>(u));

    for (int ir = 0; ir <= kNr; ++ir) {
      const double a = static_cast<double>(ir) * (6.283185307179586 / static_cast<double>(kNr));
      const double ca = std::cos(a);
      const double sa = std::sin(a);
      const double turb = 1.0 + wave * std::sin(3.0 * a + u * 8.0);
      const double px = cx + rx * ca * turb;
      const double py = std::max(0.05, cy + ry * sa * by_vec * turb);
      const double pz = cz + ry * sa * bz_vec * turb;
      pos.push_back(static_cast<float>(px));
      pos.push_back(static_cast<float>(py));
      pos.push_back(static_cast<float>(pz));
      col.push_back(cr);
      col.push_back(cg);
      col.push_back(cb);
    }
  }
  for (int is = 0; is < kNs; ++is) {
    for (int ir = 0; ir < kNr; ++ir) {
      const std::uint32_t a = static_cast<std::uint32_t>(is * (kNr + 1) + ir);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kNr + 1);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(c); idx.push_back(d);
      idx.push_back(a); idx.push_back(d); idx.push_back(b);
    }
  }
  geo.setAttribute("position", fs::attr(std::move(pos), 3));
  geo.setAttribute("color", fs::attr(std::move(col), 3));
  geo.setIndex(std::move(idx));
  geo.computeVertexNormals();
  geo.computeBoundingSphere();
}

}  // namespace

void setTankBleveCameraView(TankBlevePeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
}

TankBlevePeScene buildTankBleve3DPEScene(const PressurizedTankBleve3DSolver& sim) {
  TankBlevePeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_pressurized_tank_bleve_100";
  out.scene->background = fs::Color(0x9bc4ebu);
  setupStudioLightingRig(*out.scene, 2.0, 3.5, 0.0, 36.0, true);
  {
    fs::MaterialParams sky_p{};
    sky_p.color = fs::Color(0xffffffu);
    sky_p.map = proceduralDaylightCloudSkyTexture();
    sky_p.side = fs::Side::Double;
    sky_p.depthWrite = false;
    sky_p.fog = false;
    auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(230.0, 32, 18), fs::basic(sky_p));
    sky_dome->position.set(0.0, 12.0, 0.0);
    out.scene->add(sky_dome);
  }
  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.08, 450.0);
  out.camera->position.set(-10.5, 6.2, 17.5);
  out.camera->lookAt(2.4, 3.6, -0.2);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  // 1. European Industrial Rail Yard: Lawn, Concrete Drainage Apron, Crushed Ballast Embankment, Sleepers & S54 Rails!
  {
    fs::MaterialParams gp{};
    gp.color = fs::Color(0x6c7f54u);
    gp.map = proceduralUrbanLawnGrassTexture();
    gp.shininess = 8.0;
    auto ground = fs::make<fs::Mesh>(fs::boxGeometry(180.0, 0.24, 150.0), fs::phong(gp));
    ground->position.set(6.0, -0.14, 0.0);
    ground->receiveShadow = true;
    out.scene->add(ground);

    fs::MaterialParams bp{};
    bp.color = fs::Color(0x756f68u);
    bp.map = proceduralAsphaltAggregateTexture();
    bp.shininess = 6.0;
    auto ballast = fs::make<fs::Mesh>(fs::boxGeometry(72.0, 0.22, 4.4), fs::phong(bp));
    ballast->position.set(6.0, -0.01, 0.0);
    ballast->receiveShadow = true;
    out.scene->add(ballast);

    fs::MaterialParams ap{};
    ap.color = fs::Color(0xb6b2a9u);
    ap.map = proceduralConcreteMasonryTexture();
    ap.shininess = 14.0;
    auto apron = fs::make<fs::Mesh>(fs::boxGeometry(64.0, 0.08, 10.5), fs::phong(ap));
    apron->position.set(4.0, -0.04, +7.4);
    apron->receiveShadow = true;
    out.scene->add(apron);

    // 42 Creosote Timber Sleepers & 2 Gleaming S54 Parallel Steel Rails (1.435 m European Gauge!)
    fs::MaterialParams tp{};
    tp.color = fs::Color(0x3f2f24u);
    tp.shininess = 8.0;
    auto tie_mat = fs::phong(tp);
    auto tie_geo = fs::boxGeometry(0.24, 0.12, 2.55);
    for (int i = -16; i <= 25; ++i) {
      auto tie = fs::make<fs::Mesh>(tie_geo, tie_mat);
      tie->position.set(static_cast<double>(i) * 1.35, 0.06, 0.0);
      tie->receiveShadow = true;
      out.scene->add(tie);
    }
    fs::MaterialParams rp{};
    rp.color = fs::Color(0xa6b4c4u);
    rp.shininess = 96.0;
    auto rail_mat = fs::phong(rp);
    auto rail_geo = fs::boxGeometry(68.0, 0.15, 0.08);
    for (double rz : {-0.718, +0.718}) {
      auto rail = fs::make<fs::Mesh>(rail_geo, rail_mat);
      rail->position.set(6.0, 0.16, rz);
      rail->castShadow = true;
      out.scene->add(rail);
    }

    // Trackside German Brick & Glass Signal Tower (Stellwerk) at x = +9.2, z = -5.6 (framed cleanly right-midground!)
    fs::MaterialParams brp{};
    brp.color = fs::Color(0x914a3au);
    brp.map = proceduralConcreteMasonryTexture();
    brp.shininess = 10.0;
    auto cabin = fs::make<fs::Mesh>(fs::boxGeometry(4.8, 3.8, 3.2), fs::phong(brp));
    cabin->position.set(+9.2, 1.90, -5.9);
    cabin->castShadow = true;
    cabin->receiveShadow = true;
    out.scene->add(cabin);

    // Dark interior recessed bay behind signal cabin window so shattering leaves a visible dark void!
    fs::MaterialParams intp{};
    intp.color = fs::Color(0x111827u);
    intp.shininess = 6.0;
    auto inner_bay = fs::make<fs::Mesh>(fs::boxGeometry(3.8, 1.45, 0.20), fs::phong(intp));
    inner_bay->position.set(+9.2, 2.55, -4.42);
    out.scene->add(inner_bay);

    fs::MaterialParams rfp{};
    rfp.color = fs::Color(0x475569u);
    rfp.shininess = 18.0;
    auto roof = fs::make<fs::Mesh>(fs::boxGeometry(5.4, 0.28, 3.8), fs::phong(rfp));
    roof->position.set(+9.2, 3.92, -5.9);
    roof->castShadow = true;
    out.scene->add(roof);

    // Steel window mullions framing the Stellwerk observation bay
    for (double mx : {7.3, 8.55, 9.85, 11.1}) {
      auto mullion = fs::make<fs::Mesh>(fs::boxGeometry(0.10, 1.50, 0.14), fs::phong(rfp));
      mullion->position.set(mx, 2.55, -4.32);
      out.scene->add(mullion);
    }

    fs::MaterialParams glp{};
    glp.color = fs::Color(0xbae6fdu);
    glp.emissive = fs::Color(0x38bdf8u);
    glp.emissiveIntensity = 0.22;
    glp.transparent = true;
    glp.opacity = 0.72;
    glp.shininess = 128.0;
    out.signal_glass_mesh = fs::make<fs::Mesh>(fs::boxGeometry(3.75, 1.42, 0.08), fs::phong(glp));
    out.signal_glass_mesh->position.set(+9.2, 2.55, -4.31);
    out.scene->add(out.signal_glass_mesh);
  }

  // 2. 4 Steel 15 kV Railway Catenary Portal Masts + Overhead Contact & Messenger Wires!
  {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x4b5563u);
    mp.shininess = 46.0;
    auto mast_mat = fs::phong(mp);
    fs::MaterialParams ip{};
    ip.color = fs::Color(0x9a3412u);
    auto ins_mat = fs::phong(ip);
    for (const auto& pole : sim.poles()) {
      auto pg = fs::make<fs::Group>();
      pg->position.set(pole.x, 0.0, pole.z);
      auto mast = fs::make<fs::Mesh>(fs::boxGeometry(0.24, pole.height_m, 0.24), mast_mat);
      mast->position.set(0.0, pole.height_m * 0.5, 0.0);
      mast->castShadow = true;
      pg->add(mast);
      const double arm_dir = (pole.z < 0.0) ? +1.0 : -1.0;
      auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.10, 0.12, 3.9), mast_mat);
      arm->position.set(0.0, pole.height_m - 0.55, arm_dir * 1.95);
      arm->castShadow = true;
      pg->add(arm);
      auto diag = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.08, 3.3), mast_mat);
      diag->position.set(0.0, pole.height_m - 1.15, arm_dir * 1.45);
      diag->rotation.x = arm_dir * 0.42;
      pg->add(diag);
      auto ins = fs::make<fs::Mesh>(fs::cylinderGeometry(0.08, 0.08, 0.34, 8), ins_mat);
      ins->position.set(0.0, pole.height_m - 0.72, arm_dir * 3.8);
      pg->add(ins);
      out.scene->add(pg);
      out.pole_groups.push_back(std::move(pg));
    }
    // Overhead 15 kV contact wire & upper messenger cable running along track centerline
    fs::MaterialParams wp{};
    wp.color = fs::Color(0x334155u);
    auto wire_mat = fs::phong(wp);
    auto contact_wire = fs::make<fs::Mesh>(fs::boxGeometry(56.0, 0.03, 0.03), wire_mat);
    contact_wire->position.set(4.0, 5.42, 0.0);
    out.scene->add(contact_wire);
    auto messenger_wire = fs::make<fs::Mesh>(fs::boxGeometry(56.0, 0.025, 0.025), wire_mat);
    messenger_wire->position.set(4.0, 5.95, 0.0);
    out.scene->add(messenger_wire);
  }

  // 3. 42-Ton European Rail Tank Car (Deformable 28x36 Shell + Perforated Baffles + Catwalk + ADR Placards + Bogies!)
  {
    out.tank_group = fs::make<fs::Group>();
    out.scene->add(out.tank_group);

    // 3a. Live Deformable Openable Cylindrical Pressure Shell (DoubleSide + per-vertex plastic heat colors!)
    auto sh_geo = fs::make<fs::BufferGeometry>();
    const auto sm = sim.buildShellMesh();
    sh_geo->setAttribute("position", fs::attr(sm.positions, 3));
    sh_geo->setAttribute("normal", fs::attr(sm.normals, 3));
    sh_geo->setAttribute("color", fs::attr(sm.colors, 3));
    sh_geo->setIndex(sm.indices);
    sh_geo->computeVertexNormals();
    fs::MaterialParams smp{};
    smp.color = fs::Color(0xffffffu);
    smp.vertexColors = true;
    smp.shininess = 82.0;
    smp.side = fs::Side::Double;
    out.shell_mesh = fs::make<fs::Mesh>(sh_geo, fs::phong(smp));
    out.shell_mesh->position.set(0.0, PressurizedTankBleve3DSolver::kAxisRestYM, 0.0);
    out.shell_mesh->castShadow = true;
    out.shell_mesh->receiveShadow = true;
    out.tank_group->add(out.shell_mesh);

    // 3b. 3 Metallic-Rimmed Internal Anti-Slosh Baffle Rings (clearly visible straight through fish-mouth breach!)
    fs::MaterialParams bfp{};
    bfp.color = fs::Color(0x475569u);
    bfp.shininess = 62.0;
    auto baf_mat = fs::phong(bfp);
    for (double bx : {-2.6, 0.35, +3.1}) {
      for (int k = 0; k < 12; ++k) {
        const double a = static_cast<double>(k) * (6.283185307179586 / 12.0);
        auto seg = fs::make<fs::Mesh>(fs::boxGeometry(0.09, 0.28, 0.80), baf_mat);
        seg->position.set(bx, PressurizedTankBleve3DSolver::kAxisRestYM + std::sin(a) * 1.32, std::cos(a) * 1.32);
        seg->rotation.x = -a;
        out.tank_group->add(seg);
      }
    }

    // 3c. Left Bolted Torispherical Steel End-Cap Dome (x = -5.7 m)
    const std::uint32_t dome_hex =
        (sim.config().scenario == TankBleveScenario::HydroWaterHammer) ? 0x387ab8u
      : (sim.config().scenario == TankBleveScenario::CrudeOilPuncture) ? 0x3d4147u
      : (sim.config().scenario == TankBleveScenario::CryoLn2Boiloff)   ? 0xd6e8f5u
                                                                       : 0xe2e8f0u;
    fs::MaterialParams dmp{};
    dmp.color = fs::Color(dome_hex);
    dmp.shininess = 82.0;
    dmp.side = fs::Side::Double;
    auto dome_mat = fs::phong(dmp);
    auto dome_geo = fs::sphereGeometry(PressurizedTankBleve3DSolver::kRadiusM, 24, 16);
    auto left_dome = fs::make<fs::Mesh>(dome_geo, dome_mat);
    left_dome->position.set(-0.5 * PressurizedTankBleve3DSolver::kBarrelLenM,
                            PressurizedTankBleve3DSolver::kAxisRestYM, 0.0);
    left_dome->scale.set(0.58, 1.0, 1.0);
    left_dome->castShadow = true;
    out.tank_group->add(left_dome);

    // 3d. Top Pressure-Relief Safety Dome, Galvanized Catwalk Walkway, Safety Railings & ADR Hazard Placards!
    fs::MaterialParams galvp{};
    galvp.color = fs::Color(0x94a3b8u);
    galvp.shininess = 74.0;
    auto galv_mat = fs::phong(galvp);

    auto manway = fs::make<fs::Mesh>(fs::cylinderGeometry(0.42, 0.48, 0.34, 16), baf_mat);
    manway->position.set(-2.9, PressurizedTankBleve3DSolver::kAxisRestYM + 1.54, 0.0);
    manway->castShadow = true;
    out.tank_group->add(manway);

    auto catwalk = fs::make<fs::Mesh>(fs::boxGeometry(3.2, 0.05, 0.64), galv_mat);
    catwalk->position.set(-3.4, PressurizedTankBleve3DSolver::kAxisRestYM + 1.58, -0.35);
    out.tank_group->add(catwalk);
    auto top_rail = fs::make<fs::Mesh>(fs::boxGeometry(3.2, 0.04, 0.04), galv_mat);
    top_rail->position.set(-3.4, PressurizedTankBleve3DSolver::kAxisRestYM + 2.15, -0.64);
    out.tank_group->add(top_rail);
    for (double rx : {-4.9, -3.4, -1.9}) {
      auto post = fs::make<fs::Mesh>(fs::boxGeometry(0.04, 0.58, 0.04), galv_mat);
      post->position.set(rx, PressurizedTankBleve3DSolver::kAxisRestYM + 1.86, -0.64);
      out.tank_group->add(post);
    }

    // High-contrast orange/red ADR UN hazard placard diamond mounted on left side of chassis
    fs::MaterialParams adrp{};
    adrp.color = fs::Color((sim.config().scenario == TankBleveScenario::CryoLn2Boiloff) ? 0x22c55eu
                           : (sim.config().scenario == TankBleveScenario::HydroWaterHammer) ? 0x0ea5e9u
                                                                                            : 0xef4444u);
    adrp.shininess = 32.0;
    auto adr_mat = fs::phong(adrp);
    auto placard = fs::make<fs::Mesh>(fs::boxGeometry(0.48, 0.48, 0.04), adr_mat);
    placard->position.set(-4.6, 1.48, +1.08);
    placard->rotation.z = 0.785398;
    out.tank_group->add(placard);

    // 3e. Heavy Welded Steel Underframe, Saddles, Buffers & Twin 2-Axle Rail Bogies (Gleaming Steel Wheels + Springs!)
    fs::MaterialParams chp{};
    chp.color = fs::Color(0x27272au);
    chp.shininess = 34.0;
    auto ch_mat = fs::phong(chp);
    auto underframe = fs::make<fs::Mesh>(fs::boxGeometry(12.8, 0.28, 1.92), ch_mat);
    underframe->position.set(0.0, 0.96, 0.0);
    underframe->castShadow = true;
    out.tank_group->add(underframe);
    for (double sx : {-4.2, -1.6, +1.6, +4.2}) {
      auto saddle = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.56, 2.25), ch_mat);
      saddle->position.set(sx, 1.28, 0.0);
      out.tank_group->add(saddle);
    }
    for (double bx : {-6.65, +6.65}) {
      for (double bz : {-0.88, +0.88}) {
        auto buf = fs::make<fs::Mesh>(fs::cylinderGeometry(0.18, 0.14, 0.48, 12), ch_mat);
        buf->position.set(bx, 0.98, bz);
        buf->rotation.z = 1.5707963267948966;
        out.tank_group->add(buf);
      }
    }
    fs::MaterialParams whp{};
    whp.color = fs::Color(0x94a3b8u);
    whp.shininess = 92.0;
    auto wh_mat = fs::phong(whp);
    auto wh_geo = fs::cylinderGeometry(0.45, 0.45, 0.15, 18);
    auto spr_geo = fs::cylinderGeometry(0.10, 0.10, 0.26, 8);
    for (double bgx : {-3.95, +3.95}) {
      auto bogie = fs::make<fs::Mesh>(fs::boxGeometry(2.65, 0.34, 1.88), ch_mat);
      bogie->position.set(bgx, 0.64, 0.0);
      bogie->castShadow = true;
      out.tank_group->add(bogie);
      for (double sz : {-0.86, +0.86}) {
        auto spr = fs::make<fs::Mesh>(spr_geo, galv_mat);
        spr->position.set(bgx, 0.72, sz);
        out.tank_group->add(spr);
      }
      for (double ax : {-0.85, +0.85}) {
        auto axle = fs::make<fs::Mesh>(fs::cylinderGeometry(0.09, 0.09, 1.82, 10), wh_mat);
        axle->position.set(bgx + ax, 0.58, 0.0);
        axle->rotation.x = 1.5707963267948966;
        out.tank_group->add(axle);
        for (double wz : {-0.72, +0.72}) {
          auto wheel = fs::make<fs::Mesh>(wh_geo, wh_mat);
          wheel->position.set(bgx + ax, 0.58, wz);
          wheel->rotation.x = 1.5707963267948966;
          wheel->castShadow = true;
          out.tank_group->add(wheel);
        }
      }
    }

    // 3f. Independent Right Torispherical End-Cap Dome (detaches & rockets +X in BLEVE mode!)
    out.right_dome_group = fs::make<fs::Group>();
    auto r_dome = fs::make<fs::Mesh>(dome_geo, dome_mat);
    r_dome->scale.set(0.58, 1.0, 1.0);
    r_dome->castShadow = true;
    out.right_dome_group->add(r_dome);
    auto weld_ring = fs::make<fs::Mesh>(fs::cylinderGeometry(1.53, 1.53, 0.16, 22), galv_mat);
    weld_ring->rotation.z = 1.5707963267948966;
    out.right_dome_group->add(weld_ring);
    out.right_dome_group->position.set(0.5 * PressurizedTankBleve3DSolver::kBarrelLenM,
                                       PressurizedTankBleve3DSolver::kAxisRestYM, 0.0);
    out.scene->add(out.right_dome_group);
  }

  // 4. Heavy Industrial Rail Coupler Ram Carriage (for CrudeOilPuncture side-collision preset)
  {
    out.ram_group = fs::make<fs::Group>();
    fs::MaterialParams rmp{};
    rmp.color = fs::Color(0xd97706u);
    rmp.shininess = 46.0;
    auto body = fs::make<fs::Mesh>(fs::boxGeometry(2.1, 1.35, 3.2), fs::phong(rmp));
    body->position.set(0.0, 1.45, +1.6);
    body->castShadow = true;
    out.ram_group->add(body);
    fs::MaterialParams stp{};
    stp.color = fs::Color(0x334155u);
    stp.shininess = 85.0;
    auto coupler = fs::make<fs::Mesh>(fs::boxGeometry(0.46, 0.42, 0.95), fs::phong(stp));
    coupler->position.set(0.0, 2.38, -0.35);
    coupler->castShadow = true;
    out.ram_group->add(coupler);
    out.ram_group->visible = sim.summary().ram_active;
    out.scene->add(out.ram_group);
  }

  // 5. Real Procedural GLSL Volumetric Boiling Cauliflower BLEVE Fireball + Incandescent Stem + Fresnel Blast Shell!
  {
    out.fireball_core_mesh = fs::make<fs::Mesh>(
        fs::sphereGeometry(1.0, 40, 28),
        createVolumetricBlastFireballMaterial(out.fireball_time, out.fireball_heat, "tank_bleve_fireball_cap"));
    out.fireball_core_mesh->visible = false;
    out.scene->add(out.fireball_core_mesh);

    out.fireball_stem_mesh = fs::make<fs::Mesh>(
        fs::sphereGeometry(1.0, 28, 20),
        createVolumetricBlastFireballMaterial(out.stem_time, out.stem_heat, "tank_bleve_fireball_stem"));
    out.fireball_stem_mesh->visible = false;
    out.scene->add(out.fireball_stem_mesh);

    out.shock_mesh = fs::make<fs::Mesh>(
        fs::sphereGeometry(1.0, 44, 24),
        createBlastShockwaveShellMaterial(out.shockwave_intensity, "tank_bleve_shock_shell"));
    out.shock_mesh->visible = false;
    out.scene->add(out.shock_mesh);

    // Live Dynamic 3D Curved Parabolic Hydraulic Jet Stream Tube (HydroWaterHammer & CrudeOilPuncture)
    auto jet_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams jmp{};
    jmp.color = fs::Color(0xffffffu);
    jmp.vertexColors = true;
    jmp.shininess = 135.0;
    jmp.transparent = true;
    jmp.opacity = (sim.config().scenario == TankBleveScenario::CrudeOilPuncture) ? 0.94 : 0.80;
    jmp.side = fs::Side::Double;
    out.jet_stream_mesh = fs::make<fs::Mesh>(jet_geo, fs::phong(jmp));
    out.jet_stream_mesh->visible = false;
    out.scene->add(out.jet_stream_mesh);

    // Organic Multi-Lobe Wet Drainage Spill Pool sitting cleanly on concrete apron (NEVER slicing across rails!)
    fs::MaterialParams plp{};
    plp.color = (sim.config().scenario == TankBleveScenario::CrudeOilPuncture) ? fs::Color(0x141417u)
              : (sim.config().scenario == TankBleveScenario::CryoLn2Boiloff)   ? fs::Color(0xdbeafeu)
                                                                               : fs::Color(0x0369a1u);
    plp.shininess = (sim.config().scenario == TankBleveScenario::CryoLn2Boiloff) ? 28.0 : 128.0;
    plp.transparent = true;
    plp.opacity = (sim.config().scenario == TankBleveScenario::CryoLn2Boiloff) ? 0.42 : 0.72;
    plp.depthWrite = false;
    out.spill_pool_mesh = fs::make<fs::Mesh>(createOrganicSpillPoolGeometry(), fs::phong(plp));
    out.spill_pool_mesh->position.set(0.2, 0.015, +5.4);
    out.spill_pool_mesh->visible = false;
    out.scene->add(out.spill_pool_mesh);
  }

  // 6. Feathered GPU Volumetric Clouds (fs::Points) + Crisp Velocity-Stretched Liquid Streaks & Glass Shards!
  {
    auto vf_geo = fs::make<fs::BufferGeometry>();
    out.vapor_fog_cloud = fs::make<fs::Points>(
        vf_geo, createVolumetricPlumeMaterial(106.0, false, "tank_bleve_vapor_fog"));
    out.vapor_fog_cloud->visible = false;
    out.scene->add(out.vapor_fog_cloud);

    auto sm_geo = fs::make<fs::BufferGeometry>();
    out.soot_smoke_cloud = fs::make<fs::Points>(
        sm_geo, createVolumetricPlumeMaterial(112.0, false, "tank_bleve_soot_smoke"));
    out.soot_smoke_cloud->visible = false;
    out.scene->add(out.soot_smoke_cloud);

    auto fe_geo = fs::make<fs::BufferGeometry>();
    out.fire_ember_cloud = fs::make<fs::Points>(
        fe_geo, createVolumetricPlumeMaterial(48.0, true, "tank_bleve_fire_embers"));
    out.fire_ember_cloud->visible = false;
    out.scene->add(out.fire_ember_cloud);

    auto ws_geo = fs::make<fs::BufferGeometry>();
    out.water_spray_cloud = fs::make<fs::Points>(
        ws_geo, createVolumetricPlumeMaterial(54.0, false, "tank_bleve_water_spray"));
    out.water_spray_cloud->visible = false;
    out.scene->add(out.water_spray_cloud);

    // 110 Crisp Small Velocity-Stretched Liquid Droplet Streaks (NO giant billiard balls!)
    auto drop_geo = fs::cylinderGeometry(0.026, 0.014, 0.36, 6);
    fs::MaterialParams dp_mat_p{};
    dp_mat_p.color = (sim.config().scenario == TankBleveScenario::CrudeOilPuncture)
                         ? fs::Color(0x18181bu)
                         : fs::Color(0x7dd3fcu);
    dp_mat_p.shininess = 132.0;
    dp_mat_p.transparent = true;
    dp_mat_p.opacity = (sim.config().scenario == TankBleveScenario::CrudeOilPuncture) ? 0.94 : 0.78;
    auto drop_mat = fs::phong(dp_mat_p);
    for (int i = 0; i < 110; ++i) {
      auto dm = fs::make<fs::Mesh>(drop_geo, drop_mat);
      dm->visible = false;
      out.scene->add(dm);
      out.droplet_meshes.push_back(std::move(dm));
    }

    // 28 Sharp Tumbling AnnealedFloat Glass Shards from the Shattered Stellwerk Signal Tower!
    auto gls_geo = fs::boxGeometry(0.24, 0.18, 0.025);
    fs::MaterialParams gsp{};
    gsp.color = fs::Color(0xdbeafeu);
    gsp.emissive = fs::Color(0x38bdf8u);
    gsp.emissiveIntensity = 0.25;
    gsp.shininess = 140.0;
    gsp.transparent = true;
    gsp.opacity = 0.86;
    auto gls_mat = fs::phong(gsp);
    for (int i = 0; i < 28; ++i) {
      auto gm = fs::make<fs::Mesh>(gls_geo, gls_mat);
      gm->visible = false;
      out.scene->add(gm);
      out.glass_shard_meshes.push_back(std::move(gm));
    }
  }

  syncTankBleve3DPEScene(out, sim);
  return out;
}

void syncTankBleve3DPEScene(TankBlevePeScene& pe_scene, const PressurizedTankBleve3DSolver& sim) {
  const auto& s = sim.summary();
  const auto scen = sim.config().scenario;

  // 1. Sync 6-DOF Tank Car Pose & Live Deformable "Fish-Mouth" Cylindrical Shell!
  if (pe_scene.tank_group) {
    pe_scene.tank_group->position.set(s.tank_x, s.tank_y, s.tank_z);
    pe_scene.tank_group->rotation.set(s.tank_roll_rad, s.tank_yaw_rad, s.tank_pitch_rad);
  }
  if (pe_scene.shell_mesh && pe_scene.shell_mesh->geometry) {
    const auto sm = sim.buildShellMesh();
    pe_scene.shell_mesh->geometry->setAttribute("position", fs::attr(sm.positions, 3));
    pe_scene.shell_mesh->geometry->setAttribute("color", fs::attr(sm.colors, 3));
    pe_scene.shell_mesh->geometry->computeVertexNormals();
  }

  // 2. Sync Independent Torispherical Steel End-Cap Dome (stays bolted or rockets +X down tracks!)
  if (pe_scene.right_dome_group) {
    pe_scene.right_dome_group->position.set(s.dome_x, s.dome_y, s.dome_z);
    if (s.dome_detached) {
      pe_scene.right_dome_group->rotation.set(s.dome_rx, s.dome_ry, s.dome_rz);
    } else {
      pe_scene.right_dome_group->rotation.set(s.tank_roll_rad, s.tank_yaw_rad, s.tank_pitch_rad);
    }
  }

  // 3. Sync Coupler Ram Carriage & Signal Cabin Glass Window
  if (pe_scene.ram_group) {
    pe_scene.ram_group->visible = s.ram_active;
    pe_scene.ram_group->position.set(s.ram_x, 0.0, s.ram_z);
  }
  if (pe_scene.signal_glass_mesh) {
    pe_scene.signal_glass_mesh->visible = !s.signal_glass_shattered;
  }

  // 4. Sync Trackside Catenary Mast Blast Bending (permanent plastic yield!)
  const auto& poles = sim.poles();
  for (std::size_t i = 0; i < poles.size() && i < pe_scene.pole_groups.size(); ++i) {
    if (pe_scene.pole_groups[i]) {
      pe_scene.pole_groups[i]->rotation.set(poles[i].bend_z_rad, 0.0, -poles[i].bend_x_rad);
    }
  }

  // 5. Sync Volumetric Boiling Cauliflower BLEVE Fireball Cap + Luminous Thermal Stem + Fresnel Blast Shell!
  if (pe_scene.fireball_core_mesh && pe_scene.fireball_time && pe_scene.fireball_heat) {
    const bool show_fb = (s.bleve_ignited && s.fireball_radius_m > 0.45);
    pe_scene.fireball_core_mesh->visible = show_fb;
    if (show_fb) {
      const double r = std::max(0.6, s.fireball_radius_m);
      pe_scene.fireball_core_mesh->position.set(s.tank_x + sim.breachX(), s.fireball_center_y_m, s.tank_z);
      pe_scene.fireball_core_mesh->scale.set(r * 1.18, r * 0.88, r * 1.15);
      pe_scene.fireball_time->value = sim.fireballAgeS();
      const double heat = std::clamp(1.18 * std::exp(-std::max(0.0, sim.fireballAgeS() - 1.8) * 0.25), 0.28, 1.22);
      pe_scene.fireball_heat->value = heat;
    }
  }
  if (pe_scene.fireball_stem_mesh && pe_scene.stem_time && pe_scene.stem_heat) {
    const bool show_stem = (s.bleve_ignited && s.fireball_radius_m > 0.6 && sim.fireballAgeS() < 4.5);
    pe_scene.fireball_stem_mesh->visible = show_stem;
    if (show_stem) {
      const double y_bot = PressurizedTankBleve3DSolver::kAxisRestYM + s.tank_y + 1.5;
      const double y_top = s.fireball_center_y_m - s.fireball_radius_m * 0.35;
      const double h = std::max(1.2, y_top - y_bot);
      const double rad = std::clamp(s.fireball_radius_m * 0.34, 0.75, 1.65);
      pe_scene.fireball_stem_mesh->position.set(s.tank_x + sim.breachX(), 0.5 * (y_bot + y_top), s.tank_z);
      pe_scene.fireball_stem_mesh->scale.set(rad, h * 0.56, rad);
      pe_scene.stem_time->value = sim.fireballAgeS() * 1.35 + 1.7;
      pe_scene.stem_heat->value = std::clamp(0.95 * std::exp(-sim.fireballAgeS() * 0.28), 0.22, 1.05);
    }
  }
  if (pe_scene.shock_mesh && pe_scene.shockwave_intensity) {
    const bool show_sh = (s.shock_radius_m > 0.8 && s.shock_radius_m < 34.0);
    pe_scene.shock_mesh->visible = show_sh;
    if (show_sh) {
      pe_scene.shock_mesh->position.set(s.tank_x + sim.breachX(), 1.8, s.tank_z);
      pe_scene.shock_mesh->scale.set(s.shock_radius_m, s.shock_radius_m * 0.84, s.shock_radius_m);
      pe_scene.shockwave_intensity->value = std::clamp(1.15 * (1.0 - s.shock_radius_m / 34.0), 0.05, 1.15);
    }
  }

  // 6. Sync Live Dynamic 3D Parabolic Hydraulic Jet Stream & Organic Wet Spill Pool!
  if (pe_scene.jet_stream_mesh && pe_scene.jet_stream_mesh->geometry) {
    const bool show_jet = (s.ruptured &&
                           (scen == TankBleveScenario::HydroWaterHammer ||
                            scen == TankBleveScenario::CrudeOilPuncture) &&
                           s.pressure_mpa > 0.12 && sim.crackHalfLenM() > 0.12);
    pe_scene.jet_stream_mesh->visible = show_jet;
    if (show_jet) {
      updateParabolicHydraulicJetGeometry(*pe_scene.jet_stream_mesh->geometry, sim);
    }
  }
  if (pe_scene.spill_pool_mesh) {
    const bool show_pool = (s.spill_pool_radius_m > 0.45 &&
                            scen != TankBleveScenario::LpgBleveFireball);
    pe_scene.spill_pool_mesh->visible = show_pool;
    if (show_pool) {
      // Positioned cleanly on the concrete drainage apron (z = +5.4..+6.0), NEVER slicing over elevated steel rails!
      const double sc = std::clamp(s.spill_pool_radius_m * 0.62, 0.5, 4.6);
      pe_scene.spill_pool_mesh->position.set(s.tank_x + sim.breachX(), 0.018, s.tank_z + 5.6);
      pe_scene.spill_pool_mesh->scale.set(sc * 1.15, 1.0, sc * 0.82);
    }
  }

  // 7. Sync Feathered GPU Volumetric Plumes (Cryo Ground Fog, BLEVE Soot, Fire Embers, Water Spray)
  //    + Crisp Velocity-Stretched Liquid Streaks & Shattered Signal-Tower Glass Shards!
  const auto& pts = sim.particles();
  std::vector<float> vf_pos, vf_col, sm_pos, sm_col, fe_pos, fe_col, ws_pos, ws_col;
  std::size_t drop_i = 0;
  std::size_t glass_i = 0;

  for (const auto& p : pts) {
    if (!p.active) continue;
    const float life = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.15, p.max_age_s), 0.10, 1.0));
    if (p.kind == 0) {
      if (drop_i < pe_scene.droplet_meshes.size()) {
        auto& dm = pe_scene.droplet_meshes[drop_i++];
        dm->visible = true;
        dm->position.set(p.x, p.y, p.z);
        // Orient elongated droplet streak along live velocity vector!
        const double spd = std::max(0.5, std::hypot(p.vx, std::hypot(p.vy, p.vz)));
        const double pitch = std::acos(std::clamp(p.vy / spd, -1.0, 1.0));
        const double yaw = std::atan2(p.vx, p.vz);
        dm->rotation.set(pitch, yaw, 0.0);
        const double stretch = std::clamp(spd * 0.085, 0.55, 2.2);
        dm->scale.set(1.0, stretch, 1.0);
      }
    } else if (p.kind == 4) {
      if (glass_i < pe_scene.glass_shard_meshes.size()) {
        auto& gm = pe_scene.glass_shard_meshes[glass_i++];
        gm->visible = true;
        gm->position.set(p.x, p.y, p.z);
        gm->rotation.set(p.age_s * 7.5 + static_cast<double>(glass_i),
                         p.age_s * 5.2,
                         p.age_s * 6.4);
      }
    } else if (p.kind == 1) {
      if (scen == TankBleveScenario::HydroWaterHammer) {
        ws_pos.push_back(static_cast<float>(p.x));
        ws_pos.push_back(static_cast<float>(p.y));
        ws_pos.push_back(static_cast<float>(p.z));
        ws_col.push_back(0.84f * life);
        ws_col.push_back(0.94f * life);
        ws_col.push_back(1.00f * life);
      } else {
        vf_pos.push_back(static_cast<float>(p.x));
        vf_pos.push_back(static_cast<float>(p.y));
        vf_pos.push_back(static_cast<float>(p.z));
        // Silky dense cold white-blue cryogenic fog / rocketing dome vapor contrail
        const float tint = (scen == TankBleveScenario::CryoLn2Boiloff) ? 0.92f : 0.88f;
        vf_col.push_back(tint * life);
        vf_col.push_back(0.95f * life);
        vf_col.push_back(1.00f * life);
      }
    } else if (p.kind == 3) {
      sm_pos.push_back(static_cast<float>(p.x));
      sm_pos.push_back(static_cast<float>(p.y));
      sm_pos.push_back(static_cast<float>(p.z));
      sm_col.push_back(0.16f * life);
      sm_col.push_back(0.15f * life);
      sm_col.push_back(0.14f * life);
    } else if (p.kind == 2) {
      fe_pos.push_back(static_cast<float>(p.x));
      fe_pos.push_back(static_cast<float>(p.y));
      fe_pos.push_back(static_cast<float>(p.z));
      fe_col.push_back(1.00f * life);
      fe_col.push_back(0.62f * life);
      fe_col.push_back(0.18f * life);
    }
  }
  for (; drop_i < pe_scene.droplet_meshes.size(); ++drop_i) pe_scene.droplet_meshes[drop_i]->visible = false;
  for (; glass_i < pe_scene.glass_shard_meshes.size(); ++glass_i) pe_scene.glass_shard_meshes[glass_i]->visible = false;

  auto syncCloud = [](const std::shared_ptr<fs::Points>& cloud,
                      std::vector<float>& pos, std::vector<float>& col) {
    if (!cloud || !cloud->geometry) return;
    if (!pos.empty()) {
      cloud->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
      cloud->geometry->setAttribute("color", fs::attr(std::move(col), 3));
      cloud->geometry->computeBoundingSphere();
      cloud->visible = true;
    } else {
      cloud->visible = false;
    }
  };
  syncCloud(pe_scene.vapor_fog_cloud, vf_pos, vf_col);
  syncCloud(pe_scene.soot_smoke_cloud, sm_pos, sm_col);
  syncCloud(pe_scene.fire_ember_cloud, fe_pos, fe_col);
  syncCloud(pe_scene.water_spray_cloud, ws_pos, ws_col);

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 101 (Tab #57): 3D High-Speed Rail / Tram Consist Derailment --
// Deformable S54 Vignoles Steel Rails, B70 Concrete Sleeper Shatter,
// Live Catenary Wire Snap + 18,000 K Electric Arc Flash & PE 0.3.0 Glass!
// ============================================================================

namespace {

std::shared_ptr<fs::BufferGeometry> createCurvedBallastEmbankmentGeometry(
    const RailDerailment3DSolver& sim) {
  const auto& sts = sim.stations();
  const int n = static_cast<int>(sts.size());
  // 4-point trapezoidal cross-section: far toe (-3.6), far crown (-2.1), near crown (+2.1), near toe (+3.6)
  constexpr int kProf = 4;
  const double pz[kProf] = {-3.6, -2.05, +2.05, +3.6};
  const double py[kProf] = {-0.08, +0.04, +0.04, -0.08};
  std::vector<float> pos;
  std::vector<float> uvs;
  std::vector<std::uint32_t> idx;
  pos.reserve(static_cast<std::size_t>(n * kProf) * 3u);
  uvs.reserve(static_cast<std::size_t>(n * kProf) * 2u);
  idx.reserve(static_cast<std::size_t>((n - 1) * (kProf - 1)) * 6u);
  for (int i = 0; i < n; ++i) {
    const double x = sts[i].x;
    const double zc = sts[i].z_center;
    for (int p = 0; p < kProf; ++p) {
      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(py[p]));
      pos.push_back(static_cast<float>(zc + pz[p]));
      uvs.push_back(static_cast<float>((x + 32.0) * 0.25));
      uvs.push_back(static_cast<float>(p) / 3.0f);
    }
  }
  for (int i = 0; i + 1 < n; ++i) {
    for (int p = 0; p + 1 < kProf; ++p) {
      const std::uint32_t a = static_cast<std::uint32_t>(i * kProf + p);
      const std::uint32_t b = a + 1u;
      const std::uint32_t c = a + static_cast<std::uint32_t>(kProf);
      const std::uint32_t d = c + 1u;
      idx.push_back(a); idx.push_back(c); idx.push_back(d);
      idx.push_back(a); idx.push_back(d); idx.push_back(b);
    }
  }
  auto geo = fs::make<fs::BufferGeometry>();
  geo->setAttribute("position", fs::attr(std::move(pos), 3));
  geo->setAttribute("uv", fs::attr(std::move(uvs), 2));
  geo->setIndex(std::move(idx));
  geo->computeVertexNormals();
  return geo;
}

void updateCatenaryWireMesh(fs::BufferGeometry& geo, const std::vector<CatenaryWireNode>& nodes) {
  const int n = static_cast<int>(nodes.size());
  if (n < 2) return;
  constexpr double kHw = 0.032;
  std::vector<float> pos;
  std::vector<std::uint32_t> idx;
  pos.reserve(static_cast<std::size_t>(n * 2) * 3u);
  idx.reserve(static_cast<std::size_t>((n - 1) * 6));
  for (int i = 0; i < n; ++i) {
    pos.push_back(static_cast<float>(nodes[i].x));
    pos.push_back(static_cast<float>(nodes[i].y + kHw));
    pos.push_back(static_cast<float>(nodes[i].z));
    pos.push_back(static_cast<float>(nodes[i].x));
    pos.push_back(static_cast<float>(nodes[i].y - kHw));
    pos.push_back(static_cast<float>(nodes[i].z + kHw));
  }
  for (int i = 0; i + 1 < n; ++i) {
    const std::uint32_t a = static_cast<std::uint32_t>(i * 2);
    const std::uint32_t b = a + 1u;
    const std::uint32_t c = a + 2u;
    const std::uint32_t d = a + 3u;
    idx.push_back(a); idx.push_back(c); idx.push_back(d);
    idx.push_back(a); idx.push_back(d); idx.push_back(b);
  }
  geo.setAttribute("position", fs::attr(std::move(pos), 3));
  geo.setIndex(std::move(idx));
  geo.computeVertexNormals();
  geo.computeBoundingSphere();
}

/// Builds jagged branching 18,000 K electric plasma discharge ribbons snapping between catenary wire and roof!
void updateElectricArcBoltsMesh(fs::BufferGeometry& geo,
                                double ax, double ay, double az,
                                double tx, double ty, double tz,
                                double t_s, double intensity) {
  std::vector<float> pos;
  std::vector<float> col;
  std::vector<std::uint32_t> idx;
  auto addBolt = [&](double x0, double y0, double z0, double x1, double y1, double z1,
                     double w, int segs, double seed, float cr, float cg, float cb) {
    const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3u);
    for (int i = 0; i <= segs; ++i) {
      const double u = static_cast<double>(i) / static_cast<double>(segs);
      const double env = std::sin(3.1415926535 * u);
      const double jx = env * 0.42 * std::sin(u * 19.0 + seed + t_s * 34.0);
      const double jy = env * 0.36 * std::cos(u * 23.0 + seed * 1.7 - t_s * 29.0);
      const double jz = env * 0.46 * std::sin(u * 17.0 + seed * 2.3 + t_s * 41.0);
      const double cx = x0 + (x1 - x0) * u + jx;
      const double cy = y0 + (y1 - y0) * u + jy;
      const double cz = z0 + (z1 - z0) * u + jz;
      pos.push_back(static_cast<float>(cx));
      pos.push_back(static_cast<float>(cy + w));
      pos.push_back(static_cast<float>(cz + w * 0.5));
      pos.push_back(static_cast<float>(cx));
      pos.push_back(static_cast<float>(cy - w));
      pos.push_back(static_cast<float>(cz - w * 0.5));
      col.push_back(cr); col.push_back(cg); col.push_back(cb);
      col.push_back(cr); col.push_back(cg); col.push_back(cb);
    }
    for (int i = 0; i < segs; ++i) {
      const std::uint32_t a = base + static_cast<std::uint32_t>(i * 2);
      idx.push_back(a); idx.push_back(a + 2u); idx.push_back(a + 3u);
      idx.push_back(a); idx.push_back(a + 3u); idx.push_back(a + 1u);
    }
  };
  const double bw = 0.055 * std::clamp(intensity, 0.35, 1.35);
  // 3 primary blinding white-cyan jagged plasma arcs + 4 secondary branching corona forks!
  addBolt(ax, ay + 0.55, az, tx, ty, tz, bw * 1.35, 10, 1.1, 0.96f, 0.99f, 1.00f);
  addBolt(ax + 0.25, ay + 0.35, az - 0.15, tx - 0.45, ty + 0.15, tz + 0.25, bw * 0.95, 9, 3.7, 0.52f, 0.88f, 1.00f);
  addBolt(ax - 0.30, ay + 0.45, az + 0.20, tx + 0.55, ty - 0.10, tz - 0.20, bw * 0.85, 9, 6.4, 0.65f, 0.93f, 1.00f);
  addBolt(ax, ay + 0.25, az, ax + 1.15, ay + 1.05, az - 0.65, bw * 0.60, 6, 9.2, 0.40f, 0.82f, 1.00f);
  addBolt(ax, ay + 0.25, az, ax - 1.10, ay + 0.95, az + 0.75, bw * 0.55, 6, 12.8, 0.45f, 0.86f, 1.00f);
  geo.setAttribute("position", fs::attr(std::move(pos), 3));
  geo.setAttribute("color", fs::attr(std::move(col), 3));
  geo.setIndex(std::move(idx));
  geo.computeVertexNormals();
  geo.computeBoundingSphere();
}

}  // namespace

void setRailDerailmentCameraView(RailDerailmentPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 3);
}

RailDerailmentPeScene buildRailDerailment3DPEScene(const RailDerailment3DSolver& sim) {
  RailDerailmentPeScene out;
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_rail_derailment_101";
  out.scene->background = fs::Color(0x9bc4ebu);
  setupStudioLightingRig(*out.scene, 4.0, 4.0, 0.0, 42.0, true);
  {
    fs::MaterialParams sky_p{};
    sky_p.color = fs::Color(0xffffffu);
    sky_p.map = proceduralDaylightCloudSkyTexture();
    sky_p.side = fs::Side::Double;
    sky_p.depthWrite = false;
    sky_p.fog = false;
    auto sky_dome = fs::make<fs::Mesh>(fs::sphereGeometry(250.0, 32, 18), fs::basic(sky_p));
    sky_dome->position.set(4.0, 14.0, 0.0);
    out.scene->add(sky_dome);
  }
  out.camera = fs::perspectiveCamera(44.0, 16.0 / 9.0, 0.08, 460.0);
  out.camera->position.set(-8.0, 7.5, 22.0);
  out.camera->lookAt(4.0, 2.2, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  auto metal_tex = proceduralBrushedMetalTexture();
  auto conc_tex = proceduralConcreteMasonryTexture();
  auto ballast_tex = proceduralAsphaltAggregateTexture();

  // 1. European Rail Corridor: Grass Terrain, Curved Crushed-Granite Ballast Prism, Concrete Cable Trough,
  //    DB Hp1/Hp0 Colour-Light Signal & Layered Distant Treeline + Depot Horizon!
  {
    fs::MaterialParams gp{};
    gp.color = fs::Color(0x64784eu);
    gp.map = proceduralUrbanLawnGrassTexture();
    gp.shininess = 7.0;
    auto ground = fs::make<fs::Mesh>(fs::boxGeometry(220.0, 0.24, 180.0), fs::phong(gp));
    ground->position.set(4.0, -0.18, 0.0);
    ground->receiveShadow = true;
    out.scene->add(ground);

    fs::MaterialParams bp{};
    bp.color = fs::Color(0x6d675fu);
    bp.map = ballast_tex;
    bp.shininess = 5.0;
    auto ballast = fs::make<fs::Mesh>(createCurvedBallastEmbankmentGeometry(sim), fs::phong(bp));
    ballast->receiveShadow = true;
    out.scene->add(ballast);

    // Concrete cable troughing duct along near shoulder (+3.8 m)
    fs::MaterialParams trp{};
    trp.color = fs::Color(0x9ca3afu);
    trp.map = conc_tex;
    trp.shininess = 10.0;
    auto trough_mat = fs::phong(trp);
    for (int i = -10; i <= 14; ++i) {
      const double tx = static_cast<double>(i) * 2.6;
      auto seg = fs::make<fs::Mesh>(fs::boxGeometry(2.52, 0.14, 0.34), trough_mat);
      seg->position.set(tx, 0.01, sim.trackNominalZ(tx) + 3.85);
      seg->rotation.y = sim.trackNominalYaw(tx);
      seg->receiveShadow = true;
      out.scene->add(seg);
    }

    // Authentic German DB Hp1/Hp0 Trackside Colour-Light Signal Mast at x = +12.5, z = -3.4
    {
      const double sx = 12.5;
      const double sz = sim.trackNominalZ(sx) - 3.35;
      fs::MaterialParams smp{};
      smp.color = fs::Color(0x374151u);
      smp.map = metal_tex;
      smp.shininess = 42.0;
      auto smat = fs::phong(smp);
      auto pole = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 4.9, 0.18), smat);
      pole->position.set(sx, 2.45, sz);
      pole->castShadow = true;
      out.scene->add(pole);
      auto head = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 1.15, 0.48), smat);
      head->position.set(sx, 4.75, sz);
      out.scene->add(head);
      // Red/white checkered mast plate (Zs3v / Mastschild)
      fs::MaterialParams msp{};
      msp.color = fs::Color(0xdc2626u);
      auto plate = fs::make<fs::Mesh>(fs::boxGeometry(0.22, 0.95, 0.10), fs::phong(msp));
      plate->position.set(sx - 0.10, 3.2, sz);
      out.scene->add(plate);

      fs::MaterialParams grnp{};
      grnp.color = fs::Color(0x22c55eu);
      grnp.emissive = fs::Color(0x22c55eu);
      grnp.emissiveIntensity = 1.25;
      out.signal_green_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.11, 10, 8), fs::phong(grnp));
      out.signal_green_mesh->position.set(sx - 0.17, 5.02, sz);
      out.scene->add(out.signal_green_mesh);

      fs::MaterialParams redp{};
      redp.color = fs::Color(0xef4444u);
      redp.emissive = fs::Color(0xef4444u);
      redp.emissiveIntensity = 1.45;
      out.signal_red_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.12, 10, 8), fs::phong(redp));
      out.signal_red_mesh->position.set(sx - 0.17, 4.58, sz);
      out.signal_red_mesh->visible = false;
      out.scene->add(out.signal_red_mesh);
    }

    // Distant Background Rail Depot Warehouse & Organic Multi-Canopy Deciduous Treeline (NO toy cones!)
    {
      fs::MaterialParams dwp{};
      dwp.color = fs::Color(0x64748bu);
      dwp.map = conc_tex;
      dwp.shininess = 8.0;
      auto depot = fs::make<fs::Mesh>(fs::boxGeometry(24.0, 6.2, 8.5), fs::phong(dwp));
      depot->position.set(16.0, 3.0, -24.0);
      out.scene->add(depot);
      fs::MaterialParams drp{};
      drp.color = fs::Color(0x334155u);
      auto droof = fs::make<fs::Mesh>(fs::boxGeometry(25.2, 0.55, 9.2), fs::phong(drp));
      droof->position.set(16.0, 6.3, -24.0);
      out.scene->add(droof);
      // Ribbed industrial depot skylight clerestory strip
      fs::MaterialParams sklp{};
      sklp.color = fs::Color(0x93c5fdu);
      sklp.emissive = fs::Color(0x1e3a5fu);
      sklp.emissiveIntensity = 0.25;
      auto dwin = fs::make<fs::Mesh>(fs::boxGeometry(21.0, 1.15, 0.14), fs::phong(sklp));
      dwin->position.set(16.0, 4.65, -19.72);
      out.scene->add(dwin);

      auto leaf_tex = proceduralTreeFoliageCardTexture();
      fs::MaterialParams ftrp{};
      ftrp.color = fs::Color(0x4b633au);
      ftrp.map = leaf_tex;
      ftrp.alphaTest = 0.35;
      ftrp.side = fs::Side::Double;
      ftrp.shininess = 4.0;
      auto foliage_mat = fs::phong(ftrp);
      fs::MaterialParams trkp{};
      trkp.color = fs::Color(0x4b3828u);
      trkp.map = proceduralTimberGrainTexture();
      auto trk_mat = fs::phong(trkp);
      auto card_geo = fs::planeGeometry(4.4, 4.4);
      for (int i = -14; i <= 18; ++i) {
        if (i >= 2 && i <= 9) continue;
        const double fx = static_cast<double>(i) * 3.8 + ((i % 2) ? 0.9 : -0.7);
        const double fz = -18.5 - static_cast<double>(std::abs(i * 7) % 10);
        const double sc = 0.85 + static_cast<double>(std::abs(i * 11) % 5) * 0.16;
        auto trunk = fs::make<fs::Mesh>(fs::cylinderGeometry(0.16, 0.28, 3.2 * sc, 7), trk_mat);
        trunk->position.set(fx, 1.5 * sc, fz);
        out.scene->add(trunk);
        // 3 crossed sunlit organic broadleaf foliage clusters per tree
        for (int c = 0; c < 3; ++c) {
          auto card = fs::make<fs::Mesh>(card_geo, foliage_mat);
          card->position.set(fx + (c - 1) * 0.65 * sc, (3.6 + 0.55 * (c % 2)) * sc, fz + (c == 1 ? 0.4 : -0.2));
          card->rotation.y = static_cast<double>(c) * 1.05 + static_cast<double>(i) * 0.4;
          card->scale.set(sc, sc * 1.15, sc);
          out.scene->add(card);
        }
      }
    }
  }

  // 2. Live Deformable S54 Vignoles Steel Rail Pair (68 stations, foot + web + gleaming running head!)
  {
    auto r_geo = fs::make<fs::BufferGeometry>();
    const auto rm = sim.buildRailPairMesh();
    r_geo->setAttribute("position", fs::attr(rm.positions, 3));
    r_geo->setAttribute("normal", fs::attr(rm.normals, 3));
    r_geo->setAttribute("color", fs::attr(rm.colors, 3));
    r_geo->setIndex(rm.indices);
    r_geo->computeVertexNormals();
    fs::MaterialParams rmp{};
    rmp.color = fs::Color(0xffffffu);
    rmp.vertexColors = true;
    rmp.shininess = 108.0;
    rmp.side = fs::Side::Double;
    out.rail_mesh = fs::make<fs::Mesh>(r_geo, fs::phong(rmp));
    out.rail_mesh->castShadow = true;
    out.scene->add(out.rail_mesh);
  }

  // 3. 64 Dynamic B70 Prestressed Concrete Sleepers (flip & spin out of ballast when sheared!)
  {
    fs::MaterialParams slp{};
    slp.color = fs::Color(0x9ca3afu);
    slp.map = conc_tex;
    slp.shininess = 10.0;
    auto sl_mat = fs::phong(slp);
    auto sl_geo = fs::boxGeometry(0.26, 0.16, 2.55);
    for (std::size_t i = 0; i < sim.sleepers().size(); ++i) {
      auto sm = fs::make<fs::Mesh>(sl_geo, sl_mat);
      sm->castShadow = true;
      sm->receiveShadow = true;
      out.scene->add(sm);
      out.sleeper_meshes.push_back(std::move(sm));
    }
  }

  // 4. 5 Galvanized Steel Catenary Portal Masts + Live Dynamic 48-Node Overhead Contact Wire + 18,000 K Arc Flash!
  {
    fs::MaterialParams mp{};
    mp.color = fs::Color(0x525d6au);
    mp.map = metal_tex;
    mp.shininess = 56.0;
    auto mast_mat = fs::phong(mp);
    fs::MaterialParams ip{};
    ip.color = fs::Color(0x9a3412u);
    ip.shininess = 68.0;
    auto ins_mat = fs::phong(ip);
    for (const auto& mast : sim.masts()) {
      auto mg = fs::make<fs::Group>();
      mg->position.set(mast.x, 0.0, mast.z);
      auto col = fs::make<fs::Mesh>(fs::boxGeometry(0.24, mast.height_m, 0.24), mast_mat);
      col->position.set(0.0, mast.height_m * 0.5, 0.0);
      col->castShadow = true;
      mg->add(col);
      // Concrete foundation plinth
      fs::MaterialParams plin_p{};
      plin_p.color = fs::Color(0x9ca3afu);
      plin_p.map = conc_tex;
      plin_p.shininess = 8.0;
      auto plinth = fs::make<fs::Mesh>(fs::boxGeometry(0.55, 0.36, 0.55), fs::phong(plin_p));
      plinth->position.set(0.0, 0.18, 0.0);
      mg->add(plinth);
      const double adir = (mast.z > sim.trackNominalZ(mast.x)) ? -1.0 : +1.0;
      auto arm = fs::make<fs::Mesh>(fs::boxGeometry(0.09, 0.11, 3.2), mast_mat);
      arm->position.set(0.0, mast.height_m - 0.65, adir * 1.6);
      arm->castShadow = true;
      mg->add(arm);
      auto stay = fs::make<fs::Mesh>(fs::boxGeometry(0.07, 0.07, 2.7), mast_mat);
      stay->position.set(0.0, mast.height_m - 1.25, adir * 1.25);
      stay->rotation.x = adir * 0.44;
      mg->add(stay);
      auto ins = fs::make<fs::Mesh>(fs::cylinderGeometry(0.08, 0.08, 0.36, 8), ins_mat);
      ins->position.set(0.0, mast.height_m - 0.85, adir * 3.05);
      mg->add(ins);
      out.scene->add(mg);
      out.mast_groups.push_back(std::move(mg));
    }

    auto w_geo = fs::make<fs::BufferGeometry>();
    updateCatenaryWireMesh(*w_geo, sim.wireNodes());
    fs::MaterialParams wmp{};
    wmp.color = fs::Color(0x27272au);
    wmp.shininess = 48.0;
    wmp.side = fs::Side::Double;
    out.wire_mesh = fs::make<fs::Mesh>(w_geo, fs::phong(wmp));
    out.scene->add(out.wire_mesh);

    // Real Jagged Branching 18,000 K Electric Plasma Discharge Bolts (NO cartoon round bubble!)
    auto ab_geo = fs::make<fs::BufferGeometry>();
    fs::MaterialParams abp{};
    abp.color = fs::Color(0xffffffu);
    abp.vertexColors = true;
    abp.emissive = fs::Color(0x7dd3fcu);
    abp.emissiveIntensity = 1.85;
    abp.side = fs::Side::Double;
    abp.depthWrite = false;
    out.arc_bolt_mesh = fs::make<fs::Mesh>(ab_geo, fs::phong(abp));
    out.arc_bolt_mesh->visible = false;
    out.scene->add(out.arc_bolt_mesh);
  }

  // 5. Modern German Commuter Station Platform & Steel/Glass Shelter Canopy (positioned cleanly clear of Mast #2!)
  {
    const auto& cp = sim.canopy();
    // Concrete commuter platform slab + yellow tactile edge strip
    fs::MaterialParams plp{};
    plp.color = fs::Color(0xa8a29eu);
    plp.map = conc_tex;
    plp.shininess = 12.0;
    auto plat = fs::make<fs::Mesh>(fs::boxGeometry(12.2, 0.56, 3.6), fs::phong(plp));
    plat->position.set(cp.x + 1.8, 0.24, cp.z + 1.15);
    plat->receiveShadow = true;
    plat->castShadow = true;
    out.scene->add(plat);
    fs::MaterialParams tlp{};
    tlp.color = fs::Color(0xfacc15u);
    tlp.shininess = 20.0;
    auto tactile = fs::make<fs::Mesh>(fs::boxGeometry(12.2, 0.02, 0.22), fs::phong(tlp));
    tactile->position.set(cp.x + 1.8, 0.53, cp.z - 0.42);
    out.scene->add(tactile);

    out.canopy_group = fs::make<fs::Group>();
    out.canopy_group->position.set(cp.x + 1.6, 0.52, cp.z + 0.75);
    fs::MaterialParams frp{};
    frp.color = fs::Color(0x334155u);
    frp.map = metal_tex;
    frp.shininess = 72.0;
    auto frame_mat = fs::phong(frp);
    for (double cx : {-3.6, 0.0, +3.6}) {
      auto post = fs::make<fs::Mesh>(fs::boxGeometry(0.16, 2.75, 0.16), frame_mat);
      post->position.set(cx, 1.38, +0.55);
      post->castShadow = true;
      out.canopy_group->add(post);
      auto beam = fs::make<fs::Mesh>(fs::boxGeometry(0.12, 0.14, 2.25), frame_mat);
      beam->position.set(cx, 2.75, -0.25);
      beam->castShadow = true;
      out.canopy_group->add(beam);
    }
    auto fascia = fs::make<fs::Mesh>(fs::boxGeometry(7.8, 0.18, 0.14), frame_mat);
    fascia->position.set(0.0, 2.78, -1.25);
    out.canopy_group->add(fascia);
    // Blue DB station nameplate ("BAUNATAL-MITTE")
    fs::MaterialParams signp{};
    signp.color = fs::Color(0x1e3a8au);
    signp.shininess = 40.0;
    auto sign = fs::make<fs::Mesh>(fs::boxGeometry(2.8, 0.36, 0.08), fs::phong(signp));
    sign->position.set(0.0, 2.48, -1.20);
    out.canopy_group->add(sign);

    // Shatterable Blue-Tinted AnnealedFloat Canopy Roof & Back Glass Panels!
    out.canopy_glass_group = fs::make<fs::Group>();
    fs::MaterialParams cglp{};
    cglp.color = fs::Color(0xbae6fdu);
    cglp.emissive = fs::Color(0x0284c7u);
    cglp.emissiveIntensity = 0.14;
    cglp.transparent = true;
    cglp.opacity = 0.56;
    cglp.shininess = 132.0;
    cglp.side = fs::Side::Double;
    auto cglass_mat = fs::phong(cglp);
    auto roof_gl = fs::make<fs::Mesh>(fs::boxGeometry(7.4, 0.04, 2.05), cglass_mat);
    roof_gl->position.set(0.0, 2.83, -0.25);
    out.canopy_glass_group->add(roof_gl);
    for (double gx : {-1.8, +1.8}) {
      auto back_gl = fs::make<fs::Mesh>(fs::boxGeometry(3.35, 2.15, 0.04), cglass_mat);
      back_gl->position.set(gx, 1.38, +0.52);
      out.canopy_glass_group->add(back_gl);
    }
    out.canopy_group->add(out.canopy_glass_group);
    out.scene->add(out.canopy_group);
  }

  // 6. Ultra-Detailed 3-Car Articulated European RegioTram / Regional Express Consist + Live PE 0.3.0 PVB Glass!
  {
    const bool is_tram = (sim.config().scenario == RailDerailScenario::TramSwitchSplit);
    fs::MaterialParams upper_p{};
    upper_p.color = fs::Color(is_tram ? 0xf8fafcu : 0xeef2f6u);
    upper_p.map = metal_tex;
    upper_p.shininess = 88.0;
    auto upper_mat = fs::phong(upper_p);

    fs::MaterialParams stripe_p{};
    stripe_p.color = fs::Color(is_tram ? 0x0284c7u : 0xc81e1eu);  // Kassel RegioTram blue vs DB Regional crimson!
    stripe_p.map = metal_tex;
    stripe_p.shininess = 78.0;
    auto stripe_mat = fs::phong(stripe_p);

    fs::MaterialParams roof_p{};
    roof_p.color = fs::Color(0x3f4752u);
    roof_p.map = metal_tex;
    roof_p.shininess = 46.0;
    auto roof_mat = fs::phong(roof_p);

    fs::MaterialParams skirt_p{};
    skirt_p.color = fs::Color(0x1e242bu);
    skirt_p.shininess = 32.0;
    auto skirt_mat = fs::phong(skirt_p);

    fs::MaterialParams interior_p{};
    interior_p.color = fs::Color(0x111827u);
    interior_p.shininess = 8.0;
    auto interior_mat = fs::phong(interior_p);

    fs::MaterialParams seat_p{};
    seat_p.color = fs::Color(0x1d4ed8u);  // Authentic DB/RegioTram cobalt passenger seat upholstery!
    seat_p.shininess = 14.0;
    auto seat_mat = fs::phong(seat_p);

    fs::MaterialParams ceil_p{};
    ceil_p.color = fs::Color(0xfef9c3u);
    ceil_p.emissive = fs::Color(0xfde68au);
    ceil_p.emissiveIntensity = 0.55;
    auto ceil_mat = fs::phong(ceil_p);

    fs::MaterialParams win_p{};
    win_p.color = fs::Color(0x1e3a5fu);
    win_p.emissive = fs::Color(0x38bdf8u);
    win_p.emissiveIntensity = 0.12;
    win_p.transparent = true;
    win_p.opacity = 0.78;
    win_p.shininess = 140.0;
    auto win_mat = fs::phong(win_p);

    fs::MaterialParams wh_p{};
    wh_p.color = fs::Color(0x94a3b8u);
    wh_p.shininess = 96.0;
    auto wh_mat = fs::phong(wh_p);
    auto wh_geo = fs::cylinderGeometry(0.42, 0.42, 0.14, 18);

    fs::MaterialParams hl_p{};
    hl_p.color = fs::Color(0xfef9c3u);
    hl_p.emissive = fs::Color(0xfef08au);
    hl_p.emissiveIntensity = 1.6;
    auto hl_mat = fs::phong(hl_p);

    fs::MaterialParams tl_p{};
    tl_p.color = fs::Color(0xef4444u);
    tl_p.emissive = fs::Color(0xdc2626u);
    tl_p.emissiveIntensity = 1.4;
    auto tl_mat = fs::phong(tl_p);

    for (int ci = 0; ci < 3; ++ci) {
      auto cg = fs::make<fs::Group>();
      const double clen = 10.4;
      const double cw = 2.65;

      // Underbody skirt & chassis frame
      auto chassis = fs::make<fs::Mesh>(fs::boxGeometry(clen - 0.2, 0.42, cw - 0.12), skirt_mat);
      chassis->position.set(0.0, 0.88, 0.0);
      chassis->castShadow = true;
      cg->add(chassis);

      // Lower crimson/blue beltline body + recessed interior cabin core + upper brushed silver crown
      auto lower_body = fs::make<fs::Mesh>(fs::boxGeometry(clen, 0.86, cw), stripe_mat);
      lower_body->position.set(0.0, 1.48, 0.0);
      lower_body->castShadow = true;
      lower_body->receiveShadow = true;
      cg->add(lower_body);

      // Deep recessed hollow cabin spine + passenger seat rows + overhead light strip (visible when ESG windows shatter!)
      auto cabin_spine = fs::make<fs::Mesh>(fs::boxGeometry(clen - 0.28, 1.12, 0.92), interior_mat);
      cabin_spine->position.set(0.0, 2.48, 0.0);
      cg->add(cabin_spine);
      auto ceil_strip = fs::make<fs::Mesh>(fs::boxGeometry(clen - 0.6, 0.06, 0.55), ceil_mat);
      ceil_strip->position.set(0.0, 3.04, 0.0);
      cg->add(ceil_strip);
      for (double sx : {-3.9, -2.6, -1.3, 0.0, +1.3, +2.6, +3.9}) {
        for (double sz : {-0.88, +0.88}) {
          auto seat = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.62, 0.46), seat_mat);
          seat->position.set(sx, 2.24, sz);
          cg->add(seat);
        }
      }

      // Structural window pillars between panoramic passenger glass bays
      for (double px : {-5.05, -2.55, 0.0, +2.55, +5.05}) {
        auto pillar = fs::make<fs::Mesh>(fs::boxGeometry(0.28, 1.22, cw + 0.02), upper_mat);
        pillar->position.set(px, 2.50, 0.0);
        cg->add(pillar);
      }

      // Upper roof cantrail + aerodynamic roof fairing + twin HVAC pods
      auto upper_band = fs::make<fs::Mesh>(fs::boxGeometry(clen, 0.36, cw), upper_mat);
      upper_band->position.set(0.0, 3.24, 0.0);
      upper_band->castShadow = true;
      cg->add(upper_band);
      auto roof_cap = fs::make<fs::Mesh>(fs::boxGeometry(clen - 0.4, 0.22, cw - 0.36), roof_mat);
      roof_cap->position.set(0.0, 3.48, 0.0);
      roof_cap->castShadow = true;
      cg->add(roof_cap);
      for (double hx : {-2.6, +2.6}) {
        auto hvac = fs::make<fs::Mesh>(fs::boxGeometry(2.1, 0.28, 1.45), roof_mat);
        hvac->position.set(hx, 3.68, 0.0);
        hvac->castShadow = true;
        cg->add(hvac);
      }

      // Detailed Red Diamond Scissor Pantograph on Center Car (Car 1) reaching 15 kV overhead wire!
      if (ci == 1) {
        fs::MaterialParams pnp{};
        pnp.color = fs::Color(0xdc2626u);
        pnp.shininess = 72.0;
        auto pan_mat = fs::phong(pnp);
        auto pbase = fs::make<fs::Mesh>(fs::boxGeometry(1.1, 0.14, 0.95), skirt_mat);
        pbase->position.set(0.0, 3.66, 0.0);
        cg->add(pbase);
        auto arm1 = fs::make<fs::Mesh>(fs::boxGeometry(1.55, 0.06, 0.06), pan_mat);
        arm1->position.set(-0.35, 4.18, 0.0);
        arm1->rotation.z = 0.64;
        cg->add(arm1);
        auto arm2 = fs::make<fs::Mesh>(fs::boxGeometry(1.55, 0.06, 0.06), pan_mat);
        arm2->position.set(+0.22, 4.92, 0.0);
        arm2->rotation.z = -0.58;
        cg->add(arm2);
        auto collector = fs::make<fs::Mesh>(fs::boxGeometry(0.18, 0.06, 1.65), wh_mat);
        collector->position.set(-0.32, 5.40, 0.0);
        cg->add(collector);
      }

      // Aerodynamic Sloped Cab Nose + Glowing LED Headlights/Taillights + Scharfenberg Coupler on Car 0 & Car 2!
      if (ci == 0 || ci == 2) {
        const double dir = (ci == 0) ? +1.0 : -1.0;
        auto nose_low = fs::make<fs::Mesh>(fs::boxGeometry(0.85, 0.92, cw - 0.12), stripe_mat);
        nose_low->position.set(dir * 5.38, 1.44, 0.0);
        nose_low->castShadow = true;
        cg->add(nose_low);
        auto cpl = fs::make<fs::Mesh>(fs::cylinderGeometry(0.14, 0.14, 0.65, 8), skirt_mat);
        cpl->position.set(dir * 5.95, 1.05, 0.0);
        cpl->rotation.z = 1.570796;
        cg->add(cpl);
        auto lamp_mat = (ci == 0) ? hl_mat : tl_mat;
        for (double lz : {-0.88, +0.88}) {
          auto lamp = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.18, 0.34), lamp_mat);
          lamp->position.set(dir * 5.80, 1.48, lz);
          cg->add(lamp);
        }
        // Dark destination display header above cab windshield
        auto dest = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 0.24, 1.65), skirt_mat);
        dest->position.set(dir * 5.20, 3.16, 0.0);
        cg->add(dest);

        // Live PE 0.3.0 LaminatedPVB Panoramic Cab Windshield on Lead Car 0 (512x256 RGBA8 spiderweb + 3D bow!)
        if (ci == 0) {
          pe::physics::GlassPaneConfig spec{};
          spec.regime = pe::physics::GlassRegime::LaminatedPVB;
          spec.width_m = 2.34;
          spec.height_m = 1.24;
          spec.thickness_mm = 6.2;
          spec.tex_width = 512;
          spec.tex_height = 256;
          out.lead_ws_fracture.configure(spec);
          std::vector<std::uint8_t> init_rgba(512u * 256u * 4u, 0u);
          for (std::size_t k = 0; k < init_rgba.size(); k += 4u) {
            init_rgba[k + 0u] = 28u; init_rgba[k + 1u] = 56u;
            init_rgba[k + 2u] = 92u; init_rgba[k + 3u] = 198u;
          }
          out.lead_ws_tex = fs::dataTexture(std::move(init_rgba), 512, 256, fs::PixelFormat::RGBA);
          out.lead_ws_tex->name = "pe030_rail_lead_pvb_windshield";
          out.lead_ws_tex->srgb = true;
          out.lead_ws_tex->wrapS = fs::Wrapping::ClampToEdge;
          out.lead_ws_tex->wrapT = fs::Wrapping::ClampToEdge;
          out.lead_ws_tex->minFilter = fs::Filter::Linear;
          out.lead_ws_tex->magFilter = fs::Filter::Linear;
          out.lead_ws_tex->generateMipmaps = false;
          out.lead_ws_tex->flipY = false;
          out.lead_ws_tex->needsUpdate();

          constexpr int kNu = 14, kNv = 8;
          std::vector<float> pos, nrm, uvs;
          std::vector<std::uint32_t> idx;
          for (int j = 0; j <= kNv; ++j) {
            const double v = static_cast<double>(j) / static_cast<double>(kNv);
            for (int i = 0; i <= kNu; ++i) {
              const double u = static_cast<double>(i) / static_cast<double>(kNu);
              const double lz = (u - 0.5) * 2.32;
              const double ly = (v - 0.5) * 1.22;
              const double lx = 0.08 * (1.0 - 4.0 * (u - 0.5) * (u - 0.5));
              pos.push_back(static_cast<float>(lx));
              pos.push_back(static_cast<float>(ly));
              pos.push_back(static_cast<float>(lz));
              nrm.push_back(1.0f); nrm.push_back(0.0f); nrm.push_back(0.0f);
              uvs.push_back(static_cast<float>(u));
              uvs.push_back(static_cast<float>(v));
            }
          }
          for (int j = 0; j < kNv; ++j) {
            for (int i = 0; i < kNu; ++i) {
              const std::uint32_t a = static_cast<std::uint32_t>(j * (kNu + 1) + i);
              const std::uint32_t b = a + 1u;
              const std::uint32_t c = a + static_cast<std::uint32_t>(kNu + 1);
              const std::uint32_t d = c + 1u;
              idx.push_back(a); idx.push_back(c); idx.push_back(d);
              idx.push_back(a); idx.push_back(d); idx.push_back(b);
            }
          }
          auto wgeo = fs::make<fs::BufferGeometry>();
          wgeo->setAttribute("position", fs::attr(std::move(pos), 3));
          wgeo->setAttribute("normal", fs::attr(std::move(nrm), 3));
          wgeo->setAttribute("uv", fs::attr(std::move(uvs), 2));
          wgeo->setIndex(std::move(idx));
          wgeo->computeVertexNormals();
          fs::MaterialParams wsp{};
          wsp.color = fs::Color(0xffffffu);
          wsp.map = out.lead_ws_tex;
          wsp.transparent = true;
          wsp.opacity = 0.92;
          wsp.shininess = 148.0;
          wsp.side = fs::Side::Double;
          out.lead_ws_mesh = fs::make<fs::Mesh>(wgeo, fs::phong(wsp));
          out.lead_ws_mesh->position.set(5.32, 2.48, 0.0);
          out.lead_ws_mesh->rotation.z = 0.22;  // Sleek sloped panoramic cab rake!
          cg->add(out.lead_ws_mesh);
        } else {
          auto rear_ws = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 1.18, 2.28), win_mat);
          rear_ws->position.set(-5.30, 2.48, 0.0);
          rear_ws->rotation.z = -0.22;
          cg->add(rear_ws);
        }
      }

      // Shatterable Side TemperedESG Passenger Window Group (hides cleanly upon impact!)
      auto swg = fs::make<fs::Group>();
      for (double sz : {-cw * 0.5 - 0.01, +cw * 0.5 + 0.01}) {
        for (double wx : {-3.8, -1.28, +1.28, +3.8}) {
          auto pane = fs::make<fs::Mesh>(fs::boxGeometry(2.18, 1.14, 0.04), win_mat);
          pane->position.set(wx, 2.50, sz);
          swg->add(pane);
        }
      }
      cg->add(swg);
      out.car_side_windows.push_back(std::move(swg));

      // Twin 2-Axle Rail Bogies with Gleaming Steel Flanged Wheelsets & Axles!
      for (double bx : {-3.55, +3.55}) {
        auto bog = fs::make<fs::Mesh>(fs::boxGeometry(2.35, 0.34, 1.92), skirt_mat);
        bog->position.set(bx, 0.58, 0.0);
        bog->castShadow = true;
        cg->add(bog);
        for (double ax : {-0.78, +0.78}) {
          auto axle = fs::make<fs::Mesh>(fs::cylinderGeometry(0.08, 0.08, 1.78, 8), wh_mat);
          axle->position.set(bx + ax, 0.55, 0.0);
          axle->rotation.x = 1.570796;
          cg->add(axle);
          for (double wz : {-0.72, +0.72}) {
            auto wheel = fs::make<fs::Mesh>(wh_geo, wh_mat);
            wheel->position.set(bx + ax, 0.55, wz);
            wheel->rotation.x = 1.570796;
            wheel->castShadow = true;
            cg->add(wheel);
          }
        }
      }

      out.scene->add(cg);
      out.car_groups.push_back(std::move(cg));
    }

    // 2 Live Articulated Rubber Concertina Bellows Connecting Car 0-1 and Car 1-2!
    fs::MaterialParams belp{};
    belp.color = fs::Color(0x1f242bu);
    belp.shininess = 18.0;
    auto bel_mat = fs::phong(belp);
    for (int bi = 0; bi < 2; ++bi) {
      auto bel = fs::make<fs::Mesh>(fs::boxGeometry(1.15, 2.38, 2.36), bel_mat);
      bel->castShadow = true;
      out.scene->add(bel);
      out.bellows_meshes.push_back(std::move(bel));
    }
  }

  // 7. 140 Angular 3D Granite Ballast Stones + 80 Tumbling Glass Shards + 3 GPU Volumetric Clouds (fs::Points)!
  {
    fs::MaterialParams stp{};
    stp.color = fs::Color(0x6b645cu);
    stp.map = ballast_tex;
    stp.shininess = 10.0;
    auto st_mat = fs::phong(stp);
    auto st_geo = fs::boxGeometry(1.0, 0.72, 0.85);
    for (int i = 0; i < 140; ++i) {
      auto sm = fs::make<fs::Mesh>(st_geo, st_mat);
      sm->visible = false;
      sm->castShadow = true;
      out.scene->add(sm);
      out.ballast_meshes.push_back(std::move(sm));
    }

    fs::MaterialParams gsp{};
    gsp.color = fs::Color(0xdbeafeu);
    gsp.emissive = fs::Color(0x38bdf8u);
    gsp.emissiveIntensity = 0.25;
    gsp.transparent = true;
    gsp.opacity = 0.86;
    gsp.shininess = 148.0;
    auto gl_mat = fs::phong(gsp);
    auto gl_geo = fs::boxGeometry(1.0, 0.85, 0.14);
    for (int i = 0; i < 80; ++i) {
      auto gm = fs::make<fs::Mesh>(gl_geo, gl_mat);
      gm->visible = false;
      out.scene->add(gm);
      out.glass_meshes.push_back(std::move(gm));
    }

    out.grind_spark_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(26.0, true, "rail101_grind_sparks"));
    out.grind_spark_cloud->visible = false;
    out.scene->add(out.grind_spark_cloud);

    out.arc_spark_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(40.0, true, "rail101_electric_arc_sparks"));
    out.arc_spark_cloud->visible = false;
    out.scene->add(out.arc_spark_cloud);

    out.ballast_dust_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(98.0, false, "rail101_ballast_dust"));
    out.ballast_dust_cloud->visible = false;
    out.scene->add(out.ballast_dust_cloud);
  }

  syncRailDerailment3DPEScene(out, sim);
  return out;
}

void syncRailDerailment3DPEScene(RailDerailmentPeScene& pe_scene, const RailDerailment3DSolver& sim) {
  const auto& s = sim.summary();
  const auto& cars = sim.cars();

  // 1. Sync Live Deformable S54 Vignoles Rail Pair & 64 Dynamic B70 Concrete Sleepers!
  if (pe_scene.rail_mesh && pe_scene.rail_mesh->geometry) {
    const auto rm = sim.buildRailPairMesh();
    pe_scene.rail_mesh->geometry->setAttribute("position", fs::attr(rm.positions, 3));
    pe_scene.rail_mesh->geometry->setAttribute("color", fs::attr(rm.colors, 3));
    pe_scene.rail_mesh->geometry->setIndex(rm.indices);
    pe_scene.rail_mesh->geometry->computeVertexNormals();
  }
  const auto& sls = sim.sleepers();
  for (std::size_t i = 0; i < sls.size() && i < pe_scene.sleeper_meshes.size(); ++i) {
    auto& sm = pe_scene.sleeper_meshes[i];
    if (!sm) continue;
    sm->position.set(sls[i].x, sls[i].y, sls[i].z);
    sm->rotation.set(sls[i].pitch, sls[i].yaw, sls[i].roll);
  }

  // 2. Sync 3-Car Articulated Consist + Live Twisting Bellows + Live PE 0.3.0 LaminatedPVB Windshield!
  for (std::size_t ci = 0; ci < cars.size() && ci < pe_scene.car_groups.size(); ++ci) {
    auto& cg = pe_scene.car_groups[ci];
    if (!cg) continue;
    // Slight rail-edge overturning lift so tilted bogies clear the ballast cleanly
    const double lift_y = 0.65 * std::sin(std::abs(cars[ci].roll_rad));
    cg->position.set(cars[ci].x, cars[ci].y + lift_y, cars[ci].z);
    cg->rotation.set(cars[ci].roll_rad, cars[ci].yaw_rad, cars[ci].pitch_rad);
    if (ci < pe_scene.car_side_windows.size() && pe_scene.car_side_windows[ci]) {
      pe_scene.car_side_windows[ci]->visible = !cars[ci].side_glass_shattered;
    }
  }
  for (std::size_t bi = 0; bi < pe_scene.bellows_meshes.size() && bi + 1 < cars.size(); ++bi) {
    auto& bm = pe_scene.bellows_meshes[bi];
    if (!bm) continue;
    if (cars[bi].coupler_broken_aft) {
      bm->visible = false;
      continue;
    }
    bm->visible = true;
    const auto& f = cars[bi];
    const auto& r = cars[bi + 1];
    const double fx = f.x - std::cos(f.yaw_rad) * 5.2;
    const double fz = f.z + std::sin(f.yaw_rad) * 5.2;
    const double rx = r.x + std::cos(r.yaw_rad) * 5.2;
    const double rz = r.z - std::sin(r.yaw_rad) * 5.2;
    const double gap = std::clamp(std::hypot(fx - rx, fz - rz), 0.75, 2.8);
    const double mid_y = 0.5 * (f.y + r.y) + 0.5 * (0.65 * std::sin(std::abs(f.roll_rad)) + 0.65 * std::sin(std::abs(r.roll_rad))) + 2.08;
    bm->position.set(0.5 * (fx + rx), mid_y, 0.5 * (fz + rz));
    bm->rotation.set(0.5 * (f.roll_rad + r.roll_rad), std::atan2(-(fz - rz), fx - rx), 0.0);
    bm->scale.set(gap / 1.05, 1.0, 1.0);
  }

  // Trigger & upload live PE 0.3.0 LaminatedPVB RGBA8 spiderweb + 3D inward membrane bow on Lead Car 0!
  if (!cars.empty() && pe_scene.lead_ws_mesh && pe_scene.lead_ws_tex) {
    if (s.sim_time_s < 0.04 && pe_scene.lead_ws_struck) {
      pe_scene.lead_ws_struck = false;
      pe::physics::GlassPaneConfig spec{};
      spec.regime = pe::physics::GlassRegime::LaminatedPVB;
      spec.width_m = 2.34; spec.height_m = 1.24; spec.thickness_mm = 6.2;
      spec.tex_width = 512; spec.tex_height = 256;
      pe_scene.lead_ws_fracture.configure(spec);
      if (pe_scene.lead_ws_tex->data) {
        auto& dst = *pe_scene.lead_ws_tex->data;
        for (std::size_t k = 0; k < dst.size(); k += 4u) {
          dst[k + 0u] = 28u; dst[k + 1u] = 56u; dst[k + 2u] = 92u; dst[k + 3u] = 198u;
        }
        pe_scene.lead_ws_tex->needsUpdate();
      }
    }
    if (cars[0].windshield_cracked && !pe_scene.lead_ws_struck) {
      pe_scene.lead_ws_struck = true;
      std::vector<pe::physics::GlassAudioEvent> aud;
      pe_scene.lead_ws_fracture.strikeUv(0.62, 0.52, 420.0, 0.09, cars[0].vx, 0.0, cars[0].vz, &aud, 0);
      pe_scene.lead_ws_fracture.strikeUv(0.36, 0.44, 240.0, 0.07, cars[0].vx, 0.0, cars[0].vz, &aud, 0);
      if (pe_scene.lead_ws_tex->data) {
        const auto& src = pe_scene.lead_ws_fracture.rgba8Texture();
        auto& dst = *pe_scene.lead_ws_tex->data;
        if (dst.size() == src.size()) {
          for (std::size_t i = 0; i < src.size(); i += 4u) {
            const std::uint8_t cr = src[i + 0u];
            const std::uint8_t hole_a = src[i + 3u];
            if (hole_a < 110u) {
              dst[i + 0u] = 20u; dst[i + 1u] = 28u; dst[i + 2u] = 38u; dst[i + 3u] = 230u;
            } else if (cr > 22u) {
              dst[i + 0u] = 238u; dst[i + 1u] = 248u; dst[i + 2u] = 255u;
              dst[i + 3u] = static_cast<std::uint8_t>(std::min(255, 185 + static_cast<int>(cr)));
            } else {
              dst[i + 0u] = 28u; dst[i + 1u] = 56u; dst[i + 2u] = 92u; dst[i + 3u] = 200u;
            }
          }
          pe_scene.lead_ws_tex->needsUpdate();
        }
      }
      // Apply 3D inward PVB membrane bow via PE 0.3.0 `displacePoint(u, v)`!
      if (pe_scene.lead_ws_mesh->geometry) {
        constexpr int kNu = 14, kNv = 8;
        std::vector<float> pos;
        pos.reserve(static_cast<std::size_t>((kNu + 1) * (kNv + 1)) * 3u);
        for (int j = 0; j <= kNv; ++j) {
          const double v = static_cast<double>(j) / static_cast<double>(kNv);
          for (int i = 0; i <= kNu; ++i) {
            const double u = static_cast<double>(i) / static_cast<double>(kNu);
            const double lz = (u - 0.5) * 2.32;
            const double ly = (v - 0.5) * 1.22;
            const double bow = pe_scene.lead_ws_fracture.displacePoint(u, v);
            const double lx = 0.08 * (1.0 - 4.0 * (u - 0.5) * (u - 0.5)) - bow;
            pos.push_back(static_cast<float>(lx));
            pos.push_back(static_cast<float>(ly));
            pos.push_back(static_cast<float>(lz));
          }
        }
        pe_scene.lead_ws_mesh->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
        pe_scene.lead_ws_mesh->geometry->computeVertexNormals();
      }
    }
  }

  // 3. Sync Catenary Portal Masts, Live Whipping Overhead Contact Wire, 18,000 K Arc Flash, Canopy & DB Signal!
  const auto& masts = sim.masts();
  for (std::size_t i = 0; i < masts.size() && i < pe_scene.mast_groups.size(); ++i) {
    if (pe_scene.mast_groups[i]) {
      pe_scene.mast_groups[i]->rotation.set(masts[i].bend_z_rad, 0.0, -masts[i].bend_x_rad);
    }
  }
  if (pe_scene.wire_mesh && pe_scene.wire_mesh->geometry) {
    updateCatenaryWireMesh(*pe_scene.wire_mesh->geometry, sim.wireNodes());
  }
  const bool show_arc = (s.arc_flash_intensity > 0.08);
  if (pe_scene.arc_bolt_mesh && pe_scene.arc_bolt_mesh->geometry) {
    pe_scene.arc_bolt_mesh->visible = show_arc;
    if (show_arc) {
      const double tx = cars.empty() ? s.arc_x : cars[0].x;
      const double ty = cars.empty() ? 3.45 : (cars[0].y + 3.45);
      const double tz = cars.empty() ? s.arc_z : cars[0].z;
      updateElectricArcBoltsMesh(*pe_scene.arc_bolt_mesh->geometry,
                                 s.arc_x, s.arc_y, s.arc_z,
                                 tx, ty, tz, s.sim_time_s, s.arc_flash_intensity);
    }
  }
  if (pe_scene.canopy_group) {
    pe_scene.canopy_group->rotation.x = sim.canopy().bend_rad;
  }
  if (pe_scene.canopy_glass_group) {
    pe_scene.canopy_glass_group->visible = !sim.canopy().glass_shattered;
  }
  if (pe_scene.signal_green_mesh && pe_scene.signal_red_mesh) {
    pe_scene.signal_green_mesh->visible = !s.derailed;
    pe_scene.signal_red_mesh->visible = s.derailed;
  }

  // 4. Sync 140 Angular Ballast Stones, 80 Glass Shards & 3 Volumetric GPU Spark/Dust Clouds!
  const auto& pts = sim.particles();
  std::size_t bi = 0, gi = 0;
  std::vector<float> gp, gc, ap, ac, dp, dc;
  for (const auto& p : pts) {
    if (!p.active) continue;
    const float life = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.1, p.max_age_s), 0.1, 1.0));
    if (p.kind == 0) {
      if (bi < pe_scene.ballast_meshes.size()) {
        auto& bm = pe_scene.ballast_meshes[bi++];
        bm->visible = true;
        bm->position.set(p.x, p.y, p.z);
        bm->rotation.set(p.rx, p.ry, p.rz);
        bm->scale.set(p.scale, p.scale * 0.82, p.scale * 0.94);
      }
    } else if (p.kind == 4) {
      if (gi < pe_scene.glass_meshes.size()) {
        auto& gm = pe_scene.glass_meshes[gi++];
        gm->visible = true;
        gm->position.set(p.x, p.y, p.z);
        gm->rotation.set(p.rx, p.ry, p.rz);
        gm->scale.set(p.scale, p.scale, p.scale);
      }
    } else if (p.kind == 1) {
      gp.push_back(static_cast<float>(p.x));
      gp.push_back(static_cast<float>(p.y));
      gp.push_back(static_cast<float>(p.z));
      gc.push_back(1.00f * life);
      gc.push_back(0.68f * life);
      gc.push_back(0.18f * life);
    } else if (p.kind == 2) {
      ap.push_back(static_cast<float>(p.x));
      ap.push_back(static_cast<float>(p.y));
      ap.push_back(static_cast<float>(p.z));
      ac.push_back(0.68f * life);
      ac.push_back(0.92f * life);
      ac.push_back(1.00f * life);
    } else if (p.kind == 3) {
      dp.push_back(static_cast<float>(p.x));
      dp.push_back(static_cast<float>(p.y));
      dp.push_back(static_cast<float>(p.z));
      dc.push_back(0.62f * life);
      dc.push_back(0.58f * life);
      dc.push_back(0.52f * life);
    }
  }
  for (; bi < pe_scene.ballast_meshes.size(); ++bi) pe_scene.ballast_meshes[bi]->visible = false;
  for (; gi < pe_scene.glass_meshes.size(); ++gi) pe_scene.glass_meshes[gi]->visible = false;

  auto syncPt = [](const std::shared_ptr<fs::Points>& cloud,
                   std::vector<float>& pos, std::vector<float>& col) {
    if (!cloud || !cloud->geometry) return;
    if (!pos.empty()) {
      cloud->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
      cloud->geometry->setAttribute("color", fs::attr(std::move(col), 3));
      cloud->geometry->computeBoundingSphere();
      cloud->visible = true;
    } else {
      cloud->visible = false;
    }
  };
  syncPt(pe_scene.grind_spark_cloud, gp, gc);
  syncPt(pe_scene.arc_spark_cloud, ap, ac);
  syncPt(pe_scene.ballast_dust_cloud, dp, dc);

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 102 (Tab #58): 3D Ballistic Armor Regime Tester --
// Ricochet Gouge / Rear Plastic Bulge + Spall / Direct Penetration Through-Bore!
// ============================================================================

void setArmorRegimeTesterCameraView(ArmorRegimeTesterPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 4);
}

ArmorRegimeTesterPeScene buildArmorRegimeTester3DPEScene(const ArmorRegimeTester3DSolver& sim) {
  ArmorRegimeTesterPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_armor_regime_tester_102";
  out.scene->background = fs::Color(0x162030u);
  setupStudioLightingRig(*out.scene, 0.2, 1.8, 0.0, 12.0, false);

  // Balanced raking metallurgical studio lights (no whiteout blowout on cutaway section or forged lips!)
  {
    auto rake_front = fs::directionalLight(fs::Color(0xfff0d8u), 0.62);
    rake_front->position.set(-5.2, 4.4, 2.8);
    out.scene->add(rake_front);
    auto rake_rear = fs::directionalLight(fs::Color(0xc8e0ffu), 0.58);
    rake_rear->position.set(+5.0, 3.6, 2.6);
    out.scene->add(rake_rear);
  }

  out.camera = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.04, 160.0);
  out.camera->position.set(-2.4, 2.35, 4.4);
  out.camera->lookAt(0.25, 1.55, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  auto metal_tex = proceduralBrushedMetalTexture();
  auto conc_tex = proceduralConcreteMasonryTexture();

  // 1. Proving-Ground Ballistic Test Range Floor, Distance Markers, Optical Chronographs & Bullet-Trap Backstop!
  {
    fs::MaterialParams flp{};
    flp.color = fs::Color(0x3a414au);
    flp.map = conc_tex;
    flp.shininess = 18.0;
    auto floor = fs::make<fs::Mesh>(fs::boxGeometry(18.0, 0.20, 12.0), fs::phong(flp));
    floor->position.set(0.5, -0.10, 0.0);
    floor->receiveShadow = true;
    out.scene->add(floor);

    // High-contrast yellow safety boundary strips flanking the firing lane
    fs::MaterialParams ylp{};
    ylp.color = fs::Color(0xeab308u);
    ylp.shininess = 24.0;
    auto yel_mat = fs::phong(ylp);
    for (double sz : {-1.35, +1.35}) {
      auto stripe = fs::make<fs::Mesh>(fs::boxGeometry(11.0, 0.015, 0.10), yel_mat);
      stripe->position.set(0.5, 0.008, sz);
      out.scene->add(stripe);
    }

    // Indoor ballistic test bay backdrop wall (z = -4.6 m, out of all camera orbits) with calibrated range elevation stripes!
    {
      fs::MaterialParams bwp{};
      bwp.color = fs::Color(0x283241u);
      bwp.map = conc_tex;
      bwp.shininess = 12.0;
      auto back_wall = fs::make<fs::Mesh>(fs::boxGeometry(18.0, 6.4, 0.24), fs::phong(bwp));
      back_wall->position.set(0.5, 3.1, -4.65);
      back_wall->receiveShadow = true;
      out.scene->add(back_wall);
      fs::MaterialParams rlp{};
      rlp.color = fs::Color(0x64748bu);
      rlp.shininess = 18.0;
      auto rule_mat = fs::phong(rlp);
      for (double hy : {0.85, 1.65, 2.45}) {
        auto hline = fs::make<fs::Mesh>(fs::boxGeometry(10.0, 0.018, 0.02), rule_mat);
        hline->position.set(0.5, hy, -4.51);
        out.scene->add(hline);
      }
      for (double vx : {-2.0, -1.0, 0.0, 1.0, 2.0, 3.0}) {
        auto vline = fs::make<fs::Mesh>(fs::boxGeometry(0.018, 3.2, 0.02), rule_mat);
        vline->position.set(vx, 1.6, -4.51);
        out.scene->add(vline);
      }
    }

    // Calibrated steel A-frame trunnion pedestal bolted to concrete floor at x = 0
    // (Front +Z A-frame is grouped so Cutaway Section mode hides it cleanly for an unobstructed z = 0 macro slice!)
    fs::MaterialParams stp{};
    stp.color = fs::Color(0x2d3540u);
    stp.map = metal_tex;
    stp.shininess = 56.0;
    auto frame_mat = fs::phong(stp);
    out.front_trunnion_group = fs::make<fs::Group>();
    out.scene->add(out.front_trunnion_group);
    for (double tz : {-0.96, +0.96}) {
      auto addPart = [&](const std::shared_ptr<fs::Mesh>& m) {
        if (tz > 0.0) {
          out.front_trunnion_group->add(m);
        } else {
          out.scene->add(m);
        }
      };
      auto plinth = fs::make<fs::Mesh>(fs::boxGeometry(1.15, 0.22, 0.36), frame_mat);
      plinth->position.set(0.0, 0.11, tz);
      plinth->castShadow = true;
      addPart(plinth);
      auto leg_f = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 1.65, 0.16), frame_mat);
      leg_f->position.set(-0.28, 0.92, tz);
      leg_f->rotation.z = -0.19;
      leg_f->castShadow = true;
      addPart(leg_f);
      auto leg_r = fs::make<fs::Mesh>(fs::boxGeometry(0.14, 1.65, 0.16), frame_mat);
      leg_r->position.set(+0.28, 0.92, tz);
      leg_r->rotation.z = +0.19;
      leg_r->castShadow = true;
      addPart(leg_r);
      auto hub = fs::make<fs::Mesh>(fs::cylinderGeometry(0.15, 0.15, 0.22, 16), yel_mat);
      hub->position.set(0.0, ArmorRegimeTester3DSolver::kPlateCenterY, tz);
      hub->rotation.x = 1.570796;
      addPart(hub);
    }

    // 2 Optical High-Speed Chronograph Velocity Sky-Screens (open frame + crisp thin laser curtains — unobstructed rear inspection!)
    fs::MaterialParams chrp{};
    chrp.color = fs::Color(0x475569u);
    chrp.shininess = 62.0;
    auto chr_mat = fs::phong(chrp);
    fs::MaterialParams lsrp{};
    lsrp.color = fs::Color(0x22d3eeu);
    lsrp.emissive = fs::Color(0x06b6d4u);
    lsrp.emissiveIntensity = 1.2;
    lsrp.transparent = true;
    lsrp.opacity = 0.08;
    lsrp.depthWrite = false;
    auto lsr_mat = fs::phong(lsrp);
    fs::MaterialParams llinep{};
    llinep.color = fs::Color(0x38bdf8u);
    llinep.emissive = fs::Color(0x22d3eeu);
    llinep.emissiveIntensity = 1.4;
    auto lline_mat = fs::phong(llinep);
    for (double cx : {-2.25, +1.65}) {
      for (double cz : {-0.92, +0.92}) {
        auto rod = fs::make<fs::Mesh>(fs::boxGeometry(0.05, 2.35, 0.05), chr_mat);
        rod->position.set(cx, 1.175, cz);
        out.scene->add(rod);
      }
      auto bar = fs::make<fs::Mesh>(fs::boxGeometry(0.08, 0.08, 1.92), chr_mat);
      bar->position.set(cx, 2.38, 0.0);
      out.scene->add(bar);
      auto gate = fs::make<fs::Mesh>(fs::boxGeometry(0.008, 1.55, 1.76), lsr_mat);
      gate->position.set(cx, 1.58, 0.0);
      out.scene->add(gate);
      for (double ly : {1.15, 1.65, 2.15}) {
        auto beam = fs::make<fs::Mesh>(fs::boxGeometry(0.012, 0.012, 1.78), lline_mat);
        beam->position.set(cx, ly, 0.0);
        out.scene->add(beam);
      }
    }

    // Incoming Cyan Laser Bore-Sight Trajectory Line (dynamically terminates strictly at exact front-face entry point!)
    fs::MaterialParams bmp{};
    bmp.color = fs::Color(0x38bdf8u);
    bmp.emissive = fs::Color(0x38bdf8u);
    bmp.emissiveIntensity = 1.2;
    bmp.transparent = true;
    bmp.opacity = 0.55;
    out.in_beam_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.011, 0.011, 1.0, 8), fs::phong(bmp));
    out.in_beam_mesh->position.set(-1.85, ArmorRegimeTester3DSolver::kPlateCenterY, 0.0);
    out.in_beam_mesh->rotation.z = -1.5707963267948966;
    out.scene->add(out.in_beam_mesh);

    // Live Predicted Exit / Ricochet Trajectory Vector Beam (dynamically anchored to exact rear bore exit / ricochet prow!)
    fs::MaterialParams ebmp{};
    ebmp.color = fs::Color(0xf97316u);
    ebmp.emissive = fs::Color(0xf97316u);
    ebmp.emissiveIntensity = 1.3;
    ebmp.transparent = true;
    ebmp.opacity = 0.52;
    out.exit_beam_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.011, 0.011, 1.0, 8), fs::phong(ebmp));
    out.exit_beam_mesh->position.set(1.3, ArmorRegimeTester3DSolver::kPlateCenterY, 0.0);
    out.exit_beam_mesh->rotation.z = -1.5707963267948966;
    out.scene->add(out.exit_beam_mesh);

    // Heavy Armored Bullet-Catcher Sand/Steel Backstop Box at x = +4.4 m
    auto trap = fs::make<fs::Mesh>(fs::boxGeometry(1.4, 3.2, 3.6), frame_mat);
    trap->position.set(4.5, 1.6, 0.0);
    trap->receiveShadow = true;
    out.scene->add(trap);
  }

  // 2. 3 Calibrated Al-2024 Witness Plates Behind Armor (x = +2.2, +2.8, +3.4 m — wide clear bay behind plate!)
  {
    fs::MaterialParams alp{};
    alp.color = fs::Color(0xb8c4d0u);
    alp.map = metal_tex;
    alp.shininess = 88.0;
    alp.transparent = true;
    alp.opacity = 0.62;
    auto al_mat = fs::phong(alp);
    fs::MaterialParams fp{};
    fp.color = fs::Color(0x334155u);
    auto f_mat = fs::phong(fp);
    fs::MaterialParams hlp{};
    hlp.color = fs::Color(0x090d14u);
    hlp.emissive = fs::Color(0x7c2d12u);
    hlp.emissiveIntensity = 0.35;
    auto hole_mat = fs::phong(hlp);

    const double wx[3] = {2.2, 2.8, 3.4};
    for (int wi = 0; wi < 3; ++wi) {
      auto sheet = fs::make<fs::Mesh>(fs::boxGeometry(0.014, 1.45, 1.45), al_mat);
      sheet->position.set(wx[wi], ArmorRegimeTester3DSolver::kPlateCenterY, 0.0);
      sheet->castShadow = true;
      out.scene->add(sheet);
      for (double fz : {-0.75, +0.75}) {
        auto post = fs::make<fs::Mesh>(fs::boxGeometry(0.05, 2.38, 0.05), f_mat);
        post->position.set(wx[wi], 1.19, fz);
        out.scene->add(post);
      }
      auto hole = fs::make<fs::Mesh>(fs::cylinderGeometry(0.09, 0.11, 0.026, 16), hole_mat);
      hole->position.set(wx[wi], ArmorRegimeTester3DSolver::kPlateCenterY, 0.0);
      hole->rotation.z = 1.570796;
      hole->visible = false;
      out.scene->add(hole);
      out.witness_hole_meshes.push_back(std::move(hole));
    }
  }

  // 3. Pivoting Sloped Armor Fixture + Live Deformable Dual-Face 32x32 Solid Armor Plate Mesh!
  {
    out.plate_pivot_group = fs::make<fs::Group>();
    out.plate_pivot_group->position.set(ArmorRegimeTester3DSolver::kPlateCenterX,
                                        ArmorRegimeTester3DSolver::kPlateCenterY, 0.0);
    out.scene->add(out.plate_pivot_group);

    auto p_geo = fs::make<fs::BufferGeometry>();
    const auto pm = sim.buildDeformedArmorPlateMesh();
    p_geo->setAttribute("position", fs::attr(pm.positions, 3));
    p_geo->setAttribute("normal", fs::attr(pm.normals, 3));
    p_geo->setAttribute("uv", fs::attr(pm.uvs, 2));
    p_geo->setAttribute("color", fs::attr(pm.colors, 3));
    p_geo->setIndex(pm.indices);
    p_geo->computeVertexNormals();
    fs::MaterialParams amp{};
    amp.color = fs::Color(0xffffffu);
    amp.specular = fs::Color(0x7c93abu);
    amp.vertexColors = true;
    amp.map = metal_tex;
    amp.shininess = 92.0;
    amp.side = fs::Side::Double;
    out.armor_plate_mesh = fs::make<fs::Mesh>(p_geo, fs::phong(amp));
    out.armor_plate_mesh->castShadow = true;
    out.armor_plate_mesh->receiveShadow = true;
    out.plate_pivot_group->add(out.armor_plate_mesh);

    // Top & bottom bolted heavy steel clamping jaws rotating together with the sloped armor plate
    fs::MaterialParams clp{};
    clp.color = fs::Color(0x1f2937u);
    clp.specular = fs::Color(0x64748bu);
    clp.map = metal_tex;
    clp.shininess = 62.0;
    auto clamp_mat = fs::phong(clp);
    for (double cy : {-0.86, +0.86}) {
      auto clamp = fs::make<fs::Mesh>(fs::boxGeometry(0.32, 0.14, 1.88), clamp_mat);
      clamp->position.set(0.0, cy, 0.0);
      clamp->castShadow = true;
      out.plate_pivot_group->add(clamp);
      out.clamp_meshes.push_back(std::move(clamp));
    }
  }

  // 4. Machined Ballistic Projectile (APFSDS Finned Tungsten Dart vs APCBC Capped Steel Shell!)
  {
    out.proj_group = fs::make<fs::Group>();
    const auto pk = sim.config().projectile;
    const bool is_rod = (pk == BallisticProjectileKind::ApfsdsTungsten ||
                         pk == BallisticProjectileKind::AutoCannon30mm);
    const double len = sim.summary().proj_len_m;
    const double rad = sim.summary().proj_rad_m;

    fs::MaterialParams body_p{};
    body_p.color = fs::Color(is_rod ? 0x64748bu : 0x334155u);
    body_p.map = metal_tex;
    body_p.shininess = 118.0;
    auto body_mat = fs::phong(body_p);

    fs::MaterialParams band_p{};
    band_p.color = fs::Color(is_rod ? 0xf59e0bu : 0xd97706u);  // Copper driving band / ballistic tip ring
    band_p.shininess = 128.0;
    auto band_mat = fs::phong(band_p);

    auto cyl = fs::make<fs::Mesh>(fs::cylinderGeometry(rad, rad, len * 0.72, 18), body_mat);
    cyl->rotation.z = -1.570796;
    cyl->castShadow = true;
    out.proj_group->add(cyl);

    auto nose = fs::make<fs::Mesh>(fs::coneGeometry(rad, len * 0.34, 18), is_rod ? body_mat : band_mat);
    nose->position.set(len * 0.52, 0.0, 0.0);
    nose->rotation.z = -1.570796;
    nose->castShadow = true;
    out.proj_group->add(nose);

    auto band = fs::make<fs::Mesh>(fs::cylinderGeometry(rad * 1.05, rad * 1.05, len * 0.08, 18), band_mat);
    band->position.set(-len * 0.24, 0.0, 0.0);
    band->rotation.z = -1.570796;
    out.proj_group->add(band);

    if (is_rod) {
      // 4 Stabilizing Aluminum Tail Fins on APFSDS / APDS penetrator dart!
      for (int fi = 0; fi < 4; ++fi) {
        auto fin = fs::make<fs::Mesh>(fs::boxGeometry(len * 0.22, rad * 2.8, 0.008), band_mat);
        fin->position.set(-len * 0.34, 0.0, 0.0);
        fin->rotation.x = static_cast<double>(fi) * 0.785398;
        out.proj_group->add(fin);
      }
    }
    // Glowing red-orange base tracer element
    fs::MaterialParams trp{};
    trp.color = fs::Color(0xfef08au);
    trp.emissive = fs::Color(0xf97316u);
    trp.emissiveIntensity = 1.6;
    auto tracer = fs::make<fs::Mesh>(fs::sphereGeometry(rad * 0.65, 10, 8), fs::phong(trp));
    tracer->position.set(-len * 0.40, 0.0, 0.0);
    out.proj_group->add(tracer);
    out.scene->add(out.proj_group);

    // Sheared Glowing Steel Armor Plug / Hopkinson Rear Spall Scab!
    fs::MaterialParams plgp{};
    plgp.color = fs::Color(0x9a3412u);
    plgp.emissive = fs::Color(0xf97316u);
    plgp.emissiveIntensity = 0.85;
    plgp.shininess = 68.0;
    out.plug_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(rad * 1.15, rad * 1.35, 0.08, 16), fs::phong(plgp));
    out.plug_mesh->rotation.z = 1.570796;
    out.plug_mesh->visible = false;
    out.scene->add(out.plug_mesh);

    // Transient High-Energy Impact Flash Burst (compact front-only microsecond flash so bore & petals stay unobstructed!)
    fs::MaterialParams flsh{};
    flsh.color = fs::Color(0xfef9c3u);
    flsh.emissive = fs::Color(0xfb923cu);
    flsh.emissiveIntensity = 1.4;
    flsh.transparent = true;
    flsh.opacity = 0.55;
    flsh.depthWrite = false;
    out.impact_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.11, 14, 10), fs::phong(flsh));
    out.impact_flash_mesh->visible = false;
    out.scene->add(out.impact_flash_mesh);
  }

  // 5. 64 Tumbling Hot Spall Chunks + Feathered GPU Volumetric Spark & Smoke Plume Clouds!
  {
    fs::MaterialParams chp{};
    chp.color = fs::Color(0x64748bu);
    chp.emissive = fs::Color(0xea580cu);
    chp.emissiveIntensity = 0.48;
    chp.shininess = 88.0;
    auto ch_mat = fs::phong(chp);
    auto ch_geo = fs::boxGeometry(1.0, 0.55, 0.82);
    for (int i = 0; i < 64; ++i) {
      auto cm = fs::make<fs::Mesh>(ch_geo, ch_mat);
      cm->visible = false;
      cm->castShadow = true;
      out.scene->add(cm);
      out.chunk_meshes.push_back(std::move(cm));
    }
    out.spark_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(10.5, true, "armor102_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);

    out.smoke_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(48.0, false, "armor102_smoke"));
    out.smoke_cloud->visible = false;
    out.scene->add(out.smoke_cloud);
  }

  syncArmorRegimeTester3DPEScene(out, sim);
  return out;
}

void syncArmorRegimeTester3DPEScene(ArmorRegimeTesterPeScene& pe_scene, const ArmorRegimeTester3DSolver& sim) {
  const auto& s = sim.summary();
  const auto& ev = sim.evaluation();
  const double th_rad = s.obliquity_deg * (3.14159265358979323846 / 180.0);

  // 1. Tilt Sloped Armor Fixture to Exact Obliquity Angle & Sync High-Res Polar-Square Solid Armor Mesh!
  // Negative Z-rotation leans top edge (+Y) toward +X so incoming +X rounds ricochet cleanly UPWARD (+Y)!
  const bool is_cut = sim.config().cutaway_section;
  if (pe_scene.plate_pivot_group) {
    pe_scene.plate_pivot_group->rotation.z = -th_rad;
  }
  if (pe_scene.front_trunnion_group) {
    pe_scene.front_trunnion_group->visible = !is_cut;
  }
  for (auto& clamp : pe_scene.clamp_meshes) {
    if (!clamp) continue;
    clamp->scale.set(1.0, 1.0, is_cut ? 0.5 : 1.0);
    clamp->position.z = is_cut ? -0.47 : 0.0;
  }
  if (pe_scene.armor_plate_mesh && pe_scene.armor_plate_mesh->geometry) {
    const auto pm = sim.buildDeformedArmorPlateMesh();
    // Upload ALL attributes (position, normal, uv, color, index) because vertex count changes dynamically
    // when through-bore tunnel + 6 separate torn petals spawn or when half-plate cutaway mode toggles!
    pe_scene.armor_plate_mesh->geometry->setAttribute("position", fs::attr(pm.positions, 3));
    pe_scene.armor_plate_mesh->geometry->setAttribute("normal", fs::attr(pm.normals, 3));
    pe_scene.armor_plate_mesh->geometry->setAttribute("uv", fs::attr(pm.uvs, 2));
    pe_scene.armor_plate_mesh->geometry->setAttribute("color", fs::attr(pm.colors, 3));
    pe_scene.armor_plate_mesh->geometry->setIndex(pm.indices);
    pe_scene.armor_plate_mesh->geometry->computeVertexNormals();
    pe_scene.armor_plate_mesh->geometry->computeBoundingSphere();
  }

  // 2. Sync Projectile, Sheared Armor Plug, Predicted Exit Vector Beam & Witness Plate Holes!
  if (pe_scene.proj_group) {
    pe_scene.proj_group->visible = s.proj_visible;
    pe_scene.proj_group->position.set(s.proj_x, s.proj_y, s.proj_z);
    pe_scene.proj_group->rotation.set(0.0, s.proj_yaw_rad, s.proj_pitch_rad);
  }
  if (pe_scene.plug_mesh) {
    pe_scene.plug_mesh->visible = s.plug_active;
    if (s.plug_active) {
      pe_scene.plug_mesh->position.set(s.plug_x, s.plug_y, s.plug_z);
      pe_scene.plug_mesh->rotation.set(s.plug_rx, s.plug_ry, s.plug_rz + 1.570796);
    }
  }
  const auto g = sim.ballisticGeometry();
  // Anchor incoming laser strictly from muzzle (-3.65 m) to exact sloped front-face entry point (x_entry_world, y_entry_world)!
  if (pe_scene.in_beam_mesh) {
    const double x0 = -3.65;
    const double len = std::max(0.25, g.x_entry_world - x0);
    pe_scene.in_beam_mesh->position.set(x0 + 0.5 * len, g.y_entry_world, 0.0);
    pe_scene.in_beam_mesh->rotation.z = -1.5707963267948966;
    pe_scene.in_beam_mesh->scale.set(1.0, len, 1.0);
  }
  if (pe_scene.exit_beam_mesh) {
    if (ev.regime == ArmorImpactRegime::Ricochet) {
      // Anchor deflected ricochet beam strictly at front-face gouge prow liftoff point!
      const double exit_rad = g.ric_exit_rad;
      const double len = 2.6;
      pe_scene.exit_beam_mesh->visible = true;
      pe_scene.exit_beam_mesh->position.set(g.x_ric_liftoff_world + 0.5 * len * std::cos(exit_rad),
                                            g.y_ric_liftoff_world + 0.5 * len * std::sin(exit_rad), 0.0);
      pe_scene.exit_beam_mesh->rotation.z = exit_rad - 1.5707963267948966;
      pe_scene.exit_beam_mesh->scale.set(1.0, len, 1.0);
      if (pe_scene.exit_beam_mesh->material) {
        pe_scene.exit_beam_mesh->material->color = fs::Color(0x38bdf8u);
        pe_scene.exit_beam_mesh->material->emissive = fs::Color(0x0ea5e9u);
      }
    } else if (ev.regime == ArmorImpactRegime::OvermatchTear) {
      const double defl = ev.ricochet_exit_deg * (3.1415926535 / 180.0);
      const double len = 2.8;
      pe_scene.exit_beam_mesh->visible = true;
      pe_scene.exit_beam_mesh->position.set(g.x_exit_world + 0.5 * len * std::cos(defl),
                                            g.y_exit_world + 0.5 * len * std::sin(defl), 0.0);
      pe_scene.exit_beam_mesh->rotation.z = defl - 1.5707963267948966;
      pe_scene.exit_beam_mesh->scale.set(1.0, len, 1.0);
      if (pe_scene.exit_beam_mesh->material) {
        pe_scene.exit_beam_mesh->material->color = fs::Color(0x10b981u);
        pe_scene.exit_beam_mesh->material->emissive = fs::Color(0x059669u);
      }
    } else if (ev.regime == ArmorImpactRegime::DirectPenetration) {
      // Anchor exit trajectory strictly at exact rear-face bore exit (x_exit_world, y_exit_world)!
      const double len = 3.2;
      pe_scene.exit_beam_mesh->visible = true;
      pe_scene.exit_beam_mesh->position.set(g.x_exit_world + 0.5 * len, g.y_exit_world, 0.0);
      pe_scene.exit_beam_mesh->rotation.z = -1.5707963267948966;
      pe_scene.exit_beam_mesh->scale.set(1.0, len, 1.0);
      if (pe_scene.exit_beam_mesh->material) {
        pe_scene.exit_beam_mesh->material->color = fs::Color(0xef4444u);
        pe_scene.exit_beam_mesh->material->emissive = fs::Color(0xdc2626u);
      }
    } else {
      pe_scene.exit_beam_mesh->visible = false;  // Stopped inside armor (Bulge / Dent / Shatter Gap)!
    }
  }
  for (std::size_t wi = 0; wi < pe_scene.witness_hole_meshes.size(); ++wi) {
    if (pe_scene.witness_hole_meshes[wi]) {
      pe_scene.witness_hole_meshes[wi]->visible = (static_cast<int>(wi) < s.witness_plates_pierced);
    }
  }
  if (pe_scene.impact_flash_mesh) {
    const bool show_f = (s.flash_intensity > 0.25);
    pe_scene.impact_flash_mesh->visible = show_f;
    if (show_f) {
      const double sc = std::clamp(0.45 + 0.65 * s.flash_intensity, 0.35, 1.35);
      pe_scene.impact_flash_mesh->position.set(g.x_entry_world - 0.06, g.y_entry_world, 0.0);
      pe_scene.impact_flash_mesh->scale.set(sc, sc, sc);
      if (pe_scene.impact_flash_mesh->material) {
        pe_scene.impact_flash_mesh->material->opacity = std::clamp(0.38 * s.flash_intensity, 0.05, 0.62);
      }
    }
  }

  // 3. Sync 64 Hot Metal Spall Chunks + Additive Spark Cloud + Feathered Smoke Plume!
  const auto& pts = sim.particles();
  std::size_t ci = 0;
  std::vector<float> sp, sc, smp, smc;
  for (const auto& p : pts) {
    if (!p.active) continue;
    const float life = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.1, p.max_age_s), 0.1, 1.0));
    if (p.kind == 1) {
      if (ci < pe_scene.chunk_meshes.size()) {
        auto& cm = pe_scene.chunk_meshes[ci++];
        cm->visible = true;
        cm->position.set(p.x, p.y, p.z);
        cm->rotation.set(p.rx, p.ry, p.rz);
        cm->scale.set(p.scale, p.scale, p.scale);
      }
    } else if (p.kind == 2) {
      smp.push_back(static_cast<float>(p.x));
      smp.push_back(static_cast<float>(p.y));
      smp.push_back(static_cast<float>(p.z));
      smc.push_back(0.48f * life);
      smc.push_back(0.50f * life);
      smc.push_back(0.54f * life);
    } else {
      sp.push_back(static_cast<float>(p.x));
      sp.push_back(static_cast<float>(p.y));
      sp.push_back(static_cast<float>(p.z));
      sc.push_back(1.00f * life);
      sc.push_back((p.kind == 3 ? 0.85f : 0.52f) * life);
      sc.push_back((p.kind == 3 ? 0.32f : 0.10f) * life);
    }
  }
  for (; ci < pe_scene.chunk_meshes.size(); ++ci) pe_scene.chunk_meshes[ci]->visible = false;

  auto syncPt = [](const std::shared_ptr<fs::Points>& cloud,
                   std::vector<float>& pos, std::vector<float>& col) {
    if (!cloud || !cloud->geometry) return;
    if (!pos.empty()) {
      cloud->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
      cloud->geometry->setAttribute("color", fs::attr(std::move(col), 3));
      cloud->geometry->computeBoundingSphere();
      cloud->visible = true;
    } else {
      cloud->visible = false;
    }
  };
  syncPt(pe_scene.spark_cloud, sp, sc);
  syncPt(pe_scene.smoke_cloud, smp, smc);

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

// ============================================================================
// Scene 103 (Tab #59): 3D Shaped-Charge (HEAT) / EFP Liner Collapse,
// Physical ERA Flyer-Plate Slicing & Multi-Layer Composite Armor!
// ============================================================================

void setShapedChargeEraCameraView(ShapedChargeEraPeScene& pe_scene, int view_idx) {
  pe_scene.view_mode = std::clamp(view_idx, 0, 4);
}

ShapedChargeEraPeScene buildShapedChargeEra3DPEScene(const ShapedChargeEra3DSolver& sim) {
  ShapedChargeEraPeScene out{};
  out.scene = fs::make<fs::Scene>();
  out.scene->name = "ms_shaped_charge_era_103";
  out.scene->background = fs::Color(0x141d2bu);
  setupStudioLightingRig(*out.scene, 0.25, 1.75, 0.0, 10.0, false);

  // Balanced raking metallurgical studio lights (highlights collapsing copper cone, ERA flyers & copper-lined cavity!)
  {
    auto rake_front = fs::directionalLight(fs::Color(0xfff0d8u), 0.62);
    rake_front->position.set(-4.8, 4.2, 2.8);
    out.scene->add(rake_front);
    auto rake_rear = fs::directionalLight(fs::Color(0xc8e0ffu), 0.56);
    rake_rear->position.set(+4.8, 3.6, 2.6);
    out.scene->add(rake_rear);
  }

  out.camera = fs::perspectiveCamera(40.0, 16.0 / 9.0, 0.03, 140.0);
  out.camera->position.set(-0.2, 2.1, 3.2);
  out.camera->lookAt(0.15, ShapedChargeEra3DSolver::kAxisY, 0.0);
  out.camera->updateProjectionMatrix();
  out.camera->updateMatrixWorld(true);

  auto metal_tex = proceduralBrushedMetalTexture();
  auto conc_tex = proceduralConcreteMasonryTexture();

  // 1. Proving-Ground Ballistic Bunker Floor, Calibrated Scale Wall & Steel Armor Pedestal
  {
    fs::MaterialParams flp{};
    flp.color = fs::Color(0x363e47u);
    flp.map = conc_tex;
    flp.shininess = 16.0;
    auto floor = fs::make<fs::Mesh>(fs::boxGeometry(16.0, 0.20, 10.0), fs::phong(flp));
    floor->position.set(0.4, -0.10, 0.0);
    floor->receiveShadow = true;
    out.scene->add(floor);

    fs::MaterialParams ylp{};
    ylp.color = fs::Color(0xeab308u);
    ylp.shininess = 24.0;
    auto yel_mat = fs::phong(ylp);
    for (double sz : {-1.15, +1.15}) {
      auto stripe = fs::make<fs::Mesh>(fs::boxGeometry(10.0, 0.014, 0.08), yel_mat);
      stripe->position.set(0.4, 0.007, sz);
      out.scene->add(stripe);
    }

    // Calibrated ballistic test bay back wall (z = -3.8 m) with 0.5 m grid lines
    fs::MaterialParams bwp{};
    bwp.color = fs::Color(0x242e3cu);
    bwp.map = conc_tex;
    bwp.shininess = 10.0;
    auto back_wall = fs::make<fs::Mesh>(fs::boxGeometry(16.0, 5.8, 0.22), fs::phong(bwp));
    back_wall->position.set(0.4, 2.8, -3.85);
    out.scene->add(back_wall);
    fs::MaterialParams rlp{};
    rlp.color = fs::Color(0x64748bu);
    auto rule_mat = fs::phong(rlp);
    for (double hy : {0.85, 1.65, 2.45}) {
      auto hline = fs::make<fs::Mesh>(fs::boxGeometry(9.0, 0.015, 0.02), rule_mat);
      hline->position.set(0.3, hy, -3.72);
      out.scene->add(hline);
    }
    for (double vx : {-1.5, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0}) {
      auto vline = fs::make<fs::Mesh>(fs::boxGeometry(0.015, 3.0, 0.02), rule_mat);
      vline->position.set(vx, 1.6, -3.72);
      out.scene->add(vline);
    }

    // Heavy armored target plinth beneath main armor + rear catcher wall
    fs::MaterialParams stp{};
    stp.color = fs::Color(0x28313du);
    stp.map = metal_tex;
    stp.shininess = 54.0;
    auto frame_mat = fs::phong(stp);
    out.front_trunnion_group = fs::make<fs::Group>();
    out.scene->add(out.front_trunnion_group);
    for (double tz : {-0.76, +0.76}) {
      auto addP = [&](const std::shared_ptr<fs::Mesh>& m) {
        if (tz > 0.0) out.front_trunnion_group->add(m);
        else out.scene->add(m);
      };
      auto post = fs::make<fs::Mesh>(fs::boxGeometry(0.36, 1.05, 0.22), frame_mat);
      post->position.set(0.76, 0.525, tz);
      post->castShadow = true;
      addP(post);
    }
    auto trap = fs::make<fs::Mesh>(fs::boxGeometry(1.0, 3.0, 3.0), frame_mat);
    trap->position.set(3.2, 1.5, 0.0);
    out.scene->add(trap);

    // Subtle calibration laser along horizontal jet axis (y = kAxisY, z = 0)
    fs::MaterialParams lp{};
    lp.color = fs::Color(0x38bdf8u);
    lp.emissive = fs::Color(0x0ea5e9u);
    lp.emissiveIntensity = 0.85;
    lp.transparent = true;
    lp.opacity = 0.30;
    out.axis_laser_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.005, 0.005, 4.2, 8), fs::phong(lp));
    out.axis_laser_mesh->position.set(0.55, ShapedChargeEra3DSolver::kAxisY, 0.0);
    out.axis_laser_mesh->rotation.z = -1.5707963267948966;
    out.scene->add(out.axis_laser_mesh);
  }

  // 2. Live Deforming 3D Warhead Casing + Octol Explosive + Collapsing Copper/Tantalum Liner!
  {
    auto w_geo = fs::make<fs::BufferGeometry>();
    const auto wm = sim.buildWarheadAndLinerMesh();
    w_geo->setAttribute("position", fs::attr(wm.positions, 3));
    w_geo->setAttribute("normal", fs::attr(wm.normals, 3));
    w_geo->setAttribute("uv", fs::attr(wm.uvs, 2));
    w_geo->setAttribute("color", fs::attr(wm.colors, 3));
    w_geo->setIndex(wm.indices);
    w_geo->computeVertexNormals();
    fs::MaterialParams wmp{};
    wmp.color = fs::Color(0xffffffu);
    wmp.specular = fs::Color(0xcbd5e1u);
    wmp.vertexColors = true;
    wmp.map = metal_tex;
    wmp.shininess = 104.0;
    wmp.side = fs::Side::Double;
    out.warhead_mesh = fs::make<fs::Mesh>(w_geo, fs::phong(wmp));
    out.warhead_mesh->castShadow = true;
    out.scene->add(out.warhead_mesh);

    // Optional Tandem Precursor 45 mm Nose Charge (visible for HeatTandemAtgm prior to precursor detonation!)
    out.precursor_group = fs::make<fs::Group>();
    fs::MaterialParams pcp{};
    pcp.color = fs::Color(0x334155u);
    pcp.map = metal_tex;
    pcp.shininess = 64.0;
    auto pc_mat = fs::phong(pcp);
    fs::MaterialParams cup{};
    cup.color = fs::Color(0xd97706u);
    cup.specular = fs::Color(0xfde68au);
    cup.shininess = 120.0;
    auto cu_mat = fs::phong(cup);
    auto rod = fs::make<fs::Mesh>(fs::cylinderGeometry(0.014, 0.014, 0.16, 12), pc_mat);
    rod->rotation.z = -1.5707963267948966;
    rod->position.set(0.06, 0.0, 0.0);
    out.precursor_group->add(rod);
    auto body = fs::make<fs::Mesh>(fs::cylinderGeometry(0.042, 0.042, 0.11, 16), pc_mat);
    body->rotation.z = -1.5707963267948966;
    body->position.set(0.14, 0.0, 0.0);
    out.precursor_group->add(body);
    auto cone = fs::make<fs::Mesh>(fs::coneGeometry(0.036, 0.065, 16), cu_mat);
    cone->rotation.z = +1.5707963267948966;
    cone->position.set(0.165, 0.0, 0.0);
    out.precursor_group->add(cone);
    out.scene->add(out.precursor_group);
  }

  // 3. Front Multi-Layer Protection Modules (ERA Kontakt-5 / Chobham Ceramic / NERA Bulging / Spaced Screen)
  {
    fs::MaterialParams erap{};
    erap.color = fs::Color(0x374151u);
    erap.specular = fs::Color(0x94a3b8u);
    erap.map = metal_tex;
    erap.shininess = 82.0;
    auto era_steel = fs::phong(erap);
    fs::MaterialParams hep{};
    hep.color = fs::Color(0xd97706u);
    hep.emissive = fs::Color(0x92400eu);
    hep.emissiveIntensity = 0.28;
    hep.shininess = 24.0;
    auto he_mat = fs::phong(hep);

    // 3a. Heavy Oblique ERA Kontakt-5 Cassette (55 deg slope -> 15mm front steel flyer + 4S22 HE + 8mm rear steel!)
    out.era_group = fs::make<fs::Group>();
    out.era_front_flyer = fs::make<fs::Mesh>(fs::boxGeometry(0.032, 0.72, 0.72), era_steel);
    out.era_front_flyer->castShadow = true;
    out.era_group->add(out.era_front_flyer);
    out.era_he_layer = fs::make<fs::Mesh>(fs::boxGeometry(0.044, 0.68, 0.68), he_mat);
    out.era_group->add(out.era_he_layer);
    out.era_rear_flyer = fs::make<fs::Mesh>(fs::boxGeometry(0.022, 0.72, 0.72), era_steel);
    out.era_rear_flyer->castShadow = true;
    out.era_group->add(out.era_rear_flyer);
    out.scene->add(out.era_group);

    // 3b. Chobham Composite (Outer Steel + Thick White-Cream SiC/Al2O3 Brittle Armor Ceramic + Gold Kevlar Backing!)
    out.chobham_group = fs::make<fs::Group>();
    auto ch_outer = fs::make<fs::Mesh>(fs::boxGeometry(0.035, 1.15, 1.15), era_steel);
    ch_outer->position.set(0.14, ShapedChargeEra3DSolver::kAxisY, 0.0);
    out.chobham_group->add(ch_outer);
    fs::MaterialParams cerp{};
    cerp.color = fs::Color(0xe2e8f0u);
    cerp.specular = fs::Color(0xffffffu);
    cerp.shininess = 68.0;
    auto ch_cer = fs::make<fs::Mesh>(fs::boxGeometry(0.16, 1.12, 1.12), fs::phong(cerp));
    ch_cer->position.set(0.245, ShapedChargeEra3DSolver::kAxisY, 0.0);
    out.chobham_group->add(ch_cer);
    fs::MaterialParams kevp{};
    kevp.color = fs::Color(0xca8a04u);
    kevp.shininess = 18.0;
    auto ch_kev = fs::make<fs::Mesh>(fs::boxGeometry(0.06, 1.12, 1.12), fs::phong(kevp));
    ch_kev->position.set(0.365, ShapedChargeEra3DSolver::kAxisY, 0.0);
    out.chobham_group->add(ch_kev);
    out.scene->add(out.chobham_group);

    // 3c. NERA Bulging Sandwich Array (3 slanted steel-elastomer-steel pairs that bulge inward into jet!)
    out.nera_group = fs::make<fs::Group>();
    fs::MaterialParams rubp{};
    rubp.color = fs::Color(0x111827u);
    rubp.shininess = 10.0;
    auto rub_mat = fs::phong(rubp);
    for (int i = 0; i < 3; ++i) {
      const double nx = 0.08 + 0.14 * static_cast<double>(i);
      auto fp = fs::make<fs::Mesh>(fs::boxGeometry(0.018, 0.88, 0.88), era_steel);
      fp->position.set(nx - 0.022, ShapedChargeEra3DSolver::kAxisY, 0.0);
      fp->rotation.z = -0.82;
      out.nera_group->add(fp);
      out.nera_front_plates.push_back(std::move(fp));

      auto rub = fs::make<fs::Mesh>(fs::boxGeometry(0.026, 0.86, 0.86), rub_mat);
      rub->position.set(nx, ShapedChargeEra3DSolver::kAxisY, 0.0);
      rub->rotation.z = -0.82;
      out.nera_group->add(rub);

      auto rp = fs::make<fs::Mesh>(fs::boxGeometry(0.018, 0.88, 0.88), era_steel);
      rp->position.set(nx + 0.022, ShapedChargeEra3DSolver::kAxisY, 0.0);
      rp->rotation.z = -0.82;
      out.nera_group->add(rp);
      out.nera_rear_plates.push_back(std::move(rp));
    }
    out.scene->add(out.nera_group);

    // 3d. Spaced Whipple Outer Steel Screen (x = 0.02 m -> 53 cm wide air gap before main RHA at 0.55 m!)
    out.spaced_group = fs::make<fs::Group>();
    auto scr = fs::make<fs::Mesh>(fs::boxGeometry(0.028, 1.18, 1.18), era_steel);
    scr->position.set(0.02, ShapedChargeEra3DSolver::kAxisY, 0.0);
    out.spaced_group->add(scr);
    out.scene->add(out.spaced_group);
  }

  // 4. Main Sloped RHA Armor Block with Live Growing Hydrodynamic Cavity & Copper Lining!
  {
    out.armor_pivot_group = fs::make<fs::Group>();
    out.scene->add(out.armor_pivot_group);

    auto a_geo = fs::make<fs::BufferGeometry>();
    const auto am = sim.buildMainArmorMesh();
    a_geo->setAttribute("position", fs::attr(am.positions, 3));
    a_geo->setAttribute("normal", fs::attr(am.normals, 3));
    a_geo->setAttribute("uv", fs::attr(am.uvs, 2));
    a_geo->setAttribute("color", fs::attr(am.colors, 3));
    a_geo->setIndex(am.indices);
    a_geo->computeVertexNormals();
    fs::MaterialParams amp{};
    amp.color = fs::Color(0xffffffu);
    amp.specular = fs::Color(0x7c93abu);
    amp.vertexColors = true;
    amp.map = metal_tex;
    amp.shininess = 94.0;
    amp.side = fs::Side::Double;
    out.main_armor_mesh = fs::make<fs::Mesh>(a_geo, fs::phong(amp));
    out.main_armor_mesh->castShadow = true;
    out.main_armor_mesh->receiveShadow = true;
    out.armor_pivot_group->add(out.main_armor_mesh);

    fs::MaterialParams clp{};
    clp.color = fs::Color(0x1f2937u);
    clp.map = metal_tex;
    clp.shininess = 56.0;
    auto clamp_mat = fs::phong(clp);
    for (double cy : {-0.74, +0.74}) {
      auto cl = fs::make<fs::Mesh>(fs::boxGeometry(0.42, 0.12, 1.48), clamp_mat);
      cl->position.set(0.0, cy, 0.0);
      out.armor_pivot_group->add(cl);
      out.clamp_meshes.push_back(std::move(cl));
    }
  }

  // 5. Pool of 40 Glowing Copper Jet Segments + Slow Copper Slug + Compact ERA Detonation Flash + Debris Clouds!
  {
    fs::MaterialParams jtp{};
    jtp.color = fs::Color(0xfdba74u);
    jtp.emissive = fs::Color(0xf97316u);
    jtp.emissiveIntensity = 1.35;
    jtp.shininess = 128.0;
    auto seg_geo = fs::cylinderGeometry(1.0, 0.82, 1.0, 12);
    for (int i = 0; i < 40; ++i) {
      auto sm = fs::make<fs::Mesh>(seg_geo, fs::phong(jtp));
      sm->visible = false;
      out.scene->add(sm);
      out.segment_meshes.push_back(std::move(sm));
    }

    fs::MaterialParams slgp{};
    slgp.color = fs::Color(0xc2410cu);
    slgp.emissive = fs::Color(0x9a3412u);
    slgp.emissiveIntensity = 0.55;
    slgp.shininess = 88.0;
    out.slug_mesh = fs::make<fs::Mesh>(fs::cylinderGeometry(0.022, 0.032, 0.14, 14), fs::phong(slgp));
    out.slug_mesh->rotation.z = -1.5707963267948966;
    out.slug_mesh->visible = false;
    out.scene->add(out.slug_mesh);

    fs::MaterialParams flp{};
    flp.color = fs::Color(0xfef9c3u);
    flp.emissive = fs::Color(0xfb923cu);
    flp.emissiveIntensity = 1.4;
    flp.transparent = true;
    flp.opacity = 0.52;
    flp.depthWrite = false;
    out.era_flash_mesh = fs::make<fs::Mesh>(fs::sphereGeometry(0.11, 14, 10), fs::phong(flp));
    out.era_flash_mesh->visible = false;
    out.scene->add(out.era_flash_mesh);

    fs::MaterialParams chp{};
    chp.color = fs::Color(0xb45309u);
    chp.emissive = fs::Color(0xd97706u);
    chp.emissiveIntensity = 0.35;
    chp.shininess = 78.0;
    auto ch_geo = fs::boxGeometry(1.0, 0.6, 0.8);
    for (int i = 0; i < 64; ++i) {
      auto cm = fs::make<fs::Mesh>(ch_geo, fs::phong(chp));
      cm->visible = false;
      out.scene->add(cm);
      out.chunk_meshes.push_back(std::move(cm));
    }

    out.spark_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(10.0, true, "shaped103_sparks"));
    out.spark_cloud->visible = false;
    out.scene->add(out.spark_cloud);

    out.smoke_cloud = fs::make<fs::Points>(
        fs::make<fs::BufferGeometry>(),
        createVolumetricPlumeMaterial(42.0, false, "shaped103_smoke"));
    out.smoke_cloud->visible = false;
    out.scene->add(out.smoke_cloud);
  }

  syncShapedChargeEra3DPEScene(out, sim);
  return out;
}

void syncShapedChargeEra3DPEScene(ShapedChargeEraPeScene& pe_scene, const ShapedChargeEra3DSolver& sim) {
  const auto& s = sim.summary();
  const auto& cfg = sim.config();
  const auto& ev = sim.evaluation();
  const bool cut = cfg.cutaway_section;
  const double ob_rad = cfg.obliquity_deg * (3.14159265358979323846 / 180.0);
  const double los_vis = s.armor_vis_thick_m / std::max(0.45, std::cos(ob_rad));

  // 1. Sync Live Collapsing Warhead + Octol CJ Front + Copper/Tantalum Liner Mesh (ALL 5 attributes!)
  if (pe_scene.warhead_mesh && pe_scene.warhead_mesh->geometry) {
    const auto wm = sim.buildWarheadAndLinerMesh();
    pe_scene.warhead_mesh->geometry->setAttribute("position", fs::attr(wm.positions, 3));
    pe_scene.warhead_mesh->geometry->setAttribute("normal", fs::attr(wm.normals, 3));
    pe_scene.warhead_mesh->geometry->setAttribute("uv", fs::attr(wm.uvs, 2));
    pe_scene.warhead_mesh->geometry->setAttribute("color", fs::attr(wm.colors, 3));
    pe_scene.warhead_mesh->geometry->setIndex(wm.indices);
    pe_scene.warhead_mesh->geometry->computeVertexNormals();
    pe_scene.warhead_mesh->geometry->computeBoundingSphere();
  }
  if (pe_scene.precursor_group) {
    pe_scene.precursor_group->visible = ev.is_tandem && (s.sim_time_us < 12.0);
    pe_scene.precursor_group->position.set(s.warhead_base_x, ShapedChargeEra3DSolver::kAxisY, 0.0);
  }

  // 2. Sync Main Sloped RHA Block with Live Deepening Copper-Lined Hydrodynamic Cavity!
  if (pe_scene.armor_pivot_group) {
    pe_scene.armor_pivot_group->position.set(s.armor_front_x + 0.5 * los_vis, ShapedChargeEra3DSolver::kAxisY, 0.0);
    pe_scene.armor_pivot_group->rotation.z = -ob_rad;
  }
  if (pe_scene.front_trunnion_group) {
    pe_scene.front_trunnion_group->visible = !cut;
  }
  for (auto& cl : pe_scene.clamp_meshes) {
    if (!cl) continue;
    cl->scale.set(std::max(0.6, s.armor_vis_thick_m / 0.36), 1.0, cut ? 0.5 : 1.0);
    cl->position.z = cut ? -0.37 : 0.0;
  }
  if (pe_scene.main_armor_mesh && pe_scene.main_armor_mesh->geometry) {
    const auto am = sim.buildMainArmorMesh();
    pe_scene.main_armor_mesh->geometry->setAttribute("position", fs::attr(am.positions, 3));
    pe_scene.main_armor_mesh->geometry->setAttribute("normal", fs::attr(am.normals, 3));
    pe_scene.main_armor_mesh->geometry->setAttribute("uv", fs::attr(am.uvs, 2));
    pe_scene.main_armor_mesh->geometry->setAttribute("color", fs::attr(am.colors, 3));
    pe_scene.main_armor_mesh->geometry->setIndex(am.indices);
    pe_scene.main_armor_mesh->geometry->computeVertexNormals();
    pe_scene.main_armor_mesh->geometry->computeBoundingSphere();
  }

  // 3. Sync Multi-Layer Protection Module (ERA Kontakt-5 Flyers / Chobham Ceramic / NERA Bulging / Spaced Screen)
  const double z_sc = cut ? 0.5 : 1.0;
  if (pe_scene.era_group) {
    const bool is_era = (cfg.armor_array == ShapedArmorArrayKind::EraKontakt5);
    pe_scene.era_group->visible = is_era;
    if (is_era) {
      const double ex = s.era_center_x;
      const double ey = ShapedChargeEra3DSolver::kAxisY;
      const double era_rot = -0.96;  // 55 deg heavy oblique Kontakt-5 slope!
      if (pe_scene.era_front_flyer) {
        pe_scene.era_front_flyer->position.set(ex - 0.042 + s.era_front_plate_dx, ey + s.era_front_plate_dy, cut ? -0.18 : 0.0);
        pe_scene.era_front_flyer->rotation.z = era_rot;
        pe_scene.era_front_flyer->scale.set(1.0, 1.0, z_sc);
      }
      if (pe_scene.era_he_layer) {
        pe_scene.era_he_layer->visible = !s.era_triggered || (s.era_flash_01 > 0.25);
        pe_scene.era_he_layer->position.set(ex, ey, cut ? -0.17 : 0.0);
        pe_scene.era_he_layer->rotation.z = era_rot;
        pe_scene.era_he_layer->scale.set(1.0, 1.0, z_sc);
      }
      if (pe_scene.era_rear_flyer) {
        pe_scene.era_rear_flyer->position.set(ex + 0.042 + s.era_rear_plate_dx, ey + s.era_rear_plate_dy, cut ? -0.18 : 0.0);
        pe_scene.era_rear_flyer->rotation.z = era_rot;
        pe_scene.era_rear_flyer->scale.set(1.0, 1.0, z_sc);
      }
    }
  }
  if (pe_scene.chobham_group) {
    pe_scene.chobham_group->visible = (cfg.armor_array == ShapedArmorArrayKind::ChobhamCeramic);
    pe_scene.chobham_group->scale.set(1.0, 1.0, z_sc);
    pe_scene.chobham_group->position.z = cut ? -0.28 : 0.0;
  }
  if (pe_scene.nera_group) {
    const bool is_nera = (cfg.armor_array == ShapedArmorArrayKind::NeraBulging);
    pe_scene.nera_group->visible = is_nera;
    pe_scene.nera_group->scale.set(1.0, 1.0, z_sc);
    pe_scene.nera_group->position.z = cut ? -0.22 : 0.0;
    if (is_nera) {
      const double b = s.nera_bulge_01 * 0.048;
      for (std::size_t i = 0; i < pe_scene.nera_front_plates.size(); ++i) {
        const double nx = 0.08 + 0.14 * static_cast<double>(i);
        if (pe_scene.nera_front_plates[i]) {
          pe_scene.nera_front_plates[i]->position.set(nx - 0.022 - b * 0.68, ShapedChargeEra3DSolver::kAxisY + b * 0.72, 0.0);
        }
        if (i < pe_scene.nera_rear_plates.size() && pe_scene.nera_rear_plates[i]) {
          pe_scene.nera_rear_plates[i]->position.set(nx + 0.022 + b * 0.68, ShapedChargeEra3DSolver::kAxisY - b * 0.72, 0.0);
        }
      }
    }
  }
  if (pe_scene.spaced_group) {
    pe_scene.spaced_group->visible = (cfg.armor_array == ShapedArmorArrayKind::SpacedWhipple);
    pe_scene.spaced_group->scale.set(1.0, 1.0, z_sc);
    pe_scene.spaced_group->position.z = cut ? -0.295 : 0.0;
  }

  // 4. Sync 32+ Live Jet Segments / Monolithic EFP Body + Copper Slug + ERA Flash!
  const auto& segs = sim.segments();
  std::size_t si = 0;
  for (const auto& seg : segs) {
    if (!seg.active || si >= pe_scene.segment_meshes.size()) continue;
    auto& m = pe_scene.segment_meshes[si++];
    m->visible = true;
    m->position.set(seg.x, seg.y, seg.z);
    m->rotation.set(0.0, seg.yaw_rad, seg.pitch_rad - 1.5707963267948966);
    m->scale.set(seg.radius_m, seg.length_m, seg.radius_m);
    if (m->material) {
      if (seg.is_efp_body) {
        m->material->color = fs::Color(0xd97706u);
        m->material->emissive = fs::Color(0xea580cu);
        m->material->emissiveIntensity = 0.75;
      } else if (seg.disrupted) {
        m->material->color = fs::Color(0x9a3412u);
        m->material->emissive = fs::Color(0x7c2d12u);
        m->material->emissiveIntensity = 0.65;
      } else {
        m->material->color = fs::Color(0xfef08au);
        m->material->emissive = fs::Color(0xf97316u);
        m->material->emissiveIntensity = 1.45;
      }
    }
  }
  for (; si < pe_scene.segment_meshes.size(); ++si) {
    pe_scene.segment_meshes[si]->visible = false;
  }

  if (pe_scene.slug_mesh) {
    pe_scene.slug_mesh->visible = s.slug_active;
    if (s.slug_active) {
      pe_scene.slug_mesh->position.set(s.slug_x, ShapedChargeEra3DSolver::kAxisY, 0.0);
    }
  }
  if (pe_scene.era_flash_mesh) {
    const bool show_f = (s.era_flash_01 > 0.25);
    pe_scene.era_flash_mesh->visible = show_f;
    if (show_f) {
      const double sc = std::clamp(0.45 + 0.65 * s.era_flash_01, 0.35, 1.35);
      pe_scene.era_flash_mesh->position.set(s.era_center_x, ShapedChargeEra3DSolver::kAxisY, 0.0);
      pe_scene.era_flash_mesh->scale.set(sc, sc, sc);
      if (pe_scene.era_flash_mesh->material) {
        pe_scene.era_flash_mesh->material->opacity = std::clamp(0.42 * s.era_flash_01, 0.05, 0.62);
      }
    }
  }

  // 5. Sync 64 Debris Chunks + Volumetric Spark & Smoke Clouds!
  const auto& pts = sim.particles();
  std::size_t ci = 0;
  std::vector<float> sp, sc, smp, smc;
  for (const auto& p : pts) {
    if (!p.active) continue;
    const float life = static_cast<float>(std::clamp(1.0 - p.age_s / std::max(0.1, p.max_age_s), 0.1, 1.0));
    if (p.kind == 1) {
      if (ci < pe_scene.chunk_meshes.size()) {
        auto& cm = pe_scene.chunk_meshes[ci++];
        cm->visible = true;
        cm->position.set(p.x, p.y, p.z);
        cm->rotation.set(p.rx, p.ry, p.rz);
        cm->scale.set(p.scale, p.scale, p.scale);
        if (cm->material) cm->material->color = fs::Color(p.color_hex);
      }
    } else if (p.kind == 2) {
      smp.push_back(static_cast<float>(p.x));
      smp.push_back(static_cast<float>(p.y));
      smp.push_back(static_cast<float>(p.z));
      smc.push_back(0.44f * life);
      smc.push_back(0.46f * life);
      smc.push_back(0.50f * life);
    } else {
      sp.push_back(static_cast<float>(p.x));
      sp.push_back(static_cast<float>(p.y));
      sp.push_back(static_cast<float>(p.z));
      sc.push_back(1.00f * life);
      sc.push_back((p.kind == 3 ? 0.78f : 0.48f) * life);
      sc.push_back((p.kind == 3 ? 0.25f : 0.08f) * life);
    }
  }
  for (; ci < pe_scene.chunk_meshes.size(); ++ci) pe_scene.chunk_meshes[ci]->visible = false;

  auto syncPt = [](const std::shared_ptr<fs::Points>& cloud,
                   std::vector<float>& pos, std::vector<float>& col) {
    if (!cloud || !cloud->geometry) return;
    if (!pos.empty()) {
      cloud->geometry->setAttribute("position", fs::attr(std::move(pos), 3));
      cloud->geometry->setAttribute("color", fs::attr(std::move(col), 3));
      cloud->geometry->computeBoundingSphere();
      cloud->visible = true;
    } else {
      cloud->visible = false;
    }
  };
  syncPt(pe_scene.spark_cloud, sp, sc);
  syncPt(pe_scene.smoke_cloud, smp, smc);

  if (pe_scene.scene) pe_scene.scene->updateMatrixWorld(true);
}

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
