// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_scene_bridge.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/geometries.h"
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

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
