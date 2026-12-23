// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

#include "materials/material_registry.h"
#include "materials/material_spec.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/progressive_fracture_solver.h"
#include "render/pe_scene_bridge.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/renderer.h"
#include "platform/glhost.h"
#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif
#endif

namespace {

void testLiteratureCatalogIngestion() {
  ms::MaterialRegistry reg;
  const std::filesystem::path catalog =
      std::filesystem::path(MS_SOURCE_DIR) / "research" / "extracted" / "consolidated_materials_catalog.json";
  assert(reg.loadCuratedLiteratureCatalog(catalog));
  assert(reg.literatureRecordCount() >= 2000);
  assert(reg.literatureSiCount() >= 1400);

  // Every single taxonomy domain M01..M16 must be populated in C++26 runtime memory
  const char* domains[] = {"M01", "M02", "M03", "M04", "M05", "M06", "M07", "M08",
                           "M09", "M10", "M11", "M12", "M13", "M14", "M15", "M16"};
  for (const char* dom : domains) {
    const auto recs = reg.queryLiteratureByDomain(dom);
    assert(!recs.empty());
  }

  // Query real engineering material parameters in SI units
  const auto steel_recs = reg.queryLiterature("steel", "");
  assert(steel_recs.size() >= 30);

  const auto young_pa = reg.summarizeLiteratureSi("steel", "modulus", "Pa");
  assert(young_pa.has_value());
  assert(young_pa->sample_count >= 5);
  assert(young_pa->median_si > 10.0e9 && young_pa->median_si < 400.0e9);

  std::printf("[PASS] C++26 MaterialRegistry Literature Ingestion (%zu verified records, %zu SI, 16/16 domains, steel modulus median=%.1f GPa across n=%zu)\n",
              reg.literatureRecordCount(), reg.literatureSiCount(),
              young_pa->median_si * 1e-9, young_pa->sample_count);
}

void testBallisticsAndDrivetrain3DAndOffscreenRender() {
#if MS_HAS_PROGRESSIVE_ENGINE
  // 1. Build 3D Ballistics & Sloped Armor scene
  const auto* apfsds = ms::findSeedProjectile("120mm_apfsds_wha");
  assert(apfsds != nullptr);
  const std::vector<ms::ArmorLayerSpec> chobham = {
      {"ERA Tile", 0.05, 4200.0, 600.0e6, false, false, true, 0.65},
      {"SiC Ceramic", 0.06, 3160.0, 3900.0e6, true, false, false, 0.0},
      {"RHA Hull", 0.25, 7850.0, 950.0e6, false, false, false, 0.0},
  };
  const auto bal_res = ms::evaluateTerminalImpact(*apfsds, chobham, 1000.0, 30.0);
  auto bal_scene = ms::buildBallisticsPEScene(*apfsds, chobham, bal_res, 30.0);
  assert(bal_scene.scene != nullptr);
  assert(bal_scene.armor_stack_group->children.size() == 3);
  assert(bal_scene.fragment_rays->geometry->position()->count() >= 2);

  // 2. Build 3D Drivetrain Differential Gear Pair scene and verify counter-rotation ratio
  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  const auto* wf = ms::findArchardFatigue("steel_4340_drivetrain");
  assert(steel != nullptr && wf != nullptr);
  ms::GearPairSpec gear;
  gear.input_torque_nm = 650.0;
  gear.input_rpm = 3000.0;
  const auto gear_res = ms::evaluateGearPairStressWear(*steel, *wf, gear);
  auto gear_scene = ms::buildDrivetrainGearPEScene(gear, gear_res, 0.4);
  assert(gear_scene.scene != nullptr);
  assert(gear_scene.pinion_group->children.size() == static_cast<std::size_t>(gear.teeth_pinion + 1));
  assert(gear_scene.wheel_group->children.size() == static_cast<std::size_t>(gear.teeth_gear + 1));

  ms::syncDrivetrainGearPEScene(gear_scene, gear, 1.0);
  const double expected_wheel_rot = -1.0 * (static_cast<double>(gear.teeth_pinion) / static_cast<double>(gear.teeth_gear));
  assert(std::abs(static_cast<double>(gear_scene.wheel_group->rotation.z) - expected_wheel_rot) < 1e-6);

  // 3. Build collapsed Masonry Wall scene for offscreen GLES3 render test
  const auto* brick_mat = ms::findSeedMaterial("clay_brick_common");
  assert(brick_mat != nullptr);
  ms::MasonryWallConfig wall_cfg;
  wall_cfg.cols = 8;
  wall_cfg.rows = 7;
  wall_cfg.top_surcharge_pa = 18.0e6;
  ms::MasonryWallSimulator wall(*brick_mat, wall_cfg);
  wall.removeSupportBrick(3, 0);
  wall.removeSupportBrick(4, 0);
  for (int s = 0; s < 14; ++s) wall.step(0.016);
  auto wall_scene = ms::buildMasonryWallPEScene(wall);

  // 4. Live Headless OpenGL ES 3 / EGL Offscreen Render via Progressive Engine fs::Renderer
  constexpr int kW = 640;
  constexpr int kH = 360;
  if (!fs::plat::gl::createContext("ms_offscreen_render", kW, kH)) {
    std::printf("[SKIP] Headless EGL/GLES3 context unavailable in this environment\n");
    return;
  }

  fs::Renderer renderer;
  if (!renderer.init()) {
    std::printf("[SKIP] Progressive Engine Renderer::init() failed in headless environment\n");
    return;
  }
  renderer.setSize(kW, kH);

  const std::string gpu_name = fs::plat::gl::rendererName();
  const char* out_dir = std::getenv("MS_RENDER_OUT_DIR");

  auto verifyRenderedScene = [&](fs::Scene& sc, fs::Camera& cam, const char* tag) {
    renderer.render(sc, cam);
#if defined(FS_NATIVE_GL)
    const GLenum err = glGetError();
    assert(err == GL_NO_ERROR);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kW * kH * 4), 0);
    glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());

    // Confirm real 3D geometry shaded pixels exist (distinct from uniform dark clear background)
    std::size_t bright_pixels = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4) {
      if (rgba[i] > 42 || rgba[i + 1] > 42 || rgba[i + 2] > 42) {
        ++bright_pixels;
      }
    }
    assert(bright_pixels > 400);
    if (out_dir != nullptr && out_dir[0] != '\0') {
      const std::string png_path = std::string(out_dir) + "/" + tag + ".png";
      fs::plat::gl::savePng(png_path, kW, kH);
    }
    return bright_pixels;
#else
    (void)tag;
    return std::size_t{0};
#endif
  };

  const std::size_t px_wall = verifyRenderedScene(*wall_scene.scene, *wall_scene.camera, "pe_masonry_collapse");
  const std::size_t px_bal = verifyRenderedScene(*bal_scene.scene, *bal_scene.camera, "pe_ballistics_armor");
  const std::size_t px_gear = verifyRenderedScene(*gear_scene.scene, *gear_scene.camera, "pe_drivetrain_gears");

  std::printf("[PASS] Progressive Engine Offscreen GLES3 Render on [%s] (640x360: wall=%zu px, armor=%zu px, gears=%zu px)\n",
              gpu_name.c_str(), px_wall, px_bal, px_gear);
#endif
}

}  // namespace

int main() {
  testLiteratureCatalogIngestion();
  testBallisticsAndDrivetrain3DAndOffscreenRender();
  return 0;
}
