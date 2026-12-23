// SPDX-License-Identifier: AGPL-3.0-only
// Real Progressive Engine (`pe_engine` WebGL2) 3D WebAssembly Viewport Application
// powering live interactive 3D rendering, orbit camera, and 3D `fs::Raycaster`
// brick knockout directly in desktop and mobile browsers on GitHub Pages.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "engine/engine.h"
#include "engine/renderer.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/ballistics_armor_solver.h"
#include "physics/civil_asphalt_blast_solver.h"
#include "physics/continuum_fem_fracture_solver.h"
#include "physics/crt_electron_optics_solver.h"
#include "physics/drivetrain_gear_solver.h"
#include "physics/mpm_and_3d_plasticity_solver.h"
#include "physics/mpm_metal_cutting_solver.h"
#include "physics/multiphysics_continuum_extensions.h"
#include "physics/progressive_fracture_solver.h"
#include "platform/glhost.h"
#include "render/pe_scene_bridge.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define PE3D_EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define PE3D_EXPORT
#endif

namespace {

struct OrbitCamState {
  double yaw = 0.28;
  double pitch = 0.24;
  double zoom = 1.0;
};

struct Pe3DViewportApp {
  bool ready = false;
  int width = 900;
  int height = 560;
  int active_scene = 0;  // 0=masonry,1=ballistics,2=drivetrain,3=crt,4=fem,5=laser,6=mpm_taylor,7=mpm_cut,8=rc_slab
  double anim_time = 0.0;
  OrbitCamState orbit{};
  std::string gpu_renderer = "WebGL2";

  fs::Renderer renderer;

  // Live physics solvers + bound Progressive Engine 3D scenes
  std::unique_ptr<ms::MasonryWallSimulator> masonry_sim;
  ms::MasonryWallPeScene masonry_pe{};

  ms::BallisticsPeScene ballistics_pe{};

  ms::GearPairSpec gear_spec{};
  ms::DrivetrainGearPeScene gear_pe{};

  ms::CrtTubePeScene crt_pe{};

  std::unique_ptr<ms::ContinuumFem2DSolver> fem_sim;
  ms::ContinuumFem2DPeScene fem_pe{};

  std::unique_ptr<ms::CoupledThermomechanical2DSolver> laser_sim;
  ms::ThermomechanicalPeScene laser_pe{};

  std::unique_ptr<ms::MlsMpm2DSolver> mpm_taylor_sim;
  ms::MpmParticlesPeScene mpm_taylor_pe{};

  std::unique_ptr<ms::MlsMpmMetalCuttingSolver> mpm_cut_sim;
  ms::MpmMetalCuttingPeScene mpm_cut_pe{};
  std::string cut_mat_id = "ti_6al_4v";

  ms::RcSlabPeScene rc_pe{};

  void rebuildAllScenes() {
    // 0. 3D Masonry Wall with 3D Raycaster brick knockout
    if (const auto* brick = ms::findSeedMaterial("clay_brick_common")) {
      ms::MasonryWallConfig cfg;
      cfg.cols = 8;
      cfg.rows = 7;
      cfg.top_surcharge_pa = 4.0e6;
      masonry_sim = std::make_unique<ms::MasonryWallSimulator>(*brick, cfg);
      masonry_sim->step(0.016);
      masonry_pe = ms::buildMasonryWallPEScene(*masonry_sim);
    }

    // 1. 3D Sloped Multi-Layer Chobham/ERA Armor & Terminal Spall Cone
    if (const auto* apfsds = ms::findSeedProjectile("120mm_apfsds_wha")) {
      const std::vector<ms::ArmorLayerSpec> stack = {
          {"ERA Tile", 0.05, 4200.0, 600.0e6, false, false, true, 0.65},
          {"SiC Ceramic", 0.06, 3160.0, 3900.0e6, true, false, false, 0.0},
          {"RHA Hull", 0.25, 7850.0, 950.0e6, false, false, false, 0.0},
      };
      const auto res = ms::evaluateTerminalImpact(*apfsds, stack, 1000.0, 30.0);
      ballistics_pe = ms::buildBallisticsPEScene(*apfsds, stack, res, 30.0);
    }

    // 2. 3D Counter-Rotating Automotive Differential Gears & Blok Flash Zone
    if (const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain")) {
      if (const auto* wf = ms::findArchardFatigue("steel_4340_drivetrain")) {
        gear_spec = ms::GearPairSpec{};
        gear_spec.input_torque_nm = 650.0;
        gear_spec.input_rpm = 3000.0;
        const auto gres = ms::evaluateGearPairStressWear(*steel, *wf, gear_spec);
        gear_pe = ms::buildDrivetrainGearPEScene(gear_spec, gres, 0.0);
      }
    }

    // 3. 3D Working CRT Television Deflection Yoke & Relativistic Electron Beam
    {
      ms::CrtTubeSpec tube;
      const auto beam = ms::simulateCrtElectronBeam(tube, 0.002, 0.005, 96);
      crt_pe = ms::buildCrtBeamPEScene(tube, beam);
    }

    // 4. 3D Fracturing Continuum FEM Concrete Balcony Slab (Bažant-Griffith)
    if (const auto* conc = ms::findSeedMaterial("concrete_c30_37")) {
      ms::ContinuumBeam2DConfig fcfg;
      fcfg.length_m = 1.60;
      fcfg.height_m = 0.16;
      fcfg.nx = 14;
      fcfg.ny = 3;
      fcfg.top_surface_pressure_pa = 28000.0;
      fcfg.enable_fracture = true;
      fem_sim = std::make_unique<ms::ContinuumFem2DSolver>(*conc, fcfg);
      fem_sim->step(0.012);
      fem_pe = ms::buildContinuumFem2DPEScene(*fem_sim, 6.0);
    }

    // 5. 3D Coupled 2D Rosenthal Laser Thermal Wake & Molten Keyhole
    if (const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain")) {
      ms::Thermomechanical2DConfig lcfg;
      lcfg.nx = 32;
      lcfg.ny = 20;
      lcfg.source_power_w = 1600.0;
      lcfg.scan_speed_x_m_s = 0.018;
      laser_sim = std::make_unique<ms::CoupledThermomechanical2DSolver>(*steel, lcfg);
      laser_sim->step(0.15);
      laser_pe = ms::buildThermomechanicalPEScene(*laser_sim);
    }

    // 6. 3D MLS-MPM Taylor-Anvil Impact Cloud
    rebuildMpmTaylor();

    // 7. 3D MLS-MPM Continuum Metal Cutting & Serrated Chip Formation
    rebuildMpmCutting(cut_mat_id);

    // 8. 3D Reinforced Concrete Slab with Embedded B500B Rebar Cage
    {
      ms::RcSlabSpec rc;
      rc.surface_load_pa = 28000.0;
      const auto rres = ms::evaluateReinforcedConcreteSlab(rc);
      rc_pe = ms::buildRcSlabPEScene(rc, rres);
    }
  }

  void rebuildMpmTaylor() {
    if (const auto* al = ms::findSeedMaterial("al_6061_t6")) {
      ms::MlsMpm2DConfig cfg;
      cfg.domain_size_m = 0.20;
      cfg.grid_n = 40;
      mpm_taylor_sim = std::make_unique<ms::MlsMpm2DSolver>(*al, cfg);
      mpm_taylor_sim->addParticleBox(0.0875, 0.016, 0.025, 0.065, 6, 16, 0.0, -350.0);
      mpm_taylor_pe = ms::buildMpmParticlePEScene(*mpm_taylor_sim);
    }
  }

  void rebuildMpmCutting(const std::string& mat_id) {
    cut_mat_id = mat_id;
    const auto* mat = ms::findSeedMaterial(mat_id);
    const auto* jc = ms::findJohnsonCook(mat_id);
    if (!mat || !jc) {
      mat = ms::findSeedMaterial("ti_6al_4v");
      jc = ms::findJohnsonCook("ti_6al_4v");
    }
    if (mat && jc) {
      ms::MpmMetalCuttingConfig cfg;
      cfg.grid_n = 48;
      cfg.depth_of_cut_m = 0.0018;
      cfg.rake_angle_deg = 12.0;
      mpm_cut_sim = std::make_unique<ms::MlsMpmMetalCuttingSolver>(*mat, *jc, cfg);
      mpm_cut_pe = ms::buildMpmMetalCuttingPEScene(*mpm_cut_sim);
    }
  }

  void positionOrbitCamera(fs::Camera& cam, double tx, double ty, double tz, double base_dist) const {
    const double r = std::max(0.005, base_dist * orbit.zoom);
    const double cp = std::cos(orbit.pitch);
    const double x = tx + r * cp * std::sin(orbit.yaw);
    const double y = ty + r * std::sin(orbit.pitch);
    const double z = tz + r * cp * std::cos(orbit.yaw);
    cam.aspect = static_cast<double>(std::max(1, width)) / static_cast<double>(std::max(1, height));
    cam.position.set(x, y, z);
    cam.lookAt(tx, ty, tz);
    cam.updateProjectionMatrix();
    cam.updateMatrixWorld(true);
  }

  void stepAndRender(double dt_s) {
    if (!ready) return;
    const double dt = std::clamp(dt_s, 0.001, 0.05);
    anim_time += dt;

    fs::Scene* sc = nullptr;
    fs::Camera* cam = nullptr;
    double tx = 0.0, ty = 0.0, tz = 0.0, dist = 2.0;

    switch (active_scene) {
      case 0:  // Masonry Collapse
        if (masonry_sim && masonry_pe.scene) {
          masonry_sim->step(dt);
          ms::syncMasonryWallPEScene(masonry_pe, *masonry_sim);
          sc = masonry_pe.scene.get();
          cam = masonry_pe.camera.get();
          tx = 1.05; ty = 0.24; tz = 0.0; dist = 2.6;
        }
        break;
      case 1:  // Ballistics & Sloped Armor
        if (ballistics_pe.scene) {
          sc = ballistics_pe.scene.get();
          cam = ballistics_pe.camera.get();
          tx = 0.0; ty = 0.0; tz = 0.0; dist = 1.65;
        }
        break;
      case 2:  // Drivetrain Differential Gears
        if (gear_pe.scene) {
          ms::syncDrivetrainGearPEScene(gear_pe, gear_spec, anim_time * 3.0);
          sc = gear_pe.scene.get();
          cam = gear_pe.camera.get();
          tx = 0.06; ty = 0.0; tz = 0.0; dist = 0.42;
        }
        break;
      case 3:  // Working CRT TV Beam
        if (crt_pe.scene) {
          ms::CrtTubeSpec tube;
          const double by = 0.0075 * std::sin(anim_time * 4.5);
          const double bx = 0.0045 * std::cos(anim_time * 1.4);
          const auto beam = ms::simulateCrtElectronBeam(tube, bx, by, 72);
          crt_pe = ms::buildCrtBeamPEScene(tube, beam);
          static auto crt_cam = fs::perspectiveCamera(42.0, 16.0 / 9.0, 0.02, 10.0);
          sc = crt_pe.scene.get();
          cam = crt_cam.get();
          tx = 0.0; ty = 0.0; tz = 0.20; dist = 0.72;
        }
        break;
      case 4:  // Continuum FEM Fracturing Slab
        if (fem_sim && fem_pe.scene) {
          fem_sim->step(0.002);
          ms::syncContinuumFem2DPEScene(fem_pe, *fem_sim, 6.0);
          sc = fem_pe.scene.get();
          cam = fem_pe.camera.get();
          tx = 0.80; ty = 0.08; tz = 0.0; dist = 2.1;
        }
        break;
      case 5:  // Laser Thermal Wake
        if (laser_sim && laser_pe.scene) {
          laser_sim->step(0.015);
          ms::syncThermomechanicalPEScene(laser_pe, *laser_sim);
          sc = laser_pe.scene.get();
          cam = laser_pe.camera.get();
          tx = 0.03; ty = 0.02; tz = 0.0; dist = 0.08;
        }
        break;
      case 6:  // MLS-MPM Taylor Impact
        if (mpm_taylor_sim && mpm_taylor_pe.scene) {
          if (mpm_taylor_sim->timeS() > 0.00024) rebuildMpmTaylor();
          mpm_taylor_sim->step(0.000012);
          ms::syncMpmParticlePEScene(mpm_taylor_pe, *mpm_taylor_sim);
          sc = mpm_taylor_pe.scene.get();
          cam = mpm_taylor_pe.camera.get();
          tx = 0.10; ty = 0.055; tz = 0.0; dist = 0.22;
        }
        break;
      case 7:  // MLS-MPM Continuum Metal Cutting & Chips
        if (mpm_cut_sim && mpm_cut_pe.scene) {
          if (mpm_cut_sim->toolTipX() <= 0.0065) mpm_cut_sim->reset();
          mpm_cut_sim->advanceCut(0.00022);
          ms::syncMpmMetalCuttingPEScene(mpm_cut_pe, *mpm_cut_sim);
          sc = mpm_cut_pe.scene.get();
          cam = mpm_cut_pe.camera.get();
          tx = 0.0115; ty = 0.0070; tz = 0.0; dist = 0.024;
        }
        break;
      case 8:  // Reinforced Concrete Rebar Slab
      default:
        if (rc_pe.scene) {
          sc = rc_pe.scene.get();
          cam = rc_pe.camera.get();
          tx = 0.90; ty = 0.09; tz = 0.0; dist = 2.6;
        }
        break;
    }

    if (sc && cam) {
      positionOrbitCamera(*cam, tx, ty, tz, dist);
      renderer.render(*sc, *cam);
    }
  }

  int handleClick(double ndc_x, double ndc_y) {
    if (!ready) return 0;
    if (active_scene == 0 && masonry_sim && masonry_pe.wall_group && masonry_pe.camera) {
      fs::Raycaster ray;
      ray.setFromCamera(fs::Vector2(ndc_x, ndc_y), *masonry_pe.camera);
      std::vector<fs::Intersection> hits;
      ray.intersectObjects(masonry_pe.wall_group->children, false, hits);
      if (!hits.empty()) {
        for (std::size_t i = 0; i < masonry_pe.brick_meshes.size(); ++i) {
          if (masonry_pe.brick_meshes[i].get() == hits.front().object) {
            const auto& br = masonry_sim->bricks()[i];
            masonry_sim->removeSupportBrick(br.col, br.row);
            return 1;
          }
        }
      }
    } else if (active_scene == 7 && mpm_cut_sim) {
      mpm_cut_sim->reset();
      return 1;
    } else if (active_scene == 6) {
      rebuildMpmTaylor();
      return 1;
    }
    return 0;
  }
};

Pe3DViewportApp g_app;

}  // namespace

extern "C" {

// Hook referenced by Progressive Engine's `library_fahrsim.js` back-button helper.
PE3D_EXPORT int fsx_back() { return 0; }

PE3D_EXPORT int pe3d_init(const char* canvas_id, int width, int height) {
  if (canvas_id == nullptr || width <= 0 || height <= 0) return 0;
  g_app.width = width;
  g_app.height = height;
  if (!fs::plat::gl::createContext(canvas_id, width, height)) return 0;
  if (!g_app.renderer.init()) return 0;
  g_app.renderer.setSize(width, height);
  g_app.gpu_renderer = fs::plat::gl::rendererName();
  g_app.rebuildAllScenes();
  g_app.ready = true;
  return 1;
}

PE3D_EXPORT void pe3d_resize(int width, int height) {
  if (!g_app.ready || width <= 0 || height <= 0) return;
  g_app.width = width;
  g_app.height = height;
  fs::plat::gl::resizeDrawingBuffer(width, height);
  g_app.renderer.setSize(width, height);
}

PE3D_EXPORT void pe3d_set_scene(int scene_index) {
  g_app.active_scene = std::clamp(scene_index, 0, 8);
}

PE3D_EXPORT void pe3d_set_cutting_material(const char* material_id) {
  if (g_app.ready && material_id != nullptr) {
    g_app.rebuildMpmCutting(material_id);
  }
}

PE3D_EXPORT void pe3d_orbit(double delta_yaw, double delta_pitch, double zoom_mul) {
  g_app.orbit.yaw += delta_yaw;
  g_app.orbit.pitch = std::clamp(g_app.orbit.pitch + delta_pitch, -1.2, 1.35);
  if (zoom_mul > 0.0) {
    g_app.orbit.zoom = std::clamp(g_app.orbit.zoom * zoom_mul, 0.35, 3.0);
  }
}

PE3D_EXPORT void pe3d_reset() {
  if (!g_app.ready) return;
  g_app.orbit = OrbitCamState{};
  g_app.rebuildAllScenes();
}

PE3D_EXPORT int pe3d_click(double ndc_x, double ndc_y) {
  return g_app.handleClick(ndc_x, ndc_y);
}

PE3D_EXPORT void pe3d_tick(double dt_s) {
  g_app.stepAndRender(dt_s);
}

PE3D_EXPORT const char* pe3d_renderer_name() {
  return g_app.gpu_renderer.c_str();
}

}  // extern "C"

int main() {
  return 0;
}
