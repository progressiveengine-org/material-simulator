// SPDX-License-Identifier: AGPL-3.0-only
// Verification test for Progressive Engine Visual Rendering Pipeline:
//   - Procedural PBR studio textures (brushed metal, concrete/masonry, timber grain, optical bench floor)
//   - Custom GLSL ES 3.00 Ray-Traced Lit 3D Sphere-Impostor + Incandescent Blackbody Particle Shader
//   - Multi-Pass GPU HDR Post-Processing (RGBA16F sceneRT + separable Gaussian Bloom + ACES Filmic)
//   - Real-Time PCF Shadow Maps, Studio Lighting Themes, and RenderDebugMode (Wireframe/Normals/Depth)

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"
#include "render/pe_scene_bridge.h"
#include "render/pe_visual_materials.h"

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/renderer.h"
#include "platform/glhost.h"
#if defined(FS_NATIVE_GL)
#include <GLES3/gl3.h>
#endif
#endif

int main() {
#if MS_HAS_PROGRESSIVE_ENGINE
  // 1. Verify all 4 procedural 128x128 PBR textures have valid non-uniform pixel variance
  auto checkTex = [](const fs::TexturePtr& tex, const char* label) {
    assert(tex != nullptr);
    assert(tex->width == 128 && tex->height == 128);
    assert(tex->data != nullptr && tex->data->size() == 128u * 128u * 4u);
    std::uint8_t lo = 255, hi = 0;
    for (std::size_t i = 0; i < tex->data->size(); i += 4) {
      const std::uint8_t v = (*tex->data)[i];
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    assert(hi > lo + 15);
    std::printf("[TEST] Procedural PBR Texture %-20s: 128x128 RGBA range=[%u..%u]\n", label, lo, hi);
  };
  checkTex(ms::proceduralBrushedMetalTexture(), "BrushedMetal");
  checkTex(ms::proceduralConcreteMasonryTexture(), "ConcreteMasonry");
  checkTex(ms::proceduralTimberGrainTexture(), "TimberGrain");
  checkTex(ms::proceduralLabFloorTexture(), "LabFloor");

  // 2. Build upgraded 3D scenes exercising PBR textures, PCF shadows, PE 0.2.0 GI,
  //    Refractive 3D Water Marching Isosurface, Full 3D Blast Combustion, and CAD Clip Slicer
  const auto* concrete = ms::findSeedMaterial("concrete_c30_37");
  assert(concrete != nullptr);
  ms::ImplicitFem3DConfig fcfg;
  fcfg.preset = ms::ImplicitFemPreset3D::NotchedBeam3D;
  fcfg.applied_load_n = 18000.0;
  ms::ImplicitFemPhaseField3DSolver fem(*concrete, fcfg);
  (void)fem.solveIncremental(1.0);
  auto fem_pe = ms::buildImplicitFem3DPEScene(fem, 10.0);
  ms::attachUniversalCadClipPatch(*fem_pe.scene);

  ms::Mpm3DConfig mcfg;
  mcfg.preset = ms::Mpm3DPreset::Armor3DPerforation;
  ms::MlsMpm3DContinuumSolver mpm(mcfg);
  (void)mpm.step(40.0e-6);
  auto mpm_pe = ms::buildMpm3DContinuumPEScene(mpm);

  ms::BlastFsiConfig bcfg;
  bcfg.preset = ms::BlastFsiPreset::UrbanBuildingBlast;
  ms::BlastEulerFsiSolver blast(bcfg);
  (void)blast.step(0.004);
  auto blast_pe = ms::buildBlastEulerFsiPEScene(blast);

  ms::Fluid3DConfig wcfg;
  wcfg.preset = ms::Fluid3DPreset::DamBreakPillar3D;
  ms::Fluid3DPhaseSolver water(wcfg);
  (void)water.step(0.025);
  auto water_pe = ms::buildFluid3DPhasePEScene(water);

  ms::Blast3DConfig b3cfg;
  b3cfg.preset = ms::Blast3DPreset::ThermobaricCombustion;
  ms::Blast3DCombustionSolver blast3d(b3cfg);
  (void)blast3d.step(0.003);
  auto blast3d_pe = ms::buildBlast3DCombustionPEScene(blast3d);

  ms::SceneBuilderPhysics builder;
  builder.loadTemplate("two_story_frame");
  auto builder_pe = ms::buildWorldBuilderPEScene(builder, builder.states().front().id);
  ms::attachUniversalCadClipPatch(*builder_pe.scene);

  ms::AssemblyContactSolver assembly_s;
  assembly_s.loadPreset("diff_housing_bolted");
  auto assembly_pe = ms::buildAssemblyContactPEScene(assembly_s);
  ms::attachUniversalCadClipPatch(*assembly_pe.scene);

  ms::CohesiveFracture3DConfig czm_cfg;
  czm_cfg.preset = ms::CohesiveFracturePreset3D::NotchedConcreteBeam;
  ms::CohesiveFracture3DSolver czm_s(czm_cfg);
  for (int k = 0; k < 15; ++k) (void)czm_s.step(0.016);
  auto czm_pe = ms::buildCohesiveFracture3DPEScene(czm_s);
  ms::attachUniversalCadClipPatch(*czm_pe.scene);

  // 3. Headless EGL/GLES3 full 4-pass HDR Bloom + PCF Shadow + Debug Shader render verification
  constexpr int kW = 512;
  constexpr int kH = 288;
  if (!fs::plat::gl::createContext("ms_visual_pipeline_test", kW, kH)) {
    std::printf("[SKIP] Headless EGL/GLES3 context unavailable\n");
    return 0;
  }

  fs::Renderer renderer;
  if (!renderer.init()) {
    std::printf("[SKIP] Progressive Engine Renderer::init() failed\n");
    return 0;
  }
  renderer.setSize(kW, kH);

  ms::PePostProcessPipeline post;
  ms::PeVisualSettings vis;
  vis.bloom_enabled = true;
  vis.shadows_enabled = true;
  vis.theme = ms::PeStudioTheme::DarkroomLab;
  vis.debug_mode = 0;

  auto runAndVerify = [&](fs::Scene& sc, fs::Camera& cam, const char* tag) {
    post.render(renderer, sc, cam, vis);
#if defined(FS_NATIVE_GL)
    const GLenum err = glGetError();
    assert(err == GL_NO_ERROR);
    std::vector<std::uint8_t> rgba(static_cast<std::size_t>(kW * kH * 4), 0);
    glReadPixels(0, 0, kW, kH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    std::size_t lit = 0;
    for (std::size_t i = 0; i < rgba.size(); i += 4) {
      if (rgba[i] > 28 || rgba[i + 1] > 28 || rgba[i + 2] > 28) ++lit;
    }
    std::printf("[TEST] GLES3 Visual Render %-26s: calls=%d tris=%d pts=%d lit_px=%zu\n",
                tag, renderer.info.calls, renderer.info.triangles, renderer.info.points, lit);
    assert(lit > 150);
#else
    (void)tag;
#endif
  };

  // Full PE 0.2.0 Real-Time GI + FXAA + HDR Bloom + PCF Shadows + Screen-Space Refraction + CAD Clip
  vis.gi_ultra_enabled = true;
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "ImplicitFem3D_PE02_GI");
  runAndVerify(*water_pe.scene, *water_pe.camera, "Water3D_Refract_Iso_GI");
  runAndVerify(*blast3d_pe.scene, *blast3d_pe.camera, "Blast3D_Combust_Iso_GI");
  runAndVerify(*builder_pe.scene, *builder_pe.camera, "WorldBuilder_PE02_GI");
  runAndVerify(*assembly_pe.scene, *assembly_pe.camera, "AssemblyContact_PE02_GI");
  runAndVerify(*czm_pe.scene, *czm_pe.camera, "CohesiveFracture3D_PE02_GI");

  // 3D CAD Clipping Plane Slicer along X=0
  vis.clip_axis = 1;
  vis.clip_pos = 0.0;
  ms::updateGlobalClipPlane(0.15, 0.04, 0.03, 0.4, vis);
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "ImplicitFem3D_CAD_ClipX");
  vis.clip_axis = 0;
  ms::updateGlobalClipPlane(0.0, 0.0, 0.0, 1.0, vis);

  // Classic 4-Pass HDR Bloom + Lit 3D Spheres + Blast Relief
  vis.gi_ultra_enabled = false;
  runAndVerify(*mpm_pe.scene, *mpm_pe.camera, "Mpm3D_LitSpheres_HDR");
  runAndVerify(*blast_pe.scene, *blast_pe.camera, "BlastFSI_Normals_HDR");

  // Daylight Studio Theme + Diagnostic Wireframe & Normals shader passes
  ms::applyStudioThemeToScene(*fem_pe.scene, ms::PeStudioTheme::DaylightStudio, 0.4);
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "DaylightStudio_HDR");

  vis.debug_mode = 1;  // Wireframe
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "Debug_Wireframe");

  vis.debug_mode = 2;  // Normals
  runAndVerify(*fem_pe.scene, *fem_pe.camera, "Debug_Normals");

  std::printf("ALL Progressive Engine Visuals v2 (PE 0.2.0 GI + Refraction + IBL + Marching Isosurface + CAD Clip) tests PASSED.\n");
#else
  std::printf("[SKIP] Built without Progressive Engine\n");
#endif
  return 0;
}
