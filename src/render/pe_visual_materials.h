// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <memory>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/engine.h"
#include "engine/renderer.h"
#endif

namespace ms {

/// Studio lighting / backdrop preset for Progressive Engine 3D rendering.
enum class PeStudioTheme : std::uint8_t {
  DarkroomLab = 0,    // Deep obsidian engineering lab maximizing incandescent & stress contrast
  DaylightStudio = 1, // Bright soft architectural studio showcasing shadows & surface textures
  BlueprintCad = 2,   // Technical navy CAD blueprint with high-visibility cyan/amber accents
};

/// Real-time 3D viewport visual quality and diagnostic shader settings.
struct PeVisualSettings {
  bool bloom_enabled = true;
  bool shadows_enabled = true;
  bool turntable_enabled = false;
  PeStudioTheme theme = PeStudioTheme::DarkroomLab;
  int debug_mode = 0;            // 0=Shaded PBR, 1=Wireframe, 2=Normals, 3=Depth
  double exposure = 1.12;
  double bloom_strength = 0.42;
  double bloom_threshold = 0.78;
};

#if MS_HAS_PROGRESSIVE_ENGINE

/// Cached deterministic procedural 128x128 PBR surface textures (zero external files).
[[nodiscard]] fs::TexturePtr proceduralBrushedMetalTexture();
[[nodiscard]] fs::TexturePtr proceduralConcreteMasonryTexture();
[[nodiscard]] fs::TexturePtr proceduralTimberGrainTexture();
[[nodiscard]] fs::TexturePtr proceduralLabFloorTexture();

/// Creates a custom GLSL ES 3.00 ray-traced lit 3D sphere-impostor + HDR incandescent glow
/// material for `fs::Points` clouds (replaces flat square GL_POINTS across MPM, Maxwell, MD, sparks).
[[nodiscard]] fs::MaterialPtr createLitSphereParticlesMaterial(
    double point_size_px = 9.0,
    double emissive_boost = 1.45,
    const char* name = "lit_sphere_particles");

/// Configures a balanced 3-point engineering studio rig (key shadow sun, sky/ground hemisphere,
/// metallic rim fill light, and subtle atmospheric depth fog) scaled to `scene_radius`.
void setupStudioLightingRig(
    fs::Scene& scene,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    bool enable_shadows = true);

/// Applies the selected `PeStudioTheme` background & fog palette cleanly to an existing scene.
void applyStudioThemeToScene(fs::Scene& scene, PeStudioTheme theme, double scene_radius);

/// Multi-pass GPU HDR Post-Processing pipeline built on `fs::RenderTarget` (RGBA16F) and
/// `fs::Renderer::renderFullscreen`:
///   1. Render active 3D scene into full-resolution HDR `scene_rt` (linear lighting + PCF shadows)
///   2. Bright-pass threshold + 9-tap horizontal Gaussian blur into half-res HDR `bloom_a`
///   3. 9-tap vertical Gaussian blur into half-res HDR `bloom_b`
///   4. Composite HDR scene + optical bloom + ACES Filmic tone mapping + subtle vignette + micro-dither -> screen
class PePostProcessPipeline {
 public:
  PePostProcessPipeline() = default;

  void ensureSize(int width, int height);
  void render(
      fs::Renderer& renderer,
      fs::Scene& scene,
      fs::Camera& camera,
      const PeVisualSettings& settings);

  [[nodiscard]] bool initialized() const noexcept { return initialized_; }
  [[nodiscard]] int width() const noexcept { return width_; }
  [[nodiscard]] int height() const noexcept { return height_; }

 private:
  void initMaterials();

  bool initialized_ = false;
  int width_ = 0;
  int height_ = 0;

  fs::RenderTargetPtr scene_rt_;
  fs::RenderTargetPtr bloom_a_;
  fs::RenderTargetPtr bloom_b_;

  fs::MaterialPtr bright_h_mat_;
  fs::MaterialPtr blur_v_mat_;
  fs::MaterialPtr composite_mat_;

  fs::UniformPtr u_scene_tex_;
  fs::UniformPtr u_bloom_a_tex_;
  fs::UniformPtr u_bloom_b_tex_;
  fs::UniformPtr u_texel_size_;
  fs::UniformPtr u_threshold_;
  fs::UniformPtr u_bloom_strength_;
  fs::UniformPtr u_exposure_;
  fs::UniformPtr u_vignette_;
};

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
