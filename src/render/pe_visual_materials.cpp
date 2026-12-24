// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_visual_materials.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE

namespace ms {

namespace {

inline std::uint32_t hash2d(int x, int y, std::uint32_t seed) noexcept {
  std::uint32_t h = static_cast<std::uint32_t>(x * 374761393 + y * 668265263) ^ seed;
  h = (h ^ (h >> 13)) * 1274126177u;
  return h ^ (h >> 16);
}

inline double hash01(int x, int y, std::uint32_t seed) noexcept {
  return static_cast<double>(hash2d(x, y, seed) & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

inline std::uint8_t toU8(double v) noexcept {
  return static_cast<std::uint8_t>(std::clamp(std::round(v * 255.0), 0.0, 255.0));
}

fs::TexturePtr makeRepeatSrgbTexture(std::vector<std::uint8_t> rgba, int w, int h, const char* name) {
  auto tex = fs::dataTexture(std::move(rgba), w, h, fs::PixelFormat::RGBA);
  tex->name = name;
  tex->srgb = true;
  tex->wrapS = fs::Wrapping::Repeat;
  tex->wrapT = fs::Wrapping::Repeat;
  tex->minFilter = fs::Filter::LinearMipmapLinear;
  tex->magFilter = fs::Filter::Linear;
  tex->generateMipmaps = true;
  tex->anisotropy = 4;
  tex->needsUpdate();
  return tex;
}

}  // namespace

fs::TexturePtr proceduralBrushedMetalTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double row_streak = 0.86 + 0.14 * hash01(0, y, 0x1357u)
                              + 0.05 * std::sin(static_cast<double>(y) * 0.65);
      for (int x = 0; x < kS; ++x) {
        const double fine = 0.94 + 0.06 * hash01(x / 4, y, 0x2468u);
        const double sheen = 0.96 + 0.04 * std::cos(static_cast<double>(x) * 0.09817477);
        const double v = std::clamp(row_streak * fine * sheen, 0.72, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v * 0.97);
        px[o + 1] = toU8(v * 0.99);
        px[o + 2] = toU8(v);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_brushed_metal");
  }();
  return cached;
}

fs::TexturePtr proceduralConcreteMasonryTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double coarse = hash01(x / 8, y / 8, 0x51a3u);
        const double med = hash01(x / 3, y / 3, 0x9b27u);
        const double grit = hash01(x, y, 0x77c1u);
        const double pore = (grit < 0.04) ? 0.78 : 1.0;
        const double v = std::clamp((0.80 + 0.11 * coarse + 0.07 * med + 0.05 * grit) * pore, 0.65, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v);
        px[o + 1] = toU8(v * 0.985);
        px[o + 2] = toU8(v * 0.965);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_concrete_masonry");
  }();
  return cached;
}

fs::TexturePtr proceduralTimberGrainTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double fy = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double fx = static_cast<double>(x) / static_cast<double>(kS);
        const double warp = 0.06 * std::sin(fx * 6.2831853 + fy * 3.1415926)
                          + 0.025 * hash01(x / 6, y / 2, 0x3391u);
        const double ring = 0.5 + 0.5 * std::sin((fy * 11.0 + warp * 8.0) * 6.2831853);
        const double fiber = 0.93 + 0.07 * hash01(x, y / 4, 0x812au);
        const double v = std::clamp((0.76 + 0.22 * std::pow(ring, 0.65)) * fiber, 0.62, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v);
        px[o + 1] = toU8(v * 0.93);
        px[o + 2] = toU8(v * 0.84);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_timber_grain");
  }();
  return cached;
}

fs::TexturePtr proceduralLabFloorTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const bool major_seam = (x < 2 || y < 2);
        const bool sub_seam = ((x % 32) == 0 || (y % 32) == 0);
        // Subtle M6 optical-bench tapped mounting dot at tile centers
        const int dx = (x % 32) - 16;
        const int dy = (y % 32) - 16;
        const bool tap_hole = (dx * dx + dy * dy <= 4);
        double v = 0.88 + 0.05 * hash01(x / 2, y / 2, 0x4242u);
        if (major_seam) v = 1.0;
        else if (sub_seam) v = 0.95;
        else if (tap_hole) v = 0.68;
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v * 0.88);
        px[o + 1] = toU8(v * 0.94);
        px[o + 2] = toU8(v);
        px[o + 3] = 255;
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_lab_floor");
    tex->repeat.set(8.0, 8.0);
    return tex;
  }();
  return cached;
}

fs::MaterialPtr createLitSphereParticlesMaterial(
    double point_size_px,
    double emissive_boost,
    const char* name) {
  // Pure GLSL ES 3.00 Ray-Traced Lit 3D Sphere-Impostor + HDR Incandescent Glow shader
  // Uses pe_engine's standard ShaderMaterial prefix (`position`, `color`, `modelViewMatrix`, `projectionMatrix`).
  static const char* kSphereVs = R"GLSL(
uniform float uPointSize;
varying vec3 vColor;
varying float vDepthFade;

void main() {
  vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPos;
#ifdef USE_COLOR
  vColor = color;
#else
  vColor = vec3(0.65, 0.78, 0.92);
#endif
  float dist = max(0.05, -mvPos.z);
  vDepthFade = clamp(1.15 - 0.04 * dist, 0.65, 1.05);
  gl_PointSize = clamp(uPointSize, 3.0, 40.0);
}
)GLSL";

  static const char* kSphereFs = R"GLSL(
uniform float uEmissiveBoost;
varying vec3 vColor;
varying float vDepthFade;

void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  float r2 = dot(p, p);
  if (r2 > 1.0) discard;

  // Exact analytic sphere surface normal in view space
  float nz = sqrt(max(0.0, 1.0 - r2));
  vec3 N = vec3(p.x, -p.y, nz);
  vec3 V = vec3(0.0, 0.0, 1.0);

  // Studio 3-point illumination: key sun + cool rim light + sky fill + Fresnel rim specular
  vec3 Lkey = normalize(vec3(0.55, 0.72, 0.65));
  vec3 Lrim = normalize(vec3(-0.68, 0.35, 0.25));
  float ndotl = max(0.0, dot(N, Lkey));
  float rimBack = max(0.0, dot(N, Lrim)) * 0.26;
  float hemi = 0.5 + 0.5 * N.y;
  float rim = pow(clamp(1.0 - nz, 0.0, 1.0), 2.4);

  // GGX-style tight metallic specular highlight
  vec3 H = normalize(Lkey + V);
  float spec = pow(max(0.0, dot(N, H)), 36.0) * 0.58;

  // Detect hot/incandescent/emissive particles (sparks, molten steel, shock plasma, PIC beam)
  float lum = luminance(vColor);
  float heatGlow = smoothstep(0.50, 0.92, lum);

  vec3 shaded = vColor * (0.26 + 0.22 * hemi + 0.78 * ndotl)
              + vec3(0.55, 0.80, 1.0) * rimBack * (0.4 + 0.6 * vColor)
              + vec3(0.88, 0.94, 1.0) * (spec + 0.22 * rim);

  // Push incandescent core smoothly into HDR > 1.0 so the GPU HDR Bloom pass wraps it in optical glow!
  vec3 hdrCore = vColor * (1.0 + uEmissiveBoost * heatGlow * (0.55 + 0.75 * nz));
  vec3 col = mix(shaded, hdrCore, heatGlow * 0.85) * vDepthFade;

  // Soft antialiased outer sphere rim
  float edgeAlpha = 1.0 - smoothstep(0.84, 1.0, r2);
  if (edgeAlpha < 0.05) discard;

#ifdef TONE_MAPPING
  col = toneMapping(col);
#endif
  gl_FragColor = linearToOutputTexel(vec4(col, 1.0));
}
)GLSL";

  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uPointSize"] = fs::uniform(point_size_px);
  uniforms["uEmissiveBoost"] = fs::uniform(emissive_boost);

  fs::MaterialParams mp{};
  mp.vertexColors = true;
  mp.toneMapped = true;
  mp.name = name;
  return fs::shaderMaterial(kSphereVs, kSphereFs, std::move(uniforms), mp);
}

void setupStudioLightingRig(
    fs::Scene& scene,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    bool enable_shadows) {
  const double r = std::max(0.05, scene_radius);

  // 1. Soft hemisphere sky/floor bounce light
  auto hemi = fs::hemisphereLight(fs::Color(0xdcebffu), fs::Color(0x1f2733u), 0.72);
  hemi->name = "studio_hemi_light";
  scene.add(hemi);

  // 2. Primary studio key sun with tightly fitted orthographic PCF shadow frustum
  auto sun = fs::directionalLight(fs::Color(0xfff7ebu), 1.30);
  sun->name = "studio_key_sun";
  sun->position.set(cx + r * 1.45, cy + r * 2.15, cz + r * 1.55);
  sun->target = fs::make<fs::Object3D>();
  sun->target->position.set(cx, cy, cz);
  scene.add(sun->target);
  if (enable_shadows) {
    sun->castShadow = true;
    sun->shadow.mapSize.set(1024, 1024);
    sun->shadow.bias = -0.0008;
    sun->shadow.normalBias = 0.012 * std::min(1.0, r);
    const double extent = r * 1.85;
    sun->shadow.camera = fs::orthographicCamera(-extent, extent, extent, -extent, r * 0.15, r * 7.5);
  }
  scene.add(sun);

  // 3. Cool architectural rim/back light to sculpt metallic edges & specular silhouettes
  auto rim = fs::directionalLight(fs::Color(0x7cc4ffu), 0.55);
  rim->name = "studio_rim_light";
  rim->position.set(cx - r * 1.60, cy + r * 0.95, cz - r * 1.45);
  rim->target = sun->target;
  scene.add(rim);

  // Subtle depth fog matching dark lab default
  scene.fog = std::make_shared<fs::Fog>(fs::Color(0x0a0f17u), r * 3.8, r * 11.5);
}

void applyStudioThemeToScene(fs::Scene& scene, PeStudioTheme theme, double scene_radius) {
  const double r = std::max(0.05, scene_radius);
  fs::Color bg(0x0a0f17u);
  if (theme == PeStudioTheme::DaylightStudio) {
    bg = fs::Color(0xdce4eeu);
  } else if (theme == PeStudioTheme::BlueprintCad) {
    bg = fs::Color(0x0b1c36u);
  }
  scene.background = bg;
  scene.fog = std::make_shared<fs::Fog>(bg, r * 4.2, r * 12.5);
}

// ============================================================================
// Multi-Pass GPU HDR Post-Processing Pipeline (Bloom + ACES Filmic + Vignette)
// ============================================================================

void PePostProcessPipeline::initMaterials() {
  u_scene_tex_ = fs::uniform(fs::TexturePtr{});
  u_bloom_a_tex_ = fs::uniform(fs::TexturePtr{});
  u_bloom_b_tex_ = fs::uniform(fs::TexturePtr{});
  u_texel_size_ = fs::uniform(fs::Vector2(1.0 / 450.0, 1.0 / 280.0));
  u_threshold_ = fs::uniform(0.78);
  u_bloom_strength_ = fs::uniform(0.42);
  u_exposure_ = fs::uniform(1.12);
  u_vignette_ = fs::uniform(0.22);

  // Pass 2: Soft-knee HDR bright extraction + 9-tap horizontal Gaussian blur
  static const char* kBrightHFs = R"GLSL(
in vec2 vUv;
uniform sampler2D tScene;
uniform vec2 uTexelSize;
uniform float uThreshold;

vec3 extractBright(vec3 c) {
  float br = max(c.r, max(c.g, c.b));
  float knee = 0.25;
  float soft = clamp(br - uThreshold + knee, 0.0, 2.0 * knee);
  soft = (soft * soft) / max(1e-4, 4.0 * knee);
  float contrib = max(soft, br - uThreshold) / max(br, 1e-4);
  return max(vec3(0.0), c * contrib);
}

void main() {
  const float w0 = 0.227027;
  const float w1 = 0.1945946;
  const float w2 = 0.1216216;
  const float w3 = 0.054054;
  const float w4 = 0.016216;
  vec2 dx = vec2(uTexelSize.x * 1.4, 0.0);
  vec3 acc = extractBright(texture(tScene, vUv).rgb) * w0;
  acc += (extractBright(texture(tScene, vUv + dx * 1.0).rgb) + extractBright(texture(tScene, vUv - dx * 1.0).rgb)) * w1;
  acc += (extractBright(texture(tScene, vUv + dx * 2.0).rgb) + extractBright(texture(tScene, vUv - dx * 2.0).rgb)) * w2;
  acc += (extractBright(texture(tScene, vUv + dx * 3.0).rgb) + extractBright(texture(tScene, vUv - dx * 3.0).rgb)) * w3;
  acc += (extractBright(texture(tScene, vUv + dx * 4.0).rgb) + extractBright(texture(tScene, vUv - dx * 4.0).rgb)) * w4;
  gl_FragColor = vec4(acc, 1.0);
}
)GLSL";

  // Pass 3: 9-tap vertical Gaussian blur
  static const char* kBlurVFs = R"GLSL(
in vec2 vUv;
uniform sampler2D tBloomA;
uniform vec2 uTexelSize;

void main() {
  const float w0 = 0.227027;
  const float w1 = 0.1945946;
  const float w2 = 0.1216216;
  const float w3 = 0.054054;
  const float w4 = 0.016216;
  vec2 dy = vec2(0.0, uTexelSize.y * 1.4);
  vec3 acc = texture(tBloomA, vUv).rgb * w0;
  acc += (texture(tBloomA, vUv + dy * 1.0).rgb + texture(tBloomA, vUv - dy * 1.0).rgb) * w1;
  acc += (texture(tBloomA, vUv + dy * 2.0).rgb + texture(tBloomA, vUv - dy * 2.0).rgb) * w2;
  acc += (texture(tBloomA, vUv + dy * 3.0).rgb + texture(tBloomA, vUv - dy * 3.0).rgb) * w3;
  acc += (texture(tBloomA, vUv + dy * 4.0).rgb + texture(tBloomA, vUv - dy * 4.0).rgb) * w4;
  gl_FragColor = vec4(acc, 1.0);
}
)GLSL";

  // Pass 4: HDR Bloom Composite + ACES Filmic Tone Mapping + Optical Vignette + Anti-Banding Dither + sRGB OETF
  static const char* kCompositeFs = R"GLSL(
in vec2 vUv;
uniform sampler2D tScene;
uniform sampler2D tBloomB;
uniform float uBloomStrength;
uniform float uExposure;
uniform float uVignette;

vec3 acesFilmic(vec3 x) {
  const float a = 2.51;
  const float b = 0.03;
  const float c = 2.43;
  const float d = 0.59;
  const float e = 0.14;
  return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 linearToSrgb(vec3 c) {
  vec3 lo = c * 12.92;
  vec3 hi = 1.055 * pow(max(c, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
  return mix(lo, hi, step(vec3(0.0031308), c));
}

void main() {
  vec3 hdr = texture(tScene, vUv).rgb + uBloomStrength * texture(tBloomB, vUv).rgb;
  hdr *= uExposure;

  // Subtle studio optical lens vignette
  vec2 centered = vUv * 2.0 - 1.0;
  float vig = 1.0 - uVignette * dot(centered, centered) * 0.42;
  hdr *= clamp(vig, 0.72, 1.0);

  vec3 mapped = acesFilmic(hdr);
  vec3 srgb = linearToSrgb(mapped);

  // Subtle 1-LSB triangular noise micro-dither eliminates dark studio gradient banding
  float n = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
  srgb = clamp(srgb + (n - 0.5) / 255.0, 0.0, 1.0);
  gl_FragColor = vec4(srgb, 1.0);
}
)GLSL";

  fs::MaterialParams mp{};
  mp.depthTest = false;
  mp.depthWrite = false;
  mp.blending = fs::Blending::None;
  mp.toneMapped = false;

  mp.name = "pe_post_bright_h";
  bright_h_mat_ = fs::shaderMaterial("", kBrightHFs, {
      {"tScene", u_scene_tex_},
      {"uTexelSize", u_texel_size_},
      {"uThreshold", u_threshold_},
  }, mp);

  mp.name = "pe_post_blur_v";
  blur_v_mat_ = fs::shaderMaterial("", kBlurVFs, {
      {"tBloomA", u_bloom_a_tex_},
      {"uTexelSize", u_texel_size_},
  }, mp);

  mp.name = "pe_post_composite";
  composite_mat_ = fs::shaderMaterial("", kCompositeFs, {
      {"tScene", u_scene_tex_},
      {"tBloomB", u_bloom_b_tex_},
      {"uBloomStrength", u_bloom_strength_},
      {"uExposure", u_exposure_},
      {"uVignette", u_vignette_},
  }, mp);

  initialized_ = true;
}

void PePostProcessPipeline::ensureSize(int width, int height) {
  const int w = std::clamp(width, 64, 2048);
  const int h = std::clamp(height, 64, 2048);
  if (!initialized_) initMaterials();
  if (w == width_ && h == height_ && scene_rt_ && bloom_a_ && bloom_b_) return;

  width_ = w;
  height_ = h;
  const int bw = std::max(32, w / 2);
  const int bh = std::max(32, h / 2);

  scene_rt_ = fs::make<fs::RenderTarget>(w, h, true, 1);
  scene_rt_->halfFloat = true;
  scene_rt_->texture->minFilter = fs::Filter::Linear;
  scene_rt_->texture->magFilter = fs::Filter::Linear;

  bloom_a_ = fs::make<fs::RenderTarget>(bw, bh, false, 1);
  bloom_a_->halfFloat = true;
  bloom_a_->texture->minFilter = fs::Filter::Linear;
  bloom_a_->texture->magFilter = fs::Filter::Linear;

  bloom_b_ = fs::make<fs::RenderTarget>(bw, bh, false, 1);
  bloom_b_->halfFloat = true;
  bloom_b_->texture->minFilter = fs::Filter::Linear;
  bloom_b_->texture->magFilter = fs::Filter::Linear;

  u_scene_tex_->value = scene_rt_->texture;
  u_bloom_a_tex_->value = bloom_a_->texture;
  u_bloom_b_tex_->value = bloom_b_->texture;
  u_texel_size_->value = fs::Vector2(1.0 / static_cast<double>(bw), 1.0 / static_cast<double>(bh));
}

void PePostProcessPipeline::render(
    fs::Renderer& renderer,
    fs::Scene& scene,
    fs::Camera& camera,
    const PeVisualSettings& settings) {
  renderer.shadowMap.enabled = settings.shadows_enabled;
  renderer.toneMappingExposure = std::clamp(settings.exposure, 0.5, 2.2);

  // Map diagnostic shader mode directly to Progressive Engine's built-in RenderDebugMode
  switch (settings.debug_mode) {
    case 1: renderer.debug.mode = fs::RenderDebugMode::Wireframe; break;
    case 2: renderer.debug.mode = fs::RenderDebugMode::Normals; break;
    case 3: renderer.debug.mode = fs::RenderDebugMode::Depth; break;
    default: renderer.debug.mode = fs::RenderDebugMode::Off; break;
  }

  // Diagnostic shader modes bypass bloom so wireframe/normals/depth stay razor-sharp
  if (!settings.bloom_enabled || settings.debug_mode != 0) {
    renderer.toneMapping = (settings.debug_mode == 0);
    renderer.setRenderTarget(nullptr);
    renderer.render(scene, camera);
    return;
  }

  ensureSize(renderer.bufferWidth(), renderer.bufferHeight());

  // Pass 1: Render linear HDR scene into offscreen RGBA16F target (toneMapping off here; applied in composite!)
  renderer.toneMapping = false;
  renderer.setRenderTarget(scene_rt_);
  renderer.render(scene, camera);

  // Pass 2 & 3: Separable half-resolution HDR bright-pass + Gaussian bloom blur
  u_threshold_->value = std::clamp(settings.bloom_threshold, 0.35, 1.5);
  u_bloom_strength_->value = std::clamp(settings.bloom_strength, 0.0, 1.2);
  u_exposure_->value = std::clamp(settings.exposure, 0.5, 2.2);
  u_vignette_->value = (settings.theme == PeStudioTheme::DaylightStudio) ? 0.08 : 0.24;

  renderer.renderFullscreen(bright_h_mat_, bloom_a_);
  renderer.renderFullscreen(blur_v_mat_, bloom_b_);

  // Pass 4: Composite HDR scene + bloom + ACES Filmic tone mapping + sRGB onto screen framebuffer
  renderer.renderFullscreen(composite_mat_, nullptr);
  renderer.setRenderTarget(nullptr);
}

}  // namespace ms

#endif  // MS_HAS_PROGRESSIVE_ENGINE
