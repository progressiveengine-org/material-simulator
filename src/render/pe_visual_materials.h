// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "engine/engine.h"
#include "engine/lighting_gi.h"
#include "engine/renderer.h"
#endif

namespace ms {

/// Studio lighting / backdrop preset for Progressive Engine 3D rendering.
enum class PeStudioTheme : std::uint8_t {
  DarkroomLab = 0,    // Deep obsidian engineering lab maximizing incandescent & stress contrast
  DaylightStudio = 1, // Bright soft architectural studio showcasing shadows & surface textures
  BlueprintCad = 2,   // Technical navy CAD blueprint with high-visibility cyan/amber accents
};

/// Real-time 3D viewport visual quality, PE 0.2.0 GI, CAD slicing, and diagnostic shader settings.
struct PeVisualSettings {
  bool bloom_enabled = true;
  bool gi_ultra_enabled = true;   // Progressive Engine 0.2.0 real-time GTAO + SSGI + FXAA + HDR Bloom
  bool shadows_enabled = true;
  bool turntable_enabled = false;
  bool smooth_isosurface = false; // Toggle 3D Marching Isosurface surface mesh on fluid/MPM clouds
  PeStudioTheme theme = PeStudioTheme::DarkroomLab;
  int debug_mode = 0;             // 0=PBR, 1..3=Diag, 4..9=Optics/Planck, 10=X-Ray, 11=RT-vs-Exact, 12=PBR4 Split, 13=Sensor Probes
  bool cad_quad_view = false;     // 4-View Orthographic CAD Split (Perspective + Top + Front + Side)
  double exposure = 1.12;
  double bloom_strength = 0.42;
  double bloom_threshold = 0.78;
  double ao_strength = 0.78;      // PE 0.2.0 GTAO/SSAO ambient occlusion intensity
  int camera_mode = 0;            // 0=Orbit, 1=Bullet/Vehicle Follow-Cam, 2=Cutaway Side, 3=Top Blueprint
  double time_scale = 1.0;        // Slow-Mo time dilation [0.001x .. 4.0x]

  // Engineering CAD 3D Clipping Plane Slicer
  int clip_axis = 0;              // 0=Off, 1=X, 2=Y, 3=Z
  double clip_pos = 0.0;          // Normalized position in [-1.0, +1.0] across scene radius
  bool clip_invert = false;       // Flip which half-space is discarded
};

#if MS_HAS_PROGRESSIVE_ENGINE

/// Cached deterministic procedural 128x128 PBR surface textures (zero external files).
[[nodiscard]] fs::TexturePtr proceduralBrushedMetalTexture();
[[nodiscard]] fs::TexturePtr proceduralConcreteMasonryTexture();
[[nodiscard]] fs::TexturePtr proceduralTimberGrainTexture();
[[nodiscard]] fs::TexturePtr proceduralLabFloorTexture();
[[nodiscard]] fs::TexturePtr proceduralAsphaltAggregateTexture();
[[nodiscard]] fs::TexturePtr proceduralCarbonFiberTexture();
[[nodiscard]] fs::TexturePtr proceduralMilledMetalTexture();
[[nodiscard]] fs::TexturePtr proceduralGlassMicrocrackTexture();
[[nodiscard]] fs::TexturePtr proceduralScorchSootDecalTexture();
[[nodiscard]] fs::TexturePtr proceduralWetIceReflectionTexture();
[[nodiscard]] fs::TexturePtr proceduralRebarConcreteTexture();
[[nodiscard]] fs::TexturePtr proceduralCrashTestWallTexture();
[[nodiscard]] fs::TexturePtr proceduralKasselTransitPosterTexture();
[[nodiscard]] fs::TexturePtr proceduralKasselLandscapePosterTexture();
[[nodiscard]] fs::TexturePtr proceduralDfiDepartureLedTexture();
[[nodiscard]] fs::TexturePtr proceduralKasselStreetBackdropTexture();
[[nodiscard]] fs::TexturePtr proceduralFrenchWwiCamoTexture();
[[nodiscard]] fs::TexturePtr proceduralRedClayBrickTexture();
[[nodiscard]] fs::TexturePtr proceduralProvingGroundEarthTexture();
[[nodiscard]] fs::TexturePtr proceduralPrecastPanelTexture();
[[nodiscard]] fs::TexturePtr proceduralCourtyardAsphaltTexture();
[[nodiscard]] fs::TexturePtr proceduralInteriorRoomWallTexture();
[[nodiscard]] fs::TexturePtr proceduralUrbanLawnGrassTexture();
[[nodiscard]] fs::TexturePtr proceduralDaylightCloudSkyTexture();
[[nodiscard]] fs::TexturePtr proceduralDistantBlockFacadeTexture();
[[nodiscard]] fs::TexturePtr proceduralGdrPlattenbauTexture();
[[nodiscard]] fs::TexturePtr proceduralGdrInteriorRoomTexture();
[[nodiscard]] fs::TexturePtr proceduralDemolitionFalloutDecalTexture();
[[nodiscard]] fs::TexturePtr proceduralWindowSkyReflectionTexture(bool warm_lit = false, bool glass_block = false);
[[nodiscard]] fs::TexturePtr proceduralTreeFoliageCardTexture();

/// Architectural Per-Pixel PBR Micro-Relief (Mikkelsen Surface-Gradient Normal Bump + Contact Crevice AO +
/// Weathering / Dynamic Concrete Fracture Cracks + Daylight Cook-Torrance Fresnel Sky Reflection + CAD Clip).
[[nodiscard]] fs::ShaderPatchPtr createArchitecturalPbrPatch(
    double bump_strength = 0.55,
    double roughness = 0.82,
    double ao_crevice = 0.45,
    double sky_refl = 0.14,
    double fracture_damage = 0.0);

/// Photorealistic Animated Flowing River Water Material (GLSL ES 3.00):
/// Multi-octave flowing ripples, Schlick Fresnel golden-hour sky & cloud reflections,
/// dazzling sun glitter path, Beer-Lambert deep emerald-teal absorption & shore/pier foam wakes!
[[nodiscard]] fs::MaterialPtr createRealisticRiverWaterMaterial(
    double half_span_m = 24.0,
    double flow_speed = 1.0,
    const char* name = "realistic_river_water");

/// Procedural 256x256 Paved 2-Lane Bridge Asphalt Roadway Deck Texture (lane stripes, wheel wear & aggregate).
[[nodiscard]] fs::TexturePtr proceduralBridgeRoadwayDeckTexture();

/// Procedural 256x256 Stratified Rocky Canyon Cliff & Alpine Granite Texture.
[[nodiscard]] fs::TexturePtr proceduralCanyonCliffRockTexture();

/// Procedural 128x128 Alpha-Feathered Concentric White-Water River Impact Ripple Ring Texture.
[[nodiscard]] fs::TexturePtr proceduralWaterRippleRingTexture();

/// Procedural 128x128 Crisp Serrated Leaf-Twig Cluster RGBA Texture (for torn leaves & flying branches!).
[[nodiscard]] fs::TexturePtr proceduralTornLeafClusterTexture();

/// Procedural 256x256 Dark Anodized Thorlabs Optical Breadboard Texture (16x16 countersunk M6 hole grid).
[[nodiscard]] fs::TexturePtr proceduralOpticalBreadboardTexture();

/// Procedural 256x256 Lathe-Spun & Fine Satin-Brushed Metal Plate Texture (for Chladni acoustic plates).
[[nodiscard]] fs::TexturePtr proceduralSpunMetalPlateTexture();

/// Procedural 256x256 Helical Wound Enameled Magnet-Wire Copper Coil Texture (for acoustic voice-coil drivers).
[[nodiscard]] fs::TexturePtr proceduralHelicalCopperCoilTexture();

/// DriveSim High+ Tree Blast-Wave GPU Vertex Bending + Outer-Limb Flagging + Mid-Trunk Snap Clip
/// + Progressive Branch Shearing + Leaf-Card Defoliation + Thermal Flash Scorch + DriveSim FOLIAGE_WRAP!
struct DriveSimBlastTreePatchHandles {
  fs::ShaderPatchPtr patch;
  fs::UniformPtr u_blast_a;  // (local_dir_x, local_dir_z, bend_rad, whip_rad)
  fs::UniformPtr u_blast_b;  // (y_min, inv_height, flutter_amp, time_s)
  fs::UniformPtr u_blast_c;  // (snap_h_or_neg1, is_upper_01, leaf_keep_01, scorch_01)
  fs::UniformPtr u_blast_d;  // (branch_keep_01, is_branch_01, trunk_cx, trunk_cz)
};
[[nodiscard]] DriveSimBlastTreePatchHandles createDriveSimBlastTreePatch(
    bool is_foliage,
    bool is_branch = false);

/// Translucent Fresnel-Rimmed Hemispherical Mach Shockwave Compression Dome Material (GLSL ES 3.00).
[[nodiscard]] fs::MaterialPtr createBlastShockwaveShellMaterial(
    fs::UniformPtr& out_intensity,
    const char* name = "blast_mach_shockwave_shell");

/// Volumetric Turbulent Boiling Cauliflower Blast Fireball & Soot-Crusted Smoke Material (GLSL ES 3.00).
[[nodiscard]] fs::MaterialPtr createVolumetricBlastFireballMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_heat,
    const char* name = "volumetric_blast_fireball");

/// Advancing East-to-West Supersonic Mach-Stem Atmospheric Condensation Wall & Ground Dust Skirt (GLSL ES 3.00).
[[nodiscard]] fs::MaterialPtr createEastMachWallMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_intensity,
    const char* name = "east_mach_wavefront_wall");

/// Soft Atmospheric Distant East Detonation Horizon Flash & Rising Dust Haze Veil (NO hard sphere edge!).
[[nodiscard]] fs::MaterialPtr createEastHorizonAtmosphereMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_heat,
    const char* name = "east_horizon_atmosphere_veil");

/// PBR 4.0 Multi-Channel Surface Damage, Scorch/Burn & Wet/Ice Fresnel Decal ShaderPatch.
[[nodiscard]] fs::ShaderPatchPtr createPbr4DamageDecalPatch(
    double crack_damage = 0.0,
    double scorch_heat = 0.0,
    double wetness_01 = 0.0);

/// PBR 4.0 Volumetric Smoke / Dust / Fire Plume Particle Material.
[[nodiscard]] fs::MaterialPtr createVolumetricPlumeMaterial(
    double point_size_px = 18.0,
    bool fiery = false,
    const char* name = "pbr4_volumetric_plume");

/// Global shared viewport vertical pixel-scale uniform (`buffer_height / 560.0`) so `GL_POINTS`
/// keep identical physical millimeter diameter across 1x, 2x SSAA, and 4K UHD (3840x2160) renders!
[[nodiscard]] fs::UniformPtr sharedViewportPixelScaleUniform();
void updateViewportPixelScale(int buffer_height) noexcept;

/// True Black-Curtain Macro Studio Anisotropic Metal ShaderPatch:
/// - Pitch-black overhead studio ceiling (eliminates white glare hotspots in overhead zenithal views!)
/// - Crisp low-elevation side photography softbox strip reflectors (carves CNC bevels & ribbed fins)
/// - Optional world-space radial lathe-spun anisotropic GGX sheen (rotating butterfly reflection on spun brass!)
[[nodiscard]] fs::ShaderPatchPtr createStudioAnisoMetalPatch(
    double metalness = 0.72,
    double roughness = 0.28,
    double radial_aniso = 0.0,
    double bump_scale = 0.16);
/// Global shared 3D CAD clipping-plane uniform (`vec4(nx, ny, nz, d)` where `dot(p, n) + d > 0` discards).
/// Set to `(0,0,0,0)` when clipping is disabled.
[[nodiscard]] fs::UniformPtr sharedClipPlaneUniform();

/// Updates `sharedClipPlaneUniform()` from active scene center, radius, and `PeVisualSettings`.
void updateGlobalClipPlane(
    double cx,
    double cy,
    double cz,
    double scene_radius,
    const PeVisualSettings& settings);

/// Shared `ShaderPatch` injecting world-space 3D CAD clipping plane, procedural studio IBL
/// environment reflections (Schlick Fresnel), and `dFdx/dFdy` procedural micro-scratch / fracture bump
/// onto standard `fs::phong()` / `fs::lambert()` meshes.
[[nodiscard]] fs::ShaderPatchPtr createMetallicIblBumpPatch(
    double metalness = 0.75,
    double roughness = 0.28,
    double bump_scale = 0.35);

/// Cinematic PBR ShaderPatch adding Cook-Torrance GGX specular + Clearcoat lacquer lobe +
/// directional Anisotropic brushed highlights + Subsurface Scattering (SSS) wrap transmission
/// alongside universal 3D CAD clipping-plane slicing.
[[nodiscard]] fs::ShaderPatchPtr createPbrClearcoatSssPatch(
    double clearcoat = 0.65,
    double anisotropy = 0.55,
    double sss_strength = 0.25,
    double roughness = 0.22);

/// Lightweight `ShaderPatch` adding world-space 3D CAD clipping plane + orange cross-section interior
/// highlight to concrete, timber, ceramic, or FEM/CPFEM voxel meshes.
[[nodiscard]] fs::ShaderPatchPtr createClipSlicerPatch();

/// Attaches `createClipSlicerPatch()` or `createMetallicIblBumpPatch()` recursively to all eligible
/// Phong/Lambert meshes in a scene so the 3D CAD Clipping Plane works universally across every scene.
void attachUniversalCadClipPatch(fs::Scene& scene);

/// Creates a Screen-Space Refraction + Chromatic Dispersion + Fresnel + Beer-Lambert Caustic shader
/// for realistic glass shards, liquid water, ice, acrylic, and molten transparent media.
/// Uses Progressive Engine's built-in `renderer.copyColorDepth()` + `depthTexture = true`!
[[nodiscard]] fs::MaterialPtr createRefractiveGlassWaterMaterial(
    bool is_water = true,
    double ior = 1.333,
    double tint_r = 0.20,
    double tint_g = 0.72,
    double tint_b = 0.96,
    const char* name = "refractive_glass_water");

/// Physically-based Dielectric Fractured Glass Optical Shader:
/// - True Screen-Space Refraction (`renderer.copyColorDepth()`) with Cauchy RGB chromatic dispersion
/// - Schlick Fresnel (n = 1.52 soda-lime / 1.58 polycarbonate / 1.51 Gorilla) + dual studio softbox IBL
/// - Per-vertex optical channels in `color`:
///     R = TIR fracture bevel mask (silver-white internal reflection + soda-lime green cut edge + prism glint)
///     G = Hertzian pulverized white crater / frosting / polycarbonate stress-whitening scatter
///     B = Ceramic automotive black frit border mask (>0.6 = black silkscreen frit)
[[nodiscard]] fs::MaterialPtr createFracturedGlassOpticalMaterial(
    double ior = 1.52,
    double tint_r = 0.84,
    double tint_g = 0.96,
    double tint_b = 0.93,
    double edge_green = 0.55,
    const char* name = "optical_fractured_glass");

/// Creates a custom GLSL ES 3.00 ray-traced lit 3D sphere-impostor + HDR incandescent glow + CAD clip
/// material for `fs::Points` clouds (replaces flat square GL_POINTS across MPM, Maxwell, MD, sparks).
[[nodiscard]] fs::MaterialPtr createLitSphereParticlesMaterial(
    double point_size_px = 9.0,
    double emissive_boost = 1.45,
    const char* name = "lit_sphere_particles");

/// Photorealistic Macro Crystalline Silica / Quartz Sand Grain Shader for `fs::Points` clouds:
/// - Perspective distance-scaled grain radius (crisp fine dust overhead, detailed angular crystals in macro!)
/// - Temporally stable per-grain random faceted crystal silhouette & micro-normal perturbation
/// - Warm raking studio softbox key + cool fill + sharp glassy quartz specular glints + ZERO neon bloom washout!
[[nodiscard]] fs::MaterialPtr createQuartzSandGrainMaterial(
    double point_size_px = 11.2,
    const char* name = "photoreal_quartz_sand");

/// Builds velocity-stretched 3D glowing spark / ember quad ribbons from particle positions & velocities.
[[nodiscard]] fs::GeometryPtr buildMotionSparkRibbonGeometry(
    const std::vector<std::array<double, 3>>& positions,
    const std::vector<std::array<double, 3>>& velocities,
    const std::vector<std::array<double, 3>>& colors,
    double half_width_m = 0.004,
    double trail_time_s = 0.008);

/// Additive HDR glowing material for motion-stretched 3D spark ribbons & blast shock plasma.
[[nodiscard]] fs::MaterialPtr createSparkRibbonMaterial(const char* name = "hdr_spark_ribbons");

/// Builds/updates a translucent cyan CAD wireframe rectangle visualizing the active 3D Clipping Plane.
[[nodiscard]] std::shared_ptr<fs::LineSegments> createClipPlaneGizmo();
void updateClipPlaneGizmo(
    fs::LineSegments& gizmo,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    const PeVisualSettings& settings);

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

/// Multi-Pass GPU HDR & Progressive Engine 0.2.0 Real-Time GI Post-Processing Pipeline:
///   - When `gi_ultra_enabled && debug_mode == 0`: runs PE 0.2.0 `fs::LightingGiPipeline`
///     (RGBA16F HDR + Half-Res GTAO + SSGI + Contact Shadows + Bilateral Denoise + Bloom + FXAA + ACES)
///   - When `!gi_ultra_enabled && bloom_enabled && debug_mode == 0`: runs 4-pass HDR Gaussian Bloom + ACES
///   - Diagnostic shader modes (`Wireframe / Normals / Depth`) render razor-sharp directly.
class PePostProcessPipeline {
 public:
  PePostProcessPipeline() = default;

  void ensureSize(int width, int height);
  void render(
      fs::Renderer& renderer,
      fs::Scene& scene,
      fs::Camera& camera,
      const PeVisualSettings& settings);

  /// Renders a synchronized 4-View Engineering CAD Split (Perspective + Top XY + Front XZ + Side YZ)
  /// directly onto the Progressive Engine WebGL2 framebuffer via `setViewport` / `setScissor`.
  void renderQuadCadView(
      fs::Renderer& renderer,
      fs::Scene& scene,
      fs::Camera& persp_camera,
      double cx,
      double cy,
      double cz,
      double scene_radius,
      const PeVisualSettings& settings);

  [[nodiscard]] bool initialized() const noexcept { return initialized_; }
  [[nodiscard]] int width() const noexcept { return width_; }
  [[nodiscard]] int height() const noexcept { return height_; }

 private:
  void initMaterials();

  bool initialized_ = false;
  int width_ = 0;
  int height_ = 0;

  fs::LightingGiPipeline gi_pipeline_{};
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
  fs::UniformPtr u_optics_mode_;
};

#endif  // MS_HAS_PROGRESSIVE_ENGINE

}  // namespace ms
