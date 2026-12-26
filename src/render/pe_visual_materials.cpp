// SPDX-License-Identifier: AGPL-3.0-only
#include "render/pe_visual_materials.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#if MS_HAS_PROGRESSIVE_ENGINE

namespace ms {

namespace {

inline std::uint32_t hash2d(int x, int y, std::uint32_t seed) noexcept {
  std::uint32_t h = ((static_cast<std::uint32_t>(x) * 374761393u) +
                     (static_cast<std::uint32_t>(y) * 668265263u)) ^ seed;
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

fs::RenderTargetPtr& sharedRefractionTarget() {
  static fs::RenderTargetPtr rt;
  return rt;
}

}  // namespace

fs::UniformPtr sharedClipPlaneUniform() {
  static fs::UniformPtr u = fs::uniform(fs::Vector4(0.0, 0.0, 0.0, 0.0));
  return u;
}

fs::UniformPtr sharedViewportPixelScaleUniform() {
  static fs::UniformPtr u = fs::uniform(1.0);
  return u;
}

void updateViewportPixelScale(int buffer_height) noexcept {
  const double scale = std::clamp(static_cast<double>(std::max(120, buffer_height)) / 560.0, 0.5, 4.5);
  sharedViewportPixelScaleUniform()->value = scale;
}

void updateGlobalClipPlane(
    double cx,
    double cy,
    double cz,
    double scene_radius,
    const PeVisualSettings& settings) {
  auto u = sharedClipPlaneUniform();
  if (settings.clip_axis <= 0 || settings.clip_axis > 3) {
    u->value = fs::Vector4(0.0, 0.0, 0.0, 0.0);
    return;
  }
  const double sign = settings.clip_invert ? -1.0 : 1.0;
  const double r = std::max(0.02, scene_radius * 0.65);
  const double offset = std::clamp(settings.clip_pos, -1.0, 1.0) * r;
  double nx = 0.0, ny = 0.0, nz = 0.0;
  double plane_coord = 0.0;
  if (settings.clip_axis == 1) {
    nx = sign;
    plane_coord = cx + offset;
  } else if (settings.clip_axis == 2) {
    ny = sign;
    plane_coord = cy + offset;
  } else {
    nz = sign;
    plane_coord = cz + offset;
  }
  // Discard where dot(worldPos, n) + d > 0 -> d = -sign * plane_coord
  u->value = fs::Vector4(nx, ny, nz, -sign * plane_coord);
}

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

fs::TexturePtr proceduralOpticalBreadboardTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 512;
    constexpr int kGrid = 24;  // 24x24 precision circular countersunk M6 mounting holes on 1:1 optical breadboard!
    const double cell = static_cast<double>(kS) / static_cast<double>(kGrid);
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    auto smooth = [](double e0, double e1, double x) noexcept -> double {
      const double t = std::clamp((x - e0) / std::max(1e-6, e1 - e0), 0.0, 1.0);
      return t * t * (3.0 - 2.0 * t);
    };
    for (int y = 0; y < kS; ++y) {
      const double brush = 0.91 + 0.06 * hash01(0, y, 0x41B2u) + 0.02 * std::sin(static_cast<double>(y) * 0.42);
      const double fy = std::fmod(static_cast<double>(y) + 0.5, cell) - 0.5 * cell;
      for (int x = 0; x < kS; ++x) {
        const double fx = std::fmod(static_cast<double>(x) + 0.5, cell) - 0.5 * cell;
        const double r = std::hypot(fx, fy);
        const double grain = 0.96 + 0.04 * hash01(x / 2, y, 0x7E19u);
        double v = brush * grain * 0.80;
        // Perfectly circular anti-aliased M6 threaded bore + subtle 45-deg machined metallic chamfer ring!
        const double bore_t = smooth(2.5, 3.3, r);
        const double bevel_ring = smooth(2.9, 3.6, r) * (1.0 - smooth(3.9, 4.7, r));
        const double dir_glint = (fx + fy < 0.0) ? 1.24 : 0.78;
        v = v * (0.14 + 0.86 * bore_t) + 0.24 * bevel_ring * dir_glint;
        v = std::clamp(v, 0.08, 0.96);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v * 0.94);
        px[o + 1] = toU8(v * 0.97);
        px[o + 2] = toU8(v * 1.00);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_optical_breadboard_m6_512");
  }();
  return cached;
}

fs::TexturePtr proceduralSpunMetalPlateTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    const double mid = 0.5 * static_cast<double>(kS - 1);
    for (int y = 0; y < kS; ++y) {
      const double dy = static_cast<double>(y) - mid;
      for (int x = 0; x < kS; ++x) {
        const double dx = static_cast<double>(x) - mid;
        const double r = std::hypot(dx, dy);
        const double ang = std::atan2(dy, dx);
        // Fine concentric lathe-spun turning grooves + subtle directional anisotropic butterfly sheen!
        const int r_bin = static_cast<int>(r * 1.6);
        const double groove = 0.92 + 0.055 * hash01(r_bin, 3, 0xA8C3u) + 0.025 * std::sin(r * 1.85);
        const double aniso_fan = 0.95 + 0.05 * std::cos(2.0 * ang - 0.85);
        const double fine = 0.97 + 0.03 * hash01(x, y, 0x55E1u);
        const double v = std::clamp(groove * aniso_fan * fine, 0.80, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v);
        px[o + 1] = toU8(v * 0.995);
        px[o + 2] = toU8(v * 0.985);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_spun_metal_plate");
  }();
  return cached;
}

fs::TexturePtr proceduralHelicalCopperCoilTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    constexpr double kTurns = 44.0;
    for (int y = 0; y < kS; ++y) {
      const double fy = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double fx = static_cast<double>(x) / static_cast<double>(kS);
        // Tightly wound helical 22 AWG enameled copper magnet wire strands with specular crest & dark groove
        const double phase = std::fmod((fy + fx * (1.0 / kTurns)) * kTurns, 1.0);
        const double strand = std::sin(3.141592653589793 * phase);
        const double highlight = std::pow(std::max(0.0, strand), 4.0);
        const double micro = 0.94 + 0.06 * hash01(x / 2, static_cast<int>(fy * kTurns), 0xC091u);
        const double v = std::clamp((0.28 + 0.60 * strand + 0.26 * highlight) * micro, 0.14, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(std::min(1.0, v * 1.04));
        px[o + 1] = toU8(v * 0.72);
        px[o + 2] = toU8(v * 0.42);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_helical_copper_coil");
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

fs::TexturePtr proceduralAsphaltAggregateTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double stone = hash01(x / 3, y / 3, 0x714au);
        const double fine = hash01(x, y, 0x9931u);
        const double v = (stone > 0.84) ? (0.42 + 0.24 * fine) : (0.14 + 0.12 * stone + 0.06 * fine);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(v);
        px[o + 1] = toU8(v * 1.01);
        px[o + 2] = toU8(v * 1.04);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_asphalt_aggregate");
  }();
  return cached;
}

fs::TexturePtr proceduralCarbonFiberTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        // 2x2 twill carbon weave pattern
        const int cell = ((x / 4) + (y / 4)) % 4;
        const bool warp = (cell < 2);
        const double sheen = warp ? (0.24 + 0.16 * std::sin((x % 4) * 0.785)) : (0.12 + 0.10 * std::sin((y % 4) * 0.785));
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(sheen * 0.96);
        px[o + 1] = toU8(sheen);
        px[o + 2] = toU8(sheen * 1.08);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_carbon_fiber_twill");
  }();
  return cached;
}

fs::TexturePtr proceduralMilledMetalTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        // Concentric CNC face-mill scallop arc marks
        const double dx = static_cast<double>(x - 64);
        const double dy = static_cast<double>(y - 64);
        const double r = std::hypot(dx, dy);
        const double arc = 0.85 + 0.11 * std::sin(r * 1.15) + 0.04 * hash01(x, y, 0x3a21u);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(arc * 0.96);
        px[o + 1] = toU8(arc * 0.98);
        px[o + 2] = toU8(arc);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_cnc_milled_metal");
  }();
  return cached;
}

fs::TexturePtr proceduralGlassMicrocrackTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double dx = static_cast<double>(x - 64);
        const double dy = static_cast<double>(y - 64);
        const double r = std::max(1.0, std::hypot(dx, dy));
        const double ang = std::atan2(dy, dx);
        const double radial = std::abs(std::sin(ang * 9.0 + 0.04 * r));
        const double ring = std::abs(std::sin(r * 0.42 + hash01(x / 4, y / 4, 0x91e3u)));
        const bool crack = (radial < 0.06 && r > 6.0) || (ring < 0.05 && r > 14.0);
        const double base = crack ? 0.98 : (0.76 + 0.08 * hash01(x, y, 0x17b9u));
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(crack ? 0.95 : base * 0.78);
        px[o + 1] = toU8(crack ? 0.98 : base * 0.92);
        px[o + 2] = toU8(crack ? 1.00 : base);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_glass_microcrack");
  }();
  return cached;
}

fs::TexturePtr proceduralScorchSootDecalTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 0);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double dx = static_cast<double>(x - 64) / 64.0;
        const double dy = static_cast<double>(y - 64) / 64.0;
        const double r = std::hypot(dx, dy);
        const double ang = std::atan2(dy, dx);
        // Organic blast-soot tendrils radiating outward from turret opening, fading smoothly to zero at r >= 0.96!
        const double rays = 0.5 + 0.5 * std::sin(ang * 9.0 + 0.7) * std::cos(ang * 5.0 - 0.4);
        const double n = hash01(x / 3, y / 3, 0x7711u);
        const double edge = std::clamp((0.94 - r + 0.14 * rays + 0.08 * (n - 0.5)) / 0.58, 0.0, 1.0);
        const double alpha = (r < 0.96) ? (edge * edge * (0.78 + 0.22 * n)) : 0.0;
        // Charred carbon black near core -> dark brownish cordite ash toward outer plume halo
        const double shade = std::clamp(0.06 + 0.24 * r + 0.10 * n, 0.04, 0.42);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(shade * 1.08);
        px[o + 1] = toU8(shade * 0.92);
        px[o + 2] = toU8(shade * 0.78);
        px[o + 3] = toU8(alpha);
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_scorch_soot_decal");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

fs::TexturePtr proceduralWetIceReflectionTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double rip = 0.84 + 0.12 * std::sin(x * 0.22 + std::cos(y * 0.18) * 2.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(rip * 0.80);
        px[o + 1] = toU8(rip * 0.93);
        px[o + 2] = toU8(rip);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_wet_ice_reflection");
  }();
  return cached;
}

fs::TexturePtr proceduralRebarConcreteTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const bool rib = ((x % 16) < 2) || ((y % 16) < 2);
        const double g = rib ? 0.62 : (0.78 + 0.14 * hash01(x / 2, y / 2, 0x55bdu));
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = toU8(g * 0.96);
        px[o + 1] = toU8(g * 0.96);
        px[o + 2] = toU8(g * 0.98);
        px[o + 3] = 255;
      }
    }
    return makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_rebar_concrete");
  }();
  return cached;
}

fs::TexturePtr proceduralCrashTestWallTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 256;
    constexpr int kH = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    for (int y = 0; y < kH; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kH - 1);
      for (int x = 0; x < kW; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kW - 1);
        // Bright daylight sky-to-road laboratory calibration bay backdrop (high optical refraction contrast!)
        double r = 0.0, g = 0.0, b = 0.0;
        if (v < 0.44) {
          // Lower half: crisp asphalt & studio optical grid with high-contrast road lane stripes
          const double t = v / 0.44;
          r = 46.0 + 26.0 * t;
          g = 54.0 + 30.0 * t;
          b = 66.0 + 34.0 * t;
          // Perspective road lane markings visible cleanly through clear glass and distorted across shards!
          const double cx = (u - 0.5) / std::max(0.14, 1.0 - t * 0.78);
          if (std::abs(cx) < 0.022 && ((y / 14) % 2 == 0)) {
            r = 248.0; g = 212.0; b = 68.0;  // Yellow center dashed highway line
          } else if (std::abs(std::abs(cx) - 0.34) < 0.020) {
            r = 236.0; g = 244.0; b = 252.0;  // Crisp white road edge lane stripes
          }
        } else if (v < 0.475) {
          // Horizon safety calibration stripe (black & amber Euro-NCAP high-speed camera tape)
          const bool blk = (((x / 16) % 2) == 0);
          r = blk ? 24.0 : 242.0;
          g = blk ? 28.0 : 186.0;
          b = blk ? 34.0 : 28.0;
        } else {
          // Upper half: luminous architectural sky / studio lightbox gradient with subtle calibration grid
          const double t = (v - 0.475) / 0.525;
          r = 158.0 + 62.0 * (1.0 - t * 0.65);
          g = 192.0 + 48.0 * (1.0 - t * 0.45);
          b = 224.0 + 28.0 * (1.0 - t * 0.25);
          // Studio skylight window mullions for unmistakably crisp optical distortion through cracked shards!
          const bool vline = ((x % 32) <= 1);
          const bool hline = ((y % 32) <= 1);
          if (vline || hline) {
            r *= 0.68; g *= 0.72; b *= 0.78;
          }
          // Overhead bright linear softbox bar
          if (v > 0.78 && v < 0.88 && u > 0.14 && u < 0.86) {
            r = 252.0; g = 254.0; b = 255.0;
          }
        }

        // Euro-NCAP / IIHS circular quadrant fiducial targets in upper-left & upper-right corners
        for (const auto& fc : std::array<std::array<double, 2>, 2>{{{0.18, 0.66}, {0.82, 0.66}}}) {
          const double dx = u - fc[0];
          const double dy = v - fc[1];
          const double rr = std::hypot(dx, dy);
          if (rr < 0.055) {
            const bool quad = (dx >= 0.0) == (dy >= 0.0);
            if (rr > 0.048) {
              r = 22.0; g = 26.0; b = 32.0;
            } else {
              r = quad ? 248.0 : 20.0;
              g = quad ? 204.0 : 24.0;
              b = quad ? 24.0 : 30.0;
            }
          }
        }

        const std::size_t idx = static_cast<std::size_t>((y * kW + x) * 4);
        px[idx + 0] = static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0));
        px[idx + 1] = static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0));
        px[idx + 2] = static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0));
        px[idx + 3] = 255;
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_crash_test_wall");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

namespace {
inline void putPx(std::vector<std::uint8_t>& px, int w, int h, int x, int y,
                  std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept {
  if (x < 0 || x >= w || y < 0 || y >= h) return;
  const std::size_t i = static_cast<std::size_t>((y * w + x) * 4);
  px[i + 0] = r; px[i + 1] = g; px[i + 2] = b; px[i + 3] = 255;
}

inline void fillRectPx(std::vector<std::uint8_t>& px, int w, int h, int x0, int y0, int x1, int y1,
                       std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept {
  for (int y = std::max(0, y0); y < std::min(h, y1); ++y) {
    for (int x = std::max(0, x0); x < std::min(w, x1); ++x) putPx(px, w, h, x, y, r, g, b);
  }
}

inline void drawThickLinePx(std::vector<std::uint8_t>& px, int w, int h, double x0, double y0, double x1, double y1,
                            double radius, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept {
  const int steps = std::max(4, static_cast<int>(std::hypot(x1 - x0, y1 - y0) * 1.6));
  const int ir = std::max(1, static_cast<int>(std::ceil(radius)));
  for (int s = 0; s <= steps; ++s) {
    const double t = static_cast<double>(s) / static_cast<double>(steps);
    const int cx = static_cast<int>(std::round(x0 + (x1 - x0) * t));
    const int cy = static_cast<int>(std::round(y0 + (y1 - y0) * t));
    for (int dy = -ir; dy <= ir; ++dy) {
      for (int dx = -ir; dx <= ir; ++dx) {
        if (dx * dx + dy * dy <= static_cast<int>(radius * radius + 0.5)) {
          putPx(px, w, h, cx + dx, cy + dy, r, g, b);
        }
      }
    }
  }
}

inline void drawCirclePx(std::vector<std::uint8_t>& px, int w, int h, int cx, int cy, int rad,
                         std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept {
  for (int dy = -rad; dy <= rad; ++dy) {
    for (int dx = -rad; dx <= rad; ++dx) {
      if (dx * dx + dy * dy <= rad * rad) putPx(px, w, h, cx + dx, cy + dy, r, g, b);
    }
  }
}
}  // namespace

// 1-to-1 procedural port of DriveSim stopmodels.cpp `drawNetworkMap()` (KVG Kassel / Baunatal transit map poster!)
fs::TexturePtr proceduralKasselTransitPosterTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 192;
    constexpr int kH = 384;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    // Warm map parchment background (#f3f2ec)
    fillRectPx(px, kW, kH, 0, 0, kW, kH, 243, 242, 236);
    // Fulda river ribbon (#a9cbe0) & Karlsaue green park (#cfe3c0)
    for (int x = 0; x < kW; ++x) {
      const double y_riv = 258.0 + 18.0 * std::sin(static_cast<double>(x) * 0.036);
      fillRectPx(px, kW, kH, x, static_cast<int>(y_riv) - 6, x + 1, static_cast<int>(y_riv) + 6, 169, 203, 224);
    }
    fillRectPx(px, kW, kH, 122, 295, 174, 338, 207, 227, 192);

    // KVG Kassel tram & RegioTram network spine (exact colors from stopmodels.cpp lines 783-795!)
    struct LineSpec { std::uint8_t r, g, b; std::array<std::array<int, 2>, 4> pts; };
    const LineSpec lines[] = {
        {0, 149, 75, {{{34, 340}, {46, 260}, {94, 152}, {94, 72}}}},      // Line 1 green
        {0, 105, 180, {{{94, 152}, {116, 105}, {140, 72}, {162, 42}}}},   // Line 2 blue
        {149, 193, 31, {{{94, 316}, {94, 218}, {94, 152}, {126, 76}}}},   // Line 3 lime
        {240, 129, 0, {{{158, 340}, {112, 256}, {94, 152}, {34, 34}}}},   // Line 4 orange
        {127, 92, 163, {{{94, 316}, {94, 218}, {126, 76}, {172, 24}}}},   // Line 5 violet
        {251, 186, 0, {{{24, 316}, {94, 218}, {132, 180}, {172, 112}}}},  // Line 7 amber
        {0, 165, 223, {{{148, 340}, {124, 264}, {94, 218}, {44, 130}}}},  // Line 8 cyan
        {227, 0, 15, {{{158, 340}, {120, 264}, {94, 218}, {62, 62}}}},    // RT1 red
    };
    for (const auto& ln : lines) {
      for (int k = 0; k < 3; ++k) {
        drawThickLinePx(px, kW, kH, ln.pts[static_cast<std::size_t>(k)][0], ln.pts[static_cast<std::size_t>(k)][1],
                        ln.pts[static_cast<std::size_t>(k + 1)][0], ln.pts[static_cast<std::size_t>(k + 1)][1],
                        2.3, ln.r, ln.g, ln.b);
      }
    }
    // White circular interchange stations with dark border (Koenigsplatz, Rathaus, Auestadion, VW-Werk)
    const int stops[][2] = {{94, 316}, {94, 218}, {126, 184}, {154, 152}, {94, 152}, {126, 76}, {156, 48}, {34, 340}, {158, 340}, {34, 34}};
    for (const auto& st : stops) {
      drawCirclePx(px, kW, kH, st[0], st[1], 5, 34, 34, 34);
      drawCirclePx(px, kW, kH, st[0], st[1], 3, 255, 255, 255);
    }
    // Dark navy header bar (#2c3e57) at top (y near kH in OpenGL texture coords) + white title strip
    fillRectPx(px, kW, kH, 0, kH - 28, kW, kH, 44, 62, 87);
    fillRectPx(px, kW, kH, 10, kH - 18, 134, kH - 11, 245, 248, 252);
    // Colored KVG line number badges along bottom legend
    const std::uint8_t badge_cols[6][3] = {{0, 149, 75}, {0, 105, 180}, {149, 193, 31}, {240, 129, 0}, {127, 92, 163}, {227, 0, 15}};
    for (int i = 0; i < 6; ++i) {
      fillRectPx(px, kW, kH, 8 + i * 30, 8, 32 + i * 30, 20, badge_cols[i][0], badge_cols[i][1], badge_cols[i][2]);
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_kassel_transit_poster");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// 1-to-1 procedural port of DriveSim stopmodels.cpp `drawLandscape()` (outer side of Citylight vitrine!)
fs::TexturePtr proceduralKasselLandscapePosterTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 192;
    constexpr int kH = 384;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    for (int y = 0; y < kH; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kH - 1);
      // Sky gradient (#5d97d0 top -> #e6eef2 horizon)
      const double sky_t = std::clamp((v - 0.42) / 0.58, 0.0, 1.0);
      const std::uint8_t sr = static_cast<std::uint8_t>(230.0 + (93.0 - 230.0) * sky_t);
      const std::uint8_t sg = static_cast<std::uint8_t>(238.0 + (151.0 - 238.0) * sky_t);
      const std::uint8_t sb = static_cast<std::uint8_t>(242.0 + (208.0 - 242.0) * sky_t);
      for (int x = 0; x < kW; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kW - 1);
        const double h1 = 0.48 + 0.055 * std::sin(u * 5.2 + 0.5) + 0.025 * std::sin(u * 12.0 + 1.0);
        const double h2 = 0.39 + 0.045 * std::sin(u * 4.8 + 2.1);
        const double trees = 0.30 + 0.045 * std::abs(std::sin(u * 26.0));
        const double h3 = 0.25 + 0.030 * std::sin(u * 5.5 + 4.0);
        std::uint8_t r = sr, g = sg, b = sb;
        if (v < h1) { r = 166; g = 192; b = 142; }
        if (v < h2) { r = 125; g = 163; b = 94; }
        if (v < trees) { r = 63; g = 107; b = 58; }
        if (v < h3) { r = 110; g = 154; b = 85; }
        // Winding meadow path (#ddd2ab)
        if (v < 0.26) {
          const double path_u = 0.52 + 0.08 * std::sin(v * 14.0);
          if (std::abs(u - path_u) < (0.04 + 0.14 * (1.0 - v / 0.26))) {
            r = 221; g = 210; b = 171;
          }
        }
        putPx(px, kW, kH, x, y, r, g, b);
      }
    }
    // Warm morning sun (#fff3c4)
    drawCirclePx(px, kW, kH, 138, 294, 22, 255, 243, 196);
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_kassel_landscape_poster");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Authentic German KVG Kassel amber dot-matrix LED departure board texture (3 real lines!)
fs::TexturePtr proceduralDfiDepartureLedTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 256;
    constexpr int kH = 96;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    fillRectPx(px, kW, kH, 0, 0, kW, kH, 9, 11, 13);
    // Subtle dark bezel & row dividers
    fillRectPx(px, kW, kH, 0, 31, kW, 33, 24, 27, 30);
    fillRectPx(px, kW, kH, 0, 63, kW, 65, 24, 27, 30);
    // 3 glowing amber LED departure rows (line number box + destination glyphs + arrival minutes)
    const int rows[3] = {72, 41, 11};
    const int dest_len[3] = {112, 128, 96};
    for (int r = 0; r < 3; ++r) {
      const int y0 = rows[r];
      // Amber LED line number badge on left
      fillRectPx(px, kW, kH, 10, y0, 34, y0 + 15, 255, 191, 36);
      fillRectPx(px, kW, kH, 16, y0 + 3, 28, y0 + 12, 14, 16, 18);
      // Dot-matrix amber text blocks for destination name
      for (int x = 44; x < 44 + dest_len[r]; x += 8) {
        const bool tall = ((x + r * 11) % 24 != 0);
        fillRectPx(px, kW, kH, x, y0 + 2, x + 5, y0 + (tall ? 14 : 11), 252, 184, 30);
        if ((x / 8 + r) % 2 == 0) fillRectPx(px, kW, kH, x + 1, y0 + 5, x + 4, y0 + 9, 16, 14, 10);
      }
      // Right-aligned live arrival countdown ("2 min", "5 min", "8 min")
      fillRectPx(px, kW, kH, 202, y0 + 1, 214, y0 + 14, 255, 206, 62);
      fillRectPx(px, kW, kH, 220, y0 + 4, 244, y0 + 12, 245, 168, 24);
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_dfi_led_screen");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// German urban street facade & daylight sky backdrop behind the transit shelter (gives crisp glass refraction!)
fs::TexturePtr proceduralKasselStreetBackdropTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 256;
    constexpr int kH = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    for (int y = 0; y < kH; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kH - 1);
      for (int x = 0; x < kW; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kW - 1);
        double r = 138.0 + 78.0 * (1.0 - v);
        double g = 178.0 + 56.0 * (1.0 - v);
        double b = 224.0 + 26.0 * (1.0 - v);
        // Three German city apartment facades across the street (ochre, warm grey, terracotta)
        const int bldg = (u < 0.34) ? 0 : (u < 0.68 ? 1 : 2);
        const double roof_v = (bldg == 0) ? 0.72 : (bldg == 1 ? 0.80 : 0.68);
        if (v < roof_v) {
          if (bldg == 0) { r = 218.0; g = 202.0; b = 176.0; }
          else if (bldg == 1) { r = 196.0; g = 202.0; b = 210.0; }
          else { r = 208.0; g = 180.0; b = 162.0; }
          // Terracotta roof band
          if (v > roof_v - 0.09) {
            r = 152.0; g = 68.0; b = 52.0;
          } else if (v > 0.16) {
            // Crisp architectural window grid (unmistakable optical distortion through shattering ESG glass!)
            const int wx = x % 22;
            const int wy = y % 26;
            if (wx >= 5 && wx <= 16 && wy >= 6 && wy <= 20) {
              r = 46.0; g = 64.0; b = 86.0;
              if (wx == 10 || wy == 13) { r = 228.0; g = 232.0; b = 236.0; }  // White window mullion cross!
            }
          } else {
            // Ground-floor storefront glass & stone plinth
            r = 86.0; g = 92.0; b = 100.0;
            if ((x % 32) > 4 && (x % 32) < 28 && y > 8 && y < 34) {
              r = 182.0; g = 214.0; b = 232.0;
            }
          }
        }
        // Green street trees lining the promenade behind the stop
        for (const double tx : {0.14, 0.50, 0.86}) {
          const double d = std::hypot((u - tx) * 1.15, (v - 0.28) * 1.45);
          if (d < 0.13) {
            r = 68.0 + 28.0 * std::sin(x * 0.4 + y * 0.3);
            g = 122.0 + 30.0 * std::cos(x * 0.3 - y * 0.4);
            b = 58.0;
          }
        }
        putPx(px, kW, kH, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_kassel_street_backdrop");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Authentic 1918 French WWI 3-tone Renault FT No. 73523 camouflage (PAL from alexeyw/renault-ft-by-code)
// Blends olive (#4a4325), brown (#4a3925), green (#434528), pale ochre (#948a6b) with thin dark demarcation lines & grime!
fs::TexturePtr proceduralFrenchWwiCamoTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        const double a = u * 6.2831853, b = v * 6.2831853;
        // Seamless tileable organic WWI camouflage blobs
        const double f1 = std::sin(a * 2.0 + std::cos(b * 2.0) * 1.15) + 0.45 * std::cos(a * 3.0 - b * 2.0 + 0.7);
        const double f2 = std::cos(b * 2.0 + std::sin(a * 2.0 + 1.2) * 1.10) + 0.40 * std::sin(a * 2.0 + b * 3.0);
        const double grain = hash01(x / 2, y / 2, 0x73523u);
        const double micro = hash01(x, y, 0x1918u);

        // Select French 1918 camouflage tone (brightened slightly for sRGB PBR albedo clarity)
        double r = 104.0, g = 96.0, b_c = 58.0;  // Olive khaki base
        if (f1 > 0.42) {
          r = 96.0; g = 74.0; b_c = 50.0;        // Earthy chocolate brown patch
        } else if (f2 > 0.38) {
          r = 84.0; g = 94.0; b_c = 56.0;        // French field green patch
        } else if (f1 < -0.55) {
          r = 148.0; g = 138.0; b_c = 104.0;     // Pale sandy ochre patch
        }

        // Authentic thin dark hand-painted French WWI black demarcation lines between camo patches
        const double edge1 = std::abs(f1 - 0.42);
        const double edge2 = std::abs(f2 - 0.38);
        const double edge3 = std::abs(f1 + 0.55);
        if (edge1 < 0.055 || edge2 < 0.055 || edge3 < 0.055) {
          r *= 0.42; g *= 0.42; b_c *= 0.42;
        }

        // Subtle steel edge scratches, rain streaks & mud dusting
        const double streak = 0.90 + 0.14 * grain + 0.06 * micro;
        r *= streak; g *= streak; b_c *= streak;
        if (micro > 0.985 && grain > 0.72) {
          // Exposed bare steel wear chip (#8a8680)
          r = 148.0; g = 144.0; b_c = 138.0;
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b_c, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_french_wwi_camo");
    tex->repeat.set(1.5, 1.5);
    return tex;
  }();
  return cached;
}

// Realistic running-bond fired red-clay masonry brick texture with recessed lime-cement mortar joints!
fs::TexturePtr proceduralRedClayBrickTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    constexpr int kRowH = 32;
    constexpr int kColW = 64;
    constexpr int kMortar = 4;
    for (int y = 0; y < kS; ++y) {
      const int row = y / kRowH;
      const int ly = y % kRowH;
      const int x_shift = (row % 2) * (kColW / 2);
      for (int x = 0; x < kS; ++x) {
        const int sx = (x + x_shift) % kS;
        const int col = sx / kColW;
        const int lx = sx % kColW;
        const bool is_mortar = (ly < kMortar || lx < kMortar);
        const double grain = hash01(x / 2, y / 2, 0xb21cu);
        const double fine = hash01(x, y, 0x9931u);
        double r = 0.0, g = 0.0, b = 0.0;
        if (is_mortar) {
          const double mv = 166.0 + 22.0 * grain + 10.0 * fine;
          r = mv * 0.99; g = mv * 0.96; b = mv * 0.90;
        } else {
          const double brick_var = hash01(col + 7, row + 13, 0x44aau);
          // Rich kiln-fired terracotta / red-brown clay variation per individual brick
          r = 162.0 + 38.0 * brick_var + 18.0 * grain - 10.0 * fine;
          g = 76.0 + 24.0 * brick_var + 12.0 * grain;
          b = 54.0 + 18.0 * brick_var + 8.0 * grain;
          // Dark bevel shading right beside mortar joint for 3D depth relief
          if (ly == kMortar || ly == kRowH - 1 || lx == kMortar || lx == kColW - 1) {
            r *= 0.78; g *= 0.76; b *= 0.76;
          }
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_red_clay_brick");
    tex->repeat.set(2.0, 1.5);
    return tex;
  }();
  return cached;
}

// Natural seamless military proving-ground earth, gravel & sparse olive grass patches (zero tile grid seams!)
fs::TexturePtr proceduralProvingGroundEarthTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        // Periodic wrapped noise indices for 100% seamless tiling across proving ground
        const double n1 = hash01((x / 8) & 31, (y / 8) & 31, 0x3311u);
        const double n2 = hash01((x / 3) & 63, (y / 3) & 63, 0x7722u);
        const double n3 = hash01(x & 255, y & 255, 0xaa44u);
        // Smooth toroidal soil undulation
        const double w1 = 0.5 + 0.5 * std::sin(u * 6.2831853 + 0.6 * std::cos(v * 6.2831853));
        const double w2 = 0.5 + 0.5 * std::cos(v * 12.5663706 - 0.5 * std::sin(u * 6.2831853));
        // Packed loam-earth & crushed limestone base
        double r = 128.0 + 20.0 * w1 + 18.0 * n1 + 12.0 * n2 - 10.0 * n3;
        double g = 119.0 + 18.0 * w1 + 16.0 * n1 + 10.0 * n2 - 8.0 * n3;
        double b = 96.0 + 14.0 * w2 + 12.0 * n1 + 8.0 * n2 - 6.0 * n3;
        // Organic olive-meadow grass tufts
        const double grass = w1 * w2 * (0.65 + 0.35 * n1);
        if (grass > 0.34) {
          const double blend = std::clamp((grass - 0.34) * 2.2, 0.0, 0.72);
          r = r * (1.0 - blend) + 78.0 * blend;
          g = g * (1.0 - blend) + 96.0 * blend;
          b = b * (1.0 - blend) + 58.0 * blend;
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_proving_ground_earth");
    tex->repeat.set(4.0, 4.0);
    return tex;
  }();
  return cached;
}

// Iconic Soviet/post-Soviet precast large-panel concrete facade texture (P-44 / II-49 / 1-515 series):
// fine square ceramic facade tiles + bold dark mastic inter-panel expansion joints + rainwater weathering!
fs::TexturePtr proceduralPrecastPanelTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    constexpr int kTile = 16;
    for (int y = 0; y < kS; ++y) {
      const int ty = y / kTile;
      const int ly = y % kTile;
      for (int x = 0; x < kS; ++x) {
        const int tx = x / kTile;
        const int lx = x % kTile;
        // Bold dark rubberized mastic expansion seams along precast panel borders
        const bool is_panel_seam = (x < 5 || x >= kS - 5 || y < 5 || y >= kS - 5);
        const bool is_seam_bevel = (!is_panel_seam) && (x < 8 || x >= kS - 8 || y < 8 || y >= kS - 8);
        const bool is_grout = (lx == 0 || ly == 0);
        const double tile_v = hash01(tx + 3, ty + 11, 0x5c31u);
        const double grain = hash01((x / 2) & 127, (y / 2) & 127, 0x91e3u);
        const double fine = hash01(x, y, 0x2277u);
        // Vertical rainwater streak weathering descending from upper panel joints
        const double streak_col = hash01((x / 6) & 63, 7, 0x66b1u);
        const double rain_fade = std::max(0.0, 1.0 - static_cast<double>(y) / static_cast<double>(kS)) *
                                 (streak_col > 0.62 ? (streak_col - 0.62) * 0.65 : 0.0);

        double r = 202.0 + 18.0 * tile_v + 10.0 * grain - 6.0 * fine;
        double g = 198.0 + 17.0 * tile_v + 9.0 * grain - 6.0 * fine;
        double b = 188.0 + 15.0 * tile_v + 8.0 * grain - 5.0 * fine;

        if (is_panel_seam) {
          // Recessed dark bitumen/mastic inter-panel joint
          r = 62.0 + 14.0 * grain;
          g = 64.0 + 14.0 * grain;
          b = 66.0 + 14.0 * grain;
        } else if (is_seam_bevel) {
          // Chamfered concrete joint edge shadow
          r *= 0.84; g *= 0.84; b *= 0.85;
        } else if (is_grout) {
          // Subtle recessed ceramic tile grout lines
          r *= 0.87; g *= 0.87; b *= 0.88;
        }
        // Apply realistic dark rainwater weathering streak
        const double w_darken = 1.0 - std::clamp(rain_fade, 0.0, 0.24);
        r *= w_darken; g *= w_darken; b *= w_darken;

        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_precast_panel");
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Seamless weathered urban courtyard asphalt road & concrete aggregate texture (zero tile seams!)
fs::TexturePtr proceduralCourtyardAsphaltTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        const double n1 = hash01((x / 8) & 31, (y / 8) & 31, 0x4129u);
        const double n2 = hash01((x / 2) & 127, (y / 2) & 127, 0x8933u);
        const double agg = hash01(x & 255, y & 255, 0x11c7u);
        const double patch = 0.5 + 0.5 * std::sin(u * 6.2831853 + 0.7 * std::cos(v * 6.2831853));
        double base = 92.0 + 16.0 * patch + 14.0 * n1 + 10.0 * n2;
        if (agg > 0.88) base += 22.0;  // Light crushed-granite mineral specks
        else if (agg < 0.08) base -= 16.0;
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(base * 0.99, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(base * 1.00, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(base * 1.03, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_courtyard_asphalt");
    tex->repeat.set(18.0, 18.0);
    return tex;
  }();
  return cached;
}

// Muted residential apartment interior wall texture (ceiling whitewash band + wallpaper + baseboard!)
// Visible inside sliced-open rooms when outer facade panels peel away during progressive collapse.
fs::TexturePtr proceduralInteriorRoomWallTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double n = hash01((x / 2) & 63, (y / 2) & 63, 0x7a41u);
        const double stripe = ((x % 12) < 2) ? 0.95 : 1.0;  // Subtle Soviet vertical wallpaper stripe
        double r = 212.0 * stripe + 12.0 * n;
        double g = 206.0 * stripe + 12.0 * n;
        double b = 194.0 * stripe + 10.0 * n;
        if (y < 10) {
          // Dark painted wood floor baseboard
          r = 104.0 + 10.0 * n; g = 74.0 + 8.0 * n; b = 56.0 + 6.0 * n;
        } else if (y > kS - 14) {
          // Whitewashed concrete ceiling frieze band
          r = 234.0 + 8.0 * n; g = 234.0 + 8.0 * n; b = 230.0 + 8.0 * n;
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_interior_room_wall");
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Organic urban courtyard grass lawn micro-texture (zero repeating polka dots or tile seams!)
fs::TexturePtr proceduralUrbanLawnGrassTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        // Multi-scale wrapped periodic value noise for natural grass variation
        auto smoothNoise = [](double fx, double fy, int period, std::uint32_t seed) -> double {
          const int x0 = static_cast<int>(std::floor(fx)) % period;
          const int y0 = static_cast<int>(std::floor(fy)) % period;
          const int x1 = (x0 + 1) % period;
          const int y1 = (y0 + 1) % period;
          const double tx = fx - std::floor(fx);
          const double ty = fy - std::floor(fy);
          const double sx = tx * tx * (3.0 - 2.0 * tx);
          const double sy = ty * ty * (3.0 - 2.0 * ty);
          const double a = hash01((x0 + period) % period, (y0 + period) % period, seed);
          const double b = hash01((x1 + period) % period, (y0 + period) % period, seed);
          const double c = hash01((x0 + period) % period, (y1 + period) % period, seed);
          const double d = hash01((x1 + period) % period, (y1 + period) % period, seed);
          return (a + (b - a) * sx) * (1.0 - sy) + (c + (d - c) * sx) * sy;
        };
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        const double v = static_cast<double>(y) / static_cast<double>(kS);
        const double macro = smoothNoise(u * 6.0, v * 6.0, 6, 0x319au);
        const double mid = smoothNoise(u * 18.0, v * 18.0, 18, 0x77b2u);
        const double blade = hash01(x & 255, y & 255, 0x44d1u);
        const double dry = std::clamp((macro - 0.56) * 2.1, 0.0, 0.55);
        double r = 68.0 + 26.0 * macro + 14.0 * mid + 18.0 * (blade - 0.5) + 46.0 * dry;
        double g = 96.0 + 28.0 * macro + 16.0 * mid + 22.0 * (blade - 0.5) + 22.0 * dry;
        double b = 50.0 + 16.0 * macro + 10.0 * mid + 10.0 * (blade - 0.5) + 14.0 * dry;
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_urban_lawn_grass");
    tex->repeat.set(3.0, 4.0);
    return tex;
  }();
  return cached;
}

// Equirectangular Rayleigh Atmospheric Daylight Sky Dome Texture with Sunlit Cumulus/Cirrus Clouds & Golden Sun Glow!
fs::TexturePtr proceduralDaylightCloudSkyTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kW = 512;
    constexpr int kH = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kW * kH * 4), 255);
    auto vnoise = [](double fx, double fy, int px_p, int py_p, std::uint32_t seed) -> double {
      const int x0 = ((static_cast<int>(std::floor(fx)) % px_p) + px_p) % px_p;
      const int y0 = ((static_cast<int>(std::floor(fy)) % py_p) + py_p) % py_p;
      const int x1 = (x0 + 1) % px_p;
      const int y1 = (y0 + 1) % py_p;
      const double tx = fx - std::floor(fx);
      const double ty = fy - std::floor(fy);
      const double sx = tx * tx * (3.0 - 2.0 * tx);
      const double sy = ty * ty * (3.0 - 2.0 * ty);
      const double a = hash01(x0, y0, seed);
      const double b = hash01(x1, y0, seed);
      const double c = hash01(x0, y1, seed);
      const double d = hash01(x1, y1, seed);
      return (a + (b - a) * sx) * (1.0 - sy) + (c + (d - c) * sx) * sy;
    };
    for (int y = 0; y < kH; ++y) {
      // Sphere UV: v = 0 at south pole, 0.5 at horizon, 1.0 at zenith; bring rich azure sky & clouds down near horizon!
      const double v = static_cast<double>(y) / static_cast<double>(kH - 1);
      const double elev = std::clamp((v - 0.46) / 0.32, 0.0, 1.0);
      for (int x = 0; x < kW; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kW);
        // Natural Rayleigh sky gradient: warm-misty horizon -> vivid azure blue right behind 9-story roofline!
        const double sky_t = std::pow(elev, 0.55);
        double r = 212.0 * (1.0 - sky_t) + 64.0 * sky_t;
        double g = 226.0 * (1.0 - sky_t) + 122.0 * sky_t;
        double b = 242.0 * (1.0 - sky_t) + 206.0 * sky_t;
        if (v < 0.46) {
          // Lower hemisphere soft urban ground bounce
          const double gnd = std::clamp((0.46 - v) / 0.14, 0.0, 1.0);
          r = r * (1.0 - gnd) + 172.0 * gnd;
          g = g * (1.0 - gnd) + 180.0 * gnd;
          b = b * (1.0 - gnd) + 188.0 * gnd;
        } else {
          // Layered fBM sunlit cumulus & wispy cirrus clouds visible behind the 9-story building roofline!
          const double f1 = vnoise(u * 8.0, v * 10.0, 8, 10, 0x2244u);
          const double f2 = vnoise(u * 16.0 + 1.3, v * 20.0, 16, 20, 0x6688u);
          const double f3 = vnoise(u * 32.0 - 0.7, v * 40.0, 32, 40, 0xaa33u);
          const double fbm = 0.55 * f1 + 0.30 * f2 + 0.15 * f3;
          const double band = std::sin(std::clamp((elev - 0.05) / 0.90, 0.0, 1.0) * 3.14159265);
          const double cloud = std::clamp((fbm - 0.44) * 3.6, 0.0, 1.0) * band;
          if (cloud > 0.01) {
            const double shade = std::clamp(0.76 + 0.24 * f2, 0.72, 1.0);
            const double cr = 252.0 * shade;
            const double cg = 249.0 * shade;
            const double cb = 244.0 * (0.96 * shade + 0.04);
            r = r * (1.0 - cloud) + cr * cloud;
            g = g * (1.0 - cloud) + cg * cloud;
            b = b * (1.0 - cloud) + cb * cloud;
          }
          // Subtle warm golden afternoon sun glow on left-front sky horizon
          const double du = std::min(std::abs(u - 0.18), 1.0 - std::abs(u - 0.18));
          const double dv = v - 0.68;
          const double sun_d = std::hypot(du * 2.0, dv * 1.5);
          const double halo = std::exp(-sun_d * sun_d * 18.0);
          r += 52.0 * halo;
          g += 38.0 * halo;
          b += 14.0 * halo;
        }
        putPx(px, kW, kH, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kW, kH, "proc_daylight_cloud_sky");
    tex->wrapS = fs::Wrapping::Repeat;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Hazy distant Soviet microdistrict panel apartment facade texture (for urban skyline silhouette blocks!)
fs::TexturePtr proceduralDistantBlockFacadeTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const int row = y / 16;
      const int ly = y % 16;
      for (int x = 0; x < kS; ++x) {
        const int col = x / 16;
        const int lx = x % 16;
        const bool is_win = (lx >= 3 && lx <= 12 && ly >= 4 && ly <= 12);
        const double n = hash01(col + 3, row + 7, 0x9123u);
        double r = 178.0 + 12.0 * n;
        double g = 182.0 + 12.0 * n;
        double b = 186.0 + 10.0 * n;
        if (is_win) {
          if (n > 0.82) {
            r = 212.0; g = 198.0; b = 166.0;  // Faint warm lit window
          } else {
            r = 86.0 + 16.0 * n; g = 102.0 + 16.0 * n; b = 122.0 + 18.0 * n;
          }
          if (lx == 7 || ly == 8) { r += 26.0; g += 26.0; b += 26.0; }
        } else if (lx == 0 || ly == 0) {
          r *= 0.88; g *= 0.88; b *= 0.88;
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_distant_block_facade");
    tex->repeat.set(2.0, 2.0);
    return tex;
  }();
  return cached;
}

// Authentic East German GDR WBS 70 / P2 Plattenbau Waschbeton (exposed-aggregate washed concrete) panel texture
// with bold dark bitumen inter-panel expansion joints (Fugen), recessed edge chamfers & rainwater weathering!
fs::TexturePtr proceduralGdrPlattenbauTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        // Authentic monolithic 3.60 m x 2.80 m WBS 70 outer expansion joint (Fuge) strictly on slab perimeter!
        const bool is_seam = (x < 3 || x >= kS - 3 || y < 3 || y >= kS - 3);
        const bool is_bevel = (!is_seam) && (x < 7 || x >= kS - 7 || y < 7 || y >= kS - 7);
        // Exposed-pebble Waschbeton fine gravel aggregate (signature East German facade texture!)
        const double peb1 = hash01(x / 2, y / 2, 0x3b17u);
        const double peb2 = hash01(x, y, 0x92a5u);
        const double macro = hash01((x / 14) & 31, (y / 14) & 31, 0x51e3u);
        const double streak_col = hash01((x / 5) & 63, 19, 0x77c1u);
        const double rain = std::max(0.0, static_cast<double>(y) / static_cast<double>(kS) - 0.15) *
                            (streak_col > 0.62 ? (streak_col - 0.62) * 0.48 : 0.0);

        // Pale cool-warm washed limestone concrete base with subtle mineral pebble contrast
        double base = 200.0 + 11.0 * macro + 14.0 * (peb1 - 0.5) + 15.0 * (peb2 - 0.5);
        double r = base * 1.01;
        double g = base * 1.00;
        double b = base * 0.97;
        if (peb2 > 0.87) { r += 12.0; g += 11.0; b += 10.0; }       // Quartz pebble glints
        else if (peb2 < 0.13) { r -= 18.0; g -= 17.0; b -= 16.0; }  // Dark basalt aggregate pits

        if (is_seam) {
          r = 56.0 + 10.0 * peb1;
          g = 58.0 + 10.0 * peb1;
          b = 62.0 + 10.0 * peb1;
        } else if (is_bevel) {
          r *= 0.87; g *= 0.87; b *= 0.88;
        }
        const double w_dark = 1.0 - std::clamp(rain, 0.0, 0.16);
        r *= w_dark; g *= w_dark; b *= w_dark;

        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_gdr_plattenbau_waschbeton");
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Architectural window glazing texture with realistic upper-pane cloud sky reflection, deep dark apartment interior
// depth below, crisp baked white WBS 70 3-pane PVC window mullions, sheer net curtains, or ribbed Glasbaustein!
fs::TexturePtr proceduralWindowSkyReflectionTexture(bool warm_lit, bool glass_block) {
  auto makeTex = [](bool lit, bool block, const char* name) -> fs::TexturePtr {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS - 1);  // 0=bottom, 1=top
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS - 1);
        double r = 0.0, g = 0.0, b = 0.0;
        if (block) {
          // Iconic East German WBS 70 stairwell Glasbaustein (translucent ribbed glass bricks in concrete grid!)
          const int gx = x % 32;
          const int gy = y % 32;
          const bool mortar = (gx < 3 || gy < 3);
          const double rib = 0.86 + 0.14 * std::sin(static_cast<double>(gx) * 0.58) * std::sin(static_cast<double>(gy) * 0.58);
          const double sky = 0.28 + 0.52 * v;
          if (mortar) {
            r = 152.0; g = 158.0; b = 162.0;
          } else {
            r = (92.0 + 82.0 * sky) * rib;
            g = (126.0 + 76.0 * sky) * rib;
            b = (142.0 + 70.0 * sky) * rib;
          }
        } else {
          // Baked crisp white WBS 70 PVC/wood outer perimeter frame + classic 3-pane mullions & transom!
          const bool outer_fr = (x < 9 || x >= kS - 9 || y < 9 || y >= kS - 9);
          const bool vm1 = (std::abs(x - 86) <= 4);
          const bool vm2 = (std::abs(x - 172) <= 4);
          const bool transom = (x > 172 && std::abs(y - 176) <= 3);
          const bool shadow_lip = (!outer_fr) && (x < 14 || y > kS - 16);
          if (outer_fr || vm1 || vm2 || transom) {
            // Subtle sunlit shading on white PVC window frame
            const double shade = (y < 12 || x > kS - 12) ? 0.90 : 1.0;
            r = 236.0 * shade; g = 238.0 * shade; b = 236.0 * shade;
          } else {
            // Deep realistic daytime dark interior with subtle sheer white net curtain folds
            const double curtain = (u < 0.24 || u > 0.76) ? (0.40 + 0.18 * std::sin(u * 62.0)) : 0.0;
            if (lit) {
              // Subtle realistic daytime indoor lamp warmth (NOT flat neon yellow!)
              const double glow = 0.55 + 0.45 * std::exp(-((u - 0.5) * (u - 0.5) * 4.5 + (v - 0.52) * (v - 0.52) * 4.5));
              r = 198.0 * glow;
              g = 154.0 * glow;
              b = 92.0 * glow;
            } else {
              // Deep charcoal-navy shadowed room interior
              r = 18.0 + 16.0 * (1.0 - v);
              g = 26.0 + 20.0 * (1.0 - v);
              b = 38.0 + 26.0 * (1.0 - v);
              r = r * (1.0 - curtain * 0.42) + 162.0 * (curtain * 0.42);
              g = g * (1.0 - curtain * 0.42) + 170.0 * (curtain * 0.42);
              b = b * (1.0 - curtain * 0.42) + 180.0 * (curtain * 0.42);
            }
            // Crisp diagonal Fresnel sky & sunlit cloud reflection across glass pane
            const double cloud = 0.5 + 0.5 * std::sin(u * 6.5 + v * 5.0 + std::cos(u * 12.0));
            const double refl = std::clamp((v - 0.18) * 0.78, 0.0, 0.68) * (lit ? 0.30 : (0.42 + 0.34 * cloud));
            const double sky_r = 138.0 + 104.0 * cloud;
            const double sky_g = 178.0 + 68.0 * cloud;
            const double sky_b = 222.0 + 30.0 * cloud;
            r = r * (1.0 - refl) + sky_r * refl;
            g = g * (1.0 - refl) + sky_g * refl;
            b = b * (1.0 - refl) + sky_b * refl;
            if (shadow_lip) { r *= 0.62; g *= 0.62; b *= 0.66; }  // Top/left recessed concrete lintel shadow!
          }
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, name);
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  };
  if (glass_block) {
    static fs::TexturePtr cached_gb = makeTex(false, true, "proc_gdr_glasbaustein");
    return cached_gb;
  }
  if (warm_lit) {
    static fs::TexturePtr cached_lit = makeTex(true, false, "proc_window_refl_lit");
    return cached_lit;
  }
  static fs::TexturePtr cached_dark = makeTex(false, false, "proc_window_refl_dark");
  return cached_dark;
}

// Alpha-masked organic botanical tree branch & serrated foliage card texture (eliminates sphere-balloon trees!)
fs::TexturePtr proceduralTreeFoliageCardTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 0);
    // Stamp ~110 overlapping individual dark/sunlit ovate birch/linden leaves in an airy organic crown silhouette!
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double nx = (static_cast<double>(x) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double ny = (static_cast<double>(y) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double r = std::hypot(nx * 1.05, ny * 0.96);
        const double ang = std::atan2(ny, nx);
        // Organic ragged leafy perimeter with airy sky gaps between twigs
        const double lobe = 0.78 + 0.14 * std::sin(ang * 7.0 + 0.5) + 0.08 * std::cos(ang * 13.0 - 0.8);
        const double leaf_cell = hash01(x / 5, y / 5, 0x4199u);
        const double sub_leaf = hash01(x / 3, y / 3, 0x87b3u);
        const double twig = (std::abs(nx) < 0.045 && ny < 0.15) ? 1.0 : 0.0;
        const double gap_thresh = (r < 0.45) ? 0.16 : (r < lobe ? 0.34 : 1.1);
        const bool is_leaf = (r < lobe) && (leaf_cell * 0.65 + sub_leaf * 0.35 > gap_thresh);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        if (is_leaf) {
          // Sunlit upper-left leaves vs cool shaded lower-right interior canopy leaves!
          const double sun = std::clamp(0.50 + 0.38 * ny - 0.25 * nx + 0.25 * (leaf_cell - 0.5), 0.12, 1.0);
          px[o + 0] = static_cast<std::uint8_t>(std::clamp(44.0 + 78.0 * sun, 0.0, 255.0));
          px[o + 1] = static_cast<std::uint8_t>(std::clamp(68.0 + 96.0 * sun, 0.0, 255.0));
          px[o + 2] = static_cast<std::uint8_t>(std::clamp(32.0 + 48.0 * sun, 0.0, 255.0));
          px[o + 3] = 255;
        } else if (twig > 0.5) {
          px[o + 0] = 88; px[o + 1] = 74; px[o + 2] = 58; px[o + 3] = 255;
        }
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_tree_foliage_card");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

fs::ShaderPatchPtr createPbr4DamageDecalPatch(
    double crack_damage,
    double scorch_heat,
    double wetness_01) {
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = "ms_pbr4_damage_scorch_wet_v1";
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform(
      "uMsPbr4Decal",
      fs::uniform(fs::Vector3(
          std::clamp(crack_damage, 0.0, 1.0),
          std::clamp(scorch_heat, 0.0, 1.0),
          std::clamp(wetness_01, 0.0, 1.0))));
  patch->after(fs::ShaderPatch::Vertex, "common", "varying vec3 vMsWorldPos;\n");
  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "vMsWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;\n");
  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\nuniform vec3 uMsPbr4Decal;\nvarying vec3 vMsWorldPos;\n");
  patch->after(
      fs::ShaderPatch::Fragment,
      "clipping_planes_fragment",
      "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");
  patch->after(
      fs::ShaderPatch::Fragment,
      "dithering_fragment",
      "float p4Crack = abs(sin(vMsWorldPos.x * 26.0 + sin(vMsWorldPos.y * 19.0) * 2.2) * cos(vMsWorldPos.z * 23.0));\n"
      "float crackLine = smoothstep(0.08, 0.015, p4Crack) * uMsPbr4Decal.x;\n"
      "gl_FragColor.rgb = mix(gl_FragColor.rgb, vec3(0.05, 0.04, 0.04), crackLine * 0.85);\n"
      "gl_FragColor.rgb = mix(gl_FragColor.rgb, vec3(0.09, 0.07, 0.06), uMsPbr4Decal.y * 0.55);\n"
      "float wetGlint = pow(clamp(1.0 - abs(vMsWorldPos.y * 0.2), 0.0, 1.0), 2.0) * uMsPbr4Decal.z;\n"
      "gl_FragColor.rgb += vec3(0.16, 0.24, 0.32) * wetGlint;\n");
  return patch;
}

// Rich 256x256 East German GDR WBS 70 Apartment Interior Cross-Section Wall Texture:
// Whitewashed ceiling frieze, 1970s textured wallpaper, painted wooden interior door (Zimmertuer) with frame & handle,
// ribbed cast-iron radiator (Heizkoerper), framed wall print, dark wood baseboard & rough broken concrete joint scars!
fs::TexturePtr proceduralGdrInteriorRoomTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        const double v = static_cast<double>(y) / static_cast<double>(kS);
        const double grain = hash01(x / 2, y / 2, 0x7a41u);
        const double fine = hash01(x, y, 0x3c91u);
        // Subtle 1970s GDR vertical geometric wallpaper pattern
        const double stripe = ((x % 16) < 3) ? 0.94 : (((x % 16) == 8) ? 1.03 : 1.0);
        const double motif = ((((x / 8) + (y / 12)) & 1) == 0 && (x % 8) >= 3 && (x % 8) <= 4 && (y % 12) >= 5 && (y % 12) <= 6) ? 0.92 : 1.0;
        double r = (212.0 + 10.0 * grain) * stripe * motif;
        double g = (204.0 + 10.0 * grain) * stripe * motif;
        double b = (188.0 + 8.0 * grain) * stripe * motif;

        // Top & bottom torn dark-grey concrete joint scar + whitewashed ceiling frieze
        if (y < 7 || y >= kS - 8) {
          // Rough fractured concrete floor/ceiling joint line visible at slab slice edges
          const double chip = 84.0 + 48.0 * grain + 26.0 * fine;
          r = chip; g = chip * 0.99; b = chip * 0.96;
        } else if (y < 18) {
          // Dark varnished wood floor baseboard (Fussleiste)
          r = 92.0 + 12.0 * grain; g = 64.0 + 10.0 * grain; b = 46.0 + 8.0 * grain;
        } else if (y > kS - 28) {
          // Crisp whitewashed ceiling plaster frieze band
          r = 232.0 + 8.0 * grain; g = 230.0 + 8.0 * grain; b = 224.0 + 8.0 * grain;
        }

        // Interior painted wooden apartment door (Zimmertuer) at u in [0.18..0.38], v in [0.06..0.76]
        if (u > 0.17 && u < 0.39 && v > 0.05 && v < 0.78) {
          const bool jamb = (u < 0.195 || u > 0.365 || v > 0.745);
          const bool inset = (u > 0.22 && u < 0.34 && ((v > 0.14 && v < 0.38) || (v > 0.44 && v < 0.68)));
          const bool handle = (std::hypot((u - 0.345) * 1.4, v - 0.40) < 0.015);
          if (handle) {
            r = 198.0; g = 172.0; b = 96.0;  // Brass door handle
          } else if (jamb) {
            r = 148.0 + 10.0 * grain; g = 136.0 + 10.0 * grain; b = 120.0 + 8.0 * grain;
          } else {
            const double panel_s = inset ? 0.91 : 1.0;
            r = (198.0 + 8.0 * grain) * panel_s;
            g = (188.0 + 8.0 * grain) * panel_s;
            b = (168.0 + 8.0 * grain) * panel_s;
          }
        }

        // Classic white ribbed cast-iron radiator (Heizkoerper) near front window side u in [0.68..0.88], v in [0.10..0.32]
        if (u > 0.68 && u < 0.88 && v > 0.10 && v < 0.32) {
          const double rib = 0.68 + 0.32 * std::sin(u * 210.0);
          const double rim = (v < 0.125 || v > 0.295) ? 0.85 : 1.0;
          r = 228.0 * rib * rim;
          g = 228.0 * rib * rim;
          b = 224.0 * rib * rim;
        }

        // Subtle framed living-room picture on center wall u in [0.46..0.60], v in [0.50..0.68]
        if (u > 0.46 && u < 0.60 && v > 0.50 && v < 0.68) {
          const bool frame = (u < 0.475 || u > 0.585 || v < 0.515 || v > 0.665);
          if (frame) {
            r = 88.0; g = 62.0; b = 42.0;
          } else {
            const double sky_p = std::clamp((v - 0.52) / 0.14, 0.0, 1.0);
            r = 128.0 + 62.0 * sky_p; g = 148.0 + 48.0 * sky_p; b = 132.0 + 52.0 * sky_p;
          }
        }

        // Vertical room-corner shadow AO & dust grime near ceiling/floor corners
        const double edge_ao = std::min({1.0, u * 9.0 + 0.55, (1.0 - u) * 9.0 + 0.55});
        const double dust_wash = 0.86 + 0.14 * v;
        r *= edge_ao * dust_wash;
        g *= edge_ao * dust_wash;
        b *= edge_ao * dust_wash;

        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_gdr_interior_room");
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// Persistent Radial Demolition Ground Fallout, Concrete Dust Blanket, Blast Soot & Asphalt Crack Decal (alpha-feathered!)
fs::TexturePtr proceduralDemolitionFalloutDecalTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 0);
    auto smoothstepD = [](double e0, double e1, double xv) -> double {
      const double t = std::clamp((xv - e0) / std::max(1e-9, e1 - e0), 0.0, 1.0);
      return t * t * (3.0 - 2.0 * t);
    };
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double nx = (static_cast<double>(x) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double ny = (static_cast<double>(y) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double r = std::hypot(nx, ny);
        const double ang = std::atan2(ny, nx);
        const double ray = 0.5 + 0.30 * std::sin(ang * 9.0 + 0.4) + 0.20 * std::cos(ang * 17.0 - 1.1);
        const double n1 = hash01(x / 4, y / 4, 0x61b3u);
        const double n2 = hash01(x, y, 0x93d7u);
        const double eff_r = r / (0.82 + 0.24 * ray);
        // Smooth organic outer dust apron falloff (ZERO hard rectangle edge!)
        const double dust_a = std::clamp(1.0 - smoothstepD(0.18, 0.96, eff_r), 0.0, 1.0);
        // Inner dark blast scorch + cracked asphalt spiderweb near detonation epicenter
        const double scorch = std::clamp(1.0 - smoothstepD(0.06, 0.52, r * (0.9 + 0.25 * n1)), 0.0, 1.0);
        const double crack_ang = std::abs(std::sin(ang * 7.0 + r * 5.2 + n1 * 1.4));
        const double crack = (r > 0.08 && r < 0.72 && crack_ang < 0.045) ? (1.0 - r / 0.72) : 0.0;

        // Pale crushed-concrete lime dust outside transitioning to charcoal blast soot inside
        double cr = 186.0 + 28.0 * n1 + 14.0 * (n2 - 0.5);
        double cg = 182.0 + 26.0 * n1 + 14.0 * (n2 - 0.5);
        double cb = 172.0 + 24.0 * n1 + 12.0 * (n2 - 0.5);
        cr = cr * (1.0 - 0.68 * scorch) + 34.0 * (0.68 * scorch);
        cg = cg * (1.0 - 0.68 * scorch) + 32.0 * (0.68 * scorch);
        cb = cb * (1.0 - 0.68 * scorch) + 30.0 * (0.68 * scorch);
        if (crack > 0.15) {
          cr *= (1.0 - 0.70 * crack);
          cg *= (1.0 - 0.70 * crack);
          cb *= (1.0 - 0.70 * crack);
        }
        const double alpha = std::clamp(dust_a * (0.62 + 0.34 * n1) + 0.28 * scorch + 0.45 * crack, 0.0, 0.94) *
                             std::clamp((1.0 - r) * 5.0, 0.0, 1.0);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = static_cast<std::uint8_t>(std::clamp(cr, 0.0, 255.0));
        px[o + 1] = static_cast<std::uint8_t>(std::clamp(cg, 0.0, 255.0));
        px[o + 2] = static_cast<std::uint8_t>(std::clamp(cb, 0.0, 255.0));
        px[o + 3] = static_cast<std::uint8_t>(std::clamp(alpha * 255.0, 0.0, 255.0));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_demolition_fallout_decal");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

fs::ShaderPatchPtr createArchitecturalPbrPatch(
    double bump_strength,
    double roughness,
    double ao_crevice,
    double sky_refl,
    double fracture_damage) {
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = "ms_arch_pbr_microrelief_v1";
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform(
      "uMsArchPbr1",
      fs::uniform(fs::Vector4(
          std::clamp(bump_strength, 0.0, 1.5),
          std::clamp(roughness, 0.04, 0.98),
          std::clamp(ao_crevice, 0.0, 1.0),
          std::clamp(sky_refl, 0.0, 1.2))));
  patch->uniform(
      "uMsArchPbr2",
      fs::uniform(fs::Vector4(std::clamp(fracture_damage, 0.0, 1.0), 0.0, 0.0, 0.0)));

  patch->after(
      fs::ShaderPatch::Vertex,
      "common",
      "varying vec3 vMsWorldPos;\n"
      "varying vec3 vMsLocalPos;\n"
      "varying vec2 vMsUv;\n");
  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "vec4 msWp4 = vec4(transformed, 1.0);\n"
      "#ifdef USE_INSTANCING\n"
      "  msWp4 = instanceMatrix * msWp4;\n"
      "#endif\n"
      "msWp4 = modelMatrix * msWp4;\n"
      "vMsWorldPos = msWp4.xyz;\n"
      "vMsLocalPos = transformed;\n"
      "#ifdef USE_MAP\n"
      "  vMsUv = uv;\n"
      "#else\n"
      "  vMsUv = vec2(0.5, 0.5);\n"
      "#endif\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\n"
      "uniform vec4 uMsArchPbr1;\n"
      "uniform vec4 uMsArchPbr2;\n"
      "varying vec3 vMsWorldPos;\n"
      "varying vec3 vMsLocalPos;\n"
      "varying vec2 vMsUv;\n"
      "float msArchHash(vec2 p) {\n"
      "  vec3 p3 = fract(vec3(p.xyx) * 0.1031);\n"
      "  p3 += dot(p3, p3.yzx + 33.33);\n"
      "  return fract((p3.x + p3.y) * p3.z);\n"
      "}\n"
      "float msArchNoise(vec2 p) {\n"
      "  vec2 i = floor(p);\n"
      "  vec2 f = fract(p);\n"
      "  vec2 u = f * f * (3.0 - 2.0 * f);\n"
      "  return mix(mix(msArchHash(i), msArchHash(i + vec2(1.0, 0.0)), u.x),\n"
      "             mix(msArchHash(i + vec2(0.0, 1.0)), msArchHash(i + vec2(1.0, 1.0)), u.x), u.y);\n"
      "}\n"
      "vec3 msDaylightSkyEnv(vec3 R, float rough) {\n"
      "  float up = clamp(R.y, -1.0, 1.0);\n"
      "  vec3 gnd = vec3(0.24, 0.25, 0.26);\n"
      "  vec3 hor = vec3(0.76, 0.84, 0.92);\n"
      "  vec3 zen = vec3(0.32, 0.55, 0.86);\n"
      "  vec3 env = (up < 0.0) ? mix(hor, gnd, smoothstep(0.0, -0.55, up))\n"
      "                        : mix(hor, zen, smoothstep(0.0, 0.78, up));\n"
      "  vec3 sunDir = normalize(vec3(-0.52, 0.65, 0.55));\n"
      "  float sunSpec = pow(max(0.0, dot(R, sunDir)), mix(72.0, 5.0, rough));\n"
      "  float cloudBand = 0.5 + 0.5 * sin(R.x * 7.0 + R.z * 5.0 + R.y * 9.0);\n"
      "  env = mix(env, vec3(0.95, 0.96, 0.98), cloudBand * smoothstep(0.04, 0.45, up) * (1.0 - 0.5 * rough) * 0.45);\n"
      "  env += vec3(1.65, 1.52, 1.32) * sunSpec * (1.0 - 0.65 * rough);\n"
      "  return env;\n"
      "}\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "clipping_planes_fragment",
      "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");

  // 1) Architectural weathering variation, panel-joint crevice AO, ground splash & dynamic impact cracks on albedo!
  patch->after(
      fs::ShaderPatch::Fragment,
      "map_fragment",
      "{\n"
      "  float aoStr = uMsArchPbr1.z;\n"
      "  float dmg = uMsArchPbr2.x;\n"
      "  if (aoStr > 0.01) {\n"
      "    // Subtle macro concrete weathering & rainwater staining across the full 43m x 36m facade!\n"
      "    float wMacro = msArchNoise(vMsWorldPos.xy * 0.14 + vMsWorldPos.zy * 0.11);\n"
      "    float wStreak = msArchNoise(vec2(vMsWorldPos.x * 1.45 + vMsWorldPos.z * 0.9, vMsWorldPos.y * 0.22));\n"
      "    float grime = 1.0 - aoStr * (0.14 * (1.0 - wMacro) + 0.12 * smoothstep(0.55, 0.95, wStreak));\n"
      "    // Crevice AO along outer precast panel seams (Fugen) & recessed window openings!\n"
      "    vec2 fuv = fract(vMsUv);\n"
      "    float seamD = min(min(fuv.x, 1.0 - fuv.x), min(fuv.y, 1.0 - fuv.y));\n"
      "    float seamAo = mix(0.68, 1.0, smoothstep(0.0, 0.055, seamD));\n"
      "    // Ground-level moisture/dirt splash darkening near sidewalk & basement plinth!\n"
      "    float gndSplash = mix(0.76, 1.0, smoothstep(0.15, 2.35, vMsWorldPos.y));\n"
      "    diffuseColor.rgb *= grime * mix(1.0, seamAo, aoStr) * mix(1.0, gndSplash, aoStr * 0.7);\n"
      "  }\n"
      "  if (dmg > 0.04) {\n"
      "    // Jagged dark stress/impact crack veins & light pulverized concrete spall halo on fractured slabs!\n"
      "    float c1 = abs(msArchNoise(vMsLocalPos.xy * 3.4 + vMsLocalPos.yz * 2.7 + 1.3) - 0.5);\n"
      "    float c2 = abs(msArchNoise(vMsLocalPos.xy * 7.8 - vMsLocalPos.xz * 6.2 + 4.1) - 0.5);\n"
      "    float crack = smoothstep(0.045, 0.008, min(c1, c2 * 1.15)) * dmg;\n"
      "    float spall = smoothstep(0.11, 0.035, c1) * (1.0 - crack) * dmg * 0.35;\n"
      "    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.78, 0.77, 0.74), spall);\n"
      "    diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.08, 0.07, 0.07), crack * 0.85);\n"
      "  }\n"
      "}\n");

  // 2) Mikkelsen Surface-Gradient Per-Pixel Normal Perturbation in View Space (pebble aggregate + recessed Fugen + cracks!)
  patch->after(
      fs::ShaderPatch::Fragment,
      "normal_fragment_maps",
      "{\n"
      "  float bumpStr = uMsArchPbr1.x;\n"
      "  float dmg = uMsArchPbr2.x;\n"
      "  if (bumpStr > 0.01) {\n"
      "    vec2 pCoord = vMsLocalPos.xy * 4.5 + vMsLocalPos.zy * 4.1;\n"
      "    float hPebble = msArchNoise(pCoord * 3.8) * 0.55 + msArchNoise(pCoord * 11.5) * 0.30;\n"
      "    vec2 fuv = fract(vMsUv);\n"
      "    float seamD = min(min(fuv.x, 1.0 - fuv.x), min(fuv.y, 1.0 - fuv.y));\n"
      "    float hSeam = -0.75 * (1.0 - smoothstep(0.0, 0.038, seamD));\n"
      "    float hCrack = -0.90 * dmg * smoothstep(0.055, 0.01, abs(msArchNoise(vMsLocalPos.xy * 3.4 + vMsLocalPos.yz * 2.7 + 1.3) - 0.5));\n"
      "    float hVal = hPebble + hSeam + hCrack;\n"
      "    vec3 vdx = dFdx(-vViewPosition);\n"
      "    vec3 vdy = dFdy(-vViewPosition);\n"
      "    vec3 r1 = cross(vdy, normal);\n"
      "    vec3 r2 = cross(normal, vdx);\n"
      "    float det = dot(vdx, r1);\n"
      "    if (abs(det) > 1e-6) {\n"
      "      float dhdx = dFdx(hVal);\n"
      "      float dhdy = dFdy(hVal);\n"
      "      vec3 surfGrad = sign(det) * (dhdx * r1 + dhdy * r2) / max(1e-5, abs(det));\n"
      "      normal = normalize(normal - clamp(surfGrad * (bumpStr * 0.14), vec3(-0.34), vec3(0.34)));\n"
      "    }\n"
      "  }\n"
      "}\n");

  // 3) Daylight Sky Fresnel Reflection (crisp sky/cloud glint on glazing & car paint, subtle mineral sheen on concrete!)
  patch->before(
      fs::ShaderPatch::Fragment,
      "opaque_fragment",
      "{\n"
      "  float rough = uMsArchPbr1.y;\n"
      "  float reflAmt = uMsArchPbr1.w;\n"
      "  if (reflAmt > 0.01) {\n"
      "    vec3 V = normalize(vViewPosition);\n"
      "    float ndotv = max(0.0, dot(normal, V));\n"
      "    vec3 rView = reflect(-V, normal);\n"
      "    vec3 rWorld = normalize(transpose(mat3(viewMatrix)) * rView);\n"
      "    float f0 = mix(0.035, 0.08, 1.0 - rough);\n"
      "    float fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);\n"
      "    vec3 env = msDaylightSkyEnv(rWorld, rough);\n"
      "    outgoingLight += env * fresnel * reflAmt * (1.25 - 0.70 * rough);\n"
      "  }\n"
      "  if (!gl_FrontFacing && dot(uMsClipPlane.xyz, uMsClipPlane.xyz) > 0.01) {\n"
      "    float hatch = step(0.5, fract((vMsWorldPos.x + vMsWorldPos.y + vMsWorldPos.z) * 24.0));\n"
      "    outgoingLight = mix(outgoingLight, vec3(0.96, 0.56, 0.16) * (0.50 + 0.40 * hatch), 0.45);\n"
      "  }\n"
      "}\n");
  return patch;
}

fs::MaterialPtr createVolumetricPlumeMaterial(
    double point_size_px,
    bool fiery,
    const char* name) {
  static const char* kPlumeVs = R"GLSL(
uniform float uPointSize;
varying vec3 vColor;
varying float vSeed;
void main() {
  vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPos;
#ifdef USE_COLOR
  vColor = color;
#else
  vColor = vec3(0.76, 0.74, 0.70);
#endif
  vSeed = dot(position, vec3(13.7, 29.3, 17.9));
  // Smooth metric-consistent perspective scaling so both 4 m studio and 63 m 11-story clouds billow richly!
  float persp = clamp(12.0 / max(1.4, -mvPos.z), 0.58, 2.25);
  gl_PointSize = clamp(uPointSize * persp, 12.0, 148.0);
}
)GLSL";
  static const char* kPlumeFs = R"GLSL(
uniform float uFiery;
uniform sampler2D tPlumeDepth;
uniform vec2 uViewportSize;
uniform vec2 uCamNearFar;
uniform float uHasDepth;
varying vec3 vColor;
varying float vSeed;

float plHash(vec2 p) {
  vec3 p3 = fract(vec3(p.xyx) * 0.1031);
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.x + p3.y) * p3.z);
}
float plNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(plHash(i), plHash(i + vec2(1.0, 0.0)), u.x),
             mix(plHash(i + vec2(0.0, 1.0)), plHash(i + vec2(1.0, 1.0)), u.x), u.y);
}
float plLinearDepth(float d, float nZ, float fZ) {
  float zNdc = d * 2.0 - 1.0;
  return (2.0 * nZ * fZ) / max(0.0001, fZ + nZ - zNdc * (fZ - nZ));
}

void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  float r2 = dot(p, p);
  if (r2 > 1.0) discard;

  // Per-puff random rotation + 3-octave volumetric cauliflower fBM billow!
  float cs = cos(vSeed), sn = sin(vSeed);
  vec2 rp = mat2(cs, -sn, sn, cs) * p;
  vec2 off = vec2(fract(vSeed * 0.17) * 19.0, fract(vSeed * 0.31) * 19.0);
  float n1 = plNoise(rp * 2.4 + off);
  float n2 = plNoise(rp * 5.2 - off * 0.7);
  float n3 = plNoise(rp * 10.4 + off * 1.3);
  float fbm = 0.56 * n1 + 0.30 * n2 + 0.14 * n3;

  float radial = clamp(1.0 - r2 * (0.76 + 0.44 * (1.0 - fbm)), 0.0, 1.0);
  float density = pow(radial, 1.55) * (0.52 + 0.68 * fbm);

  // True Hardware Depth-Buffer Soft Particles: smoothly melts dust into walls, cars & asphalt (zero hard cut lines!)
  float softFade = 1.0;
  if (uHasDepth > 0.5) {
    vec2 suv = clamp(gl_FragCoord.xy / max(vec2(1.0), uViewportSize), vec2(0.001), vec2(0.999));
    float sceneZ = plLinearDepth(texture(tPlumeDepth, suv).r, uCamNearFar.x, uCamNearFar.y);
    float partZ = plLinearDepth(gl_FragCoord.z, uCamNearFar.x, uCamNearFar.y);
    float softSpan = max(0.55, uCamNearFar.y * 0.0065);
    softFade = smoothstep(0.0, softSpan, max(0.0, sceneZ - partZ));
  }

  if (uFiery > 0.5) {
    vec3 flame = mix(vec3(1.15, 0.24, 0.04), vec3(1.88, 1.42, 0.64), smoothstep(0.16, 0.84, density));
    gl_FragColor = vec4(flame * (0.55 + 0.95 * vColor.r), density * softFade * 0.80);
  } else {
    // Directional Volumetric Self-Shadowing (Beer-Lambert sunlit upper-left cream crest vs cool shadowed underside!)
    vec2 sun2d = normalize(vec2(-0.55, -0.70));  // Upper-left raking sun in gl_PointCoord space (-Y = up!)
    float sunDot = clamp(dot(p, sun2d) * 0.62 + 0.48, 0.0, 1.0);
    // Secondary sample toward sun for genuine multi-lobe volumetric self-shadowing!
    vec2 rpSun = mat2(cs, -sn, sn, cs) * (p + sun2d * 0.22);
    float occ = plNoise(rpSun * 2.4 + off);
    float selfLit = clamp(0.52 + 0.54 * sunDot + 0.26 * (fbm - occ), 0.36, 1.18);
    vec3 warmCrest = vColor * vec3(1.06, 1.03, 0.96);
    vec3 coolCore = vColor * vec3(0.68, 0.72, 0.77);
    vec3 col = mix(coolCore, warmCrest, clamp((selfLit - 0.36) / 0.82, 0.0, 1.0));
    gl_FragColor = vec4(col, clamp(density * softFade * 0.54, 0.0, 0.86));
  }
}
)GLSL";
  auto uDepth = fs::uniform(fs::TexturePtr{});
  auto uSize = fs::uniform(fs::Vector2(800.0, 500.0));
  auto uNearFar = fs::uniform(fs::Vector2(0.1, 200.0));
  auto uHasDepth = fs::uniform(0.0);

  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uPointSize"] = fs::uniform(point_size_px);
  uniforms["uFiery"] = fs::uniform(fiery ? 1.0 : 0.0);
  uniforms["tPlumeDepth"] = uDepth;
  uniforms["uViewportSize"] = uSize;
  uniforms["uCamNearFar"] = uNearFar;
  uniforms["uHasDepth"] = uHasDepth;

  fs::MaterialParams mp{};
  mp.vertexColors = true;
  mp.transparent = true;
  mp.depthWrite = false;
  mp.blending = fiery ? fs::Blending::Additive : fs::Blending::Normal;
  mp.toneMapped = true;
  mp.name = name;
  auto mat = fs::shaderMaterial(kPlumeVs, kPlumeFs, std::move(uniforms), mp);
  mat->onBeforeRender = [uDepth, uSize, uNearFar, uHasDepth](fs::Renderer& r, fs::Scene&, fs::Camera& cam) {
    const auto activeRt = r.getRenderTarget();
    const int w = std::max(64, activeRt ? activeRt->width : r.bufferWidth());
    const int h = std::max(64, activeRt ? activeRt->height : r.bufferHeight());
    auto& refRt = sharedRefractionTarget();
    if (!refRt || refRt->width != w || refRt->height != h) {
      refRt = fs::make<fs::RenderTarget>(w, h, true, 1);
      refRt->depthTexture = true;
      refRt->halfFloat = false;
      refRt->texture->minFilter = fs::Filter::Linear;
      refRt->texture->magFilter = fs::Filter::Linear;
    }
    if (r.copyColorDepth(refRt, activeRt) && refRt->depthMap) {
      uDepth->value = refRt->depthMap;
      uHasDepth->value = 1.0;
    } else {
      uHasDepth->value = 0.0;
    }
    uSize->value = fs::Vector2(static_cast<double>(w), static_cast<double>(h));
    uNearFar->value = fs::Vector2(std::max(0.01, cam.near), std::max(1.0, cam.far));
  };
  return mat;
}

// 256x256 Paved 2-Lane Bridge Asphalt Roadway Deck Texture (painted white shoulder lines, dashed amber centerline & tire wear!)
fs::TexturePtr proceduralBridgeRoadwayDeckTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS - 1);  // Across bridge width Z: 0..1
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS - 1);  // Along bridge span X: 0..1
        const double coarse = hash01(x / 4, y / 4, 0x62a1u);
        const double grit = hash01(x, y, 0x91e5u);
        // Subtle darkened dual wheel-track wear in each lane (v ~ 0.28 and 0.72)
        const double tr1 = std::exp(-((v - 0.28) * (v - 0.28)) * 95.0);
        const double tr2 = std::exp(-((v - 0.72) * (v - 0.72)) * 95.0);
        const double wear = 1.0 - 0.14 * (tr1 + tr2);
        double base = (66.0 + 18.0 * coarse + 14.0 * (grit - 0.5)) * wear;
        double r = base * 0.98, g = base * 1.00, b = base * 1.05;

        // Concrete raised sidewalk curbs along outermost deck edges (v < 0.08 or v > 0.92)
        if (v < 0.085 || v > 0.915) {
          const double cb = 166.0 + 16.0 * coarse + 12.0 * (grit - 0.5);
          r = cb * 1.01; g = cb * 1.00; b = cb * 0.97;
        } else if ((v > 0.105 && v < 0.130) || (v > 0.870 && v < 0.895)) {
          // Crisp painted white shoulder edge lines (slightly weathered by asphalt grit)
          const double paint = 0.86 + 0.14 * grit;
          r = 228.0 * paint; g = 230.0 * paint; b = 226.0 * paint;
        } else if (std::abs(v - 0.50) < 0.015 && (u < 0.56)) {
          // Dashed warm golden-white roadway centerline
          const double paint = 0.88 + 0.12 * grit;
          r = 238.0 * paint; g = 204.0 * paint; b = 108.0 * paint;
        }
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(r, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(g, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(b, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_bridge_roadway_deck");
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// 256x256 Seamless Non-Repeating Wrapped fBM Alpine Granite & Moss Micro-Texture (zero periodic stripes!)
fs::TexturePtr proceduralCanyonCliffRockTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 256;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    auto smoothN = [](double fx, double fy, int per, std::uint32_t seed) -> double {
      const int x0 = ((static_cast<int>(std::floor(fx)) % per) + per) % per;
      const int y0 = ((static_cast<int>(std::floor(fy)) % per) + per) % per;
      const int x1 = (x0 + 1) % per;
      const int y1 = (y0 + 1) % per;
      const double tx = fx - std::floor(fx);
      const double ty = fy - std::floor(fy);
      const double sx = tx * tx * (3.0 - 2.0 * tx);
      const double sy = ty * ty * (3.0 - 2.0 * ty);
      const double a = hash01(x0, y0, seed);
      const double b = hash01(x1, y0, seed);
      const double c = hash01(x0, y1, seed);
      const double d = hash01(x1, y1, seed);
      return (a + (b - a) * sx) * (1.0 - sy) + (c + (d - c) * sx) * sy;
    };
    for (int y = 0; y < kS; ++y) {
      const double v = static_cast<double>(y) / static_cast<double>(kS);
      for (int x = 0; x < kS; ++x) {
        const double u = static_cast<double>(x) / static_cast<double>(kS);
        const double f1 = smoothN(u * 4.0, v * 4.0, 4, 0x45c3u);
        const double f2 = smoothN(u * 10.0, v * 10.0, 10, 0x89d1u);
        const double f3 = smoothN(u * 24.0, v * 24.0, 24, 0x2b77u);
        const double grit = hash01(x, y, 0x6f19u);
        const double fbm = 0.50 * f1 + 0.30 * f2 + 0.14 * f3 + 0.06 * grit;
        // Subtle organic rock cleavage & neutral luminance so per-vertex alpine biome colors shine naturally!
        const double cleft = (std::abs(f2 - 0.5) < 0.045) ? 0.86 : 1.0;
        const double base = (176.0 + 76.0 * (fbm - 0.45)) * cleft;
        putPx(px, kS, kS, x, y,
              static_cast<std::uint8_t>(std::clamp(base * 1.01, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(base * 1.00, 0.0, 255.0)),
              static_cast<std::uint8_t>(std::clamp(base * 0.98, 0.0, 255.0)));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_canyon_cliff_rock");
    tex->repeat.set(2.0, 2.0);
    return tex;
  }();
  return cached;
}

// Photorealistic Animated Flowing River Water Shader (GLSL ES 3.00):
// Multi-octave Gerstner ripples flowing downstream (+Z), Schlick Fresnel sky/cloud reflection,
// golden-hour sun glitter path, deep emerald-teal water absorption, riverbank & pier wake foam, and aerial fog!
fs::MaterialPtr createRealisticRiverWaterMaterial(
    double half_span_m,
    double flow_speed,
    const char* name) {
  static const char* kRiverVs = R"GLSL(
varying vec3 vWorldPos;
varying float vCamDist;
void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  vCamDist = max(0.1, -mv.z);
  gl_Position = projectionMatrix * mv;
}
)GLSL";
  static const char* kRiverFs = R"GLSL(
uniform float uTime;
uniform float uHalfSpan;
uniform float uFlowSpeed;
uniform vec4 uMsClipPlane;
varying vec3 vWorldPos;
varying float vCamDist;

float rwHash(vec2 p) {
  vec3 p3 = fract(vec3(p.xyx) * 0.1031);
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.x + p3.y) * p3.z);
}
float rwNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(rwHash(i), rwHash(i + vec2(1.0, 0.0)), u.x),
             mix(rwHash(i + vec2(0.0, 1.0)), rwHash(i + vec2(1.0, 1.0)), u.x), u.y);
}
float rwWaveH(vec2 xz, float t) {
  vec2 p1 = xz * 0.16 + vec2(0.0, -t * 0.55);
  vec2 p2 = xz * 0.42 + vec2(t * 0.18, -t * 1.05);
  vec2 p3 = xz * 1.15 + vec2(-t * 0.30, -t * 1.85);
  float w = 0.52 * sin(p1.x * 2.1 + p1.y * 2.8 + rwNoise(p1 * 1.4) * 2.2)
          + 0.30 * rwNoise(p2 * 2.4)
          + 0.18 * rwNoise(p3 * 3.1);
  return w;
}

void main() {
  if (dot(vWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;

  float t = uTime * max(0.3, uFlowSpeed);
  vec2 xz = vWorldPos.xz;
  // Analytic finite-difference animated surface normal for sparkling flowing ripples!
  float eps = 0.22;
  float h0 = rwWaveH(xz, t);
  float hx = rwWaveH(xz + vec2(eps, 0.0), t);
  float hz = rwWaveH(xz + vec2(0.0, eps), t);
  vec3 N = normalize(vec3((h0 - hx) * 0.48, 1.0, (h0 - hz) * 0.48));

  vec3 V = normalize(cameraPosition - vWorldPos);
  float ndotv = clamp(dot(N, V), 0.0, 1.0);
  // Water Schlick Fresnel (IOR = 1.333 -> F0 = 0.02)
  float fresnel = clamp(0.025 + 0.975 * pow(1.0 - ndotv, 4.6), 0.03, 0.95);

  // Synchronized Golden-Hour Sun Direction (+X, +Y, +Z matching PE 0.2 GI sun!)
  vec3 sunDir = normalize(vec3(0.55, 0.60, 0.52));
  vec3 R = reflect(-V, N);
  float up = clamp(R.y, 0.0, 1.0);
  // Crisp alpine sky, sunlit cumulus clouds & subtle warm horizon glow reflected in the flowing river!
  vec3 skyHor = vec3(0.84, 0.88, 0.92);
  vec3 skyZen = vec3(0.24, 0.48, 0.82);
  vec3 skyRefl = mix(skyHor, skyZen, smoothstep(0.0, 0.65, up));
  float clouds = smoothstep(0.46, 0.78, rwNoise(R.xz / max(0.18, R.y + 0.28) * 1.8 + vec2(0.4, 0.2)));
  skyRefl = mix(skyRefl, vec3(0.98, 0.95, 0.88), clouds * smoothstep(0.03, 0.35, up) * 0.52);
  // Subtle dark mountain/canyon wall reflection near the banks
  float bankRefl = smoothstep(uHalfSpan * 0.42, uHalfSpan * 0.98, abs(xz.x)) * (1.0 - smoothstep(0.05, 0.32, up));
  skyRefl = mix(skyRefl, vec3(0.14, 0.18, 0.16), bankRefl * 0.65);

  // Deep emerald-teal glacial river water body with subtle under-bridge shadow darkening!
  float underBridge = exp(-pow(xz.y / 5.5, 2.0)) * smoothstep(uHalfSpan + 2.0, uHalfSpan - 3.0, abs(xz.x));
  vec3 deepWater = vec3(0.024, 0.145, 0.185);
  vec3 shallowWater = vec3(0.068, 0.275, 0.275);
  float shoreT = smoothstep(uHalfSpan * 0.55, uHalfSpan * 1.02, abs(xz.x));
  vec3 waterBody = mix(deepWater, shallowWater, shoreT) * (1.0 - 0.42 * underBridge);

  // Sun specular glitter path across flowing wave crests (dual-lobe crisp + broad golden shimmer!)
  vec3 H = normalize(sunDir + V);
  float ndoth = max(0.0, dot(N, H));
  float sunGlint = pow(ndoth, 240.0) * 3.8 + pow(ndoth, 36.0) * 0.48;
  vec3 sunCol = vec3(1.0, 0.91, 0.72) * sunGlint * (1.0 - 0.65 * underBridge);

  // Natural white-water shoreline rapids & river-pier downstream V-wake foam streaks!
  float foamNoise = rwNoise(xz * 0.75 + vec2(0.0, -t * 1.45)) * 0.65 + rwNoise(xz * 1.8 + vec2(0.2, -t * 2.2)) * 0.35;
  float shoreFoam = smoothstep(uHalfSpan * 0.84, uHalfSpan * 1.04, abs(xz.x)) * smoothstep(0.42, 0.76, foamNoise);
  float pierX = uHalfSpan * 0.38;
  float pierWake = exp(-pow((abs(xz.x) - pierX) / (1.8 + max(0.0, xz.y) * 0.18), 2.0))
                 * smoothstep(-4.5, 1.5, xz.y) * smoothstep(22.0, 2.5, xz.y) * smoothstep(0.36, 0.74, foamNoise);
  float crestFoam = smoothstep(0.64, 0.88, h0 * 0.5 + 0.5) * smoothstep(0.60, 0.86, foamNoise) * 0.38;
  float foam = clamp(shoreFoam * 0.84 + pierWake * 0.68 + crestFoam, 0.0, 0.90);

  vec3 col = mix(waterBody, skyRefl, fresnel) + sunCol;
  col = mix(col, vec3(0.90, 0.94, 0.97), foam);

  // Smooth atmospheric valley distance haze blending the 420m river seamlessly into the distant horizon!
  float fogT = smoothstep(uHalfSpan * 3.6, uHalfSpan * 12.5, vCamDist);
  col = mix(col, vec3(0.77, 0.84, 0.91), fogT);

#ifdef TONE_MAPPING
  col = toneMapping(col);
#endif
  gl_FragColor = linearToOutputTexel(vec4(col, 0.94));
}
)GLSL";
  auto uTime = fs::uniform(0.0);
  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uTime"] = uTime;
  uniforms["uHalfSpan"] = fs::uniform(std::max(10.0, half_span_m));
  uniforms["uFlowSpeed"] = fs::uniform(std::max(0.2, flow_speed));
  uniforms["uMsClipPlane"] = sharedClipPlaneUniform();

  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = true;
  mp.side = fs::Side::Double;
  mp.toneMapped = true;
  mp.name = name;
  auto mat = fs::shaderMaterial(kRiverVs, kRiverFs, std::move(uniforms), mp);
  mat->onBeforeRender = [uTime](fs::Renderer&, fs::Scene&, fs::Camera&) {
    if (auto* tv = std::get_if<double>(&uTime->value)) {
      *tv += 0.018;
    }
  };
  return mat;
}

// 128x128 Concentric Alpha-Feathered White-Water Impact Ripple Ring Texture (zero hard square borders!)
fs::TexturePtr proceduralWaterRippleRingTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 0);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double nx = (static_cast<double>(x) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double ny = (static_cast<double>(y) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double r = std::hypot(nx, ny);
        const double ang = std::atan2(ny, nx);
        const double chop = 0.78 + 0.22 * std::sin(ang * 11.0 + r * 14.0) * std::cos(ang * 7.0 - r * 9.0);
        const double n = hash01(x / 2, y / 2, 0x71b5u);
        // Three crisp concentric expanding white-water shockwave rings!
        const double r1 = std::exp(-std::pow((r - 0.82) / 0.085, 2.0));
        const double r2 = std::exp(-std::pow((r - 0.58) / 0.075, 2.0)) * 0.74;
        const double r3 = std::exp(-std::pow((r - 0.34) / 0.090, 2.0)) * 0.52;
        const double edge_fade = std::clamp((1.0 - r) * 6.0, 0.0, 1.0);
        const double a = std::clamp((r1 + r2 + r3) * chop * (0.72 + 0.28 * n) * edge_fade, 0.0, 0.94);
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = static_cast<std::uint8_t>(std::clamp(228.0 + 26.0 * n, 0.0, 255.0));
        px[o + 1] = static_cast<std::uint8_t>(std::clamp(242.0 + 13.0 * n, 0.0, 255.0));
        px[o + 2] = 255;
        px[o + 3] = static_cast<std::uint8_t>(std::clamp(a * 255.0, 0.0, 255.0));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_water_ripple_ring");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

// 128x128 Asymmetric Sunlit Broadleaf Twig-and-Leaf Sprig Sprite (bright sunlit chlorophyll so backlit leaves never turn black!)
fs::TexturePtr proceduralTornLeafClusterTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 0);
    struct LeafSpec { double cx, cy, ang, rx, ry, shade; };
    // Natural asymmetric 5-leaf oak/beech twig spray (varied leaf sizes & angles along a curved stem, NOT a radial star!)
    const LeafSpec leaves[5] = {
        { 0.06,  0.52, -0.14, 0.21, 0.34, 1.08},
        {-0.34,  0.22,  0.64, 0.19, 0.31, 0.98},
        { 0.36,  0.14, -0.78, 0.18, 0.30, 1.04},
        {-0.28, -0.26,  0.86, 0.17, 0.27, 0.92},
        { 0.28, -0.34, -0.92, 0.15, 0.24, 0.95},
    };
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const double nx = (static_cast<double>(x) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double ny = (static_cast<double>(y) / static_cast<double>(kS - 1)) * 2.0 - 1.0;
        const double n = hash01(x / 2, y / 2, 0x51a7u);
        double best_a = 0.0;
        double r_col = 0.0, g_col = 0.0, b_col = 0.0;

        // Slender slightly curved woody twig stem
        const double stem_x = 0.06 * std::sin(ny * 2.6 + 0.4);
        if (ny > -0.84 && ny < 0.42 && std::abs(nx - stem_x) < 0.024) {
          best_a = 0.95;
          r_col = 112.0 + 22.0 * n;
          g_col = 86.0 + 18.0 * n;
          b_col = 56.0 + 12.0 * n;
        }
        for (const auto& lf : leaves) {
          const double dx = nx - lf.cx, dy = ny - lf.cy;
          const double ca = std::cos(lf.ang), sa = std::sin(lf.ang);
          const double lx = dx * ca + dy * sa;
          const double ly = -dx * sa + dy * ca;
          // Pointed natural oak/linden leaf blade with subtle serrated edge & bright central midrib vein!
          const double taper = std::max(0.32, 1.0 - 0.52 * std::clamp(ly / lf.ry, -1.0, 1.0));
          const double serr = 1.0 + 0.07 * std::sin(ly * 26.0);
          const double u = lx / (lf.rx * taper * serr);
          const double v = ly / lf.ry;
          const double d = std::hypot(u, v);
          if (d < 1.0) {
            const double edge = std::clamp((1.0 - d) * 7.5, 0.0, 1.0);
            const double vein = 1.0 + 0.16 * std::exp(-std::pow(u * 6.0, 2.0));
            const double tip_sun = 0.94 + 0.12 * std::clamp(v * 0.5 + 0.5, 0.0, 1.0);
            if (edge > best_a) {
              best_a = edge;
              const double sh = lf.shade * vein * tip_sun * (0.88 + 0.16 * n);
              r_col = std::clamp(166.0 * sh, 0.0, 255.0);
              g_col = std::clamp(212.0 * sh, 0.0, 255.0);
              b_col = std::clamp(98.0 * sh, 0.0, 255.0);
            }
          }
        }
        const std::size_t o = static_cast<std::size_t>((y * kS + x) * 4);
        px[o + 0] = static_cast<std::uint8_t>(std::clamp(r_col, 0.0, 255.0));
        px[o + 1] = static_cast<std::uint8_t>(std::clamp(g_col, 0.0, 255.0));
        px[o + 2] = static_cast<std::uint8_t>(std::clamp(b_col, 0.0, 255.0));
        px[o + 3] = static_cast<std::uint8_t>(std::clamp(best_a * 255.0, 0.0, 255.0));
      }
    }
    auto tex = makeRepeatSrgbTexture(std::move(px), kS, kS, "proc_torn_leaf_cluster");
    tex->wrapS = fs::Wrapping::ClampToEdge;
    tex->wrapT = fs::Wrapping::ClampToEdge;
    tex->repeat.set(1.0, 1.0);
    return tex;
  }();
  return cached;
}

DriveSimBlastTreePatchHandles createDriveSimBlastTreePatch(bool is_foliage, bool is_branch) {
  DriveSimBlastTreePatchHandles h{};
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = is_foliage ? "ms_ds_tree_foliage_blast_v2"
                          : (is_branch ? "ms_ds_tree_branch_blast_v2" : "ms_ds_tree_bark_blast_v2");
  h.u_blast_a = fs::uniform(fs::Vector4(1.0, 0.0, 0.0, 0.0));
  h.u_blast_b = fs::uniform(fs::Vector4(0.0, 0.2, 0.0, 0.0));
  h.u_blast_c = fs::uniform(fs::Vector4(-1.0, 0.0, 1.0, 0.0));
  h.u_blast_d = fs::uniform(fs::Vector4(1.0, is_branch ? 1.0 : 0.0, 0.0, 0.0));
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform("uDsBlastA", h.u_blast_a);
  patch->uniform("uDsBlastB", h.u_blast_b);
  patch->uniform("uDsBlastC", h.u_blast_c);
  patch->uniform("uDsBlastD", h.u_blast_d);

  patch->after(
      fs::ShaderPatch::Vertex,
      "common",
      "uniform vec4 uDsBlastA;\n"
      "uniform vec4 uDsBlastB;\n"
      "uniform vec4 uDsBlastD;\n"
      "varying vec3 vDsLocalPos;\n"
      "varying float vDsHeightN;\n"
      "varying vec3 vDsWorldPos;\n");

  // Nonlinear arc-length-preserving 2-mode cantilever bending + outer-limb flagging + high-freq flutter!
  patch->after(
      fs::ShaderPatch::Vertex,
      "begin_vertex",
      "{\n"
      "  vDsLocalPos = transformed;\n"
      "  float hN = clamp((transformed.y - uDsBlastB.x) * uDsBlastB.y, 0.0, 1.0);\n"
      "  vDsHeightN = hN;\n"
      "  vec2 radVec = transformed.xz - uDsBlastD.zw;\n"
      "  float radLen = length(radVec);\n"
      "  float ang = uDsBlastA.z * pow(hN, 1.42) + uDsBlastA.w * pow(hN, 2.35);\n"
      "  float clampedA = clamp(ang, -1.46, 1.46);\n"
      "  float spanY = max(0.0, transformed.y - uDsBlastB.x);\n"
      "  float limbFlag = sin(clampedA) * radLen * (0.18 + 0.32 * hN);\n"
      "  float lat = sin(clampedA) * spanY * 0.76 + limbFlag;\n"
      "  float drop = (1.0 - cos(abs(clampedA))) * spanY * 0.60;\n"
      "  float flut = sin(uDsBlastB.w * 22.0 + transformed.x * 5.4 + transformed.z * 4.8 + transformed.y * 2.3)\n"
      "             * uDsBlastB.z * (0.03 + 0.14 * hN * hN + 0.08 * radLen);\n"
      "  transformed.x += uDsBlastA.x * lat - uDsBlastA.y * flut;\n"
      "  transformed.z += uDsBlastA.y * lat + uDsBlastA.x * flut;\n"
      "  transformed.y -= drop;\n"
      "}\n");

  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "{\n"
      "  vec4 dsWp = vec4(transformed, 1.0);\n"
      "  #ifdef USE_INSTANCING\n"
      "    dsWp = instanceMatrix * dsWp;\n"
      "  #endif\n"
      "  vDsWorldPos = (modelMatrix * dsWp).xyz;\n"
      "}\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\n"
      "uniform vec4 uDsBlastA;\n"
      "uniform vec4 uDsBlastC;\n"
      "uniform vec4 uDsBlastD;\n"
      "varying vec3 vDsLocalPos;\n"
      "varying float vDsHeightN;\n"
      "varying vec3 vDsWorldPos;\n");

  // DriveSim High+ FOLIAGE_WRAP backlit subsurface translucency for alpha-tested Poly Haven leaf cards!
  if (is_foliage) {
    patch->after(
        fs::ShaderPatch::Fragment,
        "lights_phong_pars_fragment",
        "void RE_Direct_MsDsFoliage( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {\n"
        "  float dotNL = dot( geometryNormal, directLight.direction );\n"
        "  float wrapNL = clamp( ( dotNL + 0.35 ) / 1.35, 0.0, 1.0 );\n"
        "  float backLight = pow( max( dot( -geometryViewDir, directLight.direction ), 0.0 ), 3.0 );\n"
        "  float transMask = mix( 0.35, 1.0, clamp( -dotNL * 0.5 + 0.5, 0.0, 1.0 ) );\n"
        "  vec3 sssCol = material.diffuseColor * vec3( 1.15, 1.24, 0.68 );\n"
        "  reflectedLight.directDiffuse += ( wrapNL * BRDF_Lambert( material.diffuseColor ) + backLight * transMask * 0.42 * BRDF_Lambert( sssCol ) ) * directLight.color;\n"
        "}\n"
        "#undef RE_Direct\n"
        "#define RE_Direct RE_Direct_MsDsFoliage\n");
  }

  // Jagged mid-trunk splinter snap split + progressive branch limb shearing + per-leaf-card defoliation!
  std::string clip_frag =
      "if (dot(vDsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n"
      "if (uDsBlastC.x > 0.0) {\n"
      "  float jag = 0.032 * sin(atan(vDsLocalPos.z, vDsLocalPos.x) * 7.0 + vDsLocalPos.x * 8.0);\n"
      "  float cutH = uDsBlastC.x + jag;\n"
      "  if (uDsBlastC.y < 0.5 && vDsHeightN > cutH) discard;\n"
      "  if (uDsBlastC.y >= 0.5 && vDsHeightN < cutH) discard;\n"
      "}\n";
  if (is_branch) {
    // Progressive outer limb shearing on DriveSim Bark_branches (preserves central trunk core, rips outer boughs!)
    clip_frag +=
        "if (uDsBlastD.x < 0.995) {\n"
        "  vec2 rVec = vDsLocalPos.xz - uDsBlastD.zw;\n"
        "  float rDist = length(rVec);\n"
        "  if (rDist > 0.22 && vDsHeightN > 0.24) {\n"
        "    float secAng = floor((atan(rVec.y, rVec.x) + 3.14159) * 1.45);\n"
        "    float tier = floor(vDsHeightN * 4.5);\n"
        "    float limbHash = fract(sin(secAng * 19.13 + tier * 73.71) * 43758.5453);\n"
        "    float windBias = clamp(-dot(normalize(rVec + vec2(1e-4)), uDsBlastA.xy) * 0.22, -0.18, 0.22);\n"
        "    float outerBias = clamp((rDist - 0.35) * 0.28, 0.0, 0.32);\n"
        "    if ((limbHash + windBias + outerBias) > uDsBlastD.x) discard;\n"
        "  }\n"
        "}\n";
  }
  if (is_foliage) {
    clip_frag +=
        "if (uDsBlastC.z < 0.995) {\n"
        "  vec2 rVecF = vDsLocalPos.xz - uDsBlastD.zw;\n"
        "  vec3 leafCell = floor(vDsLocalPos * 5.2);\n"
        "  float cardHash = fract(sin(dot(leafCell, vec3(12.9898, 78.233, 37.719))) * 43758.5453);\n"
        "  float windFace = clamp(-dot(normalize(rVecF + vec2(1e-4)), uDsBlastA.xy) * 0.16, -0.14, 0.16);\n"
        "  float stripRank = mix(cardHash, 1.0 - vDsHeightN * 0.35, 0.22) + windFace;\n"
        "  if (stripRank > uDsBlastC.z) discard;\n"
        "}\n";
  }
  patch->after(fs::ShaderPatch::Fragment, "clipping_planes_fragment", clip_frag);

  // Thermal radiation flash leaf/bark scorching tint before & during shock wave arrival!
  if (is_foliage) {
    patch->before(
        fs::ShaderPatch::Fragment,
        "opaque_fragment",
        "if (uDsBlastC.w > 0.01) {\n"
        "  outgoingLight = mix(outgoingLight, outgoingLight * vec3(0.64, 0.44, 0.22), clamp(uDsBlastC.w * 0.85, 0.0, 0.85));\n"
        "}\n");
  } else {
    patch->before(
        fs::ShaderPatch::Fragment,
        "opaque_fragment",
        "if (uDsBlastC.w > 0.01) {\n"
        "  outgoingLight = mix(outgoingLight, outgoingLight * vec3(0.38, 0.30, 0.24), clamp(uDsBlastC.w * 0.62, 0.0, 0.62));\n"
        "}\n");
  }

  h.patch = std::move(patch);
  return h;
}

fs::MaterialPtr createBlastShockwaveShellMaterial(
    fs::UniformPtr& out_intensity,
    const char* name) {
  static constexpr const char* kShockVs = R"GLSL(
varying vec3 vWorldPos;
varying vec3 vWorldNorm;
void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  vWorldNorm = normalize(mat3(modelMatrix) * normal);
  gl_Position = projectionMatrix * viewMatrix * wp;
}
)GLSL";

  static constexpr const char* kShockFs = R"GLSL(
uniform float uIntensity;
varying vec3 vWorldPos;
varying vec3 vWorldNorm;
void main() {
  if (vWorldPos.y < 0.04) discard;
  vec3 V = normalize(cameraPosition - vWorldPos);
  vec3 N = normalize(vWorldNorm);
  float fres = pow(1.0 - clamp(abs(dot(N, V)), 0.0, 1.0), 2.5);
  // Bright Mach-stem ground-contact compression band where hemispherical shock meets terrain!
  float groundBand = exp(-pow(vWorldPos.y / 2.6, 2.0)) * 0.72;
  float alpha = clamp((fres * 0.58 + groundBand * 0.48 + 0.04) * uIntensity, 0.0, 0.68);
  vec3 col = mix(vec3(0.84, 0.91, 0.98), vec3(1.0, 0.92, 0.78), clamp(groundBand + fres * 0.45, 0.0, 1.0));
  gl_FragColor = vec4(col, alpha);
}
)GLSL";

  out_intensity = fs::uniform(0.85);
  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uIntensity"] = out_intensity;
  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = false;
  mp.side = fs::Side::Double;
  mp.name = name;
  return fs::shaderMaterial(kShockVs, kShockFs, std::move(uniforms), mp);
}

fs::MaterialPtr createVolumetricBlastFireballMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_heat,
    const char* name) {
  static constexpr const char* kFbVs = R"GLSL(
uniform float uTime;
uniform float uHeat;
varying vec3 vObjPos;
varying vec3 vWorldPos;
varying vec3 vWorldNorm;
varying float vCrevice;

float fbHash(vec3 p) {
  p = fract(p * 0.3183099 + vec3(0.1, 0.2, 0.3));
  p *= 17.0;
  return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}
float fbNoise(vec3 x) {
  vec3 i = floor(x);
  vec3 f = fract(x);
  f = f * f * (3.0 - 2.0 * f);
  return mix(
    mix(mix(fbHash(i + vec3(0,0,0)), fbHash(i + vec3(1,0,0)), f.x),
        mix(fbHash(i + vec3(0,1,0)), fbHash(i + vec3(1,1,0)), f.x), f.y),
    mix(mix(fbHash(i + vec3(0,0,1)), fbHash(i + vec3(1,0,1)), f.x),
        mix(fbHash(i + vec3(0,1,1)), fbHash(i + vec3(1,1,1)), f.x), f.y), f.z);
}
float fbFbm(vec3 p) {
  float v = 0.0, a = 0.5;
  for (int i = 0; i < 4; ++i) { v += a * fbNoise(p); p *= 2.06; a *= 0.5; }
  return v;
}

void main() {
  // Boiling convective cauliflower mushroom billow displacement!
  vec3 pRoll = position * 2.1 - vec3(0.0, uTime * 1.4, 0.0);
  float n1 = fbFbm(pRoll);
  float n2 = fbFbm(position * 4.4 + vec3(uTime * 0.6, -uTime * 2.2, 0.0));
  float billow = (n1 * 0.72 + n2 * 0.28);
  vec3 disp = position + normal * (billow * 0.56 - 0.16);
  vObjPos = disp;
  vCrevice = clamp(1.0 - billow * 1.25, 0.0, 1.0);
  vec4 wp = modelMatrix * vec4(disp, 1.0);
  vWorldPos = wp.xyz;
  vWorldNorm = normalize(mat3(modelMatrix) * normalize(normal + (disp - position) * 0.9));
  gl_Position = projectionMatrix * viewMatrix * wp;
}
)GLSL";

  static constexpr const char* kFbFs = R"GLSL(
uniform float uTime;
uniform float uHeat;
varying vec3 vObjPos;
varying vec3 vWorldPos;
varying vec3 vWorldNorm;
varying float vCrevice;

float fbHashF(vec3 p) {
  p = fract(p * 0.3183099 + vec3(0.1, 0.2, 0.3));
  p *= 17.0;
  return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}
float fbNoiseF(vec3 x) {
  vec3 i = floor(x);
  vec3 f = fract(x);
  f = f * f * (3.0 - 2.0 * f);
  return mix(
    mix(mix(fbHashF(i + vec3(0,0,0)), fbHashF(i + vec3(1,0,0)), f.x),
        mix(fbHashF(i + vec3(0,1,0)), fbHashF(i + vec3(1,1,0)), f.x), f.y),
    mix(mix(fbHashF(i + vec3(0,0,1)), fbHashF(i + vec3(1,0,1)), f.x),
        mix(fbHashF(i + vec3(0,1,1)), fbHashF(i + vec3(1,1,1)), f.x), f.y), f.z);
}
void main() {
  if (vWorldPos.y < 0.05) discard;
  vec3 q = vObjPos * 3.8 - vec3(0.0, uTime * 2.1, 0.0);
  float turb = fbNoiseF(q) * 0.62 + fbNoiseF(q * 2.25) * 0.38;
  vec3 N = normalize(vWorldNorm);
  vec3 V = normalize(cameraPosition - vWorldPos);
  vec3 sunDir = normalize(vec3(0.49, 0.73, 0.48));
  float ndl = max(0.0, dot(N, sunDir));
  float ndv = clamp(abs(dot(N, V)), 0.0, 1.0);

  // Authentic convective detonation temperature ramp: dark billowing charcoal soot caps over incandescent core fissures!
  float turbHi = fbNoiseF(q * 4.6);
  float billowCap = smoothstep(0.24, 0.76, (1.0 - vCrevice) * 0.62 + (1.0 - turb) * 0.38);
  float coreTemp = clamp(uHeat * (0.14 + 1.22 * vCrevice + 0.44 * turbHi) - billowCap * 0.52 - (1.0 - ndv) * 0.24, 0.0, 1.45);
  vec3 sootSmoke = mix(vec3(0.06, 0.055, 0.052), vec3(0.24, 0.20, 0.17), ndl * 0.72 + turb * 0.28);
  vec3 deepRed   = vec3(0.76, 0.14, 0.02);
  vec3 orange    = vec3(1.16, 0.46, 0.06);
  vec3 whiteHot  = vec3(1.55, 1.38, 0.90);

  vec3 col = sootSmoke;
  col = mix(col, deepRed, smoothstep(0.16, 0.44, coreTemp));
  col = mix(col, orange, smoothstep(0.42, 0.76, coreTemp));
  col = mix(col, whiteHot, smoothstep(0.74, 1.12, coreTemp));

  float edgeSoft = smoothstep(0.02, 0.30, ndv + turb * 0.24);
  float alpha = clamp(edgeSoft * clamp(uHeat * 1.35 + 0.42, 0.0, 0.96), 0.0, 0.96);
  gl_FragColor = vec4(col, alpha);
}
)GLSL";

  out_time = fs::uniform(0.0);
  out_heat = fs::uniform(1.0);
  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uTime"] = out_time;
  uniforms["uHeat"] = out_heat;
  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = true;
  mp.side = fs::Side::Double;
  mp.toneMapped = true;
  mp.name = name;
  return fs::shaderMaterial(kFbVs, kFbFs, std::move(uniforms), mp);
}

fs::MaterialPtr createEastMachWallMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_intensity,
    const char* name) {
  static constexpr const char* kWallVs = R"GLSL(
varying vec2 vUv;
varying vec3 vWorldPos;
void main() {
  vUv = uv;
  // Gentle cylindrical Mach-stem bow: center leads slightly Westward while flanks curve Eastward!
  vec3 pos = position;
  float zNorm = (uv.x - 0.5) * 2.0;
  pos.z += (zNorm * zNorm) * 4.8;
  vec4 wp = modelMatrix * vec4(pos, 1.0);
  vWorldPos = wp.xyz;
  gl_Position = projectionMatrix * viewMatrix * wp;
}
)GLSL";

  static constexpr const char* kWallFs = R"GLSL(
uniform float uTime;
uniform float uIntensity;
varying vec2 vUv;
varying vec3 vWorldPos;

float mwHash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}
float mwNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mwHash(i), mwHash(i + vec2(1.0, 0.0)), f.x),
             mix(mwHash(i + vec2(0.0, 1.0)), mwHash(i + vec2(1.0, 1.0)), f.x), f.y);
}
void main() {
  if (vWorldPos.y < 0.05) discard;
  float sideFade = smoothstep(0.0, 0.14, vUv.x) * smoothstep(1.0, 0.86, vUv.x);
  float topFade = smoothstep(1.0, 0.16, vUv.y);
  float n1 = mwNoise(vec2(vUv.x * 16.0, vUv.y * 8.0 - uTime * 2.4));
  float n2 = mwNoise(vec2(vUv.x * 34.0 + uTime * 1.1, vUv.y * 18.0 - uTime * 4.2));
  float turb = n1 * 0.65 + n2 * 0.35;

  // Boiling Mach-stem ground-contact dust skirt (0..5.5 m) + luminous atmospheric Wilson condensation wall!
  float dustBand = exp(-pow(vWorldPos.y / 5.0, 1.65)) * (0.64 + 0.52 * turb);
  float shockSheet = (0.20 + 0.24 * turb) * topFade;
  float alpha = clamp((dustBand * 0.72 + shockSheet * 0.54) * sideFade * uIntensity, 0.0, 0.74);

  vec3 condWhite = vec3(0.88, 0.94, 1.00);
  vec3 dustTan   = vec3(0.74, 0.64, 0.50);
  vec3 col = mix(condWhite, dustTan, clamp(dustBand * 1.18, 0.0, 0.92));
  gl_FragColor = vec4(col, alpha);
}
)GLSL";

  out_time = fs::uniform(0.0);
  out_intensity = fs::uniform(0.85);
  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uTime"] = out_time;
  uniforms["uIntensity"] = out_intensity;
  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = false;
  mp.side = fs::Side::Double;
  mp.name = name;
  return fs::shaderMaterial(kWallVs, kWallFs, std::move(uniforms), mp);
}

fs::MaterialPtr createEastHorizonAtmosphereMaterial(
    fs::UniformPtr& out_time,
    fs::UniformPtr& out_heat,
    const char* name) {
  static constexpr const char* kHorVs = R"GLSL(
varying vec2 vUv;
void main() {
  vUv = uv;
  gl_Position = projectionMatrix * viewMatrix * modelMatrix * vec4(position, 1.0);
}
)GLSL";

  static constexpr const char* kHorFs = R"GLSL(
uniform float uTime;
uniform float uHeat;
varying vec2 vUv;

float ehHash(vec2 p) {
  return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123);
}
float ehNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(ehHash(i), ehHash(i + vec2(1.0, 0.0)), f.x),
             mix(ehHash(i + vec2(0.0, 1.0)), ehHash(i + vec2(1.0, 1.0)), f.x), f.y);
}
void main() {
  // Soft atmospheric Gaussian horizon glow + rising distant turbulent dust/smoke column (zero sharp circle!)
  vec2 d = vec2((vUv.x - 0.5) * 2.2, (vUv.y - 0.16) * 2.1);
  float n1 = ehNoise(vec2(vUv.x * 9.0, vUv.y * 6.0 - uTime * 0.55));
  float n2 = ehNoise(vec2(vUv.x * 20.0 + uTime * 0.3, vUv.y * 14.0 - uTime * 1.1));
  float turb = n1 * 0.65 + n2 * 0.35;

  float radial = exp(-dot(d, d) * 2.4);
  float stem = exp(-pow((vUv.x - 0.5) * 6.8, 2.0)) * smoothstep(0.0, 0.14, vUv.y) * smoothstep(0.82, 0.18, vUv.y);
  float cap = exp(-(pow((vUv.x - 0.5) * 3.4, 2.0) + pow((vUv.y - 0.54) * 4.4, 2.0)));
  float plume = clamp((stem * 0.72 + cap * 0.92) * (0.62 + 0.55 * turb), 0.0, 1.0);
  float edgeMask = smoothstep(0.0, 0.16, vUv.x) * smoothstep(1.0, 0.84, vUv.x)
                 * smoothstep(0.0, 0.06, vUv.y) * smoothstep(1.0, 0.78, vUv.y);

  vec3 smokeCol = mix(vec3(0.28, 0.25, 0.22), vec3(0.62, 0.52, 0.42), turb);
  vec3 glowCol  = mix(vec3(0.95, 0.52, 0.16), vec3(1.18, 0.96, 0.64), clamp(radial * uHeat, 0.0, 1.0));
  vec3 col = mix(smokeCol, glowCol, clamp(radial * uHeat * 0.85, 0.0, 0.88));
  float alpha = clamp((plume * 0.52 + radial * uHeat * 0.48) * edgeMask, 0.0, 0.78);
  if (alpha < 0.01) discard;
  gl_FragColor = vec4(col, alpha);
}
)GLSL";

  out_time = fs::uniform(0.0);
  out_heat = fs::uniform(0.95);
  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uTime"] = out_time;
  uniforms["uHeat"] = out_heat;
  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = false;
  mp.fog = false;
  mp.side = fs::Side::Double;
  mp.name = name;
  return fs::shaderMaterial(kHorVs, kHorFs, std::move(uniforms), mp);
}

fs::TexturePtr proceduralLabFloorTexture() {
  static fs::TexturePtr cached = []() {
    constexpr int kS = 128;
    std::vector<std::uint8_t> px(static_cast<std::size_t>(kS * kS * 4), 255);
    for (int y = 0; y < kS; ++y) {
      for (int x = 0; x < kS; ++x) {
        const bool major_seam = (x < 2 || y < 2);
        const bool sub_seam = ((x % 32) == 0 || (y % 32) == 0);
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

fs::ShaderPatchPtr createMetallicIblBumpPatch(
    double metalness,
    double roughness,
    double bump_scale) {
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = "ms_metallic_ibl_bump_clip_v3";
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform(
      "uMsIblParams",
      fs::uniform(fs::Vector3(
          std::clamp(metalness, 0.0, 1.0),
          std::clamp(roughness, 0.05, 0.95),
          std::clamp(bump_scale, 0.0, 1.0))));

  patch->after(fs::ShaderPatch::Vertex, "common", "varying vec3 vMsWorldPos;\n");
  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "vec4 msWp4 = vec4(transformed, 1.0);\n"
      "#ifdef USE_INSTANCING\n"
      "  msWp4 = instanceMatrix * msWp4;\n"
      "#endif\n"
      "msWp4 = modelMatrix * msWp4;\n"
      "vMsWorldPos = msWp4.xyz;\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\n"
      "uniform vec3 uMsIblParams;\n"
      "varying vec3 vMsWorldPos;\n"
      "vec3 msEvalStudioIbl(vec3 R, float rough) {\n"
      "  float up = clamp(R.y * 0.5 + 0.5, 0.0, 1.0);\n"
      "  vec3 floorBounce = vec3(0.05, 0.07, 0.11);\n"
      "  vec3 horizon = vec3(0.24, 0.34, 0.48);\n"
      "  vec3 zenith = vec3(0.68, 0.80, 0.98);\n"
      "  vec3 env = mix(floorBounce, horizon, smoothstep(0.0, 0.48, up));\n"
      "  env = mix(env, zenith, smoothstep(0.48, 0.96, up));\n"
      "  float keySoftbox = pow(max(0.0, dot(R, normalize(vec3(0.52, 0.74, 0.42)))), mix(42.0, 5.0, rough));\n"
      "  float rimStrip = pow(max(0.0, dot(R, normalize(vec3(-0.72, 0.32, -0.58)))), mix(24.0, 4.0, rough));\n"
      "  env += vec3(1.55, 1.48, 1.38) * keySoftbox * (1.0 - 0.55 * rough);\n"
      "  env += vec3(0.42, 0.78, 1.25) * rimStrip * (1.0 - 0.45 * rough);\n"
      "  return env;\n"
      "}\n");

  // Upgrade stock 5-tap PCF to 16-tap Gaussian rotated Vogel-disk soft shadows (64 HW-PCF taps) globally!
  patch->replace(
      fs::ShaderPatch::Fragment,
      "shadowmap_pars_fragment",
      "#ifdef USE_SHADOWMAP\n"
      "  #if NUM_DIR_LIGHT_SHADOWS > 0\n"
      "    uniform sampler2DShadow directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    struct DirectionalLightShadow {\n"
      "      float shadowIntensity; float shadowBias; float shadowNormalBias; float shadowRadius; vec2 shadowMapSize;\n"
      "    };\n"
      "    uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "  #endif\n"
      "  float msShadowIgn16( vec2 p ) { return fract( 52.9829189 * fract( dot( p, vec2( 0.06711056, 0.00583715 ) ) ) ); }\n"
      "  float getShadow( sampler2DShadow shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {\n"
      "    float shadow = 1.0;\n"
      "    shadowCoord.xyz /= shadowCoord.w;\n"
      "    #ifdef USE_REVERSED_DEPTH_BUFFER\n"
      "      shadowCoord.z -= shadowBias;\n"
      "    #else\n"
      "      shadowCoord.z += shadowBias;\n"
      "    #endif\n"
      "    if ( shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0 && shadowCoord.z <= 1.0 ) {\n"
      "      vec2 radius = max( shadowRadius, 3.2 ) * ( vec2( 1.0 ) / shadowMapSize );\n"
      "      float phi = msShadowIgn16( gl_FragCoord.xy ) * 6.2831853;\n"
      "      float acc = 0.0; float wSum = 0.0;\n"
      "      for ( int k = 0; k < 16; k ++ ) {\n"
      "        float rN = sqrt( ( float( k ) + 0.5 ) / 16.0 );\n"
      "        float a = float( k ) * 2.3999632 + phi;\n"
      "        float w = exp( -1.8 * rN * rN );\n"
      "        vec2 uv = clamp( shadowCoord.xy + vec2( cos( a ), sin( a ) ) * rN * radius, vec2( 0.001 ), vec2( 0.999 ) );\n"
      "        acc += texture( shadowMap, vec3( uv, shadowCoord.z ) ) * w;\n"
      "        wSum += w;\n"
      "      }\n"
      "      shadow = acc / max( wSum, 0.0001 );\n"
      "    }\n"
      "    return mix( 1.0, shadow, shadowIntensity );\n"
      "  }\n"
      "#endif\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "clipping_planes_fragment",
      "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");

  // Procedural machined micro-scratch / fracture bump perturbation using screen-space derivatives
  patch->after(
      fs::ShaderPatch::Fragment,
      "normal_fragment_maps",
      "if (uMsIblParams.z > 0.01) {\n"
      "  float scratch = sin(vMsWorldPos.x * 260.0 + sin(vMsWorldPos.z * 95.0) * 1.4)\n"
      "                * cos(vMsWorldPos.y * 190.0 - vMsWorldPos.z * 140.0);\n"
      "  vec3 dpdx = dFdx(vMsWorldPos);\n"
      "  vec3 dpdy = dFdy(vMsWorldPos);\n"
      "  float dhdx = dFdx(scratch);\n"
      "  float dhdy = dFdy(scratch);\n"
      "  vec3 bump = (dpdx * dhdx + dpdy * dhdy) * (uMsIblParams.z * 4.5);\n"
      "  normal = normalize(normal - clamp(bump, vec3(-0.18), vec3(0.18)));\n"
      "}\n");

  // Studio IBL Fresnel reflection + glowing CAD cut-section interior highlight
  patch->before(
      fs::ShaderPatch::Fragment,
      "opaque_fragment",
      "{\n"
      "  vec3 viewDir = normalize(vViewPosition);\n"
      "  float ndotv = max(0.0, dot(normal, viewDir));\n"
      "  vec3 rView = reflect(-viewDir, normal);\n"
      "  vec3 rWorld = normalize(transpose(mat3(viewMatrix)) * rView);\n"
      "  float metal = uMsIblParams.x;\n"
      "  float rough = uMsIblParams.y;\n"
      "  vec3 f0 = mix(vec3(0.04), diffuseColor.rgb, metal);\n"
      "  vec3 fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);\n"
      "  vec3 ibl = msEvalStudioIbl(rWorld, rough);\n"
      "  outgoingLight += ibl * fresnel * (0.28 + 0.55 * metal);\n"
      "  if (!gl_FrontFacing && dot(uMsClipPlane.xyz, uMsClipPlane.xyz) > 0.01) {\n"
      "    float hatch = step(0.5, fract((vMsWorldPos.x + vMsWorldPos.y + vMsWorldPos.z) * 28.0));\n"
      "    outgoingLight = mix(outgoingLight, vec3(0.95, 0.52, 0.14) * (0.55 + 0.35 * hatch), 0.42);\n"
      "  }\n"
      "}\n");

  return patch;
}

fs::ShaderPatchPtr createStudioAnisoMetalPatch(
    double metalness,
    double roughness,
    double radial_aniso,
    double bump_scale) {
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = "ms_studio_aniso_blackcurtain_v2";
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform(
      "uMsStudioParams",
      fs::uniform(fs::Vector4(
          std::clamp(metalness, 0.0, 1.0),
          std::clamp(roughness, 0.06, 0.92),
          std::clamp(radial_aniso, 0.0, 1.0),
          std::clamp(bump_scale, 0.0, 1.0))));

  patch->after(fs::ShaderPatch::Vertex, "common", "varying vec3 vMsWorldPos;\n");
  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "vec4 msWp4 = vec4(transformed, 1.0);\n"
      "#ifdef USE_INSTANCING\n"
      "  msWp4 = instanceMatrix * msWp4;\n"
      "#endif\n"
      "msWp4 = modelMatrix * msWp4;\n"
      "vMsWorldPos = msWp4.xyz;\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\n"
      "uniform vec4 uMsStudioParams;\n"
      "varying vec3 vMsWorldPos;\n"
      "vec3 msEvalBlackCurtainStudio(vec3 R, float rough) {\n"
      "  // Real photography darkroom: pitch-black overhead ceiling (ZERO overhead flat-plate washout!)\n"
      "  // + two crisp low-elevation rectangular softbox light panels sculpting bevels, fins & waves!\n"
      "  float hor = exp(-abs(R.y) * 5.2);\n"
      "  vec3 baseEnv = vec3(0.014, 0.018, 0.024) + vec3(0.045, 0.058, 0.078) * hor;\n"
      "  vec3 sb1Dir = normalize(vec3(0.76, 0.42, 0.49));\n"
      "  vec3 sb2Dir = normalize(vec3(-0.74, 0.34, -0.58));\n"
      "  float p1 = mix(56.0, 7.0, rough);\n"
      "  float p2 = mix(36.0, 6.0, rough);\n"
      "  float sb1 = pow(max(0.0, dot(R, sb1Dir)), p1);\n"
      "  float sb2 = pow(max(0.0, dot(R, sb2Dir)), p2);\n"
      "  // Keep overhead zenith reflection ultra-dark so top-down shots keep velvet obsidian contrast\n"
      "  float antiZenith = 1.0 - smoothstep(0.68, 0.96, R.y);\n"
      "  vec3 env = baseEnv + vec3(1.55, 1.44, 1.26) * sb1 * (1.0 - 0.55 * rough) * (0.25 + 0.75 * antiZenith)\n"
      "                     + vec3(0.48, 0.76, 1.18) * sb2 * (1.0 - 0.45 * rough) * (0.25 + 0.75 * antiZenith);\n"
      "  return env;\n"
      "}\n");

  // Replace standard 5-tap hard PCF with a 24-tap Gaussian-weighted rotated Vogel-disk Studio Softbox shadow filter!
  // Elevation-aware penumbra: tall 1.05 m gap above the Thorlabs optical bench gets a wide ~18 cm butter-smooth
  // photography softbox gradient (46 texels, 96 HW-PCF taps), while close contacts on the plate/driver stay crisp!
  patch->replace(
      fs::ShaderPatch::Fragment,
      "shadowmap_pars_fragment",
      "#ifdef USE_SHADOWMAP\n"
      "  #if NUM_DIR_LIGHT_SHADOWS > 0\n"
      "    uniform sampler2DShadow directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    struct DirectionalLightShadow {\n"
      "      float shadowIntensity;\n"
      "      float shadowBias;\n"
      "      float shadowNormalBias;\n"
      "      float shadowRadius;\n"
      "      vec2 shadowMapSize;\n"
      "    };\n"
      "    uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "  #endif\n"
      "  float msShadowIgn( vec2 p ) {\n"
      "    return fract( 52.9829189 * fract( dot( p, vec2( 0.06711056, 0.00583715 ) ) ) );\n"
      "  }\n"
      "  float getShadow( sampler2DShadow shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {\n"
      "    float shadow = 1.0;\n"
      "    shadowCoord.xyz /= shadowCoord.w;\n"
      "    #ifdef USE_REVERSED_DEPTH_BUFFER\n"
      "      shadowCoord.z -= shadowBias;\n"
      "    #else\n"
      "      shadowCoord.z += shadowBias;\n"
      "    #endif\n"
      "    bool inFrustum = shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0;\n"
      "    if ( inFrustum && shadowCoord.z <= 1.0 ) {\n"
      "      vec2 texelSize = vec2( 1.0 ) / shadowMapSize;\n"
      "      // Physical softbox penumbra widens smoothly with vertical distance below the floating 1.05 m plate\n"
      "      float benchFactor = 1.0 - smoothstep( 0.06, 0.62, vMsWorldPos.y );\n"
      "      float softRad = mix( max( shadowRadius, 7.0 ), 48.0, benchFactor );\n"
      "      vec2 radius = softRad * texelSize;\n"
      "      float phi = msShadowIgn( gl_FragCoord.xy ) * 6.2831853;\n"
      "      float acc = 0.0;\n"
      "      float wSum = 0.0;\n"
      "      for ( int k = 0; k < 24; k ++ ) {\n"
      "        float rNorm = sqrt( ( float( k ) + 0.5 ) / 24.0 );\n"
      "        float ang = float( k ) * 2.3999632 + phi;\n"
      "        vec2 off = vec2( cos( ang ), sin( ang ) ) * rNorm;\n"
      "        float w = exp( -1.85 * rNorm * rNorm );\n"
      "        vec2 uv = clamp( shadowCoord.xy + off * radius, vec2( 0.001 ), vec2( 0.999 ) );\n"
      "        acc += texture( shadowMap, vec3( uv, shadowCoord.z ) ) * w;\n"
      "        wSum += w;\n"
      "      }\n"
      "      shadow = acc / max( wSum, 0.0001 );\n"
      "    }\n"
      "    return mix( 1.0, shadow, shadowIntensity );\n"
      "  }\n"
      "#endif\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "clipping_planes_fragment",
      "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "normal_fragment_maps",
      "if (uMsStudioParams.w > 0.01) {\n"
      "  float rad = length(vMsWorldPos.xz);\n"
      "  float groove = (uMsStudioParams.z > 0.25)\n"
      "      ? sin(rad * 420.0) * 0.65 + cos(rad * 890.0) * 0.35\n"
      "      : sin(vMsWorldPos.x * 240.0 + sin(vMsWorldPos.z * 85.0)) * cos(vMsWorldPos.y * 180.0 - vMsWorldPos.z * 130.0);\n"
      "  vec3 dpdx = dFdx(vMsWorldPos);\n"
      "  vec3 dpdy = dFdy(vMsWorldPos);\n"
      "  vec3 bump = (dpdx * dFdx(groove) + dpdy * dFdy(groove)) * (uMsStudioParams.w * 3.6);\n"
      "  normal = normalize(normal - clamp(bump, vec3(-0.14), vec3(0.14)));\n"
      "}\n");

  patch->before(
      fs::ShaderPatch::Fragment,
      "opaque_fragment",
      "{\n"
      "  vec3 V = normalize(vViewPosition);\n"
      "  vec3 N = normalize(normal);\n"
      "  float ndotv = max(0.001, dot(N, V));\n"
      "  vec3 rView = reflect(-V, N);\n"
      "  vec3 rWorld = normalize(transpose(mat3(viewMatrix)) * rView);\n"
      "  float metal = uMsStudioParams.x;\n"
      "  float rough = uMsStudioParams.y;\n"
      "  float radAniso = uMsStudioParams.z;\n"
      "  vec3 f0 = mix(vec3(0.04), diffuseColor.rgb, metal);\n"
      "  vec3 fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);\n"
      "  vec3 ibl = msEvalBlackCurtainStudio(rWorld, rough);\n"
      "  outgoingLight += ibl * fresnel * (0.24 + 0.56 * metal);\n"
      "  // Radial lathe-spun anisotropic butterfly sheen on circular brass & spun aluminum!\n"
      "  if (radAniso > 0.05) {\n"
      "    vec3 tWorld = normalize(vec3(-vMsWorldPos.z, 0.0001, vMsWorldPos.x));\n"
      "    vec3 T = normalize(mat3(viewMatrix) * tWorld);\n"
      "    T = normalize(T - N * dot(T, N));\n"
      "    vec3 B = normalize(cross(N, T));\n"
      "    vec3 Lkey = normalize(mat3(viewMatrix) * normalize(vec3(2.6, 2.45, 1.95)));\n"
      "    vec3 H = normalize(V + Lkey);\n"
      "    float ndoth = max(0.0, dot(N, H));\n"
      "    float ndotl = max(0.0, dot(N, Lkey));\n"
      "    float ax = max(0.08, rough * 2.15);\n"
      "    float ay = max(0.05, rough * 0.34);\n"
      "    float td = dot(T, H) / ax;\n"
      "    float bd = dot(B, H) / ay;\n"
      "    float den = td * td + bd * bd + ndoth * ndoth;\n"
      "    float dAniso = 1.0 / max(0.004, 3.14159265 * ax * ay * den * den);\n"
      "    vec3 anisoCol = mix(vec3(1.0, 0.96, 0.88), diffuseColor.rgb * 1.45, metal);\n"
      "    outgoingLight += anisoCol * min(1.35, dAniso * 0.14) * radAniso * ndotl;\n"
      "  }\n"
      "  if (!gl_FrontFacing && dot(uMsClipPlane.xyz, uMsClipPlane.xyz) > 0.01) {\n"
      "    float hatch = step(0.5, fract((vMsWorldPos.x + vMsWorldPos.y + vMsWorldPos.z) * 28.0));\n"
      "    outgoingLight = mix(outgoingLight, vec3(0.95, 0.52, 0.14) * (0.55 + 0.35 * hatch), 0.42);\n"
      "  }\n"
      "}\n");
  return patch;
}

fs::ShaderPatchPtr createPbrClearcoatSssPatch(
    double clearcoat,
    double anisotropy,
    double sss_strength,
    double roughness) {
  auto patch = std::make_shared<fs::ShaderPatch>();
  patch->key = "ms_pbr_ggx_clearcoat_aniso_sss_v2";
  patch->uniform("uMsClipPlane", sharedClipPlaneUniform());
  patch->uniform(
      "uMsPbrAdv",
      fs::uniform(fs::Vector4(
          std::clamp(clearcoat, 0.0, 1.0),
          std::clamp(anisotropy, 0.0, 1.0),
          std::clamp(sss_strength, 0.0, 1.0),
          std::clamp(roughness, 0.05, 0.95))));

  patch->after(fs::ShaderPatch::Vertex, "common", "varying vec3 vMsWorldPos;\n");
  patch->after(
      fs::ShaderPatch::Vertex,
      "project_vertex",
      "vec4 msWp4 = vec4(transformed, 1.0);\n"
      "#ifdef USE_INSTANCING\n"
      "  msWp4 = instanceMatrix * msWp4;\n"
      "#endif\n"
      "msWp4 = modelMatrix * msWp4;\n"
      "vMsWorldPos = msWp4.xyz;\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "common",
      "uniform vec4 uMsClipPlane;\n"
      "uniform vec4 uMsPbrAdv;\n"
      "varying vec3 vMsWorldPos;\n"
      "float msDggx(float ndoth, float a) {\n"
      "  float a2 = a * a;\n"
      "  float d = (ndoth * ndoth) * (a2 - 1.0) + 1.0;\n"
      "  return a2 / max(0.0005, 3.14159265 * d * d);\n"
      "}\n");

  patch->replace(
      fs::ShaderPatch::Fragment,
      "shadowmap_pars_fragment",
      "#ifdef USE_SHADOWMAP\n"
      "  #if NUM_DIR_LIGHT_SHADOWS > 0\n"
      "    uniform sampler2DShadow directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "    struct DirectionalLightShadow {\n"
      "      float shadowIntensity; float shadowBias; float shadowNormalBias; float shadowRadius; vec2 shadowMapSize;\n"
      "    };\n"
      "    uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];\n"
      "  #endif\n"
      "  float msShadowIgnC( vec2 p ) { return fract( 52.9829189 * fract( dot( p, vec2( 0.06711056, 0.00583715 ) ) ) ); }\n"
      "  float getShadow( sampler2DShadow shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {\n"
      "    float shadow = 1.0;\n"
      "    shadowCoord.xyz /= shadowCoord.w;\n"
      "    #ifdef USE_REVERSED_DEPTH_BUFFER\n"
      "      shadowCoord.z -= shadowBias;\n"
      "    #else\n"
      "      shadowCoord.z += shadowBias;\n"
      "    #endif\n"
      "    if ( shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0 && shadowCoord.z <= 1.0 ) {\n"
      "      vec2 radius = max( shadowRadius, 3.2 ) * ( vec2( 1.0 ) / shadowMapSize );\n"
      "      float phi = msShadowIgnC( gl_FragCoord.xy ) * 6.2831853;\n"
      "      float acc = 0.0; float wSum = 0.0;\n"
      "      for ( int k = 0; k < 16; k ++ ) {\n"
      "        float rN = sqrt( ( float( k ) + 0.5 ) / 16.0 );\n"
      "        float a = float( k ) * 2.3999632 + phi;\n"
      "        float w = exp( -1.8 * rN * rN );\n"
      "        vec2 uv = clamp( shadowCoord.xy + vec2( cos( a ), sin( a ) ) * rN * radius, vec2( 0.001 ), vec2( 0.999 ) );\n"
      "        acc += texture( shadowMap, vec3( uv, shadowCoord.z ) ) * w;\n"
      "        wSum += w;\n"
      "      }\n"
      "      shadow = acc / max( wSum, 0.0001 );\n"
      "    }\n"
      "    return mix( 1.0, shadow, shadowIntensity );\n"
      "  }\n"
      "#endif\n");

  patch->after(
      fs::ShaderPatch::Fragment,
      "clipping_planes_fragment",
      "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");

  patch->before(
      fs::ShaderPatch::Fragment,
      "opaque_fragment",
      "{\n"
      "  vec3 V = normalize(vViewPosition);\n"
      "  vec3 N = normalize(normal);\n"
      "  vec3 Lkey = normalize(vec3(0.54, 0.72, 0.44));\n"
      "  vec3 H = normalize(V + Lkey);\n"
      "  float ndotv = max(0.001, dot(N, V));\n"
      "  float ndotl = max(0.0, dot(N, Lkey));\n"
      "  float ndoth = max(0.0, dot(N, H));\n"
      "  float vdoth = max(0.0, dot(V, H));\n"
      "  float cc = uMsPbrAdv.x;\n"
      "  float aniso = uMsPbrAdv.y;\n"
      "  float sss = uMsPbrAdv.z;\n"
      "  float rough = uMsPbrAdv.w;\n"
      "  // 1) Anisotropic brushed GGX highlight (stretched along tangent T)\n"
      "  vec3 upRef = abs(N.y) < 0.92 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);\n"
      "  vec3 T = normalize(cross(upRef, N));\n"
      "  vec3 B = cross(N, T);\n"
      "  float tdoth = dot(T, H);\n"
      "  float bdoth = dot(B, H);\n"
      "  float ax = max(0.05, rough * (1.0 + 0.85 * aniso));\n"
      "  float ay = max(0.04, rough * (1.0 - 0.65 * aniso));\n"
      "  float anisoDen = (tdoth * tdoth) / (ax * ax) + (bdoth * bdoth) / (ay * ay) + ndoth * ndoth;\n"
      "  float dAniso = 1.0 / max(0.002, 3.14159265 * ax * ay * anisoDen * anisoDen);\n"
      "  float fSchlick = 0.06 + 0.94 * pow(1.0 - vdoth, 5.0);\n"
      "  vec3 ggxSpec = mix(vec3(1.0), diffuseColor.rgb, 0.45) * min(3.5, dAniso * fSchlick * 0.24) * ndotl;\n"
      "  // 2) Dielectric Clearcoat lacquer lobe (IOR 1.5, sharp gloss)\n"
      "  float dCoat = msDggx(ndoth, 0.09);\n"
      "  float fCoat = 0.04 + 0.96 * pow(1.0 - ndotv, 5.0);\n"
      "  vec3 coatLight = vec3(1.0, 0.99, 0.97) * min(2.8, dCoat * fCoat * 0.18) * cc * (0.25 + 0.75 * ndotl);\n"
      "  // 3) Wrap Subsurface Scattering (SSS) + back-lit translucency for ceramics/polymers/composites\n"
      "  float wrapL = max(0.0, (dot(N, Lkey) + 0.55) / 1.55);\n"
      "  float backTrans = pow(max(0.0, dot(V, -Lkey + N * 0.35)), 3.0);\n"
      "  vec3 sssCol = diffuseColor.rgb * vec3(1.18, 0.82, 0.68) * (0.35 * wrapL + 0.55 * backTrans) * sss;\n"
      "  outgoingLight += ggxSpec + coatLight + sssCol;\n"
      "  if (!gl_FrontFacing && dot(uMsClipPlane.xyz, uMsClipPlane.xyz) > 0.01) {\n"
      "    float hatch = step(0.5, fract((vMsWorldPos.x + vMsWorldPos.y + vMsWorldPos.z) * 28.0));\n"
      "    outgoingLight = mix(outgoingLight, vec3(0.95, 0.52, 0.14) * (0.55 + 0.35 * hatch), 0.42);\n"
      "  }\n"
      "}\n");
  return patch;
}

fs::ShaderPatchPtr createClipSlicerPatch() {
  static fs::ShaderPatchPtr cached = []() {
    auto patch = std::make_shared<fs::ShaderPatch>();
    patch->key = "ms_cad_clip_slicer_v2";
    patch->uniform("uMsClipPlane", sharedClipPlaneUniform());

    patch->after(fs::ShaderPatch::Vertex, "common", "varying vec3 vMsWorldPos;\n");
    patch->after(
        fs::ShaderPatch::Vertex,
        "project_vertex",
        "vec4 msWp4 = vec4(transformed, 1.0);\n"
        "#ifdef USE_INSTANCING\n"
        "  msWp4 = instanceMatrix * msWp4;\n"
        "#endif\n"
        "msWp4 = modelMatrix * msWp4;\n"
        "vMsWorldPos = msWp4.xyz;\n");

    patch->after(
        fs::ShaderPatch::Fragment,
        "common",
        "uniform vec4 uMsClipPlane;\n"
        "varying vec3 vMsWorldPos;\n");

    // Global 16-tap Gaussian rotated Vogel-disk soft shadows across all 65 scenes!
    patch->replace(
        fs::ShaderPatch::Fragment,
        "shadowmap_pars_fragment",
        "#ifdef USE_SHADOWMAP\n"
        "  #if NUM_DIR_LIGHT_SHADOWS > 0\n"
        "    uniform sampler2DShadow directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];\n"
        "    varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];\n"
        "    struct DirectionalLightShadow {\n"
        "      float shadowIntensity; float shadowBias; float shadowNormalBias; float shadowRadius; vec2 shadowMapSize;\n"
        "    };\n"
        "    uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];\n"
        "  #endif\n"
        "  float msShadowIgnS( vec2 p ) { return fract( 52.9829189 * fract( dot( p, vec2( 0.06711056, 0.00583715 ) ) ) ); }\n"
        "  float getShadow( sampler2DShadow shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {\n"
        "    float shadow = 1.0;\n"
        "    shadowCoord.xyz /= shadowCoord.w;\n"
        "    #ifdef USE_REVERSED_DEPTH_BUFFER\n"
        "      shadowCoord.z -= shadowBias;\n"
        "    #else\n"
        "      shadowCoord.z += shadowBias;\n"
        "    #endif\n"
        "    if ( shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0 && shadowCoord.z <= 1.0 ) {\n"
        "      vec2 radius = max( shadowRadius, 3.2 ) * ( vec2( 1.0 ) / shadowMapSize );\n"
        "      float phi = msShadowIgnS( gl_FragCoord.xy ) * 6.2831853;\n"
        "      float acc = 0.0; float wSum = 0.0;\n"
        "      for ( int k = 0; k < 16; k ++ ) {\n"
        "        float rN = sqrt( ( float( k ) + 0.5 ) / 16.0 );\n"
        "        float a = float( k ) * 2.3999632 + phi;\n"
        "        float w = exp( -1.8 * rN * rN );\n"
        "        vec2 uv = clamp( shadowCoord.xy + vec2( cos( a ), sin( a ) ) * rN * radius, vec2( 0.001 ), vec2( 0.999 ) );\n"
        "        acc += texture( shadowMap, vec3( uv, shadowCoord.z ) ) * w;\n"
        "        wSum += w;\n"
        "      }\n"
        "      shadow = acc / max( wSum, 0.0001 );\n"
        "    }\n"
        "    return mix( 1.0, shadow, shadowIntensity );\n"
        "  }\n"
        "#endif\n");

    patch->after(
        fs::ShaderPatch::Fragment,
        "clipping_planes_fragment",
        "if (dot(vMsWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;\n");

    patch->before(
        fs::ShaderPatch::Fragment,
        "opaque_fragment",
        "if (!gl_FrontFacing && dot(uMsClipPlane.xyz, uMsClipPlane.xyz) > 0.01) {\n"
        "  float hatch = step(0.5, fract((vMsWorldPos.x + vMsWorldPos.y + vMsWorldPos.z) * 24.0));\n"
        "  outgoingLight = mix(outgoingLight, vec3(0.96, 0.56, 0.16) * (0.50 + 0.40 * hatch), 0.45);\n"
        "}\n");
    return patch;
  }();
  return cached;
}

void attachUniversalCadClipPatch(fs::Scene& scene) {
  auto clipPatch = createClipSlicerPatch();
  scene.traverse([&](fs::Object3D& obj) {
    if (obj.type != fs::ObjectType::Mesh && obj.type != fs::ObjectType::InstancedMesh) return;
    if (obj.name == "studio_floor" || obj.name == "cad_clip_gizmo") return;
    auto* mesh = static_cast<fs::Mesh*>(&obj);
    if (!mesh->material) return;
    auto& mat = *mesh->material;
    if (mat.patch != nullptr) return;
    if (mat.type == fs::MaterialType::Phong || mat.type == fs::MaterialType::Lambert) {
      mat.patch = clipPatch;
      mat.side = fs::Side::Double;
      mat.needsUpdate();
    }
  });
}

fs::MaterialPtr createRefractiveGlassWaterMaterial(
    bool is_water,
    double ior,
    double tint_r,
    double tint_g,
    double tint_b,
    const char* name) {
  static const char* kRefractVs = R"GLSL(
varying vec3 vWorldPos;
varying vec3 vViewPos;
varying vec3 vViewNormal;
varying vec3 vWorldNormal;
varying vec3 vVertColor;

void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  vViewPos = -mv.xyz;
  vViewNormal = normalize(normalMatrix * normal);
  vWorldNormal = normalize(mat3(modelMatrix) * normal);
#ifdef USE_COLOR
  vVertColor = color;
#else
  vVertColor = vec3(1.0);
#endif
  gl_Position = projectionMatrix * mv;
}
)GLSL";

  static const char* kRefractFs = R"GLSL(
uniform sampler2D tRefractColor;
uniform sampler2D tRefractDepth;
uniform vec2 uViewportSize;
uniform vec4 uMsClipPlane;
uniform vec3 uTint;
uniform vec3 uOptical; // x=ior, y=isWater, z=time
varying vec3 vWorldPos;
varying vec3 vViewPos;
varying vec3 vViewNormal;
varying vec3 vWorldNormal;
varying vec3 vVertColor;

void main() {
  if (dot(vWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;

  vec3 N = normalize(gl_FrontFacing ? vViewNormal : -vViewNormal);
  vec3 Nw = normalize(gl_FrontFacing ? vWorldNormal : -vWorldNormal);
  vec3 V = normalize(vViewPos);
  float ndotv = clamp(dot(N, V), 0.0, 1.0);

  // Physically based Schlick Fresnel from index of refraction n (water 1.333, glass 1.52)
  float ior = max(1.02, uOptical.x);
  float f0 = pow((ior - 1.0) / (ior + 1.0), 2.0);
  float fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);

  // Screen-space refracted UV with RGB chromatic dispersion
  vec2 screenUv = gl_FragCoord.xy / max(vec2(1.0), uViewportSize);
  float refractAmt = (ior - 1.0) * 0.065 * (1.0 - 0.35 * ndotv);
  vec2 offset = N.xy * refractAmt;
  vec2 uvR = clamp(screenUv + offset * 0.92, vec2(0.002), vec2(0.998));
  vec2 uvG = clamp(screenUv + offset * 1.00, vec2(0.002), vec2(0.998));
  vec2 uvB = clamp(screenUv + offset * 1.10, vec2(0.002), vec2(0.998));

  vec3 bgRefract = vec3(
      texture(tRefractColor, uvR).r,
      texture(tRefractColor, uvG).g,
      texture(tRefractColor, uvB).b);

  // Depth-based Beer-Lambert transmission & optical caustics shimmer
  float bgDepth = texture(tRefractDepth, uvG).r;
  float thickness = clamp((bgDepth - gl_FragCoord.z) * 24.0, 0.04, 1.0);
  vec3 tintCol = uTint * vVertColor;
  vec3 absorption = mix(vec3(1.0), tintCol, 0.35 + 0.55 * thickness);
  float caustic = 0.0;
  if (uOptical.y > 0.5) {
    float t = uOptical.z;
    float w1 = sin(vWorldPos.x * 36.0 + t * 2.8) * cos(vWorldPos.z * 34.0 - t * 2.2);
    float w2 = sin((vWorldPos.x - vWorldPos.z) * 48.0 + t * 3.4);
    caustic = pow(max(0.0, 0.5 + 0.5 * (w1 * 0.6 + w2 * 0.4)), 4.0) * 0.28;
  }

  // Analytic studio sky reflection + sharp sun specular
  vec3 R = normalize(transpose(mat3(viewMatrix)) * reflect(-V, N));
  vec3 skyRefl = mix(vec3(0.09, 0.14, 0.22), vec3(0.82, 0.92, 1.0), clamp(R.y * 0.5 + 0.5, 0.0, 1.0));
  vec3 L = normalize(vec3(0.55, 0.78, 0.45));
  vec3 H = normalize(L + normalize(transpose(mat3(viewMatrix)) * V));
  float spec = pow(max(0.0, dot(Nw, H)), 96.0) * 1.65;

  vec3 transmitted = bgRefract * absorption + tintCol * (0.14 + caustic);
  vec3 col = mix(transmitted, skyRefl, clamp(fresnel * 1.35 + 0.08, 0.0, 0.92)) + vec3(1.0, 0.98, 0.94) * spec;

#ifdef TONE_MAPPING
  col = toneMapping(col);
#endif
  gl_FragColor = linearToOutputTexel(vec4(col, 0.92));
}
)GLSL";

  auto uColor = fs::uniform(fs::TexturePtr{});
  auto uDepth = fs::uniform(fs::TexturePtr{});
  auto uSize = fs::uniform(fs::Vector2(800.0, 500.0));
  auto uOptical = fs::uniform(fs::Vector3(ior, is_water ? 1.0 : 0.0, 0.0));

  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["tRefractColor"] = uColor;
  uniforms["tRefractDepth"] = uDepth;
  uniforms["uViewportSize"] = uSize;
  uniforms["uMsClipPlane"] = sharedClipPlaneUniform();
  uniforms["uTint"] = fs::uniform(fs::Vector3(tint_r, tint_g, tint_b));
  uniforms["uOptical"] = uOptical;

  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = true;
  mp.vertexColors = true;
  mp.side = fs::Side::Double;
  mp.toneMapped = true;
  mp.name = name;

  auto mat = fs::shaderMaterial(kRefractVs, kRefractFs, std::move(uniforms), mp);
  mat->onBeforeRender = [uColor, uDepth, uSize, uOptical](fs::Renderer& r, fs::Scene&, fs::Camera&) {
    const auto activeRt = r.getRenderTarget();
    const int w = std::max(64, activeRt ? activeRt->width : r.bufferWidth());
    const int h = std::max(64, activeRt ? activeRt->height : r.bufferHeight());
    auto& refRt = sharedRefractionTarget();
    if (!refRt || refRt->width != w || refRt->height != h) {
      refRt = fs::make<fs::RenderTarget>(w, h, true, 1);
      refRt->depthTexture = true;
      refRt->halfFloat = false;
      refRt->texture->minFilter = fs::Filter::Linear;
      refRt->texture->magFilter = fs::Filter::Linear;
    }
    if (r.copyColorDepth(refRt, activeRt)) {
      uColor->value = refRt->texture;
      uDepth->value = refRt->depthMap;
    }
    uSize->value = fs::Vector2(static_cast<double>(w), static_cast<double>(h));
    if (auto* v3 = std::get_if<fs::Vector3>(&uOptical->value)) {
      v3->z += 0.032;
    }
  };
  return mat;
}

fs::MaterialPtr createFracturedGlassOpticalMaterial(
    double ior,
    double tint_r,
    double tint_g,
    double tint_b,
    double edge_green,
    const char* name) {
  static const char* kGlassVs = R"GLSL(
varying vec3 vWorldPos;
varying vec3 vViewPos;
varying vec3 vViewNormal;
varying vec3 vWorldNormal;
varying vec3 vGlassMask;

void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  vec4 mv = modelViewMatrix * vec4(position, 1.0);
  vViewPos = -mv.xyz;
  vViewNormal = normalize(normalMatrix * normal);
  vWorldNormal = normalize(mat3(modelMatrix) * normal);
#ifdef USE_COLOR
  vGlassMask = color;
#else
  vGlassMask = vec3(0.0);
#endif
  gl_Position = projectionMatrix * mv;
}
)GLSL";

  static const char* kGlassFs = R"GLSL(
uniform sampler2D tRefractColor;
uniform vec2 uViewportSize;
uniform vec4 uMsClipPlane;
uniform vec3 uGlassTint;
uniform vec3 uGlassOptics; // x=ior, y=edgeGreenStrength, z=time
varying vec3 vWorldPos;
varying vec3 vViewPos;
varying vec3 vViewNormal;
varying vec3 vWorldNormal;
varying vec3 vGlassMask;   // r=TIR bevel edge, g=Hertz frost/craze, b=ceramic black frit

// Crisp procedural overhead studio softbox + skylight horizon reflection environment (symmetric in Z!)
vec3 sampleGlassStudioEnv(vec3 R) {
  vec3 dir = normalize(R);
  float h = clamp(dir.y * 0.5 + 0.5, 0.0, 1.0);
  vec3 env = mix(vec3(0.08, 0.12, 0.18), vec3(0.52, 0.68, 0.86), pow(h, 0.82));
  // Primary overhead studio softbox bar (gives unmistakable automotive glass sheen from front or back!)
  float az = abs(dir.z);
  float box1 = smoothstep(0.28, 0.58, dir.y) * smoothstep(0.66, 0.16, abs(dir.x - 0.12)) * smoothstep(0.95, 0.15, az);
  env += vec3(1.85, 1.92, 2.02) * box1;
  // Crisp angled studio window strip light (makes tilted & flying 3D shards flash like real glass!)
  float strip = smoothstep(0.80, 0.95, dot(vec3(dir.x, dir.y, az), normalize(vec3(-0.55, 0.48, 0.68))));
  env += vec3(1.45, 1.58, 1.78) * strip;
  // Subtle warm lab rim window on opposite side
  float warmRim = smoothstep(0.84, 0.96, dot(vec3(dir.x, dir.y, az), normalize(vec3(0.68, 0.24, 0.69))));
  env += vec3(1.25, 1.04, 0.84) * warmRim * 0.80;
  return env;
}

void main() {
  if (dot(vWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;

  vec3 Nv = normalize(gl_FrontFacing ? vViewNormal : -vViewNormal);
  vec3 Nw = normalize(gl_FrontFacing ? vWorldNormal : -vWorldNormal);
  vec3 Vv = normalize(vViewPos);
  vec3 Vw = normalize(transpose(mat3(viewMatrix)) * Vv);
  float ndotv = clamp(dot(Nv, Vv), 0.0, 1.0);

  float tirBevel = clamp(vGlassMask.r, 0.0, 1.0);
  float frost    = clamp(vGlassMask.g, 0.0, 1.0);
  float frit     = clamp(vGlassMask.b, 0.0, 1.0);

  // 1. Ceramic black automotive frit silkscreen border (matte dark enamel with faint clearcoat glint)
  if (frit > 0.65) {
    vec3 Rfrit = reflect(-Vw, Nw);
    vec3 envF = sampleGlassStudioEnv(Rfrit);
    float fFrit = 0.04 + 0.45 * pow(1.0 - ndotv, 4.0);
    vec3 colFrit = vec3(0.018, 0.022, 0.028) + envF * fFrit * 0.48;
#ifdef TONE_MAPPING
    colFrit = toneMapping(colFrit);
#endif
    gl_FragColor = linearToOutputTexel(vec4(colFrit, 0.97));
    return;
  }

  // 2. Dielectric Schlick Fresnel (n = 1.52 soda-lime glass -> F0 = 0.0426)
  float ior = max(1.10, uGlassOptics.x);
  float f0 = pow((ior - 1.0) / (ior + 1.0), 2.0);
  float fresnel = f0 + (1.0 - f0) * pow(1.0 - ndotv, 5.0);

  // 3. True Screen-Space Refraction with Cauchy RGB Chromatic Dispersion across every tilted 3D shard!
  vec2 screenUv = gl_FragCoord.xy / max(vec2(1.0), uViewportSize);
  // Subtle geometric displacement on intact faces; sharper prismatic bend on tilted/fractured bevels
  float bend = (ior - 1.0) * (0.048 + 0.095 * tirBevel) * (1.0 - 0.25 * ndotv);
  vec2 refrOffset = Nv.xy * bend;
  vec2 uvR = clamp(screenUv + refrOffset * 0.91, vec2(0.002), vec2(0.998));
  vec2 uvG = clamp(screenUv + refrOffset * 1.00, vec2(0.002), vec2(0.998));
  vec2 uvB = clamp(screenUv + refrOffset * 1.11, vec2(0.002), vec2(0.998));

  vec3 bgRefract = vec3(
      texture(tRefractColor, uvR).r,
      texture(tRefractColor, uvG).g,
      texture(tRefractColor, uvB).b);

  // Soda-lime Fe2O3 iron-oxide green-aqua edge tint (real automotive / architectural glass look!)
  vec3 cutEdgeTint = mix(vec3(0.76, 0.95, 0.90), vec3(0.26, 0.78, 0.66), clamp(uGlassOptics.y, 0.0, 1.0));
  vec3 transmitted = bgRefract * mix(uGlassTint, cutEdgeTint, tirBevel * 0.55);

  // 4. Studio Environment Reflection + Razor-Sharp Specular Glints on Individual Shard Facets
  vec3 Rw = reflect(-Vw, Nw);
  vec3 envRefl = sampleGlassStudioEnv(Rw);
  vec3 Lkey = normalize(vec3(0.42, 0.76, 0.50));
  vec3 Lrim = normalize(vec3(-0.60, 0.44, 0.66));
  float specKey = pow(max(0.0, dot(Nw, normalize(Lkey + Vw))), 160.0) * 2.4;
  float specRim = pow(max(0.0, dot(Nw, normalize(Lrim + Vw))), 110.0) * 1.5;

  // 5. Total Internal Reflection (TIR) + Prismatic Rainbow Dispersion along Fractured Bevels!
  float anglePhase = dot(Nw, Vw) * 14.0 + vWorldPos.x * 18.0 + vWorldPos.y * 15.0;
  vec3 prismDisp = 0.5 + 0.5 * cos(anglePhase + vec3(0.0, 2.094, 4.188));
  vec3 tirGlow = mix(cutEdgeTint * 1.25, vec3(1.18, 1.24, 1.32), 0.62) + prismDisp * 0.24 * (1.0 - ndotv);

  // 6. Hertzian Pulverized White Powder & Micro-Craze Scattering (opaque milky white at impact crater!)
  float litDiff = 0.52 + 0.48 * max(0.0, dot(Nw, Lkey));
  vec3 frostCol = mix(vec3(0.84, 0.90, 0.95), vec3(1.05, 1.08, 1.12), frost) * litDiff;
  // Subtle micro-sparkle grain inside pulverized glass zone
  float sparkle = pow(fract(sin(dot(floor(vWorldPos.xy * 180.0), vec2(12.9898, 78.233))) * 43758.5453), 12.0);
  frostCol += vec3(0.95, 0.98, 1.05) * sparkle * frost * 0.65;

  // Combine physically: clear refractive face -> TIR sparkling bevel -> milky Hertzian scatter
  float reflWeight = clamp(fresnel * 1.45 + 0.06, 0.05, 0.88);
  vec3 col = mix(transmitted, envRefl, reflWeight);
  col = mix(col, tirGlow, tirBevel * clamp(0.68 + 0.30 * (1.0 - ndotv), 0.0, 0.96));
  col = mix(col, frostCol, frost * 0.88);
  col += vec3(1.0, 0.99, 0.97) * (specKey + specRim) * (1.0 - 0.55 * frost);

#ifdef TONE_MAPPING
  col = toneMapping(col);
#endif
  gl_FragColor = linearToOutputTexel(vec4(col, 0.99));
}
)GLSL";

  auto uColor = fs::uniform(fs::TexturePtr{});
  auto uSize = fs::uniform(fs::Vector2(800.0, 500.0));
  auto uOptics = fs::uniform(fs::Vector3(ior, edge_green, 0.0));

  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["tRefractColor"] = uColor;
  uniforms["uViewportSize"] = uSize;
  uniforms["uMsClipPlane"] = sharedClipPlaneUniform();
  uniforms["uGlassTint"] = fs::uniform(fs::Vector3(tint_r, tint_g, tint_b));
  uniforms["uGlassOptics"] = uOptics;

  fs::MaterialParams mp{};
  mp.transparent = true;
  mp.depthWrite = true;
  mp.vertexColors = true;
  mp.side = fs::Side::Double;
  mp.toneMapped = true;
  mp.name = name;

  auto mat = fs::shaderMaterial(kGlassVs, kGlassFs, std::move(uniforms), mp);
  mat->onBeforeRender = [uColor, uSize, uOptics](fs::Renderer& r, fs::Scene&, fs::Camera&) {
    const auto activeRt = r.getRenderTarget();
    const int w = std::max(64, activeRt ? activeRt->width : r.bufferWidth());
    const int h = std::max(64, activeRt ? activeRt->height : r.bufferHeight());
    auto& refRt = sharedRefractionTarget();
    if (!refRt || refRt->width != w || refRt->height != h) {
      refRt = fs::make<fs::RenderTarget>(w, h, true, 1);
      refRt->depthTexture = true;
      refRt->halfFloat = false;
      refRt->texture->minFilter = fs::Filter::Linear;
      refRt->texture->magFilter = fs::Filter::Linear;
    }
    if (r.copyColorDepth(refRt, activeRt)) {
      uColor->value = refRt->texture;
    }
    uSize->value = fs::Vector2(static_cast<double>(w), static_cast<double>(h));
    if (auto* v3 = std::get_if<fs::Vector3>(&uOptics->value)) {
      v3->z += 0.016;
    }
  };
  return mat;
}

fs::MaterialPtr createLitSphereParticlesMaterial(
    double point_size_px,
    double emissive_boost,
    const char* name) {
  static const char* kSphereVs = R"GLSL(
uniform float uPointSize;
varying vec3 vColor;
varying vec3 vWorldPos;
varying float vDepthFade;

void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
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
uniform vec4 uMsClipPlane;
varying vec3 vColor;
varying vec3 vWorldPos;
varying float vDepthFade;

void main() {
  if (dot(vWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;

  vec2 p = gl_PointCoord * 2.0 - 1.0;
  float r2 = dot(p, p);
  if (r2 > 1.0) discard;

  float nz = sqrt(max(0.0, 1.0 - r2));
  vec3 N = vec3(p.x, -p.y, nz);
  vec3 V = vec3(0.0, 0.0, 1.0);

  vec3 Lkey = normalize(vec3(0.55, 0.72, 0.65));
  vec3 Lrim = normalize(vec3(-0.68, 0.35, 0.25));
  float ndotl = max(0.0, dot(N, Lkey));
  float rimBack = max(0.0, dot(N, Lrim)) * 0.26;
  float hemi = 0.5 + 0.5 * N.y;
  float rim = pow(clamp(1.0 - nz, 0.0, 1.0), 2.4);

  vec3 H = normalize(Lkey + V);
  float spec = pow(max(0.0, dot(N, H)), 36.0) * 0.58;

  float lum = luminance(vColor);
  float heatGlow = smoothstep(0.50, 0.92, lum);

  vec3 shaded = vColor * (0.26 + 0.22 * hemi + 0.78 * ndotl)
              + vec3(0.55, 0.80, 1.0) * rimBack * (0.4 + 0.6 * vColor)
              + vec3(0.88, 0.94, 1.0) * (spec + 0.22 * rim);

  vec3 hdrCore = vColor * (1.0 + uEmissiveBoost * heatGlow * (0.55 + 0.75 * nz));
  vec3 col = mix(shaded, hdrCore, heatGlow * 0.85) * vDepthFade;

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
  uniforms["uMsClipPlane"] = sharedClipPlaneUniform();

  fs::MaterialParams mp{};
  mp.vertexColors = true;
  mp.toneMapped = true;
  mp.name = name;
  return fs::shaderMaterial(kSphereVs, kSphereFs, std::move(uniforms), mp);
}

fs::MaterialPtr createQuartzSandGrainMaterial(
    double point_size_px,
    const char* name) {
  static const char* kQuartzVs = R"GLSL(
uniform float uPointSize;
uniform float uPixelScale;
varying vec3 vColor;
varying vec3 vWorldPos;
varying float vSeed;

void main() {
  vec4 wp = modelMatrix * vec4(position, 1.0);
  vWorldPos = wp.xyz;
  vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPos;
#ifdef USE_COLOR
  vColor = color;
#else
  vColor = vec3(0.92, 0.88, 0.78);
#endif
  // Temporally stable deterministic per-grain crystal orientation seed (zero shimmer while hopping!)
  vSeed = fract(sin(dot(vColor, vec3(127.1, 311.7, 74.7))) * 43758.5453);
  float dist = max(0.32, -mvPos.z);
  float sizeVar = 0.78 + 0.44 * fract(vSeed * 19.37);
  float pScale = max(0.5, uPixelScale);
  gl_PointSize = clamp((uPointSize * sizeVar * pScale) / dist, 1.45 * pScale, 5.4 * pScale);
}
)GLSL";

  static const char* kQuartzFs = R"GLSL(
uniform vec4 uMsClipPlane;
varying vec3 vColor;
varying vec3 vWorldPos;
varying float vSeed;

void main() {
  if (dot(vWorldPos, uMsClipPlane.xyz) + uMsClipPlane.w > 0.0) discard;

  vec2 p = gl_PointCoord * 2.0 - 1.0;
  // Rotate grain silhouette by stable per-grain crystal angle so adjacent grains look like real angular silica!
  float rot = vSeed * 6.2831853;
  float cr = cos(rot), sr = sin(rot);
  vec2 pr = vec2(p.x * cr - p.y * sr, p.x * sr + p.y * cr);
  float ang = atan(pr.y, abs(pr.x) < 1e-5 ? 1e-5 : pr.x);
  float crystalMod = 0.88 + 0.14 * cos(3.0 * ang + vSeed * 4.0) + 0.07 * sin(2.0 * ang + 1.3);
  float r2 = dot(pr, pr) / (crystalMod * crystalMod);
  if (r2 > 1.0) discard;

  float nz = sqrt(max(0.0, 1.0 - r2));
  // Subtle crystalline micro-facet normal perturbation for crisp silica sparkle under studio key light
  vec3 facetN = vec3(p.x, -p.y, nz) + 0.22 * vec3(cos(2.0 * ang + rot), sin(3.0 * ang - rot), 0.08);
  vec3 N = normalize(facetN);
  vec3 V = vec3(0.0, 0.0, 1.0);

  // Warm raking tungsten studio softbox key + cool ambient sky fill + warm dune bounce!
  vec3 Lkey = normalize(vec3(0.64, 0.56, 0.52));
  vec3 Lfill = normalize(vec3(-0.62, 0.42, 0.35));
  float ndotl = max(0.0, dot(N, Lkey));
  float fill = max(0.0, dot(N, Lfill)) * 0.24;
  float hemi = 0.5 + 0.5 * N.y;

  // Sharp glassy quartz Fresnel micro-specular glint (real silica crystal sparkle without neon bloom washout!)
  vec3 H = normalize(Lkey + V);
  float specPow = mix(34.0, 76.0, fract(vSeed * 7.13));
  float spec = pow(max(0.0, dot(N, H)), specPow) * (0.34 + 0.44 * vSeed);
  // Subtle warm subsurface translucency along thin crystalline silica edges
  float rimTrans = pow(clamp(1.0 - nz, 0.0, 1.0), 2.3) * 0.15;

  // Natural grounded studio lighting: sunlit warm crests, sculpted soft shadowed flanks, ZERO HDR neon washout!
  vec3 diffuse = vColor * (vec3(0.18, 0.17, 0.16)
                         + vec3(0.20, 0.23, 0.28) * hemi
                         + vec3(0.96, 0.90, 0.80) * ndotl * 0.86
                         + vec3(0.45, 0.58, 0.78) * fill);
  vec3 glint = vec3(1.00, 0.96, 0.88) * spec + vColor * vec3(1.05, 0.92, 0.74) * rimTrans;
  // Keep diffuse below bloom threshold so 3D grain micro-shadows stay razor-sharp; allow crisp pinpoint crystal glints!
  vec3 col = min(diffuse, vec3(0.76)) + min(glint, vec3(0.38));

  float edgeAlpha = 1.0 - smoothstep(0.80, 1.0, r2);
  if (edgeAlpha < 0.06) discard;

#ifdef TONE_MAPPING
  col = toneMapping(col);
#endif
  gl_FragColor = linearToOutputTexel(vec4(col, 1.0));
}
)GLSL";

  std::map<std::string, fs::UniformPtr> uniforms;
  uniforms["uPointSize"] = fs::uniform(point_size_px);
  uniforms["uPixelScale"] = sharedViewportPixelScaleUniform();
  uniforms["uMsClipPlane"] = sharedClipPlaneUniform();

  fs::MaterialParams mp{};
  mp.vertexColors = true;
  mp.toneMapped = true;
  mp.name = name;
  return fs::shaderMaterial(kQuartzVs, kQuartzFs, std::move(uniforms), mp);
}

fs::GeometryPtr buildMotionSparkRibbonGeometry(
    const std::vector<std::array<double, 3>>& positions,
    const std::vector<std::array<double, 3>>& velocities,
    const std::vector<std::array<double, 3>>& colors,
    double half_width_m,
    double trail_time_s) {
  std::vector<float> pos;
  std::vector<float> col;
  const std::size_t n = std::min(positions.size(), velocities.size());
  pos.reserve(n * 18u);
  col.reserve(n * 18u);

  for (std::size_t i = 0; i < n; ++i) {
    const double px = positions[i][0];
    const double py = positions[i][1];
    const double pz = positions[i][2];
    const double vx = velocities[i][0];
    const double vy = velocities[i][1];
    const double vz = velocities[i][2];
    const double spd = std::sqrt(vx * vx + vy * vy + vz * vz);
    if (spd < 1e-4) continue;

    const double tx = px - vx * trail_time_s;
    const double ty = py - vy * trail_time_s;
    const double tz = pz - vz * trail_time_s;

    // Perpendicular ribbon half-width vector
    double sx = -vz / spd;
    double sy = 0.0;
    double sz = vx / spd;
    if (std::hypot(sx, sz) < 1e-3) {
      sx = 1.0;
      sz = 0.0;
    }
    const double sl = std::max(1e-6, std::hypot(sx, sz));
    sx = (sx / sl) * half_width_m;
    sz = (sz / sl) * half_width_m;

    const float cr = (i < colors.size()) ? static_cast<float>(colors[i][0]) : 1.0f;
    const float cg = (i < colors.size()) ? static_cast<float>(colors[i][1]) : 0.75f;
    const float cb = (i < colors.size()) ? static_cast<float>(colors[i][2]) : 0.25f;

    // Head bright incandescent -> tail amber fade (2 triangles per ribbon)
    const float hR = cr * 1.6f, hG = cg * 1.5f, hB = cb * 1.2f;
    const float tR = cr * 0.45f, tG = cg * 0.22f, tB = cb * 0.06f;

    auto pushV = [&](double x, double y, double z, float r, float g, float b) {
      pos.push_back(static_cast<float>(x));
      pos.push_back(static_cast<float>(y));
      pos.push_back(static_cast<float>(z));
      col.push_back(r);
      col.push_back(g);
      col.push_back(b);
    };

    pushV(px + sx, py + sy, pz + sz, hR, hG, hB);
    pushV(px - sx, py - sy, pz - sz, hR, hG, hB);
    pushV(tx, ty, tz, tR, tG, tB);

    // Crossed vertical fin so ribbon stays visible from top-down camera too
    pushV(px, py + half_width_m, pz, hR, hG, hB);
    pushV(px, py - half_width_m, pz, hR, hG, hB);
    pushV(tx, ty, tz, tR, tG, tB);
  }

  if (pos.empty()) {
    pos.assign(9, 0.0f);
    col.assign(9, 0.0f);
  }
  auto geom = fs::make<fs::BufferGeometry>();
  geom->setAttribute("position", fs::attr(std::move(pos), 3));
  geom->setAttribute("color", fs::attr(std::move(col), 3));
  geom->computeBoundingSphere();
  return geom;
}

fs::MaterialPtr createSparkRibbonMaterial(const char* name) {
  static const char* kVs = R"GLSL(
varying vec3 vCol;
void main() {
#ifdef USE_COLOR
  vCol = color;
#else
  vCol = vec3(1.5, 0.85, 0.25);
#endif
  gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
}
)GLSL";
  static const char* kFs = R"GLSL(
varying vec3 vCol;
void main() {
  vec3 c = vCol;
#ifdef TONE_MAPPING
  c = toneMapping(c);
#endif
  gl_FragColor = linearToOutputTexel(vec4(c, 0.92));
}
)GLSL";
  fs::MaterialParams mp{};
  mp.vertexColors = true;
  mp.transparent = true;
  mp.depthWrite = false;
  mp.blending = fs::Blending::Additive;
  mp.side = fs::Side::Double;
  mp.toneMapped = true;
  mp.name = name;
  return fs::shaderMaterial(kVs, kFs, {}, mp);
}

std::shared_ptr<fs::LineSegments> createClipPlaneGizmo() {
  std::vector<float> pts(24, 0.0f);
  auto g = fs::make<fs::BufferGeometry>();
  g->setAttribute("position", fs::attr(std::move(pts), 3));
  auto mat = fs::lineBasic({.color = fs::Color(0x38bdf8u), .transparent = true, .opacity = 0.85});
  auto ls = fs::make<fs::LineSegments>(g, mat);
  ls->name = "cad_clip_gizmo";
  ls->visible = false;
  return ls;
}

void updateClipPlaneGizmo(
    fs::LineSegments& gizmo,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    const PeVisualSettings& settings) {
  if (settings.clip_axis <= 0 || settings.clip_axis > 3) {
    gizmo.visible = false;
    return;
  }
  gizmo.visible = true;
  const double r = std::max(0.02, scene_radius * 0.65);
  const double off = std::clamp(settings.clip_pos, -1.0, 1.0) * r;
  const double e = r * 1.15;
  std::vector<float> pts;
  pts.reserve(24);
  auto seg = [&](double x0, double y0, double z0, double x1, double y1, double z1) {
    pts.push_back(static_cast<float>(x0));
    pts.push_back(static_cast<float>(y0));
    pts.push_back(static_cast<float>(z0));
    pts.push_back(static_cast<float>(x1));
    pts.push_back(static_cast<float>(y1));
    pts.push_back(static_cast<float>(z1));
  };
  if (settings.clip_axis == 1) {
    const double x = cx + off;
    seg(x, cy - e, cz - e, x, cy + e, cz - e);
    seg(x, cy + e, cz - e, x, cy + e, cz + e);
    seg(x, cy + e, cz + e, x, cy - e, cz + e);
    seg(x, cy - e, cz + e, x, cy - e, cz - e);
  } else if (settings.clip_axis == 2) {
    const double y = cy + off;
    seg(cx - e, y, cz - e, cx + e, y, cz - e);
    seg(cx + e, y, cz - e, cx + e, y, cz + e);
    seg(cx + e, y, cz + e, cx - e, y, cz + e);
    seg(cx - e, y, cz + e, cx - e, y, cz - e);
  } else {
    const double z = cz + off;
    seg(cx - e, cy - e, z, cx + e, cy - e, z);
    seg(cx + e, cy - e, z, cx + e, cy + e, z);
    seg(cx + e, cy + e, z, cx - e, cy + e, z);
    seg(cx - e, cy + e, z, cx - e, cy - e, z);
  }
  gizmo.geometry->setAttribute("position", fs::attr(std::move(pts), 3));
  gizmo.geometry->computeBoundingSphere();
}

void setupStudioLightingRig(
    fs::Scene& scene,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    bool enable_shadows) {
  const double r = std::max(0.05, scene_radius);

  auto hemi = fs::hemisphereLight(fs::Color(0xdcebffu), fs::Color(0x1f2733u), 0.72);
  hemi->name = "studio_hemi_light";
  scene.add(hemi);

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

  auto rim = fs::directionalLight(fs::Color(0x7cc4ffu), 0.55);
  rim->name = "studio_rim_light";
  rim->position.set(cx - r * 1.60, cy + r * 0.95, cz - r * 1.45);
  rim->target = sun->target;
  scene.add(rim);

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
// Multi-Pass GPU HDR & PE 0.2.0 Real-Time GI Post-Processing Pipeline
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
  u_optics_mode_ = fs::uniform(0.0);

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

  static const char* kCompositeFs = R"GLSL(
in vec2 vUv;
uniform sampler2D tScene;
uniform sampler2D tBloomB;
uniform vec2 uTexelSize;
uniform float uBloomStrength;
uniform float uExposure;
uniform float uVignette;
uniform float uOpticsMode;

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

vec3 ironbowPalette(float t) {
  t = clamp(t, 0.0, 1.0);
  vec3 c0 = vec3(0.02, 0.01, 0.09);  // Cold deep navy
  vec3 c1 = vec3(0.28, 0.04, 0.44);  // Indigo-violet
  vec3 c2 = vec3(0.76, 0.14, 0.36);  // Magenta-crimson
  vec3 c3 = vec3(0.98, 0.56, 0.06);  // Bright orange
  vec3 c4 = vec3(1.00, 0.98, 0.86);  // White-hot peak
  if (t < 0.25) return mix(c0, c1, t * 4.0);
  if (t < 0.50) return mix(c1, c2, (t - 0.25) * 4.0);
  if (t < 0.78) return mix(c2, c3, (t - 0.50) / 0.28);
  return mix(c3, c4, (t - 0.78) / 0.22);
}

void main() {
  if (uOpticsMode > 9.5) {
    // Mode 13: PBR 4.0 Virtual Sensor Strain/Thermal Probe Telemetry Grid Overlay
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    vec2 grid = abs(fract(vUv * 12.0 - 0.5) - 0.5) / vec2(0.012);
    float gline = 1.0 - min(min(grid.x, grid.y), 1.0);
    float strainSig = clamp((c0.r - c0.b * 0.5) * 1.4 + dot(bl, vec3(0.5)), 0.0, 1.0);
    vec3 probeCol = mix(c0 * 0.85, vec3(0.15, 0.92, 0.75), gline * 0.25);
    float iso = smoothstep(0.90, 0.98, abs(sin(strainSig * 25.1327)));
    probeCol = mix(probeCol, vec3(1.0, 0.78, 0.18), iso * 0.45 * step(0.12, strainSig));
    gl_FragColor = vec4(clamp(probeCol, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 8.5) {
    // Mode 12: PBR 4.0 Multi-Channel Albedo / Normal / Roughness / AO 2x2 Diagnostic Split
    vec2 qUv = fract(vUv * 2.0);
    vec3 c0 = texture(tScene, qUv).rgb;
    vec2 dx = vec2(uTexelSize.x * 1.2, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 1.2);
    float lL = dot(texture(tScene, qUv - dx).rgb, vec3(0.299, 0.587, 0.114));
    float lR = dot(texture(tScene, qUv + dx).rgb, vec3(0.299, 0.587, 0.114));
    float lD = dot(texture(tScene, qUv - dy).rgb, vec3(0.299, 0.587, 0.114));
    float lU = dot(texture(tScene, qUv + dy).rgb, vec3(0.299, 0.587, 0.114));
    vec3 col = c0;
    if (vUv.x >= 0.5 && vUv.y >= 0.5) {
      // Top-Right: Reconstructed Screen-Space Normal Map
      vec3 n = normalize(vec3((lL - lR) * 8.0, (lD - lU) * 8.0, 1.0));
      col = n * 0.5 + 0.5;
    } else if (vUv.x < 0.5 && vUv.y < 0.5) {
      // Bottom-Left: Micro-Roughness / Specular Energy Map
      float rough = clamp(1.0 - max(c0.r, max(c0.g, c0.b)) * 0.85, 0.08, 0.95);
      col = vec3(rough, rough * 0.92, 0.25 + 0.65 * (1.0 - rough));
    } else if (vUv.x >= 0.5 && vUv.y < 0.5) {
      // Bottom-Right: Cavity Ambient Occlusion (AO)
      float edge = abs(lR - lL) + abs(lU - lD);
      float ao = clamp(1.0 - edge * 3.8, 0.12, 1.0);
      col = vec3(ao);
    }
    float sep = step(abs(vUv.x - 0.5), 0.0025) + step(abs(vUv.y - 0.5), 0.003);
    col = mix(col, vec3(0.22, 0.74, 0.97), clamp(sep, 0.0, 1.0));
    gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 7.5) {
    // Mode 11: Realtime-vs-Exact Convergence Error Heatmap (Deep Indigo -> Teal -> Yellow -> Crimson Error Contours)
    vec3 c0 = texture(tScene, vUv).rgb;
    vec2 dx = vec2(uTexelSize.x * 1.1, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 1.1);
    float grad = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float errSignal = clamp(max(c0.r - c0.g * 0.35, 0.0) * 1.15 + grad * 0.95, 0.0, 1.0);
    vec3 e0 = vec3(0.05, 0.08, 0.24);
    vec3 e1 = vec3(0.06, 0.62, 0.68);
    vec3 e2 = vec3(0.96, 0.84, 0.18);
    vec3 e3 = vec3(0.95, 0.16, 0.18);
    vec3 col = (errSignal < 0.33) ? mix(e0, e1, errSignal * 3.0)
             : (errSignal < 0.66) ? mix(e1, e2, (errSignal - 0.33) * 3.0)
             : mix(e2, e3, (errSignal - 0.66) * 3.0);
    float contour = smoothstep(0.86, 0.96, abs(sin(errSignal * 31.4159)));
    col = mix(col, vec3(1.0), contour * 0.32);
    gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 6.5) {
    // Mode 10: Tactical Armor & Structure X-Ray Cutaway + Internal Module Lethality Highlight
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    vec2 dx = vec2(uTexelSize.x * 0.85, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.85);
    float edge = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float hot = clamp((c0.r - c0.b * 0.45) * 1.85 + dot(bl, vec3(0.7, 0.3, 0.1)), 0.0, 1.0);
    vec3 shell = vec3(0.03, 0.09, 0.18) + vec3(0.14, 0.68, 0.95) * clamp(edge * 2.4, 0.0, 1.0);
    vec3 lethal = mix(vec3(1.0, 0.55, 0.08), vec3(1.0, 0.12, 0.18), hot) * hot * 1.45;
    gl_FragColor = vec4(clamp(shell + lethal, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 5.5) {
    // Volumetric Incandescent Fracture & Planck Blackbody Shader (600-2500 K glow + glowing crack rims)
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    vec2 dx = vec2(uTexelSize.x * 0.95, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.95);
    float edge = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float luma = dot(c0, vec3(0.2126, 0.7152, 0.0722));
    float hotSignal = clamp(max(0.0, c0.r - c0.b * 0.55) * 1.15 + dot(bl, vec3(0.55, 0.35, 0.15)) + edge * 0.68, 0.0, 1.0);
    // Physically calibrated Planck blackbody color ramp (600 K cherry -> 1100 K orange -> 1800 K gold -> 2500 K white)
    vec3 b0 = vec3(0.10, 0.12, 0.16);
    vec3 b1 = vec3(0.68, 0.08, 0.03);
    vec3 b2 = vec3(1.00, 0.44, 0.06);
    vec3 b3 = vec3(1.00, 0.88, 0.42);
    vec3 b4 = vec3(1.00, 0.99, 0.95);
    vec3 bb = b0;
    if (hotSignal < 0.25) bb = mix(b0, b1, hotSignal * 4.0);
    else if (hotSignal < 0.52) bb = mix(b1, b2, (hotSignal - 0.25) / 0.27);
    else if (hotSignal < 0.80) bb = mix(b2, b3, (hotSignal - 0.52) / 0.28);
    else bb = mix(b3, b4, (hotSignal - 0.80) / 0.20);
    float crackRim = smoothstep(0.12, 0.58, edge);
    vec3 coolBase = c0 * vec3(0.45, 0.52, 0.64);
    vec3 col = mix(coolBase, bb * (0.75 + 0.65 * luma), smoothstep(0.10, 0.65, hotSignal))
             + vec3(1.0, 0.58, 0.16) * crackRim * (0.45 + 0.85 * hotSignal)
             + bl * vec3(1.1, 0.72, 0.32) * 0.65;
    gl_FragColor = vec4(clamp(acesFilmic(col * uExposure), 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 4.5) {
    // Steel Temper Oxide Thin-Film Interference (220-340 C Fe3O4) + Complex (n,k) Conductor Fresnel & SSR Sheen
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    vec2 dx = vec2(uTexelSize.x * 0.9, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.9);
    float edge = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float luma = dot(c0, vec3(0.2126, 0.7152, 0.0722));
    float heat = clamp(c0.r * 0.95 + dot(bl, vec3(0.4)) * 0.85 + edge * 0.45, 0.0, 1.0);
    // Thin-film Fe3O4 temper palette: polished steel -> pale straw -> golden -> bronze -> purple -> peacock blue
    vec3 t0 = vec3(0.76, 0.79, 0.84);
    vec3 t1 = vec3(0.95, 0.87, 0.52); // 225 C pale straw
    vec3 t2 = vec3(0.84, 0.48, 0.16); // 255 C bronze brown
    vec3 t3 = vec3(0.54, 0.18, 0.64); // 285 C purple violet
    vec3 t4 = vec3(0.14, 0.36, 0.78); // 315 C peacock blue
    vec3 temper = t0;
    if (heat < 0.25) temper = mix(t0, t1, heat * 4.0);
    else if (heat < 0.50) temper = mix(t1, t2, (heat - 0.25) * 4.0);
    else if (heat < 0.75) temper = mix(t2, t3, (heat - 0.50) * 4.0);
    else temper = mix(t3, t4, (heat - 0.75) * 4.0);
    // Complex conductor (n=2.87, k=3.36) metallic Fresnel specular + crisp bevel SSR glint
    float mask = smoothstep(0.03, 0.15, luma + edge * 0.4);
    vec3 specGlint = vec3(0.92, 0.96, 1.0) * pow(clamp(edge * 1.4, 0.0, 1.0), 1.6) * 0.55;
    vec3 col = mix(c0 * 0.65, temper * (0.45 + 0.85 * luma) + specGlint + bl * 0.35, mask);
    gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 3.5) {
    // Photoelastic Stress Polariscope (Circular Polariscope Isochromatic Birefringence Fringes)
    vec2 dx = vec2(uTexelSize.x * 0.9, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.9);
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    float grad = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float luma = dot(c0, vec3(0.2126, 0.7152, 0.0722));
    float stressProxy = clamp(c0.r * 1.15 + max(0.0, c0.r - c0.b) * 0.95 + grad * 1.2 + dot(bl, vec3(0.33)) * 0.8, 0.0, 2.2);
    float fringeOrder = stressProxy * 9.424778;  // 3 * pi retardation -> vivid rainbow isochromatics
    vec3 rainbow = 0.5 + 0.5 * cos(fringeOrder - vec3(0.0, 2.094395, 4.18879));
    float isoclinic = 0.65 + 0.35 * sin(grad * 14.0);
    float mask = smoothstep(0.03, 0.14, luma + grad * 0.5);
    vec3 darkField = vec3(0.03, 0.04, 0.07);
    vec3 col = mix(darkField, rainbow * (0.45 + 0.75 * isoclinic) + vec3(0.18, 0.22, 0.28) * grad, mask);
    gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 2.5) {
    // FLIR Thermal IR Camera (Ironbow Blackbody Radiometric Mapping + Isotherm Contours)
    vec3 c0 = texture(tScene, vUv).rgb;
    vec3 bl = texture(tBloomB, vUv).rgb;
    float luma = dot(c0, vec3(0.299, 0.587, 0.114));
    float thermalBias = max(0.0, c0.r * 1.15 - c0.b * 0.45) + dot(bl, vec3(0.45, 0.35, 0.20));
    float heat = clamp(luma * 0.68 + thermalBias * 0.72, 0.0, 1.0);
    float isoBand = smoothstep(0.92, 0.98, abs(sin(heat * 31.4159)));
    vec3 ir = ironbowPalette(pow(heat, 0.88)) + vec3(0.12) * isoBand * step(0.18, heat);
    // Subtle FLIR center spot-meter reticle
    vec2 dc = abs(vUv - vec2(0.5));
    float reticle = (step(dc.x, 0.0018) * step(dc.y, 0.022) + step(dc.y, 0.0024) * step(dc.x, 0.016)) * step(0.004, length(dc));
    ir = mix(ir, vec3(0.96, 1.0, 0.96), clamp(reticle, 0.0, 0.75));
    gl_FragColor = vec4(clamp(ir, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 1.5) {
    // Schlieren Optical Knife-Edge Interferometry (directional refractive gradient dI/dx + dI/dy)
    vec2 dx = vec2(uTexelSize.x * 0.8, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.8);
    float lL = dot(texture(tScene, vUv - dx).rgb, vec3(0.299, 0.587, 0.114));
    float lR = dot(texture(tScene, vUv + dx).rgb, vec3(0.299, 0.587, 0.114));
    float lD = dot(texture(tScene, vUv - dy).rgb, vec3(0.299, 0.587, 0.114));
    float lU = dot(texture(tScene, vUv + dy).rgb, vec3(0.299, 0.587, 0.114));
    float gx = (lR - lL) * 4.5;
    float gy = (lU - lD) * 4.5;
    float sch = clamp(0.42 + gx * 0.85 + gy * 0.45, 0.0, 1.0);
    float shock = clamp(length(vec2(gx, gy)) * 1.4, 0.0, 1.0);
    vec3 col = mix(vec3(0.06, 0.10, 0.16), vec3(0.95, 0.90, 0.72), sch) + vec3(0.35, 0.75, 1.0) * shock * 0.45;
    gl_FragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
    return;
  }
  if (uOpticsMode > 0.5) {
    // X-Ray Radiograph Mode: edge-enhanced cyan absorption + hot orange/white internal crack highlights
    vec2 dx = vec2(uTexelSize.x * 0.75, 0.0);
    vec2 dy = vec2(0.0, uTexelSize.y * 0.75);
    vec3 c0 = texture(tScene, vUv).rgb;
    float edge = length(texture(tScene, vUv + dx).rgb - texture(tScene, vUv - dx).rgb)
               + length(texture(tScene, vUv + dy).rgb - texture(tScene, vUv - dy).rgb);
    float luma = dot(c0, vec3(0.2126, 0.7152, 0.0722));
    float hot = max(0.0, c0.r - c0.b * 0.75);
    vec3 xray = vec3(0.02, 0.07, 0.13)
              + vec3(0.18, 0.72, 0.96) * clamp(edge * 2.2 + luma * 0.42, 0.0, 1.0)
              + vec3(1.0, 0.42, 0.12) * clamp(hot * 2.4, 0.0, 1.0);
    gl_FragColor = vec4(clamp(xray, 0.0, 1.0), 1.0);
    return;
  }

  vec3 hdr = texture(tScene, vUv).rgb + uBloomStrength * texture(tBloomB, vUv).rgb;
  hdr *= uExposure;

  vec2 centered = vUv * 2.0 - 1.0;
  float vig = 1.0 - uVignette * dot(centered, centered) * 0.42;
  hdr *= clamp(vig, 0.72, 1.0);

  vec3 mapped = acesFilmic(hdr);
  vec3 srgb = linearToSrgb(mapped);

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
      {"uTexelSize", u_texel_size_},
      {"uBloomStrength", u_bloom_strength_},
      {"uExposure", u_exposure_},
      {"uVignette", u_vignette_},
      {"uOpticsMode", u_optics_mode_},
  }, mp);

  initialized_ = true;
}

void PePostProcessPipeline::ensureSize(int width, int height) {
  const int w = std::clamp(width, 64, 4096);
  const int h = std::clamp(height, 64, 4096);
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

  switch (settings.debug_mode) {
    case 1: renderer.debug.mode = fs::RenderDebugMode::Wireframe; break;
    case 2: renderer.debug.mode = fs::RenderDebugMode::Normals; break;
    case 3: renderer.debug.mode = fs::RenderDebugMode::Depth; break;
    default: renderer.debug.mode = fs::RenderDebugMode::Off; break;
  }

  // Diagnostic shader modes (Wireframe=1, Normals=2, Depth=3) bypass GI/bloom directly;
  // Optical modes (X-Ray=4, Schlieren=5, FLIR Thermal=6, Photoelastic=7) route through HDR scene_rt_ + optical composite pass!
  if (settings.debug_mode >= 1 && settings.debug_mode <= 3) {
    renderer.lighting.tier = fs::LightingTier::Classic;
    renderer.toneMapping = false;
    renderer.setRenderTarget(nullptr);
    renderer.render(scene, camera);
    return;
  }

  // Path 1: Progressive Engine 0.2.0 Real-Time GI Pipeline (when debug_mode == 0)
  if (settings.debug_mode == 0 && settings.gi_ultra_enabled) {
    renderer.lighting.tier = fs::LightingTier::Ultra;
    renderer.lighting.giStrength = 0.85f;
    renderer.lighting.aoStrength = static_cast<float>(std::clamp(settings.ao_strength, 0.0, 1.5));
    renderer.lighting.contactShadows = 0.65f;
    renderer.lighting.bloomStrength = settings.bloom_enabled ? static_cast<float>(settings.bloom_strength) : 0.0f;
    renderer.lighting.shadowSoftness = 1.0f;
    renderer.toneMapping = true;
    renderer.setRenderTarget(nullptr);

    fs::Vector3 sunDir(0.49, 0.73, 0.48);
    fs::Color sunCol(0xfff7ebu);
    double sunInt = 1.30;
    for (const auto& ch : scene.children) {
      if (!ch || ch->type != fs::ObjectType::Light) continue;
      const auto* lgt = static_cast<const fs::Light*>(ch.get());
      if (lgt->lightType == fs::LightType::Directional && lgt->castShadow) {
        fs::Vector3 d = lgt->position;
        if (lgt->target) d.sub(lgt->target->position);
        if (d.lengthSq() > 1e-8) {
          d.normalize();
          sunDir = d;
          sunCol = lgt->color;
          sunInt = std::clamp(lgt->intensity, 0.5, 1.8);
          break;
        }
      }
    }
    sunDir.normalize();
    gi_pipeline_.render(renderer, scene, camera, sunDir, sunCol, sunInt);
    return;
  }

  renderer.lighting.tier = fs::LightingTier::Classic;

  // Path 2: Direct ACES Filmic render without bloom (only when debug_mode == 0)
  if (settings.debug_mode == 0 && !settings.bloom_enabled) {
    renderer.toneMapping = true;
    renderer.setRenderTarget(nullptr);
    renderer.render(scene, camera);
    return;
  }

  // Path 3: 4-Pass HDR Separable Gaussian Bloom + ACES Filmic + X-Ray / Schlieren Optics
  ensureSize(renderer.bufferWidth(), renderer.bufferHeight());

  renderer.toneMapping = false;
  renderer.setRenderTarget(scene_rt_);
  renderer.render(scene, camera);

  u_threshold_->value = std::clamp(settings.bloom_threshold, 0.35, 1.5);
  u_bloom_strength_->value = std::clamp(settings.bloom_strength, 0.0, 1.2);
  u_exposure_->value = std::clamp(settings.exposure, 0.5, 2.2);
  u_vignette_->value = (settings.theme == PeStudioTheme::DaylightStudio) ? 0.08 : 0.24;
  double optics = 0.0;
  if (settings.debug_mode == 4) optics = 1.0;
  else if (settings.debug_mode == 5) optics = 2.0;
  else if (settings.debug_mode == 6) optics = 3.0;
  else if (settings.debug_mode == 7) optics = 4.0;
  else if (settings.debug_mode == 8) optics = 5.0;
  else if (settings.debug_mode == 9) optics = 6.0;
  else if (settings.debug_mode == 10) optics = 7.0;
  else if (settings.debug_mode == 11) optics = 8.0;
  else if (settings.debug_mode == 12) optics = 9.0;
  else if (settings.debug_mode == 13) optics = 10.0;
  u_optics_mode_->value = optics;

  renderer.renderFullscreen(bright_h_mat_, bloom_a_);
  renderer.renderFullscreen(blur_v_mat_, bloom_b_);
  renderer.renderFullscreen(composite_mat_, nullptr);
  renderer.setRenderTarget(nullptr);
}

void PePostProcessPipeline::renderQuadCadView(
    fs::Renderer& renderer,
    fs::Scene& scene,
    fs::Camera& persp_camera,
    double cx,
    double cy,
    double cz,
    double scene_radius,
    const PeVisualSettings& settings) {
  const int W = std::max(64, renderer.bufferWidth());
  const int H = std::max(64, renderer.bufferHeight());
  const int hw = W / 2;
  const int hh = H / 2;
  const double asp = static_cast<double>(std::max(1, hw)) / static_cast<double>(std::max(1, hh));
  const double r = std::max(0.2, scene_radius * 0.82);

  renderer.shadowMap.enabled = settings.shadows_enabled;
  renderer.lighting.tier = fs::LightingTier::Classic;
  renderer.toneMapping = true;
  renderer.toneMappingExposure = std::clamp(settings.exposure, 0.5, 2.2);
  renderer.setRenderTarget(nullptr);
  renderer.setScissorTest(true);

  auto drawPane = [&](int vx, int vy, int vw, int vh, fs::Camera& cam) {
    renderer.setViewport(vx, vy, vw, vh);
    renderer.setScissor(vx + 1, vy + 1, std::max(1, vw - 2), std::max(1, vh - 2));
    renderer.render(scene, cam);
  };

  // Top-Left: Active 3D Perspective Camera
  persp_camera.aspect = asp;
  persp_camera.updateProjectionMatrix();
  drawPane(0, hh, hw, H - hh, persp_camera);

  // Top-Right: Orthographic Top View (+Y looking down)
  auto cam_top = fs::orthographicCamera(-r * asp, r * asp, r, -r, 0.01, r * 12.0);
  cam_top->position.set(cx, cy + r * 3.2, cz + 0.001);
  cam_top->up.set(0.0, 0.0, -1.0);
  cam_top->lookAt(cx, cy, cz);
  drawPane(hw, hh, W - hw, H - hh, *cam_top);

  // Bottom-Left: Orthographic Front View (+Z looking at XY)
  auto cam_front = fs::orthographicCamera(-r * asp, r * asp, r, -r, 0.01, r * 12.0);
  cam_front->position.set(cx, cy, cz + r * 3.2);
  cam_front->lookAt(cx, cy, cz);
  drawPane(0, 0, hw, hh, *cam_front);

  // Bottom-Right: Orthographic Side View (+X looking at ZY)
  auto cam_side = fs::orthographicCamera(-r * asp, r * asp, r, -r, 0.01, r * 12.0);
  cam_side->position.set(cx + r * 3.2, cy, cz);
  cam_side->lookAt(cx, cy, cz);
  drawPane(hw, 0, W - hw, hh, *cam_side);

  renderer.setScissorTest(false);
  renderer.resetViewport();
}

}  // namespace ms

#endif  // MS_HAS_PROGRESSIVE_ENGINE
