// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/glass_fracture_3d_solver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiG = 3.14159265358979323846;

inline double hashDet(int a, int b, int seed) noexcept {
  std::uint32_t h = (static_cast<std::uint32_t>(a) * 374761393u +
                     static_cast<std::uint32_t>(b) * 668265263u +
                     static_cast<std::uint32_t>(seed) * 1442695041u);
  h = (h ^ (h >> 13)) * 1274126177u;
  return static_cast<double>((h ^ (h >> 16)) & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

// Exact Sutherland-Hodgman convex polygon clipping against half-plane: (p - mid) . n <= 0
std::vector<GlassPoly2D> clipPolygonHalfPlane(const std::vector<GlassPoly2D>& poly,
                                              double mx, double my, double nx, double ny) {
  std::vector<GlassPoly2D> out;
  if (poly.size() < 3) return out;
  out.reserve(poly.size() + 2);
  auto dist = [&](const GlassPoly2D& p) { return (p.x - mx) * nx + (p.y - my) * ny; };
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto& cur = poly[i];
    const auto& nxt = poly[(i + 1) % poly.size()];
    const double dc = dist(cur);
    const double dn = dist(nxt);
    const bool in_c = (dc <= 1e-9);
    const bool in_n = (dn <= 1e-9);
    if (in_c && in_n) {
      out.push_back(nxt);
    } else if (in_c && !in_n) {
      const double t = dc / (dc - dn);
      out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y)});
    } else if (!in_c && in_n) {
      const double t = dc / (dc - dn);
      out.push_back({cur.x + t * (nxt.x - cur.x), cur.y + t * (nxt.y - cur.y)});
      out.push_back(nxt);
    }
  }
  return out;
}

double polygonArea(const std::vector<GlassPoly2D>& poly) noexcept {
  if (poly.size() < 3) return 0.0;
  double a = 0.0;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto& p0 = poly[i];
    const auto& p1 = poly[(i + 1) % poly.size()];
    a += p0.x * p1.y - p1.x * p0.y;
  }
  return 0.5 * std::abs(a);
}

GlassPoly2D polygonCentroid(const std::vector<GlassPoly2D>& poly) noexcept {
  if (poly.empty()) return {0.0, 0.0};
  double sx = 0.0, sy = 0.0;
  for (const auto& p : poly) { sx += p.x; sy += p.y; }
  const double inv = 1.0 / static_cast<double>(poly.size());
  return {sx * inv, sy * inv};
}

// Clip a polygon to the exact rectangular pane [-hw, +hw] x [-hh, +hh]
std::vector<GlassPoly2D> clipToPaneRect(std::vector<GlassPoly2D> poly, double hw, double hh) {
  poly = clipPolygonHalfPlane(poly, hw, 0.0, 1.0, 0.0);
  poly = clipPolygonHalfPlane(poly, -hw, 0.0, -1.0, 0.0);
  poly = clipPolygonHalfPlane(poly, 0.0, hh, 0.0, 1.0);
  poly = clipPolygonHalfPlane(poly, 0.0, -hh, 0.0, -1.0);
  return poly;
}

void rotateEulerXYZ(double rx, double ry, double rz, double x, double y, double z,
                    double& ox, double& oy, double& oz) noexcept {
  const double cx = std::cos(rx), sx = std::sin(rx);
  const double cy = std::cos(ry), sy = std::sin(ry);
  const double cz = std::cos(rz), sz = std::sin(rz);
  const double y1 = y * cx - z * sx;
  const double z1 = y * sx + z * cx;
  const double x2 = x * cy + z1 * sy;
  const double z2 = -x * sy + z1 * cy;
  ox = x2 * cz - y1 * sz;
  oy = x2 * sz + y1 * cz;
  oz = z2;
}

// Compute unit face normal from 3 vertices (p0, p1, p2)
void faceNormal(const std::array<float, 3>& p0, const std::array<float, 3>& p1, const std::array<float, 3>& p2,
                float& nx, float& ny, float& nz) noexcept {
  const float ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
  const float vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
  nx = uy * vz - uz * vy;
  ny = uz * vx - ux * vz;
  nz = ux * vy - uy * vx;
  const float len = std::sqrt(nx * nx + ny * ny + nz * nz);
  if (len > 1e-9f) {
    const float inv = 1.0f / len;
    nx *= inv; ny *= inv; nz *= inv;
  } else {
    nx = 0.0f; ny = 0.0f; nz = 1.0f;
  }
}

bool isOuterPaneBoundary(const GlassPoly2D& p0, const GlassPoly2D& p1, double hw, double hh) noexcept {
  return (std::abs(p0.x - hw) < 1e-4 && std::abs(p1.x - hw) < 1e-4) ||
         (std::abs(p0.x + hw) < 1e-4 && std::abs(p1.x + hw) < 1e-4) ||
         (std::abs(p0.y - hh) < 1e-4 && std::abs(p1.y - hh) < 1e-4) ||
         (std::abs(p0.y + hh) < 1e-4 && std::abs(p1.y + hh) < 1e-4);
}
}  // namespace

GlassMaterialKind parseGlassMaterialKind(std::string_view name) noexcept {
  if (name == "tempered_esg" || name == "esg" || name == "tempered") return GlassMaterialKind::TemperedAutoSideEsg;
  if (name == "annealed_float" || name == "float" || name == "window") return GlassMaterialKind::AnnealedFloatWindow;
  if (name == "armored_br7" || name == "bulletproof" || name == "br7") return GlassMaterialKind::ArmoredBulletproofBr7;
  if (name == "gorilla_ion" || name == "gorilla" || name == "rupert") return GlassMaterialKind::ChemicallyTemperedGorilla;
  if (name == "polycarbonate_lens" || name == "polycarbonate" || name == "headlight") return GlassMaterialKind::PolycarbonateHeadlightLens;
  return GlassMaterialKind::LaminatedWindshieldVsg;
}

GlassImpactorKind parseGlassImpactorKind(std::string_view name) noexcept {
  if (name == "gravel_stone" || name == "stone") return GlassImpactorKind::HighwayGravelStone;
  if (name == "spark_plug" || name == "ceramic") return GlassImpactorKind::CeramicSparkPlugTip;
  if (name == "pole_impact" || name == "pole") return GlassImpactorKind::HeavySteelPoleCorner;
  if (name == "bullet_762ap" || name == "bullet") return GlassImpactorKind::Rifle762ApBullet;
  if (name == "frame_racking" || name == "racking") return GlassImpactorKind::FrameRackingTwist;
  return GlassImpactorKind::PedestrianHeadform45kg;
}

double GlassFracture3DSolver::analyticalGriffithStressMpa(double k_ic_mpa_sqrtm, double flaw_um, double geom_y) noexcept {
  const double a_m = std::max(1.0e-7, flaw_um * 1e-6);
  return k_ic_mpa_sqrtm / (std::max(0.5, geom_y) * std::sqrt(kPiG * a_m));
}

double GlassFracture3DSolver::analyticalRayleighSpeedMs(double E_gpa, double nu, double rho_kg_m3) noexcept {
  const double E = E_gpa * 1e9;
  const double G = E / (2.0 * (1.0 + nu));
  const double cs = std::sqrt(G / std::max(100.0, rho_kg_m3));
  return cs * ((0.862 + 1.14 * nu) / (1.0 + nu));
}

double GlassFracture3DSolver::analyticalYoffeBranchSpeedMs(double E_gpa, double nu, double rho_kg_m3) noexcept {
  return 0.48 * analyticalRayleighSpeedMs(E_gpa, nu, rho_kg_m3);
}

double GlassFracture3DSolver::analyticalHertzContactMpa(double force_n, double tip_radius_mm, double E_glass_gpa, double nu_glass,
                                                       double E_imp_gpa, double nu_imp) noexcept {
  const double R = std::max(0.05e-3, tip_radius_mm * 1e-3);
  const double F = std::max(0.1, force_n);
  const double inv_es = (1.0 - nu_glass * nu_glass) / (E_glass_gpa * 1e9) + (1.0 - nu_imp * nu_imp) / (E_imp_gpa * 1e9);
  const double E_star = 1.0 / std::max(1e-13, inv_es);
  const double p0_pa = std::cbrt((6.0 * F * E_star * E_star) / (kPiG * kPiG * kPiG * R * R));
  return p0_pa * 1e-6;
}

double GlassFracture3DSolver::analyticalTemperedStrainEnergyDensityJm3(double sigma_core_mpa, double E_gpa, double nu) noexcept {
  const double sig = sigma_core_mpa * 1e6;
  return ((1.0 - nu) / (E_gpa * 1e9)) * sig * sig;
}

GlassFracture3DSolver::GlassFracture3DSolver(const GlassFractureConfig& cfg) : cfg_(cfg) {
  reset();
}

void GlassFracture3DSolver::setConfig(const GlassFractureConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void GlassFracture3DSolver::resolveMaterialProps() {
  const double t_c = std::clamp(cfg_.temperature_c, -30.0, 50.0);
  const double cold_embrittle = (t_c < 0.0) ? std::clamp(1.0 + t_c / 55.0, 0.45, 1.0) : 1.0;

  switch (cfg_.glass) {
    case GlassMaterialKind::TemperedAutoSideEsg:
      summary_.glass_name = "EN 12150 Tempered Side / Shelter Glass (ESG)";
      E_gpa_ = 70.0; nu_ = 0.22; rho_ = 2500.0; k_ic_ = 0.78;
      thick_m_ = std::clamp(cfg_.thickness_mm > 0.0 ? cfg_.thickness_mm : 5.0, 3.5, 12.0) * 1e-3;
      surf_comp_mpa_ = -112.0; core_tens_mpa_ = 54.0; pvb_tear_j_ = 0.0; v50_ms_ = 95.0;
      break;
    case GlassMaterialKind::AnnealedFloatWindow:
      summary_.glass_name = "Annealed Float Architectural Glass (Soda-Lime)";
      E_gpa_ = 70.0; nu_ = 0.22; rho_ = 2500.0; k_ic_ = 0.75;
      thick_m_ = std::clamp(cfg_.thickness_mm > 0.0 ? cfg_.thickness_mm : 6.0, 3.0, 15.0) * 1e-3;
      surf_comp_mpa_ = 0.0; core_tens_mpa_ = 0.0; pvb_tear_j_ = 0.0; v50_ms_ = 60.0;
      break;
    case GlassMaterialKind::ArmoredBulletproofBr7:
      summary_.glass_name = "Multi-Layer Bulletproof Armored Glass (EN 1063 BR7)";
      E_gpa_ = 64.0; nu_ = 0.24; rho_ = 2320.0; k_ic_ = 1.40;
      thick_m_ = std::clamp(cfg_.thickness_mm > 15.0 ? cfg_.thickness_mm : 54.0, 32.0, 72.0) * 1e-3;
      surf_comp_mpa_ = -65.0; core_tens_mpa_ = 20.0; pvb_tear_j_ = 3800.0; v50_ms_ = 880.0;
      break;
    case GlassMaterialKind::ChemicallyTemperedGorilla:
      summary_.glass_name = "Ion-Exchanged Aluminosilicate (Gorilla / HUD Glass)";
      E_gpa_ = 74.0; nu_ = 0.21; rho_ = 2430.0; k_ic_ = 0.88;
      thick_m_ = std::clamp(cfg_.thickness_mm > 0.0 ? cfg_.thickness_mm : 2.5, 1.0, 6.0) * 1e-3;
      surf_comp_mpa_ = -820.0; core_tens_mpa_ = 68.0; pvb_tear_j_ = 0.0; v50_ms_ = 135.0;
      break;
    case GlassMaterialKind::PolycarbonateHeadlightLens:
      summary_.glass_name = "Automotive Polycarbonate Headlight / Ampel Lens (PC)";
      E_gpa_ = 2.4; nu_ = 0.37; rho_ = 1200.0; k_ic_ = 3.20;
      thick_m_ = std::clamp(cfg_.thickness_mm > 0.0 ? cfg_.thickness_mm : 3.5, 2.0, 8.0) * 1e-3;
      surf_comp_mpa_ = 0.0; core_tens_mpa_ = 0.0; pvb_tear_j_ = 650.0 * cold_embrittle; v50_ms_ = 210.0;
      break;
    case GlassMaterialKind::LaminatedWindshieldVsg:
    default:
      summary_.glass_name = "ECE R43 Laminated Automotive Windshield (VSG / PVB)";
      E_gpa_ = 68.0; nu_ = 0.23; rho_ = 2460.0; k_ic_ = 0.76;
      thick_m_ = std::clamp(cfg_.thickness_mm > 0.0 ? cfg_.thickness_mm : 5.0, 4.0, 10.0) * 1e-3;
      surf_comp_mpa_ = -18.0; core_tens_mpa_ = 8.0; pvb_tear_j_ = 480.0 * cold_embrittle; v50_ms_ = 165.0;
      break;
  }

  const double vol_m3 = std::clamp(cfg_.width_m, 0.4, 3.0) * std::clamp(cfg_.height_m, 0.3, 2.5) * thick_m_;
  summary_.crack_wave_speed_m_s = analyticalYoffeBranchSpeedMs(E_gpa_, nu_, rho_);
  summary_.surface_prestress_mpa = surf_comp_mpa_;
  summary_.stored_strain_energy_j = analyticalTemperedStrainEnergyDensityJm3(core_tens_mpa_, E_gpa_, nu_) * vol_m3;
}

double GlassFracture3DSolver::crownZ(double x) const noexcept {
  const double hw = 0.5 * std::clamp(cfg_.width_m, 0.4, 3.0);
  const double crown = (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) ? std::clamp(cfg_.crown_depth_m, 0.0, 0.16) : 0.0;
  const double u = std::clamp(x / std::max(0.1, hw), -1.0, 1.0);
  return -crown * (u * u);
}

double GlassFracture3DSolver::crownNormalX(double x) const noexcept {
  const double hw = 0.5 * std::clamp(cfg_.width_m, 0.4, 3.0);
  const double crown = (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) ? std::clamp(cfg_.crown_depth_m, 0.0, 0.16) : 0.0;
  // dz/dx = -2 * crown * x / hw^2 -> surface tilt angle around Y axis
  return std::atan2(2.0 * crown * x, hw * hw);
}

// High-density O(N) spatial-grid Voronoi tessellation (320-360 convex dice cells with butterfly impact concentration!)
void GlassFracture3DSolver::buildVoronoiMosaic(double hit_x, double hit_y, int target_cells) {
  shards_.clear();
  cracks_.clear();
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W;
  const double hh = 0.5 * H;

  const int cols = std::max(10, static_cast<int>(std::round(std::sqrt(static_cast<double>(target_cells) * (W / H)))));
  const int rows = std::max(7, static_cast<int>(std::round(static_cast<double>(target_cells) / static_cast<double>(cols))));
  const double dx = W / static_cast<double>(cols);
  const double dy = H / static_cast<double>(rows);

  struct Seed { double x, y; int gx, gy; };
  std::vector<Seed> seeds;
  seeds.reserve(static_cast<std::size_t>(cols * rows + 24));
  std::vector<std::vector<int>> grid(static_cast<std::size_t>(cols * rows));

  auto addSeed = [&](double sx, double sy) {
    sx = std::clamp(sx, -hw + 0.004, hw - 0.004);
    sy = std::clamp(sy, -hh + 0.004, hh - 0.004);
    const int gx = std::clamp(static_cast<int>((sx + hw) / dx), 0, cols - 1);
    const int gy = std::clamp(static_cast<int>((sy + hh) / dy), 0, rows - 1);
    const int idx = static_cast<int>(seeds.size());
    seeds.push_back({sx, sy, gx, gy});
    grid[static_cast<std::size_t>(gy * cols + gx)].push_back(idx);
  };

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const double jx = (hashDet(c, r, 17) - 0.5) * 0.78 * dx;
      const double jy = (hashDet(c, r, 53) - 0.5) * 0.78 * dy;
      double sx = -hw + (static_cast<double>(c) + 0.5) * dx + jx;
      double sy = -hh + (static_cast<double>(r) + 0.5) * dy + jy;
      // Gently pull seeds near the strike point inward to form real ESG "butterfly" micro-dice origin!
      const double rx = sx - hit_x, ry = sy - hit_y;
      const double dist = std::hypot(rx, ry);
      if (dist > 0.015 && dist < 0.24) {
        const double pull = 0.22 * std::exp(-(dist * dist) / 0.022);
        sx -= rx * pull;
        sy -= ry * pull;
      }
      addSeed(sx, sy);
    }
  }
  // Extra dense butterfly cluster right around the ceramic/impact origin
  for (int k = 0; k < 14; ++k) {
    const double ang = (2.0 * kPiG * static_cast<double>(k)) / 14.0 + hashDet(k, 7, 101) * 0.3;
    const double rad = 0.025 + 0.065 * hashDet(k, 19, 203);
    addSeed(hit_x + rad * std::cos(ang), hit_y + rad * std::sin(ang));
  }

  // Exact Sutherland-Hodgman Voronoi clipping using 5x5 spatial grid neighborhoods (O(N), <0.5 ms!)
  const std::vector<GlassPoly2D> rect = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
  // High-speed camera wave pacing: spans full pane in ~0.065 s (0.33 s in 0.2x slow-mo) so branching wavefront sparkles clearly!
  const double visual_wave_speed = std::max(W, H) / 0.065;
  int sid = 1;

  for (std::size_t i = 0; i < seeds.size(); ++i) {
    auto cell = rect;
    const auto& s0 = seeds[i];
    const int gx0 = std::max(0, s0.gx - 2), gx1 = std::min(cols - 1, s0.gx + 2);
    const int gy0 = std::max(0, s0.gy - 2), gy1 = std::min(rows - 1, s0.gy + 2);
    for (int gy = gy0; gy <= gy1; ++gy) {
      for (int gx = gx0; gx <= gx1; ++gx) {
        for (int j : grid[static_cast<std::size_t>(gy * cols + gx)]) {
          if (static_cast<std::size_t>(j) == i) continue;
          const double vx = seeds[static_cast<std::size_t>(j)].x - s0.x;
          const double vy = seeds[static_cast<std::size_t>(j)].y - s0.y;
          const double d2 = vx * vx + vy * vy;
          if (d2 < 1e-10) continue;
          const double mx = 0.5 * (s0.x + seeds[static_cast<std::size_t>(j)].x);
          const double my = 0.5 * (s0.y + seeds[static_cast<std::size_t>(j)].y);
          cell = clipPolygonHalfPlane(cell, mx, my, vx, vy);
          if (cell.size() < 3) break;
        }
        if (cell.size() < 3) break;
      }
      if (cell.size() < 3) break;
    }
    if (cell.size() < 3) continue;
    const double area_m2 = polygonArea(cell);
    if (area_m2 < 1e-6) continue;
    const auto cen = polygonCentroid(cell);

    GlassShard3D sh{};
    sh.id = sid++;
    sh.cx = cen.x; sh.cy = cen.y; sh.cz = crownZ(cen.x);
    sh.px = sh.cx; sh.py = sh.cy; sh.pz = sh.cz;
    sh.area_cm2 = area_m2 * 1e4;
    sh.dist_from_hit_m = std::hypot(sh.cx - hit_x, sh.cy - hit_y);
    sh.crack_arrival_s = sh.dist_from_hit_m / std::max(1.0, visual_wave_speed);
    // Distinct per-dice facet micro-tilt (+/- 2.2 deg) makes cracked ESG shimmer like real crystals!
    sh.tilt_x = (hashDet(sh.id, 13, 311) - 0.5) * 0.085;
    sh.tilt_y = (hashDet(sh.id, 29, 419) - 0.5) * 0.085;
    sh.local_poly.reserve(cell.size());
    for (const auto& pt : cell) sh.local_poly.push_back({pt.x - cen.x, pt.y - cen.y});

    // Emit crisp TIR crack borders along half of internal polygon edges
    for (std::size_t e = 0; e < cell.size(); ++e) {
      const auto& p0 = cell[e];
      const auto& p1 = cell[(e + 1) % cell.size()];
      if (isOuterPaneBoundary(p0, p1, hw, hh)) continue;
      if (p0.x < p1.x || (std::abs(p0.x - p1.x) < 1e-6 && p0.y < p1.y)) {
        const double dm = std::hypot(0.5 * (p0.x + p1.x) - hit_x, 0.5 * (p0.y + p1.y) - hit_y);
        cracks_.push_back({static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(crownZ(p0.x) + 0.002),
                           static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(crownZ(p1.x) + 0.002),
                           dm / std::max(1.0, visual_wave_speed), false, false, 0.92f});
      }
    }
    shards_.push_back(std::move(sh));
  }
}

// Organic Yoffe-bifurcating, staggered-hoop (T-junction) windshield / float / BR7 spiderweb generator!
void GlassFracture3DSolver::buildOrganicSpiderweb(double hit_x, double hit_y, int base_spokes, int n_rings,
                                                  bool jagged_float, bool enable_bifurcation) {
  shards_.clear();
  cracks_.clear();
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W;
  const double hh = 0.5 * H;
  const double max_r = std::hypot(W, H) * 1.08;
  const double visual_wave_speed = std::max(W, H) / 0.065;
  const bool dual_ply = (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg ||
                         cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7);

  // Build non-uniform clustered radial angles (real cracks cluster asymmetrically, never sterile uniform steps!)
  std::vector<double> base_angs(static_cast<std::size_t>(base_spokes));
  for (int s = 0; s < base_spokes; ++s) {
    const double step_a = (2.0 * kPiG) / static_cast<double>(base_spokes);
    const double jitter = (hashDet(s, 11, 91) - 0.5) * (jagged_float ? 0.65 : 0.54) * step_a;
    base_angs[static_cast<std::size_t>(s)] = step_a * static_cast<double>(s) + jitter;
  }
  std::sort(base_angs.begin(), base_angs.end());

  // Curved spoke angle function: smooth stress-field bend + slight stochastic kink at ring crossings!
  auto spokePoint = [&](double base_a, int spoke_id, double r, int ring_idx) -> GlassPoly2D {
    const double bend = (hashDet(spoke_id, 41, 137) - 0.5) * (jagged_float ? 0.24 : 0.19) * std::min(1.0, r / 0.55);
    const double kink = (ring_idx > 0 ? (hashDet(spoke_id, ring_idx, 31) - 0.5) * 0.048 : 0.0);
    const double a = base_a + bend + kink;
    return {hit_x + r * std::cos(a), hit_y + r * std::sin(a)};
  };

  // Base logarithmic ring schedule (dense crushed Hertzian crater -> organically spaced hoop rings)
  std::vector<double> base_radii(static_cast<std::size_t>(n_rings + 1), 0.0);
  for (int r = 1; r <= n_rings; ++r) {
    const double u = static_cast<double>(r) / static_cast<double>(n_rings);
    base_radii[static_cast<std::size_t>(r)] =
        (r == n_rings) ? max_r : (0.036 + (max_r * 0.68) * std::pow(u, jagged_float ? 1.75 : 1.52));
  }

  int sid = 1;
  auto pushShard = [&](std::vector<GlassPoly2D> poly, int ring_idx, double r_mid) {
    poly = clipToPaneRect(std::move(poly), hw, hh);
    if (poly.size() < 3) return;
    const double area_m2 = polygonArea(poly);
    if (area_m2 < 1e-6) return;
    const auto cen = polygonCentroid(poly);

    GlassShard3D sh{};
    sh.id = sid++;
    sh.cx = cen.x; sh.cy = cen.y; sh.cz = crownZ(cen.x);
    sh.px = sh.cx; sh.py = sh.cy; sh.pz = sh.cz;
    sh.area_cm2 = area_m2 * 1e4;
    sh.dist_from_hit_m = std::hypot(sh.cx - hit_x, sh.cy - hit_y);
    sh.crack_arrival_s = sh.dist_from_hit_m / std::max(1.0, visual_wave_speed);
    // Individual shard micro-tilt (stronger near impact crater!) breaks up reflections & refraction realistically!
    const double tilt_amp = 0.035 + 0.075 * std::exp(-(r_mid * r_mid) / 0.14);
    sh.tilt_x = (hashDet(sh.id, 17, 503) - 0.5) * tilt_amp;
    sh.tilt_y = (hashDet(sh.id, 23, 607) - 0.5) * tilt_amp;

    const bool near_border = (std::abs(sh.cx) > hw * 0.70 || std::abs(sh.cy) > hh * 0.70);
    sh.frame_wedged = jagged_float && near_border && (ring_idx >= n_rings - 2);
    sh.local_poly.reserve(poly.size());
    for (const auto& pt : poly) sh.local_poly.push_back({pt.x - cen.x, pt.y - cen.y});

    // Emit crisp TIR crack segments (plus subtle parallax inner-ply cracks for laminated VSG / BR7!)
    for (std::size_t e = 0; e < poly.size(); ++e) {
      const auto& p0 = poly[e];
      const auto& p1 = poly[(e + 1) % poly.size()];
      if (isOuterPaneBoundary(p0, p1, hw, hh)) continue;
      const double dm = std::hypot(0.5 * (p0.x + p1.x) - hit_x, 0.5 * (p0.y + p1.y) - hit_y);
      const double dr0 = std::hypot(p0.x - hit_x, p0.y - hit_y);
      const double dr1 = std::hypot(p1.x - hit_x, p1.y - hit_y);
      const bool conc = (std::abs(dr0 - dr1) < 0.045);
      const double arr = dm / std::max(1.0, visual_wave_speed);
      cracks_.push_back({static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(crownZ(p0.x)),
                         static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(crownZ(p1.x)),
                         arr, conc, false, conc ? 0.84f : 1.0f});
      // Laminated dual-ply offset crack on back glass layer creates unmistakable double-glint parallax!
      if (dual_ply && (!conc || hashDet(sh.id, static_cast<int>(e), 719) > 0.35)) {
        const float ox = static_cast<float>((hashDet(sh.id, static_cast<int>(e), 811) - 0.5) * 0.0045);
        const float oy = static_cast<float>((hashDet(sh.id, static_cast<int>(e), 823) - 0.5) * 0.0045);
        cracks_.push_back({static_cast<float>(p0.x) + ox, static_cast<float>(p0.y) + oy, static_cast<float>(crownZ(p0.x)),
                           static_cast<float>(p1.x) + ox, static_cast<float>(p1.y) + oy, static_cast<float>(crownZ(p1.x)),
                           arr + 0.006, conc, true, 0.62f});
      }
    }
    shards_.push_back(std::move(sh));
  };

  // For each base sector, apply STAGGERED per-sector hoop radii (brick-like T-junctions!)
  // and Yoffe Y-bifurcation beyond ring >= 2 (doubles angular density organically outward!)
  for (int s = 0; s < base_spokes; ++s) {
    const double a0 = base_angs[static_cast<std::size_t>(s)];
    const double a1 = base_angs[static_cast<std::size_t>((s + 1) % base_spokes)] +
                      ((s + 1 == base_spokes) ? 2.0 * kPiG : 0.0);
    const double a_mid = 0.5 * (a0 + a1) + (hashDet(s, 7, 907) - 0.5) * 0.22 * (a1 - a0);
    // Stagger each sector's concentric ring radii independently (+/- 18% brick-like T-junction offset!)
    std::vector<double> sec_r(static_cast<std::size_t>(n_rings + 1), 0.0);
    for (int r = 1; r <= n_rings; ++r) {
      if (r == n_rings) {
        sec_r[static_cast<std::size_t>(r)] = max_r;
      } else {
        const double jitter = (hashDet(s, r, 353) - 0.5) * 0.34;
        const double dr_lo = base_radii[static_cast<std::size_t>(r)] - base_radii[static_cast<std::size_t>(r - 1)];
        const double dr_hi = base_radii[static_cast<std::size_t>(r + 1)] - base_radii[static_cast<std::size_t>(r)];
        const double span = std::min(dr_lo, dr_hi);
        sec_r[static_cast<std::size_t>(r)] = std::max(0.022, base_radii[static_cast<std::size_t>(r)] + jitter * span);
      }
    }

    // Decide whether this sector Y-bifurcates at ring 2 (creates organic branching forks!)
    const bool does_fork = enable_bifurcation && (n_rings >= 4) && (hashDet(s, 3, 991) > 0.22);
    const int fork_ring = does_fork ? 2 : 99;

    for (int r = 0; r < n_rings; ++r) {
      const double r0 = sec_r[static_cast<std::size_t>(r)];
      const double r1 = sec_r[static_cast<std::size_t>(r + 1)];
      const double r_mid = 0.5 * (r0 + r1);
      if (r == 0) {
        std::vector<GlassPoly2D> tri = {
            {hit_x, hit_y},
            spokePoint(a0, s, r1, 1),
            spokePoint(a1, (s + 1) % base_spokes, r1, 1),
        };
        pushShard(std::move(tri), r, r_mid);
      } else if (r < fork_ring) {
        std::vector<GlassPoly2D> quad = {
            spokePoint(a0, s, r0, r),
            spokePoint(a0, s, r1, r + 1),
            spokePoint(a1, (s + 1) % base_spokes, r1, r + 1),
            spokePoint(a1, (s + 1) % base_spokes, r0, r),
        };
        pushShard(std::move(quad), r, r_mid);
      } else if (r == fork_ring) {
        // Yoffe Y-fork transition: split outer edge at `a_mid` into two interlocking polygons!
        const auto p_in0 = spokePoint(a0, s, r0, r);
        const auto p_in1 = spokePoint(a1, (s + 1) % base_spokes, r0, r);
        const auto p_in_m = spokePoint(a_mid, s + 100, r0, r);
        const auto p_out0 = spokePoint(a0, s, r1, r + 1);
        const auto p_out_m = spokePoint(a_mid, s + 100, r1, r + 1);
        const auto p_out1 = spokePoint(a1, (s + 1) % base_spokes, r1, r + 1);
        pushShard({p_in0, p_out0, p_out_m, p_in_m}, r, r_mid);
        pushShard({p_in_m, p_out_m, p_out1, p_in1}, r, r_mid);
      } else {
        // Post-bifurcation outer rings: two staggered sub-sectors with independent hoop radii!
        const double r1_a = (r + 1 == n_rings) ? max_r : (r1 * (0.94 + 0.12 * hashDet(s, r, 461)));
        const double r1_b = (r + 1 == n_rings) ? max_r : (r1 * (0.94 + 0.12 * hashDet(s, r, 467)));
        pushShard({spokePoint(a0, s, r0, r),
                   spokePoint(a0, s, r1_a, r + 1),
                   spokePoint(a_mid, s + 100, r1_a, r + 1),
                   spokePoint(a_mid, s + 100, r0, r)}, r, r_mid);
        pushShard({spokePoint(a_mid, s + 100, r0, r),
                   spokePoint(a_mid, s + 100, r1_b, r + 1),
                   spokePoint(a1, (s + 1) % base_spokes, r1_b, r + 1),
                   spokePoint(a1, (s + 1) % base_spokes, r0, r)}, r, r_mid);
      }
    }
  }

  // Add fine secondary hairline micro-cracks radiating out of the Hertzian impact crater for ultra-crisp realism!
  if (!jagged_float) {
    const int n_micro = 24;
    for (int k = 0; k < n_micro; ++k) {
      const double a = (2.0 * kPiG * static_cast<double>(k)) / static_cast<double>(n_micro) + hashDet(k, 5, 613) * 0.22;
      const double r_a = 0.014 + 0.025 * hashDet(k, 9, 619);
      const double r_b = 0.075 + 0.145 * hashDet(k, 13, 631);
      const double mid_a = a + (hashDet(k, 17, 641) - 0.5) * 0.16;
      const double xm = std::clamp(hit_x + 0.55 * (r_a + r_b) * std::cos(mid_a), -hw, hw);
      const double ym = std::clamp(hit_y + 0.55 * (r_a + r_b) * std::sin(mid_a), -hh, hh);
      const double x0 = std::clamp(hit_x + r_a * std::cos(a), -hw, hw);
      const double y0 = std::clamp(hit_y + r_a * std::sin(a), -hh, hh);
      const double x1 = std::clamp(hit_x + r_b * std::cos(a + (mid_a - a) * 1.4), -hw, hw);
      const double y1 = std::clamp(hit_y + r_b * std::sin(a + (mid_a - a) * 1.4), -hh, hh);
      const double arr = r_b / std::max(1.0, visual_wave_speed);
      cracks_.push_back({static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(crownZ(x0)),
                         static_cast<float>(xm), static_cast<float>(ym), static_cast<float>(crownZ(xm)),
                         arr * 0.5, false, false, 0.72f});
      cracks_.push_back({static_cast<float>(xm), static_cast<float>(ym), static_cast<float>(crownZ(xm)),
                         static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(crownZ(x1)),
                         arr, false, false, 0.55f});
    }
  }
}

void GlassFracture3DSolver::buildPolygonalTessellation() {
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hx = (std::clamp(cfg_.impact_u, 0.08, 0.92) - 0.5) * W;
  const double hy = (std::clamp(cfg_.impact_v, 0.08, 0.92) - 0.5) * H;

  switch (cfg_.glass) {
    case GlassMaterialKind::TemperedAutoSideEsg:
      // 320 high-density EN 12150 Voronoi dice cells with butterfly impact cluster!
      buildVoronoiMosaic(hx, hy, 320);
      break;
    case GlassMaterialKind::ChemicallyTemperedGorilla:
      buildVoronoiMosaic(hx, hy, 360);
      break;
    case GlassMaterialKind::AnnealedFloatWindow:
      // Huge sharp asymmetric radial daggers (13 spokes x 2 staggered rings -> large wedged perimeter sabers!)
      buildOrganicSpiderweb(hx, hy, 13, 2, true, false);
      break;
    case GlassMaterialKind::PolycarbonateHeadlightLens:
      buildOrganicSpiderweb(hx, hy, 7, 2, true, false);
      break;
    case GlassMaterialKind::ArmoredBulletproofBr7:
      buildOrganicSpiderweb(hx, hy, 18, 7, false, true);
      break;
    case GlassMaterialKind::LaminatedWindshieldVsg:
    default:
      // Organic Yoffe-bifurcating staggered-hoop spiderweb (~180+ multi-scale windshield shards!)
      buildOrganicSpiderweb(hx, hy, 15, 7, false, true);
      break;
  }

  summary_.total_shards = static_cast<int>(shards_.size());
  double sum_a = 0.0;
  for (const auto& sh : shards_) sum_a += sh.area_cm2;
  summary_.mean_shard_area_cm2 = shards_.empty() ? 0.0 : (sum_a / static_cast<double>(shards_.size()));
}

// Truly split existing polygonal shards around a secondary DriveSim UV click strike!
void GlassFracture3DSolver::subdivideShardsAroundStrike(double hx, double hy, double radius_m, int strike_idx) {
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W, hh = 0.5 * H;

  // Pick 3 organic cut lines passing through the new impact point (hx, hy) to physically split touched shards!
  std::vector<GlassShard3D> next_shards;
  next_shards.reserve(shards_.size() + 48);
  int next_id = static_cast<int>(shards_.size()) + 1;

  for (const auto& sh : shards_) {
    const double d = std::hypot(sh.cx - hx, sh.cy - hy);
    if (sh.detached || d > radius_m * 1.15 || sh.area_cm2 < 12.0 || shards_.size() > 460) {
      next_shards.push_back(sh);
      continue;
    }
    // Convert shard polygon to pane space and cut it along a radial fracture line through (hx, hy)
    std::vector<GlassPoly2D> world_poly;
    world_poly.reserve(sh.local_poly.size());
    for (const auto& lp : sh.local_poly) world_poly.push_back({sh.cx + lp.x, sh.cy + lp.y});

    const double cut_ang = std::atan2(sh.cy - hy, sh.cx - hx) +
                           (hashDet(sh.id, strike_idx, 733) - 0.5) * 0.45;
    const double nx = -std::sin(cut_ang);
    const double ny = std::cos(cut_ang);
    auto pA = clipPolygonHalfPlane(world_poly, hx, hy, nx, ny);
    auto pB = clipPolygonHalfPlane(world_poly, hx, hy, -nx, -ny);
    if (pA.size() >= 3 && pB.size() >= 3 && polygonArea(pA) > 4e-5 && polygonArea(pB) > 4e-5) {
      for (auto& half_p : {pA, pB}) {
        const auto cen = polygonCentroid(half_p);
        GlassShard3D child = sh;
        child.id = next_id++;
        child.cx = cen.x; child.cy = cen.y; child.cz = crownZ(cen.x);
        child.px = child.cx; child.py = child.cy; child.pz = child.cz + child.bulge_z_m;
        child.area_cm2 = polygonArea(half_p) * 1e4;
        child.tilt_x = (hashDet(child.id, strike_idx, 743) - 0.5) * 0.11;
        child.tilt_y = (hashDet(child.id, strike_idx, 751) - 0.5) * 0.11;
        child.local_poly.clear();
        for (const auto& pt : half_p) child.local_poly.push_back({pt.x - cen.x, pt.y - cen.y});
        next_shards.push_back(std::move(child));
      }
    } else {
      next_shards.push_back(sh);
    }
  }
  shards_ = std::move(next_shards);
  summary_.total_shards = static_cast<int>(shards_.size());

  // Add realistic bullseye + star-break crack rings & kinked radial legs right at the new strike point!
  const int n_legs = 14;
  std::vector<double> leg_angs(static_cast<std::size_t>(n_legs));
  for (int k = 0; k < n_legs; ++k) {
    leg_angs[static_cast<std::size_t>(k)] =
        (2.0 * kPiG * static_cast<double>(k)) / static_cast<double>(n_legs) + hashDet(k, strike_idx, 77) * 0.28;
  }
  std::sort(leg_angs.begin(), leg_angs.end());

  for (int k = 0; k < n_legs; ++k) {
    const double a = leg_angs[static_cast<std::size_t>(k)];
    const double a_next = leg_angs[static_cast<std::size_t>((k + 1) % n_legs)] + ((k + 1 == n_legs) ? 2.0 * kPiG : 0.0);
    const double len = radius_m * (0.48 + 0.55 * hashDet(k, strike_idx, 89));
    const double mid_a = a + (hashDet(k, strike_idx, 97) - 0.5) * 0.14;
    const double xm = std::clamp(hx + 0.52 * len * std::cos(mid_a), -hw, hw);
    const double ym = std::clamp(hy + 0.52 * len * std::sin(mid_a), -hh, hh);
    const double x1 = std::clamp(hx + len * std::cos(a + (mid_a - a) * 1.3), -hw, hw);
    const double y1 = std::clamp(hy + len * std::sin(a + (mid_a - a) * 1.3), -hh, hh);
    cracks_.push_back({static_cast<float>(hx), static_cast<float>(hy), static_cast<float>(crownZ(hx)),
                       static_cast<float>(xm), static_cast<float>(ym), static_cast<float>(crownZ(xm)),
                       time_s_, false, false, 1.0f});
    cracks_.push_back({static_cast<float>(xm), static_cast<float>(ym), static_cast<float>(crownZ(xm)),
                       static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(crownZ(x1)),
                       time_s_ + 0.012, false, false, 0.85f});
    // Staggered bullseye concentric partial arcs (2 rings inside star!)
    for (int ring = 1; ring <= 2; ++ring) {
      const double rr = radius_m * (ring == 1 ? 0.24 : 0.52) * (0.86 + 0.28 * hashDet(k, strike_idx + ring * 13, 109));
      const double rx0 = std::clamp(hx + rr * std::cos(a), -hw, hw);
      const double ry0 = std::clamp(hy + rr * std::sin(a), -hh, hh);
      const double rx1 = std::clamp(hx + rr * std::cos(a_next), -hw, hw);
      const double ry1 = std::clamp(hy + rr * std::sin(a_next), -hh, hh);
      cracks_.push_back({static_cast<float>(rx0), static_cast<float>(ry0), static_cast<float>(crownZ(rx0)),
                         static_cast<float>(rx1), static_cast<float>(ry1), static_cast<float>(crownZ(rx1)),
                         time_s_ + 0.008 * ring, true, false, 0.90f});
    }
  }
}

void GlassFracture3DSolver::emitSpallBurst(double hx, double hy, double hz, double energy_j, int count, bool bidirectional) {
  const double v_base = std::clamp(1.2 + 0.55 * std::sqrt(std::max(0.5, energy_j)), 1.4, 9.5);
  const int seed_base = static_cast<int>(strikes_.size()) * 97 + static_cast<int>(spall_.size());
  for (int i = 0; i < count; ++i) {
    if (spall_.size() >= 480) break;
    const double ang = hashDet(i, seed_base, 11) * 2.0 * kPiG;
    const double rad = hashDet(i, seed_base, 23) * 0.065;
    const double spd = v_base * (0.35 + 0.95 * hashDet(i, seed_base, 37));
    const double dir_z = (bidirectional && (i % 3 == 0)) ? -0.65 : 1.0;
    GlassSpallParticle3D pt{};
    pt.x = hx + rad * std::cos(ang);
    pt.y = hy + rad * std::sin(ang);
    pt.z = hz + dir_z * 0.012;
    pt.vx = std::cos(ang) * spd * (0.35 + 0.55 * hashDet(i, seed_base, 43));
    pt.vy = std::sin(ang) * spd * (0.35 + 0.55 * hashDet(i, seed_base, 59)) + 0.65;
    pt.vz = dir_z * spd * (0.55 + 0.75 * hashDet(i, seed_base, 71));
    pt.sparkle = static_cast<float>(0.65 + 0.35 * hashDet(i, seed_base, 83));
    pt.age_s = 0.0;
    pt.active = true;
    spall_.push_back(pt);
  }
}

void GlassFracture3DSolver::evaluateImpactPhysics(const GlassStrikeRecord& st) {
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hx = (std::clamp(st.u, 0.08, 0.92) - 0.5) * W;
  const double hy = (std::clamp(st.v, 0.08, 0.92) - 0.5) * H;

  double E_imp = 200.0, nu_imp = 0.30, contact_f_n = 1200.0;
  double v_proj_ms = 20.0;
  switch (cfg_.impactor) {
    case GlassImpactorKind::CeramicSparkPlugTip:
      E_imp = 380.0; nu_imp = 0.22; contact_f_n = 210.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); v_proj_ms = 18.0; break;
    case GlassImpactorKind::HighwayGravelStone:
      E_imp = 65.0; nu_imp = 0.25; contact_f_n = 1450.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); v_proj_ms = 33.3; break;
    case GlassImpactorKind::PedestrianHeadform45kg:
      E_imp = 8.0; nu_imp = 0.35; contact_f_n = 5800.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); v_proj_ms = 11.1; break;
    case GlassImpactorKind::HeavySteelPoleCorner:
      E_imp = 210.0; nu_imp = 0.30; contact_f_n = 18500.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); v_proj_ms = 16.0; break;
    case GlassImpactorKind::Rifle762ApBullet:
      E_imp = 210.0; nu_imp = 0.29; contact_f_n = 42000.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); v_proj_ms = 830.0 * std::sqrt(std::max(0.2, cfg_.energy_scale)); break;
    case GlassImpactorKind::FrameRackingTwist:
      E_imp = 210.0; nu_imp = 0.30; contact_f_n = 3600.0 * std::max(0.2, cfg_.energy_scale); v_proj_ms = 2.0; break;
  }

  const double p0_mpa = analyticalHertzContactMpa(contact_f_n, st.tip_radius_mm, E_gpa_, nu_, E_imp, nu_imp);
  summary_.hertz_peak_stress_mpa = std::max(summary_.hertz_peak_stress_mpa, p0_mpa);
  summary_.impact_energy_j += st.energy_j;

  const double sigma_ring_mpa = ((1.0 - 2.0 * nu_) / 3.0) * p0_mpa;
  const double thresh_mpa = analyticalGriffithStressMpa(k_ic_, 45.0, 1.12) + std::abs(surf_comp_mpa_) * 0.92;
  const bool sharp_skin_pierce = (st.tip_radius_mm <= 0.6 && p0_mpa > std::abs(surf_comp_mpa_) * 4.5);
  const bool rack_trigger = (cfg_.impactor == GlassImpactorKind::FrameRackingTwist && (racking_drift_mm_ >= 9.5 || cfg_.energy_scale >= 0.75));
  const bool energy_trigger = (st.energy_j > (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens ? 140.0 : 4.5));

  if (sigma_ring_mpa > thresh_mpa * 0.55 || sharp_skin_pierce || rack_trigger || energy_trigger) {
    summary_.fracture_initiated = true;
  }
  if (!summary_.fracture_initiated) return;

  double crack_reach_m = 0.25;
  bool self_sustaining_cascade = false;

  switch (cfg_.glass) {
    case GlassMaterialKind::TemperedAutoSideEsg:
      self_sustaining_cascade = true;
      crack_reach_m = std::hypot(W, H) * 1.2;
      summary_.en12150_dice_per_50mm_sq = 68;
      summary_.fracture_pattern = cfg_.window_tint_film ? "ESG_TINT_HELD_VORONOI_MOSAIC" : "ESG_SUPERSONIC_VORONOI_DICE";
      break;

    case GlassMaterialKind::ChemicallyTemperedGorilla:
      self_sustaining_cascade = sharp_skin_pierce || (st.energy_j > 35.0);
      crack_reach_m = self_sustaining_cascade ? (std::hypot(W, H) * 1.15) : (0.12 + 0.08 * std::log1p(st.energy_j));
      summary_.en12150_dice_per_50mm_sq = self_sustaining_cascade ? 115 : 12;
      summary_.fracture_pattern = self_sustaining_cascade ? "ION_EXCHANGE_EXPLOSIVE_BURST" : "SURFACE_STAR_CHIP";
      break;

    case GlassMaterialKind::AnnealedFloatWindow:
      crack_reach_m = std::clamp(0.18 + 0.34 * std::log1p(st.energy_j * 0.25), 0.22, std::hypot(W, H) * 1.1);
      summary_.en12150_dice_per_50mm_sq = 4;
      summary_.fracture_pattern = "FLOAT_RAZOR_RADIAL_DAGGERS";
      break;

    case GlassMaterialKind::ArmoredBulletproofBr7:
      crack_reach_m = std::clamp(0.14 + 0.14 * std::log1p(st.energy_j * 0.08), 0.14, 0.72);
      summary_.perforated = (cfg_.impactor == GlassImpactorKind::Rifle762ApBullet && v_proj_ms > v50_ms_);
      summary_.behind_glass_spall_count = summary_.perforated ? 18 : 0;
      summary_.en12150_dice_per_50mm_sq = 26;
      summary_.fracture_pattern = summary_.perforated ? "BR7_PERFORATED_SPALL_EXIT" : "BR7_HERTZ_CONE_ARRESTED_ZERO_SPALL";
      break;

    case GlassMaterialKind::PolycarbonateHeadlightLens:
      crack_reach_m = std::clamp(0.10 + 0.15 * std::log1p(st.energy_j * 0.04), 0.10, 0.55);
      summary_.en12150_dice_per_50mm_sq = 2;
      summary_.fracture_pattern = (st.energy_j > pvb_tear_j_ * 0.45) ? "PC_DUCTILE_CHUNKS_CRAZED" : "PC_STRESS_WHITENING_INTACT";
      break;

    case GlassMaterialKind::LaminatedWindshieldVsg:
    default: {
      crack_reach_m = std::clamp(0.065 + 0.14 * std::pow(st.energy_j, 0.36), 0.075, std::hypot(W, H) * 1.05);
      const double bulge_mm = std::clamp(5.0 * std::sqrt(st.energy_j) * (1.0 - 0.004 * std::max(0.0, -cfg_.temperature_c)), 0.0, 145.0);
      summary_.max_pvb_bulge_mm = std::max(summary_.max_pvb_bulge_mm, bulge_mm);
      if (summary_.impact_energy_j >= pvb_tear_j_) {
        summary_.pvb_membrane_torn = true;
        summary_.perforated = true;
        summary_.behind_glass_spall_count = 14;
      }
      summary_.en12150_dice_per_50mm_sq = 18;
      summary_.fracture_pattern = summary_.pvb_membrane_torn ? "VSG_SPIDERWEB_PVB_TORN"
                                : (st.energy_j < 25.0 ? "VSG_LOCAL_STONE_CHIP_STAR" : "VSG_SPIDERWEB_PVB_BULGE");
      break;
    }
  }

  // Emit dramatic high-speed camera glass spall mist & sparkling powder spray at strike point!
  const int spall_n = (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg) ? 180
                    : (cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7 && !summary_.perforated) ? 95
                    : (strikes_.size() > 1 ? 85 : 135);
  const bool back_spray_only = (cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7 && !summary_.perforated) ||
                               (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg && !summary_.pvb_membrane_torn);
  emitSpallBurst(hx, hy, crownZ(hx), st.energy_j, spall_n, !back_spray_only);
  if (back_spray_only) {
    // Bounce spall mist strictly on impactor-facing (-Z) side (zero behind-glass spall for intact PVB / arrested BR7!)
    for (auto& pt : spall_) {
      if (pt.age_s < 1e-4 && pt.vz > 0.0) {
        pt.vz = -std::abs(pt.vz) * 0.65;
        pt.z = crownZ(hx) - 0.015;
      }
    }
  }

  const double visual_wave_speed = std::max(W, H) / 0.065;
  const double v_scale = std::clamp(std::sqrt(st.energy_j / 25.0), 0.35, 3.8);
  for (auto& sh : shards_) {
    const double d = std::hypot(sh.cx - hx, sh.cy - hy);
    // Natural irregular fracture arrest frontier (varies +/- 18% around crack_reach_m so edge isn't a sterile circle!)
    const double ragged_reach = crack_reach_m * (0.84 + 0.34 * hashDet(sh.id, 19, 977));
    if (d <= ragged_reach || self_sustaining_cascade) {
      sh.cracked = true;
      sh.dist_from_hit_m = std::min(sh.dist_from_hit_m, d);
      const double arr = st.strike_time_s + d / std::max(1.0, visual_wave_speed);
      sh.crack_arrival_s = (strikes_.size() == 1) ? arr : std::min(sh.crack_arrival_s, arr);

      // Dense milky-white pulverized Hertzian crater right around the impact point
      const double cone_r = std::clamp(0.042 + 0.014 * std::log1p(st.energy_j), 0.042, 0.145);
      sh.hertz_white_01 = std::max(sh.hertz_white_01, std::exp(-(d * d) / (cone_r * cone_r)));

      if (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) {
        const double bulge_r = std::max(0.18, 0.55 * crack_reach_m);
        const double b_m = (summary_.max_pvb_bulge_mm * 1e-3) * std::exp(-(d * d) / (bulge_r * bulge_r));
        sh.bulge_z_m = std::max(sh.bulge_z_m, b_m);
        if (summary_.pvb_membrane_torn && d < 0.22) {
          sh.detached = true;
          sh.vz = 3.2 * v_scale;
          sh.vx = (sh.cx - hx) * 4.2 + (hashDet(sh.id, 3, 7) - 0.5) * 1.1;
          sh.vy = (sh.cy - hy) * 4.2 + 1.1;
          sh.wx = (hashDet(sh.id, 5, 13) - 0.5) * 12.0;
          sh.wy = (hashDet(sh.id, 7, 17) - 0.5) * 12.0;
          sh.wz = (hashDet(sh.id, 11, 23) - 0.5) * 9.0;
        }
      } else if (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg ||
                 (cfg_.glass == GlassMaterialKind::ChemicallyTemperedGorilla && self_sustaining_cascade)) {
        if (!cfg_.window_tint_film) {
          sh.detached = true;
          const double out_v = (1.35 + 2.65 * std::exp(-d * 3.2)) * std::min(2.1, v_scale + 0.40);
          sh.vx = (sh.cx - hx) * 2.1 + (hashDet(sh.id, 3, 7) - 0.5) * 1.45;
          sh.vy = (sh.cy - hy) * 1.8 + 0.75 + hashDet(sh.id, 5, 13) * 1.15;
          sh.vz = out_v * (0.75 + 0.50 * hashDet(sh.id, 13, 41));
          sh.wx = (hashDet(sh.id, 7, 19) - 0.5) * 20.0;
          sh.wy = (hashDet(sh.id, 9, 23) - 0.5) * 20.0;
          sh.wz = (hashDet(sh.id, 11, 29) - 0.5) * 18.0;
        }
      } else if (cfg_.glass == GlassMaterialKind::AnnealedFloatWindow) {
        if (!sh.frame_wedged && d < crack_reach_m * 0.84) {
          sh.detached = true;
          sh.vx = (sh.cx - hx) * 3.4 + (hashDet(sh.id, 2, 11) - 0.5) * 0.9;
          sh.vy = (sh.cy - hy) * 2.6 + 0.55;
          sh.vz = (2.4 + 2.2 * std::exp(-d * 3.8)) * std::min(2.4, v_scale);
          sh.wx = (hashDet(sh.id, 4, 19) - 0.5) * 9.0;
          sh.wy = (hashDet(sh.id, 6, 23) - 0.5) * 9.0;
          sh.wz = (hashDet(sh.id, 8, 29) - 0.5) * 7.5;
        }
      } else if (cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7 && summary_.perforated && d < 0.16) {
        sh.detached = true;
        sh.vz = 13.5;
        sh.vx = (sh.cx - hx) * 16.0;
        sh.vy = (sh.cy - hy) * 16.0;
        sh.wx = 14.0; sh.wy = 12.0; sh.wz = 9.0;
      } else if (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens && st.energy_j > pvb_tear_j_ * 0.45 && d < 0.25) {
        sh.detached = true;
        sh.vz = 3.0 * v_scale;
        sh.vx = (sh.cx - hx) * 3.2;
        sh.vy = (sh.cy - hy) * 2.4 + 0.9;
        sh.wx = 4.5; sh.wy = 4.0;
      }
    }
  }

  double crack_len = 0.0;
  for (const auto& seg : cracks_) {
    if (seg.is_inner_ply) continue;
    const double dm = std::hypot(0.5 * (seg.x0 + seg.x1) - hx, 0.5 * (seg.y0 + seg.y1) - hy);
    if (dm <= crack_reach_m || self_sustaining_cascade) {
      crack_len += std::hypot(seg.x1 - seg.x0, seg.y1 - seg.y0);
    }
  }
  summary_.total_crack_length_m = std::max(summary_.total_crack_length_m, crack_len);
  summary_.strike_count = static_cast<int>(strikes_.size());
}

void GlassFracture3DSolver::strikeUv(double u, double v, double energy_j, double tip_radius_mm) {
  double def_e = 10.0, def_r = 4.0;
  switch (cfg_.impactor) {
    case GlassImpactorKind::CeramicSparkPlugTip: def_e = 0.65; def_r = 0.30; break;
    case GlassImpactorKind::HighwayGravelStone: def_e = 10.5; def_r = 4.0; break;
    case GlassImpactorKind::PedestrianHeadform45kg: def_e = 278.0; def_r = 82.0; break;
    case GlassImpactorKind::HeavySteelPoleCorner: def_e = 1200.0; def_r = 35.0; break;
    case GlassImpactorKind::Rifle762ApBullet: def_e = 3270.0; def_r = 3.8; break;
    case GlassImpactorKind::FrameRackingTwist: def_e = 65.0; def_r = 12.0; break;
  }
  GlassStrikeRecord rec{};
  rec.u = std::clamp(u, 0.08, 0.92);
  rec.v = std::clamp(v, 0.08, 0.92);
  rec.energy_j = (energy_j > 0.0) ? energy_j : (def_e * std::clamp(cfg_.energy_scale, 0.15, 3.0));
  rec.tip_radius_mm = (tip_radius_mm > 0.0) ? tip_radius_mm : def_r;
  rec.strike_time_s = time_s_;
  strikes_.push_back(rec);

  if (strikes_.size() > 1) {
    const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
    const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
    const double hx = (rec.u - 0.5) * W;
    const double hy = (rec.v - 0.5) * H;
    const double star_r = std::clamp(0.11 + 0.085 * std::log1p(rec.energy_j * 0.25), 0.11, 0.34);
    subdivideShardsAroundStrike(hx, hy, star_r, static_cast<int>(strikes_.size()));
  }
  evaluateImpactPhysics(rec);
}

void GlassFracture3DSolver::applyFrameRacking(double drift_mm) {
  racking_drift_mm_ = std::max(racking_drift_mm_, std::max(0.0, drift_mm));
  if (racking_drift_mm_ >= 9.5) {
    strikeUv(0.14, 0.86, 45.0 + 4.0 * racking_drift_mm_, 12.0);
  }
}

void GlassFracture3DSolver::reset() {
  time_s_ = 0.0;
  racking_drift_mm_ = 0.0;
  primary_hit_done_ = false;
  strikes_.clear();
  spall_.clear();
  summary_ = {};
  resolveMaterialProps();
  buildPolygonalTessellation();
  summary_.impactor_z_m = -0.95;
  summary_.status = "INTACT";
}

GlassFractureSummary GlassFracture3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0002, 0.032);
  time_s_ += dt;

  // Animate incoming 3D impactor until strike time (0.08 s)
  if (!primary_hit_done_) {
    const double u = std::clamp(time_s_ / impact_t_s_, 0.0, 1.0);
    summary_.impactor_z_m = -0.95 * (1.0 - u);
    if (time_s_ >= impact_t_s_) {
      primary_hit_done_ = true;
      summary_.impactor_z_m = 0.02;
      strikeUv(cfg_.impact_u, cfg_.impact_v);
    }
  } else {
    if (summary_.perforated || cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg || cfg_.glass == GlassMaterialKind::AnnealedFloatWindow) {
      summary_.impactor_z_m = std::min(1.65, summary_.impactor_z_m + 3.4 * dt);
    } else {
      summary_.impactor_z_m = std::max(-0.42, summary_.impactor_z_m - 0.72 * dt);
    }
  }

  // Update 6-DOF kinematics of cracked & detached polygonal glass prisms
  const double floor_y = -0.5 * std::clamp(cfg_.height_m, 0.3, 2.5) - 0.38;
  int cracked_cnt = 0, detached_cnt = 0, wedged_cnt = 0;
  double cracked_area = 0.0, total_area = 0.0;
  double max_front = 0.0;
  // Real ESG "curtain hold": glass turns white-opaque mosaic for ~75 ms before collapsing in a cascading waterfall!
  const double curtain_hold_s = (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg) ? 0.075 : 0.0;

  for (auto& sh : shards_) {
    total_area += sh.area_cm2;
    const bool wave_passed = sh.cracked && (time_s_ >= sh.crack_arrival_s);
    if (wave_passed) {
      ++cracked_cnt;
      cracked_area += sh.area_cm2 * (0.42 + 0.58 * sh.hertz_white_01);
      max_front = std::max(max_front, sh.dist_from_hit_m);
      if (sh.frame_wedged) ++wedged_cnt;

      if (sh.detached && (time_s_ >= sh.crack_arrival_s + curtain_hold_s)) {
        sh.vy -= 9.81 * dt;
        sh.px += sh.vx * dt;
        sh.py += sh.vy * dt;
        sh.pz += sh.vz * dt;
        sh.rx += sh.wx * dt;
        sh.ry += sh.wy * dt;
        sh.rz += sh.wz * dt;
        if (sh.py < floor_y) {
          sh.py = floor_y;
          sh.vy = -sh.vy * 0.24;
          sh.vx *= 0.74;
          sh.vz *= 0.74;
          sh.wx *= 0.52; sh.wy *= 0.52; sh.wz *= 0.52;
        }
        ++detached_cnt;
      } else {
        // Stays bonded to stretched PVB membrane or intact frame with local facet tilt!
        const double ramp = std::clamp((time_s_ - sh.crack_arrival_s) / 0.08, 0.0, 1.0);
        sh.pz = sh.cz + sh.bulge_z_m * ramp;
        sh.rx = sh.tilt_x * ramp;
        sh.ry = sh.tilt_y * ramp + crownNormalX(sh.cx);
      }
    } else {
      sh.ry = crownNormalX(sh.cx);
    }
  }

  // Update ballistic glass-powder & micro-splinter spall cloud!
  int active_spall = 0;
  for (auto& pt : spall_) {
    if (!pt.active) continue;
    pt.age_s += dt;
    pt.vy -= 9.81 * dt;
    // Aerodynamic drag on fine glass mist
    const double drag = std::exp(-1.85 * dt);
    pt.vx *= drag;
    pt.vy *= drag;
    pt.vz *= drag;
    pt.x += pt.vx * dt;
    pt.y += pt.vy * dt;
    pt.z += pt.vz * dt;
    if (pt.y < floor_y) {
      pt.y = floor_y;
      pt.vy = -pt.vy * 0.28;
      pt.vx *= 0.65;
      pt.vz *= 0.65;
    }
    if (pt.age_s < 4.5) {
      ++active_spall;
    } else {
      pt.active = false;
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.crack_front_radius_m = max_front;
  summary_.cracked_shards = cracked_cnt;
  summary_.detached_shards = detached_cnt;
  summary_.frame_wedged_daggers = wedged_cnt;
  summary_.active_spall_particles = active_spall;
  summary_.driver_view_obscuration_pct = (total_area > 1e-6) ? std::clamp((cracked_area / total_area) * 100.0, 0.0, 100.0) : 0.0;
  summary_.status = summary_.fracture_initiated ? summary_.fracture_pattern : "INTACT";
  return summary_;
}

FracturedGlassMeshData GlassFracture3DSolver::buildFracturedGlassMesh() const {
  FracturedGlassMeshData out{};
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W, hh = 0.5 * H;
  const double half_t = std::clamp(thick_m_ * 0.5, 0.0028, 0.028);
  const bool has_frit = (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg ||
                         cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7);

  // Reserve upfront to avoid reallocation overhead
  out.positions.reserve(shards_.size() * 48);
  out.normals.reserve(shards_.size() * 48);
  out.colors.reserve(shards_.size() * 48);
  out.indices.reserve(shards_.size() * 30);

  auto pushTri = [&](const std::array<float, 3>& p0, const std::array<float, 3>& p1, const std::array<float, 3>& p2,
                     float r0, float g0, float b0,
                     float r1, float g1, float b1,
                     float r2, float g2, float b2) {
    float nx = 0.0f, ny = 0.0f, nz = 1.0f;
    faceNormal(p0, p1, p2, nx, ny, nz);
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size() / 3);
    const std::array<std::array<float, 3>, 3> pts = {p0, p1, p2};
    const std::array<std::array<float, 3>, 3> cols = {{{r0, g0, b0}, {r1, g1, b1}, {r2, g2, b2}}};
    for (int k = 0; k < 3; ++k) {
      out.positions.push_back(pts[static_cast<std::size_t>(k)][0]);
      out.positions.push_back(pts[static_cast<std::size_t>(k)][1]);
      out.positions.push_back(pts[static_cast<std::size_t>(k)][2]);
      out.normals.push_back(nx);
      out.normals.push_back(ny);
      out.normals.push_back(nz);
      out.colors.push_back(cols[static_cast<std::size_t>(k)][0]);
      out.colors.push_back(cols[static_cast<std::size_t>(k)][1]);
      out.colors.push_back(cols[static_cast<std::size_t>(k)][2]);
    }
    out.indices.push_back(base);
    out.indices.push_back(base + 1);
    out.indices.push_back(base + 2);
  };

  auto fritMaskAt = [&](double wx, double wy) -> float {
    if (!has_frit) return 0.0f;
    const double dx = hw - std::abs(wx);
    const double dy = hh - std::abs(wy);
    const double edge_d = std::min(dx, dy);
    // 32 mm black ceramic automotive windshield silkscreen frit border!
    if (edge_d < 0.032) return 1.0f;
    if (edge_d < 0.052) return static_cast<float>(1.0 - (edge_d - 0.032) / 0.020) * 0.55f;
    return 0.0f;
  };

  for (const auto& sh : shards_) {
    const std::size_t nv = sh.local_poly.size();
    if (nv < 3) continue;
    const bool wave_passed = sh.cracked && (time_s_ >= sh.crack_arrival_s);
    // Optical shader channel G: Hertzian milky-white crushed glass / micro-craze scattering
    float frost = 0.0f;
    if (wave_passed) {
      if (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg) {
        // Tempered ESG turns dazzling milky-sparkling white at the fracture front, clearing slightly as dice tumble!
        const double since = std::max(0.0, time_s_ - sh.crack_arrival_s);
        frost = static_cast<float>(std::clamp(0.28 + 0.42 * std::exp(-since * 3.5) + 0.30 * sh.hertz_white_01, 0.0, 0.92));
      } else if (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens) {
        frost = static_cast<float>(std::clamp(sh.hertz_white_01 * 0.72, 0.0, 0.85));
      } else {
        frost = static_cast<float>(std::clamp(sh.hertz_white_01 * 0.90 + (sh.detached ? 0.14 : 0.04), 0.0, 0.95));
      }
    }

    // Slight shrink on cracked shards (0.988) exposes crisp razor-bright TIR bevel reflections between pieces!
    const double poly_scale = wave_passed ? (sh.detached ? 0.98 : 0.992) : 1.0;

    std::vector<std::array<float, 3>> front_v(nv), back_v(nv);
    std::vector<float> frits(nv, 0.0f);
    for (std::size_t k = 0; k < nv; ++k) {
      const double lx = sh.local_poly[k].x * poly_scale;
      const double ly = sh.local_poly[k].y * poly_scale;
      frits[k] = sh.detached ? 0.0f : fritMaskAt(sh.cx + sh.local_poly[k].x, sh.cy + sh.local_poly[k].y);
      double fx = 0.0, fy = 0.0, fz = 0.0;
      double bx = 0.0, by = 0.0, bz = 0.0;
      rotateEulerXYZ(sh.rx, sh.ry, sh.rz, lx, ly, half_t, fx, fy, fz);
      rotateEulerXYZ(sh.rx, sh.ry, sh.rz, lx, ly, -half_t, bx, by, bz);
      // Add subtle windshield curvature variation across wide unbroken shards
      const double dz_curve = sh.detached ? 0.0 : (crownZ(sh.cx + lx) - sh.cz);
      front_v[k] = {static_cast<float>(sh.px + fx), static_cast<float>(sh.py + fy), static_cast<float>(sh.pz + fz + dz_curve)};
      back_v[k]  = {static_cast<float>(sh.px + bx), static_cast<float>(sh.py + by), static_cast<float>(sh.pz + bz + dz_curve)};
    }

    // Flat-faceted Front & Back glass faces (R=0.0 clean dielectric face, G=frost, B=frit)
    for (std::size_t k = 1; k + 1 < nv; ++k) {
      pushTri(front_v[0], front_v[k], front_v[k + 1],
              0.0f, frost, frits[0],
              0.0f, frost, frits[k],
              0.0f, frost, frits[k + 1]);
      pushTri(back_v[0], back_v[k + 1], back_v[k],
              0.0f, frost, frits[0],
              0.0f, frost, frits[k + 1],
              0.0f, frost, frits[k]);
    }

    // Razor-sharp extruded 3D TIR fracture bevel side walls around every cracked/flying polygon!
    if (wave_passed) {
      const float tir_r = 1.0f;
      const float edge_frost = std::min(1.0f, frost * 0.45f);
      for (std::size_t k = 0; k < nv; ++k) {
        const std::size_t kn = (k + 1) % nv;
        pushTri(front_v[k], back_v[k], front_v[kn],
                tir_r, edge_frost, 0.0f,
                tir_r, edge_frost, 0.0f,
                tir_r, edge_frost, 0.0f);
        pushTri(front_v[kn], back_v[k], back_v[kn],
                tir_r, edge_frost, 0.0f,
                tir_r, edge_frost, 0.0f,
                tir_r, edge_frost, 0.0f);
      }
    }
  }

  // Dual-ply parallax silver-white TIR crack network lines + glowing live fracture wavefront!
  if (summary_.fracture_initiated) {
    const bool keep_lines = (cfg_.glass != GlassMaterialKind::TemperedAutoSideEsg || cfg_.window_tint_film || time_s_ < impact_t_s_ + 0.22);
    if (keep_lines) {
      const double hx0 = (cfg_.impact_u - 0.5) * W;
      const double hy0 = (cfg_.impact_v - 0.5) * H;
      for (const auto& seg : cracks_) {
        if (time_s_ < seg.arrival_s) continue;
        // Skip crack segments inside torn open PVB hole so empty hole looks cleanly punched through!
        const double mx = 0.5 * (seg.x0 + seg.x1);
        const double my = 0.5 * (seg.y0 + seg.y1);
        const double dm0 = std::hypot(mx - hx0, my - hy0);
        if (summary_.pvb_membrane_torn && dm0 < 0.17) continue;

        double dz_bulge = 0.0;
        if (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) {
          for (const auto& st : strikes_) {
            const double shx = (st.u - 0.5) * W, shy = (st.v - 0.5) * H;
            const double dm = std::hypot(mx - shx, my - shy);
            const double ramp = std::clamp((time_s_ - seg.arrival_s) / 0.08, 0.0, 1.0);
            dz_bulge = std::max(dz_bulge, (summary_.max_pvb_bulge_mm * 1e-3) * std::exp(-(dm * dm) / 0.14) * ramp);
          }
        }
        const float z_off = seg.is_inner_ply ? -static_cast<float>(half_t + 0.0014) : static_cast<float>(half_t + 0.0016);
        out.crack_line_pos.push_back(seg.x0);
        out.crack_line_pos.push_back(seg.y0);
        out.crack_line_pos.push_back(seg.z0 + z_off + static_cast<float>(dz_bulge));
        out.crack_line_pos.push_back(seg.x1);
        out.crack_line_pos.push_back(seg.y1);
        out.crack_line_pos.push_back(seg.z1 + z_off + static_cast<float>(dz_bulge));

        // Fresh wavefront tip flashes bright icy-cyan/white for 35 ms as the crack propagates!
        const double dt_since = time_s_ - seg.arrival_s;
        const float flash = (dt_since < 0.045) ? static_cast<float>(1.0 - dt_since / 0.045) : 0.0f;
        const float base_lum = seg.intensity * (seg.is_inner_ply ? 0.72f : 0.96f);
        const float cr = std::min(1.0f, base_lum * (seg.is_concentric ? 0.88f : 0.96f) + 0.25f * flash);
        const float cg = std::min(1.0f, base_lum * 0.96f + 0.22f * flash);
        const float cb = std::min(1.0f, base_lum * 1.02f + 0.28f * flash);
        for (int end = 0; end < 2; ++end) {
          out.crack_line_col.push_back(cr);
          out.crack_line_col.push_back(cg);
          out.crack_line_col.push_back(cb);
        }
      }
    }
  }

  // Stretched / Torn PVB Polymer Interlayer Membrane Mesh (for Laminated Windshield VSG & Tinted ESG!)
  if (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg ||
      (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg && cfg_.window_tint_film)) {
    constexpr int kNx = 24;
    constexpr int kNy = 16;
    const double hx0 = (cfg_.impact_u - 0.5) * W;
    const double hy0 = (cfg_.impact_v - 0.5) * H;
    out.pvb_positions.reserve(static_cast<std::size_t>((kNx + 1) * (kNy + 1) * 3));
    out.pvb_normals.reserve(static_cast<std::size_t>((kNx + 1) * (kNy + 1) * 3));

    auto evalPvbZ = [&](double x, double y) -> double {
      double z = crownZ(x) + 0.0002;
      if (summary_.fracture_initiated && cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) {
        const double d = std::hypot(x - hx0, y - hy0);
        const double ramp = std::clamp((time_s_ - impact_t_s_) / 0.12, 0.0, 1.0);
        z += (summary_.max_pvb_bulge_mm * 1e-3) * std::exp(-(d * d) / 0.14) * ramp;
        // Fold torn lip outward if membrane ripped open!
        if (summary_.pvb_membrane_torn && d < 0.25 && d > 0.15) {
          z += 0.032 * std::sin((0.25 - d) * 31.4);
        }
      }
      return z;
    };

    for (int iy = 0; iy <= kNy; ++iy) {
      const double y = -hh + (static_cast<double>(iy) / static_cast<double>(kNy)) * H;
      for (int ix = 0; ix <= kNx; ++ix) {
        const double x = -hw + (static_cast<double>(ix) / static_cast<double>(kNx)) * W;
        const double z = evalPvbZ(x, y);
        const double dzx = (evalPvbZ(x + 0.01, y) - evalPvbZ(x - 0.01, y)) / 0.02;
        const double dzy = (evalPvbZ(x, y + 0.01) - evalPvbZ(x, y - 0.01)) / 0.02;
        const double inv = 1.0 / std::sqrt(dzx * dzx + dzy * dzy + 1.0);
        out.pvb_positions.push_back(static_cast<float>(x));
        out.pvb_positions.push_back(static_cast<float>(y));
        out.pvb_positions.push_back(static_cast<float>(z));
        out.pvb_normals.push_back(static_cast<float>(-dzx * inv));
        out.pvb_normals.push_back(static_cast<float>(-dzy * inv));
        out.pvb_normals.push_back(static_cast<float>(inv));
      }
    }
    for (int iy = 0; iy < kNy; ++iy) {
      for (int ix = 0; ix < kNx; ++ix) {
        const double cx = -hw + ((static_cast<double>(ix) + 0.5) / static_cast<double>(kNx)) * W;
        const double cy = -hh + ((static_cast<double>(iy) + 0.5) / static_cast<double>(kNy)) * H;
        // Punch jagged tear opening in PVB membrane when energy exceeds PVB tear toughness!
        if (summary_.pvb_membrane_torn) {
          const double d = std::hypot(cx - hx0, cy - hy0);
          const double ragged_r = 0.155 + 0.035 * std::sin(std::atan2(cy - hy0, cx - hx0) * 5.0);
          if (d < ragged_r) continue;
        }
        const std::uint32_t i0 = static_cast<std::uint32_t>(iy * (kNx + 1) + ix);
        const std::uint32_t i1 = i0 + 1;
        const std::uint32_t i2 = i0 + static_cast<std::uint32_t>(kNx + 1);
        const std::uint32_t i3 = i2 + 1;
        out.pvb_indices.push_back(i0); out.pvb_indices.push_back(i1); out.pvb_indices.push_back(i2);
        out.pvb_indices.push_back(i1); out.pvb_indices.push_back(i3); out.pvb_indices.push_back(i2);
      }
    }
  }

  // Sparkling ballistic glass micro-splinter & powder spall cloud
  out.spall_positions.reserve(spall_.size() * 3);
  out.spall_colors.reserve(spall_.size() * 3);
  for (const auto& pt : spall_) {
    if (!pt.active) continue;
    out.spall_positions.push_back(static_cast<float>(pt.x));
    out.spall_positions.push_back(static_cast<float>(pt.y));
    out.spall_positions.push_back(static_cast<float>(pt.z));
    // Shimmering aqua-white glass powder glint
    const float gl = pt.sparkle;
    out.spall_colors.push_back(0.82f * gl);
    out.spall_colors.push_back(0.95f * gl);
    out.spall_colors.push_back(1.00f * gl);
  }
  return out;
}

std::string GlassFracture3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"t\":" << summary_.sim_time_s
    << ",\"glass\":\"" << summary_.glass_name << "\""
    << ",\"pattern\":\"" << summary_.fracture_pattern << "\""
    << ",\"v_crack_ms\":" << summary_.crack_wave_speed_m_s
    << ",\"front_m\":" << summary_.crack_front_radius_m
    << ",\"energy_j\":" << summary_.impact_energy_j
    << ",\"hertz_mpa\":" << summary_.hertz_peak_stress_mpa
    << ",\"prestress_mpa\":" << summary_.surface_prestress_mpa
    << ",\"stored_j\":" << summary_.stored_strain_energy_j
    << ",\"pvb_bulge_mm\":" << summary_.max_pvb_bulge_mm
    << ",\"obscuration_pct\":" << summary_.driver_view_obscuration_pct
    << ",\"crack_len_m\":" << summary_.total_crack_length_m
    << ",\"mean_area_cm2\":" << summary_.mean_shard_area_cm2
    << ",\"en12150_dice\":" << summary_.en12150_dice_per_50mm_sq
    << ",\"shards_total\":" << summary_.total_shards
    << ",\"shards_cracked\":" << summary_.cracked_shards
    << ",\"shards_detached\":" << summary_.detached_shards
    << ",\"wedged_daggers\":" << summary_.frame_wedged_daggers
    << ",\"spall_particles\":" << summary_.active_spall_particles
    << ",\"strikes\":" << summary_.strike_count
    << ",\"pvb_torn\":" << (summary_.pvb_membrane_torn ? "true" : "false")
    << ",\"perforated\":" << (summary_.perforated ? "true" : "false")
    << ",\"spall\":" << summary_.behind_glass_spall_count
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
