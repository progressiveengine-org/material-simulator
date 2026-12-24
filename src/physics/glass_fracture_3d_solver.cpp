// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/glass_fracture_3d_solver.h"

#include <algorithm>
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
  // Rz * Ry * Rx
  const double y1 = y * cx - z * sx;
  const double z1 = y * sx + z * cx;
  const double x2 = x * cy + z1 * sy;
  const double z2 = -x * sy + z1 * cy;
  ox = x2 * cz - y1 * sz;
  oy = x2 * sz + y1 * cz;
  oz = z2;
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
  // Achenbach accurate Rayleigh approximation: c_R / c_s = (0.862 + 1.14 * nu) / (1 + nu)
  return cs * ((0.862 + 1.14 * nu) / (1.0 + nu));
}

double GlassFracture3DSolver::analyticalYoffeBranchSpeedMs(double E_gpa, double nu, double rho_kg_m3) noexcept {
  // Experimental soda-lime glass terminal crack branching velocity (~0.48 * c_R ≈ 1,500 m/s, Kerkhof / Yoffe 1951)
  return 0.48 * analyticalRayleighSpeedMs(E_gpa, nu, rho_kg_m3);
}

double GlassFracture3DSolver::analyticalHertzContactMpa(double force_n, double tip_radius_mm, double E_glass_gpa, double nu_glass,
                                                       double E_imp_gpa, double nu_imp) noexcept {
  const double R = std::max(0.05e-3, tip_radius_mm * 1e-3);
  const double F = std::max(0.1, force_n);
  const double inv_es = (1.0 - nu_glass * nu_glass) / (E_glass_gpa * 1e9) + (1.0 - nu_imp * nu_imp) / (E_imp_gpa * 1e9);
  const double E_star = 1.0 / std::max(1e-13, inv_es);
  // Hertz sphere-on-flat maximum contact pressure p_0 = (6 * F * E*^2 / (pi^3 * R^2))^(1/3)
  const double p0_pa = std::cbrt((6.0 * F * E_star * E_star) / (kPiG * kPiG * kPiG * R * R));
  return p0_pa * 1e-6;
}

double GlassFracture3DSolver::analyticalTemperedStrainEnergyDensityJm3(double sigma_core_mpa, double E_gpa, double nu) noexcept {
  // Equi-biaxial tensile core elastic energy density: U/V = ((1 - nu) / E) * sigma_core^2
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

void GlassFracture3DSolver::buildVoronoiMosaic(double hit_x, double hit_y, int target_cells) {
  shards_.clear();
  cracks_.clear();
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W;
  const double hh = 0.5 * H;

  const int cols = std::max(6, static_cast<int>(std::round(std::sqrt(static_cast<double>(target_cells) * (W / H)))));
  const int rows = std::max(5, static_cast<int>(std::round(static_cast<double>(target_cells) / static_cast<double>(cols))));
  const double dx = W / static_cast<double>(cols);
  const double dy = H / static_cast<double>(rows);

  struct Seed { double x, y; };
  std::vector<Seed> seeds;
  seeds.reserve(static_cast<std::size_t>(cols * rows));
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      const double jx = (hashDet(c, r, 17) - 0.5) * 0.72 * dx;
      const double jy = (hashDet(c, r, 53) - 0.5) * 0.72 * dy;
      seeds.push_back({-hw + (static_cast<double>(c) + 0.5) * dx + jx,
                       -hh + (static_cast<double>(r) + 0.5) * dy + jy});
    }
  }

  // Exact Sutherland-Hodgman Voronoi cell construction clipped to pane rectangle [-hw, +hw] x [-hh, +hh]
  const std::vector<GlassPoly2D> rect = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
  const double neighbor_r2 = 4.5 * (dx * dx + dy * dy);
  int sid = 1;
  for (std::size_t i = 0; i < seeds.size(); ++i) {
    auto cell = rect;
    const auto& s0 = seeds[i];
    for (std::size_t j = 0; j < seeds.size(); ++j) {
      if (i == j) continue;
      const double vx = seeds[j].x - s0.x;
      const double vy = seeds[j].y - s0.y;
      const double d2 = vx * vx + vy * vy;
      if (d2 > neighbor_r2 || d2 < 1e-10) continue;
      const double mx = 0.5 * (s0.x + seeds[j].x);
      const double my = 0.5 * (s0.y + seeds[j].y);
      cell = clipPolygonHalfPlane(cell, mx, my, vx, vy);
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
    sh.crack_arrival_s = sh.dist_from_hit_m / std::max(100.0, summary_.crack_wave_speed_m_s);
    sh.local_poly.reserve(cell.size());
    for (const auto& pt : cell) sh.local_poly.push_back({pt.x - cen.x, pt.y - cen.y});

    // Record half of polygon edges as crisp TIR fracture crack lines
    for (std::size_t e = 0; e < cell.size(); ++e) {
      const auto& p0 = cell[e];
      const auto& p1 = cell[(e + 1) % cell.size()];
      if (p0.x < p1.x || (std::abs(p0.x - p1.x) < 1e-6 && p0.y < p1.y)) {
        const double dm = std::hypot(0.5 * (p0.x + p1.x) - hit_x, 0.5 * (p0.y + p1.y) - hit_y);
        cracks_.push_back({static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(crownZ(p0.x) + 0.002),
                           static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(crownZ(p1.x) + 0.002),
                           dm / std::max(100.0, summary_.crack_wave_speed_m_s), false});
      }
    }
    shards_.push_back(std::move(sh));
  }
}

void GlassFracture3DSolver::buildSpiderwebPolygons(double hit_x, double hit_y, int n_spokes, int n_rings, bool jagged_float) {
  shards_.clear();
  cracks_.clear();
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hw = 0.5 * W;
  const double hh = 0.5 * H;
  const double max_r = std::hypot(W, H) * 1.05;

  // Non-uniform spoke angles & logarithmic concentric ring radii (dense pulverized center -> wide outer sectors!)
  std::vector<double> angs(static_cast<std::size_t>(n_spokes));
  for (int s = 0; s < n_spokes; ++s) {
    const double jitter = (hashDet(s, 11, 91) - 0.5) * (0.42 * 2.0 * kPiG / static_cast<double>(n_spokes));
    angs[static_cast<std::size_t>(s)] = (2.0 * kPiG * static_cast<double>(s)) / static_cast<double>(n_spokes) + jitter;
  }
  std::sort(angs.begin(), angs.end());

  std::vector<double> radii(static_cast<std::size_t>(n_rings + 1), 0.0);
  for (int r = 1; r <= n_rings; ++r) {
    const double u = static_cast<double>(r) / static_cast<double>(n_rings);
    radii[static_cast<std::size_t>(r)] = (r == n_rings) ? max_r : (0.045 + (max_r * 0.72) * std::pow(u, jagged_float ? 1.85 : 1.55));
  }

  int sid = 1;
  for (int r = 0; r < n_rings; ++r) {
    const double r0 = radii[static_cast<std::size_t>(r)];
    const double r1 = radii[static_cast<std::size_t>(r + 1)];
    for (int s = 0; s < n_spokes; ++s) {
      const double a0 = angs[static_cast<std::size_t>(s)];
      const double a1 = angs[static_cast<std::size_t>((s + 1) % n_spokes)] + ((s + 1 == n_spokes) ? 2.0 * kPiG : 0.0);
      // Slight per-ring angular wiggle makes spiderweb look genuinely organic rather than sterile CAD polar grid!
      const double j0 = (r > 0 ? (hashDet(s, r, 31) - 0.5) * 0.06 : 0.0);
      const double j1 = (r + 1 < n_rings ? (hashDet(s, r + 1, 31) - 0.5) * 0.06 : 0.0);
      const double j0n = (r > 0 ? (hashDet((s + 1) % n_spokes, r, 31) - 0.5) * 0.06 : 0.0);
      const double j1n = (r + 1 < n_rings ? (hashDet((s + 1) % n_spokes, r + 1, 31) - 0.5) * 0.06 : 0.0);

      std::vector<GlassPoly2D> poly;
      if (r == 0) {
        poly.push_back({hit_x, hit_y});
        poly.push_back({hit_x + r1 * std::cos(a0 + j1), hit_y + r1 * std::sin(a0 + j1)});
        poly.push_back({hit_x + r1 * std::cos(a1 + j1n), hit_y + r1 * std::sin(a1 + j1n)});
      } else {
        poly.push_back({hit_x + r0 * std::cos(a0 + j0), hit_y + r0 * std::sin(a0 + j0)});
        poly.push_back({hit_x + r1 * std::cos(a0 + j1), hit_y + r1 * std::sin(a0 + j1)});
        poly.push_back({hit_x + r1 * std::cos(a1 + j1n), hit_y + r1 * std::sin(a1 + j1n)});
        poly.push_back({hit_x + r0 * std::cos(a1 + j0n), hit_y + r0 * std::sin(a1 + j0n)});
      }

      poly = clipToPaneRect(std::move(poly), hw, hh);
      if (poly.size() < 3) continue;
      const double area_m2 = polygonArea(poly);
      if (area_m2 < 1e-6) continue;
      const auto cen = polygonCentroid(poly);

      GlassShard3D sh{};
      sh.id = sid++;
      sh.cx = cen.x; sh.cy = cen.y; sh.cz = crownZ(cen.x);
      sh.px = sh.cx; sh.py = sh.cy; sh.pz = sh.cz;
      sh.area_cm2 = area_m2 * 1e4;
      sh.dist_from_hit_m = std::hypot(sh.cx - hit_x, sh.cy - hit_y);
      sh.crack_arrival_s = sh.dist_from_hit_m / std::max(100.0, summary_.crack_wave_speed_m_s);
      // Annealed float outer border daggers remain dangerously wedged inside the window frame!
      const bool near_border = (std::abs(sh.cx) > hw * 0.72 || std::abs(sh.cy) > hh * 0.72);
      sh.frame_wedged = jagged_float && near_border && (r >= n_rings - 2);
      sh.local_poly.reserve(poly.size());
      for (const auto& pt : poly) sh.local_poly.push_back({pt.x - cen.x, pt.y - cen.y});

      // Emit radial spoke + concentric ring crack segments
      for (std::size_t e = 0; e < poly.size(); ++e) {
        const auto& p0 = poly[e];
        const auto& p1 = poly[(e + 1) % poly.size()];
        // Skip outer glass frame boundary edges
        const bool on_edge = (std::abs(p0.x - hw) < 1e-4 && std::abs(p1.x - hw) < 1e-4) ||
                             (std::abs(p0.x + hw) < 1e-4 && std::abs(p1.x + hw) < 1e-4) ||
                             (std::abs(p0.y - hh) < 1e-4 && std::abs(p1.y - hh) < 1e-4) ||
                             (std::abs(p0.y + hh) < 1e-4 && std::abs(p1.y + hh) < 1e-4);
        if (on_edge) continue;
        const double dm = std::hypot(0.5 * (p0.x + p1.x) - hit_x, 0.5 * (p0.y + p1.y) - hit_y);
        const bool conc = (std::abs(std::hypot(p0.x - hit_x, p0.y - hit_y) - std::hypot(p1.x - hit_x, p1.y - hit_y)) < 0.03);
        cracks_.push_back({static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(crownZ(p0.x) + 0.002),
                           static_cast<float>(p1.x), static_cast<float>(p1.y), static_cast<float>(crownZ(p1.x) + 0.002),
                           dm / std::max(100.0, summary_.crack_wave_speed_m_s), conc});
      }
      shards_.push_back(std::move(sh));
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
      buildVoronoiMosaic(hx, hy, 144);
      break;
    case GlassMaterialKind::ChemicallyTemperedGorilla:
      buildVoronoiMosaic(hx, hy, 168);
      break;
    case GlassMaterialKind::AnnealedFloatWindow:
      // Huge sharp triangular / dagger radial shards (only 12 spokes x 2 rings = 24 big daggers!)
      buildSpiderwebPolygons(hx, hy, 12, 2, true);
      break;
    case GlassMaterialKind::PolycarbonateHeadlightLens:
      buildSpiderwebPolygons(hx, hy, 6, 2, true);
      break;
    case GlassMaterialKind::ArmoredBulletproofBr7:
      buildSpiderwebPolygons(hx, hy, 22, 6, false);
      break;
    case GlassMaterialKind::LaminatedWindshieldVsg:
    default:
      buildSpiderwebPolygons(hx, hy, 18, 6, false);
      break;
  }

  summary_.total_shards = static_cast<int>(shards_.size());
  double sum_a = 0.0;
  for (const auto& sh : shards_) sum_a += sh.area_cm2;
  summary_.mean_shard_area_cm2 = shards_.empty() ? 0.0 : (sum_a / static_cast<double>(shards_.size()));
}

void GlassFracture3DSolver::evaluateImpactPhysics(const GlassStrikeRecord& st) {
  const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
  const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
  const double hx = (std::clamp(st.u, 0.08, 0.92) - 0.5) * W;
  const double hy = (std::clamp(st.v, 0.08, 0.92) - 0.5) * H;

  // Compute Hertzian peak contact stress using impactor stiffness & tip radius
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

  // Radial tensile stress at Hertz ring: sigma_r = ((1 - 2*nu) / 3) * p0
  const double sigma_ring_mpa = ((1.0 - 2.0 * nu_) / 3.0) * p0_mpa;
  const double thresh_mpa = analyticalGriffithStressMpa(k_ic_, 45.0, 1.12) + std::abs(surf_comp_mpa_) * 0.92;
  const bool sharp_skin_pierce = (st.tip_radius_mm <= 0.6 && p0_mpa > std::abs(surf_comp_mpa_) * 4.5);
  const bool rack_trigger = (cfg_.impactor == GlassImpactorKind::FrameRackingTwist && (racking_drift_mm_ >= 9.5 || cfg_.energy_scale >= 0.75));
  const bool energy_trigger = (st.energy_j > (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens ? 140.0 : 4.5));

  if (sigma_ring_mpa > thresh_mpa * 0.55 || sharp_skin_pierce || rack_trigger || energy_trigger) {
    summary_.fracture_initiated = true;
  }
  if (!summary_.fracture_initiated) return;

  // Determine fracture reach radius & post-fracture behavior strictly by real glass physics!
  double crack_reach_m = 0.25;
  bool self_sustaining_cascade = false;

  switch (cfg_.glass) {
    case GlassMaterialKind::TemperedAutoSideEsg:
      // Thermal core tension drives self-sustaining supersonic branching across 100% of pane!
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
      summary_.en12150_dice_per_50mm_sq = 4;  // Dangerous huge razor daggers!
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
      // Stone chip (0.65-12 J): small localized bullseye star; Headform/Pole (200-1200 J): full-pane concentric spiderweb!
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

  // Propagate fracture properties across all polygonal shards!
  const double v_scale = std::clamp(std::sqrt(st.energy_j / 25.0), 0.35, 3.8);
  for (auto& sh : shards_) {
    const double d = std::hypot(sh.cx - hx, sh.cy - hy);
    if (d <= crack_reach_m || self_sustaining_cascade) {
      sh.cracked = true;
      sh.dist_from_hit_m = std::min(sh.dist_from_hit_m, d);
      sh.crack_arrival_s = std::min(sh.crack_arrival_s, st.strike_time_s + d / std::max(100.0, summary_.crack_wave_speed_m_s));
      // Dense pulverized white Hertzian impact cone right around the impact point
      const double cone_r = std::clamp(0.045 + 0.015 * std::log1p(st.energy_j), 0.045, 0.16);
      sh.hertz_white_01 = std::max(sh.hertz_white_01, std::exp(-(d * d) / (cone_r * cone_r)));

      if (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg) {
        // Shards stay glued to the stretched PVB membrane bulging along +Z!
        const double bulge_r = std::max(0.18, 0.55 * crack_reach_m);
        const double b_m = (summary_.max_pvb_bulge_mm * 1e-3) * std::exp(-(d * d) / (bulge_r * bulge_r));
        sh.bulge_z_m = std::max(sh.bulge_z_m, b_m);
        if (summary_.pvb_membrane_torn && d < 0.24) {
          sh.detached = true;
          sh.vz = 3.8 * v_scale;
          sh.vx = (sh.cx - hx) * 4.5;
          sh.vy = (sh.cy - hy) * 4.5 + 1.2;
          sh.wx = 6.0; sh.wy = 5.5; sh.wz = 4.0;
        }
      } else if (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg ||
                 (cfg_.glass == GlassMaterialKind::ChemicallyTemperedGorilla && self_sustaining_cascade)) {
        if (!cfg_.window_tint_film) {
          sh.detached = true;
          const double out_v = (1.6 + 2.8 * std::exp(-d * 3.5)) * std::min(2.2, v_scale + 0.45);
          sh.vx = (sh.cx - hx) * 2.4 + (hashDet(sh.id, 3, 7) - 0.5) * 1.4;
          sh.vy = (sh.cy - hy) * 2.0 + 0.8 + hashDet(sh.id, 5, 13) * 1.1;
          sh.vz = out_v;
          sh.wx = (hashDet(sh.id, 7, 19) - 0.5) * 16.0;
          sh.wy = (hashDet(sh.id, 9, 23) - 0.5) * 16.0;
          sh.wz = (hashDet(sh.id, 11, 29) - 0.5) * 14.0;
        }
      } else if (cfg_.glass == GlassMaterialKind::AnnealedFloatWindow) {
        if (!sh.frame_wedged && d < crack_reach_m * 0.82) {
          sh.detached = true;
          sh.vx = (sh.cx - hx) * 3.8;
          sh.vy = (sh.cy - hy) * 3.0 + 0.6;
          sh.vz = (2.8 + 2.5 * std::exp(-d * 4.0)) * std::min(2.5, v_scale);
          sh.wx = 4.5; sh.wy = 5.2; sh.wz = -3.8;
        }
      } else if (cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7 && summary_.perforated && d < 0.16) {
        sh.detached = true;
        sh.vz = 14.0;
        sh.vx = (sh.cx - hx) * 18.0;
        sh.vy = (sh.cy - hy) * 18.0;
        sh.wx = 12.0; sh.wy = 10.0;
      } else if (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens && st.energy_j > pvb_tear_j_ * 0.45 && d < 0.25) {
        sh.detached = true;
        sh.vz = 3.2 * v_scale;
        sh.vx = (sh.cx - hx) * 3.5;
        sh.vy = (sh.cy - hy) * 2.5 + 1.0;
        sh.wx = 4.0; sh.wy = 3.5;
      }
    }
  }

  // Compute total crack length and DriveSim `driver_view_obscuration_pct` (>60% = `noView`!)
  double crack_len = 0.0;
  for (const auto& seg : cracks_) {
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

  // Add secondary radiating crack star if clicking a second/third location on an already-built pane!
  if (strikes_.size() > 1) {
    const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
    const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
    const double hx = (rec.u - 0.5) * W;
    const double hy = (rec.v - 0.5) * H;
    const double star_r = std::clamp(0.08 + 0.09 * std::log1p(rec.energy_j * 0.2), 0.08, 0.35);
    for (int k = 0; k < 12; ++k) {
      const double a = (2.0 * kPiG * static_cast<double>(k)) / 12.0 + hashDet(k, static_cast<int>(strikes_.size()), 77) * 0.25;
      const double x1 = std::clamp(hx + star_r * std::cos(a), -0.5 * W, 0.5 * W);
      const double y1 = std::clamp(hy + star_r * std::sin(a), -0.5 * H, 0.5 * H);
      cracks_.push_back({static_cast<float>(hx), static_cast<float>(hy), static_cast<float>(crownZ(hx) + 0.003),
                         static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(crownZ(x1) + 0.003),
                         time_s_, false});
    }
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
  summary_ = {};
  resolveMaterialProps();
  buildPolygonalTessellation();
  summary_.impactor_z_m = -0.85;
  summary_.status = "INTACT";
}

GlassFractureSummary GlassFracture3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.0002, 0.032);
  time_s_ += dt;

  // Animate incoming 3D impactor until strike time (0.08 s)
  if (!primary_hit_done_) {
    const double u = std::clamp(time_s_ / impact_t_s_, 0.0, 1.0);
    summary_.impactor_z_m = -0.85 * (1.0 - u);
    if (time_s_ >= impact_t_s_) {
      primary_hit_done_ = true;
      summary_.impactor_z_m = 0.02;
      strikeUv(cfg_.impact_u, cfg_.impact_v);
    }
  } else {
    if (summary_.perforated || cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg || cfg_.glass == GlassMaterialKind::AnnealedFloatWindow) {
      summary_.impactor_z_m = std::min(1.6, summary_.impactor_z_m + 3.2 * dt);
    } else {
      // Arrested by laminated PVB / BR7 armored glass -> rebounds slightly
      summary_.impactor_z_m = std::max(-0.35, summary_.impactor_z_m - 0.65 * dt);
    }
  }

  // Update 6-DOF kinematics of cracked & detached polygonal glass prisms
  const double floor_y = -0.5 * std::clamp(cfg_.height_m, 0.3, 2.5) - 0.35;
  int cracked_cnt = 0, detached_cnt = 0, wedged_cnt = 0;
  double cracked_area = 0.0, total_area = 0.0;
  double max_front = 0.0;
  const double curtain_hold_s = (cfg_.glass == GlassMaterialKind::TemperedAutoSideEsg) ? 0.045 : 0.0;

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
          sh.vy = -sh.vy * 0.22;
          sh.vx *= 0.72;
          sh.vz *= 0.72;
          sh.wx *= 0.55; sh.wy *= 0.55; sh.wz *= 0.55;
        }
        ++detached_cnt;
      } else {
        // Stays bonded to stretched PVB membrane or intact frame!
        const double ramp = std::clamp((time_s_ - sh.crack_arrival_s) / 0.08, 0.0, 1.0);
        sh.pz = sh.cz + sh.bulge_z_m * ramp;
      }
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.crack_front_radius_m = max_front;
  summary_.cracked_shards = cracked_cnt;
  summary_.detached_shards = detached_cnt;
  summary_.frame_wedged_daggers = wedged_cnt;
  summary_.driver_view_obscuration_pct = (total_area > 1e-6) ? std::clamp((cracked_area / total_area) * 100.0, 0.0, 100.0) : 0.0;
  summary_.status = summary_.fracture_initiated ? summary_.fracture_pattern : "INTACT";
  return summary_;
}

FracturedGlassMeshData GlassFracture3DSolver::buildFracturedGlassMesh() const {
  FracturedGlassMeshData out{};
  const double half_t = std::clamp(thick_m_ * 0.5, 0.0025, 0.028);

  // Base optical glass tint per material type (glossy aqua automotive glass vs thick greenish BR7 vs amber/clear PC)
  float fr = 0.52f, fg = 0.78f, fb = 0.88f;
  if (cfg_.glass == GlassMaterialKind::ArmoredBulletproofBr7) { fr = 0.36f; fg = 0.68f; fb = 0.62f; }
  else if (cfg_.glass == GlassMaterialKind::PolycarbonateHeadlightLens) { fr = 0.85f; fg = 0.90f; fb = 0.96f; }
  else if (cfg_.glass == GlassMaterialKind::ChemicallyTemperedGorilla) { fr = 0.45f; fg = 0.64f; fb = 0.92f; }

  for (const auto& sh : shards_) {
    const std::size_t nv = sh.local_poly.size();
    if (nv < 3) continue;
    const bool wave_passed = sh.cracked && (time_s_ >= sh.crack_arrival_s);
    const double wh = wave_passed ? std::clamp(sh.hertz_white_01 * 0.85 + (sh.detached ? 0.25 : 0.12), 0.0, 0.95) : 0.0;

    // Face color: smooth glossy blue-green intact -> milky opaque white at Hertzian pulverized center!
    const float face_r = static_cast<float>(fr + (0.96f - fr) * wh);
    const float face_g = static_cast<float>(fg + (0.98f - fg) * wh);
    const float face_b = static_cast<float>(fb + (1.00f - fb) * wh);
    // Edge color: bright Total Internal Reflection (TIR) silver-white glint along fractured bevels!
    const float edge_r = wave_passed ? 0.95f : face_r * 0.85f;
    const float edge_g = wave_passed ? 0.98f : face_g * 0.88f;
    const float edge_b = wave_passed ? 1.00f : face_b * 0.92f;

    const std::uint32_t base_front = static_cast<std::uint32_t>(out.positions.size() / 3);
    // Push front (+half_t) & back (-half_t) polygon rings transformed by shard's 6-DOF pose!
    for (int side = 0; side < 2; ++side) {
      const double lz = (side == 0) ? half_t : -half_t;
      for (std::size_t k = 0; k < nv; ++k) {
        double wx = 0.0, wy = 0.0, wz = 0.0;
        rotateEulerXYZ(sh.rx, sh.ry, sh.rz, sh.local_poly[k].x, sh.local_poly[k].y, lz, wx, wy, wz);
        out.positions.push_back(static_cast<float>(sh.px + wx));
        out.positions.push_back(static_cast<float>(sh.py + wy));
        out.positions.push_back(static_cast<float>(sh.pz + wz));
        out.colors.push_back(face_r);
        out.colors.push_back(face_g);
        out.colors.push_back(face_b);
      }
    }
    const std::uint32_t base_back = base_front + static_cast<std::uint32_t>(nv);
    // Fan-triangulate convex front and back faces
    for (std::size_t k = 1; k + 1 < nv; ++k) {
      const std::uint32_t k0 = static_cast<std::uint32_t>(k);
      const std::uint32_t k1 = static_cast<std::uint32_t>(k + 1);
      out.indices.push_back(base_front); out.indices.push_back(base_front + k0); out.indices.push_back(base_front + k1);
      out.indices.push_back(base_back); out.indices.push_back(base_back + k1); out.indices.push_back(base_back + k0);
    }

    // Bright TIR vertical fracture wall ribbon around the prism perimeter (makes cracked glass sparkle!)
    if (wave_passed) {
      const std::uint32_t eb = static_cast<std::uint32_t>(out.positions.size() / 3);
      for (std::size_t k = 0; k < nv; ++k) {
        const std::uint32_t i_f = (base_front + static_cast<std::uint32_t>(k)) * 3;
        const std::uint32_t i_b = (base_back + static_cast<std::uint32_t>(k)) * 3;
        out.positions.push_back(out.positions[i_f]); out.positions.push_back(out.positions[i_f + 1]); out.positions.push_back(out.positions[i_f + 2]);
        out.colors.push_back(edge_r); out.colors.push_back(edge_g); out.colors.push_back(edge_b);
        out.positions.push_back(out.positions[i_b]); out.positions.push_back(out.positions[i_b + 1]); out.positions.push_back(out.positions[i_b + 2]);
        out.colors.push_back(edge_r); out.colors.push_back(edge_g); out.colors.push_back(edge_b);
      }
      for (std::size_t k = 0; k < nv; ++k) {
        const std::uint32_t kn = static_cast<std::uint32_t>((k + 1) % nv);
        const std::uint32_t f0 = eb + static_cast<std::uint32_t>(k * 2);
        const std::uint32_t b0 = f0 + 1;
        const std::uint32_t f1 = eb + kn * 2;
        const std::uint32_t b1 = f1 + 1;
        out.indices.push_back(f0); out.indices.push_back(b0); out.indices.push_back(f1);
        out.indices.push_back(f1); out.indices.push_back(b0); out.indices.push_back(b1);
      }
    }
  }

  // Luminous silver-white TIR spiderweb / Voronoi crack network lines (active wherever wave has arrived!)
  if (summary_.fracture_initiated) {
    const bool keep_lines = (cfg_.glass != GlassMaterialKind::TemperedAutoSideEsg || cfg_.window_tint_film || time_s_ < impact_t_s_ + 0.08);
    if (keep_lines) {
      for (const auto& seg : cracks_) {
        if (time_s_ < seg.arrival_s) continue;
        // Apply PVB bulge offset so spiderweb crack lines ride cleanly on the bulging windshield!
        const double mx = 0.5 * (seg.x0 + seg.x1);
        const double my = 0.5 * (seg.y0 + seg.y1);
        const double W = std::clamp(cfg_.width_m, 0.4, 3.0);
        const double H = std::clamp(cfg_.height_m, 0.3, 2.5);
        const double hx = (cfg_.impact_u - 0.5) * W;
        const double hy = (cfg_.impact_v - 0.5) * H;
        const double dm = std::hypot(mx - hx, my - hy);
        const double dz_bulge = (cfg_.glass == GlassMaterialKind::LaminatedWindshieldVsg)
                                    ? ((summary_.max_pvb_bulge_mm * 1e-3) * std::exp(-(dm * dm) / 0.14))
                                    : 0.0;
        out.crack_line_pos.push_back(seg.x0); out.crack_line_pos.push_back(seg.y0); out.crack_line_pos.push_back(seg.z0 + static_cast<float>(dz_bulge));
        out.crack_line_pos.push_back(seg.x1); out.crack_line_pos.push_back(seg.y1); out.crack_line_pos.push_back(seg.z1 + static_cast<float>(dz_bulge));
        const float br = seg.is_concentric ? 0.90f : 0.98f;
        const float bg = seg.is_concentric ? 0.95f : 0.99f;
        const float bb = 1.00f;
        for (int end = 0; end < 2; ++end) {
          out.crack_line_col.push_back(br); out.crack_line_col.push_back(bg); out.crack_line_col.push_back(bb);
        }
      }
    }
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
    << ",\"strikes\":" << summary_.strike_count
    << ",\"pvb_torn\":" << (summary_.pvb_membrane_torn ? "true" : "false")
    << ",\"perforated\":" << (summary_.perforated ? "true" : "false")
    << ",\"spall\":" << summary_.behind_glass_spall_count
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
