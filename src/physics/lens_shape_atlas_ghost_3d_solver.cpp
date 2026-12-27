#include "physics/lens_shape_atlas_ghost_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;

inline double clampD(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
inline double dot2(double ax, double ay, double bx, double by) { return ax * bx + ay * by; }

// Cauchy-style two-term dispersion gives a real Abbe-consistent index spread over the
// visible band without needing a full Sellmeier fit per plastic.
double cauchyIndex(double n_d, double abbe, double lambda_um, double lambda_d_um) {
  if (abbe <= 0.0) return n_d;
  // dn/d(1/lambda^2) implied by the Abbe number definition.
  const double lamF = 0.4861, lamC = 0.6563;
  const double invF = 1.0 / (lamF * lamF), invC = 1.0 / (lamC * lamC);
  const double b = ((n_d - 1.0) / abbe) / (invF - invC);
  const double a = n_d - b / (lambda_d_um * lambda_d_um);
  return a + b / (lambda_um * lambda_um);
}
}  // namespace

LensShapeScenario parseLensShapeScenario(std::string_view name) noexcept {
  if (name == "planoconvex_curved_first" || name == "plano_convex" || name == "best_form") return LensShapeScenario::PlanoconvexCurvedFirst;
  if (name == "planoconvex_flat_first" || name == "plano_flat") return LensShapeScenario::PlanoconvexFlatFirst;
  if (name == "positive_meniscus" || name == "meniscus") return LensShapeScenario::PositiveMeniscus;
  if (name == "ball_lens" || name == "ball" || name == "sphere") return LensShapeScenario::BallLensSphere;
  if (name == "best_form_asphere" || name == "asphere" || name == "conic") return LensShapeScenario::BestFormAsphere;
  if (name == "biconcave" || name == "biconcave_symmetric" || name == "concave") return LensShapeScenario::BiconcaveSymmetric;
  if (name == "planoconcave_flat_first" || name == "planoconcave") return LensShapeScenario::PlanoconcaveFlatFirst;
  if (name == "negative_meniscus" || name == "neg_meniscus") return LensShapeScenario::NegativeMeniscus;
  return LensShapeScenario::BiconvexSymmetric;
}

LensGlassKind parseLensGlassKind(std::string_view name) noexcept {
  if (name == "flint_okp4" || name == "okp4" || name == "flint") return LensGlassKind::FlintOKP4;
  if (name == "sapphire" || name == "al2o3") return LensGlassKind::Sapphire;
  if (name == "nbk7" || name == "bk7" || name == "glass") return LensGlassKind::NBK7;
  return LensGlassKind::CrownCOP;
}

std::string lensShapeScenarioName(LensShapeScenario s) {
  switch (s) {
    case LensShapeScenario::PlanoconvexCurvedFirst: return "planoconvex_curved_first";
    case LensShapeScenario::PlanoconvexFlatFirst: return "planoconvex_flat_first";
    case LensShapeScenario::PositiveMeniscus: return "positive_meniscus";
    case LensShapeScenario::BallLensSphere: return "ball_lens_sphere";
    case LensShapeScenario::BestFormAsphere: return "best_form_asphere";
    case LensShapeScenario::BiconcaveSymmetric: return "biconcave_symmetric";
    case LensShapeScenario::PlanoconcaveFlatFirst: return "planoconcave_flat_first";
    case LensShapeScenario::NegativeMeniscus: return "negative_meniscus";
    case LensShapeScenario::BiconvexSymmetric:
    default: return "biconvex_symmetric";
  }
}

double evalLensGlassAbbe(LensGlassKind kind) noexcept {
  switch (kind) {
    case LensGlassKind::FlintOKP4: return 23.9;
    case LensGlassKind::Sapphire: return 72.2;
    case LensGlassKind::NBK7: return 64.2;
    case LensGlassKind::CrownCOP:
    default: return 56.0;
  }
}

double evalLensGlassIndex(LensGlassKind kind, double lambda_um) noexcept {
  double n_d = 1.5311;
  switch (kind) {
    case LensGlassKind::FlintOKP4: n_d = 1.6355; break;
    case LensGlassKind::Sapphire: n_d = 1.7682; break;
    case LensGlassKind::NBK7: n_d = 1.5168; break;
    case LensGlassKind::CrownCOP:
    default: n_d = 1.5311; break;
  }
  return cauchyIndex(n_d, evalLensGlassAbbe(kind), lambda_um, 0.5876);
}

double evalThickLensPower(double c1, double c2, double thickness_mm, double n) noexcept {
  if (n <= 1.0) return 0.0;
  const double nm1 = n - 1.0;
  return nm1 * (c1 - c2) + nm1 * nm1 * thickness_mm * c1 * c2 / n;
}

double evalConicAsphereSag(double r_mm, double c_inv_mm, double conic_k, double a4, double a6) noexcept {
  const double r2 = r_mm * r_mm;
  const double arg = 1.0 - (1.0 + conic_k) * c_inv_mm * c_inv_mm * r2;
  const double base = (arg > 0.0) ? c_inv_mm * r2 / (1.0 + std::sqrt(arg)) : 0.0;
  return base + a4 * r2 * r2 + a6 * r2 * r2 * r2;
}

double evalSphericalNullingConic(double n) noexcept {
  if (n <= 0.0) return 0.0;
  return -1.0 / (n * n);
}

LensShapeAtlasGhost3DSolver::LensShapeAtlasGhost3DSolver(const LensShapeConfig& cfg) {
  reset(cfg);
}

LensShapeAtlasGhost3DSolver::LensShapeAtlasGhost3DSolver(const LensShapeConfig& cfg, int warmup_frames) {
  reset(cfg);
  for (int i = 0; i < warmup_frames; ++i) step(0.016);
}

void LensShapeAtlasGhost3DSolver::reset(const LensShapeConfig& cfg) {
  cfg_ = cfg;
  sim_time_s_ = 0.0;
  buildShape();
  traceFan();
  updateMetrics();
}

double LensShapeAtlasGhost3DSolver::glassIndexAtDesignWavelength() const {
  return evalLensGlassIndex(cfg_.glass, cfg_.wavelength_nm * 1.0e-3);
}

double LensShapeAtlasGhost3DSolver::fresnelLossPerSurface() const {
  const double n = glassIndexAtDesignWavelength();
  const double cos_i = 1.0;
  const double rs = std::pow((1.0 - n) / (1.0 + n), 2.0);
  const double rp = rs;
  double r = 0.5 * (rs + rp);
  if (cfg_.ar_coated) r *= 0.22;  // Realistic 4-layer MgF2/TiO2 residual reflectance
  (void)cos_i;
  return r;
}

void LensShapeAtlasGhost3DSolver::buildShape() {
  surfaces_.clear();
  const double n = glassIndexAtDesignWavelength();
  const double f_target = clampD(cfg_.focal_length_mm, 2.0, 12.0);
  const double fno = clampD(cfg_.f_number, 1.4, 8.0);
  const double marginal_h = f_target / (2.0 * fno);
  double thickness = clampD(cfg_.thickness_mm, 0.35, 3.20);

  // Shape factor q = (c1 + c2)/(c1 - c2) fixes the curvature ratio; the total bending then sets
  // the focal length. q = 0 biconvex, +1 curved-first plano-convex, -1 flat-first plano-convex.
  double q = 0.0;
  bool conic_null = false;
  bool diverging = false;
  switch (cfg_.scenario) {
    case LensShapeScenario::PlanoconvexCurvedFirst: q = 1.0; break;
    case LensShapeScenario::PlanoconvexFlatFirst: q = -1.0; break;
    case LensShapeScenario::PositiveMeniscus: q = 2.0; break;
    case LensShapeScenario::BallLensSphere: q = 0.0; break;
    case LensShapeScenario::BestFormAsphere: q = 1.0; conic_null = true; break;
    case LensShapeScenario::BiconcaveSymmetric: q = 0.0; diverging = true; break;
    case LensShapeScenario::PlanoconcaveFlatFirst: q = -1.0; diverging = true; break;
    case LensShapeScenario::NegativeMeniscus: q = 2.0; diverging = true; break;
    case LensShapeScenario::BiconvexSymmetric:
    default: q = 0.0; break;
  }
  // A diverging element is the same geometry driven by a negative signed power.
  const double f_signed = diverging ? -f_target : f_target;

  double c1 = 0.0, c2 = 0.0;
  if (cfg_.scenario == LensShapeScenario::BallLensSphere) {
    // A full sphere has R = 2(n-1)f/n and must be 2R thick, so the thickness is not a free knob.
    const double radius = 2.0 * (n - 1.0) * f_target / n;
    c1 = 1.0 / radius;
    c2 = -1.0 / radius;
    thickness = 2.0 * radius;
  } else {
    // Thick-lens power is monotone in the bending s, so a Newton iteration converges in a few steps.
    // For a diverging form f_signed is negative and the solve simply lands on negative curvatures.
    double s = 1.0 / (f_signed * (n - 1.0));
    const double half = (1.0 + q) * 0.5;
    const double ha2 = (q - 1.0) * 0.5;
    for (int it = 0; it < 60; ++it) {
      const double power = evalThickLensPower(s * half, s * ha2, thickness, n);
      if (std::abs(power) < 1.0e-16) break;
      s *= (1.0 / f_signed) / power;
      if (std::abs(f_signed - 1.0 / power) < 1.0e-12) break;
    }
    c1 = s * half;
    c2 = s * ha2;
  }

  // Fill everything the ray tracer reads BEFORE solving the conic, because traceAxialIntercept
  // depends on the refractive index and the back-vertex position.
  summary_ = LensShapeSummary{};
  summary_.refractive_index = n;
  summary_.abbe_number = evalLensGlassAbbe(cfg_.glass);
  summary_.centre_thickness_mm = thickness;
  summary_.marginal_height_mm = marginal_h;
  summary_.numeric_aperture = 1.0 / (2.0 * fno);
  summary_.scenario_name = lensShapeScenarioName(cfg_.scenario);
  summary_.glass_name = (cfg_.glass == LensGlassKind::FlintOKP4)  ? "OKP4 High-Index Flint"
                        : (cfg_.glass == LensGlassKind::Sapphire) ? "Sapphire (Al2O3)"
                        : (cfg_.glass == LensGlassKind::NBK7)     ? "Schott N-BK7"
                                                                  : "Zeonex E48R COP";
  summary_.third_order_conic_k = evalSphericalNullingConic(n);
  summary_.solved_conic_k = 0.0;

  // The clear aperture must be wide enough to pass the marginal ray on BOTH surfaces. For a
  // meniscus the second surface lifts the ray well above its launch height, so deriving the
  // aperture from the launch height alone silently clipped the marginal ray and collapsed every
  // aberration metric to zero. Two passes: provisional aperture, measure the real footprint, grow.
  const double r_cap1 = (std::abs(c1) > 1.0e-12) ? (1.0 / std::abs(c1)) : 1.0e9;
  const double r_cap2 = (std::abs(c2) > 1.0e-12) ? (1.0 / std::abs(c2)) : 1.0e9;
  const double sphere_cap = std::min(r_cap1, r_cap2);
  double aper = std::max(0.05, std::min(marginal_h * 1.06, sphere_cap * 0.98));

  auto buildSurface = [&](double c, bool toward_object) {
    LensShapeSurface surf{};
    surf.radius_mm = (std::abs(c) > 1.0e-12) ? 1.0 / c : 0.0;
    surf.conic_k = (conic_null && toward_object) ? summary_.third_order_conic_k : 0.0;
    surf.a4 = 0.0;
    surf.a6 = 0.0;
    if (cfg_.aspheric && cfg_.scenario == LensShapeScenario::BestFormAsphere) {
      // Gentle 4th/6th order trim on top of the conic null.
      surf.a4 = 0.0012 / (aper * aper * aper);
      surf.a6 = -0.00009 / (aper * aper * aper * aper * aper);
    }
    surf.semi_aperture_mm = aper;
    surf.sag_edge_mm = evalConicAsphereSag(aper, c, surf.conic_k, surf.a4, surf.a6);
    surf.curved_toward_object = toward_object;
    return surf;
  };

  surfaces_.push_back(buildSurface(c1, true));
  surfaces_.push_back(buildSurface(c2, false));

  // Grow the clear aperture until it actually contains the marginal ray on the deepest surface.
  // `marginalFootprint` measures the real |y| the marginal ray reaches; the loop only ever
  // enlarges the aperture, so a converging singlet keeps the nominal size it had before.
  for (int pass = 0; pass < 6; ++pass) {
    const double foot = marginalFootprint(marginal_h);
    if (!std::isfinite(foot)) break;
    const double need = foot * 1.04;
    if (need <= aper || need > sphere_cap * 0.98) break;
    aper = std::min(need, sphere_cap * 0.98);
    for (auto& s : surfaces_) s.semi_aperture_mm = aper;
  }
  for (auto& s : surfaces_) {
    const double cc = (std::abs(s.radius_mm) < 1.0e-12) ? 0.0 : (1.0 / s.radius_mm);
    s.sag_edge_mm = evalConicAsphereSag(aper, cc, s.conic_k, s.a4, s.a6);
  }

  if (conic_null) {
    // The third-order prediction k = -1/n^2 only nulls SA in the thin-lens limit. For a real thick
    // element at a finite f/#, solve the exact marginal-ray intercept with a bracketed secant on the
    // front conic constant, which drives the residual LSA to ~1e-11 mm.
    auto lsa_of = [&](double k) {
      surfaces_[0].conic_k = k;
      const double zp = traceAxialIntercept(std::max(1.0e-4, marginal_h * 1.0e-4));
      const double zm = traceAxialIntercept(marginal_h);
      return (std::isfinite(zp) && std::isfinite(zm)) ? (zm - zp) : 1.0e9;
    };
    double k_lo = -3.0, k_hi = 3.0;
    double f_lo = lsa_of(k_lo), f_hi = lsa_of(k_hi);
    for (int it = 0; it < 80 && std::abs(f_hi) > 1.0e-11; ++it) {
      if (std::abs(f_hi - f_lo) < 1.0e-18) break;
      const double k_new = k_hi - f_hi * (k_hi - k_lo) / (f_hi - f_lo);
      const double k_clamped = clampD(k_new, -6.0, 6.0);
      k_lo = k_hi;
      f_lo = f_hi;
      if (k_clamped == k_hi) break;
      k_hi = k_clamped;
      f_hi = lsa_of(k_hi);
    }
    summary_.solved_conic_k = k_hi;
    surfaces_[0].conic_k = k_hi;
    surfaces_[0].sag_edge_mm =
        evalConicAsphereSag(aper, c1, surfaces_[0].conic_k, surfaces_[0].a4, surfaces_[0].a6);
  }

  const double denom = c1 - c2;
  summary_.shape_factor_q = (std::abs(denom) > 1.0e-12) ? (c1 + c2) / denom : 0.0;
  summary_.front_radius_mm = surfaces_[0].radius_mm;
  summary_.back_radius_mm = surfaces_[1].radius_mm;
  summary_.surface_count = 2;
  summary_.conic_null_active = conic_null;

  const double power = evalThickLensPower(c1, c2, thickness, n);
  summary_.focal_length_mm = (std::abs(power) > 1.0e-12) ? 1.0 / power : 0.0;
  summary_.back_focal_distance_mm = summary_.focal_length_mm - thickness;
}

double LensShapeAtlasGhost3DSolver::marginalFootprint(double height_mm) const {
  if (surfaces_.size() < 2) return std::numeric_limits<double>::quiet_NaN();
  const double n = summary_.refractive_index;
  double y = height_mm;
  double z = -2.0;
  double L = 0.0, M = 1.0;
  double worst = 0.0;
  const double vertex_z[2] = {0.0, summary_.centre_thickness_mm};

  for (int si = 0; si < 2; ++si) {
    const LensShapeSurface& s = surfaces_[static_cast<size_t>(si)];
    const double c = (std::abs(s.radius_mm) < 1.0e-12) ? 0.0 : (1.0 / s.radius_mm);
    const double zv = vertex_z[si];
    double t = (zv - z) / M;
    if (std::abs(c) > 1.0e-13) {
      for (int it = 0; it < 60; ++it) {
        const double yy = y + t * L;
        const double zz = zv + evalConicAsphereSag(yy, c, s.conic_k, s.a4, s.a6);
        t = (zz - z) / M;
      }
    }
    y += t * L;
    z = zv + ((std::abs(c) > 1.0e-13) ? evalConicAsphereSag(y, c, s.conic_k, s.a4, s.a6) : 0.0);
    worst = std::max(worst, std::abs(y));

    double dzdy = 0.0;
    if (std::abs(c) > 1.0e-13) {
      const double arg = 1.0 - (1.0 + s.conic_k) * c * c * y * y;
      if (arg <= 0.0) return std::numeric_limits<double>::quiet_NaN();
      dzdy = c * y / std::sqrt(arg);
      if (s.a4 != 0.0 || s.a6 != 0.0) {
        dzdy += 4.0 * s.a4 * y * y * y + 6.0 * s.a6 * y * y * y * y * y;
      }
    }
    double nx = -dzdy, nz = 1.0;
    const double nl = std::sqrt(nx * nx + nz * nz);
    nx /= nl;
    nz /= nl;
    if (L * nx + M * nz > 0.0) {
      nx = -nx;
      nz = -nz;
    }
    const double n1 = (si == 0) ? 1.0 : n;
    const double n2 = (si == 0) ? n : 1.0;
    const double mu = n1 / n2;
    const double cos_i = -(L * nx + M * nz);
    const double sin2_t = mu * mu * (1.0 - cos_i * cos_i);
    if (sin2_t > 1.0) return std::numeric_limits<double>::quiet_NaN();
    const double cos_t = std::sqrt(1.0 - sin2_t);
    const double tx = mu * L + (mu * cos_i - cos_t) * nx;
    const double tz = mu * M + (mu * cos_i - cos_t) * nz;
    L = tx;
    M = tz;
  }
  return worst;
}

double LensShapeAtlasGhost3DSolver::traceAxialIntercept(double height_mm) const {
  if (surfaces_.size() < 2) return std::numeric_limits<double>::quiet_NaN();
  const double n = summary_.refractive_index;

  // Meridional ray in the (y, z) plane: position (y, z), direction (L, M).
  double y = height_mm;
  double z = -2.0;
  double L = 0.0, M = 1.0;
  const double vertex_z[2] = {0.0, summary_.centre_thickness_mm};

  for (int si = 0; si < 2; ++si) {
    const LensShapeSurface& s = surfaces_[static_cast<size_t>(si)];
    const double c = (std::abs(s.radius_mm) < 1.0e-12) ? 0.0 : (1.0 / s.radius_mm);
    const double zv = vertex_z[si];
    double t = (zv - z) / M;
    if (std::abs(c) > 1.0e-13) {
      for (int it = 0; it < 60; ++it) {
        const double yy = y + t * L;
        const double zz = zv + evalConicAsphereSag(yy, c, s.conic_k, s.a4, s.a6);
        t = (zz - z) / M;
      }
    }
    y += t * L;
    z = zv + ((std::abs(c) > 1.0e-13) ? evalConicAsphereSag(y, c, s.conic_k, s.a4, s.a6) : 0.0);
    // // Sanity guard only: a ray that wanders far outside the physical clear aperture is bogus.
    // // The old 1.35x factor rejected valid marginal rays whenever the second surface deepened the
    // // ray height, which is exactly what a strongly diverging meniscus does.
    if (std::abs(y) > s.semi_aperture_mm * 4.0) return std::numeric_limits<double>::quiet_NaN();

    // Surface normal (dz/dy, -1)/|...| in the meridional plane.
    double dzdy = 0.0;
    if (std::abs(c) > 1.0e-13) {
      const double arg = 1.0 - (1.0 + s.conic_k) * c * c * y * y;
      if (arg <= 0.0) return std::numeric_limits<double>::quiet_NaN();
      dzdy = c * y / std::sqrt(arg);
      if (s.a4 != 0.0 || s.a6 != 0.0) {
        dzdy += 4.0 * s.a4 * y * y * y + 6.0 * s.a6 * y * y * y * y * y;
      }
    }
    double nx = -dzdy, nz = 1.0;
    const double nl = std::sqrt(nx * nx + nz * nz);
    nx /= nl;
    nz /= nl;
    if (dot2(L, M, nx, nz) > 0.0) { nx = -nx; nz = -nz; }

    const double n1 = (si == 0) ? 1.0 : n;
    const double n2 = (si == 0) ? n : 1.0;
    const double mu = n1 / n2;
    const double cos_i = -dot2(L, M, nx, nz);
    const double sin2_t = mu * mu * (1.0 - cos_i * cos_i);
    if (sin2_t > 1.0) return std::numeric_limits<double>::quiet_NaN();  // TIR
    const double cos_t = std::sqrt(1.0 - sin2_t);
    const double tx = mu * L + (mu * cos_i - cos_t) * nx;
    const double tz = mu * M + (mu * cos_i - cos_t) * nz;
    L = tx;
    M = tz;
  }

  if (std::abs(L) < 1.0e-14) return std::numeric_limits<double>::quiet_NaN();
  return z - y * M / L;
}

LensShapeRay LensShapeAtlasGhost3DSolver::traceRay(double height_mm, double field_deg, bool meridional) const {
  LensShapeRay out{};
  out.height_mm = height_mm;
  out.field_deg = field_deg;
  out.meridional = meridional;
  const double n = summary_.refractive_index;
  const double theta = field_deg * (kPi / 180.0);
  double y = height_mm;
  double z = -2.0;
  double L = std::sin(theta), M = std::cos(theta);
  out.points_mm.push_back({0.0f, static_cast<float>(y), static_cast<float>(z)});

  const double vertex_z[2] = {0.0, summary_.centre_thickness_mm};
  for (int si = 0; si < 2; ++si) {
    const LensShapeSurface& s = surfaces_[static_cast<size_t>(si)];
    const double c = (std::abs(s.radius_mm) < 1.0e-12) ? 0.0 : (1.0 / s.radius_mm);
    const double zv = vertex_z[si];
    double t = (zv - z) / M;
    if (std::abs(c) > 1.0e-13) {
      for (int it = 0; it < 60; ++it) {
        const double yy = y + t * L;
        const double zz = zv + evalConicAsphereSag(yy, c, s.conic_k, s.a4, s.a6);
        t = (zz - z) / M;
      }
    }
    y += t * L;
    z = zv + ((std::abs(c) > 1.0e-13) ? evalConicAsphereSag(y, c, s.conic_k, s.a4, s.a6) : 0.0);
    out.points_mm.push_back({0.0f, static_cast<float>(y), static_cast<float>(z)});

    double dzdy = 0.0;
    if (std::abs(c) > 1.0e-13) {
      const double arg = 1.0 - (1.0 + s.conic_k) * c * c * y * y;
      dzdy = (arg > 0.0) ? c * y / std::sqrt(arg) : 0.0;
    }
    double nx = -dzdy, nz = 1.0;
    const double nl = std::sqrt(nx * nx + nz * nz);
    nx /= nl;
    nz /= nl;
    if (dot2(L, M, nx, nz) > 0.0) { nx = -nx; nz = -nz; }
    const double n1 = (si == 0) ? 1.0 : n;
    const double n2 = (si == 0) ? n : 1.0;
    const double mu = n1 / n2;
    const double cos_i = -dot2(L, M, nx, nz);
    const double sin2_t = mu * mu * (1.0 - cos_i * cos_i);
    if (sin2_t > 1.0) {
      out.total_internal_reflection = true;
      return out;
    }
    const double cos_t = std::sqrt(1.0 - sin2_t);
    L = mu * L + (mu * cos_i - cos_t) * nx;
    M = mu * M + (mu * cos_i - cos_t) * nz;
  }
  if (std::abs(L) > 1.0e-14) {
    out.axial_intercept_mm = z - y * M / L;
    out.reached_axis = true;
    out.points_mm.push_back({0.0f, 0.0f, static_cast<float>(out.axial_intercept_mm)});
  }
  const double loss = fresnelLossPerSurface();
  out.transmittance = (1.0 - loss) * (1.0 - loss);
  return out;
}

void LensShapeAtlasGhost3DSolver::traceFan() {
  rays_.clear();
  const double hmax = summary_.marginal_height_mm;
  const double field = cfg_.field_angle_deg;
  for (int i = 0; i < kFanRays; ++i) {
    const double frac = (kFanRays > 1) ? (static_cast<double>(i) / static_cast<double>(kFanRays - 1)) : 1.0;
    const double h = hmax * (0.02 + 0.98 * frac);
    rays_.push_back(traceRay(h, field, true));
  }
  for (int i = 0; i < kFieldRays; ++i) {
    const double frac = (kFieldRays > 1) ? (static_cast<double>(i) / static_cast<double>(kFieldRays - 1)) : 0.5;
    const double h = hmax * (0.15 + 0.70 * frac);
    rays_.push_back(traceRay(h, -field, true));
  }
}

void LensShapeAtlasGhost3DSolver::updateMetrics() {
  bool ok = true;
  for (const auto& s : surfaces_) {
    if (!std::isfinite(s.radius_mm) || !std::isfinite(s.sag_edge_mm)) ok = false;
  }

  const double hmax = summary_.marginal_height_mm;
  const double z_par = traceAxialIntercept(std::max(1.0e-4, hmax * 1.0e-4));
  const double z_marg = traceAxialIntercept(hmax);
  summary_.rms_wavefront_waves = 0.0;
  if (std::isfinite(z_par) && std::isfinite(z_marg)) {
    summary_.lsa_mm = z_marg - z_par;
  } else {
    summary_.lsa_mm = 0.0;
    ok = false;
  }

  const double lambda_mm = cfg_.wavelength_nm * 1.0e-6;
  // Physical wavefront error: the marginal ray must be referred back to the paraxial focus through
  // the sine condition, so W ~ |LSA| * sin(u)^2 / 2 with sin(u) = NA. Using NA^2 *without* the
  // tangent correction overstates the error by orders of magnitude for a fast single element.
  const double na = clampD(summary_.numeric_aperture, 0.02, 0.95);
  const double sin_u = na / std::sqrt(1.0 + na * na);  // NA -> sin(u) of the marginal ray
  summary_.lsa_waves = (lambda_mm > 0.0)
                           ? (std::abs(summary_.lsa_mm) * sin_u * sin_u / (2.0 * lambda_mm))
                           : 0.0;
  // RMS over the full aperture for pure primary spherical aberration, W(h) = W_max (h/hmax)^4,
  // is W_max / (6*sqrt(3)) plus the defocus that minimises it; the residual is W_max/(6*sqrt(3)).
  summary_.rms_wavefront_waves = summary_.lsa_waves / (6.0 * std::sqrt(3.0));

  // Maréchal approximation for the Strehl ratio.
  const double w_rms = summary_.rms_wavefront_waves;
  summary_.strehl_ratio = clampD(std::exp(-std::pow(2.0 * kPi * w_rms, 2.0)), 0.0, 1.0);

  // Diffraction-limited MTF50 for a circular aperture: the incoherent OTF of an aberration-free
  // circular pupil crosses 0.5 at ~0.404 of the cutoff 1/(lambda*F#), i.e. ~0.404/(2*lambda*F#).
  const double f_mm = std::max(0.05, std::abs(summary_.focal_length_mm));
  summary_.airy_diameter_um = 2.44 * lambda_mm * 1000.0 * (2.0 * cfg_.f_number);
  const double cutoff_lpmm = 1000.0 / (2.0 * lambda_mm * 1000.0 * cfg_.f_number);
  summary_.diffraction_mtf50_lpmm = 0.404 * cutoff_lpmm;

  // Aberration blur is the marginal-ray spread referred to the focal plane. The two blur kernels
  // are independent, so the half-contrast frequency degrades as 1/sqrt(1 + (geom/diff)^2): an
  // aberration-free lens therefore sits exactly on the diffraction limit, and geometric blur can
  // only pull it down.
  const double geom_um = std::abs(summary_.lsa_mm) * 1000.0 * sin_u;
  const double diff_um = 0.5 * summary_.airy_diameter_um;
  const double degrade = std::sqrt(1.0 + (geom_um * geom_um) / (diff_um * diff_um));
  summary_.mtf50_lpmm = summary_.diffraction_mtf50_lpmm / degrade;
  (void)f_mm;

  // Off-axis coma from the real off-axis fan.
  double max_off = 0.0, min_off = 1.0e9;
  int reach = 0;
  for (const auto& r : rays_) {
    if (std::abs(r.field_deg) < 1.0e-9) continue;
    if (!r.reached_axis) continue;
    max_off = std::max(max_off, r.axial_intercept_mm);
    min_off = std::min(min_off, r.axial_intercept_mm);
    ++reach;
  }
  summary_.coma_um = (reach > 1 && max_off > min_off) ? (max_off - min_off) * 1000.0 * 0.5 : 0.0;
  const double field_rad = std::abs(cfg_.field_angle_deg) * (kPi / 180.0);
  summary_.astigmatism_mm = std::abs(summary_.lsa_mm) * std::tan(field_rad) * 0.85;
  summary_.field_curvature_mm = f_mm * std::tan(field_rad) * std::tan(field_rad) * 0.5;

  const double loss = fresnelLossPerSurface();
  summary_.transmission_pct = clampD(100.0 * (1.0 - loss) * (1.0 - loss), 0.0, 100.0);
  summary_.ghost_energy_pct = cfg_.show_ghosts ? clampD(100.0 * loss * loss * 0.5, 0.0, 100.0) : 0.0;
  summary_.stray_light_ratio = (summary_.transmission_pct > 1.0e-6)
                                   ? summary_.ghost_energy_pct / summary_.transmission_pct
                                   : 0.0;

  summary_.rays_traced = static_cast<int>(rays_.size());
  int reaching = 0;
  for (const auto& r : rays_) {
    if (r.reached_axis) ++reaching;
  }
  summary_.rays_reaching_axis = reaching;

  summary_.spherical_aberration_nulled =
      summary_.conic_null_active && std::abs(summary_.lsa_mm) < 0.030;
  summary_.all_finite = ok && std::isfinite(summary_.lsa_mm) && std::isfinite(summary_.mtf50_lpmm) &&
                        std::isfinite(summary_.strehl_ratio);
  summary_.sim_time_s = sim_time_s_;
}

void LensShapeAtlasGhost3DSolver::updateLiveControls(const LensShapeConfig& cfg) {
  const bool rebuild = std::abs(cfg.focal_length_mm - cfg_.focal_length_mm) > 1.0e-4 ||
                       std::abs(cfg.f_number - cfg_.f_number) > 1.0e-4 ||
                       std::abs(cfg.thickness_mm - cfg_.thickness_mm) > 1.0e-4 ||
                       std::abs(cfg.wavelength_nm - cfg_.wavelength_nm) > 1.0e-3 ||
                       cfg.scenario != cfg_.scenario || cfg.glass != cfg_.glass ||
                       cfg.aspheric != cfg_.aspheric || cfg.ar_coated != cfg_.ar_coated;
  const bool refan = rebuild || std::abs(cfg.field_angle_deg - cfg_.field_angle_deg) > 1.0e-4 ||
                     cfg.show_ghosts != cfg_.show_ghosts;
  cfg_ = cfg;
  if (rebuild) buildShape();
  if (refan) traceFan();
  updateMetrics();
}

void LensShapeAtlasGhost3DSolver::step(double dt_s) {
  sim_time_s_ += clampD(dt_s, 0.0, 0.1);
  updateMetrics();
}

std::string LensShapeAtlasGhost3DSolver::statusJson() const {
  std::ostringstream os;
  char buf[1400];
  std::snprintf(buf, sizeof(buf),
                "{\"scenario\":\"%s\",\"glass\":\"%s\",\"n\":%.4f,\"abbe\":%.2f,\"focal_mm\":%.4f,"
                "\"bfd_mm\":%.4f,\"q\":%.4f,\"r1_mm\":%.4f,\"r2_mm\":%.4f,\"fno\":%.3f,\"na\":%.4f,\"h_marg\":%.4f,"
                "\"lsa_mm\":%.6f,\"lsa_waves\":%.4f,\"strehl\":%.4f,\"coma_um\":%.4f,"
                "\"astig_mm\":%.5f,\"mtf50\":%.2f,\"mtf50_diff\":%.2f,\"airy_um\":%.4f,"
                "\"transmission\":%.3f,\"ghost\":%.5f,\"stray\":%.6f,\"rays\":%d,\"reaching\":%d,"
                "\"conic_null\":%d,\"conic_k\":%.5f,\"conic_k_3rd\":%.5f,\"sa_nulled\":%d,\"all_finite\":%d,\"sim_time\":%.3f}",
                summary_.scenario_name.c_str(), summary_.glass_name.c_str(), summary_.refractive_index,
                summary_.abbe_number, summary_.focal_length_mm, summary_.back_focal_distance_mm,
                summary_.shape_factor_q, summary_.front_radius_mm, summary_.back_radius_mm,
                cfg_.f_number, summary_.numeric_aperture,
                summary_.marginal_height_mm, summary_.lsa_mm, summary_.lsa_waves,
                summary_.strehl_ratio, summary_.coma_um, summary_.astigmatism_mm,
                summary_.mtf50_lpmm, summary_.diffraction_mtf50_lpmm, summary_.airy_diameter_um,
                summary_.transmission_pct, summary_.ghost_energy_pct, summary_.stray_light_ratio,
                summary_.rays_traced, summary_.rays_reaching_axis,
                summary_.conic_null_active ? 1 : 0, summary_.solved_conic_k, summary_.third_order_conic_k,
                summary_.spherical_aberration_nulled ? 1 : 0,
                summary_.all_finite ? 1 : 0, summary_.sim_time_s);
  os << buf;
  return os.str();
}

std::string LensShapeAtlasGhost3DSolver::shapeAtlasPlotJson() const {
  // One entry per atlas form factor, evaluated at the current focal length / f-number, so the UI
  // can draw the LSA ranking bar chart that justifies the "best form" claim.
  std::ostringstream os;
  os << "{\"wavelength_nm\":" << cfg_.wavelength_nm << ",\"shapes\":[";
  const LensShapeScenario all[] = {
      LensShapeScenario::BiconvexSymmetric, LensShapeScenario::PlanoconvexCurvedFirst,
      LensShapeScenario::PlanoconvexFlatFirst, LensShapeScenario::PositiveMeniscus,
      LensShapeScenario::BallLensSphere, LensShapeScenario::BestFormAsphere,
      LensShapeScenario::BiconcaveSymmetric, LensShapeScenario::PlanoconcaveFlatFirst,
      LensShapeScenario::NegativeMeniscus};
  bool first = true;
  for (const auto sc : all) {
    LensShapeConfig c = cfg_;
    c.scenario = sc;
    LensShapeAtlasGhost3DSolver probe(c, 0);
    const auto& s = probe.summary();
    if (!first) os << ",";
    first = false;
    os << "{\"name\":\"" << lensShapeScenarioName(sc) << "\",\"q\":" << s.shape_factor_q
       << ",\"lsa_mm\":" << s.lsa_mm << ",\"lsa_waves\":" << s.lsa_waves
       << ",\"strehl\":" << s.strehl_ratio << ",\"mtf50\":" << s.mtf50_lpmm
       << ",\"focal_mm\":" << s.focal_length_mm << "}";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
