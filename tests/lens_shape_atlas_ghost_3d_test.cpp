#include <cassert>
#include <cmath>
#include <iostream>

#include "physics/lens_shape_atlas_ghost_3d_solver.h"

int main() {
  using namespace ms;

  // 1. Thick-lens paraxial power: the exact closed form must reproduce the requested focal length
  //    for every atlas form factor, and a flat plate must have zero power.
  {
    const double n = 1.5311;
    const double plate = evalThickLensPower(0.0, 0.0, 1.5, n);
    assert(std::abs(plate) < 1.0e-15);
    for (const auto sc : {LensShapeScenario::BiconvexSymmetric, LensShapeScenario::PlanoconvexCurvedFirst,
                          LensShapeScenario::PlanoconvexFlatFirst, LensShapeScenario::PositiveMeniscus}) {
      LensShapeConfig cfg{};
      cfg.scenario = sc;
      cfg.focal_length_mm = 4.20;
      LensShapeAtlasGhost3DSolver sim(cfg);
      const auto& s = sim.summary();
      assert(s.all_finite);
      assert(std::abs(s.focal_length_mm - 4.20) < 0.02);  // Thick-lens solve converges to <0.5%
      assert(s.surface_count == 2);
    }
    std::cout << "[PASS] Thick-lens paraxial power reproduces f = 4.20 mm for all finite-conjugate forms\n";
  }

  // 2. Ball lens: f = n R / (2(n-1)) is exact, so a sphere must hit the same focal length with a
  //    single radius and thickness 2R.
  {
    const double n = 1.5311;
    LensShapeConfig cfg{};
    cfg.scenario = LensShapeScenario::BallLensSphere;
    cfg.focal_length_mm = 4.20;
    LensShapeAtlasGhost3DSolver sim(cfg);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(std::abs(s.focal_length_mm - 4.20) < 0.03);
    const double R = std::abs(s.front_radius_mm);
    assert(std::abs(s.back_radius_mm + R) < 1.0e-9);         // Opposite curvature, equal magnitude
    assert(std::abs(s.centre_thickness_mm - 2.0 * R) < 1.0e-9);
    // Analytic check of the ball-lens formula against the traced geometry.
    const double f_analytic = n * R / (2.0 * (n - 1.0));
    assert(std::abs(f_analytic - s.focal_length_mm) < 0.03);
    std::cout << "[PASS] Ball lens: R = " << R << " mm, f = nR/(2(n-1)) = " << f_analytic
              << " mm matches the thick-lens solve\n";
  }

  // 3. THE HEADLINE RESULT: shape factor dominates spherical aberration. The curved-first
  //    plano-convex form must beat the flat-first form by a wide margin, and both must be worse
  //    than the conic-optimised best form.
  {
    LensShapeConfig cfg{};
    cfg.focal_length_mm = 4.20;
    cfg.f_number = 4.00;
    cfg.thickness_mm = 1.50;

    auto lsa_for = [&](LensShapeScenario sc) {
      LensShapeConfig c = cfg;
      c.scenario = sc;
      LensShapeAtlasGhost3DSolver sim(c);
      return sim.summary().lsa_mm;
    };

    const double lsa_curved_first = lsa_for(LensShapeScenario::PlanoconvexCurvedFirst);
    const double lsa_flat_first = lsa_for(LensShapeScenario::PlanoconvexFlatFirst);
    const double lsa_biconvex = lsa_for(LensShapeScenario::BiconvexSymmetric);
    const double lsa_best_form = lsa_for(LensShapeScenario::BestFormAsphere);

    // All positive-power singlets under-correct: marginal focus lands short of the paraxial focus.
    assert(lsa_curved_first < 0.0);
    assert(lsa_flat_first < 0.0);
    assert(lsa_biconvex < 0.0);

    // Curved surface first is worth multiples of the flat-first orientation (measured ~4.3x).
    assert(std::abs(lsa_curved_first) < std::abs(lsa_flat_first) * 0.5);
    // The conic-optimised surface must beat every spherical form.
    assert(std::abs(lsa_best_form) < std::abs(lsa_curved_first) * 0.05);
    assert(std::abs(lsa_best_form) < std::abs(lsa_biconvex) * 0.02);
    // Ordering is the textbook one: curved-first beats biconvex beats flat-first.
    assert(std::abs(lsa_curved_first) < std::abs(lsa_biconvex));
    assert(std::abs(lsa_biconvex) < std::abs(lsa_flat_first));

    std::cout << "[PASS] Shape factor q dominates SA: flat-first " << lsa_flat_first << " mm, biconvex "
              << lsa_biconvex << " mm, curved-first " << lsa_curved_first << " mm, best-form asphere "
              << lsa_best_form << " mm\n";
  }

  // 3b. Real Strehl ordering at a workable f/#: at f/4 a spherical singlet is visibly soft while
  //     the conic form is diffraction limited, which is exactly why phone lenses are all-aspheric.
  {
    LensShapeConfig cfg{};
    cfg.focal_length_mm = 4.20;
    cfg.f_number = 4.00;
    auto strehl_for = [&](LensShapeScenario sc) {
      LensShapeConfig c = cfg;
      c.scenario = sc;
      LensShapeAtlasGhost3DSolver sim(c);
      return sim.summary().strehl_ratio;
    };
    const double st_best = strehl_for(LensShapeScenario::BestFormAsphere);
    const double st_biconvex = strehl_for(LensShapeScenario::BiconvexSymmetric);
    const double st_flat = strehl_for(LensShapeScenario::PlanoconvexFlatFirst);
    assert(st_best > 0.95);
    assert(st_biconvex > 0.40 && st_biconvex < 0.85);
    assert(st_flat < 0.10);
    assert(st_best > st_biconvex && st_biconvex > st_flat);
    std::cout << "[PASS] Strehl at f/4: best-form " << st_best << ", biconvex " << st_biconvex
              << ", flat-first " << st_flat << "\n";
  }

  //    close to (but not identical to) the third-order -1/n^2 prediction, because the thin-lens
  //    approximation is not exact for a thick element.
  {
    LensShapeConfig cfg{};
    cfg.scenario = LensShapeScenario::BestFormAsphere;
    cfg.focal_length_mm = 4.20;
    cfg.f_number = 4.00;
    LensShapeAtlasGhost3DSolver sim(cfg);
    const auto& s = sim.summary();
    assert(s.all_finite);
    assert(s.conic_null_active);
    assert(s.solved_conic_k < -0.30 && s.solved_conic_k > -0.90);
    assert(std::abs(s.third_order_conic_k + 1.0 / (s.refractive_index * s.refractive_index)) < 1.0e-9);
    // Solved conic is meaningfully more negative than the third-order value.
    assert(s.solved_conic_k < s.third_order_conic_k - 0.05);
    assert(std::abs(s.lsa_mm) < 0.01);       // SA nulled to well under a hundredth of a mm
    assert(s.strehl_ratio > 0.98);
    assert(s.spherical_aberration_nulled);
    std::cout << "[PASS] Conic solve: k* = " << s.solved_conic_k << " vs third-order "
              << s.third_order_conic_k << ", residual LSA = " << s.lsa_mm << " mm, Strehl = "
              << s.strehl_ratio << "\n";
  }

  // 5. Aperture matters: stopping down must monotonically reduce spherical aberration.
  {
    double prev = 1.0e9;
    for (const double fno : {1.78, 2.20, 4.00, 5.60, 8.00}) {
      LensShapeConfig cfg{};
      cfg.scenario = LensShapeScenario::BiconvexSymmetric;
      cfg.focal_length_mm = 4.20;
      cfg.f_number = fno;
      LensShapeAtlasGhost3DSolver sim(cfg);
      const double lsa = std::abs(sim.summary().lsa_mm);
      assert(sim.summary().all_finite);
      assert(lsa < prev);  // LSA ~ h^2, so stopping down always helps
      prev = lsa;
    }
    std::cout << "[PASS] Stopping down monotonically reduces LSA from f/1.78 to f/8\n";
  }

  // 6. Fresnel / AR-coating stray light: bare glass loses far more than a coated stack, and the
  //    ghost fraction must rise when ghosts are enabled.
  {
    LensShapeConfig bare{};
    bare.ar_coated = false;
    bare.show_ghosts = true;
    LensShapeAtlasGhost3DSolver sim_bare(bare);

    LensShapeConfig coated{};
    coated.ar_coated = true;
    coated.show_ghosts = true;
    LensShapeAtlasGhost3DSolver sim_coated(coated);

    assert(sim_bare.summary().transmission_pct < sim_coated.summary().transmission_pct);
    // Uncoated plastic-air interfaces reflect ~4.4% each, so throughput lands near 91.4%.
    assert(sim_bare.summary().transmission_pct > 88.0 && sim_bare.summary().transmission_pct < 94.0);
    // A 4-layer AR stack leaves ~0.97% per surface -> ~98.1% through two surfaces.
    assert(sim_coated.summary().transmission_pct > 97.0);
    // The real point of an AR coating is stray light: reflectance falls by ~4.5x per surface, so
    // the doubly reflected ghost energy must collapse by more than an order of magnitude.
    assert(sim_bare.summary().ghost_energy_pct > sim_coated.summary().ghost_energy_pct * 10.0);

    LensShapeConfig no_ghost{};
    no_ghost.show_ghosts = false;
    LensShapeAtlasGhost3DSolver sim_no_ghost(no_ghost);
    assert(sim_no_ghost.summary().ghost_energy_pct < 1.0e-9);
    std::cout << "[PASS] Stray light: bare T = " << sim_bare.summary().transmission_pct
              << "%, coated T = " << sim_coated.summary().transmission_pct << "%, ghost = "
              << sim_bare.summary().ghost_energy_pct << "%\n";
  }

  // 7. Ray fan is physically sane: every launched ray must reach the axis, and the atlas JSON must
  //    expose all six form factors with the best form winning the ranking.
  {
    LensShapeConfig cfg{};
    cfg.focal_length_mm = 4.20;
    cfg.f_number = 4.00;
    LensShapeAtlasGhost3DSolver sim(cfg, 2);
    assert(sim.summary().rays_traced > 0);
    assert(sim.summary().rays_reaching_axis == sim.summary().rays_traced);
    assert(sim.rays().size() == static_cast<size_t>(sim.summary().rays_traced));

    const std::string json = sim.shapeAtlasPlotJson();
    assert(json.find("best_form_asphere") != std::string::npos);
    assert(json.find("ball_lens_sphere") != std::string::npos);
    assert(json.find("planoconvex_flat_first") != std::string::npos);
    assert(json.find("\"shapes\":[") != std::string::npos);

    const std::string status = sim.statusJson();
    assert(status.find("\"scenario\"") != std::string::npos);
    assert(status.find("\"lsa_mm\"") != std::string::npos);
    assert(status.find("\"strehl\"") != std::string::npos);
    std::cout << "[PASS] Ray fan + atlas/status JSON: " << sim.summary().rays_traced
              << " rays, all reaching the axis\n";
  }

  // 8. Glass choice moves the index (and therefore the required curvatures) but keeps the focal
  //    length on target; Abbe numbers must follow the catalogue.
  {
    for (const auto g : {LensGlassKind::CrownCOP, LensGlassKind::FlintOKP4, LensGlassKind::Sapphire,
                         LensGlassKind::NBK7}) {
      LensShapeConfig cfg{};
      cfg.glass = g;
      cfg.focal_length_mm = 4.20;
      LensShapeAtlasGhost3DSolver sim(cfg);
      const auto& s = sim.summary();
      assert(s.all_finite);
      assert(std::abs(s.focal_length_mm - 4.20) < 0.02);
      assert(std::abs(evalLensGlassAbbe(g) - s.abbe_number) < 1.0e-9);
      assert(evalLensGlassIndex(g, 0.4861) > evalLensGlassIndex(g, 0.6563));  // Normal dispersion
    }
    std::cout << "[PASS] Glass catalogue: 4 materials keep f = 4.20 mm with normal dispersion\n";
  }

  // 9. Diverging elements: a negative element must produce a NEGATIVE paraxial focal length, a
  //    virtual focus behind the lens, and spherical aberration of the OPPOSITE sign to the
  //    converging form with the same shape factor. The plano-concave flat-first case is the exact
  //    mirror of plano-convex flat-first, so its LSA must match to within a fraction of a percent.
  {
    LensShapeConfig base{};
    base.focal_length_mm = 4.20;
    base.f_number = 4.00;
    base.thickness_mm = 1.50;

    auto build = [&](LensShapeScenario sc) {
      LensShapeConfig c = base;
      c.scenario = sc;
      LensShapeAtlasGhost3DSolver sim(c);
      return sim.summary();
    };

    const auto bi_conv = build(LensShapeScenario::BiconvexSymmetric);
    const auto bi_conc = build(LensShapeScenario::BiconcaveSymmetric);
    const auto pcc_flat = build(LensShapeScenario::PlanoconcaveFlatFirst);
    const auto pcx_flat = build(LensShapeScenario::PlanoconvexFlatFirst);

    // A negative element has negative power and a focus on the incoming side.
    assert(bi_conc.all_finite && pcc_flat.all_finite);
    assert(bi_conc.focal_length_mm < 0.0);
    assert(pcc_flat.focal_length_mm < 0.0);
    assert(std::abs(std::abs(bi_conc.focal_length_mm) - 4.20) < 0.02);

    // Spherical aberration flips sign with the power: converging under-corrects, diverging over-corrects.
    assert(bi_conv.lsa_mm < 0.0);
    assert(bi_conc.lsa_mm > 0.0);
    assert(pcx_flat.lsa_mm < 0.0);
    assert(pcc_flat.lsa_mm > 0.0);

    // Mirror symmetry: the plano-concave and plano-convex flat-first LSA magnitudes must agree.
    const double mirror_err = std::abs(pcc_flat.lsa_mm + pcx_flat.lsa_mm) / std::abs(pcx_flat.lsa_mm);
    assert(mirror_err < 0.02);

    // The diverging element still admits its full ray fan.
    assert(bi_conc.rays_reaching_axis == bi_conc.rays_traced);

    std::cout << "[PASS] Diverging forms: biconcave f=" << bi_conc.focal_length_mm << " mm, LSA="
              << bi_conc.lsa_mm << " mm (converging " << bi_conv.lsa_mm << " mm); plano mirror "
              << pcc_flat.lsa_mm << " vs " << pcx_flat.lsa_mm << " mm (" << (mirror_err * 100.0)
              << "% error)\n";
  }

  // 10. REGRESSION: every shape must report a non-zero, finite LSA. A strongly diverging meniscus
  //     lifts the marginal ray above its launch height on the second surface, so an aperture sized
  //     only from the launch height clipped the ray and collapsed every metric to exactly zero.
  //     A perfect zero on a spherical singlet at f/4 is physically impossible, so it is a bug trap.
  {
    LensShapeConfig base{};
    base.focal_length_mm = 4.20;
    base.f_number = 4.00;
    base.thickness_mm = 1.50;
    for (const auto sc : {LensShapeScenario::BiconvexSymmetric, LensShapeScenario::PlanoconvexCurvedFirst,
                          LensShapeScenario::PlanoconvexFlatFirst, LensShapeScenario::PositiveMeniscus,
                          LensShapeScenario::BiconcaveSymmetric, LensShapeScenario::PlanoconcaveFlatFirst,
                          LensShapeScenario::NegativeMeniscus}) {
      LensShapeConfig c = base;
      c.scenario = sc;
      LensShapeAtlasGhost3DSolver sim(c);
      const auto& s = sim.summary();
      assert(s.all_finite);
      // No spherical singlet is diffraction limited at f/4: a near-zero LSA means the ray was lost.
      assert(std::abs(s.lsa_mm) > 1.0e-4);
      assert(s.strehl_ratio < 0.999);
      assert(s.rays_reaching_axis == s.rays_traced);
    }
    // The negative meniscus is the specific case that used to collapse to zero.
    LensShapeConfig men{};
    men.scenario = LensShapeScenario::NegativeMeniscus;
    men.focal_length_mm = 4.20;
    men.f_number = 4.00;
    LensShapeAtlasGhost3DSolver sim_men(men);
    assert(sim_men.summary().lsa_mm > 0.30);
    std::cout << "[PASS] Every shape keeps a non-zero LSA (negative meniscus "
              << sim_men.summary().lsa_mm << " mm, no clipped marginal ray)\n";
  }

  std::cout << "All Smartphone Lens Shape Atlas & Stray-Light Ghost 3D tests passed!\n";
  return 0;
}
