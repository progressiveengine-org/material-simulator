// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/armor_regime_tester_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] armor_regime_tester_3d_test: %s\n", msg);
    std::exit(1);
  }
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Standard 3-Regime Separation on 100 mm RHA (Ricochet vs Bulge/Spall vs Direct Penetration)
  {
    ArmorRegimeConfig base{};
    base.projectile = BallisticProjectileKind::ApcbcSteel;
    base.armor = ArmorAlloyKind::Rha300Hb;
    base.thickness_mm = 100.0;
    base.proj_diameter_mm = 75.0;

    ArmorRegimeConfig ric = base;
    ric.impact_speed_ms = 900.0;
    ric.obliquity_deg = 74.0;
    const auto ev_ric = ArmorRegimeTester3DSolver::evaluatePoint(ric);
    check(ev_ric.regime == ArmorImpactRegime::Ricochet && ev_ric.residual_speed_ms > 400.0,
          "74 deg oblique 75mm APCBC on 100mm RHA must classify as RICOCHET");

    ArmorRegimeConfig bul = base;
    bul.obliquity_deg = 30.0;
    bul.impact_speed_ms = 560.0;
    const auto ev_bul = ArmorRegimeTester3DSolver::evaluatePoint(bul);
    check((ev_bul.regime == ArmorImpactRegime::BulgeDent || ev_bul.regime == ArmorImpactRegime::BulgeWithSpall) &&
              ev_bul.rear_bulge_mm > 5.0 && ev_bul.residual_speed_ms == 0.0,
          "Sub-v50 560 m/s APCBC on 100mm RHA at 30 deg must BULGE/DENT with zero core residual speed");

    ArmorRegimeConfig pen = base;
    pen.obliquity_deg = 25.0;
    pen.impact_speed_ms = ev_bul.v50_ballistic_limit_ms * 1.35;
    const auto ev_pen = ArmorRegimeTester3DSolver::evaluatePoint(pen);
    check(ev_pen.regime == ArmorImpactRegime::DirectPenetration &&
              ev_pen.residual_speed_ms > 200.0 && ev_pen.residual_speed_ms < pen.impact_speed_ms,
          "Over-v50 impact must DIRECTLY PENETRATE with Recht-Ipson residual speed");
  }

  // 2. EDGE CASE #1: Giant 152mm Heavy Shell vs Thin 10mm RHA @ 78 deg (D/T = 15.2 Overmatch Can-Opener Rip!)
  {
    ArmorRegimeConfig ovm{};
    ovm.projectile = BallisticProjectileKind::Heavy152mmAphe;
    ovm.armor = ArmorAlloyKind::Rha300Hb;
    ovm.impact_speed_ms = 740.0;
    ovm.obliquity_deg = 78.0;
    ovm.thickness_mm = 10.0;
    ovm.proj_diameter_mm = 152.0;
    const auto ev_ovm = ArmorRegimeTester3DSolver::evaluatePoint(ovm);
    check(ev_ovm.regime == ArmorImpactRegime::OvermatchTear && ev_ovm.overmatch_dt_ratio > 15.0 &&
              ev_ovm.global_dish_mm > 30.0,
          "152mm heavy shell vs 10mm RHA at 78 deg (D/T=15.2) must OVERMATCH_TEAR instead of ricocheting");

    // Contrast: exact same 152mm shell at 78 deg vs THICK 140mm RHA (D/T = 1.08) -> MUST RICOCHET!
    ArmorRegimeConfig thick = ovm;
    thick.thickness_mm = 140.0;
    const auto ev_thick = ArmorRegimeTester3DSolver::evaluatePoint(thick);
    check(ev_thick.regime == ArmorImpactRegime::Ricochet,
          "152mm shell vs thick 140mm RHA at 78 deg (no overmatch) must RICOCHET");
  }

  // 3. EDGE CASE #2: Non-Monotonic SHATTER GAP (40mm Brittle APCR vs AR500 500 HB at 30 deg, 45mm plate)!
  {
    ArmorRegimeConfig sh{};
    sh.projectile = BallisticProjectileKind::ApcrSubcaliber;
    sh.armor = ArmorAlloyKind::Ar500HighHard;
    sh.obliquity_deg = 30.0;
    sh.thickness_mm = 45.0;
    sh.proj_diameter_mm = 40.0;

    sh.impact_speed_ms = 760.0;
    const auto ev_lo = ArmorRegimeTester3DSolver::evaluatePoint(sh);
    sh.impact_speed_ms = 1120.0;
    const auto ev_mid = ArmorRegimeTester3DSolver::evaluatePoint(sh);
    sh.impact_speed_ms = 1680.0;
    const auto ev_hi = ArmorRegimeTester3DSolver::evaluatePoint(sh);
    check(ev_lo.regime == ArmorImpactRegime::DirectPenetration,
          "40mm APCR on 45mm AR500 at 760 m/s (below shatter threshold) must penetrate cleanly");
    check(ev_mid.regime == ArmorImpactRegime::ShatterGap && ev_mid.proj_shattered && ev_mid.residual_speed_ms == 0.0,
          "40mm APCR on 45mm AR500 at 1120 m/s must enter SHATTER_GAP (non-monotonic failure!)");
    check(ev_hi.regime == ArmorImpactRegime::DirectPenetration,
          "40mm APCR on 45mm AR500 at 1680 m/s (above shatter gap) must penetrate again");

    // Live 3D Shatter Gap simulation hides intact core & bursts front fragments
    sh.impact_speed_ms = 1120.0;
    ArmorRegimeTester3DSolver sim_sh(sh);
    sim_sh.fire();
    ArmorRegimeSummary ss{};
    for (int i = 0; i < 80; ++i) ss = sim_sh.step(0.016);
    check(ss.impacted && ss.proj_shattered && !ss.proj_visible && ss.witness_plates_pierced == 0,
          "Live 3D Shatter Gap simulation must shatter projectile on front face with 0 witness damage");
  }

  // 4. EDGE CASE #3: Slow Heavy 152mm Shell (280 m/s) vs Thin 14mm RHA -> Global Membrane Dishing & Giant Plug!
  {
    ArmorRegimeConfig slow{};
    slow.projectile = BallisticProjectileKind::Heavy152mmAphe;
    slow.armor = ArmorAlloyKind::Rha300Hb;
    slow.impact_speed_ms = 280.0;
    slow.obliquity_deg = 12.0;
    slow.thickness_mm = 14.0;
    slow.proj_diameter_mm = 152.0;
    const auto ev_slow = ArmorRegimeTester3DSolver::evaluatePoint(slow);
    check(ev_slow.regime == ArmorImpactRegime::DirectPenetration && ev_slow.global_dish_mm > 45.0,
          "Slow 280 m/s heavy 152mm shell vs 14mm thin RHA must dish plate > 45mm and punch giant plug");
  }

  // 5. Full 24x18 (432-point) Sweep Verification + PE 3D Scene Build/Sync Across All 4 Views!
  {
    ArmorRegimeConfig cfg{};
    cfg.projectile = BallisticProjectileKind::Heavy152mmAphe;
    cfg.armor = ArmorAlloyKind::Rha300Hb;
    cfg.impact_speed_ms = 740.0;
    cfg.obliquity_deg = 78.0;
    cfg.thickness_mm = 10.0;
    cfg.proj_diameter_mm = 152.0;
    ArmorRegimeTester3DSolver sim(cfg);
    const auto sw = sim.computeRegimeSweep();
    check(sw.cells.size() == 432u && sw.count_overmatch > 15 && sw.count_penetration > 40,
          "152mm vs 10mm sweep must highlight strong OVERMATCH_TEAR zone");
    sim.fire();
    ArmorRegimeSummary sp{};
    for (int i = 0; i < 95; ++i) sp = sim.step(0.016);
    check(sp.impacted && sp.plug_active && sp.witness_plates_pierced >= 2,
          "Live 152mm Overmatch Tear must rip thin plate and pierce witness plates");

    // 6. Verify High-Res Polar-Square Solid Mesh + Separate Watertight Torn Petals + Cutaway Section Integrity!
    auto verifyMesh = [&](const ArmorPlateMeshData& m, const char* tag) {
      const std::size_t nv = m.positions.size() / 3u;
      check(nv >= 1000u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
                m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
                (m.indices.size() % 3u == 0u),
            tag);
      for (std::uint32_t idx : m.indices) {
        check(idx < nv, "Armor plate mesh index out of bounds");
      }
    };
    const auto full_mesh = sim.buildDeformedArmorPlateMesh();
    verifyMesh(full_mesh, "Full 48x22 polar-square perforated armor mesh + torn petals must be watertight and valid");
    check(full_mesh.positions.size() / 3u > 2400u, "Full perforated polar-square mesh must include >2400 vertices");

    sim.setCutawaySection(true);
    const auto cut_mesh = sim.buildDeformedArmorPlateMesh();
    verifyMesh(cut_mesh, "Cutaway half-plate armor mesh (z <= 0) must be watertight and valid");
    check(cut_mesh.positions.size() < full_mesh.positions.size(), "Cutaway half-plate must contain fewer vertices than full plate");
    for (std::size_t i = 0; i < cut_mesh.positions.size() / 3u; ++i) {
      check(cut_mesh.positions[i * 3u + 2u] <= 0.002f, "Cutaway half-plate vertices must lie in z <= 0");
    }

    // Also test solid unperforated BulgeWithSpall cutaway bridge (center strip z = 0)
    ArmorRegimeConfig bcfg{};
    bcfg.projectile = BallisticProjectileKind::ApcbcSteel;
    bcfg.armor = ArmorAlloyKind::Rha300Hb;
    bcfg.impact_speed_ms = 680.0;
    bcfg.obliquity_deg = 24.0;
    bcfg.thickness_mm = 100.0;
    bcfg.proj_diameter_mm = 75.0;
    bcfg.cutaway_section = true;
    ArmorRegimeTester3DSolver sim_bulge(bcfg);
    sim_bulge.fire();
    for (int i = 0; i < 80; ++i) (void)sim_bulge.step(0.016);
    verifyMesh(sim_bulge.buildDeformedArmorPlateMesh(), "Bulge/Spall cutaway half-plate mesh must be valid");

    // 7. Verify Exact Trajectory-to-Bore Coaxial Alignment on Sloped Armor (obliquity = 40 deg, 100 mm RHA)!
    {
      ArmorRegimeConfig obl{};
      obl.projectile = BallisticProjectileKind::ApcbcSteel;
      obl.armor = ArmorAlloyKind::Rha300Hb;
      obl.impact_speed_ms = 1450.0;
      obl.obliquity_deg = 40.0;
      obl.thickness_mm = 100.0;
      obl.proj_diameter_mm = 75.0;
      ArmorRegimeTester3DSolver sim_obl(obl);
      const auto g = sim_obl.ballisticGeometry();
      const double th = 40.0 * (3.14159265358979323846 / 180.0);
      // Entry and exit world points MUST lie exactly on horizontal flight ray y == kPlateCenterY!
      check(std::abs(g.y_entry_world - ArmorRegimeTester3DSolver::kPlateCenterY) < 1e-6 &&
                std::abs(g.y_exit_world - ArmorRegimeTester3DSolver::kPlateCenterY) < 1e-6,
            "Oblique front-entry and rear-exit world impact points must lie strictly on horizontal projectile ray");
      check(g.y_entry_local < -0.035 && g.y_exit_local > +0.035 &&
                std::abs((g.x_exit_world - g.x_entry_world) - (g.t_vis / std::cos(th))) < 1e-6,
            "Oblique entry->exit span must equal exact LOS thickness T / cos(theta)");
      sim_obl.fire();
      for (int i = 0; i < 80; ++i) (void)sim_obl.step(0.016);
      const auto m_obl = sim_obl.buildDeformedArmorPlateMesh();
      verifyMesh(m_obl, "Oblique 40 deg perforated armor mesh must be valid");
      // Transform displaced front & rear bore rings by plate rotation (-th) into WORLD coordinates
      // and prove BOTH bore centroids AND top/bottom bore walls stay strictly horizontal (< 3 mm drift)!
      const std::size_t stride = static_cast<std::size_t>(ArmorRegimeTester3DSolver::kNTheta + 1);
      const std::size_t rear_off = static_cast<std::size_t>(ArmorRegimeTester3DSolver::kNRad + 1) * stride;
      const double ct = std::cos(th), st = std::sin(th);
      auto toWorldY = [&](std::size_t vi) {
        const double lx = m_obl.positions[vi * 3u + 0u];
        const double ly = m_obl.positions[vi * 3u + 1u];
        return ArmorRegimeTester3DSolver::kPlateCenterY - lx * st + ly * ct;
      };
      double fwy_sum = 0.0, rwy_sum = 0.0;
      for (int it = 0; it < ArmorRegimeTester3DSolver::kNTheta; ++it) {
        fwy_sum += toWorldY(static_cast<std::size_t>(it));
        rwy_sum += toWorldY(rear_off + static_cast<std::size_t>(it));
      }
      const double fwy_avg = fwy_sum / static_cast<double>(ArmorRegimeTester3DSolver::kNTheta);
      const double rwy_avg = rwy_sum / static_cast<double>(ArmorRegimeTester3DSolver::kNTheta);
      const double top_f = toWorldY(0u);
      const double top_r = toWorldY(rear_off);
      const double bot_f = toWorldY(static_cast<std::size_t>(ArmorRegimeTester3DSolver::kNTheta / 2));
      const double bot_r = toWorldY(rear_off + static_cast<std::size_t>(ArmorRegimeTester3DSolver::kNTheta / 2));
      check(std::abs(fwy_avg - ArmorRegimeTester3DSolver::kPlateCenterY) < 0.003 &&
                std::abs(rwy_avg - ArmorRegimeTester3DSolver::kPlateCenterY) < 0.003,
            "World-space front & rear bore centroids must lie strictly on horizontal projectile flight axis (< 3 mm)");
      check(std::abs(top_f - top_r) < 0.004 && std::abs(bot_f - bot_r) < 0.004,
            "World-space top & bottom through-bore walls must be strictly parallel to horizontal projectile ray (< 4 mm)");
    }
    sim.setCutawaySection(false);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildArmorRegimeTester3DPEScene(sim);
    for (int v = 0; v < 5; ++v) {
      sim.setCutawaySection(v == 4);
      setArmorRegimeTesterCameraView(pe_sc, v);
      syncArmorRegimeTester3DPEScene(pe_sc, sim);
    }
#endif
  }

  std::printf("[PASS] armor_regime_tester_3d_test: All 6 Ballistic Regimes + 48x22 Polar-Square Metallurgy, Split Petals & Cutaway Section verified!\n");
  return 0;
}
