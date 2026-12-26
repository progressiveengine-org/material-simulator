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

  // 1. Verify Exact 3-Regime Separation (Ricochet vs Bulge/Spall vs Direct Penetration) on 100 mm RHA!
  {
    ArmorRegimeConfig base{};
    base.projectile = BallisticProjectileKind::ApcbcSteel;
    base.armor = ArmorAlloyKind::Rha300Hb;
    base.thickness_mm = 100.0;
    base.proj_diameter_mm = 75.0;

    // 1a. Steep Obliquity (74 deg) -> MUST RICOCHET!
    ArmorRegimeConfig ric = base;
    ric.impact_speed_ms = 900.0;
    ric.obliquity_deg = 74.0;
    const auto ev_ric = ArmorRegimeTester3DSolver::evaluatePoint(ric);
    check(ev_ric.regime == ArmorImpactRegime::Ricochet && ev_ric.residual_speed_ms > 400.0,
          "74 deg oblique 75mm APCBC on 100mm RHA must classify as RICOCHET with sliding residual velocity");

    // 1b. Moderate Angle (30 deg), Sub-v50 Speed -> MUST BULGE / DENT (or BULGE + SPALL)!
    ArmorRegimeConfig bul = base;
    bul.obliquity_deg = 30.0;
    bul.impact_speed_ms = 620.0;
    const auto ev_bul = ArmorRegimeTester3DSolver::evaluatePoint(bul);
    check((ev_bul.regime == ArmorImpactRegime::BulgeDent || ev_bul.regime == ArmorImpactRegime::BulgeWithSpall) &&
              ev_bul.rear_bulge_mm > 5.0 && ev_bul.residual_speed_ms == 0.0,
          "Sub-v50 620 m/s APCBC on 100mm RHA at 30 deg must BULGE/DENT with zero core residual speed");

    // 1c. High Velocity Above v50 -> MUST DIRECTLY PENETRATE with Recht-Ipson Residual Velocity!
    ArmorRegimeConfig pen = base;
    pen.obliquity_deg = 25.0;
    pen.impact_speed_ms = ev_bul.v50_ballistic_limit_ms * 1.35;
    const auto ev_pen = ArmorRegimeTester3DSolver::evaluatePoint(pen);
    check(ev_pen.regime == ArmorImpactRegime::DirectPenetration &&
              ev_pen.residual_speed_ms > 200.0 && ev_pen.residual_speed_ms < pen.impact_speed_ms,
          "Over-v50 impact must DIRECTLY PENETRATE with physical Recht-Ipson residual speed (0 < v_r < v_0)");

    // 1d. Overmatch Physics Check: Thin Plate (25 mm vs 75 mm caliber, T/D = 0.33) raises critical ricochet angle!
    ArmorRegimeConfig thin = ric;
    thin.thickness_mm = 25.0;
    const auto ev_thin = ArmorRegimeTester3DSolver::evaluatePoint(thin);
    check(ev_thin.ricochet_crit_deg > ev_ric.ricochet_crit_deg + 5.0,
          "3-caliber overmatch (T/D=0.33) must significantly raise critical ricochet angle");
  }

  // 2. Full 24x18 (432-point) Velocity x Obliquity Phase Regime Sweep Must Populate ALL 4 Physical Zones!
  {
    ArmorRegimeConfig cfg{};
    cfg.projectile = BallisticProjectileKind::ApcbcSteel;
    cfg.armor = ArmorAlloyKind::Rha300Hb;
    cfg.thickness_mm = 100.0;
    cfg.proj_diameter_mm = 75.0;
    ArmorRegimeTester3DSolver sim(cfg);
    const auto sw = sim.computeRegimeSweep();
    check(sw.cells.size() == static_cast<std::size_t>(RegimeSweepResult::kNv * RegimeSweepResult::kNa),
          "Sweep grid must contain exact 24x18 = 432 evaluated points");
    check(sw.count_ricochet > 20 && sw.count_bulge > 40 && sw.count_spall > 10 && sw.count_penetration > 40,
          "Phase regime sweep must cleanly partition Ricochet, Bulge/Dent, Bulge+Spall & Direct Penetration zones");
    const std::string sj = sim.sweepJson();
    check(sj.find("\"grid\":\"") != std::string::npos && sj.size() > 450,
          "sweepJson() must serialize compact 432-cell regime grid");
  }

  // 3. Live 3D Time-Stepping & Deformable Dual-Face Armor Mesh Verification Across All 3 Regimes!
  {
    // 3a. Ricochet flight upward
    ArmorRegimeConfig rc{};
    rc.impact_speed_ms = 920.0; rc.obliquity_deg = 74.0; rc.thickness_mm = 100.0; rc.proj_diameter_mm = 75.0;
    ArmorRegimeTester3DSolver s_ric(rc);
    s_ric.fire();
    ArmorRegimeSummary sum_r{};
    for (int i = 0; i < 85; ++i) sum_r = s_ric.step(0.016);
    check(sum_r.impacted && sum_r.proj_y > ArmorRegimeTester3DSolver::kPlateCenterY + 0.35 &&
              sum_r.witness_plates_pierced == 0,
          "Ricochet simulation must deflect projectile upward above target center with 0 witness plates pierced");

    // 3b. Direct Penetration through-bore & witness plate perforation (APFSDS 1650 m/s on 120 mm RHA at 35 deg!)
    ArmorRegimeConfig pc{};
    pc.projectile = BallisticProjectileKind::ApfsdsTungsten;
    pc.armor = ArmorAlloyKind::Rha300Hb;
    pc.impact_speed_ms = 1650.0; pc.obliquity_deg = 35.0; pc.thickness_mm = 120.0; pc.proj_diameter_mm = 26.0;
    ArmorRegimeTester3DSolver s_pen(pc);
    s_pen.fire();
    ArmorRegimeSummary sum_p{};
    for (int i = 0; i < 95; ++i) sum_p = s_pen.step(0.016);
    check(sum_p.impacted && sum_p.predicted_regime == ArmorImpactRegime::DirectPenetration &&
              sum_p.plug_active && sum_p.witness_plates_pierced >= 2,
          "1650 m/s WHA APFSDS perforation must eject armor plug and pierce >= 2 witness plates");
    const auto mesh_p = s_pen.buildDeformedArmorPlateMesh();
    check(!mesh_p.positions.empty() && mesh_p.uvs.size() * 3u == mesh_p.positions.size() * 2u,
          "Deformed dual-face armor mesh must carry synchronized positions and UVs");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildArmorRegimeTester3DPEScene(s_pen);
    for (int v = 0; v < 4; ++v) {
      setArmorRegimeTesterCameraView(pe_sc, v);
      syncArmorRegimeTester3DPEScene(pe_sc, s_pen);
    }
#endif
  }

  std::printf("[PASS] armor_regime_tester_3d_test: Scene 102 Ballistic Armor Regime Tester (Ricochet / Bulge-Spall / Direct Penetration & 432-point Phase Map) verified!\n");
  return 0;
}
