// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/spall_liner_rubber_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] spall_liner_rubber_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::SpallLinerMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 100u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) {
    check(idx < nv, "Spall liner mesh index out of bounds");
  }
}

ms::SpallLinerSummary runToCompletion(ms::SpallLinerRubber3DSolver& sim) {
  sim.fire();
  ms::SpallLinerSummary s{};
  for (int i = 0; i < 160; ++i) {
    s = sim.step(0.016);
  }
  return s;
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Bare Steel (No Spall Liner): 0 fragments caught, wide cone strikes crew compartment!
  SpallLinerSummary s_bare{};
  {
    SpallLinerConfig c{};
    c.liner = SpallLinerMaterial::NoneBareSteel;
    c.threat = SpallThreatScenario::ApfsdsPerforation;
    c.impact_severity = 1.0;
    SpallLinerRubber3DSolver sim(c);
    s_bare = runToCompletion(sim);
    const int total_crew_hits = s_bare.crew_hits[0] + s_bare.crew_hits[1] + s_bare.crew_hits[2];
    check(s_bare.fragments_caught == 0 && total_crew_hits >= 15 && s_bare.crew_survival_pct < 55.0,
          "Bare steel interior without spall liner must catch 0 shards and cause heavy crew hits");
  }

  // 2. 35 mm Ballistic Rubber (EPDM/Neoprene): catches >40% of APFSDS spall in live elastic pockets & protects crew!
  SpallLinerSummary s_rubber{};
  {
    SpallLinerConfig c{};
    c.liner = SpallLinerMaterial::BallisticRubber;
    c.threat = SpallThreatScenario::ApfsdsPerforation;
    c.liner_thickness_mm = 35.0;
    c.impact_severity = 1.0;
    c.liner_gap_mm = 30.0;
    SpallLinerRubber3DSolver sim(c);
    s_rubber = runToCompletion(sim);
    std::printf(
        "  [Rubber 35mm APFSDS] caught=%d/%d (%.1f%%) bulge=%.1fmm stretch=%.0f%% ke=%.1fkJ torn=%d cone=%.1f->%.1fdeg surv=%.1f%% (bare=%.1f%%)\n",
        s_rubber.fragments_caught, s_rubber.total_fragments, s_rubber.catch_rate_pct,
        s_rubber.max_membrane_bulge_mm, s_rubber.peak_stretch_pct, s_rubber.ke_absorbed_kj,
        s_rubber.torn_cells, s_bare.bare_cone_half_deg, s_rubber.liner_cone_half_deg,
        s_rubber.crew_survival_pct, s_bare.crew_survival_pct);
    check(s_rubber.fragments_caught >= 30 && s_rubber.catch_rate_pct >= 40.0,
          "35 mm Ballistic Rubber must physically catch >=40% of APFSDS spall fragments");
    check(s_rubber.max_membrane_bulge_mm > 25.0 && s_rubber.ke_absorbed_kj > 5.0 && s_rubber.torn_cells >= 4,
          "Ballistic rubber membrane must deform into >25 mm Mooney-Rivlin pockets, absorb KE & tear central hole");
    check(s_rubber.crew_survival_pct > s_bare.crew_survival_pct + 20.0,
          "Ballistic rubber liner must dramatically improve crew survival over bare steel");
    check(s_rubber.liner_cone_half_deg < s_bare.bare_cone_half_deg * 0.80,
          "Ballistic rubber liner must narrow residual behind-armor exit cone");

    // Verify dynamic 40x40 rubber mesh & armor bulkhead mesh in BOTH full and cutaway (z <= 0) modes!
    verifyMesh(sim.buildRubberLinerMesh(), "Full 3D 40x40 rubber membrane mesh must be valid");
    verifyMesh(sim.buildArmorBulkheadMesh(), "Full 3D armor bulkhead mesh must be valid");
    sim.setCutawayMode(true);
    verifyMesh(sim.buildRubberLinerMesh(), "Cutaway 40x40 rubber membrane mesh must be valid");
    verifyMesh(sim.buildArmorBulkheadMesh(), "Cutaway armor bulkhead mesh must be valid");

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildSpallLinerRubber3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      sim.setCutawayMode(v == 2);
      setSpallLinerRubberCameraView(pe_sc, v);
      syncSpallLinerRubber3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 3. Rubber + Kevlar 29 & UHMWPE Dyneema Composites achieve even stronger spall suppression!
  {
    SpallLinerConfig ck{};
    ck.liner = SpallLinerMaterial::RubberKevlar;
    ck.threat = SpallThreatScenario::ApfsdsPerforation;
    ck.liner_thickness_mm = 35.0;
    SpallLinerRubber3DSolver sim_k(ck);
    const auto s_kev = runToCompletion(sim_k);
    check(s_kev.catch_rate_pct > s_rubber.catch_rate_pct && s_kev.crew_survival_pct >= 68.0,
          "Rubber + Kevlar composite must exceed pure rubber catch rate and protect flanking crew (>=68% survival)");

    SpallLinerConfig cu = ck;
    cu.liner = SpallLinerMaterial::UhmwpeDyneema;
    SpallLinerRubber3DSolver sim_u(cu);
    const auto s_uhm = runToCompletion(sim_u);
    check(s_uhm.catch_rate_pct >= 80.0 && s_uhm.crew_survival_pct >= 72.0,
          "UHMWPE Dyneema spall liner must catch >=80% of APFSDS spall and preserve >=72% crew survival");
  }

  // 4. HESH / Sub-V50 Hopkinson Rear Scabbing (Armor Unperforated!): 35 mm Rubber catches >=75% of scabbing!
  {
    SpallLinerConfig ch{};
    ch.liner = SpallLinerMaterial::BallisticRubber;
    ch.threat = SpallThreatScenario::HeshHopkinsonScab;
    ch.liner_thickness_mm = 35.0;
    SpallLinerRubber3DSolver sim_h(ch);
    const auto s_hesh = runToCompletion(sim_h);
    check(s_hesh.catch_rate_pct >= 75.0 && s_hesh.crew_survival_pct >= 80.0,
          "35 mm Ballistic Rubber must stop >=75% of non-perforating HESH Hopkinson rear scabbing (crew >=80% safe)");
    verifyMesh(sim_h.buildArmorBulkheadMesh(), "Unperforated HESH scabbed armor bulkhead mesh must be valid");
  }

  std::printf("[PASS] spall_liner_rubber_3d_test: bare steel vs 40x40 Mooney-Rivlin rubber, Kevlar, UHMWPE & HESH scabbing verified!\n");
  return 0;
}
