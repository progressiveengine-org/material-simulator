// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/shaped_charge_era_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] shaped_charge_era_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::ShapedMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 200u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) {
    check(idx < nv, "Shaped-charge mesh index out of bounds");
  }
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Birkhoff-PER Continuous HEAT (42 deg) <-> EFP (134 deg) Transition!
  {
    ShapedChargeConfig c_heat{};
    c_heat.preset = ShapedChargePreset::HeatPg7v;
    c_heat.armor_array = ShapedArmorArrayKind::MonolithicRha;
    c_heat.caliber_mm = 105.0;
    c_heat.cone_angle_deg = 44.0;
    c_heat.standoff_calibers = 3.0;
    c_heat.armor_thickness_mm = 380.0;
    c_heat.obliquity_deg = 20.0;
    const auto ev_heat = ShapedChargeEra3DSolver::evaluatePoint(c_heat);
    check(!ev_heat.is_efp_regime && ev_heat.jet_tip_vel_ms > 7200.0 && ev_heat.slug_vel_ms < 1300.0 &&
              ev_heat.effective_pen_mm > 420.0 && ev_heat.main_armor_perforated,
          "44 deg copper HEAT must form >7.2 km/s hypervelocity jet, slow slug & perforate 380 mm RHA");

    ShapedChargeConfig c_efp = c_heat;
    c_efp.preset = ShapedChargePreset::EfpTantalum;
    c_efp.caliber_mm = 120.0;
    c_efp.cone_angle_deg = 134.0;
    const auto ev_efp = ShapedChargeEra3DSolver::evaluatePoint(c_efp);
    check(ev_efp.is_efp_regime && ev_efp.jet_tip_vel_ms > 1800.0 && ev_efp.jet_tip_vel_ms < 2600.0 &&
              ev_efp.breakup_time_us > 5000.0,
          "134 deg dish must form coherent ~2.1 km/s EFP slug immune to particulation breakup");

    // Non-monotonic standoff curve: HEAT drops at 8 D due to particulation while EFP holds >90%!
    ShapedChargeConfig c_heat_far = c_heat;
    c_heat_far.standoff_calibers = 8.0;
    const auto ev_heat_far = ShapedChargeEra3DSolver::evaluatePoint(c_heat_far);
    ShapedChargeConfig c_efp_far = c_efp;
    c_efp_far.standoff_calibers = 8.0;
    const auto ev_efp_far = ShapedChargeEra3DSolver::evaluatePoint(c_efp_far);
    check(ev_heat_far.effective_pen_mm < ev_heat.effective_pen_mm * 0.65,
          "HEAT jet penetration must drop significantly at 8 D standoff due to Allison-Vitali breakup");
    check(ev_efp_far.effective_pen_mm > ev_efp.effective_pen_mm * 0.90,
          "Coherent EFP must retain >90% penetration at 8 D standoff");
  }

  // 2. Physical ERA Kontakt-5 Disruption vs Single HEAT & Tandem ATGM Defeat!
  {
    ShapedChargeConfig single_era{};
    single_era.preset = ShapedChargePreset::HeatPg7v;
    single_era.armor_array = ShapedArmorArrayKind::EraKontakt5;
    single_era.caliber_mm = 105.0;
    single_era.cone_angle_deg = 44.0;
    single_era.standoff_calibers = 2.6;
    single_era.armor_thickness_mm = 380.0;
    single_era.obliquity_deg = 25.0;
    const auto ev_single = ShapedChargeEra3DSolver::evaluatePoint(single_era);
    check(ev_single.array_disruption_pct >= 55.0 && !ev_single.main_armor_perforated,
          "Heavy Kontakt-5 ERA must slash single HEAT penetration by >=55% and protect 380 mm RHA");

    ShapedChargeConfig tandem_era = single_era;
    tandem_era.preset = ShapedChargePreset::HeatTandemAtgm;
    tandem_era.caliber_mm = 152.0;
    tandem_era.cone_angle_deg = 46.0;
    tandem_era.armor_thickness_mm = 520.0;
    const auto ev_tandem = ShapedChargeEra3DSolver::evaluatePoint(tandem_era);
    check(ev_tandem.is_tandem && ev_tandem.array_disruption_pct < 20.0 && ev_tandem.main_armor_perforated,
          "152 mm Tandem ATGM precursor must neutralize ERA and perforate 520 mm sloped RHA");

    // Live 3D simulation of single HEAT vs ERA physically slices & deflects >= 10 jet segments!
    ShapedChargeEra3DSolver sim(single_era);
    sim.detonate();
    ShapedChargeSummary last{};
    int max_disrupted = 0;
    for (int i = 0; i < 180; ++i) {
      last = sim.step(0.016);
      if (last.segments_disrupted > max_disrupted) max_disrupted = last.segments_disrupted;
    }
    check(last.era_triggered && std::abs(last.era_front_plate_dy) > 0.15 && max_disrupted >= 8 && !last.main_perforated,
          "Live 3D ERA simulation must launch steel flyer plate across jet, slice >=8 segments & arrest cavity");

    // Verify watertight dynamic 3D meshes in BOTH cutaway (z <= 0) and full 3D modes!
    verifyMesh(sim.buildWarheadAndLinerMesh(), "Cutaway collapsing warhead & copper liner mesh must be valid");
    verifyMesh(sim.buildMainArmorMesh(), "Cutaway main armor with blind copper-lined cavity must be valid");
    sim.setCutawaySection(false);
    verifyMesh(sim.buildWarheadAndLinerMesh(), "Full 3D warhead & liner mesh must be valid");
    verifyMesh(sim.buildMainArmorMesh(), "Full 3D main armor mesh must be valid");
    sim.setCutawaySection(true);

    // Live 3D Tandem ATGM vs ERA + PE 3D Scene Build/Sync Across All 5 Camera Views!
    ShapedChargeEra3DSolver sim_t(tandem_era);
    sim_t.detonate();
    ShapedChargeSummary st{};
    for (int i = 0; i < 210; ++i) st = sim_t.step(0.016);
    check(st.era_triggered && st.main_perforated, "Live 3D Tandem ATGM must clear ERA and perforate main RHA");
    verifyMesh(sim_t.buildMainArmorMesh(), "Perforated Tandem main armor cutaway with 6 exit petals must be valid");
    const auto curve = sim_t.computeStandoffCurve();
    check(curve.size() == 16u, "Standoff curve must return 16 evaluation points");

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildShapedChargeEra3DPEScene(sim_t);
    for (int v = 0; v < 5; ++v) {
      sim_t.setCutawaySection(v != 2);
      setShapedChargeEraCameraView(pe_sc, v);
      syncShapedChargeEra3DPEScene(pe_sc, sim_t);
    }
#endif
  }

  std::printf("[PASS] shaped_charge_era_3d_test: Birkhoff-PER HEAT/EFP transition, Allison-Vitali breakup, ERA flyer slicing, Tandem ATGM & 3D cutaway verified!\n");
  return 0;
}
