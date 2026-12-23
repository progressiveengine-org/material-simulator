// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cstdio>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/manufacturing_fibers_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testMetalMillingAndChipFormation() {
  const auto* al = ms::findSeedMaterial("al_6061_t6");
  const auto* jc_al = ms::findJohnsonCook("al_6061_t6");
  const auto* ti = ms::findSeedMaterial("ti_6al_4v");
  const auto* jc_ti = ms::findJohnsonCook("ti_6al_4v");
  assert(al && jc_al && ti && jc_ti);

  ms::MetalCuttingSpec al_cut;
  al_cut.cutting_speed_m_s = 5.0;
  al_cut.feed_per_tooth_m = 0.00012;
  al_cut.axial_depth_m = 0.003;
  const auto r_al = ms::evaluateMetalCutting(*al, *jc_al, al_cut);

  ms::MetalCuttingSpec ti_cut = al_cut;
  ti_cut.cutting_speed_m_s = 1.5;
  const auto r_ti = ms::evaluateMetalCutting(*ti, *jc_ti, ti_cut);

  // Ti-6Al-4V must exhibit much higher cutting force, hotter shear band, and saw-tooth chip segmentation vs continuous Al
  assert(r_ti.cutting_force_n > 2.5 * r_al.cutting_force_n);
  assert(r_ti.tool_chip_temp_k > r_al.tool_chip_temp_k + 250.0);
  assert(!r_al.serrated_chip);
  assert(r_ti.serrated_chip && r_ti.spark_emission);

  // Simulate dynamic workpiece material removal, HAZ heating, and chip ejection
  ms::MetalMillingWorkpieceSolver mill(*ti, *jc_ti, ti_cut);
  ms::MillingWorkpieceSummary sum{};
  for (int i = 0; i < 30; ++i) sum = mill.step(0.05);
  assert(sum.removed_volume_mm3 > 20.0);
  assert(sum.peak_workpiece_temp_k > 420.0);
  assert(sum.active_chips >= 5);

#if MS_HAS_PROGRESSIVE_ENGINE
  auto pe_mill = ms::buildMillingWorkpiecePEScene(mill);
  assert(pe_mill.scene != nullptr);
  assert(pe_mill.phantom_cutter != nullptr);
  assert(pe_mill.chip_spark_cloud->geometry->position()->count() == mill.chips().size());
#endif

  std::printf("[PASS] Metal Milling & Chips (Al Fc=%.0f N T=%.0f K cont | Ti64 Fc=%.0f N T=%.0f K serrated, removed=%.1f mm^3)\n",
              r_al.cutting_force_n, r_al.tool_chip_temp_k,
              r_ti.cutting_force_n, r_ti.tool_chip_temp_k, sum.removed_volume_mm3);
}

void testPressBrakeCosseratAndPaper() {
  const auto* al = ms::findSeedMaterial("al_6061_t6");
  const auto* ti = ms::findSeedMaterial("ti_6al_4v");
  assert(al && ti);
  ms::PressBrakeSpec pb;
  pb.sheet_thickness_m = 0.002;
  pb.inside_radius_m = 0.006;
  pb.target_angle_deg = 90.0;
  const auto sb_al = ms::evaluatePressBrakeSpringback(*al, pb);
  const auto sb_ti = ms::evaluatePressBrakeSpringback(*ti, pb);
  // High yield / lower modulus titanium springs back much more than aluminum
  assert(sb_ti.springback_angle_deg > sb_al.springback_angle_deg * 1.5);
  assert(sb_ti.required_overbend_deg > 93.0);

  // Standard 12 mm braided rope (EN 892 breaking tension 28 kN) under sudden 250 N load
  ms::CosseratRopeSolver rope(2.0, 0.006, 3.5e9, 28000.0, 16);
  ms::CosseratRopeSummary rs{};
  for (int i = 0; i < 20; ++i) rs = rope.step(0.015, 250.0, 6.28);
  assert(rs.max_sag_m > 0.02 && rs.twist_energy_j > 0.0 && !rs.snapped);

  ms::AnisotropicPaperSpec dry_md;
  dry_md.relative_humidity_pct = 30.0;
  dry_md.tear_direction_deg = 0.0;
  ms::AnisotropicPaperSpec wet_cd = dry_md;
  wet_cd.relative_humidity_pct = 85.0;
  wet_cd.tear_direction_deg = 90.0;
  const auto p_dry = ms::evaluateAnisotropicPaperTear(dry_md);
  const auto p_wet = ms::evaluateAnisotropicPaperTear(wet_cd);
  assert(p_dry.effective_modulus_pa > 3.0 * p_wet.effective_modulus_pa);
  assert(p_wet.permanent_crease_angle_deg > p_dry.permanent_crease_angle_deg);

  std::printf("[PASS] Press Brake / Cosserat Rope / Paper (Ti springback=%.1f deg vs Al=%.1f deg, rope sag=%.3f m, paper E_dry/E_wet=%.2fx)\n",
              sb_ti.springback_angle_deg, sb_al.springback_angle_deg,
              rs.max_sag_m, p_dry.effective_modulus_pa / p_wet.effective_modulus_pa);
}

}  // namespace

int main() {
  testMetalMillingAndChipFormation();
  testPressBrakeCosseratAndPaper();
  return 0;
}
