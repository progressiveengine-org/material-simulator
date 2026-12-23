// SPDX-License-Identifier: AGPL-3.0-only
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"
#include "physics/architecture_3d_solver.h"
#include "physics/cnc_contour_3d_solver.h"
#include "render/pe_scene_bridge.h"

namespace {

void testArchitecture3DSandboxAndCollapse() {
  // 1. 3-Story RC/Masonry Frame on 9 Driven Piles
  ms::ArchSandbox3DConfig cfg;
  cfg.preset = ms::ArchPreset3D::MultiStoryFrame;
  cfg.roof_or_deck_load_kpa = 8.0;
  cfg.seismic_accel_m_s2 = 0.0;
  ms::Architecture3DSolver bldg(cfg);
  const auto s0 = bldg.step(0.016);
  assert(s0.total_elements == 48);  // 9 piles + 3*(9 cols + 4 slabs)
  assert(s0.failed_elements == 0);
  assert(s0.detached_elements == 0);
  assert(s0.min_safety_factor > 1.5);

  // Knock out two adjacent ground-floor columns (ids 9 and 10) -> triggers progressive pancake collapse
  assert(bldg.removeElement(9));
  assert(bldg.removeElement(10));
  ms::ArchSandbox3DSummary s_col{};
  for (int i = 0; i < 45; ++i) {
    s_col = bldg.step(0.02);
  }
  assert(s_col.progressive_collapse_active);
  assert(s_col.detached_elements >= 4);
  assert(s_col.mean_settlement_m > 0.10);

  // 2. Two-Span Bridge on River Piles: washout of central pier drops deck spans
  ms::ArchSandbox3DConfig bcfg;
  bcfg.preset = ms::ArchPreset3D::BridgeOnPiles;
  ms::Architecture3DSolver bridge(bcfg);
  const auto b0 = bridge.step(0.016);
  assert(b0.failed_elements == 0);
  int center_pier_id = -1;
  for (const auto& e : bridge.elements()) {
    if (e.kind == ms::ArchElementKind::ColumnOrPier && std::abs(e.x) < 0.1) {
      center_pier_id = e.id;
      break;
    }
  }
  assert(center_pier_id >= 0);
  assert(bridge.removeElement(center_pier_id));
  ms::ArchSandbox3DSummary b1{};
  for (int i = 0; i < 30; ++i) b1 = bridge.step(0.02);
  assert(b1.detached_elements >= 4);

  // 3. Scots Pine C24 Timber Cabin + zero-copy WASM element buffer
  ms::ArchSandbox3DConfig tcfg;
  tcfg.preset = ms::ArchPreset3D::TimberCabinC24;
  ms::Architecture3DSolver cabin(tcfg);
  std::vector<float> buf(cabin.elements().size() * 8, 0.0f);
  assert(cabin.packElementsForRender(buf.data(), cabin.elements().size()) == cabin.elements().size());

#if MS_HAS_PROGRESSIVE_ENGINE
  auto arch_pe = ms::buildArchitecture3DPEScene(bldg);
  assert(arch_pe.scene != nullptr);
  assert(arch_pe.element_meshes.size() == bldg.elements().size());
  assert(arch_pe.element_meshes[0]->userData.count("safety_factor") == 1);
#endif

  std::printf("[PASS] 3D Architecture Sandbox (3-Story=%zu elems detached=%zu settle=%.2fm | Bridge pier knockout detached=%zu)\n",
              s0.total_elements, s_col.detached_elements, s_col.mean_settlement_m, b1.detached_elements);
}

void testCnc5AxisContourAndLaserCarving() {
  const auto* ti = ms::findSeedMaterial("ti_6al_4v");
  const auto* jc_ti = ms::findJohnsonCook("ti_6al_4v");
  assert(ti && jc_ti);

  // 1. 5-Axis Tilted Swarf Bevel on Ti-6Al-4V
  ms::CncContour3DConfig cfg;
  cfg.preset = ms::CncToolpathPreset::Tilted5AxisBevel;
  cfg.depth_of_cut_m = 0.006;
  cfg.cutting_speed_m_s = 2.4;
  ms::CncContour3DSolver cnc(*ti, *jc_ti, cfg);
  ms::CncContour3DSummary sum{};
  double max_tilt = 0.0;
  for (int i = 0; i < 40; ++i) {
    sum = cnc.step(0.04);
    max_tilt = std::max(max_tilt, std::abs(sum.tool_tilt_x_rad) + std::abs(sum.tool_tilt_z_rad));
  }
  assert(sum.removed_volume_cm3 > 1.5);
  assert(sum.peak_haz_temp_k > 650.0);
  assert(sum.cutting_force_n > 150.0);
  assert(max_tilt > 0.15);

  // 2. Focused 2 kW Fiber Laser Star Cutout
  ms::CncContour3DConfig lcfg = cfg;
  lcfg.preset = ms::CncToolpathPreset::LaserStarCutout;
  ms::CncContour3DSolver laser(*ti, *jc_ti, lcfg);
  ms::CncContour3DSummary lsum{};
  for (int i = 0; i < 30; ++i) lsum = laser.step(0.04);
  assert(lsum.laser_mode);
  assert(lsum.removed_volume_cm3 > 0.4);
  assert(lsum.peak_haz_temp_k > 1200.0);

  // 3. Zero-copy WASM heightfield packing
  const std::size_t cells = static_cast<std::size_t>(cfg.grid_n * cfg.grid_n);
  std::vector<float> hf(cells * 2, 0.0f);
  assert(cnc.packHeightfieldForRender(hf.data(), cells) == cells);

#if MS_HAS_PROGRESSIVE_ENGINE
  auto cnc_pe = ms::buildCncContour3DPEScene(cnc);
  assert(cnc_pe.scene != nullptr);
  assert(cnc_pe.phantom_tool_group != nullptr);
  assert(cnc_pe.phantom_tool_group->children.size() == 5);  // Core + 4 rotating 5-axis flutes
  assert(cnc_pe.workpiece_mesh->geometry->position()->count() > 1000);
#endif

  std::printf("[PASS] 5-Axis Contour CNC & Laser Carving (Ti64 vol=%.2f cm^3 T=%.0fK tilt=%.2frad | Laser T=%.0fK)\n",
              sum.removed_volume_cm3, sum.peak_haz_temp_k, max_tilt, lsum.peak_haz_temp_k);
}

}  // namespace

int main() {
  testArchitecture3DSandboxAndCollapse();
  testCnc5AxisContourAndLaserCarving();
  return 0;
}
