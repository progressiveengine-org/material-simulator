// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/thermal_ablation_shock_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] thermal_ablation_shock_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::ThermMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 100u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) check(idx < nv, "Thermal slab mesh index out of bounds");
}

ms::ThermSummary runThermal(ms::ThermalAblationShock3DSolver& sim, int steps = 165) {
  sim.ignite();
  ms::ThermSummary s{};
  for (int i = 0; i < steps; ++i) s = sim.step(0.016);
  return s;
}

}  // namespace

int main() {
  using namespace ms;

  // 1. PICA Carbon-Phenolic Re-entry TPS: ablates endothermically >2000 K while keeping hull backface cool!
  {
    ThermConfig c{};
    c.material = ThermMaterialKind::PicaTpsAblator;
    c.heat_flux_mw_m2 = 6.5;
    c.thickness_mm = 32.0;
    c.spot_radius_mm = 95.0;
    ThermalAblationShock3DSolver sim(c);
    const auto s = runThermal(sim);
    std::printf("  [PICA TPS] T_front=%.0fK T_back=%.0fK rec=%.1fmm burned=%d\n",
                s.front_temp_k, s.back_temp_k, s.recession_mm, s.burned_through ? 1 : 0);
    check(s.front_temp_k > 1950.0 && s.recession_mm > 3.0 && !s.burned_through && s.back_temp_k < 460.0,
          "PICA TPS must reach >1950 K, ablate >3 mm without burning through & keep hull backface <460 K");
    verifyMesh(sim.buildThermalSlabMesh(), "Cutaway PICA TPS slab mesh must be valid");
    sim.setCutawayMode(false);
    verifyMesh(sim.buildThermalSlabMesh(), "Full 3D PICA TPS slab mesh must be valid");
    sim.setCutawayMode(true);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildThermalAblationShock3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setThermalAblationShockCameraView(pe_sc, v);
      syncThermalAblationShock3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 2. Silica Aerogel LI-900 Super-Insulator: glowing hot front >1800 K, room-temp backface <330 K!
  {
    ThermConfig ca{};
    ca.material = ThermMaterialKind::SilicaAerogelTile;
    ca.heat_flux_mw_m2 = 6.5;
    ca.thickness_mm = 32.0;
    ThermalAblationShock3DSolver sim_a(ca);
    const auto sa = runThermal(sim_a);
    std::printf("  [Aerogel LI-900] T_front=%.0fK T_back=%.0fK rec=%.1fmm\n",
                sa.front_temp_k, sa.back_temp_k, sa.recession_mm);
    check(sa.front_temp_k > 1800.0 && sa.back_temp_k < 330.0 && sa.recession_mm < 0.1,
          "Silica aerogel tile must glow >1800 K on front while keeping backface near room temperature (<330 K)");
  }

  // 3. Structural Steel under High-Flux Fiber Laser / Thermite (12 mm): rapid conduction & molten burn-through!
  {
    ThermConfig cs{};
    cs.material = ThermMaterialKind::SteelBurnthrough;
    cs.heat_flux_mw_m2 = 11.0;
    cs.thickness_mm = 12.0;
    cs.spot_radius_mm = 85.0;
    ThermalAblationShock3DSolver sim_s(cs);
    const auto ss = runThermal(sim_s);
    std::printf("  [Steel Burn-Through] T_front=%.0fK T_back=%.0fK rec=%.1fmm burned=%d\n",
                ss.front_temp_k, ss.back_temp_k, ss.recession_mm, ss.burned_through ? 1 : 0);
    check(ss.burned_through && ss.back_temp_k > 850.0,
          "12 mm structural steel under 11 MW/m2 laser/thermite must conduct heat rapidly & burn clean through");
    verifyMesh(sim_s.buildThermalSlabMesh(), "Burned-through steel slab mesh with open hole must be valid");
  }

  // 4. Borosilicate Glass / Ceramic Cold Quench Thermal Shock (Hasselman R criterion exceeded -> 3D cracks!)
  {
    ThermConfig cq{};
    cq.material = ThermMaterialKind::GlassThermalShock;
    cq.quench_delta_k = 640.0;
    cq.thickness_mm = 24.0;
    ThermalAblationShock3DSolver sim_q(cq);
    const auto sq = runThermal(sim_q, 90);
    std::printf("  [Thermal Shock Quench] T_front=%.0fK T_back=%.0fK sigma=%.0fMPa ratio=%.2f cracks=%d\n",
                sq.front_temp_k, sq.back_temp_k, sq.thermal_stress_mpa, sq.hasselman_ratio, sq.crack_count);
    check(sq.thermal_shock_cracked && sq.hasselman_ratio >= 1.0 && sq.crack_count >= 50,
          "Cold-water quench on red-hot glass/ceramic must exceed Hasselman criterion and spawn 3D crack network");
  }

  std::printf("[PASS] thermal_ablation_shock_3d_test: 3D Fourier conduction, PICA TPS ablation, Aerogel super-insulation, Steel burn-through & Thermal Shock verified!\n");
  return 0;
}
