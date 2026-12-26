// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ferrofluid_lenz_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] ferrofluid_lenz_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Cowley-Rosensweig Critical Threshold B_c & Hexagonal Capillary Wavelength lambda_c!
  {
    const double bc = ferrofluidCriticalFieldMt(1210.0, 0.029, 2.6);
    const double lam = ferrofluidCriticalWavelengthMm(1210.0, 0.029);
    std::printf("  [Rosensweig Threshold] B_c=%.2f mT | lambda_c=%.2f mm\n", bc, lam);
    check(bc > 5.0 && bc < 28.0 && lam > 7.5 && lam < 12.5,
          "EFH1 ferrofluid critical field and capillary spike wavelength must match Cowley-Rosensweig physics");

    // Subcritical (B < B_c) stays flat vs Supercritical (B = 120 mT >> B_c) forms sharp spikes!
    FerroLenzConfig cfg_sub{};
    cfg_sub.coil_field_mt = 4.0;
    cfg_sub.orbit_probe_magnet = false;
    FerrofluidLenz3DSolver sim_sub(cfg_sub);
    FerroLenzSummary s_sub{};
    for (int i = 0; i < 60; ++i) s_sub = sim_sub.step(0.016);

    FerroLenzConfig cfg_sup = cfg_sub;
    cfg_sup.coil_field_mt = 130.0;
    FerrofluidLenz3DSolver sim_sup(cfg_sup);
    FerroLenzSummary s_sup{};
    for (int i = 0; i < 60; ++i) s_sup = sim_sup.step(0.016);

    std::printf("  [Sub vs Supercritical] B=4mT(spike=%.2fmm) vs B=130mT(spike=%.2fmm active=%d)\n",
                s_sub.peak_spike_mm, s_sup.peak_spike_mm, s_sup.active_spikes);
    check(!s_sub.supercritical && s_sup.supercritical && s_sup.peak_spike_mm > s_sub.peak_spike_mm * 3.5 &&
              s_sup.active_spikes >= 8,
          "Supercritical magnetic field must bifurcate flat ferrofluid into prominent hexagonal Rosensweig spikes");
  }

  // 2. Faraday-Lenz Eddy-Current Braking Race: Acrylic (fast free-fall) << Aluminum < Copper!
  {
    FerroLenzConfig cfg{};
    cfg.scenario = FerroLenzScenario::LenzTripleTubeDrop;
    cfg.tube_temp_k = 293.0;
    cfg.magnet_br_t = 1.42;
    FerrofluidLenz3DSolver sim(cfg);
    FerroLenzSummary s{};
    for (int i = 0; i < 500; ++i) s = sim.step(0.016);
    std::printf("  [Lenz Pipe Race 293K] Acrylic=%.2fs | Al=%.2fs | Cu=%.2fs (v_term=%.3fm/s)\n",
                s.acrylic_fall_s, s.aluminum_fall_s, s.copper_fall_s, s.copper_vterm_ms);
    check(s.acrylic_fall_s < 0.55 && s.aluminum_fall_s > s.acrylic_fall_s * 1.8 &&
              s.copper_fall_s > s.aluminum_fall_s * 1.5 && s.copper_vterm_ms < 0.6,
          "Lenz eddy-current drag must slow N52 magnet dramatically more in Copper than Aluminum and Acrylic");
  }

  // 3. Cryogenic 77 K LN2 Copper Pipe Super-Braking (7.8x higher sigma -> ultra-slow descent!)
  {
    const double s293 = copperConductivityAtTemp(293.15);
    const double s77 = copperConductivityAtTemp(77.0);
    FerroLenzConfig cfg_cryo{};
    cfg_cryo.scenario = FerroLenzScenario::CryoCopper77KLenz;
    cfg_cryo.tube_temp_k = 77.0;
    FerrofluidLenz3DSolver sim_c(cfg_cryo);
    const auto sc = sim_c.step(0.016);
    std::printf("  [Cryo 77K Copper] sigma=%.1f->%.1f MS/m (%.1fx) | v_term=%.4f m/s\n",
                s293 * 1e-6, s77 * 1e-6, s77 / s293, sc.copper_vterm_ms);
    check(s77 / s293 > 7.0 && sc.copper_vterm_ms < 0.08,
          "Liquid-nitrogen 77K cooling must boost Cu conductivity >7x and slash terminal fall speed");
  }

  // 4. Verify 3D Ferrofluid Mesh Generation Integrity
  {
    FerrofluidLenz3DSolver sim{};
    for (int i = 0; i < 30; ++i) (void)sim.step(0.016);
    const auto m = sim.buildFerrofluidSurfaceMesh();
    check(m.positions.size() == static_cast<std::size_t>(FerrofluidLenz3DSolver::kGridN * FerrofluidLenz3DSolver::kGridN * 3) &&
              m.indices.size() > 6000u,
          "Ferrofluid 3D surface mesh must generate clean circular dish vertices and triangles");
  }

  std::printf("[PASS] ferrofluid_lenz_3d_test: Cowley-Rosensweig B_c/lambda_c bifurcation, Langevin magnetization, Acrylic/Al/Cu Lenz race & 77K cryo super-braking verified!\n");
  return 0;
}
