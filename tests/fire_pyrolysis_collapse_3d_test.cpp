// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/fire_pyrolysis_collapse_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] fire_pyrolysis_collapse_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Exact Eurocode 3 (EN 1993-1-2) Table 3.1 steel thermal degradation curve verification
  {
    const double ky400 = eurocode3SteelKy(400.0);
    const double ky600 = eurocode3SteelKy(600.0);
    const double ky700 = eurocode3SteelKy(700.0);
    const double ke400 = eurocode3SteelKe(400.0);
    const double ke600 = eurocode3SteelKe(600.0);
    std::printf("  [Eurocode 3] k_y(400/600/700C)=%.2f/%.2f/%.2f | k_E(400/600C)=%.2f/%.2f\n",
                ky400, ky600, ky700, ke400, ke600);
    check(std::abs(ky400 - 1.00) < 1e-6 && std::abs(ky600 - 0.47) < 1e-6 &&
              std::abs(ky700 - 0.23) < 1e-6 && std::abs(ke400 - 0.70) < 1e-6 &&
              std::abs(ke600 - 0.31) < 1e-6,
          "Eurocode 3 EN 1993-1-2 retention tables must match exact code values");
  }

  // 2. A/B Proof: Bare Steel Frame collapses rapidly vs 25 mm SFRM Fireproofed Frame survives!
  {
    FireCollapseConfig bare{};
    bare.scenario = FireCollapseScenario::BareSteelWarehouse;
    bare.fire_hrr_mw = 20.0;
    bare.fireproofing_mm = 0.0;
    bare.live_load_ratio = 0.55;
    bare.timelapse_min_per_s = 5.0;
    FirePyrolysisCollapse3DSolver sim_bare(bare);
    FireCollapseSummary s_bare{};
    for (int i = 0; i < 240; ++i) s_bare = sim_bare.step(0.033);

    FireCollapseConfig sfrm = bare;
    sfrm.scenario = FireCollapseScenario::SfrmProtectedFrame;
    sfrm.fireproofing_mm = 25.0;
    FirePyrolysisCollapse3DSolver sim_sfrm(sfrm);
    FireCollapseSummary s_sfrm{};
    for (int i = 0; i < 240; ++i) s_sfrm = sim_sfrm.step(0.033);

    std::printf("  [Bare vs SFRM 25mm @ %.1f min] Bare(T=%.0fC sag=%.0fmm collapsed=%d) vs SFRM(T=%.0fC sag=%.0fmm collapsed=%d)\n",
                s_bare.fire_minutes, s_bare.peak_member_temp_c, s_bare.max_beam_sag_mm,
                s_bare.structural_collapsed ? 1 : 0, s_sfrm.peak_member_temp_c, s_sfrm.max_beam_sag_mm,
                s_sfrm.structural_collapsed ? 1 : 0);
    check(s_bare.structural_collapsed && s_bare.peak_member_temp_c > 580.0 &&
              !s_sfrm.structural_collapsed && s_sfrm.peak_member_temp_c < s_bare.peak_member_temp_c - 180.0,
          "Unprotected steel must reach Eurocode 3 collapse while 25 mm SFRM fireproofing preserves load-bearing frame");
  }

  // 3. Overhead Sprinkler Deluge Suppression Arrests Fire & Saves Bare Steel Structure!
  {
    FireCollapseConfig cfg{};
    cfg.scenario = FireCollapseScenario::BareSteelWarehouse;
    cfg.fire_hrr_mw = 20.0;
    cfg.fireproofing_mm = 0.0;
    cfg.sprinklers_active = true;
    cfg.timelapse_min_per_s = 5.0;
    FirePyrolysisCollapse3DSolver sim(cfg);
    FireCollapseSummary s{};
    for (int i = 0; i < 180; ++i) s = sim.step(0.033);
    std::printf("  [Sprinkler Deluge] T_gas=%.0fC T_steel=%.0fC suppressed=%d collapsed=%d\n",
                s.gas_temp_c, s.peak_member_temp_c, s.fire_suppressed ? 1 : 0, s.structural_collapsed ? 1 : 0);
    check(s.fire_suppressed && !s.structural_collapsed && s.peak_member_temp_c < 180.0,
          "Active overhead sprinkler deluge must quench compartment fire and prevent steel collapse");
  }

  // 4. Concrete Explosive Pore-Steam Spalling + Mass Timber Eurocode 5 Arrhenius Charring!
  {
    FireCollapseConfig c_cfg{};
    c_cfg.scenario = FireCollapseScenario::ConcreteSpallTunnel;
    c_cfg.fire_hrr_mw = 28.0;
    c_cfg.timelapse_min_per_s = 5.0;
    FirePyrolysisCollapse3DSolver sim_c(c_cfg);
    FireCollapseSummary s_c{};
    for (int i = 0; i < 200; ++i) s_c = sim_c.step(0.033);

    FireCollapseConfig t_cfg{};
    t_cfg.scenario = FireCollapseScenario::MassTimberCltFrame;
    t_cfg.fire_hrr_mw = 18.0;
    t_cfg.timelapse_min_per_s = 6.0;
    FirePyrolysisCollapse3DSolver sim_t(t_cfg);
    FireCollapseSummary s_t{};
    for (int i = 0; i < 220; ++i) s_t = sim_t.step(0.033);

    std::printf("  [Concrete Spall] T=%.0fC spall=%.1fmm chunks=%d | [Timber CLT] char=%.1fmm ky=%.1f%%\n",
                s_c.peak_member_temp_c, s_c.max_char_or_spall_mm, s_c.spall_chunks_ejected,
                s_t.max_char_or_spall_mm, s_t.eurocode_ky_pct);
    check(s_c.max_char_or_spall_mm > 15.0 && s_c.spall_chunks_ejected >= 6 &&
              s_t.max_char_or_spall_mm > 20.0 && s_t.eurocode_ky_pct < 75.0,
          "Tunnel fire must trigger concrete spalling and timber Arrhenius charring must reduce load capacity");
  }

  std::printf("[PASS] fire_pyrolysis_collapse_3d_test: Eurocode 3 k_y/k_E tables, bare vs SFRM A/B collapse, sprinkler suppression, concrete spalling & CLT timber charring verified!\n");
  return 0;
}
