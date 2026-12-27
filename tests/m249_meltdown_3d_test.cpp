// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/m249_meltdown_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] m249_meltdown_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  auto runToBelt = [](M249ScenarioKind sc, SuppressorAlloyKind alloy, double target_rds) {
    M249MeltdownConfig cfg{};
    cfg.scenario = sc;
    cfg.alloy = alloy;
    cfg.target_rounds = target_rds;
    cfg.fire_speed_mul = 4.0;
    M249Meltdown3DSolver sim(cfg);
    M249MeltdownSummary s{};
    for (int i = 0; i < 650; ++i) {
      s = sim.step(0.03);
      if (!s.firing_active) break;
    }
    return s;
  };

  // 1. 750-Round Inconel Suppressed vs Unsuppressed Bare M249 Control:
  //    Suppressed traps heat -> significantly hotter barrel/can, >727 C A_c1 softening, handguard ignition & cantilever barrel droop!
  const auto s_inc = runToBelt(M249ScenarioKind::Inconel700Belt, SuppressorAlloyKind::Inconel718, 750.0);
  const auto s_bare = runToBelt(M249ScenarioKind::BareUnsuppressedRef, SuppressorAlloyKind::NoneBareMuzzle, 750.0);
  std::printf("  [750rd Inconel vs Bare] Inconel(rds=%d Tbar=%.0fC Tcan=%.0fC droop=%.1fmm hgFire=%d) vs Bare(rds=%d Tbar=%.0fC droop=%.1fmm)\n",
              s_inc.rounds_fired, s_inc.barrel_peak_temp_c, s_inc.suppressor_peak_temp_c, s_inc.barrel_droop_mm,
              s_inc.handguard_burning ? 1 : 0, s_bare.rounds_fired, s_bare.barrel_peak_temp_c, s_bare.barrel_droop_mm);
  check(s_inc.rounds_fired >= 640 && s_inc.suppressor_peak_temp_c > 880.0 && s_inc.barrel_peak_temp_c > 760.0 &&
            s_inc.barrel_peak_temp_c > s_bare.barrel_peak_temp_c + 80.0 &&
            s_inc.barrel_droop_mm > s_bare.barrel_droop_mm * 2.0 && s_inc.handguard_burning &&
            s_inc.barrel_yield_pct < 30.0,
        "750-round suppressed M249 must run hotter than bare control, cross 4150 A_c1 softening, ignite handguard and droop >2x more");

  // 2. Metallurgy Failure Hierarchy: Titanium Ti-6Al-4V fails earliest < 17-4PH Stainless < Inconel 718!
  const auto s_ti = runToBelt(M249ScenarioKind::TitaniumSparkCatastrophe, SuppressorAlloyKind::Titanium6Al4V, 750.0);
  const auto s_ss = runToBelt(M249ScenarioKind::SteelCanBlowout, SuppressorAlloyKind::Stainless174PH, 750.0);
  std::printf("  [Alloy Metallurgy Hierarchy] Ti-6Al-4V(rup=%d @ %drd) < 17-4PH(rup=%d @ %drd) < Inconel718(rup=%d @ %drd, maxT=%.0fC)\n",
              s_ti.suppressor_ruptured ? 1 : 0, s_ti.rupture_round,
              s_ss.suppressor_ruptured ? 1 : 0, s_ss.rupture_round,
              s_inc.suppressor_ruptured ? 1 : 0, s_inc.rupture_round, s_inc.suppressor_peak_temp_c);
  check(s_ti.suppressor_ruptured && s_ss.suppressor_ruptured &&
            s_ti.rupture_round > 100 && s_ti.rupture_round < s_ss.rupture_round &&
            (!s_inc.suppressor_ruptured || s_ss.rupture_round < s_inc.rupture_round),
        "Alloy failure order must follow real metallurgy: Ti-6Al-4V < 17-4PH Stainless < Inconel 718");

  // 3. Axial 48-Node Profile & Accuracy/Cook-off Audit
  {
    M249MeltdownConfig cfg{};
    cfg.scenario = M249ScenarioKind::Inconel700Belt;
    cfg.alloy = SuppressorAlloyKind::Inconel718;
    cfg.target_rounds = 750.0;
    cfg.fire_speed_mul = 4.0;
    M249Meltdown3DSolver sim(cfg);
    M249MeltdownSummary s{};
    for (int i = 0; i < 400; ++i) s = sim.step(0.03);
    bool finite_ok = true;
    for (float v : sim.axialRgba32f()) {
      if (!std::isfinite(v)) { finite_ok = false; break; }
    }
    std::printf("  [Accuracy & Cook-Off] rds=%d MOA=%.1f cookoff=%.1fs erosion=%.1f%% finite=%d\n",
                s.rounds_fired, s.dispersion_moa, s.cookoff_time_s, s.baffle_erosion_pct, finite_ok ? 1 : 0);
    check(finite_ok && s.dispersion_moa > 12.0 && s.cookoff_time_s < 10.0 && s.baffle_erosion_pct > 25.0,
          "Sustained rapid-fire meltdown must degrade MOA >12, shorten cook-off <10s and erode blast baffles");
  }

  std::printf("[PASS] m249_meltdown_3d_test: 750-round M249 barrel softening/droop, Ti/17-4PH/Inconel metallurgy hierarchy, handguard ignition & cook-off verified!\n");
  return 0;
}
