// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/liquid_metals_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] liquid_metals_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Gallium (Tm = 29.76 C): Solid at Room Temp (20 C) vs Melts Completely From Human Hand Heat (36.6 C)!
  {
    LiquidMetalsConfig room{};
    room.scenario = LiquidMetalScenario::GalliumHandMelt;
    room.plate_temp_c = 20.0;
    LiquidMetals3DSolver sim_room(room);

    LiquidMetalsConfig hand = room;
    hand.plate_temp_c = 36.6;
    LiquidMetals3DSolver sim_hand(hand);

    LiquidMetalsSummary sr{}, sh{};
    for (int i = 0; i < 160; ++i) {
      sr = sim_room.step(0.03);
      sh = sim_hand.step(0.03);
    }
    std::printf("  [Gallium Room 20C vs Hand 36.6C] Room(T=%.1fC liq=%.1f%%) vs Hand(T=%.1fC liq=%.1f%%)\n",
                sr.metal_temp_c, sr.liquid_fraction_pct, sh.metal_temp_c, sh.liquid_fraction_pct);
    check(sr.liquid_fraction_pct < 1.0 && sh.liquid_fraction_pct > 75.0,
          "Gallium (Tm=29.76 C) must stay 100% solid at 20 C and melt cleanly from 36.6 C hand heat");
  }

  // 2. Mercury (13.53 g/cm3, 486 mN/m): Archimedes Steel Nut Floatation (~58% Draft) & Volume-Conserving Coalescence!
  {
    LiquidMetalsConfig hg{};
    hg.scenario = LiquidMetalScenario::MercuryShatterFloat;
    hg.plate_temp_c = 22.0;
    LiquidMetals3DSolver sim(hg);
    LiquidMetalsSummary s{};
    for (int i = 0; i < 140; ++i) s = sim.step(0.025);
    std::printf("  [Mercury Float & Coalesce] bolt_sub=%.1f%% floating=%d drops=%d merges=%d mass_err=%.3f%%\n",
                s.bolt_submerged_pct, s.bolt_floating ? 1 : 0, s.active_droplets, s.coalesce_events, s.mass_error_pct);
    check(s.bolt_floating && s.bolt_submerged_pct > 40.0 && s.bolt_submerged_pct < 78.0 &&
              s.mass_error_pct < 0.5 && s.active_droplets >= 5,
          "Steel nut must float on dense mercury via Archimedes buoyancy while mercury beads conserve exact volume");
  }

  // 3. Gallium + Aluminum 6061-T6 Liquid Metal Embrittlement (LME): >80% Strength Drop & Brittle Fracture Under 18 N Finger!
  {
    LiquidMetalsConfig lme{};
    lme.scenario = LiquidMetalScenario::GalliumAluminumLME;
    lme.plate_temp_c = 36.6;
    lme.finger_load_n = 18.0;
    LiquidMetals3DSolver sim(lme);
    LiquidMetalsSummary s{};
    for (int i = 0; i < 180; ++i) s = sim.step(0.03);
    std::printf("  [Gallium + Al LME] diff=%.2fmm strength=%.1fMPa(%.1f%%) fractured=%d crumbs=%d\n",
                s.lme_diffusion_mm, s.al_strength_mpa, s.al_strength_pct,
                s.al_beam_fractured ? 1 : 0, s.al_crumb_count);
    check(s.lme_diffusion_mm > 4.0 && s.al_strength_pct < 20.0 && s.al_beam_fractured && s.al_crumb_count >= 16,
          "Gallium grain-boundary diffusion must collapse Al 6061-T6 strength >80% and cause brittle fracture under finger load");
  }

  // 4. Four-Metal Melt Race (Hg -38.8 C | Golden Cs 28.5 C | Ga 29.76 C | Field's Metal 62 C)!
  {
    auto runAtTemp = [](double temp_c) {
      LiquidMetalsConfig cfg{};
      cfg.scenario = LiquidMetalScenario::FourMetalMeltRace;
      cfg.plate_temp_c = temp_c;
      LiquidMetals3DSolver sim(cfg);
      LiquidMetalsSummary s{};
      for (int i = 0; i < 220; ++i) s = sim.step(0.03);
      return s.melted_metal_count;
    };
    const int m20 = runAtTemp(20.0);
    const int m37 = runAtTemp(36.6);
    const int m75 = runAtTemp(75.0);
    std::printf("  [4-Metal Melt Race] 20C=%d/4 melted | 36.6C(Palm)=%d/4 melted | 75C(HotTea)=%d/4 melted\n", m20, m37, m75);
    check(m20 == 1 && m37 == 3 && m75 == 4,
          "20C must melt only Hg (1/4), 36.6C palm heat must melt Hg+Cs+Ga (3/4), and 75C tea must melt all 4 including Field's Metal (4/4)");
  }

  // 5. Native Ga2O3 Oxide Skin Metallic Film Trail on Warm Palm (Air O2) vs Zero-Trail HCl Wash & Bare Mercury!
  {
    LiquidMetalsConfig air{};
    air.scenario = LiquidMetalScenario::OxideFilmTrail;
    air.plate_temp_c = 36.6;
    air.oxide_skin_enabled = true;
    LiquidMetals3DSolver sim_air(air);

    LiquidMetalsConfig hcl = air;
    hcl.oxide_skin_enabled = false;
    LiquidMetals3DSolver sim_hcl(hcl);

    LiquidMetalsSummary sa{}, sh{};
    for (int i = 0; i < 140; ++i) {
      sa = sim_air.step(0.025);
      sh = sim_hcl.step(0.025);
    }
    std::printf("  [Ga2O3 Palm Film Trail] Air(film=%.1fnm area=%.2fcm2 rec=%.0fdeg Hg=%.1fnm) vs HCl(film=%.1fnm area=%.2fcm2 rec=%.0fdeg)\n",
                sa.oxide_film_nm, sa.stained_area_cm2, sa.receding_angle_deg, sa.hg_trail_nm,
                sh.oxide_film_nm, sh.stained_area_cm2, sh.receding_angle_deg);
    check(sa.oxide_film_nm > 10.0 && sa.stained_area_cm2 > 3.0 && sa.receding_angle_deg < 55.0 &&
              sa.hg_trail_nm < 0.01 && sh.oxide_film_nm < 0.5 && sh.receding_angle_deg > 135.0,
          "Gallium in air must deposit a persistent metallic Ga2O3 palm film trail with low receding angle while HCl & Mercury leave zero film");
  }

  std::printf("[PASS] liquid_metals_3d_test: Gallium hand-melting Stefan plateau, Mercury Archimedes steel float & volume-conserving coalescence, Ga+Al LME brittle fracture, 4-metal race & Ga2O3 palm oxide-film trail verified!\n");
  return 0;
}
