// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/air_fluid_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] air_fluid_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Buoyant Thermal Plume: Verify Incompressibility Projection, Upward Lift & Inward Cold Floor Entrainment!
  {
    AirFluidConfig cfg{};
    cfg.scenario = AirFluidScenario::BuoyantPlumeVortices;
    cfg.vorticity_eps = 2.8;
    cfg.crosswind_ms = 0.0;
    AirFluid3DSolver sim(cfg);
    AirFluidSummary s{};
    for (int i = 0; i < 65; ++i) s = sim.step(0.02);
    std::printf("  [Buoyant Plume] peak_v=%.2fm/s vort=%.1f/s div_red=%.1f%% floor_entrain=%.3fm/s puffs=%d\n",
                s.peak_speed_ms, s.peak_vorticity_s, s.div_reduction_pct, s.floor_entrainment_ms, s.active_puffs);
    check(s.peak_speed_ms > 0.8 && s.div_reduction_pct > 75.0 && s.floor_entrainment_ms < -0.02 &&
              s.active_puffs >= 100 && s.streamline_verts > 120,
          "3D Navier-Stokes thermal plume must project divergence, drive upward lift & pull inward floor entrainment draft");
  }

  // 2. A/B Proof: Fedkiw-Stam Vorticity Confinement Preserves Dramatically Higher Enstrophy / Rolling Vortices!
  {
    AirFluidConfig lam{};
    lam.scenario = AirFluidScenario::BuoyantPlumeVortices;
    lam.vorticity_eps = 0.0;
    lam.use_maccormack = false;
    AirFluid3DSolver sim_lam(lam);

    AirFluidConfig turb = lam;
    turb.vorticity_eps = 3.4;
    turb.use_maccormack = true;
    AirFluid3DSolver sim_turb(turb);

    AirFluidSummary s_lam{}, s_turb{};
    for (int i = 0; i < 70; ++i) {
      s_lam = sim_lam.step(0.02);
      s_turb = sim_turb.step(0.02);
    }
    std::printf("  [Vorticity Confinement A/B] Off(vort=%.1f/s enst=%.2f) vs On(vort=%.1f/s enst=%.2f)\n",
                s_lam.peak_vorticity_s, s_lam.mean_enstrophy, s_turb.peak_vorticity_s, s_turb.mean_enstrophy);
    check(s_turb.mean_enstrophy > s_lam.mean_enstrophy * 1.25 && s_turb.peak_vorticity_s > s_lam.peak_vorticity_s,
          "MacCormack + Vorticity Confinement must preserve measurably higher 3D curl & rolling enstrophy");
  }

  // 3. Wind-Tunnel Cylinder Wake & Twin Colliding Smoke Vortex Rings!
  {
    AirFluidConfig wt{};
    wt.scenario = AirFluidScenario::KarmanWindTunnel;
    wt.crosswind_ms = 1.6;
    AirFluid3DSolver sim_wt(wt);
    AirFluidSummary s_wt{};
    for (int i = 0; i < 65; ++i) s_wt = sim_wt.step(0.02);

    AirFluidConfig vr{};
    vr.scenario = AirFluidScenario::VortexRingCannon;
    vr.crosswind_ms = 0.0;
    AirFluid3DSolver sim_vr(vr);
    AirFluidSummary s_vr{};
    for (int i = 0; i < 45; ++i) s_vr = sim_vr.step(0.02);

    std::printf("  [Wind Tunnel] peak_v=%.2fm/s vort=%.1f/s | [Vortex Rings] peak_v=%.2fm/s vort=%.1f/s smoke=%.3f\n",
                s_wt.peak_speed_ms, s_wt.peak_vorticity_s, s_vr.peak_speed_ms, s_vr.peak_vorticity_s, s_vr.total_smoke_mass);
    check(s_wt.peak_vorticity_s > 6.0 && s_vr.peak_vorticity_s > 6.0 && s_vr.total_smoke_mass > 0.02,
          "Wind-tunnel bluff wake and colliding toroidal smoke vortex rings must generate strong 3D vorticity");
  }

  std::printf("[PASS] air_fluid_3d_test: 3D Navier-Stokes SOR projection, MacCormack advection, Fedkiw-Stam vorticity confinement, cold floor entrainment & vortex rings verified!\n");
  return 0;
}
