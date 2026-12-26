// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/hydrodynamic_ram_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] hydrodynamic_ram_3d_test: %s\n", msg);
    std::exit(1);
  }
}

void verifyMesh(const ms::HramMeshData& m, const char* tag) {
  const std::size_t nv = m.positions.size() / 3u;
  check(nv >= 16u && m.positions.size() == nv * 3u && m.normals.size() == nv * 3u &&
            m.colors.size() == nv * 3u && m.uvs.size() == nv * 2u && !m.indices.empty() &&
            (m.indices.size() % 3u == 0u),
        tag);
  for (std::uint32_t idx : m.indices) {
    check(idx < nv, "HRAM mesh index out of bounds");
  }
}

ms::HramSummary runFullCycle(ms::HydrodynamicRam3DSolver& sim) {
  sim.fire();
  ms::HramSummary s{};
  for (int i = 0; i < 155; ++i) {
    s = sim.step(0.016);
  }
  return s;
}

}  // namespace

int main() {
  using namespace ms;

  // 1. 95% Full Al 2024-T3 Wing Tank: Catastrophic HRAM Hydraulic Blowout!
  HramSummary s_burst{};
  {
    HramConfig c{};
    c.tank = HramTankKind::AlWingTank;
    c.fluid = HramFluidKind::JetA1Fuel;
    c.proj_speed_ms = 1150.0;
    c.proj_caliber_mm = 20.0;
    c.fill_level_pct = 95.0;
    c.wall_thick_mm = 3.5;
    c.cutaway_mode = true;
    HydrodynamicRam3DSolver sim(c);
    s_burst = runFullCycle(sim);
    std::printf(
        "  [Al 95%% HRAM] P_shock=%.0fMPa P_wall_pk=%.1fMPa (burst=%.1f) R_cav=%.0fmm bulge=%.0fmm torn=%d leak=%.1fL/s ruptured=%d\n",
        s_burst.peak_shock_mpa, s_burst.peak_wall_pressure_mpa, s_burst.wall_burst_limit_mpa,
        s_burst.max_cavity_radius_mm, s_burst.rear_bulge_mm, s_burst.torn_rear_cells,
        s_burst.leak_rate_lps, s_burst.rear_wall_ruptured ? 1 : 0);
    check(s_burst.peak_shock_mpa > 200.0 && s_burst.max_cavity_radius_mm > 120.0,
          "Al 95% tank must produce >200 MPa water-hammer shock and >120 mm Rayleigh-Plesset cavity");
    check(s_burst.rear_wall_ruptured && s_burst.torn_rear_cells >= 12 && s_burst.leak_rate_lps > 35.0,
          "Al 95% rigid tank must suffer catastrophic HRAM rear wall blowout & high fuel geyser leak");
    check(!sim.pressureHistory().empty(), "Pressure oscillogram history must be populated");

    verifyMesh(sim.buildWallMesh(false), "Cutaway front wall mesh must be valid");
    verifyMesh(sim.buildWallMesh(true), "Cutaway ruptured rear wall mesh must be valid");
    verifyMesh(sim.buildCavityMesh(), "3D Rayleigh-Plesset cavitation mesh must be valid");
    verifyMesh(sim.buildFluidVolumeMesh(), "Cutaway translucent fluid volume mesh must be valid");
    sim.setCutawayMode(false);
    verifyMesh(sim.buildWallMesh(true), "Full 3D rear wall mesh must be valid");
    sim.setCutawayMode(true);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildHydrodynamicRam3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setHydrodynamicRamCameraView(pe_sc, v);
      syncHydrodynamicRam3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 2. Same Al 2024-T3 Tank at 60% Fill (40% Air Ullage Cushion): Survives HRAM without Blowout!
  {
    HramConfig cu{};
    cu.tank = HramTankKind::AlWingTank;
    cu.fluid = HramFluidKind::JetA1Fuel;
    cu.proj_speed_ms = 1150.0;
    cu.proj_caliber_mm = 20.0;
    cu.fill_level_pct = 60.0;
    cu.wall_thick_mm = 3.5;
    HydrodynamicRam3DSolver sim_u(cu);
    const auto s_u = runFullCycle(sim_u);
    std::printf("  [Al 60%% Ullage] P_wall_pk=%.1fMPa (burst=%.1f) ruptured=%d leak=%.1fL/s\n",
                s_u.peak_wall_pressure_mpa, s_u.wall_burst_limit_mpa, s_u.rear_wall_ruptured ? 1 : 0, s_u.leak_rate_lps);
    check(!s_u.rear_wall_ruptured && s_u.peak_wall_pressure_mpa < s_burst.peak_wall_pressure_mpa * 0.65,
          "40% air ullage cushion must slash hydraulic overpressure and prevent rear wall blowout");
  }

  // 3. Military Self-Sealing Rubber Fuel Tank (95% Full): Compliant Wall Absorbs Pulse + Swelling Rubber Seals Holes!
  {
    HramConfig cs{};
    cs.tank = HramTankKind::SelfSealingRubber;
    cs.fluid = HramFluidKind::JetA1Fuel;
    cs.proj_speed_ms = 1150.0;
    cs.proj_caliber_mm = 20.0;
    cs.fill_level_pct = 95.0;
    cs.wall_thick_mm = 5.0;
    HydrodynamicRam3DSolver sim_s(cs);
    const auto s_s = runFullCycle(sim_s);
    std::printf("  [Self-Sealing Rubber] P_wall_pk=%.1fMPa ruptured=%d seal=%.1f%% hole=%.1fmm leak=%.2fL/s\n",
                s_s.peak_wall_pressure_mpa, s_s.rear_wall_ruptured ? 1 : 0,
                s_s.self_seal_pct, s_s.puncture_hole_mm, s_s.leak_rate_lps);
    check(!s_s.rear_wall_ruptured && s_s.self_seal_pct >= 90.0 && s_s.leak_rate_lps < 0.8,
          "Self-sealing rubber bladder must absorb HRAM without bursting and seal >=90% of puncture leak (<0.8 L/s)");
  }

  // 4. Open-Cell Reticulated Foam-Baffled Tank (95% Full): Damps Entry Shock & Cavitation Radius!
  {
    HramConfig cf{};
    cf.tank = HramTankKind::FoamBaffledTank;
    cf.fluid = HramFluidKind::Water;
    cf.proj_speed_ms = 1150.0;
    cf.proj_caliber_mm = 20.0;
    cf.fill_level_pct = 95.0;
    cf.wall_thick_mm = 3.5;
    HydrodynamicRam3DSolver sim_f(cf);
    const auto s_f = runFullCycle(sim_f);
    std::printf("  [Foam-Baffled Water] P_wall_pk=%.1fMPa R_cav=%.0fmm ruptured=%d\n",
                s_f.peak_wall_pressure_mpa, s_f.max_cavity_radius_mm, s_f.rear_wall_ruptured ? 1 : 0);
    check(!s_f.rear_wall_ruptured && s_f.max_cavity_radius_mm < s_burst.max_cavity_radius_mm * 0.65,
          "Reticulated explosion-suppressant foam must damp cavity radius and prevent hydraulic rupture");
  }

  std::printf("[PASS] hydrodynamic_ram_3d_test: HRAM shock, Rayleigh-Plesset cavity, ullage relief, self-sealing rubber & foam verified!\n");
  return 0;
}
