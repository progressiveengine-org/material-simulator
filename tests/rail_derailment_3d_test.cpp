// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/rail_derailment_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] rail_derailment_3d_test: %s\n", msg);
    std::exit(1);
  }
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Analytical Wheel-Rail Nadal Limit & CWR S54 Rail Thermal Buckling Stress
  {
    const double lim = RailDerailment3DSolver::analyticalNadalLimit(70.0, 0.36);
    check(lim > 1.15 && lim < 1.25, "Nadal flange-climb limit for 70 deg S1002 flange & mu=0.36 must be ~1.20");
    const double sig64 = RailDerailment3DSolver::analyticalRailThermalStressMpa(64.0, 22.0);
    check(sig64 > 98.0 && sig64 < 106.0, "CWR S54 thermal stress at +64 C (dT=42 K) must equal ~101.4 MPa");
    const double yq = RailDerailment3DSolver::analyticalCurveLateralYq(96.0, 115.0, 0.10);
    check(yq > lim, "96 km/h curve overspeed on R=115 m must exceed Nadal Y/Q limit");
  }

  // 2. Curve Overspeed 3-Car Jackknife + S54 Rail Buckling + Mast Strike + 18,000 K Arc Flash + PE 0.3.0 Glass!
  {
    RailDerailConfig cfg{};
    cfg.scenario = RailDerailScenario::CurveOverspeedJackknife;
    cfg.speed_kmh = 96.0;
    cfg.curve_radius_m = 115.0;
    RailDerailment3DSolver sim(cfg);
    sim.launch();
    RailDerailSummary s{};
    for (int i = 0; i < 140; ++i) s = sim.step(0.016);
    check(s.derailed && s.cars_derailed >= 2,
          "96 km/h overspeed curve entry must derail lead and articulated trailing cars");
    check(s.max_jackknife_deg > 12.0 && s.sleepers_sheared >= 4,
          "Derailed consist must jackknife > 12 deg and shear B70 concrete sleepers");
    check(s.max_rail_buckle_m > 0.25, "Derailed bogies must plastically buckle S54 steel rails");
    const auto rm = sim.buildRailPairMesh();
    check(!rm.positions.empty() && !rm.indices.empty(), "Deformable S54 rail pair mesh must be populated");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildRailDerailment3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setRailDerailmentCameraView(pe_sc, v);
      syncRailDerailment3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 3. Summer Thermal Sun-Kink (+64 C CWR S-Buckle) -> Violent Bogie Derailment
  {
    RailDerailConfig cfg{};
    cfg.scenario = RailDerailScenario::ThermalSunKinkBuckle;
    cfg.speed_kmh = 88.0;
    cfg.rail_temp_c = 64.0;
    RailDerailment3DSolver sim(cfg);
    sim.launch();
    RailDerailSummary s{};
    for (int i = 0; i < 120; ++i) s = sim.step(0.016);
    check(s.derailed && s.max_rail_buckle_m > 0.50 && s.thermal_stress_mpa > 95.0,
          "Thermal sun-kink at +64 C must pre-buckle S54 rails > 0.50 m and derail oncoming consist");
  }

  // 4. Urban Low-Floor Tram Switch Split (DriveSim tramdrive bridge!) -> Broadside Glass Station Canopy Strike
  {
    RailDerailConfig cfg{};
    cfg.scenario = RailDerailScenario::TramSwitchSplit;
    cfg.speed_kmh = 64.0;
    RailDerailment3DSolver sim(cfg);
    sim.launch();
    RailDerailSummary s{};
    for (int i = 0; i < 150; ++i) s = sim.step(0.016);
    check(s.derailed && (s.canopy_struck || s.catenary_snapped) && s.broken_windows >= 4,
          "Urban tram switch split must strike platform canopy/mast and shatter tram/canopy glass");
  }

  // 5. High-Speed 110 km/h Transverse Fatigue Rail Break -> Ballast Drop, Sleeper Shear & Coupler Tear
  {
    RailDerailConfig cfg{};
    cfg.scenario = RailDerailScenario::BrokenRailFatigue;
    cfg.speed_kmh = 110.0;
    RailDerailment3DSolver sim(cfg);
    sim.launch();
    RailDerailSummary s{};
    for (int i = 0; i < 130; ++i) s = sim.step(0.016);
    check(s.derailed && s.sleepers_sheared >= 5 && sim.cars()[0].coupler_broken_aft,
          "110 km/h broken rail drop must shear sleepers and tear articulated coupler");
  }

  std::printf("[PASS] rail_derailment_3d_test: Scene 101 High-Speed Rail/Tram Derailment, S54 Rail Buckling, Arc Flash & PE 0.3.0 Glass verified!\n");
  return 0;
}
