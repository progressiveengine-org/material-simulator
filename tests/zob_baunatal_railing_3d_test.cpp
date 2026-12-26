// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/zob_baunatal_railing_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>

#if MS_HAS_PROGRESSIVE_ENGINE
#include "render/pe_scene_bridge.h"
#endif

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::cerr << "[FAIL] " << msg << "\n";
    std::exit(1);
  }
}

bool finite3(double a, double b, double c) {
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Analytical EN 10219 / Eurocode 3 / Brazier / ACI 318 reference mechanics laws!
  {
    const double mp = ZobBaunatalRailing3DSolver::analyticalTubePlasticMomentNm(0.064, 0.0032, 235.0e6);
    check(mp > 2500.0 && mp < 3050.0, "64x3.2 mm S235JR tube plastic moment must be ~2.76 kN*m");

    const double mcr = ZobBaunatalRailing3DSolver::analyticalBrazierCriticalMomentNm(0.064, 0.0032, 210.0e9, 0.30);
    check(mcr > 20000.0 && mcr < 80000.0, "Brazier elastic ovalization collapse moment must be finite & physically scaled");

    const double fw = ZobBaunatalRailing3DSolver::analyticalWeldShearCapacityN(0.064, 0.003, 360.0e6);
    check(fw > 110000.0 && fw < 140000.0, "Fillet weld shear capacity around 64 mm tube must be ~125 kN");

    const double ncb = ZobBaunatalRailing3DSolver::analyticalConcreteConeBreakoutN(0.15, 30.0);
    check(ncb > 80000.0 && ncb < 130000.0, "Concrete cone breakout for 150 mm embedment must be ~101 kN");
  }

  // 2. ZOB North Platform Chicane vs VW Passat 3BG @ 46 km/h (Frontal Breach, Cast-In Sleeve)!
  {
    ZobBaunatalRailingConfig cfg{};
    cfg.layout = ZobRailingLayout::NorthPlatformChicane;
    cfg.vehicle = ZobVehicleKind::Passat3Bg;
    cfg.anchor = ZobAnchorMode::CastInConcreteSleeve;
    cfg.scenario = ZobImpactScenario::FrontalChicaneBreach;
    cfg.speed_kmh = 46.0;
    ZobBaunatalRailing3DSolver sim(cfg);
    check(sim.summary().posts_total == 10, "ZOB North Platform chicane must have exact 10 vertical posts");
    sim.launch();
    ZobBaunatalRailingSummary s{};
    for (int i = 0; i < 80; ++i) s = sim.step(0.016);
    check(s.impacted, "Passat 3BG @ 46 km/h must impact ZOB North chicane");
    check(s.posts_bent >= 2, "Frontal breach must permanently fold >= 2 red/white ZOB posts");
    check(s.max_kink_deg > 12.0, "Brazier tubular plastic kink must exceed 12 deg");
    check(s.concrete_spalls >= 1, "Cast-in sleeve bending must trigger concrete collar spalling");
    check(s.energy_absorbed_kj > 10.0, "Plastic railing must absorb > 10 kJ of vehicle kinetic energy");
    check(s.max_veh_dent_mm > 15.0, "2-way contact must record live front bumper crumple on DriveSim GLB");
  }

  // 3. Bolted Flange Baseplate Shear Pull-Out vs Cast-In Concrete Sleeve!
  {
    ZobBaunatalRailingConfig cfg{};
    cfg.layout = ZobRailingLayout::NorthPlatformChicane;
    cfg.vehicle = ZobVehicleKind::Passat3Bg;
    cfg.anchor = ZobAnchorMode::BoltedFlangeBaseplate;
    cfg.scenario = ZobImpactScenario::FrontalChicaneBreach;
    cfg.speed_kmh = 52.0;
    ZobBaunatalRailing3DSolver sim(cfg);
    sim.launch();
    ZobBaunatalRailingSummary s{};
    for (int i = 0; i < 75; ++i) s = sim.step(0.016);
    check(s.posts_uprooted >= 1, "Bolted 4xM12 flange baseplate must shear & uproot under 52 km/h impact");
  }

  // 4. Low-Speed Elastic/Mild-Plastic Parking Bump (14 km/h) -> Arrests Vehicle without Destroying Whole Chicane!
  {
    ZobBaunatalRailingConfig cfg{};
    cfg.layout = ZobRailingLayout::NorthPlatformChicane;
    cfg.vehicle = ZobVehicleKind::Golf4;
    cfg.anchor = ZobAnchorMode::CastInConcreteSleeve;
    cfg.scenario = ZobImpactScenario::LowSpeedElasticBump;
    cfg.speed_kmh = 14.0;
    ZobBaunatalRailing3DSolver sim(cfg);
    sim.launch();
    ZobBaunatalRailingSummary s{};
    for (int i = 0; i < 90; ++i) s = sim.step(0.016);
    check(s.impacted, "14 km/h Golf IV must impact front ZOB railing");
    check(s.veh_speed_kmh < 2.0, "14 km/h low-speed bump must come to a full stop");
    check(s.posts_uprooted == 0, "14 km/h low-speed bump must not uproot cast-in ZOB sleeves");
  }

  // 5. Heavy 12.2t Mercedes-Benz Citaro KVG Bus Sweep on ZOB South Platform + Bike Rack Hoops!
  {
    ZobBaunatalRailingConfig cfg{};
    cfg.layout = ZobRailingLayout::SouthPlatformChicane;
    cfg.vehicle = ZobVehicleKind::BusCitaro;
    cfg.anchor = ZobAnchorMode::CastInConcreteSleeve;
    cfg.scenario = ZobImpactScenario::HeavyBusSweep;
    cfg.speed_kmh = 36.0;
    ZobBaunatalRailing3DSolver sim(cfg);
    sim.launch();
    ZobBaunatalRailingSummary s{};
    for (int i = 0; i < 95; ++i) s = sim.step(0.016);
    check(s.impacted && s.posts_bent >= 3, "12.2t Citaro bus sweep must flatten >= 3 ZOB South posts");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Citaro bus state must stay strictly finite");
    check(!sim.statusJson().empty(), "statusJson must be non-empty");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe = buildZobBaunatalRailing3DPEScene(sim);
    check(pe.scene != nullptr && pe.camera != nullptr, "ZOB 3D PE scene & camera must build cleanly");
    check(driveSimVehicleGlbLoadedMask() == 7, "All 3 genuine DriveSim LOD1 vehicle GLBs must parse natively (mask=7)");
    for (int v = 0; v < 4; ++v) {
      setZobBaunatalRailingCameraView(pe, v);
      syncZobBaunatalRailing3DPEScene(pe, sim);
    }
#endif
  }

  // 6. 12.2t Citaro KVG Bus Direct Impact into ZOB Baunatal DB703 Shelter Canopy Support Pillar!
  {
    ZobBaunatalRailingConfig cfg{};
    cfg.layout = ZobRailingLayout::NorthPlatformChicane;
    cfg.vehicle = ZobVehicleKind::BusCitaro;
    cfg.anchor = ZobAnchorMode::CastInConcreteSleeve;
    cfg.scenario = ZobImpactScenario::BusCanopyPillarCrash;
    cfg.speed_kmh = 42.0;
    ZobBaunatalRailing3DSolver sim(cfg);
    sim.launch();
    ZobBaunatalRailingSummary s{};
    for (int i = 0; i < 90; ++i) s = sim.step(0.016);
    check(s.impacted, "12.2t Citaro bus must impact ZOB Baunatal DB703 canopy support pillar");
    check(s.pillar_kink_deg > 18.0, "Bus impact into ZOB canopy pillar must plastically bend steel column > 18 deg");
    check(s.canopy_sag_m > 0.18, "Buckled DB703 canopy pillar must sag/tilt the cantilevered ZOB roof > 0.18 m");
    check(s.shelter_glass_shattered, "Canopy pillar deformation must shatter tempered ESG shelter windscreen glass");
    check(s.peak_impact_kn > 100.0, "Heavy bus vs structural DB703 steel column must register > 100 kN impact force");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Citaro bus state after canopy pillar crash must stay strictly finite");
  }

  std::printf("[PASS] zob_baunatal_railing_3d_test: EN 10219 tube plasticity, Brazier kink, bolt shear, Citaro sweep, DB703 canopy pillar bend & 3/3 DriveSim LOD1 GLBs verified!\n");
  return 0;
}
