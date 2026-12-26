// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pe_destructible_world.h"
#include "physics/pe_glass_fracture.h"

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
  using namespace pe::physics;

  // 1. Spatial Hash Auto-Sleep & Zero Idle Cost + Streaming Tile Unload + GLB Auto-Classifier!
  {
    DestructibleWorld3D world(4.0);
    for (int i = 0; i < 60; ++i) {
      const std::string tk = (i < 30) ? "tile_west" : "tile_east";
      world.addStvoRoadSign(tk, -60.0 + i * 3.0, 0.0, 12.0, 0.0, SignPlateStyle::YieldTriangle205);
    }
    GlbPropDescriptor glb{};
    glb.tile_key = "tile_east";
    glb.cx = 40.0; glb.cz = 20.0;
    glb.size_x = 5.5; glb.size_y = 3.2; glb.size_z = 2.8;
    glb.has_glass_material = true;
    const int glb_id = world.addFromGlbDescriptor(glb);
    check(glb_id >= 0 && world.objects()[static_cast<std::size_t>(glb_id)].kind == DestructibleKind::ZobCanopyShelter,
          "GLB auto-classifier must classify tall glass-bearing shelter into ZobCanopyShelter");

    check(world.stats().objects_total == 61, "World must track all 61 registered objects");
    check(world.stats().objects_sleeping_intact == 61 && world.stats().objects_awake == 0,
          "All intact objects must start SleepingIntact (0.00 ms CPU)");

    // Step with a far-away vehicle -> ZERO objects may wake up!
    VehicleRigidState far_car{};
    far_car.x = 0.0; far_car.z = -40.0; far_car.vx = 15.0;
    std::vector<VehicleImpactFeedback> fb;
    std::vector<DestructibleContactHit> hits;
    std::vector<DestructibleAudioEvent> audio;
    world.step(0.016, {far_car}, fb, hits, audio);
    check(world.stats().objects_awake == 0 && hits.empty(),
          "Distant vehicle must not wake sleeping roadside objects");

    // Unload tile_east -> cleanly removes 31 objects!
    world.removeTile("tile_east");
    check(world.stats().objects_total == 30, "removeTile('tile_east') must unload exact 31 streamed objects");
  }

  // 2. DriveSim Gameplay Comfort: Passat 3BG @ 54 km/h smoothly breaks through StVO Signs & Bollards!
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::ComfortSignGauntlet;
    cfg.vehicle_kind = 0;  // Passat 3BG
    cfg.speed_kmh = 54.0;
    cfg.breakaway_signs = true;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 110; ++i) s = sim.step(0.016);
    check(s.impacted, "Passat 3BG must hit StVO signs & bollards along Baunatal Proving Street");
    check(s.world_stats.signs_ampels_broken >= 3, "Comfort gauntlet must snap/bend >= 3 signs/bollards/Ampel");
    check(s.veh_speed_kmh > 25.0, "Breakaway StVO signs must let Passat drive smoothly through (> 25 km/h retained!)");
    check(s.world_stats.total_jbeam_hits >= 3, "Unified world must emit DriveSim JBeam CollisionHit records");
    check(s.world_stats.total_audio_events >= 3, "Unified world must emit spatial DestructibleAudioEvent cues");
    check(s.world_stats.objects_sleeping_intact >= 12, "Unstruck street props must remain SleepingIntact (0 ms CPU)");
  }

  // 3. DIN EN 1317 W-Beam Highway Guardrail Glancing Redirect (Passat 3BG @ 72 km/h, 20 deg oblique)!
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::WBeamGuardrailRedirect;
    cfg.vehicle_kind = 0;
    cfg.speed_kmh = 72.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 95; ++i) s = sim.step(0.016);
    check(s.impacted, "Passat 3BG @ 72 km/h must impact EN 1317 W-beam guardrail");
    check(s.veh_z > -4.6, "W-beam tension ribbon must contain & redirect vehicle (not punch through road verge!)");
    check(std::abs(s.redirect_yaw_deg) > 4.0, "W-beam guardrail must visibly yaw-redirect vehicle back toward lane");
    check(s.world_stats.railings_guardrails_bent >= 1, "W-beam guardrail posts must deform plastically");
  }

  // 4. 12.2t Citaro KVG Bus Full Boulevard Rampage: Sign -> Ampel -> ZOB Railing -> DB703 Canopy Collapse!
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::CitaroFullBoulevard;
    cfg.vehicle_kind = 1;  // Bus Citaro LOD1
    cfg.speed_kmh = 52.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 190; ++i) s = sim.step(0.016);
    check(s.world_stats.signs_ampels_broken >= 3, "Citaro boulevard rampage must crush signs & traffic light Ampel");
    check(s.world_stats.railings_guardrails_bent >= 1, "Citaro boulevard rampage must bend ZOB Umlaufsperre railing");
    check(s.world_stats.canopies_damaged >= 1 && s.world_stats.max_pillar_bend_deg > 15.0,
          "Citaro boulevard rampage must bend DB703 ZOB canopy pillar > 15 deg");
    check(s.world_stats.glass_panels_shattered >= 1, "Canopy pillar impact must shatter ESG shelter glass");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Bus pose must remain finite after multi-object chain destruction");
  }

  // 5. Open-World 100-Object Spatial Sleep Stress Benchmark + PE 3D Scene 99 Verification!
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::OpenWorldSleepBenchmark;
    cfg.vehicle_kind = 2;  // Golf IV LOD1
    cfg.speed_kmh = 64.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    check(sim.summary().world_stats.objects_total >= 95, "Open-world stress benchmark must spawn >= 95 streamable props");
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 80; ++i) s = sim.step(0.016);
    check(s.world_stats.objects_sleeping_intact >= 75,
          "Spatial hash grid must keep >= 75 distant open-world objects asleep at 0.00 ms CPU");
    check(!sim.statusJson().empty(), "statusJson must be non-empty");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = ms::buildDestructibleWorld3DPEScene(sim);
    check(pe_sc.scene != nullptr && pe_sc.camera != nullptr, "PE 0.3.0 Scene 99 must build cleanly");
    check(ms::driveSimVehicleGlbLoadedMask() == 7, "All 3 DriveSim LOD1 GLBs must load for Scene 99");
    for (int v = 0; v < 4; ++v) {
      ms::setDestructibleWorldCameraView(pe_sc, v);
      ms::syncDestructibleWorld3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 6. Euro NCAP Roadside Tree Impact -> Trunk Shock, Falling Leafy Branches, Bark/Leaves & PVB Windshield Crack!
  {
    ProvingStreetConfig cfg{};
    cfg.scenario = ProvingStreetScenario::TreeImpactBranchDrop;
    cfg.vehicle_kind = 0;  // Passat 3BG LOD1
    cfg.speed_kmh = 48.0;
    BaunatalProvingStreet3DSolver sim(cfg);
    sim.launch();
    ProvingStreetSummary s{};
    for (int i = 0; i < 110; ++i) s = sim.step(0.016);
    check(s.impacted && s.world_stats.trees_struck >= 1,
          "Passat 3BG @ 48 km/h must impact roadside deciduous tree trunk");
    check(s.world_stats.branches_dropped >= 3,
          "Tree trunk impact shockwave must snap & drop >= 3 leafy branches from canopy crown");
    check(s.windshield_crack_01 > 0.35,
          "High-energy tree crash must trigger laminated PVB windshield spiderweb fracture");
    check(s.veh_speed_kmh < 22.0,
          "Mature 36 cm roadside tree trunk must strongly decelerate 48 km/h passenger car");
    check(finite3(s.veh_x, s.veh_y, s.veh_z), "Car state after tree crash must remain finite");
  }

  // 7. PE 0.3.0 3-Regime VehicleGlassRig (LaminatedPVB RGBA8 + 3D Bow + TemperedESG Door Cubes)
  {
    VehicleGlassRig rig;
    rig.configureVehicle(false, 0.94, 2.35, 1.48, 256, 128);
    std::vector<GlassAudioEvent> g_aud;
    rig.applyVehicleImpact(-0.14, 0.92, -2.20, 0.0, 0.0, 1.0, 13.5, 15000.0,
                           true, false, 0.0, 0.0, -13.5, g_aud);
    auto gs1 = rig.summary();
    check(gs1.windshield_crack_01 > 0.35 && gs1.shattered_esg_panes == 0,
          "Frontal tree hit must crack PVB windshield RGBA8 while keeping side ESG intact");
    check(rig.pane(VehiclePaneId::Windshield).displacePoint(0.42, 0.44) > 0.005,
          "PVB windshield must deform 3D vertices via displacePoint(u, v)");
    rig.applyJBeamDisplacements(0.015, 0.018, 0.0, 0.025, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, g_aud);
    auto gs2 = rig.summary();
    check(gs2.door_fl_shattered && gs2.total_active_cubes >= 150,
          "25 mm driver-door JBeam crush must shatter TemperedESG into >= 150 safety cubes");
  }

  std::printf("[PASS] pe_destructible_world_test: PE 0.3.0 Unified DestructibleWorld3D + 3-Regime VehicleGlassRig (Spatial Sleep, StVO Comfort, W-Beam Redirect, Citaro Boulevard Canopy Collapse, Tree Branch Drop, Dynamic PVB RGBA8 + ESG Cubes, GLB Classifier & 3/3 LOD1 GLBs) verified!\n");
  return 0;
}
