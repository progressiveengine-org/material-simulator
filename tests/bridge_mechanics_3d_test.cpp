// SPDX-License-Identifier: AGPL-3.0-only
// Native C++26 Verification Test for Multi-Type 3D Bridge Structural Mechanics Solver:
//   - All 10 iconic bridge structural types (Beam, Warren, Pratt, Howe, Stone Arch,
//     Tied-Arch, Cantilever, Suspension, Cable-Stayed, Floating Pontoon)
//   - All 6 structural materials (Steel, Concrete, Timber, Stone Masonry, Cast Iron, CFRP)
//   - Tension vs Compression force paths, Euler buckling, Archimedes pontoon draft,
//     interactive member knockout, progressive overload collapse, and 53/53 V&V 3.0+!

#include <cassert>
#include <cmath>
#include <cstdio>

#include "physics/bridge_mechanics_3d_solver.h"
#include "physics/vv_benchmark_suite.h"

int main() {
  // 1. Verify all 10 iconic bridge structural types construct valid 3D trusses/frames & step cleanly
  const ms::BridgeArchType all_types[10] = {
      ms::BridgeArchType::BeamBoxGirder,
      ms::BridgeArchType::WarrenTruss,
      ms::BridgeArchType::PrattTruss,
      ms::BridgeArchType::HoweTruss,
      ms::BridgeArchType::StoneMasonryArch,
      ms::BridgeArchType::TiedArchBowstring,
      ms::BridgeArchType::CantileverTruss,
      ms::BridgeArchType::SuspensionCatenary,
      ms::BridgeArchType::CableStayedFan,
      ms::BridgeArchType::FloatingPontoon,
  };

  for (ms::BridgeArchType bt : all_types) {
    ms::BridgeMechanicsConfig cfg{};
    cfg.type = bt;
    cfg.material = (bt == ms::BridgeArchType::StoneMasonryArch)
                       ? ms::BridgeMaterialKind::StoneMasonry
                       : (bt == ms::BridgeArchType::HoweTruss
                              ? ms::BridgeMaterialKind::GlulamTimber
                              : ms::BridgeMaterialKind::StructuralSteel);
    cfg.scenario = ms::BridgeLoadScenario::MovingConvoy;
    cfg.span_m = 48.0;
    cfg.live_load_tons = 65.0;

    ms::BridgeMechanics3DSolver sol(cfg);
    ms::BridgeMechanicsSummary s{};
    for (int k = 0; k < 15; ++k) s = sol.step(0.02);

    assert(s.node_count >= 20);
    assert(s.member_count >= 35);
    assert(std::isfinite(s.max_tension_mpa) && std::isfinite(s.max_compression_mpa));
    assert(std::isfinite(s.max_deflection_mm) && s.max_deflection_mm >= 0.0);
    assert(s.total_mass_tons > 10.0);
    assert(sol.statusJson().find("\"mems\"") != std::string::npos);

    std::printf("[BRIDGE 3D] %-32s | nodes=%2d mems=%3d T=%2d C=%2d def=%.1fmm SF=%.2f (%s)\n",
                ms::bridgeArchTypeLabel(bt), s.node_count, s.member_count,
                s.tension_members, s.compression_members, s.max_deflection_mm,
                s.min_safety_factor, s.failure_mode.c_str());
  }

  // 2. Verify Suspension Bridge main cable tension & Floating Pontoon Archimedes draft
  {
    ms::BridgeMechanicsConfig scfg{};
    scfg.type = ms::BridgeArchType::SuspensionCatenary;
    scfg.span_m = 64.0;
    ms::BridgeMechanics3DSolver susp(scfg);
    const auto s = susp.step(0.02);
    assert(s.cable_horiz_tension_kn > 200.0);

    ms::BridgeMechanicsConfig pcfg{};
    pcfg.type = ms::BridgeArchType::FloatingPontoon;
    pcfg.live_load_tons = 80.0;
    ms::BridgeMechanics3DSolver pont(pcfg);
    ms::BridgeMechanicsSummary ps{};
    for (int k = 0; k < 20; ++k) ps = pont.step(0.02);
    assert(ps.pontoon_draft_mm > 150.0);
  }

  // 3. Interactive member knockout & progressive overload collapse
  {
    ms::BridgeMechanicsConfig cfg{};
    cfg.type = ms::BridgeArchType::WarrenTruss;
    cfg.material = ms::BridgeMaterialKind::GlulamTimber;
    cfg.scenario = ms::BridgeLoadScenario::OverloadRamp;
    cfg.live_load_tons = 220.0;
    cfg.hazard_intensity = 1.4;
    ms::BridgeMechanics3DSolver sol(cfg);
    const int cut_id = sol.severCriticalMember();
    assert(cut_id >= 0);
    ms::BridgeMechanicsSummary s{};
    for (int k = 0; k < 35; ++k) s = sol.step(0.025);
    assert(s.broken_members >= 1);
  }

  // 3b. REGRESSION: Full demolition of Box-Girder Bridge -> ZERO phantom floating deck/vehicles, SF == 0.0!
  {
    ms::BridgeMechanicsConfig cfg{};
    cfg.type = ms::BridgeArchType::BeamBoxGirder;
    cfg.material = ms::BridgeMaterialKind::StructuralSteel;
    cfg.scenario = ms::BridgeLoadScenario::MovingConvoy;
    cfg.span_m = 24.0;
    cfg.live_load_tons = 65.0;
    ms::BridgeMechanics3DSolver sol(cfg);
    // Sever EVERY single member (100% demolition!)
    int cuts = 0;
    while (sol.severCriticalMember() >= 0) ++cuts;
    assert(cuts == static_cast<int>(sol.members().size()));
    ms::BridgeMechanicsSummary s{};
    for (int k = 0; k < 120; ++k) s = sol.step(0.03);  // 3.6 s of free fall into river
    assert(s.collapsed);
    assert(s.broken_members == s.member_count);
    assert(s.min_safety_factor == 0.0);
    assert(s.total_mass_tons < 0.01);
    assert(s.fundamental_freq_hz == 0.0);
    // Interior deck nodes MUST drop all the way to canyon floor (no phantom Laplacian levitation!)
    assert(s.max_deflection_mm > 8000.0);
    // Every vehicle over the destroyed span MUST fall into the river (no flying trucks!)
    int fallen_trucks = 0;
    for (const auto& v : sol.vehicles()) {
      if (v.fallen && v.y < -5.5) ++fallen_trucks;
    }
    assert(fallen_trucks >= 1);
    assert(sol.deckChunks().size() >= 2u);
    std::printf("[REGRESSION] Full Box-Girder Demolition OK | cuts=%d/%d defl=%.0fmm SF=%.2f fallen=%d chunks=%zu (%s)\n",
                s.broken_members, s.member_count, s.max_deflection_mm, s.min_safety_factor,
                fallen_trucks, sol.deckChunks().size(), s.failure_mode.c_str());
  }

  // 3c. REGRESSION: Changing live vehicle weight / hazard MUST NOT reset bridge damage!
  {
    ms::BridgeMechanicsConfig cfg{};
    cfg.type = ms::BridgeArchType::WarrenTruss;
    cfg.material = ms::BridgeMaterialKind::StructuralSteel;
    cfg.scenario = ms::BridgeLoadScenario::MovingConvoy;
    cfg.live_load_tons = 40.0;
    ms::BridgeMechanics3DSolver sol(cfg);
    (void)sol.severCriticalMember();
    (void)sol.severCriticalMember();
    const auto before = sol.step(0.02);
    assert(before.broken_members >= 2);
    sol.setLiveLoads(ms::BridgeLoadScenario::MovingConvoy, 240.0, 0.9);
    const auto after = sol.step(0.02);
    assert(after.broken_members >= before.broken_members);
    assert(!sol.vehicles().empty() && std::abs(sol.vehicles()[0].mass_tons - 240.0) < 0.01);
  }

  // 3d. Bridges 2.0 (Material Simulator 6.0): 6-DOF Tumbling Debris, Custom Designer, .msbridge.json,
  //     4-Car 240t Freight Train, Timoshenko Plastic Hinges M_p, and 2-Way FSI FloodIceScour!
  {
    ms::BridgeMechanicsConfig cfg{};
    cfg.type = ms::BridgeArchType::CustomDesigner;
    cfg.material = ms::BridgeMaterialKind::StructuralSteel;
    cfg.scenario = ms::BridgeLoadScenario::FloodIceScour;
    cfg.vehicle_kind = 2;  // 4-Car 240t Freight Train
    cfg.live_load_tons = 240.0;
    cfg.hazard_intensity = 1.45;
    ms::BridgeMechanics3DSolver sol(cfg);
    assert(sol.vehicles().size() == 4u);
    assert(!sol.riverFloes().empty());
    const int before_mems = static_cast<int>(sol.members().size());
    assert(sol.addCustomReinforcement(0) > 0);  // Add river pier
    assert(sol.addCustomReinforcement(1) > 0);  // Add overhead arch rib
    assert(static_cast<int>(sol.members().size()) > before_mems);
    const std::string json = sol.exportBridgeJson();
    assert(json.find("msbridge-6.0") != std::string::npos);
    assert(sol.importBridgeJson(json));

    (void)sol.severCriticalMember();
    (void)sol.severCriticalMember();
    ms::BridgeMechanicsSummary s{};
    for (int k = 0; k < 25; ++k) s = sol.step(0.03);
    assert(sol.debris().size() >= 4u);
    assert(s.pier_scour_depth_m > 0.0);
    assert(s.max_moment_knm > 0.0);
    std::printf("[BRIDGES 2.0] Custom+Train+Flood OK | debris=%zu splashes=%zu scour=%.2fm maxM=%.1fkNm\n",
                sol.debris().size(), sol.splashes().size(), s.pier_scour_depth_m, s.max_moment_knm);
  }

  // 3e. Bridges 4.0: Elastic Whipping Snapped Cables, River Impact Ripples & Physical 24 m Barge Pier-Ramming!
  {
    ms::BridgeMechanicsConfig scfg{};
    scfg.type = ms::BridgeArchType::SuspensionCatenary;
    scfg.material = ms::BridgeMaterialKind::StructuralSteel;
    scfg.scenario = ms::BridgeLoadScenario::CableMemberSnap;
    scfg.span_m = 64.0;
    scfg.live_load_tons = 120.0;
    ms::BridgeMechanics3DSolver susp(scfg);
    for (int k = 0; k < 45; ++k) (void)susp.step(0.03);
    assert(susp.whipCables().size() >= 2u);
    const auto wmesh = susp.buildWhippingCablesMesh();
    assert(!wmesh.positions.empty() && !wmesh.indices.empty());

    ms::BridgeMechanicsConfig bcfg{};
    bcfg.type = ms::BridgeArchType::BeamBoxGirder;
    bcfg.material = ms::BridgeMaterialKind::ReinforcedConcrete;
    bcfg.scenario = ms::BridgeLoadScenario::ShipPierImpact;
    bcfg.span_m = 56.0;
    bcfg.live_load_tons = 80.0;
    bcfg.hazard_intensity = 1.4;
    ms::BridgeMechanics3DSolver barge_sol(bcfg);
    ms::BridgeMechanicsSummary bs{};
    for (int k = 0; k < 70; ++k) bs = barge_sol.step(0.03);
    assert(barge_sol.bargeActive());
    assert(barge_sol.bargeZ() > -20.0);
    assert(bs.broken_members >= 1);
    assert(!barge_sol.waterRipples().empty() || bs.splash_count >= 1);
    std::printf("[BRIDGES 4.0] WhipCables=%zu (tris=%zu) | BargeImpact brk=%d rip=%zu z=%.1fm yaw=%.2f\n",
                susp.whipCables().size(), wmesh.indices.size() / 3,
                bs.broken_members, barge_sol.waterRipples().size(),
                barge_sol.bargeZ(), barge_sol.bargeYaw());

    // Regression: 60 m Steel Cable-Stayed Bridge MUST carry an 80t Semi-Truck intact without spontaneous fracture!
    ms::BridgeMechanicsConfig ccfg{};
    ccfg.type = ms::BridgeArchType::CableStayedFan;
    ccfg.material = ms::BridgeMaterialKind::StructuralSteel;
    ccfg.scenario = ms::BridgeLoadScenario::MovingConvoy;
    ccfg.vehicle_kind = 1;
    ccfg.span_m = 60.0;
    ccfg.live_load_tons = 80.0;
    ms::BridgeMechanics3DSolver cs_sol(ccfg);
    ms::BridgeMechanicsSummary cs{};
    for (int k = 0; k < 90; ++k) cs = cs_sol.step(0.03);
    std::printf("[BRIDGES 4.0] CableStayed 60m+80tSemi | brk=%d col=%d SF=%.2f T=%.1f C=%.1f defl=%.1fmm\n",
                cs.broken_members, cs.collapsed ? 1 : 0, cs.min_safety_factor,
                cs.max_tension_mpa, cs.max_compression_mpa, cs.max_deflection_mm);
    assert(!cs.collapsed && cs.broken_members == 0);
  }

  // 4. Verify 75/75 Experimental & Analytical V&V 4.0 benchmarks (including VV-51..VV-75)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[V&V 4.0 Bridges+] %d/%d PASSED | mean_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.mean_rel_error_pct);
    assert(vv.total_benchmarks >= 75);
    assert(vv.all_passed);
  }

  std::printf("ALL Multi-Type 3D Bridge 2.0 (11 Types + Debris + Train + Flood + 75/75 V&V) tests PASSED.\n");
  return 0;
}
