// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/deep_armor_penetration_3d_solver.h"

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

  // 1. Analytical Alekseevskii-Tate hydrodynamic velocity verification!
  {
    const double u_du = DeepArmorPenetration3DSolver::analyticalTateHydrodynamicVelocity(
        1750.0, 18600.0, 7850.0, 1.6e9, 4.2e9);
    check(u_du > 900.0 && u_du < 985.0, "DU APFSDS Tate velocity into RHA must be ~942 m/s");
    // Exact Tate equation balance: 0.5*rho_p*(v-u)^2 + Y_p == 0.5*rho_t*u^2 + R_t
    const double lhs = 0.5 * 18600.0 * (1750.0 - u_du) * (1750.0 - u_du) + 1.6e9;
    const double rhs = 0.5 * 7850.0 * u_du * u_du + 4.2e9;
    check(std::abs(lhs - rhs) / lhs < 1e-4, "Alekseevskii-Tate pressure equilibrium must match < 0.01%");

    const double u_cu = DeepArmorPenetration3DSolver::analyticalTateHydrodynamicVelocity(
        8200.0, 8960.0, 7850.0, 0.25e9, 4.2e9);
    check(u_cu > 4000.0 && u_cu < 4350.0, "Copper HEAT jet Tate velocity must be ~4186 m/s");

    const double u_zero = DeepArmorPenetration3DSolver::analyticalTateHydrodynamicVelocity(
        200.0, 7850.0, 7850.0, 0.8e9, 4.2e9);
    check(u_zero == 0.0, "Sub-threshold velocity must yield zero hydrodynamic penetration");
  }

  // 2. Analytical Lanz-Odermatt, Birkhoff jet, Hopkinson spall & Recht-Ipson laws!
  {
    const double lo_mm = DeepArmorPenetration3DSolver::analyticalLanzOdermattMm(
        640.0, 24.0, 18600.0, 1750.0, 0.0, 300.0);
    check(lo_mm > 560.0 && lo_mm < 780.0, "Lanz-Odermatt 120mm DM53/M829A4 RHA penetration must be ~620-720 mm");
    const double vj = DeepArmorPenetration3DSolver::analyticalBirkhoffJetVelocity(2400.0, 30.0);
    check(vj > 8000.0 && vj < 9800.0, "Birkhoff copper liner collapse jet velocity must be ~8950 m/s");
    const double sp_mm = DeepArmorPenetration3DSolver::analyticalHopkinsonSpallThicknessMm(80.0, 2.2, 6.5);
    check(sp_mm > 10.0 && sp_mm < 20.0, "Hopkinson scab thickness must be ~13.5 mm");
    const double vr = DeepArmorPenetration3DSolver::analyticalRechtIpsonResidualMs(1000.0, 600.0, 0.88);
    check(std::abs(vr - 704.0) < 1.0, "Recht-Ipson residual velocity must equal 0.88 * 800 = 704 m/s");
  }

  // 3. Modern MBT Composite (Kontakt-5 ERA + SiC + NERA + RHA + Kevlar) vs 120 mm DM53 APFSDS @ 25 deg
  {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = DeepArmorPreset::ModernMbtChobhamEra;
    cfg.projectile = DeepProjectileKind::Apfsds120Dm53;
    cfg.obliquity_deg = 25.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    DeepArmorPenetrationSummary s{};
    for (int i = 0; i < 60; ++i) s = sim.step(15.0);
    check(s.impacted, "120mm APFSDS must impact MBT composite stack");
    check(s.era_detonated, "Kontakt-5 ERA must detonate upon APFSDS impact");
    check(s.perforated, "120mm DM53 APFSDS @ 25 deg must perforate 404mm composite stack");
    check(s.proj_len_current_mm < s.proj_len_initial_mm * 0.55, "APFSDS rod must visibly erode via Tate ODE");
    check(s.peak_temp_k > 1400.0, "Adiabatic shear bore wall temperature must exceed 1400 K");
    check(s.spall_fragments > 20, "Perforation must emit spall fragments & ERA flyer plates");
    check(s.witness_hits > 0, "Spall/plug/rod must register live impact marks on rear witness bulkhead");
  }

  // 4. Kontakt-5 ERA + NERA Defeats Single 105 mm HEAT Shaped-Charge Jet vs Bare 180 mm RHA Perforation!
  {
    DeepArmorPenetrationConfig cfg_mbt{};
    cfg_mbt.armor = DeepArmorPreset::ModernMbtChobhamEra;
    cfg_mbt.projectile = DeepProjectileKind::Heat105Shaped;
    cfg_mbt.obliquity_deg = 25.0;
    DeepArmorPenetration3DSolver sim_mbt(cfg_mbt);
    sim_mbt.fire();
    DeepArmorPenetrationSummary s_mbt{};
    for (int i = 0; i < 30; ++i) s_mbt = sim_mbt.step(10.0);
    check(s_mbt.era_detonated && s_mbt.stopped && !s_mbt.perforated,
          "Kontakt-5 ERA + composite stack must defeat single 105mm HEAT jet");

    DeepArmorPenetrationConfig cfg_rha{};
    cfg_rha.armor = DeepArmorPreset::MonolithicRhaThick;
    cfg_rha.projectile = DeepProjectileKind::Heat105Shaped;
    cfg_rha.obliquity_deg = 0.0;
    DeepArmorPenetration3DSolver sim_rha(cfg_rha);
    sim_rha.fire();
    DeepArmorPenetrationSummary s_rha{};
    for (int i = 0; i < 30; ++i) s_rha = sim_rha.step(10.0);
    check(s_rha.perforated, "105mm HEAT jet must cleanly perforate bare monolithic 180mm RHA");
  }

  // 5. Renault FT-17 Riveted 16 mm Hull vs 37 mm Pak 36 APHE -> Sheared Flying Rivets + Internal APHE Burst!
  {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = DeepArmorPreset::RenaultFt17Riveted;
    cfg.projectile = DeepProjectileKind::Aphe37Pak36;
    cfg.obliquity_deg = 15.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    DeepArmorPenetrationSummary s{};
    for (int i = 0; i < 80; ++i) s = sim.step(15.0);
    check(s.perforated, "37mm Pak 36 APHE must perforate 16mm Renault FT-17 riveted plate");
    check(s.sheared_rivets >= 4, "Renault FT-17 impact must shear rivets flying inward");
    check(s.aphe_detonated, "37mm APHE base fuze must detonate inside crew compartment behind plate");
    check(s.witness_hits >= 5, "Flying rivets & APHE burst fragments must strike rear witness bulkhead");
  }

  // 6. Steep Obliquity (66 deg) KE Ricochet + Gouge Scar!
  {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = DeepArmorPreset::MonolithicRhaThick;
    cfg.projectile = DeepProjectileKind::Apcbc75Kwk40;
    cfg.obliquity_deg = 66.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    DeepArmorPenetrationSummary s{};
    for (int i = 0; i < 30; ++i) s = sim.step(10.0);
    check(s.ricocheted && !s.perforated, "75mm APCBC at 66 deg must ricochet off sloped 180mm RHA");
    check(s.proj_dir_y > 0.2, "Ricocheted shell trajectory must deflect cleanly upward");
  }

  // 7. 125 mm HE-FRAG / HESH vs 180 mm RHA -> Hopkinson Rear-Face Scabbing WITHOUT Front Perforation!
  {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = DeepArmorPreset::MonolithicRhaThick;
    cfg.projectile = DeepProjectileKind::HeFrag125Hesh;
    cfg.obliquity_deg = 0.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    DeepArmorPenetrationSummary s{};
    for (int i = 0; i < 50; ++i) s = sim.step(15.0);
    check(s.impacted && !s.perforated, "125mm HESH must detonate on front face without punching through 180mm RHA");
    check(s.hesh_spall_triggered, "Reflected tensile wave must trigger Hopkinson rear-face scabbing");
    check(s.spall_fragments >= 50, "HESH Hopkinson scabbing must launch dense rear spall shower");
  }

  // 8. NIJ Level IV B4C Ceramic + UHMWPE vs 7.62 mm M993 AP -> Ceramic Dwell Arrest + BFS <= 44 mm!
  {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = DeepArmorPreset::BodyArmorNij4Ceramic;
    cfg.projectile = DeepProjectileKind::Rifle762M993Ap;
    cfg.obliquity_deg = 0.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    DeepArmorPenetrationSummary s{};
    for (int i = 0; i < 30; ++i) s = sim.step(10.0);
    check(s.stopped && !s.perforated, "NIJ IV B4C+UHMWPE plate must arrest 7.62mm M993 AP");
    check(s.ceramic_dwell_us > 1.0, "B4C ceramic must report positive Lundberg dwell time");
    check(s.backface_bfs_mm > 5.0 && s.backface_bfs_mm <= 44.0,
          "NIJ IV Back-Face Signature must stay within 44 mm NIJ 0101.06 clay limit");
  }

  // 9. NaN / Inf & 3D Cutaway Scene Bridge Smoke Test across all 4 Armor Presets!
  for (int a = 0; a < 4; ++a) {
    DeepArmorPenetrationConfig cfg{};
    cfg.armor = static_cast<DeepArmorPreset>(a);
    cfg.projectile = DeepProjectileKind::Apfsds120Dm53;
    cfg.obliquity_deg = 20.0;
    DeepArmorPenetration3DSolver sim(cfg);
    sim.fire();
    const auto s = sim.step(40.0);
    check(finite3(s.proj_tip_x_m, s.proj_tip_y_m, s.peak_temp_k), "Solver summary must be finite");
    check(!sim.statusJson().empty(), "statusJson must be non-empty");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe = buildDeepArmorPenetration3DPEScene(sim);
    check(pe.scene != nullptr && pe.camera != nullptr, "PE 3D scene & camera must build cleanly");
    for (int v = 0; v < 4; ++v) {
      setDeepArmorPenetrationCameraView(pe, v);
      syncDeepArmorPenetration3DPEScene(pe, sim);
    }
#endif
  }

  std::printf("[PASS] deep_armor_penetration_3d_test: Tate ODE, ERA, FT-17 rivets, APHE burst, HESH spall, NIJ IV BFS & PE 3D Cutaway verified!\n");
  return 0;
}
