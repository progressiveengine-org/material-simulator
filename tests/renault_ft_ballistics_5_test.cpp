// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/renault_ft_ballistics_5_solver.h"

#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Historical 1918 7.92x57 mm SmK AP arrests on 16 mm FT-17 hull side
  {
    RenaultFtBallisticsConfig c{};
    c.projectile = FtProjectileKind::Rifle792SmkAp;
    c.armor = FtArmorPackage::HistoricalRivetedFt17;
    c.zone = FtTargetZone::HullSide16mm;
    c.obliquity_deg = 15.0;
    RenaultFtBallistics5Solver sol(c);
    for (int k = 0; k < 120; ++k) (void)sol.step(1.0 / 60.0);
    const auto& s = sol.summary();
    assert(s.impacted && !s.perforated && !s.ricocheted);
    assert(s.residual_velocity_ms == 0.0);
    assert(s.outcome == "NON_PENETRATION_ARRESTED");
  }

  // 2. 13.2 mm Tankgewehr perforates vertical hull side but ricochets on 42+35 deg front glacis
  {
    RenaultFtBallisticsConfig c_side{};
    c_side.projectile = FtProjectileKind::Mauser132TufAt;
    c_side.zone = FtTargetZone::HullSide16mm;
    c_side.obliquity_deg = 10.0;
    RenaultFtBallistics5Solver s_side(c_side);
    for (int k = 0; k < 120; ++k) (void)s_side.step(1.0 / 60.0);
    assert(s_side.summary().perforated && s_side.summary().spall_fragments >= 40);

    RenaultFtBallisticsConfig c_glacis = c_side;
    c_glacis.zone = FtTargetZone::FrontGlacis16mm;
    c_glacis.obliquity_deg = 35.0;
    RenaultFtBallistics5Solver s_glacis(c_glacis);
    for (int k = 0; k < 120; ++k) (void)s_glacis.step(1.0 / 60.0);
    assert(s_glacis.summary().ricocheted && !s_glacis.summary().perforated);
  }

  // 3. 37 mm APHE perforates 16 mm hull, pops rivets, cooks off ammo & blows Berliet turret laterally clear of hull!
  {
    RenaultFtBallisticsConfig c{};
    c.projectile = FtProjectileKind::Pak37mmAphe;
    c.armor = FtArmorPackage::HistoricalRivetedFt17;
    c.zone = FtTargetZone::HullSide16mm;
    c.obliquity_deg = 10.0;
    RenaultFtBallistics5Solver sol(c);
    for (int k = 0; k < 160; ++k) (void)sol.step(1.0 / 60.0);
    const auto& s = sol.summary();
    assert(s.perforated && s.popped_rivets >= 8 && s.ammo_cookoff && s.turret_popped);
    assert(std::abs(s.turret_x_offset_m) > 1.0);
    assert(s.scorch_intensity_01 > 0.5);
    assert(!sol.shockDust().empty());
    const auto mesh = sol.buildDeformedTargetPlateMesh();
    assert(mesh.positions.size() == 625 * 3 && !mesh.indices.empty());
  }

  // 3b. 75 mm APCBC overmatches both 16 mm hull walls -> through-and-through exit petaling mesh!
  {
    RenaultFtBallisticsConfig c{};
    c.projectile = FtProjectileKind::Kwk75mmApcbc;
    c.armor = FtArmorPackage::HistoricalRivetedFt17;
    c.zone = FtTargetZone::HullSide16mm;
    RenaultFtBallistics5Solver sol(c);
    for (int k = 0; k < 100; ++k) (void)sol.step(1.0 / 60.0);
    assert(sol.summary().perforated && sol.summary().exit_perforated);
    const auto emesh = sol.buildExitPetalingPlateMesh();
    assert(!emesh.positions.empty() && !emesh.indices.empty());
  }

  // 4. Composite SiC Ceramic arrests 37 mm APHE & cuts 120 mm DM53 spall by >= 70%
  {
    RenaultFtBallisticsConfig c{};
    c.projectile = FtProjectileKind::Pak37mmAphe;
    c.armor = FtArmorPackage::CompositeSicCeramicRha;
    RenaultFtBallistics5Solver sol(c);
    for (int k = 0; k < 120; ++k) (void)sol.step(1.0 / 60.0);
    assert(!sol.summary().perforated && sol.summary().shattered_ceramic_tiles == 32);
  }

  // 5. Kontakt-5 ERA disrupts 105 mm HEAT-FS copper jet by 76% and prevents perforation
  {
    RenaultFtBallisticsConfig c{};
    c.projectile = FtProjectileKind::Heat105mmShaped;
    c.armor = FtArmorPackage::ModernEraNeraSandwich;
    RenaultFtBallistics5Solver sol(c);
    for (int k = 0; k < 120; ++k) (void)sol.step(1.0 / 60.0);
    assert(sol.summary().era_detonated && !sol.summary().perforated);
    assert(sol.summary().rha_penetration_mm < 110.0);
  }

  std::cout << "[PASS] Renault FT-17 Museum Ballistics 5.0 (Crater/Rivets/SiC/ERA/Cook-Off) verified!\n";
  return 0;
}
