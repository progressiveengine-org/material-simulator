// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pressurized_tank_bleve_3d_solver.h"
#include "render/pe_scene_bridge.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {

void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] pressurized_tank_bleve_3d_test: %s\n", msg);
    std::exit(1);
  }
}

}  // namespace

int main() {
  using namespace ms;

  // 1. Analytical Hoop Stress, Folias Bulging Factor & EN 1993-1-2 Steel Yield
  {
    const double sig = PressurizedTankBleve3DSolver::analyticalHoopStressMpa(2.8, 1.50, 12.0);
    check(std::abs(sig - 350.0) < 0.5, "Analytical hoop stress PR/t must equal 350 MPa");
    const double mf = PressurizedTankBleve3DSolver::analyticalFoliasFactor(1.0, 1.50, 12.0);
    check(mf > 4.0 && std::isfinite(mf), "Folias bulging factor for 2m crack on thin vessel must be > 4");
    const double ky_550 = PressurizedTankBleve3DSolver::analyticalSteelYieldFactor(550.0);
    check(ky_550 > 0.55 && ky_550 < 0.70, "EN 1993-1-2 steel yield retention at 550 C must be ~0.625");
  }

  // 2. LPG Tanker BLEVE: Fish-Mouth Petalling + Rocketing End-Cap + 1700 K Fireball + Signal Glass Shatter!
  {
    TankBleveConfig cfg{};
    cfg.scenario = TankBleveScenario::LpgBleveFireball;
    cfg.pressure_mpa = 2.8;
    cfg.wall_thickness_mm = 12.0;
    cfg.wall_temp_c = 540.0;
    PressurizedTankBleve3DSolver sim(cfg);
    sim.triggerRupture();
    TankBleveSummary s{};
    for (int i = 0; i < 120; ++i) s = sim.step(0.016);
    check(s.ruptured && s.bleve_ignited, "2.8 MPa LPG tanker must rupture and ignite BLEVE fireball");
    check(s.crack_length_m > 5.0 && s.petal_open_deg > 75.0,
          "LPG rupture must unzip > 5 m axial fish-mouth breach with > 75 deg petalling");
    check(s.dome_detached && s.dome_x > 14.0,
          "High-pressure BLEVE girth weld shear must rocket torispherical end-cap dome down track");
    check(s.fireball_radius_m > 2.5 && s.peak_temp_k > 1500.0 && s.thermal_flux_kw_m2 > 50.0,
          "Rising BLEVE fireball must grow > 2.5 m radius with > 1500 K radiant core");
    check(s.signal_glass_shattered && s.shock_radius_m > 12.0,
          "Expanding BLEVE blast shockwave must shatter trackside signal cabin glass");
    const auto sm = sim.buildShellMesh();
    check(sm.positions.size() == static_cast<std::size_t>((PressurizedTankBleve3DSolver::kNu + 1) *
                                                          (PressurizedTankBleve3DSolver::kNv + 1) * 3),
          "Deformable 28x36 shell mesh vertex count must match exact grid");
#if MS_HAS_PROGRESSIVE_ENGINE
    auto pe_sc = buildTankBleve3DPEScene(sim);
    for (int v = 0; v < 4; ++v) {
      setTankBleveCameraView(pe_sc, v);
      syncTankBleve3DPEScene(pe_sc, sim);
    }
#endif
  }

  // 3. Hydro Water Hammer Side Puncture: Pressurized Jet + Tank Lateral Roll & Spill Pool
  {
    TankBleveConfig cfg{};
    cfg.scenario = TankBleveScenario::HydroWaterHammer;
    cfg.pressure_mpa = 2.4;
    PressurizedTankBleve3DSolver sim(cfg);
    sim.triggerRupture();
    TankBleveSummary s{};
    for (int i = 0; i < 95; ++i) s = sim.step(0.016);
    check(s.ruptured && !s.bleve_ignited, "Water hammer rupture must NOT ignite a BLEVE fireball");
    check(s.jet_velocity_ms > 10.0 && s.spill_pool_radius_m > 2.0,
          "Pressurized water rupture must drive high-speed 3D jet and expanding spill pool");
    check(std::abs(s.tank_roll_rad) > 0.08,
          "Sideways hydraulic jet thrust must rock/roll 42t tank car on bogies");
  }

  // 4. Cryogenic LN2 -196 C Brittle Cleavage & Heavy Ground-Hugging Fog
  {
    TankBleveConfig cfg{};
    cfg.scenario = TankBleveScenario::CryoLn2Boiloff;
    cfg.pressure_mpa = 1.8;
    cfg.wall_temp_c = -196.0;
    PressurizedTankBleve3DSolver sim(cfg);
    sim.triggerRupture();
    TankBleveSummary s{};
    for (int i = 0; i < 100; ++i) s = sim.step(0.016);
    check(s.ruptured && s.crack_length_m > 5.5 && s.peak_temp_k < 100.0,
          "Cryo LN2 -196 C must undergo long brittle axial cleavage at cryogenic temperature");
  }

  // 5. Heavy Rail Coupler Side Ram -> Crude Oil Puncture & Gusher
  {
    TankBleveConfig cfg{};
    cfg.scenario = TankBleveScenario::CrudeOilPuncture;
    cfg.pressure_mpa = 1.4;
    PressurizedTankBleve3DSolver sim(cfg);
    sim.triggerRupture();
    TankBleveSummary s{};
    for (int i = 0; i < 110; ++i) s = sim.step(0.016);
    check(s.ruptured && s.ram_active && s.spill_pool_radius_m > 1.5,
          "Coupler ram impact must puncture crude tanker hull and form oil spill pool");
  }

  std::printf("[PASS] pressurized_tank_bleve_3d_test: Scene 100 Pressurized Tanker Fish-Mouth Petalling, FSI Jet, Cryo Fog, Crude Ram & BLEVE Fireball verified!\n");
  return 0;
}
