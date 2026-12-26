// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/pc_airflow_cooling_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] pc_airflow_cooling_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Optimal Positive-Pressure Mesh ATX (3x Front Intake, 2x Exhaust)
  PcAirflowSummary s_mesh{};
  {
    PcAirflowConfig cfg{};
    cfg.preset = PcCoolingPreset::BalancedPositiveMesh;
    cfg.intake_rpm = 1600.0;
    cfg.exhaust_rpm = 1300.0;
    cfg.cpu_tdp_w = 220.0;
    cfg.gpu_tdp_w = 420.0;
    cfg.dust_clog_pct = 5.0;
    PcAirflowCooling3DSolver sim(cfg);
    for (int i = 0; i < 180; ++i) s_mesh = sim.step(0.033);
    std::vector<float> sp, sc;
    sim.buildStreamlineSegments(sp, sc);
    const auto sl = sim.buildThermalSliceMesh();
    std::printf("  [Positive Mesh ATX] CPU=%.1fC GPU=%.1fC VRM=%.1fC dP=%+.2fPa in=%.0fCFM streamlines=%zu\n",
                s_mesh.cpu_temp_c, s_mesh.gpu_temp_c, s_mesh.vrm_temp_c,
                s_mesh.case_static_pressure_pa, s_mesh.total_intake_cfm, sp.size() / 6u);
    check(s_mesh.case_static_pressure_pa > 1.0 && s_mesh.total_intake_cfm > s_mesh.total_exhaust_cfm &&
              s_mesh.cpu_temp_c < 82.0 && s_mesh.gpu_temp_c < 80.0 && sp.size() >= 300u && !sl.indices.empty(),
          "Optimal positive-pressure mesh ATX must achieve positive static pressure, cool temps and active streamlines");
  }

  // 2. Choked Solid-Glass Front Panel Oven -> MUST run dramatically hotter & negative static pressure!
  PcAirflowSummary s_glass{};
  {
    PcAirflowConfig cfg{};
    cfg.preset = PcCoolingPreset::ChokedGlassFront;
    cfg.intake_rpm = 1600.0;
    cfg.exhaust_rpm = 1300.0;
    cfg.cpu_tdp_w = 220.0;
    cfg.gpu_tdp_w = 420.0;
    PcAirflowCooling3DSolver sim(cfg);
    for (int i = 0; i < 180; ++i) s_glass = sim.step(0.033);
    std::printf("  [Choked Glass Front] CPU=%.1fC GPU=%.1fC dP=%+.2fPa in=%.0fCFM\n",
                s_glass.cpu_temp_c, s_glass.gpu_temp_c, s_glass.case_static_pressure_pa, s_glass.total_intake_cfm);
    check(s_glass.cpu_temp_c > s_mesh.cpu_temp_c + 10.0 && s_glass.gpu_temp_c > s_mesh.gpu_temp_c + 8.0 &&
              s_glass.case_static_pressure_pa < 0.0,
          "Choked solid glass front must starve intake CFM, flip case pressure negative and heat CPU/GPU significantly");
  }

  // 3. Dust-Clogged Front Mesh (85% Dust) -> Darcy porous drag chokes intake CFM & elevates CPU/GPU!
  {
    PcAirflowConfig cfg{};
    cfg.preset = PcCoolingPreset::CloggedDustFilter;
    cfg.intake_rpm = 1600.0;
    cfg.exhaust_rpm = 1300.0;
    cfg.dust_clog_pct = 85.0;
    PcAirflowCooling3DSolver sim(cfg);
    PcAirflowSummary s_dust{};
    for (int i = 0; i < 180; ++i) s_dust = sim.step(0.033);
    std::printf("  [85%% Dust Filter] CPU=%.1fC GPU=%.1fC in=%.0fCFM (clean=%.0fCFM)\n",
                s_dust.cpu_temp_c, s_dust.gpu_temp_c, s_dust.total_intake_cfm, s_mesh.total_intake_cfm);
    check(s_dust.total_intake_cfm < s_mesh.total_intake_cfm * 0.55 && s_dust.cpu_temp_c > s_mesh.cpu_temp_c + 6.0,
          "85% clogged front dust filter must choke intake airflow via Darcy resistance and raise CPU temperature");
  }

  // 4. Noctua Top-Front Fan Conflict (Exhaust steals cold air vs Flipping to Intake cools CPU!)
  {
    PcAirflowConfig c_exh{};
    c_exh.preset = PcCoolingPreset::TopFrontConflict;
    c_exh.top_front_intake = false;
    PcAirflowCooling3DSolver sim_exh(c_exh);
    PcAirflowSummary s_exh{};
    for (int i = 0; i < 180; ++i) s_exh = sim_exh.step(0.033);

    PcAirflowConfig c_in = c_exh;
    c_in.top_front_intake = true;
    PcAirflowCooling3DSolver sim_in(c_in);
    PcAirflowSummary s_in{};
    for (int i = 0; i < 180; ++i) s_in = sim_in.step(0.033);

    std::printf("  [Noctua Top-Front Mod] Exhaust=%.1fC vs Intake=%.1fC (delta=%.1fC)\n",
                s_exh.cpu_temp_c, s_in.cpu_temp_c, s_exh.cpu_temp_c - s_in.cpu_temp_c);
    check(s_in.cpu_temp_c + 2.0 < s_exh.cpu_temp_c,
          "Flipping top-front fan from exhaust to intake must reduce CPU temperature");
  }

  std::printf("[PASS] pc_airflow_cooling_3d_test: 3D Navier-Stokes buoyancy CFD, positive/negative pressure, choked glass, dust Darcy choke & Noctua top-front mod verified!\n");
  return 0;
}
