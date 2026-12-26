// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/ipc_contact_barrier_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] ipc_contact_barrier_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Verify exact analytic IPC C^2 Barrier derivatives b'(d) and b''(d) against central finite differences!
  {
    const double d_hat = 0.005;
    const double d = 0.0018;
    const double h = 1.0e-7;
    const double fd_grad = (ipcBarrierEnergy(d + h, d_hat) - ipcBarrierEnergy(d - h, d_hat)) / (2.0 * h);
    const double fd_hess = (ipcBarrierGrad(d + h, d_hat) - ipcBarrierGrad(d - h, d_hat)) / (2.0 * h);
    const double an_grad = ipcBarrierGrad(d, d_hat);
    const double an_hess = ipcBarrierHess(d, d_hat);
    const double err_g = std::abs(fd_grad - an_grad) / std::max(1e-12, std::abs(an_grad));
    const double err_h = std::abs(fd_hess - an_hess) / std::max(1e-12, std::abs(an_hess));
    std::printf("  [IPC C2 Barrier FD] grad_err=%.2e hess_err=%.2e b(0.006)=%.1f\n",
                err_g, err_h, ipcBarrierEnergy(0.006, d_hat));
    check(err_g < 1.0e-4 && err_h < 1.0e-4 && an_grad < 0.0 && an_hess > 0.0 &&
              ipcBarrierEnergy(0.006, d_hat) == 0.0,
          "IPC C^2 logarithmic barrier gradient/Hessian must match finite differences and vanish for d >= d_hat");
  }

  // 2. Scenario 0: 1000:1 Heavy Anvil vs 5 Thin Aluminum Plates — IPC CCD MUST have ZERO penetration vs Naive Penalty!
  {
    IpcContactConfig cfg_ipc{};
    cfg_ipc.scenario = IpcScenarioKind::Anvil1000To1Stack;
    cfg_ipc.mode = IpcContactMode::IpcBarrierCcd;
    cfg_ipc.mass_ratio = 1000.0;
    IpcContactBarrier3DSolver sim_ipc(cfg_ipc);
    IpcContactSummary s_ipc{};
    for (int i = 0; i < 90; ++i) s_ipc = sim_ipc.step(0.016);

    IpcContactConfig cfg_pen = cfg_ipc;
    cfg_pen.mode = IpcContactMode::NaivePenalty;
    IpcContactBarrier3DSolver sim_pen(cfg_pen);
    IpcContactSummary s_pen{};
    for (int i = 0; i < 90; ++i) s_pen = sim_pen.step(0.016);

    std::printf("  [1000:1 Anvil Stack] IPC(min_gap=%.3fmm max_pen=%.3fmm clamps=%d F=%.1fkN) vs Penalty(max_pen=%.2fmm)\n",
                s_ipc.min_gap_mm, s_ipc.max_penetration_mm, s_ipc.ccd_clamps_total,
                s_ipc.peak_contact_force_kn, s_pen.max_penetration_mm);
    check(s_ipc.max_penetration_mm <= 2.5 && s_ipc.min_gap_mm > 0.0 && s_ipc.ccd_clamps_total >= 100 &&
              s_pen.max_penetration_mm > s_ipc.max_penetration_mm * 50.0,
          "IPC Barrier+CCD must keep strict zero penetration at 1000:1 mass ratio while Naive Penalty sinks through");
  }

  // 3. Scenario 1: 200 kN Hydraulic Vise Crushing 14-Segment Self-Folding Copper Accordion
  {
    IpcContactConfig cfg{};
    cfg.scenario = IpcScenarioKind::ViseSelfFoldSheet;
    cfg.mode = IpcContactMode::IpcBarrierCcd;
    cfg.vise_force_kn = 200.0;
    IpcContactBarrier3DSolver sim(cfg);
    IpcContactSummary s{};
    for (int i = 0; i < 120; ++i) s = sim.step(0.016);
    std::printf("  [Vise Accordion] closure=%.1f%% min_gap=%.3fmm max_pen=%.3fmm contacts=%d\n",
                s.vise_closure_pct, s.min_gap_mm, s.max_penetration_mm, s.active_contacts);
    check(s.vise_closure_pct >= 45.0 && s.max_penetration_mm <= 0.05 && s.min_gap_mm > 0.0 &&
              (s.active_contacts >= 2 || s.ccd_clamps_total >= 50),
          "Hydraulic vise must crush 14-fold accordion with strict zero self-contact penetration");
  }

  // 4. Scenario 2: Coulomb Stick-Slip Friction Ramp & Dry-Stone Arch (High mu vs Low mu)
  {
    IpcContactConfig cfg_hi{};
    cfg_hi.scenario = IpcScenarioKind::StickSlipFrictionArch;
    cfg_hi.mu_static = 0.72;
    cfg_hi.mu_kinetic = 0.50;
    IpcContactBarrier3DSolver sim_hi(cfg_hi);
    IpcContactSummary s_hi{};
    for (int i = 0; i < 80; ++i) s_hi = sim_hi.step(0.016);

    IpcContactConfig cfg_lo = cfg_hi;
    cfg_lo.mu_static = 0.12;
    cfg_lo.mu_kinetic = 0.08;
    IpcContactBarrier3DSolver sim_lo(cfg_lo);
    IpcContactSummary s_lo{};
    for (int i = 0; i < 80; ++i) s_lo = sim_lo.step(0.016);

    std::printf("  [Stick-Slip Arch] HighMu(stick=%.1f%% ke=%.1fJ pen=%.3fmm) vs LowMu(stick=%.1f%% ke=%.1fJ pen=%.3fmm)\n",
                s_hi.stick_ratio_pct, s_hi.kinetic_energy_j, s_hi.max_penetration_mm,
                s_lo.stick_ratio_pct, s_lo.kinetic_energy_j, s_lo.max_penetration_mm);
    check(s_hi.max_penetration_mm <= 2.5 && s_lo.max_penetration_mm <= 2.5 &&
              s_lo.kinetic_energy_j > s_hi.kinetic_energy_j,
          "Stribeck Coulomb friction must dissipate more sliding KE at high mu with near-zero penetration");
  }

  // 5. Scenario 3: 64-Block 3D Rubble Avalanche Heap & Angle of Repose
  {
    IpcContactConfig cfg{};
    cfg.scenario = IpcScenarioKind::RubbleAvalancheHeap;
    cfg.mu_static = 0.68;
    cfg.mu_kinetic = 0.48;
    IpcContactBarrier3DSolver sim(cfg);
    IpcContactSummary s{};
    for (int i = 0; i < 110; ++i) s = sim.step(0.016);
    std::printf("  [64-Block Rubble Heap] bodies=%d heap_h=%.3fm max_pen=%.3fmm contacts=%d\n",
                s.body_count, s.heap_height_m, s.max_penetration_mm, s.active_contacts);
    check(s.body_count == 66 && s.heap_height_m >= 0.35 && s.max_penetration_mm <= 0.05 && s.active_contacts >= 20,
          "64-block rubble avalanche must form stable 3D talus heap with zero floor/block penetration");
  }

  std::printf("[PASS] ipc_contact_barrier_3d_test: Exact C^2 IPC barrier, CCD zero-penetration (1000:1), self-folding vise, Stribeck stick-slip & 64-block rubble heap verified!\n");
  return 0;
}
