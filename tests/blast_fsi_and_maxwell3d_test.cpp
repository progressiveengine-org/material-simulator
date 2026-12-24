// SPDX-License-Identifier: AGPL-3.0-only
// Verification tests for Mega-Sprint 2:
//   3. 2D Compressible Blast Gas Dynamics (MUSCL-Minmod + HLLC Finite-Volume Euler + JWL)
//      + Two-Way Fluid-Structure Interaction (FSI) Panel Blowout & Mach Stem Reflection.
//   4. Full 3D Yee-Grid Maxwell FDTD + Mur ABC + 3D Eddy-Current Induction Billet Melting
//      + 3D Electromagnetic Railgun Lorentz Launch + 3D Relativistic Boris PIC Electron Beam.

#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "pe_physics_mat/pe_physics_mat.h"
#include "render/pe_scene_bridge.h"

int main() {
  // 1. Verify 1D Sod Shock Tube Riemann Benchmark via MUSCL-HLLC Euler solver
  {
    ms::BlastFsiConfig cfg;
    cfg.preset = ms::BlastFsiPreset::SodShockTube1D;
    cfg.nx = 80;
    cfg.ny = 10;
    cfg.domain_lx_m = 10.0;
    cfg.domain_ly_m = 1.25;
    ms::BlastEulerFsiSolver sod(cfg);
    const auto sum = sod.step(0.0045);  // 4.5 ms -> shock advances ~2.3 m right of x=5 m

    const double p_left = sod.cellPressurePa(5, 5);
    const double p_post_shock = sod.cellPressurePa(48, 5);
    const double p_far_right = sod.cellPressurePa(75, 5);
    const double u_post_shock = sod.cellVelocityX(48, 5);

    std::cout << "[TEST] MUSCL-HLLC Sod Shock Tube: p_left=" << p_left * 1e-3
              << " kPa, p_post=" << p_post_shock * 1e-3
              << " kPa, p_right=" << p_far_right * 1e-3
              << " kPa, u_post=" << u_post_shock << " m/s\n";
    assert(std::isfinite(sum.peak_overpressure_kpa));
    assert(p_left > 90.0e3 && p_far_right < 12.0e3);
    // Exact Sod shock post-shock plateau is ~30.3 kPa with velocity ~293 m/s!
    assert(p_post_shock > 22.0e3 && p_post_shock < 42.0e3);
    assert(u_post_shock > 180.0 && u_post_shock < 380.0);
  }

  // 2. Verify Urban Building Blast + Two-Way FSI Panel Blowout & Shock Rush Inside
  {
    ms::BlastFsiConfig cfg;
    cfg.preset = ms::BlastFsiPreset::UrbanBuildingBlast;
    cfg.charge_mass_tnt_kg = 85.0;
    cfg.wall_strength_scale = 0.75;
    ms::BlastEulerFsiSolver blast(cfg);

    const int ix_room_start = static_cast<int>(0.58 * cfg.nx);
    const int ix_room_end = static_cast<int>(0.76 * cfg.nx);
    const double p_interior_before = blast.cellPressurePa(ix_room_start + 2, 10);
    double peak_interior_after = p_interior_before;
    ms::BlastFsiSummary sum{};
    for (int k = 0; k < 40; ++k) {
      sum = blast.step(0.0005);  // 20 ms total blast evolution (arrival -> panel breach -> interior rush)
      for (int ix = ix_room_start; ix < ix_room_end; ++ix) {
        peak_interior_after = std::max(peak_interior_after, blast.cellPressurePa(ix, 10));
      }
    }

    std::cout << "[TEST] Urban Blast + 2-Way FSI: t=" << sum.time_ms
              << " ms, M_max=" << sum.max_mach_number
              << ", P_reflected=" << sum.max_reflected_kpa
              << " kPa, impulse=" << sum.peak_impulse_kpa_ms
              << " kPa*ms, breached=" << sum.breached_panels << "/" << sum.total_panels
              << ", P_interior=" << p_interior_before * 1e-3 << " -> " << peak_interior_after * 1e-3 << " kPa" << std::endl;
    assert(sum.max_reflected_kpa > 120.0);
    assert(sum.peak_impulse_kpa_ms > 50.0);
    assert(sum.breached_panels >= 1);
    assert(peak_interior_after > p_interior_before + 10.0e3);

    std::vector<float> fbuf(static_cast<std::size_t>(cfg.nx * cfg.ny) * 3, 0.0f);
    assert(blast.packFieldForRender(fbuf.data(), static_cast<std::size_t>(cfg.nx * cfg.ny))
           == static_cast<std::size_t>(cfg.nx * cfg.ny));
  }

  // 3. Verify Elevated Mach Stem Ground Burst
  {
    ms::BlastFsiConfig cfg;
    cfg.preset = ms::BlastFsiPreset::MachStemGroundBurst;
    cfg.charge_mass_tnt_kg = 60.0;
    ms::BlastEulerFsiSolver mach(cfg);
    ms::BlastFsiSummary msum{};
    for (int k = 0; k < 20; ++k) msum = mach.step(0.0006);
    std::cout << "[TEST] Mach Stem Ground Burst: P_reflected=" << msum.max_reflected_kpa
              << " kPa, max_disp=" << msum.max_panel_disp_mm << " mm\n";
    assert(msum.max_reflected_kpa > 40.0);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto bpe = ms::buildBlastEulerFsiPEScene(mach);
    assert(bpe.scene != nullptr && bpe.field_mesh != nullptr);
    ms::syncBlastEulerFsiPEScene(bpe, mach);
#endif
  }

  // 4. Verify Full 3D Yee Maxwell FDTD + 3D Induction Billet Heating & Melting
  {
    ms::Maxwell3DConfig cfg;
    cfg.preset = ms::Maxwell3DPreset::InductionBilletHeating;
    cfg.drive_current_ka = 160.0;
    cfg.frequency_khz = 35.0;
    ms::Maxwell3DPicInductionSolver ind(cfg);
    ms::Maxwell3DSummary isum{};
    for (int k = 0; k < 40; ++k) {
      isum = ind.step(4, 0.25);  // 10 s heating cycle
    }
    std::cout << "[TEST] 3D Yee Maxwell Induction Melting: E_max=" << isum.max_e_field_v_m
              << " V/m, B_max=" << isum.max_b_field_t
              << " T, delta=" << isum.skin_depth_mm
              << " mm, T_peak=" << isum.peak_billet_temp_k
              << " K, molten=" << isum.molten_voxels << "\n";
    assert(std::isfinite(isum.em_energy_j) && isum.em_energy_j > 0.0);
    assert(isum.max_e_field_v_m > 10.0 && isum.max_b_field_t > 1e-6);
    assert(isum.skin_depth_mm > 0.1 && isum.skin_depth_mm < 5.0);
    assert(isum.peak_billet_temp_k >= cfg.billet_melt_k);
    assert(isum.molten_voxels >= 1);

#if MS_HAS_PROGRESSIVE_ENGINE
    auto mpe = ms::buildMaxwell3DPEScene(ind);
    assert(mpe.scene != nullptr && mpe.state_cloud != nullptr);
    ms::syncMaxwell3DPEScene(mpe, ind);
#endif
  }

  // 5. Verify 3D Electromagnetic Railgun Lorentz Launch (F = 0.5 * L' * I^2)
  {
    ms::Maxwell3DConfig cfg;
    cfg.preset = ms::Maxwell3DPreset::RailgunLorentzLaunch;
    cfg.drive_current_ka = 450.0;
    ms::Maxwell3DPicInductionSolver rail(cfg);
    ms::Maxwell3DSummary rsum{};
    for (int k = 0; k < 20; ++k) {
      rsum = rail.step(4, 0.05);
    }
    std::cout << "[TEST] 3D Maxwell Railgun: F_lorentz=" << rsum.lorentz_force_kn
              << " kN, v_arm=" << rsum.armature_speed_m_s
              << " m/s, x_arm=" << rsum.armature_pos_mm << " mm\n";
    assert(rsum.lorentz_force_kn > 40.0 && rsum.lorentz_force_kn < 60.0);  // 0.5*0.48e-6*(4.5e5)^2 = 48.6 kN
    assert(rsum.armature_speed_m_s > 200.0);
  }

  // 6. Verify True 3D Relativistic Boris PIC Electron Beam + Self-Consistent Yee Fields
  {
    ms::Maxwell3DConfig cfg;
    cfg.preset = ms::Maxwell3DPreset::PicElectronBeam3D;
    cfg.guide_bz_mt = 65.0;
    ms::Maxwell3DPicInductionSolver pic(cfg);
    ms::Maxwell3DSummary psum{};
    for (int k = 0; k < 18; ++k) {
      psum = pic.step(8, 0.01);
    }
    std::cout << "[TEST] 3D Yee + Boris PIC Beam: active=" << psum.active_pic_particles
              << ", E_self=" << psum.max_e_field_v_m
              << " V/m, deflect=" << psum.pic_beam_deflection_mm << " mm\n";
    assert(psum.active_pic_particles == 48);
    assert(psum.max_e_field_v_m > 0.0);
    assert(psum.pic_beam_deflection_mm > 1.5);

    std::vector<float> sbuf(512 * 5, 0.0f);
    assert(pic.packStateForRender(sbuf.data(), 512) == 48);
  }

  std::cout << "ALL Mega-Sprint 2 (MUSCL-HLLC Blast FSI + 3D Yee Maxwell/Induction/Railgun/PIC) tests PASSED.\n";
  return 0;
}
