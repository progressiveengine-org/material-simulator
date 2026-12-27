#include "physics/superconductor_levitation_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Ginzburg-Landau Critical Current J_c(T) & Quench Threshold at T_c = 92 K (YBCO)
  {
    const double j77 = evalSuperconductorJcFraction(77.0, 92.0);
    const double j88 = evalSuperconductorJcFraction(88.0, 92.0);
    const double j95 = evalSuperconductorJcFraction(95.0, 92.0);
    std::cout << "[YBCO Ginzburg-Landau Jc] 77K=" << j77 << " > 88K=" << j88 << " > 95K(quenched)=" << j95 << "\n";
    if (!(j77 > 0.15 && j77 > j88 * 2.0 && j95 == 0.0)) return 1;
  }

  // 2. Material Comparison at 77 K Liquid Nitrogen: BSCCO-2223 (108 K) > YBCO (92 K) > MgB2 (39 K quenched!)
  {
    SuperconductorConfig c_bscco{};
    c_bscco.material = SuperconductorMaterial::BSCCO2223;
    c_bscco.temperature_k = 77.0;
    SuperconductorLevitation3DSolver s_bscco(c_bscco);

    SuperconductorConfig c_ybco = c_bscco;
    c_ybco.material = SuperconductorMaterial::YBCO;
    SuperconductorLevitation3DSolver s_ybco(c_ybco);

    SuperconductorConfig c_mgb2 = c_bscco;
    c_mgb2.material = SuperconductorMaterial::MgB2;
    SuperconductorLevitation3DSolver s_mgb2(c_mgb2);

    std::cout << "[77K LN2 Material Suite] BSCCO kz=" << s_bscco.summary().pinning_stiffness_nm
              << " > YBCO kz=" << s_ybco.summary().pinning_stiffness_nm
              << " > MgB2 kz=" << s_mgb2.summary().pinning_stiffness_nm
              << " (MgB2 quenched=" << s_mgb2.summary().is_quenched << ")\n";
    if (!s_bscco.summary().all_finite || !s_ybco.summary().all_finite || !s_mgb2.summary().all_finite) return 2;
    if (!(s_bscco.summary().pinning_stiffness_nm > s_ybco.summary().pinning_stiffness_nm * 1.4)) return 3;
    if (!(s_ybco.summary().pinning_stiffness_nm > 20.0 && s_ybco.summary().is_superconducting)) return 4;
    if (!s_mgb2.summary().is_quenched || s_mgb2.summary().pinning_stiffness_nm != 0.0) return 5;
  }

  // 3. Abrikosov Flux Pinning Enables Upside-Down (Inverted) Suspension Against Gravity!
  {
    SuperconductorConfig c_inv{};
    c_inv.scenario = SuperconductorScenario::InvertedSuspension;
    c_inv.material = SuperconductorMaterial::YBCO;
    c_inv.temperature_k = 77.0;
    c_inv.cooling_gap_mm = 20.0;
    c_inv.warming_k_per_s = 0.0;
    SuperconductorLevitation3DSolver sim_inv(c_inv);
    for (int k = 0; k < 60; ++k) sim_inv.step(0.02);

    std::cout << "[Inverted Quantum Lock] upside_down=" << sim_inv.summary().is_upside_down
              << " gap=" << sim_inv.summary().levitation_gap_mm << "mm vortices="
              << sim_inv.summary().trapped_vortices_billions << "B\n";
    if (!sim_inv.summary().all_finite || !sim_inv.summary().is_upside_down) return 6;
    if (!(sim_inv.summary().is_superconducting && sim_inv.summary().levitation_gap_mm < 35.0 && sim_inv.summary().levitation_gap_mm > 12.0)) return 7;
    if (!(sim_inv.summary().trapped_vortices_billions > 100.0)) return 8;
  }

  // 4. Live Thermal Warming Quench Drop (77 K -> 96 K): puck loses flux lock and settles onto magnet bed!
  {
    SuperconductorConfig c_q{};
    c_q.scenario = SuperconductorScenario::ThermalQuenchLab;
    c_q.material = SuperconductorMaterial::YBCO;
    c_q.temperature_k = 77.0;
    c_q.cooling_gap_mm = 22.0;
    c_q.warming_k_per_s = 4.0;
    SuperconductorLevitation3DSolver sim_q(c_q);
    const double gap0 = sim_q.summary().levitation_gap_mm;
    const double hyst0 = sim_q.summary().hysteresis_area;

    for (int k = 0; k < 200; ++k) sim_q.step(0.03);

    std::cout << "[Thermal Quench Drop] T=" << sim_q.summary().temperature_k
              << "K gap=" << gap0 << "mm->" << sim_q.summary().levitation_gap_mm
              << "mm hyst=" << hyst0 << "->" << sim_q.summary().hysteresis_area
              << " quenched=" << sim_q.summary().is_quenched << "\n";
    if (!sim_q.summary().all_finite) return 9;
    if (!(gap0 > 12.0 && hyst0 > 0.1)) return 10;
    if (!(sim_q.summary().is_quenched && sim_q.summary().levitation_gap_mm < 3.0 && sim_q.summary().hysteresis_area == 0.0)) return 11;
  }

  std::cout << "ALL SUPERCONDUCTOR LEVITATION 3D TESTS PASSED!\n";
  return 0;
}
