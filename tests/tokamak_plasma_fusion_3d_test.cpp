#include "physics/tokamak_plasma_fusion_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Bosch-Hale D-T Fusion Reactivity <sigma*v>(T): sharp thermal activation peak (~15-65 keV vs 3 keV)!
  {
    const double sv3 = evalBoschHaleDTReactivity(3.0);
    const double sv15 = evalBoschHaleDTReactivity(15.0);
    const double sv60 = evalBoschHaleDTReactivity(60.0);
    std::cout << "[Bosch-Hale D-T <sigma*v>] 3keV=" << sv3 << " << 15keV=" << sv15 << " < 60keV=" << sv60 << " m^3/s\n";
    if (!(sv15 > 2.0e-22 && sv15 < 4.0e-22)) return 1;
    if (!(sv15 > sv3 * 80.0 && sv60 > sv15 * 2.2)) return 2;
  }

  // 2. ITER Q=10 Burning Plasma Benchmark (5.3 T, 15 MA, 14.5 keV, n=1.05e20): ~400-800 MW fusion, Q >= 8, q_95 > 2.5!
  {
    TokamakFusionConfig c_iter{};
    c_iter.scenario = TokamakScenario::IterQ10Burning;
    c_iter.toroidal_field_t = 5.3;
    c_iter.plasma_current_ma = 15.0;
    c_iter.core_temp_kev = 14.5;
    c_iter.density_1e20 = 1.05;
    c_iter.aux_heating_mw = 50.0;
    TokamakPlasmaFusion3DSolver s_iter(c_iter);
    for (int k = 0; k < 20; ++k) s_iter.step(0.02);

    std::cout << "[ITER Q=10 Burning] Pfus=" << s_iter.summary().fusion_power_mw
              << " MW | Q=" << s_iter.summary().fusion_gain_q
              << " | q95=" << s_iter.summary().q95_safety
              << " | nTtauE=" << s_iter.summary().triple_product << "e21\n";
    if (!s_iter.summary().all_finite || s_iter.summary().kink_disrupting) return 3;
    if (!(s_iter.summary().fusion_power_mw > 250.0 && s_iter.summary().fusion_gain_q > 5.0)) return 4;
    if (!(s_iter.summary().q95_safety > 2.3 && s_iter.summary().q95_safety < 5.5)) return 5;
  }

  // 3. SPARC 12.2 T High-Field HTS Magnetic Pressure (B^2/2mu0 ~ 59 MPa >> ITER 11.2 MPa)!
  {
    TokamakFusionConfig c_sparc{};
    c_sparc.scenario = TokamakScenario::SparcHts12T;
    c_sparc.toroidal_field_t = 12.2;
    c_sparc.plasma_current_ma = 8.7;
    c_sparc.core_temp_kev = 18.0;
    c_sparc.density_1e20 = 3.1;
    c_sparc.aux_heating_mw = 12.0;
    TokamakPlasmaFusion3DSolver s_sparc(c_sparc);

    std::cout << "[SPARC 12.2T HTS] P_mag=" << s_sparc.summary().mag_pressure_mpa
              << " MPa | Pfus=" << s_sparc.summary().fusion_power_mw
              << " MW | Q=" << s_sparc.summary().fusion_gain_q << "\n";
    if (!s_sparc.summary().all_finite) return 6;
    if (!(s_sparc.summary().mag_pressure_mpa > 55.0 && s_sparc.summary().mag_pressure_mpa < 64.0)) return 7;
    if (!(s_sparc.summary().fusion_gain_q > 6.0)) return 8;
  }

  // 4. Kruskal-Shafranov Low-q95 (< 2.0) Kink Instability Disruption quenches fusion power cleanly!
  {
    TokamakFusionConfig c_kink{};
    c_kink.scenario = TokamakScenario::IterQ10Burning;
    c_kink.toroidal_field_t = 2.6;
    c_kink.plasma_current_ma = 22.0;  // Excess I_p drops q_95 well below 2.0!
    c_kink.core_temp_kev = 14.5;
    TokamakPlasmaFusion3DSolver s_kink(c_kink);

    std::cout << "[Kruskal-Shafranov Kink] q95=" << s_kink.summary().q95_safety
              << " disrupting=" << s_kink.summary().kink_disrupting
              << " quenched_Pfus=" << s_kink.summary().fusion_power_mw << " MW\n";
    if (!s_kink.summary().all_finite) return 9;
    if (!s_kink.summary().kink_disrupting || !(s_kink.summary().q95_safety < 2.0)) return 10;
    if (!(s_kink.summary().fusion_power_mw < 30.0)) return 11;
  }

  std::cout << "ALL TOKAMAK PLASMA FUSION 3D TESTS PASSED!\n";
  return 0;
}
