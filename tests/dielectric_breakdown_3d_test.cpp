#include "physics/dielectric_breakdown_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Paschen's Law air breakdown scaling: wider air gap requires higher breakdown kV!
  {
    const double v5 = evalPaschenBreakdownKv(5.0, 1.0);
    const double v20 = evalPaschenBreakdownKv(20.0, 1.0);
    const double v50 = evalPaschenBreakdownKv(50.0, 1.0);
    std::cout << "[Paschen Air Law] 5mm=" << v5 << "kV | 20mm=" << v20 << "kV | 50mm=" << v50 << "kV\n";
    if (!(v5 > 12.0 && v20 > v5 * 2.5 && v50 > v20 * 2.0)) return 1;
  }

  // 2. 3D Laplace DBM Fractal Dimension D_f(eta) Monotonicity in PMMA Acrylic!
  //    Low eta=1.0 (DLA bushy fern) -> higher D_f than high eta=4.2 (straight direct bolt)!
  {
    DielectricBreakdownConfig c_dla{};
    c_dla.scenario = DielectricScenario::PmmaCapturedLightning;
    c_dla.eta_exponent = 1.0;
    c_dla.voltage_kv = 3500.0;
    DielectricBreakdown3DSolver s_dla(c_dla);

    DielectricBreakdownConfig c_pmma = c_dla;
    c_pmma.eta_exponent = 2.35;
    DielectricBreakdown3DSolver s_pmma(c_pmma);

    DielectricBreakdownConfig c_bolt = c_dla;
    c_bolt.eta_exponent = 4.2;
    DielectricBreakdown3DSolver s_bolt(c_bolt);

    std::cout << "[3D Laplace DBM Fractal D_f] eta=1.0(Df=" << s_dla.summary().fractal_dimension
              << " segs=" << s_dla.summary().segment_count
              << ") > eta=2.35(Df=" << s_pmma.summary().fractal_dimension
              << " segs=" << s_pmma.summary().segment_count
              << ") > eta=4.2(Df=" << s_bolt.summary().fractal_dimension
              << " segs=" << s_bolt.summary().segment_count << ")\n";
    if (!s_dla.summary().all_finite || !s_pmma.summary().all_finite || !s_bolt.summary().all_finite) return 2;
    if (!(s_pmma.summary().segment_count > 500 && s_pmma.summary().discharge_energy_j > 50.0)) return 3;
    if (!(s_dla.summary().fractal_dimension > s_bolt.summary().fractal_dimension + 0.15)) return 4;
  }

  // 3. Jacob's Ladder Buoyant Thermal Plasma Ascent & Top-Tip Quench -> Re-Ignition Cycle!
  {
    DielectricBreakdownConfig c_jl{};
    c_jl.scenario = DielectricScenario::JacobsLadderArc;
    c_jl.voltage_kv = 15.0;
    c_jl.buoyancy_scale = 1.4;
    DielectricBreakdown3DSolver sim(c_jl);
    const double h0 = sim.summary().arc_height_frac;
    double max_h = h0;
    for (int k = 0; k < 140; ++k) {
      sim.step(0.02);
      if (sim.summary().arc_height_frac > max_h) max_h = sim.summary().arc_height_frac;
    }
    std::cout << "[Jacob's Ladder Buoyant Arc] h0=" << h0 << " maxH=" << max_h
              << " flashovers=" << sim.summary().flashover_count
              << " T=" << sim.summary().arc_temp_k << "K\n";
    if (!sim.summary().all_finite) return 5;
    if (!(max_h > 0.70 && sim.summary().flashover_count >= 1)) return 6;
  }

  // 4. Tesla Coil 500 kV Toroid & Walnut Dual-Electrode Fractal Pyrography!
  {
    DielectricBreakdownConfig c_tc{};
    c_tc.scenario = DielectricScenario::TeslaCoilToroid;
    c_tc.voltage_kv = 500.0;
    DielectricBreakdown3DSolver s_tc(c_tc);

    DielectricBreakdownConfig c_wd{};
    c_wd.scenario = DielectricScenario::WoodFractalBurn;
    c_wd.voltage_kv = 2.5;
    DielectricBreakdown3DSolver s_wd(c_wd);

    std::cout << "[Tesla & Wood Pyrography] Tesla(segs=" << s_tc.summary().segment_count
              << " bridged=" << s_tc.summary().bridged_gap
              << ") Wood(segs=" << s_wd.summary().segment_count
              << " Df=" << s_wd.summary().fractal_dimension << ")\n";
    if (!s_tc.summary().all_finite || !s_wd.summary().all_finite) return 7;
    if (!(s_tc.summary().segment_count >= 40 && s_tc.summary().bridged_gap)) return 8;
    if (!(s_wd.summary().segment_count >= 60)) return 9;
  }

  std::cout << "ALL DIELECTRIC BREAKDOWN 3D TESTS PASSED!\n";
  return 0;
}
