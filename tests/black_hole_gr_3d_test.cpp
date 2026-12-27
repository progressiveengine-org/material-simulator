#include "physics/black_hole_gr_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Schwarzschild Critical Shadow Radius b_crit = 3*sqrt(3)/2 * r_s = 2.598076 r_s!
  {
    BlackHoleGRConfig c{};
    c.scenario = BlackHoleScenario::SchwarzschildEinstein;
    c.spin_a = 0.0;
    BlackHoleGR3DSolver sim(c);

    const auto r_in = sim.traceNullGeodesic(2.585);   // Just inside critical b_crit -> MUST BE CAPTURED!
    const auto r_ring = sim.traceNullGeodesic(2.605); // Just outside -> loops > 260 deg (Einstein photon ring!)
    const auto r_weak = sim.traceNullGeodesic(20.0);  // Weak field -> matches 4GM/(c^2 b) = 5.73 deg!
    const double ein_20 = evalEinsteinWeakDeflectionDeg(20.0);

    std::cout << "[GR Null Geodesics] b=2.585(cap=" << r_in.captured
              << ") b=2.605(cap=" << r_ring.captured << " defl=" << r_ring.deflection_deg
              << "deg rMin=" << r_ring.min_r_rs << "rs) b=20(defl=" << r_weak.deflection_deg
              << "deg vs Einstein=" << ein_20 << "deg)\n";
    if (!r_in.captured) return 1;
    if (r_ring.captured || !(r_ring.deflection_deg > 240.0 && r_ring.min_r_rs < 1.65)) return 2;
    if (r_weak.captured || !(std::abs(r_weak.deflection_deg - ein_20) < 0.75)) return 3;
  }

  // 2. Exact Bardeen-Press-Teukolsky Kerr ISCO & Event Horizon Spin Scaling (a*=0 -> a*=0.998)!
  {
    const double h0 = evalKerrHorizonOverRs(0.0);
    const double h998 = evalKerrHorizonOverRs(0.998);
    const double isco0 = evalKerrIscoOverRs(0.0);
    const double isco998 = evalKerrIscoOverRs(0.998);
    std::cout << "[Kerr Metric] a*=0(r+=" << h0 << "rs ISCO=" << isco0
              << "rs) -> a*=0.998(r+=" << h998 << "rs ISCO=" << isco998 << "rs)\n";
    if (!(std::abs(h0 - 1.0) < 1e-4 && std::abs(isco0 - 3.0) < 1e-3)) return 4;
    if (!(h998 < 0.55 && isco998 < 0.65 && isco998 > 0.58)) return 5;
  }

  // 3. Relativistic Doppler Beaming (g^4) & Novikov-Thorne Disk Temperature Profile!
  {
    BlackHoleGRConfig c_edge{};
    c_edge.scenario = BlackHoleScenario::GargantuaKerr;
    c_edge.spin_a = 0.99;
    c_edge.inclination_deg = 82.0;
    BlackHoleGR3DSolver s_edge(c_edge);

    BlackHoleGRConfig c_face = c_edge;
    c_face.inclination_deg = 8.0;
    BlackHoleGR3DSolver s_face(c_face);

    const double ratio_edge = std::pow(s_edge.summary().max_doppler_g / s_edge.summary().min_doppler_g, 4.0);
    const double ratio_face = std::pow(s_face.summary().max_doppler_g / s_face.summary().min_doppler_g, 4.0);
    const double nt_peak = evalNovikovThorneTempNorm(1.361 * s_edge.summary().isco_r_rs, s_edge.summary().isco_r_rs);
    const double nt_in = evalNovikovThorneTempNorm(0.95 * s_edge.summary().isco_r_rs, s_edge.summary().isco_r_rs);

    std::cout << "[Doppler & Novikov-Thorne] Edge-on I_max/I_min=" << ratio_edge
              << "x vs Face-on=" << ratio_face << "x | NT(peak)=" << nt_peak << " NT(<ISCO)=" << nt_in << "\n";
    if (!s_edge.summary().all_finite || !s_face.summary().all_finite) return 6;
    if (!(ratio_edge > 8.0 && ratio_edge > ratio_face * 4.0)) return 7;
    if (!(nt_peak > 0.98 && nt_in == 0.0)) return 8;
  }

  std::cout << "ALL BLACK HOLE GR LENSING 3D TESTS PASSED!\n";
  return 0;
}
