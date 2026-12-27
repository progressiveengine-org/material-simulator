#include "physics/lhc_higgs_calorimeter_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Relativistic Lorentz Cyclotron Curvature Scaling: R = p_T / (0.299792 * |q| * B_z)!
  {
    const double r_19 = evalRelativisticHelixRadiusM(30.0, 1, 1.9);
    const double r_38 = evalRelativisticHelixRadiusM(30.0, 1, 3.8);
    const double r_neu = evalRelativisticHelixRadiusM(30.0, 0, 3.8);
    std::cout << "[Cyclotron R] B=1.9T R=" << r_19 << " m | B=3.8T R=" << r_38 << " m | neutral=" << r_neu << " m\n";
    if (!(std::abs((r_38 / r_19) - 0.5) < 1e-6 && r_neu > 1.0e5)) return 1;
  }

  // 2. Higgs Boson Golden Channel (H -> ZZ* -> 4 muons): Exact M_4mu = 125.10 GeV & 4 Muon Chamber Hits!
  {
    LhcConfig c{};
    c.scenario = LhcEventScenario::Higgs4MuGolden;
    c.solenoid_bz_t = 3.8;
    LhcHiggsCalorimeter3DSolver s(c);
    const auto& sum = s.summary();
    std::cout << "[H -> 4mu] M_4mu=" << sum.inv_mass_gev << " GeV (Z1=" << sum.z1_mass_gev
              << ", Z2*=" << sum.z2_mass_gev << ") | muon_hits=" << sum.muon_hits << "\n";
    if (!sum.all_finite) return 2;
    if (!(std::abs(sum.inv_mass_gev - 125.10) < 0.05 && std::abs(sum.z1_mass_gev - 91.19) < 0.05)) return 3;
    if (!(sum.muon_hits == 4 && sum.track_count >= 10)) return 4;
  }

  // 3. Higgs Boson (H -> 2e2mu) ECAL PbWO4 Electromagnetic Towers + Top-Antitop HCAL Hadronic Jets!
  {
    LhcConfig c_em{};
    c_em.scenario = LhcEventScenario::Higgs2E2MuEcal;
    LhcHiggsCalorimeter3DSolver s_em(c_em);

    LhcConfig c_tt{};
    c_tt.scenario = LhcEventScenario::TopAntiTopDijet;
    LhcHiggsCalorimeter3DSolver s_tt(c_tt);

    std::cout << "[Calorimeters] H->2e2mu M=" << s_em.summary().inv_mass_gev << " GeV ECAL=" << s_em.summary().total_ecal_gev
              << " GeV | ttbar HCAL=" << s_tt.summary().total_hcal_gev << " GeV MET=" << s_tt.summary().missing_et_gev << " GeV\n";
    if (!s_em.summary().all_finite || !s_tt.summary().all_finite) return 5;
    if (!(std::abs(s_em.summary().inv_mass_gev - 125.10) < 0.05 && s_em.summary().total_ecal_gev > 15.0)) return 6;
    if (!(s_tt.summary().total_hcal_gev > 80.0 && s_tt.summary().missing_et_gev > 40.0)) return 7;
  }

  // 4. 5.02 TeV Pb-Pb Heavy-Ion Quark-Gluon Plasma High-Multiplicity Splash!
  {
    LhcConfig c{};
    c.scenario = LhcEventScenario::PbPbQgpHeavyIon;
    LhcHiggsCalorimeter3DSolver s(c);
    std::cout << "[Pb-Pb QGP] tracks=" << s.summary().track_count << " towers=" << s.summary().tower_count << "\n";
    if (!s.summary().all_finite || !(s.summary().track_count >= 80)) return 8;
  }

  std::cout << "ALL CERN LHC CMS HIGGS & CALORIMETER 3D TESTS PASSED!\n";
  return 0;
}
