#include "physics/fluid_instabilities_lif_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Kelvin-Helmholtz Shear-Layer Vortex Roll-Up (Mixing Growth + Crisp Vorticity + Incompressibility!)
  {
    FluidInstabilitiesConfig c{};
    c.scenario = FluidInstabilityScenario::KelvinHelmholtzShear;
    c.flow_speed = 1.5;
    c.vorticity_conf = 2.6;
    FluidInstabilitiesLif3DSolver s_init(c);
    s_init.reset(c, 0);
    const double mix0 = s_init.summary().mixing_index;

    FluidInstabilitiesLif3DSolver s_dev(c);  // default 68-step developed KH billows!
    const auto& sum = s_dev.summary();
    std::cout << "[Kelvin-Helmholtz] mix0=" << mix0 << " -> mix68=" << sum.mixing_index
              << " | max|w|=" << sum.max_vorticity << " max_div=" << sum.max_divergence << "\n";
    if (!sum.all_finite) return 1;
    if (!(sum.mixing_index > mix0 * 1.45 && sum.max_vorticity > 0.30)) return 2;
    if (!(sum.max_divergence < 0.08)) return 3;
    if (s_dev.fieldTexRGBA().size() != static_cast<std::size_t>(FluidInstabilitiesLif3DSolver::kNx * FluidInstabilitiesLif3DSolver::kNy * 4)) return 4;
  }

  // 2. Rayleigh-Taylor Boussinesq Atwood-Number Scaling (High A=0.72 >> Low A=0.14 kinetic energy & plumes!)
  {
    FluidInstabilitiesConfig c_lo{};
    c_lo.scenario = FluidInstabilityScenario::RayleighTaylorPlume;
    c_lo.atwood_number = 0.14;
    FluidInstabilitiesLif3DSolver s_lo(c_lo);

    FluidInstabilitiesConfig c_hi = c_lo;
    c_hi.atwood_number = 0.72;
    FluidInstabilitiesLif3DSolver s_hi(c_hi);

    std::cout << "[Rayleigh-Taylor] A=0.14 KE=" << s_lo.summary().kinetic_energy
              << " vs A=0.72 KE=" << s_hi.summary().kinetic_energy
              << " | max|w|=" << s_hi.summary().max_vorticity << "\n";
    if (!s_lo.summary().all_finite || !s_hi.summary().all_finite) return 5;
    if (!(s_hi.summary().kinetic_energy > s_lo.summary().kinetic_energy * 2.5)) return 6;
    if (!(s_hi.summary().max_vorticity > 0.20)) return 7;
  }

  // 3. Benard-von Karman Cylinder Vortex Street (No-Slip Solid Mask + Alternating Wake Shedding & Strouhal!)
  {
    FluidInstabilitiesConfig c{};
    c.scenario = FluidInstabilityScenario::VonKarmanVortexStreet;
    c.flow_speed = 1.5;
    c.vorticity_conf = 2.8;
    FluidInstabilitiesLif3DSolver s(c);  // default 124-step vortex street!
    const int cx = static_cast<int>(0.235 * FluidInstabilitiesLif3DSolver::kNx);
    const int cy = FluidInstabilitiesLif3DSolver::kNy / 2;
    const bool cyl_solid = s.isSolidCell(cx, cy);
    const double cyl_vel = s.velocityMagAt(cx, cy);
    const auto& sum = s.summary();
    std::cout << "[von Karman Street] cyl_solid=" << cyl_solid << " cyl_vel=" << cyl_vel
              << " | wake_rms=" << sum.wake_v_rms << " St=" << sum.strouhal_number << " Re=" << sum.reynolds_number << "\n";
    if (!sum.all_finite || !cyl_solid || cyl_vel > 1e-6) return 8;
    if (!(sum.wake_v_rms > 0.025 && sum.strouhal_number > 0.08 && sum.strouhal_number < 0.60)) return 9;
  }

  // 4. Submerged Turbulent LIF Jet (High Shear Vorticity & Pulse Injection Stability)
  {
    FluidInstabilitiesConfig c{};
    c.scenario = FluidInstabilityScenario::SubmergedTurbulentJet;
    c.flow_speed = 1.6;
    FluidInstabilitiesLif3DSolver s(c);
    s.injectPerturbationPulse();
    for (int i = 0; i < 8; ++i) s.step(0.016);
    const auto& sum = s.summary();
    std::cout << "[Submerged LIF Jet] max|w|=" << sum.max_vorticity
              << " enst=" << sum.enstrophy << " KE=" << sum.kinetic_energy << "\n";
    if (!sum.all_finite || !(sum.max_vorticity > 0.40 && sum.enstrophy > 0.004)) return 10;
  }

  std::cout << "ALL NAVIER-STOKES LIF FLUID INSTABILITIES 3D TESTS PASSED!\n";
  return 0;
}
