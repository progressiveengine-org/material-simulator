#include "physics/acoustic_levitation_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact airborne wavelength / wavenumber at 40 kHz and the Nyquist array pitch requirement.
  {
    const double lam = evalAcousticWavelengthM(40000.0);
    const double k = 2.0 * 3.14159265358979323846 / lam;
    AcousticLevitationConfig c{};
    c.freq_hz = 40000.0;
    AcousticLevitation3DSolver s(c);
    std::cout << "[Wavelength] lambda=" << (lam * 1000.0) << " mm | k=" << k
              << " 1/m | pitch=" << s.summary().array_pitch_mm << " mm\n";
    if (!(std::abs(lam * 1000.0 - 8.575) < 0.01)) return 1;
    if (!(std::abs(s.summary().array_pitch_mm - 4.2875) < 0.01)) return 2;
    if (!(std::abs(s.summary().wavenumber - k) < 0.5)) return 3;
  }

  // 2. Gor'kov standing-wave potential: minima must sit on the pressure NODES (z = lambda/4) and the
  //    trap depth must scale with p0^2 and with the bead volume a^3.
  {
    const double lam = evalAcousticWavelengthM(40000.0);
    const double k = 2.0 * 3.14159265358979323846 / lam;
    const double a = 0.75e-3;
    const double p0 = 2500.0;
    const double u_antinode = evalGorkovStandingWaveJ(a, p0, 0.0, k);
    const double u_node = evalGorkovStandingWaveJ(a, p0, 0.25 * lam, k);
    const double depth = u_antinode - u_node;
    const double u_node_325 = evalGorkovStandingWaveJ(a, 2.0 * p0, 0.25 * lam, k);
    const double depth_2p = evalGorkovStandingWaveJ(a, 2.0 * p0, 0.0, k) - u_node_325;
    const double u_node_2a = evalGorkovStandingWaveJ(2.0 * a, p0, 0.25 * lam, k);
    const double depth_2a = evalGorkovStandingWaveJ(2.0 * a, p0, 0.0, k) - u_node_2a;
    std::cout << "[Gorkov] antinode=" << (u_antinode * 1e9) << " nJ | node=" << (u_node * 1e9)
              << " nJ | depth=" << (depth * 1e9) << " nJ | depth(2p0)=" << (depth_2p * 1e9)
              << " nJ | depth(2a)=" << (depth_2a * 1e9) << " nJ\n";
    if (!(u_antinode > 0.0 && u_node < 0.0)) return 4;
    if (!(std::abs(depth_2p / depth - 4.0) < 1e-6)) return 5;
    if (!(std::abs(depth_2a / depth - 8.0) < 1e-6)) return 6;
  }

  // 3. Radiation force vs weight: the peak force scales with p0^2 but NOT with bead radius (force and weight
  //    both go as a^3), so levitation depends on pressure vs density: 900 Pa cannot hold a dense glass bead.
  {
    AcousticLevitationConfig light{};
    light.bead_radius_mm = 0.75;
    light.bead_density = 1050.0;
    light.pressure_pa = 2500.0;
    AcousticLevitation3DSolver s_light(light);

    AcousticLevitationConfig heavy = light;
    heavy.bead_density = 2200.0;
    heavy.pressure_pa = 900.0;
    AcousticLevitation3DSolver s_heavy(heavy);

    std::cout << "[Force vs Weight] EPS 2500Pa margin=" << s_light.summary().levitation_margin
              << " (levitates=" << (s_light.summary().levitates ? "yes" : "no") << ")"
              << " | dense 900Pa margin=" << s_heavy.summary().levitation_margin
              << " (levitates=" << (s_heavy.summary().levitates ? "yes" : "no") << ")\n";
    if (!s_light.summary().all_finite) return 7;
    if (!(s_light.summary().levitates && s_light.summary().levitation_margin > 1.5)) return 8;
    if (!(!s_heavy.summary().levitates && s_heavy.summary().levitation_margin < 1.0)) return 9;
  }

  // 4. Reconstructed pressure field: the single-beam tractor beam must build a real focus (contrast > 6 dB),
  //    the hologram must place several traps, and the Bessel vortex must carry one quantum of OAM.
  {
    AcousticLevitationConfig c_tractor{};
    c_tractor.scenario = AcousticScenario::SingleBeamVortexTrap;
    AcousticLevitation3DSolver s_tractor(c_tractor);

    AcousticLevitationConfig c_holo{};
    c_holo.scenario = AcousticScenario::HolographicMultiTrap;
    AcousticLevitation3DSolver s_holo(c_holo);

    AcousticLevitationConfig c_bessel{};
    c_bessel.scenario = AcousticScenario::BesselVortexSpinner;
    AcousticLevitation3DSolver s_bessel(c_bessel);

    AcousticLevitationConfig c_stand{};
    c_stand.scenario = AcousticScenario::StandingWaveLevitator;
    AcousticLevitation3DSolver s_stand(c_stand);

    std::cout << "[Reconstructed Field] tractor contrast=" << s_tractor.summary().contrast_db
              << " dB, traps=" << s_tractor.summary().trap_count
              << " | holo traps=" << s_holo.summary().trap_count
              << " | bessel m=" << s_bessel.summary().oam_per_phonon
              << " core=" << s_bessel.summary().trap_radius_mm << " mm"
              << " | standing traps=" << s_stand.summary().trap_count << "\n";
    if (!s_tractor.summary().all_finite || !s_holo.summary().all_finite || !s_bessel.summary().all_finite) return 10;
    if (!(s_tractor.summary().contrast_db > 6.0 && s_tractor.summary().trap_count >= 1)) return 11;
    if (!(s_holo.summary().trap_count >= 4)) return 12;
    if (!(std::abs(s_bessel.summary().oam_per_phonon - 1.0) < 1e-9 &&
          s_bessel.summary().trap_radius_mm > 1.0 && s_bessel.summary().trap_radius_mm < 5.0)) return 13;
    if (!(s_stand.summary().trap_count >= 6)) return 14;
    if (s_tractor.fieldTexRGBA().size() !=
        static_cast<std::size_t>(AcousticLevitation3DSolver::kNx * AcousticLevitation3DSolver::kNy * 4)) return 15;
    if (s_tractor.transducersXZ().size() != 256) return 16;
  }

  // 5. Live trapping must be stable: beads stay inside the field and only jitter by a fraction of a millimetre.
  {
    AcousticLevitationConfig c{};
    c.scenario = AcousticScenario::SingleBeamVortexTrap;
    AcousticLevitation3DSolver s(c);
    for (int i = 0; i < 200; ++i) s.step(0.016);
    bool inside = true;
    for (const auto& b : s.beads()) {
      if (b.y < 0.0 || b.y > s.fieldHeightM() || std::abs(b.x) > 0.5 * s.fieldWidthM()) inside = false;
    }
    std::cout << "[Stability] beads=" << s.beads().size() << " inside=" << (inside ? "yes" : "no")
              << " excursion=" << s.summary().trajectory_mm << " mm\n";
    if (!inside) return 17;
    if (!(s.summary().trajectory_mm > 0.0 && s.summary().trajectory_mm < 2.0)) return 18;
  }

  std::cout << "ALL ULTRASONIC ACOUSTIC LEVITATION & HOLOGRAPHY 3D TESTS PASSED!\n";
  return 0;
}
