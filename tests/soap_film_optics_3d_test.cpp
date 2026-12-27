#include "physics/soap_film_optics_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact CIE 1931 Airy-Fresnel Thin-Film Interference Orders (Newton Black Film, Royal Blue, Gold, Magenta!)
  {
    const auto nbf = evalAiryFresnelSoapRGB(15.0, 1.0, 1.333);   // Newton Black Film (~0.4% reflectance!)
    const auto blue = evalAiryFresnelSoapRGB(220.0, 1.0, 1.333); // Strong blue peak, suppressed red!
    const auto gold = evalAiryFresnelSoapRGB(310.0, 1.0, 1.333); // Strong red+green gold, suppressed blue!
    const auto mag = evalAiryFresnelSoapRGB(380.0, 1.0, 1.333);  // Strong red+blue magenta, suppressed green!
    std::cout << "[Airy-Fresnel Newton Series] NBF15nm=(" << nbf[0] << "," << nbf[1] << "," << nbf[2]
              << ") Blue220nm=(" << blue[0] << "," << blue[1] << "," << blue[2]
              << ") Gold310nm=(" << gold[0] << "," << gold[1] << "," << gold[2]
              << ") Mag380nm=(" << mag[0] << "," << mag[1] << "," << mag[2] << ")\n";
    if (!(nbf[0] < 0.01 && nbf[1] < 0.01 && nbf[2] < 0.01)) return 1;
    if (!(blue[2] > blue[0] * 10.0 && blue[2] > blue[1] * 5.0)) return 2;
    if (!(gold[0] > gold[2] * 3.0 && gold[1] > gold[2] * 3.0)) return 3;
    if (!(mag[0] > mag[1] * 4.0 && mag[2] > mag[1] * 2.0)) return 4;
  }

  // 2. Exact Taylor-Culick Rim Retraction Speed v_c = sqrt(2*sigma / (rho*h))!
  {
    const double v500 = evalTaylorCulickSpeed(0.025, 500.0, 1000.0);  // sqrt(0.05 / 5e-4) = 10.00 m/s!
    const double v200 = evalTaylorCulickSpeed(0.025, 200.0, 1000.0);  // 15.81 m/s!
    std::cout << "[Taylor-Culick Speed] h=500nm -> " << v500 << " m/s | h=200nm -> " << v200 << " m/s\n";
    if (!(std::abs(v500 - 10.0) < 0.02)) return 5;
    if (!(v200 > v500 * 1.55)) return 6;
  }

  // 3. Exact Plateau 120-deg Double-Bubble Young-Laplace Curved Septum Radius 1/Rs = 1/R2 - 1/R1!
  {
    const double r1 = 0.27, r2 = 0.18;
    const double rs = evalPlateauSeptumRadius(r1, r2);  // 1/Rs = 1/0.18 - 1/0.27 = 1/0.54 -> Rs = 0.54 m!
    std::cout << "[Plateau Double-Bubble] R1=" << r1 << "m R2=" << r2 << "m -> Septum R_s=" << rs << "m (exact 0.54m)\n";
    if (!(std::abs(rs - 0.54) < 1.0e-4)) return 7;
  }

  // 4. Gravity Drainage -> Newton Black Film Nucleation + Slow-Motion Burst Rim Expansion!
  {
    SoapFilmConfig c{};
    c.scenario = SoapFilmScenario::WireFrameCatenoid;
    c.film_thickness_nm = 340.0;
    c.drainage_rate = 2.0;
    SoapFilmOptics3DSolver s_drain(c);
    for (int k = 0; k < 60; ++k) s_drain.step(0.03);

    SoapFilmConfig cb{};
    cb.scenario = SoapFilmScenario::CulickRimBurst;
    cb.film_thickness_nm = 400.0;
    cb.slowmo_scale = 0.015;
    SoapFilmOptics3DSolver s_burst(cb);
    const double a0 = s_burst.summary().hole_angle_deg;
    for (int k = 0; k < 30; ++k) s_burst.step(0.02);
    const double a1 = s_burst.summary().hole_angle_deg;

    std::cout << "[Drainage & Burst] minH=" << s_drain.summary().min_thickness_nm
              << "nm NBF=" << s_drain.summary().newton_black_pct
              << "% | BurstHole: " << a0 << "deg -> " << a1 << "deg v_c=" << s_burst.summary().culick_speed_ms << "m/s\n";
    if (!s_drain.summary().all_finite || !s_burst.summary().all_finite) return 8;
    if (!(s_drain.summary().min_thickness_nm < 45.0 && s_drain.summary().newton_black_pct > 2.0)) return 9;
    if (!(a1 > a0 + 12.0)) return 10;
  }

  std::cout << "ALL SOAP FILM OPTICS 3D TESTS PASSED!\n";
  return 0;
}
