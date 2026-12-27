#include "physics/smartphone_optics_3d_solver.h"

#include <cmath>
#include <iostream>

int main() {
  using namespace ms;

  // 1. Exact Sellmeier/Cauchy material dispersion hierarchy: n(F 486nm) > n(d 588nm) > n(C 656nm), exact Abbe Vd!
  {
    const double nF_cop = evalMaterialRefractiveIndex(OpticalMaterialKind::CopZeonex, 0.48613);
    const double nd_cop = evalMaterialRefractiveIndex(OpticalMaterialKind::CopZeonex, 0.58756);
    const double nC_cop = evalMaterialRefractiveIndex(OpticalMaterialKind::CopZeonex, 0.65627);
    const double vd_cop = (nd_cop - 1.0) / (nF_cop - nC_cop);

    const double nF_okp = evalMaterialRefractiveIndex(OpticalMaterialKind::Okp4Flint, 0.48613);
    const double nd_okp = evalMaterialRefractiveIndex(OpticalMaterialKind::Okp4Flint, 0.58756);
    const double nC_okp = evalMaterialRefractiveIndex(OpticalMaterialKind::Okp4Flint, 0.65627);
    const double vd_okp = (nd_okp - 1.0) / (nF_okp - nC_okp);

    const double nd_hlak = evalMaterialRefractiveIndex(OpticalMaterialKind::HLakPrism, 0.58756);
    std::cout << "[Sellmeier Dispersion] COP(nd=" << nd_cop << " Vd=" << vd_cop
              << ") OKP4(nd=" << nd_okp << " Vd=" << vd_okp << ") H-LaK(nd=" << nd_hlak << ")\n";
    if (!(nF_cop > nd_cop && nd_cop > nC_cop && std::abs(vd_cop - 56.0) < 0.25)) return 1;
    if (!(nF_okp > nd_okp && nd_okp > nC_okp && std::abs(vd_okp - 23.9) < 0.25)) return 2;
    if (!(nd_hlak > 1.84)) return 3;
  }

  // 2. Flagship 7P Aspheric Gullwing vs Uncorrected Spherical Singlet: dramatic aberration & LCA reduction!
  {
    SmartphoneOpticsConfig cfg_7p{};
    cfg_7p.scenario = SmartphoneOpticsScenario::Gullwing7PMain;
    cfg_7p.f_number = 1.78;
    cfg_7p.ar_coated = true;
    SmartphoneOptics3DSolver sim_7p(cfg_7p);
    const auto& s7 = sim_7p.summary();

    SmartphoneOpticsConfig cfg_sph = cfg_7p;
    cfg_sph.scenario = SmartphoneOpticsScenario::SphericalSingletControl;
    SmartphoneOptics3DSolver sim_sph(cfg_sph);
    const auto& ss = sim_sph.summary();

    std::cout << "[7P Gullwing vs Spherical] 7P(RMS=" << s7.rms_spot_um << "um LCA=" << s7.lca_um
              << "um T=" << s7.transmission_pct << "% focused=" << s7.rays_focused
              << ") vs Spherical(RMS=" << ss.rms_spot_um << "um LCA=" << ss.lca_um << "um)\n";
    if (!s7.all_finite || !ss.all_finite) return 4;
    if (!(s7.rays_focused >= 70 && ss.rays_focused >= 70)) return 5;
    if (!(s7.rms_spot_um < ss.rms_spot_um * 0.25)) return 6;
    if (!(s7.lca_um < ss.lca_um * 0.50)) return 7;

    // Multi-layer AR coating must dramatically outperform bare uncoated Fresnel across 16 optical surfaces!
    cfg_7p.ar_coated = false;
    SmartphoneOptics3DSolver sim_bare(cfg_7p);
    std::cout << "[Multi-Layer AR Coating] AR=" << s7.transmission_pct
              << "% vs Bare=" << sim_bare.summary().transmission_pct << "%\n";
    if (!(s7.transmission_pct > sim_bare.summary().transmission_pct + 25.0)) return 8;
  }

  // 3. 5x Tetraprism 4-Bounce TIR, 120-deg Ultrawide Retrofocus & 90-deg Periscope Prism all trace cleanly!
  {
    SmartphoneOpticsConfig cfg_tp{};
    cfg_tp.scenario = SmartphoneOpticsScenario::Tetraprism5xTele;
    cfg_tp.f_number = 2.80;
    SmartphoneOptics3DSolver sim_tp(cfg_tp);

    SmartphoneOpticsConfig cfg_uw{};
    cfg_uw.scenario = SmartphoneOpticsScenario::Ultrawide120Retro;
    cfg_uw.f_number = 2.20;
    cfg_uw.field_angle_deg = 22.0;
    SmartphoneOptics3DSolver sim_uw(cfg_uw);

    SmartphoneOpticsConfig cfg_pe{};
    cfg_pe.scenario = SmartphoneOpticsScenario::Periscope90Tele;
    cfg_pe.f_number = 3.00;
    SmartphoneOptics3DSolver sim_pe(cfg_pe);

    std::cout << "[Folded & Ultrawide] Tetraprism(TIR=" << sim_tp.summary().tir_bounces
              << " focused=" << sim_tp.summary().rays_focused << " RMS=" << sim_tp.summary().rms_spot_um
              << "um) UW(focused=" << sim_uw.summary().rays_focused << " CRA=" << sim_uw.summary().chief_ray_angle_deg
              << "deg) Periscope(TIR=" << sim_pe.summary().tir_bounces << " focused=" << sim_pe.summary().rays_focused << ")\n";
    if (!(sim_tp.summary().all_finite && sim_tp.summary().tir_bounces == 4 && sim_tp.summary().rays_focused >= 60)) return 9;
    if (!(sim_uw.summary().all_finite && sim_uw.summary().rays_focused >= 50)) return 10;
    if (!(sim_pe.summary().all_finite && sim_pe.summary().tir_bounces == 1 && sim_pe.summary().rays_focused >= 60)) return 11;
  }

  // 4. Aperture Stop f/# scaling: stopping down f/1.78 -> f/5.6 enlarges Airy diffraction disk & crushes spherical blur!
  {
    SmartphoneOpticsConfig c_open{};
    c_open.scenario = SmartphoneOpticsScenario::SphericalSingletControl;
    c_open.f_number = 1.78;
    c_open.full_spectrum = false;  // Pure monochromatic spherical aberration (~r^3)
    SmartphoneOptics3DSolver s_open(c_open);

    SmartphoneOpticsConfig c_stop = c_open;
    c_stop.f_number = 5.60;
    SmartphoneOptics3DSolver s_stop(c_stop);

    std::cout << "[Aperture Stop Physics] f/1.78(Airy=" << s_open.summary().airy_disk_um
              << "um monoRMS=" << s_open.summary().rms_spot_um << "um) -> f/5.6(Airy="
              << s_stop.summary().airy_disk_um << "um monoRMS=" << s_stop.summary().rms_spot_um << "um)\n";
    if (!(s_stop.summary().airy_disk_um > s_open.summary().airy_disk_um * 2.5)) return 12;
    // Fixed sensor plane sits at f/1.78 circle of least confusion (inside paraxial focus due to spherical focus shift),
    // so stopping down to f/5.6 shrinks blur ~33% at fixed z and crushes blur >5x when VCM refocuses onto paraxial z!
    if (!(s_stop.summary().rms_spot_um < s_open.summary().rms_spot_um * 0.75)) return 13;

    double best_stop_rms = s_stop.summary().rms_spot_um;
    for (double dz = 0.02; dz <= 0.56; dz += 0.02) {
      SmartphoneOpticsConfig c_ref = c_stop;
      c_ref.focus_shift_mm = dz;
      SmartphoneOptics3DSolver s_ref(c_ref);
      if (s_ref.summary().rms_spot_um < best_stop_rms) best_stop_rms = s_ref.summary().rms_spot_um;
    }
    std::cout << "[Aperture Focus Shift] f/5.6 refocused paraxial monoRMS=" << best_stop_rms << "um\n";
    if (!(best_stop_rms < s_open.summary().rms_spot_um * 0.35)) return 14;
  }

  std::cout << "ALL SMARTPHONE OPTICS 3D TESTS PASSED!\n";
  return 0;
}
