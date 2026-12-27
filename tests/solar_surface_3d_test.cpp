// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/solar_surface_3d_solver.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace {
void check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "[FAIL] solar_surface_3d_test: %s\n", msg);
    std::exit(1);
  }
}
}  // namespace

int main() {
  using namespace ms;

  // 1. Magnetoconvection Suppression & Wilson Depression: Quiet Sun (~5778 K) vs 3400 G Sunspot Umbra (<4100 K, >420 km deep!)
  {
    SolarSurfaceConfig quiet{};
    quiet.scenario = SolarScenarioKind::DkistGranulationMacro;
    quiet.sunspot_b_gauss = 900.0;
    SolarSurface3DSolver sim_q(quiet);
    const auto sq = sim_q.step(0.03);

    SolarSurfaceConfig spot{};
    spot.scenario = SolarScenarioKind::SunspotCoronalLoops;
    spot.sunspot_b_gauss = 3400.0;
    SolarSurface3DSolver sim_s(spot);
    const auto ss = sim_s.step(0.03);

    std::printf("  [Sunspot Magnetoconvection] Quiet(minT=%.0fK) vs 3400G Spot(Umbra=%.0fK Wilson=%.0fkm FluxRatio=%.1f%%)\n",
                sq.umbra_temp_k, ss.umbra_temp_k, ss.wilson_depth_km, ss.flux_contrast_pct);
    check(ss.umbra_temp_k < 4150.0 && ss.umbra_temp_k < sq.umbra_temp_k - 1000.0 &&
              ss.wilson_depth_km > 400.0 && ss.flux_contrast_pct < 30.0,
          "3400 G sunspot umbra must suppress convection (<4150 K), drop Stefan-Boltzmann flux <30% and form >400 km Wilson depression");
  }

  // 2. Coronal MHD Alfven Velocity Scaling: v_A = B / sqrt(mu_0 * rho) scales linearly with magnetic field B!
  {
    SolarSurfaceConfig lo{};
    lo.sunspot_b_gauss = 1500.0;
    SolarSurface3DSolver sim_lo(lo);
    const auto sl = sim_lo.step(0.03);

    SolarSurfaceConfig hi = lo;
    hi.sunspot_b_gauss = 3600.0;
    SolarSurface3DSolver sim_hi(hi);
    const auto sh = sim_hi.step(0.03);

    const double ratio = sh.alfven_speed_kms / std::max(1.0, sl.alfven_speed_kms);
    std::printf("  [Coronal Alfven Speed] B=1500G(vA=%.0fkm/s) vs B=3600G(vA=%.0fkm/s) ratio=%.2f\n",
                sl.alfven_speed_kms, sh.alfven_speed_kms, ratio);
    check(sl.alfven_speed_kms > 500.0 && sh.alfven_speed_kms > 1800.0 && std::abs(ratio - 2.4) < 0.05,
          "Coronal Alfven velocity must scale exactly linearly with magnetic field B");
  }

  // 3. Petschek Magnetic Reconnection & X-Class Solar Flare: 20 MK spike, GOES X-class flux & CME prominence lift-off!
  {
    SolarSurfaceConfig fl{};
    fl.scenario = SolarScenarioKind::XClassFlareReconnection;
    fl.sunspot_b_gauss = 3600.0;
    fl.magnetic_shear = 1.15;
    SolarSurface3DSolver sim(fl);
    SolarSurfaceSummary s{}, peak{};
    for (int i = 0; i < 120; ++i) {
      s = sim.step(0.03);
      if (s.corona_temp_mk > peak.corona_temp_mk) peak = s;
    }
    std::printf("  [X-Class Solar Flare & CME] PeakT=%.1fMK GOES=%s(%.2e W/m2) CME=%.0fkm/s PromH=%.0fkm\n",
                peak.corona_temp_mk, peak.goes_class.c_str(), peak.goes_flux_wm2,
                peak.cme_speed_kms, s.prominence_height_km);
    check(peak.corona_temp_mk > 14.0 && peak.goes_flux_wm2 >= 1.0e-4 &&
              peak.goes_class[0] == 'X' && peak.cme_speed_kms > 400.0 && s.prominence_height_km > 25000.0,
          "Sheared active region reconnection must reach >14 MK, GOES X-class flux (>=1e-4 W/m2) and launch >400 km/s CME prominence");
  }

  // 4. Curved Limb Prominence Scenario & Grid Finite Verification (96x96 RGBA32F + 36 Coronal Loops)
  {
    SolarSurfaceConfig lm{};
    lm.scenario = SolarScenarioKind::LimbProminenceCME;
    lm.spectral_band = SolarSpectralBand::SdoAia304;
    SolarSurface3DSolver sim(lm);
    SolarSurfaceSummary s{};
    for (int i = 0; i < 70; ++i) s = sim.step(0.03);
    bool all_finite = true;
    for (float v : sim.gridRgba32f()) {
      if (!std::isfinite(v)) { all_finite = false; break; }
    }
    std::printf("  [Limb Prominence & Grid Audit] loops=%d promH=%.0fkm grid=%zu finite=%d\n",
                s.active_loops, s.prominence_height_km, sim.gridRgba32f().size(), all_finite ? 1 : 0);
    check(all_finite && s.active_loops == 36 && s.prominence_height_km > 22000.0,
          "All 96x96 photosphere float grid values must stay finite with 36 active 3D coronal loops");
  }

  std::printf("[PASS] solar_surface_3d_test: DKIST magnetoconvection & Wilson depression, coronal Alfven MHD scaling, X-class flare reconnection & eruptive limb prominence verified!\n");
  return 0;
}
