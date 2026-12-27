// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/solar_surface_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMu0 = 1.2566370614e-6;         // Vacuum permeability (H/m)
constexpr double kRhoCorona = 1.67e-12;          // Active-region coronal plasma mass density (~1e9 cm^-3 H+)
constexpr double kTQuietSun = 5778.0;            // Effective solar photosphere temperature (K)
constexpr double kBCritConv = 1200.0;            // Chandrasekhar convective suppression field scale (G)

inline double clampD(double v, double lo, double hi) noexcept {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline double nextRand01(std::uint32_t& s) noexcept {
  s = s * 1664525u + 1013904223u;
  return static_cast<double>((s >> 8u) & 0xFFFFu) / 65536.0;
}

inline double hash2D(double x, double z) noexcept {
  const double s = std::sin(x * 127.1 + z * 311.7) * 43758.5453123;
  return s - std::floor(s);
}

inline double smoothNoise2D(double x, double z) noexcept {
  const double ix = std::floor(x), iz = std::floor(z);
  const double fx = x - ix, fz = z - iz;
  const double ux = fx * fx * (3.0 - 2.0 * fx);
  const double uz = fz * fz * (3.0 - 2.0 * fz);
  const double a = hash2D(ix, iz);
  const double b = hash2D(ix + 1.0, iz);
  const double c = hash2D(ix, iz + 1.0);
  const double d = hash2D(ix + 1.0, iz + 1.0);
  return (a + (b - a) * ux) + (c - a + (a - b - c + d) * ux) * uz;
}

std::string formatGoesClass(double flux_wm2) {
  char buf[32];
  if (flux_wm2 >= 1.0e-4) {
    std::snprintf(buf, sizeof(buf), "X%.1f", flux_wm2 / 1.0e-4);
  } else if (flux_wm2 >= 1.0e-5) {
    std::snprintf(buf, sizeof(buf), "M%.1f", flux_wm2 / 1.0e-5);
  } else if (flux_wm2 >= 1.0e-6) {
    std::snprintf(buf, sizeof(buf), "C%.1f", flux_wm2 / 1.0e-6);
  } else {
    std::snprintf(buf, sizeof(buf), "B%.1f", std::max(1.0, flux_wm2 / 1.0e-7));
  }
  return std::string(buf);
}

}  // namespace

SolarScenarioKind parseSolarScenario(std::string_view name) noexcept {
  if (name == "dkist_granulation_macro" || name == "granules") return SolarScenarioKind::DkistGranulationMacro;
  if (name == "xclass_flare_reconnection" || name == "flare") return SolarScenarioKind::XClassFlareReconnection;
  if (name == "limb_prominence_cme" || name == "limb" || name == "prominence") return SolarScenarioKind::LimbProminenceCME;
  return SolarScenarioKind::SunspotCoronalLoops;
}

SolarSpectralBand parseSolarSpectralBand(int idx) noexcept {
  switch (std::clamp(idx, 0, 4)) {
    case 1: return SolarSpectralBand::SdoAia304;
    case 2: return SolarSpectralBand::SdoAia171;
    case 3: return SolarSpectralBand::SdoAia131;
    case 4: return SolarSpectralBand::SdoHmiMagneto;
    default: return SolarSpectralBand::DkistOptical;
  }
}

SolarSurface3DSolver::SolarSurface3DSolver(const SolarSurfaceConfig& cfg) {
  reset(cfg);
}

void SolarSurface3DSolver::reset(const SolarSurfaceConfig& cfg) {
  cfg_ = cfg;
  cfg_.sunspot_b_gauss = clampD(cfg_.sunspot_b_gauss, 600.0, 4600.0);
  cfg_.magnetic_shear = clampD(cfg_.magnetic_shear, 0.0, 1.5);
  cfg_.activity_rate = clampD(cfg_.activity_rate, 0.2, 2.5);
  cfg_.loop_density = clampD(cfg_.loop_density, 0.2, 2.0);

  sim_time_s_ = 0.0;
  flare_timer_s_ = -1.0;
  flare_intensity_ = 0.0;
  cme_lift_ = 0.0;
  cme_vel_ = 0.0;
  peak_corona_mk_ = 1.6;
  rng_ = 0x501A4384u;

  grid_rgba32f_.assign(static_cast<std::size_t>(kGridN * kGridN * 4), 0.0f);
  flux_history_.assign(48u, -5.9f);

  initSunspotsAndLoops();
  if (cfg_.scenario == SolarScenarioKind::XClassFlareReconnection ||
      cfg_.scenario == SolarScenarioKind::LimbProminenceCME) {
    // Begin directly in a rising reconnection / eruptive prominence cycle so the viewport blazes with physics!
    flare_timer_s_ = 0.0;
  }
  evaluatePhotosphereGrid();
  updateSummary();
}

void SolarSurface3DSolver::updateLiveControls(const SolarSurfaceConfig& cfg) {
  cfg_.spectral_band = cfg.spectral_band;
  cfg_.sunspot_b_gauss = clampD(cfg.sunspot_b_gauss, 600.0, 4600.0);
  cfg_.magnetic_shear = clampD(cfg.magnetic_shear, 0.0, 1.5);
  cfg_.activity_rate = clampD(cfg.activity_rate, 0.2, 2.5);
  cfg_.loop_density = clampD(cfg.loop_density, 0.2, 2.0);
  cfg_.show_earth_scale = cfg.show_earth_scale;
  // Scale active pole magnetic strengths live!
  if (poles_.size() >= 4) {
    const double scale = (cfg_.scenario == SolarScenarioKind::DkistGranulationMacro) ? 0.25 : 1.0;
    poles_[0].b_signed = +cfg_.sunspot_b_gauss * scale;
    poles_[1].b_signed = -cfg_.sunspot_b_gauss * 0.90 * scale;
    poles_[2].b_signed = +cfg_.sunspot_b_gauss * 0.56 * scale;
    poles_[3].b_signed = -cfg_.sunspot_b_gauss * 0.52 * scale;
  }
}

void SolarSurface3DSolver::triggerSolarFlareCME() {
  flare_timer_s_ = 0.0;
  cme_lift_ = 0.0;
  cme_vel_ = 0.42 + 0.35 * cfg_.magnetic_shear;
  flare_intensity_ = std::max(flare_intensity_, 0.35);
}

void SolarSurface3DSolver::initSunspotsAndLoops() {
  poles_.clear();
  const double b = cfg_.sunspot_b_gauss;
  const bool macro_quiet = (cfg_.scenario == SolarScenarioKind::DkistGranulationMacro);
  const double b_scale = macro_quiet ? 0.25 : 1.0;

  // Classic beta-gamma-delta bipolar active sunspot group (AR 3842):
  //   Pole 0: Giant leading North (+B) sunspot (~12,000 km umbra = 1 Earth diameter!)
  //   Pole 1: Trailing South (-B) sunspot
  //   Poles 2 & 3: Emerging delta-polarity satellite pores right beside the magnetic neutral line (PIL)
  poles_.push_back(SunspotPole{-0.50, -0.08, macro_quiet ? 0.08 : 0.23, macro_quiet ? 0.16 : 0.52, +b * b_scale});
  poles_.push_back(SunspotPole{+0.52, +0.09, macro_quiet ? 0.07 : 0.20, macro_quiet ? 0.14 : 0.46, -b * 0.90 * b_scale});
  poles_.push_back(SunspotPole{-0.16, +0.26, macro_quiet ? 0.05 : 0.10, macro_quiet ? 0.10 : 0.24, +b * 0.56 * b_scale});
  poles_.push_back(SunspotPole{+0.15, -0.24, macro_quiet ? 0.05 : 0.09, macro_quiet ? 0.10 : 0.22, -b * 0.52 * b_scale});

  // 36 volumetric 3D coronal magnetic loops (0..25: closed dipole arcade; 26..35: twisted helical prominence flux rope!)
  loops_.assign(kMaxLoops, SolarCoronalLoop3D{});
  for (int i = 0; i < 26; ++i) {
    auto& lp = loops_[i];
    lp.active = true;
    lp.is_prominence = false;
    const double u = static_cast<double>(i) / 25.0;
    const double ringA = 0.08 + 0.30 * nextRand01(rng_);
    const double angA = (u * 2.0 * kPi) + (nextRand01(rng_) - 0.5) * 0.45;
    const double ringB = 0.08 + 0.28 * nextRand01(rng_);
    const double angB = angA + kPi + (nextRand01(rng_) - 0.5) * 0.55;

    const bool use_sat = (i >= 20);
    const auto& pA = use_sat ? poles_[2] : poles_[0];
    const auto& pB = use_sat ? poles_[3] : poles_[1];
    const double r_mul = use_sat ? 0.55 : 1.0;

    lp.ax = static_cast<float>(pA.x + std::cos(angA) * ringA * r_mul);
    lp.az = static_cast<float>(pA.z + std::sin(angA) * ringA * r_mul);
    lp.bx = static_cast<float>(pB.x + std::cos(angB) * ringB * r_mul);
    lp.bz = static_cast<float>(pB.z + std::sin(angB) * ringB * r_mul);

    const double span = std::hypot(lp.bx - lp.ax, lp.bz - lp.az);
    const double h_var = 0.44 + 0.48 * nextRand01(rng_);
    lp.apex_h = static_cast<float>(clampD(span * h_var, 0.24, 1.32));
    lp.shear_twist = static_cast<float>((nextRand01(rng_) - 0.5) * 0.25 + 0.45 * cfg_.magnetic_shear);
    lp.temp_mk = static_cast<float>(1.1 + 1.2 * nextRand01(rng_));
    lp.brightness = static_cast<float>(0.65 + 0.65 * nextRand01(rng_));
  }

  // Loops 26..35: Braided Helical Solar Prominence / Eruptive CME Flux Rope soaring high above the bipolar active region!
  for (int i = 26; i < kMaxLoops; ++i) {
    auto& lp = loops_[i];
    lp.active = true;
    lp.is_prominence = true;
    const int k = i - 26;
    const double spread = (static_cast<double>(k) / 9.0 - 0.5);
    lp.ax = static_cast<float>(-0.62 + spread * 0.22);
    lp.az = static_cast<float>(-0.22 + spread * 0.28);
    lp.bx = static_cast<float>(+0.64 + spread * 0.22);
    lp.bz = static_cast<float>(+0.20 + spread * 0.28);
    lp.apex_h = static_cast<float>(0.92 + 0.36 * std::cos(spread * 2.2) + 0.08 * (k % 3));
    lp.shear_twist = static_cast<float>(0.75 + 0.45 * cfg_.magnetic_shear + 0.18 * spread);
    lp.temp_mk = 0.08f;  // Cool dense 50,000-80,000 K chromospheric prominence plasma!
    lp.brightness = static_cast<float>(0.85 + 0.35 * (1.0 - std::abs(spread)));
  }
}

void SolarSurface3DSolver::evaluatePhotosphereGrid() {
  const double t = sim_time_s_ * cfg_.activity_rate;
  const double flare = flare_intensity_;
  const bool macro_quiet = (cfg_.scenario == SolarScenarioKind::DkistGranulationMacro);

  for (int iz = 0; iz < kGridN; ++iz) {
    const double vz = (static_cast<double>(iz) + 0.5) / static_cast<double>(kGridN);
    const double wz = -kDomainHalf + vz * (2.0 * kDomainHalf);
    for (int ix = 0; ix < kGridN; ++ix) {
      const double ux = (static_cast<double>(ix) + 0.5) / static_cast<double>(kGridN);
      const double wx = -kDomainHalf + ux * (2.0 * kDomainHalf);

      // 1. Exact sum of signed vertical magnetic field Bz(x, z) from all active sunspot poles + quiet-Sun network!
      double bz = 0.0;
      double penumbra_w = 0.0;
      double umbra_w = 0.0;
      for (const auto& p : poles_) {
        const double dx = wx - p.x;
        const double dz = wz - p.z;
        const double r = std::hypot(dx, dz);
        const double ang = std::atan2(dz, dx);
        // Subtle organic sunspot boundary warping (non-circular real sunspot umbra!)
        const double warp = 1.0 + 0.14 * std::sin(ang * 3.0 + p.x * 4.0) + 0.09 * std::cos(ang * 5.0 - p.z * 6.0);
        const double rw = r / std::max(0.05, warp);

        // Super-Gaussian core for flat-bottomed umbra + broader Gaussian penumbra skirt
        const double u_arg = rw / std::max(0.03, p.r_umbra);
        const double p_arg = rw / std::max(0.06, p.r_penumbra);
        const double u_prof = std::exp(-std::pow(u_arg, 3.2));
        const double p_prof = std::exp(-p_arg * p_arg * 1.45);
        bz += p.b_signed * (0.68 * u_prof + 0.32 * p_prof);
        umbra_w = std::max(umbra_w, u_prof);
        penumbra_w = std::max(penumbra_w, clampD(p_prof - 0.85 * u_prof, 0.0, 1.0));
      }

      // Quiet-Sun intergranular magnetic network (~120 G)
      const double net = smoothNoise2D(wx * 5.5 + t * 0.08, wz * 5.5 - t * 0.06) - 0.5;
      bz += net * 190.0;

      // 2. Chandrasekhar magnetoconvection suppression -> exact sunspot radiative cooling!
      const double b_abs = std::abs(bz);
      const double s_b = 1.0 / (1.0 + (b_abs / kBCritConv) * (b_abs / kBCritConv));
      const double conv_cell = smoothNoise2D(wx * 11.0 + t * 0.22, wz * 11.0 + t * 0.16) - 0.5;
      double temp_k = 3520.0 + (kTQuietSun - 3520.0) * std::pow(s_b, 0.86) + conv_cell * 480.0 * s_b;

      // Faculae / bright magnetic plage ring around active sunspot perimeter!
      const double plage = clampD((penumbra_w * 0.85) * (1.0 - umbra_w) * (b_abs > 280.0 ? 1.0 : 0.0), 0.0, 1.0);
      temp_k += plage * 260.0;

      // 3. Wilson Depression (3D optical-depth depression in kilogauss magnetic field!)
      // Normalized height in [-1.0..+0.4]: -1.0 corresponds to -620 km Wilson depression!
      const double wilson_norm = -(b_abs * b_abs) / (b_abs * b_abs + 1650.0 * 1650.0);
      const double height_norm = wilson_norm + 0.14 * conv_cell * s_b;

      // 4. Twin Chromospheric Flare Ribbons along both sides of the Polarity Inversion Line (PIL, Bz ~ 0 between poles!)
      double ribbon = 0.0;
      if (flare > 0.02 && !macro_quiet) {
        // Two bright ribbons spreading slightly apart on +B and -B flanks of the magnetic neutral line
        const double sep = 0.12 + 0.24 * std::min(1.0, cme_lift_ * 0.8);
        const double d_pil = wx - 0.16 * wz;
        const double r1 = std::exp(-std::pow((d_pil + sep) / 0.10, 2.0));
        const double r2 = std::exp(-std::pow((d_pil - sep) / 0.10, 2.0));
        const double env_z = std::exp(-std::pow(wz / 0.58, 2.0));
        const double knot = 0.65 + 0.35 * smoothNoise2D(wx * 9.0 + t * 0.6, wz * 9.0 - t * 0.5);
        ribbon = clampD((r1 + r2) * env_z * knot * flare * 1.35, 0.0, 1.8);
        temp_k += ribbon * 4200.0;
      }

      const std::size_t off = static_cast<std::size_t>((iz * kGridN + ix) * 4);
      grid_rgba32f_[off + 0u] = static_cast<float>(clampD(temp_k, 3200.0, 14000.0));
      grid_rgba32f_[off + 1u] = static_cast<float>(clampD(bz, -4800.0, 4800.0));
      grid_rgba32f_[off + 2u] = static_cast<float>(height_norm);
      grid_rgba32f_[off + 3u] = static_cast<float>(ribbon);
    }
  }
}

void SolarSurface3DSolver::updateCoronalLoopsAndFlare(double dt) {
  const double rate = cfg_.activity_rate;

  // Automatic flare triggering when magnetic shear exceeds kink-instability threshold (> 1.18) in flare/limb modes
  if (flare_timer_s_ < 0.0 && cfg_.magnetic_shear > 1.18 &&
      cfg_.scenario != SolarScenarioKind::DkistGranulationMacro) {
    flare_timer_s_ = 0.0;
    cme_vel_ = 0.45 + 0.30 * cfg_.magnetic_shear;
  }

  // Petschek Magnetic Reconnection impulsive rise + exponential radiative cooling decay
  if (flare_timer_s_ >= 0.0) {
    flare_timer_s_ += dt * rate;
    const double ft = flare_timer_s_;
    // Impulsive 1.8s reconnection spike -> sustained hot 20 MK post-flare arcade -> gradual cooling
    const double rise = 1.0 - std::exp(-ft * 1.8);
    const double decay = std::exp(-std::max(0.0, ft - 2.2) * 0.22);
    const double b_boost = clampD(cfg_.sunspot_b_gauss / 3000.0, 0.4, 1.5);
    const double shear_boost = clampD(0.55 + 0.65 * cfg_.magnetic_shear, 0.4, 1.5);
    flare_intensity_ = clampD(rise * decay * b_boost * shear_boost, 0.0, 1.25);

    // Eruptive prominence / CME helical flux rope lifts off smoothly inside the observatory viewport!
    const double acc = (ft < 4.2) ? (0.32 * shear_boost) : -0.18;
    cme_vel_ = clampD(cme_vel_ + acc * dt * rate, -0.30, 0.95);
    cme_lift_ = clampD(cme_lift_ + cme_vel_ * dt * rate * 0.42, 0.0, 0.85);

    if (ft > 16.0) {
      if (cfg_.scenario == SolarScenarioKind::XClassFlareReconnection ||
          cfg_.scenario == SolarScenarioKind::LimbProminenceCME) {
        // Loop eruption smoothly in dedicated flare/prominence scenarios so viewer always sees dramatic live MHD!
        flare_timer_s_ = 0.0;
        cme_lift_ = 0.0;
        cme_vel_ = 0.40 + 0.30 * cfg_.magnetic_shear;
      } else {
        flare_timer_s_ = -1.0;
        flare_intensity_ = 0.0;
        cme_lift_ = 0.0;
        cme_vel_ = 0.0;
      }
    }
  } else {
    flare_intensity_ = std::max(0.0, flare_intensity_ - 0.5 * dt);
    cme_lift_ = std::max(0.0, cme_lift_ - 0.4 * dt);
    cme_vel_ = 0.0;
  }

  peak_corona_mk_ = 1.45 + 18.5 * flare_intensity_ * (0.7 + 0.3 * cfg_.magnetic_shear);

  // Update 3D coronal loop heights, magnetic shear twist, heating & prominence eruption!
  for (int i = 0; i < kMaxLoops; ++i) {
    auto& lp = loops_[i];
    if (!lp.active) continue;
    const double breathe = 1.0 + 0.04 * std::sin(sim_time_s_ * 1.1 * rate + i * 0.7);
    if (lp.is_prominence) {
      const int k = i - 26;
      const double spread = (static_cast<double>(k) / 9.0 - 0.5);
      const double base_h = 0.68 + 0.34 * std::cos(spread * 2.2) + 0.05 * (k % 3);
      const double erupt_mul = (cfg_.scenario == SolarScenarioKind::LimbProminenceCME) ? 0.92 : 0.68;
      lp.apex_h = static_cast<float>((base_h + cme_lift_ * erupt_mul) * breathe);
      lp.shear_twist = static_cast<float>(0.68 + 0.55 * cfg_.magnetic_shear + 0.35 * cme_lift_ + 0.16 * spread);
      lp.temp_mk = static_cast<float>(0.07 + 4.8 * flare_intensity_);
      lp.brightness = static_cast<float>((0.88 + 0.65 * flare_intensity_) * cfg_.loop_density);
    } else {
      const double span = std::hypot(lp.bx - lp.ax, lp.bz - lp.az);
      const double base_h = clampD(span * (0.44 + 0.34 * std::sin(i * 1.37) * 0.5 + 0.18), 0.24, 1.12);
      lp.apex_h = static_cast<float>(base_h * breathe * (1.0 + 0.12 * flare_intensity_));
      lp.shear_twist = static_cast<float>(0.42 * cfg_.magnetic_shear * (1.0 - 0.35 * flare_intensity_) + 0.12 * std::sin(i * 2.1));
      // Inner low-lying post-flare loops glow super-hot (10-22 MK) during reconnection!
      const bool inner = (i >= 14);
      lp.temp_mk = static_cast<float>((1.2 + 0.8 * (i % 3) * 0.4) + (inner ? 18.0 : 8.5) * flare_intensity_);
      lp.brightness = static_cast<float>((0.72 + (inner ? 1.45 : 0.65) * flare_intensity_) * cfg_.loop_density);
    }
  }
}

SolarSurfaceSummary SolarSurface3DSolver::step(double dt_s) {
  const double dt = clampD(dt_s, 1e-4, 0.04);
  sim_time_s_ += dt;
  updateCoronalLoopsAndFlare(dt);
  evaluatePhotosphereGrid();
  updateSummary();

  // Record rolling GOES soft X-ray flux history (log10 W/m2) every ~0.12 s
  if (!flux_history_.empty()) {
    const float lg = static_cast<float>(std::log10(std::max(1.0e-8, summary_.goes_flux_wm2)));
    flux_history_.erase(flux_history_.begin());
    flux_history_.push_back(lg);
  }
  return summary_;
}

void SolarSurface3DSolver::updateSummary() {
  double min_t = 1e9, max_b = 0.0, min_h = 0.0;
  for (int i = 0; i < kGridN * kGridN; ++i) {
    const double tk = grid_rgba32f_[static_cast<std::size_t>(i * 4 + 0)];
    const double bz = std::abs(static_cast<double>(grid_rgba32f_[static_cast<std::size_t>(i * 4 + 1)]));
    const double hn = grid_rgba32f_[static_cast<std::size_t>(i * 4 + 2)];
    if (tk < min_t) min_t = tk;
    if (bz > max_b) max_b = bz;
    if (hn < min_h) min_h = hn;
  }

  // Exact coronal Alfven speed v_A = B_cor / sqrt(mu_0 * rho_cor)
  // Active-region coronal loop field B_cor ~ 3.5% of photospheric umbra field (100 G = 0.01 T -> ~2,180 km/s!)
  const double b_cor_tesla = (cfg_.sunspot_b_gauss * 0.030) * 1.0e-4;
  const double v_alfven_ms = b_cor_tesla / std::sqrt(kMu0 * kRhoCorona);

  // Stored non-potential magnetic free energy E_free ~ (B_shear^2 / 2 mu_0) * V_arcade (in 10^25 J!)
  const double b_shear_t = (cfg_.sunspot_b_gauss * 0.14 * cfg_.magnetic_shear) * 1.0e-4;
  const double vol_m3 = 1.6e22;  // ~25 Mm x 25 Mm x 25 Mm active coronal arcade volume
  const double e_free_e25 = ((b_shear_t * b_shear_t) / (2.0 * kMu0) * vol_m3) / 1.0e25;

  // GOES 1-8 A X-ray flux: C1 quiet active region -> X1..X12 during reconnection flash!
  const double base_flux = 1.4e-6 * (cfg_.sunspot_b_gauss / 3000.0);
  const double flare_flux = (flare_intensity_ > 0.02)
                                ? (std::pow(flare_intensity_, 2.2) * 5.8e-4 * (0.6 + 0.5 * cfg_.magnetic_shear))
                                : 0.0;
  const double total_flux = base_flux + flare_flux;

  double max_prom_h = 0.0;
  for (const auto& lp : loops_) {
    if (lp.active && lp.is_prominence && lp.apex_h > max_prom_h) max_prom_h = lp.apex_h;
  }

  summary_.sim_time_s = sim_time_s_;
  summary_.quiet_temp_k = kTQuietSun;
  summary_.umbra_temp_k = min_t;
  summary_.penumbra_temp_k = 0.5 * (min_t + kTQuietSun);
  summary_.peak_b_gauss = max_b;
  summary_.wilson_depth_km = std::abs(min_h) * 620.0;
  summary_.evershed_kms = 2.4 + 3.4 * clampD(max_b / 3500.0, 0.15, 1.2);
  summary_.granule_upflow_kms = 1.65 + 0.45 * cfg_.activity_rate;
  summary_.flux_contrast_pct = std::pow(min_t / kTQuietSun, 4.0) * 100.0;
  summary_.alfven_speed_kms = v_alfven_ms / 1000.0;
  summary_.corona_temp_mk = peak_corona_mk_;
  summary_.free_energy_e25j = e_free_e25;
  summary_.flare_intensity = flare_intensity_;
  summary_.goes_flux_wm2 = total_flux;
  summary_.goes_class = formatGoesClass(total_flux);
  summary_.cme_speed_kms = std::max(0.0, cme_vel_ * 1350.0);
  summary_.prominence_height_km = max_prom_h * kKmPerUnit;
  summary_.active_loops = kMaxLoops;
  summary_.flare_active = (flare_intensity_ > 0.12);

  static const char* kBandNames[5] = {
      "DKIST Optical Continuum (5800 K Blackbody + Corona)",
      "NASA SDO AIA 304 A (He II 50,000 K Chromosphere & Prominence)",
      "NASA SDO AIA 171 A (Fe IX 1.0 MK Gold Coronal Magnetic Loops)",
      "NASA SDO AIA 131 A (Fe XXI 15 MK Extreme-UV Flare Reconnection)",
      "NASA SDO HMI Magnetogram (+/-3500 G Polarity + 3D Arcade)",
  };
  summary_.spectral_name = kBandNames[std::clamp(static_cast<int>(cfg_.spectral_band), 0, 4)];

  if (cfg_.scenario == SolarScenarioKind::DkistGranulationMacro) {
    summary_.scenario_name = "DKIST 4m Ultra-Macro Solar Photosphere: Boiling 1,000 km Convection Granules";
    summary_.activity_regime = "RAYLEIGH-BENARD PLASMA CONVECTION + KILOGAUSS MAGNETIC BRIGHT POINTS";
    summary_.outcome = "HOT 6100 K PLASMA DOMES BOILING UPWARD & SINKING INTO DARK INTERGRANULAR DOWNFLOW LANES!";
  } else if (cfg_.scenario == SolarScenarioKind::XClassFlareReconnection) {
    summary_.scenario_name = "X-Class Solar Flare: Petschek Magnetic Reconnection & Twin Flare Ribbons";
    summary_.activity_regime = summary_.flare_active
                                   ? ("ACTIVE " + summary_.goes_class + " FLARE RECONNECTION (20 MK CURRENT SHEET!)")
                                   : "SHEARED MAGNETIC ARCADE CHARGING FREE ENERGY";
    summary_.outcome = summary_.flare_active
                           ? "MAGNETIC RECONNECTION FLASH! RELATIVISTIC BEAMS IGNITING TWIN CHROMOSPHERIC FLARE RIBBONS!"
                           : "HIGHLY SHEARED FORCE-FREE LOOPS STORING MAGNETIC ENERGY -- CLICK FLARE TO TRIGGER!";
  } else if (cfg_.scenario == SolarScenarioKind::LimbProminenceCME) {
    summary_.scenario_name = "Curved Solar Horizon Limb: Chromospheric Spicules & Giant Eruptive Prominence CME";
    summary_.activity_regime = "HELICAL FLUX-ROPE PROMINENCE LIFT-OFF OVER CURVED SOLAR LIMB";
    summary_.outcome = "COLOSSAL 35,000+ km TWISTED PLASMA PROMINENCE ERUPTING INTO DEEP SPACE ABOVE SPICULE FOREST!";
  } else {
    summary_.scenario_name = "Active Region AR 3842: Bipolar Sunspots (Wilson Depression) & 3D Coronal Loops";
    summary_.activity_regime = summary_.flare_active
                                   ? ("ERUPTING " + summary_.goes_class + " SOLAR FLARE ON BIPOLAR AR 3842!")
                                   : "STABLE BIPOLAR MAGNETOCONVECTION & FORCE-FREE CORONAL ARCADE";
    summary_.outcome = "3200 G MAGNETIC FIELD SUPPRESSES CONVECTION (3650 K UMBRA, -520 km WILSON DEPRESSION) UNDER 3D LOOPS!";
  }
}

std::string SolarSurface3DSolver::statusJson() const {
  char buf[1400];
  std::snprintf(
      buf, sizeof(buf),
      "{\"sim_time_s\":%.2f,\"scenario_name\":\"%s\",\"spectral_name\":\"%s\","
      "\"activity_regime\":\"%s\",\"outcome\":\"%s\","
      "\"quiet_temp_k\":%.0f,\"umbra_temp_k\":%.0f,\"penumbra_temp_k\":%.0f,"
      "\"peak_b_gauss\":%.0f,\"wilson_depth_km\":%.0f,\"evershed_kms\":%.1f,"
      "\"granule_upflow_kms\":%.2f,\"flux_contrast_pct\":%.1f,"
      "\"alfven_speed_kms\":%.0f,\"corona_temp_mk\":%.2f,\"free_energy_e25j\":%.2f,"
      "\"flare_intensity\":%.2f,\"goes_class\":\"%s\",\"cme_speed_kms\":%.0f,"
      "\"prominence_height_km\":%.0f,\"active_loops\":%d,\"flare_active\":%s}",
      summary_.sim_time_s, summary_.scenario_name.c_str(), summary_.spectral_name.c_str(),
      summary_.activity_regime.c_str(), summary_.outcome.c_str(),
      summary_.quiet_temp_k, summary_.umbra_temp_k, summary_.penumbra_temp_k,
      summary_.peak_b_gauss, summary_.wilson_depth_km, summary_.evershed_kms,
      summary_.granule_upflow_kms, summary_.flux_contrast_pct,
      summary_.alfven_speed_kms, summary_.corona_temp_mk, summary_.free_energy_e25j,
      summary_.flare_intensity, summary_.goes_class.c_str(), summary_.cme_speed_kms,
      summary_.prominence_height_km, summary_.active_loops, summary_.flare_active ? "true" : "false");
  return std::string(buf);
}

std::string SolarSurface3DSolver::profileJson() const {
  std::string out = "{\"goes_log\":[";
  for (std::size_t i = 0; i < flux_history_.size(); ++i) {
    if (i) out.push_back(',');
    char b[24];
    std::snprintf(b, sizeof(b), "%.2f", flux_history_[i]);
    out += b;
  }
  char tail[128];
  std::snprintf(tail, sizeof(tail), "],\"goes_class\":\"%s\",\"corona_mk\":%.1f,\"umbra_k\":%.0f}",
                summary_.goes_class.c_str(), summary_.corona_temp_mk, summary_.umbra_temp_k);
  out += tail;
  return out;
}

}  // namespace ms
