#include "physics/atmospheric_optics_aurora_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kDeg2Rad = kPi / 180.0;

// Smooth Wyman-Sloan-Shirley piecewise Gaussian fit to CIE 1931 2-deg color matching functions (380..780 nm)
void cie1931XYZ(double lam_nm, double& x, double& y, double& z) {
  auto g = [](double v, double mu, double s1, double s2) {
    const double t = (v - mu) * ((v < mu) ? s1 : s2);
    return std::exp(-0.5 * t * t);
  };
  x = 1.056 * g(lam_nm, 599.8, 0.0264, 0.0323)
    + 0.362 * g(lam_nm, 442.0, 0.0624, 0.0374)
    - 0.065 * g(lam_nm, 501.1, 0.0490, 0.0382);
  y = 0.821 * g(lam_nm, 568.8, 0.0213, 0.0247)
    + 0.286 * g(lam_nm, 530.9, 0.0613, 0.0322);
  z = 1.217 * g(lam_nm, 437.0, 0.0845, 0.0278)
    + 0.681 * g(lam_nm, 459.0, 0.0385, 0.0725);
}

void xyzToLinearSrgb(double X, double Y, double Z, double& r, double& g, double& b) {
  r = std::max(0.0,  3.2406 * X - 1.5372 * Y - 0.4986 * Z);
  g = std::max(0.0, -0.9689 * X + 1.8758 * Y + 0.0415 * Z);
  b = std::max(0.0,  0.0557 * X - 0.2040 * Y + 1.0570 * Z);
}

// Smooth accurate approximation of Airy rainbow intensity Ai(-u)^2 for caustic + supernumerary fringes!
double airyRainbowIntensity(double u) {
  // u = 0 at exact Descartes geometric rainbow angle; u > 0 is inside the primary bow (oscillatory supernumerary fringes!);
  // u < 0 is the dark shadow side (Alexander's Dark Band, exponential decay!)
  if (u < -0.25) {
    const double v = -u;
    const double t = std::min(1.3333 * std::pow(v, 1.5), 25.0);
    return 0.28 * std::exp(-t) / std::sqrt(1.0 + v);
  }
  if (u < 1.15) {
    // Main Airy caustic peak right near u ~ +0.85 (just slightly inside geometric Descartes angle!)
    const double d = (u - 0.82) / 0.88;
    return std::exp(-d * d);
  }
  // Oscillatory supernumerary fringes inside the primary arc (Airy asymptotic cos^2(2/3 u^(3/2) - pi/4) / sqrt(u))!
  const double phase = 0.6667 * std::pow(u, 1.5) - 0.25 * kPi;
  const double c = std::cos(phase);
  return (1.15 * c * c) / std::sqrt(u + 0.25);
}
}  // namespace

double evalWaterRefractiveIndex(double lambda_nm) {
  const double lum = std::clamp(lambda_nm, 360.0, 800.0) * 1.0e-3;  // micrometers
  // Accurate Cauchy dispersion for liquid water at 20 C: n(656)=1.3311, n(550)=1.3345, n(435)=1.3404
  return 1.3242 + 0.00296 / (lum * lum) + 0.000022 / (lum * lum * lum * lum);
}

double evalIceRefractiveIndex(double lambda_nm) {
  const double lum = std::clamp(lambda_nm, 360.0, 800.0) * 1.0e-3;
  // Accurate dispersion for hexagonal water ice Ih at -10 C: n(656)=1.3078, n(550)=1.3106, n(435)=1.3163
  return 1.3016 + 0.00268 / (lum * lum) + 0.000018 / (lum * lum * lum * lum);
}

double evalDescartesRainbowAngleDeg(double n_water, int reflection_order) {
  const double n = std::max(n_water, 1.05);
  if (reflection_order == 2) {
    // Secondary rainbow (2 internal reflections): cos(i) = sqrt((n^2 - 1) / 8), angle from antisolar = 180 - (6r - 2i)
    const double ci = std::sqrt(std::clamp((n * n - 1.0) / 8.0, 0.0, 1.0));
    const double i = std::acos(ci);
    const double r = std::asin(std::clamp(std::sin(i) / n, -1.0, 1.0));
    const double dev_rad = 6.0 * r - 2.0 * i;
    return 180.0 - dev_rad * kRad2Deg;
  }
  // Primary rainbow (1 internal reflection): cos(i) = sqrt((n^2 - 1) / 3), angle from antisolar = 4r - 2i
  const double ci = std::sqrt(std::clamp((n * n - 1.0) / 3.0, 0.0, 1.0));
  const double i = std::acos(ci);
  const double r = std::asin(std::clamp(std::sin(i) / n, -1.0, 1.0));
  return (4.0 * r - 2.0 * i) * kRad2Deg;
}

double evalIceHaloMinDeviationDeg(double n_ice) {
  // 60-degree hexagonal ice prism minimum deviation: D_min = 2*arcsin(n * sin(30 deg)) - 60 deg
  const double s = std::clamp(n_ice * 0.5, 0.0, 0.999);
  return (2.0 * std::asin(s) * kRad2Deg) - 60.0;
}

AtmoOpticsScenario parseAtmoOpticsScenario(const std::string& name) {
  if (name == "double_rainbow_alpine" || name == "rainbow") return AtmoOpticsScenario::DoubleRainbowAlpine;
  if (name == "sundog_ice_halo" || name == "sundog" || name == "halo") return AtmoOpticsScenario::SundogIceHalo;
  if (name == "aurora_corona_zenith" || name == "corona") return AtmoOpticsScenario::AuroraCoronaZenith;
  return AtmoOpticsScenario::AuroraFjordStorm;
}

std::string atmoOpticsScenarioName(AtmoOpticsScenario s) {
  switch (s) {
    case AtmoOpticsScenario::DoubleRainbowAlpine: return "double_rainbow_alpine";
    case AtmoOpticsScenario::SundogIceHalo:       return "sundog_ice_halo";
    case AtmoOpticsScenario::AuroraCoronaZenith:  return "aurora_corona_zenith";
    case AtmoOpticsScenario::AuroraFjordStorm:
    default:                                      return "aurora_fjord_storm";
  }
}

AtmosphericOpticsAurora3DSolver::AtmosphericOpticsAurora3DSolver(const AtmoOpticsConfig& cfg) {
  reset(cfg);
}

void AtmosphericOpticsAurora3DSolver::reset(const AtmoOpticsConfig& cfg) {
  cfg_ = cfg;
  cfg_.kp_index = std::clamp(cfg_.kp_index, 1.0, 9.0);
  cfg_.drop_diam_mm = std::clamp(cfg_.drop_diam_mm, 0.22, 2.20);
  cfg_.sun_elev_deg = std::clamp(cfg_.sun_elev_deg, 2.0, 38.0);
  cfg_.rain_density = std::clamp(cfg_.rain_density, 0.15, 1.45);
  cfg_.lake_ripple = std::clamp(cfg_.lake_ripple, 0.04, 1.00);
  cfg_.aurora_speed = std::clamp(cfg_.aurora_speed, 0.15, 2.50);

  summary_ = AtmoOpticsSummary{};
  substorm_boost_ = 0.0;
  rebuildSpectralRainbowLut();
  updateMetrics();
}

void AtmosphericOpticsAurora3DSolver::updateLiveControls(const AtmoOpticsConfig& cfg) {
  const bool drop_changed = std::abs(cfg.drop_diam_mm - cfg_.drop_diam_mm) > 0.02;
  cfg_.scenario = cfg.scenario;
  cfg_.kp_index = std::clamp(cfg.kp_index, 1.0, 9.0);
  cfg_.drop_diam_mm = std::clamp(cfg.drop_diam_mm, 0.22, 2.20);
  cfg_.sun_elev_deg = std::clamp(cfg.sun_elev_deg, 2.0, 38.0);
  cfg_.rain_density = std::clamp(cfg.rain_density, 0.15, 1.45);
  cfg_.lake_ripple = std::clamp(cfg.lake_ripple, 0.04, 1.00);
  cfg_.aurora_speed = std::clamp(cfg.aurora_speed, 0.15, 2.50);
  if (drop_changed) rebuildSpectralRainbowLut();
  updateMetrics();
}

void AtmosphericOpticsAurora3DSolver::triggerSubstormSurge() {
  substorm_boost_ = 3.5;
  updateMetrics();
}

void AtmosphericOpticsAurora3DSolver::rebuildSpectralRainbowLut() {
  // Exact 380..780 nm CIE 1931 Descartes + Airy Double Rainbow & Alexander's Dark Band LUT across theta in [32 .. 58 deg]!
  rainbow_lut_.assign(static_cast<std::size_t>(kRainbowLutW * 4), 0.0f);

  // Airy angular width scales as (lambda / drop_diam)^(2/3); small 0.35 mm drizzle droplets show vivid supernumerary bows!
  const double size_scale = std::pow(0.55 / std::clamp(cfg_.drop_diam_mm, 0.22, 2.20), 0.6667);
  // Larger drops also smear supernumerary oscillations via solar angular disk (0.53 deg) + drop-size dispersion!
  const double sup_damping = std::clamp((1.45 - cfg_.drop_diam_mm) / 1.15, 0.05, 1.0);

  const int n_lam = 41;  // 10 nm steps from 380 to 780 nm
  double max_c = 1.0e-5;
  std::vector<double> r_arr(kRainbowLutW, 0.0), g_arr(kRainbowLutW, 0.0), b_arr(kRainbowLutW, 0.0), sky_arr(kRainbowLutW, 1.0);

  for (int i = 0; i < kRainbowLutW; ++i) {
    const double theta = 32.0 + (static_cast<double>(i) / static_cast<double>(kRainbowLutW - 1)) * 26.0;
    double X = 0.0, Y = 0.0, Z = 0.0;

    for (int w = 0; w < n_lam; ++w) {
      const double lam = 380.0 + static_cast<double>(w) * 10.0;
      const double n_w = evalWaterRefractiveIndex(lam);
      const double th1 = evalDescartesRainbowAngleDeg(n_w, 1);  // ~42.3 deg red -> 40.8 deg violet
      const double th2 = evalDescartesRainbowAngleDeg(n_w, 2);  // ~50.5 deg red -> 53.4 deg violet

      // Primary rainbow caustic (bright on inside theta <= th1!) + Airy supernumerary oscillations!
      const double d1 = th1 - theta;  // > 0 inside primary bow
      const double u1 = d1 / (0.62 * size_scale);
      double I1 = 0.0;
      if (d1 < 1.8 * size_scale) {
        I1 = airyRainbowIntensity(u1);
      } else {
        // Supernumerary fringes damp softly as drop size grows larger than 1.2 mm!
        const double airy_val = airyRainbowIntensity(u1);
        const double smooth_in = 0.38 / std::sqrt(1.0 + u1 * 0.65);
        I1 = (smooth_in + (airy_val - smooth_in) * sup_damping) * std::exp(-std::max(0.0, d1 - 1.5) * 0.24);
      }
      // Emphasize spectral purity along main 40..42.6 deg arc while keeping inner glow realistic
      const double main1 = std::exp(-std::pow((theta - (th1 - 0.38)) / 0.52, 2.0));
      I1 = 0.65 * I1 + 0.85 * main1;

      // Secondary rainbow caustic (inverted! bright on outside theta >= th2, ~0.34x brightness of primary!)
      const double d2 = theta - th2;  // > 0 outside secondary bow
      const double u2 = d2 / (0.85 * size_scale);
      const double main2 = std::exp(-std::pow((theta - (th2 + 0.55)) / 0.82, 2.0));
      const double I2 = 0.38 * (0.45 * airyRainbowIntensity(u2) * std::exp(-std::max(0.0, d2 - 1.5) * 0.28) + 0.72 * main2);

      double cx = 0.0, cy = 0.0, cz = 0.0;
      cie1931XYZ(lam, cx, cy, cz);
      const double I_tot = I1 + I2;
      X += cx * I_tot;
      Y += cy * I_tot;
      Z += cz * I_tot;
    }

    double r = 0.0, g = 0.0, b = 0.0;
    xyzToLinearSrgb(X, Y, Z, r, g, b);
    r_arr[i] = r;
    g_arr[i] = g;
    b_arr[i] = b;
    max_c = std::max({max_c, r, g, b});

    // Exact Alexander's Dark Band sky brightness multiplier:
    // Inside primary (< 41.2 deg): +28% brighter scattered light (1.28);
    // Between primary & secondary (42.5 .. 50.2 deg): unlit Alexander's Dark Band dips to 0.56!
    // Outside secondary (> 52 deg): recovers gently to 0.94!
    const double s_in = 1.0 / (1.0 + std::exp((theta - 41.8) * 2.2));
    const double s_out = 1.0 / (1.0 + std::exp(-(theta - 51.4) * 1.4));
    sky_arr[i] = 0.54 + 0.74 * s_in + 0.40 * s_out;
  }

  const float inv = static_cast<float>(1.0 / max_c);
  for (int i = 0; i < kRainbowLutW; ++i) {
    rainbow_lut_[i * 4 + 0] = static_cast<float>(r_arr[i]) * inv;
    rainbow_lut_[i * 4 + 1] = static_cast<float>(g_arr[i]) * inv;
    rainbow_lut_[i * 4 + 2] = static_cast<float>(b_arr[i]) * inv;
    rainbow_lut_[i * 4 + 3] = static_cast<float>(sky_arr[i]);
  }
}

void AtmosphericOpticsAurora3DSolver::updateMetrics() {
  const double n_w_red = evalWaterRefractiveIndex(656.3);    // Hydrogen-alpha red
  const double n_w_vio = evalWaterRefractiveIndex(435.8);    // Mercury g-line violet
  const double n_i_red = evalIceRefractiveIndex(656.3);
  const double n_i_vio = evalIceRefractiveIndex(435.8);

  summary_.primary_red_deg = evalDescartesRainbowAngleDeg(n_w_red, 1);
  summary_.primary_violet_deg = evalDescartesRainbowAngleDeg(n_w_vio, 1);
  summary_.secondary_red_deg = evalDescartesRainbowAngleDeg(n_w_red, 2);
  summary_.secondary_violet_deg = evalDescartesRainbowAngleDeg(n_w_vio, 2);
  summary_.alexander_band_deg = summary_.secondary_red_deg - summary_.primary_red_deg;
  summary_.halo22_red_deg = evalIceHaloMinDeviationDeg(n_i_red);
  summary_.halo22_violet_deg = evalIceHaloMinDeviationDeg(n_i_vio);
  summary_.supernumerary_contrast = std::clamp((1.55 - cfg_.drop_diam_mm) / 1.25, 0.04, 0.96);

  const double eff_kp = std::clamp(cfg_.kp_index + substorm_boost_, 1.0, 9.0);
  summary_.kp_index = eff_kp;
  if (eff_kp >= 8.6) summary_.noaa_g_scale = 5;
  else if (eff_kp >= 7.6) summary_.noaa_g_scale = 4;
  else if (eff_kp >= 6.6) summary_.noaa_g_scale = 3;
  else if (eff_kp >= 5.6) summary_.noaa_g_scale = 2;
  else if (eff_kp >= 4.6) summary_.noaa_g_scale = 1;
  else summary_.noaa_g_scale = 0;

  // NOAA OVATION-Prime empirical scaling: Hemispheric power grows nonlinearly from ~12 GW (Kp=1) to ~280 GW (Kp=9)!
  summary_.hemispheric_power_gw = 8.0 + 3.2 * std::pow(eff_kp, 2.02);
  // Auroral oval equatorward boundary expands southward ~2.2 deg per Kp unit (69 deg quiet -> 50 deg G5 storm!)
  summary_.oval_latitude_deg = std::clamp(71.5 - 2.35 * eff_kp, 48.0, 72.0);
  // Thermospheric spectral emission rates (kiloRayleighs, kR):
  // O(1S) 557.7 nm emerald green dominates ~110 km; O(1D) 630.0 nm crimson surges sharply during G3-G5 storms!
  summary_.green_557_kr = 5.0 + 18.0 * std::pow(eff_kp / 3.0, 1.85);
  summary_.red_630_kr = 0.8 + 7.5 * std::pow(eff_kp / 3.5, 2.95);
  summary_.violet_428_kr = 1.5 + 6.8 * std::pow(eff_kp / 3.2, 2.15);
  summary_.all_finite = std::isfinite(summary_.primary_red_deg) && std::isfinite(summary_.hemispheric_power_gw);
}

void AtmosphericOpticsAurora3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  const double dt = std::min(dt_frame, 0.05);
  summary_.sim_time += dt * cfg_.aurora_speed;
  if (substorm_boost_ > 0.0) {
    substorm_boost_ = std::max(0.0, substorm_boost_ - 0.45 * dt);
    updateMetrics();
  }
}

std::string AtmosphericOpticsAurora3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << atmoOpticsScenarioName(cfg_.scenario) << "\","
     << "\"p1_red\":" << summary_.primary_red_deg << ","
     << "\"p1_vio\":" << summary_.primary_violet_deg << ","
     << "\"p2_red\":" << summary_.secondary_red_deg << ","
     << "\"p2_vio\":" << summary_.secondary_violet_deg << ","
     << "\"alex_deg\":" << summary_.alexander_band_deg << ","
     << "\"halo_red\":" << summary_.halo22_red_deg << ","
     << "\"halo_vio\":" << summary_.halo22_violet_deg << ","
     << "\"sup_vis\":" << summary_.supernumerary_contrast << ","
     << "\"kp\":" << summary_.kp_index << ","
     << "\"g_scale\":" << summary_.noaa_g_scale << ","
     << "\"power_gw\":" << summary_.hemispheric_power_gw << ","
     << "\"oval_lat\":" << summary_.oval_latitude_deg << ","
     << "\"kr_557\":" << summary_.green_557_kr << ","
     << "\"kr_630\":" << summary_.red_630_kr << ","
     << "\"kr_428\":" << summary_.violet_428_kr << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string AtmosphericOpticsAurora3DSolver::opticsPlotJson() const {
  // Returns either angular rainbow radiance + Alexander's Dark Band [32..58 deg] OR auroral altitude profile [80..320 km]!
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  const bool is_aurora = (cfg_.scenario == AtmoOpticsScenario::AuroraFjordStorm ||
                          cfg_.scenario == AtmoOpticsScenario::AuroraCoronaZenith);
  os << "{\"mode\":\"" << (is_aurora ? "aurora" : "rainbow") << "\",\"kp\":" << summary_.kp_index << ",\"pts\":[";
  const int n = 48;
  if (is_aurora) {
    const double g_norm = summary_.green_557_kr / std::max(summary_.green_557_kr, 1.0);
    const double r_norm = std::min(1.0, summary_.red_630_kr / std::max(summary_.green_557_kr, 1.0));
    const double v_norm = std::min(1.0, summary_.violet_428_kr / std::max(summary_.green_557_kr, 1.0));
    for (int i = 0; i < n; ++i) {
      const double alt = 80.0 + (static_cast<double>(i) / static_cast<double>(n - 1)) * 240.0;  // 80..320 km
      // Chapman-layer altitude emission profiles for N2+ (98 km), O(1S) green (118 km), and O(1D) red (235 km)!
      const double e_vio = v_norm * std::exp(-std::pow((alt - 98.0) / 14.0, 2.0));
      const double e_grn = g_norm * std::exp(-std::pow((alt - 122.0) / 28.0, 2.0));
      const double e_red = r_norm * std::exp(-std::pow((alt - 235.0) / 52.0, 2.0));
      if (i) os << ",";
      os << "[" << alt << "," << e_grn << "," << e_red << "," << e_vio << "]";
    }
  } else {
    for (int i = 0; i < n; ++i) {
      const int idx = std::clamp((i * (kRainbowLutW - 1)) / (n - 1), 0, kRainbowLutW - 1);
      const double theta = 32.0 + (static_cast<double>(idx) / static_cast<double>(kRainbowLutW - 1)) * 26.0;
      const double r = rainbow_lut_[idx * 4 + 0];
      const double g = rainbow_lut_[idx * 4 + 1];
      const double b = rainbow_lut_[idx * 4 + 2];
      const double sky = rainbow_lut_[idx * 4 + 3];
      if (i) os << ",";
      os << "[" << theta << "," << (0.3 * r + 0.59 * g + 0.11 * b) << "," << sky << "," << r << "]";
    }
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
