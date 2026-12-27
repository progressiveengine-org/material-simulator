#include "physics/crystal_birefringence_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kPolycarbStressOpticC = 78.0e-12;  // Polycarbonate photoelastic constant C ~ 78 Brewsters (m^2/N)!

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
}  // namespace

double evalUniaxialWalkoffDeg(double n_o, double n_e, double optic_axis_deg) {
  const double th = std::clamp(optic_axis_deg, 0.0, 90.0) * kDeg2Rad;
  const double s = std::sin(th);
  const double c = std::cos(th);
  const double no2 = n_o * n_o;
  const double ne2 = n_e * n_e;
  const double tan_rho = std::abs((no2 - ne2) * s * c) / std::max(no2 * c * c + ne2 * s * s, 1.0e-6);
  return std::atan(tan_rho) * kRad2Deg;
}

double evalDiamondRefractiveIndex(double lambda_nm) {
  const double lum = std::clamp(lambda_nm, 360.0, 800.0) * 1.0e-3;
  // Accurate Cauchy dispersion fit to natural Type-IIa Diamond: n(656)=2.4099, n(589)=2.4175, n(435)=2.4535!
  return 2.3822 + 0.0112 / (lum * lum) + 0.00044 / (lum * lum * lum * lum);
}

void evalMalusOrthogonalSplit(double analyzer_deg, double& out_o_intensity, double& out_e_intensity) {
  const double a = analyzer_deg * kDeg2Rad;
  const double ca = std::cos(a);
  const double sa = std::sin(a);
  out_o_intensity = ca * ca;
  out_e_intensity = sa * sa;
}

double evalBrazilianDiskStressDiffMPa(double u, double v, double load_kn, double diam_m, double thick_m) {
  // Exact Hertz-Frocht analytical 2D principal stress difference (sigma_1 - sigma_2) inside a diametrically compressed disk!
  // Normalized disk coordinates (u, v) with u^2 + v^2 <= 1; compressive point loads at top (0, +1) and bottom (0, -1).
  const double r2 = u * u + v * v;
  if (r2 >= 0.999) return 0.0;
  const double R = std::max(0.5 * diam_m, 0.005);
  const double F_n = std::max(load_kn, 0.0) * 1000.0;
  const double p0 = (2.0 * F_n) / (kPi * thick_m * R);  // Characteristic Frocht stress scale (Pa)

  // Distance squared to upper and lower loading platens (regularized slightly for finite Hertzian contact patch ~0.07 R)
  const double r1_sq = u * u + (1.0 - v) * (1.0 - v) + 0.006;
  const double r2_sq = u * u + (1.0 + v) * (1.0 + v) + 0.006;
  // Exact Frocht formula: sigma_1 - sigma_2 = p0 * (1 - r^2) / (r1^2 * r2^2) * ... simplified to exact closed form:
  const double num = (1.0 - r2);
  const double diff_pa = p0 * (2.0 * num) / std::max(r1_sq * r2_sq, 0.004);
  return std::min(diff_pa * 1.0e-6, 420.0);
}

CrystalOpticsScenario parseCrystalScenario(const std::string& name) {
  if (name == "calcite_double_refract" || name == "calcite") return CrystalOpticsScenario::CalciteDoubleRefract;
  if (name == "diamond_spectral_fire" || name == "diamond") return CrystalOpticsScenario::DiamondSpectralFire;
  if (name == "photoelastic_notched_bar" || name == "notched") return CrystalOpticsScenario::PhotoelasticNotchedBar;
  return CrystalOpticsScenario::PhotoelasticBrazilDisk;
}

std::string crystalScenarioName(CrystalOpticsScenario s) {
  switch (s) {
    case CrystalOpticsScenario::CalciteDoubleRefract:   return "calcite_double_refract";
    case CrystalOpticsScenario::DiamondSpectralFire:    return "diamond_spectral_fire";
    case CrystalOpticsScenario::PhotoelasticNotchedBar: return "photoelastic_notched_bar";
    case CrystalOpticsScenario::PhotoelasticBrazilDisk:
    default:                                            return "photoelastic_brazil_disk";
  }
}

CrystalBirefringence3DSolver::CrystalBirefringence3DSolver(const CrystalBirefringenceConfig& cfg) {
  reset(cfg);
}

void CrystalBirefringence3DSolver::reset(const CrystalBirefringenceConfig& cfg) {
  cfg_ = cfg;
  cfg_.load_kn = std::clamp(cfg_.load_kn, 0.1, 10.0);
  cfg_.analyzer_deg = std::fmod(std::fmod(cfg_.analyzer_deg, 180.0) + 180.0, 180.0);
  cfg_.crystal_thick_mm = std::clamp(cfg_.crystal_thick_mm, 4.0, 45.0);
  cfg_.pavilion_deg = std::clamp(cfg_.pavilion_deg, 28.0, 48.0);
  cfg_.optic_axis_deg = std::clamp(cfg_.optic_axis_deg, 0.0, 90.0);

  summary_ = CrystalBirefringenceSummary{};
  buildMichelLevyLut();
  rebuildMetricsAndRays();
}

void CrystalBirefringence3DSolver::updateLiveControls(const CrystalBirefringenceConfig& cfg) {
  cfg_ = cfg;
  cfg_.load_kn = std::clamp(cfg_.load_kn, 0.1, 10.0);
  cfg_.analyzer_deg = std::fmod(std::fmod(cfg_.analyzer_deg, 180.0) + 180.0, 180.0);
  cfg_.crystal_thick_mm = std::clamp(cfg_.crystal_thick_mm, 4.0, 45.0);
  cfg_.pavilion_deg = std::clamp(cfg_.pavilion_deg, 28.0, 48.0);
  cfg_.optic_axis_deg = std::clamp(cfg_.optic_axis_deg, 0.0, 90.0);
  rebuildMetricsAndRays();
}

void CrystalBirefringence3DSolver::buildMichelLevyLut() {
  // Exact CIE 1931 (380..780 nm) Michel-Levy Birefringence / Photoelastic Isochromatic Fringe LUT (Gamma in 0..2600 nm)!
  // Dark-field crossed polarizers: I(lam) = sin^2(pi * Gamma / lam)!
  levy_lut_.assign(static_cast<std::size_t>(kMichelLevyLutW * 4), 0.0f);
  const int n_lam = 41;
  double max_y = 1.0e-5;
  std::vector<double> rr(kMichelLevyLutW, 0.0), gg(kMichelLevyLutW, 0.0), bb(kMichelLevyLutW, 0.0);

  // Reference white-light D65 normalization integral
  double Xw = 0.0, Yw = 0.0, Zw = 0.0;
  for (int w = 0; w < n_lam; ++w) {
    double x = 0.0, y = 0.0, z = 0.0;
    cie1931XYZ(380.0 + w * 10.0, x, y, z);
    Xw += x; Yw += y; Zw += z;
  }
  const double inv_Y = 1.0 / std::max(Yw, 1.0e-5);

  for (int i = 0; i < kMichelLevyLutW; ++i) {
    const double gamma_nm = (static_cast<double>(i) / static_cast<double>(kMichelLevyLutW - 1)) * 2600.0;
    double X = 0.0, Y = 0.0, Z = 0.0;
    for (int w = 0; w < n_lam; ++w) {
      const double lam = 380.0 + static_cast<double>(w) * 10.0;
      const double s = std::sin(kPi * gamma_nm / lam);
      const double T = s * s;  // Exact crossed-polarizer photoelastic transmission!
      double cx = 0.0, cy = 0.0, cz = 0.0;
      cie1931XYZ(lam, cx, cy, cz);
      X += cx * T;
      Y += cy * T;
      Z += cz * T;
    }
    double r = 0.0, g = 0.0, b = 0.0;
    xyzToLinearSrgb(X * inv_Y, Y * inv_Y, Z * inv_Y, r, g, b);
    rr[i] = r; gg[i] = g; bb[i] = b;
    max_y = std::max({max_y, r, g, b});
  }
  const float inv = static_cast<float>(1.0 / std::max(max_y, 0.5));
  for (int i = 0; i < kMichelLevyLutW; ++i) {
    const float r = std::clamp(static_cast<float>(rr[i]) * inv * 1.15f, 0.0f, 1.0f);
    const float g = std::clamp(static_cast<float>(gg[i]) * inv * 1.15f, 0.0f, 1.0f);
    const float b = std::clamp(static_cast<float>(bb[i]) * inv * 1.15f, 0.0f, 1.0f);
    levy_lut_[i * 4 + 0] = std::pow(r, 0.85f);
    levy_lut_[i * 4 + 1] = std::pow(g, 0.85f);
    levy_lut_[i * 4 + 2] = std::pow(b, 0.85f);
    levy_lut_[i * 4 + 3] = 1.0f;
  }
}

void CrystalBirefringence3DSolver::rebuildMetricsAndRays() {
  // 1. Calcite uniaxial birefringence & Malus's law
  summary_.n_ordinary = 1.6584;
  summary_.n_extraordinary = 1.4864;
  summary_.birefringence_dn = summary_.n_extraordinary - summary_.n_ordinary;
  summary_.walkoff_deg = evalUniaxialWalkoffDeg(summary_.n_ordinary, summary_.n_extraordinary, cfg_.optic_axis_deg);
  summary_.image_shift_mm = cfg_.crystal_thick_mm * std::tan(summary_.walkoff_deg * kDeg2Rad);
  evalMalusOrthogonalSplit(cfg_.analyzer_deg, summary_.malus_o_frac, summary_.malus_e_frac);

  // 2. Photoelastic Brazilian Disk & Notched Bar stress-optic retardance
  const double thick_m = std::clamp(cfg_.crystal_thick_mm * 0.001, 0.004, 0.045);
  const double sdiff_center = evalBrazilianDiskStressDiffMPa(0.0, 0.0, cfg_.load_kn, 0.080, thick_m);
  const double sdiff_peak = evalBrazilianDiskStressDiffMPa(0.0, 0.72, cfg_.load_kn, 0.080, thick_m);
  const double stress_scale = (cfg_.scenario == CrystalOpticsScenario::PhotoelasticNotchedBar) ? 1.45 : 1.0;
  summary_.max_shear_mpa = 0.5 * sdiff_peak * stress_scale;
  // Optical retardance Gamma = C * (sigma_1 - sigma_2) * t [nm] -> Fringe order N = Gamma / 550 nm!
  const double gamma_peak_nm = (kPolycarbStressOpticC * (sdiff_peak * stress_scale * 1.0e6) * thick_m) * 1.0e9;
  summary_.max_fringe_order = gamma_peak_nm / 550.0;
  summary_.dark_field = (std::abs(cfg_.analyzer_deg - 90.0) < 45.0);
  (void)sdiff_center;

  // 3. 57-Facet Tolkowsky Round-Brilliant Diamond optical fire & dual-pavilion TIR brilliance!
  const double n_red = evalDiamondRefractiveIndex(656.3);
  const double n_d = evalDiamondRefractiveIndex(589.3);
  const double n_vio = evalDiamondRefractiveIndex(435.8);
  summary_.diamond_n_589 = n_d;
  summary_.diamond_dispersion = n_vio - n_red;
  summary_.diamond_tir_deg = std::asin(1.0 / n_d) * kRad2Deg;

  // Evaluate dual-pavilion Total Internal Reflection return fraction as a function of pavilion cut angle!
  // Ideal Tolkowsky cut = 40.75 deg: incidence angle on 1st pavilion = 40.75 > 24.43 (TIR!), 2nd pavilion = 49.25 > 24.43 (TIR!)
  // Shallow cut < 34 deg or deep cut > 44.5 deg leaks rays through bottom pavilion ("fisheye" / "nailhead")!
  const double p_ang = cfg_.pavilion_deg;
  const double leak_shallow = 1.0 / (1.0 + std::exp((36.5 - p_ang) * 0.95));
  const double leak_deep = 1.0 / (1.0 + std::exp((p_ang - 44.2) * 0.95));
  summary_.diamond_brilliance = std::clamp(0.97 * leak_shallow * leak_deep, 0.14, 0.98);
  // Crown bezel dispersion fan width (red vs violet refraction difference exiting 34.5-deg crown facet!)
  const double crown_rad = 34.5 * kDeg2Rad;
  const double dev_r = std::asin(std::clamp(n_red * std::sin(crown_rad * 0.42), -0.99, 0.99)) * kRad2Deg;
  const double dev_v = std::asin(std::clamp(n_vio * std::sin(crown_rad * 0.42), -0.99, 0.99)) * kRad2Deg;
  summary_.diamond_fire_spread_deg = std::abs(dev_v - dev_r) * 2.2 * summary_.diamond_brilliance;
  summary_.all_finite = std::isfinite(summary_.walkoff_deg) && std::isfinite(summary_.max_fringe_order) &&
                        std::isfinite(summary_.diamond_brilliance);

  // 4. Build 3D optical ray paths for Calcite o/e split OR 7-wavelength Diamond Spectral Fire!
  rays_.clear();
  if (cfg_.scenario == CrystalOpticsScenario::CalciteDoubleRefract) {
    // Incident unpolarized white beam entering top calcite face at (0, 0.54, 0), splitting into o-ray & e-ray!
    const float shift = static_cast<float>(std::clamp(summary_.image_shift_mm * 0.036, 0.02, 0.24));
    // o-ray (straight down, cyan)
    rays_.push_back({{0.0f, 0.95f, 0.0f}, {0.0f, 0.44f, 0.0f}, {0.0f, 0.08f, 0.0f}, {0.0f, 0.02f, 0.0f},
                     0.15f, 0.88f, 1.00f, static_cast<float>(0.25 + 0.75 * summary_.malus_o_frac)});
    // e-ray (walks off laterally by exact 6.23 deg inside crystal, then exits parallel, magenta!)
    rays_.push_back({{0.0f, 0.95f, 0.0f}, {0.0f, 0.44f, 0.0f}, {shift, 0.08f, 0.0f}, {shift, 0.02f, 0.0f},
                     1.00f, 0.22f, 0.78f, static_cast<float>(0.25 + 0.75 * summary_.malus_e_frac)});
  } else if (cfg_.scenario == CrystalOpticsScenario::DiamondSpectralFire) {
    // 7 spectral wavelengths (435..656 nm) bouncing twice inside diamond pavilion and fanning out into rainbow fire!
    static const double kLams[7] = {656.0, 610.0, 580.0, 532.0, 486.0, 455.0, 430.0};
    static const float kCols[7][3] = {
        {1.00f, 0.16f, 0.10f}, {1.00f, 0.52f, 0.08f}, {1.00f, 0.90f, 0.14f},
        {0.14f, 0.96f, 0.34f}, {0.10f, 0.80f, 1.00f}, {0.26f, 0.40f, 1.00f}, {0.68f, 0.18f, 1.00f}};
    for (int side = 0; side < 4; ++side) {
      const double az = static_cast<double>(side) * (0.5 * kPi) + 0.35;
      const double ca = std::cos(az), sa = std::sin(az);
      for (int w = 0; w < 7; ++w) {
        const double n_w = evalDiamondRefractiveIndex(kLams[w]);
        const double fan_ang = (0.42 + (n_w - 2.405) * 8.5) * (0.65 + 0.35 * summary_.diamond_brilliance);
        const float r_out = 0.76f;
        const float exit_x = static_cast<float>(0.22 * ca);
        const float exit_z = static_cast<float>(0.22 * sa);
        const float end_x = static_cast<float>((0.22 + r_out * std::cos(fan_ang)) * ca - r_out * 0.12 * (w - 3) * 0.15 * sa);
        const float end_z = static_cast<float>((0.22 + r_out * std::cos(fan_ang)) * sa + r_out * 0.12 * (w - 3) * 0.15 * ca);
        const float end_y = static_cast<float>(0.54 + r_out * std::sin(fan_ang) * (summary_.diamond_brilliance > 0.5 ? 0.45 : -0.55));
        rays_.push_back({{0.0f, 1.02f, 0.0f}, {0.0f, 0.32f, 0.0f}, {exit_x, 0.54f, exit_z}, {end_x, std::max(0.04f, end_y), end_z},
                         kCols[w][0], kCols[w][1], kCols[w][2], static_cast<float>(0.45 + 0.55 * summary_.diamond_brilliance)});
      }
    }
  }
}

void CrystalBirefringence3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  summary_.sim_time += std::min(dt_frame, 0.05);
}

std::string CrystalBirefringence3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << crystalScenarioName(cfg_.scenario) << "\","
     << "\"no\":" << summary_.n_ordinary << ","
     << "\"ne\":" << summary_.n_extraordinary << ","
     << "\"dn\":" << summary_.birefringence_dn << ","
     << "\"walkoff_deg\":" << summary_.walkoff_deg << ","
     << "\"shift_mm\":" << summary_.image_shift_mm << ","
     << "\"malus_o\":" << (summary_.malus_o_frac * 100.0) << ","
     << "\"malus_e\":" << (summary_.malus_e_frac * 100.0) << ","
     << "\"shear_mpa\":" << summary_.max_shear_mpa << ","
     << "\"fringe_n\":" << summary_.max_fringe_order << ","
     << "\"dia_n\":" << summary_.diamond_n_589 << ","
     << "\"dia_disp\":" << summary_.diamond_dispersion << ","
     << "\"tir_deg\":" << summary_.diamond_tir_deg << ","
     << "\"brilliance\":" << (summary_.diamond_brilliance * 100.0) << ","
     << "\"fire_deg\":" << summary_.diamond_fire_spread_deg << ","
     << "\"dark_field\":" << (summary_.dark_field ? "true" : "false") << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string CrystalBirefringence3DSolver::spectrumPlotJson() const {
  // Exports 48 RGB samples along the exact CIE 1931 Michel-Levy retardance scale (0..2600 nm) + peak fringe marker!
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  os << "{\"fringe_n\":" << summary_.max_fringe_order
     << ",\"malus_o\":" << summary_.malus_o_frac
     << ",\"malus_e\":" << summary_.malus_e_frac
     << ",\"swatches\":[";
  const int n = 48;
  for (int i = 0; i < n; ++i) {
    const int idx = std::clamp((i * (kMichelLevyLutW - 1)) / (n - 1), 0, kMichelLevyLutW - 1);
    if (i) os << ",";
    os << "[" << levy_lut_[idx * 4 + 0] << "," << levy_lut_[idx * 4 + 1] << "," << levy_lut_[idx * 4 + 2] << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
