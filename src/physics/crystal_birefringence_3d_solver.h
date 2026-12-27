#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class CrystalOpticsScenario : int {
  PhotoelasticBrazilDisk = 0, // Crossed-polarizer polycarbonate Brazilian disk under diametral compression (Michel-Levy fringes!)
  CalciteDoubleRefract = 1,   // Iceland Spar Calcite rhombohedron (n_o=1.658, n_e=1.486): 6.23 deg e-ray walk-off & Malus's law!
  DiamondSpectralFire = 2,    // 57-facet Tolkowsky Round-Brilliant Cut Diamond (n=2.417, TIR 24.4 deg, 7-color spectral fire!)
  PhotoelasticNotchedBar = 3, // 4-point bending beam with central circular hole (K_t = 3.0 Kirsch stress concentration!)
};

struct CrystalBirefringenceConfig {
  CrystalOpticsScenario scenario = CrystalOpticsScenario::PhotoelasticBrazilDisk;
  double load_kn = 3.2;            // Compressive / bending mechanical load F (0.2 .. 8.0 kN) for photoelasticity
  double analyzer_deg = 90.0;      // Linear analyzer rotation angle relative to polarizer (0..180 deg; 90 = dark-field!)
  double crystal_thick_mm = 24.0;  // Calcite / polycarbonate specimen thickness (6.0 .. 40.0 mm)
  double pavilion_deg = 40.75;     // Diamond pavilion cut angle (30.0 shallow .. 40.75 ideal Tolkowsky .. 46.0 deep)
  double optic_axis_deg = 45.4;    // Calcite optic c-axis angle relative to face normal (0 .. 90 deg)
  bool show_split_rays = true;     // Render 3D split o-ray / e-ray or 7-wavelength diamond spectral fire rays
};

struct CrystalRayPath {
  std::array<float, 3> p0{}, p1{}, p2{}, p3{};
  float r = 1.0f, g = 1.0f, b = 1.0f;
  float intensity = 1.0f;
};

struct CrystalBirefringenceSummary {
  double sim_time = 0.0;
  double n_ordinary = 1.6584;
  double n_extraordinary = 1.4864;
  double birefringence_dn = -0.1720;
  double walkoff_deg = 6.23;         // Exact Huygens-Fresnel Poynting walk-off angle (deg)
  double image_shift_mm = 2.62;      // Lateral separation of doubled o-ray / e-ray images (mm)
  double malus_o_frac = 0.50;        // Normalized o-ray intensity through analyzer
  double malus_e_frac = 0.50;        // Normalized e-ray intensity through analyzer
  double max_shear_mpa = 28.5;       // Peak principal shear stress (sigma_1 - sigma_2)/2 in photoelastic specimen (MPa)
  double max_fringe_order = 4.6;     // Peak Michel-Levy optical fringe order N = Gamma / 550 nm
  double diamond_n_589 = 2.4175;
  double diamond_dispersion = 0.044; // n(435 nm) - n(656 nm)
  double diamond_tir_deg = 24.43;    // Total Internal Reflection critical angle arcsin(1/n)
  double diamond_brilliance = 0.94;  // Fraction of crown-entering rays returned via dual pavilion TIR (0..1)
  double diamond_fire_spread_deg = 3.8;  // Angular rainbow dispersion fan width exiting crown bezel
  bool dark_field = true;
  bool all_finite = true;
};

/// Exact Huygens-Fresnel extraordinary-ray Poynting walk-off angle in uniaxial crystal (degrees)
[[nodiscard]] double evalUniaxialWalkoffDeg(double n_o, double n_e, double optic_axis_deg);
/// Exact Diamond (Carbon) visible Cauchy refractive index n(lambda_nm) (380..780 nm, n_D = 2.4175)
[[nodiscard]] double evalDiamondRefractiveIndex(double lambda_nm);
/// Exact Malus's law transmission intensity for orthogonal o-ray and e-ray through analyzer at angle_deg
void evalMalusOrthogonalSplit(double analyzer_deg, double& out_o_intensity, double& out_e_intensity);
/// Exact 2D Brazilian-disk diametral compression principal stress difference (sigma_1 - sigma_2) [MPa] at normalized (u,v)
[[nodiscard]] double evalBrazilianDiskStressDiffMPa(double u, double v, double load_kn, double diam_m, double thick_m);
[[nodiscard]] CrystalOpticsScenario parseCrystalScenario(const std::string& name);
[[nodiscard]] std::string crystalScenarioName(CrystalOpticsScenario s);

/// Scene 132 (Tab #88): Pure C++26 Crystal Optical Birefringence (Calcite Double Refraction),
/// Crossed-Polarizer Photoelastic Stress-Optic Polariscope (CIE 1931 Michel-Levy LUT) &
/// 57-Facet Tolkowsky Round-Brilliant Cut Diamond Spectral Fire Lab!
class CrystalBirefringence3DSolver {
 public:
  static constexpr int kMichelLevyLutW = 256;  // Optical retardance Gamma in [0 .. 2600 nm]

  explicit CrystalBirefringence3DSolver(const CrystalBirefringenceConfig& cfg = {});

  void reset(const CrystalBirefringenceConfig& cfg);
  void updateLiveControls(const CrystalBirefringenceConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const CrystalBirefringenceConfig& config() const { return cfg_; }
  [[nodiscard]] const CrystalBirefringenceSummary& summary() const { return summary_; }
  // 256x1 GL_RGBA32F Exact CIE 1931 Michel-Levy Photoelastic Color LUT (RGB = dark-field crossed; A = bright-field lum)
  [[nodiscard]] const std::vector<float>& michelLevyLutRGBA() const { return levy_lut_; }
  [[nodiscard]] const std::vector<CrystalRayPath>& rayPaths() const { return rays_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string spectrumPlotJson() const;

 private:
  void buildMichelLevyLut();
  void rebuildMetricsAndRays();

  CrystalBirefringenceConfig cfg_{};
  CrystalBirefringenceSummary summary_{};
  std::vector<float> levy_lut_;
  std::vector<CrystalRayPath> rays_;
};

}  // namespace ms
