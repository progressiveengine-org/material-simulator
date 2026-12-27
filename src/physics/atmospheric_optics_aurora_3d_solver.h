#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class AtmoOpticsScenario : int {
  AuroraFjordStorm = 0,     // G4 Geomagnetic Storm 3D volumetric Aurora Borealis (557.7/630/427.8 nm) over arctic fjord lake!
  DoubleRainbowAlpine = 1,  // Exact 42 deg + 51 deg spectral double rainbow, Alexander's Dark Band & Airy supernumerary bows!
  SundogIceHalo = 2,        // 22 deg hexagonal ice-crystal halo (n=1.309), blazing twin parhelia sundogs & upper tangent arc!
  AuroraCoronaZenith = 3,   // Extreme G5 Kp=9 magnetic zenith auroral corona substorm with blazing crimson O(1D) crown!
};

struct AtmoOpticsConfig {
  AtmoOpticsScenario scenario = AtmoOpticsScenario::AuroraFjordStorm;
  double kp_index = 7.5;          // Planetary geomagnetic Kp storm index (1.0 quiet .. 9.0 extreme G5 substorm!)
  double drop_diam_mm = 0.55;     // Raindrop diameter (0.25 .. 2.00 mm — controls Airy supernumerary fringe spacing!)
  double sun_elev_deg = 16.0;     // Solar elevation angle above horizon (2.0 .. 38.0 deg)
  double rain_density = 0.85;     // Rain curtain / ice crystal optical depth (0.15 .. 1.40)
  double lake_ripple = 0.35;      // Alpine fjord lake wind capillary wave roughness (0.05 .. 1.00)
  double aurora_speed = 1.0;      // Magnetospheric substorm curtain drift speed (0.2 .. 2.5)
};

struct AtmoOpticsSummary {
  double sim_time = 0.0;
  double primary_red_deg = 42.34;     // Exact Descartes primary bow red edge (656 nm)
  double primary_violet_deg = 40.78;  // Exact Descartes primary bow violet edge (435 nm)
  double secondary_red_deg = 50.45;   // Exact Descartes inverted secondary bow red edge
  double secondary_violet_deg = 53.36;
  double alexander_band_deg = 8.11;   // Dark unlit angular width between primary & secondary rainbows
  double halo22_red_deg = 21.64;      // Exact 60-deg hexagonal ice-crystal minimum deviation (red)
  double halo22_violet_deg = 22.36;   // Exact 60-deg hexagonal ice-crystal minimum deviation (violet)
  double supernumerary_contrast = 0.0;// Airy interference supernumerary bow visibility inside primary arc
  double kp_index = 7.5;
  int noaa_g_scale = 3;               // NOAA Geomagnetic Storm Scale G0..G5
  double hemispheric_power_gw = 120.0;// Precipitating auroral electron hemispheric power (GW)
  double oval_latitude_deg = 60.5;    // Equatorward auroral oval magnetic latitude (deg)
  double green_557_kr = 85.0;         // O(1S) 557.7 nm emerald emission brightness (kiloRayleighs, ~110 km)
  double red_630_kr = 32.0;           // O(1D) 630.0 nm crimson emission brightness (kiloRayleighs, ~250 km)
  double violet_428_kr = 24.0;        // N2+ 427.8 nm violet lower-hem emission brightness (kiloRayleighs, ~95 km)
  bool all_finite = true;
};

/// Exact visible liquid-water refractive index n_water(lambda_nm) (380..780 nm, IAPWS/Cauchy dispersion)
[[nodiscard]] double evalWaterRefractiveIndex(double lambda_nm);
/// Exact visible hexagonal ice-crystal refractive index n_ice(lambda_nm) (~1.309 at 550 nm)
[[nodiscard]] double evalIceRefractiveIndex(double lambda_nm);
/// Exact Descartes rainbow scattering angle from antisolar point (degrees): order=1 (42 deg) or order=2 (51 deg)
[[nodiscard]] double evalDescartesRainbowAngleDeg(double n_water, int reflection_order);
/// Exact 60-deg hexagonal ice prism minimum deviation angle (degrees, ~22 deg halo!)
[[nodiscard]] double evalIceHaloMinDeviationDeg(double n_ice);
[[nodiscard]] AtmoOpticsScenario parseAtmoOpticsScenario(const std::string& name);
[[nodiscard]] std::string atmoOpticsScenarioName(AtmoOpticsScenario s);

/// Scene 130 (Tab #86): Pure C++26 Atmospheric Spectral Optics & Volumetric Magnetospheric Aurora Borealis Lab!
/// Computes exact 380-780 nm CIE 1931 Descartes-Airy Double Rainbow + Alexander's Dark Band LUT,
/// 22-deg hexagonal ice-crystal sundog halos, and Chapman-layer O(1S)/O(1D)/N2+ auroral emission profiles!
class AtmosphericOpticsAurora3DSolver {
 public:
  static constexpr int kRainbowLutW = 256;  // Scattering angle theta from antisolar point: [32.0 .. 58.0 deg]

  explicit AtmosphericOpticsAurora3DSolver(const AtmoOpticsConfig& cfg = {});

  void reset(const AtmoOpticsConfig& cfg);
  void updateLiveControls(const AtmoOpticsConfig& cfg);
  void triggerSubstormSurge();  // Injects a dramatic G5 Kp=9.0 solar-wind substorm burst!
  void step(double dt_frame);

  [[nodiscard]] const AtmoOpticsConfig& config() const { return cfg_; }
  [[nodiscard]] const AtmoOpticsSummary& summary() const { return summary_; }
  // 256x1 GL_RGBA32F LUT: RGB = CIE 1931 spectral rainbow radiance; A = sky background multiplier (Alexander's Dark Band dip!)
  [[nodiscard]] const std::vector<float>& rainbowLutRGBA() const { return rainbow_lut_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string opticsPlotJson() const;

 private:
  void rebuildSpectralRainbowLut();
  void updateMetrics();

  AtmoOpticsConfig cfg_{};
  AtmoOpticsSummary summary_{};
  std::vector<float> rainbow_lut_;
  double substorm_boost_ = 0.0;
};

}  // namespace ms
