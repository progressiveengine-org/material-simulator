// SPDX-License-Identifier: AGPL-3.0-only
//
// Scene 120 (Tab #76): SOTA 3D Solar Surface, Sunspot Magnetoconvection & Coronal MHD Lab
//   (DKIST 4m Granulation, Bipolar Sunspot Wilson Depression, SDO AIA 171/304/131 Coronal Loops & X-Class Flare!)
//
// Governing Solar Astrophysics & Magnetohydrodynamics (MHD):
//   1. Radiative-Convective Photosphere (60 Mm x 60 Mm Active Region AR 3842):
//        - Boiling 1,000 km cellular Rayleigh-Benard convection granules (T_quiet ~ 5778 K, upflows ~6100 K, lanes ~4950 K)
//        - Chandrasekhar magnetoconvection suppression S_B = 1 / (1 + (B / B_crit)^2):
//          3,200 G sunspot umbra cools to ~3600 K (Stefan-Boltzmann flux drops 85% -> jet-black umbra + bright umbral dots!)
//        - Wilson Depression: magnetic pressure P_B = B^2 / (2 mu_0) lowers tau=1 optical surface by 450-650 km
//        - Radial striated Evershed outflow (2.5-6.0 km/s) across inclined penumbral magnetic filaments
//   2. 3D Force-Free Bipolar Coronal Magnetic Arcade & Alfven Wave Propagation:
//        - 36 multi-strand 3D flux-tube arches connecting leading (+B) and trailing (-B) sunspot polarities
//        - Real coronal Alfven speed v_A = B_cor / sqrt(mu_0 * rho_cor) (~600-2,600 km/s)
//   3. Petschek Magnetic Reconnection, X-Class Solar Flare & Eruptive Prominence / CME:
//        - Magnetic shear stores free energy E_free (10^25 J); kink/torus instability triggers reconnection flash (15-24 MK)
//        - Relativistic electron beams ignite blinding twin chromospheric Flare Ribbons along polarity inversion line
//        - Twisted helical prominence flux rope erupts upward (CME 500-1,500 km/s) with post-flare Coronal Rain!
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class SolarScenarioKind : std::uint8_t {
  SunspotCoronalLoops = 0,   // Hero bipolar sunspot group + 36 towering 3D coronal loops + boiling DKIST granules
  DkistGranulationMacro = 1, // Ultra-macro 4m DKIST convection granules, downflow lanes & kilogauss bright points
  XClassFlareReconnection = 2,// Highly sheared arcade -> Petschek reconnection flash (20 MK), twin flare ribbons & rain
  LimbProminenceCME = 3,     // Dramatic curved solar horizon limb + chromospheric spicules + erupting helical CME!
};

enum class SolarSpectralBand : std::uint8_t {
  DkistOptical = 0,   // 5800 K true blackbody golden-caramel DKIST continuum + bright coronal arches
  SdoAia304 = 1,      // He II 304 A (50,000 K): molten crimson-orange chromosphere, spicules & giant prominences
  SdoAia171 = 2,      // Fe IX 171 A (1.0 MK): iconic golden silk coronal magnetic loop arcades
  SdoAia131 = 3,      // Fe XXI 131 A (15 MK): electric cyan-white extreme-UV flare reconnection plasma
  SdoHmiMagneto = 4,  // HMI Magnetogram (+/-3500 G): crisp black/white polarity map + glowing 3D field lines
};

struct SolarSurfaceConfig {
  SolarScenarioKind scenario = SolarScenarioKind::SunspotCoronalLoops;
  SolarSpectralBand spectral_band = SolarSpectralBand::DkistOptical;
  double sunspot_b_gauss = 3200.0;  // Peak vertical magnetic field in leading umbra (800..4500 G)
  double magnetic_shear = 0.65;     // Force-free arcade twist / shear alpha (0.0..1.5)
  double activity_rate = 1.0;       // Convection & Alfven plasma flow tempo multiplier (0.2..2.5)
  double loop_density = 1.0;        // Coronal arcade emission density multiplier (0.2..2.0)
  bool show_earth_scale = false;    // Render true-to-scale 12,742 km Earth reference globe beside the magnetic loops!
};

struct SolarCoronalLoop3D {
  float ax = 0.0f, az = 0.0f;       // Footpoint A (North +B polarity) in world scene coords [-1.5..+1.5]
  float bx = 0.0f, bz = 0.0f;       // Footpoint B (South -B polarity)
  float apex_h = 0.65f;             // Arch apex height above photosphere (scene units; 1 unit = 20,000 km)
  float shear_twist = 0.35f;        // Sigmoidal S-curve twist / helical prominence pitch
  float temp_mk = 1.5f;             // Coronal plasma temperature (MK: 0.05 prominence, 1.5 quiet loop, 20 flare!)
  float brightness = 1.0f;          // Emission measure weight & pulsation phase
  bool is_prominence = false;       // True for eruptive helical prominence / CME flux-rope strands
  bool active = false;
};

struct SolarSurfaceSummary {
  double sim_time_s = 0.0;
  std::string scenario_name = "Active Region AR 3842: Bipolar Sunspots & 3D Coronal Magnetic Loops";
  std::string spectral_name = "DKIST Optical Continuum (5800 K) + Coronal Arcade";
  std::string activity_regime = "STABLE MAGNETOCONVECTION & FORCE-FREE ARCADE";
  std::string outcome = "BOILING 1000-km GRANULES AROUND 3200 G SUNSPOT UMBRA & WILSON DEPRESSION!";

  // Photosphere & Sunspot magnetoconvection metrics
  double quiet_temp_k = 5778.0;
  double umbra_temp_k = 3650.0;
  double penumbra_temp_k = 4920.0;
  double peak_b_gauss = 3200.0;
  double wilson_depth_km = 520.0;
  double evershed_kms = 4.2;
  double granule_upflow_kms = 1.85;
  double flux_contrast_pct = 15.8;  // Umbra / Quiet bolometric flux ratio (T_u / T_q)^4 * 100%

  // Coronal MHD, Reconnection & Solar Flare metrics
  double alfven_speed_kms = 1450.0;
  double corona_temp_mk = 1.6;
  double free_energy_e25j = 1.8;    // Stored non-potential magnetic energy in 10^25 Joules
  double flare_intensity = 0.0;     // 0..1 instantaneous reconnection heating state
  double goes_flux_wm2 = 1.2e-6;    // Soft X-ray GOES 1-8 A flux (W/m2; >= 1e-4 = X-Class!)
  std::string goes_class = "C1.2";
  double cme_speed_kms = 0.0;       // Eruptive prominence / CME lift-off speed (km/s)
  double prominence_height_km = 18000.0;
  int active_loops = 36;
  bool flare_active = false;
};

[[nodiscard]] SolarScenarioKind parseSolarScenario(std::string_view name) noexcept;
[[nodiscard]] SolarSpectralBand parseSolarSpectralBand(int idx) noexcept;

class SolarSurface3DSolver {
 public:
  static constexpr int kGridN = 96;          // 96x96 GL_RGBA32F photosphere state grid (60 Mm x 60 Mm!)
  static constexpr int kMaxLoops = 36;       // 36 volumetric 3D coronal magnetic loops & eruptive prominence strands
  static constexpr double kDomainHalf = 1.5; // Scene half-width [-1.5..+1.5] = 60,000 km (1.0 unit = 20,000 km)
  static constexpr double kKmPerUnit = 20000.0;

  explicit SolarSurface3DSolver(const SolarSurfaceConfig& cfg = {});

  void reset(const SolarSurfaceConfig& cfg);
  void updateLiveControls(const SolarSurfaceConfig& cfg);
  void triggerSolarFlareCME();

  [[nodiscard]] SolarSurfaceSummary step(double dt_s);

  [[nodiscard]] const SolarSurfaceConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const SolarSurfaceSummary& summary() const noexcept { return summary_; }
  [[nodiscard]] const std::vector<float>& gridRgba32f() const noexcept { return grid_rgba32f_; }
  [[nodiscard]] const std::vector<SolarCoronalLoop3D>& loops() const noexcept { return loops_; }
  [[nodiscard]] const std::vector<float>& fluxHistory() const noexcept { return flux_history_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  void initSunspotsAndLoops();
  void evaluatePhotosphereGrid();
  void updateCoronalLoopsAndFlare(double dt);
  void updateSummary();

  SolarSurfaceConfig cfg_{};
  SolarSurfaceSummary summary_{};

  // Bipolar sunspot & satellite pore definitions in scene coords [-1.5..+1.5]
  struct SunspotPole {
    double x = 0.0, z = 0.0;
    double r_umbra = 0.22;
    double r_penumbra = 0.50;
    double b_signed = 3200.0;  // +G (North) or -G (South)
  };
  std::vector<SunspotPole> poles_;
  std::vector<SolarCoronalLoop3D> loops_;
  std::vector<float> grid_rgba32f_;  // kGridN * kGridN * 4: (T_K, Bz_G, height_norm, flare_ribbon)
  std::vector<float> flux_history_;  // Rolling GOES log10(X-ray flux) history for live seismograph plot

  double sim_time_s_ = 0.0;
  double flare_timer_s_ = -1.0;
  double flare_intensity_ = 0.0;
  double cme_lift_ = 0.0;
  double cme_vel_ = 0.0;
  double peak_corona_mk_ = 1.6;
  std::uint32_t rng_ = 0x501A4384u;
};

}  // namespace ms
