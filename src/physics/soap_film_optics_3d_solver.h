#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class SoapFilmScenario : int {
  GiantSoapBubble = 0,     // Floating iridescent soap bubble: Rayleigh quadrupole modes & Marangoni swirl!
  DoubleBubblePlateau = 1, // Exact Plateau 120-deg double bubble with Young-Laplace curved septum!
  CulickRimBurst = 2,      // High-speed slow-motion bubble puncture: Taylor-Culick rim retraction & mist spray!
  WireFrameCatenoid = 3,   // Brass wire frame macro vertical soap film + Newton Black Film drainage!
};

struct SoapFilmConfig {
  SoapFilmScenario scenario = SoapFilmScenario::GiantSoapBubble;
  double film_thickness_nm = 420.0;   // Mean soap-film thickness h_0 (120 .. 1100 nm)
  double surface_tension_mn = 25.0;   // Surfactant solution surface tension sigma (18 .. 72 mN/m)
  double refractive_index = 1.333;    // Soap-water refractive index n_film (1.30 .. 1.50)
  double drainage_rate = 1.0;         // Gravity Poiseuille drainage & Marangoni swirl speed (0.1 .. 3.0)
  double radius_ratio = 0.78;         // R2 / R1 for Plateau double bubble (0.50 .. 0.98)
  double slowmo_scale = 0.015;        // Time dilation for Culick burst (0.004 .. 0.05 -> watch 12 m/s rim!)
};

struct BurstMistDroplet {
  std::array<float, 3> pos{};
  std::array<float, 3> vel{};
  float radius = 0.004f;
  float age = 0.0f;
  bool active = false;
};

struct SoapFilmSummary {
  double sim_time_s = 0.0;
  double min_thickness_nm = 40.0;      // Apex thickness (reaches < 35 nm -> Newton Black Film!)
  double max_thickness_nm = 850.0;     // Bottom thickened pooling lip
  double mean_thickness_nm = 420.0;
  double culick_speed_ms = 10.0;       // Exact Taylor-Culick rim speed v_c = sqrt(2*sigma / (rho*h))
  double hole_angle_deg = 0.0;         // Burst opening polar angle (0 .. 180 deg)
  double laplace_dp1_pa = 0.0;         // 4*sigma / R1 excess Laplace pressure (Pa)
  double laplace_dp2_pa = 0.0;         // 4*sigma / R2 excess Laplace pressure (Pa)
  double septum_radius_m = 0.0;        // Exact curved septum radius 1/R_s = 1/R2 - 1/R1 (m)
  double plateau_angle_deg = 120.0;    // Exact Plateau junction angle (120.0 deg!)
  double rayleigh_freq_hz = 0.0;       // Quadrupole capillary oscillation frequency (Hz)
  double newton_black_pct = 0.0;       // % of film area thinner than 45 nm (Newton Black Film)
  bool burst_active = false;
  bool all_finite = true;
};

/// Exact CIE 1931 (380-780 nm) Multi-Beam Airy-Fresnel Thin-Film Reflectance -> linear RGB!
[[nodiscard]] std::array<float, 3> evalAiryFresnelSoapRGB(
    double thickness_nm, double cos_theta_i, double n_film = 1.333);
[[nodiscard]] double evalTaylorCulickSpeed(double surface_tension_n_m, double thickness_nm, double rho = 1000.0);
[[nodiscard]] double evalPlateauSeptumRadius(double r1_m, double r2_m);
[[nodiscard]] SoapFilmScenario parseSoapFilmScenario(const std::string& name);
[[nodiscard]] std::string soapFilmScenarioName(SoapFilmScenario s);

/// Scene 125 (Tab #81): Pure C++26 Exact Spectral Airy-Fresnel Thin-Film Interference (380-780 nm CIE LUT),
/// Marangoni Gravity-Drainage & Newton Black Film PDE, Plateau 120-deg Double-Bubble & Taylor-Culick Burst!
class SoapFilmOptics3DSolver {
 public:
  static constexpr int kGridW = 128;
  static constexpr int kGridH = 128;
  static constexpr int kLutW = 256;    // Thickness 0 .. 1400 nm
  static constexpr int kLutH = 32;     // cos(theta_i) 0.05 .. 1.00
  static constexpr int kMaxDroplets = 180;

  explicit SoapFilmOptics3DSolver(const SoapFilmConfig& cfg = {});

  void reset(const SoapFilmConfig& cfg);
  void updateLiveControls(const SoapFilmConfig& cfg);
  void triggerPunctureBurst();
  void step(double dt);

  [[nodiscard]] const SoapFilmConfig& config() const { return cfg_; }
  [[nodiscard]] const SoapFilmSummary& summary() const { return summary_; }

  // Texture 1 (kGridW * kGridH * 4 floats): R=thickness_nm/1400, G=vorticity, B=terrace_step, A=film_intact
  [[nodiscard]] const std::vector<float>& filmFieldRGBA() const { return film_rgba_; }
  // Texture 2 (kLutW * kLutH * 4 floats): Exact CIE 1931 380-780 nm Airy-Fresnel linear RGB + luminance!
  [[nodiscard]] const std::vector<float>& airyLutRGBA() const { return airy_lut_rgba_; }
  [[nodiscard]] const std::vector<BurstMistDroplet>& droplets() const { return droplets_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string spectrumPlotJson() const;

 private:
  void rebuildAiryFresnelLut();
  void initThicknessField();
  void stepMarangoniDrainage(double dt);
  void stepCulickBurst(double dt);
  void rebuildFieldTextureAndSummary();

  SoapFilmConfig cfg_{};
  SoapFilmSummary summary_{};

  std::vector<float> h_nm_;          // Live film thickness field in nanometers (kGridW * kGridH)
  std::vector<float> h_next_;
  std::vector<float> vort_;          // Marangoni thermal/surfactant swirl field
  std::vector<float> film_rgba_;
  std::vector<float> airy_lut_rgba_;
  std::vector<BurstMistDroplet> droplets_;

  double burst_time_s_ = 0.0;
  double hole_theta_rad_ = 0.0;
  uint32_t rng_state_ = 20261227u;
};

}  // namespace ms
