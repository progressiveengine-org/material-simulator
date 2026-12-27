#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class MetamaterialFdtdScenario : int {
  InvisibilityCloak = 0,     // Pendry Transformation-Optics anisotropic cylindrical cloak hiding a copper PEC cylinder!
  UncloakedScatter = 1,      // Bare PEC copper cylinder without cloak -> strong reflection & deep radar shadow!
  VeselagoSuperlens = 2,     // Drude-Lorentz ADE negative-index (n = -1) flat slab superlens twin-point focusing!
  PhotonicCrystalBend = 3,   // 2D square lattice of sapphire dielectric rods (eps_r = 11.5) with 90-deg bandgap L-bend!
};

struct MetamaterialFdtdConfig {
  MetamaterialFdtdScenario scenario = MetamaterialFdtdScenario::InvisibilityCloak;
  double wavelength_cells = 13.5;  // Optical/microwave wavelength in grid cells (10.0 .. 26.0)
  double cloak_outer_r = 26.0;     // Outer radius R2 of Pendry cloak in cells (18.0 .. 34.0)
  double neg_index_n = -1.0;       // Effective refractive index of Veselago superlens (-1.5 .. +1.5)
  double loss_gamma = 0.03;        // Drude/metamaterial dissipation damping factor (0.005 .. 0.15)
  double relief_height = 0.24;     // 3D electromagnetic wave heightfield elevation amplitude
  bool show_intensity = false;     // Blend time-averaged intensity <E^2> highlight overlay
};

struct MetamaterialFdtdSummary {
  double sim_time = 0.0;
  double peak_ez = 0.0;
  double forward_trans_pct = 0.0;   // Forward wave amplitude in shadow zone vs free space (%)
  double rcs_reduction_db = 0.0;    // Scattering cross-section reduction (negative dB = stealthier!)
  double focus_snr = 1.0;           // Veselago twin-focus SNR or Photonic Crystal 90-deg confinement ratio!
  double effective_index = 1.0;     // Effective metamaterial refractive index n_eff
  int pillar_count = 0;             // Number of 3D sapphire dielectric rods (photonic crystal mode)
  int total_steps = 0;
  bool all_finite = true;
};

struct PhotonicPillar3D {
  float wx = 0.0f;
  float wz = 0.0f;
  float radius = 0.045f;
};

[[nodiscard]] MetamaterialFdtdScenario parseMetamaterialFdtdScenario(const std::string& name);
[[nodiscard]] std::string metamaterialFdtdScenarioName(MetamaterialFdtdScenario s);

/// Scene 141 (Tab #97): Pure C++26 Real-Time 2D/3D Maxwell Yee-Grid FDTD Metamaterials Lab
/// (Pendry Anisotropic Invisibility Cloak, Drude ADE n=-1 Veselago Superlens & 90-deg Photonic Crystal Waveguide)!
class MetamaterialCloakFdtd3DSolver {
 public:
  static constexpr int kNx = 140;
  static constexpr int kNy = 96;

  explicit MetamaterialCloakFdtd3DSolver(const MetamaterialFdtdConfig& cfg = {});

  void reset(const MetamaterialFdtdConfig& cfg, int warmup_steps = -1);
  void updateLiveControls(const MetamaterialFdtdConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const MetamaterialFdtdConfig& config() const { return cfg_; }
  [[nodiscard]] const MetamaterialFdtdSummary& summary() const { return summary_; }
  // 140x96 GL_RGBA32F live Maxwell field: R=Ez signed, G=<Ez^2> intensity, B=material_mask (0=air, 0.35=cloak, 0.65=n<0, 1.0=PEC/rod), A=phase_relief
  [[nodiscard]] const std::vector<float>& fieldTexRGBA() const { return field_rgba_; }
  [[nodiscard]] const std::vector<PhotonicPillar3D>& photonicPillars() const { return pillars_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profilePlotJson() const;

 private:
  void buildMaterialMaps();
  void stepYeeSubstep();
  void rebuildTextureAndMetrics();

  MetamaterialFdtdConfig cfg_{};
  MetamaterialFdtdSummary summary_{};

  std::vector<float> ez_, hx_, hy_, bx_, by_;
  std::vector<float> jz_, mx_, my_;          // Drude ADE auxiliary polarization/magnetization currents (n = -1!)
  std::vector<float> inv_ez_, m_xx_, m_xy_, m_yy_;
  std::vector<float> damp_, intensity_avg_, mat_mask_;
  std::vector<std::uint8_t> pec_mask_;
  std::vector<std::uint8_t> drude_mask_;
  std::vector<float> field_rgba_;
  std::vector<PhotonicPillar3D> pillars_;

  double dt_yee_ = 0.20;
  double omega_src_ = 0.45;
  double wp_sq_ = 0.0;
  double c1_drude_ = 1.0;
  double c2_drude_ = 0.0;
  int step_idx_ = 0;
};

}  // namespace ms
