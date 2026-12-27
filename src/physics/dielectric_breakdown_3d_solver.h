#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class DielectricScenario : int {
  PmmaCapturedLightning = 0, // 3.5 MV e-beam PMMA acrylic 3D Lichtenberg fractal tree (Bert Hickman!)
  JacobsLadderArc = 1,       // 15 kV rising buoyant thermal plasma arc climbing diverging copper V-horns
  TeslaCoilToroid = 2,       // 500 kV resonant Tesla coil top toroid shooting 3D branching corona leaders
  WoodFractalBurn = 3,       // 2.5 kV dual-electrode wet-walnut Lichtenberg pyrography with ember tips
};

struct DielectricBreakdownConfig {
  DielectricScenario scenario = DielectricScenario::PmmaCapturedLightning;
  double voltage_kv = 3500.0;        // Applied voltage / e-beam potential (2 .. 5000 kV, scenario-scaled)
  double eta_exponent = 2.35;        // DBM dielectric breakdown exponent P ~ |E|^eta (1.0 DLA .. 4.5 bolt)
  double buoyancy_scale = 1.0;       // Thermal convection buoyancy multiplier for Jacob's Ladder (0.3 .. 2.5)
  double pulse_rate_hz = 1.2;        // High-voltage re-discharge / Tesla pulse frequency (0.2 .. 4.0 Hz)
  int led_color_mode = 0;            // 0=Electric Cyan-Blue, 1=Ultraviolet Tesla, 2=Emerald-Aqua, 3=Amber-Gold
  uint32_t seed = 1337u;             // Deterministic PRNG seed for reproducible fractal breakdown
};

struct BreakdownSegment {
  std::array<float, 3> a{};
  std::array<float, 3> b{};
  float radius = 0.002f;       // Strahler / subtree-current tapered filament radius (m)
  float intensity = 1.0f;      // Plasma / frosted-channel luminance (0..2.5)
  float birth_frac = 0.0f;     // Normalized growth order 0..1 for animated leader propagation & pulse wave!
  float heat_ember = 0.0f;     // 0=cold electric blue/cyan plasma, 1=incandescent orange-red carbon ember
  int generation = 0;          // 0=primary DBM trunk/branch, 1=secondary dendritic corona twig
};

struct DielectricBreakdownSummary {
  double sim_time_s = 0.0;
  double applied_kv = 3500.0;
  double peak_field_mv_m = 0.0;       // Peak local electric field E_max (MV/m)
  double fractal_dimension = 1.65;    // Measured 3D mass-radius Hausdorff dimension D_f(eta)!
  double arc_temp_k = 8500.0;         // Active plasma channel temperature (K)
  double arc_height_frac = 0.0;       // Jacob's Ladder arc rise fraction (0=bottom gap .. 1=top quench)
  double arc_length_mm = 0.0;         // Active arc length or total tree path length (mm)
  double discharge_energy_j = 0.0;    // Electrostatic energy released W = 0.5 * C * V^2 (J)
  double growth_progress = 1.0;       // 0..1 leader propagation / pulse progress
  int segment_count = 0;
  int flashover_count = 0;
  bool bridged_gap = false;
  bool all_finite = true;
};

[[nodiscard]] DielectricScenario parseDielectricScenario(const std::string& name);
[[nodiscard]] std::string dielectricScenarioName(DielectricScenario s);
[[nodiscard]] double evalPaschenBreakdownKv(double gap_mm, double pressure_atm = 1.0);

/// Scene 124 (Tab #80): Pure C++26 3D Dielectric Breakdown (Laplace nabla^2 phi = 0 + Niemeyer-Pietronero-Wiesmann
/// DBM P ~ |E|^eta) + Buoyant Thermal Plasma Jacob's Ladder + Tesla Coil Streamers + Walnut Fractal Pyrography!
class DielectricBreakdown3DSolver {
 public:
  static constexpr int kNx = 27;
  static constexpr int kNy = 23;
  static constexpr int kNz = 27;

  explicit DielectricBreakdown3DSolver(const DielectricBreakdownConfig& cfg = {});

  void reset(const DielectricBreakdownConfig& cfg);
  void updateLiveControls(const DielectricBreakdownConfig& cfg);
  void triggerDischargePulse();
  void step(double dt);

  [[nodiscard]] const DielectricBreakdownConfig& config() const { return cfg_; }
  [[nodiscard]] const DielectricBreakdownSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<BreakdownSegment>& segments() const { return segments_; }
  [[nodiscard]] const std::vector<std::array<float, 2>>& fractalScalingCurve() const { return scaling_curve_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string fractalPlotJson() const;

 private:
  void growPmmaLichtenberg3D();
  void growWoodDualLichtenberg();
  void growTeslaStreamers3D(uint32_t frame_seed);
  void initJacobsLadder();
  void stepJacobsLadder(double dt);
  void computeFractalDimension(const std::vector<std::array<float, 3>>& nodes,
                               const std::array<float, 3>& origin);

  DielectricBreakdownConfig cfg_{};
  DielectricBreakdownSummary summary_{};

  std::vector<BreakdownSegment> segments_;
  std::vector<std::array<float, 2>> scaling_curve_;  // (log(r), log(M(r))) for live Hausdorff plot!

  // Animated discharge wave & Jacob's Ladder dynamic 32-node plasma arc state
  double pulse_phase_ = 0.0;
  double tesla_timer_ = 0.0;
  uint32_t dyn_seed_ = 1337u;

  static constexpr int kArcNodes = 32;
  double arc_y_ = 0.04;          // Current vertical height on diverging V-horns (m, 0.04 .. 0.48)
  double arc_vy_ = 0.25;         // Upward thermal buoyancy velocity (m/s)
  double arc_quench_cd_ = 0.0;   // Brief dark pause after top-tip quench before bottom Paschen re-ignition
  std::array<std::array<float, 3>, kArcNodes> arc_pts_{};
};

}  // namespace ms
