#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class SupersonicScenario : int {
  BulletOgive = 0,         // 7.62mm boat-tail ogive bullet (Mach 2.5, Ernst Mach Schlieren!)
  BluntCapsuleReentry = 1, // Apollo/Orion blunt heatshield capsule (Mach 3.8 detached bow shock + plasma!)
  RocketMachDiamonds = 2,  // Overexpanded De Laval supersonic rocket nozzle (standing Mach shock diamonds!)
  DoubleWedgeAirfoil = 3,  // 15-deg supersonic diamond airfoil (exact theta-beta-M oblique shock & expansion fan!)
};

enum class SchlierenOpticsMode : int {
  KnifeEdgeBW = 0,      // Classic photographic silver-grey optical Schlieren (grad rho . k)
  RainbowBOS = 1,       // NASA 2D directional Rainbow Color Schlieren
  Shadowgraph = 2,      // Pure second-derivative caustic optical Shadowgraph (Laplacian rho)
  HypersonicPlasma = 3, // Incandescent stagnation plasma / glowing rocket Mach diamonds + Schlieren
};

struct SupersonicSchlierenConfig {
  SupersonicScenario scenario = SupersonicScenario::BulletOgive;
  SchlierenOpticsMode optics_mode = SchlierenOpticsMode::KnifeEdgeBW;
  double mach_number = 2.50;          // Free-stream or nozzle exit Mach (1.2 .. 5.0)
  double angle_of_attack_deg = 0.0;   // Airfoil / bullet angle of attack (-12 .. +12 deg)
  double nozzle_pressure_ratio = 0.58;// p_exit / p_amb for RocketMachDiamonds (0.42 .. 1.75)
  double knife_angle_deg = 12.0;      // Schlieren optical knife-edge orientation (0 .. 180 deg)
  double schlieren_gain = 1.15;       // Optical sensitivity gain (0.4 .. 2.5)
  int warmup_steps = 190;             // Initial HLLC steps so shockwaves are sharp on frame 0
};

struct SupersonicProfilePoint {
  float x = 0.0f;
  float rho_ratio = 1.0f;
  float p_ratio = 1.0f;
  float mach_local = 1.0f;
  float temp_k = 288.0f;
};

struct SupersonicSchlierenSummary {
  double sim_time_s = 0.0;
  double freestream_mach = 2.5;
  double peak_density_ratio = 1.0;
  double peak_pressure_ratio = 1.0;
  double stagnation_temp_k = 288.0;
  double theoretical_rh_rho = 1.0;    // Exact normal Rankine-Hugoniot density jump rho2/rho1
  double theoretical_rh_p = 1.0;      // Exact Rayleigh-Pitot or normal RH pressure ratio
  double shock_angle_deg = 0.0;       // Measured oblique/bow Mach angle (deg)
  double theoretical_angle_deg = 0.0; // Exact analytical theta-beta-M or Mach angle (deg)
  double bow_standoff_over_r = 0.0;   // Detached bow shock standoff Delta/R (for blunt capsule)
  int mach_diamond_count = 0;         // Count of standing pressure peaks in rocket plume
  double drag_coeff_approx = 0.0;     // Integrated surface wave-drag coefficient Cd
  bool all_finite = true;
};

/// Exact analytical aerodynamic reference helpers (ideal gas gamma = 1.4)
[[nodiscard]] double evalNormalShockDensityRatio(double mach, double gamma = 1.4);
[[nodiscard]] double evalNormalShockPressureRatio(double mach, double gamma = 1.4);
[[nodiscard]] double evalRayleighPitotPressureRatio(double mach, double gamma = 1.4);
[[nodiscard]] double evalObliqueShockAngleDeg(double mach, double wedge_half_deg, double gamma = 1.4);

[[nodiscard]] SupersonicScenario parseSupersonicScenario(const std::string& name);
[[nodiscard]] std::string supersonicScenarioName(SupersonicScenario s);

/// Scene 123 (Tab #79): Pure C++26 2D Compressible Euler (2nd-order MUSCL + Minmod + exact HLLC Riemann)
/// Supersonic Wind-Tunnel & Optical Schlieren / Shadowgraph / Mach-Diamond Solver!
class SupersonicSchlieren3DSolver {
 public:
  static constexpr int kGridW = 192;
  static constexpr int kGridH = 112;
  static constexpr double kXMin = -0.55;
  static constexpr double kXMax = 1.45;
  static constexpr double kYMin = -0.58;
  static constexpr double kYMax = 0.58;

  explicit SupersonicSchlieren3DSolver(const SupersonicSchlierenConfig& cfg = {});

  void reset(const SupersonicSchlierenConfig& cfg);
  void updateLiveControls(const SupersonicSchlierenConfig& cfg);
  void step(double dt_frame);

  [[nodiscard]] const SupersonicSchlierenConfig& config() const { return cfg_; }
  [[nodiscard]] const SupersonicSchlierenSummary& summary() const { return summary_; }

  // Texture 1 (kGridW * kGridH * 4 floats): R=rho/rho0, G=drho/dx, B=drho/dy, A=local_Mach
  [[nodiscard]] const std::vector<float>& schlierenFieldRGBA() const { return schlieren_rgba_; }
  // Texture 2 (kGridW * kGridH * 4 floats): R=p/p0, G=T_K/1000, B=Laplacian(rho), A=solid_mask(0..1)
  [[nodiscard]] const std::vector<float>& thermalFieldRGBA() const { return thermal_rgba_; }
  [[nodiscard]] const std::vector<uint8_t>& solidMask() const { return solid_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string profileJson() const;

 private:
  void buildGeometryMask();
  void initializeFlow();
  void advanceEulerStep(double cfl);
  void rebuildOpticalFieldsAndSummary();

  SupersonicSchlierenConfig cfg_{};
  SupersonicSchlierenSummary summary_{};

  double gamma_ = 1.40;
  double dx_ = (kXMax - kXMin) / static_cast<double>(kGridW);
  double dy_ = (kYMax - kYMin) / static_cast<double>(kGridH);

  // Conserved Euler state per cell: [rho, rho*u, rho*v, E]
  std::vector<float> u0_, u1_, u2_, u3_;
  std::vector<float> n0_, n1_, n2_, n3_;
  // Primitive workspace for 2nd-order MUSCL reconstruction
  std::vector<float> pr_, pu_, pv_, pp_;
  std::vector<float> sx0_, sx1_, sx2_, sx3_;
  std::vector<float> sy0_, sy1_, sy2_, sy3_;

  // Immersed solid geometry & exact analytical outward surface normals
  std::vector<uint8_t> solid_;
  std::vector<uint8_t> near_solid_;
  std::vector<float> wall_alpha_;  // Smooth sub-cell slip-wall projection weight (eliminates staircase Mach ripples!)
  std::vector<float> wall_nx_, wall_ny_;

  // GPU-ready optical textures
  std::vector<float> schlieren_rgba_;
  std::vector<float> thermal_rgba_;
  std::vector<SupersonicProfilePoint> profile_;
};

}  // namespace ms
