#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ms {

enum class SuperconductorScenario : int {
  MobiusTrack = 0,        // Gleaming 3D N52 Neodymium Mobius strip track: YBCO puck glides right-side up & upside-down!
  InvertedSuspension = 1, // Quantum flux-pinning demonstration: 77 K YBCO puck hanging upside-down below N52 magnet!
  CircularMaglev = 2,     // High-speed superconducting Halbach ring maglev flywheel!
  ThermalQuenchLab = 3,   // Controlled 77 K -> 96 K thermal warming quench over planar Halbach array!
};

enum class SuperconductorMaterial : int {
  YBCO = 0,       // YBa2Cu3O7: T_c = 92 K, J_c0 = 4.2e9 A/m^2 (iconic 77 K LN2 high-Tc ceramic!)
  BSCCO2223 = 1,  // Bi2Sr2Ca2Cu3O10: T_c = 108 K, J_c0 = 2.6e9 A/m^2 (higher Tc, wider temperature margin!)
  MgB2 = 2,       // Magnesium Diboride: T_c = 39 K (quenches immediately at 77 K; requires 20 K LHe/LH2!)
};

struct SuperconductorConfig {
  SuperconductorScenario scenario = SuperconductorScenario::MobiusTrack;
  SuperconductorMaterial material = SuperconductorMaterial::YBCO;
  double temperature_k = 77.0;     // Cryogenic puck temperature T (15.0 .. 120.0 K; 77 K = boiling LN2!)
  double field_tesla = 0.58;       // Surface magnetic flux density B_0 of N52 Halbach track (0.15 .. 1.10 T)
  double cooling_gap_mm = 20.0;    // Field-cooled (FC) quantum-locked equilibrium height h_fc (8.0 .. 38.0 mm)
  double track_speed = 1.05;       // Gliding orbital speed along Mobius/Maglev rail (0.0 .. 2.5)
  double warming_k_per_s = 0.35;   // Ambient cryogenic warming rate (0.0 .. 4.0 K/s)
  bool show_flux_tubes = true;     // Visualize quantized Abrikosov flux-pinning vortex filaments
};

struct CryoMistParticle {
  float x = 0.0f, y = 0.0f, z = 0.0f;
  float vx = 0.0f, vy = 0.0f, vz = 0.0f;
  float age = 0.0f, life = 1.0f, size = 1.0f;
};

struct SuperconductorSummary {
  double sim_time = 0.0;
  double temperature_k = 77.0;
  double tc_k = 92.0;
  double jc_fraction = 0.0;          // J_c(T) / J_c0 = (1 - (T/Tc)^2)^(3/2)
  double jc_amp_m2 = 0.0;            // Critical current density J_c(T) (A/m^2)
  double hc1_mt = 0.0;               // Lower critical field mu_0 * H_c1(T) (mT)
  double hc2_t = 0.0;                // Upper critical field mu_0 * H_c2(T) (T)
  double trapped_vortices_billions = 0.0;  // Quantized Abrikosov flux tubes (x 10^9, Phi_0 = 2.068e-15 Wb)
  double levitation_gap_mm = 20.0;   // Instantaneous air gap from magnet rail surface (mm)
  double pinning_stiffness_nm = 0.0; // Vertical magnetic pinning spring stiffness k_z (N/m)
  double levitation_force_n = 0.0;   // Instantaneous Meissner + flux-pinning normal force (N)
  double track_u = 0.0;              // Parametric position along Mobius/Circular loop [0 .. 4*pi)
  bool is_upside_down = false;       // True when Mobius twist or InvertedSuspension hangs puck underneath!
  bool is_superconducting = true;    // True when T < T_c and B < H_c2(T)
  bool is_quenched = false;
  double hysteresis_area = 0.0;      // Normalized Bean critical-state M(H) loop area (vanishes at T_c!)
  // World-space puck center & local orthonormal frame (tangent, normal, binormal) for exact 3D Mobius alignment!
  std::array<double, 3> puck_pos{0.0, 0.45, 0.0};
  std::array<double, 3> puck_tangent{1.0, 0.0, 0.0};
  std::array<double, 3> puck_normal{0.0, 1.0, 0.0};
  std::array<double, 3> puck_binormal{0.0, 0.0, 1.0};
  std::array<double, 3> rail_anchor{0.0, 0.35, 0.0};
  bool all_finite = true;
};

/// Exact Ginzburg-Landau temperature scaling for Type-II critical current fraction (1 - (T/Tc)^2)^(3/2)
[[nodiscard]] double evalSuperconductorJcFraction(double temp_k, double tc_k);
/// Exact material parameters (Tc [K], Jc0 [A/m^2], Hc1_0 [mT], Hc2_0 [T])
void getSuperconductorMaterialProps(
    SuperconductorMaterial mat, double& out_tc_k, double& out_jc0, double& out_hc1_mt, double& out_hc2_t);
/// Parametric 3D Mobius Neodymium Track centerline + twisted surface normal at angle u in [0, 4*pi)
void evalMobiusTrackFrame(
    double u, std::array<double, 3>& out_pos, std::array<double, 3>& out_tan,
    std::array<double, 3>& out_nrm, std::array<double, 3>& out_bin);
[[nodiscard]] SuperconductorScenario parseSuperconductorScenario(const std::string& name);
[[nodiscard]] std::string superconductorScenarioName(SuperconductorScenario s);
[[nodiscard]] SuperconductorMaterial parseSuperconductorMaterial(const std::string& name);
[[nodiscard]] std::string superconductorMaterialName(SuperconductorMaterial m);

/// Scene 129 (Tab #85): Pure C++26 Type-II Superconductor (YBCO 77 K / BSCCO-2223 / MgB2)
/// Meissner Diamagnetism, Abrikosov Quantized Flux Pinning on 3D Mobius Track & Thermal Quench Lab!
class SuperconductorLevitation3DSolver {
 public:
  static constexpr int kMistCount = 160;

  explicit SuperconductorLevitation3DSolver(const SuperconductorConfig& cfg = {});

  void reset(const SuperconductorConfig& cfg);
  void updateLiveControls(const SuperconductorConfig& cfg);
  void dipInLiquidNitrogen();  // Instantaneously re-cool puck to 77.0 K (or 20.0 K for MgB2) & relock flux!
  void triggerThermalQuench(); // Rapidly heat puck above T_c to demonstrate loss of superconductivity!
  void step(double dt_frame);

  [[nodiscard]] const SuperconductorConfig& config() const { return cfg_; }
  [[nodiscard]] const SuperconductorSummary& summary() const { return summary_; }
  [[nodiscard]] const std::vector<CryoMistParticle>& mistParticles() const { return mist_; }

  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string hysteresisPlotJson() const;

 private:
  void updatePhysicsState(double dt);
  void updateMistParticles(double dt);

  SuperconductorConfig cfg_{};
  SuperconductorSummary summary_{};
  double gap_m_ = 0.020;       // Instantaneous normal distance from rail surface (m)
  double gap_vel_ms_ = 0.0;    // Normal velocity d(gap)/dt (m/s)
  double quench_boost_ = 0.0;  // Extra heating rate when user triggers thermal quench demo
  std::vector<CryoMistParticle> mist_;
  std::uint32_t rng_ = 0x51A7BEEFu;

  float nextRand01();
};

}  // namespace ms
