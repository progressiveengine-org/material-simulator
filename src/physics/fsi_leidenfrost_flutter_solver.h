// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class FsiLeidenfrostFlutterMode : std::uint8_t {
  DamBridgeWashout = 0,    // 2-Way FSI dam-break flood wave sweeping away bridge piers & deck
  WaterHammerCavitation = 1,// Joukowsky water hammer pipe burst (dP = rho*c*dv) + propeller cavitation erosion
  LeidenfrostQuench = 2,   // 900 C steel quenched in water/oil: Leidenfrost vapor film -> nucleate boiling plume!
  AeroelasticFlutter = 3,  // Tacoma Narrows bridge/wing torsional flutter instability & supersonic bow shock
};

struct FsiFluidNode3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  double field_val = 0.0;  // Temp [K] OR Pressure [MPa] OR Speed [m/s]
  int role = 0;            // 0=water/steam/air, 1=structure/pipe/wing/hot-block, 2=vapor-bubble/shock
};

struct FsiLeidenfrostConfig {
  FsiLeidenfrostFlutterMode mode = FsiLeidenfrostFlutterMode::LeidenfrostQuench;
  double flow_or_temp = 900.0;  // Initial steel temp [C] OR flow vel [m/s*20] OR wind speed [m/s*10]
  double wall_or_press = 1.0;   // Pipe wall [mm*0.2] OR bridge stiffness scale [0.3..3.0]
};

struct FsiLeidenfrostSummary {
  double sim_time_s = 0.0;
  // Water Hammer & Cavitation
  double joukowsky_dp_mpa = 0.0;    // Exact dP = rho * c_eff * dv [MPa]
  double pipe_hoop_mpa = 0.0;
  bool pipe_burst = false;
  // Leidenfrost Quench
  double block_temp_c = 900.0;
  double htc_w_m2k = 450.0;         // Low in film boiling (~350), peaks in nucleate boiling (~14,000 W/m^2K)!
  int boiling_regime = 2;           // 2=Leidenfrost Vapor Film, 1=Nucleate Boiling Spike, 0=Natural Convection
  // Aeroelastic Flutter & Dam Washout
  double flutter_crit_m_s = 0.0;
  double torsion_amp_deg = 0.0;
  bool flutter_or_washout = false;
};

[[nodiscard]] FsiLeidenfrostFlutterMode parseFsiLeidenfrostMode(std::string_view name) noexcept;

/// Coupled 2-Way FSI, Joukowsky Water Hammer, Leidenfrost Film Boiling & Aeroelastic Flutter 3.0.
class FsiLeidenfrostFlutterSolver {
 public:
  explicit FsiLeidenfrostFlutterSolver(const FsiLeidenfrostConfig& cfg = {});

  void configure(const FsiLeidenfrostConfig& cfg);
  void reset();
  [[nodiscard]] FsiLeidenfrostSummary step(double dt_s);

  [[nodiscard]] const FsiLeidenfrostConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<FsiFluidNode3D>& nodes() const noexcept { return nodes_; }
  [[nodiscard]] const FsiLeidenfrostSummary& lastSummary() const noexcept { return summary_; }

 private:
  FsiLeidenfrostConfig cfg_;
  double time_s_ = 0.0;
  double block_t_c_ = 900.0;
  std::vector<FsiFluidNode3D> nodes_;
  FsiLeidenfrostSummary summary_{};
};

}  // namespace ms
