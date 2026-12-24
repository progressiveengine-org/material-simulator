// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class ThermoChemCeaMode : std::uint8_t {
  CombustionDdtCea = 0,     // NASA CEA / JANAF adiabatic flame temp + Deflagration-to-Detonation (DDT)
  WagnerOxidationScale = 1, // Parabolic high-T Wagner steel oxidation scale growth + spallation
  PolymerEpoxyCure = 2,     // Kamal-Sourour epoxy/rubber vulcanization cure kinetics + gelation shrinkage
  LiIonPackPropagation = 3, // Multi-cell 3x3 Li-Ion battery pack thermal runaway cascade & venting!
};

struct ChemCell3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double sx = 0.05, sy = 0.05, sz = 0.05;
  double temp_k = 300.0;
  double progress_01 = 0.0;  // Reaction/cure/scale/runaway fraction [0..1]
  int state = 0;             // 0=unreacted, 1=reacting/gelled, 2=detonated/runaway/spalled
};

struct ThermoChemCeaConfig {
  ThermoChemCeaMode mode = ThermoChemCeaMode::CombustionDdtCea;
  double equiv_or_temp = 1.0;  // Equivalence ratio phi [0.4..2.0] OR oxidation temp [C] OR cure temp [C]
  double fuel_or_cell = 0.0;   // 0=H2/O2, 1=CH4/Air, 2=RDX DDT OR battery C-rate/abuse [0..3]
};

struct ThermoChemCeaSummary {
  double sim_time_s = 0.0;
  double adiabatic_flame_k = 0.0;    // Exact NASA CEA T_ad (H2/O2 ~ 3495 K, CH4/Air ~ 2226 K)
  double flame_or_cj_vel_m_s = 0.0;  // Laminar flame / CJ detonation velocity [m/s]
  double overpressure_bar = 1.0;
  bool ddt_triggered = false;
  // Wagner oxidation & polymer cure
  double oxide_scale_um = 0.0;       // Parabolic x^2 = kp * t [um]
  double cure_alpha_pct = 0.0;       // Kamal-Sourour degree of cure [%]
  double cure_shrinkage_pct = 0.0;
  // Multi-cell Li-Ion pack runaway
  int cells_in_runaway = 0;
  double pack_peak_temp_k = 300.0;
  double vent_gas_bar = 1.0;
};

[[nodiscard]] ThermoChemCeaMode parseThermoChemCeaMode(std::string_view name) noexcept;

/// Reactive Thermochemistry, Combustion DDT (NASA CEA / JANAF), High-T Wagner Oxidation,
/// Kamal-Sourour Polymer/Rubber Cure & Multi-Cell Li-Ion Pack Thermal Runaway Solver.
class ThermoChemCeaSolver {
 public:
  explicit ThermoChemCeaSolver(const ThermoChemCeaConfig& cfg = {});

  void configure(const ThermoChemCeaConfig& cfg);
  void reset();
  [[nodiscard]] ThermoChemCeaSummary step(double dt_s);

  [[nodiscard]] const ThermoChemCeaConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<ChemCell3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] const ThermoChemCeaSummary& lastSummary() const noexcept { return summary_; }

 private:
  ThermoChemCeaConfig cfg_;
  double time_s_ = 0.0;
  std::vector<ChemCell3D> cells_;
  ThermoChemCeaSummary summary_{};
};

}  // namespace ms
