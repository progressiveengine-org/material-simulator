// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class Blast3DPreset : std::uint8_t {
  Urban3DDetonation = 0,     // 3D volumetric HE detonation + ground Mach reflection + 3D breaching building
  ThermobaricCombustion = 1, // Coupled 3D Arrhenius fuel-air / aluminum oxidation combustion fireball
  OpenAirSpherical3D = 2,    // Free-field 3D spherical Sedov-Taylor / Brode shock verification
};

struct Blast3DCell {
  double rho = 1.225;
  double mx = 0.0;
  double my = 0.0;
  double mz = 0.0;
  double energy = 253312.5;  // E = p/(gamma-1) + 0.5*rho*v^2
  double fuel_y = 0.0;       // Unburned fuel/metal mass fraction [0..1]
  bool solid = false;
  int wall_panel_id = -1;
};

struct Blast3DWallPanel {
  int id = 0;
  double cx = 0.0, cy = 0.0, cz = 0.0;
  double sx = 0.6, sy = 2.0, sz = 2.0;
  double breach_overpressure_pa = 45000.0;
  double peak_pressure_pa = 101325.0;
  bool breached = false;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double rot_rad = 0.0;
};

struct Blast3DEmber {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double temp_k = 2200.0;
};

struct Blast3DConfig {
  Blast3DPreset preset = Blast3DPreset::Urban3DDetonation;
  int nx = 18;
  int ny = 12;
  int nz = 18;
  double domain_lx_m = 18.0;
  double domain_ly_m = 12.0;
  double domain_lz_m = 18.0;
  double charge_tnt_kg = 65.0;
  double fuel_cloud_mass_kg = 12.0;  // Active for ThermobaricCombustion
  double wall_strength_scale = 1.0;
  double gamma_gas = 1.4;
};

struct Blast3DSummary {
  double sim_time_s = 0.0;
  int cell_count = 0;
  double peak_overpressure_kpa = 0.0;
  double peak_temp_k = 293.15;
  double peak_mach = 0.0;
  double combustion_energy_mj = 0.0;
  double remaining_fuel_pct = 0.0;
  int breached_panels = 0;
  int total_panels = 0;
};

[[nodiscard]] Blast3DPreset parseBlast3DPreset(std::string_view name) noexcept;

/// True 3D Finite-Volume Compressible Euler Gas Dynamics (`MUSCL-Minmod + HLLC` Riemann solver)
/// coupled with Arrhenius Combustion / Metal-Oxidation Thermochemistry and 3D Two-Way Structural FSI.
class Blast3DCombustionSolver {
 public:
  explicit Blast3DCombustionSolver(const Blast3DConfig& cfg = {});

  void reset();
  [[nodiscard]] Blast3DSummary step(double dt_s);

  [[nodiscard]] const Blast3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<Blast3DCell>& cells() const noexcept { return cells_; }
  [[nodiscard]] const std::vector<Blast3DWallPanel>& panels() const noexcept { return panels_; }
  [[nodiscard]] const std::vector<Blast3DEmber>& embers() const noexcept { return embers_; }
  [[nodiscard]] const Blast3DSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] double timeS() const noexcept { return time_s_; }

  [[nodiscard]] double cellPressurePa(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] double cellTemperatureK(int ix, int iy, int iz) const noexcept;
  [[nodiscard]] double dx() const noexcept { return cfg_.domain_lx_m / static_cast<double>(cfg_.nx); }
  [[nodiscard]] double dy() const noexcept { return cfg_.domain_ly_m / static_cast<double>(cfg_.ny); }
  [[nodiscard]] double dz() const noexcept { return cfg_.domain_lz_m / static_cast<double>(cfg_.nz); }

 private:
  [[nodiscard]] int cid(int ix, int iy, int iz) const noexcept {
    return ix + cfg_.nx * (iy + cfg_.ny * iz);
  }
  void markSolidCells();
  void sweepAxis(int axis, double dt);
  void applyArrheniusCombustion(double dt);
  void updateStructuralPanelsAndEmbers(double dt);
  void refreshSummary();

  Blast3DConfig cfg_{};
  double time_s_ = 0.0;
  double total_combustion_j_ = 0.0;
  double initial_fuel_mass_ = 0.0;
  std::vector<Blast3DCell> cells_;
  std::vector<Blast3DCell> scratch_;
  std::vector<Blast3DWallPanel> panels_;
  std::vector<Blast3DEmber> embers_;
  Blast3DSummary summary_{};
};

}  // namespace ms
