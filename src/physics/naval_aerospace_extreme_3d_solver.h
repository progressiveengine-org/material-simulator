// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class NavalAeroScenario : std::uint8_t {
  SubmersibleImplosion4000m = 0, // Deep-sea hydrostatic shell buckling implosion (CFRP vs Ti-6Al-4V)
  ShipUndexMineWhipping = 1,     // Cole UNDEX shockwave + Rayleigh-Plesset bubble jet + hull keel whipping
  RocketNozzleRegenPlume = 2,    // Bartz convective heat flux, regen cooling wall temp & Mach diamonds
  TurbofanBirdStrikeDecomp = 3,  // Wilbeck gelatin Hugoniot bird-strike on CFRP fan blade & decompression
};

struct NavalAeroConfig {
  NavalAeroScenario scenario = NavalAeroScenario::SubmersibleImplosion4000m;
  double primary_param = 4000.0; // Depth [m] / TNT charge [kg] / Chamber P [bar] / Bird speed [m/s]
  double wall_or_standoff = 127.0;// Hull wall [mm] / Standoff [m] / Expansion ratio / Bird mass [kg]
  bool advanced_material = false; // Ti-6Al-4V sphere / Double hull / CuCrZr regen / Ti-LE CFRP blade
};

struct NavalAeroElement3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double vx = 0.0, vy = 0.0, vz = 0.0;
  double field_01 = 0.0;
  bool ruptured = false;
};

struct NavalAeroSummary {
  double sim_time_s = 0.0;
  double applied_pressure_mpa = 0.0;
  double critical_buckling_mpa = 0.0;
  double implosion_energy_tnt_kg = 0.0;
  double undex_bubble_period_s = 0.0;
  double nozzle_wall_temp_k = 300.0;
  double mach_diamond_spacing_m = 0.0;
  double hugoniot_impact_mpa = 0.0;
  double safety_factor = 1.5;
  bool catastrophic_failure = false;
  std::string status = "NOMINAL";
};

[[nodiscard]] NavalAeroScenario parseNavalAeroScenario(std::string_view name) noexcept;

/// Deep-Sea, Naval UNDEX & Aerospace Extreme Multiphysics 3D Solver:
/// Models Zoelly/Roark deep-sea hydrostatic hull implosion, Cole UNDEX + bubble whipping,
/// Bartz regeneratively cooled rocket nozzle + supersonic Mach diamonds, and turbofan bird-strike.
class NavalAerospaceExtreme3DSolver {
 public:
  explicit NavalAerospaceExtreme3DSolver(const NavalAeroConfig& cfg = {});

  void reset();
  [[nodiscard]] NavalAeroSummary step(double dt_s);
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const NavalAeroConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<NavalAeroElement3D>& elements() const noexcept { return elems_; }
  [[nodiscard]] const NavalAeroSummary& summary() const noexcept { return summary_; }

  [[nodiscard]] static double analyticalZoellySphereBucklingMpa(
      double e_gpa, double nu, double thickness_m, double radius_m, double knockdown = 0.65) noexcept;
  [[nodiscard]] static double analyticalColeUndexPeakMpa(double tnt_kg, double standoff_m) noexcept;
  [[nodiscard]] static double analyticalWillisBubblePeriodS(double tnt_kg, double depth_m) noexcept;

 private:
  NavalAeroConfig cfg_{};
  std::vector<NavalAeroElement3D> elems_;
  double time_s_ = 0.0;
  NavalAeroSummary summary_{};
};

}  // namespace ms
