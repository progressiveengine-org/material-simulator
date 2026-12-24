// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class VirtualTestType : std::uint8_t {
  InstronTensile = 0,   // ASTM E8 / GOST 1497 dogbone uniaxial tension with Considere necking & split!
  CharpyImpact = 1,     // ASTM E23 / GOST 9454 V-notch pendulum impact with cryogenic DBTT!
  ThreePointBend = 2,   // ASTM C293 / D790 flexural bending with midspan fracture!
  VickersIndenter = 3,  // ASTM E92 / ISO 6507 136-deg diamond pyramid indentation HV!
};

struct VirtualTestConfig {
  VirtualTestType test_type = VirtualTestType::InstronTensile;
  std::string material_name = "Steel S355";
  double test_temp_c = 20.0;        // -120..800 C (drives Charpy DBTT & thermal softening)
  double strain_rate_s1 = 0.05;     // 0.001..1000 /s
  double load_param = 30.0;         // Vickers load [kgf] (1..100) or Charpy capacity [300 J]
};

struct SpecimenSlice3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double rx = 0.02, ry = 0.015, rz = 0.02;
  double stress_mpa = 0.0;
  double plastic_strain = 0.0;
  bool separated = false;
};

struct VirtualTestSummary {
  double progress_01 = 0.0;
  double strain = 0.0;
  double stress_mpa = 0.0;
  double force_kn = 0.0;
  double displacement_mm = 0.0;
  double necking_ratio = 1.0;
  double absorbed_energy_j = 0.0;
  double vickers_hv = 0.0;
  double vickers_diag_um = 0.0;
  double yield_mpa = 355.0;
  double uts_mpa = 510.0;
  double youngs_gpa = 210.0;
  double pendulum_angle_rad = -1.95;
  bool fractured = false;
  std::string status = "ELASTIC LOADING";
};

[[nodiscard]] VirtualTestType parseVirtualTestType(std::string_view name) noexcept;
[[nodiscard]] const char* virtualTestTypeName(VirtualTestType t) noexcept;

/// Virtual ASTM/GOST Materials Testing Rig (Instron Tensile, Charpy DBTT, 3-Point Bend, Vickers Indenter).
class VirtualMaterialLabSolver {
 public:
  explicit VirtualMaterialLabSolver(const VirtualTestConfig& cfg = {});

  void configure(const VirtualTestConfig& cfg);
  void reset();
  [[nodiscard]] VirtualTestSummary step(double dt_s);

  /// Exact ASTM E92 Vickers pyramid hardness HV = 2*F*sin(68 deg)/d^2 = 1.854368 * F[kgf] / d[mm]^2.
  [[nodiscard]] static double analyticalVickersHv(double force_kgf, double diag_mm) noexcept;
  /// Exact Considere tensile necking instability strain eps_u = n for Hollomon hardening sigma = K*eps^n.
  [[nodiscard]] static double analyticalConsidereStrain(double hardening_n) noexcept;
  /// Exact hyperbolic-tangent Charpy V-notch DBTT fracture energy curve [J].
  [[nodiscard]] static double analyticalCharpyDbttJ(
      double temp_c, double t_trans_c, double lower_shelf_j, double upper_shelf_j, double width_c) noexcept;

  [[nodiscard]] const VirtualTestConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<SpecimenSlice3D>& slices() const noexcept { return slices_; }
  [[nodiscard]] const VirtualTestSummary& lastSummary() const noexcept { return summary_; }
  [[nodiscard]] std::string statusJson() const;
  [[nodiscard]] std::string exportCalibratedMaterialJson() const;

 private:
  void loadMaterialParams();
  void rebuildSlices();

  VirtualTestConfig cfg_;
  double time_s_ = 0.0;
  double youngs_gpa_ = 210.0;
  double jc_a_mpa_ = 355.0;
  double jc_b_mpa_ = 410.0;
  double jc_n_ = 0.24;
  double jc_c_ = 0.018;
  double melt_c_ = 1520.0;
  double frac_strain_ = 0.28;
  double dbtt_c_ = -15.0;
  double lower_j_ = 14.0;
  double upper_j_ = 185.0;
  double base_hv_ = 175.0;
  std::vector<SpecimenSlice3D> slices_;
  VirtualTestSummary summary_{};
};

}  // namespace ms
