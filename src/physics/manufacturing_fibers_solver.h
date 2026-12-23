// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

// ============================================================================
// 1. Realistic Metal Milling, Oxley-Merchant Chip Formation & Workpiece Removal
//    (Tool kept purely analytical/phantom; focus 100% on metal cutting physics)
// ============================================================================

struct MetalCuttingSpec {
  double cutting_speed_m_s = 2.5;       // Peripheral cutting speed v_c [m/s]
  double feed_per_tooth_m = 0.00012;    // Uncut chip thickness f_z [m]
  double axial_depth_m = 0.003;         // Axial depth of cut a_p [m]
  double rake_angle_deg = 8.0;          // Flute rake angle gamma [deg]
  double friction_coeff = 0.35;         // Tool-chip Coulomb/sticking friction mu [-]
  double tool_diameter_m = 0.012;       // Phantom end-mill diameter [m]
  int flute_count = 4;                  // Number of cutting flutes z [-]
  double spindle_stiffness_n_m = 1.8e7; // Structural modal stiffness k [N/m]
  double damping_ratio = 0.035;         // Modal damping zeta [-]
};

struct MetalCuttingResult {
  double shear_angle_deg = 0.0;         // Merchant primary shear angle phi [deg]
  double chip_compression_ratio = 0.0;  // r_c = h_u / h_chip [-]
  double shear_strain = 0.0;            // Primary shear-zone strain gamma_sh [-]
  double shear_strain_rate_s1 = 0.0;    // Adiabatic shear strain rate [1/s]
  double shear_zone_temp_k = 0.0;       // Primary shear-plane temperature [K]
  double tool_chip_temp_k = 0.0;        // Secondary interface flash temperature [K]
  double cutting_force_n = 0.0;         // Tangential cutting force F_c [N]
  double thrust_force_n = 0.0;          // Radial/feed thrust force F_t [N]
  double cutting_power_w = 0.0;         // Spindle cutting power P_c [W]
  double specific_cutting_energy_j_m3 = 0.0;  // Specific energy u_c [J/m^3]
  double serration_index = 0.0;         // Adiabatic shear-band segmentation (>1 = saw-tooth)
  double chatter_limit_depth_m = 0.0;   // Altintas-Budak critical stable depth b_lim [m]
  double taylor_tool_life_min = 0.0;    // Estimated flank wear tool life [min]
  bool serrated_chip = false;           // True for saw-tooth segmented chips (e.g. Ti-6Al-4V)
  bool chatter_unstable = false;        // True if axial_depth_m > b_lim
  bool spark_emission = false;          // True when interface exceeds pyrophoric ignition
};

/// Evaluates coupled Merchant-Oxley orthogonal/milling cutting physics with Johnson-Cook
/// high-strain-rate flow stress, Boothroyd thermal partitioning, adiabatic chip
/// segmentation, Altintas-Budak chatter stability limit, and Taylor flank life.
[[nodiscard]] MetalCuttingResult evaluateMetalCutting(
    const MaterialSpec& mat,
    const JohnsonCookParams& jc,
    const MetalCuttingSpec& spec) noexcept;

/// Ballistic curled metal chip or pyrophoric spark ejected from the cutting flute.
struct MillingChipParticle {
  double x_m = 0.0;
  double y_m = 0.0;
  double vx_m_s = 0.0;
  double vy_m_s = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double curl_radius_m = 0.002;
  bool is_spark = false;
  bool serrated = false;
};

struct MillingWorkpieceSummary {
  double tool_x_m = 0.0;
  double tool_bottom_y_m = 0.0;
  double removed_volume_mm3 = 0.0;
  double peak_workpiece_temp_k = PhysicalInvariants::kDefaultAmbientK;
  double max_surface_plastic_strain = 0.0;
  std::size_t active_chips = 0;
  MetalCuttingResult cutting{};
};

/// 2D metal billet material-removal, thermal HAZ conduction, subsurface work-hardening,
/// and ballistic chip/spark ejection simulator driven by an analytical phantom end-mill.
class MetalMillingWorkpieceSolver {
 public:
  MetalMillingWorkpieceSolver(
      const MaterialSpec& mat,
      const JohnsonCookParams& jc,
      const MetalCuttingSpec& spec,
      double width_m = 0.080,
      double height_m = 0.030,
      int nx = 80);

  /// Advances the phantom milling tool horizontally at feed velocity across the metal billet,
  /// physically carving the machined slot, diffusing cutting heat, and ejecting curling chips.
  MillingWorkpieceSummary step(double dt_s);

  [[nodiscard]] const std::vector<double>& surfaceHeightsM() const noexcept { return heights_m_; }
  [[nodiscard]] const std::vector<double>& surfaceTempsK() const noexcept { return temps_k_; }
  [[nodiscard]] const std::vector<MillingChipParticle>& chips() const noexcept { return chips_; }
  [[nodiscard]] double widthM() const noexcept { return width_m_; }
  [[nodiscard]] double initialHeightM() const noexcept { return initial_height_m_; }
  [[nodiscard]] double toolX() const noexcept { return tool_x_m_; }
  [[nodiscard]] double toolBottomY() const noexcept { return tool_bottom_y_m_; }
  [[nodiscard]] double toolRadiusM() const noexcept { return 0.5 * spec_.tool_diameter_m; }

 private:
  MaterialSpec mat_;
  JohnsonCookParams jc_;
  MetalCuttingSpec spec_;
  double width_m_ = 0.080;
  double initial_height_m_ = 0.030;
  double dx_m_ = 0.001;
  double tool_x_m_ = 0.0;
  double tool_bottom_y_m_ = 0.024;
  double removed_volume_m3_ = 0.0;
  double chip_accum_ = 0.0;
  std::vector<double> heights_m_;
  std::vector<double> temps_k_;
  std::vector<double> plastic_strain_;
  std::vector<MillingChipParticle> chips_;
  MetalCuttingResult last_cut_{};
};

// ============================================================================
// 2. Press Brake V-Die Sheet Metal Bending, Springback & Forming Limit
// ============================================================================

struct PressBrakeSpec {
  double sheet_thickness_m = 0.002;   // Sheet thickness t [m]
  double bend_length_m = 1.00;        // Bend line length L [m]
  double inside_radius_m = 0.004;     // Punch nose inside radius R_i [m]
  double target_angle_deg = 90.0;     // Desired final bend angle [deg]
  double v_die_opening_m = 0.016;     // Lower V-die opening width W [m]
  double fracture_strain = 0.22;      // Outer fiber ductility limit eps_f [-]
};

struct PressBrakeResult {
  double outer_fiber_strain = 0.0;    // Engineering outer-surface bending strain [-]
  double springback_factor_ks = 1.0;  // Gardiner springback factor K_s in (0, 1]
  double springback_angle_deg = 0.0;  // Elastic angular recovery Delta_theta [deg]
  double required_overbend_deg = 0.0; // Target punch angle to compensate springback [deg]
  double bending_force_n = 0.0;       // Air-bending V-die tonnage force [N]
  double crack_risk_index = 0.0;      // outer_fiber_strain / fracture_strain
  bool outer_bend_cracked = false;
};

[[nodiscard]] PressBrakeResult evaluatePressBrakeSpringback(
    const MaterialSpec& mat,
    const PressBrakeSpec& spec) noexcept;

// ============================================================================
// 3. Discrete Cosserat Elastic Rod Rope & Anisotropic Paper Crease/Tear
// ============================================================================

struct CosseratRopeNode {
  double x = 0.0, y = 0.0;
  double vx = 0.0, vy = 0.0;
  double inv_mass = 1.0;
};

struct CosseratRopeSummary {
  double max_sag_m = 0.0;
  double max_tension_n = 0.0;
  double twist_energy_j = 0.0;
  bool snapped = false;
};

/// Discrete Cosserat / elastic rod cable & fibrous rope solver with stretch,
/// bending curvature stiffness, torsional twist coupling, and strand rupture.
class CosseratRopeSolver {
 public:
  CosseratRopeSolver(
      double length_m = 2.0,
      double radius_m = 0.006,
      double youngs_pa = 3.5e9,
      double breaking_tension_n = 12000.0,
      int num_nodes = 16);

  /// Applies a hanging center load [N] and total axial twist [rad], advancing by `dt_s`.
  CosseratRopeSummary step(double dt_s, double center_load_n = 0.0, double end_twist_rad = 0.0);

  [[nodiscard]] const std::vector<CosseratRopeNode>& nodes() const noexcept { return nodes_; }

 private:
  double rest_seg_m_ = 0.1;
  double ea_n_ = 1e5;
  double ei_nm2_ = 1.0;
  double gj_nm2_ = 1.0;
  double breaking_tension_n_ = 12000.0;
  bool snapped_ = false;
  std::vector<CosseratRopeNode> nodes_;
};

struct AnisotropicPaperSpec {
  double e_md_pa = 6.0e9;           // Machine-direction elastic modulus [Pa]
  double e_cd_pa = 2.4e9;           // Cross-direction elastic modulus [Pa]
  double thickness_m = 0.00011;     // Sheet caliper (~80 gsm office paper) [m]
  double relative_humidity_pct = 50.0; // Ambient RH [%] (moisture softens H-bonds)
  double fold_angle_deg = 120.0;    // Applied folding crease angle [deg]
  double tear_direction_deg = 0.0;  // 0 = along MD, 90 = across CD [deg]
};

struct AnisotropicPaperResult {
  double effective_modulus_pa = 0.0;
  double moisture_softening_factor = 1.0;
  double elmendorf_tear_force_n = 0.0;
  double permanent_crease_angle_deg = 0.0;
};

[[nodiscard]] AnisotropicPaperResult evaluateAnisotropicPaperTear(
    const AnisotropicPaperSpec& spec) noexcept;

}  // namespace ms
