// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class StructuralCodeElement : std::uint8_t {
  RcSlabPunching = 0,      // EN 1992-1-1 (EC2) / SP 63.13330 Reinforced Concrete Slab & Punching
  RcBeamStirrups = 1,      // EN 1992-1-1 / SP 63.13330 RC Beam Flexure + Shear Stirrups
  PileCapFoundation = 2,   // EN 1997-1 (EC7) / SP 24.13330 Deep Pile Group & Cap Design
  SteelTrussBuckling = 3,  // EN 1993-1-1 (EC3) / SP 16.13330 Structural Steel Column/Beam Buckling
  TimberGlulamFire = 4,    // EN 1995-1-1 / EN 1995-1-2 (EC5) / SP 64.13330 Glulam + 60 min Fire Char
  RetainingWallGeo = 5,    // EN 1997-1 Cantilever Retaining Wall (Overturning/Sliding/Bearing)
};

struct StructuralCodeConfig {
  StructuralCodeElement element = StructuralCodeElement::RcSlabPunching;
  double span_or_height_m = 6.0;
  double thickness_or_depth_mm = 220.0;
  double width_m = 4.0;
  double live_load_kpa = 5.0;      // Or axial column load / soil surcharge
  double concrete_fck_mpa = 30.0;  // C30/37 default
  double steel_fyk_mpa = 500.0;    // B500B rebar or S355 structural steel
  double soil_phi_deg = 32.0;      // Internal friction angle for EC7 geotech
  double fire_minutes = 60.0;      // For EC5 timber char depth check
};

struct RebarElement3D {
  double x0 = 0.0, y0 = 0.0, z0 = 0.0;
  double x1 = 0.0, y1 = 0.0, z1 = 0.0;
  double diameter_mm = 16.0;
  bool is_stirrup = false;
};

struct StructuralCodeCheckResult {
  std::string code_standard;
  double design_moment_knm = 0.0;
  double design_shear_kn = 0.0;
  double as_required_mm2 = 0.0;
  double as_provided_mm2 = 0.0;
  int bar_diameter_mm = 16;
  int bar_spacing_mm = 150;
  int stirrup_spacing_mm = 150;
  double uls_flexure_util = 0.0;
  double uls_shear_or_punch_util = 0.0;
  double sls_deflection_mm = 0.0;
  double sls_deflection_limit_mm = 24.0;
  double crack_width_wk_mm = 0.0;
  double min_safety_factor = 1.5;
  double geotech_sliding_sf = 2.0;
  double geotech_overturn_sf = 2.5;
  bool code_passed = true;
  std::string bar_schedule_label;
  std::string verdict;
};

[[nodiscard]] StructuralCodeElement parseStructuralCodeElement(std::string_view name) noexcept;

/// Full 3D Structural Engineering Design & Code-Check Suite (Eurocode 2/3/5/7 & SP 63/16/64/24):
/// Automatically sizes reinforcement, checks ULS/SLS/geotechnical/fire criteria, builds 3D rebar cages,
/// and exports print-ready HTML/PDF engineering calculation dossiers.
class StructuralCodeCheckCad3DSolver {
 public:
  explicit StructuralCodeCheckCad3DSolver(const StructuralCodeConfig& cfg = {});

  [[nodiscard]] StructuralCodeCheckResult evaluate();
  [[nodiscard]] std::string exportEngineeringDossierHtml() const;
  [[nodiscard]] std::string statusJson() const;

  [[nodiscard]] const StructuralCodeConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const StructuralCodeCheckResult& result() const noexcept { return res_; }
  [[nodiscard]] const std::vector<RebarElement3D>& rebarCage() const noexcept { return bars_; }

 private:
  void generate3DRebarCage();

  StructuralCodeConfig cfg_{};
  StructuralCodeCheckResult res_{};
  std::vector<RebarElement3D> bars_;
};

}  // namespace ms
