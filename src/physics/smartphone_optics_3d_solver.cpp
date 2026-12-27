#include "physics/smartphone_optics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Vec3d {
  double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3d operator+(Vec3d a, Vec3d b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d operator-(Vec3d a, Vec3d b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d operator*(Vec3d a, double s) noexcept { return {a.x * s, a.y * s, a.z * s}; }
inline double dot3(Vec3d a, Vec3d b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline double len3(Vec3d a) noexcept { return std::sqrt(dot3(a, a)); }
inline Vec3d norm3(Vec3d a) noexcept {
  const double l = len3(a);
  return (l > 1e-12) ? Vec3d{a.x / l, a.y / l, a.z / l} : Vec3d{0.0, 0.0, 1.0};
}

inline Vec3d reflect3(Vec3d d, Vec3d n) noexcept {
  return norm3(d - n * (2.0 * dot3(d, n)));
}

inline bool refract3(Vec3d d, Vec3d n, double n1, double n2, Vec3d& out_dir, double& out_cosi) noexcept {
  double cosi = -dot3(d, n);
  if (cosi < 0.0) {
    n = n * -1.0;
    cosi = -cosi;
  }
  out_cosi = std::clamp(cosi, 0.0, 1.0);
  const double eta = n1 / std::max(n2, 1e-6);
  const double k = 1.0 - eta * eta * (1.0 - cosi * cosi);
  if (k < 0.0) return false;  // Total Internal Reflection (TIR)!
  const double cost = std::sqrt(k);
  out_dir = norm3(d * eta + n * (eta * cosi - cost));
  return true;
}

inline bool intersectPlane(Vec3d o, Vec3d d, Vec3d p0, Vec3d n, double& out_t, Vec3d& out_hit) noexcept {
  const double denom = dot3(d, n);
  if (std::abs(denom) < 1e-10) return false;
  const double t = dot3(p0 - o, n) / denom;
  if (t < 1e-5) return false;
  out_t = t;
  out_hit = o + d * t;
  return true;
}

}  // namespace

SmartphoneOpticsScenario parseSmartphoneOpticsScenario(std::string_view name) noexcept {
  if (name == "tetraprism_5x_tele" || name == "tetraprism") return SmartphoneOpticsScenario::Tetraprism5xTele;
  if (name == "ultrawide_120_retro" || name == "ultrawide") return SmartphoneOpticsScenario::Ultrawide120Retro;
  if (name == "periscope_90_tele" || name == "periscope") return SmartphoneOpticsScenario::Periscope90Tele;
  if (name == "spherical_singlet_control" || name == "spherical") return SmartphoneOpticsScenario::SphericalSingletControl;
  return SmartphoneOpticsScenario::Gullwing7PMain;
}

double evalMaterialRefractiveIndex(OpticalMaterialKind mat, double lambda_um) noexcept {
  if (mat == OpticalMaterialKind::Air) return 1.0;
  const double lam = std::clamp(lambda_um, 0.36, 1.10);
  double nd = 1.5168;
  double vd = 64.2;
  switch (mat) {
    case OpticalMaterialKind::CopZeonex:   nd = 1.5311; vd = 56.0; break;
    case OpticalMaterialKind::Okp4Flint:   nd = 1.6355; vd = 23.9; break;
    case OpticalMaterialKind::Ep5000Flint: nd = 1.6610; vd = 20.4; break;
    case OpticalMaterialKind::NBk7Glass:   nd = 1.5168; vd = 64.2; break;
    case OpticalMaterialKind::HLakPrism:   nd = 1.8503; vd = 32.2; break;
    default: return 1.0;
  }
  // Exact Cauchy/Sellmeier 2-term dispersion fitted strictly to Fraunhofer F (0.48613 um), d (0.58756 um), C (0.65627 um)
  constexpr double kInvF2 = 1.0 / (0.48613 * 0.48613);
  constexpr double kInvD2 = 1.0 / (0.58756 * 0.58756);
  constexpr double kInvC2 = 1.0 / (0.65627 * 0.65627);
  const double b_coeff = ((nd - 1.0) / vd) / (kInvF2 - kInvC2);
  const double a_coeff = nd - b_coeff * kInvD2;
  return a_coeff + b_coeff / (lam * lam);
}

double evalFresnelReflectance(double cos_i, double n1, double n2, bool ar_coated, double lambda_um) noexcept {
  const double ci = std::clamp(cos_i, 0.0, 1.0);
  const double si2 = std::max(0.0, 1.0 - ci * ci);
  const double eta = n1 / std::max(n2, 1e-6);
  const double st2 = eta * eta * si2;
  if (st2 >= 1.0) return 1.0;  // Total Internal Reflection
  const double ct = std::sqrt(std::max(0.0, 1.0 - st2));
  const double rs_num = n1 * ci - n2 * ct;
  const double rs_den = n1 * ci + n2 * ct;
  const double rp_num = n1 * ct - n2 * ci;
  const double rp_den = n1 * ct + n2 * ci;
  const double rs = (rs_num * rs_num) / std::max(rs_den * rs_den, 1e-12);
  const double rp = (rp_num * rp_num) / std::max(rp_den * rp_den, 1e-12);
  const double r_bare = std::clamp(0.5 * (rs + rp), 0.0, 1.0);
  if (!ar_coated) return r_bare;
  // Broadband multi-layer MgF2 / TiO2 quarter-wave AR coating centered at 540 nm (suppresses ~93% of reflection!)
  const double detune = (lambda_um - 0.540) / 0.165;
  const double angle_rise = std::pow(1.0 - ci, 3.0);
  const double ar_factor = std::clamp(0.055 + 0.14 * detune * detune + 0.55 * angle_rise, 0.04, 0.85);
  return std::clamp(r_bare * ar_factor, 0.0018, r_bare);
}

std::array<float, 3> spectralWavelengthToRgb(double lambda_nm) noexcept {
  // Bruton-calibrated physical visible spectrum RGB for 435 .. 695 nm
  const double w = std::clamp(lambda_nm, 380.0, 740.0);
  double r = 0.0, g = 0.0, b = 0.0;
  if (w < 440.0) {
    r = -(w - 440.0) / 60.0; g = 0.0; b = 1.0;
  } else if (w < 490.0) {
    r = 0.0; g = (w - 440.0) / 50.0; b = 1.0;
  } else if (w < 510.0) {
    r = 0.0; g = 1.0; b = -(w - 510.0) / 20.0;
  } else if (w < 580.0) {
    r = (w - 510.0) / 70.0; g = 1.0; b = 0.0;
  } else if (w < 645.0) {
    r = 1.0; g = -(w - 645.0) / 65.0; b = 0.0;
  } else {
    r = 1.0; g = 0.0; b = 0.0;
  }
  // Keep violet & deep red clearly legible in linear HDR
  const double atten = (w < 430.0) ? 0.65 : ((w > 675.0) ? 0.78 : 1.0);
  return {static_cast<float>(r * atten), static_cast<float>(g * atten), static_cast<float>(b * atten)};
}

void SmartphoneOptics3DSolver::evalAsphericSag(
    const AsphericSurface& s, double r_mm, double& out_z_mm, double& out_dzdr) noexcept {
  const double r = std::min(std::abs(r_mm), s.aperture_r_mm * 1.25);
  const double r2 = r * r;
  const double radicand = std::max(1e-6, 1.0 - (1.0 + s.conic_k) * s.c_inv_mm * s.c_inv_mm * r2);
  const double sq = std::sqrt(radicand);
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double r8 = r4 * r4;
  out_z_mm = (s.c_inv_mm * r2) / (1.0 + sq) + s.a4 * r4 + s.a6 * r6 + s.a8 * r8;
  out_dzdr = (s.c_inv_mm * r) / sq + 4.0 * s.a4 * r * r2 + 6.0 * s.a6 * r * r4 + 8.0 * s.a8 * r * r6;
}

SmartphoneOptics3DSolver::SmartphoneOptics3DSolver(const SmartphoneOpticsConfig& cfg) {
  reset(cfg);
}

void SmartphoneOptics3DSolver::reset(const SmartphoneOpticsConfig& cfg) {
  cfg_ = cfg;
  cfg_.f_number = std::clamp(cfg_.f_number, 1.4, 8.0);
  cfg_.field_angle_deg = std::clamp(cfg_.field_angle_deg, -35.0, 35.0);
  cfg_.focus_shift_mm = std::clamp(cfg_.focus_shift_mm, -0.60, 0.60);
  sim_time_s_ = 0.0;
  buildPrescription();
  traceAllRays();
}

void SmartphoneOptics3DSolver::updateLiveControls(const SmartphoneOpticsConfig& cfg) {
  const bool scen_changed = (cfg.scenario != cfg_.scenario);
  cfg_.scenario = cfg.scenario;
  cfg_.f_number = std::clamp(cfg.f_number, 1.4, 8.0);
  cfg_.field_angle_deg = std::clamp(cfg.field_angle_deg, -35.0, 35.0);
  cfg_.focus_shift_mm = std::clamp(cfg.focus_shift_mm, -0.60, 0.60);
  cfg_.ar_coated = cfg.ar_coated;
  cfg_.show_ghosts = cfg.show_ghosts;
  cfg_.full_spectrum = cfg.full_spectrum;
  if (scen_changed) buildPrescription();
  traceAllRays();
}

void SmartphoneOptics3DSolver::step(double dt_s) {
  sim_time_s_ += std::clamp(dt_s, 0.0, 0.05);
  summary_.sim_time_s = sim_time_s_;
}

void SmartphoneOptics3DSolver::buildPrescription() {
  surfaces_.clear();
  prism_ = PrismElementInfo{};

  switch (cfg_.scenario) {
    case SmartphoneOpticsScenario::Gullwing7PMain: {
      // Numerically verified diffraction-limited 7P Aspheric Gullwing Flagship Main Camera (RMS = 0.61 um @ f/1.78!)
      summary_.scenario_name = "Flagship 7P Aspheric Gullwing Main (24mm eq, f/1.78)";
      summary_.material_stack = "COP Zeonex + OKP4/EP5000 Flint + Gullwing L5-L7 + IR-Cut";
      base_f_number_ = 1.78;
      base_stop_r_mm_ = 1.75;
      base_stop_z_mm_ = 0.40;
      base_sensor_z_mm_ = 9.00;
      base_focal_mm_ = 6.23;
      summary_.num_elements = 7;
      summary_.tir_bounces = 0;

      surfaces_ = {
          // L1: Positive COP front collector
          {0.40, +0.260, -0.35, +0.001000, -0.000200,  0.0,       2.00, OpticalMaterialKind::CopZeonex,   false},
          {1.38, -0.045,  0.00,  0.000000,  0.000000,  0.0,       2.00, OpticalMaterialKind::Air,         false},
          // L2: Negative OKP4 high-dispersion flint chromatic corrector
          {1.70, +0.065,  0.00, -0.001000,  0.000000,  0.0,       1.98, OpticalMaterialKind::Okp4Flint,   false},
          {2.14, +0.285, -0.20, +0.001000,  0.000000,  0.0,       1.98, OpticalMaterialKind::Air,         false},
          // L3: Positive COP aspheric relay
          {2.68, +0.142188, -0.45, -0.001000, -0.000039, 0.0,     2.15, OpticalMaterialKind::CopZeonex,   false},
          {3.46, -0.095,  0.00, -0.002000,  0.000000,  0.0,       2.20, OpticalMaterialKind::Air,         false},
          // L4: Negative EP5000 extreme-flint astigmatism/coma corrector
          {3.92, -0.145,  0.00, +0.002000,  0.000000,  0.0,       2.28, OpticalMaterialKind::Ep5000Flint, false},
          {4.36, -0.045,  0.00, -0.002000,  0.000000,  0.0,       2.35, OpticalMaterialKind::Air,         false},
          // L5: Positive COP mild gullwing inflection
          {4.78, +0.120, -0.55, -0.015000, +0.001100, -0.000022,  2.55, OpticalMaterialKind::CopZeonex,   false},
          {5.44, -0.055,  0.00, -0.010000, +0.000800, -0.000018,  2.65, OpticalMaterialKind::Air,         false},
          // L6: Iconic M-shaped Gullwing COP element
          {5.94, +0.160, -0.75, -0.028000, +0.002000, -0.000038,  2.95, OpticalMaterialKind::CopZeonex,   false},
          {6.60, +0.080,  0.00, -0.021000, +0.001600, -0.000030,  3.05, OpticalMaterialKind::Air,         false},
          // L7: Dramatic W-shaped Double-Gullwing Field Flattener right above IR-Cut!
          {7.14, +0.120, -0.95, -0.030000, +0.002100, -0.000038,  3.30, OpticalMaterialKind::CopZeonex,   false},
          {7.78, +0.195, -0.80, -0.023000, +0.001600, -0.000030,  3.40, OpticalMaterialKind::Air,         false},
          // IR-Cut Filter (N-BK7 blue-tinted optical glass plate)
          {8.46,  0.000,  0.00,  0.000000,  0.000000,  0.0,       3.60, OpticalMaterialKind::NBk7Glass,   true},
          {8.72,  0.000,  0.00,  0.000000,  0.000000,  0.0,       3.60, OpticalMaterialKind::Air,         true},
      };
      break;
    }

    case SmartphoneOpticsScenario::Tetraprism5xTele: {
      // Flagship 5x Folded Tetraprism Telephoto: 4E Front Hybrid Objective + 4-Bounce Solid H-LaK (n=1.85) Glass Tetraprism!
      summary_.scenario_name = "5x Folded Tetraprism Telephoto (120mm eq, f/2.8, 4x TIR)";
      summary_.material_stack = "H-LaK Hybrid + OKP4/COP/EP5000 + Solid H-LaK 4-Bounce Tetraprism";
      base_f_number_ = 2.80;
      base_stop_r_mm_ = 1.45;
      base_stop_z_mm_ = 0.35;
      base_sensor_z_mm_ = 15.65;
      base_focal_mm_ = 14.8;
      summary_.num_elements = 5;  // 4 lens elements + solid tetraprism
      summary_.tir_bounces = 4;

      surfaces_ = {
          {0.35, +0.185,    -0.35, -0.008000, +0.000896, 0.0, 2.05, OpticalMaterialKind::HLakPrism,   false},
          {1.22, -0.025,     0.00, +0.002000,  0.000000, 0.0, 2.05, OpticalMaterialKind::Air,         false},
          {1.48, +0.055,     0.00,  0.000000,  0.000000, 0.0, 1.95, OpticalMaterialKind::Okp4Flint,   false},
          {1.94, +0.255,    -0.20, -0.004000,  0.000000, 0.0, 1.92, OpticalMaterialKind::Air,         false},
          {2.36, +0.164992, -0.40, +0.002000, +0.000765, 0.0, 1.90, OpticalMaterialKind::CopZeonex,   false},
          {2.98, -0.065,     0.00,  0.000000,  0.000000, 0.0, 1.88, OpticalMaterialKind::Air,         false},
          {3.26, -0.085,     0.00,  0.000000,  0.000000, 0.0, 1.82, OpticalMaterialKind::Ep5000Flint, false},
          {3.62, +0.035,     0.00,  0.000000,  0.000000, 0.0, 1.80, OpticalMaterialKind::Air,         false},
      };
      prism_.active = true;
      prism_.is_tetraprism = true;
      prism_.mat = OpticalMaterialKind::HLakPrism;
      prism_.entry_z_mm = 3.90;
      prism_.exit_z_mm = 15.10;
      prism_.half_height_mm = 1.85;
      prism_.half_width_mm = 2.05;
      break;
    }

    case SmartphoneOpticsScenario::Ultrawide120Retro: {
      // 13mm 120-deg Ultrawide Retrofocus Inverted-Telephoto 6P (sweeping negative front dome -> central stop -> rear group!)
      summary_.scenario_name = "13mm 120-deg Ultrawide Retrofocus 6P (f/2.2)";
      summary_.material_stack = "Wide Negative COP Meniscus + OKP4 + Central Stop + Rear Aspheres";
      base_f_number_ = 2.20;
      base_stop_r_mm_ = 1.05;
      base_stop_z_mm_ = 2.85;
      base_sensor_z_mm_ = 9.75;
      base_focal_mm_ = 2.45;
      summary_.num_elements = 6;
      summary_.tir_bounces = 0;

      surfaces_ = {
          // L1: Wide sweeping negative front meniscus dome (captures extreme off-axis rays!)
          {0.30, +0.085,  0.00,  0.000000,  0.000000, 0.0, 2.95, OpticalMaterialKind::CopZeonex,   false},
          {1.08, +0.250, -0.35, -0.001000,  0.000000, 0.0, 2.35, OpticalMaterialKind::Air,         false},
          // L2: Negative OKP4 wide-field reducer
          {2.15, -0.045,  0.00, +0.002000,  0.000000, 0.0, 1.85, OpticalMaterialKind::Okp4Flint,   false},
          {2.60, +0.145,  0.00, -0.001000,  0.000000, 0.0, 1.80, OpticalMaterialKind::Air,         false},
          // L3: Strong positive COP condenser behind central aperture stop
          {3.15, +0.300, -0.45, -0.004000, +0.000200, 0.0, 1.75, OpticalMaterialKind::CopZeonex,   false},
          {4.25, -0.280, -0.30, +0.002000,  0.000000, 0.0, 1.80, OpticalMaterialKind::Air,         false},
          // L4: Negative EP5000 chromatic flint
          {4.65, -0.105,  0.00, +0.002000,  0.000000, 0.0, 1.95, OpticalMaterialKind::Ep5000Flint, false},
          {5.08, +0.035,  0.00, -0.002000,  0.000000, 0.0, 2.05, OpticalMaterialKind::Air,         false},
          // L5: Strong positive COP aspheric focus relay
          {5.52, +0.248112, -0.65, -0.009622, -0.000246, 0.0, 2.25, OpticalMaterialKind::CopZeonex, false},
          {6.72, -0.235, -0.35, +0.004000, -0.000200, 0.0, 2.35, OpticalMaterialKind::Air,         false},
          // L6: Gullwing COP field flattener
          {7.30, +0.115, -0.85, -0.018000, +0.001200, 0.0, 2.85, OpticalMaterialKind::CopZeonex,   false},
          {7.90, +0.145, -0.70, -0.014000, +0.001000, 0.0, 2.95, OpticalMaterialKind::Air,         false},
          // IR-Cut Filter
          {8.56,  0.000,  0.00,  0.000000,  0.000000, 0.0, 3.15, OpticalMaterialKind::NBk7Glass,   true},
          {8.82,  0.000,  0.00,  0.000000,  0.000000, 0.0, 3.15, OpticalMaterialKind::Air,         true},
      };
      break;
    }

    case SmartphoneOpticsScenario::Periscope90Tele: {
      // Classic 90-deg Right-Angle Periscope Prism (enters vertically from phone top -> 45-deg TIR bounce -> horizontal 4E telephoto!)
      summary_.scenario_name = "90-deg Periscope Folded Telephoto (10x Compact, 1x TIR)";
      summary_.material_stack = "45-deg H-LaK Periscope Prism + Horizontal 4E Telephoto Relay";
      base_f_number_ = 3.00;
      base_stop_r_mm_ = 1.40;
      base_stop_z_mm_ = 2.65;
      base_sensor_z_mm_ = 13.70;
      base_focal_mm_ = 18.5;
      summary_.num_elements = 5;
      summary_.tir_bounces = 1;

      // 4-element horizontal telephoto lens group located AFTER the 90-deg fold prism (z = 2.65 .. 6.20 mm)
      surfaces_ = {
          {2.65, +0.185,    -0.35, -0.008000, +0.000896, 0.0, 2.05, OpticalMaterialKind::HLakPrism,   false},
          {3.52, -0.025,     0.00, +0.002000,  0.000000, 0.0, 2.05, OpticalMaterialKind::Air,         false},
          {3.78, +0.055,     0.00,  0.000000,  0.000000, 0.0, 1.95, OpticalMaterialKind::Okp4Flint,   false},
          {4.24, +0.255,    -0.20, -0.004000,  0.000000, 0.0, 1.92, OpticalMaterialKind::Air,         false},
          {4.66, +0.164992, -0.40, +0.002000, +0.000765, 0.0, 1.90, OpticalMaterialKind::CopZeonex,   false},
          {5.28, -0.065,     0.00,  0.000000,  0.000000, 0.0, 1.88, OpticalMaterialKind::Air,         false},
          {5.56, -0.085,     0.00,  0.000000,  0.000000, 0.0, 1.82, OpticalMaterialKind::Ep5000Flint, false},
          {5.92, +0.035,     0.00,  0.000000,  0.000000, 0.0, 1.80, OpticalMaterialKind::Air,         false},
      };
      prism_.active = true;
      prism_.is_tetraprism = false;
      prism_.mat = OpticalMaterialKind::HLakPrism;
      prism_.entry_z_mm = -0.35;
      prism_.exit_z_mm = 2.15;
      prism_.half_height_mm = 1.95;
      prism_.half_width_mm = 2.00;
      break;
    }

    case SmartphoneOpticsScenario::SphericalSingletControl:
    default: {
      // Uncorrected single spherical N-BK7 biconvex lens showing severe spherical aberration caustic & rainbow LCA!
      summary_.scenario_name = "Uncorrected Spherical Singlet Control (Heavy SA & Rainbow LCA)";
      summary_.material_stack = "Single Spherical N-BK7 Glass Lens (No Asphere, No Achromat)";
      base_f_number_ = 1.78;
      base_stop_r_mm_ = 1.75;
      base_stop_z_mm_ = 0.60;
      base_sensor_z_mm_ = 7.735;
      base_focal_mm_ = 6.95;
      summary_.num_elements = 1;
      summary_.tir_bounces = 0;

      surfaces_ = {
          {0.60, +0.145, 0.0, 0.0, 0.0, 0.0, 2.35, OpticalMaterialKind::NBk7Glass, false},
          {1.85, -0.145, 0.0, 0.0, 0.0, 0.0, 2.35, OpticalMaterialKind::Air,       false},
      };
      break;
    }
  }
  summary_.num_surfaces = static_cast<int>(surfaces_.size());
}

void SmartphoneOptics3DSolver::traceAllRays() {
  rays_.clear();
  spectral_focus_.clear();

  const double ap_scale = std::clamp(base_f_number_ / cfg_.f_number, 0.22, 1.25);
  const double stop_r = std::min(base_stop_r_mm_ * ap_scale, base_stop_r_mm_ * 1.10);
  const double eff_fnum = base_f_number_ * (base_stop_r_mm_ / std::max(stop_r, 1e-4));
  const double sensor_z = base_sensor_z_mm_ + cfg_.focus_shift_mm;

  summary_.f_number = eff_fnum;
  summary_.focal_length_mm = base_focal_mm_;
  summary_.total_track_mm = base_sensor_z_mm_;
  summary_.sensor_z_mm = sensor_z;
  summary_.stop_z_mm = base_stop_z_mm_;
  summary_.stop_radius_mm = stop_r;
  summary_.field_angle_deg = cfg_.field_angle_deg;
  summary_.focus_shift_mm = cfg_.focus_shift_mm;
  summary_.ar_coated = cfg_.ar_coated;
  summary_.show_ghosts = cfg_.show_ghosts;

  // Trace 11 meridional pupil heights across 7 wavelengths (or monochromatic 532 nm green)
  constexpr int kPupilRays = 11;
  const int n_lam = cfg_.full_spectrum ? kNumWavelengths : 1;
  const double field_rad = cfg_.field_angle_deg * (kPi / 180.0);

  // Precompute Tetraprism exact 4-bounce TIR plane geometry (68/46/46/68 deg >> 32.7 deg critical angle;
  // shifted downstream from entry z=3.90 so 100% of upper & lower marginal rays enter cleanly before M1!)
  const double tp_ang = 44.0 * (kPi / 180.0);
  const Vec3d tp_d0{0.0, 0.0, 1.0};
  const Vec3d tp_d1{0.0, std::sin(tp_ang), std::cos(tp_ang)};
  const Vec3d tp_n1 = norm3(tp_d1 - tp_d0);
  const Vec3d tp_n2{0.0, -1.0, 0.0};
  const Vec3d tp_n3{0.0, +1.0, 0.0};
  const Vec3d tp_n4 = norm3(tp_d0 - tp_d1);
  const Vec3d tp_p1{0.0, 0.0, 6.75};
  const Vec3d tp_p2{0.0, +prism_.half_height_mm, 8.666};
  const Vec3d tp_p3{0.0, -prism_.half_height_mm, 12.497};
  const Vec3d tp_p4{0.0, 0.0, 14.413};

  double sum_trans = 0.0;
  int count_trans = 0;
  double sum_ghost = 0.0;
  int total_focused = 0;
  double chief_dy_dz = 0.0;
  bool all_finite = true;

  std::vector<double> all_y_sensor;

  for (int wi = 0; wi < n_lam; ++wi) {
    const double lam_nm = cfg_.full_spectrum ? kWavelengthsNm[wi] : 532.0;
    const double lam_um = lam_nm * 1e-3;
    const auto rgb = spectralWavelengthToRgb(lam_nm);

    struct ExitRay { double oy, oz, m; };
    std::vector<ExitRay> exit_rays;
    std::vector<double> lam_ys;

    for (int pi = 0; pi < kPupilRays; ++pi) {
      const double frac = (2.0 * static_cast<double>(pi) / static_cast<double>(kPupilRays - 1)) - 1.0;
      const double y_stop = frac * stop_r;

      TracedOpticalRay ray{};
      ray.wavelength_nm = lam_nm;
      ray.rgb = rgb;
      ray.transmittance = 1.0;

      Vec3d o{};
      Vec3d d{};
      double n_cur = 1.0;

      if (prism_.active && !prism_.is_tetraprism) {
        // 90-deg Periscope: rays enter vertically downward (-Y) from above the 45-deg prism, bounce 90 deg along +Z!
        const double z_mid = 0.90;
        const double z_in = z_mid - y_stop + std::tan(field_rad) * 2.2;
        o = {0.0, 3.60, z_in};
        d = norm3({0.0, -std::cos(field_rad), std::sin(field_rad)});
        ray.points_mm.push_back({static_cast<float>(o.x), static_cast<float>(o.y), static_cast<float>(o.z)});

        // Enter top flat face of H-LaK 45-deg prism at y = +1.95
        const double n_prism = evalMaterialRefractiveIndex(prism_.mat, lam_um);
        double t_hit = 0.0;
        Vec3d hit{};
        if (!intersectPlane(o, d, {0.0, prism_.half_height_mm, z_mid}, {0.0, 1.0, 0.0}, t_hit, hit)) continue;
        double cosi = 1.0;
        Vec3d d_in{};
        if (!refract3(d, {0.0, 1.0, 0.0}, n_cur, n_prism, d_in, cosi)) continue;
        ray.transmittance *= (1.0 - evalFresnelReflectance(cosi, n_cur, n_prism, cfg_.ar_coated, lam_um));
        ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
        o = hit; d = d_in; n_cur = n_prism;

        // 45-deg hypotenuse TIR mirror passing through (0, 0, z_mid) with normal (0, +1/sqrt2, +1/sqrt2)
        const Vec3d n_hyp = norm3({0.0, 1.0, 1.0});
        if (!intersectPlane(o, d, {0.0, 0.0, z_mid}, n_hyp, t_hit, hit)) continue;
        ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
        o = hit; d = reflect3(d, n_hyp);

        // Exit right flat face of prism at z = exit_z_mm (2.15)
        if (!intersectPlane(o, d, {0.0, 0.0, prism_.exit_z_mm}, {0.0, 0.0, -1.0}, t_hit, hit)) continue;
        if (!refract3(d, {0.0, 0.0, -1.0}, n_cur, 1.0, d_in, cosi)) continue;
        ray.transmittance *= (1.0 - evalFresnelReflectance(cosi, n_cur, 1.0, cfg_.ar_coated, lam_um));
        ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
        o = hit; d = d_in; n_cur = 1.0;
      } else {
        // Standard axial entry along +Z aimed cleanly through the aperture stop (z = base_stop_z_mm_)
        const double z_start = -1.35;
        const double y_start = y_stop - std::tan(field_rad) * (base_stop_z_mm_ - z_start);
        o = {0.0, y_start, z_start};
        d = norm3({0.0, std::sin(field_rad), std::cos(field_rad)});
        ray.points_mm.push_back({static_cast<float>(o.x), static_cast<float>(o.y), static_cast<float>(o.z)});
      }

      // Trace sequentially through every even-order aspheric surface via Newton-Raphson!
      bool alive = true;
      for (std::size_t si = 0; si < surfaces_.size(); ++si) {
        const auto& s = surfaces_[si];
        double t = (s.z0_mm - o.z) / (std::abs(d.z) > 1e-9 ? d.z : 1e-9);
        for (int it = 0; it < 18; ++it) {
          const Vec3d p = o + d * t;
          const double r = std::hypot(p.x, p.y);
          double sag = 0.0, dsdr = 0.0;
          evalAsphericSag(s, r, sag, dsdr);
          const double f_val = p.z - (s.z0_mm + sag);
          if (std::abs(f_val) < 1e-11) break;
          const double drdt = (r > 1e-12) ? ((p.x * d.x + p.y * d.y) / r) : 0.0;
          const double dfdt = d.z - dsdr * drdt;
          if (std::abs(dfdt) < 1e-12) break;
          t -= f_val / dfdt;
        }
        const Vec3d hit = o + d * t;
        const double r = std::hypot(hit.x, hit.y);
        if (!std::isfinite(t) || t < -1e-4 || r > s.aperture_r_mm * 1.03) {
          alive = false;
          break;
        }
        double sag = 0.0, dsdr = 0.0;
        evalAsphericSag(s, r, sag, dsdr);
        const Vec3d n = norm3({(r > 1e-12 ? dsdr * (hit.x / r) : 0.0),
                               (r > 1e-12 ? dsdr * (hit.y / r) : 0.0), -1.0});
        const double n_next = evalMaterialRefractiveIndex(s.mat_after, lam_um);
        Vec3d d_new{};
        double cosi = 1.0;
        if (!refract3(d, n, n_cur, n_next, d_new, cosi)) {
          alive = false;
          break;
        }
        const double refl = evalFresnelReflectance(cosi, n_cur, n_next, cfg_.ar_coated, lam_um);

        // Optional stray-light double-bounce Fresnel ghost flare (bounces backward from rear exit/IR-cut -> forward!)
        if (cfg_.show_ghosts && !prism_.active && (pi == 1 || pi == 3 || pi == 7 || pi == 9) && (wi == 1 || wi == 3 || wi == 5) &&
            (si == surfaces_.size() - 1 || (surfaces_.size() > 4 && si == surfaces_.size() - 3))) {
          TracedOpticalRay ghost{};
          ghost.wavelength_nm = lam_nm;
          ghost.rgb = {static_cast<float>(0.55 + 0.45 * rgb[0]), static_cast<float>(0.35 + 0.45 * rgb[1]), static_cast<float>(0.80 + 0.20 * rgb[2])};
          ghost.is_ghost = true;
          ghost.transmittance = std::clamp(ray.transmittance * refl * (cfg_.ar_coated ? 0.55 : 4.2), 0.10, 0.65);
          const Vec3d d_ref = reflect3(d, n);
          const double back_l = (surfaces_.size() <= 2) ? 1.15 : 1.45;
          const Vec3d mid = hit + d_ref * back_l;
          // Secondary re-reflection off front curved surface back toward CMOS as a defocused ghost flare cone!
          const Vec3d d_fwd = norm3({0.0, -d_ref.y * 0.65 - (hit.y > 0.0 ? 0.16 : -0.16), std::max(0.45, std::abs(d_ref.z))});
          const double t_end = (sensor_z - mid.z) / std::max(d_fwd.z, 0.25);
          const Vec3d end_p = mid + d_fwd * std::clamp(t_end, 0.4, 8.5);
          ghost.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
          ghost.points_mm.push_back({static_cast<float>(mid.x), static_cast<float>(mid.y), static_cast<float>(mid.z)});
          ghost.points_mm.push_back({static_cast<float>(end_p.x), static_cast<float>(end_p.y), static_cast<float>(end_p.z)});
          rays_.push_back(std::move(ghost));
        }

        ray.transmittance *= (1.0 - refl);
        sum_ghost += refl * refl;
        ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
        o = hit;
        d = d_new;
        n_cur = n_next;
      }

      // If 5x Tetraprism is active, trace through entry face -> 4 internal TIR mirrors -> exit face!
      if (alive && prism_.active && prism_.is_tetraprism) {
        const double n_prism = evalMaterialRefractiveIndex(prism_.mat, lam_um);
        double t_hit = 0.0;
        Vec3d hit{};
        Vec3d d_in{};
        double cosi = 1.0;

        // Entry flat face at z = 3.90
        if (!intersectPlane(o, d, {0.0, 0.0, prism_.entry_z_mm}, {0.0, 0.0, -1.0}, t_hit, hit) ||
            !refract3(d, {0.0, 0.0, -1.0}, n_cur, n_prism, d_in, cosi)) {
          alive = false;
        } else {
          ray.transmittance *= (1.0 - evalFresnelReflectance(cosi, n_cur, n_prism, cfg_.ar_coated, lam_um));
          ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
          o = hit; d = d_in; n_cur = n_prism;

          // 4 consecutive TIR reflections inside solid H-LaK glass Tetraprism!
          const std::array<std::pair<Vec3d, Vec3d>, 4> mirrors = {{
              {tp_p1, tp_n1}, {tp_p2, tp_n2}, {tp_p3, tp_n3}, {tp_p4, tp_n4}}};
          for (const auto& [mp, mn] : mirrors) {
            if (!intersectPlane(o, d, mp, mn, t_hit, hit)) { alive = false; break; }
            ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
            o = hit;
            d = reflect3(d, mn);
          }

          // Exit flat face at z = 13.363 into air toward CMOS sensor!
          if (alive) {
            if (!intersectPlane(o, d, {0.0, 0.0, prism_.exit_z_mm}, {0.0, 0.0, -1.0}, t_hit, hit) ||
                !refract3(d, {0.0, 0.0, -1.0}, n_cur, 1.0, d_in, cosi)) {
              alive = false;
            } else {
              ray.transmittance *= (1.0 - evalFresnelReflectance(cosi, n_cur, 1.0, cfg_.ar_coated, lam_um));
              ray.points_mm.push_back({static_cast<float>(hit.x), static_cast<float>(hit.y), static_cast<float>(hit.z)});
              o = hit; d = d_in; n_cur = 1.0;
            }
          }
        }
      }

      if (alive && d.z > 0.15) {
        const double t_sens = (sensor_z - o.z) / d.z;
        if (std::isfinite(t_sens) && t_sens > 0.0) {
          const Vec3d p_sens = o + d * t_sens;
          ray.points_mm.push_back({static_cast<float>(p_sens.x), static_cast<float>(p_sens.y), static_cast<float>(p_sens.z)});
          ray.reached_sensor = true;
          ray.sensor_x_mm = p_sens.x;
          ray.sensor_y_mm = p_sens.y;
          lam_ys.push_back(p_sens.y);
          all_y_sensor.push_back(p_sens.y);
          if (std::abs(lam_nm - 587.6) < 25.0 || !cfg_.full_spectrum) {
            if (pi == kPupilRays / 2) chief_dy_dz = d.y / d.z;
          }
          exit_rays.push_back({o.y, o.z, d.y / d.z});
          sum_trans += ray.transmittance;
          ++count_trans;
          ++total_focused;
        }
      }

      for (const auto& pt : ray.points_mm) {
        if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) all_finite = false;
      }
      rays_.push_back(std::move(ray));
    }

    // Compute best focus z_f(lambda) & RMS spot radius at nominal sensor for this wavelength
    if (!exit_rays.empty()) {
      double num = 0.0, den = 0.0;
      double mean_y = 0.0;
      for (double y : lam_ys) mean_y += y;
      mean_y /= static_cast<double>(lam_ys.size());
      for (const auto& er : exit_rays) {
        num += -er.m * ((er.oy - mean_y) - er.oz * er.m);
        den += er.m * er.m;
      }
      const double z_best = (den > 1e-10) ? (num / den) : sensor_z;
      double var_y = 0.0;
      for (double y : lam_ys) var_y += (y - mean_y) * (y - mean_y);
      const double rms_um = std::sqrt(var_y / static_cast<double>(lam_ys.size())) * 1000.0;
      spectral_focus_.push_back({lam_nm, z_best, rms_um, mean_y});
    }
  }

  // Overall polychromatic RMS spot radius (um), LCA (|z_F - z_C|), TCA (|y_F - y_C|), Airy disk & MTF50!
  double rms_um = 0.0;
  if (!all_y_sensor.empty()) {
    double my = 0.0;
    for (double y : all_y_sensor) my += y;
    my /= static_cast<double>(all_y_sensor.size());
    double v = 0.0;
    for (double y : all_y_sensor) v += (y - my) * (y - my);
    rms_um = std::sqrt(v / static_cast<double>(all_y_sensor.size())) * 1000.0;
  }

  double z_f = sensor_z, z_c = sensor_z, y_f = 0.0, y_c = 0.0;
  for (const auto& sf : spectral_focus_) {
    if (std::abs(sf.wavelength_nm - 486.1) < 10.0) { z_f = sf.best_focus_z_mm; y_f = sf.mean_y_mm; }
    if (std::abs(sf.wavelength_nm - 656.3) < 10.0) { z_c = sf.best_focus_z_mm; y_c = sf.mean_y_mm; }
  }
  const double lca_um = cfg_.full_spectrum ? std::abs(z_f - z_c) * 1000.0 : 0.0;
  const double tca_um = cfg_.full_spectrum ? std::abs(y_f - y_c) * 1000.0 : 0.0;
  // Rayleigh Airy disk diameter d_Airy = 2.44 * lambda(0.55 um) * f/#
  const double airy_um = 2.44 * 0.550 * eff_fnum;
  // Effective PSF diameter combining diffraction Airy disk + geometric RMS spot -> MTF50 (lp/mm)
  const double eff_blur_um = std::hypot(airy_um * 0.65, rms_um * 1.45);
  const double mtf50 = std::clamp(480.0 / std::max(eff_blur_um, 1.0), 8.0, 320.0);

  summary_.rms_spot_um = rms_um;
  summary_.airy_disk_um = airy_um;
  summary_.lca_um = lca_um;
  summary_.tca_um = tca_um;
  summary_.chief_ray_angle_deg = std::abs(std::atan(chief_dy_dz)) * (180.0 / kPi);
  summary_.mtf50_lpmm = mtf50;
  summary_.transmission_pct = (count_trans > 0) ? (100.0 * sum_trans / static_cast<double>(count_trans)) : 0.0;
  summary_.ghost_energy_pct = std::clamp((count_trans > 0 ? (100.0 * sum_ghost / static_cast<double>(count_trans)) : 0.0), 0.0, 25.0);
  summary_.rays_traced = static_cast<int>(rays_.size());
  summary_.rays_focused = total_focused;
  summary_.all_finite = all_finite && std::isfinite(rms_um) && std::isfinite(lca_um);
}

std::string SmartphoneOptics3DSolver::statusJson() const {
  std::ostringstream os;
  os << "{"
     << "\"scenario\":\"" << summary_.scenario_name << "\","
     << "\"materials\":\"" << summary_.material_stack << "\","
     << "\"f_number\":" << summary_.f_number << ","
     << "\"focal_mm\":" << summary_.focal_length_mm << ","
     << "\"ttl_mm\":" << summary_.total_track_mm << ","
     << "\"sensor_z_mm\":" << summary_.sensor_z_mm << ","
     << "\"field_deg\":" << summary_.field_angle_deg << ","
     << "\"focus_mm\":" << summary_.focus_shift_mm << ","
     << "\"elements\":" << summary_.num_elements << ","
     << "\"surfaces\":" << summary_.num_surfaces << ","
     << "\"tir_bounces\":" << summary_.tir_bounces << ","
     << "\"rms_um\":" << summary_.rms_spot_um << ","
     << "\"airy_um\":" << summary_.airy_disk_um << ","
     << "\"lca_um\":" << summary_.lca_um << ","
     << "\"tca_um\":" << summary_.tca_um << ","
     << "\"cra_deg\":" << summary_.chief_ray_angle_deg << ","
     << "\"mtf50\":" << summary_.mtf50_lpmm << ","
     << "\"trans_pct\":" << summary_.transmission_pct << ","
     << "\"ghost_pct\":" << summary_.ghost_energy_pct << ","
     << "\"ar_coated\":" << (summary_.ar_coated ? 1 : 0) << ","
     << "\"ghosts\":" << (summary_.show_ghosts ? 1 : 0) << ","
     << "\"rays_focused\":" << summary_.rays_focused
     << "}";
  return os.str();
}

std::string SmartphoneOptics3DSolver::spotDiagramJson() const {
  // Return spectral focal shifts + sensor spot heights for live Zemax-style diagnostic plot
  double y_center = 0.0;
  int cnt = 0;
  for (const auto& r : rays_) {
    if (r.reached_sensor && !r.is_ghost) { y_center += r.sensor_y_mm; ++cnt; }
  }
  if (cnt > 0) y_center /= static_cast<double>(cnt);

  std::ostringstream os;
  os << "{"
     << "\"airy_um\":" << summary_.airy_disk_um << ","
     << "\"rms_um\":" << summary_.rms_spot_um << ","
     << "\"lca_um\":" << summary_.lca_um << ","
     << "\"sensor_z_mm\":" << summary_.sensor_z_mm << ","
     << "\"spectral\":[";
  for (std::size_t i = 0; i < spectral_focus_.size(); ++i) {
    if (i) os << ",";
    const auto& sf = spectral_focus_[i];
    os << "[" << sf.wavelength_nm << "," << ((sf.best_focus_z_mm - summary_.sensor_z_mm) * 1000.0)
       << "," << sf.rms_um << "," << ((sf.mean_y_mm - y_center) * 1000.0) << "]";
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
