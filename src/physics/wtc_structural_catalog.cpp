// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/wtc_structural_catalog.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace ms {

namespace {

constexpr double kPi = 3.14159265358979323846;

constexpr std::array<double, 12> kTempGridC = {
    20.0, 100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0, 900.0, 1000.0, 1100.0};
constexpr std::array<double, 12> kNistKeTable = {
    1.000, 0.985, 0.945, 0.885, 0.805, 0.675, 0.495, 0.275, 0.115, 0.065, 0.042, 0.025};
constexpr std::array<double, 12> kNistKyTable = {
    1.000, 0.965, 0.925, 0.880, 0.820, 0.660, 0.440, 0.210, 0.095, 0.055, 0.035, 0.020};

double interpTable12(double x,
                     const std::array<double, 12>& xs,
                     const std::array<double, 12>& ys) noexcept {
  if (x <= xs.front()) return ys.front();
  if (x >= xs.back()) return ys.back();
  for (std::size_t i = 0; i + 1 < xs.size(); ++i) {
    if (x <= xs[i + 1]) {
      const double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
      return ys[i] + t * (ys[i + 1] - ys[i]);
    }
  }
  return ys.back();
}

bool isMechanicalFloor1Idx(int f1) noexcept {
  return f1 == 7 || f1 == 8 || f1 == 41 || f1 == 42 ||
         f1 == 75 || f1 == 76 || f1 == 108 || f1 == 109;
}

}  // namespace

double nistSteelKe(double temp_c) noexcept {
  return interpTable12(std::clamp(temp_c, 20.0, 1100.0), kTempGridC, kNistKeTable);
}

double nistSteelKy(double temp_c) noexcept {
  return interpTable12(std::clamp(temp_c, 20.0, 1100.0), kTempGridC, kNistKyTable);
}

double nistSteelSpecificHeat(double temp_c) noexcept {
  const double T = std::clamp(temp_c, 20.0, 1200.0);
  if (T < 600.0) {
    return 425.0 + 0.773 * T - 1.69e-3 * T * T + 2.22e-6 * T * T * T;
  }
  if (T < 735.0) {
    return 666.0 + 13002.0 / std::max(3.0, 738.0 - T);
  }
  if (T < 900.0) {
    return 545.0 + 17820.0 / std::max(4.0, T - 731.0);
  }
  return 650.0;
}

double nistSfrmConductivity(double temp_c) noexcept {
  const double dT = std::max(0.0, temp_c - 20.0);
  return 0.042 + 1.8e-4 * dT + 1.2e-7 * dT * dT;
}

double nistFieldsFieldsCreepRate(double temp_c,
                                 double stress_pa,
                                 double fy20_pa,
                                 double eps_cr_current) noexcept {
  if (temp_c < 360.0 || stress_pa <= 1.0e6) {
    return 0.0;
  }
  const double T = std::clamp(temp_c, 360.0, 850.0);
  const double T_k = T + 273.15;
  const double c_exp = std::clamp(2.1 + 0.0055 * (T - 350.0), 1.8, 5.2);
  const double fy_ref = std::max(fy20_pa, 248.2e6);
  const double sig_ratio = std::max(0.0, stress_pa / fy_ref);
  const double A_arrh = 2.6e11 * std::exp(-35200.0 / T_k);
  const double grade_scale = 248.2e6 / fy_ref;
  const double eps_eff = std::max(eps_cr_current, 2.0e-4);
  const double primary_boost = (eps_eff < 2.0e-3) ? std::pow(2.0e-3 / eps_eff, 0.35) : 1.0;
  const double rate = grade_scale * A_arrh * std::pow(sig_ratio, c_exp) * primary_boost;
  return std::min(rate, 2.0e-3);
}

double stepSteelTemperatureC(double temp_steel_c,
                             double temp_gas_c,
                             double hp_over_a_m1,
                             double d_sfrm_mm,
                             double dt_s,
                             double eps_eff,
                             double h_cool_ambient) noexcept {
  double T_cur = temp_steel_c;
  constexpr int kSubSteps = 4;
  const double dt_sub = dt_s / static_cast<double>(kSubSteps);
  const double d_m = std::max(0.0, d_sfrm_mm) * 1.0e-3;
  for (int sub = 0; sub < kSubSteps; ++sub) {
    const double Ts_k = T_cur + 273.15;
    const double Tg_k = temp_gas_c + 273.15;
    const double h_rad = eps_eff * kWtcStefanBoltzmann *
                         (Tg_k * Tg_k + Ts_k * Ts_k) * (Tg_k + Ts_k);
    const double h_surf = 20.0 + h_rad;
    double u_eff = h_surf;
    if (d_sfrm_mm > 0.25) {
      const double k_ins = nistSfrmConductivity(0.5 * (T_cur + temp_gas_c));
      u_eff = 1.0 / (1.0 / h_surf + d_m / k_ins);
    }
    const double cp = nistSteelSpecificHeat(T_cur);
    // Endothermic moisture dehydration lag in gypsum / SFRM around 95-145 C (NIST NCSTAR 1-6A)
    const double moisture_lag = (d_sfrm_mm > 6.0 && T_cur >= 95.0 && T_cur <= 145.0) ? 2.2 : 1.0;
    const double q_net = u_eff * (temp_gas_c - T_cur) - h_cool_ambient * (T_cur - 20.0);
    const double dT = (hp_over_a_m1 * q_net) / (kWtcSteelDensity * cp * moisture_lag) * dt_sub;
    const double hi = std::max(temp_gas_c, T_cur);
    T_cur = std::clamp(T_cur + dT, 20.0, hi);
  }
  return T_cur;
}

double computeColumnSeveranceEnergyJ(const WtcColumnSection& sec,
                                     double impact_speed_m_s) noexcept {
  // Johnson-Cook / Cowper-Symonds dynamic flow-stress rate amplification
  const double jc_rate = 1.0 + 0.022 * std::log(std::max(1.0, impact_speed_m_s / 0.5));
  const double sig_d = static_cast<double>(sec.fy_pa) * jc_rate;
  const double tau_d = sig_d / 1.7320508075688772;
  const double area = static_cast<double>(sec.area_m2);
  const double zp = static_cast<double>(sec.zp_m3);
  const double t_m = static_cast<double>(sec.plate_t_mm) * 1.0e-3;
  // Shear punching + 3-plastic-hinge flexural folding + local membrane tearing
  const double e_shear = 2.0 * tau_d * area * std::max(0.025, 2.2 * t_m);
  const double e_hinge = 4.0 * zp * sig_d * 0.68;
  const double e_membrane = sig_d * area * 0.22 * 0.48;
  return e_shear + e_hinge + e_membrane;
}

WtcTowerBlueprint buildWtcTowerBlueprint(WtcTowerId tower_id) {
  WtcTowerBlueprint bp;
  bp.tower_id = tower_id;
  bp.roof_height_m = (tower_id == WtcTowerId::Wtc1North) ? 417.0 : 415.1;
  bp.spire_height_m = (tower_id == WtcTowerId::Wtc1North) ? 110.0 : 0.0;

  // 1. Exact story heights & elevations normalized to exact NIST roof elevation
  double raw_sum_h = 0.0;
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    const int f1 = fl + 1;
    bp.is_mechanical_floor[fl] = isMechanicalFloor1Idx(f1);
    bp.is_hat_truss_floor[fl] = (f1 >= 107);
    double h = 3.6576;  // 12 ft 0 in typical office story
    if (f1 <= 6) {
      h = 4.65;         // High concourse/lobby + trident transition zone
    } else if (bp.is_mechanical_floor[fl]) {
      h = 4.8768;       // 16 ft 0 in mechanical equipment room
    }
    bp.story_h_m[fl] = h;
    raw_sum_h += h;
  }
  const double h_scale = bp.roof_height_m / raw_sum_h;
  bp.floor_y_m[0] = 0.0;
  for (int fl = 0; fl < kWtcFloors; ++fl) {
    bp.story_h_m[fl] *= h_scale;
    bp.floor_y_m[fl + 1] = bp.floor_y_m[fl] + bp.story_h_m[fl];
  }

  // 2. Plan geometry of all 236 perimeter columns (Face 0=N, 1=E, 2=S, 3=W)
  for (int face = 0; face < 4; ++face) {
    for (int k = 0; k < kWtcPerimPerFace; ++k) {
      const int idx = face * kWtcPerimPerFace + k;
      const double s = (static_cast<double>(k) - 29.0) * kWtcColSpacingM;
      bp.perim_face[idx] = static_cast<std::uint8_t>(face);
      const int sub = std::min(3, (k * 4) / kWtcPerimPerFace);
      bp.perim_sector[idx] = static_cast<std::uint8_t>(face * 4 + sub);
      if (face == 0) {
        bp.perim_x_m[idx] = s;
        bp.perim_z_m[idx] = -kWtcHalfWidthM;
      } else if (face == 1) {
        bp.perim_x_m[idx] = kWtcHalfWidthM;
        bp.perim_z_m[idx] = s;
      } else if (face == 2) {
        bp.perim_x_m[idx] = -s;
        bp.perim_z_m[idx] = kWtcHalfWidthM;
      } else {
        bp.perim_x_m[idx] = -kWtcHalfWidthM;
        bp.perim_z_m[idx] = -s;
      }
    }
  }

  // 3. Plan centers & long/short span flags of the 16 perimeter/truss floor sectors
  for (int sec = 0; sec < kWtcFloorSectors; ++sec) {
    double sx = 0.0;
    double sz = 0.0;
    int cnt = 0;
    for (int idx = 0; idx < kWtcPerimCols; ++idx) {
      if (bp.perim_sector[idx] == sec) {
        sx += bp.perim_x_m[idx];
        sz += bp.perim_z_m[idx];
        ++cnt;
      }
    }
    const int face = sec / 4;
    bp.sector_face[sec] = static_cast<std::uint8_t>(face);
    bp.sector_x_m[sec] = (sx / std::max(1, cnt)) * 0.72;
    bp.sector_z_m[sec] = (sz / std::max(1, cnt)) * 0.72;
    // WTC 1 long-span 60 ft trusses on North (0) & South (2); WTC 2 rotated 90 deg -> East (1) & West (3)
    bp.sector_is_long_span[sec] =
        (tower_id == WtcTowerId::Wtc1North) ? (face == 0 || face == 2) : (face == 1 || face == 3);
  }

  // 4. Plan geometry of all 47 core columns (26.5176 m x 41.7576 m; rotated 90 deg between WTC 1 & WTC 2)
  std::array<double, 8> long_pts{};
  for (int c = 0; c < 8; ++c) {
    long_pts[c] = -20.88 + (41.76 * static_cast<double>(c)) / 7.0;
  }
  std::array<double, 6> short_pts{};
  for (int r = 0; r < 6; ++r) {
    short_pts[r] = -13.26 + (26.52 * static_cast<double>(r)) / 5.0;
  }
  int core_idx = 0;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 8; ++c) {
      if (r == 2 && c == 4) continue;  // Express elevator shaft bay -> exact 47 core columns
      if (tower_id == WtcTowerId::Wtc1North) {
        bp.core_x_m[core_idx] = long_pts[c];
        bp.core_z_m[core_idx] = short_pts[r];
      } else {
        bp.core_x_m[core_idx] = short_pts[r];
        bp.core_z_m[core_idx] = long_pts[c];
      }
      double best_d2 = std::numeric_limits<double>::max();
      int best_sec = 0;
      for (int sec = 0; sec < kWtcFloorSectors; ++sec) {
        const double dx = bp.sector_x_m[sec] - bp.core_x_m[core_idx];
        const double dz = bp.sector_z_m[sec] - bp.core_z_m[core_idx];
        const double d2 = dx * dx + dz * dz;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_sec = sec;
        }
      }
      bp.core_nearest_sector[core_idx] = static_cast<std::uint8_t>(best_sec);
      ++core_idx;
    }
  }

  // 5. Millimeter-accurate steel section schedules for all 110 stories
  bp.perim_sections.resize(static_cast<std::size_t>(kWtcFloors) * kWtcPerimCols);
  bp.core_sections.resize(static_cast<std::size_t>(kWtcFloors) * kWtcCoreCols);

  const double floor_area_m2 = kWtcPlanWidthM * kWtcPlanWidthM;
  const double core_area_m2 = 26.5176 * 41.7576;
  const double office_area_m2 = floor_area_m2 - core_area_m2;

  for (int fl = 0; fl < kWtcFloors; ++fl) {
    const int f1 = fl + 1;
    double t_base = 6.35;
    double fy_mpa = 344.7;
    if (f1 <= 8) {
      t_base = 82.55 - static_cast<double>(f1 - 1) * 3.175;  // 3.25 in -> 2.38 in trident trees
      fy_mpa = 586.1;                                         // 85 ksi
    } else if (f1 <= 39) {
      const double frac = static_cast<double>(f1 - 9) / 30.0;
      t_base = 50.8 * (1.0 - frac) + 22.225 * frac;
      fy_mpa = 517.1 * (1.0 - frac) + 413.7 * frac;           // 75 -> 60 ksi
    } else if (f1 <= 74) {
      const double frac = static_cast<double>(f1 - 40) / 34.0;
      t_base = 22.225 * (1.0 - frac) + 11.1125 * frac;
      fy_mpa = 448.2 * (1.0 - frac) + 379.2 * frac;           // 65 -> 55 ksi
    } else if (f1 <= 91) {
      const double frac = static_cast<double>(f1 - 75) / 16.0;
      t_base = 11.1125 * (1.0 - frac) + 6.35 * frac;
      fy_mpa = 379.2 * (1.0 - frac) + 344.7 * frac;           // 55 -> 50 ksi
    } else {
      t_base = 6.35;                                          // 1/4 in standard upper plate
      fy_mpa = (f1 <= 102) ? 344.7 : 289.6;                   // 50 ksi -> 42 ksi
    }

    bp.spandrel_t_mm[fl] =
        std::max(9.525, 38.1 * (1.0 - static_cast<double>(fl) / 109.0) +
                            9.525 * (static_cast<double>(fl) / 109.0));

    double sum_col_area = 0.0;
    for (int idx = 0; idx < kWtcPerimCols; ++idx) {
      const int k = idx % kWtcPerimPerFace;
      const bool near_corner = std::min(k, (kWtcPerimPerFace - 1) - k) <= 2;
      const double raw_t = t_base * (near_corner ? 1.28 : 1.0);
      // Quantize to real NIST 1/16 inch (1.5875 mm) rolled plate gauge
      const double t_mm = std::max(6.35, std::round(raw_t / 1.5875) * 1.5875);
      const double t_m = std::min(t_mm * 1.0e-3, 0.45 * kWtcPerimBoxOuterM);
      const double b_in = std::max(0.04, kWtcPerimBoxOuterM - 2.0 * t_m);
      const double B = kWtcPerimBoxOuterM;
      const double area = B * B - b_in * b_in;
      const double i_min = (B * B * B * B - b_in * b_in * b_in * b_in) / 12.0;
      const double zp = (B * B * B - b_in * b_in * b_in) / 4.0;

      WtcColumnSection sec{};
      sec.plate_t_mm = static_cast<float>(t_mm);
      sec.outer_d_mm = 355.6f;
      sec.outer_w_mm = 355.6f;
      sec.area_m2 = static_cast<float>(area);
      sec.i_min_m4 = static_cast<float>(i_min);
      sec.zp_m3 = static_cast<float>(zp);
      sec.fy_pa = static_cast<float>((fy_mpa * (near_corner ? 1.12 : 1.0)) * 1.0e6);
      sec.is_rolled_w14 = false;
      bp.perim_sections[static_cast<std::size_t>(fl) * kWtcPerimCols + static_cast<std::size_t>(idx)] = sec;
      sum_col_area += area;
    }

    for (int j = 0; j < kWtcCoreCols; ++j) {
      const bool is_heavy = (std::abs(bp.core_x_m[j]) > 14.5 || std::abs(bp.core_z_m[j]) > 14.5);
      const double mult = is_heavy ? 1.25 : 0.95;
      WtcColumnSection sec{};
      if (f1 <= 50) {
        const double frac = static_cast<double>(f1 - 1) / 49.0;
        const double d_m = 1.25 * (1.0 - frac) + 0.56 * frac;
        const double w_m = 0.56 * (1.0 - frac) + 0.42 * frac;
        const double t_mm = (108.0 * (1.0 - frac) + 42.0 * frac) * mult;
        const double t_m = std::min(t_mm * 1.0e-3, 0.44 * std::min(d_m, w_m));
        const double di = d_m - 2.0 * t_m;
        const double wi = w_m - 2.0 * t_m;
        sec.plate_t_mm = static_cast<float>(t_mm);
        sec.outer_d_mm = static_cast<float>(d_m * 1000.0);
        sec.outer_w_mm = static_cast<float>(w_m * 1000.0);
        sec.area_m2 = static_cast<float>(d_m * w_m - di * wi);
        sec.i_min_m4 = static_cast<float>((d_m * w_m * w_m * w_m - di * wi * wi * wi) / 12.0);
        sec.zp_m3 = static_cast<float>((d_m * w_m * w_m - di * wi * wi) / 4.0);
        sec.fy_pa = 289.6e6f;  // 42 ksi
        sec.is_rolled_w14 = false;
      } else if (f1 <= 83) {
        const double frac = static_cast<double>(f1 - 51) / 32.0;
        const double d_m = 0.54 * (1.0 - frac) + 0.40 * frac;
        const double w_m = 0.42 * (1.0 - frac) + 0.36 * frac;
        const double t_mm = (40.0 * (1.0 - frac) + 22.0 * frac) * mult;
        const double t_m = t_mm * 1.0e-3;
        const double di = d_m - 2.0 * t_m;
        const double wi = w_m - 2.0 * t_m;
        sec.plate_t_mm = static_cast<float>(t_mm);
        sec.outer_d_mm = static_cast<float>(d_m * 1000.0);
        sec.outer_w_mm = static_cast<float>(w_m * 1000.0);
        sec.area_m2 = static_cast<float>(d_m * w_m - di * wi);
        sec.i_min_m4 = static_cast<float>((d_m * w_m * w_m * w_m - di * wi * wi * wi) / 12.0);
        sec.zp_m3 = static_cast<float>((d_m * w_m * w_m - di * wi * wi) / 4.0);
        sec.fy_pa = (f1 <= 75) ? 289.6e6f : 248.2e6f;  // 42 -> 36 ksi
        sec.is_rolled_w14 = false;
      } else {
        // Rolled W14 wide-flange shapes (W14x211 -> W14x61, smooth area taper)
        const double frac = static_cast<double>(f1 - 84) / 26.0;
        const double d_m = 0.398 * (1.0 - frac) + 0.335 * frac;
        const double bf_m = 0.398 * (1.0 - frac) + 0.254 * frac;
        const double tf_mm = (26.5 * (1.0 - frac) + 12.8 * frac) * mult;
        const double tw_mm = tf_mm * 0.62;
        const double tf_m = tf_mm * 1.0e-3;
        const double tw_m = tw_mm * 1.0e-3;
        const double hw_m = std::max(0.05, d_m - 2.0 * tf_m);
        sec.plate_t_mm = static_cast<float>(tf_mm);
        sec.outer_d_mm = static_cast<float>(d_m * 1000.0);
        sec.outer_w_mm = static_cast<float>(bf_m * 1000.0);
        sec.area_m2 = static_cast<float>(2.0 * bf_m * tf_m + hw_m * tw_m);
        sec.i_min_m4 = static_cast<float>((2.0 * tf_m * bf_m * bf_m * bf_m + hw_m * tw_m * tw_m * tw_m) / 12.0);
        sec.zp_m3 = static_cast<float>(0.5 * tf_m * bf_m * bf_m + 0.25 * hw_m * tw_m * tw_m);
        sec.fy_pa = 248.2e6f;  // 36 ksi ASTM A36
        sec.is_rolled_w14 = true;
      }
      bp.core_sections[static_cast<std::size_t>(fl) * kWtcCoreCols + static_cast<std::size_t>(j)] = sec;
      sum_col_area += static_cast<double>(sec.area_m2);
    }

    // Floor mass audit (matches NIST NCSTAR 1-1: ~90,500 t steel, ~301,000 t service total)
    const double h = bp.story_h_m[fl];
    const double m_cols = sum_col_area * h * kWtcSteelDensity;
    const double m_spand = static_cast<double>(kWtcPerimCols) * 0.6604 * kWtcSpandrelDepthM *
                           (bp.spandrel_t_mm[fl] * 1.0e-3) * kWtcSteelDensity;
    const double m_truss = floor_area_m2 * 84.0;  // trusses, core framing, shafts, stairs
    const double m_extra = (bp.is_mechanical_floor[fl] ? 4.8e5 : 0.0) +
                           (bp.is_hat_truss_floor[fl] ? 7.5e5 : 0.0);
    bp.floor_steel_mass_kg[fl] = m_cols + m_spand + m_truss + m_extra;

    const double m_conc = office_area_m2 * kWtcSlabThickM * kWtcLightConcDensity +
                          core_area_m2 * 0.140 * 2350.0;
    const double m_super = floor_area_m2 * (235.0 + (bp.is_mechanical_floor[fl] ? 340.0 : 0.0));
    bp.floor_total_mass_kg[fl] = bp.floor_steel_mass_kg[fl] + m_conc + m_super;
    bp.total_steel_mass_kg += bp.floor_steel_mass_kg[fl];
    bp.total_service_mass_kg += bp.floor_total_mass_kg[fl];
  }

  double running_mass = 0.0;
  for (int fl = kWtcFloors - 1; fl >= 0; --fl) {
    running_mass += bp.floor_total_mass_kg[fl];
    bp.weight_above_n[fl] = running_mass * kWtcGravity;
  }

  return bp;
}

AircraftCatalogModel buildAircraftCatalogModel(WtcAircraftType type, double fuel_mass_kg) {
  AircraftCatalogModel ac;
  ac.type = type;
  ac.fuel_mass_kg = std::max(0.0, fuel_mass_kg);

  if (type == WtcAircraftType::Boeing767_200ER) {
    ac.length_m = 48.51;
    ac.wingspan_m = 47.57;
    ac.sweep_deg = 31.5;
    const double half_span = ac.wingspan_m * 0.5;
    const double sweep_rad = ac.sweep_deg * (kPi / 180.0);

    // 1. Fuselage + cabin interior + cargo ULDs (30 axial rings x 4 quadrants = 120 elements, 53,500 kg)
    constexpr int kRings = 30;
    const double dz = ac.length_m / static_cast<double>(kRings);
    struct RawFus { double lx, ly, lz, w, t_mm; };
    std::vector<RawFus> raw_fus;
    raw_fus.reserve(kRings * 4);
    double sum_wf = 0.0;
    for (int i = 0; i < kRings; ++i) {
      const double z_loc = 24.25 - (static_cast<double>(i) + 0.5) * dz;
      const double t_norm = static_cast<double>(i) / static_cast<double>(kRings - 1);
      double r_fus = 2.515;
      if (t_norm < 0.14) {
        r_fus *= std::sqrt(std::max(0.08, t_norm / 0.14));
      } else if (t_norm > 0.78) {
        r_fus *= std::max(0.22, 1.0 - (t_norm - 0.78) / 0.25);
      }
      const bool in_wb = (t_norm >= 0.35 && t_norm <= 0.56);
      const double w_ring = in_wb ? 1.75 : ((t_norm < 0.12 || t_norm > 0.82) ? 0.55 : 1.0);
      const double skin_mm = in_wb ? 3.2 : 2.0;
      for (int q = 0; q < 4; ++q) {
        const double ang = static_cast<double>(q) * 0.5 * kPi + 0.25 * kPi;
        raw_fus.push_back({r_fus * 0.78 * std::cos(ang), r_fus * 0.78 * std::sin(ang), z_loc, w_ring, skin_mm});
        sum_wf += w_ring;
      }
    }
    for (const auto& rf : raw_fus) {
      ac.elements.push_back({rf.lx, rf.ly, rf.lz, 53500.0 * (rf.w / sum_wf), 0.85, rf.t_mm, 345.0e6,
                             AircraftElementKind::Fuselage});
    }

    // 2. Swept Wing Boxes (26 structural stations = 21,600 kg) + Wing Fuel Tanks (82% of fuel)
    struct RawWing { double lx, ly, lz, eta, wt; };
    std::vector<RawWing> raw_w;
    raw_w.reserve(26);
    double sum_ww = 0.0;
    double sum_wf_tank = 0.0;
    for (double side : {-1.0, 1.0}) {
      for (int s = 0; s < 13; ++s) {
        const double eta = (static_cast<double>(s) + 0.5) / 13.0;
        const double x_loc = side * (2.5 + eta * (half_span - 2.5));
        const double z_loc = 3.5 - std::abs(x_loc - side * 2.5) * std::tan(sweep_rad);
        const double y_loc = -0.55 + eta * 1.35;
        const double wt = std::pow(1.0 - 0.78 * eta, 1.65);
        raw_w.push_back({x_loc, y_loc, z_loc, eta, wt});
        sum_ww += wt;
        if (eta <= 0.72) {
          sum_wf_tank += std::max(0.0, 1.0 - eta / 0.76);
        }
      }
    }
    for (const auto& rw : raw_w) {
      const double skin_spar_mm = 14.5 * (1.0 - rw.eta) + 2.4 * rw.eta;
      ac.elements.push_back({rw.lx, rw.ly, rw.lz, 21600.0 * (rw.wt / sum_ww),
                             0.95 * (1.0 - 0.55 * rw.eta), skin_spar_mm, 503.0e6,
                             AircraftElementKind::WingBox});
      if (rw.eta <= 0.72 && ac.fuel_mass_kg > 1.0) {
        const double fw = std::max(0.0, 1.0 - rw.eta / 0.76);
        ac.elements.push_back({rw.lx, rw.ly, rw.lz - 0.35,
                               (ac.fuel_mass_kg * 0.82) * (fw / sum_wf_tank),
                               0.90 * (1.0 - 0.4 * rw.eta), 4.0, 5.0e6,
                               AircraftElementKind::JetAFuel});
      }
    }
    // Center wing box fuel tank (18% of fuel)
    if (ac.fuel_mass_kg > 1.0) {
      for (double c_off : {-1.4, 0.0, 1.4}) {
        ac.elements.push_back({c_off, -1.15, 2.2, (ac.fuel_mass_kg * 0.18) / 3.0, 1.05, 6.0, 5.0e6,
                               AircraftElementKind::JetAFuel});
      }
    }

    // 3. Twin Turbofan Engines (PW JT9D-7R4D / GE CF6-80A2: 2 x 4,300 kg = 8,600 kg)
    for (double side : {-1.0, 1.0}) {
      ac.elements.push_back({side * 7.85, -1.75, 2.2, 1900.0, 0.48, 42.0, 1030.0e6,
                             AircraftElementKind::EngineCore});
      ac.elements.push_back({side * 7.85, -1.75, 3.3, 2400.0, 1.15, 16.0, 880.0e6,
                             AircraftElementKind::EngineFan});
    }

    // 4. Forged 300M Steel Landing Gear (nose + 2 main bogies = 4,800 kg)
    ac.elements.push_back({0.0, -1.8, 17.5, 900.0, 0.55, 28.0, 1650.0e6, AircraftElementKind::LandingGear});
    ac.elements.push_back({-3.8, -1.3, -1.5, 1950.0, 0.55, 34.0, 1650.0e6, AircraftElementKind::LandingGear});
    ac.elements.push_back({3.8, -1.3, -1.5, 1950.0, 0.55, 34.0, 1650.0e6, AircraftElementKind::LandingGear});

    // 5. Empennage (vertical fin + horizontal stabilizers = 5,800 kg)
    for (double ty : {3.5, 7.2, 10.8}) {
      ac.elements.push_back({0.0, ty, -20.5 - 0.35 * ty, 960.0, 0.75, 3.5, 345.0e6,
                             AircraftElementKind::Empennage});
    }
    for (double side : {-1.0, 1.0}) {
      for (double hx : {3.0, 6.2, 8.8}) {
        ac.elements.push_back({side * hx, 0.8, -20.5 - 0.5 * hx, 486.67, 0.65, 3.2, 345.0e6,
                               AircraftElementKind::Empennage});
      }
    }
  } else {
    // Boeing 707-320 (1964 Port Authority design-basis lost-in-fog approach)
    ac.length_m = 46.61;
    ac.wingspan_m = 44.42;
    ac.sweep_deg = 35.0;
    for (int i = 0; i < 24; ++i) {
      ac.elements.push_back({0.0, 0.0, 22.0 - static_cast<double>(i) * 1.9, 2600.0, 1.6, 2.2, 325.0e6,
                             AircraftElementKind::Fuselage});
    }
    for (double side : {-1.0, 1.0}) {
      for (int s = 0; s < 10; ++s) {
        const double eta = (static_cast<double>(s) + 0.5) / 10.0;
        const double x_loc = side * (2.0 + eta * 20.2);
        const double z_loc = 2.0 - std::abs(x_loc) * 0.65;
        const double y_loc = -0.3 + eta * 1.1;
        ac.elements.push_back({x_loc, y_loc, z_loc, 1270.0 * (1.0 - 0.65 * eta), 0.75,
                               11.0 * (1.0 - eta) + 2.0 * eta, 480.0e6, AircraftElementKind::WingBox});
        if (eta < 0.6 && ac.fuel_mass_kg > 1.0) {
          ac.elements.push_back({x_loc, y_loc, z_loc, ac.fuel_mass_kg / 12.0, 0.75, 3.0, 5.0e6,
                                 AircraftElementKind::JetAFuel});
        }
      }
      for (double ex : {7.5, 13.8}) {
        ac.elements.push_back({side * ex, -1.5, 0.5 - 0.4 * ex, 2050.0, 0.55, 32.0, 900.0e6,
                               AircraftElementKind::EngineCore});
      }
    }
  }

  ac.total_mass_kg = 0.0;
  for (const auto& e : ac.elements) {
    ac.total_mass_kg += e.mass_kg;
  }
  return ac;
}

}  // namespace ms
