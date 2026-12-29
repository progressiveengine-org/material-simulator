// SPDX-License-Identifier: AGPL-3.0-only
//
// Millimeter-Accurate Structural Blueprint Catalog for World Trade Center Towers
// (WTC 1 North Tower & WTC 2 South Tower) and Boeing 767-200ER / 707-320 Airframes.
//
// Grounded strictly in NIST NCSTAR 1-1, 1-2A, 1-2B, 1-3D, 1-5, 1-6, and 1-6A:
//   - All 110 stories, exact 63.1444 m (207 ft 2 in) square plan footprint
//   - 236 perimeter welded box columns per floor (59/face @ 1016.0 mm centers,
//     355.6 x 355.6 mm box, plate gauges quantized to 1/16 in = 1.5875 mm from
//     82.55 mm trident base down to 6.35 mm upper stories, 14 ASTM grades 36-100 ksi)
//   - 236 spandrel plates per floor (1320.8 mm deep, 38.1 -> 9.525 mm)
//   - 47 central core columns per floor (26.5176 x 41.7576 m core footprint,
//     rotated 90 deg between WTC 1 E-W long axis and WTC 2 N-S long axis;
//     heavy built-up box sections Floors 1-83 tapering smoothly into rolled W14
//     wide-flange sections Floors 84-110)
//   - Open-web composite floor trusses (736.6 mm deep, 2032.0 mm spacing,
//     18.288 m long span & 10.668 m short span, 101.6 mm lightweight concrete slab)
//   - Floors 107-110 space-frame Hat Truss & mechanical floors {7,8,41,42,75,76,108,109}
//   - NIST NCSTAR 1-3D temperature-dependent steel modulus E(T), yield Fy(T),
//     specific heat c_p(T), Fields & Fields high-temperature power-law creep,
//     and CAFCO Blaze-Shield DC/F SFRM thermal conductivity k_SFRM(T).
#pragma once

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

inline constexpr int kWtcFloors = 110;
inline constexpr int kWtcPerimPerFace = 59;
inline constexpr int kWtcPerimCols = 236;   // 4 faces x 59 columns
inline constexpr int kWtcCoreCols = 47;     // NIST columns 501-1008
inline constexpr int kWtcFloorSectors = 16; // 4 spatial sectors per face (15.79 m each)

inline constexpr double kWtcPlanWidthM = 63.1444;     // 207 ft 2 in
inline constexpr double kWtcHalfWidthM = 31.5722;
inline constexpr double kWtcColSpacingM = 1.0160;     // 40.0 in
inline constexpr double kWtcPerimBoxOuterM = 0.3556;  // 14.0 in square welded box
inline constexpr double kWtcSpandrelDepthM = 1.3208;  // 52.0 in spandrel plate depth
inline constexpr double kWtcTrussDepthM = 0.7366;     // 29.0 in open-web bar joist
inline constexpr double kWtcTrussSpacingM = 2.0320;   // 6 ft 8 in (alternate columns)
inline constexpr double kWtcLongSpanM = 18.2880;      // 60 ft 0 in
inline constexpr double kWtcShortSpanM = 10.6680;     // 35 ft 0 in
inline constexpr double kWtcSlabThickM = 0.1016;      // 4.0 in lightweight concrete
inline constexpr double kWtcSteelDensity = 7850.0;    // kg/m^3
inline constexpr double kWtcLightConcDensity = 1760.0;// kg/m^3
inline constexpr double kWtcGravity = 9.80665;        // m/s^2
inline constexpr double kWtcStefanBoltzmann = 5.670374419e-8;
inline constexpr double kWtcSpliceBoltTensileN = 2.1e6;       // 4x ASTM A325/A490 column splice capacity
inline constexpr double kWtcHatTrussOutriggerCapN = 185.0e6;  // Floors 107-110 outrigger transfer cap
inline constexpr double kWtcAcousticCeilingEqMm = 14.0;       // Mineral-fiber suspended ceiling lag

enum class WtcTowerId : std::uint8_t {
  Wtc1North = 1,  // Roof 417.0 m + 110.0 m broadcast spire, core long axis East-West
  Wtc2South = 2,  // Roof 415.1 m, core long axis North-South (rotated 90 deg)
};

enum class WtcAircraftType : std::uint8_t {
  Boeing767_200ER = 0,  // AA Flight 11 & UA Flight 175 (47.57 m wingspan, 48.51 m length)
  Boeing707_320 = 1,    // 1964 Port Authority design basis (44.42 m wingspan, 46.61 m length)
};

enum class AircraftElementKind : std::uint8_t {
  Fuselage = 0,
  WingBox = 1,
  EngineCore = 2,  // Dense Inconel 718 / 4340 steel rotor shaft + turbine hub
  EngineFan = 3,   // Ti-6Al-4V fan/compressor casing & pylon
  LandingGear = 4, // 300M forged ultra-high-strength steel bogies & struts
  JetAFuel = 5,    // Liquid kerosene parcels (hydrodynamic ram + floor deposition)
  Empennage = 6,   // Vertical fin + horizontal stabilizers
};

/// Single structural column segment on a specific floor with exact millimeter geometry.
struct WtcColumnSection {
  float plate_t_mm = 6.35f;    // Governing flange/plate thickness [mm]
  float outer_d_mm = 355.6f;   // Major outer depth [mm]
  float outer_w_mm = 355.6f;   // Minor outer width [mm]
  float area_m2 = 0.00887f;    // Exact steel cross-sectional area [m^2]
  float i_min_m4 = 1.80e-4f;   // Weak-axis second moment of area [m^4]
  float zp_m3 = 1.18e-3f;      // Plastic section modulus [m^3]
  float fy_pa = 344.7e6f;      // Specified ASTM yield strength at 20 C [Pa]
  bool is_rolled_w14 = false;  // True for upper-story core rolled wide-flange shapes
};

/// Complete 110-story millimeter structural blueprint of WTC 1 or WTC 2.
struct WtcTowerBlueprint {
  WtcTowerId tower_id = WtcTowerId::Wtc1North;
  double roof_height_m = 417.0;
  double spire_height_m = 110.0;
  double total_steel_mass_kg = 0.0;
  double total_service_mass_kg = 0.0;

  std::array<double, kWtcFloors> story_h_m{};
  std::array<double, kWtcFloors + 1> floor_y_m{};  // 0 = plaza grade, 110 = roof
  std::array<double, kWtcFloors> spandrel_t_mm{};
  std::array<double, kWtcFloors> floor_steel_mass_kg{};
  std::array<double, kWtcFloors> floor_total_mass_kg{};
  std::array<double, kWtcFloors> weight_above_n{};
  std::array<bool, kWtcFloors> is_mechanical_floor{};
  std::array<bool, kWtcFloors> is_hat_truss_floor{};

  // Plan geometry of the 236 perimeter columns (Face 0=N z=-W/2, 1=E x=+W/2, 2=S z=+W/2, 3=W x=-W/2)
  std::array<double, kWtcPerimCols> perim_x_m{};
  std::array<double, kWtcPerimCols> perim_z_m{};
  std::array<std::uint8_t, kWtcPerimCols> perim_face{};
  std::array<std::uint8_t, kWtcPerimCols> perim_sector{};

  // Plan geometry of the 16 perimeter/truss floor sectors
  std::array<double, kWtcFloorSectors> sector_x_m{};
  std::array<double, kWtcFloorSectors> sector_z_m{};
  std::array<std::uint8_t, kWtcFloorSectors> sector_face{};
  std::array<bool, kWtcFloorSectors> sector_is_long_span{};

  // Plan geometry of the 47 core columns (rotated 90 deg between WTC 1 and WTC 2)
  std::array<double, kWtcCoreCols> core_x_m{};
  std::array<double, kWtcCoreCols> core_z_m{};
  std::array<std::uint8_t, kWtcCoreCols> core_nearest_sector{};

  // Flattened [floor * kWtcPerimCols + col] and [floor * kWtcCoreCols + col] catalogs
  std::vector<WtcColumnSection> perim_sections; // 110 * 236 = 25,960 exact column segments
  std::vector<WtcColumnSection> core_sections;  // 110 * 47  =  5,170 exact column segments

  [[nodiscard]] const WtcColumnSection& perimSection(int fl, int col) const noexcept {
    return perim_sections[static_cast<std::size_t>(fl) * kWtcPerimCols + static_cast<std::size_t>(col)];
  }
  [[nodiscard]] const WtcColumnSection& coreSection(int fl, int col) const noexcept {
    return core_sections[static_cast<std::size_t>(fl) * kWtcCoreCols + static_cast<std::size_t>(col)];
  }
};

/// Single physical sub-component of the discretized aircraft airframe.
struct AircraftSubElement {
  double lx_m = 0.0;        // Local spanwise coordinate (+right wing)
  double ly_m = 0.0;        // Local vertical coordinate (+up)
  double lz_m = 0.0;        // Local longitudinal coordinate (+forward toward nose)
  double mass_kg = 0.0;     // Exact sub-component mass [kg]
  double radius_m = 0.75;   // Effective interaction cross-section radius [m]
  double wall_t_mm = 3.0;   // Local skin/spar/casing gauge [mm]
  double yield_pa = 345e6;  // Alloy room-temperature yield strength [Pa]
  AircraftElementKind kind = AircraftElementKind::Fuselage;
};

struct AircraftCatalogModel {
  WtcAircraftType type = WtcAircraftType::Boeing767_200ER;
  double length_m = 48.51;
  double wingspan_m = 47.57;
  double sweep_deg = 31.5;
  double total_mass_kg = 0.0;
  double fuel_mass_kg = 0.0;
  std::vector<AircraftSubElement> elements;
};

// ---------------------------------------------------------------------------
// Blueprint & Aircraft Builders
// ---------------------------------------------------------------------------
[[nodiscard]] WtcTowerBlueprint buildWtcTowerBlueprint(WtcTowerId tower_id);
[[nodiscard]] AircraftCatalogModel buildAircraftCatalogModel(WtcAircraftType type, double fuel_mass_kg);

// ---------------------------------------------------------------------------
// NIST NCSTAR 1-3D & 1-6A Elevated-Temperature Constitutive Functions
// ---------------------------------------------------------------------------
/// NIST NCSTAR 1-3D steel elastic modulus retention factor E(T) / E(20 C).
[[nodiscard]] double nistSteelKe(double temp_c) noexcept;

/// NIST NCSTAR 1-3D steel yield strength retention factor Fy(T) / Fy(20 C).
[[nodiscard]] double nistSteelKy(double temp_c) noexcept;

/// Carbon structural steel specific heat capacity c_p(T) [J/(kg*K)] with 735 C phase peak.
[[nodiscard]] double nistSteelSpecificHeat(double temp_c) noexcept;

/// CAFCO Blaze-Shield DC/F SFRM temperature-dependent thermal conductivity [W/(m*K)] (NIST 1-6A).
[[nodiscard]] double nistSfrmConductivity(double temp_c) noexcept;

/// Fields & Fields (NISTIR 4497 / NCSTAR 1-3D) strain-hardening high-temperature
/// creep strain rate d(eps_cr)/dt [1/s] scaled by (Fy_A36 / Fy_20).
[[nodiscard]] double nistFieldsFieldsCreepRate(double temp_c,
                                               double stress_pa,
                                               double fy20_pa,
                                               double eps_cr_current) noexcept;

/// Sub-stepped lumped-capacitance radiative + convective + SFRM-conductive steel heating ODE.
[[nodiscard]] double stepSteelTemperatureC(double temp_steel_c,
                                           double temp_gas_c,
                                           double hp_over_a_m1,
                                           double d_sfrm_mm,
                                           double dt_s,
                                           double eps_eff = 0.52,
                                           double h_cool_ambient = 0.0) noexcept;

/// Dynamic Johnson-Cook / Cowper-Symonds plastic shear + 3-hinge bending + membrane tearing
/// severance energy [J] for a single steel column segment at impact velocity `impact_speed_m_s`.
[[nodiscard]] double computeColumnSeveranceEnergyJ(const WtcColumnSection& sec,
                                                   double impact_speed_m_s) noexcept;

}  // namespace ms
