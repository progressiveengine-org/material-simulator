// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/drivesim_roadside_impact_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPiR = 3.14159265358979323846;
}  // namespace

DriveSimPropKind parseDriveSimPropKind(std::string_view name) noexcept {
  if (name == "sign_206_stop" || name == "stop") return DriveSimPropKind::SignStvo206StopDual;
  if (name == "traffic_light_cantilever" || name == "traffic_light" || name == "ampel") return DriveSimPropKind::TrafficLightCantilever;
  if (name == "ped_light" || name == "pedestrian_light") return DriveSimPropKind::PedestrianLightPole;
  if (name == "street_lamp" || name == "lamp") return DriveSimPropKind::StreetLamp7m;
  if (name == "bus_shelter" || name == "shelter") return DriveSimPropKind::BusTramShelterGlass;
  if (name == "level_crossing_boom" || name == "boom" || name == "crossing") return DriveSimPropKind::LevelCrossingBoom;
  if (name == "armco_guardrail" || name == "guardrail" || name == "bollard") return DriveSimPropKind::ArmcoGuardrailBollard;
  return DriveSimPropKind::SignStvo205Yield;
}

PoleFoundationKind parsePoleFoundationKind(std::string_view name) noexcept {
  if (name == "en12767_breakaway" || name == "breakaway") return PoleFoundationKind::En12767BreakawaySleeve;
  if (name == "flange_4m20" || name == "flange" || name == "bolts") return PoleFoundationKind::FlangeAnchorBolts4M20;
  if (name == "corroded_base" || name == "rusted" || name == "corroded") return PoleFoundationKind::CorrodedRustedBase;
  return PoleFoundationKind::RigidConcreteSocket;
}

DriveSimVehiclePreset parseDriveSimVehiclePreset(std::string_view name) noexcept {
  if (name == "vw_t4_suv" || name == "suv" || name == "van") return DriveSimVehiclePreset::VwT4SuvVan;
  if (name == "actros_truck" || name == "truck" || name == "actros") return DriveSimVehiclePreset::ActrosHeavyTruck;
  return DriveSimVehiclePreset::Passat3bgSedan;
}

double DriveSimRoadsideImpact3DSolver::analyticalEn1317Asi(double ax_g, double ay_g, double az_g) noexcept {
  // EN 1317-1 standard Acceleration Severity Index: sqrt((ax/12)^2 + (ay/9)^2 + (az/10)^2)
  return std::sqrt((ax_g / 12.0) * (ax_g / 12.0) + (ay_g / 9.0) * (ay_g / 9.0) + (az_g / 10.0) * (az_g / 10.0));
}

DriveSimRoadsideImpact3DSolver::DriveSimRoadsideImpact3DSolver(const DriveSimRoadsideConfig& cfg) : cfg_(cfg) {
  reset();
}

void DriveSimRoadsideImpact3DSolver::setConfig(const DriveSimRoadsideConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void DriveSimRoadsideImpact3DSolver::configurePropGeometry() {
  pieces_.clear();
  MetalTubeConfig tc{};
  tc.alloy = TubeAlloyPreset::SteelS235Galv;
  tc.section = TubeCrossSection::CircularTube;
  tc.mode = TubeLoadingMode::CombinedBendTwistAxial;
  tc.load_intensity_01 = 0.05;
  tc.corrosion_loss_01 = (cfg_.foundation == PoleFoundationKind::CorrodedRustedBase) ? 0.55 : 0.0;

  cant_arm_len_m_ = 0.0;
  cant_arm_mass_kg_ = 0.0;
  int pid = 1;

  switch (cfg_.prop) {
    case DriveSimPropKind::SignStvo205Yield:
      summary_.prop_name = "DriveSim StVO 205 Yield Sign (D=60mm)";
      tc.outer_diameter_mm = 60.0; tc.wall_thickness_mm = 2.2; tc.length_m = 2.80; tc.top_diameter_ratio = 1.0;
      foundation_break_kn_ = 32.0;
      // Inverted triangular red-bordered Yield sign plate (0.90 m wide) clamped at y = 2.35 m
      pieces_.push_back({pid++, "stvo_205_yield_plate", 0.05, 2.35, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0.80, 0.90, 0xdc2626u, false, false, false});
      pieces_.push_back({pid++, "stvo_205_white_core", 0.06, 2.37, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0.56, 0.64, 0xf8fafcu, false, false, false});
      pieces_.push_back({pid++, "sign_clamp_upper", 0.0, 2.55, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.09, 0.05, 0.09, 0x334155u, false, false, false});
      pieces_.push_back({pid++, "sign_clamp_lower", 0.0, 2.10, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.09, 0.05, 0.09, 0x334155u, false, false, false});
      break;

    case DriveSimPropKind::SignStvo206StopDual:
      summary_.prop_name = "DriveSim StVO 206 STOP + Sub-Plate (D=60mm)";
      tc.outer_diameter_mm = 60.0; tc.wall_thickness_mm = 2.4; tc.length_m = 3.00; tc.top_diameter_ratio = 1.0;
      foundation_break_kn_ = 35.0;
      pieces_.push_back({pid++, "stvo_206_stop_octagon", 0.05, 2.48, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0.88, 0.88, 0xb91c1cu, false, false, false});
      pieces_.push_back({pid++, "stvo_1000_subplate", 0.05, 1.82, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0.34, 0.62, 0xf1f5f9u, false, false, false});
      break;

    case DriveSimPropKind::TrafficLightCantilever:
      summary_.prop_name = "DriveSim Cantilever Traffic Light (Ampel D=168mm)";
      tc.outer_diameter_mm = 168.0; tc.wall_thickness_mm = 4.5; tc.length_m = 5.40; tc.top_diameter_ratio = 0.68;
      tc.section = TubeCrossSection::OctagonalTaperedMast;
      tc.alloy = TubeAlloyPreset::SteelS355Struct;
      foundation_break_kn_ = 165.0;
      cant_arm_len_m_ = 3.10;
      cant_arm_mass_kg_ = 52.0;
      // Overhead cantilever boom + 3-aspect signal housings (red/amber/green)
      pieces_.push_back({pid++, "cantilever_arm_boom", 0.0, 5.15, 1.45, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.14, 0.14, 3.00, 0x64748bu, false, false, false});
      pieces_.push_back({pid++, "signal_head_overhead", 0.06, 4.78, 2.40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.24, 0.82, 0.30, 0x1e293bu, false, false, false});
      pieces_.push_back({pid++, "signal_lens_red", 0.18, 5.02, 2.40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05, 0.20, 0.20, 0xef4444u, false, true, false});
      pieces_.push_back({pid++, "signal_lens_amber", 0.18, 4.78, 2.40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05, 0.20, 0.20, 0xf59e0bu, false, true, false});
      pieces_.push_back({pid++, "signal_lens_green", 0.18, 4.54, 2.40, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05, 0.20, 0.20, 0x22c55eu, false, true, false});
      pieces_.push_back({pid++, "signal_head_side", 0.08, 2.75, 0.22, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.22, 0.72, 0.26, 0x1e293bu, false, false, false});
      break;

    case DriveSimPropKind::PedestrianLightPole:
      summary_.prop_name = "DriveSim Pedestrian Signal Pole (pedlights.cpp D=100mm)";
      tc.outer_diameter_mm = 100.0; tc.wall_thickness_mm = 3.2; tc.length_m = 2.60; tc.top_diameter_ratio = 0.90;
      foundation_break_kn_ = 64.0;
      pieces_.push_back({pid++, "ped_signal_housing", 0.05, 2.25, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.18, 0.62, 0.26, 0x1d2022u, false, false, false});
      pieces_.push_back({pid++, "ped_red_figure", 0.14, 2.40, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0.20, 0.20, 0xef4444u, false, true, false});
      pieces_.push_back({pid++, "ped_green_figure", 0.14, 2.10, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0.20, 0.20, 0x22c55eu, false, true, false});
      pieces_.push_back({pid++, "ped_yellow_button_box", -0.09, 1.05, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.12, 0.26, 0.14, 0xeab308u, false, false, false});
      break;

    case DriveSimPropKind::StreetLamp7m:
      summary_.prop_name = "DriveSim 7.2m Street Lamp Pole (props.cpp D=150->100mm)";
      tc.outer_diameter_mm = 150.0; tc.wall_thickness_mm = 3.5; tc.length_m = 7.20; tc.top_diameter_ratio = 0.67;
      foundation_break_kn_ = 118.0;
      cant_arm_len_m_ = 1.30;
      cant_arm_mass_kg_ = 18.0;
      pieces_.push_back({pid++, "lamp_bracket_arm", 0.0, 7.18, 0.65, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.07, 0.07, 1.30, 0x70757au, false, false, false});
      pieces_.push_back({pid++, "luminaire_head", 0.0, 7.16, 1.30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.24, 0.10, 0.56, 0xd8d8d0u, false, false, false});
      pieces_.push_back({pid++, "luminaire_diffuser_glass", 0.0, 7.08, 1.30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.20, 0.04, 0.50, 0xfef08au, false, true, false});
      break;

    case DriveSimPropKind::BusTramShelterGlass:
      summary_.prop_name = "DriveSim Bus/Tram Shelter + Tempered Glass (stopmodels.cpp)";
      tc.outer_diameter_mm = 76.0; tc.wall_thickness_mm = 3.0; tc.length_m = 2.50; tc.top_diameter_ratio = 1.0;
      tc.section = TubeCrossSection::SquareHollowShs;
      foundation_break_kn_ = 72.0;
      pieces_.push_back({pid++, "shelter_roof_canopy", 0.35, 2.42, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.55, 0.09, 2.80, 0x3a3f44u, false, false, false});
      pieces_.push_back({pid++, "shelter_wood_bench", 0.45, 0.48, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.44, 0.08, 1.85, 0x8d6239u, false, false, false});
      // 12 Voronoi tempered glass wall tiles (3 rows x 4 cols)
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
          pieces_.push_back({pid++, "shelter_glass_shard",
                             0.10, 0.55 + 0.62 * static_cast<double>(r), -0.95 + 0.63 * static_cast<double>(c),
                             0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0.58, 0.58, 0x93c5fdu, false, true, false});
        }
      }
      break;

    case DriveSimPropKind::LevelCrossingBoom:
      summary_.prop_name = "DriveSim Level Crossing Boom Barrier (levelcrossings.cpp)";
      tc.outer_diameter_mm = 110.0; tc.wall_thickness_mm = 3.6; tc.length_m = 2.10; tc.top_diameter_ratio = 1.0;
      tc.alloy = TubeAlloyPreset::Al6061T6;
      foundation_break_kn_ = 55.0;
      cant_arm_len_m_ = 3.80;
      cant_arm_mass_kg_ = 16.0;
      // Red/white striped hollow aluminum barrier boom arm (4 segments)
      for (int s = 0; s < 4; ++s) {
        pieces_.push_back({pid++, "boom_stripe_segment", 0.0, 1.02, 0.55 + 0.85 * static_cast<double>(s),
                           0, 0, 0, 0, 0, 0, 0, 0, 0, 0.08, 0.10, 0.82,
                           (s % 2 == 0) ? 0xc4161cu : 0xf2f2eeu, false, false, false});
      }
      pieces_.push_back({pid++, "andreaskreuz_201", 0.06, 1.88, -0.10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0.72, 0.72, 0xef4444u, false, false, false});
      break;

    case DriveSimPropKind::ArmcoGuardrailBollard:
      summary_.prop_name = "DriveSim Armco W-Beam Guardrail + Bollard (racetrack.cpp)";
      tc.outer_diameter_mm = 130.0; tc.wall_thickness_mm = 4.0; tc.length_m = 1.15; tc.top_diameter_ratio = 0.92;
      tc.alloy = TubeAlloyPreset::SteelS355Struct;
      foundation_break_kn_ = 140.0;
      // Corrugated W-beam ribbon panels + red/white bollard cap
      for (int k = 0; k < 4; ++k) {
        pieces_.push_back({pid++, "armco_wbeam_rail", 0.14, 0.62, -1.50 + 1.00 * static_cast<double>(k),
                           0, 0, 0, 0, 0, 0, 0, 0, 0, 0.09, 0.31, 0.98, 0x94a3b8u, false, false, false});
      }
      pieces_.push_back({pid++, "bollard_red_band", 0.0, 0.64, -1.65, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.15, 0.24, 0.15, 0xdc2626u, false, false, false});
      break;
  }

  // Adjust foundation shear threshold according to selected ground mount
  if (cfg_.foundation == PoleFoundationKind::En12767BreakawaySleeve) {
    foundation_break_kn_ = std::min(foundation_break_kn_, 20.0);
    summary_.en12767_class = "NE_BREAKAWAY_SAFE";
  } else if (cfg_.foundation == PoleFoundationKind::FlangeAnchorBolts4M20) {
    foundation_break_kn_ *= 0.85;
    summary_.en12767_class = "LE_FLANGE_BOLTED";
  } else if (cfg_.foundation == PoleFoundationKind::CorrodedRustedBase) {
    foundation_break_kn_ *= 0.32;
    summary_.en12767_class = "CORRODED_SHEAR_RISK";
  } else {
    summary_.en12767_class = "HE_RIGID_SOCKET";
  }

  // Vehicle mass & bumper geometry
  if (cfg_.vehicle == DriveSimVehiclePreset::VwT4SuvVan) {
    veh_mass_kg_ = 2400.0;
  } else if (cfg_.vehicle == DriveSimVehiclePreset::ActrosHeavyTruck) {
    veh_mass_kg_ = 18000.0;
  } else {
    veh_mass_kg_ = 1450.0;
  }

  tc.dent_height_frac = std::clamp(cfg_.bumper_height_m / std::max(0.8, tc.length_m), 0.15, 0.78);
  tube_solver_.setConfig(tc);

  summary_.pole_outer_d_mm = tc.outer_diameter_mm;
  summary_.pole_wall_t_mm = tc.wall_thickness_mm * (1.0 - tc.corrosion_loss_01);
  summary_.pole_height_m = tc.length_m;
}

void DriveSimRoadsideImpact3DSolver::reset() {
  time_s_ = 0.0;
  veh_x_m_ = -1.85;
  veh_v_ms_ = std::clamp(cfg_.impact_speed_kmh, 15.0, 160.0) / 3.6;
  impact_t_s_ = -1.0;
  pole_tilt_rad_ = 0.0;
  pole_omega_ = 0.0;
  pole_twist_rad_ = 0.0;
  pole_base_shift_x_ = 0.0;
  pole_base_shift_y_ = 0.0;
  summary_ = {};
  summary_.vehicle_x_m = veh_x_m_;
  summary_.vehicle_speed_kmh = veh_v_ms_ * 3.6;
  summary_.status = "APPROACHING";
  configurePropGeometry();
}

DriveSimRoadsideSummary DriveSimRoadsideImpact3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.035);
  time_s_ += dt;

  const double v0_ms = std::clamp(cfg_.impact_speed_kmh, 15.0, 160.0) / 3.6;
  const double offset_m = std::clamp(cfg_.impact_offset_m, 0.0, 0.45);
  const double h_bump = std::clamp(cfg_.bumper_height_m, 0.40, 0.95);
  const double ke_veh_kj = 0.5 * veh_mass_kg_ * v0_ms * v0_ms * 1e-3;

  // Advance vehicle toward pole at x = 0 (bumper front sits at veh_x_m_ + 1.15)
  veh_x_m_ += veh_v_ms_ * dt;
  const double bumper_front_x = veh_x_m_ + 1.15;

  if (!summary_.hit_occurred && bumper_front_x >= -0.05) {
    summary_.hit_occurred = true;
    impact_t_s_ = time_s_;
  }

  if (summary_.hit_occurred) {
    const double t_since = std::max(0.0, time_s_ - impact_t_s_);
    const double pulse_dur = std::clamp(0.14 * (50.0 / std::max(15.0, cfg_.impact_speed_kmh)), 0.045, 0.24);
    const double pulse_u = std::min(1.0, t_since / pulse_dur);

    // Pole bending capacity from underlying thin-walled metal tube solver
    const auto mat = tubeAlloyProps(tube_solver_.config().alloy);
    const double mp_knm = MetalTubeShell3DSolver::analyticalPlasticMomentKnm(mat.yield_mpa, summary_.pole_outer_d_mm, summary_.pole_wall_t_mm);
    const double tp_knm = MetalTubeShell3DSolver::analyticalPlasticTorqueKnm(mat.yield_mpa, summary_.pole_outer_d_mm, summary_.pole_wall_t_mm);
    const double f_hinge_kn = (mp_knm / std::max(0.35, h_bump)) * 1.35;
    const double f_resist_kn = std::min(f_hinge_kn * 1.45, foundation_break_kn_);

    // Dynamic impact demand force scaled by vehicle kinetic energy and rigidity
    const double f_demand_kn = std::min(f_resist_kn * 1.85, (veh_mass_kg_ * v0_ms / std::max(0.04, pulse_dur * 3.8)) * 1e-3);
    const double f_actual_kn = std::min(f_resist_kn, f_demand_kn);
    const double bolt_util = f_demand_kn / std::max(1.0, foundation_break_kn_);
    summary_.base_bolt_utilization = std::max(summary_.base_bolt_utilization, bolt_util);

    if (bolt_util >= 1.0 && !summary_.base_sheared_off) {
      summary_.base_sheared_off = true;
      pole_omega_ = std::clamp(v0_ms * 0.42, 1.2, 8.5);
    }

    // Decelerate vehicle realistically during impact pulse
    if (t_since <= pulse_dur * 1.4) {
      const double a_ms2 = (f_actual_kn * 1e3) / std::max(500.0, veh_mass_kg_);
      const double ax_g = a_ms2 / 9.81;
      const double ay_g = ax_g * std::min(0.45, offset_m * 0.9);
      summary_.peak_decel_g = std::max(summary_.peak_decel_g, ax_g);
      summary_.en1317_asi = std::max(summary_.en1317_asi, analyticalEn1317Asi(ax_g, ay_g, 0.0));
      veh_v_ms_ = std::max(0.0, veh_v_ms_ - a_ms2 * dt * (summary_.base_sheared_off ? 0.35 : 0.88));
      summary_.delta_v_kmh = std::max(0.0, (v0_ms - veh_v_ms_) * 3.6);
    }

    // Eccentricity + cantilever arm inertia generate real torsional twist ("izvorot"!)
    const double torque_knm = f_actual_kn * (offset_m + 0.16 * cant_arm_len_m_);
    const double twist_ratio = std::clamp(torque_knm / std::max(0.25, tp_knm), 0.10, 1.50);

    // Energy-driven tube load intensity (thin 60mm sign post folds effortlessly; 168mm lamp/ampel absorbs huge kJ)
    const double e_fold_kj = std::max(1.2, mp_knm * 1.45 + 0.08 * cant_arm_mass_kg_ * v0_ms * v0_ms * 1e-3);
    const double load_norm = std::clamp(std::sqrt(ke_veh_kj / e_fold_kj) * 0.46, 0.25, 1.55);

    MetalTubeConfig tc = tube_solver_.config();
    tc.mode = (summary_.base_sheared_off && cfg_.foundation == PoleFoundationKind::CorrodedRustedBase)
                  ? TubeLoadingMode::CompleteDuctileTearSnap
                  : (twist_ratio > 0.55 ? TubeLoadingMode::CombinedBendTwistAxial : TubeLoadingMode::TransverseDentImpact);
    tc.load_intensity_01 = load_norm;
    tc.twist_ratio = twist_ratio;
    tube_solver_.setConfig(tc);
    const auto ts = tube_solver_.step(1.40 * std::min(1.0, pulse_u * 1.15));

    // Rigid base fly-off when EN 12767 breakaway sleeve or anchor bolts shear cleanly
    if (summary_.base_sheared_off) {
      pole_base_shift_x_ = std::min(4.5, pole_base_shift_x_ + std::max(2.5, veh_v_ms_ * 0.55) * dt);
      pole_base_shift_y_ = std::max(0.0, 0.35 * std::sin(std::min(kPiR, t_since * 2.8)));
      pole_tilt_rad_ = std::min(1.52, pole_tilt_rad_ + pole_omega_ * dt);
    } else {
      pole_tilt_rad_ = std::min(1.42, ts.max_kink_angle_deg * kPiR / 180.0);
    }
    pole_twist_rad_ = ts.max_twist_angle_deg * kPiR / 180.0;

    summary_.bumper_dent_mm = std::max(summary_.bumper_dent_mm, std::max(ts.max_dent_depth_mm, ts.max_ovalization_pct * 0.01 * summary_.pole_outer_d_mm));
    summary_.base_kink_deg = std::max(summary_.base_kink_deg, pole_tilt_rad_ * 180.0 / kPiR);
    summary_.mid_kink_deg = std::max(summary_.mid_kink_deg, ts.max_kink_angle_deg * (cfg_.prop == DriveSimPropKind::StreetLamp7m ? 1.18 : 0.92));
    summary_.torsional_twist_deg = std::max(summary_.torsional_twist_deg, ts.max_twist_angle_deg);
    summary_.pole_energy_absorbed_kj = std::max(summary_.pole_energy_absorbed_kj, ts.energy_absorbed_kj + (summary_.base_sheared_off ? 4.2 : 0.0));
    summary_.pole_snapped = ts.fractured_split || summary_.base_sheared_off;

    // Detach sign plates, shatter shelter glass, snap boom arm & spawn electrical sparks!
    int detached_cnt = 0, glass_cnt = 0, sparks = 0;
    const double detach_thresh = (cfg_.prop == DriveSimPropKind::BusTramShelterGlass) ? 0.18 : 0.38;
    for (std::size_t idx = 0; idx < pieces_.size(); ++idx) {
      auto& p = pieces_[idx];
      if (!p.detached && (pulse_u > detach_thresh || summary_.pole_snapped) && (load_norm > 0.45 || p.is_glass_shard)) {
        p.detached = true;
        const double h_fac = 0.6 + 0.3 * static_cast<double>(idx % 5);
        p.vx = std::clamp(veh_v_ms_ * (0.45 + 0.25 * h_fac), 2.5, 22.0);
        p.vy = (p.is_glass_shard ? 2.4 : 3.2) + 0.8 * static_cast<double>(idx % 4);
        p.vz = (static_cast<double>(static_cast<int>(idx % 5) - 2) * 1.6) + offset_m * 6.5;
        p.wx = 4.2 + static_cast<double>(idx % 3) * 2.5;
        p.wy = 5.8 * (offset_m + 0.35);
        p.wz = -3.8;
      }
      if (p.detached) {
        p.vy -= 9.81 * dt;
        p.x += p.vx * dt;
        p.y += p.vy * dt;
        p.z += p.vz * dt;
        p.rx += p.wx * dt;
        p.ry += p.wy * dt;
        p.rz += p.wz * dt;
        const double floor_y = std::max(0.04, 0.5 * std::min(p.sx, p.sy));
        if (p.y < floor_y) {
          p.y = floor_y;
          p.vy = -p.vy * (p.is_glass_shard ? 0.18 : 0.34);
          p.vx *= 0.72;
          p.vz *= 0.72;
          p.wx *= 0.6; p.wy *= 0.6; p.wz *= 0.6;
        }
        ++detached_cnt;
        if (p.is_glass_shard) ++glass_cnt;
      } else {
        // Attached piece rides the bending & twisting pole top!
        const auto& rings = tube_solver_.rings();
        if (!rings.empty()) {
          const double sf = std::clamp(p.y / std::max(0.5, summary_.pole_height_m), 0.0, 1.0);
          const std::size_t ri = std::min(rings.size() - 1, static_cast<std::size_t>(sf * static_cast<double>(rings.size() - 1)));
          p.x = rings[ri].cx + pole_base_shift_x_;
          p.ry = rings[ri].twist_rad;
          p.rz = -pole_tilt_rad_;
        }
      }
    }

    if ((cfg_.prop == DriveSimPropKind::TrafficLightCantilever ||
         cfg_.prop == DriveSimPropKind::StreetLamp7m ||
         cfg_.prop == DriveSimPropKind::PedestrianLightPole) &&
        t_since < 0.85 && summary_.pole_snapped) {
      sparks = 14;
    }

    summary_.detached_attachments = detached_cnt;
    summary_.shattered_glass_shards = glass_cnt;
    summary_.active_sparks = sparks;
    summary_.status = summary_.base_sheared_off
                          ? (sparks > 0 ? "BASE_SHEARED_ARC_SPARKS" : "BASE_SHEARED_FLYOFF")
                          : (summary_.pole_snapped ? "POLE_TORN_FOLDED"
                                                   : (summary_.base_kink_deg > 18.0 ? "BRAZIER_KINK_TWISTED" : "DENTED_YIELDED"));
  }

  summary_.sim_time_s = time_s_;
  summary_.vehicle_x_m = veh_x_m_;
  summary_.vehicle_speed_kmh = veh_v_ms_ * 3.6;
  return summary_;
}

TubeShellMeshData DriveSimRoadsideImpact3DSolver::buildDeformedPoleMesh(int n_axial, int n_circ) const {
  auto mesh = tube_solver_.buildDeformedShellMesh(n_axial, n_circ);
  if (std::abs(pole_base_shift_x_) > 1e-5 || std::abs(pole_base_shift_y_) > 1e-5) {
    for (std::size_t i = 0; i + 2 < mesh.positions.size(); i += 3) {
      mesh.positions[i] += static_cast<float>(pole_base_shift_x_);
      mesh.positions[i + 1] += static_cast<float>(pole_base_shift_y_);
    }
  }
  return mesh;
}

std::string DriveSimRoadsideImpact3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"t\":" << summary_.sim_time_s
    << ",\"prop\":\"" << summary_.prop_name << "\""
    << ",\"en12767\":\"" << summary_.en12767_class << "\""
    << ",\"veh_x\":" << summary_.vehicle_x_m
    << ",\"veh_kmh\":" << summary_.vehicle_speed_kmh
    << ",\"delta_v_kmh\":" << summary_.delta_v_kmh
    << ",\"peak_g\":" << summary_.peak_decel_g
    << ",\"asi\":" << summary_.en1317_asi
    << ",\"d_mm\":" << summary_.pole_outer_d_mm
    << ",\"t_mm\":" << summary_.pole_wall_t_mm
    << ",\"h_m\":" << summary_.pole_height_m
    << ",\"dent_mm\":" << summary_.bumper_dent_mm
    << ",\"base_kink_deg\":" << summary_.base_kink_deg
    << ",\"mid_kink_deg\":" << summary_.mid_kink_deg
    << ",\"twist_deg\":" << summary_.torsional_twist_deg
    << ",\"energy_kj\":" << summary_.pole_energy_absorbed_kj
    << ",\"bolt_util\":" << summary_.base_bolt_utilization
    << ",\"detached\":" << summary_.detached_attachments
    << ",\"glass_shards\":" << summary_.shattered_glass_shards
    << ",\"sparks\":" << summary_.active_sparks
    << ",\"base_sheared\":" << (summary_.base_sheared_off ? "true" : "false")
    << ",\"snapped\":" << (summary_.pole_snapped ? "true" : "false")
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
