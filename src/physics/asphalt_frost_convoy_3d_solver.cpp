// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/asphalt_frost_convoy_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace ms {

HeavyConvoyType parseHeavyConvoyType(std::string_view name) noexcept {
  if (name == "semi" || name == "40t") return HeavyConvoyType::SemiTruck40t;
  if (name == "mining" || name == "240t") return HeavyConvoyType::MiningHauler240t;
  if (name == "tank" || name == "68t") return HeavyConvoyType::TrackedTank68t;
  return HeavyConvoyType::HeavyLowLoader120t;
}

double AsphaltFrostConvoy3DSolver::analyticalWlfAsphaltModulusMpa(double temp_c, double freq_hz) noexcept {
  const double tc = std::clamp(temp_c, -35.0, 75.0);
  const double f = std::max(0.1, freq_hz);
  const double log10_aT = -17.44 * (tc - 20.0) / std::max(10.0, 51.6 + (tc - 20.0));
  const double f_red = f * std::pow(10.0, std::clamp(log10_aT, -6.0, 6.0));
  return std::clamp(1150.0 + 1850.0 * std::log10(1.0 + f_red * 10.0), 360.0, 14800.0);
}

AsphaltFrostConvoy3DSolver::AsphaltFrostConvoy3DSolver(const AsphaltFrostConfig& cfg) {
  configure(cfg);
}

void AsphaltFrostConvoy3DSolver::configure(const AsphaltFrostConfig& cfg) {
  cfg_ = cfg;
  cfg_.pavement_temp_c = std::clamp(cfg_.pavement_temp_c, -30.0, 65.0);
  cfg_.water_table_01 = std::clamp(cfg_.water_table_01, 0.0, 1.0);
  cfg_.freeze_thaw_cycles = std::clamp(cfg_.freeze_thaw_cycles, 0, 120);
  cfg_.speed_kmh = std::clamp(cfg_.speed_kmh, 5.0, 110.0);
  reset();
}

void AsphaltFrostConvoy3DSolver::updateLiveTraffic(double pavement_temp_c, bool emergency_braking, double speed_kmh) {
  cfg_.pavement_temp_c = std::clamp(pavement_temp_c, -30.0, 65.0);
  cfg_.emergency_braking = emergency_braking;
  cfg_.speed_kmh = std::clamp(speed_kmh, 5.0, 110.0);
}

void AsphaltFrostConvoy3DSolver::reset() {
  time_s_ = 0.0;
  summary_ = {};
  summary_.vehicle_x_m = -4.6;
  chips_.clear();
  initTiles();
}

void AsphaltFrostConvoy3DSolver::initTiles() {
  tiles_.clear();
  // 16 x 6 road slab grid spanning x in [-4.5, +4.5], z in [-1.5, +1.5]
  constexpr int kNx = 16;
  constexpr int kNz = 6;
  const double base_heave = (cfg_.pavement_temp_c < 0.0)
      ? (cfg_.water_table_01 * (14.0 + 0.85 * cfg_.freeze_thaw_cycles))
      : (cfg_.water_table_01 * 0.25 * cfg_.freeze_thaw_cycles);
  for (int ix = 0; ix < kNx; ++ix) {
    for (int iz = 0; iz < kNz; ++iz) {
      AsphaltTile3D t{};
      t.ix = ix;
      t.iz = iz;
      t.x = -4.5 + (static_cast<double>(ix) + 0.5) * (9.0 / kNx);
      t.z = -1.5 + (static_cast<double>(iz) + 0.5) * (3.0 / kNz);
      t.frost_heave_mm = base_heave * (0.6 + 0.4 * std::sin(t.x * 1.1 + t.z * 1.7));
      t.temp_c = cfg_.pavement_temp_c;
      t.alligator_damage_01 = std::min(0.42, cfg_.freeze_thaw_cycles * 0.0045 * cfg_.water_table_01);
      tiles_.push_back(t);
    }
  }
}

AsphaltFrostSummary AsphaltFrostConvoy3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.06);
  time_s_ += dt;

  double total_mass_t = 120.0;
  int axles = 6;
  switch (cfg_.convoy) {
    case HeavyConvoyType::SemiTruck40t:       total_mass_t = 40.0;  axles = 5; break;
    case HeavyConvoyType::HeavyLowLoader120t: total_mass_t = 120.0; axles = 8; break;
    case HeavyConvoyType::MiningHauler240t:   total_mass_t = 240.0; axles = 2; break;
    case HeavyConvoyType::TrackedTank68t:     total_mass_t = 68.0;  axles = 6; break;
  }
  const double axle_kn = (total_mass_t * 9.80665) / static_cast<double>(axles);
  const double v_m_s = cfg_.speed_kmh / 3.6;
  const double freq_hz = std::max(0.5, v_m_s / 0.35);

  // Thaw weakening reduces subgrade & asphalt support when freeze-thaw cycles > 0 and T > 0 C
  const double thaw_factor = (cfg_.pavement_temp_c > 0.0 && cfg_.freeze_thaw_cycles > 0)
      ? std::max(0.42, 1.0 - 0.45 * cfg_.water_table_01 * std::min(1.0, cfg_.freeze_thaw_cycles / 30.0))
      : 1.0;
  const double e_dyn = analyticalWlfAsphaltModulusMpa(cfg_.pavement_temp_c, freq_hz) * thaw_factor;

  // Advance heavy vehicle cyclically across road stretch
  const double vis_speed = std::clamp(v_m_s * 0.16, 0.8, 3.8) * (cfg_.emergency_braking ? 0.55 : 1.0);
  summary_.vehicle_x_m += vis_speed * dt;
  if (summary_.vehicle_x_m > 5.0) summary_.vehicle_x_m = -5.0;

  // Wheel tracks at z = -0.85 and z = +0.85
  const double thermal_visco = std::exp(std::max(0.0, cfg_.pavement_temp_c - 18.0) * 0.055);
  const double brake_shear = cfg_.emergency_braking ? 2.35 : 1.0;

  double max_rut = 0.0;
  double max_heave = 0.0;
  double sum_dmg = 0.0;
  int potholes = 0;
  int newly_spalled = 0;

  for (auto& t : tiles_) {
    t.temp_c = cfg_.pavement_temp_c;
    const double dx = std::abs(t.x - summary_.vehicle_x_m);
    const double dz_track = std::min(std::abs(t.z - 0.85), std::abs(t.z + 0.85));
    if (dx < 1.35 && dz_track < 0.52) {
      // Viscoplastic rutting + Miner fatigue cracking under heavy wheel pass
      const double load_ratio = axle_kn / 100.0;
      const double d_rut = (18.0 * load_ratio * thermal_visco * brake_shear / std::max(350.0, e_dyn)) * dt * 260.0;
      t.rut_depth_mm = std::min(140.0, t.rut_depth_mm + d_rut);
      const double d_dmg = (0.32 * load_ratio * load_ratio * brake_shear / std::max(0.4, thaw_factor)) * dt;
      t.alligator_damage_01 = std::min(1.0, t.alligator_damage_01 + d_dmg);

      if (!t.pothole_spalled && (t.alligator_damage_01 >= 0.88 || t.rut_depth_mm >= 48.0)) {
        t.pothole_spalled = true;
        ++newly_spalled;
        // Eject loose gravel / asphalt spall chips behind tires
        for (int c = 0; c < 4 && chips_.size() < 72u; ++c) {
          AsphaltSpallChip3D ch{};
          ch.x = t.x;
          ch.y = 0.06;
          ch.z = t.z;
          ch.vx = -2.2 - 0.6 * c;
          ch.vy = 1.6 + 0.45 * c;
          ch.vz = (c % 2 == 0 ? 0.7 : -0.7);
          ch.active = true;
          chips_.push_back(ch);
        }
      }
    }
    max_rut = std::max(max_rut, t.rut_depth_mm);
    max_heave = std::max(max_heave, t.frost_heave_mm);
    sum_dmg += t.alligator_damage_01;
    if (t.pothole_spalled) ++potholes;
  }

  int active_chips = 0;
  for (auto& ch : chips_) {
    if (!ch.active) continue;
    ch.vy -= 9.81 * dt;
    ch.x += ch.vx * dt;
    ch.y += ch.vy * dt;
    ch.z += ch.vz * dt;
    if (ch.y < 0.02) {
      ch.y = 0.02;
      ch.vy = -ch.vy * 0.25;
      ch.vx *= 0.7;
      if (std::abs(ch.vx) < 0.08) ch.active = false;
    }
    if (ch.active) ++active_chips;
  }

  summary_.sim_time_s = time_s_;
  summary_.dynamic_modulus_mpa = e_dyn;
  summary_.max_rut_mm = max_rut;
  summary_.frost_heave_mm = max_heave;
  summary_.alligator_crack_pct = (100.0 * sum_dmg) / std::max(1.0, static_cast<double>(tiles_.size()));
  summary_.pothole_tiles = potholes;
  summary_.flying_chips = active_chips;
  summary_.axle_load_kn = axle_kn;
  summary_.fracture_impulse = (newly_spalled > 0) ? std::min(1.0, 0.25 + 0.12 * newly_spalled) : 0.0;
  if (potholes >= 4) {
    summary_.status = "SEVERE ALLIGATOR CRACKING & POTHOLE SPALLING";
  } else if (max_rut > 20.0) {
    summary_.status = "DEEP VISCOPLASTIC WHEEL-TRACK RUTTING";
  } else if (cfg_.pavement_temp_c < 0.0 && max_heave > 15.0) {
    summary_.status = "FROST HEAVE UPLIFT ACTIVE";
  } else {
    summary_.status = "HEAVY AXLE PAVEMENT FATIGUE LOADING";
  }
  return summary_;
}

std::string AsphaltFrostConvoy3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"convoy\":%d,\"temp_c\":%.1f,\"e_dyn_mpa\":%.0f,\"max_rut_mm\":%.1f,"
      "\"frost_heave_mm\":%.1f,\"alligator_pct\":%.1f,\"potholes\":%d,\"chips\":%d,"
      "\"axle_kn\":%.1f,\"vehicle_x\":%.2f,\"modal_freq_hz\":%.1f,\"fracture_impulse\":%.3f,\"status\":\"%s\"}",
      static_cast<int>(cfg_.convoy),
      cfg_.pavement_temp_c,
      summary_.dynamic_modulus_mpa,
      summary_.max_rut_mm,
      summary_.frost_heave_mm,
      summary_.alligator_crack_pct,
      summary_.pothole_tiles,
      summary_.flying_chips,
      summary_.axle_load_kn,
      summary_.vehicle_x_m,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
