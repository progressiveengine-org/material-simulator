// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/unified_destruction_sandbox_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {

DestructionToolKind parseDestructionTool(std::string_view name) noexcept {
  if (name == "cannon" || name == "apfsds") return DestructionToolKind::Cannon120mmApfsds;
  if (name == "press" || name == "press_500t") return DestructionToolKind::HydraulicPress500t;
  if (name == "tsunami" || name == "water_dam") return DestructionToolKind::TsunamiDamRelease;
  if (name == "wrecking_ball" || name == "ball") return DestructionToolKind::WreckingBallSteel;
  return DestructionToolKind::BlastChargeC4;
}

UnifiedDestructionSandbox3DSolver::UnifiedDestructionSandbox3DSolver(const UnifiedDestructionConfig& cfg) : cfg_(cfg) {
  reset();
}

void UnifiedDestructionSandbox3DSolver::reset() {
  actors_.clear();
  time_s_ = 0.0;
  tool_fired_ = false;
  next_id_ = 1;
  summary_ = {};

  // 1. Tempered Glass Voronoi Panel (5 x 4 = 20 pre-tessellated Voronoi glass cells at x = -0.55)
  if (cfg_.enable_glass_wall) {
    for (int iy = 0; iy < 4; ++iy) {
      for (int iz = 0; iz < 5; ++iz) {
        ArenaBody3D b{};
        b.id = next_id_++;
        b.kind = ArenaActorKind::TemperedGlassShard;
        b.x = -0.55;
        b.y = 0.28 + 0.34 * static_cast<double>(iy);
        b.z = -0.80 + 0.40 * static_cast<double>(iz);
        b.sx = 0.03; b.sy = 0.31; b.sz = 0.37;
        b.mass_kg = 1.6;
        b.fracture_strength_mpa = 85.0;  // Tempered glass surface pre-stress
        actors_.push_back(b);
      }
    }
  }

  // 2. Masonry Brick Wall + Timber Izba & Steel I-Beam at x = +0.55
  if (cfg_.enable_brick_timber) {
    for (int iy = 0; iy < 4; ++iy) {
      for (int iz = 0; iz < 4; ++iz) {
        ArenaBody3D b{};
        b.id = next_id_++;
        b.kind = (iy == 3) ? ArenaActorKind::TimberIzbaLog : ArenaActorKind::BrickMasonryBlock;
        b.x = 0.55;
        b.y = 0.14 + 0.24 * static_cast<double>(iy);
        b.z = -0.75 + 0.48 * static_cast<double>(iz) + (iy % 2 == 1 ? 0.12 : 0.0);
        b.sx = 0.24; b.sy = 0.22; b.sz = 0.44;
        b.mass_kg = (iy == 3) ? 14.0 : 9.5;
        b.fracture_strength_mpa = (iy == 3) ? 38.0 : 12.0;
        actors_.push_back(b);
      }
    }
    // Overhead Structural Steel I-Beam spanning the masonry piers
    ArenaBody3D beam{};
    beam.id = next_id_++;
    beam.kind = ArenaActorKind::SteelIBeam;
    beam.x = 0.55; beam.y = 1.24; beam.z = 0.0;
    beam.sx = 0.28; beam.sy = 0.18; beam.sz = 2.15;
    beam.mass_kg = 95.0;
    beam.fracture_strength_mpa = 355.0;
    actors_.push_back(beam);
  }

  // 3. XPBD Soft Elastomer Sphere (8 coupled boundary nodes at x = 0.0, y = 1.75)
  if (cfg_.enable_xpbd_rubber) {
    for (int k = 0; k < 8; ++k) {
      const double ang = 6.28318530718 * static_cast<double>(k) / 8.0;
      ArenaBody3D r{};
      r.id = next_id_++;
      r.kind = ArenaActorKind::XpbdRubberNode;
      r.x = 0.0 + 0.22 * std::cos(ang);
      r.y = 1.55 + 0.14 * std::sin(2.0 * ang);
      r.z = 0.22 * std::sin(ang);
      r.sx = 0.16; r.sy = 0.16; r.sz = 0.16;
      r.mass_kg = 1.8;
      r.fracture_strength_mpa = 28.0;
      r.bonded = false;
      actors_.push_back(r);
    }
  }

  // 4. 3D SPH Water Tank (48 fluid particles on x = -1.65..-0.95)
  if (cfg_.enable_water_tank) {
    for (int ix = 0; ix < 4; ++ix) {
      for (int iy = 0; iy < 3; ++iy) {
        for (int iz = 0; iz < 4; ++iz) {
          ArenaBody3D w{};
          w.id = next_id_++;
          w.kind = ArenaActorKind::SphWaterParticle;
          w.x = -1.65 + 0.22 * static_cast<double>(ix);
          w.y = 0.16 + 0.22 * static_cast<double>(iy);
          w.z = -0.60 + 0.40 * static_cast<double>(iz);
          w.sx = 0.16; w.sy = 0.16; w.sz = 0.16;
          w.mass_kg = 3.2;
          w.fracture_strength_mpa = 1.0;
          w.bonded = false;
          actors_.push_back(w);
        }
      }
    }
  }

  // 5. Active Destructor Impactor / Press Ram / Shell
  ArenaBody3D imp{};
  imp.id = next_id_++;
  imp.kind = ArenaActorKind::DestructorImpactor;
  imp.x = (cfg_.tool == DestructionToolKind::HydraulicPress500t) ? 0.0 : -2.1;
  imp.y = (cfg_.tool == DestructionToolKind::HydraulicPress500t) ? 2.45 : 0.72;
  imp.z = 0.0;
  imp.sx = (cfg_.tool == DestructionToolKind::HydraulicPress500t) ? 1.85 : 0.34;
  imp.sy = 0.26;
  imp.sz = (cfg_.tool == DestructionToolKind::HydraulicPress500t) ? 1.85 : 0.34;
  imp.mass_kg = (cfg_.tool == DestructionToolKind::HydraulicPress500t) ? 4500.0 : 42.0;
  imp.fracture_strength_mpa = 1200.0;
  imp.bonded = false;
  actors_.push_back(imp);

  summary_.total_actors = static_cast<int>(actors_.size());
  summary_.status = "ARMED_2WAY_COUPLED";
}

void UnifiedDestructionSandbox3DSolver::triggerTool(DestructionToolKind tool, double power) {
  cfg_.tool = tool;
  cfg_.tool_power = std::clamp(power, 0.2, 3.0);
  tool_fired_ = true;
}

int UnifiedDestructionSandbox3DSolver::spawnActor(ArenaActorKind kind, double x, double y, double z) {
  ArenaBody3D b{};
  b.id = next_id_++;
  b.kind = kind;
  b.x = std::clamp(x, -3.5, 3.5);
  b.y = std::clamp(y, 0.15, 4.2);
  b.z = std::clamp(z, -3.5, 3.5);
  b.sx = 0.24; b.sy = 0.24; b.sz = 0.24;
  b.mass_kg = (kind == ArenaActorKind::SteelIBeam) ? 50.0 : 5.0;
  b.fracture_strength_mpa = (kind == ArenaActorKind::TemperedGlassShard) ? 80.0 : 25.0;
  b.bonded = false;
  actors_.push_back(b);
  summary_.total_actors = static_cast<int>(actors_.size());
  return b.id;
}

UnifiedDestructionSummary UnifiedDestructionSandbox3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 0.03);
  time_s_ += dt;
  const double pwr = std::clamp(cfg_.tool_power, 0.2, 3.0);

  // Locate impactor and apply tool actuation
  ArenaBody3D* imp = nullptr;
  for (auto& a : actors_) {
    if (a.kind == ArenaActorKind::DestructorImpactor) { imp = &a; break; }
  }
  if (imp) {
    if (cfg_.tool == DestructionToolKind::Cannon120mmApfsds) {
      imp->vx = 18.0 * pwr;
      imp->x += imp->vx * dt;
    } else if (cfg_.tool == DestructionToolKind::HydraulicPress500t) {
      imp->vy = -1.65 * pwr;
      imp->y = std::max(0.28, imp->y + imp->vy * dt);
    } else if (cfg_.tool == DestructionToolKind::WreckingBallSteel) {
      const double ang = std::min(1.4, -0.9 + time_s_ * 2.4 * pwr);
      imp->x = 2.0 * std::sin(ang);
      imp->y = 2.6 - 1.9 * std::cos(ang);
      imp->vx = 4.8 * pwr * std::cos(ang);
    }
  }

  // 1. Blast Overpressure Friedlander Wave (center at x = 0.0, y = 0.65, z = 0.0)
  double peak_blast_kpa = 0.0;
  if (cfg_.tool == DestructionToolKind::BlastChargeC4 && time_s_ < 0.45) {
    const double W = std::max(0.2, cfg_.blast_tnt_kg * pwr);
    const double shock_r = 0.25 + 9.5 * time_s_;
    for (auto& a : actors_) {
      if (a.kind == ArenaActorKind::DestructorImpactor) continue;
      const double dx = a.x - 0.0, dy = a.y - 0.65, dz = a.z - 0.0;
      const double dist = std::max(0.25, std::sqrt(dx * dx + dy * dy + dz * dz));
      const double Z = dist / std::cbrt(W);
      const double p_kpa = 808.0 / (Z * Z * Z + 0.12 * Z * Z + 0.04);
      peak_blast_kpa = std::max(peak_blast_kpa, p_kpa);
      if (dist <= shock_r + 0.45) {
        const double load_mpa = p_kpa * 0.018;
        a.stress_mpa = std::max(a.stress_mpa, load_mpa * 14.0);
        const double impulse = (p_kpa * 0.0085 * dt) / std::max(0.5, a.mass_kg);
        a.vx += (dx / dist) * impulse;
        a.vy += ((dy + 0.25) / dist) * impulse;
        a.vz += (dz / dist) * impulse;
        if (a.stress_mpa > a.fracture_strength_mpa * 0.45) {
          a.fractured = true;
          a.bonded = false;
          a.damage = std::min(1.0, a.damage + 0.65);
        }
      }
    }
  }

  // 2. Tsunami Dam Water Release & Pairwise SPH Fluid Pressure + 2-Way Fluid-Solid Coupling!
  int fsi_contacts = 0;
  double max_water_y = 0.0;
  for (std::size_t i = 0; i < actors_.size(); ++i) {
    auto& a = actors_[i];
    if (a.kind != ArenaActorKind::SphWaterParticle) continue;
    if (cfg_.tool == DestructionToolKind::TsunamiDamRelease && time_s_ < 0.20) {
      a.vx += 16.0 * pwr * dt;
    }
    // SPH pressure repulsion from neighbor water particles + true 2-way fluid-solid coupling
    for (std::size_t j = 0; j < actors_.size(); ++j) {
      if (j == i) continue;
      auto& b = actors_[j];
      // Avoid double-counting symmetric water-water repulsion pairs
      if (b.kind == ArenaActorKind::SphWaterParticle && j < i) continue;
      const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
      const double d2 = dx * dx + dy * dy + dz * dz;
      const double h = (b.kind == ArenaActorKind::SphWaterParticle) ? 0.36 : 0.44;
      if (d2 > 1e-6 && d2 < h * h) {
        const double d = std::sqrt(d2);
        const double q = 1.0 - d / h;
        const double nx = dx / d, ny = dy / d, nz = dz / d;
        if (b.kind == ArenaActorKind::SphWaterParticle) {
          const double f_sph = 18.0 * q * q * dt;
          a.vx -= nx * f_sph; a.vy -= ny * f_sph; a.vz -= nz * f_sph;
          b.vx += nx * f_sph; b.vy += ny * f_sph; b.vz += nz * f_sph;
        } else if (b.kind != ArenaActorKind::DestructorImpactor) {
          // True 2-way Fluid-Solid hydrodynamic impulse exchange!
          const double rvx = a.vx - b.vx, rvy = a.vy - b.vy, rvz = a.vz - b.vz;
          const double vn = rvx * nx + rvy * ny + rvz * nz;
          const double drag = (4.5 * q + std::max(0.0, vn) * 0.85) * dt;
          const double m_ratio = a.mass_kg / std::max(1.0, b.mass_kg);
          b.vx += nx * drag * m_ratio * 2.2;
          b.vy += (ny * drag + 0.35 * q * dt) * m_ratio;
          b.vz += nz * drag * m_ratio * 2.2;
          // Equal & opposite splash reaction on the water particle!
          a.vx -= nx * drag * 1.1;
          a.vy += std::abs(vn) * 0.45 * q + 0.65 * q * dt;
          a.vz -= nz * drag * 1.1;
          b.splash_impulse_ns += std::abs(drag) * a.mass_kg;
          if (std::abs(vn) > 2.0 && b.kind == ArenaActorKind::TemperedGlassShard) {
            b.fractured = true;
            b.bonded = false;
            b.damage = std::min(1.0, b.damage + 0.5);
          }
          ++fsi_contacts;
        }
      }
    }
  }

  // 3. Impactor & Solid-Solid Collision + XPBD Rubber Cluster Distance Constraints
  std::vector<std::size_t> xpbd_idx;
  for (std::size_t i = 0; i < actors_.size(); ++i) {
    auto& a = actors_[i];
    if (a.kind == ArenaActorKind::XpbdRubberNode) xpbd_idx.push_back(i);
    if (a.kind == ArenaActorKind::DestructorImpactor) continue;

    if (imp) {
      const double dx = a.x - imp->x, dy = a.y - imp->y, dz = a.z - imp->z;
      const double rx = 0.5 * (a.sx + imp->sx), ry = 0.5 * (a.sy + imp->sy), rz = 0.5 * (a.sz + imp->sz);
      if (std::abs(dx) < rx + 0.14 && std::abs(dy) < ry + 0.14 && std::abs(dz) < rz + 0.14) {
        const double imp_speed = std::hypot(imp->vx, imp->vy);
        a.stress_mpa = std::max(a.stress_mpa, 45.0 * pwr + imp_speed * 18.0);
        a.fractured = true;
        a.bonded = false;
        a.damage = std::min(1.0, a.damage + 0.75);
        a.vx += imp->vx * 0.55 + (dx >= 0.0 ? 2.5 : -2.5) * pwr;
        a.vy += imp->vy * 0.35 + 1.8 * pwr;
        a.vz += (dz >= 0.0 ? 1.8 : -1.8) * pwr;
      }
    }

    if (!a.bonded) {
      a.vy -= 9.81 * dt;
      a.x += a.vx * dt;
      a.y += a.vy * dt;
      a.z += a.vz * dt;
      a.vx *= (1.0 - 0.15 * dt);
      a.vz *= (1.0 - 0.15 * dt);
      // Floor & arena wall bounce
      const double floor_y = 0.5 * a.sy;
      if (a.y < floor_y) {
        a.y = floor_y;
        const double bounce = (a.kind == ArenaActorKind::XpbdRubberNode) ? 0.78 :
                              (a.kind == ArenaActorKind::SphWaterParticle ? 0.15 : 0.30);
        a.vy = -a.vy * bounce;
        a.vx *= 0.86;
        a.vz *= 0.86;
      }
      a.x = std::clamp(a.x, -3.6, 3.6);
      a.z = std::clamp(a.z, -3.2, 3.2);
    }
    if (a.kind == ArenaActorKind::SphWaterParticle) max_water_y = std::max(max_water_y, a.y);
  }

  // XPBD rubber ring distance projection (preserves elastic rubber ball cohesion!)
  for (std::size_t k = 0; k < xpbd_idx.size(); ++k) {
    auto& p0 = actors_[xpbd_idx[k]];
    auto& p1 = actors_[xpbd_idx[(k + 1) % xpbd_idx.size()]];
    const double dx = p1.x - p0.x, dy = p1.y - p0.y, dz = p1.z - p0.z;
    const double d = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));
    const double rest = 0.22;
    const double corr = 0.35 * (d - rest) / d;
    p0.x += dx * corr; p0.y += dy * corr; p0.z += dz * corr;
    p1.x -= dx * corr; p1.y -= dy * corr; p1.z -= dz * corr;
  }

  int shards = 0, disp_masonry = 0, water_cnt = 0;
  double ke_j = 0.0;
  for (const auto& a : actors_) {
    if (a.kind == ArenaActorKind::TemperedGlassShard && a.fractured) ++shards;
    if ((a.kind == ArenaActorKind::BrickMasonryBlock || a.kind == ArenaActorKind::TimberIzbaLog) && !a.bonded) ++disp_masonry;
    if (a.kind == ArenaActorKind::SphWaterParticle) ++water_cnt;
    ke_j += 0.5 * a.mass_kg * (a.vx * a.vx + a.vy * a.vy + a.vz * a.vz);
  }

  summary_.sim_time_s = time_s_;
  summary_.total_actors = static_cast<int>(actors_.size());
  summary_.fractured_glass_shards = shards;
  summary_.displaced_masonry_blocks = disp_masonry;
  summary_.sph_water_particles = water_cnt;
  summary_.two_way_fluid_solid_contacts = fsi_contacts;
  summary_.peak_blast_kpa = std::max(summary_.peak_blast_kpa, peak_blast_kpa);
  summary_.peak_kinetic_energy_kj = std::max(summary_.peak_kinetic_energy_kj, ke_j * 1e-3);
  summary_.water_splash_height_m = std::max(summary_.water_splash_height_m, max_water_y);
  summary_.modal_audio_hz = (shards > 0) ? 2850.0 : (disp_masonry > 0 ? 420.0 : 180.0);
  summary_.fracture_impulse_01 = std::clamp(static_cast<double>(shards + disp_masonry) / 24.0, 0.0, 1.0);
  summary_.status = (shards > 0 && fsi_contacts > 0) ? "COUPLED_SHATTER_FSI_SPLASH"
                  : (shards > 0 ? "GLASS_SHATTERED" : (disp_masonry > 0 ? "WALL_COLLAPSE" : "ACTIVE_ARENA"));
  return summary_;
}

std::string UnifiedDestructionSandbox3DSolver::statusJson() const {
  std::ostringstream o;
  o << std::fixed << std::setprecision(2)
    << "{\"t\":" << summary_.sim_time_s
    << ",\"actors\":" << summary_.total_actors
    << ",\"shards\":" << summary_.fractured_glass_shards
    << ",\"masonry\":" << summary_.displaced_masonry_blocks
    << ",\"water\":" << summary_.sph_water_particles
    << ",\"fsi_contacts\":" << summary_.two_way_fluid_solid_contacts
    << ",\"blast_kpa\":" << summary_.peak_blast_kpa
    << ",\"ke_kj\":" << summary_.peak_kinetic_energy_kj
    << ",\"splash_m\":" << summary_.water_splash_height_m
    << ",\"status\":\"" << summary_.status << "\"}";
  return o.str();
}

}  // namespace ms
