// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/architecture_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ms {

ArchPreset3D parseArchPreset3D(std::string_view preset_id) noexcept {
  if (preset_id == "timber_cabin" || preset_id == "cabin") {
    return ArchPreset3D::TimberCabinC24;
  }
  if (preset_id == "bridge_piles" || preset_id == "bridge") {
    return ArchPreset3D::BridgeOnPiles;
  }
  return ArchPreset3D::MultiStoryFrame;
}

Architecture3DSolver::Architecture3DSolver(const ArchSandbox3DConfig& cfg) : cfg_(cfg) {
  reset();
}

void Architecture3DSolver::configure(const ArchSandbox3DConfig& cfg) {
  cfg_ = cfg;
  cfg_.roof_or_deck_load_kpa = std::clamp(cfg_.roof_or_deck_load_kpa, 0.0, 250.0);
  cfg_.seismic_accel_m_s2 = std::clamp(cfg_.seismic_accel_m_s2, 0.0, 18.0);
  cfg_.soil_bearing_kpa = std::clamp(cfg_.soil_bearing_kpa, 40.0, 1200.0);
  reset();
}

void Architecture3DSolver::reset() {
  elems_.clear();
  initial_y_.clear();
  switch (cfg_.preset) {
    case ArchPreset3D::MultiStoryFrame:
      buildMultiStoryFrame();
      break;
    case ArchPreset3D::TimberCabinC24:
      buildTimberCabin();
      break;
    case ArchPreset3D::BridgeOnPiles:
      buildBridgeOnPiles();
      break;
  }
  initial_y_.reserve(elems_.size());
  for (const auto& e : elems_) initial_y_.push_back(e.y);
  computeStaticLoadPathsAndFailure(0.016);
}

void Architecture3DSolver::buildMultiStoryFrame() {
  // 3-story RC & masonry frame (2x2 bays, 6.0 m x 6.0 m footprint) supported by 9 driven piles
  const double xs[3] = {-2.8, 0.0, 2.8};
  const double zs[3] = {-2.8, 0.0, 2.8};
  const double pile_h = 1.6;
  const double col_h = 2.6;
  const double slab_t = 0.24;

  int pile_ids[3][3]{};
  for (int iz = 0; iz < 3; ++iz) {
    for (int ix = 0; ix < 3; ++ix) {
      ArchElement3D p{};
      p.id = static_cast<int>(elems_.size());
      p.story = -1;
      p.kind = ArchElementKind::FoundationPile;
      p.x = xs[ix];
      p.y = -0.5 * pile_h;
      p.z = zs[iz];
      p.sx = 0.42;
      p.sy = pile_h;
      p.sz = 0.42;
      p.mass_kg = p.sx * p.sy * p.sz * 2400.0;
      // Effective driven pile axial bearing stress (end-bearing + shaft skin friction)
      p.strength_pa = cfg_.soil_bearing_kpa * 1.0e3 * 22.0;
      p.youngs_pa = 33.0e9;
      p.grounded = true;
      pile_ids[iz][ix] = p.id;
      elems_.push_back(p);
    }
  }

  int prev_support[3][3]{};
  for (int iz = 0; iz < 3; ++iz)
    for (int ix = 0; ix < 3; ++ix)
      prev_support[iz][ix] = pile_ids[iz][ix];

  constexpr int kStories = 3;
  for (int st = 0; st < kStories; ++st) {
    const double base_y = static_cast<double>(st) * (col_h + slab_t);
    int col_ids[3][3]{};

    // 9 structural columns for this story
    for (int iz = 0; iz < 3; ++iz) {
      for (int ix = 0; ix < 3; ++ix) {
        ArchElement3D c{};
        c.id = static_cast<int>(elems_.size());
        c.story = st;
        c.kind = ArchElementKind::ColumnOrPier;
        c.x = xs[ix];
        c.y = base_y + 0.5 * col_h;
        c.z = zs[iz];
        c.sx = 0.34;
        c.sy = col_h;
        c.sz = 0.34;
        c.mass_kg = c.sx * c.sy * c.sz * 2400.0;
        // Reinforced concrete / masonry column design capacity (~18 MPa reduced by slenderness)
        c.strength_pa = 14.0e6;
        c.youngs_pa = 30.0e9;
        c.support_ids.push_back(prev_support[iz][ix]);
        col_ids[iz][ix] = c.id;
        elems_.push_back(c);
      }
    }

    // 4 RC floor slabs spanning the 2x2 column bays
    int slab_ids[2][2]{};
    for (int bz = 0; bz < 2; ++bz) {
      for (int bx = 0; bx < 2; ++bx) {
        ArchElement3D s{};
        s.id = static_cast<int>(elems_.size());
        s.story = st;
        s.kind = ArchElementKind::FloorOrBridgeSlab;
        s.x = 0.5 * (xs[bx] + xs[bx + 1]);
        s.y = base_y + col_h + 0.5 * slab_t;
        s.z = 0.5 * (zs[bz] + zs[bz + 1]);
        s.sx = 2.75;
        s.sy = slab_t;
        s.sz = 2.75;
        s.mass_kg = s.sx * s.sy * s.sz * 2450.0;
        s.strength_pa = 28.0e6;
        s.youngs_pa = 33.0e9;
        s.support_ids = {
            col_ids[bz][bx], col_ids[bz][bx + 1],
            col_ids[bz + 1][bx], col_ids[bz + 1][bx + 1],
        };
        slab_ids[bz][bx] = s.id;
        elems_.push_back(s);
      }
    }

    // Next story columns sit atop the slabs/columns directly below
    for (int iz = 0; iz < 3; ++iz) {
      for (int ix = 0; ix < 3; ++ix) {
        prev_support[iz][ix] = col_ids[iz][ix];
      }
    }
    (void)slab_ids;
  }
}

void Architecture3DSolver::buildTimberCabin() {
  // Traditional Scots Pine C24 log cabin (4.8 m x 4.4 m) with 4 corner pier piles,
  // 4 course layers of horizontal timber walls, and pitched rafters carrying roof snow load.
  const double hx = 2.2;
  const double hz = 2.0;
  const double pile_h = 0.9;
  const double cx[4] = {-hx, hx, hx, -hx};
  const double cz[4] = {-hz, -hz, hz, hz};

  int corner_sup[4]{};
  for (int i = 0; i < 4; ++i) {
    ArchElement3D p{};
    p.id = static_cast<int>(elems_.size());
    p.story = -1;
    p.kind = ArchElementKind::FoundationPile;
    p.x = cx[i];
    p.y = -0.5 * pile_h;
    p.z = cz[i];
    p.sx = 0.36;
    p.sy = pile_h;
    p.sz = 0.36;
    p.mass_kg = p.sx * p.sy * p.sz * 2300.0;
    p.strength_pa = cfg_.soil_bearing_kpa * 1.0e3 * 16.0;
    p.youngs_pa = 30.0e9;
    p.grounded = true;
    corner_sup[i] = p.id;
    elems_.push_back(p);
  }

  // 4 stacked courses of C24 timber log walls (4 walls per course)
  const double log_h = 0.48;
  int prev_wall[4] = {corner_sup[0], corner_sup[1], corner_sup[2], corner_sup[3]};
  for (int c = 0; c < 4; ++c) {
    const double y = (static_cast<double>(c) + 0.5) * log_h;
    int cur_wall[4]{};
    // Front (-Z), Back (+Z), Left (-X), Right (+X)
    const double wx[4] = {0.0, 0.0, -hx, hx};
    const double wz[4] = {-hz, hz, 0.0, 0.0};
    const double wsx[4] = {2.0 * hx + 0.25, 2.0 * hx + 0.25, 0.24, 0.24};
    const double wsz[4] = {0.24, 0.24, 2.0 * hz + 0.25, 2.0 * hz + 0.25};
    for (int w = 0; w < 4; ++w) {
      ArchElement3D lg{};
      lg.id = static_cast<int>(elems_.size());
      lg.story = c;
      lg.kind = ArchElementKind::TimberLogWall;
      lg.x = wx[w];
      lg.y = y;
      lg.z = wz[w];
      lg.sx = wsx[w];
      lg.sy = log_h * 0.94;
      lg.sz = wsz[w];
      lg.mass_kg = lg.sx * lg.sy * lg.sz * 420.0;
      lg.strength_pa = 4.5e6;  // C24 compression perpendicular/shear across timber log notches
      lg.youngs_pa = 11.0e9;
      if (c == 0) {
        lg.support_ids = {corner_sup[w], corner_sup[(w + 1) % 4]};
      } else {
        lg.support_ids = {prev_wall[w]};
      }
      cur_wall[w] = lg.id;
      elems_.push_back(lg);
    }
    for (int w = 0; w < 4; ++w) prev_wall[w] = cur_wall[w];
  }

  // 4 pitched C24 timber roof panels / rafters resting on top wall course
  const double roof_base_y = 4.0 * log_h + 0.55;
  for (int side = 0; side < 2; ++side) {
    const double sgn = (side == 0) ? -1.0 : 1.0;
    for (int bay = 0; bay < 2; ++bay) {
      ArchElement3D rf{};
      rf.id = static_cast<int>(elems_.size());
      rf.story = 4;
      rf.kind = ArchElementKind::RoofRafter;
      rf.x = sgn * 1.15;
      rf.y = roof_base_y;
      rf.z = (bay == 0) ? -1.05 : 1.05;
      rf.sx = 2.65;
      rf.sy = 0.20;
      rf.sz = 2.05;
      rf.rz = -sgn * 0.42;  // 24 deg gable pitch
      rf.mass_kg = rf.sx * rf.sy * rf.sz * 460.0;
      rf.strength_pa = 14.0e6;
      rf.youngs_pa = 11.0e9;
      rf.support_ids = {prev_wall[side == 0 ? 2 : 3], prev_wall[bay == 0 ? 0 : 1]};
      elems_.push_back(rf);
    }
  }
}

void Architecture3DSolver::buildBridgeOnPiles() {
  // 2-span highway concrete bridge (16 m total span) on 3 concrete piers + 6 river foundation piles
  const double pier_x[3] = {-6.0, 0.0, 6.0};
  const double pier_z[2] = {-1.4, 1.4};
  const double pile_h = 2.2;
  const double pier_h = 3.2;

  int pier_ids[3]{};
  for (int i = 0; i < 3; ++i) {
    int p_pair[2]{};
    for (int iz = 0; iz < 2; ++iz) {
      ArchElement3D p{};
      p.id = static_cast<int>(elems_.size());
      p.story = -1;
      p.kind = ArchElementKind::FoundationPile;
      p.x = pier_x[i];
      p.y = -0.5 * pile_h;
      p.z = pier_z[iz];
      p.sx = 0.65;
      p.sy = pile_h;
      p.sz = 0.65;
      p.mass_kg = p.sx * p.sy * p.sz * 2400.0;
      p.strength_pa = cfg_.soil_bearing_kpa * 1.0e3 * 24.0;
      p.youngs_pa = 33.0e9;
      p.grounded = true;
      p_pair[iz] = p.id;
      elems_.push_back(p);
    }

    ArchElement3D pr{};
    pr.id = static_cast<int>(elems_.size());
    pr.story = 0;
    pr.kind = ArchElementKind::ColumnOrPier;
    pr.x = pier_x[i];
    pr.y = 0.5 * pier_h;
    pr.z = 0.0;
    pr.sx = 0.80;
    pr.sy = pier_h;
    pr.sz = 3.6;
    pr.mass_kg = pr.sx * pr.sy * pr.sz * 2450.0;
    pr.strength_pa = 18.0e6;
    pr.youngs_pa = 33.0e9;
    pr.support_ids = {p_pair[0], p_pair[1]};
    pier_ids[i] = pr.id;
    elems_.push_back(pr);
  }

  // 4 concrete bridge deck girder segments across the 2 spans
  const double seg_x[4] = {-4.5, -1.5, 1.5, 4.5};
  for (int s = 0; s < 4; ++s) {
    ArchElement3D dk{};
    dk.id = static_cast<int>(elems_.size());
    dk.story = 1;
    dk.kind = ArchElementKind::FloorOrBridgeSlab;
    dk.x = seg_x[s];
    dk.y = pier_h + 0.30;
    dk.z = 0.0;
    dk.sx = 2.95;
    dk.sy = 0.56;
    dk.sz = 4.2;
    dk.mass_kg = dk.sx * dk.sy * dk.sz * 2500.0;
    dk.strength_pa = 30.0e6;
    dk.youngs_pa = 34.0e9;
    if (s < 2) {
      dk.support_ids = {pier_ids[0], pier_ids[1]};
    } else {
      dk.support_ids = {pier_ids[1], pier_ids[2]};
    }
    elems_.push_back(dk);
  }
}

bool Architecture3DSolver::removeElement(int element_id) {
  if (element_id < 0 || static_cast<std::size_t>(element_id) >= elems_.size()) return false;
  auto& e = elems_[static_cast<std::size_t>(element_id)];
  if (e.failed) return false;
  e.failed = true;
  e.detached = true;
  e.grounded = false;
  e.damage = 1.0;
  e.safety_factor = 0.0;
  return true;
}

void Architecture3DSolver::computeStaticLoadPathsAndFailure(double dt_s) {
  const std::size_t n = elems_.size();
  if (n == 0) return;

  // 1. Top-down tributary gravity + live floor/roof/traffic surcharge load distribution
  std::vector<double> vertical_force_n(n, 0.0);
  const double g = PhysicalInvariants::kDefaultGravityMS2;
  const double live_pa = std::max(0.0, cfg_.roof_or_deck_load_kpa) * 1.0e3;

  int max_story = -1;
  for (std::size_t i = 0; i < n; ++i) {
    const auto& e = elems_[i];
    max_story = std::max(max_story, e.story);
    if (e.failed) continue;
    double f = e.mass_kg * g;
    if (e.kind == ArchElementKind::FloorOrBridgeSlab || e.kind == ArchElementKind::RoofRafter) {
      f += live_pa * (e.sx * e.sz);
    }
    // Dynamic impact load amplification when upper floor is falling onto lower supports
    if (e.detached && e.vy < -0.5) {
      f *= 2.2;
    }
    vertical_force_n[i] = f;
  }

  for (int st = max_story; st >= 0; --st) {
    for (std::size_t i = 0; i < n; ++i) {
      const auto& e = elems_[i];
      if (e.story != st || e.failed) continue;
      std::vector<int> intact_sups;
      for (int sid : e.support_ids) {
        if (sid >= 0 && static_cast<std::size_t>(sid) < n && !elems_[static_cast<std::size_t>(sid)].failed) {
          intact_sups.push_back(sid);
        }
      }
      if (intact_sups.empty()) continue;
      // Redistribution penalty when partial supports are missing (eccentric bending amplification!)
      const double lost_ratio = 1.0 - (static_cast<double>(intact_sups.size()) /
                                       static_cast<double>(std::max<std::size_t>(1, e.support_ids.size())));
      const double eccentric_mult = 1.0 + 1.45 * lost_ratio;
      const double share = (vertical_force_n[i] * eccentric_mult) / static_cast<double>(intact_sups.size());
      for (int sid : intact_sups) {
        vertical_force_n[static_cast<std::size_t>(sid)] += share;
      }
    }
  }

  // 2. Evaluate compressive stress, Euler buckling, seismic lateral moment, and progressive failure
  const double lat_a = std::abs(cfg_.seismic_accel_m_s2);
  for (std::size_t i = 0; i < n; ++i) {
    auto& e = elems_[i];
    if (e.failed) {
      e.safety_factor = 0.0;
      continue;
    }
    const double area = std::max(0.02, e.sx * e.sz);
    const double sigma_axial = vertical_force_n[i] / area;
    // Lateral seismic overturning shear amplification for vertical load-bearing members
    const double seismic_mult = (e.kind == ArchElementKind::ColumnOrPier || e.kind == ArchElementKind::TimberLogWall)
        ? (1.0 + 0.35 * (lat_a / g) * (e.sy / std::max(0.25, std::min(e.sx, e.sz))))
        : (1.0 + 0.12 * (lat_a / g));
    e.axial_stress_pa = sigma_axial * seismic_mult;

    // Euler critical buckling stress for slender columns
    double cap_pa = e.strength_pa;
    if (e.kind == ArchElementKind::ColumnOrPier) {
      const double b_min = std::min(e.sx, e.sz);
      const double i_min = (std::max(e.sx, e.sz) * b_min * b_min * b_min) / 12.0;
      const double p_euler = (std::numbers::pi * std::numbers::pi * e.youngs_pa * i_min) / (e.sy * e.sy);
      cap_pa = std::min(cap_pa, p_euler / area);
    }

    e.safety_factor = (e.axial_stress_pa > 1.0) ? (cap_pa / e.axial_stress_pa) : 100.0;
    if (e.safety_factor < 1.0) {
      const double rate = std::max(0.8, (1.0 / std::max(0.05, e.safety_factor) - 1.0) * 2.5);
      e.damage = std::min(1.0, e.damage + rate * std::max(0.02, dt_s * 6.0));
      if (e.damage >= 1.0) {
        e.failed = true;
        e.detached = true;
        e.grounded = false;
      }
    }
  }

  // 3. Support-connectivity propagation: slabs/columns losing >= 50% of supports detach & tilt!
  for (int st = 0; st <= max_story; ++st) {
    for (std::size_t i = 0; i < n; ++i) {
      auto& e = elems_[i];
      if (e.story != st || e.grounded || e.detached) continue;
      if (e.support_ids.empty()) continue;
      int alive = 0;
      double sup_cx = 0.0;
      double sup_cz = 0.0;
      for (int sid : e.support_ids) {
        const auto& s = elems_[static_cast<std::size_t>(sid)];
        if (!s.failed && !s.detached) {
          ++alive;
          sup_cx += s.x;
          sup_cz += s.z;
        }
      }
      const bool unstable = (alive == 0) ||
          (e.kind == ArchElementKind::FloorOrBridgeSlab && alive * 2 <= static_cast<int>(e.support_ids.size())) ||
          (e.kind == ArchElementKind::RoofRafter && alive < static_cast<int>(e.support_ids.size()));
      if (unstable) {
        e.detached = true;
        if (alive > 0) {
          // Asymmetric hinge tilt away from surviving supports (real pancake/bridge-hinge kinematics!)
          const double dx = e.x - (sup_cx / static_cast<double>(alive));
          const double dz = e.z - (sup_cz / static_cast<double>(alive));
          e.wrz = std::clamp(-dx * 0.45, -1.6, 1.6);
          e.wrx = std::clamp(dz * 0.45, -1.6, 1.6);
        } else {
          e.wrz = 0.25 * ((i % 2 == 0) ? 1.0 : -1.0);
        }
      }
    }
  }
}

ArchSandbox3DSummary Architecture3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 1e-4, 0.05);
  computeStaticLoadPathsAndFailure(dt);

  const int sub = (cfg_.mode == SimulationMode::HighPrecision) ? 16 : 6;
  const double sdt = dt / static_cast<double>(sub);
  const double g = PhysicalInvariants::kDefaultGravityMS2;
  const double lat_a = cfg_.seismic_accel_m_s2;

  for (int it = 0; it < sub; ++it) {
    for (auto& e : elems_) {
      if (!e.detached || e.grounded) continue;
      // Foundation piles remain underground when failed (sinking/sheared stub)
      if (e.kind == ArchElementKind::FoundationPile) {
        e.y = std::max(e.y - 0.8 * sdt, -e.sy);
        continue;
      }
      e.vy -= g * sdt;
      e.vx += lat_a * 0.25 * sdt;
      e.x += e.vx * sdt;
      e.y += e.vy * sdt;
      e.z += e.vz * sdt;
      e.rx = std::clamp(e.rx + e.wrx * sdt, -1.35, 1.35);
      e.rz = std::clamp(e.rz + e.wrz * sdt, -1.35, 1.35);

      const double floor_y = 0.5 * e.sy;
      if (e.y < floor_y) {
        e.y = floor_y;
        if (e.vy < -1.0) {
          // Debris ground impact shatters remaining ductility & dissipates energy
          e.damage = 1.0;
          e.failed = true;
          e.vy = -0.12 * e.vy;
        } else {
          e.vy = 0.0;
        }
        e.vx *= 0.78;
        e.vz *= 0.78;
        e.wrx *= 0.70;
        e.wrz *= 0.70;
      }
    }
  }

  ArchSandbox3DSummary out{};
  out.total_elements = elems_.size();
  double settle_sum = 0.0;
  for (std::size_t i = 0; i < elems_.size(); ++i) {
    const auto& e = elems_[i];
    if (e.failed) ++out.failed_elements;
    if (e.detached) ++out.detached_elements;
    if (!e.failed) {
      out.min_safety_factor = std::min(out.min_safety_factor, e.safety_factor);
      out.max_stress_mpa = std::max(out.max_stress_mpa, e.axial_stress_pa * 1e-6);
    }
    settle_sum += std::max(0.0, initial_y_[i] - e.y);
  }
  out.mean_settlement_m = elems_.empty() ? 0.0 : (settle_sum / static_cast<double>(elems_.size()));
  out.progressive_collapse_active = (out.detached_elements >= 3) || (out.failed_elements >= 2);
  return out;
}

std::size_t Architecture3DSolver::packElementsForRender(
    float* out_buf,
    std::size_t max_elems) const noexcept {
  if (out_buf == nullptr || max_elems == 0) return 0;
  const std::size_t count = std::min(max_elems, elems_.size());
  for (std::size_t i = 0; i < count; ++i) {
    const auto& e = elems_[i];
    const std::size_t o = i * 8;
    out_buf[o + 0] = static_cast<float>(e.x);
    out_buf[o + 1] = static_cast<float>(e.y);
    out_buf[o + 2] = static_cast<float>(e.z);
    out_buf[o + 3] = static_cast<float>(e.sx);
    out_buf[o + 4] = static_cast<float>(e.sy);
    out_buf[o + 5] = static_cast<float>(e.sz);
    out_buf[o + 6] = static_cast<float>(e.safety_factor);
    out_buf[o + 7] = static_cast<float>((e.failed ? 1 : 0) | (e.detached ? 2 : 0) | (static_cast<int>(e.kind) << 2));
  }
  return count;
}

}  // namespace ms
