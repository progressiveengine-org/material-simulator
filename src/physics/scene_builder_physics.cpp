// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/scene_builder_physics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "materials/material_catalog.h"

namespace ms {

namespace {

std::uint32_t defaultColorForMaterial(std::string_view mat_id, std::string_view kind) noexcept {
  if (kind == "armor_plate" || mat_id.find("steel") != std::string_view::npos) return 0x64748bu;
  if (kind == "ceramic" || mat_id.find("sic") != std::string_view::npos) return 0x38bdf8u;
  if (kind == "glass" || mat_id.find("glass") != std::string_view::npos) return 0x7dd3fcu;
  if (mat_id.find("pine") != std::string_view::npos || mat_id.find("oak") != std::string_view::npos || kind == "timber") {
    return 0xc28b52u;
  }
  if (kind == "brick" || mat_id.find("brick") != std::string_view::npos) return 0xb4533cu;
  return 0x9ca3afu;  // Concrete / stone default
}

double materialDensity(std::string_view mat_id) noexcept {
  if (const auto* m = findSeedMaterial(mat_id)) return std::max(100.0, m->density_kg_m3);
  if (mat_id.find("steel") != std::string_view::npos) return 7850.0;
  if (mat_id.find("pine") != std::string_view::npos) return 510.0;
  if (mat_id.find("brick") != std::string_view::npos) return 1850.0;
  return 2400.0;
}

double materialCompressiveMpa(std::string_view mat_id) noexcept {
  if (const auto* m = findSeedMaterial(mat_id)) {
    const double s = std::max(m->compressive_strength_pa, m->yield_strength_pa);
    if (s > 1e5) return s * 1e-6;
  }
  if (mat_id.find("steel") != std::string_view::npos) return 355.0;
  if (mat_id.find("pine") != std::string_view::npos) return 21.0;
  if (mat_id.find("brick") != std::string_view::npos) return 15.0;
  return 30.0;
}

}  // namespace

SceneBuilderPhysics::SceneBuilderPhysics() {
  loadTemplate("two_story_frame");
}

void SceneBuilderPhysics::loadTemplate(std::string_view preset_name) {
#if MS_HAS_PROGRESSIVE_ENGINE
  builder_.clear();
  builder_.snap().grid = snap_grid_m_;
  builder_.snap().corners = false;
#else
  states_.clear();
  history_.clear();
  cursor_ = 0;
  next_id_ = 1;
#endif

  if (preset_name == "brick_arch") {
    // Twin masonry piers + lintel beam + upper parapet wall
    addElement("brick", "clay_brick_common", -1.6, 0.75, 0.0, 0.8, 1.5, 0.8, 0.0, false);
    addElement("brick", "clay_brick_common", +1.6, 0.75, 0.0, 0.8, 1.5, 0.8, 0.0, false);
    addElement("brick", "clay_brick_common", -1.6, 2.25, 0.0, 0.8, 1.5, 0.8, 0.0, false);
    addElement("brick", "clay_brick_common", +1.6, 2.25, 0.0, 0.8, 1.5, 0.8, 0.0, false);
    addElement("beam", "concrete_c30_37", 0.0, 3.25, 0.0, 4.4, 0.5, 0.8, 0.0, false);
    addElement("brick", "clay_brick_common", -0.8, 4.0, 0.0, 1.5, 1.0, 0.7, 0.0, false);
    addElement("brick", "clay_brick_common", +0.8, 4.0, 0.0, 1.5, 1.0, 0.7, 0.0, false);
  } else if (preset_name == "armor_test_rig") {
    // Sloped composite test rig: base frame + SiC ceramic strike plate + RHA backing + spall liner
    addElement("slab", "steel_4340_drivetrain", 0.0, 0.15, 0.0, 3.0, 0.3, 2.2, 0.0, false);
    addElement("armor_plate", "steel_4340_drivetrain", 0.0, 1.35, -0.35, 2.2, 2.1, 0.25, 0.0, false);
    addElement("ceramic", "sic_ceramic_armor", 0.0, 1.35, 0.0, 2.1, 2.0, 0.18, 0.0, false);
    addElement("glass", "soda_lime_glass", 0.0, 1.35, 0.35, 2.0, 1.9, 0.12, 0.0, false);
  } else if (preset_name == "bridge_pier") {
    // Three driven concrete piles + two pier caps + two-span steel-concrete deck
    addElement("pile", "concrete_c30_37", -3.0, 1.2, 0.0, 0.6, 2.4, 1.6, 0.0, false);
    addElement("pile", "concrete_c30_37", 0.0, 1.2, 0.0, 0.7, 2.4, 1.6, 0.0, false);
    addElement("pile", "concrete_c30_37", +3.0, 1.2, 0.0, 0.6, 2.4, 1.6, 0.0, false);
    addElement("slab", "concrete_c30_37", -1.5, 2.65, 0.0, 3.4, 0.45, 2.2, 0.0, false);
    addElement("slab", "concrete_c30_37", +1.5, 2.65, 0.0, 3.4, 0.45, 2.2, 0.0, false);
  } else {
    // Default "two_story_frame": 4 ground columns, floor slab, 4 upper columns, roof slab
    for (double sx : {-1.8, 1.8}) {
      for (double sz : {-1.4, 1.4}) {
        addElement("column", "concrete_c30_37", sx, 1.25, sz, 0.45, 2.5, 0.45, 0.0, false);
      }
    }
    addElement("slab", "concrete_c30_37", 0.0, 2.7, 0.0, 4.4, 0.35, 3.6, 0.0, false);
    for (double sx : {-1.8, 1.8}) {
      for (double sz : {-1.4, 1.4}) {
        addElement("column", "scots_pine_c24", sx, 4.0, sz, 0.38, 2.25, 0.38, 0.0, false);
      }
    }
    addElement("slab", "scots_pine_c24", 0.0, 5.3, 0.0, 4.6, 0.32, 3.8, 0.0, false);
  }

  resetSimulationState();
}

std::string SceneBuilderPhysics::addElement(
    const std::string& kind,
    const std::string& material_id,
    double x,
    double y,
    double z,
    double sx,
    double sy,
    double sz,
    double yaw_deg,
    bool apply_snap) {
#if MS_HAS_PROGRESSIVE_ENGINE
  fs::worldedit::SceneElement el;
  el.kind = kind;
  el.materialId = material_id;
  el.x = x;
  el.y = std::max(0.5 * sy, y);
  el.z = z;
  el.sx = std::max(0.05, sx);
  el.sy = std::max(0.05, sy);
  el.sz = std::max(0.05, sz);
  el.yawDeg = yaw_deg;
  el.colorHex = defaultColorForMaterial(material_id, kind);
  const std::string id = builder_.addElement(std::move(el), apply_snap);
  syncStatesFromBlueprint();
  return id;
#else
  BuilderElementState st;
  st.id = std::to_string(next_id_++);
  st.kind = kind;
  st.name = kind + "_" + st.id;
  st.material_id = material_id;
  st.x = apply_snap && snap_grid_m_ > 0.0 ? std::round(x / snap_grid_m_) * snap_grid_m_ : x;
  st.z = apply_snap && snap_grid_m_ > 0.0 ? std::round(z / snap_grid_m_) * snap_grid_m_ : z;
  st.y = std::max(0.5 * sy, y);
  st.sx = std::max(0.05, sx);
  st.sy = std::max(0.05, sy);
  st.sz = std::max(0.05, sz);
  st.yaw_deg = yaw_deg;
  st.color_hex = defaultColorForMaterial(material_id, kind);
  st.sim_x = st.x;
  st.sim_y = st.y;
  st.sim_z = st.z;
  states_.push_back(st);
  pushFallbackSnapshot();
  evaluateStaticLoadPaths();
  return st.id;
#endif
}

bool SceneBuilderPhysics::removeElement(const std::string& id) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const bool ok = builder_.removeElements({id});
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  const auto old = states_.size();
  states_.erase(
      std::remove_if(states_.begin(), states_.end(), [&](const auto& s) { return s.id == id; }),
      states_.end());
  if (states_.size() == old) return false;
  pushFallbackSnapshot();
  evaluateStaticLoadPaths();
  return true;
#endif
}

bool SceneBuilderPhysics::offsetElement(const std::string& id, double dx, double dy, double dz) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const auto ids = builder_.selectWithGroup(id);
  const bool ok = builder_.offsetElements(ids.empty() ? std::vector<std::string>{id} : ids, dx, dy, dz);
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  for (auto& s : states_) {
    if (s.id == id) {
      s.x += dx;
      s.y = std::max(0.5 * s.sy, s.y + dy);
      s.z += dz;
      s.sim_x = s.x;
      s.sim_y = s.y;
      s.sim_z = s.z;
      pushFallbackSnapshot();
      evaluateStaticLoadPaths();
      return true;
    }
  }
  return false;
#endif
}

bool SceneBuilderPhysics::rotateElement(const std::string& id, double delta_yaw_deg) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const auto ids = builder_.selectWithGroup(id);
  const bool ok = builder_.turnElements(ids.empty() ? std::vector<std::string>{id} : ids, delta_yaw_deg);
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  for (auto& s : states_) {
    if (s.id == id) {
      s.yaw_deg += delta_yaw_deg;
      pushFallbackSnapshot();
      evaluateStaticLoadPaths();
      return true;
    }
  }
  return false;
#endif
}

bool SceneBuilderPhysics::scaleElement(const std::string& id, double factor) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const auto ids = builder_.selectWithGroup(id);
  const bool ok = builder_.scaleElements(ids.empty() ? std::vector<std::string>{id} : ids, factor);
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  if (!(factor > 0.1)) return false;
  for (auto& s : states_) {
    if (s.id == id) {
      s.sx *= factor;
      s.sy *= factor;
      s.sz *= factor;
      pushFallbackSnapshot();
      evaluateStaticLoadPaths();
      return true;
    }
  }
  return false;
#endif
}

bool SceneBuilderPhysics::assignGroup(const std::vector<std::string>& ids, const std::string& group_name) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const bool ok = builder_.nameGroup(ids, group_name);
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  bool any = false;
  for (const auto& id : ids) {
    for (auto& s : states_) {
      if (s.id == id) {
        s.group_name = group_name;
        any = true;
      }
    }
  }
  if (any) pushFallbackSnapshot();
  return any;
#endif
}

bool SceneBuilderPhysics::undo() {
#if MS_HAS_PROGRESSIVE_ENGINE
  const bool ok = builder_.undo();
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  if (cursor_ <= 1) return false;
  --cursor_;
  states_ = history_[cursor_ - 1];
  evaluateStaticLoadPaths();
  return true;
#endif
}

bool SceneBuilderPhysics::redo() {
#if MS_HAS_PROGRESSIVE_ENGINE
  const bool ok = builder_.redo();
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  if (cursor_ >= history_.size()) return false;
  states_ = history_[cursor_];
  ++cursor_;
  evaluateStaticLoadPaths();
  return true;
#endif
}

void SceneBuilderPhysics::setSnapGrid(double grid_m) {
  snap_grid_m_ = std::clamp(grid_m, 0.0, 2.0);
#if MS_HAS_PROGRESSIVE_ENGINE
  builder_.snap().grid = snap_grid_m_;
#endif
  summary_.snap_grid_m = snap_grid_m_;
}

void SceneBuilderPhysics::setLoads(double top_load_kpa, double seismic_accel_m_s2) {
  top_load_kpa_ = std::clamp(top_load_kpa, 0.0, 500.0);
  seismic_g_ = std::clamp(seismic_accel_m_s2, 0.0, 20.0);
  evaluateStaticLoadPaths();
}

void SceneBuilderPhysics::resetSimulationState() {
  syncStatesFromBlueprint();
}

std::string SceneBuilderPhysics::exportPatchJson() const {
#if MS_HAS_PROGRESSIVE_ENGINE
  return builder_.exportPatchJson(true, "MaterialSimulator");
#else
  std::string out = "{\"format\":1,\"game\":\"MaterialSimulator\",\"ops\":[";
  for (std::size_t i = 0; i < states_.size(); ++i) {
    const auto& s = states_[i];
    char buf[384];
    std::snprintf(
        buf, sizeof(buf),
        "%s{\"op\":\"add\",\"id\":\"%s\",\"k\":\"element\",\"v\":{\"kind\":\"%s\",\"material\":\"%s\",\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"sx\":%.3f,\"sy\":%.3f,\"sz\":%.3f,\"yaw\":%.1f}}",
        (i > 0) ? "," : "", s.id.c_str(), s.kind.c_str(), s.material_id.c_str(),
        s.x, s.y, s.z, s.sx, s.sy, s.sz, s.yaw_deg);
    out += buf;
  }
  out += "]}";
  return out;
#endif
}

bool SceneBuilderPhysics::importPatchJson(std::string_view json_text, std::string* err) {
#if MS_HAS_PROGRESSIVE_ENGINE
  const bool ok = builder_.importPatchJson(json_text, err);
  if (ok) syncStatesFromBlueprint();
  return ok;
#else
  (void)json_text;
  if (err) *err = "Full patch import requires Progressive Engine pe_worldedit";
  return false;
#endif
}

void SceneBuilderPhysics::syncStatesFromBlueprint() {
#if MS_HAS_PROGRESSIVE_ENGINE
  states_.clear();
  states_.reserve(builder_.elements().size());
  for (const auto& e : builder_.elements()) {
    BuilderElementState s;
    s.id = e.id;
    s.kind = e.kind;
    s.name = e.name;
    s.material_id = e.materialId;
    s.x = e.x;
    s.y = e.y;
    s.z = e.z;
    s.sx = e.sx;
    s.sy = e.sy;
    s.sz = e.sz;
    s.yaw_deg = e.yawDeg;
    s.group_name = e.groupName;
    s.color_hex = e.colorHex;
    s.sim_x = e.x;
    s.sim_y = e.y;
    s.sim_z = e.z;
    states_.push_back(std::move(s));
  }
#else
  for (auto& s : states_) {
    s.sim_x = s.x;
    s.sim_y = s.y;
    s.sim_z = s.z;
    s.vx = s.vy = s.vz = 0.0;
    s.tilt_rad = 0.0;
    s.failed = false;
  }
#endif
  evaluateStaticLoadPaths();
}

void SceneBuilderPhysics::evaluateStaticLoadPaths() {
  const std::size_t n = states_.size();
  // Sort indices from top down so gravity loads accumulate cleanly onto supporting lower elements
  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) order[i] = i;
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return states_[a].sim_y > states_[b].sim_y;
  });

  std::vector<double> carriedForceN(n, 0.0);
  double totalMass = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    auto& s = states_[i];
    const double vol = s.sx * s.sy * s.sz;
    s.mass_kg = vol * materialDensity(s.material_id);
    totalMass += s.mass_kg;
    s.grounded = (s.sim_y - 0.5 * s.sy <= 0.12);
    const double roofArea = s.sx * s.sz;
    // Apply distributed live surcharge on horizontal slabs/beams/upper elements
    const double liveN = (s.kind == "slab" || s.kind == "beam") ? (top_load_kpa_ * 1000.0 * roofArea) : 0.0;
    carriedForceN[i] = s.mass_kg * 9.81 + liveN;
  }

  // Propagate downward bearing load from upper elements onto overlapping supporting elements below
  for (std::size_t idx : order) {
    const auto& up = states_[idx];
    if (up.grounded || up.failed) continue;
    const double upBot = up.sim_y - 0.5 * up.sy;
    std::vector<std::size_t> supports;
    for (std::size_t j = 0; j < n; ++j) {
      if (j == idx || states_[j].failed) continue;
      const auto& lo = states_[j];
      const double loTop = lo.sim_y + 0.5 * lo.sy;
      if (std::abs(upBot - loTop) > 0.35) continue;
      const bool ovX = std::abs(up.sim_x - lo.sim_x) <= 0.5 * (up.sx + lo.sx) + 0.15;
      const bool ovZ = std::abs(up.sim_z - lo.sim_z) <= 0.5 * (up.sz + lo.sz) + 0.15;
      if (ovX && ovZ) supports.push_back(j);
    }
    if (!supports.empty()) {
      const double share = carriedForceN[idx] / static_cast<double>(supports.size());
      for (std::size_t sIdx : supports) carriedForceN[sIdx] += share;
    } else {
      // Unsupported cantilever / severed support -> fails under gravity!
      states_[idx].failed = true;
    }
  }

  // Compute axial + seismic bending stress and Safety Factor
  BuilderStructuralSummary sum{};
  sum.element_count = static_cast<int>(n);
  sum.total_mass_kg = totalMass;
  sum.min_safety_factor = 100.0;
  sum.snap_grid_m = snap_grid_m_;
#if MS_HAS_PROGRESSIVE_ENGINE
  sum.can_undo = builder_.canUndo();
  sum.can_redo = builder_.canRedo();
#else
  sum.can_undo = (cursor_ > 1);
  sum.can_redo = (cursor_ < history_.size());
#endif

  for (std::size_t i = 0; i < n; ++i) {
    auto& s = states_[i];
    if (s.grounded) ++sum.grounded_count;
    const double area = std::max(0.01, s.sx * s.sz);
    const double secMod = std::max(0.002, (s.sz * s.sx * s.sx) / 6.0);
    s.axial_stress_mpa = (carriedForceN[i] / area) * 1e-6;
    // Lateral seismic base moment M = (F_carried * (a_seis / g)) * (h / 2)
    const double latForceN = carriedForceN[i] * (seismic_g_ / 9.81);
    const double momentNm = latForceN * (0.5 * s.sy + 0.35 * s.sim_y);
    s.bending_stress_mpa = (momentNm / secMod) * 1e-6;
    const double totalStressMpa = s.axial_stress_mpa + s.bending_stress_mpa;
    const double strengthMpa = materialCompressiveMpa(s.material_id);
    s.safety_factor = std::clamp(strengthMpa / std::max(0.01, totalStressMpa), 0.0, 99.0);
    if (s.safety_factor < 1.0) s.failed = true;

    sum.peak_stress_mpa = std::max(sum.peak_stress_mpa, totalStressMpa);
    sum.min_safety_factor = std::min(sum.min_safety_factor, s.safety_factor);
    if (s.failed) ++sum.failed_count;
  }
  sum.collapse_pct = (n > 0) ? (100.0 * static_cast<double>(sum.failed_count) / static_cast<double>(n)) : 0.0;
  summary_ = sum;
}

BuilderStructuralSummary SceneBuilderPhysics::stepPhysics(double dt_s) {
  const double dt = std::clamp(dt_s, 0.001, 0.04);
  evaluateStaticLoadPaths();

  for (auto& s : states_) {
    if (!s.failed) continue;
    s.vy -= 9.81 * dt;
    s.vx += seismic_g_ * 0.25 * dt;
    s.sim_x += s.vx * dt;
    s.sim_y += s.vy * dt;
    s.sim_z += s.vz * dt;
    const double floorY = 0.5 * std::min({s.sx, s.sy, s.sz});
    if (s.sim_y < floorY) {
      s.sim_y = floorY;
      s.vy = -s.vy * 0.15;
      s.vx *= 0.72;
      s.vz *= 0.72;
    } else {
      s.tilt_rad = std::clamp(s.tilt_rad + 1.6 * dt, 0.0, 1.45);
    }
  }
  return summary_;
}

#if !MS_HAS_PROGRESSIVE_ENGINE
void SceneBuilderPhysics::pushFallbackSnapshot() {
  history_.resize(cursor_);
  history_.push_back(states_);
  cursor_ = history_.size();
}
#endif

}  // namespace ms
