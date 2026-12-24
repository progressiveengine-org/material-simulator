// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/drivesim_map_editor_bridge.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

namespace {
const char* layerForKind(MapEntityKind k) noexcept {
  switch (k) {
    case MapEntityKind::RoadSegment:   return "roads";
    case MapEntityKind::BridgeSpan:    return "bridges";
    case MapEntityKind::BuildingBlock: return "buildings";
    case MapEntityKind::TerrainTile:   return "terrain";
    case MapEntityKind::TreeProp:      return "trees";
    case MapEntityKind::TrafficObject: return "objects";
  }
  return "objects";
}
}  // namespace

DriveSimMapEditorBridge::DriveSimMapEditorBridge() {
  loadDefaultWorld();
}

void DriveSimMapEditorBridge::loadDefaultWorld() {
  base_entities_.clear();
  undo_stack_.clear();
  redo_stack_.clear();
  next_id_ = 100;
  sim_time_s_ = 0.0;
  destruction_active_ = false;

  int id = 1;
  // Terrain tiles (west bank, river bed, east bank)
  for (int ix = -3; ix <= 3; ++ix) {
    MapEntity3D t{};
    t.id = id++;
    t.kind = MapEntityKind::TerrainTile;
    t.layer = "terrain";
    t.material = (ix == 0) ? "River Water / Silt" : "Compacted Subgrade Soil";
    t.x = ix * 1.4; t.y = (ix == 0) ? -0.35 : -0.10; t.z = 0.0;
    t.sx = 1.38; t.sy = 0.16; t.sz = 4.4;
    base_entities_.push_back(t);
  }
  // Highway road segments leading into central bridge
  for (int ix = -3; ix <= 3; ++ix) {
    MapEntity3D r{};
    r.id = id++;
    r.kind = (ix == 0) ? MapEntityKind::BridgeSpan : MapEntityKind::RoadSegment;
    r.layer = (ix == 0) ? "bridges" : "roads";
    r.material = (ix == 0) ? "S355 Bridge Steel" : "DriveSim Asphalt WLF";
    r.x = ix * 1.4; r.y = (ix == 0) ? 0.14 : 0.04; r.z = 0.0;
    r.sx = 1.36; r.sy = (ix == 0) ? 0.22 : 0.10; r.sz = 1.25;
    base_entities_.push_back(r);
  }
  // Roadside buildings (brick & concrete)
  for (int b = 0; b < 4; ++b) {
    MapEntity3D bld{};
    bld.id = id++;
    bld.kind = MapEntityKind::BuildingBlock;
    bld.layer = "buildings";
    bld.material = (b % 2 == 0) ? "Reinforced Concrete C40" : "Clay Brick Masonry";
    bld.x = (b < 2 ? -2.8 : 2.8) + (b % 2) * 1.1;
    bld.y = 0.65;
    bld.z = (b % 2 == 0) ? -1.55 : 1.55;
    bld.sx = 0.95; bld.sy = 1.30; bld.sz = 0.95;
    base_entities_.push_back(bld);
  }
  // Trees & street signs
  for (int k = 0; k < 4; ++k) {
    MapEntity3D prop{};
    prop.id = id++;
    prop.kind = (k % 2 == 0) ? MapEntityKind::TreeProp : MapEntityKind::TrafficObject;
    prop.layer = layerForKind(prop.kind);
    prop.material = (k % 2 == 0) ? "Pine Timber" : "Galvanized Steel Sign";
    prop.x = -3.2 + k * 2.1;
    prop.y = 0.38;
    prop.z = (k % 2 == 0) ? 1.45 : -1.20;
    prop.sx = 0.26; prop.sy = 0.72; prop.sz = 0.26;
    base_entities_.push_back(prop);
  }
  rebuildFromOps();
}

void DriveSimMapEditorBridge::rebuildFromOps() {
  entities_ = base_entities_;
  destruction_active_ = false;
  for (const auto& op : undo_stack_) {
    if (op.op == "add") {
      MapEntity3D e{};
      e.id = op.entity_id;
      e.kind = op.kind;
      e.layer = layerForKind(op.kind);
      e.material = op.material.empty() ? "Reinforced Concrete C40" : op.material;
      e.x = op.x; e.y = op.y; e.z = op.z;
      if (op.kind == MapEntityKind::BuildingBlock) { e.sx = 0.95; e.sy = 1.25; e.sz = 0.95; }
      else if (op.kind == MapEntityKind::BridgeSpan) { e.sx = 1.5; e.sy = 0.24; e.sz = 1.25; }
      else if (op.kind == MapEntityKind::RoadSegment) { e.sx = 1.4; e.sy = 0.10; e.sz = 1.25; }
      else { e.sx = 0.35; e.sy = 0.65; e.sz = 0.35; }
      entities_.push_back(e);
    } else if (op.op == "delete") {
      for (auto& e : entities_) {
        if (e.id == op.entity_id) e.hidden = true;
      }
    } else if (op.op == "set_material") {
      for (auto& e : entities_) {
        if (e.id == op.entity_id) e.material = op.material;
      }
    } else if (op.op == "detonate") {
      destruction_active_ = true;
      const double rad = std::max(0.6, op.y);
      for (auto& e : entities_) {
        if (e.hidden) continue;
        const double d = std::hypot(e.x - op.x, e.z - op.z);
        if (d < rad) {
          const double dmg = std::clamp(1.15 - d / rad, 0.2, 1.0);
          e.damage_01 = std::min(1.0, e.damage_01 + dmg);
          e.integrity_01 = std::max(0.0, 1.0 - e.damage_01);
          if (e.damage_01 >= 0.65) e.destroyed = true;
        }
      }
    }
  }
  refreshSummary();
}

int DriveSimMapEditorBridge::addEntity(MapEntityKind kind, double x, double z, std::string_view material) {
  FsPatchOp op{};
  op.op = "add";
  op.entity_id = next_id_++;
  op.kind = kind;
  op.material = std::string(material);
  op.x = std::clamp(x, -5.0, 5.0);
  op.y = (kind == MapEntityKind::BuildingBlock) ? 0.65 : (kind == MapEntityKind::BridgeSpan ? 0.18 : 0.08);
  op.z = std::clamp(z, -3.0, 3.0);
  undo_stack_.push_back(op);
  redo_stack_.clear();
  rebuildFromOps();
  return op.entity_id;
}

bool DriveSimMapEditorBridge::deleteEntity(int id) {
  FsPatchOp op{};
  op.op = "delete";
  op.entity_id = id;
  undo_stack_.push_back(op);
  redo_stack_.clear();
  rebuildFromOps();
  return true;
}

bool DriveSimMapEditorBridge::setEntityMaterial(int id, std::string_view material) {
  FsPatchOp op{};
  op.op = "set_material";
  op.entity_id = id;
  op.material = std::string(material);
  undo_stack_.push_back(op);
  redo_stack_.clear();
  rebuildFromOps();
  return true;
}

bool DriveSimMapEditorBridge::undo() {
  if (undo_stack_.empty()) return false;
  redo_stack_.push_back(undo_stack_.back());
  undo_stack_.pop_back();
  rebuildFromOps();
  return true;
}

bool DriveSimMapEditorBridge::redo() {
  if (redo_stack_.empty()) return false;
  undo_stack_.push_back(redo_stack_.back());
  redo_stack_.pop_back();
  rebuildFromOps();
  return true;
}

void DriveSimMapEditorBridge::triggerMapDestruction(double blast_x, double blast_z, double blast_radius_m) {
  FsPatchOp op{};
  op.op = "detonate";
  op.x = blast_x;
  op.y = std::clamp(blast_radius_m, 0.8, 6.0);
  op.z = blast_z;
  undo_stack_.push_back(op);
  redo_stack_.clear();
  rebuildFromOps();
}

DriveSimMapSummary DriveSimMapEditorBridge::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.06);
  sim_time_s_ += dt;
  for (auto& e : entities_) {
    if (e.hidden || !e.destroyed) continue;
    // Settle collapsed bridge spans & buildings onto terrain
    if (e.y > -0.18) {
      e.y = std::max(-0.18, e.y - 1.45 * dt);
      e.sy = std::max(0.08, e.sy * (1.0 - 0.35 * dt));
    }
  }
  refreshSummary();
  return summary_;
}

void DriveSimMapEditorBridge::refreshSummary() {
  int vis = 0;
  int dest = 0;
  double sum_int = 0.0;
  for (const auto& e : entities_) {
    if (e.hidden) continue;
    ++vis;
    if (e.destroyed) ++dest;
    sum_int += e.integrity_01;
  }
  summary_.total_entities = static_cast<int>(entities_.size());
  summary_.visible_entities = vis;
  summary_.destroyed_entities = dest;
  summary_.patch_ops_applied = static_cast<int>(undo_stack_.size());
  summary_.undo_depth = static_cast<int>(undo_stack_.size());
  summary_.redo_depth = static_cast<int>(redo_stack_.size());
  summary_.mean_integrity_pct = (vis > 0) ? (100.0 * sum_int / static_cast<double>(vis)) : 0.0;
  summary_.destruction_active = destruction_active_;
  summary_.status = destruction_active_
      ? "COUPLED MAP DESTRUCTION ACTIVE (FSPATCH)"
      : "DRIVESIM FSPATCH.JSON EDITOR READY";
}

std::string DriveSimMapEditorBridge::exportFsPatchJson() const {
  std::ostringstream oss;
  oss << "{\"schema\":\"fspatch.v1\",\"source\":\"material-simulator-7.0\",\"target\":\"drivesim-org/driving-simulator.cpp\",\"ops\":[";
  for (std::size_t i = 0; i < undo_stack_.size(); ++i) {
    const auto& op = undo_stack_[i];
    if (i > 0) oss << ",";
    oss << "{\"op\":\"" << op.op << "\",\"id\":" << op.entity_id
        << ",\"kind\":" << static_cast<int>(op.kind)
        << ",\"x\":" << op.x << ",\"y\":" << op.y << ",\"z\":" << op.z
        << ",\"material\":\"" << op.material << "\"}";
  }
  oss << "]}";
  return oss.str();
}

bool DriveSimMapEditorBridge::importFsPatchJson(std::string_view patch_json) {
  if (patch_json.find("\"schema\":\"fspatch.v1\"") == std::string_view::npos) return false;
  // Parse lightweight ops from our deterministic JSON format
  std::size_t pos = 0;
  int imported = 0;
  while ((pos = patch_json.find("{\"op\":\"", pos)) != std::string_view::npos) {
    const std::size_t end = patch_json.find("}", pos);
    if (end == std::string_view::npos) break;
    const std::string sub(patch_json.substr(pos, end - pos + 1));
    if (sub.find("\"op\":\"add\"") != std::string::npos) {
      int kind = 2;
      double x = 0.0, z = 0.0;
      const auto kp = sub.find("\"kind\":");
      const auto xp = sub.find("\"x\":");
      const auto zp = sub.find("\"z\":");
      if (kp != std::string::npos) std::sscanf(sub.c_str() + kp + 7, "%d", &kind);
      if (xp != std::string::npos) std::sscanf(sub.c_str() + xp + 4, "%lf", &x);
      if (zp != std::string::npos) std::sscanf(sub.c_str() + zp + 4, "%lf", &z);
      addEntity(static_cast<MapEntityKind>(std::clamp(kind, 0, 5)), x, z, "Imported Concrete C40");
      ++imported;
    } else if (sub.find("\"op\":\"detonate\"") != std::string::npos) {
      double x = 0.0, y = 2.0, z = 0.0;
      const auto xp = sub.find("\"x\":");
      const auto yp = sub.find("\"y\":");
      const auto zp = sub.find("\"z\":");
      if (xp != std::string::npos) std::sscanf(sub.c_str() + xp + 4, "%lf", &x);
      if (yp != std::string::npos) std::sscanf(sub.c_str() + yp + 4, "%lf", &y);
      if (zp != std::string::npos) std::sscanf(sub.c_str() + zp + 4, "%lf", &z);
      triggerMapDestruction(x, z, y);
      ++imported;
    }
    pos = end + 1;
  }
  return imported > 0 || patch_json.find("\"ops\":[]") != std::string_view::npos;
}

std::string DriveSimMapEditorBridge::statusJson() const {
  char buf[512];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"entities\":%d,\"visible\":%d,\"destroyed\":%d,\"ops\":%d,\"undo\":%d,\"redo\":%d,"
      "\"integrity_pct\":%.1f,\"destruction\":%s,\"status\":\"%s\"}",
      summary_.total_entities,
      summary_.visible_entities,
      summary_.destroyed_entities,
      summary_.patch_ops_applied,
      summary_.undo_depth,
      summary_.redo_depth,
      summary_.mean_integrity_pct,
      summary_.destruction_active ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
