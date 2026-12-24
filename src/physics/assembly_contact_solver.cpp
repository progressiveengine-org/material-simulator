// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/assembly_contact_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <map>
#include <numbers>
#include <queue>
#include <sstream>

#include "materials/material_spec.h"

namespace ms {

namespace {

std::uint32_t materialColorHex(const std::string& mat_id, const std::string& kind) {
  if (kind == "glass" || mat_id.find("glass") != std::string::npos) return 0x7dd3fcu;
  if (mat_id.find("sic") != std::string::npos || mat_id.find("ceramic") != std::string::npos) return 0x334155u;
  if (mat_id.find("al_") != std::string::npos || mat_id.find("alum") != std::string::npos) return 0x94a3b8u;
  if (mat_id.find("concrete") != std::string::npos) return 0x8b95a1u;
  if (mat_id.find("brick") != std::string::npos) return 0xb45309u;
  if (mat_id.find("pine") != std::string::npos || mat_id.find("timber") != std::string::npos) return 0xa16207u;
  return 0x52657au;  // Alloy steel
}

double materialDensity(const std::string& mat_id) {
  if (const auto* m = findSeedMaterial(mat_id)) return std::max(100.0, m->density_kg_m3);
  if (mat_id.find("al_") != std::string::npos) return 2700.0;
  if (mat_id.find("glass") != std::string::npos) return 2500.0;
  if (mat_id.find("concrete") != std::string::npos) return 2400.0;
  if (mat_id.find("sic") != std::string::npos) return 3160.0;
  return 7850.0;
}

double materialYoungsPa(const std::string& mat_id) {
  if (const auto* m = findSeedMaterial(mat_id)) return std::max(1.0e8, m->youngs_modulus_pa);
  if (mat_id.find("al_") != std::string::npos) return 68.9e9;
  if (mat_id.find("glass") != std::string::npos) return 70.0e9;
  if (mat_id.find("concrete") != std::string::npos) return 33.0e9;
  if (mat_id.find("sic") != std::string::npos) return 380.0e9;
  return 205.0e9;
}

double materialYieldPa(const std::string& mat_id) {
  if (const auto* m = findSeedMaterial(mat_id)) {
    return std::max(5.0e6, m->yield_strength_pa > 0.0 ? m->yield_strength_pa : m->tensile_strength_pa);
  }
  if (mat_id.find("al_") != std::string::npos) return 276.0e6;
  if (mat_id.find("glass") != std::string::npos) return 65.0e6;
  if (mat_id.find("concrete") != std::string::npos) return 30.0e6;
  return 710.0e6;
}

Mpm3DPhase mapMaterialToMpm3DPhase(const std::string& mat_id, const std::string& kind) {
  if (kind == "glass" || mat_id.find("glass") != std::string::npos) return Mpm3DPhase::TemperedGlass;
  if (mat_id.find("sic") != std::string::npos || mat_id.find("ceramic") != std::string::npos) return Mpm3DPhase::CeramicSiC;
  if (mat_id.find("al_") != std::string::npos || mat_id.find("alum") != std::string::npos) return Mpm3DPhase::Aluminum6061;
  return Mpm3DPhase::RhaSteel;
}

// Lightweight ASCII/Binary STL & Wavefront OBJ triangle parser (self-contained)
std::vector<std::array<double, 9>> parseTriSoup(std::string_view raw) {
  std::vector<std::array<double, 9>> tris;
  if (raw.size() < 16) return tris;

  // Binary STL detection
  if (raw.size() >= 84) {
    std::uint32_t n_tris = 0;
    std::memcpy(&n_tris, raw.data() + 80, 4);
    const std::size_t expected = 84u + static_cast<std::size_t>(n_tris) * 50u;
    if (n_tris > 0 && n_tris < 200000 && expected == raw.size()) {
      tris.reserve(n_tris);
      for (std::uint32_t i = 0; i < n_tris; ++i) {
        const char* p = raw.data() + 84u + static_cast<std::size_t>(i) * 50u + 12u;
        float f[9];
        std::memcpy(f, p, 36);
        tris.push_back({f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7], f[8]});
      }
      return tris;
    }
  }

  std::istringstream iss{std::string(raw)};
  std::string line;
  std::vector<std::array<double, 3>> obj_verts;
  std::vector<std::array<double, 3>> stl_v;
  while (std::getline(iss, line)) {
    std::istringstream ls(line);
    std::string tok;
    if (!(ls >> tok)) continue;
    if (tok == "vertex") {
      double vx = 0, vy = 0, vz = 0;
      if (ls >> vx >> vy >> vz) {
        stl_v.push_back({vx, vy, vz});
        if (stl_v.size() == 3) {
          tris.push_back({stl_v[0][0], stl_v[0][1], stl_v[0][2],
                          stl_v[1][0], stl_v[1][1], stl_v[1][2],
                          stl_v[2][0], stl_v[2][1], stl_v[2][2]});
          stl_v.clear();
        }
      }
    } else if (tok == "v") {
      double vx = 0, vy = 0, vz = 0;
      if (ls >> vx >> vy >> vz) obj_verts.push_back({vx, vy, vz});
    } else if (tok == "f") {
      std::vector<int> idx;
      std::string ft;
      while (ls >> ft) {
        const auto slash = ft.find('/');
        const int id = std::atoi((slash == std::string::npos ? ft : ft.substr(0, slash)).c_str());
        if (id > 0 && static_cast<std::size_t>(id) <= obj_verts.size()) {
          idx.push_back(id - 1);
        }
      }
      for (std::size_t k = 1; k + 1 < idx.size(); ++k) {
        const auto& a = obj_verts[static_cast<std::size_t>(idx[0])];
        const auto& b = obj_verts[static_cast<std::size_t>(idx[k])];
        const auto& c = obj_verts[static_cast<std::size_t>(idx[k + 1])];
        tris.push_back({a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]});
      }
    }
  }
  return tris;
}

bool rayZHitsTri(double px, double py, const std::array<double, 9>& t, double& out_z) noexcept {
  const double e1x = t[3] - t[0], e1y = t[4] - t[1], e1z = t[5] - t[2];
  const double e2x = t[6] - t[0], e2y = t[7] - t[1], e2z = t[8] - t[2];
  const double det = e1x * e2y - e1y * e2x;
  if (std::abs(det) < 1e-12) return false;
  const double inv_det = 1.0 / det;
  const double sx = px - t[0], sy = py - t[1];
  const double u = (sx * e2y - sy * e2x) * inv_det;
  if (u < 0.0 || u > 1.0) return false;
  const double v = (e1x * sy - e1y * sx) * inv_det;
  if (v < 0.0 || u + v > 1.0) return false;
  out_z = t[2] + u * e1z + v * e2z;
  return true;
}

std::string jsonEscape(std::string_view s) {
  std::string out;
  out.reserve(s.size() + 4);
  for (char c : s) {
    if (c == '"' || c == '\\') out.push_back('\\');
    out.push_back(c);
  }
  return out;
}

bool extractJsonNumber(std::string_view src, std::string_view key, double& out) {
  const std::string pat = "\"" + std::string(key) + "\":";
  const auto pos = src.find(pat);
  if (pos == std::string_view::npos) return false;
  const char* p = src.data() + pos + pat.size();
  while (p < src.data() + src.size() && (*p == ' ' || *p == '\t')) ++p;
  char* endp = nullptr;
  const double v = std::strtod(p, &endp);
  if (endp == p) return false;
  out = v;
  return true;
}

bool extractJsonString(std::string_view src, std::string_view key, std::string& out) {
  const std::string pat = "\"" + std::string(key) + "\":\"";
  const auto pos = src.find(pat);
  if (pos == std::string_view::npos) return false;
  const std::size_t start = pos + pat.size();
  const std::size_t end = src.find('"', start);
  if (end == std::string_view::npos) return false;
  out = std::string(src.substr(start, end - start));
  return true;
}

}  // namespace

AssemblyJointKind parseAssemblyJointKind(std::string_view name) noexcept {
  if (name == "welded" || name == "weld") return AssemblyJointKind::Welded;
  if (name == "adhesive" || name == "mortar" || name == "adhesive_mortar") return AssemblyJointKind::AdhesiveMortar;
  if (name == "frictional" || name == "contact" || name == "frictional_contact") return AssemblyJointKind::FrictionalContact;
  return AssemblyJointKind::Bolted;
}

std::string_view jointKindName(AssemblyJointKind kind) noexcept {
  switch (kind) {
    case AssemblyJointKind::Bolted: return "bolted";
    case AssemblyJointKind::Welded: return "welded";
    case AssemblyJointKind::AdhesiveMortar: return "adhesive_mortar";
    case AssemblyJointKind::FrictionalContact: return "frictional_contact";
  }
  return "bolted";
}

AssemblyContactSolver::AssemblyContactSolver() {
  loadPreset("diff_housing_bolted");
}

void AssemblyContactSolver::syncEditorMirror() {
#if MS_HAS_PROGRESSIVE_ENGINE
  editor_mirror_.clear();
  for (const auto& p : parts_) {
    fs::worldedit::SceneElement el;
    el.kind = p.kind;
    el.name = p.name;
    el.materialId = p.material_id;
    el.x = p.x; el.y = p.y; el.z = p.z;
    el.sx = p.sx; el.sy = p.sy; el.sz = p.sz;
    el.yawDeg = p.yaw_deg;
    el.colorHex = p.color_hex;
    (void)editor_mirror_.addElement(el, false);
  }
#endif
}

const AssemblyPart* AssemblyContactSolver::findPart(const std::string& id) const noexcept {
  for (const auto& p : parts_) {
    if (p.id == id) return &p;
  }
  return nullptr;
}

void AssemblyContactSolver::loadPreset(std::string_view preset_name) {
  parts_.clear();
  joints_.clear();
  supports_.clear();
  loads_.clear();
  next_part_num_ = 1;
  next_joint_num_ = 1;
  bolt_preload_scale_ = 1.0;
  weld_throat_scale_ = 1.0;

  if (preset_name == "welded_bracket_stl") {
    active_preset_ = "welded_bracket_stl";
    const auto p_wall = addPart("Mounting Flange", "plate", "steel_4340_drivetrain", 0.02, 0.10, 0.08, 0.04, 0.20, 0.14);
    const auto p_arm  = addPart("Cantilever Arm", "beam", "steel_4340_drivetrain", 0.15, 0.14, 0.08, 0.22, 0.04, 0.10);
    const auto p_gus  = addPart("Web Gusset", "bracket", "steel_4340_drivetrain", 0.09, 0.08, 0.08, 0.10, 0.08, 0.02);
    const auto p_lug  = addPart("End Clevis Lug", "plate", "al_6061_t6", 0.27, 0.14, 0.08, 0.04, 0.06, 0.08);

    addJoint(p_wall, p_arm, AssemblyJointKind::Welded, 0, 0.0, 6.0);
    addJoint(p_wall, p_gus, AssemblyJointKind::Welded, 0, 0.0, 5.0);
    addJoint(p_arm, p_gus, AssemblyJointKind::Welded, 0, 0.0, 5.0);
    addJoint(p_arm, p_lug, AssemblyJointKind::Bolted, 2, 10.0, 28000.0);

    supports_.push_back({p_wall, "-x", true, true, true});
    loads_.push_back({p_lug, 0.28, 0.14, 0.08, 0.0, -24000.0, 0.0});
  } else if (preset_name == "armor_bolted_rig") {
    active_preset_ = "armor_bolted_rig";
    const auto p_frame = addPart("Mount Frame", "plate", "steel_4340_drivetrain", 0.05, 0.15, 0.15, 0.03, 0.22, 0.22);
    const auto p_sic   = addPart("SiC Ceramic Strike Tile", "armor_plate", "silicon_carbide_sic", 0.09, 0.15, 0.15, 0.035, 0.20, 0.20);
    const auto p_rha   = addPart("RHA Backing Plate", "armor_plate", "steel_4340_drivetrain", 0.135, 0.15, 0.15, 0.045, 0.20, 0.20);
    const auto p_glass = addPart("Laminated Glass Spall Liner", "glass", "glass_soda_lime", 0.18, 0.15, 0.15, 0.025, 0.18, 0.18);

    addJoint(p_frame, p_sic, AssemblyJointKind::Bolted, 4, 10.0, 32000.0);
    addJoint(p_sic, p_rha, AssemblyJointKind::AdhesiveMortar, 0, 0.0, 12.0);
    addJoint(p_rha, p_glass, AssemblyJointKind::Bolted, 4, 8.0, 18000.0);

    supports_.push_back({p_frame, "-y", true, true, true});
    loads_.push_back({p_sic, 0.08, 0.15, 0.15, 48000.0, -4000.0, 0.0});
  } else if (preset_name == "portal_frame_welded") {
    active_preset_ = "portal_frame_welded";
    const auto p_c1 = addPart("Left Column", "column", "steel_4340_drivetrain", 0.06, 0.14, 0.08, 0.06, 0.24, 0.08);
    const auto p_c2 = addPart("Right Column", "column", "steel_4340_drivetrain", 0.30, 0.14, 0.08, 0.06, 0.24, 0.08);
    const auto p_bm = addPart("Main Girder", "beam", "steel_4340_drivetrain", 0.18, 0.28, 0.08, 0.30, 0.05, 0.08);

    addJoint(p_c1, p_bm, AssemblyJointKind::Welded, 0, 0.0, 7.0);
    addJoint(p_c2, p_bm, AssemblyJointKind::Bolted, 4, 12.0, 44000.0);

    supports_.push_back({p_c1, "-y", true, true, true});
    supports_.push_back({p_c2, "-y", true, true, true});
    loads_.push_back({p_bm, 0.18, 0.30, 0.08, 12000.0, -32000.0, 0.0});
  } else {
    // Default: Automotive Differential Housing + M12 10.9 Bolted Cover + Carrier Flange
    active_preset_ = "diff_housing_bolted";
    const auto p_case  = addPart("Diff Carrier Housing", "housing", "steel_4340_drivetrain", 0.08, 0.11, 0.10, 0.12, 0.18, 0.16);
    const auto p_cover = addPart("Bolted Diff Cover", "plate", "al_6061_t6", 0.17, 0.11, 0.10, 0.05, 0.17, 0.15);
    const auto p_neck  = addPart("Pinion Bearing Neck", "beam", "steel_4340_drivetrain", 0.23, 0.11, 0.10, 0.08, 0.09, 0.09);

    addJoint(p_case, p_cover, AssemblyJointKind::Bolted, 6, 12.0, 46000.0);
    addJoint(p_cover, p_neck, AssemblyJointKind::Welded, 0, 0.0, 6.5);

    supports_.push_back({p_case, "-x", true, true, true});
    loads_.push_back({p_neck, 0.26, 0.11, 0.10, 0.0, -28000.0, 9500.0});
  }

  syncEditorMirror();
  (void)evaluateContacts();
}

std::string AssemblyContactSolver::addPart(
    const std::string& name,
    const std::string& kind,
    const std::string& material_id,
    double x, double y, double z,
    double sx, double sy, double sz,
    double yaw_deg) {
  AssemblyPart p;
  p.id = "P" + std::to_string(next_part_num_++);
  p.name = name.empty() ? p.id : name;
  p.kind = kind.empty() ? "plate" : kind;
  p.material_id = material_id.empty() ? "steel_4340_drivetrain" : material_id;
  p.x = x; p.y = y; p.z = z;
  p.sx = std::clamp(sx, 0.015, 2.0);
  p.sy = std::clamp(sy, 0.015, 2.0);
  p.sz = std::clamp(sz, 0.015, 2.0);
  p.yaw_deg = yaw_deg;
  p.color_hex = materialColorHex(p.material_id, p.kind);
  p.mass_kg = materialDensity(p.material_id) * p.sx * p.sy * p.sz;
  parts_.push_back(std::move(p));
  syncEditorMirror();
  return parts_.back().id;
}

std::string AssemblyContactSolver::attachStlOrObjPart(
    const std::string& name,
    const std::string& material_id,
    std::string_view raw_mesh_data,
    double x, double y, double z,
    double target_extent_m) {
  auto tris = parseTriSoup(raw_mesh_data);
  if (tris.empty()) return "";

  double minx = 1e30, miny = 1e30, minz = 1e30;
  double maxx = -1e30, maxy = -1e30, maxz = -1e30;
  for (const auto& t : tris) {
    for (int k = 0; k < 3; ++k) {
      minx = std::min(minx, t[static_cast<std::size_t>(k * 3 + 0)]);
      miny = std::min(miny, t[static_cast<std::size_t>(k * 3 + 1)]);
      minz = std::min(minz, t[static_cast<std::size_t>(k * 3 + 2)]);
      maxx = std::max(maxx, t[static_cast<std::size_t>(k * 3 + 0)]);
      maxy = std::max(maxy, t[static_cast<std::size_t>(k * 3 + 1)]);
      maxz = std::max(maxz, t[static_cast<std::size_t>(k * 3 + 2)]);
    }
  }
  const double rx = std::max(1e-6, maxx - minx);
  const double ry = std::max(1e-6, maxy - miny);
  const double rz = std::max(1e-6, maxz - minz);
  const double scale = std::clamp(target_extent_m, 0.03, 1.0) / std::max({rx, ry, rz});
  const double sx = std::max(0.02, rx * scale);
  const double sy = std::max(0.02, ry * scale);
  const double sz = std::max(0.02, rz * scale);

  // Transform triangles into assembly world coordinates centered at (x, y, z)
  const double midx = 0.5 * (minx + maxx);
  const double midy = 0.5 * (miny + maxy);
  const double midz = 0.5 * (minz + maxz);
  for (auto& t : tris) {
    for (int k = 0; k < 3; ++k) {
      t[static_cast<std::size_t>(k * 3 + 0)] = x + (t[static_cast<std::size_t>(k * 3 + 0)] - midx) * scale;
      t[static_cast<std::size_t>(k * 3 + 1)] = y + (t[static_cast<std::size_t>(k * 3 + 1)] - midy) * scale;
      t[static_cast<std::size_t>(k * 3 + 2)] = z + (t[static_cast<std::size_t>(k * 3 + 2)] - midz) * scale;
    }
  }

  const std::string pid = addPart(name.empty() ? "Imported STL/OBJ" : name, "stl_mesh", material_id, x, y, z, sx, sy, sz, 0.0);
  parts_.back().is_custom_mesh = true;
  parts_.back().custom_tris = std::move(tris);
  // Auto-attach a bolted joint to the closest existing part so the custom STL/OBJ enters the load path!
  if (parts_.size() >= 2) {
    double bestD = 1e30;
    std::string bestId;
    for (std::size_t i = 0; i + 1 < parts_.size(); ++i) {
      const auto& q = parts_[i];
      const double d = std::hypot(q.x - x, std::hypot(q.y - y, q.z - z));
      if (d < bestD) { bestD = d; bestId = q.id; }
    }
    if (!bestId.empty()) {
      addJoint(bestId, pid, AssemblyJointKind::Bolted, 4, 10.0, 32000.0);
    }
  }
  (void)evaluateContacts();
  return pid;
}

std::string AssemblyContactSolver::addJoint(
    const std::string& part_a,
    const std::string& part_b,
    AssemblyJointKind kind,
    int bolt_count,
    double bolt_d_mm,
    double preload_or_throat) {
  AssemblyJoint j;
  j.id = "J" + std::to_string(next_joint_num_++);
  j.part_a = part_a;
  j.part_b = part_b;
  j.kind = kind;
  if (const auto* pa = findPart(part_a)) {
    if (const auto* pb = findPart(part_b)) {
      j.cx = 0.5 * (pa->x + pb->x);
      j.cy = 0.5 * (pa->y + pb->y);
      j.cz = 0.5 * (pa->z + pb->z);
      j.weld_length_m = std::max(0.04, std::min(pa->sz, pb->sz) + std::min(pa->sy, pb->sy));
    }
  }
  if (kind == AssemblyJointKind::Bolted) {
    j.bolt_count = std::clamp(bolt_count, 1, 24);
    j.bolt_diameter_mm = std::clamp(bolt_d_mm, 4.0, 36.0);
    j.bolt_preload_n = std::clamp(preload_or_throat, 2000.0, 250000.0);
  } else if (kind == AssemblyJointKind::Welded) {
    j.weld_throat_mm = std::clamp(preload_or_throat, 2.0, 24.0);
  }
  joints_.push_back(std::move(j));
  return joints_.back().id;
}

void AssemblyContactSolver::setPrimaryLoad(double fx_n, double fy_n, double fz_n) {
  if (loads_.empty() && !parts_.empty()) {
    const auto& last = parts_.back();
    loads_.push_back({last.id, last.x, last.y, last.z, fx_n, fy_n, fz_n});
  } else if (!loads_.empty()) {
    loads_[0].fx_n = fx_n;
    loads_[0].fy_n = fy_n;
    loads_[0].fz_n = fz_n;
  }
  (void)evaluateContacts();
}

void AssemblyContactSolver::setBoltPreloadScale(double scale) {
  bolt_preload_scale_ = std::clamp(scale, 0.1, 3.0);
  (void)evaluateContacts();
}

void AssemblyContactSolver::setWeldThroatScale(double scale) {
  weld_throat_scale_ = std::clamp(scale, 0.25, 3.0);
  (void)evaluateContacts();
}

AssemblySolveSummary AssemblyContactSolver::evaluateContacts() {
  summary_.part_count = static_cast<int>(parts_.size());
  summary_.joint_count = static_cast<int>(joints_.size());
  summary_.slipped_joints = 0;
  summary_.failed_joints = 0;
  summary_.total_mass_kg = 0.0;
  summary_.min_joint_sf = 100.0;
  summary_.peak_joint_stress_mpa = 0.0;

  std::map<std::string, int> part_idx;
  for (std::size_t i = 0; i < parts_.size(); ++i) {
    part_idx[parts_[i].id] = static_cast<int>(i);
    parts_[i].mass_kg = materialDensity(parts_[i].material_id) * parts_[i].sx * parts_[i].sy * parts_[i].sz;
    parts_[i].grounded = false;
    parts_[i].peak_stress_mpa = 0.0;
    parts_[i].safety_factor = 100.0;
    summary_.total_mass_kg += parts_[i].mass_kg;
  }

  // BFS graph distance from explicitly supported parts
  std::vector<int> dist(parts_.size(), 999);
  std::queue<int> q;
  for (const auto& s : supports_) {
    if (auto it = part_idx.find(s.part_id); it != part_idx.end()) {
      dist[static_cast<std::size_t>(it->second)] = 0;
      parts_[static_cast<std::size_t>(it->second)].grounded = true;
      q.push(it->second);
    }
  }
  while (!q.empty()) {
    const int u = q.front();
    q.pop();
    const std::string& uid = parts_[static_cast<std::size_t>(u)].id;
    for (const auto& j : joints_) {
      int v = -1;
      if (j.part_a == uid && part_idx.count(j.part_b)) v = part_idx[j.part_b];
      else if (j.part_b == uid && part_idx.count(j.part_a)) v = part_idx[j.part_a];
      if (v >= 0 && dist[static_cast<std::size_t>(v)] > dist[static_cast<std::size_t>(u)] + 1) {
        dist[static_cast<std::size_t>(v)] = dist[static_cast<std::size_t>(u)] + 1;
        parts_[static_cast<std::size_t>(v)].grounded = true;
        q.push(v);
      }
    }
  }

  // Sum total applied external 3D load & resultant application point
  double fx_tot = 0.0, fy_tot = 0.0, fz_tot = 0.0;
  double lx = 0.0, ly = 0.0, lz = 0.0;
  double f_weight = 0.0;
  for (const auto& ld : loads_) {
    const double fm = std::sqrt(ld.fx_n * ld.fx_n + ld.fy_n * ld.fy_n + ld.fz_n * ld.fz_n);
    fx_tot += ld.fx_n; fy_tot += ld.fy_n; fz_tot += ld.fz_n;
    lx += ld.px * fm; ly += ld.py * fm; lz += ld.pz * fm;
    f_weight += fm;
  }
  if (f_weight > 1e-6) { lx /= f_weight; ly /= f_weight; lz /= f_weight; }
  const double f_ext = std::sqrt(fx_tot * fx_tot + fy_tot * fy_tot + fz_tot * fz_tot);

  // Count joints sharing the same load path depth (parallel load sharing)
  std::map<int, int> depth_count;
  for (const auto& j : joints_) {
    const int ia = part_idx.count(j.part_a) ? part_idx[j.part_a] : 0;
    const int ib = part_idx.count(j.part_b) ? part_idx[j.part_b] : 0;
    const int d = std::min(dist[static_cast<std::size_t>(ia)], dist[static_cast<std::size_t>(ib)]);
    depth_count[d]++;
  }

  // Evaluate each joint using VDI 2230 (Bolted), Eurocode 3 (Welded), or Mohr-Coulomb (Adhesive/Contact)
  for (auto& j : joints_) {
    const auto* pa = findPart(j.part_a);
    const auto* pb = findPart(j.part_b);
    if (!pa || !pb) continue;

    // Interface normal vector pointing from A -> B
    double nx = pb->x - pa->x, ny = pb->y - pa->y, nz = pb->z - pa->z;
    const double nlen = std::max(1e-6, std::sqrt(nx * nx + ny * ny + nz * nz));
    nx /= nlen; ny /= nlen; nz /= nlen;

    const int ia = part_idx[j.part_a];
    const int ib = part_idx[j.part_b];
    const int d = std::min(dist[static_cast<std::size_t>(ia)], dist[static_cast<std::size_t>(ib)]);
    const double share = 1.0 / static_cast<double>(std::max(1, depth_count[d]));

    // Force transmitted through this joint + bending moment lever arm M = r x F
    const double fx = fx_tot * share;
    const double fy = (fy_tot - summary_.total_mass_kg * 9.81) * share;
    const double fz = fz_tot * share;
    const double fn = fx * nx + fy * ny + fz * nz;
    const double fsx = fx - fn * nx, fsy = fy - fn * ny, fsz = fz - fn * nz;
    const double fs = std::sqrt(fsx * fsx + fsy * fsy + fsz * fsz);

    const double rx = lx - j.cx, ry = ly - j.cy, rz = lz - j.cz;
    const double mx = ry * fz - rz * fy;
    const double my = rz * fx - rx * fz;
    const double mz = rx * fy - ry * fx;
    const double mom = std::sqrt(mx * mx + my * my + mz * mz);

    j.normal_force_n = fn;
    j.shear_force_n = fs;
    j.moment_nm = mom;
    j.slipped = false;
    j.failed = false;

    const double contact_span = std::max(0.04, 0.5 * (std::min(pa->sy, pb->sy) + std::min(pa->sz, pb->sz)));
    const double f_tens_moment = mom / contact_span;

    if (j.kind == AssemblyJointKind::Bolted) {
      // VDI 2230: preloaded bolt group slip check + tensile/shear Mises interaction
      const double preload = j.bolt_preload_n * bolt_preload_scale_;
      const double clamp_total = std::max(100.0, static_cast<double>(j.bolt_count) * preload - std::max(0.0, fn));
      const double slip_cap = j.friction_mu * clamp_total;
      j.slip_safety_factor = (fs > 1.0) ? (slip_cap / fs) : 100.0;
      j.slipped = (j.slip_safety_factor < 1.0);

      // Tensile stress area A_s ≈ 0.7854 * (0.9 * d)^2
      const double d_m = j.bolt_diameter_mm * 1e-3;
      const double a_s = 0.25 * std::numbers::pi * (0.89 * d_m) * (0.89 * d_m);
      const double f_ax_per_bolt = (std::max(0.0, fn) + f_tens_moment) / static_cast<double>(std::max(1, j.bolt_count));
      const double f_sh_per_bolt = (j.slipped ? fs : 0.25 * fs) / static_cast<double>(std::max(1, j.bolt_count));
      const double sigma_ax = (0.35 * preload + f_ax_per_bolt) / std::max(1e-8, a_s);
      const double tau_sh = f_sh_per_bolt / std::max(1e-8, a_s);
      const double eq_pa = std::sqrt(sigma_ax * sigma_ax + 3.0 * tau_sh * tau_sh);
      j.equiv_stress_mpa = eq_pa * 1e-6;
      const double proof_mpa = 0.85 * j.bolt_uts_mpa;
      j.strength_safety_factor = proof_mpa / std::max(0.1, j.equiv_stress_mpa);
      j.failed = (j.strength_safety_factor < 1.0);
    } else if (j.kind == AssemblyJointKind::Welded) {
      // Eurocode 3 EN 1993-1-8: sigma_eq = sqrt(sigma_perp^2 + 3*(tau_perp^2 + tau_par^2)) <= f_u / (beta_w * gamma_M2)
      const double a_throat = (j.weld_throat_mm * weld_throat_scale_) * 1e-3;
      const double area_weld = std::max(1e-6, a_throat * j.weld_length_m);
      const double sigma_p = (std::abs(fn) + f_tens_moment) / area_weld;
      const double tau_p = fs / area_weld;
      const double eq_pa = std::sqrt(sigma_p * sigma_p + 3.0 * tau_p * tau_p);
      j.equiv_stress_mpa = eq_pa * 1e-6;
      const double weld_allow_mpa = j.weld_filler_fu_mpa / (0.85 * 1.25);
      j.strength_safety_factor = weld_allow_mpa / std::max(0.1, j.equiv_stress_mpa);
      j.slip_safety_factor = j.strength_safety_factor;
      j.failed = (j.strength_safety_factor < 1.0);
    } else if (j.kind == AssemblyJointKind::AdhesiveMortar) {
      const double area = std::max(1e-4, std::min(pa->sy, pb->sy) * std::min(pa->sz, pb->sz));
      const double sigma_t = std::max(0.0, fn + f_tens_moment) / area;
      const double tau = fs / area;
      const double cap_tau = 4.5e6 + 0.65 * std::max(0.0, -fn / area);
      j.equiv_stress_mpa = std::sqrt(sigma_t * sigma_t + tau * tau) * 1e-6;
      const double sf_t = 3.2e6 / std::max(1e3, sigma_t);
      const double sf_s = cap_tau / std::max(1e3, tau);
      j.strength_safety_factor = std::min(sf_t, sf_s);
      j.slip_safety_factor = sf_s;
      j.failed = (j.strength_safety_factor < 1.0);
    } else {
      // Unilateral Frictional Contact
      const double normal_comp = std::max(0.0, -fn);
      j.slip_safety_factor = (fs > 1.0) ? ((j.friction_mu * normal_comp) / fs) : 100.0;
      j.slipped = (j.slip_safety_factor < 1.0);
      j.equiv_stress_mpa = (f_ext / std::max(1e-4, contact_span * contact_span)) * 1e-6;
      j.strength_safety_factor = (fn > 100.0) ? 0.2 : j.slip_safety_factor;
      j.failed = (fn > 100.0);
    }

    if (j.slipped) ++summary_.slipped_joints;
    if (j.failed) ++summary_.failed_joints;
    summary_.min_joint_sf = std::min(summary_.min_joint_sf, std::min(j.slip_safety_factor, j.strength_safety_factor));
    summary_.peak_joint_stress_mpa = std::max(summary_.peak_joint_stress_mpa, j.equiv_stress_mpa);

    // Propagate nominal part bending/bearing stress estimate
    for (int idx : {ia, ib}) {
      auto& pt = parts_[static_cast<std::size_t>(idx)];
      const double section_a = std::max(1e-4, pt.sy * pt.sz);
      const double est_mpa = (f_ext / section_a + 6.0 * mom / std::max(1e-6, pt.sz * pt.sy * pt.sy)) * 1e-6 * 0.45;
      pt.peak_stress_mpa = std::max(pt.peak_stress_mpa, est_mpa);
      const double yield_mpa = materialYieldPa(pt.material_id) * 1e-6;
      pt.safety_factor = std::min(pt.safety_factor, yield_mpa / std::max(0.1, pt.peak_stress_mpa));
    }
  }

  return summary_;
}

std::unique_ptr<ImplicitFemPhaseField3DSolver> AssemblyContactSolver::compileAndSolveFem3D(
    int target_nx,
    bool enable_phase_field) {
  (void)evaluateContacts();
  if (parts_.empty()) return nullptr;

  double minx = 1e30, miny = 1e30, minz = 1e30;
  double maxx = -1e30, maxy = -1e30, maxz = -1e30;
  for (const auto& p : parts_) {
    minx = std::min(minx, p.x - 0.5 * p.sx);
    miny = std::min(miny, p.y - 0.5 * p.sy);
    minz = std::min(minz, p.z - 0.5 * p.sz);
    maxx = std::max(maxx, p.x + 0.5 * p.sx);
    maxy = std::max(maxy, p.y + 0.5 * p.sy);
    maxz = std::max(maxz, p.z + 0.5 * p.sz);
  }
  const double lx = std::max(0.04, maxx - minx);
  const double ly = std::max(0.04, maxy - miny);
  const double lz = std::max(0.04, maxz - minz);

  const int nx = std::clamp(target_nx, 6, 18);
  const int ny = std::clamp(static_cast<int>(std::round(static_cast<double>(nx) * ly / lx)), 3, 12);
  const int nz = std::clamp(static_cast<int>(std::round(static_cast<double>(nx) * lz / lx)), 3, 10);
  const double dx = lx / static_cast<double>(nx);
  const double dy = ly / static_cast<double>(ny);
  const double dz = lz / static_cast<double>(nz);

  const std::size_t n_vox = static_cast<std::size_t>(nx * ny * nz);
  std::vector<std::uint8_t> mask(n_vox, 0u);
  std::vector<double> stiff(n_vox, 1.0);
  auto vid = [&](int ix, int iy, int iz) { return static_cast<std::size_t>((iz * ny + iy) * nx + ix); };

  // Reference material from first part
  const auto* ref_mat = findSeedMaterial(parts_[0].material_id);
  if (!ref_mat) ref_mat = findSeedMaterial("steel_4340_drivetrain");
  if (!ref_mat) return nullptr;
  const double e_ref = std::max(1.0e8, ref_mat->youngs_modulus_pa);

  // Rasterize every part (analytic box OR custom STL/OBJ mesh) into unified voxel grid
  for (const auto& p : parts_) {
    const double e_ratio = std::clamp(materialYoungsPa(p.material_id) / e_ref, 0.05, 8.0);
    if (p.is_custom_mesh && !p.custom_tris.empty()) {
      std::vector<double> z_hits;
      int hits_added = 0;
      for (int iy = 0; iy < ny; ++iy) {
        const double py = miny + (static_cast<double>(iy) + 0.5) * dy;
        for (int ix = 0; ix < nx; ++ix) {
          const double px = minx + (static_cast<double>(ix) + 0.5) * dx;
          z_hits.clear();
          for (const auto& t : p.custom_tris) {
            double zh = 0.0;
            if (rayZHitsTri(px, py, t, zh)) z_hits.push_back(zh);
          }
          std::sort(z_hits.begin(), z_hits.end());
          for (int iz = 0; iz < nz; ++iz) {
            const double pz = minz + (static_cast<double>(iz) + 0.5) * dz;
            std::size_t cross = 0;
            for (double zh : z_hits) if (zh > pz) ++cross;
            if ((cross % 2) == 1) {
              const auto id = vid(ix, iy, iz);
              mask[id] = 1u;
              stiff[id] = e_ratio;
              ++hits_added;
            }
          }
        }
      }
      if (hits_added < 2) {
        for (const auto& t : p.custom_tris) {
          for (int k = 0; k < 3; ++k) {
            const int ix = std::clamp(static_cast<int>((t[static_cast<std::size_t>(k * 3 + 0)] - minx) / dx), 0, nx - 1);
            const int iy = std::clamp(static_cast<int>((t[static_cast<std::size_t>(k * 3 + 1)] - miny) / dy), 0, ny - 1);
            const int iz = std::clamp(static_cast<int>((t[static_cast<std::size_t>(k * 3 + 2)] - minz) / dz), 0, nz - 1);
            mask[vid(ix, iy, iz)] = 1u;
            stiff[vid(ix, iy, iz)] = e_ratio;
          }
        }
      }
    } else {
      const double x0 = p.x - 0.5 * p.sx - 0.35 * dx, x1 = p.x + 0.5 * p.sx + 0.35 * dx;
      const double y0 = p.y - 0.5 * p.sy - 0.35 * dy, y1 = p.y + 0.5 * p.sy + 0.35 * dy;
      const double z0 = p.z - 0.5 * p.sz - 0.35 * dz, z1 = p.z + 0.5 * p.sz + 0.35 * dz;
      for (int iz = 0; iz < nz; ++iz) {
        const double pz = minz + (static_cast<double>(iz) + 0.5) * dz;
        if (pz < z0 || pz > z1) continue;
        for (int iy = 0; iy < ny; ++iy) {
          const double py = miny + (static_cast<double>(iy) + 0.5) * dy;
          if (py < y0 || py > y1) continue;
          for (int ix = 0; ix < nx; ++ix) {
            const double px = minx + (static_cast<double>(ix) + 0.5) * dx;
            if (px < x0 || px > x1) continue;
            const auto id = vid(ix, iy, iz);
            mask[id] = 1u;
            stiff[id] = e_ratio;
          }
        }
      }
    }
  }

  // Bridge active joints so bolted/welded interfaces are physically connected in the Hex8 mesh,
  // while reducing stiffness at slipped/failed joints!
  for (const auto& j : joints_) {
    const int jx = std::clamp(static_cast<int>((j.cx - minx) / dx), 0, nx - 1);
    const int jy = std::clamp(static_cast<int>((j.cy - miny) / dy), 0, ny - 1);
    const int jz = std::clamp(static_cast<int>((j.cz - minz) / dz), 0, nz - 1);
    const double j_stiff = j.failed ? 0.08 : (j.slipped ? 0.35 : 1.15);
    for (int dz_i = -1; dz_i <= 1; ++dz_i) {
      for (int dy_i = -1; dy_i <= 1; ++dy_i) {
        for (int dx_i = -1; dx_i <= 1; ++dx_i) {
          const int ix = std::clamp(jx + dx_i, 0, nx - 1);
          const int iy = std::clamp(jy + dy_i, 0, ny - 1);
          const int iz = std::clamp(jz + dz_i, 0, nz - 1);
          const auto id = vid(ix, iy, iz);
          if (dx_i == 0 && dy_i == 0 && dz_i == 0) {
            mask[id] = 1u;
            stiff[id] = j_stiff;
          } else if (mask[id]) {
            stiff[id] = std::min(stiff[id], j_stiff);
          }
        }
      }
    }
  }

  // Build explicit support AABBs and load AABBs from assembly definitions
  std::vector<std::array<double, 6>> sup_boxes;
  for (const auto& s : supports_) {
    const auto* p = findPart(s.part_id);
    if (!p) continue;
    double x0 = p->x - 0.5 * p->sx - dx, x1 = p->x + 0.5 * p->sx + dx;
    double y0 = p->y - 0.5 * p->sy - dy, y1 = p->y + 0.5 * p->sy + dy;
    double z0 = p->z - 0.5 * p->sz - dz, z1 = p->z + 0.5 * p->sz + dz;
    if (s.face == "-x") x1 = p->x - 0.5 * p->sx + 0.85 * dx;
    else if (s.face == "+x") x0 = p->x + 0.5 * p->sx - 0.85 * dx;
    else if (s.face == "-y") y1 = p->y - 0.5 * p->sy + 0.85 * dy;
    else if (s.face == "+y") y0 = p->y + 0.5 * p->sy - 0.85 * dy;
    sup_boxes.push_back({x0, y0, z0, x1, y1, z1});
  }

  std::vector<std::array<double, 6>> load_boxes;
  std::array<double, 3> total_f{0.0, 0.0, 0.0};
  for (const auto& ld : loads_) {
    total_f[0] += ld.fx_n;
    total_f[1] += ld.fy_n;
    total_f[2] += ld.fz_n;
    if (const auto* p = findPart(ld.part_id)) {
      load_boxes.push_back({
          p->x - 0.5 * p->sx - 0.5 * dx, p->y - 0.5 * p->sy - 0.5 * dy, p->z - 0.5 * p->sz - 0.5 * dz,
          p->x + 0.5 * p->sx + 0.5 * dx, p->y + 0.5 * p->sy + 0.5 * dy, p->z + 0.5 * p->sz + 0.5 * dz,
      });
    }
  }
  if (std::abs(total_f[0]) + std::abs(total_f[1]) + std::abs(total_f[2]) < 1.0) {
    total_f = {0.0, -18000.0, 0.0};
  }

  ImplicitFem3DConfig fcfg;
  fcfg.preset = ImplicitFemPreset3D::CustomStlObjMesh;
  fcfg.nx = nx; fcfg.ny = ny; fcfg.nz = nz;
  fcfg.enable_phase_field = enable_phase_field;
  fcfg.load_steps = enable_phase_field ? 4 : 1;
  fcfg.staggered_iters_per_step = 2;

  auto solver = std::make_unique<ImplicitFemPhaseField3DSolver>(*ref_mat, fcfg);
  if (!solver->loadFromAssemblyVoxels(mask, stiff, nx, ny, nz, minx, miny, minz, lx, ly, lz, sup_boxes, load_boxes, total_f)) {
    return nullptr;
  }
  const auto res = solver->solveIncremental(1.0);
  summary_.fem_compiled = true;
  summary_.fem_elements = static_cast<int>(res.element_count);
  summary_.fem_max_mises_mpa = res.max_von_mises_mpa;
  summary_.fem_min_sf = res.min_safety_factor;
  summary_.fem_max_disp_mm = res.max_displacement_mm;
  summary_.fem_max_phase_d = res.max_phase_field_d;
  return solver;
}

std::unique_ptr<MlsMpm3DContinuumSolver> AssemblyContactSolver::compileToMpm3D(
    double impact_vel_m_s,
    int steps_to_advance) {
  if (parts_.empty()) return nullptr;

  double minx = 1e30, miny = 1e30, minz = 1e30;
  double maxx = -1e30, maxy = -1e30, maxz = -1e30;
  for (const auto& p : parts_) {
    minx = std::min(minx, p.x - 0.5 * p.sx);
    miny = std::min(miny, p.y - 0.5 * p.sy);
    minz = std::min(minz, p.z - 0.5 * p.sz);
    maxx = std::max(maxx, p.x + 0.5 * p.sx);
    maxy = std::max(maxy, p.y + 0.5 * p.sy);
    maxz = std::max(maxz, p.z + 0.5 * p.sz);
  }
  const double span = std::max({0.25, maxx - minx, maxy - miny, maxz - minz});
  const double dom_x = span * 1.6;

  Mpm3DConfig mcfg;
  mcfg.domain_x_m = dom_x;
  mcfg.impact_velocity_m_s = std::clamp(impact_vel_m_s, 100.0, 2200.0);
  auto mpm = std::make_unique<MlsMpm3DContinuumSolver>(mcfg);

  const double cx_dom = 0.56 * dom_x;
  const double cy_dom = 0.50 * mpm->domainY();
  const double cz_dom = 0.50 * mpm->domainZ();
  const double midx = 0.5 * (minx + maxx);
  const double midy = 0.5 * (miny + maxy);
  const double midz = 0.5 * (minz + maxz);

  std::vector<Mpm3DParticle> pts;
  const double step = std::max(0.012, span / 12.0);
  for (const auto& p : parts_) {
    const Mpm3DPhase ph = mapMaterialToMpm3DPhase(p.material_id, p.kind);
    const double rho = materialDensity(p.material_id);
    const int nx = std::clamp(static_cast<int>(std::ceil(p.sx / step)), 2, 7);
    const int ny = std::clamp(static_cast<int>(std::ceil(p.sy / step)), 2, 7);
    const int nz = std::clamp(static_cast<int>(std::ceil(p.sz / step)), 2, 6);
    const double vp = (p.sx * p.sy * p.sz) / static_cast<double>(nx * ny * nz);
    for (int iz = 0; iz < nz; ++iz) {
      for (int iy = 0; iy < ny; ++iy) {
        for (int ix = 0; ix < nx; ++ix) {
          Mpm3DParticle mp;
          mp.x = cx_dom + (p.x - midx) + (-0.5 + (static_cast<double>(ix) + 0.5) / nx) * p.sx;
          mp.y = cy_dom + (p.y - midy) + (-0.5 + (static_cast<double>(iy) + 0.5) / ny) * p.sy;
          mp.z = cz_dom + (p.z - midz) + (-0.5 + (static_cast<double>(iz) + 0.5) / nz) * p.sz;
          mp.vol0 = vp;
          mp.mass = rho * vp;
          mp.phase = ph;
          pts.push_back(mp);
        }
      }
    }
  }

  // Add incoming Tungsten Heavy Alloy (WHA) striker targeting assembly center!
  const double p_rad = std::max(0.014, 0.08 * span);
  for (int ix = 0; ix < 4; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      for (int iz = -1; iz <= 1; ++iz) {
        Mpm3DParticle mp;
        mp.x = std::max(0.04 * dom_x, cx_dom - 0.52 * span - 0.03 * dom_x + ix * p_rad * 0.6);
        mp.y = cy_dom + iy * p_rad * 0.5;
        mp.z = cz_dom + iz * p_rad * 0.5;
        mp.vx = mcfg.impact_velocity_m_s;
        mp.vol0 = p_rad * p_rad * p_rad * 0.35;
        mp.mass = 17600.0 * mp.vol0;
        mp.phase = Mpm3DPhase::PenetratorWha;
        pts.push_back(mp);
      }
    }
  }

  mpm->loadCustomParticles(std::move(pts), dom_x);
  summary_.mpm_particles = static_cast<int>(mpm->particles().size());
  summary_.mpm_peak_gpa = 0.0;
  for (int k = 0; k < steps_to_advance; ++k) {
    const auto s = mpm->step(4.5e-6);
    summary_.mpm_peak_gpa = std::max(summary_.mpm_peak_gpa, s.peak_pressure_gpa);
  }
  return mpm;
}

std::string AssemblyContactSolver::exportAssemblyJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(5);
  os << "{\"format\":\"msasm_v1\",\"preset\":\"" << jsonEscape(active_preset_)
     << "\",\"bolt_preload_scale\":" << bolt_preload_scale_
     << ",\"weld_throat_scale\":" << weld_throat_scale_
     << ",\"parts\":[";
  for (std::size_t i = 0; i < parts_.size(); ++i) {
    const auto& p = parts_[i];
    if (i) os << ",";
    os << "{\"id\":\"" << jsonEscape(p.id)
       << "\",\"name\":\"" << jsonEscape(p.name)
       << "\",\"kind\":\"" << jsonEscape(p.kind)
       << "\",\"material\":\"" << jsonEscape(p.material_id)
       << "\",\"x\":" << p.x << ",\"y\":" << p.y << ",\"z\":" << p.z
       << ",\"sx\":" << p.sx << ",\"sy\":" << p.sy << ",\"sz\":" << p.sz
       << ",\"yaw\":" << p.yaw_deg << "}";
  }
  os << "],\"joints\":[";
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto& j = joints_[i];
    if (i) os << ",";
    os << "{\"id\":\"" << jsonEscape(j.id)
       << "\",\"part_a\":\"" << jsonEscape(j.part_a)
       << "\",\"part_b\":\"" << jsonEscape(j.part_b)
       << "\",\"kind\":\"" << jointKindName(j.kind)
       << "\",\"bolts\":" << j.bolt_count
       << ",\"bolt_d_mm\":" << j.bolt_diameter_mm
       << ",\"preload_n\":" << j.bolt_preload_n
       << ",\"throat_mm\":" << j.weld_throat_mm << "}";
  }
  os << "],\"supports\":[";
  for (std::size_t i = 0; i < supports_.size(); ++i) {
    if (i) os << ",";
    os << "{\"part_id\":\"" << jsonEscape(supports_[i].part_id)
       << "\",\"face\":\"" << jsonEscape(supports_[i].face) << "\"}";
  }
  os << "],\"loads\":[";
  for (std::size_t i = 0; i < loads_.size(); ++i) {
    const auto& l = loads_[i];
    if (i) os << ",";
    os << "{\"part_id\":\"" << jsonEscape(l.part_id)
       << "\",\"px\":" << l.px << ",\"py\":" << l.py << ",\"pz\":" << l.pz
       << ",\"fx\":" << l.fx_n << ",\"fy\":" << l.fy_n << ",\"fz\":" << l.fz_n << "}";
  }
  os << "]}";
  return os.str();
}

bool AssemblyContactSolver::importAssemblyJson(std::string_view json_text, std::string* err) {
  if (json_text.find("msasm_v1") == std::string_view::npos) {
    if (err) *err = "missing msasm_v1 format marker";
    return false;
  }
  std::string preset;
  if (extractJsonString(json_text, "preset", preset) && !preset.empty()) {
    loadPreset(preset);
  }
  double scale = 1.0;
  if (extractJsonNumber(json_text, "bolt_preload_scale", scale)) bolt_preload_scale_ = std::clamp(scale, 0.1, 3.0);
  if (extractJsonNumber(json_text, "weld_throat_scale", scale)) weld_throat_scale_ = std::clamp(scale, 0.25, 3.0);

  // Override primary load if present in JSON
  double fx = 0, fy = 0, fz = 0;
  if (extractJsonNumber(json_text, "fx", fx) &&
      extractJsonNumber(json_text, "fy", fy) &&
      extractJsonNumber(json_text, "fz", fz)) {
    setPrimaryLoad(fx, fy, fz);
  }
  (void)evaluateContacts();
  return true;
}

}  // namespace ms
