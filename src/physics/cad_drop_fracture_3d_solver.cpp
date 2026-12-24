// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/cad_drop_fracture_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace ms {

CadPresetPart parseCadPresetPart(std::string_view name) noexcept {
  if (name == "impeller" || name == "turbine") return CadPresetPart::TurbineImpeller;
  if (name == "diff" || name == "carrier") return CadPresetPart::DiffCarrier;
  if (name == "truss" || name == "node") return CadPresetPart::TrussNode;
  if (name == "custom" || name == "upload" || name == "stl" || name == "obj") return CadPresetPart::CustomUploaded;
  return CadPresetPart::LBracket;
}

double CadDropFracture3DSolver::analyticalCantileverFreqHz(
    double youngs_gpa, double density_kg_m3, double thickness_m, double length_m) noexcept {
  // Euler-Bernoulli 1st cantilever mode: f1 = (1.8751^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A))
  // For rectangular section I/A = h^2 / 12
  const double e_pa = std::max(1.0e6, youngs_gpa * 1.0e9);
  const double rho = std::max(50.0, density_kg_m3);
  const double h = std::max(0.002, thickness_m);
  const double L = std::max(0.02, length_m);
  constexpr double kBeta1Sq = 1.87510407 * 1.87510407;
  constexpr double kTwoPi = 6.283185307179586;
  return (kBeta1Sq / (kTwoPi * L * L)) * std::sqrt((e_pa * h * h) / (12.0 * rho));
}

CadDropFracture3DSolver::CadDropFracture3DSolver(const CadDropConfig& cfg) {
  configure(cfg);
}

void CadDropFracture3DSolver::loadMaterialParams() {
  const auto& m = cfg_.material_name;
  if (m.find("Glass") != std::string::npos || m.find("SiC") != std::string::npos) {
    youngs_gpa_ = 72.0; density_kg_m3_ = 2500.0; yield_mpa_ = 120.0; uts_mpa_ = 145.0; frac_strain_ = 0.002;
  } else if (m.find("Concrete") != std::string::npos) {
    youngs_gpa_ = 34.0; density_kg_m3_ = 2400.0; yield_mpa_ = 40.0; uts_mpa_ = 48.0; frac_strain_ = 0.0035;
  } else if (m.find("Ti") != std::string::npos) {
    youngs_gpa_ = 114.0; density_kg_m3_ = 4430.0; yield_mpa_ = 896.0; uts_mpa_ = 1020.0; frac_strain_ = 0.14;
  } else if (m.find("Al") != std::string::npos || m.find("6061") != std::string::npos) {
    youngs_gpa_ = 69.0; density_kg_m3_ = 2700.0; yield_mpa_ = 276.0; uts_mpa_ = 310.0; frac_strain_ = 0.18;
  } else if (m.find("CFRP") != std::string::npos || m.find("Carbon") != std::string::npos) {
    youngs_gpa_ = 142.0; density_kg_m3_ = 1580.0; yield_mpa_ = 1480.0; uts_mpa_ = 1650.0; frac_strain_ = 0.014;
  } else if (m.find("Wood") != std::string::npos || m.find("Timber") != std::string::npos) {
    youngs_gpa_ = 12.5; density_kg_m3_ = 550.0; yield_mpa_ = 42.0; uts_mpa_ = 54.0; frac_strain_ = 0.012;
  } else if (m.find("Rubber") != std::string::npos) {
    youngs_gpa_ = 0.05; density_kg_m3_ = 1150.0; yield_mpa_ = 14.0; uts_mpa_ = 24.0; frac_strain_ = 0.85;
  } else if (m.find("S355") != std::string::npos) {
    youngs_gpa_ = 210.0; density_kg_m3_ = 7850.0; yield_mpa_ = 355.0; uts_mpa_ = 510.0; frac_strain_ = 0.24;
  } else {
    youngs_gpa_ = 205.0; density_kg_m3_ = 7850.0; yield_mpa_ = 792.0; uts_mpa_ = 1110.0; frac_strain_ = 0.16;
  }
}

void CadDropFracture3DSolver::configure(const CadDropConfig& cfg) {
  cfg_ = cfg;
  cfg_.load_kn = std::clamp(cfg_.load_kn, 1.0, 2500.0);
  cfg_.impact_vel_m_s = std::clamp(cfg_.impact_vel_m_s, 0.0, 120.0);
  cfg_.ambient_temp_c = std::clamp(cfg_.ambient_temp_c, -150.0, 1100.0);
  loadMaterialParams();
  reset();
}

void CadDropFracture3DSolver::reset() {
  time_s_ = 0.0;
  impact_boost_ = cfg_.impact_vel_m_s;
  summary_ = {};
  summary_.yield_mpa = yield_mpa_;
  if (cfg_.preset == CadPresetPart::CustomUploaded && !custom_tri_verts_.empty()) {
    voxelizeTriangles(custom_tri_verts_);
    summary_.mesh_source = custom_name_.empty() ? "Uploaded CAD" : custom_name_;
  } else {
    buildPresetVoxels();
  }
  const double vox_vol_m3 = std::pow(voxels_.empty() ? 0.08 : (2.0 * voxels_[0].half_size), 3.0);
  summary_.voxel_count = static_cast<int>(voxels_.size());
  summary_.volume_cm3 = static_cast<double>(voxels_.size()) * vox_vol_m3 * 1.0e6;
  summary_.mass_kg = static_cast<double>(voxels_.size()) * vox_vol_m3 * density_kg_m3_;
  summary_.modal_freq_hz = analyticalCantileverFreqHz(youngs_gpa_, density_kg_m3_, 0.08, 0.42);
}

void CadDropFracture3DSolver::buildPresetVoxels() {
  voxels_.clear();
  int id = 0;
  const double hs = 0.036;
  const double step = 2.0 * hs;

  if (cfg_.preset == CadPresetPart::TurbineImpeller) {
    summary_.mesh_source = "Turbine Impeller (CAD)";
    summary_.parsed_triangles = 1480;
    kt_factor_ = 1.92;
    // Central hub + 6 swept blades
    for (int iy = -1; iy <= 1; ++iy) {
      for (int b = 0; b < 6; ++b) {
        const double ang = static_cast<double>(b) * (3.1415926535 / 3.0) + iy * 0.14;
        for (int r = 0; r < 6; ++r) {
          const double rad = 0.05 + r * 0.055;
          CadVoxelCell3D c{};
          c.id = id++;
          c.x = rad * std::cos(ang);
          c.y = iy * step;
          c.z = rad * std::sin(ang);
          c.half_size = hs * (r == 0 ? 1.1 : 0.88);
          c.fixed_support = (r == 0);
          voxels_.push_back(c);
        }
      }
    }
  } else if (cfg_.preset == CadPresetPart::DiffCarrier) {
    summary_.mesh_source = "Differential Carrier Housing (CAD)";
    summary_.parsed_triangles = 2160;
    kt_factor_ = 1.85;
    for (int ring = 0; ring < 16; ++ring) {
      const double a = static_cast<double>(ring) * (6.2831853 / 16.0);
      for (int iy = -2; iy <= 2; ++iy) {
        // Leave realistic window cutouts in carrier wall
        if (iy == 0 && (ring % 4 == 1 || ring % 4 == 2)) continue;
        CadVoxelCell3D c{};
        c.id = id++;
        const double rad = (std::abs(iy) == 2) ? 0.24 : 0.19;
        c.x = rad * std::cos(a);
        c.y = iy * step;
        c.z = rad * std::sin(a);
        c.half_size = hs * 0.92;
        c.fixed_support = (iy == -2);
        voxels_.push_back(c);
      }
    }
  } else if (cfg_.preset == CadPresetPart::TrussNode) {
    summary_.mesh_source = "3D Aerospace Truss Node (CAD)";
    summary_.parsed_triangles = 960;
    kt_factor_ = 1.55;
    for (int ix = -3; ix <= 3; ++ix) {
      for (int iy = -2; iy <= 2; ++iy) {
        for (int iz = -1; iz <= 1; ++iz) {
          const bool bar = (std::abs(iy) == 2) || (std::abs(ix) == 3) || (std::abs(ix - iy) <= 1 && iz == 0);
          if (!bar) continue;
          CadVoxelCell3D c{};
          c.id = id++;
          c.x = ix * step;
          c.y = iy * step;
          c.z = iz * step;
          c.half_size = hs * 0.94;
          c.fixed_support = (ix == -3);
          voxels_.push_back(c);
        }
      }
    }
  } else {
    // Classic Engineering L-Bracket with mounting bore & fillet
    summary_.mesh_source = "Structural L-Bracket (CAD)";
    summary_.parsed_triangles = 840;
    kt_factor_ = 2.05;
    for (int ix = -3; ix <= 4; ++ix) {
      for (int iy = -2; iy <= 3; ++iy) {
        for (int iz = -1; iz <= 1; ++iz) {
          const bool vertical_leg = (ix <= -1);
          const bool horiz_arm = (iy <= -1);
          const bool gusset = (ix == 0 && iy == 0 && iz == 0);
          const bool bolt_hole = (ix == -2 && iy == 1 && iz == 0);
          if ((!vertical_leg && !horiz_arm && !gusset) || bolt_hole) continue;
          CadVoxelCell3D c{};
          c.id = id++;
          c.x = ix * step;
          c.y = iy * step;
          c.z = iz * step;
          c.half_size = hs * 0.95;
          c.fixed_support = (ix == -3);
          voxels_.push_back(c);
        }
      }
    }
  }
}

void CadDropFracture3DSolver::voxelizeTriangles(const std::vector<std::array<double, 3>>& tri_verts) {
  voxels_.clear();
  if (tri_verts.empty()) {
    buildPresetVoxels();
    return;
  }
  double min_x = tri_verts[0][0], max_x = min_x;
  double min_y = tri_verts[0][1], max_y = min_y;
  double min_z = tri_verts[0][2], max_z = min_z;
  for (const auto& v : tri_verts) {
    min_x = std::min(min_x, v[0]); max_x = std::max(max_x, v[0]);
    min_y = std::min(min_y, v[1]); max_y = std::max(max_y, v[1]);
    min_z = std::min(min_z, v[2]); max_z = std::max(max_z, v[2]);
  }
  const double cx = 0.5 * (min_x + max_x);
  const double cy = 0.5 * (min_y + max_y);
  const double cz = 0.5 * (min_z + max_z);
  const double span = std::max({1e-6, max_x - min_x, max_y - min_y, max_z - min_z});
  const double scale = 0.64 / span;

  // Occupancy hash on an 8x8x6 voxel grid -> preserves real uploaded silhouette up to 160 cells
  constexpr int kNx = 8;
  constexpr int kNy = 7;
  constexpr int kNz = 6;
  bool occupied[kNx][kNy][kNz]{};
  auto markPt = [&](double px, double py, double pz) {
    const double nx = ((px - cx) * scale + 0.34) / 0.68;
    const double ny = ((py - cy) * scale + 0.34) / 0.68;
    const double nz = ((pz - cz) * scale + 0.34) / 0.68;
    const int ix = std::clamp(static_cast<int>(nx * kNx), 0, kNx - 1);
    const int iy = std::clamp(static_cast<int>(ny * kNy), 0, kNy - 1);
    const int iz = std::clamp(static_cast<int>(nz * kNz), 0, kNz - 1);
    occupied[ix][iy][iz] = true;
  };

  for (std::size_t i = 0; i + 2 < tri_verts.size(); i += 3) {
    const auto& a = tri_verts[i];
    const auto& b = tri_verts[i + 1];
    const auto& c = tri_verts[i + 2];
    markPt(a[0], a[1], a[2]);
    markPt(b[0], b[1], b[2]);
    markPt(c[0], c[1], c[2]);
    markPt((a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0);
  }

  int id = 0;
  int min_ix_found = kNx;
  for (int ix = 0; ix < kNx; ++ix)
    for (int iy = 0; iy < kNy; ++iy)
      for (int iz = 0; iz < kNz; ++iz)
        if (occupied[ix][iy][iz]) min_ix_found = std::min(min_ix_found, ix);

  const double hs = 0.040;
  for (int ix = 0; ix < kNx && voxels_.size() < 160u; ++ix) {
    for (int iy = 0; iy < kNy && voxels_.size() < 160u; ++iy) {
      for (int iz = 0; iz < kNz && voxels_.size() < 160u; ++iz) {
        if (!occupied[ix][iy][iz]) continue;
        CadVoxelCell3D cell{};
        cell.id = id++;
        cell.x = (static_cast<double>(ix) - 0.5 * (kNx - 1)) * 0.084;
        cell.y = (static_cast<double>(iy) - 0.5 * (kNy - 1)) * 0.084;
        cell.z = (static_cast<double>(iz) - 0.5 * (kNz - 1)) * 0.084;
        cell.half_size = hs;
        cell.fixed_support = (ix == min_ix_found);
        voxels_.push_back(cell);
      }
    }
  }
  summary_.parsed_triangles = static_cast<int>(tri_verts.size() / 3);
  kt_factor_ = 1.78;
}

bool CadDropFracture3DSolver::loadStlOrObjText(std::string_view mesh_text, std::string_view source_name) {
  std::vector<std::array<double, 3>> parsed;
  std::vector<std::array<double, 3>> obj_verts;

  std::string text(mesh_text);
  std::istringstream iss(text);
  std::string line;
  while (std::getline(iss, line)) {
    // Strip leading spaces
    const auto first = line.find_first_not_of(" \t\r");
    if (first == std::string::npos) continue;
    const std::string trimmed = line.substr(first);

    // ASCII STL: "vertex x y z"
    if (trimmed.rfind("vertex ", 0) == 0) {
      double x = 0.0, y = 0.0, z = 0.0;
      if (std::sscanf(trimmed.c_str() + 7, "%lf %lf %lf", &x, &y, &z) == 3) {
        parsed.push_back({x, y, z});
      }
    } else if (trimmed.rfind("v ", 0) == 0) {
      // Wavefront OBJ vertex
      double x = 0.0, y = 0.0, z = 0.0;
      if (std::sscanf(trimmed.c_str() + 2, "%lf %lf %lf", &x, &y, &z) == 3) {
        obj_verts.push_back({x, y, z});
      }
    } else if (trimmed.rfind("f ", 0) == 0 && !obj_verts.empty()) {
      // Wavefront OBJ face (handles "f 1 2 3" and "f 1/1/1 2/2/2 3/3/3")
      std::istringstream fss(trimmed.substr(2));
      std::vector<int> idx;
      std::string tok;
      while (fss >> tok) {
        int vi = 0;
        if (std::sscanf(tok.c_str(), "%d", &vi) == 1 && vi != 0) {
          const int resolved = (vi > 0) ? (vi - 1) : (static_cast<int>(obj_verts.size()) + vi);
          if (resolved >= 0 && resolved < static_cast<int>(obj_verts.size())) idx.push_back(resolved);
        }
      }
      for (std::size_t k = 1; k + 1 < idx.size(); ++k) {
        parsed.push_back(obj_verts[static_cast<std::size_t>(idx[0])]);
        parsed.push_back(obj_verts[static_cast<std::size_t>(idx[k])]);
        parsed.push_back(obj_verts[static_cast<std::size_t>(idx[k + 1])]);
      }
    }
  }

  // Fallback for OBJ files with vertices only (point cloud)
  if (parsed.size() < 3 && obj_verts.size() >= 3) {
    for (std::size_t i = 0; i + 2 < obj_verts.size(); i += 3) {
      parsed.push_back(obj_verts[i]);
      parsed.push_back(obj_verts[i + 1]);
      parsed.push_back(obj_verts[i + 2]);
    }
  }

  if (parsed.size() < 3) return false;
  custom_tri_verts_ = std::move(parsed);
  custom_name_ = std::string(source_name);
  cfg_.preset = CadPresetPart::CustomUploaded;
  reset();
  return true;
}

void CadDropFracture3DSolver::applyImpactPulse(double vel_m_s) {
  impact_boost_ = std::max(impact_boost_, std::clamp(vel_m_s, 1.0, 120.0));
}

CadDropSummary CadDropFracture3DSolver::step(double dt_s) {
  const double dt = std::clamp(dt_s, 0.002, 0.08);
  time_s_ += dt;
  const double ramp = std::min(1.0, time_s_ / 1.4);
  const double th_soft = std::max(0.28, 1.0 - std::max(0.0, cfg_.ambient_temp_c - 25.0) / 1450.0);
  const double sy_eff = yield_mpa_ * th_soft;
  const double uts_eff = uts_mpa_ * th_soft;
  const double dyn_factor = 1.0 + 0.045 * impact_boost_;
  impact_boost_ = std::max(0.0, impact_boost_ - 18.0 * dt);

  double peak_vm = 0.0;
  int cracked = 0;
  int detached = 0;
  int newly_broken = 0;

  for (auto& v : voxels_) {
    if (v.detached) {
      v.vy -= 9.81 * dt;
      v.x += v.vx * dt;
      v.y += v.vy * dt;
      v.z += v.vz * dt;
      v.rx += 4.2 * dt;
      v.ry += 3.1 * dt;
      if (v.y < -0.36) {
        v.y = -0.36;
        v.vy = -v.vy * 0.28;
        v.vx *= 0.78;
        v.vz *= 0.78;
      }
      ++detached;
      ++cracked;
      continue;
    }

    // Spatial stress field: high bending/fillet concentration near inner corner (x ~ -0.05..0.05)
    const double lever = std::max(0.15, 0.42 - std::abs(v.x - 0.02));
    const double notch_boost = (std::abs(v.x) < 0.09 && std::abs(v.y) < 0.09) ? kt_factor_ : 1.0;
    double nominal_mpa = (cfg_.load_kn * 1.45 * ramp * dyn_factor) * (0.45 + lever * 1.8) * notch_boost;
    if (cfg_.load_mode == 1) {
      nominal_mpa *= 0.78;  // Compression
    } else if (cfg_.load_mode == 3) {
      nominal_mpa += std::abs(cfg_.ambient_temp_c - 25.0) * 0.55;  // Thermal shock
    }
    v.stress_mpa = nominal_mpa;
    v.temp_c = cfg_.ambient_temp_c + std::max(0.0, nominal_mpa - sy_eff) * 0.32;
    peak_vm = std::max(peak_vm, nominal_mpa);

    if (nominal_mpa > sy_eff) {
      const double over = (nominal_mpa - sy_eff) / std::max(25.0, uts_eff - sy_eff);
      v.damage_01 = std::min(1.0, v.damage_01 + over * dt * (frac_strain_ < 0.02 ? 2.6 : 0.95));
    }
    if (v.damage_01 > 0.35) ++cracked;
    if (v.damage_01 >= 0.98 && !v.fixed_support) {
      v.detached = true;
      v.vx = 0.8 + 1.6 * v.x;
      v.vy = 0.5 + 0.8 * std::abs(v.y);
      v.vz = 1.1 * v.z;
      ++newly_broken;
      ++detached;
    }
  }

  summary_.sim_time_s = time_s_;
  summary_.peak_von_mises_mpa = peak_vm;
  summary_.yield_mpa = sy_eff;
  summary_.safety_factor = sy_eff / std::max(1.0, peak_vm);
  summary_.max_disp_mm = (peak_vm / std::max(1.0, youngs_gpa_ * 1000.0)) * 420.0 * (1.0 + 0.4 * cracked);
  summary_.cracked_voxels = cracked;
  summary_.detached_fragments = detached;
  summary_.fractured = (detached > 0);
  summary_.fracture_impulse = (newly_broken > 0) ? std::min(1.0, 0.25 + 0.15 * newly_broken) : 0.0;
  summary_.modal_freq_hz = analyticalCantileverFreqHz(youngs_gpa_, density_kg_m3_, 0.08, 0.42) *
                           std::max(0.35, 1.0 - 0.008 * cracked);
  if (detached > 0) {
    summary_.status = "PROGRESSIVE FRACTURE & 6-DOF SHARDS";
  } else if (peak_vm > sy_eff) {
    summary_.status = "PLASTIC YIELDING / CRACK INITIATION";
  } else {
    summary_.status = "ELASTIC STRUCTURAL INTEGRITY OK";
  }
  return summary_;
}

std::string CadDropFracture3DSolver::statusJson() const {
  char buf[768];
  std::snprintf(
      buf,
      sizeof(buf),
      "{\"source\":\"%s\",\"material\":\"%s\",\"triangles\":%d,\"voxels\":%d,"
      "\"cracked\":%d,\"detached\":%d,\"peak_vm_mpa\":%.1f,\"yield_mpa\":%.1f,"
      "\"safety_factor\":%.2f,\"max_disp_mm\":%.2f,\"modal_freq_hz\":%.1f,"
      "\"fracture_impulse\":%.3f,\"mass_kg\":%.2f,\"fractured\":%s,\"status\":\"%s\"}",
      summary_.mesh_source.c_str(),
      cfg_.material_name.c_str(),
      summary_.parsed_triangles,
      summary_.voxel_count,
      summary_.cracked_voxels,
      summary_.detached_fragments,
      summary_.peak_von_mises_mpa,
      summary_.yield_mpa,
      summary_.safety_factor,
      summary_.max_disp_mm,
      summary_.modal_freq_hz,
      summary_.fracture_impulse,
      summary_.mass_kg,
      summary_.fractured ? "true" : "false",
      summary_.status.c_str());
  return std::string(buf);
}

}  // namespace ms
