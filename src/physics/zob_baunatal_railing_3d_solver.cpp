// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/zob_baunatal_railing_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ms {
namespace {

constexpr double kPiZ = 3.14159265358979323846;
constexpr double kGravityZ = 9.81;
constexpr double kSteelE = 210.0e9;
constexpr double kSteelRho = 7850.0;
constexpr double kPlatformY = 0.18;

// Exact ZOB Baunatal platform elevation: raised concrete deck in z in [-2.20, +2.60], road/tracks at 0.0!
double zobGroundY(double x, double z) noexcept {
  if (z >= -2.20 && z <= 2.60 && x >= -8.5 && x <= 13.0) {
    // Gentle curb bevel along z = +2.60 (Kasseler Sonderbord bus apron) and z = -2.20 (tram edge)
    if (z > 2.42) {
      const double t = (2.60 - z) / 0.18;
      return kPlatformY * std::clamp(t, 0.0, 1.0);
    }
    if (z < -2.02) {
      const double t = (z + 2.20) / 0.18;
      return kPlatformY * std::clamp(t, 0.0, 1.0);
    }
    return kPlatformY;
  }
  return 0.0;
}

}  // namespace

ZobRailingLayout parseZobRailingLayout(std::string_view name) noexcept {
  if (name == "south_platform" || name == "south_platform_chicane" || name == "south") {
    return ZobRailingLayout::SouthPlatformChicane;
  }
  return ZobRailingLayout::NorthPlatformChicane;
}

ZobVehicleKind parseZobVehicleKind(std::string_view name) noexcept {
  if (name == "bus_citaro" || name == "citaro" || name == "bus") return ZobVehicleKind::BusCitaro;
  if (name == "golf4" || name == "golf") return ZobVehicleKind::Golf4;
  return ZobVehicleKind::Passat3Bg;
}

ZobAnchorMode parseZobAnchorMode(std::string_view name) noexcept {
  if (name == "bolted_flange" || name == "bolted_flange_baseplate" || name == "bolted") {
    return ZobAnchorMode::BoltedFlangeBaseplate;
  }
  return ZobAnchorMode::CastInConcreteSleeve;
}

ZobImpactScenario parseZobImpactScenario(std::string_view name) noexcept {
  if (name == "oblique_sideswipe" || name == "oblique_sideswipe_scrape" || name == "sideswipe") {
    return ZobImpactScenario::ObliqueSideswipeScrape;
  }
  if (name == "low_speed_bump" || name == "low_speed_elastic_bump" || name == "elastic") {
    return ZobImpactScenario::LowSpeedElasticBump;
  }
  if (name == "heavy_bus_sweep" || name == "bus_sweep") {
    return ZobImpactScenario::HeavyBusSweep;
  }
  if (name == "bus_canopy_pillar_crash" || name == "canopy_pillar" || name == "pillar") {
    return ZobImpactScenario::BusCanopyPillarCrash;
  }
  return ZobImpactScenario::FrontalChicaneBreach;
}

double ZobBaunatalRailing3DSolver::analyticalTubePlasticMomentNm(
    double od_m, double wall_m, double fy_pa) noexcept {
  // Plastic section modulus of circular hollow section: Z_p = (D^3 - d^3) / 6
  const double d_out = std::max(0.01, od_m);
  const double d_in = std::max(0.0, d_out - 2.0 * std::clamp(wall_m, 0.0005, 0.45 * d_out));
  const double zp = (d_out * d_out * d_out - d_in * d_in * d_in) / 6.0;
  return std::max(0.0, zp * fy_pa);
}

double ZobBaunatalRailing3DSolver::analyticalBrazierCriticalMomentNm(
    double od_m, double wall_m, double e_pa, double nu) noexcept {
  // Brazier (1927) classic ovalization collapse moment for thin-walled circular tube:
  // M_cr = (2*sqrt(2)/9) * (E * pi * r * t^2) / sqrt(1 - nu^2)
  const double r = 0.5 * std::max(0.01, od_m) - 0.5 * wall_m;
  const double t = std::max(0.0005, wall_m);
  const double denom = std::sqrt(std::max(0.1, 1.0 - nu * nu));
  return (2.0 * std::sqrt(2.0) / 9.0) * (e_pa * kPiZ * r * t * t) / denom;
}

double ZobBaunatalRailing3DSolver::analyticalWeldShearCapacityN(
    double od_m, double throat_m, double fu_pa) noexcept {
  // Eurocode 3 EN 1993-1-8 fillet weld circumference capacity: F_w = pi * D * a * (f_u / sqrt(3))
  const double circ = kPiZ * std::max(0.01, od_m);
  return circ * std::max(0.001, throat_m) * (fu_pa / std::sqrt(3.0));
}

double ZobBaunatalRailing3DSolver::analyticalConcreteConeBreakoutN(
    double embed_depth_m, double fc_mpa) noexcept {
  // ACI 318 / EN 1992-4 concrete cone breakout capacity: N_cb = k * sqrt(f_c[MPa]) * h_ef[mm]^1.5 [N]
  const double h_mm = std::max(20.0, embed_depth_m * 1e3);
  return 10.1 * std::sqrt(std::max(10.0, fc_mpa)) * std::pow(h_mm, 1.5);
}

double ZobBaunatalRailing3DSolver::nextRand() noexcept {
  rng_ = rng_ * 1664525u + 1013904223u;
  return static_cast<double>(rng_ & 0x00ffffffu) / static_cast<double>(0x01000000u);
}

ZobBaunatalRailing3DSolver::ZobBaunatalRailing3DSolver(const ZobBaunatalRailingConfig& cfg) {
  configure(cfg);
}

void ZobBaunatalRailing3DSolver::configure(const ZobBaunatalRailingConfig& cfg) {
  cfg_ = cfg;
  cfg_.speed_kmh = std::clamp(cfg_.speed_kmh, 8.0, 115.0);
  cfg_.steel_grade_mpa = std::clamp(cfg_.steel_grade_mpa, 180.0, 460.0);
  armIntact();
}

void ZobBaunatalRailing3DSolver::setLiveParams(double speed_kmh, double steel_grade_mpa, ZobAnchorMode anchor) {
  const bool changed = std::abs(speed_kmh - cfg_.speed_kmh) > 0.5 ||
                       std::abs(steel_grade_mpa - cfg_.steel_grade_mpa) > 2.0 ||
                       anchor != cfg_.anchor;
  cfg_.speed_kmh = std::clamp(speed_kmh, 8.0, 115.0);
  cfg_.steel_grade_mpa = std::clamp(steel_grade_mpa, 180.0, 460.0);
  cfg_.anchor = anchor;
  if (changed && !summary_.impacted) {
    armIntact();
  }
}

void ZobBaunatalRailing3DSolver::addRailingRun(double x0, double z0, double x1, double z1, int run_id) {
  // Exact ZOB Baunatal Umlaufsperre specification from build_z5_plaza_ground_v11.py!
  // h_top = 1.03 m (r=0.032 m), h_mid = 0.54 m (r=0.027 m), posts r=0.031 m, red/white bands ~0.34 m.
  const double span = std::hypot(x1 - x0, z1 - z0);
  if (span < 0.20) return;

  const double fy_pa = cfg_.steel_grade_mpa * 1e6;
  const double mp_post = analyticalTubePlasticMomentNm(0.062, 0.0032, fy_pa);
  const double mp_top = analyticalTubePlasticMomentNm(0.064, 0.0032, fy_pa);
  const double mp_mid = analyticalTubePlasticMomentNm(0.054, 0.0029, fy_pa);

  const int n_posts = (span > 1.75) ? 3 : 2;
  const double y0 = kPlatformY;
  // Vertical post band heights matching add_umlaufsperre_v12:
  // 0.00 (anchor), 0.24 (white/red), 0.54 (mid rail weld), 0.78 (red/white), 1.03 (top rail weld)
  constexpr double kPostY[5] = {0.00, 0.24, 0.54, 0.78, 1.03};
  constexpr int kPostColor[4] = {0, 1, 0, 1};  // Alternating RAL 9016 white & RAL 3020 crimson red!

  std::vector<int> post_mid_nodes;
  std::vector<int> post_top_nodes;
  post_mid_nodes.reserve(static_cast<std::size_t>(n_posts));
  post_top_nodes.reserve(static_cast<std::size_t>(n_posts));

  for (int p = 0; p < n_posts; ++p) {
    const double t = (n_posts == 1) ? 0.0 : (static_cast<double>(p) / static_cast<double>(n_posts - 1));
    const double px = x0 + (x1 - x0) * t;
    const double pz = z0 + (z1 - z0) * t;
    const int pid = next_post_id_++;

    int ids[5] = {};
    for (int k = 0; k < 5; ++k) {
      RailingNode3D nd{};
      nd.x = nd.x0 = px;
      nd.y = nd.y0 = y0 + kPostY[k];
      nd.z = nd.z0 = pz;
      const double m_node = (k == 0) ? 4.2 : 1.45;  // Heavy concrete collar sleeve at base
      nd.inv_mass = (k == 0) ? 0.0 : (1.0 / m_node);
      nd.run_id = run_id;
      nd.post_id = pid;
      nd.is_anchor = (k == 0);
      nd.is_weld_joint = (k == 2 || k == 4);
      ids[k] = static_cast<int>(nodes_.size());
      nodes_.push_back(nd);
    }
    post_mid_nodes.push_back(ids[2]);
    post_top_nodes.push_back(ids[4]);

    for (int k = 0; k < 4; ++k) {
      RailingTubeSeg3D seg{};
      seg.a = ids[k];
      seg.b = ids[k + 1];
      seg.rest_len_m = seg.cur_rest_len_m = kPostY[k + 1] - kPostY[k];
      seg.radius_m = 0.031;
      seg.wall_m = 0.0032;
      seg.color_band = kPostColor[k];
      seg.is_post = true;
      seg.is_weld_end = (k == 0 || k == 3);
      tubes_.push_back(seg);
    }

    // Collinear elastoplastic bending hinges along vertical post!
    for (int k = 1; k <= 3; ++k) {
      RailingBendingHinge3D h{};
      h.prev = ids[k - 1];
      h.mid = ids[k];
      h.next = ids[k + 1];
      h.target_ux = 0.0;
      h.target_uy = 1.0;
      h.target_uz = 0.0;
      h.rest_cos = 1.0;
      h.yield_angle_rad = 0.032;
      h.tear_angle_rad = 1.68;  // Ductile S235JR cold-formed steel folds far before tearing!
      h.moment_capacity_nm = mp_post;
      hinges_.push_back(h);
    }
  }

  // Horizontal Top Rail (h=1.03 m, r=0.032 m) & Middle Knee Rail (h=0.54 m, r=0.027 m)
  // subdivided into exact ~0.34 m alternating white & crimson-red reflective tube segments!
  const double ux = (x1 - x0) / span;
  const double uz = (z1 - z0) / span;
  for (int rail_idx = 0; rail_idx < 2; ++rail_idx) {
    const bool is_top = (rail_idx == 1);
    const double ry = y0 + (is_top ? 1.03 : 0.54);
    const double r_tube = is_top ? 0.032 : 0.027;
    const double w_tube = is_top ? 0.0032 : 0.0029;
    const double mp_rail = is_top ? mp_top : mp_mid;
    const auto& pnodes = is_top ? post_top_nodes : post_mid_nodes;

    int stripe_idx = 0;
    for (int bay = 0; bay < n_posts - 1; ++bay) {
      const int na = pnodes[static_cast<std::size_t>(bay)];
      const int nb = pnodes[static_cast<std::size_t>(bay + 1)];
      const double ax = nodes_[static_cast<std::size_t>(na)].x0;
      const double az = nodes_[static_cast<std::size_t>(na)].z0;
      const double bx = nodes_[static_cast<std::size_t>(nb)].x0;
      const double bz = nodes_[static_cast<std::size_t>(nb)].z0;
      const double bay_len = std::hypot(bx - ax, bz - az);
      const int n_seg = std::max(3, static_cast<int>(std::round(bay_len / 0.36)));

      std::vector<int> chain;
      chain.reserve(static_cast<std::size_t>(n_seg + 1));
      chain.push_back(na);
      for (int s = 1; s < n_seg; ++s) {
        const double f = static_cast<double>(s) / static_cast<double>(n_seg);
        RailingNode3D rn{};
        rn.x = rn.x0 = ax + (bx - ax) * f;
        rn.y = rn.y0 = ry;
        rn.z = rn.z0 = az + (bz - az) * f;
        rn.inv_mass = 1.0 / (is_top ? 1.75 : 1.35);
        rn.run_id = run_id;
        chain.push_back(static_cast<int>(nodes_.size()));
        nodes_.push_back(rn);
      }
      chain.push_back(nb);

      for (int s = 0; s < n_seg; ++s) {
        RailingTubeSeg3D seg{};
        seg.a = chain[static_cast<std::size_t>(s)];
        seg.b = chain[static_cast<std::size_t>(s + 1)];
        seg.rest_len_m = seg.cur_rest_len_m = bay_len / static_cast<double>(n_seg);
        seg.radius_m = r_tube;
        seg.wall_m = w_tube;
        seg.color_band = (stripe_idx++ % 2 == 1) ? 1 : 0;  // Alternating white / crimson red!
        seg.is_post = false;
        seg.is_weld_end = (s == 0 || s == n_seg - 1);
        tubes_.push_back(seg);
      }

      // Collinear bending hinges along horizontal rail
      for (int s = 1; s < n_seg; ++s) {
        RailingBendingHinge3D h{};
        h.prev = chain[static_cast<std::size_t>(s - 1)];
        h.mid = chain[static_cast<std::size_t>(s)];
        h.next = chain[static_cast<std::size_t>(s + 1)];
        h.target_ux = ux;
        h.target_uy = 0.0;
        h.target_uz = uz;
        h.rest_cos = 1.0;
        h.yield_angle_rad = 0.036;
        h.tear_angle_rad = 1.62;
        h.moment_capacity_nm = mp_rail;
        hinges_.push_back(h);
      }

      // Welded 90 deg T-joint hinges connecting vertical post <-> horizontal rail!
      // Post node below na is (na - 1); post node below nb is (nb - 1).
      {
        RailingBendingHinge3D tw0{};
        tw0.prev = na - 1;
        tw0.mid = na;
        tw0.next = chain[1];
        tw0.target_ux = ux;
        tw0.target_uy = 0.0;
        tw0.target_uz = uz;
        tw0.rest_cos = 0.0;
        tw0.yield_angle_rad = 0.040;
        tw0.tear_angle_rad = 1.12;  // Fillet weld ruptures under severe plastic fold while keeping rails continuous!
        tw0.moment_capacity_nm = mp_rail * 0.90;
        tw0.is_weld_tjoint = true;
        hinges_.push_back(tw0);

        RailingBendingHinge3D tw1{};
        tw1.prev = nb - 1;
        tw1.mid = nb;
        tw1.next = chain[static_cast<std::size_t>(n_seg - 1)];
        tw1.target_ux = -ux;
        tw1.target_uy = 0.0;
        tw1.target_uz = -uz;
        tw1.rest_cos = 0.0;
        tw1.yield_angle_rad = 0.040;
        tw1.tear_angle_rad = 1.12;
        tw1.moment_capacity_nm = mp_rail * 0.90;
        tw1.is_weld_tjoint = true;
        hinges_.push_back(tw1);
      }
    }
  }
}

void ZobBaunatalRailing3DSolver::addBikeRackHoop(double cx, double cz, int run_id) {
  // Authentic ZOB Baunatal galvanized steel U-hoop Fahrradstaender (0.76 m wide, 0.84 m tall, 48 mm OD)
  const double fy_pa = cfg_.steel_grade_mpa * 1e6;
  const double mp_hoop = analyticalTubePlasticMomentNm(0.048, 0.0026, fy_pa);
  const double y0 = kPlatformY;
  const double pts[5][3] = {
      {cx, y0 + 0.00, cz - 0.38},
      {cx, y0 + 0.45, cz - 0.38},
      {cx, y0 + 0.84, cz - 0.34},
      {cx, y0 + 0.84, cz + 0.34},
      {cx, y0 + 0.00, cz + 0.38},
  };
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    RailingNode3D n{};
    n.x = n.x0 = pts[k][0];
    n.y = n.y0 = pts[k][1];
    n.z = n.z0 = pts[k][2];
    n.is_anchor = (k == 0 || k == 4);
    n.inv_mass = n.is_anchor ? 0.0 : (1.0 / 1.15);
    n.run_id = run_id;
    n.is_bike_rack = true;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  for (int k = 0; k < 4; ++k) {
    RailingTubeSeg3D s{};
    s.a = ids[k];
    s.b = ids[k + 1];
    s.rest_len_m = s.cur_rest_len_m = std::hypot(
        pts[k + 1][0] - pts[k][0],
        std::hypot(pts[k + 1][1] - pts[k][1], pts[k + 1][2] - pts[k][2]));
    s.radius_m = 0.024;
    s.wall_m = 0.0026;
    s.color_band = 2;  // Hot-dip galvanized steel
    s.is_post = (k == 0 || k == 3);
    tubes_.push_back(s);
  }
  for (int k = 1; k <= 3; ++k) {
    RailingBendingHinge3D h{};
    h.prev = ids[k - 1];
    h.mid = ids[k];
    h.next = ids[k + 1];
    h.yield_angle_rad = 0.04;
    h.tear_angle_rad = 1.45;
    h.moment_capacity_nm = mp_hoop;
    hinges_.push_back(h);
  }
}

void ZobBaunatalRailing3DSolver::addCanopySupportPillar(double px, double pz, int run_id, int& top_node_out) {
  // Authentic ZOB Baunatal twin-channel DB703 anthracite structural steel canopy support pillar
  // (260x240x8 mm S355J2H equivalent, height 3.68 m above platform -> 0.62 m drop clearance above 3.06 m Citaro bus!)
  const double fy_scale = cfg_.steel_grade_mpa / 235.0;
  const double mp_pillar = 46000.0 * fy_scale;
  const double y0 = kPlatformY;
  constexpr double kColY[5] = {0.00, 0.92, 1.84, 2.76, 3.68};

  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    RailingNode3D n{};
    n.x = n.x0 = px;
    n.y = n.y0 = y0 + kColY[k];
    n.z = n.z0 = pz;
    n.is_anchor = (k == 0);
    n.is_canopy_pillar = true;
    const double m_node = (k == 0) ? 95.0 : ((k == 4) ? 140.0 : 42.0);
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / m_node);
    n.run_id = run_id;
    n.post_id = -1;  // Structural shelter column (tracked separately from the 10 chicane railing posts)
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  top_node_out = ids[4];

  for (int k = 0; k < 4; ++k) {
    RailingTubeSeg3D seg{};
    seg.a = ids[k];
    seg.b = ids[k + 1];
    seg.rest_len_m = seg.cur_rest_len_m = kColY[k + 1] - kColY[k];
    seg.radius_m = 0.132;
    seg.wall_m = 0.008;
    seg.color_band = 3;  // DB703 Anthracite Structural Steel
    seg.is_post = true;
    seg.is_canopy_pillar = true;
    seg.is_weld_end = false;
    tubes_.push_back(seg);
  }

  for (int k = 1; k <= 3; ++k) {
    RailingBendingHinge3D h{};
    h.prev = ids[k - 1];
    h.mid = ids[k];
    h.next = ids[k + 1];
    h.target_ux = 0.0;
    h.target_uy = 1.0;
    h.target_uz = 0.0;
    h.rest_cos = 1.0;
    h.yield_angle_rad = 0.025;
    h.tear_angle_rad = 1.85;  // Heavy structural H-column buckles & kinks plastically without vanishing!
    h.moment_capacity_nm = mp_pillar;
    hinges_.push_back(h);
  }
}

void ZobBaunatalRailing3DSolver::addCrossingSignPost(double px, double pz, int run_id) {
  // Authentic ZOB Baunatal royal-blue pedestrian crossing sign on 54 mm galvanized steel tube post
  const double fy_pa = cfg_.steel_grade_mpa * 1e6;
  const double mp_sign = analyticalTubePlasticMomentNm(0.054, 0.0028, fy_pa);
  const double y0 = kPlatformY;
  constexpr double kSignY[5] = {0.00, 0.48, 0.96, 1.44, 1.92};
  int ids[5] = {};
  for (int k = 0; k < 5; ++k) {
    RailingNode3D n{};
    n.x = n.x0 = px;
    n.y = n.y0 = y0 + kSignY[k];
    n.z = n.z0 = pz;
    n.is_anchor = (k == 0);
    n.is_sign_post = true;
    n.inv_mass = (k == 0) ? 0.0 : (1.0 / 1.25);
    n.run_id = run_id;
    n.post_id = -1;
    ids[k] = static_cast<int>(nodes_.size());
    nodes_.push_back(n);
  }
  sign_prev_node_ = ids[3];
  sign_top_node_ = ids[4];

  for (int k = 0; k < 4; ++k) {
    RailingTubeSeg3D seg{};
    seg.a = ids[k];
    seg.b = ids[k + 1];
    seg.rest_len_m = seg.cur_rest_len_m = kSignY[k + 1] - kSignY[k];
    seg.radius_m = 0.027;
    seg.wall_m = 0.0028;
    seg.color_band = 2;  // Galvanized steel pole
    seg.is_post = true;
    seg.is_sign_post = true;
    tubes_.push_back(seg);
  }
  for (int k = 1; k <= 3; ++k) {
    RailingBendingHinge3D h{};
    h.prev = ids[k - 1];
    h.mid = ids[k];
    h.next = ids[k + 1];
    h.target_ux = 0.0;
    h.target_uy = 1.0;
    h.target_uz = 0.0;
    h.rest_cos = 1.0;
    h.yield_angle_rad = 0.035;
    h.tear_angle_rad = 1.65;
    h.moment_capacity_nm = mp_sign;
    hinges_.push_back(h);
  }
}

void ZobBaunatalRailing3DSolver::buildChicaneGraph() {
  nodes_.clear();
  tubes_.clear();
  hinges_.clear();
  next_post_id_ = 0;
  pillar0_top_node_ = -1;
  pillar1_top_node_ = -1;
  sign_top_node_ = -1;
  sign_prev_node_ = -1;

  if (cfg_.layout == ZobRailingLayout::SouthPlatformChicane) {
    // Exact ZOB South Platform Umlaufsperre chicane runs (from build_z5_plaza_ground_v11.py lines 4333-4338)
    addRailingRun(-2.60, -0.55, -0.30, -0.55, 0);
    addRailingRun(-0.60, +0.58, +2.50, +0.58, 1);
    addRailingRun(+2.90, -0.55, +2.90, +0.58, 2);
    addRailingRun(+2.90, -0.55, +4.40, -0.55, 3);
    // Adjacent galvanized Fahrradstaender bicycle rack hoops!
    for (int bi = 0; bi < 4; ++bi) {
      addBikeRackHoop(3.35 + bi * 0.72, +0.92, 4 + bi);
    }
  } else {
    // Exact ZOB North Platform Umlaufsperre chicane runs (from build_z5_plaza_ground_v11.py lines 4659-4664)
    addRailingRun(-2.35, -0.58, +2.40, -0.58, 0);  // 4.75 m trackside front barrier (3 posts)
    addRailingRun(-2.35, -0.58, -2.35, +0.55, 1);  // 1.13 m west return wing (2 posts)
    addRailingRun(-0.65, +0.68, +2.65, +0.68, 2);  // 3.30 m bus-side rear baffle (3 posts)
    addRailingRun(+2.65, -0.58, +2.65, +0.68, 3);  // 1.26 m east return wing (2 posts)
  }

  // Destructible ZOB Baunatal Royal-Blue Pedestrian Crossing Sign + Twin DB703 Canopy Support Pillars!
  addCrossingSignPost(3.45, +0.58, 20);
  addCanopySupportPillar(4.55, -0.35, 21, pillar0_top_node_);
  addCanopySupportPillar(10.05, -0.35, 22, pillar1_top_node_);
}

void ZobBaunatalRailing3DSolver::armIntact() {
  rng_ = 0x50b32026u;
  time_s_ = 0.0;
  veh_omega_y_ = 0.0;
  veh_vpitch_ = 0.0;
  veh_vroll_ = 0.0;
  veh_vheave_ = 0.0;
  curb_hop_done_ = false;
  debris_.clear();
  sparks_.clear();
  veh_dents_.clear();

  buildChicaneGraph();

  // Real DriveSim vehicle physical specs matching GLB bounding boxes!
  double hw = 0.94, hl = 2.35, vh = 1.62;
  switch (cfg_.vehicle) {
    case ZobVehicleKind::BusCitaro:
      veh_mass_kg_ = 12200.0;
      veh_iyaw_ = 148000.0;
      hw = 1.28;
      hl = 6.08;
      vh = 3.06;
      break;
    case ZobVehicleKind::Golf4:
      veh_mass_kg_ = 1280.0;
      veh_iyaw_ = 2150.0;
      hw = 0.92;
      hl = 2.20;
      vh = 1.60;
      break;
    case ZobVehicleKind::Passat3Bg:
    default:
      veh_mass_kg_ = 1550.0;
      veh_iyaw_ = 2850.0;
      hw = 0.94;
      hl = 2.35;
      vh = 1.62;
      break;
  }

  summary_ = {};
  summary_.veh_half_w = hw;
  summary_.veh_half_l = hl;
  summary_.veh_height = vh;
  summary_.posts_total = next_post_id_;

  const double v_ms = cfg_.speed_kmh / 3.6;
  // Position vehicle cleanly on the ZOB bus apron facing the red-and-white Umlaufsperre chicane!
  const double approach_gap = (cfg_.scenario == ZobImpactScenario::LowSpeedElasticBump)
                                  ? 1.10
                                  : (cfg_.vehicle == ZobVehicleKind::BusCitaro ? 1.85 : 2.45);
  if (cfg_.scenario == ZobImpactScenario::ObliqueSideswipeScrape) {
    // 32 deg glancing sideswipe sweeping across both chicane runs from East-South!
    summary_.veh_heading_rad = -kPiZ * 0.5 - 0.56;  // Points toward -Z and -X
    const double fx = std::cos(summary_.veh_heading_rad);
    const double fz = std::sin(summary_.veh_heading_rad);
    const double dist = hl + approach_gap;
    summary_.veh_x = 1.65 - fx * dist;
    summary_.veh_z = 0.65 - fz * dist;
    summary_.veh_vx = fx * v_ms;
    summary_.veh_vz = fz * v_ms;
  } else if (cfg_.scenario == ZobImpactScenario::BusCanopyPillarCrash) {
    // Direct high-energy collision aimed across East chicane edge & crossing sign straight into West DB703 ZOB Canopy Pillar!
    summary_.veh_heading_rad = -kPiZ * 0.5 + 0.16;
    const double fx = std::cos(summary_.veh_heading_rad);
    const double fz = std::sin(summary_.veh_heading_rad);
    const double dist = hl + 2.05;
    summary_.veh_x = 4.42 - fx * dist;
    summary_.veh_z = -0.35 - fz * dist;
    summary_.veh_vx = fx * v_ms;
    summary_.veh_vz = fz * v_ms;
  } else {
    // Head-on ZOB bus apron jump over Kasseler Sonderbord straight into the chicane!
    summary_.veh_heading_rad = -kPiZ * 0.5 + (cfg_.scenario == ZobImpactScenario::HeavyBusSweep ? 0.14 : -0.06);
    const double fx = std::cos(summary_.veh_heading_rad);
    const double fz = std::sin(summary_.veh_heading_rad);
    const double dist = hl + approach_gap;
    summary_.veh_x = 0.35 - fx * dist;
    summary_.veh_z = 0.68 - fz * dist;
    summary_.veh_vx = fx * v_ms;
    summary_.veh_vz = fz * v_ms;
  }
  canopy_ = {};
  canopy_.p0_top_x = 4.55; canopy_.p0_top_y = kPlatformY + 3.68; canopy_.p0_top_z = -0.35;
  canopy_.p1_top_x = 10.05; canopy_.p1_top_y = kPlatformY + 3.68; canopy_.p1_top_z = -0.35;
  canopy_.roof_cx = 7.30; canopy_.roof_cy = kPlatformY + 3.76; canopy_.roof_cz = -0.35;
  canopy_.sign_x = 3.45; canopy_.sign_y = kPlatformY + 1.92; canopy_.sign_z = 0.58;
  {
    const double fx = std::cos(summary_.veh_heading_rad);
    const double fz = std::sin(summary_.veh_heading_rad);
    const double wb_half = (cfg_.vehicle == ZobVehicleKind::BusCitaro) ? 2.95 : 1.35;
    const double yf = zobGroundY(summary_.veh_x + fx * wb_half, summary_.veh_z + fz * wb_half);
    const double yr = zobGroundY(summary_.veh_x - fx * wb_half, summary_.veh_z - fz * wb_half);
    const double ym = zobGroundY(summary_.veh_x, summary_.veh_z);
    summary_.veh_y = std::max(0.5 * (yf + yr), ym);
    summary_.veh_pitch_rad = std::atan2(yf - yr, 2.0 * wb_half);
  }
  summary_.veh_speed_kmh = cfg_.speed_kmh;
  veh_initial_ke_j_ = 0.5 * veh_mass_kg_ * v_ms * v_ms;
  summary_.outcome = "ARMED";
}

void ZobBaunatalRailing3DSolver::launch() {
  if (summary_.impacted || time_s_ > 0.1) {
    armIntact();
  }
  summary_.launched = true;
  summary_.outcome = "APPROACHING CHICANE";
}

void ZobBaunatalRailing3DSolver::spawnConcreteSpall(double x, double y, double z, int count, bool with_bolts) {
  for (int i = 0; i < count && debris_.size() < 180u; ++i) {
    const double ang = 2.0 * kPiZ * nextRand();
    const double spd = 1.6 + 3.8 * nextRand();
    ZobDebris3D d{};
    d.x = x + (nextRand() - 0.5) * 0.08;
    d.y = y + 0.03 + 0.04 * nextRand();
    d.z = z + (nextRand() - 0.5) * 0.08;
    d.vx = std::cos(ang) * spd;
    d.vy = 1.8 + 3.4 * nextRand();
    d.vz = std::sin(ang) * spd;
    d.wx = (nextRand() - 0.5) * 24.0;
    d.wy = (nextRand() - 0.5) * 24.0;
    d.wz = (nextRand() - 0.5) * 24.0;
    const bool bolt = with_bolts && (i < 3);
    d.kind = bolt ? 1 : 0;
    d.sx = bolt ? 0.018 : (0.035 + 0.045 * nextRand());
    d.sy = bolt ? 0.055 : (0.024 + 0.032 * nextRand());
    d.sz = bolt ? 0.018 : (0.035 + 0.045 * nextRand());
    d.mass_kg = bolt ? 0.09 : (0.12 + 0.18 * nextRand());
    d.color_hex = bolt ? 0xdbe2e9u : ((i % 2 == 0) ? 0x9ca3afu : 0x6b7280u);
    d.active = true;
    debris_.push_back(d);
  }
}

void ZobBaunatalRailing3DSolver::spawnGlassShards(
    double x, double y, double z, double vx, double vz, int count) {
  for (int i = 0; i < count && debris_.size() < 180u; ++i) {
    const double ang = 2.0 * kPiZ * nextRand();
    const double spd = 1.4 + 4.8 * nextRand();
    ZobDebris3D d{};
    d.x = x + (nextRand() - 0.5) * 1.75;
    d.y = y + (nextRand() - 0.5) * 1.65;
    d.z = z + (nextRand() - 0.5) * 0.16;
    d.vx = vx * 0.32 + std::cos(ang) * spd;
    d.vy = 0.6 + 3.2 * nextRand();
    d.vz = vz * 0.32 + std::sin(ang) * spd;
    d.wx = (nextRand() - 0.5) * 34.0;
    d.wy = (nextRand() - 0.5) * 34.0;
    d.wz = (nextRand() - 0.5) * 34.0;
    d.kind = 4;  // Tempered ESG safety glass Voronoi shard
    d.sx = 0.05 + 0.11 * nextRand();
    d.sy = 0.04 + 0.09 * nextRand();
    d.sz = 0.012;
    d.mass_kg = 0.08;
    d.color_hex = (i % 2 == 0) ? 0x93c5fdu : 0xbae6fdu;
    d.active = true;
    debris_.push_back(d);
  }
}

void ZobBaunatalRailing3DSolver::spawnSparks(
    double x, double y, double z, double vx, double vy, double vz, int count) {
  for (int i = 0; i < count; ++i) {
    const double ang = 2.0 * kPiZ * nextRand();
    const double spd = 2.5 + 6.5 * nextRand();
    ZobSpark3D sp{};
    sp.x = x;
    sp.y = y;
    sp.z = z;
    sp.vx = vx * 0.35 + std::cos(ang) * spd;
    sp.vy = std::abs(vy) * 0.25 + 1.5 + 4.0 * nextRand();
    sp.vz = vz * 0.35 + std::sin(ang) * spd;
    sp.age_s = 0.0;
    sp.max_age_s = 0.22 + 0.32 * nextRand();
    sp.active = true;
    if (sparks_.size() < 180u) {
      sparks_.push_back(sp);
    } else {
      for (auto& slot : sparks_) {
        if (!slot.active) {
          slot = sp;
          break;
        }
      }
    }
  }
}

void ZobBaunatalRailing3DSolver::addVehicleDent(double lx, double ly, double lz, double depth_m) {
  const double d_clamped = std::clamp(depth_m, 0.005, 0.26);
  for (auto& z : veh_dents_) {
    if (std::hypot(z.local_x - lx, z.local_z - lz) < 0.28) {
      z.depth_m = std::min(0.28, std::max(z.depth_m, d_clamped));
      summary_.max_veh_dent_mm = std::max(summary_.max_veh_dent_mm, z.depth_m * 1e3);
      return;
    }
  }
  if (veh_dents_.size() < 12u) {
    VehicleGlbDentZone dz{};
    dz.local_x = lx;
    dz.local_y = ly;
    dz.local_z = lz;
    dz.radius_m = 0.36;
    dz.depth_m = d_clamped;
    veh_dents_.push_back(dz);
    summary_.max_veh_dent_mm = std::max(summary_.max_veh_dent_mm, d_clamped * 1e3);
  }
}

void ZobBaunatalRailing3DSolver::resolveVehicleContacts(double dt_s) {
  const double fx = std::cos(summary_.veh_heading_rad);
  const double fz = std::sin(summary_.veh_heading_rad);
  const double rx = -fz;
  const double rz = fx;
  const double hw = summary_.veh_half_w;
  const double hl = summary_.veh_half_l;
  const double vh = summary_.veh_height;
  const bool is_bus = (cfg_.vehicle == ZobVehicleKind::BusCitaro);
  const double base_y = summary_.veh_y + summary_.veh_heave_m;
  const double v_mag = std::hypot(summary_.veh_vx, summary_.veh_vz);

  double step_force_n = 0.0;
  for (auto& nd : nodes_) {
    if (nd.inv_mass <= 0.0) continue;  // Still rigidly pinned anchor root

    // Transform railing node into DriveSim Vehicle GLB local space (front = -Z, right = +X, up = +Y)
    const double dx = nd.x - summary_.veh_x;
    const double dz = nd.z - summary_.veh_z;
    const double lx = dx * rx + dz * rz;
    const double ly = nd.y - base_y;
    const double lz = -(dx * fx + dz * fz);

    // 2-tier exact silhouette envelope (bumper + sloped hood/windshield + cabin roof!)
    const double r_pad = nd.is_canopy_pillar ? 0.145 : 0.055;
    if (ly < 0.14 || ly > vh + r_pad) continue;
    if (std::abs(lx) > hw + r_pad) continue;

    double z_front = -hl;
    double z_rear = hl;
    if (!is_bus && ly > 0.88) {
      // Sloped Passat / Golf windshield ramp from cowl (-1.22 @ 0.88 m) to roof (-0.42 @ 1.56 m)!
      const double f_ws = std::clamp((ly - 0.88) / 0.68, 0.0, 1.0);
      z_front = -1.24 + f_ws * 0.82;
      z_rear = 1.88 - f_ws * 0.35;
    }
    if (lz < z_front - r_pad || lz > z_rear + r_pad) continue;

    // Penetration depths to each hull face
    const double pen_front = lz - (z_front - r_pad);
    const double pen_rear = (z_rear + r_pad) - lz;
    const double pen_left = lx - (-hw - r_pad);
    const double pen_right = (hw + r_pad) - lx;
    const double pen_top = (is_bus ? (vh + r_pad) : ((lz < -1.20) ? (0.90 + r_pad) : (vh + r_pad))) - ly;

    // Push out along minimum penetration axis (ZERO clipping through car/bus hull!)
    double d_lx = 0.0, d_ly = 0.0, d_lz = 0.0;
    if (!is_bus && ly > 0.78 && lz > -hl + 0.15 && pen_top > 0.0 && pen_top < std::min({pen_front, pen_left, pen_right}) * 1.15) {
      // Drape smoothly UP over the sloped hood / roof!
      d_ly = pen_top;
    } else if (pen_front <= pen_left && pen_front <= pen_right && pen_front <= pen_rear) {
      d_lz = -pen_front;
      if (!is_bus && ly > 0.84) d_ly += pen_front * 0.42;  // Windshield upward deflection!
    } else if (pen_left <= pen_right && pen_left <= pen_rear) {
      d_lx = -pen_left;
    } else if (pen_right <= pen_rear) {
      d_lx = pen_right;
    } else {
      d_lz = pen_rear;
    }

    // Map local displacement back to world coordinates!
    const double wdx = d_lx * rx - d_lz * fx;
    const double wdy = d_ly;
    const double wdz = d_lx * rz - d_lz * fz;
    const double pen_mag = std::hypot(wdx, std::hypot(wdy, wdz));
    if (pen_mag < 1e-6) continue;

    nd.x += wdx;
    nd.y += wdy;
    nd.z += wdz;

    // Match contact velocity + mild steel restitution + Coulomb friction (clamped to realistic energy!)
    const double nx = wdx / pen_mag, ny = wdy / pen_mag, nz = wdz / pen_mag;
    const double rel_vx = nd.vx - summary_.veh_vx;
    const double rel_vy = nd.vy;
    const double rel_vz = nd.vz - summary_.veh_vz;
    const double vn = rel_vx * nx + rel_vy * ny + rel_vz * nz;
    if (vn < 0.0) {
      const double j_imp = -1.12 * vn / nd.inv_mass;
      nd.vx += (j_imp * nd.inv_mass) * nx;
      nd.vy += (j_imp * nd.inv_mass) * ny;
      nd.vz += (j_imp * nd.inv_mass) * nz;
      const double max_nd_v = std::max(4.0, v_mag * 1.25 + 2.2);
      const double nd_spd = std::hypot(nd.vx, std::hypot(nd.vy, nd.vz));
      if (nd_spd > max_nd_v) {
        const double sc = max_nd_v / nd_spd;
        nd.vx *= sc;
        nd.vy *= sc;
        nd.vz *= sc;
      }
      nd.vy = std::min(nd.vy, 3.6);
      // Newton's 3rd law recoil on vehicle momentum, yaw torque & suspension!
      const double rx_arm = nd.x - summary_.veh_x;
      const double rz_arm = nd.z - summary_.veh_z;
      const double recoil_k = nd.is_canopy_pillar ? 1.05 : 2.15;
      summary_.veh_vx -= (j_imp / veh_mass_kg_) * nx * recoil_k;
      summary_.veh_vz -= (j_imp / veh_mass_kg_) * nz * recoil_k;
      const double torque_y = rz_arm * (-(j_imp * nx)) - rx_arm * (-(j_imp * nz));
      veh_omega_y_ += (torque_y / veh_iyaw_) * (nd.is_canopy_pillar ? 0.72 : 1.45);
      veh_vpitch_ += (j_imp / veh_mass_kg_) * (nd.is_canopy_pillar ? 0.08 : 0.12);
      veh_vroll_ += (lx / std::max(0.5, hw)) * (j_imp / veh_mass_kg_) * 0.10;

      const double f_inst = j_imp / std::max(1e-4, dt_s);
      step_force_n += f_inst;
      if (!summary_.impacted) {
        summary_.impacted = true;
        summary_.outcome = "IMPACTING UMLAUFSPERRE";
      }
      nd.paint_scrape_01 = std::min(1.0, nd.paint_scrape_01 + 0.35);

      // Record live plastic bumper/hood dent on real DriveSim GLB vehicle mesh!
      if (v_mag > 2.2 && f_inst > 4500.0) {
        addVehicleDent(lx, std::clamp(ly, 0.25, 1.15), std::clamp(lz, -hl, -hl + 0.55),
                       std::clamp(pen_mag * 1.35 + v_mag * 0.008, 0.02, 0.22));
      }
      if (v_mag > 4.5 && nextRand() < 0.35) {
        spawnSparks(nd.x, nd.y, nd.z, summary_.veh_vx, 1.5, summary_.veh_vz, 3);
      }
    }
  }

  summary_.peak_impact_kn = std::max(summary_.peak_impact_kn, step_force_n * 1e-3);
}

void ZobBaunatalRailing3DSolver::solveTubularConstraints(double dt_s) {
  const double fy_pa = cfg_.steel_grade_mpa * 1e6;
  const double anchor_moment_cap =
      (cfg_.anchor == ZobAnchorMode::BoltedFlangeBaseplate)
          ? 2350.0  // 4x M12 flange bolts shear/pull cleanly!
          : analyticalTubePlasticMomentNm(0.062, 0.0032, fy_pa) * 1.42;  // Cast-in concrete sleeve!

  // 1. Base Concrete Foundation Anchor Check (spalling & bolt shear pull-out!)
  for (auto& seg : tubes_) {
    if (!seg.is_post || seg.broken) continue;
    auto& na = nodes_[static_cast<std::size_t>(seg.a)];
    auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
    if (!na.is_anchor) continue;

    const double dx = nb.x - na.x;
    const double dy = nb.y - na.y;
    const double dz = nb.z - na.z;
    const double horiz = std::hypot(dx, dz);
    const double lean_rad = std::atan2(horiz, std::max(0.02, dy));

    // Concrete collar spalling begins once post leans > 5 deg (or heavy canopy pillar > 3.5 deg)!
    const double spall_thresh = seg.is_canopy_pillar ? 0.060 : 0.085;
    if (lean_rad > spall_thresh && na.concrete_spall_01 < 0.05) {
      na.concrete_spall_01 = 1.0;
      summary_.concrete_spalls += 1;
      spawnConcreteSpall(na.x, na.y, na.z, seg.is_canopy_pillar ? 14 : 8,
                         cfg_.anchor == ZobAnchorMode::BoltedFlangeBaseplate || seg.is_canopy_pillar);
    }

    // Overturning base moment estimated from base shear stiffness
    const double col_cap = seg.is_canopy_pillar ? (46000.0 * (cfg_.steel_grade_mpa / 235.0)) : anchor_moment_cap;
    const double m_base = lean_rad * (seg.is_canopy_pillar ? 145000.0 : 22000.0);
    if (!na.anchor_broken) {
      bool tear_out = false;
      if (seg.is_canopy_pillar) {
        // Heavy DB703 ZOB canopy pillar sits on a deep structural foundation plinth:
        // yields & buckles plastically right above the baseplate; only severe bolted-flange bus hit shears it free!
        tear_out = (cfg_.anchor == ZobAnchorMode::BoltedFlangeBaseplate && lean_rad > 0.36) ||
                   (cfg_.vehicle == ZobVehicleKind::BusCitaro && lean_rad > 0.88);
      } else if (cfg_.anchor == ZobAnchorMode::BoltedFlangeBaseplate) {
        // 4x M12 anchor bolts shear cleanly under moderate impact lean!
        tear_out = (m_base > anchor_moment_cap * 1.15) || (lean_rad > 0.14);
      } else {
        // Authentic 0.65 m Cast-In Concrete Sleeve (ACI 318 cone breakout > 100 kN):
        // Never uproots from low-speed bumps or normal passenger-car bending -- folds plastically at ground hinge!
        // Only extreme high-momentum shear (heavy 12.2t bus or >68 km/h breach) rips the concrete sleeve free!
        const double v_veh = std::hypot(summary_.veh_vx, summary_.veh_vz);
        const double v_post = std::hypot(nb.vx, nb.vz);
        const bool bus_crush = (cfg_.vehicle == ZobVehicleKind::BusCitaro) && (lean_rad > 1.05) && (v_veh > 5.0);
        const bool high_energy_rip = (lean_rad > 1.28) && (v_post > 9.5) && (v_veh > 14.5);
        tear_out = bus_crush || high_energy_rip;
      }
      if (tear_out) {
        // Snap anchor bolts / pull cast sleeve clean out of ZOB platform slab!
        na.anchor_broken = true;
        na.inv_mass = seg.is_canopy_pillar ? (1.0 / 65.0) : (1.0 / 4.2);
        na.vy += seg.is_canopy_pillar ? 0.5 : 1.2;
        if (!seg.is_canopy_pillar && !seg.is_sign_post) summary_.posts_uprooted += 1;
        spawnConcreteSpall(na.x, na.y, na.z, 12, true);
        spawnSparks(na.x, na.y + 0.04, na.z, nb.vx, 2.0, nb.vz, 10);
      } else {
        // Clamp root rigidly in concrete + apply elastic-plastic base resisting moment on nb!
        na.x = na.x0;
        na.y = na.y0;
        na.z = na.z0;
        na.vx = na.vy = na.vz = 0.0;

        if (horiz > 1e-4) {
          // Permanent base hinge plastic folding past yield angle (~0.04 rad)
          const double kink = std::clamp((lean_rad - 0.04) / 0.72, 0.0, 1.0);
          na.plastic_kink_01 = std::max(na.plastic_kink_01, kink);
          nb.plastic_kink_01 = std::max(nb.plastic_kink_01, kink);
          seg.ovalization_01 = std::max(seg.ovalization_01, kink * (seg.is_canopy_pillar ? 0.45 : 0.85));
          // Resisting moment decays slightly with Brazier ovalization / flange buckling softening!
          const double m_res = std::min(m_base, col_cap * (1.0 - 0.48 * seg.ovalization_01));
          const double f_res = m_res / std::max(0.12, seg.rest_len_m);
          const double dv = std::min(horiz / std::max(1e-4, dt_s) * 0.45, f_res * nb.inv_mass * dt_s);
          nb.vx -= (dx / horiz) * dv;
          nb.vz -= (dz / horiz) * dv;
        }
      }
    }
  }

  // 2. Axial Steel Tube Distance + Plastic Yield & Tensile Rupture Constraints
  const double fu_pa = fy_pa * 1.48;
  for (auto& seg : tubes_) {
    if (seg.broken) continue;
    auto& na = nodes_[static_cast<std::size_t>(seg.a)];
    auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
    const double wsum = na.inv_mass + nb.inv_mass;
    if (wsum <= 0.0) continue;

    const double dx = nb.x - na.x;
    const double dy = nb.y - na.y;
    const double dz = nb.z - na.z;
    const double dist = std::hypot(dx, std::hypot(dy, dz));
    if (dist < 1e-6) continue;

    const double err = dist - seg.cur_rest_len_m;
    const double strain = err / std::max(0.05, seg.rest_len_m);
    seg.stress_ratio = std::max(seg.stress_ratio * 0.96, std::abs(strain) / 0.012);
    seg.paint_scrape_01 = std::max({seg.paint_scrape_01, na.paint_scrape_01, nb.paint_scrape_01});

    // Ductile S235JR mild steel stays physically continuous & bends in catenary tension!
    // Structural DB703 canopy columns buckle plastically rather than vanishing!
    const double tear_strain = seg.is_canopy_pillar ? 1.80 : (seg.is_weld_end ? 0.42 : 0.68);
    if (!seg.is_canopy_pillar && (strain > tear_strain || (seg.is_weld_end && std::abs(strain) > 0.48))) {
      seg.broken = true;
      summary_.tubes_snapped += 1;
      if (seg.is_weld_end) summary_.welds_broken += 1;
      spawnSparks(0.5 * (na.x + nb.x), 0.5 * (na.y + nb.y), 0.5 * (na.z + nb.z),
                  0.5 * (na.vx + nb.vx), 2.2, 0.5 * (na.vz + nb.vz), 12);
      continue;
    }

    // Plastic elongation / compression buckling yields cur_rest_len_m permanently!
    if (std::abs(strain) > 0.018) {
      const double yield_shift = (strain > 0.0 ? (strain - 0.018) : (strain + 0.018)) * 0.14;
      seg.cur_rest_len_m = std::clamp(seg.cur_rest_len_m + yield_shift * seg.rest_len_m,
                                      seg.rest_len_m * 0.80, seg.rest_len_m * 1.18);
      seg.plastic_strain += std::abs(yield_shift);
      seg.ovalization_01 = std::min(1.0, seg.ovalization_01 + std::abs(yield_shift) * 3.5);
    }

    const double corr = (err * 0.86) / wsum;
    const double nx = dx / dist, ny = dy / dist, nz = dz / dist;
    na.x += corr * na.inv_mass * nx;
    na.y += corr * na.inv_mass * ny;
    na.z += corr * na.inv_mass * nz;
    nb.x -= corr * nb.inv_mass * nx;
    nb.y -= corr * nb.inv_mass * ny;
    nb.z -= corr * nb.inv_mass * nz;

    // Velocity damping along stiff steel axis
    const double rvn = (nb.vx - na.vx) * nx + (nb.vy - na.vy) * ny + (nb.vz - na.vz) * nz;
    const double j_ax = (rvn * 0.35) / wsum;
    na.vx += j_ax * na.inv_mass * nx;
    na.vy += j_ax * na.inv_mass * ny;
    na.vz += j_ax * na.inv_mass * nz;
    nb.vx -= j_ax * nb.inv_mass * nx;
    nb.vy -= j_ax * nb.inv_mass * ny;
    nb.vz -= j_ax * nb.inv_mass * nz;
    (void)fu_pa;
  }

  // 3. Elastoplastic 3-Node Bending Hinges & Welded T-Joint Fracture!
  for (auto& h : hinges_) {
    if (h.broken) continue;
    auto& n0 = nodes_[static_cast<std::size_t>(h.prev)];
    auto& n1 = nodes_[static_cast<std::size_t>(h.mid)];
    auto& n2 = nodes_[static_cast<std::size_t>(h.next)];

    const double v1x = n1.x - n0.x, v1y = n1.y - n0.y, v1z = n1.z - n0.z;
    const double v2x = n2.x - n1.x, v2y = n2.y - n1.y, v2z = n2.z - n1.z;
    const double l1 = std::hypot(v1x, std::hypot(v1y, v1z));
    const double l2 = std::hypot(v2x, std::hypot(v2y, v2z));
    if (l1 < 0.03 || l2 < 0.03) continue;

    const double u1x = v1x / l1, u1y = v1y / l1, u1z = v1z / l1;
    const double u2x = v2x / l2, u2y = v2y / l2, u2z = v2z / l2;
    const double cos_cur = std::clamp(u1x * u2x + u1y * u2y + u1z * u2z, -1.0, 1.0);
    const double cur_ang = std::acos(cos_cur);
    const double rest_ang = std::acos(std::clamp(h.rest_cos, -1.0, 1.0));
    const double d_ang = std::abs(cur_ang - rest_ang);

    // Yield permanently past elastic limit!
    if (d_ang > h.yield_angle_rad) {
      const double excess = d_ang - h.yield_angle_rad;
      h.plastic_angle_rad = std::max(h.plastic_angle_rad, excess);
      const double kink = std::clamp(h.plastic_angle_rad / 0.85, 0.0, 1.0);
      n1.plastic_kink_01 = std::max(n1.plastic_kink_01, kink);

      // Tear welded T-joint or fracture over-kinked pipe!
      if (h.plastic_angle_rad > h.tear_angle_rad) {
        h.broken = true;
        if (h.is_weld_tjoint) {
          summary_.welds_broken += 1;
          // Also sever the attached weld-end tube connecting mid <-> next!
          for (auto& seg : tubes_) {
            if (!seg.broken && ((seg.a == h.mid && seg.b == h.next) || (seg.b == h.mid && seg.a == h.next))) {
              seg.broken = true;
              summary_.tubes_snapped += 1;
              break;
            }
          }
          spawnSparks(n1.x, n1.y, n1.z, n1.vx, 2.4, n1.vz, 10);
        }
        continue;
      }
    }

    // Apply elastic-plastic restoring bending impulse (softens realistically with Brazier ovalization!)
    const double soften = 1.0 - 0.50 * n1.plastic_kink_01;
    const double eff_err = std::min(d_ang, h.yield_angle_rad * 1.8) * soften;
    if (eff_err < 1e-4) continue;

    // Direction to push n2 toward target collinear / perpendicular geometry
    double tx = 0.0, ty = 0.0, tz = 0.0;
    if (h.rest_cos > 0.5) {
      // Collinear pipe: desired u2 = u1
      tx = u1x - u2x;
      ty = u1y - u2y;
      tz = u1z - u2z;
    } else {
      // 90 deg T-joint: remove component of u2 parallel to u1
      const double dot = u1x * u2x + u1y * u2y + u1z * u2z;
      tx = -dot * u1x;
      ty = -dot * u1y;
      tz = -dot * u1z;
    }
    const double tm = std::hypot(tx, std::hypot(ty, tz));
    if (tm < 1e-5) continue;
    tx /= tm; ty /= tm; tz /= tm;

    const double f_bend = (h.moment_capacity_nm * std::min(1.0, eff_err / h.yield_angle_rad)) / std::max(0.15, l2);
    const double dv = std::min(1.8, f_bend * n2.inv_mass * dt_s * 0.28);
    if (n2.inv_mass > 0.0) {
      n2.vx += tx * dv;
      n2.vy += ty * dv;
      n2.vz += tz * dv;
    }
    if (n1.inv_mass > 0.0) {
      n1.vx -= tx * dv * 0.5;
      n1.vy -= ty * dv * 0.5;
      n1.vz -= tz * dv * 0.5;
    }
  }
}

void ZobBaunatalRailing3DSolver::updateDebrisAndSparks(double dt_s) {
  for (auto& d : debris_) {
    if (!d.active) continue;
    const double spd = std::hypot(d.vx, std::hypot(d.vy, d.vz));
    const double inv_damp = 1.0 / (1.0 + 0.15 * spd * dt_s);
    d.vx *= inv_damp;
    d.vy = d.vy * inv_damp - kGravityZ * dt_s;
    d.vz *= inv_damp;
    d.x += d.vx * dt_s;
    d.y += d.vy * dt_s;
    d.z += d.vz * dt_s;
    d.rx += d.wx * dt_s;
    d.ry += d.wy * dt_s;
    d.rz += d.wz * dt_s;
    const double gy = zobGroundY(d.x, d.z) + 0.5 * d.sy;
    if (d.y < gy) {
      d.y = gy;
      d.vy = std::abs(d.vy) * 0.26;
      d.vx *= 0.62;
      d.vz *= 0.62;
      d.wx *= 0.65;
      d.wy *= 0.65;
      d.wz *= 0.65;
    }
  }
  for (auto& sp : sparks_) {
    if (!sp.active) continue;
    sp.age_s += dt_s;
    if (sp.age_s >= sp.max_age_s) {
      sp.active = false;
      continue;
    }
    const double spd = std::hypot(sp.vx, std::hypot(sp.vy, sp.vz));
    const double inv_damp = 1.0 / (1.0 + 1.8 * spd * dt_s);
    sp.vx *= inv_damp;
    sp.vy = sp.vy * inv_damp - kGravityZ * dt_s;
    sp.vz *= inv_damp;
    sp.x += sp.vx * dt_s;
    sp.y += sp.vy * dt_s;
    sp.z += sp.vz * dt_s;
    const double gy = zobGroundY(sp.x, sp.z) + 0.01;
    if (sp.y < gy) {
      sp.y = gy;
      sp.vy = std::abs(sp.vy) * 0.45;
      sp.vx *= 0.72;
      sp.vz *= 0.72;
    }
  }
}

void ZobBaunatalRailing3DSolver::substepPhysics(double dt_s) {
  time_s_ += dt_s;
  if (!summary_.launched) return;

  // 1. Advance real DriveSim vehicle rigid-body motion + 2-axle Kasseler Sonderbord curb conformance + braking!
  const double v_mag = std::hypot(summary_.veh_vx, summary_.veh_vz);
  if (v_mag > 0.05) {
    // Realistic post-impact automatic emergency braking (~0.58g after impact) + tire drag
    const double decel = summary_.impacted ? 5.8 : 0.35;
    const double new_v = std::max(0.0, v_mag - decel * dt_s);
    summary_.veh_vx *= (new_v / v_mag);
    summary_.veh_vz *= (new_v / v_mag);
  }
  summary_.veh_x += summary_.veh_vx * dt_s;
  summary_.veh_z += summary_.veh_vz * dt_s;
  summary_.veh_heading_rad += veh_omega_y_ * dt_s;
  veh_omega_y_ *= std::exp(-3.5 * dt_s);

  // Exact 2-axle + wheelbase belly terrain elevation (prevents 12.2m Citaro bus wheels/belly clipping platform!)
  const double fx = std::cos(summary_.veh_heading_rad);
  const double fz = std::sin(summary_.veh_heading_rad);
  const double wb_half = (cfg_.vehicle == ZobVehicleKind::BusCitaro) ? 2.95 : 1.35;
  const double y_front = zobGroundY(summary_.veh_x + fx * wb_half, summary_.veh_z + fz * wb_half);
  const double y_rear = zobGroundY(summary_.veh_x - fx * wb_half, summary_.veh_z - fz * wb_half);
  const double y_mid = zobGroundY(summary_.veh_x, summary_.veh_z);
  const double y_tail = zobGroundY(summary_.veh_x - fx * (summary_.veh_half_l * 0.85),
                                   summary_.veh_z - fz * (summary_.veh_half_l * 0.85));
  const double target_gy = std::max({0.5 * (y_front + y_rear), y_mid - 0.015, y_rear - 0.02, y_tail - 0.04});
  const double target_pitch = std::atan2(y_front - y_rear, 2.0 * wb_half);

  if (!curb_hop_done_ && y_front > 0.08 && summary_.veh_y < 0.08) {
    curb_hop_done_ = true;
    veh_vheave_ += 0.45;
    veh_vpitch_ += 0.22;  // Nose kicks slightly up jumping Kasseler Sonderbord!
  }
  summary_.veh_y += (target_gy - summary_.veh_y) * std::min(1.0, dt_s * 24.0);

  // 3-DOF damped coil/air suspension around exact 2-axle terrain equilibrium!
  const double k_susp = 58.0, c_susp = 10.5;
  veh_vheave_ += (-k_susp * summary_.veh_heave_m - c_susp * veh_vheave_) * dt_s;
  summary_.veh_heave_m = std::clamp(summary_.veh_heave_m + veh_vheave_ * dt_s, -0.06, 0.22);
  const double pitch_err = summary_.veh_pitch_rad - target_pitch;
  veh_vpitch_ += (-48.0 * pitch_err - 10.5 * veh_vpitch_) * dt_s;
  summary_.veh_pitch_rad = std::clamp(summary_.veh_pitch_rad + veh_vpitch_ * dt_s, -0.20, 0.20);
  veh_vroll_ += (-48.0 * summary_.veh_roll_rad - 9.5 * veh_vroll_) * dt_s;
  summary_.veh_roll_rad = std::clamp(summary_.veh_roll_rad + veh_vroll_ * dt_s, -0.18, 0.18);

  // 2. Integrate railing node velocities with gravity & structural damping
  const double node_damp = std::exp(-1.8 * dt_s);
  for (auto& nd : nodes_) {
    if (nd.inv_mass <= 0.0) continue;
    nd.vx *= node_damp;
    nd.vy = nd.vy * node_damp - kGravityZ * dt_s;
    nd.vz *= node_damp;
    nd.x += nd.vx * dt_s;
    nd.y += nd.vy * dt_s;
    nd.z += nd.vz * dt_s;
  }

  // 3. Coupled XPBD Tubular Frame + Strict Zero-Clip Vehicle Hull Contact (5 iterations per 1.2 ms substep!)
  for (int it = 0; it < 5; ++it) {
    solveTubularConstraints(dt_s / 5.0);
    resolveVehicleContacts(dt_s);

    // Concrete platform & KVG tramway floor contact (prevent pipes sinking into slab or ballast!)
    for (auto& nd : nodes_) {
      if (nd.inv_mass <= 0.0) continue;
      const double gy = zobGroundY(nd.x, nd.z) + 0.032;
      if (nd.y < gy) {
        nd.y = gy;
        if (nd.vy < 0.0) nd.vy = -nd.vy * 0.22;
        nd.vx *= 0.86;
        nd.vz *= 0.86;
      }
    }
  }

  // 4. Update ZOB Canopy Roof Coupling, Roof-on-Bus Zero-Clip Contact, Shelter Glass & Crossing Sign!
  updateCanopyRoofAndGlass(dt_s);

  // 5. Update flying concrete spall chunks, anchor bolts, tempered glass shards & sparks
  updateDebrisAndSparks(dt_s);
}

void ZobBaunatalRailing3DSolver::updateCanopyRoofAndGlass(double dt_s) {
  if (pillar0_top_node_ >= 0 && pillar1_top_node_ >= 0 &&
      static_cast<std::size_t>(pillar0_top_node_) < nodes_.size() &&
      static_cast<std::size_t>(pillar1_top_node_) < nodes_.size()) {
    auto& p0 = nodes_[static_cast<std::size_t>(pillar0_top_node_)];
    auto& p1 = nodes_[static_cast<std::size_t>(pillar1_top_node_)];

    // Heavy canopy dead load (~1,850 kg steel roof) pulls buckled pillar top DOWNWARD (never lifts above rest height!)
    const double rest_top_y = kPlatformY + 3.68;
    const double p0_horiz = std::hypot(p0.x - p0.x0, p0.z - p0.z0);
    if (p0_horiz > 0.08) {
      p0.vy -= std::min(20.0, 3.5 + p0_horiz * 10.5) * dt_s;
    }

    // Stiff longitudinal DB703 roof spine girder links Pillar #0 top <-> Pillar #1 top (5.50 m bay)
    const double dx = p1.x - p0.x;
    const double dy = p1.y - p0.y;
    const double dz = p1.z - p0.z;
    const double dist = std::hypot(dx, std::hypot(dy, dz));
    if (dist > 0.5) {
      const double err = dist - 5.50;
      const double corr = err * 0.42;
      const double nx = dx / dist, ny = dy / dist, nz = dz / dist;
      p0.x += corr * 0.55 * nx;
      p0.y += corr * 0.55 * ny;
      p0.z += corr * 0.55 * nz;
      p1.x -= corr * 0.45 * nx;
      p1.y -= corr * 0.45 * ny;
      p1.z -= corr * 0.45 * nz;
    }

    // Clamp roof tops so buckling column cannot launch canopy upward above its intact elevation!
    if (p0.y > rest_top_y) {
      p0.y = rest_top_y;
      if (p0.vy > 0.0) p0.vy = 0.0;
    }
    if (p1.y > rest_top_y) {
      p1.y = rest_top_y;
      if (p1.vy > 0.0) p1.vy = 0.0;
    }

    // Strict zero-clip roof-on-bus/car-roof support contact: collapsing canopy drops DOWN and rests ON TOP of bus roof!
    const double veh_top_y = summary_.veh_y + summary_.veh_height;
    const bool veh_under_canopy =
        (std::abs(summary_.veh_x - p0.x) < summary_.veh_half_w + 1.8) &&
        (std::abs(summary_.veh_z - p0.z) < summary_.veh_half_l + 1.2);
    const double min_roof_y = veh_under_canopy
                                  ? std::min(rest_top_y - 0.04, veh_top_y + 0.04)
                                  : (kPlatformY + 0.65);
    if (p0.y < min_roof_y) {
      p0.y = min_roof_y;
      if (p0.vy < 0.0) p0.vy = -p0.vy * 0.10;
      if (veh_under_canopy && nextRand() < 0.25) {
        spawnSparks(p0.x - 0.4, p0.y - 0.05, p0.z, summary_.veh_vx, 0.8, summary_.veh_vz, 2);
      }
    }
    if (p1.y < kPlatformY + 1.2) {
      p1.y = kPlatformY + 1.2;
      if (p1.vy < 0.0) p1.vy = 0.0;
    }

    canopy_.p0_top_x = p0.x; canopy_.p0_top_y = p0.y; canopy_.p0_top_z = p0.z;
    canopy_.p1_top_x = p1.x; canopy_.p1_top_y = p1.y; canopy_.p1_top_z = p1.z;
    canopy_.roof_cx = 0.5 * (p0.x + p1.x);
    canopy_.roof_cy = 0.5 * (p0.y + p1.y) + 0.08;
    canopy_.roof_cz = 0.5 * (p0.z + p1.z);
    const double span_x = std::max(1.0, p1.x - p0.x);
    canopy_.roof_roll_z = std::clamp(std::atan2(p1.y - p0.y, span_x), -0.68, 0.68);
    canopy_.roof_yaw_y = std::clamp(std::atan2(-(p1.z - p0.z), span_x), -0.45, 0.45);
    canopy_.roof_pitch_x = std::clamp(0.06 + (p0.z - p0.z0) * 0.14, -0.42, 0.48);

    // Trigger ESG Tempered Shelter Glass Windscreen Shatter when Pillar #0 deflects > 4.2 deg (0.22 m)!
    if (!summary_.shelter_glass_shattered &&
        (p0_horiz > 0.22 || (rest_top_y - p0.y) > 0.08)) {
      summary_.shelter_glass_shattered = true;
      spawnGlassShards(6.15, kPlatformY + 1.45, -0.35, summary_.veh_vx, summary_.veh_vz, 48);
      spawnSparks(p0.x, kPlatformY + 1.5, p0.z, summary_.veh_vx, 1.5, summary_.veh_vz, 12);
    }
  }

  // Sync destructible royal-blue crossing sign plate orientation from its top 2 galvanized pole nodes!
  if (sign_top_node_ >= 0 && sign_prev_node_ >= 0 &&
      static_cast<std::size_t>(sign_top_node_) < nodes_.size()) {
    const auto& st = nodes_[static_cast<std::size_t>(sign_top_node_)];
    const auto& sp = nodes_[static_cast<std::size_t>(sign_prev_node_)];
    canopy_.sign_x = st.x;
    canopy_.sign_y = st.y;
    canopy_.sign_z = st.z;
    const double dx = st.x - sp.x, dy = st.y - sp.y, dz = st.z - sp.z;
    const double ln = std::hypot(dx, std::hypot(dy, dz));
    if (ln > 1e-4) {
      canopy_.sign_dir_x = dx / ln;
      canopy_.sign_dir_y = dy / ln;
      canopy_.sign_dir_z = dz / ln;
    }
    const double sign_lean = std::atan2(std::hypot(st.x - st.x0, st.z - st.z0), std::max(0.1, st.y - kPlatformY));
    if (sign_lean > 0.10) summary_.sign_bent = true;
  }
}

ZobBaunatalRailingSummary ZobBaunatalRailing3DSolver::step(double dt_s) {
  const double clamped = std::clamp(dt_s, 0.0, 0.035);
  if (clamped > 0.0) {
    const int n_sub = std::max(1, static_cast<int>(std::ceil(clamped / 0.0012)));
    const double sub_dt = clamped / static_cast<double>(n_sub);
    for (int i = 0; i < n_sub; ++i) {
      substepPhysics(sub_dt);
    }
  }

  // Refresh live structural damage metrics
  summary_.sim_time_s = time_s_;
  const double cur_v = std::hypot(summary_.veh_vx, summary_.veh_vz);
  summary_.veh_speed_kmh = cur_v * 3.6;
  const double cur_ke = 0.5 * veh_mass_kg_ * cur_v * cur_v;
  summary_.energy_absorbed_kj = std::max(0.0, (veh_initial_ke_j_ - cur_ke) * 1e-3);

  double max_kink = 0.0;
  double max_oval = 0.0;
  for (const auto& h : hinges_) {
    max_kink = std::max(max_kink, h.plastic_angle_rad * (180.0 / kPiZ));
  }
  for (const auto& seg : tubes_) {
    max_oval = std::max(max_oval, seg.ovalization_01 * 100.0);
  }
  summary_.max_kink_deg = max_kink;
  summary_.max_ovalization_pct = max_oval;

  // Count how many distinct chicane posts are permanently bent (> 6 deg lean) + track ZOB canopy pillar kink & roof sag!
  int bent_posts = 0;
  double max_pillar_deg = 0.0;
  for (const auto& seg : tubes_) {
    if (!seg.is_post) continue;
    const auto& na = nodes_[static_cast<std::size_t>(seg.a)];
    const auto& nb = nodes_[static_cast<std::size_t>(seg.b)];
    if (seg.is_canopy_pillar) {
      const double lean = std::atan2(std::hypot(nb.x - na.x, nb.z - na.z), std::max(0.02, nb.y - na.y));
      max_pillar_deg = std::max(max_pillar_deg, lean * (180.0 / kPiZ));
      continue;
    }
    if (seg.is_sign_post || !na.is_anchor) continue;
    const double lean = std::atan2(std::hypot(nb.x - na.x, nb.z - na.z), std::max(0.02, nb.y - na.y));
    if (lean > 0.10 || na.anchor_broken) ++bent_posts;
  }
  summary_.posts_bent = bent_posts;
  summary_.pillar_kink_deg = max_pillar_deg;
  summary_.canopy_sag_m = std::max(0.0, (kPlatformY + 3.68) - canopy_.p0_top_y);

  if (summary_.impacted) {
    if (summary_.pillar_kink_deg > 14.0 || summary_.canopy_sag_m > 0.18) {
      summary_.outcome = "ZOB CANOPY PILLAR BENT + ROOF COLLAPSING";
    } else if (summary_.posts_uprooted > 0 || summary_.welds_broken >= 4) {
      summary_.outcome = "CHICANE BREACHED + WELDS TORN";
    } else if (summary_.posts_bent >= 2 && cur_v < 0.4) {
      summary_.outcome = "VEHICLE ARRESTED BY PLASTIC RAILING";
    } else if (summary_.posts_bent >= 1) {
      summary_.outcome = "TUBES KINKED & FOLDING";
    }
  }
  return summary_;
}

std::string ZobBaunatalRailing3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"sim_time_s\":" << summary_.sim_time_s << ","
     << "\"veh_speed_kmh\":" << summary_.veh_speed_kmh << ","
     << "\"peak_impact_kn\":" << summary_.peak_impact_kn << ","
     << "\"energy_absorbed_kj\":" << summary_.energy_absorbed_kj << ","
     << "\"max_kink_deg\":" << summary_.max_kink_deg << ","
     << "\"max_ovalization_pct\":" << summary_.max_ovalization_pct << ","
     << "\"max_veh_dent_mm\":" << summary_.max_veh_dent_mm << ","
     << "\"pillar_kink_deg\":" << summary_.pillar_kink_deg << ","
     << "\"canopy_sag_m\":" << summary_.canopy_sag_m << ","
     << "\"shelter_glass_shattered\":" << (summary_.shelter_glass_shattered ? "true" : "false") << ","
     << "\"sign_bent\":" << (summary_.sign_bent ? "true" : "false") << ","
     << "\"posts_total\":" << summary_.posts_total << ","
     << "\"posts_bent\":" << summary_.posts_bent << ","
     << "\"posts_uprooted\":" << summary_.posts_uprooted << ","
     << "\"welds_broken\":" << summary_.welds_broken << ","
     << "\"tubes_snapped\":" << summary_.tubes_snapped << ","
     << "\"concrete_spalls\":" << summary_.concrete_spalls << ","
     << "\"impacted\":" << (summary_.impacted ? "true" : "false") << ","
     << "\"outcome\":\"" << summary_.outcome << "\""
     << "}";
  return os.str();
}

}  // namespace ms
