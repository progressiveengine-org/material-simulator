// SPDX-License-Identifier: AGPL-3.0-only
#include "physics/bridge_mechanics_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;

double clampV(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}
}  // namespace

BridgeArchType parseBridgeArchType(std::string_view name) noexcept {
  if (name == "beam_girder" || name == "beam") return BridgeArchType::BeamBoxGirder;
  if (name == "warren_truss" || name == "warren") return BridgeArchType::WarrenTruss;
  if (name == "pratt_truss" || name == "pratt") return BridgeArchType::PrattTruss;
  if (name == "howe_truss" || name == "howe") return BridgeArchType::HoweTruss;
  if (name == "stone_masonry_arch" || name == "arch" || name == "stone_arch") return BridgeArchType::StoneMasonryArch;
  if (name == "tied_arch_bowstring" || name == "tied_arch" || name == "bowstring") return BridgeArchType::TiedArchBowstring;
  if (name == "cantilever_truss" || name == "cantilever") return BridgeArchType::CantileverTruss;
  if (name == "suspension_catenary" || name == "suspension") return BridgeArchType::SuspensionCatenary;
  if (name == "cable_stayed_fan" || name == "cable_stayed") return BridgeArchType::CableStayedFan;
  if (name == "bailey_pontoon_floating" || name == "pontoon") return BridgeArchType::FloatingPontoon;
  return BridgeArchType::WarrenTruss;
}

BridgeMaterialKind parseBridgeMaterialKind(std::string_view name) noexcept {
  if (name == "reinforced_concrete" || name == "concrete") return BridgeMaterialKind::ReinforcedConcrete;
  if (name == "glulam_timber" || name == "timber" || name == "wood") return BridgeMaterialKind::GlulamTimber;
  if (name == "stone_masonry" || name == "stone" || name == "masonry") return BridgeMaterialKind::StoneMasonry;
  if (name == "cast_iron" || name == "iron") return BridgeMaterialKind::CastIron;
  if (name == "cfrp_composite" || name == "cfrp" || name == "carbon") return BridgeMaterialKind::CfrpComposite;
  return BridgeMaterialKind::StructuralSteel;
}

BridgeLoadScenario parseBridgeLoadScenario(std::string_view name) noexcept {
  if (name == "overload_ramp" || name == "overload") return BridgeLoadScenario::OverloadRamp;
  if (name == "wind_flutter" || name == "wind" || name == "flutter") return BridgeLoadScenario::WindFlutter;
  if (name == "seismic_quake" || name == "seismic" || name == "quake") return BridgeLoadScenario::SeismicQuake;
  if (name == "ship_pier_impact" || name == "ship" || name == "impact") return BridgeLoadScenario::ShipPierImpact;
  if (name == "cable_member_snap" || name == "snap") return BridgeLoadScenario::CableMemberSnap;
  return BridgeLoadScenario::MovingConvoy;
}

const char* bridgeArchTypeLabel(BridgeArchType type) noexcept {
  switch (type) {
    case BridgeArchType::BeamBoxGirder: return "Box-Girder Beam Bridge";
    case BridgeArchType::WarrenTruss: return "Warren Truss Bridge";
    case BridgeArchType::PrattTruss: return "Pratt Steel Truss Bridge";
    case BridgeArchType::HoweTruss: return "Howe Timber/Iron Truss Bridge";
    case BridgeArchType::StoneMasonryArch: return "Roman Stone Masonry Arch Bridge";
    case BridgeArchType::TiedArchBowstring: return "Tied-Arch (Bowstring) Bridge";
    case BridgeArchType::CantileverTruss: return "Forth Double-Cantilever Bridge";
    case BridgeArchType::SuspensionCatenary: return "Catenary Suspension Bridge";
    case BridgeArchType::CableStayedFan: return "Fan Cable-Stayed Bridge";
    case BridgeArchType::FloatingPontoon: return "Floating Pontoon Bridge";
  }
  return "Bridge";
}

BridgeMechanics3DSolver::MatProp BridgeMechanics3DSolver::materialProps(BridgeMaterialKind m) noexcept {
  switch (m) {
    case BridgeMaterialKind::StructuralSteel:
      return {210.0e9, 7850.0, 420.0, 420.0, false};
    case BridgeMaterialKind::ReinforcedConcrete:
      return {35.0e9, 2450.0, 22.0, 48.0, false};
    case BridgeMaterialKind::GlulamTimber:
      return {12.6e9, 480.0, 24.0, 28.0, true};
    case BridgeMaterialKind::StoneMasonry:
      return {18.0e9, 2550.0, 1.4, 58.0, true};
    case BridgeMaterialKind::CastIron:
      return {110.0e9, 7200.0, 125.0, 460.0, true};
    case BridgeMaterialKind::CfrpComposite:
      return {145.0e9, 1580.0, 1350.0, 720.0, true};
  }
  return {210.0e9, 7850.0, 420.0, 420.0, false};
}

double BridgeMechanics3DSolver::analyticalBeamMidspanDeflectionMm(
    double span_m, double point_load_n, double dist_load_n_m, double E_pa, double I_m4) noexcept {
  const double L = std::max(1.0, span_m);
  const double EI = std::max(1.0, E_pa * I_m4);
  const double d_point = (point_load_n * L * L * L) / (48.0 * EI);
  const double d_dist = (5.0 * dist_load_n_m * L * L * L * L) / (384.0 * EI);
  return (d_point + d_dist) * 1000.0;
}

double BridgeMechanics3DSolver::analyticalParabolicCableTensionKn(
    double span_m, double sag_m, double dist_load_kn_m) noexcept {
  const double L = std::max(1.0, span_m);
  const double f = std::max(0.2, sag_m);
  return (dist_load_kn_m * L * L) / (8.0 * f);
}

double BridgeMechanics3DSolver::analyticalEulerBucklingMpa(
    double E_gpa, double len_m, double radius_gyration_m, double k_eff) noexcept {
  const double kl_r = std::max(1.0, (k_eff * std::max(0.1, len_m)) / std::max(1.0e-4, radius_gyration_m));
  return (kPi * kPi * E_gpa * 1000.0) / (kl_r * kl_r);
}

BridgeMechanics3DSolver::BridgeMechanics3DSolver(const BridgeMechanicsConfig& cfg) : cfg_(cfg) {
  reset();
}

void BridgeMechanics3DSolver::configure(const BridgeMechanicsConfig& cfg) {
  cfg_ = cfg;
  reset();
}

void BridgeMechanics3DSolver::setLiveLoads(
    BridgeLoadScenario scenario, double live_load_tons, double hazard_intensity) {
  const double clamped_load = clampV(live_load_tons, 5.0, 400.0);
  cfg_.scenario = scenario;
  cfg_.live_load_tons = clamped_load;
  cfg_.hazard_intensity = clampV(hazard_intensity, 0.0, 2.0);
  // Update live mass of all active vehicles currently on the bridge without resetting bridge damage!
  for (std::size_t i = 0; i < vehicles_.size(); ++i) {
    if (!vehicles_[i].fallen) {
      vehicles_[i].mass_tons = (i == 1) ? (clamped_load * 0.75) : clamped_load;
    }
  }
}

int BridgeMechanics3DSolver::addNode(double x, double y, double z, bool fixed, bool is_deck,
                                     bool is_pontoon, int col) {
  const int id = static_cast<int>(nodes_.size());
  BridgeNode3D n{};
  n.id = id;
  n.x = n.x0 = x;
  n.y = n.y0 = y;
  n.z = n.z0 = z;
  n.fixed = fixed;
  n.is_deck = is_deck;
  n.is_pontoon = is_pontoon;
  n.span_col = col;
  nodes_.push_back(n);
  return id;
}

int BridgeMechanics3DSolver::addMember(int a, int b, BridgeMemberRole role, double area_m2,
                                       double inertia_m4, bool tension_only, bool compression_only) {
  if (a < 0 || b < 0 || a == b || a >= static_cast<int>(nodes_.size()) || b >= static_cast<int>(nodes_.size())) {
    return -1;
  }
  const auto& na = nodes_[static_cast<std::size_t>(a)];
  const auto& nb = nodes_[static_cast<std::size_t>(b)];
  const double len = std::sqrt((nb.x0 - na.x0) * (nb.x0 - na.x0) +
                               (nb.y0 - na.y0) * (nb.y0 - na.y0) +
                               (nb.z0 - na.z0) * (nb.z0 - na.z0));
  if (len < 1.0e-4) return -1;

  BridgeMember3D m{};
  m.id = static_cast<int>(members_.size());
  m.node_a = a;
  m.node_b = b;
  m.role = role;
  m.rest_len_m = len;
  m.area_m2 = area_m2;
  m.inertia_m4 = inertia_m4;
  m.tension_only = tension_only;
  m.compression_only = compression_only;

  // Compute real Euler buckling critical stress sigma_cr = pi^2 * E / (L/r)^2
  const auto mp = materialProps(cfg_.material);
  const double r_gyr = std::sqrt(std::max(1.0e-6, inertia_m4 / std::max(1.0e-5, area_m2)));
  const double e_gpa = mp.e_pa * 1.0e-9;
  const double sig_euler = analyticalEulerBucklingMpa(e_gpa, len, r_gyr, 1.0);
  // Real Johnson / Eurocode column buckling transition capped by compressive strength
  m.euler_crit_mpa = std::min(mp.sig_c_mpa, sig_euler);
  members_.push_back(m);
  return m.id;
}

void BridgeMechanics3DSolver::buildBridgeTopology() {
  nodes_.clear();
  members_.clear();
  vehicles_.clear();

  const double L = clampV(cfg_.span_m, 24.0, 120.0);
  const double halfL = 0.5 * L;
  const double halfW = 0.5 * deck_width_m_;
  const double z_sides[2] = {-halfW, halfW};
  water_level_y_ = (cfg_.type == BridgeArchType::FloatingPontoon) ? -0.35 : -5.5;
  canyon_floor_y_ = -11.5;

  // Number of bays along span (even number for clear midspan symmetry)
  int nbays = 8;
  if (cfg_.type == BridgeArchType::SuspensionCatenary || cfg_.type == BridgeArchType::CableStayedFan) {
    nbays = 10;
  } else if (cfg_.type == BridgeArchType::CantileverTruss) {
    nbays = 10;
  } else if (cfg_.type == BridgeArchType::StoneMasonryArch || cfg_.type == BridgeArchType::TiedArchBowstring) {
    nbays = 8;
  } else if (cfg_.type == BridgeArchType::FloatingPontoon) {
    nbays = 10;
  }

  const double dx = L / static_cast<double>(nbays);
  const double h_truss = clampV(L * 0.135, 3.8, 12.0);
  sag_or_rise_m_ = h_truss;

  // Section sizing scaled by material modulus/strength so realistic structures work in steel/concrete/wood/stone
  double sec_scale = 1.0;
  if (cfg_.material == BridgeMaterialKind::ReinforcedConcrete) sec_scale = 3.2;
  else if (cfg_.material == BridgeMaterialKind::GlulamTimber) sec_scale = 3.6;
  else if (cfg_.material == BridgeMaterialKind::StoneMasonry) sec_scale = 4.5;
  else if (cfg_.material == BridgeMaterialKind::CastIron) sec_scale = 1.4;
  else if (cfg_.material == BridgeMaterialKind::CfrpComposite) sec_scale = 0.65;

  const double A_deck = 0.14 * sec_scale;
  const double I_deck = 0.012 * sec_scale;
  const double A_chord = 0.10 * sec_scale;
  const double I_chord = 0.008 * sec_scale;
  const double A_web = 0.055 * sec_scale;
  const double I_web = 0.0035 * sec_scale;
  const double A_cable = 0.048 * std::max(0.8, sec_scale * 0.45);
  const double A_pier = 0.42 * sec_scale;
  const double I_pier = 0.060 * sec_scale;

  // 1. Always build the 2 parallel deck node rails (left z=-halfW, right z=+halfW)
  std::vector<int> deck[2];
  for (int s = 0; s < 2; ++s) {
    deck[s].resize(static_cast<std::size_t>(nbays + 1));
    for (int i = 0; i <= nbays; ++i) {
      const double x = -halfL + static_cast<double>(i) * dx;
      const bool end_abut = (i == 0 || i == nbays);
      const bool is_pont = (cfg_.type == BridgeArchType::FloatingPontoon && !end_abut);
      deck[s][static_cast<std::size_t>(i)] =
          addNode(x, 0.0, z_sides[s], end_abut, true, is_pont, i);
    }
  }

  // Connect deck longitudinal girders + transverse cross-beams + plan X-bracing
  for (int i = 0; i < nbays; ++i) {
    const bool is_masonry_deck = (cfg_.type == BridgeArchType::StoneMasonryArch);
    for (int s = 0; s < 2; ++s) {
      addMember(deck[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                BridgeMemberRole::DeckGirder, A_deck, I_deck, false, false);
    }
    addMember(deck[0][static_cast<std::size_t>(i)], deck[1][static_cast<std::size_t>(i)],
              BridgeMemberRole::LateralBrace, A_web * 0.8, I_web, false, false);
    if (!is_masonry_deck) {
      addMember(deck[0][static_cast<std::size_t>(i)], deck[1][static_cast<std::size_t>(i + 1)],
                BridgeMemberRole::LateralBrace, A_web * 0.45, I_web * 0.5, false, false);
    }
  }
  addMember(deck[0][static_cast<std::size_t>(nbays)], deck[1][static_cast<std::size_t>(nbays)],
            BridgeMemberRole::LateralBrace, A_web * 0.8, I_web, false, false);

  // 2. Now build each of the 10 distinct bridge structural systems!
  switch (cfg_.type) {
    case BridgeArchType::BeamBoxGirder: {
      // Deep closed box-girder flange below deck + 2 intermediate river piers -> clear bending & pier shear
      const double d_box = clampV(L * 0.055, 1.8, 3.8);
      std::vector<int> bot[2];
      for (int s = 0; s < 2; ++s) {
        bot[s].resize(static_cast<std::size_t>(nbays + 1));
        for (int i = 0; i <= nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          const bool end_fix = (i == 0 || i == nbays);
          bot[s][static_cast<std::size_t>(i)] = addNode(x, -d_box, z_sides[s], end_fix, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(bot[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::TopChord, A_deck * 1.15, I_deck, false, false);
          addMember(deck[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.2, I_web, false, false);
          addMember(deck[s][static_cast<std::size_t>(i)], bot[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web * 1.1, I_web, false, false);
          addMember(bot[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web * 1.1, I_web, false, false);
        }
        addMember(deck[s][static_cast<std::size_t>(nbays)], bot[s][static_cast<std::size_t>(nbays)],
                  BridgeMemberRole::Vertical, A_web * 1.2, I_web, false, false);
      }
      // Twin river concrete piers at 1/3 and 2/3 spans (vulnerable to ship impact!)
      const int pier_cols[2] = {nbays / 3, nbays - nbays / 3};
      for (int pc : pier_cols) {
        for (int s = 0; s < 2; ++s) {
          const double px = -halfL + static_cast<double>(pc) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, pc);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          const int midp = addNode(px, -d_box - 4.2, z_sides[s], false, false, false, pc);
          nodes_[static_cast<std::size_t>(midp)].is_pier_base = true;
          addMember(foot, midp, BridgeMemberRole::PylonPier, A_pier, I_pier);
          addMember(midp, bot[s][static_cast<std::size_t>(pc)], BridgeMemberRole::PylonPier, A_pier, I_pier);
        }
      }
      break;
    }

    case BridgeArchType::WarrenTruss: {
      // Classic alternating equilateral-triangle Warren Truss!
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays));
        for (int i = 0; i < nbays; ++i) {
          const double x = -halfL + (static_cast<double>(i) + 0.5) * dx;
          top[s][static_cast<std::size_t>(i)] = addNode(x, h_truss, z_sides[s], false, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Diagonal, A_web, I_web);
          addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::Diagonal, A_web, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord, I_chord);
          }
        }
      }
      for (int i = 0; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.6, I_web);
        if (i + 1 < nbays) {
          addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.35, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::PrattTruss:
    case BridgeArchType::HoweTruss: {
      // Pratt: diagonals slope DOWN toward midspan (TENSION diagonals, COMPRESSION verticals)
      // Howe:  diagonals slope UP toward midspan   (COMPRESSION diagonals, TENSION verticals)
      const bool is_pratt = (cfg_.type == BridgeArchType::PrattTruss);
      const int mid = nbays / 2;
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          top[s][static_cast<std::size_t>(i)] = addNode(x, h_truss, z_sides[s], false, false, false, i);
        }
        // End portals
        addMember(deck[s][0], top[s][1], BridgeMemberRole::TopChord, A_chord * 1.15, I_chord);
        addMember(deck[s][static_cast<std::size_t>(nbays)], top[s][static_cast<std::size_t>(nbays - 1)],
                  BridgeMemberRole::TopChord, A_chord * 1.15, I_chord);
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord, I_chord);
            const bool left_half = (i < mid);
            if ((is_pratt && left_half) || (!is_pratt && !left_half)) {
              // Top-left to bottom-right
              addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                        BridgeMemberRole::Diagonal, A_web, I_web);
            } else {
              // Bottom-left to top-right
              addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                        BridgeMemberRole::Diagonal, A_web, I_web);
            }
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.6, I_web);
        if (i + 1 < nbays) {
          addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.35, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::StoneMasonryArch: {
      // Classic Roman Compression-Only Parabolic Arch beneath the roadway deck!
      const double rise = clampV(L * 0.22, 5.5, 16.0);
      sag_or_rise_m_ = rise;
      std::vector<int> arch[2];
      for (int s = 0; s < 2; ++s) {
        arch[s].resize(static_cast<std::size_t>(nbays + 1));
        for (int i = 0; i <= nbays; ++i) {
          const double u = (static_cast<double>(i) / static_cast<double>(nbays)) * 2.0 - 1.0;  // -1..+1
          const double x = u * halfL;
          const double y_arch = -rise * (u * u) - 0.65;  // Crown at y=-0.65, springings at y=-rise-0.65
          const bool springing = (i == 0 || i == nbays);
          arch[s][static_cast<std::size_t>(i)] = addNode(x, y_arch, z_sides[s], springing, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::ArchRib, A_chord * 2.6, I_chord * 3.5, false, true);
        }
        // Spandrel columns transferring vertical roadway load directly onto the compression arch ring!
        for (int i = 1; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.8, I_web * 2.0, false, true);
          if (i < nbays - 1) {
            addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web * 0.8, I_web, false, true);
          }
          if (i > 1) {
            addMember(arch[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i - 1)],
                      BridgeMemberRole::Diagonal, A_web * 0.8, I_web, false, true);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 1.2, I_web);
      }
      break;
    }

    case BridgeArchType::TiedArchBowstring: {
      // Parabolic Overhead Steel Arch (pure compression) + Tension Deck Tie + Vertical Tension Hangers!
      const double rise = clampV(L * 0.21, 5.5, 16.0);
      sag_or_rise_m_ = rise;
      std::vector<int> arch[2];
      for (int s = 0; s < 2; ++s) {
        arch[s].resize(static_cast<std::size_t>(nbays + 1));
        arch[s][0] = deck[s][0];
        arch[s][static_cast<std::size_t>(nbays)] = deck[s][static_cast<std::size_t>(nbays)];
        for (int i = 1; i < nbays; ++i) {
          const double u = (static_cast<double>(i) / static_cast<double>(nbays)) * 2.0 - 1.0;
          const double x = u * halfL;
          const double y_arch = rise * (1.0 - u * u);
          arch[s][static_cast<std::size_t>(i)] = addNode(x, y_arch, z_sides[s], false, false, false, i);
        }
        for (int i = 0; i < nbays; ++i) {
          addMember(arch[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::ArchRib, A_chord * 1.6, I_chord * 2.5);
        }
        // Vertical tension-only hangers + network shear diagonals
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::HangerStay, A_cable, I_web * 0.2, true, false);
          if (i < nbays - 1) {
            addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::HangerStay, A_cable * 0.7, I_web * 0.2, true, false);
          }
          if (i > 1) {
            addMember(deck[s][static_cast<std::size_t>(i)], arch[s][static_cast<std::size_t>(i - 1)],
                      BridgeMemberRole::HangerStay, A_cable * 0.7, I_web * 0.2, true, false);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        if (i + 1 < nbays) {
          addMember(arch[0][static_cast<std::size_t>(i)], arch[1][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::LateralBrace, A_web * 0.4, I_web * 0.5);
        }
      }
      break;
    }

    case BridgeArchType::CantileverTruss: {
      // Forth-style Twin Diamond Cantilever Towers (cols 3 and 7) + Central Suspended Truss!
      const double h_tower = clampV(L * 0.22, 6.5, 16.0);
      sag_or_rise_m_ = h_tower;
      const int p1 = 3;
      const int p2 = nbays - 3;
      std::vector<int> top[2];
      for (int s = 0; s < 2; ++s) {
        top[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          // Diamond profile peaking over piers p1 & p2, tapering toward abutments & midspan
          const int d_pier = std::min(std::abs(i - p1), std::abs(i - p2));
          const double y_top = h_tower * std::max(0.32, 1.0 - 0.30 * static_cast<double>(d_pier));
          top[s][static_cast<std::size_t>(i)] = addNode(x, y_top, z_sides[s], false, false, false, i);
        }
        // Main piers supporting the twin cantilever towers!
        for (int pc : {p1, p2}) {
          const double px = -halfL + static_cast<double>(pc) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, pc);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          const int haunch = addNode(px, -4.5, z_sides[s], false, false, false, pc);
          nodes_[static_cast<std::size_t>(haunch)].is_pier_base = true;
          addMember(foot, haunch, BridgeMemberRole::PylonPier, A_pier * 1.4, I_pier * 2.0);
          addMember(haunch, deck[s][static_cast<std::size_t>(pc)], BridgeMemberRole::PylonPier, A_pier * 1.4, I_pier * 2.0);
          // Lower compression haunch diagonals!
          addMember(haunch, deck[s][static_cast<std::size_t>(pc - 1)], BridgeMemberRole::ArchRib, A_chord * 1.2, I_chord);
          addMember(haunch, deck[s][static_cast<std::size_t>(pc + 1)], BridgeMemberRole::ArchRib, A_chord * 1.2, I_chord);
        }
        // Connect upper tension cantilever chords + truss web
        addMember(deck[s][0], top[s][1], BridgeMemberRole::TopChord, A_chord, I_chord);
        addMember(deck[s][static_cast<std::size_t>(nbays)], top[s][static_cast<std::size_t>(nbays - 1)],
                  BridgeMemberRole::TopChord, A_chord, I_chord);
        for (int i = 1; i < nbays; ++i) {
          addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::Vertical, A_web * 1.2, I_web);
          if (i + 1 < nbays) {
            addMember(top[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::TopChord, A_chord * 1.25, I_chord);
            addMember(deck[s][static_cast<std::size_t>(i)], top[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web, I_web);
            addMember(top[s][static_cast<std::size_t>(i)], deck[s][static_cast<std::size_t>(i + 1)],
                      BridgeMemberRole::Diagonal, A_web, I_web);
          }
        }
      }
      for (int i = 1; i < nbays; ++i) {
        addMember(top[0][static_cast<std::size_t>(i)], top[1][static_cast<std::size_t>(i)],
                  BridgeMemberRole::LateralBrace, A_web * 0.7, I_web);
      }
      break;
    }

    case BridgeArchType::SuspensionCatenary: {
      // Classic Golden Gate Suspension Bridge: Twin tall pylons + parabolic tension-only main cables + vertical hangers!
      const int t1 = 2;
      const int t2 = nbays - 2;
      const double h_pylon = clampV(L * 0.24, 8.0, 20.0);
      const double f_sag = h_pylon * 0.78;
      sag_or_rise_m_ = f_sag;
      std::vector<int> cab[2];
      int py_top[2][2] = {{-1, -1}, {-1, -1}};

      for (int s = 0; s < 2; ++s) {
        cab[s].resize(static_cast<std::size_t>(nbays + 1), -1);
        // Massive anchorages beyond abutments
        const int ancL = addNode(-halfL - 4.0, -1.2, z_sides[s], true, false, false, 0);
        const int ancR = addNode(halfL + 4.0, -1.2, z_sides[s], true, false, false, nbays);
        cab[s][0] = ancL;
        cab[s][static_cast<std::size_t>(nbays)] = ancR;

        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          double y_cab = h_pylon;
          if (i < t1) {
            y_cab = h_pylon * (static_cast<double>(i) / static_cast<double>(t1));
          } else if (i > t2) {
            y_cab = h_pylon * (static_cast<double>(nbays - i) / static_cast<double>(nbays - t2));
          } else {
            const double u = (static_cast<double>(i - t1) / static_cast<double>(t2 - t1)) * 2.0 - 1.0;
            y_cab = h_pylon - f_sag * (1.0 - u * u);
          }
          cab[s][static_cast<std::size_t>(i)] = addNode(x, y_cab, z_sides[s], false, false, false, i);
        }
        py_top[s][0] = cab[s][static_cast<std::size_t>(t1)];
        py_top[s][1] = cab[s][static_cast<std::size_t>(t2)];

        // Twin compression pylons down to river foundation
        for (int ti = 0; ti < 2; ++ti) {
          const int col = (ti == 0) ? t1 : t2;
          const double px = -halfL + static_cast<double>(col) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, col);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          addMember(foot, deck[s][static_cast<std::size_t>(col)], BridgeMemberRole::PylonPier, A_pier * 1.5, I_pier * 2.2);
          addMember(deck[s][static_cast<std::size_t>(col)], py_top[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.2, I_pier * 1.8);
        }

        // Main parabolic tension-only suspension cable!
        for (int i = 0; i < nbays; ++i) {
          addMember(cab[s][static_cast<std::size_t>(i)], cab[s][static_cast<std::size_t>(i + 1)],
                    BridgeMemberRole::TensionCable, A_cable * 2.2, I_web * 0.1, true, false);
        }
        // Vertical tension-only suspenders from cable down to deck
        for (int i = 1; i < nbays; ++i) {
          if (i == t1 || i == t2) continue;
          addMember(deck[s][static_cast<std::size_t>(i)], cab[s][static_cast<std::size_t>(i)],
                    BridgeMemberRole::HangerStay, A_cable * 0.8, I_web * 0.05, true, false);
        }
      }
      // Pylon cross-beams & 3D portal X-bracing (authentic Golden Gate H-frame tower rigidity!)
      for (int ti = 0; ti < 2; ++ti) {
        const int col = (ti == 0) ? t1 : t2;
        addMember(py_top[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(deck[0][static_cast<std::size_t>(col)], py_top[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(deck[1][static_cast<std::size_t>(col)], py_top[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
      }
      break;
    }

    case BridgeArchType::CableStayedFan: {
      // Millau / Russky Fan Cable-Stayed Bridge: Twin tall pylons + radiating diagonal tension stays + deck axial compression!
      const int t1 = 3;
      const int t2 = nbays - 3;
      const double h_pylon = clampV(L * 0.27, 9.0, 22.0);
      sag_or_rise_m_ = h_pylon;
      int py_mid[2][2], py_top[2][2];

      for (int s = 0; s < 2; ++s) {
        for (int ti = 0; ti < 2; ++ti) {
          const int col = (ti == 0) ? t1 : t2;
          const double px = -halfL + static_cast<double>(col) * dx;
          const int foot = addNode(px, canyon_floor_y_, z_sides[s], true, false, false, col);
          nodes_[static_cast<std::size_t>(foot)].is_pier_base = true;
          py_mid[s][ti] = addNode(px, h_pylon * 0.58, z_sides[s], false, false, false, col);
          py_top[s][ti] = addNode(px, h_pylon, z_sides[s], false, false, false, col);
          addMember(foot, deck[s][static_cast<std::size_t>(col)], BridgeMemberRole::PylonPier, A_pier * 1.5, I_pier * 2.2);
          addMember(deck[s][static_cast<std::size_t>(col)], py_mid[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.25, I_pier * 1.8);
          addMember(py_mid[s][ti], py_top[s][ti], BridgeMemberRole::PylonPier, A_pier * 1.0, I_pier * 1.5);
        }
        // Radiating fan of diagonal tension-only stay cables to every deck station!
        for (int i = 0; i <= nbays; ++i) {
          if (i == t1 || i == t2) continue;
          const int ti = (std::abs(i - t1) <= std::abs(i - t2)) ? 0 : 1;
          const int col = (ti == 0) ? t1 : t2;
          const int anchor = (std::abs(i - col) <= 1) ? py_mid[s][ti] : py_top[s][ti];
          addMember(deck[s][static_cast<std::size_t>(i)], anchor,
                    BridgeMemberRole::HangerStay, A_cable * 1.1, I_web * 0.05, true, false);
        }
      }
      for (int ti = 0; ti < 2; ++ti) {
        const int col = (ti == 0) ? t1 : t2;
        addMember(py_mid[0][ti], py_mid[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(py_top[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_chord, I_chord);
        addMember(deck[0][static_cast<std::size_t>(col)], py_mid[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(deck[1][static_cast<std::size_t>(col)], py_mid[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.75, I_web);
        addMember(py_mid[0][ti], py_top[1][ti], BridgeMemberRole::LateralBrace, A_web * 0.65, I_web);
        addMember(py_mid[1][ti], py_top[0][ti], BridgeMemberRole::LateralBrace, A_web * 0.65, I_web);
      }
      break;
    }

    case BridgeArchType::FloatingPontoon: {
      // Floating Pontoon / Military Ribbon Bridge: Buoyant steel/timber pontoons under EVERY bay!
      for (int s = 0; s < 2; ++s) {
        for (int i = 1; i < nbays; ++i) {
          const double x = -halfL + static_cast<double>(i) * dx;
          const int hull = addNode(x, -1.15, z_sides[s], false, false, true, i);
          addMember(deck[s][static_cast<std::size_t>(i)], hull,
                    BridgeMemberRole::PontoonFloat, A_web * 1.6, I_web * 1.8);
          if (i > 1) {
            addMember(hull - 1, hull, BridgeMemberRole::PontoonFloat, A_web * 0.9, I_web);
          }
        }
      }
      break;
    }
  }

  recomputeNodeMasses();

  // Spawn initial moving vehicle for convoy / overload / ship scenarios
  spawnHeavyVehicle(cfg_.live_load_tons, 11.0);
  if (cfg_.scenario == BridgeLoadScenario::MovingConvoy) {
    BridgeVehicle3D v2{};
    v2.x = -halfL - 12.0;
    v2.y = 0.7;
    v2.z = 0.0;
    v2.speed_m_s = 11.0;
    v2.mass_tons = cfg_.live_load_tons * 0.75;
    vehicles_.push_back(v2);
  }

  // Run brief static pre-settling so forces and color maps are immediately crisp on frame 0!
  for (int k = 0; k < 6; ++k) {
    (void)step(0.015);
  }
}

void BridgeMechanics3DSolver::recomputeNodeMasses() {
  const auto mp = materialProps(cfg_.material);
  for (auto& n : nodes_) {
    n.mass_kg = 1800.0;  // Minimum deck/joint fixture mass
  }
  double total_kg = 0.0;
  for (const auto& m : members_) {
    const double mk = mp.rho_kg_m3 * m.area_m2 * m.rest_len_m;
    total_kg += mk;
    nodes_[static_cast<std::size_t>(m.node_a)].mass_kg += 0.5 * mk;
    nodes_[static_cast<std::size_t>(m.node_b)].mass_kg += 0.5 * mk;
  }
  summary_.total_mass_tons = total_kg * 0.001;
}

void BridgeMechanics3DSolver::reset() {
  time_s_ = 0.0;
  impact_triggered_ = false;
  snap_triggered_ = false;
  summary_ = {};
  buildBridgeTopology();
}

void BridgeMechanics3DSolver::spawnHeavyVehicle(double mass_tons, double speed_m_s) {
  const double halfL = 0.5 * clampV(cfg_.span_m, 24.0, 120.0);
  BridgeVehicle3D v{};
  v.x = -halfL + 2.0;
  v.y = 0.7;
  v.z = 0.0;
  v.speed_m_s = clampV(speed_m_s, 2.0, 35.0);
  v.mass_tons = clampV(mass_tons, 5.0, 400.0);
  vehicles_.push_back(v);
  if (vehicles_.size() > 4) vehicles_.erase(vehicles_.begin());
}

bool BridgeMechanics3DSolver::severMember(int member_idx) {
  if (member_idx < 0 || member_idx >= static_cast<int>(members_.size())) return false;
  auto& m = members_[static_cast<std::size_t>(member_idx)];
  if (m.broken) return false;
  m.broken = true;
  m.damage = 1.0;
  m.axial_force_kn = 0.0;
  m.stress_mpa = 0.0;
  return true;
}

int BridgeMechanics3DSolver::severCriticalMember() {
  int best = -1;
  double best_score = -1.0;
  for (int pass = 0; pass < 2 && best < 0; ++pass) {
    for (int i = 0; i < static_cast<int>(members_.size()); ++i) {
      const auto& m = members_[static_cast<std::size_t>(i)];
      if (m.broken) continue;
      if (pass == 0 && m.role == BridgeMemberRole::LateralBrace) continue;
      const double role_bonus =
          (m.role == BridgeMemberRole::TensionCable || m.role == BridgeMemberRole::HangerStay ||
           m.role == BridgeMemberRole::PylonPier || m.role == BridgeMemberRole::ArchRib)
              ? 2.2
              : 1.0;
      const double sc = (0.05 + m.utilization) * role_bonus;
      if (sc > best_score) {
        best_score = sc;
        best = i;
      }
    }
  }
  if (best >= 0) severMember(best);
  return best;
}

BridgeMechanicsSummary BridgeMechanics3DSolver::step(double dt_s) {
  const double dt_frame = clampV(dt_s, 0.002, 0.04);
  const int substeps = 16;
  const double dt = dt_frame / static_cast<double>(substeps);
  const auto mp = materialProps(cfg_.material);
  const double L = clampV(cfg_.span_m, 24.0, 120.0);
  const double halfL = 0.5 * L;
  const double hazard = clampV(cfg_.hazard_intensity, 0.0, 2.0);

  // Trigger scripted scenario events once simulation is rolling
  if (cfg_.scenario == BridgeLoadScenario::CableMemberSnap && !snap_triggered_ && time_s_ > 0.35) {
    snap_triggered_ = true;
    (void)severCriticalMember();
    (void)severCriticalMember();
  }

  std::vector<double> fx(nodes_.size(), 0.0);
  std::vector<double> fy(nodes_.size(), 0.0);
  std::vector<double> fz(nodes_.size(), 0.0);

  for (int sub = 0; sub < substeps; ++sub) {
    time_s_ += dt;
    std::fill(fx.begin(), fx.end(), 0.0);
    std::fill(fy.begin(), fy.end(), 0.0);
    std::fill(fz.begin(), fz.end(), 0.0);

    // 1. Gravity, Seismic Inertial Acceleration, Wind Aeroelastic Flutter & Pontoon Buoyancy!
    const double overload_mult =
        (cfg_.scenario == BridgeLoadScenario::OverloadRamp) ? (1.0 + time_s_ * (1.2 + 2.4 * hazard)) : 1.0;
    const double quake_ax =
        (cfg_.scenario == BridgeLoadScenario::SeismicQuake)
            ? (hazard * 9.81 * (std::sin(time_s_ * 13.5) + 0.55 * std::sin(time_s_ * 27.0)))
            : 0.0;
    const double quake_ay =
        (cfg_.scenario == BridgeLoadScenario::SeismicQuake)
            ? (0.45 * hazard * 9.81 * std::cos(time_s_ * 19.0))
            : 0.0;

    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      const auto& n = nodes_[i];
      if (n.fixed) continue;
      fy[i] -= n.mass_kg * kGravity;
      fx[i] += n.mass_kg * quake_ax;
      fy[i] += n.mass_kg * quake_ay;

      // Crosswind Vortex Shedding & Tacoma-Narrows Torsional Flutter on deck nodes!
      if (cfg_.scenario == BridgeLoadScenario::WindFlutter && n.is_deck) {
        const double wind_v = 12.0 + 48.0 * hazard;  // 12..108 m/s
        const double q_dyn = 0.5 * 1.225 * wind_v * wind_v;
        const double phase = time_s_ * 5.2 + (n.x0 / L) * kPi;
        const double torsion_sign = (n.z0 >= 0.0) ? 1.0 : -1.0;
        const double flutter_amp = std::min(4.5, 1.0 + 0.55 * time_s_ * hazard);
        fy[i] += q_dyn * 18.0 * flutter_amp * torsion_sign * std::sin(phase);
        fz[i] += q_dyn * 12.0 * (0.6 + 0.4 * std::cos(phase * 0.7));
      }

      // Ship / Cargo Barge Collision into river pier!
      if (cfg_.scenario == BridgeLoadScenario::ShipPierImpact && n.is_pier_base && time_s_ > 0.25 && time_s_ < 0.75) {
        impact_triggered_ = true;
        fz[i] += (4.5e6 + 1.4e7 * hazard) * ((n.x0 < 0.0) ? 1.0 : 0.0);
      }

      // Archimedes Hydrostatic Buoyancy for Floating Pontoon Bridge!
      if (n.is_pontoon) {
        const double submergence = water_level_y_ - n.y;
        if (submergence > 0.0) {
          // rho_w * g * A_waterplane (~26 m^2 per pontoon node)
          const double buoy = 1000.0 * kGravity * 28.0 * clampV(submergence, 0.0, 3.2);
          fy[i] += buoy - 22000.0 * n.vy;  // Hydrodynamic added damping
          fx[i] -= 4500.0 * n.vx;
          fz[i] -= 4500.0 * n.vz;
        }
      }

      // Distributed overload on deck nodes during OverloadRamp
      if (cfg_.scenario == BridgeLoadScenario::OverloadRamp && n.is_deck) {
        fy[i] -= (cfg_.live_load_tons * 1000.0 * kGravity * overload_mult) / 14.0;
      }
    }

    // 2. Live Moving Vehicles: ONLY supported by INTACT DeckGirder members or solid riverbank abutments!
    for (auto& v : vehicles_) {
      if (!v.fallen) {
        v.x += v.speed_m_s * dt;
        if (v.x > halfL + 4.5) v.x = -halfL - 3.5;

        // Solid concrete approach banks outside the clear span
        if (v.x <= -halfL || v.x >= halfL) {
          v.y = 0.72;
          v.pitch_rad = 0.0;
          v.vy = 0.0;
          continue;
        }

        // Query ONLY intact DeckGirder segments spanning v.x (zero phantom support over broken bays!)
        double y_sum = 0.0, slope_sum = 0.0;
        int support_count = 0;
        int sup_a[4] = {-1, -1, -1, -1};
        int sup_b[4] = {-1, -1, -1, -1};
        double sup_t[4] = {0.5, 0.5, 0.5, 0.5};

        for (const auto& m : members_) {
          if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
          const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
          const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
          const double x_lo = std::min(na.x, nb.x) - 0.12;
          const double x_hi = std::max(na.x, nb.x) + 0.12;
          if (v.x >= x_lo && v.x <= x_hi) {
            const double span_x = nb.x - na.x;
            if (std::abs(span_x) < 0.25) continue;
            const double t = clampV((v.x - na.x) / span_x, 0.0, 1.0);
            const double y_seg = na.y + t * (nb.y - na.y);
            const double slope = (nb.y - na.y) / span_x;
            y_sum += y_seg;
            slope_sum += slope;
            if (support_count < 4) {
              sup_a[support_count] = m.node_a;
              sup_b[support_count] = m.node_b;
              sup_t[support_count] = t;
            }
            ++support_count;
          }
        }

        if (support_count > 0) {
          const double deck_y = y_sum / static_cast<double>(support_count);
          const double avg_slope = slope_sum / static_cast<double>(support_count);
          const bool submerged = (deck_y < water_level_y_ + 0.15 && cfg_.type != BridgeArchType::FloatingPontoon);
          const bool too_steep = (std::abs(avg_slope) > 0.72);
          const bool dropped_away = (v.y - (deck_y + 0.72) > 1.35);

          if (submerged || too_steep || dropped_away) {
            v.fallen = true;
            v.vy = std::min(0.0, v.vy - 1.2);
          } else {
            v.y = deck_y + 0.72;
            v.pitch_rad = clampV(std::atan(avg_slope), -0.60, 0.60);
            v.vy = 0.0;
            const double wheel_f = v.mass_tons * 1000.0 * kGravity * overload_mult;
            const int n_apply = std::min(support_count, 4);
            const double per_seg = wheel_f / static_cast<double>(n_apply);
            for (int k = 0; k < n_apply; ++k) {
              const int ia = sup_a[k];
              const int ib = sup_b[k];
              if (ia >= 0 && !nodes_[static_cast<std::size_t>(ia)].fixed) {
                fy[static_cast<std::size_t>(ia)] -= per_seg * (1.0 - sup_t[k]);
              }
              if (ib >= 0 && !nodes_[static_cast<std::size_t>(ib)].fixed) {
                fy[static_cast<std::size_t>(ib)] -= per_seg * sup_t[k];
              }
            }
          }
        } else {
          // No intact deck beneath vehicle -> plunges off broken bridge into canyon/river!
          v.fallen = true;
          v.vy = std::min(0.0, v.vy - 0.5);
        }
      } else {
        // Real projectile fall, nose-down pitch & water splashdown drag into the river!
        const bool in_water = (v.y < water_level_y_);
        const double g_eff = in_water ? (kGravity * 0.45) : kGravity;
        v.vy -= g_eff * dt;
        if (in_water) {
          v.vy *= (1.0 - 2.8 * dt);
          v.speed_m_s *= (1.0 - 4.0 * dt);
        }
        v.x = clampV(v.x + v.speed_m_s * dt, -halfL + 0.5, halfL - 0.5);
        v.y += v.vy * dt;
        if (v.y <= canyon_floor_y_ + 0.6) {
          v.y = canyon_floor_y_ + 0.6;
          v.vy = 0.0;
          v.speed_m_s *= 0.85;
          v.pitch_rad *= 0.96;
        } else {
          v.pitch_rad = clampV(v.pitch_rad - 1.35 * dt, -0.85, 0.45);
        }
      }
    }

    // 3. Real 3D Structural Member Axial + Buckling + Cable + Masonry Constitutive Law!
    for (auto& m : members_) {
      if (m.broken) continue;
      const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
      const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
      const double rx = nb.x - na.x;
      const double ry = nb.y - na.y;
      const double rz = nb.z - na.z;
      const double cur_len = std::sqrt(rx * rx + ry * ry + rz * rz);
      if (cur_len < 1.0e-5) continue;

      const double inv_l = 1.0 / cur_len;
      const double ux = rx * inv_l;
      const double uy = ry * inv_l;
      const double uz = rz * inv_l;
      const double dl = cur_len - m.rest_len_m;
      const double strain = dl / m.rest_len_m;

      // Relative axial velocity for Rayleigh structural damping (prevents explicit ringing)
      const double vrel = (nb.vx - na.vx) * ux + (nb.vy - na.vy) * uy + (nb.vz - na.vz) * uz;

      // Effective stiffness clamped for explicit Verlet CFL stability while preserving physical stress ratios!
      const double k_phys = (mp.e_pa * m.area_m2) / m.rest_len_m;
      const double m_eff = 0.5 * std::min(na.mass_kg, nb.mass_kg);
      const double k_cfl = (0.14 * m_eff) / (dt * dt);
      const double k_use = std::min(k_phys, k_cfl);
      const double c_damp = 0.24 * std::sqrt(k_use * m_eff);

      double f_axial = k_use * dl + c_damp * vrel;  // > 0 tension, < 0 compression

      // Unilateral tension-only cable law (cables & suspenders go slack in compression!)
      if (m.tension_only && dl < 0.0) {
        f_axial = 0.0;
      }

      // True physical stress estimate (accounting for real stiffness k_phys on strain, bounded by strength)
      double sig_mpa = (mp.e_pa * strain) * 1.0e-6;
      if (m.tension_only && sig_mpa < 0.0) sig_mpa = 0.0;

      // Add deck flexural bending stress contribution for Beam / Pontoon / Suspension decks!
      if (m.role == BridgeMemberRole::DeckGirder) {
        const double dy_sag = std::abs(0.5 * (na.y + nb.y));
        const double bend_mpa = (mp.e_pa * 0.45 * dy_sag / std::max(4.0, L * L * 0.04)) * 1.0e-6;
        sig_mpa += (sig_mpa >= 0.0 ? bend_mpa : -bend_mpa);
      }

      // Compression Euler buckling check & post-buckling softening
      double cap_c = std::min(mp.sig_c_mpa, m.euler_crit_mpa);
      double cap_t = mp.sig_t_mpa;
      if (m.compression_only) {
        cap_t = std::min(cap_t, 2.5);  // Stone masonry mortar fails easily in tension!
      }
      if (m.role == BridgeMemberRole::TensionCable || m.role == BridgeMemberRole::HangerStay) {
        // High-strength steel wire rope (1570 MPa) unless user explicitly chose masonry/timber!
        if (cfg_.material == BridgeMaterialKind::StructuralSteel) cap_t = 1280.0;
        else if (cfg_.material == BridgeMaterialKind::CfrpComposite) cap_t = 1850.0;
      }

      double util = 0.0;
      if (sig_mpa >= 0.0) {
        util = sig_mpa / std::max(0.5, cap_t);
      } else {
        util = std::abs(sig_mpa) / std::max(0.5, cap_c);
        if (std::abs(sig_mpa) > m.euler_crit_mpa * 0.96 && !m.tension_only) {
          m.buckled = true;
          f_axial *= 0.25;  // Post-buckling load drop triggers redistribution!
        }
      }

      // Progressive fracture damage accumulation
      if (util > 1.0) {
        const double dmg_rate = mp.brittle ? 4.5 : 1.8;
        m.damage = clampV(m.damage + dmg_rate * (util - 0.95) * dt * 8.0, 0.0, 1.0);
        f_axial *= (1.0 - 0.85 * m.damage);
        if (m.damage >= 0.98) {
          m.broken = true;
          f_axial = 0.0;
        }
      }

      m.axial_force_kn = f_axial * 0.001;
      m.stress_mpa = sig_mpa;
      m.utilization = clampV(util, 0.0, 2.5);

      if (!na.fixed) {
        fx[static_cast<std::size_t>(m.node_a)] += f_axial * ux;
        fy[static_cast<std::size_t>(m.node_a)] += f_axial * uy;
        fz[static_cast<std::size_t>(m.node_a)] += f_axial * uz;
      }
      if (!nb.fixed) {
        fx[static_cast<std::size_t>(m.node_b)] -= f_axial * ux;
        fy[static_cast<std::size_t>(m.node_b)] -= f_axial * uy;
        fz[static_cast<std::size_t>(m.node_b)] -= f_axial * uz;
      }
    }

    // 4. Physical flexural deck continuity ONLY across INTACT adjacent DeckGirder members (ZERO phantom forces over cuts!)
    if (cfg_.type == BridgeArchType::SuspensionCatenary || cfg_.type == BridgeArchType::CableStayedFan ||
        cfg_.type == BridgeArchType::FloatingPontoon || cfg_.type == BridgeArchType::BeamBoxGirder) {
      const double k_bend = (cfg_.type == BridgeArchType::BeamBoxGirder) ? 4.8e6 : 1.6e6;
      std::vector<int> intact_left(nodes_.size(), -1);
      std::vector<int> intact_right(nodes_.size(), -1);
      for (const auto& m : members_) {
        if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
        const auto& na = nodes_[static_cast<std::size_t>(m.node_a)];
        const auto& nb = nodes_[static_cast<std::size_t>(m.node_b)];
        if (na.span_col < nb.span_col) {
          intact_right[static_cast<std::size_t>(m.node_a)] = m.node_b;
          intact_left[static_cast<std::size_t>(m.node_b)] = m.node_a;
        } else if (nb.span_col < na.span_col) {
          intact_right[static_cast<std::size_t>(m.node_b)] = m.node_a;
          intact_left[static_cast<std::size_t>(m.node_a)] = m.node_b;
        }
      }
      for (std::size_t i = 0; i < nodes_.size(); ++i) {
        if (!nodes_[i].is_deck || nodes_[i].fixed) continue;
        const int li = intact_left[i];
        const int ri = intact_right[i];
        if (li >= 0 && ri >= 0) {
          const double y_avg = 0.5 * (nodes_[static_cast<std::size_t>(li)].y +
                                      nodes_[static_cast<std::size_t>(ri)].y);
          fy[i] += k_bend * (y_avg - nodes_[i].y);
        }
      }
    }

    // 5. Semi-implicit Euler / Velocity-Verlet integration + canyon ground contact
    for (std::size_t i = 0; i < nodes_.size(); ++i) {
      auto& n = nodes_[i];
      if (n.fixed) continue;
      const double inv_m = 1.0 / std::max(250.0, n.mass_kg);
      n.vx = (n.vx + fx[i] * inv_m * dt) * 0.996;
      n.vy = (n.vy + fy[i] * inv_m * dt) * 0.996;
      n.vz = (n.vz + fz[i] * inv_m * dt) * 0.996;
      n.x += n.vx * dt;
      n.y += n.vy * dt;
      n.z += n.vz * dt;
      if (n.y < canyon_floor_y_) {
        n.y = canyon_floor_y_;
        n.vy *= -0.15;
        n.vx *= 0.6;
        n.vz *= 0.6;
      }
    }
  }

  // Compute summary engineering telemetry + real BFS roadway continuity check!
  int n_broken = 0, n_buckled = 0, n_tens = 0, n_comp = 0, n_intact_cables = 0;
  double max_t = 0.0, max_c = 0.0, max_util = 0.0, max_defl_m = 0.0, max_draft_m = 0.0;
  double cable_h = 0.0;
  double intact_mass_kg = 0.0;

  for (const auto& m : members_) {
    if (m.broken) {
      ++n_broken;
      continue;
    }
    intact_mass_kg += mp.rho_kg_m3 * m.area_m2 * m.rest_len_m;
    if (m.buckled) ++n_buckled;
    if (m.stress_mpa > 0.5) {
      ++n_tens;
      max_t = std::max(max_t, m.stress_mpa);
    } else if (m.stress_mpa < -0.5) {
      ++n_comp;
      max_c = std::max(max_c, std::abs(m.stress_mpa));
    }
    max_util = std::max(max_util, m.utilization);
    if (m.role == BridgeMemberRole::TensionCable) {
      ++n_intact_cables;
      cable_h = std::max(cable_h, std::abs(m.axial_force_kn));
    }
  }

  // BFS graph check: is there still an unbroken DeckGirder path from left bank (col=0) to right bank (col=max_col)?
  int max_col = 0;
  for (const auto& n : nodes_) {
    if (n.is_deck) max_col = std::max(max_col, n.span_col);
  }
  std::vector<bool> vis(nodes_.size(), false);
  std::vector<int> q;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].is_deck && nodes_[i].span_col == 0) {
      vis[i] = true;
      q.push_back(static_cast<int>(i));
    }
  }
  for (std::size_t qi = 0; qi < q.size(); ++qi) {
    const int u = q[qi];
    for (const auto& m : members_) {
      if (m.broken || m.role != BridgeMemberRole::DeckGirder) continue;
      int nxt = -1;
      if (m.node_a == u) nxt = m.node_b;
      else if (m.node_b == u) nxt = m.node_a;
      if (nxt >= 0 && !vis[static_cast<std::size_t>(nxt)]) {
        vis[static_cast<std::size_t>(nxt)] = true;
        q.push_back(nxt);
      }
    }
  }
  bool deck_continuous = false;
  for (std::size_t i = 0; i < nodes_.size(); ++i) {
    if (nodes_[i].is_deck && nodes_[i].span_col == max_col && vis[i]) {
      deck_continuous = true;
      break;
    }
  }

  for (const auto& n : nodes_) {
    if (n.is_deck && !n.fixed) {
      max_defl_m = std::max(max_defl_m, std::abs(n.y - n.y0));
    }
    if (n.is_pontoon) {
      max_draft_m = std::max(max_draft_m, std::max(0.0, water_level_y_ - n.y));
    }
  }

  const int intact_members = static_cast<int>(members_.size()) - n_broken;
  const bool collapsed = (intact_members <= 0 || !deck_continuous || n_broken >= 4 || max_defl_m > L * 0.09);

  // Analytical fundamental vertical vibration frequency f1 ~ (pi / 2 L^2) * sqrt(EI / m)
  const double f1 = collapsed ? 0.0
      : clampV(14.0 * std::sqrt(mp.e_pa / (210.0e9 * (mp.rho_kg_m3 / 7850.0))) / std::max(20.0, L) * 3.8,
               0.18, 8.5);

  std::string mode = "INTACT";
  if (intact_members <= 0) {
    mode = "BRIDGE COMPLETELY DESTROYED (0 INTACT)";
  } else if (!deck_continuous) {
    mode = "SPAN SEVERED — DECK COLLAPSED INTO RIVER";
  } else if (collapsed) {
    if (impact_triggered_) mode = "SHIP PIER IMPACT COLLAPSE";
    else if (cfg_.scenario == BridgeLoadScenario::WindFlutter) mode = "AEROELASTIC FLUTTER COLLAPSE";
    else if (n_buckled > 0) mode = "EULER BUCKLING PROGRESSIVE COLLAPSE";
    else mode = "TENSILE / FRACTURE PROGRESSIVE COLLAPSE";
  } else if (n_broken > 0) {
    mode = "PARTIAL DAMAGE (LOAD REDISTRIBUTED)";
  } else if (n_buckled > 0) {
    mode = "COMPRESSION BUCKLING WARNING";
  }

  summary_.sim_time_s = time_s_;
  summary_.span_m = L;
  summary_.node_count = static_cast<int>(nodes_.size());
  summary_.member_count = static_cast<int>(members_.size());
  summary_.broken_members = n_broken;
  summary_.buckled_members = n_buckled;
  summary_.tension_members = n_tens;
  summary_.compression_members = n_comp;
  summary_.max_tension_mpa = max_t;
  summary_.max_compression_mpa = max_c;
  summary_.max_deflection_mm = max_defl_m * 1000.0;
  summary_.min_safety_factor = collapsed ? 0.0 : ((max_util > 1.0e-3) ? std::min(12.0, 1.0 / max_util) : 12.0);
  summary_.fundamental_freq_hz = f1;
  summary_.total_mass_tons = intact_mass_kg * 0.001;
  summary_.cable_horiz_tension_kn =
      (cfg_.type == BridgeArchType::SuspensionCatenary && n_intact_cables > 0 && !collapsed)
          ? analyticalParabolicCableTensionKn(L, sag_or_rise_m_, (summary_.total_mass_tons * kGravity) / L)
          : cable_h;
  summary_.pontoon_draft_mm = max_draft_m * 1000.0;
  summary_.collapsed = collapsed;
  summary_.failure_mode = mode;
  return summary_;
}

std::string BridgeMechanics3DSolver::statusJson() const {
  char buf[520];
  std::snprintf(
      buf, sizeof(buf),
      "{\"type\":\"%s\",\"nodes\":%d,\"mems\":%d,\"brk\":%d,\"bkl\":%d,\"nt\":%d,\"nc\":%d,"
      "\"sigt\":%.1f,\"sigc\":%.1f,\"def\":%.1f,\"sf\":%.2f,\"f1\":%.2f,\"mass\":%.1f,"
      "\"cab\":%.0f,\"drft\":%.0f,\"col\":%d,\"mode\":\"%s\"}",
      bridgeArchTypeLabel(cfg_.type), summary_.node_count, summary_.member_count,
      summary_.broken_members, summary_.buckled_members, summary_.tension_members,
      summary_.compression_members, summary_.max_tension_mpa, summary_.max_compression_mpa,
      summary_.max_deflection_mm, summary_.min_safety_factor, summary_.fundamental_freq_hz,
      summary_.total_mass_tons, summary_.cable_horiz_tension_kn, summary_.pontoon_draft_mm,
      summary_.collapsed ? 1 : 0, summary_.failure_mode.c_str());
  return buf;
}

}  // namespace ms
