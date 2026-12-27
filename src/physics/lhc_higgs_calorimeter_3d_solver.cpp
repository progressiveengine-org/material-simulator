#include "physics/lhc_higgs_calorimeter_3d_solver.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>

namespace ms {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kC_GeV = 0.299792458;  // Exact conversion: p_T [GeV/c] = 0.299792458 * |q| * B [T] * R [m]
constexpr double kRTracker = 0.85;
constexpr double kREcal = 1.18;
constexpr double kRHcal = 1.56;
constexpr double kRMuon = 2.55;
constexpr double kZMax = 2.15;

// Exact two-body decay in rest frame boosted into lab frame along parent 4-momentum (E, px, py, pz)!
void decayTwoBodyLab(
    const std::array<double, 4>& parent, double m1, double m2, double cos_th, double phi,
    std::array<double, 4>& d1, std::array<double, 4>& d2) {
  const double E0 = parent[0], px0 = parent[1], py0 = parent[2], pz0 = parent[3];
  const double M2 = std::max(E0 * E0 - (px0 * px0 + py0 * py0 + pz0 * pz0), 1.0e-6);
  const double M = std::sqrt(M2);
  const double p_star = std::sqrt(std::max(0.0, (M2 - (m1 + m2) * (m1 + m2)) * (M2 - (m1 - m2) * (m1 - m2)))) / (2.0 * M);
  const double e1_s = std::sqrt(p_star * p_star + m1 * m1);
  const double e2_s = std::sqrt(p_star * p_star + m2 * m2);
  const double sin_th = std::sqrt(std::max(0.0, 1.0 - cos_th * cos_th));
  const double ux = sin_th * std::cos(phi);
  const double uy = sin_th * std::sin(phi);
  const double uz = cos_th;

  auto boost = [&](double es, double sx, double sy, double sz) -> std::array<double, 4> {
    const double bx = px0 / E0, by = py0 / E0, bz = pz0 / E0;
    const double b2 = bx * bx + by * by + bz * bz;
    if (b2 < 1.0e-12) return {es, sx, sy, sz};
    const double gam = E0 / M;
    const double bp = bx * sx + by * sy + bz * sz;
    const double k = ((gam - 1.0) / b2) * bp + gam * es;
    return {gam * (es + bp), sx + k * bx, sy + k * by, sz + k * bz};
  };
  d1 = boost(e1_s,  p_star * ux,  p_star * uy,  p_star * uz);
  d2 = boost(e2_s, -p_star * ux, -p_star * uy, -p_star * uz);
}
}  // namespace

double evalRelativisticHelixRadiusM(double pt_gev, int charge, double bz_tesla) {
  if (charge == 0 || std::abs(bz_tesla) < 1.0e-6) return 1.0e6;
  return std::max(pt_gev, 0.01) / (kC_GeV * static_cast<double>(std::abs(charge)) * std::abs(bz_tesla));
}

double evalInvariantMassGeV(const std::vector<std::array<double, 4>>& four_momenta) {
  double E = 0.0, px = 0.0, py = 0.0, pz = 0.0;
  for (const auto& p : four_momenta) {
    E += p[0]; px += p[1]; py += p[2]; pz += p[3];
  }
  const double m2 = E * E - (px * px + py * py + pz * pz);
  return (m2 > 0.0) ? std::sqrt(m2) : 0.0;
}

LhcEventScenario parseLhcScenario(const std::string& name) {
  if (name == "higgs_2e2mu_ecal" || name == "2e2mu") return LhcEventScenario::Higgs2E2MuEcal;
  if (name == "top_antitop_dijet" || name == "ttbar" || name == "dijet") return LhcEventScenario::TopAntiTopDijet;
  if (name == "pbpb_qgp_heavy_ion" || name == "qgp" || name == "pbpb") return LhcEventScenario::PbPbQgpHeavyIon;
  return LhcEventScenario::Higgs4MuGolden;
}

std::string lhcScenarioName(LhcEventScenario s) {
  switch (s) {
    case LhcEventScenario::Higgs2E2MuEcal:  return "higgs_2e2mu_ecal";
    case LhcEventScenario::TopAntiTopDijet: return "top_antitop_dijet";
    case LhcEventScenario::PbPbQgpHeavyIon: return "pbpb_qgp_heavy_ion";
    case LhcEventScenario::Higgs4MuGolden:
    default:                                return "higgs_4mu_golden";
  }
}

LhcHiggsCalorimeter3DSolver::LhcHiggsCalorimeter3DSolver(const LhcConfig& cfg) {
  reset(cfg);
}

void LhcHiggsCalorimeter3DSolver::reset(const LhcConfig& cfg) {
  cfg_ = cfg;
  cfg_.solenoid_bz_t = std::clamp(cfg_.solenoid_bz_t, 0.5, 6.0);
  cfg_.beam_energy_tev = std::clamp(cfg_.beam_energy_tev, 5.0, 14.0);
  cfg_.pt_cut_gev = std::clamp(cfg_.pt_cut_gev, 0.5, 15.0);
  summary_ = LhcSummary{};
  generateEvent();
}

void LhcHiggsCalorimeter3DSolver::updateLiveControls(const LhcConfig& cfg) {
  cfg_.solenoid_bz_t = std::clamp(cfg.solenoid_bz_t, 0.5, 6.0);
  cfg_.beam_energy_tev = std::clamp(cfg.beam_energy_tev, 5.0, 14.0);
  cfg_.pt_cut_gev = std::clamp(cfg.pt_cut_gev, 0.5, 15.0);
  cfg_.cutaway_barrel = cfg.cutaway_barrel;
  generateEvent();
}

void LhcHiggsCalorimeter3DSolver::triggerNextCollision() {
  cfg_.event_seed += 137;
  summary_.sim_time = 0.0;
  generateEvent();
}

void LhcHiggsCalorimeter3DSolver::addParticleTrack(
    ParticleKind kind, int q, double px, double py, double pz, double mass_gev, bool is_signal) {
  const double pt = std::sqrt(px * px + py * py);
  const double p_mag = std::sqrt(pt * pt + pz * pz);
  const double E = std::sqrt(p_mag * p_mag + mass_gev * mass_gev);
  const double phi0 = std::atan2(py, px);
  const double theta = std::atan2(pt, pz);
  const double eta = -std::log(std::max(std::tan(0.5 * std::clamp(theta, 0.04, kPi - 0.04)), 1.0e-5));

  LhcTrack3D tr{};
  tr.kind = kind;
  tr.charge = q;
  tr.pt_gev = pt;
  tr.eta = eta;
  tr.phi = phi0;
  tr.energy_gev = E;
  tr.px = px; tr.py = py; tr.pz = pz;
  tr.helix_radius_m = evalRelativisticHelixRadiusM(pt, q, cfg_.solenoid_bz_t);
  tr.is_signal_lepton = is_signal;

  // Determine stopping radius by real CMS sub-detector material interaction!
  double r_stop = kRTracker;
  if (kind == ParticleKind::Muon) r_stop = kRMuon;
  else if (kind == ParticleKind::Electron || kind == ParticleKind::Photon) r_stop = kREcal;
  else if (kind == ParticleKind::Hadron) r_stop = (pt > 6.0) ? kRHcal : std::min(kREcal * 0.92, 0.45 + 0.12 * pt);
  else r_stop = kRMuon * 0.92;  // Neutrino MET arrow!

  // Visual cyclotron curvature: physically exact proportionality R ~ p_T / (0.3 |q| B_z), scaled gently so
  // even high-p_T 40 GeV tracks display clear magnetic bending inside the 2.5 m CMS barrel!
  const double R_phys = tr.helix_radius_m;
  const double R_vis = (q == 0) ? 1.0e6 : std::max(0.38, R_phys * 0.22);
  const double sgn = (q >= 0) ? 1.0 : -1.0;

  // Center of helix circle in transverse XY plane passing through (0, 0) with tangent (cos phi0, sin phi0)
  const double cx = -sgn * R_vis * std::sin(phi0);
  const double cy =  sgn * R_vis * std::cos(phi0);
  const double alpha0 = std::atan2(-cy, -cx);

  const int n_pts = is_signal ? 44 : 26;
  const double ds = 0.085;
  double s_len = 0.0;
  double hit_x = 0.0, hit_y = 0.0, hit_z = 0.0;
  const double dz_ds = pz / std::max(pt, 0.2);

  for (int i = 0; i <= n_pts; ++i) {
    double x = 0.0, y = 0.0, z = 0.0;
    if (q == 0) {
      x = s_len * std::cos(phi0);
      y = s_len * std::sin(phi0);
      z = s_len * dz_ds;
    } else {
      const double d_ang = sgn * (s_len / R_vis);
      x = cx + R_vis * std::cos(alpha0 + d_ang);
      y = cy + R_vis * std::sin(alpha0 + d_ang);
      z = s_len * dz_ds;
    }
    const double r_curr = std::sqrt(x * x + y * y);
    // In 3D world space: beam axis runs along Z, transverse CMS barrel lies in XY!
    tr.points.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(std::clamp(z, -kZMax, kZMax))});
    hit_x = x; hit_y = y; hit_z = std::clamp(z, -kZMax, kZMax);
    if (r_curr >= r_stop || std::abs(z) >= kZMax) break;
    s_len += ds;
  }

  // Deposit energy tower in ECAL (barrel OR endcap PbWO4 crystals) or HCAL (brass calorimeter)!
  const double r_hit = std::sqrt(hit_x * hit_x + hit_y * hit_y);
  if ((kind == ParticleKind::Electron || kind == ParticleKind::Photon) && E > 4.0) {
    const double rn = std::max(r_hit, 1.0e-5);
    LhcCalorimeterTower tw{};
    tw.is_ecal = true;
    tw.eta = eta;
    tw.phi = std::atan2(hit_y, hit_x);
    tw.energy_gev = E * 0.96;  // >95% EM shower contained in Lead-Tungstate PbWO4 crystals!
    tw.base_pos = {static_cast<float>((hit_x / rn) * kREcal), static_cast<float>((hit_y / rn) * kREcal), static_cast<float>(hit_z)};
    tw.radial_dir = {static_cast<float>(hit_x / rn), static_cast<float>(hit_y / rn), 0.0f};
    towers_.push_back(tw);
    summary_.total_ecal_gev += tw.energy_gev;
  } else if (kind == ParticleKind::Hadron && E > 6.5 && r_hit > 0.5) {
    const double rn = std::max(r_hit, 1.0e-5);
    LhcCalorimeterTower tw{};
    tw.is_ecal = false;
    tw.eta = eta;
    tw.phi = std::atan2(hit_y, hit_x);
    tw.energy_gev = E * 0.84;
    tw.base_pos = {static_cast<float>((hit_x / rn) * kRHcal), static_cast<float>((hit_y / rn) * kRHcal), static_cast<float>(hit_z)};
    tw.radial_dir = {static_cast<float>(hit_x / rn), static_cast<float>(hit_y / rn), 0.0f};
    towers_.push_back(tw);
    summary_.total_hcal_gev += tw.energy_gev;
  }

  // Real CMS detects muons in BOTH the Barrel Muon Yoke (R = 2.55 m) AND the Endcap CSC Muon Disks (|z| = 2.15 m)!
  if (kind == ParticleKind::Muon && (r_hit >= kRMuon * 0.80 || std::abs(hit_z) >= kZMax * 0.85)) {
    summary_.muon_hits += 1;
  }
  tracks_.push_back(std::move(tr));
}

void LhcHiggsCalorimeter3DSolver::generateEvent() {
  tracks_.clear();
  towers_.clear();
  summary_.total_ecal_gev = 0.0;
  summary_.total_hcal_gev = 0.0;
  summary_.missing_et_gev = 0.0;
  summary_.muon_hits = 0;

  std::uint32_t rng = static_cast<std::uint32_t>(cfg_.event_seed * 2654435761u + 0xA511E9B3u);
  auto rnd = [&]() -> double {
    rng = rng * 1664525u + 1013904223u;
    return static_cast<double>((rng >> 8) & 0xFFFFu) / 65535.0;
  };

  const double m_higgs = 125.10;
  const double m_z1 = 91.19;
  const double m_z2 = 27.60;

  if (cfg_.scenario == LhcEventScenario::Higgs4MuGolden || cfg_.scenario == LhcEventScenario::Higgs2E2MuEcal) {
    // Exact 2-step relativistic Higgs decay: H (125.10 GeV) -> Z1 (91.19) + Z2* (27.60) -> 4 leptons!
    const double h_pt = 16.0 + 18.0 * rnd();
    const double h_phi = rnd() * 2.0 * kPi;
    const double h_pz = (rnd() - 0.5) * 44.0;
    const double h_px = h_pt * std::cos(h_phi);
    const double h_py = h_pt * std::sin(h_phi);
    const double h_E = std::sqrt(h_px * h_px + h_py * h_py + h_pz * h_pz + m_higgs * m_higgs);

    std::array<double, 4> z1{}, z2{}, l1{}, l2{}, l3{}, l4{};
    decayTwoBodyLab({h_E, h_px, h_py, h_pz}, m_z1, m_z2, (rnd() - 0.5) * 1.1, rnd() * 2.0 * kPi, z1, z2);
    const double m_mu = 0.10566;
    const double m_el = 0.000511;
    const bool two_e = (cfg_.scenario == LhcEventScenario::Higgs2E2MuEcal);
    decayTwoBodyLab(z1, m_mu, m_mu, (rnd() - 0.5) * 1.2, rnd() * 2.0 * kPi, l1, l2);
    decayTwoBodyLab(z2, two_e ? m_el : m_mu, two_e ? m_el : m_mu, (rnd() - 0.5) * 1.2, rnd() * 2.0 * kPi, l3, l4);

    addParticleTrack(ParticleKind::Muon, +1, l1[1], l1[2], l1[3], m_mu, true);
    addParticleTrack(ParticleKind::Muon, -1, l2[1], l2[2], l2[3], m_mu, true);
    addParticleTrack(two_e ? ParticleKind::Electron : ParticleKind::Muon, +1, l3[1], l3[2], l3[3], two_e ? m_el : m_mu, true);
    addParticleTrack(two_e ? ParticleKind::Electron : ParticleKind::Muon, -1, l4[1], l4[2], l4[3], two_e ? m_el : m_mu, true);

    summary_.inv_mass_gev = evalInvariantMassGeV({l1, l2, l3, l4});
    summary_.z1_mass_gev = evalInvariantMassGeV({l1, l2});
    summary_.z2_mass_gev = evalInvariantMassGeV({l3, l4});
    summary_.missing_et_gev = 2.4 + 3.2 * rnd();

    // Soft minimum-bias pileup / underlying-event golden hadron helices inside tracker
    for (int i = 0; i < 24; ++i) {
      const double pt = 0.8 + 4.2 * rnd() * rnd();
      if (pt < cfg_.pt_cut_gev * 0.45) continue;
      const double ph = rnd() * 2.0 * kPi;
      const double pz = (rnd() - 0.5) * pt * 2.4;
      addParticleTrack(ParticleKind::Hadron, (i % 2 == 0) ? 1 : -1, pt * std::cos(ph), pt * std::sin(ph), pz, 0.1396, false);
    }
  } else if (cfg_.scenario == LhcEventScenario::TopAntiTopDijet) {
    // High-energy Top-Antitop Quark Pair (t t-bar -> 4 collimated hadronic jets + isolated muon + MET neutrino!)
    const double jet_phis[4] = {0.42 + rnd() * 0.4, 2.05 + rnd() * 0.4, 3.68 + rnd() * 0.4, 5.12 + rnd() * 0.4};
    std::vector<std::array<double, 4>> jet_p4;
    for (int j = 0; j < 4; ++j) {
      const double j_eta = (rnd() - 0.5) * 1.4;
      for (int c = 0; c < 7; ++c) {
        const double pt = (c == 0) ? (32.0 + 22.0 * rnd()) : (4.5 + 14.0 * rnd());
        const double ph = jet_phis[j] + (rnd() - 0.5) * 0.28;
        const double pz = pt * std::sinh(j_eta + (rnd() - 0.5) * 0.24);
        const double px = pt * std::cos(ph), py = pt * std::sin(ph);
        addParticleTrack(ParticleKind::Hadron, (c % 2 == 0) ? 1 : -1, px, py, pz, 0.1396, c == 0);
        jet_p4.push_back({std::sqrt(px * px + py * py + pz * pz + 0.02), px, py, pz});
      }
    }
    // Isolated W -> mu + nu_mu
    const double m_ph = 1.25 + rnd() * 0.4;
    addParticleTrack(ParticleKind::Muon, +1, 44.0 * std::cos(m_ph), 44.0 * std::sin(m_ph), 18.0, 0.1057, true);
    const double nu_ph = m_ph + 2.65;
    addParticleTrack(ParticleKind::NeutrinoMet, 0, 58.0 * std::cos(nu_ph), 58.0 * std::sin(nu_ph), -14.0, 0.0, true);
    summary_.missing_et_gev = 58.0;
    summary_.inv_mass_gev = evalInvariantMassGeV(jet_p4);
    summary_.z1_mass_gev = 172.8;
    summary_.z2_mass_gev = 80.4;
  } else {
    // 5.02 TeV Lead-Lead (Pb-Pb) Heavy-Ion Quark-Gluon Plasma Splash (96 curved charged hadron tracks!)
    std::vector<std::array<double, 4>> all_p4;
    for (int i = 0; i < 96; ++i) {
      const double pt = 1.2 + 18.0 * std::pow(rnd(), 2.2);
      const double ph = rnd() * 2.0 * kPi;
      const double eta = (rnd() - 0.5) * 2.2;
      const double px = pt * std::cos(ph), py = pt * std::sin(ph), pz = pt * std::sinh(eta);
      const ParticleKind pk = (i % 19 == 0) ? ParticleKind::Electron : ((i % 29 == 0) ? ParticleKind::Muon : ParticleKind::Hadron);
      addParticleTrack(pk, (i % 2 == 0) ? 1 : -1, px, py, pz, 0.1396, pt > 10.0);
      all_p4.push_back({std::sqrt(px * px + py * py + pz * pz + 0.02), px, py, pz});
    }
    summary_.inv_mass_gev = evalInvariantMassGeV(all_p4);
    summary_.z1_mass_gev = 0.0;
    summary_.z2_mass_gev = 0.0;
    summary_.missing_et_gev = 11.5;
  }

  summary_.track_count = static_cast<int>(tracks_.size());
  summary_.tower_count = static_cast<int>(towers_.size());
  double lead_pt = 0.0, sum_r = 0.0;
  int n_sig = 0;
  bool fin = std::isfinite(summary_.inv_mass_gev);
  for (const auto& t : tracks_) {
    lead_pt = std::max(lead_pt, t.pt_gev);
    if (t.is_signal_lepton && t.charge != 0) {
      sum_r += t.helix_radius_m;
      n_sig += 1;
    }
    if (!std::isfinite(t.pt_gev) || !std::isfinite(t.helix_radius_m)) fin = false;
  }
  summary_.lead_pt_gev = lead_pt;
  summary_.mean_helix_r_m = (n_sig > 0) ? (sum_r / static_cast<double>(n_sig)) : 0.0;
  summary_.all_finite = fin;
}

void LhcHiggsCalorimeter3DSolver::step(double dt_frame) {
  if (dt_frame <= 0.0) return;
  summary_.sim_time += std::min(dt_frame, 0.05);
}

std::string LhcHiggsCalorimeter3DSolver::statusJson() const {
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{"
     << "\"scenario\":\"" << lhcScenarioName(cfg_.scenario) << "\","
     << "\"bz\":" << cfg_.solenoid_bz_t << ","
     << "\"sqrts\":" << std::setprecision(1) << cfg_.beam_energy_tev << ","
     << std::setprecision(2)
     << "\"inv_mass\":" << summary_.inv_mass_gev << ","
     << "\"z1\":" << summary_.z1_mass_gev << ","
     << "\"z2\":" << summary_.z2_mass_gev << ","
     << "\"ecal\":" << std::setprecision(1) << summary_.total_ecal_gev << ","
     << "\"hcal\":" << summary_.total_hcal_gev << ","
     << "\"met\":" << summary_.missing_et_gev << ","
     << "\"lead_pt\":" << summary_.lead_pt_gev << ","
     << "\"helix_r\":" << std::setprecision(2) << summary_.mean_helix_r_m << ","
     << "\"tracks\":" << summary_.track_count << ","
     << "\"muons\":" << summary_.muon_hits << ","
     << "\"towers\":" << summary_.tower_count << ","
     << "\"seed\":" << cfg_.event_seed << ","
     << "\"all_finite\":" << (summary_.all_finite ? "true" : "false")
     << "}";
  return os.str();
}

std::string LhcHiggsCalorimeter3DSolver::massSpectrumPlotJson() const {
  // Exports the iconic CERN CMS 4-lepton invariant mass histogram (70..180 GeV, 55 bins of 2 GeV):
  // Smooth ZZ* continuum + sharp Z -> 4l resonance (91.2 GeV) + 5.9-sigma Higgs Boson peak at 125.1 GeV!
  std::ostringstream os;
  os << std::fixed << std::setprecision(2);
  os << "{\"event_mass\":" << summary_.inv_mass_gev << ",\"bins\":[";
  for (int i = 0; i < 55; ++i) {
    const double m = 71.0 + static_cast<double>(i) * 2.0;
    const double zz_bg = 3.2 * std::exp(-((m - 145.0) / 55.0) * ((m - 145.0) / 55.0)) + 1.1;
    const double z_peak = 26.0 * std::exp(-0.5 * ((m - 91.2) / 2.2) * ((m - 91.2) / 2.2));
    const double h_peak = 19.5 * std::exp(-0.5 * ((m - 125.1) / 2.0) * ((m - 125.1) / 2.0));
    if (i) os << ",";
    os << (zz_bg + z_peak + h_peak);
  }
  os << "]}";
  return os.str();
}

}  // namespace ms
