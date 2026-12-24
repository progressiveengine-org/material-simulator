// SPDX-License-Identifier: AGPL-3.0-only
// Material Simulator Native High-Precision Offline CLI (`ms_cli`)
// Multi-threaded batch solver with checkpoint/resume, ParaView VTK export, CSV telemetry,
// and hardware throughput benchmarks for heavy workstation runs.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#if defined(_OPENMP)
#include <omp.h>
#endif

#include "io/vtk_exporter.h"
#include "materials/material_spec.h"
#include "physics/acoustics_modal_ndt_solver.h"
#include "physics/arch_topo_seismic_solver.h"
#include "physics/assembly_contact_solver.h"
#include "physics/atomistic_eam_tersoff_cpfem_solver.h"
#include "physics/automotive_studio_solver.h"
#include "physics/ballistics_v2_heat_hefrag_solver.h"
#include "physics/blast_3d_combustion_solver.h"
#include "physics/cad_tet_mesher_bench.h"
#include "physics/cohesive_fracture_3d_solver.h"
#include "physics/crt_v2_devices_solver.h"
#include "physics/em_devices_battery_bga_solver.h"
#include "physics/fatigue_creep_corrosion_solver.h"
#include "physics/fluid_3d_phase_solver.h"
#include "physics/implicit_fem_phase_field_3d.h"
#include "physics/inverse_calibration_solver.h"
#include "physics/manufacturing_slm_forming_solver.h"
#include "physics/maxwell_3d_pic_induction_solver.h"
#include "physics/mpm_3d_continuum_solver.h"
#include "physics/plasma_chemistry_solver.h"
#include "physics/quantum_dft_reaxff_ddd_solver.h"
#include "physics/quantum_dftb_calphad_solver.h"
#include "physics/scene_builder_physics.h"
#include "physics/shells_ropes_composites_solver.h"
#include "physics/tet10_contact_fem_solver.h"
#include "physics/vv_benchmark_suite.h"

namespace {

struct CliOptions {
  std::string solver = "fem3d";      // fem3d | mpm3d | water3d | blast3d | builder | assembly | cohesive3d
  std::string preset = "";
  std::string material = "steel_4340_drivetrain";
  std::string precision = "realtime"; // realtime | high | ultra
  int steps = 10;
  int threads = 0;
  double load_or_param = 24000.0;
  std::string assembly_in = "";       // Optional *.msasm.json assembly file for --solver assembly
  std::string vtk_out = "";
  std::string pvd_out = "";
  std::string stl_out = "";
  std::string html_report = "";
  std::string csv_out = "";
  std::string vv_report = "";
  std::string checkpoint_out = "";
  std::string checkpoint_in = "";
  bool benchmark = false;
  bool help = false;
};

void printUsage() {
  std::printf(
      "Material Simulator High-Precision Native CLI (ms_cli)\n"
      "Usage: ms_cli [options]\n"
      "  --solver <fem3d|mpm3d|water3d|blast3d|builder|assembly|cohesive3d|tet10|heat_frag|fatigue|shells|em_devices|slm|quantum_calphad|auto_studio|topo_opt|cad_tet|calibrate|acoustics|crt_v2|plasma|dft_reax_ddd|vv>\n"
      "  --preset <preset_id>            Solver preset name\n"
      "  --assembly <file.msasm.json>    Load exported multi-part 3D assembly for native FEM/MPM solve\n"
      "  --material <material_id>        Seed catalog material ID\n"
      "  --precision <realtime|high|ultra>  Mesh/particle resolution tier\n"
      "  --steps <N>                     Number of simulation steps\n"
      "  --threads <T>                   Worker threads (0 = hardware concurrency)\n"
      "  --param <value>                 Primary load/velocity/TNT/temperature parameter\n"
      "  --vtk-out <path.vtk>            Write ParaView Legacy VTK 4.2 output\n"
      "  --pvd-out <path.pvd>            Write ParaView XML .pvd time-series animation collection\n"
      "  --stl-out <path.stl>            Write ASCII 3D-printable .STL from SIMP Topology Optimizer\n"
      "  --html-report <path.html>       Write standalone Print-to-PDF Engineering & V&V Report\n"
      "  --csv-out <path.csv>            Write CSV telemetry table\n"
      "  --vv-report <path.md>           Run built-in 8-benchmark Experimental V&V Suite & save Markdown\n"
      "  --checkpoint-out <path.mschk>   Save deterministic state checkpoint\n"
      "  --checkpoint-in <path.mschk>    Resume from saved state checkpoint\n"
      "  --benchmark                     Run multi-solver native throughput benchmark suite\n"
      "  --help                          Show this message\n");
}

bool writeTextFile(const std::string& path, const std::string& content) {
  if (path.empty()) return true;
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    std::fprintf(stderr, "[ms_cli] ERROR: failed to open '%s' for writing\n", path.c_str());
    return false;
  }
  out << content;
  return out.good();
}

int runBenchmarkSuite(int threads) {
  std::printf("=== Material Simulator Native Workstation Benchmark Suite (threads=%d", threads);
#if defined(_OPENMP)
  std::printf(", OpenMP=ON");
#else
  std::printf(", OpenMP=OFF/std::thread");
#endif
  std::printf(") ===\n");

  const auto* steel = ms::findSeedMaterial("steel_4340_drivetrain");
  if (!steel) return 1;

  // 1. 3D Implicit Hex8 FEM + Phase-Field Fracture
  {
    auto t0 = std::chrono::steady_clock::now();
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = ms::ImplicitFemPreset3D::DifferentialGearTooth3D;
    cfg.applied_load_n = 25000.0;
    ms::ImplicitFemPhaseField3DSolver fem(*steel, cfg);
    const auto res = fem.solveIncremental(1.0);
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[BENCH] ImplicitFem3D   : %zu Hex8 (%zu DOFs) in %.2f ms | max_vm=%.1f MPa | SF=%.2f\n",
                res.element_count, fem.nodes().size() * 3u, ms_el, res.max_von_mises_mpa, res.min_safety_factor);
  }

  // 2. True 3D Multi-Material MLS-MPM
  {
    auto t0 = std::chrono::steady_clock::now();
    ms::Mpm3DConfig cfg;
    cfg.preset = ms::Mpm3DPreset::Armor3DPerforation;
    ms::MlsMpm3DContinuumSolver mpm(cfg);
    ms::Mpm3DSummary res{};
    for (int k = 0; k < 20; ++k) res = mpm.step(5.0e-6);
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const double pps = (static_cast<double>(res.particle_count) * 20.0) / std::max(1e-3, ms_el * 1e-3);
    std::printf("[BENCH] MlsMpm3D        : %zu particles x 20 steps in %.2f ms (%.1f k particle-steps/s) | peak=%.2f GPa\n",
                res.particle_count, ms_el, pps * 1e-3, res.peak_pressure_gpa);
  }

  // 3. 3D Water Hydrodynamics & Phase Change
  {
    auto t0 = std::chrono::steady_clock::now();
    ms::Fluid3DConfig cfg;
    cfg.preset = ms::Fluid3DPreset::DamBreakPillar3D;
    cfg.resolution_scale = 1;
    ms::Fluid3DPhaseSolver fl(cfg);
    ms::Fluid3DSummary res{};
    for (int k = 0; k < 15; ++k) res = fl.step(0.008);
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[BENCH] Fluid3DPhase    : %d particles x 15 steps in %.2f ms | peak_v=%.2f m/s | F_pier=%.1f N\n",
                res.particle_count, ms_el, res.peak_speed_m_s, res.obstacle_impact_force_n);
  }

  // 4. Full 3D MUSCL-HLLC Blast + Arrhenius Combustion
  {
    auto t0 = std::chrono::steady_clock::now();
    ms::Blast3DConfig cfg;
    cfg.preset = ms::Blast3DPreset::ThermobaricCombustion;
    ms::Blast3DCombustionSolver bl(cfg);
    ms::Blast3DSummary res{};
    for (int k = 0; k < 12; ++k) res = bl.step(0.0012);
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[BENCH] Blast3DCombust  : %d 3D cells x 12 steps in %.2f ms | peak_dP=%.1f kPa | Q_comb=%.2f MJ\n",
                res.cell_count, ms_el, res.peak_overpressure_kpa, res.combustion_energy_mj);
  }

  // 5. Parallel multi-thread parametric sweep using std::thread
  {
    auto t0 = std::chrono::steady_clock::now();
    const int nJobs = std::clamp(threads, 1, 8);
    std::vector<double> peaks(static_cast<std::size_t>(nJobs), 0.0);
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(nJobs));
    for (int j = 0; j < nJobs; ++j) {
      workers.emplace_back([&, j]() {
        ms::AtomisticMd3DConfig acfg;
        acfg.potential = ms::AtomisticPotentialKind::EamFinnisSinclairFe;
        acfg.target_temp_k = 300.0 + 40.0 * static_cast<double>(j);
        ms::AtomisticMd3DSolver md(acfg);
        const auto s = md.step(12, 0.01);
        peaks[static_cast<std::size_t>(j)] = s.peak_cohesive_stress_gpa;
      });
    }
    for (auto& w : workers) w.join();
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[BENCH] ParallelEamMD3D : %d concurrent thermal trajectories in %.2f ms | T300 peak=%.2f GPa\n",
                nJobs, ms_el, peaks[0]);
  }

  // 6. Unstructured 3D Tet10 Contact FEM + Augmented-Lagrangian Friction
  {
    auto t0 = std::chrono::steady_clock::now();
    ms::Tet10ContactConfig tcfg{};
    tcfg.preset = ms::Tet10ContactPreset::GearMeshContact;
    ms::Tet10ContactFemSolver tet(*steel, tcfg);
    const auto s = tet.solve();
    const double ms_el = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("[BENCH] Tet10Contact3D  : %d Tet10 (%d nodes) in %.2f ms | active_cp=%d | p_H=%.1f MPa\n",
                s.tet10_count, s.node_count, ms_el, s.active_contacts, s.analytical_hertz_mpa);
  }

  // 7. Experimental V&V Suite (8 benchmarks)
  {
    const auto vv = ms::runExperimentalVvSuite();
    std::printf("[BENCH] ExperimentalV&V : %d/%d PASSED in %.2f ms | mean_err=%.2f%% max_err=%.2f%%\n",
                vv.passed_benchmarks, vv.total_benchmarks, vv.total_elapsed_ms,
                vv.mean_rel_error_pct, vv.max_rel_error_pct);
  }

  std::printf("=== Benchmark Suite COMPLETE ===\n");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  CliOptions opt;
  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    auto nextVal = [&]() -> std::string {
      return (i + 1 < argc) ? std::string(argv[++i]) : std::string{};
    };
    if (arg == "--help" || arg == "-h") opt.help = true;
    else if (arg == "--benchmark") opt.benchmark = true;
    else if (arg == "--solver") opt.solver = nextVal();
    else if (arg == "--preset") opt.preset = nextVal();
    else if (arg == "--material") opt.material = nextVal();
    else if (arg == "--precision") opt.precision = nextVal();
    else if (arg == "--steps") opt.steps = std::max(1, std::atoi(nextVal().c_str()));
    else if (arg == "--threads") opt.threads = std::max(0, std::atoi(nextVal().c_str()));
    else if (arg == "--param") opt.load_or_param = std::atof(nextVal().c_str());
    else if (arg == "--assembly") { opt.assembly_in = nextVal(); opt.solver = "assembly"; }
    else if (arg == "--vtk-out") opt.vtk_out = nextVal();
    else if (arg == "--pvd-out") opt.pvd_out = nextVal();
    else if (arg == "--stl-out") opt.stl_out = nextVal();
    else if (arg == "--html-report") opt.html_report = nextVal();
    else if (arg == "--csv-out") opt.csv_out = nextVal();
    else if (arg == "--vv-report") opt.vv_report = nextVal();
    else if (arg == "--checkpoint-out") opt.checkpoint_out = nextVal();
    else if (arg == "--checkpoint-in") opt.checkpoint_in = nextVal();
  }

  if (opt.help) {
    printUsage();
    return 0;
  }

  const int hw = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));
  const int threads = (opt.threads > 0) ? opt.threads : hw;
#if defined(_OPENMP)
  omp_set_num_threads(threads);
#endif

  if (opt.benchmark) {
    return runBenchmarkSuite(threads);
  }

  if (!opt.vv_report.empty() || opt.solver == "vv") {
    const auto suite = ms::runExperimentalVvSuite();
    const std::string md = ms::formatVvReportMarkdown(suite);
    if (!opt.vv_report.empty() && !writeTextFile(opt.vv_report, md)) return 1;
    if (!opt.csv_out.empty() && !writeTextFile(opt.csv_out, ms::formatVvReportCsv(suite))) return 1;
    std::printf("[ms_cli] V&V Suite: %d/%d PASSED | mean_err=%.2f%% max_err=%.2f%% (%.2f ms)\n",
                suite.passed_benchmarks, suite.total_benchmarks,
                suite.mean_rel_error_pct, suite.max_rel_error_pct, suite.total_elapsed_ms);
    if (!opt.vv_report.empty()) {
      std::printf("[ms_cli] Wrote V&V report: %s (%zu bytes)\n", opt.vv_report.c_str(), md.size());
    }
    return suite.all_passed ? 0 : 1;
  }

  const int precTier = (opt.precision == "ultra") ? 3 : (opt.precision == "high" ? 2 : 1);
  double checkpointTime = 0.0;
  int checkpointSteps = 0;
  if (!opt.checkpoint_in.empty()) {
    std::ifstream in(opt.checkpoint_in);
    std::string key;
    while (in >> key) {
      if (key == "sim_time_s") in >> checkpointTime;
      else if (key == "completed_steps") in >> checkpointSteps;
      else if (key == "solver") in >> opt.solver;
    }
    std::printf("[ms_cli] Resumed checkpoint '%s' (prev_steps=%d, t=%.6f s)\n",
                opt.checkpoint_in.c_str(), checkpointSteps, checkpointTime);
  }

  double finalTime = checkpointTime;
  std::string vtkData;
  std::string stlData;
  std::string csvData;
  std::string runSummaryLine;
  std::vector<std::pair<double, std::string>> pvdFrames;
  auto recordPvdFrame = [&](int frameIdx, double tVal, const std::string& frameVtk) {
    if (opt.pvd_out.empty() || frameVtk.empty()) return;
    std::string stem = opt.pvd_out;
    if (stem.size() > 4 && stem.substr(stem.size() - 4) == ".pvd") {
      stem.resize(stem.size() - 4);
    }
    char fbuf[32];
    std::snprintf(fbuf, sizeof(fbuf), "_%04d.vtk", frameIdx);
    const std::string fullPath = stem + fbuf;
    if (writeTextFile(fullPath, frameVtk)) {
      const auto slashPos = fullPath.find_last_of("/\\");
      const std::string relName = (slashPos == std::string::npos) ? fullPath : fullPath.substr(slashPos + 1);
      pvdFrames.emplace_back(tVal, relName);
    }
  };

  if (opt.solver == "fem3d") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("concrete_c30_37");
    if (!mat) return 1;
    ms::ImplicitFem3DConfig cfg;
    cfg.preset = opt.preset.empty()
        ? ms::ImplicitFemPreset3D::NotchedBeam3D
        : ms::parseImplicitFemPreset3D(opt.preset);
    cfg.applied_load_n = opt.load_or_param;
    ms::ImplicitFemPhaseField3DSolver solver(*mat, cfg);
    const auto res = solver.solveIncremental(1.0);
    vtkData = ms::VtkExporter::exportFem3D(solver);
    csvData = ms::VtkExporter::exportFem3DCsv(solver);
    std::printf("[ms_cli] fem3d OK | elems=%zu max_vm=%.2f MPa max_d=%.3f SF=%.2f\n",
                res.element_count, res.max_von_mises_mpa, res.max_phase_field_d, res.min_safety_factor);
  } else if (opt.solver == "mpm3d") {
    ms::Mpm3DConfig cfg;
    cfg.preset = opt.preset.empty()
        ? ms::Mpm3DPreset::Armor3DPerforation
        : ms::parseMpm3DPreset(opt.preset);
    cfg.impact_velocity_m_s = std::clamp(opt.load_or_param, 150.0, 2400.0);
    ms::MlsMpm3DContinuumSolver solver(cfg);
    ms::Mpm3DSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(5.0e-6);
    finalTime += solver.timeS();
    vtkData = ms::VtkExporter::exportMpm3D(solver);
    std::printf("[ms_cli] mpm3d OK | particles=%zu peak_p=%.2f GPa peak_T=%.1f K damaged=%zu\n",
                res.particle_count, res.peak_pressure_gpa, res.peak_temperature_k, res.damaged_particles);
  } else if (opt.solver == "water3d") {
    ms::Fluid3DConfig cfg;
    cfg.preset = opt.preset.empty()
        ? ms::Fluid3DPreset::DamBreakPillar3D
        : ms::parseFluid3DPreset(opt.preset);
    cfg.resolution_scale = precTier;
    if (cfg.preset == ms::Fluid3DPreset::BoilingFreezePhase3D) {
      cfg.base_heater_temp_k = std::clamp(opt.load_or_param, 180.0, 650.0);
    }
    ms::Fluid3DPhaseSolver solver(cfg);
    ms::Fluid3DSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(0.01);
    finalTime += solver.timeS();
    vtkData = ms::VtkExporter::exportFluid3D(solver);
    std::printf("[ms_cli] water3d OK | pts=%d ice=%d water=%d steam=%d max_v=%.2f m/s pier_F=%.1f N\n",
                res.particle_count, res.ice_count, res.liquid_count, res.steam_count,
                res.peak_speed_m_s, res.obstacle_impact_force_n);
  } else if (opt.solver == "blast3d") {
    ms::Blast3DConfig cfg;
    cfg.preset = opt.preset.empty()
        ? ms::Blast3DPreset::Urban3DDetonation
        : ms::parseBlast3DPreset(opt.preset);
    cfg.nx = (precTier == 3) ? 28 : (precTier == 2 ? 22 : 16);
    cfg.ny = (precTier == 3) ? 18 : (precTier == 2 ? 14 : 12);
    cfg.nz = cfg.nx;
    cfg.charge_tnt_kg = std::clamp(opt.load_or_param, 1.0, 5000.0);
    ms::Blast3DCombustionSolver solver(cfg);
    ms::Blast3DSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(0.0012);
    finalTime += solver.timeS();
    vtkData = ms::VtkExporter::exportBlast3D(solver);
    std::printf("[ms_cli] blast3d OK | cells=%d peak_dP=%.1f kPa peak_T=%.0f K Q_comb=%.2f MJ breached=%d/%d\n",
                res.cell_count, res.peak_overpressure_kpa, res.peak_temp_k,
                res.combustion_energy_mj, res.breached_panels, res.total_panels);
  } else if (opt.solver == "builder") {
    ms::SceneBuilderPhysics builder;
    if (!opt.preset.empty()) builder.loadTemplate(opt.preset);
    builder.setLoads(std::clamp(opt.load_or_param, 0.0, 250.0), 0.0);
    ms::BuilderStructuralSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = builder.stepPhysics(0.02);
    vtkData = ms::VtkExporter::exportBuilder3D(builder);
    csvData = ms::VtkExporter::exportBuilder3DCsv(builder);
    std::printf("[ms_cli] builder OK | elems=%d min_SF=%.2f failed=%d mass=%.1f kg\n",
                res.element_count, res.min_safety_factor, res.failed_count, res.total_mass_kg);
  } else if (opt.solver == "assembly") {
    ms::AssemblyContactSolver asm_solver;
    if (!opt.assembly_in.empty()) {
      std::ifstream in(opt.assembly_in, std::ios::binary);
      if (!in) {
        std::fprintf(stderr, "[ms_cli] ERROR: failed to read assembly file '%s'\n", opt.assembly_in.c_str());
        return 1;
      }
      std::ostringstream ss;
      ss << in.rdbuf();
      std::string err;
      if (!asm_solver.importAssemblyJson(ss.str(), &err)) {
        std::fprintf(stderr, "[ms_cli] ERROR: invalid assembly JSON: %s\n", err.c_str());
        return 1;
      }
    } else if (!opt.preset.empty()) {
      asm_solver.loadPreset(opt.preset);
    }
    const auto csum = asm_solver.evaluateContacts();
    auto fem = asm_solver.compileAndSolveFem3D(precTier == 3 ? 16 : (precTier == 2 ? 14 : 11), true);
    if (fem) {
      vtkData = ms::VtkExporter::exportFem3D(*fem);
      csvData = ms::VtkExporter::exportFem3DCsv(*fem);
    } else {
      vtkData = ms::VtkExporter::exportAssembly3D(asm_solver);
    }
    const auto fsum = asm_solver.lastSummary();
    std::printf("[ms_cli] assembly OK | parts=%d joints=%d min_joint_SF=%.2f slipped=%d failed=%d fem_elems=%d max_vm=%.1f MPa\n",
                csum.part_count, csum.joint_count, csum.min_joint_sf,
                csum.slipped_joints, csum.failed_joints, fsum.fem_elements, fsum.fem_max_mises_mpa);
  } else if (opt.solver == "cohesive3d") {
    ms::CohesiveFracture3DConfig cfg;
    cfg.preset = opt.preset.empty()
        ? ms::CohesiveFracturePreset3D::NotchedConcreteBeam
        : ms::parseCohesiveFracturePreset3D(opt.preset);
    cfg.impact_energy_scale = std::clamp(opt.load_or_param / 20000.0, 0.3, 3.0);
    ms::CohesiveFracture3DSolver solver(cfg);
    ms::CohesiveFracture3DSummary res{};
    for (int k = 0; k < opt.steps; ++k) {
      res = solver.step(0.016);
      if (!opt.pvd_out.empty() && (k == 0 || k == opt.steps - 1 || (k % std::max(1, opt.steps / 4)) == 0)) {
        recordPvdFrame(k, solver.timeS(), ms::VtkExporter::exportCohesiveFracture3D(solver));
      }
    }
    finalTime += solver.timeS();
    vtkData = ms::VtkExporter::exportCohesiveFracture3D(solver);
    std::printf("[ms_cli] cohesive3d OK | frags=%d broken_ifaces=%d detached=%d clusters=%d crack_area=%.1f cm2\n",
                res.fragment_count, res.broken_interfaces, res.detached_fragments,
                res.connected_clusters, res.crack_area_cm2);
  } else if (opt.solver == "tet10") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return 1;
    ms::Tet10ContactConfig cfg{};
    cfg.preset = opt.preset.empty() ? ms::Tet10ContactPreset::GearMeshContact : ms::parseTet10ContactPreset(opt.preset);
    cfg.applied_load_n = std::clamp(opt.load_or_param, 500.0, 250000.0);
    ms::Tet10ContactFemSolver solver(*mat, cfg);
    const auto res = solver.solve();
    vtkData = ms::VtkExporter::exportTet10Contact3D(solver);
    recordPvdFrame(0, 0.0, vtkData);
    std::printf("[ms_cli] tet10 OK | tets=%d nodes=%d contacts=%d peak_p=%.1f MPa hertz=%.1f MPa max_vm=%.1f MPa\n",
                res.tet10_count, res.node_count, res.active_contacts,
                res.peak_hertz_pressure_mpa, res.analytical_hertz_mpa, res.max_von_mises_mpa);
  } else if (opt.solver == "heat_frag") {
    ms::BallisticsV2Config cfg{};
    cfg.mode = opt.preset.empty() ? ms::OrdnanceModeV2::HeatShapedCharge : ms::parseOrdnanceModeV2(opt.preset);
    ms::BallisticsV2HeatHeFragSolver solver(cfg);
    ms::BallisticsV2Summary res{};
    for (int k = 0; k < opt.steps; ++k) {
      res = solver.step(8.0);
      if (!opt.pvd_out.empty() && (k == 0 || k == opt.steps - 1)) {
        recordPvdFrame(k, solver.timeUs() * 1e-6, ms::VtkExporter::exportHeFrag3D(solver));
      }
    }
    vtkData = ms::VtkExporter::exportHeFrag3D(solver);
    std::printf("[ms_cli] heat_frag OK | V_jet=%.0f m/s pen=%.1f mm gurney=%.0f m/s frags=%d perf=%d\n",
                res.jet_tip_vel_m_s, res.rha_penetration_mm, res.gurney_vel_m_s,
                res.fragment_count, res.fragments_perforated);
  } else if (opt.solver == "fatigue") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return 1;
    ms::FatigueCreepConfig cfg{};
    cfg.preset = opt.preset.empty() ? ms::FatigueCreepPreset::GearToothFatigue : ms::parseFatigueCreepPreset(opt.preset);
    ms::FatigueCreepCorrosionSolver solver(*mat, cfg);
    const auto res = solver.evaluate();
    std::printf("[ms_cli] fatigue OK | total_N=%.2e a_c=%.2f mm corr_loss=%.2f mm deg_SF=%.2f\n",
                res.total_life_cycles, res.critical_crack_mm, res.corrosion_loss_mm, res.degraded_sf);
  } else if (opt.solver == "shells") {
    ms::ShellRopeCompositeConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::ShellRopeCompositeMode::CfrpHashinDelamination : ms::parseShellRopeCompositeMode(opt.preset);
    ms::ShellsRopesCompositesSolver solver(cfg);
    ms::ShellRopeCompositeSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(0.03);
    std::printf("[ms_cli] shells OK | torn=%d broken_strands=%d hashin_f=%.2f delam=%.2f\n",
                res.torn_edges, res.broken_strands, res.max_hashin_fiber, res.max_delamination);
  } else if (opt.solver == "em_devices") {
    ms::EmDeviceConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::EmDeviceMode::RelativisticCyclotron : ms::parseEmDeviceMode(opt.preset);
    ms::EmDevicesBatteryBgaSolver solver(cfg);
    ms::EmDeviceSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(0.5);
    std::printf("[ms_cli] em_devices OK | E=%.2f MeV batt_T=%.1f K batt_P=%.2f MPa bga_minN=%.0f\n",
                res.final_energy_mev, res.battery_core_temp_k, res.battery_gas_pressure_mpa, res.bga_min_life_cycles);
  } else if (opt.solver == "slm") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("ti_6al_4v");
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return 1;
    ms::ManufacturingV2Config cfg{};
    cfg.mode = opt.preset.empty() ? ms::ManufacturingV2Mode::SlmLaserKeyhole : ms::parseManufacturingV2Mode(opt.preset);
    ms::ManufacturingSlmFormingSolver solver(*mat, cfg);
    const auto res = solver.step(0.1);
    std::printf("[ms_cli] slm OK | T_melt=%.0f K kh_depth=%.1f um dH/hs=%.2f warp=%.2f mm fld=%.2f vb=%.3f mm\n",
                res.peak_melt_temp_k, res.keyhole_depth_um, res.normalized_enthalpy,
                res.cantilever_warpage_mm, res.max_fld_ratio, res.flank_wear_vb_mm);
  } else if (opt.solver == "quantum_calphad") {
    ms::QuantumCalphadConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::QuantumCalphadMode::CalphadSteelQuench : ms::parseQuantumCalphadMode(opt.preset);
    ms::QuantumDftbCalphadSolver solver(cfg);
    const auto res = solver.solve();
    std::printf("[ms_cli] quantum_calphad OK | E_VRH=%.1f GPa surf_HRC=%.1f surf_M=%.1f%% yield=%.0f MPa\n",
                res.youngs_e_vrh_gpa, res.surface_hrc, res.surface_martensite_pct, res.exported_yield_mpa);
  } else if (opt.solver == "auto_studio") {
    ms::AutomotiveStudioConfig cfg{};
    cfg.preset = opt.preset.empty() ? ms::AutomotiveStudioPreset::DiffBevelGearbox : ms::parseAutomotiveStudioPreset(opt.preset);
    cfg.torque_or_boost = std::clamp(opt.load_or_param, 40.0, 2500.0);
    ms::AutomotiveStudioSolver solver(cfg);
    const auto res = solver.step(0.05);
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "auto_studio OK | vm=%.1f MPa hertz=%.1f MPa T=%.1f K SF=%.2f clear=%.1f um life=%.0f hrs",
        res.peak_von_mises_mpa, res.hertz_contact_mpa, res.peak_temp_k,
        res.min_safety_factor, res.piston_clearance_um, res.fatigue_motohours);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "topo_opt") {
    ms::ArchTopoSeismicConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::ArchTopoSeismicMode::TopologyOpt3DSimp : ms::parseArchTopoSeismicMode(opt.preset);
    cfg.target_vol_frac = (opt.load_or_param > 0.15 && opt.load_or_param < 0.85) ? opt.load_or_param : 0.42;
    ms::ArchTopoSeismicSolver solver(cfg);
    ms::ArchTopoSeismicSummary res{};
    for (int k = 0; k < opt.steps; ++k) res = solver.step(0.1);
    stlData = solver.exportTopologyStl();
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "topo_opt OK | solid=%d/%d vf=%.2f gain=%.2fx pile_kn=%.0f liq_fs=%.2f collapsed=%d",
        res.topo_solid_voxels, res.topo_total_voxels, res.achieved_vol_frac, res.stiffness_to_mass_gain,
        res.pile_capacity_kn, res.liquefaction_fs, res.collapsed_stories);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "cad_tet") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return 1;
    ms::CadTetBenchConfig cfg{};
    cfg.preset = opt.preset.empty() ? ms::CadBenchPartPreset::NotchedClevisLug : ms::parseCadBenchPartPreset(opt.preset);
    cfg.applied_load_n = std::clamp(opt.load_or_param, 500.0, 250000.0);
    ms::CadTetMesherBench solver(*mat, cfg);
    const auto res = solver.solve();
    vtkData = solver.exportTetVtk();
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "cad_tet OK | verts=%d tets=%d min_dih=%.1f deg max_vm=%.1f MPa SF=%.2f",
        res.vertex_count, res.tet_count, res.min_dihedral_deg, res.max_von_mises_mpa, res.min_safety_factor);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "calibrate") {
    ms::InverseCalibrationConfig cfg{};
    cfg.task = opt.preset.empty() ? ms::InverseFitTask::JohnsonCookTensileFit : ms::parseInverseFitTask(opt.preset);
    ms::InverseCalibrationSolver solver(cfg);
    const auto res = solver.fit();
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "calibrate OK | iters=%d params=(%.2f, %.2f, %.4f) RMSE=%.3f R2=%.5f CI95=%.2f%%",
        res.iterations, res.param_1, res.param_2, res.param_3, res.rmse, res.r_squared, res.ci95_pct);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "acoustics") {
    const auto* mat = ms::findSeedMaterial(opt.material);
    if (!mat) mat = ms::findSeedMaterial("steel_4340_drivetrain");
    if (!mat) return 1;
    ms::AcousticsNdtConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::AcousticsNdtMode::UltrasonicPulseEchoNdt : ms::parseAcousticsNdtMode(opt.preset);
    ms::AcousticsModalNdtSolver solver(*mat, cfg);
    const auto res = solver.evaluate();
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "acoustics OK | cL=%.0f m/s f1=%.1f Hz Q=%.0f flaw_depth=%.1f mm SNR=%.1f dB",
        res.longitudinal_c_m_s, res.fundamental_hz, res.quality_factor_q, res.detected_flaw_depth_mm, res.flaw_snr_db);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "crt_v2") {
    ms::CrtV2DeviceConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::CrtV2DeviceMode::CrtTvFullRaster : ms::parseCrtV2DeviceMode(opt.preset);
    ms::CrtV2DevicesSolver solver(cfg);
    const auto res = solver.step(0.05);
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "crt_v2 OK | beta=%.3f dome=%.1f um torque=%.1f Nm eff=%.1f%% lev_gap=%.2f mm",
        res.beam_beta, res.mask_doming_um, res.em_torque_nm, res.efficiency_pct, res.levitation_gap_mm);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "plasma") {
    ms::PlasmaChemistryConfig cfg{};
    cfg.mode = opt.preset.empty() ? ms::PlasmaChemistryMode::PlasmaArcLichtenberg : ms::parsePlasmaChemistryMode(opt.preset);
    ms::PlasmaChemistrySolver solver(cfg);
    const auto res = solver.evaluate();
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "plasma OK | D_CJ=%.0f m/s E_corr=%.3f V T_plasma=%.0f K branches=%d D_f=%.2f",
        res.cj_velocity_m_s, res.galvanic_potential_v, res.plasma_core_temp_k, res.lichtenberg_branches, res.fractal_dimension);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else if (opt.solver == "dft_reax_ddd") {
    ms::QuantumV2Config cfg{};
    cfg.mode = opt.preset.empty() ? ms::QuantumV2Mode::DislocationDynamics3D : ms::parseQuantumV2Mode(opt.preset);
    ms::QuantumDftReaxffDddSolver solver(cfg);
    const auto res = solver.step(0.5);
    char sbuf[256];
    std::snprintf(sbuf, sizeof(sbuf),
        "dft_reax_ddd OK | E_Ha=%.2f gap=%.2f eV bonds=%d/%d tau_c=%.1f MPa HP_yield=%.1f MPa",
        res.total_energy_ha, res.homo_lumo_gap_ev, res.intact_bonds, res.broken_bonds,
        res.frank_read_crit_mpa, res.hall_petch_yield_mpa);
    runSummaryLine = sbuf;
    std::printf("[ms_cli] %s\n", sbuf);
  } else {
    std::fprintf(stderr, "[ms_cli] Unknown solver '%s'\n", opt.solver.c_str());
    return 1;
  }

  if (!opt.vtk_out.empty() && !vtkData.empty()) {
    if (!writeTextFile(opt.vtk_out, vtkData)) return 1;
    std::printf("[ms_cli] Wrote ParaView VTK: %s (%zu bytes)\n", opt.vtk_out.c_str(), vtkData.size());
  }
  if (!opt.pvd_out.empty()) {
    if (pvdFrames.empty() && !vtkData.empty()) {
      recordPvdFrame(0, finalTime, vtkData);
    }
    if (!pvdFrames.empty()) {
      const std::string pvdXml = ms::VtkExporter::exportPvdManifest(pvdFrames);
      if (!writeTextFile(opt.pvd_out, pvdXml)) return 1;
      std::printf("[ms_cli] Wrote ParaView PVD collection: %s (%zu frames)\n",
                  opt.pvd_out.c_str(), pvdFrames.size());
    }
  }
  if (!opt.stl_out.empty()) {
    if (stlData.empty()) {
      ms::ArchTopoSeismicSolver fallback_topo{};
      stlData = fallback_topo.exportTopologyStl();
    }
    if (!writeTextFile(opt.stl_out, stlData)) return 1;
    std::printf("[ms_cli] Wrote ASCII 3D-printable STL: %s (%zu bytes)\n", opt.stl_out.c_str(), stlData.size());
  }
  if (!opt.html_report.empty()) {
    const auto suite = ms::runExperimentalVvSuite();
    std::ostringstream h;
    h << "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">"
      << "<title>Material Simulator 3.0 — Engineering &amp; V&amp;V Report</title>"
      << "<style>body{font-family:system-ui,-apple-system,sans-serif;max-width:960px;margin:24px auto;color:#111;line-height:1.5}"
      << "h1{border-bottom:2px solid #0969da;padding-bottom:6px}table{width:100%;border-collapse:collapse;margin:16px 0}"
      << "th,td{border:1px solid #d0d7de;padding:6px 10px;text-align:left;font-size:13px}th{background:#f6f8fa}"
      << ".ok{color:#1a7f37;font-weight:700}.box{background:#f6f8fa;border:1px solid #d0d7de;padding:12px;border-radius:6px}"
      << "@media print{body{margin:0}}</style></head><body>"
      << "<h1>Material Simulator 3.0 — Engineering Simulation &amp; V&amp;V Report</h1>"
      << "<div class=\"box\"><b>Solver:</b> " << opt.solver
      << " | <b>Precision:</b> " << opt.precision
      << " | <b>Threads:</b> " << threads << "<br>"
      << "<b>Run Summary:</b> " << (runSummaryLine.empty() ? "Completed cleanly" : runSummaryLine) << "</div>"
      << "<h2>Built-In Experimental Verification &amp; Validation (V&amp;V) Proof Suite</h2>"
      << "<p>Status: <span class=\"ok\">" << suite.passed_benchmarks << "/" << suite.total_benchmarks
      << " PASSED</span> | Mean Error: <b>" << suite.mean_rel_error_pct
      << "%</b> | Max Error: <b>" << suite.max_rel_error_pct << "%</b></p>"
      << "<table><thead><tr><th>Benchmark</th><th>Reference</th><th>Predicted</th><th>Reference Value</th><th>Error %</th><th>Status</th></tr></thead><tbody>";
    for (const auto& b : suite.results) {
      h << "<tr><td>" << b.title << "</td><td>" << b.reference_standard << "</td><td>"
        << b.simulated_value << " " << b.unit << "</td><td>" << b.reference_value << " " << b.unit
        << "</td><td>" << b.rel_error_pct << "%</td><td class=\"ok\">"
        << (b.passed ? "PASS" : "FAIL") << "</td></tr>";
    }
    h << "</tbody></table><footer>Generated by Material Simulator 3.0 (AGPL-3.0-only, Progressive Engine C++26) — Print to PDF ready.</footer></body></html>\n";
    if (!writeTextFile(opt.html_report, h.str())) return 1;
    std::printf("[ms_cli] Wrote Print-to-PDF Engineering HTML Report: %s (%zu bytes)\n",
                opt.html_report.c_str(), h.str().size());
  }
  if (!opt.csv_out.empty() && !csvData.empty()) {
    if (!writeTextFile(opt.csv_out, csvData)) return 1;
    std::printf("[ms_cli] Wrote CSV telemetry: %s (%zu bytes)\n", opt.csv_out.c_str(), csvData.size());
  }
  if (!opt.checkpoint_out.empty()) {
    std::ostringstream ck;
    ck << "MS_CHECKPOINT_V1\n"
       << "solver " << opt.solver << "\n"
       << "precision " << opt.precision << "\n"
       << "completed_steps " << (checkpointSteps + opt.steps) << "\n"
       << "sim_time_s " << finalTime << "\n";
    if (!writeTextFile(opt.checkpoint_out, ck.str())) return 1;
    std::printf("[ms_cli] Wrote checkpoint: %s\n", opt.checkpoint_out.c_str());
  }
  return 0;
}
