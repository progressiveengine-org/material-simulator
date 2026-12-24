// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <string>
#include <vector>

namespace ms {

/// Quantitative verification & validation (V&V) proof record comparing a live Material Simulator
/// physics solver against a published experimental benchmark or exact analytical reference.
struct VvBenchmarkResult {
  std::string id;
  std::string title;
  std::string reference_standard;
  std::string metric_name;
  double simulated_value = 0.0;
  double reference_value = 0.0;
  std::string unit;
  double rel_error_pct = 0.0;
  double tolerance_pct = 15.0;
  double elapsed_ms = 0.0;
  bool passed = false;
};

struct VvSuiteSummary {
  int total_benchmarks = 0;
  int passed_benchmarks = 0;
  double mean_rel_error_pct = 0.0;
  double max_rel_error_pct = 0.0;
  double total_elapsed_ms = 0.0;
  bool all_passed = false;
  std::vector<VvBenchmarkResult> results;
};

/// Executes all 8 built-in experimental & analytical Verification & Validation benchmarks
/// across continuum FEM, Johnson-Cook ballistics, Birkhoff-PER HEAT jets, Tet10 Hertz contact,
/// Paris-Erdogan fatigue, 3D MUSCL-HLLC blast, CALPHAD quenching, and Slater-Koster VRH elasticity.
[[nodiscard]] VvSuiteSummary runExperimentalVvSuite();

/// Formats the V&V proof suite results into a clean GitHub-flavored Markdown report.
[[nodiscard]] std::string formatVvReportMarkdown(const VvSuiteSummary& suite);

/// Formats the V&V proof suite results into a compact JSON string for Web UI & CI artifacts.
[[nodiscard]] std::string formatVvReportJson(const VvSuiteSummary& suite);

/// Formats the V&V proof suite results into RFC-4180 CSV.
[[nodiscard]] std::string formatVvReportCsv(const VvSuiteSummary& suite);

}  // namespace ms
