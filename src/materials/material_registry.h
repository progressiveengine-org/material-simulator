// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace ms {

/// NIST CODATA 2022 fundamental physical constant entry (SI).
struct PhysicalConstant {
  std::string name;
  double value = 0.0;
  std::string unit;
};

/// Elemental physical/chemical baseline entry (NIH/NLM PubChem periodic table Z=1..118).
struct ElementSpec {
  int atomic_number = 0;
  std::string symbol;
  std::string name;
  double atomic_mass_u = 0.0;
  std::optional<double> density_kg_m3;
  std::optional<double> melting_point_k;
  std::optional<double> boiling_point_k;
  std::optional<double> electronegativity;
};

/// Materials Project ab-initio DFT elastic tensor summary (de Jong et al. 2015, CC-BY-4.0).
/// Directly bridges quantum DFT (Phase 8) to macroscopic isotropic continuum moduli via VRH.
struct DftElasticRecord {
  std::string formula;
  std::string material_id;
  double k_vrh_gpa = 0.0;       // Voigt-Reuss-Hill bulk modulus [GPa]
  double g_vrh_gpa = 0.0;       // Voigt-Reuss-Hill shear modulus [GPa]
  double poisson_ratio = 0.0;   // Derived isotropic Poisson ratio [-]

  /// Macroscopic isotropic Young's modulus E = 9*K*G / (3*K + G) [Pa].
  [[nodiscard]] double youngsModulusPa() const noexcept {
    const double denom = 3.0 * k_vrh_gpa + g_vrh_gpa;
    if (denom <= 0.0 || k_vrh_gpa <= 0.0 || g_vrh_gpa <= 0.0) {
      return 0.0;
    }
    return ((9.0 * k_vrh_gpa * g_vrh_gpa) / denom) * 1.0e9;
  }
};

/// Verbatim-verified quantitative material/physics parameter extracted from open
/// scientific literature (`research/extracted/consolidated_materials_catalog.json`).
struct CuratedLiteratureRecord {
  std::string source_wave;
  std::string domain_id;
  std::string paper_id;
  std::string material_name;
  std::string material_class;
  std::string constitutive_model;
  std::string parameter_name;
  double numeric_value = 0.0;
  std::string unit;
  std::optional<double> si_value;
  std::string si_unit;
  std::string conditions;
  std::string verbatim_quote;
};

/// Robust aggregate statistics across SI-normalized curated literature records.
struct LiteratureSiSummary {
  std::size_t sample_count = 0;
  double min_si = 0.0;
  double median_si = 0.0;
  double max_si = 0.0;
  std::string si_unit;
};

/// Provenance-backed runtime registry loading open JSON physical & material tables
/// from `research/datasets/` and `research/extracted/` without external JSON libraries.
class MaterialRegistry {
 public:
  /// Loads `codata_2022_core.json`, `periodic_table_118.json`, and
  /// `mp_dft_elastic_2015_core.json` from `datasets_dir`.
  /// Returns true if all three datasets parsed cleanly with valid entries.
  [[nodiscard]] bool loadOpenDatasets(const std::filesystem::path& datasets_dir);

  /// Loads deduplicated verbatim-verified quantitative literature records from
  /// `consolidated_materials_catalog.json`.
  [[nodiscard]] bool loadCuratedLiteratureCatalog(const std::filesystem::path& catalog_json_path);

  [[nodiscard]] const PhysicalConstant* findConstant(std::string_view name) const noexcept;
  [[nodiscard]] const ElementSpec* findElementBySymbol(std::string_view symbol) const noexcept;
  [[nodiscard]] const ElementSpec* findElementByZ(int atomic_number) const noexcept;
  [[nodiscard]] const DftElasticRecord* findDftCompound(std::string_view formula) const noexcept;

  [[nodiscard]] std::vector<const CuratedLiteratureRecord*> queryLiteratureByDomain(
      std::string_view domain_id) const;

  /// Case-insensitive substring search across material name/class/model and parameter name.
  [[nodiscard]] std::vector<const CuratedLiteratureRecord*> queryLiterature(
      std::string_view material_substr,
      std::string_view param_substr = {}) const;

  /// Computes robust SI min/median/max over matching SI-normalized literature records.
  [[nodiscard]] std::optional<LiteratureSiSummary> summarizeLiteratureSi(
      std::string_view material_substr,
      std::string_view param_substr,
      std::string_view expected_si_unit = {}) const;

  [[nodiscard]] std::size_t constantCount() const noexcept { return constants_.size(); }
  [[nodiscard]] std::size_t elementCount() const noexcept { return elements_.size(); }
  [[nodiscard]] std::size_t dftCompoundCount() const noexcept { return dft_records_.size(); }
  [[nodiscard]] std::size_t literatureRecordCount() const noexcept { return literature_records_.size(); }
  [[nodiscard]] std::size_t literatureSiCount() const noexcept { return literature_si_count_; }

 private:
  std::vector<PhysicalConstant> constants_;
  std::vector<ElementSpec> elements_;
  std::vector<DftElasticRecord> dft_records_;
  std::vector<CuratedLiteratureRecord> literature_records_;
  std::size_t literature_si_count_ = 0;

  std::unordered_map<std::string, std::size_t> const_by_name_;
  std::unordered_map<std::string, std::size_t> elem_by_symbol_;
  std::unordered_map<int, std::size_t> elem_by_z_;
  std::unordered_map<std::string, std::size_t> dft_by_formula_;
  std::unordered_map<std::string, std::vector<std::size_t>> lit_by_domain_;
};

}  // namespace ms
