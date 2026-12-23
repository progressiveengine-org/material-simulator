// SPDX-License-Identifier: AGPL-3.0-only
#include "materials/material_registry.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace ms {

namespace {

bool readTextFile(const std::filesystem::path& path, std::string& out) {
  std::ifstream ifs(path, std::ios::binary);
  if (!ifs) return false;
  std::ostringstream oss;
  oss << ifs.rdbuf();
  out = oss.str();
  return !out.empty();
}

/// Minimal strict object-array scanner for flat JSON objects inside a named array key
/// (e.g. `"elements": [ { ... }, { ... } ]`). Handles escaped quotes cleanly.
std::vector<std::string> extractObjectArrayBodies(std::string_view json, std::string_view array_key) {
  std::vector<std::string> objects;
  const std::string needle = "\"" + std::string(array_key) + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string_view::npos) return objects;
  pos = json.find('[', pos + needle.size());
  if (pos == std::string_view::npos) return objects;

  int bracket_depth = 0;
  int brace_depth = 0;
  bool in_string = false;
  bool escaped = false;
  std::size_t obj_start = std::string_view::npos;

  for (std::size_t i = pos; i < json.size(); ++i) {
    const char c = json[i];
    if (in_string) {
      if (escaped) {
        escaped = false;
      } else if (c == '\\') {
        escaped = true;
      } else if (c == '"') {
        in_string = false;
      }
      continue;
    }
    if (c == '"') {
      in_string = true;
      continue;
    }
    if (c == '[') {
      ++bracket_depth;
    } else if (c == ']') {
      --bracket_depth;
      if (bracket_depth <= 0) break;
    } else if (c == '{') {
      if (brace_depth == 0) obj_start = i;
      ++brace_depth;
    } else if (c == '}') {
      --brace_depth;
      if (brace_depth == 0 && obj_start != std::string_view::npos) {
        objects.emplace_back(json.substr(obj_start, i - obj_start + 1));
        obj_start = std::string_view::npos;
      }
    }
  }
  return objects;
}

std::optional<std::string> extractStringField(std::string_view obj, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\"";
  std::size_t pos = obj.find(needle);
  if (pos == std::string_view::npos) return std::nullopt;
  pos = obj.find(':', pos + needle.size());
  if (pos == std::string_view::npos) return std::nullopt;
  ++pos;
  while (pos < obj.size() && std::isspace(static_cast<unsigned char>(obj[pos]))) ++pos;
  if (pos >= obj.size() || obj[pos] != '"') return std::nullopt;
  ++pos;
  std::string val;
  bool escaped = false;
  for (; pos < obj.size(); ++pos) {
    const char c = obj[pos];
    if (escaped) {
      val.push_back(c);
      escaped = false;
    } else if (c == '\\') {
      escaped = true;
    } else if (c == '"') {
      return val;
    } else {
      val.push_back(c);
    }
  }
  return std::nullopt;
}

std::optional<double> extractNumberField(std::string_view obj, std::string_view key) {
  const std::string needle = "\"" + std::string(key) + "\"";
  std::size_t pos = obj.find(needle);
  if (pos == std::string_view::npos) return std::nullopt;
  pos = obj.find(':', pos + needle.size());
  if (pos == std::string_view::npos) return std::nullopt;
  ++pos;
  while (pos < obj.size() && std::isspace(static_cast<unsigned char>(obj[pos]))) ++pos;
  if (pos >= obj.size()) return std::nullopt;
  if (obj.substr(pos, 4) == "null") return std::nullopt;

  std::size_t end = pos;
  while (end < obj.size()) {
    const char c = obj[end];
    if (std::isdigit(static_cast<unsigned char>(c)) || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
      ++end;
    } else {
      break;
    }
  }
  if (end == pos) return std::nullopt;
  const std::string token(obj.substr(pos, end - pos));
  char* parse_end = nullptr;
  const double v = std::strtod(token.c_str(), &parse_end);
  if (parse_end == token.c_str()) return std::nullopt;
  return v;
}

}  // namespace

bool MaterialRegistry::loadOpenDatasets(const std::filesystem::path& datasets_dir) {
  constants_.clear();
  elements_.clear();
  dft_records_.clear();
  const_by_name_.clear();
  elem_by_symbol_.clear();
  elem_by_z_.clear();
  dft_by_formula_.clear();

  // 1. NIST CODATA 2022 fundamental constants
  std::string raw;
  if (!readTextFile(datasets_dir / "codata_2022_core.json", raw)) {
    return false;
  }
  for (const auto& obj : extractObjectArrayBodies(raw, "curated_core_constants")) {
    const auto nm = extractStringField(obj, "name");
    const auto val = extractNumberField(obj, "value");
    if (!nm || !val) continue;
    const std::size_t idx = constants_.size();
    constants_.push_back(PhysicalConstant{
        .name = *nm,
        .value = *val,
        .unit = extractStringField(obj, "unit").value_or("1"),
    });
    const_by_name_[*nm] = idx;
  }

  // 2. NIH/NLM PubChem 118-element periodic table
  raw.clear();
  if (!readTextFile(datasets_dir / "periodic_table_118.json", raw)) {
    return false;
  }
  for (const auto& obj : extractObjectArrayBodies(raw, "elements")) {
    const auto z = extractNumberField(obj, "atomic_number");
    const auto sym = extractStringField(obj, "symbol");
    const auto nm = extractStringField(obj, "name");
    if (!z || !sym || !nm) continue;
    const std::size_t idx = elements_.size();
    elements_.push_back(ElementSpec{
        .atomic_number = static_cast<int>(*z),
        .symbol = *sym,
        .name = *nm,
        .atomic_mass_u = extractNumberField(obj, "atomic_mass_u").value_or(0.0),
        .density_kg_m3 = extractNumberField(obj, "density_kg_m3"),
        .melting_point_k = extractNumberField(obj, "melting_point_k"),
        .boiling_point_k = extractNumberField(obj, "boiling_point_k"),
        .electronegativity = extractNumberField(obj, "electronegativity"),
    });
    elem_by_symbol_[*sym] = idx;
    elem_by_z_[static_cast<int>(*z)] = idx;
  }

  // 3. Materials Project DFT Elastic Tensor 2015 core engineering compounds
  raw.clear();
  if (!readTextFile(datasets_dir / "mp_dft_elastic_2015_core.json", raw)) {
    return false;
  }
  for (const auto& obj : extractObjectArrayBodies(raw, "selected_engineering_compounds")) {
    const auto formula = extractStringField(obj, "formula");
    const auto k_vrh = extractNumberField(obj, "K_VRH");
    const auto g_vrh = extractNumberField(obj, "G_VRH");
    if (!formula || !k_vrh || !g_vrh) continue;
    const std::size_t idx = dft_records_.size();
    dft_records_.push_back(DftElasticRecord{
        .formula = *formula,
        .material_id = extractStringField(obj, "material_id").value_or(""),
        .k_vrh_gpa = *k_vrh,
        .g_vrh_gpa = *g_vrh,
        .poisson_ratio = extractNumberField(obj, "poisson_ratio").value_or(0.25),
    });
    // Keep highest-stiffness ground-state polymorph when duplicate formula appears
    const auto it = dft_by_formula_.find(*formula);
    if (it == dft_by_formula_.end() ||
        dft_records_[idx].g_vrh_gpa > dft_records_[it->second].g_vrh_gpa) {
      dft_by_formula_[*formula] = idx;
    }
  }

  return !constants_.empty() && elements_.size() >= 118 && !dft_records_.empty();
}

const PhysicalConstant* MaterialRegistry::findConstant(std::string_view name) const noexcept {
  const auto it = const_by_name_.find(std::string(name));
  return (it != const_by_name_.end()) ? &constants_[it->second] : nullptr;
}

const ElementSpec* MaterialRegistry::findElementBySymbol(std::string_view symbol) const noexcept {
  const auto it = elem_by_symbol_.find(std::string(symbol));
  return (it != elem_by_symbol_.end()) ? &elements_[it->second] : nullptr;
}

const ElementSpec* MaterialRegistry::findElementByZ(int atomic_number) const noexcept {
  const auto it = elem_by_z_.find(atomic_number);
  return (it != elem_by_z_.end()) ? &elements_[it->second] : nullptr;
}

const DftElasticRecord* MaterialRegistry::findDftCompound(std::string_view formula) const noexcept {
  const auto it = dft_by_formula_.find(std::string(formula));
  return (it != dft_by_formula_.end()) ? &dft_records_[it->second] : nullptr;
}

namespace {

bool containsCaseInsensitive(std::string_view haystack, std::string_view needle) {
  if (needle.empty()) return true;
  if (needle.size() > haystack.size()) return false;
  for (std::size_t i = 0; i + needle.size() <= haystack.size(); ++i) {
    bool match = true;
    for (std::size_t j = 0; j < needle.size(); ++j) {
      const unsigned char a = static_cast<unsigned char>(haystack[i + j]);
      const unsigned char b = static_cast<unsigned char>(needle[j]);
      if (std::tolower(a) != std::tolower(b)) {
        match = false;
        break;
      }
    }
    if (match) return true;
  }
  return false;
}

}  // namespace

bool MaterialRegistry::loadCuratedLiteratureCatalog(
    const std::filesystem::path& catalog_json_path) {
  literature_records_.clear();
  lit_by_domain_.clear();
  literature_si_count_ = 0;

  std::string raw;
  if (!readTextFile(catalog_json_path, raw)) {
    return false;
  }

  const auto objs = extractObjectArrayBodies(raw, "records");
  literature_records_.reserve(objs.size());

  for (const auto& obj : objs) {
    const auto dom = extractStringField(obj, "domain_id");
    const auto mat = extractStringField(obj, "material_name");
    const auto param = extractStringField(obj, "parameter_name");
    if (!dom || !mat || !param) continue;

    CuratedLiteratureRecord rec{};
    rec.source_wave = extractStringField(obj, "source_wave").value_or("");
    rec.domain_id = *dom;
    rec.paper_id = extractStringField(obj, "paper_id").value_or("");
    rec.material_name = *mat;
    rec.material_class = extractStringField(obj, "material_class").value_or("");
    rec.constitutive_model = extractStringField(obj, "constitutive_model").value_or("");
    rec.parameter_name = *param;
    rec.numeric_value = extractNumberField(obj, "numeric_value").value_or(0.0);
    rec.unit = extractStringField(obj, "unit").value_or("");
    rec.si_value = extractNumberField(obj, "si_value");
    rec.si_unit = extractStringField(obj, "si_unit").value_or("");
    rec.conditions = extractStringField(obj, "conditions").value_or("");
    rec.verbatim_quote = extractStringField(obj, "verbatim_quote").value_or("");

    if (rec.si_value.has_value() && std::isfinite(*rec.si_value)) {
      ++literature_si_count_;
    }

    const std::size_t idx = literature_records_.size();
    lit_by_domain_[rec.domain_id].push_back(idx);
    literature_records_.push_back(std::move(rec));
  }

  return !literature_records_.empty();
}

std::vector<const CuratedLiteratureRecord*> MaterialRegistry::queryLiteratureByDomain(
    std::string_view domain_id) const {
  std::vector<const CuratedLiteratureRecord*> out;
  const auto it = lit_by_domain_.find(std::string(domain_id));
  if (it == lit_by_domain_.end()) return out;
  out.reserve(it->second.size());
  for (const std::size_t idx : it->second) {
    out.push_back(&literature_records_[idx]);
  }
  return out;
}

std::vector<const CuratedLiteratureRecord*> MaterialRegistry::queryLiterature(
    std::string_view material_substr,
    std::string_view param_substr) const {
  std::vector<const CuratedLiteratureRecord*> out;
  for (const auto& rec : literature_records_) {
    const bool mat_ok = material_substr.empty() ||
                        containsCaseInsensitive(rec.material_name, material_substr) ||
                        containsCaseInsensitive(rec.material_class, material_substr) ||
                        containsCaseInsensitive(rec.constitutive_model, material_substr);
    if (!mat_ok) continue;
    if (!param_substr.empty() && !containsCaseInsensitive(rec.parameter_name, param_substr)) {
      continue;
    }
    out.push_back(&rec);
  }
  return out;
}

std::optional<LiteratureSiSummary> MaterialRegistry::summarizeLiteratureSi(
    std::string_view material_substr,
    std::string_view param_substr,
    std::string_view expected_si_unit) const {
  std::vector<double> vals;
  std::string unit_found;
  for (const auto* rec : queryLiterature(material_substr, param_substr)) {
    if (!rec->si_value.has_value() || !std::isfinite(*rec->si_value)) continue;
    if (!expected_si_unit.empty() && rec->si_unit != expected_si_unit) continue;
    vals.push_back(*rec->si_value);
    if (unit_found.empty()) unit_found = rec->si_unit;
  }
  if (vals.empty()) return std::nullopt;
  std::sort(vals.begin(), vals.end());
  const std::size_t n = vals.size();
  const double median = (n % 2 == 1) ? vals[n / 2] : 0.5 * (vals[n / 2 - 1] + vals[n / 2]);
  return LiteratureSiSummary{
      .sample_count = n,
      .min_si = vals.front(),
      .median_si = median,
      .max_si = vals.back(),
      .si_unit = expected_si_unit.empty() ? unit_found : std::string(expected_si_unit),
  };
}

}  // namespace ms
