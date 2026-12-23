#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Fetch open-access foundational physics & materials reference datasets into
`vault_staging/datasets/` (for archival to Google Drive `datasets/`) and export
compact, provenance-verified, English-only JSON tables into `research/datasets/`
for direct C++26 ingestion in Phase 2.

Sanctioned Public Sources:
  1. NIST CODATA 2022 Fundamental Physical Constants (Public Domain, US Gov)
     https://physics.nist.gov/cuu/Constants/Table/allascii.txt
  2. OpenKIM Public Interatomic Potential & Crystal Property Query API (CC0/CDDL)
     https://query.openkim.org/api
  3. Materials Project Open DFT Elastic Tensor Benchmark (de Jong et al. 2015,
     Scientific Data 2:150009, CC-BY-4.0 via Figshare/Materials Project open mirror)
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, List

UA = "MaterialSimulatorDatasetFetcher/0.1 (AGPL-3.0-only; https://github.com/progressiveengine-org/material-simulator)"


def http_get_bytes(url: str, timeout: int = 30) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def http_post_form_json(url: str, form: Dict[str, str], timeout: int = 30) -> Any:
    data = urllib.parse.urlencode(form).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        headers={
            "User-Agent": UA,
            "Content-Type": "application/x-www-form-urlencoded",
            "Accept": "application/json",
        },
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8", errors="replace"))


def fetch_codata_2022(staging_dir: Path, git_dir: Path) -> Dict[str, Any]:
    url = "https://physics.nist.gov/cuu/Constants/Table/allascii.txt"
    raw = http_get_bytes(url, timeout=30)
    raw_path = staging_dir / "codata_2022_allascii.txt"
    raw_path.write_bytes(raw)
    sha = hashlib.sha256(raw).hexdigest()

    text = raw.decode("utf-8", errors="replace")
    lines = text.splitlines()
    # Find header separator (dashed line)
    start_idx = 0
    for idx, ln in enumerate(lines):
        if ln.strip().startswith("------"):
            start_idx = idx + 1
            break

    key_constants = {
        "speed of light in vacuum",
        "Planck constant",
        "reduced Planck constant",
        "elementary charge",
        "electron mass",
        "proton mass",
        "neutron mass",
        "atomic mass constant",
        "Boltzmann constant",
        "Avogadro constant",
        "molar gas constant",
        "Stefan-Boltzmann constant",
        "vacuum electric permittivity",
        "vacuum mag. permeability",
        "Newtonian constant of gravitation",
        "standard acceleration of gravity",
        "standard atmosphere",
        "Faraday constant",
        "Bohr radius",
        "Bohr magneton",
        "fine-structure constant",
        "electron charge to mass quotient",
        "Rydberg constant",
    }

    parsed_all = 0
    curated: List[Dict[str, Any]] = []
    for ln in lines[start_idx:]:
        if not ln.strip():
            continue
        parts = re.split(r"\s{2,}", ln.strip())
        if len(parts) < 3:
            continue
        name = parts[0].strip()
        val_str = parts[1].replace(" ", "").replace("...", "")
        unc_str = parts[2].replace(" ", "")
        unit = parts[3].strip() if len(parts) >= 4 else "1"
        parsed_all += 1
        if name in key_constants:
            try:
                num_val = float(val_str)
            except ValueError:
                num_val = None
            curated.append({
                "name": name,
                "value": num_val,
                "value_raw": val_str,
                "uncertainty": unc_str,
                "unit": unit,
            })

    out = {
        "dataset": "NIST CODATA 2022 Fundamental Physical Constants",
        "source_url": url,
        "license": "US-Gov-Public-Domain",
        "raw_sha256": sha,
        "total_constants_in_raw_table": parsed_all,
        "curated_core_constants": curated,
    }
    (git_dir / "codata_2022_core.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return {"status": "ok", "total_parsed": parsed_all, "curated": len(curated), "raw_bytes": len(raw), "sha256": sha}


def fetch_openkim_elastic_benchmarks(staging_dir: Path, git_dir: Path) -> Dict[str, Any]:
    """Query OpenKIM public API for verified single-crystal cubic elastic constants
    (C11, C12, C44, bulk/shear modulus) across key engineering elements (Fe, Al, Cu,
    Ni, Ti, W, Si, C, Mg, Zn, Sn, Pb, Cr, Mo, Ta, Au, Ag)."""
    api_url = "https://query.openkim.org/api"
    elements = ["Fe", "Al", "Cu", "Ni", "W", "Si", "Mo", "Ta", "Au", "Ag", "Cr", "Pb"]
    fields = {
        "species.source-value": 1,
        "short-name.source-value": 1,
        "c11.si-value": 1,
        "c12.si-value": 1,
        "c44.si-value": 1,
        "meta.runner.kimcode": 1,
        "meta.subject.kimcode": 1,
        "meta.uuid": 1,
    }
    rows: List[Dict[str, Any]] = []
    for el in elements:
        query = {
            "meta.type": "tr",
            "property-id": "tag:staff@noreply.openkim.org,2014-05-21:property/elastic-constants-isothermal-cubic-crystal-npt",
            "species.source-value": el,
        }
        try:
            batch = http_post_form_json(
                api_url,
                {
                    "query": json.dumps(query),
                    "fields": json.dumps(fields),
                    "database": "data",
                    "limit": "25",
                },
                timeout=25,
            )
            if isinstance(batch, list):
                rows.extend(batch)
        except Exception:
            continue

    raw_path = staging_dir / "openkim_cubic_elastic_raw.json"
    raw_bytes = json.dumps(rows, indent=2).encode("utf-8")
    raw_path.write_bytes(raw_bytes)
    sha = hashlib.sha256(raw_bytes).hexdigest()

    # Keep clean compact records with valid positive elastic constants (in GPa)
    curated: List[Dict[str, Any]] = []
    seen_el_model = set()
    for r in (rows if isinstance(rows, list) else []):
        sp = (r.get("species") or {}).get("source-value")
        el = sp[0] if isinstance(sp, list) and sp else str(sp or "")
        if not el or el not in elements:
            continue
        c11 = (r.get("c11") or {}).get("si-value")
        c12 = (r.get("c12") or {}).get("si-value")
        c44 = (r.get("c44") or {}).get("si-value")
        if not all(isinstance(v, (int, float)) and v > 0 for v in (c11, c12, c44)):
            continue
        # Enforce Born mechanical stability for cubic crystals: C11 - C12 > 0, C11 + 2*C12 > 0, C44 > 0
        if c11 <= c12:
            continue
        model = ((r.get("meta") or {}).get("subject") or {}).get("kimcode") or ""
        key = (el, model)
        if key in seen_el_model:
            continue
        seen_el_model.add(key)
        # Convert Pa -> GPa and compute Voigt bulk modulus B = (C11 + 2*C12)/3
        c11_gpa, c12_gpa, c44_gpa = round(c11 / 1e9, 3), round(c12 / 1e9, 3), round(c44 / 1e9, 3)
        b_gpa = round((c11_gpa + 2.0 * c12_gpa) / 3.0, 3)
        curated.append({
            "element": el,
            "crystal_prototype": ((r.get("short-name") or {}).get("source-value") or [""])[0]
            if isinstance((r.get("short-name") or {}).get("source-value"), list)
            else str((r.get("short-name") or {}).get("source-value") or ""),
            "c11_gpa": c11_gpa,
            "c12_gpa": c12_gpa,
            "c44_gpa": c44_gpa,
            "bulk_modulus_voigt_gpa": b_gpa,
            "openkim_model": model,
            "openkim_uuid": (r.get("meta") or {}).get("uuid") or "",
        })

    # Keep top 80 diverse records across elements for Git
    curated.sort(key=lambda x: (x["element"], x["openkim_model"]))
    by_el: Dict[str, List[Dict[str, Any]]] = {}
    for item in curated:
        by_el.setdefault(item["element"], []).append(item)
    balanced: List[Dict[str, Any]] = []
    for el in sorted(by_el.keys()):
        balanced.extend(by_el[el][:8])

    out = {
        "dataset": "OpenKIM Interatomic Potential Single-Crystal Cubic Elastic Constants",
        "source_url": "https://openkim.org/",
        "license": "OpenKIM-CC0-Public-Data",
        "raw_sha256": sha,
        "total_raw_records": len(rows) if isinstance(rows, list) else 0,
        "elements_covered": sorted(by_el.keys()),
        "records": balanced,
    }
    (git_dir / "openkim_cubic_elastic_constants.json").write_text(
        json.dumps(out, indent=2) + "\n", encoding="utf-8"
    )
    return {
        "status": "ok",
        "raw_records": len(rows) if isinstance(rows, list) else 0,
        "balanced_curated": len(balanced),
        "elements": sorted(by_el.keys()),
        "raw_bytes": len(raw_bytes),
        "sha256": sha,
    }


def fetch_mp_elastic_de_jong_2015(staging_dir: Path, git_dir: Path) -> Dict[str, Any]:
    """Fetch the open CC-BY-4.0 Materials Project DFT elastic tensor benchmark
    published by de Jong et al., Scientific Data 2, 150009 (2015) from Figshare/Matminer."""
    # Official Matminer / Materials Project open dataset mirror (CC-BY-4.0, de Jong et al. 2015)
    candidate_urls = [
        "https://ndownloader.figshare.com/files/13220603",  # matminer elastic_tensor_2015.json.gz
        "https://figshare.com/ndownloader/files/13220603",
    ]
    raw = None
    used_url = ""
    for url in candidate_urls:
        try:
            raw = http_get_bytes(url, timeout=35)
            if raw and len(raw) > 5000:
                used_url = url
                break
        except Exception:
            continue
    if not raw:
        return {"status": "skipped_unavailable"}

    raw_path = staging_dir / "mp_elastic_tensor_2015.json.gz"
    raw_path.write_bytes(raw)
    sha = hashlib.sha256(raw).hexdigest()

    import gzip

    try:
        decoded = gzip.decompress(raw).decode("utf-8", errors="replace")
        obj = json.loads(decoded)
    except Exception:
        try:
            obj = json.loads(raw.decode("utf-8", errors="replace"))
        except Exception as exc:
            return {"status": "parse_error", "error": str(exc), "raw_bytes": len(raw)}

    # Matminer JSON has keys 'columns' and 'data'
    cols = obj.get("columns") or []
    data_rows = obj.get("data") or []
    col_idx = {c: i for i, c in enumerate(cols)}
    target_formulas = {
        "Fe", "Al", "Cu", "Ti", "W", "Ni", "Cr", "Mo", "Ta", "Si", "C", "Mg", "Zn", "Sn", "Pb",
        "Au", "Ag", "Pt", "Co", "Mn", "V", "Zr", "Nb", "Hf", "Be", "B", "Ge", "Bi", "Sb", "In",
        "SiC", "Al2O3", "B4C", "SiO2", "TiC", "WC", "ZrO2", "TiN", "BN", "AlN", "Si3N4", "MgO", "CaO",
        "Fe3C", "Fe2O3", "Fe3O4", "Cu3Sn", "Ag3Sn", "Ni3Al", "TiAl", "FeAl", "NiTi", "CuZn", "ZnS",
        "GaAs", "GaN", "ZnO", "BaTiO3", "PbTiO3", "Y2O3", "Cr2O3", "TiO2", "W2C", "ZrB2", "TiB2", "HfB2",
        "CaCO3", "CaSiO3", "Al2SiO5", "Mg2Si", "FeSi", "Cu2O", "SnO2", "In2O3", "MoSi2", "TaC", "HfC", "NbC",
    }
    curated: List[Dict[str, Any]] = []
    for row in data_rows:
        f_idx = col_idx.get("formula")
        if f_idx is None or f_idx >= len(row):
            continue
        formula = str(row[f_idx])
        if formula not in target_formulas:
            continue
        rec: Dict[str, Any] = {"formula": formula}
        for cname in ("material_id", "K_VRH", "G_VRH", "poisson_ratio", "elastic_anisotropy", "volume", "nsites", "space_group"):
            ci = col_idx.get(cname)
            if ci is not None and ci < len(row):
                rec[cname] = row[ci]
        curated.append(rec)

    out = {
        "dataset": "Materials Project DFT Elastic Tensor Benchmark (de Jong et al., Scientific Data 2015)",
        "doi": "10.1038/sdata.2015.9",
        "source_url": used_url,
        "license": "CC-BY-4.0",
        "raw_sha256": sha,
        "total_compounds_in_raw_dataset": len(data_rows),
        "selected_engineering_compounds": curated[:180],
    }
    (git_dir / "mp_dft_elastic_2015_core.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return {
        "status": "ok",
        "total_compounds": len(data_rows),
        "selected_compounds": len(curated),
        "raw_bytes": len(raw),
        "sha256": sha,
    }


def fetch_pubchem_periodic_table(staging_dir: Path, git_dir: Path) -> Dict[str, Any]:
    """Fetch complete 118-element periodic table physical/chemical properties from
    U.S. NIH/NLM PubChem PUG-REST (Public Domain)."""
    url = "https://pubchem.ncbi.nlm.nih.gov/rest/pug/periodictable/JSON"
    try:
        raw = http_get_bytes(url, timeout=30)
    except Exception as exc:
        return {"status": "error", "error": str(exc)}

    raw_path = staging_dir / "pubchem_periodic_table_118.json"
    raw_path.write_bytes(raw)
    sha = hashlib.sha256(raw).hexdigest()

    data = json.loads(raw.decode("utf-8", errors="replace"))
    table = data.get("Table") or {}
    cols = ((table.get("Columns") or {}).get("Column")) or []
    rows = table.get("Row") or []

    def to_num(val: str):
        v = (val or "").strip()
        if not v:
            return None
        try:
            return float(v)
        except ValueError:
            return None

    elements: List[Dict[str, Any]] = []
    for r in rows:
        cells = r.get("Cell") or []
        row_map = {cols[i]: cells[i] for i in range(min(len(cols), len(cells)))}
        z = to_num(row_map.get("AtomicNumber", ""))
        if z is None:
            continue
        density_g_cm3 = to_num(row_map.get("Density", ""))
        elements.append({
            "atomic_number": int(z),
            "symbol": row_map.get("Symbol", "").strip(),
            "name": row_map.get("Name", "").strip(),
            "atomic_mass_u": to_num(row_map.get("AtomicMass", "")),
            "density_kg_m3": round(density_g_cm3 * 1000.0, 4) if density_g_cm3 is not None else None,
            "melting_point_k": to_num(row_map.get("MeltingPoint", "")),
            "boiling_point_k": to_num(row_map.get("BoilingPoint", "")),
            "electronegativity": to_num(row_map.get("Electronegativity", "")),
            "ionization_energy_ev": to_num(row_map.get("IonizationEnergy", "")),
            "electron_affinity_ev": to_num(row_map.get("ElectronAffinity", "")),
            "atomic_radius_pm": to_num(row_map.get("AtomicRadius", "")),
            "standard_state": row_map.get("StandardState", "").strip(),
            "group_block": row_map.get("GroupBlock", "").strip(),
            "electron_configuration": row_map.get("ElectronConfiguration", "").strip(),
        })

    out = {
        "dataset": "NIH/NLM PubChem Periodic Table Elemental Properties (Z=1..118)",
        "source_url": url,
        "license": "US-Gov-NLM-Public-Domain",
        "raw_sha256": sha,
        "element_count": len(elements),
        "elements": elements,
    }
    (git_dir / "periodic_table_118.json").write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    return {"status": "ok", "element_count": len(elements), "raw_bytes": len(raw), "sha256": sha}


def main() -> int:
    repo = Path("/home/user/.gemini/antigravity/scratch/material-simulator")
    staging_dir = repo / "vault_staging" / "datasets"
    git_dir = repo / "research" / "datasets"
    staging_dir.mkdir(parents=True, exist_ok=True)
    git_dir.mkdir(parents=True, exist_ok=True)

    summary = {
        "codata_2022": fetch_codata_2022(staging_dir, git_dir),
        "periodic_table_118": fetch_pubchem_periodic_table(staging_dir, git_dir),
        "openkim_cubic_elastic": fetch_openkim_elastic_benchmarks(staging_dir, git_dir),
        "mp_elastic_2015": fetch_mp_elastic_de_jong_2015(staging_dir, git_dir),
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
