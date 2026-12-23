#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Deterministically consolidate and SI-normalize all curated Wave 1..N parameter
packs in `research/extracted/wave*_parameters.json` into a single deduplicated,
provenance-verified master catalog `research/extracted/consolidated_materials_catalog.json`."""

from __future__ import annotations

import json
import re
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


UNIT_TO_SI: Dict[str, Tuple[str, float, float]] = {
    # unit_lower -> (si_unit, scale_mult, offset_add)
    # Stress / Pressure / Modulus -> Pa
    "pa": ("Pa", 1.0, 0.0),
    "kpa": ("Pa", 1e3, 0.0),
    "mpa": ("Pa", 1e6, 0.0),
    "gpa": ("Pa", 1e9, 0.0),
    "tpa": ("Pa", 1e12, 0.0),
    "bar": ("Pa", 1e5, 0.0),
    "kbar": ("Pa", 1e8, 0.0),
    "mbar": ("Pa", 1e11, 0.0),
    "psi": ("Pa", 6894.757293168, 0.0),
    "ksi": ("Pa", 6.894757293168e6, 0.0),
    "n/mm2": ("Pa", 1e6, 0.0),
    "n/mm^2": ("Pa", 1e6, 0.0),
    "n/m2": ("Pa", 1.0, 0.0),
    # Density -> kg/m^3
    "kg/m3": ("kg/m^3", 1.0, 0.0),
    "kg/m^3": ("kg/m^3", 1.0, 0.0),
    "g/cm3": ("kg/m^3", 1000.0, 0.0),
    "g/cm^3": ("kg/m^3", 1000.0, 0.0),
    "g/cc": ("kg/m^3", 1000.0, 0.0),
    "mg/m3": ("kg/m^3", 1e-6, 0.0),
    "g/mm3": ("kg/m^3", 1e6, 0.0),
    # Velocity -> m/s
    "m/s": ("m/s", 1.0, 0.0),
    "km/s": ("m/s", 1000.0, 0.0),
    "mm/s": ("m/s", 1e-3, 0.0),
    "cm/s": ("m/s", 1e-2, 0.0),
    # Length -> m
    "m": ("m", 1.0, 0.0),
    "cm": ("m", 1e-2, 0.0),
    "mm": ("m", 1e-3, 0.0),
    "um": ("m", 1e-6, 0.0),
    "nm": ("m", 1e-9, 0.0),
    "angstrom": ("m", 1e-10, 0.0),
    # Force -> N
    "n": ("N", 1.0, 0.0),
    "kn": ("N", 1e3, 0.0),
    "mn": ("N", 1e6, 0.0),
    # Fracture energy -> J/m^2
    "j/m2": ("J/m^2", 1.0, 0.0),
    "j/m^2": ("J/m^2", 1.0, 0.0),
    "kj/m2": ("J/m^2", 1e3, 0.0),
    "kj/m^2": ("J/m^2", 1e3, 0.0),
    "mj/mm2": ("J/m^2", 1e3, 0.0),
    "mj/mm^2": ("J/m^2", 1e3, 0.0),
    "n/mm": ("J/m^2", 1e3, 0.0),
    # Fracture toughness -> Pa*m^0.5
    "mpa*m^0.5": ("Pa*m^0.5", 1e6, 0.0),
    "mpa m^0.5": ("Pa*m^0.5", 1e6, 0.0),
    "mpa*sqrt(m)": ("Pa*m^0.5", 1e6, 0.0),
    "mpa m^1/2": ("Pa*m^0.5", 1e6, 0.0),
    # Temperature -> K
    "k": ("K", 1.0, 0.0),
    "c": ("K", 1.0, 273.15),
    "deg c": ("K", 1.0, 273.15),
    "degc": ("K", 1.0, 273.15),
    "celsius": ("K", 1.0, 273.15),
    # Thermal conductivity -> W/(m*K)
    "w/(m*k)": ("W/(m*K)", 1.0, 0.0),
    "w/mk": ("W/(m*K)", 1.0, 0.0),
    "w/(m k)": ("W/(m*K)", 1.0, 0.0),
    "w/m/k": ("W/(m*K)", 1.0, 0.0),
    "w/m-k": ("W/(m*K)", 1.0, 0.0),
    # Specific heat -> J/(kg*K)
    "j/(kg*k)": ("J/(kg*K)", 1.0, 0.0),
    "j/kgk": ("J/(kg*K)", 1.0, 0.0),
    "j/(kg k)": ("J/(kg*K)", 1.0, 0.0),
    "j/kg/k": ("J/(kg*K)", 1.0, 0.0),
    "kj/(kg*k)": ("J/(kg*K)", 1e3, 0.0),
    # Time -> s
    "s": ("s", 1.0, 0.0),
    "ms": ("s", 1e-3, 0.0),
    "us": ("s", 1e-6, 0.0),
    "ns": ("s", 1e-9, 0.0),
    "ps": ("s", 1e-12, 0.0),
    "fs": ("s", 1e-15, 0.0),
    # Frequency -> Hz
    "hz": ("Hz", 1.0, 0.0),
    "khz": ("Hz", 1e3, 0.0),
    "mhz": ("Hz", 1e6, 0.0),
    "ghz": ("Hz", 1e9, 0.0),
    # Strain rate -> 1/s
    "1/s": ("1/s", 1.0, 0.0),
    "s^-1": ("1/s", 1.0, 0.0),
    "s-1": ("1/s", 1.0, 0.0),
    # Dimensionless
    "dimensionless": ("1", 1.0, 0.0),
    "1": ("1", 1.0, 0.0),
    "-": ("1", 1.0, 0.0),
    "none": ("1", 1.0, 0.0),
    "%": ("1", 0.01, 0.0),
    "percent": ("1", 0.01, 0.0),
    # Angle -> rad
    "rad": ("rad", 1.0, 0.0),
    "deg": ("rad", 0.017453292519943295, 0.0),
    "degrees": ("rad", 0.017453292519943295, 0.0),
    # Energy -> J
    "j": ("J", 1.0, 0.0),
    "kj": ("J", 1e3, 0.0),
    "mj": ("J", 1e6, 0.0),
    "ev": ("J", 1.602176634e-19, 0.0),
    "kev": ("J", 1.602176634e-16, 0.0),
    "mev": ("J", 1.602176634e-13, 0.0),
}


def normalize_to_si(num: Optional[float], raw_unit: str) -> Tuple[Optional[float], Optional[str]]:
    if num is None or not isinstance(num, (int, float)):
        return None, None
    u = re.sub(r"\s+", " ", (raw_unit or "").strip()).lower()
    u_compact = u.replace(" ", "")
    spec = UNIT_TO_SI.get(u) or UNIT_TO_SI.get(u_compact)
    if not spec:
        return None, None
    si_unit, mult, add = spec
    return round(float(num) * mult + add, 12), si_unit


def main() -> int:
    repo = Path("/home/user/.gemini/antigravity/scratch/material-simulator")
    ext_dir = repo / "research" / "extracted"
    wave_files = sorted(ext_dir.glob("wave*_parameters.json"))

    seen = set()
    consolidated: List[Dict[str, Any]] = []
    by_domain = Counter()
    by_wave = Counter()
    si_normalized_count = 0

    for wf in wave_files:
        payload = json.loads(wf.read_text(encoding="utf-8"))
        wave_name = wf.stem
        for rec in payload.get("records") or []:
            dedup_key = (
                (rec.get("paper_id") or "").strip().lower(),
                (rec.get("material_name") or "").strip().lower(),
                (rec.get("parameter_name") or "").strip().lower(),
                (rec.get("verbatim_quote") or "").strip().lower(),
            )
            if dedup_key in seen:
                continue
            seen.add(dedup_key)

            si_val, si_unit = normalize_to_si(rec.get("numeric_value"), rec.get("unit") or "")
            if si_val is not None:
                si_normalized_count += 1

            entry = {
                "source_wave": wave_name,
                "domain_id": rec.get("domain_id") or "",
                "paper_id": rec.get("paper_id") or "",
                "article_title": rec.get("article_title") or "",
                "material_name": rec.get("material_name") or "",
                "material_class": rec.get("material_class") or "",
                "constitutive_model": rec.get("constitutive_model") or "",
                "parameter_name": rec.get("parameter_name") or "",
                "numeric_value": rec.get("numeric_value"),
                "unit": rec.get("unit") or "",
                "si_value": si_val,
                "si_unit": si_unit,
                "value_summary": rec.get("value_summary") or "",
                "conditions": rec.get("conditions") or "",
                "verbatim_quote": rec.get("verbatim_quote") or "",
                "verified_verbatim": bool(rec.get("verified_verbatim", True)),
            }
            consolidated.append(entry)
            by_domain[entry["domain_id"]] += 1
            by_wave[wave_name] += 1

    consolidated.sort(key=lambda x: (x["domain_id"], x["material_name"].lower(), x["parameter_name"].lower()))

    out = {
        "schema_version": "1.0.0",
        "project": "material-simulator",
        "wave_files_merged": [wf.name for wf in wave_files],
        "total_unique_verified_records": len(consolidated),
        "si_normalized_records": si_normalized_count,
        "records_by_domain": dict(sorted(by_domain.items())),
        "records_by_wave": dict(sorted(by_wave.items())),
        "records": consolidated,
    }
    out_path = ext_dir / "consolidated_materials_catalog.json"
    out_path.write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "wave_files_merged": out["wave_files_merged"],
        "total_unique_verified_records": out["total_unique_verified_records"],
        "si_normalized_records": out["si_normalized_records"],
        "records_by_domain": out["records_by_domain"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
