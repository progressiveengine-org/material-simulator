# SPDX-License-Identifier: AGPL-3.0-only
"""Run-workflow script: stateful, cache-optimized KoiCompute DeepSeek V4.1 Flash
quantitative materials & physics parameter curation over chunked papers in
`vault_staging/papers/`.

Workflow Optimizations Tested & Enforced:
  1. Pass FILE PATHS only (never inline >150 KB into USER_REQUEST).
  2. Quantitative-density chunk prioritization (`top_quant_chunk_paths`) so weak
     subagents spend tokens strictly on constitutive tables/equations rather than
     bibliographies.
  3. Stateful multi-turn domain workers (`w = agent(STATIC_PREFIX)`) processing
     2-3 papers sequentially per worker across waves of 6-8 concurrent workers,
     maximizing KoiCompute prompt-cache hit rates (~90-97%) while staying well
     below upstream concurrency & 3.8 MB body caps.
  4. Deterministic Python verification: EVERY extracted parameter MUST contain
     an exact verbatim substring present in its cited chunk file AND pass the
     strict positive Latin-only check.
"""

import json
import pathlib
import time
import unicodedata

REPO = pathlib.Path("/home/user/.gemini/antigravity/scratch/material-simulator")
VAULT_PAPERS = REPO / "vault_staging" / "papers"
OUT_NAME = (args.get("output_filename") if isinstance(args, dict) else None) or "wave1_materials_parameters.json"
BENCH_NAME = (args.get("benchmark_filename") if isinstance(args, dict) else None) or "wave1_workflow_benchmark.json"
WAVE_SIZE = int((args.get("wave_size") if isinstance(args, dict) else None) or 6)
PAPERS_PER_WORKER = int((args.get("papers_per_worker") if isinstance(args, dict) else None) or 2)
MAX_ARTICLES = int((args.get("max_articles") if isinstance(args, dict) else None) or 24)
MAX_CHUNKS_PER_PAPER = int((args.get("max_chunks_per_paper") if isinstance(args, dict) else None) or 4)

OUT_PATH = REPO / "research" / "extracted" / OUT_NAME
BENCH_PATH = REPO / "research" / "extracted" / BENCH_NAME

STATIC_PREFIX = (
    "You are a precision materials-science, continuum-mechanics, and multiphysics data curator "
    "for Material Simulator (AGPL-3.0-only C++26 simulator on Progressive Engine). "
    "STRICT RULES:\n"
    "1. Read ONLY the assigned Markdown chunk files via read_file. NEVER invent or estimate numbers from memory.\n"
    "2. Extract explicit quantitative material properties, constitutive model constants, EOS parameters, "
    "fracture/damage parameters, wear/fatigue coefficients, thermal/phase-change properties, EM/optical constants, "
    "or validation benchmark measurements stated in the files (e.g., density, Young's modulus E, Poisson's ratio nu, "
    "yield/tensile/compressive strength, Johnson-Cook A/B/n/C/m/D1-D5, JH-2 ceramic constants, Mie-Gruneisen c0/s/Gamma0, "
    "JWL A/B/R1/R2/omega, fracture toughness K_Ic, fracture energy G_c, Archard wear K, thermal conductivity k, "
    "specific heat c_p, melting point T_m, cutting forces, elastic tensor C_ij, DFT band gap/bulk modulus).\n"
    "3. For EVERY extracted record, copy an EXACT verbatim substring (verbatim_quote, 20-200 chars) straight from "
    "the chunk file containing the numeric value so our Python verifier can confirm zero hallucinations.\n"
    "4. Write 100% in English using Latin letters ONLY (A-Z, a-z, standard Latin diacritics in author names). "
    "Spell Greek symbols as alpha/beta/gamma/sigma/mu/nu/rho/omega/Delta.\n"
    "5. If a paper has no extractable quantitative material/physics parameters, return an empty records array.\n"
    "6. Call the finish tool with strictly valid JSON matching the schema.\n"
)

CURATION_SCHEMA = {
    "type": "object",
    "properties": {
        "domain_id": {"type": "string"},
        "paper_id": {"type": "string"},
        "article_title": {"type": "string"},
        "constitutive_models_covered": {
            "type": "array",
            "items": {"type": "string"},
        },
        "records": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "material_name": {"type": "string"},
                    "material_class": {"type": "string"},
                    "constitutive_model": {"type": "string"},
                    "parameter_name": {"type": "string"},
                    "value_summary": {"type": "string"},
                    "numeric_value": {"type": ["number", "null"]},
                    "unit": {"type": "string"},
                    "conditions": {"type": "string"},
                    "chunk_file": {"type": "string"},
                    "verbatim_quote": {"type": "string"},
                },
                "required": [
                    "material_name",
                    "material_class",
                    "constitutive_model",
                    "parameter_name",
                    "value_summary",
                    "unit",
                    "conditions",
                    "chunk_file",
                    "verbatim_quote",
                ],
            },
        },
    },
    "required": ["domain_id", "paper_id", "article_title", "constitutive_models_covered", "records"],
}


def is_latin_clean(s: str) -> bool:
    for ch in s:
        if unicodedata.category(ch).startswith("L"):
            c = ord(ch)
            if (65 <= c <= 90) or (97 <= c <= 122) or ch in "ÆæŒœØøŁłĐđÞþÐðßẞ":
                continue
            d = unicodedata.normalize("NFKD", ch)
            if len(d) >= 2 and ((65 <= ord(d[0]) <= 90) or (97 <= ord(d[0]) <= 122)) and unicodedata.name(ch, "").startswith("LATIN "):
                continue
            return False
    return True


def select_balanced_manifests(all_manifests, limit):
    by_dom = {}
    for mp in all_manifests:
        rel_parts = mp.relative_to(VAULT_PAPERS).parts
        dom_id = rel_parts[0] if rel_parts else "M01"
        m = json.loads(mp.read_text(encoding="utf-8"))
        top_score = max((c.get("quant_score", 0) for c in m.get("chunks", [])), default=0)
        by_dom.setdefault(dom_id, []).append((top_score, dom_id, mp, m))
    for d in by_dom:
        by_dom[d].sort(key=lambda x: x[0], reverse=True)

    selected = []
    idx = 0
    while len(selected) < limit and by_dom:
        progressed = False
        for d in sorted(by_dom.keys()):
            if idx < len(by_dom[d]):
                selected.append(by_dom[d][idx])
                progressed = True
                if len(selected) >= limit:
                    break
        if not progressed:
            break
        idx += 1
    return selected


t_start = time.monotonic()
all_manifests = sorted(VAULT_PAPERS.rglob("chunks/manifest.json"))
selected = select_balanced_manifests(all_manifests, MAX_ARTICLES)
log(f"Found {len(all_manifests)} chunked articles; selected {len(selected)} highest-density articles across domains.")

# Group selected articles into stateful worker batches of size PAPERS_PER_WORKER
worker_batches = [
    selected[i:i + PAPERS_PER_WORKER]
    for i in range(0, len(selected), PAPERS_PER_WORKER)
]


async def run_stateful_worker(batch_idx, items):
    doms_label = ",".join(sorted({it[1] for it in items}))
    worker = agent(
        STATIC_PREFIX,
        schema=CURATION_SCHEMA,
        role=f"Curator W{batch_idx + 1} ({doms_label})",
        model="flash",
    )
    outputs = []
    for _score, dom_id, mp, m in items:
        chunk_paths = m.get("top_quant_chunk_paths") or [c["path"] for c in m.get("chunks", [])[:MAX_CHUNKS_PER_PAPER]]
        chunk_paths = chunk_paths[:MAX_CHUNKS_PER_PAPER]
        paper_id = mp.parent.parent.name
        prompt = (
            f"Domain: {dom_id}\n"
            f"Paper ID: {paper_id}\n"
            f"Article title: {m.get('title', '')}\n"
            f"Metadata IDs: {json.dumps(m.get('ids', {}))}\n"
            f"Top quantitative Markdown chunk files to read via read_file:\n"
            + "\n".join(f"- {cp}" for cp in chunk_paths)
            + "\n\nExtract up to 12 highest-value quantitative material/physics parameters with exact verbatim quotes."
        )
        try:
            res = await worker(prompt)
            outputs.append((dom_id, mp, res, None))
        except Exception as exc:
            log(f"WARN worker {batch_idx + 1} paper {paper_id} failed: {exc}")
            outputs.append((dom_id, mp, None, str(exc)))
    del worker
    return outputs


all_results = []
failed_papers = []
wave_timings = []

for w_idx in range(0, len(worker_batches), WAVE_SIZE):
    wave_group = worker_batches[w_idx:w_idx + WAVE_SIZE]
    wave_num = w_idx // WAVE_SIZE + 1
    phase(f"Curate Wave {wave_num} ({len(wave_group)} stateful workers, {sum(len(b) for b in wave_group)} articles)")
    t_w = time.monotonic()
    wave_out = await parallel(
        list(enumerate(wave_group, start=w_idx)),
        lambda pair: run_stateful_worker(pair[0], pair[1]),
    )
    elapsed_w = round(time.monotonic() - t_w, 2)
    wave_articles = 0
    for worker_res_list in wave_out:
        for dom_id, mp, art, err in worker_res_list:
            wave_articles += 1
            if art is not None:
                all_results.append((dom_id, mp, art))
            else:
                failed_papers.append({"domain_id": dom_id, "paper_id": mp.parent.parent.name, "error": err})
    wave_timings.append({
        "wave": wave_num,
        "workers": len(wave_group),
        "articles": wave_articles,
        "wall_clock_sec": elapsed_w,
        "sec_per_article": round(elapsed_w / max(1, wave_articles), 2),
    })
    log(f"Wave {wave_num} finished in {elapsed_w}s ({wave_articles} articles).")

# Deterministic Python verification gate
verified_records = []
rejected_quote = 0
rejected_latin = 0
domain_counts = {}

for dom_id, mp, art in all_results:
    chunks_dir = mp.parent
    for rec in (art.get("records") or []):
        raw_cf = (rec.get("chunk_file") or "").strip()
        cpath = pathlib.Path(raw_cf)
        if not cpath.is_file():
            cand = chunks_dir / pathlib.Path(raw_cf).name
            if cand.is_file():
                cpath = cand
        quote = (rec.get("verbatim_quote") or "").strip()
        if not cpath.is_file() or len(quote) < 10:
            rejected_quote += 1
            continue
        raw_chunk = cpath.read_text(encoding="utf-8", errors="ignore")
        norm_chunk = " ".join(raw_chunk.split())
        norm_quote = " ".join(quote.split())
        if norm_quote not in norm_chunk:
            rejected_quote += 1
            continue
        entry = {
            "domain_id": dom_id,
            "paper_id": art.get("paper_id") or mp.parent.parent.name,
            "article_title": art.get("article_title") or "",
            **rec,
            "chunk_file": str(cpath.relative_to(REPO)) if str(cpath).startswith(str(REPO)) else cpath.name,
            "verified_verbatim": True,
        }
        if not is_latin_clean(json.dumps(entry, ensure_ascii=False)):
            rejected_latin += 1
            continue
        verified_records.append(entry)
        domain_counts[dom_id] = domain_counts.get(dom_id, 0) + 1

total_elapsed = round(time.monotonic() - t_start, 2)
OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
OUT_PATH.write_text(json.dumps({
    "articles_processed": len(all_results),
    "verified_records_count": len(verified_records),
    "rejected_quote_mismatch": rejected_quote,
    "rejected_non_latin": rejected_latin,
    "records_by_domain": dict(sorted(domain_counts.items())),
    "records": verified_records,
}, indent=2) + "\n", encoding="utf-8")

bench = {
    "wave_size": WAVE_SIZE,
    "papers_per_stateful_worker": PAPERS_PER_WORKER,
    "max_chunks_per_paper": MAX_CHUNKS_PER_PAPER,
    "articles_processed": len(all_results),
    "articles_failed": len(failed_papers),
    "failed_papers": failed_papers,
    "verified_records": len(verified_records),
    "rejected_quote_mismatch": rejected_quote,
    "rejected_non_latin": rejected_latin,
    "verification_pass_rate": round(
        len(verified_records) / max(1, len(verified_records) + rejected_quote + rejected_latin), 4
    ),
    "total_wall_clock_sec": total_elapsed,
    "sec_per_article": round(total_elapsed / max(1, len(all_results)), 2),
    "waves": wave_timings,
}
BENCH_PATH.write_text(json.dumps(bench, indent=2) + "\n", encoding="utf-8")

log(
    f"Curation complete in {total_elapsed}s: {len(all_results)} articles -> "
    f"{len(verified_records)} verified records ({rejected_quote} quote mismatches, {rejected_latin} non-Latin)."
)
print(json.dumps(bench, indent=2))
