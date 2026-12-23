#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Convert downloaded Europe PMC JATS XML and open-access PDFs (arXiv, OSTI DOE,
NASA NTRS) into clean <=24 KB Markdown chunks scored by quantitative constitutive
parameter density for KoiCompute DeepSeek V4.1 Flash subagent curation.

Each chunked paper produces `<paper_dir>/chunks/`:
  - `manifest.json`: title, IDs, source format, chunk list, top quantitative chunk indices
  - `chunk_001.md`, `chunk_002.md`, ...
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Tuple

QUANT_PATTERN = re.compile(
    r"\b(MPa|GPa|kPa|Pa|kg/m|g/cm|J/m|W/m|K\b|m/s|km/s|Johnson-Cook|JH-2|Mie-Gruneisen|"
    r"Tillotson|JWL|Young|Poisson|fracture|toughness|yield|ultimate|compressive|tensile|"
    r"Archard|Hertz|hardness|modulus|density|conductivity|specific heat|melting|Table\s+\d+|"
    r"EOS|Hugoniot|spall|ballistic|peridynamics|phase-field|ReaxFF|DFT|elastic tensor)\b",
    re.IGNORECASE,
)


GREEK_TO_ASCII = {
    "\u03b1": "alpha", "\u03b2": "beta", "\u03b3": "gamma", "\u03b4": "delta", "\u03b5": "epsilon",
    "\u03b6": "zeta", "\u03b7": "eta", "\u03b8": "theta", "\u03b9": "iota", "\u03ba": "kappa",
    "\u03bb": "lambda", "\u03bc": "mu", "\u03bd": "nu", "\u03be": "xi", "\u03bf": "omicron",
    "\u03c0": "pi", "\u03c1": "rho", "\u03c3": "sigma", "\u03c2": "sigma", "\u03c4": "tau",
    "\u03c5": "upsilon", "\u03c6": "phi", "\u03c7": "chi", "\u03c8": "psi", "\u03c9": "omega",
    "\u0391": "Alpha", "\u0392": "Beta", "\u0393": "Gamma", "\u0394": "Delta", "\u0398": "Theta",
    "\u039b": "Lambda", "\u039c": "Mu", "\u03a0": "Pi", "\u03a3": "Sigma", "\u03a6": "Phi",
    "\u03a8": "Psi", "\u03a9": "Omega", "\u00b5": "mu",
}


def transliterate_greek(text: str) -> str:
    """Replace Greek physics letters with ASCII names in Markdown chunks so
    verbatim quotes extracted by subagents pass the strict Latin-only policy."""
    return "".join(GREEK_TO_ASCII.get(ch, ch) for ch in text)


def clean_ws(text: str) -> str:
    return " ".join((text or "").split())


def score_quant_density(text: str) -> int:
    hits = len(QUANT_PATTERN.findall(text))
    nums = len(re.findall(r"\b\d+(?:\.\d+)?(?:e[+-]?\d+)?\b", text, re.IGNORECASE))
    return hits * 3 + min(nums, 80)


def split_blocks_to_chunks(blocks: List[str], max_chunk_bytes: int) -> List[str]:
    chunks: List[str] = []
    buf: List[str] = []
    buf_bytes = 0
    for blk in blocks:
        blk_bytes = len(blk.encode("utf-8"))
        if blk_bytes > max_chunk_bytes:
            # Hard-split oversized block on sentence/line boundaries
            if buf:
                chunks.append("\n\n".join(buf))
                buf, buf_bytes = [], 0
            lines = blk.splitlines()
            sub: List[str] = []
            sub_bytes = 0
            for ln in lines:
                lb = len(ln.encode("utf-8")) + 1
                if sub and sub_bytes + lb > max_chunk_bytes:
                    chunks.append("\n".join(sub))
                    sub, sub_bytes = [ln], lb
                else:
                    sub.append(ln)
                    sub_bytes += lb
            if sub:
                chunks.append("\n".join(sub))
            continue

        if buf and buf_bytes + blk_bytes > max_chunk_bytes:
            chunks.append("\n\n".join(buf))
            buf = [blk]
            buf_bytes = blk_bytes
        else:
            buf.append(blk)
            buf_bytes += blk_bytes
    if buf:
        chunks.append("\n\n".join(buf))
    return chunks


def extract_pdf_text_pages(pdf_path: Path) -> List[str]:
    """Extract per-page plain text using pdftotext (fast, preserves table columns)
    with pypdf fallback."""
    res = subprocess.run(
        ["pdftotext", "-layout", "-enc", "UTF-8", str(pdf_path), "-"],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    if res.returncode == 0 and len(res.stdout.strip()) > 300:
        raw_pages = res.stdout.split("\x0c")
        pages: List[str] = []
        for idx, p in enumerate(raw_pages, start=1):
            cleaned_lines = [ln.rstrip() for ln in p.splitlines() if ln.strip()]
            if cleaned_lines:
                pages.append(f"## Page {idx}\n" + "\n".join(cleaned_lines))
        if pages:
            return pages

    # Fallback to pypdf
    try:
        from pypdf import PdfReader  # type: ignore

        reader = PdfReader(str(pdf_path))
        pages = []
        for idx, page in enumerate(reader.pages, start=1):
            txt = (page.extract_text() or "").strip()
            if txt:
                pages.append(f"## Page {idx}\n{txt}")
        return pages
    except Exception:
        return []


def iter_xml_text(elem: ET.Element) -> str:
    return clean_ws("".join(elem.itertext()))


def render_table_wrap(tw: ET.Element) -> str:
    label = iter_xml_text(tw.find("label")) if tw.find("label") is not None else "Table"
    caption = iter_xml_text(tw.find("caption")) if tw.find("caption") is not None else ""
    lines = [f"### {label}: {caption}".strip(": ")]
    for tbl in tw.findall(".//table"):
        rows: List[List[str]] = []
        for tr in tbl.findall(".//tr"):
            cells = [iter_xml_text(c).replace("|", "/") for c in tr if c.tag.endswith(("th", "td"))]
            if cells:
                rows.append(cells)
        if not rows:
            continue
        ncol = max(len(r) for r in rows)
        norm_rows = [r + [""] * (ncol - len(r)) for r in rows]
        lines.append("| " + " | ".join(norm_rows[0]) + " |")
        lines.append("| " + " | ".join(["---"] * ncol) + " |")
        for r in norm_rows[1:]:
            lines.append("| " + " | ".join(r) + " |")
    return "\n".join(lines)


def write_manifest_and_chunks(
    out_dir: Path,
    meta: Dict[str, object],
    chunks: List[str],
) -> Dict[str, object]:
    out_dir.mkdir(parents=True, exist_ok=True)
    chunk_files = []
    for idx, content in enumerate(chunks, start=1):
        content = transliterate_greek(content)
        cpath = out_dir / f"chunk_{idx:03d}.md"
        cpath.write_text(content, encoding="utf-8")
        chunk_files.append({
            "chunk_index": idx,
            "path": str(cpath),
            "bytes": len(content.encode("utf-8")),
            "quant_score": score_quant_density(content),
        })
    ranked = sorted(chunk_files, key=lambda c: c["quant_score"], reverse=True)
    manifest = {
        **meta,
        "chunk_count": len(chunk_files),
        "top_quant_chunk_paths": [c["path"] for c in ranked[:5]],
        "chunks": chunk_files,
    }
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def chunk_xml(xml_path: Path, max_chunk_bytes: int) -> Dict[str, object]:
    tree = ET.parse(str(xml_path))
    root = tree.getroot()
    title_el = root.find(".//article-title")
    title = iter_xml_text(title_el) if title_el is not None else xml_path.parent.name
    ids: Dict[str, str] = {}
    for aid in root.findall(".//article-meta/article-id"):
        t = aid.attrib.get("pub-id-type", "")
        if t and aid.text:
            ids[t] = aid.text.strip()

    blocks: List[str] = [f"# {title}\nIDs: {json.dumps(ids)}\n"]
    for abs_el in root.findall(".//article-meta/abstract"):
        txt = iter_xml_text(abs_el)
        if txt:
            blocks.append(f"## Abstract\n{txt}\n")
    body = root.find(".//body")
    if body is not None:
        for sec_idx, sec in enumerate(body.findall(".//sec"), start=1):
            stitle_el = sec.find("title")
            stitle = iter_xml_text(stitle_el) if stitle_el is not None else f"Section {sec_idx}"
            parts = [f"## {stitle}"]
            for child in sec:
                tag = child.tag.split("}")[-1]
                if tag == "p":
                    ptxt = iter_xml_text(child)
                    if ptxt:
                        parts.append(ptxt)
                elif tag == "table-wrap":
                    parts.append(render_table_wrap(child))
            if len(parts) > 1:
                blocks.append("\n\n".join(parts) + "\n")
        for tw in root.findall(".//floats-group/table-wrap"):
            blocks.append(render_table_wrap(tw) + "\n")

    chunks = split_blocks_to_chunks(blocks, max_chunk_bytes)
    return write_manifest_and_chunks(
        xml_path.parent / "chunks",
        {"title": title, "ids": ids, "source_format": "jats_xml", "source_file": str(xml_path)},
        chunks,
    )


def chunk_pdf(pdf_path: Path, max_chunk_bytes: int, corpus_lookup: Dict[str, dict]) -> Dict[str, object]:
    pages = extract_pdf_text_pages(pdf_path)
    if not pages:
        return {"chunk_count": 0}
    folder_id = pdf_path.parent.name
    meta_row = corpus_lookup.get(folder_id) or {}
    title = meta_row.get("title") or folder_id
    ids = {
        k: meta_row.get(k)
        for k in ("doi", "arxiv_id", "osti_id", "ntrs_id", "pmcid", "openalex_id")
        if meta_row.get(k)
    }
    blocks = [f"# {title}\nIDs: {json.dumps(ids)}\n", *pages]
    chunks = split_blocks_to_chunks(blocks, max_chunk_bytes)
    return write_manifest_and_chunks(
        pdf_path.parent / "chunks",
        {"title": title, "ids": ids, "source_format": "pdf", "source_file": str(pdf_path)},
        chunks,
    )


def load_corpus_lookup(manifests_dir: Path) -> Dict[str, dict]:
    lookup: Dict[str, dict] = {}
    idx = manifests_dir / "corpus_index.jsonl"
    if not idx.is_file():
        return lookup
    for ln in idx.read_text(encoding="utf-8").splitlines():
        if not ln.strip():
            continue
        row = json.loads(ln)
        rel = row.get("vault_relpath") or ""
        if rel:
            lookup[Path(rel).parent.name] = row
    return lookup


def main() -> int:
    parser = argparse.ArgumentParser(description="Chunk downloaded JATS XML & PDFs into <=24KB Markdown.")
    parser.add_argument("--repo-root", default=".", help="Path to material-simulator repository")
    parser.add_argument("--max-bytes", type=int, default=22_000, help="Max UTF-8 bytes per chunk")
    args = parser.parse_args()

    repo = Path(args.repo_root).resolve()
    papers_root = repo / "vault_staging" / "papers"
    lookup = load_corpus_lookup(repo / "research" / "manifests")

    xmls = sorted(papers_root.rglob("main.xml"))
    pdfs = sorted(papers_root.rglob("main.pdf"))

    ok_xml = ok_pdf = total_chunks = 0
    for xp in xmls:
        try:
            m = chunk_xml(xp, args.max_bytes)
            if m.get("chunk_count", 0):
                ok_xml += 1
                total_chunks += int(m["chunk_count"])
        except Exception as exc:
            print(f"WARN XML failed {xp}: {exc}", file=sys.stderr)

    for pp in pdfs:
        try:
            m = chunk_pdf(pp, args.max_bytes, lookup)
            if m.get("chunk_count", 0):
                ok_pdf += 1
                total_chunks += int(m["chunk_count"])
        except Exception as exc:
            print(f"WARN PDF failed {pp}: {exc}", file=sys.stderr)

    print(json.dumps({
        "xml_chunked": ok_xml,
        "pdf_chunked": ok_pdf,
        "total_articles_chunked": ok_xml + ok_pdf,
        "total_chunks": total_chunks,
    }, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
