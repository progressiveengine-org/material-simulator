#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Multi-source scientific literature harvester for Material Simulator.

Queries 5 sanctioned open-access APIs obeying all Terms of Use and rate limits:
  1. arXiv (official skill CLI: search_arxiv.py / download_paper.py)
  2. OpenAlex (official skill CLI: openalex_cli.py)
  3. Europe PMC (official skill CLI: europepmc_api.py)
  4. OSTI.gov (U.S. DOE public scientific/technical reports: Sandia, LANL, LLNL, ORNL, Argonne)
  5. NASA NTRS (public NASA technical reports server)

Enforces strict local disk safety floor so the local NVMe stays a tiny buffer
before flushing packed `.tar.gz` bundles to the 30 TB Google Drive vault.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import time
import unicodedata
import urllib.parse
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional

from vault_db import VaultDB

SKILLS_ROOT = Path("/home/user/.gemini/config/plugins/scientific-literature/skills")
EUROPEPMC_CLI = SKILLS_ROOT / "literature_search_europepmc/scripts/europepmc_api.py"
OPENALEX_CLI = SKILLS_ROOT / "literature_search_openalex/scripts/openalex_cli.py"
ARXIV_SEARCH_CLI = SKILLS_ROOT / "literature_search_arxiv/scripts/search_arxiv.py"
ARXIV_DL_CLI = SKILLS_ROOT / "literature_search_arxiv/scripts/download_paper.py"

HTTP_UA = "MaterialSimulatorHarvester/0.1 (AGPL-3.0-only; https://github.com/progressiveengine-org/material-simulator)"


def sanitize_english_only_text(text: str) -> str:
    """Keep strictly English/Latin letters (including proper-name diacritics) and
    replace Greek symbols with spelled ASCII names so Git manifests stay English-only."""
    if not text:
        return ""
    extra_latin = frozenset("ÆæŒœØøŁłĐđÞþÐðßẞ")
    greek_map = {
        "\u03b1": "alpha", "\u03b2": "beta", "\u03b3": "gamma", "\u03b4": "delta", "\u03b5": "epsilon",
        "\u03b6": "zeta", "\u03b7": "eta", "\u03b8": "theta", "\u03b9": "iota", "\u03ba": "kappa",
        "\u03bb": "lambda", "\u03bc": "mu", "\u03bd": "nu", "\u03be": "xi", "\u03bf": "omicron",
        "\u03c0": "pi", "\u03c1": "rho", "\u03c3": "sigma", "\u03c2": "sigma", "\u03c4": "tau",
        "\u03c5": "upsilon", "\u03c6": "phi", "\u03c7": "chi", "\u03c8": "psi", "\u03c9": "omega",
        "\u0391": "Alpha", "\u0392": "Beta", "\u0393": "Gamma", "\u0394": "Delta", "\u0398": "Theta",
        "\u039b": "Lambda", "\u039c": "Mu", "\u03a0": "Pi", "\u03a3": "Sigma", "\u03a6": "Phi",
        "\u03a8": "Psi", "\u03a9": "Omega", "\u00b5": "mu",
    }
    out: List[str] = []
    for ch in text:
        if ch in greek_map:
            out.append(greek_map[ch])
            continue
        cat = unicodedata.category(ch)
        if not cat.startswith("L"):
            out.append(ch)
            continue
        code = ord(ch)
        if (65 <= code <= 90) or (97 <= code <= 122) or ch in extra_latin:
            out.append(ch)
            continue
        decomp = unicodedata.normalize("NFKD", ch)
        if len(decomp) >= 2 and ((65 <= ord(decomp[0]) <= 90) or (97 <= ord(decomp[0]) <= 122)):
            if all(unicodedata.category(c) == "Mn" for c in decomp[1:]) and unicodedata.name(ch, "").startswith("LATIN "):
                out.append(ch)
                continue
        out.append(" ")
    return " ".join("".join(out).split())


def reconstruct_openalex_abstract(inv_index: Optional[Dict[str, List[int]]]) -> str:
    if not inv_index or not isinstance(inv_index, dict):
        return ""
    pos_map: Dict[int, str] = {}
    for word, positions in inv_index.items():
        for pos in positions:
            pos_map[pos] = word
    if not pos_map:
        return ""
    return " ".join(pos_map[i] for i in sorted(pos_map.keys()))


def run_uv(script: Path, args: List[str], timeout: int = 60) -> subprocess.CompletedProcess:
    cmd = ["uv", "run", str(script), *args]
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, check=False)
    except subprocess.TimeoutExpired as exc:
        return subprocess.CompletedProcess(cmd, returncode=124, stdout="", stderr=f"Timeout after {timeout}s: {exc}")


def http_get_json(url: str, timeout: int = 20) -> Any:
    req = urllib.request.Request(url, headers={"User-Agent": HTTP_UA, "Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8", errors="replace"))


def http_download_pdf(url: str, out_path: Path, max_bytes: int = 20 * 1024 * 1024, timeout: int = 25) -> bool:
    req = urllib.request.Request(url, headers={"User-Agent": HTTP_UA, "Accept": "application/pdf,*/*"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            head = resp.read(5)
            if head != b"%PDF-":
                return False
            out_path.parent.mkdir(parents=True, exist_ok=True)
            total = len(head)
            with out_path.open("wb") as fh:
                fh.write(head)
                while True:
                    chunk = resp.read(65536)
                    if not chunk:
                        break
                    total += len(chunk)
                    if total > max_bytes:
                        fh.close()
                        out_path.unlink(missing_ok=True)
                        return False
                    fh.write(chunk)
        return out_path.exists() and out_path.stat().st_size > 1500
    except Exception:
        out_path.unlink(missing_ok=True)
        return False


def harvest_arxiv(db: VaultDB, domain: Dict[str, Any], max_results: int) -> int:
    total = 0
    for q in (domain["queries"].get("arxiv") or []):
        res = run_uv(
            ARXIV_SEARCH_CLI,
            ["--query", q, "--max_results", str(max_results), "--sort_by", "relevance"],
            timeout=45,
        )
        if res.returncode != 0 or not res.stdout.strip():
            db.log_run("arxiv", domain["id"], q, 0, 0, "error", (res.stderr or res.stdout)[:400])
            continue
        try:
            data = json.loads(res.stdout)
        except json.JSONDecodeError as exc:
            db.log_run("arxiv", domain["id"], q, 0, 0, "error", str(exc))
            continue
        papers = data.get("papers") or []
        upserted = 0
        for p in papers:
            aid = str(p.get("id") or "").strip()
            pub = str(p.get("published") or "")
            year = int(pub[:4]) if len(pub) >= 4 and pub[:4].isdigit() else None
            authors = [sanitize_english_only_text(a) for a in (p.get("authors") or [])]
            db.upsert_paper({
                "doi": p.get("doi"),
                "arxiv_id": aid,
                "title": sanitize_english_only_text(p.get("title") or ""),
                "authors": authors,
                "year": year,
                "venue": sanitize_english_only_text(p.get("journal_ref") or f"arXiv:{p.get('primary_category', '')}"),
                "publisher": "arXiv",
                "cited_by_count": 0,
                "abstract": sanitize_english_only_text(p.get("summary") or ""),
                "is_oa": True,
                "oa_status": "arxiv_preprint",
                "license": "arXiv",
                "source_api": "arxiv",
                "source_url": f"https://arxiv.org/abs/{aid}" if aid else "",
                "pdf_url": p.get("pdf_url") or (f"https://arxiv.org/pdf/{aid}.pdf" if aid else ""),
                "xml_available": False,
                "domain_ids": [domain["id"]],
                "tier": domain["tier"],
            })
            upserted += 1
        db.log_run("arxiv", domain["id"], q, int(data.get("results_count") or len(papers)), upserted, "done")
        total += upserted
    db.conn.commit()
    return total


def harvest_openalex(db: VaultDB, domain: Dict[str, Any], per_page: int) -> int:
    total = 0
    select_fields = (
        "id,doi,display_name,publication_year,cited_by_count,open_access,"
        "primary_location,best_oa_location,authorships,abstract_inverted_index,ids"
    )
    for q in (domain["queries"].get("openalex") or []):
        res = run_uv(
            OPENALEX_CLI,
            [
                "filter", "works",
                "--search", q,
                "--sort", "cited_by_count:desc",
                "--per-page", str(per_page),
                "--select", select_fields,
            ],
            timeout=45,
        )
        if res.returncode != 0 or not res.stdout.strip():
            db.log_run("openalex", domain["id"], q, 0, 0, "error", (res.stderr or res.stdout)[:400])
            continue
        try:
            data = json.loads(res.stdout)
        except json.JSONDecodeError as exc:
            db.log_run("openalex", domain["id"], q, 0, 0, "error", str(exc))
            continue
        results = data.get("results") or []
        upserted = 0
        for item in results:
            oa_info = item.get("open_access") or {}
            best_oa = item.get("best_oa_location") or {}
            prim_loc = item.get("primary_location") or {}
            src_info = (prim_loc.get("source") or {})
            ids_info = item.get("ids") or {}
            authors = []
            for au in (item.get("authorships") or []):
                nm = (au.get("author") or {}).get("display_name") or ""
                if nm:
                    authors.append(sanitize_english_only_text(nm))
            is_oa = bool(oa_info.get("is_oa"))
            pmid_raw = ids_info.get("pmid") or ""
            pmid = pmid_raw.rstrip("/").split("/")[-1] if pmid_raw else None
            pmcid_raw = ids_info.get("pmcid") or ""
            pmcid = pmcid_raw.rstrip("/").split("/")[-1].upper() if pmcid_raw else None
            doi = item.get("doi")
            pdf_url = best_oa.get("pdf_url") or oa_info.get("oa_url") or ""
            src_url = doi or item.get("id") or ""
            abstract_txt = reconstruct_openalex_abstract(item.get("abstract_inverted_index"))
            db.upsert_paper({
                "doi": doi,
                "pmid": pmid,
                "pmcid": pmcid,
                "openalex_id": item.get("id"),
                "title": sanitize_english_only_text(item.get("display_name") or ""),
                "authors": authors,
                "year": item.get("publication_year"),
                "venue": sanitize_english_only_text(src_info.get("display_name") or ""),
                "publisher": sanitize_english_only_text(src_info.get("host_organization_name") or ""),
                "cited_by_count": int(item.get("cited_by_count") or 0),
                "abstract": sanitize_english_only_text(abstract_txt),
                "is_oa": is_oa,
                "oa_status": oa_info.get("oa_status") or ("oa" if is_oa else "closed"),
                "license": best_oa.get("license") or "",
                "source_api": "openalex",
                "source_url": src_url,
                "pdf_url": pdf_url,
                "xml_available": bool(pmcid and is_oa),
                "domain_ids": [domain["id"]],
                "tier": domain["tier"],
            })
            upserted += 1
        meta_count = int((data.get("meta") or {}).get("count") or len(results))
        db.log_run("openalex", domain["id"], q, meta_count, upserted, "done")
        total += upserted
    db.conn.commit()
    return total


def harvest_europepmc(db: VaultDB, domain: Dict[str, Any], max_results: int, tmpdir: Path) -> int:
    total = 0
    for idx, q in enumerate(domain["queries"].get("europepmc") or []):
        out_file = tmpdir / f"epmc_{domain['id']}_{idx}.json"
        res = run_uv(
            EUROPEPMC_CLI,
            ["search", q, "--max_results", str(max_results), "--sort", "CITED desc", "--output", str(out_file)],
            timeout=45,
        )
        if res.returncode != 0 or not out_file.exists():
            db.log_run("europepmc", domain["id"], q, 0, 0, "error", (res.stderr or res.stdout)[:400])
            continue
        data = json.loads(out_file.read_text(encoding="utf-8"))
        results = data.get("results") or []
        upserted = 0
        for item in results:
            authors = []
            for a in (item.get("authorList", {}).get("author") or []):
                name = a.get("fullName") or a.get("lastName") or ""
                if name:
                    authors.append(sanitize_english_only_text(name))
            pmcid = item.get("pmcid")
            pmid = item.get("pmid")
            doi = item.get("doi")
            is_oa = str(item.get("isOpenAccess", "")).upper() == "Y" or bool(pmcid)
            url = (
                f"https://europepmc.org/article/PMC/{pmcid}" if pmcid else
                (f"https://doi.org/{doi}" if doi else (f"https://pubmed.ncbi.nlm.nih.gov/{pmid}/" if pmid else ""))
            )
            db.upsert_paper({
                "doi": doi,
                "pmid": pmid,
                "pmcid": pmcid,
                "title": sanitize_english_only_text(item.get("title") or ""),
                "authors": authors,
                "year": int(item["pubYear"]) if str(item.get("pubYear", "")).isdigit() else None,
                "venue": sanitize_english_only_text(item.get("journalTitle") or ""),
                "cited_by_count": int(item.get("citedByCount") or 0),
                "abstract": sanitize_english_only_text(item.get("abstractText") or ""),
                "is_oa": is_oa,
                "oa_status": "europepmc_oa" if is_oa else "closed",
                "source_api": "europepmc",
                "source_url": url,
                "xml_available": bool(pmcid and is_oa),
                "domain_ids": [domain["id"]],
                "tier": domain["tier"],
            })
            upserted += 1
        db.log_run("europepmc", domain["id"], q, int(data.get("hitCount") or len(results)), upserted, "done")
        total += upserted
    db.conn.commit()
    return total


def harvest_osti(db: VaultDB, domain: Dict[str, Any], rows: int) -> int:
    """Query U.S. DOE OSTI.gov API (Sandia, LANL, LLNL, ORNL, Argonne public reports)."""
    total = 0
    for q in (domain["queries"].get("osti") or []):
        params = urllib.parse.urlencode({"q": q, "rows": rows, "has_fulltext": "true"})
        url = f"https://www.osti.gov/api/v1/records?{params}"
        try:
            items = http_get_json(url, timeout=20)
        except Exception as exc:
            db.log_run("osti", domain["id"], q, 0, 0, "error", str(exc)[:400])
            continue
        if not isinstance(items, list):
            db.log_run("osti", domain["id"], q, 0, 0, "error", "unexpected JSON format")
            continue
        upserted = 0
        for it in items:
            oid = str(it.get("osti_id") or "").strip()
            if not oid:
                continue
            links = it.get("links") or []
            pdf_url = ""
            src_url = f"https://www.osti.gov/biblio/{oid}"
            for lk in links:
                rel = (lk.get("rel") or "").lower()
                href = lk.get("href") or ""
                if rel == "fulltext" and href:
                    pdf_url = href
                    break
            if not pdf_url:
                pdf_url = f"https://www.osti.gov/servlets/purl/{oid}"
            pub_date = str(it.get("publication_date") or "")
            year = int(pub_date[:4]) if len(pub_date) >= 4 and pub_date[:4].isdigit() else None
            raw_authors = it.get("authors") or []
            authors = [sanitize_english_only_text(str(a)) for a in raw_authors[:12]]
            orgs = it.get("research_orgs") or []
            venue = sanitize_english_only_text(
                it.get("journal_name") or (orgs[0] if orgs else "U.S. DOE OSTI Technical Report")
            )
            db.upsert_paper({
                "doi": it.get("doi"),
                "osti_id": oid,
                "title": sanitize_english_only_text(it.get("title") or ""),
                "authors": authors,
                "year": year,
                "venue": venue,
                "publisher": "U.S. Department of Energy OSTI",
                "cited_by_count": 0,
                "abstract": sanitize_english_only_text(it.get("description") or ""),
                "is_oa": True,
                "oa_status": "osti_doe_public",
                "license": "US-DOE-OSTI-Public",
                "source_api": "osti",
                "source_url": src_url,
                "pdf_url": pdf_url,
                "xml_available": False,
                "domain_ids": [domain["id"]],
                "tier": domain["tier"],
            })
            upserted += 1
        db.log_run("osti", domain["id"], q, len(items), upserted, "done")
        total += upserted
        time.sleep(0.35)
    db.conn.commit()
    return total


def harvest_ntrs(db: VaultDB, domain: Dict[str, Any], size: int) -> int:
    """Query NASA Technical Reports Server (NTRS) public API."""
    total = 0
    for q in (domain["queries"].get("ntrs") or []):
        params = urllib.parse.urlencode({"q": q, "size": size})
        url = f"https://ntrs.nasa.gov/api/citations/search?{params}"
        try:
            data = http_get_json(url, timeout=20)
        except Exception as exc:
            db.log_run("ntrs", domain["id"], q, 0, 0, "error", str(exc)[:400])
            continue
        results = data.get("results") or []
        upserted = 0
        for it in results:
            nid = str(it.get("id") or "").strip()
            if not nid:
                continue
            pdf_url = ""
            for dl in (it.get("downloads") or []):
                links = dl.get("links") or {}
                if links.get("pdf"):
                    pdf_url = f"https://ntrs.nasa.gov{links['pdf']}"
                    break
                if links.get("fulltext"):
                    pdf_url = f"https://ntrs.nasa.gov{links['fulltext']}"
                    break
            is_oa = bool(pdf_url) and str(it.get("distribution") or "").upper() == "PUBLIC"
            authors = []
            for au in (it.get("authorAffiliations") or [])[:12]:
                nm = ((au.get("meta") or {}).get("author") or {}).get("name") or ""
                if nm:
                    authors.append(sanitize_english_only_text(nm))
            pub_date = ""
            pubs = it.get("publications") or []
            if pubs and isinstance(pubs[0], dict):
                pub_date = str(pubs[0].get("publicationDate") or "")
            if not pub_date:
                pub_date = str(it.get("created") or "")
            year = int(pub_date[:4]) if len(pub_date) >= 4 and pub_date[:4].isdigit() else None
            db.upsert_paper({
                "ntrs_id": nid,
                "title": sanitize_english_only_text(it.get("title") or ""),
                "authors": authors,
                "year": year,
                "venue": sanitize_english_only_text(it.get("stiTypeDetails") or "NASA Technical Report"),
                "publisher": "NASA NTRS",
                "cited_by_count": 0,
                "abstract": sanitize_english_only_text(it.get("abstract") or ""),
                "is_oa": is_oa,
                "oa_status": "nasa_ntrs_public" if is_oa else "restricted",
                "license": "US-Gov-NASA-Public" if is_oa else "",
                "source_api": "ntrs",
                "source_url": f"https://ntrs.nasa.gov/citations/{nid}",
                "pdf_url": pdf_url,
                "xml_available": False,
                "domain_ids": [domain["id"]],
                "tier": domain["tier"],
            })
            upserted += 1
        db.log_run("ntrs", domain["id"], q, int((data.get("stats") or {}).get("total") or len(results)), upserted, "done")
        total += upserted
        time.sleep(0.35)
    db.conn.commit()
    return total


def round_robin_by_domain(rows: List[Any], limit: int, allowed_domains: Optional[set[str]] = None) -> List[Any]:
    by_dom: Dict[str, List[Any]] = {}
    for r in rows:
        doms = json.loads(r["domain_ids_json"] or '["M01"]')
        if allowed_domains is not None:
            matched = [d for d in doms if d in allowed_domains]
            if not matched:
                continue
            d = matched[0]
        else:
            d = doms[0] if doms else "M01"
        by_dom.setdefault(d, []).append(r)
    selected: List[Any] = []
    seen = set()
    idx = 0
    while len(selected) < limit and by_dom:
        progressed = False
        for d in sorted(by_dom.keys()):
            if idx < len(by_dom[d]):
                cand = by_dom[d][idx]
                if cand["paper_key"] not in seen:
                    seen.add(cand["paper_key"])
                    selected.append(cand)
                    progressed = True
                    if len(selected) >= limit:
                        break
        if not progressed:
            break
        idx += 1
    return selected


def download_oa_fulltexts(
    db: VaultDB,
    vault_dir: Path,
    max_arxiv: int,
    max_osti: int,
    max_ntrs: int,
    max_xml: int,
    min_free_gb: float = 3.5,
    allowed_domains: Optional[set[str]] = None,
    prefer_recent_upsert: bool = False,
) -> Dict[str, int]:
    """Download balanced per-domain OA full texts while respecting local disk floor."""
    stats = {"arxiv_pdf": 0, "osti_pdf": 0, "ntrs_pdf": 0, "epmc_xml": 0, "stopped_low_disk": 0}
    order_clause = "updated_utc DESC, tier ASC, year DESC" if prefer_recent_upsert else "tier ASC, year DESC"

    def has_disk_headroom() -> bool:
        free_gb = shutil.disk_usage(str(vault_dir)).free / (1024 ** 3)
        if free_gb < min_free_gb:
            stats["stopped_low_disk"] = 1
            print(f"  [DISK GUARD] Free space {free_gb:.2f} GiB < {min_free_gb:.2f} GiB; pausing downloads.", flush=True)
            return False
        return True

    # 1. arXiv PDFs
    arxiv_cands = db.conn.execute(
        f"""
        SELECT paper_key, arxiv_id, domain_ids_json, year
        FROM papers
        WHERE is_oa = 1 AND arxiv_id IS NOT NULL AND arxiv_id != '' AND download_status != 'downloaded'
        ORDER BY {order_clause}
        LIMIT 300
        """
    ).fetchall()
    for r in round_robin_by_domain(arxiv_cands, max_arxiv, allowed_domains):
        if not has_disk_headroom():
            break
        doms = json.loads(r["domain_ids_json"] or '["M01"]')
        dom = next((d for d in doms if allowed_domains is None or d in allowed_domains), doms[0])
        year = str(r["year"] or "unknown")
        aid = str(r["arxiv_id"]).strip()
        rel = Path("papers") / dom / year / f"arxiv_{aid.replace('/', '_')}" / "main.pdf"
        out_path = vault_dir / rel
        out_path.parent.mkdir(parents=True, exist_ok=True)
        res = run_uv(ARXIV_DL_CLI, ["--id", aid, "--format", "pdf", "--output", str(out_path)], timeout=30)
        if res.returncode == 0 and out_path.exists() and out_path.stat().st_size > 1500 and out_path.read_bytes()[:5] == b"%PDF-":
            sha = hashlib.sha256(out_path.read_bytes()).hexdigest()
            db.mark_downloaded(r["paper_key"], str(rel), sha)
            stats["arxiv_pdf"] += 1
            print(f"  [ARXIV OK] {dom} {aid} ({out_path.stat().st_size // 1024} KB)", flush=True)
        else:
            out_path.unlink(missing_ok=True)

    # 2. OSTI.gov DOE Public Technical Reports (Sandia / LANL / LLNL / ORNL)
    osti_cands = db.conn.execute(
        f"""
        SELECT paper_key, osti_id, pdf_url, domain_ids_json, year
        FROM papers
        WHERE is_oa = 1 AND osti_id IS NOT NULL AND osti_id != '' AND pdf_url != '' AND download_status != 'downloaded'
        ORDER BY {order_clause}
        LIMIT 300
        """
    ).fetchall()
    for r in round_robin_by_domain(osti_cands, max_osti, allowed_domains):
        if not has_disk_headroom():
            break
        doms = json.loads(r["domain_ids_json"] or '["M01"]')
        dom = next((d for d in doms if allowed_domains is None or d in allowed_domains), doms[0])
        year = str(r["year"] or "unknown")
        oid = str(r["osti_id"]).strip()
        rel = Path("papers") / dom / year / f"osti_{oid}" / "main.pdf"
        out_path = vault_dir / rel
        if http_download_pdf(r["pdf_url"], out_path):
            sha = hashlib.sha256(out_path.read_bytes()).hexdigest()
            db.mark_downloaded(r["paper_key"], str(rel), sha)
            stats["osti_pdf"] += 1
            print(f"  [OSTI OK]  {dom} {oid} ({out_path.stat().st_size // 1024} KB)", flush=True)
        time.sleep(0.35)

    # 3. NASA NTRS Public Reports
    ntrs_cands = db.conn.execute(
        f"""
        SELECT paper_key, ntrs_id, pdf_url, domain_ids_json, year
        FROM papers
        WHERE is_oa = 1 AND ntrs_id IS NOT NULL AND ntrs_id != '' AND pdf_url != '' AND download_status != 'downloaded'
        ORDER BY {order_clause}
        LIMIT 250
        """
    ).fetchall()
    for r in round_robin_by_domain(ntrs_cands, max_ntrs, allowed_domains):
        if not has_disk_headroom():
            break
        doms = json.loads(r["domain_ids_json"] or '["M01"]')
        dom = next((d for d in doms if allowed_domains is None or d in allowed_domains), doms[0])
        year = str(r["year"] or "unknown")
        nid = str(r["ntrs_id"]).strip()
        rel = Path("papers") / dom / year / f"ntrs_{nid}" / "main.pdf"
        out_path = vault_dir / rel
        if http_download_pdf(r["pdf_url"], out_path):
            sha = hashlib.sha256(out_path.read_bytes()).hexdigest()
            db.mark_downloaded(r["paper_key"], str(rel), sha)
            stats["ntrs_pdf"] += 1
            print(f"  [NTRS OK]  {dom} {nid} ({out_path.stat().st_size // 1024} KB)", flush=True)
        time.sleep(0.35)

    # 4. Europe PMC JATS XML full texts
    epmc_cands = db.conn.execute(
        f"""
        SELECT paper_key, pmcid, domain_ids_json, year
        FROM papers
        WHERE is_oa = 1 AND xml_available = 1 AND pmcid IS NOT NULL AND download_status != 'downloaded'
        ORDER BY {order_clause}, cited_by_count DESC
        LIMIT 200
        """
    ).fetchall()
    for r in round_robin_by_domain(epmc_cands, max_xml, allowed_domains):
        if not has_disk_headroom():
            break
        doms = json.loads(r["domain_ids_json"] or '["M01"]')
        dom = next((d for d in doms if allowed_domains is None or d in allowed_domains), doms[0])
        year = str(r["year"] or "unknown")
        pmcid = str(r["pmcid"]).strip().upper()
        if pmcid.isdigit():
            pmcid = f"PMC{pmcid}"
        rel = Path("papers") / dom / year / f"pmc_{pmcid}" / "main.xml"
        out_path = vault_dir / rel
        out_path.parent.mkdir(parents=True, exist_ok=True)
        res = run_uv(EUROPEPMC_CLI, ["get_fulltext", pmcid, "--format", "xml", "--output", str(out_path)], timeout=25)
        if res.returncode == 0 and out_path.exists() and out_path.stat().st_size > 500:
            sha = hashlib.sha256(out_path.read_bytes()).hexdigest()
            db.mark_downloaded(r["paper_key"], str(rel), sha)
            stats["epmc_xml"] += 1
            print(f"  [XML OK]   {dom} {pmcid} ({out_path.stat().st_size // 1024} KB)", flush=True)
        else:
            out_path.unlink(missing_ok=True)

    db.conn.commit()
    return stats


def main() -> int:
    parser = argparse.ArgumentParser(description="Harvest multi-source open-access materials/physics literature.")
    parser.add_argument("--repo-root", default=".", help="Path to material-simulator repository")
    parser.add_argument("--tier", type=int, default=2, help="Max tier to harvest (1 or 2)")
    parser.add_argument("--domains", nargs="*", help="Optional subset of domain IDs (e.g. M01 M05)")
    parser.add_argument("--per-query", type=int, default=10, help="Max results per API query")
    parser.add_argument("--download-arxiv", type=int, default=18, help="Max arXiv PDFs to download")
    parser.add_argument("--download-osti", type=int, default=14, help="Max DOE OSTI PDFs to download")
    parser.add_argument("--download-ntrs", type=int, default=10, help="Max NASA NTRS PDFs to download")
    parser.add_argument("--download-xml", type=int, default=8, help="Max Europe PMC JATS XMLs to download")
    parser.add_argument("--min-free-gb", type=float, default=3.5, help="Minimum free local disk GiB floor")
    parser.add_argument("--skip-openalex", action="store_true", help="Skip OpenAlex queries")
    parser.add_argument("--download-only", action="store_true", help="Skip API searches; only download & export")
    args = parser.parse_args()

    repo_root = Path(args.repo_root).resolve()
    taxonomy = json.loads((repo_root / "research/taxonomy.json").read_text(encoding="utf-8"))
    vault_dir = repo_root / "vault_staging"
    db = VaultDB(vault_dir / "corpus.sqlite")

    if not args.download_only:
        selected = [
            d for d in taxonomy["domains"]
            if d["tier"] <= args.tier and (not args.domains or d["id"] in args.domains)
        ]
        with tempfile.TemporaryDirectory(prefix="ms_harvest_") as td:
            tmpdir = Path(td)
            for dom in selected:
                print(f"[Harvest] {dom['id']} ({dom['key']}) ...", flush=True)
                n_arx = harvest_arxiv(db, dom, min(args.per_query, 8))
                n_oa = 0 if args.skip_openalex else harvest_openalex(db, dom, min(args.per_query, 15))
                n_epmc = harvest_europepmc(db, dom, min(args.per_query, 8), tmpdir)
                n_osti = harvest_osti(db, dom, min(args.per_query, 8))
                n_ntrs = harvest_ntrs(db, dom, min(args.per_query, 8))
                print(
                    f"  -> arxiv={n_arx}, openalex={n_oa}, epmc={n_epmc}, osti={n_osti}, ntrs={n_ntrs}",
                    flush=True,
                )

    dl_stats = download_oa_fulltexts(
        db,
        vault_dir,
        max_arxiv=args.download_arxiv,
        max_osti=args.download_osti,
        max_ntrs=args.download_ntrs,
        max_xml=args.download_xml,
        min_free_gb=args.min_free_gb,
    )
    stats = db.export_manifests(repo_root / "research/manifests")
    db.close()

    print("HARVEST SUMMARY:", json.dumps({**stats, "downloads": dl_stats}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
