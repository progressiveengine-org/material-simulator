# KoiCompute & DeepSeek V4.1 Flash Subagent Workflow Guide

## 1. Operational Architecture & Empirically Measured Limits

On this workstation, all Antigravity subagents (`forceAllSubagents: true`) route through the local custom-models gateway to `api.koicompute.co` (`koicompute/deepseek/deepseek-v4.1-flash-1214`):

```text
Antigravity -> agy-request-shrinker (:24190)
            -> antigravity-custom-models (:24191, maxConcurrent=64, maxRpm=600)
            -> agy-koi-anthropic-proxy (:24193/koi/v1, Anthropic /v1/messages)
            -> api.koicompute.co (deepseek/deepseek-v4.1-flash-1214)
```

### Verified Rules for Maximum Throughput & Zero Truncation
1. **Never Inline Large Payloads into `agent(prompt=...)`**:
   - Antigravity truncates single inline `USER_REQUEST` prompts above ~`191.5 KB`.
   - Always pass **local file paths** to pre-chunked `<= 24 KB` Markdown files (`vault_staging/papers/.../chunks/chunk_001.md`) so the subagent reads slices cleanly via `read_file` and grows multi-turn context up to 500k+ tokens cleanly under the `3.8-4.0 MiB` Anthropic proxy cap.
2. **Concurrency Sweet Spot (`6-8` parallel workers per wave)**:
   - Respects upstream semaphore (`15` concurrent streams, `6` heavy JSON slots), avoiding HTTP 429 burst queuing while saturating throughput.
   - Multi-document stateful workers (`a = agent(STATIC_PREFIX)` called sequentially across 2-4 papers in one domain) lock in **90-97% prompt cache hits** (`$0.001 / 1M` cached input tokens).
3. **Pure-Text First (Zero Raw PDF Images by Default)**:
   - Deterministic Python (`tools/harvest/doc_to_chunks.py`) converts JATS XML, PDF (`pdftotext`/`pypdf`), and HTML full texts into clean UTF-8 Markdown chunks with preserved tables and page markers.
   - Images are escalated only when a critical stress-strain curve or phase diagram cannot be read from text, strictly obeying the single-image (`<= 950 KB`, `<= 1568px`) or multi-image (`<= 460k px` total) budget.
4. **Strict Anti-Hallucination & Verbatim Provenance Gate**:
   - Because DeepSeek V4.1 Flash is ultra-cheap but less rigorous than the lead architect model, every extracted physical/material constant MUST include:
     - `material_name`, `parameter_name`, `constitutive_model`, `numeric_value`, `unit` (SI preferred + original unit), `conditions` (temperature, strain rate, pressure, orientation), `chunk_file`, and an **exact `verbatim_quote` (25-220 chars)**.
   - Our deterministic Python verifier checks that `verbatim_quote` exists verbatim in `chunk_file` (normalized whitespace) and passes the strict Latin-only check (`tools/check_english_only.py`) before any record enters `research/extracted/`.

## 2. Empirical Wave 1 vs Wave 2 A/B Benchmark & Workflow Optimizations (2026-12-23)

Measured across **60 full-text PDF/JATS-XML papers** (`Wave 1`: 35 papers across `M01`-`M16`; `Wave 2`: 25 targeted press/casting/bending/crack/armor/gear papers) on KoiCompute `deepseek-v4.1-flash-1214`:

| Metric | Wave 1 (`papers_per_worker=2`, raw Greek) | Wave 2 (`papers_per_worker=3`, Greek -> ASCII) | Verified Optimal Rule (Wave 3+) |
|---|---|---|---|
| **Articles Processed / Failed** | `35 / 0` | `25 / 0` | Keep per-paper `try/except` isolation (`60/60` zero failures). |
| **Non-Latin Gate Rejections** | `57` (16% loss) | **`0` (0.0% loss)** | **Mandatory**: keep deterministic Greek-to-ASCII transliteration in `doc_to_chunks.py`. |
| **Verbatim Pass Rate** | `82.82%` (`294/355`) | **`98.19%` (`271/276`)** | Top-quantitative chunk scoring + transliteration yields `98%+` verified data. |
| **Verified Records / Paper** | `8.40` | **`10.84`** | `+29%` yield per article after recovering Greek-bearing physics equations/tables. |
| **Wall-Clock Throughput** | **`8.88 s/article`** (`7.67 s/art` full waves) | `14.06 s/article` (`13.41 s/art` Wave 1) | **Use `wave_size=6, papers_per_worker=2`**: ~1.55x faster than 3-paper workers because turn-3 context length and tail stragglers slow waves. |

### Locked-In Production Recipe (Validated Across Waves 3-13)
- **`wave_size = 6`**, **`papers_per_worker = 2`**, **`max_chunks_per_paper = 4`**, **`doc_to_chunks.py` Greek-to-ASCII transliteration + quantitative density ranking**:
  - **Wave 3**: `34/34` articles (`0` failures), `345` verified records, `96.91%` pass rate, `10.44 s/article`.
  - **Wave 4**: `31/31` articles (`0` failures), `283` verified records, `93.40%` pass rate, `11.01 s/article`.
  - **Wave 5**: `29/29` articles (`0` failures), `301` verified records, `96.47%` pass rate, `13.61 s/article`.
  - **Wave 6**: `27/27` articles (`0` failures), `265` verified records, `92.33%` pass rate, `9.35 s/article` (`7.00 s/article` in Wave 2).
  - **Wave 7**: `28/28` articles (`0` failures), `282` verified records, `91.56%` pass rate, `9.36 s/article` (`6.47 s/article` in Wave 2).
  - **Wave 8**: `32/32` articles (`0` failures), `301` verified records, `86.00%` pass rate (`97.7%` verbatim match), `10.50 s/article`.
  - **Wave 9**: `27/27` articles (`0` failures), `259` verified records, `92.83%` pass rate (`97.5%` verbatim match), `9.69 s/article` (`7.34 s/article` in Wave 1).
  - **Wave 10**: `29/29` articles (`0` failures), `298` verified records, **`99.33%` all-time record pass rate** (`0` non-Latin, `2` quote mismatches), `10.58 s/article` (`8.38 s/article` in Wave 2).
  - **Wave 11**: `26/26` articles (`0` failures), `199` verified records, `97.55%` pass rate (`0` quote mismatches, `5` non-Latin), **`7.47 s/article` all-time overall speed record** (`6.63 s/article` in Wave 1).
  - **Wave 12**: `23/23` articles (`0` failures), `166` verified records, `95.95%` pass rate, `8.30 s/article` (**`5.86 s/article` fastest full wave ever** in Wave 1).
  - **Wave 13**: `25/25` articles (`0` failures), `269` verified records, `91.81%` pass rate, `12.76 s/article` (`8.98 s/article` in Wave 1).
  - **Cumulative Waves 1-13**: **`371/371` articles (`0` failures)**, **`3,522` unique deduplicated verbatim-verified material & multiphysics records** (**`2,492` SI-normalized**), with every single domain `M01`-`M16` carrying **`109-350`** verified records.
