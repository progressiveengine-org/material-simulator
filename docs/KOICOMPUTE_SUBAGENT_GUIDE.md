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

## 2. Empirical Wave 1 Benchmark & Workflow Optimizations (2026-12-23)

Measured on Wave 1 across all 35 full-text PDF/JATS-XML papers (224 chunks spanning domains `M01`-`M16`) using **6x parallel stateful 2-paper workers** (`papers_per_worker=2`, `max_chunks_per_paper=4`, top quantitative-density chunk routing):

| Metric | Measured Wave 1 Result | Optimization Takeaway |
|---|---|---|
| **Articles Processed / Failed** | `35 / 35` (`0` failures) | Per-paper fault isolation inside stateful workers prevents single-turn hiccups from cancelling waves. |
| **Wall-Clock Throughput** | `310.94 s` (`8.88 s/article`; Waves 1-2: `7.67-7.71 s/article`) | Stateful 2-paper domain workers reuse the static prefix and finish ~2x faster per paper than stateless single-paper bursts. |
| **Verbatim Grounding Accuracy** | `351 / 355` (`98.87%`, only `4` quote mismatches) | Top-quantitative chunk scoring + file-path-only `read_file` prevents truncation and hallucination. |
| **Latin-Only Gate & Greek Symbol Fix** | `294` kept, `57` rejected solely for raw Greek letters (`alpha`/`sigma`/`mu`) in PDF quotes | Added deterministic Greek-to-ASCII transliteration in `doc_to_chunks.py` BEFORE chunking so Wave 2+ recovers those ~16% physics quotes cleanly without violating the Latin-only repository policy. |

### Planned Next Optimizations (Wave 2+)
- Test `papers_per_worker = 3` and `wave_size = 8` on Wave 2 to measure exact KoiCompute prompt-cache savings vs queue latency.
- Maintain deterministic regex/table-density scoring in `doc_to_chunks.py` to prioritize constitutive tables (Johnson-Cook `A, B, n, C, m`, JH-2, Mie-Gruneisen `c_0, s, Gamma_0`, elastic moduli, `K_Ic`/`G_c`, thermal `k, c_p`, Archard wear `K`).
