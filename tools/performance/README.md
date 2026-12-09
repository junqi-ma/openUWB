# tools/performance — performance measurement drivers

Serial, same-machine comparison rigs used for ABBA regression and kernel
benchmarks. Performance runs must stay serial (one child at a time) and
record commit, CPU, ISA, build flags, worker/queue settings and fixture
seed/hash; see AGENTS.md. Historical reports live in `docs/performance/`.

| Script | Responsibility |
| --- | --- |
| `abba_refactor_acceptance.py` | Phase 4 refactor acceptance: baseline build tree vs current HEAD, ABBA order (kernel AVX-512, steady pipeline, replay). |
| `run_avx512_abba.py` | AVX2 vs AVX-512 SC16 resampler ABBA driver (`benchmark_sc16_burst_core` per-window sequence). |
| `run_demod_sic_abba.py` | Phase-2 demod/SIC AVX2 vs AVX-512 ABBA driver (`bench_unified_timing`, same binary both arms). |
| `run_sc16_round2_matrix.py` | ABBA paired benchmark driver for the 2026-11-11 SC16 round-2 optimisation matrix (owns the formal matrix run). |
| `summarize_sc16_round2.py` | Turns a round-2 matrix output directory into report tables from `runs.csv` + recorded JSON paths. |
| `analyze_sc16_cost_split.py` | Per-window cost split from pipeline timers: resampler vs SIC vs sensing-CIR vs demod tail. |
| `compare_pipeline_windows.py` | Window-by-window comparison of two UHD SC16 pipeline result dumps (schema v1). |
| `run_equiripple_core_matrix.py` | ABBA core-kernel matrix for the 65/48 equiripple FIR experiment. |
| `run_equiripple_g2.py` | G2 sweep: float64 reference vs the C++ core over candidate tap sets, input modes and lengths. |
| `run_equiripple_g3.py` | G3 pipeline-level A/B of two 65/48 tap sets on the native-grid fixture. |

The three ABBA drivers formerly under `tools/perf/` moved here in Stage A
(2026-12-09); historical reports in `docs/performance/` still cite the old
paths as records of the runs they describe.
