# SVVP Open-Source Verilog Benchmark Report

## 1. Benchmark Methodology & Integrity Guarantees

This benchmark evaluates **SVVP (with Unified Shared-DAG Min-Cut Partitioning + Load-Aware Bidirectional Torus Multicast)** against **Verilator 5.054 (`1T`, `4T`, `8T`, `16T`, `32T`, plus `4×1T` / `8×1T` / `16×1T` independent-process spatial scaling)**, **Vivado 2025.2 XSim**, and **Icarus Verilog `vvp` 12.0** on an open-source MIT Verilog benchmark suite (`bench/open_duts/`).

1. **Benchmark Suite Composition (`bench/open_duts/`):**
   - **Third-party vendored RTL (MIT):** 10GbE networking RTL from Alex Forencich's [`verilog-ethernet`](https://github.com/alexforencich/verilog-ethernet) (`lfsr.v`, `eth_axis_rx.v`, `eth_axis_tx.v`, `axis_xgmii_rx_64.v`, `axis_eth_fcs_check_64.v`).
   - **Suite-authored hand-written Verilog RTL (MIT, `bench/open_duts/LICENSE`):** Spanning 97-op DSP blocks to 118K-op multi-engine SoCs: `open_4state_bus.v` (true 4-state `tri`/`tri0`/`tri1`/`wand`/`wor`/`==?`/`!=?`/power-on `X`), `open_dsp.v` (`open_fir32`, `open_cordic16`), `open_rv32im_soc.v` (RV32I + Zmmul core executing resident firmware, `1×`/`4×`/`8×`), `open_sha256.v` (FIPS 180-4 SHA-256, `1×`/`4×`), `open_aes128.v` (10-round FIPS 197 AES-128 with `GF((2^4)^2)` composite-field S-box, `1×`/`4×`), and `open_soc.v` (`open_eth_10g_rx_4x`, `open_soc_1x`, `open_soc_2x`).
   - Every source file is SHA-256 pinned in `bench/open_duts/MANIFEST.sha256`.
2. **Core-Module Known-Answer Test (KAT) Gate (`bench/open_duts/verify_kats.py`):**
   - Five KAT routines independently verify six core functional modules: `open_aes128` (FIPS 197 Appendix B & C.1), `open_sha256` (FIPS 180-4 `"abc"` & 2-block), `open_rv32im_soc` (Python RV32I+Zmmul reference simulator covering the resident firmware instruction subset), `open_fir32` & `open_cordic16` (impulse response and `cos/sin(pi/4)` within `1.81e-4`), and `axis_eth_fcs_check_64` (IEEE 802.3 CRC32 valid pass & corrupted reject).
3. **Identical Stimulus & Cross-Engine Golden Hash Verification (`bench/run_open_bench.py`):**
   - All engines run the same Verilog files, same XorShift64 stimulus sequence, and same 64-bit ARX `trace_hash_step` output hash check (sampled immediately before each rising clock edge in the generated testbenches; in 2-state mode, golden `X` maps to `0` and `Z` to `1`, whereas `open_4state_bus` runs in dual value/XZ `--four-state` mode preserving exact 4-state semantics).
   - **16 / 16 DUTs** passed bit-exact hash agreement on **live physical RFSoC 4x2 `8×8` silicon (`250.0 MHz`, `II = 1`)**, **Vivado 2025.2 XSim**, and **Icarus `vvp` 12.0** (`0` mismatches, `0` traps). **14 / 14** fitting DUTs (including native 4-state `open_4state_bus` and Mode 1 Bank A/B paged `open_soc_1x`) passed bit-exact hash agreement on **live physical PYNQ-Z2 `2×4` silicon (`100.0 MHz`, `II = 1`)**.
   - **15 / 15** 2-state DUTs passed bit-exact hash agreement on **Verilator 5.054 (`1T`, `4T`, `8T`, `16T`, `32T`)** (`-O3 -march=native`, `--x-initial 0`). For `K×1T` spatial scaling, verification runs in a separate pre-timed verification pass and all `K` timed processes run the same generated stimulus seed. On `open_4state_bus`, Verilator 5.054 exits with `%Error-UNSUPPORTED` on multi-driver `wand`/`wor` tristates, whereas live SVVP silicon (both boards), Vivado 2025.2 XSim, and Icarus 12.0 all match `0x5fbd0327fab66a72` bit-for-bit.
4. **Honest Measurement Boundaries:**
   - **Live Physical Silicon (Section 2):** Measured directly on physical AMD RFSoC 4x2 (`xczu48dr`, `8×8`, `249.998 MHz`, `II = 1`) and TUL PYNQ-Z2 (`xc7z020`, `2×4`, `100.000 MHz`, `II = 1`) via `svvpd` (median of 3 repeats per DUT, `0` mismatches, `0` traps). Both on-chip `run_clock` (**On-Chip**) and board-side Python/DMA (**Wall**) rates are reported below.
   - **Host Software Engines:** **Verilator 5.054**, **Vivado 2025.2 XSim** (`200–10,000` timed cycles), and **Icarus `vvp` 12.0** (`16–100,000` timed cycles) are measured wall-clock on a 112-thread Xeon host (Verilator reports median of 3 timed trials with on-chip-equivalent output hashing enabled). All speedup ratios below divide by full-precision raw `sim_cycles / sim_s` rather than rounded table display values.
   - **Architectural Scaling Model (Section 3) & Turnaround Projections (Section 6):** Projections for unshipped larger meshes (`80c`, `96c`, `128c`) and `1k–1M`-cycle turnarounds are explicitly labeled as model/extrapolations and separated from live silicon measurements. The RFSoC 4x2 (`64c`) model used `8,192`-word IMEM (all 16 DUTs fit in the shipped `4,096`-word IMEM with identical resident execution mode) and the PYNQ-Z2 model used `125.0 MHz` (shipped PYNQ-Z2 hardware runs at `100.0 MHz`).
   - No CPU TDP versus Vivado power ratios are reported.

## 2. Live Physical Silicon Throughput (`kHz`) Across All 16 DUTs

Live silicon rates below are measured directly on physical boards over `1,024`-cycle sustained runs (median of 3 repeats; `open_soc_1x` on PYNQ-Z2 runs in Mode 1 Bank A/B paged mode over `32` cycles). Because **On-Chip** (`run_clock`) captures the full hardware round-trip (`run_gate -> cmd_barrier4 -> execution -> final rsp`, roughly `30k–35k` cycles fixed overhead) and **Wall** (`run_ms` inside `svvpd`) additionally includes `~0.95 ms` of fixed per-call ARM Python/DMA setup and trace readback overhead, shorter `prog_len` (`pl`) DUTs amortize that fixed overhead on longer runs, while large DUTs (`open_aes128`, `open_soc_1x`, `open_soc_2x`, `open_aes128_4x`) already achieve **`95.8%` to `98.6%`** of theoretical `II = 1` peak on `run_clock` and up to **`89.9%`** of on-chip rate on wall time at `1,024` cycles.

| Benchmark DUT | Fused Ops | RFSoC `pl` | **RFSoC On-Chip (`kHz`)** | RFSoC Wall (`kHz`) | Z2 `pl` | **Z2 On-Chip / Wall (`kHz`)** | Icarus `vvp` (`kHz`) | XSim (`kHz`) | Ver 1T | Ver 8T | **Ver 16T** | **Ver 32T** | **RFSoC / `vvp`** | **RFSoC / XSim** | **RFSoC / V1T** | **RFSoC / V16T** |
| :--- | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `open_4state_bus` *(4-state)* | 220 | 173 | **1,233.6** | 569.1 | 146 | 564.0 / 242.2 | 6.076 | 1.659 | *UNSUP* | *UNSUP* | *UNSUP* | *UNSUP* | **`203×`** | **`743×`** | **4-state** | **4-state** |
| `eth_axis_rx` *(MIT)* | 157 | 57 | **2,907.1** | 794.8 | 80 | 897.3 / 279.2 | 12.622 | 1.767 | 4,597.1 | 2,848.7 | 2,511.9 | 2,432.4 | **`230×`** | **`1,646×`** | `0.63×` | **`1.16×`** |
| `axis_xgmii_rx_64` *(MIT)* | 540 | 152 | **1,383.4** | 617.9 | 160 | 522.4 / 226.3 | 2.187 | 1.692 | 3,160.4 | 2,258.4 | 1,938.8 | 1,970.1 | **`632×`** | **`818×`** | `0.44×` | `0.71×` |
| `axis_eth_fcs_check_64` *(MIT)* | 745 | 186 | **1,163.7** | 535.1 | 202 | 428.8 / 206.4 | 0.746 | 1.485 | 2,141.5 | 1,691.1 | 1,495.1 | 1,470.4 | **`1,560×`** | **`784×`** | `0.54×` | `0.78×` |
| `open_fir32` | 97 | 163 | **1,306.8** | 582.9 | 163 | 513.7 / 220.1 | 16.987 | 1.812 | 7,066.4 | 3,406.8 | 3,357.1 | 1,857.9 | **`77×`** | **`721×`** | `0.18×` | `0.39×` |
| `open_cordic16` | 437 | 218 | **1,015.2** | 511.6 | 209 | 416.1 / 206.0 | 10.600 | 1.783 | 4,609.4 | 2,246.2 | 1,603.9 | 2,152.2 | **`96×`** | **`569×`** | `0.22×` | `0.63×` |
| `open_rv32im_soc` | 462 | 337 | **684.1** | 410.4 | 334 | 273.7 / 159.3 | 17.050 | 1.703 | 5,559.6 | 3,289.5 | 3,179.8 | 3,294.8 | **`40×`** | **`402×`** | `0.12×` | `0.22×` |
| `open_sha256` | 1,356 | 449 | **522.4** | 356.8 | 450 | 207.8 / 136.8 | 1.905 | 0.842 | 2,718.2 | 1,417.0 | 1,268.0 | 1,368.0 | **`274×`** | **`620×`** | `0.19×` | `0.41×` |
| `open_rv32im_4x` | 1,852 | 348 | **663.8** | 406.0 | 396 | 234.4 / 149.3 | 5.443 | 0.884 | 2,643.2 | 1,408.9 | 1,228.3 | 1,238.2 | **`122×`** | **`751×`** | `0.25×` | `0.54×` |
| `open_rv32im_8x` | 3,700 | 362 | **640.3** | 407.8 | 550 | 172.2 / 120.6 | 2.483 | 0.336 | 1,404.2 | 1,085.7 | 404.9 | 305.5 | **`258×`** | **`1,903×`** | `0.46×` | **`1.58×`** |
| **`open_eth_10g_rx_4x`** *(MIT)* | **2,935** | 204 | **1,074.5** | 544.6 | 460 | 203.1 / 136.0 | 0.137 | 0.252 | 826.3 | 674.9 | 617.9 | 605.8 | **`7,858×`** | **`4,259×`** | **`1.30×`** | **`1.74×`** |
| `open_sha256_4x` | 5,480 | 432 | **542.4** | 357.1 | 876 | 110.1 / 86.4 | 0.394 | 0.271 | 911.0 | 1,087.1 | 505.2 | 480.1 | **`1,376×`** | **`2,005×`** | `0.60×` | **`1.07×`** |
| **`open_aes128`** | **29,438** | 660 | **362.9** | 274.6 | 3,945 | 25.1 / 23.7 | 0.0031 | 0.108 | 61.9 | 89.7 | 111.5 | 73.8 | **`116,754×`** | **`3,371×`** | **`5.86×`** | **`3.25×`** |
| **`open_soc_1x`** | **32,455** | 681 | **352.2** | 265.3 | 4,434 | 1.6 / 1.5 *(paged)* | 0.0025 | 0.046 | 60.1 | 131.7 | 103.9 | 42.7 | **`142,883×`** | **`7,654×`** | **`5.86×`** | **`3.39×`** |
| **`open_aes128_4x`** | **117,767** | 2,042 | **120.7** | 108.5 | *CAP*\* | *CAP*\* | 0.0007 | 0.0082 | 10.6 | 44.9 | 63.2 | 28.0 | **`168,657×`** | **`14,767×`** | **`11.38×`** | **`1.91×`** |
| **`open_soc_2x`** | **64,900** | 1,196 | **204.1** | 171.7 | *CAP*\* | *CAP*\* | 0.0009 | 0.0167 | 23.3 | 58.8 | 86.0 | 30.2 | **`235,391×`** | **`12,213×`** | **`8.76×`** | **`2.37×`** |

*\*`CAP`: On 8-core PYNQ-Z2 (`1,023`-word per-lane SHMEM spill capacity), 65K–118K-op `open_soc_2x` and `open_aes128_4x` exceed 8-core local spill capacity. All `RFSoC / ...` columns use RFSoC 4x2 On-Chip (`run_clock`) throughput divided by full-precision raw baseline rates.*

### Live Silicon Summary Geomeans (`1,024`-Cycle Runs, Unrounded Denominators)
- **Live Silicon vs. Icarus Verilog `vvp` 12.0 (unrounded `sim_cycles / sim_s`):** **`40×` to `235,391×`** across all 16 DUTs on RFSoC 4x2 (**`1,523×` geomean**) and **`16×` to `8,090×`** across all 14 fitting DUTs on PYNQ-Z2 (**`166×` geomean**).
- **Live Silicon vs. Vivado 2025.2 XSim (unrounded `sim_cycles / sim_s`):** **`402×` to `14,767×`** across all 16 DUTs on RFSoC 4x2 (**`1,693×` geomean**) and **`35×` to `805×`** across all 14 fitting DUTs on PYNQ-Z2 (**`276×` geomean**).
- **All 15 Two-State DUTs, Live RFSoC 4x2 (`250.0 MHz`, `II = 1`) vs. Verilator 5.054:**
  - On-chip `run_clock`: `0.81×` vs. `1T`, `1.01×` vs. `16T` (small single-engine blocks `< 2K` ops run faster in host CPU L1 cache).
  - Board-side wall-clock (`wall_eff_khz`): `0.47×` vs. `1T`, `0.59×` vs. `16T`.
- **7 Large Multi-Engine DUTs (`>= 2.9K` ops), Live RFSoC 4x2 vs. Verilator 5.054:**
  - **vs. Verilator `1T`:** **`2.76×`** on-chip / **`1.96×`** wall (up to **`11.38×`** on-chip / **`10.23×`** wall on `open_aes128_4x`).
  - **vs. Verilator `8T`:** **`1.73×`** on-chip / **`1.23×`** wall (up to **`4.05×`** on-chip on `open_aes128`).
  - **vs. Verilator `16T`:** **`2.04×`** on-chip / **`1.45×`** wall (up to **`3.39×`** on-chip on `open_soc_1x`, **`3.25×`** on-chip on `open_aes128`).
  - **vs. Verilator `32T`:** **`3.37×`** on-chip / **`2.40×`** wall (up to **`8.25×`** on-chip on `open_soc_1x`), where Verilator 5.054 exhibits barrier scaling collapse past `16T`.
- **Cross-Board Bit-Exact Agreement:** All 13 shared `1,024`-cycle resident hashes and all 14 shared `verify_cycles` hashes match bit-for-bit between physical RFSoC 4x2 (`8×8`) and physical PYNQ-Z2 (`2×4`).

## 3. Architectural Multi-Core Scaling Model (`64c` -> `80c` / `96c` / `128c`)

To evaluate multi-core scaling beyond the shipped `64c` RFSoC 4x2 target (no `80c`/`96c`/`128c` RTL is shipped in this repo), the table below lists asymptotic (`N -> inf`) schedule-model throughputs (`250.0 MHz` RFSoC, `125.0 MHz` OOC target for PYNQ-Z2):

| Benchmark DUT | RFSoC `64c` Model (`250M`) | `80c` Model (`250M`) | `96c` Model (`250M`) | `128c` Model (`250M`) | PYNQ-Z2 `8c` Model (`125M`) |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `open_4state_bus` | 1,443.5 | 1,443.5 | 1,443.5 | 1,443.5 | 855.4 |
| `eth_axis_rx` | 4,371.3 | 4,371.3 | 4,371.3 | 4,371.3 | 1,559.8 |
| `axis_xgmii_rx_64` | 1,643.4 | 1,643.4 | 1,643.4 | 1,643.4 | 780.8 |
| `axis_eth_fcs_check_64` | 1,343.2 | 1,343.2 | 1,343.2 | 1,343.2 | 618.5 |
| `open_fir32` | 1,533.4 | 1,533.4 | 1,533.4 | 1,533.4 | 766.7 |
| `open_cordic16` | 1,146.4 | 1,146.4 | 1,146.4 | 1,146.4 | 598.0 |
| `open_rv32im_soc` | 741.8 | 741.8 | 741.8 | 741.8 | 374.2 |
| `open_sha256` | 556.5 | 556.5 | 556.5 | 556.5 | 277.7 |
| `open_rv32im_4x` | 718.3 | 720.4 | 726.7 | 726.7 | 315.6 |
| `open_rv32im_8x` | 690.6 | 702.2 | 735.2 | 735.2 | 227.3 |
| `open_eth_10g_rx_4x` | 1,224.9 | 1,249.4 | 1,274.9 | 1,281.4 | 271.7 |
| `open_sha256_4x` | 578.5 | 574.6 | 574.6 | 574.6 | 142.7 |
| `open_aes128` | 378.7 | 364.9 | 362.3 | 361.7 | 31.7 *(res, `pl=3,945`)* |
| `open_soc_1x` | 367.0 | 364.4 | 364.9 | 363.8 | 1.97 *(paged)* |
| `open_aes128_4x` | 122.4 | 145.1 | 174.7 | 222.6 | *CAP* |
| `open_soc_2x` | 209.0 | 248.2 | 276.8 | 294.1 | *CAP* |

- **Large-mesh scaling (`64c -> 128c`, model):** `open_aes128_4x` projects `91%` parallel efficiency (`122.4 -> 222.6 kHz` at `250 MHz`).

## 4. Verilator `K×1T` Independent-Process Spatial Scaling vs. Live SVVP Silicon

To evaluate throughput-oriented regression farms, we ran `K = 4, 8, 16` simultaneous `1T` Verilator processes on the 112-thread Xeon (same generated stimulus seed, with hash verification run in a separate pass) and compared aggregate and per-instance throughput against a single live SVVP RFSoC 4x2 FPGA (`250.0 MHz`, `1,024`-cycle measured):

| Benchmark DUT | Ver `1T` `.text` (`text_bytes`) | Ver `1×1T` (`kHz`) | Ver `4×1T` agg *(per-inst)* | Ver `8×1T` agg *(per-inst)* | Ver `16×1T` agg *(per-inst)* | Per-Inst Drop (`16×1T / 1T`) | **Single RFSoC 4x2 On-Chip / Wall (`kHz`)** |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `open_rv32im_8x` | 0.33 MB | 1,404.2 | 3,215.4 *(803.9)* | 6,288.7 *(786.1)* | 11,461.9 *(716.4)* | `-49%` | 640.3 / 407.8 |
| `open_eth_10g_rx_4x` | 3.58 MB | 826.3 | 1,751.2 *(437.8)* | 3,188.5 *(398.6)* | 6,017.4 *(376.1)* | `-54%` | 1,074.5 / 544.6 |
| `open_sha256_4x` | 0.32 MB | 911.0 | 4,523.8 *(1,131.0)* | 10,183.2 *(1,272.9)* | 14,256.7 *(891.0)* | `-2%` | 542.4 / 357.1 |
| **`open_aes128`** | 1.55 MB | 61.9 | 212.1 *(53.0)* | 348.0 *(43.5)* | 578.9 *(36.2)* | `-42%` | **362.9** / 274.6 *(`1.04×` `8×1T` agg)* |
| **`open_soc_1x`** | 2.42 MB | 60.1 | 96.7 *(24.2)* | 234.5 *(29.3)* | 449.2 *(28.1)* | `-53%` | **352.2** / 265.3 *(`1.50×` `8×1T` agg)* |
| **`open_aes128_4x`** | 5.11 MB | 10.6 | 44.3 *(11.1)* | 82.1 *(10.3)* | **139.6** *(8.7)* | `-18%` | **120.7** / 108.5 *(`1.47×` `8×1T` agg, `13.9×` per-inst)* |
| **`open_soc_2x`** | 4.44 MB | 23.3 | 36.7 *(9.2)* | 62.9 *(7.9)* | **150.8** *(9.4)* | `-60%` | **204.1** / 171.7 *(`1.35×` `16×1T` agg, `21.7×` per-inst)* |

**Observed Scaling Behavior:** Across the large multi-engine benchmarks, running `16×1T` simultaneous Verilator processes lowers per-instance throughput by `2%` to `60%` (hypothesized to stem from shared L2/L3 cache and memory-bandwidth contention; no hardware PMC counters were collected). On `open_soc_2x`, a single live SVVP RFSoC 4x2 FPGA (`204.1 kHz` on-chip / `171.7 kHz` wall) outperforms all 16 simultaneous Xeon Verilator processes combined (`150.8 kHz` aggregate, `21.7×` faster per instance on `run_clock`); on `open_aes128_4x` (`120.7 kHz` vs. `139.6 kHz` `16×1T` agg), a single RFSoC 4x2 outperforms `8×1T` aggregate (`82.1 kHz`) while running `13.9×` faster per instance than `16×1T`.

## 5. Shared-DAG Min-Cut Partitioning + Torus Multicast Deduplication Impact

Replacing lane-level acyclicity (`build_comb_reach`) and coarse factoring with exact node-topological 2-round Shared-DAG Min-Cut (`Dedup -> Vertical Split -> Dedup`) and load-aware binomial torus multicast trees collapsed cross-lane cone duplication across the benchmark suite (comparing baseline cone partitioning vs. Shared-DAG Min-Cut):

| Benchmark | Grid ($P$) | Unique Ops | Ideal `pl` | Baseline Partitioner `pl` (`dup`) | **Shared-DAG Min-Cut `pl` (`dup`)** | Program-Length Speedup |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `open_aes128` | `8` (PYNQ-Z2) | 29,438 | 3,680 | `6,322` (`1.53×`, paged) | **`3,945` (`1.03×`, resident `25.1 kHz` live @ `100 MHz`)** | **`1.60×` cyc (resident fit)** |
| `open_aes128_4x` | `64` (RFSoC) | 117,767 | 1,841 | `2,953` (`1.30×`) | **`2,042` (`1.04×`)** | **`1.45×`** |
| `open_soc_2x` | `64` (RFSoC) | 64,900 | 1,015 | `1,608` (`1.23×`) | **`1,196` (`1.04×`)** | **`1.34×`** |
| `open_soc_1x` | `64` / `8` | 32,455 | 508 / 4,057 | `855` (`1.19×`) / `5,498` (`1.20×`) | **`681` (`1.05×`) / `4,434` (`1.02×`)** | **`1.26×` / `1.24×`** |
| `open_sha256_4x` | `8` (PYNQ-Z2) | 5,480 | 685 | `1,180` (`1.45×`) | **`876` (`1.04×`)** | **`1.35×`** |
| `open_cordic16` | `64` / `8` | 437 | 16 / 55 | `316` / `304` | **`218` / `209`** | **`1.45×` / `1.45×`** |
| `axis_xgmii_rx_64` | `8` (PYNQ-Z2) | 540 | 68 | `206` (`1.99×`) | **`160` (`1.33×`)** | **`1.29×`** |

## 6. Projected End-to-End Turnaround Time (`compile + cold load + N / steady_rate`, seconds)

*All entries in this section are **projections** computed as `compile_s + cold_load_s + N / steady_rate` from measured compile times and short-run steady-state rates (`1,024` cycles on live SVVP silicon; `200–10,000` cycles on XSim; `16–100,000` cycles on Icarus; multi-second timed loops on Verilator). No 1,000,000-cycle run was executed on physical hardware. Paged `open_soc_1x` on PYNQ-Z2 (`pl = 4,434`) is omitted here because a single host-expanded paged submission at `1,000` cycles exceeds the 26-bit AXI DMA single-transfer ceiling (`67,108,863` bytes/channel).*

| DUT | Compile (`svvp-cc 64c` / `Ver1T` / `Ver16T` / `XSim`) | Projected Cycles | **SVVP RFSoC 4x2 (proj. from on-chip rate)** | **SVVP PYNQ-Z2 (proj. from `100M` on-chip rate)** | Verilator 1T (proj.) | Verilator 8T (proj.) | Verilator 16T (proj.) | Vivado XSim (proj.) | Icarus `vvp` (proj.) |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `open_4state_bus` | `0.12s` / *UNSUP* / *UNSUP* / `4.31s` | `1k` | **0.12s** | **0.06s** | *UNSUP* | *UNSUP* | *UNSUP* | 4.91s | 0.20s |
| | | `100k` | **0.20s** | **0.24s** | *UNSUP* | *UNSUP* | *UNSUP* | 64.58s | 16.49s |
| | | `1M` | **0.93s** | **1.83s** | *UNSUP* | *UNSUP* | *UNSUP* | 606.98s | 164.62s |
| `open_rv32im_8x` | `0.63s` / `7.94s` / `9.17s` / `6.59s` | `1k` | **0.63s** | **0.24s** | 7.94s | 8.94s | 9.17s | 9.56s | 0.44s |
| | | `100k` | **0.79s** | **0.81s** | 8.01s | 9.03s | 9.42s | 303.87s | 40.31s |
| | | `1M` | **2.19s** | **6.04s** | 8.65s | 9.86s | 11.64s | 2,979.36s | 402.75s |
| `open_eth_10g_rx_4x` | `31.04s` / `128.99s` / `155.97s` / `10.32s` | `1k` | 31.04s | 27.77s | 128.99s | 176.41s | 155.97s | 14.28s | **7.43s** |
| | | `100k` | **31.13s** | **28.26s** | 129.11s | 176.56s | 156.13s | 406.74s | 731.44s |
| | | `1M` | **31.98s** | **32.69s** | 130.20s | 177.89s | 157.59s | 3,974.51s | 7,313.41s |
| `open_sha256_4x` | `0.74s` / `8.35s` / `9.17s` / `4.61s` | `1k` | **0.74s** | **0.39s** | 8.35s | 13.95s | 9.17s | 8.31s | 2.59s |
| | | `100k` | **0.93s** | **1.29s** | 8.46s | 14.05s | 9.36s | 374.30s | 253.71s |
| | | `1M` | **2.59s** | **9.46s** | 9.44s | 14.87s | 11.14s | 3,701.53s | 2,536.64s |
| **`open_aes128`** | `3.75s` / `46.79s` / `43.81s` / `8.91s` | `1k` | **3.75s** | **4.46s** | 46.81s | 35.84s | 43.82s | 18.20s | 322.68s |
| | | `100k` | **4.03s** | **8.40s** | 48.41s | 36.94s | 44.71s | 937.86s | 32,174.01s |
| | | `1M` | **6.52s** | **44.19s** | 62.94s | 46.98s | 52.78s | 9,298.38s | 321,731.57s |
| `open_soc_1x` | `8.68s` / `120.18s` / `115.79s` / `9.88s` | `1k` | **8.68s** | *DMA cap* | 120.20s | 93.96s | 115.80s | 31.62s | 407.45s |
| | | `100k` | **8.97s** | *DMA cap* | 121.85s | 94.71s | 116.75s | 2,183.14s | 40,569.05s |
| | | `1M` | **11.53s** | *DMA cap* | 136.81s | 101.54s | 125.41s | 21,742.40s | 405,674.46s |
| `open_aes128_4x` | `24.36s` / `185.49s` / `152.03s` / `10.57s` | `1k` | **24.37s** | *CAP* | 185.58s | 170.05s | 152.05s | 132.90s | 1,401.81s |
| | | `100k` | **25.19s** | *CAP* | 194.91s | 172.25s | 153.62s | 12,244.02s | 139,720.91s |
| | | `1M` | **32.67s** | *CAP* | 279.77s | 192.28s | 167.86s | 122,345.07s | 1,397,167.23s |
| `open_soc_2x` | `19.58s` / `177.29s` / `221.13s` / `24.44s` | `1k` | **19.59s** | *CAP* | 177.34s | 192.22s | 221.15s | 84.28s | 1,156.82s |
| | | `100k` | **20.07s** | *CAP* | 181.59s | 193.90s | 222.30s | 6,008.54s | 115,339.55s |
| | | `1M` | **24.51s** | *CAP* | 220.20s | 209.20s | 232.76s | 59,865.50s | 1,153,364.42s |

Notice that under this projection on **`open_aes128`**, even the **PYNQ-Z2 (`8c` @ `100.0 MHz`)** projects `44.19 s` for `compile + load + 1,000,000 cycles`, faster than the 112-thread Xeon running Verilator `1T` (`62.94 s`), `8T` (`46.98 s`), or `16T` (`52.78 s`).

## 7. Reproducibility

- Benchmark harness: `bench/run_open_bench.py`
- KAT verification script: `bench/open_duts/verify_kats.py`
- Pinned SHA-256 manifest: `bench/open_duts/MANIFEST.sha256`
- See `README.md` for end-to-end commands to regenerate host baselines and live silicon sweeps.
